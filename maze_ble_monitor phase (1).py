"""Reference-style live maze viewer for the user's Phase 1 BLE firmware.
Install: py -m pip install bleak matplotlib
Run: py -u maze_reference_ble.py
Connect, place the car at the start, then select a training button.
"""
from __future__ import annotations
import asyncio
import math
import queue
import re
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import Button

BLE_NAME = "ESP32S3_MAZE_CAR"
BLE_RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
BLE_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
DIRECTIONS = {"N": (0, 1), "E": (1, 0), "S": (0, -1), "W": (-1, 0)}
MOTIONS = ("Idle", "Sensor monitor", "Leaving start", "Following line", "Approaching node", "Turning", "Waiting to solve", "Stopped")
MISSIONS = ("Idle", "Training", "Backtracking", "Returning", "Solving", "Finished", "Fault")
ACTIONS = (
    ("Train new [t]", "t"), ("Train right [R]", "R"),
    ("Train left [L]", "L"), ("Resume [r]", "r"),
    ("Solve [g]", "g"), ("STOP [x]", "x"),
    ("Request map [p]", "p"), ("Route [o]", "o"),
    ("Sensors [s]", "s"), ("Motor test [m]", "m"),
    ("Save to ESP [w]", "w"), ("Load from ESP [l]", "l"),
    ("Clear ESP map [c]", "c"), ("Help [h]", "h"),
)

class MazeModel:
    """State obtained exclusively from firmware telemetry."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.nodes = {}
        self.edges = {}
        self.route = []
        self.pose = None
        self.motion = 0
        self.mission = 0
        self.sensors = "....."
        self.uptime = None
        self.travel = None
        self.trail = deque(maxlen=20000)
        self.break_trail = True
        self.fault = ""
        self.phase = "Waiting for telemetry"
        self.pose_count = 0
        self.bad_packets = 0
        self.last_pose_time = 0.0

    def feed(self, line):
        """Return a parser warning, or an empty string."""
        try:
            fields = line.split(",")
            tag = fields[0]
            if tag == "@C":
                # Firmware uses @C both for reset and for read-only snapshots.
                self.nodes.clear()
                self.edges.clear()
                self.route.clear()
            elif tag == "@N":
                ident, x, y, exits, flags, visits = map(int, fields[1:7])
                self.nodes[ident] = dict(x=x, y=y, exits=exits, flags=flags, visits=visits)
            elif tag == "@E":
                origin, direction, target, length = map(int, fields[1:5])
                self.edges[(origin, direction)] = (target, length)
            elif tag == "@T":
                origin, direction, expected = map(int, fields[1:4])
                self.travel = (origin, direction, expected)
                self.break_trail = True
            elif tag == "@P":
                uptime, x, y = map(int, fields[1:4])
                heading = fields[4]
                motion, mission = map(int, fields[5:7])
                sensors = fields[7]
                if heading not in DIRECTIONS or not 0 <= motion < len(MOTIONS) or not 0 <= mission < len(MISSIONS):
                    raise ValueError("unknown heading or state")
                if self.uptime is not None and uptime < self.uptime:
                    self.reset()
                    self.phase = "ESP32 restarted — request map if needed"
                old = self.pose
                moving = mission in (1, 2, 3, 4) and motion in (2, 3, 4)
                if moving:
                    separated = self.break_trail or old is None or math.hypot(x - old[0], y - old[1]) > 500
                    if not self.trail or separated:
                        self.trail.append((x, y, True))
                    elif math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) >= 2:
                        self.trail.append((x, y, False))
                    self.break_trail = False
                else:
                    self.break_trail = True
                if mission in (1, 2, 3, 4) and self.mission != mission:
                    self.phase = MISSIONS[mission]
                    self.fault = ""
                self.pose = (x, y, heading)
                self.motion, self.mission, self.sensors = motion, mission, sensors
                self.uptime = uptime
                self.pose_count += 1
                self.last_pose_time = time.monotonic()
            elif tag == "@R":
                values = fields[1:]
                if not values or len(values) % 2 != 1:
                    raise ValueError("incomplete route")
                self.route = [int(value) for value in values[::2]]
            elif tag == "@F":
                self.fault = line[3:]
                self.phase = "FAULT — " + self.fault
            elif "TRAINING STARTED" in line:
                self.trail.clear()
                self.travel = None
                self.break_trail = True
                self.fault = ""
                self.phase = "Training started"
            elif "TRAINING RESUMED" in line:
                self.break_trail = True
                self.fault = ""
                self.phase = "Training resumed from start"
            elif "EXPLORATION COMPLETE" in line:
                self.phase = "Training complete — returning to start"
            elif "ON THE START CIRCLE" in line:
                self.phase = "At start — ready to solve"
            elif "MAZE SOLVED" in line:
                self.phase = "Solve complete"
            elif "SOLVING:" in line:
                self.phase = "Solving shortest route"
            elif "! FAULT:" in line:
                self.fault = line.split("! FAULT:", 1)[1].strip()
                self.phase = "FAULT — " + self.fault
        except (ValueError, IndexError) as error:
            self.bad_packets += 1
            return f"Telemetry could not be parsed ({error}): {line}"
        return ""


class LineFramer:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        lines = []
        while b"\n" in self.buffer:
            line, _, rest = self.buffer.partition(b"\n")
            self.buffer = bytearray(rest)
            lines.append(line.decode("utf-8", errors="replace").rstrip("\r"))
        if len(self.buffer) > 65536:
            lines.append("[HOST] Discarded an overlong unterminated input line")
            self.buffer.clear()
        return lines


class RobotLink:
    """All device I/O runs outside Tk's UI thread."""

    def __init__(self, events):
        self.events = events
        self.commands = queue.Queue()
        self.stop = threading.Event()
        self.connected = False
        self.thread = threading.Thread(target=self.run, daemon=True)

    def start(self):
        self.thread.start()

    def send(self, command):
        if self.connected:
            self.commands.put(command)
            return True
        return False

    def received(self, framer, data):
        for line in framer.feed(data):
            self.events.put(("rx", line))

    def run(self):
        try:
            asyncio.run(self.run_ble())
        except ImportError as error:
            self.events.put(("error", f"Missing dependency {error.name}. Run: py -m pip install bleak"))
        except Exception as error:
            self.events.put(("error", str(error)))
        finally:
            self.connected = False
            self.events.put(("disconnected", "Connection closed"))


    async def run_ble(self):
        from bleak import BleakClient, BleakScanner
        self.events.put(("status", "Scanning for BLE robot…"))
        device = await BleakScanner.find_device_by_filter(
            lambda device, advertisement: device.name == BLE_NAME,
            timeout=12,
        )
        if device is None:
            raise RuntimeError(f"BLE robot {BLE_NAME!r} was not found")
        if self.stop.is_set():
            return
        framer = LineFramer()
        async with BleakClient(device, timeout=15) as client:
            await client.start_notify(BLE_TX, lambda sender, data: self.received(framer, data))
            self.connected = True
            self.events.put(("connected", f"BLE {device.name or device.address}"))
            while client.is_connected and not self.stop.is_set():
                try:
                    command = self.commands.get_nowait()
                except queue.Empty:
                    await asyncio.sleep(0.025)
                    continue
                await client.write_gatt_char(BLE_RX, command.encode("ascii"), response=True)
                self.events.put(("tx", command))


class ReferenceViewer:
    def __init__(self):
        self.model = MazeModel()
        self.events = queue.Queue()
        self.link = None
        self.status = "Disconnected — click Connect"
        self.logs = deque(maxlen=9)
        self.traces = []
        self.trace = None
        self.previous_pose = None
        self.previous_mission = 0
        self.trace_break = True
        self.route_text = ""
        self.pending_confirmation = None
        self.logfile = None
        self.last_packet = 0.0
        self.line_count = 0
        self.buttons = []
        # Firmware command letters also occur in Matplotlib's default shortcuts.
        for setting in list(plt.rcParams):
            if setting.startswith("keymap."):
                plt.rcParams[setting] = []
        self.figure = plt.figure(figsize=(15, 9))
        self.figure.canvas.manager.set_window_title("Maze route viewer — BLE")
        self.ax = self.figure.add_axes([0.04, 0.33, 0.68, 0.60])
        self.terminal = self.figure.add_axes([0.04, 0.025, 0.93, 0.25])
        self.terminal.axis("off")
        self._button([0.75, 0.88, 0.105, 0.045], "Connect", self.connect)
        self._button([0.865, 0.88, 0.105, 0.045], "Disconnect", self.disconnect)
        for index, (label, command) in enumerate(ACTIONS):
            column, row = index % 2, index // 2
            self._button([0.75 + column * 0.115, 0.80 - row * 0.061, 0.105, 0.047],
                         label, lambda event, c=command: self.send(c))
        self._button([0.75, 0.33, 0.22, 0.045], "Fit map", self.fit)
        self.figure.text(0.75, 0.315, "Motor test / clear map: click twice to confirm.", fontsize=8)
        self.figure.canvas.mpl_connect("key_press_event", self.key)
        self.figure.canvas.mpl_connect("close_event", self.closed)
        self.fit_next = True
        self.animation = FuncAnimation(self.figure, self.tick, interval=150, cache_frame_data=False)

    def _button(self, position, label, handler):
        button = Button(self.figure.add_axes(position), label, hovercolor="#d9ecff")
        button.label.set_fontsize(9)
        button.on_clicked(handler)
        self.buttons.append(button)

    def log(self, kind, line):
        stamp = datetime.now().strftime("%H:%M:%S")
        if not line.startswith("@"):
            self.logs.append(f"[{stamp}] {kind} {line}")
        print(f"[{stamp}] {kind} {line}", flush=True)
        if self.logfile:
            try:
                self.logfile.write((line if kind == "RX" else f"[HOST] {kind} {line}") + "\n")
                self.logfile.flush()
            except OSError as error:
                self.logs.append(f"Log write failed: {error}")
                self.logfile.close()
                self.logfile = None

    def connect(self, event=None):
        if self.link and self.link.thread.is_alive():
            self.log("APP", "Connection active or still closing. Wait before reconnecting.")
            return
        if self.logfile:
            self.logfile.close()
        try:
            folder = Path(__file__).resolve().parent / "maze_logs"
            folder.mkdir(exist_ok=True)
            path = folder / f"maze_{datetime.now():%Y%m%d_%H%M%S_%f}.txt"
            self.logfile = path.open("w", encoding="utf-8", buffering=1)
        except OSError as error:
            self.logfile = None
            self.log("ERROR", f"Automatic log unavailable: {error}")
        else:
            self.log("APP", f"Session log: {path}")
        self.model = MazeModel()
        self.traces.clear()
        self.trace = None
        self.previous_pose = None
        self.previous_mission = 0
        self.trace_break = True
        self.route_text = ""
        self.status = "Connecting…"
        self.link = RobotLink(self.events)
        self.link.start()

    def disconnect(self, event=None):
        if self.link:
            self.link.stop.set()
        self.log("APP", "Disconnect requested. Use STOP to halt the car before disconnecting.")

    def send(self, command):
        if not self.link or not self.link.connected or self.link.stop.is_set():
            self.log("APP", "Connect to the robot before sending commands.")
            return
        if command in ("c", "m"):
            previous = self.pending_confirmation
            self.pending_confirmation = (command, time.monotonic())
            if not previous or previous[0] != command or time.monotonic() - previous[1] > 5:
                self.log("APP", "Click again within 5 seconds to " + ("clear the robot map." if command == "c" else "run the wheel motor test."))
                return
        self.pending_confirmation = None
        if self.link.send(command):
            self.log("APP", f"Queued {command!r}; firmware state confirms execution.")

    def key(self, event):
        key = event.key or ""
        aliases = {"escape": "x", "shift+r": "R", "shift+l": "L"}
        command = aliases.get(key, key)
        if command in {code for _, code in ACTIONS}:
            self.send(command)

    def fit(self, event=None):
        self.fit_next = True

    def feed(self, line):
        # Some captured BLE lines contain adjacent telemetry records with a
        # missing newline. Recover their record boundaries before parsing.
        markers = list(re.finditer(r"@[CNETPRF](?=,|$)", line)) if line.startswith("@") else []
        if len(markers) > 1:
            self.log("RX", line)
            self.log("APP", "Recovered joined telemetry records.")
            for index, marker in enumerate(markers):
                end = markers[index + 1].start() if index + 1 < len(markers) else len(line)
                self.feed(line[marker.start():end])
            return
        was_uptime = self.model.uptime
        self.log("RX", line)
        warning = self.model.feed(line)
        if warning:
            self.log("ERROR", warning)
        self.line_count += 1
        self.last_packet = time.monotonic()
        if "TRAINING STARTED" in line:
            self.traces.clear()
            self.trace = None
            self.previous_pose = None
            self.trace_break = True
            self.route_text = ""
        if line.startswith("@R,"):
            self.route_text = " → ".join(f"N{node}" for node in self.model.route)
        if line.startswith("@T,"):
            self.trace_break = True
        if not line.startswith("@P,") or warning or not self.model.pose:
            return
        if was_uptime is not None and self.model.uptime < was_uptime:
            self.traces.clear()
            self.trace = None
            self.previous_pose = None
            self.trace_break = True
        pose = self.model.pose[:2]
        mission = self.model.mission
        moving = mission in (1, 2, 3, 4) and self.model.motion in (2, 3, 4)
        if moving:
            color = "#287de0" if mission == 4 else "#555b63"
            jump = self.previous_pose is not None and math.dist(pose, self.previous_pose) > 500
            if self.trace is None or self.trace_break or jump or self.previous_mission != mission:
                self.trace = (color, [pose])
                self.traces.append(self.trace)
            elif math.dist(pose, self.trace[1][-1]) >= 2:
                self.trace[1].append(pose)
            self.trace_break = False
        else:
            self.trace_break = True
        self.previous_pose = pose
        self.previous_mission = mission

    def tick(self, frame):
        deadline = time.monotonic() + 0.025
        while time.monotonic() < deadline:
            try:
                kind, value = self.events.get_nowait()
            except queue.Empty:
                break
            if kind == "rx":
                self.feed(value)
            elif kind == "connected":
                self.status = value
                self.log("APP", value)
                self.link.send("p")
            elif kind == "status":
                self.status = value
            elif kind == "disconnected":
                self.status = "Disconnected"
                self.log("APP", value)
            else:
                self.log(kind.upper(), value)
        self.draw()

    def draw(self):
        model, ax = self.model, self.ax
        # Equal scale with adjustable box preserves x/y limits without the old warning.
        old_limits = (ax.get_xlim(), ax.get_ylim())
        toolbar = getattr(self.figure.canvas, "toolbar", None)
        interactive = bool(toolbar and toolbar.mode)
        ax.clear()
        ax.set_aspect("equal", adjustable="box")
        ax.set_xticks([])
        ax.set_yticks([])
        for spine in ax.spines.values():
            spine.set_visible(False)
        points = [(0, 0)]
        for color, trace in self.traces:
            if len(trace) >= 2:
                ax.plot([p[0] for p in trace], [p[1] for p in trace], color=color,
                        linewidth=4.5, solid_capstyle="round", solid_joinstyle="round", zorder=2)
            points.extend(trace)
        # Draw the firmware graph independently from the pass trace.
        drawn = set()
        for (origin, direction), (target, length) in model.edges.items():
            pair = tuple(sorted((origin, target)))
            if pair in drawn or origin not in model.nodes or target not in model.nodes:
                continue
            drawn.add(pair)
            a, b = model.nodes[origin], model.nodes[target]
            ax.plot([a["x"], b["x"]], [a["y"], b["y"]], color="#969fa7", linewidth=1.5, zorder=1)
        connected = set(model.edges)
        for (origin, direction), (target, length) in model.edges.items():
            connected.add((target, (direction + 2) % 4))
        for ident, node in model.nodes.items():
            x, y = node["x"], node["y"]
            points.append((x, y))
            flags = node["flags"]
            color = "#2e9e4f" if flags & 2 else "#d64545" if flags & 4 else "white"
            marker = "x" if flags & 8 else "o"
            ax.plot(x, y, marker=marker, color=color if marker == "o" else "#d64545", markeredgecolor="#333", markersize=13 if flags & 6 else 8, zorder=5)
            ax.annotate("HOME" if flags & 2 else "GOAL" if flags & 4 else f"N{ident}", (x, y), xytext=(6, 7), textcoords="offset points", fontsize=8)
            for d, (dx, dy) in enumerate(DIRECTIONS.values()):
                if node["exits"] & (1 << d) and (ident, d) not in connected:
                    ax.plot([x, x + dx * 80], [y, y + dy * 80], color="#dc9c29", linestyle="--", linewidth=1.5)
        for first, second in zip(model.route, model.route[1:]):
            if first in model.nodes and second in model.nodes:
                a, b = model.nodes[first], model.nodes[second]
                ax.plot([a["x"], b["x"]], [a["y"], b["y"]], color="#287de0", alpha=0.35, linewidth=6, zorder=1)
        if model.pose:
            x, y, heading = model.pose
            points.append((x, y))
            ax.plot(x, y, marker={"N":"^", "E":">", "S":"v", "W":"<"}[heading], markersize=14, color="#8a3ffc", markeredgecolor="white", zorder=7)
        xs, ys = zip(*points)
        if interactive and not self.fit_next:
            ax.set_xlim(*old_limits[0])
            ax.set_ylim(*old_limits[1])
        else:
            span = max(max(xs) - min(xs), max(ys) - min(ys), 600)
            cx, cy = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2
            ax.set_xlim(cx - span * 0.6, cx + span * 0.6)
            ax.set_ylim(cy - span * 0.6, cy + span * 0.6)
        self.fit_next = False
        ax.set_title(f"{MISSIONS[model.mission]} / {MOTIONS[model.motion]} | Gray training • Blue solving | Firmware distance estimate", fontsize=10)
        self.terminal.clear()
        self.terminal.axis("off")
        age = f" • last RX {time.monotonic() - self.last_packet:.1f}s ago" if self.last_packet else ""
        self.terminal.text(0, 0.98, f"{self.status} • {len(model.nodes)} nodes • RX {self.line_count}{age}", va="top", fontsize=9)
        self.terminal.text(0, 0.84, "Known route: " + (self.route_text or "Request route after discovering the finish"), va="top", fontsize=9, color="#287de0")
        self.terminal.text(0, 0.71, ("FAULT: " + model.fault) if model.fault else "Firmware message: " + model.phase, va="top", fontsize=9, color="#b52a2a" if model.fault else "#333")
        self.terminal.text(0, 0.57, "\n".join(line[:170] for line in list(self.logs)[-6:]), va="top", fontsize=8, family="monospace")
        self.terminal.text(0, 0.03, "Full received data is printed in the VS Code terminal and saved in maze_logs. Esc sends STOP.", va="bottom", fontsize=8)

    def closed(self, event=None):
        # Closing the viewer leaves robot motion under firmware control.
        if self.link:
            self.link.stop.set()
        if self.logfile:
            self.logfile.close()
            self.logfile = None


def main():
    app = ReferenceViewer()
    try:
        plt.show()
    finally:
        app.closed()


if __name__ == "__main__":
    main()
