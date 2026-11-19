"""Receive the maze car's USB Serial output over BLE."""
import asyncio
from pathlib import Path

from bleak import BleakClient, BleakScanner

NAME = "ESP32S3_MAZE_CAR"
RX_UUID = "beb5483e-36e1-4688-b7f5-ea07361b26a8"
TX_UUID = "a18a4170-6c4d-4b52-9a48-4f18d7bc4c01"

COMMANDS = {
    "START": "START", "TRAIN": "START", "1": "START",
    "STOP": "STOP", "0": "STOP", "STATUS": "STATUS",
    "MAP": "MAP", "M": "MAP", "FINISH": "FINISH", "F": "FINISH",
}


class SerialOutput:
    def __init__(self, log_file):
        self.log_file = log_file
        self.pending = bytearray()

    def receive(self, _sender, data):
        self.pending.extend(data)
        while (newline := self.pending.find(b"\n")) >= 0:
            line = bytes(self.pending[:newline]).rstrip(b"\r")
            del self.pending[:newline + 1]
            self.write(line.decode("utf-8", errors="replace") + "\n")

    def flush(self):
        if self.pending:
            self.write(self.pending.decode("utf-8", errors="replace"))
            self.pending.clear()

    def write(self, text):
        print(text, end="", flush=True)
        self.log_file.write(text)
        self.log_file.flush()


async def main():
    print(f"Looking for {NAME}...")
    device = await BleakScanner.find_device_by_name(NAME, timeout=15)
    if device is None:
        print("Car not found. Check power, Bluetooth, and the sketch on the ESP32.")
        return

    with Path("maze_ble_log.txt").open("a", encoding="utf-8") as log_file:
        output = SerialOutput(log_file)
        async with BleakClient(device, timeout=20) as client:
            await client.start_notify(TX_UUID, output.receive)
            print("Connected. Commands: START, STOP, STATUS, MAP, FINISH, EXIT.")
            print("MAP prints the observation history when the car is stopped.")
            await client.write_gatt_char(RX_UUID, b"STATUS", response=True)
            try:
                while client.is_connected:
                    try:
                        command = (await asyncio.to_thread(input, "Command> ")).strip().upper()
                    except EOFError:
                        break
                    if command == "EXIT":
                        break
                    if command not in COMMANDS:
                        if command:
                            print("Use START, STOP, STATUS, MAP, FINISH, or EXIT.")
                        continue
                    await client.write_gatt_char(
                        RX_UUID, COMMANDS[command].encode("ascii"), response=True
                    )
            finally:
                if client.is_connected:
                    try:
                        await client.write_gatt_char(RX_UUID, b"STOP", response=True)
                        await asyncio.sleep(0.2)
                    except Exception as error:
                        print(f"Could not send STOP: {error}")
                output.flush()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nInterrupted.")
    except Exception as error:
        print(f"BLE error: {error}")
