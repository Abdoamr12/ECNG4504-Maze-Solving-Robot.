// Active navigation: identify junction exits during one straight, encoder-
// measured advance. Never pivot right/left merely to inspect a junction.
// Distinct asymmetric sensor patterns confirm LEFT/RIGHT; a stable narrow
// line after the black crossing confirms FORWARD. Missing evidence is not
// interpreted as proof that an exit is physically absent.
// When no exit can be confirmed, stop safely; do not invent a dead end.
// Junction reverse/re-centering is disabled.
// Selected turns require encoder progress plus stable center-line reacquisition.
// 90 degree turns are bounded at 125 degrees; U-turns at 205 degrees.
// Dead-end U-turns remain a separate encoder-guided 180-degree maneuver.
// Wheel encoders supply heading for corner recording.
// Orthogonal ASCII maze map + explicit dead-end/visited-edge tracking.
// Explored exits are connected in the graph and are never selected as new
// exploration frontiers. Dead-end nodes are closed and skipped as transit
// nodes; the robot may leave its current dead end to backtrack to the graph.
// The rectangular border is a display frame, not a measured physical wall.
// ESP32-S3 4WD maze explorer with encoder-based corner recording.
// Five digital line sensors and one selected encoder per side.
// A moving rear encoder can take over if the front encoder goes quiet.
// Rightward drift trim is +7 PWM.
// Live map + map history + distance telemetry; junction positioning uses a 90-degree wheel advance.
// Confirm fifth line sensor is on GPIO17, not GPIO15 (RL encoder A uses GPIO15).
// Use UART at 115200 baud, USB CDC On Boot disabled.
// Send 1 on the black start circle, facing its outgoing line.
// Send 0 to stop.

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLE2902.h>
#include <atomic>
#include <freertos/queue.h>
#include <freertos/stream_buffer.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <soc/soc.h>
#include <soc/gpio_reg.h>

#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
#error "Use the UART USB port with USB CDC On Boot disabled. GPIO20 is motor PWM."
#endif

constexpr char BLE_NAME[] = "ESP32S3_MAZE_CAR";
constexpr char BLE_SERVICE[] = "4fafc201-1fb5-459e-8fcc-c5c9c331914b";
constexpr char BLE_RX[] = "beb5483e-36e1-4688-b7f5-ea07361b26a8";
constexpr char BLE_TX[] = "a18a4170-6c4d-4b52-9a48-4f18d7bc4c01";

std::atomic<bool> bleConnected{false};
std::atomic<bool> disconnectStop{false};
const char *lastStopSource = nullptr;
std::atomic<bool> bleStopRequested{false};
std::atomic<unsigned> bleDroppedBytes{0};
QueueHandle_t bleCommands = nullptr;
StreamBufferHandle_t bleOutput = nullptr;
BLECharacteristic *bleTx = nullptr;

class MazeLog : public Print {
 public:
  using Print::write;

  size_t write(uint8_t byte) override { return write(&byte, 1); }

  size_t write(const uint8_t *bytes, size_t count) override {
    const size_t sent = Serial.write(bytes, count);
    if (bleOutput && bleConnected.load()) {
      const size_t queued = xStreamBufferSend(bleOutput, bytes, count, 0);
      bleDroppedBytes.fetch_add(unsigned(count - queued));
    }
    return sent;
  }

  int availableForWrite() { return Serial.availableForWrite(); }
};

MazeLog mazeLog;

class MazeServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *) override { bleConnected.store(true); }

  void onDisconnect(BLEServer *) override {
    bleConnected.store(false);
    disconnectStop.store(true);
    xQueueReset(bleCommands);
    BLEDevice::startAdvertising();
  }
};

class MazeCommandCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) override {
    const auto value = characteristic->getValue();
    const char *text = value.c_str();
    if (!bleConnected.load()) return;
    if (!strcmp(text, "STOP") || !strcmp(text, "0")) {
      bleStopRequested.store(true);
      return;
    }
    char command = 0;
    if (!strcmp(text, "START") || !strcmp(text, "TRAIN") || !strcmp(text, "1")) command = '1';
    if (!strcmp(text, "STATUS")) command = 'S';
    if (!strcmp(text, "MAP") || !strcmp(text, "M")) command = 'M';
    if (!strcmp(text, "FINISH") || !strcmp(text, "F")) command = 'F';
    if (command) xQueueSend(bleCommands, &command, 0);
  }
};

void sendBleLogs(void *) {
  uint8_t packet[20];  // Fits the default BLE ATT MTU.
  while (true) {
    const size_t size = xStreamBufferReceive(bleOutput, packet, sizeof(packet),
                                              pdMS_TO_TICKS(20));
    if (size && bleConnected.load()) {
      bleTx->setValue(packet, size);
      bleTx->notify();
      vTaskDelay(1);
    }
  }
}

void beginMazeBle() {
  bleCommands = xQueueCreate(16, sizeof(char));
  bleOutput = xStreamBufferCreate(16384, 1);
  if (!bleCommands || !bleOutput) {
    Serial.println("BLE unavailable: buffers could not be allocated");
    return;
  }
  BLEDevice::init(BLE_NAME);
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new MazeServerCallbacks());
  BLEService *service = server->createService(BLE_SERVICE);
  bleTx = service->createCharacteristic(BLE_TX, BLECharacteristic::PROPERTY_NOTIFY);
  bleTx->addDescriptor(new BLE2902());
  auto *rx = service->createCharacteristic(BLE_RX, BLECharacteristic::PROPERTY_WRITE);
  rx->setCallbacks(new MazeCommandCallbacks());
  service->start();
  if (xTaskCreate(sendBleLogs, "maze_ble_log", 4096, nullptr, 1, nullptr) != pdPASS) {
    Serial.println("BLE unavailable: log worker could not start");
    return;
  }
  auto *advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(BLE_SERVICE);
  advertising->setScanResponse(true);
  advertising->start();
}

namespace maze {
struct Pose;
inline float clamp(float v, float lo, float hi);
inline float wrap(float a);
inline float toRad(float d);
inline float toDeg(float r);
inline float distance(float x, float y, float xx, float yy);
inline void integrate(Pose &p, float dl, float dr, float track);
inline float signedCounts(uint32_t now, uint32_t old);
}

namespace maze {

constexpr float PI_F = 3.14159265358979323846f;
constexpr float TAU = 2.0f * PI_F;

constexpr int MAX_NODES = 128;
constexpr int MAX_PORTS = 4;
constexpr int MAX_EDGES = MAX_NODES * MAX_PORTS / 2;
constexpr int STRIDE = MAX_PORTS + 1;
constexpr int MAX_STATES = MAX_NODES * STRIDE;

inline float clamp(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

inline float wrap(float a) {
  while (a >= PI_F) a -= TAU;
  while (a < -PI_F) a += TAU;
  return a;
}

inline float toRad(float d) {
  return d * PI_F / 180.0f;
}

inline float toDeg(float r) {
  return r * 180.0f / PI_F;
}

inline float distance(float x, float y, float xx, float yy) {
  const float dx = x - xx;
  const float dy = y - yy;
  return std::sqrt(dx * dx + dy * dy);
}

struct Pose {
  float x = 0;
  float y = 0;
  float h = 0;
};

inline void integrate(Pose &p, float dl, float dr, float track) {
  if (!(track > 0)) return;

  const float dh = (dr - dl) / track;
  const float half = dh * 0.5f;

  const float sinc = std::fabs(half) < 0.00001f
    ? 1.0f
    : std::sin(half) / half;

  const float ds = (dl + dr) * 0.5f * sinc;

  p.x += ds * std::cos(p.h + half);
  p.y += ds * std::sin(p.h + half);
  p.h = wrap(p.h + dh);
}

inline float signedCounts(uint32_t now, uint32_t old) {
  const uint32_t d = now - old;
  return d <= 0x7fffffffu
    ? float(d)
    : -float((~d) + 1u);
}

struct Port {
  float bearing = 0;
  int16_t edge = -1;
};

struct Node {
  float x = 0;
  float y = 0;
  float ring = 0;
  uint8_t count = 0;
  bool marker = false;
  bool deadEnd = false;
  uint16_t visits = 0;
  Port ports[MAX_PORTS];
};

struct BendTrace {
  int8_t turns[32] = {};
  unsigned count = 0;
  bool overflow = false;

  void append(int direction) {
    if (count < sizeof(turns)) turns[count++] = int8_t(direction);
    else overflow = true;
  }

  bool matches(const BendTrace &trip, bool reverse) const {
    if (overflow || trip.overflow || count != trip.count) return false;
    for (unsigned i = 0; i < count; ++i) {
      int expected = reverse ? -turns[count - 1 - i] : turns[i];
      if (trip.turns[i] != expected) return false;
    }
    return true;
  }
};

struct Edge {
  BendTrace bends;
  int16_t a = -1;
  int16_t b = -1;
  int8_t pa = -1;
  int8_t pb = -1;
  float length = 0;
  float firstTripMm = 0;
  uint16_t traversals = 0;
};

struct Plan {
  int8_t firstPort = -1;
  bool reached = false;
  bool found = false;
};

class Graph {
 public:
  Node nodes[MAX_NODES];
  Edge edges[MAX_EDGES];

  int nodeCount = 0;
  int edgeCount = 0;

  void clear() {
    nodeCount = 0;
    edgeCount = 0;

    for (int i = 0; i < MAX_NODES; ++i) {
      nodes[i] = Node{};
    }

    for (int i = 0; i < MAX_EDGES; ++i) {
      edges[i] = Edge{};
    }
  }

  int add(
    float x,
    float y,
    const float *bearings,
    int n,
    bool marker,
    float ring
  ) {
    if (nodeCount >= MAX_NODES || n < 1 || n > MAX_PORTS) {
      return -1;
    }

    Node &v = nodes[nodeCount];

    v = Node{};
    v.x = x;
    v.y = y;
    v.ring = ring;
    v.marker = marker;
    v.count = uint8_t(n);
    v.visits = 1;

    for (int i = 0; i < n; ++i) {
      v.ports[i].bearing = wrap(bearings[i]);
    }

    return nodeCount++;
  }

  bool opposite(
    int e,
    int n,
    int p,
    int &other,
    int &otherPort
  ) const {
    if (e < 0 || e >= edgeCount) return false;

    const Edge &v = edges[e];

    if (v.a == n && v.pa == p) {
      other = v.b;
      otherPort = v.pb;
      return true;
    }

    if (v.b == n && v.pb == p) {
      other = v.a;
      otherPort = v.pa;
      return true;
    }

    return false;
  }

  bool connect(int a, int pa, int b, int pb, float length) {
    if (
      !validPort(a, pa) ||
      !validPort(b, pb) ||
      edgeCount >= MAX_EDGES ||
      !(length > 0) ||
      (a == b && pa == pb) ||
      nodes[a].ports[pa].edge >= 0 ||
      nodes[b].ports[pb].edge >= 0
    ) {
      return false;
    }

    const int e = edgeCount++;

    edges[e].a = int16_t(a);
    edges[e].b = int16_t(b);
    edges[e].pa = int8_t(pa);
    edges[e].pb = int8_t(pb);
    edges[e].length = length;
    edges[e].traversals = 1;

    nodes[a].ports[pa].edge = int16_t(e);
    nodes[b].ports[pb].edge = int16_t(e);

    return true;
  }

  bool validPort(int n, int p) const {
    return n >= 0 &&
           n < nodeCount &&
           p >= 0 &&
           p < nodes[n].count;
  }

  int unexplored() const {
    int c = 0;

    for (int i = 0; i < nodeCount; ++i) {
      // A confirmed dead end is closed. It cannot be a new destination.
      if (nodes[i].deadEnd) continue;

      for (int p = 0; p < nodes[i].count; ++p) {
        c += nodes[i].ports[p].edge < 0;
      }
    }

    return c;
  }

  bool consistent() const {
    if (nodeCount < 1) return false;

    for (int i = 0; i < nodeCount; ++i) {
      if (!nodes[i].count || nodes[i].count > MAX_PORTS) {
        return false;
      }

      for (int p = 0; p < nodes[i].count; ++p) {
        const int e = nodes[i].ports[p].edge;
        if (e < 0) continue;

        int b;
        int pb;

        if (
          !opposite(e, i, p, b, pb) ||
          !validPort(b, pb) ||
          nodes[b].ports[pb].edge != e
        ) {
          return false;
        }
      }
    }

    for (int e = 0; e < edgeCount; ++e) {
      const Edge &v = edges[e];

      if (
        !validPort(v.a, v.pa) ||
        !validPort(v.b, v.pb) ||
        !(v.length > 0) ||
        nodes[v.a].ports[v.pa].edge != e ||
        nodes[v.b].ports[v.pb].edge != e
      ) {
        return false;
      }
    }

    bool seen[MAX_NODES] = {};
    int16_t queue[MAX_NODES];

    int head = 0;
    int tail = 0;

    seen[0] = true;
    queue[tail++] = 0;

    while (head < tail) {
      int n = queue[head++];

      for (int p = 0; p < nodes[n].count; ++p) {
        int b;
        int pb;

        if (
          opposite(nodes[n].ports[p].edge, n, p, b, pb) &&
          !seen[b]
        ) {
          seen[b] = true;
          queue[tail++] = int16_t(b);
        }
      }
    }

    for (int i = 0; i < nodeCount; ++i) {
      if (!seen[i]) return false;
    }

    return true;
  }

  bool complete() const {
    return unexplored() == 0 && consistent();
  }

  Plan plan(
    int from,
    int incoming,
    bool seekFrontier,
    int finish = -1, unsigned visible = 15
  ) {
    Plan result;

    if (
      from < 0 ||
      from >= nodeCount ||
      incoming < -1 ||
      incoming >= nodes[from].count
    ) {
      return result;
    }

    std::memset(seen_, 0, sizeof(seen_));

    int head = 0;
    int tail = 0;

    const int start = from * STRIDE + incoming + 1;

    queue_[tail++] = int16_t(start);
    seen_[start] = true;
    first_[start] = -1;

    while (head < tail) {
      const int s = queue_[head++];
      const int n = s / STRIDE;


      if (!seekFrontier && n == finish) {
        result.found = true;
        result.reached = (s == start);
        result.firstPort = first_[s];
        return result;
      }

      // Dead ends are never selected or crossed during later exploration.
      // If the robot is currently at a dead end, it may leave through its
      // single known incoming corridor to return to the rest of the maze.
      if (nodes[n].deadEnd && n != from) continue;

      for (int p = 0; p < nodes[n].count; ++p) {
        if (n == from && !(visible & (1u << p))) continue;

        const int first = s == start ? p : first_[s];

        if (nodes[n].ports[p].edge < 0) {
          if (seekFrontier) {
            result.found = true;
            result.firstPort = int8_t(first);
            return result;
          }

          continue;
        }

        int b;
        int bp;

        if (!opposite(nodes[n].ports[p].edge, n, p, b, bp)) {
          return Plan{};
        }

        const int next = b * STRIDE + bp + 1;

        if (!seen_[next]) {
          if (tail >= MAX_STATES) return Plan{};

          seen_[next] = true;
          first_[next] = int8_t(first);
          queue_[tail++] = int16_t(next);
        }
      }
    }

    return result;
  }

 private:
  bool seen_[MAX_STATES] = {};
  int16_t queue_[MAX_STATES] = {};
  int8_t first_[MAX_STATES] = {};
};

}  // namespace maze


// ------------------------------------------------------------
// Timing
// ------------------------------------------------------------

// At the first stable 00000 junction detection, continue straight for
// one quarter wheel revolution (390 wheel encoder ticks), then choose a turn.
const uint32_t JUNCTION_SETTLE_MS = 120;
const uint32_t JUNCTION_ADVANCE_TIMEOUT_MS = 4000;
const uint32_t JUNCTION_SIDE_EVIDENCE_WINDOW_MS = 900; // keep approach evidence through the black crossing
const float JUNCTION_ADVANCE_SLOW_ZONE_TICKS = 80.0f;
const int JUNCTION_ADVANCE_SLOW_PWM = 126; // slow final approach
const int JUNCTION_DEPART_PWM = 98; // leave intersection gently
const uint32_t JUNCTION_DEPART_TIMEOUT_MS = 1800;
const uint32_t SIDE_TURN_MAX_MS = 6000;  // total pivot safety timeout
const uint32_t TURN_NO_PROGRESS_MS = 1500; // fail early if encoder heading does not advance
const uint32_t TURN_BOOST_AFTER_MS = 550; // apply more torque when pivot slows
const uint32_t TURN_LINE_HOLD_MS = 40; // verify line with motors stopped
const float TURN_PROGRESS_STEP_DEG = 2.5f;
const uint32_t IR_TURN_FALLBACK_MS = 1200;
const uint32_t TURN_PAUSE_MS = 1500;
const uint32_t REARM_CENTER_MS = 100;

const uint32_t TURN_TIMEOUT_MS = 4000;
const uint32_t FORWARD_CONFIRM_MS = 25;
const uint32_t TURN_IGNORE_MS = 150;

const float TURN_TARGET_DEG = 90.0f;
const float TURN_REACQUIRE_MIN_DEG = 70.0f;
const float TURN_SLOW_START_DEG = 50.0f;
const float TURN_FINAL_START_DEG = 75.0f;
const float TURN_MAX_ANGLE_DEG = 125.0f;
const float TURN_LATE_MAX_DEG = 150.0f;
const uint32_t TURN_LATE_ALIGN_MS = 350;

const int TURN_CLEAR_SAMPLES = 3;

const uint32_t START_MARKER_TIMEOUT_MS = 4000;

// Serial telemetry intervals. Maps are snapshots because the Arduino
// Serial Monitor does not reliably support terminal cursor repositioning.
const uint32_t LIVE_MAP_INTERVAL_MS = 1000;
const uint32_t BLE_LIVE_MAP_INTERVAL_MS = 12000; // less BLE buffer overflow
const uint32_t DISTANCE_PRINT_INTERVAL_MS = 1000;

// ------------------------------------------------------------
// Hardware pins
// ------------------------------------------------------------

// Left to right. Black = 0, white = 1.
const uint8_t SENSOR[5] = {4, 5, 6, 7, 17};

const int ENA = 20;
const int IN1 = 21;
const int IN2 = 47;

const int ENB = 0;
const int IN3 = 48;
const int IN4 = 45;

const uint8_t CENTER = 0b11011;
const uint8_t WHITE = 0b11111;
const uint8_t BLACK = 0b00000;

// ------------------------------------------------------------
// Speeds and smooth steering
// ------------------------------------------------------------

const int FORWARD_PWM = 130;
constexpr int RIGHT_DRIVE_TRIM_PWM = 7;

constexpr int STEER_GENTLE_INNER_PWM = 108;
constexpr int STEER_MEDIUM_INNER_PWM = 94;
constexpr int STEER_PWM_STEP = 6;

const int CORRECTION_FAR_PWM = 156;
const int CORRECTION_MID_PWM = 133;
const int CORRECTION_NEAR_PWM = 118;

const int TURN_PWM = 244; // initial pivot
const int TURN_ALIGN_PWM = 188; // sensor-guided alignment
const int TURN_FINAL_PWM = 188; // continue gently when edge sensor sees line
const int STARTUP_PWM = FORWARD_PWM; // Only used to leave start marker

const uint32_t SENSOR_INTERVAL_MS = 5;
const uint32_t MOTOR_STOP_MS = 35;

const int CENTER_SAMPLES = 3;
const int CORNER_SAMPLES = 3;
const int CORRECTION_CONFIRM_SAMPLES = 2;
const int OPPOSITE_CONFIRM_SAMPLES = 4;

const uint32_t DIRECTION_HOLD_MS = 100;
const uint32_t CORRECTION_SWEEP_MS = 850;
const uint32_t TURN_REARM_MS = 250;
const uint32_t LOST_LINE_MS = 180;
const uint32_t SEARCH_FIRST_SWEEP_MS = 200;
const uint32_t DEAD_END_CENTER_MIN_MS = 100;
const uint32_t SEARCH_SWEEP_STEP_MS = 150;
const uint32_t SEARCH_MAX_SWEEP_MS = 950;
const uint32_t SEARCH_BRAKE_MS = 40;

// ------------------------------------------------------------
// Encoder return-angle tracking
// ------------------------------------------------------------

constexpr float UTURN_LINE_WINDOW_DEG = 20.0f;
constexpr float UTURN_SEARCH_STEP_DEG = 15.0f;
constexpr float UTURN_SEARCH_MAX_DEG = 50.0f;
constexpr int UTURN_SLOW_PWM = TURN_FINAL_PWM;
int returnSearchDirection = 0;
float returnSearchLimitDeg = UTURN_LINE_WINDOW_DEG;
uint32_t returnSearchBrakeAt = 0;

float encoderYawDeg = 0.0f;
float encoderReturnStartDeg = 0.0f;
float encoderReturnTargetDeg = 0.0f;
float encoderReturnRequiredDeg = 180.0f;
float encoderLastLineYawDeg = 0.0f;
float encoderJunctionEntryYawDeg = 0.0f;

void startRobot(uint32_t now);

// ------------------------------------------------------------
// States
// ------------------------------------------------------------

enum RobotState {
  STARTUP,
  TRACK,
  BRAKE_CORRECTION,
  CORRECTING,
  TURNING,
  LOST_SEARCH,
  SEARCH_BRAKE,
  FINISHED,
  UTURN,
  FAULT,
  JUNCTION_ADVANCE,
  JUNCTION_DEPART,
  TURN_PAUSE,
  JUNCTION_SETTLE,
  LINE_SWEEP, PROBE_BLACK, FINISH_VERIFY, WHITE_WAIT
};

void changeState(RobotState next, uint32_t now);

RobotState state = FINISHED;
uint8_t pattern = WHITE;

int lastDirection = 1;
int correctionDirection = 1;
int turnDirection = 1;
int searchDirection = 1;

int rightPWM = 0;
int leftPWM = 0;

int centeredCount = 0;
int cornerCount = 0;
int pendingCorner = 0;

bool exitLeft = false;
bool exitRight = false;
bool exitForward = false;
bool exitForwardConfirmed = false;
bool junctionArmed = true;
bool initialMarker = true;
bool inspectingStart = false;
bool broadMarker = false;

int leftEvidence = 0;
int rightEvidence = 0;
uint32_t lastLeftBranchEvidenceMs = 0;
uint32_t lastRightBranchEvidenceMs = 0;
int clearKind = 0;

// Junction handling: advance 390 wheel encoder counts
// (one quarter wheel revolution), then stop, map the junction, and turn.
// Junction reverse/re-centering remains disabled.
int junctionDepartSamples = 0;
int chosenExit = 0;

bool junctionCandidateActive = false;
// Integrated side counts stay continuous when the active encoder changes.
float rightSideTicks = 0.0f;
float leftSideTicks = 0.0f;
float junctionStartRightTicks = 0.0f;
float junctionStartLeftTicks = 0.0f;
maze::Pose junctionCandidatePoint;
float junctionCandidateYawDeg = 0.0f;
uint32_t junctionAdvanceStartMs = 0;
uint32_t lastJunctionAdvancePrint = 0;

// Passive junction scanner: no pivot. Sample every 5 ms while passing the
// junction. Keep side evidence even if the pattern becomes all-black.
int junctionForwardSamples = 0;
bool junctionSawAllBlack = false;
uint32_t junctionSeenPatterns = 0;
uint16_t junctionLeftPatternSamples = 0;
uint16_t junctionRightPatternSamples = 0;
uint16_t junctionAllBlackSamples = 0;
float junctionAdvanceDistanceMm = 0.0f;
float lastLeftBranchEvidenceDistanceMm = -1.0f;
float lastRightBranchEvidenceDistanceMm = -1.0f;
constexpr float JUNCTION_SIDE_EVIDENCE_MAX_DISTANCE_MM = 120.0f;

uint32_t clearSince = 0;
uint32_t centerSince = 0;
float lostHeading = 0;
bool stopAfterReturn = false;
bool returnSawLine = false;
uint32_t sweepLegStart = 0;
uint32_t narrowApproachSince = 0;
uint32_t recoverySince = 0;

int correctionCandidateCount = 0;
int correctionCandidateDirection = 0;
int oppositeCount = 0;

bool turnLeftOldLine = false;
bool turnGapConfirmed = false;
int turnWhiteCount = 0;

uint32_t stateStart = 0;
uint32_t lastScanTime = 0;
uint32_t turnFinishedAt = 0;
uint32_t correctionStart = 0;
uint32_t directionChangedAt = 0;
uint32_t searchStart = 0;
uint32_t searchSweepMs = SEARCH_FIRST_SWEEP_MS;
bool searchingAfterTurn = false;
float turnSearchStartYaw = 0.0f;
uint32_t lostStart = 0;

uint32_t correctionCount = 0;
uint32_t correctionReversals = 0;
uint32_t failedCorrections = 0;

// ------------------------------------------------------------
bool narrowLine(uint8_t p) {
  return p == CENTER ||
         p == 0b10011 ||
         p == 0b11001 ||
         p == 0b10001;
}

// Motor control: preserved polarity
// ------------------------------------------------------------

void rightDrive(int speed) {
  speed = -constrain(speed, -255, 255);
  analogWrite(ENA, 0);

  if (speed > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  } else if (speed < 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
  }

  analogWrite(ENA, abs(speed));
}

void leftDrive(int speed) {
  speed = -constrain(speed, -255, 255);
  analogWrite(ENB, 0);

  if (speed > 0) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  } else if (speed < 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
  }

  analogWrite(ENB, abs(speed));
}

void setMotors(int right, int left) {
  right = constrain(right, -255, 255);
  left = constrain(left, -255, 255);

  if (right == rightPWM && left == leftPWM) {
    return;
  }

  rightPWM = right;
  leftPWM = left;

  rightDrive(right);
  leftDrive(left);
}

// Apply straight-forward trim only. Pivot turns and reverse maneuvers
// continue to use setMotors() directly and are not altered by this bias.
void driveForwardWithTrim(int basePwm) {
  const int right = constrain(basePwm + RIGHT_DRIVE_TRIM_PWM, 0, 255);
  const int left = constrain(basePwm, 0, 255);
  setMotors(right, left);
}

void stopCar() {
  setMotors(0, 0);
}

void moveForward() {
  driveForwardWithTrim(FORWARD_PWM);
}

int forwardSlew(int current, int target) {
  if (current <= 0) return target;

  if (current < target) {
    return min(current + STEER_PWM_STEP, target);
  }

  return max(current - STEER_PWM_STEP, target);
}

void steerForward(float error) {
  const int inner = fabsf(error) <= 0.6f
    ? STEER_GENTLE_INNER_PWM
    : STEER_MEDIUM_INNER_PWM;

  const int right = error > 0
    ? inner + RIGHT_DRIVE_TRIM_PWM
    : FORWARD_PWM + RIGHT_DRIVE_TRIM_PWM;

  const int left = error > 0
    ? FORWARD_PWM
    : inner;

  setMotors(
    forwardSlew(rightPWM, right),
    forwardSlew(leftPWM, left)
  );
}

void pivot(int direction, int speed) {
  if (direction > 0) {
    setMotors(-speed, speed);
  } else {
    setMotors(speed, -speed);
  }
}

// ------------------------------------------------------------
// Line sensors
// ------------------------------------------------------------

uint8_t readSensors() {
  uint8_t value = 0;

  for (int i = 0; i < 5; i++) {
    value = (value << 1) | digitalRead(SENSOR[i]);
  }

  return value;
}

int getLineDirection(uint8_t p) {
  const int weights[5] = {-2, -1, 0, 1, 2};

  int sum = 0;
  int count = 0;

  for (int i = 0; i < 5; i++) {
    if (((p >> (4 - i)) & 1) == 0) {
      sum += weights[i];
      count++;
    }
  }

  if (count == 0 || sum == 0) return 0;

  return sum > 0 ? 1 : -1;
}

float getLineError(uint8_t p) {
  const int weights[5] = {-2, -1, 0, 1, 2};

  float sum = 0;
  int count = 0;

  for (int i = 0; i < 5; i++) {
    if (((p >> (4 - i)) & 1) == 0) {
      sum += weights[i];
      count++;
    }
  }

  if (count == 0) return 0;

  return sum / count;
}

int correctionSpeed() {
  float error = fabsf(getLineError(pattern));

  if (error <= 0.6f) {
    return CORRECTION_NEAR_PWM;
  }

  if (error <= 1.3f) {
    return CORRECTION_MID_PWM;
  }

  return CORRECTION_FAR_PWM;
}

bool isNearCenter() {
  return pattern == CENTER ||
         pattern == 0b10111 ||
         pattern == 0b11101;
}

// ------------------------------------------------------------
// State and correction helpers
// ------------------------------------------------------------

float junctionCandidateMapYaw = 0.0f;

enum class MapObservationKind : uint8_t {
  Junction, TurnStarted, TurnCompleted, Corner
};

// Declare this explicitly so Arduino does not generate an earlier prototype.
void recordMapObservation(MapObservationKind kind, int action,
                          const maze::Pose &pose);
void recordObservedCorner(float yaw, const maze::Pose &pose);

struct MapObservation {
  maze::Pose pose;
  MapObservationKind kind;
  int8_t action;
  int8_t exits;
};

constexpr int MAP_OBSERVATION_CAPACITY = 128;
MapObservation mapObservations[MAP_OBSERVATION_CAPACITY];
uint32_t mapObservationCount = 0;
extern maze::Pose mapPose;
constexpr float MAP_CORNER_MIN_DEG = 55.0f;
maze::BendTrace tripBends;
float mapCornerReferenceYaw = 0.0f;
int mapCornerLineSamples = 0;

void recordMapObservation(MapObservationKind kind, int action,
                          const maze::Pose &pose) {
  MapObservation &entry =
    mapObservations[mapObservationCount % MAP_OBSERVATION_CAPACITY];
  entry = {pose, kind, int8_t(action), -1};
  ++mapObservationCount;
}

void recordObservedCorner(float yaw, const maze::Pose &pose) {
  const float delta = maze::toDeg(
    maze::wrap(maze::toRad(yaw - mapCornerReferenceYaw)));
  if (fabsf(delta) < MAP_CORNER_MIN_DEG) return;

  extern float approachBearing;
  approachBearing = maze::wrap(approachBearing + (delta > 0 ? 0.5f : -0.5f) * maze::PI_F);
  tripBends.append(delta > 0 ? -1 : 1);
  recordMapObservation(MapObservationKind::Corner, delta > 0 ? -1 : 1, pose);
  // Reference the next orthogonal corridor so one bend is recorded once.
  mapCornerReferenceYaw += delta > 0 ? 90.0f : -90.0f;
}

void changeState(RobotState next, uint32_t now) {
  if (next != TRACK || state != TRACK) narrowApproachSince = 0;
  if (next != TRACK) mapCornerLineSamples = 0;
  if (next == TRACK && (state == TURNING || state == UTURN)) {
    recordMapObservation(MapObservationKind::TurnCompleted,
                         state == UTURN ? 2 : turnDirection, mapPose);
    mapCornerReferenceYaw = encoderYawDeg;
  }
  if (next == TRACK && state == UTURN && stopAfterReturn) {
    next = FINISHED;
    stopAfterReturn = false;
    stopCar();
  }
  state = next;
  stateStart = now;
  centeredCount = 0;
}

bool stableCenter() {
  if (pattern == CENTER) {
    if (centeredCount < CENTER_SAMPLES) {
      centeredCount++;
    }
  } else {
    centeredCount = 0;
  }

  return centeredCount >= CENTER_SAMPLES;
}

void resumeTracking(uint32_t now) {
  if (searchingAfterTurn) {
    recordMapObservation(MapObservationKind::TurnCompleted, turnDirection, mapPose);
    mapCornerReferenceYaw = encoderYawDeg;
  }
  searchingAfterTurn = false;
  stopCar();

  cornerCount = 0;
  pendingCorner = 0;
  correctionCandidateCount = 0;
  correctionCandidateDirection = 0;
  oppositeCount = 0;

  lostStart = 0;
  turnFinishedAt = now;
  recoverySince = 0;

  changeState(TRACK, now);
}

void startCorrection(int direction, uint32_t now) {
  correctionDirection = direction;
  lastDirection = direction;

  correctionStart = now;
  directionChangedAt = now;
  oppositeCount = 0;
  correctionCount++;

  stopCar();
  changeState(BRAKE_CORRECTION, now);
}

void reverseCorrection(uint32_t now) {
  stopCar();

  correctionDirection = -correctionDirection;
  lastDirection = correctionDirection;

  correctionStart = now;
  directionChangedAt = now;
  oppositeCount = 0;
  correctionReversals++;

  changeState(BRAKE_CORRECTION, now);
}

struct Snapshot {
  uint32_t ticks[4] = {};
  uint32_t invalid[4] = {};
};
Snapshot snapshot();

// Active 90-degree turn diagnostics. Capture raw quadrature counters so that
// a timeout can distinguish a motor/encoder stall from missed line detection.
Snapshot turnEncoderStart;
float turnProgressAngle = 0.0f;
uint32_t turnProgressAt = 0;
uint32_t turnLineCandidateAt = 0;
uint32_t turnLastDebugAt = 0;

float selectedTurnStartHeading = 0.0f;
bool irTurnFallback = false;
int turnLateEdgeSide = 0;
uint8_t turnLateEdgePattern = WHITE;
bool turnLateMovedInward = false;
bool turnLateAlign = false;
uint32_t turnLateAlignStarted = 0;
uint32_t irTurnFallbackStarted = 0;
float turnStartRightTicks = 0.0f;
float turnStartLeftTicks = 0.0f;
extern maze::Pose mapPose;

void startTurn(int direction, uint32_t now) {
  turnDirection = direction;
  turnSearchStartYaw = encoderYawDeg;
  irTurnFallback = false;
  turnLateEdgeSide = 0;
  turnLateEdgePattern = WHITE;
  turnLateMovedInward = false;
  turnLateAlign = false;
  selectedTurnStartHeading = mapPose.h;
  turnStartRightTicks = rightSideTicks;
  turnStartLeftTicks = leftSideTicks;
  turnEncoderStart = snapshot();
  turnProgressAngle = 0.0f;
  turnProgressAt = now;
  turnLineCandidateAt = 0;
  turnLastDebugAt = now;
  lastDirection = direction;

  turnGapConfirmed = false;
  turnWhiteCount = 0;
  turnLeftOldLine = false;

  junctionArmed = false;
  centerSince = 0;

  stopCar();
  recordMapObservation(MapObservationKind::TurnStarted, direction, mapPose);
  changeState(TURNING, now);
  pivot(turnDirection, 187);

  mazeLog.printf("TURN START: %s; encoder 70-125deg, stable 11011 or offset center; torque-aware PWM\n",
                 direction > 0 ? "RIGHT" : "LEFT");
}

char lastRoute[100] = "";
char routeHistory[16][100] = {};
uint32_t routeCount = 0;
const char *lastFaultMessage = nullptr;

void navigationFault(const char *message, uint32_t now) {
  lastFaultMessage = message;
  stopCar();
  changeState(FAULT, now);

  mazeLog.println(message);
  mazeLog.println("FAULT STOP: reposition robot, then send 1 to retry");
}

// ------------------------------------------------------------
// Four quadrature encoders
// ------------------------------------------------------------

// Wheel order: FR, RR, FL, RL.
// Physical wiring: FR=8/9, RR=10/11, FL=12/13, RL=15/16.
constexpr uint8_t ENC_A[4] = {8, 10, 12, 15};
constexpr uint8_t ENC_B[4] = {9, 11, 13, 16};

// Switch to a moving rear encoder after a short gap in front pulses.
constexpr uint32_t ENCODER_FALLBACK_MS = 80;

constexpr int8_t ENCODER_SIGN[4] = {-1, 1, -1, -1};

const char *const STATE_NAME[] = {
  "STARTUP",
  "TRACK",
  "BRAKE_CORRECTION",
  "CORRECTING",
  "TURNING",
  "LOST_SEARCH",
  "SEARCH_BRAKE",
  "FINISHED",
  "UTURN",
  "FAULT",
  "JUNCTION_ADVANCE",
  "JUNCTION_DEPART",
  "TURN_PAUSE",
  "JUNCTION_SETTLE",
  "LINE_SWEEP", "PROBE_BLACK", "FINISH_VERIFY", "WHITE_WAIT"
};

const char *const WHEEL_NAME[4] = {
  "FR", "RR", "FL", "RL"
};

// Preserved encoder geometry from the uploaded sketch.
constexpr float ENCODER_TICKS_PER_WHEEL_REV = 1560.0f;
constexpr float JUNCTION_ADVANCE_TARGET_TICKS =
  ENCODER_TICKS_PER_WHEEL_REV * 0.25f; // 390 counts = 90 wheel degrees
constexpr float MM_PER_TICK = maze::PI_F * 65.0f /
  ENCODER_TICKS_PER_WHEEL_REV;
constexpr float TRACK_MM = 150.0f;
constexpr float SENSOR_OFFSET_MM = 60.0f;
constexpr float NODE_MATCH_MM = 60.0f;
constexpr uint32_t STALL_MS = 800;

portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

struct EncoderData {
  volatile uint32_t ticks = 0;
  volatile uint32_t invalid = 0;
  volatile uint8_t previous = 0;
  uint8_t index = 0;
};

EncoderData enc[4];

DRAM_ATTR const int8_t ISR_TABLE[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

void IRAM_ATTR encoderISR(void *arg) {
  EncoderData *v = static_cast<EncoderData *>(arg);

  portENTER_CRITICAL_ISR(&encoderMux);

  const uint32_t levels = REG_READ(GPIO_IN_REG);

  const uint8_t now = uint8_t(
    (((levels >> ENC_A[v->index]) & 1u) << 1) |
    ((levels >> ENC_B[v->index]) & 1u)
  );

  if ((now ^ v->previous) == 3) {
    ++v->invalid;
  }

  const int8_t d = ISR_TABLE[(v->previous << 2) | now];

  v->ticks += uint32_t(int32_t(d));
  v->previous = now;

  portEXIT_CRITICAL_ISR(&encoderMux);
}

Snapshot snapshot() {
  Snapshot s;

  portENTER_CRITICAL(&encoderMux);

  for (int i = 0; i < 4; ++i) {
    s.ticks[i] = enc[i].ticks;
    s.invalid[i] = enc[i].invalid;
  }

  portEXIT_CRITICAL(&encoderMux);

  return s;
}

// ------------------------------------------------------------
// Odometry and map data
// ------------------------------------------------------------

maze::Graph routeMap;
maze::Pose mapPose;
maze::Pose junctionPoint;
maze::Pose lastLineLocation;

Snapshot mapPrevious;

// Distance uses the active encoder on each side. Forward and reverse
// travel add to the cumulative path length; in-place pivots add ~0 cm.
float totalDistanceMm = 0.0f;
float segmentDistanceMm = 0.0f;
uint32_t lastLiveMapPrint = 0;
uint32_t lastDistancePrint = 0;
uint32_t mapHistoryCount = 0;
int currentNode = 0;
bool finishRequested = false;

uint32_t wheelProgress[4];
uint32_t driveStartedAt[2];
int previousDriveSign[2];
bool wheelSeenMoving[4];
bool encoderWarning[4];
bool sideEstimateActive = false;

int departureNode = 0;
int departurePort = 0;
int finishNode = -1;

float approachBearing = 0;

bool deadEndCandidate = false;

void beginEncoders() {
  for (int i = 0; i < 4; ++i) {
    enc[i].index = i;

    pinMode(ENC_A[i], INPUT_PULLUP);
    pinMode(ENC_B[i], INPUT_PULLUP);

    enc[i].previous =
      (digitalRead(ENC_A[i]) << 1) |
      digitalRead(ENC_B[i]);

    attachInterruptArg(
      ENC_A[i], encoderISR, &enc[i], CHANGE
    );

    attachInterruptArg(
      ENC_B[i], encoderISR, &enc[i], CHANGE
    );
  }
}

maze::Pose sensorLocation();

maze::Pose sensorLocation() {
  maze::Pose point = mapPose;

  point.x += SENSOR_OFFSET_MM * std::cos(mapPose.h);
  point.y += SENSOR_OFFSET_MM * std::sin(mapPose.h);

  return point;
}

void resetMap(uint32_t now) {
  tripBends = {};
  routeMap.clear();
  mapObservationCount = 0;
  mapCornerReferenceYaw = encoderYawDeg;
  mapCornerLineSamples = 0;
  mapPose = maze::Pose{};

  mapPrevious = snapshot();
  rightSideTicks = leftSideTicks = 0.0f;
  sideEstimateActive = false;

  for (int i = 0; i < 4; ++i) {
    wheelProgress[i] = now;
    wheelSeenMoving[i] = false;
    encoderWarning[i] = false;
  }

  for (int side = 0; side < 2; ++side) {
    previousDriveSign[side] = 0;
    driveStartedAt[side] = now;
  }

  approachBearing = 0;

  const maze::Pose start = sensorLocation();

  departureNode = routeMap.add(
    start.x, start.y, &approachBearing, 1, true, 0
  );

  departurePort = 0;
  finishNode = -1;
  currentNode = departureNode;
  mapHistoryCount = 0;
  lastLineLocation = start;

  deadEndCandidate = false;
}

bool updateEncoderPose(uint32_t now) {
  const Snapshot counts = snapshot();
  const int command[2] = {rightPWM, leftPWM};
  float sideDelta[2] = {};
  float wheelDelta[4] = {};


  for (int side = 0; side < 2; ++side) {
    const int front = side * 2;
    const int rear = front + 1;
    const int direction = (command[side] > 0) - (command[side] < 0);
    if (direction != previousDriveSign[side]) {
      driveStartedAt[side] = now;
      wheelSeenMoving[front] = wheelSeenMoving[rear] = false;
      previousDriveSign[side] = direction;
    }

    for (int i = front; i <= rear; ++i) {
      wheelDelta[i] = maze::signedCounts(counts.ticks[i], mapPrevious.ticks[i])
                      * ENCODER_SIGN[i];
      if (wheelDelta[i] * direction > 0) {
        wheelSeenMoving[i] = true;
        wheelProgress[i] = now;
      }
    }

    const bool frontFresh = wheelSeenMoving[front] &&
                            now - wheelProgress[front] < ENCODER_FALLBACK_MS;
    const bool rearFresh = wheelSeenMoving[rear] &&
                           now - wheelProgress[rear] < ENCODER_FALLBACK_MS;
    sideDelta[side] = !frontFresh && rearFresh ? wheelDelta[rear]
                                               : wheelDelta[front];

    const bool driveSettled = direction != 0 &&
                              now - driveStartedAt[side] >= STALL_MS;
    for (int i = front; i <= rear; ++i) {
      if (!driveSettled) continue;
      const bool missing = !wheelSeenMoving[i] ||
                           now - wheelProgress[i] >= STALL_MS;
      if (missing != encoderWarning[i]) {
        encoderWarning[i] = missing;
        mazeLog.printf("ENCODER %s: %s\n", WHEEL_NAME[i],
                      missing ? "no motion in commanded direction" : "motion restored");
      }
    }

  }

  rightSideTicks += sideDelta[0];
  leftSideTicks += sideDelta[1];
  const float rightTravel = sideDelta[0] * MM_PER_TICK;
  const float leftTravel = sideDelta[1] * MM_PER_TICK;
  const float centerTravel = (rightTravel + leftTravel) * 0.5f;
  totalDistanceMm += std::fabs(centerTravel);
  segmentDistanceMm += std::fabs(centerTravel);

  encoderYawDeg += maze::toDeg(
    (rightTravel - leftTravel) / TRACK_MM
  );

  mapPrevious = counts;

  maze::integrate(
    mapPose,
    leftTravel,
    rightTravel,
    TRACK_MM
  );

  return true;
}

// ------------------------------------------------------------
// Serial map: live position + junction history + distance
// ------------------------------------------------------------

maze::Pose sensorLocation();

void printDistanceLine(const char *tag) {
  const maze::Pose robot = sensorLocation();
  mazeLog.printf(
    "DIST %s total=%.1f cm segment=%.1f cm pose=(%.0f,%.0f) mm heading=%.1f deg\n",
    tag,
    totalDistanceMm / 10.0f,
    segmentDistanceMm / 10.0f,
    robot.x,
    robot.y,
    maze::toDeg(mapPose.h)
  );
}

void drawAsciiMap(const char *title, bool includeNodeDetails) {
  if (routeMap.nodeCount <= 0) return;

  // The map is a topological layout: corridors are drawn orthogonally
  // from the discovered graph, so encoder drift does not make diagonal dots.
  constexpr int rows = 19;
  constexpr int cols = 39;
  constexpr float MAP_EDGE_EST_MM = 300.0f;

  char plot[rows][cols + 1];
  int gridX[maze::MAX_NODES] = {};
  int gridY[maze::MAX_NODES] = {};
  bool placed[maze::MAX_NODES] = {};
  int16_t queue[maze::MAX_NODES] = {};

  for (int y = 0; y < rows; ++y) {
    std::memset(plot[y], ' ', cols);
    plot[y][cols] = '\0';
  }

  const int8_t stepX[4] = {1, 0, -1, 0};
  // Bearings use positive Y for a left turn. pixelY flips Y for terminal rows.
  const int8_t stepY[4] = {0, 1, 0, -1};

  auto directionIndex = [](float bearing) -> int {
    int direction = int(std::lround(
      maze::wrap(bearing) / (maze::PI_F * 0.5f)
    ));
    direction %= 4;
    if (direction < 0) direction += 4;
    return direction;
  };

  // Lay out the connected graph from the start. Each discovered corridor
  // advances one topological cell in the direction recorded at its port.
  int head = 0;
  int tail = 0;
  placed[0] = true;
  queue[tail++] = 0;

  while (head < tail) {
    const int nodeIndex = queue[head++];

    for (int p = 0; p < routeMap.nodes[nodeIndex].count; ++p) {
      const int edgeIndex = routeMap.nodes[nodeIndex].ports[p].edge;
      if (edgeIndex < 0) continue;

      int other = -1;
      int otherPort = -1;
      if (!routeMap.opposite(
            edgeIndex, nodeIndex, p, other, otherPort
          )) {
        continue;
      }

      if (placed[other]) continue;

      const int direction = directionIndex(
        routeMap.nodes[nodeIndex].ports[p].bearing
      );

      // Avoid placing two separate nodes on the same layout cell.
      int distanceCells = 1;
      int candidateX = 0;
      int candidateY = 0;

      for (; distanceCells <= maze::MAX_NODES; ++distanceCells) {
        candidateX =
          gridX[nodeIndex] + stepX[direction] * distanceCells;
        candidateY =
          gridY[nodeIndex] + stepY[direction] * distanceCells;

        bool occupied = false;
        for (int k = 0; k < routeMap.nodeCount; ++k) {
          if (
            placed[k] &&
            k != other &&
            gridX[k] == candidateX &&
            gridY[k] == candidateY
          ) {
            occupied = true;
            break;
          }
        }

        if (!occupied) break;
      }

      gridX[other] = candidateX;
      gridY[other] = candidateY;
      placed[other] = true;

      if (tail < maze::MAX_NODES) {
        queue[tail++] = int16_t(other);
      }
    }
  }

  // Include the live robot position along the currently selected corridor.
  int robotNode = departureNode;
  if (robotNode < 0 || robotNode >= routeMap.nodeCount) {
    robotNode = currentNode;
  }
  if (robotNode < 0 || robotNode >= routeMap.nodeCount) robotNode = 0;

  float robotGridX = float(gridX[robotNode]);
  float robotGridY = float(gridY[robotNode]);

  if (
    state != FINISHED &&
    state != FAULT &&
    departurePort >= 0 &&
    departurePort < routeMap.nodes[robotNode].count
  ) {
    const int direction = directionIndex(
      routeMap.nodes[robotNode].ports[departurePort].bearing
    );

    const float progress = maze::clamp(
      segmentDistanceMm / MAP_EDGE_EST_MM,
      0.0f,
      0.90f
    );

    robotGridX += float(stepX[direction]) * progress;
    robotGridY += float(stepY[direction]) * progress;
  }

  int minGX = 0;
  int maxGX = 0;
  int minGY = 0;
  int maxGY = 0;
  bool havePoint = false;

  for (int i = 0; i < routeMap.nodeCount; ++i) {
    if (!placed[i]) continue;

    if (!havePoint) {
      minGX = maxGX = gridX[i];
      minGY = maxGY = gridY[i];
      havePoint = true;
    } else {
      minGX = std::min(minGX, gridX[i]);
      maxGX = std::max(maxGX, gridX[i]);
      minGY = std::min(minGY, gridY[i]);
      maxGY = std::max(maxGY, gridY[i]);
    }
  }

  if (!havePoint) return;

  const float spanX = float(std::max(1, maxGX - minGX));
  const float spanY = float(std::max(1, maxGY - minGY));
  const float fitX = float(cols - 5) / spanX;
  const float fitY = float(rows - 5) / spanY;
  float cellScale = std::min(fitX, fitY);
  cellScale = maze::clamp(cellScale, 0.65f, 4.0f);

  const int usedWidth = int(std::lround(spanX * cellScale)) + 1;
  const int usedHeight = int(std::lround(spanY * cellScale)) + 1;
  const int offsetX = std::max(1, (cols - usedWidth) / 2);
  const int offsetY = std::max(1, (rows - usedHeight) / 2);

  auto pixelX = [&](float x) -> int {
    return int(maze::clamp(
      std::lround((x - float(minGX)) * cellScale) + offsetX,
      1,
      cols - 2
    ));
  };

  auto pixelY = [&](float y) -> int {
    return int(maze::clamp(
      std::lround((float(maxGY) - y) * cellScale) + offsetY,
      1,
      rows - 2
    ));
  };

  auto putCell = [&](int x, int y, char value) {
    if (x < 1 || x >= cols - 1 || y < 1 || y >= rows - 1) return;

    char &old = plot[y][x];

    if (old == ' ') {
      old = value;
    } else if (old == '+' || value == '+') {
      old = '+';
    } else if (
      (old == '-' && value == '|') ||
      (old == '|' && value == '-')
    ) {
      old = '+';
    }
  };

  auto drawHorizontal = [&](int x1, int x2, int y) {
    const int lo = std::min(x1, x2);
    const int hi = std::max(x1, x2);
    for (int x = lo; x <= hi; ++x) putCell(x, y, '-');
  };

  auto drawVertical = [&](int y1, int y2, int x) {
    const int lo = std::min(y1, y2);
    const int hi = std::max(y1, y2);
    for (int y = lo; y <= hi; ++y) putCell(x, y, '|');
  };

  // Draw every known corridor. Tree edges are straight; loop-closing edges
  // are routed with one orthogonal elbow to keep the diagram readable.
  for (int e = 0; e < routeMap.edgeCount; ++e) {
    const maze::Edge &edge = routeMap.edges[e];
    if (
      edge.a < 0 || edge.a >= routeMap.nodeCount ||
      edge.b < 0 || edge.b >= routeMap.nodeCount ||
      !placed[edge.a] || !placed[edge.b]
    ) {
      continue;
    }

    const int x1 = pixelX(float(gridX[edge.a]));
    const int y1 = pixelY(float(gridY[edge.a]));
    const int x2 = pixelX(float(gridX[edge.b]));
    const int y2 = pixelY(float(gridY[edge.b]));

    const int direction = directionIndex(
      routeMap.nodes[edge.a].ports[edge.pa].bearing
    );

    if (direction == 0 || direction == 2) {
      drawHorizontal(x1, x2, y1);
      drawVertical(y1, y2, x2);
    } else {
      drawVertical(y1, y2, x1);
      drawHorizontal(x1, x2, y2);
    }

    if (x1 != x2 && y1 != y2) {
      const int elbowX = (direction == 0 || direction == 2) ? x2 : x1;
      const int elbowY = (direction == 0 || direction == 2) ? y1 : y2;
      putCell(elbowX, elbowY, '+');
    }
  }

  // Draw every untried exit as a '?' stub. This makes candidate branches,
  // including a possible forward exit at a 00000 junction, visible before
  // the robot has physically explored and connected that corridor.
  for (int i = 0; i < routeMap.nodeCount; ++i) {
    if (!placed[i]) continue;

    const maze::Node &node = routeMap.nodes[i];

    for (int port = 0; port < node.count; ++port) {
      if (node.ports[port].edge >= 0) continue;

      const int direction = directionIndex(node.ports[port].bearing);
      const int stubX = pixelX(
        float(gridX[i]) + float(stepX[direction])
      );
      const int stubY = pixelY(
        float(gridY[i]) + float(stepY[direction])
      );

      putCell(stubX, stubY, '?');
    }
  }

  // Draw nodes on top of corridors.
  for (int i = 0; i < routeMap.nodeCount; ++i) {
    if (!placed[i]) continue;

    const maze::Node &node = routeMap.nodes[i];
    const char symbol =
      i == 0 ? 'S' :
      i == finishNode ? 'F' :
      node.deadEnd ? 'D' :
      '+';

    plot[pixelY(float(gridY[i]))][pixelX(float(gridX[i]))] = symbol;
  }

  // Draw the robot last so it remains visible while moving between nodes.
  plot[pixelY(robotGridY)][pixelX(robotGridX)] = '@';

  mazeLog.println();
  mazeLog.printf("========== %s ==========\n", title);
  mazeLog.printf(
    "NODES=%d CORRIDORS=%d UNTRIED=%d CURRENT_NODE=%d\n",
    routeMap.nodeCount,
    routeMap.edgeCount,
    routeMap.unexplored(),
    currentNode
  );

  // Outer rectangle is a display frame, not a claim about the physical maze wall.
  mazeLog.print('+');
  for (int x = 0; x < cols; ++x) mazeLog.print('-');
  mazeLog.println('+');

  for (int y = 0; y < rows; ++y) {
    mazeLog.print('|');
    mazeLog.print(plot[y]);
    mazeLog.println('|');
  }

  mazeLog.print('+');
  for (int x = 0; x < cols; ++x) mazeLog.print('-');
  mazeLog.println('+');

  if (includeNodeDetails) {
    for (int i = 0; i < routeMap.nodeCount; ++i) {
      const maze::Node &node = routeMap.nodes[i];
      mazeLog.printf(
        "N%d %c visits=%u exits=%u%s\n",
        i,
        i == 0 ? 'S' :
        i == finishNode ? 'F' :
        node.deadEnd ? 'D' : '+',
        node.visits,
        node.count,
        node.deadEnd ? " CLOSED" : ""
      );
    }

    for (int e = 0; e < routeMap.edgeCount; ++e) {
      const maze::Edge &edge = routeMap.edges[e];
      mazeLog.printf(
        "E%d N%d<->N%d traversals=%u length=%.1fmm\n",
        e,
        edge.a,
        edge.b,
        edge.traversals,
        edge.length
      );
    }
  }

  mazeLog.println("LEGEND: @ robot  S start  F finish  + junction  D dead-end  ? untried exit");
  mazeLog.println("NOTE: known corridors may be used for backtracking; explored exits are not selected again.");
  printDistanceLine(title);
}
void printRouteMap() {
  ++mapHistoryCount;
  char title[40];
  snprintf(title, sizeof(title), "MAP HISTORY #%lu", (unsigned long)mapHistoryCount);
  drawAsciiMap(title, true);
}

void printMapObservations(uint32_t limit) {
  const uint32_t shown = min(mapObservationCount, limit);
  if (!shown) return;
  mazeLog.printf("MAP OBSERVATIONS: latest %lu of %lu\n",
                (unsigned long)shown, (unsigned long)mapObservationCount);
  for (uint32_t i = mapObservationCount - shown; i < mapObservationCount; ++i) {
    const MapObservation &entry = mapObservations[i % MAP_OBSERVATION_CAPACITY];
    const char *label = entry.kind == MapObservationKind::Junction ? "JUNCTION" :
                        entry.kind == MapObservationKind::TurnStarted ? "TURN START" :
                        entry.kind == MapObservationKind::TurnCompleted ? "TURN COMPLETE" :
                        "CORNER";
    mazeLog.printf("#%lu %s (%+.0f,%+.0f) mm", (unsigned long)(i + 1),
                  label, entry.pose.x, entry.pose.y);
    if (entry.kind == MapObservationKind::Junction) {
      if (entry.exits < 0) {
        mazeLog.println(" scan unfinished");
      } else {
        mazeLog.printf(" L=%d F=%d R=%d B=%d\n", bool(entry.exits & 1),
                      bool(entry.exits & 2), bool(entry.exits & 4),
                      bool(entry.exits & 8));
      }
    } else {
      mazeLog.println(entry.action == -1 ? " LEFT" :
                     entry.action == 1 ? " RIGHT" : " U-TURN");
    }
  }
}

void printLiveMap() {
  drawAsciiMap("LIVE MAP", false);
  if (mazeLog.availableForWrite() >= 120) printMapObservations(2);
}

void updateSerialTelemetry(uint32_t now) {
  if (state == FINISHED || state == FAULT) return;

  if (now - lastDistancePrint >= DISTANCE_PRINT_INTERVAL_MS) {
    lastDistancePrint = now;
    printDistanceLine("LIVE");
  }

  const uint32_t mapInterval = bleConnected.load()
    ? BLE_LIVE_MAP_INTERVAL_MS : LIVE_MAP_INTERVAL_MS;
  if (now - lastLiveMapPrint >= mapInterval) {
    lastLiveMapPrint = now;
    printLiveMap();
  }
}

// ------------------------------------------------------------
// Map matching and exploration
// ------------------------------------------------------------

// Match this scan in map coordinates. Stage newly observed ports so
// evaluating a candidate never modifies the graph.
bool alignScan(const maze::Node &node, const float *bearings, int count,
               int *ports, int &shared);
bool alignScan(const maze::Node &node, const float *bearings, int count,
               int *ports, int &shared) {
  unsigned used = 0;
  int next = node.count;
  shared = 0;
  for (int i = 0; i < count; ++i) {
    int p = 0;
    while (p < node.count &&
           fabsf(maze::wrap(node.ports[p].bearing - bearings[i])) >= maze::toRad(30)) ++p;
    if (p == node.count) p = next++;
    else ++shared;
    if (p >= maze::MAX_PORTS || (used & (1u << p))) return false;
    ports[i] = p;
    used |= 1u << p;
  }
  return true;
}

int mapArrival(
  const maze::Pose &point,
  bool marker,
  bool deadEnd,
  uint32_t now
);

int mapArrival(
  const maze::Pose &point,
  bool marker,
  bool deadEnd,
  uint32_t now
) {
  stopCar();

  if (finishRequested) {
    marker = true;
    finishRequested = false;
    mazeLog.println("FINISH MARK REQUESTED: marking this arrival as F");
  }

  const float arrivalBearing = approachBearing;

  if (marker || deadEnd) {
    encoderReturnTargetDeg =
      (deadEnd
        ? encoderLastLineYawDeg
        : encoderJunctionEntryYawDeg) + 180.0f;
  }

  float bearings[4] = {
    maze::wrap(arrivalBearing + maze::PI_F)
  };

  int actions[4] = {2};
  int count = 1;

  if (!marker && !deadEnd) {
    // Explore LEFT, then RIGHT, then the FORWARD candidate.
    // The incoming corridor is the BEHIND port and is not a new branch.
    if (exitRight) {
      bearings[count] = maze::wrap(
        arrivalBearing - maze::PI_F * 0.5f
      );

      actions[count++] = 1;
    }

    if (exitLeft) {
      bearings[count] = maze::wrap(
        arrivalBearing + maze::PI_F * 0.5f
      );

      actions[count++] = -1;
    }

    if (exitForward) {
      bearings[count] = arrivalBearing;
      actions[count++] = 0;
    }
  }

  // CRITICAL: a 00000 patch can be a T or four-way junction. Never
  // manufacture a dead end from an incomplete black-sensor scan.
  // A true terminal dead end is handled by returnFromLineEnd() separately.
  if (!marker && !deadEnd && count == 1) {
    navigationFault("JUNCTION UNRESOLVED: no verified L/F/R exits; NOT a dead end", now);
    return 2;
  }

  const int knownEdge =
    routeMap.nodes[departureNode].ports[departurePort].edge;

  int target = -1;
  int incoming = 0;
  int ports[4];
  bool createdNode = false;
  int shared = 0;

  if (knownEdge >= 0) {
    // BACKTRACKING: the graph tells us which node is at the far endpoint.
    // Raw odometry is not a dependable node ID after pivots/wheel slip.
    if (!routeMap.opposite(knownEdge, departureNode, departurePort, target, incoming) ||
        !routeMap.validPort(target, incoming)) {
      navigationFault("MAP: broken corridor link", now);
      return 2;
    }

    const auto &expected = routeMap.nodes[target];
    const auto &edge = routeMap.edges[knownEdge];
    const float errorMm = maze::distance(point.x, point.y, expected.x, expected.y);
    const float firstTrip = edge.firstTripMm;
    const bool reverse = edge.b == departureNode && edge.pb == departurePort;
    const bool bendsMatch = edge.bends.matches(tripBends, reverse);

    // A known start reached from its sole corridor remains the START node,
    // even if its black circle is only partly detected on the return.
    if (target == 0 && !marker) {
      marker = true;
      deadEnd = false;
    }

    // Align the scan's incoming port to the endpoint of the known edge.
    // Relative left/forward/right exit geometry is then checked against
    // stored ports; no position-based guess is used for node identity.
    const float rotation = maze::wrap(expected.ports[incoming].bearing - bearings[0]);
    for (int i = 0; i < count; ++i) bearings[i] = maze::wrap(bearings[i] + rotation);

    const bool scanAligned = alignScan(expected, bearings, count, ports, shared);
    const bool incomingMatched = scanAligned && ports[0] == incoming;
    const bool enoughExits = incomingMatched &&
        (expected.count == 1 ? shared >= 1 : shared >= 2);
    const bool plausibleLength = firstTrip > 25.0f && segmentDistanceMm > 25.0f &&
        fabsf(segmentDistanceMm - firstTrip) <= std::max(220.0f, firstTrip * 0.42f);
    const bool bendsAvailable = edge.bends.count || tripBends.count;
    const bool strongBendContradiction = bendsAvailable && !bendsMatch &&
        !edge.bends.overflow && !tripBends.overflow;
    int newlyClaimedPorts = 0;
    if (scanAligned) {
      for (int i = 0; i < count; ++i) newlyClaimedPorts += ports[i] >= expected.count;
    }

    const char *reason = nullptr;
    if (marker != expected.marker) reason = "marker mismatch";
    else if (deadEnd != expected.deadEnd) reason = "dead-end mismatch";
    else if (!incomingMatched) reason = "incoming port mismatch";
    else if (!enoughExits) reason = "incomplete junction scan";
    else if (!plausibleLength) reason = "corridor length inconsistent";
    else if (strongBendContradiction) reason = "corridor bends differ";
    else if (newlyClaimedPorts > 0 && errorMm > 250.0f)
      reason = "unverified extra exit";

    if (reason) {
      static char detail[160];
      snprintf(detail, sizeof(detail),
        "MAP REVIEW N%d->N%d %s: offset=%.0fmm trip=%.0f/%.0fmm shared=%d/%d",
        departureNode, target, reason, errorMm, segmentDistanceMm, firstTrip,
        shared, expected.count);
      navigationFault(detail, now);  // fail closed, never invent a node
      return 2;
    }

    // Geometry can be wildly inaccurate but a known edge, compatible
    // observed exits, and plausible path length corroborate the return.
    if (errorMm > NODE_MATCH_MM) {
      mazeLog.printf(
        "MAP VERIFIED BACKTRACK N%d->N%d: drift=%.0fmm trip=%.0f/%.0fmm shared=%d/%d; position corrected\n",
        departureNode, target, errorMm, segmentDistanceMm, firstTrip,
        shared, expected.count);
    }
  } else {
    bool incompatibleNearby = false;

    for (int n = 0; n < routeMap.nodeCount; ++n) {
      const maze::Node &node = routeMap.nodes[n];

      if (
        maze::distance(point.x, point.y, node.x, node.y) >
        NODE_MATCH_MM
      ) {
        continue;
      }

      int candidatePorts[4];

      if (
        node.marker != marker ||
        node.deadEnd != deadEnd ||
        !alignScan(node, bearings, count, candidatePorts, shared) || shared == 0 ||
        node.ports[candidatePorts[0]].edge >= 0 ||
        (n == departureNode &&
         candidatePorts[0] == departurePort)
      ) {
        incompatibleNearby = true;
        continue;
      }

      if (target >= 0) {
        navigationFault("MAP: ambiguous junction revisit", now);
        return 2;
      }

      target = n;

      for (int i = 0; i < count; ++i) {
        ports[i] = candidatePorts[i];
      }
    }

    // Retry a complete junction scan against each free incoming port.
    // Require one unique alignment within half a right angle of odometry.
    if (incompatibleNearby && target < 0 && count >= 3 && !marker && !deadEnd) {
      float acceptedRotation = 0;
      for (int n = 0; n < routeMap.nodeCount; ++n) {
        const auto &candidate = routeMap.nodes[n];
        if (candidate.marker || candidate.deadEnd || candidate.count != count ||
            maze::distance(point.x, point.y, candidate.x, candidate.y) > NODE_MATCH_MM) continue;
        for (int p = 0; p < candidate.count; ++p) {
          if (candidate.ports[p].edge >= 0 || (n == departureNode && p == departurePort)) continue;
          const float rotation = maze::wrap(candidate.ports[p].bearing - bearings[0]);
          if (fabsf(rotation) >= maze::toRad(45)) continue;
          float aligned[4];
          int matched[4];
          for (int i = 0; i < count; ++i) aligned[i] = maze::wrap(bearings[i] + rotation);
          if (!alignScan(candidate, aligned, count, matched, shared) ||
              shared != count || matched[0] != p) continue;
          if (target >= 0) {
            navigationFault("MAP: ambiguous rotated junction revisit", now);
            return 2;
          }
          target = n;
          acceptedRotation = rotation;
          for (int i = 0; i < count; ++i) ports[i] = matched[i];
        }
      }
      if (target >= 0) {
        for (int i = 0; i < count; ++i) bearings[i] = maze::wrap(bearings[i] + acceptedRotation);
        mazeLog.printf("MAP: matched revisit N%d with heading correction %.1f deg\n",
                       target, maze::toDeg(acceptedRotation));
      }
    }

    // Close a loop from a new corridor when odometry missed the normal
    // radius but the complete observed junction matches one known junction.
    if (target < 0 && count >= 3 && !marker && !deadEnd) {
      constexpr float loopRadiusMm = 150.0f;
      for (int n = 0; n < routeMap.nodeCount; ++n) {
        const auto &candidate = routeMap.nodes[n];
        if (candidate.marker || candidate.deadEnd || candidate.count != count ||
            maze::distance(point.x, point.y, candidate.x, candidate.y) > loopRadiusMm)
          continue;
        int matched[4];
        if (!alignScan(candidate, bearings, count, matched, shared) || shared != count)
          continue;
        if (candidate.ports[matched[0]].edge >= 0 ||
            (n == departureNode && matched[0] == departurePort)) continue;
        if (target >= 0) {
          navigationFault("MAP: multiple plausible loop closures", now);
          return 2;
        }
        target = n;
        for (int i = 0; i < count; ++i) ports[i] = matched[i];
      }
    }

    if (incompatibleNearby && target < 0) {
      navigationFault("MAP: nearby node has incompatible exits", now);
      return 2;
    }

    const maze::Node &origin = routeMap.nodes[departureNode];

    const float length = maze::distance(
      point.x, point.y, origin.x, origin.y
    );

    if (target < 0) {
      target = routeMap.add(
        point.x, point.y, bearings, count, marker, 0
      );

      if (target < 0) {
        navigationFault("MAP: node capacity reached", now);
        return 2;
      }

      createdNode = true;

      for (int i = 0; i < count; ++i) {
        ports[i] = i;
      }
    }

    incoming = ports[0];
    // Install staged ports before connect validates its endpoints.
    for (int i = 0; i < count; ++i) {
      auto &matched = routeMap.nodes[target];
      if (ports[i] == matched.count) matched.ports[matched.count++].bearing = bearings[i];
    }

    if (
      !routeMap.connect(
        departureNode,
        departurePort,
        target,
        incoming,
        length > 1.0f ? length : 1.0f
      )
    ) {
      navigationFault("MAP: could not link corridor", now);
      return 2;
    }
  }

  if (knownEdge < 0) {
    auto &edge = routeMap.edges[routeMap.nodes[target].ports[incoming].edge];
    edge.firstTripMm = segmentDistanceMm;
    edge.bends = tripBends;
  }

  if (target < 0 || target >= routeMap.nodeCount) {
    navigationFault("MAP: invalid arrival node", now);
    return 2;
  }

  maze::Node &arrivedNode = routeMap.nodes[target];
  unsigned visible = 0;
  for (int i = 0; i < count; ++i) {
    if (ports[i] == arrivedNode.count) arrivedNode.ports[arrivedNode.count++].bearing = bearings[i];
    visible |= 1u << ports[i];
  }
  currentNode = target;

  if (marker) arrivedNode.marker = true;
  if (arrivedNode.count == 1 && deadEnd) arrivedNode.deadEnd = true;
  if (arrivedNode.count > 1) arrivedNode.deadEnd = false;

  if (!createdNode && arrivedNode.visits < UINT16_MAX) {
    ++arrivedNode.visits;
  }

  if (knownEdge >= 0 && knownEdge < routeMap.edgeCount) {
    maze::Edge &usedEdge = routeMap.edges[knownEdge];
    if (usedEdge.traversals < UINT16_MAX) {
      ++usedEdge.traversals;
    }
  }

  if (deadEnd) {
    mazeLog.printf(
      "DEAD END RECORDED: N%d CLOSED; it will not be selected again\n",
      target
    );
  } else if (!createdNode) {
    mazeLog.printf(
      "KNOWN NODE REVISIT: N%d visits=%u; mapped exits remain explored\n",
      target,
      arrivedNode.visits
    );
  }

  const maze::Node &node = routeMap.nodes[target];
  const float dx = node.x - point.x;
  const float dy = node.y - point.y;

  mapPose.x += dx;
  mapPose.y += dy;


  if (marker && target != 0) {
    if (finishNode >= 0 && finishNode != target) {
      navigationFault(
        "MAP: more than one finish marker candidate", now
      );

      return 2;
    }

    if (finishNode < 0) {
      mazeLog.println("FINISH RECORDED");
    }

    finishNode = target;
  }

  printRouteMap();
  segmentDistanceMm = 0.0f;

  // The current node has consumed these readings. Do not carry them into
  // the next corridor or accidentally reuse them at a later junction.
  exitLeft = false;
  exitRight = false;
  exitForward = false;
  exitForwardConfirmed = false;
  leftEvidence = 0;
  rightEvidence = 0;
  lastLeftBranchEvidenceMs = 0;
  lastRightBranchEvidenceMs = 0;
  lastLeftBranchEvidenceDistanceMm = -1.0f;
  lastRightBranchEvidenceDistanceMm = -1.0f;

  const bool hasFrontier = routeMap.unexplored() > 0;

  if (!routeMap.consistent()) {
    navigationFault("MAP: graph consistency check failed", now);
    return 2;
  }

  if (!hasFrontier && finishNode < 0) {
    stopCar();
    changeState(FINISHED, now);
    mazeLog.println(
      "EXPLORATION COMPLETE: all mapped exits explored; no finish marker detected"
    );
    printRouteMap();
    return 2;
  }

  mazeLog.printf(
    "EXPLORATION: %d untried exits remain; connected exits are not new targets\n",
    routeMap.unexplored()
  );

  const maze::Plan plan = routeMap.plan(
    target, incoming, hasFrontier, finishNode, visible
  );

  if (plan.reached && !hasFrontier) {
    stopCar();
    changeState(FINISHED, now);

    mazeLog.println("AT FINISH: all detected exits explored");
    return 2;
  }

  if (plan.found) {
    for (int i = 0; i < count; ++i) {
      if (ports[i] == plan.firstPort) {
        tripBends = {};
        departureNode = target;
        departurePort = ports[i];
        approachBearing = node.ports[ports[i]].bearing;

        if (actions[i] == 2 && !deadEnd && !marker)
          encoderReturnTargetDeg = encoderJunctionEntryYawDeg + 180.0f;
        mazeLog.printf("N%d visits=%u choice=%s\n", target, unsigned(node.visits),
                       node.ports[ports[i]].edge < 0 ? "NEW EXIT" : "BACKTRACK");
        const int action = actions[i];
        const char *direction = action == -1 ? "LEFT" :
                                action == 1 ? "RIGHT" :
                                action == 0 ? "FORWARD" : "BEHIND";
        snprintf(lastRoute, sizeof(lastRoute), "LAST ROUTE N%d visit=%u %s %s",
                 target, unsigned(node.visits), direction,
                 node.ports[ports[i]].edge < 0 ? "NEW EXIT" : "KNOWN CORRIDOR");
        snprintf(routeHistory[routeCount % 16], sizeof(lastRoute), "%s", lastRoute);
        ++routeCount;
        mazeLog.printf(
          "ROUTE N%d exit=%d %s %s\n",
          target,
          action,
          hasFrontier ? "EXPLORE" : "TO FINISH",
          direction
        );

        return actions[i];
      }
    }
  }

  navigationFault(
    "MAP: no route to remaining exits or finish", now
  );

  return 2;
}

// ------------------------------------------------------------
// Sensor output: only while motors are commanded to move
// ------------------------------------------------------------

void traceSensors(uint32_t now) {
  static int lastPattern = -1;
  static int lastState = -1;
  static uint32_t lastPrint = 0;

  if (!leftPWM && !rightPWM) {
    lastPattern = -1;
    return;
  }

  const uint32_t minPeriod = bleConnected.load() ? 250u : 100u;
  if (now - lastPrint < minPeriod || mazeLog.availableForWrite() < 64) {
    return;
  }
  if (pattern == lastPattern && int(state) == lastState &&
      now - lastPrint < (bleConnected.load() ? 700u : 250u)) {
    return;
  }

  char bits[6];

  for (int i = 0; i < 5; ++i) {
    bits[i] = '0' + ((pattern >> (4 - i)) & 1);
  }

  bits[5] = '\0';

  char line[128];

  const int count = snprintf(
    line,
    sizeof(line),
    "IR %lu %s S=%s L=%d R=%d E=%.1f\n",
    static_cast<unsigned long>(now),
    STATE_NAME[state],
    bits,
    leftPWM,
    rightPWM,
    encoderYawDeg
  );

  if (
    count < 0 ||
    count >= int(sizeof(line)) ||
    mazeLog.availableForWrite() < count
  ) {
    return;
  }

  mazeLog.print(line);

  lastPattern = pattern;
  lastState = state;
  lastPrint = now;
}

// ------------------------------------------------------------
// Selected left/right turns
// ------------------------------------------------------------

void startReturn(uint32_t now) {
  returnSawLine = false;
  stopCar();

  // Relative 180 degree pivot. Do not derive a 360 degree rotation from a
  // stale absolute-heading target (which was possible in the old sketch).
  encoderReturnStartDeg = encoderYawDeg;
  encoderReturnRequiredDeg = 180.0f;
  turnDirection = lastDirection < 0 ? -1 : 1;
  encoderReturnTargetDeg = encoderYawDeg + (turnDirection > 0 ? -180.0f : 180.0f);
  returnSearchDirection = 0;
  returnSearchLimitDeg = UTURN_LINE_WINDOW_DEG;
  turnLeftOldLine = false;
  turnGapConfirmed = false;
  turnWhiteCount = 0;
  junctionArmed = false;
  centerSince = 0;

  recordMapObservation(MapObservationKind::TurnStarted, 2, mapPose);
  changeState(UTURN, now);

  mazeLog.printf("U-TURN START: target=180deg direction=%s, hard limit=205deg\n",
                 turnDirection > 0 ? "RIGHT" : "LEFT");
}

// ------------------------------------------------------------
// Junction detection
// ------------------------------------------------------------

// Read sensor positions left-to-right, white=1, black=0.
// LEFT examples: 00011, 00111; RIGHT examples: 11000, 11100.
// Old code missed 11100/00111 by demanding THREE black sensors.
// A full 00000 patch proves a crossing/marker but NOT which side exists.
// Only sustained, asymmetric evidence is accepted as a side branch.
bool leftBranchSignature(uint8_t p) {
  return p != BLACK && p != WHITE &&
         ((p & 0b11000) == 0) && ((p & 0b00011) == 0b00011);
}
bool rightBranchSignature(uint8_t p) {
  return p != BLACK && p != WHITE &&
         ((p & 0b00011) == 0) && ((p & 0b11000) == 0b11000);
}

void observeSides(uint32_t now) {
  junctionSeenPatterns |= 1u << pattern;
  if (pattern == BLACK && junctionAllBlackSamples < UINT16_MAX)
    ++junctionAllBlackSamples;
  const bool leftSeen = leftBranchSignature(pattern);
  const bool rightSeen = rightBranchSignature(pattern);

  if (leftSeen) {
    if (junctionLeftPatternSamples < UINT16_MAX) ++junctionLeftPatternSamples;
    if (leftEvidence < CORNER_SAMPLES) ++leftEvidence;
    lastLeftBranchEvidenceMs = now;
    lastLeftBranchEvidenceDistanceMm = totalDistanceMm;
    if (leftEvidence >= CORNER_SAMPLES && !exitLeft) {
      exitLeft = true;
      mazeLog.printf("JUNCTION PASSIVE SIDE: LEFT confirmed S=0x%02X samples=%d\n",
                     unsigned(pattern), leftEvidence);
    }
  } else if (pattern != BLACK) {
    leftEvidence = 0;
  }

  if (rightSeen) {
    if (junctionRightPatternSamples < UINT16_MAX) ++junctionRightPatternSamples;
    if (rightEvidence < CORNER_SAMPLES) ++rightEvidence;
    lastRightBranchEvidenceMs = now;
    lastRightBranchEvidenceDistanceMm = totalDistanceMm;
    if (rightEvidence >= CORNER_SAMPLES && !exitRight) {
      exitRight = true;
      mazeLog.printf("JUNCTION PASSIVE SIDE: RIGHT confirmed S=0x%02X samples=%d\n",
                     unsigned(pattern), rightEvidence);
    }
  } else if (pattern != BLACK) {
    rightEvidence = 0;
  }
}

void observeForwardAfterJunction(float ticks) {
  if (pattern == BLACK) junctionSawAllBlack = true;
  // Do not count the incoming line as a forward exit immediately after a
  // side-triggered candidate; require travel across the junction first.
  const float requiredTicks = JUNCTION_ADVANCE_TARGET_TICKS *
    (junctionSawAllBlack ? 0.25f : 0.60f);
  if (ticks >= requiredTicks && narrowLine(pattern)) {
    if (junctionForwardSamples < CENTER_SAMPLES) ++junctionForwardSamples;
    if (junctionForwardSamples >= CENTER_SAMPLES) {
      if (!exitForwardConfirmed)
        mazeLog.printf("JUNCTION PASSIVE FORWARD: confirmed at %.0f ticks S=0x%02X\n",
                       ticks, unsigned(pattern));
      exitForward = exitForwardConfirmed = true;
    }
  } else {
    junctionForwardSamples = 0;
  }
}

void captureJunctionCandidate() {
  junctionStartRightTicks = rightSideTicks;
  junctionStartLeftTicks = leftSideTicks;
  junctionCandidatePoint = sensorLocation();
  junctionCandidateYawDeg = encoderYawDeg;
  junctionCandidateMapYaw = encoderYawDeg;
  junctionCandidateActive = true;
}

void startJunctionAdvance(uint32_t now) {
  if (!junctionCandidateActive) {
    captureJunctionCandidate();
  }

  // Preserve the map node at the point where 00000 was first detected.
  // The robot physically advances before pivoting; odometry continues to
  // represent the robot's real post-advance position.
  junctionPoint = junctionCandidatePoint;
  // The junction confirms the car found the line even if the bend never
  // had enough centered samples for a prior corner observation.
  recordObservedCorner(junctionCandidateMapYaw, junctionPoint);
  recordMapObservation(MapObservationKind::Junction, 0, junctionPoint);
  mapCornerReferenceYaw = junctionCandidateMapYaw;
  encoderJunctionEntryYawDeg = junctionCandidateYawDeg;

  // Preserve left/right evidence collected while approaching the 00000 patch.
  // Discard only evidence that is too old to belong to this junction.
  if (!lastLeftBranchEvidenceMs ||
      now - lastLeftBranchEvidenceMs > JUNCTION_SIDE_EVIDENCE_WINDOW_MS ||
      lastLeftBranchEvidenceDistanceMm < 0.0f ||
      totalDistanceMm - lastLeftBranchEvidenceDistanceMm >
          JUNCTION_SIDE_EVIDENCE_MAX_DISTANCE_MM) {
    exitLeft = false;
    leftEvidence = 0;
  }
  if (!lastRightBranchEvidenceMs ||
      now - lastRightBranchEvidenceMs > JUNCTION_SIDE_EVIDENCE_WINDOW_MS ||
      lastRightBranchEvidenceDistanceMm < 0.0f ||
      totalDistanceMm - lastRightBranchEvidenceDistanceMm >
          JUNCTION_SIDE_EVIDENCE_MAX_DISTANCE_MM) {
    exitRight = false;
    rightEvidence = 0;
  }

  exitForward = false;
  exitForwardConfirmed = false;
  junctionForwardSamples = 0;
  junctionDepartSamples = 0;

  mazeLog.printf(
    "JUNCTION APPROACH EVIDENCE: LEFT=%d RIGHT=%d window=%lu ms\n",
    int(exitLeft), int(exitRight),
    (unsigned long)JUNCTION_SIDE_EVIDENCE_WINDOW_MS
  );

  initialMarker = false;
  broadMarker = false;
  junctionArmed = false;
  centerSince = 0;

  junctionCandidateActive = false;
  junctionAdvanceStartMs = now;
  lastJunctionAdvancePrint = 0;
  junctionSawAllBlack = (pattern == BLACK);
  junctionSeenPatterns = 1u << pattern;
  junctionLeftPatternSamples = junctionRightPatternSamples = 0;
  junctionAllBlackSamples = (pattern == BLACK) ? 1 : 0;

  changeState(JUNCTION_ADVANCE, now);
  driveForwardWithTrim(FORWARD_PWM);

  mazeLog.println("JUNCTION DETECTED: stable 00000 or directional side evidence");
  mazeLog.printf(
    "JUNCTION ADVANCE START: target=%.0f encoder ticks (90 wheel degrees), distance=%.1f mm, PWM=%d\n",
    JUNCTION_ADVANCE_TARGET_TICKS,
    JUNCTION_ADVANCE_TARGET_TICKS * MM_PER_TICK,
    FORWARD_PWM
  );
  mazeLog.println("JUNCTION: continue straight; slow near target; then stop and turn");
}
void executeChoice(uint32_t now);

void startJunctionForwardDeparture(uint32_t now) {
  junctionDepartSamples = 0;
  changeState(JUNCTION_DEPART, now);
  driveForwardWithTrim(JUNCTION_DEPART_PWM);
  mazeLog.printf(
    "JUNCTION DEPART: FORWARD PWM=%d; waiting for line reacquisition\n",
    JUNCTION_DEPART_PWM
  );
}

void finishJunctionDecision(uint32_t now, float advanceDistanceMm) {
  stopCar();

  mazeLog.printf("JUNCTION PASSIVE RESULTS: LEFT=%d FORWARD=%d RIGHT=%d BEHIND=1 ",
                 int(exitLeft), int(exitForward), int(exitRight));
  mazeLog.printf("(R/L unobserved is NOT proof absent; black=%d)\n", int(junctionSawAllBlack));
  mazeLog.printf("JUNCTION RAW SAMPLES: L=%u R=%u BLACK=%u patternMask=0x%08lX\n",
                 unsigned(junctionLeftPatternSamples), unsigned(junctionRightPatternSamples),
                 unsigned(junctionAllBlackSamples),
                 (unsigned long)junctionSeenPatterns);
  // A broad black patch can hide branch geometry. Never infer a dead end
  // from missing side/forward evidence; preserve the graph instead.
  if (!exitLeft && !exitRight && !exitForward) {
    if (finishRequested) {
      mazeLog.println("FINISH: terminal marker explicitly confirmed");
      mapArrival(junctionPoint, true, false, now);
      if (state != FAULT) changeState(FINISHED, now);
    } else {
      navigationFault("JUNCTION UNRESOLVED: no L/F/R confirmed; do not U-TURN", now);
    }
    return;
  }

  mazeLog.printf(
    "JUNCTION MAPPED: LEFT=%d RIGHT=%d BEHIND=1 FORWARD=%s PATTERN=0x%02X\n",
    int(exitLeft),
    int(exitRight),
    exitForwardConfirmed ? "CONFIRMED" : (exitForward ? "POSSIBLE" : "NO"),
    unsigned(pattern)
  );
  mazeLog.printf(
    "JUNCTION PORT COUNT EXPECTED: %d\n",
    1 + int(exitLeft) + int(exitRight) + int(exitForward)
  );

  if (mapObservationCount > 0) {
    MapObservation &entry =
      mapObservations[(mapObservationCount - 1) % MAP_OBSERVATION_CAPACITY];
    if (entry.kind == MapObservationKind::Junction) {
      entry.exits = (exitLeft ? 1 : 0) | (exitForward ? 2 : 0) |
                    (exitRight ? 4 : 0) | 8;
    }
  }

  chosenExit = mapArrival(
    junctionPoint, false, false, now
  );

  if (state == FAULT || state == FINISHED) return;

  // mapArrival() keeps the actual post-advance odometry pose while
  // anchoring the graph node at the original 00000 detection point.
  segmentDistanceMm = advanceDistanceMm;

  executeChoice(now);
}

// Junction classification is now passive. There are no inspection pivots;
// only an actual selected exit can cause a directional turn.

int pendingTurnAction = 0;

void queueTurn(int action, uint32_t now) {
  stopCar();
  pendingTurnAction = action;
  changeState(TURN_PAUSE, now);
  mazeLog.printf("TURN PAUSE: %lu ms before %s\n",
                (unsigned long)TURN_PAUSE_MS,
                action == 2 ? "U-TURN" : action < 0 ? "LEFT" : "RIGHT");
}

void executeChoice(uint32_t now) {
  if (chosenExit == 0) {
    mazeLog.println("EXECUTING: FORWARD");
    if (narrowLine(pattern)) {
      mazeLog.println("FORWARD LINE ALREADY ACQUIRED: RESUME TRACKING");
      resumeTracking(now);
    } else {
      startJunctionForwardDeparture(now);
    }
  } else if (chosenExit == 2) {
    mazeLog.println("EXECUTING: RETURN SEARCH");
    queueTurn(2, millis());
  } else {
    mazeLog.println(
      chosenExit == -1
        ? "EXECUTING: LEFT"
        : "EXECUTING: RIGHT"
    );

    queueTurn(chosenExit, millis());
  }
}

// ------------------------------------------------------------
// Main navigation controller
// ------------------------------------------------------------

void returnFromLineEnd(uint32_t now) {
  stopCar();
  chosenExit = mapArrival(lastLineLocation, false, true, now);
  if (state == FAULT) return;
  stopAfterReturn = state == FINISHED;
  encoderReturnTargetDeg = lostHeading + 180.0f;
  startReturn(millis());
  turnLeftOldLine = true;
}

// The sensor controller submits observed corners and marker decisions to
// the exploration graph before commanding the motors.
constexpr int BLACK_SAMPLES=3, FINISH_WHITE_SAMPLES=6;
constexpr uint32_t PROBE_MIN_MS=50, PROBE_MAX_MS=550, MIN_TURN_MS=90, SEARCH_SWEEP_MS=950;
constexpr int PROBE_PWM=FORWARD_PWM, SEARCH_PWM=140;
int blackCount=0, whiteCount=0;
bool turnNearCenter=false;
int detectCorner() {
  if (pattern != BLACK && (pattern & 0b00111) == 0) return 1;
  if (pattern != BLACK && (pattern & 0b11100) == 0) return -1;
  return 0;
}
void choosePrecisionExit(int direction, uint32_t now) {
  exitRight |= direction > 0;
  exitLeft |= direction < 0;
  exitForward = narrowLine(pattern);
  encoderJunctionEntryYawDeg = encoderYawDeg;
  if (!finishRequested && exitLeft != exitRight && !exitForward && pattern == WHITE) {
    const int side = exitRight ? 1 : -1;
    tripBends.append(side);
    recordMapObservation(MapObservationKind::Corner, side, junctionPoint);
    approachBearing = maze::wrap(approachBearing - side * maze::PI_F * 0.5f);
    mazeLog.printf("CORRIDOR BEND %s count=%u\n", side < 0 ? "LEFT" : "RIGHT", tripBends.count);
    exitRight = exitLeft = false;
    startTurn(side, millis());
    return;
  }
  recordMapObservation(MapObservationKind::Junction, 0, junctionPoint);
  mapObservations[(mapObservationCount-1) % MAP_OBSERVATION_CAPACITY].exits =
    8 | (exitRight ? 4 : 0) | (exitLeft ? 1 : 0) | (exitForward ? 2 : 0);
  chosenExit = mapArrival(junctionPoint, false, false, now);
  if (state == FAULT || state == FINISHED) return;
  if (chosenExit == 0) resumeTracking(now);
  else if (chosenExit == 2) startReturn(millis());
  else {
    turnNearCenter = false;
    startTurn(chosenExit, millis());
  }
}

void controlRobot(uint32_t now) {

  bool center = (pattern == CENTER);
  bool allBlack = (pattern == BLACK);
  bool allWhite = (pattern == WHITE);

  if (state == TURNING) {
    const float turned = -float(turnDirection) *
                         (encoderYawDeg - turnSearchStartYaw);
    const uint32_t elapsed = now - stateStart;

    // Periodic diagnostic is crucial when an encoder has reversed polarity,
    // one side stalls, or the exact CENTER pattern is never seen.
    if (now - turnLastDebugAt >= 400) {
      turnLastDebugAt = now;
      mazeLog.printf(
        "TURN PROGRESS: %s angle=%.1f/90 S=0x%02X Rticks=%.0f Lticks=%.0f PWM(R=%d,L=%d)\n",
        turnDirection > 0 ? "RIGHT" : "LEFT", turned, unsigned(pattern),
        rightSideTicks - turnStartRightTicks,
        leftSideTicks - turnStartLeftTicks, rightPWM, leftPWM);
    }

    // Never rotate blindly when the encoder heading is reversed or frozen.
    if (turned <= -15.0f && elapsed > 200) {
      stopCar();
      mazeLog.printf("TURN ENCODER DIRECTION ERROR: angle=%.1f, expected positive for commanded turn\n", turned);
      navigationFault("TURN: encoder heading reversed", now);
      return;
    }

    if (turned >= TURN_MAX_ANGLE_DEG || elapsed >= SIDE_TURN_MAX_MS) {
      stopCar();
      const Snapshot raw = snapshot();
      mazeLog.printf(
        "TURN FAILURE DETAIL: dir=%s angle=%.1f elapsed=%lu S=0x%02X Rticks=%.0f Lticks=%.0f\n",
        turnDirection > 0 ? "RIGHT" : "LEFT", turned,
        (unsigned long)elapsed, unsigned(pattern),
        rightSideTicks - turnStartRightTicks,
        leftSideTicks - turnStartLeftTicks);
      mazeLog.printf(
        "TURN RAW ENC: FR=%.0f RR=%.0f FL=%.0f RL=%.0f\n",
        maze::signedCounts(raw.ticks[0], turnEncoderStart.ticks[0]),
        maze::signedCounts(raw.ticks[1], turnEncoderStart.ticks[1]),
        maze::signedCounts(raw.ticks[2], turnEncoderStart.ticks[2]),
        maze::signedCounts(raw.ticks[3], turnEncoderStart.ticks[3]));
      navigationFault(turned >= TURN_MAX_ANGLE_DEG
          ? "TURN: 125deg limit, line not reacquired"
          : "TURN: 6s timeout, line not reacquired", now);
      return;
    }

    // A 90-degree branch often first appears as 11001 or 10011 (slightly
    // off-center), not as perfect 11011. It is safe to pass these to the
    // normal line follower if the encoder has already rotated near 90deg.
    // Before 70deg, never accept the original line through the junction.
    const bool centeredLine = pattern == CENTER;
    const bool offsetLine = pattern == 0b11001 || pattern == 0b10011;
    const bool eligibleLine = (centeredLine && turned >= TURN_REACQUIRE_MIN_DEG) ||
                              (offsetLine && turned >= 82.0f);
    if (eligibleLine && elapsed >= 160) {
      stopCar();
      if (!turnLineCandidateAt) turnLineCandidateAt = now;
      if (now - turnLineCandidateAt >= TURN_LINE_HOLD_MS) {
        mazeLog.printf("TURN COMPLETE: %s %.1fdeg pattern=0x%02X (stable line)\n",
                       turnDirection > 0 ? "RIGHT" : "LEFT", turned,
                       unsigned(pattern));
        resumeTracking(now);
      }
      return;
    }
    turnLineCandidateAt = 0;

    if (turned >= turnProgressAngle + TURN_PROGRESS_STEP_DEG) {
      turnProgressAngle = turned;
      turnProgressAt = now;
    }
    if (elapsed > 1200 && now - turnProgressAt >= TURN_NO_PROGRESS_MS) {
      stopCar();
      mazeLog.printf("TURN STALLED: angle=%.1f Rticks=%.0f Lticks=%.0f\n",
                     turned, rightSideTicks - turnStartRightTicks,
                     leftSideTicks - turnStartLeftTicks);
      navigationFault("TURN: encoder angle stalled (check motor/encoders)", now);
      return;
    }

    // PWM 118 could not reliably drive an L298N-powered 4WD pivot under load.
    // Keep a realistic torque floor; briefly boost if rotation slows.
    int speed = turned >= TURN_FINAL_START_DEG ? 158 :
                turned >= TURN_SLOW_START_DEG ? 165 : 187;
    if (now - turnProgressAt > TURN_BOOST_AFTER_MS) speed = 195;
    pivot(turnDirection, speed);
    return;
  }
  // Consecutive black readings
  if (state == STARTUP) {
    if (pattern == CENTER) {
      stopCar();
      if (stableCenter()) resumeTracking(now);
    } else {
      centeredCount = 0;
      driveForwardWithTrim(STARTUP_PWM);
    }
    return;
  }
  if (state == FAULT || state == FINISHED) { stopCar(); return; }
  if (state == JUNCTION_ADVANCE) {
    observeSides(now);
    const float r = rightSideTicks - junctionStartRightTicks;
    const float l = leftSideTicks - junctionStartLeftTicks;
    const float ticks = (r + l) * 0.5f;
    if (now - stateStart >= JUNCTION_ADVANCE_TIMEOUT_MS) {
      navigationFault("JUNCTION ADVANCE: wheel distance timeout", now);
      return;
    }
    observeForwardAfterJunction(ticks);
    if (ticks >= JUNCTION_ADVANCE_TARGET_TICKS) {
      junctionAdvanceDistanceMm = ticks * MM_PER_TICK;
      stopCar();
      mazeLog.printf(
        "JUNCTION ADVANCE DONE: R=%.0f L=%.0f avg=%.0f target=%.0f L=%d F=%d R=%d S=0x%02X\n",
        r, l, ticks, JUNCTION_ADVANCE_TARGET_TICKS,
        int(exitLeft), int(exitForward), int(exitRight), unsigned(pattern));
      // Pause briefly to confirm the forward sensor reading without
      // moving past the intended turn center.
      changeState(JUNCTION_SETTLE, now);
      return;
    }
    const int pwm = ticks >= JUNCTION_ADVANCE_TARGET_TICKS - JUNCTION_ADVANCE_SLOW_ZONE_TICKS
      ? JUNCTION_ADVANCE_SLOW_PWM : FORWARD_PWM;
    driveForwardWithTrim(pwm);
    return;
  }
  if (state == JUNCTION_SETTLE) {
    stopCar();
    junctionSeenPatterns |= 1u << pattern;
    // Stationary samples can validate a line but not side geometry.
    // Side-exit evidence is acquired only while rolling across the node.
    if (junctionSawAllBlack && narrowLine(pattern)) {
      if (junctionForwardSamples < CENTER_SAMPLES) ++junctionForwardSamples;
      if (junctionForwardSamples >= CENTER_SAMPLES)
        exitForward = exitForwardConfirmed = true;
    } else {
      junctionForwardSamples = 0;
    }
    if (now - stateStart >= JUNCTION_SETTLE_MS) {
      finishJunctionDecision(now, junctionAdvanceDistanceMm);
    }
    return;
  }
  if (state == TURN_PAUSE) {
    stopCar();
    if (now - stateStart >= TURN_PAUSE_MS) {
      if (pendingTurnAction == 2) startReturn(now);
      else startTurn(pendingTurnAction, now);
    }
    return;
  }
  if (state == JUNCTION_DEPART) {
    if (narrowLine(pattern) && ++junctionDepartSamples >= CENTER_SAMPLES) {
      mazeLog.println("JUNCTION FORWARD: line reacquired");
      resumeTracking(now);
      return;
    }
    if (!narrowLine(pattern)) junctionDepartSamples = 0;
    if (now - stateStart >= JUNCTION_DEPART_TIMEOUT_MS) {
      navigationFault("JUNCTION FORWARD: no stable line found", now);
      return;
    }
    driveForwardWithTrim(JUNCTION_DEPART_PWM);
    return;
  }
  const bool following = state == TRACK || state == CORRECTING || state == BRAKE_CORRECTION;
  if (following && allWhite) {
    stopCar();
    lostHeading = encoderYawDeg;
    changeState(WHITE_WAIT, now);
    return;
  }
  if (state == WHITE_WAIT) {
    stopCar();
    if (!allWhite) resumeTracking(now);
    else if (now - stateStart >= 2500) returnFromLineEnd(now);
    return;
  }
  if (state == UTURN) {
    // No early stop on a perpendicular crossing at 90 degrees.
    const float turned = -float(turnDirection) *
                         (encoderYawDeg - encoderReturnStartDeg);
    if (now - stateStart >= 6000) {
      navigationFault("U-TURN: 180deg turn timeout", now);
      return;
    }
    if (turned >= 205.0f) {
      navigationFault("U-TURN: 205deg safety limit, line not centered", now);
      return;
    }
    if (turned >= 160.0f && pattern == CENTER) {
      stopCar();
      if (++centeredCount >= CENTER_SAMPLES) {
        mazeLog.printf("U-TURN COMPLETE: %.1f deg\n", turned);
        resumeTracking(now);
      }
      return;
    }
    centeredCount = 0;
    // The four-wheel drive stalled at PWM 108 in the recorded run.
    // Keep sufficient torque until the centered return line is acquired.
    const int speed = turned >= 160.0f ? 165 :
                      turned >= 100.0f ? 172 : 187;
    pivot(turnDirection, speed);
    return;
  }
  if (following && !allWhite) lastLineLocation = sensorLocation();
  if (allBlack) {

    if (blackCount < BLACK_SAMPLES) {
      blackCount++;
    }
  }
  else {
    blackCount = 0;
  }


  // ==============================================
  // FINISHED
  // ==============================================

  if (state == FINISHED) {

    stopCar();
    return;
  }


  // ==============================================
  const bool approaching = state == TRACK || state == CORRECTING || state == BRAKE_CORRECTION;
  if (approaching && !allBlack) {
    const int side = detectCorner();
    if (side && now - turnFinishedAt >= TURN_REARM_MS) {
      if (pendingCorner != side) { pendingCorner = side; cornerCount = 0; }
      ++cornerCount;
      stopCar();
      if (cornerCount >= CORNER_SAMPLES) {
        junctionPoint = sensorLocation();
        whiteCount = 0;
        exitLeft = side < 0;
        exitRight = side > 0;
        leftEvidence = side < 0 ? CORNER_SAMPLES : 0;
        rightEvidence = side > 0 ? CORNER_SAMPLES : 0;
        lastLeftBranchEvidenceMs = side < 0 ? now : 0;
        lastRightBranchEvidenceMs = side > 0 ? now : 0;
        lastLeftBranchEvidenceDistanceMm = side < 0 ? totalDistanceMm : -1.0f;
        lastRightBranchEvidenceDistanceMm = side > 0 ? totalDistanceMm : -1.0f;
        cornerCount = pendingCorner = 0;
        startJunctionAdvance(now);
      }
      return;
    }
    cornerCount = pendingCorner = 0;
  }
  // ALL-BLACK PRIORITY
  // ==============================================

  if (allBlack &&
      (state == TRACK ||
       state == BRAKE_CORRECTION ||
       state == CORRECTING ||
       state == LOST_SEARCH ||
       state == SEARCH_BRAKE)) {

    stopCar();

    if (blackCount >= BLACK_SAMPLES) {
      junctionPoint = sensorLocation();
      whiteCount = 0;
      // Retain any valid side evidence seen while approaching the patch.
      if (pendingCorner < 0 && cornerCount >= 2) {
        exitLeft = true;
        lastLeftBranchEvidenceMs = now;
        lastLeftBranchEvidenceDistanceMm = totalDistanceMm;
      }
      if (pendingCorner > 0 && cornerCount >= 2) {
        exitRight = true;
        lastRightBranchEvidenceMs = now;
        lastRightBranchEvidenceDistanceMm = totalDistanceMm;
      }
      startJunctionAdvance(now);
    }

    return;
  }


  // ==============================================
  // BLACK MARKER INSPECTION
  // ==============================================

  if (state == PROBE_BLACK) {
    // Compatibility only. The controller now uses encoder-based inspection.
    startJunctionAdvance(now);
    return;
  }


  // ==============================================
  // FINISH VERIFICATION
  // ==============================================

  if (state == FINISH_VERIFY) {

    stopCar();

    if (allWhite) {

      whiteCount++;

      if (whiteCount >= FINISH_WHITE_SAMPLES) {
        mapArrival(junctionPoint, true, false, now);
        if (state != FAULT) changeState(FINISHED, now);
        mazeLog.println("FINISH CONFIRMED");
      }

      return;
    }

    // False finish: right intersection
    whiteCount = 0;

    choosePrecisionExit(0, now);
    return;
  }


  // ==============================================
  // CORNER / INTERSECTION TURN
  // ==============================================




  // ==============================================
  // BRAKE BEFORE CORRECTION
  // ==============================================

  if (state == BRAKE_CORRECTION) {

    stopCar();

    if (stableCenter()) {

      resumeTracking(now);
      return;
    }

    if (now - stateStart >= MOTOR_STOP_MS) {

      changeState(CORRECTING, now);
    }

    return;
  }


  // ==============================================
  // INTELLIGENT CORRECTION
  // ==============================================

  if (state == CORRECTING) {

    // Stop pivot immediately on center reading,
    // then confirm stability before forward.
    if (center) {

      stopCar();

      if (stableCenter()) {
        resumeTracking(now);
      }

      return;
    }

    centeredCount = 0;

    // Check whether sensor evidence
    // consistently indicates opposite side.
    int observedDirection =
        getLineDirection(pattern);

    if (observedDirection != 0 &&
        observedDirection != correctionDirection) {

      oppositeCount++;
    }
    else {

      oppositeCount = 0;
    }

    // Reverse only after repeated evidence
    // AND sufficient direction hold time.
    if (oppositeCount >= OPPOSITE_CONFIRM_SAMPLES &&
        now - directionChangedAt >= DIRECTION_HOLD_MS) {

      reverseCorrection(now);
      return;
    }

    // Fallback if correction keeps failing
    if (now - correctionStart >=
        CORRECTION_SWEEP_MS) {

      failedCorrections++;

      reverseCorrection(now);
      return;
    }

    // Three-stage correction
    pivot(correctionDirection, correctionSpeed());

    return;
  }


  // ==============================================
  // NORMAL TRACKING
  // ==============================================

  if (state == TRACK) {

    // ============================================
    // EXACT CENTER = FORWARD
    // ============================================

    if (narrowLine(pattern)) {

      cornerCount = 0;
      pendingCorner = 0;

      correctionCandidateCount = 0;
      correctionCandidateDirection = 0;

      lostStart = 0;

      if (++centeredCount >= CENTER_SAMPLES) {
        if (pattern == CENTER || pattern == 0b10001) moveForward();
        else steerForward(getLineError(pattern));
      }
      else {
        stopCar();
      }

      return;
    }

    // No forward motion when off-center
    stopCar();
    centeredCount = 0;


    // ============================================
    // CORNER DETECTION
    // ============================================

    // FILTER NORMAL CORRECTION DECISION
    // ============================================

    int direction = getLineDirection(pattern);

    if (direction == 0) {
      direction = lastDirection;
    }

    if (direction == correctionCandidateDirection) {

      correctionCandidateCount++;
    }
    else {

      correctionCandidateDirection = direction;
      correctionCandidateCount = 1;
    }

    // Two consecutive off-center readings
    if (correctionCandidateCount >=
        CORRECTION_CONFIRM_SAMPLES) {

      startCorrection(direction, now);
      return;
    }

    // Remain stopped until confirmed
    return;
  }
}


// ======================================================
// SETUP
// ======================================================

// Start/reset
// ------------------------------------------------------------

void startRobot(uint32_t now) {
  lastStopSource = nullptr;
  blackCount = whiteCount = centeredCount = cornerCount = pendingCorner = correctionCandidateCount = 0;
  lastRoute[0] = 0;
  routeCount = 0;
  lostStart = 0;
  stopAfterReturn = false;
  stopCar();
  lastFaultMessage = nullptr;

  encoderYawDeg = 0.0f;
  encoderLastLineYawDeg = 0.0f;
  encoderJunctionEntryYawDeg = 0.0f;
  totalDistanceMm = 0.0f;
  segmentDistanceMm = 0.0f;
  lastLiveMapPrint = now;
  lastDistancePrint = now;
  irTurnFallback = false;
  finishRequested = false;

  lastDirection = 1;
  correctionDirection = 1;
  turnDirection = 1;
  searchDirection = 1;
  searchingAfterTurn = false;
  searchSweepMs = SEARCH_FIRST_SWEEP_MS;

  exitLeft = false;
  exitRight = false;
  exitForward = false;
  exitForwardConfirmed = false;

  leftEvidence = 0;
  rightEvidence = 0;
  lastLeftBranchEvidenceMs = 0;
  lastRightBranchEvidenceMs = 0;
  lastLeftBranchEvidenceDistanceMm = -1.0f;
  lastRightBranchEvidenceDistanceMm = -1.0f;
  junctionDepartSamples = 0;
  junctionCandidateActive = false;
  junctionStartRightTicks = junctionStartLeftTicks = 0.0f;
  junctionCandidateYawDeg = 0.0f;
  junctionAdvanceStartMs = 0;
  lastJunctionAdvancePrint = 0;
  chosenExit = 0;
  junctionSawAllBlack = false;
  junctionSeenPatterns = 0;
  junctionLeftPatternSamples = junctionRightPatternSamples = junctionAllBlackSamples = 0;
  junctionForwardSamples = 0;
  junctionAdvanceDistanceMm = 0.0f;

  junctionArmed = true;
  initialMarker = true;
  inspectingStart = false;
  broadMarker = false;

  clearKind = 0;
  clearSince = 0;
  centerSince = 0;

  turnLeftOldLine = false;
  turnStartRightTicks = turnStartLeftTicks = 0.0f;
  selectedTurnStartHeading = 0.0f;
  turnGapConfirmed = false;
  turnWhiteCount = 0;

  correctionStart = now;
  directionChangedAt = now;
  searchStart = now;

  correctionCount = 0;
  correctionReversals = 0;
  failedCorrections = 0;

  lastScanTime = now;

  resetMap(now);

  junctionArmed = false;
  inspectingStart = true;

  changeState(STARTUP, now);

  mazeLog.println("STARTED: send 0 to stop");
}

// ------------------------------------------------------------
// Setup
// ------------------------------------------------------------

void setup() {
  Serial.begin(115200);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  for (int i = 0; i < 5; i++) {
    pinMode(SENSOR[i], INPUT);
  }

  analogWrite(ENA, 0);
  analogWrite(ENB, 0);

  beginEncoders();

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);

  rightPWM = 0;
  leftPWM = 0;
  state = FINISHED;

  mazeLog.println();
  mazeLog.println("================================");
  mazeLog.println("ESP32-S3 AUTO EXPLORATION");
  mazeLog.println("ENCODER PINS: FR 8/9, RR 10/11, FL 12/13, RL 15/16");
  mazeLog.println("ODOMETRY: front preferred; moving rear encoder can take over on each side");
  mazeLog.printf("STRAIGHT TRIM: RIGHT +%d PWM, LEFT +0 PWM\n", RIGHT_DRIVE_TRIM_PWM);
  mazeLog.println("MAP: corner heading from wheel encoders");
  mazeLog.println("READY: 1 = start on black; 0 = stop; F = mark next arrival as finish");
  mazeLog.println("Navigation v6: passive junction detection and topology-safe backtracking");
  mazeLog.println("JUNCTION: encoder advance -> stable L/F/R sensor evidence -> decision (NO scan pivots)");
  mazeLog.println("GPIO WARNING: line sensor S5=17; RL encoder GPIO15/16 (no pin sharing)");
  mazeLog.println("CONTROL: uncertain map/turn = FAULT stop. Do not restart off the start circle.");
  beginMazeBle();
}

// ------------------------------------------------------------
// Main loop
// ------------------------------------------------------------

void loop() {
  uint32_t now = millis();

  const bool disconnected = disconnectStop.exchange(false);
  bool stopRequested = bleStopRequested.exchange(false) || disconnected;
  bool startRequested = false;
  bool statusRequested = false;
  bool observationsRequested = false;
  char command;

  while (true) {
    if (Serial.available() > 0) command = Serial.read();
    else if (!bleCommands || xQueueReceive(bleCommands, &command, 0) != pdTRUE) break;

    if (command == '0') {
      stopRequested = true;
    } else if (command == '1') {
      startRequested = true;
    } else if (command == 's' || command == 'S') {
      statusRequested = true;
    } else if (command == 'm' || command == 'M') {
      observationsRequested = true;
    } else if (command == 'f' || command == 'F') {
      finishRequested = true;
      mazeLog.println("FINISH MARK QUEUED: next mapped arrival will be F");
    }
  }

  if (stopRequested) {
    lastStopSource = disconnected ? "BLE disconnected" : "STOP command";
    stopCar();
    changeState(FINISHED, now);

    mazeLog.println("STOPPED: send 1 to start");
  } else if (
    startRequested &&
    (state == FINISHED || state == FAULT)
  ) {
    if (readSensors() == BLACK) {
      startRobot(now);
    } else {
      mazeLog.println(
        "START REJECTED: place all five sensors on black"
      );
    }
  }

  if (statusRequested) {
    mazeLog.printf("STATE=%s SENSORS=0x%02X RIGHT=%d LEFT=%d\n",
                   STATE_NAME[state], unsigned(readSensors()), rightPWM, leftPWM);
    if (lastStopSource) mazeLog.printf("LAST STOP: %s\n", lastStopSource);
    if (state == TURNING) mazeLog.printf("PIVOT %s elapsed=%lu ms R_ticks=%.0f L_ticks=%.0f\n",
      turnDirection < 0 ? "LEFT" : "RIGHT", (unsigned long)(now-stateStart),
      rightSideTicks-turnStartRightTicks, leftSideTicks-turnStartLeftTicks);
    if (lastRoute[0]) mazeLog.println(lastRoute);
    if (state == FAULT && lastFaultMessage) {
      mazeLog.printf("LAST FAULT: %s\n", lastFaultMessage);
    }
  }
  if (observationsRequested) {
    if (state == FINISHED || state == FAULT) {
      // Show the graph as well as its observation/route history.
      printRouteMap();
      for (uint32_t i = routeCount > 16 ? routeCount - 16 : 0; i < routeCount; ++i)
        mazeLog.println(routeHistory[i % 16]);
      printMapObservations(MAP_OBSERVATION_CAPACITY);
    } else {
      mazeLog.println("Stop the robot before requesting full map history.");
    }
  }
  if (bleConnected.load() && xStreamBufferSpacesAvailable(bleOutput) >= 128) {
    const unsigned dropped = bleDroppedBytes.exchange(0);
    if (dropped) mazeLog.printf("\n[BLE log buffer: %u bytes dropped]\n", dropped);
  }

  if (state == FINISHED || state == FAULT) {
    stopCar();
    return;
  }

  if (now - lastScanTime < SENSOR_INTERVAL_MS) {
    return;
  }

  lastScanTime = now;
  pattern = readSensors();

  if (!updateEncoderPose(now)) {
    return;
  }

  controlRobot(now);
  traceSensors(now);
  updateSerialTelemetry(now);
}