/*
  AKE90-8 x2 + magnetic brake x2 - ROS 2 UART Bridge (Portenta H7 + Hat Carrier)
  Connects to Jetson Orin over Hat Carrier J6 TX2/RX2 @ 115200 baud (3.3V TTL).

  Wiring (TX/RX crossed, common GND):
    Motor 1 UART  <-> Hat Carrier J5 Pin 32 (TX1 -> M1 RX), Pin 29 (RX1 <- M1 TX)
    Motor 2 UART  <-> Hat Carrier J5 Pin  8 (TX3 -> M2 RX), Pin 10 (RX3 <- M2 TX)
    Brake 1       <-  Hat Carrier J5 Pin 11 (GPIO2 / PD_4)   [HIGH = release, LOW = engage]
    Brake 2       <-  Hat Carrier J5 Pin 13 (GPIO6 / PG_10)  [HIGH = release, LOW = engage]
    Jetson Orin   <-> Hat Carrier J6 Pin 14 (TX2 / PG_14 -> Jetson RX)
                                  J6 Pin 16 (RX2 / PG_9  <- Jetson TX)
                                  J6 Pin 15 (GND <-> Jetson GND)

  Serial protocol on TX2/RX2 @ 115200 (newline '\n' terminated):
    Portenta publishes (20 Hz):
      {"m1":{"deg":0.00,"erpm":0,"v":49.2,"i":0.00,"brk":1,"st":0,"on":1},"m2":{...}}
      (brk: 1 = engaged/locked, 0 = released; st: 0=IDLE,1=RELEASING,2=MOVING,3=ENGAGING)

    Jetson commands (also accepted on USB Serial Monitor @ 115200 for testing):
      M1 <deg>          : move Motor 1 to angle (auto brake release/engage)
      M2 <deg>          : move Motor 2 to angle
      BOTH <d1> <d2>    : move both motors
      R1 <delta>        : relative move Motor 1
      R2 <delta>        : relative move Motor 2
      B1 <0|1>          : Motor 1 brake (0 = release, 1 = engage/lock)
      B2 <0|1>          : Motor 2 brake (0 = release, 1 = engage/lock)
      V <erpm>          : set speed for both (200..10000)
      A <erpms>         : set accel for both (200..20000)
      Z0 / Z1 / Z2      : set permanent zero (both / M1 / M2)
      S / S1 / S2       : immediate STOP (engage brake + zero current)
      PING              : replies {"pong":1}
      STATUS            : replies one JSON state line immediately
      MON               : toggle 1 Hz JSON mirror on USB Serial Monitor
      LOOP              : 30ms TX2<->RX2 loopback check (for J6 Pin 14<->16 test)

  Credit & License:
    Author    : Mohd Fadli
    Email     : paliezas@gmail.com
    GitHub    : https://github.com/zackpuse/AKE90-8-cubemars
    Copyright : Copyright (c) 2026 Mohd Fadli
    License   : MIT License (see LICENSE)
    SPDX-License-Identifier: MIT
*/

#include <Arduino.h>

#define MOTOR_UART_BAUD   921600
#define JETSON_UART_BAUD  115200

#define BRAKE1_PIN        PD_4    // Hat Carrier J5 Pin 11 (GPIO2)
#define BRAKE2_PIN        PG_10   // Hat Carrier J5 Pin 13 (GPIO6)

UART Serial2Hat(PG_14, PG_9, NC, NC);   // Hat Carrier J6 Pin 14 (TX2) / Pin 16 (RX2)

const float GEAR_RATIO    = 8.0f;
const int   POLE_PAIRS    = 21;
const float POS_SCALE_3C  = 1000.0f;

const uint8_t COMM_SET_POS_SPD    = 0x3C;  // 60
const uint8_t COMM_SET_POS_ORIGIN = 0x40;  // 64
const uint8_t COMM_GET_VALUES     = 0x45;  // 69
const uint8_t COMM_SET_CURRENT    = 0x47;  // 71

const uint16_t BRAKE_RELEASE_MS  = 120;
const uint16_t BRAKE_ENGAGE_MS   = 120;
const uint32_t CMD_PERIOD_MS     = 50;
const uint32_t POLL_IDLE_MS      = 200;
const uint32_t POLL_MOVE_MS      = 100;
const uint32_t PUBLISH_PERIOD_MS = 50;    // 20 Hz to Jetson Orin
const uint32_t ONLINE_TIMEOUT_MS = 1500;

// Safety limits
const float   ANGLE_MIN_DEG   = -180.0f;
const float   ANGLE_MAX_DEG   = 180.0f;
const int32_t SPEED_MIN_ERPM  = 200;
const int32_t SPEED_MAX_ERPM  = 10000;
const int32_t ACCEL_MIN_ERPMS = 200;
const int32_t ACCEL_MAX_ERPMS = 20000;

enum State { IDLE, RELEASING, MOVING, ENGAGING };
enum RxParse { WAIT_HEAD, WAIT_LEN, WAIT_BODY };

struct Axis {
  HardwareSerial* ser;
  PinName  brakePin;
  State    st;
  uint32_t tNext;
  uint32_t moveStartMs;
  uint32_t tLastCmd;
  uint32_t tLastPoll;
  uint32_t lastRxMs;
  float    lastDeg;
  float    targetDeg;
  float    voltage;
  float    current;
  int32_t  erpm;
  bool     posValid;
  bool     online;
  bool     brakeReleased;
  int32_t  speedErpm;
  int32_t  accelErpmS;
  RxParse  rxState;
  uint8_t  rxLen;
  uint8_t  rxIdx;
  uint8_t  rxBuf[96];
};

Axis ax[2] = {
  { &Serial1, BRAKE1_PIN, IDLE, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, false, false, false, 1200, 2000, WAIT_HEAD, 0, 0, {0} },
  { &Serial3, BRAKE2_PIN, IDLE, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, false, false, false, 1200, 2000, WAIT_HEAD, 0, 0, {0} },
};

uint32_t tLastPub = 0;
uint32_t tLastUsbMon = 0;
bool usbMonitorEnabled = false;

struct LineReader {
  char buf[96];
  size_t len;
  bool overflow;
};
LineReader jetsonLine = { {0}, 0, false };
LineReader usbLine    = { {0}, 0, false };

template <typename T>
void usbPrint(const T &val) {
  Serial.print(val);
}

template <typename T>
void usbPrintln(const T &val) {
  Serial.println(val);
}

// ---------- Binary & motor protocol helpers ----------
uint16_t crc16(const uint8_t *buf, size_t len) {
  uint16_t crc = 0;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)buf[i] << 8;
    for (int b = 0; b < 8; b++)
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
  }
  return crc;
}

void appendInt32(uint8_t *buf, size_t &idx, int32_t v) {
  buf[idx++] = (v >> 24) & 0xFF;
  buf[idx++] = (v >> 16) & 0xFF;
  buf[idx++] = (v >> 8) & 0xFF;
  buf[idx++] = v & 0xFF;
}

int32_t readInt32(const uint8_t *p) {
  uint32_t u = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
               ((uint32_t)p[2] << 8)  | (uint32_t)p[3];
  return (int32_t)u;
}

int16_t readInt16(const uint8_t *p) {
  uint16_t u = ((uint16_t)p[0] << 8) | (uint16_t)p[1];
  return (int16_t)u;
}

float readFloat(const uint8_t *p) {
  uint32_t u = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
               ((uint32_t)p[2] << 8)  | (uint32_t)p[3];
  float f = 0.0f;
  memcpy(&f, &u, sizeof(f));
  return f;
}

void sendFrameAA(HardwareSerial *ser, const uint8_t *payload, uint8_t len) {
  uint8_t frame[32];
  size_t i = 0;
  frame[i++] = 0xAA;
  frame[i++] = len;
  memcpy(&frame[i], payload, len);
  i += len;
  uint16_t c = crc16(payload, len);
  frame[i++] = c >> 8;
  frame[i++] = c & 0xFF;
  frame[i++] = 0xBB;
  ser->write(frame, i);
}

void sendPosSpd(Axis &a, float outDeg) {
  uint8_t p[16];
  size_t n = 0;
  p[n++] = COMM_SET_POS_SPD;
  appendInt32(p, n, (int32_t)(outDeg * POS_SCALE_3C));
  appendInt32(p, n, a.speedErpm);
  appendInt32(p, n, a.accelErpmS);
  sendFrameAA(a.ser, p, n);
}

void sendZeroCurrent(Axis &a) {
  uint8_t p[8];
  size_t n = 0;
  p[n++] = COMM_SET_CURRENT;
  appendInt32(p, n, 0);
  sendFrameAA(a.ser, p, n);
  sendFrameAA(a.ser, p, n);
}

void sendSetOrigin(Axis &a) {
  uint8_t p[2] = { COMM_SET_POS_ORIGIN, 1 };
  sendFrameAA(a.ser, p, 2);
}

void sendQueryValues(Axis &a) {
  uint8_t cmd = COMM_GET_VALUES;
  sendFrameAA(a.ser, &cmd, 1);
}

void setBrake(Axis &a, bool engage) {
  digitalWrite(a.brakePin, engage ? LOW : HIGH);
  a.brakeReleased = !engage;
}

void parseTelemetry(Axis &a) {
  while (a.ser->available()) {
    uint8_t b = (uint8_t)a.ser->read();
    switch (a.rxState) {
      case WAIT_HEAD:
        if (b == 0xAA) a.rxState = WAIT_LEN;
        break;
      case WAIT_LEN:
        if (b >= 1 && b <= sizeof(a.rxBuf) - 3) {
          a.rxLen = b;
          a.rxIdx = 0;
          a.rxState = WAIT_BODY;
        } else {
          a.rxState = WAIT_HEAD;
        }
        break;
      case WAIT_BODY:
        a.rxBuf[a.rxIdx++] = b;
        if (a.rxIdx >= (uint8_t)(a.rxLen + 3)) {
          uint8_t tail = a.rxBuf[a.rxLen + 2];
          uint16_t rxCrc = ((uint16_t)a.rxBuf[a.rxLen] << 8) | a.rxBuf[a.rxLen + 1];
          if (tail == 0xBB && crc16(a.rxBuf, a.rxLen) == rxCrc &&
              a.rxBuf[0] == COMM_GET_VALUES && a.rxLen >= 58) {
            a.voltage = readInt16(&a.rxBuf[1]) / 10.0f;
            a.current = readInt32(&a.rxBuf[5]) / 100.0f;
            a.erpm    = readInt32(&a.rxBuf[23]);
            a.lastDeg = readFloat(&a.rxBuf[54]);
            a.posValid = true;
            a.online = true;
            a.lastRxMs = millis();
          }
          a.rxState = WAIT_HEAD;
        }
        break;
    }
  }
  if (a.online && (millis() - a.lastRxMs > ONLINE_TIMEOUT_MS)) a.online = false;
}

// ---------- Motion state machine ----------
bool due(uint32_t t) { return (int32_t)(millis() - t) >= 0; }

uint32_t moveTimeMs(const Axis &a, float deltaDeg) {
  float outRpm  = (float)a.speedErpm / POLE_PAIRS / GEAR_RATIO;
  float degPerS = outRpm * 6.0f;
  if (degPerS < 1.0f) degPerS = 1.0f;
  float tCruise = fabsf(deltaDeg) / degPerS;
  float accel   = (a.accelErpmS > 0) ? (float)a.accelErpmS : 1.0f;
  float tAccel  = (float)a.speedErpm / accel;
  return (uint32_t)((tCruise + tAccel) * 1000.0f) + 1200;
}

void startMove(Axis &a, float deg) {
  if (deg < ANGLE_MIN_DEG) deg = ANGLE_MIN_DEG;
  if (deg > ANGLE_MAX_DEG) deg = ANGLE_MAX_DEG;
  a.targetDeg = deg;
  uint16_t waitMs = a.brakeReleased ? 10 : BRAKE_RELEASE_MS;
  setBrake(a, false);                             // release brake
  a.st = RELEASING;
  a.tNext = millis() + waitMs;
}

void stopAxis(Axis &a) {
  setBrake(a, true);                              // engage brake first
  if (!a.online) a.posValid = false;
  a.st = ENGAGING;
  a.tNext = millis() + BRAKE_ENGAGE_MS;           // then current -> 0
}

void updateAxis(Axis &a) {
  parseTelemetry(a);
  uint32_t now = millis();

  switch (a.st) {
    case IDLE:
      if (now - a.tLastPoll >= POLL_IDLE_MS) {
        a.tLastPoll = now;
        sendQueryValues(a);
      }
      break;

    case RELEASING:
      if (due(a.tNext)) {
        float delta = a.posValid ? (a.targetDeg - a.lastDeg) : 360.0f;
        uint32_t timeoutMs = moveTimeMs(a, delta) + (a.online ? 1500 : 0);
        a.moveStartMs = now;
        a.tLastCmd = now;
        a.tLastPoll = now;
        a.tNext = now + timeoutMs;
        sendPosSpd(a, a.targetDeg);
        a.st = MOVING;
      }
      break;

    case MOVING:
      if (now - a.tLastCmd >= CMD_PERIOD_MS) {
        a.tLastCmd = now;
        sendPosSpd(a, a.targetDeg);
      }
      if (now - a.tLastPoll >= POLL_MOVE_MS) {
        a.tLastPoll = now;
        sendQueryValues(a);
      }
      if (due(a.tNext) ||
          (a.online && (now - a.moveStartMs > 350) &&
           (int32_t)(a.lastRxMs - a.moveStartMs) > 200 &&
           fabsf(a.lastDeg - a.targetDeg) < 0.6f && abs(a.erpm) < 35)) {
        setBrake(a, true);
        if (!a.online) { a.lastDeg = a.targetDeg; a.posValid = true; }
        a.st = ENGAGING;
        a.tNext = now + BRAKE_ENGAGE_MS;
      }
      break;

    case ENGAGING:
      if (due(a.tNext)) {
        sendZeroCurrent(a);
        a.st = IDLE;
        a.tLastPoll = now;
        sendQueryValues(a);
      }
      break;
  }
}

// ---------- Jetson ROS 2 UART protocol ----------
void printAxisJson(Print &out, const Axis &a) {
  out.print("{\"deg\":");  out.print(a.lastDeg, 2);
  out.print(",\"erpm\":"); out.print((long)a.erpm);
  out.print(",\"v\":");    out.print(a.voltage, 1);
  out.print(",\"i\":");    out.print(a.current, 2);
  out.print(",\"brk\":");  out.print(a.brakeReleased ? 0 : 1);
  out.print(",\"st\":");   out.print((int)a.st);
  out.print(",\"on\":");   out.print(a.online ? 1 : 0);
  out.print('}');
}

void publishStateLine(Print &out) {
  out.print("{\"m1\":");
  printAxisJson(out, ax[0]);
  out.print(",\"m2\":");
  printAxisJson(out, ax[1]);
  out.print("}\n");
}

void cmdBrake(int idx, int engage) {
  Axis &a = ax[idx];
  if (engage) {
    stopAxis(a);
  } else if (a.st == IDLE) {
    setBrake(a, false);
  }
}

void cmdZero(int idx) {
  if (ax[idx].st != IDLE) return;
  sendSetOrigin(ax[idx]);
  ax[idx].lastDeg = 0.0f;
  ax[idx].tLastPoll = millis() - POLL_IDLE_MS + 100;
}

void handleCommand(const char *raw, Print &reply) {
  while (*raw == ' ' || *raw == '\t') raw++;
  if (*raw == '\0') return;

  char cmd[16] = {0};
  size_t ci = 0;
  while (raw[ci] && raw[ci] != ' ' && raw[ci] != '\t' && ci < sizeof(cmd) - 1) {
    cmd[ci] = (char)toupper((unsigned char)raw[ci]);
    ci++;
  }
  cmd[ci] = '\0';

  const char *arg = raw + ci;
  char *end1 = nullptr;
  float f1 = strtof(arg, &end1);
  bool hasF1 = (end1 != arg);
  char *end2 = nullptr;
  float f2 = hasF1 ? strtof(end1, &end2) : 0.0f;
  bool hasF2 = hasF1 && (end2 != end1);
  int n = 1 + (hasF1 ? 1 : 0) + (hasF2 ? 1 : 0);

  if (strcmp(cmd, "S") == 0 || strcmp(cmd, "STOP") == 0) {
    stopAxis(ax[0]);
    stopAxis(ax[1]);
    return;
  }
  if (strcmp(cmd, "S1") == 0) { stopAxis(ax[0]); return; }
  if (strcmp(cmd, "S2") == 0) { stopAxis(ax[1]); return; }

  if (strcmp(cmd, "PING") == 0) { reply.println("{\"pong\":1}"); return; }
  if (strcmp(cmd, "STATUS") == 0) { publishStateLine(reply); return; }
  if (strcmp(cmd, "MON") == 0) {
    usbMonitorEnabled = !usbMonitorEnabled;
    usbPrint("USB telemetry monitor: ");
    usbPrintln(usbMonitorEnabled ? "ON (1 Hz)" : "OFF");
    return;
  }
  if (strcmp(cmd, "LOOP") == 0) {
    jetsonLine.len = 0;
    jetsonLine.overflow = false;
    while (Serial2Hat.available()) Serial2Hat.read();
    const char msg[] = "TX2_RX2_OK";
    Serial2Hat.print(msg);
    Serial2Hat.flush();
    delay(30);
    char got[24] = {0};
    size_t g = 0;
    while (Serial2Hat.available() && g < sizeof(got) - 1) got[g++] = (char)Serial2Hat.read();
    jetsonLine.len = 0;
    jetsonLine.overflow = false;
    usbPrint("TX2<->RX2 loopback (unplug Jetson, jumper J6 Pin 14<->16): '");
    usbPrint(got);
    usbPrintln(strcmp(got, msg) == 0 ? "' -> PASS" : "' -> FAIL");
    return;
  }

  if (strcmp(cmd, "M1") == 0 && n >= 2) {
    if (ax[0].st == IDLE) startMove(ax[0], f1);
    return;
  }
  if (strcmp(cmd, "M2") == 0 && n >= 2) {
    if (ax[1].st == IDLE) startMove(ax[1], f1);
    return;
  }
  if (strcmp(cmd, "BOTH") == 0 && n >= 3) {
    if (ax[0].st == IDLE) startMove(ax[0], f1);
    if (ax[1].st == IDLE) startMove(ax[1], f2);
    return;
  }
  if (strcmp(cmd, "R1") == 0 && n >= 2) {
    if (ax[0].st == IDLE && ax[0].posValid) startMove(ax[0], ax[0].lastDeg + f1);
    return;
  }
  if (strcmp(cmd, "R2") == 0 && n >= 2) {
    if (ax[1].st == IDLE && ax[1].posValid) startMove(ax[1], ax[1].lastDeg + f1);
    return;
  }
  if (strcmp(cmd, "B1") == 0 && n >= 2) { cmdBrake(0, (int)f1 != 0); return; }
  if (strcmp(cmd, "B2") == 0 && n >= 2) { cmdBrake(1, (int)f1 != 0); return; }

  if (strcmp(cmd, "V") == 0 && n >= 2) {
    int32_t spd = constrain((int32_t)f1, SPEED_MIN_ERPM, SPEED_MAX_ERPM);
    ax[0].speedErpm = spd; ax[1].speedErpm = spd;
    return;
  }
  if (strcmp(cmd, "A") == 0 && n >= 2) {
    int32_t acc = constrain((int32_t)f1, ACCEL_MIN_ERPMS, ACCEL_MAX_ERPMS);
    ax[0].accelErpmS = acc; ax[1].accelErpmS = acc;
    return;
  }
  if (strcmp(cmd, "Z0") == 0) { cmdZero(0); cmdZero(1); return; }
  if (strcmp(cmd, "Z1") == 0) { cmdZero(0); return; }
  if (strcmp(cmd, "Z2") == 0) { cmdZero(1); return; }

  usbPrint("[Unknown cmd] ");
  usbPrintln(raw);
}

void pollCommands(Stream &in, LineReader &lr, Print &reply, const char *rxTag) {
  while (in.available()) {
    char ch = (char)in.read();
    if (ch == '\n' || ch == '\r') {
      if (lr.overflow) {
        lr.len = 0;
        lr.overflow = false;
        usbPrintln("[UART RX overflow - line dropped]");
      } else if (lr.len > 0) {
        lr.buf[lr.len] = '\0';
        if (rxTag != nullptr) {
          usbPrint("["); usbPrint(rxTag); usbPrint(" RX] ");
          usbPrintln(lr.buf);
        }
        handleCommand(lr.buf, reply);
        lr.len = 0;
      }
    } else if (lr.len < sizeof(lr.buf) - 1) {
      lr.buf[lr.len++] = ch;
    } else {
      lr.overflow = true;
    }
  }
}

// ---------- setup / loop ----------
void setup() {
  Serial.begin(115200);
  uint32_t tUsb = millis();
  while (!Serial && (millis() - tUsb < 1500)) {}

  Serial2Hat.begin(JETSON_UART_BAUD);           // Hat Carrier J6 TX2/RX2 (PG_14/PG_9)
  for (int i = 0; i < 2; i++) {
    pinMode(ax[i].brakePin, OUTPUT);
    setBrake(ax[i], true);                      // start with brakes engaged
    ax[i].ser->begin(MOTOR_UART_BAUD);
  }
  delay(50);
  usbPrintln("AKE90 ROS2 UART Bridge Ready (Serial2Hat PG_14/PG_9 @ 115200)");
}

void loop() {
  pollCommands(Serial2Hat, jetsonLine, Serial2Hat, "UART2");
  pollCommands(Serial, usbLine, Serial, nullptr);

  updateAxis(ax[0]);
  updateAxis(ax[1]);

  uint32_t now = millis();
  if (now - tLastPub >= PUBLISH_PERIOD_MS) {
    tLastPub = now;
    publishStateLine(Serial2Hat);
  }
  if (usbMonitorEnabled && (now - tLastUsbMon >= 1000)) {
    tLastUsbMon = now;
    publishStateLine(Serial);
  }
}
