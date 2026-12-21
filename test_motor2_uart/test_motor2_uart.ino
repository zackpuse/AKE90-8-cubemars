/*
  Motor 2 (Serial3) Raw RX + Move Test (Portenta H7 + Hat Carrier)
  Based on test_motor1_uart.ino using verified 0xAA ... 0xBB @ 921600 baud (1000 counts/deg).

  Open Arduino Serial Monitor at 115200 baud (Line ending: Both NL & CR or Newline).
  Keep Motor 2 UNLOADED during all tests. Send 's' anytime to STOP immediately.

  Hat Carrier J5 (40-pin header) wiring for Motor 2 (TX/RX crossed, common GND):
    Motor 2 UART <-> J5 Pin  8 (TX3 -> M2 RX), Pin 10 (RX3 <- M2 TX)
    J5 GND       <-> M2 GND
    Brake 2      <-  J5 Pin 13 (GPIO6 / PG_10)  (HIGH = release, LOW = engage)

  Credit & License:
    Author    : Mohd Fadli
    Email     : paliezas@gmail.com
    GitHub    : https://github.com/zackpuse/AKE90-8-cubemars
    Copyright : Copyright (c) 2026 Mohd Fadli
    License   : MIT License (see LICENSE)
    SPDX-License-Identifier: MIT
*/

#include <Arduino.h>

#define BRAKE1_PIN PD_4   // kept LOW (engaged) during Motor 2 test
#define BRAKE2_PIN PG_10  // Hat Carrier J5 Pin 13 (GPIO6)
#define M2_SERIAL  Serial3

const uint8_t COMM_FW_VERSION     = 0x00;
const uint8_t COMM_SET_POS_SPD    = 0x3C;  // 60
const uint8_t COMM_SET_POS_ORIGIN = 0x40;  // 64
const uint8_t COMM_GET_VALUES     = 0x45;  // 69
const uint8_t COMM_SET_CURRENT    = 0x47;  // 71

const int32_t TEST_SPEED_ERPM  = 1200;
const int32_t TEST_ACCEL_ERPMS = 2000;

uint32_t activeBaud = 0;
bool brake2Released = false;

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

void setBaud(uint32_t baud) {
  if (activeBaud == baud) {
    while (M2_SERIAL.available()) M2_SERIAL.read();
    return;
  }
  if (activeBaud != 0) {
    M2_SERIAL.flush();
    M2_SERIAL.end();
    delay(20);
  }
  M2_SERIAL.begin(baud);
  delay(20);
  while (M2_SERIAL.available()) M2_SERIAL.read();
  activeBaud = baud;
}

void sendFrameAA(const uint8_t *payload, uint8_t len) {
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
  M2_SERIAL.write(frame, i);
  M2_SERIAL.flush();
}

void sendZeroCurrentAA() {
  uint8_t p[8];
  size_t n = 0;
  p[n++] = COMM_SET_CURRENT;
  appendInt32(p, n, 0);
  for (int k = 0; k < 3; k++) {
    sendFrameAA(p, n);
    delay(10);
  }
}

void emergencyStop() {
  digitalWrite(BRAKE2_PIN, LOW);
  brake2Released = false;
  delay(80);
  if (activeBaud != 0) sendZeroCurrentAA();
  Serial.println("\n[STOP] Brake 2 ENGAGED, current = 0");
}

int readFrameRaw(uint8_t *rx, int maxLen, uint32_t waitMs) {
  int n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < waitMs && n < maxLen) {
    while (M2_SERIAL.available() && n < maxLen) {
      rx[n++] = (uint8_t)M2_SERIAL.read();
      t0 = millis();
    }
  }
  return n;
}

void printHex(const uint8_t *rx, int n) {
  Serial.print("  RX ("); Serial.print(n); Serial.print("B): ");
  for (int i = 0; i < n; i++) {
    if (rx[i] < 0x10) Serial.print('0');
    Serial.print(rx[i], HEX);
    Serial.print(' ');
  }
  Serial.println();
}

bool readStatus(float &v, float &iMot, int32_t &erpm, float &deg, bool showHex) {
  while (M2_SERIAL.available()) M2_SERIAL.read();
  uint8_t cmd = COMM_GET_VALUES;
  sendFrameAA(&cmd, 1);

  uint8_t rx[128];
  int n = readFrameRaw(rx, sizeof(rx), 150);
  if (showHex) {
    if (n > 0) printHex(rx, n);
    else Serial.println("  no reply (0 bytes)");
  }
  if (n >= 62 && rx[0] == 0xAA && rx[2] == COMM_GET_VALUES) {
    const uint8_t *p = &rx[2];
    v = readInt16(&p[1]) / 10.0f;
    iMot = readInt32(&p[5]) / 100.0f;
    erpm = readInt32(&p[23]);
    deg = readFloat(&p[54]);
    return true;
  }
  return false;
}

void probeMotor2Raw() {
  const uint32_t bauds[] = { 921600, 115200 };
  for (uint32_t baud : bauds) {
    Serial.print("\n[Probe M2(Serial3) @ "); Serial.print(baud); Serial.println("]");
    setBaud(baud);

    uint8_t rx[128];
    uint8_t fw = COMM_FW_VERSION;
    while (M2_SERIAL.available()) M2_SERIAL.read();
    sendFrameAA(&fw, 1);
    int nFw = readFrameRaw(rx, sizeof(rx), 150);
    Serial.print("  0xAA/0xBB FW_VER (0x00) -> ");
    if (nFw > 0) printHex(rx, nFw); else Serial.println("no reply (0 bytes)");

    float v = 0, iMot = 0, deg = 0;
    int32_t erpm = 0;
    Serial.print("  0xAA/0xBB QUERY  (0x45) -> ");
    if (readStatus(v, iMot, erpm, deg, true)) {
      Serial.print("  Parsed -> V="); Serial.print(v, 1);
      Serial.print("V, I="); Serial.print(iMot, 2);
      Serial.print("A, ERPM="); Serial.print(erpm);
      Serial.print(", Deg="); Serial.println(deg, 2);
    }
  }
}

void loopbackSerial3() {
  Serial.println("\n[Loopback Serial3] Jumper J5 Pin 8 (TX3) <-> J5 Pin 10 (RX3) with M2 unplugged");
  const uint32_t bauds[] = { 921600, 115200 };
  for (uint32_t baud : bauds) {
    setBaud(baud);
    const char msg[] = "PORTENTA_M2_OK";
    M2_SERIAL.print(msg);
    M2_SERIAL.flush();
    delay(30);
    String got = "";
    while (M2_SERIAL.available()) got += (char)M2_SERIAL.read();
    Serial.print("  @ "); Serial.print(baud);
    Serial.print(": got '"); Serial.print(got);
    Serial.println(got == msg ? "' -> PASS" : "' -> FAIL");
  }
}

void runSlowMove(const char *label, float targetDeg) {
  Serial.print("\n[Slow Move "); Serial.print(label); Serial.println("]");
  setBaud(921600);

  digitalWrite(BRAKE2_PIN, HIGH);
  brake2Released = true;
  Serial.println("  Brake 2 (PG_10) RELEASED");
  delay(120);

  uint8_t p[16];
  size_t n = 0;
  p[n++] = COMM_SET_POS_SPD;
  appendInt32(p, n, (int32_t)(targetDeg * 1000.0f));
  appendInt32(p, n, TEST_SPEED_ERPM);
  appendInt32(p, n, TEST_ACCEL_ERPMS);

  uint32_t tStart = millis();
  uint32_t tPrint = 0;
  while (millis() - tStart < 5000) {
    sendFrameAA(p, n);
    delay(40);
    if (Serial.available()) {
      char c = (char)Serial.peek();
      if (c == 's' || c == 'S') {
        Serial.read();
        emergencyStop();
        return;
      }
    }
    if (millis() - tPrint >= 250) {
      tPrint = millis();
      float v = 0, iMot = 0, deg = 0;
      int32_t erpm = 0;
      if (readStatus(v, iMot, erpm, deg, false)) {
        Serial.print("    Deg="); Serial.print(deg, 2);
        Serial.print(", ERPM="); Serial.println(erpm);
        if (millis() - tStart > 400 && fabsf(deg - targetDeg) < 0.6f && abs(erpm) < 35) break;
      }
    }
  }

  digitalWrite(BRAKE2_PIN, LOW);
  brake2Released = false;
  Serial.println("  Brake 2 (PG_10) ENGAGED");
  delay(120);

  sendZeroCurrentAA();
  delay(100);
  float v = 0, iMot = 0, deg = 0;
  int32_t erpm = 0;
  if (readStatus(v, iMot, erpm, deg, false)) {
    Serial.print("  After -> V="); Serial.print(v, 1);
    Serial.print("V, I="); Serial.print(iMot, 2);
    Serial.print("A, ERPM="); Serial.print(erpm);
    Serial.print(", Deg="); Serial.println(deg, 2);
  }
}

void setZeroOrigin() {
  Serial.println("\n[Set M2 Zero Origin (0x40, permanent)]");
  setBaud(921600);
  uint8_t p[2] = { COMM_SET_POS_ORIGIN, 1 };
  sendFrameAA(p, 2);
  delay(250);
  float v = 0, iMot = 0, deg = 0;
  int32_t erpm = 0;
  if (readStatus(v, iMot, erpm, deg, false)) {
    Serial.print("  After Zero -> Deg="); Serial.println(deg, 2);
  } else {
    Serial.println("  After Zero -> no reply");
  }
}

void printMenu() {
  Serial.println("\n=== Motor 2 Only Test (Serial3: J5 Pin 8 TX3 / Pin 10 RX3) ===");
  Serial.println("1: Probe M2 raw RX (921600 & 115200)");
  Serial.println("2: Loopback Serial3 (jumper J5 Pin 8 <-> Pin 10)");
  Serial.println("3: Move M2 -> +15 deg");
  Serial.println("4: Move M2 ->   0 deg");
  Serial.println("5: Move M2 -> -15 deg");
  Serial.println("z: Set M2 current position as permanent ZERO (0x40)");
  Serial.println("b: Toggle Brake 2 (PG_10 / GPIO6 / J5 Pin 13)");
  Serial.println("s: STOP M2 (engage Brake 2 + 0 current)");
}

void setup() {
  pinMode(BRAKE1_PIN, OUTPUT);
  pinMode(BRAKE2_PIN, OUTPUT);
  digitalWrite(BRAKE1_PIN, LOW);  // keep Brake 1 engaged
  digitalWrite(BRAKE2_PIN, LOW);  // start Brake 2 engaged
  Serial.begin(115200);
  while (!Serial && millis() < 4000) {}
  setBaud(921600);
  printMenu();
}

void loop() {
  if (!Serial.available()) return;
  char c = (char)Serial.read();
  if (c == '\r' || c == '\n' || c == ' ') return;

  switch (c) {
    case '1': probeMotor2Raw(); break;
    case '2': loopbackSerial3(); break;
    case '3': runSlowMove("M2 -> +15 deg", 15.0f); break;
    case '4': runSlowMove("M2 -> 0 deg", 0.0f); break;
    case '5': runSlowMove("M2 -> -15 deg", -15.0f); break;
    case 'z':
    case 'Z': setZeroOrigin(); break;
    case 'b':
    case 'B':
      brake2Released = !brake2Released;
      digitalWrite(BRAKE2_PIN, brake2Released ? HIGH : LOW);
      Serial.println(brake2Released ? "\nBrake 2 (PG_10): RELEASED (HIGH)" : "\nBrake 2 (PG_10): ENGAGED (LOW)");
      break;
    case 's':
    case 'S': emergencyStop(); break;
    default: printMenu(); break;
  }
}
