/*
  Motor 1 (Serial1) & Motor 2 (Serial3) Raw RX + Move Test (Portenta H7 + Hat Carrier)

  Open Arduino Serial Monitor at 115200 baud (Line ending: Both NL & CR or Newline).
  Keep motors UNLOADED during all tests. Send 's' anytime to STOP BOTH.

  Hat Carrier J5 (40-pin header) wiring (TX/RX crossed, common GND):
    Motor 1 UART <-> J5 Pin 32 (TX1 -> M1 RX), Pin 29 (RX1 <- M1 TX)
    Motor 2 UART <-> J5 Pin  8 (TX3 -> M2 RX), Pin 10 (RX3 <- M2 TX)
    Brake 1      <-  J5 Pin 11 (GPIO2 / PD_4)
    Brake 2      <-  J5 Pin 13 (GPIO6 / PG_10)

  Credit & License:
    Author    : Mohd Fadli
    Email     : paliezas@gmail.com
    GitHub    : https://github.com/zackpuse/AKE90-8-cubemars
    Copyright : Copyright (c) 2026 Mohd Fadli
    License   : MIT License (see LICENSE)
    SPDX-License-Identifier: MIT
*/

#include <Arduino.h>

#define BRAKE1_PIN PD_4
#define BRAKE2_PIN PG_10

UART Serial2Hat(PG_14, PG_9, NC, NC);   // Hat Carrier J6 Pin 14 (TX2) / Pin 16 (RX2)

const uint8_t COMM_FW_VERSION  = 0x00;
const uint8_t COMM_SET_POS_SPD = 0x3C;  // 60
const uint8_t COMM_GET_VALUES  = 0x45;  // 69
const uint8_t COMM_SET_CURRENT = 0x47;  // 71

HardwareSerial *activeSer = nullptr;
uint32_t activeBaud = 0;
bool brake1Released = false;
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

void selectUart(HardwareSerial &ser, uint32_t baud) {
  if (activeSer == &ser && activeBaud == baud) {
    while (ser.available()) ser.read();
    return;
  }
  if (activeSer != nullptr) {
    activeSer->flush();
    activeSer->end();
    delay(20);
  }
  ser.begin(baud);
  delay(20);
  while (ser.available()) ser.read();
  activeSer = &ser;
  activeBaud = baud;
}

void sendFrameAA(HardwareSerial &ser, const uint8_t *payload, uint8_t len) {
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
  ser.write(frame, i);
  ser.flush();
}

void sendZeroCurrentAA(HardwareSerial &ser) {
  uint8_t p[8];
  size_t n = 0;
  p[n++] = COMM_SET_CURRENT;
  appendInt32(p, n, 0);
  for (int k = 0; k < 3; k++) {
    sendFrameAA(ser, p, n);
    delay(10);
  }
}

void emergencyStopAll() {
  digitalWrite(BRAKE1_PIN, LOW);
  digitalWrite(BRAKE2_PIN, LOW);
  brake1Released = false;
  brake2Released = false;
  delay(80);
  if (activeSer != nullptr) sendZeroCurrentAA(*activeSer);
  Serial.println("\n[STOP] Brakes ENGAGED, current = 0");
}

int readFrameRaw(HardwareSerial &ser, uint8_t *rx, int maxLen, uint32_t waitMs) {
  int n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < waitMs && n < maxLen) {
    while (ser.available() && n < maxLen) {
      rx[n++] = (uint8_t)ser.read();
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

bool readStatus(HardwareSerial &ser, float &v, float &iMot, int32_t &erpm, float &deg, bool showHex) {
  while (ser.available()) ser.read();
  uint8_t cmd = COMM_GET_VALUES;
  sendFrameAA(ser, &cmd, 1);

  uint8_t rx[128];
  int n = readFrameRaw(ser, rx, sizeof(rx), 150);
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

void probeMotorRaw(HardwareSerial &ser, const char *label, bool exclusive) {
  const uint32_t bauds[] = { 921600, 115200 };
  for (uint32_t baud : bauds) {
    Serial.print("\n[Probe "); Serial.print(label);
    Serial.print(" @ "); Serial.print(baud); Serial.println("]");
    if (exclusive) {
      selectUart(ser, baud);
    } else {
      while (ser.available()) ser.read();
    }

    uint8_t rx[128];
    uint8_t fw = COMM_FW_VERSION;
    while (ser.available()) ser.read();
    sendFrameAA(ser, &fw, 1);
    int nFw = readFrameRaw(ser, rx, sizeof(rx), 150);
    Serial.print("  0xAA/0xBB FW_VER (0x00) -> ");
    if (nFw > 0) printHex(rx, nFw); else Serial.println("no reply (0 bytes)");

    float v = 0, iMot = 0, deg = 0;
    int32_t erpm = 0;
    Serial.print("  0xAA/0xBB QUERY  (0x45) -> ");
    if (readStatus(ser, v, iMot, erpm, deg, true)) {
      Serial.print("  Parsed -> V="); Serial.print(v, 1);
      Serial.print("V, I="); Serial.print(iMot, 2);
      Serial.print("A, ERPM="); Serial.print(erpm);
      Serial.print(", Deg="); Serial.println(deg, 2);
    }
    if (!exclusive) break;
  }
}

void loopbackPort(HardwareSerial &ser, const char *label, const char *pinsHint) {
  Serial.print("\n[Loopback "); Serial.print(label);
  Serial.print("] Jumper: "); Serial.println(pinsHint);
  const uint32_t bauds[] = { 921600, 115200 };
  for (uint32_t baud : bauds) {
    selectUart(ser, baud);
    const char msg[] = "PORTENTA_UART_OK";
    ser.print(msg);
    ser.flush();
    delay(30);
    String got = "";
    while (ser.available()) got += (char)ser.read();
    Serial.print("  @ "); Serial.print(baud);
    Serial.print(": got '"); Serial.print(got);
    Serial.println(got == msg ? "' -> PASS" : "' -> FAIL");
  }
}

void runSlowMove(HardwareSerial &ser, PinName brakePin, bool &brakeFlag, const char *label, float targetDeg) {
  Serial.print("\n[Slow Move "); Serial.print(label); Serial.println("]");
  selectUart(ser, 921600);

  digitalWrite(brakePin, HIGH);
  brakeFlag = true;
  Serial.println("  Brake RELEASED");
  delay(120);

  uint8_t p[16];
  size_t n = 0;
  p[n++] = COMM_SET_POS_SPD;
  appendInt32(p, n, (int32_t)(targetDeg * 1000.0f));
  appendInt32(p, n, 1200);
  appendInt32(p, n, 2000);

  uint32_t tStart = millis();
  uint32_t tPrint = 0;
  while (millis() - tStart < 4500) {
    sendFrameAA(ser, p, n);
    delay(40);
    if (Serial.available()) {
      char c = (char)Serial.peek();
      if (c == 's' || c == 'S') {
        Serial.read();
        emergencyStopAll();
        return;
      }
    }
    if (millis() - tPrint >= 250) {
      tPrint = millis();
      float v = 0, iMot = 0, deg = 0;
      int32_t erpm = 0;
      if (readStatus(ser, v, iMot, erpm, deg, false)) {
        Serial.print("    Deg="); Serial.print(deg, 2);
        Serial.print(", ERPM="); Serial.println(erpm);
        if (millis() - tStart > 400 && fabsf(deg - targetDeg) < 0.6f && abs(erpm) < 35) break;
      }
    }
  }

  digitalWrite(brakePin, LOW);
  brakeFlag = false;
  Serial.println("  Brake ENGAGED");
  delay(120);
  sendZeroCurrentAA(ser);
}

void testBothTogether() {
  Serial.println("\n[Test Serial1 + Serial3 active together @ 921600]");
  if (activeSer != nullptr) { activeSer->flush(); activeSer->end(); delay(20); activeSer = nullptr; }
  Serial1.begin(921600);
  Serial3.begin(921600);
  delay(30);
  probeMotorRaw(Serial1, "M1(Serial1)", false);
  probeMotorRaw(Serial3, "M2(Serial3)", false);
  Serial1.end();
  Serial3.end();
  activeBaud = 0;
}

void toggleBrake(PinName pin, bool &flag, const char *name) {
  flag = !flag;
  digitalWrite(pin, flag ? HIGH : LOW);
  Serial.print("\n"); Serial.print(name);
  Serial.println(flag ? ": RELEASED (HIGH)" : ": ENGAGED (LOW)");
}

void ensureSerial2Hat() {
  static bool started = false;
  if (!started) {
    Serial2Hat.begin(115200);
    delay(20);
    started = true;
  }
  while (Serial2Hat.available()) Serial2Hat.read();
}

void loopbackSerial2Hat() {
  Serial.println("\n[Loopback Serial2Hat PG_14 TX2 <-> PG_9 RX2 @ 115200]");
  Serial.println("  Unplug Jetson and jumper J6 Pin 14 (TX2) <-> Pin 16 (RX2).");
  ensureSerial2Hat();
  const char msg[] = "SERIAL2HAT_OK";
  Serial2Hat.print(msg);
  Serial2Hat.flush();
  delay(30);
  String got = "";
  while (Serial2Hat.available()) got += (char)Serial2Hat.read();
  Serial.print("  got '"); Serial.print(got);
  Serial.println(got == msg ? "' -> PASS" : "' -> FAIL");
}

void relayJetsonTest() {
  Serial.println("\n[Jetson <-> Portenta Serial2Hat Relay (10s, 115200 baud)]");
  Serial.println("  Sending 'Hello from UART2' every 1s; anything sent from Jetson prints here.");
  ensureSerial2Hat();
  uint32_t t0 = millis();
  uint32_t tTx = 0;
  String line = "";
  while (millis() - t0 < 10000) {
    while (Serial2Hat.available()) {
      char c = (char)Serial2Hat.read();
      if (c == '\r' || c == '\n') {
        if (line.length() > 0) {
          Serial.print("  UART2 RX: ");
          Serial.println(line);
          line = "";
        }
      } else if (line.length() < 120) {
        line += c;
      }
    }
    if (millis() - tTx >= 1000) {
      tTx = millis();
      Serial2Hat.println("Hello from UART2");
    }
  }
  Serial.println("[Relay test finished]");
}

void printMenu() {
  Serial.println("\n=== Motor 1 (TX1/RX1) & Motor 2 (TX3/RX3) Raw RX Test ===");
  Serial.println("1: Probe M1 raw RX (Serial1 J5 Pin 32 TX1 / Pin 29 RX1)");
  Serial.println("2: Loopback Serial1 (jumper J5 Pin 32 <-> Pin 29)");
  Serial.println("3: Probe M2 raw RX (Serial3 J5 Pin 8 TX3 / Pin 10 RX3)");
  Serial.println("4: Loopback Serial3 (jumper J5 Pin 8 <-> Pin 10)");
  Serial.println("5: Move M1 -> +15 deg (Serial1 + Brake 1)");
  Serial.println("6: Move M1 ->   0 deg (Serial1 + Brake 1)");
  Serial.println("7: Move M2 -> +15 deg (Serial3 + Brake 2)");
  Serial.println("8: Move M2 ->   0 deg (Serial3 + Brake 2)");
  Serial.println("9: Probe M1 & M2 together (Serial1 + Serial3 @ 921600)");
  Serial.println("b: Toggle Brake 1 (PD_4 / GPIO2 / J5 Pin 11)");
  Serial.println("c: Toggle Brake 2 (PG_10 / GPIO6 / J5 Pin 13)");
  Serial.println("t: Loopback Serial2Hat TX2/RX2 (J6 Pin 14 <-> Pin 16 @ 115200)");
  Serial.println("j: Jetson <-> Portenta Serial2Hat 10s relay test (PG_14/PG_9 @ 115200)");
  Serial.println("s: STOP ALL");
}

void setup() {
  pinMode(BRAKE1_PIN, OUTPUT);
  pinMode(BRAKE2_PIN, OUTPUT);
  digitalWrite(BRAKE1_PIN, LOW);
  digitalWrite(BRAKE2_PIN, LOW);
  Serial.begin(115200);
  while (!Serial && millis() < 4000) {}
  printMenu();
}

void loop() {
  if (!Serial.available()) return;
  char c = (char)Serial.read();
  if (c == '\r' || c == '\n' || c == ' ') return;

  switch (c) {
    case '1': probeMotorRaw(Serial1, "M1(Serial1)", true); break;
    case '2': loopbackPort(Serial1, "Serial1", "J5 Pin 32 (TX1) <-> Pin 29 (RX1)"); break;
    case '3': probeMotorRaw(Serial3, "M2(Serial3)", true); break;
    case '4': loopbackPort(Serial3, "Serial3", "J5 Pin 8 (TX3) <-> Pin 10 (RX3)"); break;
    case '5': runSlowMove(Serial1, BRAKE1_PIN, brake1Released, "M1 -> +15 deg", 15.0f); break;
    case '6': runSlowMove(Serial1, BRAKE1_PIN, brake1Released, "M1 -> 0 deg", 0.0f); break;
    case '7': runSlowMove(Serial3, BRAKE2_PIN, brake2Released, "M2 -> +15 deg", 15.0f); break;
    case '8': runSlowMove(Serial3, BRAKE2_PIN, brake2Released, "M2 -> 0 deg", 0.0f); break;
    case '9': testBothTogether(); break;
    case 'b':
    case 'B': toggleBrake(BRAKE1_PIN, brake1Released, "Brake 1 (PD_4)"); break;
    case 'c':
    case 'C': toggleBrake(BRAKE2_PIN, brake2Released, "Brake 2 (PG_10)"); break;
    case 't':
    case 'T': loopbackSerial2Hat(); break;
    case 'j':
    case 'J': relayJetsonTest(); break;
    case 's':
    case 'S': emergencyStopAll(); break;
    default: printMenu(); break;
  }
}
