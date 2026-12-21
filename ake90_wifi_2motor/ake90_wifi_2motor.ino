/*
  AKE90-8 x2 + magnetic brake x2 - WiFi AP control (Arduino Portenta H7 + Hat Carrier)

  1. Connect phone/laptop to WiFi  SSID: AKE90-Robot1   password: robot1234
  2. Open http://192.168.3.1/ in a browser (also printed in Serial Monitor at 115200 baud)

  Wiring (3.3V TTL UART @ 921600 baud, TX/RX crossed, common GND):
    Motor 1 UART <-> Hat Carrier J5 Pin 32 (TX1 -> Motor RX), Pin 29 (RX1 <- Motor TX)
    Motor 2 UART <-> Hat Carrier J5 Pin  8 (TX3 -> Motor RX), Pin 10 (RX3 <- Motor TX)
    Brake 1      <-  Hat Carrier J5 Pin 11 (GPIO2 / PD_4)
    Brake 2      <-  Hat Carrier J5 Pin 13 (GPIO6 / PG_10)

  Note: Using Serial1 (TX1/RX1) and Serial3 (TX3/RX3) directly on the J5 header.

  Brake pin HIGH = coil energised = brake released (power-off brake).
  Pins start LOW at boot, so both brakes start engaged (keep a 10k gate pulldown).

  Verified V3 UART protocol (0xAA ... 0xBB, CRC16-CCITT):
    0x3C (60) COMM_SET_POS_SPD    : int32(deg * 1000), int32(erpm), int32(erpm/s)
    0x40 (64) COMM_SET_POS_ORIGIN : uint8(1 = permanent)
    0x45 (69) COMM_GET_VALUES     : telemetry (V, I, ERPM, output Deg)
    0x47 (71) COMM_SET_CURRENT    : int32(0)

  Credit & License:
    Author    : Mohd Fadli
    Email     : paliezas@gmail.com
    GitHub    : https://github.com/zackpuse/AKE90-8-cubemars
    Copyright : Copyright (c) 2026 Mohd Fadli
    License   : MIT License (see LICENSE)
    SPDX-License-Identifier: MIT
*/

#include <Arduino.h>
#include <WiFi.h>

// ---------- WiFi ----------
const char AP_SSID[] = "AKE90-Robot1";
const char AP_PASS[] = "robot1234";     // at least 8 characters
WiFiServer server(80);

// ---------- Motor / brake config ----------
#define UART_BAUD   921600
#define BRAKE1_PIN  PD_4                // Hat Carrier J5 Pin 11 (GPIO2)
#define BRAKE2_PIN  PG_10               // Hat Carrier J5 Pin 13 (GPIO6)

const float GEAR_RATIO    = 8.0f;
const int   POLE_PAIRS    = 21;
const float POS_SCALE_3C  = 1000.0f;    // verified on both motors: 30000 -> 30.00 deg

const uint8_t  COMM_SET_POS_SPD    = 0x3C;
const uint8_t  COMM_SET_POS_ORIGIN = 0x40;
const uint8_t  COMM_GET_VALUES     = 0x45;
const uint8_t  COMM_SET_CURRENT    = 0x47;

const uint16_t BRAKE_RELEASE_MS = 120;
const uint16_t BRAKE_ENGAGE_MS  = 120;
const uint32_t CMD_PERIOD_MS    = 50;
const uint32_t POLL_IDLE_MS     = 400;
const uint32_t POLL_MOVE_MS     = 150;
const uint32_t ONLINE_TIMEOUT_MS = 1500;

// Safety limits for values coming from the web page
const float   ANGLE_MIN_DEG     = -180.0f;
const float   ANGLE_MAX_DEG     = 180.0f;
const int32_t SPEED_MIN_ERPM    = 200;
const int32_t SPEED_MAX_ERPM    = 10000;
const int32_t ACCEL_MIN_ERPMS   = 200;
const int32_t ACCEL_MAX_ERPMS   = 20000;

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
  int32_t  speedErpm;
  int32_t  accelErpmS;
  RxParse  rxState;
  uint8_t  rxLen;
  uint8_t  rxIdx;
  uint8_t  rxBuf[96];
};

Axis ax[2] = {
  { &Serial1, BRAKE1_PIN, IDLE, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, false, false, 1200, 2000, WAIT_HEAD, 0, 0, {0} },
  { &Serial3, BRAKE2_PIN, IDLE, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, false, false, 1200, 2000, WAIT_HEAD, 0, 0, {0} },
};

// ---------- Binary helpers & UART protocol ----------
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
  a.targetDeg = deg;
  digitalWrite(a.brakePin, HIGH);                 // release brake
  a.st = RELEASING;
  a.tNext = millis() + BRAKE_RELEASE_MS;
}

void stopAxis(Axis &a) {
  digitalWrite(a.brakePin, LOW);                  // brake first
  if (!a.online) a.posValid = false;
  a.st = ENGAGING;
  a.tNext = millis() + BRAKE_ENGAGE_MS;           // then motor current -> 0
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
        digitalWrite(a.brakePin, LOW);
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

// ---------- Web page ----------
const char PAGE[] = R"HTML(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>AKE90 Control</title>
<style>
:root{--bg:#fff;--fg:#1a1a1a;--card:#f3f4f6;--line:#d1d5db;--acc:#2563eb;--bad:#dc2626}
@media(prefers-color-scheme:dark){:root{--bg:#111418;--fg:#e5e7eb;--card:#1b2027;--line:#323a45;--acc:#3b82f6;--bad:#ef4444}}
body{font-family:system-ui,sans-serif;background:var(--bg);color:var(--fg);margin:0;padding:14px;max-width:520px;margin-inline:auto}
h1{font-size:1.15rem;margin:0 0 10px}.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:12px;margin-bottom:12px}
.row{display:flex;gap:8px;flex-wrap:wrap;align-items:center;margin-top:8px}
button,input{font:inherit;padding:10px 12px;border-radius:8px;border:1px solid var(--line);background:var(--bg);color:var(--fg)}
button{background:var(--acc);color:#fff;border:none}button.sec{background:var(--bg);color:var(--fg);border:1px solid var(--line)}
button.stop{background:var(--bad);font-weight:700;width:100%;padding:16px}
input{width:96px}.st{font-size:.9rem;margin-top:4px}#msg{font-size:.85rem;min-height:1.2em}
</style></head><body><h1>AKE90-8 control (WiFi)</h1><div id="axes"></div>
<button class="stop" onclick="send(0,'s','')">STOP ALL (brake on, motors off)</button>
<div id="msg"></div>
<script>
const names=['Brake ON (idle)','Releasing brake','Moving','Brake engaging'];
const ax=document.getElementById('axes');
for(let m=1;m<=2;m++){ax.insertAdjacentHTML('beforeend',`<div class="card"><b>Motor ${m}</b>
<div class="st" id="st${m}">-</div>
<div class="row"><input id="a${m}" type="number" value="15"> deg <button onclick="send(${m},'p',document.getElementById('a${m}').value)">Go to</button>
<button class="sec" onclick="send(${m},'z','0')">Set Zero</button></div>
<div class="row"><button class="sec" onclick="send(${m},'r',-10)">-10</button><button class="sec" onclick="send(${m},'r',-1)">-1</button>
<button class="sec" onclick="send(${m},'r',1)">+1</button><button class="sec" onclick="send(${m},'r',10)">+10</button></div>
<div class="row">Speed <input id="v${m}" type="number" value="1200" step="100"><button class="sec" onclick="send(${m},'v',document.getElementById('v${m}').value)">Set</button></div>
<div class="row">Accel <input id="c${m}" type="number" value="2000" step="100"><button class="sec" onclick="send(${m},'a',document.getElementById('c${m}').value)">Set</button></div>
<button class="stop" style="margin-top:8px;padding:10px" onclick="send(${m},'s','')">Stop motor ${m}</button></div>`)}
function send(m,c,v){fetch(`/cmd?m=${m}&c=${c}&v=${v}`).then(r=>r.json()).then(j=>{document.getElementById('msg').textContent=j.msg}).catch(()=>{document.getElementById('msg').textContent='No connection'})}
function poll(){fetch('/status').then(r=>r.json()).then(j=>{j.m.forEach((x,i)=>{
const link=x.on?(x.v.toFixed(1)+'V '+x.i.toFixed(2)+'A'):'offline';
document.getElementById('st'+(i+1)).textContent=names[x.s]+' | '+(x.ok?x.d.toFixed(2)+' deg':'angle ?')+' | '+link
})}).catch(()=>{})}
setInterval(poll,400);poll();
</script></body></html>)HTML";

// ---------- HTTP helpers ----------
String param(const String &r, const char *key) {
  int i = r.indexOf(key);
  if (i < 0) return "";
  i += strlen(key);
  int e = i;
  while (e < (int)r.length() && r[e] != '&' && r[e] != ' ') e++;
  return r.substring(i, e);
}

void sendHeader(WiFiClient &c, const char *type) {
  c.print("HTTP/1.1 200 OK\r\nContent-Type: ");
  c.print(type);
  c.print("\r\nConnection: close\r\n\r\n");
}

void sendJson(WiFiClient &c, const String &body) {
  sendHeader(c, "application/json");
  c.print(body);
}

void handleCmd(WiFiClient &c, const String &req) {
  String ms = param(req, "?m=");
  String cmd = param(req, "&c=");
  String vs = param(req, "&v=");
  if (ms.length() == 0 || cmd.length() == 0) { sendJson(c, "{\"msg\":\"bad request\"}"); return; }
  int m = ms.toInt();
  float v = vs.toFloat();
  if (m < 0 || m > 2) { sendJson(c, "{\"msg\":\"bad motor number\"}"); return; }

  // STOP: always allowed, all motors (m=0) or one
  if (cmd == "s") {
    for (int i = 0; i < 2; i++) if (m == 0 || m == i + 1) stopAxis(ax[i]);
    sendJson(c, "{\"msg\":\"STOP: brake on, motor off\"}");
    return;
  }
  if (m == 0) { sendJson(c, "{\"msg\":\"choose motor 1 or 2\"}"); return; }
  Axis &a = ax[m - 1];

  if (cmd == "z") {
    if (a.st != IDLE) { sendJson(c, "{\"msg\":\"motor busy\"}"); return; }
    sendSetOrigin(a);
    a.lastDeg = 0.0f;
    a.tLastPoll = millis() - POLL_IDLE_MS + 100;
    sendJson(c, "{\"msg\":\"zero origin saved\"}");
    return;
  }
  if (vs.length() == 0) { sendJson(c, "{\"msg\":\"value is empty\"}"); return; }

  if (cmd == "v") {
    if (v < SPEED_MIN_ERPM || v > SPEED_MAX_ERPM) { sendJson(c, "{\"msg\":\"speed out of range\"}"); return; }
    a.speedErpm = (int32_t)v;
    sendJson(c, "{\"msg\":\"speed set\"}");
    return;
  }
  if (cmd == "a") {
    if (v < ACCEL_MIN_ERPMS || v > ACCEL_MAX_ERPMS) { sendJson(c, "{\"msg\":\"accel out of range\"}"); return; }
    a.accelErpmS = (int32_t)v;
    sendJson(c, "{\"msg\":\"accel set\"}");
    return;
  }
  if (cmd == "p" || cmd == "r") {
    if (a.st != IDLE) { sendJson(c, "{\"msg\":\"motor busy\"}"); return; }
    if (cmd == "r" && !a.posValid) { sendJson(c, "{\"msg\":\"position unknown: do a Go to move first\"}"); return; }
    float target = (cmd == "r") ? a.lastDeg + v : v;
    if (target < ANGLE_MIN_DEG || target > ANGLE_MAX_DEG) { sendJson(c, "{\"msg\":\"angle out of range\"}"); return; }
    startMove(a, target);
    sendJson(c, "{\"msg\":\"moving\"}");
    return;
  }
  sendJson(c, "{\"msg\":\"unknown command\"}");
}

void handleStatus(WiFiClient &c) {
  String s = "{\"m\":[";
  for (int i = 0; i < 2; i++) {
    if (i) s += ",";
    s += "{\"s\":" + String((int)ax[i].st) + ",\"d\":" + String(ax[i].lastDeg, 2) +
         ",\"ok\":" + String(ax[i].posValid ? 1 : 0) +
         ",\"on\":" + String(ax[i].online ? 1 : 0) +
         ",\"v\":" + String(ax[i].voltage, 1) +
         ",\"i\":" + String(ax[i].current, 2) + "}";
  }
  s += "]}";
  sendJson(c, s);
}

void handleClient() {
  WiFiClient client = server.available();
  if (!client) return;
  String req = "";
  uint32_t t0 = millis();
  while (client.connected() && millis() - t0 < 150) {
    updateAxis(ax[0]);                         // keep brakes timed while waiting
    updateAxis(ax[1]);
    if (client.available()) {
      char ch = client.read();
      if (ch == '\n') break;
      if (ch != '\r') req += ch;
      if (req.length() > 200) break;
      t0 = millis();
    }
  }
  delay(2);
  while (client.available()) client.read();    // drop remaining headers

  if (req.startsWith("GET /cmd"))         handleCmd(client, req);
  else if (req.startsWith("GET /status")) handleStatus(client);
  else if (req.startsWith("GET / ")) {
    sendHeader(client, "text/html");
    size_t len = strlen(PAGE);
    for (size_t i = 0; i < len; i += 256) {
      size_t n = (len - i < 256) ? (len - i) : 256;
      client.write((const uint8_t *)(PAGE + i), n);
    }
  } else {
    client.print("HTTP/1.1 404 Not Found\r\nConnection: close\r\n\r\n");
  }
  client.stop();
}

// ---------- setup / loop ----------
void setup() {
  for (int i = 0; i < 2; i++) {
    pinMode(ax[i].brakePin, OUTPUT);
    digitalWrite(ax[i].brakePin, LOW);         // brakes engaged
    ax[i].ser->begin(UART_BAUD);
  }
  Serial.begin(115200);

  int s = WiFi.beginAP(AP_SSID, AP_PASS);
  Serial.print("beginAP status: "); Serial.println(s);
  delay(2000);
  server.begin();
  Serial.print("AP: "); Serial.println(AP_SSID);
  Serial.print("Open http://"); Serial.println(WiFi.localIP());
}

void loop() {
  handleClient();
  updateAxis(ax[0]);
  updateAxis(ax[1]);
}
