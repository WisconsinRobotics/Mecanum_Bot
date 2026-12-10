#include <RoboClaw.h>
#include <EEPROM.h>
#include <avr/wdt.h>
#include <math.h>
#include <stdio.h>

// -------------------- CONFIG --------------------
const int MAX_SPEED = 100;
const unsigned long PACKET_TIMEOUT = 500;     // ms without a valid packet before stopping motors
const unsigned long HARD_FAIL_TIMEOUT = 1500; // ms while connected with no valid packet before restart
const unsigned long CONTROL_PERIOD = 20;      // 50 Hz motor & packet log rate
const unsigned long HEARTBEAT_PERIOD = 500;   // ms between liveness heartbeats

// Garbage & bad-frame reset thresholds
const uint16_t MAX_GARBAGE_BYTES = 20;        // non-printable / control bytes before triggering reset
const uint16_t MAX_BAD_FRAMES = 15;           // malformed <...> packets before triggering reset
const unsigned long GARBAGE_WINDOW_MS = 1000; // rolling window to count garbage/bad frames

// -------------------- DIAGNOSTICS (PERSISTS ACROSS RESETS IN EEPROM) --------------------
const int EEPROM_BOOT_ADDR = 0;
int bootCount = 0;
uint8_t lastResetFlags = 0;

// -------------------- ROBOCLAW (ELEGOO MEGA HARDWARE SERIAL) --------------------
// Serial1: RX1 = Pin 19, TX1 = Pin 18
#define controller1 0x80
RoboClaw Back(&Serial1, 10000);

// Serial2: RX2 = Pin 17, TX2 = Pin 16
#define controller2 0x81
RoboClaw Front(&Serial2, 10000);

// -------------------- XBEE (ELEGOO MEGA HARDWARE SERIAL3) --------------------
// Serial3: RX3 = Pin 15 (Connect to XBee DOUT), TX3 = Pin 14 (Connect to XBee DIN via level shifter if 3.3V)
#define XBeeSerial Serial3

unsigned long lastPacketTime = 0;
unsigned long lastControlTime = 0;
unsigned long lastHeartbeatTime = 0;
unsigned long faultWindowStart = 0;

uint16_t garbageByteCount = 0;
uint16_t badFrameCount = 0;

bool isConnected = false;
bool newPacketReceived = false;

// Parsed controller values
int lx = 0, ly = 0, rx = 0, ry = 0;
int btnA = 0, btnB = 0, btnX = 0, btnY = 0;

bool isPrintableOrLineBreak(uint8_t b) {
  return (b >= 32 && b <= 126) || (b == '\r') || (b == '\n');
}

void recordGarbageByte(unsigned long now) {
  if (faultWindowStart == 0 || (now - faultWindowStart > GARBAGE_WINDOW_MS)) {
    faultWindowStart = now;
    garbageByteCount = 0;
    badFrameCount = 0;
  }
  garbageByteCount++;
}

void recordBadFrame(unsigned long now) {
  if (faultWindowStart == 0 || (now - faultWindowStart > GARBAGE_WINDOW_MS)) {
    faultWindowStart = now;
    garbageByteCount = 0;
    badFrameCount = 0;
  }
  badFrameCount++;
}

void resetReasonToString(uint8_t flags, char* out, size_t len) {
  out[0] = '\0';
  if (flags & (1 << WDRF))  strncat(out, "WATCHDOG ", len - strlen(out) - 1);
  if (flags & (1 << BORF))  strncat(out, "BROWNOUT ", len - strlen(out) - 1);
  if (flags & (1 << EXTRF)) strncat(out, "EXTERNAL_RESET ", len - strlen(out) - 1);
  if (flags & (1 << PORF))  strncat(out, "POWER_ON ", len - strlen(out) - 1);
  if (out[0] == '\0') {
    strncpy(out, "UNKNOWN", len - 1);
    out[len - 1] = '\0';
  }
}

void triggerBoardReset() {
  Serial.flush();
  wdt_disable();
  wdt_enable(WDTO_15MS);
  while (true) {}
}

// -------------------- MOTOR SAFETY --------------------
void stopAllMotors() {
  Front.ForwardM1(controller2, 0);
  Front.ForwardM2(controller2, 0);
  Back.ForwardM1(controller1, 0);
  Back.ForwardM2(controller1, 0);
}

// -------------------- DRIVE --------------------
void driveMecanum(int rawX, int rawY, int rawR) {
  float y = rawY / 100.0f;
  float x = rawX / 100.0f;
  float r = rawR / 100.0f;

  if (fabsf(y) < 0.05f) y = 0.0f;
  if (fabsf(x) < 0.05f) x = 0.0f;
  if (fabsf(r) < 0.05f) r = 0.0f;

  float wheelFL = y + x + r;
  float wheelFR = y - x - r;
  float wheelBL = y - x + r;
  float wheelBR = y + x - r;

  float maxVal = max(max(fabsf(wheelFL), fabsf(wheelFR)),
                     max(fabsf(wheelBL), fabsf(wheelBR)));

  if (maxVal > 1.0f) {
    wheelFL /= maxVal;
    wheelFR /= maxVal;
    wheelBL /= maxVal;
    wheelBR /= maxVal;
  }

  int speedFL = static_cast<int>(wheelFL * MAX_SPEED);
  int speedFR = static_cast<int>(wheelFR * MAX_SPEED);
  int speedBL = static_cast<int>(wheelBL * MAX_SPEED);
  int speedBR = static_cast<int>(wheelBR * MAX_SPEED);

  (speedFL >= 0) ? Front.ForwardM1(controller2, speedFL)
                 : Front.BackwardM1(controller2, -speedFL);

  (speedFR >= 0) ? Front.ForwardM2(controller2, speedFR)
                 : Front.BackwardM2(controller2, -speedFR);

  (speedBL >= 0) ? Back.ForwardM1(controller1, speedBL)
                 : Back.BackwardM1(controller1, -speedBL);

  (speedBR >= 0) ? Back.ForwardM2(controller1, speedBR)
                 : Back.BackwardM2(controller1, -speedBR);
}

// -------------------- SERIAL GARBAGE & XBEE PARSER --------------------
void drainSerialRxGarbage(unsigned long now) {
  while (Serial.available() > 0) {
    uint8_t b = static_cast<uint8_t>(Serial.read());
    if (!isPrintableOrLineBreak(b)) {
      recordGarbageByte(now);
    }
  }
}

void readXBee(unsigned long now) {
  static char buffer[64];
  static uint8_t idx = 0;
  static bool frameHasGarbage = false;

  while (XBeeSerial.available() > 0) {
    uint8_t raw = static_cast<uint8_t>(XBeeSerial.read());

    if (!isPrintableOrLineBreak(raw)) {
      recordGarbageByte(now);
      frameHasGarbage = true;
    }

    char c = static_cast<char>(raw);

    if (c == '<') {
      idx = 0;
      frameHasGarbage = false;
    } else if (c == '>') {
      buffer[idx] = '\0';

      int v0, v1, v2, v3, v4, v5, v6, v7;
      int parsed = sscanf(buffer, "%d,%d,%d,%d,%d,%d,%d,%d",
                          &v0, &v1, &v2, &v3, &v4, &v5, &v6, &v7);

      if (!frameHasGarbage && parsed == 8) {
        lx = v0; ly = v1; rx = v2; ry = v3;
        btnA = v4; btnB = v5; btnX = v6; btnY = v7;

        if (!isConnected) {
          Serial.println("XBee controller stream active");
          isConnected = true;
        }
        lastPacketTime = now;
        newPacketReceived = true;
        garbageByteCount = 0;
        badFrameCount = 0;
      } else {
        recordBadFrame(now);
      }

      idx = 0;
      frameHasGarbage = false;
    } else if (idx < sizeof(buffer) - 1) {
      buffer[idx++] = c;
    } else {
      recordBadFrame(now);
      idx = 0;
      frameHasGarbage = false;
    }
  }
}

void checkFaultAndReset(unsigned long now) {
  if (faultWindowStart != 0 && (now - faultWindowStart > GARBAGE_WINDOW_MS)) {
    garbageByteCount = 0;
    badFrameCount = 0;
    faultWindowStart = 0;
  }

  bool garbageSpike = (garbageByteCount >= MAX_GARBAGE_BYTES) || (badFrameCount >= MAX_BAD_FRAMES);
  bool packetStalled = isConnected && ((now - lastPacketTime) > HARD_FAIL_TIMEOUT);

  if (garbageSpike || packetStalled) {
    stopAllMotors();
    char line[128];
    snprintf(line, sizeof(line),
             "\n[FAULT RESET] garbBytes:%u badFrames:%u stalled:%d -> restarting Mega\n",
             garbageByteCount, badFrameCount, packetStalled ? 1 : 0);
    Serial.print(line);
    delay(50);
    triggerBoardReset();
  }
}

// -------------------- SETUP --------------------
void setup() {
  lastResetFlags = MCUSR;
  MCUSR = 0;
  wdt_disable();

  EEPROM.get(EEPROM_BOOT_ADDR, bootCount);
  bootCount++;
  EEPROM.put(EEPROM_BOOT_ADDR, bootCount);

  Serial.begin(115200);
  delay(200);

  Serial1.begin(38400);
  Back.begin(38400);

  Serial2.begin(38400);
  Front.begin(38400);

  XBeeSerial.begin(9600);

  stopAllMotors();

  char reasonStr[64];
  resetReasonToString(lastResetFlags, reasonStr, sizeof(reasonStr));

  char banner[160];
  snprintf(banner, sizeof(banner),
           "=== BOOT #%d | Reset Reason: %s (0x%02X) ===",
           bootCount, reasonStr, lastResetFlags);
  Serial.println(banner);
  Serial.println("Listening for XBee controller packets...");
}

// -------------------- LOOP --------------------
void loop() {
  unsigned long now = millis();

  drainSerialRxGarbage(now);
  readXBee(now);
  checkFaultAndReset(now);

  now = millis();

  if (now - lastHeartbeatTime >= HEARTBEAT_PERIOD) {
    lastHeartbeatTime = now;
    char hb[128];
    snprintf(hb, sizeof(hb),
             "HB | boot:%d | t:%lu ms | conn:%d | garb:%u | bad:%u",
             bootCount, now, isConnected ? 1 : 0, garbageByteCount, badFrameCount);
    Serial.println(hb);
  }

  if (isConnected && (now - lastPacketTime > PACKET_TIMEOUT)) {
    Serial.println("XBee signal lost -> stopping motors");
    stopAllMotors();
    isConnected = false;
    newPacketReceived = false;
  }

  if (isConnected && (now - lastControlTime >= CONTROL_PERIOD)) {
    lastControlTime = now;
    if (newPacketReceived) {
      driveMecanum(lx, ly, rx);
      char logBuf[64];
      snprintf(logBuf, sizeof(logBuf), "Lx:%d LY:%d RX:%d", lx, ly, rx);
      Serial.println(logBuf);
      newPacketReceived = false;
    }
  }
}