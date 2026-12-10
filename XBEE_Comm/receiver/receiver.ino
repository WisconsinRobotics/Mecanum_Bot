#include <RoboClaw.h>
#include <SoftwareSerial.h>
#include <esp_system.h>
#include <math.h>

// -------------------- CONFIG --------------------
const int MAX_SPEED = 50;
const unsigned long PACKET_TIMEOUT = 500;     // ms without a valid packet before stopping motors
const unsigned long HARD_FAIL_TIMEOUT = 1500; // ms while connected with no valid packet before restart
const unsigned long CONTROL_PERIOD = 20;      // 50 Hz motor & packet log rate
const unsigned long HEARTBEAT_PERIOD = 500;   // ms between liveness heartbeats

// Garbage & bad-frame reset thresholds
const uint16_t MAX_GARBAGE_BYTES = 20;        // non-printable / control bytes before triggering reset
const uint16_t MAX_BAD_FRAMES = 15;           // malformed <...> packets before triggering reset
const unsigned long GARBAGE_WINDOW_MS = 1000; // rolling window to count garbage/bad frames

// -------------------- DIAGNOSTICS (PERSISTS ACROSS RESETS) --------------------
RTC_DATA_ATTR int bootCount = 0;

// -------------------- ROBOCLAW --------------------
#define RX0 13
#define TX0 12
#define controller1 0x80
RoboClaw Back(&Serial1, 10000);

#define RX2 26
#define TX2 27
#define controller2 0x81
RoboClaw Front(&Serial2, 10000);

// -------------------- XBEE --------------------
#define XBEE_RX 16 // Connect to XBee Pin 2 (DOUT)
#define XBEE_TX 17 // Connect to XBee Pin 3 (DIN)
SoftwareSerial XBeeSerial(XBEE_RX, XBEE_TX);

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

const char* resetReasonToString(esp_reset_reason_t reason) {
  switch (reason) {
    case ESP_RST_POWERON:   return "POWERON";
    case ESP_RST_EXT:       return "EXT_PIN_EN";
    case ESP_RST_SW:        return "SOFTWARE_RESTART";
    case ESP_RST_PANIC:     return "EXCEPTION_PANIC";
    case ESP_RST_INT_WDT:   return "INT_WATCHDOG";
    case ESP_RST_TASK_WDT:  return "TASK_WATCHDOG";
    case ESP_RST_WDT:       return "OTHER_WATCHDOG";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP_EXIT";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "UNKNOWN";
  }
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
    Serial.printf("\n[FAULT RESET] garbBytes:%u badFrames:%u stalled:%d -> restarting ESP32\n",
                  garbageByteCount, badFrameCount, packetStalled ? 1 : 0);
    Serial.flush();
    delay(50);
    ESP.restart();
  }
}

// -------------------- SETUP --------------------
void setup() {
  bootCount++;
  esp_reset_reason_t reason = esp_reset_reason();

  Serial.begin(115200);
  delay(200);

  Serial1.begin(38400, SERIAL_8N1, RX0, TX0);
  Back.begin(38400);

  Serial2.begin(38400, SERIAL_8N1, RX2, TX2);
  Front.begin(38400);

  XBeeSerial.begin(9600);

  stopAllMotors();
  Serial.printf("=== BOOT #%d | Reset Reason: %s (%d) ===\n",
                bootCount, resetReasonToString(reason), static_cast<int>(reason));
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
    Serial.printf("HB | boot:%d | t:%lu ms | conn:%d | garb:%u | bad:%u\n",
                  bootCount, now, isConnected ? 1 : 0, garbageByteCount, badFrameCount);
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
      Serial.printf("Lx:%d LY:%d RX:%d\n", lx, ly, rx);
      newPacketReceived = false;
    }
  }
}