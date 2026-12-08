#include <RoboClaw.h>
#include <SoftwareSerial.h>
#include <math.h>

// -------------------- CONFIG --------------------
const int MAX_SPEED = 64;
const unsigned long PACKET_TIMEOUT = 500; // ms without a packet before stopping motors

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
bool isConnected = false;

// Parsed controller values
int lx = 0, ly = 0, rx = 0, ry = 0;
int btnA = 0, btnB = 0, btnX = 0, btnY = 0;

// -------------------- MOTOR SAFETY --------------------
void stopAllMotors() {
  Front.ForwardM1(controller2, 0);
  Front.ForwardM2(controller2, 0);
  Back.ForwardM1(controller1, 0);
  Back.ForwardM2(controller1, 0);
}

// -------------------- DRIVE --------------------
void driveMecanum(int rawX, int rawY, int rawR) {
  // Python sends -100 to 100 (with Up already positive)
  float y = rawY / 100.0;
  float x = rawX / 100.0;
  float r = rawR / 100.0;

  // Deadzone
  if (fabs(y) < 0.05) y = 0;
  if (fabs(x) < 0.05) x = 0;
  if (fabs(r) < 0.05) r = 0;

  // Mecanum math
  float wheelFL = y + x + r;
  float wheelFR = y - x - r;
  float wheelBL = y - x + r;
  float wheelBR = y + x - r;

  // Normalize
  float maxVal = max(max(fabs(wheelFL), fabs(wheelFR)),
                     max(fabs(wheelBL), fabs(wheelBR)));

  if (maxVal > 1.0) {
    wheelFL /= maxVal;
    wheelFR /= maxVal;
    wheelBL /= maxVal;
    wheelBR /= maxVal;
  }

  int speedFL = wheelFL * MAX_SPEED;
  int speedFR = wheelFR * MAX_SPEED;
  int speedBL = wheelBL * MAX_SPEED;
  int speedBR = wheelBR * MAX_SPEED;

  // Apply speeds
  (speedFL >= 0) ? Front.ForwardM1(controller2, speedFL)
                 : Front.BackwardM1(controller2, -speedFL);

  (speedFR >= 0) ? Front.ForwardM2(controller2, speedFR)
                 : Front.BackwardM2(controller2, -speedFR);

  (speedBL >= 0) ? Back.ForwardM1(controller1, speedBL)
                 : Back.BackwardM1(controller1, -speedBL);

  (speedBR >= 0) ? Back.ForwardM2(controller1, speedBR)
                 : Back.BackwardM2(controller1, -speedBR);
}

// -------------------- XBEE PARSER --------------------
void readXBee() {
  static char buffer[64];
  static uint8_t idx = 0;

  while (XBeeSerial.available()) {
    char c = XBeeSerial.read();

    if (c == '<') {
      // Start of a new packet
      idx = 0;
    } else if (c == '>') {
      // End of packet: null-terminate and parse
      buffer[idx] = '\0';

      int parsed = sscanf(buffer, "%d,%d,%d,%d,%d,%d,%d,%d",
                          &lx, &ly, &rx, &ry, &btnA, &btnB, &btnX, &btnY);

      if (parsed == 8) {
        if (!isConnected) {
          Serial.println("✅ XBee controller stream active");
          isConnected = true;
        }
        lastPacketTime = millis();
        driveMecanum(lx, ly, rx);
      }
      idx = 0;
    } else if (idx < sizeof(buffer) - 1) {
      buffer[idx++] = c;
    }
  }
}

// -------------------- SETUP --------------------
void setup() {
  Serial.begin(115200);

  Serial1.begin(38400, SERIAL_8N1, RX0, TX0);
  Back.begin(38400);

  Serial2.begin(38400, SERIAL_8N1, RX2, TX2);
  Front.begin(38400);

  XBeeSerial.begin(9600);

  stopAllMotors();
  Serial.println("🚀 Listening for XBee controller packets...");
}

// -------------------- LOOP --------------------
void loop() {
  readXBee();

  // Failsafe: stop motors if packets stop arriving for 500ms
  if (isConnected && (millis() - lastPacketTime > PACKET_TIMEOUT)) {
    Serial.println("⚠️ XBee signal lost -> stopping motors");
    stopAllMotors();
    isConnected = false;
  }
}