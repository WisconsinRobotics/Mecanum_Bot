#include <Bluepad32.h>
#include <RoboClaw.h>
#include <math.h>

// -------------------- CONFIG --------------------
const int MAX_SPEED = 64;
const uint8_t maxGamepads = 1;
const unsigned long INPUT_TIMEOUT = 3000; // ms before we consider controller frozen
int speed;
// -------------------- ROBOCLAW --------------------
#define RX0 13
#define TX0 12
#define controller1 0x80
RoboClaw Back(&Serial1, 10000);

#define RX2 26
#define TX2 27
#define controller2 0x81
RoboClaw Front(&Serial2, 10000);

// -------------------- GAMEPAD --------------------
GamepadPtr myGamepads[maxGamepads];
unsigned long lastInputTime = 0;

// -------------------- MOTOR SAFETY --------------------
void stopAllMotors() {
  Front.ForwardM1(controller2, 0);
  Front.ForwardM2(controller2, 0);
  Back.ForwardM1(controller1, 0);
  Back.ForwardM2(controller1, 0);
}

// -------------------- CALLBACKS --------------------
void onConnectedGamepad(GamepadPtr gp) {
  for (int i = 0; i < maxGamepads; i++) {
    if (myGamepads[i] == nullptr) {
      Serial.printf("✅ Gamepad connected at index %d\n", i);
      myGamepads[i] = gp;
      lastInputTime = millis();
      return;
    }
  }
  Serial.println("⚠️ No empty slot for new gamepad");
}

void onDisconnectedGamepad(GamepadPtr gp) {
  for (int i = 0; i < maxGamepads; i++) {
    if (myGamepads[i] == gp) {
      Serial.printf("❌ Gamepad disconnected from index %d\n", i);
      myGamepads[i] = nullptr;
      stopAllMotors();
      return;
    }
  }
}



// -------------------- DRIVE --------------------
void handleGamepad(GamepadPtr gp) {
  if (!gp || !gp->isConnected()) {
    stopAllMotors();
    return;
  }

  // Read joystick
  float y = -gp->axisY() / 512.0;
  float x =  gp->axisX() / 512.0;
  float r =  gp->axisRX() / 512.0;

  // Detect real activity
  if (gp->axisX() != 0 || gp->axisY() != 0 ||
      gp->axisRX() != 0 || gp->buttons() != 0) {
    lastInputTime = millis();
  }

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

/*
// -------------------- BLUETOOTH RECOVERY --------------------
void checkBluetoothHealth() {
  GamepadPtr gp = myGamepads[0];

  if (gp && gp->isConnected()) {
    if (millis() - lastInputTime > INPUT_TIMEOUT) {
      Serial.println("⚠️ Controller frozen → forcing disconnect");

      stopAllMotors();

      // Remove reference so reconnect works cleanly
      myGamepads[0] = nullptr;

      // Force disconnect (this is the correct Bluepad32 method)
      gp->disconnect();

      lastInputTime = millis();
    }
  }
}
*/
// -------------------- SETUP --------------------
void setup() {
  Serial.begin(115200);

  Serial1.begin(38400, SERIAL_8N1, RX0, TX0);
  Back.begin(38400);

  Serial2.begin(38400, SERIAL_8N1, RX2, TX2);
  Front.begin(38400);

  Serial.println("🚀 Starting Bluepad32...");
  Serial.printf("Firmware: %s\n", BP32.firmwareVersion());

  const uint8_t *addr = BP32.localBdAddress();
  Serial.printf("BD Addr: %02X:%02X:%02X:%02X:%02X:%02X\n",
                addr[0], addr[1], addr[2],
                addr[3], addr[4], addr[5]);

  BP32.setup(&onConnectedGamepad, &onDisconnectedGamepad);

  // ⚠️ Leave disabled unless debugging pairing
  // BP32.forgetBluetoothKeys();
}

// -------------------- LOOP --------------------
void loop() {
  BP32.update();

  //checkBluetoothHealth();
  
  handleGamepad(myGamepads[0]);
}