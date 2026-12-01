/*
  FORCE Mobile Robot + 4-DOF EEZYbotARM
  Reconstructed firmware based on the FORCE project report.

  IMPORTANT:
  - This is a reconstruction from the report, not the recovered original source.
  - PCA9685 mapping was confirmed by the user:
      CH0 Base, CH1 Shoulder, CH2 Elbow, CH3 Gripper.
  - Test with wheels lifted and servo linkages unloaded first.
*/

#include <Arduino.h>
#include <Wire.h>
#include <PS2X_lib.h>
#include <Adafruit_PWMServoDriver.h>

// -------------------- Pin configuration (from FORCE report) --------------------
constexpr uint8_t PS2_DAT = 19;
constexpr uint8_t PS2_CMD = 23;
constexpr uint8_t PS2_CLK = 18;
constexpr uint8_t PS2_ATT = 5;

constexpr uint8_t IN1 = 14;
constexpr uint8_t IN2 = 12;  // ESP32 strapping pin: verify boot behavior on your board.
constexpr uint8_t IN3 = 25;
constexpr uint8_t IN4 = 26;
constexpr uint8_t ENA = 13;
constexpr uint8_t ENB = 27;

constexpr int I2C_SDA = 21;
constexpr int I2C_SCL = 22;

// -------------------- PCA9685 mapping (confirmed by user) ----------------------
constexpr uint8_t CH_BASE     = 0;
constexpr uint8_t CH_SHOULDER = 1;
constexpr uint8_t CH_ELBOW    = 2;
constexpr uint8_t CH_GRIPPER  = 3;

// -------------------- Servo calibration defaults -------------------------------
// Typical starting pulse range. Calibrate carefully for the actual servos.
constexpr uint16_t SERVO_MIN_US = 500;
constexpr uint16_t SERVO_MAX_US = 2500;
constexpr float SERVO_FREQ_HZ = 50.0f;

// -------------------- Project control parameters ------------------------------
// The report defines the ranges/step behavior but does not specify initial speed
// or stepSpeed. These are implementation defaults and can be tuned.
int speedFactor = 150;
constexpr int stepSpeed = 15;

constexpr int JOYSTICK_CENTER = 127;
constexpr int JOYSTICK_DEADZONE = 20;
constexpr float alpha = 0.05f;

// Initial pose defaults (not specified in the report). Verify mechanically.
float baseAngle = 90.0f;
float shoulderAngle = 90.0f;
float elbowAngle = 180.0f;
float gripAngle = 40.0f;

PS2X ps2x;
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

enum ControlMode {
  CAR_MODE,
  MANUAL_ARM_MODE,
  AUTOMATIC_ARM_MODE
};

ControlMode currentMode = CAR_MODE;
bool ps2Ready = false;

// -------------------- Utility functions ----------------------------------------
int clampInt(int value, int low, int high) {
  return (value < low) ? low : (value > high) ? high : value;
}

float clampFloat(float value, float low, float high) {
  return (value < low) ? low : (value > high) ? high : value;
}

uint16_t microsecondsToTicks(uint16_t pulseUs) {
  // PCA9685 has 4096 ticks per PWM period.
  return (uint32_t)pulseUs * 4096UL * (uint32_t)SERVO_FREQ_HZ / 1000000UL;
}

void writeServoAngle(uint8_t channel, float angle) {
  angle = clampFloat(angle, 0.0f, 180.0f);
  uint16_t pulseUs = SERVO_MIN_US +
      (uint16_t)((SERVO_MAX_US - SERVO_MIN_US) * (angle / 180.0f));
  pwm.setPWM(channel, 0, microsecondsToTicks(pulseUs));
}

void writeAllArmServos() {
  writeServoAngle(CH_BASE, baseAngle);
  writeServoAngle(CH_SHOULDER, shoulderAngle);
  writeServoAngle(CH_ELBOW, elbowAngle);
  writeServoAngle(CH_GRIPPER, gripAngle);
}

// Smoothly move all joints toward a target pose.
// The report specifies gradual step movement with a short delay for auto mode.
void moveArmTo(float targetBase, float targetShoulder,
               float targetElbow, float targetGrip) {
  targetBase = clampFloat(targetBase, 0, 180);
  targetShoulder = clampFloat(targetShoulder, 0, 180);
  targetElbow = clampFloat(targetElbow, 0, 180);
  targetGrip = clampFloat(targetGrip, 0, 80);

  while (fabs(baseAngle - targetBase) > 0.5f ||
         fabs(shoulderAngle - targetShoulder) > 0.5f ||
         fabs(elbowAngle - targetElbow) > 0.5f ||
         fabs(gripAngle - targetGrip) > 0.5f) {

    if (baseAngle < targetBase) baseAngle = min(baseAngle + 1.0f, targetBase);
    else if (baseAngle > targetBase) baseAngle = max(baseAngle - 1.0f, targetBase);

    if (shoulderAngle < targetShoulder) shoulderAngle = min(shoulderAngle + 1.0f, targetShoulder);
    else if (shoulderAngle > targetShoulder) shoulderAngle = max(shoulderAngle - 1.0f, targetShoulder);

    if (elbowAngle < targetElbow) elbowAngle = min(elbowAngle + 1.0f, targetElbow);
    else if (elbowAngle > targetElbow) elbowAngle = max(elbowAngle - 1.0f, targetElbow);

    if (gripAngle < targetGrip) gripAngle = min(gripAngle + 1.0f, targetGrip);
    else if (gripAngle > targetGrip) gripAngle = max(gripAngle - 1.0f, targetGrip);

    writeAllArmServos();
    delay(12);  // Short delay for gradual motion; tune after mechanical testing.
  }
}

// -------------------- L298N motor control --------------------------------------
void setMotor(int left, int right) {
  left = clampInt(left, -255, 255);
  right = clampInt(right, -255, 255);

  if (left > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, left);
  } else if (left < 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, abs(left));
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, 0);
  }

  if (right > 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, right);
  } else if (right < 0) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    analogWrite(ENB, abs(right));
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, 0);
  }
}

void stopMotor() {
  setMotor(0, 0);
}

void forward(int spd)  { setMotor(spd, spd); }
void backward(int spd) { setMotor(-spd, -spd); }
void turnRight(int spd){ setMotor(spd, -spd); }
void turnLeft(int spd) { setMotor(-spd, spd); }

// -------------------- Operating modes ------------------------------------------
void controlCar() {
  if (ps2x.ButtonPressed(PSB_TRIANGLE)) {
    speedFactor = clampInt(speedFactor + stepSpeed, 0, 255);
    Serial.printf("Speed: %d\n", speedFactor);
  }

  if (ps2x.ButtonPressed(PSB_CROSS)) {
    speedFactor = clampInt(speedFactor - stepSpeed, 0, 255);
    Serial.printf("Speed: %d\n", speedFactor);
  }

  if (ps2x.Button(PSB_PAD_UP)) {
    forward(speedFactor);
  } else if (ps2x.Button(PSB_PAD_DOWN)) {
    backward(speedFactor);
  } else if (ps2x.Button(PSB_PAD_LEFT)) {
    turnLeft(speedFactor);
  } else if (ps2x.Button(PSB_PAD_RIGHT)) {
    turnRight(speedFactor);
  } else {
    stopMotor();
  }
}

void controlArmManual() {
  int rx = ps2x.Analog(PSS_RX);
  int ly = ps2x.Analog(PSS_LY);

  if (abs(rx - JOYSTICK_CENTER) < JOYSTICK_DEADZONE) rx = JOYSTICK_CENTER;
  if (abs(ly - JOYSTICK_CENTER) < JOYSTICK_DEADZONE) ly = JOYSTICK_CENTER;

  float targetShoulder = map(rx, 0, 255, 0, 180);
  float targetElbow = map(ly, 0, 255, 180, 0);  // Reversed mapping from report.

  shoulderAngle += (targetShoulder - shoulderAngle) * alpha;
  elbowAngle += (targetElbow - elbowAngle) * alpha;

  // Report: L1 decreases gripper angle; L2 increases it by 0.5 deg per loop.
  if (ps2x.Button(PSB_L1)) gripAngle -= 0.5f;
  if (ps2x.Button(PSB_L2)) gripAngle += 0.5f;

  // Report: Circle and Square rotate base in opposite directions by 2 deg.
  // Direction assignment is a practical convention; reverse if the physical
  // direction differs from the original robot's behavior.
  if (ps2x.Button(PSB_CIRCLE)) baseAngle += 2.0f;
  if (ps2x.Button(PSB_SQUARE)) baseAngle -= 2.0f;

  shoulderAngle = clampFloat(shoulderAngle, 0, 180);
  elbowAngle = clampFloat(elbowAngle, 0, 180);
  gripAngle = clampFloat(gripAngle, 0, 80);
  baseAngle = clampFloat(baseAngle, 0, 180);

  writeAllArmServos();
}

void runAutomaticGrab(float targetBase) {
  Serial.println("Automatic grab sequence started.");

  // Sequence reconstructed from the report's stages and calibrated targets:
  // align base -> approach with gripper open -> close gripper -> retract.
  moveArmTo(targetBase, shoulderAngle, elbowAngle, gripAngle);
  moveArmTo(targetBase, 161.0f, 123.0f, 40.0f);
  delay(250);
  moveArmTo(targetBase, 161.0f, 123.0f, 75.0f);
  delay(250);
  moveArmTo(targetBase, 90.0f, 180.0f, 75.0f);

  Serial.println("Automatic grab sequence completed.");
}

void controlArmAuto() {
  if (ps2x.ButtonPressed(PSB_PAD_UP)) {
    runAutomaticGrab(90.0f);   // Forward
  } else if (ps2x.ButtonPressed(PSB_PAD_RIGHT)) {
    runAutomaticGrab(0.0f);    // Right
  } else if (ps2x.ButtonPressed(PSB_PAD_LEFT)) {
    runAutomaticGrab(180.0f);  // Left
  }
}

void switchModeIfRequested() {
  if (ps2x.ButtonPressed(PSB_SELECT)) {
    stopMotor();

    if (currentMode == CAR_MODE) {
      currentMode = MANUAL_ARM_MODE;
    } else if (currentMode == MANUAL_ARM_MODE) {
      currentMode = AUTOMATIC_ARM_MODE;
    } else {
      currentMode = CAR_MODE;
    }

    Serial.print("Mode: ");
    if (currentMode == CAR_MODE) Serial.println("CAR_MODE");
    else if (currentMode == MANUAL_ARM_MODE) Serial.println("MANUAL_ARM_MODE");
    else Serial.println("AUTOMATIC_ARM_MODE");
  }
}

// -------------------- Arduino setup / loop --------------------------------------
void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  stopMotor();

  Wire.begin(I2C_SDA, I2C_SCL);
  pwm.begin();
  pwm.setPWMFreq(SERVO_FREQ_HZ);
  delay(10);
  writeAllArmServos();

  Serial.println("\nFORCE Robot initializing...");

  // PS2X argument order: clock, command, attention, data.
  int ps2Error = ps2x.config_gamepad(PS2_CLK, PS2_CMD, PS2_ATT, PS2_DAT,
                                     false, false);
  if (ps2Error == 0) {
    ps2Ready = true;
    Serial.println("PS2 controller connected.");
  } else {
    ps2Ready = false;
    Serial.printf("PS2 initialization failed. Error code: %d\n", ps2Error);
    Serial.println("Check receiver wiring and PS2 library compatibility.");
  }

  Serial.println("Starting in CAR_MODE.");
  Serial.println("Press SELECT to cycle modes.");
}

void loop() {
  if (!ps2Ready) {
    stopMotor();
    delay(500);
    return;
  }

  ps2x.read_gamepad(false, 0);
  switchModeIfRequested();

  switch (currentMode) {
    case CAR_MODE:
      controlCar();
      break;

    case MANUAL_ARM_MODE:
      stopMotor();
      controlArmManual();
      break;

    case AUTOMATIC_ARM_MODE:
      stopMotor();
      controlArmAuto();
      break;
  }

  delay(20);
}
