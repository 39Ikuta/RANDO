#include <QTRSensors.h>
#include "BluetoothSerial.h"

// --- PIN DEFINITIONS ---
#define AIN1 18
#define AIN2 19
#define PWMA 21  // Left motor PWM

#define BIN1 22
#define BIN2 23
#define PWMB 5   // Right motor PWM

#define STBY 2   // TB6612 standby enable

#define NUM_SENSORS 8
#define EMITTER_PIN 12

// --- PWM SETTINGS ---
#define PWM_FREQ 1000
#define PWM_RES 8
#define CH_PWM_A 0
#define CH_PWM_B 1

// --- GLOBAL OBJECTS ---
BluetoothSerial SerialBT;
QTRSensors qtr;
uint16_t sensorValues[NUM_SENSORS];

// --- PID VARIABLES ---
float Kp = 0.3;
float Ki = 0.0;
float Kd = 1.2;
float error = 0, lastError = 0, integral = 0, derivative = 0;
float correction = 0;

// --- SPEED VARIABLES ---
int baseSpeed = 150;
bool started = false;

void setup() {
  Serial.begin(115200);
  SerialBT.begin("LFR_BOT");  // Bluetooth device name
  Serial.println("Bluetooth started. Waiting for connection...");

  // --- MOTOR SETUP ---
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  // Setup PWM channels
  ledcSetup(CH_PWM_A, PWM_FREQ, PWM_RES);
  ledcAttachPin(PWMA, CH_PWM_A);
  ledcSetup(CH_PWM_B, PWM_FREQ, PWM_RES);
  ledcAttachPin(PWMB, CH_PWM_B);

  // --- QTR SETUP ---
  qtr.setTypeAnalog();  // for QTR-8A
  qtr.setSensorPins((const uint8_t[]){32, 33, 34, 35, 36, 39, 25, 26}, NUM_SENSORS);
  qtr.setEmitterPin(EMITTER_PIN);

  // --- CALIBRATION ---
  Serial.println("Calibrating sensors...");
  for (uint16_t i = 0; i < 200; i++) {
    qtr.calibrate();
    delay(20);
  }
  Serial.println("Calibration done!");
  SerialBT.println("Calibration done!");
}

void loop() {
  readBluetooth();

  if (!started) {
    moveMotors(0, 0);
    return;
  }

  qtr.read(sensorValues);
  uint16_t position = qtr.readLineBlack(sensorValues);

  // Compute error (centered at 3500 for 8 sensors)
  error = position - 3500;

  // PID calculations
  integral += error;
  derivative = error - lastError;
  correction = (Kp * error) + (Ki * integral) + (Kd * derivative);
  lastError = error;

  // Motor control
  int leftSpeed = baseSpeed - correction;
  int rightSpeed = baseSpeed + correction;

  leftSpeed = constrain(leftSpeed, 0, 255);
  rightSpeed = constrain(rightSpeed, 0, 255);

  moveMotors(leftSpeed, rightSpeed);

  // Optional debugging output
  Serial.print("Position: ");
  Serial.print(position);
  Serial.print("\tError: ");
  Serial.print(error);
  Serial.print("\tCorrection: ");
  Serial.println(correction);
}

// --- MOTOR FUNCTION ---
void moveMotors(int leftSpeed, int rightSpeed) {
  // Left motor
  if (leftSpeed >= 0) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
  } else {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
    leftSpeed = -leftSpeed;
  }

  // Right motor
  if (rightSpeed >= 0) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
  } else {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
    rightSpeed = -rightSpeed;
  }

  ledcWrite(CH_PWM_A, leftSpeed);
  ledcWrite(CH_PWM_B, rightSpeed);
}

// --- BLUETOOTH CONTROL ---
void readBluetooth() {
  if (SerialBT.available()) {
    String cmd = SerialBT.readStringUntil('\n');
    cmd.trim();

    if (cmd == "START") {
      started = true;
      SerialBT.println("BOT STARTED");
    } else if (cmd == "STOP") {
      started = false;
      moveMotors(0, 0);
      SerialBT.println("BOT STOPPED");
    } else if (cmd == "CALIBRATE") {
      calibrateSensors();
    } else if (cmd.startsWith("SPD:")) {
      baseSpeed = cmd.substring(4).toInt();
      baseSpeed = constrain(baseSpeed, 0, 255);
      SerialBT.printf("Base speed set to %d\n", baseSpeed);
    } else if (cmd.startsWith("KP:")) {
      Kp = cmd.substring(3).toFloat();
      SerialBT.printf("Kp set to %.2f\n", Kp);
    } else if (cmd.startsWith("KI:")) {
      Ki = cmd.substring(3).toFloat();
      SerialBT.printf("Ki set to %.2f\n", Ki);
    } else if (cmd.startsWith("KD:")) {
      Kd = cmd.substring(3).toFloat();
      SerialBT.printf("Kd set to %.2f\n", Kd);
    }
  }
}

// --- SENSOR CALIBRATION ---
void calibrateSensors() {
  Serial.println("Calibrating...");
  for (int i = 0; i < 100; i++) {
    qtr.calibrate();
    delay(20);
  }
  Serial.println("Calibration done!");
  SerialBT.println("Calibration done!");
}
