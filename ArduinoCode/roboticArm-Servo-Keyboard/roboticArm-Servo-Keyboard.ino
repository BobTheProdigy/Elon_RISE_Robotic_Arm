#include <Servo.h>

// ---------------- SERVO ----------------
Servo myServo;
int servoPin = 9;
int servoAngle = 90;  // default position

// ---------------- STEPPERS ----------------
struct StepperMotor {
  int stepPin;
  int dirPin;
  int enablePin;
  bool flag;
};

// Enum for readability
enum MotorName { ACTUAL_BASE, BASE_FORWARD, BASE_REVERSE, ELBOW, RADIAL, WRIST };

// Define motors
StepperMotor motors[] = {
  {22, 24, 26, false},
  {23, 25, 27, false},
  {49, 51, 53, false},
  {43, 45, 47, false},
  {48, 50, 52, false},
  {37, 39, 41, false}
};

const int stepDelay = 100;
const int pulseWidth = 30;

String message = "";
String lastMessage = "";

// ---------------- SETUP ----------------
void setup() {
  Serial.begin(9600);

  // Servo setup
  myServo.attach(servoPin);
  myServo.write(servoAngle);

  // Stepper setup
  for (auto &m : motors) {
    pinMode(m.stepPin, OUTPUT);
    pinMode(m.dirPin, OUTPUT);
    pinMode(m.enablePin, OUTPUT);
    digitalWrite(m.enablePin, LOW);
  }

  Serial.println("Ready:");
  Serial.println("Q/A=actual base, W/S=base, E/D=elbow, R/F=radial, T/G=wrist");
  Serial.println("Y=0°, H=90°, N=180° (servo)");
}

// ---------------- LOOP ----------------
void loop() {

  // --- SERIAL READ ---
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n') {
      message.trim();
      lastMessage = message;
      message = "";
    } else {
      message += c;
    }
  }

  // --- RESET FLAGS ---
  for (auto &m : motors) m.flag = false;

  if (lastMessage.length() > 0) {

    // -------- SERVO CONTROL --------
    if (lastMessage.indexOf('y') != -1) {
      servoAngle = 0;
    }
    else if (lastMessage.indexOf('h') != -1) {
      servoAngle = 90;
    }
    else if (lastMessage.indexOf('n') != -1) {
      servoAngle = 180;
    }

    // -------- ACTUAL BASE --------
    if (lastMessage.indexOf('q') != -1) {
      digitalWrite(motors[ACTUAL_BASE].dirPin, HIGH);
      motors[ACTUAL_BASE].flag = true;
    } 
    else if (lastMessage.indexOf('a') != -1) {
      digitalWrite(motors[ACTUAL_BASE].dirPin, LOW);
      motors[ACTUAL_BASE].flag = true;
    }

    // -------- BASE --------
    if (lastMessage.indexOf('w') != -1) {
      digitalWrite(motors[BASE_FORWARD].dirPin, HIGH);
      digitalWrite(motors[BASE_REVERSE].dirPin, LOW);
      motors[BASE_FORWARD].flag = true;
      motors[BASE_REVERSE].flag = true;
    } 
    else if (lastMessage.indexOf('s') != -1) {
      digitalWrite(motors[BASE_FORWARD].dirPin, LOW);
      digitalWrite(motors[BASE_REVERSE].dirPin, HIGH);
      motors[BASE_FORWARD].flag = true;
      motors[BASE_REVERSE].flag = true;
    }

    // -------- ELBOW --------
    if (lastMessage.indexOf('e') != -1) {
      digitalWrite(motors[ELBOW].dirPin, HIGH);
      motors[ELBOW].flag = true;
    } 
    else if (lastMessage.indexOf('d') != -1) {
      digitalWrite(motors[ELBOW].dirPin, LOW);
      motors[ELBOW].flag = true;
    }

    // -------- RADIAL --------
    if (lastMessage.indexOf('r') != -1) {
      digitalWrite(motors[RADIAL].dirPin, HIGH);
      motors[RADIAL].flag = true;
    } 
    else if (lastMessage.indexOf('f') != -1) {
      digitalWrite(motors[RADIAL].dirPin, LOW);
      motors[RADIAL].flag = true;
    }

    // -------- WRIST --------
    if (lastMessage.indexOf('t') != -1) {
      digitalWrite(motors[WRIST].dirPin, HIGH);
      motors[WRIST].flag = true;
    } 
    else if (lastMessage.indexOf('g') != -1) {
      digitalWrite(motors[WRIST].dirPin, LOW);
      motors[WRIST].flag = true;
    }
  }

  // --- APPLY SERVO POSITION (non-blocking) ---
  myServo.write(servoAngle);

  // --- STEP PULSE LOOP ---
  for (auto &m : motors) {
    if (m.flag) digitalWrite(m.stepPin, HIGH);
  }

  delayMicroseconds(pulseWidth);

  for (auto &m : motors) {
    if (m.flag) digitalWrite(m.stepPin, LOW);
  }

  delayMicroseconds(stepDelay);
}