const int GripperStepPin = 23;
const int GripperDirPin  = 25;
const int GripperEnablePin = 27;

// this code rotates the ripper arm 35 degrees
// Parameters
const float degreesToRotate = 90;   // total rotation per move
const float degreesPerStep = 1.8;      // adjust if microstepping
const int stepDelay = 4000;             // microseconds between steps (start slow)
const int waitTime = 1000;             // ms pause between directions
const int pulseWidth = 10;     // µs HIGH time (driver needs at least 1-5 µs)

void setup(){
  pinMode(GripperStepPin, OUTPUT);
  pinMode(GripperDirPin, OUTPUT);
  pinMode(GripperEnablePin, OUTPUT);

  digitalWrite(GripperEnablePin, LOW); // active LOW = enabled
}

int rotateGripperDegrees(double degreesToRotate) {
  int actualDegrees = round(degreesToRotate * 180 / 35);
  return actualDegrees;
}

void moveSteps(int steps, int pulseWidth) {
  for (int i = 0; i < steps; i++) {
    digitalWrite(GripperStepPin, HIGH);
    delayMicroseconds(pulseWidth);
    digitalWrite(GripperStepPin, LOW);
    delayMicroseconds(stepDelay);
  }
}

void loop() {
  int degrees = rotateGripperDegrees(degreesToRotate);
  int steps = degrees / degreesPerStep;
  // Rotate Clockwise
  digitalWrite(GripperDirPin, LOW);
  moveSteps(steps, pulseWidth);
  delay(waitTime);

  // Rotate Counter-Clockwise
  digitalWrite(GripperDirPin, HIGH);
  moveSteps(steps, pulseWidth);
  delay(waitTime);
}