// Parameters
const float degreesPerStep = 1.8;
const int stepDelay = 1000;
const int waitTime = 1000;
const int pulseWidth = 100; // motors take a short time to energize and de-energize
// Pulse: 22
// Direction: 24
// Enable: 26
void setup() {
    pinMode(8, OUTPUT); // pulse
    pinMode(9, OUTPUT); // direction
    pinMode(10, OUTPUT); // enable
    digitalWrite(10, LOW); // Enable driver
}

void loop() {
  digitalWrite(9, LOW);   // CW
  for (int i = 0; i < 200; i++) {  // one full revolution
    digitalWrite(8, HIGH);
    delayMicroseconds(pulseWidth);
    digitalWrite(8, LOW);
    delayMicroseconds(stepDelay); // slower stepping (2000 Hz)
  }
  delay(1000);

  digitalWrite(9, HIGH);  // CCW
  for (int i = 0; i < 200; i++) {
    digitalWrite(8, HIGH);
    delayMicroseconds(pulseWidth);
    digitalWrite(8, LOW);
    delayMicroseconds(stepDelay);
  }
  delay(1000);
}