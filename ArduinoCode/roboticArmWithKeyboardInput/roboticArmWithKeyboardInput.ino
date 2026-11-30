  struct StepperMotor {
    int stepPin;
    int dirPin;
    int enablePin;
    bool flag;
  };

  // Enum for readability
  enum MotorName { ACTUAL_BASE, BASE_FORWARD, BASE_REVERSE, ELBOW, RADIAL, WRIST };

  // Define motors (match order with enum)
  StepperMotor motors[] = {
    {33, 31, 29, false}, // actual base
    {48, 50, 52, false}, // Base forward
    {49, 51, 53, false}, // Base reverse
    {28, 30, 32, false}, // Elbow
    {23, 25, 27, false}, // Radial
    {22, 24, 26, false}  // Wrist
  };

  const int stepDelay =  300; // controls speed (lower = faster)   // 9000 ms / 16 (microstep)
  const int pulseWidth = 30;

  String message = "";
  String lastMessage = "";

  void setup() {
    Serial.begin(115200);

    for (auto &m : motors) {
      pinMode(m.stepPin, OUTPUT);
      pinMode(m.dirPin, OUTPUT);
      pinMode(m.enablePin, OUTPUT);
      digitalWrite(m.enablePin, LOW); // Enable driver
    }
    Serial.println("Ready for key input: Q/A=actualbase, W/S=base, E/D=elbow, R/F=radial, T/G=wrist");
  }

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

    // --- UPDATE FLAGS BASED ON LAST MESSAGE ---
    for (auto &m : motors) m.flag = false; // Reset flags

    if (lastMessage.length() > 0) {
      // actual base
      if (lastMessage.indexOf('q') != -1) {
        digitalWrite(motors[ACTUAL_BASE].dirPin, HIGH);
        // digitalWrite(motors[ACTUAL_BASE].dirPin, HIGH);
        motors[ACTUAL_BASE].flag = true;
        // motors[ACTUAL_BASE].flag = true;
      } 
      else if (lastMessage.indexOf('a') != -1) {
        digitalWrite(motors[ACTUAL_BASE].dirPin, LOW);
        // digitalWrite(motors[ACTUAL_BASE].dirPin, LOW);
        // motors[ACTUAL_BASE].flag = true;
        motors[ACTUAL_BASE].flag = true;
      }

      // BASE
      if (lastMessage.indexOf('s') != -1) {
        digitalWrite(motors[BASE_FORWARD].dirPin, HIGH);
        digitalWrite(motors[BASE_REVERSE].dirPin, LOW);   // opposite
        motors[BASE_FORWARD].flag = true;
        motors[BASE_REVERSE].flag = true;
      } 
      else if (lastMessage.indexOf('w') != -1) {
        digitalWrite(motors[BASE_FORWARD].dirPin, LOW);
        digitalWrite(motors[BASE_REVERSE].dirPin, HIGH);  // opposite
        motors[BASE_FORWARD].flag = true;
        motors[BASE_REVERSE].flag = true;
      }

      // ELBOW
      if (lastMessage.indexOf('e') != -1) {
        digitalWrite(motors[ELBOW].dirPin, HIGH);
        motors[ELBOW].flag = true;
      } 
      else if (lastMessage.indexOf('d') != -1) {
        digitalWrite(motors[ELBOW].dirPin, LOW);
        motors[ELBOW].flag = true;
      }

      // RADIAL
      if (lastMessage.indexOf('f') != -1) {
        digitalWrite(motors[RADIAL].dirPin, HIGH);
        motors[RADIAL].flag = true;
      } 
      else if (lastMessage.indexOf('r') != -1) {
        digitalWrite(motors[RADIAL].dirPin, LOW);
        motors[RADIAL].flag = true;
      }

      // WRIST
      if (lastMessage.indexOf('t') != -1) {
        digitalWrite(motors[WRIST].dirPin, HIGH);
        motors[WRIST].flag = true;
      } 
      else if (lastMessage.indexOf('g') != -1) {
        digitalWrite(motors[WRIST].dirPin, LOW);
        motors[WRIST].flag = true;
      }
    }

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