// ============= Inverse Kinematics ===============




// ===================== MOTOR SETUP =====================

struct StepperMotor {
  int stepPin;
  int dirPin;
  int enablePin;
};

// All 6 physical drivers on the robot
enum PhysicalMotor { ACTUAL_BASE, BASE_FORWARD, BASE_REVERSE, ELBOW_M, RADIAL_M, WRIST_M, NUM_PHYSICAL_MOTORS };

StepperMotor motors[NUM_PHYSICAL_MOTORS] = {
  {33, 31, 29}, // actual base
  {48, 50, 52}, // Base forward
  {49, 51, 53}, // Base reverse
  {28, 30, 32}, // Elbow
  {23, 25, 27}, // Radial
  {22, 24, 26}  // Wrist
  // {22, 24, 26}, // ACTUAL_BASE
  // {23, 25, 27}, // BASE_FORWARD
  // {49, 51, 53}, // BASE_REVERSE
  // {43, 45, 47}, // ELBOW
  // {48, 50, 52}, // RADIAL
  // {37, 39, 41}  // WRIST
};

// 5 logical joints -- matches order of step_targets sent from Python
enum LogicalJoint { BASE, SHOULDER, ELBOW, RADIAL, WRIST, NUM_MOTORS };

// Maps each logical joint to its physical motor. SHOULDER is -1
// because it drives two motors (BASE_FORWARD + BASE_REVERSE) and
// is handled as a special case instead.
const int jointMotor[NUM_MOTORS] = { ACTUAL_BASE, -1, ELBOW_M, RADIAL_M, WRIST_M };

// ===================== CONTROL PARAMS =====================

long targets[NUM_MOTORS] = {0, 0, 0, 0, 0};
long current[NUM_MOTORS] = {0, 0, 0, 0, 0};

const int PULSE_WIDTH_US = 20;
const int LOOP_DELAY_US   = 1200;

// ===================== SERIAL =====================

String inputString = "";
bool newData = false;

// ===================== SETUP =====================

void setup() {
  Serial.begin(115200);

  for (int i = 0; i < NUM_PHYSICAL_MOTORS; i++) {
    pinMode(motors[i].stepPin, OUTPUT);
    pinMode(motors[i].dirPin, OUTPUT);
    pinMode(motors[i].enablePin, OUTPUT);
    digitalWrite(motors[i].enablePin, LOW); // enable drivers
  }

  Serial.println("IK Motor Controller Ready");
}

// ===================== MAIN LOOP =====================


bool completeSent = true;   // true = idle, nothing pending to report


void loop() {
  readSerial();

  if (newData) {
    parseCSV(inputString);
    inputString = "";
    newData = false;
    completeSent = false;     // new target just arrived -- we're moving now
  }

  stepTowardTargets();

  if (!completeSent && allAxesAtTarget()) {
    Serial.println("complete");
    completeSent = true;
  }
}

// Adapt to whatever stepTowardTargets() actually uses to track position.
// This assumes per-axis arrays like currentSteps[5] / targetSteps[5]:
bool allAxesAtTarget() {
  for (int i = 0; i < NUM_MOTORS; i++) {
    if (current[i] != targets[i]) return false;
  }
  return true;
}


// void loop() {
//   readSerial();

//   if (newData) {
//     parseCSV(inputString);
//     inputString = "";
//     newData = false;
//   }

//   stepTowardTargets();
// }



// ===================== SERIAL READER =====================

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      newData = true;
    } else {
      inputString += c;
    }
  }
}

// ===================== CSV PARSER =====================

void parseCSV(String data) {
  int idx = 0;
  int start = 0;

  for (int i = 0; i < data.length(); i++) {
    if (data[i] == ',' || i == data.length() - 1) {

      String token;
      if (i == data.length() - 1)
        token = data.substring(start, i + 1);
      else
        token = data.substring(start, i);

      if (idx < NUM_MOTORS) {
        targets[idx] = token.toInt();
      }

      idx++;
      start = i + 1;
    }
  }
}

// ===================== MOTION CONTROL =====================

void stepTowardTargets() {
  for (int i = 0; i < NUM_MOTORS; i++) {

    long error = targets[i] - current[i];
    if (error == 0) continue;

    bool forward = (error > 0);

    if (i == SHOULDER) {
      // Shoulder = two motors that must spin opposite each other
      digitalWrite(motors[BASE_FORWARD].dirPin, forward ? HIGH : LOW);
      digitalWrite(motors[BASE_REVERSE].dirPin, forward ? LOW : HIGH);

      digitalWrite(motors[BASE_FORWARD].stepPin, HIGH);
      digitalWrite(motors[BASE_REVERSE].stepPin, HIGH);
      delayMicroseconds(PULSE_WIDTH_US);
      digitalWrite(motors[BASE_FORWARD].stepPin, LOW);
      digitalWrite(motors[BASE_REVERSE].stepPin, LOW);
    } else {
      // Every other joint = single motor, normal behavior
      int m = jointMotor[i];
      bool dir = forward;
      // if (i == WRIST) dir = !dir;   // wrist wired reversed
      digitalWrite(motors[m].dirPin, dir ? HIGH : LOW);

      digitalWrite(motors[m].stepPin, HIGH);
      delayMicroseconds(PULSE_WIDTH_US);
      digitalWrite(motors[m].stepPin, LOW);
    }

    delayMicroseconds(LOOP_DELAY_US);
    current[i] += forward ? 1 : -1;
  }
}