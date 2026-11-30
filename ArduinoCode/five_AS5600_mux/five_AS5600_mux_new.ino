/*!

 * five_AS5600_mux.ino
 *
 * Reads five AS5600 magnetic encoders via a TCA9548A I2C multiplexer.
 *   - Explicit channel-close between switches
 *   - Settling delay after every mux switch
 *   - I2C scanner diagnostic printed at startup for each channel
 */

#include <Wire.h>
#include <Adafruit_AS5600.h>

// ── Configuration ─────────────────────────────────────────────────────────────

#define TCA9548A_ADDR    0x70
#define NUM_ENCODERS     5
#define MUX_SETTLE_US    500   // µs to wait after switching channels
#define BAUD_RATE        115200
#define LOOP_DELAY_MS    50

// Which mux channel each encoder lives on (0-7 on a TCA9548A)
const uint8_t ENCODER_CHAN[NUM_ENCODERS] = {0, 1, 2, 3, 4};

// ── Globals ───────────────────────────────────────────────────────────────────

Adafruit_AS5600 encoders[NUM_ENCODERS];
bool encoder_ok[NUM_ENCODERS];
char encoderLabel[NUM_ENCODERS][12]; // "Encoder-0" etc.

// ── Multiplexer helpers ───────────────────────────────────────────────────────

/** Close every downstream channel on the mux. */
void closeMuxChannels() {
  Wire.beginTransmission(TCA9548A_ADDR);
  Wire.write(0x00);
  Wire.endTransmission();
  delayMicroseconds(MUX_SETTLE_US);
}

/**
 * selectMuxChannel - Close all channels first, then open the requested one.
 * The explicit close prevents bus contention when multiple devices share
 * the same address (which all AS5600s do, at 0x36).
 */
void selectMuxChannel(uint8_t channel) {
  closeMuxChannels();                          // ensure previous channel is off
  Wire.beginTransmission(TCA9548A_ADDR);
  Wire.write(1 << channel);
  Wire.endTransmission();
  delayMicroseconds(MUX_SETTLE_US);            // let the bus settle
}

// ── I2C scanner ───────────────────────────────────────────────────────────────

/**
 * scanMuxChannel - Scans all 127 I2C addresses on the given mux channel
 * and prints whatever it finds. Useful for confirming hardware connectivity.
 */
void scanMuxChannel(uint8_t muxChannel) {
  selectMuxChannel(muxChannel);

  Serial.print("  Scanning mux channel ");
  Serial.print(muxChannel);
  Serial.print(": ");

  uint8_t found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission();
    if (err == 0) {
      Serial.print("0x");
      Serial.print(addr, HEX);
      Serial.print(" ");
      found++;
    }
  }

  if (found == 0) {
    Serial.print("nothing found");
  }
  Serial.println();
}

// ── Encoder initialisation ────────────────────────────────────────────────────

bool initEncoder(Adafruit_AS5600 &enc, uint8_t muxChannel, const char *label) {
  selectMuxChannel(muxChannel);

  if (!enc.begin()) {
    Serial.print("  ERROR: AS5600 not found on channel ");
    Serial.print(muxChannel);
    Serial.print(" (");
    Serial.print(label);
    Serial.println(").");
    return false;
  }

  enc.enableWatchdog(false);
  enc.setPowerMode(AS5600_POWER_MODE_NOM);
  enc.setHysteresis(AS5600_HYSTERESIS_OFF);
  enc.setOutputStage(AS5600_OUTPUT_STAGE_ANALOG_FULL);
  enc.setSlowFilter(AS5600_SLOW_FILTER_16X);
  enc.setFastFilterThresh(AS5600_FAST_FILTER_THRESH_SLOW_ONLY);
  enc.setZPosition(0);
  enc.setMPosition(4095);
  enc.setMaxAngle(4095);

  Serial.print("  ");
  Serial.print(label);
  Serial.println(" initialised OK.");
  return true;
}

// ── Read one encoder, returning degrees (-1.0 if unavailable) ─────────────────

float readEncoderDegrees(Adafruit_AS5600 &enc, uint8_t muxChannel) {
  selectMuxChannel(muxChannel);

  if (!enc.isMagnetDetected()) {
    return -1.0;   // sentinel: no magnet detected
  }

  uint16_t angle = enc.getAngle();
  return (angle * 360.0) / 4096.0;
}

// ── Table header / row printing ────────────────────────────────────────────────

void printTableHeader() {
  for (uint8_t i = 0; i < NUM_ENCODERS; i++) {
    Serial.print("Angle ");
    Serial.print(i + 1);
    if (i < NUM_ENCODERS - 1) Serial.print(" | ");
  }
  Serial.println();
}

// ── Arduino entry points ──────────────────────────────────────────────────────

void setup() {
  Serial.begin(BAUD_RATE);
  while (!Serial) delay(10);

  Wire.begin();
  Wire.setClock(100000);   // 100 kHz — more reliable than 400 kHz through a mux

  Serial.println("=== Five AS5600 via TCA9548A ===\n");

  // Build labels like "Encoder-0", "Encoder-1", ...
  for (uint8_t i = 0; i < NUM_ENCODERS; i++) {
    snprintf(encoderLabel[i], sizeof(encoderLabel[i]), "Encoder-%d", i);
  }

  // --- Diagnostic scan BEFORE init so you can see raw hardware presence ---
  Serial.println("I2C scan per mux channel:");
  Serial.println("  (AS5600 should appear at 0x36, TCA9548A itself at 0x70)");
  for (uint8_t i = 0; i < NUM_ENCODERS; i++) {
    scanMuxChannel(ENCODER_CHAN[i]);
  }
  Serial.println();

  // --- Initialise encoders independently; don't halt if one fails ---
  Serial.println("Initialising encoders:");
  for (uint8_t i = 0; i < NUM_ENCODERS; i++) {
    encoder_ok[i] = initEncoder(encoders[i], ENCODER_CHAN[i], encoderLabel[i]);
  }

  closeMuxChannels();   // clean state before loop

  Serial.println();
  bool anyOk = false;
  for (uint8_t i = 0; i < NUM_ENCODERS; i++) anyOk |= encoder_ok[i];

  if (!anyOk) {
    Serial.println("No encoders found. Check wiring and mux address.");
  } else {
    Serial.println("Ready. Waiting for magnet detection...\n");
    printTableHeader();
  }
}

void loop() {
  for (uint8_t i = 0; i < NUM_ENCODERS; i++) {
    if (encoder_ok[i]) {
      float degrees = readEncoderDegrees(encoders[i], ENCODER_CHAN[i]);
      if (degrees < 0) {
        Serial.print("  -- ");   // no magnet detected
      } else {
        Serial.print(degrees, 1);   // 1 decimal place
      }
    } else {
      Serial.print(" N/A ");   // encoder failed to init
    }

    if (i < NUM_ENCODERS - 1) Serial.print(" | ");
  }
  Serial.println();

  delay(LOOP_DELAY_MS);
}
