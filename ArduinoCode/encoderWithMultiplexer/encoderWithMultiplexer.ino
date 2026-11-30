#include <Wire.h>

void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);
  Wire.begin();
  Wire.setClock(100000);

  Serial.println("Scanning...");
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.print("Found: 0x");
      Serial.println(addr, HEX);
    }
  }
  Serial.println("Done.");
}

void loop() {}





// /*!
//  * dual_AS5600_mux.ino  (v2 — improved mux handling + I2C scanner)
//  *
//  * Reads two AS5600 magnetic encoders via a TCA9548A I2C multiplexer.
//  * Added:
//  *   - Explicit channel-close between switches
//  *   - Settling delay after every mux switch
//  *   - I2C scanner diagnostic printed at startup for each channel
//  */

// #include <Wire.h>
// #include <Adafruit_AS5600.h>

// // ── Configuration ─────────────────────────────────────────────────────────────

// #define TCA9548A_ADDR    0x70
// #define ENCODER_0_CHAN   0
// #define ENCODER_1_CHAN   1
// #define MUX_SETTLE_US    500   // µs to wait after switching channels
// #define BAUD_RATE        115200
// #define LOOP_DELAY_MS    50

// // ── Globals ───────────────────────────────────────────────────────────────────

// Adafruit_AS5600 encoder0;
// Adafruit_AS5600 encoder1;

// bool encoder0_ok = false;
// bool encoder1_ok = false;

// // ── Multiplexer helpers ───────────────────────────────────────────────────────

// /** Close every downstream channel on the mux. */
// void closeMuxChannels() {
//   Wire.beginTransmission(TCA9548A_ADDR);
//   Wire.write(0x00);
//   Wire.endTransmission();
//   delayMicroseconds(MUX_SETTLE_US);
// }

// /**
//  * selectMuxChannel - Close all channels first, then open the requested one.
//  * The explicit close prevents bus contention when two devices share an address.
//  */
// void selectMuxChannel(uint8_t channel) {
//   closeMuxChannels();                          // ensure previous channel is off
//   Wire.beginTransmission(TCA9548A_ADDR);
//   Wire.write(1 << channel);
//   Wire.endTransmission();
//   delayMicroseconds(MUX_SETTLE_US);           // let the bus settle
// }

// // ── I2C scanner ───────────────────────────────────────────────────────────────

// /**
//  * scanMuxChannel - Scans all 127 I2C addresses on the given mux channel
//  * and prints whatever it finds. Useful for confirming hardware connectivity.
//  */
// void scanMuxChannel(uint8_t muxChannel) {
//   selectMuxChannel(muxChannel);

//   Serial.print("  Scanning mux channel ");
//   Serial.print(muxChannel);
//   Serial.print(": ");

//   uint8_t found = 0;
//   for (uint8_t addr = 1; addr < 127; addr++) {
//     Wire.beginTransmission(addr);
//     uint8_t err = Wire.endTransmission();
//     if (err == 0) {
//       Serial.print("0x");
//       Serial.print(addr, HEX);
//       Serial.print(" ");
//       found++;
//     }
//   }

//   if (found == 0) {
//     Serial.print("nothing found");
//   }
//   Serial.println();
// }

// // ── Encoder initialisation ────────────────────────────────────────────────────

// bool initEncoder(Adafruit_AS5600 &enc, uint8_t muxChannel, const char *label) {
//   selectMuxChannel(muxChannel);

//   if (!enc.begin()) {
//     Serial.print("  ERROR: AS5600 not found on channel ");
//     Serial.print(muxChannel);
//     Serial.print(" (");
//     Serial.print(label);
//     Serial.println(").");
//     return false;
//   }

//   enc.enableWatchdog(false);
//   enc.setPowerMode(AS5600_POWER_MODE_NOM);
//   enc.setHysteresis(AS5600_HYSTERESIS_OFF);
//   enc.setOutputStage(AS5600_OUTPUT_STAGE_ANALOG_FULL);
//   enc.setSlowFilter(AS5600_SLOW_FILTER_16X);
//   enc.setFastFilterThresh(AS5600_FAST_FILTER_THRESH_SLOW_ONLY);
//   enc.setZPosition(0);
//   enc.setMPosition(4095);
//   enc.setMaxAngle(4095);

//   Serial.print("  ");
//   Serial.print(label);
//   Serial.println(" initialised OK.");
//   return true;
// }

// // ── Read & print one encoder ──────────────────────────────────────────────────

// void readEncoder(Adafruit_AS5600 &enc, uint8_t muxChannel, const char *label) {
//   selectMuxChannel(muxChannel);

//   Serial.print("[");
//   Serial.print(label);
//   Serial.print("] ");

//   if (!enc.isMagnetDetected()) {
//     Serial.println("No magnet detected.");
//     return;
//   }

//   uint16_t rawAngle = enc.getRawAngle();
//   uint16_t angle    = enc.getAngle();

//   Serial.print("Raw: ");
//   Serial.print(rawAngle);
//   Serial.print(" (0x");
//   Serial.print(rawAngle, HEX);
//   Serial.print(") | Scaled: ");
//   Serial.print(angle);
//   Serial.print(" (0x");
//   Serial.print(angle, HEX);
//   Serial.print(")");

//   Serial.print(") | Degrees: ");
//   float degrees = (angle * 360.0) / 4096.0;
//   Serial.print(degrees);

//   if (enc.isAGCminGainOverflow()) Serial.print(" | MH: magnet too strong");
//   if (enc.isAGCmaxGainOverflow()) Serial.print(" | ML: magnet too weak");
//   Serial.println();
// }

// // ── Arduino entry points ──────────────────────────────────────────────────────

// void setup() {
//   Serial.begin(BAUD_RATE);
//   while (!Serial) delay(10);

//   Wire.begin();
//   Wire.setClock(100000);   // 100 kHz — more reliable than 400 kHz through a mux

//   Serial.println("=== Dual AS5600 via TCA9548A (v2) ===\n");

//   // --- Diagnostic scan BEFORE init so you can see raw hardware presence ---
//   Serial.println("I2C scan per mux channel:");
//   Serial.println("  (AS5600 should appear at 0x36, TCA9548A itself at 0x70)");
//   scanMuxChannel(ENCODER_0_CHAN);
//   scanMuxChannel(ENCODER_1_CHAN);
//   Serial.println();

//   // --- Initialise encoders independently; don't halt if one fails ---
//   Serial.println("Initialising encoders:");
//   encoder0_ok = initEncoder(encoder0, ENCODER_0_CHAN, "Encoder-0");
//   encoder1_ok = initEncoder(encoder1, ENCODER_1_CHAN, "Encoder-1");

//   closeMuxChannels();   // clean state before loop

//   Serial.println();
//   if (!encoder0_ok && !encoder1_ok) {
//     Serial.println("No encoders found. Check wiring and mux address.");
//   } else {
//     Serial.println("Ready. Waiting for magnet detection...\n");
//   }
// }

// void loop() {
//   if (encoder0_ok) readEncoder(encoder0, ENCODER_0_CHAN, "Encoder-0");
//   if (encoder1_ok) readEncoder(encoder1, ENCODER_1_CHAN, "Encoder-1");

//   if (encoder0_ok || encoder1_ok) Serial.println("---");

//   delay(LOOP_DELAY_MS);
// }
