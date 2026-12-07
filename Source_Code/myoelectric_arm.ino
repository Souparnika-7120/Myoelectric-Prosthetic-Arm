/*
 * Myoelectric Prosthetic Arm
 * ESP32 DevKit V1 + AD8232 module (used as EMG sensor) + 5 x SG90 servos
 *
 * Flex the muscle -> hand closes. Relax -> hand opens.
 *
 * Library needed: "ESP32Servo" (Arduino IDE > Library Manager)
 * Serial Monitor: 115200 baud
 * Commands: r = recalibrate, c = test close, o = test open, a = back to EMG control
 */

#include <ESP32Servo.h>

// ---------------- PINS ----------------
const int EMG_PIN = 2;   // AD8232 OUTPUT (as in the report schematic)

// Schematic shows GPIO35 for servo 1, but GPIO35 is INPUT ONLY.
// Move that servo's signal wire to GPIO27.
const int NUM_SERVOS = 5;
const int SERVO_PINS[NUM_SERVOS] = {27, 32, 33, 25, 26};

// ------------- SERVO ANGLES -------------
// Tune per finger. If a finger moves backwards, swap its two values.
const int OPEN_ANGLE[NUM_SERVOS]   = {10, 10, 10, 10, 10};
const int CLOSED_ANGLE[NUM_SERVOS] = {160, 160, 160, 160, 160};

const int SERVO_STEP = 6;                    // degrees per update (speed)
const unsigned long SERVO_PERIOD_MS = 20;

// ----------- SIGNAL SETTINGS ------------
const unsigned long SAMPLE_PERIOD_US = 2000; // 500 Hz
const float BASELINE_ALPHA = 0.01f;          // removes DC offset
const float ENVELOPE_ALPHA = 0.04f;          // smooths rectified signal
const unsigned long MIN_STATE_MS = 200;      // prevents jitter

Servo servos[NUM_SERVOS];
int currentAngle[NUM_SERVOS];

float baseline = 0, envelope = 0;
float onThreshold = 0, offThreshold = 0;
bool handClosed = false;
bool manualMode = false;

unsigned long lastSample = 0, lastServo = 0, lastPrint = 0, lastChange = 0;

// Reads one sample and returns the muscle activity level (envelope)
float readEnvelope() {
  int raw = analogRead(EMG_PIN);
  baseline += BASELINE_ALPHA * (raw - baseline);
  float rectified = fabsf(raw - baseline);
  envelope += ENVELOPE_ALPHA * (rectified - envelope);
  return envelope;
}

// Samples for a given time and returns the average envelope
float measure(unsigned long durationMs, unsigned long skipMs) {
  unsigned long start = millis();
  float sum = 0;
  long count = 0;
  while (millis() - start < durationMs) {
    float e = readEnvelope();
    if (millis() - start >= skipMs) {
      sum += e;
      count++;
    }
    delayMicroseconds(SAMPLE_PERIOD_US);
  }
  return count ? sum / count : 0;
}

void calibrate() {
  handClosed = false;
  for (int i = 0; i < NUM_SERVOS; i++) {
    currentAngle[i] = OPEN_ANGLE[i];
    servos[i].write(currentAngle[i]);
  }

  while (true) {
    Serial.println("\nCALIBRATION: RELAX your muscle...");
    baseline = analogRead(EMG_PIN);
    envelope = 0;
    float rest = measure(5000, 2000);

    Serial.println("Now FLEX and HOLD...");
    float flex = measure(5000, 1500);

    Serial.printf("Rest = %.1f   Flex = %.1f\n", rest, flex);

    if (flex > rest * 1.5f && flex - rest > 20) {
      onThreshold  = rest + 0.50f * (flex - rest);
      offThreshold = rest + 0.25f * (flex - rest);
      Serial.println("Calibration OK. Relax.");
      measure(2000, 0);
      return;
    }
    Serial.println("Signal too weak. Check electrodes and wiring. Retrying...");
    delay(2000);
  }
}

void updateServos() {
  for (int i = 0; i < NUM_SERVOS; i++) {
    int target = handClosed ? CLOSED_ANGLE[i] : OPEN_ANGLE[i];
    int diff = target - currentAngle[i];
    if (diff != 0) {
      currentAngle[i] += constrain(diff, -SERVO_STEP, SERVO_STEP);
      servos[i].write(currentAngle[i]);
    }
  }
}

void handleSerial() {
  if (!Serial.available()) return;
  char cmd = Serial.read();
  if (cmd == 'r') { manualMode = false; calibrate(); }
  else if (cmd == 'c') { manualMode = true; handClosed = true; }
  else if (cmd == 'o') { manualMode = true; handClosed = false; }
  else if (cmd == 'a') { manualMode = false; }
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);

  for (int i = 0; i < NUM_SERVOS; i++) {
    servos[i].setPeriodHertz(50);
    servos[i].attach(SERVO_PINS[i], 500, 2400);
    currentAngle[i] = OPEN_ANGLE[i];
    servos[i].write(currentAngle[i]);
    delay(200);   // stagger start-up current
  }

  calibrate();
}

void loop() {
  handleSerial();

  if (micros() - lastSample >= SAMPLE_PERIOD_US) {
    lastSample = micros();
    float level = readEnvelope();

    if (!manualMode && millis() - lastChange >= MIN_STATE_MS) {
      if (!handClosed && level > onThreshold) {
        handClosed = true;
        lastChange = millis();
      } else if (handClosed && level < offThreshold) {
        handClosed = false;
        lastChange = millis();
      }
    }
  }

  if (millis() - lastServo >= SERVO_PERIOD_MS) {
    lastServo = millis();
    updateServos();
  }

  // View with Tools > Serial Plotter
  if (millis() - lastPrint >= 50) {
    lastPrint = millis();
    Serial.printf("EMG:%.1f,On:%.1f,Off:%.1f\n", envelope, onThreshold, offThreshold);
  }
}
