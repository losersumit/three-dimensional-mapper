#include <Servo.h>

// ================= SCAN SETTINGS =================

// PAN SERVO ANGLES
const int PAN_MIN  = 62;
const int PAN_MAX  = 122;
const int PAN_STEP = 1;

// TILT SERVO ANGLES
const int TILT_MIN  = 105;
const int TILT_MAX  = 180;
const int TILT_STEP = 1;

// TIMING
const int SAMPLE_MS     = 50;
const int PAN_SETTLE_MS = 80;

// MOUNTING: converts servo angles to the real angles the viewer expects
// (set these after checking the servo directions)
const int PAN_CENTER_SERVO = 92;   // servo angle when the sensor points straight ahead (calibrated)
const int PAN_DIR          = 1;    // +1 or -1 so that +pan = sensor turns LEFT
const int TILT_HORIZ_SERVO = 150;  // servo angle when the sensor points horizontal (calibrated)
const int TILT_DIR         = -1;   // -1: elevation rises as the servo angle falls; +1: rises with it

// PINS
const int PAN_PIN    = 5;
const int TILT_PIN   = 2;
const int SENSOR_PIN = A0;

const int SAMPLES = 4;

// ================================================

Servo panServo, tiltServo;

void movePan(int deg) {
  panServo.write(constrain(deg, 0, 180));
}

void moveTilt(int deg) {
  tiltServo.write(constrain(deg, 0, 180));
}

// Median of SAMPLES readings — rejects single-spike bad ADC values.
// A simple insertion sort over SAMPLES (4) integers is fast and uses no heap.
int readSensor() {
  int buf[SAMPLES];

  for (int i = 0; i < SAMPLES; i++) {
    buf[i] = analogRead(SENSOR_PIN);
  }

  // Insertion sort (tiny array — no overhead)
  for (int i = 1; i < SAMPLES; i++) {
    int key = buf[i], j = i - 1;
    while (j >= 0 && buf[j] > key) { buf[j + 1] = buf[j]; j--; }
    buf[j + 1] = key;
  }

  // Median: average the two middle values (even-length array)
  return (buf[SAMPLES / 2 - 1] + buf[SAMPLES / 2]) / 2;
}

void runScan() {

  const int panCount =
    (PAN_MAX - PAN_MIN) / PAN_STEP + 1;

  const int tiltCount =
    (TILT_MAX - TILT_MIN) / TILT_STEP + 1;

  movePan(PAN_MIN);
  moveTilt(TILT_MIN);

  delay(1500);

  Serial.println("pan,tilt,adc");

  unsigned long t0 = millis();

  bool up = true;

  for (int c = 0; c < panCount; c++) {

    int pan = PAN_MIN + c * PAN_STEP;

    movePan(pan);
    delay(PAN_SETTLE_MS);

    for (int k = 0; k < tiltCount; k++) {

      int i = up ? k : (tiltCount - 1 - k);

      int tilt = TILT_MIN + i * TILT_STEP;

      moveTilt(tilt);
      delay(SAMPLE_MS);

      int adc = readSensor();

      // print REAL angles: pan (+ = left, 0 = ahead) and tilt (elevation above horizontal)
      Serial.print(PAN_DIR * (pan - PAN_CENTER_SERVO));
      Serial.print(',');

      Serial.print(TILT_DIR * (tilt - TILT_HORIZ_SERVO));
      Serial.print(',');

      Serial.println(adc);
    }

    up = !up;
  }

  Serial.print("# points: ");
  Serial.println(panCount * tiltCount);

  Serial.print("# scan time ms: ");
  Serial.println(millis() - t0);

  // Park facing forward and horizontal
  movePan(PAN_CENTER_SERVO);
  moveTilt(TILT_HORIZ_SERVO);
}

void setup() {

  Serial.begin(115200);

  panServo.attach(PAN_PIN);
  tiltServo.attach(TILT_PIN);

  delay(2500);

  runScan();
}

void loop() {

  if (Serial.available()) {

    while (Serial.available()) {
      Serial.read();
    }

    runScan();
  }
}