// =========================
// Pin Definitions (Matched to your configuration)
// =========================
#define BTN1_PIN  2  // External 10k pull-down: Calibrate in RAM
#define BTN2_PIN  3  // External 10k pull-down: Start / Stop Run

#define DATA_PIN  11 // 74HC595 DS
#define LATCH_PIN 12 // 74HC595 STCP
#define CLOCK_PIN 13 // 74HC595 SHCP

// Motor Driver Pins (Verified Physical Mapping)
// RIGHT Motor -> ENA (5), IN1 (A1), IN2 (A2) | Forward: IN1 HIGH, IN2 LOW
// LEFT  Motor -> ENB (6), IN3 (A3), IN4 (A4) | Forward: IN3 LOW,  IN4 HIGH
#define ENA 5
#define ENB 6
#define IN1 A1
#define IN2 A2
#define IN3 A3
#define IN4 A4

#define MUX_S0  7
#define MUX_S1  8
#define MUX_S2  9
#define MUX_S3  10
#define MUX_SIG A0

// =========================
// Track & Sensor Polarity Config
// =========================
#define LINE_IS_HIGHER_READING true   // Flip to false if line reads LOWER than background
#define REVERSE_SENSORS        false  // Flip to true if bot steers away from the line
#define DEBUG_SERIAL           false  // Keep false during runs (Serial slows down PID)

// Fallback / Hardcoded Calibration Bounds (used on every power-on)
const int DEFAULT_MIN = 100;
const int DEFAULT_MAX = 900;

// =========================
// PID Tuning Parameters
// =========================
float Kp = 2.2;    // Proportional gain: steering response
float Ki = 0.0;    // Integral gain: keep at 0 initially
float Kd = 15.0;   // Derivative gain: damps high-speed oscillation

const int NOISE_FLOOR = 150;     // Ignores ambient light bleed (0-1000 scale)
const float I_LIMIT   = 1000.0;  // Anti-windup clamp

// =========================
// Dynamic Speed Parameters
// =========================
int STRAIGHT_SPEED  = 210;  // Max base PWM on confirmed straights (up to 245)
int CRUISE_SPEED    = 155;  // Base PWM on gentle curves & unconfirmed straights
int CURVE_SPEED     = 115;  // Minimum base PWM on tight curves
int MAX_MOTOR_PWM   = 255;  // Outer wheel ceiling
int MIN_MOTOR_PWM   = -130; // Inner wheel reverse floor
int RECOVERY_SPEED  = 140;  // Spin speed if line is momentarily lost

// Curve & straightaway thresholds (error range: 0.0 center to 75.0 outer edge)
const float STRAIGHT_ERR_THRESH = 8.0;         // Error within +/-8.0 counts as straight
const float TIGHT_CURVE_ERR     = 42.0;        // Error >= 42.0 hits full CURVE_SPEED
const unsigned long STRAIGHT_CONFIRM_MS = 160; // Must stay straight 160 ms before boosting

// Asymmetric ramping (applied every 10 ms)
const unsigned long RAMP_INTERVAL_MS = 10;
const int ACCEL_STEP = 3;   // Smooth acceleration (+3 PWM / 10 ms)
const int DECEL_STEP = 16;  // Fast braking (-16 PWM / 10 ms) into corners

// =========================
// RAM-Only Calibration & Runtime State
// =========================
int minVal[16];
int maxVal[16];
int sensorNorm[16];

float lastError = 0.0;
float integral  = 0.0;
bool isRunning  = false;

// Dynamic speed state
int currentSpeed = CURVE_SPEED;
bool inStraightZone = false;
unsigned long straightStartMs = 0;
unsigned long lastRampMs = 0;

void setup() {
  if (DEBUG_SERIAL) Serial.begin(9600);

  pinMode(BTN1_PIN, INPUT);
  pinMode(BTN2_PIN, INPUT);

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(DATA_PIN, OUTPUT);
  pinMode(CLOCK_PIN, OUTPUT);
  pinMode(LATCH_PIN, OUTPUT);

  pinMode(MUX_S0, OUTPUT);
  pinMode(MUX_S1, OUTPUT);
  pinMode(MUX_S2, OUTPUT);
  pinMode(MUX_S3, OUTPUT);
  pinMode(MUX_SIG, INPUT);

  stopMotors();
  initDefaultCalibration();

  // Quick LED sweep to confirm boot
  for (int i = 0; i < 8; i++) {
    writeLEDs(1 << i);
    delay(40);
  }
  writeLEDs(0);
}

void loop() {
  checkButtons();

  readNormalizedSensors();
  updateStatusLEDs();

  if (isRunning) {
    runPID();
  } else {
    stopMotors();
  }
}

// =========================
// Button Controls (BTN1 = Calibrate in RAM, BTN2 = Start/Stop)
// =========================
void checkButtons() {
  // BTN1: Calibrate in RAM only while stopped
  if (!isRunning && digitalRead(BTN1_PIN) == HIGH) {
    delay(40);
    if (digitalRead(BTN1_PIN) == HIGH) {
      while (digitalRead(BTN1_PIN) == HIGH);
      calibrateSensors();
    }
  }

  // BTN2: Toggle Run / Stop
  if (digitalRead(BTN2_PIN) == HIGH) {
    delay(40);
    if (digitalRead(BTN2_PIN) == HIGH) {
      while (digitalRead(BTN2_PIN) == HIGH);

      if (!isRunning) {
        // 1-second launch countdown
        for (int i = 0; i < 4; i++) {
          writeLEDs(0xFF);
          delay(125);
          writeLEDs(0x00);
          delay(125);
        }
        integral        = 0.0;
        lastError       = 0.0;
        currentSpeed    = CURVE_SPEED;
        inStraightZone  = false;
        straightStartMs = 0;
        lastRampMs      = millis();
        isRunning       = true;
      } else {
        isRunning = false;
        stopMotors();
      }
    }
  }
}

// =========================
// RAM Calibration
// =========================
void initDefaultCalibration() {
  for (int i = 0; i < 16; i++) {
    minVal[i] = DEFAULT_MIN;
    maxVal[i] = DEFAULT_MAX;
  }
}

void calibrateSensors() {
  stopMotors();

  for (int i = 0; i < 16; i++) {
    minVal[i] = 1023;
    maxVal[i] = 0;
  }

  unsigned long startTime = millis();
  unsigned long lastBlink = 0;
  bool ledToggle = false;

  // Sweep sensor bar side-to-side over line & background for 4 seconds
  while (millis() - startTime < 4000) {
    for (int ch = 0; ch < 16; ch++) {
      int val = readMuxChannel(ch);
      if (val < minVal[ch]) minVal[ch] = val;
      if (val > maxVal[ch]) maxVal[ch] = val;
    }

    if (millis() - lastBlink >= 100) {
      lastBlink = millis();
      ledToggle = !ledToggle;
      writeLEDs(ledToggle ? 0xAA : 0x55);
    }
  }

  for (int i = 0; i < 16; i++) {
    if (maxVal[i] - minVal[i] < 50) {
      maxVal[i] = min(1023, minVal[i] + 50);
    }
  }

  if (DEBUG_SERIAL) {
    Serial.print("minVal: ");
    for (int i = 0; i < 16; i++) { Serial.print(minVal[i]); Serial.print(" "); }
    Serial.print("\nmaxVal: ");
    for (int i = 0; i < 16; i++) { Serial.print(maxVal[i]); Serial.print(" "); }
    Serial.println();
  }

  // Confirm calibration complete with 3 flashes
  for (int i = 0; i < 3; i++) {
    writeLEDs(0xFF);
    delay(150);
    writeLEDs(0x00);
    delay(150);
  }
}

// =========================
// Sensor Reading & Normalization
// =========================
int readMuxChannel(int ch) {
  digitalWrite(MUX_S0, (ch >> 0) & 1);
  digitalWrite(MUX_S1, (ch >> 1) & 1);
  digitalWrite(MUX_S2, (ch >> 2) & 1);
  digitalWrite(MUX_S3, (ch >> 3) & 1);
  delayMicroseconds(10);
  return analogRead(MUX_SIG);
}

void readNormalizedSensors() {
  for (int i = 0; i < 16; i++) {
    int ch  = REVERSE_SENSORS ? (15 - i) : i;
    int raw = readMuxChannel(ch);

    int span  = max(maxVal[ch] - minVal[ch], 1);
    long norm = (long)(raw - minVal[ch]) * 1000L / span;
    norm = constrain(norm, 0, 1000);

    if (!LINE_IS_HIGHER_READING) {
      norm = 1000 - norm;
    }

    sensorNorm[i] = (norm < NOISE_FLOOR) ? 0 : (int)norm;
  }
}

// =========================
// Dynamic Speed Calculation
// =========================
int computeDynamicSpeed(float error) {
  unsigned long now = millis();
  float absErr = fabs(error);
  int targetSpeed;

  if (absErr <= STRAIGHT_ERR_THRESH) {
    if (!inStraightZone) {
      inStraightZone = true;
      straightStartMs = now;
    }

    if (now - straightStartMs >= STRAIGHT_CONFIRM_MS) {
      targetSpeed = STRAIGHT_SPEED;
    } else {
      targetSpeed = CRUISE_SPEED;
    }
  } else {
    inStraightZone = false;

    float curveRatio = (absErr - STRAIGHT_ERR_THRESH) / (TIGHT_CURVE_ERR - STRAIGHT_ERR_THRESH);
    curveRatio = constrain(curveRatio, 0.0, 1.0);
    targetSpeed = CRUISE_SPEED - (int)(curveRatio * (CRUISE_SPEED - CURVE_SPEED));
  }

  if (now - lastRampMs >= RAMP_INTERVAL_MS) {
    lastRampMs = now;
    if (currentSpeed < targetSpeed) {
      int nextUp = currentSpeed + ACCEL_STEP;
      currentSpeed = (nextUp > targetSpeed) ? targetSpeed : nextUp;
    } else if (currentSpeed > targetSpeed) {
      int nextDown = currentSpeed - DECEL_STEP;
      currentSpeed = (nextDown < targetSpeed) ? targetSpeed : nextDown;
    }
  }

  return currentSpeed;
}

// =========================
// PID Control Loop
// =========================
void runPID() {
  long weightedSum = 0;
  long sum = 0;

  for (int i = 0; i < 16; i++) {
    weightedSum += (long)sensorNorm[i] * (i * 1000L);
    sum += sensorNorm[i];
  }

  // Line-loss recovery: spin toward the side where the line was last seen
  if (sum == 0) {
    integral = 0.0;
    inStraightZone = false;
    currentSpeed = CURVE_SPEED;

    if (lastError < 0) {
      setMotors(-RECOVERY_SPEED, RECOVERY_SPEED); // Spin left
    } else {
      setMotors(RECOVERY_SPEED, -RECOVERY_SPEED); // Spin right
    }
    return;
  }

  // Position: 0.0 (far left) to 15000.0 (far right); Center = 7500.0
  // Scaled Error: -75.0 (line left) to +75.0 (line right)
  float position = (float)weightedSum / (float)sum;
  float error    = (position - 7500.0) / 100.0;

  int dynamicBase = computeDynamicSpeed(error);

  integral = constrain(integral + error, -I_LIMIT, I_LIMIT);
  float derivative = error - lastError;

  float correction = (Kp * error) + (Ki * integral) + (Kd * derivative);
  lastError = error;

  // Positive error (line is right) -> left wheel faster, right wheel slower
  int speedL = constrain(dynamicBase + (int)correction, MIN_MOTOR_PWM, MAX_MOTOR_PWM);
  int speedR = constrain(dynamicBase - (int)correction, MIN_MOTOR_PWM, MAX_MOTOR_PWM);

  setMotors(speedL, speedR);

  if (DEBUG_SERIAL) {
    Serial.print("Err:");
    Serial.print(error, 1);
    Serial.print(" | Base:");
    Serial.print(dynamicBase);
    Serial.print(" | L:");
    Serial.print(speedL);
    Serial.print(" | R:");
    Serial.println(speedR);
  }
}

// =========================
// Shift Register LED Visualizer (16 sensors -> 8 LEDs)
// =========================
void updateStatusLEDs() {
  byte ledBits = 0;
  for (int i = 0; i < 8; i++) {
    if (sensorNorm[i * 2] > 400 || sensorNorm[i * 2 + 1] > 400) {
      ledBits |= (1 << i);
    }
  }
  writeLEDs(ledBits);
}

void writeLEDs(byte data) {
  digitalWrite(LATCH_PIN, LOW);
  shiftOut(DATA_PIN, CLOCK_PIN, LSBFIRST, data);
  digitalWrite(LATCH_PIN, HIGH);
}

// =========================
// Motor Helpers (Verified Physical Config)
// =========================
void stopMotors() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

void setMotors(int speedL, int speedR) {
  // Physical LEFT Motor -> ENB (6), IN3 (A3), IN4 (A4)
  // Forward: IN3 LOW, IN4 HIGH | Reverse: IN3 HIGH, IN4 LOW
  if (speedL >= 0) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  } else {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  }

  // Physical RIGHT Motor -> ENA (5), IN1 (A1), IN2 (A2)
  // Forward: IN1 HIGH, IN2 LOW | Reverse: IN1 LOW, IN2 HIGH
  if (speedR >= 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
  }

  analogWrite(ENB, constrain(abs(speedL), 0, 255)); // Left motor PWM
  analogWrite(ENA, constrain(abs(speedR), 0, 255)); // Right motor PWM
}