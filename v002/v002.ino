// =========================
// Pin Definitions (Matched to your configuration)
// =========================
#define BTN1_PIN  2  // External 10k pull-down: Hold while stopped to view REAR 6 sensors on LEDs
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
// Dual-Array Hardware Layout
// =========================
#define FRONT_START_CH 0   // Channels 0-9 (left to right)
#define FRONT_COUNT    10

#define REAR_START_CH  10  // Channels 10-15 (left to right)
#define REAR_COUNT     6

// =========================
// Polarity & Orientation Config
// =========================
#define LINE_IS_HIGHER_READING true   // Flip to false if line reads LOWER than background
#define REVERSE_FRONT          false  // Flip to true if front 0-9 is wired right-to-left
#define REVERSE_REAR           false  // Flip to true if rear 10-15 is wired right-to-left
#define DEBUG_SERIAL           false  // Set true ONLY for USB bench debugging (9600 baud)

// =========================
// Live Auto-Thresholding Config (No EEPROM)
// =========================
const int FRONT_MIN_CONTRAST = 120; // Min ADC gap between line peak & floor on front bar
const int REAR_MIN_CONTRAST  = 120; // Min ADC gap between line peak & floor on rear bar
const int NOISE_CUT_PERCENT  = 35;  // Ignores floor glare / sensor mismatch (25-45)

// =========================
// PID & Heading Tuning Parameters
// =========================
// Front error range is -45.0 (far left) to +45.0 (far right)
// Rear  error range is -25.0 (far left) to +25.0 (far right)
float Kp = 3.5;    // Front proportional steering strength
float Ki = 0.0;    // Keep at 0 initially
float Kd = 22.0;   // Front derivative damping
float Kh = 0.8;    // Rear heading damping (set to 0.0 to disable rear influence while tuning Kp/Kd)

const float I_LIMIT = 1000.0;

// =========================
// Dynamic Speed Parameters
// =========================
int STRAIGHT_SPEED = 255;  // Max base PWM when BOTH front & rear are straight
int CRUISE_SPEED   = 165;  // Base PWM on gentle curves & curve exits
int CURVE_SPEED    = 125;  // Min base PWM on tight curves
int MAX_MOTOR_PWM  = 255;  // Outer wheel ceiling
int MIN_MOTOR_PWM  = -130; // Inner wheel reverse floor
int RECOVERY_SPEED = 140;  // Spin speed if front loses the line

const float STRAIGHT_ERR_THRESH  = 6.0;        // Front straight tolerance (+/-6.0)
const float REAR_STRAIGHT_THRESH = 6.0;        // Rear straight tolerance (+/-6.0)
const float TIGHT_CURVE_ERR      = 28.0;       // Front error >= 28.0 hits full CURVE_SPEED
const unsigned long STRAIGHT_CONFIRM_MS = 160; // Hold straight 160 ms before boosting

// Asymmetric ramping (applied every 10 ms)
const unsigned long RAMP_INTERVAL_MS = 10;
const int ACCEL_STEP = 3;   // Smooth acceleration (+3 PWM / 10 ms)
const int DECEL_STEP = 16;  // Fast corner braking (-16 PWM / 10 ms)

// Symmetric mapping of 10 front sensors onto 8 shift-register LEDs
// Sensors 0-1 -> LED 0, 2..7 -> LEDs 1..6, 8-9 -> LED 7
const byte FRONT_TO_LED[FRONT_COUNT] = {0, 0, 1, 2, 3, 4, 5, 6, 7, 7};

// =========================
// Runtime State
// =========================
int frontNorm[FRONT_COUNT];
int rearNorm[REAR_COUNT];

int frontBg = 0, frontContrast = 0, frontPeakIdx = 4;
int rearBg  = 0, rearContrast  = 0, rearPeakIdx  = 2;

bool frontDetected = false;
bool rearDetected  = false;

float frontError     = 0.0;
float rearError      = 0.0;
float lastFrontError = 0.0;
float integral       = 0.0;

bool isRunning = false;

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

  // Boot confirmation sweep
  for (int i = 0; i < 8; i++) {
    writeLEDs(1 << i);
    delay(40);
  }
  writeLEDs(0);
}

void loop() {
  checkStartStopButton();

  // Read & auto-threshold both arrays independently
  frontDetected = readArrayAutoThreshold(
    FRONT_START_CH, FRONT_COUNT, REVERSE_FRONT, FRONT_MIN_CONTRAST,
    frontNorm, frontBg, frontContrast, frontPeakIdx
  );

  rearDetected = readArrayAutoThreshold(
    REAR_START_CH, REAR_COUNT, REVERSE_REAR, REAR_MIN_CONTRAST,
    rearNorm, rearBg, rearContrast, rearPeakIdx
  );

  // Compute live line positions for both arrays
  float frontPos = 4500.0;
  if (frontDetected && computeWindowPosition(frontNorm, FRONT_COUNT, frontPeakIdx, 2, frontPos)) {
    frontError = (frontPos - 4500.0) / 100.0;
  } else {
    frontDetected = false;
  }

  float rearPos = 2500.0;
  if (rearDetected && computeWindowPosition(rearNorm, REAR_COUNT, rearPeakIdx, 1, rearPos)) {
    rearError = (rearPos - 2500.0) / 100.0;
  } else {
    rearDetected = false;
  }

  updateStatusLEDs();

  if (isRunning) {
    runPID();
  } else {
    stopMotors();
  }

  if (DEBUG_SERIAL) {
    printDebugData();
  }
}

// =========================
// Start / Stop Button (BTN2)
// =========================
void checkStartStopButton() {
  if (digitalRead(BTN2_PIN) == HIGH) {
    delay(40);
    if (digitalRead(BTN2_PIN) == HIGH) {
      while (digitalRead(BTN2_PIN) == HIGH);

      if (!isRunning) {
        // 1-second countdown so your hand is clear
        for (int i = 0; i < 4; i++) {
          writeLEDs(0xFF);
          delay(125);
          writeLEDs(0x00);
          delay(125);
        }
        integral        = 0.0;
        lastFrontError  = 0.0;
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
// MUX Reading & Independent Auto-Thresholding
// =========================
int readMuxChannel(int ch) {
  digitalWrite(MUX_S0, (ch >> 0) & 1);
  digitalWrite(MUX_S1, (ch >> 1) & 1);
  digitalWrite(MUX_S2, (ch >> 2) & 1);
  digitalWrite(MUX_S3, (ch >> 3) & 1);
  delayMicroseconds(10);
  return analogRead(MUX_SIG);
}

bool readArrayAutoThreshold(
  int startCh, int count, bool reverseOrder, int minContrast,
  int normOut[], int &bgOut, int &contrastOut, int &peakIdxOut
) {
  int sig[10];
  int sorted[10];

  for (int i = 0; i < count; i++) {
    int ch  = reverseOrder ? (startCh + count - 1 - i) : (startCh + i);
    int raw = readMuxChannel(ch);
    int val = LINE_IS_HIGHER_READING ? raw : (1023 - raw);
    sig[i]    = val;
    sorted[i] = val;
  }

  // Insertion sort ascending
  for (int i = 1; i < count; i++) {
    int key = sorted[i];
    int j = i - 1;
    while (j >= 0 && sorted[j] > key) {
      sorted[j + 1] = sorted[j];
      j--;
    }
    sorted[j + 1] = key;
  }

  // Background baseline ignores the single lowest outlier and the line sensors
  if (count >= 10) {
    bgOut = (sorted[2] + sorted[3] + sorted[4] + sorted[5]) / 4;
  } else {
    bgOut = (sorted[1] + sorted[2]) / 2;
  }

  int peakVal = sorted[count - 1];
  contrastOut = peakVal - bgOut;

  if (contrastOut < minContrast) {
    for (int i = 0; i < count; i++) normOut[i] = 0;
    return false;
  }

  int noiseCut   = (int)((long)contrastOut * NOISE_CUT_PERCENT / 100L);
  int activeSpan = max(contrastOut - noiseCut, 1);

  int bestVal = -1;
  peakIdxOut = count / 2;

  for (int i = 0; i < count; i++) {
    int aboveBg = sig[i] - bgOut;
    if (aboveBg <= noiseCut) {
      normOut[i] = 0;
    } else {
      int norm = (int)constrain((long)(aboveBg - noiseCut) * 1000L / activeSpan, 0L, 1000L);
      normOut[i] = norm;
      if (norm > bestVal) {
        bestVal = norm;
        peakIdxOut = i;
      }
    }
  }

  return true;
}

bool computeWindowPosition(int norm[], int count, int peakIdx, int halfWindow, float &posOut) {
  int startIdx = max(0, peakIdx - halfWindow);
  int endIdx   = min(count - 1, peakIdx + halfWindow);

  long weightedSum = 0;
  long sum = 0;

  for (int i = startIdx; i <= endIdx; i++) {
    weightedSum += (long)norm[i] * (i * 1000L);
    sum += norm[i];
  }

  if (sum == 0) return false;

  posOut = (float)weightedSum / (float)sum;
  return true;
}

// =========================
// Dual-Array Dynamic Speed Calculation
// =========================
int computeDynamicSpeed() {
  unsigned long now = millis();
  float absFront = fabs(frontError);

  bool frontStraight = (absFront <= STRAIGHT_ERR_THRESH);
  bool rearStraight  = (!rearDetected) || (fabs(rearError) <= REAR_STRAIGHT_THRESH);

  int targetSpeed;

  if (frontStraight && rearStraight) {
    if (!inStraightZone) {
      inStraightZone = true;
      straightStartMs = now;
    }

    if (now - straightStartMs >= STRAIGHT_CONFIRM_MS) {
      targetSpeed = STRAIGHT_SPEED; // Both front & rear locked straight
    } else {
      targetSpeed = CRUISE_SPEED;
    }
  } else {
    inStraightZone = false;

    if (absFront <= STRAIGHT_ERR_THRESH) {
      // Front is centered, waiting for rear to finish straightening out of a turn
      targetSpeed = CRUISE_SPEED;
    } else {
      float curveRatio = (absFront - STRAIGHT_ERR_THRESH) / (TIGHT_CURVE_ERR - STRAIGHT_ERR_THRESH);
      curveRatio = constrain(curveRatio, 0.0, 1.0);
      targetSpeed = CRUISE_SPEED - (int)(curveRatio * (CRUISE_SPEED - CURVE_SPEED));
    }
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
// Dual-Array PID Control Loop
// =========================
void runPID() {
  if (!frontDetected) {
    triggerLineRecovery();
    return;
  }

  int dynamicBase = computeDynamicSpeed();

  integral = constrain(integral + frontError, -I_LIMIT, I_LIMIT);
  float derivative = frontError - lastFrontError;

  // Heading error: positive when nose needs to turn right to align with line & tail
  float headingError = rearDetected ? (frontError - rearError) : 0.0;

  float correction = (Kp * frontError)
                   + (Ki * integral)
                   + (Kd * derivative)
                   + (Kh * headingError);

  lastFrontError = frontError;

  int speedL = constrain(dynamicBase + (int)correction, MIN_MOTOR_PWM, MAX_MOTOR_PWM);
  int speedR = constrain(dynamicBase - (int)correction, MIN_MOTOR_PWM, MAX_MOTOR_PWM);

  setMotors(speedL, speedR);
}

void triggerLineRecovery() {
  integral = 0.0;
  inStraightZone = false;
  currentSpeed = CURVE_SPEED;

  // Use last known front direction; fall back to rear array if front died dead-center
  float recoveryDir = (fabs(lastFrontError) >= 2.0)
                      ? lastFrontError
                      : (rearDetected ? rearError : lastFrontError);

  if (recoveryDir < 0) {
    setMotors(-RECOVERY_SPEED, RECOVERY_SPEED); // Spin left
  } else {
    setMotors(RECOVERY_SPEED, -RECOVERY_SPEED); // Spin right
  }
}

// =========================
// Shift Register LED Visualizer (Front default / Hold BTN1 = Rear view)
// =========================
void updateStatusLEDs() {
  byte ledBits = 0;

  // Hold BTN1 while stopped to inspect the 6 REAR sensors on LEDs 1..6
  // LED 0 and LED 7 stay lit as frame markers to show you are in Rear View
  if (!isRunning && digitalRead(BTN1_PIN) == HIGH) {
    ledBits = 0b10000001; // Outer frame LEDs ON
    for (int i = 0; i < REAR_COUNT; i++) {
      if (rearNorm[i] > 250) {
        ledBits |= (1 << (i + 1)); // Maps ch 10..15 -> LEDs 1..6
      }
    }
    writeLEDs(ledBits);
    return;
  }

  // Normal view: 10 FRONT sensors mapped symmetrically across LEDs 0..7
  for (int i = 0; i < FRONT_COUNT; i++) {
    if (frontNorm[i] > 250) {
      ledBits |= (1 << FRONT_TO_LED[i]);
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
// Serial Bench Debug (10 Hz, active only when DEBUG_SERIAL = true)
// =========================
void printDebugData() {
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint < 100) return;
  lastPrint = millis();

  Serial.print("F[cnt:"); Serial.print(frontContrast);
  Serial.print(" err:");  Serial.print(frontDetected ? frontError : 99.9, 1);
  Serial.print("] R[cnt:"); Serial.print(rearContrast);
  Serial.print(" err:");  Serial.print(rearDetected ? rearError : 99.9, 1);
  Serial.print("] Base:"); Serial.println(currentSpeed);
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