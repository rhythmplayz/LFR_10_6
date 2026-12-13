// =========================
// Pin Definitions (Matched to your configuration)
// =========================
#define BTN1_PIN  2  // External 10k pull-down: Hold while stopped to view REAR 6 sensors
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
#define FRONT_START_CH 0   // Channels 0-9 (left to right, Scoop V)
#define FRONT_COUNT    10

#define REAR_START_CH  10  // Channels 10-15 (left to right, flat rear bar)
#define REAR_COUNT     6

// Scoop-V Geometry: sensors 0 & 9 furthest forward, 4 & 5 tucked back
#define V_POINTING_FORWARD false

// =========================
// Polarity & Orientation Config
// =========================
#define LINE_IS_HIGHER_READING true   // Flip to false if black line reads LOWER than white floor
#define REVERSE_FRONT          false  // Flip to true if front 0-9 is wired right-to-left
#define REVERSE_REAR           false  // Flip to true if rear 10-15 is wired right-to-left
#define DEBUG_SERIAL           false  // Keep false during runs (9600 baud USB bench debug only)

// =========================
// V-Shape Sensor Weight Tables (Channels 0..9, Left to Right)
// =========================
const int WEIGHTS_V_FORWARD[FRONT_COUNT] = {-48, -36, -24, -13, -4, 4, 13, 24, 36, 48};
const int WEIGHTS_V_SCOOP[FRONT_COUNT]   = {-38, -29, -21, -13, -5, 5, 13, 21, 29, 38};

// =========================
// Adaptive Auto-Thresholding (RAM Only - No EEPROM)
// =========================
const int FRONT_MIN_CONTRAST = 120; // Min ADC gap between line & floor
const int REAR_MIN_CONTRAST  = 120;
const int NOISE_CUT_PERCENT  = 38;  // Rejects glossy track glare (35-45)
const int ACTIVE_THRESH      = 280; // Normalized 0-1000 threshold for "sensor on line"

// =========================
// Scoop-V PID & Heading Tuning
// =========================
float Kp = 3.0;    // Gentler center gain for recessed sensors 4 & 5
float Ki = 0.0;    // Keep at 0 initially
float Kd = 26.0;   // Firmer damping to stop straightaway buzz
float Kh = 0.5;    // Rear heading damping (set to 0.0 first while tuning 90-deg turns)

const float I_LIMIT = 1000.0;

// =========================
// Dynamic Speed & 90-Degree Turn Speeds
// =========================
int STRAIGHT_SPEED        = 190;  // Max PWM on confirmed straightaways
int CRUISE_SPEED          = 145;  // PWM on gentle curves & curve exits
int CURVE_SPEED           = 115;  // Min PWM on tight curves
int CORNER_APPROACH_SPEED = 95;   // Immediate drop when a 90-deg wing hits
int CROSSING_SPEED        = 145;  // Straight pass-through PWM across '+' intersections
int PIVOT_SPEED           = 175;  // Spin PWM for 90-deg turns (160-210)
int BRAKE_PWM             = 110;  // Brief reverse pulse to kill forward momentum
int MAX_MOTOR_PWM         = 255;
int MIN_MOTOR_PWM         = -150;

const float STRAIGHT_ERR_THRESH  = 6.0;
const float REAR_STRAIGHT_THRESH = 6.0;
const float TIGHT_CURVE_ERR      = 26.0;
const unsigned long STRAIGHT_CONFIRM_MS = 160;

// Asymmetric speed ramping (every 10 ms)
const unsigned long RAMP_INTERVAL_MS = 10;
const int ACCEL_STEP = 3;
const int DECEL_STEP = 18;

// Scoop-V Crossing & 90-Degree Turn Timing
const unsigned long WING_SYNC_MS    = 130; // Both outer wings within 130 ms = '+' crossing
const unsigned long TURN_ARM_MS     = 500; // Keeps 90-deg turn armed until center clears apex
const unsigned long TURN_BRAKE_MS   = 30;  // Short reverse brake before spinning (0-60 ms)
const unsigned long CROSSING_MIN_MS = 130; // Holds straight until cross-bar clears back tip (4,5)
const unsigned long CROSSING_MAX_MS = 360; // Safety exit cap for deep scoops
const unsigned long MIN_PIVOT_MS    = 130; // Prevents exiting spin early on the old corner
const unsigned long MAX_PIVOT_MS    = 900; // Safety timeout for pivot recovery

// Symmetric mapping of 10 front sensors onto 8 shift-register LEDs
const byte FRONT_TO_LED[FRONT_COUNT] = {0, 0, 1, 2, 3, 4, 5, 6, 7, 7};

// =========================
// State Machine & Adaptive Trackers
// =========================
enum DriveState {
  STATE_FOLLOW,
  STATE_CROSSING,
  STATE_BRAKE_BEFORE_PIVOT,
  STATE_PIVOT_LEFT,
  STATE_PIVOT_RIGHT
};

struct ArrayTracker {
  bool envInit;
  int envBg;
  int envLine;
  unsigned long lastEmaMs;
};

ArrayTracker frontTracker = {false, 150, 850, 0};
ArrayTracker rearTracker  = {false, 150, 850, 0};

int frontNorm[FRONT_COUNT];
int rearNorm[REAR_COUNT];

int frontActiveCount  = 0;
int frontClusterCount = 0;
int frontMinIdx       = 10;
int frontMaxIdx       = -1;

int rearActiveCount   = 0;
int rearPeakIdx       = 2;
int lastFrontContrast = 0;
int lastRearContrast  = 0;

bool frontDetected = false;
bool rearDetected  = false;

float frontError     = 0.0;
float rearError      = 0.0;
float lastFrontError = 0.0;
float integral       = 0.0;

DriveState driveState = STATE_FOLLOW;
unsigned long stateStartMs = 0;

unsigned long lastLeftWingMs  = 0;
unsigned long lastRightWingMs = 0;
int pendingTurn = 0;            // -1 = Left 90 armed, +1 = Right 90 armed, 0 = none
unsigned long pendingTurnMs = 0;
int pivotDir = 0;               // -1 = Left, +1 = Right

bool isRunning = false;
int currentSpeed = CURVE_SPEED;
bool inStraightZone = false;
unsigned long straightStartMs = 0;
unsigned long lastRampMs = 0;
unsigned long lastLedMs = 0;

void setup() {
  if (DEBUG_SERIAL) Serial.begin(9600);

  // Speed up ADC on ATmega328P (Uno/Nano): prescaler 16 -> ~4x faster scans
#ifdef ADCSRA
  ADCSRA = (ADCSRA & 0xF8) | 0x04;
#endif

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

  int dummyFrontPeak = 4;

  // Read & auto-threshold front (Scoop V) and rear (flat) arrays independently
  frontActiveCount = readArrayAdaptive(
    FRONT_START_CH, FRONT_COUNT, REVERSE_FRONT, FRONT_MIN_CONTRAST,
    frontTracker, frontNorm, dummyFrontPeak, lastFrontContrast
  );

  rearActiveCount = readArrayAdaptive(
    REAR_START_CH, REAR_COUNT, REVERSE_REAR, REAR_MIN_CONTRAST,
    rearTracker, rearNorm, rearPeakIdx, lastRearContrast
  );

  // Multi-cluster continuity tracking for the Scoop-V front bar
  float trackedErr = lastFrontError;
  frontDetected = computeTrackedFrontCluster(trackedErr);
  if (frontDetected) {
    frontError = trackedErr;
  }

  // Standard window centroid for the flat 6-sensor rear bar
  float rearPos = 2500.0;
  rearDetected = (rearActiveCount > 0) &&
                 computeWindowPosition(rearNorm, REAR_COUNT, rearPeakIdx, 1, rearPos);
  if (rearDetected) {
    rearError = (rearPos - 2500.0) / 100.0;
  }

  // Throttle LED updates during runs so shiftOut() doesn't slow PID
  if (!isRunning || (millis() - lastLedMs >= 25)) {
    lastLedMs = millis();
    updateStatusLEDs();
  }

  if (isRunning) {
    runController();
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
        // 1-second launch countdown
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
        lastLeftWingMs  = 0;
        lastRightWingMs = 0;
        pendingTurn     = 0;
        pivotDir        = 0;
        driveState      = STATE_FOLLOW;
        stateStartMs    = millis();
        isRunning       = true;
      } else {
        isRunning = false;
        stopMotors();
      }
    }
  }
}

// =========================
// MUX Reading & Adaptive EMA Thresholding
// =========================
int readMuxChannel(int ch) {
  digitalWrite(MUX_S0, (ch >> 0) & 1);
  digitalWrite(MUX_S1, (ch >> 1) & 1);
  digitalWrite(MUX_S2, (ch >> 2) & 1);
  digitalWrite(MUX_S3, (ch >> 3) & 1);
  delayMicroseconds(15);
  return analogRead(MUX_SIG);
}

int readArrayAdaptive(
  int startCh, int count, bool reverseOrder, int minContrast,
  ArrayTracker &trk, int normOut[], int &peakIdxOut, int &contrastOut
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

  for (int i = 1; i < count; i++) {
    int key = sorted[i];
    int j = i - 1;
    while (j >= 0 && sorted[j] > key) {
      sorted[j + 1] = sorted[j];
      j--;
    }
    sorted[j + 1] = key;
  }

  int curBg   = (count >= 10) ? ((sorted[1] + sorted[2] + sorted[3]) / 3)
                              : ((sorted[1] + sorted[2]) / 2);
  int curPeak = sorted[count - 1];
  int curSpan = curPeak - curBg;
  contrastOut = curSpan;

  // Update adaptive floor & line reference ONLY on clean single-line scans (<= 3 sensors on line)
  if (curSpan >= minContrast) {
    int mid = (curBg + curPeak) / 2;
    int roughOnLine = 0;
    for (int i = 0; i < count; i++) {
      if (sig[i] > mid) roughOnLine++;
    }

    unsigned long now = millis();
    if (!trk.envInit) {
      trk.envBg     = curBg;
      trk.envLine   = curPeak;
      trk.envInit   = true;
      trk.lastEmaMs = now;
    } else if (roughOnLine <= 3 && (now - trk.lastEmaMs >= 5)) {
      trk.lastEmaMs = now;
      trk.envBg     = (trk.envBg   * 15 + curBg)   / 16;
      trk.envLine   = (trk.envLine * 15 + curPeak) / 16;
    }
  }

  if (!trk.envInit) {
    for (int i = 0; i < count; i++) normOut[i] = 0;
    peakIdxOut = count / 2;
    return 0;
  }

  int refSpan    = max(trk.envLine - trk.envBg, minContrast);
  int noiseCut   = (int)((long)refSpan * NOISE_CUT_PERCENT / 100L);
  int activeSpan = max(refSpan - noiseCut, 1);

  int bestVal     = -1;
  int activeCount = 0;
  peakIdxOut      = count / 2;

  for (int i = 0; i < count; i++) {
    int aboveBg = sig[i] - trk.envBg;
    if (aboveBg <= noiseCut) {
      normOut[i] = 0;
    } else {
      int norm = (int)constrain((long)(aboveBg - noiseCut) * 1000L / activeSpan, 0L, 1000L);
      normOut[i] = norm;
      if (norm >= ACTIVE_THRESH) activeCount++;
      if (norm > bestVal) {
        bestVal = norm;
        peakIdxOut = i;
      }
    }
  }

  return activeCount;
}

// =========================
// Scoop-V Multi-Cluster Continuity Tracking
// =========================
bool computeTrackedFrontCluster(float &errOut) {
  const int *weights = V_POINTING_FORWARD ? WEIGHTS_V_FORWARD : WEIGHTS_V_SCOOP;

  frontClusterCount = 0;
  frontMinIdx = FRONT_COUNT;
  frontMaxIdx = -1;

  bool found = false;
  float bestErr  = lastFrontError;
  float bestDist = 9999.0;

  // During crossings or pivots, bias toward center (0.0) instead of clinging to an outer wing
  float ref = (isRunning && driveState == STATE_FOLLOW) ? lastFrontError : 0.0;

  int i = 0;
  while (i < FRONT_COUNT) {
    if (frontNorm[i] < ACTIVE_THRESH) {
      i++;
      continue;
    }

    int cStart = i;
    long wSum  = 0;
    long sum   = 0;

    while (i < FRONT_COUNT && frontNorm[i] >= ACTIVE_THRESH) {
      if (i < frontMinIdx) frontMinIdx = i;
      if (i > frontMaxIdx) frontMaxIdx = i;
      wSum += (long)frontNorm[i] * weights[i];
      sum  += frontNorm[i];
      i++;
    }

    // Include 1 adjacent skirt sensor on each side for smooth sub-sensor interpolation
    if (cStart > 0 && frontNorm[cStart - 1] > 0) {
      wSum += (long)frontNorm[cStart - 1] * weights[cStart - 1];
      sum  += frontNorm[cStart - 1];
    }
    if (i < FRONT_COUNT && frontNorm[i] > 0) {
      wSum += (long)frontNorm[i] * weights[i];
      sum  += frontNorm[i];
    }

    if (sum > 0) {
      frontClusterCount++;
      float cErr = (float)wSum / (float)sum;
      float dist = fabs(cErr - ref);

      if (!found || dist < bestDist) {
        found    = true;
        bestDist = dist;
        bestErr  = cErr;
      }
    }
  }

  if (found) errOut = bestErr;
  return found;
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
// Scoop-V Feature Classifier (Strict '+' Crossing vs. 90-Deg Corner)
// =========================
void analyzeVFrontPattern(unsigned long now, bool &isCrossing, int &sharpCornerDir) {
  bool farLeft  = (frontNorm[0] >= ACTIVE_THRESH) || (frontNorm[1] >= ACTIVE_THRESH);
  bool farRight = (frontNorm[8] >= ACTIVE_THRESH) || (frontNorm[9] >= ACTIVE_THRESH);

  unsigned long stamp = (now == 0) ? 1 : now;
  if (farLeft)  lastLeftWingMs  = stamp;
  if (farRight) lastRightWingMs = stamp;

  bool leftWingRecent  = (lastLeftWingMs  != 0) && (now - lastLeftWingMs  <= WING_SYNC_MS);
  bool rightWingRecent = (lastRightWingMs != 0) && (now - lastRightWingMs <= WING_SYNC_MS);

  int leftHalf = 0;
  for (int i = 0; i < 5; i++) {
    if (frontNorm[i] >= ACTIVE_THRESH) leftHalf++;
  }

  int rightHalf = 0;
  for (int i = 5; i < 10; i++) {
    if (frontNorm[i] >= ACTIVE_THRESH) rightHalf++;
  }

  // Strict '+' crossing check: requires BOTH outer wings or 3+ clusters (prevents false fire on 90-deg turns)
  isCrossing = (farLeft && farRight) ||
               (leftWingRecent && rightWingRecent) ||
               (frontClusterCount >= 3) ||
               (frontActiveCount >= 8);

  sharpCornerDir = 0;
  if (!isCrossing) {
    bool leftCorner  = farLeft  && !farRight && !rightWingRecent &&
                       (leftHalf >= 2 || frontClusterCount == 2);
    bool rightCorner = farRight && !farLeft  && !leftWingRecent  &&
                       (rightHalf >= 2 || frontClusterCount == 2);

    if (leftCorner)       sharpCornerDir = -1;
    else if (rightCorner) sharpCornerDir = 1;
  }
}

// =========================
// Dynamic Speed Calculation
// =========================
int computeDynamicSpeed(bool rearCleanLine, bool turnArmed) {
  unsigned long now = millis();
  float absFront = fabs(frontError);

  bool frontStraight = (absFront <= STRAIGHT_ERR_THRESH) && !turnArmed && (frontClusterCount == 1);
  bool rearStraight  = (!rearCleanLine) || (fabs(rearError) <= REAR_STRAIGHT_THRESH);

  int targetSpeed;

  if (turnArmed) {
    inStraightZone = false;
    targetSpeed = CORNER_APPROACH_SPEED; // Stay slowed down until the 90-deg pivot triggers
  } else if (frontStraight && rearStraight) {
    if (!inStraightZone) {
      inStraightZone = true;
      straightStartMs = now;
    }
    targetSpeed = (now - straightStartMs >= STRAIGHT_CONFIRM_MS) ? STRAIGHT_SPEED : CRUISE_SPEED;
  } else {
    inStraightZone = false;
    if (absFront <= STRAIGHT_ERR_THRESH) {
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
// Main Track Controller (Follow / Crossing / Brake / 90-Deg Pivot)
// =========================
void runController() {
  unsigned long now = millis();

  bool isCrossing = false;
  int sharpCornerDir = 0;
  analyzeVFrontPattern(now, isCrossing, sharpCornerDir);

  bool rearCleanLine = rearDetected && (rearActiveCount <= 3);

  if (pendingTurn != 0 && (now - pendingTurnMs > TURN_ARM_MS)) {
    pendingTurn = 0;
  }

  // --- STATE 1: Driving Straight Across a '+' Crossing ---
  if (driveState == STATE_CROSSING) {
    setMotors(CROSSING_SPEED, CROSSING_SPEED);

    bool minElapsed = (now - stateStartMs >= CROSSING_MIN_MS);
    bool cleanExit  = minElapsed && !isCrossing &&
                      (frontClusterCount == 1) &&
                      (frontActiveCount >= 1 && frontActiveCount <= 3);
    bool timedOut   = (now - stateStartMs >= CROSSING_MAX_MS);

    if (cleanExit || timedOut) {
      driveState      = STATE_FOLLOW;
      lastLeftWingMs  = 0;
      lastRightWingMs = 0;
      pendingTurn     = 0;
      pivotDir        = 0;
      integral        = 0.0;
      if (frontDetected) lastFrontError = frontError;
    }
    return;
  }

  // --- STATE 2: Brief Active Brake Before Pivoting ---
  if (driveState == STATE_BRAKE_BEFORE_PIVOT) {
    setMotors(-BRAKE_PWM, -BRAKE_PWM);

    if (now - stateStartMs >= TURN_BRAKE_MS) {
      driveState   = (pivotDir < 0) ? STATE_PIVOT_LEFT : STATE_PIVOT_RIGHT;
      stateStartMs = now;
    }
    return;
  }

  // --- STATE 3: Active 90-Degree Pivot ---
  if (driveState == STATE_PIVOT_LEFT || driveState == STATE_PIVOT_RIGHT) {
    if (driveState == STATE_PIVOT_LEFT) {
      setMotors(-PIVOT_SPEED, PIVOT_SPEED);
    } else {
      setMotors(PIVOT_SPEED, -PIVOT_SPEED);
    }

    bool minElapsed = (now - stateStartMs >= MIN_PIVOT_MS);

    // Lock strictly on center sensors (4 or 5) so the robot finishes the full 90-deg turn
    bool relocked = minElapsed &&
                    (frontNorm[4] >= ACTIVE_THRESH || frontNorm[5] >= ACTIVE_THRESH);
    bool timedOut = (now - stateStartMs >= MAX_PIVOT_MS);

    if (relocked || timedOut) {
      driveState      = STATE_FOLLOW;
      lastLeftWingMs  = 0;
      lastRightWingMs = 0;
      pendingTurn     = 0;
      pivotDir        = 0;
      integral        = 0.0;
      currentSpeed    = CURVE_SPEED;
      inStraightZone  = false;
      if (frontDetected) lastFrontError = frontError;
    }
    return;
  }

  // --- STATE 4: Normal Dual-Array PID Tracking ---

  // Priority A: '+' Crossing cancels any armed turn and drives straight
  if (isCrossing) {
    driveState     = STATE_CROSSING;
    stateStartMs   = now;
    pendingTurn    = 0;
    integral       = 0.0;
    inStraightZone = false;
    currentSpeed   = CROSSING_SPEED;
    setMotors(CROSSING_SPEED, CROSSING_SPEED);
    return;
  }

  // Priority B: Arm 90-deg corner and drop speed IMMEDIATELY (bypass ramp delay)
  if (sharpCornerDir != 0) {
    pendingTurn    = sharpCornerDir;
    pendingTurnMs  = now;
    inStraightZone = false;
    if (currentSpeed > CORNER_APPROACH_SPEED) {
      currentSpeed = CORNER_APPROACH_SPEED;
    }
  }

  // Priority C: Front center ran off the 90-deg apex -> Brake, then Pivot
  if (!frontDetected) {
    if (pendingTurn != 0) {
      pivotDir = pendingTurn;
    } else if (fabs(lastFrontError) >= 3.0) {
      pivotDir = (lastFrontError < 0) ? -1 : 1;
    } else if (rearCleanLine) {
      pivotDir = (rearError < 0) ? -1 : 1;
    } else {
      pivotDir = (lastFrontError < 0) ? -1 : 1;
    }

    integral       = 0.0;
    inStraightZone = false;
    currentSpeed   = CURVE_SPEED;
    stateStartMs   = now;

    if (TURN_BRAKE_MS > 0) {
      driveState = STATE_BRAKE_BEFORE_PIVOT;
      setMotors(-BRAKE_PWM, -BRAKE_PWM);
    } else {
      driveState = (pivotDir < 0) ? STATE_PIVOT_LEFT : STATE_PIVOT_RIGHT;
    }
    return;
  }

  // Normal Scoop-V Front + Flat-Rear PID
  int dynamicBase = computeDynamicSpeed(rearCleanLine, pendingTurn != 0);

  integral = constrain(integral + frontError, -I_LIMIT, I_LIMIT);
  float derivative = frontError - lastFrontError;

  float headingError = rearCleanLine ? (frontError - rearError) : 0.0;

  float correction = (Kp * frontError)
                   + (Ki * integral)
                   + (Kd * derivative)
                   + (Kh * headingError);

  lastFrontError = frontError;

  int speedL = constrain(dynamicBase + (int)correction, MIN_MOTOR_PWM, MAX_MOTOR_PWM);
  int speedR = constrain(dynamicBase - (int)correction, MIN_MOTOR_PWM, MAX_MOTOR_PWM);

  setMotors(speedL, speedR);
}

// =========================
// Shift Register LED Visualizer (Front default / Hold BTN1 = Rear view)
// =========================
void updateStatusLEDs() {
  byte ledBits = 0;

  if (!isRunning && digitalRead(BTN1_PIN) == HIGH) {
    ledBits = 0b10000001; // Outer frame LEDs ON = Rear View
    for (int i = 0; i < REAR_COUNT; i++) {
      if (rearNorm[i] >= ACTIVE_THRESH) {
        ledBits |= (1 << (i + 1)); // Maps ch 10..15 -> LEDs 1..6
      }
    }
    writeLEDs(ledBits);
    return;
  }

  for (int i = 0; i < FRONT_COUNT; i++) {
    if (frontNorm[i] >= ACTIVE_THRESH) {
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
// Serial Bench Debug (10 Hz when DEBUG_SERIAL = true)
// =========================
void printDebugData() {
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint < 100) return;
  lastPrint = millis();

  Serial.print("St:");    Serial.print((int)driveState);
  Serial.print(" Cl:");   Serial.print(frontClusterCount);
  Serial.print(" F[n:");  Serial.print(frontActiveCount);
  Serial.print(" e:");    Serial.print(frontDetected ? frontError : 99.9, 1);
  Serial.print("] R[n:"); Serial.print(rearActiveCount);
  Serial.print(" e:");    Serial.print(rearDetected ? rearError : 99.9, 1);
  Serial.print("] Pnd:"); Serial.print(pendingTurn);
  Serial.print(" Spd:");  Serial.println(currentSpeed);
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