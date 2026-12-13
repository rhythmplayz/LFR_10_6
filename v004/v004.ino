// =========================
// Pin Definitions (Matched to your configuration)
// =========================
#define BTN1_PIN  2  // External 10k pull-down: Short press = Cycle Mode | Long hold (0.5s) = Rear View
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
// Priority Mode Definitions
// =========================
enum PriorityMode {
  MODE_CENTER = 0, // Straight priority at crossings & forks (boot default)
  MODE_LEFT   = 1, // Left-hand priority (Left -> Straight -> Right)
  MODE_RIGHT  = 2  // Right-hand priority (Right -> Straight -> Left)
};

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
float Kp = 3.2;    // Front proportional steering strength
float Ki = 0.0;    // Keep at 0 initially
float Kd = 26.0;   // Derivative damping to stop straightaway buzz
float Kh = 0.5;    // Rear heading damping (active only on clean straight/gentle lines)

const float I_LIMIT = 1000.0;

// =========================
// Dynamic Speed & Track-Feature Speeds
// =========================
int STRAIGHT_SPEED      = 190;  // Max PWM on confirmed straightaways
int CRUISE_SPEED        = 145;  // PWM on gentle curves & curve exits
int CURVE_SPEED         = 120;  // Min PWM on tight circular loops
int JUNCTION_HOLD_SPEED = 120;  // Dead-straight speed while classifying / advancing to apex
int CROSSING_SPEED      = 150;  // Dead-straight pass-through PWM across X / + crossings
int PIVOT_SPEED         = 175;  // Spin PWM for 90-deg turns & priority turns
int BRAKE_PWM           = 110;  // Brief reverse pulse before pivoting
int MAX_MOTOR_PWM       = 255;
int MIN_MOTOR_PWM       = -180; // Extra inner-wheel braking for tight loops

const float STRAIGHT_ERR_THRESH  = 6.0;
const float REAR_STRAIGHT_THRESH = 6.0;
const float TIGHT_CURVE_ERR      = 26.0;
const unsigned long STRAIGHT_CONFIRM_MS = 160;

// Asymmetric speed ramping (every 10 ms)
const unsigned long RAMP_INTERVAL_MS = 10;
const int ACCEL_STEP = 3;
const int DECEL_STEP = 18;

// Scoop-V Crossing, Priority-Turn & 90-Degree Timing
const unsigned long WING_SYNC_MS              = 220; // Pairs angled X-crossing wing hits
const unsigned long TURN_ARM_MS               = 480; // Keeps 90-deg turn armed until apex
const unsigned long JUNCTION_MIN_HOLD_MS      = 85;  // Min straight hold to classify junction
const unsigned long JUNCTION_MAX_HOLD_MS      = 260; // Max straight hold before PID resumes
const unsigned long CROSSING_MIN_MS           = 145; // Min straight hold to clear X hub in Center mode
const unsigned long CROSSING_MAX_MS           = 380; // Safety exit cap from crossing state
const unsigned long PRIORITY_ADVANCE_MS       = 75;  // Short forward creep so drive axle reaches junction before L/R pivot
const unsigned long TURN_BRAKE_MS             = 35;  // Short reverse brake before pivoting (0-60 ms)
const unsigned long MIN_PIVOT_MS              = 130; // Prevents exiting spin early on the old line
const unsigned long MAX_PIVOT_MS              = 900; // Safety timeout for pivot recovery
const unsigned long JUNCTION_COOLDOWN_MS      = 80;  // Short wing-exit ignore after straight crossing
const unsigned long PRIORITY_TURN_COOLDOWN_MS = 260; // Longer ignore after L/R pivot so trailing wing doesn't re-trigger
const unsigned long REAR_MUTE_MS              = 280; // Ignores rear bar while it rolls over intersection

// Button 1 UI timing
const unsigned long BTN1_LONG_HOLD_MS   = 500; // Hold 0.5s while stopped for Rear View
const unsigned long MODE_BANNER_TIME_MS = 900; // LED confirmation duration after mode switch

// Symmetric mapping of 10 front sensors onto 8 shift-register LEDs
const byte FRONT_TO_LED[FRONT_COUNT] = {0, 0, 1, 2, 3, 4, 5, 6, 7, 7};

// =========================
// State Machine & Adaptive Trackers
// =========================
enum DriveState {
  STATE_FOLLOW,
  STATE_JUNCTION_HOLD,
  STATE_CROSSING,
  STATE_PRIORITY_ADVANCE,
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

PriorityMode priorityMode = MODE_CENTER;
unsigned long modeBannerStartMs = 0;
bool showModeBanner = false;

int frontNorm[FRONT_COUNT];
int rearNorm[REAR_COUNT];

int frontActiveCount  = 0;
int frontClusterCount = 0;
int frontClusterWidth = 0;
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
unsigned long stateStartMs     = 0;
unsigned long postJunctionMs   = 0;
unsigned long activeCooldownMs = JUNCTION_COOLDOWN_MS;

unsigned long lastLeftWingMs  = 0;
unsigned long lastRightWingMs = 0;
int pendingTurn = 0;            // -1 = Left armed, +1 = Right armed, 0 = none
unsigned long pendingTurnMs = 0;
int pivotDir = 0;               // -1 = Left, +1 = Right
bool pivotClearedOldLine = false;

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
  delay(120);

  // Briefly flash the default priority mode (CENTER = middle 2 LEDs)
  byte modeBits = getModeLedPattern();
  for (int i = 0; i < 2; i++) {
    writeLEDs(modeBits);
    delay(150);
    writeLEDs(0);
    delay(100);
  }
}

void loop() {
  checkButtons();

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

  // Two-pass cluster tracker using active Priority Mode (Center / Left / Right)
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
// Mode LED Helper
// =========================
byte getModeLedPattern() {
  if (priorityMode == MODE_LEFT)  return 0b00000111; // LEDs 0, 1, 2 (Left)
  if (priorityMode == MODE_RIGHT) return 0b11100000; // LEDs 5, 6, 7 (Right)
  return 0b00011000;                                 // LEDs 3, 4    (Center)
}

// =========================
// Button Controls
// BTN1 (stopped): Short tap = Cycle Mode (CENTER -> LEFT -> RIGHT)
//                 Long hold (>= 0.5s) = Live Rear 6-Sensor View
// BTN2:           Start (flashes active mode 4x over 1s) / Stop
// =========================
void checkButtons() {
  // --- BTN1: Mode Select (short press) or Rear View (long hold) while stopped ---
  if (!isRunning && digitalRead(BTN1_PIN) == HIGH) {
    delay(35);
    if (digitalRead(BTN1_PIN) == HIGH) {
      unsigned long pressStart = millis();
      bool enteredRearView = false;

      while (digitalRead(BTN1_PIN) == HIGH) {
        if (millis() - pressStart >= BTN1_LONG_HOLD_MS) {
          enteredRearView = true;
          showModeBanner  = false;

          // Live refresh rear 6 sensors while holding BTN1
          rearActiveCount = readArrayAdaptive(
            REAR_START_CH, REAR_COUNT, REVERSE_REAR, REAR_MIN_CONTRAST,
            rearTracker, rearNorm, rearPeakIdx, lastRearContrast
          );
          displayRearViewLEDs();
          delay(25);
        }
      }

      if (!enteredRearView) {
        // Short tap: cycle CENTER -> LEFT -> RIGHT -> CENTER
        if (priorityMode == MODE_CENTER)     priorityMode = MODE_LEFT;
        else if (priorityMode == MODE_LEFT)  priorityMode = MODE_RIGHT;
        else                                 priorityMode = MODE_CENTER;

        showModeBanner    = true;
        modeBannerStartMs = millis();
        writeLEDs(getModeLedPattern());

        if (DEBUG_SERIAL) {
          Serial.print(">> Priority Mode: ");
          if (priorityMode == MODE_CENTER)     Serial.println("CENTER");
          else if (priorityMode == MODE_LEFT)  Serial.println("LEFT");
          else                                 Serial.println("RIGHT");
        }
      }
    }
  }

  // --- BTN2: Toggle Start / Stop ---
  if (digitalRead(BTN2_PIN) == HIGH) {
    delay(40);
    if (digitalRead(BTN2_PIN) == HIGH) {
      while (digitalRead(BTN2_PIN) == HIGH);

      if (!isRunning) {
        showModeBanner = false;

        // 1-second launch countdown flashing the ACTIVE MODE LEDs 4 times
        byte modeBits = getModeLedPattern();
        for (int i = 0; i < 4; i++) {
          writeLEDs(modeBits);
          delay(125);
          writeLEDs(0x00);
          delay(125);
        }

        integral            = 0.0;
        lastFrontError      = 0.0;
        currentSpeed        = CURVE_SPEED;
        inStraightZone      = false;
        straightStartMs     = 0;
        lastRampMs          = millis();
        lastLeftWingMs      = 0;
        lastRightWingMs     = 0;
        pendingTurn         = 0;
        pivotDir            = 0;
        pivotClearedOldLine = false;
        postJunctionMs      = 0;
        activeCooldownMs    = JUNCTION_COOLDOWN_MS;
        driveState          = STATE_FOLLOW;
        stateStartMs        = millis();
        isRunning           = true;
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

  // Update adaptive floor & line reference ONLY on clean single-line scans (<= 3 sensors)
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
// Two-Pass Scoop-V Cluster Tracker (Mode-Aware Selection)
// =========================
bool computeTrackedFrontCluster(float &errOut) {
  const int *weights = V_POINTING_FORWARD ? WEIGHTS_V_FORWARD : WEIGHTS_V_SCOOP;

  frontClusterCount = 0;
  frontClusterWidth = 0;
  frontMinIdx = FRONT_COUNT;
  frontMaxIdx = -1;

  float clusterErrs[5];
  int   clusterWidths[5];

  int i = 0;
  while (i < FRONT_COUNT && frontClusterCount < 5) {
    if (frontNorm[i] < ACTIVE_THRESH) {
      i++;
      continue;
    }

    int cStart = i;
    int width  = 0;
    long wSum  = 0;
    long sum   = 0;

    while (i < FRONT_COUNT && frontNorm[i] >= ACTIVE_THRESH) {
      if (i < frontMinIdx) frontMinIdx = i;
      if (i > frontMaxIdx) frontMaxIdx = i;
      wSum += (long)frontNorm[i] * weights[i];
      sum  += frontNorm[i];
      width++;
      i++;
    }

    // Include 1 adjacent skirt sensor on each side for smooth interpolation
    if (cStart > 0 && frontNorm[cStart - 1] > 0) {
      wSum += (long)frontNorm[cStart - 1] * weights[cStart - 1];
      sum  += frontNorm[cStart - 1];
    }
    if (i < FRONT_COUNT && frontNorm[i] > 0) {
      wSum += (long)frontNorm[i] * weights[i];
      sum  += frontNorm[i];
    }

    if (sum > 0) {
      clusterErrs[frontClusterCount]   = (float)wSum / (float)sum;
      clusterWidths[frontClusterCount] = width;
      frontClusterCount++;
    }
  }

  if (frontClusterCount == 0) return false;

  int bestIdx = 0;
  if (frontClusterCount > 1) {
    if (priorityMode == MODE_LEFT) {
      // Clusters are scanned left-to-right (0..9) -> index 0 is leftmost branch
      bestIdx = 0;
    } else if (priorityMode == MODE_RIGHT) {
      // Last index is rightmost branch
      bestIdx = frontClusterCount - 1;
    } else {
      // MODE_CENTER: pick cluster closest to center (0.0)
      float bestDist = fabs(clusterErrs[0]);
      for (int c = 1; c < frontClusterCount; c++) {
        float d = fabs(clusterErrs[c]);
        if (d < bestDist) {
          bestDist = d;
          bestIdx  = c;
        }
      }
    }
  }

  errOut            = clusterErrs[bestIdx];
  frontClusterWidth = clusterWidths[bestIdx];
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
// Scoop-V Feature Classifier (X / + Crossing vs. Left/Right 90-Deg Branch)
// =========================
void analyzeVFrontPattern(
  unsigned long now, bool &isCrossing, int &sharpCornerDir,
  bool &farLeftOut, bool &farRightOut
) {
  bool farLeft  = (frontNorm[0] >= ACTIVE_THRESH) || (frontNorm[1] >= ACTIVE_THRESH);
  bool farRight = (frontNorm[8] >= ACTIVE_THRESH) || (frontNorm[9] >= ACTIVE_THRESH);

  farLeftOut  = farLeft;
  farRightOut = farRight;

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

  // Crossing: both wings active/synced, 3+ clusters, or wide hub spanning both halves
  isCrossing = (farLeft && farRight) ||
               (leftWingRecent && rightWingRecent) ||
               (frontClusterCount >= 3) ||
               (frontActiveCount >= 6 && leftHalf >= 2 && rightHalf >= 2);

  sharpCornerDir = 0;
  if (!isCrossing) {
    bool leftCorner  = farLeft  && !farRight && !rightWingRecent &&
                       (leftHalf >= 3 || frontClusterCount == 2);
    bool rightCorner = farRight && !farLeft  && !leftWingRecent  &&
                       (rightHalf >= 3 || frontClusterCount == 2);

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
    targetSpeed = JUNCTION_HOLD_SPEED;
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
// Helpers: Enter Priority Turn / Exit Junction Cleanly
// =========================
void startPriorityTurn(unsigned long now, int dir) {
  pivotDir            = dir;
  pivotClearedOldLine = false;
  pendingTurn         = 0;
  integral            = 0.0;
  inStraightZone      = false;
  currentSpeed        = JUNCTION_HOLD_SPEED;
  stateStartMs        = now;

  if (PRIORITY_ADVANCE_MS > 0) {
    driveState = STATE_PRIORITY_ADVANCE;
    setMotors(JUNCTION_HOLD_SPEED, JUNCTION_HOLD_SPEED);
  } else if (TURN_BRAKE_MS > 0) {
    driveState = STATE_BRAKE_BEFORE_PIVOT;
    setMotors(-BRAKE_PWM, -BRAKE_PWM);
  } else {
    driveState = (pivotDir < 0) ? STATE_PIVOT_LEFT : STATE_PIVOT_RIGHT;
  }
}

void startLineLossPivot(unsigned long now, bool rearCleanLine) {
  if (pendingTurn != 0) {
    pivotDir = pendingTurn;
  } else if (fabs(lastFrontError) >= 3.0) {
    pivotDir = (lastFrontError < 0) ? -1 : 1;
  } else if (priorityMode == MODE_LEFT) {
    pivotDir = -1;
  } else if (priorityMode == MODE_RIGHT) {
    pivotDir = 1;
  } else if (rearCleanLine) {
    pivotDir = (rearError < 0) ? -1 : 1;
  } else {
    pivotDir = (lastFrontError < 0) ? -1 : 1;
  }

  pivotClearedOldLine = true; // Already off the line
  integral            = 0.0;
  inStraightZone      = false;
  currentSpeed        = CURVE_SPEED;
  stateStartMs        = now;

  if (TURN_BRAKE_MS > 0) {
    driveState = STATE_BRAKE_BEFORE_PIVOT;
    setMotors(-BRAKE_PWM, -BRAKE_PWM);
  } else {
    driveState = (pivotDir < 0) ? STATE_PIVOT_LEFT : STATE_PIVOT_RIGHT;
  }
}

void exitJunctionToFollow(unsigned long now, bool longCooldown) {
  driveState          = STATE_FOLLOW;
  lastLeftWingMs      = 0;
  lastRightWingMs     = 0;
  pendingTurn         = 0;
  pivotDir            = 0;
  pivotClearedOldLine = false;
  integral            = 0.0;
  inStraightZone      = false;
  currentSpeed        = CURVE_SPEED;
  postJunctionMs      = (now == 0) ? 1 : now;
  activeCooldownMs    = longCooldown ? PRIORITY_TURN_COOLDOWN_MS : JUNCTION_COOLDOWN_MS;
  lastFrontError      = frontDetected ? frontError : 0.0; // Prevents Kd kick on resume
}

// =========================
// Main Track Controller
// =========================
void runController() {
  unsigned long now = millis();

  bool isCrossing = false;
  bool farLeft    = false;
  bool farRight   = false;
  int sharpCornerDir = 0;
  analyzeVFrontPattern(now, isCrossing, sharpCornerDir, farLeft, farRight);

  bool rearCleanLine    = rearDetected && (rearActiveCount <= 3);
  bool rearMuted        = (postJunctionMs != 0) && (now - postJunctionMs < REAR_MUTE_MS);
  bool junctionCooldown = (postJunctionMs != 0) && (now - postJunctionMs < activeCooldownMs);

  if (pendingTurn != 0 && (now - pendingTurnMs > TURN_ARM_MS)) {
    pendingTurn = 0;
  }

  // --- STATE 1: Short Advance to Junction Center Before Priority Pivot (L/R Modes) ---
  if (driveState == STATE_PRIORITY_ADVANCE) {
    setMotors(JUNCTION_HOLD_SPEED, JUNCTION_HOLD_SPEED);

    bool advanceDone = (now - stateStartMs >= PRIORITY_ADVANCE_MS) ||
                       (!frontDetected && (now - stateStartMs >= 20));
    if (advanceDone) {
      stateStartMs = now;
      if (TURN_BRAKE_MS > 0) {
        driveState = STATE_BRAKE_BEFORE_PIVOT;
        setMotors(-BRAKE_PWM, -BRAKE_PWM);
      } else {
        driveState = (pivotDir < 0) ? STATE_PIVOT_LEFT : STATE_PIVOT_RIGHT;
      }
    }
    return;
  }

  // --- STATE 2: Junction Hold (Dead Straight While Classifying Crossing vs 90-Deg) ---
  if (driveState == STATE_JUNCTION_HOLD) {
    setMotors(JUNCTION_HOLD_SPEED, JUNCTION_HOLD_SPEED);

    if (sharpCornerDir != 0 && pendingTurn == 0) {
      pendingTurn   = sharpCornerDir;
      pendingTurnMs = now;
    }

    // Priority mode override if a crossing or preferred branch appears during hold
    if (priorityMode == MODE_LEFT && (isCrossing || sharpCornerDir == -1)) {
      startPriorityTurn(now, -1);
      return;
    }
    if (priorityMode == MODE_RIGHT && (isCrossing || sharpCornerDir == 1)) {
      startPriorityTurn(now, 1);
      return;
    }

    // Center mode: opposite wing triggered -> Confirmed X / + Crossing
    if (isCrossing) {
      driveState     = STATE_CROSSING;
      stateStartMs   = now;
      pendingTurn    = 0;
      integral       = 0.0;
      currentSpeed   = CROSSING_SPEED;
      setMotors(CROSSING_SPEED, CROSSING_SPEED);
      return;
    }

    // Straight line ended ahead -> Confirmed 90-degree corner
    if (!frontDetected) {
      startLineLossPivot(now, rearCleanLine);
      return;
    }

    // Non-priority side branch cleared while straight line remained -> Continue straight
    bool minHoldElapsed = (now - stateStartMs >= JUNCTION_MIN_HOLD_MS);
    bool cleanStraight  = minHoldElapsed &&
                          !farLeft && !farRight &&
                          (frontClusterCount == 1) &&
                          (frontActiveCount >= 1 && frontActiveCount <= 3) &&
                          (fabs(frontError) <= 18.0);
    bool holdTimedOut   = (now - stateStartMs >= JUNCTION_MAX_HOLD_MS);

    if (cleanStraight || holdTimedOut) {
      exitJunctionToFollow(now, false);
    }
    return;
  }

  // --- STATE 3: Confirmed X / + Crossing (Center Mode: Dead Straight) ---
  if (driveState == STATE_CROSSING) {
    setMotors(CROSSING_SPEED, CROSSING_SPEED);

    bool minElapsed = (now - stateStartMs >= CROSSING_MIN_MS);
    bool cleanExit  = minElapsed && !isCrossing &&
                      !farLeft && !farRight &&
                      (frontClusterCount == 1) &&
                      (frontActiveCount >= 1 && frontActiveCount <= 3);
    bool timedOut   = (now - stateStartMs >= CROSSING_MAX_MS);

    if (cleanExit || timedOut) {
      exitJunctionToFollow(now, false);
    }
    return;
  }

  // --- STATE 4: Brief Active Brake Before Pivoting ---
  if (driveState == STATE_BRAKE_BEFORE_PIVOT) {
    setMotors(-BRAKE_PWM, -BRAKE_PWM);

    if (now - stateStartMs >= TURN_BRAKE_MS) {
      driveState   = (pivotDir < 0) ? STATE_PIVOT_LEFT : STATE_PIVOT_RIGHT;
      stateStartMs = now;
    }
    return;
  }

  // --- STATE 5: Active 90-Degree / Priority Pivot ---
  if (driveState == STATE_PIVOT_LEFT || driveState == STATE_PIVOT_RIGHT) {
    if (driveState == STATE_PIVOT_LEFT) {
      setMotors(-PIVOT_SPEED, PIVOT_SPEED);
    } else {
      setMotors(PIVOT_SPEED, -PIVOT_SPEED);
    }

    bool centerOnLine = (frontNorm[4] >= ACTIVE_THRESH || frontNorm[5] >= ACTIVE_THRESH);
    if (!centerOnLine) {
      pivotClearedOldLine = true; // Confirms nose rotated off the old straight line
    }

    bool minElapsed = (now - stateStartMs >= MIN_PIVOT_MS);
    bool relocked   = minElapsed && centerOnLine &&
                      (pivotClearedOldLine || (now - stateStartMs >= MIN_PIVOT_MS + 90));
    bool timedOut   = (now - stateStartMs >= MAX_PIVOT_MS);

    if (relocked || timedOut) {
      bool useLongCooldown = (priorityMode != MODE_CENTER);
      exitJunctionToFollow(now, useLongCooldown);
    }
    return;
  }

  // --- STATE 6: Normal Dual-Array PID Tracking ---

  if (!junctionCooldown) {
    // Priority A: Left or Right Priority Mode takes preferred branch immediately at junctions/crossings
    if (priorityMode == MODE_LEFT && (isCrossing || sharpCornerDir == -1)) {
      startPriorityTurn(now, -1);
      return;
    }
    if (priorityMode == MODE_RIGHT && (isCrossing || sharpCornerDir == 1)) {
      startPriorityTurn(now, 1);
      return;
    }

    // Priority B (Center Mode): Confirmed X / + Crossing -> Lock dead straight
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

    // Priority C: Non-priority side branch or wide blob -> Hold straight to classify without Kd snap
    bool multiCluster = (frontClusterCount >= 2);
    bool wideWingBlob = (frontActiveCount >= 5) || (frontClusterWidth >= 4 && (farLeft || farRight));
    bool suddenJump   = (frontActiveCount >= 4) && (fabs(frontError - lastFrontError) > 10.0);

    if (multiCluster || wideWingBlob || suddenJump) {
      driveState     = STATE_JUNCTION_HOLD;
      stateStartMs   = now;
      integral       = 0.0;
      inStraightZone = false;
      currentSpeed   = JUNCTION_HOLD_SPEED;

      if (sharpCornerDir != 0) {
        pendingTurn   = sharpCornerDir;
        pendingTurnMs = now;
      } else if (farLeft && !farRight) {
        pendingTurn   = -1;
        pendingTurnMs = now;
      } else if (farRight && !farLeft) {
        pendingTurn   = 1;
        pendingTurnMs = now;
      }

      setMotors(JUNCTION_HOLD_SPEED, JUNCTION_HOLD_SPEED);
      return;
    }
  }

  // Priority D: Front ran off the line -> Brake, then Pivot
  if (!frontDetected) {
    startLineLossPivot(now, rearCleanLine);
    return;
  }

  // Normal Scoop-V Front + Gated Flat-Rear PID
  int dynamicBase = computeDynamicSpeed(rearCleanLine, pendingTurn != 0);

  integral = constrain(integral + frontError, -I_LIMIT, I_LIMIT);
  float derivative = frontError - lastFrontError;

  bool allowRearHeading = rearCleanLine &&
                          !rearMuted &&
                          (frontClusterCount == 1) &&
                          (pendingTurn == 0) &&
                          (fabs(frontError) <= 14.0);
  float headingError = allowRearHeading ? (frontError - rearError) : 0.0;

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
// Shift Register LED Visualizers
// =========================
void displayRearViewLEDs() {
  byte ledBits = 0b10000001; // Outer frame LEDs ON = Rear View
  for (int i = 0; i < REAR_COUNT; i++) {
    if (rearNorm[i] >= ACTIVE_THRESH) {
      ledBits |= (1 << (i + 1)); // Maps ch 10..15 -> LEDs 1..6
    }
  }
  writeLEDs(ledBits);
}

void updateStatusLEDs() {
  // Show pulsing mode confirmation banner for 0.9s after a BTN1 mode switch
  if (!isRunning && showModeBanner) {
    if (millis() - modeBannerStartMs < MODE_BANNER_TIME_MS) {
      bool onPhase = ((millis() - modeBannerStartMs) / 110) % 2 == 0;
      writeLEDs(onPhase ? getModeLedPattern() : 0x00);
      return;
    } else {
      showModeBanner = false;
    }
  }

  // Normal view: live Front 10 sensors mapped to LEDs 0..7
  byte ledBits = 0;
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

  char modeChar = (priorityMode == MODE_LEFT) ? 'L' : ((priorityMode == MODE_RIGHT) ? 'R' : 'C');
  Serial.print("M:");     Serial.print(modeChar);
  Serial.print(" St:");   Serial.print((int)driveState);
  Serial.print(" Cl:");   Serial.print(frontClusterCount);
  Serial.print(" F[n:");  Serial.print(frontActiveCount);
  Serial.print(" e:");    Serial.print(frontDetected ? frontError : 99.9, 1);
  Serial.print("] R[n:"); Serial.print(rearActiveCount);
  Serial.print(" e:");    Serial.print(rearDetected ? rearError : 99.9, 1);
  Serial.print("] Pnd:"); Serial.println(pendingTurn);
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