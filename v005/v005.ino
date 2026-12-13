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
  MODE_CENTER = 0, // Straight priority at '+' & forks; turns at dead-end 'T'
  MODE_LEFT   = 1, // Left-hand priority (Left -> Straight -> Right)
  MODE_RIGHT  = 2  // Right-hand priority (Right -> Straight -> Left)
};

// Direction to turn when hitting a dead-end 'T' while in MODE_CENTER (-1 = Left, +1 = Right)
const int CENTER_MODE_T_DIR = -1;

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
// Dynamic Speed & Junction Speeds
// =========================
int STRAIGHT_SPEED      = 190;  // Max PWM on confirmed straightaways
int CRUISE_SPEED        = 145;  // PWM on gentle curves & curve exits
int CURVE_SPEED         = 120;  // Min PWM on tight circular loops
int JUNCTION_SCAN_SPEED = 115;  // Slow dead-straight creep to classify T vs + vs 90-deg
int PIVOT_SPEED         = 155;  // Controlled spin speed so sensors 4-5 don't skip the 90-deg branch
int BRAKE_PWM           = 120;  // Brief reverse pulse to kill forward momentum before pivoting
int SETTLE_BRAKE_PWM    = 120;  // Brief counter-spin pulse to stop rotational overshoot on re-lock
int MAX_MOTOR_PWM       = 255;
int MIN_MOTOR_PWM       = -180; // Extra inner-wheel braking for tight 270-deg loops

const float STRAIGHT_ERR_THRESH  = 6.0;
const float REAR_STRAIGHT_THRESH = 6.0;
const float TIGHT_CURVE_ERR      = 26.0;
const unsigned long STRAIGHT_CONFIRM_MS = 160;

// Asymmetric speed ramping (every 10 ms)
const unsigned long RAMP_INTERVAL_MS = 10;
const int ACCEL_STEP = 3;
const int DECEL_STEP = 18;

// Unified T / + / 90-Degree Classifier & Pivot Timing
const unsigned long WING_SYNC_MS             = 200; // Pairs angled '+' / 'X' / 'T' wing hits
const unsigned long SCAN_MIN_MS              = 65;  // Min transit time before declaring clean '+' straight exit
const unsigned long SCAN_MAX_MS              = 300; // Max time in junction scan before forcing decision
const unsigned long WHITE_CONFIRM_MS         = 22;  // Continuous all-white confirms 'T' or 90-deg (no straight)
const unsigned long TURN_BRAKE_MS            = 35;  // Reverse pulse before pivoting (0-60 ms)
const unsigned long MIN_PIVOT_MS             = 50;  // Short blind window (~25 deg) so 90-deg branch is never skipped
const unsigned long PIVOT_FORCE_CLEAR_MS     = 240; // Fallback if center never saw white during '+' pivot
const unsigned long MAX_PIVOT_MS             = 650; // Safety timeout to prevent endless spinning
const unsigned long PIVOT_SETTLE_MS          = 20;  // Counter-spin brake duration after locking onto 4-5
const unsigned long POST_CROSSING_COOLDOWN_MS = 140; // Ignore trailing edges after going straight across '+' / 'X'
const unsigned long POST_PIVOT_COOLDOWN_MS   = 340; // Ignore intersection hub after completing a 90-deg pivot
const unsigned long REAR_MUTE_MS             = 320; // Mute rear Kh while rear 6 sensors roll over junction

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
  STATE_JUNCTION_SCAN,
  STATE_BRAKE_BEFORE_PIVOT,
  STATE_PIVOT_LEFT,
  STATE_PIVOT_RIGHT,
  STATE_PIVOT_SETTLE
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
unsigned long activeCooldownMs = POST_CROSSING_COOLDOWN_MS;

unsigned long lastLeftWingMs   = 0;
unsigned long lastRightWingMs  = 0;
unsigned long whiteLostStartMs = 0;

bool seenLeftBranch      = false;
bool seenRightBranch     = false;
int  pivotDir            = 0;     // -1 = Left, +1 = Right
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

  // Flash default priority mode (CENTER = middle 2 LEDs)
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

  // Two-pass cluster tracker using active Priority Mode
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
  if (!isRunning && digitalRead(BTN1_PIN) == HIGH) {
    delay(35);
    if (digitalRead(BTN1_PIN) == HIGH) {
      unsigned long pressStart = millis();
      bool enteredRearView = false;

      while (digitalRead(BTN1_PIN) == HIGH) {
        if (millis() - pressStart >= BTN1_LONG_HOLD_MS) {
          enteredRearView = true;
          showModeBanner  = false;

          rearActiveCount = readArrayAdaptive(
            REAR_START_CH, REAR_COUNT, REVERSE_REAR, REAR_MIN_CONTRAST,
            rearTracker, rearNorm, rearPeakIdx, lastRearContrast
          );
          displayRearViewLEDs();
          delay(25);
        }
      }

      if (!enteredRearView) {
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

  if (digitalRead(BTN2_PIN) == HIGH) {
    delay(40);
    if (digitalRead(BTN2_PIN) == HIGH) {
      while (digitalRead(BTN2_PIN) == HIGH);

      if (!isRunning) {
        showModeBanner = false;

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
        whiteLostStartMs    = 0;
        seenLeftBranch      = false;
        seenRightBranch     = false;
        pivotDir            = 0;
        pivotClearedOldLine = false;
        postJunctionMs      = 0;
        activeCooldownMs    = POST_CROSSING_COOLDOWN_MS;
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
// Two-Pass Scoop-V Cluster Tracker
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
    // During post-pivot cooldown or junction states, always prefer center so trailing wing can't yank bot
    bool forceCenter = (driveState != STATE_FOLLOW) ||
                       ((postJunctionMs != 0) && (millis() - postJunctionMs < activeCooldownMs));

    if (!forceCenter && priorityMode == MODE_LEFT) {
      bestIdx = 0;
    } else if (!forceCenter && priorityMode == MODE_RIGHT) {
      bestIdx = frontClusterCount - 1;
    } else {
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
// Scoop-V Pattern Analyzer (Separates Smooth Curves from T / + / 90-Deg)
// =========================
void analyzeVFrontPattern(
  unsigned long now,
  bool &farLeftOut, bool &farRightOut,
  bool &leftBranchOut, bool &rightBranchOut,
  bool &bothWingsOut
) {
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

  bool centerNear = (frontNorm[3] >= ACTIVE_THRESH) || (frontNorm[4] >= ACTIVE_THRESH) ||
                    (frontNorm[5] >= ACTIVE_THRESH) || (frontNorm[6] >= ACTIVE_THRESH);

  farLeftOut  = farLeft;
  farRightOut = farRight;

  bothWingsOut = (farLeft && farRight) ||
                 (leftWingRecent && rightWingRecent) ||
                 (frontClusterCount >= 3) ||
                 (frontActiveCount >= 6 && leftHalf >= 2 && rightHalf >= 2);

  // Requires center presence OR a split (2+ clusters) so smooth tight loops don't false-trigger scan
  leftBranchOut  = farLeft  && ((leftHalf  >= 3 && centerNear) || frontClusterCount >= 2);
  rightBranchOut = farRight && ((rightHalf >= 3 && centerNear) || frontClusterCount >= 2);
}

// =========================
// Dynamic Speed Calculation
// =========================
int computeDynamicSpeed(bool rearCleanLine) {
  unsigned long now = millis();
  float absFront = fabs(frontError);

  bool frontStraight = (absFront <= STRAIGHT_ERR_THRESH) && (frontClusterCount == 1);
  bool rearStraight  = (!rearCleanLine) || (fabs(rearError) <= REAR_STRAIGHT_THRESH);

  int targetSpeed;

  if (frontStraight && rearStraight) {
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
// State Transition Helpers
// =========================
void beginBrakeAndPivot(unsigned long now, int dir, bool alreadyClearedOldLine) {
  pivotDir            = dir;
  pivotClearedOldLine = alreadyClearedOldLine;
  seenLeftBranch      = false;
  seenRightBranch     = false;
  whiteLostStartMs    = 0;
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

void startLineLossPivot(unsigned long now, bool rearCleanLine) {
  int dir;
  if (fabs(lastFrontError) >= 3.0) {
    dir = (lastFrontError < 0) ? -1 : 1;
  } else if (priorityMode == MODE_LEFT) {
    dir = -1;
  } else if (priorityMode == MODE_RIGHT) {
    dir = 1;
  } else if (rearCleanLine) {
    dir = (rearError < 0) ? -1 : 1;
  } else {
    dir = CENTER_MODE_T_DIR;
  }

  beginBrakeAndPivot(now, dir, true);
}

void exitJunctionToFollow(unsigned long now, unsigned long cooldownMs) {
  driveState          = STATE_FOLLOW;
  lastLeftWingMs      = 0;
  lastRightWingMs     = 0;
  whiteLostStartMs    = 0;
  seenLeftBranch      = false;
  seenRightBranch     = false;
  pivotDir            = 0;
  pivotClearedOldLine = false;
  integral            = 0.0;
  inStraightZone      = false;
  currentSpeed        = CURVE_SPEED;
  postJunctionMs      = (now == 0) ? 1 : now;
  activeCooldownMs    = cooldownMs;
  lastFrontError      = frontDetected ? frontError : 0.0; // Prevents Kd kick on resume
}

// =========================
// Unified Decision Table Once Junction Scan Finishes
// =========================
void decideJunctionAction(unsigned long now, bool hasStraight, bool rearCleanLine) {
  // Case 1: '+' or 'X' Crossing (Left + Right + Straight)
  if (seenLeftBranch && seenRightBranch && hasStraight) {
    if (priorityMode == MODE_LEFT) {
      beginBrakeAndPivot(now, -1, false); // Starts on straight exit -> must clear it before locking Left
    } else if (priorityMode == MODE_RIGHT) {
      beginBrakeAndPivot(now, 1, false);
    } else {
      exitJunctionToFollow(now, POST_CROSSING_COOLDOWN_MS);
    }
    return;
  }

  // Case 2: 'T' Junction (Left + Right, NO Straight ahead)
  if (seenLeftBranch && seenRightBranch && !hasStraight) {
    int dir = CENTER_MODE_T_DIR;
    if (priorityMode == MODE_LEFT)       dir = -1;
    else if (priorityMode == MODE_RIGHT) dir = 1;
    beginBrakeAndPivot(now, dir, true); // Already on white past the T crossbar
    return;
  }

  // Case 3: Left side-branch + Straight ('-|')
  if (seenLeftBranch && !seenRightBranch && hasStraight) {
    if (priorityMode == MODE_LEFT) {
      beginBrakeAndPivot(now, -1, false);
    } else {
      exitJunctionToFollow(now, POST_CROSSING_COOLDOWN_MS);
    }
    return;
  }

  // Case 4: Right side-branch + Straight ('|-')
  if (!seenLeftBranch && seenRightBranch && hasStraight) {
    if (priorityMode == MODE_RIGHT) {
      beginBrakeAndPivot(now, 1, false);
    } else {
      exitJunctionToFollow(now, POST_CROSSING_COOLDOWN_MS);
    }
    return;
  }

  // Case 5: 90-Degree Left Corner (Left only, NO Straight)
  if (seenLeftBranch && !hasStraight) {
    beginBrakeAndPivot(now, -1, true);
    return;
  }

  // Case 6: 90-Degree Right Corner (Right only, NO Straight)
  if (seenRightBranch && !hasStraight) {
    beginBrakeAndPivot(now, 1, true);
    return;
  }

  // Fallback
  if (hasStraight) {
    exitJunctionToFollow(now, POST_CROSSING_COOLDOWN_MS);
  } else {
    startLineLossPivot(now, rearCleanLine);
  }
}

// =========================
// Main Track Controller
// =========================
void runController() {
  unsigned long now = millis();

  bool farLeft = false, farRight = false;
  bool leftBranch = false, rightBranch = false;
  bool bothWings = false;
  analyzeVFrontPattern(now, farLeft, farRight, leftBranch, rightBranch, bothWings);

  bool rearCleanLine    = rearDetected && (rearActiveCount <= 3);
  bool rearMuted        = (postJunctionMs != 0) && (now - postJunctionMs < REAR_MUTE_MS);
  bool junctionCooldown = (postJunctionMs != 0) && (now - postJunctionMs < activeCooldownMs);

  // --- STATE 1: Dead-Straight Junction Scan (Separates '+' from 'T' and 90-Deg) ---
  if (driveState == STATE_JUNCTION_SCAN) {
    setMotors(JUNCTION_SCAN_SPEED, JUNCTION_SCAN_SPEED);

    // Latch any left/right branch seen while creeping across the crossbar
    if (farLeft || leftBranch)   seenLeftBranch  = true;
    if (farRight || rightBranch) seenRightBranch = true;
    if (bothWings) {
      seenLeftBranch  = true;
      seenRightBranch = true;
    }

    // Track continuous all-white past the crossbar (confirms 'T' or 90-deg dead-end)
    if (!frontDetected) {
      if (whiteLostStartMs == 0) whiteLostStartMs = now;
    } else {
      whiteLostStartMs = 0;
    }

    unsigned long elapsed = now - stateStartMs;

    bool allWhiteConfirmed = (whiteLostStartMs != 0) &&
                             (now - whiteLostStartMs >= WHITE_CONFIRM_MS) &&
                             (elapsed >= 25);

    bool cleanStraightExit = (elapsed >= SCAN_MIN_MS) &&
                             frontDetected &&
                             !farLeft && !farRight &&
                             (frontClusterCount == 1) &&
                             (frontActiveCount >= 1 && frontActiveCount <= 3);

    bool scanTimedOut = (elapsed >= SCAN_MAX_MS);

    if (allWhiteConfirmed) {
      decideJunctionAction(now, false, rearCleanLine);
      return;
    }
    if (cleanStraightExit) {
      decideJunctionAction(now, true, rearCleanLine);
      return;
    }
    if (scanTimedOut) {
      decideJunctionAction(now, frontDetected, rearCleanLine);
      return;
    }
    return;
  }

  // --- STATE 2: Brief Reverse Brake Before Pivoting ---
  if (driveState == STATE_BRAKE_BEFORE_PIVOT) {
    setMotors(-BRAKE_PWM, -BRAKE_PWM);

    if (now - stateStartMs >= TURN_BRAKE_MS) {
      driveState   = (pivotDir < 0) ? STATE_PIVOT_LEFT : STATE_PIVOT_RIGHT;
      stateStartMs = now;
    }
    return;
  }

  // --- STATE 3: Controlled 90-Degree Pivot (Prevents Skipping Past 90-Deg to 180-Deg) ---
  if (driveState == STATE_PIVOT_LEFT || driveState == STATE_PIVOT_RIGHT) {
    if (driveState == STATE_PIVOT_LEFT) {
      setMotors(-PIVOT_SPEED, PIVOT_SPEED);
    } else {
      setMotors(PIVOT_SPEED, -PIVOT_SPEED);
    }

    bool centerOnLine = (frontNorm[4] >= ACTIVE_THRESH || frontNorm[5] >= ACTIVE_THRESH);
    if (!centerOnLine) {
      pivotClearedOldLine = true; // Confirms center sensors left the old straight line into white
    }

    unsigned long elapsed = now - stateStartMs;
    bool minElapsed = (elapsed >= MIN_PIVOT_MS);
    bool relocked   = minElapsed && centerOnLine &&
                      (pivotClearedOldLine || (elapsed >= PIVOT_FORCE_CLEAR_MS));
    bool timedOut   = (elapsed >= MAX_PIVOT_MS);

    if (relocked) {
      if (PIVOT_SETTLE_MS > 0) {
        driveState   = STATE_PIVOT_SETTLE;
        stateStartMs = now;
        // Apply brief counter-spin brake so momentum stops cleanly on the new branch
        if (pivotDir < 0) setMotors(SETTLE_BRAKE_PWM, -SETTLE_BRAKE_PWM);
        else              setMotors(-SETTLE_BRAKE_PWM, SETTLE_BRAKE_PWM);
      } else {
        exitJunctionToFollow(now, POST_PIVOT_COOLDOWN_MS);
      }
      return;
    }

    if (timedOut) {
      exitJunctionToFollow(now, POST_PIVOT_COOLDOWN_MS);
      return;
    }
    return;
  }

  // --- STATE 4: Brief Counter-Spin Brake After Locking onto New Branch ---
  if (driveState == STATE_PIVOT_SETTLE) {
    if (pivotDir < 0) setMotors(SETTLE_BRAKE_PWM, -SETTLE_BRAKE_PWM);
    else              setMotors(-SETTLE_BRAKE_PWM, SETTLE_BRAKE_PWM);

    if (now - stateStartMs >= PIVOT_SETTLE_MS) {
      exitJunctionToFollow(now, POST_PIVOT_COOLDOWN_MS);
    }
    return;
  }

  // --- STATE 5: Normal Dual-Array PID Tracking ---

  // Priority A: Enter Unified Junction Scan on any '+' / 'X' / 'T' / 90-deg signature
  bool wideHubHit = (frontActiveCount >= 5) || (frontClusterCount >= 2);
  if (!junctionCooldown && (bothWings || leftBranch || rightBranch || wideHubHit)) {
    driveState       = STATE_JUNCTION_SCAN;
    stateStartMs     = now;
    whiteLostStartMs = 0;
    seenLeftBranch   = farLeft  || leftBranch  || bothWings;
    seenRightBranch  = farRight || rightBranch || bothWings;
    integral         = 0.0;
    inStraightZone   = false;
    currentSpeed     = JUNCTION_SCAN_SPEED;
    setMotors(JUNCTION_SCAN_SPEED, JUNCTION_SCAN_SPEED);
    return;
  }

  // Priority B: Unexpected line loss -> Brake & recover
  if (!frontDetected) {
    startLineLossPivot(now, rearCleanLine);
    return;
  }

  // Normal Scoop-V Front + Gated Flat-Rear PID
  int dynamicBase = computeDynamicSpeed(rearCleanLine);

  integral = constrain(integral + frontError, -I_LIMIT, I_LIMIT);
  float derivative = frontError - lastFrontError;

  bool allowRearHeading = rearCleanLine &&
                          !rearMuted &&
                          (frontClusterCount == 1) &&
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
  if (!isRunning && showModeBanner) {
    if (millis() - modeBannerStartMs < MODE_BANNER_TIME_MS) {
      bool onPhase = ((millis() - modeBannerStartMs) / 110) % 2 == 0;
      writeLEDs(onPhase ? getModeLedPattern() : 0x00);
      return;
    } else {
      showModeBanner = false;
    }
  }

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
  Serial.print(" LR:");   Serial.print(seenLeftBranch ? 1 : 0);
  Serial.print(seenRightBranch ? 1 : 0);
  Serial.print(" Cl:");   Serial.print(frontClusterCount);
  Serial.print(" F[n:");  Serial.print(frontActiveCount);
  Serial.print(" e:");    Serial.print(frontDetected ? frontError : 99.9, 1);
  Serial.print("] R[n:"); Serial.print(rearActiveCount);
  Serial.print(" e:");    Serial.println(rearDetected ? rearError : 99.9, 1);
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