// =========================
// Pin Definitions (Matched to your configuration)
// =========================
#define BTN1_PIN  2  // External 10k pull-down: Short press = Cycle Mode | Long hold (0.5s) = Rear View
#define BTN2_PIN  3  // External 10k pull-down: Start / Stop Run

#define DATA_PIN  11 // 74HC595 DS   (Uno/Nano PB3)
#define LATCH_PIN 12 // 74HC595 STCP (Uno/Nano PB4)
#define CLOCK_PIN 13 // 74HC595 SHCP (Uno/Nano PB5)

// Motor Driver Pins (Verified Physical Mapping - L298N)
// RIGHT Motor -> ENA (5), IN1 (A1/PC1), IN2 (A2/PC2) | Forward: IN1 HIGH, IN2 LOW
// LEFT  Motor -> ENB (6), IN3 (A3/PC3), IN4 (A4/PC4) | Forward: IN3 LOW,  IN4 HIGH
#define ENA 5
#define ENB 6
#define IN1 A1
#define IN2 A2
#define IN3 A3
#define IN4 A4

#define MUX_S0  7    // Uno/Nano PD7
#define MUX_S1  8    // Uno/Nano PB0
#define MUX_S2  9    // Uno/Nano PB1
#define MUX_S3  10   // Uno/Nano PB2
#define MUX_SIG A0   // Uno/Nano PC0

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
// Polarity, Orientation & UI Config
// =========================
#define LINE_IS_HIGHER_READING true   // Flip to false if black line reads LOWER than white floor
#define REVERSE_FRONT          false  // Flip to true if front 0-9 is wired right-to-left
#define REVERSE_REAR           false  // Flip to true if rear 10-15 is wired right-to-left (VERIFY with BTN1 hold!)
#define ALLOW_REAR_TILT_REFINE true   // Upgrades tilted -|/|- into + when rear confirms r0+r5 (never overrides L)
#define DEBUG_SERIAL           false  // Set true for 115200 baud bench relay diagnostics

bool SHOW_RUNTIME_LINE_LEDS = false;   // Set false to turn OFF line-detection LEDs while running

// =========================
// Deterministic Control Loop Timing
// =========================
const unsigned long CONTROL_PERIOD_US = 1000UL; // Locked 1000 Hz (1.0 ms) control cadence
const uint8_t MUX_SETTLE_US           = 10;     // Raise to 15 if you see channel crosstalk

// =========================
// Core Enums & Relay Packet (Declared First for Arduino Prototyping)
// =========================
enum PriorityMode : uint8_t {
  MODE_CENTER = 0, // Straight at '+'; turns on 'L', 'T', and (when CENTER_TAKES_SIDE_T=true) '-|' & '|-'
  MODE_LEFT   = 1, // Left-hand priority (Left -> Straight -> Right)
  MODE_RIGHT  = 2  // Right-hand priority (Right -> Straight -> Left)
};

enum JunctionShape : uint8_t {
  SHAPE_NONE = 0,
  SHAPE_T,            // T  (Left + Right, no Straight)
  SHAPE_L_LEFT,       // L  (Left only, no Straight)
  SHAPE_L_RIGHT,      // L  (Right only, no Straight)
  SHAPE_SIDE_T_LEFT,  // -| (Left + Straight)
  SHAPE_SIDE_T_RIGHT, // |- (Right + Straight)
  SHAPE_PLUS          // +  (Left + Right + Straight)
};

enum DriveState : uint8_t {
  STATE_FOLLOW = 0,
  STATE_START_BOX,          // Move straight forward out of starting black box onto line
  STATE_FRONT_SCAN,         // Front 10 sensors sweep & wait for dead-end OR rear-confirmed straight
  STATE_RELAY_WAIT_REAR,    // Front relayed dead-end/shape; crawl until rear 6 sensors reach bar
  STATE_REAR_OVERSHOOT,     // Rear 6 sensors slightly overshoot relayed bar, then execute turn
  STATE_BRAKE_BEFORE_PIVOT,
  STATE_PIVOT_LEFT,
  STATE_PIVOT_RIGHT,
  STATE_PIVOT_SETTLE,
  STATE_RECOVER_LEFT,
  STATE_RECOVER_RIGHT,
  STATE_END_BRAKE           // Active short-brake stop on ending black box
};

struct JunctionRelay {
  bool active;
  JunctionShape shape;
  int8_t actionDir;        // -1 = Left, 0 = Straight, +1 = Right
  bool fromStraight;       // true for +, -|, |- (guards against relocking onto straight stem)
  unsigned long relayedMs;
};

struct ArrayTracker {
  bool envInit;
  int16_t envBg;
  int16_t envLine;
  unsigned long lastEmaMs;
  bool chBgInit[FRONT_COUNT];
  bool chPeakInit[FRONT_COUNT];
  int16_t chBg[FRONT_COUNT];
  int16_t chPeak[FRONT_COUNT];
  int16_t chNoiseCut[FRONT_COUNT];
  uint16_t chScale[FRONT_COUNT];
};

// Direction to turn when hitting a symmetric dead-end 'T' in MODE_CENTER (-1 = Left, +1 = Right)
const int8_t CENTER_MODE_T_DIR = -1;
const bool CENTER_TAKES_SIDE_T = true; // true = MODE_CENTER turns on -| and |- (set false to go straight on -| / |-)

// =========================
// Sensor Weight Tables (Softened Center for Zero Straight Wobble)
// =========================
const int8_t WEIGHTS_V_FORWARD[FRONT_COUNT] = {-48, -36, -24, -12, -2, 2, 12, 24, 36, 48};
const int8_t WEIGHTS_V_SCOOP[FRONT_COUNT]   = {-38, -29, -20, -11, -2, 2, 11, 20, 29, 38};
const int8_t REAR_WEIGHTS[REAR_COUNT]       = {-25, -15, -5, 5, 15, 25};

// =========================
// Hybrid Per-Sensor Auto-Thresholding (RAM Only - Zero Mandatory Calibration)
// =========================
const int16_t FRONT_MIN_CONTRAST = 110;
const int16_t REAR_MIN_CONTRAST  = 110;
const uint8_t NOISE_CUT_PERCENT  = 12;
const int16_t ACTIVE_THRESH      = 260;

// =========================
// Smooth Continuous Curve PID (Damped Baseline)
// =========================
float Kp     = 1.85f;  // Was 2.6f: eliminates centerline overshoot
float KpQuad = 0.038f; // Keeps strong steering on outer sensors during tight curves
float Ki     = 0.003f;
float Kd     = 35.0f;  // Balanced damping without amplifying 1 kHz sensor noise
float Kh     = 0.0f;   // Set to 0.0f first; raise to 0.15f only after verifying REVERSE_REAR

const float DERIV_ALPHA    = 0.22f;
const float MAX_DERIV_CORR = 115.0f;
const float I_LIMIT        = 1000.0f;

const int16_t FOLLOW_PWM_SLEW = 14;

// =========================
// Smooth Speed Profile
// =========================
int16_t STRAIGHT_SPEED       = 240; // Baseline speed (raise in +10 steps once wobble is gone)
int16_t CRUISE_SPEED         = 180;
int16_t CURVE_SPEED          = 140;
int16_t JUNCTION_CRAWL_SPEED = 95;
int16_t PIVOT_FAST_SPEED     = 180;
int16_t PIVOT_CATCH_SPEED    = 92;
int16_t RECOVER_FAST_SPEED   = 180;
int16_t RECOVER_CATCH_SPEED  = 90;
int16_t MAX_MOTOR_PWM        = 255;
int16_t CURVE_EXTREME_REV    = -65;

const float STRAIGHT_ERR_THRESH  = 5.5f;
const float REAR_STRAIGHT_THRESH = 6.0f;
const float TIGHT_CURVE_ERR      = 26.0f;
const float INV_CURVE_SPAN       = 1.0f / (TIGHT_CURVE_ERR - STRAIGHT_ERR_THRESH);
const unsigned long STRAIGHT_CONFIRM_MS = 160UL;

const unsigned long RAMP_INTERVAL_MS = 5UL;
const int16_t ACCEL_STEP = 3;
const int16_t DECEL_STEP = 12;

// =========================
// Start & End Black Box Config
// =========================
const int16_t START_BOX_SPEED                 = 140;    // Forward PWM to exit starting black box
const uint8_t START_CLEAN_LINE_MAX            = 4;      // Max active front sensors for clean line detection
const unsigned long START_EXIT_CONFIRM_MS     = 15UL;   // Clean line duration to exit STATE_START_BOX
const unsigned long START_BOX_MAX_MS          = 1500UL; // Safety timeout for exiting start box
const unsigned long POST_START_COOLDOWN_MS    = 120UL;  // Brief junction cooldown right after leaving start box

const uint8_t END_BOX_FRONT_MIN               = 8;      // Front sensors (>= 8 of 10) required for end black box
const uint8_t END_BOX_REAR_MIN                = 5;      // Rear sensors (>= 5 of 6) for fast dual-array box stop
const unsigned long END_BOX_ARM_MS            = 600UL;  // Min run time after start before end box can trigger
const unsigned long END_BOX_BOTH_CONFIRM_MS   = 35UL;   // Confirm time when BOTH front & rear see solid black
const unsigned long END_BOX_FRONT_CONFIRM_MS  = 120UL;  // Confirm time when front alone stays solid black moving forward
const unsigned long END_BOX_BRAKE_MS          = 80UL;   // Active short-brake pulse to stop cleanly on end box

// =========================
// Front-to-Rear Relay & Overshoot Timing (T, L, -|, |-, +)
// =========================
const unsigned long WING_SYNC_MS                = 160UL;
const unsigned long TIP_MEMORY_MS               = 260UL;
const unsigned long ENTRY_BRAKE_MS              = 60UL;  // Stronger brake kills approach momentum into L / -| / |-
const unsigned long FRONT_SCOOP_CLEAR_MS        = 160UL; // Fallback if rear misses bar before straight check
const unsigned long FRONT_STRAIGHT_CONFIRM_MS   = 25UL;  // Straight check AFTER rear hits bar (Scoop-V fully past)
const unsigned long FRONT_WHITE_CONFIRM_MS      = 20UL;  // Continuous all-white on front confirms dead-end L or T
const unsigned long FRONT_SCAN_MAX_MS           = 240UL;
const unsigned long RELAY_WAIT_REAR_TIMEOUT_MS  = 300UL;
const unsigned long REAR_OVERSHOOT_MIN_MS       = 32UL;  // Overshoot on straight-stem junctions (-|, |-, +)
const unsigned long REAR_POST_CLEAR_MS          = 20UL;
const unsigned long REAR_OVERSHOOT_MAX_MS       = 75UL;
const unsigned long DEADEND_OVERSHOOT_MIN_MS    = 5UL;   // Compact overshoot on dead-end L / T
const unsigned long DEADEND_POST_CLEAR_MS       = 5UL;
const unsigned long DEADEND_OVERSHOOT_MAX_MS    = 15UL;
const unsigned long REAR_LOST_CONFIRM_MS        = 18UL;
const unsigned long REAR_CLEAR_CONFIRM_MS       = 22UL;
const unsigned long REAR_PASSTHROUGH_TIMEOUT_MS = 320UL;
const unsigned long LINE_LOSS_DEBOUNCE_MS       = 5UL;
const unsigned long RECOVER_ENTRY_BRAKE_MS      = 22UL;
const unsigned long TURN_BRAKE_MS               = 28UL;
const unsigned long MIN_PIVOT_DEADEND_MS        = 450UL; // Short min pivot so dead-end L never whips past 90° leg
const unsigned long MIN_PIVOT_STRAIGHT_MS       = 105UL; // Skips continuing straight stem on -| / |- / +
const unsigned long PIVOT_STRAIGHT_CLEAR_MS     = 55UL;
const unsigned long PIVOT_WHITE_CONFIRM_MS      = 16UL;
const unsigned long PIVOT_FORCE_CLEAR_MS        = 190UL;
const unsigned long MAX_PIVOT_MS                = 500UL;
const unsigned long PIVOT_SETTLE_MS             = 24UL;
const unsigned long POST_CROSSING_COOLDOWN_MS   = 110UL;
const unsigned long POST_PIVOT_COOLDOWN_MS      = 140UL;
const unsigned long POST_RECOVER_COOLDOWN_MS    = 100UL;
const unsigned long REAR_MUTE_MS                = 240UL;

const uint16_t MIN_FRONT_BRANCH_TICKS = 2;

const unsigned long BTN1_LONG_HOLD_MS   = 500UL;
const unsigned long MODE_BANNER_TIME_MS = 900UL;

const uint8_t FRONT_TO_LED[FRONT_COUNT] = {0, 0, 1, 2, 3, 4, 5, 6, 7, 7};

// =========================
// Global State & Relay Storage
// =========================
ArrayTracker frontTracker;
ArrayTracker rearTracker;
JunctionRelay relayPacket = {false, SHAPE_NONE, 0, false, 0};

PriorityMode priorityMode = MODE_CENTER;
unsigned long modeBannerStartMs = 0;
bool showModeBanner   = false;
bool finishedOnEndBox = false;

int16_t frontNorm[FRONT_COUNT];
int16_t rearNorm[REAR_COUNT];

uint8_t frontActiveCount  = 0;
uint8_t frontClusterCount = 0;
uint8_t frontClusterWidth = 0;

uint8_t rearActiveCount   = 0;
uint8_t rearPeakIdx       = 2;
int16_t lastFrontContrast = 0;
int16_t lastRearContrast  = 0;

bool frontDetected = false;
bool rearDetected  = false;

float frontError     = 0.0f;
float rearError      = 0.0f;
float lastFrontError = 0.0f;
float prevFrontErr1  = 0.0f;
float prevFrontErr2  = 0.0f;
float filteredDeriv  = 0.0f;
float integral       = 0.0f;

DriveState driveState = STATE_FOLLOW;
unsigned long stateStartMs          = 0;
unsigned long runStartMs            = 0;
unsigned long startCleanLineMs      = 0;
unsigned long endBoxBothStartMs     = 0;
unsigned long endBoxFrontStartMs    = 0;
unsigned long postJunctionMs        = 0;
unsigned long activeCooldownMs      = POST_CROSSING_COOLDOWN_MS;

unsigned long lastLeftWingMs        = 0;
unsigned long lastRightWingMs       = 0;
unsigned long lastTipLeftMs         = 0;
unsigned long lastTipRightMs        = 0;
unsigned long frontCleanStartMs     = 0;
unsigned long frontWhiteStartMs     = 0;
unsigned long lastRearBarActiveMs   = 0;
unsigned long rearLostStartMs       = 0;
unsigned long lineLossStartMs       = 0;
unsigned long pivotWhiteStartMs     = 0;
unsigned long rearClearStartMs      = 0;
unsigned long rearPassStartMs       = 0;

bool rearClearRequired     = false;
bool rearPassThroughActive = false;
bool scanNeedEntryBrake    = false;
bool recoverNeedBrake      = false;
bool pivotOffStraight      = false;

// Scoop-V outer-tip & rear-bar arrival latches during STATE_FRONT_SCAN
bool frontSawLeftTip       = false;
bool frontSawRightTip      = false;
bool rearArrivedInScan     = false;
unsigned long rearArrivedMs = 0;

// Rear tilt-refinement latches during STATE_REAR_OVERSHOOT
bool rearOvershootSawR0    = false;
bool rearOvershootSawR5    = false;
uint16_t rearOvershootL    = 0;
uint16_t rearOvershootR    = 0;

uint16_t frontScanLeftTicks  = 0;
uint16_t frontScanRightTicks = 0;

int8_t pivotDir          = 0;
bool pivotClearedOldLine = false;
bool pivotApproaching    = false;

bool isRunning = false;
int16_t currentSpeed = CURVE_SPEED;
bool inStraightZone = false;
unsigned long straightStartMs = 0;
unsigned long lastRampMs      = 0;
unsigned long lastLedMs       = 0;
unsigned long lastControlUs   = 0;
unsigned long lastLoopWorkUs  = 0;

uint8_t lastLedSent  = 0xFF;
bool motorCacheValid = false;
int16_t lastMotorL   = 0;
int16_t lastMotorR   = 0;

void clearJunctionRelay() {
  relayPacket.active       = false;
  relayPacket.shape        = SHAPE_NONE;
  relayPacket.actionDir    = 0;
  relayPacket.fromStraight = false;
  relayPacket.relayedMs    = 0;
}

const char* shapeToLabel(JunctionShape s) {
  switch (s) {
    case SHAPE_T:            return "T";
    case SHAPE_L_LEFT:       return "L-Left";
    case SHAPE_L_RIGHT:      return "L-Right";
    case SHAPE_SIDE_T_LEFT:  return "-|";
    case SHAPE_SIDE_T_RIGHT: return "|-";
    case SHAPE_PLUS:         return "+";
    default:                 return "NONE";
  }
}

void initTracker(ArrayTracker &trk) {
  trk.envInit   = false;
  trk.envBg     = 150;
  trk.envLine   = 850;
  trk.lastEmaMs = 0;
  for (uint8_t i = 0; i < FRONT_COUNT; i++) {
    trk.chBgInit[i]   = false;
    trk.chPeakInit[i] = false;
    trk.chBg[i]       = 150;
    trk.chPeak[i]     = 850;
    trk.chNoiseCut[i] = 180;
    trk.chScale[i]    = 512;
  }
}

void updateTrackerScales(ArrayTracker &trk, uint8_t count, int16_t minContrast) {
  int16_t refSpan = (trk.envLine - trk.envBg > minContrast) ? (trk.envLine - trk.envBg) : minContrast;

  for (uint8_t i = 0; i < count; i++) {
    int16_t bg   = trk.chBgInit[i] ? trk.chBg[i] : trk.envBg;
    int16_t span = refSpan;
    if (trk.chPeakInit[i]) {
      int16_t chSpan = trk.chPeak[i] - bg;
      if (chSpan >= minContrast) span = chSpan;
    }

    int16_t noiseCut   = (int16_t)(((int32_t)span * NOISE_CUT_PERCENT) / 100L);
    int16_t activeSpan = span - noiseCut;
    if (activeSpan < 32) activeSpan = 32;

    trk.chNoiseCut[i] = noiseCut;
    trk.chScale[i]    = (uint16_t)(256000UL / (uint16_t)activeSpan);
  }
}

void setup() {
  if (DEBUG_SERIAL) Serial.begin(115200);

#ifdef ADCSRA
  ADCSRA = (ADCSRA & 0xF8) | 0x04;
#endif

  initTracker(frontTracker);
  initTracker(rearTracker);
  clearJunctionRelay();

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
  writeLEDsForce(0);

  for (uint8_t i = 0; i < 8; i++) {
    writeLEDs((uint8_t)(1U << i));
    delay(40);
  }
  writeLEDs(0);
  delay(120);

  uint8_t modeBits = getModeLedPattern();
  for (uint8_t i = 0; i < 2; i++) {
    writeLEDs(modeBits);
    delay(150);
    writeLEDs(0);
    delay(100);
  }

  lastControlUs = micros();
}

void loop() {
  checkButtons();

  unsigned long nowUs = micros();
  if ((unsigned long)(nowUs - lastControlUs) < CONTROL_PERIOD_US) {
    return;
  }
  if ((unsigned long)(nowUs - lastControlUs) >= (CONTROL_PERIOD_US * 2UL)) {
    lastControlUs = nowUs;
  } else {
    lastControlUs += CONTROL_PERIOD_US;
  }

  unsigned long workStartUs = nowUs;
  unsigned long nowMs = millis();

  uint8_t dummyFrontPeak = 4;

  frontActiveCount = readArrayAdaptive(
    FRONT_START_CH, FRONT_COUNT, REVERSE_FRONT, FRONT_MIN_CONTRAST,
    frontTracker, frontNorm, dummyFrontPeak, lastFrontContrast, nowMs
  );

  float trackedErr = lastFrontError;
  frontDetected = computeTrackedFrontCluster(trackedErr, nowMs);
  if (frontDetected) {
    frontError = trackedErr;
  }

  bool needRearScan = (!isRunning) ||
                      (driveState == STATE_START_BOX) ||
                      (driveState == STATE_FOLLOW) ||
                      (driveState == STATE_FRONT_SCAN) ||
                      (driveState == STATE_RELAY_WAIT_REAR) ||
                      (driveState == STATE_REAR_OVERSHOOT);

  if (needRearScan) {
    rearActiveCount = readArrayAdaptive(
      REAR_START_CH, REAR_COUNT, REVERSE_REAR, REAR_MIN_CONTRAST,
      rearTracker, rearNorm, rearPeakIdx, lastRearContrast, nowMs
    );

    float rErr = 0.0f;
    rearDetected = (rearActiveCount > 0) && computeRearError(rearPeakIdx, rErr);
    if (rearDetected) {
      rearError = rErr;
    }
  } else {
    rearDetected = false;
  }

  if (isRunning) {
    runController(nowMs);
  } else {
    stopMotors();
  }

  if (!isRunning || (nowMs - lastLedMs >= 25UL)) {
    lastLedMs = nowMs;
    updateStatusLEDs(nowMs);
  }

  lastLoopWorkUs = micros() - workStartUs;

  if (DEBUG_SERIAL) {
    printDebugData(nowMs);
  }
}

uint8_t getModeLedPattern() {
  if (priorityMode == MODE_LEFT)  return 0b00000111;
  if (priorityMode == MODE_RIGHT) return 0b11100000;
  return 0b00011000;
}

void checkButtons() {
  if (!isRunning && digitalRead(BTN1_PIN) == HIGH) {
    delay(35);
    if (digitalRead(BTN1_PIN) == HIGH) {
      finishedOnEndBox = false;
      unsigned long pressStart = millis();
      bool enteredRearView = false;

      while (digitalRead(BTN1_PIN) == HIGH) {
        unsigned long nowMs = millis();
        if (nowMs - pressStart >= BTN1_LONG_HOLD_MS) {
          enteredRearView = true;
          showModeBanner  = false;

          rearActiveCount = readArrayAdaptive(
            REAR_START_CH, REAR_COUNT, REVERSE_REAR, REAR_MIN_CONTRAST,
            rearTracker, rearNorm, rearPeakIdx, lastRearContrast, nowMs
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
          Serial.print(F(">> Priority Mode: "));
          if (priorityMode == MODE_CENTER)     Serial.println(F("CENTER"));
          else if (priorityMode == MODE_LEFT)  Serial.println(F("LEFT"));
          else                                 Serial.println(F("RIGHT"));
        }
      }
      lastControlUs = micros();
    }
  }

  if (digitalRead(BTN2_PIN) == HIGH) {
    delay(40);
    if (digitalRead(BTN2_PIN) == HIGH) {
      while (digitalRead(BTN2_PIN) == HIGH);

      if (!isRunning) {
        showModeBanner   = false;
        finishedOnEndBox = false;

        uint8_t modeBits = getModeLedPattern();
        for (uint8_t i = 0; i < 4; i++) {
          writeLEDs(modeBits);
          delay(125);
          writeLEDs(0x00);
          delay(125);
        }

        unsigned long nowMs = millis();
        clearJunctionRelay();
        integral              = 0.0f;
        lastFrontError        = 0.0f;
        prevFrontErr1         = 0.0f;
        prevFrontErr2         = 0.0f;
        filteredDeriv         = 0.0f;
        currentSpeed          = CURVE_SPEED;
        inStraightZone        = false;
        straightStartMs       = 0;
        lastRampMs            = nowMs;
        lastLeftWingMs        = 0;
        lastRightWingMs       = 0;
        lastTipLeftMs         = 0;
        lastTipRightMs        = 0;
        frontCleanStartMs     = 0;
        frontWhiteStartMs     = 0;
        lastRearBarActiveMs   = 0;
        rearLostStartMs       = 0;
        lineLossStartMs       = 0;
        pivotWhiteStartMs     = 0;
        rearClearStartMs      = 0;
        rearPassStartMs       = 0;
        rearClearRequired     = false;
        rearPassThroughActive = false;
        scanNeedEntryBrake    = false;
        recoverNeedBrake      = false;
        pivotOffStraight      = false;
        frontSawLeftTip       = false;
        frontSawRightTip      = false;
        rearArrivedInScan     = false;
        rearArrivedMs         = 0;
        rearOvershootSawR0    = false;
        rearOvershootSawR5    = false;
        rearOvershootL        = 0;
        rearOvershootR        = 0;
        frontScanLeftTicks    = 0;
        frontScanRightTicks   = 0;
        pivotDir              = 0;
        pivotClearedOldLine   = false;
        pivotApproaching      = false;
        postJunctionMs        = 0;
        activeCooldownMs      = POST_CROSSING_COOLDOWN_MS;
        startCleanLineMs      = 0;
        endBoxBothStartMs     = 0;
        endBoxFrontStartMs    = 0;
        runStartMs            = nowMs;
        stateStartMs          = nowMs;

        // Fresh sensor sample right at launch to decide: immediate line follow vs exit start black box
        uint8_t dummyPeak = 4;
        frontActiveCount = readArrayAdaptive(
          FRONT_START_CH, FRONT_COUNT, REVERSE_FRONT, FRONT_MIN_CONTRAST,
          frontTracker, frontNorm, dummyPeak, lastFrontContrast, nowMs
        );
        float initErr = 0.0f;
        frontDetected = computeTrackedFrontCluster(initErr, nowMs);
        if (frontDetected) {
          frontError     = initErr;
          lastFrontError = initErr;
          prevFrontErr1  = initErr;
          prevFrontErr2  = initErr;
        }

        rearActiveCount = readArrayAdaptive(
          REAR_START_CH, REAR_COUNT, REVERSE_REAR, REAR_MIN_CONTRAST,
          rearTracker, rearNorm, rearPeakIdx, lastRearContrast, nowMs
        );
        float initRearErr = 0.0f;
        rearDetected = (rearActiveCount > 0) && computeRearError(rearPeakIdx, initRearErr);
        if (rearDetected) rearError = initRearErr;

        bool alreadyOnCleanLine = frontTracker.envInit && frontDetected &&
                                  (frontActiveCount >= 1) &&
                                  (frontActiveCount <= START_CLEAN_LINE_MAX) &&
                                  (frontClusterCount == 1);

        if (alreadyOnCleanLine) {
          driveState = STATE_FOLLOW;
          if (DEBUG_SERIAL) Serial.println(F(">> START: On line -> FOLLOW immediately"));
        } else {
          driveState = STATE_START_BOX;
          setMotors(START_BOX_SPEED, START_BOX_SPEED);
          if (DEBUG_SERIAL) Serial.println(F(">> START: Black box -> Moving forward to line"));
        }

        isRunning = true;
        if (!SHOW_RUNTIME_LINE_LEDS) writeLEDs(0x00);
        lastControlUs = micros();
      } else {
        isRunning        = false;
        finishedOnEndBox = false;
        stopMotors();
        lastControlUs = micros();
      }
    }
  }
}

inline int16_t readMuxChannel(uint8_t ch) {
#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__)
  if (ch & 0x01) PORTD |= _BV(7);
  else           PORTD &= ~_BV(7);
  PORTB = (PORTB & 0xF8) | ((ch >> 1) & 0x07);
#else
  digitalWrite(MUX_S0, (ch >> 0) & 1);
  digitalWrite(MUX_S1, (ch >> 1) & 1);
  digitalWrite(MUX_S2, (ch >> 2) & 1);
  digitalWrite(MUX_S3, (ch >> 3) & 1);
#endif
  delayMicroseconds(MUX_SETTLE_US);
  return (int16_t)analogRead(MUX_SIG);
}

uint8_t readArrayAdaptive(
  uint8_t startCh, uint8_t count, bool reverseOrder, int16_t minContrast,
  ArrayTracker &trk, int16_t normOut[], uint8_t &peakIdxOut, int16_t &contrastOut,
  unsigned long nowMs
) {
  int16_t sig[FRONT_COUNT];
  int16_t sorted[FRONT_COUNT];

  for (uint8_t i = 0; i < count; i++) {
    uint8_t ch  = reverseOrder ? (uint8_t)(startCh + count - 1 - i) : (uint8_t)(startCh + i);
    int16_t raw = readMuxChannel(ch);
    int16_t val = LINE_IS_HIGHER_READING ? raw : (int16_t)(1023 - raw);
    sig[i]    = val;
    sorted[i] = val;
  }

  for (uint8_t i = 1; i < count; i++) {
    int16_t key = sorted[i];
    int8_t j = (int8_t)i - 1;
    while (j >= 0 && sorted[j] > key) {
      sorted[j + 1] = sorted[j];
      j--;
    }
    sorted[j + 1] = key;
  }

  int16_t curBg   = (count >= 10) ? (int16_t)((sorted[1] + sorted[2] + sorted[3]) / 3)
                                  : (int16_t)((sorted[1] + sorted[2]) >> 1);
  int16_t curPeak = sorted[count - 1];
  int16_t curSpan = curPeak - curBg;
  contrastOut     = curSpan;

  if (curSpan >= minContrast) {
    int16_t mid = (curBg + curPeak) >> 1;
    uint8_t roughOnLine = 0;
    for (uint8_t i = 0; i < count; i++) {
      if (sig[i] > mid) roughOnLine++;
    }

    bool needScaleRefresh = false;

    if (!trk.envInit) {
      trk.envBg        = curBg;
      trk.envLine      = curPeak;
      trk.envInit      = true;
      trk.lastEmaMs    = nowMs;
      needScaleRefresh = true;
    } else if (roughOnLine <= 3 && (nowMs - trk.lastEmaMs >= 5UL)) {
      trk.lastEmaMs    = nowMs;
      trk.envBg        = (int16_t)(((int32_t)trk.envBg   * 15L + curBg)   >> 4);
      trk.envLine      = (int16_t)(((int32_t)trk.envLine * 15L + curPeak) >> 4);
      needScaleRefresh = true;
    }

    if (needScaleRefresh) {
      int16_t lowCut  = curBg + (curSpan >> 2);
      int16_t highCut = curPeak - (curSpan >> 2);

      for (uint8_t i = 0; i < count; i++) {
        if (sig[i] <= lowCut) {
          if (!trk.chBgInit[i]) {
            trk.chBg[i]     = sig[i];
            trk.chBgInit[i] = true;
          } else {
            trk.chBg[i] = (int16_t)(((int32_t)trk.chBg[i] * 7L + sig[i]) >> 3);
          }
        } else if (roughOnLine <= 3 && sig[i] >= highCut) {
          int16_t baseBg = trk.chBgInit[i] ? trk.chBg[i] : trk.envBg;
          if (sig[i] - baseBg >= minContrast) {
            if (!trk.chPeakInit[i]) {
              trk.chPeak[i]     = sig[i];
              trk.chPeakInit[i] = true;
            } else {
              trk.chPeak[i] = (int16_t)(((int32_t)trk.chPeak[i] * 7L + sig[i]) >> 3);
            }
          }
        }
      }
      updateTrackerScales(trk, count, minContrast);
    }
  }

  if (!trk.envInit) {
    for (uint8_t i = 0; i < count; i++) normOut[i] = 0;
    peakIdxOut = count >> 1;
    return 0;
  }

  int16_t bestVal     = -1;
  uint8_t activeCount = 0;
  peakIdxOut          = count >> 1;

  for (uint8_t i = 0; i < count; i++) {
    int16_t bg      = trk.chBgInit[i] ? trk.chBg[i] : trk.envBg;
    int16_t aboveBg = sig[i] - bg;
    int16_t cut     = trk.chNoiseCut[i];

    if (aboveBg <= cut) {
      normOut[i] = 0;
    } else {
      uint32_t scaled = ((uint32_t)(aboveBg - cut) * trk.chScale[i]) >> 8;
      int16_t norm = (scaled > 1000UL) ? 1000 : (int16_t)scaled;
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

bool computeTrackedFrontCluster(float &errOut, unsigned long nowMs) {
  const int8_t *weights = V_POINTING_FORWARD ? WEIGHTS_V_FORWARD : WEIGHTS_V_SCOOP;

  frontClusterCount = 0;
  frontClusterWidth = 0;

  float clusterErrs[5];
  uint8_t clusterWidths[5];

  uint8_t i = 0;
  while (i < FRONT_COUNT && frontClusterCount < 5) {
    if (frontNorm[i] < ACTIVE_THRESH) {
      i++;
      continue;
    }

    uint8_t cStart = i;
    uint8_t width  = 0;
    int32_t wSum   = 0;
    int32_t sum    = 0;

    while (i < FRONT_COUNT && frontNorm[i] >= ACTIVE_THRESH) {
      int16_t n = frontNorm[i];
      wSum += (int32_t)n * weights[i];
      sum  += n;
      width++;
      i++;
    }

    if (cStart > 0 && frontNorm[cStart - 1] > 0) {
      int16_t n = frontNorm[cStart - 1];
      wSum += (int32_t)n * weights[cStart - 1];
      sum  += n;
    }
    if (i < FRONT_COUNT && frontNorm[i] > 0) {
      int16_t n = frontNorm[i];
      wSum += (int32_t)n * weights[i];
      sum  += n;
    }

    if (sum > 0) {
      clusterErrs[frontClusterCount]   = (float)wSum / (float)sum;
      clusterWidths[frontClusterCount] = width;
      frontClusterCount++;
    }
  }

  if (frontClusterCount == 0) return false;

  uint8_t bestIdx = 0;
  if (frontClusterCount > 1) {
    bool forceCenter = (driveState != STATE_FOLLOW) ||
                       ((postJunctionMs != 0) && (nowMs - postJunctionMs < activeCooldownMs));

    if (!forceCenter && priorityMode == MODE_LEFT) {
      bestIdx = 0;
    } else if (!forceCenter && priorityMode == MODE_RIGHT) {
      bestIdx = frontClusterCount - 1;
    } else {
      float bestDist = fabs(clusterErrs[0]);
      for (uint8_t c = 1; c < frontClusterCount; c++) {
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

bool computeRearError(uint8_t peakIdx, float &errOut) {
  uint8_t startIdx = (peakIdx > 0) ? (uint8_t)(peakIdx - 1) : 0;
  uint8_t endIdx   = (peakIdx < REAR_COUNT - 1) ? (uint8_t)(peakIdx + 1) : (uint8_t)(REAR_COUNT - 1);

  int32_t wSum = 0;
  int32_t sum  = 0;

  for (uint8_t i = startIdx; i <= endIdx; i++) {
    int16_t n = rearNorm[i];
    wSum += (int32_t)n * REAR_WEIGHTS[i];
    sum  += n;
  }

  if (sum == 0) return false;
  errOut = (float)wSum / (float)sum;
  return true;
}

void analyzeVFrontPattern(
  unsigned long nowMs,
  bool &farLeftOut, bool &farRightOut,
  bool &leftBranchOut, bool &rightBranchOut,
  bool &bothWingsOut
) {
  bool farLeft   = (frontNorm[0] >= ACTIVE_THRESH) || (frontNorm[1] >= ACTIVE_THRESH);
  bool farRight  = (frontNorm[8] >= ACTIVE_THRESH) || (frontNorm[9] >= ACTIVE_THRESH);
  bool midCenter = (frontNorm[3] >= ACTIVE_THRESH) || (frontNorm[4] >= ACTIVE_THRESH) ||
                   (frontNorm[5] >= ACTIVE_THRESH) || (frontNorm[6] >= ACTIVE_THRESH);

  unsigned long stamp = (nowMs == 0) ? 1UL : nowMs;

  if (driveState == STATE_FOLLOW) {
    if (farLeft)  lastTipLeftMs  = stamp;
    if (farRight) lastTipRightMs = stamp;
  }

  bool validWingContext = midCenter && (frontActiveCount >= 3 || frontClusterCount >= 2);
  if (farLeft  && validWingContext) lastLeftWingMs  = stamp;
  if (farRight && validWingContext) lastRightWingMs = stamp;

  bool leftWingRecent  = (lastLeftWingMs  != 0) && (nowMs - lastLeftWingMs  <= WING_SYNC_MS);
  bool rightWingRecent = (lastRightWingMs != 0) && (nowMs - lastRightWingMs <= WING_SYNC_MS);

  int8_t minActive = -1;
  int8_t maxActive = -1;
  uint8_t leftHalf  = 0;
  uint8_t rightHalf = 0;

  for (uint8_t i = 0; i < FRONT_COUNT; i++) {
    if (frontNorm[i] >= ACTIVE_THRESH) {
      if (minActive < 0) minActive = (int8_t)i;
      maxActive = (int8_t)i;
      if (i < 5) leftHalf++;
      else       rightHalf++;
    }
  }

  uint8_t activeSpan = (minActive >= 0) ? (uint8_t)(maxActive - minActive) : 0;

  farLeftOut  = farLeft;
  farRightOut = farRight;

  bothWingsOut = (farLeft && farRight) ||
                 (leftWingRecent && rightWingRecent && midCenter && frontActiveCount >= 4) ||
                 (frontClusterCount >= 3) ||
                 (frontActiveCount >= 6 && leftHalf >= 2 && rightHalf >= 2);

  leftBranchOut  = farLeft  && (leftHalf  >= 3 || (midCenter && (frontClusterCount >= 2 || activeSpan >= 3)));
  rightBranchOut = farRight && (rightHalf >= 3 || (midCenter && (frontClusterCount >= 2 || activeSpan >= 3)));
}

// Polarity-safe rear bar arrival check: immune to REVERSE_REAR flip or slight chassis tilt
bool rearBarHitNow() {
  bool r0 = (rearNorm[0] >= ACTIVE_THRESH);
  bool r1 = (rearNorm[1] >= ACTIVE_THRESH);
  bool r4 = (rearNorm[4] >= ACTIVE_THRESH);
  bool r5 = (rearNorm[5] >= ACTIVE_THRESH);
  return r0 || r5 || (rearActiveCount >= 3 && (r1 || r4));
}

int8_t computeActionForShape(JunctionShape shape) {
  switch (shape) {
    case SHAPE_PLUS:
      if (priorityMode == MODE_LEFT)  return -1;
      if (priorityMode == MODE_RIGHT) return  1;
      return 0;

    case SHAPE_T:
      if (priorityMode == MODE_LEFT)  return -1;
      if (priorityMode == MODE_RIGHT) return  1;
      return CENTER_MODE_T_DIR;

    case SHAPE_SIDE_T_LEFT: // -|
      if (priorityMode == MODE_LEFT) return -1;
      if (priorityMode == MODE_CENTER && CENTER_TAKES_SIDE_T) return -1;
      return 0;

    case SHAPE_SIDE_T_RIGHT: // |-
      if (priorityMode == MODE_RIGHT) return 1;
      if (priorityMode == MODE_CENTER && CENTER_TAKES_SIDE_T) return 1;
      return 0;

    case SHAPE_L_LEFT:
      return -1;

    case SHAPE_L_RIGHT:
      return 1;

    default:
      return 0;
  }
}

int16_t computeDynamicSpeed(unsigned long nowMs, bool rearCleanLine) {
  float absFront = fabs(frontError);
  float absDeriv = fabs(filteredDeriv);

  bool frontStraight = (absFront <= STRAIGHT_ERR_THRESH) &&
                       (absDeriv <= 3.0f) &&
                       (frontClusterCount == 1);
  bool rearStraight  = (!rearCleanLine) || (fabs(rearError) <= REAR_STRAIGHT_THRESH);

  int16_t targetSpeed;

  if (frontStraight && rearStraight) {
    if (!inStraightZone) {
      inStraightZone  = true;
      straightStartMs = nowMs;
    }
    targetSpeed = (nowMs - straightStartMs >= STRAIGHT_CONFIRM_MS) ? STRAIGHT_SPEED : CRUISE_SPEED;
  } else {
    inStraightZone = false;
    if (absFront <= STRAIGHT_ERR_THRESH) {
      targetSpeed = CRUISE_SPEED;
    } else {
      float curveRatio = (absFront - STRAIGHT_ERR_THRESH) * INV_CURVE_SPAN;
      if (curveRatio < 0.0f) curveRatio = 0.0f;
      else if (curveRatio > 1.0f) curveRatio = 1.0f;
      float smoothRatio = curveRatio * curveRatio * (3.0f - 2.0f * curveRatio);
      targetSpeed = CRUISE_SPEED - (int16_t)(smoothRatio * (CRUISE_SPEED - CURVE_SPEED));
    }
  }

  if (nowMs - lastRampMs >= RAMP_INTERVAL_MS) {
    lastRampMs = nowMs;
    if (currentSpeed < targetSpeed) {
      int16_t nextUp = currentSpeed + ACCEL_STEP;
      currentSpeed = (nextUp > targetSpeed) ? targetSpeed : nextUp;
    } else if (currentSpeed > targetSpeed) {
      int16_t nextDown = currentSpeed - DECEL_STEP;
      currentSpeed = (nextDown < targetSpeed) ? targetSpeed : nextDown;
    }
  }

  return currentSpeed;
}

void enterEndBoxStop(unsigned long nowMs) {
  clearJunctionRelay();
  driveState         = STATE_END_BRAKE;
  stateStartMs       = nowMs;
  endBoxBothStartMs  = 0;
  endBoxFrontStartMs = 0;
  brakeMotors();
  if (DEBUG_SERIAL) {
    Serial.println(F(">> END BLACK BOX DETECTED -> STOPPING"));
  }
}

void enterFrontScan(unsigned long nowMs, bool initLeft, bool initRight) {
  clearJunctionRelay();
  scanNeedEntryBrake  = (currentSpeed > 135);
  driveState          = STATE_FRONT_SCAN;
  stateStartMs        = nowMs;
  frontCleanStartMs   = 0;
  frontWhiteStartMs   = 0;
  rearLostStartMs     = 0;
  lineLossStartMs     = 0;
  frontSawLeftTip     = initLeft;
  frontSawRightTip    = initRight;
  frontScanLeftTicks  = initLeft  ? MIN_FRONT_BRANCH_TICKS : 0;
  frontScanRightTicks = initRight ? MIN_FRONT_BRANCH_TICKS : 0;
  rearArrivedInScan   = false;
  rearArrivedMs       = 0;
  integral            = 0.0f;
  filteredDeriv       = 0.0f;
  inStraightZone      = false;
  currentSpeed        = JUNCTION_CRAWL_SPEED;

  if (scanNeedEntryBrake) {
    brakeMotors();
  } else {
    setMotors(JUNCTION_CRAWL_SPEED, JUNCTION_CRAWL_SPEED);
  }
}

void enterRearOvershoot(unsigned long nowMs, unsigned long arrivalMs) {
  driveState          = STATE_REAR_OVERSHOOT;
  stateStartMs        = arrivalMs; // Measure overshoot from actual rear arrival to prevent double overshoot
  lastRearBarActiveMs = nowMs;
  rearOvershootSawR0  = (rearNorm[0] >= ACTIVE_THRESH);
  rearOvershootSawR5  = (rearNorm[5] >= ACTIVE_THRESH);
  rearOvershootL      = rearOvershootSawR0 ? 2 : 0;
  rearOvershootR      = rearOvershootSawR5 ? 2 : 0;
  rearLostStartMs     = 0;
  lineLossStartMs     = 0;
  integral            = 0.0f;
  filteredDeriv       = 0.0f;
  inStraightZone      = false;
  currentSpeed        = JUNCTION_CRAWL_SPEED;
}

void enterPivotNow(unsigned long nowMs) {
  bool centerAlreadyOff = (frontNorm[4] < ACTIVE_THRESH && frontNorm[5] < ACTIVE_THRESH);
  driveState          = (pivotDir < 0) ? STATE_PIVOT_LEFT : STATE_PIVOT_RIGHT;
  stateStartMs        = nowMs;
  // On dead-end L / T, center is already on white, so arm relock immediately
  pivotClearedOldLine = (!pivotOffStraight) && centerAlreadyOff;
  pivotWhiteStartMs   = 0;
  pivotApproaching    = false;
}

void beginBrakeAndPivot(unsigned long nowMs, int8_t dir, bool fromStraight) {
  clearJunctionRelay();
  pivotDir            = dir;
  pivotOffStraight    = fromStraight;
  pivotClearedOldLine = false;
  pivotWhiteStartMs   = 0;
  pivotApproaching    = false;
  lastLeftWingMs      = 0;
  lastRightWingMs     = 0;
  lastTipLeftMs       = 0;
  lastTipRightMs      = 0;
  frontCleanStartMs   = 0;
  frontWhiteStartMs   = 0;
  rearLostStartMs     = 0;
  lineLossStartMs     = 0;
  scanNeedEntryBrake  = false;
  recoverNeedBrake    = false;
  frontSawLeftTip     = false;
  frontSawRightTip    = false;
  rearArrivedInScan   = false;
  rearArrivedMs       = 0;
  frontScanLeftTicks  = 0;
  frontScanRightTicks = 0;
  integral            = 0.0f;
  filteredDeriv       = 0.0f;
  inStraightZone      = false;
  currentSpeed        = CURVE_SPEED;

  if (TURN_BRAKE_MS > 0) {
    driveState   = STATE_BRAKE_BEFORE_PIVOT;
    stateStartMs = nowMs;
    brakeMotors();
  } else {
    enterPivotNow(nowMs);
  }
}

void startLineLossRecovery(unsigned long nowMs, bool rearCleanLine) {
  clearJunctionRelay();
  bool leftRecent  = (lastTipLeftMs  != 0) && (nowMs - lastTipLeftMs  <= TIP_MEMORY_MS);
  bool rightRecent = (lastTipRightMs != 0) && (nowMs - lastTipRightMs <= TIP_MEMORY_MS);

  int8_t dir;
  if (leftRecent && !rightRecent) {
    dir = -1;
  } else if (rightRecent && !leftRecent) {
    dir = 1;
  } else if (leftRecent && rightRecent) {
    dir = (lastTipLeftMs >= lastTipRightMs) ? -1 : 1;
  } else if (fabs(lastFrontError) >= 3.0f) {
    dir = (lastFrontError < 0.0f) ? -1 : 1;
  } else if (priorityMode == MODE_LEFT) {
    dir = -1;
  } else if (priorityMode == MODE_RIGHT) {
    dir = 1;
  } else if (rearCleanLine) {
    dir = (rearError < 0.0f) ? -1 : 1;
  } else {
    dir = CENTER_MODE_T_DIR;
  }

  recoverNeedBrake    = (currentSpeed > 145);
  pivotDir            = dir;
  pivotOffStraight    = false;
  lastLeftWingMs      = 0;
  lastRightWingMs     = 0;
  lastTipLeftMs       = 0;
  lastTipRightMs      = 0;
  frontCleanStartMs   = 0;
  frontWhiteStartMs   = 0;
  rearLostStartMs     = 0;
  lineLossStartMs     = 0;
  scanNeedEntryBrake  = false;
  frontSawLeftTip     = false;
  frontSawRightTip    = false;
  rearArrivedInScan   = false;
  rearArrivedMs       = 0;
  frontScanLeftTicks  = 0;
  frontScanRightTicks = 0;
  integral            = 0.0f;
  filteredDeriv       = 0.0f;
  inStraightZone      = false;
  currentSpeed        = CURVE_SPEED;
  stateStartMs        = nowMs;
  driveState          = (dir < 0) ? STATE_RECOVER_LEFT : STATE_RECOVER_RIGHT;
  if (recoverNeedBrake) {
    brakeMotors();
  }
}

void exitJunctionToFollow(unsigned long nowMs, unsigned long cooldownMs, bool straightPassThrough) {
  clearJunctionRelay();
  driveState            = STATE_FOLLOW;
  lastLeftWingMs        = 0;
  lastRightWingMs       = 0;
  lastTipLeftMs         = 0;
  lastTipRightMs        = 0;
  frontCleanStartMs     = 0;
  frontWhiteStartMs     = 0;
  rearLostStartMs       = 0;
  lineLossStartMs       = 0;
  pivotWhiteStartMs     = 0;
  rearClearStartMs      = 0;
  rearClearRequired     = true;
  rearPassThroughActive = straightPassThrough;
  rearPassStartMs       = nowMs;
  scanNeedEntryBrake    = false;
  recoverNeedBrake      = false;
  pivotOffStraight      = false;
  frontSawLeftTip       = false;
  frontSawRightTip      = false;
  rearArrivedInScan     = false;
  rearArrivedMs         = 0;
  frontScanLeftTicks    = 0;
  frontScanRightTicks   = 0;
  pivotDir              = 0;
  pivotClearedOldLine   = false;
  pivotApproaching      = false;
  integral              = 0.0f;
  filteredDeriv         = 0.0f;
  inStraightZone        = false;
  currentSpeed          = CURVE_SPEED;
  postJunctionMs        = (nowMs == 0) ? 1UL : nowMs;
  activeCooldownMs      = cooldownMs;

  float resumeErr       = frontDetected ? frontError : 0.0f;
  lastFrontError        = resumeErr;
  prevFrontErr1         = resumeErr;
  prevFrontErr2         = resumeErr;
}

void relayFrontShapeToRear(unsigned long nowMs, bool hasStraight, bool rearCleanLine) {
  bool hasLeft  = frontSawLeftTip  && (frontScanLeftTicks  >= MIN_FRONT_BRANCH_TICKS);
  bool hasRight = frontSawRightTip && (frontScanRightTicks >= MIN_FRONT_BRANCH_TICKS);

  if (hasLeft && hasRight) {
    if (frontScanRightTicks < 8U && frontScanLeftTicks > (uint16_t)(frontScanRightTicks * 4U)) {
      hasRight = false;
    } else if (frontScanLeftTicks < 8U && frontScanRightTicks > (uint16_t)(frontScanLeftTicks * 4U)) {
      hasLeft = false;
    }
  }

  JunctionShape shape = SHAPE_NONE;
  if (hasLeft && hasRight && hasStraight)       shape = SHAPE_PLUS;
  else if (hasLeft && hasRight && !hasStraight) shape = SHAPE_T;
  else if (hasLeft && !hasRight && hasStraight) shape = SHAPE_SIDE_T_LEFT;
  else if (!hasLeft && hasRight && hasStraight) shape = SHAPE_SIDE_T_RIGHT;
  else if (hasLeft && !hasRight && !hasStraight) shape = SHAPE_L_LEFT;
  else if (!hasLeft && hasRight && !hasStraight) shape = SHAPE_L_RIGHT;

  if (shape == SHAPE_NONE) {
    if (hasStraight) {
      exitJunctionToFollow(nowMs, POST_CROSSING_COOLDOWN_MS, false);
    } else {
      startLineLossRecovery(nowMs, rearCleanLine);
    }
    return;
  }

  relayPacket.active       = true;
  relayPacket.shape        = shape;
  relayPacket.fromStraight = (shape == SHAPE_PLUS || shape == SHAPE_SIDE_T_LEFT || shape == SHAPE_SIDE_T_RIGHT);
  relayPacket.actionDir    = computeActionForShape(shape);
  relayPacket.relayedMs    = nowMs;

  if (DEBUG_SERIAL) {
    Serial.print(F(">> FRONT RELAY -> REAR: "));
    Serial.print(shapeToLabel(shape));
    Serial.print(F(" | act="));
    Serial.print(relayPacket.actionDir);
    Serial.print(F(" (fL=")); Serial.print(frontScanLeftTicks);
    Serial.print(F(" fR="));  Serial.print(frontScanRightTicks);
    Serial.print(F(" rHit=")); Serial.print(rearArrivedInScan ? 1 : 0);
    Serial.println(')');
  }

  if (relayPacket.actionDir == 0) {
    exitJunctionToFollow(nowMs, POST_CROSSING_COOLDOWN_MS, true);
    return;
  }

  unsigned long minOv = relayPacket.fromStraight ? REAR_OVERSHOOT_MIN_MS : DEADEND_OVERSHOOT_MIN_MS;

  if (rearArrivedInScan) {
    if (nowMs - rearArrivedMs >= minOv) {
      beginBrakeAndPivot(nowMs, relayPacket.actionDir, relayPacket.fromStraight);
    } else {
      enterRearOvershoot(nowMs, rearArrivedMs);
    }
    return;
  }

  if (rearBarHitNow()) {
    enterRearOvershoot(nowMs, nowMs);
    return;
  }

  driveState      = STATE_RELAY_WAIT_REAR;
  stateStartMs    = nowMs;
  rearLostStartMs = 0;
  currentSpeed    = JUNCTION_CRAWL_SPEED;
}

void executeRelayedJunction(unsigned long nowMs) {
  JunctionShape finalShape = relayPacket.shape;

  // Only upgrade -| / |- into + on tilted crossings; never upgrade a dead-end L into T
  if (ALLOW_REAR_TILT_REFINE && rearOvershootSawR0 && rearOvershootSawR5 &&
      rearOvershootL >= 4 && rearOvershootR >= 4) {
    if (finalShape == SHAPE_SIDE_T_LEFT || finalShape == SHAPE_SIDE_T_RIGHT) {
      finalShape = SHAPE_PLUS;
    }
  }

  int8_t finalDir = computeActionForShape(finalShape);
  bool fromStraight = (finalShape == SHAPE_PLUS ||
                       finalShape == SHAPE_SIDE_T_LEFT ||
                       finalShape == SHAPE_SIDE_T_RIGHT);

  if (DEBUG_SERIAL) {
    Serial.print(F(">> REAR EXEC: "));
    Serial.print(shapeToLabel(finalShape));
    Serial.print(F(" | dir="));
    Serial.println(finalDir);
  }

  if (finalDir == 0) {
    exitJunctionToFollow(nowMs, POST_CROSSING_COOLDOWN_MS, false);
  } else {
    beginBrakeAndPivot(nowMs, finalDir, fromStraight);
  }
}

inline int16_t slewStep(int16_t current, int16_t target, int16_t maxStep) {
  int16_t diff = target - current;
  if (diff > maxStep)  return current + maxStep;
  if (diff < -maxStep) return current - maxStep;
  return target;
}

void runController(unsigned long nowMs) {
  // --- STATE 0A: Active Short-Brake Stop on End Black Box ---
  if (driveState == STATE_END_BRAKE) {
    brakeMotors();
    if (nowMs - stateStartMs >= END_BOX_BRAKE_MS) {
      stopMotors();
      isRunning        = false;
      finishedOnEndBox = true;
      driveState       = STATE_FOLLOW;
    }
    return;
  }

  // --- STATE 0B: Start Black Box Exit (Drive Forward Until Clean Line Acquired) ---
  if (driveState == STATE_START_BOX) {
    setMotors(START_BOX_SPEED, START_BOX_SPEED);

    bool cleanLineNow = frontTracker.envInit && frontDetected &&
                        (frontActiveCount >= 1) &&
                        (frontActiveCount <= START_CLEAN_LINE_MAX) &&
                        (frontClusterCount == 1);

    if (cleanLineNow) {
      if (startCleanLineMs == 0) startCleanLineMs = nowMs;
    } else {
      startCleanLineMs = 0;
    }

    bool exitedOntoLine = (startCleanLineMs != 0) && (nowMs - startCleanLineMs >= START_EXIT_CONFIRM_MS);
    bool startTimedOut  = (nowMs - stateStartMs >= START_BOX_MAX_MS);

    if (exitedOntoLine || startTimedOut) {
      runStartMs = nowMs;
      exitJunctionToFollow(nowMs, POST_START_COOLDOWN_MS, true);
      if (DEBUG_SERIAL) Serial.println(F(">> START BOX EXITED -> FOLLOW"));
    }
    return;
  }

  // --- Global End Black Box Monitor (Active in Forward-Driving States After Arming Delay) ---
  bool canCheckEndBox = (nowMs - runStartMs >= END_BOX_ARM_MS) &&
                        ((driveState == STATE_FOLLOW) ||
                         (driveState == STATE_FRONT_SCAN) ||
                         (driveState == STATE_RELAY_WAIT_REAR) ||
                         (driveState == STATE_REAR_OVERSHOOT));

  if (canCheckEndBox) {
    bool frontAllBlack = frontTracker.envInit && (frontActiveCount >= END_BOX_FRONT_MIN);
    bool rearAllBlack  = rearTracker.envInit  && (rearActiveCount  >= END_BOX_REAR_MIN);
    bool inEntryBrake  = (driveState == STATE_FRONT_SCAN) && scanNeedEntryBrake &&
                         ((nowMs - stateStartMs) < ENTRY_BRAKE_MS);

    if (frontAllBlack && rearAllBlack) {
      if (endBoxBothStartMs == 0) endBoxBothStartMs = nowMs;
    } else {
      endBoxBothStartMs = 0;
    }

    if (frontAllBlack && !inEntryBrake) {
      if (endBoxFrontStartMs == 0) endBoxFrontStartMs = nowMs;
    } else if (!frontAllBlack) {
      endBoxFrontStartMs = 0;
    }

    bool bothConfirmed  = (endBoxBothStartMs  != 0) && (nowMs - endBoxBothStartMs  >= END_BOX_BOTH_CONFIRM_MS);
    bool frontConfirmed = (endBoxFrontStartMs != 0) && (nowMs - endBoxFrontStartMs >= END_BOX_FRONT_CONFIRM_MS);

    if (bothConfirmed || frontConfirmed) {
      enterEndBoxStop(nowMs);
      return;
    }
  } else {
    endBoxBothStartMs  = 0;
    endBoxFrontStartMs = 0;
  }

  bool farLeft = false, farRight = false;
  bool leftBranch = false, rightBranch = false;
  bool bothWings = false;
  analyzeVFrontPattern(nowMs, farLeft, farRight, leftBranch, rightBranch, bothWings);

  bool rearEdgeActive   = (rearNorm[0] >= ACTIVE_THRESH) || (rearNorm[5] >= ACTIVE_THRESH);
  bool rearCleanLine    = rearDetected && (rearActiveCount <= 3) && !rearEdgeActive;
  bool rearMuted        = rearPassThroughActive ||
                          ((postJunctionMs != 0) && (nowMs - postJunctionMs < REAR_MUTE_MS));
  bool junctionCooldown = (postJunctionMs != 0) && (nowMs - postJunctionMs < activeCooldownMs);

  if (driveState == STATE_FOLLOW) {
    if (rearPassThroughActive && (nowMs - rearPassStartMs >= REAR_PASSTHROUGH_TIMEOUT_MS)) {
      rearPassThroughActive = false;
    }

    if (rearClearRequired) {
      if (!rearEdgeActive && rearActiveCount <= 3) {
        if (rearClearStartMs == 0) rearClearStartMs = nowMs;
        if (nowMs - rearClearStartMs >= REAR_CLEAR_CONFIRM_MS) {
          rearClearRequired     = false;
          rearPassThroughActive = false;
        }
      } else {
        rearClearStartMs = 0;
      }
    }
  }

  // --- STATE 1: Scoop-V Front Scan (Straight gated on Rear Arrival to protect L corners) ---
  if (driveState == STATE_FRONT_SCAN) {
    unsigned long elapsed = nowMs - stateStartMs;

    bool midLeft  = (frontNorm[2] >= ACTIVE_THRESH);
    bool midRight = (frontNorm[7] >= ACTIVE_THRESH);

    // Require true outer tip hit (0,1 or 8,9) so corner clips on sensor 2/7 never upgrade L -> T
    if (farLeft) {
      frontSawLeftTip = true;
      frontScanLeftTicks += 2;
    } else if (midLeft && frontSawLeftTip) {
      frontScanLeftTicks += 1;
    }

    if (farRight) {
      frontSawRightTip = true;
      frontScanRightTicks += 2;
    } else if (midRight && frontSawRightTip) {
      frontScanRightTicks += 1;
    }

    // Track rear 6-sensor bar arrival onto the junction bar
    if (rearBarHitNow()) {
      if (!rearArrivedInScan) {
        rearArrivedInScan = true;
        rearArrivedMs     = nowMs;
      }
      lastRearBarActiveMs = nowMs;
    }

    bool frontWingsOrWide = farLeft || farRight || midLeft || midRight ||
                            (frontActiveCount >= 4) || (frontClusterCount >= 2);

    if (scanNeedEntryBrake && elapsed < ENTRY_BRAKE_MS) {
      brakeMotors();
    } else if (!frontWingsOrWide && frontDetected) {
      int16_t holdCorr = (int16_t)(frontError * 1.1f);
      if (holdCorr > 18)  holdCorr = 18;
      if (holdCorr < -18) holdCorr = -18;
      setMotors(JUNCTION_CRAWL_SPEED + holdCorr, JUNCTION_CRAWL_SPEED - holdCorr);
    } else {
      setMotors(JUNCTION_CRAWL_SPEED, JUNCTION_CRAWL_SPEED);
    }

    // Only confirm continuing straight stem AFTER rear bar reaches junction (or Scoop-V fallback time)
    if (!frontWingsOrWide && frontDetected && (rearArrivedInScan || elapsed >= FRONT_SCOOP_CLEAR_MS)) {
      if (frontCleanStartMs == 0) frontCleanStartMs = nowMs;
    } else {
      frontCleanStartMs = 0;
    }

    // Continuous all-white on front confirms dead-end L or T immediately
    if (!frontDetected) {
      if (frontWhiteStartMs == 0) frontWhiteStartMs = nowMs;
    } else {
      frontWhiteStartMs = 0;
    }

    bool deadEndConfirmed  = (frontWhiteStartMs != 0) &&
                             (nowMs - frontWhiteStartMs >= FRONT_WHITE_CONFIRM_MS) &&
                             (elapsed >= 18UL);

    bool straightConfirmed = (frontCleanStartMs != 0) &&
                             (nowMs - frontCleanStartMs >= FRONT_STRAIGHT_CONFIRM_MS);

    bool scanTimedOut      = (elapsed >= FRONT_SCAN_MAX_MS);

    if (deadEndConfirmed) {
      relayFrontShapeToRear(nowMs, false, rearCleanLine);
      return;
    }
    if (straightConfirmed) {
      relayFrontShapeToRear(nowMs, true, rearCleanLine);
      return;
    }
    if (scanTimedOut) {
      relayFrontShapeToRear(nowMs, frontDetected, rearCleanLine);
      return;
    }
    return;
  }

  // --- STATE 2: Rear 6 Sensors Await the Relayed Shape Bar ---
  if (driveState == STATE_RELAY_WAIT_REAR) {
    unsigned long elapsed = nowMs - stateStartMs;

    if (rearBarHitNow()) {
      enterRearOvershoot(nowMs, nowMs);
      return;
    }

    if (relayPacket.fromStraight && frontDetected && frontClusterCount == 1 && frontActiveCount <= 3) {
      int16_t holdCorr = (int16_t)(frontError * 1.1f);
      if (holdCorr > 18)  holdCorr = 18;
      if (holdCorr < -18) holdCorr = -18;
      setMotors(JUNCTION_CRAWL_SPEED + holdCorr, JUNCTION_CRAWL_SPEED - holdCorr);
    } else if (!relayPacket.fromStraight && rearCleanLine) {
      int16_t rearGuide = (int16_t)(rearError * 0.7f);
      if (rearGuide > 12)  rearGuide = 12;
      if (rearGuide < -12) rearGuide = -12;
      setMotors(JUNCTION_CRAWL_SPEED + rearGuide, JUNCTION_CRAWL_SPEED - rearGuide);
    } else {
      setMotors(JUNCTION_CRAWL_SPEED, JUNCTION_CRAWL_SPEED);
    }

    if (!rearDetected) {
      if (rearLostStartMs == 0) rearLostStartMs = nowMs;
      if (nowMs - rearLostStartMs >= REAR_LOST_CONFIRM_MS) {
        beginBrakeAndPivot(nowMs, relayPacket.actionDir, relayPacket.fromStraight);
        return;
      }
    } else {
      rearLostStartMs = 0;
    }

    if (elapsed >= RELAY_WAIT_REAR_TIMEOUT_MS) {
      beginBrakeAndPivot(nowMs, relayPacket.actionDir, relayPacket.fromStraight);
      return;
    }
    return;
  }

  // --- STATE 3: Rear Slight Overshoot Over the Relayed Bar, Then Execute Turn ---
  if (driveState == STATE_REAR_OVERSHOOT) {
    unsigned long elapsed = nowMs - stateStartMs;

    bool r0 = (rearNorm[0] >= ACTIVE_THRESH);
    bool r1 = (rearNorm[1] >= ACTIVE_THRESH);
    bool r4 = (rearNorm[4] >= ACTIVE_THRESH);
    bool r5 = (rearNorm[5] >= ACTIVE_THRESH);

    if (r0) { rearOvershootSawR0 = true; rearOvershootL += 2; }
    else if (r1 && rearActiveCount >= 2) { rearOvershootL += 1; }

    if (r5) { rearOvershootSawR5 = true; rearOvershootR += 2; }
    else if (r4 && rearActiveCount >= 2) { rearOvershootR += 1; }

    if (r0 || r5 || (r0 && r1) || (r4 && r5) || rearActiveCount >= 3) {
      lastRearBarActiveMs = nowMs;
    }

    if (relayPacket.fromStraight && frontDetected && frontClusterCount == 1 && frontActiveCount <= 3) {
      int16_t holdCorr = (int16_t)(frontError * 1.0f);
      if (holdCorr > 14)  holdCorr = 14;
      if (holdCorr < -14) holdCorr = -14;
      setMotors(JUNCTION_CRAWL_SPEED + holdCorr, JUNCTION_CRAWL_SPEED - holdCorr);
    } else {
      setMotors(JUNCTION_CRAWL_SPEED, JUNCTION_CRAWL_SPEED);
    }

    unsigned long minOv   = relayPacket.fromStraight ? REAR_OVERSHOOT_MIN_MS : DEADEND_OVERSHOOT_MIN_MS;
    unsigned long clearOv = relayPacket.fromStraight ? REAR_POST_CLEAR_MS    : DEADEND_POST_CLEAR_MS;
    unsigned long maxOv   = relayPacket.fromStraight ? REAR_OVERSHOOT_MAX_MS : DEADEND_OVERSHOOT_MAX_MS;

    bool rearCleared       = (nowMs - lastRearBarActiveMs >= clearOv);
    bool overshootComplete = (elapsed >= minOv && rearCleared) ||
                             (elapsed >= maxOv);

    if (overshootComplete) {
      executeRelayedJunction(nowMs);
      return;
    }
    return;
  }

  // --- STATE 4: Zero-Reverse Active Short-Brake Before Pivoting ---
  if (driveState == STATE_BRAKE_BEFORE_PIVOT) {
    brakeMotors();

    if (nowMs - stateStartMs >= TURN_BRAKE_MS) {
      enterPivotNow(nowMs);
    }
    return;
  }

  // --- STATE 5: 2-Stage Tapered Pivot ---
  if (driveState == STATE_PIVOT_LEFT || driveState == STATE_PIVOT_RIGHT) {
    bool centerOnLine     = (frontNorm[4] >= ACTIVE_THRESH || frontNorm[5] >= ACTIVE_THRESH);
    unsigned long elapsed = nowMs - stateStartMs;

    unsigned long clearStartGate = pivotOffStraight ? PIVOT_STRAIGHT_CLEAR_MS : 0UL;
    unsigned long minPivotTime   = pivotOffStraight ? MIN_PIVOT_STRAIGHT_MS   : MIN_PIVOT_DEADEND_MS;

    if (!pivotClearedOldLine && elapsed >= clearStartGate) {
      if (!centerOnLine) {
        if (pivotWhiteStartMs == 0) pivotWhiteStartMs = nowMs;
        if (nowMs - pivotWhiteStartMs >= PIVOT_WHITE_CONFIRM_MS) {
          pivotClearedOldLine = true;
        }
      } else {
        pivotWhiteStartMs = 0;
      }
    }

    if (pivotClearedOldLine && !pivotApproaching) {
      if (driveState == STATE_PIVOT_LEFT) {
        if (frontNorm[0] >= ACTIVE_THRESH || frontNorm[1] >= ACTIVE_THRESH ||
            frontNorm[2] >= ACTIVE_THRESH || frontNorm[3] >= ACTIVE_THRESH) {
          pivotApproaching = true;
        }
      } else {
        if (frontNorm[6] >= ACTIVE_THRESH || frontNorm[7] >= ACTIVE_THRESH ||
            frontNorm[8] >= ACTIVE_THRESH || frontNorm[9] >= ACTIVE_THRESH) {
          pivotApproaching = true;
        }
      }
    }

    int16_t spinPwm = pivotApproaching ? PIVOT_CATCH_SPEED : PIVOT_FAST_SPEED;
    if (driveState == STATE_PIVOT_LEFT) {
      setMotors(-spinPwm, spinPwm);
    } else {
      setMotors(spinPwm, -spinPwm);
    }

    // On dead-end L / T, allow inner sensor 3 or 6 to catch the 90° leg after 40 ms
    bool deadEndInnerCatch = (!pivotOffStraight) && (elapsed >= 40UL) &&
      ((driveState == STATE_PIVOT_LEFT)
        ? (frontNorm[3] >= ACTIVE_THRESH)
        : (frontNorm[6] >= ACTIVE_THRESH));

    bool relocked = (elapsed >= minPivotTime) && (centerOnLine || deadEndInnerCatch) &&
                    (pivotClearedOldLine || (elapsed >= PIVOT_FORCE_CLEAR_MS));
    bool timedOut = (elapsed >= MAX_PIVOT_MS);

    if (relocked) {
      if (PIVOT_SETTLE_MS > 0) {
        driveState   = STATE_PIVOT_SETTLE;
        stateStartMs = nowMs;
        brakeMotors();
      } else {
        exitJunctionToFollow(nowMs, POST_PIVOT_COOLDOWN_MS, false);
      }
      return;
    }

    if (timedOut) {
      exitJunctionToFollow(nowMs, POST_PIVOT_COOLDOWN_MS, false);
      return;
    }
    return;
  }

  // --- STATE 6: Zero-Reverse Active Short-Brake Settle ---
  if (driveState == STATE_PIVOT_SETTLE) {
    brakeMotors();

    if (nowMs - stateStartMs >= PIVOT_SETTLE_MS) {
      exitJunctionToFollow(nowMs, POST_PIVOT_COOLDOWN_MS, false);
    }
    return;
  }

  // --- STATE 7: Active-Braked In-Place Recovery (Normal Curve Line-Loss Only) ---
  if (driveState == STATE_RECOVER_LEFT || driveState == STATE_RECOVER_RIGHT) {
    unsigned long elapsed = nowMs - stateStartMs;

    if (recoverNeedBrake && elapsed < RECOVER_ENTRY_BRAKE_MS) {
      brakeMotors();
      return;
    }

    bool innerOnLine = (frontNorm[3] >= ACTIVE_THRESH) || (frontNorm[4] >= ACTIVE_THRESH) ||
                       (frontNorm[5] >= ACTIVE_THRESH) || (frontNorm[6] >= ACTIVE_THRESH);

    if ((elapsed >= 10UL && innerOnLine) || (elapsed >= MAX_PIVOT_MS)) {
      exitJunctionToFollow(nowMs, POST_RECOVER_COOLDOWN_MS, false);
      return;
    }

    bool outerSpot = (driveState == STATE_RECOVER_LEFT)
      ? (frontNorm[0] >= ACTIVE_THRESH || frontNorm[1] >= ACTIVE_THRESH || frontNorm[2] >= ACTIVE_THRESH)
      : (frontNorm[7] >= ACTIVE_THRESH || frontNorm[8] >= ACTIVE_THRESH || frontNorm[9] >= ACTIVE_THRESH);

    int16_t spinPwm = outerSpot ? RECOVER_CATCH_SPEED : RECOVER_FAST_SPEED;

    if (driveState == STATE_RECOVER_LEFT) {
      setMotors(-spinPwm, spinPwm);
    } else {
      setMotors(spinPwm, -spinPwm);
    }
    return;
  }

  // --- STATE 8: Smooth Differential Dual-Array PID Tracking ---
  bool wideHubHit = (frontActiveCount >= 5) || (frontClusterCount >= 2 && (farLeft || farRight));
  if (!junctionCooldown && (bothWings || leftBranch || rightBranch || wideHubHit)) {
    enterFrontScan(nowMs, farLeft || leftBranch, farRight || rightBranch);
    return;
  }

  if (!frontDetected) {
    if (lineLossStartMs == 0) lineLossStartMs = nowMs;
    if (nowMs - lineLossStartMs < LINE_LOSS_DEBOUNCE_MS) {
      brakeMotors();
      return;
    }
    startLineLossRecovery(nowMs, rearCleanLine);
    return;
  } else {
    lineLossStartMs = 0;
  }

  int16_t dynamicBase = computeDynamicSpeed(nowMs, rearCleanLine);

  if (Ki != 0.0f) {
    integral += frontError;
    if (integral > I_LIMIT) integral = I_LIMIT;
    else if (integral < -I_LIMIT) integral = -I_LIMIT;
  }

  float rawDeriv = frontError - prevFrontErr2;
  filteredDeriv  = filteredDeriv + DERIV_ALPHA * (rawDeriv - filteredDeriv);
  prevFrontErr2  = prevFrontErr1;
  prevFrontErr1  = frontError;
  lastFrontError = frontError;

  float absErr = fabs(frontError);

  float headingTerm = 0.0f;
  if (Kh > 0.0f && rearCleanLine && !rearMuted && frontClusterCount == 1 && absErr < 10.0f) {
    float khTaper = 1.0f - (absErr * (1.0f / 10.0f));
    headingTerm = Kh * khTaper * (frontError - rearError);
  }

  float propTerm  = (Kp * frontError) + (KpQuad * frontError * absErr);
  float derivTerm = Kd * filteredDeriv;
  if (derivTerm > MAX_DERIV_CORR)       derivTerm = MAX_DERIV_CORR;
  else if (derivTerm < -MAX_DERIV_CORR) derivTerm = -MAX_DERIV_CORR;

  int16_t correction = (int16_t)(
    propTerm +
    (Ki * integral) +
    derivTerm +
    headingTerm
  );

  int16_t speedL = dynamicBase + correction;
  int16_t speedR = dynamicBase - correction;

  if (speedL > MAX_MOTOR_PWM) {
    speedR -= (speedL - MAX_MOTOR_PWM);
    speedL = MAX_MOTOR_PWM;
  } else if (speedR > MAX_MOTOR_PWM) {
    speedL -= (speedR - MAX_MOTOR_PWM);
    speedR = MAX_MOTOR_PWM;
  }

  int16_t dynamicMinPwm = 0;
  if (absErr > 26.0f) {
    float t = (absErr - 26.0f) * (1.0f / 12.0f);
    if (t > 1.0f) t = 1.0f;
    dynamicMinPwm = (int16_t)((float)CURVE_EXTREME_REV * t);
  }

  if (speedL < dynamicMinPwm) speedL = dynamicMinPwm;
  if (speedR < dynamicMinPwm) speedR = dynamicMinPwm;

  speedL = slewStep(lastMotorL, speedL, FOLLOW_PWM_SLEW);
  speedR = slewStep(lastMotorR, speedR, FOLLOW_PWM_SLEW);

  setMotors(speedL, speedR);
}

void displayRearViewLEDs() {
  uint8_t ledBits = 0b10000001;
  for (uint8_t i = 0; i < REAR_COUNT; i++) {
    if (rearNorm[i] >= ACTIVE_THRESH) {
      ledBits |= (uint8_t)(1U << (i + 1));
    }
  }
  writeLEDs(ledBits);
}

void updateStatusLEDs(unsigned long nowMs) {
  if (isRunning) {
    if (!SHOW_RUNTIME_LINE_LEDS) {
      writeLEDs(0x00);
      return;
    }
  } else {
    if (showModeBanner) {
      if (nowMs - modeBannerStartMs < MODE_BANNER_TIME_MS) {
        bool onPhase = ((nowMs - modeBannerStartMs) / 110UL) % 2 == 0;
        writeLEDs(onPhase ? getModeLedPattern() : 0x00);
        return;
      } else {
        showModeBanner = false;
      }
    }

    if (finishedOnEndBox) {
      bool onPhase = ((nowMs / 250UL) % 2 == 0);
      writeLEDs(onPhase ? 0xFF : 0x00);
      return;
    }
  }

  uint8_t ledBits = 0;
  for (uint8_t i = 0; i < FRONT_COUNT; i++) {
    if (frontNorm[i] >= ACTIVE_THRESH) {
      ledBits |= (uint8_t)(1U << FRONT_TO_LED[i]);
    }
  }
  writeLEDs(ledBits);
}

void writeLEDsForce(uint8_t data) {
  lastLedSent = data;
#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__)
  PORTB &= ~_BV(4);
  for (uint8_t mask = 0x01; mask != 0; mask <<= 1) {
    if (data & mask) PORTB |= _BV(3);
    else             PORTB &= ~_BV(3);
    PORTB |= _BV(5);
    PORTB &= ~_BV(5);
  }
  PORTB |= _BV(4);
#else
  digitalWrite(LATCH_PIN, LOW);
  shiftOut(DATA_PIN, CLOCK_PIN, LSBFIRST, data);
  digitalWrite(LATCH_PIN, HIGH);
#endif
}

inline void writeLEDs(uint8_t data) {
  if (data == lastLedSent) return;
  writeLEDsForce(data);
}

void printDebugData(unsigned long nowMs) {
  static unsigned long lastPrint = 0;
  if (nowMs - lastPrint < 100UL) return;
  lastPrint = nowMs;

  char modeChar = (priorityMode == MODE_LEFT) ? 'L' : ((priorityMode == MODE_RIGHT) ? 'R' : 'C');
  Serial.print(F("M:"));     Serial.print(modeChar);
  Serial.print(F(" St:"));   Serial.print((uint8_t)driveState);
  Serial.print(F(" Rel:"));  Serial.print(shapeToLabel(relayPacket.shape));
  Serial.print(F(" F[n:"));  Serial.print(frontActiveCount);
  Serial.print(F(" e:"));    Serial.print(frontDetected ? frontError : 99.9f, 1);
  Serial.print(F("] R[n:")); Serial.print(rearActiveCount);
  Serial.print(F(" e:"));    Serial.print(rearDetected ? rearError : 99.9f, 1);
  Serial.println(']');
}

void stopMotors() {
  if (motorCacheValid && lastMotorL == 0 && lastMotorR == 0) return;
  motorCacheValid = true;
  lastMotorL = 0;
  lastMotorR = 0;

#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__)
  PORTC &= ~0x1E;
#else
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
#endif
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

void brakeMotors() {
  motorCacheValid = false;
  lastMotorL = 0;
  lastMotorR = 0;

#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__)
  PORTC |= 0x1E;
#else
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, HIGH);
#endif
  analogWrite(ENA, 255);
  analogWrite(ENB, 255);
}

void setMotors(int16_t speedL, int16_t speedR) {
  if (motorCacheValid && speedL == lastMotorL && speedR == lastMotorR) return;
  motorCacheValid = true;
  lastMotorL = speedL;
  lastMotorR = speedR;

#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__)
  uint8_t dirBits = (speedL >= 0 ? _BV(4) : _BV(3)) |
                    (speedR >= 0 ? _BV(1) : _BV(2));
  PORTC = (PORTC & ~0x1E) | dirBits;
#else
  if (speedL >= 0) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  } else {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  }

  if (speedR >= 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
  }
#endif

  int16_t pwmL = (speedL < 0) ? -speedL : speedL;
  int16_t pwmR = (speedR < 0) ? -speedR : speedR;
  if (pwmL > 255) pwmL = 255;
  if (pwmR > 255) pwmR = 255;

  analogWrite(ENB, (uint8_t)pwmL);
  analogWrite(ENA, (uint8_t)pwmR);
}