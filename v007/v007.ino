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
// Polarity & Orientation Config
// =========================
#define LINE_IS_HIGHER_READING true   // Flip to false if black line reads LOWER than white floor
#define REVERSE_FRONT          false  // Flip to true if front 0-9 is wired right-to-left
#define REVERSE_REAR           false  // Flip to true if rear 10-15 is wired right-to-left (VERIFY with BTN1 hold!)
#define ALLOW_REAR_TILT_REFINE true   // Allows rear r0+r5 to upgrade a tilted L/-| relay into T/+
#define DEBUG_SERIAL           false  // Set true for 115200 baud bench relay diagnostics

// =========================
// Deterministic Control Loop Timing
// =========================
const unsigned long CONTROL_PERIOD_US = 1000UL; // Locked 1000 Hz (1.0 ms) control cadence
const uint8_t MUX_SETTLE_US           = 10;     // Raise to 15 if you see channel crosstalk

// =========================
// Core Enums & Relay Packet (Declared First for Arduino Prototyping)
// =========================
enum PriorityMode : uint8_t {
  MODE_CENTER = 0, // Straight priority at '+', '-|', '|-'; turns at dead-end 'T' & 'L'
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
  STATE_FRONT_SCAN,         // Front 10 sensors classify T, L, -|, |-, +
  STATE_RELAY_WAIT_REAR,    // Front relayed shape; crawl until rear 6 sensors arrive on bar
  STATE_REAR_OVERSHOOT,     // Rear 6 sensors slightly overshoot relayed bar, then execute turn
  STATE_BRAKE_BEFORE_PIVOT,
  STATE_PIVOT_LEFT,
  STATE_PIVOT_RIGHT,
  STATE_PIVOT_SETTLE,
  STATE_RECOVER_LEFT,
  STATE_RECOVER_RIGHT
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

// =========================
// Sensor Weight Tables (Softened Center for Zero Straight Wobble)
// =========================
const int8_t WEIGHTS_V_FORWARD[FRONT_COUNT] = {-48, -36, -24, -12, -2, 2, 12, 24, 36, 48};
const int8_t WEIGHTS_V_SCOOP[FRONT_COUNT]   = {-38, -29, -20, -11, -2, 2, 11, 20, 29, 38};
const int8_t REAR_WEIGHTS[REAR_COUNT]       = {-25, -15, -5, 5, 15, 25};

// =========================
// Hybrid Per-Sensor Auto-Thresholding
// =========================
const int16_t FRONT_MIN_CONTRAST = 110;
const int16_t REAR_MIN_CONTRAST  = 110;
const uint8_t NOISE_CUT_PERCENT  = 12;  // Was 28: preserves neighbor skirt for smooth center centroid
const int16_t ACTIVE_THRESH      = 260;

// =========================
// Smooth Continuous Curve PID (Damped Baseline)
// =========================
float Kp     = 1.85f;  // Was 2.6f: eliminates centerline overshoot
float KpQuad = 0.038f; // Keeps strong steering on outer sensors during tight curves
float Ki     = 0.003f;
float Kd     = 35.0f;  // Balanced damping without amplifying 1 kHz sensor noise
float Kh     = 0.0f;   // Set to 0.0f first; raise to 0.15f only after verifying REVERSE_REAR

const float DERIV_ALPHA    = 0.22f;  // Filters out 2 ms ADC/step chatter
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
const unsigned long STRAIGHT_CONFIRM_MS = 100UL;

// Smooth acceleration & curve deceleration (every 5 ms)
const unsigned long RAMP_INTERVAL_MS = 5UL;
const int16_t ACCEL_STEP = 3;   // +600 PWM/sec
const int16_t DECEL_STEP = 12;  // -2400 PWM/sec

// =========================
// Front-to-Rear Relay & Overshoot Timing (T, L, -|, |-, +)
// =========================
const unsigned long WING_SYNC_MS                = 160UL; // Pairs tilted front wing hits on T / +
const unsigned long TIP_MEMORY_MS               = 260UL; // Remembers last outer wing tip for curve recovery
const unsigned long ENTRY_BRAKE_MS              = 28UL;  // Short active brake when entering front scan > 135 PWM
const unsigned long FRONT_SCAN_MIN_MS           = 45UL;  // Min front sweep before confirming straight exit
const unsigned long FRONT_STRAIGHT_CONFIRM_MS   = 48UL;  // Clean center after V-wings clear confirms -|, |-, +
const unsigned long FRONT_WHITE_CONFIRM_MS      = 16UL;  // Continuous all-white on front confirms T or L
const unsigned long FRONT_SCAN_MAX_MS           = 200UL; // Max front classification window
const unsigned long RELAY_WAIT_REAR_TIMEOUT_MS  = 380UL; // Max crawl waiting for rear 6 sensors to reach relayed bar
const unsigned long REAR_OVERSHOOT_MIN_MS       = 38UL;  // Slight overshoot once rear touches relayed bar
const unsigned long REAR_POST_CLEAR_MS          = 24UL;  // Extra slight overshoot after rear outer edges clear bar
const unsigned long REAR_OVERSHOOT_MAX_MS       = 85UL;  // Cap on rear slight overshoot before pivoting
const unsigned long REAR_LOST_CONFIRM_MS        = 18UL;  // Execute relayed turn immediately if rear leaves tape
const unsigned long REAR_CLEAR_CONFIRM_MS       = 22UL;  // Rear bar must stay clear before re-arming
const unsigned long REAR_PASSTHROUGH_TIMEOUT_MS = 320UL; // Max rear Kh mute after straight pass-through
const unsigned long LINE_LOSS_DEBOUNCE_MS       = 5UL;   // Short debounce before normal curve recovery
const unsigned long RECOVER_ENTRY_BRAKE_MS      = 18UL;
const unsigned long TURN_BRAKE_MS               = 24UL;  // Zero-reverse L298N short-brake before pivoting
const unsigned long MIN_PIVOT_DEADEND_MS        = 55UL;  // Min pivot on dead-end L / T
const unsigned long MIN_PIVOT_STRAIGHT_MS       = 115UL; // Min pivot on -| / |- / + so tilted nose skips stem
const unsigned long PIVOT_STRAIGHT_CLEAR_MS     = 60UL;  // Ignore straight-stem relock during initial swing
const unsigned long PIVOT_WHITE_CONFIRM_MS      = 18UL;  // Center must see white before relock
const unsigned long PIVOT_FORCE_CLEAR_MS        = 210UL; // Fallback if center stayed over wide hub
const unsigned long MAX_PIVOT_MS                = 680UL; // Safety timeout
const unsigned long PIVOT_SETTLE_MS             = 24UL;  // Zero-reverse L298N short-brake on center lock-on
const unsigned long POST_CROSSING_COOLDOWN_MS   = 110UL; // Cooldown after straight crossing (+, -|, |-)
const unsigned long POST_PIVOT_COOLDOWN_MS      = 140UL; // Cooldown after 90-deg pivot
const unsigned long POST_RECOVER_COOLDOWN_MS    = 100UL;
const unsigned long REAR_MUTE_MS                = 240UL; // Mute rear Kh while rear bar settles after turn

const uint16_t MIN_FRONT_BRANCH_TICKS = 4; // 2 ms on outer wing (0,1/8,9) or 4 ms on mid wing (2/7)

// Button 1 UI timing
const unsigned long BTN1_LONG_HOLD_MS   = 500UL; // Hold 0.5s while stopped for Rear View
const unsigned long MODE_BANNER_TIME_MS = 900UL; // LED confirmation duration after mode switch

// Symmetric mapping of 10 front sensors onto 8 shift-register LEDs
const uint8_t FRONT_TO_LED[FRONT_COUNT] = {0, 0, 1, 2, 3, 4, 5, 6, 7, 7};

// =========================
// Global State & Relay Storage
// =========================
ArrayTracker frontTracker;
ArrayTracker rearTracker;
JunctionRelay relayPacket = {false, SHAPE_NONE, 0, false, 0};

PriorityMode priorityMode = MODE_CENTER;
unsigned long modeBannerStartMs = 0;
bool showModeBanner = false;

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

// Short-wheelbase latch: catches rear arrival if it happens during STATE_FRONT_SCAN
bool rearHitLeftInScan     = false;
bool rearHitRightInScan    = false;
bool rearHitWideInScan     = false;
unsigned long rearHitScanMs = 0;

// Rear tilt-refinement latches during STATE_REAR_OVERSHOOT
bool rearOvershootSawR0    = false;
bool rearOvershootSawR5    = false;
uint16_t rearOvershootL    = 0;
uint16_t rearOvershootR    = 0;

uint16_t frontScanLeftTicks  = 0;
uint16_t frontScanRightTicks = 0;

int8_t pivotDir          = 0;     // -1 = Left, +1 = Right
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

// Hardware output caches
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

  // Speed up ADC on ATmega328P (Uno/Nano): prescaler 16 -> 1 MHz ADC clock (~16 us/read)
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

  // Boot confirmation sweep
  for (uint8_t i = 0; i < 8; i++) {
    writeLEDs((uint8_t)(1U << i));
    delay(40);
  }
  writeLEDs(0);
  delay(120);

  // Flash default priority mode (CENTER = middle 2 LEDs)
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

  // Fixed 1000 Hz deterministic cadence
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

  // Always scan the front Scoop-V 10-sensor array at full 1 kHz
  frontActiveCount = readArrayAdaptive(
    FRONT_START_CH, FRONT_COUNT, REVERSE_FRONT, FRONT_MIN_CONTRAST,
    frontTracker, frontNorm, dummyFrontPeak, lastFrontContrast, nowMs
  );

  float trackedErr = lastFrontError;
  frontDetected = computeTrackedFrontCluster(trackedErr, nowMs);
  if (frontDetected) {
    frontError = trackedErr;
  }

  // Scan the rear 6-sensor bar during follow, front scan (short-wheelbase latch), and relay states
  bool needRearScan = (!isRunning) ||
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

// =========================
// Mode LED Helper
// =========================
uint8_t getModeLedPattern() {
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
        showModeBanner = false;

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
        rearHitLeftInScan     = false;
        rearHitRightInScan    = false;
        rearHitWideInScan     = false;
        rearHitScanMs         = 0;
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
        driveState            = STATE_FOLLOW;
        stateStartMs          = nowMs;
        isRunning             = true;
        lastControlUs         = micros();
      } else {
        isRunning = false;
        stopMotors();
        lastControlUs = micros();
      }
    }
  }
}

// =========================
// Fast Direct-Port MUX Channel Read
// =========================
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

// =========================
// Hybrid Per-Sensor Adaptive EMA Normalization
// =========================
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

// =========================
// Two-Pass Scoop-V Cluster Tracker
// =========================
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

// =========================
// Direct-Weight Rear Centroid
// =========================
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

// =========================
// Front Scoop-V Pattern Analyzer (Detects T, L, -|, |-, + Only)
// =========================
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

  // T and + signatures
  bothWingsOut = (farLeft && farRight) ||
                 (leftWingRecent && rightWingRecent && midCenter && frontActiveCount >= 4) ||
                 (frontClusterCount >= 3) ||
                 (frontActiveCount >= 6 && leftHalf >= 2 && rightHalf >= 2);

  // L, -|, |- signatures (span >= 4 with center catches tilted bars without firing on 1-3 sensor curves)
  leftBranchOut  = farLeft  && (leftHalf  >= 4 || (midCenter && (frontClusterCount >= 2 || activeSpan >= 4)));
  rightBranchOut = farRight && (rightHalf >= 4 || (midCenter && (frontClusterCount >= 2 || activeSpan >= 4)));
}

// =========================
// Rear 6-Sensor Receiver: Checks Arrival for the Specific Shape Relayed by Front
// =========================
bool rearMatchesRelayedShape(JunctionShape shape) {
  bool r0 = (rearNorm[0] >= ACTIVE_THRESH);
  bool r1 = (rearNorm[1] >= ACTIVE_THRESH);
  bool r4 = (rearNorm[4] >= ACTIVE_THRESH);
  bool r5 = (rearNorm[5] >= ACTIVE_THRESH);

  bool rearLeftHit  = r0 || (r1 && rearActiveCount >= 2);
  bool rearRightHit = r5 || (r4 && rearActiveCount >= 2);
  bool rearWideHit  = (rearActiveCount >= 3) && (r0 || r1 || r4 || r5);

  switch (shape) {
    case SHAPE_L_LEFT:
    case SHAPE_SIDE_T_LEFT:
      return rearLeftHit || rearWideHit;

    case SHAPE_L_RIGHT:
    case SHAPE_SIDE_T_RIGHT:
      return rearRightHit || rearWideHit;

    case SHAPE_T:
    case SHAPE_PLUS:
      return rearLeftHit || rearRightHit || rearWideHit;

    default:
      return false;
  }
}

bool rearAlreadyHitDuringFrontScan(JunctionShape shape) {
  switch (shape) {
    case SHAPE_L_LEFT:
    case SHAPE_SIDE_T_LEFT:
      return rearHitLeftInScan || rearHitWideInScan;

    case SHAPE_L_RIGHT:
    case SHAPE_SIDE_T_RIGHT:
      return rearHitRightInScan || rearHitWideInScan;

    case SHAPE_T:
    case SHAPE_PLUS:
      return rearHitLeftInScan || rearHitRightInScan || rearHitWideInScan;

    default:
      return false;
  }
}

// =========================
// Priority Action Solver for the 5 Shapes (T, L, -|, |-, +)
// =========================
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
      return (priorityMode == MODE_LEFT) ? -1 : 0;

    case SHAPE_SIDE_T_RIGHT: // |-
      return (priorityMode == MODE_RIGHT) ? 1 : 0;

    case SHAPE_L_LEFT:
      return -1;

    case SHAPE_L_RIGHT:
      return 1;

    default:
      return 0;
  }
}

// =========================
// Smooth Dynamic Speed Calculation
// =========================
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

// =========================
// State Transition & Relay Handoff Helpers
// =========================
void enterFrontScan(unsigned long nowMs, bool initLeft, bool initRight) {
  clearJunctionRelay();
  scanNeedEntryBrake  = (currentSpeed > 135);
  driveState          = STATE_FRONT_SCAN;
  stateStartMs        = nowMs;
  frontCleanStartMs   = 0;
  frontWhiteStartMs   = 0;
  rearLostStartMs     = 0;
  lineLossStartMs     = 0;
  frontScanLeftTicks  = initLeft  ? 2 : 0;
  frontScanRightTicks = initRight ? 2 : 0;
  rearHitLeftInScan   = false;
  rearHitRightInScan  = false;
  rearHitWideInScan   = false;
  rearHitScanMs       = 0;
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

void enterRearOvershoot(unsigned long nowMs) {
  driveState          = STATE_REAR_OVERSHOOT;
  stateStartMs        = nowMs;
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
  driveState          = (pivotDir < 0) ? STATE_PIVOT_LEFT : STATE_PIVOT_RIGHT;
  stateStartMs        = nowMs;
  pivotClearedOldLine = false;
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
  frontScanLeftTicks  = 0;
  frontScanRightTicks = 0;
  integral            = 0.0f;
  filteredDeriv       = 0.0f;
  inStraightZone      = false;
  currentSpeed        = CURVE_SPEED;

  if (TURN_BRAKE_MS > 0) {
    driveState   = STATE_BRAKE_BEFORE_PIVOT;
    stateStartMs = nowMs;
    brakeMotors(); // Zero-reverse L298N short-brake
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

// =========================
// Front Classifier -> Relays Exact Shape (T, L, -|, |-, +) to Rear 6 Sensors
// =========================
void relayFrontShapeToRear(unsigned long nowMs, bool hasStraight, bool rearCleanLine) {
  bool hasLeft  = (frontScanLeftTicks  >= MIN_FRONT_BRANCH_TICKS);
  bool hasRight = (frontScanRightTicks >= MIN_FRONT_BRANCH_TICKS);

  // Drop tiny 1-sided grazing noise (< 8 ticks and < 1/4 of dominant side)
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

  // Pack the relay message from Front 10 -> Rear 6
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
    Serial.println(')');
  }

  // Relayed straight pass-through (no turn needed): resume follow & mute rear until bar passes
  if (relayPacket.actionDir == 0) {
    exitJunctionToFollow(nowMs, POST_CROSSING_COOLDOWN_MS, true);
    return;
  }

  // Turn required: check if rear 6 sensors ALREADY hit the bar while front was scanning (short wheelbase)
  if (rearMatchesRelayedShape(shape)) {
    enterRearOvershoot(nowMs);
    return;
  }

  if (rearAlreadyHitDuringFrontScan(shape)) {
    if (nowMs - rearHitScanMs >= REAR_OVERSHOOT_MIN_MS) {
      beginBrakeAndPivot(nowMs, relayPacket.actionDir, relayPacket.fromStraight);
    } else {
      enterRearOvershoot(nowMs);
    }
    return;
  }

  // Standard handoff: crawl smoothly until rear 6 sensors physically receive the relayed bar
  driveState      = STATE_RELAY_WAIT_REAR;
  stateStartMs    = nowMs;
  rearLostStartMs = 0;
  currentSpeed    = JUNCTION_CRAWL_SPEED;
}

// =========================
// Rear Receiver Execution After Slight Overshoot
// =========================
void executeRelayedJunction(unsigned long nowMs) {
  JunctionShape finalShape = relayPacket.shape;

  // Optional tilt safeguard: if front was tilted and saw only 1 wing,
  // but flat rear bar clearly confirmed BOTH outer tips (r0 and r5), upgrade L->T or -|/|- -> +
  if (ALLOW_REAR_TILT_REFINE && rearOvershootSawR0 && rearOvershootSawR5 &&
      rearOvershootL >= 4 && rearOvershootR >= 4) {
    if (finalShape == SHAPE_L_LEFT || finalShape == SHAPE_L_RIGHT) {
      finalShape = SHAPE_T;
    } else if (finalShape == SHAPE_SIDE_T_LEFT || finalShape == SHAPE_SIDE_T_RIGHT) {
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

// =========================
// Helper: Slew-Rate Limiter
// =========================
inline int16_t slewStep(int16_t current, int16_t target, int16_t maxStep) {
  int16_t diff = target - current;
  if (diff > maxStep)  return current + maxStep;
  if (diff < -maxStep) return current - maxStep;
  return target;
}

// =========================
// Main Track Controller (1000 Hz)
// =========================
void runController(unsigned long nowMs) {
  bool farLeft = false, farRight = false;
  bool leftBranch = false, rightBranch = false;
  bool bothWings = false;
  analyzeVFrontPattern(nowMs, farLeft, farRight, leftBranch, rightBranch, bothWings);

  bool rearEdgeActive   = (rearNorm[0] >= ACTIVE_THRESH) || (rearNorm[5] >= ACTIVE_THRESH);
  bool rearCleanLine    = rearDetected && (rearActiveCount <= 3) && !rearEdgeActive;
  bool rearMuted        = rearPassThroughActive ||
                          ((postJunctionMs != 0) && (nowMs - postJunctionMs < REAR_MUTE_MS));
  bool junctionCooldown = (postJunctionMs != 0) && (nowMs - postJunctionMs < activeCooldownMs);

  // Rear pass-through & clear-lockout tracker in STATE_FOLLOW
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

  // --- STATE 1: Front 10 Sensors Scan & Classify (T, L, -|, |-, +) ---
  if (driveState == STATE_FRONT_SCAN) {
    unsigned long elapsed = nowMs - stateStartMs;

    bool midLeft  = (frontNorm[2] >= ACTIVE_THRESH);
    bool midRight = (frontNorm[7] >= ACTIVE_THRESH);

    // Count front wing evidence across the Scoop-V sweep
    if (farLeft) {
      frontScanLeftTicks += 2;
    } else if (midLeft && (frontActiveCount >= 3 || frontClusterCount >= 2)) {
      frontScanLeftTicks += 1;
    }

    if (farRight) {
      frontScanRightTicks += 2;
    } else if (midRight && (frontActiveCount >= 3 || frontClusterCount >= 2)) {
      frontScanRightTicks += 1;
    }

    // Monitor rear 6 sensors in the background in case short wheelbase hits the bar early
    if (rearNorm[0] >= ACTIVE_THRESH) {
      rearHitLeftInScan = true;
      rearHitScanMs     = nowMs;
    }
    if (rearNorm[5] >= ACTIVE_THRESH) {
      rearHitRightInScan = true;
      rearHitScanMs      = nowMs;
    }
    if (rearActiveCount >= 3 && (rearNorm[0] >= ACTIVE_THRESH || rearNorm[1] >= ACTIVE_THRESH ||
                                 rearNorm[4] >= ACTIVE_THRESH || rearNorm[5] >= ACTIVE_THRESH)) {
      rearHitWideInScan = true;
      rearHitScanMs     = nowMs;
    }

    bool frontWingsOrWide = farLeft || farRight || midLeft || midRight ||
                            (frontActiveCount >= 4) || (frontClusterCount >= 2);

    // Entry brake then steady crawl (gently hold center once wings clear)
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

    // Check if front cleared onto clean continuing straight stem (-|, |-, +)
    if (!frontWingsOrWide && frontDetected) {
      if (frontCleanStartMs == 0) frontCleanStartMs = nowMs;
    } else {
      frontCleanStartMs = 0;
    }

    // Check if front dropped onto all-white (dead-end T or L)
    if (!frontDetected) {
      if (frontWhiteStartMs == 0) frontWhiteStartMs = nowMs;
    } else {
      frontWhiteStartMs = 0;
    }

    bool deadEndConfirmed  = (frontWhiteStartMs != 0) &&
                             (nowMs - frontWhiteStartMs >= FRONT_WHITE_CONFIRM_MS) &&
                             (elapsed >= 18UL);

    bool straightConfirmed = (frontCleanStartMs != 0) &&
                             (nowMs - frontCleanStartMs >= FRONT_STRAIGHT_CONFIRM_MS) &&
                             (elapsed >= FRONT_SCAN_MIN_MS);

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

    // Rear 6 sensors physically arrived at the bar relayed by front!
    if (rearMatchesRelayedShape(relayPacket.shape)) {
      enterRearOvershoot(nowMs);
      return;
    }

    // Keep chassis straight while crawling up to the rear bar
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

    // Safety fallback: if rear loses the line (e.g., tilted off dead-end), execute the relayed turn now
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

    bool rearCleared       = (nowMs - lastRearBarActiveMs >= REAR_POST_CLEAR_MS);
    bool overshootComplete = (elapsed >= REAR_OVERSHOOT_MIN_MS && rearCleared) ||
                             (elapsed >= REAR_OVERSHOOT_MAX_MS);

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

  // --- STATE 5: 2-Stage Tapered Pivot (With Straight-Stem Guard on -| / |- / +) ---
  if (driveState == STATE_PIVOT_LEFT || driveState == STATE_PIVOT_RIGHT) {
    bool centerOnLine     = (frontNorm[4] >= ACTIVE_THRESH || frontNorm[5] >= ACTIVE_THRESH);
    unsigned long elapsed = nowMs - stateStartMs;

    unsigned long clearStartGate = pivotOffStraight ? PIVOT_STRAIGHT_CLEAR_MS : 0UL;
    unsigned long minPivotTime   = pivotOffStraight ? MIN_PIVOT_STRAIGHT_MS   : MIN_PIVOT_DEADEND_MS;

    if (elapsed >= clearStartGate) {
      if (!centerOnLine) {
        if (pivotWhiteStartMs == 0) pivotWhiteStartMs = nowMs;
        if (nowMs - pivotWhiteStartMs >= PIVOT_WHITE_CONFIRM_MS) {
          pivotClearedOldLine = true;
        }
      } else if (!pivotClearedOldLine) {
        pivotWhiteStartMs = 0;
      }
    } else {
      pivotWhiteStartMs = 0;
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

    bool relocked = (elapsed >= minPivotTime) && centerOnLine &&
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

  // Front 10 sensors are the sole junction detector -> scan & relay shape to rear 6 sensors
  bool wideHubHit = (frontActiveCount >= 5) || (frontClusterCount >= 2 && (farLeft || farRight));
  if (!junctionCooldown && (bothWings || leftBranch || rightBranch || wideHubHit)) {
    enterFrontScan(nowMs, farLeft || leftBranch, farRight || rightBranch);
    return;
  }

  // Normal curve line loss: immediate in-place recovery (no overshoot)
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

  // Smoothly tapered rear heading alignment on straights
  float headingTerm = 0.0f;
  if (rearCleanLine && !rearMuted && frontClusterCount == 1 && absErr < 16.0f) {
    float khTaper = 1.0f - (absErr * (1.0f / 16.0f));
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

  // Smooth differential arcs: keep inner wheel >= 0 on curves; light reverse only at outer tip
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

// =========================
// Fast Shift-Register LED Visualizers (Dirty-Cached)
// =========================
void displayRearViewLEDs() {
  uint8_t ledBits = 0b10000001; // Outer frame LEDs ON = Rear View
  for (uint8_t i = 0; i < REAR_COUNT; i++) {
    if (rearNorm[i] >= ACTIVE_THRESH) {
      ledBits |= (uint8_t)(1U << (i + 1));
    }
  }
  writeLEDs(ledBits);
}

void updateStatusLEDs(unsigned long nowMs) {
  if (!isRunning && showModeBanner) {
    if (nowMs - modeBannerStartMs < MODE_BANNER_TIME_MS) {
      bool onPhase = ((nowMs - modeBannerStartMs) / 110UL) % 2 == 0;
      writeLEDs(onPhase ? getModeLedPattern() : 0x00);
      return;
    } else {
      showModeBanner = false;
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

// =========================
// Serial Bench Debug (10 Hz @ 115200 baud when DEBUG_SERIAL = true)
// =========================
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

// =========================
// Fast Atomic Motor Helpers (Verified Physical Config - L298N)
// =========================
void stopMotors() {
  if (motorCacheValid && lastMotorL == 0 && lastMotorR == 0) return;
  motorCacheValid = true;
  lastMotorL = 0;
  lastMotorR = 0;

#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__)
  PORTC &= ~0x1E; // IN1..IN4 (PC1..PC4) LOW = Coast stop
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
  PORTC |= 0x1E; // IN1..IN4 (PC1..PC4) ALL HIGH = L298N active short-brake (zero reverse)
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
  // Physical LEFT  -> ENB (6), IN3 (PC3), IN4 (PC4) | Forward: PC4 HIGH
  // Physical RIGHT -> ENA (5), IN1 (PC1), IN2 (PC2) | Forward: PC1 HIGH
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

  analogWrite(ENB, (uint8_t)pwmL); // Left motor PWM
  analogWrite(ENA, (uint8_t)pwmR); // Right motor PWM
}