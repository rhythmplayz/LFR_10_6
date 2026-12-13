// =========================
// Pin Definitions (Matched to your configuration)
// =========================
#define BTN1_PIN  2  // External 10k pull-down to GND
#define BTN2_PIN  3  // External 10k pull-down to GND

#define DATA_PIN  11 // 74HC595 DS
#define LATCH_PIN 12 // 74HC595 STCP
#define CLOCK_PIN 13 // 74HC595 SHCP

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

int testMode = 0;
unsigned long lastModeChange = 0;
const unsigned long MODE_DURATION = 10000; // 10 seconds per test mode

unsigned long lastIRPrint = 0;
unsigned long lastMotorChange = 0;
int motorTestStep = 0;
byte ledPattern = 1;

bool lastBtn1State = LOW;
bool lastBtn2State = LOW;
bool btnTestInitialized = false;

void setup() {
  Serial.begin(9600);

  // Button pins (STRICTLY INPUT for external 10k pull-down resistors)
  pinMode(BTN1_PIN, INPUT);
  pinMode(BTN2_PIN, INPUT);

  // Motor pins
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // Shift Register pins
  pinMode(DATA_PIN, OUTPUT);
  pinMode(CLOCK_PIN, OUTPUT);
  pinMode(LATCH_PIN, OUTPUT);

  // MUX pins
  pinMode(MUX_S0, OUTPUT);
  pinMode(MUX_S1, OUTPUT);
  pinMode(MUX_S2, OUTPUT);
  pinMode(MUX_S3, OUTPUT);
  pinMode(MUX_SIG, INPUT);

  stopMotors();
  writeLEDs(0);

  Serial.println("=== AUTOMATIC HARDWARE TEST SKETCH ===");
  Serial.println("Cycling tests automatically every 10 seconds.");
  Serial.println("Mode 0: IR MUX Test");
  Serial.println("Mode 1: Motor Test");
  Serial.println("Mode 2: Shift Register (LED) Test");
  Serial.println("Mode 3: Button Test (BTN1 & BTN2)");
  Serial.println("======================================");
  Serial.println("\n--- Starting Mode 0: IR MUX Test ---");
}

void loop() {
  // Auto-cycle test modes every 10 seconds
  if (millis() - lastModeChange >= MODE_DURATION) {
    lastModeChange = millis();

    testMode++;
    if (testMode > 3) testMode = 0;

    Serial.print("\n--- Auto-Switched to Mode ");
    Serial.print(testMode);
    Serial.println(" ---");

    // Reset states on mode change
    stopMotors();
    writeLEDs(0);
    motorTestStep = 0;
    lastMotorChange = millis() - 1500; // Start step 0 immediately
    btnTestInitialized = false;
  }

  // Run the currently active test
  switch (testMode) {
    case 0:
      testIRArray();
      break;
    case 1:
      testMotors();
      break;
    case 2:
      testLEDs();
      break;
    case 3:
      testButtons();
      break;
  }
}

// =========================
// TEST 0: 16-Channel IR Mux
// =========================
void testIRArray() {
  if (millis() - lastIRPrint >= 250) {
    lastIRPrint = millis();

    Serial.print("IR Values: ");
    for (int i = 0; i < 16; i++) {
      digitalWrite(MUX_S0, (i >> 0) & 1);
      digitalWrite(MUX_S1, (i >> 1) & 1);
      digitalWrite(MUX_S2, (i >> 2) & 1);
      digitalWrite(MUX_S3, (i >> 3) & 1);
      delayMicroseconds(10); // Settle time

      int val = analogRead(MUX_SIG);

      Serial.print(i);
      Serial.print("[");
      Serial.print(val);
      Serial.print("] ");
    }
    Serial.println();
  }
}

// =========================
// TEST 1: Motors
// =========================
void testMotors() {
  // 1.5s per step so all 6 steps complete within the 10-second window
  if (millis() - lastMotorChange >= 1500) {
    lastMotorChange = millis();

    switch (motorTestStep) {
      case 0:
        Serial.println("Motors: LEFT FORWARD only (Speed 100)");
        setMotors(100, 0);
        break;
      case 1:
        Serial.println("Motors: LEFT REVERSE only (Speed 100)");
        setMotors(-100, 0);
        break;
      case 2:
        Serial.println("Motors: RIGHT FORWARD only (Speed 100)");
        setMotors(0, 100);
        break;
      case 3:
        Serial.println("Motors: RIGHT REVERSE only (Speed 100)");
        setMotors(0, -100);
        break;
      case 4:
        Serial.println("Motors: BOTH FORWARD (Speed 100)");
        setMotors(100, 100);
        break;
      case 5:
        Serial.println("Motors: STOPPED");
        stopMotors();
        break;
    }

    motorTestStep++;
    if (motorTestStep > 5) motorTestStep = 0;
  }
}

// =========================
// TEST 2: Shift Register (LEDs)
// =========================
void testLEDs() {
  static unsigned long lastLEDChange = 0;
  static bool shiftLeft = true;

  if (millis() - lastLEDChange >= 200) {
    lastLEDChange = millis();

    writeLEDs(ledPattern);

    if (shiftLeft) {
      ledPattern = ledPattern << 1;
      if (ledPattern >= 128) shiftLeft = false;
    } else {
      ledPattern = ledPattern >> 1;
      if (ledPattern <= 1) shiftLeft = true;
    }
  }
}

// =========================
// TEST 3: Buttons (D2 & D3)
// =========================
void testButtons() {
  bool btn1State = digitalRead(BTN1_PIN);
  bool btn2State = digitalRead(BTN2_PIN);

  if (!btnTestInitialized) {
    btnTestInitialized = true;
    lastBtn1State = btn1State;
    lastBtn2State = btn2State;
    Serial.print("Press Button 1 (D2) or Button 2 (D3). Initial state -> BTN1: ");
    Serial.print(btn1State == HIGH ? "HIGH" : "LOW");
    Serial.print(" | BTN2: ");
    Serial.println(btn2State == HIGH ? "HIGH" : "LOW");
    return;
  }

  if (btn1State != lastBtn1State) {
    delay(30); // Simple debounce
    btn1State = digitalRead(BTN1_PIN);
    if (btn1State != lastBtn1State) {
      lastBtn1State = btn1State;
      Serial.println(btn1State == HIGH ? "Button 1 (D2): PRESSED" : "Button 1 (D2): RELEASED");
    }
  }

  if (btn2State != lastBtn2State) {
    delay(30); // Simple debounce
    btn2State = digitalRead(BTN2_PIN);
    if (btn2State != lastBtn2State) {
      lastBtn2State = btn2State;
      Serial.println(btn2State == HIGH ? "Button 2 (D3): PRESSED" : "Button 2 (D3): RELEASED");
    }
  }
}

// =========================
// Helper Functions
// =========================
void writeLEDs(byte data) {
  digitalWrite(LATCH_PIN, LOW);
  shiftOut(DATA_PIN, CLOCK_PIN, LSBFIRST, data);
  digitalWrite(LATCH_PIN, HIGH);
}

void stopMotors() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

void setMotors(int speedL, int speedR) {
  // Left Motor (IN1, IN2)
  if (speedL >= 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
  }

  // Right Motor (IN3, IN4)
  if (speedR >= 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  }

  analogWrite(ENA, constrain(abs(speedL), 0, 255));
  analogWrite(ENB, constrain(abs(speedR), 0, 255));
}