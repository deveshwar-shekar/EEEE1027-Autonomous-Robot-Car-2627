#include <Arduino.h>
#include <LiquidCrystal.h>

// --- LCD Keypad Shield pin mapping ---
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// --- Motor pins (L298N) ---
const uint8_t _ENA = 3;   // Left motor speed
const uint8_t _ENB = 11;  // Right motor speed
const uint8_t IN1 = A1;   // Left motor
const uint8_t IN2 = A2;
const uint8_t IN3 = A3;   // Right motor
const uint8_t IN4 = A4;

// --- Optical Encoder Pins ---
const uint8_t ENCODER_LEFT_PIN  = 2;   // hardware interrupt
const uint8_t ENCODER_RIGHT_PIN = A5;  // pin-change interrupt

// --- Line Sensors ---
const int sensorLeft  = 12;  // Custom Veroboard sensor
const int sensorRight = 13;  // Commercial KY-033 sensor
int svl = 0;
int svr = 0;

// --- Encoder Disc Specifications ---
const uint8_t SLOTS_PER_REV = 20;
const float WHEEL_CIRCUMFERENCE_CM = 20.42f;
const float DIST_CALIBRATION = 0.85f;     // CALIBRATION: measured real distance / calculated distance
const unsigned long DEBOUNCE_US = 2000;   // NEW: ignore pulses closer than 2 ms

// --- Auto-stop setting ---
const unsigned long NO_MOVE_TIME = 1000;  // ms with no pulses = car has stopped

// --- Volatile pulse counters ---
volatile long leftPulseCount  = 0;        // CHANGED: signed, so reverse can subtract
volatile long rightPulseCount = 0;
volatile unsigned long lastPulseTime = 0; // time of last wheel pulse (ms)
volatile unsigned long lastLeftUs  = 0;   // NEW: for debounce
volatile unsigned long lastRightUs = 0;

// NEW: wheel direction, +1 = forward, -1 = backward
volatile int leftDir  = 1;
volatile int rightDir = 1;

void isrLeftWheel() {
  unsigned long now = micros();
  if (now - lastLeftUs > DEBOUNCE_US) {
    leftPulseCount += leftDir;
    lastLeftUs = now;
    lastPulseTime = millis();
  }
}

// A5 pin-change interrupt: fires on both edges, so only count when it goes HIGH
ISR(PCINT1_vect) {
  if (digitalRead(ENCODER_RIGHT_PIN) == HIGH) {
    unsigned long now = micros();
    if (now - lastRightUs > DEBOUNCE_US) {
      rightPulseCount += rightDir;
      lastRightUs = now;
      lastPulseTime = millis();
    }
  }
}

unsigned long lastSampleTime = 0;
unsigned long lastTimeUpdate = 0;   // for real-time timer on LCD
float totalDistanceCm = 0.0;

// --- State Machine Variables ---
bool isMoving = false;
unsigned long moveStartTime = 0;

// --- Motor Control Functions ---

void driveBackward() {
  leftDir = -1;
  rightDir = -1;
  analogWrite(_ENA, 115);
  analogWrite(_ENB, 115);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void driveForward() {
  leftDir = 1;
  rightDir = 1;
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(_ENA, 115);
  analogWrite(_ENB, 115);
}

void stopMotors() {
  // direction kept as-is, so any coasting is counted the right way
  digitalWrite(_ENA, 0);
  digitalWrite(_ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void turnRight() {
  // Left motor forward, right motor short reverse -> car turns RIGHT
  analogWrite(_ENA, 105);
  analogWrite(_ENB, 180);

  // right backward for a moment
  rightDir = -1;
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  delay(245);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);

  // left forward
  leftDir = 1;
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
}

void turnLeft() {
  // Right motor forward, left motor short reverse -> car turns LEFT
  analogWrite(_ENA, 180);
  analogWrite(_ENB, 105);

  // left backward for a moment
  leftDir = -1;
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  delay(245);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);

  // right forward
  rightDir = 1;
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

// shows final time + distance (used by SELECT stop and auto-stop)
void showFinalResult(unsigned long endTime) {
  isMoving = false;
  stopMotors();

  // add any pulses counted since the last 1 s sample
  noInterrupts();
  long l = leftPulseCount;
  long r = rightPulseCount;
  leftPulseCount  = 0;
  rightPulseCount = 0;
  interrupts();
  totalDistanceCm += ((l + r) / 2.0f / SLOTS_PER_REV) * WHEEL_CIRCUMFERENCE_CM * DIST_CALIBRATION;  // CALIBRATION

  float totalTimeSec = (endTime - moveStartTime) / 1000.0f;

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Time: ");
  lcd.print(totalTimeSec, 1);
  lcd.print(" s");

  lcd.setCursor(0, 1);
  lcd.print("Dist: ");
  lcd.print(totalDistanceCm, 1);
  lcd.print(" cm");

  Serial.print("FINAL  Time: ");
  Serial.print(totalTimeSec);
  Serial.print(" s  Dist: ");
  Serial.println(totalDistanceCm);
}

void setup() {
  Serial.begin(115200);

  // LCD Init
  lcd.begin(16, 2);

  // Motor Init
  pinMode(_ENA, OUTPUT);
  pinMode(_ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  stopMotors();

  // Sensor Init
  pinMode(sensorLeft, INPUT);
  pinMode(sensorRight, INPUT);

  // Encoder Init
  pinMode(ENCODER_LEFT_PIN, INPUT_PULLUP);
  pinMode(ENCODER_RIGHT_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_PIN), isrLeftWheel, RISING);
  PCICR  |= (1 << PCIE1);     // enable pin-change interrupts on A0-A5
  PCMSK1 |= (1 << PCINT13);   // only listen to A5

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Press SELECT to");
  lcd.setCursor(0, 1);
  lcd.print("start tracking");
}

void loop() {
  unsigned long currentTime = millis();

  // ==========================================
  // STATE 1: WAITING FOR SELECT BUTTON
  // ==========================================
  if (!isMoving) {
    int btnValue = analogRead(A0);

    // SELECT button pressed to START
    if (btnValue >= 600 && btnValue < 800) {
      isMoving = true;
      moveStartTime = currentTime;
      lastSampleTime = currentTime;
      lastTimeUpdate = currentTime;

      // Reset distance and counters
      totalDistanceCm = 0.0;
      noInterrupts();
      leftPulseCount = 0;
      rightPulseCount = 0;
      lastPulseTime = currentTime;
      interrupts();

      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("Time: 0.0 s");
      lcd.setCursor(0, 1);
      lcd.print("Dist: 0.0 cm");

      // Start moving
      driveForward();
    }
  }

  // ==========================================
  // STATE 2: LINE FOLLOWING AND DISTANCE TRACKING
  // ==========================================
  else {

    // --- 1. Line Following Logic ---
    // LOW = white, HIGH = black
    svl = digitalRead(sensorLeft);
    svr = digitalRead(sensorRight);

    if (svl == LOW && svr == LOW) {
      // Both see white -> Straight
      Serial.println("  --> STRAIGHT");
      driveForward();
    }
    else if (svl == LOW && svr == HIGH) {
      // Right sees black -> Turn Right
      Serial.println("  --> RIGHT");
      turnLeft();
    }
    else if (svl == HIGH && svr == LOW) {
      // Left sees black -> Turn Left
      Serial.println("  --> LEFT");
      turnRight();
    }
    else {
      // Both see black -> Stop
      Serial.println("  --> STOP");
      stopMotors();
    }

    // --- Real-time timer on LCD (Row 1) every 0.1 s ---
    if (millis() - lastTimeUpdate >= 100) {
      lastTimeUpdate = millis();
      float elapsedSec = (millis() - moveStartTime) / 1000.0f;

      lcd.setCursor(0, 0);
      lcd.print("Time: ");
      lcd.print(elapsedSec, 1);
      lcd.print(" s   ");       // spaces clear old digits
    }

    // --- 2. Calculate Distance Every 1 Second ---
    if (currentTime - lastSampleTime >= 1000) {
      lastSampleTime = currentTime;

      noInterrupts();
      long currentLeftPulses  = leftPulseCount;
      long currentRightPulses = rightPulseCount;
      leftPulseCount  = 0;
      rightPulseCount = 0;
      interrupts();

      float avgPulses = (currentLeftPulses + currentRightPulses) / 2.0f;
      float distanceThisSecond = (avgPulses / SLOTS_PER_REV) * WHEEL_CIRCUMFERENCE_CM * DIST_CALIBRATION;  // CALIBRATION

      totalDistanceCm += distanceThisSecond;

      // Update Screen with Live Distance (Row 2)
      lcd.setCursor(0, 1);
      lcd.print("Dist: ");
      lcd.print(totalDistanceCm, 1);
      lcd.print(" cm  ");

      // debug: pulses per second for each wheel
      Serial.print("L: ");
      Serial.print(currentLeftPulses);
      Serial.print("  R: ");
      Serial.println(currentRightPulses);
    }

    // --- Auto-stop when distance stays constant ---
    noInterrupts();
    unsigned long lastPulse = lastPulseTime;
    interrupts();

    if (millis() - lastPulse >= NO_MOVE_TIME) {
      // no wheel movement for 1 s -> car has stopped
      // time stops at the last moment the wheels moved
      showFinalResult(lastPulse);
      return;
    }

    // --- 3. Check SELECT Button to STOP ---
    int btnValue = analogRead(A0);

    // the > 1000 ms check stops it ending straight away if SELECT is held too long at start
    if (btnValue >= 600 && btnValue < 800 && (currentTime - moveStartTime > 1000)) {
      showFinalResult(currentTime);
    }
  }
}
