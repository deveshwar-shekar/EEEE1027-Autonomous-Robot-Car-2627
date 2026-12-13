#include <Arduino.h>
#include <LiquidCrystal.h>

// ==========================================
// WEEK 3 - TASK III: OBSTACLE DETECTION
// Follow the line. Obstacle ahead:
//   closer than SLOW_DIST_CM -> slow down
//   closer than STOP_DIST_CM -> stop and wait
//   obstacle removed         -> carry on
//
// WIRING: MPU-6050 UNPLUGGED for this task
//   HC-SR04 VCC  -> 5V
//   HC-SR04 GND  -> GND
//   HC-SR04 Trig -> A4
//   HC-SR04 Echo -> A5
// ==========================================

// --- LCD Keypad Shield pin mapping ---
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// --- Motor pins (L298N) ---
const uint8_t _ENA = 3;   // Left motor speed
const uint8_t _ENB = 11;  // Right motor speed
const uint8_t IN1 = A1;   // Left motor
const uint8_t IN2 = A2;
const uint8_t IN3 = A3;   // Right motor
const uint8_t IN4 = 1;    // D1 (TX) - unplug during upload, no Serial used

// --- Ultrasonic sensor (HC-SR04) ---
const uint8_t TRIG_PIN = A4;   // was MPU SDA
const uint8_t ECHO_PIN = A5;   // was MPU SCL

// --- Line Sensors ---
const int sensorLeft  = 12;  // Custom Veroboard sensor
const int sensorRight = 13;  // Commercial KY-033 sensor
int svl = 0;
int svr = 0;

// ==========================================
// TASK III SETTINGS
// ==========================================
const float STOP_DIST_CM = 15.0;   // closer than this -> STOP
const float SLOW_DIST_CM = 30.0;   // closer than this -> SLOW DOWN
const unsigned long PING_EVERY_MS = 60;   // HC-SR04 needs ~60 ms between pings

// --- Speeds (same as your Task 1 code) ---
const int NORMAL_SPEED = 115;
const int SLOW_SPEED   = 90;    // if the car stalls when slow, raise this
const int TURN_BOOST   = 80;    // outer wheel in a turn = baseSpeed + 80

int baseSpeed = NORMAL_SPEED;
float obstacleCm = 999.0;       // latest distance to obstacle
unsigned long lastPingTime = 0;
unsigned long lastLcdUpdate = 0;
bool isMoving = false;
unsigned long moveStartTime = 0;

// ==========================================
// ULTRASONIC
// ==========================================

// returns distance in cm, or 999 if nothing in range
float readDistanceCm() {
  // 1. Trig HIGH for 10 us -> sensor sends 8 pulses at 40 kHz
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // 2. Echo HIGH time = time for sound to go there and back
  //    timeout 25000 us (~4 m) so the code never freezes
  unsigned long echoTime = pulseIn(ECHO_PIN, HIGH, 25000UL);

  if (echoTime == 0) {
    return 999.0;   // no echo -> nothing in front
  }

  // 3. distance = (0.034 cm/us x time) / 2   (from the lecture slide)
  return (0.034 * echoTime) / 2.0;
}

// ==========================================
// MOTOR CONTROL FUNCTIONS (same as your code)
// ==========================================

void driveForward() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(_ENA, baseSpeed);
  analogWrite(_ENB, baseSpeed);
}

void stopMotors() {
  analogWrite(_ENA, 0);
  analogWrite(_ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void turnRight() {
  // Left motor forward, right motor short reverse -> car turns RIGHT
  int fastSpeed = baseSpeed + TURN_BOOST;
  if (fastSpeed > 255) fastSpeed = 255;
  analogWrite(_ENA, baseSpeed);
  analogWrite(_ENB, fastSpeed);

  // right backward for a moment
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  delay(245);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);

  // left forward
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
}

void turnLeft() {
  // Right motor forward, left motor short reverse -> car turns LEFT
  int fastSpeed = baseSpeed + TURN_BOOST;
  if (fastSpeed > 255) fastSpeed = 255;
  analogWrite(_ENA, fastSpeed);
  analogWrite(_ENB, baseSpeed);

  // left backward for a moment
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  delay(245);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);

  // right forward
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void followLine() {
  // LOW = white, HIGH = black
  svl = digitalRead(sensorLeft);
  svr = digitalRead(sensorRight);

  if (svl == LOW && svr == LOW) {
    driveForward();
  }
  else if (svl == LOW && svr == HIGH) {
    turnLeft();
  }
  else if (svl == HIGH && svr == LOW) {
    turnRight();
  }
  else {
    stopMotors();   // both black -> stop
  }
}

// ==========================================
// LCD   Row 0: obstacle distance   Row 1: what the car is doing
// ==========================================
void updateLCD(const char* status) {
  lcd.setCursor(0, 0);
  lcd.print("Obs: ");
  if (obstacleCm >= 999.0) {
    lcd.print("---");
  } else {
    lcd.print(obstacleCm, 1);
  }
  lcd.print(" cm     ");

  lcd.setCursor(0, 1);
  lcd.print(status);
  lcd.print("            ");
}

void setup() {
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

  // Ultrasonic Init
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Press SELECT to");
  lcd.setCursor(0, 1);
  lcd.print("start Task 3");
}

void loop() {
  // --- measure the obstacle every 60 ms (also while waiting, so you can test it) ---
  if (millis() - lastPingTime >= PING_EVERY_MS) {
    lastPingTime = millis();
    obstacleCm = readDistanceCm();
  }

  // ==========================================
  // WAITING FOR SELECT BUTTON
  // ==========================================
  if (!isMoving) {
    int btnValue = analogRead(A0);
    if (btnValue >= 600 && btnValue < 800) {
      isMoving = true;
      moveStartTime = millis();
      lcd.clear();
    }
    return;
  }

  // ==========================================
  // RUNNING: decide what to do from the obstacle distance
  // ==========================================
  const char* status;

  if (obstacleCm < STOP_DIST_CM) {
    // 1. too close -> STOP and wait until it is removed
    stopMotors();
    status = "STOP: OBSTACLE";
  }
  else if (obstacleCm < SLOW_DIST_CM) {
    // 2. getting close -> SLOW DOWN, keep following the line
    baseSpeed = SLOW_SPEED;
    followLine();
    status = "SLOW";
  }
  else {
    // 3. path clear -> normal line following
    baseSpeed = NORMAL_SPEED;
    followLine();
    status = "GO";
  }

  // --- LCD every 0.2 s ---
  if (millis() - lastLcdUpdate >= 200) {
    lastLcdUpdate = millis();
    updateLCD(status);
  }

  // --- SELECT to stop (after the first 1 s) ---
  int btnValue = analogRead(A0);
  if (btnValue >= 600 && btnValue < 800 && (millis() - moveStartTime > 1000)) {
    stopMotors();
    isMoving = false;
    lcd.clear();
    lcd.print("Stopped");
    delay(500);   // so the same press doesn't restart it
  }
}
