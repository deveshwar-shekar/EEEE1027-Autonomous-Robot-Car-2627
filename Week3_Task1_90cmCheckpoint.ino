#include <Arduino.h>
#include <LiquidCrystal.h>
#include <Wire.h>          // NEW: I2C for MPU-6050

// --- LCD Keypad Shield pin mapping ---
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// --- Motor pins (L298N) ---
const uint8_t _ENA = 3;   // Left motor speed
const uint8_t _ENB = 11;  // Right motor speed
const uint8_t IN1 = A1;   // Left motor
const uint8_t IN2 = A2;
const uint8_t IN3 = A3;   // Right motor
const uint8_t IN4 = 1;    // CHANGED: IN4 on D1 (TX). Serial is NOT used in this version

// --- Optical Encoder (LEFT wheel only now) ---
const uint8_t ENCODER_LEFT_PIN = 2;   // hardware interrupt
// right encoder REMOVED -> A5 is now SCL for the MPU-6050  

// --- MPU-6050 (SDA = A4, SCL = A5) ---
const uint8_t MPU_ADDR = 0x68;
const int RAMP_SIGN = 1;   // if the angle goes NEGATIVE when climbing, change this to -1

// --- Line Sensors ---
const int sensorLeft  = 12;  // Custom Veroboard sensor
const int sensorRight = 13;  // Commercial KY-033 sensor
int svl = 0;
int svr = 0;

// --- Encoder Disc Specifications ---
const uint8_t SLOTS_PER_REV = 20;
const float WHEEL_CIRCUMFERENCE_CM = 20.42f;
const float DIST_CALIBRATION = 0.425f;    // CHANGED 0.85 -> 0.425: LCD was showing 2x the real distance
const unsigned long DEBOUNCE_US = 2000;   // ignore pulses closer than 2 ms

// ==========================================
// WEEK 3 SETTINGS - CHANGE THESE FOR YOUR GROUP
// ==========================================
const float GROUP_DIST_CM = 90.0;          // CHANGED 180 -> 90: same real stop point, LCD now shows 90
const unsigned long TIMED_STOP_MS = 2000;   // ODD group = 2000, EVEN group = 3000
const unsigned long TOP_STOP_MS = 4000;     // Task II: stop 4 s at top of ramp

// --- Ramp / spin tuning ---
const float RAMP_UP_DEG = 6.0;        // CHANGED 8 -> 6: boost kicks in earlier on the ramp
const float FLAT_DEG = 4.0;           // angle below this = flat again
const unsigned long HOLD_MS = 300;    // angle must stay like that for 300 ms (ignores bumps)
const float SPIN_TARGET_DEG = 345.0;  // stop spin a bit before 360, the car coasts the rest
const int NORMAL_SPEED = 115;         // CHANGED 100 -> 130
const int RAMP_SPEED   = 255;         // CHANGED 170 -> 230: more power to climb (max 255)
const int TURN_BOOST   = 80;          // NEW: outer wheel in a turn = baseSpeed + 80
const int SPIN_SPEED   = 150;

// --- Auto-stop setting ---
const unsigned long NO_MOVE_TIME = 1000;  // ms with no pulses = car has stopped

// --- Volatile encoder variables ---
volatile long leftPulseCount = 0;          // signed, so reverse can subtract
volatile unsigned long lastPulseTime = 0;  // time of last wheel pulse (ms)
volatile unsigned long lastLeftUs = 0;     // for debounce
volatile int leftDir = 1;                  // +1 = forward, -1 = backward, 0 = don't count

void isrLeftWheel() {
  unsigned long now = micros();
  if (now - lastLeftUs > DEBOUNCE_US) {
    leftPulseCount += leftDir;
    lastLeftUs = now;
    lastPulseTime = millis();
  }
}

// --- Stages of the run ---
const int STAGE_TO_RAMP    = 0;  // line follow until the ramp starts
const int STAGE_CLIMB      = 1;  // going up, record the biggest angle
const int STAGE_TOP_STOP   = 2;  // stop 4 s at the top
const int STAGE_SPIN       = 3;  // rotate 360 using the gyro
const int STAGE_DOWN       = 4;  // follow line down the ramp
const int STAGE_COUNT      = 5;  // after the ramp: follow for X0 cm
const int STAGE_TIMED_STOP = 6;  // stop 2 s / 3 s
const int STAGE_FINAL      = 7;  // continue to the end

int stage = STAGE_TO_RAMP;
unsigned long stageStartTime = 0;   // when the current stop started
unsigned long holdStart = 0;        // for the 300 ms "hold" checks (0 = not counting)
bool sawDownSlope = false;

unsigned long lastTimeUpdate = 0;   // LCD refresh timer
bool isMoving = false;
unsigned long moveStartTime = 0;
int baseSpeed = NORMAL_SPEED;

long tripStartPulses = 0;   // pulse count when the X0 count starts
long savedPulses = 0;       // pulse count before the spin (spin is not distance)

// --- MPU values ---
int16_t ax, ay, az, gx, gy, gz;
float rampAngle = 0.0;      // filtered tilt angle (deg)
float maxRampAngle = 0.0;   // biggest angle seen while climbing
float gyroZOffset = 0.0;    // gyro drift, measured at start-up
float angleOffset = 0.0;    // NEW: angle when sitting flat, measured at start-up
float yawAngle = 0.0;       // how far we have spun (deg)
unsigned long lastYawUs = 0;

// ==========================================
// MPU-6050 FUNCTIONS
// ==========================================

void mpuInit() {
  Wire.begin();
  Wire.setWireTimeout(3000, true);   // NEW: don't freeze forever if the MPU wire is loose
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);   // power register
  Wire.write(0);      // wake up
  Wire.endTransmission();

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);   // gyro config
  Wire.write(0x08);   // +-500 deg/s (spinning can go past 250)
  Wire.endTransmission();
  // accelerometer left at default +-2g
}

void readMPU() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);   // first data register
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, (uint8_t)14);

  ax = Wire.read() << 8 | Wire.read();
  ay = Wire.read() << 8 | Wire.read();
  az = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();            // temperature, not needed
  gx = Wire.read() << 8 | Wire.read();
  gy = Wire.read() << 8 | Wire.read();
  gz = Wire.read() << 8 | Wire.read();
}

// tilt angle from gravity: assumes the MPU X axis points to the FRONT of the car
void updateRampAngle() {
  float newAngle = atan2((float)ax, sqrt((float)ay * ay + (float)az * az)) * 180.0 / PI;
  newAngle = newAngle * RAMP_SIGN - angleOffset;   // NEW: subtract flat reading -> flat = 0
  rampAngle = 0.9 * rampAngle + 0.1 * newAngle;   // smooth out motor vibration
}

// adds up gyro Z rate x time = how many degrees we turned
void updateYaw() {
  unsigned long now = micros();
  float dt = (now - lastYawUs) / 1000000.0;
  lastYawUs = now;
  float rateZ = (gz - gyroZOffset) / 65.5;   // 65.5 LSB per deg/s at +-500 range
  yawAngle += rateZ * dt;
}

void calibrateGyro() {
  long sum = 0;
  for (int i = 0; i < 200; i++) {
    readMPU();
    sum += gz;
    delay(3);
  }
  gyroZOffset = sum / 200.0;
}

// NEW: measure the angle while sitting flat, so flat ground reads 0 deg
void calibrateAngle() {
  float sum = 0;
  for (int i = 0; i < 200; i++) {
    readMPU();
    sum += atan2((float)ax, sqrt((float)ay * ay + (float)az * az)) * 180.0 / PI * RAMP_SIGN;
    delay(3);
  }
  angleOffset = sum / 200.0;
  rampAngle = 0.0;
}

// ==========================================
// ENCODER HELPERS
// ==========================================

long getLeftPulses() {
  noInterrupts();
  long p = leftPulseCount;
  interrupts();
  return p;
}

float pulsesToCm(long pulses) {
  return ((float)pulses / SLOTS_PER_REV) * WHEEL_CIRCUMFERENCE_CM * DIST_CALIBRATION;
}

// ==========================================
// MOTOR CONTROL FUNCTIONS
// ==========================================

void driveBackward() {
  leftDir = -1;
  analogWrite(_ENA, baseSpeed);
  analogWrite(_ENB, baseSpeed);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void driveForward() {
  leftDir = 1;
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(_ENA, baseSpeed);   // CHANGED: uses baseSpeed so it can push harder on the ramp
  analogWrite(_ENB, baseSpeed);
}

void stopMotors() {
  // direction kept as-is, so any coasting is counted the right way
  analogWrite(_ENA, 0);
  analogWrite(_ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void turnRight() {
  // Left motor forward, right motor short reverse -> car turns RIGHT
  // CHANGED: speeds follow baseSpeed, so turns get more power on the ramp too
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
  leftDir = 1;
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
}

void turnLeft() {
  // Right motor forward, left motor short reverse -> car turns LEFT
  // CHANGED: speeds follow baseSpeed, so turns get more power on the ramp too
  int fastSpeed = baseSpeed + TURN_BOOST;
  if (fastSpeed > 255) fastSpeed = 255;
  analogWrite(_ENA, fastSpeed);
  analogWrite(_ENB, baseSpeed);

  // left backward for a moment
  leftDir = 0;   // CHANGED -1 -> 0: don't count the left wheel's short reverse in a turn,
                 // the car is still going forward along the line
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  delay(245);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);

  // right forward
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

// spin on the spot: left forward, right backward
void spinOnSpot() {
  leftDir = 1;
  analogWrite(_ENA, SPIN_SPEED);
  analogWrite(_ENB, SPIN_SPEED);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

// same line following logic as before, just moved into a function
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
// LCD
// ==========================================

// Row 0: time + angle   Row 1: distance + what the car is doing
void updateLCD() {
  float elapsedSec = (millis() - moveStartTime) / 1000.0f;

  // before/while climbing show the live angle, after the top show the measured ramp angle
  float showAngle = rampAngle;
  if (stage >= STAGE_TOP_STOP) {
    showAngle = maxRampAngle;
  }

  lcd.setCursor(0, 0);
  lcd.print("T:");
  lcd.print(elapsedSec, 1);
  lcd.print("s A:");
  lcd.print(showAngle, 1);
  lcd.print("   ");

  // during the X0 part, show the distance since the ramp, otherwise total distance
  float showDist;
  if (stage == STAGE_COUNT || stage == STAGE_TIMED_STOP) {
    showDist = pulsesToCm(getLeftPulses() - tripStartPulses);
  } else {
    showDist = pulsesToCm(getLeftPulses());
  }

  lcd.setCursor(0, 1);
  lcd.print("D:");
  lcd.print(showDist, 1);
  lcd.print("cm ");
  if (stage == STAGE_CLIMB)      lcd.print("UP  ");
  else if (stage == STAGE_TOP_STOP)   lcd.print("TOP ");
  else if (stage == STAGE_SPIN)       lcd.print("SPIN");
  else if (stage == STAGE_DOWN)       lcd.print("DOWN");
  else if (stage == STAGE_COUNT)      lcd.print("X0  ");
  else if (stage == STAGE_TIMED_STOP) lcd.print("STOP");
  else                                lcd.print("    ");
}

// shows final time + distance (used by SELECT stop and auto-stop)
void showFinalResult(unsigned long endTime) {
  isMoving = false;
  stopMotors();

  float totalDistanceCm = pulsesToCm(getLeftPulses());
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

  // Encoder Init (left only)
  pinMode(ENCODER_LEFT_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_PIN), isrLeftWheel, RISING);
  // REMOVED: PCICR / PCMSK1 lines for the A5 encoder - A5 is I2C now

  // MPU Init - keep the car STILL while this runs
  lcd.clear();
  lcd.print("Calibrating...");
  mpuInit();
  calibrateGyro();
  calibrateAngle();   // NEW: flat ground = 0 deg

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Press SELECT to");
  lcd.setCursor(0, 1);
  lcd.print("start Task 1");   // CHANGED
}

void loop() {
  unsigned long currentTime = millis();

  // keep the angle filter running even while waiting, so it is settled at the start
  readMPU();
  updateRampAngle();

  // ==========================================
  // WAITING FOR SELECT BUTTON
  // ==========================================
  if (!isMoving) {
    int btnValue = analogRead(A0);

    if (btnValue >= 600 && btnValue < 800) {
      isMoving = true;
      moveStartTime = currentTime;
      lastTimeUpdate = currentTime;

      noInterrupts();
      leftPulseCount = 0;
      lastPulseTime = currentTime;
      interrupts();

      // CHANGED: TASK 1 ONLY - skip all ramp stages, start counting 90 cm straight away
      stage = STAGE_COUNT;
      tripStartPulses = 0;
      holdStart = 0;
      sawDownSlope = false;
      maxRampAngle = 0.0;
      baseSpeed = NORMAL_SPEED;

      lcd.clear();
      driveForward();
    }
    return;
  }

  // ==========================================
  // RUNNING
  // ==========================================

  if (stage == STAGE_TO_RAMP) {
    followLine();
    // angle must stay above RAMP_UP_DEG for HOLD_MS -> real ramp, not a bump
    if (rampAngle > RAMP_UP_DEG) {
      if (holdStart == 0) holdStart = millis();
      if (millis() - holdStart >= HOLD_MS) {
        stage = STAGE_CLIMB;
        baseSpeed = RAMP_SPEED;
        holdStart = 0;
      }
    } else {
      holdStart = 0;
    }
  }

  else if (stage == STAGE_CLIMB) {
    followLine();
    if (rampAngle > maxRampAngle) {
      maxRampAngle = rampAngle;
    }
    // flat again for HOLD_MS -> we are at the top
    if (rampAngle < FLAT_DEG) {
      if (holdStart == 0) holdStart = millis();
      if (millis() - holdStart >= HOLD_MS) {
        stopMotors();
        stage = STAGE_TOP_STOP;
        stageStartTime = millis();
        holdStart = 0;
      }
    } else {
      holdStart = 0;
    }
  }

  else if (stage == STAGE_TOP_STOP) {
    stopMotors();
    if (millis() - stageStartTime >= TOP_STOP_MS) {
      savedPulses = getLeftPulses();   // spinning is not travel distance
      yawAngle = 0.0;
      lastYawUs = micros();
      spinOnSpot();
      stage = STAGE_SPIN;
    }
  }

  else if (stage == STAGE_SPIN) {
    updateYaw();
    if (fabs(yawAngle) >= SPIN_TARGET_DEG) {
      stopMotors();
      delay(300);   // let it settle

      noInterrupts();
      leftPulseCount = savedPulses;   // throw away the spin pulses
      interrupts();

      baseSpeed = NORMAL_SPEED;
      stage = STAGE_DOWN;
    }
  }

  else if (stage == STAGE_DOWN) {
    followLine();
    if (rampAngle < -RAMP_UP_DEG) {
      sawDownSlope = true;
    }
    // after going down, flat for HOLD_MS -> "after the ramp", start counting X0
    if (sawDownSlope && fabs(rampAngle) < FLAT_DEG) {
      if (holdStart == 0) holdStart = millis();
      if (millis() - holdStart >= HOLD_MS) {
        tripStartPulses = getLeftPulses();
        stage = STAGE_COUNT;
        holdStart = 0;
      }
    } else {
      holdStart = 0;
    }
  }

  else if (stage == STAGE_COUNT) {
    followLine();
    float tripCm = pulsesToCm(getLeftPulses() - tripStartPulses);
    if (tripCm >= GROUP_DIST_CM) {
      stopMotors();
      stage = STAGE_TIMED_STOP;
      stageStartTime = millis();
      updateLCD();   // show distance + time straight away
    }
  }

  else if (stage == STAGE_TIMED_STOP) {
    stopMotors();
    if (millis() - stageStartTime >= TIMED_STOP_MS) {
      noInterrupts();
      lastPulseTime = millis();   // so the auto-stop doesn't fire instantly
      interrupts();
      stage = STAGE_FINAL;
    }
  }

  else if (stage == STAGE_FINAL) {
    followLine();

    // auto-stop: no wheel pulses for 1 s -> end of track
    noInterrupts();
    unsigned long lastPulse = lastPulseTime;
    interrupts();
    if (millis() - lastPulse >= NO_MOVE_TIME) {
      showFinalResult(lastPulse);
      return;
    }
  }

  // --- LCD every 0.1 s ---
  if (millis() - lastTimeUpdate >= 100) {
    lastTimeUpdate = millis();
    updateLCD();
  }

  // --- SELECT to stop any time (after the first 1 s) ---
  int btnValue = analogRead(A0);
  if (btnValue >= 600 && btnValue < 800 && (currentTime - moveStartTime > 1000)) {
    showFinalResult(currentTime);
  }
}
