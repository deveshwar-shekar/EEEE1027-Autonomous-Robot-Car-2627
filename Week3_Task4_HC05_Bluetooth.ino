#include <Arduino.h>
#include <LiquidCrystal.h>
#include <SoftwareSerial.h>   // extra serial port for the HC-05 (D0/D1 are busy)

// ==========================================
// WEEK 3 - TASK IV: BLUETOOTH CONTROL (HC-05)
//
// WIRING: MPU-6050 / ultrasonic UNPLUGGED for this task
//   HC-05 VCC -> 5V
//   HC-05 GND -> GND
//   HC-05 TXD -> A5 (Arduino RX)  direct wire
//   HC-05 RXD <- A4 (Arduino TX)  THROUGH VOLTAGE DIVIDER:
//        A4 --[1k]--+-- HC-05 RXD
//                   |
//                 [2k]
//                   |
//                  GND          (5V x 2k/(1k+2k) = 3.3V)
//
// COMMANDS (phone app sends 1 letter):
//   F = forward      B = backward    S = stop
//   L = turn left    R = turn right  (spin on the spot)
//   G = forward-left I = forward-right
//   H = back-left    J = back-right
//   0-9 = speed (0 slow ... 9 fast), q = full speed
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

// --- Bluetooth (HC-05) ---
const uint8_t BT_RX = A5;   // Arduino receives here  <- HC-05 TXD
const uint8_t BT_TX = A4;   // Arduino sends here     -> divider -> HC-05 RXD
SoftwareSerial bt(BT_RX, BT_TX);

// --- Speeds ---
int driveSpeed = 150;             // changed by 0-9 / q from the app
const int MIN_SPEED = 100;        // speed for "0" (below this the motors may stall)
const int MAX_SPEED = 255;        // speed for "q"
const float TURN_SLOW_RATIO = 0.4;  // inner wheel speed in G/I/H/J curves (40%)

char lastCmd = 'S';
int driveDir = 0;   // NEW: +1 = moving forward, -1 = moving backward, 0 = stopped

// ==========================================
// MOTOR FUNCTIONS (your wiring: forward = IN1 HIGH, IN3 HIGH)
// ==========================================

// set each wheel: +1 forward, -1 backward, 0 stop
void setLeft(int dir, int spd) {
  if (dir > 0)      { digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);  }
  else if (dir < 0) { digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH); }
  else              { digitalWrite(IN1, LOW);  digitalWrite(IN2, LOW);  spd = 0; }
  analogWrite(_ENA, spd);
}

void setRight(int dir, int spd) {
  if (dir > 0)      { digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);  }
  else if (dir < 0) { digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH); }
  else              { digitalWrite(IN3, LOW);  digitalWrite(IN4, LOW);  spd = 0; }
  analogWrite(_ENB, spd);
}

void stopMotors() {
  setLeft(0, 0);
  setRight(0, 0);
}

// ==========================================
// HANDLE ONE COMMAND
// ==========================================
void handleCommand(char c) {
  int slow = driveSpeed * TURN_SLOW_RATIO;

  // --- speed commands ---
  if (c >= '0' && c <= '9') {
    driveSpeed = map(c - '0', 0, 9, MIN_SPEED, MAX_SPEED);
    c = lastCmd;            // keep doing the same movement at the new speed
  }
  else if (c == 'q') {
    driveSpeed = MAX_SPEED;
    c = lastCmd;
  }

  if (c >= 'a' && c <= 'z') c = c - 'a' + 'A';   // accept lower case too

  // --- NEW: L / R while already moving = curve (so F + R works even if the app
  //     sends the letters separately). L / R while stopped = spin on the spot.
  if (c == 'L') {
    if (driveDir > 0)      c = 'G';   // forward + left
    else if (driveDir < 0) c = 'H';   // reverse + left
  }
  else if (c == 'R') {
    if (driveDir > 0)      c = 'I';   // forward + right
    else if (driveDir < 0) c = 'J';   // reverse + right
  }

  // --- movement commands ---
  // (left/right swapped to match the real car)
  if (c == 'F')      { setLeft( 1, driveSpeed); setRight( 1, driveSpeed); driveDir =  1; }
  else if (c == 'B') { setLeft(-1, driveSpeed); setRight(-1, driveSpeed); driveDir = -1; }
  else if (c == 'L') { setLeft( 1, driveSpeed); setRight(-1, driveSpeed); }                // spin left
  else if (c == 'R') { setLeft(-1, driveSpeed); setRight( 1, driveSpeed); }                // spin right
  else if (c == 'G') { setLeft( 1, driveSpeed); setRight( 1, slow);       driveDir =  1; } // forward + left
  else if (c == 'I') { setLeft( 1, slow);       setRight( 1, driveSpeed); driveDir =  1; } // forward + right
  else if (c == 'H') { setLeft(-1, driveSpeed); setRight(-1, slow);       driveDir = -1; } // reverse + left
  else if (c == 'J') { setLeft(-1, slow);       setRight(-1, driveSpeed); driveDir = -1; } // reverse + right
  else if (c == 'S') { stopMotors(); driveDir = 0; }
  else {
    return;   // unknown letter (e.g. app sends lights 'W', horn 'V') -> ignore
  }

  lastCmd = c;
}

// ==========================================
// LCD   Row 0: command   Row 1: speed
// ==========================================
void updateLCD() {
  lcd.setCursor(0, 0);
  lcd.print("Cmd: ");
  if (lastCmd == 'F')      lcd.print("FORWARD   ");
  else if (lastCmd == 'B') lcd.print("BACKWARD  ");
  else if (lastCmd == 'L') lcd.print("LEFT      ");
  else if (lastCmd == 'R') lcd.print("RIGHT     ");
  else if (lastCmd == 'G') lcd.print("FWD-LEFT  ");
  else if (lastCmd == 'I') lcd.print("FWD-RIGHT ");
  else if (lastCmd == 'H') lcd.print("BACK-LEFT ");
  else if (lastCmd == 'J') lcd.print("BACK-RIGHT");
  else                     lcd.print("STOP      ");

  lcd.setCursor(0, 1);
  lcd.print("Speed: ");
  lcd.print(driveSpeed);
  lcd.print("     ");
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

  // HC-05 default speed in normal (data) mode is 9600
  bt.begin(9600);

  lcd.clear();
  lcd.print("Task 4 Bluetooth");
  lcd.setCursor(0, 1);
  lcd.print("Waiting for app");
}

void loop() {
  // read every letter the phone sent
  bool gotCommand = false;
  while (bt.available() > 0) {
    char c = bt.read();
    if (c == '\r' || c == '\n') continue;   // terminal apps add these
    handleCommand(c);
    gotCommand = true;
  }

  if (gotCommand) {
    updateLCD();
  }
}
