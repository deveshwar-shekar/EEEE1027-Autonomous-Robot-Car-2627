#include <LiquidCrystal.h>
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// L298N pins
const int ENA = 3;    // left motors enable
const int ENB = 11;    // right motors enable
const int IN1 = A1;   // left motors direction
const int IN2 = A2;
const int IN3 = A3;   // right motors direction
const int IN4 = A4;

void showStartScreen() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Press SELECT");
  lcd.setCursor(0, 1);
  lcd.print("to start");
}

void moveForward() {
  analogWrite(ENA, 255);   // ENA = 1
  analogWrite(ENB, 255);   // ENB = 1
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void stopMotors() {
  digitalWrite(ENA, LOW);    // ENA = 0
  digitalWrite(ENB, LOW);    // ENB = 0
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  stopMotors();

  lcd.begin(16, 2);
  showStartScreen();
}

void loop() {
  int button = analogRead(A0);
  if (button > 600 && button < 800) {

    moveForward();   // car starts moving

    for (int i = 0; i <= 10; i++) {
      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("Moving");
      lcd.setCursor(10, 0);
      lcd.print(i);
      lcd.print("/10s");
      int barLength = i * 16 / 10;
      lcd.setCursor(0, 1);
      for (int j = 0; j < barLength; j++) {
        lcd.write(255);
      }

      if (i < 10) {
        delay(1000);
      }
    }

    stopMotors();    // car stops after 10 seconds

    delay(500);
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Done!");
    delay(2000);

    showStartScreen();
  }
}
