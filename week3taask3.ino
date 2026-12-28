#include <LiquidCrystal.h>
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ================= PINS (WEEK 3 MAP) =================
const uint8_t ENA = 3;    // RIGHT PWM
const uint8_t ENB = 11;   // LEFT PWM
const uint8_t IN1 = 2;    // RIGHT dir A
const uint8_t IN2 = 1;    // RIGHT dir B (unplug during USB upload!)
const uint8_t IN3 = 12;   // LEFT dir A
const uint8_t IN4 = 13;   // LEFT dir B

const uint8_t TRIG_PIN = A4;
const uint8_t ECHO_PIN = A5;

// ================= SPEEDS (1.34 : 1 RATIO) =================
const int FAST_L = 134;
const int FAST_R = 100;

const int SLOW_L = 94;
const int SLOW_R = 70;

const int TURN_L = 188;
const int TURN_R = 140;

// ================= OBSTACLE THRESHOLDS =================
const float SLOW_DIST_CM = 35.0;   // Slow down below 35 cm
const float STOP_DIST_CM = 20.0;   // Stop, reverse & reroute below 20 cm
const unsigned long LCD_INTERVAL = 200UL;
// =======================================================

unsigned long lastLCD = 0;

void setMotors(int leftPWM, int rightPWM) {
  leftPWM  = constrain(leftPWM,  -255, 255);
  rightPWM = constrain(rightPWM, -255, 255);

  // Right motors (Forward: IN1 HIGH, IN2 LOW)
  if (rightPWM > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, rightPWM);
  } else if (rightPWM < 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, -rightPWM);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, 0);
  }

  // Left motors (Forward: IN3 LOW, IN4 HIGH)
  if (leftPWM > 0) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    analogWrite(ENB, leftPWM);
  } else if (leftPWM < 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, -leftPWM);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, 0);
  }
}

void stopMotors() {
  setMotors(0, 0);
}

// HC-SR04 distance in cm: (0.034 cm/us * Echo HIGH time) / 2
float getDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 25000UL); // ~400 cm timeout
  if (duration == 0) return 999.0; // Nothing in range
  return (duration * 0.034) / 2.0;
}

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  stopMotors();

  lcd.begin(16, 2);
  lcd.clear();
  lcd.print(F("Task III: Sonar"));
  lcd.setCursor(0, 1);
  lcd.print(F("Starting in 3s.."));
  delay(3000);
  lcd.clear();
}

void loop() {
  float dist = getDistanceCm();
  const char* status = "DRIVE  ";

  if (dist <= STOP_DIST_CM) {
    // 1. Stop immediately
    stopMotors();
    lcd.setCursor(0, 0);
    lcd.print(F("Dist: "));
    lcd.print(dist, 1);
    lcd.print(F(" cm   "));
    lcd.setCursor(0, 1);
    lcd.print(F("Act: OBSTACLE!  "));
    delay(350);

    // 2. Back up briefly
    setMotors(-SLOW_L, -SLOW_R);
    lcd.setCursor(0, 1);
    lcd.print(F("Act: REVERSING  "));
    delay(350);

    // 3. Pivot right to reroute
    setMotors(TURN_L, -TURN_R);
    lcd.setCursor(0, 1);
    lcd.print(F("Act: REROUTING  "));
    delay(450);

    stopMotors();
    delay(150);
    return;
  }
  else if (dist <= SLOW_DIST_CM) {
    setMotors(SLOW_L, SLOW_R);
    status = "SLOW   ";
  }
  else {
    setMotors(FAST_L, FAST_R);
    status = "DRIVE  ";
  }

  unsigned long now = millis();
  if (now - lastLCD >= LCD_INTERVAL) {
    lastLCD = now;
    lcd.setCursor(0, 0);
    lcd.print(F("Dist: "));
    if (dist > 400.0) lcd.print(F(">400 "));
    else              lcd.print(dist, 1);
    lcd.print(F(" cm   "));

    lcd.setCursor(0, 1);
    lcd.print(F("Act: "));
    lcd.print(status);
    lcd.print(F("    "));
  }

  delay(40); // Prevents ultrasonic echo overlap
}