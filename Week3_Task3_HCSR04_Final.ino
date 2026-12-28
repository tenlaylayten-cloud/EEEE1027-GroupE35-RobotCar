#include <LiquidCrystal.h>
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ================= VERIFIED MOTOR PINS (WEEK 3) =================
const uint8_t ENA = 3;    // RIGHT PWM
const uint8_t ENB = 11;   // LEFT PWM
const uint8_t IN1 = 1;    // RIGHT Dir A (UNPLUG D1 DURING USB UPLOAD!)
const uint8_t IN2 = 2;    // RIGHT Dir B
const uint8_t IN3 = 12;   // LEFT Dir A
const uint8_t IN4 = 13;   // LEFT Dir B

// ================= HC-SR04 ULTRASONIC PINS ======================
const uint8_t TRIG_PIN = A4;
const uint8_t ECHO_PIN = A5;

// ================= SPEEDS (1.34 : 1 CALIBRATED RATIO) ===========
const int FAST_L = 134;
const int FAST_R = 100;

const int SLOW_L = 94;
const int SLOW_R = 70;

// ================= OBSTACLE THRESHOLDS ==========================
const float SLOW_DIST_CM = 35.0;  // Slow down when obstacle <= 35 cm
const float STOP_DIST_CM = 20.0;  // Stop when obstacle <= 20 cm; resume when cleared
const unsigned long LCD_INTERVAL = 200UL;
// ================================================================

unsigned long lastLCD = 0;

void driveForward(int leftPWM, int rightPWM) {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, rightPWM);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENB, leftPWM);
}

void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// HC-SR04 distance in cm: (0.034 cm/us * Echo HIGH time) / 2
float getDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 38000UL); // 38 ms max range timeout
  if (duration == 0) return 999.0;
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
  delay(2000);
  lcd.clear();
}

void loop() {
  float dist = getDistanceCm();
  const char* stateLabel;

  if (dist <= STOP_DIST_CM) {
    stopMotors();
    stateLabel = "STOP    ";
  } else if (dist <= SLOW_DIST_CM) {
    driveForward(SLOW_L, SLOW_R);
    stateLabel = "SLOW    ";
  } else {
    driveForward(FAST_L, FAST_R);
    stateLabel = "STRAIGHT";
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
    lcd.print(F("State: "));
    lcd.print(stateLabel);
  }

  delay(50); // Prevents ultrasonic echo overlap
}
