#include <LiquidCrystal.h>
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ================= PINS =================
const uint8_t ENA = 3;    // RIGHT speed (PWM)
const uint8_t ENB = 11;   // LEFT speed (PWM)
const uint8_t IN1 = A1;   // RIGHT dir A
const uint8_t IN2 = A2;   // RIGHT dir B
const uint8_t IN3 = 12;   // LEFT dir A
const uint8_t IN4 = 13;   // LEFT dir B

const uint8_t PIN_LEFT   = A3;  // ~483 white, ~0 black
const uint8_t PIN_MIDDLE = A5;  // ~13 white,  ~768 black
const uint8_t PIN_RIGHT  = A4;  // ~509 white, ~0 black

// Thresholds (1 = BLACK, 0 = WHITE)
const int LEFT_TH   = 242;      // < 242 is BLACK
const int MIDDLE_TH = 390;      // > 390 is BLACK
const int RIGHT_TH  = 255;      // < 255 is BLACK

// ================= SLOW SPEEDS (1.34 : 1 RATIO) =================
const int STRAIGHT_L = 107;
const int STRAIGHT_R = 80;

// Gentle curve (110 / 011)
const int CURVE_L_SPEED = 135;
const int CURVE_R_SPEED = 105;

// Slow pivot turn (100 / 001 / 000 recovery)
const int TURN_L = 130;
const int TURN_R = 97;

// ================= DISTANCE CALIBRATION =================
// Measure how many cm your car drives straight in 5 seconds, then divide by 5.0
const float CM_PER_SEC = 28.0;  // <-- UPDATE THIS AFTER 5-SEC RULER TEST

// Stop line (111) settings
const unsigned long STOP_ARM_MS     = 3000UL;
const unsigned long STOP_CONFIRM_MS = 60UL;
const unsigned long MAX_RUN_TIME    = 120000UL;
const unsigned long LCD_INTERVAL    = 200UL;
// ========================================================

int L = 0, M = 0, R = 0;
int lastDir = 0; // -1 = left, 1 = right
const char* moveLabel = "STR";

float distanceCm = 0.0;
float speedFactor = 0.0; // 1.0 = straight, 0.5 = one-wheel curve, 0.0 = pivot/stop

unsigned long startTime = 0;
unsigned long lastDistTime = 0;
unsigned long lastLCD = 0;
unsigned long allBlackStart = 0;
bool finished = false;

int readClean(uint8_t pin) {
  analogRead(pin);
  return (analogRead(pin) + analogRead(pin)) / 2;
}

void readSensors() {
  L = (readClean(PIN_LEFT)   < LEFT_TH)   ? 1 : 0;
  M = (readClean(PIN_MIDDLE) > MIDDLE_TH) ? 1 : 0;
  R = (readClean(PIN_RIGHT)  < RIGHT_TH)  ? 1 : 0;
}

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
  speedFactor = 0.0;
}

void updateDistance(unsigned long now) {
  float dt = (now - lastDistTime) / 1000.0;
  lastDistTime = now;
  distanceCm += (CM_PER_SEC * speedFactor) * dt;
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
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(F("Starting in:"));

  for (uint8_t i = 3; i > 0; i--) {
    readSensors();
    lcd.setCursor(0, 1);
    lcd.print(i);
    lcd.print(F("s  S:"));
    lcd.print(L);
    lcd.print(M);
    lcd.print(R);
    lcd.print(F("     "));
    delay(1000);
  }

  lcd.clear();
  startTime = millis();
  lastDistTime = startTime;
}

void loop() {
  if (finished) return;

  unsigned long now = millis();
  unsigned long elapsed = now - startTime;

  updateDistance(now);

  if (elapsed >= MAX_RUN_TIME) {
    stopMotors();
    finished = true;
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print(F("TIME D:"));
    lcd.print(distanceCm, 1);
    lcd.print(F("cm"));
    lcd.setCursor(0, 1);
    lcd.print(F("Time: "));
    lcd.print(elapsed / 1000.0, 1);
    lcd.print(F(" s"));
    return;
  }

  readSensors();

  // 1. Stop at horizontal black line (111) after 3 seconds
  if (L && M && R) {
    if (allBlackStart == 0) {
      allBlackStart = now;
    } else if (elapsed >= STOP_ARM_MS && (now - allBlackStart >= STOP_CONFIRM_MS)) {
      stopMotors();
      finished = true;
      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print(F("STOP D:"));
      lcd.print(distanceCm, 1);
      lcd.print(F("cm"));
      lcd.setCursor(0, 1);
      lcd.print(F("Time: "));
      lcd.print(elapsed / 1000.0, 1);
      lcd.print(F(" s"));
      return;
    }
  } else {
    allBlackStart = 0;
  }

  // 2. Simple, continuous slow steering
  if (!L && M && !R) {               // 010: Centered -> Straight
    setMotors(STRAIGHT_L, STRAIGHT_R);
    speedFactor = 1.0;
    moveLabel = "STR";
  }
  else if (L && M && !R) {           // 110: Slight left
    lastDir = -1;
    setMotors(0, CURVE_R_SPEED);
    speedFactor = 0.5;
    moveLabel = "CL ";
  }
  else if (!L && M && R) {           // 011: Slight right
    lastDir = 1;
    setMotors(CURVE_L_SPEED, 0);
    speedFactor = 0.5;
    moveLabel = "CR ";
  }
  else if (L && !M && !R) {          // 100: Sharp left (slow pivot)
    lastDir = -1;
    setMotors(-TURN_L, TURN_R);
    speedFactor = 0.0;
    moveLabel = "TL ";
  }
  else if (!L && !M && R) {          // 001: Sharp right (slow pivot)
    lastDir = 1;
    setMotors(TURN_L, -TURN_R);
    speedFactor = 0.0;
    moveLabel = "TR ";
  }
  else if (!L && !M && !R) {         // 000: Lost line -> keep turning in last direction
    speedFactor = 0.0;
    if (lastDir == -1) {
      setMotors(-TURN_L, TURN_R);
      moveLabel = "FL ";
    } else if (lastDir == 1) {
      setMotors(TURN_L, -TURN_R);
      moveLabel = "FR ";
    } else {
      setMotors(STRAIGHT_L, STRAIGHT_R);
      speedFactor = 1.0;
      moveLabel = "STR";
    }
  }
  else {                             // 111 / 101: Hold straight while checking stop timer
    setMotors(STRAIGHT_L, STRAIGHT_R);
    speedFactor = 1.0;
    moveLabel = "STR";
  }

  // 3. Live LCD display: Distance + Sensors on Row 0, Time + Action on Row 1
  if (now - lastLCD >= LCD_INTERVAL) {
    lastLCD = now;
    lcd.setCursor(0, 0);
    lcd.print(F("D:"));
    lcd.print(distanceCm, 1);
    lcd.print(F("cm S:"));
    lcd.print(L);
    lcd.print(M);
    lcd.print(R);
    lcd.print(F("  "));

    lcd.setCursor(0, 1);
    lcd.print(F("T:"));
    lcd.print(elapsed / 1000.0, 1);
    lcd.print(F("s Act:"));
    lcd.print(moveLabel);
    lcd.print(F(" "));
  }
}