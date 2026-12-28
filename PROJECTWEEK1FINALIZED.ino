#include <LiquidCrystal.h>
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// L298N ENA and ENB pins
const uint8_t ENA = 3;
const uint8_t ENB = 11;

// L298N direction pins
const uint8_t IN1 = A1;
const uint8_t IN2 = A2;
const uint8_t IN3 = 12;
const uint8_t IN4 = 13;

// SPEED VALUE
const uint8_t LEFTSPEED = 134;
const uint8_t RIGHTSPEED = 100;

// TIME CONSTANTS
const unsigned long RUN_TIME = 10000UL;
const unsigned long DISPLAY_INTERVAL = 200UL; // Update LCD every 200 ms

// STATE VARIABLES
unsigned long START_TIME = 0;
unsigned long LAST_DISPLAY = 0;
bool finished = false;

// ===== IR SENSOR SECTION =====
// Pins (physical position)
const uint8_t PIN_LEFT   = A3;
const uint8_t PIN_MIDDLE = A5;
const uint8_t PIN_RIGHT  = A4;

// Thresholds = (white + black) / 2 from your readings
const int LEFT_TH   = 243;   // white 487, black 0
const int MIDDLE_TH = 368;   // white 5,   black 732
const int RIGHT_TH  = 252;   // white 505, black 0

// Does the sensor read HIGHER over black?
const bool LEFT_BLACK_HIGH   = false;
const bool MIDDLE_BLACK_HIGH = true;
const bool RIGHT_BLACK_HIGH  = false;

// The three variables your code uses: 1 = black, 0 = white
int leftSensor   = 0;
int middleSensor = 0;
int rightSensor  = 0;

// Returns 1 if the sensor sees black, 0 if white
int readSensor(uint8_t pin, int threshold, bool blackHigh) {
  int v = (analogRead(pin) + analogRead(pin)) / 2;   // average 2 reads to cut noise
  if (blackHigh) return (v > threshold) ? 1 : 0;
  else           return (v < threshold) ? 1 : 0;
}

// Call this once per loop, before you use the variables
void updateSensors() {
  leftSensor   = readSensor(PIN_LEFT,   LEFT_TH,   LEFT_BLACK_HIGH);
  middleSensor = readSensor(PIN_MIDDLE, MIDDLE_TH, MIDDLE_BLACK_HIGH);
  rightSensor  = readSensor(PIN_RIGHT,  RIGHT_TH,  RIGHT_BLACK_HIGH);
}
// ===== END IR SENSOR SECTION =====

// STOP ALL MOTORS SETUP
void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// STRAIGHT FORWARD OR STEERING SETUP
void driveForward(uint8_t leftSpeed, uint8_t rightSpeed) {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  analogWrite(ENA, rightSpeed);
  analogWrite(ENB, leftSpeed);
}

// SETUP FOR WHEN POWER ON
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

  // 5 second countdown
  for (uint8_t i = 5; i > 0; i--) {
    lcd.setCursor(0, 1);
    lcd.print(i);
    lcd.print(F(" seconds "));
    delay(1000);
  }

  // Start driving
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(F("Driving Straight"));
  lcd.setCursor(0, 1);
  lcd.print(F("Time: 0.0 s"));

  driveForward(LEFTSPEED, RIGHTSPEED);
  START_TIME = millis();
}

void loop() {
  if (finished) return;

  unsigned long elapsed = millis() - START_TIME;

  if (elapsed < RUN_TIME) { // check to keep running
    if (elapsed - LAST_DISPLAY >= DISPLAY_INTERVAL) {
      LAST_DISPLAY = elapsed;
      // Fast math
      unsigned int wholeSeconds = elapsed / 1000;
      unsigned int tenths = (elapsed % 1000) / 100;

      lcd.setCursor(6, 1); // Jump directly to the number position
      lcd.print(wholeSeconds);
      lcd.print('.');
      lcd.print(tenths);
      lcd.print(F(" s  "));
    }
  } 
  else {
    stopMotors();
    finished = true;

    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print(F("CAR STOPPED"));
    lcd.setCursor(0, 1);
    lcd.print(F("Time: 10.0 s"));
  }
}