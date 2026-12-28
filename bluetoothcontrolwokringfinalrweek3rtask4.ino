#include <LiquidCrystal.h>
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ================= MOTOR PINS (MATCHING TASK 3) =================
const uint8_t ENA = 3;    // RIGHT PWM
const uint8_t ENB = 11;   // LEFT PWM
const uint8_t IN1 = 1;    // RIGHT dir A (UNPLUG D0 & D1 DURING USB UPLOAD!)
const uint8_t IN2 = 2;    // RIGHT dir B (swap IN1/IN2 if right wheels go backward)
const uint8_t IN3 = 12;   // LEFT dir A
const uint8_t IN4 = 13;   // LEFT dir B

// ================= SPEEDS (1.34 : 1 RATIO) =================
int driveL = 134;
int driveR = 100;
const int TURN_L = 188;
const int TURN_R = 140;
// ===========================================================

void setMotors(int leftPWM, int rightPWM) {
  leftPWM  = constrain(leftPWM,  -255, 255);
  rightPWM = constrain(rightPWM, -255, 255);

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

void showStatus(const char* label, char cmd) {
  lcd.setCursor(0, 1);
  lcd.print(F("Cmd:"));
  lcd.print(cmd);
  lcd.print(F(" "));
  lcd.print(label);
  lcd.print(F("    "));
}

void setup() {
  Serial.begin(9600);
  UCSR0B &= ~(1 << TXEN0); // Release D1 back to GPIO so right motor works normally

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  setMotors(0, 0);

  lcd.begin(16, 2);
  lcd.clear();
  lcd.print(F("Task IV: BT (D0)"));
  lcd.setCursor(0, 1);
  lcd.print(F("Waiting for App "));
}

void loop() {
  if (!Serial.available()) return;

  char cmd = Serial.read();
  if (cmd == '\r' || cmd == '\n') return;

  switch (cmd) {
    case 'F': case 'f':
      setMotors(driveL, driveR);
      showStatus("FORWARD", cmd);
      break;

    case 'B': case 'b':
      setMotors(-driveL, -driveR);
      showStatus("REVERSE", cmd);
      break;

    case 'L': case 'l':
      setMotors(-TURN_L, TURN_R);
      showStatus("LEFT   ", cmd);
      break;

    case 'R': case 'r':
      setMotors(TURN_L, -TURN_R);
      showStatus("RIGHT  ", cmd);
      break;

    case 'G':
      setMotors(driveL / 3, driveR);
      showStatus("FWD-L  ", cmd);
      break;

    case 'H':
      setMotors(driveL, driveR / 3);
      showStatus("FWD-R  ", cmd);
      break;

    case 'I':
      setMotors(-driveL / 3, -driveR);
      showStatus("REV-L  ", cmd);
      break;

    case 'J':
      setMotors(-driveL, -driveR / 3);
      showStatus("REV-R  ", cmd);
      break;

    case 'S': case 's':
      setMotors(0, 0);
      showStatus("STOP   ", cmd);
      break;

    case '0': case '1': case '2': case '3': case '4':
    case '5': case '6': case '7': case '8': case '9': {
      int level = cmd - '0';
      driveR = map(level, 0, 9, 75, 180);
      driveL = min(255, (int)(driveR * 1.34));
      lcd.setCursor(0, 1);
      lcd.print(F("Speed Lv:"));
      lcd.print(level);
      lcd.print(F("       "));
      break;
    }

    default:
      lcd.setCursor(0, 1);
      lcd.print(F("Raw:["));
      lcd.print(cmd);
      lcd.print(F("] ?       "));
      break;
  }
}