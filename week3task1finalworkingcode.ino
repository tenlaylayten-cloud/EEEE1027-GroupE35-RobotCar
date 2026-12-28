#include <LiquidCrystal.h>
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ================= VERIFIED HARDWARE SETTINGS =================
const uint8_t PIN_LEFT  = A4;  // Pre-built IR_01 module
const uint8_t PIN_RIGHT = A5;  // Homemade Veroboard LM358 sensor

const bool SWAP_LR_SENSORS = false;

// Verified polarity: BOTH decode to 0 on WHITE, 1 on BLACK
const bool LEFT_BLACK_HIGH  = true;   // Pre-built: HIGH on black, LOW on white
const bool RIGHT_BLACK_HIGH = false;  // Veroboard: LOW on black, HIGH on white

// Separate thresholds & deadbands for mismatched sensors
const int LEFT_TH        = 220;
const int LEFT_DEADBAND  = 30;

const int RIGHT_TH       = 270;  // Higher threshold = triggers earlier on Veroboard
const int RIGHT_DEADBAND = 10;   // Small deadband = minimal lag

// Verified L298N Motor Pins (UNPLUG D1 DURING USB UPLOAD!)
const uint8_t ENA = 3;   // RIGHT PWM
const uint8_t ENB = 11;  // LEFT PWM
const uint8_t IN1 = 1;   // RIGHT Dir A
const uint8_t IN2 = 2;   // RIGHT Dir B
const uint8_t IN3 = 12;  // LEFT Dir A
const uint8_t IN4 = 13;  // LEFT Dir B

// ================= ASYMMETRIC SPEED & CORNER TUNING (1.34 : 1 RATIO) =================
// Slightly raised straight speed to stay above 4WD stall torque
const int STRAIGHT_L = 92;
const int STRAIGHT_R = 69;

// Brief breakaway kick after stops and turn-exit brakes (prevents motor humming/stalling)
const int KICK_L = 175;
const int KICK_R = 130;
const unsigned int KICK_MS = 20;

// Left turn (fast pre-built sensor — unchanged)
const int LEFT_TURN_L = 200;
const int LEFT_TURN_R = 149;
const unsigned long LEFT_CORNER_DETECT_MS = 70UL;
const unsigned long LEFT_CORNER_EXTRA_MS  = 65UL;

// Right turn (slower homemade Veroboard — unchanged)
const int RIGHT_TURN_L = 215;
const int RIGHT_TURN_R = 160;
const unsigned long RIGHT_CORNER_DETECT_MS = 25UL;
const unsigned long RIGHT_CORNER_EXTRA_MS  = 115UL;

const unsigned long DIR_LOCK_MS          = 220UL;
const unsigned long NUDGE_EXIT_BRAKE_MS  = 25UL;
const unsigned long CORNER_EXIT_BRAKE_MS = 60UL;

// ================= GROUP 35 & 8 CM STOP BAR =================
const float TARGET_STOP_CM   = 350.0;
const unsigned long PAUSE_MS = 2000UL;
const float CM_PER_SEC       = 25.5;

// Faster all-black (11) hold times so staggered front sensors catch the 8 cm stop bar
const unsigned long BIG_STOP_ARM_MS      = 4000UL;
const unsigned long BIG_STOP_STRAIGHT_MS = 90UL;
const unsigned long BIG_STOP_TURN_MS     = 110UL;

const unsigned long MAX_RUN_TIME = 120000UL;
const unsigned long LCD_INTERVAL = 200UL;
// ============================================================

enum State { ST_STOPPED, ST_STRAIGHT, ST_LEFT, ST_RIGHT };
State currentState = ST_STOPPED;

int rawL = 0, rawR = 0;
int L = 0, R = 0;        // 1 = BLACK, 0 = WHITE

float distanceCm = 0.0;
bool midStopDone = false;
bool finished    = false;

unsigned long startTime     = 0;
unsigned long lastDistTime  = 0;
unsigned long lastLCD       = 0;
unsigned long turnStartMs   = 0;
unsigned long dirLockUntil  = 0;
unsigned long clearStartMs  = 0;
unsigned long bigBlackStart = 0;
bool isRealCorner           = false;
const char* actionLabel     = "STR";

int readClean(uint8_t pin) {
  analogRead(pin);
  delayMicroseconds(150);
  return (analogRead(pin) + analogRead(pin)) / 2;
}

int decodeWithHysteresis(int raw, int prevState, bool blackHigh, int centerTh, int deadband) {
  int lowTh  = centerTh - deadband;
  int highTh = centerTh + deadband;

  if (blackHigh) {
    if (prevState == 0 && raw >= highTh) return 1;
    if (prevState == 1 && raw <= lowTh)  return 0;
    return prevState;
  } else {
    if (prevState == 0 && raw <= lowTh)  return 1;
    if (prevState == 1 && raw >= highTh) return 0;
    return prevState;
  }
}

void readSensors() {
  rawL = readClean(PIN_LEFT);
  rawR = readClean(PIN_RIGHT);

  int prevL = SWAP_LR_SENSORS ? R : L;
  int prevR = SWAP_LR_SENSORS ? L : R;

  int bL = decodeWithHysteresis(rawL, prevL, LEFT_BLACK_HIGH,  LEFT_TH,  LEFT_DEADBAND);
  int bR = decodeWithHysteresis(rawR, prevR, RIGHT_BLACK_HIGH, RIGHT_TH, RIGHT_DEADBAND);

  L = SWAP_LR_SENSORS ? bR : bL;
  R = SWAP_LR_SENSORS ? bL : bR;
}

void setMotors(int leftPWM, int rightPWM) {
  leftPWM  = constrain(leftPWM,  -255, 255);
  rightPWM = constrain(rightPWM, -255, 255);

  if (rightPWM > 0) {
    digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
    analogWrite(ENA, rightPWM);
  } else if (rightPWM < 0) {
    digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
    analogWrite(ENA, -rightPWM);
  } else {
    digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
    analogWrite(ENA, 0);
  }

  if (leftPWM > 0) {
    digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
    analogWrite(ENB, leftPWM);
  } else if (leftPWM < 0) {
    digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
    analogWrite(ENB, -leftPWM);
  } else {
    digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
    analogWrite(ENB, 0);
  }
}

void brakeMotors(unsigned long ms) {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  analogWrite(ENA, 255);
  analogWrite(ENB, 255);
  delay(ms);
}

void stopMotors() {
  setMotors(0, 0);
}

void startTurn(State dir, unsigned long now) {
  currentState = dir;
  turnStartMs  = now;
  clearStartMs = 0;
  isRealCorner = false;
  dirLockUntil = now + DIR_LOCK_MS;

  if (dir == ST_LEFT) {
    setMotors(-LEFT_TURN_L, LEFT_TURN_R);
    actionLabel = "LFT";
  } else {
    setMotors(RIGHT_TURN_L, -RIGHT_TURN_R);
    actionLabel = "RGT";
  }
}

void resumeStraight() {
  setMotors(KICK_L, KICK_R);
  delay(KICK_MS);
  currentState = ST_STRAIGHT;
  isRealCorner = false;
  clearStartMs = 0;
  setMotors(STRAIGHT_L, STRAIGHT_R);
  actionLabel  = "STR";
  lastDistTime = millis();
}

void finishRun(unsigned long elapsed, const __FlashStringHelper* title) {
  brakeMotors(100);
  stopMotors();
  currentState = ST_STOPPED;
  finished = true;

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(title);
  lcd.print(F(" "));
  lcd.print(distanceCm, 0);
  lcd.print(F("cm"));

  lcd.setCursor(0, 1);
  lcd.print(F("Time: "));
  lcd.print(elapsed / 1000.0, 1);
  lcd.print(F(" s"));
}

void setup() {
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(PIN_LEFT, INPUT); pinMode(PIN_RIGHT, INPUT);
  stopMotors();

  rawL = readClean(PIN_LEFT);
  rawR = readClean(PIN_RIGHT);
  int initL = LEFT_BLACK_HIGH  ? (rawL > LEFT_TH  ? 1 : 0) : (rawL < LEFT_TH  ? 1 : 0);
  int initR = RIGHT_BLACK_HIGH ? (rawR > RIGHT_TH ? 1 : 0) : (rawR < RIGHT_TH ? 1 : 0);
  L = SWAP_LR_SENSORS ? initR : initL;
  R = SWAP_LR_SENSORS ? initL : initR;

  lcd.begin(16, 2);
  lcd.clear();

  for (int t = 30; t > 0; t--) {
    readSensors();
    lcd.setCursor(0, 0);
    lcd.print(F("Go:"));
    lcd.print((t + 9) / 10);
    lcd.print(F("s  S:"));
    lcd.print(L);
    lcd.print(R);
    lcd.print(F("     "));

    char rawBuf[17];
    snprintf(rawBuf, sizeof(rawBuf), "L:%4d R:%4d   ", rawL, rawR);
    lcd.setCursor(0, 1);
    lcd.print(rawBuf);
    delay(100);
  }

  lcd.clear();
  startTime    = millis();
  lastDistTime = startTime;
}

void loop() {
  if (finished) return;

  unsigned long now     = millis();
  unsigned long elapsed = now - startTime;

  if (elapsed >= MAX_RUN_TIME) {
    finishRun(elapsed, F("TIME"));
    return;
  }

  readSensors();

  // 1. Straight ~8 cm thick horizontal black stop bar
  if (L && R) {
    if (elapsed >= BIG_STOP_ARM_MS) {
      if (bigBlackStart == 0) bigBlackStart = now;
      bool turning = (currentState == ST_LEFT || currentState == ST_RIGHT);
      unsigned long requiredHold = turning ? BIG_STOP_TURN_MS : BIG_STOP_STRAIGHT_MS;

      if (now - bigBlackStart >= requiredHold) {
        finishRun(millis() - startTime, F("DONE"));
        return;
      }
    }
  } else {
    bigBlackStart = 0;
  }

  // 2. Straight-line distance tracking
  float dt = (now - lastDistTime) / 1000.0;
  lastDistTime = now;
  if (currentState == ST_STRAIGHT) {
    distanceCm += CM_PER_SEC * dt;
  }

  // 3. Group 35 Task I: 2-second stop at 350 cm
  if (!midStopDone && distanceCm >= TARGET_STOP_CM) {
    brakeMotors(60);
    stopMotors();
    midStopDone = true;

    unsigned long pauseStart = millis();
    lcd.clear();
    while (millis() - pauseStart < PAUSE_MS) {
      unsigned long curElapsed = millis() - startTime;
      lcd.setCursor(0, 0);
      lcd.print(F("STOP D:"));
      lcd.print(distanceCm, 0);
      lcd.print(F("cm   "));

      lcd.setCursor(0, 1);
      lcd.print(F("Time: "));
      lcd.print(curElapsed / 1000.0, 1);
      lcd.print(F(" s    "));
      delay(100);
    }

    lcd.clear();
    currentState  = ST_STOPPED;
    isRealCorner  = false;
    clearStartMs  = 0;
    bigBlackStart = 0;
    lastDistTime  = millis();
    return;
  }

  // 4. Asymmetric 2-Sensor Steering Logic
  if (L && !R) {
    if (currentState == ST_RIGHT && clearStartMs == 0 && now < dirLockUntil) {
      if (now - turnStartMs >= RIGHT_CORNER_DETECT_MS) isRealCorner = true;
    } else if (currentState != ST_LEFT) {
      startTurn(ST_LEFT, now);
    } else {
      clearStartMs = 0;
      if (now - turnStartMs >= LEFT_CORNER_DETECT_MS) isRealCorner = true;
    }
  }
  else if (!L && R) {
    if (currentState == ST_LEFT && clearStartMs == 0 && now < dirLockUntil) {
      if (now - turnStartMs >= LEFT_CORNER_DETECT_MS) isRealCorner = true;
    } else if (currentState != ST_RIGHT) {
      startTurn(ST_RIGHT, now);
    } else {
      clearStartMs = 0;
      if (now - turnStartMs >= RIGHT_CORNER_DETECT_MS) isRealCorner = true;
    }
  }
  else if (L && R) {
    if (currentState == ST_LEFT || currentState == ST_RIGHT) {
      clearStartMs = 0;
      isRealCorner = true;
    } else if (currentState == ST_STOPPED) {
      resumeStraight();
    }
  }
  else {
    // 00 (Both sensors on white)
    if (currentState == ST_LEFT || currentState == ST_RIGHT) {
      if (isRealCorner) {
        if (clearStartMs == 0) clearStartMs = now;
        unsigned long extraMs = (currentState == ST_RIGHT)
                                ? RIGHT_CORNER_EXTRA_MS
                                : LEFT_CORNER_EXTRA_MS;

        if (now - clearStartMs < extraMs) {
          actionLabel = (currentState == ST_LEFT) ? "C-L" : "C-R";
        } else {
          brakeMotors(CORNER_EXIT_BRAKE_MS);
          resumeStraight();
        }
      } else {
        brakeMotors(NUDGE_EXIT_BRAKE_MS);
        resumeStraight();
      }
    } else if (currentState != ST_STRAIGHT) {
      resumeStraight();
    }
  }

  // 5. Live LCD Status
  now = millis();
  if (now - lastLCD >= LCD_INTERVAL) {
    lastLCD = now;
    lcd.setCursor(0, 0);
    lcd.print(F("D:"));
    lcd.print(distanceCm, 0);
    lcd.print(F("cm S:"));
    lcd.print(L);
    lcd.print(R);
    lcd.print(F("   "));

    lcd.setCursor(0, 1);
    lcd.print(actionLabel);
    lcd.print(F(" T:"));
    lcd.print((now - startTime) / 1000.0, 1);
    lcd.print(F("s    "));
  }
}