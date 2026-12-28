#include <LiquidCrystal.h>
#include <Wire.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ================= VERIFIED HARDWARE PINS =================
// UNPLUG D1 (IN1) DURING USB UPLOAD, THEN PLUG BACK IN!
const uint8_t ENA = 3;   // RIGHT PWM
const uint8_t ENB = 11;  // LEFT PWM
const uint8_t IN1 = 1;   // RIGHT Dir A
const uint8_t IN2 = 2;   // RIGHT Dir B
const uint8_t IN3 = 12;  // LEFT Dir A
const uint8_t IN4 = 13;  // LEFT Dir B

// ================= FORWARD SPEEDS =================
const int KICK_L     = 201;
const int KICK_R     = 175;
const unsigned int KICK_MS = 30;

// Straight approach into the ramp base
const int APPROACH_L = 201;
const int APPROACH_R = 175;

// Steep climb power (raise RAMP_R if veering right; lower if veering left)
const int RAMP_L     = 255;
const int RAMP_R     = 255;

// High-torque 4WD in-place 360-degree spin
const int SPIN360_L  = 235;
const int SPIN360_R  = 175;

// ================= RAMP & 360° TUNING =================
const float RAMP_UP_DEG     = 6.0;     // Lowered to 6.0 deg so climbing always triggers
const float TARGET_SPIN_DEG = 345.0;   // Slightly under 360 to absorb spin momentum

const unsigned long ANGLE_SETTLE_MS = 120UL;   // Skip bottom-lip jolt before averaging angle
const unsigned long MIN_CLIMB_MS    = 300UL;   // Minimum climb time before checking flat top
const unsigned long TOP_CONFIRM_MS  = 20UL;    // Near-instant flat-top brake trigger
const unsigned long TOP_WAIT_MS     = 4000UL;  // Task II: 4-second pause on top
const unsigned long MAX_SPIN_MS     = 4500UL;  // Safety timeout for 360-degree spin
const unsigned long LCD_INTERVAL    = 150UL;
const uint8_t       MPU_ADDR        = 0x68;
// ======================================================

enum State { ST_APPROACH, ST_CLIMBING, ST_TOP_WAIT, ST_TOP_SPIN, ST_DONE };
State state = ST_APPROACH;

float angX0 = 0.0, angY0 = 0.0;
float dX = 0.0, dY = 0.0;
float unsignedTilt = 0.0;
float signedPitch  = 0.0;

// Auto-locked climb axis & sign once climbing starts
bool  climbUseX = false;
float climbSign = 1.0;

float rampAngle = 0.0;
float climbAngleSum = 0.0;
unsigned int climbAngleCount = 0;

float gzZero = 0.0, gzDegSec = 0.0, yawDeg = 0.0;

unsigned long lastGyroTime = 0, lastLCD = 0;
unsigned long stateTimer = 0, tiltConfirmStart = 0;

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

void stopMotors() {
  setMotors(0, 0);
}

void brakeMotors(unsigned long ms) {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  analogWrite(ENA, 255);
  analogWrite(ENB, 255);
  delay(ms);
  stopMotors();
}

bool readMPU() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14, (uint8_t)true) != 14) return false;

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // skip temp
  Wire.read(); Wire.read(); // skip gx
  Wire.read(); Wire.read(); // skip gy
  int16_t gz = (Wire.read() << 8) | Wire.read();

  float angX = atan2((float)ay, (float)az) * 180.0 / PI;
  float angY = atan2((float)-ax, sqrt((float)ay * ay + (float)az * az)) * 180.0 / PI;

  dX = angX - angX0;
  dY = angY - angY0;

  float rawMag = sqrt(dX * dX + dY * dY);
  unsignedTilt = (0.40f * unsignedTilt) + (0.60f * rawMag);

  float rawSigned = (climbUseX ? dX : dY) * climbSign;
  signedPitch = (0.40f * signedPitch) + (0.60f * rawSigned);

  gzDegSec = (gz / 65.5f) - gzZero; // +/-500 deg/s scale
  return true;
}

void setup() {
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stopMotors();

  lcd.begin(16, 2);
  lcd.print(F("Task II: STOPFIX"));
  lcd.setCursor(0, 1);
  lcd.print(F("Init MPU-6050..."));

  Wire.begin();
  Wire.setWireTimeout(3000, true);

  // Wake MPU-6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  if (Wire.endTransmission(true) != 0) {
    lcd.clear();
    lcd.print(F("MPU NOT FOUND!"));
    lcd.setCursor(0, 1);
    lcd.print(F("Check A4/A5/5V"));
    while (1);
  }

  // Enable 10 Hz hardware DLPF (register 0x1A = 0x05) to kill motor vibration noise
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1A);
  Wire.write(0x05);
  Wire.endTransmission(true);

  // Set Gyro range to +/-500 deg/s (register 0x1B = 0x08)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);
  Wire.write(0x08);
  Wire.endTransmission(true);
  delay(100);

  // Calibrate flat angle + Z-gyro zero while sitting completely still (~1s)
  lcd.clear();
  lcd.print(F("Keep Still (1s)"));
  float xSum = 0.0, ySum = 0.0, gSum = 0.0;
  int valid = 0;
  for (int i = 0; i < 50; i++) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) == 0 &&
        Wire.requestFrom(MPU_ADDR, (uint8_t)14, (uint8_t)true) == 14) {
      int16_t ax = (Wire.read() << 8) | Wire.read();
      int16_t ay = (Wire.read() << 8) | Wire.read();
      int16_t az = (Wire.read() << 8) | Wire.read();
      Wire.read(); Wire.read();
      Wire.read(); Wire.read();
      Wire.read(); Wire.read();
      int16_t gz = (Wire.read() << 8) | Wire.read();

      xSum += atan2((float)ay, (float)az) * 180.0 / PI;
      ySum += atan2((float)-ax, sqrt((float)ay * ay + (float)az * az)) * 180.0 / PI;
      gSum += (gz / 65.5f);
      valid++;
    }
    delay(20);
  }
  if (valid > 0) {
    angX0  = xSum / valid;
    angY0  = ySum / valid;
    gzZero = gSum / valid;
  }

  lcd.clear();
  lcd.print(F("FWD Ramp Ready:"));
  for (uint8_t i = 2; i > 0; i--) {
    lcd.setCursor(0, 1);
    lcd.print(i);
    lcd.print(F("s  Aim Straight "));
    delay(1000);
  }

  lcd.clear();
  setMotors(KICK_L, KICK_R);
  delay(KICK_MS);
  setMotors(APPROACH_L, APPROACH_R);
  lastGyroTime = millis();
}

void loop() {
  if (state == ST_DONE) return;

  unsigned long now = millis();
  bool mpuOk = readMPU();

  switch (state) {
    case ST_APPROACH:
      setMotors(APPROACH_L, APPROACH_R);
      if (mpuOk && unsignedTilt >= RAMP_UP_DEG) {
        if (tiltConfirmStart == 0) tiltConfirmStart = now;
        else if (now - tiltConfirmStart >= 60UL) {
          // Auto-lock the climbing axis and direction (+ or -)
          if (fabs(dX) >= fabs(dY)) {
            climbUseX = true;
            climbSign = (dX >= 0.0f) ? 1.0f : -1.0f;
            signedPitch = fabs(dX);
          } else {
            climbUseX = false;
            climbSign = (dY >= 0.0f) ? 1.0f : -1.0f;
            signedPitch = fabs(dY);
          }
          rampAngle        = signedPitch;
          climbAngleSum    = 0.0;
          climbAngleCount  = 0;
          tiltConfirmStart = 0;
          stateTimer       = now;
          state            = ST_CLIMBING;
        }
      } else {
        tiltConfirmStart = 0;
      }
      break;

    case ST_CLIMBING: {
      setMotors(RAMP_L, RAMP_R);

      if (mpuOk) {
        if ((now - stateTimer >= ANGLE_SETTLE_MS) && signedPitch >= RAMP_UP_DEG) {
          climbAngleSum += signedPitch;
          climbAngleCount++;
          rampAngle = climbAngleSum / climbAngleCount;
        } else if (climbAngleCount == 0 && signedPitch > rampAngle) {
          rampAngle = signedPitch;
        }
      }

      // Trigger stop as soon as signed pitch drops below 55% of ramp angle (max 8.0 deg)
      float flatTh = rampAngle * 0.55f;
      if (flatTh < 4.5f) flatTh = 4.5f;
      if (flatTh > 8.0f) flatTh = 8.0f;

      if (mpuOk && (now - stateTimer >= MIN_CLIMB_MS) && signedPitch <= flatTh) {
        if (tiltConfirmStart == 0) tiltConfirmStart = now;
        else if (now - tiltConfirmStart >= TOP_CONFIRM_MS) {
          brakeMotors(200);        // Hard electrical brake right on top
          stateTimer       = millis();
          tiltConfirmStart = 0;
          state            = ST_TOP_WAIT;
        }
      } else {
        tiltConfirmStart = 0;
      }
      break;
    }

    case ST_TOP_WAIT:
      stopMotors();
      if (now - stateTimer >= TOP_WAIT_MS) {
        yawDeg       = 0.0;
        lastGyroTime = now;
        stateTimer   = now;
        state        = ST_TOP_SPIN;
      }
      break;

    case ST_TOP_SPIN: {
      setMotors(SPIN360_L, -SPIN360_R);
      float dtG = (now - lastGyroTime) / 1000.0f;
      lastGyroTime = now;
      if (mpuOk && dtG > 0.0f && dtG < 0.2f) {
        yawDeg += fabs(gzDegSec) * dtG;
      }

      if (yawDeg >= TARGET_SPIN_DEG || (now - stateTimer >= MAX_SPIN_MS)) {
        brakeMotors(150);
        state = ST_DONE;
        lcd.clear();
        lcd.setCursor(0, 0);
        lcd.print(F("TASK II DONE!"));
        lcd.setCursor(0, 1);
        lcd.print(F("Ramp: "));
        lcd.print(rampAngle, 1);
        lcd.print(F(" deg"));
        return;
      }
      break;
    }

    case ST_DONE:
      return;
  }

  if (now - lastLCD >= LCD_INTERVAL) {
    lastLCD = now;
    lcd.setCursor(0, 0);
    if (state == ST_APPROACH) {
      lcd.print(F("APP  L:"));
      lcd.print(unsignedTilt, 1);
      lcd.print(F("     "));
    } else if (state == ST_CLIMBING) {
      lcd.print(F("CLB  L:"));
      lcd.print(signedPitch, 1);
      lcd.print(F("     "));
    } else if (state == ST_TOP_WAIT) {
      lcd.print(F("WAIT 4s: "));
      lcd.print((now - stateTimer) / 1000.0f, 1);
      lcd.print(F("s  "));
    } else if (state == ST_TOP_SPIN) {
      lcd.print(F("SPIN: "));
      lcd.print(yawDeg, 0);
      lcd.print(F(" / 360  "));
    }

    lcd.setCursor(0, 1);
    lcd.print(F("Ramp: "));
    lcd.print(state == ST_APPROACH ? unsignedTilt : rampAngle, 1);
    lcd.print(F(" deg   "));
  }
}