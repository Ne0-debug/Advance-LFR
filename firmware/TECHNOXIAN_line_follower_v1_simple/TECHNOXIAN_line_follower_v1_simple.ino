/*
 * ================================================================
 *  TECHNOXIAN LINE FOLLOWER — v4 (button start, no Bluetooth)
 *  Arduino + LFS-16A + N20 2000RPM + 1020 Impeller
 *  *** POLARITY INVERTED VERSION ***
 * ================================================================
 *  WIRING (your confirmed pins):
 *    LFS-16A  S0 → A0(14)  S1 → A1(15)  S2 → A2(16)  S3 → A3(17)
 *    LFS-16A  SIG → A4
 *    Left  motor  PWM=9   DIR=7
 *    Right motor  PWM=10  DIR=8
 *    Impeller MOSFET → pin 5
 *    LED    → pin 13
 *    START BUTTON → pin 3 (button to GND, uses internal pull-up —
 *                           no external resistor needed)
 *
 *  *** POLARITY CHANGE FROM ORIGINAL v4 ***
 *    Original: DIR=HIGH -> forward, DIR=LOW -> backward (both motors)
 *    THIS FILE: left  motor DIR=LOW  -> forward, DIR=HIGH -> backward
 *               right motor DIR=HIGH -> forward, DIR=LOW  -> backward
 *    Only driveMotors() was changed. Everything else — calibration,
 *    PD control, hard-turn escape, line-lost pivot — is identical
 *    to the original v4.
 *
 *  STARTUP SEQUENCE:
 *    1. On power-up, the bot immediately spins in place for
 *       CAL_TIME_MS while sampling all 16 sensors continuously.
 *       Per-sensor min/max is tracked during the spin, and the
 *       threshold for each sensor is set to the midpoint
 *       (min+max)/2.
 *    2. After calibration, the bot stops and waits for the start
 *       button (pin 3) to be pressed.
 *    3. Press the button:
 *         - Impeller ramps up smoothly from 0 to full speed over
 *           2.5 seconds (protects MOSFET/battery) — bot is NOT
 *           moving yet.
 *         - The instant the ramp finishes, the bot starts
 *           following the line (no extra pause after the ramp).
 *
 *  IMPORTANT CALIBRATION NOTE:
 *    Because thresholds are computed from min/max seen *while
 *    spinning in place*, make sure the bot is positioned ON the
 *    line before power-up, with enough black/white contrast for
 *    the spin to sweep the line under all sensors. If a sensor
 *    never crosses the line during the spin, its min/max will be
 *    nearly equal and its threshold will be unreliable —
 *    reposition and power-cycle if that happens (check the
 *    printed threshold values below over USB serial).
 *
 *  NOTE ON S0-S3: these are written directly via the PORTC
 *  register (not digitalWrite) for speed. This ONLY works because
 *  S0-S3 = pins 14-17 = A0-A3 = PORTC bits 0-3 on an Uno/Nano
 *  (ATmega328P). If you ever rewire the mux select lines to a
 *  different port, update readCh() accordingly.
 * ================================================================
 */

#ifndef cbi
#define cbi(sfr, bit) (_SFR_BYTE(sfr) &= ~_BV(bit))
#endif
#ifndef sbi
#define sbi(sfr, bit) (_SFR_BYTE(sfr) |= _BV(bit))
#endif

// ════════════════════════════════════════════════════════════════
//  PIN DEFINITIONS
// ════════════════════════════════════════════════════════════════
#define S0      14
#define S1      15
#define S2      16
#define S3      17
#define SIG     A4

#define M_L_PWM  9
#define M_L_DIR  7
#define M_R_PWM 10
#define M_R_DIR  8

#define IMP_PIN  5
#define LED_PIN 13

#define START_BTN 3   // button to GND, internal pull-up, active LOW

// ════════════════════════════════════════════════════════════════
//  THRESHOLDS  — computed at boot, NOT hardcoded
// ════════════════════════════════════════════════════════════════
int THRESH[16];

#define CAL_TIME_MS    4000   // spin-and-sample duration
#define CAL_SPIN_SPEED   40   // PWM used while spinning to calibrate

// ════════════════════════════════════════════════════════════════
//  SENSOR WEIGHTS  — 0-15000 position scale
// ════════════════════════════════════════════════════════════════
const int SENSOR_POS[16] = {
     0,  1000,  2000,  3000,
  4000,  5000,  6000,  7000,
  8000,  9000, 10000, 11000,
 12000, 13000, 14000, 15000
};

#define SETPOINT 7500   // centre of 0-15000 range

// ════════════════════════════════════════════════════════════════
//  PD CONSTANTS
// ════════════════════════════════════════════════════════════════
float Kp = 0.04;//
float Kd = 1.5;//+-0.01
int baseSpeed = 115;//+-5
int maxSpeed  = 145;//

// ════════════════════════════════════════════════════════════════
//  SPEED SETTINGS
// ════════════════════════════════════════════════════════════════
#define TURN_SPEED   150  // Hard-turn escape speed
#define IMP_SPEED    150  // Impeller PWM (0-255)
#define IMP_RAMP_MS 2500  // Impeller ramp duration on button press

// ════════════════════════════════════════════════════════════════
//  HARD-TURN THRESHOLDS  (on 0-15000 scale)
// ════════════════════════════════════════════════════════════════
#define HARD_TURN_LEFT   2000
#define HARD_TURN_RIGHT 13000

// ════════════════════════════════════════════════════════════════
//  RUNTIME STATE
// ════════════════════════════════════════════════════════════════
long sensorTotal   = 0;
int  lastError    = 0;
int  lastPosition = SETPOINT;
int  lastErrSign  = 0;
bool running      = false;

// Button debounce state
bool btnLastRaw    = HIGH;
bool btnStableState = HIGH;
unsigned long btnLastChangeMs = 0;
#define BTN_DEBOUNCE_MS 40

// ════════════════════════════════════════════════════════════════
//  SETUP
// ════════════════════════════════════════════════════════════════
void setup() {
  sbi(ADCSRA, ADPS2);
  sbi(ADCSRA, ADPS0);
  cbi(ADCSRA, ADPS1);

  pinMode(S0, OUTPUT); pinMode(S1, OUTPUT);
  pinMode(S2, OUTPUT); pinMode(S3, OUTPUT);
  pinMode(M_L_PWM, OUTPUT); pinMode(M_L_DIR, OUTPUT);
  pinMode(M_R_PWM, OUTPUT); pinMode(M_R_DIR, OUTPUT);
  pinMode(IMP_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  pinMode(START_BTN, INPUT_PULLUP);

  Serial.begin(9600);

  calibrate();

  blinkLED(3, 200);
  Serial.println("READY. Press the start button (pin 3) to begin.");
}

// ════════════════════════════════════════════════════════════════
//  CALIBRATION
// ════════════════════════════════════════════════════════════════
void calibrate() {
  int calMin[16], calMax[16];
  for (int i = 0; i < 16; i++) {
    calMin[i] = 1023;
    calMax[i] = 0;
  }

  Serial.println("CALIBRATING... spinning, keep line under array");

  driveMotors(CAL_SPIN_SPEED, -CAL_SPIN_SPEED);   // spin in place

  unsigned long start = millis();
  while (millis() - start < CAL_TIME_MS) {
    for (int i = 0; i < 16; i++) {
      int raw = readCh(i);
      if (raw < calMin[i]) calMin[i] = raw;
      if (raw > calMax[i]) calMax[i] = raw;
    }
  }

  stopMotors();

  Serial.println("CAL DONE. Thresholds:");
  for (int i = 0; i < 16; i++) {
    THRESH[i] = (calMin[i] + calMax[i]) / 2;
    Serial.print("S"); Serial.print(i);
    Serial.print(" min="); Serial.print(calMin[i]);
    Serial.print(" max="); Serial.print(calMax[i]);
    Serial.print(" thr="); Serial.println(THRESH[i]);
  }
}

// ════════════════════════════════════════════════════════════════
//  START BUTTON  (debounced press-and-release detector)
// ════════════════════════════════════════════════════════════════
bool startButtonPressed() {
  bool raw = digitalRead(START_BTN);

  if (raw != btnLastRaw) {
    btnLastChangeMs = millis();
    btnLastRaw = raw;
  }

  if ((millis() - btnLastChangeMs) > BTN_DEBOUNCE_MS && raw != btnStableState) {
    btnStableState = raw;
    if (btnStableState == HIGH) {
      return true;
    }
  }

  return false;
}

// ════════════════════════════════════════════════════════════════
//  IMPELLER RAMP  — time-based, always takes IMP_RAMP_MS total
// ════════════════════════════════════════════════════════════════
void rampImpellerAndStart() {
  Serial.println("BUTTON PRESSED - IMPELLER RAMPING...");

  unsigned long rampStart = millis();
  unsigned long elapsed;
  while ((elapsed = millis() - rampStart) < IMP_RAMP_MS) {
    int v = map(elapsed, 0, IMP_RAMP_MS, 0, IMP_SPEED);
    analogWrite(IMP_PIN, v);
  }
  analogWrite(IMP_PIN, IMP_SPEED);

  running      = true;
  lastError    = 0;
  lastPosition = SETPOINT;

  Serial.println("STARTED");
  digitalWrite(LED_PIN, HIGH);
}

// ════════════════════════════════════════════════════════════════
//  MAIN LOOP
// ════════════════════════════════════════════════════════════════
void loop() {

  if (!running && startButtonPressed()) {
    rampImpellerAndStart();
  }

  if (!running) return;

  int pos = readPosition();

  if (sensorTotal == 0) {
    int error = SETPOINT - pos;
    lastError = error;

    if (lastErrSign > 0) driveMotors(-TURN_SPEED, TURN_SPEED);
    else                  driveMotors(TURN_SPEED, -TURN_SPEED);
    return;
  }

  if (pos <= HARD_TURN_LEFT) {
    int error = SETPOINT - pos;
    lastError = error;
    if (error != 0) lastErrSign = (error > 0) ? 1 : -1;
    driveMotors(-TURN_SPEED, TURN_SPEED);
    return;
  }

  if (pos >= HARD_TURN_RIGHT) {
    int error = SETPOINT - pos;
    lastError = error;
    if (error != 0) lastErrSign = (error > 0) ? 1 : -1;
    driveMotors(TURN_SPEED, -TURN_SPEED);
    return;
  }

  int error      = SETPOINT - pos;
  int derivative = error - lastError;
  lastError      = error;
  if (error != 0) lastErrSign = (error > 0) ? 1 : -1;

  int correction = (int)(Kp * error + Kd * derivative);

  int spd = (abs(error) < 3000) ? maxSpeed : baseSpeed;

  int leftSpd  = constrain(spd - correction, -maxSpeed, maxSpeed);
  int rightSpd = constrain(spd + correction, -maxSpeed, maxSpeed);

  driveMotors(leftSpd, rightSpd);
}

// ════════════════════════════════════════════════════════════════
//  SENSOR FUNCTIONS
// ════════════════════════════════════════════════════════════════
inline int readCh(int ch) {
  PORTC = (PORTC & 0xF0) | (ch & 0x0F);
  delayMicroseconds(10);   // MUX settling time — do not remove
  return analogRead(SIG);
}

int readPosition() {
  long weightedSum = 0;
  long total       = 0;

  for (int i = 0; i < 16; i++) {
    int raw = readCh(i);

    if (raw > THRESH[i]) {
      weightedSum += (long)raw * SENSOR_POS[i];
      total       += raw;
    }
  }

  sensorTotal = total;

  if (sensorTotal == 0) {
    return lastPosition;
  }

  int pos = (int)(weightedSum / total);
  lastPosition = pos;
  return pos;
}

// ════════════════════════════════════════════════════════════════
//  MOTOR FUNCTIONS
// ════════════════════════════════════════════════════════════════

// Positive speed = forward, negative = reverse.
//
// *** POLARITY INVERTED FROM ORIGINAL ***
// Left motor:  DIR=LOW  forward, DIR=HIGH backward.
// Right motor: DIR=HIGH forward, DIR=LOW  backward.
void driveMotors(int left, int right) {
  digitalWrite(M_L_DIR, left  >= 0 ? LOW : HIGH);   // left: inverted from original
  analogWrite(M_L_PWM,  left  >= 0 ? left  : -left);

  digitalWrite(M_R_DIR, right >= 0 ? HIGH : LOW);   // right: same as original
  analogWrite(M_R_PWM,  right >= 0 ? right : -right);
}

void stopMotors() {
  analogWrite(M_L_PWM, 0);
  analogWrite(M_R_PWM, 0);
}

// ════════════════════════════════════════════════════════════════
//  UTILITY
// ════════════════════════════════════════════════════════════════
void blinkLED(int n, int ms) {
  for (int i = 0; i < n; i++) {
    digitalWrite(LED_PIN, HIGH); delay(ms);
    digitalWrite(LED_PIN, LOW);  delay(ms);
  }
}
