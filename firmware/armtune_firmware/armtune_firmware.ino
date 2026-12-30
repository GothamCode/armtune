/* armtune firmware: picks a glass up at B2 and sets it down on the cell you choose.

   One button: tap to step through the cells, hold 3 s to go. Hold 5 s to go home instead.
   The button is not read while the arm is moving. Cut servo power to stop it.
   Serial at 115200 baud, for calibration:
     S 90 45 60 80   move base, shoulder, elbow, wrist servos to these angles
     G 120           gripper to this angle
     H               home

   NOT YET TESTED ON REAL HARDWARE. Try it first with the hand empty and one hand on the power switch. */
#include <Wire.h>
#include <LiquidCrystal.h>
#include <Adafruit_PWMServoDriver.h>
#include "arm_math.h"

LiquidCrystal lcd(9, 10, 5, 6, 7, 8);
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();

const int BUTTON = 2, GRIPPER = 4;
const int PULSE_MIN = 150, PULSE_MAX = 600;  // driver counts at 0 and 180 degrees. Check yours.
const int GRIP_OPEN = 110, GRIP_CLOSED = 50;
const float STEP_CM = 0.5;                   // distance between points on a straight move
const int STEP_MS = 20;

struct Cell { const char *name; float x, y; };
const Cell PICKUP = {"B2", 0.0, 19.0};
const Cell CELLS[] = {{"A1", -7.5, 11.5}, {"A2", 0.0, 11.5}, {"A3", 7.5, 11.5}, {"B1", -7.5, 19.0},
                      {"B3", 7.5, 19.0},  {"C1", -7.5, 26.5}, {"C2", 0.0, 26.5}, {"C3", 7.5, 26.5}};
const int N_CELLS = sizeof(CELLS) / sizeof(CELLS[0]);
const float HOME[4] = {90, 45, 90, 90};

float now[4] = {90, 45, 90, 90};
int choice = -1;

void show(const char *a, const char *b = "") {
  lcd.clear();
  lcd.print(a);
  lcd.setCursor(0, 1);
  lcd.print(b);
}

void writeServo(int ch, float deg) {
  deg = constrain(deg, 0.0f, 180.0f);
  pwm.setPWM(ch, 0, (int)(PULSE_MIN + deg / 180.0f * (PULSE_MAX - PULSE_MIN) + 0.5f));
}

void writeArm(const float s[4]) {
  for (int i = 0; i < 4; i++) {
    now[i] = s[i];
    writeServo(i, s[i]);
  }
}

void sweepTo(const float s[4]) {  // joint move with a soft start and stop
  float from[4], p[4], far = 0;
  for (int i = 0; i < 4; i++) {
    from[i] = now[i];
    far = max(far, fabsf(s[i] - from[i]));
  }
  const int n = max(1, (int)far);
  for (int k = 1; k <= n; k++) {
    const float t = (float)k / n, u = t * t * (3 - 2 * t);
    for (int i = 0; i < 4; i++) p[i] = from[i] + (s[i] - from[i]) * u;
    writeArm(p);
    delay(STEP_MS);
  }
}

bool lineTo(const float a[3], const float b[3]) {  // straight line through the air
  const float d = sqrtf(sq(b[0] - a[0]) + sq(b[1] - a[1]) + sq(b[2] - a[2]));
  const int n = max(1, (int)(d / STEP_CM));
  float s[4];
  for (int pass = 0; pass < 2; pass++) {  // check the whole line before moving at all
    for (int k = 1; k <= n; k++) {
      const float t = (float)k / n;
      if (!arm::solve(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t, -90, s)) return false;
      if (pass) {
        writeArm(s);
        delay(STEP_MS);
      }
    }
  }
  return true;
}

void home() { sweepTo(HOME); }

void deliver(const Cell &to) {
  const float low = cal::GRIP_Z, high = cal::GRIP_Z + cal::CLEARANCE;
  const float up1[3] = {PICKUP.x, PICKUP.y, high}, down1[3] = {PICKUP.x, PICKUP.y, low};
  const float up2[3] = {to.x, to.y, high}, down2[3] = {to.x, to.y, low};
  float s1[4], s2[4], t[4];
  if (!arm::solve(up1[0], up1[1], high, -90, s1) || !arm::solve(up1[0], up1[1], low, -90, t) ||
      !arm::solve(up2[0], up2[1], high, -90, s2) || !arm::solve(up2[0], up2[1], low, -90, t)) {
    show("Out of reach", to.name);
    delay(2000);
    return;
  }
  show("Moving to", to.name);
  writeServo(GRIPPER, GRIP_OPEN);
  sweepTo(s1);
  if (!lineTo(up1, down1)) { home(); return; }
  delay(200);
  writeServo(GRIPPER, GRIP_CLOSED);
  delay(700);
  if (!lineTo(down1, up1)) { show("Stopped", "Holding glass"); return; }
  sweepTo(s2);
  if (!lineTo(up2, down2)) { show("Stopped", "Holding glass"); return; }
  delay(200);
  writeServo(GRIPPER, GRIP_OPEN);
  delay(500);
  lineTo(down2, up2);
  home();
  show("Done", to.name);
  delay(1200);
}

void readSerial() {
  if (!Serial.available()) return;
  const char c = Serial.read();
  if (c == 'S') {
    float s[4];
    for (int i = 0; i < 4; i++) {
      s[i] = Serial.parseFloat();
      if (s[i] < 0 || s[i] > 180) { Serial.println(F("angles must be 0 to 180")); return; }
    }
    sweepTo(s);
    Serial.println(F("ok"));
  } else if (c == 'G') {
    writeServo(GRIPPER, Serial.parseFloat());
    Serial.println(F("ok"));
  } else if (c == 'H') {
    home();
    Serial.println(F("ok"));
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(BUTTON, INPUT_PULLUP);
  lcd.begin(16, 2);
  pwm.begin();
  pwm.setPWMFreq(50);
  delay(300);
  writeServo(GRIPPER, GRIP_OPEN);
  writeArm(HOME);
  show("Tap to choose", "Hold 3s to go");
}

void loop() {
  static bool was = false;
  static unsigned long since = 0;
  const bool is = digitalRead(BUTTON) == LOW;
  if (is && !was) since = millis();
  if (!is && was) {
    const unsigned long held = millis() - since;
    if (held >= 5000) {
      home();
      choice = -1;
    } else if (held >= 3000 && choice >= 0) {
      deliver(CELLS[choice]);
      choice = -1;
    } else if (held < 3000) {
      choice = (choice + 1) % N_CELLS;
    }
    show(choice < 0 ? "Tap to choose" : CELLS[choice].name, "Hold 3s to go");
  }
  was = is;
  readSerial();
  delay(30);
}
