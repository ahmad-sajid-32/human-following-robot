/*
  03_following_v1_ultrasonic.ino
  Human Following Robot - Step 8: following with ultrasonics only (no camera).
  Step 10 adds the ESP32-CAM on top of this: camera picks the direction,
  these sensors keep the distance and override for safety.

  Pin map (Build Plan v3):
    Motors: FL D2/D3 | FR D4/D5 | BL D6/D7 | BR D8/D9 | common EN PWM D11
    Front HC-SR04: Trig D12, Echo D13
    Left  HC-SR04: Trig A0,  Echo A1   (angled ~35 deg left)
    Right HC-SR04: Trig A2,  Echo A3   (angled ~35 deg right)
    (ESP32-CAM serial will use A4/A5 in the fusion version.)

  Logic (distance bands, checked in order):
    Front < 12 cm            -> BACKWARD (too close)
    Front 12-25 cm, closest  -> STOP (target reached, hold distance)
    Closest sensor < 90 cm   -> move toward it
         front -> FORWARD, left -> ROTATE LEFT, right -> ROTATE RIGHT
    Nothing within 90 cm     -> STOP
*/

#include <SoftwareSerial.h>  // reserved for ESP32-CAM link in Step 10 (A4/A5)

// ---------- Motors ----------
const int FL[2] = {2, 3};
const int FR[2] = {4, 5};
const int BL[2] = {6, 7};
const int BR[2] = {8, 9};
const int EN_PWM = 11;
const int SPEED_PWM = 165;      // tune: 150-180 for toy motors

// ---------- Sensors ----------
const int TRIG_F = 12, ECHO_F = 13;
const int TRIG_L = A0, ECHO_L = A1;
const int TRIG_R = A2, ECHO_R = A3;

// ---------- Tuning ----------
const int TOO_CLOSE_CM = 12;    // reverse below this
const int STOP_CM      = 25;    // hold distance at/below this (front)
const int FOLLOW_CM    = 90;    // only follow objects closer than this
const int NO_ECHO      = 999;

void setMotor(const int m[2], int dir) {
  if (dir > 0)      { digitalWrite(m[0], HIGH); digitalWrite(m[1], LOW); }
  else if (dir < 0) { digitalWrite(m[0], LOW);  digitalWrite(m[1], HIGH); }
  else              { digitalWrite(m[0], LOW);  digitalWrite(m[1], LOW); }
}
void move(int fl, int fr, int bl, int br) {
  setMotor(FL, fl); setMotor(FR, fr); setMotor(BL, bl); setMotor(BR, br);
}
void forward()    { move( 1,  1,  1,  1); }
void backward()   { move(-1, -1, -1, -1); }
void rotateRight(){ move( 1, -1,  1, -1); }
void rotateLeft() { move(-1,  1, -1,  1); }
void strafeRight(){ move( 1, -1, -1,  1); }
void strafeLeft() { move(-1,  1,  1, -1); }
void stopAll()    { move( 0,  0,  0,  0); }

int readCm(int trig, int echo) {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);
  long d = pulseIn(echo, HIGH, 25000);
  if (d == 0) return NO_ECHO;
  return d / 58;
}

void setup() {
  Serial.begin(9600);
  int pins[] = {2,3,4,5,6,7,8,9};
  for (int i = 0; i < 8; i++) pinMode(pins[i], OUTPUT);
  pinMode(EN_PWM, OUTPUT);
  analogWrite(EN_PWM, SPEED_PWM);

  pinMode(TRIG_F, OUTPUT); pinMode(ECHO_F, INPUT);
  pinMode(TRIG_L, OUTPUT); pinMode(ECHO_L, INPUT);
  pinMode(TRIG_R, OUTPUT); pinMode(ECHO_R, INPUT);
  stopAll();
  Serial.println("Following v1 (ultrasonic only) - starting");
}

void loop() {
  // Read sequentially with gaps - never fire two sensors together (crosstalk).
  int f = readCm(TRIG_F, ECHO_F); delay(40);
  int l = readCm(TRIG_L, ECHO_L); delay(40);
  int r = readCm(TRIG_R, ECHO_R);

  Serial.print("F:"); Serial.print(f);
  Serial.print("  L:"); Serial.print(l);
  Serial.print("  R:"); Serial.print(r);

  if (f < TOO_CLOSE_CM) {
    Serial.println("  -> BACKWARD (too close)");
    backward();
  } else if (f <= STOP_CM && f <= l && f <= r) {
    Serial.println("  -> STOP (target reached)");
    stopAll();
  } else if (f < FOLLOW_CM && f <= l && f <= r) {
    Serial.println("  -> FORWARD");
    forward();
  } else if (l < FOLLOW_CM && l < r) {
    Serial.println("  -> ROTATE LEFT");
    rotateLeft();
  } else if (r < FOLLOW_CM) {
    Serial.println("  -> ROTATE RIGHT");
    rotateRight();
  } else {
    Serial.println("  -> STOP (nothing in range)");
    stopAll();
  }
  delay(60);
}
