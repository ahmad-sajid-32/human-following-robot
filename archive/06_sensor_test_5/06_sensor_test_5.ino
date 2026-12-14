// 06_sensor_test_5.ino — Human Following Robot
// Sensor-only test for the REAL 5-sensor wiring. Run this AFTER the
// wheel test (04) and BEFORE the following code (05). The motors are
// never commanded here, so the car cannot drive off while you check
// readings — still keep the wheels lifted or the car switch off.
//
// WIRING (same as sketch 05, Diagram 5):
//   Group A: Trig D10 -> Front-Centre              Echo D13
//   Group B: Trig D12 -> Front-Left + Side-Right   Echo A1 / A4
//   Group C: Trig A0  -> Front-Right + Side-Left   Echo A2 / A3
//   All sensor VCC -> 5V buck rail, GND -> common electronics GND.
//   While uploading, unplug the camera wires from D0/D1 if connected.
//
// HOW TO TEST: open Serial Monitor at 115200 baud. Hold a flat book
// 30 cm in front of ONE sensor at a time. Only that sensor's number
// should drop to about 30; the others should stay large or 999.
//   FC = Front-Centre   FL = Front-Left   FR = Front-Right
//   SL = Side-Left      SR = Side-Right    999 = nothing seen
// If the wrong label reacts, that sensor's Echo wire is on the wrong
// pin. If a sensor always reads 999, check its VCC, GND, Trig and
// Echo wires before touching the following code.

const int TRIG_A = 10, ECHO_FC = 13;
const int TRIG_B = 12, ECHO_FL = A1, ECHO_SR = A4;
const int TRIG_C = A0, ECHO_FR = A2, ECHO_SL = A3;

// Fire one Trig group and measure TWO echoes that run at the same time.
// Returns distances in cm; 999 = nothing seen. (Same routine as 05.)
void pingGroup(int trig, int echo1, int echo2, int &dist1, int &dist2) {
  digitalWrite(trig, LOW);  delayMicroseconds(3);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long t0 = micros(), start1 = 0, start2 = 0, end1 = 0, end2 = 0;
  const unsigned long TIMEOUT = 15000;  // ~2.5 m
  while (micros() - t0 < TIMEOUT) {
    if (!start1 && digitalRead(echo1) == HIGH) start1 = micros();
    if (start1 && !end1 && digitalRead(echo1) == LOW) end1 = micros();
    if (echo2 >= 0) {
      if (!start2 && digitalRead(echo2) == HIGH) start2 = micros();
      if (start2 && !end2 && digitalRead(echo2) == LOW) end2 = micros();
    }
    if (end1 && (echo2 < 0 || end2)) break;
  }
  dist1 = (start1 && end1) ? (int)((end1 - start1) / 58) : 999;
  dist2 = (echo2 >= 0 && start2 && end2) ? (int)((end2 - start2) / 58) : 999;
}

void setup() {
  Serial.begin(115200);
  pinMode(TRIG_A, OUTPUT); pinMode(TRIG_B, OUTPUT); pinMode(TRIG_C, OUTPUT);
  pinMode(ECHO_FC, INPUT); pinMode(ECHO_FL, INPUT); pinMode(ECHO_FR, INPUT);
  pinMode(ECHO_SL, INPUT); pinMode(ECHO_SR, INPUT);
  Serial.println("5-sensor test ready. Book at 30 cm, one sensor at a time.");
  Serial.println("FC=Front-Centre FL=Front-Left FR=Front-Right SL=Side-Left SR=Side-Right");
}

void loop() {
  int fc, dummy, fl, sr, fr, sl;
  pingGroup(TRIG_A, ECHO_FC, -1, fc, dummy);   delay(40);
  pingGroup(TRIG_B, ECHO_FL, ECHO_SR, fl, sr); delay(40);
  pingGroup(TRIG_C, ECHO_FR, ECHO_SL, fr, sl); delay(40);

  Serial.print("FC="); Serial.print(fc);
  Serial.print("  FL="); Serial.print(fl);
  Serial.print("  FR="); Serial.print(fr);
  Serial.print("  SL="); Serial.print(sl);
  Serial.print("  SR="); Serial.println(sr);
  delay(200);
}
