// 05_following_5sensor_stock_board.ino — Human Following Robot
// Following logic for the REAL hardware: 5x HC-SR04 + stock HB-ZD-3R board
// driven through the optocoupler. No L298N, no PWM (stock drivers decide
// speed; we pulse the commands instead).
//
// BEFORE RUNNING THIS: upload 04_board_injection_test first, wheels in the
// air, and confirm (a) each wheel spins the way its label says, and
// (b) wheels move when the Arduino pin goes HIGH (active-high).
// If a wheel spins BACKWARD on "forward", swap its A/B wires OR swap the
// two pin numbers for that wheel below. If wheels move when the pin is LOW
// (active-low), set INVERT_OUTPUTS to true.
//
// WIRING (Diagram 5):
//   Motors via optocoupler: FL D2/D3 | FR D4/D5 | BL D6/D7 | BR D8/D9
//   Sensors (Trig groups fire together, paired sensors face away):
//     Group A: Trig D10 -> Front-Centre        Echo D13
//     Group B: Trig D12 -> Front-Left + Side-Right   Echo A1 / A4
//     Group C: Trig A0  -> Front-Right + Side-Left   Echo A2 / A3
//   All sensor VCC -> 5V buck rail, GND -> common electronics GND.
//   ESP32-CAM is NOT used by this sketch yet (serial fusion comes next).
//   While uploading any sketch, unplug the camera wires from D0/D1.

const bool INVERT_OUTPUTS = false;  // flip only if probing showed active-low

// ---- motor command pins: A/B pair per wheel (FL, FR, BL, BR) ----
const int M[4][2] = {{2, 3}, {4, 5}, {6, 7}, {8, 9}};

// ---- sensor pins ----
const int TRIG_A = 10, ECHO_FC = 13;
const int TRIG_B = 12, ECHO_FL = A1, ECHO_SR = A4;
const int TRIG_C = A0, ECHO_FR = A2, ECHO_SL = A3;

// ---- distance bands (cm) ----
const int TOO_CLOSE = 12;   // below this: back away
const int STOP_DIST = 25;   // 12..25: perfect following distance, stop
const int FOLLOW_MAX = 90;  // 25..90: follow. Beyond: target lost, stop
const int SIDE_SAFE = 20;   // do not strafe toward a side closer than this
const int CENTRE_TOL = 15;  // left/right difference that means "off centre"

void writeCmd(int pin, bool on) {
  digitalWrite(pin, (on != INVERT_OUTPUTS) ? HIGH : LOW);
}

// dir: +1 forward, -1 reverse, 0 stop
void setWheel(int w, int dir) {
  writeCmd(M[w][0], dir > 0);
  writeCmd(M[w][1], dir < 0);
}

// fl, fr, bl, br each -1/0/+1
void drive(int fl, int fr, int bl, int br) {
  setWheel(0, fl); setWheel(1, fr); setWheel(2, bl); setWheel(3, br);
}
void stopAll()          { drive(0, 0, 0, 0); }
void goForward()        { drive(1, 1, 1, 1); }
void goReverse()        { drive(-1, -1, -1, -1); }
void strafeLeft()       { drive(-1, 1, 1, -1); }  // if car strafes right, flip all signs here
void strafeRight()      { drive(1, -1, -1, 1); }
void turnLeft()         { drive(-1, 1, -1, 1); }
void turnRight()        { drive(1, -1, 1, -1); }

// Fire one Trig group and measure TWO echoes that run at the same time.
// Returns distances in cm; 999 = nothing seen.
void pingGroup(int trig, int echo1, int echo2, int &dist1, int &dist2) {
  digitalWrite(trig, LOW);  delayMicroseconds(3);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long t0 = micros(), start1 = 0, start2 = 0, end1 = 0, end2 = 0;
  const unsigned long TIMEOUT = 15000;  // ~2.5 m, plenty for following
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
  for (int w = 0; w < 4; w++)
    for (int i = 0; i < 2; i++) { pinMode(M[w][i], OUTPUT); writeCmd(M[w][i], false); }
  pinMode(TRIG_A, OUTPUT); pinMode(TRIG_B, OUTPUT); pinMode(TRIG_C, OUTPUT);
  pinMode(ECHO_FC, INPUT); pinMode(ECHO_FL, INPUT); pinMode(ECHO_FR, INPUT);
  pinMode(ECHO_SL, INPUT); pinMode(ECHO_SR, INPUT);
  Serial.println("Following v2 ready (5 sensors, stock board).");
}

void loop() {
  int fc, dummy, fl, sr, fr, sl;
  pingGroup(TRIG_A, ECHO_FC, -1, fc, dummy);  delay(40);
  pingGroup(TRIG_B, ECHO_FL, ECHO_SR, fl, sr); delay(40);
  pingGroup(TRIG_C, ECHO_FR, ECHO_SL, fr, sl); delay(40);

  Serial.print("FC="); Serial.print(fc);
  Serial.print(" FL="); Serial.print(fl);
  Serial.print(" FR="); Serial.print(fr);
  Serial.print(" SL="); Serial.print(sl);
  Serial.print(" SR="); Serial.println(sr);

  if (fc >= 999 || fc > FOLLOW_MAX) {
    stopAll();  // nobody in range: wait (camera search comes later)
  } else if (fc < TOO_CLOSE) {
    goReverse();
  } else if (fc <= STOP_DIST) {
    stopAll();  // at following distance
  } else {
    // In follow range: centre on the person, then move forward.
    if (fl < fc - CENTRE_TOL && fl < fr && sl > SIDE_SAFE) {
      strafeLeft();           // person is to the left
    } else if (fr < fc - CENTRE_TOL && fr < fl && sr > SIDE_SAFE) {
      strafeRight();          // person is to the right
    } else {
      goForward();
    }
  }
}
