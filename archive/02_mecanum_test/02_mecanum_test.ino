/*
  02_mecanum_test.ino
  Human Following Robot - Step 6: prove every mecanum movement.

  Pin map (Build Plan v3):
    L298N #1 (front): FL IN1=D2 IN2=D3 | FR IN3=D4 IN4=D5
    L298N #2 (back) : BL IN1=D6 IN2=D7 | BR IN3=D8 IN4=D9
    ALL ENA/ENB (both drivers, enable jumpers REMOVED) -> D11 (common PWM)
    All grounds common. Motor power 7.4V to both drivers' +12V.

  Put the car ON A BOX, wheels free. Open Serial Monitor (9600):
  each movement runs 2 seconds and prints its name first.
  If a wheel turns the wrong way for the movement, SWAP THAT MOTOR'S
  TWO WIRES - do not fix wiring mistakes in code.
*/

// Motor pins: {IN_A, IN_B}
const int FL[2] = {2, 3};
const int FR[2] = {4, 5};
const int BL[2] = {6, 7};
const int BR[2] = {8, 9};
const int EN_PWM = 11;

const int SPEED_PWM = 170;  // 0-255

// dir: 1 = forward, -1 = reverse, 0 = stop
void setMotor(const int m[2], int dir) {
  if (dir > 0)      { digitalWrite(m[0], HIGH); digitalWrite(m[1], LOW); }
  else if (dir < 0) { digitalWrite(m[0], LOW);  digitalWrite(m[1], HIGH); }
  else              { digitalWrite(m[0], LOW);  digitalWrite(m[1], LOW); }
}

// Mecanum movement table (X roller configuration)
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

void testMove(const char* name, void (*fn)()) {
  Serial.println(name);
  fn();
  delay(2000);
  stopAll();
  delay(1000);
}

void setup() {
  Serial.begin(9600);
  int pins[] = {2,3,4,5,6,7,8,9};
  for (int i = 0; i < 8; i++) pinMode(pins[i], OUTPUT);
  pinMode(EN_PWM, OUTPUT);
  analogWrite(EN_PWM, SPEED_PWM);
  stopAll();
  Serial.println("Mecanum test starting in 3 seconds - wheels free!");
  delay(3000);
}

void loop() {
  testMove("FORWARD", forward);
  testMove("BACKWARD", backward);
  testMove("ROTATE RIGHT", rotateRight);
  testMove("ROTATE LEFT", rotateLeft);
  testMove("STRAFE RIGHT", strafeRight);
  testMove("STRAFE LEFT", strafeLeft);
  Serial.println("Cycle done - restarting in 3 s (switch off to stop)");
  stopAll();
  delay(3000);
}
