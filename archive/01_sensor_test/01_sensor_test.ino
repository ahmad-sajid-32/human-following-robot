/*
  01_sensor_test.ino
  Human Following Robot - Step 2: test ONE HC-SR04 at a time.

  Wiring (test sensor):
    HC-SR04 Vcc  -> UNO 5V
    HC-SR04 Gnd  -> UNO GND
    HC-SR04 Trig -> UNO D12
    HC-SR04 Echo -> UNO D13

  Open Serial Monitor at 9600 baud.
  Hold a flat book at 10, 20, 40 cm. Readings should match within ~1-2 cm.
  Repeat with each of the 3 sensors before using any of them in the robot.
*/

const int TRIG_PIN = 12;
const int ECHO_PIN = 13;

long readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Timeout 25 ms (~4 m). Returns 0 if no echo.
  long duration = pulseIn(ECHO_PIN, HIGH, 25000);
  if (duration == 0) return -1;
  return duration / 58;  // microseconds to cm for HC-SR04
}

void setup() {
  Serial.begin(9600);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  Serial.println("HC-SR04 test - hold a book at 10 / 20 / 40 cm");
}

void loop() {
  long cm = readDistanceCm();
  if (cm < 0) {
    Serial.println("No echo - check wiring / object too close or angled");
  } else {
    Serial.print("Distance: ");
    Serial.print(cm);
    Serial.println(" cm");
  }
  delay(200);
}
