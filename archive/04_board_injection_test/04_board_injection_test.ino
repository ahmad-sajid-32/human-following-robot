// 04_board_injection_test.ino — Human Following Robot
// Tests ONE stock-board motor channel at a time, through the optocoupler.
// Run this ONLY after the probing worksheet is complete and the 8 driver
// input pins are known. Car on blocks / wheels in the air. Remote OFF.
//
// WIRING (fill in after probing — this is the table to complete):
//   Arduino D2 -> opto ch1 -> driver input pin ___  (wheel FL, input A)
//   Arduino D3 -> opto ch2 -> driver input pin ___  (wheel FL, input B)
//   Arduino D4 -> opto ch3 -> driver input pin ___  (wheel FR, input A)
//   Arduino D5 -> opto ch4 -> driver input pin ___  (wheel FR, input B)
//   Arduino D6 -> opto ch5 -> driver input pin ___  (wheel BL, input A)
//   Arduino D7 -> opto ch6 -> driver input pin ___  (wheel BL, input B)
//   Arduino D8 -> opto ch7 -> driver input pin ___  (wheel BR, input A)
//   Arduino D9 -> opto ch8 -> driver input pin ___  (wheel BR, input B)
//
// Serial commands (115200 baud), each drive lasts 1.5 s then stops:
//   1,2,3,4 = wheel FL, FR, BL, BR forward      r = same wheel reverse
//   a = all four wheels forward 1.5 s           s = stop everything
// NOTE: the receiver outputs to the drivers must be ISOLATED first
// (see BUILD-PLAN-v3-MECANUM.md §11), or the receiver and Arduino
// will drive the same pin together.
//
// POLARITY CHECK (do this first): switch the car on with wheels in the
// air and send NO command. Nothing should move. If wheels spin on their
// own, switch the car OFF at once, set INVERT_OUTPUTS to true below AND
// in 05_following_5sensor_stock_board, then re-upload. The two sketches
// must always carry the same INVERT_OUTPUTS value.

const int CH[8] = {2, 3, 4, 5, 6, 7, 8, 9};  // A/B pairs per wheel: FL, FR, BL, BR
const char *WHEEL[4] = {"FL", "FR", "BL", "BR"};
const unsigned long PULSE_MS = 1500;
const bool INVERT_OUTPUTS = false;  // must match sketch 05

void writeCmd(int pin, bool on) {
  digitalWrite(pin, (on != INVERT_OUTPUTS) ? HIGH : LOW);
}

void allOff() {
  for (int i = 0; i < 8; i++) writeCmd(CH[i], false);
}

void driveWheel(int w, bool forward) {
  allOff();
  int a = CH[w * 2], b = CH[w * 2 + 1];
  writeCmd(forward ? a : b, true);
  Serial.print("Driving ");
  Serial.print(WHEEL[w]);
  Serial.println(forward ? " FORWARD" : " REVERSE");
  delay(PULSE_MS);
  allOff();
  Serial.println("Stopped.");
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 8; i++) { pinMode(CH[i], OUTPUT); writeCmd(CH[i], false); }
  Serial.println("Board injection test ready. Wheels in the air, remote OFF.");
  Serial.println("1-4: wheel fwd | r: reverse last | a: all fwd | s: stop");
}

int lastWheel = 0;
void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c >= '1' && c <= '4') { lastWheel = c - '1'; driveWheel(lastWheel, true); }
  else if (c == 'r') { driveWheel(lastWheel, false); }
  else if (c == 'a') {
    Serial.println("All wheels FORWARD");
    for (int i = 0; i < 8; i += 2) writeCmd(CH[i], true);
    delay(PULSE_MS);
    allOff();
    Serial.println("Stopped.");
  }
  else if (c == 's') { allOff(); Serial.println("Stopped."); }
}
