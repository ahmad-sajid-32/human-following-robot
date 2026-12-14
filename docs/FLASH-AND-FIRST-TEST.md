# Human Following Robot — Flash + First Test (in order)

Do the downloads first, while the laptop still has normal internet.
The car's own WiFi hotspot has **no internet**, so anything not
downloaded before you join it cannot be downloaded after.

## Status as of 12 Dec 2026 (verified in chat)
- [x] Arduino IDE 2.3.11 installed; **esp32 by Espressif Systems 3.3.12**
      installed (not "Arduino ESP32 Boards")
- [x] Red sticker peeled off the camera lens
- [x] Firmware compiled clean (AI Thinker ESP32-CAM, 32% program space)
- [x] CH340 driver installed; board appears as **COM3**
- [x] Firmware flashed and hash-verified (IO3 wire left connected —
      the car stays sealed; flashing worked anyway)
- [x] On **USB power**: `HumanFollowingRobot` WiFi appears, dashboard at
      http://192.168.4.1 loads, Camera OK, live video streams
      (upside down — fixed in the reflash below), flash LED lighting on
      reverse is expected (IO4 is shared with L298N IN4)
- [ ] **Battery-only power: WiFi did not appear** (lower-board LED on).
      Suspected weak boost / low battery sagging under WiFi+camera load.
      Next: charge battery fully, reflash the version with upright video
      + lower WiFi TX power, then retest on battery alone
- [ ] Sensor distances read `--` on USB power (sensors/motors run off the
      battery/boost rail) — verify readings on battery power
- [ ] Laptop person-follow setup (`setup_laptop.bat`) — not yet confirmed
      run; do it on normal internet before joining the car hotspot

## Safety rules (every step)
- **Car battery switch OFF for the whole USB connection.** Never have
  battery power and USB power on the ESP32 at the same time.
- Never plug or unplug any wire while power (USB or battery) is on.
- First motor tests with wheels in the air (car lifted on a book/box).
- Heat, burning smell, buzzing, or uncommanded wheel movement:
  switch OFF first, report after.

## Reflash (battery OFF, USB plugged in)
- [ ] Open the latest `07_esp32cam_car_firmware.ino` (discard older copies)
- [ ] Hold **IO0** button on the MB base, press **RST** once, release IO0
- [ ] Tools → Port → COM3, click **Upload**, wait for Done uploading
- [ ] Rejoin `HumanFollowingRobot` (password `followme123`), open
      http://192.168.4.1 — video should now be upright

## Battery test
- [ ] Charge the car battery fully first
- [ ] Unplug USB, car lifted, battery ON, wait 30 seconds
- [ ] Scan for `HumanFollowingRobot`. If it appears: open the dashboard,
      check the four sensor distances (wave a hand ~20 cm in front of
      each sensor; `--` = no echo), then do the channel test below.
      If it still does not appear: switch OFF and report — that points
      at the boost/battery hardware, not the code.

## Channel test (car lifted, wheels in the air, battery power)
- [ ] Hold **channel A only** on the dashboard — note which two wheels spin
- [ ] Hold **channel B only** — note which two wheels spin
- [ ] Report both pairs back. That one observation sets `PAIRING` in the
      firmware to match the sealed wiring (left/right = turn,
      diagonal = strafe, front/rear = straight-line only), then reflash
      if it differs from the current front/rear default.

## Following test
- [ ] First, on normal internet: run
      `code/08_laptop_person_follow/setup_laptop.bat` (installs
      ultralytics / opencv / requests, pre-downloads YOLO weights;
      needs Python from python.org with "Add python.exe to PATH")
- [ ] Join the laptop to `HumanFollowingRobot`, then
      `py person_follow.py` from `code/08_laptop_person_follow/`
- [ ] Walk in front of the car. Keys: **q** quit (car stops),
      **space** stop now.
- Manual dashboard driving and the laptop follow script both send
  commands — run **one at a time**, never both together.
