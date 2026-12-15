# Human Following Robot

An ESP32-CAM robot car that follows a person: the car streams video over
its own WiFi hotspot, a laptop runs YOLO person detection and sends drive
commands back, and four ultrasonic sensors on the car enforce a safety
stop no matter what the laptop says. A built-in web dashboard allows
manual FPV driving from any phone or laptop browser.

MS CS semester project, University of Okara.

## Architecture

```
OV2640 camera ──► ESP32-CAM (sole controller)
                    ├─ WiFi hotspot "HumanFollowingRobot" (192.168.4.1)
                    ├─ port 80: dashboard + /cmd + /status
                    ├─ port 81: MJPEG video stream
                    ├─ 4x HC-SR04 (Front/Back/Left/Right) safety override
                    └─ L298N motor driver ──► 4 mecanum-wheel motors (2 channels)
Laptop: YOLOv8n person detection on the stream ──► drive commands
```

Two web servers on purpose: the endless video stream handler would block
drive commands if they shared one server.

## Repository layout

| Path                                 | What                                                              |
| ------------------------------------ | ----------------------------------------------------------------- |
| `firmware/07_esp32cam_car_firmware/` | Car firmware (Arduino, ESP32 core 3.x, AI Thinker ESP32-CAM)      |
| `laptop/person_follow.py`            | YOLO person-following brain                                       |
| `laptop/setup_laptop.bat`            | Windows setup for the laptop side                                 |
| `simulator/car_simulator.py`         | Fake car with identical endpoints for hardware-free testing/demos |
| `docs/`                              | Flash + first-test checklist, build plans, inventory              |
| `archive/`                           | Superseded sketches 01-06 (design evolution; do not flash)        |
| `tools/`                             | Diagram generation script                                         |

## Wiring (final)

| Signal                                     | ESP32-CAM pin                                      |
| ------------------------------------------ | -------------------------------------------------- |
| L298N IN1 / IN2 (channel A)                | IO14 / IO15                                        |
| L298N IN3 / IN4 (channel B)                | IO13 / IO4 (IO4 also lights the flash LED: normal) |
| Trig A (Front+Back sensors)                | IO1                                                |
| Trig B (Left+Right sensors)                | IO12                                               |
| Echo 1 (Front+Left, diode + 1k/2k divider) | IO2                                                |
| Echo 2 (Back+Right, diode + 1k/2k divider) | IO3                                                |

Power: 3.7V 1S battery to L298N motor supply; 5V boost (2A+) for
ESP32-CAM, sensors and L298N logic; common ground; L298N 5V-EN jumper
removed, ENA/ENB jumpers on.

**Motor pairing matters.** One L298N = 2 channels for 4 motors, so motors
run in pairs and the pairing decides the possible motion: left/right =
tank turn, diagonal = strafe, front/rear = straight line only. Set
`PAIRING` in the firmware to match the wiring; the dashboard channel-test
buttons identify the pairing without opening the car.

## Quick start

### Python environment (venv)

```
py -m venv .venv
.venv\Scripts\Activate.ps1
py -m pip install --upgrade pip
pip install -r laptop/requirements.txt
```

If PowerShell blocks activation once:
`Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`, then activate again.
The simulator itself needs no packages; the venv is for the laptop
follower (YOLO/OpenCV) and simulator `--webcam` mode.

### Simulator (no hardware)

```
py simulator/car_simulator.py
```

Open http://127.0.0.1:8080 (top-down room, drag the person) and
http://127.0.0.1:8080/dashboard. Add `--webcam` to stream your webcam
instead of the synthetic camera (needs `opencv-python`).

### Real car

1. Arduino IDE + **esp32 by Espressif Systems** board package (3.x),
   board **AI Thinker ESP32-CAM**.
2. Follow `docs/FLASH-AND-FIRST-TEST.md` exactly — especially:
   **car battery OFF whenever USB is connected.**
3. Join WiFi `HumanFollowingRobot`, open http://192.168.4.1 for the
   dashboard. Change `AP_PASS` in the firmware before real use.
4. Laptop following: run `laptop/setup_laptop.bat` once (with internet),
   join the car hotspot, then `py laptop/person_follow.py`.
   Against the simulator:
   `py laptop/person_follow.py --car http://127.0.0.1:8080 --stream http://127.0.0.1:8080/stream`

## Safety behaviour

- Front sensor < 15 cm blocks forward; back sensor < 15 cm blocks reverse.
- No command for 600 ms (WiFi drop, script closed, button released) = stop.
- Manual dashboard and the follow script must not run at the same time;
  both send commands and the last one wins.
