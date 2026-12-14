@echo off
REM Human Following Robot - laptop setup (Windows)
REM Run this ONCE while the laptop still has normal internet.
REM Do NOT join the car's "HumanFollowingRobot" WiFi yet - that hotspot
REM has no internet, and this setup needs to download packages + the
REM YOLO model weights. Join the car hotspot only after this finishes.

echo === Checking Python ===
py --version
if errorlevel 1 (
  echo.
  echo Python was not found. Install it from https://www.python.org/downloads/
  echo IMPORTANT: tick "Add python.exe to PATH" on the first installer screen.
  pause
  exit /b 1
)

echo.
echo === Installing packages (ultralytics pulls in PyTorch - large, be patient) ===
py -m pip install --upgrade pip
py -m pip install ultralytics opencv-python requests
if errorlevel 1 (
  echo.
  echo Package install failed. Check your internet connection and run this again.
  pause
  exit /b 1
)

echo.
echo === Pre-downloading YOLO weights (yolov8n.pt, ~6 MB) ===
cd /d "%~dp0"
py -c "from ultralytics import YOLO; YOLO('yolov8n.pt'); print('Weights ready.')"
if errorlevel 1 (
  echo.
  echo Weights download failed. Check your internet connection and run this again.
  pause
  exit /b 1
)

echo.
echo === DONE ===
echo Laptop side is ready. Now you can join the car WiFi:
echo   Network : HumanFollowingRobot
echo   Password: followme123
echo Then open http://192.168.4.1 in the browser for the channel test,
echo and run:  py person_follow.py
pause
