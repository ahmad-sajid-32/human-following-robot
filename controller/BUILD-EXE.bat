@echo off
REM Build CarController.exe (run once on Windows)
cd /d %~dp0
py -m pip install pyinstaller requests pillow
py make_logo.py
py -m PyInstaller --onefile --windowed --name CarController --icon logo.ico car_controller.py
echo Done: dist\CarController.exe
pause
