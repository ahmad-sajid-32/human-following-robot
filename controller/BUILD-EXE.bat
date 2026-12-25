@echo off
REM Build CarController.exe (run once on Windows)
cd /d %~dp0
py -m pip install pyinstaller requests pillow customtkinter
py -m PyInstaller --onefile --windowed --name CarController --icon logo.ico --add-data "logo.png;." --add-data "logo.ico;." car_controller.py
echo Done: dist\CarController.exe
pause
