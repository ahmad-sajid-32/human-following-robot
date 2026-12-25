@echo off
REM Human Following Robot - REAL CAR start
REM Usage: START-ROBOT.bat [car-ip] [extra follower args]
REM   No IP: script auto-detects the car (car.local, AP, subnet scan)
REM   Example: START-ROBOT.bat 192.168.1.50
REM Browser is NOT opened; open the dashboard yourself when ready.
cd /d %~dp0
set PY=py
if exist .venv\Scripts\python.exe set PY=.venv\Scripts\python.exe
%PY% laptop\person_follow.py --watch phone %*
pause
