@echo off
REM Human Following Robot - one double-click start (simulator mode)
REM For the real car: join HumanFollowingRobot WiFi, then run
REM   laptop\auto_start.ps1   (or the person_follow command in README)
cd /d %~dp0
if exist .venv\Scripts\python.exe (set PY=.venv\Scripts\python.exe) else (set PY=py)
start "Simulator" %PY% simulator\car_simulator.py --webcam
timeout /t 2 /nobreak >nul
start "" http://127.0.0.1:8080/
start "" http://127.0.0.1:8080/dashboard
%PY% laptop\person_follow.py --car http://127.0.0.1:8080 --stream http://127.0.0.1:8080/stream --watch phone
pause
