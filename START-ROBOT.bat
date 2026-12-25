@echo off
REM Human Following Robot - REAL CAR start
REM Usage: START-ROBOT.bat [car-ip] [extra follower args]
REM   No IP: script auto-detects the car (AP 192.168.4.1, car.local, scan)
REM   Example: START-ROBOT.bat 192.168.1.50 --model yolov8s.onnx
REM Browser is NOT opened; open the dashboard yourself when ready.
cd /d %~dp0
if exist .venv\Scripts\python.exe (set PY=.venv\Scripts\python.exe) else (set PY=py)
set CARIP=
set ARG=%~1
if defined ARG if not "%ARG:~0,2%"=="--" set CARIP=%ARG%
if defined CARIP goto withip
%PY% laptop\person_follow.py --watch phone %*
goto done
:withip
%PY% laptop\person_follow.py --car-ip %CARIP% --watch phone %*
:done
pause
