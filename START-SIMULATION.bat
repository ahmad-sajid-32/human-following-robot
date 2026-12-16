@echo off
REM Human Following Robot - SIMULATION start
REM Starts simulator (webcam) + laptop follower. Browser is NOT opened;
REM open these yourself when ready:
REM   Room:      http://127.0.0.1:8080/
REM   Dashboard: http://127.0.0.1:8080/dashboard
REM Extra args pass to the follower, e.g.  START-SIMULATION.bat --no-annotated
cd /d %~dp0
if exist .venv\Scripts\python.exe (set PY=.venv\Scripts\python.exe) else (set PY=py)
REM Already running? Don't start a second simulator on the same port.
curl -s -o nul --max-time 1 http://127.0.0.1:8080/status
if %errorlevel%==0 (
  echo Simulator already running - reusing it.
) else (
  start "Simulator" %PY% simulator\car_simulator.py --webcam
  timeout /t 2 /nobreak >nul
)
set RAWQ=
for %%A in (%*) do if /i "%%A"=="--no-annotated" set RAWQ=?raw=1
echo Room:      http://127.0.0.1:8080/
echo Dashboard: http://127.0.0.1:8080/dashboard%RAWQ%
%PY% laptop\person_follow.py --car http://127.0.0.1:8080 --stream http://127.0.0.1:8080/stream --watch phone %*
pause
