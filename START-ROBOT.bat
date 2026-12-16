@echo off
REM Human Following Robot - REAL CAR start
REM Before double-clicking: power the car, join its WiFi
REM (HumanFollowingRobot), then run this. Browser is NOT opened;
REM open the dashboard yourself when ready:
REM   Dashboard: http://192.168.4.1/
REM Extra args pass to the follower, e.g.  START-ROBOT.bat --no-annotated
cd /d %~dp0
if exist .venv\Scripts\python.exe (set PY=.venv\Scripts\python.exe) else (set PY=py)
curl -s -o nul --max-time 2 http://192.168.4.1/status
if not %errorlevel%==0 (
  echo Car not reachable at 192.168.4.1
  echo Power the car and join the HumanFollowingRobot WiFi first.
  pause
  exit /b 1
)
set RAWQ=
for %%A in (%*) do if /i "%%A"=="--no-annotated" set RAWQ=?raw=1
echo Car found. Dashboard: http://192.168.4.1/%RAWQ%
echo Flip the dashboard Follow toggle ON when ready.
%PY% laptop\person_follow.py --car http://192.168.4.1 --stream http://192.168.4.1:81/stream --watch phone %*
pause
