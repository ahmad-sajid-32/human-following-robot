@echo off
REM Human Following Robot - REAL CAR start
REM Before double-clicking: power the car, join its WiFi
REM (HumanFollowingRobot), then run this. Browser is NOT opened;
REM open the dashboard yourself when ready:
REM   Dashboard: http://192.168.4.1/
REM Extra args pass to the follower
cd /d %~dp0
if exist .venv\Scripts\python.exe (set PY=.venv\Scripts\python.exe) else (set PY=py)
set CARIP=192.168.4.1
if not "%~1"=="" if not "%~1:~0,2%"=="--" set CARIP=%~1
curl -s -o nul --max-time 2 http://%CARIP%/status
if not %errorlevel%==0 echo Car not at %CARIP% - script will auto-detect on this network...
set RAWQ=
for %%A in (%*) do if /i "%%A"=="--no-annotated" set RAWQ=?raw=1
echo Car found. Dashboard: http://%CARIP%/%RAWQ%
echo Flip the dashboard Follow toggle ON when ready.
if "%CARIP%"=="192.168.4.1" (%PY% laptop\person_follow.py --watch phone %*) else (%PY% laptop\person_follow.py --car-ip %CARIP% --watch phone %*)
pause
