@echo off
setlocal
if not defined SUMO_HOME set "SUMO_HOME=D:\SUMO"
cd /d "%~dp0"

if "%~1"=="" (
  py run_sim.py --topology single --scenario SC1 --seed 42 --controller fixed --gui
) else (
  py run_sim.py --gui %*
)
if errorlevel 1 pause
endlocal
