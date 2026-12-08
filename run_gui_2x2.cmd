@echo off
setlocal
if not defined SUMO_HOME set "SUMO_HOME=D:\SUMO"
cd /d "%~dp0"

rem Tier 2: 2x2 grid network, opened in SUMO-GUI.
py run_sim.py --topology grid2x2 --scenario SC1 --seed 42 --controller fixed --gui %*
if errorlevel 1 pause
endlocal
