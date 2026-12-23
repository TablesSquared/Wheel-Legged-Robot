@echo off
rem [cheesecake] passes args to run_sim.sh in WSL Ubuntu
wsl -d Ubuntu --cd "%~dp0." -- bash ./run_sim.sh %*
if errorlevel 1 pause
