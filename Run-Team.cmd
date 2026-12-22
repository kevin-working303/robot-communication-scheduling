@echo off
cd /d "%~dp0"
wsl.exe -d Ubuntu-22.04 -- bash ./run.sh --answers config/team.yaml full
if errorlevel 1 echo Run failed. See the error above.
pause
