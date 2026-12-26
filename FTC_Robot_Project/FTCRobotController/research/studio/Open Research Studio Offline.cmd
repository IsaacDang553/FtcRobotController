@echo off
setlocal
cd /d "%~dp0"
py -3 -B "%~dp0studio.py" --open
if errorlevel 1 pause
