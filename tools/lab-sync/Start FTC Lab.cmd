@echo off
cd /d "%~dp0"
title FTC Lab - USB or WiFi - Ctrl+C to stop
py -3 -B "%~dp0sync.py" %*
if errorlevel 1 (
 if /i not "%~1"=="--once" pause
 exit /b 1
)
exit /b 0
