@echo off
setlocal
cd /d "%~dp0"
title FTC Research Studio - local analysis and Lab Sync
py -3 -B "%~dp0studio.py" --sync --open
if errorlevel 1 pause
