@echo off
setlocal
if exist "%~dp0.venv\Scripts\python.exe" (
  "%~dp0.venv\Scripts\python.exe" -B "%~dp0tools\ftc.py" %*
) else (
  py -3 -B "%~dp0tools\ftc.py" %*
)
exit /b %errorlevel%
