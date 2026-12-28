@echo off
cd /d "%~dp0"
if not exist .venv\Scripts\python.exe (
  py -3 -m venv .venv || goto :fail
)
.venv\Scripts\python.exe -c "import PySide6, skyfield, numpy" >nul 2>nul
if errorlevel 1 (
  .venv\Scripts\python.exe -m pip install -r requirements.txt || goto :fail
)
.venv\Scripts\python.exe main.py
if errorlevel 1 goto :fail
exit /b 0
:fail
echo SatTracker could not start. Check Python and dependency installation.
pause
