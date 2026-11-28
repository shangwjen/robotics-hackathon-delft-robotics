@echo off
setlocal
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
  echo First run setup-windows.bat to install dependencies.
  pause
  exit /b 1
)
.venv\Scripts\python.exe -c "import numpy; import ifm3dpy.device; import ifm3dpy.framegrabber" >nul 2>nul
if errorlevel 1 (
  echo Dependencies are missing. Run setup-windows.bat first.
  pause
  exit /b 1
)
echo Opening Camera Bench at http://127.0.0.1:8765
echo Leave this window open while using the page. Press Ctrl+C to stop.
start "" "http://127.0.0.1:8765"
.venv\Scripts\python.exe camera_web.py
if errorlevel 1 (
  echo The server stopped with an error. See the message above.
  pause
)
