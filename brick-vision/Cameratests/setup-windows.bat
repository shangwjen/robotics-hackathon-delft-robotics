@echo off
setlocal
cd /d "%~dp0"
echo Camera Bench setup for 64-bit Windows
where py >nul 2>nul
if errorlevel 1 goto no_python
py -3.12 -c "import sys,struct; assert sys.version_info[:2] == (3,12) and struct.calcsize('P') == 8" >nul 2>nul
if errorlevel 1 goto no_python
if not exist ".venv\Scripts\python.exe" (
  echo Creating Python 3.12 environment...
  py -3.12 -m venv .venv
  if errorlevel 1 goto failure
)
.venv\Scripts\python.exe -c "import sys,struct; assert sys.version_info[:2] == (3,12) and struct.calcsize('P') == 8" >nul 2>nul
if errorlevel 1 (
  echo Existing .venv is not 64-bit Python 3.12. Rename or delete it, then rerun setup.
  goto failure
)
echo Installing NumPy and ifm3dpy. Internet is required...
.venv\Scripts\python.exe -m pip install -r requirements-windows.txt
if errorlevel 1 goto failure
.venv\Scripts\python.exe -c "import numpy; import ifm3dpy.device; import ifm3dpy.framegrabber; print('Dependencies imported successfully.')"
if errorlevel 1 goto failure
echo.
echo Setup complete. Run start-camera-tests.bat to open the page.
pause
exit /b 0
:no_python
echo Install 64-bit Python 3.12 from python.org and enable the Python launcher.
:failure
echo Setup did not complete. Review the message above.
pause
exit /b 1
