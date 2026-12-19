@echo off
setlocal
pushd "%~dp0"
if exist ".venv\Scripts\python.exe" goto dependencies
where py >nul 2>nul
if errorlevel 1 goto use_python
py -3 -m venv .venv
if errorlevel 1 goto failed
goto dependencies
:use_python
python -m venv .venv
if errorlevel 1 goto failed
:dependencies
if exist "wheels\pyserial-3.5-py2.py3-none-any.whl" goto offline
".venv\Scripts\python.exe" -m pip install --index-url https://pypi.org/simple -r requirements.txt
if errorlevel 1 goto failed
goto launch
:offline
".venv\Scripts\python.exe" -m pip install --no-index --find-links wheels -r requirements.txt
if errorlevel 1 goto failed
:launch
".venv\Scripts\python.exe" -c "import tkinter; import serial; from serial.tools import list_ports"
if errorlevel 1 goto failed
".venv\Scripts\python.exe" bt_control.py
if errorlevel 1 goto failed
popd
exit /b 0
:failed
echo.
echo Startup failed. Install Python 3.11 or 3.12 with Tcl/Tk and pip.
echo See README.md for setup instructions.
pause
popd
exit /b 1
