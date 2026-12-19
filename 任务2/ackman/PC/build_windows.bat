@echo off
setlocal
pushd "%~dp0"
if exist ".venv-package\Scripts\python.exe" goto install
where py >nul 2>nul
if errorlevel 1 goto use_python
py -3 -m venv .venv-package
if errorlevel 1 goto failed
goto install
:use_python
python -m venv .venv-package
if errorlevel 1 goto failed
:install
".venv-package\Scripts\python.exe" -m pip install --index-url https://pypi.org/simple -r requirements-build.txt
if errorlevel 1 goto failed
".venv-package\Scripts\python.exe" -m PyInstaller --noconfirm --clean --onedir --windowed --name AckermannControl --distpath dist --workpath build --specpath build bt_control.py
if errorlevel 1 goto failed
echo Built: dist\AckermannControl\AckermannControl.exe
echo Share the ENTIRE dist\AckermannControl folder, including _internal.
pause
popd
exit /b 0
:failed
echo Build failed. See errors above.
pause
popd
exit /b 1
