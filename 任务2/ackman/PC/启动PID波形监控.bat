@echo off
cd /d "%~dp0"
python pid_waveform_viewer.py
if errorlevel 1 pause
