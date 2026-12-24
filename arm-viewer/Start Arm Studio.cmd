@echo off
cd /d "%~dp0"
python -B studio.py %*
if errorlevel 1 pause
