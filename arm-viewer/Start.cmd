@echo off
cd /d "%~dp0"
python -B viewer.py %*
if errorlevel 1 pause
