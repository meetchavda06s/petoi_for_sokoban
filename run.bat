@echo off
REM Usage: run.bat [--sim] [check|calibrate|view|teleop] [options]
cd /d "%~dp0"
call .venv\Scripts\activate.bat
python run.py %*
