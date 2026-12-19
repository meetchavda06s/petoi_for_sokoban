@echo off
REM Usage: run.bat [--move R,C:R,C] [--serve] [--measure] [--check] [--no-robot] [--headless]
cd /d "%~dp0"
call .venv\Scripts\activate.bat
python run.py %*
