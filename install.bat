@echo off
REM One-time setup on Windows: creates .venv and installs the packages.
cd /d "%~dp0"
py -3 -m venv .venv 2>nul || python -m venv .venv
call .venv\Scripts\activate.bat
python -m pip install --upgrade pip
pip install -r requirements.txt
python tools\make_markers.py
echo.
echo Done. Try:   run.bat --sim
pause
