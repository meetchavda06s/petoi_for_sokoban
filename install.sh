#!/usr/bin/env bash
# One-time setup on macOS / Linux: creates .venv and installs the packages.
set -e
cd "$(dirname "$0")"
python3 -m venv .venv
. .venv/bin/activate
python -m pip install --upgrade pip
pip install -r requirements.txt
python tools/make_markers.py
echo "Done. Try:   ./run.sh --sim"
