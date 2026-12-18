#!/usr/bin/env bash
# Usage: ./run.sh [--sim] [check|calibrate|view|teleop] [options]
cd "$(dirname "$0")"
. .venv/bin/activate
python run.py "$@"
