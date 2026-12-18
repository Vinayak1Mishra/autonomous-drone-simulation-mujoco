#!/bin/sh
# macOS and Linux launcher. On macOS the MuJoCo viewer must be started with mjpython.
set -e
cd "$(dirname "$0")"
python3 -m pip install --quiet -r requirements.txt
python3 generate_assets.py
python3 add_rocks.py
if [ "$(uname)" = "Darwin" ]; then mjpython simulate.py; else python3 simulate.py; fi
