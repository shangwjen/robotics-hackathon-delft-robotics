#!/bin/bash
set -e
cd "$(dirname "$0")"
if [ ! -x .venv/bin/python ]; then python3 -m venv .venv; fi
if ! .venv/bin/python -c 'import numpy' >/dev/null 2>&1; then
  .venv/bin/python -m pip install 'numpy>=1.24,<3'
fi
(sleep 1; open http://127.0.0.1:8765) &
exec .venv/bin/python camera_web.py
