#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
if [ ! -x .venv-pile/bin/python ]; then python3 -m venv .venv-pile; fi
.venv-pile/bin/python -m pip install -r requirements-pile.txt
if [ -z "${OPENAI_API_KEY:-}" ]; then echo 'Set OPENAI_API_KEY before analyzing a frame.'; fi
exec .venv-pile/bin/python -m brick_vision.pile_web
