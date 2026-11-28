#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"

if [[ "$(uname -s)" == Darwin ]]; then
    printf '%s\n' 'Start this launcher inside Ubuntu. See PILE-INSPECTOR-README.md for the Mac VM setup.' >&2
    exit 1
fi

venv_python=".venv-pile/bin/python"
python_bin="${BRICK_VISION_PYTHON:-python3}"
if [[ -x "$venv_python" ]]; then
    python_bin="$venv_python"
fi
if ! command -v "$python_bin" >/dev/null; then
    printf '%s\n' 'Install Python and python3-venv in Ubuntu. See PILE-INSPECTOR-README.md.' >&2
    exit 1
fi
"$python_bin" -c 'import sys; sys.exit(0 if (3, 10) <= sys.version_info[:2] <= (3, 13) else "Pile Inspector needs Python 3.10 through 3.13. Check the interpreter and any existing .venv-pile.")'
if [[ ! -x "$venv_python" ]]; then
    "$python_bin" -m venv .venv-pile
fi

"$venv_python" -m pip install --only-binary=ifm3dpy -r requirements-pile.txt
if [[ -z "${OPENAI_API_KEY:-}" ]]; then
    printf '%s\n' 'Set OPENAI_API_KEY to analyze a frame. You can still start the camera viewer.'
fi
exec "$venv_python" -m brick_vision.pile_web "$@"
