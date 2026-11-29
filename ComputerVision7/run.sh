#!/usr/bin/env bash
# Start the wrist-brick-alignment app and open it in the browser.
#   ./run.sh                     simulated camera (no hardware)
#   ./run.sh replay [path]       recorded .npz frames (default data/samples)
#   ./run.sh live [IP] [3D port] [2D port|none]   the O3R222 through the VPU (default from config/settings.json)
#   ./run.sh setup-yolo          install the optional YOLO cross-check (ultralytics, CPU torch)
#   ./run.sh test                run the module and workflow tests
# First run creates .venv/ here and installs the dependencies (no Node.js needed).
set -e
cd "$(dirname "$0")"
PY=${PYTHON:-python3}
ver=$($PY -c 'import sys; print("%d%02d" % sys.version_info[:2])' 2>/dev/null || echo 0)
if [ "$ver" -lt 309 ]; then echo "Need Python 3.9 or newer (sudo apt install python3 python3-venv)"; exit 1; fi
if [ ! -x .venv/bin/python ]; then
  echo "Creating .venv (first run)..."
  $PY -m venv .venv || true
fi
# Ubuntu without python3-venv makes a .venv with no pip in it: detect that and say how to fix it.
if ! .venv/bin/python -m pip --version >/dev/null 2>&1; then
  rm -rf .venv
  V=$($PY -c 'import sys; print("%d.%d" % sys.version_info[:2])')
  echo "Python's venv/pip support is missing. Run:"
  echo "  sudo apt install -y python3-venv python3-pip python${V}-venv"
  echo "then ./run.sh again."
  exit 1
fi
# Check on every start (a first install can be interrupted); install what is missing.
if ! .venv/bin/python -c "import numpy, cv2" 2>/dev/null; then
  echo "Installing numpy + OpenCV into .venv ..."
  .venv/bin/python -m pip install --upgrade pip
  .venv/bin/python -m pip install -r requirements.txt || { echo "Install failed (internet? see the pip error above)"; exit 1; }
  .venv/bin/python -c "import numpy, cv2" 2>/dev/null || .venv/bin/python -m pip install --force-reinstall --no-deps opencv-python-headless
  .venv/bin/python -c "import numpy, cv2" || { echo "OpenCV still not importable (see the error above; for libGL errors: sudo apt install libgl1 libglib2.0-0)"; exit 1; }
fi
VPY=.venv/bin/python
open_browser() { (sleep 2; command -v xdg-open >/dev/null && xdg-open "http://localhost:${PORT:-8090}" >/dev/null 2>&1) & }
case "${1:-sim}" in
  sim)     open_browser; exec $VPY -m wba.server --mode sim ;;
  replay)  open_browser; exec $VPY -m wba.server --mode replay --replay "${2:-data/samples}" ;;
  live)
    $VPY -c "import ifm3dpy" 2>/dev/null || { echo "Installing ifm3dpy (ifm's camera library, once)..."
      .venv/bin/python -m pip install -r requirements-camera.txt || { echo "ifm3dpy install failed: it has wheels for Python 3.9-3.13 on x86_64/ARM64 Linux. Check internet and python3 --version."; exit 1; }; }
    args=(--mode live); [ -n "$2" ] && args+=(--ip "$2"); [ -n "$3" ] && args+=(--port "$3"); [ -n "$4" ] && args+=(--rgb-port "$4")
    open_browser; exec $VPY -m wba.server "${args[@]}" ;;
  setup-yolo) exec .venv/bin/python -m pip install -r requirements-yolo.txt --extra-index-url https://download.pytorch.org/whl/cpu ;;
  test)    exec $VPY -m unittest discover -s tests -v ;;
  *)       sed -n 2,8p "$0" ;;
esac
