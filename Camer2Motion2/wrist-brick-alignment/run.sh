#!/usr/bin/env bash
# Start the wrist-brick-alignment app and open it in the browser.
#   ./run.sh                     simulated camera (no hardware)
#   ./run.sh replay [path]       recorded .npz frames (default data/samples)
#   ./run.sh live [IP] [port]    the O3R222 through the VPU (default from config/settings.json)
#   ./run.sh setup-yolo          install the optional YOLO cross-check (ultralytics, CPU torch)
#   ./run.sh test                run the module and workflow tests
# First run creates .venv/ here and installs the dependencies (no Node.js needed).
set -e
cd "$(dirname "$0")"
PY=${PYTHON:-python3}
if [ ! -x .venv/bin/python ]; then
  echo "Creating .venv (first run)..."
  $PY -m venv .venv || { echo "Need python3-venv: sudo apt install python3-venv"; exit 1; }
  .venv/bin/pip install -q --upgrade pip
  .venv/bin/pip install -q -r requirements.txt
fi
VPY=.venv/bin/python
open_browser() { (sleep 2; command -v xdg-open >/dev/null && xdg-open "http://localhost:${PORT:-8090}" >/dev/null 2>&1) & }
case "${1:-sim}" in
  sim)     open_browser; exec $VPY -m wba.server --mode sim ;;
  replay)  open_browser; exec $VPY -m wba.server --mode replay --replay "${2:-data/samples}" ;;
  live)
    $VPY -c "import ifm3dpy" 2>/dev/null || { echo "Installing ifm3dpy..."; .venv/bin/pip install -q -r requirements-camera.txt; }
    args=(--mode live); [ -n "$2" ] && args+=(--ip "$2"); [ -n "$3" ] && args+=(--port "$3")
    open_browser; exec $VPY -m wba.server "${args[@]}" ;;
  setup-yolo) exec .venv/bin/pip install -r requirements-yolo.txt --extra-index-url https://download.pytorch.org/whl/cpu ;;
  test)    exec $VPY -m unittest discover -s tests -v ;;
  *)       sed -n 2,8p "$0" ;;
esac
