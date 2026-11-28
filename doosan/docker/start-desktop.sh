#!/bin/bash
# Starts a virtual screen (:1), a window manager and noVNC on port 6080,
# so MuJoCo and RViz windows show up at http://localhost:6080/vnc.html
set -e
rm -f /tmp/.X1-lock /tmp/.X11-unix/X1
Xvnc :1 -geometry "${SCREEN_SIZE:-1600x900}" -depth 24 -SecurityTypes None \
     -localhost yes -AlwaysShared >/tmp/xvnc.log 2>&1 &
for i in $(seq 1 50); do xdpyinfo -display :1 >/dev/null 2>&1 && break; sleep 0.2; done
fluxbox >/tmp/fluxbox.log 2>&1 &
websockify --web /usr/share/novnc 6080 localhost:5901 >/tmp/novnc.log 2>&1 &
exec "$@"
