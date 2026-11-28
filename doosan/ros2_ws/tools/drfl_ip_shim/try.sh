#!/bin/bash
# EXPERIMENT (see shim.c). Run from the Mac:
#   docker compose exec -it -e DRFL_FAKE_IP=<Mac Ethernet IP> ros bash /ros2_ws/tools/drfl_ip_shim/try.sh <controller IP>
set -e
HOST="${1:-192.168.137.99}"
DIR=/ros2_ws/tools/drfl_ip_shim
: "${DRFL_FAKE_IP:?Set DRFL_FAKE_IP to the Mac Ethernet IP, for example -e DRFL_FAKE_IP=192.168.137.51}"
gcc -shared -fPIC -O2 -o /tmp/libdrfl_shim.so "$DIR/shim.c" -ldl
pkill -INT -f "ros2_control_node|dsr_bringup2" 2>/dev/null && sleep 3 || true
source /opt/ros/jazzy/setup.bash; source /opt/dsr_ws/install/setup.bash
echo "Driver -> $HOST:12345, reporting login address as $DRFL_FAKE_IP. Ctrl+C to stop."
export LD_PRELOAD=/tmp/libdrfl_shim.so
exec ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py mode:=real host:="$HOST" port:=12345 model:=m1013 gui:=false
