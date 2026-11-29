#!/bin/bash
# Helper for the Doosan M1013 simulator. Run from this folder on your Mac.
#   ./run.sh build          build the Docker image (first time: 15-30 min)
#   ./run.sh sim            start the simulator (emulator + MuJoCo + RViz)
#   ./run.sh demo           run Doosan's pick-and-place demo in the simulator
#   ./run.sh brick          build + start the brick scene (suction tool, two tables, brick)
#   ./run.sh pick           run the brick pick-and-drop task (after ./run.sh brick)
#   ./run.sh status         plain-language status: is it running, joint angles, gripper
#   ./run.sh watch          the same, refreshing every second (Ctrl+C to quit)
#   ./run.sh real <IP>      connect to the real robot (default 192.168.137.100)
#   ./run.sh gui [IP]       control panel with live log at http://localhost:8080 (sim or real robot)
#   ./run.sh motion-gui [IP] motion panel: connect, MoveIt, pick/place pattern, 3D, logs at http://localhost:8081
#   ./run.sh shell          open a terminal inside the container
#   ./run.sh stop           stop everything
set -e
cd "$(dirname "$0")"
# Docker Desktop doesn't always put `docker` on the PATH; find it in its usual places.
export PATH="$PATH:$HOME/.docker/bin:/Applications/Docker.app/Contents/Resources/bin"

ROS_ENV='source /opt/ros/jazzy/setup.bash; source /opt/dsr_ws/install/setup.bash; [ -f /ros2_ws/install/setup.bash ] && source /ros2_ws/install/setup.bash'
# On a Linux laptop, real-robot commands share the laptop's network (see docker-compose.linux.yml).
GUI_BIND=0.0.0.0
# `./run.sh gui` with no IP is for the simulator, so it keeps the normal network (it must reach
# the "emulator" container and must not restart a running ./run.sh brick).
if [ "$(uname)" = Linux ] && { [ "$1" = real ] || { { [ "$1" = gui ] || [ "$1" = motion-gui ]; } && [ -n "$2" ]; }; }; then
  export COMPOSE_FILE=docker-compose.yml:docker-compose.linux.yml
  GUI_BIND=127.0.0.1   # host network: keep the panel private to this laptop
fi
browse() { if command -v xdg-open >/dev/null; then xdg-open "$1" >/dev/null 2>&1; elif [ "$(uname)" = Darwin ]; then open "$1"; fi; }
in_ros() { docker compose exec -it ros bash -c "$ROS_ENV; $*"; }
open_desktop() {
  echo "Desktop: http://localhost:6080/vnc.html?autoconnect=1&resize=scale"
  command -v open >/dev/null && open "http://localhost:6080/vnc.html?autoconnect=1&resize=scale" || true
}

case "${1:-}" in
  build)
    docker compose build ros
    docker compose --profile sim pull emulator
    ;;
  sim)
    docker compose --profile sim up -d
    echo "Waiting for the virtual controller to start..."
    for i in $(seq 1 90); do
      docker compose exec ros bash -c 'timeout 1 bash -c "</dev/tcp/emulator/12345"' 2>/dev/null && break
      sleep 1
    done
    sleep 5
    open_desktop
    # The emulator runs in its own container (host:=emulator). mode:=virtual is required:
    # with mode:=real the emulator plans motions but its actual joints never move.
    # (The "docker: command not found" lines from run_emulator at startup are harmless.)
    in_ros ros2 launch dsr_bringup2 dsr_bringup2_mujoco.launch.py \
      mode:=virtual host:=emulator port:=12345 model:=m1013 \
      gripper:=2f85 scene_path:=demo/slope_demo_scene.xml "${@:2}"
    ;;
  brick-gui)
    docker compose --profile sim up -d

    # Reset the existing simulator and virtual controller.
    docker compose exec -T ros pkill -f "ros2 launch" 2>/dev/null || true
    sleep 3
    docker compose exec -T ros pkill -f \
      "ros2_control_node|mujoco_bridge|robot_state_publisher|rviz2|spawner|io_suction_bridge|brick_pick_drop" \
      2>/dev/null || true
    docker compose restart emulator

    echo "Waiting for the virtual controller..."
    ready=false
    for i in $(seq 1 90); do
      if docker compose exec -T ros bash -c \
        'timeout 1 bash -c "</dev/tcp/emulator/12345"' 2>/dev/null; then
        ready=true
        break
      fi
      sleep 1
    done

    if [ "$ready" != true ]; then
      echo "Error: virtual controller did not start." >&2
      exit 1
    fi

    sleep 5
    in_ros "cd /ros2_ws && colcon build --symlink-install --packages-select m1013_brick"
    open_desktop
    echo "Control panel: http://localhost:8080"

    docker compose exec -it ros bash -c "$ROS_ENV;"'
      set -e
      source /ros2_ws/install/setup.bash

      python3 /ros2_ws/tools/robot_gui/robot_gui.py --bind 0.0.0.0 &
      gui_pid=$!

      cleanup() {
        kill "$gui_pid" 2>/dev/null || true
        wait "$gui_pid" 2>/dev/null || true
      }
      trap cleanup EXIT

      ros2 launch m1013_brick sim.launch.py host:=emulator "$@"
    ' _ "${@:2}"
    ;;
  demo)
    in_ros ros2 run dsr_example slope_demo
    ;;
  brick)
    docker compose --profile sim up -d
    # Stop any running simulator launch and restart the virtual controller so it starts clean.
    docker compose exec ros pkill -f "ros2 launch" 2>/dev/null || true
    sleep 3
    # Ctrl+C on a launch can leave nodes behind (e.g. mujoco_bridge); stop those too.
    docker compose exec ros pkill -f "ros2_control_node|mujoco_bridge|robot_state_publisher|rviz2|spawner|io_suction_bridge|brick_pick_drop|move_group" 2>/dev/null || true
    docker compose restart emulator
    echo "Waiting for the virtual controller to start..."
    for i in $(seq 1 90); do
      docker compose exec ros bash -c 'timeout 1 bash -c "</dev/tcp/emulator/12345"' 2>/dev/null && break
      sleep 1
    done
    sleep 5
    in_ros "cd /ros2_ws && colcon build --symlink-install --packages-select m1013_brick"
    open_desktop
    in_ros "source /ros2_ws/install/setup.bash && ros2 launch m1013_brick sim.launch.py host:=emulator ${*:2}"
    ;;
  pick)
    in_ros "source /ros2_ws/install/setup.bash && ros2 run m1013_brick brick_pick_drop.py --ros-args --params-file /ros2_ws/install/m1013_brick/share/m1013_brick/config/brick_task.yaml"
    ;;
  real)
    HOST="${2:-192.168.137.100}"
    docker compose up -d ros
    open_desktop
    echo "Connecting to the real M1013 at $HOST:12345. Keep the emergency stop within reach."
    in_ros ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py \
      mode:=real host:="$HOST" port:=12345 model:=m1013 "${@:3}"
    ;;
  status|watch)
    if ! docker compose ps --status running --services 2>/dev/null | grep -q '^ros$'; then
      echo "Simulator: NOT RUNNING. Start it with ./run.sh sim"; exit 0
    fi
    echo "Containers: $(docker compose --profile sim ps --status running --services | tr '\n' ' ')"
    docker compose --profile sim ps --status running --services | grep -q emulator \
      && echo "Last robot commands (emulator log):" \
      && docker logs --tail 400 m1013-emulator 2>&1 | grep -oE '"command":"MOVE_[A-Z]+"|STABLE region|Packet Size Error' \
         | tail -4 | sed -e 's/"command":"MOVE_/  move /' -e 's/"$//' -e 's/STABLE region/  move finished (reached target)/' -e 's/Packet Size Error/  move REJECTED by emulator/'
    flag=""; [ "$1" = watch ] && flag="--watch"
    docker compose exec $( [ "$1" = watch ] && echo -it ) ros bash -c "$ROS_ENV; python3 /ros2_ws/tools/robot_status.py $flag"
    ;;
  gui)
    # Control panel (live log + simple commands) in the browser. Works with the simulator
    # and the real robot; separate from the brick program. Optional arg: real controller IP.
    HOST="${2:-192.168.137.100}"
    # The panel needs port 8080. A container created before it was added gets recreated once
    # (this stops anything running in it, e.g. a simulator started with ./run.sh sim/brick).
    if [ -z "$COMPOSE_FILE" ] && docker compose ps --status running --services 2>/dev/null | grep -q '^ros$' \
       && ! docker compose port ros 8080 >/dev/null 2>&1; then
      echo "Adding port 8080 to the ros container (it restarts once; restart the simulator afterwards if it was running)."
    fi
    docker compose up -d ros
    echo "Control panel: http://localhost:8080   (Ctrl+C here to quit; logs go to ros2_ws/gui_logs/)"
    (sleep 3; browse "http://localhost:8080") &
    in_ros python3 /ros2_ws/tools/robot_gui/robot_gui.py --bind "$GUI_BIND" --host "$HOST" "${@:3}"
    ;;
  motion-gui)
    # [Added by Claude, 2026-11-29] Motion panel: runs brick_pattern.main() with points from the browser and
    # saves every run's log to ros2_ws/gui_logs/motion/. Connect and Start MoveIt are buttons in the page.
    # With an IP on Linux the container uses the laptop's network (docker-compose.linux.yml), needed for the
    # real robot; that recreates a container started without it (stops a driver running in it).
    docker compose up -d ros
    MBIND=0.0.0.0
    if [ "$(docker inspect -f '{{.HostConfig.NetworkMode}}' m1013-ros 2>/dev/null)" = host ]; then
      MBIND=127.0.0.1   # host network (Linux, real robot): keep the panel private to this laptop
    elif ! docker compose port ros 8081 >/dev/null 2>&1; then
      echo "Port 8081 is not open on the ros container (created before the motion panel existed)."
      echo "Run 'docker compose up -d --force-recreate ros' once (stops a driver running in it), then retry."
      exit 1
    fi
    MHOST=()
    [ -n "$2" ] && MHOST=(--host "$2")
    echo "Motion panel: http://localhost:8081   (Ctrl+C here to quit; logs go to ros2_ws/gui_logs/motion/)"
    (sleep 3; browse "http://localhost:8081") &
    in_ros python3 /ros2_ws/tools/motion_gui/motion_gui.py --bind "$MBIND" "${MHOST[@]}" "${@:3}"
    ;;
  shell)
    docker compose up -d ros
    in_ros bash
    ;;
  desktop)
    open_desktop
    ;;
  stop)
    docker compose --profile sim down
    ;;
  *)
    sed -n 2,14p "$0"
    ;;
esac
