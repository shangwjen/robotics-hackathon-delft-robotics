# ROS 2 Jazzy + Doosan doosan-robot2 + MuJoCo, with a browser desktop (noVNC).
# Builds natively for Apple Silicon (linux/arm64); also works on Intel (amd64).
FROM ros:jazzy-ros-base

ARG DEBIAN_FRONTEND=noninteractive
# Doosan controller software major version: 2 for v2.x controllers, 3 for v3.x.
ARG DRCF_VER=2
# Pinned commit of https://github.com/doosan-robotics/doosan-robot2 (jazzy branch, 2026-11-17)
ARG DSR_COMMIT=243af5d1a071f030818bbcd6e9e5ee23d9edacae

# --- ROS packages Doosan needs (from their README), plus MuJoCo and MoveIt 2 ---
RUN apt-get update && apt-get install -y --no-install-recommends \
      git wget python3-colcon-common-extensions python3-rosdep \
      libpoco-dev libyaml-cpp-dev \
      ros-jazzy-control-msgs ros-jazzy-realtime-tools ros-jazzy-xacro \
      ros-jazzy-joint-state-publisher-gui ros-jazzy-ros2-control \
      ros-jazzy-ros2-controllers ros-jazzy-moveit-msgs \
      ros-jazzy-moveit-configs-utils ros-jazzy-moveit-ros-move-group \
      ros-jazzy-moveit ros-jazzy-example-interfaces ros-jazzy-rviz2 \
      ros-jazzy-backward-ros ros-jazzy-kdl-parser \
      ros-jazzy-mujoco-ros2-control \
    && rm -rf /var/lib/apt/lists/*

# --- Browser desktop: VNC server + noVNC + lightweight window manager, software OpenGL ---
RUN apt-get update && apt-get install -y --no-install-recommends \
      tigervnc-standalone-server novnc websockify fluxbox xterm dbus-x11 \
      mesa-utils libgl1-mesa-dri libglx-mesa0 libglfw3 x11-utils \
    && rm -rf /var/lib/apt/lists/*

# --- Doosan workspace (baked into the image) ---
WORKDIR /opt/dsr_ws/src
RUN git clone -b jazzy https://github.com/doosan-robotics/doosan-robot2.git \
    && cd doosan-robot2 && git checkout ${DSR_COMMIT} \
    # Packages we don't need: Gazebo, tests, mobile base, vision/realtime examples
    && touch dsr_gazebo2/COLCON_IGNORE dsr_tests/COLCON_IGNORE dsr_mobile_wbc2/COLCON_IGNORE \
             dsr_example2/dsr_visualservoing/COLCON_IGNORE dsr_example2/dsr_realtime_control/COLCON_IGNORE

WORKDIR /opt/dsr_ws
RUN apt-get update && (rosdep init 2>/dev/null || true) && rosdep update --rosdistro jazzy \
    && rosdep install -r -y --from-paths src --ignore-src --rosdistro jazzy \
         --skip-keys "ros_gz gz_ros2_control" \
    && rm -rf /var/lib/apt/lists/*
RUN . /opt/ros/jazzy/setup.sh \
    && colcon build --cmake-args -DDRCF_VER=${DRCF_VER} -DCMAKE_BUILD_TYPE=Release \
    && rm -rf build log

# --- Environment ---
ENV DISPLAY=:1 \
    LIBGL_ALWAYS_SOFTWARE=1 \
    MESA_GL_VERSION_OVERRIDE=4.5 \
    ROS_DOMAIN_ID=0
RUN printf '%s\n' \
      'source /opt/ros/jazzy/setup.bash' \
      'source /opt/dsr_ws/install/setup.bash' \
      '[ -f /ros2_ws/install/setup.bash ] && source /ros2_ws/install/setup.bash' \
      >> /root/.bashrc

COPY start-desktop.sh /usr/local/bin/start-desktop.sh
RUN chmod +x /usr/local/bin/start-desktop.sh
WORKDIR /ros2_ws
ENTRYPOINT ["/usr/local/bin/start-desktop.sh"]
CMD ["sleep", "infinity"]
