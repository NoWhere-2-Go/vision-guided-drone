# PX4 SITL + Gazebo Harmonic + ROS 2 Jazzy (builds natively on arm64 and amd64)
FROM ros:jazzy-ros-base

ARG PX4_VERSION=v1.17.0
ARG PX4_MSGS_BRANCH=release/1.17
ARG XRCE_VERSION=v2.4.3
ARG BUILD_JOBS=2

ENV DEBIAN_FRONTEND=noninteractive RUNS_IN_DOCKER=true

# PX4 source and its dependencies (no NuttX: we only simulate).
# numpy stays on Ubuntu's 1.x: pip can't uninstall it, and cv_bridge is built against it.
RUN git clone --depth 1 --branch ${PX4_VERSION} --recurse-submodules --shallow-submodules \
      https://github.com/PX4/PX4-Autopilot.git /opt/PX4-Autopilot
RUN apt-get update && apt-get install -y sudo wget lsb-release gnupg ca-certificates \
 && echo 'numpy<2' > /tmp/pip-constraints.txt \
 && PIP_CONSTRAINT=/tmp/pip-constraints.txt bash /opt/PX4-Autopilot/Tools/setup/ubuntu.sh --no-nuttx

# ROS <-> Gazebo bridge, OpenCV bindings, virtual display + browser viewer
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz-bridge ros-jazzy-ros-gz-image ros-jazzy-cv-bridge \
      ros-jazzy-image-view python3-opencv python3-colcon-common-extensions \
      xvfb x11vnc novnc websockify openbox libgl1-mesa-dri \
 && rm -rf /var/lib/apt/lists/*

# Micro XRCE-DDS agent: connects PX4's uORB topics to ROS 2
RUN git clone --depth 1 --branch ${XRCE_VERSION} \
      https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /tmp/agent \
 && cmake -S /tmp/agent -B /tmp/agent/build \
 && cmake --build /tmp/agent/build -j${BUILD_JOBS} \
 && cmake --install /tmp/agent/build && ldconfig && rm -rf /tmp/agent

# PX4 message definitions for ROS 2
RUN git clone --depth 1 --branch ${PX4_MSGS_BRANCH} \
      https://github.com/PX4/px4_msgs.git /opt/px4_ws/src/px4_msgs \
 && . /opt/ros/jazzy/setup.sh && cd /opt/px4_ws \
 && MAKEFLAGS=-j${BUILD_JOBS} colcon build --parallel-workers 1 --cmake-args -DBUILD_TESTING=OFF \
 && rm -rf build log

# Prebuild PX4 SITL so the first run is fast (ROS deliberately not sourced here)
RUN cd /opt/PX4-Autopilot && CMAKE_BUILD_PARALLEL_LEVEL=${BUILD_JOBS} make px4_sitl_default

COPY entrypoint.sh start-sim.sh /usr/local/bin/
RUN chmod +x /usr/local/bin/entrypoint.sh /usr/local/bin/start-sim.sh \
 && printf '%s\n' 'source /opt/ros/jazzy/setup.bash' 'source /opt/px4_ws/install/setup.bash' \
    '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /root/.bashrc

ENV DISPLAY=:99 LIBGL_ALWAYS_SOFTWARE=1
WORKDIR /ws
ENTRYPOINT ["entrypoint.sh"]
CMD ["sleep", "infinity"]
