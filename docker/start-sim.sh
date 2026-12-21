#!/bin/bash
# Usage: start-sim.sh [world]     GUI=1 start-sim.sh   to also open the Gazebo window
# Shells here load ROS, whose own `gz` tool has no `sim` command. Run the simulator
# with the system Gazebo instead by dropping the ROS entries (this script only).
strip_ros() { echo "$1" | tr ':' '\n' | grep -v '^/opt/ros/' | paste -sd: -; }
export PATH="$(strip_ros "$PATH")" LD_LIBRARY_PATH="$(strip_ros "$LD_LIBRARY_PATH")"
unset GZ_CONFIG_PATH

export PX4_GZ_WORLD="${1:-aruco}"
[ "${GUI:-0}" = "1" ] || export HEADLESS=1
# No ground station in this setup, so don't require one to arm (simulator only).
# A .post file runs after the airframe's defaults, which would otherwise win.
echo 'param set NAV_DLL_ACT 0' \
  > /opt/PX4-Autopilot/build/px4_sitl_default/etc/init.d-posix/airframes/4014_gz_x500_mono_cam_down.post
# The stock camera (1280x960 at 30 Hz) drops the simulation to ~0.07x real time
# without a GPU. Override with CAM_WIDTH, CAM_HEIGHT, CAM_RATE.
CAM_MODEL=/opt/PX4-Autopilot/Tools/simulation/gz/models/mono_cam/model.sdf
sed -i -E \
  -e "s|<width>[0-9]+</width>|<width>${CAM_WIDTH:-640}</width>|" \
  -e "s|<height>[0-9]+</height>|<height>${CAM_HEIGHT:-480}</height>|" \
  -e "s|<update_rate>[0-9]+</update_rate>|<update_rate>${CAM_RATE:-20}</update_rate>|" \
  "$CAM_MODEL"

cd /opt/PX4-Autopilot && exec make px4_sitl gz_x500_mono_cam_down
