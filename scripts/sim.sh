#!/usr/bin/env bash
# Run inside the container: the PX4 <-> ROS 2 agent, then PX4 SITL with Gazebo.
# Usage: /scripts/sim.sh            (opens the Gazebo window)
#        HEADLESS=1 /scripts/sim.sh (no window)
#        WORLD=default /scripts/sim.sh (empty world)
#        MODEL=x500 /scripts/sim.sh    (no depth camera)
set -euo pipefail

# PX4 uses the system Gazebo. Drop ROS's environment, which points at ROS's own Gazebo libraries.
unset LD_LIBRARY_PATH GZ_CONFIG_PATH GZ_SIM_RESOURCE_PATH GZ_SIM_SYSTEM_PLUGIN_PATH \
      AMENT_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
# ...and remove ROS from PATH, or its `gz` command shadows the system one.
PATH=$(echo "$PATH" | tr ':' '\n' | grep -v '^/opt/ros/' | paste -sd:)
export PATH

LD_LIBRARY_PATH=/opt/xrce/lib /opt/xrce/bin/MicroXRCEAgent udp4 -p 8888 >/tmp/agent.log 2>&1 &
agent=$!
trap 'kill $agent 2>/dev/null || true' EXIT

cd /opt/PX4-Autopilot
# World: the obstacle course by default, or WORLD=default for the empty one.
world=${WORLD:-course}
if [ -f "/ws/worlds/$world.sdf" ]; then
  cp "/ws/worlds/$world.sdf" Tools/simulation/gz/worlds/
fi
export PX4_GZ_WORLD=$world
# DEMO=1: a Gazebo window with only the 3D view, for recordings.
if [ -n "${DEMO:-}" ]; then
  mkdir -p ~/.gz/sim/8 && cp /scripts/gazebo_demo_gui.config ~/.gz/sim/8/gui.config
else
  rm -f ~/.gz/sim/8/gui.config  # Gazebo recreates its default layout
fi
# Chase camera: behind and slightly above the drone.
export PX4_GZ_FOLLOW_OFFSET_X=-4.0 PX4_GZ_FOLLOW_OFFSET_Y=0.0 PX4_GZ_FOLLOW_OFFSET_Z=1.5

# SIMULATION ONLY: allow arming with no ground control station connected. This turns off
# the data-link-loss failsafe, so never copy it to a real drone.
PX4_PARAM_NAV_DLL_ACT=0 make px4_sitl "gz_${MODEL:-x500_depth}"
