#!/usr/bin/env bash
# Run on the host: record a demo video of the planner flying the obstacle course.
#
#   ./scripts/record_demo.sh [goal_x] [goal_y] [output.mp4]
#
# Starts a fresh simulator in the container, puts Gazebo (left) and RViz (right) side by side
# on the second monitor, sends a goal, and records that monitor until the drone arrives.
# Anything else shown on that monitor during the take will be in the video.
set -euo pipefail

GOAL_X=${1:-40.0}
GOAL_Y=${2:-0.0}
root="$(cd "$(dirname "$0")/.." && pwd)"
OUT=${3:-$root/media/demo_$(date +%Y%m%d_%H%M%S).mp4}
CONTAINER=${CONTAINER:-ros-drone}
# Second monitor: 1920x1080, to the right of the laptop screen. Check with `xrandr`.
SCREEN_X=${SCREEN_X:-1920}
SCREEN_W=1920
SCREEN_H=1080
MAX_SECONDS=${MAX_SECONDS:-120}

in_container() { docker exec "$CONTAINER" bash -c "$1"; }
ros() { in_container "source /opt/ros/jazzy/setup.bash; source /opt/px4_ws/install/setup.bash; source /ws/install/setup.bash; $1"; }

echo "Stopping anything already running in $CONTAINER..."
in_container 'pkill -f "[r]os2 launch"; pkill -x rviz2; pkill -x planner_node; pkill -x mapping_node;
  pkill -f "[s]cripts/sim.sh"; pkill -f "[t]ail -f /dev/null";
  pkill -f "[p]arameter_bridge"; pkill -x px4; pkill -f "[g]z sim"; pkill -f "[M]icroXRCE"; true'
sleep 3
in_container 'pkill -9 -f "[g]z sim"; true'  # Gazebo sometimes ignores the first signal

echo "Starting the simulator..."
docker exec -d "$CONTAINER" bash -c 'source /opt/ros/jazzy/setup.bash; tail -f /dev/null | DEMO=1 /scripts/sim.sh > /tmp/demo_sim.log 2>&1'
for _ in $(seq 90); do
  in_container 'grep -qa "Startup script returned successfully" /tmp/demo_sim.log 2>/dev/null' && break
  sleep 2
done
sleep 8  # estimator settles

echo "Starting mapping, planner and RViz..."
docker exec -d "$CONTAINER" bash -c 'source /opt/ros/jazzy/setup.bash; source /opt/px4_ws/install/setup.bash; source /ws/install/setup.bash; ros2 launch planning planning.launch.py > /tmp/demo_plan.log 2>&1'
for _ in $(seq 30); do
  wmctrl -l | grep -qi rviz && wmctrl -l | grep -q 'Gazebo Sim' && break
  sleep 2
done
sleep 5

# Side by side on the second monitor.
gz=$(wmctrl -l | grep 'Gazebo Sim' | awk '{print $1}' | tail -1)
rv=$(wmctrl -l | grep -i 'rviz' | awk '{print $1}' | tail -1)
half=$((SCREEN_W / 2))
for w in $gz $rv; do wmctrl -i -r "$w" -b remove,maximized_vert,maximized_horz; done
wmctrl -i -r "$gz" -e "0,$SCREEN_X,0,$half,$SCREEN_H"
wmctrl -i -r "$rv" -e "0,$((SCREEN_X + half)),0,$half,$SCREEN_H"
wmctrl -i -a "$gz"; wmctrl -i -a "$rv"
sleep 3

mkdir -p "$(dirname "$OUT")"
echo "Recording to $OUT"
ffmpeg -loglevel error -y -f x11grab -framerate 30 -video_size "${SCREEN_W}x${SCREEN_H}" \
  -i "$DISPLAY+$SCREEN_X,0" -t "$MAX_SECONDS" -c:v libx264 -preset veryfast -crf 23 -pix_fmt yuv420p "$OUT" &
rec=$!
sleep 2

echo "Sending goal ($GOAL_X, $GOAL_Y)..."
ros "ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: map}, pose: {position: {x: $GOAL_X, y: $GOAL_Y}}}' >/dev/null"

start=$SECONDS
while kill -0 $rec 2>/dev/null; do
  if in_container 'grep -qa "Goal reached" /tmp/demo_plan.log'; then
    sleep 4  # a moment of hovering at the goal
    break
  fi
  sleep 1
done
kill -TERM $rec 2>/dev/null || true
wait $rec 2>/dev/null || true
echo "Done after $((SECONDS - start)) s: $OUT"
in_container 'grep -aE "Goal reached|replanned|No path|Lost" /tmp/demo_plan.log | tail -5' || true

# Close the simulator and its windows (KEEP_OPEN=1 to leave them up).
if [ -z "${KEEP_OPEN:-}" ]; then
  in_container 'pkill -f "[r]os2 launch"; pkill -x rviz2; pkill -f "[s]cripts/sim.sh"; pkill -f "[t]ail -f /dev/null";
    pkill -x px4; pkill -f "[g]z sim"; pkill -f "[M]icroXRCE"; sleep 3; pkill -9 -f "[g]z sim"; true'
fi
