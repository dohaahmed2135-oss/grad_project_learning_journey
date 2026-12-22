#!/bin/bash
# Saves the map and the SLAM pose graph every N seconds while mapping
DIR=$HOME/ros2_ws/src/sam_bot_description/maps/autosave
INTERVAL=${1:-120}
source /opt/ros/jazzy/setup.bash
source $HOME/ros2_ws/install/setup.bash
while true; do
  sleep "$INTERVAL"
  TS=$(date +%H%M%S)
  ros2 run nav2_map_server map_saver_cli -f "$DIR/map_$TS" \
    --ros-args -p use_sim_time:=true >/dev/null 2>&1
  ros2 service call /slam_toolbox/serialize_map \
    slam_toolbox/srv/SerializePoseGraph "{filename: '$DIR/session_$TS'}" >/dev/null 2>&1
  echo "saved $TS"
  # keep only the 5 newest saves of each kind
  ls -t "$DIR"/map_*.yaml 2>/dev/null | tail -n +6 | while read f; do rm -f "${f%.yaml}".*; done
  ls -t "$DIR"/session_*.posegraph 2>/dev/null | tail -n +6 | while read f; do rm -f "${f%.posegraph}".*; done
done
