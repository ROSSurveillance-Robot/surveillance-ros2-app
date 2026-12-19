#!/bin/bash
# Stops EVERYTHING of the project: Gazebo, ROS nodes, the controller, the planner, the cameras.
# Safe to run any time:   ~/wahab_ros_work/stop_all.sh
PATTERN="gz sim|gz-sim|ruby|ros2|ros_gz|rosbridge|rosapi|yolo_node|overview_yolo|parameter_bridge|tb3_mpc_controller|planner_node|smoother_node|republish"
pkill -9 -f "$PATTERN" 2>/dev/null
sleep 3
LEFT=$(ps aux | grep -E "$PATTERN" | grep -v grep | grep -v stop_all | wc -l)
if [ "$LEFT" -eq 0 ]; then
  [ "$1" = "quiet" ] || echo "Everything is stopped."
else
  pkill -9 -f "$PATTERN" 2>/dev/null
  sleep 3
  LEFT=$(ps aux | grep -E "$PATTERN" | grep -v grep | grep -v stop_all | wc -l)
  [ "$LEFT" -eq 0 ] && { [ "$1" = "quiet" ] || echo "Everything is stopped."; } || echo "WARNING: $LEFT process(es) still running. Run this script once more."
fi
