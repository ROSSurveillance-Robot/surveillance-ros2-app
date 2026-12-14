#!/bin/bash
# Collects everything needed to find out why something does not work. It only READS, it changes nothing.
#     ~/wahab_ros_work/diagnose.sh
# It prints to the screen and also saves the same text in ~/wahab_ros_work/logs/diagnose.txt
ROOT="$HOME/wahab_ros_work"
LOG="$ROOT/logs"
mkdir -p "$LOG"
source "${ROS_SETUP:-/opt/ros/lyrical/setup.bash}" 2>/dev/null
source "$ROOT/install/setup.bash" 2>/dev/null
{
echo "=== DIAGNOSE  $(date)"
echo
echo "--- 1. Is the computer overloaded?"
uptime
free -m | head -2
ps -eo pcpu,pmem,comm --sort=-pcpu | head -8
echo
echo "--- 2. Programs that must be running (count)"
for p in "gz sim" "ruby" "ros_gz_bridge" "tb3_mpc_controller" "planner_node" "smoother_node" "rosbridge" "overview_yolo.py" "republish"; do
  printf "%-22s %s\n" "$p" "$(ps aux | grep -E "$p" | grep -v grep | grep -v diagnose | wc -l)"
done
echo
echo "--- 3. ROS nodes"
ros2 node list 2>&1 | head -20
echo
echo "--- 4. Is the simulation running, or paused?  (paused: true means it is NOT running)"
timeout 20 gz topic -e -t /world/house_world/stats -n 1 2>&1 | grep -E "paused|real_time_factor|sim_time|real_time|sec:" | head -8
echo
echo "--- 5. Do the robot's topics have a publisher, and at what rate? (10 s each)"
for t in /odom /scan /cmd_vel /robot_status /person_world /overview/annotated/compressed; do
  echo "$t:  publishers=$(ros2 topic info $t 2>/dev/null | grep -i 'Publisher count' | awk '{print $3}')"
  timeout 10 ros2 topic hz $t 2>&1 | grep -E "average rate" | tail -1
done
echo
echo "--- 6. Models in the Gazebo world"
timeout 20 gz model --list 2>/dev/null | grep -v Warning | grep -iE "turtlebot|cctv" 
echo
echo "--- 7. Leftover shared-memory files from killed programs"
ls /dev/shm 2>/dev/null | grep -c fastrtps
echo
for f in gazebo nav cctv rosbridge; do
  echo "--- 8. last lines of $LOG/$f.log"
  tail -n 14 "$LOG/$f.log" 2>/dev/null | cut -c1-220
  echo
done
echo "=== END"
} 2>&1 | tee "$LOG/diagnose.txt"
echo
echo "Saved in $LOG/diagnose.txt . Send me this whole output."
