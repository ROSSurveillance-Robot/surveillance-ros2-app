#!/bin/bash
# Starts the robot side IN STAGES so the PC is never overloaded:
#   ~/wahab_ros_work/start_all.sh
# Options (put in front of the command):
#   HEADLESS=1      run Gazebo without its window (much lighter on the CPU)
#   CAMERA_VIEW=west|overhead|both     (default west)
#   CAM_RATE=3      camera frames per second (default 5; lower = lighter)
# Logs: ~/wahab_ros_work/logs/
ROOT="$HOME/wahab_ros_work"
LOG="$ROOT/logs"
ROS_SETUP="${ROS_SETUP:-/opt/ros/lyrical/setup.bash}"
mkdir -p "$LOG"

rtf() { timeout 20 gz topic -e -t /world/house_world/stats -n 1 2>/dev/null | grep real_time_factor | awk '{print $2}' | head -1; }

echo "[1/7] Stopping anything left over ..."
"$ROOT/stop_all.sh" quiet
rm -f /dev/shm/fastrtps* 2>/dev/null

source "$ROS_SETUP"
source "$ROOT/install/setup.bash"
export DISPLAY=:0 TURTLEBOT3_MODEL=waffle LIBGL_ALWAYS_SOFTWARE=1 MESA_GL_VERSION_OVERRIDE=3.3
export GZ_SIM_RESOURCE_PATH="$GZ_SIM_RESOURCE_PATH:$(ros2 pkg prefix turtlebot3_gazebo)/share/turtlebot3_gazebo/models"

HL="false"; [ "${HEADLESS:-0}" = "1" ] && HL="true"
echo "[2/7] Opening Gazebo alone (headless=$HL) ..."
nohup ros2 launch custom_navigation house_world.launch.py headless:=$HL > "$LOG/gazebo.log" 2>&1 &
READY=0
for i in $(seq 1 90); do
  if timeout 6 gz topic -e -t /world/house_world/stats -n 1 > /dev/null 2>&1; then READY=1; break; fi
  sleep 2
done
if [ "$READY" -eq 0 ]; then echo "Gazebo did not answer after 3 minutes. Look at $LOG/gazebo.log"; exit 1; fi

echo "[3/7] Waiting for the robot to publish /odom (Gazebo speed: $(rtf)) ..."
GOT=0
for i in $(seq 1 12); do
  if timeout 20 ros2 topic echo --once /odom > /dev/null 2>&1; then GOT=1; break; fi
done
if [ "$GOT" -eq 0 ]; then echo "No /odom after 4 minutes. Run: $ROOT/diagnose.sh"; exit 1; fi

echo "[4/7] Starting image converter and rosbridge ..."
nohup ros2 run image_transport republish raw compressed --ros-args -r in:=/camera/image_raw -r out/compressed:=/camera/image_raw/compressed > "$LOG/republish.log" 2>&1 &
sleep 5
nohup ros2 launch rosbridge_server rosbridge_websocket_launch.xml > "$LOG/rosbridge.log" 2>&1 &
sleep 8

echo "[5/7] Starting the robot controller and planner ..."
nohup ros2 launch custom_navigation custom_nav.launch.py > "$LOG/nav.log" 2>&1 &
FC=0
for i in $(seq 1 60); do
  if grep -q "Frame check" "$LOG/nav.log" 2>/dev/null; then FC=1; break; fi
  sleep 3
done
if [ "$FC" -eq 1 ]; then echo "      controller is receiving data."; else echo "      WARNING: no 'Frame check' yet in nav.log; continuing."; fi
echo "      Gazebo speed now: $(rtf)"

echo "[6/7] Adding the surveillance camera and AI detection last (CAMERA_VIEW=${CAMERA_VIEW:-west}) ..."
CAMERA_VIEW="${CAMERA_VIEW:-west}" CAM_RATE="${CAM_RATE:-5}" nohup "$ROOT/start_surveillance_cam.sh" > "$LOG/cctv.log" 2>&1 &
sleep 40
echo "      Gazebo speed now: $(rtf)"

if command -v powershell.exe > /dev/null 2>&1; then
  powershell.exe -NoProfile -Command "Add-Type -AssemblyName System.Speech; (New-Object System.Speech.Synthesis.SpeechSynthesizer).Speak('Surveillance system is ready.')" > /dev/null 2>&1 &
fi

echo "[7/7] Self-check (takes a few minutes) ..."
CHECK_TIMEOUT="${CHECK_TIMEOUT:-90}" "$ROOT/check_system.sh"
echo
echo "Watch the robot:   tail -f $LOG/nav.log"
echo "Watch detection:   tail -f $LOG/cctv.log"
echo "Stop everything:   $ROOT/stop_all.sh"
