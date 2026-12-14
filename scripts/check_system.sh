#!/bin/bash
# Self-test of the whole robot side. start_all.sh runs it for you; run it again any time:
#     ~/wahab_ros_work/check_system.sh
# It prints [ OK ] / [WARN] / [FAIL] for every part, and tells you what to do about problems.
ROOT="$HOME/wahab_ros_work"
LOG="$ROOT/logs"
T="${CHECK_TIMEOUT:-45}"          # seconds to wait for each topic (the simulation is slow)
source "${ROS_SETUP:-/opt/ros/lyrical/setup.bash}" 2>/dev/null
source "$ROOT/install/setup.bash" 2>/dev/null
PASS=0; FAIL=0; WARN=0
ok()   { echo "  [ OK ]  $1"; PASS=$((PASS+1)); }
bad()  { echo "  [FAIL]  $1"; FAIL=$((FAIL+1)); }
warn() { echo "  [WARN]  $1"; WARN=$((WARN+1)); }

echo "1. Programs (each must run exactly once)"
NODES=$(ros2 node list 2>/dev/null)
for n in smart_path_controller overview_yolo rosbridge_websocket ia_star_planner path_smoother; do
  c=$(echo "$NODES" | grep -c "^/$n$")
  if [ "$c" -eq 1 ]; then ok "/$n"
  elif [ "$c" -eq 0 ]; then bad "/$n is not running (look in $LOG/)"
  else bad "/$n is running $c times: run stop_all.sh, then start_all.sh"; fi
done

echo "2. Data is flowing (waiting up to ${T}s for each)"
for t in /odom /scan /camera/image_raw/compressed /overview/annotated/compressed /surveillance_camera/image_raw/compressed /person_world /robot_status; do
  if timeout "$T" ros2 topic echo --once "$t" > /dev/null 2>&1; then ok "$t"; else bad "$t has no data"; fi
done

echo "3. People seen by the surveillance camera"
RAW=""
for i in 1 2 3 4 5 6 7 8; do
  RAW=$(timeout "$T" ros2 topic echo --once --field data /person_world 2>/dev/null)
  echo "$RAW" | grep -q '"id"' && break
done
while IFS= read -r line; do
  case "$line" in
    "OK "*)   ok "${line#OK }" ;;
    "WARN "*) warn "${line#WARN }" ;;
    "FAIL "*) bad "${line#FAIL }" ;;
  esac
done < <(RAW="$RAW" python3 - << 'PY'
import os, re, json, math
raw = os.environ.get('RAW', '')
m = re.search(r'\{.*\}', raw, re.S)
if not m:
    print("FAIL no position data received from the surveillance camera"); raise SystemExit
txt = m.group(0)
try:
    d = json.loads(txt)
except Exception:
    try:
        d = json.loads(txt.replace('\\"', '"'))
    except Exception:
        print("FAIL could not read the /person_world message"); raise SystemExit
people = d.get('people', [])
if not people:
    print("WARN nobody is visible to the camera right now (wait a few seconds and run this again; people can also be in a hidden area)"); raise SystemExit
print("OK %d person(s) tracked: %s" % (len(people), ", ".join("#%s %s at (%.1f,%.1f)" % (p['id'], p['act'], p['x'], p['y']) for p in people)))
if any(abs(p['x']) > 5.2 or abs(p['y']) > 4.2 for p in people):
    print("FAIL a person is reported outside the house: the camera position is probably wrong. Restart with: CAMERA_VIEW=west ~/wahab_ros_work/start_all.sh")
near = [p for p in people if math.hypot(p['x'] - 0.6, p['y'] - 1.4) < 1.0]
if near:
    print("OK camera position check: the standing person is reported at (%.2f,%.2f); the world file puts them at (0.60,1.40)" % (near[0]['x'], near[0]['y']))
else:
    print("WARN the standing person of the world (0.6, 1.4) is not among the tracked people. If people look wrongly placed, restart with: CAMERA_VIEW=west ~/wahab_ros_work/start_all.sh")
PY
)

echo "4. Dashboard connections"
if (exec 3<>/dev/tcp/127.0.0.1/9090) 2>/dev/null; then ok "rosbridge accepts connections on port 9090"; else bad "rosbridge is not listening on port 9090"; fi
WIN=$(ip route show 2>/dev/null | awk '/default/ {print $3}')
if [ -n "$WIN" ] && (exec 3<>/dev/tcp/"$WIN"/8000) 2>/dev/null; then ok "database backend reachable at $WIN:8000"
else warn "database backend (port 8000) not reachable: start the dashboard on Windows. The robot works without it, but nothing is logged."; fi

echo "5. Robot controller and voice"
FC=$(grep -h "Frame check" "$LOG/nav.log" 2>/dev/null | tail -1 | sed 's/.*Frame check: //' | cut -c1-150)
if [ -n "$FC" ]; then ok "frame check: $FC"; else warn "no 'Frame check' line yet in $LOG/nav.log (the controller may still be starting)"; fi
if command -v powershell.exe > /dev/null 2>&1; then ok "voice: the Windows voice is available"
elif command -v espeak-ng > /dev/null 2>&1; then ok "voice: espeak-ng is available"
else warn "no voice engine found (the robot still works, it just does not speak)"; fi

echo
if [ "$FAIL" -eq 0 ]; then
  echo "RESULT: ALL GOOD ($PASS checks passed, $WARN warning(s))."
else
  echo "RESULT: $FAIL problem(s), $PASS ok, $WARN warning(s). Fix the [FAIL] lines above. If unsure: ~/wahab_ros_work/stop_all.sh then ~/wahab_ros_work/start_all.sh"
fi
