#!/bin/bash
# Adds a person who RUNS (about 3 m/s) to your house world, so you can see "Running" detected.
#   ~/wahab_ros_work/add_runner.sh           add the runner
#   ~/wahab_ros_work/add_runner.sh remove    take the runner out again (restores your original world)
# The runner uses the same walking animation as your other people, just much faster, so the legs
# look like fast walking; the detection judges by how fast the person moves across the floor.
# After running this, start everything again with ~/wahab_ros_work/start_all.sh
WORLD="$HOME/wahab_ros_work/src/custom_navigation/worlds/house.sdf"
if [ ! -f "$WORLD" ]; then echo "Cannot find $WORLD"; exit 1; fi

if [ "$1" = "remove" ]; then
  if [ -f "$WORLD.bak" ]; then cp "$WORLD.bak" "$WORLD" && echo "Original world restored."; else echo "No backup found, nothing to restore."; fi
else
  python3 - "$WORLD" << 'PY'
import re, sys, shutil
p = sys.argv[1]
s = open(p).read()
if 'person_run_1' in s:
    print('The runner is already in the world.')
    sys.exit(0)
m = re.search(r'<actor name="person_walk_1">.*?</actor>', s, re.S)
if not m:
    print('Could not find person_walk_1 in the world file, so nothing was changed.')
    sys.exit(1)
block = m.group(0)
skin = re.search(r'<skin>\s*<filename>(.*?)</filename>', block, re.S).group(1)
anim = re.search(r'<animation name="walk">\s*<filename>(.*?)</filename>', block, re.S).group(1)
runner = f'''    <actor name="person_run_1">
      <skin>
        <filename>{skin}</filename>
        <scale>1.0</scale>
      </skin>
      <animation name="walk">
        <filename>{anim}</filename>
        <interpolate_x>true</interpolate_x>
      </animation>
      <script>
        <loop>true</loop>
        <auto_start>true</auto_start>
        <trajectory id="0" type="walking">
          <waypoint><time>0</time><pose>-2.8 -1.3 1.0 0 0 0</pose></waypoint>
          <waypoint><time>1.6</time><pose>2.0 -1.3 1.0 0 0 0</pose></waypoint>
          <waypoint><time>1.9</time><pose>2.0 -1.3 1.0 0 0 3.14159</pose></waypoint>
          <waypoint><time>3.5</time><pose>-2.8 -1.3 1.0 0 0 3.14159</pose></waypoint>
          <waypoint><time>3.8</time><pose>-2.8 -1.3 1.0 0 0 0</pose></waypoint>
        </trajectory>
      </script>
    </actor>
'''
i = s.rindex('</world>')
shutil.copy(p, p + '.bak')
open(p, 'w').write(s[:i] + runner + '\n  ' + s[i:])
print('Runner added (backup of your world saved as house.sdf.bak).')
PY
  [ $? -eq 0 ] || exit 1
fi
cd "$HOME/wahab_ros_work" && source /opt/ros/lyrical/setup.bash && colcon build --packages-select custom_navigation 2>&1 | tail -3
echo "Done. Now run: ~/wahab_ros_work/start_all.sh"
