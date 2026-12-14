#!/bin/bash
# Adds the CCTV camera(s) to the RUNNING Gazebo world, bridges them to ROS and starts the AI people
# detection on them. The world file is not changed. start_all.sh runs this for you; to run it by
# hand (once, after Gazebo is open, in a terminal where ROS is sourced):
#
#     ~/wahab_ros_work/start_surveillance_cam.sh                    (west-wall camera: the default)
#     CAMERA_VIEW=overhead ~/wahab_ros_work/start_surveillance_cam.sh
#     CAMERA_VIEW=both     ~/wahab_ros_work/start_surveillance_cam.sh
#
# west     : on the west wall, 2.4 m up, looking east. This is the camera that was tested in Gazebo.
#            It sees about 74% of the floor, and all of the places the people in your world move.
# overhead : 8 m up, 5 m outside the south wall, looking north and down. Sees about 89% of the floor.
#            NEW and not yet tested in Gazebo: after starting it, run check_system.sh to verify it.
# both     : west + overhead together, about 97% of the floor (the dashboard shows a 2x2 grid).

VIEW="${CAMERA_VIEW:-west}"
RATE="${CAM_RATE:-5}"                       # frames per simulation second per camera (lower = lighter on Gazebo)

case "$VIEW" in
  overhead) NAMES=("CAM-1 OVERHEAD");               POSES=("0 -5 8 0 1.012 1.571");                        FOVS=(1.1);      WS=(960);     HS=(720) ;;
  both)     NAMES=("CAM-1 WEST WALL" "CAM-2 OVERHEAD"); POSES=("-4.85 0.0 2.4 0 0.32 0" "0 -5 8 0 1.012 1.571"); FOVS=(1.45 1.1); WS=(640 960); HS=(480 720) ;;
  *)        NAMES=("CAM-1 WEST WALL");              POSES=("-4.85 0.0 2.4 0 0.32 0");                      FOVS=(1.45);     WS=(640);     HS=(480) ;;
esac
COUNT=${#NAMES[@]}
echo "Camera view: $VIEW ($COUNT camera(s))"

# remember the layout for the detection node
{
  echo '{"cams":['
  for ((i=0; i<COUNT; i++)); do
    n=$((i+1)); sep=","; [ $n -eq $COUNT ] && sep=""
    p=(${POSES[$i]})
    echo "  {\"name\":\"${NAMES[$i]}\",\"topic\":\"/overview/cam${n}/image\",\"pose\":[${p[0]},${p[1]},${p[2]},${p[3]},${p[4]},${p[5]}],\"fov\":${FOVS[$i]}}${sep}"
  done
  echo ']}'
} > /tmp/surveillance_cams.json

BRIDGE_ARGS=""
for ((i=0; i<COUNT; i++)); do
  n=$((i+1))
  cat > /tmp/cctv_cam${n}.sdf << SDF
<?xml version="1.0"?>
<sdf version="1.8">
  <model name="cctv_cam${n}">
    <static>true</static>
    <pose>${POSES[$i]}</pose>
    <link name="link">
      <sensor name="cctv_camera${n}" type="camera">
        <always_on>1</always_on>
        <update_rate>${RATE}</update_rate>
        <topic>overview/cam${n}/image</topic>
        <camera>
          <horizontal_fov>${FOVS[$i]}</horizontal_fov>
          <image><width>${WS[$i]}</width><height>${HS[$i]}</height><format>R8G8B8</format></image>
          <clip><near>0.1</near><far>40</far></clip>
        </camera>
      </sensor>
    </link>
  </model>
</sdf>
SDF
  echo "Adding ${NAMES[$i]} ..."
  gz service -s /world/house_world/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 60000 --req "sdf_filename: \"/tmp/cctv_cam${n}.sdf\""
  BRIDGE_ARGS="$BRIDGE_ARGS /overview/cam${n}/image@sensor_msgs/msg/Image[gz.msgs.Image"
done

sleep 2
ros2 run ros_gz_bridge parameter_bridge $BRIDGE_ARGS &
sleep 2

W=$(find ~ -name yolov8n.pt 2>/dev/null | head -1)
export YOLO_WEIGHTS="${W:-yolov8n.pt}"
python3 ~/wahab_ros_work/overview_yolo.py &
