#!/bin/bash
set -e
source ~/p450_experiment/devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:14582 ROS_IP=127.0.0.1
unset ROS_HOSTNAME
if (( $# > 1 )) || { (( $# == 1 )) && [[ ! $1 =~ ^[1-9][0-9]*$ ]]; }; then
  echo "Usage: bash capture_rgb_lio.sh [positive_integer_seconds]" >&2
  exit 2
fi
options=()
if (( $# )); then options+=(--duration="$1"); fi
if timeout 3 rosnode list >/dev/null 2>&1 || fuser /dev/video* 2>/dev/null || pgrep -f '^/.*(fastlio_mapping|livox_ros_driver2_node)' ; then echo busy; exit 1; fi
dir=$(mktemp -d "$HOME/UAV-UGV/fastlio_maps/rgb_$(date +%Y%m%d_%H%M%S)_XXXXXX")
cd "$dir"
pwd
cat > capture.launch <<'XML'
<launch>
<include file="$(find p450_experiment)/launch_mid360/mapping_mid360_verified.launch"/>
<include file="$(find realsense2_camera)/launch/rs_camera.launch">
<arg name="enable_depth" value="false"/>
<arg name="color_width" value="640"/>
<arg name="color_height" value="480"/>
<arg name="color_fps" value="15"/>
</include>
</launch>
XML
roslaunch -p 14582 capture.launch >launch.log 2>&1 &
pid=$!
trap 'kill -INT "$pid" 2>/dev/null || true; wait "$pid" || true' EXIT
sleep 9
topics="/livox/lidar /livox/imu /uav1/mid360_world_point /Odometry /camera/color/image_raw /camera/color/camera_info"
for topic in $topics; do
 echo "$topic"
 timeout 7 rostopic echo -n 1 "$topic/header" >/dev/null || { tail -25 launch.log; exit 1; }
done
trap 'echo "Stopping recording..."' INT
echo "RECORDING (${1:-continuous}) - Ctrl+C to finish"
status=0
rosbag record "${options[@]}" -O fastlio.bag $topics /tf /tf_static >record.log 2>&1 || status=$?
trap - INT
if [[ ! -s fastlio.bag || -e fastlio.bag.active ]] || (( status != 0 && status != 130 )); then
  echo "Check recording in $dir" >&2
  tail -20 record.log >&2
  exit 1
fi
rosbag info fastlio.bag
echo "Saved $dir/fastlio.bag"
