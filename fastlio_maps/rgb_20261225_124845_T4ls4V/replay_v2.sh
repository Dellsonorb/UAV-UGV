#!/bin/bash
set -e
source ~/p450_experiment/devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:14662 ROS_IP=127.0.0.1 ROS_HOSTNAME=localhost
if timeout 3 rosnode list >/dev/null 2>&1 || pgrep -x fastlio_mapping; then exit 2; fi
mkdir replay_v2
cd replay_v2
cat > offline.launch <<'XML'
<launch>
<include file="$(find p450_experiment)/launch_mid360/mapping_mid360_verified.launch">
<arg name="start_driver" value="false"/>
</include>
<rosparam param="mapping/extrinsic_R">[0.984807753, 0.0, -0.173648178, 0.0, 1.0, 0.0, 0.173648178, 0.0, 0.984807753]</rosparam>
</launch>
XML
roslaunch -p 14662 offline.launch > launch.log 2>&1 &
l=$!
trap 'kill -INT $l 2>/dev/null || true; wait $l || true' EXIT
sleep 5
rosparam get /mapping/extrinsic_R
rosnode list
rosbag record -O output.bag /Odometry /uav1/mid360_world_point >record.log 2>&1 &
r=$!
sleep 2
rosbag play -q -r 2 ../fastlio.bag --topics /livox/imu /livox/lidar >play.log 2>&1
sleep 6
kill -INT $r
wait $r || true
rosbag info output.bag | tail -6
python3 ../rebuild_kdtree.py output.bag map --voxel 0.05 --max-range 15 --max-track-dist 12 --min-views 2 > rebuild.log
