# P450 FAST-LIO 地面采集

使用机载 `~/p450_experiment` 中已经编译的 MID360 驱动和 FAST-LIO。采集使用机载 ROS 1 Noetic，不启动飞控或路径规划功能。开始前将飞机置于地面、保持未解锁，且让 MID360 驱动由这一套 launch 启动。

## 启动和核对

在 P450 机载终端执行：

```bash
source ~/p450_experiment/devel/setup.bash
roslaunch p450_experiment mapping_mid360_verified.launch \
  start_driver:=true rviz:=false save_pcd:=false
```

启动后先静置，确认 ROS 话题有数据，里程计稳定。可在另一个终端对各话题运行 `rostopic hz`，每次按 Ctrl+C 结束检查。

| 内容 | ROS 话题 |
| --- | --- |
| MID360 原始扫描 | `/livox/lidar` |
| MID360 内置 IMU | `/livox/imu` |
| FAST-LIO 配准点云 | `/uav1/mid360_world_point` |
| FAST-LIO 里程计 | `/Odometry` |

## 保存一轮测试数据

机载另一个终端执行：

```bash
source ~/p450_experiment/devel/setup.bash
run=$(mktemp -d "$HOME/UAV-UGV/fastlio_maps/run_$(date +%Y%m%d_%H%M%S)_XXXXXX")
rosbag record --duration=60 -O "$run/fastlio.bag" \
  /livox/lidar /livox/imu /uav1/mid360_world_point /Odometry /tf /tf_static
rosbag info "$run/fastlio.bag"
```

第一轮可用机载 RViz 显示 PointCloud2，话题选 `/uav1/mid360_world_point`，固定坐标系选 `camera_init`。录包结束后，在启动 launch 的终端按 Ctrl+C 停止节点。默认 PCD 保存保持关闭，避免使用原项目的固定 `scans.pcd` 路径。

`camera_init` 是 FAST-LIO 原生初始化坐标系。本轮先保留它和原始轨迹，待核对机头、雷达安装方向和起始地面原点后，再计算 `camera_init` 到 `site` 的变换。
