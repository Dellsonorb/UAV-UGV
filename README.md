# UAV-UGV

P450 采集、FAST-LIO 地图重建及 UAV 与 UGV 通信的私有协作仓库。

## 协作方式

请在各自的独立工作副本中创建分支，通过 Pull Request 合并。保留 P450 上的原始毕业设计目录，不要在该目录执行 Git 操作，也不要将仓库同步回该目录。

## 文件导航

- [process.txt](process.txt) 和 [capture_rgb_lio.sh](capture_rgb_lio.sh) 记录采集流程。
- [fastlio_maps](fastlio_maps/) 内保留原目录层级中的脚本和 ROS 启动配置。
- [map_v1](map_v1/) 包含重建、校正流程和参数。
- [uav_ugv_link.py](uav_ugv_link.py) 实现目标发送和确认。

部分原脚本和原说明直接引用机载目录、设备环境或网络地址。执行前请检查输入输出路径、ROS 工作空间和通信目标，避免写入机载原目录。仓库不包含原始传感器录包、图像、点云、轨迹及运行结果，完整回放需要另行准备相应数据。
