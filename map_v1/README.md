# P450 离线建图 V1

采集仍使用 bash capture_rgb_lio.sh。结束并确认 fastlio.bag 保存后，在 ~/UAV-UGV 中执行以下命令，把 RUN 改为本次目录名。

    RUN=rgb_20261225_124845_T4ls4V
    bash rebuild_map_v1.sh "$RUN"

参数见 map_v1/parameters.json。每次新建 fastlio_maps/$RUN/v1_*，保留原始 camera_init 点云、轨迹、参数及报告。只对原基准样本且原图哈希一致时自动执行九截面校正。

新录包先在原图选取同一已知水平直线上相距较远的两个地面点。替换下方输出目录名及六个坐标（米），复用已有点云完成纵向校正。

    bash rebuild_map_v1.sh "$RUN" --reuse v1_实际目录名 --level X1 Y1 Z1 X2 Y2 Z2

新目录 level 中的 map_level.pcd、trajectory_level.csv 和 transform.json 配套使用。两点只约束沿线倾角，优先使用平坦区域多点平均后的端点，另选水平点检查。不要在坡道取点。基准 2.2417° 不作为安装角。此脚本不修改雷达配置或实时定位。
