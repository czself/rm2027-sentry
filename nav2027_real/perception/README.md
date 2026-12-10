# nav2027_real / perception

真机倒装云台 Mid-360 的走廊感知与定位链路。目录内文件：

| 文件 | 作用 |
| --- | --- |
| `point_lio_mid360_real.yaml` | Point-LIO 真机参数（`pcd_save_en=false`、`tf_send_en=false`、体坐标系去畸变点云输出） |
| `odom_base_bridge.py` | LIO 3D 位姿 -> 2D `odom->base_link`、`/odometry`、`base_link->body` 动态 TF |
| `amcl_corridor_real.yaml` | AMCL 走廊定位配置（`nav2_amcl::OmniMotionModel`、`/scan`） |
| `slam_corridor_real.yaml` | slam_toolbox 走廊建图配置 |
| `real_localization.launch.py` | 传感器 + Point-LIO + 桥接 + 静态 TF + 扫描 + map_server + AMCL |
| `real_mapping.launch.py` | 同一传感前端 + slam_toolbox |

## 运行前提

```bash
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash
```

`nav2_amcl`、`nav2_lifecycle_manager` 不在本机 `/opt/ros/humble`，而在
`~/nav2027-native-20261201/deps/opt/ros/humble`；两个 launch 会自动把该
overlay、`~/livox_ws/install/{livox_ros_driver2,point_lio}` 追加到
`AMENT_PREFIX_PATH` / `LD_LIBRARY_PATH` / `PYTHONPATH`，并强制
`ROS_DOMAIN_ID=0`。

如果 launch 启动时报 `nav2_amcl` / `nav2_lifecycle_manager` 找不到，先在
当前 shell 手动补：

```bash
export AMENT_PREFIX_PATH=$HOME/nav2027-native-20261201/deps/opt/ros/humble:$AMENT_PREFIX_PATH
export LD_LIBRARY_PATH=$HOME/nav2027-native-20261201/deps/opt/ros/humble/lib:$HOME/nav2027-native-20261201/deps/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH
```

启动定位：

```bash
ros2 launch ~/nav2027_real/perception/real_localization.launch.py \
  map:=$HOME/livox_ws/maps/sentry_scan_20261123_2218.yaml \
  sensor_z:=<实测雷达离地高度> \
  sensor_yaw:=<实测雷达相对云台前向偏角>
```

启动建图：

```bash
ros2 launch ~/nav2027_real/perception/real_mapping.launch.py \
  sensor_z:=<实测雷达离地高度> \
  sensor_yaw:=<实测雷达相对云台前向偏角>
```

## TF / 话题流

```text
map --(AMCL / slam_toolbox)--> odom
odom --(odom_base_bridge, 2D)--> base_link
base_link --(静态, roll=pi)--> front_mid360
base_link --(动态残差)--> body

/livox/lidar + /livox/imu
  -> point_lio
     -> /aft_mapped_to_init (camera_init -> body)
     -> /cloud_registered_body (frame body, C++ 去畸变)
/aft_mapped_to_init
  -> odom_base_bridge -> /odometry (odom -> base_link), TF odom->base_link, TF base_link->body
/cloud_registered_body
  -> pointcloud_to_laserscan (target_frame=base_link) -> /scan
/scan -> AMCL (MAP 模式) 或 slam_toolbox (建图模式)
```

`cloud_registered_body` 是 Point-LIO 的 C++ 去畸变当前帧，配合
`base_link->body` TF 可直接喂 `pointcloud_to_laserscan`，不需要
`custom_to_pc.py` 式的 Python 逐点循环。

## 倒装配置结论

- 倒装姿态放在 `base_link -> front_mid360` 静态 TF（默认 `roll=pi`），
  **不要**写进 Point-LIO 的 `extrinsic_R`；`extrinsic_T/R` 是 Mid-360
  雷达-IMU 出厂外参。
- `gravity` / `gravity_init` 保持世界系 `[0,0,-9.81]`。Point-LIO 在静止
  初始化时用 IMU `mean_acc` 计算初始旋转（`ImuProcess::Set_init`），
  倒装 IMU 会被自动对齐。
- `pcd_save_en=false` 防止长跑 OOM；`tf_send_en=false` 避免与桥接节点
  争抢 TF；`scan_bodyframe_pub_en=true` 打开 `cloud_registered_body`。

## 上车前必须实测

1. 雷达离地高度（`sensor_z`）。
2. 雷达相对云台前向的 yaw 偏角（`sensor_yaw`）。
3. 实际倒装方向：确认是 roll=pi 还是 pitch=pi；改 `sensor_roll/sensor_pitch`。
4. Mid-360 以太网：`MID360s_config.json` 的 `host_ip=192.168.1.50`、
   `lidar_ip=192.168.1.108` 是否与真机网口一致。
5. IMU 实际频率（默认按 200 Hz 配 `imu_time_inte=0.005`）与 LiDAR-IMU
   时间偏移（`time_diff_lidar_to_imu`，先用 0.0，必要时标定）。
6. 雷达-IMU 出厂外参（`extrinsic_T/R`）与实物/标定值核对；不要把倒装
   写进这里。
7. `/scan` 的高度带（`scan_min_height`/`scan_max_height`）是否覆盖走廊
   墙面和低矮障碍。
8. 初始位姿：AMCL 默认 `(0,0,0)`；如起点不在 map 原点，用 RViz
   2D Pose Estimate 或修改 `amcl_corridor_real.yaml`。