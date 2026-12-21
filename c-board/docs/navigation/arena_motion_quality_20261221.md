# RM2027 哨兵行驶质量修复与验收方案

## 执行范围

由指定 Claude Code 会话 32a26945-9063-4ff2-9949-56835f0a5a7b 独立接手实现、核验和回报。项目 /data/coderepo/rm2027-sentry，实机 ssh -o BatchMode=yes -o ConnectTimeout=4 myself@10.101.4.69，目录 ~/nav2027_real。先读仓库 AGENTS.md 与 /home/sz/.codex/skills/fast-ship/SKILL.md。此轮可做代码修复、备份、静态检查和只读在线核对。前几次“开始”对应的实车往返均已结束。本次交接不授权运动、发目标、发速度、激活旋转、重启 nav3d 或重新配置活动生命周期节点。请直接完成能做的部分，不等二次分工。禁止改 C 板、auto_aim.service、rm_serial_driver，保留 phase_lead_s=0.0。不要做百次对照、离线套件或额外降速。不要把单次到点当作整车调好。

## 已知事实与证据

读 c-board/docs/navigation/arena_nav_20261220.md 的最近实测段落。日志在小主机 ~/nav2027_real/log/navfix_20261220_1430/，本机已有 /tmp/nav-evidence-1221-Gf00/log/navfix_20261220_1430/。以 roundtrip_ack_20261221_0033 的 .log、.navlog、.telemetry、.near 为主，用 roundtrip_tuned_20261221_0030 和 roundtrip_2C_20261221_0013 解释差异。中间一轮去程没收到旋转设置，不能当成完整的旋转往返。

出生点 (0.00, -0.40) 到中心 (2.25, -4.60) 再返回，最近两段 status=4，用时 20.0/18.8 s，到点误差 3.6/3.9 cm。PolygonStop、Collision detected 和行驶中 GICP 拒绝均为 0。存在下列问题，应依次处理，区分实测与待证原因。

## 第一优先，消除短时间内反复加减速

6 次减速共 3.88 s。去程 4.37–5.27 s 连触发 3 次，约 0.2 s 内平移指令 0.38→0.83→0.39 m/s，旋转 1.7↔3.4 rad/s。原始扫描有成簇近点，不能当孤点删除。先用现有时间戳把减速日志、近点、路径和最终命令对齐，重点看 (-0.34,-0.93)、(-1.30,-2.35) 和回程 (-0.82,-1.23) 附近。确认是规划贴边、控制切弯、地图差异还是减速区反复进出。地图坐标只作排查线索。

保持 cmd_vel_nav → spin_cmd_mixer → cmd_vel_spin → velocity_smoother → cmd_vel_smoothed → collision_monitor → cmd_vel 的最终防撞链。原始 /scan 始终用于防撞与清障，/scan_marking 只做建障。不缩小多边形，不提高触发点数，不降低减速力度，不在防撞后加会拖慢停车的滤波。若规划贴边，先核实当前 planner 是否采纳膨胀代价，再仅调整对应代价权重或净距，用 ComputePathToPose 比较最小净距、路径长度、终点与可达性。若是控制切弯，只针对跟踪误差调整预瞄。若是同一簇点跨边界反复释放，优先按现有组件能力使解除减速平顺，进入保护必须即时，不能重复乘 0.5。若无可靠状态输入或支持，先补齐观测，不凭猜测下发参数。不要以消灭真实障碍触发为目标。

## 第二优先，分离平移制动和旋转，修正驻守交接

成功后平移命令还持续 0.63/0.62 s，相对成功位姿最大变化 7.2/7.3 cm。小主机 nav2/nav2_params_corridor_real.yaml 已写 scale_velocities=false，运行中的 Humble 1.1.18 原以 true 配置，动态服务读回 false 不能证明内部解耦。不再重复 ros2 param set。先核实实际加载文件、重映射和 velocity_timeout=0.2，保留正常速度。后续获准重新加载时才使配置生效，用上游归零到平移归零的时序验证，区分控制器晚停、平滑器耦合与机械滑移。如果仍有滑移，依据末段速度和实测减速度提前收速，避免放宽终点容差或强行提高制动力。

核对 tools/sentry_hold_guard.py 和 tools/spin_cmd_mixer.py。单次发目标、无重试，行进及回拉 idle_spin_wz 始终 0，只有 status=4 且平移输出已归零才可转入驻守。保持原子参数确认，记录到点、平移归零、驻守请求、首次达速、退出、最终零速的独立时间。原 5 s 计时中实际达到 5.5 rad/s 的命令仅约 3.5 s。分开报告驻守窗口与有效达速时间，未经新授权不延长旋转。退出驻守当前约 1.20 s 才零速，检查是否由等待 smoother 超时导致。若证实，在混合器确实持有驻守输出、没有更新的正常行驶输入时，退出时立即向上游平滑器送一次零请求，杜绝旧驻守命令覆盖行进。不得绕过防撞或添加第二个最终速度发布者。保留失败、超时、接管或定位丢失时取消本目标、清旋转并退出的逻辑。输出归零不等于车体停稳。

## 第三优先，标定真实速度

两段 map 轨迹累计约 11.8/11.7 m，最终平移命令积分约 8.82/8.60 m，比值 1.34/1.36。不要直接写 0.74 或把 45° 轮系猜测当结论。云台承载雷达，C 板已做云台到底盘转换，禁止再次旋转。对齐时钟，剔除静止抖动，比较 odom 稳态直段位移、map 修正、同时间窗最终速度积分和可用轮速或独立量距。处理雷达相对旋转中心的偏置，区分指令与实速，按纵横、正反和有无旋转分组。若旧证据不足，先加最小同步记录，待授权才做已知距离直线复测。只有独立测量证实固定倍率才在单一换算处做可回退标定，保留正常速度配置，不动固件。若是时间误差或 TF 问题则修根因。

## 交付与复验

先对照现场文件，修改小主机前 cp -a 备份改动文件并记路径，按差异最小合入，保留本地 decision 和所有用户改动。现场膨胀半径 0.85、代价系数 2.0、急停半径约 0.42 与仓库副本有差异，禁止整份 YAML 覆盖。仅做必要语法检查、只读状态检查和纯规划，明确哪些代码已写入、哪些需下次加载、哪些仍待实测。发生回退时只恢复本次修改，不碰无关文件。小主机若不在线，先完成本地可做部分并报障。

后续操作者明确批准新的实测且确认清场、发射隔离、有人看车守 SA 后，2 秒内只查 /nav_active=True、/gicp_healthy=True、原始 /scan 的 PolygonStop ≤3 点。任一不满足就不发车。按当轮明确授权范围执行，禁止自动重试。测试相同路线与速度策略，分段同步记录 /cmd_vel_nav、/cmd_vel_spin、/cmd_vel_smoothed、/cmd_vel、/scan、里程计、TF、动作状态和减速事件。建议目标，双程成功且到点与停稳后误差各 ≤5 cm，成功后平移归零 ≤0.30 s、最大后移或前冲 ≤5 cm，不再出现同一近点簇导致 0.2 s 内速度翻倍又回落，经过独立标定的稳态速度误差 ≤10%。以上是建议验收值，不能当作已通过或添加为运行门控。分别报告驻守达速时间、漂移、全程保护事件和 GICP 拒绝。低于目标时说明剩余原因和回退选择。

## 本次非运动执行记录（2026-12-21）

- 代码已写入仓库并同步到小主机（未重启任何运行中进程）：
  - `nav2027_real/tools/spin_cmd_mixer.py`：新增 `hold_active` 状态，仅在混合器自己持有驻守输出且无更新行驶输入时，参数清零、话题清零或 `/nav_active`、`/gicp_healthy` 丢失后立即向 `cmd_vel_spin` 发一次零请求；仍在 `velocity_smoother` 上游，未绕过防撞，未新增最终速度发布者。`phase_lead_s` 默认仍为 `0.0`。
  - `nav2027_real/tools/sentry_hold_guard.py`：保留原子参数确认和失败退出逻辑，分别记录到点、平移归零、驻守请求确认、首次达 5.5 rad/s、退出、最终零速的单调时间，并输出驻守窗口和有效达速时长。
  - `nav2027_real/nav2/nav2_params_corridor_real.yaml` 与现场文件核对后对齐为 0.85/2.0、PolygonStop 0.42，保留 `scale_velocities: false`、`velocity_timeout: 0.2`。现场 YAML 未改动。
- 小主机备份：`~/nav2027_real/tools/spin_cmd_mixer.py.bak-20261221_claude`（sha256 `ec8d4f98…`）、`~/nav2027_real/tools/sentry_hold_guard.py.bak-20261221_claude`（sha256 `81e5dbf1…`）。新文件 sha256 分别为 `a9ff0b81…`、`dc6ed567…`，与仓库一致，两端 `py_compile` 通过。运行中的 nav2 进程仍为 00:24:00 启动，未重启。
- 只读核对：`/velocity_smoother` 进程以 `cmd_vel:=cmd_vel_spin`、`cmd_vel_smoothed:=cmd_vel_smoothed` 启动；参数服务回读 `scale_velocities=False`、`velocity_timeout=0.2`、`max_velocity=[0.8,0.8,6.5]`、`max_decel=[-2.6,-2.6,-6.0]`；但进程 00:24:00 启动早于 YAML 修改时间 00:46:32，需下次获准重新加载后用输出时序确认解耦。`/spin_cmd_mixer` 当前 `spin_wz=0.0`、`idle_spin_wz=0.0`。
- 现有日志分析（ack、tuned、2C）：
  - 第一优先：ack 去程 4 次减速共 1.68 s，回程 2 次共 2.19 s，总 3.88 s；去程 4.37–5.27 s 三次分别为 0.20/0.39/0.10 s。近点成簇：对应窗口内 `<=0.58 m` 点 317/25/58/9（去程）与 183/9（回程）；PolygonStop 最大进入点数为 1，未触发停车。轨迹到静态占用栅格最小净距 0.57–0.58 m，而对应局部最大净距约 0.71–0.76 m；`PolygonSlowdown` 外接 0.58 m（内切约 0.560 m），路径处于阈值边缘。4.37–5.27 s 簇的原始扫描点距最近地图占用格 0.15–0.19 m。现有日志无法区分规划贴边、控制切弯/跟踪偏差与扫描-地图偏差；未改动规划或防撞参数。
  - 第二优先：ack 两段到点（status=4）后最终平移命令分别 0.634/0.621 s 才归零，成功后位置最大变化 7.2/7.3 cm；首次达到 5.5 rad/s 在到点后 2.13/2.119 s，退出前有效满速时长 3.50/3.80 s，退出后 1.199 s 最终零速。已实现混合器立即零请求，消除 smoother 超时等待；平滑器减速度斜坡（5.5/6.0≈0.92 s）仍保留，待下次加载后验证。
  - 第三优先：三轮 map 轨迹与最终平移命令积分比值 1.34–1.38；无旋转的 tuned 去程比值仍为 1.38，稳态段 |v_map|/|v_cmd| 中位数 1.30–1.40，方向偏差中位约 3–10°。未做倍率标定，待独立已知距离直线复测。
- 仍待授权：重新加载 Nav2/混合器/驻守器；按方案做同步多话题记录实车复测；核实 `scale_velocities` 重载后的平移/旋转解耦和 `velocity_timeout=0.2`；用 `ComputePathToPose` 比较最小净距/路径长度后再决定是否调整规划代价；独立量距标定速度倍率。

## 补充核对（同一轮只读/非运动）

- 纯规划：对运行中的 planner_server 调用 `ComputePathToPose`（仅规划，未发送 `NavigateToPose` 或速度）：去程 status=4、484 点、长 12.128 m、终点误差 0、到静态占用栅格最小净距 0.602 m（P5 0.640 m）；回程 status=4、462 点、长 11.595 m、最小净距 0.602 m（P5 0.640 m）。最小净距位置在出生点附近 (-0.08,-0.61) 与 (-0.19,-0.71)，该处局部可通行最大净距约 0.762 m；两者相差约 0.16 m 是净距差，不等同于轨迹偏离或跟踪误差，成因待同趟核实。旧 ack 轨迹与本次另一次纯规划不是同一趟：此前将 ack 轨迹与本次规划点对比得到的 3.7/5.7 cm、P95 12.6/10.6 cm、最大 17.7/12.2 cm 只能作为异趟位置差参考，不能直接当作跟踪误差。结合 ack 轨迹本身到静态占用格最小净距约 0.57–0.58 m 与 `PolygonSlowdown` 内切约 0.560 m，需要同一趟同步记录 `/plan`、`/local_plan` 与轨迹后再区分规划、控制/跟踪与地图/扫描偏差；未改任何规划/防撞参数。
- 同步记录工具：`nav2027_real/tools/record_motion_trace.py` 已按实际话题补齐路径记录，现 sha256 `618c511f…`。小主机备份 `~/nav2027_real/tools/record_motion_trace.py.bak-20261221_claude`（旧版 sha256 `91678dc1…`），两端 `py_compile` 通过。只读核实车上 `nav_msgs/Path` 话题：`/plan` 由 planner_server 发布（全局路径）、`/plan_smoothed` 由 smoother_server 发布（当前行为树未调用 SmoothPath）、`/local_plan` 由 controller_server 发布（局部参考路径），三者均为 RELIABLE/VOLATILE；`/path` 由 pointlio_mapping 发布，属建图轨迹而非 Nav2 规划路径，未纳入路径记录。记录器现订阅 `/plan`、`/plan_smoothed`、`/local_plan`，逐条写入接收单调时间、消息 header.stamp（ns 与秒）、`frame_id`、点数、`changed`（与上一条相比是否变化）及全部 XY（保留 5 位小数），不丢弃重规划变化；同时记录 `/cmd_vel_nav`、`/cmd_vel_spin`、`/cmd_vel_smoothed`、`/cmd_vel`、`/scan` 近点与 header 时间、`/odometry`、`map/odom→base_link` TF 20 Hz、`/navigate_to_pose` 与 `/follow_path` 动作状态、`/nav_active`、`/gicp_healthy` 及 collision_monitor/bt_navigator/controller_server 的 `/rosout` 日志。小主机 6 秒只读试运行确认三个路径话题均有订阅（Subscription count=1）；因当前静止且无活动导航目标，VOLATILE 话题没有历史留存，期间路径消息为 0 条，其余收到 scan 60、odom 51、TF 100/100、安全标志 401 条，未发布任何话题或速度。

## 重新加载新版 Nav2 与混合器记录（2026-12-21）

- 重载前只读核对：`/navigate_to_pose/_action/status` 中 4 个目标状态均为 4（无活动目标）；`/nav_active=false`、`/gicp_healthy=true`；无 `sentry_hold_guard` 运行。
- 停止旧栈：先结束旧 `run_real_nav.sh nav3d` 包装进程 7156（避免其退出清理感知），再向旧 Nav2 进程组 7410 发送 SIGINT，组内 launch、Nav2 节点、混合器、compare_nav_scan 全部退出；感知进程组 7217 及子进程 7222/7226/7228/7230/7232/7234/7236 保持运行。
- 启动新版：沿用旧 launch 环境（`ROS_DOMAIN_ID=0`、`ROS_LOCALHOST_ONLY=1`、`RMW_IMPLEMENTATION=rmw_fastrtps_cpp`）以独立会话启动 `real_nav2.launch.py dual_scan:=true`，新进程组 15949，日志 `~/nav2027_real/log/navfix_20261220_1430/reload_nav2_mixer_20261221_013325.log`。8 个 Nav2 生命周期节点全部 active（lifecycle_manager 报告 `Managed nodes are active`）。旧包装进程不再运行，新 Nav2 进程组独立后台运行；`run_real_nav.sh stop` 仍能按命令行匹配停止。
- 生效核对：新混合器日志 `spin_cmd_mixer: cmd_vel_nav -> cmd_vel_spin (spin_wz=0.00, idle_spin_wz=0.00, phase_lead_s=0.000)`；新 `velocity_smoother` 参数回读 `scale_velocities=False`、`velocity_timeout=0.2`（本次为新进程启动加载，不是动态设置）；`spin_cmd_mixer` 参数 `spin_wz=0.0`、`idle_spin_wz=0.0`。话题链：`/cmd_vel_nav`（controller_server/behavior_server 发布，spin_cmd_mixer 订阅）→ `/cmd_vel_spin`（spin_cmd_mixer→velocity_smoother）→ `/cmd_vel_smoothed`（velocity_smoother→collision_monitor）→ `/cmd_vel`（仅 collision_monitor 发布；small_gicp_relocalization、rm_serial_driver 订阅）。
- 重载后只读 5 秒记录：scan 50、odom 50、`/gicp_healthy` 99、`map→base_link` TF 97、`odom→base_link` TF 99、`/nav_active` 250（均为 false）；期间无 twist/path 消息，未发目标或速度。未做运动测试，未改温度监测。
