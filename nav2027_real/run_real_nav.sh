#!/usr/bin/env bash
# RM2027 真机走廊 Nav2 统一入口。
#
# 只启动 Nav2 / slam_toolbox，不启动仿真，也不启动真机电机。
# 感知侧负责：TF map->odom->base_link->front_mid360、/odometry、/scan、/map。
# 导航输出：/cmd_vel（velocity_smoother -> cmd_vel_smoothed -> collision_monitor）。
# 不使用 set -u：ROS 2 的部分 setup.bash 在未定义变量下会被中断。
set -eo pipefail

HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
NATIVE=${NAV2027_NATIVE:-$HOME/nav2027-native-20261201}
OVERLAY="$NATIVE/deps/opt/ros/humble"
WORKSPACE="$NATIVE/workspace/install"
LIVOX_WS=${LIVOX_WS:-$HOME/livox_ws}
VISION_WS=${VISION_WS:-$HOME/ros_ws}
NAV2_DIR="$HERE/nav2"
PARAMS="$NAV2_DIR/nav2_params_corridor_real.yaml"
BT_XML="$NAV2_DIR/nav2_corridor_bt.xml"
THROUGH_BT="$NAV2_DIR/nav2_corridor_through_bt.xml"
LAUNCH="$NAV2_DIR/real_nav2.launch.py"
SLAM_PARAMS="$NAV2_DIR/slam_real.yaml"
MAP_DIR="$NAV2_DIR/maps"
PERCEPTION_DIR="$HERE/perception"
PERCEPTION_MAPPING="$PERCEPTION_DIR/real_mapping.launch.py"
PERCEPTION_LOCALIZATION="$PERCEPTION_DIR/real_localization.launch.py"
PERCEPTION_LOCALIZATION_3D="$PERCEPTION_DIR/real_localization_3d.launch.py"
CLOUD_TO_ODOM="$PERCEPTION_DIR/cloud_to_odom.py"
BENCH_PY="$HERE/tools/bench_nav_test.py"
GICP_WS="$HERE/gicp_ws"
GICP_INSTALL="$GICP_WS/install"
MAP3D_SESSION=${NAV2027_MAP3D_SESSION:-"$HERE/maps3d/corridor_20261211_040302"}
export NAV2027_MAP3D_SESSION="$MAP3D_SESSION"
MAP3D_PCD="$MAP3D_SESSION/map_3d_clean.pcd"
MAP3D_YAML="$MAP3D_SESSION/map_2d_from_3d.yaml"
GICP_NODE="$GICP_INSTALL/small_gicp_relocalization/lib/small_gicp_relocalization/small_gicp_relocalization_node"
M3D_START="$HERE/mapping3d_tools/start_capture.py"
M3D_STOP="$HERE/mapping3d_tools/stop_capture.py"
M3D_CLOUD="$HERE/mapping3d_tools/cloud_capture.py"

export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
# auto_aim.service 以 ROS_LOCALHOST_ONLY=1 运行；导航必须与它一致，
# 否则 /cmd_vel 不会送达 rm_serial_driver。感知进程也应使用同一设置。
export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1}
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}
# 不继承仿真的 Fast DDS 回环/单播 profile。
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
LD_LIBRARY_PATH=$(echo "${LD_LIBRARY_PATH:-}" | tr ':' '\n' | grep -v '^/opt/MVS/' | paste -sd ':' - || true)
export LD_LIBRARY_PATH="/lib/x86_64-linux-gnu:/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

source /opt/ros/humble/setup.bash
source "$WORKSPACE/local_setup.bash"
export AMENT_PREFIX_PATH="$WORKSPACE:$OVERLAY:$AMENT_PREFIX_PATH"
export LD_LIBRARY_PATH="$WORKSPACE/lib:$OVERLAY/lib:$NATIVE/deps/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
export PYTHONPATH="$NATIVE/deps/python:$OVERLAY/local/lib/python3.10/dist-packages:$OVERLAY/lib/python3.10/site-packages:$PYTHONPATH"
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1

source "$LIVOX_WS/install/setup.bash"
source "$VISION_WS/install/setup.bash"

# Optional navigation-local build with private SDK logging symbols. The
# system SDK and processes outside this launcher are left untouched.
LIVOX_PRIVATE="$HERE/install/livox_private/lib"
if [[ -f "$LIVOX_PRIVATE/liblivox_lidar_sdk_shared.so" ]]; then
    export LD_LIBRARY_PATH="$LIVOX_PRIVATE:$LD_LIBRARY_PATH"
fi

# 3D 重定位工作区（可选）：small_gicp_relocalization。
if [[ -f "$GICP_INSTALL/local_setup.bash" ]]; then
    source "$GICP_INSTALL/local_setup.bash"
    export AMENT_PREFIX_PATH="$GICP_INSTALL:$AMENT_PREFIX_PATH"
    export LD_LIBRARY_PATH="$GICP_INSTALL/small_gicp_relocalization/lib:$GICP_INSTALL/lib:$LD_LIBRARY_PATH"
fi

# The gain profile uses the local controller for preview feedback. Only the
# explicit CONTROL_TRIAL flag enables the older straight-cruise experiment.
CONTROL_TRIAL_INSTALL="$HERE/controller_ws/install"
CONTROL_TRIAL_LIB="$CONTROL_TRIAL_INSTALL/lib/libpb_omni_pid_pursuit_controller.so"
if [[ "${NAV2027_CONTROL_TRIAL:-0}" == "1" ||
      ( "${NAV2027_NAV_GAIN_FIX:-0}" == "1" && -f "$CONTROL_TRIAL_LIB" ) ]]; then
    if [[ ! -f "$CONTROL_TRIAL_LIB" ]]; then
        echo "ERROR: NAV2027_CONTROL_TRIAL=1 missing library: $CONTROL_TRIAL_LIB" >&2
        exit 1
    fi
    export AMENT_PREFIX_PATH="$CONTROL_TRIAL_INSTALL${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
    export LD_LIBRARY_PATH="$CONTROL_TRIAL_INSTALL/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    if ! CONTROL_TRIAL_LDD=$(ldd "$CONTROL_TRIAL_LIB" 2>&1); then
        echo "ERROR: NAV2027_CONTROL_TRIAL=1 ldd failed: $CONTROL_TRIAL_LIB" >&2
        exit 1
    fi
    if grep -q 'not found' <<<"$CONTROL_TRIAL_LDD"; then
        echo "ERROR: NAV2027_CONTROL_TRIAL=1 missing dependency: $CONTROL_TRIAL_LIB" >&2
        exit 1
    fi
elif [[ "${NAV2027_NAV_GAIN_FIX:-0}" == "1" ]]; then
    echo "WARNING: controller_ws not built, CTE preview unavailable" >&2
fi

usage() {
    cat <<EOF
用法: $(basename "$0") <command> [args]

命令:
  check                 校验包解析、Nav2 可执行文件 ldd、YAML/XML/Python 语法
  mapping [感知参数...] 启动 perception/real_mapping.launch.py（Point-LIO + slam_toolbox）
  save-map <name>       把当前 /map 保存到 $MAP_DIR/<name>.{yaml,pgm}
  loc [map] [参数...]   启动 perception 定位 + Nav2；地图和感知参数可选
  nav [map] [参数...]   同 loc，并打印单点导航目标示例
  loc3d [pcd] [map] [参数...]
                        启动 3D 定位（Point-LIO + small_gicp）+ Nav2
  diag3d [pcd] [map] [参数...]
                        同 loc3d，最终速度仅发到 /nav_diagnostic/cmd_vel
  diagscan3d [pcd] [map] [参数...]
                        隔离验证近场回波，原始 /scan 继续供碰撞监控使用
  trial3d [pcd] [map] [参数...]
                        低速隔离测试，平移合速度低于 0.15 m/s，仅发到 /nav_trial/cmd_vel
  nav3d [pcd] [map] [参数...]
                        同 loc3d，并打印单点导航目标示例
  mapping3d             一键开始 3D 扫图（rosbag + cloud_capture + Point-LIO）
  stop-mapping3d        结束扫图，自动生成 map_3d_clean.pcd + 射线 2D 图并打印质量报告
  stop                  停止本栈的定位/建图/Nav2/collision_monitor 进程
                        （不碰 auto_aim.service、rviz2、map_to_cloud）
  decision [参数...]    RMUL 2027 决策，默认影子模式，--help 查看裁判输入和执行选项
  bench <args...>       调用 tools/bench_nav_test.py（C 板 NAV 台架工具）
  help                  显示本帮助

感知参数示例: sensor_z:=<雷达离地高度> sensor_yaw:=<雷达前向偏角>
3D 定位默认使用帧尾里程计。publish_odometry_without_downsample:=true 可切回高频输出。
若 perception 已经在运行（/scan、/odometry 已存在），loc/nav 只启动 Nav2。

环境:
  ROS_DOMAIN_ID=${ROS_DOMAIN_ID}  ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY}
  NAV2027_NATIVE=$NATIVE
  overlay=$OVERLAY
  NAV2027_SPAWN_PRESET=arena_spawn 可限制在已知出生区搜索，默认全场搜索
EOF
}

fail() { echo "ERROR: $*" >&2; exit 1; }

run_check() {
    echo "[check] environment"
    echo "  ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
    echo "  ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY"
    echo "  RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
    echo "  native=$NATIVE"
    echo "  overlay=$OVERLAY"
    echo "  workspace=$WORKSPACE"

    if [[ -f "$LIVOX_PRIVATE/liblivox_lidar_sdk_shared.so" ]]; then
        local driver_lib="$LIVOX_WS/install/livox_ros_driver2/lib/liblivox_ros_driver2.so"
        local driver_deps
        driver_deps=$(ldd -r "$driver_lib" 2>&1) || fail "Livox driver link check failed"
        if [[ "$driver_deps" != *"$LIVOX_PRIVATE/liblivox_lidar_sdk_shared.so"* ||
              "$driver_deps" == *"not found"* || "$driver_deps" == *"undefined symbol"* ]]; then
            fail "Livox private SDK missing or incompatible with $driver_lib"
        fi
        echo "[check] Livox private SDK OK ($LIVOX_PRIVATE)"
    fi

    python3 -c 'import rclpy, yaml, nav2_common; print("[check] Python imports OK")'

    local packages=(
        nav2_bt_navigator nav2_controller nav2_planner nav2_smoother
        nav2_behaviors nav2_waypoint_follower nav2_velocity_smoother
        nav2_lifecycle_manager nav2_map_server nav2_navfn_planner
        nav2_costmap_2d nav2_collision_monitor nav2_common nav2_simple_commander
        pb_omni_pid_pursuit_controller pb_nav2_plugins
        slam_toolbox small_gicp_relocalization
    )
    local p prefix
    for p in "${packages[@]}"; do
        if ! prefix=$(ros2 pkg prefix "$p" 2>/dev/null); then
            fail "package not found: $p"
        fi
        printf '[check] %-40s %s\n' "$p" "$prefix"
    done

    python3 -c 'import yaml,sys; yaml.safe_load(open(sys.argv[1]))' "$PARAMS"
    python3 -c 'import yaml,sys; yaml.safe_load(open(sys.argv[1]))' "$SLAM_PARAMS"
    python3 -c 'import ast,sys; ast.parse(open(sys.argv[1]).read())' "$LAUNCH"
    python3 -c 'import xml.etree.ElementTree as ET,sys; ET.parse(sys.argv[1])' "$BT_XML"
    python3 -c 'import xml.etree.ElementTree as ET,sys; ET.parse(sys.argv[1])' "$THROUGH_BT"
    python3 -c 'import ast,sys; ast.parse(open(sys.argv[1]).read())' "$HERE/tools/nav_move.py"
    echo "[check] YAML/XML/Python syntax OK"

    grep -q "('cmd_vel_smoothed', 'cmd_vel_smoothed')" "$LAUNCH" || fail "velocity_smoother must publish cmd_vel_smoothed"
    grep -q "package='nav2_collision_monitor'" "$LAUNCH" || fail "launch must start collision_monitor"
    grep -q "'collision_monitor'" "$LAUNCH" || fail "collision_monitor must be in lifecycle node_names"
    pose_python -c 'import cv2, numpy, scipy, rclpy, sensor_msgs_py.point_cloud2'

    python3 - "$PARAMS" "$OVERLAY/lib" "$BT_XML" "$THROUGH_BT" <<'PY'
import os
import sys
import xml.etree.ElementTree as ET
import yaml

params = yaml.safe_load(open(sys.argv[1]))
def require(test, label):
    if not test:
        raise SystemExit("[check] invalid setting: " + label)

controller = params["controller_server"]["ros__parameters"]
follow = controller["FollowPath"]
goal = controller["general_goal_checker"]
for name in ("enable_rotation", "use_rotate_to_heading"):
    require(follow[name] is False, name)
require(follow["collision_check_enabled"] is True, "collision_check_enabled")
require(0 < follow["min_approach_linear_velocity"] <= follow["v_linear_max"],
        "min_approach_linear_velocity")
require(0 < goal["xy_goal_tolerance"] < follow["approach_velocity_scaling_dist"] < float("inf"),
        "xy_goal_tolerance must be smaller than approach_velocity_scaling_dist")
require(goal["yaw_goal_tolerance"] == 6.28, "yaw_goal_tolerance")
for name in ("local_costmap", "global_costmap"):
    costmap = params[name][name]["ros__parameters"]
    layer = costmap["obstacle_layer"]
    require("obstacle_layer" in costmap["plugins"] and layer["enabled"] is True
            and layer["observation_sources"].split() == ["scan", "marks"]
            and layer["scan"]["topic"] == "/scan" and layer["scan"]["marking"] is False
            and layer["scan"]["clearing"] is True and layer["marks"]["clearing"] is False
            and layer["marks"]["topic"] == "/scan_marking" and layer["marks"]["marking"] is True
            and 0 < layer["marks"]["expected_update_rate"] <= 0.5,
            name + " obstacle_layer raw clearing and separate marking")
cm = params["collision_monitor"]["ros__parameters"]
require(cm["cmd_vel_in_topic"] == "cmd_vel_smoothed" and cm["cmd_vel_out_topic"] == "/cmd_vel",
        "collision_monitor velocity path")
require("scan" in cm["observation_sources"] and cm["scan"]["enabled"] is True
        and cm["scan"]["topic"] == "/scan", "collision_monitor /scan")
for name, action in (("PolygonStop", "stop"), ("PolygonSlowdown", "slowdown")):
    require(name in cm["polygons"] and cm[name]["enabled"] is True
            and cm[name]["action_type"] == action, name)
print("[check] approach=%.3f m/s scaling=%.3f m xy_goal_tolerance=%.3f m" %
      (follow["min_approach_linear_velocity"], follow["approach_velocity_scaling_dist"],
       goal["xy_goal_tolerance"]))
names = params["bt_navigator"]["ros__parameters"]["plugin_lib_names"]
missing = [
    name for name in names
    if not os.path.isfile(os.path.join(sys.argv[2], "lib" + name + ".so"))
]
if missing:
    print("missing BT plugin libraries:", missing, file=sys.stderr)
    raise SystemExit(1)

# Nav2 BT XML tag -> plugin library name (Humble 1.1.18).
bt_map = {
    "ComputePathToPose": "nav2_compute_path_to_pose_action_bt_node",
    "ComputePathThroughPoses": "nav2_compute_path_through_poses_action_bt_node",
    "FollowPath": "nav2_follow_path_action_bt_node",
    "ClearEntireCostmap": "nav2_clear_costmap_service_bt_node",
    "Wait": "nav2_wait_action_bt_node",
    "GlobalUpdatedGoal": "nav2_globally_updated_goal_condition_bt_node",
    "IsPathValid": "nav2_is_path_valid_condition_bt_node",
    "GoalUpdated": "nav2_goal_updated_condition_bt_node",
    "RateController": "nav2_rate_controller_bt_node",
    "PipelineSequence": "nav2_pipeline_sequence_bt_node",
    "RecoveryNode": "nav2_recovery_node_bt_node",
    "RoundRobin": "nav2_round_robin_node_bt_node",
    "RemovePassedGoals": "nav2_remove_passed_goals_action_bt_node",
}
for bt in sys.argv[3:]:
    tags = {el.tag for el in ET.parse(bt).iter()}
    uncovered = [tag for tag in tags if tag in bt_map and bt_map[tag] not in names]
    if uncovered:
        print(f"{bt}: BT plugin not in plugin_lib_names: {uncovered}", file=sys.stderr)
        raise SystemExit(1)
    forbidden = tags & {"Spin", "BackUp", "DriveOnHeading"}
    if forbidden:
        print(f"{bt}: forbidden recovery nodes: {sorted(forbidden)}", file=sys.stderr)
        raise SystemExit(1)
print(f"[check] BT plugin libraries OK ({len(names)}), BT XML node coverage OK")
PY

    local f
    for f in "$PERCEPTION_LOCALIZATION" "$PERCEPTION_LOCALIZATION_3D" \
             "$PERCEPTION_MAPPING" "$CLOUD_TO_ODOM" "$BENCH_PY" \
             "$HERE/tools/nav_move.py" "$HERE/tools/inspect_short_route.py" \
             "$HERE/tools/compare_nav_scan.py" \
             "$HERE/tools/prepare_3d_map.py" \
             "$HERE/tools/wait_for_gicp.py" "$HERE/tools/auto_init_pose_3d.py" \
             "$HERE/tools/pose_match_3d.py" \
             "$HERE/tools/relocalize_corridor.py" "$HERE/tools/patch_3d_map.py" \
             "$M3D_START" "$M3D_STOP" "$M3D_CLOUD" "$HERE/mapping3d_tools/capture_session.py" \
             "$HERE/mapping3d_tools/coverage_view.py"; do
        [[ -f "$f" ]] || fail "missing integration entry point: $f"
        python3 -c 'import ast,sys; ast.parse(open(sys.argv[1]).read())' "$f"
    done
    python3 -c 'import sys,yaml; yaml.safe_load(open(sys.argv[1]))' "$NAV2_DIR/diagnostic_scan.yaml"
    echo "[check] perception/tools/mapping3d entry points present (2D + 3D)"

    # 3D relocalization static assets.
    [[ -x "$GICP_NODE" ]] || fail "missing small_gicp_relocalization_node: $GICP_NODE"
    report=$(ldd "$GICP_NODE") || fail "ldd failed: $GICP_NODE"
    if grep -q 'not found' <<<"$report"; then
        echo "$report" | grep 'not found' >&2
        fail "ldd reports missing libraries: $GICP_NODE"
    fi
    echo "[check] ldd OK small_gicp_relocalization_node"
    for f in "$MAP3D_PCD" "$MAP3D_YAML"; do
        [[ -f "$f" ]] || fail "missing 3D map asset: $f"
        echo "[check] 3D map asset: $f"
    done
    python3 - "$MAP3D_YAML" <<'PY'
import os
import sys
import yaml

path = sys.argv[1]
meta = yaml.safe_load(open(path))
image = meta['image']
if not os.path.isabs(image):
    image = os.path.join(os.path.dirname(path), image)
if not os.path.isfile(image):
    raise SystemExit(f"map image missing: {image}")
with open(image, 'rb') as fh:
    magic = fh.readline().strip()
    dims = fh.readline().strip()
    maxval = fh.readline().strip()
if magic != b'P5':
    raise SystemExit(f"map image is not binary PGM: {magic!r}")
print(f"[check] 3D 2D-map image OK: {image} ({dims.decode()} max={maxval.decode()})")
PY
    echo "[check] 3D relocalization assets OK"

    local launch_log
    for f in "$PERCEPTION_LOCALIZATION" "$PERCEPTION_LOCALIZATION_3D" \
             "$PERCEPTION_MAPPING"; do
        launch_log=$(mktemp /tmp/nav2027_perception_args.XXXXXX)
        if ! ros2 launch "$f" --show-args >"$launch_log" 2>&1; then
            cat "$launch_log" >&2
            rm -f "$launch_log"
            fail "ros2 launch --show-args failed: $f"
        fi
        rm -f "$launch_log"
        echo "[check] launch evaluates: $(basename "$f")"
    done

    local executables=(
        "$OVERLAY/lib/nav2_bt_navigator/bt_navigator"
        "$OVERLAY/lib/nav2_controller/controller_server"
        "$OVERLAY/lib/nav2_smoother/smoother_server"
        "$OVERLAY/lib/nav2_planner/planner_server"
        "$OVERLAY/lib/nav2_behaviors/behavior_server"
        "$OVERLAY/lib/nav2_waypoint_follower/waypoint_follower"
        "$OVERLAY/lib/nav2_velocity_smoother/velocity_smoother"
        "$OVERLAY/lib/nav2_collision_monitor/collision_monitor"
        "$OVERLAY/lib/nav2_lifecycle_manager/lifecycle_manager"
        "$OVERLAY/lib/nav2_map_server/map_server"
        "$OVERLAY/lib/nav2_map_server/map_saver_cli"
    )
    local e report
    for e in "${executables[@]}"; do
        [[ -x "$e" ]] || fail "missing executable: $e"
        report=$(ldd "$e") || fail "ldd failed: $e"
        if grep -q 'not found' <<<"$report"; then
            echo "$report" | grep 'not found' >&2
            fail "ldd reports missing libraries: $e"
        fi
        echo "[check] ldd OK $(basename "$e")"
    done

    local libraries=(
        "$WORKSPACE/lib/libpb_omni_pid_pursuit_controller.so"
        "$WORKSPACE/lib/liblayers.so"
        "$WORKSPACE/lib/libpb_back_up_frees_space_behavior.so"
        "$OVERLAY/lib/libnav2_navfn_planner.so"
        "$OVERLAY/lib/libnav2_wait_behavior.so"
        "$OVERLAY/lib/libsimple_smoother.so"
        "$OVERLAY/lib/libcontroller_server_core.so"
        "$OVERLAY/lib/libnav2_costmap_2d_core.so"
        "$OVERLAY/lib/libvelocity_smoother_core.so"
        "$OVERLAY/lib/libcollision_monitor_core.so"
    )
    local l
    for l in "${libraries[@]}"; do
        [[ -f "$l" ]] || fail "missing plugin library: $l"
        report=$(ldd "$l") || fail "ldd failed: $l"
        if grep -q 'not found' <<<"$report"; then
            echo "$report" | grep 'not found' >&2
            fail "ldd reports missing libraries: $l"
        fi
        echo "[check] ldd OK $(basename "$l")"
    done

    launch_log=$(mktemp /tmp/nav2027_launch_args.XXXXXX)
    if ! ros2 launch "$LAUNCH" --show-args >"$launch_log" 2>&1; then
        cat "$launch_log" >&2
        rm -f "$launch_log"
        fail "ros2 launch --show-args failed"
    fi
    rm -f "$launch_log"
    echo "[check] launch file evaluates (--show-args)"

    echo "[check] OK"
}

run_mapping() {
    if [[ -f "$PERCEPTION_MAPPING" ]]; then
        echo "[mapping] 启动 perception/real_mapping.launch.py（Point-LIO + slam_toolbox）"
        echo "[mapping] 真机请传入实测 sensor_z:=... sensor_yaw:=..."
        exec ros2 launch "$PERCEPTION_MAPPING" "$@"
    fi
    echo "[mapping] perception mapping launch 不存在，回退到独立 slam_toolbox"
    echo "[mapping] 感知侧必须已发布 /scan、/odometry 与 odom->base_link->front_mid360"
    exec ros2 run slam_toolbox sync_slam_toolbox_node \
        --ros-args -r __node:=slam_toolbox --params-file "$SLAM_PARAMS"
}

save_map() {
    local name=${1:-}
    [[ -n "$name" ]] || fail "用法: $(basename "$0") save-map <name>"
    mkdir -p "$MAP_DIR"
    local out="$MAP_DIR/$name"
    echo "[save-map] 保存 /map 到 $out.{yaml,pgm}"
    ros2 run nav2_map_server map_saver_cli -f "$out"
    echo "[save-map] 完成: $out.yaml / $out.pgm"
}

resolve_map() {
    local arg=${1:-}
    if [[ -z "$arg" ]]; then
        echo ""
        return 0
    fi
    local candidate
    for candidate in \
        "$arg" \
        "$MAP_DIR/$arg.yaml" "$MAP_DIR/$arg" "$arg.yaml" \
        "$HOME/livox_ws/maps/$arg.yaml" "$HOME/livox_ws/maps/$arg"; do
        if [[ -f "$candidate" ]]; then
            (cd "$(dirname "$candidate")" && printf '%s/%s\n' "$PWD" "$(basename "$candidate")")
            return 0
        fi
    done
    fail "找不到地图: $arg（可用: $MAP_DIR/<name>.yaml）"
}

run_nav() {
    local mode=$1
    shift || true

    # 第一个参数若不是 key:=value 形式，则视为地图名/路径，其余透传给感知 launch。
    local map_arg=""
    if [[ $# -gt 0 && "$1" != *":="* ]]; then
        map_arg=$1
        shift
    fi
    local map_yaml
    map_yaml=$(resolve_map "$map_arg")

    local perception_args=()
    if [[ -n "$map_yaml" ]]; then
        perception_args+=("map:=$map_yaml")
        echo "[$mode] 地图: $map_yaml"
    else
        echo "[$mode] 未指定地图；perception 定位将使用其默认地图"
    fi
    perception_args+=("$@")

    local has_z=0 has_yaw=0 a
    for a in "${perception_args[@]}"; do
        [[ "$a" == sensor_z:=* ]] && has_z=1
        [[ "$a" == sensor_yaw:=* ]] && has_yaw=1
    done
    if [[ $has_z -eq 0 || $has_yaw -eq 0 ]]; then
        echo "[$mode] 警告: 未同时传入 sensor_z:=... 与 sensor_yaw:=...；" \
             "perception 将使用默认 0，实车必须先实测。"
    fi

    echo "[$mode] 需要 TF map->odom->base_link->front_mid360、/odometry、/scan、/map"
    echo "[$mode] 输出 /cmd_vel；不会自动发送导航目标"
    if [[ "$mode" == "nav" ]]; then
        cat <<'EOF'
[nav] 单点目标示例（确认安全后手动执行）:
  ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0}, orientation: {w: 1.0}}}}"
EOF
    fi

    # 感知已经运行时不要重复启动 lidar/Point-LIO/map_server。
    local topics
    topics=$(timeout 3 ros2 topic list --no-daemon 2>/dev/null || true)
    if grep -qx '/scan' <<<"$topics" && grep -qx '/odometry' <<<"$topics"; then
        echo "[$mode] 检测到 /scan 与 /odometry：perception 已在运行，只启动 Nav2"
        if [[ -n "$map_arg" ]]; then
            echo "[$mode] 警告: 已运行 perception 的地图不会被本次 map 参数替换"
        fi
        exec ros2 launch "$LAUNCH"
    fi

    if [[ ! -f "$PERCEPTION_LOCALIZATION" ]]; then
        echo "[$mode] 未找到 $PERCEPTION_LOCALIZATION，假设外部已启动 perception"
        exec ros2 launch "$LAUNCH"
    fi

    echo "[$mode] 启动 perception 定位: $PERCEPTION_LOCALIZATION ${perception_args[*]:-}"
    ros2 launch "$PERCEPTION_LOCALIZATION" "${perception_args[@]}" &
    local perception_pid=$!
    cleanup_perception() {
        kill -INT "$perception_pid" 2>/dev/null || true
        wait "$perception_pid" 2>/dev/null || true
    }
    trap cleanup_perception EXIT INT TERM

    local i ready=0
    for i in $(seq 1 30); do
        topics=$(timeout 3 ros2 topic list --no-daemon 2>/dev/null || true)
        if grep -qx '/scan' <<<"$topics" && grep -qx '/map' <<<"$topics"; then
            echo "[$mode] /scan 与 /map 已就绪（${i}s）"
            ready=1
            break
        fi
        sleep 1
    done
    if [[ $ready -eq 0 ]]; then
        echo "[$mode] 警告: 30s 内未同时看到 /scan 与 /map，仍启动 Nav2"
    fi

    ros2 launch "$LAUNCH"
}


# Use the system NumPy paired with Ubuntu's OpenCV for the initializer only.
# Keep ROS overlays and the controller's normal dependency environment intact.
pose_python() {
    PYTHONPATH="${PYTHONPATH//"$NATIVE/deps/python:"/}" timeout -k 3 50 python3 "$@"
}

stop_launch_group() {
    local pid=$1 i
    [[ "$pid" =~ ^[1-9][0-9]+$ ]] || return 0
    # Only the process group created by our own setsid launch.
    kill -INT "$pid" 2>/dev/null || true
    for i in {1..50}; do
        kill -0 -- "-$pid" 2>/dev/null || break
        sleep 0.1
    done
    if kill -0 -- "-$pid" 2>/dev/null; then
        kill -TERM -- "-$pid" 2>/dev/null || true
        for i in {1..30}; do
            kill -0 -- "-$pid" 2>/dev/null || break
            sleep 0.1
        done
        kill -KILL -- "-$pid" 2>/dev/null || true
    fi
    wait "$pid" 2>/dev/null || true
}

cleanup_nav3d() {
    trap - EXIT INT TERM
    stop_launch_group "$nav2_pid"
    stop_launch_group "$perception_pid"
}

wait_for_gicp() {
    local mode=$1 timeout_s=${2:-90}
    local waiter="$HERE/tools/wait_for_gicp.py"
    [[ -f "$waiter" ]] || fail "[$mode] missing GICP readiness checker: $waiter"
    if ! timeout -k 3 "$((timeout_s + 5))" python3 "$waiter" --label "$mode" \
        --timeout "$timeout_s" --consecutive 5 --require-nav-inputs; then
        fail "[$mode] GICP or fresh /scan, /odometry, /map, map->base_link readiness failed; Nav2 未启动"
    fi
}

run_nav_3d() {
    local mode=$1
    shift
    local pcd="$MAP3D_PCD" map_yaml="$MAP3D_YAML"
    if [[ $# -gt 0 && "$1" != *":="* ]]; then
        pcd=$1
        shift
        if [[ $# -gt 0 && "$1" != *":="* ]]; then
            map_yaml=$1
            shift
        fi
    fi

    local has_z=0 has_yaw=0 a
    local -a perception_args=() nav_args=() seed_args=()
    for a in "$@"; do
        case "$a" in
            prior_pcd:=*) pcd=${a#prior_pcd:=} ;;
            map:=*) map_yaml=${a#map:=} ;;
            sensor_z:=*) has_z=1; perception_args+=("$a") ;;
            sensor_yaw:=*) has_yaw=1; perception_args+=("$a") ;;
            *) perception_args+=("$a") ;;
        esac
    done
    [[ -s "$pcd" ]] || fail "找不到 3D 先验点云: $pcd"
    [[ -s "$map_yaml" ]] || fail "找不到 2D 地图: $map_yaml"
    pcd=$(realpath "$pcd")
    map_yaml=$(realpath "$map_yaml")
    perception_args+=("prior_pcd:=$pcd" "map:=$map_yaml")
    [[ $has_z -eq 0 ]] && perception_args+=("sensor_z:=0.53")
    [[ $has_yaw -eq 0 ]] && perception_args+=("sensor_yaw:=-1.5019")
    if [[ -n "$NAV2027_SPAWN_PRESET" ]]; then
        seed_args+=(--preset "$NAV2027_SPAWN_PRESET")
    fi
    if [[ "$mode" == diag3d || "$mode" == diagscan3d ]]; then
        nav_args+=(isolate_output:=true)
        if [[ "$mode" == diagscan3d ]]; then
            nav_args+=(compare_scan:=true)
        fi
        echo "[$mode] 仅诊断，最终速度输出到 /nav_diagnostic/cmd_vel"
    elif [[ "$mode" == trial3d ]]; then
        nav_args+=(trial_output:=true)
        echo "[$mode] 低速隔离，最终速度仅输出到 /nav_trial/cmd_vel"
    else
        nav_args+=(dual_scan:=true)
        echo "[$mode] 防撞和清空用 /scan，障碍标记用 /scan_marking；不自动发送目标"
    fi
    echo "[$mode] 3D 先验点云: $pcd"
    echo "[$mode] 2D 代价地图: $map_yaml（map_server 仅用于代价地图，无 AMCL）"
    echo "[$mode] TF map->odom 由 small_gicp_relocalization 发布"

    if [[ "$mode" == "nav3d" ]]; then
        cat <<'EOF'
[nav3d] 单点目标示例（确认安全后手动执行）:
  ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0}, orientation: {w: 1.0}}}}"
EOF
    fi

    # Avoid duplicate controllers and never overwrite an external pose.
    local topics
    topics=$(timeout 6 ros2 topic list --no-daemon --spin-time 1) ||
        fail "[$mode] 无法检查 ROS 话题，不重复启动"
    if grep -Eq '^/(cmd_vel_nav|cmd_vel_smoothed|nav_diagnostic/cmd_vel|nav_trial/cmd_vel)$' <<<"$topics"; then
        fail "[$mode] 已有 Nav2 速度链路，请先检查运行中的导航"
    fi
    if grep -qx '/cloud_registered_odom' <<<"$topics"; then
        echo "[$mode] 复用已运行的 3D 定位，不替换地图或初始位姿"
        wait_for_gicp "$mode" 90
        exec ros2 launch "$LAUNCH" "${nav_args[@]}"
    fi
    if grep -Eq '^/(aft_mapped_to_init|cloud_registered_body)$' <<<"$topics"; then
        fail "[$mode] 已有 Point-LIO 或正在建图，不启动第二套感知"
    fi
    [[ -f "$PERCEPTION_LOCALIZATION_3D" && -f "$CLOUD_TO_ODOM" ]] ||
        fail "[$mode] missing 3D localization entry point"

    nav2_pid=
    perception_pid=
    trap cleanup_nav3d EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    # Background jobs inherit ignored INT/QUIT in a non-interactive shell.
    setsid env --default-signal=INT --default-signal=QUIT \
        ros2 launch "$PERCEPTION_LOCALIZATION_3D" "${perception_args[@]}" &
    perception_pid=$!
    # Initializer waits for actual fresh data including odometry, not topic names.
    if ! pose_python "$HERE/tools/auto_init_pose_3d.py" --pcd "$pcd" \
            --collect-sec 30 "${seed_args[@]}"; then
        fail "[$mode] 找不到可信的 3D 初始位姿，Nav2 未启动"
    fi
    wait_for_gicp "$mode" 90
    kill -0 "$perception_pid" || fail "[$mode] 3D 定位已退出"
    setsid env --default-signal=INT --default-signal=QUIT \
        ros2 launch "$LAUNCH" "${nav_args[@]}" &
    nav2_pid=$!
    # Never leave Nav2 running on its own if localization exits first.
    wait -n "$perception_pid" "$nav2_pid"
    cleanup_nav3d
}

run_stop() {
    echo "[stop] 停止 nav2027_real 的定位/建图/Nav2/collision_monitor 进程"
    echo "[stop] 保护: auto_aim.service(rm_serial_driver)、rviz2、map_to_cloud.py 不会被终止"

    # 用完整命令行正则匹配，不要用 pkill -x：sync_slam_toolbox_node 等
    # 进程名超过 15 字符会被 Linux comm 截断而漏杀。
    local patterns=(
        'real_nav2\.launch\.py'
        'real_localization\.launch\.py'
        'real_localization_3d\.launch\.py'
        'real_mapping\.launch\.py'
        'collision_monitor'
        'controller_server'
        'planner_server'
        'smoother_server'
        'behavior_server'
        'bt_navigator'
        'waypoint_follower'
        'velocity_smoother'
        'lifecycle_manager_navigation'
        'lifecycle_manager_map'
        'lifecycle_manager_localization'
        'amcl'
        'map_server'
        'slam_toolbox'
        'sync_slam_toolbox_node'
        'async_slam_toolbox_node'
        'point_lio'
        'pointlio'
        'odom_base_bridge'
        'cloud_to_odom\.py'
        'small_gicp_relocalization'
        'pointcloud_to_laserscan'
        'livox_ros_driver2'
    )

    local -a targets=()
    local -A seen=()
    local p pid
    for p in "${patterns[@]}"; do
        while IFS= read -r pid; do
            if [ -z "$pid" ]; then
                continue
            fi
            if [ "$pid" = "$$" ] || [ "$pid" = "$PPID" ]; then
                continue
            fi
            if [ -n "${seen[$pid]:-}" ]; then
                continue
            fi
            seen[$pid]=1
            targets+=("$pid")
        done < <(pgrep -f -- "$p" 2>/dev/null || true)
    done

    if [ ${#targets[@]} -eq 0 ]; then
        echo "[stop] 没有发现需要停止的进程"
        return 0
    fi

    echo "[stop] SIGINT ${#targets[@]} 个进程: ${targets[*]}"
    kill -INT "${targets[@]}" 2>/dev/null || true

    local i alive
    for i in $(seq 1 20); do
        alive=()
        for pid in "${targets[@]}"; do
            if kill -0 "$pid" 2>/dev/null; then
                alive+=("$pid")
            fi
        done
        if [ ${#alive[@]} -eq 0 ]; then
            break
        fi
        sleep 0.25
    done

    if [ ${#alive[@]} -gt 0 ]; then
        echo "[stop] 5s 后仍存活，SIGKILL: ${alive[*]}"
        kill -KILL "${alive[@]}" 2>/dev/null || true
    fi
    echo "[stop] 完成（auto_aim.service / rviz2 / map_to_cloud.py 未受影响）"
}

run_bench() {
    local tool="$HERE/tools/bench.sh"
    if [[ -x "$tool" ]]; then
        exec "$tool" "$@"
    fi
    if [[ -f "$tool" ]]; then
        exec bash "$tool" "$@"
    fi
    if [[ -f "$BENCH_PY" ]]; then
        exec python3 "$BENCH_PY" "$@"
    fi
    fail "bench 工具不存在: $tool 或 $BENCH_PY（tools/ 由工具轨道提供）"
}

run_mapping3d() {
    [[ -f "$M3D_START" ]] || fail "missing 3D capture starter: $M3D_START"
    exec python3 "$M3D_START" "$@"
}

run_stop_mapping3d() {
    [[ -f "$M3D_STOP" ]] || fail "missing 3D capture stopper: $M3D_STOP"
    exec python3 "$M3D_STOP" "$@"
}

cmd=${1:-help}
shift || true
case "$cmd" in
    check) run_check ;;
    mapping) run_mapping "$@" ;;
    save-map) save_map "$@" ;;
    loc|nav) run_nav "$cmd" "$@" ;;
    loc3d|nav3d|diag3d|diagscan3d|trial3d) run_nav_3d "$cmd" "$@" ;;
    mapping3d) run_mapping3d "$@" ;;
    stop-mapping3d) run_stop_mapping3d "$@" ;;
    stop) run_stop ;;
    decision) cd "$HERE" && exec python3 -m sentry_decision "$@" ;;
    bench) run_bench "$@" ;;
    help|-h|--help) usage ;;
    *) usage; exit 2 ;;
esac
