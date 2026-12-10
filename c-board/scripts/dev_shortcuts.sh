#!/bin/bash
# 哨兵开发常用命令
# source this file: source scripts/dev_shortcuts.sh

export ROBOT_IP=10.101.4.69
export ROBOT_USER=myself

alias ssr="ssh ${ROBOT_USER}@${ROBOT_IP}"
alias ssrx="ssh -X -o ForwardX11Trusted=yes ${ROBOT_USER}@${ROBOT_IP}"

# === 编译 ===
alias build-sentinel='cd /home/sz/coderepo/RM2027/RM2027/c-board && ./scripts/build.sh sentinel'
alias build-infantry='cd /home/sz/coderepo/RM2027/RM2027/c-board && ./scripts/build.sh infantry'

# === DAP 烧录哨兵 ===
flash-sentinel() {
    cd /home/sz/coderepo/RM2027/RM2027/c-board
    ./scripts/build.sh sentinel && \
    openocd -f openocd.cfg -c "program build/sentinel/app.elf verify reset exit"
}

# === 机器人端 ROS2 ===
alias ros-robot='ssh ${ROBOT_USER}@${ROBOT_IP} -t "bash -c \"source /opt/ros/humble/setup.bash && source /home/${ROBOT_USER}/ros_ws/install/setup.bash && exec bash\""'

# 看检测画面 (X11)
view-detect() {
    ssh -X -o ForwardX11Trusted=yes ${ROBOT_USER}@${ROBOT_IP} \
        "source /opt/ros/humble/setup.bash && source /home/${ROBOT_USER}/ros_ws/install/setup.bash && \
         ros2 run rqt_image_view rqt_image_view /detector/result_img --ros-args -p image_transport:=compressed"
}

# 看原始画面 (X11)
view-raw() {
    ssh -X -o ForwardX11Trusted=yes ${ROBOT_USER}@${ROBOT_IP} \
        "source /opt/ros/humble/setup.bash && source /home/${ROBOT_USER}/ros_ws/install/setup.bash && \
         ros2 run rqt_image_view rqt_image_view /image_raw --ros-args -p image_transport:=compressed"
}

# 机器人端 topic 列表
ros2-list() {
    ssh ${ROBOT_USER}@${ROBOT_IP} \
        "source /opt/ros/humble/setup.bash && source /home/${ROBOT_USER}/ros_ws/install/setup.bash && \
         ros2 topic list"
}

# 机器人端 topic 频率
ros2-hz() {
    ssh ${ROBOT_USER}@${ROBOT_IP} \
        "source /opt/ros/humble/setup.bash && source /home/${ROBOT_USER}/ros_ws/install/setup.bash && \
         ros2 topic hz $1"
}

# === 调试串口 (USART6, /dev/ttyUSB0 或 ACM0) ===
alias serial-robot="ssh ${ROBOT_USER}@${ROBOT_IP} -t 'minicom -D /dev/ttyUSB0 -b 115200 2>/dev/null || screen /dev/ttyUSB0 115200 2>/dev/null || echo \"找不到串口, 检查 dmesg | grep tty\"'"

# === 快捷操作 ===
# 机器人上查看串口
alias dev-list="ssh ${ROBOT_USER}@${ROBOT_IP} 'ls /dev/tty* 2>/dev/null; dmesg | grep tty | tail -5'"

# 机器人 ROS 进程
alias ros-ps="ssh ${ROBOT_USER}@${ROBOT_IP} 'ps aux | grep ros | grep -v grep'"

# 机器人 磁盘/内存
alias robot-info="ssh ${ROBOT_USER}@${ROBOT_IP} 'echo \"=== CPU ===\" && uptime && echo \"=== RAM ===\" && free -h && echo \"=== DISK ===\" && df -h /'"

echo "[dev_shortcuts] loaded: ssr ssrx build-sentinel flash-sentinel view-detect ros2-list serial-robot ..."