#!/usr/bin/env bash
# systemd 는 사용자 셸 환경을 물려받지 않는다. 여기서 명시적으로 source 한다.
set -e

source /opt/ros/humble/setup.bash
source /home/agilex/ninjatt_ws/install/setup.bash

export ROS_DOMAIN_ID=0
# Wi-Fi 가 끊겨도 노드 간 통신이 끊기지 않도록 localhost 전용으로 둔다.
# 원격 모니터링이 필요할 때만 0 으로 바꾼다. (필수 요건 6)
export ROS_LOCALHOST_ONLY=1

exec ros2 launch ninjatt_bringup bringup.launch.py
