#!/usr/bin/env bash
# systemd 는 사용자 셸 환경을 물려받지 않는다. 여기서 명시적으로 source 한다.
set -e

source /opt/ros/humble/setup.bash
source /home/wego/wego_ws/install/setup.bash

export ROS_DOMAIN_ID=0
# Wi-Fi 가 끊겨도 노드 간 통신이 끊기지 않도록 localhost 전용으로 둔다.
# 원격 모니터링이 필요할 때만 0 으로 바꾼다. (필수 요건 6)
export ROS_LOCALHOST_ONLY=1

# systemd 는 ~/.bashrc 를 읽지 않는다. 아래는 wego 계정 .bashrc 에서 옮긴 실행 환경이다.
# ultralytics 는 conda dl_env 에 설치돼 있고, 시스템 python3 가 PYTHONPATH 로 가져다 쓴다.
# 이게 없으면 yolo_detector 가 "ultralytics 미설치" 를 찍고 검출을 하지 않는다.
export PYTHONPATH=/home/wego/miniconda3/envs/dl_env/lib/python3.10/site-packages:/usr/lib/python3.10/dist-packages:${PYTHONPATH}
export LD_LIBRARY_PATH=/usr/local/cuda-12.6/lib64:/opt/ros/humble/lib:/usr/lib/aarch64-linux-gnu:${LD_LIBRARY_PATH}:/usr/local/TensorRT-10.3.0.26/lib

# 기본은 스택만 띄우고 순찰은 명령으로 시작한다.
# 시연/T-012 에서 전원만 넣고 순찰까지 가려면 ninjatt-patrol.service 의
# Environment="AUTOSTART_PATROL=true" 주석을 푼다.
AUTOSTART_PATROL="${AUTOSTART_PATROL:-false}"
PATROL_TRAJECTORY="${PATROL_TRAJECTORY:-full_patrol}"

exec ros2 launch ninjatt_bringup bringup.launch.py \
    autostart_patrol:="${AUTOSTART_PATROL}" \
    patrol_trajectory:="${PATROL_TRAJECTORY}"
