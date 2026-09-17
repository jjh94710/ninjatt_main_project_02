# NinjaTT - 소화기 순찰 점검 로봇 (WEGO LIMO PRO / ROS 2 Humble)

건물 내 지정 위치의 소화기가 **제자리에 있는지** 자율 순찰하며 점검하는 로봇.

핵심은 "소화기가 보인다"가 아니라 **"기준 위치에서 얼마나 벗어났는가"** 를 재는 것이다.
bounding box 유무만 보면 화면에 보인다는 것밖에 말하지 못하고, 몇 cm 벗어났는지도
사라진 것인지 옮겨진 것인지도 구분할 수 없다.

## 판정 방식 (2단계)

    YOLO bbox -> bbox 중앙 30% depth 중앙값 -> 핀홀 역투영 (카메라 3D 좌표)
      |
      +-- 1순위  표지판 기준 상대측정
      |          벽에 고정된 표지판과 소화기의 수평 거리를 같은 프레임의
      |          카메라 좌표에서 잰다. 로봇이 어디에 어떤 방향으로 서 있든
      |          값이 변하지 않으므로 AMCL 오차가 판정에 들어오지 않는다.
      |
      +-- 2순위  절대 map 좌표
                 TF 로 map 변환 후 등록된 기준 좌표와 XY 거리 비교.
                 표지판이 안 보일 때만 쓴다. AMCL 정확도에 의존한다.

### 왜 상대측정이 1순위인가

이 건물은 남북 약 80 m 의 평행 직선 복도다. 복도 한복판에서는 라이다에 20 m 내내
같은 그림이 보여 AMCL 이 복도 축 방향으로 미끄러진다. 실측 공분산이
std 0.2~0.4 m (최악 0.93 m) 로, 판정 허용오차 0.30 m 를 위치추정 오차가 거의 다 먹는다.

표지판은 벽에 고정되어 움직이지 않는다. 소화기와 표지판을 같은 프레임에서 재면
로봇이 2.8 m 밀려 있어도 두 물체 사이 거리는 그대로다.
단위시험 `test_relative_is_immune_to_robot_pose` 가 이것을 검증한다.

기하 주의: 3D 거리를 쓰면 안 된다. 표지판은 벽 위쪽, 소화기는 바닥이라
세로 성분이 커서 수평 이탈이 묻힌다.

    정상        3D 1.20 m  /  수평 0.0 m
    0.8 m 이탈  3D 1.44 m  /  수평 0.8 m   <- 수평만 봐야 이탈이 드러난다

카메라 optical frame 의 x-z 평면(수평)만 쓴다. 로봇이 회전해도 크기는 보존된다.

## 판정 상태

| 상태 | 의미 | 로봇 행동 |
|---|---|---|
| `OK` | 기준 위치에서 허용오차(기본 0.30 m) 이내 | 짧은 확인음 |
| `DISPLACED` | 검출됐으나 기준에서 이탈 | 음성 경고 + 사진 저장 + 기록 |
| `MISSING` | 소화기 미검출 (거치대/표지판만 존재) | 음성 경고 + 사진 저장 + 기록 |
| `BLOCKED` | 기준 위치 앞이 적치물로 막힘 | 음성 경고 + 사진 저장 + 기록 |
| `UNCERTAIN` | depth 무효 / 관측 프레임 부족 / localization 불량(2순위 판정 시) | 순찰 끝에 **자동 재방문** |
| `SKIPPED` | Nav2 도달 실패 | 기록 후 다음 지점 계속 |

## 시설물 점검 (비상계단 / 비상엘리베이터)

소화기 외에 `STAIR_*`, `ELV_*` waypoint 에서는 **문 앞이 적치물로 막혔는가**를 점검한다.
비상구·비상엘리베이터 앞 적치는 그 자체가 안전 위반이므로 이것만으로 점검이 성립한다.

시설물 종류는 waypoint 로 이미 아는 정보라 비전에 묻지 않는다. 비전(TensorFlow 이진 분류기,
`ninjatt_vision` elevator_exit 노드)은 정상(`clear`) / 비정상(`blocked`) 두 가지만 답하고,
`facility_inspector` 가 관측 구간의 다수결로 판정한다.

    clear  다수  -> OK          정상 안내음
    blocked 다수 -> BLOCKED     음성 경고 + 사진 저장 + 리포트 기록
    갈리거나 프레임 부족 -> UNCERTAIN  순찰 끝에 자동 재방문

지점 정의는 `ninjatt_mission/config/facility_points.yaml` 이고, 분류 모델이 검증되기 전까지는
`enabled: false` 로 두어 순찰이 지나가기만 한다. 실행은 `mission.launch.py enable_facility:=true`.
demo 경로는 `facility_tour` trajectory 다.

## 패키지 구조

| 패키지 | 빌드 | 역할 |
|---|---|---|
| `ninjatt_interfaces` | ament_cmake | msg 5 / srv 2 / action 2 |
| `ninjatt_navigation` | ament_cmake | SLAM, 지도, Nav2 파라미터, waypoints/trajectories |
| `ninjatt_vision` | ament_python | YOLO 검출 + depth/TF 3D 좌표 추정 |
| `ninjatt_mission` | ament_python | 순찰 상태 머신, 제자리 판정, 리포트 |
| `ninjatt_audio` | ament_python | 음성 안내 / 효과음 |
| `ninjatt_bringup` | ament_cmake | 통합 실행, 초기위치 자동설정, systemd |
| `ninjatt_utils` | ament_python | 공통 경로 헬퍼 |

## 인터페이스 명세 (IS 문서용)

**Topic**
| 이름 | 타입 | 발행 |
|---|---|---|
| `/ninjatt/detections` | `DetectionArray` | yolo_detector |
| `/ninjatt/inspection_result` | `ExtinguisherStatus` | inspector |
| `/ninjatt/mission_state` | `MissionState` | mission_manager |
| `/ninjatt/audio/play` | `std_msgs/String` | mission_manager, inspector |
| `/ninjatt/detections/debug_image` | `sensor_msgs/Image` | yolo_detector |


구독: `inspector` 는 `/amcl_pose` (`PoseWithCovarianceStamped`) 를 받아 판정 직전 localization
품질을 확인한다. 공분산이 임계값을 넘으면 판정을 `UNCERTAIN` 으로 보류하고 순찰 끝에 재방문한다.

**Service**
| 이름 | 타입 | 서버 |
|---|---|---|
| `/ninjatt/vision/enable` | `std_srvs/SetBool` | yolo_detector |
| `/ninjatt/teach_point` | `TeachPoint` | point_teacher |

**Action**
| 이름 | 타입 | 서버 |
|---|---|---|
| `/patrol` | `Patrol` | mission_manager |
| `/inspect_point` | `InspectPoint` | inspector |
| `/inspect_facility` | `InspectPoint` | facility_inspector |
| `/navigate_to_pose` | `NavigateToPose` | Nav2 |

## 빌드

평소에는 우리 패키지만 빌드한다. 벤더 패키지 300여 개를 매번 다시 빌드할 이유가 없다.

    cd ~/wego_ws
    colcon build --symlink-install --packages-select-regex '^ninjatt_'
    source install/setup.bash

전체 빌드가 필요한 경우
  * 워크스페이스를 처음 세팅할 때
  * 벤더 패키지를 새로 받았거나 바뀌었을 때
  * install/ 을 지웠을 때

    cd ~/wego_ws
    rosdep install --from-paths src --ignore-src -r -y
    colcon build --symlink-install
    source install/setup.bash

## 실행

    # 전체 (전원 인가 후 자동 실행과 동일한 경로)
    # base/센서/EKF(wego teleop_launch.py) 까지 포함하므로 teleop_launch.py 를 따로 띄우지 말 것
    ros2 launch ninjatt_bringup bringup.launch.py

    # 인자 (기본값)
    #   use_rviz:=false              모니터를 연결했으면 true
    #   camera_degree:=0.0           카메라 pitch [rad] (wego camera_tilt 의 degree)
    #   vision_start_enabled:=true   false 면 첫 점검이 UNCERTAIN 이 나기 쉽다
    #   autostart_patrol:=false      true 면 기동 20 초 뒤 순찰 자동 출발
    #   patrol_trajectory:=full_patrol

    # 전원 인가 후 자동 실행 (systemd, 사용자 wego / ~/wego_ws 기준)
    sudo cp src/ninjatt_bringup/systemd/ninjatt-patrol.service /etc/systemd/system/
    sudo systemctl daemon-reload && sudo systemctl enable --now ninjatt-patrol
    journalctl -u ninjatt-patrol -f

    # 음성 볼륨 (HDMI 에는 볼륨이 없어 softvol 장치를 쓴다. 한 번만)
    cat src/ninjatt_audio/alsa/asoundrc >> ~/.asoundrc
    aplay -D ninjatt_speaker src/ninjatt_audio/sounds/alert_abnormal.wav
    amixer -c 1 sset 'NinjaTT Speaker' 180 && sudo alsactl store

    # 순찰 시작
    ros2 action send_goal /patrol ninjatt_interfaces/action/Patrol \
        "{trajectory_name: 'full_patrol', recheck_abnormal: true}" --feedback

    # 단일 지점만 점검 (T-009 / T-010 반복시험용)
    ros2 action send_goal /inspect_point ninjatt_interfaces/action/InspectPoint \
        "{point_id: 'FE-01', observe_duration_s: 3.0, save_image_on_abnormal: true}"

## Waypoint 기록 (필수 요건 20개)

RViz 로 목표점을 클릭하지 말고, 로봇을 실제 그 자리에 세운 뒤 기록한다.
점검지점 waypoint 는 "소화기가 depth 에 잘 잡히는 실제 자세"여야 하기 때문이다.

    # 터미널 A: base + 센서 + EKF (/odom, /scan, /camera/*, /odometry/filtered)
    #   이름과 달리 키보드 조작 노드는 없다. 카메라/EKF 를 따로 또 띄우지 말 것
    ros2 launch wego teleop_launch.py

    # 터미널 B: Nav2 + 지도 (localization 이 살아 있어야 한다. RViz 에서 초기위치 지정)
    ros2 launch ninjatt_navigation navigation.launch.py

    # 터미널 C: 기록
    ros2 run ninjatt_mission waypoint_recorder

bringup.launch.py 가 떠 있는 상태라면 A·B 는 이미 실행 중이므로 C 만 띄운다.

터미널 C 프롬프트가 현재 pose 와 localization 품질을 계속 보여준다.
로봇을 세우고 이름만 치면 그 순간 pose 가 즉시 파일에 저장된다.

    [x=3.42 y=-1.18 yaw=90도 | loc:ok] > FE01_STAND 1층 현관 소화기
    [x=3.42 y=-1.18 yaw=90도 | loc:ok] > teach FE-01
    [x=3.42 y=-1.18 yaw=90도 | loc:ok] > list

기본은 localization 이 불안정해도 기록을 막지 않는다 (프롬프트에 cov 값만 보인다).
기록한 자리로 Nav2 가 잘 돌아가는지(`waypoint_goto`)로 판단하는 편이 빠르기 때문이다.
불안정할 때 경고하고 1회 거부하게 하려면 `cov_gate` 를 켠다.
같은 이름을 다시 입력하거나 `!이름` 으로 입력하면 강제로 기록한다.

    ros2 run ninjatt_mission waypoint_recorder --ros-args -p cov_gate:=true

    cp ~/ninjatt_waypoints.yaml src/ninjatt_navigation/config/waypoints.yaml

지도를 다시 만들면 좌표계가 바뀐다. 그때는 이 절차를 통째로 다시 돌리면 된다.

## 기준값 티칭 (추측 숫자 금지)

한 번의 티칭으로 두 값을 동시에 잰다.

    ros2 launch ninjatt_mission mission.launch.py enable_teacher:=true
    # 정상 상태 소화기 앞에 로봇을 세운 뒤
    ros2 service call /ninjatt/teach_point ninjatt_interfaces/srv/TeachPoint \
        "{point_id: 'fe_1', observe_duration_s: 5.0, append_to_file: true}"

출력 예:

    GOOD  절대 x=-4.21 y=-1.48 z=0.20 stddev=0.021 m samples=47
          |  표지판 기준 수평 0.0834 m (짝지어진 프레임 44, stddev 0.0121 m)

`~/ninjatt_taught_points.yaml` 의 값을 `config/inspection_points.yaml` 로 옮긴다.

  * `expected_sign_offset_m` — 1순위 판정 기준. 소화기가 표지판 바로 아래면 0 에 가깝다
  * `expected_object` — 2순위 판정용 절대 map 좌표

두 stddev 모두 **0.05 m 이하**여야 한다. 넘으면 로봇을 더 정면으로/가깝게 세우고 재티칭한다.

`expected_sign_offset_m` 이 `null` 이면 상대측정을 건너뛰고 절대좌표로만 판정한다.

## 단위시험 (로봇 없이 PC 에서)

    cd ~/ninjatt_ws && colcon test --packages-select ninjatt_mission ninjatt_vision
    colcon test-result --verbose

    # 또는 pytest 직접
    python3 -m pytest src/ninjatt_mission/test src/ninjatt_vision/test -v

## 리포트

순찰 종료 시 `~/ninjatt_reports/` 에 json / csv / html 로 저장된다.
Wi-Fi 와 무관하게 Jetson 로컬에 항상 남는다.

## 진행 상황

완료

- [x] 패키지 골격 / 인터페이스 정의
- [x] 지도 SLAM + GIMP 편집 (`ninjatt_raw` / `ninjatt_service` 구분 관리)
- [x] 벤더 패키지를 의존성으로 쓰는 구조로 이관 (벤더 파일 무수정)
- [x] YOLO 데이터셋 173장 라벨링 (3클래스) 및 학습
- [x] 실기 검출 확인 (소화기 0.90 / 받침대 0.89)
- [x] 표지판 기준 상대측정 판정 (AMCL 오차 우회)
- [x] waypoint 17개 기록 (소화기 `fe_*` 12 + 비상계단/엘리베이터 4 + `WP_HOME`)
- [x] TensorRT 변환 (`models/ninjatt_yolo11n.engine`, vision 런치 기본 모델)
- [x] 기준값 티칭 `fe_1` ~ `fe_4` (절대좌표)

남은 것

- [ ] `config/waypoints.yaml` 20개까지 채우기 (현재 17개, waypoint_recorder 사용)
- [ ] `config/inspection_points.yaml` 티칭으로 기준값 채우기 (`fe_5`~`fe_14` 8곳 미티칭·비활성, 표지판 상대측정은 전 지점 null)
- [ ] `config/nav2_params.yaml` 실측 튜닝 (`xy_goal_tolerance` 를 T-003 3 cm 기준으로)
- [ ] `max_cov_xy` / `max_cov_yaw` 실측 후 조정
- [x] `bringup.launch.py` 에 base 포함 (limo_bringup 은 없는 패키지라 wego teleop_launch.py 로 대체)
- [ ] systemd 실기 확인 (wego / ~/wego_ws 로 수정함. 부팅 후 초기위치·자동출발 타이밍 검증)
- [ ] 반복시험 (T-002 / T-003 / T-009 / T-010 / T-014)
