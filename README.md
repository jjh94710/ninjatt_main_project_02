# NinjaTT - 소화기 순찰 점검 로봇 (WEGO LIMO PRO / ROS 2 Humble)

건물 내 지정 위치의 소화기가 **제자리에 있는지** 자율 순찰하며 점검하는 로봇.

핵심은 "소화기가 보인다"가 아니라 **"등록된 기준 map 좌표에서 얼마나 벗어났는가"** 를
재는 것이다. YOLO bounding box -> depth 중앙값 -> 핀홀 역투영 -> TF(map) 변환 -> 좌표 비교.

## 판정 상태

| 상태 | 의미 | 로봇 행동 |
|---|---|---|
| `OK` | 기준 좌표 허용오차(기본 0.30 m) 이내 | 짧은 확인음 |
| `DISPLACED` | 검출됐으나 기준에서 이탈 | 음성 경고 + 사진 저장 + 기록 |
| `MISSING` | 소화기 미검출 (거치대/표지판만 존재) | 음성 경고 + 사진 저장 + 기록 |
| `BLOCKED` | 기준 위치 앞이 적치물로 막힘 | 음성 경고 + 사진 저장 + 기록 |
| `UNCERTAIN` | depth 무효 / 관측 프레임 부족 / **localization 불량** | 순찰 끝에 **자동 재방문** |
| `SKIPPED` | Nav2 도달 실패 | 기록 후 다음 지점 계속 |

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
    ros2 launch ninjatt_bringup bringup.launch.py

    # 순찰 시작
    ros2 action send_goal /patrol ninjatt_interfaces/action/Patrol \
        "{trajectory_name: 'full_patrol', recheck_abnormal: true}" --feedback

    # 단일 지점만 점검 (T-009 / T-010 반복시험용)
    ros2 action send_goal /inspect_point ninjatt_interfaces/action/InspectPoint \
        "{point_id: 'FE-01', observe_duration_s: 3.0, save_image_on_abnormal: true}"

## Waypoint 기록 (필수 요건 20개)

RViz 로 목표점을 클릭하지 말고, 로봇을 실제 그 자리에 세운 뒤 기록한다.
점검지점 waypoint 는 "소화기가 depth 에 잘 잡히는 실제 자세"여야 하기 때문이다.

    # 터미널 A: Nav2 + 지도 (localization 이 살아 있어야 한다)
    ros2 launch ninjatt_navigation navigation.launch.py

    # 터미널 B: 조작
    ros2 launch limo_bringup limo_teleop.launch.py     # 팀 환경에 맞게

    # 터미널 C: 기록
    ros2 run ninjatt_mission waypoint_recorder

터미널 C 프롬프트가 현재 pose 와 localization 품질을 계속 보여준다.
로봇을 세우고 이름만 치면 그 순간 pose 가 즉시 파일에 저장된다.

    [x=3.42 y=-1.18 yaw=90도 | loc:ok] > FE01_STAND 1층 현관 소화기
    [x=3.42 y=-1.18 yaw=90도 | loc:ok] > teach FE-01
    [x=3.42 y=-1.18 yaw=90도 | loc:ok] > list

localization 이 불안정하면 경고하고 1회 거부한다 (오차를 그대로 굳히지 않기 위해).
같은 이름을 다시 입력하면 강제로 기록한다.

    cp ~/ninjatt_waypoints.yaml src/ninjatt_navigation/config/waypoints.yaml

지도를 다시 만들면 좌표계가 바뀐다. 그때는 이 절차를 통째로 다시 돌리면 된다.

## 기준 좌표 티칭 (추측 숫자 금지)

    ros2 launch ninjatt_mission mission.launch.py enable_teacher:=true
    # 정상 상태 소화기 앞에 로봇을 세운 뒤
    ros2 service call /ninjatt/teach_point ninjatt_interfaces/srv/TeachPoint \
        "{point_id: 'FE-01', observe_duration_s: 5.0, append_to_file: true}"
    # -> ~/ninjatt_taught_points.yaml 의 값을
    #    src/ninjatt_mission/config/inspection_points.yaml 로 옮긴다
    # stddev_m 이 0.05 를 넘으면 자세를 고쳐 재티칭할 것

## 단위시험 (로봇 없이 PC 에서)

    cd ~/ninjatt_ws && colcon test --packages-select ninjatt_mission ninjatt_vision
    colcon test-result --verbose

    # 또는 pytest 직접
    python3 -m pytest src/ninjatt_mission/test src/ninjatt_vision/test -v

## 리포트

순찰 종료 시 `~/ninjatt_reports/` 에 json / csv / html 로 저장된다.
Wi-Fi 와 무관하게 Jetson 로컬에 항상 남는다.

## 남은 TODO

- [ ] `config/waypoints.yaml` 좌표 20개 실측 입력 (waypoint_recorder 사용)
- [ ] `config/inspection_points.yaml` 기준 좌표 티칭으로 채우기
- [ ] `config/nav2_params.yaml` 생성 및 실측 튜닝 (config/nav2_params.README.md 참고)
- [ ] `max_cov_xy` / `max_cov_yaw` 실측 후 조정 (긴 복도에서 실제 공분산을 재고 정할 것)
- [ ] YOLO 데이터셋 촬영/라벨링 -> `ninjatt_vision/models/` 에 모델 배치
- [ ] 카메라 토픽 이름 실기 확인 후 `vision_params.yaml` 수정
- [ ] `bringup.launch.py` 의 limo_bringup include 활성화
- [ ] systemd 경로/사용자명 실기 확인
