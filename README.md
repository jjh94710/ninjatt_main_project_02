> **포트폴리오용 사본입니다.** 원본은 수업 조직 저장소 `unitydt-ros2-class2-2026/ninjatt_main_project_02`(비공개)이며, 커밋 이력을 그대로 옮겼습니다. 아래 목차 위의 원본 저장소 링크는 비공개라 열리지 않습니다.
>
> | 항목 | 내용 |
> |---|---|
> | 기간 | 2026.09 (본인 커밋 2026-09-08 ~ 09-18) |
> | 기여 | 본인 커밋 69 / 전체 108 |
> | 담당 | 순찰 미션과 점검지점 티칭, 비전 추론 배포, 음성 안내, 기동 스크립트 |
> | 주요 작업 | 소화기·비상구 점검지점 fe_5~fe_14 좌표 티칭과 순찰 측정 평균으로 보정(빈 곳을 찍어 MISSING 오탐이 나던 지점 재기록) · 방-복도 통로 경유점 추가로 순찰 경로 구성 · 엘리베이터·비상구 분류를 TensorRT engine 으로 실행, Orin Nano OOM 대응으로 컨텍스트 1개만 사용 · 안내 음성 wav 14개와 LIMO 스피커 출력 경로·볼륨 설정 · systemd 기동 시 ultralytics·TensorRT 경로 설정 · launch 인자 범위를 닫아 Nav2 파라미터 오염 수정 |
>
> 공동 작성자: akmoon728(37커밋), phono34(2커밋).

# ninjatt_main_project_02
NinjaTT팀의 Wego Limo 로봇 애플리케이션 실행에 사용되는 저장소이다.
[GitHub 저장소 이동](https://github.com/unitydt-ros2-class2-2026/ninjatt_main_project_02/tree/main)

---
# 목차
> [1. 프로젝트 소개](#1-프로젝트-소개) <br />
  [2. 프로젝트 목적](#2-프로젝트-목적) <br />
  [3. 서비스 시나리오](#3-서비스-시나리오) <br />
  [4. 하드웨어 구성](#4-하드웨어-구성) <br />
  [5. 소프트웨어 구성](#5-소프트웨어-구성) <br />
  [6. 시스템 아키텍처](#6-시스템-아키텍처) <br />
  [7. ROS2 패키지 구조](#7-ros2-패키지-구조) <br />
  [8. Topic / Service /Action](#8-topic--service--action) <br />
  [9. 설치 방법](#9-설치-방법) <br />
  [10. Build 방법](#10-build-방법) <br />
  [11. 실행 방법](#11-실행-방법) <br />
  [12. 자동 실행 방법](#12-자동-실행-방법) <br />
  [13. 지도](#13-지도) <br />
  [14. Waypoint 설명](#14-waypoint-설명) <br />
  [15. Trajectory 설명](#15-trajectory-설명) <br />
  [16. YOLO 모델](#16-yolo-모델) <br />
  [17. TensorFlow 모델](#17-tensorflow-모델-시설물-적치물-분류) <br />
  [18. Nav2 설정](#18-nav2-설정) <br />
  [19. 시험 결과](#19-시험-결과) <br />
  [20. 알려진 문제](#20-알려진-문제) <br />
  [21. 팀원 및 역할](#21-팀원-및-역할) <br />
  [22. 시연 영상](#22-시연-영상) <br />
---
# 1. 프로젝트 소개
NinjaTT - 시설안전 순찰 로봇 (WEGO LIMO PRO / ROS 2 Humble)

본 서비스는 WEGO LIMO가 사전 지도화된 건물 20층을 자율주행하며, 소화전 주변의 소화기 배치 상태와
엘리베이터·화물용 엘리베이터·비상구 전면의 통행 장애물을 점검하는 시설안전 지원 서비스다.
사전 등록된 점검 경유점(waypoint)을 순회하며, 소화전 위치에서는 소화기 배치 상태를, 엘리베이터·비상구
앞에서는 통행 장애물 유무를 확인한다.
본 서비스의 탐지 결과는 시설 관리자의 현장 점검·조치를 돕는 보조 정보이며, 법정 소방설비
점검·검사나 최종 안전 판정을 대체하지 않는다.

---
# 2. 프로젝트 목적
- 소방시설(소화기) 점검을 사람이 매번 순회하는 대신 로봇이 대신 수행하여 점검 누락·오차를 줄인다.
- 단순 존재 유무 검출이 아니라 **cm 단위 이탈 거리**를 측정해 `OK / 이동됨(DISPLACED) / 누락(MISSING) / 통로 막힘(BLOCKED)` 을 구분한다. bounding box 유무만 보면 화면에 보인다는 것밖에 말하지 못하고, 몇 cm 벗어났는지 혹은 사라진 것인지 옮겨진 것인지도 구분할 수 없기 때문이다.
- 엘리베이터·비상구 전면 통행로에 장애물(적치물)이 있는지 함께 점검해, 소화기뿐 아니라 피난 경로
  확보 여부까지 상시 확인한다.
- 실내 환경 특성상 AMCL 위치추정 오차가 커지는 구간(남북 약 80 m 의 평행 직선 복도)에서도
  흔들리지 않는 판정 방식(표지판 기준 상대측정)을 확보한다.
- Wi-Fi 유무와 무관하게 로봇 로컬(Jetson)에 점검 리포트를 항상 남긴다.
- 전원 인가만으로 로봇이 스스로 초기 위치를 잡고 순찰을 시작할 수 있게 한다(무인 운영).

---
# 3. 서비스 시나리오
1. **전원 인가** — systemd(`ninjatt-patrol.service`)가 부팅과 동시에 전체 시스템을 자동 실행하고,
   `WP_HOME` 좌표로 초기 pose 를 자동 설정한다.
2. **순찰 시작** — `/patrol` 액션 호출(수동) 또는 `autostart_patrol:=true`(기동 20초 후 자동)로
   등록된 trajectory(예: `full_patrol`)를 따라 순서대로 이동한다.
3. **지점 도착 및 점검** — 각 waypoint 도착 시 `/inspect_point` 액션이 실행된다. YOLO 로 소화기/받침대/
   표지판을 검출하고, depth + TF 로 카메라 좌표계의 3D 위치를 추정한다.
4. **판정(2단계)**
   - 1순위: 벽에 고정된 표지판과 소화기의 수평 거리를 같은 프레임에서 비교(표지판 기준 상대측정) — 로봇 위치추정 오차의 영향을 받지 않는다.
   - 2순위: 표지판이 안 보일 때만 절대 map 좌표(TF 변환 후 좌표 비교)로 판정한다.
5. **이상 대응** — `DISPLACED`/`MISSING`/`BLOCKED` 판정 시 음성 경고 + 현장 사진 저장 + 기록을 수행한다.
   `UNCERTAIN`(관측 부족/위치추정 불량)은 그 자리에서 재시도하지 않고 순찰 끝에 자동 재방문한다.
   이동이 막히면 Nav2 복구 동작 후 후진(`stuck_backup`)·재출발을 시도하고, 그래도 `nav_retry_count`
   (기본 3회)까지 실패하면 `SKIPPED`로 기록하고 다음 지점으로 넘어간다.
6. **리포트 저장** — 순찰 종료 시 `~/ninjatt_reports/` 에 json/csv/html 형식으로 결과가 저장된다.
   Wi-Fi 연결 여부와 무관하게 Jetson 로컬에 기록되므로, 통신이 끊겨도 순찰과 기록은 계속된다.
7. **시설물 점검(선택)** — `STAIR_*`/`ELV_*` waypoint 도착 시에는 좌표 판정 대신 "문 앞이
   적치물로 막혔는가"만 이진 분류(`clear`/`blocked`)로 확인한다. `OK`/`BLOCKED`/`UNCERTAIN`
   동일한 대응 경로(음성·사진·기록)를 그대로 탄다. 자세한 내용은
   [14. Waypoint 설명](#14-waypoint-설명), [20. 알려진 문제](#20-알려진-문제) 참고.

---
# 4. 하드웨어 구성
| 구성 | 설명 | 관련 패키지 |
|---|---|---|
| **WEGO LIMO PRO** | 모바일 베이스 (Ackermann / Mecanum 조향 겸용) | `limo_base`, `limo_description`, `wego` |
| **YDLidar (2D)** | SLAM / AMCL / 장애물 인식용 라이다 | `ydlidar_ros2_driver` |
| **Orbbec Depth 카메라** | RGB-D — YOLO 검출 입력 및 depth 기반 3D 좌표 추정 | `OrbbecSDK_ROS2` |
| **WitMotion IMU** | 자세 추정, EKF 융합 입력 | `witmotion_ros2` |
| **리프트 메커니즘** | mono / dual lift 제어 | `lift_ctr` |
| **온보드 컴퓨터 (Jetson Orin Nano)** | ROS 2, Nav2, YOLO/TensorRT 추론, Mission Manager, Audio 등 전체 스택 실행 | — |
| **스피커** | 순찰/점검 음성 안내 및 경고음 출력 | `ninjatt_audio` |
<br />

![WegoLimo 로봇 외관](./doc/visual/wegolimo_collage2.png) <br />
> ***Wego Limo 모바일 로봇:*** <br />
  *디폴트 세팅에서 WitMotion IMU 센서가 별도 추가되었다.*

---
# 5. 소프트웨어 구성

| 구성 | 설명 |
|---|---|
| **OS / 미들웨어** | Ubuntu 22.04, ROS 2 Humble |
| **Navigation** | Nav2 (경로계획/제어) + AMCL (localization) |
| **SLAM** | `slam_toolbox` (online async) — 벤더 제공 Cartographer 설정도 워크스페이스에 존재(`wego/config/limo_lds_2d.lua`) |
| **Localization 보조** | `robot_localization` (EKF, odom/IMU 융합) |
| **좌표 변환** | `tf2` — 카메라 프레임 ↔ map 프레임 변환, 소화기 3D 좌표 추정 및 표지판 기준 상대측정의 기반 |
| **비전/딥러닝** | **YOLOv11** (Ultralytics) — 학습 `.pt`, 배포 TensorRT `.engine`, 동일 인터페이스로 로드<br/> **TensorFlow** — 학습 `.h5`, 배포 TensorRT `.engine`, TF/Keras 이진 분류(`clear`/`blocked`) |
| **이미지 처리** | OpenCV / `cv_bridge` |
| **빌드** | colcon, `ament_cmake` / `ament_python` 혼용 |
| **자동 실행** | systemd |

---
# 6. 시스템 아키텍처

```mermaid
flowchart TB
    subgraph BU["ninjatt_bringup"]
        L[bringup.launch.py]
    end

    subgraph BASE["베이스/센서 (wego, limo_ros2 등 vendor)"]
        LID[YDLidar]
        CAM[Orbbec Depth Camera]
        IMU[WitMotion IMU]
        EKF[robot_localization EKF]
    end

    subgraph NAV["ninjatt_navigation"]
        SLAM[slam_toolbox]
        N2["Nav2 + AMCL<br/>(ninjatt_service map)"]
    end

    subgraph VIS["ninjatt_vision"]
        YOLO[yolo_detector_node<br/>YOLO + depth/TF 3D 추정]
        FAC["elevator_exit_detector<br/>적치물 clear/blocked 분류<br/>(TensorFlow 분류기)"]
    end

    subgraph MIS["ninjatt_mission"]
        MM["mission_manager_node<br/>/patrol action"]
        INS["inspector_node<br/>/inspect_point action"]
        FINS["facility_inspector_node<br/>/inspect_facility action (선택)"]
        JUDGE["판정 상태<br/>OK/DISPLACED/MISSING/BLOCKED/UNCERTAIN"]
    end

    subgraph AUD["ninjatt_audio"]
        A[audio_node]
    end

    REPORT[("~/ninjatt_reports\n(json/csv/html)")]

    L --> LID & CAM & IMU & N2 & YOLO & MM & A
    IMU --> EKF
    EKF --> N2
    LID --> N2
    CAM --> YOLO
    CAM --> FAC
    MM -- "이동 목표" --> N2
    MM -- "/inspect_point 액션 (도착 후)" --> INS
    MM -- "/inspect_facility 액션 (도착 후, 선택)" --> FINS
    N2 -- "/amcl_pose" --> INS
    YOLO -- "/ninjatt/detections" --> INS
    FAC -- "/ninjatt/vision/elevator_exit/result" --> FINS
    INS --> JUDGE
    FINS --> JUDGE
    JUDGE -- "판정 결과" --> MM
    MM -- "/ninjatt/audio/play" --> A
    MM --> REPORT
```

---
# 7. ROS2 패키지 구조

위 표/트리는 팀이 직접 개발한 패키지(`ninjatt_*`)만 정리한 것이다. 워크스페이스에는 이 외에
로봇 제조사/커뮤니티 제공 **벤더 패키지**(`limo_ros2`, `wego`, `wego_2d_nav`, `ydlidar_ros2_driver`,
`witmotion_ros2`, `OrbbecSDK_ROS2`, `robot_localization` 등)가 함께 포함되어 있으며, 이 패키지들은
파일을 직접 수정하지 않고 launch 에서 include 하여 의존성으로만 사용한다.

## 7-1. 테이블 요약
| 패키지 | 빌드 | 역할 |
|---|---|---|
| `ninjatt_bringup` | ament_cmake | 통합 실행, 초기위치 자동설정, systemd |
| `ninjatt_navigation` | ament_cmake | SLAM, 지도, Nav2 파라미터, waypoints/trajectories |
| `ninjatt_interfaces` | ament_cmake | msg 5 / srv 2 / action 2 |
| `ninjatt_vision` | ament_python | YOLO 검출 + depth/TF 3D 좌표 추정, 시설물 적치물 분류 |
| `ninjatt_mission` | ament_python | 순찰 상태 머신, 제자리 판정, 시설물 적치물 점검, 리포트 |
| `ninjatt_audio` | ament_python | 음성 안내 / 효과음 |
| `ninjatt_utils` | ament_python | 공통 경로 헬퍼 |

## 7-2. 트리 구조 (핵심 노드 상세)
```text
ninjatt_ws/
└── src/
    ├── ninjatt_bringup/                       # 전체 시스템 통합 실행 및 자동 실행 스크립트
    │   ├── launch/bringup.launch.py              # base→Nav2→초기위치→vision→mission+audio 순차 기동
    │   ├── scripts/set_initial_pose.py           # WP_HOME 좌표로 초기 pose 자동 발행
    │   ├── config/system.yaml                    # 초기 pose 좌표/공분산 설정
    │   └── systemd/
    │       ├── ninjatt-patrol.service
    │       └── start_patrol.sh                   # PYTHONPATH/LD_LIBRARY_PATH 등 실행 환경 구성
    │
    ├── ninjatt_navigation/                    # SLAM 지도, Nav2 파라미터, Waypoint/Trajectory 설정
    │   ├── launch/
    │   │   ├── slam.launch.py                    # slam_toolbox (Cartographer 설정 병존, 미확정)
    │   │   └── navigation.launch.py              # Nav2 + AMCL
    │   ├── config/
    │   │   ├── nav2_params.yaml                  # Nav2 스택 파라미터
    │   │   ├── waypoints.yaml                    # 명명된 waypoint 정의 (17개)
    │   │   └── trajectories.yaml                 # 순찰 경로 정의 (6종)
    │   └── maps/
    │       └── ninjatt_service.pgm / .yaml       # 실제 주행용 지도
    │
    ├── ninjatt_interfaces/                    # 사용자 정의 msg/srv/action (msg 5 / srv 2 / action 2)
    │   ├── msg/       Detection, DetectionArray, ExtinguisherStatus, InspectionReport, MissionState
    │   ├── srv/       TeachPoint, GetLastReport
    │   └── action/    Patrol, InspectPoint
    │
    ├── ninjatt_vision/                        # YOLO 검출 + depth/TF 3D 좌표 추정, 시설물 적치물 분류
    │   ├── launch/vision.launch.py               # yolo_detector + elevator_exit_detector 실행
    │   ├── config/vision_params.yaml             # YOLO 추론 설정 (모델 경로, conf/iou, depth 스케일)
    │   ├── ninjatt_vision/
    │   │   ├── yolo_detector_node.py             # YOLO 검출 + depth 기반 3D 좌표 추정
    │   │   ├── depth_projector.py                # bbox → depth → 3D 좌표 변환
    │   │   ├── elevator_exit_detector_node.py    # 시설물 적치물(clear/blocked) 분류 노드
    │   │   └── trt_classifier.py                 # TensorRT 분류기 공통 추론 코드
    │   └── models/                               # 배포 모델: ninjatt_yolo11n.*, dl_drive.*
    │
    ├── ninjatt_mission/                       # 순찰 상태 머신, 제자리 판정, 시설물 적치물 점검, 리포트
    │   ├── launch/mission.launch.py              # inspector/mission_manager 실행, enable_facility·enable_teacher 인자
    │   ├── config/
    │   │   ├── inspection_params.yaml            # 판정 임계값·localization 게이트·Nav2 재시도 파라미터
    │   │   ├── inspection_points.yaml            # 소화기 점검지점 12곳 (기준값 티칭 완료)
    │   │   └── facility_points.yaml              # 시설물 점검지점 4곳 (기본 비활성)
    │   └── ninjatt_mission/
    │       ├── mission_manager_node.py           # /patrol 상태머신, 지점 유형 자동 구분 호출
    │       ├── inspector_node.py                 # /inspect_point, 소화기 좌표 판정
    │       ├── inspection_judge.py               # 좌표 이탈 판정 로직 (표지판 상대측정/절대좌표)
    │       ├── facility_inspector_node.py        # /inspect_facility, 적치물 다수결 판정
    │       ├── point_registry.py                 # waypoints/inspection_points/facility_points 로더
    │       └── report_writer.py                  # json/csv/html 리포트 생성
    │
    ├── ninjatt_audio/                         # 음성 안내 / 효과음
    │   ├── ninjatt_audio/audio_node.py           # DEFAULT_PHRASES, aplay 로 지정 오디오 장치 재생
    │   └── sounds/                               # <키>.wav 14개 (TTS 녹음본, README.md에 키 목록)
    │
    └── ninjatt_utils/                         # 공통 경로 헬퍼
        └── ninjatt_utils/ros_paths.py             # share()/report_dir() — 절대경로 대신 패키지 share 기준 경로
```

---
# 8. Topic / Service / Action

## 8-1. **Topic**
| 이름 | 타입 | 발행 |
|---|---|---|
| `/ninjatt/detections` | `DetectionArray` | yolo_detector |
| `/ninjatt/inspection_result` | `ExtinguisherStatus` | inspector, facility_inspector |
| `/ninjatt/mission_state` | `MissionState` | mission_manager |
| `/ninjatt/audio/play` | `std_msgs/String` | mission_manager, inspector, facility_inspector |
| `/ninjatt/detections/debug_image` | `sensor_msgs/Image` | yolo_detector |
| `/ninjatt/vision/elevator_exit/result` | `std_msgs/String` | elevator_exit_detector (추론 프레임마다) |
| `/ninjatt/vision/elevator_exit/stable` | `std_msgs/String` | elevator_exit_detector (최근 vote_window 다수결) |
| `/ninjatt/vision/elevator_exit/debug_image` | `sensor_msgs/Image` | elevator_exit_detector (구독자 있을 때만) |

> 노드/토픽 이름은 `elevator_exit`이지만, 기본으로 로드되는 모델은 더 이상 elevator/emergency_exit/other
> 3클래스 분류가 아니라 `clear`/`blocked` 적치물 이진 분류다 (파이프라인을 그대로 재사용하면서 모델만
> 교체됨). 자세한 배경은 [17. TensorFlow 모델](#17-tensorflow-모델-시설물-적치물-분류) 참고.

구독: `inspector` 는 `/amcl_pose`(`PoseWithCovarianceStamped`)를 받아 판정 직전 localization 품질을
확인한다. 공분산이 임계값(`max_cov_xy`, `max_cov_yaw`)을 넘으면 판정을 `UNCERTAIN` 으로 보류하고
순찰 끝에 재방문한다.

## 8-2. **Service**
| 이름 | 타입 | 서버 |
|---|---|---|
| `/ninjatt/vision/enable` | `std_srvs/SetBool` | yolo_detector |
| `/ninjatt/vision/elevator_exit/enable` | `std_srvs/SetBool` | elevator_exit_detector |
| `/ninjatt/teach_point` | `TeachPoint` | point_teacher |

## 8-3. **Action**
| 이름 | 타입 | 서버 |
|---|---|---|
| `/patrol` | `Patrol` | mission_manager |
| `/inspect_point` | `InspectPoint` | inspector |
| `/inspect_facility` | `InspectPoint` (타입 동일) | facility_inspector — 시설물(`STAIR_*`/`ELV_*`) 적치물 점검, 기본 비활성 |
| `/navigate_to_pose` | `NavigateToPose` | Nav2 |
| `/backup` | `nav2_msgs/action/BackUp` | Nav2 — mission_manager가 클라이언트로 사용(막혔을 때 `stuck_backup` 후진) |

---
# 9. 설치 방법

**전제 조건**: Ubuntu 22.04 + ROS 2 Humble (로봇: Jetson / 개발·시험: PC 모두 가능)

```bash
mkdir -p ~/wego_ws/src && cd ~/wego_ws/src
git clone <repository-url> .
git checkout develop/hun          # 현재 개발이 진행 중인 브랜치

cd ~/wego_ws
rosdep install --from-paths src --ignore-src -r -y

# YOLO 추론 (.pt / TensorRT .engine 을 동일 인터페이스로 로드)
pip3 install ultralytics
```

TensorRT `.engine` 변환은 반드시 실제로 구동할 Jetson 위에서 수행해야 한다(PC 에서 만든 engine 은
호환되지 않는다). 자세한 내용은 [16. YOLO 모델](#16-yolo-모델), [17. TensorFlow 모델](#17-tensorflow-모델-시설물-적치물-분류) 참고.

---
# 10. Build 방법

평소에는 팀이 개발한 패키지만 빌드한다. 벤더 패키지 300여 개를 매번 다시 빌드할 이유가 없다.

```bash
cd ~/wego_ws
colcon build --symlink-install --packages-select-regex '^ninjatt_'
source install/setup.bash
```

전체 빌드가 필요한 경우
- 워크스페이스를 처음 세팅할 때
- 벤더 패키지를 새로 받았거나 바뀌었을 때
- `install/` 을 지웠을 때

```bash
cd ~/wego_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

---
# 11. 실행 방법

```bash
# 전체 (전원 인가 후 자동 실행과 동일한 경로)
# base/센서/EKF(wego teleop_launch.py) 까지 포함하므로 teleop_launch.py 를 따로 띄우지 말 것
ros2 launch ninjatt_bringup bringup.launch.py

# 인자 (기본값)
#   use_rviz:=false              모니터를 연결했으면 true
#   camera_degree:=0.0           카메라 pitch [rad] (wego camera_tilt 의 degree)
#   vision_start_enabled:=true   false 면 첫 점검이 UNCERTAIN 이 나기 쉽다
#   autostart_patrol:=false      true 면 기동 20 초 뒤 순찰 자동 출발
#   patrol_trajectory:=full_patrol

# 순찰 시작
ros2 action send_goal /patrol ninjatt_interfaces/action/Patrol \
    "{trajectory_name: 'full_patrol', recheck_abnormal: true}" --feedback

# 단일 지점만 점검 (반복시험용)
ros2 action send_goal /inspect_point ninjatt_interfaces/action/InspectPoint \
    "{point_id: 'FE-01', observe_duration_s: 3.0, save_image_on_abnormal: true}"

# 시설물(비상계단/엘리베이터) 점검을 켜려면 vision + mission 양쪽 인자를 모두 켜야 한다
# (bringup.launch.py 는 이 둘을 아직 전달하지 않는다 — 20. 알려진 문제 참고)
ros2 launch ninjatt_vision vision.launch.py elevator_exit:=true
ros2 launch ninjatt_mission mission.launch.py enable_facility:=true
ros2 action send_goal /inspect_facility ninjatt_interfaces/action/InspectPoint \
    "{point_id: 'ELV_01', observe_duration_s: 4.0, save_image_on_abnormal: true}"
```

---
# 12. 자동 실행 방법

전원 인가 후 자동 실행은 systemd 로 구성한다 (`ninjatt-patrol.service`, 사용자 `wego` / `~/wego_ws` 기준).

```bash
sudo cp src/ninjatt_bringup/systemd/ninjatt-patrol.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now ninjatt-patrol
journalctl -u ninjatt-patrol -f
```

- `ExecStart` 는 `start_patrol.sh` 를 실행하며, 기동 시 `set_initial_pose` 노드가 `system.yaml` 에 설정된
  `WP_HOME` 좌표로 초기 pose 를 자동 발행한다(로봇은 항상 이 자리에서 켜진다는 것이 전제).
- 전원만 넣고 순찰까지 자동 출발하게 하려면 서비스 파일의 `AUTOSTART_PATROL=true` /
  `PATROL_TRAJECTORY=full_patrol` 환경변수 주석을 해제한다.
- `start_patrol.sh`는 `PYTHONPATH`/`LD_LIBRARY_PATH`를 직접 export한다 — systemd는 `~/.bashrc`를
  읽지 않아서, 이게 없으면 conda 환경의 `ultralytics`를 못 찾아 YOLO 검출이 조용히 동작하지 않는다.
- 실패 시 5초 후 자동 재시작(`Restart=on-failure`).

---
# 13. 지도

![main service map](./doc/visual/map_service_main.gif)
> 전체 층 도면과 서비스 주행 맵(`ninjatt_service`)

| 파일 | 용도 | 수정 |
|---|---|---|
| `ninjatt_raw.pgm` / `.yaml` | SLAM 원본 | **하지 않음** |
| `ninjatt_service.pgm` / `.yaml` | 실제 주행용 (GIMP 편집본) | 필요 시 |

- 해상도: 1273 x 1677 px @ 0.05 m/px → 63.7 m x 83.9 m, origin `[-36.60, -20.30, 0]`
- 다른 팀 지도 재사용 금지 — NinjaTT 가 직접 SLAM 한 지도만 사용한다.
- 원본 → 서비스용 편집 내역: SLAM 아티팩트(움직이는 사람/유리 반사로 생긴 줄무늬·잡점) 제거,
  벽 직선화, 방 내부 unknown(회색 205) 처리, 강의실 입구에 가벽을 그려 주행금지 처리.
  편집 전후 bounding box 비교로 좌표계 shift 없음을 확인했다.
- `free_thresh` 는 반드시 **0.196** 이어야 한다 (회색 205 → occ 0.19608, ROS 표준값 0.196 에 딱 걸려
  UNKNOWN 처리됨). 원본 `map_merged.yaml` 의 0.25 는 오류였다. RViz 에서 건물 바깥/방 내부가
  청록색(unknown)으로 보이면 정상, 흰색(free)이면 아직 0.25 인 것이다.

지도 저장:
```bash
ros2 run nav2_map_server map_saver_cli -f ninjatt_raw
```

---
# 14. Waypoint 설명

## 14-1. Waypoint 등록
RViz 로 목표점을 클릭하지 않고, 로봇을 실제 그 자리에 세운 뒤 기록한다. 점검지점 waypoint 는
"소화기가 depth 에 잘 잡히는 실제 자세"여야 하기 때문이다.

```bash
# 터미널 A: base + 센서 + EKF (bringup 이 떠 있다면 생략)
ros2 launch wego teleop_launch.py

# 터미널 B: Nav2 + 지도 (RViz 에서 초기위치 지정 필요)
ros2 launch ninjatt_navigation navigation.launch.py

# 터미널 C: 기록
ros2 run ninjatt_mission waypoint_recorder
```

기록된 파일은 `src/ninjatt_navigation/config/waypoints.yaml` 로 옮겨 사용한다(손으로 직접 고치지 않음).

## 14-2. 등록 현황
![Waypoint 등록 위치](./doc/visual/map_waypoints.png)

| 구분 | 이름 | 비고 |
|---|---|---|
| 소화기 점검지점 (12) | `fe_1`~`fe_9`, `fe_12`~`fe_14` | `inspection_points.yaml` 과 1:1 매칭, 12곳 모두 티칭 완료 |
| 시설물 점검지점 (4) | `STAIR_01`, `STAIR_02`, `ELV_01`, `ELV_02` | `facility_points.yaml` 과 1:1 매칭 — 적치물 여부 점검 기능( `enabled: true`로 값 변경) |
| 대기/충전 (1) | `WP_HOME` | 전원 인가 시 초기 pose 기준점 |

같은 이름을 다시 입력하거나 `!이름` 으로 입력하면 강제로 덮어쓴다. `cov_gate:=true` 옵션을 켜면
localization 이 불안정할 때 기록을 1회 거부하고 경고한다(기본은 기록을 막지 않는다).

---
# 15. Trajectory 설명

`sequence` 는 `waypoints.yaml` 의 이름만 참조한다. 소화기 = `fe_*`(12개), 시설물 =
`STAIR_*`/`ELV_*`. `mission_manager`가 waypoint 이름으로 `inspection_points.yaml`/
`facility_points.yaml`을 자동 구분해 각각 `/inspect_point`/`/inspect_facility`를 호출하므로,
아래 trajectory 어디에 `STAIR_*`/`ELV_*`가 포함되든 같은 방식으로 동작한다(현재는
`facility_points.yaml`이 전부 비활성이라 실질적으로는 경유만 한다).

| trajectory | 설명 | 지점 수 |
|---|---|---|
| `test_tour` | 시험용 3지점 순회 (반복시험용) | 3 |
| `full_patrol` | 전체 순찰 — 소화기 12곳, 동쪽 라인 상행 후 서쪽 라인 하행 | 12 |
| `zone_lower` | 하부 구역 소화기 (y < 12) | 4 |
| `zone_upper` | 상부 구역 소화기 (y > 15) | 8 |
| `facility_tour` | 비상계단/엘리베이터 점검 데모 경로 (`enable_facility:=true`일 때만 실제 점검) | 4 |
| `return_home` | 즉시 복귀 — 대기·충전 위치 | 1 |

`full_patrol` 순서는 좌표 기반 세르펜타인(serpentine) 경로다. 실제 지도에서 벽 때문에 되돌이가
생기면 팀에서 순서를 조정한다.

---
# 16. YOLO 모델
![YOLO FireExtinguisher Detection](./doc/visual/yolo_patrol_fe1.gif)
> *YOLO11v 활용 소화기 및 관련 부품 객체 인식 장면*

## 16-1. 클래스 (순서 고정)
![YOLO 소화기 장비 클래스 분류](./doc/visual/yolo_fireExtinguisher2.png)
```
0: fire_extinguisher     빨간 원통 소화기
1: extinguisher_stand    바닥의 빨간 받침대
2: extinguisher_sign     벽의 빨간 표지판
```
적치물(`obstacle_box`) 클래스는 데이터가 없어 현재는 미사용(정의만 존재).

## 16-2. 판정과의 대응
```
소화기 검출 + 좌표 일치            ->  OK
소화기 검출 + 좌표 이탈            ->  DISPLACED
소화기 없음 + 받침대/표지판 있음   ->  MISSING   (확정 근거)
depth 무효 / 프레임 부족           ->  UNCERTAIN (순찰 끝에 재방문)
```

## 16-3. 라벨링 규칙
소화기는 원통 몸통만 타이트하게 라벨링한다(호스/손잡이/노즐 제외). 판정이 bbox 중앙 30% 의
depth 중앙값을 쓰기 때문에, 호스까지 넓게 감싸면 bbox 중심이 몸통을 벗어나 뒤쪽 벽 depth 를 잡아
검출은 되는데 좌표가 틀리는 문제가 생긴다. 받침대·표지판은 일반적인 기준(전체를 타이트하게)으로 한다.

## 16-4. 학습 파이프라인
```bash
# 1) 라벨링 — 초기 50장만 손으로, 나머지는 자동 라벨 후 검수
yolo detect predict model=1차.pt source=~/ninjatt_dataset/raw save_txt=True

# 2) 지점 단위 train/val 분할 + data.yaml 생성
ros2 run ninjatt_vision split_dataset

# 3) 학습 (PC/Colab 에서. Jetson 에서 학습하지 말 것)
yolo detect train model=yolo11n.pt data=~/ninjatt_dataset/yolo/data.yaml \
    epochs=120 imgsz=640 batch=16 patience=30 \
    hsv_v=0.5 degrees=5 scale=0.4 fliplr=0.5 mosaic=1.0

# 4) 모델 배치
cp runs/detect/train/weights/best.pt models/ninjatt_yolo11n.pt

# 5) TensorRT 변환 — 반드시 Jetson 위에서 (PC 에서 만든 engine 은 호환 불가)
yolo export model=ninjatt_yolo11n.pt format=engine half=True imgsz=640 device=0
```

검증은 mAP 대신 실기 검출률로 한다: `/inspect_point` 를 지점별 10회씩 호출해
`detect_count / frame_count` 를 기록한다. 현재 실기 확인 결과 소화기 0.90 / 받침대 0.89 confidence 수준.

- 데이터셋: 173장 라벨링 (3클래스) 학습 완료.
- 배포 모델: `ninjatt_yolo11n.engine` (vision 런치 기본값), PC 시험은 `.pt` 로 대체.

---
# 17. TensorFlow 모델 (시설물 적치물 분류)
![Elevator Obstacle Detection](./doc/visual/tensorflow_obstacleDetection1.gif)
> *순찰 주행 중 엘리베이터 전면 장애물 검출 장면. 층 내 전체 승객용/화물용 엘리베이터, 비상탈출구 등 총 7여 곳에서 작용한다.*

`ELV_*`/`STAIR_*` 시설물 waypoint 도착 시 쓰는 이미지 분류 노드(`elevator_exit_detector`,
[8. Topic/Service/Action](#8-topic-service-action) 참고)는 [16. YOLO 모델](#16-yolo-모델)과
근본적으로 다른 모델이다 — bbox를 찾는 객체 검출이 아니라, 화면 전체를 보고 "문 앞에 적치물이
있는가(`clear`/`blocked`)"만 판정하는 **TensorFlow/Keras 이진 이미지 분류 모델**이라 별도
섹션으로 뗐다.

## 17-1. 왜 별도 모델인가
로봇은 waypoint로 이미 어떤 시설물 앞인지 알고 있어서, 비전에 "이게 계단이냐 엘리베이터냐"를 다시
물을 필요가 없다. 그래서 원래 elevator/emergency_exit/other 3클래스 분류기로 시작했던 것을,
"적치물 유무"만 보는 2클래스(`clear`/`blocked`) 문제로 단순화했다. 처음에는 파일명 두 자리
코드(0~99)를 그대로 맞히는 회귀로 접근했으나(`train_tensorflow_track_detection_docker.ipynb`),
코드 숫자가 시각적 유사도와 무관하게 붙어 있어(예: 10=정상 계단 ↔ 60=비정상 계단, 화면은 박스
하나 차이인데 숫자 차이는 50) 회귀로는 학습이 안 됐다. "코드 ≥50 → blocked(1) / 미만 →
clear(0)"로 라벨을 단순화하고 나서야 유의미한 학습이 됐다.

## 17-2. 학습 환경 구축 (원격 GPU 서버, Docker)
학습은 로봇(Jetson)이 아니라 별도 원격 GPU 서버(RTX 5050, sm_120)에서 Docker로 돌린다.
워크스페이스는 `doc/dataset_tensorflow/ai_docker/`에 커밋되어 있다.

```text
ai_docker/
├── docker/
│   ├── tensorflow-sm120/Dockerfile   # TensorFlow 소스 빌드 — 이 학습에 실제 쓰는 이미지
│   └── yolo/Dockerfile               # PyTorch/ultralytics — 17번 YOLO 학습용, 별개 이미지
├── notebooks/                        # 학습 노트북/스크립트 (커밋됨)
├── dataset/dl_images/                # 학습 데이터셋 (커밋됨)
├── runs/                             # YOLO 학습 로그 (일부만 커밋)
├── models/                           # 커밋 안 됨
├── wheelhouse/                       # 커밋 안 됨 — bazel이 만든 TensorFlow wheel 캐시
└── .cuda_cache/                      # 커밋 안 됨 — CUDA JIT 캐시
```

TensorFlow는 pip 패키지가 아니라 **소스에서 직접 빌드**한다 (RTX 50 시리즈의 sm_120 아키텍처를
아직 공식 pip wheel이 지원하지 않기 때문). `docker/tensorflow-sm120/Dockerfile` 핵심 단계:
- 베이스: `nvidia/cuda:12.8.1-cudnn-devel-ubuntu22.04`
- LLVM/clang-22, bazel(bazelisk) 설치
- TensorFlow 저장소를 클론해 특정 커밋(`85ce1cf`)으로 체크아웃
- `HERMETIC_CUDA_COMPUTE_CAPABILITIES=compute_120` 환경변수 + bazel 빌드 옵션
  `--repo_env=HERMETIC_CUDA_COMPUTE_CAPABILITIES=sm_120` 으로 wheel 생성 후 pip install

```bash
# <원격 GPU 서버>
cd doc/dataset_tensorflow/ai_docker
docker build -t tensorflow-sm120 -f docker/tensorflow-sm120/Dockerfile .
docker run --rm -it --gpus all --name tensorflow-sm120 --shm-size=4g -p 8888:8888 \
    -v $(pwd):/workspace tensorflow-sm120
```

(YOLO11 검출 모델 학습은 별도의 `yolo-sm120` 이미지(`docker/yolo/Dockerfile`, PyTorch/ultralytics
기반, 포트 8889)를 쓴다 — [16. YOLO 모델](#16-yolo-모델) 참고. 두 이미지는 서로 독립적이다.)

## 17-3. 학습 실행
![TensorFlow 이미지 분류 및 딥러닝 학습](./doc/visual/tensorflow_dl_training.gif)
> *TensorFlow 학습 장면. 마지막 7번 섹션을 통해 반복적 학습(Epoch) 거듭하여 오차 범위를 줄이고, 그 가중치가 경신되면 기록으로 저장한다.*

컨테이너 안에서 Jupyter로 노트북을 열어 학습한다(데이터셋은 `/workspace/dataset/dl_images`).

- 프로토타입: `notebooks/train_tensorflow_track_detection_docker.ipynb` — 여기서 반복 실험하며
  문제(회귀 방식의 한계, 정규화 누락, 검증 분할 leakage)를 찾고 고쳤다.
- 정식 스크립트: `notebooks/train_facility_blockage.py` — 프로토타입에서 찾은 문제를 모두 반영한
  최종본.
  - 출력 `Dense(1, sigmoid)` + `binary_crossentropy` (원래는 회귀용 `Dense(1)` + `mae`였다)
  - `Rescaling(1/255)`을 모델 그래프 안에 포함 — 추론 노드는 BGR 0~255를 그대로 넣으면 된다
  - 검증 분할을 **장면 코드 단위**로 수행 (같은 장면의 연속 프레임이 train/val에 함께 섞이면
    검증 점수가 거짓으로 높게 나오는 문제를 방지)
  - 클래스 불균형(정상 727 / 비정상 1388)을 `class_weight`로 보정
  - 증강(좌우반전/밝기/대비)은 학습 데이터에만 적용하고 모델 그래프에는 넣지 않음(그래프에 랜덤
    연산이 남으면 TensorRT 변환이 깨진다)
- 산출물: `outputs/dl_drive.h5` (+ `facility_blockage_classes.txt`, 설계상
  `facility_blockage_metadata.json`도 생성되나 이번엔 커밋되지 않았다). `ai_docker/outputs/`는
  저장소에서 제외되어 있어(데이터셋과 달리) 학습 결과 파일 자체는 git에 남지 않는다 —
  아래처럼 로봇으로 직접 옮겨야 한다.

## 17-4. 로봇 배포
```bash
# <원격 GPU 서버> 학습 완료 후, 결과물을 로봇으로 전송
scp doc/dataset_tensorflow/ai_docker/outputs/dl_drive.h5 wego@<로봇IP>:/home/wego/

# <로봇> TensorRT 변환 (실제 구동할 Jetson 위에서 해야 한다)
ros2 run dl_ros2_application tf_to_trt /home/wego/dl_drive.h5

# <로봇> 워크스페이스에 배치
cp ~/dl_drive.h5 ~/dl_drive.onnx ~/dl_drive.engine ~/wego_ws/src/ninjatt_vision/models/
```
`tf_to_trt`는 Keras → ONNX → TensorRT 순서로 변환한다(`dl_ros2_application/script/tf_to_trt.sh`).

## 17-5. 배포 상태
- `dl_drive.h5`/`dl_drive.onnx`/`dl_drive.engine`은 예외적으로 저장소에 직접 커밋되어 있다
  (다른 TensorRT 산출물은 보통 장비 종속이라 git에 안 올리는데, 이번엔 위 절차의 결과물이 그대로
  커밋됨). `elevator_exit_detector`의 기본 모델로 로드된다 — 노드/토픽 이름은 여전히
  `elevator_exit`이라 헷갈리지 않도록 주의.
- **검증 수치 미공개**: `facility_blockage_metadata.json`(검증 정확도, 혼동행렬)이 커밋되지 않아,
  지금 배포된 `dl_drive.engine`의 정확한 성능은 이 문서만으로 확인할 수 없다.
- **원래의 3클래스(elevator/emergency_exit/other) 모델**도 저장소에 남아 있다
  (`scripts/train_elevator_exit.py`, `models/elevator_exit_metadata.json`, 검증 정확도 95.17%).
  필요하면 `elevator_exit_detector`의 `engine_path`/`classes_path`/`model_input_bgr` 파라미터를
  덮어써서 이쪽으로 되돌릴 수 있다. `models/elevator_exit.engine`은 만든 Jetson 전용이라 git에
  없으므로 `scripts/export_elevator_exit_trt.sh`로 직접 변환해야 한다.

## 17-6. 실행
기본 OFF. `vision.launch.py elevator_exit:=true`로 노드만 띄우고
`/ninjatt/vision/elevator_exit/enable` 서비스로 추론을 켠다(주행 중 상시 추론 시 YOLO/Nav2 와
GPU 자원을 다투기 때문). 신뢰도 `confidence_threshold`(기본 0.70) 미만이면 `unknown`, 최근
`vote_window`(기본 5프레임) 다수결 결과를 `/stable`로 별도 발행한다. 좌표 변환용
`elevator_exit_tf_node.py`는 구현은 되어 있으나 `setup.py`의 실행파일 등록이 아직 주석 처리
상태다(`ros2 run`으로 실행 불가) — [20. 알려진 문제](#20-알려진-문제) 참고.

---
# 18. Nav2 설정

기본 파라미터를 그대로 쓰지 않고 반드시 실측 튜닝한다.

```bash
cp $(ros2 pkg prefix nav2_bringup)/share/nav2_bringup/params/nav2_params.yaml \
   ~/wego_ws/src/ninjatt_navigation/config/nav2_params.yaml
```

실측으로 채워야 하는 항목:

| 항목 | 이유 |
|---|---|
| `robot_radius` / `footprint` | LIMO 실측 치수 |
| `inflation_radius` | 복도 폭 대비 조정 |
| `max_vel_x`, `max_vel_theta` | 안전 우선, 과속 금지 |
| `xy_goal_tolerance` | 점검지점 도착 정밀도 = 소화기 map 좌표 추정 정밀도와 직결 |
| `yaw_goal_tolerance` | 점검 자세 정렬 품질 = 판정 정확도 |
| `controller_frequency` | Jetson 부하에 맞춰 조정 |

목표점이 5 cm 틀어지면 판정 offset 도 그만큼 밀리므로, tolerance 를 조인 뒤 반복 주행으로
실측 분포를 기록해야 한다.

**Localization 게이트** (`ninjatt_mission/config/inspection_params.yaml`)
- `max_cov_xy: 0.05`(㎡, std ≈0.22 m), `max_cov_yaw: 0.06`(rad², std ≈14°)
- 공분산이 임계값을 넘으면 해당 지점 판정을 `UNCERTAIN` 으로 보류하고 순찰 끝에 재방문한다.

**SLAM 스택**: 현재 `slam.launch.py` 는 `slam_toolbox` 를 사용한다. 벤더 제공 Cartographer 설정도
워크스페이스에 남아있으나, 최종 채택 여부는 팀에서 확정하여 미사용 쪽 launch 코드를 정리할 것.

---
# 19. 시험 결과
![순찰 보고서](./doc/visual/patrol_report.png)
> *순찰 완주 후 자동 생성된 시설물 점검 리포트(소화기 서비스 한정)*

## 19-1. 테스트 완료 항목
- YOLO 데이터셋 173장 라벨링(3클래스) 및 학습, TensorRT 변환
- 실기 검출 확인 (소화기 0.90 / 받침대 0.89 confidence)
- 표지판 기준 상대측정 판정 로직 구현 (AMCL 오차 우회) — 단위시험 `test_relative_is_immune_to_robot_pose` 로 검증
- 기준값 티칭 **소화기 12곳 전체 완료**
  - `fe_5`/`fe_6`/`fe_7`/`fe_8`/`fe_12` 5곳에서 표지판 기준 **상대측정값**을 채택 (짝지어진 프레임 10개 이상 + stddev 0.05 m 이하 기준 충족)
  - `fe_1`, `fe_13`은 표지판이 물리적으로 없는 지점이라 절대좌표로만 판정, `fe_2`/`fe_3`/`fe_4`는 표지판은 있으나 짝지어진 프레임 부족/산포 초과로 기각되어 역시 절대좌표만 사용
  - `fe_8`은 소화기 2대가 나란히 설치된 지점이라 절대좌표는 두 대의 중앙값으로 채택(한계: 1대만 없어지면 OK로 남을 수 있음)
  - `fe_9`, `fe_14` 두 곳은 MISSING 시연용으로 소화기를 일부러 치워 둔 지점 — 기준 좌표는 소화기가 아닌 waypoint 도착 위치로 대체
  - `fe_12`는 waypoint 자세 그대로면 소화기가 화면 가장자리에 걸려 순찰 때 놓칠 수 있다는 점이 확인됨(waypoint 재기록 필요, [20. 알려진 문제](#20-알려진-문제) 참고)
- 시설물 적치물(clear/blocked) 분류 모델 학습·배포 완료 (`dl_drive.engine`, 검증 수치는 미공개),
  `facility_inspector` 노드 및 `/inspect_facility` 액션 구현 완료 — 단, 순찰 자동 통합까지는 됐지만
  `facility_points.yaml` 4곳 모두 기본 비활성 상태
- 원래의 3클래스(elevator/emergency_exit/other) 분류 모델도 학습 완료 (검증 정확도 95.17%, 현재는 비기본값)

**단위시험 (로봇 없이 PC 에서)**
```bash
cd ~/wego_ws && colcon test --packages-select ninjatt_mission ninjatt_vision
colcon test-result --verbose
# 또는
python3 -m pytest src/ninjatt_mission/test src/ninjatt_vision/test -v
```

## 19-2. 진행 중 / 예정 항목
- 적치물 분류 실기 반복시험 항목이 아직 마무리되지 않았다 - 분류/판단 기능 작동은 확인, 그러나 반복 테스트를 통한 신뢰도 기준 미달

---
# 20. 알려진 문제

- 표지판 기준 상대측정값(`expected_sign_offset_m`)은 `fe_5`/`fe_6`/`fe_7`/`fe_8`/`fe_12` 5곳만
  채택되었고 나머지 7곳은 여전히 `null`(표지판 없음, 또는 짝지어진 프레임 수 부족/산포 0.05 m 초과) —
  해당 지점들은 지금도 절대좌표(2순위)로만 판정 중
- `fe_9`, `fe_14`는 소화기를 치워 둔 MISSING 시연 지점이라, 소화기를 다시 갖다 두면 기준 좌표(waypoint
  위치 기준)와 1.1~1.2 m 차이가 나 정상 상태여도 `DISPLACED`로 오판정된다 — `OK`/`DISPLACED` 시험 전
  표지판 기준으로 재티칭 필요
- `fe_12`는 현재 waypoint 자세로는 소화기가 화면 가장자리에 걸려 순찰 중 놓칠 수 있음 — waypoint
  재기록 필요 (티칭 자체는 로봇을 소화기 쪽으로 옮겨서 완료한 상태)
- `facility_points.yaml`(시설물 4곳) 전부 `enabled: false` — 분류 모델(`dl_drive.engine`) 검증 전까지는
  순찰이 지나가기만 한다
- `bringup.launch.py`가 `vision.launch.py`의 `elevator_exit`, `mission.launch.py`의
  `enable_facility` 인자를 전달하지 않는다 — 즉 `facility_points.yaml`을 전부 `enabled: true`로
  바꿔도, systemd 전원 자동실행 경로에서는 시설물 점검이 켜지지 않는다. 지금은 두 launch 파일을
  별도로(수동으로) `:=true`로 띄워야만 확인 가능하다 ([11. 실행 방법](#11-실행-방법) 참고)
- `elevator_exit_detector` 노드/토픽 이름이 실제로는(기본값 기준) elevator/exit 분류가 아니라
  시설물 적치물(clear/blocked) 분류를 수행한다 — 코드 동작에는 문제 없으나 이름만 보고 오해하기 쉽다
- `facility_blockage_metadata.json`(검증 정확도/혼동행렬)이 저장소에 커밋되지 않아, 배포된
  `dl_drive.engine`의 정확한 검증 성능을 문서만으로 확인할 수 없음
- `nav2_params.yaml` 실측 튜닝 미완료 (`xy_goal_tolerance` 등)
- `max_cov_xy` / `max_cov_yaw` 임계값 실측 후 재조정 필요
- systemd(`ninjatt-patrol.service`) 실기 검증 미완료 — 부팅 후 초기위치·자동출발 타이밍 확인 필요
- SLAM 스택(`slam_toolbox` vs Cartographer) 팀 내 최종 확정 필요, 미사용 launch 코드 정리 필요
- 티칭 시 반드시 해당 지점 앞에서 정확한 `point_id` 로 호출해야 함 — 다른 지점에서 잘못 호출해 값이
  섞인 사례가 있어 폐기한 이력 있음(운영 시 유의)

---
# 21. 팀원 및 역할
| 이름 | 역할 | 담당 작업 |
|---|---|---|
| 정찬욱 | 조장 | 일정 관리, 테스트, Navigation |
| 정지훈 | 조원 | Mission, Navigation, Bringup/System (패키지 작업 매니저) |
| 임현진 | 조원 | 설계도/명세서 등 문서 작업, 발표자료 준비 |
| 문강호 | 조원 | 시스템/ROS2환경 구축, Vision/머신러닝 |

---
# 22. 시연 영상
[영상 링크(Zip파일 다운로드)](https://github.com/unitydt-ros2-class2-2026/ninjatt_main_project_02/releases/tag/demo)
<!-- (https://github.com/unitydt-ros2-class2-2026/gundam_main_project_01/releases/tag/exhibit_video) -->

---
[페이지 위로 이동](#ninjatt_main_project_02)
