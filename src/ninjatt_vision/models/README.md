# YOLO 데이터셋 및 모델

## 클래스 (순서 고정 — 판정 로직이 이름으로 조회한다)

    0: fire_extinguisher    주 대상. 좌표 비교로 제자리 판정
    1: extinguisher_sign    표지판. 소화기 없을 때 MISSING 확정 근거
    2: extinguisher_stand   거치대. 소화기 없을 때 MISSING 확정 근거
    3: obstacle_box         적치물. 기준 위치 0.6 m 안이면 BLOCKED

## 라벨링 규칙 (이 프로젝트 고유)

**소화기는 원통형 몸통만 타이트하게 잡는다. 호스/손잡이/노즐은 포함하지 않는다.**

이유: 판정이 bbox 중앙 30 % 의 depth 중앙값을 쓴다. 호스까지 넓게 감싸면
bbox 중심이 몸통에서 벗어나 뒤쪽 벽/바닥 depth 를 잡고, 검출은 되는데 좌표가 틀린다.
가장 잡기 어려운 종류의 버그이므로 팀 전원이 같은 기준으로 라벨링할 것.

나머지 클래스는 일반적인 기준(대상 전체를 타이트하게)으로 한다.

## 촬영 목표량 (12일 일정 기준 현실치)

| 대상 | 태그 예 | 장수 |
|---|---|---|
| 지점 10곳 정상 | `FE01_normal` | 지점당 40 -> 400 |
| 이탈 (대표 4지점) | `FE01_displaced` | 지점당 30 -> 120 |
| 제거 (대표 4지점) | `FE03_missing` | 지점당 25 -> 100 |
| 가림 (대표 3지점) | `FE05_blocked` | 지점당 25 ->  75 |
| 배경/오검출 유발 | `negative_hydrant` 등 | 100 |
| **합계** | | **약 800** |

각 지점에서 거리 3단계(0.8 / 1.2 / 1.8 m) x 각도 5단계(-40 ~ +40 도)로 변화를 준다.
조명은 최소 2가지(주간 형광등 / 역광 또는 야간)를 섞는다.

`negative_*` 는 라벨을 붙이지 않는다. 소화전함, 정수기, 빨간 의자, 빨간 가방,
쓰레기통 등 빨간 물체를 찍어두면 오검출이 크게 준다.

## 절차

    # 1. 촬영 (로봇 카메라로. 휴대폰 금지)
    ros2 run ninjatt_vision dataset_capture

    # 2. 라벨링 - 초기 50장만 손으로 하고 나머지는 자동 라벨 후 수정하면 시간이 절반이다
    #    (1차 모델로 pre-annotation)
    yolo detect predict model=1차.pt source=~/ninjatt_dataset/raw save_txt=True

    # 3. 지점 단위 train/val 분할 + data.yaml 생성
    ros2 run ninjatt_vision split_dataset

    # 4. 학습 (PC 나 Colab. Jetson 에서 학습하지 말 것 - 발열/시간 모두 불리하다)
    yolo detect train model=yolo11n.pt data=~/ninjatt_dataset/yolo/data.yaml \
        epochs=120 imgsz=640 batch=16 patience=30 \
        hsv_v=0.5 degrees=5 scale=0.4 fliplr=0.5 mosaic=1.0

    # 5. 모델 배치
    cp runs/detect/train/weights/best.pt models/ninjatt_yolo11n.pt

    # 6. TensorRT 변환 - 반드시 Jetson 위에서. PC 에서 만든 engine 은 호환되지 않는다
    yolo export model=ninjatt_yolo11n.pt format=engine half=True imgsz=640 device=0

증강 파라미터 의도: `hsv_v` 는 조명 변화(가장 중요), `fliplr` 은 소화기가 좌우대칭이라
안전하다. `degrees` 는 로봇이 기울지 않으므로 작게 준다.

## 검증은 mAP 가 아니라 실기 검출률로 한다

val mAP 는 참고값일 뿐이다. 실제 지표는 각 점검지점에서의 프레임 검출률이고,
`inspector` 가 `detect_count / frame_count` 로 이미 기록한다.

    ros2 action send_goal /inspect_point ninjatt_interfaces/action/InspectPoint \
        "{point_id: 'FE-01', observe_duration_s: 3.0}"

이 값을 지점별로 10회씩 기록하면 그대로 T-009 시험기록서가 된다.
