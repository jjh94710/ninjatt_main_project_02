# YOLO 데이터셋 및 모델

## 클래스 (순서 고정)

    0: fire_extinguisher     빨간 원통 소화기
    1: extinguisher_stand    바닥의 빨간 받침대
    2: extinguisher_sign     벽의 빨간 표지판

조원이 촬영한 사진 기준으로 정한 3개다. 적치물(obstacle_box)은 데이터가 없어 뺐다.
클래스 이름을 바꾸게 되면 config/inspection_params.yaml 의
class_extinguisher / class_stand / class_sign 도 함께 바꿀 것 (코드 수정 불필요).

## 판정과의 대응

    소화기 검출 + 좌표 일치            ->  OK
    소화기 검출 + 좌표 이탈            ->  DISPLACED
    소화기 없음 + 받침대/표지판 있음   ->  MISSING   (확정 근거)
    depth 무효 / 프레임 부족           ->  UNCERTAIN (순찰 끝에 재방문)

받침대와 표지판이 거의 모든 사진에 함께 찍혀 있어 MISSING 근거가 이중으로 확보된다.
나중에 소화기-받침대 상대거리로 판정하면 AMCL 오차와 무관해진다.

## 라벨링 규칙 (이 프로젝트 고유)

**소화기는 원통 몸통만 타이트하게. 호스/손잡이/노즐은 제외한다.**

판정이 bbox 중앙 30 % 의 depth 중앙값을 쓴다. 호스까지 넓게 감싸면 bbox 중심이
몸통을 벗어나 뒤쪽 벽 depth 를 잡고, 검출은 되는데 좌표가 틀린다.
가장 찾기 어려운 종류의 버그이므로 팀 전원이 같은 기준으로 라벨링할 것.

받침대와 표지판은 일반적인 기준(대상 전체를 타이트하게)으로 한다.
정상 사진에는 셋 다, 비정상 사진에는 받침대+표지판만 라벨링한다.

## 절차

    # 1. 조원 사진을 파이프라인 형식으로 변환
    #    (pictures/ -> ~/ninjatt_dataset/raw/<태그>/)

    # 2. 라벨링 - 초기 50장만 손으로 하고 나머지는 자동 라벨 후 검수하면 시간이 절반이다
    yolo detect predict model=1차.pt source=~/ninjatt_dataset/raw save_txt=True

    # 3. 지점 단위 train/val 분할 + data.yaml 생성
    ros2 run ninjatt_vision split_dataset

    # 4. 학습 (PC 나 Colab. Jetson 에서 학습하지 말 것)
    yolo detect train model=yolo11n.pt data=~/ninjatt_dataset/yolo/data.yaml \
        epochs=120 imgsz=640 batch=16 patience=30 \
        hsv_v=0.5 degrees=5 scale=0.4 fliplr=0.5 mosaic=1.0

    # 5. 모델 배치
    cp runs/detect/train/weights/best.pt models/ninjatt_yolo11n.pt

    # 6. TensorRT 변환 - 반드시 Jetson 위에서. PC 에서 만든 engine 은 호환되지 않는다
    yolo export model=ninjatt_yolo11n.pt format=engine half=True imgsz=640 device=0

## 검증은 mAP 가 아니라 실기 검출률로 한다

    ros2 action send_goal /inspect_point ninjatt_interfaces/action/InspectPoint \
        "{point_id: 'fe_1', observe_duration_s: 3.0}"

detect_count / frame_count 를 지점별로 10회씩 기록하면 그대로 T-009 시험기록서가 된다.
