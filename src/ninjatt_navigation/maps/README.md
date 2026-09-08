# 지도 관리 규칙

제약사항 2: 다른 팀 지도 재사용 금지. 반드시 NinjaTT 가 직접 SLAM 한 지도를 쓴다.

    ninjatt_raw.pgm / ninjatt_raw.yaml         SLAM 원본 (절대 수정하지 않는다)
    ninjatt_service.pgm / ninjatt_service.yaml 서비스용 (GIMP 편집본)

편집 내용은 아래를 이 파일에 기록할 것 (문서 근거자료):
  - 잡음 제거한 영역
  - 주행금지 구역으로 검게 칠한 영역과 그 이유
  - 열린 문/유리벽 등 보정한 부분

    # 지도 저장
    ros2 run nav2_map_server map_saver_cli -f ninjatt_raw
