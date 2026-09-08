# nav2_params.yaml 준비 방법

기본 파라미터 그대로 쓰는 것은 제약사항 3 위반이다. 반드시 실측 튜닝할 것.

1) 시작점 확보
       cp $(ros2 pkg prefix nav2_bringup)/share/nav2_bringup/params/nav2_params.yaml \
          ~/ninjatt_ws/src/ninjatt_navigation/config/nav2_params.yaml

2) LIMO 실측값으로 먼저 바꿀 항목 (추측 금지, 자로 재서 넣을 것)
   - robot_radius / footprint      : LIMO 실측 치수
   - inflation_radius              : 복도 폭 대비 조정
   - max_vel_x, max_vel_theta      : 안전 우선. 과속 금지 (제약사항 10)
   - xy_goal_tolerance             : T-003 의 3 cm 목표와 직결되는 항목
   - yaw_goal_tolerance            : 점검 자세 정렬 품질 = 판정 정확도
   - controller_frequency          : Jetson 부하 보고 조정

3) 이 프로젝트에서 특히 중요한 이유
   점검지점 도착 정밀도가 곧 소화기 map 좌표 추정 정밀도다.
   목표점이 5 cm 틀어지면 판정 offset 도 그만큼 밀린다.
   따라서 tolerance 를 조인 뒤 T-003 을 10회 반복해 실측 분포를 기록할 것.
