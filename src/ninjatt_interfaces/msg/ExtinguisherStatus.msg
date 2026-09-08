# 소화기 점검 지점 1곳의 판정 결과

uint8 STATUS_OK        = 0    # 기준 위치 허용오차 이내
uint8 STATUS_DISPLACED = 1    # 검출됐지만 기준 위치에서 이탈
uint8 STATUS_MISSING   = 2    # 소화기 미검출 (거치대/표지판만 존재)
uint8 STATUS_BLOCKED   = 3    # 소화기 앞이 적치물로 막힘
uint8 STATUS_UNCERTAIN = 4    # depth 무효 / 관측 프레임 부족 -> 재점검 대상
uint8 STATUS_SKIPPED   = 5    # Nav2 실패 등으로 점검하지 못함

std_msgs/Header header

string point_id
string point_name
uint8  status
string status_name

float32 offset_m              # 기준 위치와의 XY 거리 [m]
float32 tolerance_m           # 해당 지점에 적용된 허용오차 [m]
float32 confidence            # 채택된 검출들의 평균 신뢰도
uint16  detect_count          # 소화기가 검출된 프레임 수
uint16  frame_count           # 총 관측 프레임 수

geometry_msgs/Point measured_position   # 측정된 map 좌표 (중앙값)
geometry_msgs/Point expected_position   # 등록된 기준 map 좌표

string image_path             # 이상 판정 시 저장한 근거 사진 경로 (없으면 빈 문자열)
string note                   # 판정 근거 요약 (문서/리포트용)

# --- localization 품질 (긴 직선 복도에서 AMCL 이 축 방향으로 미끄러지는 것을 잡기 위함) ---
float32 loc_cov_xy            # 관측 중 관측된 최대 위치 공분산 [m^2]. 0 이면 미수신
float32 loc_cov_yaw           # 관측 중 관측된 최대 방위 공분산 [rad^2]
bool    loc_gated             # localization 불량으로 판정을 UNCERTAIN 으로 보류했는가
