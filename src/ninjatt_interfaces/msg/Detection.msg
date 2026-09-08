# YOLO 검출 1건 + depth/TF 기반 3D 위치
# frame_id 는 depth 이미지의 optical frame (예: camera_depth_optical_frame)

std_msgs/Header header

string  class_name
uint16  class_id
float32 confidence

# 2D bounding box (픽셀, 좌상단 기준)
uint16 bbox_x
uint16 bbox_y
uint16 bbox_w
uint16 bbox_h

# --- depth 융합 결과 ---
bool    has_position          # depth 유효 & TF 변환 성공 시에만 true
float32 depth_m               # bbox 중앙 영역 유효 depth 의 중앙값 [m]
float32 valid_depth_ratio     # 샘플 영역 중 유효 depth 픽셀 비율 (0.0~1.0)

geometry_msgs/Point position_camera   # 카메라 optical frame 기준 3D 위치
geometry_msgs/Point position_map      # map frame 기준 3D 위치 (has_position=true 일 때만 유효)
