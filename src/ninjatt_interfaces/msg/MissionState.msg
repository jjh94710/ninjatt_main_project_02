# Mission Manager 상태 머신 현재 상태 (진단/GUI/로그용)

uint8 IDLE              = 0
uint8 PATROL_START      = 1
uint8 NAV_TO_POINT      = 2
uint8 ALIGN             = 3
uint8 OBSERVE           = 4
uint8 JUDGE             = 5
uint8 LOG_RESULT        = 6
uint8 RECHECK           = 7
uint8 RETURN_HOME       = 8
uint8 REPORT            = 9
uint8 OBSTACLE_WAIT     = 20
uint8 NAV_FAILED        = 21
uint8 LOCALIZATION_LOST = 22
uint8 EMERGENCY_STOP    = 23
uint8 CANCELLED         = 24

std_msgs/Header header
uint8  state
string state_name
string trajectory_name
string current_point_id
uint16 point_index
uint16 point_total
uint8  progress_percent
string detail
