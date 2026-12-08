# RobotStatus.msg — Telemetry Plane (1~5Hz, /fms/robot_status)
uint8 STATE_CHARGING=0
uint8 STATE_WAIT_CLEAR=1
uint8 STATE_UNDOCKING=2
uint8 STATE_NAV_TO_WAIT=3
uint8 STATE_NAV_TO_BAY=4
uint8 STATE_DOCKING=5
uint8 STATE_DOCKED_PICK=6
uint8 STATE_DOCKED_PACK=7
uint8 STATE_NAV_TO_CHARGE=8
uint8 STATE_RECOVERING=9
uint8 STATE_EVICTING=10
uint8 STATE_ESTOP_LATCHED=11
uint8 STATE_FAULT=12

builtin_interfaces/Time stamp
string robot_id
string order_id
uint8 state
geometry_msgs/Pose2D pose
float32 battery_soc
float32 dock_lateral_err_m
float32 dock_yaw_err_rad
string current_bay_id
bool rear_lidar_clear
uint16 error_code
