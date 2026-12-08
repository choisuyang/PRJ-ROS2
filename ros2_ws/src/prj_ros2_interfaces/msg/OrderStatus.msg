# OrderStatus.msg — Telemetry Plane (1Hz + on transition, /fms/order_status)
uint8 STATE_CREATED=0
uint8 STATE_ASSIGNED=1
uint8 STATE_PICKING=2
uint8 STATE_IN_TRANSIT=3
uint8 STATE_PACKING=4
uint8 STATE_CONVEYOR_OUT=5
uint8 STATE_COMPLETED=6
uint8 STATE_CANCELLED=7
uint8 STATE_FAILED=8

builtin_interfaces/Time stamp
string order_id
string episode_id
string robot_id
string item_color
uint8 state
uint8 pick_attempt
uint8 pack_attempt
uint16 error_code
