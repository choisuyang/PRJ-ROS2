# ConveyorSensorState.msg — Safety Plane (20Hz, /conveyor/sensor_state)
uint8 STATE_STOPPED=0
uint8 STATE_RUNNING=1
uint8 STATE_ESTOP=2
uint8 STATE_FAULT=3

builtin_interfaces/Time stamp
bool entry_detected
bool exit_detected
uint8 state
float32 running_elapsed_sec
string active_order_id
uint16 error_code
