# EStopState.msg — Safety Plane (20Hz + immediate, ISO 13850 latch + Reset!=Restart hold)
builtin_interfaces/Time stamp
bool estop_latched
bool resume_required
bool hardware_estop_active
bool fault_condition_active
string latched_by
string reason
uint16 error_code
