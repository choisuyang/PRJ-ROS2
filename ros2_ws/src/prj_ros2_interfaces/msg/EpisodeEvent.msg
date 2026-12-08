# EpisodeEvent.msg — Physical AI Plane (/omx_pack/episode_event)
uint8 EVENT_START=0
uint8 EVENT_END=1
uint8 EVENT_ABORT=2

builtin_interfaces/Time stamp
string order_id
string episode_id
string robot_id
string bay_id
uint8 attempt
uint8 event_type
bool success
string success_source
string policy_version
string git_commit
string env
bool is_human_intervention
uint16 error_code
