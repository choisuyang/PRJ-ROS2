# ArmActionTarget.msg — Physical AI Plane (20Hz, /omx_pack/action)
# Units:
#   position[0..3]: joint1..joint4 target angles in rad
#   position[4]:    gripper opening width in m (range: 0.000 ~ 0.060 m)
builtin_interfaces/Time stamp
string episode_id
float64[5] position
string source
bool is_human_intervention
