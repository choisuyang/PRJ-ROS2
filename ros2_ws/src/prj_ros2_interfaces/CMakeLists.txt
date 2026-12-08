cmake_minimum_required(VERSION 3.8)
project(prj_ros2_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

set(MSG_FILES
  "msg/RobotStatus.msg"
  "msg/OrderStatus.msg"
  "msg/SafetyHeartbeat.msg"
  "msg/EStopState.msg"
  "msg/ConveyorSensorState.msg"
  "msg/EpisodeEvent.msg"
  "msg/CellLockState.msg"
  "msg/ArmActionTarget.msg"
)

set(SRV_FILES
  "srv/SetConveyorState.srv"
  "srv/TriggerEStop.srv"
  "srv/ResetEStop.srv"
  "srv/ResumeOperation.srv"
)

set(ACTION_FILES
  "action/DockAruco.action"
  "action/ExecuteSkill.action"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${MSG_FILES}
  ${SRV_FILES}
  ${ACTION_FILES}
  DEPENDENCIES builtin_interfaces geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
