cmake_minimum_required(VERSION 3.8)
project(eyetoarm_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GraspCandidate.msg"
  "msg/CenterOverlay.msg"
  "msg/TrackState.msg"
  "msg/TrackStateArray.msg"
  "msg/PlaceTableEntry.msg"
  "msg/PlaceTable.msg"
  "msg/ZoneLockState.msg"
  "msg/AgentTask.msg"
  "msg/AgentRobot.msg"
  "msg/BinInfo.msg"
  "msg/PalletInfo.msg"
  "msg/AgentStatus.msg"
  "msg/BinCount.msg"
  "msg/SortPlanEntry.msg"
  "msg/ArmStatus.msg"
  "action/SortPart.action"
  "srv/GetSortRun.srv"
  "srv/ZoneLock.srv"
  "srv/AgentCommand.srv"
  "srv/RecoverRun.srv"
  "srv/SetSortPlan.srv"
  DEPENDENCIES action_msgs sensor_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
