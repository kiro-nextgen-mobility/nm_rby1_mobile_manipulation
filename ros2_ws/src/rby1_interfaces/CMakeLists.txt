cmake_minimum_required(VERSION 3.8)
project(rby1_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SourceStamp.msg"
  "msg/ObjectObservation.msg"
  "msg/ObservationBatch.msg"
  "msg/TaskTargets.msg"
  "msg/TaskStatus.msg"
  "msg/ControlStatus.msg"
  "msg/TaskStep.msg"
  "msg/TaskPlan.msg"
  "srv/ParseInstruction.srv"
  "srv/QuerySemantic.srv"
  "srv/FreezeTargets.srv"
  "srv/ControlLease.srv"
  "srv/CaptureScene.srv"
  "action/ExecuteTask.action"
  "action/ExecuteSkill.action"
  "action/ExecutePlan.action"
  "action/NavigateTransit.action"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces)
ament_export_dependencies(rosidl_default_runtime)
file(GLOB RBY1_LICENSE_TEXTS "${CMAKE_CURRENT_SOURCE_DIR}/../../../LICENSES/*")
install(FILES
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../LICENSE"
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../LICENSING.md"
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../THIRD_PARTY_NOTICES.md"
  DESTINATION share/${PROJECT_NAME}/licenses)
install(FILES ${RBY1_LICENSE_TEXTS}
  DESTINATION share/${PROJECT_NAME}/licenses/LICENSES)
ament_package()
