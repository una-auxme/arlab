cmake_minimum_required(VERSION 3.8)
project(arlab_common_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # Uniqueness and range checks of the safety chain IDs (SafetyModule, SafetyNode, SafetyState)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_safety_ids test/test_safety_ids.py)
endif()

# Include any interface dependencies here:
# find_package(<dependency> REQUIRED)

find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# Add all your interface files here:
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/GrippingParameter.srv"
  "srv/GetObjectDropped.srv"
  "srv/ActivateForceMonitor.srv"

  "msg/OrchestratorData.msg"
  "msg/Destination.msg"
  "msg/ManipulationResponse.msg"
  "msg/MovementResponse.msg"
  "msg/VisionSnapshotResponse.msg"

  "msg/MovementCommand.msg"
  "msg/ManipulationCommand.msg"
  "msg/VisionSnapshotCommand.msg"

  "msg/WhisperTranscript.msg"

  "msg/SystemFreeze.msg"
  "msg/SafetyModule.msg"
  "msg/SafetyNode.msg"
  "msg/SafetyState.msg"
  "msg/TtsOutput.msg"

  "action/MovementAction.action"
  "action/ManipulationAction.action"
  "action/OrchestratorAction.action"
  "action/VisionSnapshotAction.action"
  DEPENDENCIES
    geometry_msgs
    std_msgs
    tf2_msgs
    sensor_msgs
)

ament_package()
