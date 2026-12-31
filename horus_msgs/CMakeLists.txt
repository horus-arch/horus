cmake_minimum_required(VERSION 3.8)
project(horus_msgs)

find_package(action_msgs REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(human_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

set(action_files
  "action/Calibrate.action"
  "action/ExecuteBehavior.action"
)
set(msg_files
  "msg/BehaviorInputs.msg"
  "msg/BodyState.msg"
  "msg/Calibration.msg"
  "msg/CalibrationState.msg"
  "msg/DeviceState.msg"
  "msg/EmergencyStop.msg"
  "msg/JointLimits.msg"
  "msg/Mark.msg"
  "msg/SafetyState.msg"
  "msg/Sensor.msg"
  "msg/SensorButton.msg"
  "msg/SessionState.msg"
  "msg/SetupState.msg"
  "msg/StoppedNodes.msg"
  "msg/SupervisorState.msg"
)
set(srv_files
  "srv/ListCalibrations.srv"
  "srv/ListSubjects.srv"
  "srv/LoadCalibration.srv"
  "srv/ManageLifecycleNodes.srv"
  "srv/MarkTrial.srv"
  "srv/SelectSubject.srv"
  "srv/SetInputs.srv"
  "srv/SetJointLimits.srv"
  "srv/SetMeasurements.srv"
  "srv/StartSetup.srv"
  "srv/SupervisorCommand.srv"
  "srv/SwitchDevice.srv"
)
rosidl_generate_interfaces(${PROJECT_NAME}
  ${action_files}
  ${msg_files}
  ${srv_files}
  DEPENDENCIES action_msgs builtin_interfaces human_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
