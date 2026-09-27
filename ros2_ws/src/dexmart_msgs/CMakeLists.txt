cmake_minimum_required(VERSION 3.8)
project(dexmart_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# Keep these as native IDL inputs. The ROS Lyrical rosidl .msg/.srv adapter
# currently corrupts generated IDL tuples when this workspace is below a
# non-ASCII path (the repository's "桌面" directory); direct IDL is portable.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MotorCommand.idl"
  "msg/MotorCommandArray.idl"
  "msg/MotorStatus.idl"
  "msg/MotorStatusArray.idl"
  "srv/SetMotorEnable.idl"
  "srv/SetMotorCommand.idl"
  "srv/SetEStop.idl"
  "srv/DiscoverMotors.idl"
  "srv/SetSafePoll.idl"
  "srv/SetMotorMapping.idl"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
