from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path

def generate_launch_description():
    backend = LaunchConfiguration("backend")
    motor_backend = LaunchConfiguration("motor_backend")
    imu_backend = LaunchConfiguration("imu_backend")
    start_gui = LaunchConfiguration("start_gui")
    motor_interface = LaunchConfiguration("motor_can_interface")
    motor_tx_policy = LaunchConfiguration("motor_tx_policy")
    imu_interface = LaunchConfiguration("imu_can_interface")
    joint_config_path = LaunchConfiguration("joint_config_path")
    params_file = LaunchConfiguration("params_file")
    default_params = str(Path(get_package_share_directory("dexmart_bringup")) / "config" / "system.yaml")
    default_joint_config = str(Path(get_package_share_directory("can_control")) / "config" / "motors.json")
    return LaunchDescription([
        DeclareLaunchArgument("backend", default_value="mock", description="Mock-first backend; hardware is explicit"),
        DeclareLaunchArgument("motor_backend", default_value=backend,
                              description="Motor driver backend (defaults to backend)"),
        DeclareLaunchArgument("imu_backend", default_value=backend,
                              description="IMU driver backend (defaults to backend); e.g. mock with a single CAN adapter"),
        DeclareLaunchArgument("start_gui", default_value="false",
                              description="Start the ROS-aware PySide6 GUI when true. Needs PySide6, which the IPC bundle "
                                          "does not install: use it only on a computer with the PC bundle"),
        DeclareLaunchArgument("motor_can_interface", default_value="",
                              description="Motor CAN interface for backend=socketcan, e.g. can0; blank = none. "
                                          "Confirm the name on the target host"),
        DeclareLaunchArgument("motor_can_interfaces", default_value="",
                              description="Several motor buses, e.g. front=can0,rear=can1 (not with motor_can_interface)"),
        DeclareLaunchArgument("bus_fault_policy", default_value="isolate",
                              description="On a motor-bus fault: isolate (stop that bus) or all_stop (E-stop every bus)"),
        DeclareLaunchArgument("motor_tx_policy", default_value="RX_ONLY",
                              description="Motor TX lock: RX_ONLY, FD_ONLY, or MOTION"),
        DeclareLaunchArgument("motor_protocol", default_value="cia402",
                              description="Motor protocol: cia402 (CiA402 Profile Position over SDO, default) or mit (Raw MIT)"),
        DeclareLaunchArgument("imu_can_interface", default_value="",
                              description="IMU CAN interface for imu_backend=socketcan; blank = none. "
                                          "Confirm the name on the target host"),
        DeclareLaunchArgument("start_imu", default_value="true",
                              description="Start the HI14 IMU driver when true; false = no IMU node at all"),
        DeclareLaunchArgument("joint_config_path", default_value=default_joint_config,
                              description="12-slot motor configuration file (motors.json)"),
        DeclareLaunchArgument("params_file", default_value=default_params,
                              description="ROS parameter YAML for both drivers (system.yaml)"),
        Node(package="can_control", executable="dexmart_motor_driver", name="dexmart_motor_driver", output="screen",
             on_exit=Shutdown(reason="motor driver exited"),   # the whole launch ends, so systemd can restart it
             parameters=[params_file, {"backend": motor_backend, "motor_can_interface": motor_interface,
                                       "motor_can_interfaces": LaunchConfiguration("motor_can_interfaces"),
                                       "bus_fault_policy": LaunchConfiguration("bus_fault_policy"),
                                       "motor_tx_policy": motor_tx_policy,
                                       "motor_protocol": LaunchConfiguration("motor_protocol"),
                                       "joint_config_path": joint_config_path}]),
        Node(package="can_control", executable="dexmart_imu_driver", name="dexmart_hi14_imu_driver", output="screen",
             respawn=True, respawn_delay=3.0,   # an IMU driver crash must not take the motor driver down
             condition=IfCondition(LaunchConfiguration("start_imu")),
             parameters=[params_file, {"backend": imu_backend, "imu_can_interface": imu_interface}]),
        Node(package="can_control", executable="dexmart_ros_gui", name="dexmart_ros_gui", output="screen",
             condition=IfCondition(start_gui)),
    ])
