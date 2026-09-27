from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path

def generate_launch_description():
    backend = LaunchConfiguration("backend")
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
        DeclareLaunchArgument("start_gui", default_value="false",
                              description="Start the ROS-aware PySide6 GUI when true"),
        DeclareLaunchArgument("motor_can_interface", default_value=""),
        DeclareLaunchArgument("motor_tx_policy", default_value="RX_ONLY",
                              description="Motor TX lock: RX_ONLY, FD_ONLY, or MOTION"),
        DeclareLaunchArgument("imu_can_interface", default_value=""),
        DeclareLaunchArgument("joint_config_path", default_value=default_joint_config),
        DeclareLaunchArgument("params_file", default_value=default_params),
        Node(package="can_control", executable="dexmart_motor_driver", name="dexmart_motor_driver", output="screen",
             parameters=[params_file, {"backend": backend, "motor_can_interface": motor_interface,
                                       "motor_tx_policy": motor_tx_policy,
                                       "joint_config_path": joint_config_path}]),
        Node(package="can_control", executable="dexmart_imu_driver", name="dexmart_hi14_imu_driver", output="screen",
             parameters=[params_file, {"backend": backend, "imu_can_interface": imu_interface}]),
        Node(package="can_control", executable="dexmart_ros_gui", name="dexmart_ros_gui", output="screen",
             condition=IfCondition(start_gui)),
    ])
