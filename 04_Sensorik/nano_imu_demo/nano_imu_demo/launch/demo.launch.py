"""Startet Treiber und Drift-Verarbeitung.

ros2 launch nano_imu_demo demo.launch.py port:=/dev/ttyACM0 [kalibrierzeit:=10.0] [gyro_std:=0.00073]
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('kalibrierzeit', default_value='10.0'),
        DeclareLaunchArgument('gyro_std', default_value='0.0',
                              description='σ der Drehrate in rad/s für die Kovarianz, 0 = unbekannt'),
        Node(package='nano_imu_demo', executable='treiber', output='screen',
             parameters=[{'port': LaunchConfiguration('port'),
                          'gyro_std': ParameterValue(LaunchConfiguration('gyro_std'), value_type=float)}]),
        Node(package='nano_imu_demo', executable='drift', output='screen',
             parameters=[{'kalibrierzeit': LaunchConfiguration('kalibrierzeit')}]),
    ])
