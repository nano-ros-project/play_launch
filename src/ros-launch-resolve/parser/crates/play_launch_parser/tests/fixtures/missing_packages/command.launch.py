import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    script = os.path.join(os.path.dirname(__file__), 'fake_xacro.sh')
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(
                 Command(['sh ', script, ' mp_missing_py_urdf']), value_type=str)}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [FindPackageShare('mp_missing_py_after_command'), '/launch/a.launch.py'])),
    ])
