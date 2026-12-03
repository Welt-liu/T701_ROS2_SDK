"""Default to a simulated dual arm; no motor SDK is imported in simulation.

默认启动双臂仿真，仿真模式不导入电机 SDK。
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from t701_ht_ros2.model import GRIPPER_URDF


def _nodes(context):
    description = Path(get_package_share_directory('t701_ht_description'))
    sdk = Path(get_package_share_directory('t701_ht_ros2'))
    simulate = IfCondition(LaunchConfiguration('simulate')).evaluate(context)
    arms = LaunchConfiguration('arms').perform(context)
    model_choice = LaunchConfiguration('gripper_model').perform(context)
    gripper_model = (not simulate or arms == 'dual') if model_choice == 'auto' else model_choice == 'true'
    urdf = GRIPPER_URDF if gripper_model else 'T701-HT.urdf'
    robot_description = (description / 'urdf' / urdf).read_text()
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             output='screen', parameters=[{'robot_description': robot_description}]),
        Node(package='t701_ht_ros2', executable='driver', output='screen',
             parameters=[{
                 'simulate': ParameterValue(LaunchConfiguration('simulate'), value_type=bool),
                 'arms': LaunchConfiguration('arms'),
                 'enable_on_start': ParameterValue(LaunchConfiguration('enable_on_start'), value_type=bool),
                 'state_rate': ParameterValue(LaunchConfiguration('state_rate'), value_type=float),
                 'gripper_model': gripper_model,
                 'gravity_model': ParameterValue(LaunchConfiguration('gravity_model'), value_type=str),
                 'description_dir': str(description),
             }]),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', str(sdk / 'config' / 't701_ht.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('simulate', default_value='true',
                              description='true：仿真后端，false：CAN 电机 / true: simulated backend, false: physical CAN motors'),
        DeclareLaunchArgument('arms', default_value='dual',
                              choices=['left', 'right', 'dual']),
        DeclareLaunchArgument('enable_on_start', default_value='false',
                              description='仅真机：在启动时显式使能运动 / Hardware only: explicitly enable motion at startup'),
        DeclareLaunchArgument('state_rate', default_value='50.0'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('gripper_model', default_value='auto', choices=['auto', 'true', 'false'],
                              description='真机和双臂仿真默认使用带夹爪模型 / Use the gripper model by default on hardware and in dual-arm simulation'),
        DeclareLaunchArgument('gravity_model', default_value='auto', choices=['auto', 'standard', 'gripper'],
                              description='真机重力前馈模型，auto 跟随控制模型 / Hardware gravity feedforward model; auto follows the control model'),
        OpaqueFunction(function=_nodes),
    ])
