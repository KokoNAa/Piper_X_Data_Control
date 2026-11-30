from pathlib import Path
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from touchgen_quest3_sim.kinematics import dual_description


def generate_launch_description():
    config = str(Path.home() / 'agx_arm_ws/quest3_sim_runtime/quest3_sim.rviz')
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', '87'),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace='quest3_sim',
             parameters=[{'robot_description': ParameterValue(dual_description(), value_type=str)}],
             remappings=[('joint_states', 'model/joint_states')]),
        Node(package='touchgen_quest3_sim', executable='quest_bridge', output='screen'),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             namespace='quest3_sim', arguments=['-d', config], output='screen'),
    ])
