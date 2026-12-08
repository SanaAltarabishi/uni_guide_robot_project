"""Publishes /robot_description + TF.  All dimensions are launch arguments, e.g.

   ros2 launch guide_robot description.launch.py wheel_separation:=0.46 torso_height:=0.66
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

DIMS = {
    'wheel_separation': '0.430',
    'wheel_radius':     '0.075',
    'base_length':      '0.500',
    'base_width':       '0.420',
    'base_height':      '0.200',
    'base_clearance':   '0.070',
    'torso_height':     '0.620',
    'head_height':      '0.340',
    'battery_x':        '-0.030',
    'battery_mass':     '5.0',
    'camera_rear_tilt': '0.12',
}

def generate_launch_description():
    pkg = FindPackageShare('guide_robot')
    xacro_file = PathJoinSubstitution([pkg, 'urdf', 'guide_robot.urdf.xacro'])

    args = [DeclareLaunchArgument(k, default_value=v) for k, v in DIMS.items()]
    args += [
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('joint_state_gui', default_value='false'),
    ]

    # LaunchConfiguration substitutions are expanded by the Command substitution
    cmd = ['xacro ', xacro_file] + [s for k in DIMS for s in (' ', k, ':=', LaunchConfiguration(k))]

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': ParameterValue(Command(cmd), value_type=str),
                     'use_sim_time': LaunchConfiguration('use_sim_time')}],
    )
    jsp = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        condition=IfCondition(LaunchConfiguration('joint_state_gui')),
    )
    rviz = Node(
        package='rviz2', executable='rviz2', output='screen',
        arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'guide_robot.rviz'])],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )
    return LaunchDescription(args + [rsp, jsp, rviz])
