"""spawn_robot.launch.py
Start the assessment world first (see its README), then run this to:
robot_state_publisher -> spawn in Gazebo -> ros_gz_bridge -> ros2_control spawners."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('bay_bot')
    xacro_file = os.path.join(pkg, 'urdf', 'bay_bot.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    args = [DeclareLaunchArgument(n, default_value=v) for n, v in
            [('x', '0.0'), ('y', '0.0'), ('z', '0.07'), ('yaw', '0.0')]]

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', 'bay_bot',
                            '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                            '-z', LaunchConfiguration('z'), '-Y', LaunchConfiguration('yaw')])

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  parameters=[{'config_file': os.path.join(pkg, 'config', 'bridge.yaml'),
                               'use_sim_time': True}])

    def spawner(name, extra=None):
        a = [name, '--controller-manager', '/controller_manager']
        if extra:
            a += ['--controller-ros-args', extra]
        return Node(package='controller_manager', executable='spawner', arguments=a)

    jsb = spawner('joint_state_broadcaster')
    # Remap diff-drive topics to the conventional names (/cmd_vel, /odom, /tf)
    diff = spawner('diff_drive_controller',
                   '-r /diff_drive_controller/cmd_vel:=/cmd_vel '
                   '-r /diff_drive_controller/odom:=/odom '
                   '-r /diff_drive_controller/tf_odometry:=/tf')
    arms = spawner('arm_controller')

    # Controllers can only load once the robot exists in Gazebo.
    after_spawn = RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb]))
    after_jsb = RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[diff, arms]))

    return LaunchDescription(args + [rsp, spawn, bridge, after_spawn, after_jsb])
