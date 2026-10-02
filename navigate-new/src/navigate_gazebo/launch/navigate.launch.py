"""Bring up section A: fixed-base bimanual pick and place.

    ros2 launch navigate_gazebo pnp.launch.py
    ros2 launch navigate_gazebo pnp.launch.py autostart:=false   # sim only

The controller spawners run STRICTLY ONE AFTER ANOTHER. Running them in
parallel makes them contend for the controller_manager lock, and the task can
then start while an arm controller is still inactive - which silently leaves one
arm out of the grasp.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, RegisterEventHandler,
                            TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

WORLD = 'navigate'


def generate_launch_description():
    pkg_gz = get_package_share_directory('navigate_gazebo')
    pkg_desc = get_package_share_directory('navigate_description')
    pkg_beh = get_package_share_directory('navigate_behavior')

    autostart = DeclareLaunchArgument(
        'autostart', default_value='true',
        description='Run the pick-and-place task automatically')

    set_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.join(pkg_gz, 'models'))

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'),
            'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': '-r -v3 ' + os.path.join(pkg_gz, 'worlds',
                                                WORLD + '.sdf')}.items())

    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(pkg_desc, 'urdf',
                                        'robot.urdf.xacro')]),
        value_type=str)

    rsp = Node(package='robot_state_publisher',
               executable='robot_state_publisher', output='screen',
               parameters=[{'robot_description': robot_description,
                            'use_sim_time': True}])

    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description',
                            '-name', 'navigate_bimanual',
                            '-x', '0', '-y', '0', '-z', '0.005'])

    grasp_topics = []
    for obj in ('bottle', 'bowl', 'box'):
        grasp_topics += [
            f'/grasp/{obj}/attach@std_msgs/msg/Empty]gz.msgs.Empty',
            f'/grasp/{obj}/detach@std_msgs/msg/Empty]gz.msgs.Empty',
            f'/grasp/{obj}/state@std_msgs/msg/String[gz.msgs.StringMsg',
        ]

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/camera@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            # workspace camera: the sensor section D's perception runs on
            '/workspace_cam@sensor_msgs/msg/Image[gz.msgs.Image',
            '/workspace_cam_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/tf_gz@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            # Ground-truth model poses -> the verification node scores the run
            # from these instead of anyone eyeballing the video.
            f'/world/{WORLD}/dynamic_pose/info@tf2_msgs/msg/TFMessage'
            '[gz.msgs.Pose_V',
        ] + grasp_topics,
        remappings=[('/tf_gz', '/tf'),
                    (f'/world/{WORLD}/dynamic_pose/info', '/model_poses')],
        parameters=[{'use_sim_time': True}])

    def spawner(name):
        return Node(package='controller_manager', executable='spawner',
                    output='screen', arguments=[name])

    jsb = spawner('joint_state_broadcaster')
    left = spawner('left_arm_controller')
    right = spawner('right_arm_controller')
    grip = spawner('gripper_controller')

    params = os.path.join(pkg_beh, 'config', 'nav.yaml')

    task = Node(package='navigate_behavior', executable='nav_node',
                output='screen',
                parameters=[params, {'use_sim_time': True,
                                     'autostart': LaunchConfiguration(
                                         'autostart')}])
    perception = Node(package='navigate_behavior',
                      executable='perception_node', output='screen',
                      parameters=[params, {'use_sim_time': True}])
    verify = Node(package='navigate_behavior', executable='verify_node',
                  output='screen',
                  parameters=[params, {'use_sim_time': True}])

    chain = [
        RegisterEventHandler(OnProcessExit(target_action=spawn,
                                           on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb,
                                           on_exit=[left])),
        RegisterEventHandler(OnProcessExit(target_action=left,
                                           on_exit=[right])),
        RegisterEventHandler(OnProcessExit(target_action=right,
                                           on_exit=[grip])),
        RegisterEventHandler(OnProcessExit(
            target_action=grip,
            on_exit=[TimerAction(period=3.0,
                                 actions=[perception, verify, task])])),
    ]

    return LaunchDescription([autostart, set_path, gz_sim, rsp, spawn, bridge]
                             + chain)
