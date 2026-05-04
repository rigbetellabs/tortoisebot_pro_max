#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch.actions import (ExecuteProcess, DeclareLaunchArgument,
                             SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    gui = LaunchConfiguration('gui')

    desc_pkg   = FindPackageShare('tortoisebotpromax_description').find(
                     'tortoisebotpromax_description')
    gazebo_pkg = FindPackageShare('tortoisebotpromax_gazebo').find(
                     'tortoisebotpromax_gazebo')
    nav_pkg    = FindPackageShare('tortoisebotpromax_navigation').find(
                     'tortoisebotpromax_navigation')

    ekf_config = os.path.join(nav_pkg, 'config', 'ekf.yaml')

    default_world = os.path.join(gazebo_pkg, 'worlds', 'nav2_test_world.sdf')  
    offline_world = os.path.join(gazebo_pkg, 'models', 'worlds', 'world_only.sdf')
    xacro_file = os.path.join(desc_pkg, 'urdf', 'tortoisebotpromax_sim.xacro')

    world = LaunchConfiguration('world')
    spawn_world_objects = LaunchConfiguration('spawn_world_objects')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    gz_scan_topic = '/scan' 

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([

        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('spawn_world_objects', default_value='false'),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),

        SetEnvironmentVariable(
            name='IGN_GAZEBO_RESOURCE_PATH',
            value=[
                os.path.join('/opt/ros/humble', 'share'), ':',
                os.path.join(gazebo_pkg, 'models'), ':',
                os.path.join(gazebo_pkg, 'worlds'),
            ]
        ),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'robot_description': robot_description,
                'publish_frequency': 50.0,
            }]
        ),

        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='ros_gz_bridge',
            arguments=[
                '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
                '/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
                '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
                # Bridge model-namespaced TF topic, remap to /tf
                '/model/tortoisebotpromax/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
                gz_scan_topic + '@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
                '/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
                '/camera/image@sensor_msgs/msg/Image[ignition.msgs.Image',
                '/camera/depth_image@sensor_msgs/msg/Image[ignition.msgs.Image',
                '/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
                '/camera/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked',
            ],
            remappings=[
                ('/model/tortoisebotpromax/tf', '/tf'),
                (gz_scan_topic, '/scan'),
                ('/camera/image', '/camera/image_raw'),
                ('/camera/depth_image', '/camera/depth/image_raw'),
            ],
            parameters=[{
                'use_sim_time': True,
                'qos_overrides./tf_static.publisher.durability': 'transient_local',
                'qos_overrides./scan.publisher.reliability': 'reliable',
            }],
            output='screen'
        ),

        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='joint_state_bridge',
            arguments=[
                '/world/default/model/tortoisebotpromax/joint_state'
                '@sensor_msgs/msg/JointState[ignition.msgs.Model'
            ],
            remappings=[(
                '/world/default/model/tortoisebotpromax/joint_state',
                '/joint_states'
            )],
            parameters=[{'use_sim_time': True}],
            output='screen'
        ),

        ExecuteProcess(
            cmd=['ign', 'gazebo', '-r', world],
            output='screen',
            condition=IfCondition(gui)
        ),

        ExecuteProcess(
            cmd=['ign', 'gazebo', '-r', '-s', world],
            output='screen',
            condition=UnlessCondition(gui)
        ),

        TimerAction(period=2.0, actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                output='screen',
                arguments=[
                    '-file', os.path.join(
                        gazebo_pkg, 'models', 'worlds', 'model.sdf'),
                    '-allow_renaming', 'false',
                ],
            )
        ], condition=IfCondition(spawn_world_objects)),

        TimerAction(period=2.0, actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                output='screen',
                arguments=[
                    '-name', 'tortoisebotpromax',
                    '-topic', 'robot_description',
                    '-x', spawn_x,
                    '-y', spawn_y,
                    '-z', '0.01',
                ],
            )
        ]),
        TimerAction(period=4.0, actions=[
            Node(
                package='robot_localization',
                executable='ekf_node',
                name='ekf_filter_node',
                output='screen',
                parameters=[ekf_config],
                remappings=[
                    ('odometry/filtered', '/odometry/filtered'),
                ],
            )
        ]),
    ])
