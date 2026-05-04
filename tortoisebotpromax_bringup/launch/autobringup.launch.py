import os
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable, IncludeLaunchDescription, DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_ros
from launch_ros.actions import LifecycleNode, Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    firmware_dir = os.path.join(get_package_share_directory('tortoisebotpromax_firmware'), 'launch')
    navigation_dir = os.path.join(get_package_share_directory('tortoisebotpromax_navigation'), 'launch')
    rviz_launch_dir = os.path.join(get_package_share_directory('tortoisebotpromax_description'), 'launch')
    gazebo_launch_dir = os.path.join(get_package_share_directory('tortoisebotpromax_gazebo'), 'launch')
    cartographer_launch_dir = os.path.join(get_package_share_directory('tortoisebotpromax_slam'), 'launch')
    slam_launch_dir = os.path.join(get_package_share_directory('tortoisebotpromax_slam'), 'launch')
    rviz_config_path = os.path.join(get_package_share_directory('tortoisebotpromax_description'), 'rviz/simulation.rviz')
    X4_Pro_params_dir = os.path.join(get_package_share_directory('tortoisebotpromax_firmware'), 'config', 'X4_Pro_params.yaml')

    classic = LaunchConfiguration('classic')
    #map_directory_classic = "/home/humble/ttb_ws_classic_live/src/aws-robomaker-small-house-world/maps/turtlebot3_waffle_pi/map.yaml"
    map_directory_classic = os.path.join(get_package_share_directory('aws_robomaker_small_house_world'), 'maps', 'turtlebot3_waffle_pi', 'map.yaml')
    map_directory_ign = os.path.join(get_package_share_directory('tortoisebotpromax_navigation'), 'maps', 'nav2_test_map.yaml')
    
    params_directory_classic = os.path.join(get_package_share_directory('tortoisebotpromax_navigation'), 'config', 'nav2_params.yaml')
    params_directory_ign = os.path.join(get_package_share_directory('tortoisebotpromax_navigation'), 'config', 'nav2_params_ign.yaml')

    map_directory = PythonExpression(["'", map_directory_ign, "' if '", classic, "' == 'False' else '", map_directory_classic, "'"])
    params_directory = PythonExpression(["'", params_directory_ign, "' if '", classic, "' == 'False' else '", params_directory_classic, "'"])


    map_file = LaunchConfiguration('map_file')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    exploration = LaunchConfiguration('exploration')
    joy = LaunchConfiguration('joy')

    is_classic_sim = PythonExpression([use_sim_time, " and ", classic])
    is_ign_sim = PythonExpression([use_sim_time, " and not ", classic])

    rviz_launch_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rviz_launch_dir, 'rviz.launch.py')),
        condition=IfCondition(use_sim_time),
        launch_arguments={'use_sim_time': use_sim_time,
                          'classic': classic,
                          "rvizconfig": rviz_config_path}.items())

    state_publisher_launch_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rviz_launch_dir, 'state_publisher.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time,
                          'classic': classic}.items())

    gazebo_classic_launch_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_launch_dir, 'gazebo.launch.py')),
        condition=IfCondition(is_classic_sim),
        launch_arguments={'use_sim_time': use_sim_time}.items())

    gazebo_ign_launch_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_launch_dir, 'ignition_sim.launch.py')),
        condition=IfCondition(is_ign_sim),
        launch_arguments={'use_sim_time': use_sim_time}.items())

    navigation_classic_launch_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(navigation_dir, 'navigation.launch.py')),
        condition=IfCondition(PythonExpression(["not ", use_sim_time, " or ", classic])),
        launch_arguments={'exploration': exploration,
                          'map_file': map_file,
                          'params_file': params_file,
                          'use_sim_time': use_sim_time}.items())

    navigation_ign_slam_launch_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(navigation_dir, 'navigation_slam.launch.py')),
        condition=IfCondition(PythonExpression([is_ign_sim, " and ", exploration])),
        launch_arguments={'use_sim_time': use_sim_time}.items())

    navigation_ign_map_launch_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(navigation_dir, 'navigation_mapbased.launch.py')),
        condition=IfCondition(PythonExpression([is_ign_sim, " and not ", exploration])),
        launch_arguments={'use_sim_time': use_sim_time,
                          'map': map_file}.items())

    cartographer_launch_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(cartographer_launch_dir, 'cartographer.launch.py')),
        condition=IfCondition(exploration),
        launch_arguments={'exploration': exploration,
                          'use_sim_time': use_sim_time}.items())

    ydlidar_launch_cmd = LifecycleNode(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        condition=IfCondition(PythonExpression(["not ", use_sim_time])),
        output='screen',
        emulate_tty=True,
        parameters=[X4_Pro_params_dir],
        namespace='/')

    wheel_odom_node = Node(
        package='tortoisebotpromax_firmware',
        executable='wheel_odometry.py',
        name='wheel_odometry',
        output='screen',
        condition=IfCondition(PythonExpression(["not ", use_sim_time])))

    network_status_node = Node(
        package='tortoisebotpromax_firmware',
        executable='network_status_publisher_node',
        name='network_status_publisher',
        output='screen',
        condition=IfCondition(PythonExpression(["not ", use_sim_time])))

    auto_joy_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(firmware_dir, 'auto_joy_teleop.launch.py')),
        condition=IfCondition(PythonExpression(["not ", use_sim_time, " and ", joy])))

    realsense_launch_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(firmware_dir, 'realsense_d435i.launch.py')),
        condition=IfCondition(PythonExpression(["not ", use_sim_time])))

    esp_reset_cmd = ExecuteProcess(
        cmd=['esptool', '--port', '/dev/esp', '--after', 'hard_reset', 'run'],
        output='screen',
        condition=IfCondition(PythonExpression(["not ", use_sim_time]))
    )

    microros_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(firmware_dir, 'micro_ros.launch.py')),
        condition=IfCondition(PythonExpression(["not ", use_sim_time])))

    microros_delayed_cmd = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=esp_reset_cmd,
            on_exit=[microros_node]
        )
    )

    default_ign_map = os.path.join(get_package_share_directory('tortoisebotpromax_navigation'), 'maps', 'nav2_test_map.yaml')

    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),

        DeclareLaunchArgument(
            name='use_sim_time', 
            default_value='False',
            description='Flag to enable use_sim_time (False for real sensors)'),
        
        DeclareLaunchArgument(
            name='classic', 
            default_value='False',
            description='Flag to enable Gazebo Classic (only when use_sim_time:=True)'),

        DeclareLaunchArgument(
            name='exploration', 
            default_value='True',
            description='Flag to enable exploration'),

        DeclareLaunchArgument(
            name='map_file', 
            default_value=map_directory,
            description='Map to be used'),

        DeclareLaunchArgument(
            name='params_file', 
            default_value=params_directory,
            description='Parameters to be used'),

        DeclareLaunchArgument(
            name='joy', 
            default_value='True',
            description='To enable joystick control'),

        rviz_launch_cmd,
        gazebo_classic_launch_cmd,
        gazebo_ign_launch_cmd,
        state_publisher_launch_cmd,
        ydlidar_launch_cmd,
        navigation_classic_launch_cmd,
        navigation_ign_slam_launch_cmd,
        navigation_ign_map_launch_cmd,
        cartographer_launch_cmd,
        #slam_launch_cmd,
        wheel_odom_node,
        auto_joy_cmd,
        realsense_launch_cmd,
        esp_reset_cmd,
        microros_delayed_cmd,
        network_status_node
    ])
