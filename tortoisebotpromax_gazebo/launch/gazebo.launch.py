import launch
from launch.substitutions import Command, LaunchConfiguration
import launch_ros
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory('tortoisebotpromax_gazebo')
    world_path = os.path.join(pkg_share, 'worlds', 'small_house.world')
    use_sim_time = LaunchConfiguration('use_sim_time')

    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    return launch.LaunchDescription([
        launch.actions.DeclareLaunchArgument(name='use_sim_time', default_value='True',
                                description='Flag to enable use_sim_time'),

        launch.actions.IncludeLaunchDescription(
            launch.launch_description_sources.PythonLaunchDescriptionSource(
                os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py')
            ),
            launch_arguments={'world': world_path, 'verbose': 'true'}.items(),
        ),

        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=['-entity', 'tortoisebotpromax', '-topic', 'robot_description', '-z', '0.1'],
            parameters= [{'use_sim_time': use_sim_time}],
            output='screen'),
    ])
    
