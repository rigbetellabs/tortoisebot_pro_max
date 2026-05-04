from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import launch_ros.actions
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='False',
            description='Use simulation (Gazebo) clock if True'
        ),
        launch_ros.actions.Node(
          parameters=[
            get_package_share_directory("tortoisebotpromax_slam") + '/config/slam_toolbox_params.yaml',
            {'use_sim_time': use_sim_time}
          ],
          package='slam_toolbox',
          executable='async_slam_toolbox_node',
          name='slam_toolbox',
          output='screen'
        )
    ])