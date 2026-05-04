from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    network_status_node = Node(
        package='tortoisebotpromax_firmware',
        executable='network_status_publisher_node',
        name='network_status_publisher',
        output='screen'
    )

    return LaunchDescription([
        network_status_node
    ])
