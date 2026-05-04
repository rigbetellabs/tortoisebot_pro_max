from launch import LaunchDescription
from launch.actions import ExecuteProcess

def generate_launch_description():
    return LaunchDescription([
        ExecuteProcess(
            cmd=[
                '/home/humble/uros_ws/install/micro_ros_agent/lib/micro_ros_agent/micro_ros_agent',
                'serial', '--dev', '/dev/esp', '-b', '921600'
            ],
            output='screen',
            name='micro_ros_agent'
        ),
    ])
