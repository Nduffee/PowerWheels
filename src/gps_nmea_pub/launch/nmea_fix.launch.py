from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='gps_nmea_pub',
            executable='nmea_navsat_node',
            name='nmea_navsat_node',
            output='screen',
            parameters=[{
                'port': '/dev/ttyUSB1',
                'baud': 115200,
                'topic': '/fix',
                'frame_id': 'gps_link',
                'publish_from': 'gga',
                'require_fix': True,
            }]
        )
    ])
