from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_share = get_package_share_directory('roboteq_mid360_bringup')

    twist_mux_yaml = os.path.join(pkg_share, 'config', 'twist_mux.yaml')
    pc_to_scan_yaml = os.path.join(pkg_share, 'config', 'pc_to_scan.yaml')
    slam_yaml = os.path.join(pkg_share, 'config', 'slam_toolbox.yaml')

    return LaunchDescription([
        Node(
            package='twist_mux',
            executable='twist_mux',
            name='twist_mux',
            parameters=[twist_mux_yaml],
            output='screen'
        ),

        Node(
            package='roboteq_mid360_bringup',
            executable='roboteq_base_node',
            name='roboteq_base',
            parameters=[{
                'left_port': '/dev/ttyACM0',
                'right_port': '/dev/ttyACM1',
                'max_cmd': 800
            }],
            output='screen'
        ),

        Node(
            package='roboteq_mid360_bringup',
            executable='roboteq_odom_node',
            name='roboteq_odom',
            parameters=[{
                'left_port': '/dev/ttyACM0',
                'right_port': '/dev/ttyACM1',
                'wheel_diameter_m': 0.12,
                'track_width_m': 0.60,           # CHANGE THIS
                'counts_per_wheel_rev': 131000.0
            }],
            output='screen'
        ),

        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pc_to_scan',
            parameters=[pc_to_scan_yaml],
            output='screen'
        ),

        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            parameters=[slam_yaml],
            output='screen'
        ),
    ])
