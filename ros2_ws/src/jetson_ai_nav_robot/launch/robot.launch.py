from launch import LaunchDescription


from launch.actions import DeclareLaunchArgument


from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([
        FindPackageShare('jetson_ai_nav_robot'), 'config', 'robot_params.yaml'
    ])

    use_camera = LaunchConfiguration('use_camera')
    use_serial = LaunchConfiguration('use_serial')

    return LaunchDescription([
        DeclareLaunchArgument('use_camera', default_value='true'),
        DeclareLaunchArgument('use_serial', default_value='true'),

        Node(
            package='jetson_ai_nav_robot',
            executable='camera_node',
            name='camera_node',
            output='screen',
            parameters=[params],
            condition=None,
        ),
        Node(
            package='jetson_ai_nav_robot',
            executable='yolo_detection_node',
            name='yolo_detection_node',
            output='screen',
            parameters=[params],
        ),
        Node(
            package='jetson_ai_nav_robot',
            executable='target_tracking_node',
            name='target_tracking_node',
            output='screen',
            parameters=[params],
        ),
        Node(
            package='jetson_ai_nav_robot',
            executable='navigation_node',
            name='navigation_node',
            output='screen',
            parameters=[params],
        ),
        Node(
            package='jetson_ai_nav_robot',
            executable='serial_bridge_node',
            name='serial_bridge_node',
            output='screen',
            parameters=[params],
        ),
        Node(
            package='jetson_ai_nav_robot',
            executable='safety_supervisor_node',
            name='safety_supervisor_node',
            output='screen',
            parameters=[params],
        ),
        Node(
            package='jetson_ai_nav_robot',
            executable='performance_logger_node',
            name='performance_logger_node',
            output='screen',
            parameters=[params],
        ),
    ])
