from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='pose2grasp_core',
            executable='pose_detector',
            name='pose_detector',
            output='screen',
            parameters=[{'model_type': 'xgboost'}]
        ),
        Node(
            package='pose2grasp_core',
            executable='object_detector',
            name='object_detector',
            output='screen'
        ),
        # Grasp Executor is typically run manually after detection, 
        # but we can include it here if we want it to wait for files.
        # For now, we'll leave it out of the main launch or add it with a condition.
    ])
