from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    # UR5 Simulation (using ur_simulation_gazebo if available, or a generic gazebo spawn)
    # Since we don't have the full UR ROS 2 driver installed in this environment, 
    # we will mock the simulation launch or assume standard packages are present.
    
    # This is a placeholder for the actual UR5 simulation launch.
    # In a real setup, you would include 'ur_simulation_gazebo' launch files.
    
    return LaunchDescription([
        # Start Gazebo
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('gazebo_ros'), 'launch', 'gazebo.launch.py'
                ])
            ]),
        ),
        
        # Spawn UR5 (Mock)
        # Node(
        #     package='gazebo_ros',
        #     executable='spawn_entity.py',
        #     arguments=['-entity', 'ur5', '-topic', 'robot_description'],
        #     output='screen'
        # ),
        
        # Start our nodes
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('pose2grasp_core'), 'launch', 'pose2grasp.launch.py'
                ])
            ])
        )
    ])
