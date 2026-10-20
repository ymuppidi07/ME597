from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description(): #launching the map

    namespace = LaunchConfiguration('namespace')

    slam_launch = IncludeLaunchDescription( #builds the map and estimates the robot position
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('turtlebot4_navigation'), 'launch', 'slam.launch.py')
        ),   
        launch_arguments = {'namespace': namespace}.items()
        )

    rviz_launch = IncludeLaunchDescription( #opens RViz so you can see the robot and map
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('turtlebot4_viz'), 'launch', 'view_robot.launch.py')
        ),
        launch_arguments = {'namespace': namespace}.items()
        )

    return LaunchDescription([DeclareLaunchArgument('namespace', default_value="/robot"), slam_launch, rviz_launch])