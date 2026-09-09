from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description(): #launching both the publisher and subscriber nodes at once
    return LaunchDescription([
        Node(package='task_1', executable='talker'), #publisher
        Node(package='task_1', executable='listener') #subscriber
    ])