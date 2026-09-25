from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description(): #launching the PID subscriber node
    return LaunchDescription([
        Node(package='task_3', executable='pid_speed_controller') #subscriber
    ])