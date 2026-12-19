"""Contestant navigation entry point. Start exam_sim separately."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # Add the localization and planning nodes or include your Nav2 launch.
        Node(package='rc2027_exam', executable='student_lidar_mission',
             parameters=[{'use_sim_time': True}]),
    ])
