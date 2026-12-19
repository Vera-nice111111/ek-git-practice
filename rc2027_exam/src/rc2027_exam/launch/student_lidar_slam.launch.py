"""SLAM / localization entry point for direction A (3D LiDAR).

Two modes in one file (clear for the defense):
  mode:=slam          Build a NEW map. RTAB-Map publishes map->exam_odom,
                      saves to database_path, saves 2D/3D maps on exit.
  mode:=localization  Load an EXISTING map from database_path in localization
                      mode (no new nodes added), publish map->exam_odom.

student_localization_bridge always republishes that TF chain as the exam
interface (/exam/localization/pose and /path).

Usage:
  # build a fresh map
  ros2 launch rc2027_exam student_lidar_slam.launch.py mode:=slam \
      database_path:=/home/zxh/src/rc2027_exam/src/rc2027_exam/maps/maze.db
  # later, localize on it
  ros2 launch rc2027_exam student_lidar_slam.launch.py mode:=localization \
      database_path:=/home/zxh/src/rc2027_exam/src/rc2027_exam/maps/maze.db
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    mode = arg('mode') or 'slam'
    database = arg('database_path') or os.path.expanduser(
        '~/src/rc2027_exam/src/rc2027_exam/maps/maze.db')
    os.makedirs(os.path.dirname(database), exist_ok=True)

    rtabmap_params = {
        'use_sim_time': True,
        'frame_id': 'exam_base_footprint',
        'odom_frame_id': 'exam_odom',
        'map_frame_id': 'map',
        'publish_tf': True,
        'database_path': database,
        'subscribe_scan_cloud': True,
        'scan_cloud_topic': '/exam/lidar/points',
        'subscribe_scan': False,
        'subscribe_rgb': False,
        'subscribe_depth': False,
        'visual_odometry': False,
        'odom_topic': '/exam/drive_controller/odom',
        'approx_sync': True,
        'qos': 2,
    }
    if mode == 'localization':
        rtabmap_params['Mem/IncrementalMemory'] = 'false'
    else:
        rtabmap_params['Mem/IncrementalMemory'] = 'true'
        rtabmap_params['delete_db_on_start'] = True
        rtabmap_params['publish_3d_maps'] = True

    rtabmap = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        parameters=[rtabmap_params],
        remappings=[('scan_cloud', '/exam/lidar/points')],
        output='screen',
    )

    bridge = Node(
        package='rc2027_exam',
        executable='student_localization_bridge',
        name='student_localization_bridge',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return [rtabmap, bridge]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'mode', default_value='slam', choices=['slam', 'localization'],
            description='slam: build a new map; localization: load existing map.'),
        DeclareLaunchArgument(
            'database_path', default_value='',
            description='Absolute path to the RTAB-Map .db (created in slam, read in localization).'),
        OpaqueFunction(function=launch_setup),
    ])
