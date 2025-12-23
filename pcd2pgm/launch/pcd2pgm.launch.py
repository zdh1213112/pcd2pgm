#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 获取包路径
    pkg_dir = get_package_share_directory('pcd2pgm')
    
    # 创建节点
    pcd2pgm_node = Node(
        package='pcd2pgm',
        executable='pcd2pgm',
        name='pcd2pgm',
        output='screen',
        parameters=[{
            'file_directory': '/home/zhangdh/fast_lio_ws/Map/',
            'file_name': 'global_sparse3_copy',
            'thre_z_min': 0.1,
            'thre_z_max': 1.5,
            'flag_pass_through': 0,
            'thre_radius': 0.5,
            'thres_point_count': 10,
            'map_resolution': 0.05,
            'map_topic_name': 'map'
        }]
    )
    
    return LaunchDescription([
        pcd2pgm_node
    ])
