import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # 載入已建好的地圖 (.pbstream)，只做定位不建圖，讓 map 座標與 waypoints.csv 一致
    pkg_share_dir = get_package_share_directory('my_cartographer_config')
    lua_config_path = os.path.join(pkg_share_dir, 'config')

    # 預設地圖：<workspace 上一層>/map/map_20261105_1722.pbstream
    # share 目錄 = <ws>/install/my_cartographer_config/share/my_cartographer_config，往上 4 層就是 workspace，
    # 所以資料夾改名後（重新 build 一次）預設路徑會自動跟著變，不用再改這裡
    ws_dir = os.path.abspath(os.path.join(pkg_share_dir, '..', '..', '..', '..'))
    default_map = os.path.join(os.path.dirname(ws_dir), 'map', 'map_20261105_1722.pbstream')

    map_file = LaunchConfiguration('map')
    map_arg = DeclareLaunchArgument(
        'map',
        default_value=default_map,
        description='要載入的 Cartographer 地圖 (.pbstream)'
    )

    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{
            'use_sim_time': False
        }],
        arguments=[
            '-configuration_directory', lua_config_path,
            '-configuration_basename', 'hokuyo_2d_localization.lua',
            '-load_state_filename', map_file,
            '-load_frozen_state', 'true',
        ],
        remappings=[
            ('scan', '/scan'),
            ('imu', '/imu/data_fixed')
        ]
    )

    occupancy_grid_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'resolution': 0.05,
            'publish_period_sec': 1.0
        }]
    )

    return LaunchDescription([
        map_arg,
        cartographer_node,
        occupancy_grid_node
    ])
