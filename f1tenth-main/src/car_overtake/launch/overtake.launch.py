"""超車整套啟動：overtaking_ros2（地圖資產、決策）+ car_control（局部路徑 Pure Pursuit）
+ car_overtake（加速版 path_generation、自動恢復版 relative_state、輸入轉接 overtake_inputs、
  安全仲裁 overtake_supervisor）。

    ros2 launch car_overtake overtake.launch.py map_id:=map_20261105_1722 [bundle_id:=v1] [max_speed:=1.0]

maps_root 預設是 <工作區上一層>/map/overtake_maps（build_overtake_map 的輸出位置）；
manifest_sha256 沒給就讀 <maps_root>/<map_id>/<bundle_id>.sha256；map_id 沒給就用最新建的那一份。

前提（由車上原本的流程負責）：定位（TF map->base_link）、VESC（/odom、drive_to_vesc_bridge）、
雙車通訊 car_v2v（/v2v/opponent、/v2v/peer_alive）。

預設不會控制車子：supervisor 要持續收到 /overtake/enable=True 才會輸出 /drive（GUI 的「啟用」開關）。
"""
import json
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def default_maps_root():
    ws = os.environ.get('CAR_WS') or os.path.abspath(os.path.join(
        get_package_share_directory('car_overtake'), '..', '..', '..', '..'))
    return os.path.join(os.path.dirname(ws), 'map', 'overtake_maps')


def setup(context):
    val = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    root = Path(val('maps_root')).expanduser()
    map_id, bundle_id = val('map_id'), val('bundle_id')
    if not map_id:
        bundles = sorted(root.glob('*/v*/bundle.json'), key=lambda p: p.stat().st_mtime)
        if not bundles:
            raise RuntimeError(f'{root} 裡沒有地圖資產，先執行 ros2 run car_overtake build_overtake_map')
        map_id, bundle_id = bundles[-1].parent.parent.name, bundles[-1].parent.name
    bundle = root / map_id / bundle_id
    sha = val('manifest_sha256')
    if not sha:
        sha_file = root / map_id / f'{bundle_id}.sha256'
        if not sha_file.exists():
            raise RuntimeError(f'找不到 {sha_file}，請用 manifest_sha256:= 指定')
        sha = sha_file.read_text().split()[0]
    from overtaking_ros2.map_assets import verify_bundle
    manifest = verify_bundle(root, map_id, bundle_id, sha)      # 跟原版 launch 一樣先驗證整包資產
    config = json.loads((bundle / manifest['planning_report']).read_text())
    ot_share = get_package_share_directory('overtaking_ros2')
    model_file = os.path.join(ot_share, 'config', 'vehicle_model.yaml')
    import yaml
    model = yaml.safe_load(Path(model_file).read_text())
    common = dict(maps_root=str(root), manifest_sha256=sha)

    def node(name, params, package='overtaking_ros2', executable=None):
        return Node(package=package, executable=executable or name, name=name, namespace='overtaking',
                    parameters=[params], output='screen')

    # 跟 overtaking_ros2/launch/vehicle.launch.py 相同的五個節點，其中兩個換成 car_overtake 的改良版：
    #   path_generation -> 加速版（候選取樣查表）、relative_state -> 自動恢復版、
    #   overtaking_decision -> 路徑有效期可調（max_plan_age）
    stack = [
        node('map_assets', dict(common, map_id=map_id, bundle_id=bundle_id)),
        node('path_generation', dict(common, model_file=model_file),
             package='car_overtake', executable='overtake_path_generation'),
        node('overtaking_decision', dict(common, model_file=model_file, ego_body_frame='base_link',
                                         max_plan_age=float(val('max_plan_age'))),
             package='car_overtake', executable='overtake_decision'),
        node('pure_pursuit', dict(
            path_source='target_path', base_frame='base_link', geometry_id=manifest['geometry_id'],
            control_period=.05, target_max_age=float(val('max_plan_age')), pose_max_age=.15,
            lookahead=config['pp_lookahead_m'], speed=config['speed_mps'],
            wheelbase=model['lf'] + model['lr'], max_steering=min(-model['s_min'], model['s_max'])),
            package='car_control', executable='pure_pursuit_tf'),
    ]
    relative = node('relative_state', dict(
        geometry_id=manifest['geometry_id'], geometry_dir=str(bundle / 'geometry'),
        map_yaml=str(bundle / manifest['map_yaml']), ego_body_frame='base_link',
        opponent_body_frame='opponent/base_link', ego_odom='/overtaking/input/ego_odom',
        opponent_odom='/overtaking/input/opponent_odom', steering_topic='/overtaking/input/steering',
        max_speed_mps=3.0), package='car_overtake', executable='overtake_relative_state')
    inputs = Node(package='car_overtake', executable='overtake_inputs', name='overtake_inputs',
                  output='screen', parameters=[{'imu_topic': val('imu_topic')}])
    supervisor = Node(package='car_overtake', executable='overtake_supervisor', name='overtake_supervisor',
                      output='screen', parameters=[{
                          'max_speed': float(val('max_speed')),
                          'require_peer': val('require_peer').lower() == 'true'}])
    print(f'[car_overtake] 地圖資產 {bundle}（SHA {sha[:12]}…）', flush=True)
    return stack + [relative, inputs, supervisor]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('maps_root', default_value=default_maps_root()),
        DeclareLaunchArgument('map_id', default_value='', description='空 = 最新建的地圖資產'),
        DeclareLaunchArgument('bundle_id', default_value='v1'),
        DeclareLaunchArgument('manifest_sha256', default_value='', description='空 = 讀 <bundle_id>.sha256'),
        DeclareLaunchArgument('max_speed', default_value='1.0', description='安全仲裁的速度上限 m/s'),
        DeclareLaunchArgument('imu_topic', default_value='',
                              description='偏航角速度改用 IMU（例如 /sensors/imu/raw）；空 = 用 /odom'),
        DeclareLaunchArgument('require_peer', default_value='true', description='雙車通訊斷線就停車'),
        DeclareLaunchArgument('max_plan_age', default_value='0.35',
                              description='決策路徑有效期（秒）；原版 0.25，見 decision_node.py'),
        # numba JIT 快取放在可寫、會保留的位置：第二次啟動起不用重新編譯（首次約 7 秒）
        SetEnvironmentVariable('NUMBA_CACHE_DIR', os.path.expanduser('~/.cache/numba_overtake')),
        OpaqueFunction(function=setup),
    ])
