"""GUI 內部的 ROS 2 節點：讀狀態（雷達、VESC、TF、地圖）、送搖操指令、呼叫 Cartographer 服務。"""
import collections
import math
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformException, TransformListener

try:
    from vesc_msgs.msg import VescStateStamped
except ImportError:  # 沒有 vesc_msgs 也能跑，只是不顯示電壓
    VescStateStamped = None

try:
    from cartographer_ros_msgs.srv import FinishTrajectory, GetTrajectoryStates, StartTrajectory, WriteState
except ImportError:
    FinishTrajectory = GetTrajectoryStates = StartTrajectory = WriteState = None

# cartographer_ros_msgs/TrajectoryStates
TRAJ_ACTIVE, TRAJ_FINISHED, TRAJ_FROZEN, TRAJ_DELETED = 0, 1, 2, 3


def _finish_req(trajectory_id):
    req = FinishTrajectory.Request()
    req.trajectory_id = trajectory_id
    return req


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class RosBridge:
    SERVO_CENTER = 0.5
    SERVO_MIN = 0.15
    SERVO_MAX = 0.85

    def __init__(self, map_frame='map', base_frame='base_link'):
        rclpy.init()
        self.node = Node('car_gui')
        self.map_frame = map_frame
        self.base_frame = base_frame
        self._lock = threading.Lock()

        # ---- 狀態 ----
        self._scan = None
        self._scan_times = collections.deque(maxlen=200)
        self._map = None
        self._map_seq = 0
        self._vesc = None
        self._vesc_time = 0.0
        # 校正分頁用：其他模組可以掛 callback 收原始訊息（在 ROS 執行緒呼叫，callback 要自己處理 thread-safety）
        self._listeners = {'scan': [], 'vesc': [], 'imu': []}

        # ---- 訂閱 ----
        self.node.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.node.create_subscription(OccupancyGrid, '/map', self._on_map, 10)
        if VescStateStamped is not None:
            self.node.create_subscription(VescStateStamped, '/sensors/core', self._on_vesc, 10)
        self.node.create_subscription(Imu, '/sensors/imu/raw', self._on_imu, qos_profile_sensor_data)

        # ---- 發布（搖操 / 緊急停止）----
        self.servo_pub = self.node.create_publisher(Float64, '/commands/servo/position', 10)
        self.speed_pub = self.node.create_publisher(Float64, '/commands/motor/speed', 10)

        # ---- TF ----
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self.node, spin_thread=False)

        # ---- 服務 ----
        self.finish_client = None
        self.write_client = None
        self.start_client = None
        self.states_client = None
        if FinishTrajectory is not None:
            self.finish_client = self.node.create_client(FinishTrajectory, '/finish_trajectory')
            self.write_client = self.node.create_client(WriteState, '/write_state')
            self.start_client = self.node.create_client(StartTrajectory, '/start_trajectory')
            self.states_client = self.node.create_client(GetTrajectoryStates, '/get_trajectory_states')

        self.executor = MultiThreadedExecutor(num_threads=3)
        self.executor.add_node(self.node)
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    def _spin(self):
        try:
            self.executor.spin()
        except Exception:  # noqa: BLE001  (shutdown 時會丟例外)
            pass

    # ------------------------------------------------------------------ callbacks
    def _on_scan(self, msg):
        with self._lock:
            self._scan = msg
            self._scan_times.append(time.monotonic())
        self._emit('scan', msg)

    def _on_map(self, msg):
        with self._lock:
            self._map = msg
            self._map_seq += 1

    def _on_vesc(self, msg):
        with self._lock:
            self._vesc = msg
            self._vesc_time = time.monotonic()
        self._emit('vesc', msg)

    def _on_imu(self, msg):
        self._emit('imu', msg)

    def add_listener(self, kind, cb):
        """kind: 'scan' | 'vesc' | 'imu'。cb(msg) 在 ROS 執行緒被呼叫。"""
        with self._lock:
            self._listeners[kind].append(cb)

    def _emit(self, kind, msg):
        with self._lock:
            cbs = list(self._listeners[kind])
        for cb in cbs:
            try:
                cb(msg)
            except Exception:  # noqa: BLE001  (校正 callback 出錯不能影響 GUI)
                pass

    # ------------------------------------------------------------------ getters
    def scan_hz(self):
        now = time.monotonic()
        with self._lock:
            ts = [t for t in self._scan_times if now - t < 2.0]
        if len(ts) < 2:
            return 0.0
        return (len(ts) - 1) / max(ts[-1] - ts[0], 1e-3)

    def vesc_state(self):
        """回傳 (是否在線, 電壓)。"""
        with self._lock:
            msg, t = self._vesc, self._vesc_time
        if msg is None or time.monotonic() - t > 1.0:
            return False, None
        return True, msg.state.voltage_input

    def latest_map(self):
        with self._lock:
            return self._map, self._map_seq

    def lookup(self, target_frame, source_frame):
        """回傳 (x, y, yaw, age_sec) 或 None。"""
        try:
            t = self.tf_buffer.lookup_transform(target_frame, source_frame, Time())
        except TransformException:
            return None
        stamp = Time.from_msg(t.header.stamp)
        age = (self.node.get_clock().now() - stamp).nanoseconds * 1e-9
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_from_quat(tr.rotation), age

    def robot_pose(self):
        return self.lookup(self.map_frame, self.base_frame)

    def scan_points_in_map(self, step=3):
        """把最新雷達點轉到 map 座標，回傳 Nx2 numpy array 或 None。"""
        with self._lock:
            scan = self._scan
        if scan is None:
            return None
        tf = self.lookup(self.map_frame, scan.header.frame_id or 'laser')
        if tf is None:
            return None
        tx, ty, tyaw, _ = tf
        r = np.asarray(scan.ranges, dtype=np.float32)[::step]
        a = scan.angle_min + np.arange(len(scan.ranges), dtype=np.float32)[::step] * scan.angle_increment
        ok = np.isfinite(r) & (r > scan.range_min) & (r < scan.range_max)
        r, a = r[ok], a[ok]
        lx, ly = r * np.cos(a), r * np.sin(a)
        c, s = math.cos(tyaw), math.sin(tyaw)
        return np.stack([tx + c * lx - s * ly, ty + s * lx + c * ly], axis=1)

    def scan_points_in_base(self, max_range=8.0, max_points=360):
        """最新雷達點轉到 base_link 座標（給重定位用），回傳 (Nx2 array, 雷達時間) 或 (None, 原因)。"""
        from car_gui.relocalize import scan_to_points
        with self._lock:
            scan = self._scan
        if scan is None:
            return None, '沒有收到 /scan'
        laser = self.lookup(self.base_frame, scan.header.frame_id or 'laser')
        if laser is None:
            return None, f'找不到 TF {self.base_frame}→{scan.header.frame_id}（雷達 + TF 有開嗎？）'
        pts = scan_to_points(scan.ranges, scan.angle_min, scan.angle_increment, laser[:3],
                             min_range=max(scan.range_min, 0.1), max_range=min(scan.range_max, max_range),
                             max_points=max_points)
        return pts, scan.header.stamp

    def other_cmd_publishers(self):
        """除了 GUI 自己以外，還有誰在發 /commands/motor/speed（會跟搖操搶指令）。"""
        try:
            infos = self.node.get_publishers_info_by_topic('/commands/motor/speed')
        except Exception:  # noqa: BLE001
            return []
        return sorted({i.node_name for i in infos if i.node_name != self.node.get_name()})

    # ------------------------------------------------------------------ commands
    def publish_cmd(self, servo, erpm):
        servo = max(self.SERVO_MIN, min(self.SERVO_MAX, servo))
        self.servo_pub.publish(Float64(data=float(servo)))
        self.speed_pub.publish(Float64(data=float(erpm)))

    def publish_stop(self):
        self.publish_cmd(self.SERVO_CENTER, 0.0)

    # ------------------------------------------------------------------ services (阻塞，請在 worker thread 呼叫)
    def _call(self, client, req, timeout=10.0):
        if client is None:
            raise RuntimeError('找不到 cartographer_ros_msgs，無法呼叫服務')
        if not client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError(f'服務 {client.srv_name} 不存在（Cartographer 有在跑嗎？）')
        fut = client.call_async(req)
        done = threading.Event()
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout):
            raise RuntimeError(f'服務 {client.srv_name} 逾時')
        res = fut.result()
        return res.status.code, res.status.message

    def finish_trajectory(self, trajectory_id=0):
        req = FinishTrajectory.Request()
        req.trajectory_id = trajectory_id
        return self._call(self.finish_client, req, timeout=60.0)

    def trajectory_states(self):
        """回傳 {trajectory_id: state}。"""
        if GetTrajectoryStates is None:
            raise RuntimeError('找不到 cartographer_ros_msgs，無法呼叫服務')
        if not self.states_client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError('服務 /get_trajectory_states 不存在（定位有在跑嗎？）')
        fut = self.states_client.call_async(GetTrajectoryStates.Request())
        done = threading.Event()
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(10.0):
            raise RuntimeError('/get_trajectory_states 逾時')
        st = fut.result().trajectory_states
        return dict(zip(st.trajectory_id, st.trajectory_state))

    def set_initial_pose(self, x, y, yaw, config_dir, config_basename, log=print):
        """純定位重設位置：結束目前的定位軌跡，用 (x, y, yaw)（map 座標）開一條新的。

        relative_to_trajectory_id = 凍結的地圖軌跡，所以 Cartographer 會從這個位置開始、在附近細修。
        回傳新的 trajectory_id。"""
        states = self.trajectory_states()
        frozen = sorted(t for t, s in states.items() if s == TRAJ_FROZEN)
        if not frozen:
            raise RuntimeError(f'找不到凍結的地圖軌跡（目前軌跡狀態 {states}），定位模式有載入 .pbstream 嗎？')
        for t, s in sorted(states.items()):
            if s == TRAJ_ACTIVE:
                code, msg = self._call(self.finish_client, _finish_req(t), timeout=30.0)
                log(f'結束舊定位軌跡 {t}: code={code} {msg}')
        req = StartTrajectory.Request()
        req.configuration_directory = config_dir
        req.configuration_basename = config_basename
        req.use_initial_pose = True
        req.initial_pose.position.x = float(x)
        req.initial_pose.position.y = float(y)
        req.initial_pose.orientation.z = math.sin(yaw / 2.0)
        req.initial_pose.orientation.w = math.cos(yaw / 2.0)
        req.relative_to_trajectory_id = frozen[0]
        if not self.start_client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError('服務 /start_trajectory 不存在')
        fut = self.start_client.call_async(req)
        done = threading.Event()
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(15.0):
            raise RuntimeError('/start_trajectory 逾時')
        res = fut.result()
        if res.status.code != 0:
            raise RuntimeError(f'start_trajectory 失敗: code={res.status.code} {res.status.message}')
        return res.trajectory_id

    def write_state(self, filename):
        req = WriteState.Request()
        req.filename = filename
        req.include_unfinished_submaps = True
        return self._call(self.write_client, req, timeout=60.0)

    # ------------------------------------------------------------------
    def shutdown(self):
        try:
            for _ in range(3):
                self.publish_stop()
            self.executor.shutdown(timeout_sec=1.0)
            self.node.destroy_node()
            rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass
