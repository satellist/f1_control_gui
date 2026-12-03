#!/usr/bin/env python3
"""F1TENTH 實車整合 GUI。

一個視窗管理所有流程，不用再開一堆終端：
  ① 硬體：VESC 底盤、Hokuyo 雷達 + TF、IMU relay、RViz2
  ② 搖控：搖桿 (joy_to_vesc.py)、鍵盤 / 螢幕按鈕搖操
  ③ 建圖：Cartographer 建圖、存 .pbstream + .pgm/.yaml
  ④ 路徑：地圖 -> 中心線 CSV、開車錄製路徑
  ⑤ 自走：Cartographer 純定位（自動找位置 / 在地圖上指定位置）+ Pure Pursuit 沿中心線自走
  ⑥ 校正：IMU bias / 安裝方向、輪速計 ERPM 換算、雷達外參、時間戳（car_calibration 套件）
  ⑦ 監控：Jetson CPU/GPU/RAM/溫度/功耗、VESC 電壓電流溫度、指令、雷達、IMU 即時數值 + 走勢圖
  ⑧ 雙車：ESP32-C3 雙車通訊（car_v2v）連線狀態、對方位置 / 前後距離、文字訊息收發
  ⑨ 超車：超車策略（overtaking_ros2 + car_overtake）啟動、決策狀態、候選路徑視覺化、啟用控制
"""
import collections
import datetime
import math
import os
import signal
import sys
import threading
import time

from PyQt5.QtCore import QEvent, QObject, QSettings, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QFont, QKeySequence, QTextCursor
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog, QFormLayout,
    QGridLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit, QMainWindow, QMessageBox,
    QPlainTextEdit, QPushButton, QScrollArea, QShortcut, QSlider, QSplitter, QTabWidget,
    QVBoxLayout, QWidget,
)

from car_gui import map_io
from car_gui import relocalize
from car_gui.map_view import MapView
from car_gui.process_manager import ProcessManager

try:
    from car_calibration import servo_trim
except ImportError:  # car_calibration 沒 build：中位固定 0.5，不存檔
    servo_trim = None

try:
    from car_gui.calib_tab import CalibTab
except ImportError as _e:  # car_calibration 沒 build 時，GUI 其他功能照常
    CalibTab = None
    CALIB_IMPORT_ERROR = str(_e)

try:
    from car_gui.monitor_tab import MonitorTab
except ImportError as _e:
    MonitorTab = None
    MONITOR_IMPORT_ERROR = str(_e)

try:
    from car_gui.v2v_tab import V2VTab
except ImportError as _e:
    V2VTab = None
    V2V_IMPORT_ERROR = str(_e)

try:
    from car_gui.overtake_tab import OvertakeTab
except ImportError as _e:
    OvertakeTab = None
    OVERTAKE_IMPORT_ERROR = str(_e)


# ====================================================================== 路徑
def find_workspace():
    """找 colcon workspace 根目錄（含 src/ 與 install/ 的那層）。"""
    env = os.environ.get('CAR_WS')
    if env and os.path.isdir(os.path.join(env, 'src')):
        return os.path.abspath(env)
    d = os.path.dirname(os.path.abspath(__file__))
    while d != os.path.dirname(d):
        if os.path.isdir(os.path.join(d, 'src')) and os.path.isdir(os.path.join(d, 'install')):
            return d
        d = os.path.dirname(d)
    return os.getcwd()


WS = find_workspace()
# 地圖 / 路徑都放在 <workspace 上一層>/map/（資料夾改名也會跟著 WS 變）
DATA_DIR_DEFAULT = os.path.join(os.path.dirname(WS), 'map')
DEFAULT_MAP = 'map_20261105_1722'   # 預設地圖（跟 localization.launch.py 的預設一樣）
DEFAULT_CSV = os.path.join(DATA_DIR_DEFAULT, DEFAULT_MAP + '_centerline.csv')


def existing_or_default(saved, default, must_exist=True):
    """上次存的路徑還能用就用；不能用（例如資料夾改名）就找 map/ 裡同名的檔，再不行用預設值。

    must_exist=False 給「輸出檔」用：檔案可以還沒存在，只要它的資料夾存在就好。"""
    saved = str(saved or '').strip()
    if saved:
        ok = os.path.exists(saved) if must_exist else os.path.isdir(os.path.dirname(saved) or '.')
        if ok:
            return saved
        same_name = os.path.join(DATA_DIR_DEFAULT, os.path.basename(saved))
        if os.path.exists(same_name) or (not must_exist and os.path.isdir(DATA_DIR_DEFAULT)):
            return same_name
    return default

TITLES = collections.OrderedDict([
    ('vesc', '底盤 VESC'),
    ('lidar', '雷達 + TF'),
    ('imu', 'IMU relay'),
    ('imu_corr', 'IMU 校正輸出'),
    ('rviz', 'RViz2'),
    ('joy', '搖桿'),
    ('mapping', '建圖'),
    ('localization', '定位'),
    ('centerline', '中心線'),
    ('logger', '路徑錄製'),
    ('bridge', 'drive→VESC'),
    ('pursuit', 'Pure Pursuit'),
    ('v2v', '雙車通訊'),
    ('overtake', '超車策略'),
])


# ====================================================================== 小元件
class ProcRow(QWidget):
    """一列：● 狀態燈 + 名稱 + [啟動] [停止]"""

    def __init__(self, title, on_start, on_stop, hint=''):
        super().__init__()
        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 2, 0, 2)
        self.dot = QLabel('●')
        self.dot.setFixedWidth(18)
        self.label = QLabel(title)
        self.label.setMinimumWidth(110)
        if hint:
            self.label.setToolTip(hint)
        self.btn_start = QPushButton('啟動')
        self.btn_stop = QPushButton('停止')
        self.btn_start.clicked.connect(on_start)
        self.btn_stop.clicked.connect(on_stop)
        lay.addWidget(self.dot)
        lay.addWidget(self.label, 1)
        lay.addWidget(self.btn_start)
        lay.addWidget(self.btn_stop)
        self.set_running(False)

    def set_running(self, running):
        self.dot.setStyleSheet('color: #2ecc71;' if running else 'color: #777;')
        self.btn_start.setEnabled(not running)
        self.btn_stop.setEnabled(running)


class PathEdit(QWidget):
    """路徑輸入框 + [瀏覽]"""

    def __init__(self, text='', file_filter='All (*)', save=False, directory=False):
        super().__init__()
        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        self.edit = QLineEdit(text)
        btn = QPushButton('瀏覽')
        btn.setFixedWidth(52)
        btn.clicked.connect(self._browse)
        lay.addWidget(self.edit, 1)
        lay.addWidget(btn)
        self._filter, self._save, self._dir = file_filter, save, directory

    def _browse(self):
        start = self.text() or DATA_DIR_DEFAULT
        if self._dir:
            p = QFileDialog.getExistingDirectory(self, '選擇資料夾', start)
        elif self._save:
            p, _ = QFileDialog.getSaveFileName(self, '儲存為', start, self._filter)
        else:
            p, _ = QFileDialog.getOpenFileName(self, '選擇檔案', start, self._filter)
        if p:
            self.edit.setText(p)

    def text(self):
        return os.path.expanduser(self.edit.text().strip())

    def setText(self, t):
        self.edit.setText(t)


class HoldButton(QPushButton):
    """按住才有效的搖操按鈕"""

    def __init__(self, text, key, held_set):
        super().__init__(text)
        self.setMinimumHeight(44)
        self.setFocusPolicy(Qt.NoFocus)
        self.pressed.connect(lambda: held_set.add(key))
        self.released.connect(lambda: held_set.discard(key))


class Signals(QObject):
    log = pyqtSignal(str, str)
    map_saved = pyqtSignal(str, str)  # pbstream, yaml
    reloc_done = pyqtSignal(object)   # dict：candidates / pts / error / source
    reloc_progress = pyqtSignal(float)
    pose_applied = pyqtSignal(bool, str)


# ====================================================================== 主視窗
class MainWindow(QMainWindow):
    def __init__(self, ros):
        super().__init__()
        self.ros = ros
        self.setWindowTitle(f'F1TENTH 控制台 — ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", "0")} — {WS}')
        self.resize(1400, 860)
        self.settings = QSettings('car_gui', 'car_gui')

        self.pm = ProcessManager(self)
        self.pm.output.connect(self._on_output)
        self.pm.state_changed.connect(self._on_state)
        self.pm.finished.connect(self._on_finished)
        self.sig = Signals()
        self.sig.log.connect(self._on_output)
        self.sig.map_saved.connect(self._on_map_saved)
        self.sig.reloc_done.connect(self._on_reloc_done)
        self.sig.reloc_progress.connect(lambda f: self.lbl_reloc.setText(f'比對中… {f * 100:.0f}%'))
        self.sig.pose_applied.connect(self._on_pose_applied)
        self._reloc_cache = (None, None)   # (key, Relocalizer)
        self._reloc_busy = False

        self.rows = {}
        self.logs = collections.defaultdict(lambda: collections.deque(maxlen=3000))
        self.all_log = collections.deque(maxlen=5000)

        # 搖操狀態
        self.held = set()          # 螢幕按鈕
        self.kb_down = {}          # 鍵盤：key -> 是否按著
        self.kb_release = {}       # 鍵盤：key -> 收到放開的時間（遠端模式延遲判定）
        self._teleop_active = False
        self._stop_burst = 0
        self._map_seq_shown = -1
        self._preview_seq = None
        self._last_centerline_csv = ''
        self._kb_hint_time = 0.0

        self._build_ui()
        self._load_settings()

        QApplication.instance().installEventFilter(self)
        QApplication.instance().applicationStateChanged.connect(self._on_app_state)
        QApplication.instance().focusChanged.connect(self._on_focus_changed)
        QShortcut(QKeySequence(Qt.Key_Escape), self, activated=self.emergency_stop)

        self.status_timer = QTimer(self, timeout=self._update_status, interval=200)
        self.status_timer.start()
        self.teleop_timer = QTimer(self, timeout=self._teleop_tick, interval=50)
        self.teleop_timer.start()

        self.log('gui', f'Workspace: {WS}')
        if self.chk_auto_clean.isChecked():
            QTimer.singleShot(300, lambda: self.cleanup_leftovers(auto=True))
        self.log('gui', f'ROS_DOMAIN_ID = {os.environ.get("ROS_DOMAIN_ID", "0（未設定）")}')
        self.log('gui', f'資料夾: {self.data_dir.text()}')

    # ------------------------------------------------------------------ UI
    def _build_ui(self):
        central = QWidget()
        root = QVBoxLayout(central)
        self.setCentralWidget(central)

        # ---- 上方狀態列 + 緊急停止 ----
        top = QHBoxLayout()
        self.lbl_vesc = QLabel()
        self.lbl_scan = QLabel()
        self.lbl_tf = QLabel()
        self.lbl_mode = QLabel()
        self.lbl_v2v = QLabel('雙車 未啟動')
        for w in (self.lbl_vesc, self.lbl_scan, self.lbl_tf, self.lbl_mode, self.lbl_v2v):
            w.setStyleSheet('font-size: 15px; padding: 4px 10px; border-radius: 6px; background: #333; color: #eee;')
            top.addWidget(w)
        top.addStretch(1)
        btn_stop_all = QPushButton('全部關閉')
        btn_stop_all.setMinimumHeight(48)
        btn_stop_all.clicked.connect(self.stop_everything)
        top.addWidget(btn_stop_all)
        self.btn_estop = QPushButton('⛔ 緊急停止 (Esc)')
        self.btn_estop.setMinimumHeight(48)
        self.btn_estop.setMinimumWidth(220)
        self.btn_estop.setStyleSheet('QPushButton{background:#d63031;color:white;font-size:18px;font-weight:bold;'
                                     'border-radius:8px;} QPushButton:pressed{background:#a01010;}')
        self.btn_estop.setFocusPolicy(Qt.NoFocus)
        self.btn_estop.clicked.connect(self.emergency_stop)
        top.addWidget(self.btn_estop)
        root.addLayout(top)

        split = QSplitter(Qt.Horizontal)
        root.addWidget(split, 1)

        # ---- 左：功能分頁 ----
        self.tabs = QTabWidget()
        self.tabs.addTab(self._scroll(self._tab_hardware()), '① 硬體')
        self.tabs.addTab(self._scroll(self._tab_teleop()), '② 搖控')
        self.tabs.addTab(self._scroll(self._tab_mapping()), '③ 建圖')
        self.tabs.addTab(self._scroll(self._tab_path()), '④ 路徑')
        self.tabs.addTab(self._scroll(self._tab_auto()), '⑤ 自走')
        if CalibTab is not None:
            self.calib_tab = CalibTab(self, WS)
            self.tabs.addTab(self._scroll(self.calib_tab), '⑥ 校正')
        else:
            self.tabs.addTab(self._note(f'校正分頁載入失敗：{CALIB_IMPORT_ERROR}\n'
                                        '請先 colcon build --symlink-install --packages-select car_calibration'),
                             '⑥ 校正')
        if MonitorTab is not None:
            self.monitor_tab = MonitorTab(self, WS)
            self.tabs.addTab(self._scroll(self.monitor_tab), '⑦ 監控')
        else:
            self.tabs.addTab(self._note(f'監控分頁載入失敗：{MONITOR_IMPORT_ERROR}'), '⑦ 監控')
        self.tabs.setMinimumWidth(440)
        split.addWidget(self.tabs)

        # ---- 右：地圖 + log ----
        right = QSplitter(Qt.Vertical)
        map_box = QWidget()
        ml = QVBoxLayout(map_box)
        ml.setContentsMargins(0, 0, 0, 0)
        opts = QHBoxLayout()
        self.chk_scan = QCheckBox('顯示雷達點')
        self.chk_scan.setChecked(True)
        opts.addWidget(QLabel('<b>地圖</b>'))
        opts.addStretch(1)
        opts.addWidget(self.chk_scan)
        ml.addLayout(opts)
        self.map_view = MapView()
        self.map_view.pose_picked.connect(self._on_pose_picked)
        self.map_view.pick_cancelled.connect(lambda: self.btn_pick.setChecked(False))
        ml.addWidget(self.map_view, 1)
        right.addWidget(map_box)

        log_box = QWidget()
        ll = QVBoxLayout(log_box)
        ll.setContentsMargins(0, 0, 0, 0)
        lh = QHBoxLayout()
        lh.addWidget(QLabel('<b>輸出訊息</b>'))
        self.log_filter = QComboBox()
        self.log_filter.addItem('全部', None)
        self.log_filter.addItem('GUI', 'gui')
        for k, t in TITLES.items():
            self.log_filter.addItem(t, k)
        self.log_filter.currentIndexChanged.connect(self._refresh_log)
        lh.addStretch(1)
        lh.addWidget(self.log_filter)
        btn_clear = QPushButton('清除')
        btn_clear.clicked.connect(self._clear_log)
        lh.addWidget(btn_clear)
        ll.addLayout(lh)
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(5000)
        self.log_view.setFont(QFont('Monospace', 9))
        self.log_view.setStyleSheet('background:#1e1e1e;color:#ddd;')
        ll.addWidget(self.log_view, 1)
        right.addWidget(log_box)
        right.setSizes([520, 300])
        split.addWidget(right)
        split.setSizes([460, 940])

        # ⑧ 雙車（用到 ⑤ 的路徑 CSV 和右邊的地圖，所以最後才建）
        if V2VTab is not None:
            self.v2v_tab = V2VTab(self, WS)
            self.tabs.addTab(self._scroll(self.v2v_tab), '⑧ 雙車')
        else:
            self.tabs.addTab(self._note(f'雙車分頁載入失敗：{V2V_IMPORT_ERROR}'), '⑧ 雙車')
        if OvertakeTab is not None:
            self.overtake_tab = OvertakeTab(self, WS, DATA_DIR_DEFAULT)
            self.tabs.addTab(self._scroll(self.overtake_tab), '⑨ 超車')
        else:
            self.tabs.addTab(self._note(f'超車分頁載入失敗：{OVERTAKE_IMPORT_ERROR}'), '⑨ 超車')

    @staticmethod
    def _scroll(w):
        sa = QScrollArea()
        sa.setWidgetResizable(True)
        sa.setWidget(w)
        return sa

    def _row(self, key, on_start, hint=''):
        r = ProcRow(TITLES[key], on_start, lambda: self.pm.stop(key), hint)
        self.rows[key] = r
        return r

    @staticmethod
    def _note(text):
        lab = QLabel(text)
        lab.setWordWrap(True)
        lab.setStyleSheet('color: #888;')
        return lab

    # ------------------------------------------------------------------ ① 硬體
    def _tab_hardware(self):
        w = QWidget()
        v = QVBoxLayout(w)

        g = QGroupBox('感測器 / 驅動')
        gl = QVBoxLayout(g)
        gl.addWidget(self._row('vesc', lambda: self.start_ros(
            'vesc', ['ros2', 'launch', 'vesc_driver', 'vesc_driver_node.launch.py']),
            'ros2 launch vesc_driver vesc_driver_node.launch.py'))
        gl.addWidget(self._row('lidar', lambda: self.start_ros(
            'lidar', ['ros2', 'launch', 'my_robot_bringup', 'robot.launch.py']),
            'ros2 launch my_robot_bringup robot.launch.py（urg_node + base_link→laser TF）'))
        gl.addWidget(self._row('imu', self.start_imu_relay,
            '/sensors/imu/raw → /imu/data_fixed（目前 lua 設定沒用 IMU，可不開）'))
        hb = QHBoxLayout()
        b1 = QPushButton('一鍵啟動 底盤 + 雷達')
        b1.setMinimumHeight(40)
        b1.clicked.connect(self.start_hardware)
        b2 = QPushButton('停止 底盤 + 雷達')
        b2.setMinimumHeight(40)
        b2.clicked.connect(lambda: [self.pm.stop(k) for k in ('vesc', 'lidar', 'imu', 'imu_corr')])
        hb.addWidget(b1)
        hb.addWidget(b2)
        gl.addLayout(hb)
        v.addWidget(g)

        g0 = QGroupBox('殘留節點')
        gl0 = QVBoxLayout(g0)
        self.chk_auto_clean = QCheckBox('開啟控制台時，自動關掉不是 GUI 開的 ROS 節點')
        gl0.addWidget(self.chk_auto_clean)
        bc = QPushButton('🧹 立即清理殘留的 ROS 節點')
        bc.setMinimumHeight(36)
        bc.clicked.connect(lambda: self.cleanup_leftovers(auto=False))
        gl0.addWidget(bc)
        gl0.addWidget(self._note('例如之前在終端開的 vesc_driver、urg_node、cartographer。'
                                 '跟 GUI 開的同時跑會互搶序列埠 / 指令。'))
        v.addWidget(g0)

        g2 = QGroupBox('視覺化')
        gl2 = QVBoxLayout(g2)
        gl2.addWidget(self._row('rviz', lambda: self.start_ros('rviz', ['rviz2']), 'rviz2'))
        gl2.addWidget(self._note('右邊的地圖畫面已經會顯示地圖、車子位置、雷達點與路徑，'
                                 '需要看更多細節（TF、Marker）時再開 RViz2。'))
        v.addWidget(g2)

        v.addWidget(self._note('VESC 序列埠設定在 vesc_driver/params/vesc_config.yaml；'
                               '雷達 IP 設定在 my_robot_bringup/launch/robot.launch.py。'))
        v.addStretch(1)
        return w

    # ------------------------------------------------------------------ ② 搖控
    def _tab_teleop(self):
        w = QWidget()
        v = QVBoxLayout(w)

        gt = QGroupBox('轉向中位（trim）')
        glt = QVBoxLayout(gt)
        ht = QHBoxLayout()
        self.sld_trim = QSlider(Qt.Horizontal)
        self.sld_trim.setRange(350, 650)   # servo *0.001
        self.sld_trim.setSingleStep(1)
        self.sld_trim.setPageStep(10)
        self.sld_trim.setValue(500)
        self.lbl_trim = QLabel('0.500')
        self.lbl_trim.setMinimumWidth(48)
        self.sld_trim.valueChanged.connect(self._on_trim_changed)
        b_minus = QPushButton('◀ −')
        b_plus = QPushButton('＋ ▶')
        b_reset = QPushButton('0.500')
        for b, d in ((b_minus, -5), (b_plus, 5)):
            b.setFixedWidth(56)
            b.setFocusPolicy(Qt.NoFocus)
            b.clicked.connect(lambda _c, d=d: self.sld_trim.setValue(self.sld_trim.value() + d))
        b_reset.setFixedWidth(60)
        b_reset.setFocusPolicy(Qt.NoFocus)
        b_reset.clicked.connect(lambda: self.sld_trim.setValue(500))
        self.sld_trim.setFocusPolicy(Qt.NoFocus)  # 不搶鍵盤搖操的 A/D
        ht.addWidget(b_minus)
        ht.addWidget(self.sld_trim, 1)
        ht.addWidget(b_plus)
        ht.addWidget(self.lbl_trim)
        ht.addWidget(b_reset)
        glt.addLayout(ht)
        glt.addWidget(self._note('車子停著時拖動，輪子會即時轉到新的中位，調到前輪看起來正直、'
                                 '直線開不會偏為止（往左偏就往 ＋ 調一點，往右偏往 − 調）。'
                                 '鍵盤搖操、搖桿（執行中約 1 秒內套用）、自走（下次啟動）都用這個中位。'))
        v.addWidget(gt)

        g = QGroupBox('實體搖桿')
        gl = QVBoxLayout(g)
        gl.addWidget(self._row('joy', lambda: self.start_ros(
            'joy', ['python3', os.path.join(WS, 'src', 'joy_to_vesc.py')]),
            'python3 src/joy_to_vesc.py（左類比轉向、右類比油門）'))
        gl.addWidget(self._note('需要先啟動「底盤 VESC」。左類比左右 = 轉向，右類比上下 = 油門。'))
        v.addWidget(g)

        g2 = QGroupBox('鍵盤 / 螢幕按鈕搖操')
        gl2 = QVBoxLayout(g2)
        self.chk_kb = QCheckBox('啟用鍵盤搖操（W/S 前後、A/D 左右、空白鍵 煞車）')
        self.chk_kb.setStyleSheet('font-weight: bold;')
        self.chk_kb.toggled.connect(self._on_kb_toggled)
        gl2.addWidget(self.chk_kb)
        self.chk_remote = QCheckBox('遠端桌面模式（RustDesk / VNC 用；放開後約 0.6 秒才停）')
        self.chk_remote.setToolTip('遠端軟體按住鍵時會一直送「按下/放開」，不開這個車子只會抖一下')
        gl2.addWidget(self.chk_remote)

        form = QFormLayout()
        self.sld_erpm = QSlider(Qt.Horizontal)
        self.sld_erpm.setRange(500, 12000)
        self.sld_erpm.setSingleStep(500)
        self.sld_erpm.setPageStep(1000)
        self.lbl_erpm = QLabel()
        self.sld_erpm.valueChanged.connect(lambda val: self.lbl_erpm.setText(f'{val} ERPM'))
        he = QHBoxLayout()
        he.addWidget(self.sld_erpm, 1)
        he.addWidget(self.lbl_erpm)
        form.addRow('最大速度', he)
        self.sld_steer = QSlider(Qt.Horizontal)
        self.sld_steer.setRange(5, 35)   # *0.01
        self.lbl_steer = QLabel()
        self.sld_steer.valueChanged.connect(lambda val: self.lbl_steer.setText(f'±{val / 100:.2f}'))
        hs = QHBoxLayout()
        hs.addWidget(self.sld_steer, 1)
        hs.addWidget(self.lbl_steer)
        form.addRow('轉向幅度 (servo)', hs)
        gl2.addLayout(form)

        grid = QGridLayout()
        grid.addWidget(HoldButton('▲ 前進', 'fwd', self.held), 0, 1)
        grid.addWidget(HoldButton('◀ 左', 'left', self.held), 1, 0)
        grid.addWidget(HoldButton('■ 煞車', 'brake', self.held), 1, 1)
        grid.addWidget(HoldButton('右 ▶', 'right', self.held), 1, 2)
        grid.addWidget(HoldButton('▼ 後退', 'back', self.held), 2, 1)
        self.teleop_box = QWidget()
        self.teleop_box.setLayout(grid)
        self.teleop_box.setEnabled(False)
        gl2.addWidget(self.teleop_box)
        self.lbl_teleop = QLabel('servo 0.50 | ERPM 0')
        self.lbl_teleop.setAlignment(Qt.AlignCenter)
        gl2.addWidget(self.lbl_teleop)
        self.lbl_kb_state = QLabel()
        self.lbl_kb_state.setAlignment(Qt.AlignCenter)
        self.lbl_kb_state.setWordWrap(True)
        gl2.addWidget(self.lbl_kb_state)
        gl2.addWidget(self._note('按住才會動，放開自動停車；視窗失去焦點也會停。'
                                 '啟用時 W/A/S/D/空白鍵 會被搖操攔截（輸入框打不了這幾個字）。'
                                 '請不要和實體搖桿 / 自走同時使用。'))
        v.addWidget(g2)
        v.addStretch(1)
        return w

    # ------------------------------------------------------------------ ③ 建圖
    def _tab_mapping(self):
        w = QWidget()
        v = QVBoxLayout(w)

        g = QGroupBox('Cartographer 建圖')
        gl = QVBoxLayout(g)
        gl.addWidget(self._row('mapping', self.start_mapping,
                               'ros2 launch my_cartographer_config cartographer.launch.py'))
        gl.addWidget(self._note('流程：啟動底盤 + 雷達 → 開始建圖 → 用搖桿/鍵盤慢慢開一圈（回到起點）→ 儲存地圖。'))
        v.addWidget(g)

        g2 = QGroupBox('儲存地圖')
        form = QFormLayout(g2)
        self.data_dir = PathEdit(DATA_DIR_DEFAULT, directory=True)
        form.addRow('資料夾', self.data_dir)
        self.map_name = QLineEdit()
        hn = QHBoxLayout()
        hn.addWidget(self.map_name, 1)
        bt = QPushButton('用時間命名')
        bt.clicked.connect(lambda: self.map_name.setText(datetime.datetime.now().strftime('map_%Y%m%d_%H%M')))
        hn.addWidget(bt)
        form.addRow('地圖名稱', hn)
        self.chk_finish = QCheckBox('儲存前先結束軌跡（較準，但之後不能接著建）')
        self.chk_finish.setChecked(True)
        self.chk_finish.setToolTip('呼叫 /finish_trajectory 做最後一次全域優化再存檔')
        form.addRow(self.chk_finish)
        self.btn_save_map = QPushButton('💾 儲存地圖（.pbstream + .pgm + .yaml）')
        self.btn_save_map.setMinimumHeight(40)
        self.btn_save_map.clicked.connect(self.save_map)
        form.addRow(self.btn_save_map)
        b2 = QPushButton('只存目前 /map 成 .pgm + .yaml')
        b2.clicked.connect(self.save_grid_only)
        form.addRow(b2)
        form.addRow(self._note('.pbstream 給「定位」用，.pgm/.yaml 給「中心線」用。存完會自動帶入後面分頁。'))
        v.addWidget(g2)
        v.addStretch(1)
        return w

    # ------------------------------------------------------------------ ④ 路徑
    def _tab_path(self):
        w = QWidget()
        v = QVBoxLayout(w)

        g = QGroupBox('地圖 → 中心線 CSV')
        form = QFormLayout(g)
        self.cl_yaml = PathEdit(os.path.join(DATA_DIR_DEFAULT, DEFAULT_MAP + '.yaml'), 'Map yaml (*.yaml)')
        form.addRow('地圖 yaml', self.cl_yaml)
        self.cl_csv = PathEdit(DEFAULT_CSV, 'CSV (*.csv)', save=True)
        form.addRow('輸出 CSV', self.cl_csv)
        hb = QHBoxLayout()
        self.btn_centerline = QPushButton('生成中心線')
        self.btn_centerline.setMinimumHeight(36)
        self.btn_centerline.clicked.connect(self.run_centerline)
        hb.addWidget(self.btn_centerline)
        bprev = QPushButton('預覽地圖')
        bprev.clicked.connect(self.preview_map_file)
        hb.addWidget(bprev)
        form.addRow(hb)
        form.addRow(self._note('ros2 run map_to_centerline generate_centerline；需要封閉賽道（內外牆）。'))
        v.addWidget(g)

        g2 = QGroupBox('開車錄製路徑 (waypoint_logger_tf)')
        form2 = QFormLayout(g2)
        self.log_csv = PathEdit(os.path.join(DATA_DIR_DEFAULT, 'recorded_waypoints.csv'), 'CSV (*.csv)', save=True)
        form2.addRow('輸出 CSV', self.log_csv)
        self.log_dist = QDoubleSpinBox()
        self.log_dist.setRange(0.02, 2.0)
        self.log_dist.setSingleStep(0.05)
        self.log_dist.setValue(0.10)
        self.log_dist.setSuffix(' m')
        form2.addRow('每隔多遠記一點', self.log_dist)
        form2.addRow(self._row('logger', self.start_logger))
        form2.addRow(self._note('需要先有定位（建圖中或定位模式），用搖操開一圈後按「停止」就會存檔。'))
        v.addWidget(g2)
        v.addStretch(1)
        return w

    # ------------------------------------------------------------------ ⑤ 自走
    def _tab_auto(self):
        w = QWidget()
        v = QVBoxLayout(w)

        g = QGroupBox('1. 定位（載入已建好的地圖）')
        form = QFormLayout(g)
        self.loc_map = PathEdit(os.path.join(DATA_DIR_DEFAULT, DEFAULT_MAP + '.pbstream'), 'Cartographer (*.pbstream)')
        form.addRow('.pbstream', self.loc_map)
        form.addRow(self._row('localization', self.start_localization,
                              'ros2 launch my_cartographer_config localization.launch.py map:=...'))
        v.addWidget(g)

        gr = QGroupBox('1b. 找出車子在地圖上的位置（車子可以放在賽道任何地方）')
        vr = QVBoxLayout(gr)
        hb_r = QHBoxLayout()
        self.btn_reloc = QPushButton('🔍 自動找位置')
        self.btn_reloc.setMinimumHeight(40)
        self.btn_reloc.setToolTip('拿目前這一幀雷達跟整張地圖比對（約 1~3 秒），找到後在地圖上用綠色顯示讓你確認')
        self.btn_reloc.clicked.connect(lambda: self.auto_relocalize(auto=False))
        self.btn_pick = QPushButton('📍 在地圖上指定位置')
        self.btn_pick.setMinimumHeight(40)
        self.btn_pick.setCheckable(True)
        self.btn_pick.setToolTip('在右邊地圖上：車子位置按下，往車頭方向拖曳後放開')
        self.btn_pick.toggled.connect(self._on_pick_toggled)
        hb_r.addWidget(self.btn_reloc)
        hb_r.addWidget(self.btn_pick)
        vr.addLayout(hb_r)
        self.chk_auto_reloc = QCheckBox('啟動定位後自動找位置')
        self.chk_auto_reloc.setChecked(True)
        vr.addWidget(self.chk_auto_reloc)
        self.lbl_reloc = QLabel('尚未找位置')
        self.lbl_reloc.setWordWrap(True)
        vr.addWidget(self.lbl_reloc)
        vr.addWidget(self._note(
            '比對用的是跟 .pbstream 同名的 .pgm/.yaml（建圖時一起存的）。找到後右邊地圖會出現綠色車子和綠色雷達點：'
            '綠點貼齊牆壁 = 位置正確 → 按「套用」；不對就按「下一個候選」。'
            '賽道有長得很像的地方時會提醒你，記得看清楚再套用。套用後 Cartographer 會在附近自動細修。'))
        v.addWidget(gr)

        g2 = QGroupBox('2. 路徑')
        form2 = QFormLayout(g2)
        self.auto_csv = PathEdit(DEFAULT_CSV, 'CSV (*.csv)')
        self.auto_csv.edit.editingFinished.connect(self.load_auto_csv)
        form2.addRow('路徑 CSV', self.auto_csv)
        bl = QPushButton('載入並顯示在地圖上')
        bl.clicked.connect(self.load_auto_csv)
        br = QPushButton('⇄ 反轉路徑方向')
        br.clicked.connect(self.reverse_auto_csv)
        hb2 = QHBoxLayout()
        hb2.addWidget(bl)
        hb2.addWidget(br)
        form2.addRow(hb2)
        form2.addRow(self._note('地圖上的箭頭 = 車子會走的方向。中心線是從牆壁輪廓算的，方向不一定跟你要開的一樣；'
                                '開始自走時也會自動檢查。'))
        v.addWidget(g2)

        g3 = QGroupBox('3. Pure Pursuit 自走')
        form3 = QFormLayout(g3)
        self.pp_speed = QDoubleSpinBox()
        self.pp_speed.setRange(0.1, 5.0)
        self.pp_speed.setSingleStep(0.1)
        self.pp_speed.setSuffix(' m/s')
        form3.addRow('速度', self.pp_speed)
        self.pp_look = QDoubleSpinBox()
        self.pp_look.setRange(0.2, 3.0)
        self.pp_look.setSingleStep(0.05)
        self.pp_look.setSuffix(' m')
        form3.addRow('前視距離 lookahead', self.pp_look)
        form3.addRow(self._note('速度 × 4000 = ERPM（bridge 上限 12000 ERPM ≈ 3 m/s）。'))
        hb = QHBoxLayout()
        self.btn_auto = QPushButton('▶ 開始自走')
        self.btn_auto.setMinimumHeight(48)
        self.btn_auto.setStyleSheet('font-size:16px;font-weight:bold;')
        self.btn_auto.clicked.connect(self.start_auto)
        bs = QPushButton('■ 停止自走')
        bs.setMinimumHeight(48)
        bs.setStyleSheet('font-size:16px;font-weight:bold;')
        bs.clicked.connect(self.stop_auto)
        hb.addWidget(self.btn_auto)
        hb.addWidget(bs)
        form3.addRow(hb)
        form3.addRow(self._row('bridge', lambda: self.start_ros(
            'bridge', ['ros2', 'run', 'car_control', 'drive_to_vesc_bridge']),
            '/drive (Ackermann) → /commands/servo, /commands/motor'))
        form3.addRow(self._row('pursuit', self.start_pursuit_only))
        v.addWidget(g3)

        g4 = QGroupBox('一鍵流程')
        gl4 = QVBoxLayout(g4)
        b = QPushButton('啟動 底盤 + 雷達 + 定位（不會自走）')
        b.setMinimumHeight(36)
        b.clicked.connect(self.start_for_auto)
        gl4.addWidget(b)
        v.addWidget(g4)
        v.addStretch(1)
        return w

    # ================================================================== 動作
    # 同一個硬體 / 節點只能有一份；偵測 GUI 以外（例如舊終端留下來）的同類程式
    EXTERNAL_PATTERNS = {
        'vesc': ['vesc_driver_node'],
        'lidar': ['urg_node_driver', 'robot.launch.py', 'static_transform_publisher .*base_link laser'],
        'mapping': ['cartographer_node', 'cartographer_occupancy_grid_node',
                    'cartographer.launch.py', 'localization.launch.py'],
        'localization': ['cartographer_node', 'cartographer_occupancy_grid_node',
                         'cartographer.launch.py', 'localization.launch.py'],
        'joy': ['joy_to_vesc.py'],
        'imu_corr': ['imu_bias_corrector'],
        'bridge': ['drive_to_vesc_bridge'],
        'pursuit': ['pure_pursuit_tf'],
        'logger': ['waypoint_logger_tf'],
        'v2v': ['v2v_bridge'],
        'overtake': ['overtake.launch.py', 'vehicle.launch.py', 'lib/overtaking_ros2/', 'lib/car_overtake/'],
    }

    def _external_pids(self, key):
        import subprocess
        own = set()
        for k in self.pm.running_keys():
            pid = self.pm.pid(k)
            if pid:
                own.add(pid)
                own.update(self._descendants(pid))
        pids = set()
        for pat in self.EXTERNAL_PATTERNS.get(key, []):
            r = subprocess.run(['pgrep', '-f', pat], capture_output=True, text=True)
            pids.update(int(p) for p in r.stdout.split())
        pids.discard(os.getpid())
        return sorted(pids - own)

    @staticmethod
    def _descendants(pid):
        import subprocess
        out, todo = set(), [pid]
        while todo:
            r = subprocess.run(['pgrep', '-P', str(todo.pop())], capture_output=True, text=True)
            kids = [int(p) for p in r.stdout.split()]
            out.update(kids)
            todo.extend(kids)
        return out

    @staticmethod
    def _cmdline(pid):
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                return f.read().replace(b'\0', b' ').decode(errors='replace').strip()
        except OSError:
            return ''

    def _kill_pids(self, pids):
        """SIGINT（同 Ctrl+C）→ SIGTERM → SIGKILL，回傳關不掉的 PID。"""
        for sig, wait in ((signal.SIGINT, 5.0), (signal.SIGTERM, 3.0), (signal.SIGKILL, 1.0)):
            alive = [p for p in pids if os.path.exists(f'/proc/{p}')]
            if not alive:
                break
            for p in alive:
                try:
                    os.kill(p, sig)
                except (ProcessLookupError, PermissionError):
                    pass
            t0 = time.monotonic()
            while time.monotonic() - t0 < wait:
                QApplication.processEvents()
                if not any(os.path.exists(f'/proc/{p}') for p in alive):
                    break
                time.sleep(0.1)
        return [p for p in pids if os.path.exists(f'/proc/{p}')]

    # 殘留 ROS 節點：上面列的硬體/功能節點 + 任何 ros2 launch / ros2 run 開的東西
    LEFTOVER_PATTERNS = sorted({p for v in EXTERNAL_PATTERNS.values() for p in v} | {
        'ros2 launch ', 'ros2 run ', '/opt/ros/humble/lib/', 'rviz2',
        'imu_relay.py', 'vesc_full_bridge.py', 'joy_to_drive.py', 'terminal_to_vesc.py',
    })
    LEFTOVER_EXCLUDE = ('_ros2_daemon', 'ros2 daemon', 'car_gui', 'claude')

    def _other_gui_running(self):
        import subprocess
        r = subprocess.run(['pgrep', '-f', 'lib/car_gui/car_gui'], capture_output=True, text=True)
        return [int(p) for p in r.stdout.split() if int(p) != os.getpid()]

    def _leftover_pids(self):
        import subprocess
        own = {os.getpid()}
        for k in self.pm.running_keys():
            pid = self.pm.pid(k)
            if pid:
                own.add(pid)
                own.update(self._descendants(pid))
        pids = set()
        for pat in self.LEFTOVER_PATTERNS:
            r = subprocess.run(['pgrep', '-u', str(os.getuid()), '-f', pat], capture_output=True, text=True)
            pids.update(int(p) for p in r.stdout.split())
        result = []
        for p in sorted(pids - own):
            cmd = self._cmdline(p)
            if cmd and not any(x in cmd for x in self.LEFTOVER_EXCLUDE):
                result.append(p)
        return result

    def cleanup_leftovers(self, auto=False):
        """關掉不是這個 GUI 開的 ROS 節點（例如舊終端留下來的）。"""
        others = self._other_gui_running()
        if others:
            msg = f'另一個控制台視窗還開著（PID {others}），為了不關到它的程式，略過清理。'
            self.log('gui', '⚠ ' + msg)
            if not auto:
                QMessageBox.warning(self, '略過清理', msg)
            return
        pids = self._leftover_pids()
        if not pids:
            self.log('gui', '沒有殘留的 ROS 節點 ✔')
            if not auto:
                self.statusBar().showMessage('沒有殘留的 ROS 節點', 3000)
            return
        listing = '\n'.join(f'  PID {p}: {self._cmdline(p)[:100]}' for p in pids)
        if not auto and not self._ask(f'要關掉這些不是 GUI 開的 ROS 節點嗎？\n\n{listing}'):
            return
        self.log('gui', '關閉殘留的 ROS 節點：\n' + listing)
        self.statusBar().showMessage('正在關閉殘留的 ROS 節點…')
        for _ in range(3):
            self.ros.publish_stop()
        left = self._kill_pids(pids)
        if left:
            self.log('gui', f'⚠ 這些關不掉：{left}')
        else:
            self.log('gui', f'✅ 已關閉 {len(pids)} 個殘留程式')
        self.statusBar().showMessage('殘留的 ROS 節點已清理', 4000)

    def _clear_external(self, key):
        """有舊的同類程式在跑就詢問是否關掉。回傳 True = 可以繼續啟動。"""
        pids = self._external_pids(key)
        if not pids:
            return True
        lines = '\n'.join(f'  PID {p}: {self._cmdline(p)[:90]}' for p in pids)
        ans = QMessageBox.question(
            self, '已經有在執行',
            f'偵測到「{TITLES[key]}」相關程式已經在執行（不是這個 GUI 開的，可能是之前的終端留下的）：\n\n'
            f'{lines}\n\n同時開兩份會衝突（例如兩個 VESC 驅動搶同一個序列埠）。\n\n'
            '「Yes」= 關掉舊的再由 GUI 啟動\n「No」= 不啟動，繼續用舊的',
            QMessageBox.Yes | QMessageBox.No)
        if ans != QMessageBox.Yes:
            self.log('gui', f'沿用已在執行的「{TITLES[key]}」（PID {", ".join(map(str, pids))}）')
            return False
        left = self._kill_pids(pids)
        if left:
            QMessageBox.warning(self, '關不掉', f'PID {left} 關不掉，請手動處理。')
            return False
        self.log('gui', f'已關掉舊的「{TITLES[key]}」程式（PID {", ".join(map(str, pids))}）')
        time.sleep(0.5)  # 讓序列埠 / 網路埠釋放
        return True

    def start_ros(self, key, cmd):
        if self.pm.is_running(key):
            return False
        if not self._clear_external(key):
            return False
        return self.pm.start(key, TITLES[key], cmd, cwd=WS)

    def start_imu_relay(self):
        if self.pm.is_running('imu_corr'):
            if not self._ask('⑥ 的「IMU 校正輸出」正在執行，它也發布 /imu/data_fixed。\n要先停止它嗎？'):
                return
            self.pm.stop('imu_corr')
        self.start_ros('imu', ['python3', os.path.join(WS, 'src', 'imu_relay.py')])

    def start_hardware(self):
        self.start_ros('vesc', ['ros2', 'launch', 'vesc_driver', 'vesc_driver_node.launch.py'])
        self.start_ros('lidar', ['ros2', 'launch', 'my_robot_bringup', 'robot.launch.py'])

    def _ask(self, text):
        return QMessageBox.question(self, '確認', text) == QMessageBox.Yes

    def _need_lidar(self):
        if self.pm.is_running('lidar') or self.ros.scan_hz() > 5:
            return True
        if self._ask('雷達尚未啟動，要一併啟動「雷達 + TF」嗎？'):
            self.start_ros('lidar', ['ros2', 'launch', 'my_robot_bringup', 'robot.launch.py'])
            return True
        return self._ask('不啟動雷達還是要繼續嗎？（例如雷達在別的地方開著）')

    # ---- 建圖 ----
    def start_mapping(self):
        if self.pm.is_running('localization'):
            QMessageBox.warning(self, '衝突', '定位模式正在執行（同樣是 cartographer_node），請先停止定位。')
            return
        if not self._need_lidar():
            return
        self.map_view.clear_map()
        self.start_ros('mapping', ['ros2', 'launch', 'my_cartographer_config', 'cartographer.launch.py'])
        if not self.map_name.text().strip():
            self.map_name.setText(datetime.datetime.now().strftime('map_%Y%m%d_%H%M'))

    def _map_base(self):
        name = self.map_name.text().strip()
        if not name:
            name = datetime.datetime.now().strftime('map_%Y%m%d_%H%M')
            self.map_name.setText(name)
        name = os.path.splitext(name)[0]
        return os.path.join(self.data_dir.text() or DATA_DIR_DEFAULT, name)

    def _confirm_overwrite(self, path):
        return not os.path.exists(path) or self._ask(f'{path}\n已經存在，要覆蓋嗎？')

    def save_map(self):
        if not self.pm.is_running('mapping'):
            if not self._ask('GUI 沒有偵測到「建圖」在執行，還是要嘗試呼叫 Cartographer 服務嗎？'):
                return
        base = self._map_base()
        if not self._confirm_overwrite(base + '.pbstream'):
            return
        finish = self.chk_finish.isChecked()
        self.btn_save_map.setEnabled(False)
        threading.Thread(target=self._save_map_worker, args=(base, finish), daemon=True).start()

    def _save_map_worker(self, base, finish):
        log = lambda s: self.sig.log.emit('gui', s)  # noqa: E731
        pb = base + '.pbstream'
        yaml_path = ''
        try:
            if finish:
                log('呼叫 /finish_trajectory (trajectory_id=0)…')
                code, msg = self.ros.finish_trajectory(0)
                log(f'finish_trajectory: code={code} {msg}')
                log('等待最後的地圖優化與 /map 更新…')
                _, seq0 = self.ros.latest_map()
                t0 = time.monotonic()
                while time.monotonic() - t0 < 5.0:
                    if self.ros.latest_map()[1] >= seq0 + 2:
                        break
                    time.sleep(0.2)
            log(f'呼叫 /write_state → {pb}')
            code, msg = self.ros.write_state(pb)
            log(f'write_state: code={code} {msg}')
            if code != 0:
                log('⚠ write_state 回傳非 0，.pbstream 可能沒有存成功')
        except Exception as e:  # noqa: BLE001
            log(f'❌ 儲存 .pbstream 失敗: {e}')
            pb = ''
        try:
            grid, _ = self.ros.latest_map()
            if grid is None:
                log('❌ 沒有收到 /map，無法存 .pgm/.yaml')
            else:
                yaml_path, pgm = map_io.save_map(grid, base)
                log(f'✅ 已存 {yaml_path}\n✅ 已存 {pgm}')
        except Exception as e:  # noqa: BLE001
            log(f'❌ 儲存 .pgm/.yaml 失敗: {e}')
        if pb and os.path.exists(pb):
            log(f'✅ 已存 {pb}')
        elif pb:
            log(f'⚠ 找不到 {pb}（Cartographer 在別的路徑寫檔？）')
            pb = ''
        self.sig.map_saved.emit(pb, yaml_path)

    def save_grid_only(self):
        grid, _ = self.ros.latest_map()
        if grid is None:
            QMessageBox.warning(self, '沒有地圖', '還沒收到 /map。')
            return
        base = self._map_base()
        if not self._confirm_overwrite(base + '.yaml'):
            return
        yaml_path, pgm = map_io.save_map(grid, base)
        self.log('gui', f'✅ 已存 {yaml_path} / {pgm}')
        self._on_map_saved('', yaml_path)

    def _on_map_saved(self, pb, yaml_path):
        self.btn_save_map.setEnabled(True)
        if pb:
            self.loc_map.setText(pb)
        if yaml_path:
            self.cl_yaml.setText(yaml_path)
            name = os.path.splitext(os.path.basename(yaml_path))[0]
            self.cl_csv.setText(os.path.join(os.path.dirname(yaml_path), name + '_centerline.csv'))
        if pb or yaml_path:
            self.log('gui', '已把新地圖帶入「④ 路徑」與「⑤ 自走」分頁。')

    # ---- 中心線 ----
    def run_centerline(self):
        yaml_path = self.cl_yaml.text()
        out = self.cl_csv.text()
        if not os.path.isfile(yaml_path):
            QMessageBox.warning(self, '找不到檔案', f'找不到 {yaml_path}')
            return
        pgm = map_io.pgm_from_yaml(yaml_path)
        if not os.path.isfile(pgm):
            QMessageBox.warning(self, '找不到檔案', f'找不到地圖影像 {pgm}')
            return
        if not out or not self._confirm_overwrite(out):
            return
        self._last_centerline_csv = out
        self.pm.start('centerline', TITLES['centerline'], [
            'ros2', 'run', 'map_to_centerline', 'generate_centerline', '--ros-args',
            '-p', f'yaml_path:={yaml_path}', '-p', f'png_path:={pgm}', '-p', f'output_csv:={out}'],
            cwd=WS,
            # ~/.local 裡的 numpy 2.x 會讓系統的 cv2 (numpy 1.x 編譯) import 失敗，這裡略過 user site
            env_extra={'PYTHONNOUSERSITE': '1'})
        self.log_filter.setCurrentIndex(self.log_filter.findData('centerline'))

    def preview_map_file(self):
        yaml_path = self.cl_yaml.text()
        try:
            res, ox, oy = 0.05, 0.0, 0.0
            with open(yaml_path) as f:
                for line in f:
                    k, _, val = line.partition(':')
                    if k.strip() == 'resolution':
                        res = float(val)
                    elif k.strip() == 'origin':
                        o = [float(x) for x in val.strip().strip('[]').split(',')]
                        ox, oy = o[0], o[1]
            img = read_pgm(map_io.pgm_from_yaml(yaml_path))
            self.map_view.set_map(img, res, ox, oy)
            self._preview_seq = self.ros.latest_map()[1]
            self.log('gui', f'預覽 {yaml_path}')
        except Exception as e:  # noqa: BLE001
            QMessageBox.warning(self, '讀取失敗', str(e))

    # ---- 錄製 ----
    def start_logger(self):
        out = self.log_csv.text()
        if not out or not self._confirm_overwrite(out):
            return
        if self.ros.robot_pose() is None and not self._ask('目前沒有 map→base_link 定位，仍要開始錄製嗎？'):
            return
        self.start_ros('logger', ['ros2', 'run', 'car_control', 'waypoint_logger_tf', '--ros-args',
                                  '-p', f'output_csv:={out}',
                                  '-p', f'record_distance:={self.log_dist.value():.3f}'])

    # ---- 定位 / 自走 ----
    def start_localization(self):
        if self.pm.is_running('mapping'):
            QMessageBox.warning(self, '衝突', '建圖正在執行（同樣是 cartographer_node），請先停止建圖。')
            return
        pb = self.loc_map.text()
        if not os.path.isfile(pb):
            QMessageBox.warning(self, '找不到檔案', f'找不到 {pb}')
            return
        if not self._need_lidar():
            return
        self.map_view.clear_map()
        started = self.start_ros('localization', ['ros2', 'launch', 'my_cartographer_config',
                                                  'localization.launch.py', f'map:={pb}'])
        self.load_auto_csv()
        self.map_view.set_candidate(None)
        if started and self.chk_auto_reloc.isChecked():
            self.lbl_reloc.setText('定位啟動中，稍後自動找位置…')
            QTimer.singleShot(5000, lambda: self.auto_relocalize(auto=True))

    # ---- 重定位：自動找位置 / 指定位置 ----
    def _reloc_map_yaml(self):
        """跟 .pbstream 同名的 .yaml（兩者是同一次建圖存的，座標一致）。"""
        y = os.path.splitext(self.loc_map.text())[0] + '.yaml'
        return y if os.path.isfile(y) else None

    def _get_relocalizer(self):
        """回傳 (Relocalizer, 來源說明)；地圖檔沒變就重用。在 worker thread 呼叫。"""
        y = self._reloc_map_yaml()
        if y is not None:
            key = (y, os.path.getmtime(y))
            if self._reloc_cache[0] != key:
                self._reloc_cache = (key, relocalize.Relocalizer(relocalize.GridMap.from_yaml(y)))
            return self._reloc_cache[1], os.path.basename(y)
        grid, _ = self.ros.latest_map()
        if grid is None:
            raise RuntimeError(f'找不到 {os.path.splitext(self.loc_map.text())[0]}.yaml，也沒有收到 /map')
        # 沒有 .yaml 只好用目前的 /map（定位剛開始時大致等於舊地圖）
        return relocalize.Relocalizer(relocalize.GridMap.from_occupancy_grid(grid)), '/map（找不到同名 .yaml）'

    def auto_relocalize(self, auto=False):
        if self._reloc_busy:
            return
        if auto and not self.pm.is_running('localization'):
            return
        pts, why = self.ros.scan_points_in_base()
        if pts is None:
            self.lbl_reloc.setText(f'❌ {why}')
            if not auto:
                QMessageBox.warning(self, '無法找位置', why)
            return
        self._reloc_busy = True
        self.btn_reloc.setEnabled(False)
        self.lbl_reloc.setText('比對中…')
        self.log('gui', f'自動找位置：用 {len(pts)} 個雷達點跟地圖比對…')

        def work():
            res = {'pts': pts, 'auto': auto}
            try:
                t0 = time.monotonic()
                rl, src = self._get_relocalizer()
                res['cands'] = rl.search(pts, progress=self.sig.reloc_progress.emit)
                res['src'] = src
                res['sec'] = time.monotonic() - t0
            except Exception as e:  # noqa: BLE001
                res['error'] = str(e)
            self.sig.reloc_done.emit(res)
        threading.Thread(target=work, daemon=True).start()

    @staticmethod
    def _pts_in_map(pts, pose):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        return [(x + c * px - s * py, y + s * px + c * py) for px, py in pts]

    def _on_reloc_done(self, res):
        self._reloc_busy = False
        self.btn_reloc.setEnabled(True)
        if 'error' in res:
            self.lbl_reloc.setText(f'❌ 找位置失敗：{res["error"]}')
            self.log('gui', f'❌ 找位置失敗：{res["error"]}')
            if not res['auto']:
                QMessageBox.warning(self, '找位置失敗', res['error'])
            return
        cands, pts = res['cands'], res['pts']
        level, why = relocalize.assess(cands)
        self.log('gui', f'找位置完成（{res["sec"]:.1f}s，地圖 {res["src"]}）：{why}')
        for i, c in enumerate(cands[:5]):
            self.log('gui', f'  候選 {i + 1}: ({c.x:.2f}, {c.y:.2f}) {math.degrees(c.yaw):.0f}°  分數 {c.score:.2f}')
        if level == 'bad':
            self.lbl_reloc.setText(f'❌ {why}')
            if not res['auto']:
                QMessageBox.warning(self, '找不到位置',
                                    f'{why}\n\n可能原因：車子不在這張地圖範圍內、地圖選錯、周圍有很多地圖上沒有的東西。\n'
                                    '可以改用「在地圖上指定位置」。')
            if not cands:
                return
        self._review_candidates(cands, pts, level, why)

    def _review_candidates(self, cands, pts, level, why):
        """一個一個顯示候選讓使用者確認。"""
        n = min(len(cands), 5)
        i = 0
        while True:
            c = cands[i]
            self.map_view.set_candidate(c.as_tuple(), self._pts_in_map(pts, c.as_tuple()),
                                        f'候選 {i + 1}/{n}  分數 {c.score:.2f}')
            self.lbl_reloc.setText(f'候選 {i + 1}/{n}：({c.x:.2f}, {c.y:.2f}) {math.degrees(c.yaw):.0f}°，'
                                   f'分數 {c.score:.2f}')
            if i == 0:
                head = {'ok': '✅ 找到位置', 'ambiguous': '⚠ 找到位置，但賽道有長得很像的地方',
                        'bad': '❌ 分數偏低，可能不對'}[level]
            else:
                head = f'其他候選（第一名分數 {cands[0].score:.2f}）'
            box = QMessageBox(self)
            box.setWindowTitle('確認位置')
            box.setText(f'{head}\n\n候選 {i + 1}/{n}：x={c.x:.2f} m, y={c.y:.2f} m, 車頭 {math.degrees(c.yaw):.0f}°\n'
                        f'分數 {c.score:.2f}（1.0 = 雷達點完全貼齊牆壁）\n\n{why}\n\n'
                        '請看右邊地圖：綠色雷達點有沒有貼齊牆壁、綠色車子的位置與方向對不對。')
            b_apply = box.addButton('套用這個位置', QMessageBox.AcceptRole)
            b_next = box.addButton('下一個候選', QMessageBox.ActionRole) if n > 1 else None
            box.addButton('取消', QMessageBox.RejectRole)
            box.exec_()
            clicked = box.clickedButton()
            if clicked is b_apply:
                self._apply_pose(*c.as_tuple())
                return
            if b_next is not None and clicked is b_next:
                i = (i + 1) % n
                continue
            self.map_view.set_candidate(None)
            self.lbl_reloc.setText('已取消')
            return

    def _on_pick_toggled(self, on):
        if on and self.map_view._frame is None:
            QMessageBox.information(self, '沒有地圖', '右邊地圖還沒顯示，請先啟動定位（或預覽地圖）。')
            self.btn_pick.setChecked(False)
            return
        self.map_view.set_pick_mode(on)
        if on:
            self.map_view.setFocus()
            self.lbl_reloc.setText('在右邊地圖上：車子位置按下 → 往車頭方向拖曳 → 放開')

    def _on_pose_picked(self, x, y, yaw):
        self.btn_pick.setChecked(False)
        pts, _ = self.ros.scan_points_in_base()
        pose = (x, y, yaw)
        msg = f'你指定的位置：x={x:.2f} m, y={y:.2f} m, 車頭 {math.degrees(yaw):.0f}°'
        if pts is not None:
            # 在指定位置附近（±0.5 m、±20°）先細修一下，點得不準也沒關係
            try:
                QApplication.setOverrideCursor(Qt.WaitCursor)
                rl, _src = self._get_relocalizer()
                before = rl.score(pts, pose)
                x1, y1, a1, _ = rl._refine(pts, x, y, yaw, 0.5, 0.05, math.radians(20), math.radians(2))
                x1, y1, a1, sc = rl._refine(pts, x1, y1, a1, 0.05, 0.01, math.radians(2), math.radians(0.2))
                if sc > before:
                    pose = (float(x1), float(y1), relocalize._wrap(float(a1)))
                    msg += (f'\n附近細修後：x={pose[0]:.2f} m, y={pose[1]:.2f} m, 車頭 {math.degrees(pose[2]):.0f}°'
                            f'\n分數 {before:.2f} → {sc:.2f}（1.0 = 雷達點完全貼齊牆壁）')
            except Exception as e:  # noqa: BLE001
                self.log('gui', f'⚠ 細修失敗（直接用指定的位置）：{e}')
            finally:
                QApplication.restoreOverrideCursor()
        self.map_view.set_candidate(pose, self._pts_in_map(pts, pose) if pts is not None else None, '指定位置')
        if self._ask(msg + '\n\n右邊綠色雷達點有貼齊牆壁嗎？要套用這個位置嗎？'):
            self._apply_pose(*pose)
        else:
            self.map_view.set_candidate(None)
            self.lbl_reloc.setText('已取消')

    def _apply_pose(self, x, y, yaw):
        if not self.pm.is_running('localization') and not self._ask(
                'GUI 沒有偵測到「定位」在執行，還是要嘗試把位置送給 Cartographer 嗎？'):
            return
        try:
            from ament_index_python.packages import get_package_share_directory
            cfg = os.path.join(get_package_share_directory('my_cartographer_config'), 'config')
        except Exception as e:  # noqa: BLE001
            QMessageBox.warning(self, '找不到設定', f'找不到 my_cartographer_config：{e}')
            return
        self.lbl_reloc.setText(f'套用位置 ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°)…')
        self.log('gui', f'套用位置 ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°) → /start_trajectory')

        def work():
            try:
                tid = self.ros.set_initial_pose(x, y, yaw, cfg, 'hokuyo_2d_localization.lua',
                                                log=lambda t: self.sig.log.emit('gui', t))
                self.sig.pose_applied.emit(True, f'新定位軌跡 {tid}')
            except Exception as e:  # noqa: BLE001
                self.sig.pose_applied.emit(False, str(e))
        threading.Thread(target=work, daemon=True).start()

    def _on_pose_applied(self, ok, msg):
        if ok:
            self.lbl_reloc.setText(f'✅ 已套用（{msg}）。橘色車子應該跳到綠色位置，雷達點貼齊牆壁就可以自走。')
            self.log('gui', f'✅ 已套用位置（{msg}）')
            QTimer.singleShot(4000, lambda: self.map_view.set_candidate(None))
        else:
            self.lbl_reloc.setText(f'❌ 套用失敗：{msg}')
            self.log('gui', f'❌ 套用位置失敗：{msg}')
            QMessageBox.warning(self, '套用失敗', msg)

    def start_for_auto(self):
        self.start_ros('vesc', ['ros2', 'launch', 'vesc_driver', 'vesc_driver_node.launch.py'])
        self.start_ros('lidar', ['ros2', 'launch', 'my_robot_bringup', 'robot.launch.py'])
        self.start_localization()

    def load_auto_csv(self):
        p = self.auto_csv.text()
        if not os.path.isfile(p):
            self.map_view.set_waypoints([])
            return
        try:
            pts = map_io.load_waypoints(p)
            self.map_view.set_waypoints(pts)
            self.log('gui', f'載入路徑 {p}（{len(pts)} 點）')
        except Exception as e:  # noqa: BLE001
            self.log('gui', f'❌ 讀取 {p} 失敗: {e}')

    def start_pursuit_only(self):
        if getattr(self, 'overtake_tab', None) is not None:
            self.overtake_tab.disable()   # 兩個控制器不能同時送 /drive
        csv_path = self.auto_csv.text()
        if not os.path.isfile(csv_path):
            QMessageBox.warning(self, '找不到檔案', f'找不到路徑 {csv_path}')
            return False
        self.load_auto_csv()
        return self.start_ros('pursuit', [
            'ros2', 'run', 'car_control', 'pure_pursuit_tf', '--ros-args',
            '-r', '/ackermann_cmd:=/drive',
            '-p', f'waypoint_csv:={csv_path}',
            '-p', f'speed:={self.pp_speed.value():.3f}',
            '-p', f'lookahead:={self.pp_look.value():.3f}'])

    def reverse_auto_csv(self):
        p = self.auto_csv.text()
        if not os.path.isfile(p):
            QMessageBox.warning(self, '找不到檔案', f'找不到路徑 {p}')
            return None
        out = map_io.write_reversed(p)
        self.auto_csv.setText(out)
        self.load_auto_csv()
        self.log('gui', f'已反轉路徑方向 → {out}')
        return out

    def _check_direction(self):
        """路徑方向跟車頭相反時 pure pursuit 會完全不送指令；回傳 False = 取消自走。"""
        pose = self.ros.robot_pose()
        if pose is None:
            return True
        try:
            pts = map_io.load_waypoints(self.auto_csv.text())
        except OSError:
            return True
        look = self.pp_look.value()
        fwd = map_io.pursuit_target_local_x(pts, pose, look)
        rev = map_io.pursuit_target_local_x(pts[::-1], pose, look)
        if fwd is None or fwd > 0:
            return True
        if rev is not None and rev > 0:
            ans = QMessageBox.question(
                self, '路徑方向相反',
                '目前路徑的前進方向跟車頭方向相反：Pure Pursuit 找到的目標點在車子後方 '
                f'{-fwd:.2f} m，這樣它不會送出任何指令，車子不會動。\n\n'
                '要自動反轉路徑方向嗎？（會另存成 *_reversed.csv）\n'
                '如果其實是車子擺反了，請選 No，把車頭轉過來再開始。',
                QMessageBox.Yes | QMessageBox.No | QMessageBox.Cancel)
            if ans == QMessageBox.Yes:
                return self.reverse_auto_csv() is not None
            return ans == QMessageBox.No and self._ask('不反轉、照原路徑開始？（車子可能不會動）')
        return self._ask('不論哪個方向，目標點都在車子後方（車子可能不在路徑上，或定位不準）。\n'
                         '仍要開始自走嗎？')

    def start_auto(self):
        problems = []
        if not self.ros.vesc_state()[0]:
            problems.append('・沒有收到 VESC 狀態 (/sensors/core)')
        pose = self.ros.robot_pose()
        if pose is None or pose[3] > 1.0:
            problems.append('・沒有 map→base_link 定位')
        if not self.pm.is_running('localization') and not self.pm.is_running('mapping'):
            problems.append('・定位沒有在 GUI 中啟動')
        if self.chk_kb.isChecked() or self.pm.is_running('joy'):
            problems.append('・搖控（鍵盤或搖桿）還開著，可能互相搶指令')
        msg = f'速度 {self.pp_speed.value():.2f} m/s，前視 {self.pp_look.value():.2f} m\n\n'
        if problems:
            msg += '注意：\n' + '\n'.join(problems) + '\n\n'
        msg += '確定車子周圍淨空、要開始自走嗎？（Esc = 緊急停止）'
        if not self._ask(msg):
            return
        if not self._check_direction():
            return
        self.start_ros('bridge', ['ros2', 'run', 'car_control', 'drive_to_vesc_bridge'])
        self.start_pursuit_only()
        self.log_filter.setCurrentIndex(self.log_filter.findData('pursuit'))

    def stop_auto(self):
        self.pm.stop('pursuit')  # pure pursuit 收到 Ctrl+C 會先送停車
        self._stop_burst = 20
        # bridge 留著，讓它把停車指令送到 VESC；之後手動或全部關閉再收

    def emergency_stop(self):
        if getattr(self, 'overtake_tab', None) is not None:
            self.overtake_tab.disable()
        if self.map_view.pick_mode():
            self.btn_pick.setChecked(False)
        self.chk_kb.setChecked(False)
        self._clear_keys()
        for k in ('pursuit', 'joy'):
            self.pm.stop(k)
        self._stop_burst = 30  # 1.5 秒內持續送 servo 置中 + ERPM 0
        self.log('gui', '⛔ 緊急停止：已停止自走 / 搖桿，持續送出停車指令')

    def stop_everything(self):
        if self.pm.running_keys() and not self._ask('要關閉所有執行中的程式嗎？'):
            return
        self.emergency_stop()
        self.pm.stop_all()

    # ================================================================== 轉向中位
    def _on_trim_changed(self, val):
        center = val / 1000.0
        self.ros.SERVO_CENTER = center
        self.lbl_trim.setText(f'{center:.3f}')
        if getattr(self, '_trim_loading', True):
            return
        if not self.chk_kb.isChecked() or not self._teleop_active:
            self.lbl_teleop.setText(f'servo {center:.3f} | ERPM 0')
        # 預覽：沒有別的程式在控車時，送幾次「中位 + ERPM 0」讓輪子轉到新中位
        if not (self.pm.is_running('pursuit') or self.pm.is_running('joy') or self._teleop_active):
            self._stop_burst = max(self._stop_burst, 4)
        if not hasattr(self, '_trim_save_timer'):
            self._trim_save_timer = QTimer(self, singleShot=True, interval=400, timeout=self._save_trim)
        self._trim_save_timer.start()

    def _save_trim(self):
        if servo_trim is None:
            self.log('gui', '⚠ 找不到 car_calibration，轉向中位只在這次 GUI 有效，不會存檔')
            return
        try:
            v = servo_trim.save_center(self.ros.SERVO_CENTER)
            self.log('gui', f'轉向中位 = {v:.3f}（已存到 {servo_trim.trim_path()}）')
        except OSError as e:
            self.log('gui', f'❌ 轉向中位存檔失敗：{e}')

    # ================================================================== 搖操
    KEYMAP = {
        Qt.Key_W: 'fwd', Qt.Key_Up: 'fwd',
        Qt.Key_S: 'back', Qt.Key_Down: 'back',
        Qt.Key_A: 'left', Qt.Key_Left: 'left',
        Qt.Key_D: 'right', Qt.Key_Right: 'right',
        Qt.Key_Space: 'brake',
    }

    def eventFilter(self, obj, ev):
        if self.chk_kb.isChecked():
            et = ev.type()
            # 診斷：輸入法吃掉按鍵時，Qt 只會收到 InputMethod 事件
            if et == QEvent.InputMethod and (ev.commitString() or ev.preeditString()):
                self.log('gui', f'⚠ 按鍵被輸入法攔截（commit={ev.commitString()!r} preedit={ev.preeditString()!r}，'
                                f'焦點在 {type(QApplication.focusWidget()).__name__}）→ 請把輸入法切成英文')
            elif (et == QEvent.KeyPress and not ev.isAutoRepeat() and obj is self.windowHandle()
                  and not (self.KEYMAP.get(ev.key()) in self._kb_active())):
                fw = QApplication.focusWidget()
                name = QKeySequence(ev.key()).toString() or hex(ev.key())
                k = self.KEYMAP.get(ev.key())
                self.log('gui', f'收到按鍵 {name} → {k or "（不是搖操鍵）"}；焦點：{type(fw).__name__ if fw else "無"}')
        if ev.type() in (QEvent.KeyPress, QEvent.KeyRelease):
            k = self.KEYMAP.get(ev.key())
            if k is not None and self.chk_kb.isChecked():
                if ev.type() == QEvent.KeyPress:
                    # 遠端桌面（RustDesk 等）按住時會一直送「按下/放開」，每次按下都當作還按著
                    self.kb_down[k] = True
                    self.kb_release.pop(k, None)
                elif not ev.isAutoRepeat():
                    self.kb_release[k] = time.monotonic()
                return True
            if (k is not None and ev.type() == QEvent.KeyPress and not ev.isAutoRepeat()
                    and not self._is_text_input(QApplication.focusWidget())
                    and time.monotonic() - self._kb_hint_time > 3.0):
                self._kb_hint_time = time.monotonic()
                self.log('gui', '⚠ 鍵盤搖操尚未啟用：請到「② 搖控」勾選「啟用鍵盤搖操」')
                self.statusBar().showMessage('鍵盤搖操尚未啟用：請到「② 搖控」勾選「啟用鍵盤搖操」', 4000)
        return super().eventFilter(obj, ev)

    @staticmethod
    def _is_text_input(widget):
        return widget is not None and widget.testAttribute(Qt.WA_InputMethodEnabled)

    def _on_focus_changed(self, _old, new):
        # 注音輸入法會把 W/A/S/D/空白鍵 吃掉；搖操啟用時不讓焦點停在輸入框
        if self.chk_kb.isChecked() and self._is_text_input(new):
            self.setFocus()
            self.statusBar().showMessage('鍵盤搖操啟用中，輸入框暫時不能打字（先取消勾選）', 3000)

    def _kb_active(self):
        """目前視為「按著」的鍵盤鍵。遠端模式下放開後要等一下沒有再按下才算放開。"""
        grace = 0.6 if getattr(self, 'chk_remote', None) is not None and self.chk_remote.isChecked() else 0.0
        now = time.monotonic()
        for k, t in list(self.kb_release.items()):
            if now - t >= grace:
                self.kb_down.pop(k, None)
                self.kb_release.pop(k, None)
        return set(self.kb_down)

    def _clear_keys(self):
        self.held.clear()
        self.kb_down.clear()
        self.kb_release.clear()

    def _on_app_state(self, state):
        if state != Qt.ApplicationActive:
            self._clear_keys()

    def _on_kb_toggled(self, on):
        self.teleop_box.setEnabled(on)
        self._clear_keys()
        if on:
            if self.pm.is_running('joy') and self._ask(
                    '實體搖桿程式正在執行，它會一直送「速度 0」蓋掉鍵盤指令。\n要先停止搖桿嗎？'):
                self.pm.stop('joy')
            if self.pm.is_running('pursuit'):
                QMessageBox.warning(self, '注意', '自走正在執行，鍵盤搖操會和它搶指令。')
            self.setFocus()
            self.log('gui', '鍵盤搖操已啟用')
        else:
            self._stop_burst = max(self._stop_burst, 5)

    def _teleop_tick(self):
        # 停車指令連發（緊急停止 / 放開按鍵）
        if self._stop_burst > 0:
            self.ros.publish_stop()
            self._stop_burst -= 1

        if not self.chk_kb.isChecked():
            self._teleop_active = False
            return
        h = self.held | self._kb_active()
        fwd = ('fwd' in h) - ('back' in h)
        steer = ('right' in h) - ('left' in h)
        brake = 'brake' in h
        if fwd or steer or brake:
            erpm = 0.0 if brake else fwd * float(self.sld_erpm.value())
            servo = self.ros.SERVO_CENTER + steer * self.sld_steer.value() / 100.0   # 比中位小 = 左
            self.ros.publish_cmd(servo, erpm)
            self._teleop_active = True
            self.lbl_teleop.setText(f'servo {servo:.2f} | ERPM {erpm:.0f}')
        elif self._teleop_active:
            self._teleop_active = False
            self._stop_burst = max(self._stop_burst, 5)
            self.lbl_teleop.setText(f'servo {self.ros.SERVO_CENTER:.3f} | ERPM 0')

    # ================================================================== 狀態更新
    @staticmethod
    def _badge(label, text, ok):
        color = '#1e8449' if ok is True else ('#b9770e' if ok is None else '#7b241c')
        label.setText(text)
        label.setStyleSheet(f'font-size: 15px; padding: 4px 10px; border-radius: 6px; '
                            f'background: {color}; color: white;')

    def _update_status(self):
        ok, volt = self.ros.vesc_state()
        self._badge(self.lbl_vesc, f'VESC {volt:.1f} V' if ok else 'VESC 離線', ok)
        hz = self.ros.scan_hz()
        self._badge(self.lbl_scan, f'雷達 {hz:.0f} Hz' if hz > 0 else '雷達 無資料',
                    True if hz > 20 else (None if hz > 0 else False))
        pose = self.ros.robot_pose()
        if pose is None:
            self._badge(self.lbl_tf, '定位 無', False)
        elif pose[3] > 1.0:
            self._badge(self.lbl_tf, f'定位 過期 {pose[3]:.1f}s', None)
        else:
            self._badge(self.lbl_tf, f'定位 ({pose[0]:.2f}, {pose[1]:.2f})', True)

        if self.chk_kb.isChecked():
            names = {'fwd': 'W', 'back': 'S', 'left': 'A', 'right': 'D', 'brake': '空白'}
            keys = ' '.join(names[k] for k in ('fwd', 'back', 'left', 'right', 'brake') if k in (self.held | self._kb_active()))
            others = self.ros.other_cmd_publishers()
            warn = ''
            if not self.isActiveWindow():
                warn += '\n⚠ 視窗沒有焦點，請先點一下這個視窗'
            if others:
                warn += '\n⚠ 其他程式也在送馬達指令，會互搶：' + '、'.join(others)
            if not self.ros.vesc_state()[0]:
                warn += '\n⚠ VESC 離線，指令送不到車上'
            self.lbl_kb_state.setText(f'按鍵：{keys or "（無）"}{warn}')
            self.lbl_kb_state.setStyleSheet('color:#c0392b;font-weight:bold;' if warn else 'color:#1e8449;')
        else:
            self.lbl_kb_state.setText('未啟用（請勾選上面的「啟用鍵盤搖操」）')
            self.lbl_kb_state.setStyleSheet('color:#888;')

        if self.pm.is_running('pursuit'):
            self._badge(self.lbl_mode, '模式：自走中', None)
        elif self.chk_kb.isChecked():
            self._badge(self.lbl_mode, '模式：鍵盤搖操', None)
        elif self.pm.is_running('joy'):
            self._badge(self.lbl_mode, '模式：搖桿', None)
        elif self.pm.is_running('mapping'):
            self._badge(self.lbl_mode, '模式：建圖中', True)
        else:
            self._badge(self.lbl_mode, '模式：待機', True)

        # 地圖（預覽檔案時暫停即時 /map，直到收到新的 /map）
        grid, seq = self.ros.latest_map()
        if self._preview_seq is not None and seq > self._preview_seq:
            self._preview_seq = None
        if grid is not None and seq != self._map_seq_shown and self._preview_seq is None:
            self._map_seq_shown = seq
            try:
                img = map_io.grid_to_image(grid)
                o = grid.info.origin.position
                self.map_view.set_map(img, grid.info.resolution, o.x, o.y)
            except Exception as e:  # noqa: BLE001
                self.log('gui', f'地圖轉換失敗: {e}')
        self.map_view.set_pose(pose[:3] if pose is not None and pose[3] < 2.0 else None)
        self.map_view.set_scan(self.ros.scan_points_in_map() if self.chk_scan.isChecked() else None)

    # ================================================================== log
    def log(self, key, text):
        self._on_output(key, text)

    def _on_output(self, key, line):
        title = 'GUI' if key == 'gui' else TITLES.get(key, key)
        for ln in line.split('\n'):
            entry = f'[{title}] {ln}'
            self.logs[key].append(entry)
            self.all_log.append((key, entry))
            want = self.log_filter.currentData()
            if want is None or want == key:
                self.log_view.appendPlainText(entry)

    def _refresh_log(self):
        want = self.log_filter.currentData()
        lines = [e for k, e in self.all_log] if want is None else list(self.logs[want])
        self.log_view.setPlainText('\n'.join(lines[-3000:]))
        self.log_view.moveCursor(QTextCursor.End)

    def _clear_log(self):
        self.all_log.clear()
        self.logs.clear()
        self.log_view.clear()

    def _on_state(self, key, running):
        row = self.rows.get(key)
        if row is not None:
            row.set_running(running)
        if key == 'centerline':
            self.btn_centerline.setEnabled(not running)

    def _on_finished(self, key, rc):
        if key == 'centerline':
            out = self._last_centerline_csv
            if rc == 0 and out and os.path.isfile(out):
                self.auto_csv.setText(out)
                self.load_auto_csv()
                self.log('gui', f'中心線已帶入「⑤ 自走」：{out}')
            else:
                self.log('gui', '❌ 中心線生成失敗，請看上面的訊息')
        elif key == 'logger':
            out = self.log_csv.text()
            if os.path.isfile(out):
                self.log('gui', f'錄製完成：{out}（可在「⑤ 自走」選用）')
        elif key == 'pursuit':
            self._stop_burst = max(self._stop_burst, 10)

    # ================================================================== 設定
    def _load_settings(self):
        s = self.settings
        d = s.value('data_dir', '')
        self.data_dir.setText(d if d and os.path.isdir(d) else DATA_DIR_DEFAULT)
        self.cl_yaml.setText(existing_or_default(s.value('cl_yaml'), self.cl_yaml.edit.text()))
        self.cl_csv.setText(existing_or_default(s.value('cl_csv'), self.cl_csv.edit.text(), must_exist=False))
        self.log_csv.setText(existing_or_default(s.value('log_csv'), self.log_csv.edit.text(), must_exist=False))
        self.loc_map.setText(existing_or_default(s.value('loc_map'), self.loc_map.edit.text()))
        self.auto_csv.setText(existing_or_default(s.value('auto_csv'), self.auto_csv.edit.text()))
        self.pp_speed.setValue(float(s.value('pp_speed', 1.5)))
        self.pp_look.setValue(float(s.value('pp_look', 0.8)))
        self.sld_erpm.setValue(int(s.value('kb_erpm', 3000)))
        self.sld_steer.setValue(int(s.value('kb_steer', 30)))
        self.chk_auto_clean.setChecked(str(s.value('auto_clean', 'true')).lower() == 'true')
        remote = remote_session_detected()
        saved = s.value('remote_mode', None)
        self.chk_remote.setChecked(remote if saved is None else str(saved).lower() == 'true')
        self.chk_auto_reloc.setChecked(str(s.value('auto_reloc', 'true')).lower() == 'true')
        if remote and not self.chk_remote.isChecked():
            self.log('gui', '偵測到遠端桌面連線（RustDesk 等），建議勾選「② 搖控 → 遠端桌面模式」')
        # 讀檔不觸發預覽 / 存檔（_trim_loading 時 _on_trim_changed 只更新數值與標籤）
        self._trim_loading = True
        self.sld_trim.setValue(round(1000 * (servo_trim.load_center() if servo_trim else 0.5)))
        self.ros.SERVO_CENTER = self.sld_trim.value() / 1000.0
        self.lbl_trim.setText(f'{self.ros.SERVO_CENTER:.3f}')
        self.lbl_teleop.setText(f'servo {self.ros.SERVO_CENTER:.3f} | ERPM 0')
        self._trim_loading = False
        self.lbl_erpm.setText(f'{self.sld_erpm.value()} ERPM')
        self.lbl_steer.setText(f'±{self.sld_steer.value() / 100:.2f}')
        self.load_auto_csv()

    def _save_settings(self):
        s = self.settings
        s.setValue('data_dir', self.data_dir.text())
        s.setValue('cl_yaml', self.cl_yaml.text())
        s.setValue('cl_csv', self.cl_csv.text())
        s.setValue('log_csv', self.log_csv.text())
        s.setValue('loc_map', self.loc_map.text())
        s.setValue('auto_csv', self.auto_csv.text())
        s.setValue('pp_speed', self.pp_speed.value())
        s.setValue('pp_look', self.pp_look.value())
        s.setValue('kb_erpm', self.sld_erpm.value())
        s.setValue('kb_steer', self.sld_steer.value())
        s.setValue('auto_clean', self.chk_auto_clean.isChecked())
        s.setValue('remote_mode', self.chk_remote.isChecked())
        s.setValue('auto_reloc', self.chk_auto_reloc.isChecked())

    def closeEvent(self, ev):
        running = self.pm.running_keys()
        if running:
            names = '、'.join(self.pm.title(k) for k in running)
            if not self._ask(f'還有程式在執行：{names}\n關閉視窗會一起停止，確定嗎？'):
                ev.ignore()
                return
        self._save_settings()
        if getattr(self, 'overtake_tab', None) is not None:
            self.overtake_tab.disable()
        self.chk_kb.setChecked(False)
        for _ in range(3):
            self.ros.publish_stop()
        # 先停自走，再停其他（讓停車指令有機會送到 VESC）
        self.pm.stop('pursuit')
        self.pm.stop('joy')
        self.pm.stop_all()
        self.statusBar().showMessage('正在關閉所有程式…')
        QApplication.processEvents()
        self.pm.wait_all(timeout=10.0)
        ev.accept()


def remote_session_detected():
    """有沒有遠端桌面正在連線（RustDesk 連線時會有 --cm 程序）。"""
    import subprocess
    pats = ['rustdesk --cm', 'x11vnc', 'Xvnc', 'nxnode', 'anydesk', 'teamviewer', 'todesk']
    for p in pats:
        if subprocess.run(['pgrep', '-f', p], capture_output=True).returncode == 0:
            return True
    return False


def read_pgm(path):
    """讀 P5 / P2 pgm，回傳 uint8 numpy 影像（不依賴 cv2）。"""
    import numpy as np
    with open(path, 'rb') as f:
        data = f.read()
    tokens, i = [], 0
    while len(tokens) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        tokens.append(data[i:j])
        i = j
    magic, w, h, maxval = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    if magic == b'P5':
        arr = np.frombuffer(data, dtype=np.uint8, count=w * h, offset=i + 1)
    elif magic == b'P2':
        arr = np.array(data[i:].split()[:w * h], dtype=np.int32)
    else:
        raise ValueError(f'不支援的 pgm 格式 {magic!r}')
    arr = arr.reshape(h, w).astype(np.float32)
    return np.ascontiguousarray((arr * (255.0 / maxval)).astype(np.uint8))


def main():
    from car_gui.ros_bridge import RosBridge

    app = QApplication(sys.argv)
    app.setApplicationName('F1TENTH 控制台')
    f = app.font()
    f.setPointSize(11)
    app.setFont(f)

    ros = RosBridge()
    win = MainWindow(ros)
    win.show()

    # 終端機 Ctrl+C 也能正常關閉
    signal.signal(signal.SIGINT, lambda *_: win.close())
    keepalive = QTimer(timeout=lambda: None, interval=200)
    keepalive.start()

    rc = app.exec_()
    ros.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
