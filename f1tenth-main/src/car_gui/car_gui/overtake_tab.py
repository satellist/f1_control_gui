"""「⑨ 超車」分頁：超車策略（overtaking_ros2 + car_overtake）的啟動、狀態與視覺化。

- 啟動 / 停止整套超車節點（選地圖資產、速度上限）
- 前置條件檢查：定位、VESC 速度、雙車通訊
- 「啟用控制車子」開關：打開時 GUI 每 0.2 秒送 /overtake/enable=True，安全仲裁才把指令送到 /drive；
  關掉、按緊急停止、GUI 關閉或當掉（0.5 秒沒送）都會停用
- 狀態：決策模式、原因、目標速度、實際輸出、與對手的距離 / 相對速度
- 候選路徑表 + 右邊地圖上畫出 5 條候選（綠 = 可行、紅虛線 = 排除）和選中的路徑（洋紅）
"""
import glob
import json
import math
import os
import threading
import time

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import (
    QComboBox, QDoubleSpinBox, QFormLayout, QGroupBox, QHBoxLayout, QHeaderView, QLabel,
    QPushButton, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
)
from std_msgs.msg import Bool, String

try:
    from overtaking_msgs.msg import CandidatePaths, RelativeState, TargetPath
except ImportError:  # 沒建置超車套件時，分頁顯示說明
    CandidatePaths = RelativeState = TargetPath = None

OK, WARN, BAD, GRAY = '#1e8449', '#b9770e', '#c0392b', '#888'
MODE_STYLE = {   # 決策模式 -> (中文, 顏色)
    'CRUISE': ('巡航', OK), 'FOLLOW': ('跟車', '#2e86c1'), 'PASS': ('超車中', '#8e44ad'),
    'RETURN': ('回正', '#16a085'), 'PACE': ('配速', '#2e86c1'), 'STOP': ('停止', BAD),
}
# 常見原因的中文說明（其他原樣顯示）
REASON_ZH = {
    'waiting_for_map': '等待地圖資產',
    'waiting_for_relative_state': '等待相對狀態（relative_state 沒有輸出）',
    'stale_or_mismatched_state': '狀態過期或地圖不一致',
    'opponent_unavailable': '沒有對手資料（雙車通訊？）',
    'invalid_vehicle_measurement': '車輛量測無效（離開賽道範圍或速度異常）',
    'invalid_gap': '前後距離無效',
    'missing_or_invalid_rollout_feedback': '缺少轉向回授（overtake_inputs 有在跑嗎？）',
    'no_timely_plan': '這一輪沒有及時算完',
    'missing_or_stale_odometry:ego': '自車定位 / 速度過期',
    'missing_or_stale_odometry:opponent': '對手資料過期（雙車通訊）',
    'missing_or_stale_odometry:ego,opponent': '自車與對手資料都過期',
    'odometry_pair_skew': '兩車時間差太大',
}
CAND_STALE_S = 0.5


def reason_zh(r):
    if not r:
        return ''
    return REASON_ZH.get(r, r)


def colored(text, color, bold=False):
    return f'<span style="color:{color};{"font-weight:bold;" if bold else ""}">{text}</span>'


def find_bundles(roots):
    """回傳 [(顯示名稱, maps_root, map_id, bundle_id)]：roots 底下所有 <map_id>/<bundle_id>/bundle.json。"""
    out = []
    for root in roots:
        for b in sorted(glob.glob(os.path.join(root, '*', '*', 'bundle.json'))):
            bundle_dir = os.path.dirname(b)
            map_id, bundle_id = os.path.basename(os.path.dirname(bundle_dir)), os.path.basename(bundle_dir)
            allowed = None
            try:
                with open(os.path.join(bundle_dir, 'planning.json')) as f:
                    allowed = json.load(f).get('planning_allowed')
            except (OSError, ValueError):
                pass
            tag = '' if allowed is None else ('' if allowed else '（planning_allowed=false）')
            out.append((f'{map_id}/{bundle_id}{tag}', root, map_id, bundle_id))
    return out


class OvertakeTab(QWidget):
    def __init__(self, win, ws, data_dir):
        super().__init__()
        self.win, self.ros, self.ws, self.data_dir = win, win.ros, ws, data_dir
        self.lock = threading.Lock()
        self.status = None        # (dict, t)
        self.cands = None         # (list, t)
        self.target = None        # (TargetPath, t)
        self.rel = None           # (RelativeState, t)
        node = self.ros.node
        node.create_subscription(String, '/overtake/status', self._on_status, 10)
        if CandidatePaths is not None:
            node.create_subscription(CandidatePaths, '/overtaking/candidate_paths', self._on_cands, 1)
            node.create_subscription(TargetPath, '/overtaking/target_path', self._on_target, 1)
            node.create_subscription(RelativeState, '/overtaking/relative_state', self._on_rel, 1)
        self.pub_enable = node.create_publisher(Bool, '/overtake/enable', 10)
        self._build()
        self.timer = QTimer(self, timeout=self._tick, interval=200)
        self.timer.start()

    # ------------------------------------------------------------------ ROS（ROS 執行緒）
    def _on_status(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        with self.lock:
            self.status = (d, time.monotonic())

    def _on_cands(self, m):
        paths = [(p.candidate_id, p.target_d_m, p.sampled_valid and p.footprint_sampled_valid,
                  p.rejection_reason, [(q.x, q.y) for q in p.points]) for p in m.paths]
        with self.lock:
            self.cands = (paths, time.monotonic())

    def _on_target(self, m):
        with self.lock:
            self.target = (m, time.monotonic())

    def _on_rel(self, m):
        with self.lock:
            self.rel = (m, time.monotonic())

    # ------------------------------------------------------------------ UI
    def _build(self):
        v = QVBoxLayout(self)
        if CandidatePaths is None:
            v.addWidget(self.win._note('⚠ 找不到 overtaking_msgs。請先建置：\n'
                                       'colcon build --symlink-install --packages-up-to car_overtake'))

        # ---- 1. 啟動 ----
        g = QGroupBox('1. 超車系統')
        form = QFormLayout(g)
        self.cmb_map = QComboBox()
        self._refresh_maps()
        bt_r = QPushButton('重新整理')
        bt_r.clicked.connect(self._refresh_maps)
        hb = QHBoxLayout()
        hb.addWidget(self.cmb_map, 1)
        hb.addWidget(bt_r)
        form.addRow('地圖資產', hb)
        self.sp_speed = QDoubleSpinBox()
        self.sp_speed.setRange(0.2, 3.0)
        self.sp_speed.setSingleStep(0.1)
        self.sp_speed.setValue(1.0)
        self.sp_speed.setSuffix(' m/s')
        form.addRow('速度上限', self.sp_speed)
        form.addRow(self.win._row('overtake', self.start_stack,
                                  'ros2 launch car_overtake overtake.launch.py map_id:=… max_speed:=…'))
        form.addRow(self.win._note(
            '地圖資產必須跟「定位」用的是同一張地圖（同一個原點）。新地圖先在終端執行：\n'
            'ros2 run car_overtake build_overtake_map --map-yaml <地圖.yaml> --centerline <中心線.csv>\n'
            '完成後按「重新整理」。'))
        v.addWidget(g)

        # ---- 2. 前置條件 ----
        g = QGroupBox('2. 前置條件')
        gl = QVBoxLayout(g)
        self.lbl_pre = QLabel('—')
        self.lbl_pre.setTextFormat(Qt.RichText)
        self.lbl_pre.setWordWrap(True)
        gl.addWidget(self.lbl_pre)
        v.addWidget(g)

        # ---- 3. 控制 ----
        g = QGroupBox('3. 控制車子')
        gl = QVBoxLayout(g)
        self.btn_enable = QPushButton('啟用：讓超車策略控制車子')
        self.btn_enable.setCheckable(True)
        self.btn_enable.setMinimumHeight(48)
        self.btn_enable.toggled.connect(self._on_enable_toggled)
        self._style_enable(False)
        gl.addWidget(self.btn_enable)
        gl.addWidget(self.win._note(
            '沒啟用時超車策略只會計算和顯示，不會動車子（可以先用手推車子看決策對不對）。'
            '按 Esc / 緊急停止、關閉視窗、雙車通訊斷線都會讓車停下。'))
        v.addWidget(g)

        # ---- 4. 狀態 ----
        g = QGroupBox('4. 決策狀態（地圖：綠 = 可行候選、紅虛線 = 排除、洋紅 = 選中）')
        gl = QVBoxLayout(g)
        self.lbl_mode = QLabel('—')
        self.lbl_mode.setAlignment(Qt.AlignCenter)
        self.lbl_mode.setMinimumHeight(44)
        gl.addWidget(self.lbl_mode)
        grid = QFormLayout()
        self.l_reason, self.l_speed, self.l_out, self.l_gap, self.l_rel, self.l_block = (
            QLabel('—') for _ in range(6))
        for lb in (self.l_reason, self.l_speed, self.l_out, self.l_gap, self.l_rel, self.l_block):
            lb.setTextFormat(Qt.RichText)
            lb.setWordWrap(True)
        grid.addRow('原因', self.l_reason)
        grid.addRow('目標速度', self.l_speed)
        grid.addRow('送到車上', self.l_out)
        grid.addRow('與對手距離', self.l_gap)
        grid.addRow('相對速度', self.l_rel)
        grid.addRow('仲裁', self.l_block)
        gl.addLayout(grid)
        self.tbl = QTableWidget(5, 3)
        self.tbl.setHorizontalHeaderLabels(['橫向偏移', '可行', '排除原因'])
        self.tbl.setVerticalHeaderLabels([f'#{i}' for i in range(1, 6)])
        self.tbl.horizontalHeader().setSectionResizeMode(2, QHeaderView.Stretch)
        self.tbl.setEditTriggers(QTableWidget.NoEditTriggers)
        self.tbl.setMaximumHeight(190)
        gl.addWidget(self.tbl)
        v.addWidget(g)
        v.addStretch(1)

    def _style_enable(self, on):
        if on:
            self.btn_enable.setText('■ 超車策略控制中（按一下停用）')
            self.btn_enable.setStyleSheet('QPushButton{background:#8e44ad;color:white;font-size:16px;'
                                          'font-weight:bold;border-radius:8px;}')
        else:
            self.btn_enable.setText('▶ 啟用：讓超車策略控制車子')
            self.btn_enable.setStyleSheet('font-size:16px;font-weight:bold;')

    def _refresh_maps(self):
        # 只列這台 Jetson 用 build_overtake_map 建的資產（overtaking_ros2 附帶的地圖是別台電腦建的，
        # 浮點指紋對不上，在這裡載入不了）
        roots = [os.path.join(self.data_dir, 'overtake_maps')]
        cur = self.cmb_map.currentText()
        self.cmb_map.clear()
        for name, root, map_id, bundle_id in find_bundles(roots):
            self.cmb_map.addItem(name, (root, map_id, bundle_id))
        i = self.cmb_map.findText(cur)
        if i >= 0:
            self.cmb_map.setCurrentIndex(i)

    # ------------------------------------------------------------------ 動作
    def start_stack(self):
        data = self.cmb_map.currentData()
        if data is None:
            self.win.log('overtake', '⚠ 沒有地圖資產可用')
            return
        root, map_id, bundle_id = data
        cmd = ['ros2', 'launch', 'car_overtake', 'overtake.launch.py', f'maps_root:={root}',
               f'map_id:={map_id}', f'bundle_id:={bundle_id}', f'max_speed:={self.sp_speed.value():.2f}']
        sha = self._bundle_sha(root, map_id, bundle_id)
        if sha:
            cmd.append(f'manifest_sha256:={sha}')
        self.win.start_ros('overtake', cmd)

    @staticmethod
    def _bundle_sha(root, map_id, bundle_id):
        """build_overtake_map 會在 bundle 旁邊放 <bundle_id>.sha256，有就帶入。"""
        p = os.path.join(root, map_id, bundle_id + '.sha256')
        try:
            with open(p) as f:
                return f.read().split()[0]
        except (OSError, IndexError):
            return ''

    def _on_enable_toggled(self, on):
        if on:
            problem = ''
            if not self.win.pm.is_running('overtake'):
                problem = '超車系統沒有在執行，先按上面的「啟動」。'
            elif self.win.pm.is_running('pursuit'):
                problem = '「⑤ 自走」的 Pure Pursuit 正在執行，兩個控制器會搶 /drive。請先停止自走。'
            elif self.win.chk_kb.isChecked() or self.win.pm.is_running('joy'):
                problem = '鍵盤 / 搖桿搖操正在使用中，請先關閉。'
            if problem:
                self.btn_enable.blockSignals(True)
                self.btn_enable.setChecked(False)
                self.btn_enable.blockSignals(False)
                self.win.log('overtake', '⚠ 無法啟用：' + problem)
                self.win.statusBar().showMessage(problem, 5000)
                return
            self.win.log('overtake', '▶ 超車策略開始控制車子')
        else:
            self.pub_enable.publish(Bool(data=False))
            self.win.log('overtake', '■ 超車策略停止控制')
        self._style_enable(on)

    def disable(self):
        """緊急停止 / 關閉視窗時呼叫。"""
        if self.btn_enable.isChecked():
            self.btn_enable.setChecked(False)
        for _ in range(3):
            self.pub_enable.publish(Bool(data=False))

    # ------------------------------------------------------------------ 畫面（Qt 執行緒）
    def _tick(self):
        now = time.monotonic()
        running = self.win.pm.is_running('overtake')
        if self.btn_enable.isChecked():
            if running:
                self.pub_enable.publish(Bool(data=True))
            else:
                self.disable()
                self.win.log('overtake', '⚠ 超車系統已停止，自動停用控制')

        with self.lock:
            status, cands, target, rel = self.status, self.cands, self.target, self.rel

        # 地圖
        fresh_c = cands is not None and now - cands[1] < CAND_STALE_S and running
        fresh_t = target is not None and now - target[1] < CAND_STALE_S and running
        tmsg = target[0] if fresh_t else None
        tpts = [(p.x, p.y) for p in tmsg.points] if tmsg is not None and tmsg.points else None
        mode = status[0].get('mode') if status and now - status[1] < 1.0 else None
        label = MODE_STYLE.get(mode, (mode or '', ''))[0]
        self.win.map_view.set_overtake(
            [(pts, ok) for _, _, ok, _, pts in cands[0]] if fresh_c else [], tpts, label)

        self._update_pre(now, running)
        if not self.isVisible():
            return
        self._update_status(status[0] if status and now - status[1] < 1.0 else None, running)
        self._update_rel(rel[0] if rel and now - rel[1] < 1.0 else None)
        self._update_table(cands[0] if fresh_c else None, tmsg.candidate_id if tmsg is not None else None)

    def _update_pre(self, now, running):
        pose = self.ros.robot_pose()
        v2v_ok = False
        v2v_tab = getattr(self.win, 'v2v_tab', None)
        if v2v_tab is not None:
            with v2v_tab.lock:
                alive = v2v_tab.alive
            v2v_ok = bool(alive and alive[0] and now - alive[1] < 1.0)
        items = [
            ('定位 TF', pose is not None and pose[3] < 1.0),
            ('VESC', self.ros.vesc_state()[0]),
            ('雙車通訊（對方在線）', v2v_ok),
        ]
        items.append(('超車系統', running))
        self.lbl_pre.setText('　'.join(colored(('✔ ' if ok else '✘ ') + name, OK if ok else BAD)
                                       for name, ok in items))

    def _update_status(self, d, running):
        if d is None:
            self.lbl_mode.setText('超車系統沒有在執行' if not running else '等待決策…')
            self.lbl_mode.setStyleSheet(f'font-size:20px;font-weight:bold;color:white;background:{GRAY};'
                                        'border-radius:6px;')
            for lb in (self.l_reason, self.l_speed, self.l_out, self.l_block):
                lb.setText('—')
            return
        mode = d.get('mode')
        zh, color = MODE_STYLE.get(mode, (d.get('mode_zh') or '無資料', GRAY))
        ctrl = '　（控制中）' if d.get('enabled') else '　（只顯示，未控制車子）'
        self.lbl_mode.setText(zh + ctrl)
        self.lbl_mode.setStyleSheet(f'font-size:20px;font-weight:bold;color:white;background:{color};'
                                    'border-radius:6px;')
        self.l_reason.setText(reason_zh(d.get('reason')) or '—')
        ts = d.get('target_speed')
        self.l_speed.setText('—' if ts is None else f'{ts:.2f} m/s')
        if d.get('enabled'):
            self.l_out.setText(f'速度 {d.get("cmd_speed", 0):.2f} m/s　轉向 {d.get("cmd_steer", 0):+.3f} rad')
        else:
            self.l_out.setText(colored('未啟用（沒有送指令）', GRAY))
        blocked = d.get('blocked')
        self.l_block.setText(colored('⛔ 停車：' + blocked, BAD, True) if blocked else
                             (colored('正常', OK) if d.get('enabled') else '—'))

    def _update_rel(self, r):
        if r is None:
            self.l_gap.setText('—')
            self.l_rel.setText('—')
            return
        if r.opponent_status != RelativeState.TRACKED:
            self.l_gap.setText(colored(reason_zh(r.reason) or '沒有追蹤到對手', GRAY))
            self.l_rel.setText('—')
            return
        gap = r.delta_s_local_m
        self.l_gap.setText(colored(f'對手在前 {gap:.2f} m', '#3498db', True) if gap >= 0 else
                           colored(f'對手在後 {-gap:.2f} m', '#e67e22', True))
        rv = r.relative_speed_mps
        if not math.isfinite(rv):
            self.l_rel.setText('—')
        elif abs(rv) < 0.05:
            self.l_rel.setText('速度相同')
        else:
            self.l_rel.setText(f'{rv:+.2f} m/s（' + ('對手比較快' if rv > 0 else '我們比較快') + '）')

    def _update_table(self, cands, chosen):
        for row in range(5):
            if cands is None or row >= len(cands):
                for c in range(3):
                    self.tbl.setItem(row, c, QTableWidgetItem('—'))
                continue
            cid, d, ok, why, _ = cands[row]
            items = [QTableWidgetItem(f'{d:+.2f} m'), QTableWidgetItem('✔' if ok else '✘'),
                     QTableWidgetItem('' if ok else reason_zh(why))]
            for c, it in enumerate(items):
                if cid == chosen:
                    it.setBackground(Qt.magenta)
                    it.setForeground(Qt.white)
                self.tbl.setItem(row, c, it)
