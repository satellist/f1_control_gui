"""「⑥ 校正」分頁：IMU bias / 安裝方向、輪速計 ERPM 換算、雷達外參、時間戳，並可把結果寫回設定檔。

計算全部用 car_calibration.core（跟命令列工具 ros2 run car_calibration ... 同一份程式）。
ROS 訊息在 ROS 執行緒進來，只寫進有 lock 的收集器；畫面由 QTimer 在 Qt 執行緒更新。
"""
import collections
import difflib
import math
import os
import shutil
import statistics
import threading
import time

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QAbstractItemView, QCheckBox, QComboBox, QDialog, QDialogButtonBox, QDoubleSpinBox,
    QFormLayout, QGroupBox, QHBoxLayout, QHeaderView, QLabel, QMessageBox, QPlainTextEdit,
    QPushButton, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
)

from car_calibration import core
from car_calibration.paths import calib_dir

COLORS = {'ok': '#1e8449', 'warn': '#b9770e', 'bad': '#c0392b'}
MARK = {'ok': '✔', 'warn': '⚠', 'bad': '✘'}


def checks_html(checks):
    return '<br>'.join(f'<span style="color:{COLORS[l]}">{MARK[l]} {t}</span>' for l, t in checks)


def spin(decimals, lo, hi, value, suffix=''):
    sb = QDoubleSpinBox()
    sb.setDecimals(decimals)
    sb.setRange(lo, hi)
    sb.setValue(value)
    if suffix:
        sb.setSuffix(suffix)
    return sb


# ====================================================================== 收集器（ROS 執行緒寫、Qt 執行緒讀）
class ImuCollector:
    def __init__(self):
        self.lock = threading.Lock()
        self.units = None
        self.latest = None            # (a_si, w_si)
        self.times = collections.deque(maxlen=200)
        self.lag = None
        self.samples = None           # 靜止量測中：list；否則 None
        self.peak = None              # 轉向測試中：[min_z, max_z]；否則 None

    def on_msg(self, msg):
        a = (msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z)
        w = (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z)
        now = time.time()
        with self.lock:
            if self.units is None:
                self.units = core.detect_units(*a)
            a_si, w_si = core.to_si(self.units, a, w)
            self.latest = (a_si, w_si)
            self.times.append(time.monotonic())
            self.lag = now - (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
            if self.samples is not None:
                self.samples.append((*a_si, *w_si))
            if self.peak is not None:
                self.peak[0] = min(self.peak[0], w_si[2])
                self.peak[1] = max(self.peak[1], w_si[2])

    def hz(self):
        now = time.monotonic()
        with self.lock:
            ts = [t for t in self.times if now - t < 2.0]
        return 0.0 if len(ts) < 2 else (len(ts) - 1) / max(ts[-1] - ts[0], 1e-3)


class ScanCollector:
    def __init__(self):
        self.lock = threading.Lock()
        self.lag = None
        self.fov = 20.0
        self.results = None           # 對牆量測中：list[(yaw_deg, dist)]
        self.misses = 0

    def on_msg(self, scan):
        now = time.time()
        with self.lock:
            self.lag = now - (scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9)
            if self.results is None:
                return
            fov = self.fov
        res = core.fit_wall(scan.ranges, scan.angle_min, scan.angle_increment,
                            scan.range_min, scan.range_max, fov)
        with self.lock:
            if self.results is None:
                return
            if res is None:
                self.misses += 1
            else:
                self.results.append(res[:2])


class VescCollector:
    def __init__(self):
        self.rec = core.ErpmRecorder()
        self.lag = None

    def on_msg(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.lag = time.time() - t
        self.rec.add(t, msg.state.speed, msg.state.displacement)


# ====================================================================== 套用前的差異確認視窗
class ApplyDialog(QDialog):
    def __init__(self, parent, changes):
        """changes: [(標題, 路徑, 舊內容或 None, 新內容)]"""
        super().__init__(parent)
        self.setWindowTitle('確認寫入設定檔')
        self.resize(900, 640)
        v = QVBoxLayout(self)
        v.addWidget(QLabel('勾選要寫入的項目。原檔會先備份到 backup/ 資料夾。'))
        self.checks = []
        for title, path, _old, _new in changes:
            cb = QCheckBox(f'{title}　→　{path}')
            cb.setChecked(True)
            self.checks.append(cb)
            v.addWidget(cb)
        view = QPlainTextEdit()
        view.setReadOnly(True)
        view.setFont(QFont('Monospace', 9))
        parts = []
        for title, path, old, new in changes:
            parts.append(f'===== {title}：{path}')
            if old is None:
                parts.append('（新檔案）\n' + new)
            else:
                diff = difflib.unified_diff(old.splitlines(), new.splitlines(), 'before', 'after',
                                            lineterm='', n=1)
                parts.append('\n'.join(list(diff)[2:]) or '（沒有變化）')
        view.setPlainText('\n'.join(parts))
        v.addWidget(view, 1)
        bb = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        bb.button(QDialogButtonBox.Ok).setText('寫入')
        bb.button(QDialogButtonBox.Cancel).setText('取消')
        bb.accepted.connect(self.accept)
        bb.rejected.connect(self.reject)
        v.addWidget(bb)

    def selected(self):
        return [cb.isChecked() for cb in self.checks]


# ====================================================================== 分頁
class CalibTab(QWidget):
    def __init__(self, win, ws):
        super().__init__()
        self.win = win
        self.ros = win.ros
        self.ws = ws
        self.root = os.path.dirname(ws)                      # ~/Desktop/20261119_car
        self.cdir = calib_dir()                              # <root>/calibration
        self.bias_path = os.path.join(self.cdir, 'imu_bias.yaml')
        self.runs_path = os.path.join(self.cdir, 'erpm_runs.csv')
        self.odom_path = os.path.join(self.cdir, 'vesc_odom_calibrated.yaml')
        self.wall_path = os.path.join(self.cdir, 'wall_runs.csv')
        self.launch_path = os.path.join(ws, 'src', 'my_robot_bringup', 'launch', 'robot.launch.py')
        self.bridge_path = os.path.join(ws, 'src', 'car_control', 'car_control', 'drive_to_vesc_bridge.py')

        self.imu = ImuCollector()
        self.scan = ScanCollector()
        self.vesc = VescCollector()
        self.ros.add_listener('imu', self.imu.on_msg)
        self.ros.add_listener('scan', self.scan.on_msg)
        self.ros.add_listener('vesc', self.vesc.on_msg)

        self._static_end = None      # 靜止量測結束的 monotonic 時間
        self._wall_frames = 50
        self.wall_result = None      # 最新一筆對牆量測（dict，見 core.latest_wall）

        self._build()
        self._load_runs()
        self._load_wall()
        self.timer = QTimer(self, timeout=self._tick, interval=200)
        self.timer.start()

    # ------------------------------------------------------------------ UI
    def _build(self):
        v = QVBoxLayout(self)
        note = self.win._note
        v.addWidget(note(f'校正結果存在 {self.cdir}。建議順序：IMU → 輪速計 → 雷達 → 套用。'
                         '同樣的功能也可在終端用 ros2 run car_calibration ... 執行。'))
        hb = QHBoxLayout()
        b = QPushButton('一鍵啟動 底盤 + 雷達')
        b.setMinimumHeight(36)
        b.clicked.connect(self.win.start_hardware)
        hb.addWidget(b)
        v.addLayout(hb)
        self.lbl_live = QLabel()
        self.lbl_live.setWordWrap(True)
        v.addWidget(self.lbl_live)

        # ---- IMU ----
        g = QGroupBox('1. IMU（需要：底盤 VESC）')
        gl = QVBoxLayout(g)
        self.lbl_gyro = QLabel('角速度 z：—')
        self.lbl_gyro.setStyleSheet('font-size: 20px; font-weight: bold;')
        gl.addWidget(self.lbl_gyro)
        row = QHBoxLayout()
        self.spin_static = spin(0, 3, 60, 10, ' 秒')
        self.btn_static = QPushButton('靜止量測（bias / 重力 / 傾斜）')
        self.btn_static.clicked.connect(self.start_static)
        row.addWidget(self.btn_static, 1)
        row.addWidget(self.spin_static)
        gl.addLayout(row)
        gl.addWidget(note('車子放在平地上，量測時不要碰車。結果存成 imu_bias.yaml。'))
        self.lbl_static = QLabel()
        self.lbl_static.setWordWrap(True)
        self.lbl_static.setTextFormat(Qt.RichText)
        gl.addWidget(self.lbl_static)
        self.btn_rotate = QPushButton('開始轉向測試')
        self.btn_rotate.setCheckable(True)
        self.btn_rotate.toggled.connect(self.toggle_rotate)
        gl.addWidget(self.btn_rotate)
        gl.addWidget(note('按下後，從上往下看把車原地「逆時針」轉半圈，再按一次結束。z 應為正。'))
        self.lbl_rotate = QLabel()
        self.lbl_rotate.setWordWrap(True)
        self.lbl_rotate.setTextFormat(Qt.RichText)
        gl.addWidget(self.lbl_rotate)
        gl.addWidget(self.win._row(
            'imu_corr', self.start_corrector,
            'ros2 run car_calibration imu_bias_corrector：換單位 + 扣 bias → /imu/data_fixed（取代 IMU relay）'))
        gl.addWidget(note('「IMU 校正輸出」會取代 ① 的 IMU relay（兩個不能同時開）。'
                          '目前 Cartographer 的 lua 沒用 IMU，開不開都不影響建圖 / 定位。'))
        v.addWidget(g)

        # ---- ERPM ----
        g = QGroupBox('2. 輪速計 ERPM ↔ m/s（需要：底盤 VESC + 搖桿或鍵盤搖操）')
        gl = QVBoxLayout(g)
        form = QFormLayout()
        self.spin_dist = spin(2, 0.5, 30.0, 5.0, ' m')
        self.spin_dist.setSingleStep(0.5)
        form.addRow('量好的直線距離', self.spin_dist)
        self.cmb_dir = QComboBox()
        self.cmb_dir.addItem('前進', 'forward')
        self.cmb_dir.addItem('後退', 'backward')
        form.addRow('這次的方向', self.cmb_dir)
        gl.addLayout(form)
        self.btn_erpm = QPushButton('開始記錄')
        self.btn_erpm.setCheckable(True)
        self.btn_erpm.setMinimumHeight(40)
        self.btn_erpm.toggled.connect(self.toggle_erpm)
        gl.addWidget(self.btn_erpm)
        self.lbl_erpm = QLabel('ERPM：—')
        gl.addWidget(self.lbl_erpm)
        gl.addWidget(note('車停在起點 → 開始記錄 → 慢慢、直直地開到終點 → 停穩後按結束。前進、後退各 3 次。'
                          '開車可用實體搖桿，或到 ② 勾選鍵盤搖操（勾選後回這頁也能用 W/S 開）。'))
        self.table = QTableWidget(0, 5)
        self.table.setHorizontalHeaderLabels(['時間', '方向', '距離 m', '|gain|', 'tacho'])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setMinimumHeight(150)
        gl.addWidget(self.table)
        row = QHBoxLayout()
        b = QPushButton('刪除選取')
        b.clicked.connect(self.delete_runs)
        row.addWidget(b)
        b = QPushButton('全部清空')
        b.clicked.connect(self.clear_runs)
        row.addWidget(b)
        gl.addLayout(row)
        self.lbl_runs = QLabel()
        self.lbl_runs.setWordWrap(True)
        self.lbl_runs.setTextFormat(Qt.RichText)
        gl.addWidget(self.lbl_runs)
        v.addWidget(g)

        # ---- LiDAR ----
        g = QGroupBox('3. 雷達外參 base_link→laser（需要：雷達 + TF）')
        gl = QVBoxLayout(g)
        self.lbl_tf_now = QLabel()
        gl.addWidget(self.lbl_tf_now)
        form = QFormLayout()
        self.spin_fov = spin(0, 5, 60, 20, ' °')
        form.addRow('取正前方幾度內的點', self.spin_fov)
        self.spin_tape = spin(3, 0.0, 10.0, 0.0, ' m')
        self.spin_tape.setSpecialValueText('（不填）')
        self.spin_tape.setSingleStep(0.01)
        form.addRow('捲尺：後輪軸中心到牆', self.spin_tape)
        gl.addLayout(form)
        self.btn_wall = QPushButton('對牆量測（50 幀）')
        self.btn_wall.clicked.connect(self.start_wall)
        gl.addWidget(self.btn_wall)
        gl.addWidget(note('車頭正對平直的牆 1–2 m，用直角尺 / 地磚線讓車身垂直於牆。'
                          '有填捲尺距離的話，會順便算出雷達的 x 位置。'))
        self.lbl_wall = QLabel()
        self.lbl_wall.setWordWrap(True)
        self.lbl_wall.setTextFormat(Qt.RichText)
        gl.addWidget(self.lbl_wall)
        v.addWidget(g)

        # ---- 套用 ----
        g = QGroupBox('4. 套用到設定檔')
        gl = QVBoxLayout(g)
        b = QPushButton('預覽差異並寫入…')
        b.setMinimumHeight(40)
        b.clicked.connect(self.apply)
        gl.addWidget(b)
        gl.addWidget(note('會列出要改的檔案與前後差異，勾選確認後才寫入，原檔先備份到 backup/。'
                          '可寫入：robot.launch.py 的雷達 TF、drive_to_vesc_bridge.py 的 gain / 方向、'
                          'calibration/vesc_odom_calibrated.yaml。IMU bias 量測時已自動存檔。'))
        v.addWidget(g)
        v.addStretch(1)
        self._refresh_tf_label()

    # ------------------------------------------------------------------ 定時更新
    def _tick(self):
        hz = self.imu.hz()
        with self.imu.lock:
            latest, units, peak, lag_i = self.imu.latest, self.imu.units, self.imu.peak, self.imu.lag
            nsamp = None if self.imu.samples is None else len(self.imu.samples)
        lag_s, lag_v = self.scan.lag, self.vesc.lag

        def lag_txt(name, lag, fresh):
            if lag is None or not fresh:
                return f'<span style="color:#888">{name} 無資料</span>'
            ms = lag * 1000
            c = COLORS['ok'] if abs(ms) < 100 else (COLORS['warn'] if abs(ms) < 500 else COLORS['bad'])
            return f'<span style="color:{c}">{name} 時間差 {ms:+.0f} ms</span>'

        unit_txt = {'vesc': 'VESC 原始 g、deg/s（已自動換算）', 'si': 'SI'}.get(units, '—')
        self.lbl_live.setText(
            f'IMU {hz:.0f} Hz（單位：{unit_txt}）｜'
            + ' ｜ '.join([lag_txt('IMU', lag_i, hz > 0), lag_txt('雷達', lag_s, self.ros.scan_hz() > 0),
                           lag_txt('VESC', lag_v, self.ros.vesc_state()[0])]))

        if latest is not None and hz > 0:
            z = latest[1][2]
            self.lbl_gyro.setText(f'角速度 z：{z:+.3f} rad/s　{"↺ 逆時針" if z > 0.05 else ("↻ 順時針" if z < -0.05 else "")}')
        else:
            self.lbl_gyro.setText('角速度 z：—（請先啟動底盤 VESC）')

        if self._static_end is not None:
            left = self._static_end - time.monotonic()
            if left > 0:
                self.lbl_static.setText(f'量測中… 剩 {left:.0f} 秒（{nsamp} 筆），請勿碰車')
            else:
                self._finish_static()

        if peak is not None:
            self.lbl_rotate.setText(f'轉向測試中… z 最小 {peak[0]:+.2f}，最大 {peak[1]:+.2f} rad/s')

        rec, integ, cnt, erpm = self.vesc.rec.live()
        txt = f'ERPM 目前 {erpm:+.0f}'
        if rec:
            d = self.spin_dist.value()
            txt += f'｜記錄中 {cnt} 筆，∫ERPM dt = {integ:+.0f}（暫估 |gain| {abs(integ) / d:.0f}）'
        self.lbl_erpm.setText(txt)

        with self.scan.lock:
            res = None if self.scan.results is None else list(self.scan.results)
            misses = self.scan.misses
        if res is not None:
            if len(res) >= self._wall_frames:
                self._finish_wall(res)
            else:
                self.lbl_wall.setText(f'量測中… {len(res)}/{self._wall_frames} 幀'
                                      + (f'（{misses} 幀前方點不足）' if misses else ''))
                if misses > 100 and not res:
                    self._stop_wall_collect()
                    self.lbl_wall.setText(checks_html([('bad', '正前方抓不到牆：靠近一點、加大角度，或確認雷達有開')]))

    # ------------------------------------------------------------------ IMU
    def start_static(self):
        if self.imu.hz() <= 0:
            QMessageBox.warning(self, 'IMU', '沒有收到 /sensors/imu/raw，請先啟動「底盤 VESC」。')
            return
        with self.imu.lock:
            self.imu.samples = []
        self._static_end = time.monotonic() + self.spin_static.value()
        self.btn_static.setEnabled(False)

    def _finish_static(self):
        self._static_end = None
        self.btn_static.setEnabled(True)
        with self.imu.lock:
            samples, units = self.imu.samples, self.imu.units
            self.imu.samples = None
        try:
            s = core.imu_stats(samples)
        except ValueError as e:
            self.lbl_static.setText(checks_html([('bad', str(e))]))
            return
        core.write_bias_yaml(self.bias_path, units, s)
        b = s['bias']
        self.lbl_static.setText(
            checks_html(s['checks'])
            + f'<br><span style="color:#888">{s["n"]} 筆；bias = ({b[0]:+.5f}, {b[1]:+.5f}, {b[2]:+.5f}) rad/s；'
              f'已存到 {self.bias_path}</span>')
        self.win.log('gui', f'[校正] IMU 靜止量測完成，bias z={b[2]:+.5f} rad/s，傾斜 {s["tilt_deg"]:.1f}°，'
                            f'|g|={s["g"]:.3f} → {self.bias_path}')

    def toggle_rotate(self, on):
        if on:
            if self.imu.hz() <= 0:
                QMessageBox.warning(self, 'IMU', '沒有收到 /sensors/imu/raw，請先啟動「底盤 VESC」。')
                self.btn_rotate.setChecked(False)
                return
            with self.imu.lock:
                self.imu.peak = [0.0, 0.0]
            self.btn_rotate.setText('結束轉向測試')
            return
        self.btn_rotate.setText('開始轉向測試')
        with self.imu.lock:
            peak, self.imu.peak = self.imu.peak, None
        if peak is None:
            return
        lo, hi = peak
        if max(hi, -lo) < 0.3:
            r = ('warn', f'轉動太小（峰值 {max(hi, -lo):.2f} rad/s），請轉快一點再測')
        elif hi > -lo:
            r = ('ok', f'逆時針時 z 為正（最大 {hi:+.2f} rad/s）：IMU 的 z 軸朝上，方向正確')
        else:
            r = ('bad', f'逆時針時 z 為負（最小 {lo:+.2f} rad/s）：IMU 可能倒裝，base_link→imu 要轉 180°（roll = π）')
        self.lbl_rotate.setText(checks_html([r]))
        self.win.log('gui', f'[校正] 轉向測試：{r[1]}')

    def start_corrector(self):
        if not os.path.exists(self.bias_path):
            QMessageBox.warning(self, 'IMU', '還沒有 imu_bias.yaml，請先做「靜止量測」。')
            return
        if self.win.pm.is_running('imu'):
            if not self.win._ask('① 的 IMU relay 正在執行，它也發布 /imu/data_fixed。\n要先停止 IMU relay 嗎？'):
                return
            self.win.pm.stop('imu')
        self.win.start_ros('imu_corr', ['ros2', 'run', 'car_calibration', 'imu_bias_corrector'])

    # ------------------------------------------------------------------ ERPM
    def toggle_erpm(self, on):
        if on:
            if not self.ros.vesc_state()[0]:
                QMessageBox.warning(self, 'VESC', 'VESC 離線（沒有 /sensors/core），請先啟動「底盤 VESC」。')
                self.btn_erpm.setChecked(False)
                return
            self.vesc.rec.start()
            self.btn_erpm.setText('結束記錄（停穩後再按）')
            self.btn_erpm.setStyleSheet('background:#b9770e;color:white;font-weight:bold;')
            self.spin_dist.setEnabled(False)
            self.cmb_dir.setEnabled(False)
            return
        self.btn_erpm.setText('開始記錄')
        self.btn_erpm.setStyleSheet('')
        self.spin_dist.setEnabled(True)
        self.cmb_dir.setEnabled(True)
        result = self.vesc.rec.stop()
        try:
            run, warns = core.make_run(result, self.spin_dist.value(), self.cmb_dir.currentData())
        except ValueError as e:
            QMessageBox.warning(self, '這次不記錄', str(e))
            return
        core.append_run(self.runs_path, run)
        self.win.log('gui', f'[校正] ERPM {self.cmb_dir.currentText()} {run["distance_m"]} m：'
                            f'∫ERPM dt={run["erpm_integral"]}，|gain|={run["gain_abs"]}')
        for w in warns:
            self.win.log('gui', f'[校正] ⚠ {w}')
            QMessageBox.warning(self, '注意', w)
        self._load_runs()

    def _load_runs(self):
        self.runs = core.read_runs(self.runs_path)
        self.table.setRowCount(len(self.runs))
        for i, r in enumerate(self.runs):
            vals = [r.get('time', ''), '前進' if r.get('direction') == 'forward' else '後退',
                    r.get('distance_m', ''), r.get('gain_abs', ''), r.get('tacho_counts', '')]
            for j, val in enumerate(vals):
                self.table.setItem(i, j, QTableWidgetItem(val))
        if not self.runs:
            self.summary = None
            self.lbl_runs.setText('<span style="color:#888">還沒有記錄</span>')
            return
        self.summary = s = core.summarize_runs(self.runs)
        lines = []
        for d, st in s['by_dir'].items():
            lines.append(f'{"前進" if d == "forward" else "後退"} {st["n"]} 次，平均 {st["mean"]:.1f}（std {st["std"]:.1f}）')
        html = '<br>'.join(lines + ([checks_html(s['checks'])] if s['checks'] else []))
        if s['gain'] and s['forward_sign']:
            html += (f'<br><b>建議 gain = {s["gain"]:.1f}，前進時 ERPM 為{"正" if s["forward_sign"] > 0 else "負"}</b>'
                     f'（odom 參數用 {-s["forward_sign"] * s["gain"]:.1f}）')
        self.lbl_runs.setText(html)

    def delete_runs(self):
        rows = sorted({i.row() for i in self.table.selectedIndexes()}, reverse=True)
        if not rows or not self.win._ask(f'刪除選取的 {len(rows)} 筆記錄？'):
            return
        for r in rows:
            del self.runs[r]
        core.write_runs(self.runs_path, self.runs)
        self._load_runs()

    def clear_runs(self):
        if not self.runs or not self.win._ask(f'清空全部 {len(self.runs)} 筆輪速記錄？（會先備份）'):
            return
        self._backup(self.runs_path)
        core.write_runs(self.runs_path, [])
        self._load_runs()

    # ------------------------------------------------------------------ 雷達
    def _refresh_tf_label(self):
        try:
            with open(self.launch_path) as f:
                x, y, z, yaw, pitch, roll = core.read_static_tf(f.read(), 'laser')
            self.lbl_tf_now.setText(f'目前 robot.launch.py：x={x:.3f} y={y:.3f} z={z:.3f} m，'
                                    f'yaw={yaw:+.4f} rad（{math.degrees(yaw):+.2f}°）')
        except (OSError, ValueError) as e:
            self.lbl_tf_now.setText(f'讀不到 robot.launch.py 的雷達 TF：{e}')

    def start_wall(self):
        if self.ros.scan_hz() <= 0:
            QMessageBox.warning(self, '雷達', '沒有收到 /scan，請先啟動「雷達 + TF」。')
            return
        with self.scan.lock:
            self.scan.fov = self.spin_fov.value()
            self.scan.misses = 0
            self.scan.results = []
        self.btn_wall.setEnabled(False)

    def _stop_wall_collect(self):
        with self.scan.lock:
            self.scan.results = None
        self.btn_wall.setEnabled(True)

    def _finish_wall(self, res):
        self._stop_wall_collect()
        yaws = [r[0] for r in res]
        dists = [r[1] for r in res]
        yaw, ystd, dist = statistics.fmean(yaws), statistics.pstdev(yaws), statistics.fmean(dists)
        tape = self.spin_tape.value() if self.spin_tape.value() > 0 else None
        rec = {'yaw_deg': yaw, 'yaw_std_deg': ystd, 'dist_m': dist, 'tape_m': tape,
               'laser_x_m': None if tape is None else tape - dist,
               'frames': len(res), 'fov_deg': self.spin_fov.value()}
        try:
            row = core.append_wall(self.wall_path, rec)
            rec['time'] = row['time']
            saved = True
        except OSError as e:
            rec['time'] = time.strftime('%Y-%m-%d %H:%M:%S')
            saved = False
            self.win.log('gui', f'[校正] ⚠ 對牆量測存檔失敗：{e}')
        self.wall_result = rec
        self._show_wall(rec, saved=saved)
        self.win.log('gui', f'[校正] 對牆量測 yaw={yaw:+.2f}°±{ystd:.2f}，距離 {dist:.3f} m'
                            + ('' if rec['laser_x_m'] is None else f'，雷達 x={rec["laser_x_m"]:.3f} m')
                            + (f'（已存到 {self.wall_path}）' if saved else ''))

    def _load_wall(self):
        try:
            rec = core.latest_wall(self.wall_path)
        except OSError:
            rec = None
        self.wall_result = rec
        if rec is None:
            self.lbl_wall.setText('<span style="color:#888">還沒有對牆量測紀錄</span>')
        else:
            self._show_wall(rec, loaded=True)

    def _show_wall(self, rec, saved=True, loaded=False):
        yaw, ystd, dist = rec['yaw_deg'], rec['yaw_std_deg'], rec['dist_m']
        head = (f'最新紀錄 {rec["time"]}（從 wall_runs.csv 載入，「套用」會用這筆）' if loaded
                else f'{rec["time"]} 量測完成' + ('，已存檔（「套用」會用這筆）' if saved else '，⚠ 存檔失敗'))
        checks = [('ok' if saved or loaded else 'bad', head),
                  ('ok' if ystd < 0.5 else 'warn', f'wall yaw = {yaw:+.2f}°（std {ystd:.2f}°）'
                   f' → TF yaw {math.radians(yaw):+.4f} rad')]
        checks.append(('ok', f'雷達到牆垂直距離 {dist:.3f} m'))
        if ystd >= 0.5:
            checks.append(('warn', '每幀差異大：牆不平、太遠或車子在動'))
        if rec.get('laser_x_m') is not None:
            checks.append(('ok', f'捲尺 {rec["tape_m"]:.3f} m − 雷達 {dist:.3f} m → 雷達 x = {rec["laser_x_m"]:.3f} m'))
        if abs(yaw) > 5:
            checks.append(('warn', '偏超過 5°：先確認車身真的垂直於牆'))
        elif abs(yaw) < 1:
            checks.append(('ok', '偏差 < 1°：雷達裝得很正，不套用也可以'))
        self.lbl_wall.setText(checks_html(checks))

    # ------------------------------------------------------------------ 套用
    def _backup(self, path):
        if not os.path.exists(path):
            return None
        rel = os.path.relpath(path, self.root)
        dst = os.path.join(self.root, 'backup', rel + time.strftime('.%Y%m%d_%H%M%S'))
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        shutil.copy2(path, dst)
        return dst

    def apply(self):
        changes, skipped = [], []

        # 雷達 TF：用 wall_runs.csv 最新一筆（剛量完的就是最新一筆）
        try:
            latest = core.latest_wall(self.wall_path)
        except OSError:
            latest = None
        if latest is not None:
            self.wall_result = latest
        if self.wall_result is not None:
            w = self.wall_result
            try:
                with open(self.launch_path) as f:
                    old = f.read()
                vals = core.read_static_tf(old, 'laser')
                vals[3] = math.radians(w['yaw_deg'])
                if w.get('laser_x_m') is not None:
                    vals[0] = w['laser_x_m']
                changes.append((f'雷達 TF (base_link→laser)，用 {w["time"]} 的量測', self.launch_path, old,
                                core.patch_static_tf(old, 'laser', vals)))
            except (OSError, ValueError) as e:
                skipped.append(f'雷達 TF：{e}')
        else:
            skipped.append('雷達 TF：還沒做對牆量測')

        # ERPM
        s = getattr(self, 'summary', None)
        bad = [t for l, t in (s['checks'] if s else []) if l == 'bad']
        if s and s['gain'] and s['forward_sign'] and not bad:
            try:
                with open(self.bridge_path) as f:
                    old = f.read()
                changes.append(('drive_to_vesc_bridge 速度換算', self.bridge_path, old,
                                core.patch_bridge(old, s['gain'], s['forward_sign'])))
            except (OSError, ValueError) as e:
                skipped.append(f'drive_to_vesc_bridge：{e}')
            old = None
            if os.path.exists(self.odom_path):
                with open(self.odom_path) as f:
                    old = f.read()
            changes.append(('vesc_to_odom 參數檔', self.odom_path, old,
                            core.odom_yaml_text(s['gain'], s['forward_sign'])))
        elif bad:
            skipped.append('輪速計：' + '；'.join(bad))
        else:
            skipped.append('輪速計：還沒有足夠的記錄（至少要有前進記錄）')

        changes = [c for c in changes if c[2] != c[3]]
        if not changes:
            QMessageBox.information(self, '套用', '沒有需要寫入的變更。\n\n' + '\n'.join(skipped))
            return
        if skipped:
            self.win.log('gui', '[校正] 這次不套用：' + '；'.join(skipped))
        dlg = ApplyDialog(self, changes)
        if dlg.exec_() != QDialog.Accepted:
            return
        done = []
        for (title, path, old, new), ok in zip(changes, dlg.selected()):
            if not ok:
                continue
            bak = self._backup(path)
            with open(path, 'w') as f:
                f.write(new)
            done.append(title)
            self.win.log('gui', f'[校正] 已寫入 {title}：{path}' + (f'（備份 {bak}）' if bak else ''))
        self._refresh_tf_label()
        if done:
            QMessageBox.information(
                self, '完成', '已寫入：\n  ' + '\n  '.join(done)
                + '\n\n雷達 TF：重新啟動「雷達 + TF」後生效。\n'
                  'drive_to_vesc_bridge：下次啟動自走時生效。')
