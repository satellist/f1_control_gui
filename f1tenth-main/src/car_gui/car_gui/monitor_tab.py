"""「⑦ 監控」分頁：即時硬體監控（每 0.2 秒更新，含 60 秒走勢圖）。

- Jetson：CPU（總和 + 每核）、GPU、RAM、溫度、功耗、風扇（讀 /proc、/sys，不需要 ROS）
- VESC 底盤：電壓、電流、功率、duty、ERPM / 車速、溫度、故障碼、里程
- 指令：/commands/servo/position、/commands/motor/speed（誰在送、送多少）
- 雷達：頻率、有效點數、最近障礙物、正前方距離
- IMU：頻率、加速度、角速度

ROS 訊息在 ROS 執行緒進來，只寫進有 lock 的 Collector；畫面由 QTimer 在 Qt 執行緒更新。
分頁沒顯示時照樣記錄走勢圖資料，但不更新文字、不重畫。
"""
import collections
import math
import os
import re
import threading
import time

from PyQt5.QtCore import QPointF, Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QPainter, QPainterPath, QPen
from PyQt5.QtWidgets import (
    QGridLayout, QGroupBox, QHBoxLayout, QLabel, QProgressBar, QSizePolicy, QVBoxLayout, QWidget,
)
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64

G = 9.80665
HISTORY_SEC = 60.0
TICK_MS = 200
OK, WARN, BAD, GRAY = '#1e8449', '#b9770e', '#c0392b', '#888'

FAULTS = {0: '無', 1: '過電壓', 2: '欠電壓', 3: 'DRV 驅動晶片錯誤', 4: '過電流',
          5: 'MOSFET 過熱', 6: '馬達過熱'}


# ====================================================================== 小元件
class Sparkline(QWidget):
    """簡單走勢圖：保留最近 HISTORY_SEC 秒的值，自動縮放 Y 軸。"""

    def __init__(self, title, unit, color, fmt='{:.1f}', fixed_range=None, height=70):
        super().__init__()
        self.title, self.unit, self.color, self.fmt = title, unit, QColor(color), fmt
        self.fixed_range = fixed_range
        self.data = collections.deque(maxlen=int(HISTORY_SEC * 1000 / TICK_MS))
        self.setMinimumHeight(height)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)

    def push(self, v):
        self.data.append(v)

    def paintEvent(self, _ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(self.rect(), QColor('#1e1e1e'))
        vals = [v for v in self.data if v is not None]
        last = self.data[-1] if self.data else None
        p.setFont(QFont('Sans', 9))
        p.setPen(QColor('#bbb'))
        p.drawText(6, 14, self.title)
        txt = '—' if last is None else self.fmt.format(last) + ' ' + self.unit
        p.setPen(self.color)
        f = QFont('Sans', 11)
        f.setBold(True)
        p.setFont(f)
        p.drawText(self.rect().adjusted(0, 2, -6, 0), Qt.AlignRight | Qt.AlignTop, txt)
        if not vals:
            return
        if self.fixed_range:
            lo, hi = self.fixed_range
        else:
            lo, hi = min(vals), max(vals)
            pad = max((hi - lo) * 0.1, 1e-3 if hi == lo == 0 else abs(hi) * 0.05)
            lo, hi = lo - pad, hi + pad
        top, bot = 20, h - 4
        n = self.data.maxlen

        def y_of(v):
            return bot - (min(max(v, lo), hi) - lo) / (hi - lo) * (bot - top)

        if lo < 0 < hi:  # 零線
            p.setPen(QPen(QColor('#444'), 1, Qt.DashLine))
            p.drawLine(0, int(y_of(0)), w, int(y_of(0)))
        p.setFont(QFont('Sans', 7))
        p.setPen(QColor('#777'))
        p.drawText(4, top + 9, self.fmt.format(hi))
        p.drawText(4, bot - 1, self.fmt.format(lo))
        path, pen_down = QPainterPath(), False
        offset = n - len(self.data)
        for i, v in enumerate(self.data):
            if v is None:
                pen_down = False
                continue
            pt = QPointF((offset + i) / (n - 1) * (w - 1), y_of(v))
            if pen_down:
                path.lineTo(pt)
            else:
                path.moveTo(pt)
                pen_down = True
        p.setPen(QPen(self.color, 1.6))
        p.drawPath(path)


def bar(fmt='%p%'):
    b = QProgressBar()
    b.setRange(0, 100)
    b.setFormat(fmt)
    b.setTextVisible(True)
    b.setFixedHeight(18)
    b.setFont(QFont('Sans', 8))
    return b


def set_bar(b, pct, warn=70, bad=90, text=None):
    pct = max(0.0, min(100.0, pct))
    b.setValue(int(round(pct)))
    if text is not None:
        b.setFormat(text)
    c = OK if pct < warn else (WARN if pct < bad else BAD)
    b.setStyleSheet(f'QProgressBar{{border:1px solid #555;border-radius:3px;text-align:center;}}'
                    f'QProgressBar::chunk{{background:{c};}}')


def colored(text, color, bold=False):
    return f'<span style="color:{color};{"font-weight:bold;" if bold else ""}">{text}</span>'


def level(v, warn, bad, higher_is_worse=True):
    if v is None:
        return GRAY
    if not higher_is_worse:
        v, warn, bad = -v, -warn, -bad
    return OK if v < warn else (WARN if v < bad else BAD)


# ====================================================================== 系統資訊（/proc、/sys）
def _read(path, cast=str):
    try:
        with open(path) as f:
            return cast(f.read().strip())
    except (OSError, ValueError):
        return None


class SysReader:
    GPU_LOAD = '/sys/devices/platform/bus@0/17000000.gpu/load'

    def __init__(self):
        self._prev_cpu = None
        self.zones = {}
        for d in sorted(os.listdir('/sys/class/thermal')) if os.path.isdir('/sys/class/thermal') else []:
            if d.startswith('thermal_zone'):
                t = _read(f'/sys/class/thermal/{d}/type')
                if t:
                    self.zones[t.replace('-thermal', '')] = f'/sys/class/thermal/{d}/temp'
        self.hwmon = {}
        for d in os.listdir('/sys/class/hwmon') if os.path.isdir('/sys/class/hwmon') else []:
            name = _read(f'/sys/class/hwmon/{d}/name')
            if name:
                self.hwmon[name] = f'/sys/class/hwmon/{d}'
        self.gpu_freq = None
        base = '/sys/devices/platform/bus@0/17000000.gpu/devfreq'
        if os.path.isdir(base):
            for d in os.listdir(base):
                self.gpu_freq = f'{base}/{d}/cur_freq'
        self.ncpu = len([c for c in os.listdir('/sys/devices/system/cpu') if re.fullmatch(r'cpu\d+', c)])

    def cpu(self):
        """回傳 (總使用率 %, [每核 %])。"""
        rows = {}
        try:
            with open('/proc/stat') as f:
                for line in f:
                    if line.startswith('cpu'):
                        parts = line.split()
                        vals = [int(x) for x in parts[1:9]]
                        idle = vals[3] + vals[4]
                        rows[parts[0]] = (sum(vals), idle)
        except OSError:
            return None, []
        prev, self._prev_cpu = self._prev_cpu, rows
        if prev is None:
            return None, []

        def pct(k):
            if k not in rows or k not in prev:
                return None   # 核心被關掉（offline）
            dt, di = rows[k][0] - prev[k][0], rows[k][1] - prev[k][1]
            return 100.0 * (dt - di) / dt if dt > 0 else 0.0
        return pct('cpu'), [pct(f'cpu{i}') for i in range(self.ncpu)]

    def cpu_freq_mhz(self):
        fs = [_read(f'/sys/devices/system/cpu/cpu{i}/cpufreq/scaling_cur_freq', int) for i in range(self.ncpu)]
        fs = [f for f in fs if f]
        return max(fs) / 1000.0 if fs else None

    def gpu(self):
        load = _read(self.GPU_LOAD, int)   # 0~1000
        freq = _read(self.gpu_freq, int) if self.gpu_freq else None
        return (None if load is None else load / 10.0), (None if freq is None else freq / 1e6)

    @staticmethod
    def mem():
        info = {}
        try:
            with open('/proc/meminfo') as f:
                for line in f:
                    k, v = line.split(':', 1)
                    info[k] = int(v.split()[0])   # kB
        except (OSError, ValueError):
            return None
        total, avail = info.get('MemTotal', 0), info.get('MemAvailable', 0)
        st, sf = info.get('SwapTotal', 0), info.get('SwapFree', 0)
        return (total - avail) / 1048576, total / 1048576, (st - sf) / 1048576, st / 1048576

    def temps(self):
        return {k: (None if (v := _read(p, int)) is None else v / 1000.0) for k, p in self.zones.items()}

    def power(self):
        """INA3221 各電源軌：[(名稱, V, A, W)]。"""
        d = self.hwmon.get('ina3221')
        out = []
        if not d:
            return out
        for i in range(1, 4):
            label = _read(f'{d}/in{i}_label')
            mv, ma = _read(f'{d}/in{i}_input', int), _read(f'{d}/curr{i}_input', int)
            if label and mv is not None and ma is not None:
                out.append((label, mv / 1000.0, ma / 1000.0, mv * ma / 1e6))
        return out

    def fan(self):
        pwm = _read(self.hwmon['pwmfan'] + '/pwm1', int) if 'pwmfan' in self.hwmon else None
        rpm = _read(self.hwmon['pwm_tach'] + '/rpm', int) if 'pwm_tach' in self.hwmon else None
        return (None if pwm is None else pwm / 255 * 100), rpm

    @staticmethod
    def disk(path='/'):
        try:
            s = os.statvfs(path)
        except OSError:
            return None
        total = s.f_blocks * s.f_frsize / 1e9
        free = s.f_bavail * s.f_frsize / 1e9
        return total - free, total

    @staticmethod
    def uptime():
        v = _read('/proc/uptime')
        return float(v.split()[0]) if v else None


# ====================================================================== ROS 收集器
class Rate:
    def __init__(self):
        self.times = collections.deque(maxlen=400)

    def tick(self, t):
        self.times.append(t)

    def hz(self, now):
        ts = [t for t in self.times if now - t < 2.0]
        if len(ts) < 2:
            return 0.0
        return (len(ts) - 1) / max(ts[-1] - ts[0], 1e-3)

    def age(self, now):
        return now - self.times[-1] if self.times else None


class Collector:
    def __init__(self):
        self.lock = threading.Lock()
        self.vesc, self.vesc_rate = None, Rate()
        self.imu, self.imu_rate = None, Rate()
        self.scan, self.scan_rate = None, Rate()
        self.servo, self.servo_rate = None, Rate()
        self.speed, self.speed_rate = None, Rate()
        self.tacho0 = None

    def on_vesc(self, msg):
        with self.lock:
            self.vesc = msg.state
            if self.tacho0 is None:
                self.tacho0 = msg.state.displacement
            self.vesc_rate.tick(time.monotonic())

    def on_imu(self, msg):
        a, w = msg.linear_acceleration, msg.angular_velocity
        with self.lock:
            self.imu = (a.x, a.y, a.z, w.x, w.y, w.z)
            self.imu_rate.tick(time.monotonic())

    def on_scan(self, msg):
        # 在 ROS 執行緒先算好統計，不保留整包 ranges
        n_ok, best, front = 0, (math.inf, 0.0), []
        a = msg.angle_min
        for r in msg.ranges:
            if msg.range_min < r < msg.range_max and math.isfinite(r):
                n_ok += 1
                if r < best[0]:
                    best = (r, a)
                if abs(a) < math.radians(5):
                    front.append(r)
            a += msg.angle_increment
        front.sort()
        with self.lock:
            self.scan = {'n': len(msg.ranges), 'ok': n_ok,
                         'min': best[0] if n_ok else None, 'min_deg': math.degrees(best[1]),
                         'front': front[len(front) // 2] if front else None,
                         'fov': math.degrees(msg.angle_max - msg.angle_min), 'frame': msg.header.frame_id}
            self.scan_rate.tick(time.monotonic())

    def on_servo(self, msg):
        with self.lock:
            self.servo = msg.data
            self.servo_rate.tick(time.monotonic())

    def on_speed(self, msg):
        with self.lock:
            self.speed = msg.data
            self.speed_rate.tick(time.monotonic())


def read_bridge_gain(ws):
    """從 drive_to_vesc_bridge.py 讀 speed_to_erpm_gain，用來把 ERPM 換成 m/s。"""
    path = os.path.join(ws, 'src', 'car_control', 'car_control', 'drive_to_vesc_bridge.py')
    try:
        with open(path) as f:
            m = re.search(r'self\.speed_to_erpm_gain\s*=\s*([-+0-9.eE]+)', f.read())
        return abs(float(m.group(1))) if m else None
    except (OSError, ValueError):
        return None


# ====================================================================== 分頁
class MonitorTab(QWidget):
    def __init__(self, win, ws):
        super().__init__()
        self.win, self.ros = win, win.ros
        self.sys = SysReader()
        self.col = Collector()
        self.erpm_gain = read_bridge_gain(ws)

        self.ros.add_listener('vesc', self.col.on_vesc)
        self.ros.add_listener('imu', self.col.on_imu)
        self.ros.add_listener('scan', self.col.on_scan)
        node = self.ros.node
        node.create_subscription(Float64, '/commands/servo/position', self.col.on_servo, 10)
        node.create_subscription(Float64, '/commands/motor/speed', self.col.on_speed, 10)

        self._build()
        self._n = 0
        self.timer = QTimer(self, timeout=self._tick, interval=TICK_MS)
        self.timer.start()

    # ------------------------------------------------------------------ UI
    def _label(self):
        lb = QLabel('—')
        lb.setTextFormat(Qt.RichText)
        lb.setTextInteractionFlags(Qt.TextSelectableByMouse)
        return lb

    def _grid(self, group, rows):
        """rows: [(標題, 屬性名)]，建 2 欄 label 網格。"""
        g = QGridLayout()
        g.setHorizontalSpacing(10)
        g.setVerticalSpacing(3)
        for i, (title, attr) in enumerate(rows):
            lb = self._label()
            setattr(self, attr, lb)
            g.addWidget(QLabel(title), i // 2, (i % 2) * 2)
            g.addWidget(lb, i // 2, (i % 2) * 2 + 1)
        g.setColumnStretch(1, 1)
        g.setColumnStretch(3, 1)
        group.layout().addLayout(g)

    def _build(self):
        v = QVBoxLayout(self)
        mono = QFont('Monospace', 10)

        # ---- Jetson ----
        g = QGroupBox('Jetson 系統')
        QVBoxLayout(g)
        row = QHBoxLayout()
        row.addWidget(QLabel('CPU'))
        self.bar_cpu = bar()
        row.addWidget(self.bar_cpu, 1)
        row.addWidget(QLabel('GPU'))
        self.bar_gpu = bar()
        row.addWidget(self.bar_gpu, 1)
        g.layout().addLayout(row)
        cores = QGridLayout()
        cores.setHorizontalSpacing(6)
        cores.setVerticalSpacing(2)
        self.bar_cores = []
        for i in range(self.sys.ncpu):
            b = bar(f'{i}: %p%')
            b.setFixedHeight(14)
            b.setFont(QFont('Sans', 7))
            self.bar_cores.append(b)
            cores.addWidget(b, i // 4, i % 4)
        g.layout().addLayout(cores)
        row = QHBoxLayout()
        row.addWidget(QLabel('RAM'))
        self.bar_ram = bar()
        row.addWidget(self.bar_ram, 1)
        row.addWidget(QLabel('磁碟'))
        self.bar_disk = bar()
        row.addWidget(self.bar_disk, 1)
        g.layout().addLayout(row)
        self._grid(g, [('CPU 頻率', 'lb_cpu_f'), ('GPU 頻率', 'lb_gpu_f'),
                       ('溫度', 'lb_temps'), ('風扇', 'lb_fan'),
                       ('功耗', 'lb_power'), ('開機時間', 'lb_uptime')])
        self.lb_temps.setWordWrap(True)
        self.lb_power.setWordWrap(True)
        v.addWidget(g)

        # ---- VESC ----
        g = QGroupBox('底盤 VESC（/sensors/core）')
        QVBoxLayout(g)
        self.lb_vesc_head = self._label()
        g.layout().addWidget(self.lb_vesc_head)
        self._grid(g, [('電池電壓', 'lb_volt'), ('估計每顆', 'lb_cell'),
                       ('馬達電流', 'lb_imotor'), ('輸入電流', 'lb_iin'),
                       ('輸入功率', 'lb_pwr'), ('Duty', 'lb_duty'),
                       ('ERPM', 'lb_erpm'), ('車速', 'lb_speed'),
                       ('MOSFET 溫度', 'lb_tfet'), ('馬達溫度', 'lb_tmot'),
                       ('故障碼', 'lb_fault'), ('里程（本次開啟）', 'lb_tacho'),
                       ('已用電量', 'lb_ah'), ('已用能量', 'lb_wh')])
        v.addWidget(g)

        # ---- 指令 ----
        g = QGroupBox('馬達 / 轉向指令（GUI、搖桿、自走送出的）')
        QVBoxLayout(g)
        self._grid(g, [('轉向 servo', 'lb_cmd_servo'), ('馬達 ERPM', 'lb_cmd_speed')])
        self.lb_cmd_pubs = self._label()
        self.lb_cmd_pubs.setWordWrap(True)
        g.layout().addWidget(self.lb_cmd_pubs)
        v.addWidget(g)

        # ---- 雷達 / IMU ----
        g = QGroupBox('雷達（/scan）與 IMU（/sensors/imu/raw）')
        QVBoxLayout(g)
        self._grid(g, [('雷達', 'lb_scan_hz'), ('有效點數', 'lb_scan_pts'),
                       ('最近障礙物', 'lb_scan_min'), ('正前方 ±5°', 'lb_scan_front'),
                       ('IMU', 'lb_imu_hz'), ('|a|', 'lb_imu_g'),
                       ('加速度 xyz', 'lb_imu_a'), ('角速度 xyz', 'lb_imu_w')])
        for lb in (self.lb_imu_a, self.lb_imu_w):
            lb.setFont(mono)
        v.addWidget(g)

        # ---- 走勢圖 ----
        g = QGroupBox(f'走勢圖（最近 {HISTORY_SEC:.0f} 秒）')
        gl = QGridLayout(g)
        gl.setSpacing(4)
        self.sp_volt = Sparkline('電池電壓', 'V', '#f1c40f', '{:.2f}')
        self.sp_curr = Sparkline('馬達電流', 'A', '#e74c3c', '{:.1f}')
        self.sp_erpm = Sparkline('ERPM', '', '#3498db', '{:.0f}')
        self.sp_gyro = Sparkline('IMU 角速度 z', 'rad/s', '#9b59b6', '{:.2f}')
        self.sp_cpu = Sparkline('CPU', '%', '#2ecc71', '{:.0f}', fixed_range=(0, 100))
        self.sp_temp = Sparkline('CPU 溫度', '°C', '#e67e22', '{:.1f}')
        self.sp_scan = Sparkline('雷達頻率', 'Hz', '#1abc9c', '{:.1f}')
        self.sp_power = Sparkline('Jetson 功耗', 'W', '#ecf0f1', '{:.1f}')
        for i, sp in enumerate((self.sp_volt, self.sp_curr, self.sp_erpm, self.sp_gyro,
                                self.sp_cpu, self.sp_temp, self.sp_scan, self.sp_power)):
            gl.addWidget(sp, i // 2, i % 2)
        v.addWidget(g)
        v.addStretch(1)

    # ------------------------------------------------------------------ 更新
    def _tick(self):
        self._n += 1
        now = time.monotonic()
        visible = self.isVisible()
        with self.col.lock:
            st, vesc_hz, vesc_age = self.col.vesc, self.col.vesc_rate.hz(now), self.col.vesc_rate.age(now)
            tacho0 = self.col.tacho0
            imu, imu_hz, imu_age = self.col.imu, self.col.imu_rate.hz(now), self.col.imu_rate.age(now)
            scan, scan_hz = self.col.scan, self.col.scan_rate.hz(now)
            servo, servo_age = self.col.servo, self.col.servo_rate.age(now)
            speed, speed_age = self.col.speed, self.col.speed_rate.age(now)
        vesc_ok = st is not None and vesc_age is not None and vesc_age < 1.0
        imu_ok = imu is not None and imu_age is not None and imu_age < 1.0

        # 走勢圖資料一直收（切回來時才看得到歷史）
        self.sp_volt.push(st.voltage_input if vesc_ok else None)
        self.sp_curr.push(st.current_motor if vesc_ok else None)
        self.sp_erpm.push(st.speed if vesc_ok else None)
        self.sp_scan.push(scan_hz)
        gz = None
        if imu_ok:
            units_vesc = math.sqrt(imu[0] ** 2 + imu[1] ** 2 + imu[2] ** 2) < 3.0
            gz = math.radians(imu[5]) if units_vesc else imu[5]
        self.sp_gyro.push(gz)

        cpu_total, cores = self.sys.cpu()
        temps = self.sys.temps()     # sysfs 讀取很便宜，5 Hz 沒問題
        power = self.sys.power()
        self.sp_cpu.push(cpu_total)
        self.sp_temp.push(temps.get('cpu'))
        vin = next((p for p in power if p[0] == 'VDD_IN'), None)
        self.sp_power.push(vin[3] if vin else None)

        if not visible:
            return
        self._update_sys(cpu_total, cores, temps, power)
        self._update_vesc(st if vesc_ok else None, vesc_hz, vesc_age, tacho0)
        self._update_cmd(servo, servo_age, speed, speed_age)
        self._update_sensors(scan, scan_hz, imu if imu_ok else None, imu_hz)
        for sp in (self.sp_volt, self.sp_curr, self.sp_erpm, self.sp_gyro,
                   self.sp_cpu, self.sp_temp, self.sp_scan, self.sp_power):
            sp.update()

    def _update_sys(self, cpu_total, cores, temps, power):
        if cpu_total is not None:
            set_bar(self.bar_cpu, cpu_total, text=f'{cpu_total:.0f}%')
        for i, (b, c) in enumerate(zip(self.bar_cores, cores)):
            if c is None:
                b.setValue(0)
                b.setFormat(f'{i}: off')
            else:
                set_bar(b, c, text=f'{i}: {c:.0f}%')
        gl, gf = self.sys.gpu()
        if gl is not None:
            set_bar(self.bar_gpu, gl, text=f'{gl:.0f}%')
        m = self.sys.mem()
        if m:
            used, total, su, stot = m
            set_bar(self.bar_ram, 100 * used / total, 80, 92,
                    f'{used:.1f} / {total:.1f} GB' + (f'（swap {su:.1f}/{stot:.1f}）' if stot else ''))
        d = self.sys.disk()
        if d:
            set_bar(self.bar_disk, 100 * d[0] / d[1], 85, 95, f'{d[0]:.0f} / {d[1]:.0f} GB')
        f = self.sys.cpu_freq_mhz()
        self.lb_cpu_f.setText('—' if f is None else f'{f:.0f} MHz')
        self.lb_gpu_f.setText('—' if gf is None else f'{gf:.0f} MHz')
        if temps:
            keys = [k for k in ('cpu', 'gpu', 'soc0', 'tj') if temps.get(k) is not None]
            self.lb_temps.setText(' '.join(
                colored(f'{k.upper()} {temps[k]:.1f}°C', level(temps[k], 70, 85)) for k in keys))
        pwm, rpm = self.sys.fan()
        self.lb_fan.setText('—' if pwm is None and rpm is None else
                            f'{pwm:.0f}%' + ('' if rpm is None else f'　{rpm} rpm'))
        if power:
            names = {'VDD_IN': '總', 'VDD_CPU_GPU_CV': 'CPU/GPU', 'VDD_SOC': 'SOC'}
            self.lb_power.setText('　'.join(f'{names.get(n, n)} {w:.1f} W' for n, _v, _a, w in power))
        up = self.sys.uptime()
        if up is not None:
            self.lb_uptime.setText(f'{int(up // 3600)}:{int(up % 3600 // 60):02d}:{int(up % 60):02d}')

    def _update_vesc(self, st, hz, age, tacho0):
        if st is None:
            msg = '離線（請到「① 硬體」啟動底盤 VESC）' if age is None else f'離線（{age:.1f} 秒沒資料）'
            self.lb_vesc_head.setText(colored('● ' + msg, BAD, True))
            for lb in (self.lb_volt, self.lb_cell, self.lb_imotor, self.lb_iin, self.lb_pwr, self.lb_duty,
                       self.lb_erpm, self.lb_speed, self.lb_tfet, self.lb_tmot, self.lb_fault,
                       self.lb_tacho, self.lb_ah, self.lb_wh):
                lb.setText(colored('—', GRAY))
            return
        self.lb_vesc_head.setText(colored(f'● 在線　{hz:.0f} Hz', OK, True))
        vin = st.voltage_input
        cells = max(1, math.ceil(vin / 4.25))
        per = vin / cells
        self.lb_volt.setText(colored(f'{vin:.2f} V', level(per, 3.6, 3.4, higher_is_worse=False), True))
        self.lb_cell.setText(colored(f'{cells}S　{per:.2f} V/顆', level(per, 3.6, 3.4, higher_is_worse=False))
                             + ('　' + colored('⚠ 該充電了', BAD, True) if per < 3.5 else ''))
        self.lb_imotor.setText(colored(f'{st.current_motor:+.2f} A', level(abs(st.current_motor), 30, 50)))
        self.lb_iin.setText(f'{st.current_input:+.2f} A')
        self.lb_pwr.setText(f'{vin * st.current_input:+.1f} W')
        self.lb_duty.setText(f'{st.duty_cycle * 100:+.1f} %')
        self.lb_erpm.setText(f'{st.speed:+.0f}')
        if self.erpm_gain:
            mps = st.speed / self.erpm_gain
            self.lb_speed.setText(f'{mps:+.2f} m/s　({mps * 3.6:+.1f} km/h)')
        else:
            self.lb_speed.setText(colored('（找不到 speed_to_erpm_gain）', GRAY))
        self.lb_tfet.setText(colored(f'{st.temp_fet:.1f} °C', level(st.temp_fet, 60, 80)))
        self.lb_tmot.setText(colored(f'{st.temp_motor:.1f} °C', level(st.temp_motor, 70, 90))
                             if st.temp_motor > -50 else colored('（沒接感測器）', GRAY))
        fc = st.fault_code
        self.lb_fault.setText(colored('無', OK) if fc == 0 else
                              colored(f'{fc} {FAULTS.get(fc, "未知")}', BAD, True))
        d = st.displacement - (tacho0 or 0)
        self.lb_tacho.setText(f'{d:+d} counts')
        self.lb_ah.setText(f'{st.charge_drawn * 1000:.0f} mAh（回充 {st.charge_regen * 1000:.0f}）')
        self.lb_wh.setText(f'{st.energy_drawn:.2f} Wh')

    def _update_cmd(self, servo, servo_age, speed, speed_age):
        def fmt(val, age, f):
            if val is None:
                return colored('沒有收到', GRAY)
            if age > 1.0:
                return colored(f'{f.format(val)}（{age:.0f} 秒前，已停止送）', GRAY)
            return colored(f.format(val), OK, True)
        self.lb_cmd_servo.setText(fmt(servo, servo_age, '{:.3f}')
                                  + (f'　（中位 {self.ros.SERVO_CENTER:.3f}）' if servo is not None else ''))
        self.lb_cmd_speed.setText(fmt(speed, speed_age, '{:+.0f}'))
        if self._n % 10 == 0:   # 查 ROS graph 比較慢，2 秒一次
            try:
                infos = self.ros.node.get_publishers_info_by_topic('/commands/motor/speed')
                pubs = sorted({i.node_name for i in infos})
            except Exception:  # noqa: BLE001
                pubs = []
            if not pubs:
                txt = colored('沒有節點在發布 /commands/motor/speed', GRAY)
            else:
                names = [('GUI' if n == self.ros.node.get_name() else n) for n in pubs]
                warn = len([n for n in pubs if n != self.ros.node.get_name()]) > 1
                txt = '發布者：' + '、'.join(names)
                if warn:
                    txt += '　' + colored('⚠ 多個程式同時送指令會互搶', WARN, True)
            self.lb_cmd_pubs.setText(txt)

    def _update_sensors(self, scan, scan_hz, imu, imu_hz):
        if scan is None or scan_hz == 0:
            self.lb_scan_hz.setText(colored('無資料', BAD, True))
            for lb in (self.lb_scan_pts, self.lb_scan_min, self.lb_scan_front):
                lb.setText(colored('—', GRAY))
        else:
            self.lb_scan_hz.setText(colored(f'{scan_hz:.1f} Hz', OK if scan_hz > 20 else WARN, True)
                                    + f'　{scan["fov"]:.0f}° ({scan["frame"]})')
            ratio = scan['ok'] / max(scan['n'], 1)
            self.lb_scan_pts.setText(colored(f'{scan["ok"]} / {scan["n"]}（{ratio * 100:.0f}%）',
                                             OK if ratio > 0.5 else WARN))
            if scan['min'] is None:
                self.lb_scan_min.setText(colored('—', GRAY))
            else:
                self.lb_scan_min.setText(colored(f'{scan["min"]:.2f} m @ {scan["min_deg"]:+.0f}°',
                                                 level(scan['min'], 0.3, 0.15, higher_is_worse=False)))
            self.lb_scan_front.setText('—' if scan['front'] is None else f'{scan["front"]:.2f} m')

        if imu is None:
            self.lb_imu_hz.setText(colored('無資料', GRAY))
            for lb in (self.lb_imu_g, self.lb_imu_a, self.lb_imu_w):
                lb.setText(colored('—', GRAY))
            return
        units_vesc = math.sqrt(imu[0] ** 2 + imu[1] ** 2 + imu[2] ** 2) < 3.0
        a = [x * G for x in imu[:3]] if units_vesc else list(imu[:3])
        w = [math.radians(x) for x in imu[3:]] if units_vesc else list(imu[3:])
        self.lb_imu_hz.setText(colored(f'{imu_hz:.0f} Hz', OK, True)
                               + ('　(原始 g, deg/s → 已換 SI)' if units_vesc else ''))
        g = math.sqrt(sum(x * x for x in a))
        self.lb_imu_g.setText(colored(f'{g:.2f} m/s²', level(abs(g - G) / G, 0.05, 0.15)))
        self.lb_imu_a.setText(' '.join(f'{x:+6.2f}' for x in a) + ' m/s²')
        self.lb_imu_w.setText(' '.join(f'{x:+6.3f}' for x in w) + ' rad/s')
