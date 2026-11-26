"""校正計算核心（不依賴 ROS / Qt），命令列工具與 GUI「⑥ 校正」共用。"""
import csv
import math
import os
import re
import statistics
import threading
import time

G = 9.80665
DEG2RAD = math.pi / 180.0


# ====================================================================== IMU
def detect_units(ax, ay, az):
    """|a| 約 1 -> VESC 原始單位 (g, deg/s)；約 9.8 -> SI。"""
    return 'vesc' if math.sqrt(ax * ax + ay * ay + az * az) < 3.0 else 'si'


def to_si(units, a, w):
    if units == 'vesc':
        return [v * G for v in a], [v * DEG2RAD for v in w]
    return list(a), list(w)


def imu_stats(samples):
    """samples: [(ax, ay, az, wx, wy, wz), ...]（SI 單位）。

    回傳 dict：mean/std（6 軸）、g、axis、tilt_deg、bias、drift_deg_per_min、checks。
    checks = [(等級 'ok'|'warn'|'bad', 文字), ...]
    """
    if len(samples) < 10:
        raise ValueError(f'樣本太少（{len(samples)}），VESC driver 有在跑嗎？')
    cols = list(zip(*samples))
    mean = [statistics.fmean(c) for c in cols]
    std = [statistics.pstdev(c) for c in cols]
    g = math.sqrt(sum(m * m for m in mean[:3]))
    axis = max(range(3), key=lambda i: abs(mean[i]))
    tilt = math.degrees(math.atan2(math.hypot(mean[0], mean[1]), abs(mean[2])))
    bias = mean[3:6]
    drift = math.degrees(bias[2]) * 60.0

    checks = []
    if abs(g - G) / G < 0.03:
        checks.append(('ok', f'重力大小 {g:.3f} m/s²，正常'))
    elif abs(g - G) / G < 0.08:
        checks.append(('warn', f'重力大小 {g:.3f} m/s²，偏差 {100 * (g - G) / G:+.1f}%（加速度計比例誤差，2D 建圖影響不大）'))
    else:
        checks.append(('bad', f'重力大小 {g:.3f} m/s²，偏差太大，確認單位或 IMU 是否正常'))
    if axis == 2 and mean[2] > 0:
        checks.append(('ok', '重力在 +z：IMU 正放'))
    else:
        checks.append(('bad', f'重力在 {"+" if mean[axis] > 0 else "-"}{"xyz"[axis]}：IMU 不是正放，'
                              'base_link→imu 需要加旋轉'))
    if tilt < 3.0:
        checks.append(('ok', f'傾斜 {tilt:.1f}°'))
    else:
        checks.append(('warn', f'傾斜 {tilt:.1f}°：地面不平或 IMU 裝歪；確定地面水平的話，'
                               'base_link→imu 要補 roll/pitch'))
    if max(std[3:6]) > 0.05:
        checks.append(('bad', f'陀螺儀雜訊 {max(std[3:6]):.3f} rad/s 太大：量測時車子有被碰到嗎？'))
    if abs(drift) < 5.0:
        checks.append(('ok', f'z bias {bias[2]:+.5f} rad/s（不扣每分鐘漂 {drift:.1f}°）'))
    else:
        checks.append(('warn', f'z bias {bias[2]:+.5f} rad/s：不扣的話每分鐘漂 {drift:.1f}°，'
                               '請用「IMU 校正輸出」取代 IMU relay'))
    return {'mean': mean, 'std': std, 'g': g, 'axis': axis, 'tilt_deg': tilt,
            'bias': bias, 'drift_deg_per_min': drift, 'n': len(samples), 'checks': checks}


def write_bias_yaml(path, units, stats):
    m, b = stats['mean'], stats['bias']
    with open(path, 'w') as f:
        f.write(f'# {time.strftime("%Y-%m-%d %H:%M:%S")} 靜止量測 {stats["n"]} 筆\n')
        f.write(f'units: {units}   # /sensors/imu/raw 的原始單位\n')
        f.write(f'gyro_bias: [{b[0]:.6f}, {b[1]:.6f}, {b[2]:.6f}]   # rad/s\n')
        f.write(f'gravity_mean: [{m[0]:.4f}, {m[1]:.4f}, {m[2]:.4f}]   # m/s^2\n')
        f.write(f'tilt_deg: {stats["tilt_deg"]:.2f}\n')
        f.write(f'samples: {stats["n"]}\n')


# ====================================================================== LiDAR
def fit_wall(ranges, angle_min, angle_increment, range_min, range_max, fov_deg=20.0):
    """擬合正前方的牆（x = m*y + c）。回傳 (wall_yaw_deg, 垂直距離 m, 點數) 或 None。

    車身垂直於牆時，wall_yaw_deg 就是 base_link→laser static TF 的 yaw（換成弧度後填入）。
    """
    half = math.radians(fov_deg) / 2.0
    xs, ys = [], []
    for i, r in enumerate(ranges):
        a = angle_min + i * angle_increment
        if abs(a) <= half and range_min < r < range_max and math.isfinite(r):
            xs.append(r * math.cos(a))
            ys.append(r * math.sin(a))
    if len(xs) < 10:
        return None
    my, mx = statistics.fmean(ys), statistics.fmean(xs)
    syy = sum((y - my) ** 2 for y in ys)
    if syy <= 0.0:
        return None
    m = sum((y - my) * (x - mx) for x, y in zip(xs, ys)) / syy
    c = mx - m * my
    return math.degrees(math.atan(m)), c / math.sqrt(1 + m * m), len(xs)


WALL_FIELDS = ['time', 'yaw_deg', 'yaw_std_deg', 'dist_m', 'tape_m', 'laser_x_m', 'frames', 'fov_deg']


def append_wall(path, rec):
    """對牆量測一筆一列附加到 wall_runs.csv。rec: dict（數值）。"""
    new = not os.path.exists(path) or os.path.getsize(path) == 0
    row = {
        'time': rec.get('time') or time.strftime('%Y-%m-%d %H:%M:%S'),
        'yaw_deg': f'{rec["yaw_deg"]:.3f}',
        'yaw_std_deg': f'{rec["yaw_std_deg"]:.3f}',
        'dist_m': f'{rec["dist_m"]:.4f}',
        'tape_m': '' if rec.get('tape_m') is None else f'{rec["tape_m"]:.3f}',
        'laser_x_m': '' if rec.get('laser_x_m') is None else f'{rec["laser_x_m"]:.4f}',
        'frames': str(rec.get('frames', '')),
        'fov_deg': '' if rec.get('fov_deg') is None else f'{rec["fov_deg"]:.0f}',
    }
    with open(path, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=WALL_FIELDS)
        if new:
            w.writeheader()
        w.writerow(row)
    return row


def latest_wall(path):
    """讀 wall_runs.csv 最後一筆有效紀錄，回傳 dict（數值；tape_m / laser_x_m 可能為 None）或 None。"""
    if not os.path.exists(path):
        return None
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    for r in reversed(rows):
        try:
            return {
                'time': r.get('time', ''),
                'yaw_deg': float(r['yaw_deg']),
                'yaw_std_deg': float(r.get('yaw_std_deg') or 0.0),
                'dist_m': float(r['dist_m']),
                'tape_m': float(r['tape_m']) if r.get('tape_m') else None,
                'laser_x_m': float(r['laser_x_m']) if r.get('laser_x_m') else None,
                'frames': r.get('frames', ''),
                'fov_deg': r.get('fov_deg', ''),
            }
        except (KeyError, TypeError, ValueError):
            continue
    return None


# ====================================================================== ERPM
class ErpmRecorder:
    """把 /sensors/core 的 ERPM 對時間積分（thread-safe，可在 ROS callback 呼叫 add）。"""

    def __init__(self):
        self._lock = threading.Lock()
        self.recording = False
        self._reset()

    def _reset(self):
        self.integral = 0.0
        self.count = 0
        self.tacho_start = None
        self.start_erpm = None
        self.t_start = None
        self._last = None   # (t, erpm)
        self.tacho_now = None
        self.erpm_now = 0.0

    def add(self, t, erpm, tacho):
        with self._lock:
            self.tacho_now, self.erpm_now = tacho, erpm
            if self.recording:
                if self._last is not None:
                    dt = t - self._last[0]
                    if 0.0 < dt < 0.5:  # 梯形積分，略過異常間隔
                        self.integral += 0.5 * (erpm + self._last[1]) * dt
                else:
                    self.tacho_start, self.start_erpm, self.t_start = tacho, erpm, t
                self.count += 1
            self._last = (t, erpm)

    def start(self):
        with self._lock:
            self._reset()
            self.recording = True

    def live(self):
        with self._lock:
            return self.recording, self.integral, self.count, self.erpm_now

    def stop(self):
        with self._lock:
            self.recording = False
            dtacho = None if self.tacho_start is None else self.tacho_now - self.tacho_start
            dur = 0.0 if self._last is None or self.t_start is None else self._last[0] - self.t_start
            return {'integral': self.integral, 'samples': self.count, 'tacho_counts': dtacho,
                    'start_erpm': self.start_erpm or 0.0, 'end_erpm': self.erpm_now, 'duration': dur}


ERPM_FIELDS = ['time', 'direction', 'distance_m', 'erpm_integral', 'gain_abs', 'tacho_counts',
               'samples', 'duration_s']


def make_run(result, distance, direction):
    """把 ErpmRecorder.stop() 結果轉成一筆記錄（dict），並附上警告列表。"""
    warns = []
    if result['samples'] < 5:
        raise ValueError('收到的 /sensors/core 太少，VESC driver 有在跑嗎？')
    if abs(result['integral']) < 1e-6:
        raise ValueError('ERPM 積分為 0：車子沒有動？')
    if abs(result['start_erpm']) > 300 or abs(result['end_erpm']) > 300:
        warns.append('開始或結束時車子還在動（|ERPM|>300），這次可能不準，建議停穩再按')
    run = {
        'time': time.strftime('%Y-%m-%d %H:%M:%S'),
        'direction': direction,
        'distance_m': f'{distance:.3f}',
        'erpm_integral': f'{result["integral"]:.1f}',
        'gain_abs': f'{abs(result["integral"]) / distance:.1f}',
        'tacho_counts': '' if result['tacho_counts'] is None else str(result['tacho_counts']),
        'samples': str(result['samples']),
        'duration_s': f'{result["duration"]:.2f}',
    }
    return run, warns


def append_run(path, run):
    new = not os.path.exists(path) or os.path.getsize(path) == 0
    with open(path, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=ERPM_FIELDS)
        if new:
            w.writeheader()
        w.writerow({k: run.get(k, '') for k in ERPM_FIELDS})


def read_runs(path):
    if not os.path.exists(path):
        return []
    with open(path, newline='') as f:
        return [r for r in csv.DictReader(f) if r.get('gain_abs')]


def write_runs(path, runs):
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=ERPM_FIELDS)
        w.writeheader()
        for r in runs:
            w.writerow({k: r.get(k, '') for k in ERPM_FIELDS})


def summarize_runs(runs):
    """回傳 dict：gain、forward_sign（前進時 ERPM 的正負號）、各方向統計、checks。"""
    out = {'gain': None, 'forward_sign': None, 'by_dir': {}, 'checks': []}
    by = {}
    for r in runs:
        by.setdefault(r.get('direction') or 'forward', []).append(r)
    for d, rs in by.items():
        gains = [float(r['gain_abs']) for r in rs]
        signs = {1 if float(r['erpm_integral']) > 0 else -1 for r in rs}
        out['by_dir'][d] = {'n': len(rs), 'mean': statistics.fmean(gains),
                            'std': statistics.pstdev(gains) if len(gains) > 1 else 0.0,
                            'signs': signs}
    fw, bw = out['by_dir'].get('forward'), out['by_dir'].get('backward')
    if fw:
        if len(fw['signs']) > 1:
            out['checks'].append(('bad', '前進的幾次 ERPM 正負號不一致：方向選錯了嗎？請刪掉錯的那筆'))
        else:
            out['forward_sign'] = next(iter(fw['signs']))
    if bw and fw and out['forward_sign'] is not None and out['forward_sign'] in bw['signs']:
        out['checks'].append(('bad', '有後退記錄的 ERPM 正負號和前進一樣：方向選錯了嗎？'))
    all_g = [float(r['gain_abs']) for r in runs]
    if all_g:
        out['gain'] = statistics.fmean(all_g)
    for d, s in out['by_dir'].items():
        name = '前進' if d == 'forward' else '後退'
        if s['n'] < 3:
            out['checks'].append(('warn', f'{name}只有 {s["n"]} 次，建議至少 3 次'))
        if s['mean'] > 0 and s['std'] / s['mean'] > 0.03:
            out['checks'].append(('warn', f'{name}各次差異 {100 * s["std"] / s["mean"]:.1f}%（>3%），'
                                          '可能有打滑或沒開直，建議重跑'))
    if fw and bw:
        diff = abs(fw['mean'] - bw['mean']) / ((fw['mean'] + bw['mean']) / 2)
        lvl = 'ok' if diff <= 0.03 else 'warn'
        out['checks'].append((lvl, f'前進 / 後退 gain 差 {100 * diff:.1f}%'
                                   + ('' if lvl == 'ok' else '（>3%，檢查打滑、胎壓或地面）')))
    if fw is None:
        out['checks'].append(('warn', '還沒有前進記錄，無法判斷 ERPM 方向'))
    if bw is None:
        out['checks'].append(('warn', '還沒有後退記錄（建議也跑後退，確認兩個方向一致）'))
    return out


def odom_yaml_text(gain_abs, forward_sign):
    """vesc_to_odom: v = (-ERPM - offset) / gain，要讓前進速度為正。"""
    gain = -forward_sign * gain_abs
    return (
        '# 由 car_calibration 產生。vesc_to_odom 公式 v = (-ERPM - offset) / gain\n'
        f'# 前進時 ERPM 為{"正" if forward_sign > 0 else "負"}，所以 gain 取{"負" if gain < 0 else "正"}值，前進速度才會是正的\n'
        '# 用法：ros2 run vesc_ackermann vesc_to_odom_node --ros-args --params-file <這個檔> -r odom:=/vesc/odom\n'
        'vesc_to_odom_node:\n'
        '  ros__parameters:\n'
        f'    speed_to_erpm_gain: {gain:.1f}\n'
        '    speed_to_erpm_offset: 0.0\n'
        '    speed_deadband: 0.05\n'
        '    publish_tf: false\n'
        '    use_servo_cmd_to_calc_angular_velocity: false\n'
        '    odom_frame: odom\n'
        '    base_frame: base_link\n'
    )


# ====================================================================== 設定檔修改
_TF_RE = r"arguments=\[([^\]]*?)'base_link',\s*'{child}'\s*\]"


def read_static_tf(text, child):
    """讀 launch 檔裡 static_transform_publisher 的 [x, y, z, yaw, pitch, roll]。"""
    m = re.search(_TF_RE.format(child=re.escape(child)), text)
    if not m:
        raise ValueError(f'找不到 base_link→{child} 的 static TF arguments')
    vals = [v.strip().strip('\'"') for v in m.group(1).split(',') if v.strip()]
    if len(vals) != 6:
        raise ValueError(f'base_link→{child} 參數數量不是 6 個：{vals}')
    return [float(v) for v in vals]


def patch_static_tf(text, child, values):
    """把 base_link→child 的 6 個數值換成 values（x, y, z, yaw, pitch, roll）。"""
    pat = re.compile(_TF_RE.format(child=re.escape(child)))
    if len(pat.findall(text)) != 1:
        raise ValueError(f'base_link→{child} 的 static TF 不是剛好一處，無法自動修改')
    nums = ', '.join(f"'{_fmt(v)}'" for v in values)
    return pat.sub(f"arguments=[{nums}, 'base_link', '{child}']", text)


def _fmt(v):
    s = f'{v:.4f}'.rstrip('0').rstrip('.')
    return '0' if s in ('-0', '') else s


def patch_bridge(text, gain_abs, forward_sign):
    """drive_to_vesc_bridge.py：ERPM = speed_direction * speed * speed_to_erpm_gain。"""
    out, n1 = re.subn(r'(self\.speed_to_erpm_gain\s*=\s*)[-+0-9.eE]+', rf'\g<1>{gain_abs:.1f}', text)
    out, n2 = re.subn(r'(self\.speed_direction\s*=\s*)[-+0-9.eE]+', rf'\g<1>{float(forward_sign):.1f}', out)
    if n1 != 1 or n2 != 1:
        raise ValueError('drive_to_vesc_bridge.py 裡找不到唯一的 speed_to_erpm_gain / speed_direction')
    return out
