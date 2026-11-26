"""轉向中位（servo center）共用設定。

GUI「② 搖控」的「轉向中位」拉桿寫入；搖桿 joy_to_vesc.py、drive_to_vesc_bridge、GUI 搖操 / 停車指令讀取。
檔案：<calibration>/servo_trim.yaml（~/Desktop/20261119_car/calibration/servo_trim.yaml）
"""
import os

from .paths import calib_dir

DEFAULT = 0.5
LO, HI = 0.35, 0.65   # 允許範圍：超出這個範圍通常是機構問題，不該靠中位修


def trim_path():
    return os.path.join(calib_dir(), 'servo_trim.yaml')


def load_center(default=DEFAULT):
    """讀取轉向中位；檔案不存在或內容不合理時回傳 default。"""
    try:
        with open(trim_path()) as f:
            for line in f:
                if line.strip().startswith('servo_center:'):
                    v = float(line.split(':', 1)[1].split('#')[0])
                    if LO <= v <= HI:
                        return v
    except (OSError, ValueError):
        pass
    return default


def save_center(value):
    """寫入轉向中位（原子寫入，讀取端不會讀到寫一半的檔案）。回傳實際寫入的值。"""
    v = min(HI, max(LO, float(value)))
    path = trim_path()
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        f.write('# 轉向中位：servo 指令 0~1，0.5 為機構中點。由 GUI「② 搖控」的拉桿寫入\n')
        f.write(f'servo_center: {v:.3f}\n')
    os.replace(tmp, path)
    return v
