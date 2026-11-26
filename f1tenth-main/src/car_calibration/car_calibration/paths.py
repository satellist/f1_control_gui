"""校正結果的存放位置。

預設：<工作區上一層>/calibration，也就是 ~/Desktop/20261119_car/calibration
（跟 localization.launch.py 找 map/ 資料夾的方式一樣，資料夾改名後重新 build 會自動跟著變）
可用環境變數 CAR_CALIB_DIR 覆蓋。
"""
import os


def calib_dir():
    env = os.environ.get('CAR_CALIB_DIR')
    if env:
        path = os.path.expanduser(env)
    else:
        try:
            from ament_index_python.packages import get_package_share_directory
            share = get_package_share_directory('car_calibration')
            ws_dir = os.path.abspath(os.path.join(share, '..', '..', '..', '..'))
            path = os.path.join(os.path.dirname(ws_dir), 'calibration')
        except Exception:
            path = os.path.expanduser('~/car_calibration')
    os.makedirs(path, exist_ok=True)
    return path
