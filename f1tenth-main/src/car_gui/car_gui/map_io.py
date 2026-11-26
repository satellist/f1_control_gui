"""OccupancyGrid <-> 影像 / pgm+yaml 檔（取代 nav2 map_saver，不用另外裝）。"""
import math
import os

import numpy as np

OCC_THRESH = 0.65
FREE_THRESH = 0.25


def grid_to_image(msg):
    """OccupancyGrid -> uint8 灰階影像（上方 = y 最大，跟 map_saver 的 pgm 一樣）。"""
    w, h = msg.info.width, msg.info.height
    data = np.asarray(msg.data, dtype=np.int8).reshape(h, w)
    img = np.full((h, w), 205, dtype=np.uint8)           # unknown
    img[(data >= 0) & (data <= FREE_THRESH * 100)] = 254  # free
    img[data >= OCC_THRESH * 100] = 0                     # occupied
    return np.ascontiguousarray(np.flipud(img))


def save_map(msg, base_path):
    """存成 base_path.pgm + base_path.yaml，回傳 (yaml_path, pgm_path)。"""
    img = grid_to_image(msg)
    h, w = img.shape
    pgm_path = base_path + '.pgm'
    yaml_path = base_path + '.yaml'
    os.makedirs(os.path.dirname(os.path.abspath(base_path)), exist_ok=True)

    with open(pgm_path, 'wb') as f:
        f.write(f'P5\n# CREATOR: car_gui {msg.info.resolution:.3f} m/pix\n{w} {h}\n255\n'.encode())
        f.write(img.tobytes())

    o = msg.info.origin
    q = o.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    with open(yaml_path, 'w') as f:
        f.write(f'image: {os.path.basename(pgm_path)}\n')
        f.write('mode: trinary\n')
        f.write(f'resolution: {msg.info.resolution:.3f}\n')
        f.write(f'origin: [{o.position.x:.6f}, {o.position.y:.6f}, {yaw:.6f}]\n')
        f.write('negate: 0\n')
        f.write(f'occupied_thresh: {OCC_THRESH}\n')
        f.write(f'free_thresh: {FREE_THRESH}\n')
    return yaml_path, pgm_path


def pgm_from_yaml(yaml_path):
    """從 map yaml 的 image 欄位找出 pgm 路徑。"""
    image = None
    with open(yaml_path, 'r') as f:
        for line in f:
            if line.strip().startswith('image:'):
                image = line.split(':', 1)[1].strip().strip('"\'')
                break
    if not image:
        image = os.path.splitext(os.path.basename(yaml_path))[0] + '.pgm'
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), image)
    return image


def load_waypoints(csv_path):
    pts = []
    with open(csv_path, 'r') as f:
        for line in f:
            parts = line.strip().split(',')
            if len(parts) < 2:
                continue
            try:
                pts.append((float(parts[0]), float(parts[1])))
            except ValueError:
                continue  # header
    return pts


def pursuit_target_local_x(pts, pose, lookahead):
    """照 pure_pursuit_tf 的邏輯找目標點，回傳目標在車子座標的 x（>0 = 在前方）。"""
    import math
    if not pts or pose is None:
        return None
    x, y, yaw = pose[:3]
    d = [math.hypot(px - x, py - y) for px, py in pts]
    ni = min(range(len(pts)), key=lambda i: d[i])
    tx, ty = pts[ni]
    for off in range(len(pts)):
        i = (ni + off) % len(pts)
        if d[i] >= lookahead:
            tx, ty = pts[i]
            break
    dx, dy = tx - x, ty - y
    return math.cos(yaw) * dx + math.sin(yaw) * dy


def write_reversed(csv_path):
    """把路徑點順序反過來存成新檔，回傳新檔路徑。"""
    import os
    pts = load_waypoints(csv_path)
    base, ext = os.path.splitext(csv_path)
    out = base[:-len('_reversed')] if base.endswith('_reversed') else base + '_reversed'
    out += ext or '.csv'
    with open(out, 'w') as f:
        f.write('x,y\n')
        for x, y in reversed(pts):
            f.write(f'{x},{y}\n')
    return out
