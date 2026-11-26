"""全域重定位：拿一幀雷達去跟整張地圖比對，找出車子在地圖上的位置 (x, y, yaw)。

不依賴 ROS，可單獨測試。方法（correlative scan matching，粗到細）：
  1. 地圖牆壁做距離轉換 → likelihood field：離牆越近分數越高 exp(-d²/2σ²)
  2. 粗搜：0.1 m 格子 × 每 2° 一個角度，把雷達點平移疊加到整張地圖（numpy 一次算一整個角度）
  3. 取前幾名不同位置的候選，在 0.05 m 地圖上細搜（±0.15 m、±3°，再細到 1 cm、0.2°）
  4. 分數 = 雷達點平均 likelihood（0~1）；第一名跟第二名（不同位置）分數接近 = 有歧義

座標：跟 map yaml / Cartographer map frame 相同（右手系，yaw 從 +x 逆時針）。
"""
import math
import os
from dataclasses import dataclass

import numpy as np

OCC_MAX = 100     # pgm 灰階 < 這個值 = 牆（Cartographer 存的牆是 0）
FREE_MIN = 250    # pgm 灰階 >= 這個值 = 可走（存的是 254）


@dataclass
class Candidate:
    x: float
    y: float
    yaw: float
    score: float          # 0~1，雷達點平均落在牆上的程度

    def as_tuple(self):
        return self.x, self.y, self.yaw


# ====================================================================== 地圖
class GridMap:
    """grid[row, col]：row 0 = y 最小（跟 pgm 上下相反），世界座標 = origin + (col, row) * res。"""

    def __init__(self, img_top_down, resolution, origin_x, origin_y):
        self.img = np.flipud(np.asarray(img_top_down, dtype=np.uint8))
        self.res = float(resolution)
        self.ox = float(origin_x)
        self.oy = float(origin_y)
        self.h, self.w = self.img.shape
        self.occ = self.img < OCC_MAX
        self.free = self.img >= FREE_MIN

    @classmethod
    def from_yaml(cls, yaml_path):
        res, ox, oy, image = 0.05, 0.0, 0.0, None
        with open(yaml_path) as f:
            for line in f:
                k, _, val = line.partition(':')
                k, val = k.strip(), val.strip()
                if k == 'resolution':
                    res = float(val)
                elif k == 'origin':
                    o = [float(v) for v in val.strip('[]').split(',')]
                    ox, oy = o[0], o[1]
                elif k == 'image':
                    image = val.strip('"\'')
        if not image:
            image = os.path.splitext(os.path.basename(yaml_path))[0] + '.pgm'
        if not os.path.isabs(image):
            image = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), image)
        return cls(read_pgm(image), res, ox, oy)

    @classmethod
    def from_occupancy_grid(cls, msg):
        from car_gui.map_io import grid_to_image
        o = msg.info.origin.position
        return cls(grid_to_image(msg), msg.info.resolution, o.x, o.y)


def read_pgm(path):
    """讀 P5 / P2 pgm → uint8 影像（上方 = y 最大）。"""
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


def distance_to_walls(occ, res):
    """每一格到最近牆壁的距離（公尺）。"""
    if not occ.any():
        return np.full(occ.shape, 1e3, dtype=np.float32)
    try:
        from scipy.ndimage import distance_transform_edt
        return (distance_transform_edt(~occ) * res).astype(np.float32)
    except Exception:  # noqa: BLE001  沒有 scipy：用 8 鄰域 chamfer 近似
        d = np.where(occ, 0.0, 1e9).astype(np.float32)
        s2 = math.sqrt(2.0)
        for _ in range(2):
            # 兩次掃描 (forward / backward)
            for r in range(d.shape[0]):
                if r > 0:
                    d[r] = np.minimum(d[r], d[r - 1] + 1)
                    d[r, 1:] = np.minimum(d[r, 1:], d[r - 1, :-1] + s2)
                    d[r, :-1] = np.minimum(d[r, :-1], d[r - 1, 1:] + s2)
                for c in range(1, d.shape[1]):
                    d[r, c] = min(d[r, c], d[r, c - 1] + 1)
            for r in range(d.shape[0] - 1, -1, -1):
                if r < d.shape[0] - 1:
                    d[r] = np.minimum(d[r], d[r + 1] + 1)
                    d[r, 1:] = np.minimum(d[r, 1:], d[r + 1, :-1] + s2)
                    d[r, :-1] = np.minimum(d[r, :-1], d[r + 1, 1:] + s2)
                for c in range(d.shape[1] - 2, -1, -1):
                    d[r, c] = min(d[r, c], d[r, c + 1] + 1)
        return d * res


# ====================================================================== 雷達
def scan_to_points(ranges, angle_min, angle_increment, laser_pose=(0.0, 0.0, 0.0),
                   min_range=0.1, max_range=8.0, max_points=360):
    """LaserScan → base_link 座標的 Nx2 點（均勻抽樣到最多 max_points 點）。"""
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + np.arange(len(r)) * angle_increment
    ok = np.isfinite(r) & (r > min_range) & (r < max_range)
    r, a = r[ok], a[ok]
    if len(r) > max_points:
        idx = np.linspace(0, len(r) - 1, max_points).astype(int)
        r, a = r[idx], a[idx]
    lx, ly, lyaw = laser_pose
    px, py = r * np.cos(a), r * np.sin(a)
    c, s = math.cos(lyaw), math.sin(lyaw)
    return np.stack([lx + c * px - s * py, ly + s * px + c * py], axis=1)


# ====================================================================== 搜尋
class Relocalizer:
    def __init__(self, grid: GridMap, coarse_res=0.10, sigma_coarse=0.15, sigma_fine=0.06,
                 robot_clearance=0.10):
        self.g = grid
        self.sigma_fine = sigma_fine
        dist = distance_to_walls(grid.occ, grid.res)
        self.lik_fine = np.exp(-0.5 * (dist / sigma_fine) ** 2).astype(np.float32)

        # 粗地圖：每 f×f 格合併（牆用 max，可走用 any）
        f = max(1, int(round(coarse_res / grid.res)))
        self.f = f
        self.cres = grid.res * f
        hc, wc = grid.h // f, grid.w // f
        occ_c = grid.occ[:hc * f, :wc * f].reshape(hc, f, wc, f).any(axis=(1, 3))
        dist_c = distance_to_walls(occ_c, self.cres)
        self.lik_coarse = np.exp(-0.5 * (dist_c / sigma_coarse) ** 2).astype(np.float32)
        # 候選位置：可走、離牆夠遠（車子不會在牆裡）
        free_c = grid.free[:hc * f, :wc * f].reshape(hc, f, wc, f).any(axis=(1, 3))
        self.cand_mask = free_c & (dist_c >= robot_clearance)
        self.hc, self.wc = hc, wc

    # ---- 細分數：一批位姿，各自的平均 likelihood ----
    def _score_poses(self, pts, xs, ys, yaws):
        c, s = np.cos(yaws)[:, None], np.sin(yaws)[:, None]
        wx = xs[:, None] + c * pts[None, :, 0] - s * pts[None, :, 1]
        wy = ys[:, None] + s * pts[None, :, 0] + c * pts[None, :, 1]
        col = np.floor((wx - self.g.ox) / self.g.res).astype(np.int64)
        row = np.floor((wy - self.g.oy) / self.g.res).astype(np.int64)
        inside = (col >= 0) & (col < self.g.w) & (row >= 0) & (row < self.g.h)
        v = np.zeros(col.shape, dtype=np.float32)
        v[inside] = self.lik_fine[row[inside], col[inside]]
        return v.mean(axis=1)

    def score(self, pts, pose):
        x, y, yaw = pose
        return float(self._score_poses(pts, np.array([x]), np.array([y]), np.array([yaw]))[0])

    def _refine(self, pts, x, y, yaw, span_xy, step_xy, span_a, step_a):
        dxy = np.arange(-span_xy, span_xy + 1e-9, step_xy)
        da = np.arange(-span_a, span_a + 1e-9, step_a)
        X, Y, A = np.meshgrid(x + dxy, y + dxy, yaw + da, indexing='ij')
        X, Y, A = X.ravel(), Y.ravel(), A.ravel()
        best = None
        chunk = max(1, 400000 // max(len(pts), 1))
        for i in range(0, len(X), chunk):
            sc = self._score_poses(pts, X[i:i + chunk], Y[i:i + chunk], A[i:i + chunk])
            j = int(np.argmax(sc))
            if best is None or sc[j] > best[3]:
                best = (X[i + j], Y[i + j], A[i + j], float(sc[j]))
        return best

    def search(self, pts, angle_step_deg=2.0, per_angle=4, n_refine=10,
               min_sep_xy=0.6, min_sep_deg=25.0, progress=None):
        """回傳依分數排序的 Candidate list（彼此位置 / 角度不同）。"""
        pts = np.asarray(pts, dtype=np.float64)
        if len(pts) < 20:
            raise ValueError(f'雷達點太少（{len(pts)} 點），無法比對')
        hc, wc, cres = self.hc, self.wc, self.cres
        pad = int(math.ceil(np.max(np.hypot(pts[:, 0], pts[:, 1])) / cres)) + 2
        lik = np.zeros((hc + 2 * pad, wc + 2 * pad), dtype=np.float32)
        lik[pad:pad + hc, pad:pad + wc] = self.lik_coarse
        cand_idx = np.flatnonzero(self.cand_mask)
        if len(cand_idx) == 0:
            raise ValueError('地圖上找不到可走的區域')

        # ---- 粗搜 ----
        angles = np.deg2rad(np.arange(0.0, 360.0, angle_step_deg))
        pool = []   # (score, row, col, yaw)
        acc = np.empty((hc, wc), dtype=np.float32)
        for k, th in enumerate(angles):
            c, s = math.cos(th), math.sin(th)
            dx = np.rint((c * pts[:, 0] - s * pts[:, 1]) / cres).astype(np.int64)
            dy = np.rint((s * pts[:, 0] + c * pts[:, 1]) / cres).astype(np.int64)
            offs, counts = np.unique(np.stack([dy, dx], axis=1), axis=0, return_counts=True)
            acc.fill(0.0)
            for (oy, ox), n in zip(offs, counts):
                sl = lik[pad + oy:pad + oy + hc, pad + ox:pad + ox + wc]
                if n == 1:
                    acc += sl
                else:
                    acc += n * sl
            sc = acc.ravel()[cand_idx]
            m = min(per_angle, len(sc))
            top = np.argpartition(-sc, m - 1)[:m]
            for t in top:
                r, cc = divmod(int(cand_idx[t]), wc)
                pool.append((float(sc[t]) / len(pts), r, cc, th))
            if progress is not None and k % 15 == 0:
                progress(0.7 * k / len(angles))
        pool.sort(key=lambda p: -p[0])

        # ---- 挑出彼此不同的候選，再細搜 ----
        seeds = []
        for sc, r, cc, th in pool:
            x = self.g.ox + (cc + 0.5) * cres
            y = self.g.oy + (r + 0.5) * cres
            if all(not _close((x, y, th), s_, min_sep_xy, min_sep_deg) for s_ in seeds):
                seeds.append((x, y, th))
            if len(seeds) >= n_refine:
                break

        refined = []
        for i, (x, y, th) in enumerate(seeds):
            x, y, th, _ = self._refine(pts, x, y, th, 0.15, 0.025, math.radians(3.0), math.radians(0.5))
            x, y, th, sc = self._refine(pts, x, y, th, 0.025, 0.01, math.radians(0.5), math.radians(0.2))
            refined.append(Candidate(float(x), float(y), _wrap(th), sc))
            if progress is not None:
                progress(0.7 + 0.3 * (i + 1) / len(seeds))
        refined.sort(key=lambda c: -c.score)

        out = []
        for c in refined:
            if all(not _close(c.as_tuple(), o.as_tuple(), min_sep_xy, min_sep_deg) for o in out):
                out.append(c)
        return out


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _close(p, q, sep_xy, sep_deg):
    return (math.hypot(p[0] - q[0], p[1] - q[1]) < sep_xy
            and abs(_wrap(p[2] - q[2])) < math.radians(sep_deg))


def assess(cands, good=0.55, ambiguous_ratio=0.9):
    """回傳 (等級, 說明)。等級：'ok' / 'ambiguous' / 'bad'。"""
    if not cands:
        return 'bad', '找不到任何候選位置'
    best = cands[0]
    if best.score < good:
        return 'bad', f'最佳分數 {best.score:.2f} 太低（< {good}），雷達看到的跟地圖不像'
    if len(cands) > 1 and cands[1].score >= ambiguous_ratio * best.score:
        o = cands[1]
        return 'ambiguous', (f'第二名 ({o.x:.2f}, {o.y:.2f}, {math.degrees(o.yaw):.0f}°) 分數 {o.score:.2f}，'
                             f'跟第一名 {best.score:.2f} 很接近，賽道可能有長得很像的地方')
    second = cands[1].score if len(cands) > 1 else 0.0
    return 'ok', f'分數 {best.score:.2f}（第二名 {second:.2f}）'
