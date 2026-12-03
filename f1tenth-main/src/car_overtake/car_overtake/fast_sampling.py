"""候選路徑取樣加速（取代 f1tenth_overtaking_core.sampling.sample_candidate_xy）。

原版瓶頸：ReferenceCurve.sample(s) 對「每一個」取樣點都用 brentq（xtol 1e-13）解弧長 -> 樣條參數 u，
每一步求根又做一次 16 點高斯積分。一條 2 m 的候選 101 個點約 40 ms，五條候選每次都重算同一條中心線，
在 Jetson 上 path_generation 一輪要 ~185 ms，超過 100 ms 期限 -> 決策幾乎都是 no_timely_plan / STOP。

做法：啟動時沿弧長每 ds（預設 5 mm）精確解一次 u（用原版 u_at_s，只做一次），
查詢時用線性內插取得 u，再用樣條「精確」求位置與切線（splev，向量化）。
u(s) 很平滑，5 mm 間距的內插誤差 << 1 µm（test_fast_sampling.py 驗證）。
"""
import math

import numpy as np
from scipy.interpolate import BSpline


class FastCurve:
    def __init__(self, curve, ds=0.005):
        self.curve = curve
        self.L = curve.L
        n = max(16, int(math.ceil(self.L / ds)))
        self.s_grid = np.linspace(0.0, self.L, n + 1)
        if curve.closed:
            u = np.array([curve.u_at_s(s) for s in self.s_grid[:-1]])
            u = np.unwrap(u, period=1.0)          # u 在接縫處從 ~1 跳回 ~0，展開成遞增
            if np.any(np.diff(u) <= 0):
                raise ValueError('u(s) 不是單調遞增，無法建表')
            self.u_grid = np.r_[u, u[0] + 1.0]
        else:
            self.u_grid = np.array([curve.u_at_s(s) for s in self.s_grid])

    def u_of(self, s):
        s = np.asarray(s, float)
        if self.curve.closed:
            u = np.interp(np.mod(s, self.L), self.s_grid, self.u_grid)
            return np.mod(u, 1.0)
        if np.any((s < 0) | (s > self.L)):
            raise ValueError('outside_reference')
        return np.interp(s, self.s_grid, self.u_grid)

    def sample(self, s):
        """跟 ReferenceCurve.sample 一樣回傳 (xy, tangent, psi, kappa)。"""
        u = self.u_of(np.atleast_1d(s))
        c = self.curve
        xy, first, second = c.evaluate(u), c.evaluate(u, 1), c.evaluate(u, 2)
        norm = np.linalg.norm(first, axis=1)
        if np.any(norm < 1e-9):
            raise ValueError('degenerate spline derivative')
        tangent = first / norm[:, None]
        psi = np.arctan2(tangent[:, 1], tangent[:, 0])
        kappa = (first[:, 0] * second[:, 1] - first[:, 1] * second[:, 0]) / norm ** 3
        return xy, tangent, psi, kappa


_CACHE = {}


def fast_curve(geometry):
    key = id(geometry.curve)
    fc = _CACHE.get(key)
    if fc is None or fc.curve is not geometry.curve:
        fc = FastCurve(geometry.curve)
        _CACHE.clear()          # 換地圖時丟掉舊的
        _CACHE[key] = fc
    return fc


def sample_candidate_xy(geometry, path, length_m, step_m=.02):
    """與原版介面、輸出相同；只把中心線取樣換成查表版本。"""
    if not np.isfinite([length_m, step_m]).all() or min(length_m, step_m) <= 0:
        raise ValueError('invalid candidate sampling settings')
    spec = path.get('spline')
    if spec is not None:
        spline = BSpline(spec['knots'], spec['coefficients'], spec['degree'], extrapolate=False)
        origin = float(spec.get('source_s_origin', path.get('reference_s_origin', math.nan)))
        if not math.isfinite(origin) or spline.t[spline.k] > 0 or spline.t[-spline.k - 1] < length_m:
            raise ValueError('invalid candidate spline domain')
        distance = np.linspace(0., length_m, max(2, math.ceil(length_m / step_m)) + 1)
        xy, tangent, _, _ = fast_curve(geometry).sample(origin + distance)
        normal = np.column_stack((-tangent[:, 1], tangent[:, 0]))
        points = xy + spline(distance)[:, None] * normal
    else:
        points = np.array([[p['x'], p['y']] for p in path.get('points', [])], dtype=float)
    if points.ndim != 2 or points.shape[1] != 2 or len(points) < 3 or not np.isfinite(points).all():
        raise ValueError('candidate requires at least three finite XY points')
    return points
