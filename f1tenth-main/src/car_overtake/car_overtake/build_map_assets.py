"""build_overtake_map：把 Cartographer 存的地圖（.yaml + .pgm）和中心線 CSV 做成超車系統的地圖資產。

    ros2 run car_overtake build_overtake_map --map-yaml ~/…/map_20261105_1722.yaml \\
        --centerline ~/…/map_20261105_1722_centerline.csv [--out-root ~/…/map/overtake_maps] [--speed 1.0]

做的事：
  1. 清理地圖：超車系統要求「一圈封閉的可行駛區域 + 中間剛好一個島」。Cartographer 的地圖常有雜點，
     - 賽道內小於 --min-island-px 的障礙斑點 -> 視為雜訊，改成可行駛
     - 沒有連到賽道主環的零碎空地 -> 改成障礙
     - 四周補一圈障礙，賽道不會碰到圖片邊緣
     大的障礙（>= --min-island-px）不會被填掉，會直接報錯讓你檢查。
  2. 萃取幾何（f1tenth_overtaking_core.geometry.build_map）：中心線會從地圖重新萃取，
     你的 CSV 只用前兩點決定起點（s=0）和行駛方向。
  3. 產生資產（overtaking_ros2.prepare_map_assets），輸出到 <out-root>/<map-id>/v<N>/，
     並把 bundle 的 SHA-256 寫到 <out-root>/<map-id>/v<N>.sha256（GUI 和 launch 會自動讀）。

一定要在要跑的那台 Jetson 上建：資產裡的指紋是逐位元比對浮點數，換電腦 / 換 numpy 版本就載不進去。
"""
import argparse
import json
import math
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

import numpy as np
from scipy import ndimage as nd
import yaml

FREE, UNKNOWN, OCC = 254, 205, 0


# ------------------------------------------------------------------ PGM
def read_pgm(path):
    data = Path(path).read_bytes()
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
    if magic != b'P5' or maxval > 255:
        raise ValueError(f'只支援 8-bit P5 pgm（{path}）')
    return np.frombuffer(data, np.uint8, count=w * h, offset=i + 1).reshape(h, w).copy()


def write_pgm(path, img):
    h, w = img.shape
    Path(path).write_bytes(b'P5\n%d %d\n255\n' % (w, h) + np.ascontiguousarray(img, np.uint8).tobytes())


# ------------------------------------------------------------------ 清理
def clean_map(img, resolution, origin, anchor_xy, min_island_px=20, pad=2):
    """回傳 (乾淨的影像, 新原點, 報告 dict)。影像第 0 列是地圖最上方（y 最大）。"""
    h, w = img.shape
    free = img >= 250
    col = int((anchor_xy[0] - origin[0]) / resolution)
    row = h - 1 - int((anchor_xy[1] - origin[1]) / resolution)
    if not (0 <= row < h and 0 <= col < w):
        raise ValueError('中心線起點不在地圖範圍內（地圖和中心線是同一張嗎？）')
    lab, n = nd.label(free)          # 4 連通
    ring_id = lab[row, col]
    if ring_id == 0:
        # 起點剛好落在非可行駛像素：找最近的可行駛像素
        dist, (rr, cc) = nd.distance_transform_edt(~free, return_indices=True)
        if dist[row, col] > 3:
            raise ValueError('中心線起點離可行駛區域太遠（地圖和中心線是同一張嗎？）')
        ring_id = lab[rr[row, col], cc[row, col]]
    ring = lab == ring_id
    dropped_free = int(free.sum() - ring.sum())

    # 賽道內的障礙斑點
    lab2, n2 = nd.label(~ring)
    edge = set(np.unique(np.r_[lab2[0], lab2[-1], lab2[:, 0], lab2[:, -1]]))
    islands = sorted(((int((lab2 == i).sum()), i) for i in range(1, n2 + 1) if i not in edge), reverse=True)
    if not islands:
        raise ValueError('找不到賽道內圈（地圖不是一圈封閉的賽道？或是內圈有缺口連到外面）')
    filled = []
    for size, i in islands[1:]:          # 最大的是內圈，保留
        if size >= min_island_px:
            yx = np.argwhere(lab2 == i).mean(axis=0)
            x = origin[0] + (yx[1] + 0.5) * resolution
            y = origin[1] + (h - 1 - yx[0] + 0.5) * resolution
            raise ValueError(f'賽道裡有一塊 {size} px（{size * resolution ** 2:.3f} m²）的障礙，位置約 ({x:.2f}, {y:.2f})。'
                             f'如果是雜訊，加大 --min-island-px；如果是真的障礙物，超車系統目前不支援。')
        ring |= lab2 == i
        filled.append(size)

    out = np.full((h + 2 * pad, w + 2 * pad), OCC, np.uint8)
    out[pad:pad + h, pad:pad + w] = np.where(ring, FREE, OCC)
    new_origin = [origin[0] - pad * resolution, origin[1] - pad * resolution, origin[2] if len(origin) > 2 else 0.0]
    report = dict(island_px=islands[0][0], filled_specks_px=filled, dropped_free_px=dropped_free,
                  free_components=int(n), padded_px=pad)
    return out, new_origin, report


# ------------------------------------------------------------------ 中心線
def read_centerline(path, reverse=False):
    pts = []
    for line in Path(path).read_text().splitlines():
        parts = line.replace(';', ',').split(',')
        try:
            pts.append((float(parts[0]), float(parts[1])))
        except (ValueError, IndexError):
            continue        # 標題列 / 空行
    if len(pts) < 3:
        raise ValueError(f'中心線點數太少：{path}')
    return pts[::-1] if reverse else pts


def run(cmd, cwd=None):
    print('$ ' + ' '.join(str(c) for c in cmd), flush=True)
    r = subprocess.run([str(c) for c in cmd], cwd=cwd, capture_output=True, text=True)
    if r.returncode != 0:
        sys.stdout.write(r.stdout[-3000:])
        sys.stderr.write(r.stderr[-3000:])
        raise RuntimeError(f'指令失敗（exit {r.returncode}）')
    return r.stdout


def next_bundle_id(map_dir):
    nums = [int(m.group(1)) for p in Path(map_dir).glob('v*') if (m := re.fullmatch(r'v(\d+)', p.name))]
    return f'v{max(nums, default=0) + 1}'


def main(argv=None):
    ap = argparse.ArgumentParser(description='Cartographer 地圖 + 中心線 -> 超車地圖資產')
    ap.add_argument('--map-yaml', type=Path, required=True)
    ap.add_argument('--centerline', type=Path, required=True, help='x,y CSV（前兩點決定起點和方向）')
    ap.add_argument('--map-id', help='預設用地圖檔名')
    ap.add_argument('--out-root', type=Path, help='預設 <地圖資料夾>/overtake_maps')
    ap.add_argument('--reverse', action='store_true', help='反方向行駛')
    ap.add_argument('--step', type=float, choices=(0.001, 0.005), default=0.005,
                    help='安全域網格；0.005 在 Jetson 上 10 Hz 算得完（0.001 常常來不及）')
    ap.add_argument('--speed', type=float, default=1.0, help='規劃速度 m/s')
    ap.add_argument('--pp-lookahead', type=float, default=0.5, help='Pure Pursuit 前視距離 m')
    ap.add_argument('--lookahead', type=float, default=2.0, help='規劃長度 m')
    ap.add_argument('--safety-margin', type=float, default=0.185, help='路徑中心到牆的最小距離 m')
    ap.add_argument('--wheelbase', type=float, default=0.33)
    ap.add_argument('--max-steering', type=float, default=0.42, help='跟 drive_to_vesc_bridge 一致')
    ap.add_argument('--min-island-px', type=int, default=20)
    ap.add_argument('--keep-work', action='store_true')
    a = ap.parse_args(argv)

    meta = yaml.safe_load(a.map_yaml.read_text())
    map_id = a.map_id or re.sub(r'[^A-Za-z0-9_]', '_', a.map_yaml.stem)
    out_root = (a.out_root or a.map_yaml.parent / 'overtake_maps').expanduser().resolve()
    pts = read_centerline(a.centerline, a.reverse)

    work = Path(tempfile.mkdtemp(prefix='overtake_map_'))
    try:
        # 1. 清理
        img = read_pgm(a.map_yaml.parent / meta['image'])
        clean, origin, rep = clean_map(img, float(meta['resolution']), meta['origin'], pts[0], a.min_island_px)
        print(f'[1/3] 清理地圖：內圈 {rep["island_px"]} px，填掉雜點 {rep["filled_specks_px"]}，'
              f'移除零碎空地 {rep["dropped_free_px"]} px', flush=True)
        src = work / 'src'
        src.mkdir()
        write_pgm(src / f'{map_id}.pgm', clean)
        (src / f'{map_id}.yaml').write_text(yaml.safe_dump(dict(
            image=f'{map_id}.pgm', mode='trinary', resolution=float(meta['resolution']), origin=origin,
            negate=0, occupied_thresh=0.65, free_thresh=0.25), sort_keys=False))
        # 錨點：起點 + 往前約 0.25 m 的點（CSV 相鄰點常常只差 1~2 cm，直接用來算方向誤差很大）
        nxt = next((q for q in pts[1:] if math.dist(q, pts[0]) >= 0.25), pts[1])
        np.savetxt(src / 'anchor.csv', np.array([pts[0], nxt]), delimiter=',', fmt='%.9f')

        # 2. 幾何
        print('[2/3] 萃取賽道幾何…', flush=True)
        # 直接執行 build_map.main，但跳過預覽圖（overlay.png 不影響資產；系統的 matplotlib 3.5 和
        # numpy 2.x 不相容，畫圖會讓整個流程失敗）
        runner = ('import sys; import f1tenth_overtaking_core.geometry.build_map as b; '
                  'b.render_overlay = lambda *a, **k: None; sys.argv = ["build_map"] + sys.argv[1:]; b.main()')
        run([sys.executable, '-c', runner,
             '--map-yaml', src / f'{map_id}.yaml', '--anchor-csv', src / 'anchor.csv', '--anchor-index', 0,
             '--map-id', map_id, '--output-root', work / 'geo',
             '--centerline-method', 'equidistant_periodic_v1', '--centering-smoothing-m', 0.3])
        geos = [p for p in (work / 'geo' / map_id).iterdir() if p.is_dir()]
        if len(geos) != 1:
            raise RuntimeError(f'找不到萃取結果：{geos}')
        geo = geos[0]
        valid = json.loads((geo / 'validity.json').read_text()) if (geo / 'validity.json').exists() else {}

        # 3. 資產
        planning = dict(
            speed_mps=a.speed, pp_lookahead_m=a.pp_lookahead, control_dt_s=0.1, timeout_s=300.0, laps=1,
            plan_period_s=0.1, lookahead_m=a.lookahead, safety_margin_m=a.safety_margin, sample_step_m=0.25,
            max_slope=1.0, max_curvature_inv_m=math.tan(a.max_steering) / a.wheelbase,
            endpoint_tolerance_m=0.0, max_refinements=2, max_iterations=150,
            max_start_position_error_m=0.0001, max_start_heading_error_rad=1e-05,
            max_lateral_error_m=0.25, max_heading_error_rad=0.5, max_control_steps=0, query_mode='exact',
            generation_mode='direct_only', validation_step_m=None, footprint_check_enabled=True,
            footprint_length_m=0.51, footprint_width_m=0.27, footprint_clearance_m=0.05, footprint_step_m=0.01)
        (src / 'planning.json').write_text(json.dumps(planning, indent=2) + '\n')
        bundle_id = next_bundle_id(out_root / map_id)
        target = out_root / map_id / bundle_id
        print(f'[3/3] 產生資產到 {target}（安全域網格 {a.step * 1000:.0f} mm）…', flush=True)
        out = run([sys.executable, '-m', 'overtaking_ros2.prepare_map_assets', '--geometry', geo,
                   '--map-yaml', src / f'{map_id}.yaml', '--config', src / 'planning.json',
                   '--map-id', map_id, '--output', target, '--step', a.step])
        sha = out.strip().split()[-1]
        (out_root / map_id / f'{bundle_id}.sha256').write_text(sha + '\n')
        length = json.loads((geo / 'manifest.json').read_text()).get('length_m') if (geo / 'manifest.json').exists() else None
        print('\n完成！')
        print(f'  資產：{target}')
        print(f'  SHA-256：{sha}')
        if length:
            print(f'  賽道長度：{length:.2f} m')
        if valid:
            print(f'  驗證：{ {k: v for k, v in valid.items() if isinstance(v, (bool, int, float, str))} }')
        print(f'  啟動：ros2 launch car_overtake overtake.launch.py maps_root:={out_root} '
              f'map_id:={map_id} bundle_id:={bundle_id} manifest_sha256:={sha}')
        print('  （GUI「⑨ 超車」按「重新整理」就會出現在清單裡）')
        print('\n注意：超車系統的 s/d 用的是它自己從地圖萃取的中心線，不是你的 CSV。')
        return 0
    finally:
        if a.keep_work:
            print(f'中間檔：{work}')
        else:
            shutil.rmtree(work, ignore_errors=True)


if __name__ == '__main__':
    sys.exit(main())
