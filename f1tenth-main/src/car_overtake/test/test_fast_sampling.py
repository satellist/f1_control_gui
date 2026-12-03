"""查表版取樣 vs 原版：用實際建好的地圖資產比對（沒有資產就跳過）。"""
import glob
import json
import os
import time
from pathlib import Path

import numpy as np
import pytest

BUNDLES = sorted(glob.glob(os.path.expanduser(
    '~/Desktop/20261126_car /map/overtake_maps/*/v*/bundle.json')))
pytestmark = pytest.mark.skipif(not BUNDLES, reason='沒有建好的超車地圖資產')


@pytest.fixture(scope='module')
def assets():
    from f1tenth_overtaking_core.geometry import load_geometry
    from f1tenth_overtaking_core.overtaking.footprint_lookup import FootprintLookup
    from f1tenth_overtaking_core.overtaking.millimetre_domain import MillimetreDomain
    from f1tenth_overtaking_core.overtaking.session import SessionConfig
    b = Path(BUNDLES[-1]).parent
    man = json.loads((b / 'bundle.json').read_text())
    cfg = SessionConfig(**json.loads((b / 'planning.json').read_text()))
    geo = load_geometry(b / 'geometry', b / man['map_yaml'], inspect=True)
    dom = MillimetreDomain.load(b / 'domain', geo, expected_margin=cfg.safety_margin_m)
    return geo, dom, cfg, FootprintLookup(geo, cfg, b / 'footprint_lookup.npz')


def test_curve_matches_original(assets):
    from car_overtake.fast_sampling import FastCurve
    geo = assets[0]
    fc = FastCurve(geo.curve)
    s = np.random.default_rng(0).uniform(-1.0, 2.0 * geo.curve.L, 400)   # 含負值與超過一圈
    xy0, t0, _, k0 = geo.curve.sample(s)
    xy1, t1, _, k1 = fc.sample(s)
    assert np.abs(xy0 - xy1).max() < 1e-6          # < 1 µm
    assert np.abs(t0 - t1).max() < 1e-5


def test_candidates_match_and_faster(assets):
    from f1tenth_overtaking_core.overtaking.mm_bspline_repair import BudgetedDomainGenerator
    from f1tenth_overtaking_core.overtaking.session import make_plan
    from f1tenth_overtaking_core.sampling import sample_candidate_xy as slow
    from car_overtake.fast_sampling import fast_curve, sample_candidate_xy as fast
    geo, dom, cfg, lk = assets
    a = time.perf_counter()
    fast_curve(geo)                       # 建表（節點啟動時做一次），不算進每次取樣的時間
    print(f'\n建表 {time.perf_counter() - a:.2f} s')
    gen = BudgetedDomainGenerator(dom, budget_s=0.04, repair_candidates=(1, 2, 4, 5), lateral_inset_m=0.12)
    t_slow = t_fast = 0.0
    n = 0
    for s0 in np.linspace(0, geo.curve.L, 12, endpoint=False):
        r = geo.reference(s0)
        f = geo.to_frenet(np.array(r['xy']), yaw=r['psi'])
        ego = dict(valid=True, pose=[*r['xy'], r['psi']], speed_mps=1.0, control_step=0, sim_time_s=0.,
                   frenet=dict(valid=True, s_wrapped=f['s_wrapped'], d=f['d'], e_psi=f['e_psi'],
                               jacobian=f['jacobian']))
        plan = make_plan(geo, ego, cfg, 'x', generator=gen, footprint_lookup=lk)
        for p in plan['paths']:
            if not (p['sampled_valid'] and p.get('footprint_sampled_valid')):
                continue
            a = time.perf_counter(); ref = slow(geo, p, cfg.lookahead_m); t_slow += time.perf_counter() - a
            a = time.perf_counter(); new = fast(geo, p, cfg.lookahead_m); t_fast += time.perf_counter() - a
            assert ref.shape == new.shape
            assert np.abs(ref - new).max() < 1e-6
            n += 1
    assert n > 5
    print(f'\n{n} 條候選：原版 {t_slow / n * 1000:.1f} ms/條，查表 {t_fast / n * 1000:.2f} ms/條')
    assert t_fast < t_slow / 5
