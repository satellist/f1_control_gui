import math

import pytest

from car_overtake.steering import SteeringEstimator
from car_overtake.inputs_node import extrapolate


def test_cmd_history_and_clip():
    s = SteeringEstimator(max_angle=0.42)
    assert s.cmd_at(1.0) == 0.0                 # 沒有指令前是 0
    s.command(1.00, 0.2)
    s.command(1.05, 1.0)                        # 超過上限要限幅
    assert s.cmd_at(1.02) == 0.2
    assert s.cmd_at(1.05) == pytest.approx(0.42)
    s.command(1.04, -0.3)                       # 時間倒退的舊訊息不收
    assert s.cmd_at(1.06) == pytest.approx(0.42)


def test_delay_buffer_and_phase():
    s = SteeringEstimator()
    s.command(0.00, 0.1)
    s.command(0.05, 0.3)
    assert s.delay_buffer(0.065) == pytest.approx([0.3, 0.1])   # 新到舊：t-10ms, t-20ms
    assert s.phase_ticks(0.05) == 0
    assert s.phase_ticks(0.075) == 2
    assert s.phase_ticks(0.5) == 4                               # 最多 4


def test_first_order_lag_converges_with_dead_time():
    s = SteeringEstimator(tau=0.05, dead_time=0.02)
    s.command(0.0, 0.0)
    s.measured(0.0)
    s.command(0.1, 0.4)
    assert s.measured(0.115) == pytest.approx(0.0, abs=1e-9)     # 死區時間內還沒動
    a1 = s.measured(0.17)                                        # 動了 50 ms ≈ 一個 tau
    assert 0.4 * 0.55 < a1 < 0.4 * 0.75
    assert s.measured(0.6) == pytest.approx(0.4, abs=1e-3)


def test_history_trim_keeps_last_value():
    s = SteeringEstimator(history_s=0.1)
    for i in range(100):
        s.command(i * 0.05, 0.01 * i)
    assert len(s.t) < 10
    assert s.cmd_at(4.96) == pytest.approx(0.42 if 0.99 > 0.42 else 0.99)


def test_extrapolate():
    x, y = extrapolate(1.0, 2.0, math.pi / 2, 2.0, 0.05)
    assert (x, y) == pytest.approx((1.0, 2.1))
