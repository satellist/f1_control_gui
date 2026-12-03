"""轉向回授估計：車上沒有轉角感測器，用「送給舵機的指令」估計實際前輪角。

overtaking_ros2 的決策需要 SteeringState（實際轉角、保持中的指令、最近兩個 10 ms 的延遲輸入、
50 ms 控制週期內的相位）。缺少就一律輸出 STOP。這裡用：

    實際轉角 = 指令 經過「死區時間 dead_time」再經過「一階延遲 tau」

dead_time、tau 是估計值，實車要用影片或轉角量測校正（README 有方法）。
"""
import bisect
import math

TICK_S = 0.01          # overtaking 預測器的模型步長
PERIOD_TICKS = 5       # 50 ms 控制週期 = 5 個模型步


class SteeringEstimator:
    def __init__(self, max_angle=0.42, tau=0.06, dead_time=0.02, history_s=1.0):
        if not (max_angle > 0 and tau > 0 and dead_time >= 0):
            raise ValueError('max_angle、tau 必須 > 0，dead_time 必須 >= 0')
        self.max_angle = max_angle
        self.tau = tau
        self.dead_time = dead_time
        self.history_s = history_s
        self.t = []          # 指令時間（秒，單調遞增）
        self.cmd = []        # 對應的前輪角指令（rad，已限幅）
        self.angle = 0.0     # 估計的實際轉角
        self.angle_t = None  # 上次更新估計的時間

    def clip(self, a):
        return max(-self.max_angle, min(self.max_angle, a))

    def command(self, t, angle):
        """收到一筆送到車上的轉向指令（/drive.steering_angle）。"""
        if not math.isfinite(angle):
            return
        if self.t and t < self.t[-1]:
            return                      # 時間倒退的舊訊息不收
        self.t.append(t)
        self.cmd.append(self.clip(angle))
        cut = bisect.bisect_left(self.t, t - self.history_s)
        if cut > 1:                     # 至少留一筆在視窗外，cmd_at() 才查得到視窗開頭的值
            del self.t[:cut - 1]
            del self.cmd[:cut - 1]

    def cmd_at(self, t):
        """時間 t 當下生效的指令（之前最後一筆；沒有就 0）。"""
        i = bisect.bisect_right(self.t, t) - 1
        return self.cmd[i] if i >= 0 else 0.0

    def last_command_time(self):
        return self.t[-1] if self.t else None

    def measured(self, t):
        """更新並回傳 t 時刻的估計轉角（一階延遲，對延遲後的指令做積分）。"""
        if self.angle_t is None:
            self.angle_t = t
            self.angle = self.cmd_at(t - self.dead_time)
            return self.angle
        dt = t - self.angle_t
        if dt <= 0:
            return self.angle
        # 以 TICK_S 分段積分，期間指令可能改變
        k = self.angle_t
        while k < t:
            step = min(TICK_S, t - k)
            target = self.cmd_at(k + step - self.dead_time)
            self.angle += (target - self.angle) * (1.0 - math.exp(-step / self.tau))
            k += step
        self.angle_t = t
        return self.angle

    def delay_buffer(self, t):
        """最近兩個 10 ms 模型步的延遲輸入（新到舊）。"""
        return [self.cmd_at(t - TICK_S), self.cmd_at(t - 2 * TICK_S)]

    def phase_ticks(self, t):
        """距離上一筆控制指令經過了幾個完整的 10 ms 模型步（0..4）。"""
        last = self.last_command_time()
        if last is None:
            return 0
        return max(0, min(PERIOD_TICKS - 1, int((t - last) / TICK_S)))
