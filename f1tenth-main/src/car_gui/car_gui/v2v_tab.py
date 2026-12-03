"""「⑧ 雙車」分頁：ESP32-C3 雙車通訊（car_v2v 套件）的啟動、連線狀態、對方資料、文字訊息。

- 啟動 / 停止 v2v_bridge（中心線用「⑤ 自走」選的路徑 CSV，兩台車要用同一份）
- 連線狀態：對方在不在線、RSSI、收包率、掉包率、延遲、ESP32 送出成功 / 失敗
- 對方資料：位置、速度、賽道進度 s、橫向偏移 d、前後距離
- 右邊地圖用青色畫出對方的車
- 文字訊息：送一段文字給對方，對方收到會回條（✓ 已收到）

ROS 訊息在 ROS 執行緒進來，只寫進有 lock 的暫存；畫面由 QTimer 在 Qt 執行緒更新。
"""
import collections
import datetime
import json
import math
import os
import threading
import time

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QGridLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit, QPlainTextEdit, QPushButton,
    QVBoxLayout, QWidget,
)
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, String

OK, WARN, BAD, GRAY = '#1e8449', '#b9770e', '#c0392b', '#888'
STALE_S = 0.5          # 對方資料超過這個時間沒更新就當作過期
LINK_STALE_S = 2.5     # /v2v/link 每秒一次，超過這個時間沒收到 = 節點沒在跑


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def colored(text, color, bold=False):
    w = 'font-weight:bold;' if bold else ''
    return f'<span style="color:{color};{w}">{text}</span>'


def car_v2v_installed(ws):
    return os.path.isfile(os.path.join(ws, 'install', 'car_v2v', 'share', 'car_v2v', 'package.xml'))


class V2VTab(QWidget):
    def __init__(self, win, ws):
        super().__init__()
        self.win, self.ros, self.ws = win, win.ros, ws
        self.lock = threading.Lock()
        self.link = None            # (dict, t)
        self.opp = None             # (dict, t)
        self.opp_pose = None        # ((x, y, yaw), t)
        self.alive = None           # (bool, t)
        self.events = collections.deque()   # 文字訊息事件，交給 Qt 執行緒顯示

        node = self.ros.node
        node.create_subscription(String, '/v2v/link', self._on_link, 10)
        node.create_subscription(String, '/v2v/opponent', self._on_opp, 10)
        node.create_subscription(PoseStamped, '/v2v/opponent_pose', self._on_pose, 10)
        node.create_subscription(Bool, '/v2v/peer_alive', self._on_alive, 10)
        node.create_subscription(String, '/v2v/text_recv', lambda m: self._on_event('recv', m), 10)
        node.create_subscription(String, '/v2v/text_status', lambda m: self._on_event('status', m), 10)
        self.pub_text = node.create_publisher(String, '/v2v/send_text', 10)

        self._build()
        self.timer = QTimer(self, timeout=self._tick, interval=200)
        self.timer.start()

    # ------------------------------------------------------------------ ROS callbacks（ROS 執行緒）
    def _on_link(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        with self.lock:
            self.link = (d, time.monotonic())

    def _on_opp(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        with self.lock:
            self.opp = (d, time.monotonic())

    def _on_pose(self, m):
        p = m.pose
        with self.lock:
            self.opp_pose = ((p.position.x, p.position.y, _yaw(p.orientation)), time.monotonic())

    def _on_alive(self, m):
        with self.lock:
            self.alive = (m.data, time.monotonic())

    def _on_event(self, kind, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        with self.lock:
            self.events.append((kind, d, datetime.datetime.now()))

    # ------------------------------------------------------------------ UI
    def _label(self):
        lb = QLabel('—')
        lb.setTextFormat(Qt.RichText)
        lb.setTextInteractionFlags(Qt.TextSelectableByMouse)
        return lb

    def _grid(self, layout, rows):
        """每列一個欄位（左欄很窄，兩欄並排會被切掉）。"""
        g = QGridLayout()
        g.setHorizontalSpacing(12)
        g.setVerticalSpacing(3)
        for i, (title, attr) in enumerate(rows):
            lb = self._label()
            lb.setWordWrap(True)
            setattr(self, attr, lb)
            g.addWidget(QLabel(title), i, 0)
            g.addWidget(lb, i, 1)
        g.setColumnStretch(1, 1)
        layout.addLayout(g)

    def _build(self):
        v = QVBoxLayout(self)

        # ---- 節點 ----
        g = QGroupBox('1. 通訊節點')
        gl = QVBoxLayout(g)
        gl.addWidget(self.win._row('v2v', self.start_bridge,
                                   'ros2 launch car_v2v v2v.launch.py centerline_csv:=<⑤ 自走的路徑 CSV>'))
        if not car_v2v_installed(self.ws):
            gl.addWidget(self.win._note(
                '⚠ 這個工作區還沒有 car_v2v 套件。請先：\n'
                'cd src && git clone https://github.com/satellist/f1_communication.git car_v2v\n'
                'cd car_v2v && ./setup_car.sh'))
        gl.addWidget(self.win._note(
            '兩台車都要啟動這個節點。中心線用「⑤ 自走」選的路徑 CSV（兩台車要用同一份，前後距離才對得起來）。'
            '位置要先開「定位」，速度要先開「底盤 VESC」；沒開也能通訊，只是那些欄位會顯示無效。'))
        v.addWidget(g)

        # ---- 連線 ----
        g = QGroupBox('2. 連線狀態')
        gl = QVBoxLayout(g)
        self.lbl_alive = QLabel('—')
        self.lbl_alive.setAlignment(Qt.AlignCenter)
        self.lbl_alive.setMinimumHeight(40)
        gl.addWidget(self.lbl_alive)
        self.lbl_hint = QLabel('')
        self.lbl_hint.setWordWrap(True)
        self.lbl_hint.setStyleSheet('color:#888;')
        gl.addWidget(self.lbl_hint)
        self._grid(gl, [
            ('本車', 'l_me'), ('對方', 'l_peer'),
            ('訊號 RSSI', 'l_rssi'), ('收包率', 'l_rx'),
            ('掉包率', 'l_loss'), ('來回延遲', 'l_rtt'),
            ('ESP32 送出', 'l_tx'), ('USB', 'l_usb'),
        ])
        v.addWidget(g)

        # ---- 對方資料 ----
        g = QGroupBox('3. 對方資料（右邊地圖上的青色車子）')
        gl = QVBoxLayout(g)
        self.lbl_gap = QLabel('—')
        self.lbl_gap.setTextFormat(Qt.RichText)
        self.lbl_gap.setAlignment(Qt.AlignCenter)
        self.lbl_gap.setStyleSheet('font-size:18px;')
        gl.addWidget(self.lbl_gap)
        self._grid(gl, [
            ('位置 x, y', 'l_xy'), ('車頭方向', 'l_yaw'),
            ('速度', 'l_v'), ('圈數', 'l_lap'),
            ('賽道進度 s', 'l_s'), ('橫向偏移 d', 'l_d'),
            ('資料年齡', 'l_age'), ('有效欄位', 'l_valid'),
        ])
        v.addWidget(g)

        # ---- 文字訊息 ----
        g = QGroupBox('4. 文字訊息（測試收發用）')
        gl = QVBoxLayout(g)
        hb = QHBoxLayout()
        self.ed_text = QLineEdit()
        self.ed_text.setPlaceholderText('輸入要傳給對方的文字，按 Enter 送出（最多約 78 個中文字）')
        self.ed_text.returnPressed.connect(self.send_text)
        bt = QPushButton('送出')
        bt.clicked.connect(self.send_text)
        bt_test = QPushButton('送測試訊息')
        bt_test.setToolTip('送一則帶時間的測試訊息')
        bt_test.clicked.connect(lambda: self.send_text(
            f'測試 {datetime.datetime.now():%H:%M:%S}'))
        hb.addWidget(self.ed_text, 1)
        hb.addWidget(bt)
        hb.addWidget(bt_test)
        gl.addLayout(hb)
        self.msg_view = QPlainTextEdit()
        self.msg_view.setReadOnly(True)
        self.msg_view.setMaximumBlockCount(500)
        self.msg_view.setFont(QFont('Monospace', 10))
        self.msg_view.setStyleSheet('background:#1e1e1e;color:#ddd;')
        self.msg_view.setMinimumHeight(160)
        gl.addWidget(self.msg_view)
        gl.addWidget(self.win._note('→ 自己送出的；← 對方送來的。✓ = 對方回條確認收到；✗ = 重送 3 次都沒有回應。'))
        v.addWidget(g)
        v.addStretch(1)

    # ------------------------------------------------------------------ 動作
    def start_bridge(self):
        cmd = ['ros2', 'launch', 'car_v2v', 'v2v.launch.py']
        csv = self.win.auto_csv.text()
        if csv and os.path.isfile(csv):
            cmd.append(f'centerline_csv:={csv}')
        else:
            self.win.log('v2v', f'⚠ 「⑤ 自走」的路徑 CSV 不存在（{csv}），改用 launch 預設的中心線')
        self.win.start_ros('v2v', cmd)

    def send_text(self, text=None):
        if not isinstance(text, str):
            text = self.ed_text.text()
        text = text.strip()
        if not text:
            return
        if not self.win.pm.is_running('v2v') and not self._link_fresh():
            self.msg_view.appendPlainText('⚠ 通訊節點沒有在執行，先按上面的「啟動」')
            return
        self.pub_text.publish(String(data=text))
        self.ed_text.clear()

    def _link_fresh(self):
        with self.lock:
            return self.link is not None and time.monotonic() - self.link[1] < LINK_STALE_S

    # ------------------------------------------------------------------ 畫面更新（Qt 執行緒）
    def _tick(self):
        now = time.monotonic()
        with self.lock:
            link, opp, pose, alive = self.link, self.opp, self.opp_pose, self.alive
            events = list(self.events)
            self.events.clear()

        for kind, d, ts in events:
            self._show_event(kind, d, ts)

        link_ok = link is not None and now - link[1] < LINK_STALE_S
        peer_alive = link_ok and alive is not None and now - alive[1] < 1.0 and alive[0]

        # 上方狀態列
        if not link_ok:
            self.win._badge(self.win.lbl_v2v, '雙車 未啟動', None if not self.win.pm.is_running('v2v') else False)
        elif peer_alive:
            self.win._badge(self.win.lbl_v2v, f'雙車 連線 {link[0].get("rssi")} dBm', True)
        else:
            self.win._badge(self.win.lbl_v2v, '雙車 對方離線', False)

        # 地圖上的對方
        if peer_alive and pose is not None and now - pose[1] < STALE_S:
            pid = link[0].get('peer_id')
            self.win.map_view.set_opponent(pose[0], f'對方 #{pid}' if pid is not None else '對方')
        else:
            self.win.map_view.set_opponent(None)

        if not self.isVisible():
            return
        self._update_link(link[0] if link_ok else None, peer_alive)
        self._update_opp(opp[0] if (opp and peer_alive and now - opp[1] < STALE_S) else None,
                         None if opp is None else now - opp[1])

    def _update_link(self, d, peer_alive):
        if d is None:
            running = self.win.pm.is_running('v2v')
            self.lbl_alive.setText('節點啟動中…' if running else '通訊節點沒有執行')
            self.lbl_hint.setText('' if running else '按上面的「啟動」。')
            self.lbl_alive.setStyleSheet(f'font-size:18px;font-weight:bold;color:white;'
                                         f'background:{WARN if running else GRAY};border-radius:6px;')
            for a in ('l_me', 'l_peer', 'l_rssi', 'l_rx', 'l_loss', 'l_rtt', 'l_tx', 'l_usb'):
                getattr(self, a).setText('—')
            return
        if peer_alive:
            self.lbl_alive.setText('● 對方在線')
            self.lbl_hint.setText('')
            bg = OK
        elif not d.get('usb_connected'):
            self.lbl_alive.setText('✘ 本車 ESP32 沒連上')
            self.lbl_hint.setText('檢查 ESP32 的 USB 線；ls /dev/serial/by-id/ 應該看得到 Espressif。')
            bg = BAD
        else:
            self.lbl_alive.setText('○ 收不到對方')
            self.lbl_hint.setText('對方的通訊節點有開嗎？兩台的頻道 / group 要一樣；距離太遠或遮蔽也會收不到。')
            bg = BAD
        self.lbl_alive.setStyleSheet(f'font-size:18px;font-weight:bold;color:white;background:{bg};border-radius:6px;')

        self.l_me.setText(f'#{d.get("my_id")}　{d.get("my_mac") or "—"}')
        self.l_peer.setText(f'#{d.get("peer_id")}　{d.get("peer_mac")}' if d.get('peer_mac') else '—')
        rssi = d.get('rssi')
        if rssi is None or not peer_alive:
            self.l_rssi.setText('—')
        else:
            c = OK if rssi > -70 else (WARN if rssi > -85 else BAD)
            self.l_rssi.setText(colored(f'{rssi} dBm', c, True))
        rx = d.get('rx_hz') or 0.0
        self.l_rx.setText(colored(f'{rx:.0f} 包/秒', OK if rx >= 25 else (WARN if rx >= 10 else BAD)))
        loss = d.get('loss_pct') or 0.0
        self.l_loss.setText(colored(f'{loss:.1f} %', OK if loss < 5 else (WARN if loss < 20 else BAD)))
        rtt = d.get('rtt_ms')
        self.l_rtt.setText('—' if rtt is None else colored(f'{rtt:.0f} ms', OK if rtt < 50 else WARN))
        ok_, fail = d.get('esp_tx_ok'), d.get('esp_tx_fail')
        self.l_tx.setText('—' if ok_ is None else
                          f'成功 {ok_}　' + colored(f'失敗 {fail}', BAD if fail else GRAY))
        port = (d.get('port') or '').split('unit_')[-1]
        self.l_usb.setText(colored('已連上 ', OK) + port if d.get('usb_connected') else colored('未連上', BAD))

    def _update_opp(self, o, age):
        if o is None:
            self.lbl_gap.setText(colored('沒有對方的資料' if age is None else f'對方資料已過期（{age:.1f} 秒前）', GRAY))
            for a in ('l_xy', 'l_yaw', 'l_v', 'l_lap', 'l_s', 'l_d', 'l_age', 'l_valid'):
                getattr(self, a).setText('—')
            return
        gap = o.get('gap')
        if gap is None:
            self.lbl_gap.setText(colored('前後距離：需要兩台都有定位 + 同一條中心線', GRAY))
        elif gap >= 0:
            self.lbl_gap.setText(colored(f'對方在前面 {gap:.2f} m', '#3498db', True))
        else:
            self.lbl_gap.setText(colored(f'對方在後面 {-gap:.2f} m', '#e67e22', True))
        pv, tv, sv = o.get('pose_valid'), o.get('track_valid'), o.get('speed_valid')
        na = colored('無效', GRAY)
        self.l_xy.setText(f'{o["x"]:.2f}, {o["y"]:.2f} m' if pv else na)
        self.l_yaw.setText(f'{math.degrees(o["yaw"]):.0f}°' if pv else na)
        self.l_v.setText(f'{o["v"]:.2f} m/s' if sv else na)
        self.l_lap.setText(str(o['lap']) if tv else na)
        self.l_s.setText(f'{o["s"]:.2f} m' if tv else na)
        self.l_d.setText((f'{o["d"]:+.2f} m（' + ('左' if o['d'] >= 0 else '右') + '）') if tv else na)
        self.l_age.setText(f'{o.get("age_ms", 0):.0f} ms')
        flags = [('位置', pv), ('速度', sv), ('賽道', tv)]
        self.l_valid.setText('　'.join(colored(n, OK if f else BAD) for n, f in flags))

    def _show_event(self, kind, d, ts):
        t = f'{ts:%H:%M:%S}'
        if kind == 'recv':
            self.msg_view.appendPlainText(f'← {t}  #{d.get("from_id")} 說：{d.get("text")}')
            return
        mid, text, st = d.get('msg_id'), d.get('text'), d.get('status')
        if st == 'sent':
            self.msg_view.appendPlainText(f'→ {t}  [{mid}] {text}　…傳送中')
        elif st == 'acked':
            self.msg_view.appendPlainText(f'   ✓ [{mid}] 對方已收到（{d.get("rtt_ms")} ms）')
        elif st == 'failed':
            self.msg_view.appendPlainText(f'   ✗ [{mid}] 對方沒有回應')
