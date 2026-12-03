"""簡易地圖畫面：顯示 /map、車子位置、雷達點、路徑點（滾輪縮放、拖曳平移、雙擊重設）。

指定位置模式：按下 = 車子位置、拖曳方向 = 車頭方向，放開後送出 pose_picked(x, y, yaw)。
"""
import math

from PyQt5.QtCore import QPointF, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QWidget


class MapView(QWidget):
    pose_picked = pyqtSignal(float, float, float)   # x, y, yaw（map 座標）
    pick_cancelled = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(300, 250)
        self.setMouseTracking(True)
        self._img = None            # QImage
        self._frame = None          # (res, ox, oy, img_h, img_w)
        self._pose = None           # (x, y, yaw)
        self._scan = None           # Nx2 numpy
        self._waypoints = []
        self._zoom = 1.0
        self._pan = QPointF(0, 0)
        self._drag = None
        self._hover = None
        self._pick_mode = False
        self._pick_start = None     # 世界座標 (x, y)
        self._pick_end = None
        self._candidate = None      # (x, y, yaw, Nx2 雷達點(map 座標) or None, 標籤)
        self._opponent = None       # 雙車通訊收到的對方 (x, y, yaw, 標籤)
        self._candidates = []       # 超車候選路徑 [(Nx2 點列, 可行?)]
        self._target = None         # 超車決策選中的路徑 (Nx2 點列, 標籤)

    # ------------------------------------------------------------------ setters
    def set_pick_mode(self, on):
        self._pick_mode = bool(on)
        self._pick_start = self._pick_end = None
        self.setCursor(Qt.CrossCursor if on else Qt.ArrowCursor)
        self.update()

    def pick_mode(self):
        return self._pick_mode

    def set_candidate(self, pose, pts=None, label=''):
        """顯示重定位候選位置（綠色車子 + 綠色雷達點）；pose=None 清除。"""
        self._candidate = None if pose is None else (pose[0], pose[1], pose[2], pts, label)
        self.update()

    def set_map(self, gray_img, resolution, origin_x, origin_y):
        h, w = gray_img.shape
        self._img = QImage(gray_img.data, w, h, w, QImage.Format_Grayscale8).copy()
        self._frame = (resolution, origin_x, origin_y, h, w)
        self.update()

    def clear_map(self):
        self._img = None
        self._frame = None
        self.update()

    def set_pose(self, pose):
        self._pose = pose
        self.update()

    def set_scan(self, pts):
        self._scan = pts
        self.update()

    def set_opponent(self, pose, label=''):
        """顯示對方車子（青色）；pose=None 清除。"""
        new = None if pose is None else (pose[0], pose[1], pose[2], label)
        if new != self._opponent:
            self._opponent = new
            self.update()

    def set_overtake(self, candidates, target=None, label=''):
        """超車視覺化：candidates = [(Nx2, 可行?)]；target = Nx2 選中的路徑或 None。"""
        self._candidates = list(candidates or [])
        self._target = None if target is None or len(target) < 2 else (target, label)
        self.update()

    def set_waypoints(self, pts):
        self._waypoints = list(pts)
        self.update()

    # ------------------------------------------------------------------ 座標轉換
    def _current_frame(self):
        if self._frame is not None:
            return self._frame
        # 沒地圖時用路徑點 / 車子位置的範圍建一個虛擬畫框
        pts = list(self._waypoints)
        if self._pose:
            pts.append(self._pose[:2])
        if not pts:
            return None
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        res = 0.05
        ox, oy = min(xs) - 2.0, min(ys) - 2.0
        w = int((max(xs) - ox + 2.0) / res) + 1
        h = int((max(ys) - oy + 2.0) / res) + 1
        return (res, ox, oy, h, w)

    def _view_transform(self, frame):
        res, ox, oy, h, w = frame
        scale = min(self.width() / w, self.height() / h) * self._zoom
        off_x = (self.width() - w * scale) / 2 + self._pan.x()
        off_y = (self.height() - h * scale) / 2 + self._pan.y()
        return scale, off_x, off_y

    def _w2s(self, x, y, frame, vt):
        res, ox, oy, h, _ = frame
        scale, off_x, off_y = vt
        return QPointF(off_x + (x - ox) / res * scale, off_y + (h - (y - oy) / res) * scale)

    def _s2w(self, p, frame, vt):
        res, ox, oy, h, _ = frame
        scale, off_x, off_y = vt
        return ox + (p.x() - off_x) / scale * res, oy + (h - (p.y() - off_y) / scale) * res

    # ------------------------------------------------------------------ paint
    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor(40, 44, 52))
        frame = self._current_frame()
        if frame is None:
            p.setPen(QColor(180, 180, 180))
            p.drawText(self.rect(), Qt.AlignCenter, '尚未收到 /map\n（開始建圖或啟動定位後就會顯示）')
            return
        vt = self._view_transform(frame)
        scale, off_x, off_y = vt

        if self._img is not None:
            p.save()
            p.translate(off_x, off_y)
            p.scale(scale, scale)
            p.drawImage(0, 0, self._img)
            p.restore()
        else:
            p.setPen(QColor(180, 180, 180))
            p.drawText(10, 20, '尚未收到 /map，只顯示路徑點')

        # 路徑點
        if self._waypoints:
            poly = QPolygonF([self._w2s(x, y, frame, vt) for x, y in self._waypoints])
            p.setPen(QPen(QColor(30, 120, 255), 2))
            p.drawPolyline(poly)
            p.setPen(QPen(QColor(30, 120, 255), 5, cap=Qt.RoundCap))
            p.drawPoints(poly)
            p.setPen(QPen(QColor(0, 220, 120), 9, cap=Qt.RoundCap))
            p.drawPoint(poly[0])  # 起點
            # 方向箭頭（車子會照點的順序走）
            n = len(poly)
            step = max(n // 10, 1)
            p.setPen(QPen(QColor(20, 20, 20), 1.5))
            p.setBrush(QColor(255, 220, 0))
            for i in range(0, n - 1, step):
                a, b = poly[i], poly[min(i + 3, n - 1)]
                ang = math.atan2(b.y() - a.y(), b.x() - a.x())
                if a == b:
                    continue
                L = 18.0
                tip = QPointF(a.x() + L * math.cos(ang), a.y() + L * math.sin(ang))
                l = QPointF(a.x() + L * 0.6 * math.cos(ang + 2.5), a.y() + L * 0.6 * math.sin(ang + 2.5))
                r = QPointF(a.x() + L * 0.6 * math.cos(ang - 2.5), a.y() + L * 0.6 * math.sin(ang - 2.5))
                p.drawPolygon(QPolygonF([tip, l, r]))

        # 超車候選路徑（綠 = 可行、暗紅虛線 = 被排除）+ 選中的路徑（洋紅粗線）
        for pts, ok in self._candidates:
            if len(pts) < 2:
                continue
            pen = QPen(QColor(80, 230, 120, 200) if ok else QColor(200, 70, 70, 150), 2)
            if not ok:
                pen.setStyle(Qt.DashLine)
            p.setPen(pen)
            p.drawPolyline(QPolygonF([self._w2s(x, y, frame, vt) for x, y in pts]))
        if self._target is not None:
            tpts, tlabel = self._target
            p.setPen(QPen(QColor(255, 0, 220), 5, cap=Qt.RoundCap, join=Qt.RoundJoin))
            poly = QPolygonF([self._w2s(x, y, frame, vt) for x, y in tpts])
            p.drawPolyline(poly)
            if tlabel:
                p.setPen(QColor(255, 120, 240))
                p.drawText(poly[-1] + QPointF(8, -8), tlabel)

        # 雷達點
        if self._scan is not None and len(self._scan):
            p.setPen(QPen(QColor(255, 60, 60), 3, cap=Qt.RoundCap))
            p.drawPoints(QPolygonF([self._w2s(x, y, frame, vt) for x, y in self._scan]))

        # 車子（縮小時至少畫成固定大小，才看得到）
        if self._pose is not None:
            self._draw_car(p, *self._pose, frame, vt, QColor(255, 170, 0))

        # 對方車子（雙車通訊，青色）
        if self._opponent is not None:
            ox_, oy_, oyaw_, olabel = self._opponent
            self._draw_car(p, ox_, oy_, oyaw_, frame, vt, QColor(0, 200, 230))
            if olabel:
                pos = self._w2s(ox_, oy_, frame, vt)
                p.setPen(QColor(120, 230, 255))
                p.drawText(pos + QPointF(14, -14), olabel)

        # 重定位候選（綠色）
        if self._candidate is not None:
            cx, cy, cyaw, cpts, clabel = self._candidate
            if cpts is not None and len(cpts):
                p.setPen(QPen(QColor(0, 230, 90), 3, cap=Qt.RoundCap))
                p.drawPoints(QPolygonF([self._w2s(x, y, frame, vt) for x, y in cpts]))
            self._draw_car(p, cx, cy, cyaw, frame, vt, QColor(0, 200, 80))
            if clabel:
                pos = self._w2s(cx, cy, frame, vt)
                p.setPen(QColor(0, 255, 120))
                p.drawText(pos + QPointF(14, -14), clabel)

        # 指定位置：拖曳中的箭頭
        if self._pick_start is not None and self._pick_end is not None:
            a = self._w2s(*self._pick_start, frame, vt)
            b = self._w2s(*self._pick_end, frame, vt)
            p.setPen(QPen(QColor(255, 0, 200), 3))
            p.drawLine(a, b)
            yaw = math.atan2(self._pick_end[1] - self._pick_start[1], self._pick_end[0] - self._pick_start[0])
            self._draw_car(p, self._pick_start[0], self._pick_start[1], yaw, frame, vt, QColor(255, 0, 200))

        if self._pick_mode:
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(255, 0, 200, 200))
            p.drawRect(0, 0, self.width(), 26)
            p.setPen(QColor(255, 255, 255))
            p.drawText(10, 18, '指定位置：在車子的位置按下，往車頭方向拖曳後放開（右鍵 / Esc 取消）')

        # 說明列
        txt = '滾輪縮放 / 拖曳平移 / 雙擊重設'
        if self._hover is not None:
            txt += f'    滑鼠 ({self._hover[0]:.2f}, {self._hover[1]:.2f}) m'
        if self._pose is not None:
            txt += f'    車 ({self._pose[0]:.2f}, {self._pose[1]:.2f}) {math.degrees(self._pose[2]):.0f}°'
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(0, 0, 0, 170))
        p.drawRect(0, self.height() - 24, self.width(), 24)
        p.setPen(QColor(230, 230, 230))
        p.drawText(10, self.height() - 7, txt)

    def _draw_car(self, p, x, y, yaw, frame, vt, color):
        center = self._w2s(x, y, frame, vt)
        size = max(0.45 / frame[0] * vt[0], 16.0)  # 螢幕像素（縮小時至少畫成固定大小）
        c, s = math.cos(yaw), -math.sin(yaw)        # 螢幕 y 軸朝下
        pts = [(0.6, 0.0), (-0.4, 0.3), (-0.4, -0.3)]
        tri = QPolygonF([QPointF(center.x() + size * (c * a - s * b),
                                 center.y() + size * (s * a + c * b)) for a, b in pts])
        p.setPen(QPen(QColor(255, 255, 255), 2))
        p.setBrush(color)
        p.drawPolygon(tri)

    # ------------------------------------------------------------------ mouse
    def wheelEvent(self, e):
        frame = self._current_frame()
        if frame is None:
            return
        factor = 1.25 if e.angleDelta().y() > 0 else 0.8
        # 以滑鼠位置為中心縮放
        pos = QPointF(e.pos())
        before = self._s2w(pos, frame, self._view_transform(frame))
        self._zoom = max(0.2, min(40.0, self._zoom * factor))
        after_s = self._w2s(before[0], before[1], frame, self._view_transform(frame))
        self._pan += pos - after_s
        self.update()

    def _world(self, pos):
        frame = self._current_frame()
        if frame is None:
            return None
        return self._s2w(QPointF(pos), frame, self._view_transform(frame))

    def mousePressEvent(self, e):
        if self._pick_mode:
            if e.button() == Qt.RightButton:
                self.set_pick_mode(False)
                self.pick_cancelled.emit()
            elif e.button() == Qt.LeftButton:
                self._pick_start = self._world(e.pos())
                self._pick_end = None
                self._pick_press = QPointF(e.pos())
            return
        if e.button() == Qt.LeftButton:
            self._drag = QPointF(e.pos())

    def mouseMoveEvent(self, e):
        self._hover = self._world(e.pos())
        if self._pick_mode:
            if self._pick_start is not None:
                self._pick_end = self._hover
        elif self._drag is not None:
            self._pan += QPointF(e.pos()) - self._drag
            self._drag = QPointF(e.pos())
        self.update()

    def mouseReleaseEvent(self, e):
        self._drag = None
        if self._pick_mode and self._pick_start is not None and e.button() == Qt.LeftButton:
            d = QPointF(e.pos()) - self._pick_press
            end = self._world(e.pos())
            if math.hypot(d.x(), d.y()) < 10 or end is None:
                # 沒拖曳就不知道車頭方向：保留模式，請使用者再拖一次
                self._pick_start = self._pick_end = None
                self.update()
                return
            x0, y0 = self._pick_start
            yaw = math.atan2(end[1] - y0, end[0] - x0)
            self.set_pick_mode(False)
            self.pose_picked.emit(float(x0), float(y0), float(yaw))

    def keyPressEvent(self, e):
        if self._pick_mode and e.key() == Qt.Key_Escape:
            self.set_pick_mode(False)
            self.pick_cancelled.emit()
            return
        super().keyPressEvent(e)

    def mouseDoubleClickEvent(self, _e):
        self._zoom = 1.0
        self._pan = QPointF(0, 0)
        self.update()

    def leaveEvent(self, _e):
        self._hover = None
        self.update()
