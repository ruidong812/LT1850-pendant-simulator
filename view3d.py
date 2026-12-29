# -*- coding: utf-8 -*-
"""LT1850-D-6 三维示教视图（QPainter 透视投影）"""

import math

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import (QBrush, QColor, QFont, QImage, QLinearGradient, QPainter,
                           QPainterPath, QPen, QPolygonF, QRadialGradient)
from PySide6.QtWidgets import QWidget

import robot as R

ACCENT = "#22c9c9"
ACC2 = "#e8b04b"
TXT = "#dbe6ec"
SUB = "#7d93a3"


# ---------------- 工装几何（可在【工装布局】里手动改） ----------------
GEO_DEFAULT = {"cx": 1311.1, "cz": 519.9, "y0": -400.0, "rad": 190.0,
               "length": 800.0, "ex": 0.0, "ez": 0.0, "gy": 0.0}
GEO = dict(GEO_DEFAULT)


def geo_default():
    return dict(GEO_DEFAULT)


def tube_geom():
    """(管心X, 管心Z, 半径, 近端Y, 远端Y)"""
    g = GEO
    y0 = g["y0"] + g["gy"]
    return (g["cx"] + g["ex"], g["cz"] + g["ez"], g["rad"], y0, y0 + g["length"])


class Viewer(QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumSize(380, 330)
        self.setMouseTracking(True)
        self.yaw = math.radians(-22.0)      # 默认站在机器人正前方（工件在人与机器人之间）
        self.pitch = math.radians(18.0)
        self.dist = 9200.0
        self.target = np.array([240.0, 950.0, 430.0])
        self.focal = 1500.0
        self.q = [0.0] * 6
        self.ej1 = 0.0
        self.laser = False
        self.tube = True
        self._drag = None
        self.mode = "手动"
        self.coord = "关节"
        self.hud = ""
        self.tcp_text = ""
        self.hl = ""
        self.gap = 999.0
        self.gap_text = ""
        self.beads = []
        self.marker = None
        self.hole = None
        self.uf = None
        self.uf_name = ""
        self.tool_T = None
        self.tool_name = ""
        self._cam_cache = None

    # ---------------- 相机 ----------------
    def _cam(self):
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        d = np.array([cp * cy, cp * sy, sp])
        eye = self.target + self.dist * d
        f = self.target - eye
        f = f / np.linalg.norm(f)
        up = np.array([0.0, 0.0, 1.0])
        r = np.cross(f, up)
        if np.linalg.norm(r) < 1e-6:
            r = np.array([1.0, 0.0, 0.0])
        r = r / np.linalg.norm(r)
        u = np.cross(r, f)
        return eye, f, r, u

    def project(self, P):
        eye, f, r, u = self._cam_cache if getattr(self, "_cam_cache", None) else self._cam()
        d = np.asarray(P, float) - eye
        x = float(d @ r)
        y = float(d @ u)
        z = float(d @ f)
        if z < 40.0:
            z = 40.0
        w, h = self.width(), self.height()
        return w * 0.5 + self.focal * x / z, h * 0.5 - self.focal * y / z, z

    # ---------------- 交互 ----------------
    def mousePressEvent(self, e):
        self._drag = (e.position().x(), e.position().y(), e.button())

    def mouseMoveEvent(self, e):
        if not self._drag:
            return
        x0, y0, btn = self._drag
        dx = e.position().x() - x0
        dy = e.position().y() - y0
        if btn == Qt.MouseButton.LeftButton:
            self.yaw += dx * 0.008
            self.pitch = max(-0.2, min(1.35, self.pitch + dy * 0.006))
        else:
            _, _, r, u = self._cam()
            k = self.dist / 1600.0
            self.target = self.target - r * dx * k + u * dy * k
        self._drag = (e.position().x(), e.position().y(), btn)
        self.update()

    def mouseReleaseEvent(self, e):
        self._drag = None

    def wheelEvent(self, e):
        self.dist *= 1.0 - e.angleDelta().y() / 2400.0
        self.dist = max(1400.0, min(12000.0, self.dist))
        self.update()

    # ---------------- 绘制 ----------------
    def paintEvent(self, ev):
        self._cam_cache = self._cam()
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        g = QLinearGradient(0, 0, 0, self.height())
        g.setColorAt(0.0, QColor("#0b1118"))
        g.setColorAt(1.0, QColor("#05080c"))
        p.fillRect(self.rect(), QBrush(g))
        self._grid(p)
        self._ucs(p)
        if self.tube:
            # 有工件就分两批画：被工件挡住的部件先画到离屏图上，再用管体轮廓把它
            # “抠掉”被挡住的那一块，最后叠上管件、焊道和探在工件前面的部件。
            # 谁挡谁不再靠整体估计，而是逐块按屏幕深度 + 剪影裁剪判定。
            dpr = self.devicePixelRatioF() if hasattr(self, "devicePixelRatioF") else 1.0
            img = QImage(int(self.width() * dpr), int(self.height() * dpr),
                         QImage.Format.Format_ARGB32_Premultiplied)
            img.setDevicePixelRatio(dpr)
            img.fill(Qt.GlobalColor.transparent)
            pb = QPainter(img)
            pb.setRenderHint(QPainter.RenderHint.Antialiasing, True)
            self._robot(pb, layer="back")
            pb.end()
            sil = self._tube_sil()
            if sil is not None:
                pc = QPainter(img)
                pc.setRenderHint(QPainter.RenderHint.Antialiasing, True)
                pc.setCompositionMode(QPainter.CompositionMode.CompositionMode_DestinationOut)
                pc.setPen(Qt.PenStyle.NoPen)
                pc.setBrush(QBrush(QColor(0, 0, 0)))
                pc.drawPath(sil)
                pc.end()
            p.drawImage(0, 0, img)
            self._tube(p)
            self._beads(p)
            self._robot(p, layer="front")
        else:
            self._beads(p)
            self._robot(p, layer="all")
        rb = R.Robot()
        self._overlays(p, rb.link_points(self.q)[6], rb.fk(self.q)[:3, 2])
        self._hud(p)
        self._alarm(p)
        p.end()

    # ---------------- 熔覆痕迹 ----------------
    def add_bead(self, theta_abs, y, w=4.0, pid=None):
        """激光开启时在管面上留下熔覆痕迹；存的是相对管件的角度，随卡盘一起回转
        w 为焊道宽度(mm)，道号按走向自动分段"""
        rel = theta_abs - math.radians(self.ej1)
        rel = (rel + math.pi) % (2 * math.pi) - math.pi   # 归一到 (−π, π]
        self.bead_w = w
        if not hasattr(self, "_bpid"):
            self._bpid = 0
        brk = getattr(self, "_bead_break", False)
        if brk:
            self._bead_break = False
            self._bpid += 1
        if pid is not None:
            self._bpid = pid
        elif self.beads and not brk:
            lr, ly = self.beads[-1][0], self.beads[-1][1]
            d = abs((rel - lr + math.pi) % (2 * math.pi) - math.pi)
            dy = abs(y - ly)
            if d < 0.006 and dy < 1.5:
                return
            if d > math.radians(30.0) or dy > 6.0:
                if d > math.radians(30.0):
                    self._bpid += 1          # 断开的地方算作新的一道
            elif d > 0.012:
                n = int(d / 0.012)
                dr = (rel - lr + math.pi) % (2 * math.pi) - math.pi
                for i in range(1, min(n, 40)):
                    self.beads.append((lr + dr * i / max(n, 1),
                                       ly + (y - ly) * i / max(n, 1), w, self._bpid))
        self.beads.append((rel, y, w, self._bpid))
        if len(self.beads) > 200000:
            del self.beads[:50000]

    def _tube_nearer(self):
        """管件是否比机器人更靠近视点——决定谁挡住谁"""
        if not self.tube:
            return False
        eye = self._cam_cache[0] if getattr(self, "_cam_cache", None) else self._cam()[0]
        tcx, tcz, rad, y0, y1 = tube_geom()
        d = np.array([eye[0] - tcx, 0.0, eye[2] - tcz])
        n = float(np.linalg.norm(d)) or 1.0
        surf = np.array([tcx + rad * d[0] / n,
                         min(max(eye[1], y0), y1),
                         tcz + rad * d[2] / n])          # 管面上离视点最近的点
        body = np.array([0.0, 0.0, 600.0])               # 机器人本体（底座～立柱）
        return float(np.linalg.norm(eye - surf)) < float(np.linalg.norm(eye - body)) - 40.0

    def _beads(self, p):
        if not self.beads:
            return
        ang = math.radians(self.ej1)
        tcx, tcz, tread_geom, _ty0, _ty1 = tube_geom()
        rr = tread_geom + 2.0
        passes = []
        cur = None
        for row in self.beads:
            rel, y = row[0], row[1]
            w = row[2] if len(row) > 2 else 4.0
            pid = row[3] if len(row) > 3 else 0
            th = rel + ang
            half = max(0.4, w * 0.5)
            a = self.project((tcx + rr * math.cos(th), y - half, tcz + rr * math.sin(th)))
            b = self.project((tcx + rr * math.cos(th), y + half, tcz + rr * math.sin(th)))
            c = self.project((tcx + rr * math.cos(th), y, tcz + rr * math.sin(th)))
            if cur is None or cur[0] != pid:
                cur = (pid, w, [])
                passes.append(cur)
            cur[2].append((a, b, c, th, y))

        base = [(255, 146, 40), (255, 176, 84)]
        k = self.focal / max(400.0, self.dist)
        eye = self._cam()[0]

        def px(wmm):
            return max(4.6, wmm * k)          # 焊道在屏幕上的宽度（像素），不足 4.6px 抬到 4.6px

        # 只画朝向相机那一侧的焊道，背面的被管体挡住
        vis_passes = []
        for pid, w, segs in passes:
            runs, cur, hid = [], [], 0
            for seg in segs:
                c, thv, yv = seg[2], seg[3], seg[4]
                nrm = np.array([math.cos(thv), 0.0, math.sin(thv)])
                P = np.array([tcx + rr * nrm[0], yv, tcz + rr * nrm[2]])
                vis = float((eye - P) @ nrm) > -6.0
                if vis:
                    cur.append(seg)
                    hid = 0
                else:
                    hid += 1
                    if hid >= 3 and cur:
                        runs.append(cur)
                        cur = []
            if cur:
                runs.append(cur)
            for pts in runs:
                if len(pts) >= 4:
                    vis_passes.append((pid, w, pts))
        passes = vis_passes

        # 1 柔光晕（远看也能认出焊道）
        p.setBrush(Qt.BrushStyle.NoBrush)
        for pid, w, segs in passes:
            p.setPen(QPen(QColor(255, 132, 24, 55), px(w) * 2.3,
                          Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap,
                          Qt.PenJoinStyle.RoundJoin))
            prev = None
            for seg in segs:
                c = seg[2]
                if prev is not None:
                    p.drawLine(QPointF(prev[0], prev[1]), QPointF(c[0], c[1]))
                prev = c
        # 2 焊道本体（深色描边 + 橙黄实心 + 顶部高光，读起来像一条凸起的焊道）
        for pid, w, segs in passes:
            col = base[pid % 2]
            bw = px(w)
            for pen_w, cc in ((bw + 2.4, QColor(96, 44, 8, 210)),):
                p.setPen(QPen(cc, pen_w, Qt.PenStyle.SolidLine,
                              Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin))
                prev = None
                for seg in segs:
                    c = seg[2]
                    if prev is not None:
                        p.drawLine(QPointF(prev[0], prev[1]), QPointF(c[0], c[1]))
                    prev = c
            p.setPen(QPen(QColor(col[0], col[1], col[2], 245), bw,
                          Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap,
                          Qt.PenJoinStyle.RoundJoin))
            prev = None
            for seg in segs:
                c = seg[2]
                if prev is not None:
                    p.drawLine(QPointF(prev[0], prev[1]), QPointF(c[0], c[1]))
                prev = c
            p.setPen(QPen(QColor(255, 246, 214, 225), max(1.4, bw * 0.34),
                          Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap,
                          Qt.PenJoinStyle.RoundJoin))
            prev = None
            for seg in segs:
                c = seg[2]
                off = (c[0], c[1] - bw * 0.22)      # 高光偏上，制造凸起感
                if prev is not None:
                    p.drawLine(QPointF(prev[0], prev[1]), QPointF(off[0], off[1]))
                prev = off

    def break_bead(self):
        """出光中断（关激光）→ 下一段焊道另起一道，禁止跨断口插补"""
        self._bead_break = True

    def clear_beads(self):
        self.beads = []
        self._bpid = -1
        self.update()

    # ---------------- 碰撞醒目提示 ----------------
    def _alarm(self, p):
        if self.gap > -0.05:
            return
        self._blink = not getattr(self, "_blink", False)
        w, h = self.width(), self.height()
        band = QRectF(0, h * 0.34, w, 74)
        p.setBrush(QBrush(QColor(200, 20, 20, 225 if self._blink else 180)))
        p.setPen(QPen(QColor(255, 90, 70), 2))
        p.drawRect(band)
        p.setPen(QPen(QColor("#ffffff")))
        p.setFont(QFont("Microsoft YaHei UI", 17, QFont.Weight.Bold))
        p.drawText(band, Qt.AlignmentFlag.AlignCenter, "⚠ 枪头碰撞工件表面 ⚠")
        p.setFont(QFont("Microsoft YaHei UI", 10))
        p.drawText(QRectF(0, h * 0.34 + 46, w, 24), Qt.AlignmentFlag.AlignCenter,
                   f"TCP 已压入管面 {-self.gap:.1f} mm，请立即反向点动")

    def _grid(self, p):
        for x in range(-900, 3001, 300):
            a = self.project((x, -1500, 0))
            b = self.project((x, 1500, 0))
            p.setPen(QPen(QColor("#16232e" if x % 900 else "#1d3342"), 1))
            p.drawLine(QPointF(a[0], a[1]), QPointF(b[0], b[1]))
        for y in range(-1500, 1501, 300):
            a = self.project((-900, y, 0))
            b = self.project((3000, y, 0))
            p.setPen(QPen(QColor("#16232e" if y % 900 else "#1d3342"), 1))
            p.drawLine(QPointF(a[0], a[1]), QPointF(b[0], b[1]))
        o = self.project((0, 0, 0))
        for vec, col in (((520, 0, 0), "#e05555"), ((0, 520, 0), "#4fbf6a"),
                         ((0, 0, 520), "#4f8fe0")):
            t = self.project(vec)
            p.setPen(QPen(QColor(col), 2))
            p.drawLine(QPointF(o[0], o[1]), QPointF(t[0], t[1]))
            p.setFont(QFont("Consolas", 8, QFont.Weight.Bold))
            p.drawText(QPointF(t[0] + 3, t[1] - 3), "XYZ"[((520, 0, 0), (0, 520, 0),
                                                            (0, 0, 520)).index(vec)])
        p.setPen(QPen(QColor("#8fa7b5")))
        p.setFont(QFont("Microsoft YaHei UI", 7))
        p.drawText(QPointF(o[0] + 6, o[1] + 14), "基坐标")

    def _ucs(self, p):
        """工件坐标系（UCS: gg-rf）——原点在管件近端中心，X 沿管轴"""
        tcx, tcz, _r, ty0, _ty1 = tube_geom()
        o = np.array([tcx, ty0, tcz])
        axes = (((0, 1, 0), "#f2c14e"), ((1, 0, 0), "#e05555"), ((0, 0, 1), "#4f8fe0"))
        so = self.project(o)
        for vec, col in axes:
            t = self.project(o + np.array(vec, float) * 210.0)
            c = QColor(col)
            c.setAlpha(170)
            p.setPen(QPen(c, 1.4, Qt.PenStyle.DashLine))
            p.drawLine(QPointF(so[0], so[1]), QPointF(t[0], t[1]))
        p.setPen(QPen(QColor("#f2c14e")))
        p.setFont(QFont("Microsoft YaHei UI", 8))
        txt = "工件坐标 gg-rf"
        fm = p.fontMetrics()
        tw, th = fm.horizontalAdvance(txt), fm.height()
        box = QRectF(so[0] - tw / 2, so[1] + 62, tw + 8, th + 2)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor(8, 18, 28, 190))
        p.drawRoundedRect(box, 3, 3)
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.setPen(QPen(QColor("#f2c14e")))
        p.drawText(QPointF(box.left() + 4, box.top() + th - 3), txt)

    def _tube(self, p):
        """EJ1 卡盘在机器人左侧，回转轴沿基坐标 Y：管件绕 Y 轴回转"""
        cx, cz = GEO["cx"], GEO["cz"]        # EJ1 回转轴心在基坐标下的 X、Z
        tcx, tcz, rad, y0, y1 = tube_geom()  # 管件（可相对轴心偏心）
        ang = math.radians(self.ej1)

        def ring(yv, n=64, a0=0.0):
            out = []
            for k in range(n):
                a = a0 + k * 2 * math.pi / n
                out.append(self.project((tcx + rad * math.cos(a), yv,
                                         tcz + rad * math.sin(a))))
            return out

        cA, cB = ring(y0), ring(y1)
        hull = self._hull(cA + cB)
        grad = QLinearGradient(hull[0][0], hull[0][1],
                               hull[len(hull) // 2][0], hull[len(hull) // 2][1])
        grad.setColorAt(0.0, QColor("#41525d"))
        grad.setColorAt(0.45, QColor("#7d95a3"))
        grad.setColorAt(1.0, QColor("#2b3841"))
        p.setBrush(QBrush(grad))
        p.setPen(QPen(QColor("#9fb6c4"), 1.6))
        p.drawPolygon(QPolygonF([QPointF(q[0], q[1]) for q in hull]))
        # 母线（绕管轴按 EJ1 角度转动，便于看出回转）
        for k in range(28):
            a = ang + k * 2 * math.pi / 28
            if math.sin(a) < -0.3:
                continue
            A = self.project((tcx + rad * math.cos(a), y0, tcz + rad * math.sin(a)))
            B = self.project((tcx + rad * math.cos(a), y1, tcz + rad * math.sin(a)))
            p.setPen(QPen(QColor(130, 160, 176, 95), 1))
            p.drawLine(QPointF(A[0], A[1]), QPointF(B[0], B[1]))
        for c in (cA, cB):
            p.setPen(QPen(QColor("#a8c2d2"), 1.6))
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawPolygon(QPolygonF([QPointF(q[0], q[1]) for q in c]))
        # 卡盘（在 +Y 一侧，即机器人左侧）
        c0 = self.project((cx, y1 + 20, cz))
        p.setBrush(QBrush(QColor("#20272e")))
        p.setPen(QPen(QColor("#46525e"), 2))
        rr = max(14.0, min(78.0, 70000.0 / c0[2]))
        p.drawEllipse(QPointF(c0[0], c0[1]), rr, rr)
        p.setPen(QPen(QColor("#8b98a4"), 2))
        for k in range(3):
            a = ang + k * 2.0944
            q1 = self.project((cx + 120 * math.cos(a), y1 + 40, cz + 120 * math.sin(a)))
            p.drawLine(QPointF(c0[0] + rr * 0.25 * math.cos(a),
                               c0[1] - rr * 0.25 * math.sin(a)),
                       QPointF(q1[0], q1[1]))
        # 尾座（−Y 一侧）
        t0 = self.project((tcx, y0 - 120, tcz))
        p.setBrush(QBrush(QColor("#1b232b")))
        p.setPen(QPen(QColor("#3c4a56"), 2))
        rt = max(8.0, min(40.0, 42000.0 / t0[2]))
        p.drawEllipse(QPointF(t0[0], t0[1]), rt, rt)
        lab = self.project((tcx, (y0 + y1) * 0.5, tcz - rad - 160))
        p.setPen(QPen(QColor(ACC2)))
        p.setFont(QFont("Consolas", 8))
        p.drawText(QPointF(lab[0] - 40, lab[1]), f"EJ1 {self.ej1:6.1f}°（同轴回转）")

    @staticmethod
    def _hull(pts):
        """屏幕点集凸包（单调链）"""
        ps = sorted(set((round(q[0], 2), round(q[1], 2)) for q in pts))
        if len(ps) < 3:
            return ps

        def cross(o, a, b):
            return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

        lo = []
        for q in ps:
            while len(lo) >= 2 and cross(lo[-2], lo[-1], q) <= 0:
                lo.pop()
            lo.append(q)
        up = []
        for q in reversed(ps):
            while len(up) >= 2 and cross(up[-2], up[-1], q) <= 0:
                up.pop()
            up.append(q)
        return lo[:-1] + up[:-1]

    def _link(self, p, P0, P1, base, hi):
        s0 = self.project(P0)
        s1 = self.project(P1)
        z = (s0[2] + s1[2]) * 0.5
        w = max(4.0, min(120.0, 210000.0 / z))
        for col, ww in ((QColor(base), w), (QColor(hi), w * 0.52)):
            p.setPen(QPen(col, ww, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
            p.drawLine(QPointF(s0[0], s0[1]), QPointF(s1[0], s1[1]))

    # ---- 实体化零件：屏幕空间胶囊 + 渐变高光 ----
    def _cap(self, p, P0, P1, w_mm, c_hi, c_mid, c_lo, edge="#265c14"):
        s0 = self.project(P0)
        s1 = self.project(P1)
        z = (s0[2] + s1[2]) * 0.5
        w = max(4.0, w_mm * 1000.0 / max(z, 1.0))
        dx, dy = s1[0] - s0[0], s1[1] - s0[1]
        L = math.hypot(dx, dy) or 1.0
        nx, ny = -dy / L, dx / L
        h = w * 0.5
        a = QPointF(s0[0] + nx * h, s0[1] + ny * h)
        b = QPointF(s1[0] + nx * h, s1[1] + ny * h)
        c = QPointF(s1[0] - nx * h, s1[1] - ny * h)
        d = QPointF(s0[0] - nx * h, s0[1] - ny * h)
        g = QLinearGradient(a, d)
        g.setColorAt(0.00, QColor(c_hi))
        g.setColorAt(0.35, QColor(c_mid))
        g.setColorAt(1.00, QColor(c_lo))
        if edge:
            p.setPen(QPen(QColor(edge), 1.0))
        else:
            p.setPen(Qt.PenStyle.NoPen)      # 分段拼接时不描边，免得出现分界线
        p.setBrush(QBrush(g))
        p.drawPolygon(QPolygonF([a, b, c, d]))

    # ---- 锥形件：屏幕空间梯形体（喷嘴等） ----
    def _taper(self, p, P0, r0, P1, r1, c_hi, c_mid, c_lo, edge="#2b1a0c"):
        s0 = self.project(P0)
        s1 = self.project(P1)
        k0 = 1000.0 / max(s0[2], 1.0)
        k1 = 1000.0 / max(s1[2], 1.0)
        w0 = max(2.0, r0 * k0)
        w1 = max(1.5, r1 * k1)
        dx, dy = s1[0] - s0[0], s1[1] - s0[1]
        L = math.hypot(dx, dy) or 1.0
        nx, ny = -dy / L, dx / L
        a = QPointF(s0[0] + nx * w0, s0[1] + ny * w0)
        b = QPointF(s1[0] + nx * w1, s1[1] + ny * w1)
        c = QPointF(s1[0] - nx * w1, s1[1] - ny * w1)
        d = QPointF(s0[0] - nx * w0, s0[1] - ny * w0)
        g = QLinearGradient(a, d)
        g.setColorAt(0.00, QColor(c_hi))
        g.setColorAt(0.40, QColor(c_mid))
        g.setColorAt(1.00, QColor(c_lo))
        p.setPen(QPen(QColor(edge), 1.0))
        p.setBrush(QBrush(g))
        p.drawPolygon(QPolygonF([a, b, c, d]))

    # ---- 关节壳体：径向渐变 + 深色轴盖 ----
    def _joint(self, p, P, r_mm, c_hi="#8fd45c", c_lo="#347f18", ring="#1d4a11"):
        s = self.project(P)
        r = max(4.0, r_mm * 1000.0 / max(s[2], 1.0))
        rg = QRadialGradient(QPointF(s[0] - r * 0.34, s[1] - r * 0.38), r * 1.8)
        rg.setColorAt(0.00, QColor(c_hi))
        rg.setColorAt(0.55, QColor(c_lo))
        rg.setColorAt(1.00, QColor("#1b4410"))
        p.setPen(QPen(QColor(ring), 1.2))
        p.setBrush(QBrush(rg))
        p.drawEllipse(QPointF(s[0], s[1]), r, r)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QBrush(QColor(26, 28, 26)))
        p.drawEllipse(QPointF(s[0], s[1]), r * 0.40, r * 0.40)
        p.setBrush(QBrush(QColor(72, 78, 72)))
        p.drawEllipse(QPointF(s[0], s[1]), r * 0.18, r * 0.18)

    def _gun_layer(self, p, fl, zdir, show=None):
        """激光枪本体（法兰盘 → 过渡块 → 细颈 → 枪体 → 喷嘴座 → 铜喷嘴）。
        show(P) 给出时逐段判遮挡，枪身跨在工件前后也能分开画"""
        L = getattr(self, "tool_len", None) or getattr(R, "TOOL_LEN", 300.0)
        tip = fl + zdir * L              # 喷嘴尖（TCP）
        G = lambda d: fl + zdir * d
        vis = (lambda d: True) if show is None else (lambda d: show(G(d)))

        def seg(d0, d1, w_mm, hi, mid, lo, edge="#1b2124"):
            if vis((d0 + d1) * 0.5):
                self._cap(p, G(d0), G(d1), w_mm, hi, mid, lo, edge)

        # 5 激光枪（六轴前端整把枪：法兰盘 → 过渡块 → 细颈 → 枪体 → 喷嘴座 → 铜喷嘴）
        seg(0.0, 14.0, 150, "#c8d0d5", "#98a2a8", "#525b60")
        seg(13.0, 40.0, 98, "#bcc5cb", "#8d979d", "#4b5459")
        seg(38.0, 60.0, 64, "#9aa3a9", "#727c82", "#3f474b")
        seg(58.0, 200.0, 82, "#dfe6ea", "#a7b1b7", "#5c656a")
        # 枪体中段环槽 + 蓝色标贴
        seg(126.0, 140.0, 84, "#8f999f", "#6b757b", "#3c4448")
        if vis(104.0):
            lb = self.project(G(104.0))
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QBrush(QColor(38, 92, 168)))
            p.drawRect(QRectF(lb[0] - 4, lb[1] - 9, 9, 18))
        # 侧面黑色夹持/接头块
        if vis(72.0):
            bc = self.project(G(72.0))
            p.setPen(QPen(QColor("#0f1315"), 1))
            p.setBrush(QBrush(QColor(30, 33, 35)))
            p.drawRoundedRect(QRectF(bc[0] - 15, bc[1] - 12, 13, 24), 3, 3)
            p.setBrush(QBrush(QColor(56, 60, 62)))
            p.drawEllipse(QPointF(bc[0] - 19, bc[1] + 9), 3.5, 3.5)
        # 喷嘴座（铜）
        seg(198.0, 228.0, 58, "#f0c48f", "#c07d3a", "#7d4718", "#3a2110")
        # 铜锥喷嘴 + 细嘴
        if vis(258.0):
            self._taper(p, G(226.0), 25.0, G(290.0), 8.0,
                        "#eab27a", "#b87333", "#7a4517", "#43260c")
        if vis(294.0):
            self._taper(p, G(288.0), 8.5, G(300.0), 4.5,
                        "#f5d3a6", "#c98a45", "#7d4718", "#43260c")
        if vis(300.0):
            st = self.project(tip)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QBrush(QColor(48, 36, 26)))
            p.drawEllipse(QPointF(st[0], st[1]), 3.0, 3.0)

    def _tube_depth_px(self, px, py):
        """屏幕像素 (px,py) 处管体表面的相机深度；该像素没被管体覆盖时返回 None"""
        if not self.tube:
            return None
        eye, f, r, u = self._cam_cache if getattr(self, "_cam_cache", None) else self._cam()
        tcx, tcz, rad, y0, y1 = tube_geom()
        W, H = self.width(), self.height()
        d = f + r * ((px - W * 0.5) / self.focal) + u * (-(py - H * 0.5) / self.focal)
        n = float(np.linalg.norm(d)) or 1.0
        d = d / n
        ox, oz = eye[0] - tcx, eye[2] - tcz
        a = d[0] * d[0] + d[2] * d[2]
        best = None
        if a > 1e-9:
            b = 2.0 * (ox * d[0] + oz * d[2])
            c = ox * ox + oz * oz - (rad + 2.0) ** 2       # 稍微放大，剪影边上也能判出前后
            disc = b * b - 4.0 * a * c
            if disc > 0.0:
                sq = math.sqrt(disc)
                for t in ((-b - sq) / (2.0 * a), (-b + sq) / (2.0 * a)):
                    if t <= 1.0:
                        continue
                    yv = eye[1] + t * d[1]
                    if y0 <= yv <= y1 and (best is None or t < best):
                        best = t
        if abs(d[1]) > 1e-9:
            for yc in (y0, y1):
                t = (yc - eye[1]) / d[1]
                if t > 1.0 and (best is None or t < best):
                    xx = eye[0] + t * d[0] - tcx
                    zz = eye[2] + t * d[2] - tcz
                    if xx * xx + zz * zz <= (rad + 2.0) ** 2:
                        best = t
        if best is None:
            return None
        return best * float(d @ f)          # 换算成和 project() 的 z 同一口径

    def _tube_sil(self):
        """管体屏幕投影轮廓（两端圆环投影点的凸包），用来把被挡住的机器人部件抠掉"""
        if not self.tube:
            return None
        tcx, tcz, rad, y0, y1 = tube_geom()
        pts = []
        for yy in (y0, y1):
            for th in np.linspace(0.0, 2.0 * math.pi, 72, endpoint=False):
                q = self.project((tcx + rad * math.cos(th), yy, tcz + rad * math.sin(th)))
                pts.append((round(q[0], 2), round(q[1], 2)))
        pts = sorted(set(pts))

        def cross(o, a, b):
            return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

        lo, up = [], []
        for q in pts:
            while len(lo) >= 2 and cross(lo[-2], lo[-1], q) <= 0:
                lo.pop()
            lo.append(q)
        for q in reversed(pts):
            while len(up) >= 2 and cross(up[-2], up[-1], q) <= 0:
                up.pop()
            up.append(q)
        hull = lo[:-1] + up[:-1]
        if len(hull) < 3:
            return None
        path = QPainterPath()
        path.addPolygon(QPolygonF([QPointF(a, b) for a, b in hull]))
        path.closeSubpath()
        return path

    def _occ(self, P, pad=2.0):
        """P 是否被工件挡住：把 P 投到屏幕上，和该像素处管体表面的深度比一比"""
        if not self.tube:
            return False
        px, py, z = self.project(P)
        dt = self._tube_depth_px(px, py)
        if dt is None:
            return False
        return z > dt - pad

    def _robot(self, p, layer="all"):
        """机器人本体。layer="back" 只画被工件挡住的部件，"front" 只画在工件前面的部件，
        "all" 整机按原顺序画（工件在机器人后面时用）"""
        rb = R.Robot()
        pts = rb.link_points(self.q)
        T = rb.fk(self.q)
        zdir = T[:3, 2]
        L = getattr(self, "tool_len", None) or getattr(R, "TOOL_LEN", 300.0)
        fl = pts[6]                      # 六轴法兰面
        tip = fl + zdir * L              # 喷嘴尖（TCP）
        G_HI, G_MID, G_LO = "#9cdc63", "#5cb32e", "#2f7416"

        def show(P):
            """P 可以是单点，也可以是整块面/杆的若干特征点：
            只要有一点被工件挡住就整块归到“被挡”那一批（真正的边界由管体轮廓裁剪）"""
            if layer == "all" or not self.tube:
                return True
            A = np.atleast_2d(np.asarray(P, float))
            hid = any(self._occ(q) for q in A)
            return hid if layer == "back" else not hid

        def cap(P0, P1, w_mm):
            """长杆件按 60mm 切成小段逐段判遮挡：跨在工件前后的臂不会被整根吞掉/整根盖住"""
            P0 = np.asarray(P0, float)
            P1 = np.asarray(P1, float)
            if layer == "all" or not self.tube:
                self._cap(p, P0, P1, w_mm, G_HI, G_MID, G_LO)
                return
            n = max(1, min(24, int(round(float(np.linalg.norm(P1 - P0)) / 60.0))))
            d = (P1 - P0) / n
            ov = d * 0.3                      # 相邻小段互相压一点，接缝看不出来
            for i in range(n):
                a = P0 + d * i
                b = a + d
                if not show([a, b, (a + b) * 0.5]):
                    continue
                self._cap(p, a - ov, b + ov, w_mm, G_HI, G_MID, G_LO,
                          "#265c14" if i in (0, n - 1) else None)

        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        # 1 底座安装板 + 方柱（绿）：逐个面判遮挡
        b0 = [(-175, -175, 0), (175, -175, 0), (175, 175, 0), (-175, 175, 0)]
        b1 = [(-150, -150, 190), (150, -150, 190), (150, 150, 190), (-150, 150, 190)]
        if show(b0):
            pl = [self.project((-175, -175, 0)), self.project((175, -175, 0)),
                  self.project((175, 175, 0)), self.project((-175, 175, 0))]
            p.setBrush(QBrush(QColor("#22301f")))
            p.setPen(QPen(QColor("#5cb32e"), 1.4))
            p.drawPolygon(QPolygonF([QPointF(q[0], q[1]) for q in pl]))
        shades = ("#4d9c26", "#3a7d1c", "#4d9c26", "#2e6515")
        for k in range(4):
            m = (k + 1) % 4
            quad = [b0[k], b0[m], b1[m], b1[k]]
            if not show(quad):
                continue
            poly = [self.project(q) for q in quad]
            p.setBrush(QBrush(QColor(shades[k])))
            p.setPen(QPen(QColor("#265c14"), 1))
            p.drawPolygon(QPolygonF([QPointF(q[0], q[1]) for q in poly]))
        if show(b1):
            topf = [self.project(pt) for pt in b1]
            p.setBrush(QBrush(QColor("#63b834")))
            p.setPen(QPen(QColor("#2f7416"), 1))
            p.drawPolygon(QPolygonF([QPointF(q[0], q[1]) for q in topf]))
        # 1.5 J1 回转座（底座上方的绿色转台）
        cap((0, 0, 200), (0, 0, 268), 300)
        # 2 立柱（底座顶 → 肩轴）
        cap((0, 0, 185), (0, 0, rb.d1 - 46), 235)
        # 3 大臂 J2→J3（a2）、小臂 J3→J4（a3）
        cap(pts[2], pts[3], 205)
        if show((pts[2] + pts[3]) * 0.5):
            # 3.5 大臂丝印
            sa = self.project(pts[2])
            sb = self.project(pts[3])
            mx, my = (sa[0] + sb[0]) * 0.5, (sa[1] + sb[1]) * 0.5
            ang = math.degrees(math.atan2(sb[1] - sa[1], sb[0] - sa[0]))
            p.save()
            p.translate(mx, my)
            p.rotate(ang)
            p.setPen(QPen(QColor(24, 66, 16, 200)))
            f = QFont("Arial", 8)
            f.setBold(True)
            p.setFont(f)
            p.drawText(QRectF(-26, -7, 52, 14), Qt.AlignmentFlag.AlignCenter, "ERBIT")
            p.restore()
        # 小臂 J3→J4
        cap(pts[3], pts[4], 172)
        if show(pts[2]):
            # 4 关节壳体（压在杆件之上）
            self._joint(p, pts[2], 182)
        if show(pts[3]):
            self._joint(p, pts[3], 164)
            # 肘部外侧黑色伺服/减速机盖
            s3 = self.project(pts[3])
            r3 = 164 * 1000.0 / max(s3[2], 1.0)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QBrush(QColor(30, 32, 30)))
            p.drawRoundedRect(QRectF(s3[0] - r3 * 1.02, s3[1] - r3 * 0.32,
                                     r3 * 0.58, r3 * 0.64), 3, 3)
            self._joint(p, pts[4], 86)
        # 5 激光枪：逐段判遮挡，枪身跨在工件前后也能分开画
        self._gun_layer(p, fl, zdir, None if layer == "all" else show)

    def _overlays(self, p, fl, zdir):
        """标定标记 / 坐标系 / 孔 / 枪头间隙 / 光路：永远画在最上层"""
        L = getattr(self, "tool_len", None) or getattr(R, "TOOL_LEN", 300.0)
        tip = fl + zdir * L
        # ---- 标定用标记点 ----
        if self.marker is not None:
            mp = self.project(self.marker)
            p.setPen(QPen(QColor("#ffd23f"), 2))
            p.setBrush(QBrush(QColor(255, 210, 63, 200)))
            p.drawEllipse(QPointF(mp[0], mp[1]), 5.0, 5.0)
            p.setPen(QPen(QColor("#ffd23f")))
            p.setFont(QFont("Microsoft YaHei UI", 8))
            p.drawText(QPointF(mp[0] + 12, mp[1] + 26), "标记点 P0")
        # ---- 用户坐标系：画在该坐标系原点（轴心 / 标记点） ----
        if self.uf is not None:
            o = self.uf[:3, 3]
            sp = self.project(o)
            _cx, _cz, _rr, _y0, _y1 = tube_geom()
            hidden = (math.hypot(o[0] - _cx, o[2] - _cz) < _rr - 2.0
                      and _y0 < o[1] < _y1)
            for k, col, nm in ((0, "#ff4d4d", "X"), (1, "#37d67a", "Y"),
                               (2, "#4d9bff", "Z")):
                ap = o + self.uf[:3, k] * 60.0
                tp = self.project(ap)
                pen = QPen(QColor(col), 2)
                if hidden:
                    pen.setStyle(Qt.PenStyle.DashLine)
                p.setPen(pen)
                p.drawLine(QPointF(sp[0], sp[1]), QPointF(tp[0], tp[1]))
                p.setFont(QFont("Consolas", 8, QFont.Weight.Bold))
                p.drawText(QPointF(tp[0] + 2, tp[1] - 2), nm)
            p.setPen(QPen(QColor("#8fd0ff")))
            p.setFont(QFont("Microsoft YaHei UI", 8))
            p.drawText(QPointF(sp[0] + 8, sp[1] + 14),
                       self.uf_name or "用户坐标系")
        # ---- 工具坐标系：画在枪尖（TCP），Z 沿枪轴指向尖端方向的延伸 ----
        if self.tool_T is not None:
            o = self.tool_T[:3, 3]
            sp = self.project(o)
            for k, col, nm in ((0, "#ff8080", "X"), (1, "#7ee2a8", "Y"),
                               (2, "#7fb2ff", "Z")):
                ap = o + self.tool_T[:3, k] * 55.0
                tp = self.project(ap)
                p.setPen(QPen(QColor(col), 2))
                p.drawLine(QPointF(sp[0], sp[1]), QPointF(tp[0], tp[1]))
                p.setFont(QFont("Consolas", 8, QFont.Weight.Bold))
                p.drawText(QPointF(tp[0] + 2, tp[1] - 2), nm)
            p.setPen(QPen(QColor("#ffb0b0")))
            p.setFont(QFont("Microsoft YaHei UI", 8))
            p.drawText(QPointF(sp[0] + 14, sp[1] - 14), "工具 " + self.tool_name.replace("_", " "))
        # ---- 管面开孔 + 孔周围禁熔区 ----
        if self.hole is not None:
            tcx, tcz, rr, hy0, hy1 = tube_geom()
            th_h = float(self.hole.get("th", 0.0)) + math.radians(self.ej1)
            yh = float(self.hole.get("y", 0.0))
            rh = float(self.hole.get("r", 8.0))
            cl = float(self.hole.get("clear", 10.0))
            c = np.array([tcx + rr * math.cos(th_h), yh, tcz + rr * math.sin(th_h)])
            t1 = np.array([-math.sin(th_h), 0.0, math.cos(th_h)])   # 切向
            t2 = np.array([0.0, 1.0, 0.0])                          # 轴向
            poly = [self.project(c + rh * (math.cos(a) * t1 + math.sin(a) * t2))
                    for a in np.linspace(0.0, 2 * math.pi, 40)]
            p.setBrush(QBrush(QColor(4, 6, 8)))
            p.setPen(QPen(QColor("#11161a"), 1))
            p.drawPolygon(QPolygonF([QPointF(q[0], q[1]) for q in poly]))
            pen = QPen(QColor("#ffd23f"), 2.6)
            pen.setStyle(Qt.PenStyle.DashLine)
            p.setPen(pen)
            p.setBrush(Qt.BrushStyle.NoBrush)
            poly2 = [self.project(c + (rh + cl) * (math.cos(a) * t1 + math.sin(a) * t2))
                     for a in np.linspace(0.0, 2 * math.pi, 48)]
            p.drawPolygon(QPolygonF([QPointF(q[0], q[1]) for q in poly2]))
            lab_pt = self.project(c + (rh + cl) * t2)
            p.setPen(QPen(QColor("#ffd23f")))
            p.setFont(QFont("Microsoft YaHei UI", 8))
            p.drawText(QPointF(lab_pt[0] + 4, lab_pt[1] - 4),
                       f"Φ{rh*2:g} 孔 · 周围{cl:g}mm 禁熔")
        # ---- 枪头（TCP）与管件表面的间隙 / 防碰撞 ----
        tcx, tcz, tread, ty0, ty1 = tube_geom()
        r_ax = math.hypot(tip[0] - tcx, tip[2] - tcz)
        gap = r_ax - tread
        inside_y = ty0 <= tip[1] <= ty1
        self.gap = gap if inside_y else 999.0
        g_show = 0.0 if abs(self.gap) < 0.05 else self.gap
        self.gap_text = (f"枪头间隙 {g_show:+.1f} mm" if inside_y else "枪头远离工件")
        if inside_y and gap < 0.0:
            s = self.project(tip)
            p.setPen(QPen(QColor(255, 60, 40, 230), 2))
            p.setBrush(QBrush(QColor(255, 60, 40, 70)))
            p.drawEllipse(QPointF(s[0], s[1]), 14, 14)
        if self.laser:
            # 光路从喷嘴内孔射出，汇聚到枪头焦点（TCP），不再越过焦点画到工件里
            s1 = self.project(tip - zdir * 78.0)
            s2 = self.project(tip)
            p.setPen(QPen(QColor(255, 96, 60, 200), 2.4))
            p.drawLine(QPointF(s1[0], s1[1]), QPointF(s2[0], s2[1]))
            p.setBrush(QBrush(QColor(255, 196, 120, 70)))
            p.setPen(Qt.PenStyle.NoPen)
            p.drawEllipse(QPointF(s2[0], s2[1]), 9, 9)
            p.setBrush(QBrush(QColor(255, 240, 190, 235)))
            p.drawEllipse(QPointF(s2[0], s2[1]), 3.2, 3.2)

    def _hud(self, p):
        p.setFont(QFont("Consolas", 8))
        p.setPen(QPen(QColor(SUB)))
        p.drawText(10, 18, "LT1850-D-6   左键旋转 · 右键平移 · 滚轮缩放")
        p.setPen(QPen(QColor(ACCENT)))
        p.drawText(10, 34, f"模式 {self.mode}   坐标系 {self.coord}")
        if self.hud:
            p.setPen(QPen(QColor(ACC2)))
            p.drawText(10, 50, self.hud)
        # 碰撞 / 间隙状态
        gcol = QColor("#ff5a3c") if self.gap < -0.05 else (
            QColor("#e8b04b") if self.gap < 6.0 else QColor("#4fbf6a"))
        if self.gap < -0.05:
            p.setPen(QPen(QColor("#ff5a3c")))
            p.setFont(QFont("Microsoft YaHei UI", 9, QFont.Weight.Bold))
            p.drawText(10, 68, "⚠ 碰撞：" + self.gap_text)
        else:
            p.setPen(QPen(gcol))
            p.setFont(QFont("Consolas", 8))
            p.drawText(10, 66, self.gap_text)
        # 底部 TCP 读数条
        h = self.height()
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QBrush(QColor(6, 12, 18, 205)))
        p.drawRect(0, h - 26, self.width(), 26)
        p.setPen(QPen(QColor(TXT)))
        p.setFont(QFont("Consolas", 9))
        p.drawText(10, h - 9, self.tcp_text)