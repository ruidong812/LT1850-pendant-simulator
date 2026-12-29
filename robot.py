# -*- coding: utf-8 -*-
"""
LT1850-D-6 运动学核心（指数积 PoE）

坐标约定（与控制器一致）：
  基座坐标系   X 向前、Y 向左（右手）、Z 垂直向上
  工具坐标系   Z 沿枪轴向外（枪朝下时 Z 就是垂直向下）
  用户坐标系   在基座里平移+旋转出来的工作坐标系，Z 同样取竖直

关节角对外用「度」。
"""

import math

# 六轴前端激光枪长度（法兰面 → 喷嘴尖，mm）
TOOL_LEN = 300.0

import numpy as np


class Robot:
    def __init__(self):
        self.name = "LT1850-D-6"
        # 连杆 mm（按 LT1850-D-6 样本图：臂展 1850 = a2 900 + a3 800 + d6 152，
        # 肩轴高 d1 567 = 底座 65 + 502）
        self.d1 = 567.0
        self.a2 = 900.0
        self.a3 = 800.0
        self.d6 = 152.0
        # 关节限位 (min, max) deg —— 样本 J2 +120/−60、J3 +60/−130、J5 +30/−215
        self.limits = [(-165.0, 165.0), (-60.0, 120.0), (-130.0, 60.0),
                       (-175.0, 175.0), (-215.0, 30.0), (-360.0, 360.0)]
        # 最大关节速度 deg/s
        self.vmax = [148.0, 148.0, 148.0, 222.0, 222.0, 375.0]

    # ---------------- 基础 ----------------
    def axes(self):
        d1, a2, d4, d6 = self.d1, self.a2, self.a3, self.d6
        wx, tx = a2 + d4, a2 + d4 + d6
        return [
            ((0.0, 0.0, 1.0), (0.0, 0.0, 0.0)),
            ((0.0, -1.0, 0.0), (0.0, 0.0, d1)),
            ((0.0, -1.0, 0.0), (a2, 0.0, d1)),
            ((1.0, 0.0, 0.0), (wx, 0.0, d1)),
            ((0.0, -1.0, 0.0), (wx, 0.0, d1)),
            ((1.0, 0.0, 0.0), (tx, 0.0, d1)),
        ]

    def screws(self):
        out = []
        for w, p in self.axes():
            w = np.asarray(w, float)
            p = np.asarray(p, float)
            out.append((w, -np.cross(w, p)))
        return out

    def home(self):
        M = np.eye(4)
        # 法兰 Z 沿前臂方向，法兰 Y 朝上
        M[:3, 0] = (0.0, 1.0, 0.0)
        M[:3, 1] = (0.0, 0.0, 1.0)
        M[:3, 2] = (1.0, 0.0, 0.0)
        M[:3, 3] = (self.a2 + self.a3 + self.d6, 0.0, self.d1)
        return M

    # ---------------- 正解 ----------------
    def fk(self, q):
        T = np.eye(4)
        for i, (w, v) in enumerate(self.screws()):
            T = T @ exp_screw(w, v, math.radians(q[i]))
        return T @ self.home()

    def link_points(self, q):
        ax = self.axes()
        sc = self.screws()
        T = np.eye(4)
        pts = [T[:3, 3].copy()]
        for i, (w, p) in enumerate(ax):
            pts.append(T[:3, :3] @ np.asarray(p, float) + T[:3, 3])
            T = T @ exp_screw(sc[i][0], sc[i][1], math.radians(q[i]))
        pts.append(self.fk(q)[:3, 3])
        return np.array(pts)

    # ---------------- 雅可比 ----------------
    def jacobian(self, q):
        ax = self.axes()
        sc = self.screws()
        pee = self.fk(q)[:3, 3]
        J = np.zeros((6, 6))
        T = np.eye(4)
        for i, (w, p) in enumerate(ax):
            R, t = T[:3, :3], T[:3, 3]
            w_ = R @ np.asarray(w, float)
            p_ = R @ np.asarray(p, float) + t
            J[:3, i] = np.cross(w_, pee - p_)
            J[3:, i] = w_
            T = T @ exp_screw(sc[i][0], sc[i][1], math.radians(q[i]))
        return J

    # ---------------- 逆解 ----------------
    def _ik_once(self, T_target, q_seed, iters=160, tol=1e-3, step_max=0.12):
        q = np.radians(np.array(q_seed, float))
        lam = 1e-1
        best = float("inf")
        stall = 0
        for _ in range(iters):
            T = self.fk(np.degrees(q))
            ep = T_target[:3, 3] - T[:3, 3]
            er = rot_err(T_target[:3, :3], T[:3, :3])
            if np.linalg.norm(ep) < tol and np.linalg.norm(er) < tol * 1e-2:
                break
            cur = np.linalg.norm(ep) + 250.0 * np.linalg.norm(er)
            if cur < best - 1e-6:
                best, stall = cur, 0
            else:
                stall += 1
                if stall > 40:
                    break
            err = np.hstack([ep, 250.0 * er])
            J = self.jacobian(np.degrees(q))
            Jw = J.copy()
            Jw[3:, :] *= 250.0
            # 直接最小二乘，避免 J^T J 把条件数平方
            dq, *_ = np.linalg.lstsq(Jw, err, rcond=None)
            n = np.linalg.norm(dq)
            if n > step_max:
                dq *= step_max / n
            q = np.radians(clamp_q(np.degrees(q + dq), self.limits))

        qd = wrap_to_seed(np.degrees(q), q_seed, self.limits)
        T = self.fk(qd)
        ep = float(np.linalg.norm(T_target[:3, 3] - T[:3, 3]))
        er = float(np.linalg.norm(rot_err(T_target[:3, :3], T[:3, :3])))
        over = [i + 1 for i, v in enumerate(qd)
                if v < self.limits[i][0] - 0.01 or v > self.limits[i][1] + 0.01]
        ok = ep < 0.05 and er < 5e-3 and not over
        return qd, {"ok": ok, "pos_err": ep, "rot_err": er, "over": over}

    def seed_bank(self):
        """常用站立姿态，用于同一目标求解失败后换分支重试"""
        return [
            [0, 48.5, -75.2, 0, -63.3, 90],
            [0, 45, -45, 0, -90, 0],
            [0, 35, -60, 0, -60, 0],
            [0, 60, -30, 0, -90, 0],
            [0, 20, -70, 0, -70, 0],
            [0, 45, -45, 180, 90, 0],
            [0, 30, -50, -90, -60, 0],
            [0, 0, 0, 0, 0, 0],
        ]

    def solve_ik(self, T_target, q_seed):
        """
        先用当前关节角（示教点动就是这样，一小步一小步走），
        不成功再换备选姿态；成功解里取关节行程最短的一个，避免腕部乱翻。
        """
        q, info = self._ik_once(T_target, q_seed)
        if info["ok"]:
            return q, info

        best = None
        for s in self.seed_bank():
            q2, info2 = self._ik_once(T_target, s)
            if not info2["ok"]:
                continue
            travel = sum(abs(norm180(q2[i] - q_seed[i])) for i in range(6))
            if best is None or travel < best[0]:
                best = (travel, q2, info2)
        if best is not None:
            return best[1], best[2]
        return q, info


# ==================== 矩阵工具 ====================
def exp_screw(w, v, th):
    W = np.array([[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]])
    R = np.eye(3) + math.sin(th) * W + (1 - math.cos(th)) * (W @ W)
    G = np.eye(3) * th + (1 - math.cos(th)) * W + (th - math.sin(th)) * (W @ W)
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = G @ np.asarray(v, float)
    return T


def quat_from_R(R):
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
    else:
        s = math.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    return q / np.linalg.norm(q)


def rot_err(Rd, Rc):
    """Rd 相对 Rc 的旋转向量（axis*angle, rad）"""
    qd, qc = quat_from_R(Rd), quat_from_R(Rc)
    w1, x1, y1, z1 = qd
    # 共轭只取反向量部分，w 保持不变
    w2, x2, y2, z2 = qc[0], -qc[1], -qc[2], -qc[3]
    w = w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2
    x = w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2
    y = w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2
    z = w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2
    if w < 0:
        w, x, y, z = -w, -x, -y, -z
    w = max(-1.0, min(1.0, w))
    th = 2 * math.acos(w)
    s = math.sqrt(max(1 - w * w, 1e-16))
    if s < 1e-8:
        return np.zeros(3)
    return np.array([x, y, z]) / s * th


def clamp_q(q, limits):
    out = []
    for v, (lo, hi) in zip(q, limits):
        out.append(min(max(v, lo), hi))
    return np.array(out, float)


def norm180(a):
    while a > 180:
        a -= 360
    while a <= -180:
        a += 360
    return a


def wrap_to_seed(q, seed, limits):
    """
    关节解回绕：在 ±360 范围内找一个既不超限、又离上一姿态最近的等价角，
    防止正常点动把 J6 一路卷到 360°。
    """
    out = []
    for i, v in enumerate(q):
        lo, hi = limits[i]
        best, bestd = v, abs(v - seed[i])
        for k in (-2, -1, 0, 1, 2):
            cand = v + 360.0 * k
            if lo - 1e-9 <= cand <= hi + 1e-9:
                d = abs(cand - seed[i])
                if d < bestd:
                    best, bestd = cand, d
        out.append(norm180(best) if lo >= -180 and hi <= 180 else best)
    return np.array(out, float)


# ==================== 姿态 ↔ ABC ====================
# R = Rz(C) · Ry(B) · Rx(A)   （A 绕 X、B 绕 Y、C 绕 Z）
def R_to_ABC(R):
    sy = -R[2, 0]
    sy = max(-1.0, min(1.0, sy))
    B = math.asin(sy)
    if abs(sy) < 0.99999:
        A = math.atan2(R[2, 1], R[2, 2])
        C = math.atan2(R[1, 0], R[0, 0])
    else:
        A = math.atan2(-R[1, 2], R[1, 1])
        C = 0.0
    return math.degrees(A), math.degrees(B), math.degrees(C)


def ABC_to_R(A, B, C):
    a, b, c = map(math.radians, (A, B, C))
    Rx = np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])
    Ry = np.array([[math.cos(b), 0, math.sin(b)], [0, 1, 0], [-math.sin(b), 0, math.cos(b)]])
    Rz = np.array([[math.cos(c), -math.sin(c), 0], [math.sin(c), math.cos(c), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def make_T(x, y, z, A, B, C):
    T = np.eye(4)
    T[:3, :3] = ABC_to_R(A, B, C)
    T[:3, 3] = (x, y, z)
    return T


def T_to_pose(T):
    A, B, C = R_to_ABC(T[:3, :3])
    return float(T[0, 3]), float(T[1, 3]), float(T[2, 3]), A, B, C


def trans(x, y, z):
    T = np.eye(4)
    T[:3, 3] = (x, y, z)
    return T


def rotate_axis(axis, deg):
    """绕基座某轴的旋转矩阵（4x4）"""
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    R = np.eye(3)
    if axis == "X":
        R = np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    elif axis == "Y":
        R = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    else:
        R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    T = np.eye(4)
    T[:3, :3] = R
    return T