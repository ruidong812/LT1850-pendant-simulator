# -*- coding: utf-8 -*-
"""
LT1850-D-6 示教器模拟器（Betrun 2.0 版形态）
按《控制系统使用说明书 V2.2022.08》组织界面与功能
"""

import copy
import json
import math
import os
import sys
import time

import numpy as np
from PySide6.QtCore import QPoint, QRect, QSize, Qt, QTimer, Signal
from PySide6.QtGui import (QBrush, QColor, QFont, QLinearGradient, QPainter, QPen,
                           QPolygonF)
from PySide6.QtWidgets import (QApplication, QCheckBox, QComboBox, QDialog,
                               QDialogButtonBox, QDoubleSpinBox, QFormLayout,
                               QFrame, QGridLayout, QHBoxLayout, QLabel,
                               QLineEdit, QListWidget, QListWidgetItem,
                               QMainWindow, QMessageBox, QPushButton, QScrollArea,
                               QSizePolicy, QSlider, QSpinBox, QStackedWidget,
                               QTableWidget, QTableWidgetItem, QTextEdit,
                               QVBoxLayout, QWidget)

import robot as R
from view3d import Viewer, ACC2, ACCENT, SUB, TXT

# 内置示例程序的版本号：改了内置程序就换一个值，老存档下次启动会拿新内置版覆盖
SEED_VER = "2026-12-28e"

# ==================== 配色（Betrun 2.0 白蓝）====================
C_BG = "#e8f2fb"
C_PANEL = "#f8fbff"
C_PANEL2 = "#dcebf9"
C_LINE = "#b7d2e8"
C_HI = "#1b6fc0"
C_WARN = "#c8821a"
C_ERR = "#c0392b"
C_OK = "#1f8f4e"
C_TXT = "#16324a"
C_SUB2 = "#5c7d95"

QSS = f"""
QWidget {{ color: {C_TXT}; font-family: "Microsoft YaHei UI","Microsoft YaHei"; font-size: 12px; }}
QFrame#screen {{ background: {C_BG}; border: 1px solid #8fb4d0; border-radius: 4px; }}
QFrame#card {{ background: {C_PANEL}; border: 1px solid {C_LINE}; border-radius: 3px; }}
QLabel#h {{ color: {C_HI}; font-size: 13px; font-weight: 600; }}
QLabel#cap {{ color: {C_SUB2}; font-size: 11px; }}
QPushButton {{ background: {C_PANEL2}; border: 1px solid {C_LINE}; border-radius: 3px;
               padding: 5px 10px; }}
QPushButton:hover {{ background: #c9e1f6; border-color: #6fa8d4; }}
QPushButton:pressed {{ background: #b3d4ee; }}
QPushButton:checked {{ background: #1b6fc0; border-color: #14538f; color: #ffffff; }}
QPushButton:disabled {{ color: #9db4c6; border-color: #d3e2ef; background: #eef5fb; }}
QPushButton#primary {{ background: {C_HI}; border-color: #14538f; color: #ffffff; font-weight: 600; }}
QPushButton#danger  {{ background: #c0392b; border-color: #8e2a20; color: #ffffff; }}
QPushButton#tile {{ background: #ffffff; border: 1px solid {C_LINE}; border-radius: 5px;
    color: {C_TXT}; }}
QPushButton#tile:hover {{ background: #e3f0fc; border-color: {C_HI}; }}
QComboBox, QLineEdit, QSpinBox, QDoubleSpinBox {{
    background: #ffffff; border: 1px solid {C_LINE}; border-radius: 3px; padding: 3px 6px;
    selection-background-color: #bcd9f2; selection-color: #16324a; }}
QComboBox::drop-down {{ border: none; width: 16px; }}
/* 数值输入框不要右侧上下三角（实拍示教器只有一个可点的数值框） */
QAbstractSpinBox::up-button, QAbstractSpinBox::down-button {{
    width: 0px; height: 0px; border: none; padding: 0px; }}
QAbstractSpinBox {{ padding-right: 6px; }}
QComboBox QAbstractItemView {{ background: #ffffff; border: 1px solid {C_LINE};
    selection-background-color: #cfe4f7; selection-color: #16324a; }}
QTableWidget {{ background: #ffffff; border: 1px solid {C_LINE}; gridline-color: #dbe9f5;
    alternate-background-color: #f4f9fe; }}
QHeaderView::section {{ background: {C_PANEL2}; color: #2a516e; border: none;
    border-right: 1px solid {C_LINE}; border-bottom: 1px solid {C_LINE}; padding: 4px; }}
QTableWidget::item:selected {{ background: #cfe4f7; color: #10344f; }}
QListWidget {{ background: #ffffff; border: 1px solid {C_LINE}; }}
QListWidget::item {{ padding: 4px 6px; }}
QListWidget::item:selected {{ background: #cfe4f7; color: #10344f; }}
QScrollBar:vertical {{ background: #eef5fb; width: 10px; margin: 0; }}
QScrollBar::handle:vertical {{ background: #a9c6dd; min-height: 20px; border-radius: 5px; }}
QScrollBar::add-line, QScrollBar::sub-line {{ height: 0; }}
QCheckBox {{ spacing: 5px; }}
QSlider::groove:horizontal {{ height: 4px; background: #c3d8ea; border-radius: 2px; }}
QSlider::handle:horizontal {{ width: 14px; background: {C_HI}; margin: -6px 0; border-radius: 7px; }}
QTextEdit {{ background: #ffffff; border: 1px solid {C_LINE}; }}
QTabWidget::pane {{ border: 1px solid {C_LINE}; background: {C_PANEL}; }}
QTabBar::tab {{ background: {C_PANEL2}; border: 1px solid {C_LINE}; padding: 4px 12px;
    border-top-left-radius: 3px; border-top-right-radius: 3px; }}
QTabBar::tab:selected {{ background: {C_HI}; color: #ffffff; }}
"""

from model import CATALOG, INSTR_SPEC, Instr, Point, sync_sys_gv


def _ax_idx(name):
    """EJ1~EJ5 → 0~4（附加轴序号；GV236~GV240 对应附加轴0~4 的偏移角度）"""
    s = str(name or "EJ1").upper()
    if s.startswith("EJ") and s[2:].isdigit():
        return max(0, min(4, int(s[2:]) - 1))
    return 0


def describe_gv(p):
    """全局变量指令的简短文字（日志用）"""
    tgt = f"GV_{int(p.get('目标', 0))}" if p.get("目标类型", "GV变量") != "常量" \
        else f"{float(p.get('目标', 0)):g}"
    src = f"GV_{int(p.get('源值', 0))}" if p.get("源类型") == "GV变量" \
        else f"{float(p.get('源值', 0)):g}"
    op = p.get("运算符", "=")
    return f"{tgt} {'=' if op == '=' else '= ' + tgt + ' ' + op} {src}"


# ==================== 物理背景板控件 ====================
class Key(QPushButton):
    """示教器机身上的薄膜物理按键"""

    def __init__(self, parent=None, main="", num="", h=52, w=0, dark=True):
        super().__init__(parent)
        self.setFixedHeight(h)
        if w:
            self.setFixedWidth(w)
        self.setText(main)
        self.sub = ""
        self.num = num
        self.fs = 0
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        f = QFont("Microsoft YaHei UI", 9)
        self.setFont(f)

    def paintEvent(self, e):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        r = self.rect().adjusted(1, 1, -1, -1)
        down = self.isDown() or self.isChecked()
        base = QColor("#3a4550") if down else QColor("#242c34")
        g = QLinearGradient(0, 0, 0, self.height())
        g.setColorAt(0, base.lighter(118))
        g.setColorAt(1, base.darker(112))
        p.setBrush(QBrush(g))
        p.setPen(QPen(QColor("#4d5b68" if down else "#151b21"), 1))
        p.drawRoundedRect(r, 7, 7)
        p.setPen(QPen(QColor("#e9f2f7" if not down else "#bfe4ff")))
        fs = self.fs or (15 if len(self.text()) <= 2 else (12 if len(self.text()) <= 4 else 10))
        p.setFont(QFont("Microsoft YaHei UI", fs, QFont.Weight.Bold))
        if self.sub:
            p.drawText(QRect(r.x(), r.y() + 10, r.width(), 20),
                       Qt.AlignmentFlag.AlignCenter, self.text())
            p.setPen(QPen(QColor("#8ba0b0")))
            p.setFont(QFont("Consolas", 7))
            p.drawText(QRect(r.x(), r.y() + 30, r.width(), 14),
                       Qt.AlignmentFlag.AlignCenter, self.sub)
        else:
            p.drawText(r, Qt.AlignmentFlag.AlignCenter, self.text())
        if self.num:
            p.setPen(QPen(QColor("#93a7b6")))
            p.setFont(QFont("Consolas", 7))
            p.drawText(QRect(r.x(), r.bottom() - 12, r.width() - 3, 11),
                       Qt.AlignmentFlag.AlignRight, self.num)
        p.end()


class ModeSwitch(QWidget):
    """1 号：模式转换开关（手动 / 自动）"""
    toggled = Signal(str)

    def __init__(self):
        super().__init__()
        self.setFixedSize(92, 52)
        self.mode = "manual"
        self.setCursor(Qt.CursorShape.PointingHandCursor)

    def mousePressEvent(self, e):
        self.mode = "auto" if self.mode == "manual" else "manual"
        self.toggled.emit(self.mode)
        self.update()

    def paintEvent(self, e):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        p.setPen(QPen(QColor("#2a3742")))
        p.setFont(QFont("Microsoft YaHei UI", 7))
        p.drawText(QRect(0, 34, 46, 14), Qt.AlignmentFlag.AlignCenter, "手动")
        p.drawText(QRect(46, 34, 46, 14), Qt.AlignmentFlag.AlignCenter, "自动")
        cx, cy, r = 24, 26, 15
        p.setBrush(QBrush(QColor("#1d242c")))
        p.setPen(QPen(QColor("#0f1419"), 1))
        p.drawEllipse(QPoint(cx, cy), r, r)
        p.setBrush(QBrush(QColor("#c8ced4")))
        p.drawEllipse(QPoint(cx, cy), r - 5, r - 5)
        ang = -0.6 if self.mode == "manual" else 0.6
        ln = 13
        p.setPen(QPen(QColor("#414d58"), 5, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        p.drawLine(QPoint(cx, cy), QPoint(int(cx - math.sin(ang) * ln * 1.6),
                                          int(cy - math.cos(ang) * ln)))
        p.setPen(QPen(QColor(C_HI if self.mode == "manual" else C_WARN)))
        p.setFont(QFont("Microsoft YaHei UI", 8, QFont.Weight.DemiBold))
        p.drawText(QRect(46, 6, 46, 16), Qt.AlignmentFlag.AlignCenter,
                   "手动" if self.mode == "manual" else "自动")


class EStop(QWidget):
    toggled = Signal(bool)

    def __init__(self):
        super().__init__()
        self.setFixedSize(76, 62)
        self.down = False
        self.setCursor(Qt.CursorShape.PointingHandCursor)

    def mousePressEvent(self, e):
        self.down = not self.down
        self.toggled.emit(self.down)
        self.update()

    def paintEvent(self, e):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        p.setBrush(QBrush(QColor("#e0b100")))
        p.setPen(QPen(QColor("#8a6d00"), 1))
        p.drawEllipse(QRect(6, 2, 64, 58))
        p.setBrush(QBrush(QColor("#8f1b1b") if self.down else QColor("#c8281f")))
        p.setPen(QPen(QColor("#5c0f0f"), 1))
        p.drawEllipse(QRect(13, 6, 50, 46))
        p.setBrush(QBrush(QColor(255, 255, 255, 40)))
        p.setPen(Qt.PenStyle.NoPen)
        p.drawEllipse(QRect(21, 11, 20, 14))
        p.setPen(QPen(QColor("#fff")))
        p.setFont(QFont("Microsoft YaHei UI", 7, QFont.Weight.Bold))
        p.drawText(QRect(13, 40, 50, 14), Qt.AlignmentFlag.AlignCenter, "急停" if not self.down else "已拍下")
        p.end()


class FloatBox(QFrame):
    """图 3.13  2.0 版示教器手动示教浮动框"""

    def __init__(self, app, parent=None):
        super().__init__(parent if parent is not None else app)
        self.app = app
        self.setObjectName("card")
        self.setStyleSheet(
            "QFrame#card{background:#f8fbff;border:1px solid #7ba7c8;border-radius:4px;}")
        v = QVBoxLayout(self)
        v.setContentsMargins(8, 4, 8, 6)
        v.setSpacing(4)

        hd = QHBoxLayout()
        t = QLabel("手动示教")
        t.setStyleSheet(f"color:{ACC2};font-weight:600;")
        hd.addWidget(t)
        hd.addStretch(1)
        cls = QPushButton("×")
        cls.setFixedSize(18, 16)
        cls.setStyleSheet("QPushButton{border:none;background:transparent;color:#8fa7b5;}"
                          "QPushButton:hover{color:#e05a5a;}")
        cls.clicked.connect(app.enable_off)
        hd.addWidget(cls)
        v.addLayout(hd)

        top = QHBoxLayout()
        top.addWidget(QLabel("示教速度"))
        self.sld = QSlider(Qt.Orientation.Horizontal)
        self.sld.setRange(1, 100)
        self.sld.setValue(app.speed)
        self.sld.setFixedWidth(120)
        self.sld.valueChanged.connect(app.set_speed)
        top.addWidget(self.sld)
        self.lab_spd = QLabel(f"{app.speed}%")
        self.lab_spd.setFixedWidth(34)
        top.addWidget(self.lab_spd)
        self.cb_ext = QCheckBox("扩展轴")
        self.cb_ext.toggled.connect(app.set_ext)
        top.addWidget(self.cb_ext)
        self.cb_acc = QCheckBox("精确到位")
        top.addWidget(self.cb_acc)
        top.addStretch(1)
        v.addLayout(top)

        mid = QHBoxLayout()
        mid.addWidget(QLabel("操作类型"))
        self.cmb_coord = QComboBox()
        self.cmb_coord.addItems(["关节运动", "基坐标系", "用户坐标系", "工具坐标系"])
        self.cmb_coord.currentTextChanged.connect(app.set_coord)
        mid.addWidget(self.cmb_coord)
        mid.addWidget(QLabel("工具"))
        self.cmb_tool = QComboBox()
        self.cmb_tool.currentIndexChanged.connect(app.set_tool)
        mid.addWidget(self.cmb_tool)
        mid.addWidget(QLabel("用户"))
        self.cmb_uf = QComboBox()
        self.cmb_uf.currentIndexChanged.connect(app.set_uframe)
        mid.addWidget(self.cmb_uf)
        mid.addStretch(1)
        v.addLayout(mid)

        g = QGridLayout()
        g.setHorizontalSpacing(8)
        g.setVerticalSpacing(1)
        self.lab_j = [QLabel("J%d  0.0" % (i + 1)) for i in range(6)]
        for i, lab in enumerate(self.lab_j):
            lab.setFont(QFont("Consolas", 9))
            lab.setMinimumWidth(96)
            g.addWidget(lab, 0, i)
        self.lab_ej = QLabel("EJ1  0.0")
        self.lab_ej.setFont(QFont("Consolas", 9))
        self.lab_ej.setMinimumWidth(110)
        self.lab_ej.setStyleSheet(f"color:{ACC2}")
        g.addWidget(self.lab_ej, 0, 6)
        g.setColumnStretch(7, 1)
        self.lab_tcp = QLabel()
        self.lab_tcp.setFont(QFont("Consolas", 9))
        self.lab_tcp.setStyleSheet(f"color:{C_HI}")
        g.addWidget(self.lab_tcp, 1, 0, 1, 7)
        self.lab_fl = QLabel()
        self.lab_fl.setFont(QFont("Consolas", 9))
        self.lab_fl.setStyleSheet(f"color:{C_SUB2}")
        g.addWidget(self.lab_fl, 2, 0, 1, 7)
        v.addLayout(g)
        self.setFixedHeight(146)

    def refresh(self):
        a = self.app
        self.lab_spd.setText(f"{a.speed}%")
        if self.sld.value() != a.speed:
            self.sld.setValue(a.speed)
        for i, lab in enumerate(self.lab_j):
            lab.setText(f"J{i + 1} {a.q[i]:7.1f}")
        self.lab_ej.setText(f"EJ1 {a.ej[0]:8.1f}")
        x, y, z, A, B, C = R.T_to_pose(a.tcp_T())
        self.lab_tcp.setText(f"TCP  X{x:8.1f} Y{y:8.1f} Z{z:8.1f}  A{A:6.1f} B{B:6.1f} C{C:6.1f}")
        F = a.rb.fk(a.q)
        x, y, z, A, B, C = R.T_to_pose(F)
        self.lab_fl.setText(f"法兰 X{x:8.1f} Y{y:8.1f} Z{z:8.1f}  A{A:6.1f} B{B:6.1f} C{C:6.1f}")


class Pendant(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("LT1850-D-6 示教器模拟器 · 博创 Betrun 2.0 · 尔必地机器人")
        self.setStyleSheet(QSS)
        scr = QApplication.primaryScreen().availableGeometry()
        self.W = min(1350, scr.width() - 16)
        self.H = min(690, scr.height() - 46)
        self.resize(self.W, self.H)
        self.move(scr.x() + (scr.width() - self.W) // 2, scr.y() + 2)

        # ---------------- 状态 ----------------
        self.rb = R.Robot()
        self.q = [0.0, 54.7, -63.3, 0.0, -81.4, 90.0]   # 原点位姿，枪尖在工件中部正上方
        self.ej = [0.0, 0.0]
        self.ej_run = [None, None]          # (sign, rpm)
        self.mode = "manual"
        self.estop = False
        self.enable = False
        self.speed = 10
        self.coord = "关节运动"
        self.tool_id = 0
        self.uframe_id = 0
        self.ext = False
        self.exact = False
        self.stepback_en = True
        self.user = "管理员"
        self.user_name = "admin"
        self.fkeys = {i: "无" for i in range(6)}

        self.points = {}
        self.programs = {}
        self.prog_kind = {}           # 程序名 -> 基础程序 / 模块化程序 / 摆弧 / 协同 …
        self.new_prog_kind = "基础程序"  # 本次「新建」要建的是哪一类
        self.packs = {}               # 工艺包/功能包：kind -> {名称: {params, note}}
        self.pack_edit = None         # (kind, 名称) 详情编辑中
        self.cur_prog = None
        self.gv = [0.0] * 1000
        self.gv_note = {}             # GV 备注（全局变量页「备注」列）
        self._gv_warned = set()       # 赋值式超 3 个值的告警去重
        self.io_y = [0] * 18
        self.io_x = [0] * 20
        self.io_m = [0] * 500          # PLC 继电器 M0~M499（与 PLC操作 M序号 一致）
        self.ad = [0.0] * 4
        self.io_note_y = {8: "激光", 9: "保护气", 14: "送粉"}
        # 工具坐标系约定：原点在枪尖，+Z 朝上（+Z 上升 / -Z 下降）
        self.tools = {0: ["t0", 0.0, 0.0, R.TOOL_LEN, 180.0, 0.0, 0.0],
                      1: ["t1_熔覆头", 0.0, 0.0, R.TOOL_LEN, 180.0, 0.0, 0.0]}
        self.uframes = {0: ["u0_基座", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}
        self.oplog = []
        self.alarms = []
        self.weaving = False
        self.weave_cfg = {}

        # 程序校验 / 编程菜单选项 / 偏移指令暂存
        self.dirty = set()            # 引用点被改动、待【校验】的程序名
        self.hide_remark = False      # 菜单：隐藏程序备注列
        self.curve_start = "自动"     # 菜单：设置曲线起点
        self.auto_point_ref = True    # 菜单：自动创建点
        self.off_pending = None       # 偏移指令 -> 下一条曲线
        self.off_zone = None          # 区间偏移 / 轮廓偏移生效中的偏移量
        self.off_rot = 0.0            # 轮廓偏移旋转量（GV205）

        # 运行引擎
        self.run_state = "idle"      # idle / running / paused / stopped
        self.free_move = False       # 点动类运动（运行至点/零点/单条曲线），不推进程序计数器
        self.pc = 0
        self.loop_stack = []
        self.cur_motion = None
        self.path_q = []             # 圆弧插补路点队列
        self.cur_wait = None
        self.cur_ej = None
        self.ej_bg = None            # 后台执行的附加轴转动（不阻塞程序）
        self.history = []
        self.cycle_done = 0
        self.run_cfg = {"speed": 50, "times": 1, "mode": "单次运动"}

        self._build()
        self._seed_data()
        self.load_user_data()          # 读回上次手动建的程序 / 点 / 工具 / 全局变量
        # 内置示例程序改过版：存档里还是老版本时，用新内置版刷新这一条，
        # 免得为了"看到新程序"还要手动删 user_data.json
        if getattr(self, "_store_ver", "") != SEED_VER and "管件弓形横线往复" in self.programs:
            self._seed_bow_line_prog()
            self.log("内置「管件弓形横线往复」已更新到最新版")
        self._refresh_all()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(30)
        self.t_clock = 0
        # 自动存档：任何改动最多 4 秒后落盘，关窗时再存一次
        self.save_timer = QTimer(self)
        self.save_timer.timeout.connect(self.save_user_data)
        self.save_timer.start(4000)

    # ==================== 本地存档 ====================
    def _store_path(self):
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), "user_data.json")

    def _jsonable(self, v):
        if isinstance(v, (np.floating, np.integer)):
            return v.item()
        if isinstance(v, (list, tuple)):
            return [self._jsonable(x) for x in v]
        if isinstance(v, dict):
            return {str(k): self._jsonable(x) for k, x in v.items()}
        return v

    def save_user_data(self, path=None):
        """把程序 / 点 / 工具 / 用户坐标系 / 工艺包 / 全局变量存到 user_data.json"""
        try:
            data = {
                "version": 1,
                "seedver": SEED_VER,
                "programs": {nm: [{"cat": i.cat, "kind": i.kind,
                                   "p": self._jsonable(i.p),
                                   "remark": getattr(i, "remark", "")}
                                  for i in rows]
                             for nm, rows in self.programs.items()},
                "prog_kind": dict(self.prog_kind),
                "points": {str(k): {"name": p.name, "q": self._jsonable(list(p.q)),
                                    "tool": int(getattr(p, "tool", 0))}
                           for k, p in self.points.items()},
                "tools": {str(k): self._jsonable(v) for k, v in self.tools.items()},
                "uframes": {str(k): self._jsonable(v) for k, v in self.uframes.items()},
                "packs": self._jsonable(self.packs),
                "gv": self._jsonable(list(self.gv)),
                "gv_note": {str(k): v for k, v in self.gv_note.items()},
                "hole_map": self._jsonable(self.hole_map),
                "cur_prog": self.cur_prog,
            }
            tmp = (path or self._store_path()) + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump(data, f, ensure_ascii=False, indent=1)
            os.replace(tmp, path or self._store_path())
        except Exception as e:
            self.log(f"存档失败：{e}")

    def load_user_data(self, path=None):
        """开机读存档：基础程序/点/工具等以存档为准，内置示例程序仍保留"""
        p = path or self._store_path()
        if not os.path.exists(p):
            return
        try:
            with open(p, "r", encoding="utf-8") as f:
                d = json.load(f)
        except Exception as e:
            self.log(f"读存档失败（用内置示例）：{e}")
            return
        try:
            self._store_ver = str(d.get("seedver", "") or "")
            for nm, rows in (d.get("programs") or {}).items():
                arr = []
                for r in rows:
                    ins = Instr(r.get("cat", "运动指令"), r.get("kind", ""),
                                dict(r.get("p") or {}))
                    ins.remark = r.get("remark", "") or ""
                    arr.append(ins)
                self.programs[nm] = arr
            self.prog_kind.update(d.get("prog_kind") or {})
            for k, v in (d.get("points") or {}).items():
                self.points[int(k)] = Point(int(k), v.get("name", "点"),
                                            list(v.get("q") or [0] * 6),
                                            int(v.get("tool", v.get("kind", 0))))
            for k, v in (d.get("tools") or {}).items():
                self.tools[int(k)] = list(v)
            for k, v in (d.get("uframes") or {}).items():
                self.uframes[int(k)] = list(v)
            if isinstance(d.get("packs"), dict):
                self.packs = d["packs"]
            gv = d.get("gv")
            if isinstance(gv, list):
                for i, x in enumerate(gv[:len(self.gv)]):
                    self.gv[i] = float(x)
            self.gv_note.update({int(k): v for k, v in (d.get("gv_note") or {}).items()})
            if isinstance(d.get("hole_map"), dict):
                self.hole_map.update(d["hole_map"])
            self.log(f"已读回存档：{len(self.programs)} 个程序 / {len(self.points)} 个点")
        except Exception as e:
            self.log(f"存档内容异常，已忽略部分：{e}")

    def closeEvent(self, ev):
        try:
            self.save_user_data()
        except Exception:
            pass
        super().closeEvent(ev)

    # ==================== 数据 ====================
    def _seed_data(self):
        self.points[1] = Point(1, "原点", [0.0, 54.7, -63.3, 0, -81.4, 90], 1)
        self.points[2] = Point(2, "熔覆起点", [-12.9, 52.3, -59.2, 0, -83.0, 77.1], 1)
        self.points[3] = Point(3, "熔覆终点", [12.9, 52.3, -59.2, 0, -83.0, 102.9], 1)

        self.hole_map = {}
        self._seed_hole_prog()
        self._seed_hole_multi_prog()
        # 孔 Φ30 版：枪头定位点在孔的最左边（EJ1 先摆到 85.5°），让开 4mm → 空心 Φ38
        self._seed_hole_multi_prog(name="管件整圈多道_避孔Φ30", r=15.0, clear=4.0,
                                   step=2.0, n_pass=30, start_ej=85.5, hole_deg=90.0,
                                   pt_name="Φ30孔最左起点")

        # 圆弧演示：管顶正上方 35mm，起 130° → 经 90° → 终 50°（三点插补）
        self._seed_arc_demo()

        # 半圆多道焊：焊道宽 4mm、搭接 1mm（步距 3mm）、5 道贴在管面上
        self._seed_bead_prog()

        # 弓形焊：EJ1 往返各 20°，中间横向偏 6mm
        self._seed_bow_prog()

        # 管面螺旋方形：附加轴不动，在近平面处走方螺旋
        self._seed_spiral_prog()

        # 用户手写的方螺旋循环版（逐行还原）
        self._seed_user_spiral()

        # 弓形横线往复：沿用户坐标系 +Y 焊 2cm，EJ1 转 1° 同时 +Y 进 2mm，往返 20 条
        # （放在最后，保证「弓形起点」拿到不与前面种子点冲突的点号）
        self._seed_bow_line_prog()

        self.cur_prog = "管件熔覆_避孔示例"
        for _nm in list(self.programs):
            self.prog_kind.setdefault(_nm, "基础程序")
        self.log("系统上电，控制器 V4.09.07 / 示教器 V2.37.12 就绪")

    def _seed_hole_multi_prog(self, name="管件整圈多道_避孔", r=8.0, clear=4.0,
                              step=2.0, n_pass=17, start_ej=0.0, hole_deg=90.0,
                              pt_name="多道起点"):
        """「管件整圈多道_避孔」：EJ1 一圈一圈转，每圈 360 走一道焊道，道间沿管轴
        压 2mm（焊道宽 4mm），道数 n_pass 覆盖管轴 n_pass*2 宽；孔周围 clear 不熔覆。
        变量口径：GV32 步距（唯一）、GV236 每步转角（EJ1 与 GV10 共用）、
        GV200~205 偏移量；GV44 = GV46²、GV45 = 半径×π/180（都由 GV46/GV47 算出）。
        判断用平方和：弧长² + dy² < GV46² 就算进禁区（GV46 = 孔半径 + 让开 + 半道宽），
        所以焊道边缘正好停在 Φ(2*(r+clear)) 上。
        start_ej：开焊前先把 EJ1 正转多少度（把孔的最左边缘转到枪下，0=不转）。"""
        import view3d

        tcx, tcz, rad, _y0, _y1 = view3d.tube_geom()
        self.hole = {"th": 0.0, "y": 0.0, "r": float(r), "clear": float(clear)}
        self.bead_w = 4.0

        y0 = -(n_pass - 1) / 2.0 * step          # 首道 y（对称分布，孔在中间）
        arc_deg = rad * math.pi / 180.0          # 每 1° 弧长（R=190 → 3.316mm）
        r_allow = float(r) + float(clear) + 2.0  # 焊道中心允许半径
        hole_gap = hole_deg - start_ej            # 起点到孔心的转角(°)

        pid = max(list(self.points.keys()) + [0]) + 1
        T = R.make_T(tcx, y0, tcz + rad + 15.0 + R.TOOL_LEN, -180.0, 0.0, 0.0)
        q, info = self.rb.solve_ik(T, list(self.q))
        if not info["ok"]:
            self.log("整圈多道起点逆解失败，跳过")
            return
        self.points[pid] = Point(pid, pt_name, q, 1)

        rows = []

        def add(ins, note):
            ins.remark = note
            rows.append(ins)

        def elseif(gid, op, val):
            return Instr("逻辑指令", "ELSE IF",
                         {"左值": "GV变量", "变量号": gid, "比较符": op,
                          "右值": "GV变量", "比较值": val})

        add(self._gva(32, step), "GV32：道间步距 %gmm —— 全程序只在这里设一次" % step)
        add(self._gva(200, 0.0), "GV200：ΔX = 0")
        add(self._gva_op(201, "=", 32, "变量"), "GV201：ΔY = GV32（沿管轴压 2mm，改 GV32 一处即同步）")
        add(self._gva(202, 0.0), "GV202：ΔZ = 0")
        add(self._gva(203, 0.0), "GV203：ΔA = 0")
        add(self._gva(204, 0.0), "GV204：ΔB = 0")
        add(self._gva(205, 0.0), "GV205：ΔC = 0（GV200~205 每道都要归零，否则沿用上次残留）")
        add(self._gva(236, 1.0), "GV236：EJ1 每步转角 1°（附加轴偏移“角度来源=全局变量”读 GV236）")
        add(self._gva(10, 0), "GV10：本道累计转角(°)，每道开始清零")
        add(self._gva(12, 360), "GV12：整圈 360°")
        add(self._gva(17, 180.0), "GV17：半圈 180°（角差 0/360 回绕用）")
        add(self._gva(13, hole_gap),
            "GV13：从起点转到孔心要转 %.1f°（孔在 +X 侧，枪在管顶=90°）" % hole_gap)
        add(self._gva(31, n_pass), "GV31：焊道道数 %d 道" % n_pass)
        add(self._gva(33, 0), "GV33：已焊道数计数")
        add(self._gva(40, y0),
            "GV40：当前道 y 起点 %gmm（必须等于起点点的 Y，换孔要一起改）" % y0)
        add(self._gva(43, 0.0), "GV43：当前道的轴向偏距平方 dy²")
        add(self._gva(46, r_allow),
            "GV46：允许半径 %gmm = 孔半径%g + 让开%g + 半道宽2（换孔只改这一个）"
            % (r_allow, float(r), float(clear)))
        add(self._gva_op(44, "=", 46, "变量"), "GV44 = GV46")
        add(self._gva_op(44, "*=", 44, "变量"), "GV44 = GV46²（允许距离平方，避免手算平方）")
        add(self._gva(47, float(rad)), "GV47：管件外半径 %gmm（换管只改这一个）" % rad)
        add(self._gva_op(45, "=", 47, "变量"), "GV45 = 管件半径")
        add(self._gva_op(45, "*=", arc_deg / float(rad) if rad else 0.0174533, "常量"),
            "GV45 = 半径 × π/180 = 每 1° 弧长 %gmm" % arc_deg)

        add(Instr("运动指令", "曲线-关节", {"运动至点": pid, "速度": 300}),
            "关节运动到起点（管顶 y=%g、枪竖离面 15mm）—— 换管换孔必须先重示教这个点" % y0)
        if start_ej:
            add(self._ej("正向", float(start_ej), 30),
                "EJ1 先正转 %g°：把孔的最左边缘（孔半径 %gmm ≈ %.1f° 弧长）转到枪正下方，"
                "所以枪头定位点就是孔的最左边" % (start_ej, float(r), float(r) / arc_deg))
        add(Instr("基础指令", "输出", {"输出端口号": "Y9", "输出电平值": 1}),
            "Y9=1 开保护气")
        add(Instr("基础指令", "输出", {"输出端口号": "Y14", "输出电平值": 1}),
            "Y14=1 开送粉")
        add(Instr("基础指令", "延时", {"参数类型": "常量", "时长": 2500}),
            "延时 2500ms 等气粉稳定")

        add(self._while(33, "<", 31, right_gv=True),
            "外层循环：一道一圈，焊满 GV31 道")
        add(Instr("基础指令", "输出", {"输出端口号": "Y14", "输出电平值": 1}),
            "本道开送粉（偏移到位后再开）")
        add(self._gva(10, 0), "本道转角清零")
        add(self._gva_op(43, "=", 40, "变量"), "GV43 = 当前道 y")
        add(self._gva_op(43, "*=", 43, "变量"), "GV43 = y²（轴向偏距平方）")

        add(self._while(10, "<", 12, right_gv=True), "内层循环：本道转满 360°")
        add(self._gva_op(16, "=", 10, "变量"), "GV16 = 当前累计转角")
        add(self._gva_op(16, "-=", 13, "变量"), "减去孔角，得到角差（带符号）")
        add(self._if(16, ">", 17, right_gv=True), "角差 > 180°：说明跨过了接缝")
        add(self._gva_op(16, "-=", 12, "变量"), "角差 −= 360，折到 (−180, 180]")
        add(Instr("逻辑指令", "END_IF", {}), "回绕结束")
        add(self._if(16, "<", -180.0), "角差 < −180°：接缝另一侧")
        add(self._gva_op(16, "+=", 12, "变量"), "角差 += 360，折回 (−180, 180]")
        add(Instr("逻辑指令", "END_IF", {}), "回绕结束")
        add(self._if(16, "<", 0), "角差为负（还没转到孔）")
        add(self._gva_op(16, "*=", -1), "×(−1) 取绝对值")
        add(Instr("逻辑指令", "END_IF", {}), "角差已取正")
        add(self._gva_op(16, "*=", 45, "变量"), "角差×每度弧长 = 弧长(mm)")
        add(self._gva_op(16, "*=", 16, "变量"), "再×自身 = 弧长²")
        add(self._gva_op(16, "+=", 43, "变量"), "加上 dy² = 到孔心距离²")
        add(self._if(16, "<", 44, right_gv=True),
            "到孔心距离² < %g² 就关光：焊道边缘正好停在 Φ%g 上"
            % (r_allow, 2 * (float(r) + float(clear))))
        add(Instr("基础指令", "输出", {"输出端口号": "Y8", "输出电平值": 0}),
            "关激光（孔周围 4mm 不熔覆）")
        add(Instr("基础指令", "输出", {"输出端口号": "Y14", "输出电平值": 0}),
            "关送粉，别往孔里堆粉")
        add(Instr("逻辑指令", "ELSE", {}), "否则：正常熔覆段")
        add(Instr("基础指令", "输出", {"输出端口号": "Y8", "输出电平值": 1}),
            "开激光")
        add(Instr("基础指令", "输出", {"输出端口号": "Y14", "输出电平值": 1}),
            "开送粉")
        add(Instr("逻辑指令", "END_IF", {}), "分支结束")
        add(Instr("运动指令", "附加轴偏移",
                  {"序号": "EJ1", "偏移模式": "角度", "方向": "正向",
                   "速度": 30, "角度来源": "全局变量", "旋转角度": "GV_236",
                   "后台执行": False}),
            "EJ1 正向转 GV236（1°），30°/s")
        add(self._gva_op(10, "+=", 236, "变量"), "累计转角 += GV236（与 EJ1 同步）")
        add(Instr("逻辑指令", "END_WHILE", {}), "本道走满 360° 退出内层循环")

        add(Instr("基础指令", "输出", {"输出端口号": "Y8", "输出电平值": 0}),
            "本道结束关激光")
        add(Instr("基础指令", "输出", {"输出端口号": "Y14", "输出电平值": 0}),
            "本道结束关送粉")
        add(self._gva_op(33, "+=", 1), "已焊道数 +1")
        add(self._if(33, "<", 31, right_gv=True), "还有下一道才偏移：最后一道焊完不再多走 2mm")
        add(self._pose_off(), "位姿偏移：沿管轴 +Y 进 GV201（=GV32=2mm），换下一道")
        add(self._gva_op(40, "+=", 32, "变量"), "记录当前道 y += 2mm（不与上道叠加）")
        add(Instr("逻辑指令", "END_IF", {}), "偏移结束")
        add(Instr("逻辑指令", "END_WHILE", {}), "焊满道数退出外层循环（末道晃到 y=%g，不外溢）"
            % (y0 + (n_pass - 1) * step))
        add(Instr("基础指令", "输出", {"输出端口号": "Y8", "输出电平值": 0}),
            "全部结束：关激光")
        add(Instr("基础指令", "输出", {"输出端口号": "Y14", "输出电平值": 0}),
            "关送粉")
        add(Instr("基础指令", "输出", {"输出端口号": "Y9", "输出电平值": 0}),
            "关保护气")

        self.programs[name] = rows
        self.hole_map[name] = dict(self.hole)

    def _seed_arc_demo(self):
        """「圆弧演示」：管顶正上方 35mm，130°→90°→50°，三点画圆弧"""
        import view3d

        tcx, tcz, tread, _ty0, _ty1 = view3d.tube_geom()
        r_arc = tread + 35.0
        info3 = [("圆弧起点", 130.0), ("圆弧中间点", 90.0), ("圆弧终点", 50.0)]
        ids = []
        qseed = list(self.q)
        for name, ang in info3:
            th = math.radians(ang)
            tip = np.array([tcx, 0.0, tcz]) + r_arc * np.array(
                [math.cos(th), 0.0, math.sin(th)])
            T = R.make_T(tip[0], tip[1], tip[2] + 300.0, -180.0, 0.0, 0.0)
            q, ok = self.rb.solve_ik(T, qseed)
            if not ok["ok"]:
                return
            qseed = list(q)
            pid = max(list(self.points.keys()) + [0]) + 1
            self.points[pid] = Point(pid, name, q, 0)
            ids.append(pid)
        if len(ids) != 3:
            return
        rows = [Instr("运动指令", "曲线-速度",
                      {"运动类型": "直线运动", "运动至点": ids[0],
                       "速度": 300, "平滑比": 0})]
        arc = Instr("运动指令", "曲线-速度",
                    {"运动类型": "圆弧运动", "起点": ids[0], "中间点": ids[1],
                     "终点": ids[2], "速度": 200, "平滑比": 0})
        arc.remark = "三点圆弧：起点→中间点→终点"
        rows.append(arc)
        self.programs["圆弧演示"] = rows

    def _seed_bead_prog(self):
        """「管件半圆多道焊」：枪头停在管顶，EJ1 回转 180° 扫出半圆焊道
        焊道宽 4mm、搭接 1mm（步距 3mm）、5 道；枪体全程垂直，离面 15mm"""
        import view3d

        tcx, tcz, tread, _ty0, _ty1 = view3d.tube_geom()
        stand = 15.0                          # 枪口离管面 15mm
        r_surf = tread + stand
        w_bead, overlap = 4.0, 1.0
        step = w_bead - overlap
        n_pass = 5
        sweep, spd = 180.0, 5.0          # 5 r/min ≈ 30°/s，半圈约 6s
        self.bead_w = w_bead

        def mk(name, y):
            tip = np.array([tcx, y, tcz + r_surf])       # 管顶正上方
            T = R.make_T(tip[0], tip[1], tip[2] + 300.0, -180.0, 0.0, 0.0)
            q, info = self.rb.solve_ik(T, list(self.q))
            if not info["ok"]:
                return None
            pid = max(list(self.points.keys()) + [0]) + 1
            self.points[pid] = Point(pid, name, q, 0)
            return pid

        def ej(direction, ang, v):
            return Instr("运动指令", "附加轴偏移",
                         {"序号": "EJ1", "偏移模式": "角度", "方向": direction,
                          "速度": v, "角度来源": "常量", "旋转角度": ang,
                          "后台执行": False})

        def gva(gid, val):
            return Instr("基础指令", "全局变量",
                         {"变量序号": gid, "运算符号": "=", "赋值": val})

        def pose_off():
            # 实拍参数区：坐标系类型 / 数据源 / 曲线类型 / 期望速度 + 六偏移；
            # 数据源=全局变量 时固定取 GV200~GV205 = X/Y/Z/A/B/C
            return Instr("偏移指令", "位姿偏移",
                         {"坐标系类型": "基坐标系", "数据源": "全局变量",
                          "X轴偏移量": 0.0, "Y轴偏移量": 0.0,
                          "Z轴偏移量": 0.0, "A偏移量": 0.0, "B偏移量": 0.0,
                          "C偏移量": 0.0, "曲线类型": "直线运动",
                          "期望速度": 200})

        rows = []
        # 偏移量全部走全局变量：GV200~205 依次为 ΔX/ΔY/ΔZ/ΔA/ΔB/ΔC
        rows += [gva(200, 0.0), gva(201, -(n_pass - 1) / 2.0 * step),
                 gva(202, 0.0), gva(203, 0.0), gva(204, 0.0), gva(205, 0.0)]

        pid0 = mk("管顶点", 0.0)
        if pid0 is None:
            self.log("管顶基准点求解失败，跳过")
            return
        base = Instr("运动指令", "曲线-速度",
                     {"运动类型": "直线运动", "运动至点": pid0,
                      "速度": 300, "平滑比": 0})
        base.remark = f"半圆多道焊：焊道宽{w_bead:.0f}mm，压{overlap:.0f}mm，共{n_pass}道"
        rows.append(base)
        rows.append(pose_off())               # 按 GV201=-6 先偏到第一道
        rows.append(gva(201, step))           # 之后每道沿 +Y 进 step

        for i in range(n_pass):
            rows.append(Instr("基础指令", "输出",
                              {"输出端口号": "Y8", "输出电平值": 1}))
            rows.append(ej("正向" if i % 2 == 0 else "负向", sweep, spd))
            rows.append(Instr("基础指令", "输出",
                              {"输出端口号": "Y8", "输出电平值": 0}))
            if i < n_pass - 1:
                rows.append(pose_off())        # 按 GV201=+3 进下一道
        if rows:
            self.programs["管件半圆多道焊"] = rows

    # ---------- 弓形程序用的小构造器 ----------
    def _gva(self, gid, val):
        return Instr("基础指令", "全局变量",
                     {"变量序号": gid, "运算符号": "=", "赋值": val})

    def _gva_op(self, gid, op, val, src="常量"):
        expr = val
        if src == "变量":
            expr = f"GV_{int(val)}"
        elif src == "GVA":
            expr = f"GVA({int(val)})"
        return Instr("基础指令", "全局变量",
                     {"变量序号": gid, "运算符号": op, "赋值": expr})

    def _while(self, gid, op, val, right_gv=False):
        return Instr("逻辑指令", "WHILE",
                     {"左值": "GV变量", "变量号": gid, "比较符": op,
                      "右值": "GV变量" if right_gv else "常量", "比较值": val})

    def _if(self, gid, op, val, right_gv=False):
        return Instr("逻辑指令", "IF(条件判断)",
                     {"左值": "GV变量", "变量号": gid, "比较符": op,
                      "右值": "GV变量" if right_gv else "常量", "比较值": val})

    def _ej(self, direction, ang, v):
        return Instr("运动指令", "附加轴偏移",
                     {"序号": "EJ1", "偏移模式": "角度", "方向": direction,
                      "速度": v, "角度来源": "常量", "旋转角度": ang,
                      "后台执行": False})

    def _pose_off(self, speed=80.0):
        # 速度直接填在指令里；位姿偏移按实拍参数区：坐标系类型 / 数据源 / 曲线类型 / 期望速度 + 六偏移
        return Instr("偏移指令", "位姿偏移",
                     {"坐标系类型": "基坐标系", "数据源": "全局变量",
                      "X轴偏移量": 0.0, "Y轴偏移量": 0.0, "Z轴偏移量": 0.0,
                      "A偏移量": 0.0, "B偏移量": 0.0, "C偏移量": 0.0,
                      "曲线类型": "直线运动", "期望速度": speed})

    def _seed_bow_prog(self):
        """「管件弓形焊」：EJ1 正向 20° → 横向偏 6mm → EJ1 反向 20° → 横向偏 6mm，
        重复 5 次（共 10 条 20° 弧），最后一次不偏移；相邻弧相隔 6mm，不叠加"""
        import view3d

        tcx, tcz, tread, _y0, _y1 = view3d.tube_geom()
        stand, sweep, spd, dy, n_rep = 15.0, 20.0, 2.0, 6.0, 5
        n_leg, n_off = n_rep * 2, n_rep * 2 - 1      # 10 条弧 / 9 次偏移

        pid = None
        for p in self.points.values():
            if p.name == "管顶点":
                pid = p.pid
                break
        if pid is None:
            tip = np.array([tcx, 0.0, tcz + tread + stand])
            T = R.make_T(tip[0], tip[1], tip[2] + 300.0, -180.0, 0.0, 0.0)
            q, info = self.rb.solve_ik(T, list(self.q))
            if not info["ok"]:
                self.log("弓形程序基准点求解失败，跳过")
                return
            pid = max(list(self.points.keys()) + [0]) + 1
            self.points[pid] = Point(pid, "管顶点", q, 0)

        rows = [self._gva(0, 20.0),                     # GV0 = 偏移运行速度
                self._gva(200, 0.0), self._gva(201, dy),
                self._gva(202, 0.0), self._gva(203, 0.0),
                self._gva(204, 0.0), self._gva(205, 0.0),
                self._gva(100, 0)]                  # GV100 = 循环计数
        base = Instr("运动指令", "曲线-速度",
                     {"运动类型": "直线运动", "运动至点": pid,
                      "速度": 300, "平滑比": 0})
        base.remark = (f"弓形：WHILE 循环 {n_rep} 次，正向 {sweep:g}°+偏 {dy:g}mm"
                       f"+反向 {sweep:g}°+偏 {dy:g}mm，末次不偏")
        rows.append(base)
        rows.append(Instr("基础指令", "输出", {"输出端口号": "Y8", "输出电平值": 1}))
        rows.append(self._while(100, "<", n_rep))
        rows.append(self._ej("正向", sweep, spd))
        rows.append(self._pose_off())                 # 第一次偏移
        rows.append(self._ej("负向", sweep, spd))
        rows.append(self._if(100, "<", n_rep - 1))    # 最后一次不偏移
        rows.append(self._pose_off())                 # 第二次偏移
        rows.append(Instr("逻辑指令", "END_IF", {}))
        rows.append(self._gva_op(100, "+=", 1))       # 计数 +1
        rows.append(Instr("逻辑指令", "END_WHILE", {}))
        rows.append(Instr("基础指令", "输出", {"输出端口号": "Y8", "输出电平值": 0}))
        self.programs["管件弓形焊"] = rows
        self._bow_meta = {"legs": n_leg, "offsets": n_off, "dy": dy}

    def _seed_bow_line_prog(self):
        """「管件弓形横线往复」：枪头在管顶（用户坐标系 +Y = 管轴方向），
        沿 Y 焊 20mm 横线 → EJ1 转 1°（后台）同时沿 +Y 移 2mm → 反向再焊 20mm
        → EJ1 再转 1° 同时再 +Y 2mm …… 一直做到 EJ1 转满 360° 才算一圈。

        一圈 = 361 条横线（360 次进给 × 1°），EJ1 正好转满 360°，
        同时沿管轴推进 360×2mm = 720mm，等于把整根管面螺旋铺满一层。
        焊几圈 = 在这个管面上叠几层：每层焊完关光，EJ1 反向 360°、Y 退回 720mm，
        回到起点再焊下一层。

        只用示教一个「弓形起点」（y = −350，管轴 −Y 端），其余全靠 GV200/GV201
        在用户坐标系里做位姿偏移：
          GV0 单条横线长度(mm)   GV1 每圈条数   GV2 每道沿 +Y 步距(mm)
          GV3 本圈已焊条数(去1回2…)   GV4 方向 +1/−1（每条焊完取反）
          GV5 末条索引 = GV1−1   GV6 焊几圈   GV7 已焊圈数
          GV11 一圈 EJ1 总角度 / GV12 一圈 Y 总长（层间回位用）
          GV236 EJ1 每道转角（附加轴偏移按全局变量取它）
          GV200 X 偏移量 / GV201 Y 偏移量 / GV202~205 = 0
        每圈最后一条焊完不再转、不再偏（GV6 改 1 就是只焊一层）。"""
        import view3d

        tcx, tcz, tread, ty0, ty1 = view3d.tube_geom()
        stand = 15.0
        line_len, dy, ej_deg = 20.0, 2.0, 1.0
        y_start = -350.0                       # 起点靠近管轴 −Y 端，720mm 才走得下
        n_bead = int(round(360.0 / ej_deg)) + 1   # 361 条 → 360 次 1°，正好一圈
        n_round = 2                            # 焊几圈（层数）
        spd_line, spd_shift, ej_rpm = 60.0, 8.0, 0.7
        ej_back_rpm, spd_back = 8.0, 40.0

        pid = None
        for p in self.points.values():
            if p.name == "弓形起点":
                pid = p.pid
                break
        tip = np.array([tcx, y_start, tcz + tread + stand])
        T = R.make_T(tip[0], tip[1], tip[2] + 300.0, -180.0, 0.0, 0.0)
        q, info = self.rb.solve_ik(T, list(self.q))
        if not info["ok"]:
            self.log("弓形横线起点逆解失败，跳过")
            return
        if pid is None:
            pid = max(list(self.points.keys()) + [0]) + 1
            self.points[pid] = Point(pid, "弓形起点", q, 0)
        else:
            _p = self.points[pid]
            _q0 = list(_p.q)
            _y = self.rb.link_points(_q0)[6][1] + float(self.rb.fk(_q0)[1, 2]) * R.TOOL_LEN
            if abs(float(_y) - y_start) > 5.0:
                _p.q = q
                self.log(f"「弓形起点」已移到管轴 −Y 端 y={y_start:g}（一圈要走 720mm）")

        def off(speed):
            return Instr("偏移指令", "位姿偏移",
                         {"坐标系类型": "用户坐标系", "用户坐标系": "u0_基座",
                          "数据源": "全局变量",
                          "X轴偏移量": 0.0, "Y轴偏移量": 0.0, "Z轴偏移量": 0.0,
                          "A偏移量": 0.0, "B偏移量": 0.0, "C偏移量": 0.0,
                          "曲线类型": "直线运动", "期望速度": speed})

        rows, notes = [], []

        def add(ins, note):
            ins.remark = note
            rows.append(ins)
            notes.append(note)

        add(self._gva(0, line_len), "GV0：单条横线长度 = 20mm（2cm）")
        add(self._gva(1, n_bead), f"GV1：一圈条数 = {n_bead} → 每条转 1°，转满 360° 正好一圈")
        add(self._gva(2, dy), "GV2：每条焊完沿 +Y 再进 2mm（一圈推进 720mm）")
        add(self._gva(3, 0), "GV3：本圈已焊条数（第 1 条去、第 2 条回、第 3 条去……）")
        add(self._gva(4, 1), "GV4：本圈走向 +1 走 +Y，−1 走 −Y（每条焊完取反）")
        add(Instr("基础指令", "全局变量",
                  {"变量序号": 5, "运算符号": "=", "赋值": "GV_1"}),
            "GV5 先等于 GV1（在全局变量页改条数，末条索引自动跟上）")
        add(self._gva_op(5, "-=", 1), f"GV5 = GV1−1 = {n_bead - 1}：末条索引")
        add(self._gva(6, n_round), f"GV6：焊几圈（层数）= {n_round}")
        add(self._gva(7, 0), "GV7：已焊圈数")
        add(self._gva(236, ej_deg), f"GV236：EJ1 每道转角 {ej_deg:g}°（附加轴偏移按全局变量取它）")
        add(Instr("基础指令", "全局变量",
                  {"变量序号": 11, "运算符号": "=", "赋值": "GV_5*GV_236"}),
            "GV11：一圈转过的总角度 = 末条索引 × 每道角度 = 360°")
        add(Instr("基础指令", "全局变量",
                  {"变量序号": 12, "运算符号": "=", "赋值": "GV_5*GV_2"}),
            "GV12：一圈沿管轴推进的总长 = 末条索引 × 步距 = 720mm")
        for gid in (200, 201, 202, 203, 204, 205):
            add(self._gva(gid, 0), f"GV{gid}：位姿偏移量清零（X/Y/Z/A/B/C）")
        add(Instr("运动指令", "曲线-速度",
                  {"运动类型": "直线运动", "运动至点": pid, "速度": 300, "平滑比": 0}),
            "快速定位到弓形起点（管轴 −Y 端上方，枪竖直向下）")
        add(Instr("基础指令", "输出", {"输出端口号": "Y9", "输出电平值": 1}),
            "Y9=1 开保护气（层间不停气）")
        add(Instr("基础指令", "输出", {"输出端口号": "Y14", "输出电平值": 1}),
            "Y14=1 开送粉（层间不停粉）")
        add(Instr("基础指令", "延时", {"参数类型": "常量", "时长": 1500, "变量编号": 2}),
            "延时 1.5s，等气、粉稳定")
        add(Instr("基础指令", "输出", {"输出端口号": "Y8", "输出电平值": 1}),
            "Y8=1 开激光")

        # ============ 外圈：焊几圈（每圈 EJ1 转满 360°）============
        add(self._while(7, "<", 6, right_gv=True),
            "外层循环：GV7 从 0 走到 GV6-1，一圈 = EJ1 转满 360° 的一整层")
        add(self._gva(3, 0), "本圈条数清零")
        add(self._gva(4, 1), "本圈走向回到 +1（每圈都从 +Y 起笔）")

        # ============ 内圈：一圈 361 条 ============
        add(self._while(3, "<", 1, right_gv=True),
            "内层循环：按条数 GV3 从 0 走到 GV1-1，走完 EJ1 正好 360°")
        add(Instr("基础指令", "全局变量",
                  {"变量序号": 201, "运算符号": "=", "赋值": "GV_4*GV_0"}),
            "GV201 = GV4×GV0：方向 × 2cm，正数走 +Y、负数走 −Y")
        add(off(spd_line), "沿 Y 焊一条 2cm 横线（激光开，速度 60）")
        # 最后一条焊完就收尾：不转 EJ、不偏 2mm，所以拿 IF 围起来
        add(self._if(3, "<", 5, right_gv=True),
            "不是最后一条才做「转 1° + 进 2mm」；最后一条焊完直接收尾")
        add(Instr("运动指令", "附加轴偏移",
                  {"序号": "EJ1", "偏移模式": "角度", "方向": "正向",
                   "速度": ej_rpm, "角度来源": "全局变量", "旋转角度": ej_deg,
                   "后台执行": True}),
            "EJ1 转 1°（按 GV236）：后台执行，与下面 2mm 横移同时走")
        add(self._gva(201, dy), "GV201 = +2mm：焊完沿 +Y 进 2mm（与上一步同时）")
        add(off(spd_shift), "沿 +Y 横移 2mm，同时 EJ1 已转到 1°（速度 8，约 0.25s）")
        add(Instr("逻辑指令", "END_IF", {}), "条件结束")
        add(self._gva(201, 0), "GV201 清零，不留偏移量到下一条")
        add(Instr("基础指令", "全局变量",
                  {"变量序号": 4, "运算符号": "=", "赋值": "0-GV_4"}),
            "方向取反：GV4 = 0 − GV4（下一趟往回焊）")
        add(self._gva_op(3, "+=", 1), "已焊条数 +1（去 1、回 2、去 3……累加）")
        add(Instr("逻辑指令", "END_WHILE", {}), "一圈走满 360°，退出内层循环")

        add(self._gva_op(7, "+=", 1), "已焊圈数 +1")
        add(self._if(7, "<", 6, right_gv=True),
            "还没到最后一圈才回位；最后一圈焊完直接收尾")
        add(Instr("基础指令", "输出", {"输出端口号": "Y8", "输出电平值": 0}),
            "Y8=0 关激光：回位空走不能出光，否则会拉出一条多余的熔覆线")
        add(Instr("基础指令", "全局变量",
                  {"变量序号": 236, "运算符号": "=", "赋值": "GV_11"}),
            "GV236 临时改成「一圈总角度」，给回位用")
        add(Instr("运动指令", "附加轴偏移",
                  {"序号": "EJ1", "偏移模式": "角度", "方向": "负向",
                   "速度": ej_back_rpm, "角度来源": "全局变量", "旋转角度": ej_deg,
                   "后台执行": True}),
            "EJ1 反向转回 360°（后台执行，与下面退回同时动作）")
        add(Instr("基础指令", "全局变量",
                  {"变量序号": 236, "运算符号": "=", "赋值": "GV_11/GV_5"}),
            "GV236 恢复成「每道角度」")
        add(Instr("基础指令", "全局变量",
                  {"变量序号": 201, "运算符号": "=", "赋值": "0-GV_12"}),
            "GV201 = −GV12：沿 −Y 退回一圈的长度 720mm")
        add(off(spd_back), "快速退回起点（空走，速度 40）")
        add(self._gva(201, 0), "GV201 清零")
        add(Instr("基础指令", "输出", {"输出端口号": "Y8", "输出电平值": 1}),
            "Y8=1 再开激光，焊下一层（同位置叠层，越焊越厚）")
        add(Instr("逻辑指令", "END_IF", {}), "回位条件结束")
        add(Instr("逻辑指令", "END_WHILE", {}), "焊满圈数，退出外层循环")

        add(Instr("基础指令", "输出", {"输出端口号": "Y8", "输出电平值": 0}),
            "Y8=0 关激光")
        add(Instr("基础指令", "输出", {"输出端口号": "Y14", "输出电平值": 0}),
            "Y14=0 关送粉")
        add(Instr("基础指令", "输出", {"输出端口号": "Y9", "输出电平值": 0}),
            "Y9=0 关保护气")

        nm = "管件弓形横线往复"
        self.programs[nm] = rows
        self.prog_kind[nm] = "基础程序"
        self.hole_map[nm] = None          # 本程序没有避孔要求，3D 里不显示孔标记
        self._bow_line_meta = {"line": line_len, "n": n_bead, "dy": dy,
                               "ej": ej_deg, "pid": pid, "round": n_round}

    def _seed_spiral_prog(self):
        """「管面螺旋方形」：附加轴不动。只示教一个「螺旋中心」点，
        余下全靠全局变量 + 位姿偏移在循环里一步步挪，方螺旋可在任意位置复用。
        GV100 段计数 / GV101 当前边长 / GV102 方向 0~3 / GV103 同长度计数
        GV104 步距 / GV105 总段数 / GV107 末段索引 / GV200~202 偏移量"""
        import view3d

        tcx, tcz, tread, _y0, _y1 = view3d.tube_geom()
        stand, step, seg, spd = 15.0, 6.0, 12, 100.0
        rs = tread + stand

        pid = None
        for p in self.points.values():
            if p.name == "螺旋中心":
                pid = p.pid
                break
        if pid is None:
            pz = tcz + rs
            T = R.make_T(tcx, 0.0, pz + 300.0, -180.0, 0.0, 0.0)
            q, info = self.rb.solve_ik(T, list(self.q))
            if not info["ok"]:
                self.log("螺旋中心逆解失败，跳过")
                return
            pid = max(list(self.points.keys()) + [0]) + 1
            self.points[pid] = Point(pid, "螺旋中心", q, 0)

        END_IF = Instr("逻辑指令", "END_IF", {})
        rows = [
            self._gva(0, spd),          # GV0  偏移运行速度 mm/s
            self._gva(104, step),       # 步距
            self._gva(105, seg),        # 总段数
            self._gva(107, seg - 1),    # 末段索引
            self._gva(100, 0),          # 段计数
            self._gva(102, 0),          # 方向 0=+X 1=+Y 2=-X 3=-Y
            self._gva(103, 0),          # 同长度计数
            self._gva(101, step),       # 当前边长
            self._gva(200, 0), self._gva(201, 0), self._gva(202, 0),
        ]
        base = Instr("运动指令", "曲线-速度",
                     {"运动类型": "直线运动", "运动至点": pid,
                      "速度": 300, "平滑比": 0})
        base.remark = (f"方螺旋：步距 {step:g}mm，循环 {seg} 段，"
                       f"外形约 {step * (seg // 4 + 1) * 2:g}mm 见方，附加轴不动")
        rows += [base,
                 Instr("基础指令", "输出", {"输出端口号": "Y8", "输出电平值": 1}),
                 self._while(100, "<", 105, right_gv=True)]

        # 最后一条边收一个步距，不超出外框
        rows += [self._if(100, "==", 107, right_gv=True),
                 self._gva_op(101, "-=", 104, "变量"), END_IF]

        # 按方向把本次边长写进 GV200(+X) / GV201(+Y)
        for d, (sx, sy) in enumerate([(200, 201), (201, 200),
                                      (200, 201), (201, 200)]):
            sign = "+=" if d in (0, 1) else "-="
            rows.append(self._if(102, "==", d))
            rows.append(self._gva_op(sy, "=", 0))
            rows.append(self._gva_op(sx, sign, 101, "变量"))
            rows.append(END_IF)

        rows += [self._pose_off(),                       # 横向挪一段
                 self._gva_op(100, "+=", 1),              # 段计数 +1
                 self._gva_op(103, "+=", 1),              # 同长度计数 +1
                 self._if(103, ">=", 2),
                 self._gva_op(101, "+=", 104, "变量"),     # 每两段边长加一个步距
                 self._gva(103, 0),
                 END_IF,
                 self._gva_op(102, "+=", 1),              # 换方向
                 self._if(102, ">=", 4),
                 self._gva(102, 0),
                 END_IF,
                 Instr("逻辑指令", "END_WHILE", {}),
                 Instr("基础指令", "输出", {"输出端口号": "Y8", "输出电平值": 0})]
        self.programs["管面螺旋方形"] = rows

    def _seed_user_spiral(self):
        """用户手写的「方螺旋」循环版，按原文结构改成真正的同心回字：
        GV0 圈计数 / GV1 圈数 / GV2 X 边长 / GV3 Y 边长 / GV4 边长增量。
        一圈四条边：+X、+Y、−X、−Y；每走完两条边边长各加 GV4，
        于是相邻两道焊道正好错开 GV4（2mm），不会叠、也不会漂。
        GV200 为 X 偏移量、GV201 为 Y 偏移量：正数向正方向、负数向负方向。"""
        pid = None
        for p in self.points.values():
            if p.name == "螺旋中心":
                pid = p.pid
                break
        if pid is None:
            import view3d
            tcx, tcz, _r, _a, _b = view3d.tube_geom()
            T = R.make_T(tcx, 0.0, tcz + 190.0 + 15.0 + 300.0, -180.0, 0.0, 0.0)
            q, info = self.rb.solve_ik(T, list(self.q))
            if not info["ok"]:
                self.log("方螺旋起点逆解失败，跳过")
                return
            pid = max(list(self.points.keys()) + [0]) + 1
            self.points[pid] = Point(pid, "螺旋中心", q, 0)

        def off():
            i = Instr("偏移指令", "位姿偏移",
                      {"坐标系类型": "用户坐标系", "用户坐标系": "u0", "数据源": "全局变量",
                       "X轴偏移量": 0.0, "Y轴偏移量": 0.0, "Z轴偏移量": 0.0,
                       "A偏移量": 0.0, "B偏移量": 0.0, "C偏移量": 0.0,
                       "曲线类型": "直线运动", "期望速度": 50})
            return i

        def gv(gid, op, val, src="常量"):
            return self._gva_op(gid, op, val, src)

        rows = []
        notes = []

        def add(ins, note):
            ins.remark = note
            rows.append(ins)
            notes.append(note)

        add(self._gva(0, 0), "GV0：圈计数器，从 0 开始")
        add(self._gva(1, 5), "GV1：总圈数（走几圈回字）")
        add(self._gva(2, 2), "GV2：当前 X 方向边长（mm），起始 2")
        add(self._gva(3, 2), "GV3：当前 Y 方向边长（mm），起始 2")
        add(self._gva(4, 2), "GV4：边长增量，每走两条边加一次 → 相邻焊道错开 2mm")
        add(self._gva_op(5, "=", 1, "变量"), "GV5：末圈索引 = GV1")
        add(self._gva_op(5, "-=", 1), "GV5 再减 1 → 末圈索引（GV1-1），用于末边收边")
        add(Instr("运动指令", "曲线-速度",
                  {"运动类型": "关节运动", "运动至点": pid,
                   "速度": 500, "平滑比": 0}),
            "关节运动到起焊点（管顶正上方，枪竖直向下）")
        add(Instr("基础指令", "输出", {"输出端口号": "Y9", "输出电平值": 1}),
            "Y9=1 开保护气")
        add(Instr("基础指令", "输出", {"输出端口号": "Y14", "输出电平值": 1}),
            "Y14=1 开送粉")
        add(Instr("基础指令", "延时", {"参数类型": "常量", "时长": 2500, "变量编号": 2}),
            "延时 2500ms，等气和粉稳定后再出光")
        add(Instr("基础指令", "输出", {"输出端口号": "Y8", "输出电平值": 1}),
            "Y8=1 开激光")
        add(self._while(0, "<", 1, right_gv=True),
            "按圈数循环：GV0 从 0 走到 GV1-1")
        add(gv(200, "=", 2, "变量"), "向右：GV200 = +GV2（正数 → +X）；GV201 = 0")
        add(gv(201, "=", 0), "Y 方向不偏")
        add(off(), "沿 +X 走一条边长（用户坐标系，速度 50）")
        add(gv(200, "=", 0), "清零 X 偏移")
        add(gv(201, "=", 3, "变量"), "向上：GV201 = +GV3（正数 → +Y）")
        add(off(), "沿 +Y 走一条边长")
        add(gv(2, "+=", 4, "变量"), "X 边长加 GV4（为下半圈加宽）")
        add(gv(3, "+=", 4, "变量"), "Y 边长加 GV4")
        add(gv(200, "=", 0), "先清 0")
        add(gv(200, "-=", 2, "变量"), "向左：GV200 = 0 − GV2，负值 → −X 方向偏移")
        add(gv(201, "=", 0), "Y 方向不偏")
        add(off(), "沿 −X 走一条边长")
        add(gv(200, "=", 0), "X 偏移清零")
        add(self._if(0, "==", 5, right_gv=True),
            "末圈判断：GV0 == GV5（最后一圈）")
        add(gv(3, "-=", 4, "变量"),
            "末边收边：Y 边长先减一个 GV4，最后这条边不多走 2mm，停在上圈边线齐平处")
        add(Instr("逻辑指令", "END_IF", {}), "末圈判断结束")
        add(gv(201, "=", 0), "先清 0")
        add(gv(201, "-=", 3, "变量"), "向下：GV201 = 0 − GV3，负值 → −Y 方向偏移")
        add(off(), "沿 −Y 走一条边长（末圈为收边后的短边长，到此程序结束）")
        add(gv(2, "+=", 4, "变量"), "一圈走完：X 边长再加 GV4，下一圈向外扩 2mm")
        add(gv(3, "+=", 4, "变量"), "Y 边长再加 GV4")
        add(gv(0, "+=", 1), "圈计数 +1")
        add(Instr("逻辑指令", "END_WHILE", {}), "回到 WHILE 判断，跑满 GV1 圈自动退出")
        add(Instr("基础指令", "输出", {"输出端口号": "Y8", "输出电平值": 0}),
            "Y8=0 关激光")
        add(Instr("基础指令", "输出", {"输出端口号": "Y14", "输出电平值": 0}),
            "Y14=0 关送粉")
        add(Instr("基础指令", "输出", {"输出端口号": "Y9", "输出电平值": 0}),
            "Y9=0 关保护气")
        self.programs["方螺旋_用户版"] = rows

    def _seed_hole_prog(self):
        """管面开了一个 Φ16 的孔：绕 EJ1 整圈熔覆，孔中心 18mm（孔半径 8 + 让开 10）
        以内的区域不熔覆。做法：每 3° 一步算当前转角与孔角之差，进禁区就关光关粉，
        出禁区立即恢复，一圈走完自动收尾。"""
        import view3d
        tcx, tcz, rad, _y0, _y1 = view3d.tube_geom()
        # 孔开在 +X 侧（θ_abs=0），焊道环放在 y=0
        self.hole = {"th": 0.0, "y": 0.0, "r": 8.0, "clear": 10.0}

        pid = max(list(self.points.keys()) + [0]) + 1
        T = R.make_T(tcx, 0.0, tcz + rad + 15.0 + R.TOOL_LEN, -180.0, 0.0, 0.0)
        q, info = self.rb.solve_ik(T, list(self.q))
        if not info["ok"]:
            self.log("避孔程序起点逆解失败，跳过")
            return
        self.points[pid] = Point(pid, "环焊起点", q, 1)

        rows = []

        def add(ins, note):
            ins.remark = note
            rows.append(ins)

        add(self._gva(10, 0), "GV10：累计转角(°)，从 0 开始")
        add(self._gva(11, 3), "GV11：每步转角 3°（一圈 120 步）")
        add(self._gva(12, 360), "GV12：整圈 360°")
        add(self._gva(13, 90),
            "GV13：孔转到枪下时的转角 90°（孔在 +X 侧，起点在管顶）")
        add(self._gva(14, 9.0),
            "GV14：禁区半角 9°（孔半径 8 + 让开 10 的弧长角 5.4°，再放 3° 余量抵消步距）")
        add(self._gva(15, 6.0),
            "GV15：关光提前量 6°（输出要到下一段才生效，所以按两步预判）")
        add(Instr("运动指令", "曲线-速度",
                  {"运动类型": "关节运动", "运动至点": pid, "速度": 300, "平滑比": 0}),
            "关节运动到环焊起点（管顶，枪竖直向下，离面 15mm）")
        add(Instr("基础指令", "输出", {"输出端口号": "Y9", "输出电平值": 1}),
            "Y9=1 开保护气")
        add(Instr("基础指令", "输出", {"输出端口号": "Y14", "输出电平值": 1}),
            "Y14=1 开送粉")
        add(Instr("基础指令", "延时", {"参数类型": "常量", "时长": 2000, "变量编号": 2}),
            "延时 2000ms，等气、粉稳定")
        add(Instr("基础指令", "输出", {"输出端口号": "Y8", "输出电平值": 1}),
            "Y8=1 开激光")
        add(self._while(10, "<", 12, right_gv=True),
            "整圈循环：GV10 从 0 累加到 GV12(360°)")
        add(self._gva_op(16, "=", 10, "变量"), "GV16 = 当前累计转角")
        add(self._gva_op(16, "+=", 15, "变量"), "预判两步后：GV16 = 当前转角 + 6°")
        add(self._gva_op(16, "-=", 13, "变量"), "GV16 = 预判转角 − 孔角（带正负号）")
        add(self._if(16, "<", 0), "GV16<0：还在孔前")
        add(self._gva_op(16, "*=", -1), "×(−1) 取绝对值")
        add(Instr("逻辑指令", "END_IF", {}), "GV16 = |预判转角 − 孔角|")
        add(self._gva_op(17, "=", 10, "变量"), "GV17 = 当前累计转角")
        add(self._gva_op(17, "-=", 13, "变量"), "GV17 = 当前转角 − 孔角")
        add(self._if(17, "<", 0), "GV17<0：还在孔前")
        add(self._gva_op(17, "*=", -1), "×(−1) 取绝对值")
        add(Instr("逻辑指令", "END_IF", {}), "GV17 = |当前转角 − 孔角|")
        add(self._if(16, "<", 14, right_gv=True),
            "两步后就进孔中心 18mm 范围 → 提前关光，焊道不顶到孔边")
        add(Instr("基础指令", "输出", {"输出端口号": "Y8", "输出电平值": 0}),
            "关激光（孔周围 10mm 不熔覆）")
        add(Instr("基础指令", "输出", {"输出端口号": "Y14", "输出电平值": 0}),
            "关送粉，避免往孔里堆粉")
        add(Instr("逻辑指令", "ELSE IF",
                  {"左值": "GV变量", "变量号": 17, "比较符": "<",
                   "右值": "GV变量", "比较值": 14}),
            "ELSE IF：当前还在禁区里 → 继续关光，出了禁区再开")
        add(Instr("基础指令", "输出", {"输出端口号": "Y8", "输出电平值": 0}),
            "保持关激光")
        add(Instr("基础指令", "输出", {"输出端口号": "Y14", "输出电平值": 0}),
            "保持关送粉")
        add(Instr("逻辑指令", "ELSE", {}), "否则：正常熔覆段")
        add(Instr("基础指令", "输出", {"输出端口号": "Y8", "输出电平值": 1}),
            "开激光")
        add(Instr("基础指令", "输出", {"输出端口号": "Y14", "输出电平值": 1}),
            "开送粉")
        add(Instr("逻辑指令", "END_IF", {}), "分支结束")
        add(self._ej("正向", 3.0, 20), "EJ1 正向转 3°，工件带着焊道往前走")
        add(self._gva_op(10, "+=", 11, "变量"), "累计转角 +3°")
        add(Instr("逻辑指令", "END_WHILE", {}),
            "回到 WHILE 判断，走满 360° 自动退出")
        add(Instr("基础指令", "输出", {"输出端口号": "Y8", "输出电平值": 0}),
            "Y8=0 关激光")
        add(Instr("基础指令", "输出", {"输出端口号": "Y14", "输出电平值": 0}),
            "Y14=0 关送粉")
        add(Instr("基础指令", "输出", {"输出端口号": "Y9", "输出电平值": 0}),
            "Y9=0 关保护气")
        self.programs["管件熔覆_避孔示例"] = rows
        self.hole_map["管件熔覆_避孔示例"] = dict(self.hole)
        # 种子程序都属「基础程序」；摆弧/协同各预置一个功能包，
        # 这样【启动摆弧】【启动协同】的程序名下拉能直接列出【管理-摆弧/协同】的列表
        for _nm in list(self.programs):
            self.prog_kind.setdefault(_nm, "基础程序")
        self.packs.setdefault("摆弧", {})["baihu"] = {
            "params": {"摆弧程序": "baihu"}, "note": "预置摆弧参数"}
        self.packs.setdefault("协同", {})["123"] = {
            "params": {"协同程序": "123"}, "note": "预置协同参数"}

    def log(self, msg):
        self.oplog.insert(0, time.strftime("%H:%M:%S ") + msg)
        del self.oplog[60:]

    # ==================== 休眠 ====================
    def do_sleep(self):
        if getattr(self, "_sleep", None) is None:
            self._sleep = QFrame(self.screen)
            self._sleep.setStyleSheet("background:#04070a;")
            lv = QVBoxLayout(self._sleep)
            l = QLabel("示教器休眠中\n\n点击屏幕唤醒")
            l.setAlignment(Qt.AlignmentFlag.AlignCenter)
            l.setStyleSheet("color:#2b4650;font-size:15px;background:transparent;")
            lv.addWidget(l)
            self._sleep.mousePressEvent = lambda e: self.do_wake()
        self._sleep.setGeometry(self.screen.rect())
        self._sleep.show()
        self._sleep.raise_()
        self.log("示教器休眠")

    def do_wake(self):
        if getattr(self, "_sleep", None) is not None:
            self._sleep.hide()
        self.log("示教器唤醒")

    # ==================== 自定义功能键 ====================
    def fkey_run(self, i):
        act = (getattr(self, "fkeys", {}) or {}).get(i, "无")
        if act in (None, "", "无"):
            self.toast(f"F{i + 1} 未定义，可在【系统 → 自定义按键】设置")
            return
        if act == "I/O 监视":
            return self.open_module("功能端口")
        if act == "菜单":
            return self.show_tab("新建")
        if act == "切换坐标系":
            self.cycle_coord()
            return
        if act == "扩展轴示教":
            return self.set_ext(not self.ext)
        if act == "启动程序":
            return self.prog_run()
        if act == "暂停程序":
            return self.prog_pause()
        if act == "停止程序":
            return self.prog_stop()
        if act == "关光关粉关气":
            self.io_y[8] = self.io_y[9] = self.io_y[14] = 0
            self.log("关光 / 关粉 / 关气")
            return self._refresh_all()
        if act == "打开附加轴页":
            return self.open_module("机器参数")

    # ==================== 坐标变换 ====================
    def tool_T(self, tid=None):
        tid = self.tool_id if tid is None else tid
        t = self.tools.get(tid) or self.tools[0]
        return R.make_T(*t[1:])

    def uframe_T(self, uid=None):
        uid = self.uframe_id if uid is None else uid
        u = self.uframes.get(uid) or self.uframes[0]
        return R.make_T(*u[1:])

    def tcp_T(self, q=None):
        q = self.q if q is None else q
        return self.rb.fk(q) @ self.tool_T()

    # ==================== 界面 ====================
    def _build(self):
        root = QFrame()
        root.setObjectName("chassis")
        root.setStyleSheet(
            "QFrame#chassis{background:qlineargradient(x1:0,y1:0,x2:0,y2:1,"
            "stop:0 #cdd2d6, stop:0.5 #b3b9bf, stop:1 #939aa1);"
            "border-radius:14px;}")
        self.setCentralWidget(root)
        out = QVBoxLayout(root)
        out.setContentsMargins(10, 8, 10, 8)
        out.setSpacing(6)

        # ---------- 顶部：使能 / 模式开关 / 铭牌 / 急停 ----------
        top = QHBoxLayout()
        top.setSpacing(8)
        self.btn_enable = QPushButton("使 能\n点击开启")
        self.btn_enable.setFixedSize(84, 50)
        self.btn_enable.setCheckable(True)
        self.btn_enable.setStyleSheet(
            "QPushButton{background:#2b3239;color:#dfe8ee;border:1px solid #151a1f;"
            "border-radius:7px;font-weight:600;}"
            "QPushButton:checked{background:#12505a;border-color:#22c9c9;color:#c8ffff;}")
        self.btn_enable.clicked.connect(self.toggle_enable)
        top.addWidget(self.btn_enable)

        self.mode_sw = ModeSwitch()
        self.mode_sw.toggled.connect(self.on_mode_switch)
        top.addWidget(self.mode_sw)

        brand = QLabel()
        brand.setStyleSheet("color:#3c454d;font-family:Consolas;font-size:11px;")
        brand.setText("  BETRUN 2.0     ERBIDI  LT1850-D-6")
        top.addWidget(brand)
        top.addStretch(1)
        self.lab_led = QLabel("● 伺服上电")
        self.lab_led.setStyleSheet(f"color:{C_OK};font-size:11px;")
        top.addWidget(self.lab_led)
        self.btn_estop = EStop()
        self.btn_estop.toggled.connect(self.on_estop)
        top.addWidget(self.btn_estop)
        out.addLayout(top)

        # ---------- 中部：左键列 / 屏幕 / 右键列 ----------
        mid = QHBoxLayout()
        mid.setSpacing(6)

        left = QVBoxLayout()
        left.setSpacing(5)
        # 按实拍：STOP / 暂停 / 运行 / 步进 / 步退 / HOME，均为图标键
        self.k2 = Key(self, "■", "", h=64)
        self.k3 = Key(self, "II", "", h=64)
        self.k4 = Key(self, "▶", "", h=64)
        self.k5 = Key(self, "▶|", "", h=64)
        self.k6 = Key(self, "|◀", "", h=64)
        self.k7 = Key(self, "▭", "", h=64)
        for k in (self.k2, self.k3, self.k4, self.k5, self.k6, self.k7):
            k.setFixedWidth(96)
            k.fs = 24
            left.addWidget(k)
        self.k2.setToolTip("程序停止")
        self.k3.setToolTip("程序暂停")
        self.k4.setToolTip("程序运行")
        self.k5.setToolTip("步进")
        self.k6.setToolTip("步退")
        self.k7.setToolTip("HOME 回主界面")
        for k in (self.k2, self.k3, self.k4):
            k.setCheckable(True)          # 只用来点亮状态灯，动作由下面的槽决定
        left.addStretch(1)
        self.k2.clicked.connect(self.prog_stop)
        self.k3.clicked.connect(self.prog_pause)
        self.k4.clicked.connect(self.prog_run)
        self.k5.clicked.connect(self.prog_step)
        self.k6.clicked.connect(self.prog_stepback)
        self.k7.clicked.connect(self.go_home)
        mid.addLayout(left)

        self.screen = QFrame()
        self.screen.setObjectName("screen")
        mid.addWidget(self.screen, 1)
        self._build_screen()

        right = QVBoxLayout()
        right.setSpacing(3)
        right.setContentsMargins(0, 0, 0, 0)
        self.jog_keys = []
        # 第一行：轨迹图标键 + EXT
        h = QHBoxLayout()
        h.setSpacing(3)
        self.k_trj = Key(self, "↗", "", h=46)
        self.k_trj.setToolTip("轨迹 / 示教点记录")
        self.k_trj.clicked.connect(self.teach_point)
        self.k_ext = Key(self, "EXT", "", h=46)
        self.k_ext.setCheckable(True)
        self.k_ext.setToolTip("扩展轴示教（EJ1 / EJ2）")
        self.k_ext.clicked.connect(self.toggle_ext)
        self.k_trj.setFixedWidth(60)
        self.k_ext.setFixedWidth(64)
        h.addWidget(self.k_trj)
        h.addWidget(self.k_ext)
        right.addLayout(h)
        # 六轴成对键：−X(J1) … +Z(J6)，J4–J6 为旋转方向
        rows = [("−X", "J1", 0, False), ("−Y", "J2", 1, False), ("−Z", "J3", 2, False),
                ("↺−X", "J4", 3, False), ("↺−Y", "J5", 4, False), ("↺−Z", "J6", 5, False)]
        for lab_neg, jname, axis, _ in rows:
            hh = QHBoxLayout()
            hh.setSpacing(3)
            neg = lab_neg
            pos = lab_neg.replace("−", "+")
            a = Key(self, neg, jname, h=46)
            b = Key(self, pos, jname, h=46)
            a.pressed.connect(lambda ax=axis: self.jog_start(ax, -1))
            a.released.connect(self.jog_end)
            b.pressed.connect(lambda ax=axis: self.jog_start(ax, 1))
            b.released.connect(self.jog_end)
            a.setFixedWidth(60)
            b.setFixedWidth(64)
            self.jog_keys += [a, b]
            hh.addWidget(a)
            hh.addWidget(b)
            right.addLayout(hh)
        # 最后一行：−V / +V
        hh = QHBoxLayout()
        hh.setSpacing(3)
        a = Key(self, "−V", "", h=44)
        b = Key(self, "+V", "", h=44)
        a.clicked.connect(self.speed_dec)
        b.clicked.connect(self.speed_inc)
        a.setFixedWidth(60)
        b.setFixedWidth(64)
        hh.addWidget(a)
        hh.addWidget(b)
        right.addLayout(hh)
        right.addStretch(1)
        mid.addLayout(right)
        out.addLayout(mid, 1)

        # ---------- 底部：Shift / F1-F6 / I-O / 菜单 / Tab ----------
        bot = QHBoxLayout()
        bot.setSpacing(4)
        b = Key(self, "Shift", "", h=46)
        b.setCheckable(True)
        b.clicked.connect(self.toggle_shift)
        bot.addWidget(b)
        for i in range(6):
            k = Key(self, f"F{i + 1}", "", h=46)
            k.clicked.connect(lambda _=False, n=i: self.fkey_run(n))
            bot.addWidget(k)
        k = Key(self, "I/O", "", h=46)
        k.clicked.connect(self.toggle_io_panel)
        bot.addWidget(k)
        k = Key(self, "菜单", "", h=46)
        k.clicked.connect(self.toggle_menu)
        self.k_menu = k
        bot.addWidget(k)
        self.k_tab = Key(self, "Tab", "", h=46)
        self.k_tab.clicked.connect(self.toggle_bottom)
        bot.addWidget(self.k_tab)
        out.addLayout(bot)

        # 浮动框（屏幕子控件，绝对定位）
        self.float = FloatBox(self, self.stack)
        self.float.hide()
        self.tool_combo_reload()
        self.uframe_combo_reload()

    def _build_screen(self):
        v = QVBoxLayout(self.screen)
        v.setContentsMargins(2, 2, 2, 2)
        v.setSpacing(0)

        # 状态栏
        self.status = QFrame()
        self.status.setFixedHeight(28)
        self.status.setStyleSheet(f"background:#d6e8f7;border-bottom:1px solid {C_LINE};")
        s = QHBoxLayout(self.status)
        s.setContentsMargins(8, 0, 8, 0)
        s.setSpacing(14)
        self.s_user = QLabel()
        self.s_mode = QLabel()
        self.s_run = QLabel("● 空闲")
        self.s_run.setStyleSheet(f"color:{C_SUB2};font-weight:600;")
        self.s_alarm = QLabel()
        self.s_tool = QLabel()
        self.s_spd = QLabel()
        self.s_time = QLabel()
        for w in (self.s_user, self.s_mode, self.s_run, self.s_alarm, self.s_tool, self.s_spd):
            s.addWidget(w)
        s.addStretch(1)
        s.addWidget(self.s_time)
        v.addWidget(self.status)

        # 菜单栏
        self.menu = QFrame()
        self.menu.setFixedHeight(32)
        self.menu.setStyleSheet(f"background:{C_PANEL};border-bottom:1px solid {C_LINE};")
        m = QHBoxLayout(self.menu)
        m.setContentsMargins(4, 2, 4, 2)
        m.setSpacing(2)
        self.menu_btns = {}
        for name in ("新建", "管理", "工具", "附加轴", "PLC", "配置", "系统"):
            b = QPushButton(name)
            b.setCheckable(True)
            b.setFixedHeight(26)
            b.setStyleSheet("QPushButton{border:none;background:transparent;padding:2px 10px;}"
                            f"QPushButton:checked{{color:{C_HI};background:#dbeafa;"
                            f"border-bottom:2px solid {C_HI};font-weight:600;}}")
            b.clicked.connect(lambda _=False, n=name: self.show_tab(n))
            m.addWidget(b)
            self.menu_btns[name] = b
        m.addStretch(1)
        self.page_title = QLabel("")
        self.page_title.setStyleSheet(f"color:{C_SUB2};font-size:11px;")
        m.addWidget(self.page_title)
        m.addSpacing(8)
        self.btn_back = QPushButton("← 返回")
        self.btn_back.setFixedHeight(24)
        self.btn_back.clicked.connect(self.go_home)
        m.addWidget(self.btn_back)
        v.addWidget(self.menu)

        # 主体：左侧三维视图常显，右侧为二级菜单区
        body = QHBoxLayout()
        body.setSpacing(4)
        self.viewer = Viewer()
        vw = max(400, min(520, int(self.W * 0.36)))
        leftcol = QWidget()
        lv = QVBoxLayout(leftcol)
        lv.setContentsMargins(0, 0, 0, 0)
        lv.setSpacing(3)
        brow = QHBoxLayout()
        brow.setContentsMargins(0, 0, 0, 2)
        brow.setSpacing(4)
        b_layout = QPushButton("工装布局")
        b_layout.setFixedHeight(24)
        b_layout.setToolTip("手动调整附加轴（EJ1）与工件的位置")
        b_layout.clicked.connect(self.open_layout)
        brow.addWidget(b_layout)
        b_eye = QPushButton("视角复位")
        b_eye.setFixedHeight(24)
        b_eye.clicked.connect(self.reset_view)
        brow.addWidget(b_eye)
        brow.addStretch(1)
        lv.addLayout(brow)
        lv.addWidget(self.viewer, 1)
        leftcol.setFixedWidth(vw)
        body.addWidget(leftcol)

        rightcol = QWidget()
        rv = QVBoxLayout(rightcol)
        rv.setContentsMargins(0, 0, 0, 0)
        rv.setSpacing(0)
        self.stack = QStackedWidget()
        rv.addWidget(self.stack, 1)
        body.addWidget(rightcol, 1)
        v.addLayout(body, 1)

        self.home = QWidget()
        hh = QVBoxLayout(self.home)
        hh.setContentsMargins(0, 0, 0, 0)
        hh.setSpacing(0)

        self.gridp = QFrame()
        self.gridp.setObjectName("card")
        gv = QVBoxLayout(self.gridp)
        gv.setContentsMargins(6, 4, 6, 4)
        gv.setSpacing(3)
        self.grid_title = QLabel("新建")
        self.grid_title.setObjectName("h")
        gv.addWidget(self.grid_title)
        self.grid_scroll = QScrollArea()
        self.grid_scroll.setWidgetResizable(True)
        self.grid_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.grid_scroll.setStyleSheet(
            "QScrollArea{border:none;background:transparent;}"
            "QScrollArea>QWidget>QWidget{background:transparent;}")
        self.grid_scroll.viewport().setStyleSheet("background:transparent;")
        self.grid_host = QWidget()
        self.grid_host.setStyleSheet("background:transparent;")
        self.grid = QGridLayout(self.grid_host)
        self.grid.setContentsMargins(0, 0, 0, 0)
        self.grid.setHorizontalSpacing(5)
        self.grid.setVerticalSpacing(5)
        self.grid.setAlignment(Qt.AlignmentFlag.AlignTop)
        self.grid_scroll.setWidget(self.grid_host)
        gv.addWidget(self.grid_scroll, 1)
        hh.addWidget(self.gridp, 1)
        self.stack.addWidget(self.home)

        self.page = None
        # 底部信息条
        self.bottom = QFrame()
        self.bottom.setFixedHeight(56)
        self.bottom.setStyleSheet(f"background:{C_PANEL};border-top:1px solid {C_LINE};")
        bv = QVBoxLayout(self.bottom)
        bv.setContentsMargins(8, 2, 8, 2)
        bv.setSpacing(1)
        self.b_title = QLabel("操作历史")
        self.b_title.setStyleSheet(f"color:{C_SUB2};font-size:10px;")
        bv.addWidget(self.b_title)
        self.b_body = QLabel()
        self.b_body.setFont(QFont("Consolas", 8))
        self.b_body.setStyleSheet(f"color:#9fb4c2;")
        self.b_body.setAlignment(Qt.AlignmentFlag.AlignTop)
        bv.addWidget(self.b_body, 1)
        v.addWidget(self.bottom)
        self.bottom_mode = 0
        self.show_tab("新建")

    # ==================== 主页宫格 ====================
    MODULES = {
        "新建": ["点", "基础程序", "模块化程序", "喷涂", "码垛", "焊接",
                 "冲压", "TPU注塑", "流水线跟踪", "激光跟踪", "摆弧", "协同",
                 "碰撞检测"],
        "管理": ["点", "基础程序", "模块化程序", "喷涂", "码垛", "焊接",
                 "冲压", "TPU注塑", "流水线跟踪", "激光跟踪", "摆弧", "协同",
                 "碰撞检测"],
        "工具": ["功能端口", "指示端头", "程序预约", "用户坐标系", "工具坐标系",
                 "传感器坐标系", "安全区", "干涉区"],
        "附加轴": ["机器参数", "驱动器", "模式", "零位角", "同步", "归零"],
        "PLC": ["PLC 编辑", "PLC 运行", "PLC 监控"],
        "配置": ["ModBus", "ProfiBus", "CanBus", "Ethercat", "网络", "自定义报警",
                 "急停", "刹车异常", "开关选项", "校准周期"],
        "系统": ["用户管理", "切换用户", "更新与备份", "授权", "操作历史", "语言",
                 "版本信息", "休眠", "自定义按键"],
    }
    GLYPH = {"点": "◉", "基础程序": "▤", "模块化程序": "▥", "码垛": "▦",
             "冲压": "⇩", "TPU注塑": "◐", "流水线跟踪": "⇉", "激光跟踪": "◎",
             "碰撞检测": "⚠", "喷涂": "☂", "焊接": "✳", "摆弧": "∿", "协同": "⇄",
             "功能端口": "⇌", "指示端头": "⚑",
             "程序预约": "☑", "用户坐标系": "⌗", "工具坐标系": "⌖", "传感器坐标系": "⌁",
             "安全区": "▢", "干涉区": "▨", "机器参数": "⚙", "附加轴模式": "◑",
             "驱动器": "⛭", "模式": "◑", "零位角": "⊙", "同步": "⇄", "归零": "⌾",
             "PLC 编辑": "✎", "PLC 运行": "▶",
             "PLC 监控": "◉", "ModBus": "⇋", "ProfiBus": "⇋", "CanBus": "⇋",
             "Ethercat": "⇋", "网络": "☍", "自定义报警": "⚑", "急停": "⬤", "刹车异常": "⊘",
             "开关选项": "☰", "校准周期": "◔", "用户管理": "☺", "切换用户": "⇌",
             "更新与备份": "⤓", "授权": "⚿", "操作历史": "☰", "语言": "文",
             "版本信息": "ⓘ", "休眠": "☾", "自定义按键": "⌨",
             "查询当前关节角": "∠", "焊机调试": "⚡", "启动碰撞检测": "⚠",
             "基础端口操作": "⇌", "全局变量": "GV", "临时点": "◎", "激光调试": "✦",
             "免示教配置": "◈"}

    def show_tab(self, name):
        for k, b in self.menu_btns.items():
            b.setChecked(k == name)
        self.go_home(keep_tab=True)
        self.cur_tab = name
        self.grid_title.setText(name)
        while self.grid.count():
            it = self.grid.takeAt(0)
            if it.widget():
                w0 = it.widget()
                w0.setParent(None)
                w0.deleteLater()
        for c in range(self.grid.columnCount()):
            self.grid.setColumnStretch(c, 0)
        items = self.MODULES[name]
        cols = 4 if len(items) >= 8 else (3 if len(items) >= 5 else 2)
        for c in range(cols):
            self.grid.setColumnStretch(c, 1)
        for i, it in enumerate(items):
            r, c = divmod(i, cols)
            b = QPushButton()
            b.setObjectName("tile")
            b.setMinimumSize(96, 80)
            b.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
            b.setText(f"{self.GLYPH.get(it, '◻')}\n{it}")
            b.setStyleSheet("font-size:11px;")
            b.clicked.connect(lambda _=False, n=it: self.open_module(n))
            self.grid.addWidget(b, r, c)

    def open_module(self, name):
        from pages import PAGES
        fn = PAGES.get(name)
        if fn is None:
            self.toast(f"【{name}】功能包未安装或未授权")
            self.log(f"打开 {name}：功能包未安装")
            return
        self.open_page(name, fn(self))

    def _reopen_pack(self, kind):
        """工艺包/功能包：保存或取消后回到它的管理列表"""
        self.cur_tab = "管理"
        self.show_tab("管理")
        self.open_module(kind)

    def open_page(self, title, w):
        if self.page is not None:
            self.stack.removeWidget(self.page)
            self.page.deleteLater()
        self.page_wrap = QFrame()
        self.page_wrap.setObjectName("card")
        lay = QVBoxLayout(self.page_wrap)
        lay.setContentsMargins(6, 4, 6, 4)
        lay.setSpacing(4)
        head = QHBoxLayout()
        lab = QLabel(title)
        lab.setObjectName("h")
        head.addWidget(lab)
        head.addStretch(1)
        b = QPushButton("返回")
        b.clicked.connect(self.page_back)
        head.addWidget(b)
        lay.addLayout(head)
        lay.addWidget(w, 1)
        self.page = self.page_wrap
        self.stack.addWidget(self.page_wrap)
        self.stack.setCurrentWidget(self.page_wrap)
        self.page_title.setText(title)

    def reset_view(self):
        """回到默认视角：站在机器人正前方（工件在人与机器人之间，工件挡住机器人下半身），
        并且按当前工件/姿态自动取景，保证机器人和工件都完整进画面"""
        import robot as R
        import view3d
        v = self.viewer
        tcx, tcz, rad, ty0, ty1 = view3d.tube_geom()
        mid = (ty0 + ty1) * 0.5
        tgt = np.array([tcx * 0.50, mid * 0.25, (tcz + 300.0) * 0.5])
        span = max(1500.0, abs(mid) * 1.05, abs(tcx) * 1.2)
        v.yaw = math.radians(-22.0)      # 正前方（工件这一侧）略偏 −Y
        v.pitch = math.radians(18.0)
        v.target = tgt
        # 关键点：机器人各轴 + 枪尖 + 管件两端圆周
        rb = R.Robot()
        T = rb.fk(v.q)
        key = [np.array([0.0, 0.0, 0.0]), np.array([0.0, 0.0, 690.0]),
               np.asarray(T[:3, 3] + T[:3, 2] * getattr(R, "TOOL_LEN", 300.0), float)]
        key += [np.asarray(p, float) for p in rb.link_points(v.q)]
        for yy in (ty0, ty1):
            for a in (0.0, math.pi * 0.5, math.pi, math.pi * 1.5):
                key.append(np.array([tcx + rad * math.cos(a), yy,
                                     tcz + rad * math.sin(a)]))
        ww, hh = max(v.width(), 200), max(v.height(), 200)
        for k in range(20, 81):
            v.dist = span * k / 10.0
            v._cam_cache = v._cam()
            inside = True
            for P in key:
                sx, sy, _ = v.project(P)
                if not (0.05 * ww <= sx <= 0.95 * ww) or not (0.05 * hh <= sy <= 0.95 * hh):
                    inside = False
                    break
            if inside:
                break
        v.update()

    def open_layout(self):
        """工装布局：手动改 EJ1 附加轴与工件的位置"""
        import view3d

        dlg = QDialog(self)
        dlg.setWindowTitle("工装布局 · 附加轴 EJ1 与工件")
        dlg.setStyleSheet(f"QDialog{{background:{C_PANEL};}}"
                          f"QLabel{{color:{C_TXT};}}")
        v = QVBoxLayout(dlg)
        v.setContentsMargins(10, 8, 10, 8)
        v.setSpacing(4)

        spins = {}

        def section(title):
            lb = QLabel(title)
            lb.setStyleSheet(f"color:{C_HI};font-weight:bold;")
            v.addWidget(lb)

        def form(items):
            f = QFormLayout()
            f.setContentsMargins(8, 0, 0, 4)
            f.setHorizontalSpacing(10)
            f.setVerticalSpacing(3)
            for key, text, lo, hi, step, dec in items:
                sp = QDoubleSpinBox()
                sp.setRange(lo, hi)
                sp.setDecimals(dec)
                sp.setSingleStep(step)
                sp.setSuffix(" mm")
                sp.setFixedWidth(122)
                sp.setValue(float(view3d.GEO[key]))
                sp.valueChanged.connect(lambda _v, k=key, w=sp: self._apply_geo(k, w.value()))
                spins[key] = sp
                f.addRow(text, sp)
            v.addLayout(f)

        section("附加轴 EJ1（回转轴沿基坐标 Y，卡盘在机器人左侧）")
        form([("cx", "轴心 X", -1000.0, 1800.0, 10.0, 1),
              ("cz", "轴心 Z（高度）", 0.0, 2000.0, 10.0, 1),
              ("y0", "卡盘端面 Y", -2500.0, 3000.0, 10.0, 1)])

        section("工件（相对 EJ1 轴心）")
        form([("rad", "管件半径 R", 10.0, 800.0, 5.0, 1),
              ("length", "工件长度 L", 50.0, 4000.0, 10.0, 1),
              ("ex", "偏心 X", -1200.0, 1200.0, 5.0, 1),
              ("ez", "偏心 Z", -1200.0, 1200.0, 5.0, 1),
              ("gy", "端面距卡盘", -2000.0, 2000.0, 10.0, 1)])

        info = QLabel()
        info.setStyleSheet(f"color:{C_SUB2};font-size:11px;")
        v.addWidget(info)

        def refresh_info():
            tcx, tcz, rad, ty0, ty1 = view3d.tube_geom()
            gap = self._gun_gap()
            gtxt = f"{gap:+.1f} mm" if gap < 900 else "枪头不在工件范围"
            mid = (ty0 + ty1) * 0.5
            ok, why = self._mid_reachable()
            flag = "可达" if ok else f"不可达（{why}）"
            info.setText(f"管心 (X {tcx:.0f}, Z {tcz:.0f})  R {rad:.0f}  "
                         f"Y {ty0:.0f} → {ty1:.0f}  中点 Y {mid:.0f}\n"
                         f"枪头间隙 {gtxt}    中点{flag}")

        self._layout_info = refresh_info
        self._layout_spins = spins
        refresh_info()

        tools = QHBoxLayout()
        tools.setSpacing(4)
        b_aim = QPushButton("对准中点")
        b_aim.setToolTip("按工件长度中点自动算关节角，把枪头摆到管面中段上方 20 mm")
        b_aim.clicked.connect(self._aim_mid)
        b_gun = QPushButton("枪头居中")
        b_gun.setToolTip("机器人不动，把卡盘/工件沿 Y 移动，让当前枪头正落在工件长度中点")
        b_gun.clicked.connect(self._gun_center)
        b_center = QPushButton("移入可达区")
        b_center.setToolTip("保持长度不变，把工件整体沿 Y 平移，让长度中点落在 Y≈1500")
        b_center.clicked.connect(self._center_reach)
        for b in (b_aim, b_gun, b_center):
            b.setFixedWidth(110)
            tools.addWidget(b)
        tools.addStretch(1)
        v.addLayout(tools)

        btns = QHBoxLayout()
        b1 = QPushButton("恢复默认")
        b1.clicked.connect(lambda: [spins[k].setValue(v2) for k, v2 in view3d.geo_default().items()])
        b2 = QPushButton("关闭")
        b2.clicked.connect(dlg.close)
        btns.addWidget(b1)
        btns.addStretch(1)
        btns.addWidget(b2)
        v.addLayout(btns)
        dlg.setFixedWidth(360)
        dlg.setModal(False)
        dlg.move(self.x() + self.width() - 392, self.y() + 150)
        self._layout_dlg = dlg      # 保持引用，非模态窗口不会被回收
        dlg.show()

    def _reach_band(self):
        """枪头中心到 J2 的半径可达区间（用正解采样，避免逆解太慢）"""
        if getattr(self, "_band", None):
            return self._band
        rs = []
        for q2 in range(-60, 89, 6):
            for q3 in range(-88, 61, 6):
                for q5 in (-95, -60, 0):
                    T = self.rb.fk([0.0, q2, q3, 0.0, q5, 0.0])
                    p = T[:3, 3]
                    rs.append(math.hypot(math.hypot(p[0], p[1]), p[2] - self.rb.d1))
        self._band = (min(rs), max(rs))
        return self._band

    def _mid_reachable(self):
        """工件长度中点上方是否能摆到（粗判）"""
        import view3d
        tcx, tcz, rad, ty0, ty1 = view3d.tube_geom()
        mid = (ty0 + ty1) * 0.5
        r = math.hypot(math.hypot(tcx, mid), tcz + rad + 20.0 - self.rb.d1)
        lo, hi = self._reach_band()
        if r < lo - 40:
            return False, "太近，J3 已到 −88° 限位"
        if r > hi + 40:
            return False, "太远，超 1850 臂展"
        return True, ""

    def _aim_mid(self):
        """按工件长度中点自动求关节角，把枪头摆到管面中点上方 20 mm"""
        import view3d
        tcx, tcz, rad, ty0, ty1 = view3d.tube_geom()
        mid = (ty0 + ty1) * 0.5
        T = np.eye(4)
        T[:3, 3] = [tcx, mid, tcz + rad + 20.0]
        T[:3, :3] = R.rotate_axis("X", 180)[:3, :3]
        q, info = self.rb.solve_ik(T, list(self.q))
        if info["ok"]:
            self.q = [float(v) for v in q]
            self._refresh_all()
            self.viewer.update()
            self.log(f"枪头已对准工件中点 Y={mid:.0f}，间隙 {self._gun_gap():+.1f} mm")
            self.toast(f"枪头已到工件中点 Y={mid:.0f}")
        else:
            over = "、".join(f"J{i}" for i in info.get("over", [])) or "姿态"
            self.log(f"对准中点失败：{over} 超限")
            self.toast(f"中点摆不到（{over} 超限），先点【中点移入可达区】")
        self._refresh_layout_info()

    def _center_reach(self):
        """保持长度不变，把工件沿 Y 平移，使长度中点落在 Y≈1500"""
        import view3d
        g = view3d.GEO
        y0 = 1500.0 - g["length"] * 0.5 - g["gy"]
        self._apply_geo("y0", y0)
        self._sync_spin("y0", y0)
        self.log(f"工件中点已移到 Y≈1500（卡盘端面 Y = {y0:.0f}）")
        self.toast("工件中点已移到 Y≈1500，再点【对准中点】")

    def _gun_center(self):
        """机器人不动：沿 Y 移动卡盘/工件，让当前枪头正好落在工件长度中点"""
        import view3d
        try:
            tip = self.rb.link_points(self.q)[7]
        except Exception:
            return self.toast("取不到枪头坐标")
        g = view3d.GEO
        y0 = tip[1] - g["length"] * 0.5 - g["gy"]
        self._apply_geo("y0", y0)
        self._sync_spin("y0", y0)
        self.log(f"枪头居中：卡盘端面 Y = {y0:.0f}，工件 "
                 f"{y0 + g['gy']:.0f}→{y0 + g['gy'] + g['length']:.0f}，"
                 f"中点 {tip[1]:.0f}")
        self.toast(f"工件已平移，枪头 Y={tip[1]:.0f} 现在是工件长度中点")


    def _sync_spin(self, key, val):
        """面板还开着时，把数值框同步到新值"""
        sp = getattr(self, "_layout_spins", None)
        if not sp or key not in sp:
            return
        try:
            w = sp[key]
            w.blockSignals(True)
            w.setValue(float(val))
            w.blockSignals(False)
        except RuntimeError:
            self._layout_spins = None

    def _refresh_layout_info(self):
        fn = getattr(self, "_layout_info", None)
        if not fn:
            return
        try:
            fn()
        except RuntimeError:
            self._layout_info = None

    def _apply_geo(self, key, val):
        import view3d
        view3d.GEO[key] = float(val)
        self.viewer.update()
        try:
            self._refresh_all()
        except Exception:
            pass
        self._refresh_layout_info()

    def page_back(self):
        """返回上一级：页面注册了上级就回上级，否则回楼层菜单。"""
        cb = getattr(self, "_page_back", None)
        self._page_back = None
        if callable(cb):
            cb()
        else:
            self.go_home()

    def go_home(self, keep_tab=False):
        self.stack.setCurrentWidget(self.home)
        self.page_title.setText(self.cur_tab if getattr(self, "cur_tab", "") else "")
        if hasattr(self, "float"):
            self.float.hide()

    # ==================== 状态刷新 ====================
    def _refresh_all(self):
        self.viewer.q = list(self.q)
        try:
            self.viewer.tool_len = abs(float(self.tools[self.tool_id][3])) or R.TOOL_LEN
        except Exception:
            self.viewer.tool_len = R.TOOL_LEN
        try:
            self.viewer.tool_T = self.tcp_T()
            self.viewer.tool_name = self.tools[self.tool_id][0]
            u = self.uframes[self.uframe_id]
            base_like = all(abs(float(x)) < 1e-6 for x in u[1:])
            self.viewer.uf = None if base_like else self.uframe_T()
            self.viewer.uf_name = u[0]
            _hm = getattr(self, "hole_map", {})
            if getattr(self, "cur_prog", None) in _hm:
                self.viewer.hole = _hm.get(self.cur_prog)          # 本程序显式设过（含 None = 无孔）
            else:
                self.viewer.hole = getattr(self, "hole", None)
        except Exception:
            pass
        self.viewer.ej1 = self.ej[0]
        self.viewer.laser = bool(self.io_y[8])
        self.viewer.mode = "手动" if self.mode == "manual" else "自动"
        self.viewer.coord = self.coord.replace("运动", "").replace("系", "")
        self.viewer.tcp_text = self._pose_line()
        # 激光开启 -> 在管面上记录熔覆痕迹（相对管件角度，随卡盘回转）
        if self.io_y[8] and not getattr(self, "_laser_prev", False):
            self.bead_pass = getattr(self, "bead_pass", -1) + 1
            self._bead_tip = None
        if (not self.io_y[8]) and getattr(self, "_laser_prev", False):
            self.viewer.break_bead()
        self._laser_prev = bool(self.io_y[8])
        if self.io_y[8] and self.viewer.tube:
            try:
                import view3d
                tcx, tcz, tread, ty0, ty1 = view3d.tube_geom()
                _T = self.rb.fk(self.q)
                tip = self.rb.link_points(self.q)[6] + _T[:3, 2] * getattr(R, "TOOL_LEN", 300.0)
                tip = np.array(tip, float)
                # 空走（快速定位）不落焊道：按 TCP 速度判断，>350mm/s 视为空走
                now_t = time.monotonic()
                last = getattr(self, "_bead_tip", None)
                self._bead_tip = (tip, now_t)
                fast = False
                seg = [tip]
                if last is not None:
                    d = float(np.linalg.norm(tip - last[0]))
                    dt = max(1e-3, now_t - last[1])
                    fast = d / dt > 350.0
                    # 直线段补齐：两帧之间每 1.5mm 补一个点，短线段也能连续上色
                    if not fast and 0.0 < d < 60.0:
                        n = int(d / 1.5)
                        seg = [last[0] + (tip - last[0]) * (i / max(1, n))
                               for i in range(1, max(1, n) + 1)]
                if not fast:
                    for pt in seg:
                        if not (ty0 <= pt[1] <= ty1):
                            continue
                        rr = math.hypot(pt[0] - tcx, pt[2] - tcz)
                        if rr - tread < 40.0:
                            th = math.atan2(pt[2] - tcz, pt[0] - tcx)
                            self.viewer.add_bead(th, pt[1],
                                                 getattr(self, "bead_w", 4.0),
                                                 pid=getattr(self, "bead_pass", None))
            except Exception:
                pass
        # 三维视图最多 15 帧/秒，避免拖慢程序节拍
        now = time.monotonic()
        if now - getattr(self, "_last_paint", 0.0) > 0.066:
            self._last_paint = now
            self.viewer.update()
        if self.float.isVisible():
            self.float.refresh()
        self._status()

    def _pose_line(self):
        x, y, z, A, B, C = R.T_to_pose(self.tcp_T())
        return (f"TCP X{x:8.1f} Y{y:8.1f} Z{z:8.1f}  "
                f"A{A:6.1f} B{B:6.1f} C{C:6.1f}   EJ1 {self.ej[0]:7.1f}°")

    def _status(self):
        self.s_user.setText(f"用户 {self.user}")
        self.s_mode.setText("手动模式" if self.mode == "manual" else "自动模式")
        self.s_mode.setStyleSheet(f"color:{C_HI if self.mode=='manual' else C_WARN}")
        _rs = getattr(self, "run_state", "idle")
        if getattr(self, "free_move", False):
            self.s_run.setText("● 点动中")
            self.s_run.setStyleSheet(f"color:{C_WARN};font-weight:600;")
        elif _rs == "running":
            self.s_run.setText(f"● 运行中 {min(self.pc + 1, max(1, len(self._rows())))}"
                               f"/{len(self._rows())}")
            self.s_run.setStyleSheet(f"color:{C_OK};font-weight:600;")
        elif _rs == "paused":
            self.s_run.setText("II 已暂停")
            self.s_run.setStyleSheet(f"color:{C_WARN};font-weight:600;")
        elif _rs == "stopped":
            self.s_run.setText("■ 已停止")
            self.s_run.setStyleSheet(f"color:{C_ERR};font-weight:600;")
        else:
            self.s_run.setText("● 空闲")
            self.s_run.setStyleSheet(f"color:{C_SUB2};font-weight:600;")
        self._key_lights()
        if self.estop:
            self.s_alarm.setText("● 急停")
            self.s_alarm.setStyleSheet(f"color:{C_ERR}")
        elif getattr(self.viewer, "gap", 999) < -0.05:
            self.s_alarm.setText("● 碰撞：枪头压入工件")
            self.s_alarm.setStyleSheet(
                "color:#ffffff;background:#c0392b;padding:0 6px;border-radius:3px;"
                "font-weight:600;")
        elif self.alarms:
            self.s_alarm.setText(f"● 报警 {len(self.alarms)}")
            self.s_alarm.setStyleSheet(f"color:{C_ERR}")
        else:
            self.s_alarm.setText("● 无报警")
            self.s_alarm.setStyleSheet(f"color:{C_OK}")
        t = self.tools.get(self.tool_id, ["t0"])[0]
        u = self.uframes.get(self.uframe_id, ["u0"])[0]
        self.s_tool.setText(f"工具 {t}   用户 {u}")
        self.s_spd.setText(f"速度 {self.speed}%")
        self.s_time.setText(time.strftime("%Y-%m-%d %H:%M:%S"))
        if self.bottom_mode == 0:
            self.b_body.setText("\n".join(self.oplog[:3]))
        else:
            self.b_body.setText(self._pose_line())

    def toast(self, msg, ms=2200):
        self.log(msg)
        self.b_title.setText("操作反馈：" + msg)
        QTimer.singleShot(ms, lambda: self.b_title.setText("操作历史"))

    # ==================== 按键逻辑 ====================
    def toggle_enable(self):
        if self.btn_enable.isChecked():
            self.enable_on()
        else:
            self.enable_off()

    def enable_on(self):
        self.enable = True
        if hasattr(self, "btn_enable"):
            self.btn_enable.setChecked(True)
            self.btn_enable.setText("已使能\n点击关闭")
        if self.mode == "manual":
            self.float.show()
            self.float.raise_()
            self._place_float()
            self.float.refresh()
        self.log("使能接通")

    def enable_off(self):
        self.enable = False
        if hasattr(self, "btn_enable"):
            self.btn_enable.setChecked(False)
            self.btn_enable.setText("使 能\n点击开启")
        self.float.hide()
        self.log("使能断开")

    def _place_float(self):
        w = min(990, self.stack.width() - 12)
        self.float.setGeometry(6, self.stack.height() - self.float.height() - 6,
                               w, self.float.height())

    def showEvent(self, e):
        super().showEvent(e)
        if not getattr(self, "_first_shown", False):
            self._first_shown = True
            QTimer.singleShot(0, lambda: self.show_tab(getattr(self, "cur_tab", "新建")))

    def on_mode_switch(self, mode):
        """切换模式一律先停程序（运行中/暂停/点动都会被终止），再切模式"""
        was = self.run_state in ("running", "paused") or getattr(self, "free_move", False)
        if was:
            self.prog_stop()
        self.mode = mode
        if was:
            self.log(f"模式切换到{'手动' if mode == 'manual' else '自动'}，程序已停止")
        else:
            self.log(f"模式切换到{'手动' if mode == 'manual' else '自动'}")
        self._refresh_all()
        if self.mode == "manual" and self.enable:
            self.float.show()
            self.float.raise_()
            self._place_float()

    def on_estop(self, down):
        self.estop = down
        if down:
            self.jog_timer_stop()
            self.run_state = "stopped"
            self.cur_motion = None
            self.cur_ej = None
            self.ej_bg = None
            for i in range(18):
                self.io_y[i] = 0
            self.ej_run = [None, None]
            self.log("急停拍下，伺服断开")
        else:
            self.log("急停复位")
        self._refresh_all()

    def set_speed(self, v):
        self.speed = int(v)
        if self.float.isVisible():
            self.float.lab_spd.setText(f"{v}%")
        self._status()

    def speed_inc(self):
        self.set_speed(min(100, self.speed + (1 if self.speed < 10 else
                                             10 if self.speed < 50 else 20)))

    def speed_dec(self):
        self.set_speed(max(1, self.speed - (1 if self.speed <= 10 else
                                            10 if self.speed <= 50 else 20)))

    def set_coord(self, txt):
        self.coord = txt
        self.viewer.coord = txt.replace("运动", "").replace("系", "")
        self.log(f"操作类型：{txt}")
        self._refresh_all()

    def cycle_coord(self):
        order = ["关节运动", "基坐标系", "用户坐标系", "工具坐标系"]
        self.set_coord(order[(order.index(self.coord) + 1) % 4])
        if self.float.isVisible():
            self.float.cmb_coord.setCurrentText(self.coord)

    def set_ext(self, on):
        self.ext = bool(on)
        self.k_ext.setChecked(self.ext)
        self.log("附加轴示教" + ("开启" if on else "关闭"))

    def toggle_ext(self):
        self.set_ext(not self.ext)

    def teach_point(self):
        """轨迹键：把当前各轴位置记成一个点（对应实机的示教记录键）"""
        nid = max(self.points) + 1 if self.points else 1
        q = [round(a, 1) for a in self.q]
        self.points[nid] = Point(nid, f"点{nid}", q, self.tool_id)
        self.log(f"记录示教点：点{nid}")
        self._refresh_all()

    def set_tool(self, i):
        self.tool_id = max(0, i)
        self.log(f"工具坐标系 -> t{self.tool_id}")
        self._refresh_all()

    def set_uframe(self, i):
        self.uframe_id = max(0, i)
        self.log(f"用户坐标系 -> u{self.uframe_id}")
        self._refresh_all()

    def tool_combo_reload(self):
        cb = getattr(self.float, "cmb_tool", None)
        if cb is None:
            return
        cur = self.tool_id
        cb.blockSignals(True)
        cb.clear()
        for tid, t in self.tools.items():
            cb.addItem(f"{t[0]}", tid)
        cb.setCurrentIndex(max(0, cb.findData(cur)))
        cb.blockSignals(False)

    def uframe_combo_reload(self):
        cb = getattr(self.float, "cmb_uf", None)
        if cb is None:
            return
        cur = self.uframe_id
        cb.blockSignals(True)
        cb.clear()
        for uid, u in self.uframes.items():
            cb.addItem(f"{u[0]}", uid)
        cb.setCurrentIndex(max(0, cb.findData(cur)))
        cb.blockSignals(False)

    def toggle_shift(self):
        self.log("Shift 组合键")

    def toggle_bottom(self):
        self.bottom_mode = 1 - self.bottom_mode
        self.b_title.setText("当前点信息" if self.bottom_mode else "操作历史")
        self._status()

    def prog_menu(self):
        """编程界面【菜单】的 9 项（表 5.2），返回 QMenu"""
        from PySide6.QtWidgets import QMenu
        m = QMenu(self)
        m.setStyleSheet(
            "QMenu{background:#ffffff;border:1px solid #b7d2e8;padding:3px;}"
            "QMenu::item{padding:5px 26px 5px 14px;font-size:12px;}"
            "QMenu::item:selected{background:#cfe4f7;color:#10344f;}")
        m.addAction("基础端口操作", lambda: self.open_module("功能端口"))
        m.addAction("查询当前关节角", lambda: self.open_module("查询当前关节角"))
        m.addAction("全局变量", lambda: self.open_module("全局变量"))
        m.addAction("焊机调试", lambda: self.open_module("焊机调试"))
        sm = m.addMenu("设置曲线起点")
        for v in ("自动", "手动"):
            a = sm.addAction(v)
            a.setCheckable(True)
            a.setChecked(self.curve_start == v)
            a.triggered.connect(lambda _=False, vv=v: self.set_curve_start(vv))
        a = m.addAction("自动创建点")
        a.setCheckable(True)
        a.setChecked(bool(self.auto_point_ref))
        a.triggered.connect(self.toggle_auto_point)
        a = m.addAction("隐藏程序备注列")
        a.setCheckable(True)
        a.setChecked(bool(self.hide_remark))
        a.triggered.connect(self.toggle_remark_col)
        m.addAction("轨迹调试", self.start_trace_debug)
        m.addAction("启动碰撞检测", lambda: self.open_module("启动碰撞检测"))
        return m

    def toggle_menu(self):
        """示教器【菜单】键：编程界面 9 项（说明书 表5.2）"""
        m = self.prog_menu()
        key = getattr(self, "k_menu", None)
        if key is not None:
            p = key.mapToGlobal(QPoint(0, 0))
            m.exec(QPoint(p.x(), p.y() - m.sizeHint().height() - 4))
        else:
            m.exec(self.cursor().pos())

    def set_curve_start(self, v):
        self.curve_start = v
        self.log(f"曲线起点设置：{v}")
        self.toast(f"圆弧/圆运动起点：{v}")

    def toggle_auto_point(self):
        self.auto_point_ref = not self.auto_point_ref
        self.log("自动创建点：" + ("开" if self.auto_point_ref else "关"))
        self.toast("自动创建点已" + ("开启" if self.auto_point_ref else "关闭"))

    def toggle_remark_col(self):
        self.hide_remark = not self.hide_remark
        fn = getattr(self, "apply_remark_visible", None)
        if callable(fn):
            fn()
        self.log("备注列" + ("已隐藏" if self.hide_remark else "已显示"))

    def start_trace_debug(self):
        self.step_once = True
        if self.cur_prog:
            self.open_module("基础程序")
        self.toast("轨迹调试：选中曲线后按【运行曲线】逐条执行")

    def toggle_io_panel(self):
        self.open_module("功能端口")

    def fkey(self, n):
        self.fkey_run(n)

    # ==================== 点动 ====================
    def jog_start(self, axis, sign):
        if self.estop:
            self.toast("急停状态下禁止运动")
            return
        if self.mode != "manual":
            self.toast("自动模式下禁止手动点动")
            return
        if not self.enable:
            self.toast("请先按住【使能】键，再按手动键")
            return
        self.jog_axis = (axis, sign)
        if not hasattr(self, "jog_timer"):
            self.jog_timer = QTimer(self)
            self.jog_timer.timeout.connect(self._jog_tick)
        self._jog_tick()
        self.jog_timer.start(60)

    def jog_end(self):
        self.jog_timer_stop()

    def jog_timer_stop(self):
        if hasattr(self, "jog_timer"):
            self.jog_timer.stop()

    def _jog_tick(self, dt=None):
        if not self.enable or self.estop:
            self.jog_timer_stop()
            return
        now = time.monotonic()
        if dt is None:
            dt = now - getattr(self, "_jog_t", now)
            dt = max(0.005, min(dt, 0.12))
        self._jog_t = now
        axis, sign = self.jog_axis
        q0, ej0 = list(self.q), list(self.ej)
        k = self.speed / 100.0
        if self.ext:
            idx = axis if axis < 2 else 0
            self.ej[idx] += sign * 60.0 * k * dt
            self.ej[idx] = max(-360000.0, min(360000.0, self.ej[idx]))
        elif self.coord == "关节运动":
            v = self.rb.vmax[axis] * 0.5 * k * dt
            lo, hi = self.rb.limits[axis]
            self.q[axis] = max(lo, min(hi, self.q[axis] + sign * v))
        else:
            self._cart_step(axis, sign, k * dt)
        # ---------- 枪头防碰撞：接触到管件表面即回退 ----------
        g = self._gun_gap()
        if g < 1.0:
            self.q, self.ej = q0, ej0
            self.jog_timer_stop()
            self.toast(f"枪头距工件 {g:+.1f} mm，已阻止继续运动")
            self.log("防碰撞：枪头接近工件表面，运动被阻止")
        self._refresh_all()

    def _gun_gap(self):
        """枪头端点到管件表面的间隙（mm），远离时为 999"""
        try:
            pts = self.rb.link_points(self.q)
            T = self.rb.fk(self.q)
            tip = np.array(pts[6]) + T[:3, 2] * getattr(R, "TOOL_LEN", 300.0)
        except Exception:
            return 999.0
        import view3d
        tcx, tcz, tread, ty0, ty1 = view3d.tube_geom()
        if not (ty0 <= tip[1] <= ty1):
            return 999.0
        return math.hypot(tip[0] - tcx, tip[2] - tcz) - tread

    def _cart_step(self, axis, sign, k):
        lin = 150.0 * k
        rot = 30.0 * k
        T = self.tcp_T()
        if axis < 3:
            d = [0.0, 0.0, 0.0]
            d[axis] = sign * lin
            if self.coord == "基坐标系":
                T2 = R.trans(*d) @ T
            elif self.coord == "用户坐标系":
                U = self.uframe_T()
                T2 = U @ R.trans(*d) @ np.linalg.inv(U) @ T
            else:
                T2 = T @ R.trans(*d)
        else:
            ang = sign * rot
            ax = "XYZ"[axis - 3]
            if self.coord == "基坐标系":
                Rd = R.rotate_axis(ax, ang)[:3, :3]
                T2 = T.copy()
                T2[:3, :3] = Rd @ T[:3, :3]
            elif self.coord == "用户坐标系":
                U = self.uframe_T()
                Rd = U[:3, :3] @ R.rotate_axis(ax, ang)[:3, :3] @ U[:3, :3].T
                T2 = T.copy()
                T2[:3, :3] = Rd @ T[:3, :3]
            else:
                T2 = T @ R.rotate_axis(ax, ang)
        # 反算关节
        T_fl = T2 @ np.linalg.inv(self.tool_T())
        q, info = self.rb.solve_ik(T_fl, list(self.q))
        if info["ok"]:
            self.q = list(q)
        else:
            self.toast("该方向已到达工作空间边界")

    # ==================== 程序运行 ====================
    def _rows(self):
        return self.programs.get(self.cur_prog, [])

    def prog_run(self):
        if self.estop:
            self.toast("急停状态下不能运行程序")
            return
        if not self.cur_prog or not self._rows():
            self.toast("没有可运行的程序")
            return
        if self.prog_dirty(self.cur_prog):
            self.toast("程序引用的点已变动，请先在【管理-基础程序】执行【校验】")
            return
        if self.mode == "manual":
            self.toast("提示：当前为手动模式，程序以仿真方式运行")
        if self.run_state == "paused":
            self.run_state = "running"
            self.free_move = False
            self.log("程序继续运行")
            self._refresh_all()
            self._open_run_page()
            return
        self.free_move = False
        self.pc = 0
        self.branch_skip = {}
        self.loop_stack = []
        self.call_stack = []
        self.call_args = []            # 与 call_stack 同步的子程序参数栈
        self.cur_motion = None
        self.path_q = []
        self.cur_wait = None
        self.cycle_done = 0
        self.wait_t = 0
        self.step_once = False
        self.run_state = "running"
        self.log(f"程序运行：{self.cur_prog}")
        self._refresh_all()
        self._open_run_page()

    def _open_run_page(self):
        if self.page is None or getattr(self, "page_kind", "") != "run":
            from pages import run_page
            self.page_kind = "run"
            self.open_page("程序运行 · " + (self.cur_prog or ""), run_page(self))

    def _key_lights(self):
        """左键列状态灯：运行中 ▶ 亮、暂停 II 亮、已停止 ■ 亮"""
        rs = getattr(self, "run_state", "idle")
        for nm, on in (("k4", rs == "running" or getattr(self, "free_move", False)),
                       ("k3", rs == "paused"), ("k2", rs == "stopped")):
            k = getattr(self, nm, None)
            if k is not None and k.isChecked() != bool(on):
                k.setChecked(bool(on))
                k.update()

    def prog_pause(self):
        """暂停 / 继续（再按一次接着走），任何时候都有反馈"""
        if self.estop:
            self.toast("急停状态下不能运行")
            return
        if getattr(self, "free_move", False):
            self.free_move = False
            self.cur_motion = None
            self.log("点动停止")
            self._refresh_all()
            return
        if self.run_state == "running":
            self.run_state = "paused"
            self.log(f"程序暂停（第 {self.pc + 1} 行）")
        elif self.run_state == "paused":
            self.run_state = "running"
            self.log("程序继续运行")
        else:
            self.toast("当前没有正在运行的程序")
        self._refresh_all()

    def prog_stop(self):
        """程序停止：运行中 / 暂停 都立刻停在当前位置，输出复位"""
        if self.estop:
            self.toast("急停状态下程序已停止")
        busy = self.run_state in ("running", "paused") or getattr(self, "free_move", False)
        self.free_move = False
        self.cur_motion = None
        self.cur_wait = None
        self.cur_ej = None
        self.ej_bg = None
        self.path_q = []
        self.step_once = False
        self.ej_run = [None, None]
        for i in range(18):
            self.io_y[i] = 0
        if busy:
            self.run_state = "stopped"
            self.log(f"程序停止，机器人停在当前位置（第 {self.pc + 1} 行）")
        else:
            self.toast("程序已停止")
        self._refresh_all()

    def prog_step(self):
        """单步执行：走一条指令后自动停在暂停状态"""
        if self.estop:
            self.toast("急停状态下不能运行")
            return
        if not self._rows():
            self.toast("没有可运行的程序")
            return
        if self.run_state == "running":
            self.toast("程序正在运行，请先暂停")
            return
        self.free_move = False
        self.step_once = True
        self.run_state = "running"
        self.log(f"单步执行（第 {self.pc + 1} 行）")
        self._refresh_all()
        self._open_run_page()

    def prog_stepback(self):
        if not self.stepback_en:
            self.toast("步退功能未开启（配置-开关选项）")
            return
        if not self.history:
            self.toast("已在程序起点，无法继续步退")
            return
        self.run_state = "paused"
        self.cur_motion = None
        self.path_q = []
        pc, q, ej, io = self.history.pop()
        self.q = list(q)
        self.ej = list(ej)
        self.io_y = list(io)
        self.pc = pc
        self.log(f"步退到第 {pc + 1} 行")
        self._refresh_all()

    # ---------------- 引擎 ----------------
    def _tick(self, dt=None):
        self.t_clock += 1
        # 用真实时间推进，避免界面重绘拖慢导致程序比设定慢
        now = time.monotonic()
        if dt is None:
            dt = now - getattr(self, "_last_t", now)
            dt = max(0.001, min(dt, 0.2))
        self._last_t = now
        # 系统实时全局变量：GV246-256 关节角、GV212-216 附加轴角度，随姿态刷新
        if self.t_clock % 10 == 0:
            sync_sys_gv(self)
        if self.t_clock % 20 == 0:
            self._status()
        # 附加轴持续转动
        for i in range(2):
            r = self.ej_run[i]
            if r:
                self.ej[i] += r[0] * r[1] * 6.0 * dt
        if self.run_state != "running" and not getattr(self, "free_move", False):
            if self.ej_run[0] or self.ej_run[1]:
                self._refresh_all()
            return
        if getattr(self, "ej_bg", None):
            # 后台执行的附加轴：随节拍一直转，不挡后面的运动
            m = self.ej_bg
            rem = m["q1"] - self.ej[m["i"]]
            st = m["rate"] * dt
            if abs(rem) <= st + 1e-9:
                self.ej[m["i"]] = m["q1"]
                self.ej_bg = None
            else:
                self.ej[m["i"]] += st if rem > 0 else -st
            self._refresh_all()
        if self.cur_ej is not None:
            m = self.cur_ej
            m["t"] += dt
            kk = min(1.0, m["t"] / m["dur"])
            ks = kk * kk * (3 - 2 * kk)
            self.ej[m["i"]] = m["q0"] + (m["q1"] - m["q0"]) * ks
            if kk >= 1.0:
                self.cur_ej = None
                self.pc += 1
            self._refresh_all()
            return
        if self.cur_motion is not None:
            m = self.cur_motion
            m["t"] += dt
            k = min(1.0, m["t"] / m["dur"])
            ks = k * k * (3 - 2 * k)
            self.q = [m["q0"][i] + (m["q1"][i] - m["q0"][i]) * ks for i in range(6)]
            if k >= 1.0:
                self.cur_motion = None
                if self.path_q:          # 圆弧路点还没走完，接着走下一段
                    q1, spd = self.path_q.pop(0)
                    self._start_motion(q1, spd)
                    self._refresh_all()
                    return
                if getattr(self, "free_move", False):   # 点动（运行至点/零点/单条曲线）到此结束
                    self.free_move = False
                    self.step_once = False
                    self.log("点动到位")
                    self._refresh_all()
                    return
                self.pc += 1
                if self.step_once:
                    self.step_once = False
                    self.run_state = "paused"
            self._refresh_all()
            return
        if self.cur_wait is not None:
            self.cur_wait -= dt
            if self.cur_wait <= 0:
                self.cur_wait = None
                self.pc += 1
            self._refresh_all()
            return
        self._exec()

    def _exec(self):
        rows = self._rows()
        while self.pc in getattr(self, "branch_skip", {}):
            self.pc = self.branch_skip.pop(self.pc)
        if self.pc >= len(rows):
            # 子程序跑完 → 回到调用它的程序的下一条
            if getattr(self, "call_stack", None):
                back, pc2 = self.call_stack.pop()
                if getattr(self, "call_args", None):
                    self.call_args.pop()
                self.log(f"子程序 {self.cur_prog} 结束，返回 {back}")
                self.cur_prog = back
                self.pc = pc2
                return
            self.cycle_done += 1
            times = self.run_cfg["times"]
            if self.run_cfg["mode"] == "循环运动" and (times == 0 or self.cycle_done < times):
                self.pc = 0
                self.log(f"循环 {self.cycle_done} 完成，重新开始")
                return
            self.run_state = "idle"
            self.log("程序运行结束")
            self._refresh_all()
            return
        ins = rows[self.pc]
        self.history.append((self.pc, list(self.q), list(self.ej), list(self.io_y)))
        del self.history[:-200]
        k, p = ins.kind, ins.p
        from model import KEXEC
        k = KEXEC.get(k, k)

        # ---------- 偏移指令 ----------
        if ins.cat == "偏移指令":
            pend = self._do_offset(ins.kind, p)
            if not pend:
                self.pc += 1
            return

        # ---------- 全局变量操作（赋值框是一个表达式） ----------
        if k == "GV":
            tgt = int(p.get("变量序号", p.get("目标", 0)) or 0)
            op = p.get("运算符号", p.get("运算符", "="))
            mod = p.get("赋值方式")          # 旧数据才有这个字段
            raw = p.get("赋值", p.get("源值", 0))

            # 赋值框就是一个表达式：常量 / GV_编号 / GVA(编号)，可 + - * / 依次运算
            if mod == "变量" and not isinstance(raw, str):
                raw = f"GV_{int(float(raw or 0))}"
            elif mod == "GVA" and not isinstance(raw, str):
                raw = f"GVA({int(float(raw or 0))})"
            src = self._gv_expr(raw)
            cur = self.gv[tgt]
            if op == "=":
                self.gv[tgt] = src
            elif op == "+=":
                self.gv[tgt] = cur + src
            elif op == "-=":
                self.gv[tgt] = cur - src
            elif op == "/=":
                self.gv[tgt] = cur / src if src else cur
            elif op == "*=":
                self.gv[tgt] = cur * src
            elif op == "+":
                self.gv[tgt] = cur + src
            elif op == "-":
                self.gv[tgt] = cur - src
            elif op == "*":
                self.gv[tgt] = cur * src
            elif op == "/":
                self.gv[tgt] = cur / src if src else cur
            elif op == "+1":
                self.gv[tgt] = cur + 1
            elif op == "-1":
                self.gv[tgt] = cur - 1
            self.log(f"GV_{tgt} = {self.gv[tgt]:g}")
            self.pc += 1
            return

        # ---------- 逻辑指令 ----------
        if k in ("IF", "ELSE_IF", "ELSE IF"):
            if self._cond(p):
                self._mark_branch(self.pc)      # 进这条分支，后面的 ELSE/ELSE IF 全跳过
                self.pc += 1
            else:
                j, br = self._next_branch(self.pc)
                self.pc = j if br == "ELSE IF" else j + 1
            return

        if k == "ELSE":
            self.pc = self._match_if(self.pc) + 1
            return

        if k == "END_IF":
            self.pc += 1
            return

        if k == "WHILE":
            self.guard = getattr(self, "guard", 0) + 1
            if self.guard > 200000:
                self.guard = 0
                self.run_state = "idle"
                self.toast("循环次数超限，已停止")
                return
            if self._cond(p):
                self.pc += 1
            else:
                self.guard = 0
                self.pc = self._match_while(self.pc) + 1
            return

        if k == "END_WHILE":
            self.pc = self._find_while_back(self.pc)
            return

        if k == "BREAK":
            self.pc = self._match_while(self._find_while_back(self.pc)) + 1
            return

        if k == "CONTINUE":
            self.pc = self._find_while_back(self.pc)
            return

        if k == "JMP":
            lab = p.get("标签", "")
            for i, r in enumerate(rows):
                if r.kind == "LABEL" and r.p.get("标签") == lab:
                    self.pc = i + 1
                    return
            self.pc += 1
            return

        if k == "LABEL":
            self.pc += 1
            return

        if k == "读参数":
            no = int(p.get("参数号", 1) or 1)
            var = int(p.get("写入变量", 0) or 0)
            args = self.call_args[-1] if getattr(self, "call_args", None) else []
            raw = args[no - 1] if 1 <= no <= len(args) else "0"
            try:
                val = (self._gv_expr(raw) if hasattr(self, "_gv_expr")
                       else float(raw))
            except Exception:
                val = 0.0
            if 0 <= var < len(self.gv):
                self.gv[var] = float(val)
            self.log(f"读参数：param{no} = {raw} → GV_{var}")
            self.pc += 1
            return

        if k == "SUB_CALL":
            nm = p.get("子程序名称") or p.get("子程序名", "")
            args = [s.strip() for s in str(p.get("参数") or "").split(",") if s.strip()]
            if self.programs.get(nm):
                self.call_stack.append((self.cur_prog, self.pc + 1))
                self.call_args.append(args)          # 供子程序里的「读参数」取用
                self.cur_prog = nm
                self.pc = 0
                self.log(f"调用子程序 {nm}" + (f"（参数 {', '.join(args)}）" if args else ""))
            else:
                self.log(f"子程序 {nm} 不存在")
                self.pc += 1
            return

        if k == "等待":
            wt = p.get("等待类型") or p.get("事件类型") or "输入端口"
            ok = None
            if "全局变量" in wt:
                gid = int(p.get("变量序号", p.get("全局变量", 0)) or 0)
                val = float(self.gv[gid]) if 0 <= gid < len(self.gv) else 0.0
                if wt == "全局变量(值判断)":
                    tgt = p.get("目标值", 0)
                    if p.get("目标来源") == "全局变量":
                        tg = int(tgt or 0)
                        tgt = float(self.gv[tg]) if 0 <= tg < len(self.gv) else 0.0
                    else:
                        try:
                            tgt = float(str(tgt).strip() or 0)
                        except ValueError:
                            tgt = 0.0
                    op = p.get("比较符号", "≠")
                    ok = {"=": val == tgt, "≠": val != tgt, ">": val > tgt,
                          "<": val < tgt, ">=": val >= tgt, "<=": val <= tgt}.get(op, val != tgt)
                else:
                    ok = bool(val)          # 逻辑判断：非 0 视为成立
            else:
                # 端口号 / 端口值 支持多端口：7-8-9 与 0-1-0（省略 X 前缀，0 低 1 高）
                pr = str(p.get("端口号") or p.get("输入端口号") or "0")
                pv = str(p.get("端口值") or "1")
                xs = [s.strip().lstrip("Xx") for s in pr.replace("，", "-").split("-") if s.strip()]
                ls = [s.strip() for s in pv.replace("，", "-").split("-") if s.strip()]
                res = []
                for i4, sx in enumerate(xs):
                    try:
                        xi = int(sx)
                    except ValueError:
                        continue
                    try:
                        lv = int(ls[i4]) if i4 < len(ls) else int(ls[0])
                    except (ValueError, IndexError):
                        lv = 1
                    res.append(self.io_x[xi] == lv)
                if res:
                    ok = all(res) if p.get("事件关系", "与") == "与" else any(res)
                else:
                    ok = True
            if ok:
                self.wait_t = 0
                self.pc += 1
            else:
                self.wait_t = getattr(self, "wait_t", 0) + 0.03
                tmo = p.get("超时时长", p.get("超时", 0))
                if tmo and self.wait_t * 1000 > tmo:
                    self.wait_t = 0
                    if p.get("超时后继续等待"):
                        return                   # 超时后继续等
                    self.log(f"等待 {wt} 超时")
                    self.pc += 1
            return

        if k == "曲线运动":
            off = self.off_pending or self.off_zone
            # 圆运动：起点 / 圆心点 / 圆面点 走整圈
            if p.get("运动类型") == "圆运动":
                p0 = self.points.get(p.get("起点"))
                pc = self.points.get(p.get("圆心点"))
                pf = self.points.get(p.get("圆面点"))
                if p0 is not None and pc is not None and pf is not None:
                    path = self._circle_path(p0, pc, pf)
                    if path:
                        self.off_pending = None
                        self.log(f"圆运动：起点 {p0.name}，圆心 {pc.name}，"
                                 f"圆面点 {pf.name}，{len(path)} 段插补")
                        self._start_path(path, p.get("运动速度", p.get("速度", 300)))
                        return
            # 圆弧运动：起点 / 中间点 / 终点 三点插补，真画一段圆弧
            p0 = self.points.get(p.get("起点"))
            pm = self.points.get(p.get("中间点"))
            p2 = self.points.get(p.get("终点"))
            if p0 is not None and pm is not None and p2 is not None:
                path = self._arc_path(p0, pm, p2)
                if path:
                    self.off_pending = None
                    self.log(f"圆弧运动：{p0.name} → {pm.name} → {p2.name}，"
                             f"{len(path)} 段插补")
                    self._start_path(path, p.get("速度", p.get("运动速度", 300)))
                    return
            pid = p.get("运动至点", p.get("终点", p.get("起点")))
            pt = self.points.get(pid)
            if pt is None:
                self.toast(f"第 {self.pc + 1} 行目标点无效")
                self.pc += 1
                return
            q1 = pt.q
            if off:
                q1 = self._q_with_offset(q1, off)
                self.off_pending = None
                self.log(f"偏移生效：运动至点 {pt.name} 偏移 {off}")
            self._start_motion(q1, p.get("速度", p.get("运动速度", 300)))
            return

        if k == "运动至绝对位置":
            src = p.get("数据源") or "全局变量取值"
            spd = p.get("运行速度", p.get("运动速度", 300))
            gid = int(p.get("全局变量", p.get("全局变量ID", 0)) or 0)
            # 临时点：常量=点ID，全局变量=GV 里存点ID
            if "临时点" in src:
                pid = gid
                if src == "临时点 - 全局变量" and 0 <= gid < len(self.gv):
                    pid = int(self.gv[gid])
                pt = self.points.get(pid)
                if pt is not None:
                    self._start_motion(list(pt.q), spd)
                else:
                    self.pc += 1
                return
            # 全局变量：GV 起始号起连续 6 个 = X Y Z A B C（取址时先取 GV 里的号）
            base = gid
            if "取址" in src and 0 <= gid < len(self.gv):
                base = int(self.gv[gid])
            vals = [float(self.gv[base + i]) if 0 <= base + i < len(self.gv) else 0.0
                    for i in range(6)]
            T = R.make_T(*vals[:3], *vals[3:])
            q1, info = self.rb.solve_ik(T @ np.linalg.inv(self.tool_T(p.get("工具坐标系"))),
                                        list(self.q))
            if info["ok"]:
                self._start_motion(list(q1), spd)
            else:
                self.pc += 1
            return

        if k == "坐标系操作":
            act = p.get("动作") or ""
            if act == "启用":
                self.log(f"启用坐标系变换（{p.get('坐标系类型')}）："
                         f"原 {p.get('原坐标系类型') or '静态'} "
                         f"{p.get('原坐标系序号') if p.get('原坐标系类型') == '动态' else p.get('原坐标系')}"
                         f" → 新 {p.get('新坐标系类型') or '静态'} "
                         f"{p.get('新坐标系序号') if p.get('新坐标系类型') == '动态' else p.get('新坐标系')}")
            elif act == "停止":
                self.log(f"停止坐标系变换（{p.get('坐标系类型')}）")
            elif act == "转换":
                self.log(f"坐标转换：{p.get('转换类型')}，姿态 {p.get('姿态') or '不变换'}，"
                         f"数据源地址 {p.get('数据源地址', 0)}，"
                         f"生成数据地址 {p.get('生成数据地址', 0)}")
            else:
                self.log("用户坐标系创建")
            self.pc += 1
            return

        if k == "输出":
            port = p.get("输出端口号", p.get("输出端口", "Y0"))
            y = int(str(port)[1:])
            self.io_y[y] = int(p.get("输出电平值", p.get("电平", 1)))
            self.log(f"输出 {port}={self.io_y[y]}")
            self.pc += 1
            self._refresh_all()
            return

        if k == "脉冲输出":
            port = p.get("输出端口号", p.get("输出端口", "Y1"))
            y = int(str(port)[1:])
            v = 1 if p.get("极性", "正极性") == "正极性" else 0
            self.io_y[y] = v
            QTimer.singleShot(max(1, int(p.get("脉冲宽度", 5))),
                              lambda yy=y, vv=1 - v: self._pulse_end(yy, vv))
            self.pc += 1
            return

        if k == "延时":
            ms = float(p.get("时长", p.get("时间", 1000)) or 0)
            if str(p.get("参数类型", "常量")) == "变量":
                try:
                    ms = float(self.gv[int(p.get("变量编号", 0) or 0)])
                except (IndexError, TypeError, ValueError):
                    ms = 0.0
            self.cur_wait = max(0.01, ms / 1000.0)
            return

        if k == "等待输入":
            x = int(str(p.get("输入端口", "X0"))[1:])
            lvl = int(p.get("电平", 1))
            tmo = p.get("超时", 5000)
            if not hasattr(self, "wait_t"):
                self.wait_t = 0
            if self.io_x[x] == lvl:
                self.wait_t = 0
                self.pc += 1
            else:
                self.wait_t += 0.03
                if tmo and self.wait_t * 1000 > tmo:
                    self.wait_t = 0
                    self.log(f"等待 {p.get('输入端口')} 超时")
                    self.pc += 1
            return

        if k == "附加轴运动":
            axis = p.get("选择附加轴", p.get("附加轴", "EJ1"))
            idx = 0 if axis == "EJ1" else 1
            if p.get("运动控制", p.get("动作")) == "启动":
                sg = -1 if p.get("运动方向", p.get("方向", "正向")) == "负向" else 1
                self.ej_run[idx] = (sg, float(p.get("运动速度", 50)))
                self.log(f"{axis} {p.get('运动方向', p.get('方向'))}启动 "
                         f"{p.get('运动速度')} r/min")
            else:
                self.ej_run[idx] = None
                self.log(f"{axis} 停止")
            self.pc += 1
            return

        if k == "伴随运动":
            idx = 0 if p.get("附加轴", "EJ1") == "EJ1" else 1
            ang = float(p.get("运动角度", 360) or 360)
            if p.get("转动方向", "正转") == "反转":
                ang = -ang
            spd = max(1.0, float(p.get("运动速度", 50) or 50))
            dur = max(0.25, abs(ang) / (spd * 6.0))
            self.cur_ej = {"i": idx, "q0": self.ej[idx], "q1": self.ej[idx] + ang,
                           "t": 0.0, "dur": dur}
            self.log(f"伴随运动 {p.get('附加轴')} {ang:g}°（{p.get('描述方式')}，"
                     f"{p.get('中间点')}→{p.get('终点')}，{spd:g}，姿态{p.get('姿态')}）")
            return

        if k == "附加轴偏移":
            idx = _ax_idx(p.get("序号") or p.get("选择附加轴") or "EJ1")
            try:
                ang = float(p.get("旋转角度", p.get("偏移值", 0)) or 0)
            except (TypeError, ValueError):
                ang = 0.0
            if p.get("角度来源") == "全局变量":
                gid = 236 + idx              # 说明书：GV236~240 = 附加轴 0~4 偏移角度
                ang = float(self.gv[gid]) if 0 <= gid < len(self.gv) else ang
            if p.get("偏移模式", p.get("偏移类型")) == "圈数":
                ang *= 360.0
            if p.get("方向", p.get("运动方向", "正向")) == "负向":
                ang = -ang
            spd = max(0.1, float(p.get("速度", p.get("运动速度", 20)) or 20))
            dur = max(0.25, abs(ang) / (spd * 6.0))
            if p.get("后台执行"):
                # 后台执行：指令不阻塞，EJ 一边转，后面的运动指令同时走
                self.ej_bg = {"i": idx, "q1": self.ej[idx] + ang,
                              "rate": abs(ang) / max(1e-6, dur)}
                self.log(f"附加轴偏移 EJ{idx + 1} {ang:+g}° 后台执行"
                         f"（{spd:g} 转/分，约 {dur:.2f}s）")
                self.pc += 1
                self._refresh_all()
                return
            self.cur_ej = {"i": idx, "q0": self.ej[idx], "q1": self.ej[idx] + ang,
                           "t": 0.0, "dur": dur}
            self.log(f"附加轴偏移 EJ{idx + 1} {ang:+g}°（{spd:g} 转/分，{dur:.1f}s）")
            return

        if k in ("激光开", "送粉开", "保护气开", "激光关", "送粉关", "保护气关"):
            on = 1 if k.endswith("开") else 0
            if k.startswith("激光"):
                y = 8
            elif k.startswith("保护气"):
                y = 9
            else:
                y = 14
            self.io_y[y] = on
            self.log(f"{k}")
            self.pc += 1
            self._refresh_all()
            return

        if k == "启动焊接":
            self.io_y[8] = 1
            self.weaving = False
            self.log(f"启动焊接 {p.get('焊接电流')}A / {p.get('焊接电压')}V")
            self.pc += 1
            self._refresh_all()
            return

        if k == "停止焊接":
            self.io_y[8] = 0
            self.weaving = False
            self.log("停止焊接")
            self.pc += 1
            self._refresh_all()
            return

        if k == "启动摆弧":
            self.weaving = True
            self.weave_cfg = p
            self.log(f"启动摆弧 {p.get('摆动方式')} {p.get('摆动频率')}Hz "
                     f"幅度{p.get('摆动幅度')}mm{'（原地）' if p.get('原点摆弧') else ''}")
            self.pc += 1
            return

        if k == "停止摆弧":
            self.weaving = False
            self.log("停止摆弧")
            self.pc += 1
            return

        if k == "喷涂开":
            self.io_y[12] = 1
            self.log(f"喷涂开（{p.get('喷枪数量')} 把枪）")
            self.pc += 1
            self._refresh_all()
            return

        if k == "喷涂关":
            self.io_y[12] = 0
            self.log("喷涂关")
            self.pc += 1
            self._refresh_all()
            return

        if k == "附加轴归零":
            ax = p.get("序号", p.get("附加轴", "EJ1"))
            idx = 0 if ax == "EJ1" else 1
            self.ej[idx] = 0.0
            self.log(f"{ax} 归零完成")
            self.pc += 1
            self._refresh_all()
            return

        if k == "禁轴":
            self.log(f"{p.get('动作')} {p.get('附加轴')}")
            self.pc += 1
            return

        if k == "循环开始":
            n = int(p.get("循环次数", 1))
            self.loop_stack.append([self.pc, n])
            self.pc += 1
            return

        if k == "循环结束":
            if self.loop_stack:
                start, n = self.loop_stack[-1]
                if n == 0 or n > 1:
                    if n > 1:
                        self.loop_stack[-1][1] = n - 1
                    self.pc = start + 1
                    return
                self.loop_stack.pop()
            self.pc += 1
            return

        if k == "条件判断":
            x = int(str(p.get("输入端口", "X0"))[1:])
            lvl = int(p.get("电平", 1))
            ok = (self.io_x[x] == lvl) if p.get("条件", "==") == "==" else (self.io_x[x] != lvl)
            if ok:
                self.pc += 1
            else:
                self.pc = max(0, int(p.get("不满足则跳转到行", 0)) - 1)
            return

        if k == "调用程序":
            sub = self.programs.get(p.get("程序名", ""))
            if sub:
                self.call_stack.append((self.cur_prog, self.pc + 1))
                self.cur_prog = p.get("程序名")
                self.pc = 0
            else:
                self.pc += 1
            return

        self.pc += 1

    # ---------- 逻辑指令辅助 ----------
    def _cval(self, v):
        """逻辑指令比较值：常量（6）或变量（GV_6 / MR_6）"""
        if isinstance(v, (int, float)):
            return float(v)
        s = str(v if v is not None else "0").strip().replace(" ", "").upper().replace("_", "")
        if s.startswith("GV") and s[2:].isdigit():
            return float(self.gv[int(s[2:])])
        if s.startswith("MR") and s[2:].isdigit():
            return float(self.io_m[int(s[2:])])
        return float(s)

    def _cond(self, p):
        ct = p.get("条件类型")
        if ct:                                   # 实拍条件类型：输入端口/变量/布尔/PLC/寄存器/输出端口
            try:
                if ct == "布尔":
                    return str(p.get("条件值") or "FALSE").upper() == "TRUE"
                if ct in ("输入端口", "输出端口"):
                    pr = str(p.get("端口号") or "0")
                    pv = str(p.get("电平值") or "1")
                    xs = [s.strip().lstrip("XxYy") for s in pr.replace("，", "-").split("-")
                          if s.strip()]
                    ls = [s.strip() for s in pv.replace("，", "-").split("-") if s.strip()]
                    res = []
                    for i5, sx in enumerate(xs):
                        try:
                            xi = int(sx)
                        except ValueError:
                            continue
                        try:
                            lv = int(ls[i5]) if i5 < len(ls) else int(ls[0])
                        except (ValueError, IndexError):
                            lv = 1
                        arr = self.io_x if ct == "输入端口" else self.io_y
                        res.append(arr[xi] == lv)
                    if not res:
                        return False
                    return all(res) if p.get("事件关系", "与") == "与" else any(res)
                if ct == "PLC":
                    pr = str(p.get("继电器编号") or "0")
                    st = str(p.get("状态") or "1")
                    ms = [s.strip() for s in pr.replace("，", "-").split("-") if s.strip()]
                    ss = [s.strip() for s in st.replace("，", "-").split("-") if s.strip()]
                    res = [self.io_m[int(m)] == (int(ss[i6]) if i6 < len(ss) else 1)
                           for i6, m in enumerate(ms) if m.isdigit() and int(m) < len(self.io_m)]
                    if not res:
                        return False
                    return all(res) if p.get("事件关系", "与") == "与" else any(res)
                # 变量 / 寄存器：GV_变量号 比较符 值
                #   寄存器：值与继电器 M 区比较（实拍 IF(GV_1 == MR_6)）
                left = float(self.gv[int(p.get("变量号", 0))])
                _rv = p.get("值", 0)
                if ct == "寄存器" and not isinstance(_rv, (int, float)) \
                        and not str(_rv).strip().upper().startswith(("GV_", "MR_")):
                    right = float(self.io_m[int(float(str(_rv).strip() or 0))])
                elif ct == "寄存器" and isinstance(_rv, (int, float)):
                    right = float(self.io_m[int(_rv)])
                else:
                    right = self._cval(_rv)
            except (ValueError, IndexError, TypeError):
                return False
            op = p.get("比较符", "==")
            return {"<": left < right, ">": left > right, "==": left == right,
                    "!=": left != right, "<=": left <= right,
                    ">=": left >= right}.get(op, False)
        # 旧口径（左值 / 变量号 / 比较符 / 相对值）
        try:
            left = (self.gv[int(p.get("变量号", 0))]
                    if p.get("左值", "GV变量") != "常量" else float(p.get("变量号", 0)))
            right = (self.gv[int(p.get("比较值", 0))]
                     if p.get("右值") == "GV变量" else float(p.get("比较值", 0)))
        except (ValueError, IndexError, TypeError):
            return False
        op = p.get("比较符", "<")
        return {"<": left < right, ">": left > right, "==": left == right,
                "!=": left != right, "<=": left <= right, ">=": left >= right}.get(op, False)

    def _match_if(self, i):
        rows = self._rows()
        d = 0
        for j in range(i + 1, len(rows)):
            kk = rows[j].kind
            if kk == "IF(条件判断)":
                d += 1
            elif kk == "END_IF":
                if d == 0:
                    return j
                d -= 1
        return len(rows)

    def _mark_branch(self, i):
        """IF / ELSE IF 条件成立时，把本分支后面同级的 ELSE、ELSE IF 登记成
        「跳到 END_IF 之后」，避免执行完 IF 体又顺次掉进 ELSE 体。"""
        rows = self._rows()
        self.branch_skip = getattr(self, "branch_skip", {})
        end = self._match_if(i)
        d = 0
        for j in range(i + 1, end):
            kk = rows[j].kind
            if kk == "IF(条件判断)":
                d += 1
            elif kk == "END_IF":
                d -= 1
            elif kk in ("ELSE", "ELSE IF") and d == 0:
                self.branch_skip[j] = end + 1

    def _next_branch(self, i):
        """IF 条件不成立时跳到的下一分支：返回 (行号, 该行类型)。"""
        rows = self._rows()
        d = 0
        for j in range(i + 1, len(rows)):
            kk = rows[j].kind
            if kk == "IF(条件判断)":
                d += 1
            elif kk == "END_IF":
                if d == 0:
                    return j, "END_IF"
                d -= 1
            elif kk in ("ELSE", "ELSE IF") and d == 0:
                return j, kk
        return len(rows), "END_IF"

    def _match_while(self, i):
        rows = self._rows()
        d = 0
        for j in range(i + 1, len(rows)):
            kk = rows[j].kind
            if kk == "WHILE":
                d += 1
            elif kk == "END_WHILE":
                if d == 0:
                    return j
                d -= 1
        return len(rows)

    def _find_while_back(self, i):
        rows = self._rows()
        d = 0
        for j in range(i - 1, -1, -1):
            kk = rows[j].kind
            if kk == "END_WHILE":
                d += 1
            elif kk == "WHILE":
                if d == 0:
                    return j
                d -= 1
        return 0

    def _pulse_end(self, y, v):
        self.io_y[y] = v
        self._refresh_all()

    def _start_motion(self, q1, speed):
        q0 = list(self.q)
        d = max(abs(q1[i] - q0[i]) for i in range(6))
        dur = max(0.25, min(20.0, d / max(10.0, speed * 0.09)))
        dur /= max(0.05, self.run_cfg["speed"] / 50.0)
        self.cur_motion = {"q0": q0, "q1": list(q1), "t": 0.0, "dur": dur}

    # ---------- 圆弧插补 ----------
    def _circle_path(self, p0, pc, pf, seg=120):
        """圆运动：起点 + 圆心点 + 圆面点 定出整圆，采样成关节路点"""
        A = np.array(self.rb.fk(list(p0.q)))[:3, 3]
        C = np.array(self.rb.fk(list(pc.q)))[:3, 3]
        F = np.array(self.rb.fk(list(pf.q)))[:3, 3]
        r = float(np.linalg.norm(A - C))
        if r < 1e-3:
            return []
        n = np.cross(A - C, F - C)
        nn = np.linalg.norm(n)
        if nn < 1e-9:
            return []
        n = n / nn
        e1 = (A - C) / r
        e2 = np.cross(n, e1)
        e2 /= max(1e-9, np.linalg.norm(e2))
        R0 = np.array(self.rb.fk(list(p0.q)))[:3, :3]
        out = []
        seed = list(p0.q)
        for i in range(1, seg + 1):
            th = 2.0 * np.pi * i / seg
            pos = C + r * (np.cos(th) * e1 + np.sin(th) * e2)
            T = np.eye(4)
            T[:3, :3] = R0
            T[:3, 3] = pos
            qi, info = self.rb.solve_ik(T, seed)
            if not info["ok"]:
                continue
            qi = list(qi)
            out.append(qi)
            seed = qi
        return out

    def _arc_path(self, p0, pm, p2, seg=28):
        """用起点/中间点/终点确定圆弧，采样成关节路点"""
        A = np.array(self.rb.fk(list(p0.q)))[:3, 3]
        B = np.array(self.rb.fk(list(pm.q)))[:3, 3]
        C = np.array(self.rb.fk(list(p2.q)))[:3, 3]
        ab, ac = B - A, C - A
        n = np.cross(ab, ac)
        nn = np.linalg.norm(n)
        if nn < 1e-6:
            return []
        n = n / nn
        # 三点外接圆圆心：在 A 点局部平面内解 2×2 线性方程
        uu, vv, uv = float(ab @ ab), float(ac @ ac), float(ab @ ac)
        den = uu * vv - uv * uv
        if abs(den) < 1e-9:
            return []
        al = vv * (uu - uv) / (2.0 * den)
        be = uu * (vv - uv) / (2.0 * den)
        center = A + al * ab + be * ac
        r = np.linalg.norm(A - center)
        if r < 1e-3:
            return []
        e1 = (A - center) / r
        e2 = np.cross(n, e1)
        e2 /= max(1e-9, np.linalg.norm(e2))

        def ang(x):
            d = x - center
            return float(np.arctan2(np.dot(d, e2), np.dot(d, e1)))

        thB, thC = ang(B), ang(C)
        while thB <= 1e-6:
            thB += 2 * np.pi
        while thC <= thB - 1e-6:
            thC += 2 * np.pi
        T0 = np.array(self.rb.fk(list(p0.q)))
        T2 = np.array(self.rb.fk(list(p2.q)))
        R0, R2 = T0[:3, :3], T2[:3, :3]
        out = []
        seed = list(p0.q)
        for i in range(1, seg + 1):
            k = i / seg
            th = thC * k
            pos = center + r * (np.cos(th) * e1 + np.sin(th) * e2)
            # 姿态用四元数球面插值，绕管件走半圈时枪头始终指向工件
            Rm = self._slerp_R(R0, R2, k)
            T = np.eye(4)
            T[:3, :3] = Rm
            T[:3, 3] = pos
            qi, info = self.rb.solve_ik(T, seed)
            if not info["ok"]:
                continue
            qi = list(qi)
            out.append(qi)
            seed = qi
        return out

    @staticmethod
    def _slerp_R(Ra, Rb, k):
        """旋转矩阵球面插值"""
        def m2q(M):
            t = np.trace(M)
            if t > 0:
                s = np.sqrt(t + 1.0) * 2
                return np.array([0.25 * s,
                                 (M[2, 1] - M[1, 2]) / s,
                                 (M[0, 2] - M[2, 0]) / s,
                                 (M[1, 0] - M[0, 1]) / s])
            i = int(np.argmax(np.diag(M)))
            if i == 0:
                s = np.sqrt(1.0 + M[0, 0] - M[1, 1] - M[2, 2]) * 2
                return np.array([(M[2, 1] - M[1, 2]) / s, 0.25 * s,
                                 (M[0, 1] + M[1, 0]) / s,
                                 (M[0, 2] + M[2, 0]) / s])
            if i == 1:
                s = np.sqrt(1.0 + M[1, 1] - M[0, 0] - M[2, 2]) * 2
                return np.array([(M[0, 2] - M[2, 0]) / s,
                                 (M[0, 1] + M[1, 0]) / s, 0.25 * s,
                                 (M[1, 2] + M[2, 1]) / s])
            s = np.sqrt(1.0 + M[2, 2] - M[0, 0] - M[1, 1]) * 2
            return np.array([(M[1, 0] - M[0, 1]) / s,
                             (M[0, 2] + M[2, 0]) / s,
                             (M[1, 2] + M[2, 1]) / s, 0.25 * s])

        def q2m(q):
            w, x, y, z = q / np.linalg.norm(q)
            return np.array([
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])

        qa, qb = m2q(np.asarray(Ra, float)), m2q(np.asarray(Rb, float))
        dot = float(qa @ qb)
        if dot < 0:
            qb, dot = -qb, -dot
        if dot > 0.9995:
            q = qa + (qb - qa) * k
        else:
            th = math.acos(max(-1.0, min(1.0, dot)))
            q = (math.sin((1 - k) * th) * qa + math.sin(k * th) * qb) / math.sin(th)
        return q2m(q)

    def _start_path(self, waypoints, speed):
        """把一串关节路点排队依次走完（圆弧/圆运动用）"""
        self.path_q = [(list(q), speed) for q in waypoints]
        if not self.path_q:
            self.pc += 1
            return
        q1, spd = self.path_q.pop(0)
        self._start_motion(q1, spd)

    def run_to_zero(self):
        if self.estop:
            return
        self.run_state = "idle"
        self.pc = 0
        self.free_move = True               # 点动，不算程序运行
        self._start_motion([0.0] * 6, 200)
        self.log("运行至零点")
        self._refresh_all()

    def run_to_point(self, pid):
        pt = self.points.get(pid)
        if not pt:
            return
        if self.estop:
            self.toast("急停状态禁止运动")
            return
        self.free_move = True               # 点动，不算程序运行
        self._start_motion(pt.q, 300)
        self.log(f"运行至点 {pt.name}")
        self._refresh_all()

    # ---------- 程序校验（点变动后必须校验） ----------
    POINT_KEYS = ("运动至点", "起点", "中间点", "终点", "目标点")

    def point_refs(self, rows):
        """程序引用的点号集合"""
        out = set()
        for ins in rows or []:
            for k in self.POINT_KEYS:
                v = ins.p.get(k)
                if isinstance(v, int) and v in self.points:
                    out.add(v)
        return out

    def prog_dirty(self, name):
        return name in getattr(self, "dirty", set())

    def mark_dirty_by_point(self, pid):
        """某个点被改动/删除后，把引用它的程序标记为“需校验”"""
        hit = []
        for nm, rows in self.programs.items():
            for ins in rows:
                if any(ins.p.get(k) == pid for k in self.POINT_KEYS):
                    self.dirty.add(nm)
                    hit.append(nm)
                    break
        if hit:
            self.log("需校验的程序：" + "、".join(hit))
        return hit

    def check_prog(self, name):
        """【校验】：按当前点数据重新确认程序轨迹"""
        self.dirty.discard(name)
        rows = self.programs.get(name, [])
        self.log(f"程序【{name}】校验完成，{len(rows)} 条指令，"
                 f"引用 {len(self.point_refs(rows))} 个点")

    # ---------- 单步运行一条曲线（工具条【运行曲线】） ----------
    def curve_run(self, r):
        rows = self._rows()
        if not (0 <= r < len(rows)):
            return self.toast("请先选中一行")
        ins = rows[r]
        if ins.kind not in ("曲线-关节", "曲线-速度", "圆弧运动",
                            "运动至绝对位置", "运动至绝对位置(Mid)"):
            return self.toast("只有曲线/运动指令可以单步运行")
        if self.estop:
            return self.toast("急停状态禁止运动")
        if not self.enable:
            return self.toast("请先按【使能】键，再点【运行曲线】")
        if self.prog_dirty(self.cur_prog):
            return self.toast("程序引用的点已变动，请先执行【校验】")
        pid = ins.p.get("运动至点") or ins.p.get("终点")
        pt = self.points.get(pid)
        if pt is None:
            return self.toast("该指令的运动至点无效")
        self.pc = r
        self.step_once = True
        self.free_move = True               # 单条曲线点动
        self._start_motion(pt.q, ins.p.get("速度", ins.p.get("运行速度", 300)))
        self.log(f"运行曲线 · 第 {r + 1} 行 → 点 {pt.name}")
        self._refresh_all()

    # ---------- 全局变量赋值表达式 ----------
    def _gv_expr(self, raw):
        """赋值框求值：常量 / GV 变量 / GVA 间接寻址，支持 + - * / 与括号。
        变量写法不挑：gv2、GV2、gv_2、GV 2 均按 GV_2 取；gva5、GVA 5、GVA[5]、GVA(5) 均按 GVA(5)。
        括号先算：如 (GV_2+GV_3)*2 先求前两项和再乘第三项。"""
        import re
        s = str(raw if raw is not None else 0).strip().upper()

        def _gva(m):
            a = int(m.group(1))
            try:
                return f"({float(self.gv[int(self.gv[a])])})"
            except Exception:
                return "(0)"

        def _gv(m):
            a = int(m.group(1))
            try:
                return f"({float(self.gv[a])})"
            except Exception:
                return "(0)"

        # 写法校验：最多 3 个值；用满 3 个值时前两个必须带括号先算
        try:
            from pages import expr_operands
            _n, _ok = expr_operands(raw)
            if not _ok:
                if raw not in self._gv_warned:
                    self._gv_warned.add(raw)
                    self.log(f"赋值式写法不合规（最多 3 个值，3 值时须 (前两个)*第三个），按 0 处理：{raw}")
                return 0.0
        except Exception:
            pass
        s = re.sub(r"GVA\s*[\(\[]?\s*(\d+)\s*[\)\]]?", _gva, s)
        s = re.sub(r"GV\s*_?\s*(\d+)", _gv, s)
        if len(re.findall(r"\d+(?:\.\d+)?", s)) > 3:
            return 0.0
        if not s or not re.fullmatch(r"[0-9.+\-*/() ]+", s):
            return 0.0
        try:
            return float(eval(s, {"__builtins__": {}}, {}))
        except Exception:
            return 0.0

    # ---------- 偏移指令 ----------
    def _offset_of(self, p):
        """取偏移量：X/Y/Z（3 值）或 X/Y/Z/A/B/C（6 值）。
        数据源=全局变量时固定取 GV200~GV205（说明书编址表），界面不再给首址。"""
        six = any(k in p for k in ("A偏移量", "A 偏移"))
        axes = ("X", "Y", "Z", "A", "B", "C") if six else ("X", "Y", "Z")
        try:
            if p.get("数据源") == "全局变量":
                return tuple(float(self.gv[200 + i]) for i in range(len(axes)))
            out = []
            for a in axes:
                v = p.get(f"{a}轴偏移量", p.get(f"{a} 偏移", 0))
                out.append(float(v or 0))
            return tuple(out)
        except Exception:
            return (0.0,) * len(axes)

    def _off_base(self, off, crd, uid=None):
        """把偏移量从指令给定的坐标系旋到基坐标系（平移量随坐标系转向）"""
        if not off or len(off) < 3:
            return off
        v = np.array([off[0], off[1], off[2]], float)
        try:
            if crd == "用户坐标系" or (isinstance(crd, str) and crd.startswith("u")):
                v = self.uframe_T(uid)[:3, :3] @ v
            elif crd == "工具坐标系" or (isinstance(crd, str) and crd.startswith("t")):
                v = self.tcp_T()[:3, :3] @ v
        except Exception:
            pass
        return tuple(v) + tuple(off[3:])

    def _q_with_offset(self, q, off):
        if not off or not any(abs(v) > 1e-9 for v in off):
            return list(q)
        T = self.rb.fk(list(q)).copy()
        T[0, 3] += off[0]
        T[1, 3] += off[1]
        T[2, 3] += off[2]
        if len(off) >= 6 and any(abs(v) > 1e-9 for v in off[3:6]):
            import math as _m
            a, b, c = (_m.radians(off[3]), _m.radians(off[4]), _m.radians(off[5]))
            Rz = np.array([[ _m.cos(c), -_m.sin(c), 0],
                           [ _m.sin(c),  _m.cos(c), 0],
                           [0, 0, 1]])
            Ry = np.array([[ _m.cos(b), 0, _m.sin(b)],
                           [0, 1, 0],
                           [-_m.sin(b), 0, _m.cos(b)]])
            Rx = np.array([[1, 0, 0],
                           [0,  _m.cos(a), -_m.sin(a)],
                           [0,  _m.sin(a),  _m.cos(a)]])
            T[:3, :3] = (Rz @ Ry @ Rx) @ T[:3, :3]
        q2, info = self.rb.solve_ik(T, list(q))
        return list(q2) if info["ok"] else list(q)

    def _off_uid(self, p):
        """坐标系序号（u0_基座 / gg / u2_轴心 …）→ uframes 的键"""
        nm = p.get("坐标系序号") or p.get("用户坐标系")
        if not nm:
            return None
        for k, v in getattr(self, "uframes", {}).items():
            if v[0] == nm:
                return k
        return None

    def _do_offset(self, kind, p):
        """偏移指令执行；返回 True 表示由运动引擎推进 pc"""
        if kind == "偏移量":
            self.off_pending = self._off_base(self._offset_of(p), p.get("坐标系类型"),
                                              self._off_uid(p))
            self.log(f"偏移量 {self.off_pending}（{p.get('坐标系类型')}），作用于下一条曲线")
        elif kind == "位姿偏移":
            off = self._off_base(self._offset_of(p), p.get("坐标系类型"), self._off_uid(p))
            sp = p.get("期望速度", 200)
            self._start_motion(self._q_with_offset(self.q, off), sp)
            _o = "(" + ", ".join(f"{float(v):g}" for v in off) + ")"
            self.log(f"位姿偏移 {_o}（{p.get('曲线类型')}），速度 {sp:g}，"
                     f"先偏移当前点再走下一曲线")
            return True
        elif kind == "启动轮廓偏移":
            # 说明书表3：添加项目只有用户坐标系；方向/幅度由 GV200/201/202 与 GV205 旋转量给出
            self.off_zone = (float(self.gv[200]), float(self.gv[201]), float(self.gv[202]))
            self.off_rot = float(self.gv[205])
            self.log(f"启动轮廓偏移：{p.get('用户坐标系', 'u0')}，GV200~202 "
                     f"{tuple(round(v, 1) for v in self.off_zone)}，旋转量 GV205 = {self.off_rot:g}")
        elif kind == "停止轮廓偏移":
            self.off_zone = None
            self.off_rot = 0.0
            self.log("停止轮廓偏移")
        elif kind == "启动区间偏移":
            self.off_zone = self._offset_of(p)
            self.log(f"区间偏移开始 {self.off_zone}（{p.get('坐标系类型')}）")
        elif kind == "停止区间偏移":
            self.off_zone = None
            self.log("区间偏移结束")
        elif kind == "启动坐标系偏移":
            self.log(f"启动坐标系偏移（{p.get('坐标系类型')}）："
                     f"{p.get('原坐标系')} → {p.get('新坐标系')}")
        elif kind == "停止坐标系偏移":
            self.log("停止坐标系偏移")
        elif kind == "附加轴偏移":
            idx = _ax_idx(p.get("序号") or p.get("附加轴") or "EJ1")
            try:
                ang = float(p.get("旋转角度", p.get("偏移角度", 0)) or 0)
            except (TypeError, ValueError):
                ang = 0.0
            if p.get("角度来源") == "全局变量":
                gid = 236 + idx
                ang = float(self.gv[gid]) if 0 <= gid < len(self.gv) else ang
            if p.get("偏移模式") == "圈数":
                ang *= 360.0
            if p.get("方向", "正向") == "负向":
                ang = -ang
            self.ej[idx] += ang
            self.log(f"附加轴偏移：EJ{idx + 1} {ang:+g}°"
                     f"{'，后台执行' if p.get('后台执行') else ''}")
            self._refresh_all()
        elif kind == "动态偏移":
            en = p.get("操作类型", "使能") == "使能"
            self.off_pending = (self._off_base(self._offset_of(dict(p)), p.get("坐标系类型"),
                                               self._off_uid(p))
                                if en else None)
            self.log(f"动态偏移（{p.get('坐标系类型')}）：{p.get('操作类型', '使能')}，"
                     f"偏移起始ID = {p.get('偏移起始ID', 1)}，"
                     f"累计起始ID = {p.get('累计起始ID', 1)}，周期 = {p.get('偏移周期', 1)}")
        else:
            self.log(kind)
        return False


def _auto_scale():
    """按屏幕工作区自动缩放整个界面，避免超出屏幕。"""
    try:
        import ctypes
        from ctypes import wintypes
        box = wintypes.RECT()
        ctypes.windll.user32.SystemParametersInfoW(0x0030, 0, ctypes.byref(box), 0)
        aw, ah = box.right - box.left, box.bottom - box.top
    except Exception:
        return 1.0
    if aw <= 0 or ah <= 0:
        return 1.0
    k = min(1.0, (aw - 8) / 1520.0, (ah - 24) / 700.0)
    if k < 0.985:
        os.environ["QT_SCALE_FACTOR"] = f"{max(0.6, k):.3f}"
    return k


def main():
    _auto_scale()
    app = QApplication(sys.argv)
    app.setFont(QFont("Microsoft YaHei UI", 9))
    w = Pendant()
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()

