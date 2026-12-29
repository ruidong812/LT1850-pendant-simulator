# -*- coding: utf-8 -*-
"""示教器各功能页面（对照说明书 表2.6）"""

import math
import os

import numpy as np
from PySide6.QtCore import Qt, QPoint, QEvent, QObject
from PySide6.QtGui import QColor, QFont
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import (QApplication, QCheckBox, QComboBox, QDialog,
                               QDialogButtonBox,
                               QDoubleSpinBox, QFormLayout, QFrame, QGridLayout,
                               QHBoxLayout, QHeaderView, QInputDialog, QLabel, QLineEdit,
                               QListWidget,
                               QListWidgetItem, QMenu, QMessageBox, QPushButton,
                               QToolButton,
                               QScrollArea, QSlider, QSpinBox, QStackedWidget, QTableWidget,
                               QTableWidgetItem, QTabWidget, QTextEdit,
                               QVBoxLayout, QWidget)

import robot as R
from model import (CATALOG, CURVE_POINTS, CURVE_TYPES, INSTR_SPEC, SYS_GV, SUBOPS,
                   SUBPRESET, Instr, Point, sync_sys_gv, sys_gv_values)

C_HI = "#1b6fc0"
C_SUB = "#5c7d95"
C_WARN = "#c8821a"

_ATT_AX = ("EJ1", "EJ2", "EJ3", "EJ4", "EJ5")


def _att_gv_no(ax):
    """附加轴偏移：EJ1~EJ5 的角度全局变量号 = GV236~GV240（说明书 GV 编址表）"""
    a = str(ax or "EJ1").upper()
    return 236 + (_ATT_AX.index(a) if a in _ATT_AX else 0)


import re as _re


def norm_expr(s):
    """赋值表达式规范化：gv2 / GV2 / gv_2 → GV_2；gva5 / GVA 5 / GVA[5] → GVA(5)。
    其余字符（数字、+ - * /、括号、空格）原样保留。"""
    t = str(s if s is not None else "")
    t = _re.sub(r"(?i)\bgva\s*[\(\[]?\s*(\d+)\s*[\)\]]?", r"GVA(\1)", t)
    t = _re.sub(r"(?i)\bgv\s*_?\s*(\d+)", r"GV_\1", t)
    return t.strip()


_TOK_RE = _re.compile(r"GVA\(\d+\)|GV_\d+|\d+(?:\.\d+)?|[-+*/()]")


def _expr_parse(t):
    """把赋值式解析成小树：('val',记号) / ('paren',子) / ('neg',符号,子) / ('bin',符号,左,右)"""
    toks = _TOK_RE.findall(t)
    if "".join(toks) != t.replace(" ", ""):
        raise ValueError("bad char")
    pos = [0]

    def peek():
        return toks[pos[0]] if pos[0] < len(toks) else None

    def nxt():
        tk = peek()
        pos[0] += 1
        return tk

    def expr():
        node = term()
        while peek() in ("+", "-"):
            node = ("bin", nxt(), node, term())
        return node

    def term():
        node = factor()
        while peek() in ("*", "/"):
            node = ("bin", nxt(), node, factor())
        return node

    def factor():
        tk = peek()
        if tk in ("+", "-"):
            return ("neg", nxt(), factor())
        if tk == "(":
            nxt()
            inner = expr()
            if peek() != ")":
                raise ValueError("no )")
            nxt()
            return ("paren", inner)
        if tk is None or tk in "+-*/)":
            raise ValueError("no value")
        nxt()
        return ("val", tk)

    node = expr()
    if pos[0] != len(toks):
        raise ValueError("tail")
    return node


def _expr_nval(node):
    k = node[0]
    if k == "val":
        return 1
    if k == "paren":
        return _expr_nval(node[1])
    if k == "neg":
        return _expr_nval(node[2])
    return _expr_nval(node[2]) + _expr_nval(node[3])


def expr_operands(s):
    """数赋值式里用了几个值（常量 / GV 变量 / GVA 变量），并检查写法是否合规。
    返回 (个数, 是否合法)。规则：
      · 最多 3 个值（说明书口径）；
      · 用满 3 个值时，前两个值必须用括号括住先算，再与第三个值运算：
        (GV_2+GV_3)*GV_4 合规，GV_2+GV_3*GV_4 不合规。"""
    t = norm_expr(s)
    if not t:
        return 0, False
    try:
        node = _expr_parse(t)
    except Exception:
        return 0, False
    n = _expr_nval(node)
    if n == 0 or n > 3:
        return n, False
    if n == 3:
        root = node
        while root[0] == "paren":
            root = root[1]
        if root[0] != "bin":
            return n, False
        left, right = root[2], root[3]
        # 前两个值要在同一个括号里，且是左侧先算，右侧只挂 1 个值
        if not (left[0] == "paren" and _expr_nval(left) == 2
                and _expr_nval(right) == 1):
            return n, False
    return n, True


def _split_terms(t):
    """按顶层运算符切开：返回 (项文本列表, 运算符列表)。括号组算一项，一元正负号跟着项走。"""
    toks = _TOK_RE.findall(t)
    if not toks or "".join(toks) != t.replace(" ", ""):
        return None
    items, ops, buf, depth, expect = [], [], "", 0, True
    for tk in toks:
        if tk == "(":
            depth += 1
            buf += tk
        elif tk == ")":
            depth -= 1
            buf += tk
            if depth == 0:
                items.append(buf)
                buf, expect = "", False
        elif depth == 0 and tk in "+-*/":
            if expect and tk in "+-":
                buf += tk                  # 一元正负号
            else:
                ops.append(tk)
                expect = True
        else:
            buf += tk
            if depth == 0:
                items.append(buf)
                buf, expect = "", False
    if buf:
        items.append(buf)
    if len(items) != len(ops) + 1:
        return None
    return items, ops


def _flat_terms(t):
    """中序摊平：含 2 个以上值的括号组会被拆开，得到按出现顺序的值与运算符。"""
    r = _split_terms(t)
    if not r:
        return None
    items, ops = r
    oi, oo = [], []
    for i, it in enumerate(items):
        if i:
            oo.append(ops[i - 1])
        s = it.strip()
        inner = s[1:-1] if (s.startswith("(") and s.endswith(")")) else None
        if inner is not None:
            try:
                if _expr_nval(_expr_parse(inner)) >= 2:
                    sub = _flat_terms(inner)
                    if sub:
                        si, so = sub
                        oi.append(si[0])
                        for k in range(1, len(si)):
                            oo.append(so[k - 1])
                            oi.append(si[k])
                        continue
            except Exception:
                pass
        oi.append(s)
    return oi, oo


def auto_paren(s):
    """3 个值时自动补括号：(v1 op v2) op v3 —— 保证前两个先算，再与第三个运算。
    已经写成 (前两个) op 第三个 的原样不动；1～2 个值也原样返回。"""
    t = norm_expr(s)
    r = _flat_terms(t)
    if not r:
        return t
    items, ops = r
    if len(items) != 3 or len(ops) != 2:
        return t
    return f"({items[0]}{ops[0]}{items[1]}){ops[1]}{items[2]}"


def cond_val(s):
    """逻辑指令比较值：常量（6）或变量（GV_6 / MR_6），输入 gv6、mr6 都自动规范。
    非法输入原样保留，由执行器按常量解析，静默修正不弹提示。"""
    t = str(s if s is not None else "").strip().replace(" ", "")
    if not t:
        return "0"
    low = t.lower().replace("_", "")
    for pre, tag in (("gv", "GV"), ("mr", "MR")):
        if low.startswith(pre):
            num = low[2:]
            if num.isdigit():
                return f"{tag}_{int(num)}"
            return t
    try:
        f = float(t)
    except ValueError:
        return t
    return f"{f:g}"


def cond_val_text(v):
    """把存下来的比较值格式化成程序行里的写法"""
    if isinstance(v, (int, float)):
        return f"{float(v):g}"
    t = str(v or "0").strip()
    up = t.upper()
    if up.startswith(("GV_", "MR_")):
        return t
    try:
        return f"{float(t):g}"
    except ValueError:
        return t


def cond_reg_text(v):
    """条件类型=寄存器：值这一格是继电器 M 编号（实拍 6 → MR_6），也可直接写 GV_n"""
    if isinstance(v, (int, float)):
        return f"MR_{int(v)}"
    t = str(v or "0").strip()
    if t.upper().startswith(("GV_", "MR_")):
        return cond_val(t)
    try:
        return f"MR_{int(float(t))}"
    except ValueError:
        return t


C_OK = "#1f8f4e"
C_ERR = "#c0392b"


def lab(t, color=None, size=12, bold=False):
    w = QLabel(t)
    f = QFont("Microsoft YaHei UI", size)
    f.setBold(bold)
    w.setFont(f)
    if color:
        w.setStyleSheet(f"color:{color}")
    return w


def btn(t, fn, primary=False, w=0):
    b = QPushButton(t)
    b.clicked.connect(fn)
    if primary:
        b.setObjectName("primary")
    if w:
        b.setFixedWidth(w)
    return b


def tbl(headers, widths=None, stretch_last=False):
    t = QTableWidget(0, len(headers))
    t.setHorizontalHeaderLabels(headers)
    t.verticalHeader().setVisible(False)
    t.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
    t.setSelectionMode(QTableWidget.SelectionMode.SingleSelection)
    t.setAlternatingRowColors(True)
    t.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
    if widths:
        for i, w in enumerate(widths):
            t.setColumnWidth(i, w)
    t.horizontalHeader().setStretchLastSection(stretch_last)
    return t


def fmt_page(items, on_gen=None, gen_text="生成程序", note=None, cols=1,
             preset=None, on_cancel=None):
    """通用参数页：items = [(名称, 类型, 默认值, 选项)]"""
    w = QWidget()
    v = QVBoxLayout(w)
    v.setContentsMargins(0, 0, 0, 0)
    host = QWidget()
    f = QFormLayout(host)
    f.setContentsMargins(0, 0, 0, 0)
    f.setHorizontalSpacing(8)
    f.setVerticalSpacing(6)
    eds = {}
    for name, typ, val, opts in items:
        if preset and preset.get(name) is not None:
            val = preset[name]
        if typ == "choice":
            e = QComboBox()
            e.addItems(opts)
            e.setCurrentText(str(val))
        elif typ == "num":
            e = QSpinBox()
            e.setRange(int(opts[0]), int(opts[1]))
            e.setValue(int(val))
        elif typ == "fnum":
            e = QDoubleSpinBox()
            e.setRange(float(opts[0]), float(opts[1]))
            e.setDecimals(2)
            e.setValue(float(val))
        elif typ == "bool":
            e = QCheckBox()
            e.setChecked(bool(val))
        else:
            e = QLineEdit(str(val))
        e.setMaximumWidth(240)
        eds[name] = e
        f.addRow(name, e)
    v.addWidget(host)
    if note:
        n = lab(note, C_SUB, 10)
        n.setWordWrap(True)
        v.addWidget(n)
    if on_gen:
        h = QHBoxLayout()
        h.addWidget(btn(gen_text, lambda: on_gen(eds), True))
        if on_cancel:
            h.addWidget(btn("取消", on_cancel))
        h.addStretch(1)
        v.addLayout(h)
    v.addStretch(1)
    return w


# ==================== 点 ====================
class PointDialog(QDialog):
    def __init__(self, app, pt=None):
        super().__init__(app)
        self.app = app
        self.setWindowTitle("点信息")
        self.setStyleSheet(app.styleSheet())
        self.setMinimumWidth(430)
        v = QVBoxLayout(self)
        f = QFormLayout()
        _nid = pt.pid if pt else (max(app.points) + 1 if app.points else 1)
        self.ed_name = QLineEdit(pt.name if pt else f"点{_nid}")
        f.addRow("点号", lab(f"{_nid}", C_HI))
        f.addRow("点名称", self.ed_name)
        self.cmb_tool = QComboBox()
        for tid, t in app.tools.items():
            self.cmb_tool.addItem(f"{t[0]} (ID {tid})", tid)
        if pt:
            self.cmb_tool.setCurrentIndex(max(0, self.cmb_tool.findData(pt.tool)))
        f.addRow("工具坐标系", self.cmb_tool)
        v.addLayout(f)
        self.jl = []
        g = QGridLayout()
        for i in range(6):
            lb = lab(f"J{i + 1}  0.0", size=12)
            lb.setFont(QFont("Consolas", 10))
            self.jl.append(lb)
            g.addWidget(lb, i // 3, i % 3)
        v.addLayout(g)
        self.lab_xyz = lab("", C_HI)
        self.lab_xyz.setFont(QFont("Consolas", 9))
        v.addWidget(self.lab_xyz)
        h = QHBoxLayout()
        h.addWidget(btn("读取当前点", self.read, primary=True))
        h.addStretch(1)
        h.addWidget(btn("保存", self.accept))
        h.addWidget(btn("取消", self.reject))
        v.addLayout(h)
        self.q = list(pt.q) if pt else list(app.q)
        self.refresh()

    def read(self):
        self.q = list(self.app.q)
        self.refresh()

    def refresh(self):
        for i, lb in enumerate(self.jl):
            lb.setText(f"J{i + 1} {self.q[i]:8.2f}")
        T = self.app.rb.fk(self.q) @ self.app.tool_T(self.cmb_tool.currentData())
        x, y, z, A, B, C = R.T_to_pose(T)
        self.lab_xyz.setText(f"TCP  X{x:8.2f}  Y{y:8.2f}  Z{z:8.2f}   "
                             f"A{A:6.2f}  B{B:6.2f}  C{C:6.2f}")


class PointPickDialog(QDialog):
    """运动至点：直接打开【管理-点】的点列表，选中后点【引用】。"""

    def __init__(self, app, cur=None):
        super().__init__(app)
        self.app = app
        self.pid = None
        self.setWindowTitle("点列表")
        self.setStyleSheet(app.styleSheet())
        self.resize(650, 400)
        v = QVBoxLayout(self)
        v.setContentsMargins(8, 8, 8, 8)
        v.setSpacing(6)
        v.addWidget(lab("选择要引用的点（单选）", C_SUB, 11))
        self.t = tbl(["序号", "名称", "工具", "J1", "J2", "J3", "J4", "J5", "J6"],
                     [46, 132, 92, 48, 48, 48, 48, 48, 48])
        self.t.verticalHeader().setDefaultSectionSize(21)
        for pid in sorted(app.points):
            pt = app.points[pid]
            r = self.t.rowCount()
            self.t.insertRow(r)
            vals = [str(pt.pid), pt.name, app.tools.get(pt.tool, ["t0"])[0]]
            vals += [f"{q:.2f}" for q in pt.q]
            for c, val in enumerate(vals):
                self.t.setItem(r, c, QTableWidgetItem(val))
        v.addWidget(self.t, 1)
        if cur is not None:
            for r in range(self.t.rowCount()):
                if self.t.item(r, 0).text() == str(cur):
                    self.t.selectRow(r)
                    self.t.scrollToItem(self.t.item(r, 0))
                    break
        h = QHBoxLayout()
        h.addStretch(1)
        h.addWidget(btn("引用", self.ref, True, 96))
        h.addWidget(btn("取消", self.reject, False, 96))
        v.addLayout(h)
        self.t.doubleClicked.connect(lambda *_: self.ref())

    def ref(self):
        r = self.t.currentRow()
        if r < 0:
            QMessageBox.information(self, "点列表", "请先选择一个点")
            return
        self.pid = int(self.t.item(r, 0).text())
        self.accept()


class ProgDetailDialog(QDialog):
    """程序内容详情（只读），可跳去编辑。"""

    def __init__(self, app, name):
        super().__init__(app)
        self.app = app
        self.name = name
        self.goto_edit = False
        self.setWindowTitle(f"程序内容 - {name}")
        self.setStyleSheet(app.styleSheet())
        self.resize(720, 460)
        v = QVBoxLayout(self)
        v.setContentsMargins(8, 8, 8, 8)
        v.setSpacing(6)
        rows = app.programs.get(name, [])
        info = lab(f"程序名称：{name}    指令数：{len(rows)}", C_SUB, 11)
        v.addWidget(info)
        t = tbl(["序号", "程序内容", "备注"], [56, 470], stretch_last=True)
        t.verticalHeader().setDefaultSectionSize(21)
        for i, ins in enumerate(rows):
            t.insertRow(i)
            t.setItem(i, 0, QTableWidgetItem(str(i + 1)))
            t.setItem(i, 1, QTableWidgetItem(describe(app, ins)))
            t.setItem(i, 2, QTableWidgetItem(getattr(ins, "remark", "")))
        v.addWidget(t, 1)
        h = QHBoxLayout()
        h.addStretch(1)
        h.addWidget(btn("打开编辑", self.edit_it, True, 110))
        h.addWidget(btn("返回", self.reject, False, 96))
        v.addLayout(h)

    def edit_it(self):
        self.goto_edit = True
        self.accept()


def prog_manage_page(app):
    """管理-基础程序：程序列表（单选），【详情】直接进入程序内容编辑页。"""
    w = QWidget()
    v = QVBoxLayout(w)
    v.setContentsMargins(0, 0, 0, 0)
    v.setSpacing(4)

    cap = lab("程序列表", C_SUB, 11)
    cap.setAlignment(Qt.AlignmentFlag.AlignCenter)
    v.addWidget(cap)

    t = tbl(["序号", "程序名称", "指令数", "引用点数", "状态"], [50, 236, 70, 74],
            stretch_last=True)
    t.setSelectionMode(QTableWidget.SelectionMode.SingleSelection)
    t.verticalHeader().setDefaultSectionSize(22)
    v.addWidget(t, 1)

    def names():
        kd = getattr(app, "prog_kind", {}) or {}
        return [n for n in sorted(app.programs) if kd.get(n, "基础程序") == "基础程序"]

    def fill():
        r0 = t.currentRow()
        t.blockSignals(True)
        t.setRowCount(0)
        for i2, nm in enumerate(names()):
            rows = app.programs[nm]
            pids = app.point_refs(rows)
            t.insertRow(i2)
            dirty = app.prog_dirty(nm)
            for c, val in enumerate([str(i2 + 1), nm, str(len(rows)), str(len(pids)),
                                     "需校验" if dirty else "正常"]):
                it = QTableWidgetItem(val)
                it.setFlags(it.flags() & ~Qt.ItemFlag.ItemIsEditable)
                it.setToolTip(val)
                if c == 4:
                    it.setForeground(QColor(C_WARN if dirty else C_OK))
                    if dirty:
                        it.setToolTip("引用的点已变动，运行前必须【校验】")
                t.setItem(i2, c, it)
        t.blockSignals(False)
        if t.rowCount():
            t.selectRow(min(max(r0, 0), t.rowCount() - 1))

    def cur_name():
        r = t.currentRow()
        return None if r < 0 else t.item(r, 1).text()

    def open_prog():
        nm = cur_name()
        if nm is None:
            return app.toast("请先选择一个程序")
        app.cur_prog = nm
        app.cur_tab = "管理"
        app.force_edit = True
        app._page_back = lambda: app.open_module("基础程序")
        app.open_module("基础程序")

    def save_as():
        nm = cur_name()
        if nm is None:
            return app.toast("请先选择一个程序")
        text, ok = QInputDialog.getText(app, "另存为", "新程序名称：",
                                        QLineEdit.EchoMode.Normal, f"{nm}_副本")
        if not ok:
            return
        newnm = (text or "").strip()
        if not newnm:
            return app.toast("程序名称不能为空")
        if newnm in app.programs:
            return app.toast(f"程序名称【{newnm}】已存在，请换个名称")

        rows = app.programs[nm]
        pids = []
        for ins in rows:
            pid = ins.p.get("运动至点")
            if isinstance(pid, int) and pid in app.points and pid not in pids:
                pids.append(pid)

        mode = "reuse"
        if pids:
            mb = QMessageBox(app)
            mb.setWindowTitle("建立新点")
            mb.setIcon(QMessageBox.Icon.Question)
            mb.setText(f"该程序引用了 {len(pids)} 个点，是否为另存的新程序建立新点？")
            mb.setInformativeText(
                "是：复制这些点（位置、姿态、工具坐标系全部与原点和一致），"
                "新程序引用新点\n"
                "否：新程序直接引用原程序的点\n"
                "取消：放弃本次另存为")
            mb.setStandardButtons(QMessageBox.StandardButton.Yes
                                  | QMessageBox.StandardButton.No
                                  | QMessageBox.StandardButton.Cancel)
            mb.setDefaultButton(QMessageBox.StandardButton.Yes)
            r = mb.exec()
            if r == QMessageBox.StandardButton.Cancel:
                app.log("另存为已取消")
                return
            mode = "new" if r == QMessageBox.StandardButton.Yes else "reuse"

        remap = {}
        if mode == "new":
            used = {pp.name for pp in app.points.values()}
            for pid in pids:
                src = app.points[pid]
                base = f"{src.name}_副本"
                cand, kk = base, 2
                while cand in used:
                    cand = f"{base}{kk}"
                    kk += 1
                used.add(cand)
                nid = max(app.points) + 1 if app.points else 1
                app.points[nid] = Point(nid, cand, list(src.q), src.tool)
                remap[pid] = nid
            app.log("另存为：新建点 " + "、".join(
                f"{remap[k]}-{app.points[remap[k]].name}" for k in remap))

        newrows = []
        for ins in rows:
            ni = Instr(ins.cat, ins.kind, dict(ins.p))
            ni.remark = getattr(ins, "remark", "")
            pid = ni.p.get("运动至点")
            if isinstance(pid, int) and pid in remap:
                ni.p["运动至点"] = remap[pid]
            newrows.append(ni)
        app.programs[newnm] = newrows
        app.dirty.discard(newnm)
        app.log(f"程序【{nm}】另存为【{newnm}】，共 {len(newrows)} 条指令")
        fill()
        for i2, x in enumerate(names()):
            if x == newnm:
                t.selectRow(i2)

    def dele():
        nm = cur_name()
        if nm is None:
            return app.toast("请先选择一个程序")
        if QMessageBox.question(app, "删除程序", f"确认删除程序【{nm}】？") \
                != QMessageBox.StandardButton.Yes:
            return
        app.programs.pop(nm, None)
        app.dirty.discard(nm)
        if getattr(app, "cur_prog", None) == nm:
            app.cur_prog = None
        app.log(f"删除程序【{nm}】")
        fill()

    t.doubleClicked.connect(lambda *_: open_prog())

    def check():
        nm = cur_name()
        if nm is None:
            return app.toast("请先选择一个程序")
        app.check_prog(nm)
        app.toast(f"程序【{nm}】校验完成")
        fill()

    h = QHBoxLayout()
    for txt, fn, pr in (("校验", check, False), ("另存为", save_as, False),
                        ("详情", open_prog, True), ("删除", dele, False)):
        h.addWidget(btn(txt, fn, pr, 110))
    h.addStretch(1)
    v.addLayout(h)

    fill()
    return w


def prog_entry(app):
    """基础程序：新建 tab 建一个空程序；管理 tab 列基础程序；详情直接进编辑页。"""
    if getattr(app, "force_edit", False):
        app.force_edit = False
        return prog_page(app)
    if getattr(app, "cur_tab", "新建") == "管理":
        app._page_back = None
        return prog_manage_page(app)
    app.new_prog_kind = "基础程序"
    app.cur_prog = None
    app._page_back = None
    return prog_page(app)


def mod_entry(app):
    """模块化程序：新建一个 / 管理列表（只列模块化程序）"""
    if getattr(app, "force_edit", False):
        app.force_edit = False
        return prog_page(app)
    if getattr(app, "cur_tab", "新建") == "管理":
        app._page_back = None
        return mod_manage_page(app)
    app.new_prog_kind = "模块化程序"
    app.cur_prog = None
    app._page_back = None
    return prog_page(app)


def mod_manage_page(app):
    """管理-模块化程序：程序列表 + 详情 / 生成 / 另存为 / 删除（照实拍）"""
    w = QWidget()
    v = QVBoxLayout(w)
    v.setContentsMargins(0, 0, 0, 0)
    v.setSpacing(4)
    cap = lab("程序列表", C_SUB, 11)
    cap.setAlignment(Qt.AlignmentFlag.AlignCenter)
    v.addWidget(cap)
    t = tbl(["序号", "程序名称"], [56, 300], stretch_last=True)
    t.setSelectionMode(QTableWidget.SelectionMode.SingleSelection)
    t.verticalHeader().setDefaultSectionSize(22)
    v.addWidget(t, 1)

    def names():
        kd = getattr(app, "prog_kind", {}) or {}
        return [n for n in sorted(app.programs) if kd.get(n) == "模块化程序"]

    def fill():
        r0 = t.currentRow()
        t.blockSignals(True)
        t.setRowCount(0)
        for i, nm in enumerate(names()):
            t.insertRow(i)
            for c, val in enumerate([str(i + 1), nm]):
                it = QTableWidgetItem(val)
                it.setFlags(it.flags() & ~Qt.ItemFlag.ItemIsEditable)
                t.setItem(i, c, it)
        t.blockSignals(False)
        if t.rowCount():
            t.selectRow(min(max(r0, 0), t.rowCount() - 1))

    def cur():
        r = t.currentRow()
        return None if r < 0 else t.item(r, 1).text()

    def detail():
        nm = cur()
        if nm is None:
            return app.toast("请先选择一个模块化程序")
        app.cur_prog = nm
        app.cur_tab = "管理"
        app.force_edit = True
        app._page_back = lambda: app.open_module("模块化程序")
        app.open_module("模块化程序")

    def gen():
        """生成：把该模块化程序展开成一份基础程序（名称为 原名_生成）"""
        nm = cur()
        if nm is None:
            return app.toast("请先选择一个模块化程序")
        base, k = f"{nm}_生成", 2
        newnm = base
        while newnm in app.programs:
            newnm, k = f"{base}{k}", k + 1
        rows = []
        for ins in app.programs.get(nm, []):
            ni = Instr(ins.cat, ins.kind, dict(ins.p))
            ni.remark = getattr(ins, "remark", "")
            rows.append(ni)
        app.programs[newnm] = rows
        app.prog_kind[newnm] = "基础程序"
        app.dirty.discard(newnm)
        app.log(f"模块化程序【{nm}】生成基础程序【{newnm}】，{len(rows)} 条指令")
        app.toast(f"已生成基础程序【{newnm}】", 2400)
        fill()

    def save_as():
        nm = cur()
        if nm is None:
            return app.toast("请先选择一个模块化程序")
        text, ok = QInputDialog.getText(app, "另存为", "新程序名称：",
                                        QLineEdit.EchoMode.Normal, f"{nm}_副本")
        if not ok:
            return
        newnm = (text or "").strip()
        if not newnm:
            return app.toast("程序名称不能为空")
        if newnm in app.programs:
            return app.toast(f"程序名称【{newnm}】已存在，请换个名称")
        rows = []
        for ins in app.programs.get(nm, []):
            ni = Instr(ins.cat, ins.kind, dict(ins.p))
            ni.remark = getattr(ins, "remark", "")
            rows.append(ni)
        app.programs[newnm] = rows
        app.prog_kind[newnm] = "模块化程序"
        app.dirty.discard(newnm)
        app.log(f"模块化程序【{nm}】另存为【{newnm}】")
        fill()

    def dele():
        nm = cur()
        if nm is None:
            return
        if QMessageBox.question(app, "删除", f"确认删除模块化程序【{nm}】？") \
                != QMessageBox.StandardButton.Yes:
            return
        app.programs.pop(nm, None)
        app.prog_kind.pop(nm, None)
        app.dirty.discard(nm)
        if getattr(app, "cur_prog", None) == nm:
            app.cur_prog = None
        app.log(f"删除模块化程序【{nm}】")
        fill()

    t.doubleClicked.connect(lambda *_: detail())
    h = QHBoxLayout()
    for txt, fn, pr in (("详情", detail, True), ("生成", gen, False),
                        ("另存为", save_as, False), ("删除", dele, False)):
        h.addWidget(btn(txt, fn, pr, 110))
    h.addStretch(1)
    v.addLayout(h)
    fill()
    return w


def points_entry(app):
    """点：新建 tab 只建立一个点；管理 tab 列出所有点"""
    if getattr(app, "cur_tab", "新建") == "管理":
        app._page_back = None
        return points_page(app)
    app._page_back = None
    return point_new_page(app)


def point_new_page(app):
    """新建-点：一个点的名称 / 工具 / 用户坐标系 / 关节角 / 附加轴 / 直角坐标（照实拍）"""
    w = QWidget()
    v = QVBoxLayout(w)
    v.setContentsMargins(0, 0, 0, 0)
    v.setSpacing(4)
    cap = lab("新建 - 点", C_SUB, 11)
    cap.setAlignment(Qt.AlignmentFlag.AlignCenter)
    v.addWidget(cap)

    r1 = QHBoxLayout()
    r1.setSpacing(6)
    next_id = max(app.points) + 1 if app.points else 1
    ed_name = QLineEdit(f"点{next_id}")
    ed_name.setFixedWidth(150)
    cmb_tool = QComboBox()
    for tid, tl in app.tools.items():
        cmb_tool.addItem(tl[0], tid)
    cmb_tool.setFixedWidth(120)
    cmb_ucs = QComboBox()
    for uid, u in app.uframes.items():
        cmb_ucs.addItem(u[0], uid)
    cmb_ucs.setFixedWidth(120)
    cb_ucs = QCheckBox("不启用")
    r1.addWidget(lab("名称", C_SUB, 11))
    r1.addWidget(ed_name)
    r1.addSpacing(10)
    r1.addWidget(lab("工具", C_SUB, 11))
    r1.addWidget(cmb_tool)
    r1.addSpacing(10)
    r1.addWidget(lab("UCS", C_SUB, 11))
    r1.addWidget(cmb_ucs)
    r1.addWidget(cb_ucs)
    r1.addStretch(1)
    v.addLayout(r1)

    jsp = []
    ej_sp = QDoubleSpinBox()
    ej_sp.setRange(-360.0, 360.0)
    ej_sp.setDecimals(2)
    ej_sp.setValue(float(app.ej[0]) if app.ej else 0.0)
    xyz = []
    body = QGridLayout()
    body.setHorizontalSpacing(8)
    body.setVerticalSpacing(4)
    for i in range(6):
        sp = QDoubleSpinBox()
        sp.setRange(-999.0, 999.0)
        sp.setDecimals(2)
        sp.setValue(float(app.q[i]))
        sp.setFixedWidth(120)
        jsp.append(sp)
        body.addWidget(lab(f"J{i + 1}", C_SUB, 11), i, 0)
        body.addWidget(sp, i, 1)
    body.addWidget(lab("EJ1", C_SUB, 11), 0, 3)
    body.addWidget(ej_sp, 0, 4)
    for r, nm in enumerate(("X", "Y", "Z", "roll", "pitch", "yaw")):
        e = QLineEdit("")
        e.setReadOnly(True)
        e.setFixedWidth(120)
        e.setStyleSheet("background:#eef4fa;color:#5b7085;border:1px solid #cfe0ee;"
                        "border-radius:3px;padding:2px 6px;")
        xyz.append(e)
        body.addWidget(lab(nm, C_SUB, 11), r, 5)
        body.addWidget(e, r, 6)
    body.setColumnStretch(2, 1)
    v.addLayout(body, 1)

    def upd_cart():
        T = app.rb.fk(list(app.q)) @ app.tool_T(cmb_tool.currentData())
        x, y, z, A, B, C = R.T_to_pose(T)
        for e, val in zip(xyz, (x, y, z, A, B, C)):
            e.setText(f"{val:.2f}")

    def read_now():
        for i, sp in enumerate(jsp):
            sp.setValue(float(app.q[i]))
        ej_sp.setValue(float(app.ej[0]) if app.ej else 0.0)
        upd_cart()

    for sp in jsp:
        sp.valueChanged.connect(lambda *_: upd_cart())
    cmb_tool.currentIndexChanged.connect(lambda *_: upd_cart())

    def create():
        nm = (ed_name.text() or "").strip() or f"点{next_id}"
        if any(pp.name == nm for pp in app.points.values()):
            return app.toast(f"点名称【{nm}】已存在，请换个名称")
        pid = max(app.points) + 1 if app.points else 1
        app.points[pid] = Point(pid, nm, [float(sp.value()) for sp in jsp],
                                cmb_tool.currentData())
        app.log(f"新建点 {pid}-{nm}，工具 {cmb_tool.currentText()}")
        app.toast(f"已建立点 {pid}-{nm}", 2400)
        ed_name.setText(f"点{pid + 1}")

    h = QHBoxLayout()
    h.addWidget(btn("当前位置", read_now, False, 100))
    h.addStretch(1)
    h.addWidget(btn("新建", create, True, 100))
    v.addLayout(h)
    upd_cart()
    return w


def points_page(app):
    w = QWidget()
    v = QVBoxLayout(w)
    v.setContentsMargins(0, 0, 0, 0)
    t = tbl(["ID", "名称", "工具", "引用", "J1", "J2", "J3", "J4", "J5", "J6"],
            [40, 104, 76, 40, 52, 52, 52, 52, 52, 52])

    def fill():
        t.setRowCount(0)
        for pid in sorted(app.points):
            p = app.points[pid]
            ref = sum(1 for pr in app.programs.values()
                      for ins in pr
                      if ins.kind in ("曲线-关节", "曲线-速度", "圆弧运动",
                                      "运动至绝对位置", "运动至绝对位置(Mid)", "曲线运动")
                      and ins.p.get("运动至点") == pid)
            r = t.rowCount()
            t.insertRow(r)
            vals = [str(p.pid), p.name, app.tools.get(p.tool, ["t0"])[0], str(ref)]
            vals += [f"{q:.1f}" for q in p.q]
            for c, val in enumerate(vals):
                t.setItem(r, c, QTableWidgetItem(val))
    fill()
    v.addWidget(t, 1)

    def sel():
        r = t.currentRow()
        return None if r < 0 else int(t.item(r, 0).text())

    def new():
        d = PointDialog(app)
        if d.exec():
            pid = max(app.points) + 1 if app.points else 1
            nm = (d.ed_name.text() or "").strip() or f"点{pid}"
            if any(pp.name == nm for pp in app.points.values()):
                app.toast(f"点名称【{nm}】已存在，请换个名称")
                return
            app.points[pid] = Point(pid, nm, d.q, d.cmb_tool.currentData())
            app.log(f"新建点 {pid}-{app.points[pid].name}")
            fill()

    def detail():
        pid = sel()
        if pid is None:
            return app.toast("请先选择一个点")
        p = app.points[pid]
        d = PointDialog(app, p)
        if d.exec():
            nm = (d.ed_name.text() or "").strip() or p.name
            if any(pp.pid != pid and pp.name == nm for pp in app.points.values()):
                app.toast(f"点名称【{nm}】已存在，请换个名称")
                return
            p.name = nm
            p.q = d.q
            p.tool = d.cmb_tool.currentData()
            hit = app.mark_dirty_by_point(pid)
            app.log(f"点 {pid} 已修改" + (
                "；需校验的程序：" + "、".join(hit) if hit else "（暂无程序引用）"))
            if hit:
                app.toast(f"点 {pid} 已修改，请在【管理-基础程序】校验：{'、'.join(hit)}", 3200)
            fill()

    def run_to():
        pid = sel()
        if pid is None:
            return app.toast("请先选择一个点")
        app.run_to_point(pid)

    def dele():
        pid = sel()
        if pid is None:
            return
        if QMessageBox.question(app, "删除点", f"确认删除点 {pid}？") != QMessageBox.StandardButton.Yes:
            return
        app.points.pop(pid, None)
        hit = app.mark_dirty_by_point(pid)
        app.log(f"删除点 {pid}" + ("；需校验：" + "、".join(hit) if hit else ""))
        fill()

    def teach_here():
        pid = max(app.points) + 1 if app.points else 1
        app.points[pid] = Point(pid, f"点{pid}", [round(a, 1) for a in app.q], app.tool_id)
        app.log(f"示教当前位姿为 点{pid}")
        fill()

    h = QHBoxLayout()
    for txt, fn, pr in (("新建", new, True), ("示教当前点", teach_here, False),
                        ("编辑", detail, False), ("运行至该点", run_to, False),
                        ("删除", dele, False)):
        h.addWidget(btn(txt, fn, pr))
    h.addStretch(1)
    v.addLayout(h)
    return w


# ==================== 程序 ====================
def _disp_w(s):
    """显示宽度：中文等全角字符算 2 个字符"""
    return sum(2 if ord(ch) > 127 else 1 for ch in s)


def _disp_pad(s, width):
    return s + " " * max(0, width - _disp_w(s))


def prog_text(app, name=None):
    """把整份程序拼成可复制的纯文本（序号 / 程序内容 / 备注）"""
    nm = name or getattr(app, "cur_prog", None) or "程序"
    rows = app.programs.get(nm, [])
    out = [f"程序名称：{nm}",
           f"指令数：{len(rows)}",
           ""]
    if True:
        h = (getattr(app, "hole_map", {}) or {}).get(nm)
        if h:
            try:
                out.insert(2, f"孔：Φ{h.get('r', 8.0) * 2:g}  孔边让开 {h.get('clear', 0.0):g}mm")
            except Exception:
                pass
    out.append(_disp_pad("序号", 6) + _disp_pad("程序内容", 62) + "备注")
    for i, ins in enumerate(rows, 1):
        try:
            txt = describe(app, ins)
        except Exception:
            txt = f"{ins.cat} / {ins.kind}"
        note = str(getattr(ins, "remark", "") or "")
        line = _disp_pad(str(i), 6) + _disp_pad(txt, 62) + note
        if _disp_w(txt) >= 61 and note:
            line = (_disp_pad(str(i), 6) + txt + "\n"
                    + " " * 68 + note)
        out.append(line)
    return "\n".join(out)


def prog_export_txt(app, name=None):
    """整份程序存成 txt（UTF-8 BOM + CRLF，记事本直接可读）→ 返回保存路径"""
    from PySide6.QtWidgets import QFileDialog
    nm = name or getattr(app, "cur_prog", None) or "程序"
    _base = "D:\\激光熔覆" if os.path.isdir("D:\\激光熔覆") else os.path.expanduser("~/Documents")
    d = os.path.join(_base, nm + ".txt")
    path, _ = QFileDialog.getSaveFileName(app, "导出程序 TXT", d, "文本文件 (*.txt)")
    if not path:
        return ""
    with open(path, "w", encoding="utf-8-sig", newline="\r\n") as f:
        f.write(prog_text(app, nm))
    try:
        app.log(f"程序 {nm} 已导出到 {path}")
    except Exception:
        pass
    return path


def describe(app, ins):
    k, p = ins.kind, ins.p

    def pt_name(key):
        pt = app.points.get(p.get(key))
        return pt.name if pt else "?"

    def gv(n):
        return f"GV_{n}"

    def _sm():
        v = p.get("平滑比")
        return "" if v in (None, "", "None") else f"；平滑比 = {v}"

    def _sp():
        return p.get("运动速度", p.get("速度"))

    if k == "圆弧运动":
        return (f"圆弧运动：起点({pt_name('起点')})→中间点({pt_name('中间点')})"
                f"→终点({pt_name('终点')})；速度 = {_sp()}" + _sm())
    if k in ("曲线-关节", "曲线-速度"):
        mt = p.get("运动类型") or {"曲线-关节": "关节运动",
                                   "曲线-速度": "直线运动"}.get(k, "直线运动")
        if mt == "圆弧运动" or p.get("中间点") or p.get("终点"):
            return (f"曲线-圆弧运动：起点({pt_name('起点')})→中间点({pt_name('中间点')})"
                    f"→终点({pt_name('终点')})；速度 = {_sp()}" + _sm())
        if mt == "圆运动":
            s = f"曲线-圆运动：起点({pt_name('起点')})"
            if p.get("圆心点"):
                s += f"，圆心点({pt_name('圆心点')})"
            if p.get("圆面点"):
                s += f"，圆面点({pt_name('圆面点')})"
            return f"{s}；速度 = {_sp()}" + _sm()
        return (f"曲线-{mt}：运动至点({pt_name('运动至点')})；速度 = {_sp()}"
                + _sm())
    if k == "输出":
        return (f"输出：{p.get('输出端口号', p.get('输出端口'))}"
                f"={p.get('输出电平值', p.get('电平'))}")
    if k == "坐标系操作":
        def _x(t, nm, gid):
            return f"{t or '静态'} {gid if t == '动态' else nm}"
        act = p.get("动作") or ""
        if act == "启用":
            s = (f"启用坐标系变换（{p.get('坐标系类型') or '用户&工具'}）："
                 f"原 {_x(p.get('原坐标系类型'), p.get('原坐标系'), p.get('原坐标系序号'))} → "
                 f"新 {_x(p.get('新坐标系类型'), p.get('新坐标系'), p.get('新坐标系序号'))}")
            if p.get("坐标系类型") in ("工具", "用户&工具"):
                s += f"，新工具坐标系 = {p.get('新工具坐标系')}"
            return s
        if act == "停止":
            return f"停止坐标系变换（{p.get('坐标系类型') or '用户&工具'}）"
        if act == "创建":
            return "用户坐标系创建"
        if act == "转换":
            return (f"坐标转换：{p.get('转换类型')}，"
                    f"{_x(p.get('用户坐标系类型'), p.get('用户坐标系'), p.get('用户坐标系ID'))}，"
                    f"姿态 {p.get('姿态') or '不变换'}，数据源地址 {p.get('数据源地址', 0)}，"
                    f"生成数据地址 {p.get('生成数据地址', 0)}")
        return "坐标系操作"
    if k == "点位坐标计算":
        def _g3(n):
            return gv(p.get(n, 0)) if str(p.get(n, "")) != "" else "—"
        s = (f"点位坐标计算：点ID = {p.get('点ID')}，用户坐标系 = "
             f"{p.get('用户坐标系') or '不使能'}"
             + ("（使能）" if p.get("使能", True) else ""))
        return (s + f"，VAR2COORD ({_g3('全局变量ID')}, {_g3('全局变量ID2')}, "
                f"{_g3('全局变量ID3')})")
    if k == "工艺变量操作":
        return (f"工艺变量操作：{p.get('操作类型') or 'TV -> GV'}，"
                f"数量 {p.get('操作数量', 0)}，TV {p.get('工艺变量') or '直接地址'} "
                f"{p.get('TV首地址', 0)} ↔ GV {p.get('全局变量') or '直接地址'} "
                f"{p.get('GV首地址', 0)}")
    if ins.cat == "偏移指令":
        def _off():
            if p.get("数据源") == "全局变量":
                n = 6 if "A偏移量" in p else 3
                return f"GV200 起 {n} 个变量"
            six = "A偏移量" in p
            axes = ("X", "Y", "Z") + (("A", "B", "C") if six else ())
            return "，".join(f"Δ{a}={float(p.get(f'{a}轴偏移量', 0) or 0):g}"
                             for a in axes)
        if k == "偏移量":
            return (f"偏移量（{p.get('坐标系类型') or '基坐标系'}）：{_off()}，"
                    f"作用于下一条曲线的运动至点")
        if k == "位姿偏移":
            return (f"位姿偏移（{p.get('坐标系类型') or '基坐标系'}，"
                    f"{p.get('数据源') or '常量'}）：{_off()}，"
                    f"{p.get('曲线类型', '直线运动')}，期望速度 = {p.get('期望速度', 200)}")
        if k == "启动区间偏移":
            return (f"启动区间偏移（{p.get('坐标系类型') or '基坐标系'}，"
                    f"{p.get('坐标系序号', '')}）：{_off()}")
        if k == "停止区间偏移":
            return "停止区间偏移"
        if k == "启动轮廓偏移":
            return f"启动轮廓偏移：用户坐标系 = {p.get('用户坐标系')}"
        if k == "停止轮廓偏移":
            return "停止轮廓偏移"
        if k == "动态偏移":
            return (f"动态偏移：{p.get('操作类型', '使能')}，"
                    f"偏移起始ID = {p.get('偏移起始ID', 1)}，"
                    f"累计起始ID = {p.get('累计起始ID', 1)}，"
                    f"周期 = {p.get('偏移周期', 1)}，坐标系 = {p.get('坐标系类型')}")
        if k == "启用坐标系偏移":
            return (f"启动坐标系偏移（{p.get('坐标系类型')}）："
                    f"{p.get('原坐标系')} → {p.get('新坐标系')}")
        if k == "停止坐标系偏移":
            return "停止坐标系偏移"
        if k == "附加轴偏移":
            mode = p.get("偏移模式", "角度")
            _ra = p.get("旋转角度")
            if isinstance(_ra, str) and _ra.upper().startswith("GV_"):
                src = _ra.upper()
            elif p.get("角度来源") == "全局变量":
                src = f"GV_{_att_gv_no(p.get('序号'))}"
            else:
                src = f"{_ra or 0:g}"
            return (f"附加轴偏移：{p.get('序号', 'EJ1')}，{p.get('方向', '正向')}，"
                    f"速度 = {p.get('速度')}，{mode}，旋转角度 = {src}"
                    f"{'，后台执行' if p.get('后台执行') else ''}")
        if k == "动态偏移":
            return (f"动态偏移（{p.get('坐标系')}）：{_off()}")
        return k
    if k == "延时":
        if str(p.get("参数类型", "常量")) == "变量":
            return f"延时：GV_{p.get('变量编号', 0)}（时长取变量值）"
        return f"延时：{p.get('时长', p.get('时间'))}ms"
    if k == "附加轴运动":
        ax = p.get("选择附加轴", p.get("附加轴"))
        if p.get("运动控制", p.get("动作")) == "启动":
            return (f"附加轴运动：{ax} {p.get('运动方向', p.get('方向'))}启动，"
                    f"速度 = {p.get('运动速度')} 转/分")
        return f"附加轴运动：{ax} 停止"
    if k == "附加轴偏移":
        mode = p.get("偏移模式", p.get("偏移类型", "角度"))
        _ra = p.get("旋转角度", p.get("偏移值"))
        if isinstance(_ra, str) and _ra.upper().startswith("GV_"):
            src = _ra.upper()
        elif p.get("角度来源") == "全局变量":
            src = f"GV_{_att_gv_no(p.get('序号', p.get('附加轴')))}"
        else:
            src = f"{_ra or 0:g}"
        return (f"附加轴偏移：{p.get('序号', p.get('附加轴', 'EJ1'))}，"
                f"{p.get('方向', '正向')}，速度 = {p.get('速度', p.get('运动速度'))}，"
                f"{mode}，旋转角度 = {src}"
                f"{'，后台执行' if p.get('后台执行') else ''}")
    if k == "伴随运动":
        return (f"伴随运动：{p.get('附加轴序号') or p.get('附加轴')}，"
                f"起点({pt_name('起点')})→终点({pt_name('终点')})，"
                f"进给距离 = {p.get('进给距离', 0):g}mm")
    if k == "禁轴":
        st = "ENABLE" if str(p.get("使能状态", p.get("动作"))) in ("ENABLE", "使能") else "DISABLE"
        return f"禁轴：{st} {p.get('选择附加轴', p.get('附加轴'))}"
    if k in ("运动至绝对位置", "运动至绝对位置(Mid)"):
        g = p.get("全局变量", p.get("全局变量ID"))
        src = p.get("数据源") or "全局变量取值"
        tag = ("临时点" if src == "临时点 - 常量"
               else ("点 " + str(g) if "临时点" in src else gv(g)))
        return (f"运动至绝对位置{'（Mid）' if k.endswith('(Mid)') else ''}：{src}，"
                f"{'临时点' if '临时点' in src else '全局变量'} = {tag}，"
                f"工具 = {p.get('工具坐标系')}，运行速度 = {p.get('运行速度')}"
                f"{'，指定姿态' if p.get('指定姿态') else ''}")
    if k == "曲线跟踪":
        return (f"曲线跟踪：{p.get('跟踪方式')}跟踪，速度 = {p.get('跟踪速度')}，"
                f"提前量 = {p.get('提前量')}mm")
    if k == "免示教轨迹":
        return f"免示教轨迹：{p.get('轨迹文件') or '（未指定）'}，速度 = {p.get('速度')}"
    if k == "全局变量":
        tgt = gv(int(p.get("变量序号", p.get("目标", 0)) or 0))
        op = p.get("运算符号", p.get("运算符", "="))
        val = p.get("赋值", p.get("源值", 0))
        mod = p.get("赋值方式")          # 旧数据才有这个字段
        if mod == "变量" and not isinstance(val, str):
            a = gv(int(val or 0))
        elif mod == "GVA" and not isinstance(val, str):
            a = f"GVA({int(val or 0)})"
        elif isinstance(val, str):
            a = norm_expr(val) or "0"
        else:
            a = f"{float(val or 0):g}"
        if op == "=":
            return f"全局变量操作：{tgt} = {a}"
        if op[:1] in "+-*/":
            return f"全局变量操作：{tgt} {op} {a}"
        return f"全局变量操作：{tgt} = {a}"
    if k in ("IF(条件判断)", "ELSE IF", "WHILE"):
        nm = "IF" if k == "IF(条件判断)" else ("ELSE IF" if k == "ELSE IF" else "WHILE")
        ct = p.get("条件类型")
        if ct:
            if ct == "布尔":
                return f"{nm}({p.get('条件值') or 'FALSE'})"
            if ct in ("输入端口", "输出端口"):
                return (f"{nm}({ct} {p.get('端口号') or '—'} = {p.get('电平值') or '—'}"
                        f"，{p.get('事件关系', '与')})")
            if ct == "PLC":
                return (f"{nm}(PLC M{p.get('继电器编号') or '—'} = {p.get('状态') or '—'}"
                        f"，{p.get('事件关系', '与')})")
            # 实拍：条件类型「寄存器」= 全局变量与继电器寄存器比较
            #       条件类型「变量」  = 全局变量与常量/变量比较
            _right = (cond_reg_text(p.get("值")) if ct == "寄存器"
                      else cond_val_text(p.get("值")))
            return (f"{nm}(GV_{p.get('变量号')} {p.get('比较符')} {_right})")
        left = gv(p.get("变量号")) if p.get("左值") != "常量" else f"{p.get('变量号'):g}"
        right = (gv(int(p.get("比较值", 0))) if p.get("右值") == "GV变量"
                 else f"{p.get('比较值'):g}")
        return f"{nm}({left} {p.get('比较符')} {right})"
    if k in ("END_IF", "ELSE", "END_WHILE", "CONTINUE", "BREAK",
             "BEGIN_CONDUNTIL", "END_CONDUNTIL", "停止焊接", "停止摆弧",
             "停止协同", "流水线跟踪中断", "流水线跟踪恢复", "停止流水线跟踪",
             "停止码垛"):
        return k
    if k == "JMP":
        return f"JMP：{p.get('标签')}"
    if k == "LABEL":
        return f"LABEL：{p.get('标签')}"
    if k == "SUB_CALL":
        nm = p.get("子程序名称") or p.get("子程序名") or "（未指定）"
        args = p.get("参数") or ""
        return f"子程序调用：{nm}" + (f"（参数 {args}）" if args else "")
    if k == "读参数":
        return f"读参数：参数{p.get('参数号')} → {gv(p.get('写入变量'))}"
    if k == "等待":
        wt = p.get("等待类型") or p.get("事件类型") or "输入端口"
        if "全局变量" in wt:
            s = f"等待：{wt}，变量序号 = {gv(p.get('变量序号', 0))}"
            if wt == "全局变量(值判断)":
                tgt = p.get("目标值", 0)
                s += (f"，{p.get('比较符号', '≠')} "
                      f"{gv(tgt) if p.get('目标来源') == '全局变量' else tgt}")
            else:
                s += f"，事件关系 = {p.get('事件关系', '与')}"
        else:
            s = (f"等待：{wt}，端口号 {p.get('端口号') or '—'} = "
                 f"{p.get('端口值') or '—'}，事件关系 = {p.get('事件关系', '与')}")
        return (s + f"；超时 = {p.get('超时时长', 0)}ms，输出端口 = {p.get('输出端口') or '—'}"
                + ("，超时后继续等待" if p.get("超时后继续等待") else ""))
    if k == "精确到位":
        pid = p.get("目标点ID")
        nm = pt_name("目标点ID")
        who = nm if nm and nm != "?" else f"ID {pid}"
        return (f"精确到位：目标点 {who}，偏差 = {p.get('距离偏差')}mm，"
                f"超时长度 = {p.get('超时长度', p.get('超时', 0))}ms")
    if k == "脉冲输出":
        return (f"脉冲输出：{p.get('输出端口号', p.get('输出端口'))} {p.get('极性')}，"
                f"宽度 = {p.get('脉冲宽度')}ms")
    if k == "模拟量":
        return (f"模拟量：通道号 {p.get('通道号', p.get('通道'))}"
                f"（{p.get('数据源', '常量')}） = {p.get('模拟值', p.get('数值'))}")
    if k == "附加轴归零":
        return f"附加轴归零：{p.get('序号', p.get('附加轴'))}"
    if k == "附加轴手动":
        return (f"附加轴手动：{p.get('选择附加轴', p.get('附加轴'))}，"
                f"{p.get('运动方向', p.get('方向'))}，速度 = {p.get('运动速度', p.get('速度'))}")
    if k == "启动焊接":
        return f"启动焊接：电流 = {p.get('焊接电流')}A，电压 = {p.get('焊接电压')}V"
    if k == "启动摆弧":
        return (f"启动摆弧：{p.get('摆弧程序') or p.get('摆动方式')}"
                f"{'，原地摆动' if p.get('原地摆动') else ''}，"
                f"{p.get('摆动方向') or '曲线方向'}，"
                f"激光前置角度 = {p.get('激光前置角度', 0)}")
    if k == "碰撞检测":
        return f"碰撞检测：{p.get('动作')}，灵敏度 = {p.get('灵敏度')}%"
    if k == "启动协同":
        _ax = [n for n in ("转台1轴", "转台2轴", "滑轨") if p.get(n) == "启用"]
        return (f"启动协同：{p.get('协同程序') or '协同程序'}"
                + (f"（{'、'.join(_ax)}启用）" if _ax else "（全部轴禁用）"))
    if k == "工艺参数":
        return f"工艺参数：参数组 = {p.get('参数组')}"
    if k == "启动码垛":
        return f"启动码垛：码垛号 = {p.get('码垛号')}"
    if k == "PLC操作":
        if "M序号" in p:
            return (f"PLC操作：M{p.get('M序号')} = "
                    f"{1 if p.get('是否有效', '有效') == '有效' else 0}")
        return f"PLC操作：{p.get('操作')}，程序号 = {p.get('程序号')}"
    if k == "调用":
        return f"调用：程序号 = {p.get('程序号')}"
    if k == "启用绝对速度":
        if "速度" not in p:
            return "启用绝对速度"
        return f"启用绝对速度：{p.get('速度')} mm/s"
    if k == "停止绝对速度":
        return "停止绝对速度"
    if k == "数字焊机操作":
        if "品牌" in p:
            return (f"数字焊机操作：{p.get('品牌')}_{p.get('功能')}_"
                    f"{p.get('是否使能')}")
        return f"数字焊机操作：{p.get('操作')}，参数 = {p.get('参数')}"
    if k == "管道":
        if "管道时长" in p:
            return f"管道：管道时长 = {p.get('管道时长')}ms"
        return f"管道：{p.get('管道号')}，{p.get('动作')}"
    if k in ("启动输入监控", "停止输入监控"):
        if k == "停止输入监控":
            return f"停止输入监控：{p.get('输入端口号', p.get('端口'))}"
        return (f"启动输入监控：{p.get('输入端口号', p.get('端口'))}"
                f"=={p.get('端口值', 1)}，{p.get('事件关系', '与')}，"
                f"输出端口号 = {p.get('输出端口号', 'Y0')}")
    if k == "启动间歇":
        return f"启动间歇：间隔 = {p.get('间隔')}ms"
    if k in ("传感器寻位", "直接寻位", "间接寻位"):
        return (f"{k}：{p.get('方向') or p.get('传感器号')}，"
                f"速度 = {p.get('搜索速度', '-')}")
    return f"{k}" + ("：" + "，".join(f"{a}={b}" for a, b in p.items()) if p else "")


class ProgFullDialog(QDialog):
    """程序全屏界面：一次可选多条指令，做【复制】/【剪切】"""

    def __init__(self, app, rows, start=0):
        super().__init__(app)
        self.app = app
        self.rows = rows
        self.mode = None
        self.idxs = []
        self.setWindowTitle("程序全屏 · " + (app.cur_prog or ""))
        self.resize(880, 520)
        v = QVBoxLayout(self)
        v.setContentsMargins(8, 8, 8, 8)
        v.setSpacing(6)
        head = lab("点击指令可多选（Ctrl / Shift），再选【复制】或【剪切】；"
                   "也可整份【复制全部】/【导出TXT】", C_SUB, 11)
        v.addWidget(head)
        t = tbl(["序号", "程序内容", "备注"], [52, 520], stretch_last=True)
        t.setSelectionMode(QTableWidget.SelectionMode.ExtendedSelection)
        t.verticalHeader().setDefaultSectionSize(22)
        for i, ins in enumerate(rows):
            t.insertRow(i)
            t.setItem(i, 0, QTableWidgetItem(str(i + 1)))
            t.setItem(i, 1, QTableWidgetItem(describe(app, ins)))
            t.setItem(i, 2, QTableWidgetItem(getattr(ins, "remark", "")))
        v.addWidget(t, 1)
        h = QHBoxLayout()
        b_all = QPushButton("复制全部")
        b_all.setFixedWidth(96)
        b_all.setToolTip("整份程序（序号 / 程序内容 / 备注）一次复制到剪贴板，可直接粘到 txt")
        b_exp = QPushButton("导出TXT")
        b_exp.setFixedWidth(96)
        b_exp.setToolTip("整份程序保存成 txt 文件（UTF-8，记事本可直接打开）")
        h.addWidget(b_all)
        h.addWidget(b_exp)
        h.addStretch(1)
        b_copy = QPushButton("复制")
        b_copy.setObjectName("primary")
        b_cut = QPushButton("剪切")
        b_cancel = QPushButton("取消")
        for b in (b_copy, b_cut, b_cancel):
            b.setFixedWidth(96)
            h.addWidget(b)
        v.addLayout(h)

        def picked():
            return sorted({i.row() for i in t.selectedIndexes()})

        def do(mode):
            idx = picked()
            if not idx:
                app.toast("请先选中要" + mode + "的指令")
                return
            self.mode = mode
            self.idxs = idx
            self.accept()

        def copy_all():
            QApplication.clipboard().setText(prog_text(app, app.cur_prog))
            head.setText(f"已复制整份程序（{len(rows)} 条），可在 txt 里粘贴")
            try:
                app.log(f"复制整份程序 {app.cur_prog or ''}")
            except Exception:
                pass

        def export_txt():
            p = prog_export_txt(app, app.cur_prog)
            if p:
                head.setText(f"已导出 TXT：{p}")

        b_all.clicked.connect(copy_all)
        b_exp.clicked.connect(export_txt)
        b_copy.clicked.connect(lambda: do("复制"))
        b_cut.clicked.connect(lambda: do("剪切"))
        b_cancel.clicked.connect(self.reject)
        if 0 <= start < len(rows):
            t.selectRow(start)


class _MenuLabel(QLabel):
    """菜单条目：可点击 / 可展开下一列"""

    def __init__(self, text, on_hover, on_click):
        super().__init__(text)
        self._on_hover = on_hover
        self._on_click = on_click
        self.setCursor(Qt.CursorShape.PointingHandCursor)

    def enterEvent(self, ev):
        if self._on_hover:
            self._on_hover()
        return super().enterEvent(ev)

    def mousePressEvent(self, ev):
        ev.accept()

    def mouseReleaseEvent(self, ev):
        ev.accept()
        if self._on_click:
            self._on_click()
        else:
            super().mouseReleaseEvent(ev)


class _MenuPanel(QFrame):
    """实拍样式级联菜单：分类 ▸ 指令 ▸ 子功能

    作为**页面内浮层**（子控件）绘制：位置固定、不跟随鼠标移动，所以不会跳闪，
    也永远不会超出程序界面；第三级子菜单若超出宽度则右对齐叠放在上面。
    """

    ROW_H = 17

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("menupanel")
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        self.setStyleSheet(
            "QFrame#menupanel{background:#ffffff;border:1px solid #7fa8cc;}"
            "QFrame#mcol{background:#ffffff;border-right:1px solid #d6e6f4;}"
            "QFrame#mcol3{background:#ffffff;border:1px solid #7fa8cc;}"
            "QLabel{padding:1px 14px 1px 9px;color:#10344f;font-size:12px;"
            "background:transparent;}"
            "QLabel:hover{background:#cfe4f7;color:#0a2b45;}")
        self._cols = []
        self._w = 220
        self._h = 220
        self._maxw = 4096
        self._anchor_x = 0
        self.hide()

    # ---------------- 内部 ----------------
    def _clear_from(self, idx):
        while len(self._cols) > idx:
            f = self._cols.pop()
            f.hide()
            f.setParent(None)
            f.deleteLater()

    def _build(self, items, rows, level):
        frame = QFrame(self)
        frame.setObjectName("mcol" if level < 3 else "mcol3")
        g = QGridLayout(frame)
        g.setContentsMargins(0, 0, 0, 0)
        g.setHorizontalSpacing(0)
        g.setVerticalSpacing(0)
        rows = max(1, rows)
        col, row = 0, 0
        widths, counts, rmax = {}, {}, 0
        for it in items:
            text, sub, cb = it[0], it[1], it[2]
            brk = it[3] if len(it) > 3 else False
            if row and (brk or row >= rows):
                col += 1
                row = 0
            lb = _MenuLabel(text + ("  ▸" if sub else ""), None, None)
            lb._on_hover = (lambda s=sub, lv=level, l=lb: self._hover(s, lv, l))
            lb._on_click = (lambda f=cb, s=sub, lv=level, l=lb:
                            self._pick(f) if f else self._hover(s, lv, l))
            g.addWidget(lb, row, col)
            sh = lb.sizeHint()
            widths[col] = max(widths.get(col, 0), sh.width())
            counts[col] = counts.get(col, 0) + 1
            rmax = max(rmax, sh.height())
            row += 1
        for c, wd in widths.items():
            g.setColumnMinimumWidth(c, wd)
        # 行高取自实际字体度量，避免底部条目被裁掉
        frame.setMinimumSize(sum(widths.values()) + 1,
                             max(counts.values()) * rmax + 2)
        return frame

    def _place(self):
        """一级列在左，二级向右排；三级首行与右箭头同一行，左端压在箭头上叠放"""
        x = 0
        hmax = 0
        need_w = 0
        maxw3 = getattr(self, "_maxw", 4096)
        cap = getattr(self, "_cap", self._h)
        ay = getattr(self, "_anchor_y", 0)
        for i, f in enumerate(self._cols):
            f.adjustSize()
            if i >= 2:
                # 左端对齐上一级条目的箭头（箭头区约 16px）
                xd = max(0, self._anchor_x - 16)
                if xd + f.width() > maxw3:
                    xd = max(0, maxw3 - f.width())
                # 首行与右箭头所在行齐平；超出面板下沿时向上收
                yd = max(0, ay)
                if cap > f.height():
                    yd = min(yd, cap - f.height())
                f.move(xd, yd)
            else:
                f.move(x, 0)
                x += f.width()
            hmax = max(hmax, f.y() + f.height())
            need_w = max(need_w, f.x() + f.width())
            f.show()
            f.raise_()
        maxw = getattr(self, "_maxw", need_w)
        self.resize(min(maxw, max(self._w, need_w + 1)), max(24, min(cap, hmax + 2)))

    def _hover(self, sub, level, label=None):
        self._clear_from(level)
        if label is not None:
            self._anchor_x = label.mapTo(self, QPoint(label.width(), 0)).x()
            self._anchor_y = label.mapTo(self, QPoint(0, 0)).y()
        if sub:
            items, rows = sub()
            self._cols.append(self._build(items, rows, level + 1))
            self._place()

    def _pick(self, cb):
        if os.environ.get("MENUDBG"):
            print("[MenuDBG] pick", cb)
        try:
            if cb:
                cb()
        finally:
            self.hide()

    # ---------------- 对外 ----------------
    def start(self, l1_items, rows=14):
        """按「所有分类展开后的最大尺寸」固定面板大小，展开时不再改尺寸"""
        self._clear_from(0)
        first = self._build(l1_items, rows, 1)
        w1, h1 = first.minimumWidth(), first.minimumHeight()
        w2 = h2 = 0
        for it in l1_items:
            sub = it[1]
            if not sub:
                continue
            items, rws = sub()
            f = self._build(items, rws, 1)
            w2 = max(w2, f.minimumWidth())
            h2 = max(h2, f.minimumHeight())
            f.setParent(None)
            f.deleteLater()
        self._w = w1 + w2 + 2
        self._h = max(h1, h2) + 2
        self.resize(self._w, self._h)
        self._cols.append(first)
        self._place()

    def show_at(self, x, y, max_w, max_h):
        """在页面内定位：左边界固定，宽度/高度按页面可用空间收紧"""
        self._maxw = max_w
        self.resize(min(self._w, max_w), min(self._h, max_h))
        self._cap = self.height()
        self.move(int(x), int(y))
        self.show()
        self.raise_()


class _MenuCloser(QObject):
    """点空白处收起菜单"""

    def __init__(self, panel, btn):
        super().__init__(panel)
        self.panel = panel
        self.btn = btn

    def eventFilter(self, obj, ev):
        try:
            if ev.type() == QEvent.Type.MouseButtonPress and self.panel.isVisible():
                gp = ev.globalPosition().toPoint()
                w = QApplication.widgetAt(gp)
                inside = w is not None and (w is self.panel
                                            or self.panel.isAncestorOf(w))
                if not inside and w is not self.btn:
                    self.panel.hide()
        except Exception:
            pass
        return False


def _open_panel(panel, anchor, host):
    """把菜单放在按钮附近，并整体限制在宿主页面内（下方放不下就向上展开）"""
    pt = anchor.mapTo(host, QPoint(0, anchor.height() + 2))
    btn_top = pt.y() - anchor.height() - 2
    avail_w = max(160, host.width() - 6)
    need_h = panel._h
    below = host.height() - pt.y() - 4
    if below >= need_h:
        y, max_h = pt.y(), below
    else:
        # 按钮靠下，下面放不下：整块菜单贴到页面顶部，像实拍那样盖住任务列表
        y, max_h = 2, max(120, host.height() - 4)
    x = min(max(2, pt.x()), max(2, host.width() - panel._w - 3))
    panel.show_at(x, y, avail_w, max_h)


def prog_page(app):
    """基础程序 - 编辑（照实拍：任务列表 + 任务类型下拉菜单 + 参数区 + 操作按钮）"""
    w = QWidget()
    v = QVBoxLayout(w)
    v.setContentsMargins(0, 0, 0, 0)
    v.setSpacing(3)

    cap = lab("任务列表", C_SUB, 11)
    cap.setAlignment(Qt.AlignmentFlag.AlignCenter)
    v.addWidget(cap)
    tr = tbl(["序号", "程序内容", "备注"], [40, 0, 200], stretch_last=False)
    hdr = tr.horizontalHeader()
    hdr.setSectionResizeMode(0, QHeaderView.ResizeMode.Fixed)
    hdr.setSectionResizeMode(1, QHeaderView.ResizeMode.Stretch)
    hdr.setSectionResizeMode(2, QHeaderView.ResizeMode.Fixed)
    tr.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
    tr.setEditTriggers(QTableWidget.EditTrigger.DoubleClicked
                       | QTableWidget.EditTrigger.SelectedClicked
                       | QTableWidget.EditTrigger.EditKeyPressed)
    tr.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
    tr.setVerticalScrollMode(QTableWidget.ScrollMode.ScrollPerPixel)
    tr.verticalHeader().setDefaultSectionSize(21)
    v.addWidget(tr, 1)

    def apply_remark():
        try:
            tr.setColumnHidden(2, bool(getattr(app, "hide_remark", False)))
        except RuntimeError:
            pass
    app.apply_remark_visible = apply_remark
    apply_remark()

    # ---------- 参数区 ----------
    par = QFrame()
    par.setObjectName("card")
    pvl = QVBoxLayout(par)
    pvl.setContentsMargins(6, 3, 6, 3)
    pvl.setSpacing(3)

    r1 = QHBoxLayout()
    r1.setSpacing(6)
    r1.addWidget(lab("程序名称", C_SUB, 11))
    newmode = (getattr(app, "cur_tab", "管理") == "新建")
    ed_name = QLineEdit(app.cur_prog or "")
    ed_name.setFixedWidth(130)
    ed_name.setReadOnly(not newmode)
    if newmode:
        ed_name.setPlaceholderText("程序名称")
        ed_name.setToolTip("新建程序：先填程序名称，插入第一条指令时建立")
        ed_name.setCursor(Qt.CursorShape.IBeamCursor)
    else:
        ed_name.setToolTip("点此进入程序全屏界面（复制 / 剪切 程序段）")
        ed_name.setCursor(Qt.CursorShape.PointingHandCursor)
    r1.addWidget(ed_name)
    b_full = QPushButton("全屏")
    b_full.setFixedSize(52, 24)
    b_full.setToolTip("程序全屏界面：多选指令复制 / 剪切，也可整份复制、导出 TXT")
    r1.addWidget(b_full)

    def _rename_new():
        """新建页「程序名称」离开焦点时：
        没建程序 → 立即建（空程序也存盘，别再等插入第一条指令）；
        已建程序 → 当场改名（重名不覆盖，退回原名）。"""
        if not newmode:
            return
        old = getattr(app, "cur_prog", None)
        new = (ed_name.text() or "").strip()
        if not new:
            return
        if not old or old not in app.programs:          # 还没有程序 → 直接建
            if new in app.programs:
                app.toast(f"程序名称【{new}】已存在，请换个名称")
                return
            app.programs[new] = []
            app.prog_kind[new] = getattr(app, "new_prog_kind", "基础程序") or "基础程序"
            app.cur_prog = new
            app.log(f"新建{app.prog_kind[new]}【{new}】")
            app.save_user_data()
            return
        if new == old:
            return
        if new in app.programs:
            app.toast(f"程序名称【{new}】已存在，请换个名称")
            ed_name.setText(old)
            return
        app.programs[new] = app.programs.pop(old)
        app.prog_kind[new] = app.prog_kind.pop(old, "基础程序")
        app.cur_prog = new
        app.log(f"程序改名：{old} → {new}")
        app.save_user_data()

    ed_name.editingFinished.connect(_rename_new)
    r1.addSpacing(10)
    r1.addWidget(lab("任务类型", C_SUB, 11))
    btn_task = QToolButton()
    btn_task.setText("选择指令 ▾")
    btn_task.setFixedWidth(150)
    btn_task.setFixedHeight(24)
    btn_task.setPopupMode(QToolButton.ToolButtonPopupMode.DelayedPopup)
    btn_task.setStyleSheet(
        "QToolButton{background:#ffffff;border:1px solid #b7d2e8;border-radius:3px;"
        "padding:2px 6px;text-align:left;}"
        "QToolButton::menu-indicator{image:none;}"
        "QToolButton:hover{border-color:#1b6fc0;}")
    r1.addWidget(btn_task)
    # 说明书图9.11：附加轴偏移的「后台执行」勾选框紧跟在任务类型右边
    cb_bg = QCheckBox("后台执行")
    cb_bg.setStyleSheet("QCheckBox{color:#10344f;font-size:11px;}")
    cb_bg.setVisible(False)
    r1.addWidget(cb_bg)
    # 实拍运动类型图：工具下拉与 程序名称 / 任务类型 同一行
    tool_host = QWidget()
    thb = QHBoxLayout(tool_host)
    thb.setContentsMargins(0, 0, 0, 0)
    thb.setSpacing(6)
    tool_host.setVisible(False)
    r1.addWidget(tool_host)
    r1.addStretch(1)
    pvl.addLayout(r1)

    form_host = QWidget()
    grid = QGridLayout(form_host)
    grid.setContentsMargins(0, 2, 0, 0)
    grid.setHorizontalSpacing(6)
    grid.setVerticalSpacing(4)
    # 参数区直接跟着卡片走：不加滚动条，宽度不够时把输入框压窄，
    # 压到最窄还放不下才换行——左右、上下都不会被裁掉
    pvl.addWidget(form_host)
    resize_hook = {"fn": None}     # 窗口宽度变化时重新铺格

    class _ResizeHook(QObject):
        def eventFilter(self, obj, ev):
            if ev.type() == QEvent.Type.Resize and resize_hook["fn"]:
                QTimer.singleShot(0, resize_hook["fn"])
            return False

    _rhook = _ResizeHook()
    par.installEventFilter(_rhook)
    form_host.installEventFilter(_rhook)

    bar = QHBoxLayout()
    bar.setSpacing(6)
    bar.addStretch(1)
    pvl.addLayout(bar)
    v.addWidget(par)

    editors = {}
    ptfields = {}
    gvfields = {}
    gvmode = {}
    pt_order = []          # 当前指令里的点字段顺序
    adders = {}            # 点字段 -> 新建点并填入的调用
    ptctx = {"last": None}  # 最近点过的点字段（底部「添加」按钮作用于它）
    attang = {"on": False, "sp": None, "ro": None}  # 附加轴偏移：旋转角度（常量角度 / 全局变量号）
    cur = {"cat": "运动指令", "kind": "曲线-速度", "variant": None}

    def prev_curve_text():
        """曲线起点 = 上一条曲线的终点；首条曲线就是机器人当前位置"""
        try:
            rows = app._rows()
        except Exception:
            return "当前位置"
        idx = tr.currentRow()
        if idx < 0:
            idx = len(rows)
        for i in range(min(idx, len(rows)) - 1, -1, -1):
            r = rows[i]
            if r.cat == "运动指令" and r.kind in ("曲线-速度", "曲线-关节", "圆弧运动"):
                pid = r.p.get("运动至点") or r.p.get("终点")
                pt = app.points.get(pid) if pid is not None else None
                if pt is not None:
                    return f"{pid}  {pt.name}（上一曲线终点）"
                break
        return "当前位置"

    def qa_new_point():
        nid = max(app.points) + 1 if app.points else 1
        app.points[nid] = Point(nid, f"点{nid}", [round(a, 1) for a in app.q],
                                app.tool_id)
        app.log(f"新建点 {nid}（取当前位姿），可在【点】页改名")
        p2 = collect()
        p2["运动至点"] = nid
        build_form(cur["cat"], cur["kind"], p2, variant=cur["variant"])

    def clear_form():
        while grid.count():
            it = grid.takeAt(0)
            wd = it.widget()
            if wd is not None:
                wd.setParent(None)
                wd.deleteLater()
        editors.clear()
        ptfields.clear()
        gvfields.clear()
        gvmode.clear()

    def build_form(cat, kind, preset=None, variant=None):
        clear_form()
        pt_order.clear()
        adders.clear()
        ptctx["last"] = None
        cur["cat"], cur["kind"], cur["variant"] = cat, kind, variant
        btn_task.setText(f"{kind} · {variant}" if variant else kind)
        is_attach = (kind == "附加轴偏移")
        cb_bg.setVisible(False)
        attang["sp"] = attang["ro"] = None
        tool_host.setVisible(False)
        while thb.count():
            _it = thb.takeAt(0)
            _w0 = _it.widget()
            if _w0 is not None:
                _w0.setParent(None)
                _w0.deleteLater()
        # 子项级参数表：坐标系操作这类「同一指令、不同子项字段完全不同」的按 variant 取
        _ops = {"启用": "启用坐标系变换", "停止": "停止坐标系变换",
                "创建": "用户坐标系创建", "转换": "坐标转换"}
        _var = variant or _ops.get(str(dict(preset or {}).get("动作") or ""), None)
        spec = (INSTR_SPEC.get((cat, kind, _var)) if _var else None)
        if spec is None:
            spec = INSTR_SPEC.get((cat, kind), [])
        spec = list(spec)
        preset = dict(preset or {})
        # 曲线运动：设定点随「运动类型」变化（说明书表1）；工具下拉与已建工具坐标系一致
        if cat == "运动指令" and kind in ("曲线-速度", "曲线-关节"):
            base = list(INSTR_SPEC.get((cat, kind), []))
            dft = "关节运动" if kind == "曲线-关节" else "直线运动"
            mt = preset.get("运动类型") or dft
            if mt not in CURVE_POINTS:
                mt = dft
            tool_names = [t[0] for t in getattr(app, "tools", {}).values()] or list(TOLS)
            cur_tool = preset.get("工具") or (
                app.tools.get(getattr(app, "tool_id", 0), ["tt"])[0]
                if getattr(app, "tools", None) else "tt")
            if cur_tool not in tool_names:
                tool_names.insert(0, cur_tool)
            tail = [(n, t, d, r) for n, t, d, r in base
                    if n not in ("运动类型", "工具") and t == "num"]
            spec = [("工具", "choice", cur_tool, tool_names),
                    ("运动类型", "choice", mt, CURVE_TYPES)]
            spec += tail                     # 运动速度 / 平滑比 与运动类型同一行
            spec += [(n, "point", None, None) for n in CURVE_POINTS[mt]]
        # 用户坐标系 / 坐标系序号：下拉内容 = 已建用户坐标系名（与实拍 gg、u2_轴心 一致）
        _uf = [u[0] for u in getattr(app, "uframes", {}).values()] or list(US)
        _cu = (app.uframes.get(getattr(app, "uframe_id", 0), ["u0"])[0]
               if getattr(app, "uframes", None) else "u0")
        if _cu not in _uf:
            _uf.insert(0, _cu)
        if any(n in ("用户坐标系", "坐标系序号", "原坐标系", "新坐标系")
               for n, _t, _d, _r in spec):
            _new = []
            for n, t, d, rng in spec:
                if n in ("用户坐标系", "坐标系序号", "原坐标系", "新坐标系"):
                    _new.append((n, t, preset.get(n) or _cu, list(_uf)))
                else:
                    _new.append((n, t, d, rng))
            spec = _new
        # 启动摆弧 / 启动协同：程序名取自「新建」里已建的功能包
        _pk = {"摆弧程序": sorted(getattr(app, "packs", {}).get("摆弧", {})),
               "协同程序": sorted(getattr(app, "packs", {}).get("协同", {}))}
        if any(n in _pk for n, _t, _d, _r in spec):
            _new = []
            for n, t, d, rng in spec:
                if n in _pk and _pk[n]:
                    lst = list(_pk[n])
                    val = preset.get(n) or d
                    if val not in lst:
                        lst.insert(0, val)
                    _new.append((n, t, val, lst))
                else:
                    _new.append((n, t, d, rng))
            spec = _new
        # 子程序调用：子程序名称 = 【管理-基础程序】的列表（只列基础程序，不含模块化/工艺包）
        if any(n == "子程序名称" for n, _t, _d, _r in spec):
            _cur = getattr(app, "cur_prog", None)
            _kd = getattr(app, "prog_kind", {}) or {}
            _pl = [k for k in sorted(getattr(app, "programs", {}))
                   if k != _cur and _kd.get(k, "基础程序") == "基础程序"]
            _new = []
            for n, t, d, rng in spec:
                if n == "子程序名称":
                    val = preset.get(n) or (d if d in _pl else (_pl[0] if _pl else d))
                    lst = list(_pl)
                    if val and val not in lst:
                        lst.insert(0, val)
                    _new.append((n, "choice", val, lst))
                else:
                    _new.append((n, t, d, rng))
            spec = _new
        if not spec:
            spec = [(k, "text", v, None) for k, v in preset.items() if not k.startswith("_")]
        if not spec:
            grid.addWidget(lab("该指令没有附加参数，直接插入即可", C_SUB, 11), 0, 0,
                           1, 3, Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
            form_host.setMinimumHeight(34)
            btn_task.setText(f"{kind} · {variant}" if variant else kind)
            build_bar()
            return
        explicit = set()

        cells = []                       # (控件, 像素宽)

        def cell_of(name, widgets, widths):
            cells.append((name, list(zip(widgets, widths))))

        for name, typ, dflt, rng in spec:
            val = preset.get(name, dflt)
            if name == "后台执行" and is_attach:
                # 不占参数格：勾选框搬到任务类型右边（说明书图9.11）
                cb_bg.setVisible(True)
                cb_bg.setChecked(bool(val))
                editors[name] = cb_bg
                continue
            if name == "工具" and cat == "运动指令":
                # 不占参数格：工具下拉搬到任务类型右边（实拍运动类型图）
                tool_host.setVisible(True)
                thb.addWidget(lab("工具", C_SUB, 11))
                cb = QComboBox()
                cb.setFixedWidth(150)
                cb.setFixedHeight(24)
                cb.addItems([str(x) for x in rng])
                if val is not None:
                    cb.setCurrentText(str(val))
                thb.addWidget(cb)
                editors[name] = cb
                continue
            if is_attach and name == "旋转角度":
                # 角度来源=常量 → 角度值；=全局变量 → 角度由 GV236~240 提供（GV号随序号走）
                sp_ang = QDoubleSpinBox()
                sp_ang.setRange(-36000.0, 36000.0)
                sp_ang.setDecimals(2)
                if isinstance(val, (int, float)):
                    sp_ang.setValue(float(val))
                ro_gv = QLineEdit()
                ro_gv.setReadOnly(True)
                ro_gv.setToolTip("角度来源=全局变量时，旋转角度取"
                                 "GV236~GV240（EJ1→GV236 … EJ5→GV240，见说明书 GV 编址表）")
                ro_gv.setStyleSheet("background:#eef4fa;color:#5b7085;border:1px solid #cfe0ee;"
                                    "border-radius:3px;padding:2px 6px;")
                attang["sp"], attang["ro"] = sp_ang, ro_gv
                cell_of(name, [sp_ang, ro_gv], [86, 86])
                editors[name] = sp_ang
                continue
            if typ == "choice":
                e = QComboBox()
                e.addItems(rng)
                if val is not None:
                    e.setCurrentText(str(val))
                    # 旧程序里「常量」曾写作「示教参数」，读入时自动归到常量
                    if e.currentText() != str(val) and str(val) == "示教参数" \
                            and "常量" in rng:
                        e.setCurrentText("常量")
                # 选项文字长（如「全局变量(逻辑判断)」）时按内容加宽，避免下拉被截断
                need = max((e.fontMetrics().horizontalAdvance(str(x)) for x in rng),
                           default=0) + 44
                cell_of(name, [e], [max(84, min(need, 176))])
                editors[name] = e
            elif typ == "auto":
                # 起点：自动取上一条曲线的终点（首条曲线为机器人当前位置），只读
                e = QLineEdit(prev_curve_text())
                e.setReadOnly(True)
                e.setStyleSheet("background:#eef4fa;color:#5b7085;border:1px solid #cfe0ee;"
                                "border-radius:3px;padding:2px 6px;")
                e.setToolTip("上一条曲线的终点就是本条曲线的起点，无需填写")
                cell_of(name, [e], [150])
            elif typ in ("num", "fnum"):
                sp = QSpinBox() if typ == "num" else QDoubleSpinBox()
                lo = int(rng[0]) if typ == "num" else float(rng[0])
                hi = int(rng[1]) if typ == "num" else float(rng[1])
                sp.setRange(lo, hi)
                if typ == "fnum":
                    sp.setDecimals(2)
                sp.setValue(val if isinstance(val, (int, float)) else
                            (dflt if isinstance(dflt, (int, float)) else 0))
                # 数值参数就是一个数值框（说明书里「添加项目」没有常量/变量切换，除延时另设参数类型）
                cell_of(name, [sp], [86])
                editors[name] = sp
            elif typ == "ctext":
                # 条件比较值：可填常量，也可填变量 GV_n / MR_n（实拍 IF(GV_1 == MR_6)）
                e = QLineEdit(cond_val_text(val if val is not None else 0))
                e.setToolTip("可填常量（如 6），也可填变量 GV_6 / MR_6")
                e.editingFinished.connect(
                    lambda ed=e: ed.setText(cond_val(ed.text())))
                cell_of(name, [e], [120])
                editors[name] = e
            elif typ == "expr":
                # 表达式输入框：常量 / GV_编号 / GVA(编号) 及 + - * / 依次运算
                if isinstance(val, float) and val == int(val):
                    _v = int(val)          # 2.0 显示成 2
                else:
                    _v = val if val is not None else "0"
                e = QLineEdit(str(_v))
                cell_of(name, [e], [230])
                editors[name] = e
            elif typ == "gvno":
                # 变量序号：直接输入编号（说明书「变量序号 任意全局变量地址」）
                sp = QSpinBox()
                sp.setRange(int(rng[0]), int(rng[1]))
                sp.setPrefix("GV_")
                if isinstance(val, str) and val.upper().startswith("GV_"):
                    try:
                        sp.setValue(int(val.split("_")[1]))
                    except (IndexError, ValueError):
                        sp.setValue(int(rng[0]))
                elif isinstance(val, (int, float)):
                    sp.setValue(int(val))
                cell_of(name, [sp], [86])
                editors[name] = sp
            elif typ == "gv":
                isgv = str(preset.get(name + "_类型", "GV变量")) == "GV变量"
                cb = QComboBox()
                for i in range(24):
                    cb.addItem(f"GV_{i}", i)
                sp = QDoubleSpinBox()
                sp.setRange(-1e6, 1e6)
                sp.setDecimals(2)
                try:
                    if isinstance(val, str) and val.upper().startswith("GV_"):
                        cb.setCurrentIndex(min(23, int(val.split("_")[1])))
                    elif isinstance(val, (int, float)):
                        cb.setCurrentIndex(min(23, max(0, int(val))))
                        sp.setValue(float(val))
                except (ValueError, TypeError):
                    pass
                cb.setVisible(isgv)
                sp.setVisible(not isgv)
                gvmode[name] = "gv" if isgv else "const"
                gvfields[name] = (cb, sp)
                editors[name] = cb
                cell_of(name, [cb, sp], [80, 80])
            elif typ == "bool":
                e = QCheckBox()
                e.setChecked(bool(val))
                cell_of(name, [e], [40])
                editors[name] = e
            elif typ == "point":
                pid0 = None
                if val is not None:
                    if isinstance(val, int) and val in app.points:
                        pid0 = val
                    else:
                        for _pid, _p in app.points.items():
                            if _p.name == str(val):
                                pid0 = _pid
                                break
                bpt = QToolButton()
                bpt.setFixedHeight(26)
                bpt.setStyleSheet(
                    "QToolButton{background:#ffffff;border:1px solid #b7d2e8;"
                    "border-radius:3px;text-align:left;padding:2px 6px;color:#10344f;}"
                    "QToolButton:hover{border-color:#1b6fc0;}")
                if pid0 in app.points:
                    bpt.setText(f"{pid0}  {app.points[pid0].name}")
                else:
                    bpt.setText("点此选择点…")

                def pick_point(_=False, nm=name, bt=bpt):
                    ptctx["last"] = nm
                    d = PointPickDialog(app, ptfields.get(nm))
                    if d.exec() and d.pid is not None:
                        ptfields[nm] = d.pid
                        bt.setText(f"{d.pid}  {app.points[d.pid].name}")

                bpt.clicked.connect(pick_point)

                def add_point(_=False, nm=name, bt=bpt):
                    base = app.cur_prog or "程序"
                    used = {_p.name for _p in app.points.values()}
                    kk = 1
                    while f"{base}{kk}" in used:
                        kk += 1
                    nid = max(app.points) + 1 if app.points else 1
                    app.points[nid] = Point(nid, f"{base}{kk}",
                                            [round(a, 1) for a in app.q],
                                            app.tool_id)
                    ptfields[nm] = nid
                    bt.setText(f"{nid}  {app.points[nid].name}")
                    app.log(f"自动新建点 {nid}-{app.points[nid].name}，已填入「{nm}」")

                ptfields[name] = pid0
                pt_order.append(name)
                adders[name] = add_point
                ptctx.setdefault("last", name)
                # 只放点选择框，「添加」按钮统一放在底部操作行
                cell_of(name, [bpt], [150])
                editors[name] = bpt
            elif typ == "tool":
                e = QComboBox()
                e.addItem("不使用", -1)
                for tid, tl in app.tools.items():
                    e.addItem(tl[0], tid)
                k = e.findData(val if val is not None else -1)
                if k < 0 and isinstance(val, str):
                    k = e.findText(val)          # 参数里存的是工具名（t0 / t1_熔覆头）
                e.setCurrentIndex(max(0, k))
                cell_of(name, [e], [84])
                editors[name] = e
            else:
                e = QLineEdit(str(val or ""))
                cell_of(name, [e], [110])
                editors[name] = e

        # ---- 每行两组"标签 + 输入框"，标签与输入框只隔一个字宽 ----
        # 偏移类（偏移量/位姿偏移/附加轴偏移…）参数多，按说明书图9.11 排每行三组
        # 附加轴偏移：角度来源=全局变量时，旋转角度显示 GV236~240（随序号走）
        if attang["sp"] is not None and attang["ro"] is not None:
            cb_src = editors.get("角度来源")
            cb_ax = editors.get("序号")

            def upd_ang(*_):
                isgv = isinstance(cb_src, QComboBox) and cb_src.currentText() == "全局变量"
                attang["sp"].setVisible(not isgv)
                attang["ro"].setVisible(isgv)
                idx = cb_ax.currentIndex() if isinstance(cb_ax, QComboBox) else 0
                attang["ro"].setText(f"GV_{236 + max(0, idx)}")

            if isinstance(cb_src, QComboBox):
                cb_src.currentTextChanged.connect(upd_ang)
            if isinstance(cb_ax, QComboBox):
                cb_ax.currentIndexChanged.connect(upd_ang)
            upd_ang()
        # 偏移类：数据源=全局变量 时按实拍整格隐藏六个偏移框（GV200 起固定取址）
        src_cb = editors.get("数据源")
        if isinstance(src_cb, QComboBox):
            val_boxes = [editors.get(k) for k in
                         ("X轴偏移量", "Y轴偏移量", "Z轴偏移量",
                          "A偏移量", "B偏移量", "C偏移量")
                         if isinstance(editors.get(k), (QSpinBox, QDoubleSpinBox))]

            def upd_src(*_):
                isgv = src_cb.currentText() == "全局变量"
                for wv in val_boxes:
                    wv.setEnabled(not isgv)
                    wv.setToolTip("由 GV200~GV205 给出（数据源=全局变量）"
                                  if isgv else "")

            src_cb.currentTextChanged.connect(upd_src)
            upd_src()

        PER = 3 if (is_attach or cat in ("偏移指令", "运动指令")
                    or kind in ("全局变量", "精确到位")) else 2
        if kind == "附加轴运动":                 # 实拍：EJ1 | 启动 | 负向 | 速度 一行四格
            PER = 4
            for i5, (n, ws) in enumerate(cells):
                if n == "运动速度":
                    cells[i5] = (n, ws + [(lab("转/分", C_SUB, 10), 60)])
        if kind == "启动协同":                   # 实拍：协同程序 | 转台1轴 | 转台2轴 | 滑轨
            PER = 4
        if kind == "启动摆弧" and "原地摆动" in editors:   # ☑原地摆动 紧贴摆动方向
            chk_w = editors["原地摆动"]
            chk_w.setText("原地摆动")
            cells = [(n, ws) for n, ws in cells if n != "原地摆动"]
            for i6, (n, ws) in enumerate(cells):
                if n == "摆动方向":
                    cells[i6] = (n, ws + [(chk_w, 110)])
        # 点位坐标计算：实拍「全局变量ID」后跟三个输入框（VAR2COORD 三个参数），同占一格
        # 运动至绝对位置：实拍 全局变量 框右侧紧贴「指定姿态」勾选框，同占一格
        if "指定姿态" in editors and "全局变量" in editors \
                and isinstance(editors.get("全局变量"), (QSpinBox, QDoubleSpinBox)):
            chk_pose = editors["指定姿态"]
            chk_pose.setText("指定姿态")
            cells = [(n, ws) for n, ws in cells if n != "指定姿态"]
            for i4, (n, ws) in enumerate(cells):
                if n == "全局变量":
                    cells[i4] = (n, ws + [(chk_pose, 110)])
        if all(k in editors for k in ("全局变量ID", "全局变量ID2", "全局变量ID3")):
            cells = [(n, ws) for n, ws in cells
                     if n not in ("全局变量ID2", "全局变量ID3")]
            # 「使能」勾选框紧贴用户坐标系，同占一格（实拍）
            chk_en = editors.get("使能")
            if isinstance(chk_en, QCheckBox):
                chk_en.setText("使能")
                cells = [(n, ws) for n, ws in cells if n != "使能"]
            for i4, (n, ws) in enumerate(cells):
                if n == "全局变量ID":
                    cells[i4] = (n, ws + [(editors["全局变量ID2"], 62),
                                          (editors["全局变量ID3"], 62)])
                elif n == "用户坐标系" and isinstance(chk_en, QCheckBox):
                    cells[i4] = (n, ws + [(chk_en, 96)])
        # 等待：实拍里「超时后继续等待」复选框紧贴「超时时长」框右侧，同占一格
        merge_tmo = ("超时时长" in editors and "超时后继续等待" in editors)
        if merge_tmo:
            cells = [(n, ws) for n, ws in cells if n != "超时后继续等待"]
            chk_tmo = editors["超时后继续等待"]
            chk_tmo.setText("超时后继续等待")       # 并入超时时长格后靠自身文字说明
            for i3, (n, ws) in enumerate(cells):
                if n == "超时时长":
                    cells[i3] = (n, ws + [(chk_tmo, 160)])
        if isinstance(editors.get("端口号"), QLineEdit):
            editors["端口号"].setPlaceholderText("格式如 7-8-9")
        if isinstance(editors.get("电平值"), QLineEdit):
            editors["电平值"].setPlaceholderText("格式如 0-1-0")
        if isinstance(editors.get("继电器编号"), QLineEdit):
            editors["继电器编号"].setPlaceholderText("0~500，格式如 7-8-9")
        if isinstance(editors.get("状态"), QLineEdit):
            editors["状态"].setPlaceholderText("格式如 1-1-0")
            editors["状态"].setToolTip("0 表示无效，1 表示有效")
        if isinstance(editors.get("参数"), QLineEdit):
            editors["参数"].setPlaceholderText("para1,para2,para3")
            editors["参数"].setToolTip("传给子程序的实参，逗号分隔；可写 GV_2 这样的变量")
        if isinstance(editors.get("端口值"), QLineEdit):
            editors["端口值"].setPlaceholderText("格式如 0-1-0")
            editors["端口值"].setToolTip("0 表示低电平，1 表示高电平，多端口用 - 连接")
        if any(n == "端口值" for n, _w in cells):    # 实拍：端口值右侧灰字说明
            for i4, (n, ws) in enumerate(cells):
                if n == "端口值":
                    cells[i4] = (n, ws + [(lab("(0表示低电平,1表示高电平)",
                                               C_SUB, 10), 190)])
        _fm = lab("", C_SUB, 11).fontMetrics()
        gap = max(6, _fm.horizontalAdvance("字"))
        cell_lbl, cell_box = {}, {}
        cell_pref, cell_inner = {}, {}
        order = []
        _FLOOR = {"choice": 58, "num": 46, "fnum": 46, "gvno": 46, "text": 62,
                  "expr": 96, "point": 78, "auto": 90}
        _SHRINK = (QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox, QToolButton)

        def _floor_of(e, wd):
            if not isinstance(e, _SHRINK):
                return wd             # 纯文字（灰字说明等）不压
            if isinstance(e, QComboBox):
                return min(wd, _FLOOR["choice"])
            if isinstance(e, QToolButton):
                return min(wd, _FLOOR["point"])
            if isinstance(e, (QSpinBox, QDoubleSpinBox)):
                return min(wd, _FLOOR["num"])
            return min(wd, 62 if wd >= 100 else max(46, wd - 8))

        for i2, (name, ws) in enumerate(cells):
            cw = QWidget()                     # 一格 = 标签 + 输入框，间距固定一个汉字
            hb = QHBoxLayout(cw)
            hb.setContentsMargins(0, 0, 0, 0)
            hb.setSpacing(gap)
            lb = lab(name, C_SUB, 11)
            lw = _fm.horizontalAdvance(name) + 2
            lb.setFixedWidth(lw)
            lb.setAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
            hb.addWidget(lb)
            inner = QWidget()
            hbi = QHBoxLayout(inner)
            hbi.setContentsMargins(0, 0, 0, 0)
            hbi.setSpacing(5)
            for e, wd in ws:
                e.setFixedWidth(wd)
                hbi.addWidget(e)
            inner.setFixedWidth(sum(w for _e, w in ws) + 5 * max(0, len(ws) - 1))
            hb.addWidget(inner)
            hb.addStretch(1)
            cw.setFixedHeight(26)
            cell_lbl[name] = lb
            cell_box[name] = cw
            cell_inner[name] = inner
            cell_pref[name] = (lw, [(e, wd, _floor_of(e, wd)) for e, wd in ws])
            order.append(name)

        def _inner_w(n, k):
            _lw, items = cell_pref[n]
            tot = sum(int(fl if wd <= fl else fl + (wd - fl) * k)
                      for _e, wd, fl in items)
            return tot + 5 * max(0, len(items) - 1)

        def _cell_w(n, k):
            return cell_pref[n][0] + gap + _inner_w(n, k)

        def _apply(n, k):
            _lw, items = cell_pref[n]
            for e, wd, fl in items:
                e.setFixedWidth(int(fl if wd <= fl else fl + (wd - fl) * k))
            cell_inner[n].setFixedWidth(_inner_w(n, k))

        def _fit(row, avail):
            """这一行能用多宽塞下：最大 k≤1；k=0 都放不下就返回 None"""
            space = avail - 6 * max(0, len(row) - 1)
            lo, hi = 0.0, 1.0
            if sum(_cell_w(n, 1.0) for n in row) <= space:
                return 1.0
            if sum(_cell_w(n, 0.0) for n in row) > space:
                return None
            for _ in range(24):
                mid = (lo + hi) / 2
                if sum(_cell_w(n, mid) for n in row) <= space:
                    lo = mid
                else:
                    hi = mid
            return lo

        _last = {}

        def place(shown, force=False):
            """按可用宽度铺格：先压窄输入框，压到最窄仍放不下才换行（不加滚动条）
            force=True：先把格子从 grid 里摘掉再铺时必须重铺，不能吃缓存"""
            fw = form_host.width() or 0
            if fw < 200:                     # 页面还没布局好，退回去用卡片宽度
                fw = (par.width() - 12) if par.width() > 240 else 600
            avail = max(240, fw - 8)
            key = (tuple(shown), int(avail))
            if not force and _last.get("key") == key:   # 同样的宽度不重复铺，避免套娃重排
                return _last["rows"]
            _last["key"] = key
            rows, cur = [], []
            for n in shown:
                if n not in cell_box:
                    continue
                if n.endswith("偏移量") and n.startswith("X") and cur:
                    rows.append(cur)       # 六个偏移量自成整行
                    cur = []
                trial = cur + [n]
                if len(trial) > PER or _fit(trial, avail) is None:
                    if cur:
                        rows.append(cur)
                        cur = [n]
                    else:
                        cur = [n]
                else:
                    cur = trial
            if cur:
                rows.append(cur)
            for r, row in enumerate(rows):
                k = _fit(row, avail)
                k = 1.0 if k is None else k
                x = 0
                for p, n in enumerate(row):
                    _apply(n, k)
                    grid.addWidget(cell_box[n], r, p,
                                   Qt.AlignmentFlag.AlignLeft
                                   | Qt.AlignmentFlag.AlignVCenter)
                    x += _cell_w(n, k) + 6
            _last["rows"] = len(rows) or 1
            # 同一页里换指令时 form_host 尺寸没变，Qt 不会自动重排，必须自己激活一次，
            # 否则格子会全部堆在 (0,0) 上（用户看到的「参数区内容乱了」）
            grid.invalidate()
            grid.activate()
            form_host.updateGeometry()
            return _last["rows"]

        for n in order:
            grid.removeWidget(cell_box[n])
        nrow = max(1, place(order, force=True))
        form_host.setMinimumHeight(nrow * 30 + 4)

        def _repack_all():
            if resize_hook["fn"] is not _repack_all:   # 已被带显隐逻辑的 relayout 接管
                return
            for n in order:
                grid.removeWidget(cell_box[n])
                cell_box[n].setVisible(True)
            h = max(1, place(order, force=True))
            form_host.setMinimumHeight(h * 30 + 4)

        resize_hook["fn"] = _repack_all
        # 页面刚建好时 form_host 还没有真实宽度，等这一轮布局结束再按真实宽度铺一次，
        # 否则会把输入框一直压在最小宽度上（看起来像参数区被挤乱）
        QTimer.singleShot(0, _repack_all)

        # 按实拍图做字段显隐并重排（隐藏的整格不占位，下方按钮跟着上移）
        names = [n for n, _w in cells]
        if any(k in cell_box for k in ("数据源", "坐标系类型", "用户坐标系类型",
                                       "等待类型", "参数类型", "指定姿态", "条件类型")):
            _PER = PER

            def relayout():
                for _c in range(8):
                    grid.setColumnStretch(_c, 0)
                grid.setColumnStretch(PER, 1)
                hide = set()
                sc = editors.get("数据源")
                if isinstance(sc, QComboBox) and sc.currentText() == "全局变量":
                    hide |= {k for k in names if k.endswith("偏移量")}
                ct = editors.get("坐标系类型")
                if isinstance(ct, QComboBox):
                    t = ct.currentText()
                    if "工具坐标系" in cell_box:          # 位姿偏移
                        if t == "基坐标系":
                            hide |= {"用户坐标系", "工具坐标系"}
                    if "坐标系序号" in cell_box:          # 偏移量 / 区间偏移
                        if t != "用户坐标系":
                            hide.add("坐标系序号")
                    if "新工具坐标系" in cell_box:        # 启用坐标系变换
                        if t not in ("工具", "用户&工具"):
                            hide.add("新工具坐标系")
                for _pair in (("原坐标系类型", "原坐标系", "原坐标系序号"),
                              ("新坐标系类型", "新坐标系", "新坐标系序号"),
                              ("用户坐标系类型", "用户坐标系", "用户坐标系ID")):
                    _tc = editors.get(_pair[0])
                    if not isinstance(_tc, QComboBox) or _pair[1] not in cell_box:
                        continue
                    if _tc.currentText() == "动态":     # 动态 → 填序号，静态 → 选坐标系
                        hide |= {_pair[1]}
                    else:
                        hide.add(_pair[2])
                _per = _PER
                cc = editors.get("条件类型")           # IF / ELSE IF / WHILE 条件类型联动
                if isinstance(cc, QComboBox) and "继电器编号" in cell_box:
                    t = cc.currentText()
                    _allc = {"事件关系", "端口号", "电平值", "条件值", "继电器编号",
                             "状态", "变量号", "比较符", "值"}
                    _show = {"输入端口": {"事件关系", "端口号", "电平值"},
                             "输出端口": {"事件关系", "端口号", "电平值"},
                             "PLC": {"事件关系", "继电器编号", "状态"},
                             "布尔": {"条件值"},
                             "变量": {"变量号", "比较符", "值"},
                             "寄存器": {"变量号", "比较符", "值"}}.get(t, set())
                    hide |= (_allc - _show)
                    if t in ("变量", "寄存器"):
                        _per = 4                       # 实拍：条件类型 | 变量号 | 比较符 | 值 一行
                sda = editors.get("数据源")
                if isinstance(sda, QComboBox) and "指定姿态" in editors and "全局变量" in cell_lbl:
                    _t = sda.currentText()
                    _txt = ("临时点" if _t == "临时点 - 常量"
                            else ("全局变量ID" if "临时点" in _t else "全局变量"))
                    cell_lbl["全局变量"].setText(_txt)
                    cell_lbl["全局变量"].setFixedWidth(
                        _fm.horizontalAdvance(_txt) + 2)
                pt2 = editors.get("参数类型")           # 延时：常量填时长，变量填 GV 号
                if isinstance(pt2, QComboBox) and "变量编号" in cell_box:
                    if pt2.currentText() == "变量":
                        hide.add("时长")
                    else:
                        hide.add("变量编号")
                wt = editors.get("等待类型")
                if isinstance(wt, QComboBox):           # 等待：字段随等待类型变
                    t = wt.currentText()
                    if t == "全局变量(值判断)":
                        _per = 5
                    if t in ("PLC", "全局变量(逻辑判断)"):
                        hide |= {"端口号", "端口值", "比较符号", "目标来源", "目标值"}
                    elif t == "全局变量(值判断)":
                        hide |= {"事件关系", "端口号", "端口值"}
                    elif t in ("输入信号边沿", "输入信号边沿保持"):
                        hide |= {"事件关系", "端口值", "变量序号", "比较符号",
                                 "目标来源", "目标值"}
                    elif t == "输出端口":
                        hide |= {"事件关系", "端口号", "端口值", "变量序号",
                                 "比较符号", "目标来源", "目标值"}
                    else:                                # 输入端口
                        hide |= {"变量序号", "比较符号", "目标来源", "目标值"}
                vis = [n for n in names if n not in hide]
                for n in names:
                    grid.removeWidget(cell_box[n])
                    cell_box[n].setVisible(n not in hide)
                # 按可用宽度重新铺格（偏移量整行规则在 place() 里）
                nrow3 = max(1, place(vis, force=True))
                form_host.setMinimumHeight(max(1, nrow3) * 30 + 4)
                grid.invalidate()
                form_host.updateGeometry()
                form_host.update()

            for _k in ("数据源", "坐标系类型", "原坐标系类型", "新坐标系类型",
                       "用户坐标系类型", "等待类型", "参数类型", "条件类型"):
                _w = editors.get(_k)
                if isinstance(_w, QComboBox):
                    _w.currentTextChanged.connect(relayout)
            resize_hook["fn"] = relayout
            relayout()

        # 全局变量赋值：一个输入框直接写表达式（最多 3 个值，插前两个自动加括号）
        if kind == "全局变量" and isinstance(editors.get("赋值"), QLineEdit):
            eb = editors["赋值"]
            eb.setPlaceholderText("最多 3 个值，前两个自动加括号：(GV_2+GV_3)*GV_4；gv2 = GV_2")
            good = {"t": eb.text()}

            def _norm_out():
                # 失焦即整理：统一变量写法，3 个值自动补成 (前两个) 第三个
                eb.setText(auto_paren(eb.text().strip()))
                good["t"] = eb.text()

            eb.editingFinished.connect(_norm_out)

            def _guard(*_):
                txt = eb.text().strip()
                if not txt:
                    return
                n, ok = expr_operands(txt)
                if n > 3:
                    eb.setText(good["t"])   # 超过 3 个值：这一笔直接不收（不再弹提示）
                    return
                if ok:
                    good["t"] = txt

            eb.textChanged.connect(_guard)

        # 目标类型 / 源类型 与 GV 字段联动
        def link(tname, vname):
            tc = editors.get(tname)
            pair = gvfields.get(vname)
            if tc is None or pair is None or not isinstance(tc, QComboBox):
                return
            cb, sp = pair

            def upd(*_):
                isgv = tc.currentText() == "GV变量"
                cb.setVisible(isgv)
                sp.setVisible(not isgv)
                gvmode[vname] = "gv" if isgv else "const"
            tc.currentTextChanged.connect(upd)
            upd()

        link("赋值方式", "赋值")

        # 普通数值参数的 常量 / GV变量 切换
        for k, tc in list(editors.items()):
            if not k.endswith("_类型") or not isinstance(tc, QComboBox):
                continue
            box = editors.get(k[:-2])
            if not isinstance(box, (QSpinBox, QDoubleSpinBox)):
                continue

            def upd2(txt, b=box):
                b.setReadOnly(txt == "GV变量")
                b.setStyleSheet("background:#eef4fa;" if txt == "GV变量" else "")
            tc.currentTextChanged.connect(upd2)
            upd2(tc.currentText())

        # 数据源 联动：全局变量 → 只填首址；常量 → 直接填 X/Y/Z/A/B/C（说明书表3）
        # （原旧逻辑已合并到上面的 upd_src，这里不再重复连接）
        # 速度单位：关节运动为转/分，直线·圆弧·圆运动为 mm/s（说明书 4.3.3.2）
        if cat == "运动指令" and kind in ("曲线-速度", "曲线-关节"):
            sp = editors.get("速度")
            if isinstance(sp, (QSpinBox, QDoubleSpinBox)):
                spd_unit = "转/分" if (preset.get("运动类型") or "直线运动") == "关节运动" else "mm/s"
                sp.setSuffix(" " + spd_unit)
                sp.setFixedWidth(112)

        # 曲线运动：切换「运动类型」后按新类型重排设定点（圆弧补中间点、圆运动补圆心点/圆面点）
        if cat == "运动指令" and kind in ("曲线-速度", "曲线-关节"):
            mc = editors.get("运动类型")
            if isinstance(mc, QComboBox):
                def mt_changed(*_a):
                    vals = collect()
                    keep = mc.currentText()
                    if preset.get("运动类型") == keep and cur.get("_mt") == keep:
                        return
                    cur["_mt"] = keep
                    build_form(cat, kind, vals, variant)
                mc.currentTextChanged.connect(mt_changed)

        build_bar()

    def collect():
        p = {}
        for k, e in editors.items():
            if k == "旋转角度" and attang["ro"] is not None and attang["ro"].isVisible():
                p[k] = attang["ro"].text()      # 角度来源=全局变量：存 GV 号
            elif k in ptfields:
                p[k] = ptfields[k]
            elif k in gvfields:
                cb, sp = gvfields[k]
                p[k] = int(cb.currentData()) if gvmode.get(k) == "gv" else sp.value()
            elif isinstance(e, QComboBox):
                d = e.currentData()
                p[k] = d if d is not None else e.currentText()
            elif isinstance(e, QCheckBox):
                p[k] = e.isChecked()
            elif isinstance(e, (QSpinBox, QDoubleSpinBox)):
                p[k] = e.value()
            else:
                p[k] = auto_paren(e.text()) if k == "赋值" else e.text()
            if k == "值":
                p[k] = cond_val(p[k])          # 6 / GV_6 / MR_6 统一写法
        if cur["variant"]:
            p["_variant"] = cur["variant"]
        return p

    # ---------- 任务类型菜单（分类 ▸ 指令 ▸ 子功能） ----------
    def choose(cat, kind, op):
        preset = dict(SUBPRESET.get((cat, kind, op), {})) if op else {}
        # 「基础指令 ▸ 偏移 ▸ 偏移量…」内部仍按「偏移指令」记录，便于描述与执行
        if cat == "基础指令" and kind == "偏移" and op:
            build_form("偏移指令", op, preset)
            return
        build_form(cat, kind, preset, variant=op)

    # 实拍样式级联菜单（作为页面内浮层，位置固定不跳闪）
    panel = _MenuPanel(w)
    _MenuCloser(panel, btn_task)

    def l2_items(cat, kinds):
        # 基础指令按实拍分三列：14 项 / 14 项 / 6 项
        breaks = {"启动输入监控", "PWM操作"} if cat == "基础指令" else set()
        rows = 14
        out = []
        for kind in kinds:
            brk = kind in breaks
            ops = SUBOPS.get((cat, kind))
            if ops:
                out.append((kind, (lambda c=cat, k=kind, o=ops, r=rows: (
                    [(op, None, (lambda c2=c, k2=k, o2=op: choose(c2, k2, o2)))
                     for op in o], r)), None, brk))
            else:
                out.append((kind, None,
                            (lambda c=cat, k=kind: choose(c, k, None)), brk))
        return out, rows

    def l1_items():
        return [(cat, (lambda c=cat, ks=kinds: l2_items(c, ks)), None)
                for cat, kinds in CATALOG.items()]

    panel.start(l1_items())

    def open_menu():
        if panel.isVisible():
            panel.hide()
            return
        panel.start(l1_items())
        _open_panel(panel, btn_task, w)

    btn_task.clicked.connect(open_menu)

    # ---------- 行列表 ----------
    def fill_rows(keep=None):
        hs = tr.horizontalScrollBar().value()
        vs = tr.verticalScrollBar().value()
        sel = tr.currentRow() if keep is None else keep
        tr.setRowCount(0)
        for i, ins in enumerate(app._rows()):
            tr.insertRow(i)
            it0 = QTableWidgetItem(str(i + 1))
            it0.setFlags(it0.flags() & ~Qt.ItemFlag.ItemIsEditable)
            it1 = QTableWidgetItem(describe(app, ins))
            it1.setFlags(it1.flags() & ~Qt.ItemFlag.ItemIsEditable)
            it2 = QTableWidgetItem(getattr(ins, "remark", ""))
            it2.setToolTip(getattr(ins, "remark", "") or "双击可填写备注")
            tr.setItem(i, 0, it0)
            tr.setItem(i, 1, it1)
            tr.setItem(i, 2, it2)
        if app.run_state == "running" and 0 <= app.pc < tr.rowCount():
            tr.selectRow(app.pc)
        elif tr.rowCount() and sel >= 0:
            tr.selectRow(min(sel, tr.rowCount() - 1))
        ed_name.setText(app.cur_prog or "")
        tr.horizontalScrollBar().setValue(hs)
        tr.verticalScrollBar().setValue(vs)
        # 页面真正显示出来后再按实际宽度铺一次格
        QTimer.singleShot(0, lambda: (resize_hook["fn"] or (lambda: None))())
    app.refresh_prog_rows = fill_rows

    def on_edit(it):
        if it.column() != 2:
            return
        rows = app._rows()
        if 0 <= it.row() < len(rows):
            rows[it.row()].remark = it.text()

    tr.itemChanged.connect(on_edit)

    def on_row(*_):
        r = tr.currentRow()
        rows = app._rows()
        hs = tr.horizontalScrollBar().value()
        if 0 <= r < len(rows):
            ins = rows[r]
            build_form(ins.cat, ins.kind, ins.p, variant=ins.p.get("_variant"))
        tr.horizontalScrollBar().setValue(hs)
        QTimer.singleShot(0, lambda: tr.horizontalScrollBar().setValue(hs))

    tr.itemSelectionChanged.connect(on_row)

    # ---------- 操作 ----------
    def gv_bad():
        """全局变量赋值式超过 3 个值 → 拦住不保存（3 个值时括号已由 auto_paren 自动补）"""
        if cur["kind"] != "全局变量":
            return False
        n, ok = expr_operands(collect().get("赋值"))
        if ok and 0 < n <= 3:
            return False
        app.log(f"赋值式不合规，未保存：{collect().get('赋值')!r}（最多 3 个值）")
        return True

    def ensure_new():
        """新建页：第一次插入时按「程序名称」建立空程序（重名当场拦住）"""
        if not newmode:
            return True
        if app.cur_prog and app.cur_prog in app.programs:
            return True
        nm = (ed_name.text() or "").strip()
        if not nm:
            k = 1
            while f"程序{k}" in app.programs:
                k += 1
            nm = f"程序{k}"
            ed_name.setText(nm)
        if nm in app.programs:
            app.toast(f"程序名称【{nm}】已存在，请换个名称")
            return False
        app.programs[nm] = []
        app.prog_kind[nm] = getattr(app, "new_prog_kind", "基础程序") or "基础程序"
        app.cur_prog = nm
        app.log(f"新建{app.prog_kind[nm]}【{nm}】")
        return True

    def add():
        if not ensure_new():
            return
        if not app.cur_prog:
            return app.toast("请先在【新建-基础程序】里建一个程序")
        if gv_bad():
            return
        rows = app._rows()
        ins = Instr(cur["cat"], cur["kind"], collect())
        r = tr.currentRow()
        if 0 <= r < len(rows):
            rows.insert(r + 1, ins)
        else:
            rows.append(ins)
        app.log(f"插入指令：{describe(app, ins)}")
        fill_rows()
        tr.selectRow(min(len(rows) - 1, (r + 1) if r >= 0 else len(rows) - 1))
        on_row()

    def modify():
        r = tr.currentRow()
        rows = app._rows()
        if not (0 <= r < len(rows)):
            return app.toast("请先选中一行")
        if gv_bad():
            return
        keep = getattr(rows[r], "remark", "")
        rows[r] = Instr(cur["cat"], cur["kind"], collect())
        rows[r].remark = keep
        app.log(f"修改第 {r + 1} 行：{describe(app, rows[r])}")
        fill_rows()
        on_row()

    def delete():
        r = tr.currentRow()
        rows = app._rows()
        if not (0 <= r < len(rows)):
            return app.toast("请先选中一行")
        rows.pop(r)
        fill_rows()
        on_row()

    def prop():
        r = tr.currentRow()
        rows = app._rows()
        if not (0 <= r < len(rows)):
            return app.toast("请先选中一行")
        ins = rows[r]
        txt = "；".join(f"{a} = {b}" for a, b in ins.p.items() if not a.startswith("_"))
        app.toast(txt[:170] or ins.kind)

    def run_one():
        r = tr.currentRow()
        if not (0 <= r < len(app._rows())):
            return app.toast("请先选中一行")
        app.pc = r
        app.run_state = "running"
        app.log(f"从第 {r + 1} 行开始执行")

    # ---------- 运行曲线（单步） ----------
    def run_curve():
        r = tr.currentRow()
        if r < 0:
            return app.toast("请先选中要运行的曲线")
        app.curve_run(r)
        fill_rows()

    # ---------- 程序全屏 + 复制 / 剪切 / 粘贴 ----------
    clip = {"rows": [], "idx": [], "cut": False}

    def open_full():
        d = ProgFullDialog(app, app._rows(), tr.currentRow())
        if not d.exec() or not d.idxs:
            return
        rows = app._rows()
        clip["idx"] = [i for i in d.idxs if 0 <= i < len(rows)]
        clip["rows"] = [rows[i] for i in clip["idx"]]
        clip["cut"] = (d.mode == "剪切")
        build_bar()
        app.log(f"{d.mode} {len(clip['rows'])} 条指令，选中目标行后粘贴")

    def cancel_clip():
        clip.update({"rows": [], "idx": [], "cut": False})
        build_bar()
        app.log("取消粘贴")

    def paste(forward=True):
        if not clip["rows"]:
            return
        rows = app._rows()
        tgt = tr.currentRow()
        if tgt < 0:
            tgt = len(rows) - 1
        newrows = []
        for c in clip["rows"]:
            ni = Instr(c.cat, c.kind, dict(c.p))
            ni.remark = getattr(c, "remark", "")
            newrows.append(ni)
        if clip["cut"]:
            for i2 in sorted(clip["idx"], reverse=True):
                if 0 <= i2 < len(rows):
                    if i2 < tgt:
                        tgt -= 1
                    rows.pop(i2)
            tgt = max(-1, tgt)
        pos = tgt if forward else tgt + 1
        pos = max(0, min(pos, len(rows)))
        rows[pos:pos] = newrows
        app.log(f"{'正向' if forward else '逆向'}粘贴 {len(newrows)} 条指令到第 {pos + 1} 行")
        clip.update({"rows": [], "idx": [], "cut": False})
        fill_rows()
        tr.selectRow(pos)
        build_bar()

    def build_bar():
        while bar.count():
            it = bar.takeAt(0)
            w0 = it.widget()
            if w0 is not None:
                w0.setParent(None)
                w0.deleteLater()
        if clip["rows"]:
            bar.addWidget(lab(f"已{'剪切' if clip['cut'] else '复制'} "
                              f"{len(clip['rows'])} 条，选择目标行后：", C_WARN, 11))
            bar.addWidget(btn("正向粘贴", lambda: paste(True), True, 104))
            bar.addWidget(btn("逆向粘贴", lambda: paste(False), False, 104))
            bar.addWidget(btn("取消", cancel_clip, False, 80))
        else:
            for txt, fn, pr in (("运行曲线", run_curve, False), ("删除", delete, False),
                                ("修改", modify, False), ("插入", add, True)):
                bar.addWidget(btn(txt, fn, pr, 106))
            if pt_order:
                def add_here():
                    nm = ptctx["last"] or pt_order[0]
                    adders[nm]()
                bar.addWidget(btn("添加", add_here, False, 86))
            bar.addWidget(btn("返回", lambda: app.page_back(), False, 106))
        bar.addStretch(1)

    b_full.clicked.connect(open_full)
    ed_name.mousePressEvent = lambda e: open_full()
    build_bar()

    cm = QMenu(tr)
    cm.setStyleSheet(
        "QMenu{background:#ffffff;border:1px solid #b7d2e8;padding:2px;}"
        "QMenu::item{padding:4px 20px 4px 12px;}"
        "QMenu::item:selected{background:#cfe4f7;color:#10344f;}")
    cm.addAction("查看指令属性", prop)
    cm.addAction("从本行开始执行", run_one)
    tr.setContextMenuPolicy(Qt.ContextMenuPolicy.CustomContextMenu)
    tr.customContextMenuRequested.connect(
        lambda pos: cm.exec(tr.viewport().mapToGlobal(pos)))

    build_form("运动指令", "曲线-速度")
    fill_rows()
    if tr.rowCount():
        tr.selectRow(0)
        on_row()
    return w

# ==================== 自动运行 ====================
def run_page(app):
    from PySide6.QtCore import QTimer
    w = QWidget()
    v = QVBoxLayout(w)
    v.setContentsMargins(0, 0, 0, 0)
    v.setSpacing(5)

    top = QFrame()
    top.setObjectName("card")
    g = QGridLayout(top)
    g.setContentsMargins(8, 6, 8, 6)
    g.setHorizontalSpacing(6)
    g.addWidget(lab("运行速度%"), 0, 0)
    sp = QSpinBox()
    sp.setRange(1, 100)
    sp.setValue(app.run_cfg["speed"])
    sp.valueChanged.connect(lambda x: app.run_cfg.__setitem__("speed", x))
    g.addWidget(sp, 0, 1)
    g.addWidget(lab("运动次数"), 0, 2)
    tm = QSpinBox()
    tm.setRange(0, 9999)
    tm.setValue(app.run_cfg["times"])
    tm.valueChanged.connect(lambda x: app.run_cfg.__setitem__("times", x))
    g.addWidget(tm, 0, 3)
    g.addWidget(lab("运动模式"), 1, 0)
    md = QComboBox()
    md.addItems(["单次运动", "单步运动", "循环运动"])
    md.setCurrentText(app.run_cfg["mode"])
    md.currentTextChanged.connect(lambda x: app.run_cfg.__setitem__("mode", x))
    g.addWidget(md, 1, 1, 1, 3)
    v.addWidget(top)

    st = QFrame()
    st.setObjectName("card")
    sv = QVBoxLayout(st)
    sv.setContentsMargins(8, 6, 8, 6)
    sv.setSpacing(3)
    lab_state = QLabel()
    lab_state.setFont(QFont("Microsoft YaHei UI", 12, QFont.Weight.DemiBold))
    lab_state.setStyleSheet(f"color:{C_HI}")
    sv.addWidget(lab_state)
    lab_row = QLabel()
    lab_row.setFont(QFont("Consolas", 9))
    lab_row.setWordWrap(True)
    sv.addWidget(lab_row)
    lab_pose = QLabel()
    lab_pose.setFont(QFont("Consolas", 8))
    lab_pose.setWordWrap(True)
    lab_pose.setStyleSheet(f"color:{C_SUB}")
    sv.addWidget(lab_pose)
    v.addWidget(st)

    h1 = QHBoxLayout()
    h1.addWidget(btn("程序运行", app.prog_run, True))
    h1.addWidget(btn("暂停", app.prog_pause))
    h1.addWidget(btn("程序停止", app.prog_stop))
    v.addLayout(h1)
    h2 = QHBoxLayout()
    h2.addWidget(btn("单步执行", app.prog_step))
    h2.addWidget(btn("步退", app.prog_stepback))
    h2.addWidget(btn("运行至零点", app.run_to_zero))
    v.addLayout(h2)
    v.addStretch(1)

    def refresh():
        m = {"idle": "空闲 / 停止", "running": "运行中", "paused": "暂停",
             "stopped": "已停止"}[app.run_state]
        lab_state.setText(f"状态：{m}    {app.cur_prog or ''}")
        rows = app._rows()
        cur = rows[app.pc] if 0 <= app.pc < len(rows) else None
        lab_row.setText(f"行 {min(app.pc + 1, max(1, len(rows)))}/{len(rows)}  "
                        + (f"{cur.kind}  {cur.p.get('输出端口', '')}" if cur else "—"))
        x, y, z, A, B, C = R.T_to_pose(app.tcp_T())
        lab_pose.setText(f"X{x:8.1f} Y{y:8.1f} Z{z:8.1f}\nA{A:6.1f} B{B:6.1f} C{C:6.1f}"
                         f"\nEJ1 {app.ej[0]:.1f}°   循环 {app.cycle_done}")
        QTimer.singleShot(300, refresh)
    refresh()
    return w


# ==================== 端口 ====================
def io_page(app):
    tabs = QTabWidget()
    w1 = QWidget()
    v1 = QVBoxLayout(w1)
    g = QGridLayout()
    g.setHorizontalSpacing(3)
    g.setVerticalSpacing(3)
    for y in range(18):
        b = QPushButton(f"Y{y}\n{app.io_y[y]}")
        b.setFixedSize(56, 42)
        b.setCheckable(True)
        b.setChecked(bool(app.io_y[y]))

        def mk(y, b):
            def f():
                app.io_y[y] = 1 if b.isChecked() else 0
                b.setText(f"Y{y}\n{app.io_y[y]}")
                app.log(f"手动置位 Y{y}={app.io_y[y]}")
                app._refresh_all()
            return f
        b.clicked.connect(mk(y, b))
        if y in app.io_note_y:
            b.setToolTip(app.io_note_y[y])
            b.setText(f"Y{y}·{app.io_note_y[y][:2]}\n{app.io_y[y]}")
        g.addWidget(b, y // 6, y % 6)
    v1.addLayout(g)
    v1.addWidget(lab("Y8=激光  Y9=保护气  Y14=送粉（与用户口径一致）", C_SUB, 10))
    v1.addStretch(1)
    tabs.addTab(w1, "设置输出端口")

    w2 = QWidget()
    v2 = QVBoxLayout(w2)
    g2 = QGridLayout()
    g2.setHorizontalSpacing(3)
    g2.setVerticalSpacing(3)
    for x in range(20):
        b = QPushButton(f"X{x}\n{app.io_x[x]}")
        b.setFixedSize(56, 42)
        b.setCheckable(True)
        b.setChecked(bool(app.io_x[x]))

        def mk2(x, b):
            def f():
                app.io_x[x] = 1 if b.isChecked() else 0
                b.setText(f"X{x}\n{app.io_x[x]}")
                app.log(f"模拟输入 X{x}={app.io_x[x]}")
            return f
        b.clicked.connect(mk2(x, b))
        g2.addWidget(b, x // 5, x % 5)
    v2.addLayout(g2)
    v2.addWidget(lab("监测输入端口，点击可模拟外部信号", C_SUB, 10))
    v2.addStretch(1)
    tabs.addTab(w2, "监测输入端口")

    w3 = QWidget()
    v3 = QVBoxLayout(w3)
    for ch in range(4):
        h = QHBoxLayout()
        h.addWidget(lab(f"通道{ch}"))
        sp = QDoubleSpinBox()
        sp.setRange(0.0, 11.99)
        sp.setValue(app.ad[ch])
        sp.setMaximumWidth(90)
        h.addWidget(sp)
        h.addWidget(btn("发送", lambda _=False, c=ch, s=sp: (
            app.ad.__setitem__(c, s.value()), app.log(f"模拟量通道{c} -> {s.value():.2f}V"))))
        h.addStretch(1)
        v3.addLayout(h)
    v3.addWidget(lab("脉冲+总线混合主控制器 4 路，输出范围 [0,12)V", C_SUB, 10))
    v3.addStretch(1)
    tabs.addTab(w3, "设置模拟量")

    w4 = QWidget()
    v4 = QVBoxLayout(w4)
    v4.addWidget(lab("输入端口号，多个用下划线连接（如 1_2_3）", C_SUB, 10))
    e = QLineEdit("1_2_3")
    v4.addWidget(e)
    t = tbl(["继电器", "状态"], [90, 60])
    v4.addWidget(t, 1)

    def add_relay():
        t.setRowCount(0)
        i = 0
        for s in e.text().split("_"):
            if not s.strip():
                continue
            t.insertRow(i)
            t.setItem(i, 0, QTableWidgetItem("R" + s.strip()))
            t.setItem(i, 1, QTableWidgetItem("0"))
            i += 1
    v4.addWidget(btn("添加", add_relay, True, 70))
    tabs.addTab(w4, "监测继电器端口")
    return tabs


# ==================== 工具 / 用户坐标系 ====================
def tools_page(app):
    w = QWidget()
    v = QVBoxLayout(w)
    v.setContentsMargins(0, 0, 0, 0)
    t = tbl(["ID", "名称", "X", "Y", "Z", "A", "B", "C"],
            [34, 96, 56, 56, 56, 48, 48, 48])

    def fill():
        t.setRowCount(0)
        for tid, row in app.tools.items():
            r = t.rowCount()
            t.insertRow(r)
            t.setItem(r, 0, QTableWidgetItem(str(tid)))
            for c, val in enumerate(row[0:1] + [f"{0.0 if abs(x) < 5e-7 else x:.2f}" for x in row[1:]]):
                t.setItem(r, c + 1, QTableWidgetItem(str(val)))
    fill()
    v.addWidget(t, 1)

    def new():
        tid = max(app.tools) + 1
        app.tools[tid] = [f"t{tid}", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        fill()
        app.tool_combo_reload()
        app.log(f"新建工具 t{tid}")

    def edit():
        r = t.currentRow()
        if r < 0:
            return app.toast("请先选择工具")
        tid = int(t.item(r, 0).text())
        d = QDialog(app)
        d.setStyleSheet(app.styleSheet())
        d.setWindowTitle("工具偏置")
        vv = QVBoxLayout(d)
        f = QFormLayout()
        eds = {}
        for i, nm in enumerate(("X", "Y", "Z", "A", "B", "C")):
            e = QDoubleSpinBox()
            e.setRange(-2000, 2000)
            e.setDecimals(2)
            e.setValue(app.tools[tid][i + 1])
            eds[nm] = e
            f.addRow(nm, e)
        vv.addLayout(f)
        bb = QDialogButtonBox(QDialogButtonBox.StandardButton.Ok |
                              QDialogButtonBox.StandardButton.Cancel)
        bb.accepted.connect(d.accept)
        bb.rejected.connect(d.reject)
        vv.addWidget(bb)
        if d.exec():
            app.tools[tid] = [app.tools[tid][0]] + [eds[n].value() for n in "XYZABC"]
            fill()
            app.tool_combo_reload()

    h = QHBoxLayout()
    h.addWidget(btn("新建工具", new, True))
    h.addWidget(btn("编辑偏置", edit))
    h.addWidget(btn("删除", lambda: (app.tools.pop(int(t.item(t.currentRow(), 0).text()), None)
                                     if t.currentRow() >= 0 else None, fill())))
    h.addStretch(1)
    v.addLayout(h)

    # ---- 标记点一点法：工件表面取一点，枪尖对上去，反算法兰到尖端的偏置 ----
    def rec_marker():
        T = app.tcp_T()
        app.marker_pt = np.array([T[0, 3], T[1, 3], T[2, 3]], float)
        app.viewer.marker = app.marker_pt.copy()
        app.viewer.update()
        app.log(f"标记点 P0 记录 X{T[0, 3]:.1f} Y{T[1, 3]:.1f} Z{T[2, 3]:.1f}")

    def build_tool():
        p0 = getattr(app, "marker_pt", None)
        if p0 is None:
            return app.toast("请先把枪尖对到工件表面的标记点，再点①记录")
        F = app.rb.fk(app.q)                       # 法兰位姿
        # 工具坐标系：原点在枪尖，Z 绕法兰 X 转 180（+Z 上升、-Z 下降），
        # X 仍沿法兰 X，Y 由右手定则随之反向
        T_tool = np.eye(4)
        T_tool[:3, :3] = np.diag([1.0, -1.0, -1.0])
        T_tool[:3, 3] = F[:3, :3].T @ (np.asarray(p0, float) - F[:3, 3])
        tid = max(app.tools) + 1
        app.tools[tid] = [f"t{tid}_标记点"] + [round(v, 3)
                                              for v in R.T_to_pose(T_tool)]
        fill()
        app.tool_combo_reload()
        cb = getattr(app.float, "cmb_tool", None)
        if cb is not None:
            i = cb.findData(tid)
            if i >= 0:
                cb.setCurrentIndex(i)
        T2 = app.tcp_T()
        err = float(np.linalg.norm(np.array([T2[0, 3], T2[1, 3], T2[2, 3]]) - p0))
        app.log(f"一点法标定完成：t{tid}，尖端回代误差 {err:.3f}mm")

    h2 = QHBoxLayout()
    h2.addWidget(btn("① 记录标记点", rec_marker))
    h2.addWidget(btn("② 一点法标定", build_tool, True))
    lab = QLabel("枪尖对到标记点 → ① → ②，算出法兰到尖端偏置（+Z 上升 / −Z 下降）")
    lab.setStyleSheet("color:#555;")
    h2.addWidget(lab, 1)
    v.addLayout(h2)
    return w


def uframe_page(app):
    w = QWidget()
    v = QVBoxLayout(w)
    v.setContentsMargins(0, 0, 0, 0)
    t = tbl(["ID", "名称", "X", "Y", "Z", "A", "B", "C"],
            [34, 96, 56, 56, 56, 48, 48, 48])

    def fill():
        t.setRowCount(0)
        for uid, row in app.uframes.items():
            r = t.rowCount()
            t.insertRow(r)
            t.setItem(r, 0, QTableWidgetItem(str(uid)))
            for c, val in enumerate(row[0:1] + [f"{0.0 if abs(x) < 5e-7 else x:.2f}" for x in row[1:]]):
                t.setItem(r, c + 1, QTableWidgetItem(str(val)))
    fill()
    v.addWidget(t, 1)
    rec = {}

    def rec_pt(n):
        x, y, z, A, B, C = R.T_to_pose(app.tcp_T())
        rec[n] = np.array([x, y, z])
        app.toast(f"P{n} 已记录 X{x:.1f} Y{y:.1f} Z{z:.1f}")

    def build():
        if len(rec) < 3:
            return app.toast("请先依次记录 P1 原点、P2 X 向点、P3 XY 面点")
        o, px, pxy = rec[1], rec[2], rec[3]
        ex = px - o
        ex /= np.linalg.norm(ex)
        v1 = pxy - o
        ez = np.cross(ex, v1)
        ez /= np.linalg.norm(ez)
        ey = np.cross(ez, ex)
        A, B, C = R.R_to_ABC(np.column_stack([ex, ey, ez]))
        uid = max(app.uframes) + 1
        app.uframes[uid] = [f"u{uid}_三点法", o[0], o[1], o[2], A, B, C]
        fill()
        app.uframe_combo_reload()
        app.log(f"新建用户坐标系 u{uid}")

    h1 = QHBoxLayout()
    h1.addWidget(btn("① P1 原点", lambda: rec_pt(1)))
    h1.addWidget(btn("② P2 X向", lambda: rec_pt(2)))
    h1.addWidget(btn("③ P3 XY面", lambda: rec_pt(3)))
    h1.addWidget(btn("生成", build, True, 60))
    v.addLayout(h1)

    # ---- 标记点法：原点取标记点，Z 取工具轴反方向（朝外），X 取工具 X 投影，Y 按右手定则 ----
    def build_from_marker():
        p0 = getattr(app, "marker_pt", None)
        if p0 is None:
            return app.toast("请先在工具页记录标记点（枪尖对到工件表面）")
        Tt = app.tcp_T()
        ez = -np.asarray(Tt[:3, 2], float)          # 工具 Z 朝下 → 用户 Z 朝上/朝外
        ez /= np.linalg.norm(ez)
        ex = np.asarray(Tt[:3, 0], float)
        ex = ex - ex.dot(ez) * ez                   # 投影到平面上，保证 X⊥Z
        ex /= np.linalg.norm(ex)
        ey = np.cross(ez, ex)                       # 右手定则：Y = Z × X
        A, B, C = R.R_to_ABC(np.column_stack([ex, ey, ez]))
        uid = max(app.uframes) + 1
        app.uframes[uid] = [f"u{uid}_标记点", round(p0[0], 3), round(p0[1], 3),
                            round(p0[2], 3), round(A, 3), round(B, 3), round(C, 3)]
        fill()
        app.uframe_combo_reload()
        app.viewer.uf = R.make_T(*app.uframes[uid][1:])
        app.viewer.update()
        cb = getattr(app.float, "cmf_uf", None) or getattr(app.float, "cmb_uf", None)
        if cb is not None:
            i = cb.findData(uid)
            if i >= 0:
                cb.setCurrentIndex(i)
        app.log(f"标记点法建用户坐标系 u{uid}：原点({p0[0]:.1f},{p0[1]:.1f},{p0[2]:.1f}) "
                f"X=({ex[0]:.2f},{ex[1]:.2f},{ex[2]:.2f}) Y=({ey[0]:.2f},{ey[1]:.2f},{ey[2]:.2f}) "
                f"Z=({ez[0]:.2f},{ez[1]:.2f},{ez[2]:.2f})")

    # ---- 附加轴轴心：工件绕 EJ1 回转，用户坐标系原点落在回转轴心，Z 沿管轴 ----
    def build_axis():
        import view3d
        tcx, tcz, _r, y0, y1 = view3d.tube_geom()
        o = np.array([tcx, (y0 + y1) / 2.0, tcz])
        ez = np.array([0.0, 1.0, 0.0])      # 管轴方向
        ex = np.array([1.0, 0.0, 0.0])      # 径向
        ey = np.cross(ez, ex)               # 右手定则：Y = Z × X
        A, B, C = R.R_to_ABC(np.column_stack([ex, ey, ez]))
        uid = max(app.uframes) + 1
        app.uframes[uid] = [f"u{uid}_轴心", round(float(o[0]), 3),
                            round(float(o[1]), 3), round(float(o[2]), 3),
                            round(A, 3), round(B, 3), round(C, 3)]
        fill()
        app.uframe_combo_reload()
        cb = getattr(app.float, "cmf_uf", None) or getattr(app.float, "cmb_uf", None)
        if cb is not None:
            i = cb.findData(uid)
            if i >= 0:
                cb.setCurrentIndex(i)
        app.viewer.uf = R.make_T(*app.uframes[uid][1:])
        app.viewer.uf_name = app.uframes[uid][0]
        app.viewer.update()
        app.log(f"附加轴轴心建用户坐标系 u{uid}：原点({o[0]:.1f},{o[1]:.1f},{o[2]:.1f}) "
                f"Z 沿管轴, X 径向")

    h2 = QHBoxLayout()
    h2.addWidget(btn("标记点 + 工具姿态生成", build_from_marker, True))
    h2.addWidget(btn("附加轴轴心生成", build_axis))
    lab2 = QLabel("原点=标记点，Z=枪轴反向（朝外），X=工具X投影，Y 由右手定则定")
    lab2.setStyleSheet("color:#555;")
    h2.addWidget(lab2, 1)
    v.addLayout(h2)
    return w


# ==================== 附加轴（按第 9 章） ====================
def ej_page(app, tab=0):
    cfg = getattr(app, "ejcfg", None)
    if cfg is None:
        app.ejcfg = {"连杆长度": 0.0, "减速比": 50.0, "正限位": 36000.0, "负限位": -36000.0,
                     "最大转速": 3000.0, "编码方向": "正向", "零位角": 0.0,
                     "模式": "速度模式", "加速时间": 200, "运行速度": 50.0,
                     "归零方向": "正向", "归零速度": 100.0, "回退速度": 20.0,
                     "回退角度": 2.0, "同步1": False, "同步2": False}
        cfg = app.ejcfg
    tabs = QTabWidget()

    def store(k):
        def f(v):
            cfg[k] = v
        return f

    # 机器参数（系统写死，只读）
    w = QWidget()
    f = QFormLayout(w)
    for k, lo, hi, dec in (("连杆长度", -5000, 5000, 2), ("减速比", 1, 1000, 2),
                           ("正限位", -1e6, 1e6, 1), ("负限位", -1e6, 1e6, 1),
                           ("最大转速", 1, 10000, 1), ("零位角", -3600, 3600, 2)):
        e = QDoubleSpinBox()
        e.setRange(lo, hi)
        e.setDecimals(dec)
        e.setValue(cfg[k])
        e.setMaximumWidth(200)
        e.setReadOnly(True)
        e.setButtonSymbols(QDoubleSpinBox.ButtonSymbols.NoButtons)
        e.setStyleSheet("background:#eef5fb;color:#5c7d95;")
        f.addRow(k + ("(mm)" if k == "连杆长度" else "°" if k in ("正限位", "负限位", "零位角")
                      else "(r/min)" if k == "最大转速" else "") + "  🔒", e)
    e = QComboBox()
    e.addItems(["正向", "反向"])
    e.setCurrentText(cfg["编码方向"])
    e.currentTextChanged.connect(store("编码方向"))
    e.setMaximumWidth(200)
    e.setEnabled(False)
    f.addRow("编码方向  🔒", e)
    f.addRow(lab("以上为尔必地 LT1850-D-6 出厂参数，由控制系统写死，操作员不能修改",
                 C_WARN, 10))
    tabs.addTab(w, "机器参数")

    # 驱动器
    wd = QWidget()
    vd = QVBoxLayout(wd)
    td = tbl(["驱动器", "分配轴", "方式"], [80, 110, 90], stretch_last=True)
    rows = [("J1", "本体 J1"), ("J2", "本体 J2"), ("J3", "本体 J3"), ("J4", "本体 J4"),
            ("J5", "本体 J5"), ("J6", "本体 J6"), ("J7", "附加轴 EJ1"), ("J8", "附加轴 EJ2")]
    for r, (a, b) in enumerate(rows):
        td.insertRow(r)
        td.setItem(r, 0, QTableWidgetItem(a))
        td.setItem(r, 1, QTableWidgetItem(b))
        td.setItem(r, 2, QTableWidgetItem("脉冲" if a in ("J7", "J8") else "总线"))
    vd.addWidget(td, 1)
    vd.addWidget(lab("标准配置可控制 3 个附加轴，授权后最多 5 个", C_SUB, 10))
    tabs.addTab(wd, "驱动器")

    # 模式（按第 9 章：附加轴类型/减速比/分辨率/软限位/使用模式）
    wm = QWidget()
    vm = QVBoxLayout(wm)
    vm.setSpacing(4)
    fm = QFormLayout()
    fm.setHorizontalSpacing(10)
    fm.setVerticalSpacing(3)

    lb_no = lab("EJ1（J7）  🔒", C_SUB)
    lb_typ = lab("回转轴（与卡盘同轴，仅旋转）  🔒", C_SUB)
    cm = QComboBox()
    cm.addItems(["关节模式", "速度模式", "伴随模式"])
    cm.setCurrentText(cfg.get("模式", "速度模式") if cfg.get("模式") in
                      ("关节模式", "速度模式", "伴随模式") else "速度模式")
    cm.setMaximumWidth(200)

    sp_ratio = QDoubleSpinBox()
    sp_ratio.setRange(1, 1000)
    sp_ratio.setDecimals(2)
    sp_ratio.setValue(float(cfg.get("减速比", 10.0)))
    sp_ratio.setMaximumWidth(200)
    sp_ratio.valueChanged.connect(lambda v: cfg.__setitem__("减速比", v))

    lb_res = lab("131072 p/r  🔒", C_SUB)
    sp_acc = QSpinBox()
    sp_acc.setRange(0, 10000)
    sp_acc.setValue(int(cfg.get("加速时间", 500)))
    sp_acc.setSuffix(" ms")
    sp_acc.setMaximumWidth(200)
    sp_acc.valueChanged.connect(store("加速时间"))
    sp_spd = QDoubleSpinBox()
    sp_spd.setRange(0, 3000)
    sp_spd.setDecimals(1)
    sp_spd.setValue(float(cfg.get("运行速度", 50)))
    sp_spd.setSuffix(" r/min")
    sp_spd.setMaximumWidth(200)
    sp_spd.valueChanged.connect(store("运行速度"))
    sp_lim = QDoubleSpinBox()
    sp_lim.setRange(0, 360000)
    sp_lim.setDecimals(0)
    sp_lim.setValue(float(cfg.get("软限位", 360000)))
    sp_lim.setSuffix(" °")
    sp_lim.setMaximumWidth(200)
    sp_lim.valueChanged.connect(lambda v: cfg.__setitem__("软限位", v))

    fm.addRow("附加轴号", lb_no)
    fm.addRow("轴类型", lb_typ)
    fm.addRow("使用模式", cm)
    fm.addRow("减速比", sp_ratio)
    fm.addRow("编码器分辨率", lb_res)
    fm.addRow("加速时间", sp_acc)
    fm.addRow("最大转速", sp_spd)
    fm.addRow("软限位", sp_lim)
    vm.addLayout(fm)

    note = lab("关节模式：可按角度定位，需与本体轴协同（协同包）后才能用\n"
               "速度模式：只设加速时间与转速，由【附加轴运动】指令启停\n"
               "伴随模式：由【伴随运动】指令随轨迹同步回转，速度单位 r/min\n"
               "标 🔒 的参数由控制系统写死，操作员不能修改", C_SUB, 10)
    vm.addWidget(note)

    def on_mode(t):
        cfg["模式"] = t
        sp_acc.setEnabled(t != "关节模式")
        sp_spd.setEnabled(t != "关节模式")
        app.log(f"EJ 使用模式 -> {t}")
    cm.currentTextChanged.connect(on_mode)
    on_mode(cm.currentText())
    vm.addStretch(1)
    tabs.addTab(wm, "模式")

    # 零位角
    wz = QWidget()
    vz = QVBoxLayout(wz)
    hz = QHBoxLayout()
    hz.addWidget(lab("EJ1 当前角度"))
    lb_now = lab(f"{app.ej[0]:.2f}°", C_HI, 13, True)
    hz.addWidget(lb_now)
    hz.addStretch(1)
    vz.addLayout(hz)
    vz.addWidget(btn("将当前角度设为 EJ1 零位",
                     lambda: (setattr(app, "ej", [0.0, app.ej[1]]),
                              lb_now.setText("0.00°"), app._refresh_all(),
                              app.log("EJ1 零位角已设置")), True))
    vz.addWidget(lab("设定零位角后，可用【归零】页对附加轴执行归零动作", C_SUB, 10))
    vz.addStretch(1)
    tabs.addTab(wz, "零位角")

    # 同步
    ws = QWidget()
    vs = QVBoxLayout(ws)
    c1 = QCheckBox("EJ1 参与同步运动组 1")
    c2 = QCheckBox("EJ2 参与同步运动组 2")
    c1.setChecked(cfg["同步1"])
    c2.setChecked(cfg["同步2"])
    c1.toggled.connect(store("同步1"))
    c2.toggled.connect(store("同步2"))
    vs.addWidget(c1)
    vs.addWidget(c2)
    vs.addWidget(lab("同步需附加轴为【关节模式】，保存后重启生效；未授权时不显示该图标", C_SUB, 10))
    vs.addWidget(btn("保存", lambda: app.toast("同步设置已保存（重启生效）"), True), 0,
                 Qt.AlignmentFlag.AlignLeft)
    vs.addStretch(1)
    tabs.addTab(ws, "同步")

    # 归零
    wg = QWidget()
    fg = QFormLayout(wg)
    e1 = QComboBox()
    e1.addItems(["正向", "反向"])
    e1.setCurrentText(cfg["归零方向"])
    e1.currentTextChanged.connect(store("归零方向"))
    e1.setMaximumWidth(200)
    fg.addRow("归零方向", e1)
    for k, hi in (("归零速度", 3000.0), ("回退速度", 3000.0), ("回退角度", 360.0)):
        e = QDoubleSpinBox()
        e.setRange(0, hi)
        e.setDecimals(2)
        e.setValue(cfg[k])
        e.setMaximumWidth(200)
        e.valueChanged.connect(store(k))
        fg.addRow(k + ("(r/min)" if "速度" in k else "(°)"), e)
    fg.addRow(btn("执行附加轴归零",
                  lambda: (setattr(app, "ej", [0.0, app.ej[1]]), app._refresh_all(),
                           app.toast("EJ1 归零完成（快速找零位→慢速回退→逼近零位）")), True))
    tabs.addTab(wg, "归零")
    return tabs


# ==================== PLC ====================
def plc_page(app):
    tabs = QTabWidget()
    w1 = QWidget()
    v1 = QVBoxLayout(w1)
    t = QTextEdit()
    t.setFont(QFont("Consolas", 10))
    t.setPlainText("// 主程序 PLC\n"
                   "LD    X0          // 启动按钮\n"
                   "AND   M0\n"
                   "OUT   Y0          // 允许运行\n"
                   "LD    X1          // 停止\n"
                   "RST   M0\n"
                   "LD    M10         // 激光使能\n"
                   "OUT   Y8\n")
    v1.addWidget(t, 1)
    tabs.addTab(w1, "PLC 编辑")

    w2 = QWidget()
    v2 = QVBoxLayout(w2)
    g = QGridLayout()
    g.setHorizontalSpacing(3)
    for i, (n, val) in enumerate([("M0", 1), ("M1", 0), ("M2", 0), ("M3", 0), ("M4", 0),
                                  ("M10", 1), ("T0", 0), ("T1", 0), ("C0", 0), ("C1", 0),
                                  ("D0", 0), ("D1", 0)]):
        b = QLabel(f"{n}\n{val}")
        b.setFixedSize(62, 42)
        b.setAlignment(Qt.AlignmentFlag.AlignCenter)
        b.setStyleSheet(f"background:{'#12505a' if val else '#1a2833'};"
                        "border:1px solid #2a4356;border-radius:3px;")
        g.addWidget(b, i // 4, i % 4)
    v2.addLayout(g)
    v2.addStretch(1)
    tabs.addTab(w2, "PLC 监控")

    w3 = QWidget()
    v3 = QVBoxLayout(w3)
    v3.addWidget(lab("PLC 运行状态", C_SUB))
    st = lab("● 已停止", C_ERR, 13, True)
    v3.addWidget(st)
    v3.addWidget(btn("运行 PLC", lambda: (st.setText("● 运行中"), st.setStyleSheet(f"color:{C_OK}"),
                                          app.toast("PLC 已运行")), True))
    v3.addWidget(btn("停止 PLC", lambda: (st.setText("● 已停止"), st.setStyleSheet(f"color:{C_ERR}"))))
    v3.addStretch(1)
    tabs.addTab(w3, "PLC 运行")
    return tabs


# ==================== 工艺包 / 功能包（新建表单 + 管理列表）====================
def _vals(eds):
    out = {}
    for k, e in eds.items():
        if isinstance(e, QComboBox):
            out[k] = e.currentText()
        elif isinstance(e, (QSpinBox, QDoubleSpinBox)):
            out[k] = e.value()
        elif isinstance(e, QCheckBox):
            out[k] = e.isChecked()
        else:
            out[k] = e.text()
    return out


def _pid(app, v, default=1):
    """点字段可能是点号或点名"""
    if isinstance(v, int):
        return v if v in app.points else default
    s = str(v or "").strip()
    if s.isdigit() and int(s) in app.points:
        return int(s)
    for pid, pt in app.points.items():
        if pt.name == s:
            return pid
    return default


def _mv(app, v, speed=300):
    return Instr("运动指令", "曲线-速度",
                 {"运动至点": _pid(app, v), "速度": int(speed), "平滑比": 0})


def _do(app, port, lvl):
    return Instr("基础指令", "输出", {"输出端口": str(port), "电平": str(lvl)})


def _wait(ms):
    return Instr("基础指令", "延时", {"时间": int(ms)})


# ---------- 各工艺包 / 功能包：字段表 + 生成规则 ----------
def _g_weld(app, v):
    rows = [
        _do(app, v.get("保护气端口", "Y9"), 1),
        _wait(int(v.get("提前送气(s)", 0.5) * 1000)),
        Instr("工艺指令", "启动焊接",
              {"焊接电流": int(v.get("焊接电流(A)", 180)),
               "焊接电压": float(v.get("焊接电压(V)", 24))}),
        _wait(300),
        _mv(app, 2, v.get("焊接速度(mm/s)", 10)),
        Instr("工艺指令", "停止焊接", {}),
        _wait(int(v.get("滞后送气(s)", 1.0) * 1000)),
        _do(app, v.get("保护气端口", "Y9"), 0),
    ]
    note = f"焊接 {v.get('焊接速度(mm/s)')}mm/s {v.get('焊接电流(A)')}A"
    return rows, note


def _g_spray(app, v):
    rows = [
        _do(app, v.get("油泵输出端口", "Y12"), 1),
        _wait(v.get("开泵延时(ms)", 200)),
        Instr("工艺指令", "启动焊接", {"焊接电流": 0, "焊接电压": 0}),
        _mv(app, 2, v.get("往返速度(mm/s)", 300)),
        _mv(app, 3, v.get("寸动段速度(mm/s)", 120)),
        Instr("工艺指令", "停止焊接", {}),
        _wait(v.get("关泵延时(ms)", 200)),
        _do(app, v.get("油泵输出端口", "Y12"), 0),
    ]
    note = f"喷涂 {v.get('喷涂模式')} 往返{v.get('往返次数')}次"
    return rows, note


def _g_weave(app, v):
    rows = [
        Instr("工艺指令", "启动焊接", {"焊接电流": 180, "焊接电压": 24}),
        Instr("功能指令", "启动摆弧",
              {"摆动方式": v.get("摆动方式", "Z 字"),
               "摆动频率": float(v.get("摆动频率(Hz)", 2.0)),
               "摆动幅度": float(v.get("摆动幅度(mm)", 3.0)),
               "原点摆弧": bool(v.get("原点摆弧"))}),
        _mv(app, 2, 8),
        Instr("功能指令", "停止摆弧", {}),
        Instr("工艺指令", "停止焊接", {}),
    ]
    note = f"{v.get('摆动方式')}摆弧 {v.get('摆动频率(Hz)')}Hz {v.get('摆动幅度(mm)')}mm"
    return rows, note


def _g_sync(app, v):
    rpm = float(v.get("转速(r/min)", 0.5))
    rows = [
        _do(app, "Y9", 1),
        _do(app, "Y14", 1),
        _wait(800),
        _do(app, "Y8", 1),
        Instr("运动指令", "附加轴运动",
              {"附加轴": v.get("协同附加轴", "EJ1"), "动作": "启动",
               "方向": "正向", "速度": rpm}),
        _wait(int(float(v.get("熔覆时长(s)", 60)) * 1000)),
        Instr("运动指令", "附加轴运动",
              {"附加轴": v.get("协同附加轴", "EJ1"), "动作": "停止",
               "方向": "正向", "速度": rpm}),
        _do(app, "Y8", 0),
        _do(app, "Y14", 0),
        _do(app, "Y9", 0),
    ]
    note = f"{v.get('协同附加轴')} 协同 {rpm}r/min × {v.get('熔覆时长(s)')}s"
    return rows, note


def _g_pallet(app, v):
    rows = [_do(app, "Y5", 0)]
    lay = min(6, int(v.get("行数", 3)) * int(v.get("列数", 3)) * int(v.get("层数", 2)))
    for _ in range(max(1, lay)):
        rows += [_mv(app, v.get("抓取点", 1)),
                 _do(app, "Y5", 1), _wait(300),
                 _mv(app, v.get("放置基点", 2)),
                 _do(app, "Y5", 0), _wait(200)]
    note = (f"{v.get('码垛类型')} 行{v.get('行数')}×列{v.get('列数')}×层{v.get('层数')}"
            f"，生成 {max(1, lay)} 个循环")
    return rows, note


def _g_press(app, v):
    rows = [
        Instr("基础指令", "等待",
              {"等待对象": "输入端口", "端口": v.get("开模信号", "X10"),
               "电平": "1", "超时": int(v.get("取件超时(ms)", 5000))}),
        _mv(app, v.get("取料点", 1)),
        _do(app, v.get("允许取件输出", "Y2"), 1),
        _wait(200),
        _mv(app, v.get("放料点", 2)),
        _do(app, v.get("允许取件输出", "Y2"), 0),
        Instr("基础指令", "等待",
              {"等待对象": "输入端口", "端口": v.get("放件确认输入", "X11"),
               "电平": "1", "超时": int(v.get("取件超时(ms)", 5000))}),
    ]
    note = f"{v.get('机台类型')} 冲压 取件→放件→确认"
    return rows, note


def _g_tpu(app, v):
    rows = [
        Instr("基础指令", "等待",
              {"等待对象": "输入端口", "端口": v.get("模具开模输入", "X12"),
               "电平": "1", "超时": 10000}),
        _mv(app, v.get("取件点", 1)),
        _do(app, v.get("夹爪输出", "Y3"), 1),
        _wait(int(v.get("取件延时(ms)", 500))),
        Instr("基础指令", "脉冲输出",
              {"输出端口": v.get("剪浇口输出", "Y4"), "极性": "正极性", "脉冲宽度": 200}),
        _mv(app, 2),
        _do(app, v.get("夹爪输出", "Y3"), 0),
    ]
    note = f"TPU 注塑 取件→剪浇口→放件，循环模数 {v.get('循环模数')}"
    return rows, note


def _g_line(app, v):
    rows = [
        Instr("功能指令", "启动流水线跟踪", {"跟踪编号": 1}),
        _mv(app, 2, v.get("跟踪速度(mm/s)", 200)),
        Instr("功能指令", "停止流水线跟踪", {}),
    ]
    note = (f"{v.get('跟踪方式')} 跟踪 {v.get('跟踪距离(mm)')}mm / "
            f"{v.get('跟踪速度(mm/s)')}mm/s")
    return rows, note


def _g_laser(app, v):
    rows = [
        Instr("功能指令", "传感器寻位",
              {"传感器号": 1, "搜索速度": int(v.get("寻位速度(mm/s)", 20))}),
        Instr("运动指令", "曲线跟踪",
              {"跟踪方式": "激光", "跟踪速度": 20,
               "提前量": abs(float(v.get("跟踪补偿(mm)", 0.0)))}),
        _mv(app, 2, 20),
    ]
    note = f"{v.get('传感器型号')} 寻位 {v.get('寻位方向')}，补偿 {v.get('跟踪补偿(mm)')}mm"
    return rows, note


def _g_collide(app, v):
    lv = {"低": 30, "中": 60, "高": 90}.get(str(v.get("灵敏度", "中")), 60)
    rows = [Instr("功能指令", "碰撞检测", {"动作": "启动", "灵敏度": lv})]
    note = f"碰撞检测 {v.get('碰撞检测')}，灵敏度 {v.get('灵敏度')}（{lv}%），触发 {v.get('触发动作')}"
    return rows, note


PACK_SPECS = {
    "焊接": {
        "name_key": "程序名", "default": "焊接程序", "gen": _g_weld, "kind": "工艺包",
        "note": "按“保护气→启动焊接→直线运动→停止焊接”顺序生成，可再到程序页插入摆弧",
        "items": [
            ("程序名", "text", "焊接程序", None),
            ("焊机型号", "choice", "金锐", ["金锐", "CLOOS", "LBBD-MA-DIG", "LBBD-ME-DIG"]),
            ("焊接电流(A)", "num", 180, (1, 600)),
            ("焊接电压(V)", "fnum", 24.0, (0, 60)),
            ("焊接速度(mm/s)", "num", 10, (1, 2000)),
            ("送丝速度(mm/s)", "num", 60, (0, 500)),
            ("提前送气(s)", "fnum", 0.5, (0, 10)),
            ("滞后送气(s)", "fnum", 1.0, (0, 10)),
            ("保护气端口", "choice", "Y9", [f"Y{i}" for i in range(18)]),
        ],
    },
    "喷涂": {
        "name_key": "工艺包名称", "default": "喷涂程序", "gen": _g_spray, "kind": "工艺包",
        "note": "运动参数 + 控制参数，生成后可到程序页改点",
        "items": [
            ("工艺包名称", "text", "喷涂程序", None),
            ("喷涂模式", "choice", "平面往复",
             ["平面往复", "弧面寸动", "平面寸动", "内壁", "外圆", "异形"]),
            ("坐标系类型", "choice", "基坐标系", ["基坐标系", "用户坐标系"]),
            ("往返次数", "num", 1, (0, 10)),
            ("区间次数", "num", 4, (1, 80)),
            ("往返速度(mm/s)", "num", 300, (1, 2000)),
            ("寸动段速度(mm/s)", "num", 120, (1, 2000)),
            ("平滑度", "num", 0, (0, 100)),
            ("油泵输出端口", "choice", "Y12", [f"Y{i}" for i in range(18)]),
            ("开泵延时(ms)", "num", 200, (0, 5000)),
            ("关泵延时(ms)", "num", 200, (0, 5000)),
            ("喷枪数量", "num", 1, (1, 4)),
            ("喷枪输出端口", "text", "Y13", None),
        ],
    },
    "摆弧": {
        "name_key": "功能包名称", "default": "摆弧1", "gen": _g_weave, "kind": "功能包",
        "note": "单位距离 = 焊接速度 ÷ 摆动频率；原地摆弧由附加轴带工件转、枪原地摆",
        "items": [
            ("功能包名称", "text", "摆弧1", None),
            ("摆动方式", "choice", "Z 字", ["Z 字", "圆弧"]),
            ("摆动频率(Hz)", "fnum", 2.0, (0.1, 20.0)),
            ("摆动幅度(mm)", "fnum", 3.0, (0.1, 50.0)),
            ("左停留时间(ms)", "num", 50, (0, 2000)),
            ("右停留时间(ms)", "num", 50, (0, 2000)),
            ("圆弧摆半径(mm)", "fnum", 2.0, (0.1, 50.0)),
            ("原点摆弧", "bool", False, None),
        ],
    },
    "协同": {
        "name_key": "协同包名称", "default": "协同程序", "gen": _g_sync, "kind": "功能包",
        "note": "需要启动协同包（本模拟器按速度模式直接驱动 EJ1）",
        "items": [
            ("协同包名称", "text", "管件熔覆协同", None),
            ("协同附加轴", "choice", "EJ1", ["EJ1", "EJ2"]),
            ("协同方式", "choice", "工件转动/枪固定",
             ["工件转动/枪固定", "枪随动/工件固定"]),
            ("转速(r/min)", "fnum", 0.5, (0.01, 300)),
            ("熔覆时长(s)", "fnum", 60.0, (0.1, 36000)),
            ("每圈角度(°)", "num", 360, (1, 36000)),
            ("轴向步进(mm/圈)", "fnum", 2.0, (0.0, 100.0)),
            ("协同补偿角(°)", "fnum", 0.0, (-180.0, 180.0)),
        ],
    },
    "码垛": {
        "name_key": "码垛包名称", "default": "码垛1", "gen": _g_pallet, "kind": "工艺包",
        "note": "码垛需先建好抓取点与放置基点（填点号或点名），再按行列层生成搬运循环",
        "items": [
            ("码垛包名称", "text", "码垛1", None),
            ("码垛类型", "choice", "矩阵", ["矩阵", "交错", "圆周"]),
            ("行数", "num", 3, (1, 20)),
            ("列数", "num", 3, (1, 20)),
            ("层数", "num", 2, (1, 20)),
            ("行间距(mm)", "fnum", 300.0, (1, 3000)),
            ("列间距(mm)", "fnum", 300.0, (1, 3000)),
            ("层高(mm)", "fnum", 150.0, (1, 3000)),
            ("抓取点", "text", "1", None),
            ("放置基点", "text", "2", None),
        ],
    },
    "冲压": {
        "name_key": "冲压包名称", "default": "冲压1", "gen": _g_press, "kind": "工艺包",
        "note": "按“等待开模→取件→放件→确认”时序生成冲压程序",
        "items": [
            ("冲压包名称", "text", "冲压1", None),
            ("机台类型", "choice", "中间机", ["首机", "中间机", "末机"]),
            ("取料点", "text", "1", None),
            ("放料点", "text", "2", None),
            ("开模信号", "choice", "X10", [f"X{i}" for i in range(20)]),
            ("允许取件输出", "choice", "Y2", [f"Y{i}" for i in range(18)]),
            ("取件超时(ms)", "num", 5000, (100, 60000)),
            ("放件确认输入", "choice", "X11", [f"X{i}" for i in range(20)]),
        ],
    },
    "TPU注塑": {
        "name_key": "注塑包名称", "default": "TPU1", "gen": _g_tpu, "kind": "工艺包",
        "note": "TPU 注塑按取件—剪浇口—放件顺序生成程序",
        "items": [
            ("注塑包名称", "text", "TPU1", None),
            ("取件点", "text", "1", None),
            ("模具开模输入", "choice", "X12", [f"X{i}" for i in range(20)]),
            ("夹爪输出", "choice", "Y3", [f"Y{i}" for i in range(18)]),
            ("剪浇口输出", "choice", "Y4", [f"Y{i}" for i in range(18)]),
            ("取件延时(ms)", "num", 500, (0, 10000)),
            ("循环模数", "num", 1, (1, 9999)),
        ],
    },
    "流水线跟踪": {
        "name_key": "跟踪包名称", "default": "流水线跟踪1", "gen": _g_line, "kind": "功能包",
        "note": "流水线跟踪需先做编码器标定，程序中用跟踪指令启动/停止",
        "items": [
            ("跟踪包名称", "text", "流水线跟踪1", None),
            ("跟踪方式", "choice", "编码器", ["编码器", "视觉"]),
            ("编码器输入", "choice", "X14", [f"X{i}" for i in range(20)]),
            ("同步启动输出", "choice", "Y5", [f"Y{i}" for i in range(18)]),
            ("跟踪距离(mm)", "fnum", 800.0, (0, 5000)),
            ("跟踪速度(mm/s)", "num", 200, (1, 2000)),
            ("工件间距(mm)", "fnum", 500.0, (1, 5000)),
        ],
    },
    "激光跟踪": {
        "name_key": "跟踪包名称", "default": "激光跟踪1", "gen": _g_laser, "kind": "功能包",
        "note": "激光跟踪用于焊缝寻位与实时纠偏，需与焊接工艺配合",
        "items": [
            ("跟踪包名称", "text", "激光跟踪1", None),
            ("传感器型号", "choice", "LT-1", ["LT-1", "LT-2", "LT-3"]),
            ("寻位方向", "choice", "Z-", ["X+", "X-", "Y+", "Y-", "Z+", "Z-"]),
            ("寻位速度(mm/s)", "num", 20, (1, 200)),
            ("寻位距离(mm)", "fnum", 30.0, (1, 200)),
            ("跟踪补偿(mm)", "fnum", 0.0, (-20.0, 20.0)),
            ("滤波系数", "num", 5, (1, 50)),
        ],
    },
    "碰撞检测": {
        "name_key": "碰撞检测", "default": "碰撞检测1", "gen": _g_collide, "kind": "功能包",
        "note": "碰撞检测触发后按所选动作停机，并在报警区记录",
        "items": [
            ("碰撞检测", "text", "碰撞检测1", None),
            ("检测开关", "choice", "开启", ["开启", "关闭"]),
            ("灵敏度", "choice", "中", ["低", "中", "高"]),
            ("检测轴", "choice", "全部", ["全部", "J1-J3", "J4-J6"]),
            ("触发动作", "choice", "急停", ["急停", "暂停", "仅报警"]),
            ("扭矩阈值(%)", "num", 80, (10, 150)),
            ("报警输出", "choice", "Y6", [f"Y{i}" for i in range(18)]),
        ],
    },
}


def _pack_store(app, kind, name, vals, rows, note, editing=False):
    app.packs.setdefault(kind, {})[name] = {"params": dict(vals), "note": note}
    app.programs[name] = rows
    app.prog_kind[name] = kind       # 该程序属于「摆弧 / 协同 / 焊接 …」模块
    app.cur_prog = name
    app.dirty.discard(name)
    app.log(f"{'修改' if editing else '新建'}{PACK_SPECS[kind]['kind']}【{name}】："
            f"{len(rows)} 条指令 · {note}")
    app.toast(f"{'已保存' if editing else '已生成'}{PACK_SPECS[kind]['kind']}【{name}】，"
              f"共 {len(rows)} 条指令", 2600)
    if hasattr(app, "refresh_prog_rows"):
        app.refresh_prog_rows()


def pack_form(app, kind, editing=None):
    sp = PACK_SPECS[kind]
    preset = None
    if editing:
        preset = dict(app.packs.get(kind, {}).get(editing, {}).get("params", {}))

    def do_save(eds):
        vals = _vals(eds)
        name = editing or (str(vals.get(sp["name_key"], "") or "").strip() or sp["default"])
        if not editing and name in app.programs:
            app.toast(f"程序名称【{name}】已存在，请换个名称")
            return
        try:
            rows, note = sp["gen"](app, vals)
        except Exception as exc:
            app.toast(f"生成失败：{exc}")
            return
        _pack_store(app, kind, name, vals, rows, note, editing=bool(editing))
        app.cur_tab = "管理"
        app._reopen_pack(kind)

    inner = fmt_page(sp["items"], do_save,
                     "保存" if editing else "生成程序",
                     note=sp["note"], cols=2, preset=preset,
                     on_cancel=(lambda: app._reopen_pack(kind)) if editing else None)
    w = QWidget()
    v = QVBoxLayout(w)
    v.setContentsMargins(0, 0, 0, 0)
    v.setSpacing(6)
    head = f"{sp['kind']} · {kind}" + (f"（修改：{editing}）" if editing else "（新建）")
    v.addWidget(lab(head, C_HI, 12, True))
    v.addWidget(inner, 1)
    return w


def pack_manage(app, kind):
    sp = PACK_SPECS[kind]
    w = QWidget()
    v = QVBoxLayout(w)
    v.setContentsMargins(0, 0, 0, 0)
    v.setSpacing(4)
    cap = lab(f"{kind}列表（{sp['kind']}）", C_SUB, 11)
    cap.setAlignment(Qt.AlignmentFlag.AlignCenter)
    v.addWidget(cap)
    t = tbl(["序号", "名称", "指令数", "状态"], [50, 250, 90], stretch_last=True)
    t.verticalHeader().setDefaultSectionSize(22)
    v.addWidget(t, 1)

    def names():
        return sorted(app.packs.get(kind, {}))

    def fill():
        r0 = t.currentRow()
        t.blockSignals(True)
        t.setRowCount(0)
        for i, nm in enumerate(names()):
            rows = app.programs.get(nm, [])
            dirty = app.prog_dirty(nm)
            t.insertRow(i)
            for c, val in enumerate([str(i + 1), nm, str(len(rows)),
                                     "需校验" if dirty else "正常"]):
                it = QTableWidgetItem(val)
                it.setFlags(it.flags() & ~Qt.ItemFlag.ItemIsEditable)
                it.setToolTip(val)
                if c == 3:
                    it.setForeground(QColor(C_WARN if dirty else C_OK))
                t.setItem(i, c, it)
        t.blockSignals(False)
        if t.rowCount():
            t.selectRow(min(max(r0, 0), t.rowCount() - 1))

    def cur():
        r = t.currentRow()
        return None if r < 0 else t.item(r, 1).text()

    def detail():
        nm = cur()
        if nm is None:
            return app.toast("请先选择一个" + sp["kind"])
        app.pack_edit = (kind, nm)
        app.open_module(kind)

    def save_as():
        nm = cur()
        if nm is None:
            return app.toast("请先选择一个" + sp["kind"])
        text, ok = QInputDialog.getText(app, "另存为", "新名称：",
                                        QLineEdit.EchoMode.Normal, f"{nm}_副本")
        if not ok:
            return
        newnm = (text or "").strip()
        if not newnm:
            return app.toast("名称不能为空")
        if newnm in app.programs:
            return app.toast(f"程序名称【{newnm}】已存在，请换个名称")
        rows = []
        for ins in app.programs.get(nm, []):
            ni = Instr(ins.cat, ins.kind, dict(ins.p))
            ni.remark = getattr(ins, "remark", "")
            rows.append(ni)
        old = app.packs.get(kind, {}).get(nm, {})
        app.packs.setdefault(kind, {})[newnm] = {
            "params": dict(old.get("params", {})), "note": old.get("note", "")}
        if sp["name_key"] in app.packs[kind][newnm]["params"]:
            app.packs[kind][newnm]["params"][sp["name_key"]] = newnm
        app.programs[newnm] = rows
        app.log(f"{sp['kind']}【{nm}】另存为【{newnm}】，{len(rows)} 条指令")
        fill()

    def dele():
        nm = cur()
        if nm is None:
            return
        if QMessageBox.question(app, "删除", f"确认删除【{nm}】及其程序？") \
                != QMessageBox.StandardButton.Yes:
            return
        app.packs.get(kind, {}).pop(nm, None)
        app.programs.pop(nm, None)
        app.dirty.discard(nm)
        app.log(f"删除{sp['kind']}【{nm}】")
        fill()

    def check():
        nm = cur()
        if nm is None:
            return app.toast("请先选择一个" + sp["kind"])
        app.check_prog(nm)
        app.toast(f"【{nm}】校验完成")
        fill()

    t.doubleClicked.connect(lambda *_: detail())
    h = QHBoxLayout()
    for txt, fn, pr in (("校验", check, False), ("另存为", save_as, False),
                        ("详情", detail, True), ("删除", dele, False)):
        h.addWidget(btn(txt, fn, pr, 108))
    h.addStretch(1)
    v.addLayout(h)
    fill()
    return w


def pack_page(app, kind):
    ed = getattr(app, "pack_edit", None)
    if ed and ed[0] == kind:
        app.pack_edit = None
        app._page_back = lambda: app._reopen_pack(kind)
        return pack_form(app, kind, editing=ed[1])
    if getattr(app, "cur_tab", "新建") == "管理":
        app._page_back = None
        return pack_manage(app, kind)
    app._page_back = None
    return pack_form(app, kind)


def weld_page(app):
    return pack_page(app, "焊接")


def spray_page(app):
    return pack_page(app, "喷涂")


def weave_page(app):
    return pack_page(app, "摆弧")


def sync_page(app):
    return pack_page(app, "协同")


def pallet_page(app):
    return pack_page(app, "码垛")


def press_page(app):
    return pack_page(app, "冲压")


def tpu_page(app):
    return pack_page(app, "TPU注塑")


def line_page(app):
    return pack_page(app, "流水线跟踪")


def laser_track_page(app):
    return pack_page(app, "激光跟踪")


def collide_page(app):
    return pack_page(app, "碰撞检测")


def zone_page(app, kind="安全区"):
    w = QWidget()
    v = QVBoxLayout(w)
    v.setContentsMargins(0, 0, 0, 0)
    t = tbl(["名称", "Xmin", "Xmax", "Ymin", "Ymax", "Zmin", "Zmax", "启用"],
            [60, 55, 55, 55, 55, 55, 55, 44])
    zones = app.__dict__.setdefault("zones", {})
    zones.setdefault(kind, [["区域1", -1000, 2000, -1000, 1000, 0, 1500, "是"]])

    def fill():
        t.setRowCount(0)
        for r, z in enumerate(zones[kind]):
            t.insertRow(r)
            for c, val in enumerate(z):
                t.setItem(r, c, QTableWidgetItem(str(val)))
    fill()
    v.addWidget(t, 1)

    def add():
        zones[kind].append([f"区域{len(zones[kind]) + 1}", -1000, 2000, -1000, 1000, 0, 1500, "是"])
        fill()

    def dele():
        r = t.currentRow()
        if r >= 0:
            zones[kind].pop(r)
            fill()

    h = QHBoxLayout()
    h.addWidget(btn("添加区域", add, True))
    h.addWidget(btn("删除", dele))
    h.addStretch(1)
    v.addLayout(h)
    v.addWidget(lab("安全区：进入即停机；干涉区：几台机器人共用区域，互锁防撞", C_SUB, 10))
    return w


def sensor_page(app):
    w = QWidget()
    v = QVBoxLayout(w)
    t = tbl(["ID", "名称", "X", "Y", "Z", "A", "B", "C"], [34, 100, 56, 56, 56, 48, 48, 48])
    for r, row in enumerate([["0", "s0_视觉", 0, 0, 0, 0, 0, 0]]):
        t.insertRow(r)
        for c, val in enumerate(row):
            t.setItem(r, c, QTableWidgetItem(str(val)))
    v.addWidget(t, 1)
    v.addWidget(btn("用当前位姿新建传感器坐标系",
                    lambda: app.toast("已记录当前 TCP 作为传感器坐标系原点"), True), 0,
                Qt.AlignmentFlag.AlignLeft)
    return w


def tip_page(app):
    return fmt_page([
        ("端头编号", "text", "T1", None),
        ("端头类型", "choice", "激光熔覆头", ["激光熔覆头", "焊枪", "喷枪", "吸盘", "夹爪"]),
        ("端头长度(mm)", "fnum", 180.0, (0.0, 1000.0)),
        ("端头直径(mm)", "fnum", 40.0, (0.0, 500.0)),
        ("对应工具坐标系", "text", "t1", None),
        ("TCP 偏移 X/Y/Z", "text", "0/0/180", None),
    ], None, note="指示端头用于在三维视图中显示末端工具外形与 TCP 方向", cols=2)


def booking_page(app):
    w = QWidget()
    v = QVBoxLayout(w)
    t = tbl(["序号", "预约程序", "触发输入", "延时(ms)", "状态"], [40, 160, 90, 80, 70])
    for r, row in enumerate([["1", app.cur_prog or "—", "X0", "0", "未预约"]]):
        t.insertRow(r)
        for c, val in enumerate(row):
            t.setItem(r, c, QTableWidgetItem(str(val)))
    v.addWidget(t, 1)
    h = QHBoxLayout()
    h.addWidget(btn("添加预约", lambda: app.toast("已添加程序预约"), True))
    h.addWidget(btn("启用/取消", lambda: app.toast("已切换预约状态")))
    h.addStretch(1)
    v.addLayout(h)
    v.addWidget(lab("预约后，外部输入信号到来时自动调用指定程序", C_SUB, 10))
    return w


# ==================== 系统：切换用户 / 备份 / 授权 / 休眠 / 自定义按键 ====================
USERS = [("管理员", "admin", "全部功能：编程、参数、系统设置"),
         ("操作员", "operator", "编程、运行、示教、参数查看"),
         ("浏览员", "guest", "只能浏览程序与状态")]


def user_switch_page(app):
    w = QWidget()
    v = QVBoxLayout(w)
    t = tbl(["用户类型", "用户名", "权限", "当前"], [90, 110, 250, 60], stretch_last=False)
    t.setSelectionMode(QTableWidget.SelectionMode.SingleSelection)

    def fill():
        t.setRowCount(0)
        for i, (ty, un, pr) in enumerate(USERS):
            t.insertRow(i)
            for c, val in enumerate((ty, un, pr, "●" if un == app.user_name else "")):
                t.setItem(i, c, QTableWidgetItem(str(val)))
    app.user_name = "admin"
    fill()
    v.addWidget(t, 1)

    def login():
        r = t.currentRow()
        if r < 0:
            app.toast("请先选择用户")
            return
        ty, un, pr = USERS[r]
        app.user_name = un
        app.user = ty
        if hasattr(app, "s_user"):
            app.s_user.setText(f"用户 {ty}")
        app.log(f"用户登录：{un}（{ty}）")
        app.toast(f"已切换到 {ty} / {un}")
        fill()

    def logout():
        app.user_name = "-"
        app.user = "未登录"
        if hasattr(app, "s_user"):
            app.s_user.setText("用户 未登录")
        app.log("用户注销")
        app.toast("已注销，功能受限")
        fill()

    h = QHBoxLayout()
    h.addWidget(btn("登录", login, True))
    h.addWidget(btn("注销", logout))
    h.addStretch(1)
    v.addLayout(h)
    v.addWidget(lab("说明：不同用户的可操作范围不同，管理员可在【用户管理】里改密码与权限",
                    C_SUB, 10))
    return w


def backup_page(app):
    import json
    import os
    import time
    w = QWidget()
    v = QVBoxLayout(w)
    bkdir = r"D:\激光熔覆\pendant\backup"
    t = tbl(["备份文件", "时间", "点数", "程序数", "大小"], [230, 130, 60, 70, 70],
            stretch_last=False)
    st = lab("", C_SUB, 10)
    v.addWidget(lab(f"备份目录：{bkdir}", C_SUB, 10))

    def refresh():
        t.setRowCount(0)
        if not os.path.isdir(bkdir):
            st.setText("暂无备份")
            return
        files = sorted(os.listdir(bkdir), reverse=True)
        for i, fn in enumerate(files):
            if not fn.endswith(".json"):
                continue
            fp = os.path.join(bkdir, fn)
            try:
                with open(fp, "r", encoding="utf-8") as f:
                    d = json.load(f)
            except Exception:
                d = {}
            t.insertRow(t.rowCount())
            r = t.rowCount() - 1
            for c, val in enumerate((fn, d.get("time", "-"),
                                     len(d.get("points", {})),
                                     len(d.get("programs", {})),
                                     f"{os.path.getsize(fp) / 1024:.1f} KB")):
                t.setItem(r, c, QTableWidgetItem(str(val)))
        st.setText(f"共 {t.rowCount()} 个备份")

    def do_backup():
        os.makedirs(bkdir, exist_ok=True)
        data = {"time": time.strftime("%Y-%m-%d %H:%M:%S"),
                "points": {str(k): {"name": p.name, "q": p.q, "tool": p.tool}
                           for k, p in app.points.items()},
                "programs": {n: [{"cat": i.cat, "kind": i.kind, "p": i.p}
                                 for i in lst] for n, lst in app.programs.items()}}
        fn = time.strftime("bak_%Y%m%d_%H%M%S.json")
        with open(os.path.join(bkdir, fn), "w", encoding="utf-8") as f:
            json.dump(data, f, ensure_ascii=False, indent=1)
        app.log(f"数据备份：{fn}")
        app.toast(f"已备份到 {fn}")
        refresh()

    def do_restore():
        r = t.currentRow()
        if r < 0:
            app.toast("请选择要恢复的备份")
            return
        fn = t.item(r, 0).text()
        with open(os.path.join(bkdir, fn), "r", encoding="utf-8") as f:
            d = json.load(f)
        app.points.clear()
        for k, pd in d.get("points", {}).items():
            app.points[int(k)] = Point(int(k), pd["name"], pd["q"], pd.get("tool", 0))
        app.programs.clear()
        for n, lst in d.get("programs", {}).items():
            app.programs[n] = [Instr(i["cat"], i["kind"], i.get("p")) for i in lst]
        app.log(f"数据恢复：{fn}")
        app.toast(f"已从 {fn} 恢复")
        app._refresh_all()

    refresh()
    v.addWidget(t, 1)
    h = QHBoxLayout()
    h.addWidget(btn("立即备份", do_backup, True))
    h.addWidget(btn("恢复选中", do_restore))
    h.addWidget(btn("刷新", refresh))
    h.addStretch(1)
    v.addLayout(h)
    v.addWidget(st)
    v.addWidget(lab("备份内容：全部点位、程序、指令参数；可用于换机或升级前存档", C_SUB, 10))
    return w


def license_page(app):
    w = QWidget()
    v = QVBoxLayout(w)
    pkgs = ["基础控制（6 轴）", "激光熔覆工艺包", "焊接工艺包", "喷涂工艺包",
            "摆弧工艺包", "协同（多轴联动）", "码垛", "流水线/激光跟踪", "附加轴 EJ1/EJ2"]
    t = tbl(["功能包", "授权状态", "到期日"], [230, 120, 120], stretch_last=False)
    auth = getattr(app, "auth", None)
    if auth is None:
        auth = {p: ("已授权" if i < 4 else "未授权", "永久" if i < 4 else "-")
                for i, p in enumerate(pkgs)}
        app.auth = auth

    def fill():
        t.setRowCount(0)
        for p in pkgs:
            r = t.rowCount()
            t.insertRow(r)
            stt, due = auth[p]
            t.setItem(r, 0, QTableWidgetItem(p))
            it = QTableWidgetItem(stt)
            it.setForeground(QColor("#4fbf6a") if stt == "已授权" else QColor("#e8a33d"))
            t.setItem(r, 1, it)
            t.setItem(r, 2, QTableWidgetItem(due))
    fill()
    v.addWidget(t, 1)

    h = QHBoxLayout()
    code = QLineEdit()
    code.setPlaceholderText("输入 20 位授权码，如 XXXX-XXXX-XXXX-XXXX-XXXX")
    h.addWidget(code, 1)

    def apply_code():
        r = t.currentRow()
        if r < 0:
            app.toast("请选择要授权的功能包")
            return
        s = code.text().replace("-", "").strip()
        if len(s) != 20:
            app.toast("授权码格式不对（应为 20 位）")
            return
        p = pkgs[r]
        auth[p] = ("已授权", "永久" if s[:4].upper() != "TRIAL" else "30 天")
        app.log(f"功能包授权：{p}")
        app.toast(f"{p} 已授权")
        fill()
    h.addWidget(btn("授权", apply_code, True))
    v.addLayout(h)
    v.addWidget(lab("提示：授权与控制器序列号绑定，更换主板需重新申请", C_SUB, 10))
    return w


def sleep_page(app):
    w = QWidget()
    v = QVBoxLayout(w)
    f = QFormLayout()
    sp = QSpinBox()
    sp.setRange(0, 120)
    sp.setValue(getattr(app, "sleep_min", 10))
    sp.setSuffix(" 分钟（0 = 不自动休眠）")
    sp.valueChanged.connect(lambda x: setattr(app, "sleep_min", x))
    f.addRow("自动休眠时间", sp)
    cb = QCheckBox("示教器闲置时自动熄屏（伺服保持上电）")
    cb.setChecked(True)
    cb.toggled.connect(lambda x: setattr(app, "sleep_auto", x))
    f.addRow("", cb)
    v.addLayout(f)
    h = QHBoxLayout()
    h.addWidget(btn("立即休眠", lambda: app.do_sleep(), True))
    h.addStretch(1)
    v.addLayout(h)
    v.addWidget(lab("休眠后屏幕熄灭，按任意键或点击屏幕唤醒；休眠不影响正在运行的程序",
                    C_SUB, 10))
    v.addStretch(1)
    return w


FKEY_ACTS = ["无", "I/O 监视", "菜单", "切换坐标系", "扩展轴示教", "启动程序", "暂停程序",
             "停止程序", "关光关粉关气", "打开附加轴页"]


def fkey_page(app):
    w = QWidget()
    v = QVBoxLayout(w)
    if not isinstance(getattr(app, "fkeys", None), dict):
        app.fkeys = {i: "无" for i in range(6)}
    f = QFormLayout()
    combos = []
    for i in range(6):
        cb = QComboBox()
        cb.addItems(FKEY_ACTS)
        cb.setCurrentText(app.fkeys.get(i, "无"))
        f.addRow(f"F{i + 1}", cb)
        combos.append(cb)
    v.addLayout(f)

    def save():
        for i, cb in enumerate(combos):
            app.fkeys[i] = cb.currentText()
        app.log("自定义按键已保存：" + "，".join(
            f"F{i + 1}={app.fkeys[i]}" for i in range(6)))
        app.toast("自定义按键已保存")
    v.addWidget(btn("保存", save, True), 0, Qt.AlignmentFlag.AlignLeft)
    v.addWidget(lab("底部 F1–F6 为自定义功能键，可绑定常用操作；默认均为【无】",
                    C_SUB, 10))
    v.addStretch(1)
    return w


# ==================== 配置 / 系统 ====================
def config_page(app, kind="开关选项"):
    w = QWidget()
    v = QVBoxLayout(w)
    v.setContentsMargins(0, 0, 0, 0)
    if kind == "开关选项":
        c1 = QCheckBox("开启【步退】功能（每次登录后需手动开启）")
        c1.setChecked(app.stepback_en)
        c1.toggled.connect(lambda x: setattr(app, "stepback_en", x))
        c2 = QCheckBox("显示【精确到位】按钮")
        c2.setChecked(True)
        c3 = QCheckBox("手动模式显示运动监测浮动框")
        c3.setChecked(True)
        c4 = QCheckBox("扩展轴示教（J1/J2 键控制 EJ1/EJ2）")
        c4.setChecked(app.ext)
        c4.toggled.connect(app.set_ext)
        c5 = QCheckBox("按键蜂鸣提示")
        c5.setChecked(True)
        c6 = QCheckBox("上电自动登录管理员")
        c7 = QCheckBox("启用脚踏开关（X19 双手/脚踏模式）")
        c8 = QCheckBox("远程模式允许外部启动程序")
        for c in (c1, c2, c3, c4, c5, c6, c7, c8):
            v.addWidget(c)
        f = QFormLayout()
        cb = QComboBox()
        cb.addItems(["手动模式", "自动模式"])
        f.addRow("上电默认模式", cb)
        cb2 = QComboBox()
        cb2.addItems(["低速 10%", "中速 50%", "高速 100%"])
        f.addRow("上电默认速度", cb2)
        v.addLayout(f)
    elif kind == "急停":
        f = QFormLayout()
        p = QComboBox()
        p.addItems(["X17（本体急停按钮）", "X18（示教器急停）", "外部安全回路"])
        f.addRow("急停输入端口", p)
        m = QComboBox()
        m.addItems(["常闭（NC，断线即急停）", "常开（NO）"])
        f.addRow("输入逻辑", m)
        a = QSpinBox()
        a.setRange(1, 9999)
        a.setValue(1001)
        f.addRow("报警号", a)
        v.addLayout(f)
        for t in ("急停时立即关断伺服使能（断使能）", "急停时自动关激光 / 关粉 / 关气",
                  "急停复位后必须重新回零才能自动运行", "急停恢复需按【运行】确认一次"):
            v.addWidget(QCheckBox(t))
        v.addWidget(lab("注：急停为最高优先级，程序运行中触发会立即停机并记录操作历史", C_SUB, 10))
    elif kind == "刹车异常":
        f = QFormLayout()
        p = QComboBox()
        p.addItems(["X16（抱闸反馈公共端）", "X15", "不使用"])
        f.addRow("抱闸反馈端口", p)
        sp = QSpinBox()
        sp.setRange(0, 5000)
        sp.setValue(300)
        sp.setSuffix(" ms")
        f.addRow("检测延时", sp)
        a = QSpinBox()
        a.setRange(1, 9999)
        a.setValue(1205)
        f.addRow("报警号", a)
        v.addLayout(f)
        for t in ("上电时检测各轴抱闸是否释放", "运动前后检测抱闸状态",
                  "检测到异常时禁止伺服上电", "检测到异常时立即停机并抱闸"):
            v.addWidget(QCheckBox(t))
    elif kind == "校准周期":
        t = tbl(["轴", "上次校准", "周期(天)", "剩余天数", "状态"],
                [70, 110, 90, 90, 90], stretch_last=False)
        rows = [("J1", "2026-06-12", 180, 3, "即将到期"), ("J2", "2026-07-02", 180, 23, "正常"),
                ("J3", "2026-07-02", 180, 23, "正常"), ("J4", "2026-08-19", 180, 71, "正常"),
                ("J5", "2026-08-19", 180, 71, "正常"), ("J6", "2026-08-19", 180, 71, "正常"),
                ("EJ1", "2026-05-30", 365, 170, "正常")]
        for r, row in enumerate(rows):
            t.insertRow(r)
            for c, val in enumerate(row):
                it = QTableWidgetItem(str(val))
                if c == 4:
                    it.setForeground(QColor(C_WARN if val != "正常" else C_OK))
                t.setItem(r, c, it)
        v.addWidget(t, 1)
        h = QHBoxLayout()
        h.addWidget(lab("统一周期(天)"))
        sp = QSpinBox()
        sp.setRange(1, 3650)
        sp.setValue(180)
        h.addWidget(sp)
        h.addWidget(btn("应用到全部轴", lambda: app.toast("已更新校准周期"), True))
        h.addStretch(1)
        v.addLayout(h)
        v.addWidget(lab("到期前 7 天在状态栏提示，超期后禁止自动运行", C_SUB, 10))
    elif kind == "网络":
        f = QFormLayout()
        for k, val in (("IP 地址", "192.168.1.10"), ("子网掩码", "255.255.255.0"),
                       ("网关", "192.168.1.1"), ("DNS", "192.168.1.1"),
                       ("ModBus TCP 端口", "502"), ("MAC 地址", "00:1A:2B:3C:4D:5E")):
            f.addRow(k, QLineEdit(val))
        v.addLayout(f)
        cb = QCheckBox("DHCP 自动获取")
        v.addWidget(cb)
        v.addWidget(btn("应用网络设置", lambda: (app.toast("网络参数已保存，需重新上电"),
                                              app.log("网络参数已修改")), True), 0,
                    Qt.AlignmentFlag.AlignLeft)
        v.addWidget(lab("示教器与控制柜通过以太网通信，默认 192.168.1.x 网段", C_SUB, 10))
    elif kind in ("ModBus", "ProfiBus", "CanBus", "Ethercat"):
        f = QFormLayout()
        role = QComboBox()
        role.addItems(["主站（Master）", "从站（Slave）"])
        f.addRow("工作方式", role)
        f.addRow("站号", QSpinBox())
        br = QComboBox()
        br.addItems(["9600", "19200", "38400", "57600", "115200", "1 Mbps", "10 Mbps"])
        br.setCurrentText("115200")
        f.addRow("波特率", br)
        f.addRow("数据位/校验/停止位", QLineEdit("8/N/1"))
        f.addRow("输入寄存器起始地址", QLineEdit("0"))
        f.addRow("输出寄存器起始地址", QLineEdit("100"))
        f.addRow("心跳/看门狗(ms)", QSpinBox())
        v.addLayout(f)
        cb = QCheckBox(f"启用 {kind} 通信")
        v.addWidget(cb)
        v.addWidget(btn("保存并重启总线", lambda: (app.toast(f"{kind} 参数已保存"),
                                                app.log(f"{kind} 参数修改，总线重启")), True), 0,
                    Qt.AlignmentFlag.AlignLeft)
        v.addWidget(lab(f"{kind} 用于与激光器 / 送粉器 / 变位机等外设通信，修改后需重新上电",
                        C_SUB, 10))
    elif kind == "自定义报警":
        t = tbl(["报警号", "报警文本", "等级", "关联端口"], [80, 250, 90, 110],
                stretch_last=False)
        rows = [("2001", "激光器未就绪", "严重", "X2"), ("2002", "送粉器缺粉", "警告", "X3"),
                ("2003", "保护气压力低", "警告", "X4"), ("2004", "水温过高", "严重", "X5")]
        for r, row in enumerate(rows):
            t.insertRow(r)
            for c, val in enumerate(row):
                t.setItem(r, c, QTableWidgetItem(val))
        v.addWidget(t, 1)
        h = QHBoxLayout()
        h.addWidget(btn("新增报警", lambda: app.toast("已新增一条自定义报警，请填写报警号与文本"), True))
        h.addWidget(btn("删除选中", lambda: app.toast("已删除选中报警")))
        h.addWidget(btn("保存", lambda: app.toast("自定义报警已保存")))
        h.addStretch(1)
        v.addLayout(h)
        v.addWidget(lab("自定义报警由输入端口触发，可在程序里用报警号做条件判断", C_SUB, 10))
    else:
        v.addWidget(lab(f"{kind} 参数", C_SUB, 11))
        v.addWidget(QCheckBox("启用"))
        v.addWidget(QLineEdit("参数值"))
    v.addStretch(1)
    return w


def sys_page(app):
    tabs = QTabWidget()
    w1 = QWidget()
    v1 = QVBoxLayout(w1)
    t = tbl(["用户类型", "用户名", "密码", "权限"], [80, 100, 90, 190], stretch_last=True)
    rows = [("管理员", "admin", "******", "全部功能"),
            ("操作员", "operator", "******", "编程/运行/参数"),
            ("浏览员", "-", "-", "仅浏览")]
    for r, row in enumerate(rows):
        t.insertRow(r)
        for c, val in enumerate(row):
            t.setItem(r, c, QTableWidgetItem(val))
    v1.addWidget(t, 1)
    cb = QCheckBox("自动登录（管理员）")
    v1.addWidget(cb)
    v1.addWidget(btn("保存", lambda: app.toast("用户设置已保存"), True), 0,
                 Qt.AlignmentFlag.AlignLeft)
    tabs.addTab(w1, "用户管理")

    w2 = QWidget()
    v2 = QVBoxLayout(w2)
    lst = QListWidget()
    for line in app.oplog:
        lst.addItem(line)
    v2.addWidget(lst)
    tabs.addTab(w2, "操作历史")

    w3 = QWidget()
    v3 = QVBoxLayout(w3)
    f = QFormLayout()
    for k, val in (("控制器程序", "robcon  V4.09.07"), ("示教器程序", "robteach  V2.37.12"),
                   ("机器人型号", "LT1850-D-6（尔必地）"), ("系统版本", "Betrun 2.0 V2.2022.08"),
                   ("附加轴", "EJ1（J7 脉冲驱动）")):
        f.addRow(lab(k, C_SUB), lab(val))
    v3.addLayout(f)
    v3.addStretch(1)
    tabs.addTab(w3, "版本信息")

    w4 = QWidget()
    v4 = QVBoxLayout(w4)
    v4.addWidget(QCheckBox("简体中文"))
    v4.addWidget(QCheckBox("English"))
    v4.addWidget(lab("切换语言后界面需重启生效", C_SUB, 10))
    v4.addStretch(1)
    tabs.addTab(w4, "语言")
    return tabs


def joint_angle_page(app):
    """查询当前关节角（工具菜单第一项）"""
    w = QWidget()
    v = QVBoxLayout(w)
    v.setSpacing(4)
    t = tbl(["轴", "名称", "当前角度 (°)", "限位 (°)"],
            [70, 150, 120, 150], stretch_last=True)
    names = ["J1", "J2", "J3", "J4", "J5", "J6", "EJ1"]
    lims = ["±165", "+88 / −60", "+60 / −88", "±175", "+30 / −215", "±360", "不限"]
    for i, n in enumerate(names):
        t.insertRow(i)
        t.setItem(i, 0, QTableWidgetItem(n))
        t.setItem(i, 1, QTableWidgetItem({"J1": "底座回转", "J2": "大臂", "J3": "小臂",
                                          "J4": "腕部回转", "J5": "腕部摆动",
                                          "J6": "法兰回转", "EJ1": "附加轴（同轴回转）"}[n]))
        t.setItem(i, 2, QTableWidgetItem(""))
        t.setItem(i, 3, QTableWidgetItem(lims[i] + "  🔒"))
    v.addWidget(t, 1)

    cart = QLabel()
    cart.setStyleSheet(f"color:{C_SUB};")
    v.addWidget(cart)

    def refresh():
        for i in range(6):
            t.setItem(i, 2, QTableWidgetItem(f"{app.q[i]:+9.2f}"))
        t.setItem(6, 2, QTableWidgetItem(f"{app.ej[0]:+9.2f}"))
        p = app._pose_line() if hasattr(app, "_pose_line") else ""
        cart.setText(f"TCP（基坐标）：{p}")
    b = QHBoxLayout()
    b.addWidget(btn("刷新", refresh, True, 70))
    b.addWidget(btn("运行至零点", app.run_to_zero, False, 96))
    b.addStretch(1)
    v.addLayout(b)
    refresh()
    return w


def welder_debug_page(app):
    """焊机调试"""
    w = QWidget()
    v = QVBoxLayout(w)
    v.setSpacing(5)
    f = QFormLayout()
    sp_i = QSpinBox()
    sp_i.setRange(1, 600)
    sp_i.setValue(180)
    sp_v = QDoubleSpinBox()
    sp_v.setRange(0, 60)
    sp_v.setValue(24.0)
    sp_w = QSpinBox()
    sp_w.setRange(0, 200)
    sp_w.setValue(60)
    f.addRow(lab("焊接电流 (A)", C_SUB), sp_i)
    f.addRow(lab("焊接电压 (V)", C_SUB), sp_v)
    f.addRow(lab("送丝速度 (cm/min)", C_SUB), sp_w)
    v.addLayout(f)

    st = QLabel("焊机状态：待机")
    st.setStyleSheet(f"color:{C_SUB};")
    v.addWidget(st)

    def test():
        app.io_y[8] = 1
        st.setText(f"试焊中：{sp_i.value()}A / {sp_v.value()}V")
        app.log(f"焊机调试：{sp_i.value()}A / {sp_v.value()}V")
        app._refresh_all()

    def stop():
        app.io_y[8] = 0
        st.setText("焊机状态：待机")
        app._refresh_all()

    b = QHBoxLayout()
    b.addWidget(btn("试焊", test, True, 70))
    b.addWidget(btn("停止", stop, False, 70))
    b.addWidget(btn("写入焊机", lambda: app.toast("参数已写入焊机"), False, 96))
    b.addStretch(1)
    v.addLayout(b)
    v.addStretch(1)
    return w


def collide_switch_page(app):
    """启动碰撞检测（工具菜单）"""
    w = QWidget()
    v = QVBoxLayout(w)
    v.setSpacing(5)
    cb = QCheckBox("启用碰撞检测（工具/工件接触即急停）")
    cb.setChecked(True)
    v.addWidget(cb)
    sl = QSlider(Qt.Orientation.Horizontal)
    sl.setRange(1, 100)
    sl.setValue(50)
    v.addWidget(lab("灵敏度", C_SUB, 11))
    v.addWidget(sl)
    st = QLabel()
    st.setStyleSheet(f"color:{C_OK};font-size:11px;")
    v.addWidget(st)

    def upd():
        on = cb.isChecked()
        st.setText(f"碰撞检测：{'已启用' if on else '已关闭'}　灵敏度 {sl.value()}%　"
                   f"（枪头与工件间隙 {app.viewer.gap_text if hasattr(app.viewer, 'gap_text') else '—'}）")
        st.setStyleSheet(f"color:{C_OK if on else C_ERR};font-size:11px;")
        app.collide_on = on
        app.collide_sens = sl.value()
    cb.stateChanged.connect(lambda *_: upd())
    sl.valueChanged.connect(lambda *_: upd())
    v.addWidget(btn("应用", upd, True, 70), 0, Qt.AlignmentFlag.AlignLeft)
    v.addStretch(1)
    upd()
    return w


def gv_page(app):
    """全局变量（右下角菜单/编程界面菜单）：照实拍 起始序号 + 个数 + 双列变量表"""
    w = QWidget()
    v = QVBoxLayout(w)
    v.setContentsMargins(0, 0, 0, 0)
    v.setSpacing(4)

    st = {"start": 0, "count": 250}

    t = tbl(["序号", "值", "备注", "序号", "值", "备注"],
            [52, 88, 168, 52, 88, 168], stretch_last=True)
    t.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
    t.verticalHeader().setDefaultSectionSize(24)
    t.verticalHeader().setVisible(False)
    t.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
    v.addWidget(t, 1)
    val_boxes = {}                 # GV 号 -> 值输入框
    sys_boxes = {}                 # GV 号 -> 系统实时值（只读，随关节/附加轴变）
    note_items = {}                # GV 号 -> 备注单元格
    mean_lbls = {}                 # GV 号 -> 数据含义（勾「详情」才显示）
    det = {"detail": True}         # 详情：显示备注列（取消只留 序号 / 值）

    # ---------- 第一行：起始序号 / 个数 / 刷新 / 自动刷新 / 详情 ----------
    r1 = QHBoxLayout()
    r1.setSpacing(6)
    sp_start = QSpinBox()
    sp_start.setRange(0, 999)
    sp_start.setFixedWidth(84)
    sp_cnt = QSpinBox()
    sp_cnt.setRange(2, 1000)
    sp_cnt.setSingleStep(2)
    sp_cnt.setValue(st["count"])
    sp_cnt.setFixedWidth(84)
    b_refresh = btn("刷新", lambda: None, True, 66)
    cb_auto = QCheckBox("自动刷新")
    cb_auto.setChecked(True)
    cb_det = QCheckBox("详情")
    cb_det.setChecked(True)
    r1.addWidget(lab("起始序号", C_SUB, 11))
    r1.addWidget(sp_start)
    r1.addSpacing(10)
    r1.addWidget(lab("个数", C_SUB, 11))
    r1.addWidget(sp_cnt)
    r1.addSpacing(8)
    r1.addWidget(b_refresh)
    r1.addSpacing(6)
    r1.addWidget(cb_auto)
    r1.addSpacing(6)
    r1.addWidget(cb_det)
    r1.addStretch(1)
    v.addLayout(r1)

    # ---------- 第二行：批量清除（始 ~ 止 清除）----------
    r2 = QHBoxLayout()
    r2.setSpacing(6)
    sp_a = QSpinBox()
    sp_a.setRange(0, 999)
    sp_a.setFixedWidth(84)
    sp_b = QSpinBox()
    sp_b.setRange(0, 999)
    sp_b.setFixedWidth(84)
    b_clear = btn("清除", lambda: None, False, 66)
    r2.addWidget(lab("批量清除", C_SUB, 11))
    r2.addWidget(lab("始", C_SUB, 11))
    r2.addWidget(sp_a)
    r2.addWidget(lab("~", C_SUB, 11))
    r2.addWidget(lab("止", C_SUB, 11))
    r2.addWidget(sp_b)
    r2.addWidget(b_clear)
    r2.addStretch(1)
    v.addLayout(r2)

    st_bar = lab("[13]命令反馈:变量表格刷新完成!", C_OK, 11)
    v.addWidget(st_bar)

    def note_of(n):
        return str((getattr(app, "gv_note", {}) or {}).get(n, "") or "")

    def save_note(n, txt):
        if not hasattr(app, "gv_note") or app.gv_note is None:
            app.gv_note = {}
        if txt.strip():
            app.gv_note[n] = txt.strip()
        else:
            app.gv_note.pop(n, None)

    def build():
        t.setRowCount(0)
        val_boxes.clear()
        sys_boxes.clear()
        note_items.clear()
        mean_lbls.clear()
        t.setColumnHidden(2, False)
        ncol = 6
        # 双列：左列偶数号、右列奇数号（实拍 0|1、2|3 …）
        s0 = st["start"] % 2
        base = st["start"] - s0
        cnt = max(2, st["count"])
        rows = (cnt + 1) // 2
        t.setRowCount(rows)
        for r in range(rows):
            for side, off in ((0, 0), (3, 1)):
                n = base + r * 2 + off
                if n > 999 or n < st["start"] or n >= st["start"] + cnt:
                    for c in range(side, side + 3):
                        it = QTableWidgetItem("")
                        it.setFlags(Qt.ItemFlag.NoItemFlags)
                        t.setItem(r, c, it)
                    continue
                it = QTableWidgetItem(str(n))
                it.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                it.setForeground(QColor(C_HI))
                it.setFlags(it.flags() & ~Qt.ItemFlag.ItemIsEditable)
                t.setItem(r, side, it)
                if n in SYS_GV:
                    # 系统实时值（关节角/附加轴角度）：只读，跟着机器人姿态变
                    ro = QLineEdit("0.0")
                    ro.setReadOnly(True)
                    ro.setAlignment(Qt.AlignmentFlag.AlignRight
                                    | Qt.AlignmentFlag.AlignVCenter)
                    ro.setStyleSheet("background:#eef4fa;color:#5b7085;"
                                     "border:1px solid #cfe0ee;border-radius:3px;"
                                     "padding:1px 4px;")
                    ro.setToolTip(f"{SYS_GV[n]}：由控制器实时写入，"
                                  "随机器人姿态变化，不能手动修改")
                    t.setCellWidget(r, side + 1, ro)
                    sys_boxes[n] = ro
                    nit = QTableWidgetItem(SYS_GV[n])
                    nit.setFlags(nit.flags() & ~Qt.ItemFlag.ItemIsEditable)
                    nit.setForeground(QColor(C_SUB))
                    nit.setToolTip("系统只读变量（说明书附件2 全局变量编址）")
                    t.setItem(r, side + 2, nit)
                    note_items[n] = nit
                    continue
                sp = QDoubleSpinBox()
                sp.setRange(-1e9, 1e9)
                sp.setDecimals(3)
                sp.setButtonSymbols(QDoubleSpinBox.ButtonSymbols.NoButtons)
                sp.setKeyboardTracking(False)
                sp.setValue(float(app.gv[n]) if n < len(app.gv) else 0.0)
                sp.valueChanged.connect(lambda val, i=n: (
                    app.gv.__setitem__(i, float(val)),
                    setattr(st_bar, "_ok", True)))
                t.setCellWidget(r, side + 1, sp)
                val_boxes[n] = sp
                nit = QTableWidgetItem(note_of(n))
                nit.setToolTip("备注（填数据的用途）")
                t.setItem(r, side + 2, nit)
                note_items[n] = nit
        t.setColumnHidden(2, not det["detail"])
        t.setColumnHidden(5, not det["detail"])

    def refresh_vals(*_):
        sync_sys_gv(app)               # 关节角/附加轴角度先同步到 gv
        for n, sp in val_boxes.items():
            if n < len(app.gv) and abs(sp.value() - float(app.gv[n])) > 1e-9:
                sp.blockSignals(True)
                sp.setValue(float(app.gv[n]))
                sp.blockSignals(False)
        live = sys_gv_values(app)
        for n, ro in sys_boxes.items():
            txt = (f"{int(live.get(n, 0))}" if n == 241
                   else f"{live.get(n, 0.0):.1f}")
            if ro.text() != txt:
                ro.setText(txt)
        st_bar.setText("[13]命令反馈:变量表格刷新完成!")

    def on_note(it):
        for n, x in note_items.items():
            if x is it:
                save_note(n, it.text() or "")
                return

    t.itemChanged.connect(on_note)

    def on_start(*_):
        st["start"] = int(sp_start.value())
        st["count"] = int(sp_cnt.value())
        build()

    def on_refresh():
        st["start"] = int(sp_start.value())
        st["count"] = int(sp_cnt.value())
        build()
        refresh_vals()
        app.log(f"全局变量表格刷新：起始序号 {st['start']}，个数 {st['count']}")

    b_refresh.clicked.connect(on_refresh)
    sp_start.valueChanged.connect(on_start)
    sp_cnt.valueChanged.connect(on_start)
    cb_det.stateChanged.connect(lambda *_: (det.update(detail=cb_det.isChecked()), build()))

    def do_clear():
        a, b2 = sorted((int(sp_a.value()), int(sp_b.value())))
        a, b2 = max(0, a), min(999, b2)
        for n in range(a, b2 + 1):
            if n in SYS_GV:            # 系统实时值不参与清除
                continue
            app.gv[n] = 0.0
            app.gv_note.pop(n, None)
        build()
        app.log(f"批量清除 GV_{a} ~ GV_{b2}")
        st_bar.setText(f"[13]命令反馈:GV_{a}~GV_{b2} 已清除!")

    b_clear.clicked.connect(do_clear)

    # 自动刷新：定时把控制器里的值同步到表格（关节角/附加轴角度实时走）
    tm = QTimer(w)
    tm.setInterval(300)
    tm.timeout.connect(lambda: refresh_vals() if cb_auto.isChecked() else None)
    tm.start()

    build()
    refresh_vals()
    sp_start.setValue(st["start"])
    return w


def gv_page_refresh():
    """占位：GV 页刷新由重建页面完成"""


def temp_point_page(app):
    """临时点（工具菜单）：P1~P8 保存临时关节位置"""
    w = QWidget()
    v = QVBoxLayout(w)
    v.setSpacing(4)
    v.addWidget(lab("临时点保存在控制器 RAM，掉电丢失；可被【运动至绝对位置(Mid)】引用",
                    C_SUB, 11))
    t = tbl(["编号", "J1", "J2", "J3", "J4", "J5", "J6", "操作"],
            [60, 66, 66, 66, 66, 66, 66, 90], stretch_last=True)
    for i in range(8):
        t.insertRow(i)
        t.setItem(i, 0, QTableWidgetItem(f"P{i + 1}"))
        for c in range(1, 7):
            t.setItem(i, c, QTableWidgetItem("—"))
    v.addWidget(t, 1)

    def rec():
        r = t.currentRow()
        if r < 0:
            return app.toast("请先选中一个临时点")
        for c in range(6):
            t.setItem(r, c + 1, QTableWidgetItem(f"{app.q[c]:.1f}"))
        app.log(f"记录临时点 P{r + 1}")

    b = QHBoxLayout()
    b.addWidget(btn("记录当前位置", rec, True, 104))
    b.addStretch(1)
    v.addLayout(b)
    return w


def laser_debug_page(app):
    """激光调试：功率/频率/占空比 + 出光测试（Y8）"""
    w = QWidget()
    v = QVBoxLayout(w)
    v.setSpacing(5)
    f = QFormLayout()
    sp_p = QSpinBox()
    sp_p.setRange(0, 6000)
    sp_p.setValue(1200)
    sp_p.setSuffix(" W")
    sp_f = QSpinBox()
    sp_f.setRange(1, 5000)
    sp_f.setValue(200)
    sp_f.setSuffix(" Hz")
    sp_d = QSpinBox()
    sp_d.setRange(1, 100)
    sp_d.setValue(50)
    sp_d.setSuffix(" %")
    f.addRow(lab("激光功率", C_SUB), sp_p)
    f.addRow(lab("调制频率", C_SUB), sp_f)
    f.addRow(lab("占空比", C_SUB), sp_d)
    v.addLayout(f)
    st = QLabel("光闸：关闭（Y8 = 0）")
    st.setStyleSheet(f"color:{C_SUB};")
    v.addWidget(st)

    def on():
        app.io_y[8] = 1
        st.setText(f"光闸：打开（Y8 = 1）　{sp_p.value()}W / {sp_f.value()}Hz / {sp_d.value()}%")
        app.log("激光调试出光")
        app._refresh_all()

    def off():
        app.io_y[8] = 0
        st.setText("光闸：关闭（Y8 = 0）")
        app._refresh_all()

    b = QHBoxLayout()
    b.addWidget(btn("出光测试", on, True, 84))
    b.addWidget(btn("关光", off, False, 70))
    b.addWidget(btn("清除熔覆痕迹",
                    lambda: (app.viewer.clear_beads(), app.log("清除熔覆痕迹")),
                    False, 116))
    b.addStretch(1)
    v.addLayout(b)
    v.addStretch(1)
    return w


def teach_free_page(app):
    """免示教配置：轨迹文件与相机/传感器标定入口"""
    w = QWidget()
    v = QVBoxLayout(w)
    v.setSpacing(4)
    t = tbl(["序号", "轨迹文件", "点数", "状态"], [56, 220, 70, 120], stretch_last=True)
    rows = [("1", "tube_hole_offset_01.nc", "1264", "已标定"),
            ("2", "tube_hole_offset_02.nc", "1264", "已标定")]
    for r, row in enumerate(rows):
        t.insertRow(r)
        for c, val in enumerate(row):
            t.setItem(r, c, QTableWidgetItem(val))
    v.addWidget(t, 1)
    f = QFormLayout()
    cb = QComboBox()
    cb.addItems(["线激光传感器", "视觉相机", "不使用"])
    f.addRow(lab("传感器类型", C_SUB), cb)
    f.addRow(lab("标定状态", C_SUB), lab("已完成 🔒"))
    v.addLayout(f)
    b = QHBoxLayout()
    b.addWidget(btn("导入轨迹", lambda: app.toast("请选择 .nc 轨迹文件"), True, 88))
    b.addWidget(btn("重新标定", lambda: app.toast("标定流程启动（模拟）"), False, 88))
    b.addStretch(1)
    v.addLayout(b)
    return w


PAGES = {
    "点": points_entry,
    "基础程序": prog_entry,
    "模块化程序": mod_entry,
    "焊接": weld_page,
    "喷涂": spray_page,
    "摆弧": weave_page,
    "协同": sync_page,
    "码垛": pallet_page,
    "冲压": press_page,
    "TPU注塑": tpu_page,
    "流水线跟踪": line_page,
    "激光跟踪": laser_track_page,
    "碰撞检测": collide_page,
    "查询当前关节角": joint_angle_page,
    "焊机调试": welder_debug_page,
    "启动碰撞检测": collide_switch_page,
    "基础端口操作": io_page,
    "全局变量": gv_page,
    "临时点": temp_point_page,
    "激光调试": laser_debug_page,
    "免示教配置": teach_free_page,
    "功能端口": io_page,
    "指示端头": tip_page,
    "程序预约": booking_page,
    "用户坐标系": uframe_page,
    "工具坐标系": tools_page,
    "传感器坐标系": sensor_page,
    "安全区": lambda a: zone_page(a, "安全区"),
    "干涉区": lambda a: zone_page(a, "干涉区"),
    "机器参数": ej_page,
    "附加轴模式": (lambda a: ej_page(a, 2)),
    "驱动器": ej_page,
    "模式": ej_page,
    "零位角": ej_page,
    "同步": ej_page,
    "归零": ej_page,
    "PLC 编辑": plc_page,
    "PLC 运行": plc_page,
    "PLC 监控": plc_page,
    "用户管理": sys_page,
    "操作历史": sys_page,
    "版本信息": sys_page,
    "语言": sys_page,
}
for _k in ("开关选项", "急停", "刹车异常", "校准周期", "网络",
           "ModBus", "ProfiBus", "CanBus", "Ethercat", "自定义报警"):
    PAGES[_k] = (lambda a, k=_k: config_page(a, k))
for _k in ("切换用户", "更新与备份", "授权", "休眠", "自定义按键"):
    PAGES[_k] = {"切换用户": user_switch_page, "更新与备份": backup_page,
                 "授权": license_page, "休眠": sleep_page,
                 "自定义按键": fkey_page}[_k]