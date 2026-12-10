# -*- coding: utf-8 -*-
"""
dual_gui.py  —  Dual 6-axis robot + gripper GUI controller (Claude = ASM_RobotArm6, GPT = R6_MarkedGussets)
Python(PyQt5 + pyqtgraph) -> USB serial -> Arduino -> one PCA9685 -> MG996R x12 + SG90 x2

  - 3D view with both robots placed at their real mounting positions on the shared base.stl (includes robot-to-robot collision check)
  - The robot controlled by the right-hand panel is chosen with radio buttons (Joints / XYZ·RPY / A·B teaching act on the selected robot)
  - Sequence mode: one step = joints of both robots + grippers. Repeats as many times as you like.
      Paths between steps are planned automatically: avoids collisions (self / floor / robot-to-robot) and prefers low gravity torque.
      If it cannot be avoided, the blocked step/point is shown in red in the list and the 3D view and nothing is executed.
  - Test mode: only the GUI moves, nothing is sent to the Arduino (ON by default)
Channels: Claude J1~J6 = CH0,1,2,7,4,8, gripper CH6 / GPT J1~J6 = CH10~15, gripper CH9  (dual_layout.py)
Run:  python dual_gui.py
"""
import copy
import json
import shutil
import math
import os
import queue
import sys
import threading
import time

import numpy as np

try:
    import PyQt5  # noqa: F401
except ImportError:
    pass
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

try:
    import pyqtgraph.opengl as gl
    HAS_GL = True
except Exception as _e:
    HAS_GL = False
    _GL_ERR = str(_e)

try:
    import serial
    import serial.tools.list_ports
    HAS_SERIAL = True
except ImportError:
    HAS_SERIAL = False

import dual_layout as LAYOUT
from robot_collision import CollisionChecker, GROUP_OF
from robot_kinematics import (RobotModel, load_stl, simplify_triangles, matrix_to_rpy, rpy_to_matrix,
                              rot_axis, rotvec_from_matrix)
from dual_planner import DualPlanner, RobotCtx
import power_budget as PB

# ===========================================================================
# Settings
# ===========================================================================
HERE = os.path.dirname(os.path.abspath(__file__))
TEACH_FILE = os.path.join(HERE, "dual_teach.json")
SEQ_FILE = os.path.join(HERE, "sequence.json")
BAUDRATE = 115200
CONTROL_HZ = 50
MAX_JOINT_SPEED_DPS = 180.0
DEFAULT_SPEED_PCT = 30
TORQUE_LIMIT_KGCM = 10
POWER_LIMIT_A = 9.0                 # servo supply current limit (5 V 10 A supply -> 9 A)
RAMP_S = 0.30                       # ramp speed up over 0.3 s at start (reduces inrush current)
RAMP_MIN = 0.15
BOOT_WAIT_S = 12.0                  # time the firmware needs to put 14 channels to 90 deg, one every 0.6 s
KGCM = 0.0980665
GRIPPER_HOME_DEG = 90.0
GRIPPER_OPEN_DEG = 45.0             # same as the LSC gripper (both robots use the same gripper module)
GRIPPER_CLOSE_DEG = 130.0
GRIPPER_SPEED_DPS = 120.0
PINION_RAD_PER_M = 1.0 / 0.017333333333333333
MESH_SIMPLIFY_M = 0.0015
STEP_PREFIXES = ("Step ", "단계 ")        # automatic step names (the Korean prefix keeps old sequence.json files working)
JOINT_NAMES = ["J1 Base", "J2 Shoulder", "J3 Elbow", "J4 Wrist1", "J5 Wrist2", "J6 Wrist3"]
ORDER = ["claude", "gpt"]

# ---------------------------------------------------------------- sunlight shader (brightness slider)
VIEW_BRIGHTNESS = 0.80
VIEW_SHADER = "shaded"
if HAS_GL:
    try:
        from pyqtgraph.opengl.shaders import ShaderProgram, VertexShader, FragmentShader
        ShaderProgram("sunlight", [
            VertexShader("""
                uniform mat4 u_mvp;
                uniform mat3 u_normal;
                attribute vec4 a_position;
                attribute vec3 a_normal;
                attribute vec4 a_color;
                varying vec4 v_color;
                varying vec3 v_normal;
                void main() {
                    v_normal = normalize(u_normal * a_normal);
                    v_color = a_color;
                    gl_Position = u_mvp * a_position;
                }
            """),
            FragmentShader("""
                #ifdef GL_ES
                precision mediump float;
                #endif
                uniform float u_brightness;
                varying vec4 v_color;
                varying vec3 v_normal;
                void main() {
                    vec3 n = normalize(v_normal);
                    vec3 c = v_color.rgb;
                    vec3 sunDir = normalize(vec3(-0.45, 0.60, 0.65));
                    vec3 fillDir = normalize(vec3(0.70, -0.15, 0.55));
                    float sun = abs(dot(n, sunDir));
                    float fill = abs(dot(n, fillDir));
                    float up = 0.5 + 0.5 * n.y;
                    vec3 ambient = mix(vec3(0.42, 0.38, 0.34), vec3(0.62, 0.68, 0.78), up);
                    vec3 rgb = c * ambient + c * vec3(1.00, 0.93, 0.80) * 0.85 * sun
                             + c * vec3(0.75, 0.85, 1.00) * 0.30 * fill;
                    vec3 h = normalize(sunDir + vec3(0.0, 0.0, 1.0));
                    rgb += vec3(1.0, 0.95, 0.85) * 0.22 * pow(abs(dot(n, h)), 32.0);
                    gl_FragColor = vec4(rgb * u_brightness, v_color.a);
                }
            """),
        ], uniforms={"u_brightness": [VIEW_BRIGHTNESS]})
        VIEW_SHADER = "sunlight"
    except Exception as _e:
        print("sunlight shader unavailable:", _e)


def gripper_servo_to_m(g_deg, lo=0.0, hi=0.0325):
    sgn = 1.0 if GRIPPER_CLOSE_DEG >= GRIPPER_OPEN_DEG else -1.0
    return float(np.clip(math.radians(g_deg - GRIPPER_OPEN_DEG) * sgn / PINION_RAD_PER_M, lo, hi))


def gripper_gap_mm(g_deg, hi=0.0325):
    return 65.9 - 2000.0 * gripper_servo_to_m(g_deg, 0.0, hi)


def step_toward(cur, tgt, max_step):
    d = tgt - cur
    m = float(np.max(np.abs(d))) if np.ndim(d) else abs(d)
    if m <= max_step or m < 1e-9:
        return (tgt.copy() if np.ndim(tgt) else tgt), True
    return cur + d * (max_step / m), False


def hbox(*widgets):
    w = QtWidgets.QWidget()
    l = QtWidgets.QHBoxLayout(w)
    l.setContentsMargins(0, 0, 0, 0)
    for x in widgets:
        if isinstance(x, int):
            l.addStretch(x)
        else:
            l.addWidget(x)
    return w


# ===========================================================================
# Serial
# ===========================================================================
class SerialLink:
    def __init__(self):
        self.ser = None
        self.rx = queue.Queue()
        self._run = False

    @staticmethod
    def list_ports():
        if not HAS_SERIAL:
            return []
        return [(p.device, p.description) for p in serial.tools.list_ports.comports()]

    @property
    def is_open(self):
        return self.ser is not None and self.ser.is_open

    def open(self, port):
        self.close()
        self.ser = serial.Serial(port, BAUDRATE, timeout=0.1, write_timeout=0.2)
        self._run = True
        threading.Thread(target=self._reader, daemon=True).start()

    def close(self):
        self._run = False
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    def _reader(self):
        while self._run and self.ser is not None:
            try:
                line = self.ser.readline()
                if line:
                    self.rx.put(line.decode("utf-8", "ignore").strip())
            except Exception as e:
                self.rx.put("!ERR " + str(e))
                break

    def send_line(self, text):
        if self.is_open:
            self.ser.write((text + "\n").encode("ascii"))


# ===========================================================================
# State of one robot
# ===========================================================================
class Unit:
    def __init__(self, key, log):
        cfg = LAYOUT.ROBOTS[key]
        self.key, self.cfg = key, cfg
        self.name = cfg["short"]
        self.model = RobotModel(cfg["urdf"])
        self.coll = CollisionChecker(self.model, log=log, voxel=cfg["voxel"], margin=cfg["margin_mm"] / 1000.0)
        self.M = LAYOUT.mount(cfg["hole_center_mm"], cfg["yaw_deg"])
        self.qlo = np.degrees(self.model.lower)
        self.qhi = np.degrees(self.model.upper)
        self.home = np.array(cfg["home"], float)
        self.ready_default = np.array(cfg["ready"], float)
        self.dir = np.array(cfg.get("dir", [1] * 6), float)
        self.trim = np.array(cfg.get("trim", [0] * 6), float)
        self.cmd_q = self.home.copy()
        self.tgt_q = self.home.copy()
        self.cmd_g = self.tgt_g = GRIPPER_HOME_DEG
        self.real_q = np.full(6, 90.0)          # last value sent to the real robot (90 deg at boot)
        self.real_g = 90.0
        self.last_sent = None
        self.torque_limit = np.full(6, float(TORQUE_LIMIT_KGCM))
        self.margin_mm = cfg["margin_mm"]
        self.teach = {"A": None, "B": None, "READY": None}
        # A·B teaching / home / ready move program
        self.program, self.action = [], None
        self.loop_left, self.loop_cycle, self.cycle_no = 0, None, 0
        self.status = "Idle"
        self.hl = set()
        self.ramp = RAMP_MIN
        self.ctx = RobotCtx(self.name, self.model, self.coll, self.M, self.qlo, self.qhi)

    def grip_m(self, g):
        return gripper_servo_to_m(g, *self.model.gripper_limits)

    def servo(self, q):
        return np.clip(90.0 + self.dir * (np.asarray(q) - 90.0) + self.trim, 0.0, 180.0)

    def ready_q(self):
        r = self.teach.get("READY")
        return np.array(r if r else self.ready_default, float)

    def stop_program(self):
        was = self.action is not None or bool(self.program) or self.loop_cycle is not None
        self.program, self.action = [], None
        self.loop_left, self.loop_cycle = 0, None
        self.status = "Idle"
        return was


# ===========================================================================
# 3D view (shared base + two robots)
# ===========================================================================
class DualView(QtWidgets.QWidget):
    def __init__(self, units, parent=None):
        super().__init__(parent)
        self.units = units
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        self.ok = HAS_GL
        if not HAS_GL:
            lab = QtWidgets.QLabel("3D view unavailable.\npip install PyOpenGL\n\n" + _GL_ERR)
            lab.setAlignment(QtCore.Qt.AlignCenter)
            lay.addWidget(lab)
            return
        self.w = gl.GLViewWidget()
        self.w.setBackgroundColor((230, 233, 238))
        lay.addWidget(self.w)
        self.w.setCameraPosition(pos=QtGui.QVector3D(0.0, 0.04, 0.16), distance=0.78, elevation=22, azimuth=-75)
        grid = gl.GLGridItem()
        grid.setColor((0, 0, 0, 50))
        grid.setSize(0.8, 0.6, 1)
        grid.setSpacing(0.05, 0.05, 1)
        self.w.addItem(grid)
        # shared base plate
        plate = load_stl(LAYOUT.BASE_STL) * 0.001
        it = gl.GLMeshItem(meshdata=gl.MeshData(vertexes=plate), smooth=False, shader=VIEW_SHADER,
                           color=(0.80, 0.74, 0.62, 1.0), glOptions="opaque")
        self.w.addItem(it)
        self.items = {}
        self.tcp_axes = {}
        self.names = {}
        for key, u in units.items():
            lst = []
            for vis in u.model.visuals:
                tris = simplify_triangles(load_stl(vis.mesh_path), MESH_SIMPLIFY_M)
                it = gl.GLMeshItem(meshdata=gl.MeshData(vertexes=tris), smooth=False, shader=VIEW_SHADER,
                                   color=tuple(vis.material), glOptions="opaque", drawEdges=False)
                self.w.addItem(it)
                lst.append((it, vis))
            self.items[key] = lst
            ax = gl.GLLinePlotItem(pos=np.zeros((6, 3)), mode="lines", width=3,
                                   color=np.array([[1, 0.2, 0.2, 1]] * 2 + [[0.2, 1, 0.2, 1]] * 2 + [[0.3, 0.5, 1, 1]] * 2))
            ax.setGLOptions("translucent")
            self.w.addItem(ax)
            self.tcp_axes[key] = ax
            self.names[key] = self._nameplate(u)
        # teaching points (selected robot A/B), sequence points, failure points
        self.marks = gl.GLScatterPlotItem(pos=np.zeros((1, 3)), size=13, pxMode=True)
        self.marks.setGLOptions("translucent")
        self.marks.setVisible(False)
        self.w.addItem(self.marks)
        self.seqmarks = gl.GLScatterPlotItem(pos=np.zeros((1, 3)), size=8, pxMode=True)
        self.seqmarks.setGLOptions("translucent")
        self.seqmarks.setVisible(False)
        self.w.addItem(self.seqmarks)
        self.fail = gl.GLScatterPlotItem(pos=np.zeros((1, 3)), size=26, color=(1, 0, 0, 0.9), pxMode=True)
        self.fail.setGLOptions("translucent")
        self.fail.setVisible(False)
        self.w.addItem(self.fail)
        self.fail_txt = gl.GLTextItem(pos=(0, 0, -10), text="", color=(220, 0, 0, 255),
                                      font=QtGui.QFont("Malgun Gothic", 10)) if hasattr(gl, "GLTextItem") else None
        if self.fail_txt is not None:
            self.w.addItem(self.fail_txt)

    def update_pose(self, key, q_deg, g_m):
        if not self.ok:
            return
        u = self.units[key]
        T = u.model.all_link_transforms(np.radians(q_deg), g_m)
        for it, vis in self.items[key]:
            M = u.M @ T[vis.link] @ vis.T_origin
            it.setTransform(pg.Transform3D(*M.astype(float).ravel().tolist()))
        Tt = u.M @ T[u.model.TCP_LINK]
        p = Tt[:3, 3]
        pts = []
        for i in range(3):
            pts += [p, p + Tt[:3, i] * 0.04]
        self.tcp_axes[key].setData(pos=np.array(pts))

    def set_highlight(self, key, groups):
        if not self.ok:
            return
        for it, vis in self.items[key]:
            hit = GROUP_OF.get(vis.link, vis.link) in groups
            it.setColor((1.0, 0.25, 0.25, 1.0) if hit else tuple(vis.material))

    # ------------------------------------------------------------------ nameplate (triangular desk sign)
    PLATE_W, PLATE_D, PLATE_H = 0.120, 0.034, 0.030     # width, base depth, height [m]

    @staticmethod
    def _plate_image(title, sub, active):
        W, H = 960, 360
        img = QtGui.QImage(W, H, QtGui.QImage.Format_RGBA8888)
        p = QtGui.QPainter(img)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        p.setRenderHint(QtGui.QPainter.TextAntialiasing)
        # brass plate (vertical gradient) + border
        gr = QtGui.QLinearGradient(0, 0, 0, H)
        if active:
            gr.setColorAt(0, QtGui.QColor(250, 222, 140)); gr.setColorAt(0.5, QtGui.QColor(214, 170, 72))
            gr.setColorAt(1, QtGui.QColor(160, 116, 36))
        else:
            gr.setColorAt(0, QtGui.QColor(232, 208, 150)); gr.setColorAt(0.5, QtGui.QColor(190, 156, 88))
            gr.setColorAt(1, QtGui.QColor(138, 106, 52))
        p.fillRect(0, 0, W, H, QtGui.QBrush(gr))
        pen = QtGui.QPen(QtGui.QColor(70, 48, 16), 10)
        p.setPen(pen)
        p.drawRect(22, 22, W - 44, H - 44)
        p.setPen(QtGui.QPen(QtGui.QColor(70, 48, 16), 3))
        p.drawRect(40, 40, W - 80, H - 80)
        # name (engraved look: light shadow + dark text)
        f1 = QtGui.QFont("Georgia", 1)
        f1.setPixelSize(140); f1.setBold(True)
        f2 = QtGui.QFont("Segoe UI", 1)
        f2.setPixelSize(44); f2.setLetterSpacing(QtGui.QFont.AbsoluteSpacing, 3)
        r1 = QtCore.QRect(0, 52, W, 180)
        r2 = QtCore.QRect(0, 236, W, 70)
        for font, rect, text in ((f1, r1, title), (f2, r2, sub)):
            p.setFont(font)
            p.setPen(QtGui.QColor(255, 240, 200, 160))
            p.drawText(rect.translated(2, 3), QtCore.Qt.AlignCenter, text)
            p.setPen(QtGui.QColor(28, 20, 8))
            p.drawText(rect, QtCore.Qt.AlignCenter, text)
        p.end()
        ptr = img.constBits()
        ptr.setsize(img.byteCount())
        arr = np.frombuffer(ptr, np.uint8).reshape(H, img.bytesPerLine() // 4, 4)[:, :W].copy()
        return arr[::-1].transpose(1, 0, 2).copy(), W, H      # GLImageItem: data[x, y], y runs bottom->top

    def _nameplate(self, u):
        Wm, D, Hh = self.PLATE_W, self.PLATE_D, self.PLATE_H
        cx, y0 = u.M[0, 3], -0.105                      # on the desk in front of the robot (outside the plate's front edge)
        x0, x1, yb = cx - Wm / 2, cx + Wm / 2, y0 + D
        # lying triangular prism: front face slants upward, back face vertical
        P = {"fb": (y0, 0.0), "bb": (yb, 0.0), "bt": (yb, Hh)}
        def v(x, k):
            return [x, P[k][0], P[k][1]]
        tris = []
        def quad(a, b, c, d):
            tris.extend([[a, b, c], [a, c, d]])
        quad(v(x0, "fb"), v(x1, "fb"), v(x1, "bt"), v(x0, "bt"))      # front slope
        quad(v(x0, "bb"), v(x0, "bt"), v(x1, "bt"), v(x1, "bb"))      # back face
        quad(v(x0, "fb"), v(x0, "bb"), v(x1, "bb"), v(x1, "fb"))      # bottom
        tris.append([v(x0, "fb"), v(x0, "bt"), v(x0, "bb")])           # side face
        tris.append([v(x1, "fb"), v(x1, "bb"), v(x1, "bt")])
        body = gl.GLMeshItem(meshdata=gl.MeshData(vertexes=np.array(tris, float)), smooth=False,
                             shader=VIEW_SHADER, color=(0.30, 0.17, 0.09, 1.0), glOptions="opaque")
        self.w.addItem(body)
        # brass name plate on the front slope (leaving a border)
        a = math.atan2(Hh, D)
        L = math.hypot(Hh, D)
        mx, my = 0.006, 0.004
        title, sub = u.cfg.get("plate", (u.name, ""))
        out = []
        for active in (False, True):
            data, W, H = self._plate_image(title, sub, active)
            it = gl.GLImageItem(data, smooth=True, glOptions="opaque")
            it.scale((Wm - 2 * mx) / W, (L - 2 * my) / H, 1)
            it.rotate(math.degrees(a), 1, 0, 0)
            n = np.array([0.0, -math.sin(a), math.cos(a)]) * 0.0004  # lifted slightly off the surface
            it.translate(x0 + mx + n[0], y0 + my * math.cos(a) + n[1], my * math.sin(a) + n[2])
            self.w.addItem(it)
            out.append(it)
        out[1].setVisible(False)
        return tuple(out)

    def set_active(self, key):
        if not self.ok:
            return
        for k, (img_n, img_a) in self.names.items():
            img_n.setVisible(k != key)
            img_a.setVisible(k == key)

    def set_marks(self, pts):
        if not self.ok:
            return
        cols = {"A": (1.0, 0.75, 0.1, 1.0), "B": (0.2, 0.85, 1.0, 1.0)}
        pos = [p for k, p in pts.items() if p is not None]
        col = [cols[k] for k, p in pts.items() if p is not None]
        if pos:
            self.marks.setData(pos=np.array(pos), color=np.array(col), size=13)
        self.marks.setVisible(bool(pos))

    def set_seq_marks(self, pts):
        if not self.ok:
            return
        if pts:
            self.seqmarks.setData(pos=np.array(pts), color=(0.55, 0.25, 0.85, 0.9), size=8)
        self.seqmarks.setVisible(bool(pts))

    def set_fail(self, p, text=""):
        if not self.ok:
            return
        if p is None:
            self.fail.setVisible(False)
            if self.fail_txt is not None:
                self.fail_txt.setData(pos=(0, 0, -10), text="")
            return
        self.fail.setData(pos=np.array([p]), color=(1, 0, 0, 0.9), size=26)
        self.fail.setVisible(True)
        if self.fail_txt is not None:
            self.fail_txt.setData(pos=tuple(np.asarray(p) + np.array([0, 0, 0.03])), text="✖ " + text)


# ===========================================================================
# Main window
# ===========================================================================
class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Dual 6-axis robot controller — Claude (ASM_RobotArm6) · ChatGPT (Codex) (R6_MarkedGussets)  (Arduino · PCA9685)")
        self.resize(1600, 960)
        self._pre_log = []
        self.units = {k: Unit(k, self._early_log) for k in ORDER}
        self.act = "claude"
        self.planner = DualPlanner(self.units["claude"].ctx, self.units["gpt"].ctx, log=self._early_log)
        self.link = SerialLink()
        self.ready = False
        self.ready_deadline = 0.0
        self.clock = 0.0
        self.view_dirty = True
        self._syncing = False
        self._last_warn = ""
        self._tick_n = 0
        # Sequence
        self.seq = []                  # [{"name", "claude": {"q","g"}, "gpt": {...}}]
        self.seq_run = None            # run-state dict
        self.plan_cache = {}
        self.preview_until = 0.0
        self.preview = None
        self._pw_hist = []

        self._build_ui()
        for s in self._pre_log:
            self.logmsg(s)
        self._coll_changed()
        self._power_changed()
        self._load_teach(silent=True)
        self._load_seq(silent=True)
        self.refresh_ports()
        self._radio_changed()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(int(1000 / CONTROL_HZ))

    def _early_log(self, s):
        if hasattr(self, "log"):
            self.logmsg(s)
        else:
            self._pre_log.append(s)

    @property
    def u(self):
        return self.units[self.act]

    def other(self, key):
        return self.units["gpt" if key == "claude" else "claude"]

    # ------------------------------------------------------------------ UI
    def _build_ui(self):
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QHBoxLayout(central)
        left = QtWidgets.QVBoxLayout()
        self.view = DualView(self.units)
        left.addWidget(self.view, 1)
        self.pose_label = QtWidgets.QLabel()
        self.pose_label.setStyleSheet("font-family: Consolas, monospace; font-size: 12px; padding:4px;")
        left.addWidget(self.pose_label)
        self.status = QtWidgets.QLabel("")
        self.status.setStyleSheet("padding:4px;")
        left.addWidget(self.status)
        root.addLayout(left, 3)

        right = QtWidgets.QVBoxLayout()
        root.addLayout(right, 2)
        right.addWidget(self._build_select_group())
        right.addWidget(self._build_conn_group())
        right.addWidget(self._build_common_group())
        self.tabs = QtWidgets.QTabWidget()

        def scroll(wd):
            # keep widgets from being squashed on short screens (scroll on overflow)
            sa = QtWidgets.QScrollArea()
            sa.setWidgetResizable(True)
            sa.setFrameShape(QtWidgets.QFrame.NoFrame)
            sa.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
            sa.setWidget(wd)
            return sa
        self.tabs.addTab(scroll(self._build_joint_tab()), "Joints")
        self.tabs.addTab(scroll(self._build_cart_tab()), "XYZ / RPY")
        self.tabs.addTab(scroll(self._build_seq_tab()), "Sequence")
        self.tabs.addTab(scroll(self._build_teach_tab()), "A·B Teaching")
        right.addWidget(self.tabs, 1)
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumHeight(100)
        right.addWidget(self.log)
        for rb in self.radios.values():
            rb.toggled.connect(self._radio_changed)

    def _build_select_group(self):
        g = QtWidgets.QGroupBox("Robot to control")
        l = QtWidgets.QHBoxLayout(g)
        self.radios = {}
        for k in ORDER:
            u = self.units[k]
            chs = u.cfg["joints_ch"]
            ch_txt = ("CH%d~%d" % (chs[0], chs[-1]) if chs == list(range(chs[0], chs[0] + 6))
                      else "CH" + ",".join(str(c) for c in chs))
            rb = QtWidgets.QRadioButton("%s   (J1~J6 = %s, gripper CH%d)" % (u.cfg["title"], ch_txt, u.cfg["grip_ch"]))
            rb.setStyleSheet("font-weight:bold; color:%s;" % u.cfg["color"])
            l.addWidget(rb)
            self.radios[k] = rb
        self.radios["claude"].setChecked(True)          # connection happens after the UI is built (end of _build_ui)
        return g

    def _build_conn_group(self):
        g = QtWidgets.QGroupBox("Connect")
        l = QtWidgets.QHBoxLayout(g)
        self.port_combo = QtWidgets.QComboBox()
        self.port_combo.setMinimumWidth(170)
        b_ref = QtWidgets.QPushButton("Refresh")
        b_ref.clicked.connect(self.refresh_ports)
        self.btn_conn = QtWidgets.QPushButton("Connect")
        self.btn_conn.clicked.connect(self.toggle_connect)
        self.chk_test = QtWidgets.QCheckBox("Test mode (GUI only)")
        self.chk_test.setChecked(True)
        self.chk_test.setToolTip("When on, nothing is sent to the Arduino. The real robots stay in their last pose.")
        self.chk_test.setStyleSheet("font-weight:bold; color:#d35400;")
        self.chk_test.toggled.connect(self._test_changed)
        l.addWidget(QtWidgets.QLabel("Port"))
        l.addWidget(self.port_combo, 1)
        l.addWidget(b_ref)
        l.addWidget(self.btn_conn)
        l.addWidget(self.chk_test)
        if not HAS_SERIAL:
            self.btn_conn.setEnabled(False)
        return g

    def _build_common_group(self):
        g = QtWidgets.QGroupBox("Common (selected robot)")
        grid = QtWidgets.QGridLayout(g)
        b_home = QtWidgets.QPushButton("Initial position (both robots, upright)")
        b_home.clicked.connect(self.go_home)
        b_ready = QtWidgets.QPushButton("Ready pose (both robots, for jogging)")
        b_ready.setStyleSheet("font-weight:bold;")
        b_ready.clicked.connect(self.go_ready)
        b_stop = QtWidgets.QPushButton("Stop (both robots)")
        b_stop.setStyleSheet("background:#c0392b; color:white; font-weight:bold;")
        b_stop.clicked.connect(self.stop_all)
        grid.addWidget(b_home, 0, 0)
        grid.addWidget(b_ready, 0, 1)
        grid.addWidget(b_stop, 0, 2, 1, 2)
        grid.addWidget(QtWidgets.QLabel("Speed"), 1, 0)
        self.speed = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.speed.setRange(5, 100)
        self.speed.setValue(DEFAULT_SPEED_PCT)
        self.speed_lab = QtWidgets.QLabel()
        self.speed.valueChanged.connect(lambda v: self.speed_lab.setText("%d %%  (%.0f °/s)" % (v, MAX_JOINT_SPEED_DPS * v / 100)))
        self.speed.valueChanged.emit(self.speed.value())
        grid.addWidget(self.speed, 1, 1, 1, 2)
        grid.addWidget(self.speed_lab, 1, 3)
        grid.addWidget(QtWidgets.QLabel("Gripper"), 2, 0)
        b_open = QtWidgets.QPushButton("Open")
        b_close = QtWidgets.QPushButton("Close")
        b_open.clicked.connect(lambda: self.set_gripper(self.u, GRIPPER_OPEN_DEG))
        b_close.clicked.connect(lambda: self.set_gripper(self.u, GRIPPER_CLOSE_DEG))
        grid.addWidget(b_open, 2, 1)
        grid.addWidget(b_close, 2, 2)
        self.grip_lab = QtWidgets.QLabel()
        grid.addWidget(self.grip_lab, 2, 3)
        self.grip_slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        lo, hi = sorted([GRIPPER_OPEN_DEG, GRIPPER_CLOSE_DEG])
        self.grip_slider.setRange(int(lo * 10), int(hi * 10))
        self.grip_slider.valueChanged.connect(self._grip_slider_changed)
        grid.addWidget(QtWidgets.QLabel("  Servo angle"), 3, 0)
        grid.addWidget(self.grip_slider, 3, 1, 1, 3)
        self.chk_coll = QtWidgets.QCheckBox("Collision check")
        self.chk_coll.setChecked(True)
        self.chk_floor = QtWidgets.QCheckBox("Floor")
        self.chk_floor.setChecked(True)
        self.chk_cross = QtWidgets.QCheckBox("Robot-to-robot")
        self.chk_cross.setChecked(True)
        self.coll_margin = QtWidgets.QDoubleSpinBox()
        self.coll_margin.setRange(0.0, 20.0)
        self.coll_margin.setSingleStep(0.5)
        self.coll_margin.setSuffix(" mm margin")
        for w_ in (self.chk_coll, self.chk_floor, self.chk_cross):
            w_.toggled.connect(self._coll_changed)
        self.coll_margin.valueChanged.connect(self._margin_changed)
        grid.addWidget(hbox(self.chk_coll, self.chk_floor, self.chk_cross, self.coll_margin, 1), 4, 0, 1, 4)
        self.coll_lab = QtWidgets.QLabel("")
        self.coll_lab.setWordWrap(True)
        grid.addWidget(self.coll_lab, 5, 0, 1, 4)
        grid.addWidget(QtWidgets.QLabel("3D brightness"), 6, 0)
        self.bright = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.bright.setRange(30, 150)
        self.bright.setValue(int(VIEW_BRIGHTNESS * 100))
        self.bright_lab = QtWidgets.QLabel()
        self.bright.valueChanged.connect(self._bright_changed)
        grid.addWidget(self.bright, 6, 1, 1, 2)
        grid.addWidget(self.bright_lab, 6, 3)
        self._bright_changed(self.bright.value())
        # supply current limit (two robots + grippers total, estimate)
        self.chk_power = QtWidgets.QCheckBox("Current limit")
        self.chk_power.setChecked(True)
        self.power_limit = QtWidgets.QDoubleSpinBox()
        self.power_limit.setRange(2.0, 30.0)
        self.power_limit.setSingleStep(0.5)
        self.power_limit.setDecimals(1)
        self.power_limit.setSuffix(" A")
        self.power_limit.setValue(POWER_LIMIT_A)
        self.chk_power.toggled.connect(self._power_changed)
        self.power_limit.valueChanged.connect(self._power_changed)
        self.power_lab = QtWidgets.QLabel("")
        self.power_lab.setStyleSheet("font-family: Consolas, monospace; font-weight:bold;")
        grid.addWidget(self.chk_power, 7, 0)
        grid.addWidget(self.power_limit, 7, 1)
        grid.addWidget(self.power_lab, 7, 2, 1, 2)
        return g

    def _power_changed(self, *_):
        on = self.chk_power.isChecked()
        self.power_limit.setEnabled(on)
        self.planner.current_limit = self.power_limit.value() if on else None
        self.planner.close_deg = GRIPPER_CLOSE_DEG

    def _build_joint_tab(self):
        w = QtWidgets.QWidget()
        grid = QtWidgets.QGridLayout(w)
        grid.addWidget(QtWidgets.QLabel("Jog step"), 0, 0)
        self.jstep = QtWidgets.QComboBox()
        for s in ["0.5", "1", "2", "5", "10"]:
            self.jstep.addItem(s + " °", float(s))
        self.jstep.setCurrentIndex(1)
        grid.addWidget(self.jstep, 0, 1, 1, 2)
        self.joint_title = QtWidgets.QLabel("")
        self.joint_title.setStyleSheet("font-weight:bold;")
        grid.addWidget(self.joint_title, 0, 3, 1, 3)
        for c, t in ((6, "Est. torque"), (7, "Torque limit")):
            h = QtWidgets.QLabel(t)
            h.setStyleSheet("color: gray;")
            grid.addWidget(h, 0, c)
        self.chk_torque = QtWidgets.QCheckBox("Use torque limit")
        self.chk_torque.setChecked(True)
        self.chk_torque.toggled.connect(self._coll_changed)
        grid.addWidget(self.chk_torque, 7, 0, 1, 4)
        self.j_sliders, self.j_spins, self.j_servo_labs, self.j_names = [], [], [], []
        self.t_labs, self.t_limits = [], []
        for i in range(6):
            r = i + 1
            nl = QtWidgets.QLabel(JOINT_NAMES[i])
            grid.addWidget(nl, r, 0)
            self.j_names.append(nl)
            bm, bp = QtWidgets.QPushButton("◀"), QtWidgets.QPushButton("▶")
            for b in (bm, bp):
                b.setAutoRepeat(True)
                b.setAutoRepeatDelay(300)
                b.setAutoRepeatInterval(60)
                b.setFixedWidth(36)
            bm.clicked.connect(lambda _=False, k=i: self.jog_joint(self.u, k, -1, self.jstep.currentData()))
            bp.clicked.connect(lambda _=False, k=i: self.jog_joint(self.u, k, +1, self.jstep.currentData()))
            s = QtWidgets.QSlider(QtCore.Qt.Horizontal)
            s.setRange(0, 1800)
            s.valueChanged.connect(lambda v, k=i: self._joint_slider(k, v))
            sp = QtWidgets.QDoubleSpinBox()
            sp.setRange(0, 180)
            sp.setDecimals(1)
            sp.setSuffix(" °")
            sp.setKeyboardTracking(False)
            sp.valueChanged.connect(lambda v, k=i: self._joint_spin(k, v))
            lab = QtWidgets.QLabel()
            lab.setMinimumWidth(80)
            tl = QtWidgets.QLabel("-")
            tl.setMinimumWidth(90)
            lim = QtWidgets.QSpinBox()
            lim.setRange(1, 40)
            lim.setSuffix(" kg·cm")
            lim.valueChanged.connect(lambda v, k=i: self._limit_changed(k, v))
            for c, x in enumerate((bm, s, bp, sp, lab, tl, lim)):
                grid.addWidget(x, r, c + 1)
            self.j_sliders.append(s)
            self.j_spins.append(sp)
            self.j_servo_labs.append(lab)
            self.t_labs.append(tl)
            self.t_limits.append(lim)
        grid.setColumnStretch(2, 1)
        grid.setRowStretch(8, 1)
        return w

    def _build_cart_tab(self):
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)
        opt = QtWidgets.QGridLayout()
        opt.addWidget(QtWidgets.QLabel("Jog frame"), 0, 0)
        self.frame_combo = QtWidgets.QComboBox()
        self.frame_combo.addItems(["Base (selected robot)", "Tool (TCP)"])
        opt.addWidget(self.frame_combo, 0, 1)
        self.lock_ori = QtWidgets.QCheckBox("Keep orientation (RPY) when moving XYZ")
        self.lock_ori.setChecked(True)
        opt.addWidget(self.lock_ori, 0, 2, 1, 2)
        opt.addWidget(QtWidgets.QLabel("Move step"), 1, 0)
        self.cstep = QtWidgets.QComboBox()
        for s in ["1", "2", "5", "10", "20"]:
            self.cstep.addItem(s + " mm", float(s))
        self.cstep.setCurrentIndex(2)
        opt.addWidget(self.cstep, 1, 1)
        opt.addWidget(QtWidgets.QLabel("Rotation step"), 1, 2)
        self.rstep = QtWidgets.QComboBox()
        for s in ["1", "2", "5", "10", "15"]:
            self.rstep.addItem(s + " °", float(s))
        self.rstep.setCurrentIndex(2)
        opt.addWidget(self.rstep, 1, 3)
        v.addLayout(opt)
        jg = QtWidgets.QGroupBox("Jog")
        gl_ = QtWidgets.QGridLayout(jg)
        for i, n in enumerate(["X", "Y", "Z", "Rx", "Ry", "Rz"]):
            r, c = i % 3, (i // 3) * 2
            bm, bp = QtWidgets.QPushButton(n + " −"), QtWidgets.QPushButton(n + " +")
            for b in (bm, bp):
                b.setAutoRepeat(True)
                b.setAutoRepeatDelay(300)
                b.setAutoRepeatInterval(80)
            bm.clicked.connect(lambda _=False, k=i: self.jog_cart(k, -1))
            bp.clicked.connect(lambda _=False, k=i: self.jog_cart(k, +1))
            gl_.addWidget(bm, r, c)
            gl_.addWidget(bp, r, c + 1)
        v.addWidget(jg)
        sg = QtWidgets.QGroupBox("Sliders (absolute values in the selected robot base frame)")
        g2 = QtWidgets.QGridLayout(sg)
        self.c_sliders, self.c_labs = [], []
        for i, (n, lo, hi) in enumerate([("X", -400, 400), ("Y", -400, 400), ("Z", -200, 600),
                                         ("Roll", -180, 180), ("Pitch", -90, 90), ("Yaw", -180, 180)]):
            s = QtWidgets.QSlider(QtCore.Qt.Horizontal)
            s.setRange(lo * 10, hi * 10)
            s.valueChanged.connect(lambda val, k=i: self._cart_slider(k, val))
            s.sliderReleased.connect(self.sync_all_widgets)
            lab = QtWidgets.QLabel()
            lab.setMinimumWidth(80)
            g2.addWidget(QtWidgets.QLabel(n), i, 0)
            g2.addWidget(s, i, 1)
            g2.addWidget(lab, i, 2)
            self.c_sliders.append(s)
            self.c_labs.append(lab)
        g2.setColumnStretch(1, 1)
        v.addWidget(sg)
        self.cart_msg = QtWidgets.QLabel("")
        self.cart_msg.setWordWrap(True)
        v.addWidget(self.cart_msg)
        v.addStretch(1)
        return w

    def _build_seq_tab(self):
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)
        # Two-robot jog
        jg = QtWidgets.QGroupBox("Two-robot jog (each robot independent of the radio selection)")
        g = QtWidgets.QGridLayout(jg)
        self.sjmode = QtWidgets.QComboBox()
        self.sjmode.addItem("Joint jog (J1~J6)")
        self.sjmode.addItem("Cartesian jog (X Y Z · Rx Ry Rz, in each robot base frame)")
        g.addWidget(QtWidgets.QLabel("Jog"), 0, 0)
        g.addWidget(self.sjmode, 0, 1, 1, 8)
        g.addWidget(QtWidgets.QLabel("Step"), 1, 0)
        self.sjstep = QtWidgets.QComboBox()
        for s in ["1", "2", "5", "10"]:
            self.sjstep.addItem(s, float(s))
        self.sjstep.setCurrentIndex(2)
        g.addWidget(self.sjstep, 1, 1, 1, 2)
        self.sj_unit = QtWidgets.QLabel("°")
        self.sj_row_labs = []
        self.seq_val = {}
        g.addWidget(self.sj_unit, 1, 3, 1, 3)
        for c, k in enumerate(ORDER):
            u = self.units[k]
            h = QtWidgets.QLabel(u.name)
            h.setStyleSheet("font-weight:bold; color:%s;" % u.cfg["color"])
            h.setAlignment(QtCore.Qt.AlignCenter)
            g.addWidget(h, 2, 3 + c * 3, 1, 3)
        for i in range(7):
            r = i + 3
            rl = QtWidgets.QLabel("J%d" % (i + 1) if i < 6 else "Gripper")
            self.sj_row_labs.append(rl)
            g.addWidget(rl, r, 0)
            for c, k in enumerate(ORDER):
                u = self.units[k]
                bm, bp = QtWidgets.QPushButton("−"), QtWidgets.QPushButton("+")
                for b in (bm, bp):
                    b.setFixedWidth(30)
                    if i < 6:
                        b.setAutoRepeat(True)
                        b.setAutoRepeatDelay(300)
                        b.setAutoRepeatInterval(60)
                lab = QtWidgets.QLabel("-")
                lab.setMinimumWidth(56)
                lab.setStyleSheet("font-family: Consolas, monospace;")
                if i < 6:
                    bm.clicked.connect(lambda _=False, uu=u, j=i: self._seq_jog(uu, j, -1))
                    bp.clicked.connect(lambda _=False, uu=u, j=i: self._seq_jog(uu, j, +1))
                else:
                    bm.setText("Op")
                    bp.setText("Cl")
                    bm.clicked.connect(lambda _=False, uu=u: self.set_gripper(uu, GRIPPER_OPEN_DEG))
                    bp.clicked.connect(lambda _=False, uu=u: self.set_gripper(uu, GRIPPER_CLOSE_DEG))
                g.addWidget(bm, r, 3 + c * 3)
                g.addWidget(lab, r, 4 + c * 3)
                g.addWidget(bp, r, 5 + c * 3)
                self.seq_val[(k, i)] = lab
        self.sjmode.currentIndexChanged.connect(self._sjmode_changed)
        v.addWidget(jg)
        # Step list
        sg = QtWidgets.QGroupBox("Steps (one step = pose of both robots + gripper + motion type)")
        sl = QtWidgets.QGridLayout(sg)
        mrow = QtWidgets.QHBoxLayout()
        mrow.addWidget(QtWidgets.QLabel("When moving to this step:"))
        self.seq_mode = {}
        for k in ORDER:
            u = self.units[k]
            cb = QtWidgets.QComboBox()
            cb.addItem("Joint move (auto avoidance, min torque)", "J")
            cb.addItem("Linear move (Cartesian)", "L")
            cb.setToolTip("Joint: automatically finds waypoints / detour paths\n"
                          "Linear: the gripper tip (TCP) moves in a straight line (orientation interpolated too). No avoidance; blocked points are shown as red dots")
            lab = QtWidgets.QLabel(u.name)
            lab.setStyleSheet("font-weight:bold; color:%s;" % u.cfg["color"])
            mrow.addWidget(lab)
            mrow.addWidget(cb, 1)
            self.seq_mode[k] = cb
        b_mode = QtWidgets.QPushButton("Change motion type of selected step only")
        b_mode.clicked.connect(self.seq_set_mode)
        mrow.addWidget(b_mode)
        sl.addLayout(mrow, 0, 0, 1, 3)
        # Pose copy / paste
        crow = QtWidgets.QHBoxLayout()
        crow.addWidget(QtWidgets.QLabel("Copy pose:"))
        self.copy_who = QtWidgets.QComboBox()
        self.copy_who.addItem("Claude", ("claude",))
        self.copy_who.addItem("ChatGPT", ("gpt",))
        self.copy_who.addItem("Both robots", ("claude", "gpt"))
        crow.addWidget(self.copy_who)
        for t, f, tip in (("Copy", self.seq_copy, "Copy the pose, gripper and motion type of the robot above from the selected step"),
                          ("Paste onto selected step(s)", self.seq_paste, "Replace only that robot\'s part of the selected step(s) (multi-select: Ctrl/Shift) with the copied pose"),
                          ("Paste as new step", self.seq_paste_new, "Add a new step after the selected one: copied robot gets the copied pose, the other keeps the selected step\'s pose"),
                          ("Move robot to that pose", self.seq_paste_live, "Move the real robot (or the on-screen robot in test mode) to the copied pose"),
                          ("Duplicate step", self.seq_duplicate, "Copy the whole selected step and insert it right after")):
            b = QtWidgets.QPushButton(t)
            b.setToolTip(tip)
            b.clicked.connect(f)
            crow.addWidget(b)
        self.copy_lab = QtWidgets.QLabel("(empty)")
        self.copy_lab.setStyleSheet("color:#666;")
        crow.addWidget(self.copy_lab, 1)
        sl.addLayout(crow, 5, 0, 1, 3)
        self.seq_clip = None
        self.seq_list = QtWidgets.QListWidget()
        self.seq_list.setSelectionMode(QtWidgets.QAbstractItemView.ExtendedSelection)
        self.seq_list.setMinimumHeight(110)
        self.seq_list.currentRowChanged.connect(self._seq_row_changed)
        sl.addWidget(self.seq_list, 1, 0, 4, 1)
        btns = [("Add current pose", self.seq_add), ("Overwrite selected", self.seq_overwrite), ("Delete", self.seq_delete),
                ("▲ Up", lambda: self.seq_move(-1)), ("▼ Down", lambda: self.seq_move(+1)),
                ("Go to selected step", self.seq_goto)]
        for n, (t, f) in enumerate(btns):
            b = QtWidgets.QPushButton(t)
            b.clicked.connect(f)
            sl.addWidget(b, 1 + n // 2, 1 + n % 2)
        b_sv = QtWidgets.QPushButton("Save file")
        b_ld = QtWidgets.QPushButton("Load")
        b_sv.clicked.connect(lambda: self._save_seq())
        b_ld.clicked.connect(lambda: self._load_seq())
        sl.addWidget(b_sv, 4, 1)
        sl.addWidget(b_ld, 4, 2)
        sl.setColumnStretch(0, 1)
        v.addWidget(sg)
        # Run
        rg = QtWidgets.QGroupBox("Run sequence")
        f = QtWidgets.QGridLayout(rg)
        f.addWidget(QtWidgets.QLabel("Repeat count"), 0, 0)
        self.seq_cycles = QtWidgets.QSpinBox()
        self.seq_cycles.setRange(0, 9999)
        self.seq_cycles.setValue(3)
        self.seq_cycles.setSpecialValueText("Infinite")
        f.addWidget(self.seq_cycles, 0, 1)
        f.addWidget(QtWidgets.QLabel("Wait after arriving at a step"), 0, 2)
        self.seq_dwell = QtWidgets.QDoubleSpinBox()
        self.seq_dwell.setRange(0.0, 10.0)
        self.seq_dwell.setSingleStep(0.1)
        self.seq_dwell.setValue(0.3)
        self.seq_dwell.setSuffix(" s")
        f.addWidget(self.seq_dwell, 0, 3)
        self.chk_lowtq = QtWidgets.QCheckBox("Prefer low-torque paths + auto collision avoidance")
        self.chk_lowtq.setChecked(True)
        self.chk_lowtq.setEnabled(False)
        f.addWidget(self.chk_lowtq, 1, 0, 1, 4)
        b_chk = QtWidgets.QPushButton("Pre-check paths")
        b_chk.clicked.connect(lambda: self.seq_start(check_only=True))
        b_run = QtWidgets.QPushButton("▶ Start sequence")
        b_run.setStyleSheet("font-weight:bold; background:#2e86de; color:white;")
        b_run.clicked.connect(lambda: self.seq_start())
        b_stop = QtWidgets.QPushButton("Stop")
        b_stop.clicked.connect(self.stop_all)
        b_pv = QtWidgets.QPushButton("Show blocked pose")
        b_pv.setToolTip("Shows both robots\' pose at the last failed point in 3D for 3 s (no commands are sent)")
        b_pv.clicked.connect(self.show_fail_pose)
        f.addWidget(b_chk, 2, 0)
        f.addWidget(b_run, 2, 1, 1, 2)
        f.addWidget(b_stop, 2, 3)
        f.addWidget(b_pv, 3, 0)
        self.seq_lab = QtWidgets.QLabel("Idle")
        self.seq_lab.setWordWrap(True)
        f.addWidget(self.seq_lab, 3, 1, 1, 3)
        v.addWidget(rg)
        v.addStretch(1)
        self.last_fail = None
        return w

    def _build_teach_tab(self):
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)
        self.teach_title = QtWidgets.QLabel("")
        self.teach_title.setStyleSheet("font-weight:bold;")
        v.addWidget(self.teach_title)
        self.teach_labs = {}
        for k, col in (("A", "#f1c40f"), ("B", "#3ec6f0")):
            g = QtWidgets.QGroupBox("Position " + k)
            g.setStyleSheet("QGroupBox{font-weight:bold; color:%s;}" % col)
            gl_ = QtWidgets.QGridLayout(g)
            b_save = QtWidgets.QPushButton("Save %s (current position)" % k)
            b_go = QtWidgets.QPushButton("Go to %s" % k)
            b_save.clicked.connect(lambda _=False, key=k: self.teach_point(key))
            b_go.clicked.connect(lambda _=False, key=k: self.goto_point(key))
            lab = QtWidgets.QLabel("(not saved)")
            lab.setStyleSheet("font-family: Consolas, monospace;")
            lab.setWordWrap(True)
            gl_.addWidget(b_save, 0, 0)
            gl_.addWidget(b_go, 0, 1)
            gl_.addWidget(lab, 1, 0, 1, 2)
            self.teach_labs[k] = lab
            v.addWidget(g)
        g = QtWidgets.QGroupBox("Ready pose")
        gl_ = QtWidgets.QGridLayout(g)
        b_sr = QtWidgets.QPushButton("Save current pose as ready pose")
        b_rr = QtWidgets.QPushButton("Reset to default")
        b_sr.clicked.connect(self.save_ready)
        b_rr.clicked.connect(self.reset_ready)
        self.ready_lab = QtWidgets.QLabel("")
        self.ready_lab.setStyleSheet("font-family: Consolas, monospace;")
        gl_.addWidget(b_sr, 0, 0)
        gl_.addWidget(b_rr, 0, 1)
        gl_.addWidget(self.ready_lab, 1, 0, 1, 2)
        v.addWidget(g)
        g = QtWidgets.QGroupBox("A ↔ B repeat run (selected robot)")
        f = QtWidgets.QFormLayout(g)
        self.move_type = QtWidgets.QComboBox()
        self.move_type.addItems(["Joint interpolation (MoveJ)", "Linear interpolation (MoveL)"])
        f.addRow("Motion type", self.move_type)
        self.cycles = QtWidgets.QSpinBox()
        self.cycles.setRange(0, 9999)
        self.cycles.setValue(3)
        self.cycles.setSpecialValueText("Infinite")
        f.addRow("Repeat count", self.cycles)
        self.dwell = QtWidgets.QDoubleSpinBox()
        self.dwell.setRange(0.0, 10.0)
        self.dwell.setSingleStep(0.1)
        self.dwell.setValue(0.5)
        self.dwell.setSuffix(" s")
        f.addRow("Wait after arrival", self.dwell)
        b_run = QtWidgets.QPushButton("Start A ↔ B repeat")
        b_run.setStyleSheet("font-weight:bold;")
        b_run.clicked.connect(self.run_ab)
        b_stop = QtWidgets.QPushButton("Stop")
        b_stop.clicked.connect(self.stop_all)
        f.addRow(hbox(b_run, b_stop))
        self.prog_lab = QtWidgets.QLabel("Idle")
        f.addRow("Status", self.prog_lab)
        v.addWidget(g)
        b_sv = QtWidgets.QPushButton("Save teaching file")
        b_ld = QtWidgets.QPushButton("Load teaching file")
        b_sv.clicked.connect(lambda: self._save_teach())
        b_ld.clicked.connect(lambda: self._load_teach())
        v.addWidget(hbox(b_sv, b_ld))
        v.addStretch(1)
        return w

    # ------------------------------------------------------------------ basic utilities
    def logmsg(self, s):
        self.log.appendPlainText(time.strftime("[%H:%M:%S] ") + s)

    def speed_dps(self):
        return MAX_JOINT_SPEED_DPS * self.speed.value() / 100.0

    def _bright_changed(self, v):
        self.bright_lab.setText("%d %%" % v)
        if VIEW_SHADER == "sunlight":
            from pyqtgraph.opengl.shaders import getShaderProgram
            getShaderProgram("sunlight")["u_brightness"] = [v / 100.0]
            if getattr(self, "view", None) is not None and self.view.ok:
                self.view.w.update()

    def _radio_changed(self, *_):
        for k, rb in self.radios.items():
            if rb.isChecked():
                self.act = k
        u = self.u
        self._syncing = True
        try:
            self.coll_margin.setValue(u.margin_mm)
            for i in range(6):
                self.t_limits[i].setValue(int(u.torque_limit[i]))
                self.j_names[i].setText("%s\n(CH%d)" % (JOINT_NAMES[i], u.cfg["joints_ch"][i]))
        finally:
            self._syncing = False
        col = u.cfg["color"]
        for lab, txt in ((self.joint_title, "▶ " + u.cfg["title"]), (self.teach_title, "▶ " + u.cfg["title"] + " A·B teaching")):
            lab.setText(txt)
            lab.setStyleSheet("font-weight:bold; color:%s;" % col)
        self.ready_lab.setText(self._ready_text())
        self.prog_lab.setText(u.status)
        self._update_teach_labels()
        self.view.set_active(self.act)
        self.sync_all_widgets()
        self.view_dirty = True

    def _limit_changed(self, i, v):
        if not self._syncing:
            self.u.torque_limit[i] = v
            self.u.ctx.torque_limit[i] = v
            self.view_dirty = True

    def _coll_changed(self, *_):
        p = self.planner
        p.self_check = self.chk_coll.isChecked()
        p.cross_check = self.chk_coll.isChecked() and self.chk_cross.isChecked()
        for u in self.units.values():
            u.coll.floor_check = self.chk_floor.isChecked()
            u.ctx.torque_check = self.chk_torque.isChecked()
            u.ctx.torque_limit = u.torque_limit
        self.plan_cache.clear()
        self.view_dirty = True

    def _margin_changed(self, v):
        """Self-collision margin of the selected robot (per robot: Claude 2 mm, GPT 0.5 mm by default)"""
        if self._syncing:
            return
        self.u.margin_mm = v
        self.u.coll.margin = v / 1000.0
        self.plan_cache.clear()
        self.view_dirty = True

    def _test_changed(self, on):
        if on:
            self.logmsg("Test mode ON: only the GUI moves, nothing is sent to the Arduino.")
        else:
            # the real robot is in the last pose sent -> return the GUI to that pose (avoids sudden jumps)
            self.stop_all()
            for u in self.units.values():
                u.cmd_q = u.real_q.copy()
                u.tgt_q = u.real_q.copy()
                u.cmd_g = u.tgt_g = u.real_g
                u.last_sent = None
            self.sync_all_widgets()
            self.view_dirty = True
            self.logmsg("Test mode OFF: GUI returned to the real robots\' last pose. From now on the real robots move.")
        self._update_status()

    def _update_status(self):
        if self.chk_test.isChecked():
            self.status.setText("🧪 Test mode — only the GUI moves (nothing sent to the Arduino)%s"
                                % ("   |   connected: %s" % self.link.ser.port if self.link.is_open else ""))
            self.status.setStyleSheet("padding:4px; background:#fdebd0; color:#a04000; font-weight:bold;")
        elif self.link.is_open:
            self.status.setText("● Controlling real robots: %s%s" % (self.link.ser.port, "" if self.ready else " (waiting for READY)"))
            self.status.setStyleSheet("padding:4px; background:#d5f5e3; color:#145a32; font-weight:bold;")
        else:
            self.status.setText("Not connected (simulation)")
            self.status.setStyleSheet("padding:4px;")

    def warn(self, text):
        self.coll_lab.setText(text)
        self.coll_lab.setStyleSheet("color:#e74c3c; font-weight:bold;" if text else "")
        if text and text != self._last_warn:
            self.logmsg(text)
            QtWidgets.QApplication.beep()
        self._last_warn = text

    # ------------------------------------------------------------------ checks
    def _pair(self, u, q, g):
        """(qa, ga, qb, gb) with only the pose of u changed"""
        o = self.other(u.key)
        a, b = (u, o) if u.key == "claude" else (o, u)
        qa = q if a is u else a.cmd_q
        qb = q if b is u else b.cmd_q
        ga = u.grip_m(g) if a is u else a.grip_m(a.cmd_g)
        gb = u.grip_m(g) if b is u else b.grip_m(b.cmd_g)
        return qa, ga, qb, gb

    def pose_problem(self, u, q, g=None):
        p = self.planner.check(*self._pair(u, q, u.cmd_g if g is None else g))
        return p[0] if p else ""

    def path_problem(self, u, q_from, q_to, g=None):
        q_from, q_to = np.asarray(q_from, float), np.asarray(q_to, float)
        g = u.cmd_g if g is None else g
        if self.pose_problem(u, q_from, g):          # if already in a problem pose, allow moves that leave it
            return self.pose_problem(u, q_to, g)
        n = max(1, int(np.ceil(np.max(np.abs(q_to - q_from)) / 2.0)))
        for i in range(1, n + 1):
            m = self.pose_problem(u, q_from + (q_to - q_from) * i / n, g)
            if m:
                return m
        return ""

    def set_target_q(self, u, q, source=None):
        q = np.clip(np.asarray(q, float), u.qlo, u.qhi)
        msg = self.path_problem(u, u.cmd_q, q)
        if msg:
            self.warn("⚠ %s — not moving" % msg)
            self.sync_all_widgets()
            return False
        self.warn("")
        u.tgt_q = q
        self.sync_all_widgets(source)
        return True

    def manual_input(self, u):
        if self.seq_run is not None:
            self.stop_seq("Sequence stopped by manual operation.")
        if u.stop_program():
            self.logmsg("Repeat run of %s stopped by manual operation." % u.name)
            if u is self.u:
                self.prog_lab.setText(u.status)

    # ------------------------------------------------------------------ widget sync
    def sync_all_widgets(self, source=None):
        u = self.u
        self._syncing = True
        try:
            for i in range(6):
                if source != ("jslider", i):
                    self.j_sliders[i].setValue(int(round(u.tgt_q[i] * 10)))
                if source != ("jspin", i):
                    self.j_spins[i].setValue(u.tgt_q[i])
            T = u.model.fk(np.radians(u.tgt_q))
            vals = list(T[:3, 3] * 1000.0) + list(np.degrees(matrix_to_rpy(T[:3, :3])))
            for i in range(6):
                if source != ("cslider", i):
                    self.c_sliders[i].setValue(int(round(vals[i] * 10)))
                self.c_labs[i].setText("%.1f %s" % (vals[i], "mm" if i < 3 else "°"))
            self.grip_slider.setValue(int(round(u.tgt_g * 10)))
        finally:
            self._syncing = False

    def _joint_slider(self, i, v):
        if self._syncing:
            return
        self.manual_input(self.u)
        q = self.u.tgt_q.copy()
        q[i] = v / 10.0
        self.set_target_q(self.u, q, ("jslider", i))

    def _joint_spin(self, i, v):
        if self._syncing:
            return
        self.manual_input(self.u)
        q = self.u.tgt_q.copy()
        q[i] = v
        self.set_target_q(self.u, q, ("jspin", i))

    def jog_joint(self, u, i, sign, step):
        self.manual_input(u)
        q = u.tgt_q.copy()
        q[i] += sign * step
        self.set_target_q(u, q)

    # ------------------------------------------------------------------ Cartesian
    def jog_cart(self, k, sign):
        u = self.u
        self.manual_input(u)
        T = u.model.fk(np.radians(u.tgt_q))
        tool = self.frame_combo.currentIndex() == 1
        if k < 3:
            d = np.zeros(3)
            d[k] = sign * self.cstep.currentData() / 1000.0
            if tool:
                d = T[:3, :3] @ d
            T[:3, 3] += d
            pos_only = not self.lock_ori.isChecked()
        else:
            ax = np.zeros(3)
            ax[k - 3] = 1.0
            Rd = rot_axis(ax, math.radians(sign * self.rstep.currentData()))
            T[:3, :3] = T[:3, :3] @ Rd if tool else Rd @ T[:3, :3]
            pos_only = False
        self.solve_and_set(T, pos_only)

    def solve_and_set(self, T, pos_only, source=None):
        u = self.u
        ok, q, ep, er = u.model.ik_robust(T, np.radians(u.tgt_q), position_only=pos_only)
        if ok:
            if not self.set_target_q(u, np.degrees(q), source):
                self.cart_msg.setText("⚠ Not moved because of collision / torque limit")
                self.cart_msg.setStyleSheet("color:#e74c3c;")
                return False
            self.cart_msg.setText("")
            return True
        self.cart_msg.setText("⚠ Unreachable: position error %.1f mm, orientation error %.1f°" % (ep * 1000, math.degrees(er)))
        self.cart_msg.setStyleSheet("color:#e74c3c;")
        return False

    def _cart_slider(self, k, v):
        if self._syncing:
            return
        self.manual_input(self.u)
        vals = [s.value() / 10.0 for s in self.c_sliders]
        T = np.eye(4)
        T[:3, 3] = np.array(vals[:3]) / 1000.0
        T[:3, :3] = rpy_to_matrix(*np.radians(vals[3:]))
        if not self.solve_and_set(T, (k < 3) and not self.lock_ori.isChecked(), ("cslider", k)):
            if not self.c_sliders[k].isSliderDown():
                self.sync_all_widgets()

    # ------------------------------------------------------------------ Gripper
    def _grip_ok(self, u, deg):
        msg = self.pose_problem(u, u.cmd_q, deg)
        if msg and not self.pose_problem(u, u.cmd_q, u.cmd_g):
            self.warn("⚠ %s gripper: %s" % (u.name, msg))
            return False
        return True

    def set_gripper(self, u, deg):
        self.manual_input(u)
        if self._grip_ok(u, float(deg)):
            u.tgt_g = float(deg)
        self.sync_all_widgets()

    def _grip_slider_changed(self, v):
        if self._syncing:
            return
        self.manual_input(self.u)
        if self._grip_ok(self.u, v / 10.0):
            self.u.tgt_g = v / 10.0
        else:
            self.sync_all_widgets()

    # ------------------------------------------------------------------ Home / Ready / Stop
    def _go_both(self, qa, qb, ga, gb, label):
        """Move both robots together (collision-avoiding path, start and arrive at the same time)"""
        ua, ub = self.units["claude"], self.units["gpt"]
        self.stop_all()
        self._clear_fail()
        r = self._plan(ua.cmd_q.copy(), ub.cmd_q.copy(), np.asarray(qa, float), np.asarray(qb, float),
                       ua.cmd_g, ub.cmd_g, label)
        if not r["ok"]:
            self.last_fail = r
            self.view.set_fail(r["point"], r["msg"])
            self.warn("⚠ %s impossible: %s ('Show blocked pose')" % (label, r["msg"]))
            return
        self.seq_run = dict(queue=[("path", r["path"], -1), ("grip", ga, gb)], body=[], back=[],
                            left=0, cycle=1, total=1, cur=None)
        self.seq_lab.setText(label + " - moving")
        self.logmsg("%s: %s" % (label, r["method"]))

    def go_home(self):
        ua, ub = self.units["claude"], self.units["gpt"]
        self._go_both(ua.home, ub.home, GRIPPER_HOME_DEG, GRIPPER_HOME_DEG, "Initial position (both robots)")

    def go_ready(self):
        ua, ub = self.units["claude"], self.units["gpt"]
        self._go_both(ua.ready_q(), ub.ready_q(), ua.cmd_g, ub.cmd_g, "Ready pose (both robots)")

    def save_ready(self):
        self.u.teach["READY"] = [round(float(x), 2) for x in self.u.cmd_q]
        self._save_teach(silent=True)
        self.ready_lab.setText(self._ready_text())

    def reset_ready(self):
        self.u.teach["READY"] = None
        self._save_teach(silent=True)
        self.ready_lab.setText(self._ready_text())

    def _ready_text(self):
        u = self.u
        q = u.ready_q()
        T = u.model.fk(np.radians(q))
        return "Joints: %s%s\nTCP: %.0f, %.0f, %.0f mm" % (", ".join("%.0f" % a for a in q),
                                                        "" if u.teach.get("READY") else " (default)", *(T[:3, 3] * 1000))

    def stop_all(self):
        if self.seq_run is not None:
            self.stop_seq("Stop")
        for u in self.units.values():
            if u.stop_program():
                self.logmsg("%s stopped" % u.name)
            u.tgt_q = u.cmd_q.copy()
            u.tgt_g = u.cmd_g
        self.prog_lab.setText(self.u.status)
        self.sync_all_widgets()

    # ------------------------------------------------------------------ A·B teaching (selected robot)
    def teach_point(self, k):
        u = self.u
        u.teach[k] = {"q": [round(float(x), 2) for x in u.cmd_q], "gripper": round(float(u.cmd_g), 2)}
        self._update_teach_labels()
        self._save_teach(silent=True)
        self.logmsg("%s position %s saved" % (u.name, k))

    def _update_teach_labels(self):
        u = self.u
        marks = {}
        for k in ("A", "B"):
            p = u.teach.get(k)
            if p is None:
                self.teach_labs[k].setText("(not saved)")
                marks[k] = None
                continue
            T = u.model.fk(np.radians(p["q"]))
            g = p["gripper"]
            self.teach_labs[k].setText("Joints: %s\nXYZ: %.1f, %.1f, %.1f mm   gripper %.0f° (%s)" % (
                ", ".join("%.1f" % x for x in p["q"]), *(T[:3, 3] * 1000), g,
                "closed" if abs(g - GRIPPER_CLOSE_DEG) < abs(g - GRIPPER_OPEN_DEG) else "open"))
            marks[k] = (u.M @ T)[:3, 3]
        self.view.set_marks(marks)

    def _save_teach(self, silent=False):
        try:
            with open(TEACH_FILE, "w", encoding="utf-8") as f:
                json.dump({k: u.teach for k, u in self.units.items()}, f, indent=2, ensure_ascii=False)
            if not silent:
                self.logmsg("Saved: " + TEACH_FILE)
        except Exception as e:
            self.logmsg("Failed to save teaching: %s" % e)

    def _load_teach(self, silent=False):
        if not os.path.exists(TEACH_FILE):
            if not silent:
                self.logmsg("No teaching file")
            return
        try:
            with open(TEACH_FILE, encoding="utf-8") as f:
                d = json.load(f)
            for k, u in self.units.items():
                for kk in ("A", "B", "READY"):
                    u.teach[kk] = (d.get(k) or {}).get(kk)
            self._update_teach_labels()
            if not silent:
                self.logmsg("Teaching loaded")
        except Exception as e:
            self.logmsg("Failed to load teaching: %s" % e)

    def _move_actions(self, u, k):
        p = u.teach[k]
        a = ("movel", k) if self.move_type.currentIndex() == 1 else ("movej", np.array(p["q"], float))
        return [a, ("grip", p["gripper"])]

    def goto_point(self, k):
        u = self.u
        if u.teach[k] is None:
            self.logmsg("%s position %s is not saved." % (u.name, k))
            return
        self.manual_input(u)
        u.program = self._move_actions(u, k)
        u.status = "Moving to %s" % k

    def run_ab(self):
        u = self.u
        if u.teach["A"] is None or u.teach["B"] is None:
            QtWidgets.QMessageBox.warning(self, "Teaching", "Save A and B of %s first." % u.name)
            return
        self.manual_input(u)
        dw = self.dwell.value()
        u.loop_cycle = self._move_actions(u, "A") + [("wait", dw)] + self._move_actions(u, "B") + [("wait", dw)]
        n = self.cycles.value()
        u.loop_left = -1 if n == 0 else n
        u.cycle_no = 0
        self.logmsg("%s A↔B repeat started (%s)" % (u.name, "infinite" if n == 0 else "%d times" % n))

    def _plan_movel(self, u, k):
        T0 = u.model.fk(np.radians(u.cmd_q))
        T1 = u.model.fk(np.radians(u.teach[k]["q"]))
        dp = T1[:3, 3] - T0[:3, 3]
        rv = rotvec_from_matrix(T1[:3, :3] @ T0[:3, :3].T)
        n = int(max(np.linalg.norm(dp) / 0.0025, np.linalg.norm(rv) / math.radians(2.0), 1))
        q = np.radians(u.cmd_q)
        path = []
        for i in range(1, n + 1):
            s = i / n
            T = np.eye(4)
            T[:3, 3] = T0[:3, 3] + dp * s
            T[:3, :3] = rot_axis(rv, np.linalg.norm(rv) * s) @ T0[:3, :3] if np.linalg.norm(rv) > 1e-9 else T0[:3, :3]
            ok, q, _, _ = u.model.ik(T, q)
            if not ok:
                return None, "IK failed at %.0f%% of the linear path" % (s * 100)
            prev = path[-1] if path else u.cmd_q
            h = self.path_problem(u, prev, np.degrees(q))
            if h:
                return None, "linear path at %.0f%%: %s" % (s * 100, h)
            path.append(np.degrees(q))
        path.append(np.array(u.teach[k]["q"], float))
        return path, None

    def _start_action(self, u, act):
        kind = act[0]
        if kind == "movej":
            q = np.clip(act[1], u.qlo, u.qhi)
            msg = self.path_problem(u, u.cmd_q, q)
            if msg:
                self._abort(u, "on the joint-move path: " + msg)
                return
            u.tgt_q = q
            u.action = act
        elif kind == "movel":
            path, err = self._plan_movel(u, act[1])
            if path is None:
                self.logmsg("⚠ %s: %s -> moving by joint interpolation instead" % (u.name, err))
                self._start_action(u, ("movej", np.array(u.teach[act[1]]["q"], float)))
                return
            u.action = ["path", path, 0]
            u.tgt_q = path[0]
        elif kind == "grip":
            if not self._grip_ok(u, float(act[1])):
                self._abort(u, "gripper motion impossible")
                return
            u.tgt_g = float(act[1])
            u.action = act
        elif kind == "wait":
            u.action = ("wait", self.clock + act[1])
        if u is self.u:
            self.sync_all_widgets()

    def _abort(self, u, msg):
        u.stop_program()
        u.tgt_q = u.cmd_q.copy()
        u.status = "Stopped (collision)"
        self.warn("⚠ %s: %s — run stopped" % (u.name, msg))

    def _action_done(self, u, arm_done, grip_done):
        a = u.action
        if a is None:
            return True
        if a[0] == "movej":
            return arm_done
        if a[0] == "path":
            if not arm_done:
                return False
            a[2] += 1
            if a[2] >= len(a[1]):
                return True
            u.tgt_q = a[1][a[2]]
            return False
        if a[0] == "grip":
            return grip_done
        if a[0] == "wait":
            return self.clock >= a[1]
        return True

    def _run_program(self, u, arm_done, grip_done):
        if u.action is not None and not self._action_done(u, arm_done, grip_done):
            return
        u.action = None
        if not u.program and u.loop_cycle is not None and u.loop_left != 0:
            u.program = list(u.loop_cycle)
            if u.loop_left > 0:
                u.loop_left -= 1
            u.cycle_no += 1
            u.status = "Cycle %d %s" % (u.cycle_no, "" if u.loop_left < 0 else "(%d left)" % u.loop_left)
        if u.program:
            self._start_action(u, u.program.pop(0))
        elif u.loop_cycle is not None and u.loop_left == 0:
            u.loop_cycle = None
            u.status = "Done"
            self.logmsg("%s repeat run finished" % u.name)
        elif u.status.startswith("Moving"):
            u.status = "Arrived"

    # ------------------------------------------------------------------ Sequence: jog (joint / Cartesian)
    def _sjmode_changed(self, *_):
        cart = self.sjmode.currentIndex() == 1
        names = ["X", "Y", "Z", "Rx", "Ry", "Rz"] if cart else ["J%d" % (i + 1) for i in range(6)]
        for i in range(6):
            self.sj_row_labs[i].setText(names[i])
        self.sj_unit.setText("mm (X·Y·Z) / ° (rotation)" if cart else "°")
        self.view_dirty = True

    def _seq_jog(self, u, i, sign):
        step = self.sjstep.currentData()
        if self.sjmode.currentIndex() == 0:
            self.jog_joint(u, i, sign, step)
            return
        self.manual_input(u)
        T = u.model.fk(np.radians(u.tgt_q))
        if i < 3:
            T[:3, 3][i] += sign * step / 1000.0
        else:
            ax = np.zeros(3)
            ax[i - 3] = 1.0
            T[:3, :3] = rot_axis(ax, math.radians(sign * step)) @ T[:3, :3]
        ok, q, ep, er = u.model.ik_robust(T, np.radians(u.tgt_q), position_only=False)
        if not ok:
            self.warn("⚠ %s unreachable: position error %.1f mm, orientation error %.1f°" % (u.name, ep * 1000, math.degrees(er)))
            return
        self.set_target_q(u, np.degrees(q))

    @staticmethod
    def _tcp(u, q):
        T = u.model.fk(np.radians(q))
        return T[:3, 3] * 1000.0, np.degrees(matrix_to_rpy(T[:3, :3]))

    # ------------------------------------------------------------------ Sequence: editing
    def _cur_step(self, name=None):
        d = {"name": name or "Step %d" % (len(self.seq) + 1)}
        for k, u in self.units.items():
            p, r = self._tcp(u, u.cmd_q)
            d[k] = {"q": [round(float(x), 2) for x in u.cmd_q], "gripper": round(float(u.cmd_g), 2),
                    "mode": self.seq_mode[k].currentData(),
                    "xyz_mm": [round(float(x), 1) for x in p], "rpy_deg": [round(float(x), 1) for x in r]}
        return d

    def _seq_row_changed(self, r):
        self._update_seq_marks()
        if 0 <= r < len(self.seq):
            for k in ORDER:
                cb = self.seq_mode[k]
                cb.blockSignals(True)
                cb.setCurrentIndex(1 if self.seq[r][k].get("mode", "J") == "L" else 0)
                cb.blockSignals(False)

    # ------------------------------------------------------------------ Sequence: pose copy
    def seq_copy(self):
        r = self.seq_list.currentRow()
        if r < 0:
            self.logmsg("Select a step to copy first.")
            return
        who = self.copy_who.currentData()
        self.seq_clip = {k: copy.deepcopy(self.seq[r][k]) for k in who}
        self.copy_lab.setText("Copied: step %d — %s" % (r + 1, " + ".join(self.units[k].name for k in who)))
        self.copy_lab.setStyleSheet("color:#2e86de; font-weight:bold;")

    def _check_steps(self, rows):
        bad = []
        for r in rows:
            s = self.seq[r]
            ua, ub = self.units["claude"], self.units["gpt"]
            p = self.planner.check(np.array(s["claude"]["q"], float), ua.grip_m(s["claude"]["gripper"]),
                                   np.array(s["gpt"]["q"], float), ub.grip_m(s["gpt"]["gripper"]))
            if p:
                s["_fail"] = "Pasted pose problem: " + p[0]
                bad.append(r + 1)
        if bad:
            self.warn("⚠ Step %s: pasted pose has a collision / limit problem (red ✖) — fix it" % ", ".join(map(str, bad)))

    def seq_paste(self):
        if not self.seq_clip:
            self.logmsg("Press 'Copy' first.")
            return
        rows = sorted({i.row() for i in self.seq_list.selectedIndexes()})
        if not rows:
            return
        self._clear_fail()
        for r in rows:
            for k, d in self.seq_clip.items():
                self.seq[r][k] = copy.deepcopy(d)
        self._check_steps(rows)
        self._refresh_seq_list(rows[0])
        self._save_seq(silent=True)
        self.logmsg("Pasted onto step %s: %s pose" % (", ".join(str(r + 1) for r in rows),
                                              " + ".join(self.units[k].name for k in self.seq_clip)))

    def seq_paste_new(self):
        if not self.seq_clip:
            self.logmsg("Press 'Copy' first.")
            return
        r = self.seq_list.currentRow()
        base = copy.deepcopy(self.seq[r]) if r >= 0 else self._cur_step()
        base = {k: v for k, v in base.items() if not k.startswith("_")}
        for k, d in self.seq_clip.items():
            base[k] = copy.deepcopy(d)
        pos = r + 1 if r >= 0 else len(self.seq)
        base["name"] = "Step %d" % (pos + 1)
        self.seq.insert(pos, base)
        self._clear_fail()
        self._check_steps([pos])
        self._refresh_seq_list(pos)
        self._save_seq(silent=True)

    def seq_paste_live(self):
        if not self.seq_clip:
            self.logmsg("Press 'Copy' first.")
            return
        for k, d in self.seq_clip.items():
            u = self.units[k]
            self.manual_input(u)
            if self.set_target_q(u, np.array(d["q"], float)):
                self.set_gripper(u, float(d["gripper"]))

    def seq_duplicate(self):
        r = self.seq_list.currentRow()
        if r < 0:
            return
        s = {k: copy.deepcopy(v) for k, v in self.seq[r].items() if not k.startswith("_")}
        s["name"] = (s["name"] + " copy") if not s["name"].startswith(STEP_PREFIXES) else "Step %d" % (r + 2)
        self.seq.insert(r + 1, s)
        self._clear_fail()
        self._refresh_seq_list(r + 1)
        self._save_seq(silent=True)

    def seq_set_mode(self):
        r = self.seq_list.currentRow()
        if r < 0:
            return
        for k in ORDER:
            self.seq[r][k]["mode"] = self.seq_mode[k].currentData()
        self._clear_fail()
        self._refresh_seq_list(r)
        self._save_seq(silent=True)

    def _refresh_seq_list(self, select=None):
        for i, s in enumerate(self.seq):      # automatic names (Step N) are renumbered in order
            nm = s["name"]
            if nm.startswith(STEP_PREFIXES) and nm.split(" ", 1)[1].isdigit():
                s["name"] = "Step %d" % (i + 1)
        self.seq_list.blockSignals(True)
        self.seq_list.clear()
        for i, s in enumerate(self.seq):
            def gs(g):
                return "close" if abs(g - GRIPPER_CLOSE_DEG) < abs(g - GRIPPER_OPEN_DEG) else "open"
            def desc(k):
                d = s[k]
                if d.get("mode", "J") == "L":
                    p, r = self._tcp(self.units[k], d["q"])
                    return "Linear XYZ %.0f %.0f %.0f RPY %.0f %.0f %.0f | %s" % (*p, *r, gs(d["gripper"]))
                return "Joints %s | %s" % (" ".join("%.0f" % x for x in d["q"]), gs(d["gripper"]))
            txt = "%d. %s   Claude[%s]  ChatGPT[%s]" % (i + 1, s["name"], desc("claude"), desc("gpt"))
            it = QtWidgets.QListWidgetItem(txt)
            if s.get("_fail"):
                it.setForeground(QtGui.QBrush(QtGui.QColor("#c0392b")))
                it.setText("✖ " + txt + "   ← " + s["_fail"])
            self.seq_list.addItem(it)
        self.seq_list.blockSignals(False)
        if select is not None and 0 <= select < len(self.seq):
            self.seq_list.setCurrentRow(select)
        self._update_seq_marks()

    def _update_seq_marks(self):
        pts = []
        for s in self.seq:
            for k, u in self.units.items():
                pts.append((u.M @ u.model.fk(np.radians(s[k]["q"])))[:3, 3])
        self.view.set_seq_marks(pts)

    def _clear_fail(self):
        for s in self.seq:
            s.pop("_fail", None)
        self.last_fail = None
        self.view.set_fail(None)

    def seq_add(self):
        p = self.planner.check(self.units["claude"].cmd_q, self.units["claude"].grip_m(self.units["claude"].cmd_g),
                               self.units["gpt"].cmd_q, self.units["gpt"].grip_m(self.units["gpt"].cmd_g))
        if p:
            self.warn("⚠ Current pose has a problem (%s) — not adding as a step" % p[0])
            return
        row = self.seq_list.currentRow()
        pos = row + 1 if row >= 0 else len(self.seq)
        self.seq.insert(pos, self._cur_step())
        self._clear_fail()
        self._refresh_seq_list(pos)
        self._save_seq(silent=True)

    def seq_overwrite(self):
        r = self.seq_list.currentRow()
        if r < 0:
            return
        self.seq[r] = self._cur_step(self.seq[r]["name"])
        self._clear_fail()
        self._refresh_seq_list(r)
        self._save_seq(silent=True)

    def seq_delete(self):
        r = self.seq_list.currentRow()
        if r < 0:
            return
        del self.seq[r]
        for i, s in enumerate(self.seq):
            if s["name"].startswith(STEP_PREFIXES):
                s["name"] = "Step %d" % (i + 1)
        self._clear_fail()
        self._refresh_seq_list(min(r, len(self.seq) - 1))
        self._save_seq(silent=True)

    def seq_move(self, d):
        r = self.seq_list.currentRow()
        if r < 0 or not (0 <= r + d < len(self.seq)):
            return
        self.seq[r], self.seq[r + d] = self.seq[r + d], self.seq[r]
        self._clear_fail()
        self._refresh_seq_list(r + d)
        self._save_seq(silent=True)

    def _save_seq(self, silent=False):
        try:
            data = [{k: v for k, v in s.items() if not k.startswith("_")} for s in self.seq]
            with open(SEQ_FILE, "w", encoding="utf-8") as f:
                json.dump({"claude_zero": "straight90", "gpt_dir": "unified", "steps": data, "cycles": self.seq_cycles.value(), "dwell": self.seq_dwell.value()},
                          f, indent=2, ensure_ascii=False)
            if not silent:
                self.logmsg("Sequence saved: " + SEQ_FILE)
        except Exception as e:
            self.logmsg("Failed to save sequence: %s" % e)

    def _load_seq(self, silent=False):
        if not os.path.exists(SEQ_FILE):
            if not silent:
                self.logmsg("No sequence file")
            self._refresh_seq_list()
            return
        try:
            with open(SEQ_FILE, encoding="utf-8") as f:
                d = json.load(f)
            self.seq = d.get("steps", [])
            if d.get("claude_zero") != "straight90":
                # old file: the Claude URDF used the 'CAD offset (J3·J5 30 deg)' convention -> +30 deg for the new convention (servo 90 deg = upright)
                for s in self.seq:
                    q = s["claude"]["q"]
                    q[2], q[4] = min(180.0, q[2] + 30.0), min(180.0, q[4] + 30.0)
                    s.get("claude", {}).pop("xyz_mm", None)
                    s.get("claude", {}).pop("rpy_deg", None)
                if self.seq:
                    shutil.copy(SEQ_FILE, SEQ_FILE + ".old_cad_zero.bak")
                    self.logmsg("Old sequence file -> converted Claude J3·J5 to the new zero convention (+30°) (original kept as .bak)")
                    self._save_seq_pending = True
            if d.get("gpt_dir") != "unified":
                # old file: ChatGPT J2·J5 ran opposite to Claude -> same pose in the new direction convention (180 - q)
                for s in self.seq:
                    q = s["gpt"]["q"]
                    q[1], q[4] = 180.0 - q[1], 180.0 - q[4]
                    s["gpt"].pop("xyz_mm", None)
                    s["gpt"].pop("rpy_deg", None)
                if self.seq:
                    shutil.copy(SEQ_FILE, SEQ_FILE + ".old_gpt_dir.bak")
                    self.logmsg("Old sequence file -> converted ChatGPT J2·J5 to the unified joint direction (original kept as .bak)")
                    self._save_seq_pending = True
            self.seq_cycles.setValue(int(d.get("cycles", 3)))
            self.seq_dwell.setValue(float(d.get("dwell", 0.3)))
            self._refresh_seq_list(0 if self.seq else None)
            if getattr(self, "_save_seq_pending", False):
                self._save_seq_pending = False
                self._save_seq(silent=True)
            if not silent:
                self.logmsg("Sequence loaded (%d steps)" % len(self.seq))
        except Exception as e:
            self.logmsg("Failed to load sequence: %s" % e)

    # ------------------------------------------------------------------ Sequence: planning
    def _plan(self, a0, b0, a1, b1, ga_deg, gb_deg, label, modes=("J", "J")):
        key = tuple(np.round(np.concatenate([a0, b0, a1, b1, [ga_deg, gb_deg]]), 1)) + tuple(modes) + (
            self.planner.current_limit,)
        if key in self.plan_cache:
            return self.plan_cache[key]

        def prog(msg):
            self.seq_lab.setText("%s: %s" % (label, msg))
            QtWidgets.QApplication.processEvents()
        ua, ub = self.units["claude"], self.units["gpt"]
        if "L" not in modes:
            r = self.planner.plan(a0, b0, a1, b1, ua.grip_m(ga_deg), ub.grip_m(gb_deg), time_budget=20.0, progress=prog)
        else:
            prog("Computing linear path")
            lines = {}
            for tag, u, q0, q1, m in (("a", ua, a0, a1, modes[0]), ("b", ub, b0, b1, modes[1])):
                lines[tag] = None
                if m == "L":
                    path, err, qf = self._cart_line(u, q0, q1)
                    if path is None:
                        p = (u.M @ u.model.fk(np.radians(qf)))[:3, 3]
                        r = dict(ok=False, msg="%s linear move impossible: %s" % (u.name, err), point=p,
                                 qa=qf if tag == "a" else a0, qb=qf if tag == "b" else b0)
                        self.plan_cache[key] = r
                        return r
                    lines[tag] = path
            r = self.planner.plan_mixed(a0, b0, a1, b1, ua.grip_m(ga_deg), ub.grip_m(gb_deg), lines)
        self.plan_cache[key] = r
        return r

    def _cart_line(self, u, q0, q1):
        """TCP straight line + orientation interpolation path (list of joint angles, start excluded).  On failure: (None, reason, blocked joint angles)"""
        q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
        T0, T1 = u.model.fk(np.radians(q0)), u.model.fk(np.radians(q1))
        dp = T1[:3, 3] - T0[:3, 3]
        rv = rotvec_from_matrix(T1[:3, :3] @ T0[:3, :3].T)
        n = int(max(np.linalg.norm(dp) / 0.0025, np.linalg.norm(rv) / math.radians(2.0), 1))
        q = np.radians(q0)
        path, last = [], q0
        for i in range(1, n + 1):
            s = i / n
            T = np.eye(4)
            T[:3, 3] = T0[:3, 3] + dp * s
            T[:3, :3] = (rot_axis(rv, np.linalg.norm(rv) * s) @ T0[:3, :3]) if np.linalg.norm(rv) > 1e-9 else T0[:3, :3]
            ok, q, _, _ = u.model.ik(T, q)
            qd = np.degrees(q)
            if not ok:
                return None, "unreachable at %.0f%% (IK failed)" % (s * 100), last
            if np.any(qd < u.qlo - 0.5) or np.any(qd > u.qhi + 0.5):
                return None, "joint range exceeded at %.0f%%" % (s * 100), last
            if np.max(np.abs(qd - last)) > 20.0:
                return None, "near a singularity at %.0f%% (joint jumped %.0f° at once)" % (s * 100, np.max(np.abs(qd - last))), last
            path.append(qd)
            last = qd
        if np.max(np.abs(last - q1)) > 5.0:
            return None, "the joint solution at the goal differs from the saved pose (elbow/wrist flip) — switch to a joint move", last
        path[-1] = q1
        return path, None, q1

    def _step_q(self, i):
        s = self.seq[i]
        return (np.array(s["claude"]["q"], float), np.array(s["gpt"]["q"], float),
                float(s["claude"]["gripper"]), float(s["gpt"]["gripper"]))

    def _build_seq_actions(self, start_i=0, only_one=False, check_only=False):
        """Plan all moves in advance. Returns None on failure (shown in the list and 3D)."""
        ua, ub = self.units["claude"], self.units["gpt"]
        self._clear_fail()
        n = len(self.seq)
        idx = [start_i] if only_one else list(range(n))
        trans = []        # (from_desc, a0, b0, ga, gb, step_i)
        a0, b0, ga, gb = ua.cmd_q.copy(), ub.cmd_q.copy(), ua.cmd_g, ub.cmd_g
        for i in idx:
            trans.append(("Current pose", a0, b0, ga, gb, i))
            a0, b0, ga, gb = self._step_q(i)
        loop_back = None
        if not only_one and n > 1:
            loop_back = ("Step %d" % n, a0, b0, ga, gb, idx[0])
        plans = {}
        todo = trans[1:] if not only_one else []
        for i in range(1, len(idx)):
            pa, pb, pga, pgb = self._step_q(idx[i - 1])
            todo[i - 1] = ("Step %d" % (idx[i - 1] + 1), pa, pb, pga, pgb, idx[i])
        all_t = [trans[0]] + todo + ([loop_back] if loop_back else [])
        for tnum, (desc, fa, fb, fga, fgb, ti) in enumerate(all_t):
            ta, tb, tga, tgb = self._step_q(ti)
            label = "%s → Step %d" % (desc, ti + 1)
            modes = (self.seq[ti]["claude"].get("mode", "J"), self.seq[ti]["gpt"].get("mode", "J"))
            r = self._plan(fa, fb, ta, tb, fga, fgb, label, modes)
            if not r["ok"]:
                self.seq[ti]["_fail"] = "%s: %s" % (label, r["msg"])
                self.last_fail = r
                self._refresh_seq_list(ti)
                self.view.set_fail(r["point"], r["msg"])
                self.seq_lab.setText("✖ Impossible: %s — %s" % (label, r["msg"]))
                self.seq_lab.setStyleSheet("color:#c0392b; font-weight:bold;")
                self.logmsg("✖ Sequence path impossible: %s — %s (red dots in 3D, 'Show blocked pose')" % (label, r["msg"]))
                QtWidgets.QApplication.beep()
                return None
            # also check the state after the gripper changes
            gp = self.planner.check(ta, ua.grip_m(tga), tb, ub.grip_m(tgb))
            if gp:
                self.seq[ti]["_fail"] = "after gripper action of step %d: %s" % (ti + 1, gp[0])
                self.last_fail = dict(ok=False, msg=gp[0], point=gp[1], qa=ta, qb=tb)
                self._refresh_seq_list(ti)
                self.view.set_fail(gp[1], gp[0])
                self.seq_lab.setText("✖ Impossible: gripper of step %d — %s" % (ti + 1, gp[0]))
                return None
            plans[tnum] = (r, ti, tga, tgb)
            self.logmsg("Path %s: %s (%d segments)" % (label, r["method"], len(r["path"]) - 1))
        self.seq_lab.setStyleSheet("")
        self._refresh_seq_list(self.seq_list.currentRow())
        if check_only:
            return []
        dw = self.seq_dwell.value()

        def acts(tn):
            r, ti, tga, tgb = plans[tn]
            return [("path", r["path"], ti), ("grip", tga, tgb), ("wait", dw)]
        prefix = acts(0)
        body = []
        for tn in range(1, len(idx)):
            body += acts(tn)
        back = acts(len(all_t) - 1) if loop_back else []
        return prefix, body, back

    def seq_start(self, check_only=False):
        if not self.seq:
            QtWidgets.QMessageBox.information(self, "Sequence", "Add steps first.")
            return
        self.stop_all()
        t = time.time()
        res = self._build_seq_actions(check_only=check_only)
        if res is None:
            return
        if check_only:
            self.seq_lab.setText("✔ All paths feasible (%.1f s)" % (time.time() - t))
            self.logmsg("Sequence path check passed")
            return
        prefix, body, back = res
        n = self.seq_cycles.value()
        self.seq_run = dict(queue=list(prefix) + list(body), body=body, back=back,
                            left=(-1 if n == 0 else n - 1), cycle=1, total=n, cur=None)
        self.seq_lab.setText("Running: cycle 1")
        self.logmsg("Sequence started (%d steps, %s, planning %.1f s)" % (len(self.seq), "infinite" if n == 0 else "%d times" % n, time.time() - t))

    def seq_goto(self):
        r = self.seq_list.currentRow()
        if r < 0:
            return
        self.stop_all()
        res = self._build_seq_actions(start_i=r, only_one=True)
        if res is None:
            return
        prefix, _, _ = res
        self.seq_run = dict(queue=list(prefix), body=[], back=[], left=0, cycle=1, total=1, cur=None)
        self.seq_lab.setText("Moving to step %d" % (r + 1))

    def stop_seq(self, msg=None):
        if self.seq_run is not None:
            self.seq_run = None
            for u in self.units.values():
                u.tgt_q = u.cmd_q.copy()
                u.tgt_g = u.cmd_g
            self.seq_lab.setText("Stopped")
            if msg:
                self.logmsg(msg)

    def show_fail_pose(self):
        if self.last_fail is None:
            self.logmsg("No failed point to show.")
            return
        self.preview = (np.asarray(self.last_fail["qa"]), np.asarray(self.last_fail["qb"]))
        self.preview_until = time.time() + 3.0
        self.view.set_fail(self.last_fail["point"], self.last_fail["msg"])
        self.view_dirty = True

    # ------------------------------------------------------------------ Sequence: run (two robots synchronized)
    def _seq_tick(self, dt):
        R = self.seq_run
        ua, ub = self.units["claude"], self.units["gpt"]
        if R["cur"] is None:
            if not R["queue"]:
                if R["left"] != 0 and R["body"]:
                    if R["left"] > 0:
                        R["left"] -= 1
                    R["cycle"] += 1
                    R["queue"] = list(R["back"]) + list(R["body"])
                    self.seq_lab.setText("Running: cycle %d%s" % (R["cycle"], "" if R["total"] == 0 else " / %d" % R["total"]))
                else:
                    self.seq_run = None
                    self.seq_lab.setText("✔ Done")
                    self.logmsg("Sequence finished")
                    return
            a = R["queue"].pop(0)
            if a[0] == "path":
                R["cur"] = dict(kind="path", pts=a[1], k=0, u=0.0, step=a[2])
                if a[2] >= 0:
                    self.seq_list.setCurrentRow(a[2])
            elif a[0] == "grip":
                ua.tgt_g, ub.tgt_g = a[1], a[2]
                R["cur"] = dict(kind="grip")
            else:
                R["cur"] = dict(kind="wait", until=self.clock + a[1])
        c = R["cur"]
        if c["kind"] == "path":
            pts = c["pts"]
            while c["k"] < len(pts) - 1:
                (a0, b0), (a1, b1) = pts[c["k"]], pts[c["k"] + 1]
                L = max(np.max(np.abs(a1 - a0)), np.max(np.abs(b1 - b0)), 1e-6)
                c["u"] += self.speed_dps() * dt / L
                if c["u"] >= 1.0:
                    c["k"] += 1
                    c["u"] = 0.0
                    dt = 0.0
                    if c["k"] >= len(pts) - 1:
                        ua.tgt_q, ub.tgt_q = np.array(a1, float), np.array(b1, float)
                        break
                    continue
                s = c["u"]
                ua.tgt_q, ub.tgt_q = a0 + (a1 - a0) * s, b0 + (b1 - b0) * s
                break
            if c["k"] >= len(pts) - 1:
                R["cur"] = None
        elif c["kind"] == "grip":
            if abs(ua.cmd_g - ua.tgt_g) < 1e-6 and abs(ub.cmd_g - ub.tgt_g) < 1e-6:
                R["cur"] = None
        elif self.clock >= c["until"]:
            R["cur"] = None

    # ------------------------------------------------------------------ Connection
    def refresh_ports(self):
        self.port_combo.clear()
        for dev, desc in SerialLink.list_ports():
            self.port_combo.addItem("%s  (%s)" % (dev, desc), dev)
        if self.port_combo.count() == 0:
            self.port_combo.addItem("(no ports)", None)

    def toggle_connect(self):
        if self.link.is_open:
            self.link.close()
            self.ready = False
            self.btn_conn.setText("Connect")
            self.logmsg("Disconnect")
            self._update_status()
            return
        port = self.port_combo.currentData()
        if not port:
            self.logmsg("No port selected.")
            return
        try:
            self.link.open(port)
        except Exception as e:
            QtWidgets.QMessageBox.critical(self, "Connection failed", str(e))
            return
        # the Arduino resets when the port opens and puts 14 channels to 90 deg
        for u in self.units.values():
            u.real_q = np.full(6, 90.0)
            u.real_g = 90.0
            u.last_sent = None
        if not self.chk_test.isChecked():
            self.stop_all()
            for u in self.units.values():
                u.cmd_q = u.real_q.copy()
                u.tgt_q = u.real_q.copy()
                u.cmd_g = u.tgt_g = u.real_g
            self.sync_all_widgets()
            self.view_dirty = True
        self.ready = False
        self.ready_deadline = time.time() + BOOT_WAIT_S
        self.btn_conn.setText("Disconnect")
        self.logmsg("%s opened, waiting for READY (on boot 14 channels go to 90° one every 0.6 s — about 9 s)" % port)
        self._update_status()

    def _poll_serial(self):
        while True:
            try:
                line = self.link.rx.get_nowait()
            except queue.Empty:
                break
            if line.startswith("!ERR"):
                self.logmsg("Serial error: " + line[5:])
                self.link.close()
                self.ready = False
                self.btn_conn.setText("Connect")
                self._update_status()
                continue
            self.logmsg("Arduino: " + line)
            if "READY" in line:
                self.ready = True
                self._update_status()
        if self.link.is_open and not self.ready and time.time() > self.ready_deadline:
            self.ready = True
            self.logmsg("No READY reply — starting to send anyway.")
            self._update_status()

    # ------------------------------------------------------------------ periodic loop
    def tick(self):
        dt = 1.0 / CONTROL_HZ
        self.clock += dt
        self._tick_n += 1
        self._poll_serial()
        v = self.speed_dps()
        # current limit: set the speed ratio from the estimated current if moving at full speed this tick
        want = self._wanted_motion(dt, v)
        for k, u in self.units.items():
            dq, dg = want[k]
            if np.max(np.abs(dq)) > 1e-9 or abs(dg) > 1e-9:
                u.ramp = min(1.0, u.ramp + dt / RAMP_S)
            else:
                u.ramp = RAMP_MIN
        s_pow, I0, slope = self._power_scale(want, dt)
        sc = {k: min(s_pow, u.ramp) for k, u in self.units.items()}
        if self.seq_run is not None:
            s_seq = min(sc.values())
            sc = {k: s_seq for k in sc}
            self._seq_tick(dt * s_seq)
        self._show_power(I0 + max(0.0, max(sc.values()) * slope), s_pow)

        ua, ub = self.units["claude"], self.units["gpt"]
        prev = {k: (u.cmd_q.copy(), u.cmd_g) for k, u in self.units.items()}
        done = {}
        for k, u in self.units.items():
            if self.seq_run is not None:
                # sequence: the target is already an interpolated path point, so follow it directly (speed is limited by path progress)
                new_q, arm_done = step_toward(u.cmd_q, u.tgt_q, v * dt * 1.2 * sc[k] + 1e-6)
            else:
                new_q, arm_done = step_toward(u.cmd_q, u.tgt_q, v * dt * sc[k])
            g, grip_done = step_toward(np.array([u.cmd_g]), np.array([u.tgt_g]), GRIPPER_SPEED_DPS * dt * sc[k])
            u.cmd_q, u.cmd_g = new_q, float(g[0])
            done[k] = (arm_done, grip_done)
        moved = any(not np.allclose(prev[k][0], u.cmd_q) or prev[k][1] != u.cmd_g for k, u in self.units.items())
        # final safety check (every 3 ticks, since sequence paths were pre-checked)
        if moved and (self.seq_run is None or self._tick_n % 3 == 0):
            p = self.planner.check(ua.cmd_q, ua.grip_m(ua.cmd_g), ub.cmd_q, ub.grip_m(ub.cmd_g))
            if p and not self.planner.check(prev["claude"][0], ua.grip_m(prev["claude"][1]),
                                             prev["gpt"][0], ub.grip_m(prev["gpt"][1])):
                if self.seq_run is not None:
                    self.stop_seq()
                for k, u in self.units.items():
                    u.stop_program()
                    u.cmd_q, u.cmd_g = prev[k][0], prev[k][1]
                    u.tgt_q, u.tgt_g = u.cmd_q.copy(), u.cmd_g
                    done[k] = (True, True)
                self.sync_all_widgets()
                self.view.set_fail(p[1], p[0])
                self.warn("⚠ Stopped: %s" % p[0])
        if self.seq_run is None:
            for k, u in self.units.items():
                self._run_program(u, *done[k])
            self.prog_lab.setText(self.u.status)
        if moved:
            self.view_dirty = True
            if self.u.action is not None or self.seq_run is not None:
                self.sync_all_widgets()

        # send
        if self.link.is_open and self.ready and not self.chk_test.isChecked():
            for u in self.units.values():
                vals = tuple(round(a, 1) for a in list(u.servo(u.cmd_q)) + [float(np.clip(u.cmd_g, 0, 180))])
                if vals != u.last_sent:
                    try:
                        self.link.send_line(u.cfg["cmd"] + "," + ",".join("%.1f" % a for a in vals))
                        u.last_sent = vals
                        u.real_q, u.real_g = u.cmd_q.copy(), u.cmd_g
                    except Exception as e:
                        self.logmsg("Send failed: %s" % e)
                        self.link.close()
                        self.btn_conn.setText("Connect")
                        self._update_status()
                        break

        if self.preview is not None and time.time() > self.preview_until:
            self.preview = None
            self.view_dirty = True
        if self.view_dirty:
            self.view_dirty = False
            self._refresh_view()

    # ------------------------------------------------------------------ current limit
    def _seq_segment(self):
        R = self.seq_run
        c = R["cur"]
        if c is None:
            if not R["queue"] or R["queue"][0][0] != "path":
                return None
            pts, k = R["queue"][0][1], 0
        elif c["kind"] == "path":
            pts, k = c["pts"], c["k"]
        else:
            return None
        if k >= len(pts) - 1:
            return None
        (a0, b0), (a1, b1) = pts[k], pts[k + 1]
        L = max(np.max(np.abs(a1 - a0)), np.max(np.abs(b1 - b0)), 1e-6)
        return {"claude": (a0, a1), "gpt": (b0, b1), "L": L}

    def _wanted_motion(self, dt, v):
        """Amount to move this tick at full speed (speed slider) {key: (dq[deg] x6, dg[deg])}"""
        seg = self._seq_segment() if self.seq_run is not None else None
        out = {}
        for k, u in self.units.items():
            if self.seq_run is not None:
                dq = np.zeros(6)
                if seg is not None:
                    a0, a1 = seg[k]
                    dq = (np.asarray(a1) - np.asarray(a0)) * (v * dt / seg["L"])
            else:
                dq = step_toward(u.cmd_q, u.tgt_q, v * dt)[0] - u.cmd_q
            dg = float(step_toward(np.array([u.cmd_g]), np.array([u.tgt_g]), GRIPPER_SPEED_DPS * dt)[0][0]) - u.cmd_g
            out[k] = (dq, dg)
        return out

    def _power_scale(self, want, dt):
        """(speed ratio s, current held now I0, extra current at s=1) — I(s) = I0 + s*slope <= limit"""
        S0 = S1 = R = 0.0
        for k, u in self.units.items():
            dq, dg = want[k]
            t0 = u.ctx.torques(u.cmd_q, u.grip_m(u.cmd_g))
            S0 += PB.joint_static(t0).sum() + PB.grip_static(u.cmd_g, GRIPPER_CLOSE_DEG)
            if np.max(np.abs(dq)) > 1e-9 or abs(dg) > 1e-9:
                t1 = u.ctx.torques(u.cmd_q + dq, u.grip_m(u.cmd_g + dg))
                S1 += PB.joint_static(t1).sum() + PB.grip_static(u.cmd_g + dg, GRIPPER_CLOSE_DEG)
                R += PB.joint_run(dq / dt).sum() + PB.grip_run(dg / dt)
            else:
                S1 += PB.joint_static(t0).sum() + PB.grip_static(u.cmd_g, GRIPPER_CLOSE_DEG)
        slope = (S1 - S0) + R
        if not self.chk_power.isChecked():
            return 1.0, S0, slope
        return PB.solve_scale(S0, S1, R, self.power_limit.value()), S0, slope

    def _show_power(self, I, s):
        now = self.clock
        self._pw_hist.append((now, I))
        while self._pw_hist and self._pw_hist[0][0] < now - 1.0:
            self._pw_hist.pop(0)
        if self._tick_n % 5:
            return
        peak = max(x[1] for x in self._pw_hist)
        lim = self.power_limit.value()
        on = self.chk_power.isChecked()
        txt = "Est. %4.1f A (1 s peak %4.1f)" % (I, peak)
        if on and s < 0.999:
            txt += " · speed limited to %d%%" % int(s * 100)
        r = peak / lim
        col = "#27ae60" if r < 0.75 else ("#e67e22" if r <= 1.0 else "#e74c3c")
        self.power_lab.setText(txt)
        self.power_lab.setStyleSheet("font-family: Consolas, monospace; font-weight:bold; color:%s;" % col)

    def _refresh_view(self):
        ua, ub = self.units["claude"], self.units["gpt"]
        qs = {"claude": ua.cmd_q, "gpt": ub.cmd_q}
        if self.preview is not None:
            qs = {"claude": self.preview[0], "gpt": self.preview[1]}
        for k, u in self.units.items():
            self.view.update_pose(k, qs[k], u.grip_m(u.cmd_g))
        # highlight collisions (current-pose collisions are red even if the check is off)
        hl = {"claude": set(), "gpt": set()}
        for k, u in self.units.items():
            en = u.coll.enabled
            u.coll.enabled = True
            for pr in u.coll.check(qs[k], u.grip_m(u.cmd_g), first_only=False):
                hl[k] |= {x for x in pr if x != "floor"}
            u.coll.enabled = en
        from robot_collision import cross_check
        for ga, gb in cross_check(ua.coll, ua.M, qs["claude"], ua.grip_m(ua.cmd_g), ub.coll, ub.M, qs["gpt"],
                                  ub.grip_m(ub.cmd_g), self.planner.cross_margin, first_only=False):
            hl["claude"].add(ga)
            hl["gpt"].add(gb)
        for k, u in self.units.items():
            if hl[k] != u.hl:
                self.view.set_highlight(k, hl[k])
                u.hl = hl[k]
        u = self.u
        tq = np.abs(u.model.gravity_torques(np.radians(u.cmd_q), u.grip_m(u.cmd_g))) / KGCM
        sv = u.servo(u.cmd_q)
        for i in range(6):
            self.j_servo_labs[i].setText("Servo %.1f°" % sv[i])
            r = tq[i] / u.torque_limit[i]
            col = "#27ae60" if r < 0.7 else ("#e67e22" if r < 1.0 else "#e74c3c")
            self.t_labs[i].setText("%5.1f kg·cm" % tq[i])
            self.t_labs[i].setStyleSheet("font-family: Consolas, monospace; font-weight:bold; color:%s;" % col)
        lines = []
        for k, uu in self.units.items():
            T = uu.model.fk(np.radians(uu.cmd_q))
            lines.append("%s%s TCP %7.1f %7.1f %7.1f mm | servo %s | gripper %.0f°" % (
                "▶" if k == self.act else " ", uu.name, *(T[:3, 3] * 1000),
                " ".join("%5.1f" % a for a in uu.servo(uu.cmd_q)), uu.cmd_g))
            if self.sjmode.currentIndex() == 1:
                p, r = self._tcp(uu, uu.cmd_q)
                vals = ["%.1f" % x for x in p] + ["%.1f°" % x for x in r]
            else:
                vals = ["%.1f°" % x for x in uu.cmd_q]
            for i in range(7):
                self.seq_val[(k, i)].setText(vals[i] if i < 6 else "%.1f°" % uu.cmd_g)
        self.pose_label.setText("\n".join(lines))
        self.grip_lab.setText("%.1f° (gap %.0f mm)" % (u.cmd_g, gripper_gap_mm(u.cmd_g, u.model.gripper_limits[1])))

    def closeEvent(self, ev):
        self.link.close()
        super().closeEvent(ev)


def main():
    app = QtWidgets.QApplication(sys.argv)
    w = MainWindow()
    w.show()
    w._update_status()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
