# -*- coding: utf-8 -*-
"""
dual_gui.py  —  듀얼 6축 로봇 + 그리퍼 GUI 제어기 (클로드 = ASM_RobotArm6, 지피티 = R6_MarkedGussets)
Python(PyQt5 + pyqtgraph) -> USB 시리얼 -> Arduino -> PCA9685 1장 -> MG996R x12 + SG90 x2

  - base.stl 공통 베이스 위에 두 로봇을 실제 고정 위치로 배치한 3D 뷰 (로봇끼리 충돌 검사 포함)
  - 오른쪽 제어기 대상은 라디오 버튼으로 선택 (조인트 / XYZ·RPY / A·B 티칭 은 선택한 로봇)
  - 시퀀스 모드: 한 단계 = 두 로봇의 관절 + 그리퍼. 원하는 횟수만큼 반복.
      단계 사이 경로는 자동 계획: 충돌(자기·바닥·로봇끼리)을 피하면서 중력 토크가 작은 경로를 고름.
      피할 수 없으면 막힌 단계/지점을 목록과 3D 에 빨간색으로 표시하고 실행하지 않음.
  - 테스트 모드: GUI 만 움직이고 아두이노로는 보내지 않음 (기본 켜짐)
채널: 클로드 J1~J6 = CH0,1,2,7,4,8, 그리퍼 CH6 / 지피티 J1~J6 = CH10~15, 그리퍼 CH9  (dual_layout.py)
실행:  python dual_gui.py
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
# 설정
# ===========================================================================
HERE = os.path.dirname(os.path.abspath(__file__))
TEACH_FILE = os.path.join(HERE, "dual_teach.json")
SEQ_FILE = os.path.join(HERE, "sequence.json")
BAUDRATE = 115200
CONTROL_HZ = 50
MAX_JOINT_SPEED_DPS = 180.0
DEFAULT_SPEED_PCT = 30
TORQUE_LIMIT_KGCM = 10
POWER_LIMIT_A = 9.0                 # 서보 전원 전류 한도 (5 V 10 A 전원 -> 9 A)
RAMP_S = 0.30                       # 출발할 때 0.3 s 동안 속도를 서서히 올림 (기동 돌입 전류 완화)
RAMP_MIN = 0.15
BOOT_WAIT_S = 12.0                  # 펌웨어가 14채널을 0.6 s 간격으로 하나씩 90° 로 두는 시간
KGCM = 0.0980665
GRIPPER_HOME_DEG = 90.0
GRIPPER_OPEN_DEG = 45.0             # LSC 그리퍼와 동일 (두 로봇 같은 그리퍼 모듈)
GRIPPER_CLOSE_DEG = 130.0
GRIPPER_SPEED_DPS = 120.0
PINION_RAD_PER_M = 1.0 / 0.017333333333333333
MESH_SIMPLIFY_M = 0.0015
JOINT_NAMES = ["J1 베이스", "J2 어깨", "J3 팔꿈치", "J4 손목1", "J5 손목2", "J6 손목3"]
ORDER = ["claude", "gpt"]

# ---------------------------------------------------------------- 햇빛 셰이더 (밝기 슬라이더)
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
        print("sunlight shader 사용 불가:", _e)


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
# 시리얼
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
# 로봇 1대 상태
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
        self.real_q = np.full(6, 90.0)          # 실제 로봇에 마지막으로 보낸 값 (부팅 시 90°)
        self.real_g = 90.0
        self.last_sent = None
        self.torque_limit = np.full(6, float(TORQUE_LIMIT_KGCM))
        self.margin_mm = cfg["margin_mm"]
        self.teach = {"A": None, "B": None, "READY": None}
        # A·B 티칭/홈/예비 이동 프로그램
        self.program, self.action = [], None
        self.loop_left, self.loop_cycle, self.cycle_no = 0, None, 0
        self.status = "대기 중"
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
        self.status = "대기 중"
        return was


# ===========================================================================
# 3D 뷰 (공통 베이스 + 두 로봇)
# ===========================================================================
class DualView(QtWidgets.QWidget):
    def __init__(self, units, parent=None):
        super().__init__(parent)
        self.units = units
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        self.ok = HAS_GL
        if not HAS_GL:
            lab = QtWidgets.QLabel("3D 뷰를 사용할 수 없습니다.\npip install PyOpenGL\n\n" + _GL_ERR)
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
        # 공통 베이스 판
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
        # 티칭 점 (선택한 로봇 A/B), 시퀀스 점, 실패 지점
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

    # ------------------------------------------------------------------ 명판 (책상 위 삼각 명패)
    PLATE_W, PLATE_D, PLATE_H = 0.120, 0.034, 0.030     # 폭, 바닥 깊이, 높이 [m]

    @staticmethod
    def _plate_image(title, sub, active):
        W, H = 960, 360
        img = QtGui.QImage(W, H, QtGui.QImage.Format_RGBA8888)
        p = QtGui.QPainter(img)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        p.setRenderHint(QtGui.QPainter.TextAntialiasing)
        # 황동 판 (세로 그라데이션) + 테두리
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
        # 이름 (각인 느낌: 밝은 그림자 + 어두운 글씨)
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
        return arr[::-1].transpose(1, 0, 2).copy(), W, H      # GLImageItem: data[x, y], y 는 아래->위

    def _nameplate(self, u):
        Wm, D, Hh = self.PLATE_W, self.PLATE_D, self.PLATE_H
        cx, y0 = u.M[0, 3], -0.105                      # 로봇 앞 책상 위 (판 앞쪽 가장자리 바깥)
        x0, x1, yb = cx - Wm / 2, cx + Wm / 2, y0 + D
        # 눕힌 삼각기둥: 앞면이 비스듬히 위를 봄, 뒷면은 수직
        P = {"fb": (y0, 0.0), "bb": (yb, 0.0), "bt": (yb, Hh)}
        def v(x, k):
            return [x, P[k][0], P[k][1]]
        tris = []
        def quad(a, b, c, d):
            tris.extend([[a, b, c], [a, c, d]])
        quad(v(x0, "fb"), v(x1, "fb"), v(x1, "bt"), v(x0, "bt"))      # 앞 경사면
        quad(v(x0, "bb"), v(x0, "bt"), v(x1, "bt"), v(x1, "bb"))      # 뒷면
        quad(v(x0, "fb"), v(x0, "bb"), v(x1, "bb"), v(x1, "fb"))      # 바닥
        tris.append([v(x0, "fb"), v(x0, "bt"), v(x0, "bb")])           # 옆면
        tris.append([v(x1, "fb"), v(x1, "bb"), v(x1, "bt")])
        body = gl.GLMeshItem(meshdata=gl.MeshData(vertexes=np.array(tris, float)), smooth=False,
                             shader=VIEW_SHADER, color=(0.30, 0.17, 0.09, 1.0), glOptions="opaque")
        self.w.addItem(body)
        # 앞 경사면의 황동 이름판 (테두리 남기고)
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
            n = np.array([0.0, -math.sin(a), math.cos(a)]) * 0.0004  # 면에서 살짝 띄움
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
# 메인 윈도우
# ===========================================================================
class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("듀얼 6축 로봇 제어기 — Claude (ASM_RobotArm6) · ChatGPT (Codex) (R6_MarkedGussets)  (Arduino · PCA9685)")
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
        # 시퀀스
        self.seq = []                  # [{"name", "claude": {"q","g"}, "gpt": {...}}]
        self.seq_run = None            # 실행 상태 dict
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
            # 화면이 낮아도 위젯이 찌그러지지 않게 (넘치면 스크롤)
            sa = QtWidgets.QScrollArea()
            sa.setWidgetResizable(True)
            sa.setFrameShape(QtWidgets.QFrame.NoFrame)
            sa.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
            sa.setWidget(wd)
            return sa
        self.tabs.addTab(scroll(self._build_joint_tab()), "조인트")
        self.tabs.addTab(scroll(self._build_cart_tab()), "XYZ / RPY")
        self.tabs.addTab(scroll(self._build_seq_tab()), "시퀀스")
        self.tabs.addTab(scroll(self._build_teach_tab()), "A·B 티칭")
        right.addWidget(self.tabs, 1)
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumHeight(100)
        right.addWidget(self.log)
        for rb in self.radios.values():
            rb.toggled.connect(self._radio_changed)

    def _build_select_group(self):
        g = QtWidgets.QGroupBox("제어 대상 로봇")
        l = QtWidgets.QHBoxLayout(g)
        self.radios = {}
        for k in ORDER:
            u = self.units[k]
            chs = u.cfg["joints_ch"]
            ch_txt = ("CH%d~%d" % (chs[0], chs[-1]) if chs == list(range(chs[0], chs[0] + 6))
                      else "CH" + ",".join(str(c) for c in chs))
            rb = QtWidgets.QRadioButton("%s   (J1~J6 = %s, 그리퍼 CH%d)" % (u.cfg["title"], ch_txt, u.cfg["grip_ch"]))
            rb.setStyleSheet("font-weight:bold; color:%s;" % u.cfg["color"])
            l.addWidget(rb)
            self.radios[k] = rb
        self.radios["claude"].setChecked(True)          # 연결은 UI 를 다 만든 뒤 (_build_ui 끝)
        return g

    def _build_conn_group(self):
        g = QtWidgets.QGroupBox("연결")
        l = QtWidgets.QHBoxLayout(g)
        self.port_combo = QtWidgets.QComboBox()
        self.port_combo.setMinimumWidth(170)
        b_ref = QtWidgets.QPushButton("새로고침")
        b_ref.clicked.connect(self.refresh_ports)
        self.btn_conn = QtWidgets.QPushButton("연결")
        self.btn_conn.clicked.connect(self.toggle_connect)
        self.chk_test = QtWidgets.QCheckBox("테스트 모드 (GUI만)")
        self.chk_test.setChecked(True)
        self.chk_test.setToolTip("켜져 있으면 아두이노로 아무것도 보내지 않습니다. 실제 로봇은 마지막 자세에 그대로 있습니다.")
        self.chk_test.setStyleSheet("font-weight:bold; color:#d35400;")
        self.chk_test.toggled.connect(self._test_changed)
        l.addWidget(QtWidgets.QLabel("포트"))
        l.addWidget(self.port_combo, 1)
        l.addWidget(b_ref)
        l.addWidget(self.btn_conn)
        l.addWidget(self.chk_test)
        if not HAS_SERIAL:
            self.btn_conn.setEnabled(False)
        return g

    def _build_common_group(self):
        g = QtWidgets.QGroupBox("공통 (선택한 로봇)")
        grid = QtWidgets.QGridLayout(g)
        b_home = QtWidgets.QPushButton("초기 위치 (두 로봇, 직립)")
        b_home.clicked.connect(self.go_home)
        b_ready = QtWidgets.QPushButton("예비 자세 (두 로봇, 조그용)")
        b_ready.setStyleSheet("font-weight:bold;")
        b_ready.clicked.connect(self.go_ready)
        b_stop = QtWidgets.QPushButton("정지 (두 로봇)")
        b_stop.setStyleSheet("background:#c0392b; color:white; font-weight:bold;")
        b_stop.clicked.connect(self.stop_all)
        grid.addWidget(b_home, 0, 0)
        grid.addWidget(b_ready, 0, 1)
        grid.addWidget(b_stop, 0, 2, 1, 2)
        grid.addWidget(QtWidgets.QLabel("속도"), 1, 0)
        self.speed = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.speed.setRange(5, 100)
        self.speed.setValue(DEFAULT_SPEED_PCT)
        self.speed_lab = QtWidgets.QLabel()
        self.speed.valueChanged.connect(lambda v: self.speed_lab.setText("%d %%  (%.0f °/s)" % (v, MAX_JOINT_SPEED_DPS * v / 100)))
        self.speed.valueChanged.emit(self.speed.value())
        grid.addWidget(self.speed, 1, 1, 1, 2)
        grid.addWidget(self.speed_lab, 1, 3)
        grid.addWidget(QtWidgets.QLabel("그리퍼"), 2, 0)
        b_open = QtWidgets.QPushButton("열기")
        b_close = QtWidgets.QPushButton("닫기")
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
        grid.addWidget(QtWidgets.QLabel("  서보각"), 3, 0)
        grid.addWidget(self.grip_slider, 3, 1, 1, 3)
        self.chk_coll = QtWidgets.QCheckBox("충돌 검사")
        self.chk_coll.setChecked(True)
        self.chk_floor = QtWidgets.QCheckBox("바닥")
        self.chk_floor.setChecked(True)
        self.chk_cross = QtWidgets.QCheckBox("로봇끼리")
        self.chk_cross.setChecked(True)
        self.coll_margin = QtWidgets.QDoubleSpinBox()
        self.coll_margin.setRange(0.0, 20.0)
        self.coll_margin.setSingleStep(0.5)
        self.coll_margin.setSuffix(" mm 여유")
        for w_ in (self.chk_coll, self.chk_floor, self.chk_cross):
            w_.toggled.connect(self._coll_changed)
        self.coll_margin.valueChanged.connect(self._margin_changed)
        grid.addWidget(hbox(self.chk_coll, self.chk_floor, self.chk_cross, self.coll_margin, 1), 4, 0, 1, 4)
        self.coll_lab = QtWidgets.QLabel("")
        self.coll_lab.setWordWrap(True)
        grid.addWidget(self.coll_lab, 5, 0, 1, 4)
        grid.addWidget(QtWidgets.QLabel("3D 밝기"), 6, 0)
        self.bright = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.bright.setRange(30, 150)
        self.bright.setValue(int(VIEW_BRIGHTNESS * 100))
        self.bright_lab = QtWidgets.QLabel()
        self.bright.valueChanged.connect(self._bright_changed)
        grid.addWidget(self.bright, 6, 1, 1, 2)
        grid.addWidget(self.bright_lab, 6, 3)
        self._bright_changed(self.bright.value())
        # 전원 전류 제한 (두 로봇 + 그리퍼 합계, 추정값)
        self.chk_power = QtWidgets.QCheckBox("전류 제한")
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
        grid.addWidget(QtWidgets.QLabel("조그 간격"), 0, 0)
        self.jstep = QtWidgets.QComboBox()
        for s in ["0.5", "1", "2", "5", "10"]:
            self.jstep.addItem(s + " °", float(s))
        self.jstep.setCurrentIndex(1)
        grid.addWidget(self.jstep, 0, 1, 1, 2)
        self.joint_title = QtWidgets.QLabel("")
        self.joint_title.setStyleSheet("font-weight:bold;")
        grid.addWidget(self.joint_title, 0, 3, 1, 3)
        for c, t in ((6, "예상 토크"), (7, "토크 제한")):
            h = QtWidgets.QLabel(t)
            h.setStyleSheet("color: gray;")
            grid.addWidget(h, 0, c)
        self.chk_torque = QtWidgets.QCheckBox("토크 제한 사용")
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
        opt.addWidget(QtWidgets.QLabel("조그 좌표계"), 0, 0)
        self.frame_combo = QtWidgets.QComboBox()
        self.frame_combo.addItems(["베이스 (선택한 로봇 기준)", "툴(TCP)"])
        opt.addWidget(self.frame_combo, 0, 1)
        self.lock_ori = QtWidgets.QCheckBox("XYZ 이동 시 자세(RPY) 유지")
        self.lock_ori.setChecked(True)
        opt.addWidget(self.lock_ori, 0, 2, 1, 2)
        opt.addWidget(QtWidgets.QLabel("이동 간격"), 1, 0)
        self.cstep = QtWidgets.QComboBox()
        for s in ["1", "2", "5", "10", "20"]:
            self.cstep.addItem(s + " mm", float(s))
        self.cstep.setCurrentIndex(2)
        opt.addWidget(self.cstep, 1, 1)
        opt.addWidget(QtWidgets.QLabel("회전 간격"), 1, 2)
        self.rstep = QtWidgets.QComboBox()
        for s in ["1", "2", "5", "10", "15"]:
            self.rstep.addItem(s + " °", float(s))
        self.rstep.setCurrentIndex(2)
        opt.addWidget(self.rstep, 1, 3)
        v.addLayout(opt)
        jg = QtWidgets.QGroupBox("조그")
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
        sg = QtWidgets.QGroupBox("슬라이더 (선택한 로봇 베이스 좌표계 절대값)")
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
        # 두 로봇 조그
        jg = QtWidgets.QGroupBox("두 로봇 조그 (라디오 선택과 상관없이 각각 조작)")
        g = QtWidgets.QGridLayout(jg)
        self.sjmode = QtWidgets.QComboBox()
        self.sjmode.addItem("관절 조그 (J1~J6)")
        self.sjmode.addItem("직교 조그 (X Y Z · Rx Ry Rz, 각 로봇 베이스 기준)")
        g.addWidget(QtWidgets.QLabel("조그"), 0, 0)
        g.addWidget(self.sjmode, 0, 1, 1, 8)
        g.addWidget(QtWidgets.QLabel("간격"), 1, 0)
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
            rl = QtWidgets.QLabel("J%d" % (i + 1) if i < 6 else "그리퍼")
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
                    bm.setText("열")
                    bp.setText("닫")
                    bm.clicked.connect(lambda _=False, uu=u: self.set_gripper(uu, GRIPPER_OPEN_DEG))
                    bp.clicked.connect(lambda _=False, uu=u: self.set_gripper(uu, GRIPPER_CLOSE_DEG))
                g.addWidget(bm, r, 3 + c * 3)
                g.addWidget(lab, r, 4 + c * 3)
                g.addWidget(bp, r, 5 + c * 3)
                self.seq_val[(k, i)] = lab
        self.sjmode.currentIndexChanged.connect(self._sjmode_changed)
        v.addWidget(jg)
        # 단계 목록
        sg = QtWidgets.QGroupBox("단계 (한 단계 = 두 로봇의 자세 + 그리퍼 + 이동 방식)")
        sl = QtWidgets.QGridLayout(sg)
        mrow = QtWidgets.QHBoxLayout()
        mrow.addWidget(QtWidgets.QLabel("이 단계로 갈 때:"))
        self.seq_mode = {}
        for k in ORDER:
            u = self.units[k]
            cb = QtWidgets.QComboBox()
            cb.addItem("관절 이동 (자동 회피·토크 최소)", "J")
            cb.addItem("직선 이동 (카르테시안)", "L")
            cb.setToolTip("관절: 경유점·우회 경로를 자동으로 찾음\n"
                          "직선: 그리퍼 끝(TCP)이 직선으로 이동 (자세도 함께 보간). 회피하지 않으며 막히면 빨간 점으로 알림")
            lab = QtWidgets.QLabel(u.name)
            lab.setStyleSheet("font-weight:bold; color:%s;" % u.cfg["color"])
            mrow.addWidget(lab)
            mrow.addWidget(cb, 1)
            self.seq_mode[k] = cb
        b_mode = QtWidgets.QPushButton("선택 단계 방식만 변경")
        b_mode.clicked.connect(self.seq_set_mode)
        mrow.addWidget(b_mode)
        sl.addLayout(mrow, 0, 0, 1, 3)
        # 자세 복사 / 붙여넣기
        crow = QtWidgets.QHBoxLayout()
        crow.addWidget(QtWidgets.QLabel("자세 복사:"))
        self.copy_who = QtWidgets.QComboBox()
        self.copy_who.addItem("Claude", ("claude",))
        self.copy_who.addItem("ChatGPT", ("gpt",))
        self.copy_who.addItem("두 로봇", ("claude", "gpt"))
        crow.addWidget(self.copy_who)
        for t, f, tip in (("복사", self.seq_copy, "선택 단계에서 위 로봇의 자세·그리퍼·이동 방식을 복사"),
                          ("선택 단계에 붙여넣기", self.seq_paste, "복사한 로봇 자세로 선택한 단계(여러 개 선택 가능: Ctrl/Shift)의 그 로봇 부분만 바꿈"),
                          ("새 단계로 붙여넣기", self.seq_paste_new, "선택 단계 뒤에 새 단계 추가: 복사한 로봇은 복사한 자세, 다른 로봇은 선택 단계 자세 유지"),
                          ("로봇을 그 자세로", self.seq_paste_live, "복사한 자세로 실제(또는 테스트 모드면 화면) 로봇을 이동"),
                          ("단계 복제", self.seq_duplicate, "선택 단계를 통째로 복사해 바로 뒤에 넣음")):
            b = QtWidgets.QPushButton(t)
            b.setToolTip(tip)
            b.clicked.connect(f)
            crow.addWidget(b)
        self.copy_lab = QtWidgets.QLabel("(비어 있음)")
        self.copy_lab.setStyleSheet("color:#666;")
        crow.addWidget(self.copy_lab, 1)
        sl.addLayout(crow, 5, 0, 1, 3)
        self.seq_clip = None
        self.seq_list = QtWidgets.QListWidget()
        self.seq_list.setSelectionMode(QtWidgets.QAbstractItemView.ExtendedSelection)
        self.seq_list.setMinimumHeight(110)
        self.seq_list.currentRowChanged.connect(self._seq_row_changed)
        sl.addWidget(self.seq_list, 1, 0, 4, 1)
        btns = [("현재 자세 추가", self.seq_add), ("선택 덮어쓰기", self.seq_overwrite), ("삭제", self.seq_delete),
                ("▲ 위로", lambda: self.seq_move(-1)), ("▼ 아래로", lambda: self.seq_move(+1)),
                ("선택 단계로 이동", self.seq_goto)]
        for n, (t, f) in enumerate(btns):
            b = QtWidgets.QPushButton(t)
            b.clicked.connect(f)
            sl.addWidget(b, 1 + n // 2, 1 + n % 2)
        b_sv = QtWidgets.QPushButton("파일 저장")
        b_ld = QtWidgets.QPushButton("불러오기")
        b_sv.clicked.connect(lambda: self._save_seq())
        b_ld.clicked.connect(lambda: self._load_seq())
        sl.addWidget(b_sv, 4, 1)
        sl.addWidget(b_ld, 4, 2)
        sl.setColumnStretch(0, 1)
        v.addWidget(sg)
        # 실행
        rg = QtWidgets.QGroupBox("시퀀스 실행")
        f = QtWidgets.QGridLayout(rg)
        f.addWidget(QtWidgets.QLabel("반복 횟수"), 0, 0)
        self.seq_cycles = QtWidgets.QSpinBox()
        self.seq_cycles.setRange(0, 9999)
        self.seq_cycles.setValue(3)
        self.seq_cycles.setSpecialValueText("무한 반복")
        f.addWidget(self.seq_cycles, 0, 1)
        f.addWidget(QtWidgets.QLabel("단계 도착 후 대기"), 0, 2)
        self.seq_dwell = QtWidgets.QDoubleSpinBox()
        self.seq_dwell.setRange(0.0, 10.0)
        self.seq_dwell.setSingleStep(0.1)
        self.seq_dwell.setValue(0.3)
        self.seq_dwell.setSuffix(" s")
        f.addWidget(self.seq_dwell, 0, 3)
        self.chk_lowtq = QtWidgets.QCheckBox("토크가 작은 경로 우선 + 충돌 자동 회피")
        self.chk_lowtq.setChecked(True)
        self.chk_lowtq.setEnabled(False)
        f.addWidget(self.chk_lowtq, 1, 0, 1, 4)
        b_chk = QtWidgets.QPushButton("경로 미리 검사")
        b_chk.clicked.connect(lambda: self.seq_start(check_only=True))
        b_run = QtWidgets.QPushButton("▶ 시퀀스 시작")
        b_run.setStyleSheet("font-weight:bold; background:#2e86de; color:white;")
        b_run.clicked.connect(lambda: self.seq_start())
        b_stop = QtWidgets.QPushButton("정지")
        b_stop.clicked.connect(self.stop_all)
        b_pv = QtWidgets.QPushButton("막힌 자세 보기")
        b_pv.setToolTip("마지막으로 실패한 지점의 두 로봇 자세를 3초 동안 3D 에 보여줍니다 (명령은 보내지 않음)")
        b_pv.clicked.connect(self.show_fail_pose)
        f.addWidget(b_chk, 2, 0)
        f.addWidget(b_run, 2, 1, 1, 2)
        f.addWidget(b_stop, 2, 3)
        f.addWidget(b_pv, 3, 0)
        self.seq_lab = QtWidgets.QLabel("대기 중")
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
            g = QtWidgets.QGroupBox("위치 " + k)
            g.setStyleSheet("QGroupBox{font-weight:bold; color:%s;}" % col)
            gl_ = QtWidgets.QGridLayout(g)
            b_save = QtWidgets.QPushButton("%s 저장 (현재 위치)" % k)
            b_go = QtWidgets.QPushButton("%s 로 이동" % k)
            b_save.clicked.connect(lambda _=False, key=k: self.teach_point(key))
            b_go.clicked.connect(lambda _=False, key=k: self.goto_point(key))
            lab = QtWidgets.QLabel("(저장 안 됨)")
            lab.setStyleSheet("font-family: Consolas, monospace;")
            lab.setWordWrap(True)
            gl_.addWidget(b_save, 0, 0)
            gl_.addWidget(b_go, 0, 1)
            gl_.addWidget(lab, 1, 0, 1, 2)
            self.teach_labs[k] = lab
            v.addWidget(g)
        g = QtWidgets.QGroupBox("예비 자세")
        gl_ = QtWidgets.QGridLayout(g)
        b_sr = QtWidgets.QPushButton("현재 자세를 예비 자세로 저장")
        b_rr = QtWidgets.QPushButton("기본값으로")
        b_sr.clicked.connect(self.save_ready)
        b_rr.clicked.connect(self.reset_ready)
        self.ready_lab = QtWidgets.QLabel("")
        self.ready_lab.setStyleSheet("font-family: Consolas, monospace;")
        gl_.addWidget(b_sr, 0, 0)
        gl_.addWidget(b_rr, 0, 1)
        gl_.addWidget(self.ready_lab, 1, 0, 1, 2)
        v.addWidget(g)
        g = QtWidgets.QGroupBox("A ↔ B 반복 운전 (선택한 로봇)")
        f = QtWidgets.QFormLayout(g)
        self.move_type = QtWidgets.QComboBox()
        self.move_type.addItems(["관절 보간 (MoveJ)", "직선 보간 (MoveL)"])
        f.addRow("이동 방식", self.move_type)
        self.cycles = QtWidgets.QSpinBox()
        self.cycles.setRange(0, 9999)
        self.cycles.setValue(3)
        self.cycles.setSpecialValueText("무한 반복")
        f.addRow("반복 횟수", self.cycles)
        self.dwell = QtWidgets.QDoubleSpinBox()
        self.dwell.setRange(0.0, 10.0)
        self.dwell.setSingleStep(0.1)
        self.dwell.setValue(0.5)
        self.dwell.setSuffix(" s")
        f.addRow("도착 후 대기", self.dwell)
        b_run = QtWidgets.QPushButton("A ↔ B 반복 시작")
        b_run.setStyleSheet("font-weight:bold;")
        b_run.clicked.connect(self.run_ab)
        b_stop = QtWidgets.QPushButton("정지")
        b_stop.clicked.connect(self.stop_all)
        f.addRow(hbox(b_run, b_stop))
        self.prog_lab = QtWidgets.QLabel("대기 중")
        f.addRow("상태", self.prog_lab)
        v.addWidget(g)
        b_sv = QtWidgets.QPushButton("티칭 파일 저장")
        b_ld = QtWidgets.QPushButton("티칭 파일 불러오기")
        b_sv.clicked.connect(lambda: self._save_teach())
        b_ld.clicked.connect(lambda: self._load_teach())
        v.addWidget(hbox(b_sv, b_ld))
        v.addStretch(1)
        return w

    # ------------------------------------------------------------------ 기본 유틸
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
        for lab, txt in ((self.joint_title, "▶ " + u.cfg["title"]), (self.teach_title, "▶ " + u.cfg["title"] + " 의 A·B 티칭")):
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
        """선택한 로봇의 자기충돌 여유 (로봇마다 따로: 클로드 2 mm, 지피티 0.5 mm 기본)"""
        if self._syncing:
            return
        self.u.margin_mm = v
        self.u.coll.margin = v / 1000.0
        self.plan_cache.clear()
        self.view_dirty = True

    def _test_changed(self, on):
        if on:
            self.logmsg("테스트 모드 켬: GUI 만 움직이고 아두이노로 보내지 않습니다.")
        else:
            # 실제 로봇은 마지막으로 보낸 자세에 있음 -> GUI 를 그 자세로 되돌림 (갑자기 튀지 않게)
            self.stop_all()
            for u in self.units.values():
                u.cmd_q = u.real_q.copy()
                u.tgt_q = u.real_q.copy()
                u.cmd_g = u.tgt_g = u.real_g
                u.last_sent = None
            self.sync_all_widgets()
            self.view_dirty = True
            self.logmsg("테스트 모드 끔: GUI 를 실제 로봇의 마지막 자세로 되돌렸습니다. 이제부터 실제로 움직입니다.")
        self._update_status()

    def _update_status(self):
        if self.chk_test.isChecked():
            self.status.setText("🧪 테스트 모드 — GUI 만 움직입니다 (아두이노로 보내지 않음)%s"
                                % ("   |   연결됨: %s" % self.link.ser.port if self.link.is_open else ""))
            self.status.setStyleSheet("padding:4px; background:#fdebd0; color:#a04000; font-weight:bold;")
        elif self.link.is_open:
            self.status.setText("● 실제 로봇 제어 중: %s%s" % (self.link.ser.port, "" if self.ready else " (준비 대기)"))
            self.status.setStyleSheet("padding:4px; background:#d5f5e3; color:#145a32; font-weight:bold;")
        else:
            self.status.setText("연결 안 됨 (시뮬레이션)")
            self.status.setStyleSheet("padding:4px;")

    def warn(self, text):
        self.coll_lab.setText(text)
        self.coll_lab.setStyleSheet("color:#e74c3c; font-weight:bold;" if text else "")
        if text and text != self._last_warn:
            self.logmsg(text)
            QtWidgets.QApplication.beep()
        self._last_warn = text

    # ------------------------------------------------------------------ 검사
    def _pair(self, u, q, g):
        """u 의 자세만 바꾼 (qa, ga, qb, gb)"""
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
        if self.pose_problem(u, q_from, g):          # 이미 문제 자세면 빠져나가는 이동은 허용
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
            self.warn("⚠ %s — 이동하지 않습니다" % msg)
            self.sync_all_widgets()
            return False
        self.warn("")
        u.tgt_q = q
        self.sync_all_widgets(source)
        return True

    def manual_input(self, u):
        if self.seq_run is not None:
            self.stop_seq("수동 조작으로 시퀀스를 중지했습니다.")
        if u.stop_program():
            self.logmsg("수동 조작으로 %s 반복 운전을 중지했습니다." % u.name)
            if u is self.u:
                self.prog_lab.setText(u.status)

    # ------------------------------------------------------------------ 위젯 동기화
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

    # ------------------------------------------------------------------ 직교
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
                self.cart_msg.setText("⚠ 충돌/토크 제한 때문에 이동하지 않았습니다")
                self.cart_msg.setStyleSheet("color:#e74c3c;")
                return False
            self.cart_msg.setText("")
            return True
        self.cart_msg.setText("⚠ 도달 불가: 위치오차 %.1f mm, 자세오차 %.1f°" % (ep * 1000, math.degrees(er)))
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

    # ------------------------------------------------------------------ 그리퍼
    def _grip_ok(self, u, deg):
        msg = self.pose_problem(u, u.cmd_q, deg)
        if msg and not self.pose_problem(u, u.cmd_q, u.cmd_g):
            self.warn("⚠ %s 그리퍼: %s" % (u.name, msg))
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

    # ------------------------------------------------------------------ 홈 / 예비 / 정지
    def _go_both(self, qa, qb, ga, gb, label):
        """두 로봇을 함께 (충돌 회피 경로로 동시에 출발·도착) 이동"""
        ua, ub = self.units["claude"], self.units["gpt"]
        self.stop_all()
        self._clear_fail()
        r = self._plan(ua.cmd_q.copy(), ub.cmd_q.copy(), np.asarray(qa, float), np.asarray(qb, float),
                       ua.cmd_g, ub.cmd_g, label)
        if not r["ok"]:
            self.last_fail = r
            self.view.set_fail(r["point"], r["msg"])
            self.warn("⚠ %s 불가: %s ('막힌 자세 보기')" % (label, r["msg"]))
            return
        self.seq_run = dict(queue=[("path", r["path"], -1), ("grip", ga, gb)], body=[], back=[],
                            left=0, cycle=1, total=1, cur=None)
        self.seq_lab.setText(label + " 이동 중")
        self.logmsg("%s: %s" % (label, r["method"]))

    def go_home(self):
        ua, ub = self.units["claude"], self.units["gpt"]
        self._go_both(ua.home, ub.home, GRIPPER_HOME_DEG, GRIPPER_HOME_DEG, "초기 위치 (두 로봇)")

    def go_ready(self):
        ua, ub = self.units["claude"], self.units["gpt"]
        self._go_both(ua.ready_q(), ub.ready_q(), ua.cmd_g, ub.cmd_g, "예비 자세 (두 로봇)")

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
        return "관절: %s%s\nTCP: %.0f, %.0f, %.0f mm" % (", ".join("%.0f" % a for a in q),
                                                        "" if u.teach.get("READY") else " (기본값)", *(T[:3, 3] * 1000))

    def stop_all(self):
        if self.seq_run is not None:
            self.stop_seq("정지")
        for u in self.units.values():
            if u.stop_program():
                self.logmsg("%s 정지" % u.name)
            u.tgt_q = u.cmd_q.copy()
            u.tgt_g = u.cmd_g
        self.prog_lab.setText(self.u.status)
        self.sync_all_widgets()

    # ------------------------------------------------------------------ A·B 티칭 (선택한 로봇)
    def teach_point(self, k):
        u = self.u
        u.teach[k] = {"q": [round(float(x), 2) for x in u.cmd_q], "gripper": round(float(u.cmd_g), 2)}
        self._update_teach_labels()
        self._save_teach(silent=True)
        self.logmsg("%s 위치 %s 저장" % (u.name, k))

    def _update_teach_labels(self):
        u = self.u
        marks = {}
        for k in ("A", "B"):
            p = u.teach.get(k)
            if p is None:
                self.teach_labs[k].setText("(저장 안 됨)")
                marks[k] = None
                continue
            T = u.model.fk(np.radians(p["q"]))
            g = p["gripper"]
            self.teach_labs[k].setText("관절: %s\nXYZ: %.1f, %.1f, %.1f mm   그리퍼 %.0f° (%s)" % (
                ", ".join("%.1f" % x for x in p["q"]), *(T[:3, 3] * 1000), g,
                "닫힘" if abs(g - GRIPPER_CLOSE_DEG) < abs(g - GRIPPER_OPEN_DEG) else "열림"))
            marks[k] = (u.M @ T)[:3, 3]
        self.view.set_marks(marks)

    def _save_teach(self, silent=False):
        try:
            with open(TEACH_FILE, "w", encoding="utf-8") as f:
                json.dump({k: u.teach for k, u in self.units.items()}, f, indent=2, ensure_ascii=False)
            if not silent:
                self.logmsg("저장: " + TEACH_FILE)
        except Exception as e:
            self.logmsg("티칭 저장 실패: %s" % e)

    def _load_teach(self, silent=False):
        if not os.path.exists(TEACH_FILE):
            if not silent:
                self.logmsg("티칭 파일 없음")
            return
        try:
            with open(TEACH_FILE, encoding="utf-8") as f:
                d = json.load(f)
            for k, u in self.units.items():
                for kk in ("A", "B", "READY"):
                    u.teach[kk] = (d.get(k) or {}).get(kk)
            self._update_teach_labels()
            if not silent:
                self.logmsg("티칭 불러옴")
        except Exception as e:
            self.logmsg("티칭 불러오기 실패: %s" % e)

    def _move_actions(self, u, k):
        p = u.teach[k]
        a = ("movel", k) if self.move_type.currentIndex() == 1 else ("movej", np.array(p["q"], float))
        return [a, ("grip", p["gripper"])]

    def goto_point(self, k):
        u = self.u
        if u.teach[k] is None:
            self.logmsg("%s 위치 %s 가 저장되지 않았습니다." % (u.name, k))
            return
        self.manual_input(u)
        u.program = self._move_actions(u, k)
        u.status = "%s 로 이동 중" % k

    def run_ab(self):
        u = self.u
        if u.teach["A"] is None or u.teach["B"] is None:
            QtWidgets.QMessageBox.warning(self, "티칭", "%s 의 A 와 B 를 먼저 저장하세요." % u.name)
            return
        self.manual_input(u)
        dw = self.dwell.value()
        u.loop_cycle = self._move_actions(u, "A") + [("wait", dw)] + self._move_actions(u, "B") + [("wait", dw)]
        n = self.cycles.value()
        u.loop_left = -1 if n == 0 else n
        u.cycle_no = 0
        self.logmsg("%s A↔B 반복 시작 (%s)" % (u.name, "무한" if n == 0 else "%d 회" % n))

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
                return None, "직선 경로 %.0f%% 지점 IK 실패" % (s * 100)
            prev = path[-1] if path else u.cmd_q
            h = self.path_problem(u, prev, np.degrees(q))
            if h:
                return None, "직선 경로 %.0f%% 지점: %s" % (s * 100, h)
            path.append(np.degrees(q))
        path.append(np.array(u.teach[k]["q"], float))
        return path, None

    def _start_action(self, u, act):
        kind = act[0]
        if kind == "movej":
            q = np.clip(act[1], u.qlo, u.qhi)
            msg = self.path_problem(u, u.cmd_q, q)
            if msg:
                self._abort(u, "관절 이동 경로에서 " + msg)
                return
            u.tgt_q = q
            u.action = act
        elif kind == "movel":
            path, err = self._plan_movel(u, act[1])
            if path is None:
                self.logmsg("⚠ %s: %s → 관절 보간으로 대신 이동" % (u.name, err))
                self._start_action(u, ("movej", np.array(u.teach[act[1]]["q"], float)))
                return
            u.action = ["path", path, 0]
            u.tgt_q = path[0]
        elif kind == "grip":
            if not self._grip_ok(u, float(act[1])):
                self._abort(u, "그리퍼 동작 불가")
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
        u.status = "충돌로 중지"
        self.warn("⚠ %s: %s — 운전을 멈췄습니다" % (u.name, msg))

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
            u.status = "반복 %d 회차 %s" % (u.cycle_no, "" if u.loop_left < 0 else "(남은 %d)" % u.loop_left)
        if u.program:
            self._start_action(u, u.program.pop(0))
        elif u.loop_cycle is not None and u.loop_left == 0:
            u.loop_cycle = None
            u.status = "완료"
            self.logmsg("%s 반복 운전 완료" % u.name)
        elif u.status.endswith("이동 중"):
            u.status = "도착"

    # ------------------------------------------------------------------ 시퀀스: 조그 (관절 / 직교)
    def _sjmode_changed(self, *_):
        cart = self.sjmode.currentIndex() == 1
        names = ["X", "Y", "Z", "Rx", "Ry", "Rz"] if cart else ["J%d" % (i + 1) for i in range(6)]
        for i in range(6):
            self.sj_row_labs[i].setText(names[i])
        self.sj_unit.setText("mm (X·Y·Z) / ° (회전)" if cart else "°")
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
            self.warn("⚠ %s 도달 불가: 위치오차 %.1f mm, 자세오차 %.1f°" % (u.name, ep * 1000, math.degrees(er)))
            return
        self.set_target_q(u, np.degrees(q))

    @staticmethod
    def _tcp(u, q):
        T = u.model.fk(np.radians(q))
        return T[:3, 3] * 1000.0, np.degrees(matrix_to_rpy(T[:3, :3]))

    # ------------------------------------------------------------------ 시퀀스: 편집
    def _cur_step(self, name=None):
        d = {"name": name or "단계 %d" % (len(self.seq) + 1)}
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

    # ------------------------------------------------------------------ 시퀀스: 자세 복사
    def seq_copy(self):
        r = self.seq_list.currentRow()
        if r < 0:
            self.logmsg("복사할 단계를 먼저 선택하세요.")
            return
        who = self.copy_who.currentData()
        self.seq_clip = {k: copy.deepcopy(self.seq[r][k]) for k in who}
        self.copy_lab.setText("복사됨: 단계 %d 의 %s" % (r + 1, " + ".join(self.units[k].name for k in who)))
        self.copy_lab.setStyleSheet("color:#2e86de; font-weight:bold;")

    def _check_steps(self, rows):
        bad = []
        for r in rows:
            s = self.seq[r]
            ua, ub = self.units["claude"], self.units["gpt"]
            p = self.planner.check(np.array(s["claude"]["q"], float), ua.grip_m(s["claude"]["gripper"]),
                                   np.array(s["gpt"]["q"], float), ub.grip_m(s["gpt"]["gripper"]))
            if p:
                s["_fail"] = "붙여넣은 자세 문제: " + p[0]
                bad.append(r + 1)
        if bad:
            self.warn("⚠ 단계 %s: 붙여넣은 자세가 충돌/한도 문제 (빨간 ✖) — 수정하세요" % ", ".join(map(str, bad)))

    def seq_paste(self):
        if not self.seq_clip:
            self.logmsg("먼저 '복사' 하세요.")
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
        self.logmsg("단계 %s 에 %s 자세 붙여넣기" % (", ".join(str(r + 1) for r in rows),
                                              " + ".join(self.units[k].name for k in self.seq_clip)))

    def seq_paste_new(self):
        if not self.seq_clip:
            self.logmsg("먼저 '복사' 하세요.")
            return
        r = self.seq_list.currentRow()
        base = copy.deepcopy(self.seq[r]) if r >= 0 else self._cur_step()
        base = {k: v for k, v in base.items() if not k.startswith("_")}
        for k, d in self.seq_clip.items():
            base[k] = copy.deepcopy(d)
        pos = r + 1 if r >= 0 else len(self.seq)
        base["name"] = "단계 %d" % (pos + 1)
        self.seq.insert(pos, base)
        self._clear_fail()
        self._check_steps([pos])
        self._refresh_seq_list(pos)
        self._save_seq(silent=True)

    def seq_paste_live(self):
        if not self.seq_clip:
            self.logmsg("먼저 '복사' 하세요.")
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
        s["name"] = (s["name"] + " 복사") if not s["name"].startswith("단계 ") else "단계 %d" % (r + 2)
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
        for i, s in enumerate(self.seq):      # 자동 이름(단계 N)은 순서대로 다시 번호
            nm = s["name"]
            if nm.startswith("단계 ") and nm[3:].isdigit():
                s["name"] = "단계 %d" % (i + 1)
        self.seq_list.blockSignals(True)
        self.seq_list.clear()
        for i, s in enumerate(self.seq):
            def gs(g):
                return "닫" if abs(g - GRIPPER_CLOSE_DEG) < abs(g - GRIPPER_OPEN_DEG) else "열"
            def desc(k):
                d = s[k]
                if d.get("mode", "J") == "L":
                    p, r = self._tcp(self.units[k], d["q"])
                    return "직선 XYZ %.0f %.0f %.0f RPY %.0f %.0f %.0f | %s" % (*p, *r, gs(d["gripper"]))
                return "관절 %s | %s" % (" ".join("%.0f" % x for x in d["q"]), gs(d["gripper"]))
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
            self.warn("⚠ 현재 자세가 문제입니다 (%s) — 단계로 추가하지 않습니다" % p[0])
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
            if s["name"].startswith("단계 "):
                s["name"] = "단계 %d" % (i + 1)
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
                self.logmsg("시퀀스 저장: " + SEQ_FILE)
        except Exception as e:
            self.logmsg("시퀀스 저장 실패: %s" % e)

    def _load_seq(self, silent=False):
        if not os.path.exists(SEQ_FILE):
            if not silent:
                self.logmsg("시퀀스 파일 없음")
            self._refresh_seq_list()
            return
        try:
            with open(SEQ_FILE, encoding="utf-8") as f:
                d = json.load(f)
            self.seq = d.get("steps", [])
            if d.get("claude_zero") != "straight90":
                # 예전 파일: Claude URDF 가 'CAD 오프셋(J3·J5 30°)' 기준이었음 -> 새 기준(서보 90° = 직립)으로 +30°
                for s in self.seq:
                    q = s["claude"]["q"]
                    q[2], q[4] = min(180.0, q[2] + 30.0), min(180.0, q[4] + 30.0)
                    s.get("claude", {}).pop("xyz_mm", None)
                    s.get("claude", {}).pop("rpy_deg", None)
                if self.seq:
                    shutil.copy(SEQ_FILE, SEQ_FILE + ".old_cad_zero.bak")
                    self.logmsg("예전 시퀀스 파일 → Claude J3·J5 를 새 0점 기준(+30°)으로 변환했습니다 (원본 .bak 보관)")
                    self._save_seq_pending = True
            if d.get("gpt_dir") != "unified":
                # 예전 파일: ChatGPT J2·J5 방향이 Claude 와 반대였음 -> 같은 자세를 새 방향 기준 각도(180 - q)로
                for s in self.seq:
                    q = s["gpt"]["q"]
                    q[1], q[4] = 180.0 - q[1], 180.0 - q[4]
                    s["gpt"].pop("xyz_mm", None)
                    s["gpt"].pop("rpy_deg", None)
                if self.seq:
                    shutil.copy(SEQ_FILE, SEQ_FILE + ".old_gpt_dir.bak")
                    self.logmsg("예전 시퀀스 파일 → ChatGPT J2·J5 를 통일된 관절 방향으로 변환했습니다 (원본 .bak 보관)")
                    self._save_seq_pending = True
            self.seq_cycles.setValue(int(d.get("cycles", 3)))
            self.seq_dwell.setValue(float(d.get("dwell", 0.3)))
            self._refresh_seq_list(0 if self.seq else None)
            if getattr(self, "_save_seq_pending", False):
                self._save_seq_pending = False
                self._save_seq(silent=True)
            if not silent:
                self.logmsg("시퀀스 불러옴 (%d 단계)" % len(self.seq))
        except Exception as e:
            self.logmsg("시퀀스 불러오기 실패: %s" % e)

    # ------------------------------------------------------------------ 시퀀스: 계획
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
            prog("직선 경로 계산")
            lines = {}
            for tag, u, q0, q1, m in (("a", ua, a0, a1, modes[0]), ("b", ub, b0, b1, modes[1])):
                lines[tag] = None
                if m == "L":
                    path, err, qf = self._cart_line(u, q0, q1)
                    if path is None:
                        p = (u.M @ u.model.fk(np.radians(qf)))[:3, 3]
                        r = dict(ok=False, msg="%s 직선 이동 불가: %s" % (u.name, err), point=p,
                                 qa=qf if tag == "a" else a0, qb=qf if tag == "b" else b0)
                        self.plan_cache[key] = r
                        return r
                    lines[tag] = path
            r = self.planner.plan_mixed(a0, b0, a1, b1, ua.grip_m(ga_deg), ub.grip_m(gb_deg), lines)
        self.plan_cache[key] = r
        return r

    def _cart_line(self, u, q0, q1):
        """TCP 직선 + 자세 보간 경로 (관절각 목록, 출발 제외).  실패: (None, 이유, 막힌 관절각)"""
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
                return None, "%.0f%% 지점에 손이 닿지 않음 (IK 실패)" % (s * 100), last
            if np.any(qd < u.qlo - 0.5) or np.any(qd > u.qhi + 0.5):
                return None, "%.0f%% 지점에서 관절 범위 초과" % (s * 100), last
            if np.max(np.abs(qd - last)) > 20.0:
                return None, "%.0f%% 지점 특이점 근처 (관절이 한 번에 %.0f° 튐)" % (s * 100, np.max(np.abs(qd - last))), last
            path.append(qd)
            last = qd
        if np.max(np.abs(last - q1)) > 5.0:
            return None, "도착 자세의 관절 해가 저장된 자세와 다름 (팔 꺾임 방향이 바뀜) — 관절 이동으로 바꾸세요", last
        path[-1] = q1
        return path, None, q1

    def _step_q(self, i):
        s = self.seq[i]
        return (np.array(s["claude"]["q"], float), np.array(s["gpt"]["q"], float),
                float(s["claude"]["gripper"]), float(s["gpt"]["gripper"]))

    def _build_seq_actions(self, start_i=0, only_one=False, check_only=False):
        """모든 이동을 미리 계획. 실패하면 None (목록·3D 에 표시)."""
        ua, ub = self.units["claude"], self.units["gpt"]
        self._clear_fail()
        n = len(self.seq)
        idx = [start_i] if only_one else list(range(n))
        trans = []        # (from_desc, a0, b0, ga, gb, step_i)
        a0, b0, ga, gb = ua.cmd_q.copy(), ub.cmd_q.copy(), ua.cmd_g, ub.cmd_g
        for i in idx:
            trans.append(("현재 자세", a0, b0, ga, gb, i))
            a0, b0, ga, gb = self._step_q(i)
        loop_back = None
        if not only_one and n > 1:
            loop_back = ("단계 %d" % n, a0, b0, ga, gb, idx[0])
        plans = {}
        todo = trans[1:] if not only_one else []
        for i in range(1, len(idx)):
            pa, pb, pga, pgb = self._step_q(idx[i - 1])
            todo[i - 1] = ("단계 %d" % (idx[i - 1] + 1), pa, pb, pga, pgb, idx[i])
        all_t = [trans[0]] + todo + ([loop_back] if loop_back else [])
        for tnum, (desc, fa, fb, fga, fgb, ti) in enumerate(all_t):
            ta, tb, tga, tgb = self._step_q(ti)
            label = "%s → 단계 %d" % (desc, ti + 1)
            modes = (self.seq[ti]["claude"].get("mode", "J"), self.seq[ti]["gpt"].get("mode", "J"))
            r = self._plan(fa, fb, ta, tb, fga, fgb, label, modes)
            if not r["ok"]:
                self.seq[ti]["_fail"] = "%s: %s" % (label, r["msg"])
                self.last_fail = r
                self._refresh_seq_list(ti)
                self.view.set_fail(r["point"], r["msg"])
                self.seq_lab.setText("✖ 불가: %s — %s" % (label, r["msg"]))
                self.seq_lab.setStyleSheet("color:#c0392b; font-weight:bold;")
                self.logmsg("✖ 시퀀스 경로 불가: %s — %s (3D 빨간 점, '막힌 자세 보기')" % (label, r["msg"]))
                QtWidgets.QApplication.beep()
                return None
            # 그리퍼를 바꾼 상태도 검사
            gp = self.planner.check(ta, ua.grip_m(tga), tb, ub.grip_m(tgb))
            if gp:
                self.seq[ti]["_fail"] = "단계 %d 그리퍼 동작 후: %s" % (ti + 1, gp[0])
                self.last_fail = dict(ok=False, msg=gp[0], point=gp[1], qa=ta, qb=tb)
                self._refresh_seq_list(ti)
                self.view.set_fail(gp[1], gp[0])
                self.seq_lab.setText("✖ 불가: 단계 %d 그리퍼 — %s" % (ti + 1, gp[0]))
                return None
            plans[tnum] = (r, ti, tga, tgb)
            self.logmsg("경로 %s: %s (%d 구간)" % (label, r["method"], len(r["path"]) - 1))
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
            QtWidgets.QMessageBox.information(self, "시퀀스", "단계를 먼저 추가하세요.")
            return
        self.stop_all()
        t = time.time()
        res = self._build_seq_actions(check_only=check_only)
        if res is None:
            return
        if check_only:
            self.seq_lab.setText("✔ 모든 경로 가능 (%.1f s)" % (time.time() - t))
            self.logmsg("시퀀스 경로 검사 통과")
            return
        prefix, body, back = res
        n = self.seq_cycles.value()
        self.seq_run = dict(queue=list(prefix) + list(body), body=body, back=back,
                            left=(-1 if n == 0 else n - 1), cycle=1, total=n, cur=None)
        self.seq_lab.setText("실행 중: 1 회차")
        self.logmsg("시퀀스 시작 (%d 단계, %s, 계획 %.1f s)" % (len(self.seq), "무한" if n == 0 else "%d 회" % n, time.time() - t))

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
        self.seq_lab.setText("단계 %d 로 이동 중" % (r + 1))

    def stop_seq(self, msg=None):
        if self.seq_run is not None:
            self.seq_run = None
            for u in self.units.values():
                u.tgt_q = u.cmd_q.copy()
                u.tgt_g = u.cmd_g
            self.seq_lab.setText("중지")
            if msg:
                self.logmsg(msg)

    def show_fail_pose(self):
        if self.last_fail is None:
            self.logmsg("표시할 실패 지점이 없습니다.")
            return
        self.preview = (np.asarray(self.last_fail["qa"]), np.asarray(self.last_fail["qb"]))
        self.preview_until = time.time() + 3.0
        self.view.set_fail(self.last_fail["point"], self.last_fail["msg"])
        self.view_dirty = True

    # ------------------------------------------------------------------ 시퀀스: 실행 (두 로봇 동기)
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
                    self.seq_lab.setText("실행 중: %d 회차%s" % (R["cycle"], "" if R["total"] == 0 else " / %d" % R["total"]))
                else:
                    self.seq_run = None
                    self.seq_lab.setText("✔ 완료")
                    self.logmsg("시퀀스 완료")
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

    # ------------------------------------------------------------------ 연결
    def refresh_ports(self):
        self.port_combo.clear()
        for dev, desc in SerialLink.list_ports():
            self.port_combo.addItem("%s  (%s)" % (dev, desc), dev)
        if self.port_combo.count() == 0:
            self.port_combo.addItem("(포트 없음)", None)

    def toggle_connect(self):
        if self.link.is_open:
            self.link.close()
            self.ready = False
            self.btn_conn.setText("연결")
            self.logmsg("연결 해제")
            self._update_status()
            return
        port = self.port_combo.currentData()
        if not port:
            self.logmsg("선택된 포트가 없습니다.")
            return
        try:
            self.link.open(port)
        except Exception as e:
            QtWidgets.QMessageBox.critical(self, "연결 실패", str(e))
            return
        # 아두이노는 포트를 열면 리셋되어 14채널을 90° 로 둠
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
        self.btn_conn.setText("연결 해제")
        self.logmsg("%s 열림, READY 대기 (부팅 시 14채널을 0.6 s 간격으로 하나씩 90° — 약 9 s)" % port)
        self._update_status()

    def _poll_serial(self):
        while True:
            try:
                line = self.link.rx.get_nowait()
            except queue.Empty:
                break
            if line.startswith("!ERR"):
                self.logmsg("시리얼 오류: " + line[5:])
                self.link.close()
                self.ready = False
                self.btn_conn.setText("연결")
                self._update_status()
                continue
            self.logmsg("Arduino: " + line)
            if "READY" in line:
                self.ready = True
                self._update_status()
        if self.link.is_open and not self.ready and time.time() > self.ready_deadline:
            self.ready = True
            self.logmsg("READY 응답 없음 — 그대로 전송을 시작합니다.")
            self._update_status()

    # ------------------------------------------------------------------ 주기 루프
    def tick(self):
        dt = 1.0 / CONTROL_HZ
        self.clock += dt
        self._tick_n += 1
        self._poll_serial()
        v = self.speed_dps()
        # 전류 제한: 이번 틱에 전속력으로 움직였을 때의 추정 전류로 속도 비율을 정함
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
                # 시퀀스: 목표가 이미 보간된 경로점이므로 바로 따라감 (속도는 경로 진행에서 제한)
                new_q, arm_done = step_toward(u.cmd_q, u.tgt_q, v * dt * 1.2 * sc[k] + 1e-6)
            else:
                new_q, arm_done = step_toward(u.cmd_q, u.tgt_q, v * dt * sc[k])
            g, grip_done = step_toward(np.array([u.cmd_g]), np.array([u.tgt_g]), GRIPPER_SPEED_DPS * dt * sc[k])
            u.cmd_q, u.cmd_g = new_q, float(g[0])
            done[k] = (arm_done, grip_done)
        moved = any(not np.allclose(prev[k][0], u.cmd_q) or prev[k][1] != u.cmd_g for k, u in self.units.items())
        # 최종 안전장치 (시퀀스 경로는 미리 검사했으므로 3틱마다)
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
                self.warn("⚠ 정지: %s" % p[0])
        if self.seq_run is None:
            for k, u in self.units.items():
                self._run_program(u, *done[k])
            self.prog_lab.setText(self.u.status)
        if moved:
            self.view_dirty = True
            if self.u.action is not None or self.seq_run is not None:
                self.sync_all_widgets()

        # 전송
        if self.link.is_open and self.ready and not self.chk_test.isChecked():
            for u in self.units.values():
                vals = tuple(round(a, 1) for a in list(u.servo(u.cmd_q)) + [float(np.clip(u.cmd_g, 0, 180))])
                if vals != u.last_sent:
                    try:
                        self.link.send_line(u.cfg["cmd"] + "," + ",".join("%.1f" % a for a in vals))
                        u.last_sent = vals
                        u.real_q, u.real_g = u.cmd_q.copy(), u.cmd_g
                    except Exception as e:
                        self.logmsg("전송 실패: %s" % e)
                        self.link.close()
                        self.btn_conn.setText("연결")
                        self._update_status()
                        break

        if self.preview is not None and time.time() > self.preview_until:
            self.preview = None
            self.view_dirty = True
        if self.view_dirty:
            self.view_dirty = False
            self._refresh_view()

    # ------------------------------------------------------------------ 전류 제한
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
        """이번 틱에 전속력(속도 슬라이더)으로 움직일 양 {key: (dq[deg] 6개, dg[deg])}"""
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
        """(속도 비율 s, 지금 버티는 전류 I0, s=1 일 때 늘어나는 전류) — I(s) = I0 + s*slope <= 한도"""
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
        txt = "추정 %4.1f A (1초 최대 %4.1f)" % (I, peak)
        if on and s < 0.999:
            txt += " · 속도 %d%%로 제한" % int(s * 100)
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
        # 충돌 강조 (검사를 꺼도 현재 자세 충돌은 빨간색)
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
            self.j_servo_labs[i].setText("서보 %.1f°" % sv[i])
            r = tq[i] / u.torque_limit[i]
            col = "#27ae60" if r < 0.7 else ("#e67e22" if r < 1.0 else "#e74c3c")
            self.t_labs[i].setText("%5.1f kg·cm" % tq[i])
            self.t_labs[i].setStyleSheet("font-family: Consolas, monospace; font-weight:bold; color:%s;" % col)
        lines = []
        for k, uu in self.units.items():
            T = uu.model.fk(np.radians(uu.cmd_q))
            lines.append("%s%s TCP %7.1f %7.1f %7.1f mm | 서보 %s | 그리퍼 %.0f°" % (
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
        self.grip_lab.setText("%.1f° (간격 %.0f mm)" % (u.cmd_g, gripper_gap_mm(u.cmd_g, u.model.gripper_limits[1])))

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
