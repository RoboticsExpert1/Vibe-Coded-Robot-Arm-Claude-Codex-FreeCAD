#!/usr/bin/env python3
"""
MG996R x12 (로봇 2대, PCA9685 1장) 0° / 90° / 180° PWM 캘리브레이션 GUI
- 클로드(ASM_RobotArm6) J1~J6 = CH0,CH1,CH2,CH7,CH4,CH8 (보드 1,2,3,8,5,9번), 지피티(R6_MarkedGussets) J1~J6 = CH10~CH15 (11~16번)
- 값은 servo_calib_v2.json 에 저장. 예전 servo_calib.json(CH0~5 배치)은 처음 한 번 읽어 옮기기만 하고 수정하지 않음
- 12채널을 한 화면에서 측정하고 CH0~CH15 전체 표로 calib.h 를 내보냄
- 아두이노에 servo_calib_firmware.ino 업로드 후 사용
- 필요 패키지: pip install pyserial
- 값 단위: PCA9685 tick (0~4095, 50Hz 기준 1 tick ≈ 4.88us)
"""
import json
import os
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox, filedialog

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    raise SystemExit("pyserial 이 필요합니다:  pip install pyserial")

# (채널, 기본 이름, 소속)
# 2026-12-03 채널 변경: 클로드 J4 CH3->CH7, J6 CH5->CH8 (dual_layout.py / dual_servo_controller.ino 와 동일)
CLAUDE_CH = [0, 1, 2, 7, 4, 8]
CHANNELS = [(c, "C-J%d" % (j + 1), "클로드") for j, c in enumerate(CLAUDE_CH)] + \
           [(c, "G-J%d" % (c - 9), "지피티") for c in range(10, 16)]
NUM_SERVOS = len(CHANNELS)
BAUD = 115200
TICK_MIN, TICK_MAX = 80, 620      # 펌웨어와 동일하게 유지
TICK_DEFAULT = 307                # ≈ 1500us (대략 중앙)
PWM_FREQ = 50
ANGLES = (0, 90, 180)
SEND_INTERVAL_MS = 30             # 슬라이더 명령 전송 주기(스로틀)
HERE = os.path.dirname(os.path.abspath(__file__))
CALIB_FILE = os.path.join(HERE, "servo_calib_v2.json")      # 새 채널 배치용 (자동 저장)
OLD_CALIB_FILE = os.path.join(HERE, "servo_calib.json")     # 예전 배치(CH0~5) 측정값: 읽기만 하고 절대 쓰지 않음
OLD_TO_NEW_CH = {3: 7, 5: 8}                                # 예전 파일을 불러올 때 서보가 옮겨간 채널로


def ticks_to_us(t):
    return t * 1_000_000 / PWM_FREQ / 4096


def angle_to_ticks(points, deg):
    """0/90/180 세 점으로 구간별 선형 보간 (펌웨어 예제의 angleToTicks 와 동일)"""
    deg = max(0.0, min(180.0, float(deg)))
    if deg <= 90:
        a, b, t = points[0], points[90], deg / 90
    else:
        a, b, t = points[90], points[180], (deg - 90) / 90
    return int(round(a + (b - a) * t))


# ---------------------------------------------------------------- 시리얼
class SerialLink:
    def __init__(self, rxq):
        self.ser = None
        self.rxq = rxq
        self._stop = threading.Event()
        self._thread = None
        self._wlock = threading.Lock()

    @property
    def connected(self):
        return self.ser is not None and self.ser.is_open

    def open(self, port):
        self.ser = serial.Serial(port, BAUD, timeout=0.1)
        self._stop.clear()
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def close(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=0.5)
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    def send(self, line):
        if not self.connected:
            return False
        with self._wlock:
            try:
                self.ser.write((line + "\n").encode())
                return True
            except Exception as e:
                self.rxq.put(f"[에러] 전송 실패: {e}")
                return False

    def _reader(self):
        buf = b""
        while not self._stop.is_set():
            try:
                data = self.ser.read(64)
            except Exception as e:
                self.rxq.put(f"[에러] 수신 실패: {e}")
                break
            if data:
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    text = line.decode(errors="replace").strip()
                    if text:
                        self.rxq.put(text)


# ---------------------------------------------------------------- 채널 1개 UI
class ServoRow:
    def __init__(self, app, parent, ch, name="", owner=""):
        self.app = app
        self.ch = ch
        self.value = tk.IntVar(value=TICK_DEFAULT)
        self.name = tk.StringVar(value=name or f"J{ch + 1}")
        self.points = {a: None for a in ANGLES}
        self.point_vars = {a: tk.StringVar(value="—") for a in ANGLES}
        self.test_angle = tk.StringVar(value="45")
        self.info = tk.StringVar()
        self.active = False      # True 이면 현재 값을 출력 중(또는 출력 대기)
        self.last_sent = None

        f = ttk.LabelFrame(parent, text=f" {ch + 1}번 = CH{ch}   {owner} ")
        f.pack(fill="x", padx=8, pady=4)

        # 1행: 이름, 슬라이더, 미세조정, 현재값, OFF
        r1 = ttk.Frame(f)
        r1.pack(fill="x", padx=6, pady=(4, 2))
        ttk.Label(r1, text="이름").pack(side="left")
        ttk.Entry(r1, textvariable=self.name, width=6).pack(side="left", padx=(2, 8))

        self.scale = tk.Scale(r1, from_=TICK_MIN, to=TICK_MAX, orient="horizontal",
                              variable=self.value, showvalue=False, length=380, resolution=1)
        self.scale.pack(side="left", fill="x", expand=True)
        for ev in ("<ButtonPress-1>", "<B1-Motion>", "<ButtonRelease-1>"):
            self.scale.bind(ev, self._on_user_move, add="+")

        for d in (-10, -1, +1, +10):
            ttk.Button(r1, text=f"{d:+d}", width=4,
                       command=lambda d=d: self.nudge(d)).pack(side="left", padx=1)

        ttk.Label(r1, textvariable=self.info, width=24, anchor="w",
                  font=("Consolas", 10)).pack(side="left", padx=6)
        ttk.Button(r1, text="OFF", width=5, command=self.off).pack(side="left")

        # 2행: 0/90/180 저장·이동, 각도 테스트
        r2 = ttk.Frame(f)
        r2.pack(fill="x", padx=6, pady=(2, 6))
        for a in ANGLES:
            ttk.Button(r2, text=f"{a}° 저장", width=8,
                       command=lambda a=a: self.store(a)).pack(side="left")
            ttk.Label(r2, textvariable=self.point_vars[a], width=16,
                      font=("Consolas", 10)).pack(side="left", padx=2)
            ttk.Button(r2, text="이동", width=5,
                       command=lambda a=a: self.goto_point(a)).pack(side="left", padx=(0, 12))

        ttk.Label(r2, text="각도 테스트").pack(side="left", padx=(8, 2))
        ttk.Entry(r2, textvariable=self.test_angle, width=5).pack(side="left")
        ttk.Button(r2, text="°로 이동", command=self.goto_angle).pack(side="left", padx=2)

        self.value.trace_add("write", lambda *_: self._refresh_info())
        self._refresh_info()

    # ---- 표시
    def _refresh_info(self):
        try:
            v = self.value.get()
        except tk.TclError:
            return
        state = "출력중" if self.active else "OFF"
        self.info.set(f"{v:4d} ({ticks_to_us(v):6.0f}us) {state}")

    def _refresh_points(self):
        for a in ANGLES:
            p = self.points[a]
            self.point_vars[a].set("—" if p is None else f"{p} ({ticks_to_us(p):.0f}us)")

    # ---- 동작
    def _on_user_move(self, _e=None):
        self.active = True
        self._refresh_info()

    def set_value(self, v):
        v = max(TICK_MIN, min(TICK_MAX, int(v)))
        self.value.set(v)
        self.active = True
        self._refresh_info()

    def nudge(self, d):
        self.set_value(self.value.get() + d)

    def off(self):
        self.active = False
        self.last_sent = None
        self.app.link.send(f"F {self.ch}")
        self._refresh_info()

    def store(self, a):
        if not self.active and not messagebox.askyesno(
                "확인", f"CH{self.ch} 는 현재 출력 OFF 상태입니다.\n그래도 {self.value.get()} 값을 {a}° 로 저장할까요?"):
            return
        self.points[a] = self.value.get()
        self._refresh_points()
        self.app.autosave()
        self.app.log(f"CH{self.ch} {a}° = {self.points[a]}")

    def goto_point(self, a):
        p = self.points[a]
        if p is None:
            messagebox.showinfo("알림", f"CH{self.ch} 의 {a}° 값이 아직 저장되지 않았습니다.")
            return
        self.set_value(p)

    def goto_angle(self):
        if any(self.points[a] is None for a in ANGLES):
            messagebox.showinfo("알림", f"CH{self.ch}: 0°/90°/180° 세 값을 모두 저장한 뒤 사용할 수 있습니다.")
            return
        try:
            deg = float(self.test_angle.get())
        except ValueError:
            messagebox.showerror("오류", "각도를 숫자로 입력해 주세요.")
            return
        self.set_value(angle_to_ticks(self.points, deg))

    # ---- 저장/불러오기
    def to_dict(self):
        return {"ch": self.ch, "name": self.name.get(),
                "p0": self.points[0], "p90": self.points[90], "p180": self.points[180]}

    def from_dict(self, d):
        self.name.set(d.get("name", self.name.get()))
        for a in ANGLES:
            v = d.get(f"p{a}")
            self.points[a] = int(v) if v is not None else None
        self._refresh_points()


# ---------------------------------------------------------------- 메인 앱
class App:
    def __init__(self, root):
        self.root = root
        root.title("MG996R x12 PWM 캘리브레이션 - 클로드 CH0,1,2,7,4,8 / 지피티 CH10~15 (PCA9685)")
        root.geometry("1180x900")
        self.rxq = queue.Queue()
        self.link = SerialLink(self.rxq)
        self.ready = False

        self._build_toolbar()
        self._build_log()
        # 12채널을 스크롤 가능한 한 화면에
        outer = ttk.Frame(root)
        outer.pack(fill="both", expand=True)
        canvas = tk.Canvas(outer, highlightthickness=0)
        sb = ttk.Scrollbar(outer, orient="vertical", command=canvas.yview)
        body = ttk.Frame(canvas)
        body.bind("<Configure>", lambda e: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.create_window((0, 0), window=body, anchor="nw")
        canvas.configure(yscrollcommand=sb.set)
        canvas.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")
        canvas.bind_all("<MouseWheel>", lambda e: canvas.yview_scroll(int(-e.delta / 120), "units"))
        self.rows = []
        for owner, title in (("클로드", " 클로드 (ASM_RobotArm6)  -  J1~J6 = 보드 1,2,3,8,5,9번 = CH0,CH1,CH2,CH7,CH4,CH8 "),
                             ("지피티", " 지피티 (R6_MarkedGussets)  -  보드 11~16번 = CH10~CH15 ")):
            grp = ttk.LabelFrame(body, text=title)
            grp.pack(fill="x", padx=6, pady=6)
            bar = ttk.Frame(grp)
            bar.pack(fill="x", padx=8, pady=2)
            ttk.Button(bar, text=f"{owner} 전체 90°", command=lambda o=owner: self.group_90(o)).pack(side="left")
            ttk.Button(bar, text=f"{owner} 전체 OFF", command=lambda o=owner: self.group_off(o)).pack(side="left", padx=4)
            for ch, name, ow in CHANNELS:
                if ow == owner:
                    r = ServoRow(self, grp, ch, name, ow)
                    r.owner = ow
                    self.rows.append(r)
        self.by_ch = {r.ch: r for r in self.rows}

        if os.path.exists(CALIB_FILE):
            self.load_file(CALIB_FILE, quiet=True)
        elif os.path.exists(OLD_CALIB_FILE):
            # 처음 실행: 예전 측정값을 새 채널로 옮겨 불러옴 (예전 json 은 그대로 둠)
            self.load_file(OLD_CALIB_FILE, quiet=True, remap=OLD_TO_NEW_CH)
            self.autosave()
            self.log("예전 servo_calib.json 값을 새 채널(CH3->CH7, CH5->CH8)로 옮겨 servo_calib_v2.json 에 저장 (원본 유지)")
        self.refresh_ports()
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.after(SEND_INTERVAL_MS, self._send_loop)
        root.after(50, self._poll_rx)

    # ---- UI 구성
    def _build_toolbar(self):
        tb = ttk.Frame(self.root)
        tb.pack(fill="x", padx=8, pady=6)
        ttk.Label(tb, text="포트").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(tb, textvariable=self.port_var, width=28, state="readonly")
        self.port_cb.pack(side="left", padx=4)
        ttk.Button(tb, text="새로고침", command=self.refresh_ports).pack(side="left")
        self.conn_btn = ttk.Button(tb, text="연결", command=self.toggle_connect)
        self.conn_btn.pack(side="left", padx=4)
        self.status = tk.StringVar(value="연결 안 됨")
        ttk.Label(tb, textvariable=self.status, foreground="#b00").pack(side="left", padx=8)

        ttk.Button(tb, text="calib.h 내보내기", command=self.export_header).pack(side="right")
        ttk.Button(tb, text="다른 이름 저장", command=self.save_as).pack(side="right", padx=2)
        ttk.Button(tb, text="불러오기", command=self.load_dialog).pack(side="right", padx=2)
        ttk.Button(tb, text="전체 OFF", command=self.all_off).pack(side="right", padx=8)
        ttk.Button(tb, text="calib.h 를 제어기 폴더에 바로 저장", command=self.export_to_controller).pack(side="right", padx=8)
        ttk.Button(tb, text="전체 90°", command=self.all_90).pack(side="right")

    def _build_log(self):
        lf = ttk.LabelFrame(self.root, text=" 로그 ")
        lf.pack(side="bottom", fill="x", padx=8, pady=(4, 8))
        self.log_text = tk.Text(lf, height=6, state="disabled", font=("Consolas", 9))
        self.log_text.pack(fill="both", expand=True)

    def log(self, msg):
        self.log_text.configure(state="normal")
        self.log_text.insert("end", time.strftime("%H:%M:%S ") + msg + "\n")
        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    # ---- 연결
    def refresh_ports(self):
        ports = [f"{p.device} - {p.description}" for p in serial.tools.list_ports.comports()]
        self.port_cb["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def toggle_connect(self):
        if self.link.connected:
            self.all_off()
            self.link.close()
            self.ready = False
            self.conn_btn.config(text="연결")
            self.status.set("연결 안 됨")
            self.log("연결 해제")
            return
        sel = self.port_var.get()
        if not sel:
            messagebox.showwarning("알림", "포트를 선택해 주세요.")
            return
        port = sel.split(" - ")[0]
        try:
            self.link.open(port)
        except Exception as e:
            messagebox.showerror("연결 실패", str(e))
            return
        self.ready = False
        for r in self.rows:           # 보드 리셋 후 모든 채널은 OFF 상태
            r.active = False
            r.last_sent = None
            r._refresh_info()
        self.conn_btn.config(text="해제")
        self.status.set(f"{port} 연결됨 - 보드 응답 대기...")
        self.log(f"{port} 열림")
        # 보드가 리셋되지 않는 경우를 대비해 2.5초 후 상태 질의
        self.root.after(2500, lambda: (not self.ready) and self.link.send("?"))

    def _poll_rx(self):
        try:
            while True:
                line = self.rxq.get_nowait()
                if line.startswith("READY"):
                    self.ready = True
                    self.status.set(f"준비 완료  ({line})")
                    self.log(line)
                elif line.startswith("OK P"):
                    pass              # 슬라이더 응답은 로그 생략
                else:
                    self.log(line)
        except queue.Empty:
            pass
        self.root.after(50, self._poll_rx)

    def _send_loop(self):
        if self.link.connected and self.ready:
            for r in self.rows:
                if r.active:
                    v = r.value.get()
                    if v != r.last_sent and self.link.send(f"P {r.ch} {v}"):
                        r.last_sent = v
        self.root.after(SEND_INTERVAL_MS, self._send_loop)

    # ---- 일괄 동작
    def all_off(self):
        for r in self.rows:
            r.active = False
            r.last_sent = None
            r._refresh_info()
        self.link.send("X")

    def group_90(self, owner):
        for r in self.rows:
            if r.owner == owner:
                r.set_value(r.points[90] if r.points[90] is not None else TICK_DEFAULT)

    def group_off(self, owner):
        for r in self.rows:
            if r.owner == owner:
                r.off()

    def all_90(self):
        for r in self.rows:
            r.set_value(r.points[90] if r.points[90] is not None else TICK_DEFAULT)

    # ---- 파일
    def _data(self):
        return {"pwm_freq": PWM_FREQ, "unit": "pca9685_ticks",
                "channels": [r.to_dict() for r in self.rows]}

    def autosave(self):
        try:
            with open(CALIB_FILE, "w", encoding="utf-8") as f:
                json.dump(self._data(), f, ensure_ascii=False, indent=2)
        except Exception as e:
            self.log(f"[에러] 자동 저장 실패: {e}")

    def save_as(self):
        path = filedialog.asksaveasfilename(defaultextension=".json", filetypes=[("JSON", "*.json")])
        if path:
            with open(path, "w", encoding="utf-8") as f:
                json.dump(self._data(), f, ensure_ascii=False, indent=2)
            self.log(f"저장: {path}")

    def load_dialog(self):
        path = filedialog.askopenfilename(filetypes=[("JSON", "*.json")])
        if path:
            self.load_file(path)
            self.autosave()

    def load_file(self, path, quiet=False, remap=None):
        if not os.path.exists(path):
            return
        try:
            with open(path, encoding="utf-8") as f:
                data = json.load(f)
            for d in data.get("channels", []):
                ch = d.get("ch")
                if remap and ch in remap:
                    d = dict(d, ch=remap[ch])
                    d.pop("name", None)          # 새 채널의 기본 이름 사용
                    ch = d["ch"]
                if isinstance(ch, int) and ch in self.by_ch:
                    self.by_ch[ch].from_dict(d)
            self.log(f"불러옴: {path}")
        except Exception as e:
            if not quiet:
                messagebox.showerror("불러오기 실패", str(e))
            self.log(f"[에러] 불러오기 실패: {e}")

    def export_header(self):
        missing = [f"CH{r.ch} {a}°" for r in self.rows for a in ANGLES if r.points[a] is None]
        if missing and not messagebox.askyesno(
                "미완료 항목", "저장되지 않은 값이 있습니다 (기본값으로 채움):\n" +
                ", ".join(missing) + "\n\n계속할까요?"):
            return
        path = filedialog.asksaveasfilename(initialfile="calib.h", defaultextension=".h",
                                            filetypes=[("C header", "*.h")])
        if not path:
            return
        self.write_header(path)

    def export_to_controller(self):
        """듀얼 제어기 펌웨어 폴더의 calib.h 에 바로 저장"""
        path = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..",
                                             "robot_dual_gui_go", "robot_dual_gui", "arduino",
                                             "dual_servo_controller", "calib.h"))
        missing = [f"CH{r.ch} {a}°" for r in self.rows for a in ANGLES if r.points[a] is None]
        if missing and not messagebox.askyesno("미완료 항목", "저장되지 않은 값이 있습니다 (기본값으로 채움):\n"
                                                + ", ".join(missing) + "\n\n계속할까요?"):
            return
        self.write_header(path)
        messagebox.showinfo("저장", path + "\n\n아두이노 IDE 에서 dual_servo_controller.ino 를 다시 업로드하세요.")

    def write_header(self, path):
        defaults = {0: 102, 90: TICK_DEFAULT, 180: 512}

        def arr(a):
            vals = []
            for ch in range(16):
                r = self.by_ch.get(ch)
                vals.append(str(r.points[a] if r is not None and r.points[a] is not None else defaults[a]))
            return ", ".join(vals)

        nm = {6: "C-GRIP", 9: "G-GRIP"}
        names = ", ".join('"%s"' % (self.by_ch[ch].name.get() if ch in self.by_ch else nm.get(ch, "-")) for ch in range(16))
        text = f"""// 자동 생성: servo_calib_gui.py  ({time.strftime('%Y-%m-%d %H:%M')})
// 단위: PCA9685 tick (PWM {PWM_FREQ}Hz, oscillator 27MHz 설정 기준)
#pragma once
#include <Arduino.h>

// 클로드 J1,J2,J3,J4,J5,J6 = CH0,CH1,CH2,CH7,CH4,CH8 / 지피티 J1~J6 = CH10~15 / CH6·CH9 그리퍼는 펌웨어 GRIP_MIN/MAX_US 사용
const uint8_t  SERVO_COUNT = 16;   // 인덱스 = PCA9685 채널
const char*    SERVO_NAME[SERVO_COUNT] = {{ {names} }};
const uint16_t SERVO_P0[SERVO_COUNT]   = {{ {arr(0)} }};
const uint16_t SERVO_P90[SERVO_COUNT]  = {{ {arr(90)} }};
const uint16_t SERVO_P180[SERVO_COUNT] = {{ {arr(180)} }};

// 0~90, 90~180 구간별 선형 보간 (P0 > P180 인 역방향 서보도 동작)
inline uint16_t angleToTicks(uint8_t i, float deg) {{   // i = 채널 번호
  if (deg < 0) deg = 0;
  if (deg > 180) deg = 180;
  float v;
  if (deg <= 90) v = SERVO_P0[i]  + ((float)SERVO_P90[i]  - SERVO_P0[i])  * deg / 90.0f;
  else           v = SERVO_P90[i] + ((float)SERVO_P180[i] - SERVO_P90[i]) * (deg - 90.0f) / 90.0f;
  return (uint16_t)(v + 0.5f);
}}
"""
        with open(path, "w", encoding="utf-8") as f:
            f.write(text)
        self.log(f"calib.h 내보냄: {path}")

    def on_close(self):
        if self.link.connected:
            self.link.send("X")
            time.sleep(0.05)
            self.link.close()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    App(root)
    root.mainloop()
