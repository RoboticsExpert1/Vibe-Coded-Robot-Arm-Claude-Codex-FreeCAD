#!/usr/bin/env python3
"""
MG996R x12 (two robots, one PCA9685) 0° / 90° / 180° PWM calibration GUI
- Claude (ASM_RobotArm6) J1~J6 = CH0,CH1,CH2,CH7,CH4,CH8 (board pins 1,2,3,8,5,9), GPT (R6_MarkedGussets) J1~J6 = CH10~CH15 (pins 11~16)
- Values are saved in servo_calib_v2.json. The old servo_calib.json (CH0~5 layout) is only read once to migrate it and is never modified
- Measure all 12 channels on one screen and export calib.h as a full CH0~CH15 table
- Upload servo_calib_firmware.ino to the Arduino before use
- Required package: pip install pyserial
- Value unit: PCA9685 tick (0~4095, 1 tick ≈ 4.88 us at 50 Hz)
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
    raise SystemExit("pyserial is required:  pip install pyserial")

# (channel, default name, owner)
# 2026-12-03 channel change: Claude J4 CH3->CH7, J6 CH5->CH8 (same as dual_layout.py / dual_servo_controller.ino)
CLAUDE_CH = [0, 1, 2, 7, 4, 8]
CHANNELS = [(c, "C-J%d" % (j + 1), "Claude") for j, c in enumerate(CLAUDE_CH)] + \
           [(c, "G-J%d" % (c - 9), "GPT") for c in range(10, 16)]
NUM_SERVOS = len(CHANNELS)
BAUD = 115200
TICK_MIN, TICK_MAX = 80, 620      # keep identical to the firmware
TICK_DEFAULT = 307                # ≈ 1500 us (roughly centered)
PWM_FREQ = 50
ANGLES = (0, 90, 180)
SEND_INTERVAL_MS = 30             # slider command send interval (throttle)
HERE = os.path.dirname(os.path.abspath(__file__))
CALIB_FILE = os.path.join(HERE, "servo_calib_v2.json")      # for the new channel layout (auto-saved)
OLD_CALIB_FILE = os.path.join(HERE, "servo_calib.json")     # old layout (CH0~5) measurements: read-only, never written
OLD_TO_NEW_CH = {3: 7, 5: 8}                                # channels the servos moved to when loading the old file


def ticks_to_us(t):
    return t * 1_000_000 / PWM_FREQ / 4096


def angle_to_ticks(points, deg):
    """Piecewise linear interpolation through the three points 0/90/180 (same as angleToTicks in the firmware)"""
    deg = max(0.0, min(180.0, float(deg)))
    if deg <= 90:
        a, b, t = points[0], points[90], deg / 90
    else:
        a, b, t = points[90], points[180], (deg - 90) / 90
    return int(round(a + (b - a) * t))


# ---------------------------------------------------------------- serial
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
                self.rxq.put(f"[error] send failed: {e}")
                return False

    def _reader(self):
        buf = b""
        while not self._stop.is_set():
            try:
                data = self.ser.read(64)
            except Exception as e:
                self.rxq.put(f"[error] receive failed: {e}")
                break
            if data:
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    text = line.decode(errors="replace").strip()
                    if text:
                        self.rxq.put(text)


# ---------------------------------------------------------------- UI for one channel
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
        self.active = False      # True = currently outputting the value (or about to)
        self.last_sent = None

        f = ttk.LabelFrame(parent, text=f" Pin {ch + 1} = CH{ch}   {owner} ")
        f.pack(fill="x", padx=8, pady=4)

        # row 1: name, slider, fine adjust, current value, OFF
        r1 = ttk.Frame(f)
        r1.pack(fill="x", padx=6, pady=(4, 2))
        ttk.Label(r1, text="Name").pack(side="left")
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

        # row 2: save / go to 0/90/180, angle test
        r2 = ttk.Frame(f)
        r2.pack(fill="x", padx=6, pady=(2, 6))
        for a in ANGLES:
            ttk.Button(r2, text=f"Save {a}°", width=8,
                       command=lambda a=a: self.store(a)).pack(side="left")
            ttk.Label(r2, textvariable=self.point_vars[a], width=16,
                      font=("Consolas", 10)).pack(side="left", padx=2)
            ttk.Button(r2, text="Go", width=5,
                       command=lambda a=a: self.goto_point(a)).pack(side="left", padx=(0, 12))

        ttk.Label(r2, text="Angle test").pack(side="left", padx=(8, 2))
        ttk.Entry(r2, textvariable=self.test_angle, width=5).pack(side="left")
        ttk.Button(r2, text="° Go", command=self.goto_angle).pack(side="left", padx=2)

        self.value.trace_add("write", lambda *_: self._refresh_info())
        self._refresh_info()

    # ---- display
    def _refresh_info(self):
        try:
            v = self.value.get()
        except tk.TclError:
            return
        state = "ON" if self.active else "OFF"
        self.info.set(f"{v:4d} ({ticks_to_us(v):6.0f}us) {state}")

    def _refresh_points(self):
        for a in ANGLES:
            p = self.points[a]
            self.point_vars[a].set("—" if p is None else f"{p} ({ticks_to_us(p):.0f}us)")

    # ---- actions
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
                "Confirm", f"CH{self.ch}  is currently OFF.\nSave the value {self.value.get()} as {a}° anyway?"):
            return
        self.points[a] = self.value.get()
        self._refresh_points()
        self.app.autosave()
        self.app.log(f"CH{self.ch} {a}° = {self.points[a]}")

    def goto_point(self, a):
        p = self.points[a]
        if p is None:
            messagebox.showinfo("Notice", f"CH{self.ch} has no saved value for {a}° yet.")
            return
        self.set_value(p)

    def goto_angle(self):
        if any(self.points[a] is None for a in ANGLES):
            messagebox.showinfo("Notice", f"CH{self.ch}: save all three values 0°/90°/180° before using this.")
            return
        try:
            deg = float(self.test_angle.get())
        except ValueError:
            messagebox.showerror("Error", "Enter the angle as a number.")
            return
        self.set_value(angle_to_ticks(self.points, deg))

    # ---- save / load
    def to_dict(self):
        return {"ch": self.ch, "name": self.name.get(),
                "p0": self.points[0], "p90": self.points[90], "p180": self.points[180]}

    def from_dict(self, d):
        self.name.set(d.get("name", self.name.get()))
        for a in ANGLES:
            v = d.get(f"p{a}")
            self.points[a] = int(v) if v is not None else None
        self._refresh_points()


# ---------------------------------------------------------------- main app
class App:
    def __init__(self, root):
        self.root = root
        root.title("MG996R x12 PWM calibration - Claude CH0,1,2,7,4,8 / GPT CH10~15 (PCA9685)")
        root.geometry("1180x900")
        self.rxq = queue.Queue()
        self.link = SerialLink(self.rxq)
        self.ready = False

        self._build_toolbar()
        self._build_log()
        # all 12 channels on one scrollable screen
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
        for owner, title in (("Claude", " Claude (ASM_RobotArm6)  -  J1~J6 = board pins 1,2,3,8,5,9 = CH0,CH1,CH2,CH7,CH4,CH8 "),
                             ("GPT", " GPT (R6_MarkedGussets)  -  board pins 11~16 = CH10~CH15 ")):
            grp = ttk.LabelFrame(body, text=title)
            grp.pack(fill="x", padx=6, pady=6)
            bar = ttk.Frame(grp)
            bar.pack(fill="x", padx=8, pady=2)
            ttk.Button(bar, text=f"{owner} all 90°", command=lambda o=owner: self.group_90(o)).pack(side="left")
            ttk.Button(bar, text=f"{owner} all OFF", command=lambda o=owner: self.group_off(o)).pack(side="left", padx=4)
            for ch, name, ow in CHANNELS:
                if ow == owner:
                    r = ServoRow(self, grp, ch, name, ow)
                    r.owner = ow
                    self.rows.append(r)
        self.by_ch = {r.ch: r for r in self.rows}

        if os.path.exists(CALIB_FILE):
            self.load_file(CALIB_FILE, quiet=True)
        elif os.path.exists(OLD_CALIB_FILE):
            # first run: migrate the old measurements to the new channels (the old json is left untouched)
            self.load_file(OLD_CALIB_FILE, quiet=True, remap=OLD_TO_NEW_CH)
            self.autosave()
            self.log("Migrated the old servo_calib.json values to the new channels (CH3->CH7, CH5->CH8) and saved them to servo_calib_v2.json (original kept)")
        self.refresh_ports()
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.after(SEND_INTERVAL_MS, self._send_loop)
        root.after(50, self._poll_rx)

    # ---- build UI
    def _build_toolbar(self):
        tb = ttk.Frame(self.root)
        tb.pack(fill="x", padx=8, pady=6)
        ttk.Label(tb, text="Port").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(tb, textvariable=self.port_var, width=28, state="readonly")
        self.port_cb.pack(side="left", padx=4)
        ttk.Button(tb, text="Refresh", command=self.refresh_ports).pack(side="left")
        self.conn_btn = ttk.Button(tb, text="Connect", command=self.toggle_connect)
        self.conn_btn.pack(side="left", padx=4)
        self.status = tk.StringVar(value="Not connected")
        ttk.Label(tb, textvariable=self.status, foreground="#b00").pack(side="left", padx=8)

        ttk.Button(tb, text="Export calib.h", command=self.export_header).pack(side="right")
        ttk.Button(tb, text="Save as...", command=self.save_as).pack(side="right", padx=2)
        ttk.Button(tb, text="Load", command=self.load_dialog).pack(side="right", padx=2)
        ttk.Button(tb, text="All OFF", command=self.all_off).pack(side="right", padx=8)
        ttk.Button(tb, text="Save calib.h straight into the controller folder", command=self.export_to_controller).pack(side="right", padx=8)
        ttk.Button(tb, text="All 90°", command=self.all_90).pack(side="right")

    def _build_log(self):
        lf = ttk.LabelFrame(self.root, text=" Log ")
        lf.pack(side="bottom", fill="x", padx=8, pady=(4, 8))
        self.log_text = tk.Text(lf, height=6, state="disabled", font=("Consolas", 9))
        self.log_text.pack(fill="both", expand=True)

    def log(self, msg):
        self.log_text.configure(state="normal")
        self.log_text.insert("end", time.strftime("%H:%M:%S ") + msg + "\n")
        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    # ---- connection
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
            self.conn_btn.config(text="Connect")
            self.status.set("Not connected")
            self.log("Disconnected")
            return
        sel = self.port_var.get()
        if not sel:
            messagebox.showwarning("Notice", "Please select a port.")
            return
        port = sel.split(" - ")[0]
        try:
            self.link.open(port)
        except Exception as e:
            messagebox.showerror("Connection failed", str(e))
            return
        self.ready = False
        for r in self.rows:           # after a board reset all channels are OFF
            r.active = False
            r.last_sent = None
            r._refresh_info()
        self.conn_btn.config(text="Disconnect")
        self.status.set(f"{port} connected - waiting for the board...")
        self.log(f"{port} opened")
        # query the status after 2.5 s in case the board does not reset
        self.root.after(2500, lambda: (not self.ready) and self.link.send("?"))

    def _poll_rx(self):
        try:
            while True:
                line = self.rxq.get_nowait()
                if line.startswith("READY"):
                    self.ready = True
                    self.status.set(f"Ready  ({line})")
                    self.log(line)
                elif line.startswith("OK P"):
                    pass              # slider replies are not logged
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

    # ---- batch actions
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

    # ---- files
    def _data(self):
        return {"pwm_freq": PWM_FREQ, "unit": "pca9685_ticks",
                "channels": [r.to_dict() for r in self.rows]}

    def autosave(self):
        try:
            with open(CALIB_FILE, "w", encoding="utf-8") as f:
                json.dump(self._data(), f, ensure_ascii=False, indent=2)
        except Exception as e:
            self.log(f"[error] auto-save failed: {e}")

    def save_as(self):
        path = filedialog.asksaveasfilename(defaultextension=".json", filetypes=[("JSON", "*.json")])
        if path:
            with open(path, "w", encoding="utf-8") as f:
                json.dump(self._data(), f, ensure_ascii=False, indent=2)
            self.log(f"Saved: {path}")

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
                    d.pop("name", None)          # use the new channel's default name
                    ch = d["ch"]
                if isinstance(ch, int) and ch in self.by_ch:
                    self.by_ch[ch].from_dict(d)
            self.log(f"Loaded: {path}")
        except Exception as e:
            if not quiet:
                messagebox.showerror("Load failed", str(e))
            self.log(f"[error] load failed: {e}")

    def export_header(self):
        missing = [f"CH{r.ch} {a}°" for r in self.rows for a in ANGLES if r.points[a] is None]
        if missing and not messagebox.askyesno(
                "Incomplete items", "Some values are not saved (filled with defaults):\n" +
                ", ".join(missing) + "\n\nContinue?"):
            return
        path = filedialog.asksaveasfilename(initialfile="calib.h", defaultextension=".h",
                                            filetypes=[("C header", "*.h")])
        if not path:
            return
        self.write_header(path)

    def export_to_controller(self):
        """Save straight to calib.h in the dual controller firmware folder"""
        path = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..",
                                             "robot_dual_gui_go", "robot_dual_gui", "arduino",
                                             "dual_servo_controller", "calib.h"))
        missing = [f"CH{r.ch} {a}°" for r in self.rows for a in ANGLES if r.points[a] is None]
        if missing and not messagebox.askyesno("Incomplete items", "Some values are not saved (filled with defaults):\n"
                                                + ", ".join(missing) + "\n\nContinue?"):
            return
        self.write_header(path)
        messagebox.showinfo("Saved", path + "\n\nRe-upload dual_servo_controller.ino from the Arduino IDE.")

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
        text = f"""// Auto-generated: servo_calib_gui.py  ({time.strftime('%Y-%m-%d %H:%M')})
// Unit: PCA9685 tick (PWM {PWM_FREQ} Hz, oscillator set to 27 MHz)
#pragma once
#include <Arduino.h>

// Claude J1,J2,J3,J4,J5,J6 = CH0,CH1,CH2,CH7,CH4,CH8 / GPT J1~J6 = CH10~15 / the CH6·CH9 grippers use GRIP_MIN/MAX_US in the firmware
const uint8_t  SERVO_COUNT = 16;   // index = PCA9685 channel
const char*    SERVO_NAME[SERVO_COUNT] = {{ {names} }};
const uint16_t SERVO_P0[SERVO_COUNT]   = {{ {arr(0)} }};
const uint16_t SERVO_P90[SERVO_COUNT]  = {{ {arr(90)} }};
const uint16_t SERVO_P180[SERVO_COUNT] = {{ {arr(180)} }};

// piecewise linear interpolation over 0~90 and 90~180 (also works for reversed servos where P0 > P180)
inline uint16_t angleToTicks(uint8_t i, float deg) {{   // i = channel number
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
        self.log(f"calib.h exported: {path}")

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
