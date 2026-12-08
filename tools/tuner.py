#!/usr/bin/env python3
"""
tuner.py - slider board for the motors5_move firmware.

Drag a slider and the value goes straight to the real actuator (over the same
serial commands you type in PuTTY: i4 kp 10, i4 v 8 ...).

    python3 tools/tuner.py                 # default port /dev/ttyACM0
    python3 tools/tuner.py /dev/ttyACM1

Close PuTTY / pio device monitor first: only one program can use the port.

Keys in this window:  Esc or Space = STOP (all motors off),  1..5 = select joint

Isaac Sim link: isaac-sim/real_link.py (inside Isaac) sends the sim arm's joint angles here over UDP;
tick "Follow Isaac Sim" and the enabled joints follow them. The real angles are always sent back.
"""
import os
import queue
import json
import re
import shutil
import socket
import subprocess
import sys
import threading
import time
import tkinter as tk
from collections import deque
from tkinter import messagebox

try:
    import serial
except ImportError:
    sys.exit("pyserial missing:  pip install pyserial")

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.dirname(HERE)
MAIN_CPP = os.path.join(PROJECT, "src", "main.cpp")
BAUD = 500000                 # = SERIAL_BAUD in src/main.cpp (and rosbridge 1.py)
NUM = 5
SEND_PERIOD_S = 0.10          # while dragging: at most 10 commands per second
HOLD_SYNC_S = 1.5             # after you touch a slider, the board does not overwrite it
PLOT_SECONDS = 15.0

# Isaac Sim link (isaac-sim/real_link.py)
SIM_HOST = "127.0.0.1"
SIM_IN_PORT = 5555            # sim joint targets arrive here
SIM_OUT_PORT = 5556           # real joint angles go there
SIM_CMD_PERIOD_S = 0.04       # at most 25 goal commands per second per joint
SIM_DEADBAND_DEG = 0.05       # smaller changes are not sent
SIM_DEADBAND_VEL = 1.0        # deg/s: a speed change this big is sent even if the angle did not move
SIM_STALE_S = 0.5             # no sim data for this long = stop following (motors hold)

# name, firmware word for "i" command, label, unit, resolution, fallback min/max
PARAMS = [
    ("POS", "p",  "Position",      "deg",      0.5,  -90.0, 90.0),
    ("VEL", "v",  "Speed",         "deg/s",    1.0,    1.0, 60.0),
    ("ACC", "a",  "Acceleration",  "deg/s²",   1.0,    1.0, 400.0),
    ("KP",  "kp", "Stiffness KP",  "Nm/rad",   0.5,    0.0, 60.0),
    ("KD",  "kd", "Damping KD",    "Nm·s/rad", 0.05,   0.0, 3.0),
    ("TRQ", "t",  "Torque TRQ",    "Nm",       0.05,  -4.0, 4.0),
]
HELP = {
    "POS": "where the joint goes (needs Enable)",
    "VEL": "top speed - lower = slower",
    "ACC": "how gently it starts/stops - lower = smoother",
    "KP":  "spring force - lower = softer, higher = holds stronger",
    "KD":  "brake/damping - raise if it wobbles, lower if it buzzes",
    "TRQ": "constant extra push (gravity help), 0 = none",
}

ANSI = re.compile(r"\x1b\[[0-9;?<]*[A-Za-z]|\x1b[78]")
RE_JOINT = re.compile(
    r"^J(\d) (EN |off|NR |OFF|FLT|---)\s+(-?\d+)\[.{10,}?\](-?\d+)"
    r"(?:\s+p=\s*(-?[\d.]+)\s+g=\s*(-?[\d.]+|-)\s+(\d+)C)?")
RE_JOINT_SCROLL = re.compile(
    r"^J(\d) RS\d\d id=\d+ \| (EN|off) +pos=(-?[\d.]+)(?: goal=(-?[\d.]+))?.*?tq=(-?[\d.]+) T=([\d.]+)C")
RE_IMP = re.compile(r"^J(\d) imp:(.*)")
RE_IMP_VAL = re.compile(r"(POS|VEL|ACC|KP|KD|TRQ) ([+-]?[\d.]+|-)")
RE_TABLE_ROW = re.compile(r"/\* J(\d) (RS\d\d) \*/ \{([^}]*)\}")
NOISE = re.compile(r"^(=== 5 JOINTS|t=[\d.]+s|---- messages|---- t=|J\d (EN |off|NR |OFF|FLT|---) |J\d imp:|//|JointImpedance|  /\*|\};)")


class Link:
    """Serial port + reader thread -> queue of clean text lines."""

    def __init__(self):
        self.ser = None
        self.q = queue.Queue()
        self.lock = threading.Lock()
        self.alive = False

    def open(self, port):
        self.ser = serial.Serial(port, BAUD, timeout=0.05)
        try:
            self.ser.write(b"w")          # stop the R2 data lines rosbridge may have switched on
        except serial.SerialException:
            pass
        self.alive = True
        threading.Thread(target=self._reader, daemon=True).start()

    def close(self):
        self.alive = False
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    def send(self, text):
        if not self.ser:
            return False
        with self.lock:
            try:
                self.ser.write(text.encode())
                return True
            except Exception as e:
                self.q.put(("error", str(e)))
                return False

    def _reader(self):
        buf = ""
        while self.alive:
            try:
                data = self.ser.read(4096)
            except serial.SerialException as e:
                # "device reports readiness to read but returned no data": another program read the
                # port at the same moment. Not a real disconnect - keep going. Only give up when the
                # device itself is gone (unplugged / renamed).
                if "returned no data" in str(e) and os.path.exists(self.ser.port):
                    time.sleep(0.01)
                    continue
                self.q.put(("error", str(e)))
                break
            except Exception as e:
                self.q.put(("error", str(e)))
                break
            if not data:
                continue
            buf += data.decode(errors="replace")
            while "\n" in buf:
                line, buf = buf.split("\n", 1)
                line = ANSI.sub("", line).replace("\r", "").rstrip()
                if line:
                    self.q.put(("line", line))


class SimLink:
    """UDP link with isaac-sim/real_link.py. Pure logic, no Tk, so it can be tested."""

    def __init__(self, host=SIM_HOST, in_port=SIM_IN_PORT, out_port=SIM_OUT_PORT):
        self.out = (host, out_port)
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.rx.bind((host, in_port))
        self.rx.setblocking(False)
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.q = {}              # joint -> sim target in real degrees
        self.v = {}              # joint -> sim joint speed in real deg/s (if Isaac sends it)
        self.t = 0.0             # time of the last sim packet
        self.sent = {}           # joint -> (deg, time) of the last goal sent

    def receive(self, now):
        while True:
            try:
                data, _ = self.rx.recvfrom(4096)
            except (BlockingIOError, OSError):
                return
            try:
                msg = json.loads(data.decode())
                q = {int(k): float(v) for k, v in msg.get("q", {}).items()}
                v = {int(k): float(x) for k, x in msg.get("v", {}).items()}
            except (ValueError, AttributeError, TypeError):
                continue
            self.q.update(q)
            self.v.update(v)
            self.t = now

    def fresh(self, now):
        return now - self.t < SIM_STALE_S

    def commands(self, joints, now):
        """Goal commands for enabled joints whose sim target moved: "a4 12.50 8.0\r" (angle + speed: the
        board keeps the goal moving at that speed between messages = smooth) or "a4 12.5\r" (angle only)."""
        out = []
        if not self.fresh(now):
            return out
        for j, deg in sorted(self.q.items()):
            js = joints.get(j)
            if js is None or js["st"] != "EN":
                self.sent.pop(j, None)
                continue
            deg = max(js["lo"], min(js["hi"], deg))       # firmware limits: no "clamped" spam
            vel = self.v.get(j)
            if vel is not None and not (js["lo"] < deg < js["hi"]):
                vel = 0.0                                  # at a limit: do not run into it
            last = self.sent.get(j)
            if last:
                if now - last[1] < SIM_CMD_PERIOD_S:
                    continue
                moved = abs(deg - last[0]) >= SIM_DEADBAND_DEG
                sped = vel is not None and abs(vel - last[2]) >= SIM_DEADBAND_VEL
                if not (moved or sped):
                    continue
            self.sent[j] = (deg, now, vel if vel is not None else 0.0)
            out.append(f"a{j} {deg:.2f} {vel:.1f}\r" if vel is not None else f"a{j} {deg:.1f}\r")
        return out

    def send_real(self, joints):
        msg = {"real": {str(j): {"p": js["p"], "st": js["st"]} for j, js in joints.items()}}
        try:
            self.tx.sendto(json.dumps(msg).encode(), self.out)
        except OSError:
            pass

    def close(self):
        self.rx.close()
        self.tx.close()


class Tuner(tk.Tk):
    def __init__(self, port):
        super().__init__()
        self.title("motors5 tuner - sliders go straight to the motor")
        self.geometry("980x760")
        self.minsize(900, 680)
        self.link = Link()
        self.port = tk.StringVar(value=port)
        self.sel = tk.IntVar(value=4)
        self.joint = {i: {"st": "?", "p": None, "g": None, "temp": None, "lo": -90.0, "hi": 90.0}
                      for i in range(1, NUM + 1)}
        self.caps = {}                      # joint -> dict param -> (lo, hi)
        self.table = {}                     # joint -> (model, [10 floats]) from 'g'
        self.touched = {}                   # param -> time the user last moved it
        self.pending = {}                   # param -> value waiting to be sent
        self.last_send = {}
        self.hist = deque()                 # (t, pos, goal) of the selected joint
        self.waiting_table_for_save = False
        self.dragging = None                # slider the mouse is holding (only that one sends)
        self.sim_follow = tk.BooleanVar(value=False)
        try:
            self.sim = SimLink()
        except OSError as e:                # port busy: a second tuner is running
            self.sim = None
            print(f"[tuner] Isaac Sim link off: {e}")
        self._build()
        self.bind_all("<Escape>", lambda e: self.stop())
        self.bind_all("<space>", self._space)
        for k in range(1, NUM + 1):
            self.bind_all(str(k), self._digit)
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.after(30, self.poll)
        self.after(100, self.connect)

    # ------------------------------------------------------------------ UI
    def _build(self):
        top = tk.Frame(self, padx=8, pady=6)
        top.pack(fill="x")
        tk.Label(top, text="Port").pack(side="left")
        tk.Entry(top, textvariable=self.port, width=14).pack(side="left", padx=4)
        self.btn_conn = tk.Button(top, text="Connect", command=self.toggle_connect, width=10)
        self.btn_conn.pack(side="left")
        self.lbl_conn = tk.Label(top, text="not connected", fg="#a00")
        self.lbl_conn.pack(side="left", padx=8)
        tk.Button(top, text="STOP  (Esc / Space)", bg="#c62828", fg="white",
                  activebackground="#e53935", font=("Sans", 13, "bold"),
                  command=self.stop, padx=16, pady=6).pack(side="right")

        row = tk.Frame(self, padx=8)
        row.pack(fill="x")
        tk.Label(row, text="Joint:", font=("Sans", 11, "bold")).pack(side="left")
        for k in range(1, NUM + 1):
            tk.Radiobutton(row, text=f"J{k}", variable=self.sel, value=k, indicatoron=False,
                           width=5, command=self.select_joint).pack(side="left", padx=1)
        tk.Button(row, text="Zero here (k)", command=self.zero).pack(side="left", padx=(16, 2))
        tk.Button(row, text="Enable (e)", bg="#2e7d32", fg="white", command=self.enable).pack(side="left", padx=2)
        tk.Button(row, text="All to 0° (0)", command=lambda: self.key("0")).pack(side="left", padx=2)
        tk.Button(row, text="Scan IDs (s)", command=lambda: self.key("s")).pack(side="left", padx=2)
        tk.Checkbutton(row, text="Follow Isaac Sim", variable=self.sim_follow,
                       command=self.toggle_follow).pack(side="left", padx=(16, 2))
        self.lbl_sim = tk.Label(row, text="sim: -", fg="#666")
        self.lbl_sim.pack(side="left")

        self.lbl_state = tk.Label(self, text="", font=("Mono", 12), anchor="w", padx=8)
        self.lbl_state.pack(fill="x", pady=(6, 0))

        grid = tk.Frame(self, padx=8, pady=4)
        grid.pack(fill="x")
        self.scales, self.entries, self.vars = {}, {}, {}
        for r, (name, word, label, unit, res, lo, hi) in enumerate(PARAMS):
            tk.Label(grid, text=label, width=13, anchor="w", font=("Sans", 10, "bold")).grid(row=r, column=0, sticky="w")
            var = tk.DoubleVar(value=0.0)
            sc = tk.Scale(grid, variable=var, from_=lo, to=hi, resolution=res, orient="horizontal",
                          length=520, showvalue=False, command=lambda v, n=name: self.on_slide(n, v))
            sc.grid(row=r, column=1, sticky="we")
            sc.bind("<ButtonPress-1>", lambda e, n=name: self.on_press(n))
            sc.bind("<ButtonRelease-1>", lambda e, n=name: self.after(60, lambda: self.on_release(n)))
            ent = tk.Entry(grid, width=8, justify="right")
            ent.grid(row=r, column=2, padx=4)
            ent.bind("<Return>", lambda e, n=name: self.on_entry(n))
            tk.Label(grid, text=unit, width=9, anchor="w").grid(row=r, column=3, sticky="w")
            tk.Label(grid, text=HELP[name], fg="#666", anchor="w").grid(row=r, column=4, sticky="w")
            self.scales[name], self.entries[name], self.vars[name] = sc, ent, var

        btns = tk.Frame(self, padx=8, pady=4)
        btns.pack(fill="x")
        tk.Button(btns, text="Smooth preset (slow, soft)", command=lambda: self.preset(8, 15, None, None)).pack(side="left")
        tk.Button(btns, text="Normal preset", command=lambda: self.preset(20, 40, None, None)).pack(side="left", padx=4)
        tk.Label(btns, text="   ").pack(side="left")
        tk.Button(btns, text="Save values to code (main.cpp)", command=self.save_to_code).pack(side="left", padx=4)
        tk.Button(btns, text="Upload to board", command=self.upload).pack(side="left", padx=4)

        tk.Label(self, text="Position (blue) vs goal (orange), last 15 s — a smooth move is a smooth blue curve with no wiggles",
                 anchor="w", padx=8, fg="#444").pack(fill="x")
        self.plot = tk.Canvas(self, height=200, bg="white", highlightthickness=1, highlightbackground="#ccc")
        self.plot.pack(fill="x", padx=8)

        self.log = tk.Text(self, height=9, font=("Mono", 9), bg="#111", fg="#ddd")
        self.log.pack(fill="both", expand=True, padx=8, pady=6)

    def _space(self, e):
        if isinstance(e.widget, tk.Entry):
            return
        self.stop()
        return "break"

    def _digit(self, e):
        if isinstance(e.widget, tk.Entry):
            return
        self.sel.set(int(e.char))
        self.select_joint()

    def write_log(self, text):
        self.log.insert("end", text + "\n")
        if int(self.log.index("end-1c").split(".")[0]) > 400:
            self.log.delete("1.0", "100.0")
        self.log.see("end")

    # ------------------------------------------------------------------ link
    def toggle_connect(self):
        if self.link.ser:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        try:
            self.link.open(self.port.get())
        except Exception as e:
            self.lbl_conn.config(text=f"cannot open: {e}", fg="#a00")
            self.write_log(f"[tuner] cannot open {self.port.get()}: {e}  (is PuTTY still open?)")
            return
        self.lbl_conn.config(text=f"connected {self.port.get()}", fg="#080")
        self.btn_conn.config(text="Disconnect")
        self.write_log("[tuner] connected - reading parameters ...")
        self.after(600, lambda: self.key(str(self.sel.get())))
        self.after(900, lambda: self.key("g"))

    def disconnect(self):
        self.link.close()
        self.lbl_conn.config(text="not connected", fg="#a00")
        self.btn_conn.config(text="Connect")

    def key(self, k):
        if not self.link.send(k):
            self.write_log("[tuner] not connected")

    def cmd(self, word, value):
        self.link.send(f"i{self.sel.get()} {word} {value:g}\r")

    # ------------------------------------------------------------------ actions
    def stop(self):
        self.link.send("x")
        if self.sim_follow.get():
            self.sim_follow.set(False)
            self.write_log("[tuner] Follow Isaac Sim turned off")
        self.write_log("[tuner] STOP sent")

    def toggle_follow(self):
        if self.sim is None:
            self.sim_follow.set(False)
            self.write_log("[tuner] Isaac Sim link not available (UDP port busy)")
            return
        if self.sim_follow.get():
            self.sim.sent.clear()
            self.write_log("[tuner] following Isaac Sim - enabled joints move to the sim angles "
                           "at their VEL/ACC (STOP = Esc)")
        else:
            self.write_log("[tuner] stopped following Isaac Sim (motors hold)")

    def sim_tick(self):
        if self.sim is None:
            return
        now = time.time()
        self.sim.receive(now)
        self.sim.send_real(self.joint)
        fresh = self.sim.fresh(now)
        if self.sim_follow.get() and self.link.ser:
            for c in self.sim.commands(self.joint, now):
                self.link.send(c)
        txt = "sim: connected" if fresh else "sim: no data"
        if self.sim_follow.get():
            txt += " - FOLLOWING" if fresh else " - waiting (motors hold)"
        self.lbl_sim.config(text=txt, fg="#080" if fresh else "#666")

    def enable(self):
        self.key("e")

    def zero(self):
        self.key(str(self.sel.get()))
        self.after(50, lambda: self.key("k"))

    def select_joint(self):
        self.key(str(self.sel.get()))
        self.hist.clear()
        self.touched.clear()
        self.apply_caps()

    def preset(self, vel, acc, kp, kd):
        for name, v in (("VEL", vel), ("ACC", acc), ("KP", kp), ("KD", kd)):
            if v is not None:
                self.vars[name].set(v)
                self.touched[name] = time.time()
                self.pending[name] = v
                self.flush(name, force=True)

    def on_press(self, name):
        self.dragging = name
        self.touched[name] = time.time()

    def on_release(self, name):
        if self.dragging == name:
            self.pending[name] = float(self.vars[name].get())
            self.flush(name, force=True)
        self.dragging = None

    def on_slide(self, name, v):
        # Tk also calls this when the program sets or clamps a slider: only a slider
        # the mouse is holding may send, so nothing moves without you touching it.
        if self.dragging != name:
            self.show_entry(name, float(v))
            return
        self.touched[name] = time.time()
        self.pending[name] = float(v)
        self.show_entry(name, float(v))
        self.flush(name)

    def on_entry(self, name):
        try:
            v = float(self.entries[name].get())
        except ValueError:
            return
        self.vars[name].set(v)
        self.touched[name] = time.time()
        self.pending[name] = v
        self.flush(name, force=True)

    def flush(self, name, force=False):
        if name not in self.pending:
            return
        now = time.time()
        wait = SEND_PERIOD_S - (now - self.last_send.get(name, 0))
        if wait > 0 and not force:
            self.after(int(wait * 1000) + 5, lambda: self.flush(name))
            return
        v = self.pending.pop(name)
        self.last_send[name] = now
        self.touched[name] = now
        word = next(p[1] for p in PARAMS if p[0] == name)
        self.cmd(word, round(v, 3))

    def show_entry(self, name, v):
        e = self.entries[name]
        if self.focus_get() is e:
            return
        e.delete(0, "end")
        e.insert(0, f"{v:g}")

    def apply_caps(self):
        j = self.sel.get()
        caps = self.caps.get(j, {})
        js = self.joint[j]
        for name, _, _, _, _, lo, hi in PARAMS:
            if name == "POS":
                lo, hi = js["lo"], js["hi"]
            elif name in caps:
                lo, hi = caps[name]
            self.scales[name].config(from_=lo, to=hi)

    # ------------------------------------------------------------------ parsing
    def poll(self):
        n = 0
        while n < 400:
            try:
                kind, line = self.link.q.get_nowait()
            except queue.Empty:
                break
            n += 1
            if kind == "error":
                self.write_log(f"[tuner] serial error: {line}")
                self.disconnect()
                break
            self.handle(line)
        self.sim_tick()
        self.redraw()
        self.after(40, self.poll)

    def handle(self, line):
        m = RE_JOINT.match(line)
        if m:
            j = int(m.group(1))
            js = self.joint[j]
            js["st"] = m.group(2).strip()
            js["lo"], js["hi"] = float(m.group(3)), float(m.group(4))
            js["p"] = float(m.group(5)) if m.group(5) else None
            js["g"] = float(m.group(6)) if m.group(6) and m.group(6) != "-" else None
            js["temp"] = int(m.group(7)) if m.group(7) else None
            if j == self.sel.get():
                self.hist.append((time.time(), js["p"], js["g"]))
            return
        m = RE_JOINT_SCROLL.match(line)
        if m:
            j = int(m.group(1))
            js = self.joint[j]
            js["st"] = "EN" if m.group(2) == "EN" else "off"
            js["p"] = float(m.group(3))
            js["g"] = float(m.group(4)) if m.group(4) else None
            js["temp"] = int(float(m.group(6)))
            if j == self.sel.get():
                self.hist.append((time.time(), js["p"], js["g"]))
            return
        m = RE_IMP.match(line)
        if m:
            j = int(m.group(1))
            if j != self.sel.get():
                return
            now = time.time()
            for name, val in RE_IMP_VAL.findall(m.group(2)):
                if val == "-" or now - self.touched.get(name, 0) < HOLD_SYNC_S or name in self.pending:
                    continue
                v = float(val)
                if abs(self.vars[name].get() - v) > 1e-6:
                    self.vars[name].set(v)
                self.show_entry(name, v)
            return
        m = RE_TABLE_ROW.search(line)
        if m:
            vals = [float(x.strip().rstrip("f")) for x in m.group(3).split(",") if x.strip()]
            if len(vals) == 10:
                j = int(m.group(1))
                self.table[j] = (m.group(2), vals)
                c = self.caps.setdefault(j, {})
                c["VEL"] = (1.0, vals[5]); c["ACC"] = (1.0, vals[6]); c["KP"] = (0.0, vals[7])
                c["KD"] = (0.0, vals[8]); c["TRQ"] = (-vals[9], vals[9])
                if j == self.sel.get():
                    self.apply_caps()
                if j == NUM and self.waiting_table_for_save:
                    self.waiting_table_for_save = False
                    self.after(50, self.write_code)
            return
        if NOISE.match(line):
            return
        if "goal -> " in line and "|" in line:
            return                      # one per slider step; the plot shows it
        self.write_log(line)

    # ------------------------------------------------------------------ drawing
    def redraw(self):
        j = self.sel.get()
        js = self.joint[j]
        names = {"EN": "ENABLED", "off": "off (free)", "NR": "NO RESPONSE", "OFF": "feedback lost",
                 "FLT": "FAULT", "---": "not used (connected=false in main.cpp)", "?": "?"}
        txt = f"J{j}: {names.get(js['st'], js['st'])}"
        if js["p"] is not None:
            txt += f"    position {js['p']:7.1f}°"
        if js["g"] is not None:
            txt += f"    goal {js['g']:7.1f}°"
        if js["temp"] is not None:
            txt += f"    {js['temp']}°C"
        self.lbl_state.config(text=txt, fg="#2e7d32" if js["st"] == "EN" else "#333")

        now = time.time()
        while self.hist and now - self.hist[0][0] > PLOT_SECONDS:
            self.hist.popleft()
        c = self.plot
        c.delete("all")
        w = max(c.winfo_width(), 100)
        h = max(c.winfo_height(), 100)
        vals = [v for _, p, g in self.hist for v in (p, g) if v is not None]
        if not vals:
            c.create_text(w / 2, h / 2, text="no position data yet", fill="#999")
            return
        lo, hi = min(vals), max(vals)
        if hi - lo < 10:
            mid = (hi + lo) / 2
            lo, hi = mid - 5, mid + 5
        pad = (hi - lo) * 0.1
        lo, hi = lo - pad, hi + pad

        def xy(t, v):
            return (w - (now - t) / PLOT_SECONDS * w, h - (v - lo) / (hi - lo) * h)

        for k in range(5):
            v = lo + (hi - lo) * k / 4
            y = xy(now, v)[1]
            c.create_line(0, y, w, y, fill="#eee")
            c.create_text(4, y, text=f"{v:.0f}°", anchor="w", fill="#999", font=("Sans", 8))
        for idx, color in ((2, "#ef6c00"), (1, "#1565c0")):
            pts = []
            for item in self.hist:
                if item[idx] is None:
                    if len(pts) >= 4:
                        c.create_line(*pts, fill=color, width=2)
                    pts = []
                    continue
                pts.extend(xy(item[0], item[idx]))
            if len(pts) >= 4:
                c.create_line(*pts, fill=color, width=2)

    # ------------------------------------------------------------------ save / upload
    def save_to_code(self):
        if not self.link.ser:
            messagebox.showinfo("Save", "Connect first.")
            return
        self.waiting_table_for_save = True
        self.key("g")
        self.write_log("[tuner] reading values from the board to save ...")

    def write_code(self):
        if len(self.table) < NUM:
            self.write_log("[tuner] did not get the full table - nothing saved")
            return
        src = open(MAIN_CPP, encoding="utf-8").read()
        start = src.find("JointImpedance IMPEDANCE[NUM_MOTORS] = {")
        end = src.find("};", start)
        if start < 0 or end < 0:
            self.write_log("[tuner] IMPEDANCE[] not found in main.cpp - nothing saved")
            return
        rows = ["JointImpedance IMPEDANCE[NUM_MOTORS] = {",
                "  //            ---------------- start ----------------    -------------- max (cap) ---------------",
                "  //             VEL     ACC     KP      KD      TRQ        VEL     ACC      KP       KD      TRQ"]
        for j in range(1, NUM + 1):
            model, v = self.table[j]
            cells = []
            for k, x in enumerate(v):
                width = 6 if k in (6, 7) else 5
                cells.append(f"{x:{width}.2f}f")
            row = f"  /* J{j} {model} */ {{ " + ",  ".join(cells[:5]) + ",     " + ",  ".join(cells[5:]) + " },"
            rows.append(row)
        new = src[:start] + "\n".join(rows) + "\n" + src[end:]
        if new == src:
            self.write_log("[tuner] main.cpp already has these values")
            return
        with open(MAIN_CPP + ".bak", "w", encoding="utf-8") as f:
            f.write(src)
        with open(MAIN_CPP, "w", encoding="utf-8") as f:
            f.write(new)
        self.write_log("[tuner] saved to src/main.cpp (old file: main.cpp.bak). Press 'Upload to board' to keep them after power-off.")

    def upload(self):
        if not messagebox.askokcancel("Upload", "This stops all motors and restarts the board.\n"
                                                "Zero (k) must be set again afterwards.\n\nUpload now?"):
            return
        self.stop()
        self.after(200, self._upload_run)

    def _upload_run(self):
        self.disconnect()
        pio = shutil.which("pio") or os.path.expanduser("~/miniconda3/bin/pio")
        self.write_log("[tuner] uploading ... (about 10 s)")

        def run():
            try:
                r = subprocess.run([pio, "run", "-e", "nucleo_l432kc", "-t", "upload"], cwd=PROJECT,
                                   capture_output=True, text=True, timeout=300)
                ok = r.returncode == 0
                tail = "\n".join((r.stdout + r.stderr).strip().splitlines()[-4:])
            except Exception as e:
                ok, tail = False, str(e)
            self.after(0, lambda: self._upload_done(ok, tail))

        threading.Thread(target=run, daemon=True).start()

    def _upload_done(self, ok, tail):
        self.write_log(tail)
        self.write_log("[tuner] upload OK - reconnecting" if ok else "[tuner] upload FAILED")
        self.after(1500, self.connect)

    def on_close(self):
        self.link.send("x")
        time.sleep(0.05)
        self.link.close()
        if self.sim:
            self.sim.close()
        self.destroy()


if __name__ == "__main__":
    Tuner(sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0").mainloop()
