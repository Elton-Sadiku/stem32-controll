#!/usr/bin/env python3
"""
Fast IsaacLab UDP -> Serial bridge for Meshari joints.

Supports:
1) JSN1 named binary packets (recommended, no joint-index mismatch):
   b"JSN1" + uint8_count + repeated:
   uint8_name_len + name_bytes + float32_position + float32_velocity

2) JSB1 indexed binary packets (old fast mode, only safe if sender and bridge use exact same index map):
   b"JSB1" + uint8_count + repeated <Bff

3) JSON fallback: {"name": [...], "position": [...], "velocity": [...]}

Tuning UI:
  - GUI window (default): a pop-up to change stiffness (kp), damping (kd) and
    torque live while the bridge keeps running. Needs Tkinter
    (sudo apt install python3-tk on minimal Linux).
  - Console fallback: if there is no display, an interactive bridge> prompt is
    used instead. Force it with --console, or disable the GUI with --no_gui.
"""
import argparse
import json
import math
import os
import socket
import struct
import sys
import threading
import time
import serial

REGULAR_JOINTS = [
    # Right arm = motors5_move_isaac board (J5..J1). Gains = the values tuned with tools/tuner.py
    # (IMPEDANCE[] in src/main.cpp). The board also clamps every value to its caps there.
    {"name": "Right_Forearm",  "id": 5,  "default_kp": 23.0,  "default_kd": 1.3, "default_torque": 0.0},
    {"name": "Right_Elbow",    "id": 4,  "default_kp": 23.0,  "default_kd": 1.3, "default_torque": 0.0},
    {"name": "Right_Biceps",   "id": 3,  "default_kp": 23.5,  "default_kd": 1.3, "default_torque": 0.0},
    {"name": "Right_Shoulder", "id": 2,  "default_kp": 83.0,  "default_kd": 4.5, "default_torque": 0.0},
    {"name": "Right_Blade",    "id": 1,  "default_kp": 65.0,  "default_kd": 3.6, "default_torque": 3.05},
    {"name": "Left_Forearm",   "id": 14, "default_kp": 50.0,  "default_kd": 2.0},
    {"name": "Left_Elbow",     "id": 13, "default_kp": 80.0,  "default_kd": 2.0},
    {"name": "Left_Biceps",    "id": 12, "default_kp": 30.0,  "default_kd": 2.0},
    {"name": "Left_Shoulder",  "id": 11, "default_kp": 1000.0, "default_kd": 30.0},#1000
    {"name": "Left_Blade",     "id": 10, "default_kp": 1000.0, "default_kd": 30.0},#1000
    {"name": "Right_Wrist_lr", "id": 7,  "default_kp": 0.0,   "default_kd": 0.0},
    {"name": "Right_Wrist",    "id": 8,  "default_kp": 0.0,   "default_kd": 0.0},
    {"name": "Left_Wrist_lr",  "id": 16, "default_kp": 0.0,   "default_kd": 0.0},
    {"name": "Left_Wrist",     "id": 17, "default_kp": 0.0,   "default_kd": 0.0},
]

SPECIAL_JOINTS = [
    {"name": "Right_Index",  "id": 9, "id_as_float": 3.0},
    {"name": "Right_Middle", "id": 9, "id_as_float": 4.0},
    {"name": "Right_Ring",   "id": 9, "id_as_float": 5.0},
    {"name": "Right_Pinky",  "id": 9, "id_as_float": 6.0},
    {"name": "Left_Index",   "id": 9, "id_as_float": 12.0},
    #{"name": "Left_Middle",  "id": 9, "id_as_float": 13.0},
    #{"name": "Left_Ring",    "id": 9, "id_as_float": 14.0},
    #{"name": "Left_Pinky",   "id": 9, "id_as_float": 15.0},
    #{"name": "Left_Thumb",   "id": 9, "id_as_float": 11.0},
    {"name": "Right_Thumb",  "id": 9, "id_as_float": 2.0},
    {"name": "Right_Thumb_lr",  "id": 9, "id_as_float": 1.0},
]

SERIAL_PORTS = ["/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyUSB0", "/dev/ttyUSB1", "/dev/ttyUSB2", "/dev/ttyUSB3"]
SERIAL_BAUD = 500000
DEFAULT_TORQUE = 0.0

JSB_MAGIC = b"JSB1"
JSN_MAGIC = b"JSN1"
JSB_HEADER = struct.Struct("<4sB")
JSB_RECORD = struct.Struct("<Bff")
F32_PAIR = struct.Struct("<ff")
SERIAL_PKT = struct.Struct("<Bfffff")

# Old indexed map. Kept only for backwards compatibility.
JOINT_ORDER = [j["name"] for j in REGULAR_JOINTS] + [j["name"] for j in SPECIAL_JOINTS]
JOINT_NAME_BY_INDEX = {i: name for i, name in enumerate(JOINT_ORDER)}


def xor_checksum(data: bytes) -> int:
    c = 0
    for b in data:
        c ^= b
    return c & 0xFF


# Board data lines (src/twin.h) -> joint monitor / Isaac
SIM_ADDR = ("127.0.0.1", 5556)         # isaac-sim/real_link.py (Real -> Sim)
MONITOR_ADDR = ("127.0.0.1", 5557)     # tools/joint_monitor.py
BOARD_IDS = (1, 2, 3, 4, 5)            # joints on the motors5_move_isaac board
BOARD_FIELDS = ("pos", "goal", "cmd", "vel", "trq", "temp", "kp", "kd", "tff")
BOARD_STATES = {"EN", "OFF", "NR", "FLT"}


def parse_board_line(line):
    """'R2 <ms> EN 1.00 ...' -> (ms, {1: {"st": "EN", "pos": 1.0, ...}, ...}) or None."""
    k = line.find("R2 ")                    # skip any status text in front of it
    parts = line[k:].strip().split() if k >= 0 else []
    group = 1 + len(BOARD_FIELDS)
    if len(parts) < 2 + group or parts[0] != "R2" or (len(parts) - 2) % group:
        return None
    out = {}
    try:
        ms = int(parts[1])
        for k, i in enumerate(range(2, len(parts), group), start=1):
            if parts[i] not in BOARD_STATES:
                return None
            vals = [float(x) for x in parts[i + 1:i + group]]
            out[k] = dict(zip(BOARD_FIELDS, vals), st=parts[i])
    except ValueError:
        return None
    return ms, out


def add_checksum(packet: bytes) -> bytes:
    return packet + struct.pack("<B", xor_checksum(packet))


def pick_serial(port=None):
    if port:
        return port
    # The motor board is the Nucleo's ST-Link. Other USB-serial devices (e.g. a CP2102 on
    # /dev/ttyUSB0) are not the motor board, so never pick them before it.
    import glob
    for link in sorted(glob.glob("/dev/serial/by-id/*STLink*")):
        return os.path.realpath(link)
    for p in SERIAL_PORTS:
        if os.path.exists(p):
            return p
    raise RuntimeError("No serial port found")


def gui_available():
    """True if Tkinter is importable and a display is present."""
    try:
        import tkinter  # noqa: F401
    except Exception:
        return False
    if sys.platform.startswith("linux"):
        if not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY"):
            return False
    return True


class FastJointBridge:
    def __init__(self, bind_ip, bind_port, tx_hz, no_table, mode, port=None):
        self.tx_period = 1.0 / float(tx_hz)
        self.no_table = bool(no_table)
        self.mode = mode  # "gui" | "console" | "table"

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((bind_ip, int(bind_port)))
        self.sock.setblocking(False)

        port = pick_serial(port)
        self.ser = serial.Serial(port, baudrate=SERIAL_BAUD, timeout=0.0, write_timeout=0.02)
        self._tx_pending = bytearray()
        self._rx_text = b""
        self._out_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.board_ms, self.board_joints, self.board_t, self.board_lines = 0, {}, 0.0, 0
        self._ask_t = self._mon_t = 0.0
        time.sleep(1.0)
        print(f"Serial connected -> {port}")
        print(f"Listening UDP on {bind_ip}:{bind_port}")
        print("Recommended mode: JSN1 named binary. This avoids wrong joint mapping.")
        print(f"Tuning UI mode: {self.mode}\n")

        self.regular_positions = {j["name"]: 0.0 for j in REGULAR_JOINTS}
        self.regular_velocities = {j["name"]: 0.0 for j in REGULAR_JOINTS}
        self.regular_torques = {j["name"]: j.get("default_torque", DEFAULT_TORQUE) for j in REGULAR_JOINTS}
        self.regular_kp = {j["name"]: j["default_kp"] for j in REGULAR_JOINTS}
        self.regular_kd = {j["name"]: j["default_kd"] for j in REGULAR_JOINTS}
        self.regular_has_data = {j["name"]: False for j in REGULAR_JOINTS}
        self.special_positions = {j["name"]: 0.0 for j in SPECIAL_JOINTS}
        self.special_has_data = {j["name"]: False for j in SPECIAL_JOINTS}

        p1_ids = {1,2,3,4,5,10,11,12,13,14}
        p2_ids = {7,8,16,17}
        self.p1_joints = [j for j in REGULAR_JOINTS if j["id"] in p1_ids]
        p2_regular = [j for j in REGULAR_JOINTS if j["id"] in p2_ids]
        self.p2_items = [("regular", j) for j in p2_regular] + [("special", j) for j in SPECIAL_JOINTS]
        self.p1_idx = 0
        self.p2_idx = 0
        self.cycle_phase = "p1"

        self.received_data = False
        self.udp_mode = "none"
        self.udp_packets_received = 0
        self.udp_packets_dropped = 0
        self.udp_bad_packets = 0
        self.total_packets = 0
        self.regular_packets_sent = 0
        self.special_packets_sent = 0
        self.serial_errors = 0
        self.last_print = 0.0
        self.last_joint_sent = ""

        self.stop_flag = False

        # GUI widget references (populated in _run_gui)
        self._kp_vars = {}
        self._kd_vars = {}
        self._tq_vars = {}
        self._pos_labels = {}
        self._gui_log_var = None
        self._gui_status_var = None

    # ----------------------------------------------------------------- UDP IO
    def drain_udp_newest(self):
        latest = None
        drained = 0
        while True:
            try:
                latest, _ = self.sock.recvfrom(65535)
                drained += 1
            except BlockingIOError:
                break
            except Exception as e:
                print(f"UDP recv error: {e}")
                break
        if latest is None:
            return
        self.udp_packets_received += drained
        if drained > 1:
            self.udp_packets_dropped += drained - 1
        self.handle_packet(latest)

    def handle_packet(self, data: bytes):
        try:
            if data.startswith(JSN_MAGIC):
                self.handle_jsn1(data)
            elif data.startswith(JSB_MAGIC):
                self.handle_jsb1(data)
            else:
                self.handle_json(data)
        except Exception as e:
            self.udp_bad_packets += 1
            if self.udp_bad_packets % 20 == 1:
                print(f"Bad UDP packet: {e}")

    def update_joint(self, name, pos, vel=0.0):
        if name in self.regular_positions:
            self.regular_positions[name] = float(pos)
            self.regular_velocities[name] = float(vel)
            self.regular_has_data[name] = True
            self.received_data = True
        elif name in self.special_positions:
            self.special_positions[name] = float(pos)
            self.special_has_data[name] = True
            self.received_data = True

    def handle_jsn1(self, data: bytes):
        # b"JSN1" + uint8 count + repeated uint8 name_len + name bytes + <ff
        if len(data) < 5:
            raise ValueError("JSN1 packet too short")
        count = data[4]
        off = 5
        for _ in range(count):
            if off >= len(data):
                raise ValueError("JSN1 truncated before name length")
            n = data[off]
            off += 1
            if off + n + F32_PAIR.size > len(data):
                raise ValueError("JSN1 truncated record")
            name = data[off:off+n].decode("utf-8")
            off += n
            pos, vel = F32_PAIR.unpack_from(data, off)
            off += F32_PAIR.size
            self.update_joint(name, pos, vel)
        self.udp_mode = "named-binary"

    def handle_jsb1(self, data: bytes):
        # Old index mode. Can be wrong if sender index order differs.
        if len(data) < JSB_HEADER.size:
            raise ValueError("JSB1 packet too short")
        _, count = JSB_HEADER.unpack_from(data, 0)
        off = JSB_HEADER.size
        for _ in range(count):
            if off + JSB_RECORD.size > len(data):
                raise ValueError("JSB1 truncated record")
            idx, pos, vel = JSB_RECORD.unpack_from(data, off)
            off += JSB_RECORD.size
            name = JOINT_NAME_BY_INDEX.get(idx)
            if name is not None:
                self.update_joint(name, pos, vel)
        self.udp_mode = "indexed-binary WARNING-map-sensitive"

    def handle_json(self, data: bytes):
        msg = json.loads(data.decode("utf-8"))
        names = msg.get("name", [])
        pos = msg.get("position", [])
        vel = msg.get("velocity", [])
        for i, name in enumerate(names):
            p = pos[i] if i < len(pos) else 0.0
            v = vel[i] if i < len(vel) else 0.0
            self.update_joint(name, p, v)
        self.udp_mode = "json"

    def drain_serial_input(self):
        # Read everything the board sends (if nobody reads, the ST-Link USB fills up and stops
        # taking our packets: "Write timeout"). Its "R2 ..." lines carry every joint's measured
        # data (src/twin.h): forward them to the joint monitor (UDP 5557) and to Isaac (UDP 5556).
        try:
            n = self.ser.in_waiting
            if n:
                self._rx_text += self.ser.read(n)
        except Exception:
            return
        while b"\n" in self._rx_text:
            line, _, self._rx_text = self._rx_text.partition(b"\n")
            r = parse_board_line(line.decode("ascii", "replace"))
            if r:
                self.board_ms, self.board_joints = r
                self.board_t = time.time()
                self.board_lines += 1
                real = {str(j): {"p": round(v["pos"], 3), "st": v["st"]} for j, v in r[1].items()}
                self._udp_out(SIM_ADDR, {"real": real})
        if len(self._rx_text) > 4096:
            self._rx_text = self._rx_text[-512:]
        now = time.time()
        if now - self.board_t > 1.0 and not self.received_data and now - self._ask_t > 2.0:
            self._ask_t = now                        # board quiet: ask it for R2 lines ('W' key)
            self._tx_pending += b"W"
            try:
                n = os.write(self.ser.fd, self._tx_pending)
                del self._tx_pending[:n]
            except (BlockingIOError, OSError):
                pass
        if now - self._mon_t >= 0.05:
            self._mon_t = now
            self._udp_out(MONITOR_ADDR, self.monitor_snapshot(now))

    def _udp_out(self, addr, obj):
        try:
            self._out_sock.sendto(json.dumps(obj).encode(), addr)
        except OSError:
            pass

    def monitor_snapshot(self, now):
        rb = {}
        for j in REGULAR_JOINTS:
            if j["id"] in BOARD_IDS:
                name = j["name"]
                rb[str(j["id"])] = {
                    "isaac_deg": math.degrees(self.regular_positions[name]),
                    "isaac_vel": math.degrees(self.regular_velocities[name]),
                    "kp": self.regular_kp[name], "kd": self.regular_kd[name],
                    "tq": self.regular_torques[name], "has": self.regular_has_data[name]}
        stats = {"udp_rx": self.udp_packets_received, "udp_mode": self.udp_mode,
                 "tx": self.total_packets, "serial_err": self.serial_errors,
                 "board_lines": self.board_lines, "streaming": bool(self.received_data)}
        msg = {"t": now, "rb": rb, "stats": stats}
        if now - self.board_t < 1.0:
            msg.update(ms=self.board_ms, j=self.board_joints, board_t=self.board_t)
        return msg

    # ------------------------------------------------------------- Serial out
    def build_regular_packet(self, joint):
        name = joint["name"]
        # Reads of single float dict values are atomic under the CPython GIL,
        # so the GUI/console thread can write kp/kd here without a lock.
        pkt = SERIAL_PKT.pack(
            joint["id"],
            self.regular_positions[name],
            self.regular_velocities[name],
            self.regular_torques[name],
            self.regular_kp[name],
            self.regular_kd[name],
        )
        return add_checksum(pkt)

    def build_special_packet(self, joint):
        name = joint["name"]
        pkt = SERIAL_PKT.pack(joint["id"], float(joint["id_as_float"]), self.special_positions[name], 0.0, 0.0, 0.0)
        return add_checksum(pkt)

    def send_one_serial_packet(self):
        if not self.received_data:
            return
        is_special = False
        if self.cycle_phase == "p1":
            joint = self.p1_joints[self.p1_idx]
            pkt = self.build_regular_packet(joint)
            self.last_joint_sent = joint["name"]
            self.p1_idx += 1
            if self.p1_idx >= len(self.p1_joints):
                self.p1_idx = 0
                self.cycle_phase = "p2"
        else:
            typ, joint = self.p2_items[self.p2_idx]
            if typ == "regular":
                pkt = self.build_regular_packet(joint)
            else:
                pkt = self.build_special_packet(joint)
                is_special = True
            self.last_joint_sent = joint["name"]
            self.p2_idx = (self.p2_idx + 1) % len(self.p2_items)
            self.cycle_phase = "p1"
        try:
            # Non-blocking write straight to the port. pyserial's write() reports "Write timeout"
            # whenever this thread was late (GUI holding the GIL), even after the bytes went out.
            if len(self._tx_pending) < 4 * len(pkt):      # drop if the port is really stuck
                self._tx_pending += pkt
            try:
                n = os.write(self.ser.fd, self._tx_pending)
                del self._tx_pending[:n]
            except BlockingIOError:
                pass
            self.total_packets += 1
            if is_special:
                self.special_packets_sent += 1
            else:
                self.regular_packets_sent += 1
        except Exception as e:
            self.serial_errors += 1
            if self.serial_errors % 20 == 1:
                print(f"Serial error: {e}")

    # --------------------------------------------------------------- Status
    def print_status(self):
        # Only the plain "table" mode prints to the terminal continuously.
        if self.mode != "table":
            return
        now = time.time()
        if now - self.last_print < 0.5:
            return
        self.last_print = now
        if self.no_table:
            print(
                f"mode={self.udp_mode} udp={self.udp_packets_received} drop={self.udp_packets_dropped} "
                f"serial={self.total_packets} last={self.last_joint_sent} "
                f"L_Shoulder={self.regular_positions['Left_Shoulder']:+.3f}",
                end="\r",
                flush=True,
            )
            return
        print("\033[2J\033[H", end="")
        print("FAST UDP -> SERIAL BRIDGE | recommended input: JSN1 named-binary")
        print(f"mode={self.udp_mode} udp={self.udp_packets_received} dropped_old={self.udp_packets_dropped} bad={self.udp_bad_packets}")
        print(f"serial={self.total_packets} regular={self.regular_packets_sent} special={self.special_packets_sent} errors={self.serial_errors}")
        print("-" * 64)
        for j in REGULAR_JOINTS:
            name = j["name"]
            ok = "\u2713" if self.regular_has_data[name] else " "
            print(f"{ok} {name:15s} id={j['id']:2d} pos={self.regular_positions[name]:+8.4f} vel={self.regular_velocities[name]:+8.4f}")
        print("-" * 64)
        for j in SPECIAL_JOINTS:
            name = j["name"]
            ok = "\u2713" if self.special_has_data[name] else " "
            print(f"{ok} {name:15s} id=9/{j['id_as_float']:>4.0f} pos={self.special_positions[name]:+8.4f}")

    # -------------------------------------------------- shared gain operations
    def apply_gains(self, name, kp=None, kd=None, torque=None):
        if kp is not None:
            self.regular_kp[name] = float(kp)
        if kd is not None:
            self.regular_kd[name] = float(kd)
        if torque is not None:
            self.regular_torques[name] = float(torque)

    def gains_snapshot(self):
        return {
            name: {
                "kp": self.regular_kp[name],
                "kd": self.regular_kd[name],
                "torque": self.regular_torques[name],
            }
            for name in self.regular_kp
        }

    def load_gains_dict(self, data):
        applied = []
        for name, vals in data.items():
            if name in self.regular_kp:
                self.apply_gains(
                    name,
                    kp=vals.get("kp"),
                    kd=vals.get("kd"),
                    torque=vals.get("torque"),
                )
                applied.append(name)
        return applied

    # ===================================================== GUI (Tkinter popup)
    def _run_gui(self):
        import tkinter as tk
        from tkinter import ttk, filedialog, messagebox

        root = tk.Tk()
        root.title("Meshari Joint Tuner \u2014 live kp / kd")
        try:
            root.minsize(640, 360)
        except Exception:
            pass

        self._gui_status_var = tk.StringVar(value="starting...")
        self._gui_log_var = tk.StringVar(value="Edit a value and press Enter or Apply. The bridge keeps running.")

        # --- status bar ---
        status = ttk.Label(root, textvariable=self._gui_status_var, anchor="w",
                           font=("TkFixedFont", 9))
        status.grid(row=0, column=0, columnspan=6, sticky="we", padx=8, pady=(8, 4))

        # --- header ---
        hdr = ["Joint", "Position", "KP (stiffness)", "KD (damping)", "Torque", ""]
        for c, text in enumerate(hdr):
            ttk.Label(root, text=text, font=("TkDefaultFont", 9, "bold")).grid(
                row=1, column=c, sticky="w", padx=8, pady=(0, 2))

        # --- one row per regular joint ---
        r = 2
        for j in REGULAR_JOINTS:
            name = j["name"]
            ttk.Label(root, text=name).grid(row=r, column=0, sticky="w", padx=8, pady=2)

            pos_lbl = ttk.Label(root, text="+0.0000", width=10, font=("TkFixedFont", 9))
            pos_lbl.grid(row=r, column=1, sticky="w", padx=8)
            self._pos_labels[name] = pos_lbl

            kp_var = tk.StringVar(value=f"{self.regular_kp[name]:.2f}")
            kd_var = tk.StringVar(value=f"{self.regular_kd[name]:.2f}")
            tq_var = tk.StringVar(value=f"{self.regular_torques[name]:.2f}")
            self._kp_vars[name] = kp_var
            self._kd_vars[name] = kd_var
            self._tq_vars[name] = tq_var

            kp_e = ttk.Entry(root, textvariable=kp_var, width=12)
            kd_e = ttk.Entry(root, textvariable=kd_var, width=12)
            tq_e = ttk.Entry(root, textvariable=tq_var, width=12)
            kp_e.grid(row=r, column=2, sticky="w", padx=8, pady=2)
            kd_e.grid(row=r, column=3, sticky="w", padx=8, pady=2)
            tq_e.grid(row=r, column=4, sticky="w", padx=8, pady=2)

            for e in (kp_e, kd_e, tq_e):
                e.bind("<Return>", lambda _e, n=name: self._gui_apply_row(n))

            ttk.Button(root, text="Apply", width=7,
                       command=lambda n=name: self._gui_apply_row(n)).grid(
                row=r, column=5, sticky="w", padx=8, pady=2)
            r += 1

        # --- separator ---
        ttk.Separator(root, orient="horizontal").grid(
            row=r, column=0, columnspan=6, sticky="we", padx=8, pady=8)
        r += 1

        # --- "set all" controls ---
        ttk.Label(root, text="Set ALL joints:", font=("TkDefaultFont", 9, "bold")).grid(
            row=r, column=0, sticky="w", padx=8)
        all_kp = tk.StringVar()
        all_kd = tk.StringVar()
        ttk.Entry(root, textvariable=all_kp, width=12).grid(row=r, column=2, sticky="w", padx=8)
        ttk.Button(root, text="Apply KP to all", width=14,
                   command=lambda: self._gui_set_all("kp", all_kp)).grid(row=r, column=1, sticky="w", padx=8)
        ttk.Entry(root, textvariable=all_kd, width=12).grid(row=r, column=4, sticky="w", padx=8)
        ttk.Button(root, text="Apply KD to all", width=14,
                   command=lambda: self._gui_set_all("kd", all_kd)).grid(row=r, column=3, sticky="w", padx=8)
        r += 1

        # --- save / load / reset ---
        btns = ttk.Frame(root)
        btns.grid(row=r, column=0, columnspan=6, sticky="w", padx=8, pady=(8, 4))
        ttk.Button(btns, text="Save gains...", command=self._gui_save).pack(side="left", padx=(0, 6))
        ttk.Button(btns, text="Load gains...", command=self._gui_load).pack(side="left", padx=6)
        ttk.Button(btns, text="Reset to defaults", command=self._gui_reset).pack(side="left", padx=6)
        ttk.Button(btns, text="Refresh fields", command=self._gui_refresh_fields).pack(side="left", padx=6)
        r += 1

        # --- log line ---
        ttk.Label(root, textvariable=self._gui_log_var, anchor="w",
                  foreground="#0a6").grid(row=r, column=0, columnspan=6, sticky="we", padx=8, pady=(4, 8))

        def on_close():
            self.stop_flag = True
            root.destroy()
        root.protocol("WM_DELETE_WINDOW", on_close)

        # periodic live refresh of positions + status counters
        def refresh():
            if self.stop_flag:
                try:
                    root.destroy()
                except Exception:
                    pass
                return
            for nm, lbl in self._pos_labels.items():
                lbl.config(text=f"{self.regular_positions[nm]:+.4f}")
            self._gui_status_var.set(
                f"mode={self.udp_mode}  udp={self.udp_packets_received}  serial={self.total_packets}  "
                f"drop={self.udp_packets_dropped}  bad={self.udp_bad_packets}  err={self.serial_errors}  "
                f"last={self.last_joint_sent}"
            )
            root.after(100, refresh)

        # keep-alive so Ctrl+C in the terminal can still wake the interpreter
        def keepalive():
            root.after(300, keepalive)

        root.after(100, refresh)
        root.after(300, keepalive)
        try:
            root.mainloop()
        except KeyboardInterrupt:
            self.stop_flag = True

    def _gui_log(self, msg):
        if self._gui_log_var is not None:
            self._gui_log_var.set(msg)
        else:
            print(msg)

    def _gui_apply_row(self, name):
        try:
            kp = float(self._kp_vars[name].get())
            kd = float(self._kd_vars[name].get())
            tq = float(self._tq_vars[name].get())
        except ValueError:
            self._gui_log(f"{name}: please enter valid numbers")
            return
        self.apply_gains(name, kp=kp, kd=kd, torque=tq)
        self._gui_log(f"Applied {name}: kp={kp:.2f}  kd={kd:.2f}  torque={tq:.2f}")

    def _gui_set_all(self, kind, var):
        try:
            val = float(var.get())
        except ValueError:
            self._gui_log(f"Enter a valid {kind} value to apply to all")
            return
        for j in REGULAR_JOINTS:
            name = j["name"]
            if kind == "kp":
                self.regular_kp[name] = val
                self._kp_vars[name].set(f"{val:.2f}")
            else:
                self.regular_kd[name] = val
                self._kd_vars[name].set(f"{val:.2f}")
        self._gui_log(f"Applied {kind}={val:.2f} to all regular joints")

    def _gui_refresh_fields(self):
        for j in REGULAR_JOINTS:
            name = j["name"]
            self._kp_vars[name].set(f"{self.regular_kp[name]:.2f}")
            self._kd_vars[name].set(f"{self.regular_kd[name]:.2f}")
            self._tq_vars[name].set(f"{self.regular_torques[name]:.2f}")
        self._gui_log("Fields refreshed from current live values")

    def _gui_reset(self):
        for j in REGULAR_JOINTS:
            name = j["name"]
            self.apply_gains(name, kp=j["default_kp"], kd=j["default_kd"],
                             torque=j.get("default_torque", DEFAULT_TORQUE))
        self._gui_refresh_fields()
        self._gui_log("Reset all joints to file defaults")

    def _gui_save(self):
        from tkinter import filedialog, messagebox
        path = filedialog.asksaveasfilename(
            defaultextension=".json",
            filetypes=[("JSON", "*.json"), ("All files", "*.*")],
            initialfile="gains.json",
        )
        if not path:
            return
        try:
            with open(path, "w") as f:
                json.dump(self.gains_snapshot(), f, indent=2)
            self._gui_log(f"Saved gains -> {path}")
        except Exception as e:
            messagebox.showerror("Save failed", str(e))

    def _gui_load(self):
        from tkinter import filedialog, messagebox
        path = filedialog.askopenfilename(
            filetypes=[("JSON", "*.json"), ("All files", "*.*")])
        if not path:
            return
        try:
            with open(path) as f:
                data = json.load(f)
            applied = self.load_gains_dict(data)
            self._gui_refresh_fields()
            self._gui_log(f"Loaded {len(applied)} joints <- {path}")
        except Exception as e:
            messagebox.showerror("Load failed", str(e))

    # ===================================================== Console (fallback)
    @staticmethod
    def print_console_help():
        print(
            "\nLive tuning console. The bridge keeps running while you type.\n"
            "Commands:\n"
            "  help                         show this help\n"
            "  list | ls                    list joints with current kp / kd / torque\n"
            "  show | status                full snapshot (counters + positions + gains)\n"
            "  get <joint>                  show one joint's values\n"
            "  set <joint> kp <v>           set stiffness for a joint\n"
            "  set <joint> kd <v>           set damping for a joint\n"
            "  set <joint> kp <v> kd <v>    set both at once\n"
            "  set <joint> torque <v>       set feed-forward torque\n"
            "  set all kp <v>               apply kp to ALL regular joints\n"
            "  set all kd <v>               apply kd to ALL regular joints\n"
            "  quit | exit                  stop the bridge\n"
            "\nJoint names are case-insensitive and accept a unique substring,\n"
            "e.g. 'set shoulder kp 4000' matches Left_Shoulder.\n"
        )

    def resolve_joint(self, query):
        q = query.strip().lower()
        names = [j["name"] for j in REGULAR_JOINTS]
        for n in names:
            if n.lower() == q:
                return n
        matches = [n for n in names if q in n.lower()]
        if len(matches) == 1:
            return matches[0]
        if not matches:
            raise ValueError(f"no regular joint matches '{query}'")
        raise ValueError(f"ambiguous '{query}', matches: {', '.join(matches)}")

    def print_gains_table(self):
        print("\n  joint            id   kp          kd          torque")
        print("  " + "-" * 54)
        for j in REGULAR_JOINTS:
            name = j["name"]
            print(f"  {name:15s} {j['id']:3d}  {self.regular_kp[name]:10.3f}  "
                  f"{self.regular_kd[name]:10.3f}  {self.regular_torques[name]:10.3f}")
        print()

    def print_status_snapshot(self):
        print("\n  FAST UDP -> SERIAL BRIDGE  (live snapshot)")
        print(f"  mode={self.udp_mode} udp={self.udp_packets_received} "
              f"dropped_old={self.udp_packets_dropped} bad={self.udp_bad_packets}")
        print(f"  serial={self.total_packets} regular={self.regular_packets_sent} "
              f"special={self.special_packets_sent} errors={self.serial_errors} last={self.last_joint_sent}")
        print("  " + "-" * 70)
        for j in REGULAR_JOINTS:
            name = j["name"]
            ok = "*" if self.regular_has_data[name] else " "
            print(f"  {ok} {name:15s} id={j['id']:2d} pos={self.regular_positions[name]:+8.4f} "
                  f"vel={self.regular_velocities[name]:+8.4f} kp={self.regular_kp[name]:8.2f} "
                  f"kd={self.regular_kd[name]:7.2f}")
        print()

    def cmd_set(self, args):
        if len(args) < 3:
            raise ValueError("usage: set <joint|all> kp <value> [kd <value>] [torque <value>]")
        target = args[0]
        pairs = args[1:]
        if len(pairs) % 2 != 0:
            raise ValueError("each parameter needs a value, e.g. 'kp 1000 kd 20'")
        updates = {}
        for i in range(0, len(pairs), 2):
            key = pairs[i].lower()
            if key in ("trq", "tq"):
                key = "torque"
            if key not in ("kp", "kd", "torque"):
                raise ValueError(f"unknown parameter '{pairs[i]}' (use kp, kd, torque)")
            try:
                val = float(pairs[i + 1])
            except ValueError:
                raise ValueError(f"'{pairs[i + 1]}' is not a number")
            updates[key] = val

        if target.lower() == "all":
            targets = [j["name"] for j in REGULAR_JOINTS]
        else:
            targets = [self.resolve_joint(target)]

        for name in targets:
            self.apply_gains(name, kp=updates.get("kp"), kd=updates.get("kd"), torque=updates.get("torque"))

        for name in targets:
            print(f"  {name}: kp={self.regular_kp[name]:.3f} "
                  f"kd={self.regular_kd[name]:.3f} torque={self.regular_torques[name]:.3f}")

    def handle_command(self, line):
        parts = line.split()
        cmd = parts[0].lower()
        if cmd in ("help", "h", "?"):
            self.print_console_help()
        elif cmd in ("list", "ls", "gains"):
            self.print_gains_table()
        elif cmd in ("show", "status", "st"):
            self.print_status_snapshot()
        elif cmd == "get":
            if len(parts) < 2:
                raise ValueError("usage: get <joint>")
            name = self.resolve_joint(parts[1])
            print(f"  {name}: kp={self.regular_kp[name]:.3f} kd={self.regular_kd[name]:.3f} "
                  f"torque={self.regular_torques[name]:.3f} pos={self.regular_positions[name]:+.4f} "
                  f"vel={self.regular_velocities[name]:+.4f}")
        elif cmd == "set":
            self.cmd_set(parts[1:])
        elif cmd in ("quit", "exit", "q"):
            print("  stopping bridge...")
            self.stop_flag = True
        else:
            print(f"  unknown command '{cmd}'. type 'help'.")

    def console_loop(self):
        self.print_console_help()
        while not self.stop_flag:
            try:
                line = input("bridge> ").strip()
            except EOFError:
                print("\n(console closed, bridge still running; Ctrl+C to stop)")
                return
            except KeyboardInterrupt:
                self.stop_flag = True
                return
            if not line:
                continue
            try:
                self.handle_command(line)
            except Exception as e:
                print(f"  error: {e}")

    # ------------------------------------------------------------------- Main
    def _bridge_loop(self):
        next_tx = time.perf_counter()
        try:
            while not self.stop_flag:
                self.drain_udp_newest()
                self.drain_serial_input()
                now = time.perf_counter()
                if now >= next_tx:
                    self.send_one_serial_packet()
                    next_tx += self.tx_period
                    if now - next_tx > self.tx_period * 5:
                        next_tx = now + self.tx_period
                self.print_status()
                time.sleep(0.0001)
        except KeyboardInterrupt:
            self.stop_flag = True

    def run(self):
        bridge_thread = None
        console_thread = None
        try:
            if self.mode == "gui":
                bridge_thread = threading.Thread(target=self._bridge_loop, daemon=True)
                bridge_thread.start()
                self._run_gui()  # blocks on main thread until window closes
            elif self.mode == "console":
                console_thread = threading.Thread(target=self.console_loop, daemon=True)
                console_thread.start()
                self._bridge_loop()  # main thread
            else:
                self._bridge_loop()  # table mode, main thread
        except KeyboardInterrupt:
            print("\nShutting down...")
        finally:
            self.stop_flag = True
            if bridge_thread is not None:
                bridge_thread.join(timeout=1.0)
            try:
                self.ser.close()
            except Exception:
                pass
            try:
                self.sock.close()
            except Exception:
                pass
            print("\nStopped.")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None, help="serial port of the motor board (default: the ST-Link)")
    ap.add_argument("--bind_ip", default="0.0.0.0")
    ap.add_argument("--bind_port", type=int, default=5010)
    ap.add_argument("--tx_hz", type=float, default=500.0)   # 2000 x 22 B = 44 kB/s overflowed the 500000-baud ST-Link port (write timeouts)
    ap.add_argument("--no_table", action="store_true",
                    help="single-line status (only used in table mode)")
    ap.add_argument("--gui", dest="gui", action="store_true", default=True,
                    help="use the pop-up GUI (default)")
    ap.add_argument("--no_gui", dest="gui", action="store_false",
                    help="disable the GUI")
    ap.add_argument("--console", action="store_true",
                    help="force the text console instead of the GUI")
    args = ap.parse_args()

    # Decide the tuning UI mode.
    if args.console:
        mode = "console" if sys.stdin.isatty() else "table"
    elif args.gui and gui_available():
        mode = "gui"
    elif sys.stdin.isatty():
        if args.gui:
            print("GUI requested but no display / Tkinter found -> using text console.")
            print("(On minimal Linux: sudo apt install python3-tk)")
        mode = "console"
    else:
        mode = "table"

    FastJointBridge(args.bind_ip, args.bind_port, args.tx_hz, args.no_table, mode, args.port).run()


if __name__ == "__main__":
    main()
