"""
real_link.py - links Meshari's RIGHT arm in Isaac Sim with the 5 real RobStride motors.

Runs INSIDE Isaac Sim. It talks to tools/tuner.py over UDP on this computer; the tuner owns the
serial port to the Nucleo board (and its STOP button), so start the tuner first.

    Isaac Sim (this script)  --UDP 5555-->  tuner.py  --serial-->  Nucleo  --CAN-->  motors
                             <--UDP 5556--

Modes (buttons in the "Meshari <-> Real" window):
    Off           nothing is sent, only the real angles are shown
    Sim -> Real   the sim arm's joint targets are sent to the real motors - to the tuner
                  (tick "Follow Isaac Sim" + Enable there) AND as JSN1 packets to
                  "rosbridge 1.py" (UDP 5010); use one of the two, they share the board's port
    Real -> Sim   the sim arm follows the real motors (digital twin; press Play in Isaac)

Start it:
    ~/isaacsim/isaac-sim.sh --exec "/home/elton/Desktop/MOtors/motors5_move_isaac/isaac-sim/real_link.py"
or, to open the Meshari scene too:
    ~/isaacsim/isaac-sim.sh --exec "<this file> /home/elton/Desktop/Mesharimovmentarm/Meshari2arm_O6.usd"
or open it in Window > Script Editor and press Run (after the Meshari scene is open).
"""
import asyncio
import builtins
import json
import os
import math
import socket
import struct
import sys
import time

import omni.kit.app
import omni.ui as ui
import omni.timeline
import omni.usd
from pxr import Usd, UsdPhysics

# ----------------------------------------------------------------- settings
SIDE = "Right"
# real joint number -> sim joint name (Meshari2arm_O6.usd: <SIDE>_<name>)
JOINT_MAP = {1: "Blade", 2: "Shoulder", 3: "Biceps", 4: "Elbow", 5: "Forearm"}
# sim_deg = SIGN * real_deg + OFFSET   (flip SIGN to -1 if a real joint turns the wrong way)
SIGN = {1: 1.0, 2: -1.0, 3: 1.0, 4: -1.0, 5: 1.0}
OFFSET = {1: 0.0, 2: 0.0, 3: 0.0, 4: 0.0, 5: 0.0}

HOST = "127.0.0.1"
TO_TUNER = 5555          # sim targets  -> tuner
FROM_TUNER = 5556        # real angles  <- tuner
TO_ROSBRIDGE = 5010      # sim joints   -> "rosbridge 1.py" (JSN1 packets, radians, sim frame)
SEND_PERIOD_S = 0.02     # 50 Hz
STALE_S = 1.0            # real data older than this = tuner not running

# The Meshari scene starts its egg-grabbing arm (touch_egg.py) on Play. It would fight this link for the
# same joints, so it is blocked by default (button "Egg script" in the window). Only builtins are used:
# Mesharimovmentarm is not changed.
BLOCK_EGG_SCRIPT = True
EGG_KEY = "_meshari_touch_egg"

# Real -> Sim: the scene's own arm drives are weak (stiffness 30) - only the egg script made them strong.
# The twin sets strong drives on the 5 linked joints (session layer only: the scene file is not changed).
TWIN_STIFFNESS = 2000.0      # per degree
TWIN_DAMPING = 100.0
TWIN_MAX_FORCE = 1.0e6

ATTR_TARGET = "drive:angular:physics:targetPosition"   # degrees
ATTR_TARGET_VEL = "drive:angular:physics:targetVelocity"   # deg/s (the egg script's planned joint speed)
ATTR_STATE = "state:angular:physics:position"          # degrees (if PhysX writes joint state)


def log(msg):
    print(f"[real_link] {msg}", flush=True)


class RealLink:
    def __init__(self):
        self.mode = "off"
        self.prims = {}
        self.real = {}            # j -> {"p": deg or None, "st": str}
        self.real_t = 0.0
        self.last_send = 0.0
        self.last_find = 0.0
        self.block_egg = BLOCK_EGG_SCRIPT
        self.twin_ready = False
        self.last_q = {}
        self.last_vel = {}
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.rx.bind((HOST, FROM_TUNER))
        self.rx.setblocking(False)
        self._build_window()
        self.find_joints()
        self.sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
            self.on_update, name="meshari_real_link")
        log(f"ready - UDP to tuner {HOST}:{TO_TUNER}, from tuner :{FROM_TUNER}")

    # ------------------------------------------------------------- scene
    def find_joints(self, quiet=False):
        self.prims = {}
        self.twin_ready = False
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            self.status("no stage open")
            return
        want = {f"{SIDE}_{n}": j for j, n in JOINT_MAP.items()}
        for p in stage.Traverse():
            if p.GetName() in want and p.IsA(UsdPhysics.RevoluteJoint):
                self.prims[want[p.GetName()]] = p
        missing = [f"{SIDE}_{JOINT_MAP[j]}" for j in JOINT_MAP if j not in self.prims]
        if missing:
            self.status("missing in scene: " + ", ".join(missing))
            if not quiet:
                log("missing joints: " + ", ".join(missing))
        else:
            self.status(f"found {len(self.prims)} joints ({SIDE} arm)")
            log(f"found {len(self.prims)} joints ({SIDE} arm)")

    def sim_deg(self, j):
        prim = self.prims.get(j)
        if prim is None:
            return None
        a = prim.GetAttribute(ATTR_TARGET)
        v = a.Get() if a and a.IsValid() else None
        if v is None:
            a = prim.GetAttribute(ATTR_STATE)
            v = a.Get() if a and a.IsValid() else None
        return None if v is None else float(v)

    def sim_vel(self, j, deg, now):
        """Joint speed [deg/s]: the planned speed if the scene's script sets one, else from the angle change."""
        prim = self.prims.get(j)
        a = prim.GetAttribute(ATTR_TARGET_VEL) if prim is not None else None
        v = a.Get() if a and a.IsValid() else None
        last = self.last_q.get(j)
        self.last_q[j] = (deg, now)
        if v is not None and (v != 0.0 or (last and abs(deg - last[0]) < 1e-3)):
            return float(v)
        if last and now - last[1] > 1e-3:
            return (deg - last[0]) / (now - last[1])
        return None

    def send_jsn1(self, now):
        """Same joints for rosbridge 1.py: b"JSN1" + count + (name_len, name, float32 pos rad, float32 vel rad/s).
        Sim frame - the board applies its own sign per joint (SIM_SIGN in src/main.cpp)."""
        recs = []
        for j, n in JOINT_MAP.items():
            s = self.sim_deg(j)
            if s is None:
                continue
            sv = self.last_vel.get(j, 0.0)
            name = f"{SIDE}_{n}".encode()
            recs.append(struct.pack("<B", len(name)) + name +
                        struct.pack("<ff", math.radians(s), math.radians(sv)))
        if recs:
            pkt = b"JSN1" + struct.pack("<B", len(recs)) + b"".join(recs)
            try:
                self.tx.sendto(pkt, (HOST, TO_ROSBRIDGE))
            except OSError:
                pass

    def _session(self):
        stage = omni.usd.get_context().get_stage()
        return Usd.EditContext(stage, stage.GetSessionLayer())

    def set_sim_deg(self, j, deg):
        prim = self.prims.get(j)
        if prim is not None:
            with self._session():
                UsdPhysics.DriveAPI(prim, "angular").CreateTargetPositionAttr().Set(float(deg))

    def release_twin(self):
        """Leaving Real -> Sim: session-layer opinions would hide every later target (egg script, Property
        panel). Copy them to the normal edit layer - the arm stays where the real arm is - and drop them."""
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return
        session = stage.GetSessionLayer()
        names = (ATTR_TARGET, "drive:angular:physics:stiffness", "drive:angular:physics:damping",
                 "drive:angular:physics:maxForce")
        n = 0
        for prim in self.prims.values():
            spec = session.GetPrimAtPath(prim.GetPath())
            if spec is None:
                continue
            for name in names:
                prop = spec.properties.get(name)
                if prop is None:
                    continue
                value = prim.GetAttribute(name).Get()     # what the session layer shows now
                spec.RemoveProperty(prop)
                if value is not None:
                    prim.GetAttribute(name).Set(value)    # same value, normal layer (egg script can change it)
                n += 1
        if n:
            log(f"Real -> Sim overrides handed back ({n} values) - other scripts can move the arm again")

    def strong_drives(self):
        with self._session():
            for prim in self.prims.values():
                d = UsdPhysics.DriveAPI.Apply(prim, "angular")
                d.CreateStiffnessAttr().Set(TWIN_STIFFNESS)
                d.CreateDampingAttr().Set(TWIN_DAMPING)
                d.CreateMaxForceAttr().Set(TWIN_MAX_FORCE)
        log(f"strong drives on {len(self.prims)} joints (stiffness {TWIN_STIFFNESS:g})")

    # ------------------------------------------------------------- egg script
    @staticmethod
    def _blocker_stop():
        pass

    def enforce_egg_block(self):
        """touch_egg.py / meshari2arm_brain.py start the arm only while builtins._meshari_touch_egg is None:
        a placeholder there keeps them from starting; a running arm is stopped first."""
        run = getattr(builtins, EGG_KEY, None)
        ours = isinstance(run, dict) and run.get("real_link_block")
        if self.block_egg and not ours:
            if run is not None:
                try:
                    run["stop"]()
                except Exception as e:
                    log(f"could not stop the egg script: {e}")
                log("egg script stopped (blocked while the real link is on)")
            setattr(builtins, EGG_KEY, {"stop": self._blocker_stop, "real_link_block": True})
        elif not self.block_egg and ours:
            setattr(builtins, EGG_KEY, None)

    def toggle_egg(self):
        self.block_egg = not self.block_egg
        self.enforce_egg_block()
        self.btn_egg.text = self.egg_text()
        log("egg script " + ("BLOCKED" if self.block_egg else "allowed (starts on the next Play)"))

    def egg_text(self):
        return "Egg script: BLOCKED" if self.block_egg else "Egg script: allowed"

    # ------------------------------------------------------------- loop
    def on_update(self, _e):
        try:
            self.receive()
            now = time.time()
            self.enforce_egg_block()
            if len(self.prims) < len(JOINT_MAP) and now - self.last_find > 2.0:
                self.last_find = now                    # scene opened later / changed: look again
                self.find_joints(quiet=True)
            if now - self.last_send < SEND_PERIOD_S:
                return
            self.last_send = now
            fresh = now - self.real_t < STALE_S
            if self.mode == "sim2real":
                q, v = {}, {}
                for j in JOINT_MAP:
                    s = self.sim_deg(j)
                    if s is None:
                        continue
                    q[str(j)] = (s - OFFSET[j]) / SIGN[j]
                    sv = self.sim_vel(j, s, now)
                    if sv is not None:
                        v[str(j)] = sv / SIGN[j]
                        self.last_vel[j] = sv
                self.tx.sendto(json.dumps({"q": q, "v": v, "t": now}).encode(), (HOST, TO_TUNER))
                self.send_jsn1(now)
            elif self.mode == "real2sim" and fresh:
                if not self.twin_ready and self.prims:
                    self.strong_drives()
                    self.twin_ready = True
                for j in JOINT_MAP:
                    r = self.real.get(j, {}).get("p")
                    if r is not None:
                        self.set_sim_deg(j, SIGN[j] * r + OFFSET[j])
            self.refresh(fresh)
        except Exception as e:      # never let an error kill the update loop silently
            self.status(f"error: {e}")

    def receive(self):
        while True:
            try:
                data, _ = self.rx.recvfrom(4096)
            except (BlockingIOError, OSError):
                return
            try:
                msg = json.loads(data.decode())
            except ValueError:
                continue
            if not isinstance(msg, dict):
                continue
            if msg.get("mode") in ("off", "sim2real", "real2sim"):     # remote: tools/link_mode.py
                self.set_mode(msg["mode"])
            if msg.get("play") is not None:
                tl = omni.timeline.get_timeline_interface()
                tl.play() if msg["play"] else tl.stop()
                log("Play" if msg["play"] else "Stop")
            if "real" in msg:
                for k, v in msg["real"].items():
                    self.real[int(k)] = v
                self.real_t = time.time()

    # ------------------------------------------------------------- UI
    def _build_window(self):
        self.win = ui.Window("Meshari <-> Real", width=430, height=330)
        self.rows = {}
        with self.win.frame:
            with ui.VStack(spacing=4):
                with ui.HStack(height=28, spacing=4):
                    self.btn = {}
                    for key, text in (("off", "Off"), ("sim2real", "Sim -> Real"), ("real2sim", "Real -> Sim")):
                        self.btn[key] = ui.Button(text, clicked_fn=lambda k=key: self.set_mode(k))
                    ui.Button("Find joints", clicked_fn=self.find_joints, width=80)
                self.btn_egg = ui.Button(self.egg_text(), height=24, clicked_fn=self.toggle_egg,
                                         tooltip="BLOCKED: Play does not start the egg-grabbing arm (touch_egg.py)")
                self.lbl_mode = ui.Label("mode: Off", height=20)
                self.lbl_link = ui.Label("tuner: -", height=20)
                with ui.HStack(height=20):
                    for t, w in (("joint", 130), ("sim deg", 80), ("real deg", 80), ("state", 60)):
                        ui.Label(t, width=w)
                for j in JOINT_MAP:
                    with ui.HStack(height=20):
                        ui.Label(f"J{j} {SIDE}_{JOINT_MAP[j]}", width=130)
                        self.rows[j] = (ui.Label("-", width=80), ui.Label("-", width=80), ui.Label("-", width=60))
                self.lbl_status = ui.Label("", height=20, word_wrap=True)

    def set_mode(self, key):
        if self.mode == "real2sim" and key != "real2sim":
            self.release_twin()
        self.mode = key
        self.twin_ready = False
        names = {"off": "Off", "sim2real": "Sim -> Real", "real2sim": "Real -> Sim"}
        hint = {"off": "",
                "sim2real": "  (tuner: tick Follow Isaac Sim + Enable)",
                "real2sim": "  (press Play so the arm moves)"}
        self.lbl_mode.text = f"mode: {names[key]}{hint[key]}"
        log(f"mode {names[key]}")

    def status(self, text):
        if hasattr(self, "lbl_status"):
            self.lbl_status.text = text

    def refresh(self, fresh):
        self.lbl_link.text = "tuner: connected" if fresh else "tuner: no data (start tools/tuner.py)"
        for j, (l_sim, l_real, l_st) in self.rows.items():
            s = self.sim_deg(j)
            l_sim.text = "-" if s is None else f"{s:7.1f}"
            r = self.real.get(j, {})
            p = r.get("p")
            l_real.text = "-" if p is None or not fresh else f"{SIGN[j] * p + OFFSET[j]:7.1f}"
            l_st.text = r.get("st", "-") if fresh else "-"

    def close(self):
        self.sub = None
        try:
            self.release_twin()
        except Exception as e:
            log(f"could not hand back the overrides: {e}")
        if getattr(builtins, EGG_KEY, None) and getattr(builtins, EGG_KEY).get("real_link_block"):
            setattr(builtins, EGG_KEY, None)
        self.tx.close()
        self.rx.close()
        if self.win:
            self.win.destroy()
            self.win = None


# run again = replace the old link (frees the UDP port)
old = getattr(builtins, "_meshari_real_link", None)
if old is not None:
    try:
        old.close()
    except Exception:
        pass
builtins._meshari_real_link = RealLink()

# optional start mode:  real_link.py <scene.usd> --mode sim2real [--play]
for i, a in enumerate(sys.argv):
    if a == "--mode" and i + 1 < len(sys.argv) and sys.argv[i + 1] in ("off", "sim2real", "real2sim"):
        builtins._meshari_real_link.set_mode(sys.argv[i + 1])

if "--play" in sys.argv:
    async def _play():
        link = builtins._meshari_real_link
        for _ in range(6000):                 # wait until the scene is open and the arm joints are found
            await omni.kit.app.get_app().next_update_async()
            if len(link.prims) >= len(JOINT_MAP):
                break
        for _ in range(300):                  # let the other scene scripts (egg, hand) finish starting
            await omni.kit.app.get_app().next_update_async()
        omni.timeline.get_timeline_interface().play()
        log("Play")
    asyncio.ensure_future(_play())

if len(sys.argv) > 1 and sys.argv[1].endswith((".usd", ".usda", ".usdc")):
    async def _open(path):
        for _ in range(30):                   # let the app finish starting first
            await omni.kit.app.get_app().next_update_async()
        log(f"opening {path}")
        await omni.usd.get_context().open_stage_async(path)
    asyncio.ensure_future(_open(sys.argv[1]))
