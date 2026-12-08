#!/usr/bin/env python3
"""Tests the Isaac Sim link of tuner.py with a fake Isaac (no board, no Isaac needed).

    python3 tools/test_sim_link.py
"""
import importlib.util
import json
import os
import socket
import time

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location("tuner", os.path.join(HERE, "tuner.py"))
tuner = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tuner)

IN, OUT = 15555, 15556            # not the real ports, so a running tuner is not disturbed
link = tuner.SimLink(in_port=IN, out_port=OUT)
fake_isaac = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
fake_isaac.bind(("127.0.0.1", OUT))
fake_isaac.settimeout(1)
tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

J = {i: {"st": "off", "p": 0.0, "g": None, "temp": 30, "lo": -90.0, "hi": 90.0} for i in range(1, 6)}
J[2]["st"] = "EN"
J[4]["st"] = "EN"


def sim_sends(q):
    tx.sendto(json.dumps({"q": q}).encode(), ("127.0.0.1", IN))
    time.sleep(0.02)


t0 = time.time()
assert link.commands(J, t0) == [], "no sim data -> no commands"

# angle only (older Isaac script): "aN deg"
sim_sends({"1": 10, "2": 20.04, "4": 150, "5": -5})
link.receive(t0)
assert link.commands(J, t0) == ["a2 20.0\r", "a4 90.0\r"], "only enabled joints, clamped to limits"

sim_sends({"2": 20.03})
link.receive(t0 + 0.2)
assert link.commands(J, t0 + 0.2) == [], "change below deadband is not sent"

sim_sends({"2": 25})
link.receive(t0 + 0.25)
assert link.commands(J, t0 + 0.25) == ["a2 25.0\r"]

sim_sends({"2": 30})
link.receive(t0 + 0.27)
assert link.commands(J, t0 + 0.27) == [], "rate limit"
assert link.commands(J, t0 + 0.30) == ["a2 30.0\r"]

# angle + speed: "aN deg speed"
tx.sendto(json.dumps({"q": {"2": 31, "4": 90}, "v": {"2": 12.34, "4": 20}}).encode(), ("127.0.0.1", IN))
time.sleep(0.02)
link.receive(t0 + 0.4)
c = link.commands(J, t0 + 0.4)
assert c == ["a2 31.00 12.3\r"], c   # J4 sits at its limit and was already sent there: nothing new
tx.sendto(json.dumps({"q": {"2": 31.01}, "v": {"2": 0.0}}).encode(), ("127.0.0.1", IN))
time.sleep(0.02)
link.receive(t0 + 0.45)
assert link.commands(J, t0 + 0.45) == ["a2 31.01 0.0\r"], "speed change is sent even without angle change"
assert link.commands(J, t0 + 2.0) == [], "sim silent -> stop following"

link.send_real(J)
msg = json.loads(fake_isaac.recv(4096))
assert msg["real"]["2"] == {"p": 0.0, "st": "EN"}, msg

tx.sendto(b"garbage", ("127.0.0.1", IN))
time.sleep(0.02)
link.receive(time.time())          # must not raise

link.close()
print("test_sim_link: ALL OK")
