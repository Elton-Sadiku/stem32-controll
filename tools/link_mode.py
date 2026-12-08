#!/usr/bin/env python3
"""Switch the Isaac Sim link (isaac-sim/real_link.py) from a terminal - no clicking in Isaac.

    python3 tools/link_mode.py sim2real          # Isaac moves the real arm (needs rosbridge running)
    python3 tools/link_mode.py real2sim          # real arm moves the sim arm (needs ttl_real2sim.py)
    python3 tools/link_mode.py off
    python3 tools/link_mode.py sim2real --play   # also press Play      (--stop presses Stop)
"""
import json
import socket
import sys

modes = [a for a in sys.argv[1:] if a in ("off", "sim2real", "real2sim")]
msg = {}
if modes:
    msg["mode"] = modes[0]
if "--play" in sys.argv:
    msg["play"] = True
if "--stop" in sys.argv:
    msg["play"] = False
if not msg:
    sys.exit(__doc__)
socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(json.dumps(msg).encode(), ("127.0.0.1", 5556))
print("sent to Isaac:", msg)
