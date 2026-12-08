#!/usr/bin/env python3
"""Real -> Isaac Sim through the USB-TTL adapter (second USB port, CP2102 /dev/ttyUSB0).

The Nucleo sends every joint's data 50 times a second on its pin D1 (USART1 TX, 460800 baud):
    R2 <ms>  + per joint: <st> <pos> <goal> <cmd> <vel> <trq> <temp> <kp> <kd> <tff>   (see src/twin.h)
This script reads those lines and sends the angles to Isaac Sim (real_link.py, UDP 5556) in the
tuner's format, and ALL fields to UDP 5557 for tools/joint_monitor.py. In Isaac pick "Real -> Sim".
It only reads: it never sends anything to the board.

Wiring:  USB-TTL RX -> Nucleo D1 (PA9)   USB-TTL GND -> Nucleo GND   (leave 5V/3V3 and TX unconnected)

    python3 tools/ttl_real2sim.py                   # finds the CP2102 / ttyUSB by itself
    python3 tools/ttl_real2sim.py --port /dev/ttyUSB0
"""
import argparse
import glob
import json
import os
import socket
import time

import serial

BAUD = 460800
SIM_ADDR = ("127.0.0.1", 5556)
MONITOR_ADDR = ("127.0.0.1", 5557)        # tools/joint_monitor.py
FIELDS = ("pos", "goal", "cmd", "vel", "trq", "temp", "kp", "kd", "tff")
STALE_S = 0.5
STATES = {"EN", "OFF", "NR", "FLT"}


def parse_line(line):
    """'R2 <ms> EN 1.00 ... ' -> (ms, {1: {"st": "EN", "pos": 1.0, ...}, ...}); None for anything else."""
    k = line.find("R2 ")                    # skip any status text in front of it
    parts = line[k:].strip().split() if k >= 0 else []
    group = 1 + len(FIELDS)
    if len(parts) < 2 + group or parts[0] != "R2" or (len(parts) - 2) % group:
        return None
    out = {}
    try:
        ms = int(parts[1])
        for k, i in enumerate(range(2, len(parts), group), start=1):
            st = parts[i]
            vals = [float(x) for x in parts[i + 1:i + group]]
            if st not in STATES or not -400.0 < vals[0] < 400.0:
                return None
            out[k] = dict(zip(FIELDS, vals), st=st)
    except ValueError:
        return None
    return ms, out


def message(joints):
    return {"real": {str(j): {"p": round(v["pos"], 3), "st": v["st"]} for j, v in sorted(joints.items())}}


def find_port():
    for link in sorted(glob.glob("/dev/serial/by-id/*")):
        if "STLink" not in link and ("CP210" in link or "UART" in link or "Serial" in link):
            return os.path.realpath(link)
    ports = sorted(glob.glob("/dev/ttyUSB*"))
    if ports:
        return ports[0]
    raise SystemExit("No USB-TTL adapter found (no /dev/ttyUSB*). Plug it in or pass --port.")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None)
    args = ap.parse_args()
    port = args.port or find_port()
    ser = serial.Serial(port, BAUD, timeout=0.1)
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    print(f"USB-TTL {port} @ {BAUD}  ->  Isaac {SIM_ADDR[0]}:{SIM_ADDR[1]}   (in Isaac pick 'Real -> Sim', Ctrl+C stops)")
    lines = bad = 0
    last_ok = last_print = 0.0
    joints = {}
    try:
        while True:
            raw = ser.readline()
            now = time.time()
            if raw:
                r = parse_line(raw.decode("ascii", "replace"))
                if r:
                    ms, joints = r
                    last_ok = now
                    lines += 1
                    udp.sendto(json.dumps(message(joints)).encode(), SIM_ADDR)
                    udp.sendto(json.dumps({"ms": ms, "t": now, "j": joints}).encode(), MONITOR_ADDR)
                else:
                    bad += 1
            if now - last_print >= 1.0:
                last_print = now
                if now - last_ok > STALE_S:
                    hint = "no data - check wiring RX->D1, GND->GND, and that the new firmware is flashed"
                    print(f"\r{hint}  (bad lines {bad})      ", end="", flush=True)
                else:
                    row = "  ".join(f"J{k}:{v['pos']:7.1f} {v['st']:3}" for k, v in sorted(joints.items()))
                    print(f"\r{row}  lines={lines} bad={bad}   ", end="", flush=True)
    except KeyboardInterrupt:
        print("\nstopped")
    finally:
        ser.close()


if __name__ == "__main__":
    main()
