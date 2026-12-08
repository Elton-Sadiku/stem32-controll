#!/usr/bin/env python3
"""Live table of every joint: state, position, goal, command, velocity, torque, temp, kp, kd, torque ff.

It listens on UDP 5557. "rosbridge 1.py" sends there what it sends to the board (Isaac target,
kp, kd, torque, counters) and the board's measured data, which the board returns on the same
ST-Link USB. (tools/ttl_real2sim.py sends the board data there too, if a USB-TTL is used.)
Read only: it never talks to the board.

    python3 tools/joint_monitor.py            # refresh 10x per second
    python3 tools/joint_monitor.py --hz 5
"""
import argparse
import json
import socket
import time

PORT = 5557
NAMES = {1: "Blade", 2: "Shoulder", 3: "Biceps", 4: "Elbow", 5: "Forearm"}
STALE_S = 0.5
COLS = (  # key, header, width, format
    ("pos",  "pos deg",   9, "{:9.2f}"),
    ("goal", "goal deg",  9, "{:9.2f}"),
    ("err",  "err deg",   8, "{:8.2f}"),
    ("cmd",  "cmd deg",   9, "{:9.2f}"),
    ("vel",  "vel deg/s", 10, "{:10.1f}"),
    ("trq",  "trq Nm",    8, "{:8.2f}"),
    ("temp", "temp C",    7, "{:7.1f}"),
    ("kp",   "kp",        7, "{:7.1f}"),
    ("kd",   "kd",        6, "{:6.2f}"),
    ("tff",  "t_ff Nm",   8, "{:8.2f}"),
)
COLOR = {"EN": "\033[32m", "OFF": "\033[33m", "NR": "\033[90m", "FLT": "\033[31m"}
RESET, BOLD = "\033[0m", "\033[1m"


RB_COLS = (("isaac_deg", "isaac deg", 10, "{:10.2f}"), ("isaac_vel", "isaac deg/s", 12, "{:12.1f}"),
           ("kp", "kp", 8, "{:8.1f}"), ("kd", "kd", 7, "{:7.2f}"), ("tq", "t_ff Nm", 9, "{:9.2f}"))


def render(msg, rb, now, rate, peak):
    out = ["\033[H\033[J", f"{BOLD}Joint monitor{RESET}   (UDP {PORT}, Ctrl+C to stop)\n\n"]
    out.append(f"{BOLD}REAL ARM (measured by the board){RESET}\n")
    head = f"{'joint':<13}{'state':<6}" + "".join(f"{h:>{w}}" for _, h, w, _ in COLS) + f"{'peak trq':>10}"
    out.append(BOLD + head + RESET + "\n" + "-" * len(head) + "\n")
    if msg is None:
        out.append("no board data yet - is rosbridge running? (or ttl_real2sim.py with a USB-TTL)\n")
    else:
        for k in sorted(msg["j"], key=int):
            v = dict(msg["j"][k])
            v["err"] = v["goal"] - v["pos"]
            st = v["st"]
            name = f"J{k} {NAMES.get(int(k), '')}"
            row = f"{name:<13}{COLOR.get(st, '')}{st:<6}{RESET}"
            for key, _, _, fmt in COLS:
                row += fmt.format(v[key])
            row += f"{peak.get(k, 0.0):10.2f}"
            out.append(row + "\n")
        age = now - msg["t"]
        stale = "  STALE - no new data" if age > STALE_S else ""
        out.append(f"board time {msg['ms'] / 1000:.1f} s   {rate:5.1f} lines/s   age {age * 1000:4.0f} ms{stale}\n")
    out.append(f"\n{BOLD}ROSBRIDGE (sent to the board; Isaac angles in the sim frame){RESET}\n")
    head = f"{'joint':<13}{'data':<6}" + "".join(f"{h:>{w}}" for _, h, w, _ in RB_COLS)
    out.append(BOLD + head + RESET + "\n" + "-" * len(head) + "\n")
    if rb is None:
        out.append("rosbridge not running\n")
    else:
        for k in sorted(rb["rb"], key=int):
            v = rb["rb"][k]
            name = f"J{k} {NAMES.get(int(k), '')}"
            row = f"{name:<13}{('yes' if v['has'] else '-'):<6}"
            for key, _, _, fmt in RB_COLS:
                row += fmt.format(v[key])
            out.append(row + "\n")
        st = rb["stats"]
        age = now - rb["t"]
        alive = "" if age < 1.0 else "   (rosbridge STOPPED?)"
        isaac = "streaming" if st["streaming"] else "no Isaac data yet - pick Sim -> Real in Isaac"
        out.append(f"Isaac UDP packets {st['udp_rx']}  ({st['udp_mode']}, {isaac})\n")
        out.append(f"packets to board {st['tx']}   serial errors {st['serial_err']}   "
                   f"board lines {st['board_lines']}{alive}\n")
    out.append("\nerr = goal - pos   cmd = smoothed command sent now   peak trq = largest |torque| since start\n")
    return "".join(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--hz", type=float, default=10.0)
    args = ap.parse_args()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("127.0.0.1", PORT))
    sock.settimeout(1.0 / args.hz)
    msg, rb, count, rate, t_rate, t_draw, peak = None, None, 0, 0.0, time.time(), 0.0, {}
    try:
        while True:
            try:
                data, _ = sock.recvfrom(65536)
                m = json.loads(data.decode())
                if "rb" in m:
                    rb = m
                if "j" in m:
                    if msg is None or m["ms"] != msg["ms"]:
                        count += 1                  # a new board line (rosbridge repeats the last one)
                    msg = {"ms": m["ms"], "t": m.get("board_t", m["t"]), "j": m["j"]}
                    for k, v in m["j"].items():
                        peak[k] = max(peak.get(k, 0.0), abs(v.get("trq", 0.0)))
            except (socket.timeout, ValueError, KeyError):
                pass
            now = time.time()
            if now - t_rate >= 1.0:
                rate, count, t_rate = count / (now - t_rate), 0, now
            if now - t_draw >= 1.0 / args.hz:
                t_draw = now
                print(render(msg, rb, now, rate, peak), end="", flush=True)
    except KeyboardInterrupt:
        print("\nstopped")


if __name__ == "__main__":
    main()
