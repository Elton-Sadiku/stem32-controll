# motors5_move — serial commands

Type these in PuTTY or `pio device monitor` (500000 baud).
Keys act immediately; only the `a` command needs Enter.

## Run the motors with the tuner app (GUI)

The easiest way to move the real motors: a window with sliders, live plot and STOP button.

**First time only**: install the Python packages:

```bash
pip install pyserial
```

(`tkinter` comes with Python; on Ubuntu, if it is missing: `sudo apt install python3-tk`.)

**Every time**:

1. Plug the Nucleo board in over USB and power the motors.
2. Upload the firmware (only needed after changing the code):
   ```bash
   cd ~/Desktop/MOtors/motors5_move_isaac
   pio run -e nucleo_l432kc -t upload
   ```
3. Close PuTTY / `pio device monitor`. Only one program can use the serial port at a time.
4. Start the tuner:
   ```bash
   cd ~/Desktop/MOtors/motors5_move_isaac
   python3 tools/tuner.py
   ```
   If the board is on a different port: `python3 tools/tuner.py /dev/ttyACM1`.
5. In the window:
   - Click **Connect** (the port is `/dev/ttyACM0` by default).
   - Pick a joint (**J1–J5**).
   - Click **Enable**. The joint holds where it is.
   - Drag **POS** to move. Adjust **VEL / ACC / KP / KD / TRQ** live. **Smooth** is a gentle preset.
   - **STOP** button, **Esc** or **Space** = de-energise all motors immediately.
6. Optional:
   - **Zero here**: set the selected joint's current position as 0°.
   - **Save values to code**: write the current VEL/ACC/KP/KD/TRQ into `IMPEDANCE[]` in `src/main.cpp`.
   - **Upload to board**: stop the motors, build and flash, then reconnect.

A joint will not enable if it is `connected=false` in `MOTORS[]`, has never been zeroed, or is outside its limits.

## Isaac Sim ↔ real robot (Meshari right arm)

### Quick start (one command)

Close the tuner first (only one program can use the board's USB port), then:

```bash
/home/elton/Desktop/MOtors/motors5_move_isaac/tools/start_sim2real.sh
```

It starts **rosbridge**, opens **Isaac Sim** with the Meshari scene, selects **Sim -> Real** and presses
**Play** once the arm joints are found. The real arm follows the sim arm. To see all data, in a second terminal:

```bash
cd /home/elton/Desktop/MOtors/motors5_move_isaac && python3 tools/joint_monitor.py
```

### Architecture

```
                    ┌──────────────────────────── PC ─────────────────────────────┐
                    │  Isaac Sim + isaac-sim/real_link.py  ("Meshari <-> Real")    │
                    │      │ UDP 5010 (JSN1, rad)          ▲ UDP 5556 (JSON real)  │
                    │      ▼                               │                       │
                    │  rosbridge 1.py  ───── UDP 5557 ────►│ tools/joint_monitor.py │
                    │  (gains window)                      │                       │
                    └──────┼───────────────────────────────┼───────────────────────┘
                           │ USB ST-Link /dev/ttyACM0, 500000 baud
                           │  PC → board: 22-byte packets (id, pos, vel, torque, kp, kd, xor)
                           │  board → PC: "R2" data lines, 50 Hz (src/twin.h)
                           ▼
                    Nucleo-L432KC  (src/main.cpp)
                      bridge.h parser → smooth goal + velocity → limits → MIT command
                           │ CAN 1 Mbit/s (PA11/PA12)
                           ▼
          J1 Blade RS03 · J2 Shoulder RS03 · J3 Biceps RS02 · J4 Elbow RS00 · J5 Forearm RS00
```

| Real motor | Sim joint (Meshari2arm_O6.usd) | rosbridge id | Sign sim → real |
|---|---|---|---|
| J1 RS03 | `Right_Blade` | 1 | + |
| J2 RS03 | `Right_Shoulder` | 2 | **−** |
| J3 RS02 | `Right_Biceps` | 3 | + |
| J4 RS00 | `Right_Elbow` | 4 | **−** |
| J5 RS00 | `Right_Forearm` | 5 | + |

**Sim → Real.** `real_link.py` sends the sim joint angles to rosbridge (UDP 5010). rosbridge packs one packet
per joint with the tuned gains and sends ~500 packets/s to the board. The board enables a joint on its first
packet, flips J2/J4, keeps the goal inside ±90° and moves smoothly toward it (goal + velocity).
If no packet arrives for 0.5 s, every joint holds where it is.

**Real → Sim and data.** The board sends one `R2` line every 20 ms on the same USB: for every joint
state, position, goal, command, velocity, torque, temperature, kp, kd, t_ff. rosbridge reads these lines and
forwards them to the joint monitor (UDP 5557) and to Isaac (UDP 5556, for **Real -> Sim** and the
"real deg" column).

### Programs

| Program | What it does |
|---|---|
| `isaac-sim/real_link.py` | runs inside Isaac: mode window (Off / Sim -> Real / Real -> Sim), joint mapping, egg-script block |
| `rosbridge 1.py` | Sim → Real sender. Its window changes kp / kd / torque live. Forwards the board data |
| `tools/joint_monitor.py` | live table of all joint data + rosbridge data. Read only |
| `tools/link_mode.py` | switch Isaac's mode from a terminal: `sim2real`, `real2sim`, `off`, `--play`, `--stop` |
| `tools/start_sim2real.sh` | the one-command start above |
| `tools/ttl_real2sim.py` | optional: board data through a USB-TTL on pin D1 (460800 baud) instead of rosbridge |
| `tools/tuner.py` | manual tuning / zeroing. Also links to Isaac (Follow Isaac Sim), but **never together with rosbridge** |

### Start by hand

1. Close the tuner. Start rosbridge (it picks the ST-Link port by itself; `--port /dev/...` to choose):
   ```bash
   cd /home/elton/Desktop/MOtors/motors5_move_isaac && python3 "rosbridge 1.py"
   ```
2. Start Isaac with the scene and the link (`--mode` and `--play` are optional):
   ```bash
   ~/isaacsim/isaac-sim.sh --exec "/home/elton/Desktop/MOtors/motors5_move_isaac/isaac-sim/real_link.py /home/elton/Desktop/Mesharimovmentarm/Meshari2arm_O6.usd --mode sim2real --play"
   ```
   (Or, with the scene already open: Window → Script Editor → open `real_link.py` → Run.)
3. Pick the mode with the buttons in the **"Meshari <-> Real"** window, or from a terminal:
   ```bash
   python3 tools/link_mode.py sim2real --play
   ```
4. Watch everything: `python3 tools/joint_monitor.py`

| Mode | What happens |
|---|---|
| **Off** | nothing moves, only the angles are shown |
| **Sim -> Real** | the real arm follows the sim arm (rosbridge running) |
| **Real -> Sim** | the sim arm follows the real arm (digital twin). Press **Play** in Isaac |

### Joint monitor

Capture of `tools/joint_monitor.py` while the real arm follows Isaac:

```
REAL ARM (measured by the board)
joint        state   pos deg goal deg err deg  cmd deg vel deg/s  trq Nm temp C     kp    kd t_ff Nm  peak trq
--------------------------------------------------------------------------------------------------------------
J1 Blade     EN        10.24     8.19   -2.05     8.25      -0.9    0.84   32.0   65.0  3.60    3.05      3.99
J2 Shoulder  EN         0.11    -0.01   -0.12    -0.01       0.1   -0.18   34.0   83.0  4.50    0.00      3.00
J3 Biceps    EN        20.65    21.50    0.85    21.57       3.7    0.30   35.0   23.5  1.30    0.00      0.87
J4 Elbow     EN       -77.83   -80.53   -2.70   -79.31     -12.7   -0.70   36.0   23.0  1.30    0.00      1.01
J5 Forearm   EN       -18.22   -20.71   -2.49   -18.57     -28.7   -0.09   38.0   23.0  1.30    0.00      0.21
board time 489.0 s    20.0 lines/s   age   12 ms

ROSBRIDGE (sent to the board; Isaac angles in the sim frame)
joint        data   isaac deg isaac deg/s      kp     kd  t_ff Nm
-----------------------------------------------------------------
J1 Blade     yes         8.27         4.3    65.0   3.60     3.05
J2 Shoulder  yes         0.01         0.0    83.0   4.50     0.00
J3 Biceps    yes        21.73        13.2    23.5   1.30     0.00
J4 Elbow     yes        81.43        52.3    23.0   1.30     0.00
J5 Forearm   yes       -22.39      -104.2    23.0   1.30     0.00
Isaac UDP packets 11054  (named-binary, streaming)
packets to board 231038   serial errors 0   board lines 24161
```

| Column | Meaning |
|---|---|
| state | **EN** enabled · **OFF** online, not enabled · **NR** no reply (power / CAN) · **FLT** motor fault |
| pos / goal / err | measured angle, goal from Isaac (real frame, after the J2/J4 flip), goal − pos (degrees from the saved zero) |
| cmd | the smoothed command the board sends to the motor now |
| vel / trq / temp | measured speed (deg/s), torque (Nm), motor temperature (°C) |
| kp / kd / t_ff | gains the motor uses now (from rosbridge) |
| isaac deg | angle Isaac sends, in the sim frame (J4 above: Isaac +81.4° → real goal −80.5°) |
| serial errors | must stay 0. If it grows, the USB link is overloaded |

### Egg script

The Meshari scene starts its egg-grabbing arm (`touch_egg.py`) on Play. It would fight the link for the same
joints, so `real_link.py` **blocks it by default** (button **"Egg script: BLOCKED"**). Click it to **allow** it:
it starts on the next Play, and in Sim -> Real the real arm does the grab too.
To keep the scene from opening the real camera on Play, start Isaac with `MESHARI2ARM_DETECTION=0` in front of the command.

### Safety

- **x** / Space STOP in the tuner, or close rosbridge: with no packets for 0.5 s every joint holds where it is.
- Goals are kept inside ±90° per joint; speeds are limited by VEL in `IMPEDANCE[]`.
- Uploading firmware resets the board: the motors switch off for a moment. Support the arm first.

### Troubleshooting

| Problem | Fix |
|---|---|
| rosbridge: `Serial connected -> /dev/ttyUSB0` | old rosbridge: the new one picks the ST-Link. Or pass `--port /dev/ttyACM0` |
| `could not open port` / tuner and rosbridge both open | only one program may use `/dev/ttyACM0`: close the tuner |
| monitor: `no Isaac data yet` | Isaac is not in **Sim -> Real**: `python3 tools/link_mode.py sim2real --play` |
| real arm doesn't move but Isaac streams | the sim arm is not moving (egg script blocked), or joints are **NR** (motor power / CAN) |
| a joint turns the wrong way in sim | change `SIGN` at the top of `isaac-sim/real_link.py` and `SIM_SIGN` in `src/main.cpp` |
| USB-TTL gets no data | loopback test: connect its TXD to RXD; if nothing comes back, the adapter is bad |

Tests without Isaac or the board:
```bash
python3 tools/test_sim_link.py
g++ -std=c++11 -Isrc -o /tmp/tb tests/test_bridge.cpp && /tmp/tb
g++ -std=c++11 -o /tmp/tt tests/test_twin.cpp && /tmp/tt
```

## Stop (safety)

| Key | What it does |
|---|---|
| `x` | **STOP**: de-energise all motors immediately (works any time, even mid-command) |
| space | **STOP** (same as `x`) |

## Move with the mouse (sliders)

1. Press `e`. Every joint that is online, zeroed and inside its limits is enabled and holds where it is.
2. In PuTTY, **click or drag on a joint's slider**. The joint moves there at a maximum of 20°/s. You don't need to select it first.
3. Use the **mouse wheel** over a slider for fine steps of ±1°.
4. Press `x` or space to stop everything.

```
J1 EN   -90[-----------o--------|----#---------------]90   p= -33.0 g=  18.0 24C
            o = where the joint IS   | = zero   # = goal   < or > = outside the limits
```

One slider cell is 4.5° for a −90…+90 joint. Use the wheel for anything finer.
While the sliders are active, PuTTY uses the mouse for them, so **Shift+drag** selects text.

## Move with the keyboard (still works)

| Key | What it does | Example |
|---|---|---|
| `e` | Enable all online motors; each **holds its current position** | `e` |
| `1` … `5` | Select joint 1–5 for jogging | `3` → joint 3 |
| `+` or `=` | Increase the chosen parameter (default POS: move forward by the step) | `+` → +5° |
| `-` or `_` | Decrease the chosen parameter (default POS: move backward by the step) | `-` → −5° |
| `]` / `[` | Bigger / smaller step for the chosen parameter | |
| `a<joint> <deg>` + Enter | Send a joint to an exact angle (relative to zero) | `a1 30`, `a3 -15` |
| `0` | All enabled joints back to 0° (your zero pose), slowly | `0` |

## Impedance parameters (POS, VEL, ACC, KP, KD, TRQ)

Each joint is driven in impedance (MIT) mode:
`torque = KP·(POS − actual) + KD·(VEL − actual speed) + TRQ`.
Every joint has its own values, and you can change them while it is enabled or stopped.

| Param | Unit | Meaning | Steps (`]`/`[`) | Start (RS03 / RS02 / RS00) | Safety cap (RS03 / RS02 / RS00) |
|---|---|---|---|---|---|
| `POS` | deg | goal position (same as the slider) | 1, 5, **15** (start), 30 | – | joint limits |
| `VEL` | deg/s | top travel speed; also sent as the velocity reference while moving | 1, 5, 10, 20 | 20 | 1 … 60 |
| `ACC` | deg/s² | how gently it speeds up and slows down (lower = smoother) | 5, 10, 20, 50 | 40 | 1 … 400 |
| `KP` | Nm/rad | stiffness | 1, 5, 10, 25 | 30 / 15 / 10 | 200 / 100 / 60 |
| `KD` | Nm·s/rad | damping | 0.05, 0.1, 0.5, 1 | 1.5 / 0.8 / 0.5 | 10 / 4 / 3 |
| `TRQ` | Nm | feed-forward torque (e.g. gravity help) | 0.1, 0.5, 1, 2 | 0 | ±15 / ±5 / ±4 |

| Key | What it does | Example |
|---|---|---|
| `1` … `5` | Select the joint | `3` |
| `t` | Choose the parameter that `+`/`-` change: POS → VEL → ACC → KP → KD → TRQ → POS | `t t t` → KP |
| `+` / `-` | Increase / decrease it by the step | |
| `]` / `[` | Bigger / smaller step for that parameter | |
| `i<joint> <param> <value>` + Enter | Set a value exactly (`p`, `v`, `a`, `kp`, `kd`, `t`) | `i3 kp 40`, `i1 kd 1.2`, `i2 v 15`, `i4 a 20`, `i4 t 0.5` |
| `g` | Print the current values of all joints as an `IMPEDANCE[]` table, ready to paste into `main.cpp` | |

The line under the sliders shows the selected joint, with the chosen parameter in brackets:

```
J3 imp: POS 12.0  VEL 20  ACC 40 [KP 15.0] KD 0.80  TRQ +0.00   step=1 Nm/rad
```

**Smooth moves:** every move speeds up at ACC, cruises at VEL and slows down at ACC, so it stops
exactly on the goal with no kick. Time to full speed = VEL / ACC (20 / 40 = 0.5 s).
For smoother motion lower ACC (e.g. `i4 a 20`) and VEL (e.g. `i4 v 10`), and raise KD a little.

Live changes are kept in RAM only. **All start values and caps for every joint are in one table,
`IMPEDANCE[]` in `src/main.cpp`** (just below `MOTORS[]`). Edit it, or tune live, press `g` and
paste the printed table over it, then re-flash. The step sizes (`IMP_STEPS`) are right below it.
Values above the cap are clamped. A cap above the motor's own limit is lowered at start-up, with a message.
KP 0 means the joint no longer holds its position, so the 20° tracking guard will soon STOP it.

## Read / setup (only while stopped)

| Key | What it does |
|---|---|
| `s` | Scan the bus: list the IDs of all motors that answer |
| `z` | Capture zero of **all** online joints: current position becomes `zero_offset`, prints the table |
| `k` | Capture zero of the **selected joint only** — e.g. `3` then `k` zeroes joint 3, nothing else |
| `p` | Print the `MOTORS[]` table (IDs, zero offsets, limits) to copy into `main.cpp` |
| `m` | Pause / resume the status table |
| `v` | Switch view: **fixed table** on top with messages below (default) ↔ old scrolling text |
| `h` or `?` | Show help |

## Screen layout (default view)

```
=== 5 JOINTS ===  e=enable all  x/space=STOP  mouse: drag the sliders
t=12.5s  drops=0  drag=goal  wheel=+-1  t=param  +/-=change  [/]=step  h=help
J1 EN   -90[-----------o--------|----#---------------]90   p= -33.0 g=  18.0 24C
J2 off  -90[-------------------o|--------------------]90   p=  -1.7 g=  -   25C
J3 NR   -90[--------------------|--------------------]90
J4 NR   -90[--------------------|--------------------]90
J5 NR   -90[--------------------|--------------------]90
J3 imp: POS 12.0  VEL 20  ACC 40 [KP 15.0] KD 0.80  TRQ +0.00   step=1 Nm/rad   <- selected joint's parameters
---- messages ----
J1 RS03 id=1 | ENABLED, holding at -33.00 deg      <- messages scroll here
```

| Field | Meaning |
|---|---|
| `EN` / `off` | enabled (holding or moving) / off (free) |
| `NR` | no response from that ID (not powered or connected, or wrong ID) |
| `OFF` | was online, feedback lost |
| `FLT` | motor reports a fault |
| `p` | actual joint angle, degrees from your zero |
| `g` | goal (where you dragged it) |
| `24C` | motor temperature |
| `drops` | frames nobody acknowledged; should stay constant when motors are connected |

The table redraws about 7× per second; only the messages below it scroll.
If the screen looks mixed up (for example after reconnecting PuTTY), press `v` twice.
The PuTTY window must be **at least 80 columns wide**. `v` switches to the old scrolling text, and the mouse is off in that view.

## Automatic STOP

All motors are de-energised automatically, with a `[STOP]` message, when:

- a joint lags its command by more than **20°** (blocked / overloaded)
- feedback from a motor is lost for 100 ms
- a motor reports a fault
- a motor does not enter `RUN` mode after `e`

## Settings in `src/main.cpp`

| Setting | Default | Meaning |
|---|---|---|
| `SET_ID_1` … `SET_ID_5` | 1 … 5 | Motor CAN IDs (find them with `s`) |
| `zero_offset` | from `z` | Raw position at your zero pose |
| `min_deg` / `max_deg` | −90 / +90 | Joint limits, relative to zero |
| `IMPEDANCE[]` | VEL 20, ACC 40, KP/KD RS03 30/1.5, RS02 15/0.8, RS00 10/0.5, TRQ 0 | Start values **and** safety caps of VEL, ACC, KP, KD, TRQ, one row per joint |
| `IMP_STEPS` | see table above | Step sizes for `+` / `-` |
| `MAX_TRACK_ERR_DEG` | 20 | Lag that triggers the automatic STOP |

After changing settings: `pio run -e nucleo_l432kc -t upload`
