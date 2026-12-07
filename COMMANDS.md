# motors5_move — serial commands

Type these in PuTTY or `pio device monitor` (115200 baud).
Keys act immediately; only the `a` command needs Enter.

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
