// =============================================================================
//  motors5_move  --  find IDs + slow, limited position control for 5 joints
//  Motors: 2 x RS03, 1 x RS02, 2 x RS00.  Board: Nucleo-L432KC.  500000 baud.
// =============================================================================
//  !!! THIS PROGRAM ENERGISES THE MOTORS. Keep the arm clear and keep a hand
//  !!! on the motor power supply switch (that is your real emergency stop).
//
//  FINDING IDs
//    s    scan the bus (ids 1..127). Every motor that answers is listed, and
//         marked "-> M3" etc. if it is already in MOTORS[]. Put the ids you
//         find into SET_ID_3..5 below and re-flash.
//         TIP: connect new motors ONE AT A TIME - factory motors all use id 127
//         and two motors with the same id cannot share the bus.
//
//  MOVING
//    * Motors start DISABLED (free).  'e' enables every ONLINE motor and each
//      one HOLDS ITS CURRENT POSITION first (no jump).
//    * Goals are in degrees relative to YOUR software zero; the command walks
//      to the goal at the joint's VEL (impedance.h) and is clamped to [min_deg, max_deg].
//    * A joint with zero_offset 0 has never been zeroed: press z first.
//
//  Automatic STOP (all motors de-energised) when:
//    * a joint lags its command by more than MAX_TRACK_ERR_DEG
//    * feedback from an enabled motor is lost
//    * a motor reports a fault, or does not enter RUN mode after 'e'
//
//  KEYS
//    x  or  space     STOP everything (works any time)
//    e                enable all online motors (hold current position)
//    1 .. 5           select joint for jogging
//    t                choose the impedance parameter: POS VEL ACC KP KD TRQ
//    + (=) / -        increase / decrease that parameter of the selected joint
//                     (POS = jog the joint, the default)
//    ] / [            bigger / smaller step for that parameter
//    i3 kp 40<Enter>  set a parameter exactly (p, v, a, kp, kd, t)  (i1..i5)
//    g                print the impedance parameters of all joints
//    0                all enabled joints -> 0 deg, slowly
//    a3 20<Enter>     joint 3 goal = 20 deg   (a1..a5)
//    s                scan for motor IDs (only while stopped)
//    z                capture zero of all online motors (only while stopped)
//    k                capture zero of the SELECTED joint only (e.g. 3 then k)
//    p  table   m  stream on/off   h  help
// =============================================================================
#include <Arduino.h>
#include <stdlib.h>
#include "robstride_protocol.h"
#include "slider.h"
#include "impedance.h"
#include "bridge.h"
#include "twin.h"
#include "can_bus.h"

// =============================================================================
//  USER CONFIGURATION
// =============================================================================
#define SET_ID_1   1      // RS03  (found)
#define SET_ID_2   2      // RS03  (found)
#define SET_ID_3   3      // RS02  (found)
#define SET_ID_4   4      // RS00  TODO: id from 's' scan
#define SET_ID_5   5      // RS00  (found)
#define NUM_MOTORS 5

struct MotorConfig {
  const char* name;
  RsModel     model;
  uint8_t     motor_id;
  bool        connected;    // false = ignored completely
  float       zero_offset;  // raw position [rad] at your zero pose (press z)
  float       min_deg;      // software joint limits relative to zero (TODO: set for your arm)
  float       max_deg;
};

MotorConfig MOTORS[NUM_MOTORS] = {
  //  name      model  motor_id   connected  zero_offset   min_deg  max_deg
  { "Joint1",   RS03,  SET_ID_1,  true,      -3.102715f,   -90.0f,  90.0f },
  { "Joint2",   RS03,  SET_ID_2,  true,      -3.142982f,   -90.0f,  90.0f },
  { "Joint3",   RS02,  SET_ID_3,  true,      -0.077275f,   -90.0f,  90.0f },
  { "Joint4",   RS00,  SET_ID_4,  true,       0.015532f,   -90.0f,  90.0f },
  { "Joint5",   RS00,  SET_ID_5,  true,       1.752025f,   -90.0f,  90.0f },
};

// rosbridge 1.py sends SIM joint angles (Meshari Right_Blade ... Right_Forearm = ids 1..5).
// real = SIM_SIGN * sim. -1 where the real joint turns the other way than in Isaac
// (same as SIGN in isaac-sim/real_link.py).
static const float SIM_SIGN[NUM_MOTORS] = { +1.0f, -1.0f, +1.0f, -1.0f, +1.0f };

// =============================================================================
//  IMPEDANCE PARAMETERS PER JOINT  --  change everything here, then re-flash
// =============================================================================
//  The motor computes:  torque = KP*(POS - pos) + KD*(VEL - vel) + TRQ
//
//  start : value at power-up (you can still change it live with t, +/-, i)
//  max   : safety cap; + and i can never go above it (TRQ: never beyond +-max)
//
//  VEL  deg/s     top travel speed to the goal (also sent as velocity reference)
//  ACC  deg/s^2   speeds up / slows down this gently: lower = smoother start/stop
//                 (time to reach full speed = VEL / ACC seconds, e.g. 20/40 = 0.5 s)
//  KP   Nm/rad    stiffness   - max push before the 20 deg guard trips ~= KP*0.35 Nm
//  KD   Nm*s/rad  damping
//  TRQ  Nm        feed-forward torque (e.g. gravity help), 0 = none
//
//  Motor hardware limits (caps above these are lowered at start-up):
//    RS00: KP 500  KD 5    TRQ 14     RS02: KP 500  KD 5    TRQ 17
//    RS03: KP 5000 KD 100  TRQ 60
//  POS has no start value: on 'e' every joint holds where it is.
struct JointImpedance {
  float vel,     acc,     kp,     kd,     trq;      // start values
  float vel_max, acc_max, kp_max, kd_max, trq_max;  // safety caps
};

JointImpedance IMPEDANCE[NUM_MOTORS] = {
  //            ---------------- start ----------------    -------------- max (cap) ---------------
  //             VEL     ACC     KP      KD      TRQ        VEL     ACC      KP       KD      TRQ
  /* J1 RS03 */ { 34.00f,  193.00f,  65.00f,   3.60f,   3.05f,     60.00f,  400.00f,  200.00f,  10.00f,  15.00f },
  /* J2 RS03 */ { 50.00f,  268.00f,  83.00f,   4.50f,   0.00f,     60.00f,  400.00f,  200.00f,  10.00f,  15.00f },
  /* J3 RS02 */ { 48.00f,  138.00f,  23.50f,   1.30f,   0.00f,     60.00f,  400.00f,  100.00f,   4.00f,   5.00f },
  /* J4 RS00 */ { 48.00f,  138.00f,  23.00f,   1.30f,   0.00f,     60.00f,  400.00f,   60.00f,   3.00f,   4.00f },
  /* J5 RS00 */ { 37.00f,  138.00f,  23.00f,   1.30f,   0.00f,     60.00f,  400.00f,   60.00f,   3.00f,   4.00f },
};

// Step sizes for + / -  (] and [ choose; the 2nd column is the start step for ACC
// and KD, the 3rd (15 deg) for POS, the 1st for the others).
static const float IMP_STEPS[IMP_COUNT][IMP_STEP_COUNT] = {
  { 1.0f,  5.0f,  15.0f, 30.0f },   // POS deg
  { 1.0f,  5.0f,  10.0f, 20.0f },   // VEL deg/s
  { 5.0f,  10.0f, 20.0f, 50.0f },   // ACC deg/s^2
  { 1.0f,  5.0f,  10.0f, 25.0f },   // KP
  { 0.05f, 0.1f,  0.5f,  1.0f  },   // KD
  { 0.1f,  0.5f,  1.0f,  2.0f  },   // TRQ Nm
};

static const float MAX_TRACK_ERR_DEG   = 20.0f;

static const uint8_t    HOST_ID             = 0xFD;
static const uint32_t   CAN_BITRATE         = 1000000;
static const uint32_t   SERIAL_BAUD         = 500000;  // = rosbridge 1.py SERIAL_BAUD
static const uint32_t   REQUEST_SPACING_MS  = 2;     // 5 motors -> ~100 Hz each
static const uint32_t   FEEDBACK_TIMEOUT_MS = 100;
static const uint32_t   PRINT_PERIOD_MS     = 150;   // fast enough to see the sliders move
// The motor reports position near +-180 deg differently after each power-up
// (e.g. +183 deg becomes -177 deg). Joint limits are within +-180 deg of zero,
// so angles are always taken the SHORT way round (wrap to [-180, 180)).
static const RsZeroWrap ZERO_WRAP_MODE      = ZERO_WRAP_PI;

// =============================================================================
//  STATE
// =============================================================================
static const float DEG = RS_PI / 180.0f;

struct MotorState {
  bool       online;
  bool       have_data;
  uint32_t   last_rx_ms;
  RsFeedback fb;
  bool       enabled;
  uint32_t   enabled_at_ms;
  float      goal;          // rad, relative to zero
  float      target;        // rad, relative to zero (current command)
  float      tvel;          // rad/s, speed of the command (smooth profile)
  uint32_t   last_cmd_ms;
  float      goal_vel;      // rad/s, speed of a streamed goal ("a2 25.0 12.5"); 0 = a fixed goal
  uint32_t   goal_ms;       // when the streamed goal arrived
};

// Streamed goals (Isaac Sim follow): between two messages the goal keeps moving at the sent
// speed, so the profile never brakes to a stop on every message (that stop-go was the shaking).
// After STREAM_HOLD_MS without a message the goal stops moving (the joint holds).
static const uint32_t STREAM_HOLD_MS = 100;

static MotorState state[NUM_MOTORS];
static float      compiled_offsets[NUM_MOTORS];
static bool       can_ok          = false;
static bool       stream_on       = true;
static bool       dashboard       = true;   // 'v': fixed table on top vs. scrolling text

// Dashboard layout (ANSI/VT100, works in PuTTY and pio device monitor):
//   lines 1..DASH_LINES   : status table, redrawn in place
//   lines DASH_LINES+1..  : scroll region for messages ([STOP], ENABLED, scan ...)
static const uint8_t DASH_LINES = 4 + NUM_MOTORS;   // title + header + joints + params + "messages"
static uint32_t   last_print_ms   = 0;
static uint32_t   last_request_ms = 0;
static uint8_t    rr_index        = 0;
static int        selected        = 0;
static ImpParams  imp[NUM_MOTORS];                        // live impedance params per joint
static ImpCaps    caps[NUM_MOTORS];                       // their safety caps (from IMPEDANCE[])
static ImpParam   sel_param       = IMP_POS;              // what + / - change
static int        step_idx[IMP_COUNT] = { 2, 0, 1, 0, 1, 0 };  // per-parameter step choice (POS starts at 15 deg)
static char       line_buf[24];
static uint8_t    line_len        = 0;
static bool       line_mode       = false;

// scan
static bool     scan_active  = false;
static uint8_t  scan_next_id = 1;
static uint32_t scan_last_ms = 0;
static uint32_t scan_done_at = 0;
static uint8_t  scan_found[16];
static uint8_t  unknown_seen[16];

static inline bool bit_get(const uint8_t* bm, uint8_t i) { return bm[i >> 3] & (1u << (i & 7)); }
static inline void bit_set(uint8_t* bm, uint8_t i)       { bm[i >> 3] |= (1u << (i & 7)); }

// =============================================================================
static int findMotorById(uint8_t id) {
  for (int i = 0; i < NUM_MOTORS; ++i)
    if (MOTORS[i].connected && MOTORS[i].motor_id == id) return i;
  return -1;
}

static const RsModelLimits& lim(int i) { return rs_limits(MOTORS[i].model); }

static float zeroedPos(int i) {
  return rs_zeroed_position(state[i].fb.pos, MOTORS[i].zero_offset, ZERO_WRAP_MODE, lim(i));
}

static float clampGoal(int i, float rad) {
  float lo = MOTORS[i].min_deg * DEG, hi = MOTORS[i].max_deg * DEG;
  return rad < lo ? lo : (rad > hi ? hi : rad);
}

static bool anyEnabled() {
  for (int i = 0; i < NUM_MOTORS; ++i) if (state[i].enabled) return true;
  return false;
}

static void printPrefix(int i) {
  Serial.print('J'); Serial.print(i + 1); Serial.print(' ');
  Serial.print(lim(i).name); Serial.print(" id=");
  Serial.print(MOTORS[i].motor_id); Serial.print(" | ");
}

// =============================================================================
//  ENABLE / STOP
// =============================================================================
// rosbridge stream state (see handleSerial / onBridgePacket)
static bool     bridge_mode    = false;   // valid packets arriving: text keys are ignored
static bool     twin_usb     = false;   // 'W' (rosbridge): also send the R2 lines on the ST-Link USB; 'w' off
static bool     bridge_blocked = false;   // after a STOP: no auto-enable until the stream pauses
static uint32_t bridge_last_ms = 0;
static uint32_t bridge_pkts    = 0;
static uint32_t bridge_warn_ms[NUM_MOTORS];

static void stopAll(const __FlashStringHelper* reason) {
  for (int i = 0; i < NUM_MOTORS; ++i) {
    if (!MOTORS[i].connected) continue;
    CanFrame f;
    rs_build_stop(HOST_ID, MOTORS[i].motor_id, false, f);
    can_send(f);
    state[i].enabled = false;
  }
  bridge_blocked = true;                       // rosbridge may not re-enable until its stream pauses
  Serial.print(F("[STOP] motors de-energised: ")); Serial.println(reason);
}

// Enable one joint: holds where it is. Same checks for the 'e' key and the rosbridge stream.
static bool enableJoint(int i, bool verbose) {
    if (!MOTORS[i].connected || !state[i].online) return false;
    if (state[i].fb.fault_bits) {
      if (verbose) { printPrefix(i); Serial.println(F("fault - NOT enabled")); }
      return false;
    }
    if (MOTORS[i].zero_offset == 0.0f) {
      if (verbose) { printPrefix(i); Serial.println(F("never zeroed - NOT enabled (select it and press k)")); }
      return false;
    }
    float zp = zeroedPos(i);
    if (zp < MOTORS[i].min_deg * DEG || zp > MOTORS[i].max_deg * DEG) {
      if (verbose) {
        printPrefix(i); Serial.print(F("at ")); Serial.print(zp / DEG, 1);
        Serial.println(F(" deg = outside its limits - NOT enabled (move it by hand or re-zero)"));
      }
      return false;
    }
    state[i].target = state[i].goal = zp;
    state[i].tvel = 0.0f;
    state[i].goal_vel = 0.0f;
    state[i].last_cmd_ms = millis();
    CanFrame f;
    rs_build_param_write_u8(HOST_ID, MOTORS[i].motor_id, RS_PARAM_RUN_MODE, 0, f);
    can_send(f);
    rs_build_enable(HOST_ID, MOTORS[i].motor_id, f);
    can_send(f);
    state[i].enabled = true;
    state[i].enabled_at_ms = millis();
    printPrefix(i); Serial.print(F("ENABLED, holding at "));
    Serial.print(state[i].target / DEG, 2); Serial.println(F(" deg"));
    return true;
}

static void enableAll() {
  int n = 0;
  for (int i = 0; i < NUM_MOTORS; ++i)
    if (enableJoint(i, true)) ++n;
  if (!n) Serial.println(F("[enable] no online motor"));
}

// =============================================================================
//  CAN RX
// =============================================================================
static void handleFrame(const CanFrame& f) {
  if (rs_is_get_id_reply(f)) {
    uint8_t id = rs_id_src(f.id);
    if (!bit_get(scan_found, id)) {
      bit_set(scan_found, id);
      Serial.print(F("[scan] motor answered: id=")); Serial.print(id);
      int k = findMotorById(id);
      if (k >= 0) { Serial.print(F("  -> J")); Serial.println(k + 1); }
      else        { Serial.println(F("  -> NOT in MOTORS[] (put it in SET_ID_x)")); }
    }
    return;
  }
  if (!rs_is_feedback(f)) return;

  uint8_t id = rs_id_src(f.id);
  int i = findMotorById(id);
  if (i < 0) {
    if (!bit_get(unknown_seen, id)) {
      bit_set(unknown_seen, id);
      Serial.print(F("[info] feedback from id=")); Serial.print(id);
      Serial.println(F(" which is not in MOTORS[]"));
    }
    return;
  }
  rs_decode_feedback(f, lim(i), state[i].fb);
  state[i].have_data  = true;
  state[i].last_rx_ms = millis();
  if (!state[i].online) {
    state[i].online = true;
    printPrefix(i); Serial.print(F("ONLINE  pos="));
    Serial.print(zeroedPos(i) / DEG, 2); Serial.println(F(" deg"));
  }
  if (state[i].enabled && state[i].fb.fault_bits) stopAll(F("motor reported a fault"));
}

// =============================================================================
//  SCAN
// =============================================================================
static void startScan() {
  if (anyEnabled()) { Serial.println(F("[s] press x first (scan only while stopped)")); return; }
  memset(scan_found, 0, sizeof(scan_found));
  scan_active = true;
  scan_next_id = 1;
  Serial.println(F("[scan] probing ids 1..127 ..."));
}

static void serviceScan(uint32_t now) {
  if (!scan_active) return;
  if (scan_next_id <= 127) {
    if (now - scan_last_ms >= 2) {
      CanFrame f;
      rs_build_get_id(HOST_ID, scan_next_id++, f);
      can_send(f);
      scan_last_ms = now;
      if (scan_next_id > 127) scan_done_at = now;
    }
    return;
  }
  if (now - scan_done_at < 200) return;
  scan_active = false;
  int n = 0;
  Serial.print(F("[scan] done. ids found:"));
  for (int id = 1; id <= 127; ++id) if (bit_get(scan_found, id)) { Serial.print(' '); Serial.print(id); ++n; }
  if (!n) Serial.print(F(" none"));
  Serial.println();
}

// =============================================================================
//  CONTROL
// =============================================================================
static void controlStep(uint32_t now) {
  if (scan_active) return;
  if (now - last_request_ms < REQUEST_SPACING_MS) return;

  for (int n = 0; n < NUM_MOTORS; ++n) {
    rr_index = (rr_index + 1) % NUM_MOTORS;
    int i = rr_index;
    if (!MOTORS[i].connected) continue;
    MotorState& s = state[i];
    CanFrame f;

    if (!s.enabled) {
      rs_build_stop(HOST_ID, MOTORS[i].motor_id, false, f);
      can_send(f);
      last_request_ms = now;
      return;
    }

    float dt = (now - s.last_cmd_ms) / 1000.0f;
    if (dt > 0.05f) dt = 0.05f;
    s.last_cmd_ms = now;
    const ImpParams& ip = imp[i];
    // Smooth profile: speed up at ACC, cruise at VEL, slow down at ACC to stop on the goal.
    float goal = s.goal;
    if (s.goal_vel != 0.0f) {                      // streamed goal: keep it moving between messages
      uint32_t age = now - s.goal_ms;
      if (age > STREAM_HOLD_MS) age = STREAM_HOLD_MS;
      goal = clampGoal(i, s.goal + s.goal_vel * (age / 1000.0f));
    }
    imp_profile_step(s.target, s.tvel, goal, ip.vel_deg_s * DEG, ip.acc_deg_s2 * DEG, dt);
    float lim_t = clampGoal(i, s.target);          // never command past the joint limits
    if (lim_t != s.target) { s.target = lim_t; s.tvel = 0.0f; }
    float v_ref = s.tvel;                          // rad/s, 0 when holding

    // Command relative to where the motor IS (raw), the short way round, so a
    // +-180 deg jump in the motor's reported position can never cause a big move.
    float err = rs_wrap(s.target - zeroedPos(i), 2.0f * RS_PI);
    float target_raw = s.fb.pos + err;
    if (err > MAX_TRACK_ERR_DEG * DEG || err < -MAX_TRACK_ERR_DEG * DEG) {
      printPrefix(i); Serial.print(F("tracking error ")); Serial.print(err / DEG, 1);
      Serial.println(F(" deg"));
      stopAll(F("joint blocked / not following"));
      return;
    }

    rs_build_motion(MOTORS[i].motor_id, target_raw, v_ref, ip.kp, ip.kd, ip.t_ff, lim(i), f);
    can_send(f);
    last_request_ms = now;
    return;
  }
}

static void checkTimeouts(uint32_t now) {
  for (int i = 0; i < NUM_MOTORS; ++i) {
    if (state[i].online && (int32_t)(now - state[i].last_rx_ms) > (int32_t)FEEDBACK_TIMEOUT_MS) {
      state[i].online = false;
      printPrefix(i); Serial.println(F("OFFLINE (no feedback)"));
      if (state[i].enabled || anyEnabled()) stopAll(F("feedback lost"));
    }
    if (state[i].enabled && state[i].fb.mode != 2 &&
        (int32_t)(now - state[i].enabled_at_ms) > 300) {
      printPrefix(i); Serial.print(F("did not enter RUN mode (mode="));
      Serial.print(rs_mode_name(state[i].fb.mode)); Serial.println(F(")"));
      stopAll(F("enable not accepted by motor"));
    }
  }
}

// =============================================================================
//  PRINTING
// =============================================================================
// End a status line: in dashboard mode also erase the rest of the old line.
static void eol() {
  if (dashboard) Serial.print(F("\x1b[K"));
  Serial.println();
}

// One joint as a slider line (fixed columns, see slider.h):
//   J1 EN   -90[-----------o--------|----#---------------]90   p=  12.3 g= 30.0 35C
//   o = where the joint IS, # = goal, | = zero, < or > = outside the limits
static void printJointLine(int i) {
  char line[96];
  int n = 0;
  const MotorState& s = state[i];
  const char* st = !MOTORS[i].connected ? "---"
                 : !s.online             ? (s.have_data ? "OFF" : "NR ")
                 : s.fb.fault_bits       ? "FLT"
                 : s.enabled             ? "EN " : "off";
  n += snprintf(line + n, sizeof(line) - n, "J%d %s %4d[", i + 1, st, (int)MOTORS[i].min_deg);
  float lo = MOTORS[i].min_deg, hi = MOTORS[i].max_deg;
  char* bar = line + n;
  for (int k = 0; k < SLIDER_W; ++k) bar[k] = '-';
  int z = slider_deg_cell(0.0f, lo, hi);
  if (z >= 0 && z < SLIDER_W) bar[z] = '|';
  bool live = MOTORS[i].connected && s.online;
  float pos_deg = live ? zeroedPos(i) / DEG : 0.0f;
  if (s.enabled) {
    int g = slider_deg_cell(s.goal / DEG, lo, hi);
    if (g >= 0 && g < SLIDER_W) bar[g] = '#';
  }
  if (live) {
    int c = slider_deg_cell(pos_deg, lo, hi);
    if (c < 0) bar[0] = '<';
    else if (c >= SLIDER_W) bar[SLIDER_W - 1] = '>';
    else bar[c] = 'o';
  }
  n += SLIDER_W;
  n += snprintf(line + n, sizeof(line) - n, "]%-4d", (int)MOTORS[i].max_deg);
  Serial.print(line);
  if (live) {
    char num[12];
    Serial.print(F(" p=")); Serial.print(dtostrf(pos_deg, 6, 1, num));
    if (s.enabled) { Serial.print(F(" g=")); Serial.print(dtostrf(s.goal / DEG, 5, 1, num)); }
    else           Serial.print(F(" g=  -  "));
    Serial.print(' '); Serial.print((int)(s.fb.temp_c + 0.5f)); Serial.print('C');
  }
  eol();
}

static float impValue(int i, ImpParam p) {
  return p == IMP_POS ? state[i].goal / DEG : imp_get(imp[i], p);
}

static void printImpValue(int i, ImpParam p) {
  char num[12];
  bool sel = (p == sel_param);
  Serial.print(sel ? '[' : ' ');
  Serial.print(imp_name(p)); Serial.print(' ');
  switch (p) {
    case IMP_POS: if (state[i].enabled) Serial.print(dtostrf(impValue(i, p), 1, 1, num));
                  else Serial.print('-');
                  break;
    case IMP_VEL: Serial.print(dtostrf(impValue(i, p), 1, 0, num)); break;
    case IMP_ACC: Serial.print(dtostrf(impValue(i, p), 1, 0, num)); break;
    case IMP_KP:  Serial.print(dtostrf(impValue(i, p), 1, 1, num)); break;
    case IMP_KD:  Serial.print(dtostrf(impValue(i, p), 1, 2, num)); break;
    case IMP_TRQ: if (imp[i].t_ff >= 0) Serial.print('+');
                  Serial.print(dtostrf(impValue(i, p), 1, 2, num)); break;
    default: break;
  }
  Serial.print(sel ? ']' : ' ');
}

// "J3 imp: [POS 12.0] VEL 20  KP 15.0  KD 0.80  TRQ +0.00   step=1 deg"
static void printImpLine() {
  int i = selected;
  Serial.print('J'); Serial.print(i + 1); Serial.print(F(" imp:"));
  for (int p = 0; p < IMP_COUNT; ++p) printImpValue(i, (ImpParam)p);
  char num[12];
  float st = IMP_STEPS[sel_param][step_idx[sel_param]];
  Serial.print(F("  step=")); Serial.print(dtostrf(st, 1, st < 0.1f ? 2 : (st < 1.0f ? 1 : 0), num));
  Serial.print(' '); Serial.print(imp_unit(sel_param));
  eol();
}

// 'g': current values as a ready-to-paste IMPEDANCE[] table.
static void printImpTable() {
  char num[12];
  Serial.println();
  Serial.println(F("// ===== copy-paste into src/main.cpp (replace IMPEDANCE[]) ====="));
  Serial.println(F("JointImpedance IMPEDANCE[NUM_MOTORS] = {"));
  Serial.println(F("  //            ---------------- start ----------------    -------------- max (cap) ---------------"));
  Serial.println(F("  //             VEL     ACC     KP      KD      TRQ        VEL     ACC      KP       KD      TRQ"));
  for (int i = 0; i < NUM_MOTORS; ++i) {
    Serial.print(F("  /* J")); Serial.print(i + 1); Serial.print(' '); Serial.print(lim(i).name);
    Serial.print(F(" */ { "));
    const float v[10] = { imp[i].vel_deg_s, imp[i].acc_deg_s2, imp[i].kp, imp[i].kd, imp[i].t_ff,
                          caps[i].vel_max, caps[i].acc_max, caps[i].kp_max, caps[i].kd_max, caps[i].t_max };
    for (int k = 0; k < 10; ++k) {
      Serial.print(dtostrf(v[k], (k == 6 || k == 7) ? 6 : 5, 2, num)); Serial.print('f');
      if (k < 9) Serial.print(k == 4 ? F(",    ") : F(",  "));
    }
    Serial.println(F(" },"));
  }
  Serial.println(F("};"));
  Serial.println();
}

static void printStatus() {
  if (dashboard) {
    Serial.print(F("\x1b" "7"));                      // save cursor (in message area)
    Serial.print(F("\x1b["));                         // messages scroll below the table
    Serial.print(DASH_LINES + 1); Serial.print('r');  // (also re-applied if PuTTY reconnects)
    Serial.print(F("\x1b[?1002h\x1b[?1006h"));        // PuTTY: report mouse click/drag/wheel
    Serial.print(F("\x1b[1;1H"));                     // go to top-left
    Serial.print(F("=== 5 JOINTS ===  e=enable all  x/space=STOP  mouse: drag the sliders"));
    eol();
    Serial.print(F("t=")); Serial.print(millis() / 1000.0f, 1);
    Serial.print(F("s  drops=")); Serial.print(can_tx_dropped());
    Serial.print(F("  drag=goal  wheel=+-1  t=param  +/-=change  [/]=step  h=help"));
    eol();
    for (int i = 0; i < NUM_MOTORS; ++i) printJointLine(i);   // screen rows 3 .. 2+NUM_MOTORS
    printImpLine();
    Serial.print(F("---- messages ----")); eol();
    Serial.print(F("\x1b" "8"));                      // back to the message area
    return;
  }
  Serial.print(F("---- t=")); Serial.print(millis() / 1000.0f, 1);
  Serial.print(F(" s | sel=J")); Serial.print(selected + 1);
  Serial.print(F(" | drops=")); Serial.print(can_tx_dropped());
  Serial.print(F(" ----")); eol();
  printImpLine();
  for (int i = 0; i < NUM_MOTORS; ++i) {
    printPrefix(i);
    if (!MOTORS[i].connected) { Serial.print(F("(not used)")); eol(); continue; }
    if (!state[i].online) {
      Serial.print(state[i].have_data ? F("OFFLINE (stale)") : F("NO RESPONSE"));
      eol();
      continue;
    }
    const RsFeedback& fb = state[i].fb;
    Serial.print(state[i].enabled ? F("EN  ") : F("off "));
    Serial.print(F("pos="));   Serial.print(zeroedPos(i) / DEG, 2);
    if (state[i].enabled) {
      Serial.print(F(" goal=")); Serial.print(state[i].goal / DEG, 1);
      Serial.print(F(" cmd="));  Serial.print(state[i].target / DEG, 2);
    }
    Serial.print(F(" deg | tq="));  Serial.print(fb.torque, 2);
    Serial.print(F(" T="));         Serial.print(fb.temp_c, 1);
    Serial.print(F("C ")); Serial.print(rs_mode_name(fb.mode));
    if (fb.fault_bits) { Serial.print(F(" FAULT=")); Serial.print(fb.fault_bits); }
    eol();
  }
}

static void setDashboard(bool on) {
  dashboard = on;
  if (on) {
    Serial.print(F("\x1b[2J"));                       // clear screen
    Serial.print(F("\x1b["));                         // scroll region below the table
    Serial.print(DASH_LINES + 1); Serial.print('r');
    Serial.print(F("\x1b["));                         // cursor into the message area
    Serial.print(DASH_LINES + 1); Serial.print(F(";1H"));
  } else {
    Serial.print(F("\x1b[?1002l\x1b[?1006l"));        // mouse back to normal (text select)
    Serial.print(F("\x1b[r"));                        // whole screen scrolls again
    Serial.print(F("\x1b[2J\x1b[H"));
  }
}

static void printTable() {
  Serial.println();
  Serial.println(F("// ===== copy-paste into motors5_move/src/main.cpp (replace MOTORS[]) ====="));
  Serial.println(F("MotorConfig MOTORS[NUM_MOTORS] = {"));
  for (int i = 0; i < NUM_MOTORS; ++i) {
    Serial.print(F("  { \"")); Serial.print(MOTORS[i].name); Serial.print(F("\", "));
    Serial.print(lim(i).name); Serial.print(F(", "));
    Serial.print(MOTORS[i].motor_id); Serial.print(F(", "));
    Serial.print(MOTORS[i].connected ? F("true, ") : F("false, "));
    Serial.print(MOTORS[i].zero_offset, 6); Serial.print(F("f, "));
    Serial.print(MOTORS[i].min_deg, 1); Serial.print(F("f, "));
    Serial.print(MOTORS[i].max_deg, 1); Serial.print(F("f },"));
    if (MOTORS[i].zero_offset != compiled_offsets[i]) Serial.print(F("  // updated"));
    Serial.println();
  }
  Serial.println(F("};"));
  Serial.println();
}

static void printHelp() {
  Serial.println(F("Mouse: e, then click/drag a joint's slider (wheel = +-1 deg). Shift+drag selects text."));
  Serial.println(F("Keys: x/space=STOP  e=enable  1-5=select  0=all to zero"));
  Serial.println(F("Impedance: t=next param (POS VEL ACC KP KD TRQ)  +/-=increase/decrease  ]/[=step"));
  Serial.println(F("      i3 kp 40<Enter> = set exactly (p v a kp kd t)  g=print"));
  Serial.println(F("      a3 20<Enter>=goal  s=scan ids  z=zero all  k=zero selected  p=table  m=pause  v=view  h=help"));
}

// =============================================================================
//  SERIAL INPUT
// =============================================================================
static void setGoal(int i, float rad, bool quiet = false) {
  if (!state[i].enabled) { printPrefix(i); Serial.println(F("not enabled (press e)")); return; }
  float g = clampGoal(i, rad);
  state[i].goal = g;
  state[i].goal_vel = 0.0f;
  if (quiet) return;                         // mouse: the slider shows it
  if (g != rad) { printPrefix(i); Serial.println(F("goal clamped to joint limit")); }
  printPrefix(i); Serial.print(F("goal -> ")); Serial.print(g / DEG, 1); Serial.println(F(" deg"));
}

// Change one impedance parameter of joint i (VEL/KP/KD/TRQ; POS goes through setGoal).
static void setImp(int i, ImpParam p, float v) {
  if (p == IMP_POS) { setGoal(i, v * DEG); return; }
  float got = imp_set(imp[i], p, v, caps[i]);
  printPrefix(i); Serial.print(imp_name(p)); Serial.print(F(" -> "));
  Serial.print(got, p == IMP_KD || p == IMP_TRQ ? 2 : 1);
  Serial.print(' '); Serial.print(imp_unit(p));
  if (got != v) Serial.print(F("  (clamped to safety cap)"));
  if (p == IMP_KP && got == 0.0f && state[i].enabled)
    Serial.print(F("  WARNING: KP 0 = no position hold"));
  Serial.println();
}

static void stepImp(int dir) {
  float st = IMP_STEPS[sel_param][step_idx[sel_param]] * dir;
  setImp(selected, sel_param, impValue(selected, sel_param) + st);
}

// ---- mouse on the sliders ----
static EscParser esc;
static int       drag_joint = -1;            // joint whose slider the left button grabbed

static void handleMouse(const MouseEvent& ev) {
  if (!dashboard) return;
  int row_joint = ev.row - 3;                // joint lines are screen rows 3 .. 2+NUM_MOTORS
  bool on_row = row_joint >= 0 && row_joint < NUM_MOTORS;

  if (ev.release) { drag_joint = -1; return; }

  if (ev.b & 64) {                           // wheel: 64 up = +1 deg, 65 down = -1 deg
    if (!on_row || !state[row_joint].enabled) return;
    float step = (ev.b & 1) ? -1.0f : 1.0f;
    setGoal(row_joint, state[row_joint].goal + step * DEG, true);
    return;
  }

  int i;
  if (ev.b & 32) {                           // drag (motion with button held)
    if ((ev.b & 3) != 0 || drag_joint < 0) return;   // left button only
    i = drag_joint;
  } else {                                   // press
    if ((ev.b & 3) != 0 || !on_row || !slider_col_hit(ev.col)) { drag_joint = -1; return; }
    i = row_joint;
    if (!state[i].enabled) {
      printPrefix(i); Serial.println(F("not enabled (press e)"));
      return;
    }
    drag_joint = i;
  }
  if (!state[i].enabled) { drag_joint = -1; return; }
  float deg = slider_cell_deg(slider_col_to_cell(ev.col), MOTORS[i].min_deg, MOTORS[i].max_deg);
  setGoal(i, deg * DEG, true);
}

static void runImpLine() {
  const char* p = line_buf + 1;
  int m = *p - '1';
  const char* usage = "usage: i3 kp 40 | i1 kd 1.2 | i2 v 15 | i4 a 30 | i4 t 0.5 | i5 p 30";
  if (m < 0 || m >= NUM_MOTORS) { Serial.println(usage); return; }
  const char* rest;
  ImpParam which = imp_parse_name(p + 1, &rest);
  if (which == IMP_COUNT) { Serial.println(usage); return; }
  char* end;
  float v = strtod(rest, &end);
  if (end == rest) { Serial.println(usage); return; }
  setImp(m, which, v);
}

static void runLine() {
  line_buf[line_len] = 0;
  if (line_buf[0] == 'i') { runImpLine(); return; }
  const char* p = line_buf + 1;
  int m = *p - '1';
  if (m < 0 || m >= NUM_MOTORS) { Serial.println(F("usage: a1 30 ... a5 -15")); return; }
  char* end;
  float deg = strtod(p + 1, &end);
  if (end == p + 1) { Serial.println(F("usage: a1 30 ... a5 -15")); return; }
  char* end2;
  float vel = strtod(end, &end2);                // optional speed [deg/s]: streamed goal (quiet)
  if (end2 == end) { setGoal(m, deg * DEG); return; }
  if (!state[m].enabled) return;
  float vmax = imp[m].vel_deg_s;
  if (vel > vmax) vel = vmax;
  if (vel < -vmax) vel = -vmax;
  state[m].goal = clampGoal(m, deg * DEG);
  state[m].goal_vel = vel * DEG;
  state[m].goal_ms = millis();
}

static void handleKey(char c) {
  do {                                         // (continue = done with this key)
    if (c == 'x' || c == 'X') {
      line_mode = false; esc_reset(esc); drag_joint = -1;
      stopAll(F("key x")); continue;
    }

    EscResult r = esc_feed(esc, c);           // mouse reports / arrow keys
    if (r == ESC_MOUSE) { handleMouse(esc.ev); continue; }
    if (r == ESC_EAT) continue;

    if (line_mode) {
      if (c == '\r' || c == '\n') { line_mode = false; runLine(); }
      else if (line_len < sizeof(line_buf) - 1) line_buf[line_len++] = c;
      continue;
    }

    if (c >= '1' && c < '1' + NUM_MOTORS) {
      selected = c - '1';
      Serial.print(F("selected J")); Serial.println(selected + 1);
      continue;
    }
    switch (c) {
      case ' ': stopAll(F("space")); break;
      case 'a': case 'A': line_mode = true; line_len = 0; line_buf[line_len++] = 'a';
                Serial.println(F("[type joint and degrees, then Enter]")); break;
      case 'i': case 'I': line_mode = true; line_len = 0; line_buf[line_len++] = 'i';
                Serial.println(F("[type joint, param (p v a kp kd t) and value, then Enter: 3 kp 40]")); break;
      case 'e': case 'E': enableAll(); break;
      case 't': case 'T': sel_param = (ImpParam)((sel_param + 1) % IMP_COUNT);
                Serial.print(F("+/- now change ")); Serial.print(imp_name(sel_param));
                Serial.print(F(" (")); Serial.print(imp_unit(sel_param)); Serial.println(')'); break;
      case '+': case '=': stepImp(+1); break;
      case '-': case '_': stepImp(-1); break;
      case ']': case '[': {
        int& si = step_idx[sel_param];
        if (c == ']' && si < IMP_STEP_COUNT - 1) ++si;
        if (c == '[' && si > 0) --si;
        Serial.print(imp_name(sel_param)); Serial.print(F(" step = "));
        Serial.print(IMP_STEPS[sel_param][si], IMP_STEPS[sel_param][si] < 0.1f ? 2 : 1);
        Serial.print(' '); Serial.println(imp_unit(sel_param)); break;
      }
      case 'g': case 'G': printImpTable(); break;
      case '0': for (int i = 0; i < NUM_MOTORS; ++i) if (state[i].enabled) setGoal(i, 0.0f); break;
      case 's': case 'S': startScan(); break;
      case 'z': case 'Z': {
        if (anyEnabled()) { Serial.println(F("[z] press x first (only while stopped)")); break; }
        int n = 0;
        for (int i = 0; i < NUM_MOTORS; ++i) {
          if (!MOTORS[i].connected) continue;
          printPrefix(i);
          if (!state[i].online) { Serial.println(F("OFFLINE - zero NOT captured")); continue; }
          MOTORS[i].zero_offset = state[i].fb.pos;
          Serial.print(F("zero captured: ")); Serial.print(MOTORS[i].zero_offset, 6);
          Serial.println(F(" rad"));
          ++n;
        }
        if (!n) { Serial.println(F("[z] NO motor online - nothing captured (check power / CAN)")); break; }
        Serial.println(F("[z] saved in RAM only: paste this table into main.cpp and re-flash"));
        printTable(); break;
      }
      case 'k': case 'K': {                     // zero ONLY the selected joint
        if (anyEnabled()) { Serial.println(F("[k] press x first (only while stopped)")); break; }
        int i = selected;
        printPrefix(i);
        if (!MOTORS[i].connected || !state[i].online) {
          Serial.println(F("OFFLINE - zero NOT captured (check power / CAN / id)"));
          break;
        }
        MOTORS[i].zero_offset = state[i].fb.pos;
        Serial.print(F("zero captured (only this joint): "));
        Serial.print(MOTORS[i].zero_offset, 6); Serial.println(F(" rad"));
        Serial.println(F("[k] saved in RAM only: paste this table into main.cpp and re-flash"));
        printTable(); break;
      }
      case 'p': case 'P': printTable(); break;
      case 'W': twin_usb = true;  break;                     // quiet: rosbridge asks for R2 lines
      case 'w': twin_usb = false; break;
      case 'm': case 'M': stream_on = !stream_on;
                Serial.println(stream_on ? F("[status ON]") : F("[status PAUSED]")); break;
      case 'v': case 'V': setDashboard(!dashboard);
                Serial.println(dashboard ? F("[view: fixed table]") : F("[view: scrolling]")); break;
      case 'h': case 'H': case '?': printHelp(); break;
      default: break;
    }
  } while (0);
}

// ---------------------------------------------------------------- rosbridge
static int motorById(uint8_t id) {
  for (int i = 0; i < NUM_MOTORS; ++i)
    if (MOTORS[i].connected && MOTORS[i].motor_id == id) return i;
  return -1;
}

static void onBridgePacket(const BridgePkt& k, uint32_t now) {
  int i = motorById(k.id);
  if (i < 0) return;                           // other arm, wrists, fingers: not on this board
  if (!bridge_mode) {
    bridge_mode = true;
    Serial.println(F("[bridge] rosbridge stream detected - keys are ignored until it stops"));
  }
  bridge_last_ms = now;
  ++bridge_pkts;
  if (!state[i].enabled) {
    if (bridge_blocked) return;
    bool verbose = now - bridge_warn_ms[i] > 2000;
    if (!enableJoint(i, verbose)) { if (verbose) bridge_warn_ms[i] = now; return; }
  }
  const ImpCaps& c = caps[i];
  imp[i].kp   = imp_clampf(k.kp, 0.0f, c.kp_max);
  imp[i].kd   = imp_clampf(k.kd, 0.0f, c.kd_max);
  imp[i].t_ff = imp_clampf(k.torque, -c.t_max, c.t_max);
  float vmax = imp[i].vel_deg_s * DEG;
  state[i].goal     = clampGoal(i, SIM_SIGN[i] * k.pos);
  state[i].goal_vel = imp_clampf(SIM_SIGN[i] * k.vel, -vmax, vmax);
  state[i].goal_ms  = now;
}

// Keys wait TEXT_DELAY_MS: if a binary byte follows (a rosbridge packet starting mid-stream),
// they are dropped - so float bytes can never act as 'z', 'e', '0' ... keys.
static const uint32_t TEXT_DELAY_MS     = 3;
static const uint32_t BRIDGE_TIMEOUT_MS = 500;
static BridgeParser   bridge_rx;
static char           pend_c[64];
static uint32_t       pend_t[64];
static int            pend_n = 0;
static uint32_t       text_quiet_until = 0;

static void handleSerial() {
  uint32_t now = millis();
  while (Serial.available() > 0) {
    uint8_t c = (uint8_t)Serial.read();
    BridgePkt k;
    if (bridge_rx.feed(c, k)) { pend_n = 0; onBridgePacket(k, now); continue; }
    if (bridge_mode) continue;
    if (bridge_binary_byte(c)) { pend_n = 0; text_quiet_until = now + 20; continue; }
    if ((int32_t)(now - text_quiet_until) < 0) continue;
    if (pend_n < 64) { pend_c[pend_n] = (char)c; pend_t[pend_n] = now; ++pend_n; }
  }
  int done = 0;
  while (done < pend_n && now - pend_t[done] >= TEXT_DELAY_MS) handleKey(pend_c[done++]);
  if (done) {
    for (int j = done; j < pend_n; ++j) { pend_c[j - done] = pend_c[j]; pend_t[j - done] = pend_t[j]; }
    pend_n -= done;
  }
  if (bridge_mode && now - bridge_last_ms > BRIDGE_TIMEOUT_MS) {
    bridge_mode = false;
    bridge_blocked = false;
    text_quiet_until = now + 50;
    for (int i = 0; i < NUM_MOTORS; ++i) {      // hold where the command is now
      state[i].goal = state[i].target;
      state[i].goal_vel = 0.0f;
    }
    Serial.print(F("[bridge] stream stopped after ")); Serial.print(bridge_pkts);
    Serial.println(F(" packets - joints hold, keys work again (x = STOP)"));
    bridge_pkts = 0;
  }
}

// Copy IMPEDANCE[] into the live values; keep caps inside the motor's hardware
// range and start values inside the caps (with a message if anything changed).
static void loadImpedance() {
  for (int i = 0; i < NUM_MOTORS; ++i) {
    const JointImpedance& J = IMPEDANCE[i];
    const RsModelLimits& L = lim(i);
    float hw_t = L.t_max < -L.t_min ? L.t_max : -L.t_min;
    caps[i] = { J.vel_max < 1.0f ? 1.0f : J.vel_max,
                J.acc_max < 1.0f ? 1.0f : J.acc_max,
                imp_clampf(J.kp_max, 0.0f, L.kp_max),
                imp_clampf(J.kd_max, 0.0f, L.kd_max),
                imp_clampf(J.trq_max, 0.0f, hw_t) };
    if (caps[i].kp_max != J.kp_max || caps[i].kd_max != J.kd_max || caps[i].t_max != J.trq_max) {
      printPrefix(i); Serial.println(F("IMPEDANCE[] cap above motor limit - lowered"));
    }
    imp[i] = { 0, 0, 0, 0, 0 };
    imp_set(imp[i], IMP_VEL, J.vel, caps[i]);
    imp_set(imp[i], IMP_ACC, J.acc, caps[i]);
    imp_set(imp[i], IMP_KP,  J.kp,  caps[i]);
    imp_set(imp[i], IMP_KD,  J.kd,  caps[i]);
    imp_set(imp[i], IMP_TRQ, J.trq, caps[i]);
    if (imp[i].vel_deg_s != J.vel || imp[i].acc_deg_s2 != J.acc || imp[i].kp != J.kp || imp[i].kd != J.kd || imp[i].t_ff != J.trq) {
      printPrefix(i); Serial.println(F("IMPEDANCE[] start value above its cap - clamped"));
    }
  }
}

// =============================================================================
// Real -> sim: joint angles out of USART1 TX = D1 (PA9) to a USB-TTL adapter (see twin.h).
static Uart TwinSerial(PA10, PA9);
static uint32_t last_twin_ms = 0;

static void sendTwin(uint32_t now) {
  if (now - last_twin_ms < TWIN_PERIOD_MS) return;
  last_twin_ms = now;
  char line[TWIN_LINE_CAP]; size_t n = 0;
  const size_t cap = sizeof(line) - 1;          // keep room for '\n'
  line[n++] = 'R'; line[n++] = '2'; line[n] = 0;
  twin_put_uint(line, cap, &n, now);
  for (int i = 0; i < NUM_MOTORS; ++i) {
    const MotorState& s = state[i];
    const char* st = (!MOTORS[i].connected || !s.online) ? "NR"
                   : s.fb.fault_bits ? "FLT" : s.enabled ? "EN" : "OFF";
    bool d = s.have_data;
    twin_put_str(line, cap, &n, st);
    twin_put_deg(line, cap, &n, d ? zeroedPos(i) / DEG : 0.0f);
    twin_put_deg(line, cap, &n, s.goal / DEG);
    twin_put_deg(line, cap, &n, s.target / DEG);
    twin_put_deg(line, cap, &n, d ? s.fb.vel / DEG : 0.0f);
    twin_put_deg(line, cap, &n, d ? s.fb.torque : 0.0f);
    twin_put_deg(line, cap, &n, d ? s.fb.temp_c : 0.0f);
    twin_put_deg(line, cap, &n, imp[i].kp);
    twin_put_deg(line, cap, &n, imp[i].kd);
    twin_put_deg(line, cap, &n, imp[i].t_ff);
  }
  line[n++] = '\n';
  if ((size_t)TwinSerial.availableForWrite() >= n) TwinSerial.write((const uint8_t*)line, n);  // never block the motors
  if ((twin_usb || bridge_mode) && (size_t)Serial.availableForWrite() >= n)
    Serial.write((const uint8_t*)line, n);                       // read by rosbridge -> joint monitor
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  TwinSerial.begin(TWIN_BAUD);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) {}

  memset(state, 0, sizeof(state));
  for (int i = 0; i < NUM_MOTORS; ++i) {
    compiled_offsets[i] = MOTORS[i].zero_offset;
  }

  if (dashboard) setDashboard(true);
  Serial.println(F("=== motors5_move: 5 joints (2x RS03, RS02, 2x RS00) ==="));
  Serial.println(F("!!! Motors start DISABLED. 'e' enables, 'x' or space STOPS. 's' finds IDs. !!!"));
  loadImpedance();                            // after the screen clear, so warnings stay visible
  can_ok = can_begin(CAN_BITRATE);
  if (!can_ok) { Serial.print(F("[error] CAN init failed: ")); Serial.println(can_last_error()); }
  printHelp();
}

void loop() {
  uint32_t now = millis();
  handleSerial();
  if (!can_ok) return;

  can_service();
  CanFrame f;
  for (int k = 0; k < 16 && can_receive(f); ++k) handleFrame(f);

  now = millis();
  serviceScan(now);
  controlStep(now);
  checkTimeouts(now);
  sendTwin(now);

  if (stream_on && !twin_usb && !bridge_mode && now - last_print_ms >= PRINT_PERIOD_MS) {   // table off while rosbridge reads
    last_print_ms = now;
    printStatus();
  }
}
