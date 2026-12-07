// impedance.h - per-joint impedance (MIT / type-1) parameters, adjustable live
//
// The motor computes, every control cycle:
//     torque = KP * (POS - actual_pos) + KD * (VEL - actual_vel) + TRQ
//
//   POS  goal position      [deg]   (relative to your zero, inside min/max_deg)
//   VEL  travel speed       [deg/s] top speed when walking to the goal; the current
//                                   speed is sent as the velocity reference, so
//                                   KD helps the move instead of braking it
//   ACC  acceleration       [deg/s^2] how gently it speeds up and slows down
//                                   (lower = smoother start and stop)
//   KP   stiffness          [Nm/rad]
//   KD   damping            [Nm*s/rad]
//   TRQ  feed-forward torque [Nm]   e.g. a bit of gravity compensation
//
// Pure logic (no Arduino) so it can be unit-tested on a PC.
#pragma once
#include <stdint.h>
#include "robstride_protocol.h"

enum ImpParam : uint8_t { IMP_POS = 0, IMP_VEL, IMP_ACC, IMP_KP, IMP_KD, IMP_TRQ, IMP_COUNT };

struct ImpParams {
  float vel_deg_s;   // travel speed
  float acc_deg_s2;  // acceleration / deceleration
  float kp;
  float kd;
  float t_ff;        // Nm
};

// Highest values + and i may set (the lowest: VEL 1, ACC 1, KP 0, KD 0, TRQ -t_max).
struct ImpCaps { float vel_max, acc_max, kp_max, kd_max, t_max; };

// Number of step sizes per parameter (] and [ pick bigger / smaller).
static const int IMP_STEP_COUNT = 4;

static inline const char* imp_name(ImpParam p) {
  switch (p) {
    case IMP_POS: return "POS";
    case IMP_VEL: return "VEL";
    case IMP_ACC: return "ACC";
    case IMP_KP:  return "KP";
    case IMP_KD:  return "KD";
    case IMP_TRQ: return "TRQ";
    default:      return "?";
  }
}
static inline const char* imp_unit(ImpParam p) {
  switch (p) {
    case IMP_POS: return "deg";
    case IMP_VEL: return "deg/s";
    case IMP_ACC: return "deg/s2";
    case IMP_KP:  return "Nm/rad";
    case IMP_KD:  return "Nm*s/rad";
    case IMP_TRQ: return "Nm";
    default:      return "";
  }
}

// Parse "p", "pos", "v", "vel", "a", "acc", "kp", "kd", "t", "trq", "tq" (case-insensitive).
// Returns IMP_COUNT if unknown.
static inline ImpParam imp_parse_name(const char* s, const char** end) {
  auto lc = [](char c) { return (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c; };
  auto is_alpha = [&](char c) { c = lc(c); return c >= 'a' && c <= 'z'; };
  char w[8]; int n = 0;
  while (*s == ' ') ++s;
  while (is_alpha(*s) && n < 7) w[n++] = lc(*s++);
  w[n] = 0;
  if (end) *end = s;
  auto eq = [&](const char* a) { int i = 0; while (a[i] && a[i] == w[i]) ++i; return a[i] == 0 && w[i] == 0; };
  if (eq("p") || eq("pos"))               return IMP_POS;
  if (eq("v") || eq("vel"))               return IMP_VEL;
  if (eq("a") || eq("acc"))               return IMP_ACC;
  if (eq("kp"))                           return IMP_KP;
  if (eq("kd"))                           return IMP_KD;
  if (eq("t") || eq("tq") || eq("trq"))   return IMP_TRQ;
  return IMP_COUNT;
}

static inline float imp_clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

// Read / write one of VEL, ACC, KP, KD, TRQ (POS lives in the joint's goal).
static inline float imp_get(const ImpParams& p, ImpParam which) {
  switch (which) {
    case IMP_VEL: return p.vel_deg_s;
    case IMP_ACC: return p.acc_deg_s2;
    case IMP_KP:  return p.kp;
    case IMP_KD:  return p.kd;
    case IMP_TRQ: return p.t_ff;
    default:      return 0.0f;
  }
}

// Sets the value clamped to the model's caps; returns the value actually stored.
// VEL and ACC have a floor of 1 so a joint can never get stuck "moving at 0".
static inline float imp_set(ImpParams& p, ImpParam which, float v, const ImpCaps& c) {
  switch (which) {
    case IMP_VEL: return p.vel_deg_s = imp_clampf(v, 1.0f, c.vel_max);
    case IMP_ACC: return p.acc_deg_s2 = imp_clampf(v, 1.0f, c.acc_max);
    case IMP_KP:  return p.kp        = imp_clampf(v, 0.0f, c.kp_max);
    case IMP_KD:  return p.kd        = imp_clampf(v, 0.0f, c.kd_max);
    case IMP_TRQ: return p.t_ff      = imp_clampf(v, -c.t_max, c.t_max);
    default:      return 0.0f;
  }
}

// One step of the smooth motion profile (trapezoid: speed up at amax, cruise at
// vmax, slow down at amax so it arrives at the goal with zero speed).
// pos, vel, goal in rad / rad/s;  vmax rad/s;  amax rad/s^2;  dt s.
static inline void imp_profile_step(float& pos, float& vel, float goal,
                                    float vmax, float amax, float dt) {
  if (dt <= 0.0f) return;
  float d = goal - pos;
  float dv_max = amax * dt;
  if (fabsf(d) < 1e-6f && fabsf(vel) <= dv_max) { pos = goal; vel = 0.0f; return; }
  // Fastest speed that can still stop on the goal (discrete-time: v*dt + v^2/(2a) = |d|).
  float v_stop = sqrtf(dv_max * dv_max + 2.0f * amax * fabsf(d)) - dv_max;
  float v_des  = (v_stop < vmax ? v_stop : vmax) * (d > 0 ? 1.0f : -1.0f);
  vel += imp_clampf(v_des - vel, -dv_max, dv_max);
  float step = vel * dt;
  // Reaching / crossing the goal this step at low speed: arrive exactly.
  if (((d > 0 && step >= d) || (d < 0 && step <= d)) && fabsf(vel) <= 2.0f * dv_max) {
    pos = goal; vel = 0.0f; return;
  }
  pos += step;
}
