// twin.h  --  "real -> sim" line sent on a second UART (USB-TTL adapter on D1/PA9).
//
// One line every TWIN_PERIOD_MS, plain ASCII, no floats in printf (newlib-nano):
//     R2 <ms>  then for each joint 1..5, 10 fields:
//        <st> <pos> <goal> <cmd> <vel> <trq> <temp> <kp> <kd> <tff>
//     st   EN (enabled), OFF (online, disabled), NR (no reply), FLT (fault)
//     pos  measured angle, deg from the saved zero (real frame, before Isaac's SIGN)
//     goal goal from Isaac/rosbridge or the tuner, deg      cmd  smoothed command sent now, deg
//     vel  measured deg/s     trq  measured Nm     temp  degC
//     kp Nm/rad, kd Nm*s/rad, tff Nm : the gains currently sent to the motor
#pragma once
#include <stdint.h>
#include <stddef.h>

static const uint32_t TWIN_BAUD      = 460800;   // ~19 kB/s of lines at 50 Hz
static const uint32_t TWIN_PERIOD_MS = 20;      // 50 Hz
static const size_t   TWIN_LINE_CAP  = 512;

// Append "<space>-12.34" to buf at *n (centidegrees, rounded). Returns false if it would not fit.
inline bool twin_put_deg(char* buf, size_t cap, size_t* n, float deg) {
  long c = (long)(deg * 100.0f + (deg >= 0 ? 0.5f : -0.5f));
  char tmp[16]; int k = 0;
  bool neg = c < 0; unsigned long u = neg ? (unsigned long)(-c) : (unsigned long)c;
  unsigned long whole = u / 100, frac = u % 100;
  tmp[k++] = (char)('0' + frac % 10); tmp[k++] = (char)('0' + frac / 10); tmp[k++] = '.';
  do { tmp[k++] = (char)('0' + whole % 10); whole /= 10; } while (whole && k < 14);
  if (neg) tmp[k++] = '-';
  if (*n + 1 + k >= cap) return false;
  buf[(*n)++] = ' ';
  while (k) buf[(*n)++] = tmp[--k];
  buf[*n] = 0;
  return true;
}

inline bool twin_put_str(char* buf, size_t cap, size_t* n, const char* s) {
  size_t len = 0; while (s[len]) ++len;
  if (*n + 1 + len >= cap) return false;
  buf[(*n)++] = ' ';
  for (size_t i = 0; i < len; ++i) buf[(*n)++] = s[i];
  buf[*n] = 0;
  return true;
}

inline bool twin_put_uint(char* buf, size_t cap, size_t* n, uint32_t v) {
  char tmp[12]; int k = 0;
  do { tmp[k++] = (char)('0' + v % 10); v /= 10; } while (v);
  if (*n + 1 + k >= cap) return false;
  buf[(*n)++] = ' ';
  while (k) buf[(*n)++] = tmp[--k];
  buf[*n] = 0;
  return true;
}
