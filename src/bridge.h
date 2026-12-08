// bridge.h - binary joint packets from rosbridge 1.py (Isaac Sim / IsaacLab -> UDP -> serial).
//
// Packet (22 bytes, little endian), as rosbridge 1.py builds it:
//   uint8 id | float32 pos | float32 vel | float32 torque | float32 kp | float32 kd | uint8 xor-checksum
// pos [rad] and vel [rad/s] are SIM joint values; torque [Nm], kp, kd go to the motor's MIT command.
// Finger packets (id 9: pos = finger number, vel = finger position) pass the checks and are ignored
// by the firmware because no motor has id 9.
//
// The parser slides over the byte stream: a packet is accepted only if its checksum matches and
// every value is finite and plausible, so it re-synchronises by itself after a lost byte.
// Pure logic (no Arduino calls) so tests/test_bridge.cpp can test it on the PC.
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>

static const int BRIDGE_PKT_LEN = 22;

struct BridgePkt {
  uint8_t id;
  float pos, vel, torque, kp, kd;
};

static inline float bridge_f32(const uint8_t* p) {
  float f;
  memcpy(&f, p, 4);                       // the STM32 and the PC are both little endian
  return f;
}

static inline bool bridge_plausible(const BridgePkt& k) {
  const float v[5] = { k.pos, k.vel, k.torque, k.kp, k.kd };
  for (int i = 0; i < 5; ++i)
    if (!isfinite(v[i])) return false;
  return k.id >= 1 && k.id <= 31 &&
         fabsf(k.pos) < 50.0f && fabsf(k.vel) < 200.0f && fabsf(k.torque) < 200.0f &&
         k.kp >= 0.0f && k.kp <= 5000.0f && k.kd >= 0.0f && k.kd <= 500.0f;
}

// Bytes that never occur in typed text / terminal mouse reports, but nearly always within the
// first few bytes of a binary packet (ids 1..17, 0x00 in round floats, 0x80+ in float bytes).
static inline bool bridge_binary_byte(uint8_t c) {
  if (c == '\t' || c == '\n' || c == '\r' || c == 0x1B) return false;
  return c < 0x20 || c >= 0x7F;
}

struct BridgeParser {
  uint8_t buf[BRIDGE_PKT_LEN];
  int     n = 0;

  void reset() { n = 0; }

  // Feed one byte. Returns true (and fills out) when the last 22 bytes are a valid packet.
  bool feed(uint8_t c, BridgePkt& out) {
    if (n == BRIDGE_PKT_LEN) {                  // slide by one
      memmove(buf, buf + 1, BRIDGE_PKT_LEN - 1);
      n = BRIDGE_PKT_LEN - 1;
    }
    buf[n++] = c;
    if (n < BRIDGE_PKT_LEN) return false;
    uint8_t x = 0;
    for (int i = 0; i < BRIDGE_PKT_LEN - 1; ++i) x ^= buf[i];
    if (x != buf[BRIDGE_PKT_LEN - 1]) return false;
    BridgePkt k;
    k.id = buf[0];
    k.pos = bridge_f32(buf + 1);
    k.vel = bridge_f32(buf + 5);
    k.torque = bridge_f32(buf + 9);
    k.kp = bridge_f32(buf + 13);
    k.kd = bridge_f32(buf + 17);
    if (!bridge_plausible(k)) return false;
    out = k;
    n = 0;                                      // consumed: the next byte starts a new packet
    return true;
  }
};
