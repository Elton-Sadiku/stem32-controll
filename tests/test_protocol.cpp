// Host-side sanity test for robstride_protocol.h
//   g++ -std=c++11 -Wall -Wextra -I../src test_protocol.cpp -o t && ./t
#include <cstdio>
#include <cmath>
#include "robstride_protocol.h"

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)
#define NEAR(a, b, eps) CHECK(std::fabs((a) - (b)) < (eps))

// Build a type-2 frame the way a motor would.
static CanFrame makeFeedback(uint8_t motor, uint8_t host, uint8_t mode, uint8_t faults,
                             float p, float v, float t, float temp, RsModel m) {
  const RsModelLimits& L = rs_limits(m);
  CanFrame f; rs_clear(f);
  f.id = ((uint32_t)RS_TYPE_FEEDBACK << 24) | ((uint32_t)mode << 22) |
         ((uint32_t)faults << 16) | ((uint32_t)motor << 8) | host;
  uint16_t up = rs_float_to_uint(p, L.p_min, L.p_max);
  uint16_t uv = rs_float_to_uint(v, L.v_min, L.v_max);
  uint16_t ut = rs_float_to_uint(t, L.t_min, L.t_max);
  uint16_t uT = (uint16_t)(temp * 10);
  f.data[0] = up >> 8; f.data[1] = up; f.data[2] = uv >> 8; f.data[3] = uv;
  f.data[4] = ut >> 8; f.data[5] = ut; f.data[6] = uT >> 8; f.data[7] = uT;
  return f;
}

int main() {
  // Request frames
  CanFrame f;
  rs_build_stop(0xFD, 7, false, f);
  CHECK(f.id == 0x0400FD07u && f.extended && f.len == 8 && f.data[0] == 0);
  rs_build_get_id(0xFD, 127, f);
  CHECK(f.id == 0x0000FD7Fu);
  rs_build_active_report(0xFD, 3, true, f);
  CHECK(f.id == 0x1800FD03u && f.data[0] == 1 && f.data[5] == 6 && f.data[6] == 1);

  // Feedback decode per model
  RsModel models[3] = { RS03, RS02, RS00 };
  for (RsModel m : models) {
    const RsModelLimits& L = rs_limits(m);
    CanFrame fb = makeFeedback(12, 0xFD, 2, 0x01, 1.2345f, L.v_max * 0.5f, L.t_min * 0.25f, 31.7f, m);
    CHECK(rs_is_feedback(fb));
    RsFeedback out;
    rs_decode_feedback(fb, L, out);
    CHECK(out.motor_id == 12 && out.host_id == 0xFD && out.mode == 2 && out.fault_bits == 1);
    NEAR(out.pos, 1.2345f, 4e-4f);                     // 8pi/65535 ~ 3.8e-4 rad/LSB
    NEAR(out.vel, L.v_max * 0.5f, L.v_max * 1e-4f);
    NEAR(out.torque, L.t_min * 0.25f, -L.t_min * 1e-4f);
    NEAR(out.temp_c, 31.7f, 0.11f);
  }

  // Extremes of the 16-bit range
  NEAR(rs_uint_to_float(0, -4 * RS_PI, 4 * RS_PI), -4 * RS_PI, 1e-5f);
  NEAR(rs_uint_to_float(65535, -4 * RS_PI, 4 * RS_PI), 4 * RS_PI, 1e-5f);

  // get-id reply detection
  CanFrame r; rs_clear(r); r.id = (0u << 24) | (5u << 8) | 0xFE;
  CHECK(rs_is_get_id_reply(r) && rs_id_src(r.id) == 5);

  // Zero offset + wrap
  const RsModelLimits& L = rs_limits(RS03);
  NEAR(rs_zeroed_position(1.0f, 0.25f, ZERO_WRAP_NONE, L), 0.75f, 1e-6f);
  // raw rolled over from +4pi to -4pi: true delta is small and positive
  NEAR(rs_zeroed_position(-4 * RS_PI + 0.1f, 4 * RS_PI - 0.1f, ZERO_WRAP_FEEDBACK_RANGE, L), 0.2f, 1e-4f);
  // inside the range: FEEDBACK_RANGE wrap is a no-op
  NEAR(rs_zeroed_position(5.0f, -2.0f, ZERO_WRAP_FEEDBACK_RANGE, L), 7.0f, 1e-5f);
  NEAR(rs_zeroed_position(3.0f, -3.0f, ZERO_WRAP_PI, L), 6.0f - 2 * RS_PI, 1e-5f);

  printf(fails ? "%d FAILED\n" : "all tests passed\n", fails);
  return fails ? 1 : 0;
}
