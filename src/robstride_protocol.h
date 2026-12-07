// =============================================================================
//  robstride_protocol.h  --  RobStride "private protocol" helpers (RS00..RS04)
// =============================================================================
//  Pure C++ (no Arduino / HAL dependency) so it can also be unit-tested on a PC.
//
//  PROTOCOL ASSUMPTIONS  (check these against the manual for YOUR firmware):
//
//  * Bus: classic CAN 2.0B, 1 Mbit/s, 29-bit EXTENDED identifiers, DLC 8.
//
//  * 29-bit identifier layout:
//        bits 28..24 : communication type (5 bits)
//        bits 23..8  : "data area 2" (16 bits, meaning depends on type)
//        bits  7..0  : destination address
//    For host -> motor frames, data area 2 usually carries the HOST id in
//    bits 15..8 of the identifier, and bits 7..0 is the MOTOR id.
//
//  * Type 2 (motor feedback, motor -> host):
//        id bits  7..0  : host id
//        id bits 15..8  : motor CAN id          <-- used to route the frame
//        id bits 21..16 : fault flags (bit16 undervoltage, bit17 overcurrent,
//                         bit18 over-temp, bit19 magnetic encoder fault,
//                         bit20 HALL encoder fault, bit21 not calibrated)
//        id bits 23..22 : mode (0 = Reset/disabled, 1 = Calibration, 2 = Run)
//        data[0..1] : position   uint16 BIG-endian, 0..65535 -> [P_MIN, P_MAX] rad
//        data[2..3] : velocity   uint16 BIG-endian, 0..65535 -> [V_MIN, V_MAX] rad/s
//        data[4..5] : torque     uint16 BIG-endian, 0..65535 -> [T_MIN, T_MAX] Nm
//        data[6..7] : temperature uint16 BIG-endian, degC * 10
//    A type-2 reply is sent by the motor in response to type 1 (motion
//    control), type 3 (enable) and type 4 (stop) frames, and periodically when
//    active reporting (type 24) is switched on.
//
//  * Type 4 (stop / disable): data all zero (data[0] = 1 additionally clears
//    faults). The motor stays/returns to Reset mode = NOT energised, and it
//    answers with a type-2 feedback frame. We use this as a SAFE way to poll
//    position while you move the joints by hand.
//
//  * Type 0 (get device id): host sends to a motor id; reply has
//        id bits 7..0 = 0xFE, id bits 15..8 = motor CAN id,
//        data[0..7] = 64-bit MCU unique id.  Used for bus discovery/scan.
//
//  * Type 6 (set mechanical zero) is deliberately NOT used: it rewrites the
//    motor's stored zero. This project keeps the zero purely in software.
// =============================================================================
#pragma once
#include <stdint.h>
#include <math.h>

#ifndef RS_PI
#define RS_PI 3.14159265358979323846f
#endif

// ---------------------------------------------------------------- CAN frame
struct CanFrame {
  uint32_t id;        // 29-bit (extended) or 11-bit (standard) identifier
  bool     extended;  // true for 29-bit
  uint8_t  len;       // 0..8
  uint8_t  data[8];
};

// --------------------------------------------------------- communication types
enum : uint8_t {
  RS_TYPE_GET_ID         = 0,
  RS_TYPE_MOTION_CONTROL = 1,
  RS_TYPE_FEEDBACK       = 2,
  RS_TYPE_ENABLE         = 3,
  RS_TYPE_STOP           = 4,
  RS_TYPE_SET_ZERO       = 6,   // NOT used (would overwrite the motor's zero)
  RS_TYPE_SET_CAN_ID     = 7,
  RS_TYPE_PARAM_READ     = 17,
  RS_TYPE_PARAM_WRITE    = 18,
  RS_TYPE_FAULT_FEEDBACK = 21,
  RS_TYPE_ACTIVE_REPORT  = 24,
};

static const uint8_t RS_GET_ID_REPLY_ADDR = 0xFE;  // id bits 7..0 of a type-0 reply

// -------------------------------------------------------------- motor models
enum RsModel : uint8_t { RS00 = 0, RS01, RS02, RS03, RS04, RS_MODEL_COUNT };

// Scaling ranges used to convert the 16-bit feedback fields to SI units.
// Values from the RobStride manuals (MIT-mode / type-1 & type-2 ranges).
// ASSUMPTION: adjust here if your manual/firmware revision differs.
struct RsModelLimits {
  const char* name;
  float p_min, p_max;    // rad
  float v_min, v_max;    // rad/s
  float t_min, t_max;    // Nm
  float kp_max, kd_max;  // only needed for type-1 motion control (not used here)
};

static const RsModelLimits RS_LIMITS[RS_MODEL_COUNT] = {
  //  name     p_min      p_max       v_min  v_max   t_min   t_max   kp_max  kd_max
  { "RS00", -4 * RS_PI, 4 * RS_PI,   -33.f,  33.f,  -14.f,   14.f,   500.f,   5.f },
  { "RS01", -4 * RS_PI, 4 * RS_PI,   -44.f,  44.f,  -17.f,   17.f,   500.f,   5.f },
  { "RS02", -4 * RS_PI, 4 * RS_PI,   -44.f,  44.f,  -17.f,   17.f,   500.f,   5.f },
  { "RS03", -4 * RS_PI, 4 * RS_PI,   -20.f,  20.f,  -60.f,   60.f,  5000.f, 100.f },
  { "RS04", -4 * RS_PI, 4 * RS_PI,   -15.f,  15.f, -120.f,  120.f,  5000.f, 100.f },
};

inline const RsModelLimits& rs_limits(RsModel m) {
  return RS_LIMITS[(m < RS_MODEL_COUNT) ? m : RS00];
}

// ------------------------------------------------------------ id helpers
inline uint32_t rs_make_id(uint8_t type, uint16_t data2, uint8_t dest) {
  return ((uint32_t)(type & 0x1F) << 24) | ((uint32_t)data2 << 8) | dest;
}
inline uint8_t rs_id_type(uint32_t id)        { return (id >> 24) & 0x1F; }
inline uint8_t rs_id_dest(uint32_t id)        { return id & 0xFF; }
inline uint8_t rs_id_src(uint32_t id)         { return (id >> 8) & 0xFF; }  // motor id in replies
inline uint8_t rs_id_fault_bits(uint32_t id)  { return (id >> 16) & 0x3F; }
inline uint8_t rs_id_mode(uint32_t id)        { return (id >> 22) & 0x03; }

inline const char* rs_mode_name(uint8_t mode) {
  switch (mode) {
    case 0:  return "RESET";
    case 1:  return "CALI";
    case 2:  return "RUN";
    default: return "?";
  }
}

// ------------------------------------------------------------ uint <-> float
inline float rs_uint_to_float(uint16_t x, float x_min, float x_max) {
  return (float)x * (x_max - x_min) / 65535.0f + x_min;
}
inline uint16_t rs_float_to_uint(float x, float x_min, float x_max) {
  if (x < x_min) x = x_min;
  if (x > x_max) x = x_max;
  return (uint16_t)((x - x_min) * 65535.0f / (x_max - x_min) + 0.5f);
}

// ------------------------------------------------------------ frame builders
inline void rs_clear(CanFrame& f) {
  f.extended = true;
  f.len = 8;
  for (int i = 0; i < 8; ++i) f.data[i] = 0;
}

// Type 0: ask a motor for its device id (used by the bus scan).
inline void rs_build_get_id(uint8_t host_id, uint8_t motor_id, CanFrame& f) {
  rs_clear(f);
  f.id = rs_make_id(RS_TYPE_GET_ID, host_id, motor_id);
}

// Type 4: stop (motor stays de-energised). Elicits a type-2 feedback reply.
inline void rs_build_stop(uint8_t host_id, uint8_t motor_id, bool clear_fault, CanFrame& f) {
  rs_clear(f);
  f.id = rs_make_id(RS_TYPE_STOP, host_id, motor_id);
  f.data[0] = clear_fault ? 1 : 0;
}

// Type 24: switch periodic type-2 reporting on/off.
// ASSUMPTION: data = 01 02 03 04 05 06 <F_CMD> 00 (F_CMD 1 = on, 0 = off).
inline void rs_build_active_report(uint8_t host_id, uint8_t motor_id, bool enable, CanFrame& f) {
  rs_clear(f);
  f.id = rs_make_id(RS_TYPE_ACTIVE_REPORT, host_id, motor_id);
  for (int i = 0; i < 6; ++i) f.data[i] = (uint8_t)(i + 1);
  f.data[6] = enable ? 1 : 0;
}

// Type 3: enable (energise) the motor. Elicits a type-2 reply.
inline void rs_build_enable(uint8_t host_id, uint8_t motor_id, CanFrame& f) {
  rs_clear(f);
  f.id = rs_make_id(RS_TYPE_ENABLE, host_id, motor_id);
}

// Type 1: motion control ("MIT" mode). The motor computes
//     torque = kp * (pos - actual) + kd * (vel - actual_vel) + t_ff
// ASSUMPTION (RobStride manual):
//     id bits 23..8 = t_ff as uint16 over [T_MIN, T_MAX]; bits 7..0 = motor id
//     data[0..1] pos, [2..3] vel, [4..5] kp (0..KP_MAX), [6..7] kd (0..KD_MAX),
//     all uint16 BIG-endian. Requires run_mode = 0 (operation control mode).
inline void rs_build_motion(uint8_t motor_id, float pos, float vel, float kp, float kd,
                            float t_ff, const RsModelLimits& L, CanFrame& f) {
  rs_clear(f);
  uint16_t t  = rs_float_to_uint(t_ff, L.t_min, L.t_max);
  uint16_t p  = rs_float_to_uint(pos, L.p_min, L.p_max);
  uint16_t v  = rs_float_to_uint(vel, L.v_min, L.v_max);
  uint16_t k1 = rs_float_to_uint(kp, 0.0f, L.kp_max);
  uint16_t k2 = rs_float_to_uint(kd, 0.0f, L.kd_max);
  f.id = rs_make_id(RS_TYPE_MOTION_CONTROL, t, motor_id);
  f.data[0] = p >> 8;  f.data[1] = p & 0xFF;
  f.data[2] = v >> 8;  f.data[3] = v & 0xFF;
  f.data[4] = k1 >> 8; f.data[5] = k1 & 0xFF;
  f.data[6] = k2 >> 8; f.data[7] = k2 & 0xFF;
}

// Type 18: write a parameter in RAM (not saved to flash).
// ASSUMPTION: data[0..1] = index (little-endian), data[2..3] = 0,
//             data[4..7] = value (little-endian; uint8 params use data[4]).
static const uint16_t RS_PARAM_RUN_MODE = 0x7005;  // uint8: 0 = operation control (MIT)
inline void rs_build_param_write_u8(uint8_t host_id, uint8_t motor_id, uint16_t index,
                                    uint8_t value, CanFrame& f) {
  rs_clear(f);
  f.id = rs_make_id(RS_TYPE_PARAM_WRITE, host_id, motor_id);
  f.data[0] = index & 0xFF;
  f.data[1] = index >> 8;
  f.data[4] = value;
}

// ------------------------------------------------------------ feedback parse
struct RsFeedback {
  uint8_t  motor_id;
  uint8_t  host_id;
  uint8_t  mode;        // 0 RESET, 1 CALI, 2 RUN
  uint8_t  fault_bits;  // see header comment
  uint16_t pos_raw;     // raw 16-bit position field
  float    pos;         // rad
  float    vel;         // rad/s
  float    torque;      // Nm
  float    temp_c;      // degC
};

// Returns true if 'f' is a type-2 feedback frame. Fills header fields
// (motor_id etc.) only; call rs_decode_feedback() once you know the model.
inline bool rs_is_feedback(const CanFrame& f) {
  return f.extended && f.len >= 8 && rs_id_type(f.id) == RS_TYPE_FEEDBACK;
}

inline void rs_decode_feedback(const CanFrame& f, const RsModelLimits& L, RsFeedback& out) {
  out.motor_id   = rs_id_src(f.id);
  out.host_id    = rs_id_dest(f.id);
  out.mode       = rs_id_mode(f.id);
  out.fault_bits = rs_id_fault_bits(f.id);
  out.pos_raw    = (uint16_t)((f.data[0] << 8) | f.data[1]);
  uint16_t v     = (uint16_t)((f.data[2] << 8) | f.data[3]);
  uint16_t t     = (uint16_t)((f.data[4] << 8) | f.data[5]);
  uint16_t temp  = (uint16_t)((f.data[6] << 8) | f.data[7]);
  out.pos    = rs_uint_to_float(out.pos_raw, L.p_min, L.p_max);
  out.vel    = rs_uint_to_float(v, L.v_min, L.v_max);
  out.torque = rs_uint_to_float(t, L.t_min, L.t_max);
  out.temp_c = temp / 10.0f;
}

// Type-0 reply? (id bits 7..0 == 0xFE). Motor id is in bits 15..8.
inline bool rs_is_get_id_reply(const CanFrame& f) {
  return f.extended && rs_id_type(f.id) == RS_TYPE_GET_ID && rs_id_dest(f.id) == RS_GET_ID_REPLY_ADDR;
}

// ------------------------------------------------------------ software zero
enum RsZeroWrap : uint8_t {
  ZERO_WRAP_NONE = 0,       // calibrated = raw - offset, no wrapping
  ZERO_WRAP_FEEDBACK_RANGE, // wrap into the feedback span (+-4pi): correct if the
                            // raw value rolls over at the +-4pi limit, no-op otherwise
  ZERO_WRAP_PI,             // wrap into [-pi, pi): only for joints that never
                            // travel more than +-180 deg from zero
};

// Wrap x into [-period/2, +period/2).
inline float rs_wrap(float x, float period) {
  float half = 0.5f * period;
  float y = fmodf(x + half, period);
  if (y < 0) y += period;
  return y - half;
}

inline float rs_zeroed_position(float raw, float zero_offset, RsZeroWrap mode, const RsModelLimits& L) {
  float d = raw - zero_offset;
  switch (mode) {
    case ZERO_WRAP_FEEDBACK_RANGE: return rs_wrap(d, L.p_max - L.p_min);
    case ZERO_WRAP_PI:             return rs_wrap(d, 2.0f * RS_PI);
    default:                       return d;
  }
}
