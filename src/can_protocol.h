#pragma once
//this file contains specs for exactly how messages will be sent between the drive (client) and the controller (host). The main commands will be position commands, but also home, reset, stop, etc.
/* =========================================================================
 *  can_protocol.h  —  Actuator CAN protocol, shared definitions
 *
 *  ONE COPY of this file serves both sides of the bus:
 *      host   : ESP32 controller
 *      driver : STM32G431 actuator node
 *
 *  Keep it in a single location (submodule / symlink) and include it from
 *  both PlatformIO projects. Two divergent copies is the #1 source of
 *  silent scaling bugs on a link like this.
 *
 *  Bus: classic CAN 2.0B, 11-bit standard IDs, 1 Mbit/s.
 *  (No CAN-FD: the ESP32's TWAI peripheral is classic-only, so the G431's
 *  FDCAN must be initialised with FDCAN_FRAME_CLASSIC and BRS disabled.)
 *
 *  Plain C, no dependencies beyond <stdint.h>. Safe to include from C++.
 * ========================================================================= */

#ifndef CAN_PROTOCOL_H
#define CAN_PROTOCOL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Bump on any incompatible change to IDs, scaling or payload layout. */
#define CANP_PROTOCOL_VERSION   1


/* =========================================================================
 *  1. IDENTIFIER LAYOUT
 *
 *      bits [10:5]   command   (6 bits, 0x00..0x3F)
 *      bits  [4:0]   node      (5 bits, 0 = broadcast, 1..31 = actuators)
 *
 *  Command-major on purpose. CAN arbitrates bitwise from the MSB down with
 *  dominant (0) winning, so the command field is compared before any node
 *  bit is reached: message urgency orders the bus, and the node ID only
 *  breaks ties between nodes sending the same command simultaneously.
 *  A fault from node 31 (0x01F) still beats a setpoint to node 1 (0x181).
 *
 *  6 + 5 fills the 11-bit space exactly: 0x3F,0x1F -> 0x7FF.
 * ========================================================================= */

#define CANP_CMD_BITS           6
#define CANP_NODE_BITS          5

#define CANP_CMD_MASK           0x3Fu
#define CANP_NODE_MASK          0x1Fu

#define CANP_NODE_BROADCAST     0u
#define CANP_NODE_MIN           1u
#define CANP_NODE_MAX           31u

#define CANP_MAKE_ID(cmd, node) \
    ((uint16_t)((((uint16_t)(cmd) & CANP_CMD_MASK) << CANP_NODE_BITS) | \
                 ((uint16_t)(node) & CANP_NODE_MASK)))

#define CANP_GET_CMD(id)        ((uint8_t)(((id) >> CANP_NODE_BITS) & CANP_CMD_MASK))
#define CANP_GET_NODE(id)       ((uint8_t)((id) & CANP_NODE_MASK))


/* =========================================================================
 *  2. COMMAND SET
 *
 *  Every command value has exactly ONE legal transmitter. CAN frames carry
 *  no source address, so a value must never be reused in both directions --
 *  the receiver would have no way to tell who sent it.
 *
 *  Numbering is priority-ordered (lower value = wins arbitration). Gaps are
 *  deliberate: they let you insert future messages at the correct priority
 *  without renumbering the ones already deployed.
 * ========================================================================= */

/* ---- driver -> host, highest priority ---------------------------------- */
#define CANP_CMD_FAULT          0x00u   /* async fault report, on entry     */

/* ---- host -> driver, safety ------------------------------------------- */
#define CANP_CMD_ESTOP          0x01u   /* broadcast, gates off immediately */
#define CANP_CMD_STOP           0x02u   /* controlled decel, stay enabled   */
#define CANP_CMD_DISABLE        0x04u   /* gates off, coast                 */

/* ---- host -> driver, state control ------------------------------------ */
#define CANP_CMD_ENABLE         0x06u   /* close the loop, hold position    */
#define CANP_CMD_CLEAR_FAULT    0x07u   /* latched faults -> IDLE           */

/* ---- host -> driver, referencing -------------------------------------- */
#define CANP_CMD_ZERO           0x0Au   /* declare current pos = value      */
#define CANP_CMD_HOME           0x0Bu   /* run homing routine               */

/* ---- host -> driver, motion ------------------------------------------- */
#define CANP_CMD_SET_POSITION   0x0Eu   /* target position + vel limit      */

/* ---- driver -> host, responses and telemetry -------------------------- */
#define CANP_CMD_ACK            0x12u   /* immediate command acknowledgement*/
#define CANP_CMD_STATE          0x18u   /* cyclic state, driver-timed       */

/* Payload lengths, indexed by command. Validate rxHeader.DataLength against
 * this before unpacking -- a short frame that you memcpy from is a bug that
 * only shows up under bus errors. */
#define CANP_DLC_FAULT          5u
#define CANP_DLC_ESTOP          0u      /* broadcast, deliberately un-acked */
#define CANP_DLC_STOP           1u
#define CANP_DLC_DISABLE        1u
#define CANP_DLC_ENABLE         1u
#define CANP_DLC_CLEAR_FAULT    1u
#define CANP_DLC_ZERO           5u
#define CANP_DLC_HOME           2u
#define CANP_DLC_SET_POSITION   7u
#define CANP_DLC_ACK            3u
#define CANP_DLC_STATE          8u


/* =========================================================================
 *  3. FIXED-POINT SCALING
 *
 *  Fixed point, not floats. Denser on an 8-byte payload, no FPU or byte
 *  order ambiguity between the Xtensa and Cortex-M4 toolchains, and it
 *  reads cleanly in a candump trace.
 *
 *  All values are OUTPUT-side (post-reduction), little-endian.
 * ========================================================================= */

/* Position: centi-degrees, 0.01 deg/LSB.
 *   command state (int32) : +-21474836.47 deg  -- effectively unbounded
 *   cyclic state (int24)  : +-83886.07 deg     -- about +-233 output revs
 * If a joint of yours can exceed +-233 revolutions without a re-zero, widen
 * CANP_STATE to int32 and drop the fault byte into a separate message. */
#define CANP_POS_SCALE          100.0f
#define CANP_POS_MIN_I24        (-8388608)
#define CANP_POS_MAX_I24        ( 8388607)

/* Velocity: deci-degrees/second, 0.1 deg/s/LSB.
 *   int16 -> +-3276.7 deg/s == +-546 rpm at the output. */
#define CANP_VEL_SCALE          10.0f
#define CANP_VEL_MIN_I16        (-32768)
#define CANP_VEL_MAX_I16        ( 32767)

/* Velocity limit in a move command: same scale, unsigned. 0 = use the
 * driver's compiled-in default rather than "move at zero speed". */
#define CANP_VLIM_DEFAULT       0u


/* =========================================================================
 *  4. DRIVER STATE AND FAULT REPORTING
 * ========================================================================= */

/* Low nibble of the status byte. */
typedef enum {
    CANP_STATE_IDLE        = 0u,   /* powered, gates off                    */
    CANP_STATE_ENABLED     = 1u,   /* closed loop, holding                  */
    CANP_STATE_MOVING      = 2u,   /* executing a profiled move             */
    CANP_STATE_HOMING      = 3u,   /* running the homing routine            */
    CANP_STATE_STOPPING    = 4u,   /* controlled decel in progress          */
    CANP_STATE_FAULT       = 5u    /* latched, gates off until CLEAR_FAULT  */
} canp_state_t;

/* High nibble of the status byte, as flags. */
#define CANP_FLAG_HOMED         0x10u  /* reference established             */
#define CANP_FLAG_ZEROED        0x20u  /* origin has been set               */
#define CANP_FLAG_AT_TARGET     0x40u  /* within position tolerance         */
#define CANP_FLAG_SATURATED     0x80u  /* output at current/voltage limit   */

#define CANP_STATUS_MAKE(st, fl) ((uint8_t)(((st) & 0x0Fu) | ((fl) & 0xF0u)))
#define CANP_STATUS_STATE(s)     ((canp_state_t)((s) & 0x0Fu))
#define CANP_STATUS_FLAGS(s)     ((uint8_t)((s) & 0xF0u))

/* Fault bitfield -- latched, cleared only by CANP_CMD_CLEAR_FAULT.
 * Multiple bits may be set; report all of them, not just the first. */
#define CANP_FAULT_NONE         0x00u
#define CANP_FAULT_OVERCURRENT  0x01u  /* DRV8316 OCP                       */
#define CANP_FAULT_OVERVOLTAGE  0x02u
#define CANP_FAULT_UNDERVOLTAGE 0x04u
#define CANP_FAULT_OVERTEMP     0x08u
#define CANP_FAULT_ENCODER      0x10u  /* MT6816/MT6835 CRC or no response  */
#define CANP_FAULT_COMMS        0x20u  /* CAN bus-off / link lost           */
#define CANP_FAULT_NOT_HOMED    0x40u  /* motion requested with no reference*/
#define CANP_FAULT_DRIVER       0x80u  /* gate driver nFAULT asserted       */


/* =========================================================================
 *  5. ACKNOWLEDGEMENT
 *
 *  CAN's own ACK slot is NOT a delivery receipt. It is driven by every node
 *  that receives valid bits, at the data-link layer, before acceptance
 *  filtering runs -- it means "the wire works", not "node 3 acted on this".
 *  Application-level confirmation therefore has to be explicit.
 *
 *  Two mechanisms, use either or both:
 *
 *    a) CANP_CMD_ACK -- sent by the driver immediately on receiving any
 *       host command carrying a sequence byte. Fast, and carries a reason
 *       code when a command is refused.
 *
 *    b) The seq echo in the cyclic state frame -- the driver reports the
 *       last sequence number it ACTED ON. Costs nothing (the frame is
 *       already being sent) and is a continuous assertion that the driver
 *       is still working from the setpoint you think it is. This is the
 *       one that catches a wedged main loop: a hung G431 still ACKs at the
 *       link layer, but its echo stops advancing.
 *
 *  Host: increment seq per command (wraps 0..255), retry if the ACK or the
 *  echo does not appear within a couple of state periods. Driver: treat a
 *  repeated seq as a duplicate and re-ACK without re-executing, so a retry
 *  of "zero" can't shift your origin twice.
 * ========================================================================= */

typedef enum {
    CANP_ACK_OK            = 0u,   /* accepted, executing                   */
    CANP_ACK_DUPLICATE     = 1u,   /* seq already seen, no action taken     */
    CANP_ACK_BAD_STATE     = 2u,   /* illegal in the current state          */
    CANP_ACK_FAULTED       = 3u,   /* refused, clear the fault first        */
    CANP_ACK_OUT_OF_RANGE  = 4u,   /* argument outside configured limits    */
    CANP_ACK_NOT_HOMED     = 5u,   /* motion refused, no reference          */
    CANP_ACK_BAD_LENGTH    = 6u,   /* DLC did not match the command         */
    CANP_ACK_UNKNOWN_CMD   = 7u
} canp_ack_result_t;


/* =========================================================================
 *  6. PAYLOAD LAYOUTS
 *
 *  Explicit byte packing, not packed structs. Struct layout across two
 *  different compilers and architectures depends on padding rules you do
 *  not control; a byte-at-a-time pack is the same on both ends by
 *  construction and costs nothing at -O2.
 *
 *  All multi-byte fields little-endian.
 *
 *  SET_POSITION (host -> driver, 7 bytes)
 *      [0]     seq
 *      [1..4]  target position   int32   centi-deg
 *      [5..6]  velocity limit    uint16  deci-deg/s  (0 = driver default)
 *
 *  ZERO (host -> driver, 5 bytes)
 *      [0]     seq
 *      [1..4]  new value for the current position, int32 centi-deg
 *              (pass 0 for a plain "call this spot zero")
 *
 *  HOME (host -> driver, 2 bytes)
 *      [0]     seq
 *      [1]     direction: 0 = negative, 1 = positive
 *
 *  ENABLE / DISABLE / STOP / CLEAR_FAULT (host -> driver, 1 byte)
 *      [0]     seq
 *
 *  ESTOP (host -> broadcast, 0 bytes)
 *      No seq, no ack, no argument. A zero-length frame is legal CAN and
 *      occupies roughly half the bus time of a full one. Nothing to
 *      acknowledge: it is unconditional and every node obeys it.
 *
 *  ACK (driver -> host, 3 bytes)
 *      [0]     seq being acknowledged
 *      [1]     command being acknowledged
 *      [2]     canp_ack_result_t
 *
 *  STATE (driver -> host, 8 bytes, cyclic)
 *      [0..2]  position   int24   centi-deg
 *      [3..4]  velocity   int16   deci-deg/s
 *      [5]     status     (state nibble | flag nibble)
 *      [6]     faults     bitfield
 *      [7]     last acted-on seq
 *
 *  FAULT (driver -> host, 5 bytes, sent once on fault entry)
 *      [0]     fault bitfield (same bits as the state frame)
 *      [1]     status at the moment of the fault
 *      [2]     detail code, fault-specific
 *      [3..4]  detail value, int16, fault-specific
 *              (e.g. measured current for OVERCURRENT, temperature for
 *               OVERTEMP -- units are yours to define per code)
 * ========================================================================= */


/* =========================================================================
 *  7. HELPERS
 * ========================================================================= */

static inline int32_t canp_clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline void canp_put_u16(uint8_t *d, uint16_t v)
{
    d[0] = (uint8_t)(v);
    d[1] = (uint8_t)(v >> 8);
}

static inline uint16_t canp_get_u16(const uint8_t *d)
{
    return (uint16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8));
}

static inline void canp_put_i16(uint8_t *d, int16_t v)
{
    canp_put_u16(d, (uint16_t)v);
}

static inline int16_t canp_get_i16(const uint8_t *d)
{
    return (int16_t)canp_get_u16(d);
}

static inline void canp_put_i32(uint8_t *d, int32_t v)
{
    d[0] = (uint8_t)(v);
    d[1] = (uint8_t)(v >> 8);
    d[2] = (uint8_t)(v >> 16);
    d[3] = (uint8_t)(v >> 24);
}

static inline int32_t canp_get_i32(const uint8_t *d)
{
    return (int32_t)((uint32_t)d[0]
                  | ((uint32_t)d[1] << 8)
                  | ((uint32_t)d[2] << 16)
                  | ((uint32_t)d[3] << 24));
}

/* 24-bit signed, little-endian, with explicit sign extension on the way
 * out. Do not be tempted to memcpy three bytes into an int32_t. */
static inline void canp_put_i24(uint8_t *d, int32_t v)
{
    v = canp_clamp_i32(v, CANP_POS_MIN_I24, CANP_POS_MAX_I24);
    d[0] = (uint8_t)(v);
    d[1] = (uint8_t)(v >> 8);
    d[2] = (uint8_t)(v >> 16);
}

static inline int32_t canp_get_i24(const uint8_t *d)
{
    int32_t v = (int32_t)((uint32_t)d[0]
                       | ((uint32_t)d[1] << 8)
                       | ((uint32_t)d[2] << 16));
    if (v & 0x00800000) {
        v |= (int32_t)0xFF000000;
    }
    return v;
}

/* Saturating float <-> fixed conversions.
 *
 * Saturating rather than wrapping is a safety property, not tidiness: an
 * unclamped position that overflows int24 wraps to the opposite sign, and
 * a position loop handed a sign-flipped setpoint will drive the joint hard
 * into whatever is behind it. */
static inline int32_t canp_pos_to_fixed(float deg)
{
    float s = deg * CANP_POS_SCALE;
    if (s >  2147483000.0f) return  2147483000;
    if (s < -2147483000.0f) return -2147483000;
    return (int32_t)s;
}

static inline float canp_pos_to_deg(int32_t fixed)
{
    return (float)fixed / CANP_POS_SCALE;
}

static inline int16_t canp_vel_to_fixed(float deg_per_s)
{
    float s = deg_per_s * CANP_VEL_SCALE;
    if (s > (float)CANP_VEL_MAX_I16) return (int16_t)CANP_VEL_MAX_I16;
    if (s < (float)CANP_VEL_MIN_I16) return (int16_t)CANP_VEL_MIN_I16;
    return (int16_t)s;
}

static inline float canp_vel_to_deg_s(int16_t fixed)
{
    return (float)fixed / CANP_VEL_SCALE;
}

/* Sequence numbers wrap at 255. Compare with this rather than `!=` so a
 * wrap doesn't read as an unacknowledged command. */
static inline uint8_t canp_seq_next(uint8_t seq)
{
    return (uint8_t)(seq + 1u);
}


/* =========================================================================
 *  8. FRAME BUILDERS  (host side)
 *  Each returns the DLC to transmit and fills `data`.
 * ========================================================================= */

static inline uint8_t canp_build_set_position(uint8_t *data, uint8_t seq,
                                              float target_deg,
                                              float vel_limit_deg_s)
{
    int32_t  pos  = canp_pos_to_fixed(target_deg);
    int32_t  vraw = (int32_t)(vel_limit_deg_s * CANP_VEL_SCALE);
    uint16_t vlim = (uint16_t)canp_clamp_i32(vraw, 0, 65535);

    data[0] = seq;
    canp_put_i32(&data[1], pos);
    canp_put_u16(&data[5], vlim);
    return CANP_DLC_SET_POSITION;
}

static inline uint8_t canp_build_zero(uint8_t *data, uint8_t seq,
                                      float new_value_deg)
{
    data[0] = seq;
    canp_put_i32(&data[1], canp_pos_to_fixed(new_value_deg));
    return CANP_DLC_ZERO;
}

static inline uint8_t canp_build_home(uint8_t *data, uint8_t seq,
                                      uint8_t positive_direction)
{
    data[0] = seq;
    data[1] = positive_direction ? 1u : 0u;
    return CANP_DLC_HOME;
}

static inline uint8_t canp_build_simple(uint8_t *data, uint8_t seq)
{
    data[0] = seq;
    return 1u;   /* STOP / DISABLE / ENABLE / CLEAR_FAULT */
}


/* =========================================================================
 *  9. FRAME BUILDERS AND PARSERS  (driver side)
 * ========================================================================= */

typedef struct {
    float        position_deg;
    float        velocity_deg_s;
    canp_state_t state;
    uint8_t      flags;
    uint8_t      faults;
    uint8_t      last_seq;
} canp_state_frame_t;

static inline uint8_t canp_build_state(uint8_t *data,
                                       float position_deg,
                                       float velocity_deg_s,
                                       canp_state_t state,
                                       uint8_t flags,
                                       uint8_t faults,
                                       uint8_t last_seq)
{
    canp_put_i24(&data[0], canp_pos_to_fixed(position_deg));
    canp_put_i16(&data[3], canp_vel_to_fixed(velocity_deg_s));
    data[5] = CANP_STATUS_MAKE((uint8_t)state, flags);
    data[6] = faults;
    data[7] = last_seq;
    return CANP_DLC_STATE;
}

static inline void canp_parse_state(const uint8_t *data,
                                    canp_state_frame_t *out)
{
    out->position_deg   = canp_pos_to_deg(canp_get_i24(&data[0]));
    out->velocity_deg_s = canp_vel_to_deg_s(canp_get_i16(&data[3]));
    out->state          = CANP_STATUS_STATE(data[5]);
    out->flags          = CANP_STATUS_FLAGS(data[5]);
    out->faults         = data[6];
    out->last_seq       = data[7];
}

static inline uint8_t canp_build_ack(uint8_t *data, uint8_t seq,
                                     uint8_t cmd, canp_ack_result_t result)
{
    data[0] = seq;
    data[1] = cmd;
    data[2] = (uint8_t)result;
    return CANP_DLC_ACK;
}

static inline uint8_t canp_build_fault(uint8_t *data, uint8_t faults,
                                       uint8_t status, uint8_t detail_code,
                                       int16_t detail_value)
{
    data[0] = faults;
    data[1] = status;
    data[2] = detail_code;
    canp_put_i16(&data[3], detail_value);
    return CANP_DLC_FAULT;
}


/* =========================================================================
 *  10. COMPILE-TIME CHECKS
 * ========================================================================= */

#if defined(__cplusplus) && __cplusplus >= 201103L
  #define CANP_STATIC_ASSERT(c, m) static_assert(c, m)
#elif defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
  #define CANP_STATIC_ASSERT(c, m) _Static_assert(c, m)
#else
  #define CANP_STATIC_ASSERT(c, m) \
      typedef char canp_sa_##__LINE__[(c) ? 1 : -1]
#endif

CANP_STATIC_ASSERT(CANP_CMD_BITS + CANP_NODE_BITS == 11,
                   "ID fields must fill exactly 11 bits");
CANP_STATIC_ASSERT(CANP_MAKE_ID(CANP_CMD_MASK, CANP_NODE_MASK) == 0x7FF,
                   "maximum command/node must map to the largest standard ID");
CANP_STATIC_ASSERT(CANP_CMD_FAULT < CANP_CMD_STATE,
                   "faults must outrank cyclic state in arbitration");
CANP_STATIC_ASSERT(CANP_DLC_STATE <= 8,
                   "classic CAN payloads are limited to 8 bytes");

#ifdef __cplusplus
}
#endif

#endif /* CAN_PROTOCOL_H */