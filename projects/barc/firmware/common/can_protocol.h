// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * can_protocol.h - the CAN contract between PCB-Central and PCB-Nodo.
 *
 * One file, compiled by both boards (ESP-IDF on the central, the Pico SDK on
 * the node) and by the host tests, so the two ends cannot disagree on an id
 * or a layout. docs/en/firmware/can_protocol.md explains it. Plain C99, no
 * board headers.
 *
 * This is version 1 of the protocol (CAN_PROTOCOL_VERSION). Standard 11-bit
 * ids, 8-byte payloads at most, little endian. A lower id wins arbitration:
 * the central's heartbeat and the angles come first.
 *
 * THE LINK IS THE BOARDS' OWN CONTRACT: BARC never sees it, only the
 * central's answer about it (ExecStatus' CHECK_CAN, CHECK_NODE,
 * STOP_CAN_SILENT). Each board says, in every heartbeat or
 * status, whether it accepts the other: same CAN_PROTOCOL_VERSION, heard in
 * the last CAN_LINK_TIMEOUT_MS. The link is UP when both accept each other;
 * 3 s without hearing the other is a loss on both sides.
 */
#ifndef BARC_CAN_PROTOCOL_H
#define BARC_CAN_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* Version of this protocol; each board accepts only the same one. */
#define CAN_PROTOCOL_VERSION 1u

/* Bus speed [kbps]: 250. The SN65HVD230 transceivers and the MCP2515 allow up
 * to 1 Mbps; each board maps this value to its controller's timing. */
#define CAN_BITRATE_KBPS 250u

/* Silence that loses the link, on both sides. */
#define CAN_LINK_TIMEOUT_MS 3000u

#define CAN_JOINTS 6u        /* joints J1..J6 of the arm */
#define CAN_TOOL_PORTS 10u   /* tool ports T1..T10 */

/* ── Ids ───────────────────────────────────────────────────────────────────
 * central -> node: 0x0xx and 0x2xx ; node -> central: 0x1xx and 0x3xx. */
#define CAN_ID_CENTRAL_HEARTBEAT 0x010u  /* 10 Hz: the link and the arm's state */
#define CAN_ID_ANGLES_A          0x100u  /* encoders J1..J3 */
#define CAN_ID_ANGLES_B          0x101u  /* encoders J4..J6 */
#define CAN_ID_NODE_STATUS       0x110u  /* 10 Hz: the node's side of the link */
#define CAN_ID_CMD_ZERO          0x200u  /* set one encoder's zero */
#define CAN_ID_CMD_TILT_ZERO     0x201u  /* the tilt's reference: now */
#define CAN_ID_TOOL_PORT_A       0x210u  /* one port's mode and limits */
#define CAN_ID_TOOL_PORT_B       0x211u  /* one port's behaviour on stop / loss / safe mode */
#define CAN_ID_TOOL_CONFIG_COMMIT 0x212u /* apply the ports sent, all at once */
#define CAN_ID_TOOL_OUTPUTS      0x220u  /* three outputs' raw values */
#define CAN_ID_TOOL_OUTPUTS_COMMIT 0x221u /* apply them, all at once */
#define CAN_ID_TILT              0x300u  /* 10 Hz */
#define CAN_ID_EVENT             0x310u  /* on change: what the node did or saw */
#define CAN_ID_TOOL_STATUS       0x320u  /* 10 Hz, six frames: the ports */
#define CAN_ID_DIAG              0x330u  /* 1 Hz: timings and counters */

/* ── Central heartbeat (0x010) ─────────────────────────────────────────────
 *   [0..1] protocol version   [2] flags   [3] seq   [4..7] 0 */
#define CAN_HB_ARMED        0x01u  /* every driver ordered on: the node refuses the safe mode */
#define CAN_HB_STOP         0x02u  /* a stop holds: the tool's on_estop applies */
#define CAN_HB_ACCEPT_NODE  0x04u  /* the central accepts the node (its version, heard) */
#define CAN_HB_MOVING       0x08u  /* the arm moves: the node's buttons refuse zeros */

/* The central heartbeat frame. */
typedef struct {
    uint16_t version;
    uint8_t  flags;
    uint8_t  seq;
} can_heartbeat_t;

/* ── Angles (0x100, 0x101) ─────────────────────────────────────────────────
 *   [0] seq   [1] valid bits (A: J1..J3 in b0..b2, B: J4..J6 in b0..b2)
 *   [2..7] three uint16: bits 0..11 the encoder's angle minus its zero, in
 *          4096 counts a turn (wrapped, 0..4095); bit 15 the magnet is out
 *          of range (too weak, too strong or not detected).
 * A and B with the same seq were read in the same pass. The central unwraps
 * J4 and J6 (encoders on the motor) and keeps J4's turn count. */
#define CAN_ANGLE_COUNTS    4096u    /* encoder counts in one turn */
#define CAN_ANGLE_MASK      0x0FFFu  /* the angle's bits of a word */
#define CAN_ANGLE_MAGNET_BAD 0x8000u /* the magnet-out-of-range bit of a word */

/* One angles frame: three joints. */
typedef struct {
    uint8_t  seq;
    uint8_t  valid;              /* bit j: joint (first + j) reads */
    uint16_t angle[3];           /* raw word, as above */
} can_angles_t;

/* ── Node status (0x110) ───────────────────────────────────────────────────
 *   [0..1] protocol version   [2] flags   [3] node version major
 *   [4] minor   [5] patch   [6] encoders reading (b0..b5)   [7] tool situation */
#define CAN_NS_ACCEPT_CENTRAL 0x01u  /* the node accepts the central */
#define CAN_NS_LINK_UP        0x02u  /* both accept each other, as the node sees it */
#define CAN_NS_MPU_OK         0x04u  /* the tilt sensor answers */
#define CAN_NS_ZEROS_SAVED    0x08u  /* every joint has a zero in flash */
#define CAN_NS_TOOL_CONFIG    0x10u  /* a tool configuration is applied */

/* Tool situation: ToolStatus.SITUATION_* of arm_interfaces, the same values. */
#define CAN_TOOL_NORMAL    0u  /* the configured behaviour */
#define CAN_TOOL_ESTOP     1u  /* a stop holds: on_estop applies */
#define CAN_TOOL_CAN_LOSS  2u  /* the link is down: on_can_loss applies */
#define CAN_TOOL_SAFE_MODE 3u  /* the safe mode ran: safe_mode applies */

/* The node status frame. */
typedef struct {
    uint16_t version;
    uint8_t  flags;
    uint8_t  fw_major, fw_minor, fw_patch;
    uint8_t  encoders;
    uint8_t  tool_situation;
} can_node_status_t;

/* ── Commands ──────────────────────────────────────────────────────────────
 * Zero (0x200): [0] joint 1..6   [1] seq. Answered by EVENT ZERO_DONE or
 * ZERO_REFUSED with that seq. Tilt zero (0x201): no payload. */
/* The zero command: which joint, and the sequence its answer repeats. */
typedef struct {
    uint8_t joint;
    uint8_t seq;
} can_cmd_zero_t;

/* ── Tool ports (0x210, 0x211, 0x212) ──────────────────────────────────────
 * T1..T10 = GP6..GP15. Port A: [0] port 0..9  [1] mode  [2..3] frequency Hz
 *   [4..5] raw min  [6..7] raw max
 * Port B: [0] port  [1] actions: on_estop b0..1, on_can_loss b2..3,
 *   safe_mode b4..5 (ACTION_*)  [2..3] estop value  [4..5] can loss value
 *   [6..7] safe value
 * Commit: [0..3] config seq  [4..5] ports present (b0..b9). The node keeps
 * what it received since the last commit and applies it on the commit, as
 * one configuration; a port not present is MODE_OFF. */
#define CAN_MODE_OFF          0u   /* ToolConfig.MODE_*, the same values; port unused */
#define CAN_MODE_DIGITAL_OUT  1u   /* on/off output */
#define CAN_MODE_SERVO        2u   /* pulse width output */
#define CAN_MODE_PWM          3u   /* duty cycle output */
#define CAN_MODE_DIGITAL_IN   4u   /* on/off input */
#define CAN_MODE_PWM_IN       5u   /* duty cycle input */
#define CAN_MODE_FREQUENCY_IN 6u   /* frequency input */

#define CAN_ACTION_HOLD  0u        /* ToolConfig.ACTION_*, the same values; keep the output */
#define CAN_ACTION_VALUE 1u        /* go to the configured value */
#define CAN_ACTION_OFF   2u        /* switch the output off */

/* One tool port's configuration, as the two port frames carry it. */
typedef struct {
    uint8_t  mode;
    uint16_t frequency_hz;
    uint16_t raw_min, raw_max;
    uint8_t  on_estop, on_can_loss, safe_mode;
    uint16_t estop_value, can_loss_value, safe_value;
} can_tool_port_t;

/* ── Tool outputs (0x220, 0x221) ───────────────────────────────────────────
 * Values: [0] seq (low byte of the command's)  [1] first port (0, 3, 6, 9)
 *   [2..7] three uint16 raw values (past T10 ignored)
 * Commit: [0..3] outputs seq  [4..5] mask of the ports that take their value.
 * Applied all at once on the commit, also while a stop holds (the stop
 * stopped the tool with on_estop, it does not lock it: BARC may open the
 * gripper); refused with no configuration or the link down. */

/* ── Tilt (0x300) ──────────────────────────────────────────────────────────
 *   [0..1] roll  [2..3] pitch  (int16, hundredths of a degree, from the
 *   reference taken at boot or by CMD_TILT_ZERO)   [4] temperature, deg C
 *   (int8)   [5] flags: b0 MPU ok, b1 temperature high, b2 critical */
/* The tilt frame. */
typedef struct {
    int16_t roll_cdeg, pitch_cdeg;
    int8_t  temp_c;
    uint8_t flags;
} can_tilt_t;

/* ── Event (0x310) ─────────────────────────────────────────────────────────
 *   [0] code   [1] joint or port (1-based, 0 none)   [2] arg   [3] seq
 * The central turns each into a line of BARC's log (the words are in
 * docs/en/firmware/can_protocol.md). */
#define CAN_EV_ZERO_DONE        1u  /* joint; arg: CAN_ZERO_BY_*; seq: the command's */
#define CAN_EV_ZERO_REFUSED     2u  /* joint; arg: CAN_ZREF_*; seq: the command's */
#define CAN_EV_INVALID_COMBO    3u  /* arg: the buttons held (b0 E1 .. b5 E6) */
#define CAN_EV_SAFE_MODE        4u  /* E1+E6: arg CAN_SAFE_* */
#define CAN_EV_MAGNET_BAD       5u  /* joint */
#define CAN_EV_MAGNET_OK        6u  /* joint */
#define CAN_EV_ENCODER_LOST     7u  /* joint */
#define CAN_EV_ENCODER_BACK     8u  /* joint */
#define CAN_EV_MPU_LOST         9u
#define CAN_EV_MPU_BACK        10u
#define CAN_EV_TEMP            11u  /* arg: 0 normal, 1 high, 2 critical */
#define CAN_EV_LINK_UP         12u  /* the node accepts the central again */
#define CAN_EV_I2C_BUS_FAULT   13u
#define CAN_EV_TOOL_REFUSED    14u  /* port: the first port missing (1-based, 0 none);
                                       arg CAN_TREF_*; seq: low byte of the command's */

#define CAN_SAFE_NONE     0u        /* the tool has no safe mode: nothing changed */
#define CAN_SAFE_DONE     1u        /* the safe mode ran */
#define CAN_SAFE_REFUSED  2u        /* refused: the arm is armed and the link up */

#define CAN_TREF_CONFIG_INCOMPLETE  1u  /* a config commit with a port's frame missing:
                                           nothing applied, the central sends it again */
#define CAN_TREF_OUTPUTS_INCOMPLETE 2u  /* an outputs commit with a value frame missing */
#define CAN_TREF_OUTPUTS_REFUSED    3u  /* outputs with the link down or no
                                           configuration applied */

#define CAN_ZERO_BY_BUTTON  1u  /* the zero was set by the node's button */
#define CAN_ZERO_BY_COMMAND 2u  /* the zero was set by CAN_ID_CMD_ZERO */

/* Why a zero was refused (the arg of CAN_EV_ZERO_REFUSED). The node sends
 * ENCODER, JOINT and NO_LINK for a CMD_ZERO, and NO_LINK and MOVING for its
 * buttons. ARMED is defined and decoded by the central (words in
 * node_words.c) but neither board sends it; it stays for its wire value. */
#define CAN_ZREF_ARMED      1u      /* the arm is armed */
#define CAN_ZREF_ENCODER    2u      /* that encoder does not read */
#define CAN_ZREF_JOINT      3u      /* no such joint */
#define CAN_ZREF_NO_LINK    4u      /* the link is down: nobody would know */
#define CAN_ZREF_MOVING     5u      /* the arm moves (the node's buttons only) */

/* One event frame. */
typedef struct {
    uint8_t code, joint, arg, seq;
} can_event_t;

/* ── Tool status (0x320, six frames) ───────────────────────────────────────
 *   [0] part 0..5   [1] seq of the set (the same in its six parts)
 *   parts 0..2: [2..7] three uint16 raw values, ports 3*part .. 3*part+2
 *   part 3: [2..3] T10's raw value  [4] situation (CAN_TOOL_*)
 *   part 4: [2..5] the outputs seq applied (uint32)
 *   part 5: [2..5] the configuration seq applied (uint32) */
#define CAN_TOOL_STATUS_PARTS 6u  /* frames of one status set */

/* The tool's status, assembled from its six parts. */
typedef struct {
    uint16_t value[CAN_TOOL_PORTS];
    uint8_t  situation;
    uint32_t outputs_seq;
    uint32_t config_seq;
} can_tool_status_t;

/* ── Diagnostics (0x330) ───────────────────────────────────────────────────
 *   [0..1] longest I2C time of the six encoders' reads, microseconds
 *   [2..3] I2C errors (saturating)   [4] CAN TX errors   [5] CAN RX errors
 *   [6..7] uptime, seconds (saturating) */
/* The diagnostics frame. */
typedef struct {
    uint16_t i2c_read_us;
    uint16_t i2c_errors;
    uint8_t  tec, rec;
    uint16_t uptime_s;
} can_diag_t;

/* ── Packing (little endian) ─────────────────────────────────────────────── */

/* Write v at b, little endian. */
static inline void can_put16(uint8_t *b, uint16_t v)
{
    b[0] = (uint8_t)(v & 0xFFu);
    b[1] = (uint8_t)(v >> 8);
}

/* Read a little endian uint16 from b. */
static inline uint16_t can_get16(const uint8_t *b)
{
    return (uint16_t)(b[0] | (b[1] << 8));
}

/* Write v at b, little endian. */
static inline void can_put32(uint8_t *b, uint32_t v)
{
    can_put16(b, (uint16_t)(v & 0xFFFFu));
    can_put16(b + 2, (uint16_t)(v >> 16));
}

/* Read a little endian uint32 from b. */
static inline uint32_t can_get32(const uint8_t *b)
{
    return (uint32_t)can_get16(b) | ((uint32_t)can_get16(b + 2) << 16);
}

/* Each pack returns the payload length; each unpack false on a short frame. */

/* Pack the central heartbeat into d. */
static inline uint8_t can_pack_heartbeat(const can_heartbeat_t *h, uint8_t d[8])
{
    memset(d, 0, 8);
    can_put16(d, h->version);
    d[2] = h->flags;
    d[3] = h->seq;
    return 8;
}

/* Unpack the central heartbeat from a frame of len bytes. */
static inline bool can_unpack_heartbeat(const uint8_t *d, uint8_t len, can_heartbeat_t *h)
{
    if (len < 4) {
        return false;
    }
    h->version = can_get16(d);
    h->flags = d[2];
    h->seq = d[3];
    return true;
}

/* Pack an angles frame (A or B) into d. */
static inline uint8_t can_pack_angles(const can_angles_t *a, uint8_t d[8])
{
    d[0] = a->seq;
    d[1] = a->valid;
    for (int j = 0; j < 3; j++) {
        can_put16(d + 2 + 2 * j, a->angle[j]);
    }
    return 8;
}

/* Unpack an angles frame of len bytes. */
static inline bool can_unpack_angles(const uint8_t *d, uint8_t len, can_angles_t *a)
{
    if (len < 8) {
        return false;
    }
    a->seq = d[0];
    a->valid = d[1];
    for (int j = 0; j < 3; j++) {
        a->angle[j] = can_get16(d + 2 + 2 * j);
    }
    return true;
}

/* Pack the node status into d. */
static inline uint8_t can_pack_node_status(const can_node_status_t *s, uint8_t d[8])
{
    can_put16(d, s->version);
    d[2] = s->flags;
    d[3] = s->fw_major;
    d[4] = s->fw_minor;
    d[5] = s->fw_patch;
    d[6] = s->encoders;
    d[7] = s->tool_situation;
    return 8;
}

/* Unpack the node status from a frame of len bytes. */
static inline bool can_unpack_node_status(const uint8_t *d, uint8_t len, can_node_status_t *s)
{
    if (len < 8) {
        return false;
    }
    s->version = can_get16(d);
    s->flags = d[2];
    s->fw_major = d[3];
    s->fw_minor = d[4];
    s->fw_patch = d[5];
    s->encoders = d[6];
    s->tool_situation = d[7];
    return true;
}

/* Pack a zero command into d. */
static inline uint8_t can_pack_cmd_zero(const can_cmd_zero_t *z, uint8_t d[8])
{
    d[0] = z->joint;
    d[1] = z->seq;
    return 2;
}

/* Unpack a zero command from a frame of len bytes. */
static inline bool can_unpack_cmd_zero(const uint8_t *d, uint8_t len, can_cmd_zero_t *z)
{
    if (len < 2) {
        return false;
    }
    z->joint = d[0];
    z->seq = d[1];
    return true;
}

/* Pack port A (mode and limits) of one tool port into d. */
static inline uint8_t can_pack_tool_port_a(uint8_t port, const can_tool_port_t *p, uint8_t d[8])
{
    d[0] = port;
    d[1] = p->mode;
    can_put16(d + 2, p->frequency_hz);
    can_put16(d + 4, p->raw_min);
    can_put16(d + 6, p->raw_max);
    return 8;
}

/* Pack port B (behaviours and their values) of one tool port into d. */
static inline uint8_t can_pack_tool_port_b(uint8_t port, const can_tool_port_t *p, uint8_t d[8])
{
    d[0] = port;
    d[1] = (uint8_t)((p->on_estop & 3u) | ((p->on_can_loss & 3u) << 2) |
                     ((p->safe_mode & 3u) << 4));
    can_put16(d + 2, p->estop_value);
    can_put16(d + 4, p->can_loss_value);
    can_put16(d + 6, p->safe_value);
    return 8;
}

/* Fill the half a frame carries into `ports` (indexed by port); returns the
 * port, or -1 for a short frame or a port past T10. */
static inline int can_unpack_tool_port_a(const uint8_t *d, uint8_t len, can_tool_port_t *ports)
{
    if (len < 8 || d[0] >= CAN_TOOL_PORTS) {
        return -1;
    }
    can_tool_port_t *p = &ports[d[0]];
    p->mode = d[1];
    p->frequency_hz = can_get16(d + 2);
    p->raw_min = can_get16(d + 4);
    p->raw_max = can_get16(d + 6);
    return d[0];
}

static inline int can_unpack_tool_port_b(const uint8_t *d, uint8_t len, can_tool_port_t *ports)
{
    if (len < 8 || d[0] >= CAN_TOOL_PORTS) {
        return -1;
    }
    can_tool_port_t *p = &ports[d[0]];
    p->on_estop = (uint8_t)(d[1] & 3u);
    p->on_can_loss = (uint8_t)((d[1] >> 2) & 3u);
    p->safe_mode = (uint8_t)((d[1] >> 4) & 3u);
    p->estop_value = can_get16(d + 2);
    p->can_loss_value = can_get16(d + 4);
    p->safe_value = can_get16(d + 6);
    return d[0];
}

/* Pack a commit frame: a sequence and a port mask. */
static inline uint8_t can_pack_seq_mask(uint32_t seq, uint16_t mask, uint8_t d[8])
{
    memset(d, 0, 8);
    can_put32(d, seq);
    can_put16(d + 4, mask);
    return 6;
}

/* Unpack a commit frame of len bytes. */
static inline bool can_unpack_seq_mask(const uint8_t *d, uint8_t len, uint32_t *seq, uint16_t *mask)
{
    if (len < 6) {
        return false;
    }
    *seq = can_get32(d);
    *mask = can_get16(d + 4);
    return true;
}

/* Pack the three output values starting at port `first` into d. */
static inline uint8_t can_pack_tool_outputs(uint8_t seq, uint8_t first,
                                            const uint16_t *values, uint8_t d[8])
{
    memset(d, 0, 8);
    d[0] = seq;
    d[1] = first;
    for (unsigned k = 0; k < 3 && first + k < CAN_TOOL_PORTS; k++) {
        can_put16(d + 2 + 2 * k, values[first + k]);
    }
    return 8;
}

/* Copy a frame's values into `values` (indexed by port); false if short or
 * misplaced. */
static inline bool can_unpack_tool_outputs(const uint8_t *d, uint8_t len, uint8_t *seq,
                                           uint16_t *values)
{
    if (len < 8 || d[1] >= CAN_TOOL_PORTS || d[1] % 3u != 0) {
        return false;
    }
    *seq = d[0];
    for (unsigned k = 0; k < 3 && d[1] + k < CAN_TOOL_PORTS; k++) {
        values[d[1] + k] = can_get16(d + 2 + 2 * k);
    }
    return true;
}

/* Pack one part (0..5) of the tool status into d. */
static inline uint8_t can_pack_tool_status(unsigned part, uint8_t seq,
                                           const can_tool_status_t *s, uint8_t d[8])
{
    memset(d, 0, 8);
    d[0] = (uint8_t)part;
    d[1] = seq;
    if (part < 3) {
        for (unsigned k = 0; k < 3; k++) {
            can_put16(d + 2 + 2 * k, s->value[3 * part + k]);
        }
    } else if (part == 3) {
        can_put16(d + 2, s->value[9]);
        d[4] = s->situation;
    } else if (part == 4) {
        can_put32(d + 2, s->outputs_seq);
    } else {
        can_put32(d + 2, s->config_seq);
    }
    return 8;
}

/* Fill what the part carries into `s`; returns the part, or -1. */
static inline int can_unpack_tool_status(const uint8_t *d, uint8_t len, uint8_t *seq,
                                         can_tool_status_t *s)
{
    if (len < 8 || d[0] >= CAN_TOOL_STATUS_PARTS) {
        return -1;
    }
    *seq = d[1];
    const unsigned part = d[0];
    if (part < 3) {
        for (unsigned k = 0; k < 3; k++) {
            s->value[3 * part + k] = can_get16(d + 2 + 2 * k);
        }
    } else if (part == 3) {
        s->value[9] = can_get16(d + 2);
        s->situation = d[4];
    } else if (part == 4) {
        s->outputs_seq = can_get32(d + 2);
    } else {
        s->config_seq = can_get32(d + 2);
    }
    return (int)part;
}

/* Pack the tilt frame into d. */
static inline uint8_t can_pack_tilt(const can_tilt_t *t, uint8_t d[8])
{
    memset(d, 0, 8);
    can_put16(d, (uint16_t)t->roll_cdeg);
    can_put16(d + 2, (uint16_t)t->pitch_cdeg);
    d[4] = (uint8_t)t->temp_c;
    d[5] = t->flags;
    return 6;
}

/* Unpack the tilt frame of len bytes. */
static inline bool can_unpack_tilt(const uint8_t *d, uint8_t len, can_tilt_t *t)
{
    if (len < 6) {
        return false;
    }
    t->roll_cdeg = (int16_t)can_get16(d);
    t->pitch_cdeg = (int16_t)can_get16(d + 2);
    t->temp_c = (int8_t)d[4];
    t->flags = d[5];
    return true;
}

/* Pack an event into d. */
static inline uint8_t can_pack_event(const can_event_t *e, uint8_t d[8])
{
    d[0] = e->code;
    d[1] = e->joint;
    d[2] = e->arg;
    d[3] = e->seq;
    return 4;
}

/* Unpack an event of len bytes. */
static inline bool can_unpack_event(const uint8_t *d, uint8_t len, can_event_t *e)
{
    if (len < 4) {
        return false;
    }
    e->code = d[0];
    e->joint = d[1];
    e->arg = d[2];
    e->seq = d[3];
    return true;
}

/* Pack the diagnostics frame into d. */
static inline uint8_t can_pack_diag(const can_diag_t *g, uint8_t d[8])
{
    can_put16(d, g->i2c_read_us);
    can_put16(d + 2, g->i2c_errors);
    d[4] = g->tec;
    d[5] = g->rec;
    can_put16(d + 6, g->uptime_s);
    return 8;
}

/* Unpack the diagnostics frame of len bytes. */
static inline bool can_unpack_diag(const uint8_t *d, uint8_t len, can_diag_t *g)
{
    if (len < 8) {
        return false;
    }
    g->i2c_read_us = can_get16(d);
    g->i2c_errors = can_get16(d + 2);
    g->tec = d[4];
    g->rec = d[5];
    g->uptime_s = can_get16(d + 6);
    return true;
}

#endif /* BARC_CAN_PROTOCOL_H */
