// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * node_main.cpp - the joint board's firmware: the loop (RP2040-Plus).
 *
 * WHAT IT IS
 *   The firmware of the PCB-Nodo, the board mounted on the arm that reads
 *   the six joints. It owns six AS5600 encoders (behind a TCA9548A I2C
 *   multiplexer), an MPU6050 tilt sensor, six buttons (E1..E6), ten tool
 *   ports and an MCP2515 CAN controller. This file is its main program: it
 *   runs one fixed-rate pass and wires the pure rule modules to the hardware.
 *
 * WHY IT EXISTS
 *   The central board needs the joint angles, the tilt and the tool state
 *   over CAN, and needs a place to order zeros and tool outputs. This node
 *   is that place: it measures, applies what the central orders, and keeps
 *   its own safe behaviour when the central goes silent.
 *
 * WHAT IT READS
 *   - Sensors: the six encoders (angle, magnet status), the MPU6050 (tilt,
 *     temperature), the six buttons, the tool's input pins.
 *   - CAN frames received: CENTRAL_HEARTBEAT, CMD_ZERO, CMD_TILT_ZERO,
 *     TOOL_PORT_A/B, TOOL_CONFIG_COMMIT, TOOL_OUTPUTS, TOOL_OUTPUTS_COMMIT.
 *
 * WHAT IT SENDS
 *   ANGLES_A/B, NODE_STATUS, TILT, TOOL_STATUS, DIAG and EVENT frames. Their
 *   rates come from node_config.h. Ids and layouts are in common/can_protocol.h
 *   and docs/en/firmware/can_protocol.md and are not restated here.
 *
 * THE PASS (NODE_LOOP_HZ times a second; main() marks each step)
 *   1. Sensors: read_encoders (timed, it feeds DIAG's i2c_read_us), one
 *      encoder's read_magnet, update_mpu, and check_i2c now and then.
 *   2. Frames from the central: receive_frames feeds node_link, the zeros
 *      and node_tool.
 *   3. The link: node_link_step (down puts the tool in its CAN-loss state,
 *      up sends EVENT LINK_UP); node_tool_stop follows the central's heartbeat.
 *   4. Buttons: handle_buttons turns node_buttons actions into zeros, safe
 *      mode and events.
 *   5. The tool: its pins are driven (node_hw) when node_tool changed, and
 *      its inputs are read.
 *   6. Frames to the central: send_angles every pass, one slot of the slow
 *      frames, DIAG and the console line; then check_can_health.
 *   7. Wait for the next pass, draining the CAN receive buffer meanwhile.
 *
 * WHAT IT DOES NOT DO
 *   - It never talks to BARC directly; the central is its only peer.
 *   - A zero ordered over CAN has no armed check: the central and BARC own
 *     that rule. Only the node's own buttons apply local rules.
 *   - The console is output only, in English, for debugging. Nothing parses
 *     it and it reads no input.
 *
 * WHY ONE FILE
 *   It has one responsibility, the pass. Its blocks share the file-static
 *   state (encoders, zeros, supervision flags), so splitting it would turn
 *   that state into globals shared through a header. The rules already live
 *   in the host-tested pure modules (node_buttons, node_link, node_tool,
 *   node_led) and the hardware in node_hw, node_i2c, node_flash and node_can.
 *   The file is kept whole above 600 lines for that reason.
 *
 * Full description: docs/en/firmware/node.md.
 */
#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"

#include "can_protocol.h"
extern "C" {
#include "node_buttons.h"
#include "node_led.h"
#include "node_link.h"
#include "node_tool.h"
}
#include "node_can.h"
#include "node_config.h"
#include "node_flash.h"
#include "node_hw.h"
#include "node_i2c.h"

#if !defined(BARC_NODE_VERSION) || !defined(BARC_NODE_VERSION_MAJOR) || \
    !defined(BARC_NODE_VERSION_MINOR) || !defined(BARC_NODE_VERSION_PATCH)
#error "CMake passes the node's version (version.txt)"
#endif

/* ── State ─────────────────────────────────────────────────────────────── */

typedef struct {
    bool     ok;            /* read in this pass */
    uint16_t raw;           /* the last raw angle read */
    bool     magnet_bad;    /* the last status read: !MD, ML or MH */
    bool     alert;         /* MAGNET_BAD said, not yet MAGNET_OK */
    uint8_t  bad, good;     /* status reads in a row */
    uint8_t  agc;           /* AS5600 automatic gain control of the last status read */
    uint16_t magnitude;     /* AS5600 magnet magnitude of the last status read */
} enc_t;

static enc_t    enc[6];
static uint16_t zero_raw[6];   /* raw counts of each joint's zero (0 = none: the raw angle) */
static uint8_t  zero_has;      /* bit j: joint j+1 has a zero (in RAM) */
static uint8_t  zero_saved;    /* bit j: and it is in flash, read back */

static uint32_t pass;
static uint32_t i2c_us_last, i2c_us_max;   /* the six reads; the max since the last DIAG */
static bool     i2c_fault;
static bool     mpu_lost;                  /* lost, or not found at boot: its return is said */
static uint8_t  tool_seq;                  /* TOOL_STATUS's seq, one per set of six */
static uint32_t tool_applied;              /* node_tool_changes() as last driven */
static bool     can_was_ok;                /* the CAN controller answered at the last check */

/* ── Clock and CAN send wait ───────────────────────────────────────────── */

/* Milliseconds since boot [ms]. Used for every timeout and period. */
static uint32_t now_ms(void)
{
    return to_ms_since_boot(get_absolute_time());
}

/* How long a CAN send may wait for a free transmit buffer [us]: short while
 * the link is up, longer while it is down. */
static uint32_t tx_wait(void)
{
    return node_link_up() ? NODE_CAN_TX_WAIT_US : NODE_CAN_TX_WAIT_DOWN_US;
}

/* ── Events ────────────────────────────────────────────────────────────── */

/* Send one EVENT frame (code, joint 1..6 or 0, argument, sequence). */
static void send_event(uint8_t code, uint8_t joint, uint8_t arg, uint8_t seq)
{
    const can_event_t e = {code, joint, arg, seq};
    uint8_t d[8];
    const uint8_t n = can_pack_event(&e, d);
    node_can_send(CAN_ID_EVENT, d, n, tx_wait());
}

/* The console words for a zero-refusal reason (CAN_ZREF_*). */
static const char *zref_text(uint8_t reason)
{
    switch (reason) {
    case CAN_ZREF_ARMED:   return "the arm is armed";
    case CAN_ZREF_ENCODER: return "the encoder does not answer";
    case CAN_ZREF_JOINT:   return "no such joint";
    case CAN_ZREF_NO_LINK: return "no link with the central";
    case CAN_ZREF_MOVING:  return "the arm is moving";
    default:               return "?";
    }
}

/* ── Zeros ─────────────────────────────────────────────────────────────── */

/* Say a zero was refused: one console line and one EVENT ZERO_REFUSED. */
static void zero_refused(uint8_t joint, uint8_t reason, uint8_t seq)
{
    printf("zero J%u refused: %s\n", joint, zref_text(reason));
    send_event(CAN_EV_ZERO_REFUSED, joint, reason, seq);
}

/* Set joint (1..6)'s zero at its angle now and keep it in flash. */
static void zero_set(uint8_t joint, uint8_t by, uint8_t seq)
{
    const unsigned j = joint - 1u;
    uint16_t raw;
    if (!node_as5600_raw(j, &raw)) {
        zero_refused(joint, CAN_ZREF_ENCODER, seq);
        return;
    }
    zero_raw[j] = raw;
    zero_has |= (uint8_t)(1u << j);
    if (node_flash_save(zero_raw, zero_has)) {
        zero_saved = zero_has;
    } else {
        printf("ERROR: the flash did not keep the zeros (they hold only until a reset)\n");
    }
    printf("zero J%u = %u (%s)\n", joint, raw, by == CAN_ZERO_BY_BUTTON ? "button" : "command");
    send_event(CAN_EV_ZERO_DONE, joint, by, seq);
}

/* Handle a CMD_ZERO frame: set the joint's zero when the joint exists and
 * the link is up, otherwise refuse. Called from receive_frames. */
static void cmd_zero(const uint8_t *d, uint8_t len)
{
    can_cmd_zero_t z;
    if (!can_unpack_cmd_zero(d, len, &z)) {
        return;
    }
    if (z.joint < 1 || z.joint > CAN_JOINTS) {
        zero_refused(z.joint, CAN_ZREF_JOINT, z.seq);
    } else if (!node_link_up()) {
        zero_refused(z.joint, CAN_ZREF_NO_LINK, z.seq);
    } else {
        /* A zero ordered by the central is obeyed: the central and BARC own
         * the armed rule. Only the node's own buttons apply local rules
         * (link up, arm still). */
        zero_set(z.joint, CAN_ZERO_BY_COMMAND, z.seq);
    }
}

/* ── Sensors ───────────────────────────────────────────────────────────── */

/* Bit j set when encoder j+1 was read in this pass. */
static uint8_t enc_mask(void)
{
    uint8_t m = 0;
    for (unsigned j = 0; j < 6; j++) {
        if (enc[j].ok) {
            m |= (uint8_t)(1u << j);
        }
    }
    return m;
}

/* Read the six raw angles over I2C, time the six reads [us] for DIAG, and
 * (when events is true) say each encoder that stops or resumes answering.
 * Called once per pass, and once at boot without events. */
static void read_encoders(bool events)
{
    uint32_t total = 0;
    for (unsigned j = 0; j < 6; j++) {
        const bool was = enc[j].ok;
        uint16_t raw;
        const uint32_t t = time_us_32();
        const bool ok = node_as5600_raw(j, &raw);
        total += time_us_32() - t;
        node_can_poll();
        enc[j].ok = ok;
        if (ok) {
            enc[j].raw = raw;
        }
        if (!events) {
            continue;
        }
        if (was && !ok) {
            printf("J%u: the encoder stopped answering\n", j + 1);
            send_event(CAN_EV_ENCODER_LOST, (uint8_t)(j + 1), 0, 0);
        } else if (!was && ok) {
            printf("J%u: the encoder answers again\n", j + 1);
            send_event(CAN_EV_ENCODER_BACK, (uint8_t)(j + 1), 0, 0);
        }
    }
    i2c_us_last = total;
    if (total > i2c_us_max) {
        i2c_us_max = total;
    }
}

/* One joint's magnet status, round robin. */
static void read_magnet(unsigned j, bool events)
{
    enc_t *e = &enc[j];
    uint8_t s;
    if (!e->ok || !node_as5600_status(j, &s, &e->agc, &e->magnitude)) {
        return;
    }
    node_can_poll();
    const bool md = s & 0x20u, ml = s & 0x10u, mh = s & 0x08u;
    e->magnet_bad = !md || ml || mh;
    if (!events) {
        return;
    }
    if (e->magnet_bad) {
        e->good = 0;
        if (e->bad < 255) {
            e->bad++;
        }
        if (!e->alert && e->bad >= NODE_MAGNET_BAD_READS) {
            e->alert = true;
            printf("J%u: magnet %s\n", j + 1, !md ? "not detected" : ml ? "too weak" : "too strong");
            send_event(CAN_EV_MAGNET_BAD, (uint8_t)(j + 1), 0, 0);
        }
    } else {
        e->bad = 0;
        if (e->alert && ++e->good >= NODE_MAGNET_GOOD_READS) {
            e->alert = false;
            printf("J%u: magnet good\n", j + 1);
            send_event(CAN_EV_MAGNET_OK, (uint8_t)(j + 1), 0, 0);
        }
    }
}

/* Advance the tilt estimate over dt_s [s] and report the temperature level
 * when it changes; a failed read marks the MPU6050 lost. Called once per pass. */
static void update_mpu(float dt_s)
{
    if (!node_mpu_present()) {
        return;
    }
    if (!node_mpu_update(dt_s)) {
        mpu_lost = true;
        printf("MPU6050 stopped answering\n");
        send_event(CAN_EV_MPU_LOST, 0, 0, 0);
        return;
    }
    node_can_poll();
    uint8_t level;
    if (node_mpu_temp_step(&level)) {
        static const char *const words[3] = {"normal", "HIGH", "CRITICAL"};
        printf("MPU6050 temperature %s: %.1f C\n", words[level], (double)node_mpu_temp_c());
        send_event(CAN_EV_TEMP, 0, level, 0);
    }
}

/* Look for the MPU6050 when it is absent and, once found, start its tilt
 * reference. Called at boot and from check_i2c. */
static void try_mpu(void)
{
    if (node_tca_addr() < 0 || node_mpu_present()) {
        return;
    }
    if (node_mpu_init()) {
        printf("MPU6050 on channel %u (WHO_AM_I 0x%02X): taking the reference, keep still %u ms\n",
               NODE_MPU_CHANNEL, node_mpu_who(), NODE_TILT_ZERO_PASSES * 1000u / NODE_LOOP_HZ);
        if (mpu_lost) {
            mpu_lost = false;
            send_event(CAN_EV_MPU_BACK, 0, 0, 0);
        }
    }
}

/* Every NODE_I2C_CHECK_MS: a line held low is a bus fault; the TCA and the
 * MPU are looked for again when missing. */
static void check_i2c(void)
{
    if (!node_i2c_lines_idle_high()) {
        if (!i2c_fault) {
            i2c_fault = true;
            printf("I2C BUS FAULT: SDA or SCL at 0 V\n");
            send_event(CAN_EV_I2C_BUS_FAULT, 0, 0, 0);
        }
        node_i2c_recover();
        return;
    }
    if (i2c_fault) {
        i2c_fault = false;
        printf("I2C bus normal again\n");
    }
    if (node_tca_addr() < 0 || (enc_mask() == 0 && !node_mpu_present())) {
        node_i2c_recover();
        if (node_tca_find()) {
            printf("TCA9548A at 0x%02X\n", node_tca_addr());
        }
    }
    try_mpu();
}

/* ── Frames from the central ───────────────────────────────────────────── */

/* Drain the CAN receive buffer and act on each frame of the central; frames
 * of other boards are ignored. now is the time of the pass [ms]. */
static void receive_frames(uint32_t now)
{
    uint16_t id;
    uint8_t d[8], len;
    while (node_can_recv(&id, d, &len)) {
        switch (id) {
        case CAN_ID_CENTRAL_HEARTBEAT: {
            can_heartbeat_t hb;
            if (can_unpack_heartbeat(d, len, &hb)) {
                node_link_heartbeat(&hb, now);
                static uint32_t warned_ms = 0;
                if (hb.version != CAN_PROTOCOL_VERSION && now - warned_ms > 5000u) {
                    warned_ms = now;
                    printf("the central speaks CAN protocol %u, this node %u: not accepted\n",
                           hb.version, CAN_PROTOCOL_VERSION);
                }
            }
            break;
        }
        case CAN_ID_CMD_ZERO:
            cmd_zero(d, len);
            break;
        case CAN_ID_CMD_TILT_ZERO:
            if (node_mpu_present()) {
                node_mpu_tilt_zero();
                printf("tilt: taking the reference again\n");
            } else {
                printf("tilt: no MPU6050\n");
            }
            break;
        case CAN_ID_TOOL_PORT_A:
            node_tool_port_frame_a(d, len);
            break;
        case CAN_ID_TOOL_PORT_B:
            node_tool_port_frame_b(d, len);
            break;
        case CAN_ID_TOOL_CONFIG_COMMIT: {
            uint32_t seq;
            uint16_t mask;
            if (can_unpack_seq_mask(d, len, &seq, &mask)) {
                uint8_t missing;
                const uint8_t why = node_tool_config_commit(seq, mask, &missing);
                if (why) {
                    /* A frame was lost: nothing applied; the central sends it again. */
                    printf("tool: configuration %lu incomplete (T%u missing)\n",
                           (unsigned long)seq, missing);
                    send_event(CAN_EV_TOOL_REFUSED, missing, why, (uint8_t)seq);
                } else {
                    printf("tool: configuration %lu applied (ports 0x%03X)\n",
                           (unsigned long)seq, mask);
                }
            }
            break;
        }
        case CAN_ID_TOOL_OUTPUTS:
            node_tool_outputs_frame(d, len);
            break;
        case CAN_ID_TOOL_OUTPUTS_COMMIT: {
            uint32_t seq;
            uint16_t mask;
            uint8_t missing;
            const uint8_t why = can_unpack_seq_mask(d, len, &seq, &mask)
                                ? node_tool_outputs_commit(seq, mask, &missing) : 0;
            if (why) {
                printf("tool: outputs %lu refused (%s)\n", (unsigned long)seq,
                       why == CAN_TREF_OUTPUTS_INCOMPLETE ? "a value is missing"
                       : "stop, no link or no configuration");
                send_event(CAN_EV_TOOL_REFUSED, missing, why, (uint8_t)seq);
            }
            break;
        }
        default:
            break;                               /* another board's frame */
        }
    }
}

/* ── Buttons ───────────────────────────────────────────────────────────── */

/* Turn the buttons' action of this pass into its effect: a zero, the tool's
 * safe mode, or a refusal, each with its console line and EVENT. now is the
 * time of the pass [ms]. */
static void handle_buttons(uint32_t now)
{
    const node_btn_action_t a = node_buttons_step(node_hw_buttons(), now, node_link_armed(),
                                                    node_link_moving(), node_link_up());
    if (a.kind != NODE_BTN_NONE) {
        node_led_action(now);
    }
    switch (a.kind) {
    case NODE_BTN_ZERO:
        zero_set(a.joint, CAN_ZERO_BY_BUTTON, 0);
        break;
    case NODE_BTN_ZERO_REFUSED:
        zero_refused(a.joint, a.reason, 0);
        break;
    case NODE_BTN_SAFE_MODE: {
        const bool has = node_tool_safe_mode();
        printf(has ? "E1+E6: tool safe mode\n"
                   : "E1+E6: the tool has no safe mode\n");
        send_event(CAN_EV_SAFE_MODE, 0, has ? CAN_SAFE_DONE : CAN_SAFE_NONE, 0);
        break;
    }
    case NODE_BTN_SAFE_REFUSED:
        printf("E1+E6 refused: the arm is armed\n");
        send_event(CAN_EV_SAFE_MODE, 0, CAN_SAFE_REFUSED, 0);
        break;
    case NODE_BTN_INVALID_COMBO: {
        char text[24];
        size_t n = 0;
        for (unsigned j = 0; j < 6; j++) {
            if (a.mask & (1u << j)) {
                n += (size_t)snprintf(text + n, sizeof text - n, "%sE%u", n ? "+" : "", j + 1);
            }
        }
        printf("%s is not valid\n", text);
        send_event(CAN_EV_INVALID_COMBO, 0, a.mask, 0);
        break;
    }
    case NODE_BTN_NONE:
    default:
        break;
    }
}

/* ── Frames to the central ─────────────────────────────────────────────── */

/* Send ANGLES_A and ANGLES_B: each joint's angle relative to its zero, with
 * the magnet-bad flag, and a valid bit per joint read in this pass. */
static void send_angles(void)
{
    for (unsigned half = 0; half < 2; half++) {
        can_angles_t a;
        a.seq = (uint8_t)pass;
        a.valid = 0;
        for (unsigned k = 0; k < 3; k++) {
            const unsigned j = 3 * half + k;
            uint16_t w = 0;                  /* not reading: 0, valid bit clear */
            if (enc[j].ok) {
                w = (uint16_t)((enc[j].raw - zero_raw[j]) & CAN_ANGLE_MASK);
                if (enc[j].magnet_bad) {
                    w |= CAN_ANGLE_MAGNET_BAD;
                }
                a.valid |= (uint8_t)(1u << k);
            }
            a.angle[k] = w;
        }
        uint8_t d[8];
        const uint8_t n = can_pack_angles(&a, d);
        node_can_send(half ? CAN_ID_ANGLES_B : CAN_ID_ANGLES_A, d, n, tx_wait());
    }
}

/* Send NODE_STATUS (versions, flags, encoder mask, tool situation) and TILT
 * (roll, pitch, temperature). Called in the status slot of the slow cycle. */
static void send_status(void)
{
    can_node_status_t s;
    s.version = CAN_PROTOCOL_VERSION;
    /* ZEROS_SAVED: zero_saved == 0x3F means bits 0..5 are set, all six joints saved. */
    s.flags = (uint8_t)((node_link_accepts_central() ? CAN_NS_ACCEPT_CENTRAL : 0u) |
                        (node_link_up() ? CAN_NS_LINK_UP : 0u) |
                        (node_mpu_ok() ? CAN_NS_MPU_OK : 0u) |
                        (zero_saved == 0x3Fu ? CAN_NS_ZEROS_SAVED : 0u) |
                        (node_tool_configured() ? CAN_NS_TOOL_CONFIG : 0u));
    s.fw_major = BARC_NODE_VERSION_MAJOR;
    s.fw_minor = BARC_NODE_VERSION_MINOR;
    s.fw_patch = BARC_NODE_VERSION_PATCH;
    s.encoders = enc_mask();
    s.tool_situation = node_tool_situation();
    uint8_t d[8];
    uint8_t n = can_pack_node_status(&s, d);
    node_can_send(CAN_ID_NODE_STATUS, d, n, tx_wait());

    can_tilt_t t;
    t.roll_cdeg = node_mpu_roll_cdeg();
    t.pitch_cdeg = node_mpu_pitch_cdeg();
    const float tc = node_mpu_present() ? node_mpu_temp_c() : 0.0f;
    t.temp_c = (int8_t)(tc > 127.0f ? 127 : tc < -128.0f ? -128 : (int)tc);
    const uint8_t level = node_mpu_temp_level();
    t.flags = (uint8_t)((node_mpu_ok() ? 0x01u : 0u) | (level >= 1 ? 0x02u : 0u) |
                        (level >= 2 ? 0x04u : 0u));
    n = can_pack_tilt(&t, d);
    node_can_send(CAN_ID_TILT, d, n, tx_wait());
}

/* Send two parts of TOOL_STATUS starting at first_part (the tool's port
 * values, situation and sequence numbers). Called in the three tool slots. */
static void send_tool_status(unsigned first_part)
{
    can_tool_status_t s;
    for (unsigned port = 0; port < CAN_TOOL_PORTS; port++) {
        s.value[port] = node_tool_value(port);
    }
    s.situation = node_tool_situation();
    s.outputs_seq = node_tool_outputs_seq();
    s.config_seq = node_tool_config_seq();
    for (unsigned part = first_part; part < first_part + 2 && part < CAN_TOOL_STATUS_PARTS; part++) {
        uint8_t d[8];
        const uint8_t n = can_pack_tool_status(part, tool_seq, &s, d);
        node_can_send(CAN_ID_TOOL_STATUS, d, n, tx_wait());
    }
}

/* Send DIAG: the longest six-encoder read [us], I2C errors, CAN error
 * counters and the uptime [s]. now is the time of the pass [ms]. */
static void send_diag(uint32_t now)
{
    can_diag_t g;
    g.i2c_read_us = (uint16_t)(i2c_us_max > 0xFFFFu ? 0xFFFFu : i2c_us_max);
    const uint32_t errs = node_i2c_errors();
    g.i2c_errors = (uint16_t)(errs > 0xFFFFu ? 0xFFFFu : errs);
    g.tec = node_can_tec();
    g.rec = node_can_rec();
    const uint32_t up = now / 1000u;
    g.uptime_s = (uint16_t)(up > 0xFFFFu ? 0xFFFFu : up);
    uint8_t d[8];
    const uint8_t n = can_pack_diag(&g, d);
    node_can_send(CAN_ID_DIAG, d, n, tx_wait());
}

/* ── Console status line ───────────────────────────────────────────────── */

/* Print one line of the node's state to the console, for debugging. now is
 * the time of the pass [ms]. */
static void console_status(uint32_t now)
{
    printf("status: link %s (central %s, %lu ms unheard), enc 0x%02X, i2c %lu us (max %lu), "
           "mpu %s, tool %u, can %s tec %u rec %u reinits %lu rx lost %lu, %lu s\n",
           node_link_up() ? "UP" : "down", node_link_accepts_central() ? "accepted" : "not accepted",
           (unsigned long)node_link_silence_ms(now), enc_mask(), (unsigned long)i2c_us_last,
           (unsigned long)i2c_us_max, node_mpu_ok() ? "ok" : "no", node_tool_situation(),
           node_can_ok() ? "ok" : "NO", node_can_tec(), node_can_rec(),
           (unsigned long)node_can_reinits(), (unsigned long)node_can_rx_lost(),
           (unsigned long)(now / 1000u));
}

/* ── CAN controller health ─────────────────────────────────────────────── */

/* Every NODE_CAN_CHECK_MS. Re-initialise while the MCP2515 does not answer
 * or is bus-off; link down, also while nothing arrives
 * (NODE_CAN_REINIT_WHEN_SILENT); link up, also after many failed sends or a
 * high TX error count. */
static void check_can_health(void)
{
    static uint32_t rx_seen = 0;
    const bool silent = node_can_rx_count() == rx_seen;
    rx_seen = node_can_rx_count();
    const bool responds = node_can_responds();
    if (node_can_ok() && responds) {
        node_can_service();
    }
    const bool bus_off = responds && node_can_bus_off();
    bool reinit = !node_can_ok() || !responds || bus_off;
    if (node_link_up()) {
        reinit = reinit || node_can_tx_fails_in_a_row() >= NODE_CAN_FAILS_REINIT ||
                 node_can_tec() > NODE_CAN_TEC_REINIT;
    } else if (NODE_CAN_REINIT_WHEN_SILENT) {
        reinit = reinit || silent;
    }
    if (reinit) {
        node_can_reinit();
    }
    if (node_can_ok() != can_was_ok) {
        can_was_ok = node_can_ok();
        printf(can_was_ok ? "MCP2515 answers: CAN active\n" : "MCP2515 does not answer: retry every %u ms\n",
               NODE_CAN_CHECK_MS);
    }
}

/* ── Boot ──────────────────────────────────────────────────────────────── */

/* One-time start: set the pins safe first, bring up CAN, I2C and the saved
 * zeros, print what was found, and read every encoder once. Called by main. */
static void boot(void)
{
    stdio_init_all();
    node_hw_init();                         /* tool ports high-Z first */
    node_tool_reset();
    node_buttons_reset();
    node_hw_tool_apply();
    tool_applied = node_tool_changes();
    sleep_ms(NODE_BOOT_USB_WAIT_MS);

    printf("\n# barc_node %s, CAN protocol %u, %u kbps, loop %u Hz\n", BARC_NODE_VERSION,
           CAN_PROTOCOL_VERSION, CAN_BITRATE_KBPS, NODE_LOOP_HZ);

    can_was_ok = node_can_init();
    printf("MCP2515 %s\n", can_was_ok ? "OK" : "does NOT answer (retry every second)");

    node_i2c_init();
    if (node_flash_load(zero_raw, &zero_has)) {
        zero_saved = zero_has;
        printf("zeros in flash: J1..J6 0x%02X\n", zero_has);
    } else {
        printf("no zeros in flash: the raw angle is sent\n");
    }
    if (!node_i2c_lines_idle_high()) {
        i2c_fault = true;
        printf("I2C BUS FAULT: SDA or SCL at 0 V\n");
    } else if (node_tca_find()) {
        printf("TCA9548A at 0x%02X\n", node_tca_addr());
    } else {
        printf("TCA9548A not found\n");
    }
    mpu_lost = false;                       /* found at boot: no MPU_BACK */
    try_mpu();
    if (!node_mpu_present()) {
        mpu_lost = true;                    /* found later: MPU_BACK */
        printf("MPU6050 not found (channel %u)\n", NODE_MPU_CHANNEL);
    }
    read_encoders(false);
    for (unsigned j = 0; j < 6; j++) {
        read_magnet(j, false);
        printf("J%u: %s%s%s\n", j + 1, enc[j].ok ? "ok" : "not answering",
               (zero_has >> j) & 1u ? ", zero saved" : ", no zero",
               enc[j].ok && enc[j].magnet_bad ? ", MAGNET OUT OF RANGE" : "");
    }
    i2c_us_max = i2c_us_last;
    printf("reading the 6 encoders: %lu us\n", (unsigned long)i2c_us_last);
    node_link_reset(now_ms());
}

/* The loop: runs the pass described in the header at NODE_LOOP_HZ. */
int main(void)
{
    boot();

    uint64_t next = time_us_64();
    uint64_t last_mpu_us = next;
    uint32_t last_i2c_check = now_ms(), last_can_check = now_ms();

    for (;;) {
        const uint32_t now = now_ms();
        pass++;

        /* 1. Sensors: read_encoders, read_magnet, update_mpu, check_i2c. */
        node_can_poll();
        read_encoders(true);
        read_magnet(pass % 6u, true);
        const uint64_t t_us = time_us_64();
        update_mpu((float)(t_us - last_mpu_us) * 1e-6f);
        last_mpu_us = t_us;
        if (now - last_i2c_check >= NODE_I2C_CHECK_MS) {
            last_i2c_check = now;
            check_i2c();
        }

        /* 2-3. The central: receive_frames, then the link and the tool's stop. */
        receive_frames(now);
        switch (node_link_step(now)) {
        case NODE_LINK_WENT_DOWN:
            node_tool_link(false);
            printf("link with the central DOWN: the tool in its CAN-loss state\n");
            break;
        case NODE_LINK_WENT_UP:
            node_tool_link(true);
            printf("link with the central UP\n");
            send_event(CAN_EV_LINK_UP, 0, 0, 0);
            break;
        case NODE_LINK_NO_CHANGE:
        default:
            break;
        }
        node_tool_stop(node_link_stop());

        /* 4. Buttons: handle_buttons. */
        handle_buttons(now);

        /* 5. The tool: node_hw_tool_apply, node_hw_tool_read_inputs. */
        if (node_tool_changes() != tool_applied) {
            tool_applied = node_tool_changes();
            node_hw_tool_apply();
        }
        node_hw_tool_read_inputs();

        /* 6. Out: send_angles, send_status, send_tool_status, send_diag,
         * console_status, check_can_health. */
        send_angles();
        const unsigned slot = pass % NODE_SLOW_DIV;
        if (slot == NODE_SLOT_STATUS) {
            send_status();
        } else if (slot == NODE_SLOT_TOOL_A) {
            tool_seq++;
            send_tool_status(0);
        } else if (slot == NODE_SLOT_TOOL_B) {
            send_tool_status(2);
        } else if (slot == NODE_SLOT_TOOL_C) {
            send_tool_status(4);
        }
        if (pass % NODE_DIAG_DIV == NODE_SLOT_DIAG) {
            send_diag(now);
            i2c_us_max = 0;
        } else if (pass % NODE_DIAG_DIV == NODE_SLOT_CONSOLE) {
            console_status(now);
        }
        if (now - last_can_check >= NODE_CAN_CHECK_MS) {
            last_can_check = now;
            check_can_health();
        }
        bool sensors_ok = node_mpu_ok();
        for (unsigned j = 0; j < 6; j++) {
            sensors_ok = sensors_ok && enc[j].ok;
        }
        node_hw_led(node_led_on(now, node_link_up(), sensors_ok, node_hw_buttons() != 0u));

        /* 7. Wait, receiving. Late (a flash write), start again from now. */
        next += NODE_LOOP_US;
        if ((int64_t)(time_us_64() - next) > (int64_t)NODE_LOOP_US) {
            next = time_us_64();
        }
        while ((int64_t)(next - time_us_64()) > 0) {
            node_can_poll();
        }
    }
}
