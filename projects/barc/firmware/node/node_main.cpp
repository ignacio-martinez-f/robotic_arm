// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * node_main.cpp - PCB-Nodo firmware (RP2040-Plus): the loop.
 *
 * Stage 4 of projects/barc/firmware/PLAN.md, from nodo_brazo (proven on the
 * board 2026-11-22) over the CAN protocol of common/can_protocol.h. The
 * rules live in the pure modules (node_buttons, node_link, node_tool, host
 * tested); this file wires them to the hardware (node_hw, node_i2c,
 * node_flash, node_can). README.md describes the whole node.
 *
 * One pass, NODE_LOOP_HZ times a second:
 *   1. the six encoders (timed: DIAG's i2c_read_us, decision 12), one
 *      encoder's magnet status, the MPU6050
 *   2. the CAN frames received -> node_link, the zero, node_tool
 *   3. node_link_step (down: the tool's CAN-loss state; up: EVENT LINK_UP),
 *      node_tool_stop from the central's heartbeat
 *   4. the buttons (node_buttons) -> zero, safe mode, events
 *   5. the tool's pins (node_hw) when node_tool changed; its inputs read
 *   6. ANGLES_A/B; one slot of the slow frames; the MCP2515's health
 *   7. wait for the next pass, draining the CAN RX meanwhile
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
    uint8_t  agc;
    uint16_t magnitude;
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
static bool     can_was_ok;

static uint32_t now_ms(void)
{
    return to_ms_since_boot(get_absolute_time());
}

static uint32_t tx_wait(void)
{
    return node_link_up() ? NODE_CAN_TX_WAIT_US : NODE_CAN_TX_WAIT_DOWN_US;
}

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

/* ── Events ────────────────────────────────────────────────────────────── */

static void send_event(uint8_t code, uint8_t joint, uint8_t arg, uint8_t seq)
{
    const can_event_t e = {code, joint, arg, seq};
    uint8_t d[8];
    const uint8_t n = can_pack_event(&e, d);
    node_can_send(CAN_ID_EVENT, d, n, tx_wait());
}

static const char *zref_text(uint8_t reason)
{
    switch (reason) {
    case CAN_ZREF_ARMED:   return "el brazo esta armado";
    case CAN_ZREF_ENCODER: return "el encoder no responde";
    case CAN_ZREF_JOINT:   return "no existe esa junta";
    case CAN_ZREF_NO_LINK: return "sin enlace con la central";
    case CAN_ZREF_MOVING:  return "el brazo se esta moviendo";
    default:               return "?";
    }
}

/* ── Zeros ─────────────────────────────────────────────────────────────── */

static void zero_refused(uint8_t joint, uint8_t reason, uint8_t seq)
{
    printf("cero J%u rechazado: %s\n", joint, zref_text(reason));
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
        printf("ERROR: la flash no guardo los ceros (quedan solo hasta reiniciar)\n");
    }
    printf("cero J%u = %u (%s)\n", joint, raw, by == CAN_ZERO_BY_BUTTON ? "boton" : "comando");
    send_event(CAN_EV_ZERO_DONE, joint, by, seq);
}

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
        /* Ordered by BARC through the central: obeyed (master-slave, the
         * owner, 2026-12-01). Only the node's own buttons keep the "not
         * armed" rule, a local one. */
        zero_set(z.joint, CAN_ZERO_BY_COMMAND, z.seq);
    }
}

/* ── Sensors ───────────────────────────────────────────────────────────── */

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
            printf("J%u: el encoder dejo de responder\n", j + 1);
            send_event(CAN_EV_ENCODER_LOST, (uint8_t)(j + 1), 0, 0);
        } else if (!was && ok) {
            printf("J%u: el encoder responde otra vez\n", j + 1);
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
            printf("J%u: iman %s\n", j + 1, !md ? "no detectado" : ml ? "muy debil" : "muy fuerte");
            send_event(CAN_EV_MAGNET_BAD, (uint8_t)(j + 1), 0, 0);
        }
    } else {
        e->bad = 0;
        if (e->alert && ++e->good >= NODE_MAGNET_GOOD_READS) {
            e->alert = false;
            printf("J%u: iman bien\n", j + 1);
            send_event(CAN_EV_MAGNET_OK, (uint8_t)(j + 1), 0, 0);
        }
    }
}

static void update_mpu(float dt_s)
{
    if (!node_mpu_present()) {
        return;
    }
    if (!node_mpu_update(dt_s)) {
        mpu_lost = true;
        printf("MPU6050 dejo de responder\n");
        send_event(CAN_EV_MPU_LOST, 0, 0, 0);
        return;
    }
    node_can_poll();
    uint8_t level;
    if (node_mpu_temp_step(&level)) {
        static const char *const words[3] = {"normal", "ALTA", "CRITICA"};
        printf("temperatura del MPU6050 %s: %.1f C\n", words[level], (double)node_mpu_temp_c());
        send_event(CAN_EV_TEMP, 0, level, 0);
    }
}

static void try_mpu(void)
{
    if (node_tca_addr() < 0 || node_mpu_present()) {
        return;
    }
    if (node_mpu_init()) {
        printf("MPU6050 en el canal %u (WHO_AM_I 0x%02X): tomando la referencia, quieto %u ms\n",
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
            printf("FALLA DEL BUS I2C: SDA o SCL en 0 V\n");
            send_event(CAN_EV_I2C_BUS_FAULT, 0, 0, 0);
        }
        node_i2c_recover();
        return;
    }
    if (i2c_fault) {
        i2c_fault = false;
        printf("bus I2C normal otra vez\n");
    }
    if (node_tca_addr() < 0 || (enc_mask() == 0 && !node_mpu_present())) {
        node_i2c_recover();
        if (node_tca_find()) {
            printf("TCA9548A en 0x%02X\n", node_tca_addr());
        }
    }
    try_mpu();
}

/* ── CAN in ────────────────────────────────────────────────────────────── */

static void receive(uint32_t now)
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
                    printf("la central habla el protocolo CAN %u, este nodo el %u: no se acepta\n",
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
                printf("inclinacion: tomando la referencia otra vez\n");
            } else {
                printf("inclinacion: no hay MPU6050\n");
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
                    printf("herramienta: configuracion %lu incompleta (falta T%u)\n",
                           (unsigned long)seq, missing);
                    send_event(CAN_EV_TOOL_REFUSED, missing, why, (uint8_t)seq);
                } else {
                    printf("herramienta: configuracion %lu aplicada (puertos 0x%03X)\n",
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
                printf("herramienta: salidas %lu rechazadas (%s)\n", (unsigned long)seq,
                       why == CAN_TREF_OUTPUTS_INCOMPLETE ? "falta un valor"
                       : "paro, sin enlace o sin configuracion");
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

static void buttons(uint32_t now)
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
        printf(has ? "E1+E6: modo seguro de la herramienta\n"
                   : "E1+E6: la herramienta no tiene modo seguro\n");
        send_event(CAN_EV_SAFE_MODE, 0, has ? CAN_SAFE_DONE : CAN_SAFE_NONE, 0);
        break;
    }
    case NODE_BTN_SAFE_REFUSED:
        printf("E1+E6 rechazado: el brazo esta armado\n");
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
        printf("%s no es valido\n", text);
        send_event(CAN_EV_INVALID_COMBO, 0, a.mask, 0);
        break;
    }
    case NODE_BTN_NONE:
    default:
        break;
    }
}

/* ── CAN out ───────────────────────────────────────────────────────────── */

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

static void send_status(void)
{
    can_node_status_t s;
    s.version = CAN_PROTOCOL_VERSION;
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

static void console_status(uint32_t now)
{
    printf("estado: enlace %s (central %s, %lu ms sin oirla), enc 0x%02X, i2c %lu us (max %lu), "
           "mpu %s, herramienta %u, can %s tec %u rec %u reinicios %lu rx perdidos %lu, %lu s\n",
           node_link_up() ? "ARRIBA" : "caido", node_link_accepts_central() ? "aceptada" : "no aceptada",
           (unsigned long)node_link_silence_ms(now), enc_mask(), (unsigned long)i2c_us_last,
           (unsigned long)i2c_us_max, node_mpu_ok() ? "ok" : "no", node_tool_situation(),
           node_can_ok() ? "ok" : "NO", node_can_tec(), node_can_rec(),
           (unsigned long)node_can_reinits(), (unsigned long)node_can_rx_lost(),
           (unsigned long)(now / 1000u));
}

/* Every NODE_CAN_CHECK_MS. Re-initialise while the MCP2515 does not answer
 * or is bus-off; link down, also while nothing arrives
 * (NODE_CAN_REINIT_WHEN_SILENT); link up, also after many failed sends or a
 * high TX error count (nodo_brazo's recovery). */
static void check_can(void)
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
        printf(can_was_ok ? "MCP2515 responde: CAN activo\n" : "MCP2515 no responde: reintento cada %u ms\n",
               NODE_CAN_CHECK_MS);
    }
}

/* ── Boot ──────────────────────────────────────────────────────────────── */

static void boot(void)
{
    stdio_init_all();
    node_hw_init();                         /* tool ports high-Z first */
    node_tool_reset();
    node_buttons_reset();
    node_hw_tool_apply();
    tool_applied = node_tool_changes();
    sleep_ms(NODE_BOOT_USB_WAIT_MS);

    printf("\n# barc_node %s, protocolo CAN %u, %u kbps, lazo %u Hz\n", BARC_NODE_VERSION,
           CAN_PROTOCOL_VERSION, CAN_BITRATE_KBPS, NODE_LOOP_HZ);

    can_was_ok = node_can_init();
    printf("MCP2515 %s\n", can_was_ok ? "OK" : "NO responde (reintento cada segundo)");

    node_i2c_init();
    if (node_flash_load(zero_raw, &zero_has)) {
        zero_saved = zero_has;
        printf("ceros en flash: J1..J6 0x%02X\n", zero_has);
    } else {
        printf("sin ceros en flash: se envia el angulo crudo\n");
    }
    if (!node_i2c_lines_idle_high()) {
        i2c_fault = true;
        printf("FALLA DEL BUS I2C: SDA o SCL en 0 V\n");
    } else if (node_tca_find()) {
        printf("TCA9548A en 0x%02X\n", node_tca_addr());
    } else {
        printf("TCA9548A no encontrado\n");
    }
    mpu_lost = false;                       /* found at boot: no MPU_BACK */
    try_mpu();
    if (!node_mpu_present()) {
        mpu_lost = true;                    /* found later: MPU_BACK */
        printf("MPU6050 no encontrado (canal %u)\n", NODE_MPU_CHANNEL);
    }
    read_encoders(false);
    for (unsigned j = 0; j < 6; j++) {
        read_magnet(j, false);
        printf("J%u: %s%s%s\n", j + 1, enc[j].ok ? "ok" : "no responde",
               (zero_has >> j) & 1u ? ", cero guardado" : ", sin cero",
               enc[j].ok && enc[j].magnet_bad ? ", IMAN FUERA DE RANGO" : "");
    }
    i2c_us_max = i2c_us_last;
    printf("lectura de los 6 encoders: %lu us\n", (unsigned long)i2c_us_last);
    node_link_reset(now_ms());
}

int main(void)
{
    boot();

    uint64_t next = time_us_64();
    uint64_t last_mpu_us = next;
    uint32_t last_i2c_check = now_ms(), last_can_check = now_ms();

    for (;;) {
        const uint32_t now = now_ms();
        pass++;

        /* 1. Sensors. */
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

        /* 2-3. The central. */
        receive(now);
        switch (node_link_step(now)) {
        case NODE_LINK_WENT_DOWN:
            node_tool_link(false);
            printf("enlace con la central CAIDO: la herramienta en su estado de perdida de CAN\n");
            break;
        case NODE_LINK_WENT_UP:
            node_tool_link(true);
            printf("enlace con la central ARRIBA\n");
            send_event(CAN_EV_LINK_UP, 0, 0, 0);
            break;
        case NODE_LINK_NO_CHANGE:
        default:
            break;
        }
        node_tool_stop(node_link_stop());

        /* 4. Buttons. */
        buttons(now);

        /* 5. The tool. */
        if (node_tool_changes() != tool_applied) {
            tool_applied = node_tool_changes();
            node_hw_tool_apply();
        }
        node_hw_tool_read_inputs();

        /* 6. Out. */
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
            check_can();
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
