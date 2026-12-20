// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * test_can_protocol.c - can_protocol.h, version 1: every frame packed and
 * unpacked again, the byte order, and the ids' ranks.
 */
#include "can_protocol.h"
#include "test_util.h"

static void test_version_and_ids(void)
{
    CHECK(CAN_PROTOCOL_VERSION == 1u);
    /* The central's heartbeat and the angles win arbitration over the rest. */
    CHECK(CAN_ID_CENTRAL_HEARTBEAT < CAN_ID_ANGLES_A);
    CHECK(CAN_ID_ANGLES_A < CAN_ID_NODE_STATUS);
    CHECK(CAN_ID_ANGLES_B == CAN_ID_ANGLES_A + 1);
    CHECK(CAN_ID_DIAG < 0x800u);                  /* 11-bit ids */
    CHECK(CAN_TOOL_PORTS == 10u && CAN_JOINTS == 6u);
}

static void test_little_endian(void)
{
    uint8_t b[4];
    can_put16(b, 0x1234);
    CHECK(b[0] == 0x34 && b[1] == 0x12);
    can_put32(b, 0xA1B2C3D4u);
    CHECK(b[0] == 0xD4 && b[3] == 0xA1);
    CHECK(can_get32(b) == 0xA1B2C3D4u);
}

static void test_heartbeat_and_status(void)
{
    uint8_t d[8];
    const can_heartbeat_t hb = {CAN_PROTOCOL_VERSION, CAN_HB_ARMED | CAN_HB_ACCEPT_NODE, 77};
    can_heartbeat_t h;
    CHECK(can_pack_heartbeat(&hb, d) == 8);
    CHECK(can_unpack_heartbeat(d, 8, &h));
    CHECK(h.version == 1 && h.flags == (CAN_HB_ARMED | CAN_HB_ACCEPT_NODE) && h.seq == 77);
    CHECK(!can_unpack_heartbeat(d, 3, &h));

    const can_node_status_t ns = {1, CAN_NS_ACCEPT_CENTRAL | CAN_NS_LINK_UP, 0, 1, 2, 0x3F,
                                  CAN_TOOL_CAN_LOSS};
    can_node_status_t s;
    CHECK(can_pack_node_status(&ns, d) == 8);
    CHECK(can_unpack_node_status(d, 8, &s));
    CHECK(s.version == 1 && s.flags == ns.flags && s.fw_minor == 1 && s.fw_patch == 2);
    CHECK(s.encoders == 0x3F && s.tool_situation == CAN_TOOL_CAN_LOSS);
}

static void test_angles(void)
{
    uint8_t d[8];
    const can_angles_t a = {200, 0x05, {4095, 0 | CAN_ANGLE_MAGNET_BAD, 2048}};
    can_angles_t b;
    CHECK(can_pack_angles(&a, d) == 8);
    CHECK(can_unpack_angles(d, 8, &b));
    CHECK(b.seq == 200 && b.valid == 0x05);
    CHECK(b.angle[0] == 4095 && (b.angle[1] & CAN_ANGLE_MAGNET_BAD) && b.angle[2] == 2048);
    CHECK((b.angle[1] & CAN_ANGLE_MASK) == 0);
    CHECK(!can_unpack_angles(d, 7, &b));
}

static void test_zero_tilt_event_diag(void)
{
    uint8_t d[8];
    const can_cmd_zero_t z = {4, 9};
    can_cmd_zero_t z2;
    CHECK(can_pack_cmd_zero(&z, d) == 2 && can_unpack_cmd_zero(d, 2, &z2));
    CHECK(z2.joint == 4 && z2.seq == 9);

    const can_tilt_t t = {-1234, 567, -5, 0x03};
    can_tilt_t t2;
    CHECK(can_pack_tilt(&t, d) == 6 && can_unpack_tilt(d, 6, &t2));
    CHECK(t2.roll_cdeg == -1234 && t2.pitch_cdeg == 567 && t2.temp_c == -5 && t2.flags == 3);

    const can_event_t e = {CAN_EV_ZERO_REFUSED, 2, CAN_ZREF_ARMED, 9};
    can_event_t e2;
    CHECK(can_pack_event(&e, d) == 4 && can_unpack_event(d, 4, &e2));
    CHECK(e2.code == CAN_EV_ZERO_REFUSED && e2.joint == 2 && e2.arg == CAN_ZREF_ARMED && e2.seq == 9);

    const can_diag_t g = {4321, 65535, 3, 4, 60000};
    can_diag_t g2;
    CHECK(can_pack_diag(&g, d) == 8 && can_unpack_diag(d, 8, &g2));
    CHECK(g2.i2c_read_us == 4321 && g2.i2c_errors == 65535 && g2.tec == 3 && g2.rec == 4);
    CHECK(g2.uptime_s == 60000);
}

static void test_tool_frames(void)
{
    uint8_t d[8];
    const can_tool_port_t p = {CAN_MODE_SERVO, 50, 500, 1166, CAN_ACTION_HOLD, CAN_ACTION_HOLD,
                               CAN_ACTION_VALUE, 0, 0, 1166};
    can_tool_port_t ports[CAN_TOOL_PORTS];
    memset(ports, 0, sizeof(ports));
    can_pack_tool_port_a(0, &p, d);
    CHECK(can_unpack_tool_port_a(d, 8, ports) == 0);
    can_pack_tool_port_b(0, &p, d);
    CHECK(can_unpack_tool_port_b(d, 8, ports) == 0);
    CHECK(ports[0].mode == CAN_MODE_SERVO && ports[0].frequency_hz == 50);
    CHECK(ports[0].raw_min == 500 && ports[0].raw_max == 1166);
    CHECK(ports[0].safe_mode == CAN_ACTION_VALUE && ports[0].safe_value == 1166);
    CHECK(ports[0].on_estop == CAN_ACTION_HOLD && ports[0].on_can_loss == CAN_ACTION_HOLD);
    d[0] = 10;                                    /* past T10 */
    CHECK(can_unpack_tool_port_a(d, 8, ports) == -1);

    uint32_t seq;
    uint16_t mask;
    CHECK(can_pack_seq_mask(123456, 0x0201, d) == 6);
    CHECK(can_unpack_seq_mask(d, 6, &seq, &mask) && seq == 123456 && mask == 0x0201);

    uint16_t values[CAN_TOOL_PORTS] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    uint16_t got[CAN_TOOL_PORTS];
    memset(got, 0, sizeof(got));
    uint8_t s;
    for (uint8_t first = 0; first < CAN_TOOL_PORTS; first += 3) {
        can_pack_tool_outputs(5, first, values, d);
        CHECK(can_unpack_tool_outputs(d, 8, &s, got) && s == 5);
    }
    for (unsigned p2 = 0; p2 < CAN_TOOL_PORTS; p2++) {
        CHECK(got[p2] == values[p2]);
    }
    d[1] = 4;                                     /* not a frame's first port */
    CHECK(!can_unpack_tool_outputs(d, 8, &s, got));
}

int main(void)
{
    test_version_and_ids();
    test_little_endian();
    test_heartbeat_and_status();
    test_angles();
    test_zero_tilt_event_diag();
    test_tool_frames();
    return TEST_RESULT();
}
