// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// test_can_protocol_cxx.cpp - can_protocol.h compiled as C++, as the node's
// hardware layer is written (the MCP2515 driver is C++): it builds, and a
// frame packed here reads back.
#include "can_protocol.h"
#include "test_util.h"

int main()
{
    CHECK(CAN_PROTOCOL_VERSION == 1u);
    uint8_t d[8];
    can_heartbeat_t hb = {CAN_PROTOCOL_VERSION, CAN_HB_STOP, 3};
    can_heartbeat_t back;
    can_pack_heartbeat(&hb, d);
    CHECK(can_unpack_heartbeat(d, 8, &back) && back.flags == CAN_HB_STOP && back.seq == 3);
    return TEST_RESULT();
}
