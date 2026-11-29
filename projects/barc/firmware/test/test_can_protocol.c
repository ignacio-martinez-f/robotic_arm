/*
 * test_can_protocol.c - can_protocol.h as both boards compile it.
 *
 * Stage 1: the header builds on its own and says "no protocol yet"
 * (version 0). Stage 4 adds pack/unpack round trips here and moves the
 * version to 1.
 */
#include "can_protocol.h"
#include "test_util.h"

int main(void)
{
    CHECK(CAN_PROTOCOL_VERSION == 0u);
    return TEST_RESULT();
}
