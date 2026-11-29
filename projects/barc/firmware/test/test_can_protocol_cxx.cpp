// test_can_protocol_cxx.cpp - can_protocol.h compiled as C++, as the node's
// proven code (nodo_brazo) is written. Same checks as the C test.
#include "can_protocol.h"
#include "test_util.h"

int main()
{
    CHECK(CAN_PROTOCOL_VERSION == 0u);
    return TEST_RESULT();
}
