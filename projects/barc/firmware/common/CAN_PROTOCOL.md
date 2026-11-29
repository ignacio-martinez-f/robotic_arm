# The CAN protocol between the central and the node

`can_protocol.h` is the contract; this page explains it. Both boards and the
host tests compile the same header.

**Not written yet** (PLAN.md, Stage 4): `CAN_PROTOCOL_VERSION` is `0`, which
means "no protocol". Stage 4 replaces the two incompatible schemes used so far
(`nodo_brazo`'s single node and `test_bench`'s node per joint, where `0x10`
means different things) with one, and makes it version `1`:

- one node for the six encoders, the six angles packed in two frames with a
  sequence counter;
- the tilt (MPU6050), the diagnostics frame with the measured I²C timing
  (decision 12), events;
- the tool's outputs and servo pulses, its safe mode, the zero per joint;
- the bus speed chosen from a measurement (250 kbps today; the SN65HVD230
  and the MCP2515 take 1 Mbps).

The node reports its `CAN_PROTOCOL_VERSION`; the central refuses a node of
another one.
