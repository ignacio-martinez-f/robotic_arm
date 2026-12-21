# common

What this folder holds:

| File | What |
|---|---|
| `can_protocol.h` | the CAN contract between PCB-Central and PCB-Nodo: every id, layout and constant, with the pack and unpack functions. Plain C99, no board headers |

Both boards (ESP-IDF on the central, the Pico SDK on the node) and the host
tests compile this one file, so the two ends cannot disagree. It is the single
owner of the ids and the layouts: nothing else restates them as a source of
truth.

The protocol is explained, with what each board does with it, in
[`docs/en/firmware/can_protocol.md`](../../../../docs/en/firmware/can_protocol.md)
(Spanish: [`docs/es/firmware/can_protocol.md`](../../../../docs/es/firmware/can_protocol.md)).
