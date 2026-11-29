/*
 * can_protocol.h - the CAN contract between PCB-Central and PCB-Nodo.
 *
 * One file, compiled by both boards (ESP-IDF on the central, the Pico SDK on
 * the node) and by the host tests, so the two ends cannot disagree on an id
 * or a layout. CAN_PROTOCOL.md explains it.
 *
 * Stage 1 of PLAN.md: only the version. Stage 4 writes the protocol (one
 * node for the six encoders, the angles in two frames with a sequence
 * counter, the tilt, diagnostics, events, the tool, the zero) and makes this
 * version 1. 0 means "no protocol yet": the central refuses a node that
 * reports another version than its own.
 *
 * Plain C99, no board headers: it must build on both MCUs and on the host.
 */
#ifndef BARC_CAN_PROTOCOL_H
#define BARC_CAN_PROTOCOL_H

#include <stdint.h>

#define CAN_PROTOCOL_VERSION 0u

#endif /* BARC_CAN_PROTOCOL_H */
