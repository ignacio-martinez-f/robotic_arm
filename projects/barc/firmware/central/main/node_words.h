// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * node_words.h - the node's events (CAN EVENT, can_protocol.h) in words,
 * for BARC's event log: the central sends each as an unsolicited console
 * line (ConsoleLine, seq 0) and arm_control writes it to the log. English,
 * ASCII: BARC's translator gives the operator's words. Pure logic: the host
 * tests compile it (test/test_node_words.c).
 */
#ifndef BARC_NODE_WORDS_H
#define BARC_NODE_WORDS_H

#include <stddef.h>

#include "can_protocol.h"

/* Writes the line for event `e` into `out` (NUL-terminated, cut to `size`
 * bytes); returns its length. An unknown code gives "node: event <code>". */
size_t node_words(const can_event_t *e, char *out, size_t size);

#endif /* BARC_NODE_WORDS_H */
