// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/* test_util.h - the one assertion the host tests use. */
#ifndef BARC_TEST_UTIL_H
#define BARC_TEST_UTIL_H

#include <stdio.h>

static int test_failures = 0;

/* Records a failure with its place and goes on, so one run lists them all. */
#define CHECK(cond)                                                        \
    do {                                                                   \
        if (!(cond)) {                                                     \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__,         \
                    __LINE__, #cond);                                      \
            test_failures++;                                               \
        }                                                                  \
    } while (0)

#define TEST_RESULT() (test_failures == 0 ? 0 : 1)

#endif /* BARC_TEST_UTIL_H */
