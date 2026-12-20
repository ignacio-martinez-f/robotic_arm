// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * test_arm_config.c - the configuration, its flash block and its keys
 * (central/main/arm_config.c).
 */
#include <math.h>
#include <string.h>

#include "arm_config.h"
#include "test_util.h"

static uint8_t block[ARM_CONFIG_BLOCK_SIZE];

static void test_crc(void)
{
    CHECK(arm_config_crc32((const uint8_t *)"123456789", 9) == 0xCBF43926u);
}

static void test_defaults_are_arm_default(void)
{
    arm_config_t c;
    arm_config_defaults(&c);
    char why[64];
    CHECK(arm_config_valid(&c, why, sizeof why));
    CHECK(c.reduction[3] == 26.0 + 103.0 / 121.0);
    CHECK(c.drv_conn[0] == 5 && c.drv_conn[5] == 0);
    CHECK(c.stop_accel[1] == 0.90);
    CHECK(c.estop_accel[4] == 2.25);
    CHECK(c.following_limit_deg[2] == 5.0 && c.following_time_ms == 200);
    CHECK(c.tilt_warn_deg == ARM_TILT_WARN_DEG);
}

static void test_the_block(void)
{
    arm_config_t c, back;
    arm_config_defaults(&c);
    c.direction[2] = -1;
    CHECK(arm_config_pack(&c, block, sizeof block) == ARM_CONFIG_BLOCK_SIZE);
    CHECK(arm_config_pack(&c, block, sizeof block - 1) == 0);
    CHECK(arm_config_unpack(block, sizeof block, &back) == ARM_CONFIG_OK);
    CHECK(memcmp(&c, &back, sizeof c) == 0);

    /* Nothing saved: the defaults, not a fault. */
    CHECK(arm_config_unpack(block, 0, &back) == ARM_CONFIG_NONE);
    CHECK(back.direction[2] == 1);

    /* A damaged byte: the defaults. */
    block[sizeof block - 3] ^= 0x10;
    CHECK(arm_config_unpack(block, sizeof block, &back) == ARM_CONFIG_BAD_CRC);
    CHECK(back.direction[2] == 1);
    block[sizeof block - 3] ^= 0x10;

    /* Another layout, another magic, a short block. */
    arm_config_header_t h;
    memcpy(&h, block, sizeof h);
    h.layout = ARM_CONFIG_LAYOUT + 1;
    memcpy(block, &h, sizeof h);
    CHECK(arm_config_unpack(block, sizeof block, &back) == ARM_CONFIG_OLD_LAYOUT);
    h.layout = ARM_CONFIG_LAYOUT;
    h.magic = 0;
    memcpy(block, &h, sizeof h);
    CHECK(arm_config_unpack(block, sizeof block, &back) == ARM_CONFIG_BAD_MAGIC);
    h.magic = ARM_CONFIG_MAGIC;
    memcpy(block, &h, sizeof h);
    CHECK(arm_config_unpack(block, sizeof block - 8, &back) == ARM_CONFIG_BAD_SIZE);
    CHECK(arm_config_unpack(block, 3, &back) == ARM_CONFIG_BAD_SIZE);

    /* Whole, its CRC right, but a value out of range. */
    c.direction[2] = 0;
    arm_config_pack(&c, block, sizeof block);
    CHECK(arm_config_unpack(block, sizeof block, &back) == ARM_CONFIG_INVALID);
    CHECK(back.direction[2] == 1);
}

static void test_get(void)
{
    arm_config_t c;
    arm_config_defaults(&c);
    char out[96];
    CHECK(arm_config_get(&c, "drv_conn", out, sizeof out));
    CHECK(strcmp(out, "drv_conn = 5 4 3 2 1 0") == 0);
    CHECK(arm_config_get(&c, "reduction.4", out, sizeof out));
    CHECK(strcmp(out, "reduction.4 = 26.8512") == 0);
    CHECK(arm_config_get(&c, "tilt_warn", out, sizeof out));
    CHECK(strcmp(out, "tilt_warn = 10") == 0);
    CHECK(!arm_config_get(&c, "nothing", out, sizeof out));
    CHECK(!arm_config_get(&c, "reduction.7", out, sizeof out));
    CHECK(!arm_config_get(&c, "tilt_warn.1", out, sizeof out));
    /* Cut to the buffer, terminated. */
    char small[10];
    CHECK(arm_config_get(&c, "max_vel", small, sizeof small));
    CHECK(strlen(small) == sizeof small - 1);
}

static void test_set(void)
{
    arm_config_t c, before;
    arm_config_defaults(&c);
    CHECK(arm_config_set(&c, "direction.3", "-1") == ARM_CONFIG_SET_OK);
    CHECK(c.direction[2] == -1);
    CHECK(arm_config_set(&c, "encoder_sign", "1 -1 1 1, 1 -1") == ARM_CONFIG_SET_OK);
    CHECK(c.encoder_sign[1] == -1 && c.encoder_sign[5] == -1 && c.encoder_sign[0] == 1);
    CHECK(arm_config_set(&c, "tilt_warn", "7.5") == ARM_CONFIG_SET_OK);
    CHECK(c.tilt_warn_deg == 7.5);
    CHECK(arm_config_set(&c, "reduction.4", "26.85") == ARM_CONFIG_SET_OK);
    CHECK(c.reduction[3] == 26.85);

    before = c;
    CHECK(arm_config_set(&c, "nothing", "1") == ARM_CONFIG_SET_NO_KEY);
    CHECK(arm_config_set(&c, "tilt_warn.2", "1") == ARM_CONFIG_SET_NO_JOINT);
    CHECK(arm_config_set(&c, "direction.0", "1") == ARM_CONFIG_SET_NO_JOINT);
    CHECK(arm_config_set(&c, "direction.3", "0") == ARM_CONFIG_SET_RANGE);
    CHECK(arm_config_set(&c, "direction.3", "0.5") == ARM_CONFIG_SET_RANGE);
    CHECK(arm_config_set(&c, "steps_per_rev.1", "1600.5") == ARM_CONFIG_SET_RANGE);
    CHECK(arm_config_set(&c, "max_vel", "1 2 3") == ARM_CONFIG_SET_BAD_VALUE);
    CHECK(arm_config_set(&c, "max_vel", "1 1 1 1 1 1 1") == ARM_CONFIG_SET_BAD_VALUE);
    CHECK(arm_config_set(&c, "max_vel", "1 1 1 1 1 99") == ARM_CONFIG_SET_RANGE);
    CHECK(arm_config_set(&c, "tilt_warn", "abc") == ARM_CONFIG_SET_BAD_VALUE);
    CHECK(arm_config_set(&c, "tilt_warn", "") == ARM_CONFIG_SET_BAD_VALUE);
    CHECK(arm_config_set(&c, "tilt_warn", "nan") == ARM_CONFIG_SET_RANGE);
    CHECK(memcmp(&c, &before, sizeof c) == 0);       /* nothing changed */
}

static void test_valid_and_boot_keys(void)
{
    arm_config_t c, d;
    char why[64];
    arm_config_defaults(&c);
    d = c;
    CHECK(arm_config_set(&c, "drv_conn.1", "4") == ARM_CONFIG_SET_OK);   /* M5 twice */
    CHECK(!arm_config_valid(&c, why, sizeof why));
    CHECK(strstr(why, "M5") != NULL);
    CHECK(arm_config_boot_keys_differ(&c, &d));
    c = d;
    CHECK(arm_config_set(&c, "tilt_critical", "4") == ARM_CONFIG_SET_OK);
    CHECK(!arm_config_valid(&c, why, sizeof why));
    CHECK(!arm_config_boot_keys_differ(&c, &d));
    c = d;
    CHECK(arm_config_set(&c, "encoder_on_motor.1", "1") == ARM_CONFIG_SET_OK);
    CHECK(arm_config_valid(&c, why, sizeof why));
    CHECK(arm_config_boot_keys_differ(&c, &d));
    /* Every key has a name and help. */
    for (size_t i = 0; i < arm_config_key_count(); i++) {
        CHECK(arm_config_key_name(i) && arm_config_key_help(i));
    }
    CHECK(arm_config_key_name(arm_config_key_count()) == NULL);
}

int main(void)
{
    test_crc();
    test_defaults_are_arm_default();
    test_the_block();
    test_get();
    test_set();
    test_valid_and_boot_keys();
    return TEST_RESULT();
}
