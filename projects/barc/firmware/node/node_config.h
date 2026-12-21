// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * node_config.h - every pin, rate and threshold of the node's hardware layer,
 * in one place, each with its default. docs/en/firmware/node.md lists them
 * all; a change here is a change of the firmware's behaviour, so that page
 * is kept in step.
 *
 * The CAN contract's own values (ids, layouts, the 3 s link timeout, the
 * bus speed) are in common/can_protocol.h, not here; the buttons' hold
 * times are in node_buttons.h.
 */
#ifndef BARC_NODE_CONFIG_H
#define BARC_NODE_CONFIG_H

/* ── The loop ──────────────────────────────────────────────────────────────
 * One pass reads the six encoders and sends ANGLES_A/B; the slower frames
 * are spread over different passes so no pass queues more than four frames
 * (the MCP2515 has three TX buffers). */
#define NODE_LOOP_HZ        50u                      /* passes a second */
#define NODE_LOOP_US        (1000000u / NODE_LOOP_HZ)
#define NODE_SLOW_DIV       5u   /* NODE_STATUS, TILT, TOOL_STATUS: every 5 passes (10 Hz) */
#define NODE_DIAG_DIV       50u  /* DIAG and the console's status line: every 50 passes (1 Hz) */
/* Which pass of the slow cycle sends what (pass % NODE_SLOW_DIV). */
#define NODE_SLOT_STATUS    0u   /* NODE_STATUS + TILT */
#define NODE_SLOT_TOOL_A    1u   /* TOOL_STATUS parts 0, 1 */
#define NODE_SLOT_TOOL_B    2u   /* TOOL_STATUS parts 2, 3 */
#define NODE_SLOT_TOOL_C    4u   /* TOOL_STATUS parts 4, 5 */
#define NODE_SLOT_DIAG      3u   /* DIAG (pass % NODE_DIAG_DIV == this) */
#define NODE_SLOT_CONSOLE   2u   /* console status line (pass % NODE_DIAG_DIV == this), before DIAG resets the max */

/* Wait for the USB console to enumerate before the first lines. The tool's
 * pins are already high-Z during it. */
#define NODE_BOOT_USB_WAIT_MS 1500u

/* ── Pins (the board's wiring) ─────────────────────────────────────────── */
#define NODE_PIN_LED        25u
#define NODE_PIN_I2C_SDA    26u  /* software I2C (the PCB's bridge) */
#define NODE_PIN_I2C_SCL    22u
#define NODE_PIN_CAN_SCK    2u   /* SPI0 -> MCP2515 */
#define NODE_PIN_CAN_MOSI   3u
#define NODE_PIN_CAN_MISO   4u
#define NODE_PIN_CAN_CS     5u
#define NODE_PIN_CAN_INT    1u   /* active low: a frame received or an error */
/* Buttons E1..E6 = J1..J6, to GND, internal pull-up. */
#define NODE_BUTTON_PINS    {18u, 21u, 17u, 20u, 16u, 19u}
/* Tool ports T1..T10 = GP6..GP15: port p (0-based) is GPIO NODE_TOOL_PIN0 + p. */
#define NODE_TOOL_PIN0      6u

/* ── Software I2C ──────────────────────────────────────────────────────── */
#define NODE_I2C_HALF_US    4u      /* half a bit: ~100 kHz with the code's overhead */
#define NODE_I2C_STRETCH_US 1000u   /* longest clock stretch waited for */
#define NODE_I2C_CHECK_MS   2000u   /* lines checked, TCA / MPU looked for again */

/* ── TCA9548A ──────────────────────────────────────────────────────────── */
#define NODE_TCA_ADDR_FIRST 0x70u
#define NODE_TCA_ADDR_LAST  0x77u
/* TCA channel of each encoder E1..E6 = J1..J6. The PCB's silkscreen AS5600_n
 * labels are numbered in reverse to E1..E6: E1 = AS5600_6, on channel 5. */
#define NODE_ENC_CHANNELS   {5u, 6u, 7u, 2u, 3u, 4u}
#define NODE_MPU_CHANNEL    0u
/* Channels never selected (bit n = channel n): a channel shorted on the PCB
 * would hang the TCA. 0 = none. */
#define NODE_TCA_SKIP_MASK  0x00u

/* ── AS5600 ────────────────────────────────────────────────────────────── */
#define NODE_AS5600_ADDR       0x36u
#define NODE_AS5600_RAW_ANGLE  0x0Cu  /* 12 bits, two bytes */
#define NODE_AS5600_STATUS     0x0Bu  /* b5 MD, b4 ML, b3 MH */
#define NODE_AS5600_AGC        0x1Au  /* AGC, then MAGNITUDE (two bytes) */
/* The magnet's events are debounced over the status reads (one joint a
 * pass, so each joint's status every 6 passes = 120 ms): MAGNET_BAD after
 * this many bad reads in a row, MAGNET_OK after this many good ones. The
 * angle's bit 15 follows the last status read, undebounced. */
#define NODE_MAGNET_BAD_READS  3u
#define NODE_MAGNET_GOOD_READS 2u

/* ── MPU6050 ───────────────────────────────────────────────────────────── */
#define NODE_MPU_ADDR_FIRST    0x68u
#define NODE_MPU_ADDR_LAST     0x69u
#define NODE_TILT_ALPHA        0.98f  /* complementary filter: weight of the gyro */
/* The tilt's reference (and the gyro's bias): the mean of this many passes,
 * taken without stopping the loop (1 s at 50 Hz), at boot, when the MPU is
 * found again, and on CMD_TILT_ZERO. Keep the arm still meanwhile. */
#define NODE_TILT_ZERO_PASSES  NODE_LOOP_HZ
/* The chip's temperature (PS-MPU-6000A: -40..+85 C): high at 70 C,
 * critical at 85 C, back down 5 C under the level. */
#define NODE_TEMP_HIGH_C       70.0f
#define NODE_TEMP_CRITICAL_C   85.0f
#define NODE_TEMP_HYST_C       5.0f

/* ── Zeros in flash ────────────────────────────────────────────────────── */
/* The zeros live in the last sector of the flash as the board is built
 * (PICO_BOARD pico: 2 MB). That place, the layout (node_flash.h) and the
 * magic are those of the earlier test firmware nodo_brazo, so zeros it saved
 * are still read. */
#define NODE_FLASH_MAGIC       0xA55606C2u  /* marks a sector holding zeros indexed by joint */

/* ── CAN (MCP2515) ─────────────────────────────────────────────────────── */
#define NODE_CAN_SPI_HZ        1000000u  /* the MCP2515 accepts up to 10 MHz */
#define NODE_CAN_CRYSTAL_MHZ   8u
#define NODE_CAN_TX_WAIT_US    2000u     /* the TX-busy wait, while the link is up */
/* While the link is down nothing waits for a TX buffer: with nobody to
 * acknowledge, the buffers stay busy and the loop must keep its rate. */
#define NODE_CAN_TX_WAIT_DOWN_US 0u
#define NODE_CAN_RX_RING       32u       /* frames kept between passes */
#define NODE_CAN_CHECK_MS      1000u     /* the MCP2515's health, and re-init */
/* While the link is down, re-initialise also when no frame at all arrived
 * since the last check (node_link.h: "while nothing arrives"); 0 = only
 * when the MCP2515 does not answer or is bus-off. */
#define NODE_CAN_REINIT_WHEN_SILENT 1
/* While the link is up, re-initialise also after this many failed sends in
 * a row, or with the TX error counter above this. */
#define NODE_CAN_FAILS_REINIT  20u
#define NODE_CAN_TEC_REINIT    100u

/* ── Tool ports ────────────────────────────────────────────────────────── */
#define NODE_SERVO_DEFAULT_HZ  50u    /* frequency_hz 0 = this */
#define NODE_SERVO_MIN_HZ      16u    /* 1 us ticks: a period of 65.5 ms at most */
#define NODE_SERVO_MAX_HZ      400u
#define NODE_PWM_DEFAULT_HZ    1000u  /* frequency_hz 0 = this */
#define NODE_PWM_MIN_HZ        8u     /* clk_sys / (255 * 65535) */
#define NODE_PWM_MAX_HZ        65535u /* frequency_hz is 16 bits */
/* A digital input's pull: 1 up (a switch to GND reads 0 closed), 0 down,
 * -1 none. */
#define NODE_TOOL_INPUT_PULL   1

/* ── LED ───────────────────────────────────────────────────────────────── */
/* Off when healthy, blinking only for a button or a fault: node_led.h. */

#endif /* BARC_NODE_CONFIG_H */
