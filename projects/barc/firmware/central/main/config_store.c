// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * config_store.c - the configuration in NVS (config_store.h).
 */
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "config_store.h"

#define TAG "config"
#define NS  "barc"
#define KEY "config"

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static bool s_booted;
static arm_config_t s_active, s_saved, s_staged;
static arm_config_load_t s_result = ARM_CONFIG_NONE;
static bool s_faulty;
static volatile uint32_t s_generation;

static void ensure_defaults(void)
{
    if (!s_booted) {
        arm_config_defaults(&s_active);
        s_saved = s_staged = s_active;
    }
}

static esp_err_t nvs_ready(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS needs erasing (%s): every saved value is lost", esp_err_to_name(err));
        if (nvs_flash_erase() == ESP_OK) {
            err = nvs_flash_init();
        }
    }
    return err;
}

void config_store_boot(void)
{
    static uint8_t block[ARM_CONFIG_BLOCK_SIZE];
    size_t len = 0;
    bool read = false;
    if (nvs_ready() == ESP_OK) {
        nvs_handle_t h;
        if (nvs_open(NS, NVS_READONLY, &h) == ESP_OK) {
            len = sizeof block;
            esp_err_t err = nvs_get_blob(h, KEY, block, &len);
            if (err == ESP_ERR_NVS_NOT_FOUND) {
                len = 0;
                read = true;
            } else if (err == ESP_ERR_NVS_INVALID_LENGTH) {
                len = sizeof block + 1;             /* bigger than this layout */
                read = true;
            } else {
                read = err == ESP_OK;
            }
            nvs_close(h);
        } else {
            read = true;                            /* no namespace yet: nothing saved */
        }
    }
    arm_config_t c;
    arm_config_load_t r;
    if (!read) {
        r = ARM_CONFIG_BAD_SIZE;
        arm_config_defaults(&c);
    } else if (len > sizeof block) {
        r = ARM_CONFIG_BAD_SIZE;
        arm_config_defaults(&c);
    } else {
        r = arm_config_unpack(block, len, &c);
    }
    taskENTER_CRITICAL(&s_lock);
    s_active = s_saved = s_staged = c;
    s_result = r;
    s_faulty = r != ARM_CONFIG_OK && r != ARM_CONFIG_NONE;
    s_booted = true;
    taskEXIT_CRITICAL(&s_lock);
    if (s_faulty) {
        ESP_LOGE(TAG, "configuration: %s; arming refused until one is saved",
                 arm_config_load_words(r));
    } else {
        ESP_LOGI(TAG, "configuration: %s", arm_config_load_words(r));
    }
}

void config_store_active(arm_config_t *out)
{
    taskENTER_CRITICAL(&s_lock);
    ensure_defaults();
    *out = s_active;
    taskEXIT_CRITICAL(&s_lock);
}

int config_store_drv_conn(int joint)
{
    taskENTER_CRITICAL(&s_lock);
    ensure_defaults();
    const int c = s_active.drv_conn[joint];
    taskEXIT_CRITICAL(&s_lock);
    return c;
}

arm_config_load_t config_store_load_result(void)
{
    return s_result;
}

bool config_store_faulty(void)
{
    return s_faulty;
}

uint32_t config_store_generation(void)
{
    return s_generation;
}

arm_config_t *config_store_staged(void)
{
    ensure_defaults();
    return &s_staged;
}

const arm_config_t *config_store_saved(void)
{
    ensure_defaults();
    return &s_saved;
}

const arm_config_t *config_store_active_ref(void)
{
    ensure_defaults();
    return &s_active;
}

bool config_store_save(const arm_config_t *c, char *why, size_t size)
{
    static uint8_t block[ARM_CONFIG_BLOCK_SIZE];
    if (!arm_config_valid(c, why, size)) {
        return false;
    }
    const size_t len = arm_config_pack(c, block, sizeof block);
    nvs_handle_t h;
    esp_err_t err = nvs_ready();
    if (err == ESP_OK) {
        err = nvs_open(NS, NVS_READWRITE, &h);
    }
    if (err == ESP_OK) {
        err = nvs_set_blob(h, KEY, block, len);
        if (err == ESP_OK) {
            err = nvs_commit(h);
        }
        nvs_close(h);
    }
    if (err != ESP_OK) {
        snprintf(why, size, "flash: %s", esp_err_to_name(err));
        ESP_LOGE(TAG, "save failed: %s", esp_err_to_name(err));
        return false;
    }
    taskENTER_CRITICAL(&s_lock);
    const arm_config_t booted = s_active;
    s_saved = *c;
    s_active = *c;
    /* The boot keys keep running as they booted. */
    memcpy(s_active.drv_conn, booted.drv_conn, sizeof s_active.drv_conn);
    memcpy(s_active.encoder_on_motor, booted.encoder_on_motor, sizeof s_active.encoder_on_motor);
    s_faulty = false;
    s_result = ARM_CONFIG_OK;
    s_generation++;
    taskEXIT_CRITICAL(&s_lock);
    ESP_LOGI(TAG, "configuration saved (generation %lu)", (unsigned long)s_generation);
    return true;
}
