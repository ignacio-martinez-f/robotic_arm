// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * hw_store.c - the flash store of the central (hw_io.h): NVS, namespace
 * "barc", one int32 per joint under "cnt0".."cnt5" (joint_1..joint_6's
 * continuous encoder count, joint_unwrap.h).
 *
 * hw_store_init initialises the NVS partition, erasing it and starting
 * again when it is full or from a newer NVS version (the usual ESP-IDF
 * recipe). Initialising it twice is harmless (the mock variant's
 * link_softap.c also calls nvs_flash_init). A save that would write the
 * value already stored writes nothing, so the flash only wears when a count
 * changes. Called from arm_hw.c's control task only, with the arm still.
 */
#include "hw_io.h"

#include "arm_default.h"
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "hw_store";

#define STORE_NAMESPACE "barc"

static nvs_handle_t s_nvs;
static bool s_ready;

/* Writes joint's NVS key ("cnt0".."cnt5") into key. */
static void key_of(int joint, char key[8])
{
    /* joint is 0..5, checked by the callers: "cnt0".."cnt5". */
    key[0] = 'c';
    key[1] = 'n';
    key[2] = 't';
    key[3] = (char)('0' + joint);
    key[4] = '\0';
}

/* Initialises NVS (erasing it if it is full or of a newer version) and
 * opens the namespace. Safe to call twice. */
esp_err_t hw_store_init(void)
{
    if (s_ready) {
        return ESP_OK;
    }
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS needs erasing (%s): erasing", esp_err_to_name(err));
        err = nvs_flash_erase();
        if (err == ESP_OK) {
            err = nvs_flash_init();
        }
    }
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_open(STORE_NAMESPACE, NVS_READWRITE, &s_nvs);
    if (err != ESP_OK) {
        return err;
    }
    s_ready = true;
    return ESP_OK;
}

/* Reads joint's saved encoder count [counts] into *count. Returns false
 * when nothing is stored or the arguments are invalid. */
bool hw_store_load_count(int joint, int32_t *count)
{
    if (!s_ready || !count || joint < 0 || joint >= ARM_JOINT_COUNT) {
        return false;
    }
    char key[8];
    key_of(joint, key);
    return nvs_get_i32(s_nvs, key, count) == ESP_OK;
}

/* Saves joint's encoder count [counts]; writes nothing if the stored value
 * is the same. Logs an error when the flash write fails. */
void hw_store_save_count(int joint, int32_t count)
{
    if (!s_ready || joint < 0 || joint >= ARM_JOINT_COUNT) {
        return;
    }
    char key[8];
    key_of(joint, key);
    int32_t stored;
    if (nvs_get_i32(s_nvs, key, &stored) == ESP_OK && stored == count) {
        return;
    }
    esp_err_t err = nvs_set_i32(s_nvs, key, count);
    if (err == ESP_OK) {
        err = nvs_commit(s_nvs);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "saving %s: %s", key, esp_err_to_name(err));
    }
}
