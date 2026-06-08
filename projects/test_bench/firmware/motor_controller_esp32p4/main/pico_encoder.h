/*
 * pico_encoder.h — Interfaz del módulo de lectura de encoder Pico
 *
 * Gestiona la comunicación con los nodos Pico (protocolo Fase 4 CAN-like)
 * dentro del firmware del digital twin ESP32.
 *
 * El Pico es la autoridad de posición:
 *   - Al conectar   → se adopta g_encoder_steps como posición actual
 *   - Al desconectar → uros.c cae a g_current_steps (open loop / dead-reckoning)
 *   - EVT_ZERO_BTN  → se sincroniza g_current_steps = g_target_steps = 0
 */

#pragma once
#include <stdint.h>
#include <stdatomic.h>

/*
 * Posición angular del encoder en steps (misma escala que g_current_steps).
 * Escrita por pico_encoder_task (Core 0). Leída por uros_task (Core 0).
 */
extern _Atomic int32_t g_encoder_steps;

/*
 * 1 = nodo Pico conectado y enviando datos válidos.
 * 0 = sin conexión (timeout > 500ms o nunca conectado).
 * Escrita por pico_encoder_task. Leída por uros_task.
 */
extern _Atomic int g_encoder_connected;

/*
 * Último diagnóstico del sensor AS5600 recibido via MSG_STATUS.
 * Actualizados por pico_encoder_task al recibir STATUS del Pico.
 * Leídos por uros_task para publicar /control_status.
 *   g_encoder_agc   — 0-255 (alto=imán lejos, bajo=cerca). 0 si no recibido.
 *   g_encoder_mag   — 0-4095, campo magnético. 0 si no recibido.
 *   g_encoder_flags — (MD<<2)|(MH<<1)|ML del registro STATUS del AS5600.
 */
extern _Atomic int g_encoder_agc;
extern _Atomic int g_encoder_mag;
extern _Atomic int g_encoder_flags;

/*
 * Calibración maestra (raw_zero del AS5600 + source) recibida via MSG_CALIB.
 * El Pico es autoritativo: persiste en su flash y notifica al ESP32 al boot,
 * tras cada do_zero, y bajo demanda (REQ_CALIB).
 *   g_encoder_raw_zero      — 0-4095, raw del AS5600 que define el cero. 0 default.
 *   g_encoder_calib_source  — 0=BTN, 1=SER, 0xFF=NONE (sin calibrar).
 *   g_encoder_calib_valid   — 1 si se recibió MSG_CALIB al menos una vez. 0 default.
 */
extern _Atomic int g_encoder_raw_zero;
extern _Atomic int g_encoder_calib_source;
extern _Atomic int g_encoder_calib_valid;

/*
 * Inicializa los UART definidos en NODE_CONFIG para los nodos activos.
 * Llamar una vez en app_main() antes de lanzar pico_encoder_task.
 */
void pico_encoder_init(void);

/*
 * Tarea FreeRTOS: leer frames del Pico, actualizar g_encoder_steps
 * y g_encoder_connected, y enviar configuración al detectar conexión.
 * Pinear a Core 0 (junto con uros_task).
 *   xTaskCreatePinnedToCore(pico_encoder_task, "PicoEncTask",
 *                           4096, NULL, 5, NULL, 0);
 */
void pico_encoder_task(void *pvParameters);

/*
 * Flag de zeroing pendiente. Activo (=1) desde que se emite CMD_ZERO serial
 * hasta que el Pico responde con EVT_ZERO_SER. Mientras esté activo,
 * pico_encoder_task ignora los frames POS para que g_encoder_steps quede a 0.
 * Escrito por uros.c (cb_request CMD_SYNC). Leído/limpiado por pico_encoder_task.
 */
extern _Atomic int g_zeroing_pending;

/*
 * Envía CMD_ZERO a todos los nodos activos.
 * Llamar desde cb_sync() cuando se declara un nuevo origen del sistema.
 * El Pico responde con EVT_ZERO_SER confirmando el zero virtual.
 */
void pico_encoder_send_zero(void);

/*
 * Solicita al Pico una lectura fresca del AS5600 (envía MSG_REQ_STATUS).
 * El Pico responde con MSG_STATUS que actualiza g_encoder_agc/mag/flags.
 * Llamado por cb_srv_refresh para asegurar que el operario reciba siempre
 * el estado actual del imán al pedir STATUS, no valores cacheados.
 */
void pico_encoder_send_req_status(void);
