"""
i18n — GUI/operator string localization for the test bench.

Single source of translations (English + Spanish) shared by the GUI and the
event-emitting nodes. The active language is a system_config value (ui.language),
read at startup with read_language(); English is the default and the fallback for
any missing key. Callers wrap their literals with tr(lang, key); strings with
runtime values keep their f-string formatting around the translated word.
"""
import json

import rclpy

LANGUAGES = ("en", "es")

STRINGS = {
    "en": {
        # ---- GUI chrome ----
        "win_title":   "Control Panel",
        "hdr_safety":  "SAFETY",
        "hdr_status":  "STATUS",
        "hdr_gamepad": "GAMEPAD",
        "hdr_motor":   "MOTOR",
        "hdr_manual":  "MANUAL CONTROL",
        "hdr_log":     "LOG",
        "banner_operational": "  ● SYSTEM OPERATIONAL",
        "banner_estop":       "  ■ ESTOP ACTIVE — PRESS TO RELEASE",
        "banner_paused":      "  ⏸ PAUSED — PLAY TO RESUME",
        "btn_estop":  "■  ESTOP",
        "btn_play":   "▶  PLAY",
        "btn_ccw":    "◄  CCW",
        "btn_cw":     "CW  ►",
        "btn_home":   "⌂ HOME",
        "btn_zero":   "⊙ ZERO",
        "btn_status": "? STATUS",
        "btn_go":     "Go",
        "lbl_angle":  "  Angle:",
        "ph_degrees": "degrees",
        # ---- status labels ----
        "st_gamepad":      "Gamepad",
        "st_motor":        "Motor",
        "st_encoder":      "Encoder",
        "st_ok":           "OK",
        "st_disconnected": "Disconnected",
        "mag_ok":     "Magnet OK",
        "mag_weak":   "Weak",
        "mag_strong": "Strong",
        "mag_none":   "No magnet",
        "lbl_controller": "Controller",
        "lbl_mode":       "mode",
        "lbl_profile":    "Profile",
        "lbl_stick":      "Stick",
        "lbl_dpad":       "D-Pad",
        "lbl_vel":        "Vel",
        "zone_deadzone":  "— deadzone",
        "mtr_current":    "Current",
        "mtr_target":     "Target",
        "mtr_error":      "Error",
        "link_down":      "DOWN",
        # ---- GUI local log lines ----
        "log_started":      "System started (GUI is a pure View; the joystick is handled by input_router).",
        "log_invalid_input": "Invalid input — enter a number in degrees.",
        "log_motor_disc":   "Motor / ESP32 disconnected.",
        "log_mc_disc":      "motion_controller disconnected.",
        "log_gamepad_conn": "Gamepad connected.",
        "log_motor_conn":   "Motor / ESP32 connected.",
        "log_mc_conn":      "motion_controller connected.",
    },
    "es": {
        # ---- GUI chrome ----
        "win_title":   "Panel de Control",
        "hdr_safety":  "SEGURIDAD",
        "hdr_status":  "ESTADO",
        "hdr_gamepad": "MANDO",
        "hdr_motor":   "MOTOR",
        "hdr_manual":  "CONTROL MANUAL",
        "hdr_log":     "REGISTRO",
        "banner_operational": "  ● SISTEMA OPERATIVO",
        "banner_estop":       "  ■ ESTOP ACTIVO — PRESIONAR PARA LIBERAR",
        "banner_paused":      "  ⏸ EN PAUSA — PLAY PARA REANUDAR",
        "btn_estop":  "■  ESTOP",
        "btn_play":   "▶  PLAY",
        "btn_ccw":    "◄  CCW",
        "btn_cw":     "CW  ►",
        "btn_home":   "⌂ INICIO",
        "btn_zero":   "⊙ CERO",
        "btn_status": "? ESTADO",
        "btn_go":     "Ir",
        "lbl_angle":  "  Ángulo:",
        "ph_degrees": "grados",
        # ---- status labels ----
        "st_gamepad":      "Mando",
        "st_motor":        "Motor",
        "st_encoder":      "Encoder",
        "st_ok":           "OK",
        "st_disconnected": "Desconectado",
        "mag_ok":     "Imán OK",
        "mag_weak":   "Débil",
        "mag_strong": "Fuerte",
        "mag_none":   "Sin imán",
        "lbl_controller": "Controlador",
        "lbl_mode":       "modo",
        "lbl_profile":    "Perfil",
        "lbl_stick":      "Stick",
        "lbl_dpad":       "D-Pad",
        "lbl_vel":        "Vel",
        "zone_deadzone":  "— zona muerta",
        "mtr_current":    "Actual",
        "mtr_target":     "Objetivo",
        "mtr_error":      "Error",
        "link_down":      "CAÍDO",
        # ---- GUI local log lines ----
        "log_started":      "Sistema iniciado (la GUI es solo Vista; el mando lo maneja input_router).",
        "log_invalid_input": "Entrada inválida — ingrese un número en grados.",
        "log_motor_disc":   "Motor / ESP32 desconectado.",
        "log_mc_disc":      "motion_controller desconectado.",
        "log_gamepad_conn": "Mando conectado.",
        "log_motor_conn":   "Motor / ESP32 conectado.",
        "log_mc_conn":      "motion_controller conectado.",
    },
}


def tr(lang, key):
    """Translate key into lang; fall back to English, then to the key itself."""
    table = STRINGS.get(lang) or STRINGS["en"]
    if key in table:
        return table[key]
    return STRINGS["en"].get(key, key)


def read_language(node, timeout_s=2.0):
    """Read ui.language from system_config. Returns 'en' if unavailable/invalid.

    Creates a short-lived /system_config/get client; safe to call from a node's
    __init__ before its main spin loop starts.
    """
    from nema_bench_interfaces.srv import GetConfig
    cli = node.create_client(GetConfig, "/system_config/get")
    if not cli.wait_for_service(timeout_sec=timeout_s):
        node.get_logger().warning("system_config unavailable; language -> en")
        return "en"
    req = GetConfig.Request()
    req.category = "ui"
    req.key = "language"
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout_s)
    res = fut.result()
    lang = "en"
    if res is not None and res.success:
        try:
            value = json.loads(res.value_json)
        except (ValueError, TypeError):
            value = "en"
        if value in LANGUAGES:
            lang = value
    node.destroy_client(cli)
    return lang
