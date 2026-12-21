# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
Operator-facing text tables (English and Spanish) for the test bench.

One table shared by the GUI and by the nodes that publish operator events, so
every text exists in both languages in one place. The active language is the
system_config value ui.language, read once at start-up by read_language().
English is the default and the fallback for any missing key. Callers wrap a
text with tr(lang, key); texts with run-time values keep their format fields
({t:+.1f}, {secs:.0f}) and the caller fills them in.

The Spanish values are the operator's language (R3 of the conventions); the
comments stay in English.
"""

import json

import rclpy

# Language codes the tables define.
LANGUAGES = ('en', 'es')

# Texts by language, then by key. Both languages carry the same keys.
STRINGS = {
    'en': {
        # ---- GUI chrome ----
        'win_title': 'Control Panel',
        'hdr_safety': 'SAFETY',
        'hdr_status': 'STATUS',
        'hdr_gamepad': 'GAMEPAD',
        'hdr_motor': 'MOTOR',
        'hdr_manual': 'MANUAL CONTROL',
        'hdr_log': 'LOG',
        'banner_operational': '  ● SYSTEM OPERATIONAL',
        'banner_estop': '  ■ ESTOP ACTIVE — PRESS TO RELEASE',
        'banner_paused': '  ⏸ PAUSED — PLAY TO RESUME',
        'btn_estop': '■  ESTOP',
        'btn_play': '▶  PLAY',
        'btn_ccw': '◄  CCW',
        'btn_cw': 'CW  ►',
        'btn_home': '⌂ HOME',
        'btn_zero': '⊙ ZERO',
        'btn_status': '? STATUS',
        'btn_go': 'Go',
        'lbl_angle': '  Angle:',
        'ph_degrees': 'degrees',
        # ---- status labels ----
        'st_gamepad': 'Gamepad',
        'st_motor': 'Motor',
        'st_encoder': 'Encoder',
        'st_ok': 'OK',
        'st_disconnected': 'Disconnected',
        'mag_ok': 'Magnet OK',
        'mag_weak': 'Weak',
        'mag_strong': 'Strong',
        'mag_none': 'No magnet',
        'lbl_controller': 'Controller',
        'lbl_mode': 'mode',
        'lbl_profile': 'Profile',
        'lbl_stick': 'Stick',
        'lbl_dpad': 'D-Pad',
        'lbl_vel': 'Vel',
        'zone_deadzone': '— deadzone',
        'mtr_current': 'Current',
        'mtr_target': 'Target',
        'mtr_error': 'Error',
        'link_down': 'DOWN',
        # ---- GUI local log lines ----
        'log_started': (
            'System started (GUI is a pure View; the joystick is handled by input_router).'
        ),
        'log_invalid_input': 'Invalid input — enter a number in degrees.',
        'log_motor_disc': 'Motor / ESP32 disconnected.',
        'log_mc_disc': 'motion_controller disconnected.',
        'log_gamepad_conn': 'Gamepad connected.',
        'log_motor_conn': 'Motor / ESP32 connected.',
        'log_mc_conn': 'motion_controller connected.',
        # ---- motion_controller events ----
        'ev_incr_reject_pos': (
            'Increment {d:+.1f}° rejected: motor past the limit +{lim:.1f}° (cur={cur:+.1f}°), '
            'only returning to range is allowed'
        ),
        'ev_incr_reject_neg': (
            'Increment {d:+.1f}° rejected: motor past the limit {lim:.1f}° (cur={cur:+.1f}°), '
            'only returning to range is allowed'
        ),
        'ev_incr_target': 'Increment {d:+.1f}° → target {t:+.1f}°',
        'ev_estop_engaged': 'ESTOP engaged',
        'ev_estop_released': 'ESTOP released — now PAUSED (PLAY or new cmd to resume)',
        'ev_play_resume': 'PLAY — resuming to {t:+.1f}°',
        'ev_play_at_target': 'PLAY — already at target',
        'ev_pause_anchored': 'PAUSE — anchored at {cur:+.1f}° (previous target {prev:+.1f}°)',
        'ev_zero': 'ZERO — encoder reset to 0°',
        'ev_move_started': 'Move started: target {t:+.1f}° (dist {dist:.1f}°)',
        'ev_move_done': 'Move {reason}: pos {pos:+.1f}° in {secs:.2f}s',
        'reason_completed': 'completed',
        'reason_timeout': 'timeout',
        'reason_canceled': 'canceled',
        'reason_preempted': 'preempted',
        'reason_estop': 'estop',
        'reason_paused': 'paused',
        'reason_unknown': 'unknown',
        # ---- system_watchdog events + STATUS line ----
        'wd_syncing': 'Syncing with the firmware...',
        'wd_conn_ok': 'Connection successful — {secs:.2f}s',
        'wd_link_lost': 'Link lost — waiting up to {secs:.0f}s for self-recovery...',
        'wd_link_recovered': 'Link recovered',
        'wd_link_recov_reset': 'Link recovered after reset #{n} ({secs:.1f}s)',
        'wd_auto_reconnect': 'Automatic reconnect #{n} (reset_p4.sh {transport})',
        'wd_reset_notfound': 'ERROR: reset_p4.sh not found — aborting reconnect',
        'wd_reconnect_failed': (
            'Reconnect #{n} failed after {secs:.0f}s — will retry if link stays DOWN'
        ),
        'wd_status': 'STATUS — Motor:{mot}  Enc:{enc}  Magnet:{mag}  AGC={agc}',
        'wd_mag_ok': 'OK',
        'wd_mag_weak': 'too weak',
        'wd_mag_strong': 'too strong',
        'wd_mag_none': 'not detected',
        'wd_enc_ok': 'OK',
        'wd_enc_disc': 'disconnected',
        'wd_mot_ok': 'OK',
        'wd_mot_reset': 'resetting',
    },
    'es': {
        # ---- GUI chrome ----
        'win_title': 'Panel de Control',
        'hdr_safety': 'SEGURIDAD',
        'hdr_status': 'ESTADO',
        'hdr_gamepad': 'MANDO',
        'hdr_motor': 'MOTOR',
        'hdr_manual': 'CONTROL MANUAL',
        'hdr_log': 'REGISTRO',
        'banner_operational': '  ● SISTEMA OPERATIVO',
        'banner_estop': '  ■ ESTOP ACTIVO — PRESIONAR PARA LIBERAR',
        'banner_paused': '  ⏸ EN PAUSA — PLAY PARA REANUDAR',
        'btn_estop': '■  ESTOP',
        'btn_play': '▶  PLAY',
        'btn_ccw': '◄  CCW',
        'btn_cw': 'CW  ►',
        'btn_home': '⌂ INICIO',
        'btn_zero': '⊙ CERO',
        'btn_status': '? ESTADO',
        'btn_go': 'Ir',
        'lbl_angle': '  Ángulo:',
        'ph_degrees': 'grados',
        # ---- status labels ----
        'st_gamepad': 'Mando',
        'st_motor': 'Motor',
        'st_encoder': 'Encoder',
        'st_ok': 'OK',
        'st_disconnected': 'Desconectado',
        'mag_ok': 'Imán OK',
        'mag_weak': 'Débil',
        'mag_strong': 'Fuerte',
        'mag_none': 'Sin imán',
        'lbl_controller': 'Controlador',
        'lbl_mode': 'modo',
        'lbl_profile': 'Perfil',
        'lbl_stick': 'Stick',
        'lbl_dpad': 'D-Pad',
        'lbl_vel': 'Vel',
        'zone_deadzone': '— zona muerta',
        'mtr_current': 'Actual',
        'mtr_target': 'Objetivo',
        'mtr_error': 'Error',
        'link_down': 'CAÍDO',
        # ---- GUI local log lines ----
        'log_started': 'Sistema iniciado (la GUI es solo Vista; el mando lo maneja input_router).',
        'log_invalid_input': 'Entrada inválida — ingrese un número en grados.',
        'log_motor_disc': 'Motor / ESP32 desconectado.',
        'log_mc_disc': 'motion_controller desconectado.',
        'log_gamepad_conn': 'Mando conectado.',
        'log_motor_conn': 'Motor / ESP32 conectado.',
        'log_mc_conn': 'motion_controller conectado.',
        # ---- motion_controller events ----
        'ev_incr_reject_pos': (
            'Incremento {d:+.1f}° rechazado: motor pasó el límite +{lim:.1f}° '
            '(actual={cur:+.1f}°), solo se permite volver al rango'
        ),
        'ev_incr_reject_neg': (
            'Incremento {d:+.1f}° rechazado: motor pasó el límite {lim:.1f}° '
            '(actual={cur:+.1f}°), solo se permite volver al rango'
        ),
        'ev_incr_target': 'Incremento {d:+.1f}° → objetivo {t:+.1f}°',
        'ev_estop_engaged': 'ESTOP activado',
        'ev_estop_released': (
            'ESTOP liberado — ahora EN PAUSA (PLAY o nuevo comando para reanudar)'
        ),
        'ev_play_resume': 'PLAY — reanudando a {t:+.1f}°',
        'ev_play_at_target': 'PLAY — ya en el objetivo',
        'ev_pause_anchored': 'PAUSA — fijado en {cur:+.1f}° (objetivo previo {prev:+.1f}°)',
        'ev_zero': 'CERO — encoder reiniciado a 0°',
        'ev_move_started': 'Movimiento iniciado: objetivo {t:+.1f}° (dist {dist:.1f}°)',
        'ev_move_done': 'Movimiento {reason}: pos {pos:+.1f}° en {secs:.2f}s',
        'reason_completed': 'completado',
        'reason_timeout': 'tiempo agotado',
        'reason_canceled': 'cancelado',
        'reason_preempted': 'interrumpido',
        'reason_estop': 'estop',
        'reason_paused': 'en pausa',
        'reason_unknown': 'desconocido',
        # ---- system_watchdog events + STATUS line ----
        'wd_syncing': 'Sincronizando con el firmware...',
        'wd_conn_ok': 'Conexión exitosa — {secs:.2f}s',
        'wd_link_lost': 'Enlace perdido — esperando hasta {secs:.0f}s para auto-recuperación...',
        'wd_link_recovered': 'Enlace recuperado',
        'wd_link_recov_reset': 'Enlace recuperado tras reset #{n} ({secs:.1f}s)',
        'wd_auto_reconnect': 'Reconexión automática #{n} (reset_p4.sh {transport})',
        'wd_reset_notfound': 'ERROR: reset_p4.sh no encontrado — abortando reconexión',
        'wd_reconnect_failed': (
            'Reconexión #{n} falló tras {secs:.0f}s — reintentará si el enlace sigue CAÍDO'
        ),
        'wd_status': 'ESTADO — Motor:{mot}  Enc:{enc}  Imán:{mag}  AGC={agc}',
        'wd_mag_ok': 'OK',
        'wd_mag_weak': 'muy débil',
        'wd_mag_strong': 'muy fuerte',
        'wd_mag_none': 'no detectado',
        'wd_enc_ok': 'OK',
        'wd_enc_disc': 'desconectado',
        'wd_mot_ok': 'OK',
        'wd_mot_reset': 'reseteando',
    },
}


def tr(lang, key):
    """Translate key into lang, falling back to English and then to the key itself."""
    table = STRINGS.get(lang) or STRINGS['en']
    if key in table:
        return table[key]
    return STRINGS['en'].get(key, key)


def read_language(node, timeout_s=2.0):
    """
    Read ui.language from system_config, or return 'en' if it is unavailable or invalid.

    Called once from a node's __init__, before its spin loop starts. It creates a
    short-lived /system_config/get client, waits up to timeout_s [s] for the service and
    spins the node until the reply arrives.
    """
    from nema_bench_interfaces.srv import GetConfig
    cli = node.create_client(GetConfig, '/system_config/get')
    if not cli.wait_for_service(timeout_sec=timeout_s):
        node.get_logger().warning('system_config unavailable; language -> en')
        return 'en'
    req = GetConfig.Request()
    req.category = 'ui'
    req.key = 'language'
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout_s)
    res = fut.result()
    lang = 'en'
    if res is not None and res.success:
        try:
            value = json.loads(res.value_json)
        except (ValueError, TypeError):
            value = 'en'
        if value in LANGUAGES:
            lang = value
    node.destroy_client(cli)
    return lang
