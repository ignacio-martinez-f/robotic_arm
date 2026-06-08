#pragma once

/* UDP magic-packet listener para reset remoto del firmware.
 *
 * Levanta una task FreeRTOS independiente de micro-ROS que escucha UDP en
 * RESET_LISTENER_PORT. Si recibe un datagrama cuyo payload empieza con
 * MAGIC ("RESET_NEMA_P4"), llama esp_restart() con un delay de 200ms.
 *
 * Independencia: no depende del agente XRCE ni de la sesión micro-ROS.
 * Sigue funcionando aunque uros esté en reconnect loop o haya perdido el
 * agente — única condición es que WiFi + lwip estén up.
 *
 * Llamar wifi_reset_listener_start() en app_main DESPUÉS de wifi_init_ap()
 * (cuando el SoftAP está activo).
 *
 * Disparador externo (CLI o desde el system_watchdog vía reset_p4.sh):
 *   echo -n "RESET_NEMA_P4" | nc -u -w1 192.168.4.1 9999
 *
 * En modo SoftAP el IP del P4 es fijo en 192.168.4.1 (default esp_netif AP),
 * a diferencia de la variante STA donde dependía del DHCP del AP externo.
 */
void wifi_reset_listener_start(void);
