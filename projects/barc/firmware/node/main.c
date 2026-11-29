/*
 * main.c - PCB-Nodo firmware (RP2040-Plus).
 *
 * Stage 1 of projects/barc/firmware/PLAN.md: the skeleton. main is empty on
 * purpose; Stage 4 brings in nodo_brazo's encoders, buttons, tilt and tool
 * outputs over the CAN protocol of common/can_protocol.h.
 */
#include "pico/stdlib.h"

#include "can_protocol.h"

int main(void)
{
    for (;;) {
        tight_loop_contents();
    }
}
