#pragma once

/**
 * FreeRTOS task: reads commands from UART0 and forwards them via
 * spi_set_pending_cmd().
 *
 * Supported commands (case-insensitive):
 *   M open|cascade|idapbc   — set control mode
 *   V <float>                — set Vout reference
 *   I <float>                — set IL reference
 *   D <float>                — set all phases duty (0-1000 permille)
 *   D <f0> <f1> <f2>         — set per-phase duty (queued individually)
 *   G <mask>                 — telemetry groups sent (communication.h telem_group_t)
 *   B <baud>                 — UART0 baud (this ESP32)
 *   INFO                     — print the telemetry frame layout
 */
void uart_task(void *arg);