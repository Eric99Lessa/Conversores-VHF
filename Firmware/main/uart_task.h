#pragma once

#include <stddef.h>
#include <stdint.h>

/**
 * UART0 link to the PC (communication ESP32). FreeRTOS task: reads command lines from UART0 and hands them to
 * console_line() (console.c, shared with the Bluetooth link, bluetooth.c).
 *
 * Commands (case-insensitive, console.c):
 *   M open|cascade|ipi|idapbc — set control mode
 *   O none|kf|mkf — set observer (measurements, model-free KF, model-based KF)
 *   V <float>                — set Vout reference
 *   I <float>                — set IL reference
 *   D <float>                — set all phases duty (0-1000 permille)
 *   D <f0> <f1> <f2>         — set per-phase duty (queued individually)
 *   G <mask>                 — telemetry groups sent (communication.h telem_group_t)
 *   INFO                     — print the telemetry frame layout
 * UART only (here):
 *   B <baud>                 — UART0 baud (this ESP32)
 */
void uart_task(void *arg);

/** One telemetry frame to UART0, dropped when the TX buffer lacks room for it plus the text reserve. */
void uart_send_frame(const uint8_t *buf, size_t n);
