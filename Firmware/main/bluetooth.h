#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "config.h" // COMMS_MODE, BT_DEVICE_NAME, BT_PIN

// Bluetooth Classic SPP link to the PC (communication ESP32 only): the same commands and telemetry as UART0
// (console.c). The control ESP32 has no Bluetooth: it only gives the controller's reserved memory back.

#if COMMS_MODE == COMMS_MODE_ON
/** Starts the controller (BR/EDR), Bluedroid and the SPP server; pairing with the fixed PIN BT_PIN. */
void bt_start(void);
/** True while a client is connected. */
bool bt_connected(void);
/** Text to the client (dropped when the TX buffer is full). */
void bt_send_text(const uint8_t *buf, size_t n);
/** One telemetry frame to the client, dropped unless it fits with the text reserve to spare. */
void bt_send_frame(const uint8_t *buf, size_t n);
#else
/** Control ESP32: the Bluetooth controller's memory back to the heap (the radio is never started). */
void bt_release_memory(void);
static inline bool bt_connected(void) { return false; }
static inline void bt_send_text(const uint8_t *buf, size_t n) { (void)buf; (void)n; }
static inline void bt_send_frame(const uint8_t *buf, size_t n) { (void)buf; (void)n; }
#endif
