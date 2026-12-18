#pragma once

#include <stddef.h>
#include <stdint.h>

// Commands and answers shared by the links to the PC (uart_task.c, bluetooth.c)

typedef enum
{
    LINK_UART = 0,
    LINK_BT,
} link_id_t;

/** ESP_LOGx output to every link (call once, at start). */
void console_init(void);

/** One command line from a link: M, V, I, D, G, INFO, ? (B: UART only, uart_task.c). */
void console_line(const char *line, link_id_t src);

/** Text to every link (UART0 through stdout, Bluetooth when connected). */
int console_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/** One telemetry frame to every link; each link drops it when its buffer lacks room. */
void console_frame(const uint8_t *buf, size_t n);
