#include "uart_task.h"
#include "console.h" // console_line, console_printf

#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#include "driver/uart.h"
#include "esp_vfs_dev.h"
#include "esp_log.h"

// UART0 link to the PC (USB): the commands go to console.c, the telemetry frames come from communication.c
// (console_frame -> uart_send_frame). The Bluetooth link is bluetooth.c.

static const char *TAG = "UART_TASK";

#define U UART_NUM_0

// UART0 TX ring buffer (installed below). A frame is sent only if it fits with UART_TEXT_RESERVE bytes to spare, so
// command answers and the INFO text still get through when the frames fill the link; frames that don't fit are
// dropped (the PC sees the gap in seq).
#define UART_TX_BUF 4096
#define UART_TEXT_RESERVE 1024

void uart_send_frame(const uint8_t *buf, size_t n)
{
    size_t free_bytes = 0;
    if (!uart_is_driver_installed(U) ||
        uart_get_tx_buffer_free_size(U, &free_bytes) != ESP_OK ||
        free_bytes < n + UART_TEXT_RESERVE)
        return;
    uart_write_bytes(U, (const char *)buf, n);
}

/**
 * "B <baud>": UART0 baud (this ESP32 only; telemetry needs ~921600 for every control period). Answers at the old
 * baud, then switches. Back to 115200 at reset.
 */
static bool handle_b_command(const char *line)
{
    if (line[0] != 'B' && line[0] != 'b')
        return false;
    char *end = NULL;
    unsigned long baud = strtoul(line + 1, &end, 10);
    if (end == line + 1 || baud < 9600 || baud > 5000000)
    {
        console_printf("CMD_ERR: B <baud>, 9600..5000000\n");
        return true;
    }
    console_printf("CMD_OK: baud=%lu\n", baud);
    uart_wait_tx_done(U, pdMS_TO_TICKS(500));
    uart_set_baudrate(U, baud);
    return true;
}

// ─── Task ─────────────────────────────────────────────────────────────────────

void uart_task(void *arg)
{
    (void)arg;

    uart_config_t cfg = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_APB,
    };

    ESP_ERROR_CHECK(uart_param_config(U, &cfg));
    // TX buffer for the binary telemetry (uart_send_frame); printf / ESP_LOG through the driver too, so that text and
    // frames don't mix inside a write
    ESP_ERROR_CHECK(uart_driver_install(U, 1024, UART_TX_BUF, 0, NULL, 0));
    esp_vfs_dev_uart_use_driver(U);

    ESP_LOGI(TAG, "Console ready. Commands:");
    ESP_LOGI(TAG, "  M open|cascade|ipi|idapbc — control mode");
    ESP_LOGI(TAG, "  V <float>              — Vout reference");
    ESP_LOGI(TAG, "  I <float>              — IL reference");
    ESP_LOGI(TAG, "  D <float>              — all phases duty (permille; low IGBT, Buck: high IGBT)");
    ESP_LOGI(TAG, "  D <f0> <f1> <f2>       — per-phase duty");
    ESP_LOGI(TAG, "  G <mask>               — telemetry groups");
    ESP_LOGI(TAG, "  B <baud>               — UART baud");
    ESP_LOGI(TAG, "  INFO                   — telemetry frame layout");

    char line[128];
    int idx = 0;

    while (1)
    {
        uint8_t ch;
        if (uart_read_bytes(U, &ch, 1, pdMS_TO_TICKS(100)) <= 0)
            continue;

        if (ch == '\r' || ch == '\n')
        {
            if (idx == 0)
                continue;
            line[idx] = '\0';
            idx = 0;
            if (!handle_b_command(line))
                console_line(line, LINK_UART);
            continue;
        }

        if (ch == 0x08 || ch == 0x7F)
        {
            if (idx > 0)
                idx--;
            continue;
        }

        if (idx < (int)sizeof(line) - 1)
            line[idx++] = (char)ch;
        else
        {
            ESP_LOGW(TAG, "Line buffer overflow, resetting");
            idx = 0;
        }
    }
}
