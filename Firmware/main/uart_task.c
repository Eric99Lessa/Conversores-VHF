#include "uart_task.h"
#include "communication.h" // frame_cmd_t, cmd_id_t, frame_type_t
#include "types.h"         // control_mode_t, pwm_mode_t

#include <string.h>
#include <strings.h>
#include <stdlib.h>
#include <ctype.h>
#include <stdio.h>

#include "driver/uart.h"
#include "esp_vfs_dev.h"
#include "esp_log.h"

static const char *TAG = "UART_TASK";

// ─── Frame builder ────────────────────────────────────────────────────────────

static void make_cmd(frame_cmd_t *f, cmd_id_t id, uint8_t idx, uint8_t idx2, float value)
{
    memset(f, 0, sizeof(*f));
    f->header.magic = FRAME_MAGIC;
    f->header.type = FRAME_TYPE_CMD;
    f->header.version = FRAME_VERSION;
    f->cmd_id = (uint8_t)id;
    f->index = idx;
    f->index2 = idx2;
    f->value = value;
    // CRC is finalised inside spi_set_pending_cmd()
}

// ─── Command parsers ──────────────────────────────────────────────────────────

/** "M open|cascade|ipi|idapbc" → CMD_CTRL_MODE */
static bool parse_m_command(const char *line, frame_cmd_t *out)
{
    while (*line && isspace((unsigned char)*line))
        line++;
    if (*line != 'M' && *line != 'm')
        return false;
    line++;
    while (*line && isspace((unsigned char)*line))
        line++;
    if (!*line)
        return false;

    control_mode_t mode;
    if (strncasecmp(line, "open", 4) == 0)
        mode = CTRL_OPEN;
    else if (strncasecmp(line, "cascade", 7) == 0)
        mode = CTRL_CASCADE;
    else if (strncasecmp(line, "ipi", 3) == 0)
        mode = CTRL_FBLIN;
    else if (strncasecmp(line, "idapbc", 6) == 0)
        mode = CTRL_FBLIN;
    else
    {
        printf("CMD_ERR: Unknown mode. Use open|cascade|ipi|idapbc\n");
        return false;
    }

    make_cmd(out, CMD_CTRL_MODE, 0, 0, (float)mode);
    return true;
}

/** "V <float>" → CMD_VOUT_REF */
static bool parse_v_command(const char *line, frame_cmd_t *out)
{
    while (*line && isspace((unsigned char)*line))
        line++;
    if (*line != 'V' && *line != 'v')
        return false;
    line++;
    while (*line && isspace((unsigned char)*line))
        line++;
    if (!*line)
        return false;

    char *end = NULL;
    float val = strtof(line, &end);
    if (end == line)
    {
        printf("CMD_ERR: Invalid float for V command\n");
        return false;
    }

    make_cmd(out, CMD_VOUT_REF, 0, 0, val);
    return true;
}

/** "I <float>" → CMD_IL_REF */
static bool parse_i_command(const char *line, frame_cmd_t *out)
{
    while (*line && isspace((unsigned char)*line))
        line++;
    if (*line != 'I' && *line != 'i')
        return false;
    line++;
    while (*line && isspace((unsigned char)*line))
        line++;
    if (!*line)
        return false;

    char *end = NULL;
    float val = strtof(line, &end);
    if (end == line)
    {
        printf("CMD_ERR: Invalid float for I command\n");
        return false;
    }

    make_cmd(out, CMD_IL_REF, 0, 0, val);
    return true;
}

/**
 * "D <float>"           → CMD_DUTY, index=0xFF (all phases)
 * "D <f0> <f1> <f2>"   → CMD_DUTY, index=0/1/2 (per-phase, queued individually)
 * Returns number of frames written into out[] (1 or 3), or 0 on error.
 */
static int parse_d_command(const char *line, frame_cmd_t out[3])
{
    while (*line && isspace((unsigned char)*line))
        line++;
    if (*line != 'D' && *line != 'd')
        return 0;
    line++;
    while (*line && isspace((unsigned char)*line))
        line++;
    if (!*line)
        return 0;

    float vals[3];
    int n = 0;
    const char *p = line;
    while (n < 3 && *p)
    {
        char *end;
        float v = strtof(p, &end);
        if (end == p)
            break;
        vals[n++] = v;
        p = end;
        while (*p && isspace((unsigned char)*p))
            p++;
    }

    for (int i = 0; i < n; i++)
    {
        float d = vals[i] / 1000.0f; // permille -> fraction
        if (d < DUTY_MIN)
            d = DUTY_MIN;
        if (d > DUTY_MAX)
            d = DUTY_MAX;
        vals[i] = d;
    }

    if (n == 1)
    {
        make_cmd(&out[0], CMD_DUTY, 0xFF, 0, vals[0]);
        return 1;
    }
    else if (n == 3)
    {
        for (int i = 0; i < 3; i++)
            make_cmd(&out[i], CMD_DUTY, (uint8_t)i, 0, vals[i]);
        return 3;
    }

    printf("CMD_ERR: D requires 1 or 3 values\n");
    return 0;
}

/** "G <mask>" → CMD_TELEM_MASK: telemetry groups (bit i = group i, communication.h telem_group_t) */
static bool parse_g_command(const char *line, frame_cmd_t *out)
{
    if (line[0] != 'G' && line[0] != 'g')
        return false;
    char *end = NULL;
    unsigned long mask = strtoul(line + 1, &end, 0);
    if (end == line + 1 || mask > TELEM_VALID_MASK)
    {
        printf("CMD_ERR: G <mask>, mask 0..0x%x\n", (unsigned)TELEM_VALID_MASK);
        return false;
    }
    make_cmd(out, CMD_TELEM_MASK, 0, 0, (float)mask);
    return true;
}

/**
 * "B <baud>": UART0 baud (this ESP32 only; telemetry needs ~921600 for every control period). Answers at the old
 * baud, then switches. Back to 115200 at reset.
 */
static bool handle_b_command(uart_port_t U, const char *line)
{
    if (line[0] != 'B' && line[0] != 'b')
        return false;
    char *end = NULL;
    unsigned long baud = strtoul(line + 1, &end, 10);
    if (end == line + 1 || baud < 9600 || baud > 5000000)
    {
        printf("CMD_ERR: B <baud>, 9600..5000000\n");
        return true;
    }
    printf("CMD_OK: baud=%lu\n", baud);
    uart_wait_tx_done(U, pdMS_TO_TICKS(500));
    uart_set_baudrate(U, baud);
    return true;
}

// ─── Task ─────────────────────────────────────────────────────────────────────

void uart_task(void *arg)
{
    (void)arg;

    const uart_port_t U = UART_NUM_0;

    uart_config_t cfg = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_APB,
    };

    ESP_ERROR_CHECK(uart_param_config(U, &cfg));
    // TX buffer for the binary telemetry (communication.c uart_forward); printf / ESP_LOG through the driver too, so
    // that text and frames don't mix inside a write
    ESP_ERROR_CHECK(uart_driver_install(U, 1024, 4096, 0, NULL, 0));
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

            frame_cmd_t cmds[3];
            int count = 0;

            if (strcasecmp(line, "INFO") == 0) // before parse_i_command ("I <float>")
                telem_print_info();
            else if (handle_b_command(U, line))
                ;
            else if (parse_g_command(line, &cmds[0]))
                count = 1;
            else if (parse_m_command(line, &cmds[0]))
                count = 1;
            else if (parse_v_command(line, &cmds[0]))
                count = 1;
            else if (parse_i_command(line, &cmds[0]))
                count = 1;
            else if ((count = parse_d_command(line, cmds)) > 0)
                ;
            else if (line[0] == '?')
            {
                printf("Commands: M open|cascade|ipi|idapbc, V <f>, I <f>, "
                       "D <permille> | D <u> <v> <w>, G <mask>, B <baud>, INFO\n");
            }
            else
                ESP_LOGW(TAG, "CMD_ERR: Use M|V|I|D|G|B|INFO — type ? for help");

            for (int i = 0; i < count; i++)
            {
                spi_set_pending_cmd(&cmds[i]);
                ESP_LOGI(TAG, "CMD_OK: id=0x%02X idx=%u val=%.4f",
                         cmds[i].cmd_id, cmds[i].index, cmds[i].value);
            }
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