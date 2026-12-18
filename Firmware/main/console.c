#include "console.h"
#include "communication.h" // frame_cmd_t, cmd_id_t, frame_type_t, spi_set_pending_cmd, telem_print_info
#include "types.h"         // control_mode_t, pwm_mode_t
#include "uart_task.h"     // uart_send_frame
#include "bluetooth.h"     // bt_send_text, bt_send_frame

#include <string.h>
#include <strings.h>
#include <stdlib.h>
#include <ctype.h>
#include <stdio.h>
#include <stdarg.h>

#include "esp_log.h"

// Commands and answers shared by every link to the PC (UART0: uart_task.c, Bluetooth SPP: bluetooth.c). A line from
// any link becomes an SPI command frame; text answers and telemetry frames go to every link (the UART always, the
// Bluetooth when a client is connected).

static const char *TAG = "CONSOLE";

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
        console_printf("CMD_ERR: Unknown mode. Use open|cascade|ipi|idapbc\n");
        return false;
    }

    make_cmd(out, CMD_CTRL_MODE, 0, 0, (float)mode);
    return true;
}

/** "O none|kf|mkf" → CMD_OBSERVER */
static bool parse_o_command(const char *line, frame_cmd_t *out)
{
    if (line[0] != 'O' && line[0] != 'o')
        return false;
    line++;
    while (*line && isspace((unsigned char)*line))
        line++;

    observer_type_t obs;
    if (strcasecmp(line, "none") == 0)
        obs = OBS_NONE;
    else if (strcasecmp(line, "kf") == 0)
        obs = OBS_KF;
    else if (strcasecmp(line, "mkf") == 0)
        obs = OBS_MODEL_KF;
    else
    {
        console_printf("CMD_ERR: Unknown observer. Use none|kf|mkf\n");
        return false;
    }

    make_cmd(out, CMD_OBSERVER, 0, 0, (float)obs);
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
        console_printf("CMD_ERR: Invalid float for V command\n");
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
        console_printf("CMD_ERR: Invalid float for I command\n");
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

    console_printf("CMD_ERR: D requires 1 or 3 values\n");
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
        console_printf("CMD_ERR: G <mask>, mask 0..0x%x\n", (unsigned)TELEM_VALID_MASK);
        return false;
    }
    make_cmd(out, CMD_TELEM_MASK, 0, 0, (float)mask);
    return true;
}

// ─── Output to every link ─────────────────────────────────────────────────────

#define BT_TEXT_MAX 512 // longest text piece sent to Bluetooth in one go (an INFO line: TELEM_INFO_LINE_MAX)

static void bt_textv(const char *fmt, va_list ap)
{
    if (!bt_connected())
        return;
    char buf[BT_TEXT_MAX];
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    if (n > 0)
        bt_send_text((const uint8_t *)buf, n < (int)sizeof(buf) ? (size_t)n : sizeof(buf) - 1);
}

int console_printf(const char *fmt, ...)
{
    va_list ap, ap2;
    va_start(ap, fmt);
    va_copy(ap2, ap);
    int n = vprintf(fmt, ap); // stdout = UART0 (uart_task.c)
    bt_textv(fmt, ap2);
    va_end(ap2);
    va_end(ap);
    return n;
}

// ESP_LOGx lines (CMD_OK ...) to every link too
static int log_vprintf(const char *fmt, va_list ap)
{
    va_list ap2;
    va_copy(ap2, ap);
    int n = vprintf(fmt, ap);
    bt_textv(fmt, ap2);
    va_end(ap2);
    return n;
}

void console_init(void)
{
    esp_log_set_vprintf(log_vprintf);
}

void console_frame(const uint8_t *buf, size_t n)
{
    uart_send_frame(buf, n);
    bt_send_frame(buf, n);
}

// ─── One command line ─────────────────────────────────────────────────────────

void console_line(const char *line, link_id_t src)
{
    frame_cmd_t cmds[3];
    int count = 0;

    if (strcasecmp(line, "INFO") == 0) // before parse_i_command ("I <float>")
        telem_print_info();
    else if (line[0] == 'B' || line[0] == 'b') // the UART's baud: uart_task.c handles it before this
        console_printf("CMD_ERR: B only on the UART (link %d)\n", (int)src);
    else if (parse_g_command(line, &cmds[0]))
        count = 1;
    else if (parse_m_command(line, &cmds[0]))
        count = 1;
    else if (parse_o_command(line, &cmds[0]))
        count = 1;
    else if (parse_v_command(line, &cmds[0]))
        count = 1;
    else if (parse_i_command(line, &cmds[0]))
        count = 1;
    else if ((count = parse_d_command(line, cmds)) > 0)
        ;
    else if (line[0] == '?')
    {
        console_printf("Commands: M open|cascade|ipi|idapbc, O none|kf|mkf, V <f>, I <f>, "
                       "D <permille> | D <u> <v> <w>, G <mask>, B <baud> (UART only), INFO\n");
    }
    else
        ESP_LOGW(TAG, "CMD_ERR: Use M|O|V|I|D|G|B|INFO — type ? for help");

    for (int i = 0; i < count; i++)
    {
        spi_set_pending_cmd(&cmds[i]);
        ESP_LOGI(TAG, "CMD_OK: id=0x%02X idx=%u val=%.4f",
                 cmds[i].cmd_id, cmds[i].index, cmds[i].value);
    }
}
