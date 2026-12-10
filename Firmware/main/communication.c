#include "communication.h"
#include "esp_log.h"
#include "esp_crc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include <string.h>
#include <math.h>
#include <inttypes.h>
#include <stdio.h>
#include "driver/spi_master.h"
#include "driver/spi_slave.h"
#include "esp_heap_caps.h"

// SPI transfers: the slave queues the longest frame; the master clocks only the current frame's length (multiple of 4
// bytes for the DMA), and at least a command frame.
#define XFER_ROUND(n) (((n) + 3u) & ~3u)
#define SPI_XFER_BYTES XFER_ROUND(TELEM_FRAME_MAX)

#if COMMS_MODE == COMMS_MODE_ON
#define TAG_SPI "SPI_MASTER"
#else
#define TAG_SPI "SPI_SLAVE"
#endif

// ── Telemetry groups ─────────────────────────────────────────────────────────
// One column per float of telem_values_t, same order. Each column goes into the frame as raw = round(value / scale)
// (saturated to the type) or as float32. Scales: LSB of each value type (task_plan.md #39).
#define TS_I 0.005f                         // A: +-163 A
#define TS_V 0.01f                          // V: +-327 V
#define TS_DOT 0.5f                         // A/s, V/s: +-16 kA/s, kV/s
#define TS_DUTY 1e-4f                       // fraction
#define TS_TICK (1.0f / PWM_PERIOD_TICKS)   // MCPWM ticks -> fraction of the period
#define TS_RL 1e-4f                         // Ohm (RL_MAX 1)
#define TS_VD 1e-4f                         // V (VD_MAX 2)
#define TS_G 1e-4f                          // S (G_LOAD_MAX 2)
#define TS_INT 1e-4f                        // A s: +-3.3 A s
#define TS_ADC 0.125f                       // ADC counts (mean of ADC_SAMPLES_PER_CH)

typedef enum
{
    TT_U8,
    TT_U16,
    TT_I16,
    TT_F32
} telem_type_t;

static const uint8_t telem_type_size[] = {1, 2, 2, 4};
static const char *const telem_type_name[] = {"u8", "u16", "i16", "f32"};

typedef struct
{
    const char *name;
    uint8_t type;
    float scale;
} telem_col_t;

typedef struct
{
    const char *name;
    uint8_t count; // columns
} telem_group_desc_t;

_Static_assert(SIG_COUNT == 6 && PHASES_COUNT == 3 && PARAMS_SYS_COUNT == 2 && PARAMS_LOAD_COUNT == 2,
               "telem_cols lists the signals, phases and parameters one by one");

// Signals in adc_signal_t order
#define SIG_COLS(p, t, sI, sV) \
    {p "IL1", t, sI}, {p "IL2", t, sI}, {p "IL3", t, sI}, {p "V_LV", t, sV}, {p "V_HV", t, sV}, {p "I_HV", t, sI}
#define PH_COLS(p, t, s) {p "U", t, s}, {p "V", t, s}, {p "W", t, s}

static const telem_col_t telem_cols[] = {
    // G0
    {"state", TT_U8, 1.0f},
    {"t_exec_us", TT_U16, 1.0f},
    {"t_period_us", TT_U16, 1.0f},
    SIG_COLS("z_", TT_I16, TS_I, TS_V),                                  // G1
    SIG_COLS("x_", TT_I16, TS_I, TS_V),                                  // G2
    {"IL_ref", TT_I16, TS_I},                                            // G3
    PH_COLS("d_bot_", TT_U16, TS_TICK), PH_COLS("d_top_", TT_U16, TS_TICK), // G4
    PH_COLS("d_bot_ctrl_", TT_I16, TS_DUTY), PH_COLS("d_top_ctrl_", TT_I16, TS_DUTY), // G5
    PH_COLS("d_cmd_", TT_I16, TS_DUTY),                                  // G6
    SIG_COLS("x_pred_", TT_I16, TS_I, TS_V),                             // G7
    SIG_COLS("x_dot_", TT_I16, TS_DOT, TS_DOT),                          // G8
    {"x_dot_model_IL1", TT_I16, TS_DOT}, {"x_dot_model_IL2", TT_I16, TS_DOT}, {"x_dot_model_IL3", TT_I16, TS_DOT},
    {"x_dot_model_Vc", TT_I16, TS_DOT},                                  // G9 (Vc: V_HV, V_LV in Buck)
    {"RL_U", TT_I16, TS_RL}, {"VD_U", TT_I16, TS_VD}, {"RL_V", TT_I16, TS_RL}, {"VD_V", TT_I16, TS_VD},
    {"RL_W", TT_I16, TS_RL}, {"VD_W", TT_I16, TS_VD},                    // G10
    {"G_load", TT_I16, TS_G}, {"IDC_load", TT_I16, TS_I},                // G11
    PH_COLS("err_I_", TT_I16, TS_I), PH_COLS("int_err_I_", TT_I16, TS_INT), // G12
#if IL_OUT_MEAS == IL_OUT_WITH_SENSOR                                    // G13
    SIG_COLS("adc_", TT_U16, TS_ADC, TS_ADC),
#else
    {"adc_IL1", TT_U16, TS_ADC}, {"adc_IL2", TT_U16, TS_ADC}, {"adc_IL3", TT_U16, TS_ADC},
    {"adc_V_LV", TT_U16, TS_ADC}, {"adc_V_HV", TT_U16, TS_ADC},
#endif
    SIG_COLS("p11_", TT_F32, 1.0f, 1.0f), SIG_COLS("p12_", TT_F32, 1.0f, 1.0f), SIG_COLS("p22_", TT_F32, 1.0f, 1.0f), // G14
};

static const telem_group_desc_t telem_groups[TG_COUNT] = {
    [TG_STATE] = {"state", 3},
    [TG_Z] = {"z", SIG_COUNT},
    [TG_X] = {"x", SIG_COUNT},
    [TG_IL_REF] = {"IL_ref", 1},
    [TG_DUTY] = {"duty", 2 * PHASES_COUNT},
    [TG_DUTY_CTRL] = {"duty_ctrl", 2 * PHASES_COUNT},
    [TG_D_CMD] = {"d_cmd", PHASES_COUNT},
    [TG_X_PRED] = {"x_pred", SIG_COUNT},
    [TG_X_DOT] = {"x_dot", SIG_COUNT},
    [TG_X_DOT_MODEL] = {"x_dot_model", PHASES_COUNT + 1},
    [TG_THETA_SYS] = {"theta_sys", PHASES_COUNT * PARAMS_SYS_COUNT},
    [TG_THETA_LOAD] = {"theta_load", PARAMS_LOAD_COUNT},
    [TG_ERR_I] = {"err_I", 2 * PHASES_COUNT},
    [TG_ADC_RAW] = {"adc_raw", Z_COUNT},
    [TG_KF_P] = {"kf_p", 3 * SIG_COUNT},
};

#define TELEM_COLS (sizeof(telem_cols) / sizeof(telem_cols[0]))
_Static_assert(sizeof(telem_values_t) == TELEM_COLS * sizeof(float), "telem_cols must match telem_values_t");
_Static_assert(TG_COUNT <= 16, "the group mask is 16 bits");

size_t telem_frame_len(uint16_t mask)
{
    size_t n = TELEM_HEADER_BYTES + 2;
    int c = 0;
    for (int g = 0; g < TG_COUNT; g++)
        for (int k = 0; k < telem_groups[g].count; k++, c++)
            if (mask & (1u << g))
                n += telem_type_size[telem_cols[c].type];
    return n;
}

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static int32_t telem_quantize(float v, float scale, int32_t lo, int32_t hi)
{
    float r = roundf(v / scale);
    if (!(r >= lo)) // also NaN
        return lo;
    return r > hi ? hi : (int32_t)r;
}

size_t telem_encode(uint8_t *buf, const telem_snapshot_t *s, uint16_t mask)
{
    const float *v = (const float *)&s->v;
    uint8_t *p = buf + TELEM_HEADER_BYTES;
    int c = 0;

    put16(buf, FRAME_MAGIC);
    put16(buf + 2, s->seq);
    put16(buf + 4, mask);
    for (int g = 0; g < TG_COUNT; g++)
    {
        for (int k = 0; k < telem_groups[g].count; k++, c++)
        {
            if (!(mask & (1u << g)))
                continue;
            const telem_col_t *col = &telem_cols[c];
            switch (col->type)
            {
            case TT_U8:
                *p++ = (uint8_t)telem_quantize(v[c], col->scale, 0, UINT8_MAX);
                break;
            case TT_U16:
                put16(p, (uint16_t)telem_quantize(v[c], col->scale, 0, UINT16_MAX));
                p += 2;
                break;
            case TT_I16:
                put16(p, (uint16_t)(int16_t)telem_quantize(v[c], col->scale, INT16_MIN, INT16_MAX));
                p += 2;
                break;
            default:
                memcpy(p, &v[c], 4); // ESP32: little-endian
                p += 4;
                break;
            }
        }
    }
    put16(p, esp_crc16_le(0, buf, p - buf));
    return p + 2 - buf;
}

// Frame layout for the PC (telemetry_frame.py): TINFO, one TGROUP per group, TINFO_END
void telem_print_info(void)
{
    printf("TINFO,ver=%d,ctrl_hz=%d,pwm_hz=%d,period_ticks=%d,duty_min=%.4f,duty_max=%.4f,always=0x%x,vctrl=%d\n",
           FRAME_VERSION, CONTROL_RATE_HZ, PWM_FREQUENCY_HZ, PWM_PERIOD_TICKS, DUTY_MIN, DUTY_MAX,
           (unsigned)TELEM_ALWAYS_MASK, VOLTAGE_CTRL);
    int c = 0;
    for (int g = 0; g < TG_COUNT; g++)
    {
        printf("TGROUP,%d,%s", g, telem_groups[g].name);
        for (int k = 0; k < telem_groups[g].count; k++, c++)
            printf(",%s:%s:%.7g", telem_cols[c].name, telem_type_name[telem_cols[c].type], telem_cols[c].scale);
        printf("\n");
    }
    printf("TINFO_END\n");
}

// ── Control ESP32: publish, SPI slave ────────────────────────────────────────

void comm_publish_telemetry(task_params_t *params, uint16_t seq, const telem_values_t *v)
{
    taskENTER_CRITICAL(&params->telem_mux);
    params->telem.seq = seq;
    params->telem.v = *v;
    taskEXIT_CRITICAL(&params->telem_mux);
}

static uint16_t frame_crc16(const void *data, size_t len)
{
    return esp_crc16_le(0, (const uint8_t *)data, len);
}

static bool cmd_crc_ok(const frame_cmd_t *f)
{
    uint16_t expected = frame_crc16(f, sizeof(frame_cmd_t) - sizeof(f->crc16));
    return f->crc16 == expected;
}

static void build_read_frame(uint8_t *buf, task_params_t *params)
{
    telem_snapshot_t s;
    taskENTER_CRITICAL(&params->telem_mux);
    s = params->telem;
    taskEXIT_CRITICAL(&params->telem_mux);

    memset(buf, 0, SPI_XFER_BYTES);
    telem_encode(buf, &s, params->telem_mask | TELEM_ALWAYS_MASK);
}

static void process_cmd_frame(const frame_cmd_t *f, task_params_t *params)
{
    if (f->header.magic != FRAME_MAGIC)
        return;
    if (f->header.type != FRAME_TYPE_CMD)
        return;
    if (f->header.version != FRAME_VERSION)
        return;
    if (!cmd_crc_ok(f))
        return;

    taskENTER_CRITICAL(&params->telem_mux);
    switch ((cmd_id_t)f->cmd_id)
    {
    case CMD_CTRL_MODE:
        params->ctrl_mode = (uint8_t)f->value;
        break;
    case CMD_VOUT_REF:
        params->Vout_ref = f->value;
        break;
    case CMD_IL_REF:
        params->IL_ref = f->value;
        break;
    case CMD_DUTY:
        if (f->index == 0xFF)
        {
            for (int i = 0; i < PHASES_COUNT; i++)
                params->d_cmd[i] = f->value;
        }
        else if (f->index < PHASES_COUNT)
        {
            params->d_cmd[f->index] = f->value;
        }
        break;
    case CMD_TELEM_MASK:
        params->telem_mask = ((uint16_t)f->value & TELEM_VALID_MASK) | TELEM_ALWAYS_MASK;
        break;
    default:
        break;
    }
    taskEXIT_CRITICAL(&params->telem_mux);
}

static void spi_slave_init_simple(void)
{
    spi_bus_config_t buscfg = {
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = PIN_MISO,
        .sclk_io_num = PIN_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = SPI_XFER_BYTES,
    };

    spi_slave_interface_config_t slvcfg = {
        .mode = 0,
        .spics_io_num = PIN_CS,
        .queue_size = 2,
        .flags = 0,
    };

    gpio_set_pull_mode(PIN_MOSI, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(PIN_SCK, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(PIN_CS, GPIO_PULLUP_ONLY);

    ESP_ERROR_CHECK(spi_slave_initialize(VSPI_HOST, &buscfg, &slvcfg, SPI_DMA_CH_AUTO));

    ESP_LOGI(TAG_SPI, "SPI slave ready. XFER=%u CMD=%u", (unsigned)SPI_XFER_BYTES, (unsigned)sizeof(frame_cmd_t));
}

void spi_slave_task(void *arg)
{
    task_params_t *params = (task_params_t *)arg;
    configASSERT(telem_frame_len(TELEM_VALID_MASK) <= TELEM_FRAME_MAX);
    spi_slave_init_simple();

    uint8_t *tx[2], *rx[2];
    spi_slave_transaction_t t[2] = {0};
    for (int i = 0; i < 2; i++)
    {
        tx[i] = heap_caps_calloc(1, SPI_XFER_BYTES, MALLOC_CAP_DMA);
        rx[i] = heap_caps_calloc(1, SPI_XFER_BYTES, MALLOC_CAP_DMA);
        configASSERT(tx[i] && rx[i]);
        t[i].length = 8 * SPI_XFER_BYTES;
        t[i].tx_buffer = tx[i];
        t[i].rx_buffer = rx[i];
    }

    // Pre-queue both slots
    for (int i = 0; i < 2; i++)
    {
        build_read_frame(tx[i], params);
        ESP_ERROR_CHECK(spi_slave_queue_trans(VSPI_HOST, &t[i], portMAX_DELAY));
    }

    while (1)
    {
        // No logging here: it runs once per control period (UART0 is not even connected on this ESP32)
        spi_slave_transaction_t *done;
        esp_err_t err = spi_slave_get_trans_result(VSPI_HOST, &done, portMAX_DELAY);
        if (err != ESP_OK)
            continue;

        int i = (done == &t[0]) ? 0 : 1;

        // 1) process the received command (copy first, since we re-arm this slot)
        frame_cmd_t cmd;
        memcpy(&cmd, rx[i], sizeof(cmd));

        // 2) re-arm immediately with fresh telemetry
        build_read_frame(tx[i], params);
        memset(rx[i], 0, SPI_XFER_BYTES);
        spi_slave_queue_trans(VSPI_HOST, &t[i], portMAX_DELAY);

        process_cmd_frame(&cmd, params);
    }
}

// ── Communication ESP32: SPI master, UART forwarding ─────────────────────────

static spi_device_handle_t s_spi;

#define CMD_QUEUE_LEN 8
static QueueHandle_t s_cmd_queue = NULL;

// UART0 TX ring buffer (uart_task.c installs it). A frame is forwarded only if it fits with UART_TEXT_RESERVE bytes
// to spare, so command answers and the INFO text still get through when the frames fill the link; frames that don't
// fit are dropped (the PC sees the gap in seq).
#define UART_TEXT_RESERVE 1024

static void cmd_frame_finalize(frame_cmd_t *f)
{
    f->crc16 = frame_crc16(f, sizeof(*f) - sizeof(f->crc16));
}

static void spi_master_init(void)
{
    s_cmd_queue = xQueueCreate(CMD_QUEUE_LEN, sizeof(frame_cmd_t));
    configASSERT(s_cmd_queue);

    spi_bus_config_t buscfg = {
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = PIN_MISO,
        .sclk_io_num = PIN_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = SPI_XFER_BYTES,
    };

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 2 * 1000 * 1000, // 2 MHz: default frame (51 B) ~0.2 ms, every group (211 B) ~0.85 ms
        .mode = 0,
        .spics_io_num = PIN_CS,
        .queue_size = 1,
        .flags = 0,
    };

    ESP_ERROR_CHECK(spi_bus_initialize(VSPI_HOST, &buscfg, SPI_DMA_CH_AUTO));
    ESP_ERROR_CHECK(spi_bus_add_device(VSPI_HOST, &devcfg, &s_spi));

    ESP_LOGI(TAG_SPI, "SPI master ready. XFER=%u CMD=%u", (unsigned)SPI_XFER_BYTES, (unsigned)sizeof(frame_cmd_t));
}

void spi_set_pending_cmd(const frame_cmd_t *cmd)
{
    frame_cmd_t copy = *cmd;
    cmd_frame_finalize(&copy);

    if (xQueueSend(s_cmd_queue, &copy, pdMS_TO_TICKS(50)) != pdTRUE)
        ESP_LOGW(TAG_SPI, "CMD queue full, command dropped");
}

// One exchange of len bytes: sends the next queued command (if any), receives the telemetry frame
static esp_err_t spi_exchange(uint8_t *rx_buf, size_t len)
{
    static uint8_t tx_buf[SPI_XFER_BYTES];

    memset(tx_buf, 0, len);
    memset(rx_buf, 0, len);

    frame_cmd_t pending;
    if (xQueueReceive(s_cmd_queue, &pending, 0) == pdTRUE)
        memcpy(tx_buf, &pending, sizeof(pending));

    spi_transaction_t t = {
        .length = 8 * len,
        .tx_buffer = tx_buf,
        .rx_buffer = rx_buf,
    };
    return spi_device_transmit(s_spi, &t);
}

static void uart_forward(const uint8_t *buf, size_t n)
{
    size_t free_bytes = 0;
    if (!uart_is_driver_installed(UART_NUM_0) ||
        uart_get_tx_buffer_free_size(UART_NUM_0, &free_bytes) != ESP_OK ||
        free_bytes < n + UART_TEXT_RESERVE)
        return;
    uart_write_bytes(UART_NUM_0, (const char *)buf, n);
}

// One exchange per control period. The frame's length follows the mask of the last frame received (the slave
// owns the mask), so the first frame after a mask change may come truncated and is dropped.
void spi_master_task(void *arg)
{
    (void)arg;
    static uint8_t rx_buf[SPI_XFER_BYTES];
    uint16_t mask = TELEM_ALWAYS_MASK;
    uint16_t last_seq = 0;
    bool have_seq = false;
    uint32_t bad = 0, n_iter = 0;

    spi_master_init();

    vTaskDelay(pdMS_TO_TICKS(500)); // let the slave boot
    TickType_t last_wake = xTaskGetTickCount();

    while (1)
    {
        vTaskDelayUntil(&last_wake, CONTROL_PERIOD_TICKS);

        size_t len = telem_frame_len(mask);
        size_t xfer = XFER_ROUND(len > sizeof(frame_cmd_t) ? len : sizeof(frame_cmd_t));
        if (spi_exchange(rx_buf, xfer) != ESP_OK)
        {
            bad++;
            continue;
        }

        uint16_t magic = rx_buf[0] | rx_buf[1] << 8;
        uint16_t seq = rx_buf[2] | rx_buf[3] << 8;
        uint16_t rx_mask = rx_buf[4] | rx_buf[5] << 8;
        if (magic != FRAME_MAGIC || (rx_mask & ~TELEM_VALID_MASK) || (rx_mask & TELEM_ALWAYS_MASK) != TELEM_ALWAYS_MASK)
        {
            bad++;
        }
        else if (rx_mask != mask)
        {
            mask = rx_mask; // next exchange sized for the new mask
        }
        else if ((rx_buf[len - 2] | rx_buf[len - 1] << 8) != frame_crc16(rx_buf, len - 2))
        {
            bad++;
        }
        else if (!have_seq || seq != last_seq) // the same control period twice: skip
        {
            have_seq = true;
            last_seq = seq;
            uart_forward(rx_buf, len);
        }

        if (++n_iter >= CONTROL_RATE_HZ * 10) // a summary every 10 s, only if something went wrong
        {
            if (bad)
                ESP_LOGW(TAG_SPI, "last 10 s: %" PRIu32 " bad SPI frames", bad);
            n_iter = bad = 0;
        }
    }
}
