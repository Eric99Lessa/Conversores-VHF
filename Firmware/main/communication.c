#include "communication.h"
#include "console.h" // console_printf, console_frame
#include "esp_log.h"
#include "esp_crc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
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

// Frame layout for the PC (telemetry.c telem_info_line): TINFO, one TGROUP per group, TINFO_END
void telem_print_info(void)
{
    char line[TELEM_INFO_LINE_MAX];
    for (int k = 0; telem_info_line(k, line, sizeof(line)) >= 0; k++)
        console_printf("%s\n", line);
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
    case CMD_OBSERVER:
        params->observer = (uint8_t)f->value;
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

// ── Communication ESP32: SPI master, frames to the PC links (console.c) ─────────────────────────

static spi_device_handle_t s_spi;

#define CMD_QUEUE_LEN 8
static QueueHandle_t s_cmd_queue = NULL;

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
        .clock_speed_hz = 2 * 1000 * 1000, // 2 MHz: default frame (52 B) ~0.2 ms, every group (220 B) ~0.85 ms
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
            console_frame(rx_buf, len);
        }

        if (++n_iter >= CONTROL_RATE_HZ * 10) // a summary every 10 s, only if something went wrong
        {
            if (bad)
                ESP_LOGW(TAG_SPI, "last 10 s: %" PRIu32 " bad SPI frames", bad);
            n_iter = bad = 0;
        }
    }
}
