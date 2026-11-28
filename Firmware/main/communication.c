#include "communication.h"
#include "esp_log.h"
#include "esp_crc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include <string.h>
#include <inttypes.h>
#include <stdio.h>
#include "driver/spi_master.h"
#include "driver/spi_slave.h"
#include "esp_heap_caps.h"

#define SPI_XFER_RAW (sizeof(frame_read_t) > sizeof(frame_cmd_t) ? sizeof(frame_read_t) : sizeof(frame_cmd_t))
#define SPI_XFER_BYTES ((SPI_XFER_RAW + 3) & ~3u)
/*#define SPI_XFER_BYTES \
    (sizeof(frame_read_t) > sizeof(frame_cmd_t) ? sizeof(frame_read_t) : sizeof(frame_cmd_t))*/

#define SPI_POLL_PERIOD_MS 100

#if COMMS_MODE == COMMS_MODE_ON
#define TAG_SPI "SPI_MASTER"
#else
#define TAG_SPI "SPI_SLAVE"
#endif

void comm_publish_telemetry(task_params_t *params,
                            const float x_hat[SIG_COUNT],
                            const float x_pred[SIG_COUNT],
                            const float x_dot_hat[SIG_COUNT],
                            const float x_dot_model[PHASES_COUNT + 1],
                            const float theta_sys[PHASES_COUNT][PARAMS_SYS_COUNT],
                            const float theta_load[PARAMS_LOAD_COUNT],
                            const float duty_bot[PHASES_COUNT],
                            const float duty_top[PHASES_COUNT])
{
    taskENTER_CRITICAL(&params->telem_mux);
    memcpy((void *)params->x, x_hat, sizeof(float) * SIG_COUNT);
    memcpy((void *)params->x_pred, x_pred, sizeof(float) * SIG_COUNT);
    memcpy((void *)params->x_dot, x_dot_hat, sizeof(float) * SIG_COUNT);
    memcpy((void *)params->x_dot_model, x_dot_model, sizeof(float) * (PHASES_COUNT + 1));
    memcpy((void *)params->theta_sys, theta_sys, sizeof(float) * PHASES_COUNT * PARAMS_SYS_COUNT);
    memcpy((void *)params->theta_load, theta_load, sizeof(float) * PARAMS_LOAD_COUNT);
    memcpy((void *)params->d_bot, duty_bot, sizeof(float) * PHASES_COUNT);
    memcpy((void *)params->d_top, duty_top, sizeof(float) * PHASES_COUNT);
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

static void build_read_frame(frame_read_t *f, task_params_t *params, uint32_t seq)
{
    memset(f, 0, sizeof(*f));

    f->header.magic = FRAME_MAGIC;
    f->header.type = FRAME_TYPE_READ;
    f->header.version = FRAME_VERSION;
    f->header.seq = seq;

    taskENTER_CRITICAL(&params->telem_mux);
    memcpy(f->z, (const void *)params->z, sizeof(f->z));
    memcpy(f->x, (const void *)params->x, sizeof(f->x));
    memcpy(f->x_pred, (const void *)params->x_pred, sizeof(f->x_pred));
    memcpy(f->x_dot, (const void *)params->x_dot, sizeof(f->x_dot));
    memcpy(f->x_dot_model, (const void *)params->x_dot_model, sizeof(f->x_dot_model));
    memcpy(f->theta_sys, (const void *)params->theta_sys, sizeof(f->theta_sys));
    memcpy(f->theta_load, (const void *)params->theta_load, sizeof(f->theta_load));
    memcpy(f->d_bot, (const void *)params->d_bot, sizeof(f->d_bot));
    memcpy(f->d_top, (const void *)params->d_top, sizeof(f->d_top));
    taskEXIT_CRITICAL(&params->telem_mux);

    f->crc16 = frame_crc16(f, sizeof(*f) - sizeof(f->crc16));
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
    default:
        break;
    }
    taskEXIT_CRITICAL(&params->telem_mux);

    // ESP_LOGI(TAG_SPI, "CMD received: id=0x%02X idx=%u idx2=%u val=%.4f",
    // f->cmd_id, f->index, f->index2, f->value);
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

    ESP_LOGI(TAG_SPI, "SPI slave ready. XFER=%u READ=%u CMD=%u",
             (unsigned)SPI_XFER_BYTES,
             (unsigned)sizeof(frame_read_t),
             (unsigned)sizeof(frame_cmd_t));
}

void spi_slave_task(void *arg)
{
    task_params_t *params = (task_params_t *)arg;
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

    uint32_t seq = 0;
    int next = 0;

    // Pre-queue both slots
    for (int i = 0; i < 2; i++)
    {
        frame_read_t f;
        build_read_frame(&f, params, seq++);
        memcpy(tx[i], &f, sizeof(f));
        ESP_ERROR_CHECK(spi_slave_queue_trans(VSPI_HOST, &t[i], portMAX_DELAY));
    }

    while (1)
    {
        spi_slave_transaction_t *done;
        esp_err_t err = spi_slave_get_trans_result(VSPI_HOST, &done, portMAX_DELAY);
        ESP_LOGI(TAG_SPI, "slave xfer done, trans_len=%u bits", (unsigned)done->trans_len);
        if (err != ESP_OK)
            continue;

        int i = (done == &t[0]) ? 0 : 1;

        // 1) process the received command (copy first, since we re-arm this slot)
        frame_cmd_t cmd;
        memcpy(&cmd, rx[i], sizeof(cmd));

        // 2) re-arm immediately with fresh telemetry
        frame_read_t f;
        build_read_frame(&f, params, seq++);
        memset(tx[i], 0, SPI_XFER_BYTES);
        memset(rx[i], 0, SPI_XFER_BYTES);
        memcpy(tx[i], &f, sizeof(f));
        spi_slave_queue_trans(VSPI_HOST, &t[i], portMAX_DELAY);

        process_cmd_frame(&cmd, params); // slow logging now happens with a transaction already queued
    }
}

static spi_device_handle_t s_spi;

#define CMD_QUEUE_LEN 8
static QueueHandle_t s_cmd_queue = NULL;

// ── CRC helpers ───────────────────────────────────────────────────────────────

static bool read_frame_crc_ok(const frame_read_t *f)
{
    uint16_t expected = frame_crc16(f, sizeof(*f) - sizeof(f->crc16));
    return f->crc16 == expected;
}

static void cmd_frame_finalize(frame_cmd_t *f)
{
    f->crc16 = frame_crc16(f, sizeof(*f) - sizeof(f->crc16));
}

// ── Public API ────────────────────────────────────────────────────────────────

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
        .clock_speed_hz = 2 * 1000 * 1000, // 2 MHz
        .mode = 0,
        .spics_io_num = PIN_CS,
        .queue_size = 1,
        .flags = 0,
    };

    ESP_ERROR_CHECK(spi_bus_initialize(VSPI_HOST, &buscfg, SPI_DMA_CH_AUTO));
    ESP_ERROR_CHECK(spi_bus_add_device(VSPI_HOST, &devcfg, &s_spi));

    ESP_LOGI(TAG_SPI, "SPI master ready. XFER=%u READ=%u CMD=%u",
             (unsigned)SPI_XFER_BYTES,
             (unsigned)sizeof(frame_read_t),
             (unsigned)sizeof(frame_cmd_t));
}

void spi_set_pending_cmd(const frame_cmd_t *cmd)
{
    frame_cmd_t copy = *cmd;
    cmd_frame_finalize(&copy);

    if (xQueueSend(s_cmd_queue, &copy, pdMS_TO_TICKS(50)) != pdTRUE)
        ESP_LOGW(TAG_SPI, "CMD queue full, command dropped");
}

// ── SPI exchange ──────────────────────────────────────────────────────────────

static esp_err_t spi_exchange(frame_read_t *telem_out)
{
    static uint8_t tx_buf[SPI_XFER_BYTES];
    static uint8_t rx_buf[SPI_XFER_BYTES];

    memset(tx_buf, 0, sizeof(tx_buf));
    memset(rx_buf, 0, sizeof(rx_buf));

    // Send next queued command if any, otherwise send empty frame
    frame_cmd_t pending;
    if (xQueueReceive(s_cmd_queue, &pending, 0) == pdTRUE)
        memcpy(tx_buf, &pending, sizeof(pending));

    spi_transaction_t t = {
        .length = 8 * SPI_XFER_BYTES,
        .tx_buffer = tx_buf,
        .rx_buffer = rx_buf,
    };

    esp_err_t err = spi_device_transmit(s_spi, &t);
    if (err == ESP_OK)
        memcpy(telem_out, rx_buf, sizeof(*telem_out));

    return err;
}

// ── Task ──────────────────────────────────────────────────────────────────────
void spi_master_task(void *arg)
{
    (void)arg;

    spi_master_init();

    vTaskDelay(pdMS_TO_TICKS(500)); // let the slave boot

    while (1)
    {
        frame_read_t f;
        esp_err_t err = spi_exchange(&f);

        if (err != ESP_OK)
        {
            ESP_LOGE(TAG_SPI, "SPI exchange failed: %s", esp_err_to_name(err));
            vTaskDelay(pdMS_TO_TICKS(SPI_POLL_PERIOD_MS));
            continue;
        }

        // Validate and print telemetry...
        if (f.header.magic != FRAME_MAGIC ||
            f.header.type != FRAME_TYPE_READ ||
            f.header.version != FRAME_VERSION)
        {
            ESP_LOG_BUFFER_HEX(TAG_SPI, &f, 16);
            ESP_LOGW(TAG_SPI, "Bad header: magic=0x%04X type=0x%02X ver=%u seq=%" PRIu32,
                     f.header.magic, f.header.type, f.header.version, f.header.seq);
        }
        else if (!read_frame_crc_ok(&f))
        {
            ESP_LOGW(TAG_SPI, "CRC mismatch (seq=%" PRIu32 ")", f.header.seq);
        }
        else
        {
            printf("TELEM,%" PRIu32, f.header.seq);
            for (int i = 0; i < SIG_COUNT; i++)
                printf(",%.4f", f.x[i]);
            for (int i = 0; i < Z_COUNT; i++)
                printf(",%.4f", f.z[i]);
            for (int i = 0; i < PHASES_COUNT; i++)
                printf(",%.4f", f.d_bot[i]);
            for (int i = 0; i < PHASES_COUNT; i++)
                printf(",%.4f", f.d_top[i]);
            printf("\n");
        }

        // Drain queue quickly; only pace at full period when idle
        if (uxQueueMessagesWaiting(s_cmd_queue) == 0)
            vTaskDelay(pdMS_TO_TICKS(SPI_POLL_PERIOD_MS));
        else
            vTaskDelay(pdMS_TO_TICKS(5));
    }
}