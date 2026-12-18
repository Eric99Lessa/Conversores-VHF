#include "bluetooth.h"

#include "esp_bt.h"

#if COMMS_MODE == COMMS_MODE_ON

#include "console.h" // console_line

#include <string.h>

#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#include "esp_gap_bt_api.h"
#include "esp_spp_api.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/ringbuf.h"
#include "freertos/event_groups.h"

// One client at a time. RX: the SPP data callback assembles lines for console_line. TX: bt_send_* put bytes into a
// ring buffer; bt_tx_task sends them in chunks of up to ESP_SPP_MAX_MTU, one write in flight, waiting while the link
// is congested. As on the UART (uart_task.c), frames need BT_TEXT_RESERVE bytes to spare so that answers get through,
// and what does not fit is dropped (the PC sees the gap in seq).

static const char *TAG = "BT";

#define BT_TX_BUF 8192
#define BT_TEXT_RESERVE 1024
#define BT_WRITE_TIMEOUT_MS 500
#define EV_WRITE_DONE BIT0
#define EV_UNCONGESTED BIT1

static RingbufHandle_t s_tx;
static EventGroupHandle_t s_ev;
static volatile uint32_t s_handle; // 0: no client

bool bt_connected(void)
{
    return s_handle != 0;
}

static void tx_push(const uint8_t *buf, size_t n, size_t reserve)
{
    if (!s_handle || !s_tx || xRingbufferGetCurFreeSize(s_tx) < n + reserve)
        return;
    xRingbufferSend(s_tx, buf, n, 0);
}

void bt_send_text(const uint8_t *buf, size_t n)
{
    tx_push(buf, n, 0);
}

void bt_send_frame(const uint8_t *buf, size_t n)
{
    tx_push(buf, n, BT_TEXT_RESERVE);
}

static void tx_drain(void)
{
    size_t n;
    void *p;
    while ((p = xRingbufferReceiveUpTo(s_tx, &n, 0, BT_TX_BUF)) != NULL)
        vRingbufferReturnItem(s_tx, p);
}

static void bt_tx_task(void *arg)
{
    (void)arg;
    while (1)
    {
        size_t n = 0;
        uint8_t *p = xRingbufferReceiveUpTo(s_tx, &n, portMAX_DELAY, ESP_SPP_MAX_MTU);
        if (!p)
            continue;
        uint32_t h = s_handle;
        if (h)
        {
            xEventGroupWaitBits(s_ev, EV_UNCONGESTED, pdFALSE, pdTRUE, pdMS_TO_TICKS(BT_WRITE_TIMEOUT_MS));
            xEventGroupClearBits(s_ev, EV_WRITE_DONE);
            if (esp_spp_write(h, (int)n, p) == ESP_OK) // copies the data
                xEventGroupWaitBits(s_ev, EV_WRITE_DONE, pdTRUE, pdTRUE, pdMS_TO_TICKS(BT_WRITE_TIMEOUT_MS));
        }
        vRingbufferReturnItem(s_tx, p);
    }
}

// Command lines from the client (the BTC task calls this)
static void rx_bytes(const uint8_t *data, size_t n)
{
    static char line[128];
    static int idx = 0;
    for (size_t i = 0; i < n; i++)
    {
        char ch = (char)data[i];
        if (ch == '\r' || ch == '\n')
        {
            if (idx == 0)
                continue;
            line[idx] = '\0';
            idx = 0;
            console_line(line, LINK_BT);
        }
        else if (ch == 0x08 || ch == 0x7F)
        {
            if (idx > 0)
                idx--;
        }
        else if (idx < (int)sizeof(line) - 1)
            line[idx++] = ch;
        else
        {
            ESP_LOGW(TAG, "Line buffer overflow, resetting");
            idx = 0;
        }
    }
}

static void spp_cb(esp_spp_cb_event_t event, esp_spp_cb_param_t *param)
{
    switch (event)
    {
    case ESP_SPP_INIT_EVT:
        esp_bt_dev_set_device_name(BT_DEVICE_NAME);
        esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
        esp_spp_start_srv(ESP_SPP_SEC_AUTHENTICATE, ESP_SPP_ROLE_SLAVE, 0, BT_DEVICE_NAME);
        break;
    case ESP_SPP_START_EVT:
        ESP_LOGI(TAG, "SPP server '%s' ready", BT_DEVICE_NAME);
        break;
    case ESP_SPP_SRV_OPEN_EVT:
        if (s_handle)
        {
            ESP_LOGW(TAG, "second client refused");
            esp_spp_disconnect(param->srv_open.handle);
            break;
        }
        xEventGroupSetBits(s_ev, EV_UNCONGESTED);
        s_handle = param->srv_open.handle;
        ESP_LOGI(TAG, "client connected");
        break;
    case ESP_SPP_CLOSE_EVT:
        if (param->close.handle == s_handle)
        {
            s_handle = 0;
            tx_drain();
            xEventGroupSetBits(s_ev, EV_UNCONGESTED | EV_WRITE_DONE);
            ESP_LOGI(TAG, "client disconnected");
        }
        break;
    case ESP_SPP_DATA_IND_EVT:
        rx_bytes(param->data_ind.data, param->data_ind.len);
        break;
    case ESP_SPP_WRITE_EVT:
        if (param->write.cong)
            xEventGroupClearBits(s_ev, EV_UNCONGESTED);
        xEventGroupSetBits(s_ev, EV_WRITE_DONE);
        break;
    case ESP_SPP_CONG_EVT:
        if (param->cong.cong)
            xEventGroupClearBits(s_ev, EV_UNCONGESTED);
        else
            xEventGroupSetBits(s_ev, EV_UNCONGESTED);
        break;
    default:
        break;
    }
}

static void gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    if (event == ESP_BT_GAP_AUTH_CMPL_EVT)
    {
        if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS)
            ESP_LOGI(TAG, "paired with %s", (const char *)param->auth_cmpl.device_name);
        else
            ESP_LOGW(TAG, "pairing failed (status %d)", param->auth_cmpl.stat);
    }
}

void bt_start(void)
{
    // Bluedroid keeps the pairing keys in NVS
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    s_tx = xRingbufferCreate(BT_TX_BUF, RINGBUF_TYPE_BYTEBUF);
    s_ev = xEventGroupCreate();
    configASSERT(s_tx && s_ev);

    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_BLE)); // Classic only
    esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT));
    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    ESP_ERROR_CHECK(esp_bt_gap_register_callback(gap_cb));
    esp_bt_pin_code_t pin;
    size_t pin_len = strlen(BT_PIN);
    memcpy(pin, BT_PIN, pin_len);
    ESP_ERROR_CHECK(esp_bt_gap_set_pin(ESP_BT_PIN_TYPE_FIXED, (uint8_t)pin_len, pin));

    ESP_ERROR_CHECK(esp_spp_register_callback(spp_cb));
    ESP_ERROR_CHECK(esp_spp_init(ESP_SPP_MODE_CB));

    xTaskCreatePinnedToCore(bt_tx_task, "bt_tx", 4096, NULL, PRIO_LOW, NULL, CORE_SCND);
}

_Static_assert(sizeof(BT_PIN) - 1 >= 4 && sizeof(BT_PIN) - 1 <= ESP_BT_PIN_CODE_LEN, "BT_PIN: 4 to 16 digits");

#else // control ESP32

void bt_release_memory(void)
{
    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_BTDM));
}

#endif
