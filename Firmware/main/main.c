#include "types.h"
#include "communication.h"

#if COMMS_MODE == COMMS_MODE_ON
#include "uart_task.h"
#else
#include "control.h"
#endif

// ===== APP MAIN =====
void app_main(void)
{
#if COMMS_MODE == COMMS_MODE_ON
    // ── Communication ESP ──────────────────────────────────────────────────
    xTaskCreatePinnedToCore(spi_master_task, "spi_task", 8192, NULL, PRIO_HIGH, NULL, CORE_MAIN);
    xTaskCreatePinnedToCore(uart_task, "uart_task", 8192, NULL, PRIO_LOW, NULL, CORE_SCND);
#else
    // ── Control ESP ──────────────────────────────────────────────────
    static task_params_t params = {
        .telem_mux = portMUX_INITIALIZER_UNLOCKED,
        .ctrl_mode = CTRL_OPEN,
        .Vout_ref = 24.0f,
        .IL_ref = 0.0f,
        .telem_mask = TELEM_ALWAYS_MASK,
    };

    xTaskCreatePinnedToCore(control_task, "ctrl", 8192, &params, PRIO_HIGH, NULL, CORE_MAIN);
    xTaskCreatePinnedToCore(spi_slave_task, "spi_task", 8192, &params, PRIO_LOW, NULL, CORE_SCND);
#endif
}