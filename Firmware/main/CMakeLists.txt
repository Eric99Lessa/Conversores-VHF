idf_component_register(
    SRCS "pwm.c" "uart_task.c" "console.c" "bluetooth.c" "optim.c" "model.c" "observer.c" "adc.c" "communication.c" "telemetry.c" "control.c" "control_step.c" "gains.c" "main.c"
    INCLUDE_DIRS "."
    REQUIRES driver bt nvs_flash
)