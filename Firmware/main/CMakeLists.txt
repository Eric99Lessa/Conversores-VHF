idf_component_register(
    SRCS "pwm.c" "uart_task.c" "optim.c" "model.c" "observer.c" "adc.c" "communication.c" "control.c" "control_step.c" "main.c"
    INCLUDE_DIRS "."
    REQUIRES driver
)