idf_component_register(
    SRCS "main.c" "uart_task.c" "optim.c" "model.c" "observer.c" "adc.c" "communication.c" "control.c"
    INCLUDE_DIRS "."
    REQUIRES driver freertos
)