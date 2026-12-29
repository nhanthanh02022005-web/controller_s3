idf_component_register(
    SRCS "motor_ctrl.c" "motor.c"
    INCLUDE_DIRS "include"
    REQUIRES
        esp_common
        esp_driver_gpio
    PRIV_REQUIRES
        esp_driver_ledc
        log
        freertos
)