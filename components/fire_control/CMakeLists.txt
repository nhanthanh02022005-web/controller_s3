idf_component_register(
    SRCS
        "fire_control.c"

    INCLUDE_DIRS
        "include"

    REQUIRES
        pump_driver
        servo
)