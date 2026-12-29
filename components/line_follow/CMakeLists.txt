idf_component_register(
    SRCS
        "line_follow.c"

    INCLUDE_DIRS
        "include"

    REQUIRES
        line_sensor
        motor
)