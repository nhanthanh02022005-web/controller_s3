idf_component_register(
    SRCS
        "robot.c"

    INCLUDE_DIRS
        "include"

    REQUIRES
        motor
        line_sensor
        line_follow
        servo
        pump_driver
        fire_control
        fire_detection
        image_processing
        yolo_inference
        alarm
        uart_com
)