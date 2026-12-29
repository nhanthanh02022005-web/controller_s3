idf_component_register(
    SRCS
        "fire_detection.c"

    INCLUDE_DIRS
        "include"

    REQUIRES
        image_processing
        yolo_inference
)