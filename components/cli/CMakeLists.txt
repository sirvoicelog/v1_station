idf_component_register(
    SRCS "cli.cpp"
    INCLUDE_DIRS "include"
    REQUIRES console protocol
    PRIV_REQUIRES comms comms_wrapper station config freertos esp_timer
)
