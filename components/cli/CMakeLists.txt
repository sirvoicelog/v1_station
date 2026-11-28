idf_component_register(
    SRCS "cli.cpp"
    INCLUDE_DIRS "include"
    REQUIRES console
    PRIV_REQUIRES protocol comms motors telem config freertos esp_timer comms_wrapper
)
