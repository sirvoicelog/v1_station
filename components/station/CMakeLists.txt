idf_component_register(
    SRCS "station.cpp"
    INCLUDE_DIRS "include"
    REQUIRES protocol
    PRIV_REQUIRES comms config esp_timer freertos
)
