idf_component_register(
    SRCS
        "main.cpp"
        "ESP32.cpp"
        "PMS5003.cpp"
        "BME688.cpp"
    INCLUDE_DIRS "."
    REQUIRES
        driver
        esp_driver_i2c
        freertos
)