#include "ESP32.hpp"

#include "driver/gpio.h"
#include "esp_log.h"

Esp32Board::~Esp32Board() {
    if (i2c_bus_handle_) {
        i2c_del_master_bus(i2c_bus_handle_);
        i2c_bus_handle_ = nullptr;
    }
}

void Esp32Board::silence_system_logs() const {
    esp_log_level_set("*", ESP_LOG_ERROR);   // Chỉ giữ lại log mức ERROR
}

esp_err_t Esp32Board::initialize_i2c_bus() {
    i2c_master_bus_config_t bus_config = {};
    bus_config.clk_source        = I2C_CLK_SRC_DEFAULT;
    bus_config.i2c_port          = board::BME_I2C_PORT;
    bus_config.scl_io_num        = static_cast<gpio_num_t>(board::BME_I2C_SCL_GPIO_PIN);
    bus_config.sda_io_num        = static_cast<gpio_num_t>(board::BME_I2C_SDA_GPIO_PIN);
    bus_config.glitch_ignore_cnt = 7;                          // Lọc nhiễu ngắn trên đường truyền
    bus_config.flags.enable_internal_pullup = true;            // Dùng điện trở kéo lên có sẵn trong chip

    return i2c_new_master_bus(&bus_config, &i2c_bus_handle_);
}