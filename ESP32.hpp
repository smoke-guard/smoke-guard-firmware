#pragma once

#include "driver/i2c_master.h"
#include "driver/uart.h"
#include "esp_err.h"

/*
 * SƠ ĐỒ NỐI CHÂN (ESP32-S3)
 * Nếu đổi dây thì chỉ cần sửa ở đây.
 */
namespace board {
// --- Cảm biến bụi PMS5003 (giao tiếp UART) ---
constexpr uart_port_t PMS_UART_PORT       = UART_NUM_1;
constexpr int         PMS_RX_GPIO_PIN     = 18;     // Chân ESP32 nhận dữ liệu (nối với TX của PMS5003)
constexpr int         PMS_TX_GPIO_PIN     = 17;     // Chân ESP32 gửi dữ liệu (nối với RX của PMS5003)
constexpr int         PMS_UART_BAUD_RATE  = 9600;

// --- Cảm biến BME688 (giao tiếp I2C) ---
constexpr int         BME_I2C_PORT        = I2C_NUM_0;
constexpr int         BME_I2C_SDA_GPIO_PIN = 8;     // Đường dữ liệu I2C
constexpr int         BME_I2C_SCL_GPIO_PIN = 9;     // Đường xung nhịp I2C
}  // namespace board

/* Quản lý các tài nguyên chung của chip ESP32-S3 (log hệ thống, bus I2C). */
class Esp32Board {
public:
    Esp32Board() = default;
    ~Esp32Board();

    Esp32Board(const Esp32Board &) = delete;
    Esp32Board &operator=(const Esp32Board &) = delete;

    /* Tắt các dòng log thông thường để cổng Serial chỉ xuất JSON sạch */
    void silence_system_logs() const;

    /* Tạo bus I2C để BME688 dùng */
    esp_err_t initialize_i2c_bus();

    i2c_master_bus_handle_t get_i2c_bus_handle() const { return i2c_bus_handle_; }

private:
    i2c_master_bus_handle_t i2c_bus_handle_ = nullptr;
};