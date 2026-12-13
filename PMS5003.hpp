#pragma once

#include <cstddef>
#include <cstdint>

#include "driver/uart.h"
#include "esp_err.h"

/* Kết quả 1 lần đo bụi từ PMS5003.
 * Đơn vị: µg/m³ (microgram bụi trên mỗi mét khối không khí).
 * PM1.0 / PM2.5 / PM10 là bụi có đường kính nhỏ hơn 1.0 / 2.5 / 10 micromet. */
struct Pms5003Measurement {
    uint16_t pm1_0_ug_per_m3 = 0;
    uint16_t pm2_5_ug_per_m3 = 0;
    uint16_t pm10_ug_per_m3  = 0;
};

/* Điều khiển cảm biến bụi PMS5003 thông qua cổng UART.
 * Cảm biến tự gửi liên tục các "frame" 32 byte, lớp này chỉ việc đọc và giải mã. */
class Pms5003DustSensor {
public:
    Pms5003DustSensor(uart_port_t uart_port, int uart_tx_gpio_pin, int uart_rx_gpio_pin, int uart_baud_rate = 9600);
    ~Pms5003DustSensor();

    Pms5003DustSensor(const Pms5003DustSensor &) = delete;
    Pms5003DustSensor &operator=(const Pms5003DustSensor &) = delete;

    /* Cấu hình UART và cài driver. Gọi đúng 1 lần khi khởi động. */
    esp_err_t initialize();

    /* Đọc dữ liệu UART và lấy frame hợp lệ mới nhất.
     * Trả về true nếu tìm được frame đúng header và đúng checksum. */
    bool read_measurement(Pms5003Measurement &out_measurement);

private:
    static constexpr size_t PMS_FRAME_LENGTH_BYTES    = 32;    // 1 frame PMS5003 dài 32 byte
    static constexpr size_t PMS_DRIVER_RX_BUFFER_BYTES = 512;  // buffer nhận của driver UART
    static constexpr size_t PMS_RECEIVE_BUFFER_BYTES  = 512;   // buffer mình dùng để đọc dữ liệu ra

    /* Đọc dữ liệu từ UART vào receive_buffer_. Trả về số byte đã đọc được. */
    int read_uart_bytes_into_buffer();

    /* Quét từ cuối về đầu để tìm frame hợp lệ mới nhất trong số byte đã nhận */
    bool find_latest_valid_frame(const uint8_t *received_bytes, int received_byte_count,
                                 Pms5003Measurement &out_measurement) const;

    uart_port_t uart_port_;
    int uart_tx_gpio_pin_;
    int uart_rx_gpio_pin_;
    int uart_baud_rate_;
    bool is_uart_driver_installed_ = false;
    uint8_t receive_buffer_[PMS_RECEIVE_BUFFER_BYTES];
};