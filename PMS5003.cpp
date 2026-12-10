#include "PMS5003.hpp"

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {
/* Cấu trúc 1 frame PMS5003 (32 byte):
 *   byte 0-1   : header cố định 0x42 0x4D
 *   byte 2-3   : độ dài phần dữ liệu phía sau (= 28)
 *   byte 4-9   : PM1.0/2.5/10 ở điều kiện "standard" (không dùng)
 *   byte 10-15 : PM1.0/2.5/10 ở điều kiện khí quyển (dùng cái này)
 *   byte 16-29 : số lượng hạt theo kích thước + dự phòng (không dùng)
 *   byte 30-31 : checksum = tổng 30 byte đầu */
constexpr uint8_t  PMS_FRAME_HEADER_BYTE_1                = 0x42;
constexpr uint8_t  PMS_FRAME_HEADER_BYTE_2                = 0x4D;
constexpr uint16_t PMS_EXPECTED_FRAME_DATA_LENGTH         = 28;
constexpr int      PMS_CHECKSUM_COVERED_BYTE_COUNT        = 30;
constexpr int      PMS_CHECKSUM_HIGH_BYTE_INDEX           = 30;
constexpr int      PMS_CHECKSUM_LOW_BYTE_INDEX            = 31;
constexpr int      PMS_PM1_0_ATMOSPHERIC_HIGH_BYTE_INDEX  = 10;
constexpr int      PMS_PM2_5_ATMOSPHERIC_HIGH_BYTE_INDEX  = 12;
constexpr int      PMS_PM10_ATMOSPHERIC_HIGH_BYTE_INDEX   = 14;

constexpr int PMS_READ_TIMEOUT_WHEN_DATA_ALREADY_BUFFERED_MS = 20;
constexpr int PMS_READ_TIMEOUT_WHEN_WAITING_FOR_DATA_MS      = 1200;

/* Ghép 2 byte (byte cao trước, byte thấp sau) thành số 16 bit */
inline uint16_t combine_two_bytes(uint8_t high_byte, uint8_t low_byte) {
    return (static_cast<uint16_t>(high_byte) << 8) | low_byte;
}

/* Lấy giá trị 16 bit tại vị trí byte cao cho trước (byte thấp nằm ngay sau) */
inline uint16_t read_uint16_at(const uint8_t *frame, int high_byte_index) {
    return combine_two_bytes(frame[high_byte_index], frame[high_byte_index + 1]);
}

/* Kiểm tra 1 frame 32 byte có hợp lệ không: đúng header, đúng độ dài, đúng checksum */
bool is_valid_frame(const uint8_t *frame) {
    if (frame[0] != PMS_FRAME_HEADER_BYTE_1 || frame[1] != PMS_FRAME_HEADER_BYTE_2) return false;
    if (read_uint16_at(frame, 2) != PMS_EXPECTED_FRAME_DATA_LENGTH) return false;

    uint16_t calculated_checksum = 0;
    for (int byte_index = 0; byte_index < PMS_CHECKSUM_COVERED_BYTE_COUNT; byte_index++) {
        calculated_checksum += frame[byte_index];
    }
    const uint16_t received_checksum = read_uint16_at(frame, PMS_CHECKSUM_HIGH_BYTE_INDEX);
    return calculated_checksum == received_checksum;
}

/* Lấy 3 giá trị bụi ra khỏi 1 frame đã được xác nhận là hợp lệ */
Pms5003Measurement parse_frame(const uint8_t *frame) {
    Pms5003Measurement measurement;
    measurement.pm1_0_ug_per_m3 = read_uint16_at(frame, PMS_PM1_0_ATMOSPHERIC_HIGH_BYTE_INDEX);
    measurement.pm2_5_ug_per_m3 = read_uint16_at(frame, PMS_PM2_5_ATMOSPHERIC_HIGH_BYTE_INDEX);
    measurement.pm10_ug_per_m3  = read_uint16_at(frame, PMS_PM10_ATMOSPHERIC_HIGH_BYTE_INDEX);
    return measurement;
}
}  // namespace

/* ====================================================================
 * VÒNG ĐỜI ĐỐI TƯỢNG
 * ==================================================================== */
Pms5003DustSensor::Pms5003DustSensor(uart_port_t uart_port, int uart_tx_gpio_pin,
                                     int uart_rx_gpio_pin, int uart_baud_rate)
    : uart_port_(uart_port),
      uart_tx_gpio_pin_(uart_tx_gpio_pin),
      uart_rx_gpio_pin_(uart_rx_gpio_pin),
      uart_baud_rate_(uart_baud_rate) {}

Pms5003DustSensor::~Pms5003DustSensor() {
    if (is_uart_driver_installed_) {
        uart_driver_delete(uart_port_);
    }
}

esp_err_t Pms5003DustSensor::initialize() {
    uart_config_t uart_config = {};
    uart_config.baud_rate  = uart_baud_rate_;
    uart_config.data_bits  = UART_DATA_8_BITS;
    uart_config.parity     = UART_PARITY_DISABLE;
    uart_config.stop_bits  = UART_STOP_BITS_1;
    uart_config.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE;
    uart_config.source_clk = UART_SCLK_DEFAULT;

    esp_err_t result = uart_param_config(uart_port_, &uart_config);
    if (result != ESP_OK) return result;

    result = uart_set_pin(uart_port_, uart_tx_gpio_pin_, uart_rx_gpio_pin_,
                          UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (result != ESP_OK) return result;

    // Kéo chân RX lên mức cao để tránh nhiễu khi chưa cắm dây cảm biến
    result = gpio_set_pull_mode(static_cast<gpio_num_t>(uart_rx_gpio_pin_), GPIO_PULLUP_ONLY);
    if (result != ESP_OK) return result;

    result = uart_driver_install(uart_port_, PMS_DRIVER_RX_BUFFER_BYTES, 0, 0, nullptr, 0);
    if (result != ESP_OK) return result;

    is_uart_driver_installed_ = true;
    return ESP_OK;
}

/* ====================================================================
 * ĐỌC DỮ LIỆU
 * ==================================================================== */
bool Pms5003DustSensor::read_measurement(Pms5003Measurement &out_measurement) {
    out_measurement = Pms5003Measurement{};
    if (!is_uart_driver_installed_) return false;

    const int received_byte_count = read_uart_bytes_into_buffer();
    return find_latest_valid_frame(receive_buffer_, received_byte_count, out_measurement);
}

int Pms5003DustSensor::read_uart_bytes_into_buffer() {
    size_t buffered_byte_count = 0;
    uart_get_buffered_data_len(uart_port_, &buffered_byte_count);

    if (buffered_byte_count >= PMS_FRAME_LENGTH_BYTES) {
        // Driver đã tích lũy sẵn dữ liệu -> lấy hết ra, sau đó chọn frame mới nhất
        if (buffered_byte_count > sizeof(receive_buffer_)) buffered_byte_count = sizeof(receive_buffer_);
        return uart_read_bytes(uart_port_, receive_buffer_, buffered_byte_count,
                               pdMS_TO_TICKS(PMS_READ_TIMEOUT_WHEN_DATA_ALREADY_BUFFERED_MS));
    }

    // Chưa đủ dữ liệu -> chờ cảm biến gửi (tối đa 1.2 giây).
    // Xin 2 frame để dù đang nằm giữa 1 frame dở vẫn có khả năng thu được 1 frame trọn vẹn.
    return uart_read_bytes(uart_port_, receive_buffer_, 2 * PMS_FRAME_LENGTH_BYTES,
                           pdMS_TO_TICKS(PMS_READ_TIMEOUT_WHEN_WAITING_FOR_DATA_MS));
}

bool Pms5003DustSensor::find_latest_valid_frame(const uint8_t *received_bytes, int received_byte_count,
                                                Pms5003Measurement &out_measurement) const {
    if (received_byte_count < static_cast<int>(PMS_FRAME_LENGTH_BYTES)) return false;

    const int last_possible_frame_start = received_byte_count - static_cast<int>(PMS_FRAME_LENGTH_BYTES);

    // Quét từ cuối về đầu để ưu tiên frame mới nhất
    for (int frame_start = last_possible_frame_start; frame_start >= 0; frame_start--) {
        const uint8_t *frame = &received_bytes[frame_start];
        if (is_valid_frame(frame)) {
            out_measurement = parse_frame(frame);
            return true;
        }
    }
    return false;
}