#include <cstdio>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "BME688.hpp"
#include "ESP32.hpp"
#include "PMS5003.hpp"

namespace {
constexpr int MEASUREMENT_PERIOD_MS = 2000;   // Cứ 2 giây đọc và in dữ liệu 1 lần

/* In toàn bộ kết quả đo thành 1 dòng JSON ra cổng Serial.
 * Các trường *_ok cho biết lần đọc cảm biến đó có thành công hay không. */
void print_measurements_as_json(bool is_bme_read_successful, const Bme688Measurement &bme_measurement,
                                bool is_pms_read_successful, const Pms5003Measurement &pms_measurement) {
    printf("{\"bme_ok\":%s,\"temp\":%.2f,\"hum\":%.2f,\"pres\":%.2f,"
           "\"gas_ok\":%s,\"gas_ohm\":%.0f,"
           "\"pms_ok\":%s,\"pm1\":%u,\"pm2_5\":%u,\"pm10\":%u}\n",
           is_bme_read_successful ? "true" : "false",
           bme_measurement.temperature_celsius,
           bme_measurement.humidity_percent,
           bme_measurement.pressure_hectopascal,
           bme_measurement.is_gas_resistance_valid ? "true" : "false",
           bme_measurement.gas_resistance_ohm,
           is_pms_read_successful ? "true" : "false",
           static_cast<unsigned>(pms_measurement.pm1_0_ug_per_m3),
           static_cast<unsigned>(pms_measurement.pm2_5_ug_per_m3),
           static_cast<unsigned>(pms_measurement.pm10_ug_per_m3));
    fflush(stdout);
}
}  // namespace

/*
 * ĐIỂM BẮT ĐẦU CHƯƠNG TRÌNH
 */
extern "C" void app_main(void) {
    // ---- 1) Phần cứng ESP32: tắt log thừa, tạo bus I2C ----
    static Esp32Board esp32_board;
    esp32_board.silence_system_logs();
    ESP_ERROR_CHECK(esp32_board.initialize_i2c_bus());

    // ---- 2) Tạo và khởi tạo các cảm biến ----
    static Pms5003DustSensor pms_dust_sensor(board::PMS_UART_PORT, board::PMS_TX_GPIO_PIN,
                                             board::PMS_RX_GPIO_PIN, board::PMS_UART_BAUD_RATE);
    static Bme688EnvironmentSensor bme_environment_sensor(esp32_board.get_i2c_bus_handle());

    ESP_ERROR_CHECK(pms_dust_sensor.initialize());
    bme_environment_sensor.initialize();   // Nếu lỗi, read_measurement() sẽ tự thử khởi tạo lại

    // ---- 3) Vòng lặp chính: đọc cảm biến mỗi 2 giây ----
    TickType_t last_wake_time_ticks = xTaskGetTickCount();
    while (true) {
        Pms5003Measurement pms_measurement;
        Bme688Measurement  bme_measurement;

        const bool is_pms_read_successful = pms_dust_sensor.read_measurement(pms_measurement);
        const bool is_bme_read_successful = bme_environment_sensor.read_measurement(bme_measurement);

        print_measurements_as_json(is_bme_read_successful, bme_measurement, is_pms_read_successful, pms_measurement);

        vTaskDelayUntil(&last_wake_time_ticks, pdMS_TO_TICKS(MEASUREMENT_PERIOD_MS));
    }
}