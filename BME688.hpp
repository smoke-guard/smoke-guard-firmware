#pragma once

#include <cstddef>
#include <cstdint>

#include "driver/i2c_master.h"
#include "esp_err.h"

/* Kết quả 1 lần đo từ BME688 (đã quy đổi ra đơn vị thực) */
struct Bme688Measurement {
    float temperature_celsius     = 0.0f;   // Nhiệt độ (°C)
    float humidity_percent        = 0.0f;   // Độ ẩm tương đối (%)
    float pressure_hectopascal    = 0.0f;   // Áp suất khí quyển (hPa)
    float gas_resistance_ohm      = 0.0f;   // Điện trở cảm biến gas (Ohm). Càng thấp = càng nhiều khí VOC
    bool  is_gas_resistance_valid = false;  // true nếu phép đo gas ổn định và đáng tin cậy
};

/* Điều khiển cảm biến môi trường + gas BME688 (hoặc BME680) qua I2C.
 *
 * Cách dùng:
 *   Bme688EnvironmentSensor sensor(i2c_bus_handle);
 *   sensor.initialize();
 *   Bme688Measurement result;
 *   if (sensor.read_measurement(result)) { ... }
 */
class Bme688EnvironmentSensor {
public:
    static constexpr uint8_t BME_I2C_ADDRESS_SDO_LOW  = 0x76;   // Chân SDO nối GND
    static constexpr uint8_t BME_I2C_ADDRESS_SDO_HIGH = 0x77;   // Chân SDO nối VCC

    explicit Bme688EnvironmentSensor(i2c_master_bus_handle_t i2c_bus_handle);
    ~Bme688EnvironmentSensor();

    Bme688EnvironmentSensor(const Bme688EnvironmentSensor &) = delete;
    Bme688EnvironmentSensor &operator=(const Bme688EnvironmentSensor &) = delete;

    /* Dò địa chỉ I2C (thử 0x77 rồi 0x76), reset cảm biến, đọc hệ số hiệu chuẩn, cấu hình đo. */
    bool initialize();

    /* Thực hiện 1 lần đo (forced mode: cảm biến đo đúng 1 lần rồi nghỉ).
     * Nếu cảm biến chưa sẵn sàng sẽ tự gọi initialize() lại. */
    bool read_measurement(Bme688Measurement &out_measurement);

    bool is_initialized() const { return is_initialized_; }

private:
    /* Hệ số hiệu chuẩn lưu sẵn trong chip, mỗi chip một bộ khác nhau.
     * Tên trong ngoặc là tên gốc trong datasheet Bosch. */
    struct CalibrationCoefficients {
        // Nhiệt độ
        uint16_t temperature_coeff_1 = 0;   // par_t1
        int16_t  temperature_coeff_2 = 0;   // par_t2
        int8_t   temperature_coeff_3 = 0;   // par_t3

        // Áp suất
        uint16_t pressure_coeff_1  = 0;     // par_p1
        int16_t  pressure_coeff_2  = 0;     // par_p2
        int8_t   pressure_coeff_3  = 0;     // par_p3
        int16_t  pressure_coeff_4  = 0;     // par_p4
        int16_t  pressure_coeff_5  = 0;     // par_p5
        int8_t   pressure_coeff_6  = 0;     // par_p6
        int8_t   pressure_coeff_7  = 0;     // par_p7
        int16_t  pressure_coeff_8  = 0;     // par_p8
        int16_t  pressure_coeff_9  = 0;     // par_p9
        uint8_t  pressure_coeff_10 = 0;     // par_p10

        // Độ ẩm
        uint16_t humidity_coeff_1 = 0;      // par_h1
        uint16_t humidity_coeff_2 = 0;      // par_h2
        int8_t   humidity_coeff_3 = 0;      // par_h3
        int8_t   humidity_coeff_4 = 0;      // par_h4
        int8_t   humidity_coeff_5 = 0;      // par_h5
        uint8_t  humidity_coeff_6 = 0;      // par_h6
        int8_t   humidity_coeff_7 = 0;      // par_h7

        // Bộ đốt nóng (heater) của cảm biến gas
        int8_t   gas_heater_coeff_1 = 0;    // par_gh1
        int16_t  gas_heater_coeff_2 = 0;    // par_gh2
        int8_t   gas_heater_coeff_3 = 0;    // par_gh3
        uint8_t  heater_resistance_range   = 0;   // res_heat_range
        int8_t   heater_resistance_value   = 0;   // res_heat_val
        int8_t   gas_range_switching_error = 0;   // range_sw_err (chỉ dùng cho BME680)
    };

    /* Dữ liệu thô vừa đọc từ chip (giá trị ADC), chưa quy đổi ra đơn vị thực */
    struct RawMeasurement {
        uint32_t temperature_adc  = 0;
        uint32_t pressure_adc     = 0;
        uint16_t humidity_adc     = 0;
        uint16_t gas_adc          = 0;
        uint8_t  gas_range_index  = 0;
        bool     is_gas_valid     = false;   // Chip báo phép đo gas hợp lệ và heater đã ổn định
    };

    // ---------- Giao tiếp I2C ----------
    esp_err_t read_registers(uint8_t start_register_address, uint8_t *out_data, size_t byte_count);
    esp_err_t write_register(uint8_t register_address, uint8_t value_to_write);
    bool connect_at_address(uint8_t i2c_address);   // Thêm thiết bị vào bus và kiểm tra chip ID
    void disconnect_from_sensor();                  // Gỡ thiết bị khỏi bus

    // ---------- Khởi tạo: đọc hệ số hiệu chuẩn ----------
    bool load_calibration_coefficients();
    void parse_temperature_coefficients(const uint8_t *temp_pressure_bytes, const uint8_t *humidity_gas_bytes);
    void parse_pressure_coefficients(const uint8_t *temp_pressure_bytes);
    void parse_humidity_coefficients(const uint8_t *humidity_gas_bytes);
    void parse_gas_heater_coefficients(const uint8_t *humidity_gas_bytes, const uint8_t *heater_bytes);

    // ---------- Khởi tạo: cấu hình chip ----------
    void detect_chip_variant();                     // BME688 hay BME680?
    void configure_measurement_settings();          // Cài độ ẩm, bộ lọc IIR, heater, bật đo gas

    // ---------- Thực hiện phép đo ----------
    bool start_forced_measurement();                // Chỉnh heater rồi ra lệnh "đo 1 lần"
    bool wait_until_measurement_ready();            // Chờ cờ "có dữ liệu mới" (tối đa ~500 ms)
    bool read_raw_measurement(RawMeasurement &out_raw_measurement);
    RawMeasurement decode_raw_data(const uint8_t *raw_data) const;   // Tách 15 byte thành từng giá trị

    // ---------- Công thức bù: đổi giá trị ADC thô sang đơn vị thực (theo datasheet) ----------
    uint8_t calculate_heater_resistance_register_value(uint16_t target_temperature_celsius,
                                                       int ambient_temperature_celsius) const;
    float calculate_temperature_celsius(uint32_t raw_temperature_adc, float &out_temperature_fine) const;
    float calculate_pressure_hectopascal(uint32_t raw_pressure_adc, float temperature_fine) const;
    float calculate_humidity_percent(uint16_t raw_humidity_adc, float temperature_celsius) const;
    float calculate_gas_resistance_ohm(uint16_t gas_adc_value, uint8_t gas_range_index) const;

    i2c_master_bus_handle_t i2c_bus_handle_;
    i2c_master_dev_handle_t sensor_device_handle_ = nullptr;
    CalibrationCoefficients calibration_;
    bool  is_initialized_ = false;
    float last_temperature_celsius_ = 25.0f;   // Dùng để chỉnh heater cho lần đo kế tiếp
    bool  is_bme688_variant_ = true;           // true: BME688 (gas "high"), false: BME680 (gas "low")
};