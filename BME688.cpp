#include "BME688.hpp"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {
/* ---------- Địa chỉ thanh ghi ---------- */
constexpr uint8_t BME_REGISTER_CHIP_ID                = 0xD0;  // Mã nhận dạng chip
constexpr uint8_t BME_REGISTER_SOFT_RESET             = 0xE0;  // Ghi 0xB6 để reset chip
constexpr uint8_t BME_REGISTER_VARIANT_ID             = 0xF0;  // 0x00 = BME680, 0x01 = BME688
constexpr uint8_t BME_REGISTER_MEASUREMENT_STATUS     = 0x1D;  // Bit 7 = có dữ liệu mới
constexpr uint8_t BME_REGISTER_MEASUREMENT_DATA_START = 0x1F;  // Bắt đầu vùng dữ liệu đo
constexpr uint8_t BME_REGISTER_HEATER_RESISTANCE_0    = 0x5A;  // Điện trở heater của profile 0
constexpr uint8_t BME_REGISTER_HEATER_DURATION_0      = 0x64;  // Thời gian đốt heater của profile 0
constexpr uint8_t BME_REGISTER_CONTROL_GAS_0          = 0x70;  // Điều khiển heater
constexpr uint8_t BME_REGISTER_CONTROL_GAS_1          = 0x71;  // Bật đo gas + chọn profile
constexpr uint8_t BME_REGISTER_CONTROL_HUMIDITY       = 0x72;  // Độ chính xác đo độ ẩm
constexpr uint8_t BME_REGISTER_CONTROL_MEASUREMENT    = 0x74;  // Độ chính xác đo nhiệt/áp suất + chế độ
constexpr uint8_t BME_REGISTER_CONFIG                 = 0x75;  // Bộ lọc IIR

/* ---------- Vùng hệ số hiệu chuẩn trong chip ---------- */
constexpr uint8_t BME_REGISTER_CALIB_TEMP_PRESSURE_START = 0x8A;
constexpr size_t  BME_CALIB_TEMP_PRESSURE_BYTE_COUNT     = 24;
constexpr uint8_t BME_REGISTER_CALIB_HUMIDITY_GAS_START  = 0xE1;
constexpr size_t  BME_CALIB_HUMIDITY_GAS_BYTE_COUNT      = 14;
constexpr uint8_t BME_REGISTER_CALIB_HEATER_START        = 0x00;
constexpr size_t  BME_CALIB_HEATER_BYTE_COUNT            = 5;

/* ---------- Giá trị ghi vào thanh ghi ---------- */
constexpr uint8_t BME_EXPECTED_CHIP_ID                = 0x61;  // Mã chip BME688/BME680
constexpr uint8_t BME_VARIANT_ID_BME688               = 0x01;
constexpr uint8_t BME_SOFT_RESET_COMMAND              = 0xB6;
constexpr uint8_t BME_HUMIDITY_OVERSAMPLING_X1        = 0x01;
constexpr uint8_t BME_IIR_FILTER_COEFFICIENT_3        = 0x08;
constexpr uint8_t BME_FORCED_MODE_TEMP_X1_PRESSURE_X1 = 0x25;  // Nhiệt x1, áp suất x1, chế độ forced
constexpr uint8_t BME_HEATER_PROFILE_0_SELECTED       = 0x00;
constexpr uint8_t BME_RUN_GAS_ENABLED_BME688          = 0x20;  // Bit 5 trên BME688
constexpr uint8_t BME_RUN_GAS_ENABLED_BME680          = 0x10;  // Bit 4 trên BME680
constexpr uint8_t BME_HEATER_DURATION_100_MS          = 0x59;  // Mã thời gian đốt ~100 ms
constexpr uint8_t BME_NEW_DATA_AVAILABLE_MASK         = 0x80;

/* ---------- Thông số vận hành ---------- */
constexpr int      BME_I2C_TRANSACTION_TIMEOUT_MS        = 500;
constexpr uint32_t BME_I2C_CLOCK_SPEED_HZ                = 100000;
constexpr uint16_t BME_HEATER_TARGET_TEMPERATURE_CELSIUS = 320;   // Đốt cảm biến gas ở 320°C
constexpr int      BME_MAX_HEATER_TARGET_TEMPERATURE     = 400;
constexpr int      BME_INITIAL_AMBIENT_TEMPERATURE       = 25;
constexpr int      BME_DATA_READY_POLL_COUNT             = 50;
constexpr int      BME_DATA_READY_POLL_INTERVAL_MS       = 10;
constexpr int      BME_SOFT_RESET_DELAY_MS               = 50;

/* ---------- Bố cục vùng dữ liệu đo (đọc 15 byte từ thanh ghi 0x1F) ----------
 *   byte 0-2   : áp suất thô (20 bit)
 *   byte 3-5   : nhiệt độ thô (20 bit)
 *   byte 6-7   : độ ẩm thô (16 bit)
 *   byte 11-12 : gas của BME680
 *   byte 13-14 : gas của BME688 */
constexpr size_t  BME_MEASUREMENT_DATA_BYTE_COUNT  = 15;
constexpr size_t  BME_PRESSURE_DATA_INDEX          = 0;
constexpr size_t  BME_TEMPERATURE_DATA_INDEX       = 3;
constexpr size_t  BME_HUMIDITY_DATA_INDEX          = 6;
constexpr size_t  BME_GAS_DATA_INDEX_BME688        = 13;
constexpr size_t  BME_GAS_DATA_INDEX_BME680        = 11;
constexpr uint8_t BME_GAS_MEASUREMENT_VALID_MASK   = 0x20;  // Bit "gas_valid"
constexpr uint8_t BME_HEATER_STABLE_MASK           = 0x10;  // Bit "heat_stab"

/* ---------- Giá trị áp suất dự phòng ---------- */
constexpr float BME_DEFAULT_PRESSURE_HECTOPASCAL       = 1013.25f;  // Áp suất mực nước biển
constexpr float BME_MIN_PLAUSIBLE_PRESSURE_HECTOPASCAL = 300.0f;
constexpr float BME_MAX_PLAUSIBLE_PRESSURE_HECTOPASCAL = 1200.0f;

/* ====================================================================
 * HÀM PHỤ: GHÉP BYTE
 * ==================================================================== */

/* Ghép 2 byte thành số 16 bit. Byte thấp nằm trước (little-endian). */
inline uint16_t read_uint16_little_endian(const uint8_t *bytes, size_t low_byte_index) {
    return static_cast<uint16_t>((bytes[low_byte_index + 1] << 8) | bytes[low_byte_index]);
}

inline int16_t read_int16_little_endian(const uint8_t *bytes, size_t low_byte_index) {
    return static_cast<int16_t>(read_uint16_little_endian(bytes, low_byte_index));
}

/* Ghép 3 byte thành giá trị ADC 20 bit (4 bit cuối của byte thứ 3 bị bỏ) */
inline uint32_t combine_20_bit_adc(const uint8_t *bytes) {
    return (static_cast<uint32_t>(bytes[0]) << 12) |
           (static_cast<uint32_t>(bytes[1]) << 4) |
           (bytes[2] >> 4);
}

/* ====================================================================
 * HÀM PHỤ: TÍNH ĐIỆN TRỞ GAS (mỗi dòng chip một công thức riêng)
 * ==================================================================== */

float calculate_bme688_gas_resistance_ohm(uint16_t gas_adc_value, uint8_t gas_range_index) {
    const float range_scale_factor     = static_cast<float>(262144 >> gas_range_index);
    const float adc_scaled_denominator = (static_cast<float>(gas_adc_value) - 512.0f) * 3.0f + 4096.0f;

    if (adc_scaled_denominator <= 0.0f) return 0.0f;
    return (1000000.0f * range_scale_factor) / adc_scaled_denominator;
}

float calculate_bme680_gas_resistance_ohm(uint16_t gas_adc_value, uint8_t gas_range_index,
                                          int8_t range_switching_error) {
    // Hai bảng tra theo "gas range" do Bosch cung cấp
    static const uint32_t BME680_RANGE_LOOKUP_TABLE_1[16] = {
        2147483647u, 2147483647u, 2147483647u, 2147483647u, 2147483647u, 2126008810u, 2147483647u, 2130303777u,
        2147483647u, 2147483647u, 2143188679u, 2136746228u, 2147483647u, 2126008810u, 2147483647u, 2147483647u
    };
    static const uint32_t BME680_RANGE_LOOKUP_TABLE_2[16] = {
        4096000000u, 2048000000u, 1024000000u, 512000000u, 255744255u, 127110228u, 64000000u, 32258064u,
        16016016u,   8000000u,    4000000u,    2000000u,   1000000u,   500000u,    250000u,   125000u
    };

    const int64_t switching_base  = 1340 + static_cast<int64_t>(range_switching_error) * 5;
    const int64_t lookup_value_1  = BME680_RANGE_LOOKUP_TABLE_1[gas_range_index];
    const uint64_t range_switching_term = static_cast<uint64_t>(switching_base * lookup_value_1) >> 16;

    const int64_t adc_term =
        (static_cast<int64_t>(gas_adc_value) << 15) - 16777216 + static_cast<int64_t>(range_switching_term);
    if (adc_term <= 0) return 0.0f;

    const uint64_t numerator_term =
        (static_cast<uint64_t>(BME680_RANGE_LOOKUP_TABLE_2[gas_range_index]) * range_switching_term) >> 9;

    return static_cast<float>((numerator_term + (static_cast<uint64_t>(adc_term) >> 1)) /
                              static_cast<uint64_t>(adc_term));
}

}  // namespace

/* ====================================================================
 * VÒNG ĐỜI ĐỐI TƯỢNG
 * ==================================================================== */
Bme688EnvironmentSensor::Bme688EnvironmentSensor(i2c_master_bus_handle_t i2c_bus_handle)
    : i2c_bus_handle_(i2c_bus_handle) {}

Bme688EnvironmentSensor::~Bme688EnvironmentSensor() { disconnect_from_sensor(); }

/* ====================================================================
 * GIAO TIẾP I2C
 * ==================================================================== */
esp_err_t Bme688EnvironmentSensor::read_registers(uint8_t start_register_address,
                                                  uint8_t *out_data, size_t byte_count) {
    if (!sensor_device_handle_) return ESP_ERR_INVALID_STATE;
    return i2c_master_transmit_receive(sensor_device_handle_, &start_register_address, 1,
                                       out_data, byte_count, BME_I2C_TRANSACTION_TIMEOUT_MS);
}

esp_err_t Bme688EnvironmentSensor::write_register(uint8_t register_address, uint8_t value_to_write) {
    if (!sensor_device_handle_) return ESP_ERR_INVALID_STATE;
    uint8_t bytes_to_send[2] = {register_address, value_to_write};
    return i2c_master_transmit(sensor_device_handle_, bytes_to_send, 2, BME_I2C_TRANSACTION_TIMEOUT_MS);
}

void Bme688EnvironmentSensor::disconnect_from_sensor() {
    if (sensor_device_handle_) {
        i2c_master_bus_rm_device(sensor_device_handle_);
        sensor_device_handle_ = nullptr;
    }
}

bool Bme688EnvironmentSensor::connect_at_address(uint8_t i2c_address) {
    disconnect_from_sensor();

    i2c_device_config_t device_config = {};
    device_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    device_config.device_address  = i2c_address;
    device_config.scl_speed_hz    = BME_I2C_CLOCK_SPEED_HZ;

    if (i2c_master_bus_add_device(i2c_bus_handle_, &device_config, &sensor_device_handle_) != ESP_OK) {
        sensor_device_handle_ = nullptr;
        return false;
    }

    // Đọc chip ID để chắc chắn đúng là BME688/BME680
    uint8_t chip_id = 0;
    if (read_registers(BME_REGISTER_CHIP_ID, &chip_id, 1) != ESP_OK || chip_id != BME_EXPECTED_CHIP_ID) {
        disconnect_from_sensor();
        return false;
    }
    return true;
}

/* ====================================================================
 * KHỞI TẠO
 * ==================================================================== */
bool Bme688EnvironmentSensor::initialize() {
    is_initialized_ = false;

    // Thử địa chỉ 0x77 trước, không được thì thử 0x76
    if (!connect_at_address(BME_I2C_ADDRESS_SDO_HIGH) && !connect_at_address(BME_I2C_ADDRESS_SDO_LOW)) {
        return false;
    }

    write_register(BME_REGISTER_SOFT_RESET, BME_SOFT_RESET_COMMAND);
    vTaskDelay(pdMS_TO_TICKS(BME_SOFT_RESET_DELAY_MS));

    if (!load_calibration_coefficients()) return false;

    configure_measurement_settings();
    is_initialized_ = true;
    return true;
}

/* ---------- Đọc hệ số hiệu chuẩn ---------- */
bool Bme688EnvironmentSensor::load_calibration_coefficients() {
    uint8_t temp_pressure_bytes[BME_CALIB_TEMP_PRESSURE_BYTE_COUNT];
    uint8_t humidity_gas_bytes[BME_CALIB_HUMIDITY_GAS_BYTE_COUNT];
    uint8_t heater_bytes[BME_CALIB_HEATER_BYTE_COUNT];

    const esp_err_t temp_pressure_result = read_registers(
        BME_REGISTER_CALIB_TEMP_PRESSURE_START, temp_pressure_bytes, BME_CALIB_TEMP_PRESSURE_BYTE_COUNT);
    const esp_err_t humidity_gas_result = read_registers(
        BME_REGISTER_CALIB_HUMIDITY_GAS_START, humidity_gas_bytes, BME_CALIB_HUMIDITY_GAS_BYTE_COUNT);
    const esp_err_t heater_result = read_registers(
        BME_REGISTER_CALIB_HEATER_START, heater_bytes, BME_CALIB_HEATER_BYTE_COUNT);

    if (temp_pressure_result != ESP_OK || humidity_gas_result != ESP_OK || heater_result != ESP_OK) {
        return false;
    }

    parse_temperature_coefficients(temp_pressure_bytes, humidity_gas_bytes);
    parse_pressure_coefficients(temp_pressure_bytes);
    parse_humidity_coefficients(humidity_gas_bytes);
    parse_gas_heater_coefficients(humidity_gas_bytes, heater_bytes);
    return true;
}

void Bme688EnvironmentSensor::parse_temperature_coefficients(const uint8_t *temp_pressure_bytes,
                                                             const uint8_t *humidity_gas_bytes) {
    calibration_.temperature_coeff_1 = read_uint16_little_endian(humidity_gas_bytes, 8);   // Nằm ở khối ẩm-gas
    calibration_.temperature_coeff_2 = read_int16_little_endian(temp_pressure_bytes, 0);
    calibration_.temperature_coeff_3 = static_cast<int8_t>(temp_pressure_bytes[2]);
}

void Bme688EnvironmentSensor::parse_pressure_coefficients(const uint8_t *temp_pressure_bytes) {
    const uint8_t *bytes = temp_pressure_bytes;
    calibration_.pressure_coeff_1  = read_uint16_little_endian(bytes, 4);
    calibration_.pressure_coeff_2  = read_int16_little_endian(bytes, 6);
    calibration_.pressure_coeff_3  = static_cast<int8_t>(bytes[8]);
    calibration_.pressure_coeff_4  = read_int16_little_endian(bytes, 10);
    calibration_.pressure_coeff_5  = read_int16_little_endian(bytes, 12);
    calibration_.pressure_coeff_7  = static_cast<int8_t>(bytes[14]);   // coeff 7 đứng trước coeff 6
    calibration_.pressure_coeff_6  = static_cast<int8_t>(bytes[15]);
    calibration_.pressure_coeff_8  = read_int16_little_endian(bytes, 18);
    calibration_.pressure_coeff_9  = read_int16_little_endian(bytes, 20);
    calibration_.pressure_coeff_10 = bytes[22];
}

void Bme688EnvironmentSensor::parse_humidity_coefficients(const uint8_t *humidity_gas_bytes) {
    const uint8_t *bytes = humidity_gas_bytes;

    // coeff 1 và coeff 2 mỗi cái 12 bit, chung nhau byte số 1 (mỗi cái lấy 4 bit)
    calibration_.humidity_coeff_2 = static_cast<uint16_t>((bytes[0] << 4) | (bytes[1] >> 4));
    calibration_.humidity_coeff_1 = static_cast<uint16_t>((bytes[2] << 4) | (bytes[1] & 0x0F));

    calibration_.humidity_coeff_3 = static_cast<int8_t>(bytes[3]);
    calibration_.humidity_coeff_4 = static_cast<int8_t>(bytes[4]);
    calibration_.humidity_coeff_5 = static_cast<int8_t>(bytes[5]);
    calibration_.humidity_coeff_6 = bytes[6];
    calibration_.humidity_coeff_7 = static_cast<int8_t>(bytes[7]);
}

void Bme688EnvironmentSensor::parse_gas_heater_coefficients(const uint8_t *humidity_gas_bytes,
                                                            const uint8_t *heater_bytes) {
    calibration_.gas_heater_coeff_2 = read_int16_little_endian(humidity_gas_bytes, 10);
    calibration_.gas_heater_coeff_1 = static_cast<int8_t>(humidity_gas_bytes[12]);
    calibration_.gas_heater_coeff_3 = static_cast<int8_t>(humidity_gas_bytes[13]);

    calibration_.heater_resistance_value = static_cast<int8_t>(heater_bytes[0]);
    calibration_.heater_resistance_range = (heater_bytes[2] & 0x30) >> 4;   // Lấy bit 5:4

    // Lấy bit 7:4 và giữ nguyên dấu âm/dương (số có dấu 4 bit)
    const int8_t upper_nibble_signed = static_cast<int8_t>(heater_bytes[4] & 0xF0);
    calibration_.gas_range_switching_error = static_cast<int8_t>(upper_nibble_signed >> 4);
}

/* ---------- Cấu hình chip ---------- */
void Bme688EnvironmentSensor::detect_chip_variant() {
    uint8_t variant_id = BME_VARIANT_ID_BME688;
    if (read_registers(BME_REGISTER_VARIANT_ID, &variant_id, 1) == ESP_OK) {
        is_bme688_variant_ = (variant_id == BME_VARIANT_ID_BME688);
    }
}

void Bme688EnvironmentSensor::configure_measurement_settings() {
    write_register(BME_REGISTER_CONTROL_HUMIDITY, BME_HUMIDITY_OVERSAMPLING_X1);   // Bật đo độ ẩm
    write_register(BME_REGISTER_CONFIG, BME_IIR_FILTER_COEFFICIENT_3);             // Bộ lọc IIR làm mượt nhiễu

    detect_chip_variant();   // Công thức gas của BME688 và BME680 khác nhau

    // Cấu hình heater: 320°C trong ~100 ms
    write_register(BME_REGISTER_HEATER_RESISTANCE_0,
                   calculate_heater_resistance_register_value(BME_HEATER_TARGET_TEMPERATURE_CELSIUS,
                                                              BME_INITIAL_AMBIENT_TEMPERATURE));
    write_register(BME_REGISTER_HEATER_DURATION_0, BME_HEATER_DURATION_100_MS);
    write_register(BME_REGISTER_CONTROL_GAS_0, BME_HEATER_PROFILE_0_SELECTED);
    write_register(BME_REGISTER_CONTROL_GAS_1,
                   is_bme688_variant_ ? BME_RUN_GAS_ENABLED_BME688 : BME_RUN_GAS_ENABLED_BME680);
}

/* ====================================================================
 * THỰC HIỆN PHÉP ĐO
 *
 * Các bước của read_measurement():
 *   1. Ra lệnh đo 1 lần (start_forced_measurement)
 *   2. Chờ chip đo xong và đọc dữ liệu thô (read_raw_measurement)
 *   3. Đổi dữ liệu thô sang đơn vị thực (các hàm calculate_...)
 * ==================================================================== */
bool Bme688EnvironmentSensor::read_measurement(Bme688Measurement &out_measurement) {
    out_measurement = Bme688Measurement{};

    if (!is_initialized_ && !initialize()) return false;

    RawMeasurement raw_measurement;
    if (!start_forced_measurement() || !read_raw_measurement(raw_measurement)) {
        is_initialized_ = false;   // Lần đo sau sẽ khởi tạo lại cảm biến
        return false;
    }

    // Nhiệt độ phải tính trước vì công thức áp suất cần "temperature_fine"
    float temperature_fine = 0.0f;
    out_measurement.temperature_celsius =
        calculate_temperature_celsius(raw_measurement.temperature_adc, temperature_fine);
    last_temperature_celsius_ = out_measurement.temperature_celsius;

    out_measurement.pressure_hectopascal =
        calculate_pressure_hectopascal(raw_measurement.pressure_adc, temperature_fine);
    out_measurement.humidity_percent =
        calculate_humidity_percent(raw_measurement.humidity_adc, out_measurement.temperature_celsius);

    if (raw_measurement.is_gas_valid) {
        out_measurement.gas_resistance_ohm =
            calculate_gas_resistance_ohm(raw_measurement.gas_adc, raw_measurement.gas_range_index);
        out_measurement.is_gas_resistance_valid = (out_measurement.gas_resistance_ohm > 0.0f);
    }
    return true;
}

bool Bme688EnvironmentSensor::start_forced_measurement() {
    // Chỉnh heater theo nhiệt độ môi trường của lần đo trước
    write_register(BME_REGISTER_HEATER_RESISTANCE_0,
                   calculate_heater_resistance_register_value(BME_HEATER_TARGET_TEMPERATURE_CELSIUS,
                                                              static_cast<int>(last_temperature_celsius_)));

    // Ra lệnh đo 1 lần
    return write_register(BME_REGISTER_CONTROL_MEASUREMENT, BME_FORCED_MODE_TEMP_X1_PRESSURE_X1) == ESP_OK;
}

bool Bme688EnvironmentSensor::wait_until_measurement_ready() {
    uint8_t status_byte = 0;
    for (int attempt = 0; attempt < BME_DATA_READY_POLL_COUNT; attempt++) {
        if (read_registers(BME_REGISTER_MEASUREMENT_STATUS, &status_byte, 1) == ESP_OK &&
            (status_byte & BME_NEW_DATA_AVAILABLE_MASK)) {
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(BME_DATA_READY_POLL_INTERVAL_MS));
    }
    return false;
}

bool Bme688EnvironmentSensor::read_raw_measurement(RawMeasurement &out_raw_measurement) {
    if (!wait_until_measurement_ready()) return false;

    uint8_t raw_data[BME_MEASUREMENT_DATA_BYTE_COUNT];
    if (read_registers(BME_REGISTER_MEASUREMENT_DATA_START, raw_data, sizeof(raw_data)) != ESP_OK) {
        return false;
    }

    out_raw_measurement = decode_raw_data(raw_data);
    return true;
}

Bme688EnvironmentSensor::RawMeasurement
Bme688EnvironmentSensor::decode_raw_data(const uint8_t *raw_data) const {
    RawMeasurement raw_measurement;

    raw_measurement.pressure_adc    = combine_20_bit_adc(&raw_data[BME_PRESSURE_DATA_INDEX]);
    raw_measurement.temperature_adc = combine_20_bit_adc(&raw_data[BME_TEMPERATURE_DATA_INDEX]);
    raw_measurement.humidity_adc    = static_cast<uint16_t>(
        (raw_data[BME_HUMIDITY_DATA_INDEX] << 8) | raw_data[BME_HUMIDITY_DATA_INDEX + 1]);

    // Dữ liệu gas nằm ở vị trí khác nhau giữa BME688 và BME680
    const size_t gas_index = is_bme688_variant_ ? BME_GAS_DATA_INDEX_BME688 : BME_GAS_DATA_INDEX_BME680;
    const uint8_t gas_high_byte = raw_data[gas_index];
    const uint8_t gas_low_byte  = raw_data[gas_index + 1];

    raw_measurement.gas_adc         = static_cast<uint16_t>((gas_high_byte << 2) | (gas_low_byte >> 6));
    raw_measurement.gas_range_index = gas_low_byte & 0x0F;

    const uint8_t required_bits = BME_GAS_MEASUREMENT_VALID_MASK | BME_HEATER_STABLE_MASK;
    raw_measurement.is_gas_valid = ((gas_low_byte & required_bits) == required_bits);

    return raw_measurement;
}

/* ====================================================================
 * CÔNG THỨC BÙ (theo datasheet Bosch)
 * ==================================================================== */

/* Heater: tính giá trị thanh ghi để cuộn đốt đạt đúng nhiệt độ mục tiêu */
uint8_t Bme688EnvironmentSensor::calculate_heater_resistance_register_value(
        uint16_t target_temperature_celsius, int ambient_temperature_celsius) const {
    if (target_temperature_celsius > BME_MAX_HEATER_TARGET_TEMPERATURE) {
        target_temperature_celsius = BME_MAX_HEATER_TARGET_TEMPERATURE;
    }

    const int32_t gas_heater_coeff_1 = calibration_.gas_heater_coeff_1;
    const int32_t gas_heater_coeff_2 = calibration_.gas_heater_coeff_2;
    const int32_t gas_heater_coeff_3 = calibration_.gas_heater_coeff_3;
    const int32_t target_temperature = target_temperature_celsius;

    // Bước 1: phần bù theo nhiệt độ môi trường
    const int32_t ambient_offset_term = ((ambient_temperature_celsius * gas_heater_coeff_3) / 1000) * 256;

    // Bước 2: phần quy đổi nhiệt độ mục tiêu sang điện trở
    const int32_t scaled_target =
        (((gas_heater_coeff_2 + 154009) * target_temperature * 5) / 100 + 3276800) / 10;
    const int32_t heater_gain_term = (gas_heater_coeff_1 + 784) * scaled_target;

    // Bước 3: ghép lại và chuẩn hóa theo hệ số riêng của chip
    const int32_t combined_term       = ambient_offset_term + (heater_gain_term >> 1);
    const int32_t range_adjusted_term = combined_term / (calibration_.heater_resistance_range + 4);
    const int32_t divisor_term        = 131 * static_cast<int32_t>(calibration_.heater_resistance_value) + 65536;

    const int32_t heater_resistance_x100 = ((range_adjusted_term / divisor_term) - 250) * 34;
    return static_cast<uint8_t>((heater_resistance_x100 + 50) / 100);
}

/* Nhiệt độ (°C). Ngoài ra trả về temperature_fine để dùng cho công thức áp suất. */
float Bme688EnvironmentSensor::calculate_temperature_celsius(uint32_t raw_temperature_adc,
                                                             float &out_temperature_fine) const {
    const float raw_adc = static_cast<float>(raw_temperature_adc);
    const float coeff_1 = calibration_.temperature_coeff_1;
    const float coeff_2 = calibration_.temperature_coeff_2;
    const float coeff_3 = calibration_.temperature_coeff_3;

    const float scaled_coarse = raw_adc / 16384.0f  - coeff_1 / 1024.0f;
    const float scaled_fine   = raw_adc / 131072.0f - coeff_1 / 8192.0f;

    const float linear_term    = scaled_coarse * coeff_2;
    const float quadratic_term = (scaled_fine * scaled_fine) * (coeff_3 * 16.0f);

    out_temperature_fine = linear_term + quadratic_term;
    return out_temperature_fine / 5120.0f;
}

/* Áp suất (hPa) */
float Bme688EnvironmentSensor::calculate_pressure_hectopascal(uint32_t raw_pressure_adc,
                                                              float temperature_fine) const {
    const float coeff_1  = calibration_.pressure_coeff_1;
    const float coeff_2  = calibration_.pressure_coeff_2;
    const float coeff_3  = calibration_.pressure_coeff_3;
    const float coeff_4  = calibration_.pressure_coeff_4;
    const float coeff_5  = calibration_.pressure_coeff_5;
    const float coeff_6  = calibration_.pressure_coeff_6;
    const float coeff_7  = calibration_.pressure_coeff_7;
    const float coeff_8  = calibration_.pressure_coeff_8;
    const float coeff_9  = calibration_.pressure_coeff_9;
    const float coeff_10 = calibration_.pressure_coeff_10;

    // Bước 1: đại lượng cơ sở suy ra từ nhiệt độ
    const float temperature_base = (temperature_fine / 2.0f) - 64000.0f;

    // Bước 2: độ lệch (offset) của cảm biến
    float offset_term = temperature_base * temperature_base * (coeff_6 / 131072.0f);
    offset_term += temperature_base * coeff_5 * 2.0f;
    offset_term  = (offset_term / 4.0f) + (coeff_4 * 65536.0f);

    // Bước 3: độ nhạy (sensitivity) của cảm biến
    const float quadratic_part = (coeff_3 * temperature_base * temperature_base) / 16384.0f;
    const float linear_part    = coeff_2 * temperature_base;
    const float sensitivity_term =
        (1.0f + ((quadratic_part + linear_part) / 524288.0f) / 32768.0f) * coeff_1;

    if (static_cast<int32_t>(sensitivity_term) == 0) return BME_DEFAULT_PRESSURE_HECTOPASCAL;  // Tránh chia cho 0

    // Bước 4: áp suất sơ bộ (đơn vị Pa)
    float pressure_pascal = 1048576.0f - static_cast<float>(raw_pressure_adc);
    pressure_pascal = ((pressure_pascal - (offset_term / 4096.0f)) * 6250.0f) / sensitivity_term;

    // Bước 5: hiệu chỉnh bậc 2 và bậc 3
    const float quadratic_correction = (coeff_9 * pressure_pascal * pressure_pascal) / 2147483648.0f;
    const float linear_correction    = pressure_pascal * (coeff_8 / 32768.0f);
    const float cubic_correction     = (pressure_pascal / 256.0f) * (pressure_pascal / 256.0f) *
                                       (pressure_pascal / 256.0f) * (coeff_10 / 131072.0f);
    pressure_pascal += (quadratic_correction + linear_correction + cubic_correction + coeff_7 * 128.0f) / 16.0f;

    // Bước 6: đổi sang hPa, loại bỏ giá trị vô lý
    const float pressure_hectopascal = pressure_pascal / 100.0f;
    if (pressure_hectopascal < BME_MIN_PLAUSIBLE_PRESSURE_HECTOPASCAL ||
        pressure_hectopascal > BME_MAX_PLAUSIBLE_PRESSURE_HECTOPASCAL) {
        return BME_DEFAULT_PRESSURE_HECTOPASCAL;
    }
    return pressure_hectopascal;
}

/* Độ ẩm tương đối (%) */
float Bme688EnvironmentSensor::calculate_humidity_percent(uint16_t raw_humidity_adc,
                                                          float temperature_celsius) const {
    const float coeff_1 = calibration_.humidity_coeff_1;
    const float coeff_2 = calibration_.humidity_coeff_2;
    const float coeff_3 = calibration_.humidity_coeff_3;
    const float coeff_4 = calibration_.humidity_coeff_4;
    const float coeff_5 = calibration_.humidity_coeff_5;
    const float coeff_6 = calibration_.humidity_coeff_6;
    const float coeff_7 = calibration_.humidity_coeff_7;
    const float temp    = temperature_celsius;

    // Bước 1: trừ độ lệch theo nhiệt độ
    const float humidity_after_offset =
        static_cast<float>(raw_humidity_adc) - ((coeff_1 * 16.0f) + ((coeff_3 / 2.0f) * temp));

    // Bước 2: nhân hệ số khuếch đại (cũng phụ thuộc nhiệt độ)
    const float gain = (coeff_2 / 262144.0f) *
                       (1.0f + ((coeff_4 / 16384.0f) * temp) + ((coeff_5 / 1048576.0f) * temp * temp));
    const float humidity_scaled = humidity_after_offset * gain;

    // Bước 3: hiệu chỉnh độ cong (phi tuyến)
    const float curvature = (coeff_6 / 16384.0f) + ((coeff_7 / 2097152.0f) * temp);
    const float humidity_compensated = humidity_scaled + (curvature * humidity_scaled * humidity_scaled);

    // Giới hạn trong khoảng 0-100%
    if (humidity_compensated < 0.0f)   return 0.0f;
    if (humidity_compensated > 100.0f) return 100.0f;
    return humidity_compensated;
}

/* Điện trở gas (Ohm): chọn công thức theo dòng chip */
float Bme688EnvironmentSensor::calculate_gas_resistance_ohm(uint16_t gas_adc_value,
                                                            uint8_t gas_range_index) const {
    if (is_bme688_variant_) {
        return calculate_bme688_gas_resistance_ohm(gas_adc_value, gas_range_index);
    }
    return calculate_bme680_gas_resistance_ohm(gas_adc_value, gas_range_index,
                                               calibration_.gas_range_switching_error);
}