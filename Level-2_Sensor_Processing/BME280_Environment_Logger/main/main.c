#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define I2C_SDA_GPIO       21
#define I2C_SCL_GPIO       22
#define I2C_FREQUENCY_HZ   100000

#define BME_REG_CALIB_00   0x88
#define BME_REG_HUM_CAL_1  0xE1
#define BME_REG_CHIP_ID    0xD0
#define BME_REG_CTRL_HUM   0xF2
#define BME_REG_CONFIG     0xF5
#define BME_REG_CTRL_MEAS  0xF4
#define BME_REG_DATA       0xF7

#define BME_CHIP_ID        0x60
#define LOG_PERIOD_MS      1000

static const char *TAG = "BME280";
static i2c_master_dev_handle_t bme_handle;

static uint16_t dig_T1;
static int16_t  dig_T2, dig_T3;
static uint16_t dig_P1;
static int16_t  dig_P2, dig_P3, dig_P4, dig_P5;
static int16_t  dig_P6, dig_P7, dig_P8, dig_P9;
static uint8_t  dig_H1, dig_H3;
static int16_t  dig_H2, dig_H4, dig_H5;
static int8_t   dig_H6;

static esp_err_t sensor_write_register(uint8_t reg, uint8_t value)
{
    const uint8_t data[2] = {reg, value};
    return i2c_master_transmit(bme_handle, data, sizeof(data), 1000);
}

static esp_err_t sensor_read_registers(uint8_t start_reg,
                                       uint8_t *data,
                                       size_t length)
{
    return i2c_master_transmit_receive(
        bme_handle, &start_reg, 1, data, length, 1000
    );
}

static uint16_t read_u16_le(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static int16_t read_s16_le(const uint8_t *data)
{
    return (int16_t)read_u16_le(data);
}

static int16_t sign_extend_12(uint16_t value)
{
    if (value & 0x0800) {
        value |= 0xF000;
    }

    return (int16_t)value;
}

static void load_calibration(void)
{
    uint8_t calib[24];
    uint8_t humidity_calib[7];
    uint8_t h1;

    ESP_ERROR_CHECK(
        sensor_read_registers(BME_REG_CALIB_00, calib, sizeof(calib))
    );
    ESP_ERROR_CHECK(
        sensor_read_registers(0xA1, &h1, 1)
    );
    ESP_ERROR_CHECK(
        sensor_read_registers(
            BME_REG_HUM_CAL_1,
            humidity_calib,
            sizeof(humidity_calib)
        )
    );

    dig_T1 = read_u16_le(&calib[0]);
    dig_T2 = read_s16_le(&calib[2]);
    dig_T3 = read_s16_le(&calib[4]);

    dig_P1 = read_u16_le(&calib[6]);
    dig_P2 = read_s16_le(&calib[8]);
    dig_P3 = read_s16_le(&calib[10]);
    dig_P4 = read_s16_le(&calib[12]);
    dig_P5 = read_s16_le(&calib[14]);
    dig_P6 = read_s16_le(&calib[16]);
    dig_P7 = read_s16_le(&calib[18]);
    dig_P8 = read_s16_le(&calib[20]);
    dig_P9 = read_s16_le(&calib[22]);

    dig_H1 = h1;
    dig_H2 = read_s16_le(&humidity_calib[0]);
    dig_H3 = humidity_calib[2];

    dig_H4 = sign_extend_12(
        ((uint16_t)humidity_calib[3] << 4) |
        (humidity_calib[4] & 0x0F)
    );

    dig_H5 = sign_extend_12(
        ((uint16_t)humidity_calib[5] << 4) |
        (humidity_calib[4] >> 4)
    );

    dig_H6 = (int8_t)humidity_calib[6];
}

static double compensate_temperature(int32_t adc_T, double *t_fine)
{
    const double var1 =
        (((double)adc_T / 16384.0) - ((double)dig_T1 / 1024.0)) * dig_T2;

    const double delta =
        ((double)adc_T / 131072.0) - ((double)dig_T1 / 8192.0);

    const double var2 = delta * delta * dig_T3;

    *t_fine = var1 + var2;
    return *t_fine / 5120.0;
}

static double compensate_pressure(int32_t adc_P, double t_fine)
{
    double var1 = (t_fine / 2.0) - 64000.0;
    double var2 = var1 * var1 * dig_P6 / 32768.0;

    var2 += var1 * dig_P5 * 2.0;
    var2 = (var2 / 4.0) + ((double)dig_P4 * 65536.0);

    var1 =
        (((double)dig_P3 * var1 * var1 / 524288.0) +
         ((double)dig_P2 * var1)) / 524288.0;

    var1 = (1.0 + var1 / 32768.0) * dig_P1;

    if (var1 == 0.0) {
        return 0.0;
    }

    double pressure = 1048576.0 - adc_P;
    pressure = (pressure - (var2 / 4096.0)) * 6250.0 / var1;

    var1 = (double)dig_P9 * pressure * pressure / 2147483648.0;
    var2 = pressure * dig_P8 / 32768.0;

    pressure += (var1 + var2 + dig_P7) / 16.0;

    return pressure;
}

static double compensate_humidity(int32_t adc_H, double t_fine)
{
    double humidity = t_fine - 76800.0;

    humidity =
        (adc_H - ((double)dig_H4 * 64.0 +
                  ((double)dig_H5 / 16384.0) * humidity)) *
        ((double)dig_H2 / 65536.0 *
         (1.0 + ((double)dig_H6 / 67108864.0) * humidity *
          (1.0 + ((double)dig_H3 / 67108864.0) * humidity)));

    humidity *= 1.0 - ((double)dig_H1 * humidity / 524288.0);

    if (humidity > 100.0) {
        humidity = 100.0;
    } else if (humidity < 0.0) {
        humidity = 0.0;
    }

    return humidity;
}

void app_main(void)
{
    const i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = I2C_SDA_GPIO,
        .scl_io_num = I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    i2c_master_bus_handle_t bus_handle;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &bus_handle));

    uint8_t address;

    if (i2c_master_probe(bus_handle, 0x76, 100) == ESP_OK) {
        address = 0x76;
    } else if (i2c_master_probe(bus_handle, 0x77, 100) == ESP_OK) {
        address = 0x77;
    } else {
        ESP_LOGE(TAG, "No sensor found at I2C address 0x76 or 0x77");
        return;
    }

    const i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = address,
        .scl_speed_hz = I2C_FREQUENCY_HZ,
    };

    ESP_ERROR_CHECK(
        i2c_master_bus_add_device(bus_handle, &device_config, &bme_handle)
    );

    uint8_t chip_id;
    ESP_ERROR_CHECK(
        sensor_read_registers(BME_REG_CHIP_ID, &chip_id, 1)
    );

    ESP_LOGI(TAG, "I2C address=0x%02X, chip ID=0x%02X", address, chip_id);

    if (chip_id != BME_CHIP_ID) {
        ESP_LOGE(TAG, "Unexpected chip ID; expected BME280 ID 0x60");
        return;
    }

    load_calibration();

    // Humidity oversampling x1.
    ESP_ERROR_CHECK(sensor_write_register(BME_REG_CTRL_HUM, 0x01));

    // Filter off; standby setting is unused in forced mode.
    ESP_ERROR_CHECK(sensor_write_register(BME_REG_CONFIG, 0x00));

    ESP_LOGI(TAG, "BME280 environmental logging started");

    while (1) {
        // Temperature x1, pressure x1, forced measurement mode.
        ESP_ERROR_CHECK(sensor_write_register(BME_REG_CTRL_MEAS, 0x25));

        // Allow the measurement to finish.
        vTaskDelay(pdMS_TO_TICKS(100));

        uint8_t data[8];
        ESP_ERROR_CHECK(
            sensor_read_registers(BME_REG_DATA, data, sizeof(data))
        );

        const int32_t raw_pressure =
            ((int32_t)data[0] << 12) |
            ((int32_t)data[1] << 4) |
            (data[2] >> 4);

        const int32_t raw_temperature =
            ((int32_t)data[3] << 12) |
            ((int32_t)data[4] << 4) |
            (data[5] >> 4);

        const int32_t raw_humidity =
            ((int32_t)data[6] << 8) |
            data[7];

        double t_fine;
        const double temperature_c =
            compensate_temperature(raw_temperature, &t_fine);

        const double pressure_pa =
            compensate_pressure(raw_pressure, t_fine);

        const double humidity_percent =
            compensate_humidity(raw_humidity, t_fine);

        ESP_LOGI(
            TAG,
            "Temperature=%.2f C, Pressure=%.2f hPa, Humidity=%.2f %%",
            temperature_c,
            pressure_pa / 100.0,
            humidity_percent
        );

        vTaskDelay(pdMS_TO_TICKS(LOG_PERIOD_MS));
    }
}