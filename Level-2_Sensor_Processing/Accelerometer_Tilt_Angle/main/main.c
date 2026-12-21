#include <stdint.h>
#include <math.h>

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define MPU6050_ADDRESS       0x68
#define I2C_SDA_GPIO          21
#define I2C_SCL_GPIO          22
#define I2C_FREQUENCY_HZ      100000

#define MPU_REG_ACCEL_XOUT_H  0x3B
#define MPU_REG_CONFIG        0x1A
#define MPU_REG_ACCEL_CONFIG  0x1C
#define MPU_REG_PWR_MGMT_1    0x6B
#define MPU_REG_WHO_AM_I      0x75

#define ACCEL_SENSITIVITY     16384.0f
#define RAD_TO_DEG            57.2957795f
#define AVERAGE_SAMPLES       16
#define OUTPUT_PERIOD_MS      500

static const char *TAG = "TILT_ANGLE";
static i2c_master_dev_handle_t mpu_handle;

static esp_err_t mpu_write_register(uint8_t reg, uint8_t value)
{
    const uint8_t data[2] = {reg, value};
    return i2c_master_transmit(mpu_handle, data, sizeof(data), 1000);
}

static esp_err_t mpu_read_registers(uint8_t start_reg,
                                    uint8_t *data,
                                    size_t length)
{
    return i2c_master_transmit_receive(
        mpu_handle, &start_reg, 1, data, length, 1000
    );
}

static int16_t combine_bytes(uint8_t high_byte, uint8_t low_byte)
{
    const uint16_t combined =
        ((uint16_t)high_byte << 8) | (uint16_t)low_byte;

    return (int16_t)combined;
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

    const i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_ADDRESS,
        .scl_speed_hz = I2C_FREQUENCY_HZ,
    };

    ESP_ERROR_CHECK(
        i2c_master_bus_add_device(bus_handle, &device_config, &mpu_handle)
    );

    uint8_t who_am_i = 0;
    ESP_ERROR_CHECK(mpu_read_registers(MPU_REG_WHO_AM_I, &who_am_i, 1));
    ESP_LOGI(TAG, "WHO_AM_I = 0x%02X", who_am_i);

    ESP_ERROR_CHECK(mpu_write_register(MPU_REG_PWR_MGMT_1, 0x00));
    ESP_ERROR_CHECK(mpu_write_register(MPU_REG_CONFIG, 0x03));

    // AFS_SEL = 0: accelerometer ±2g.
    ESP_ERROR_CHECK(mpu_write_register(MPU_REG_ACCEL_CONFIG, 0x00));

    vTaskDelay(pdMS_TO_TICKS(100));

    ESP_LOGI(TAG, "Hold still, then slowly tilt the sensor");

    while (1) {
        int64_t sum_x = 0;
        int64_t sum_y = 0;
        int64_t sum_z = 0;

        for (int i = 0; i < AVERAGE_SAMPLES; i++) {
            uint8_t data[6];

            ESP_ERROR_CHECK(
                mpu_read_registers(
                    MPU_REG_ACCEL_XOUT_H, data, sizeof(data)
                )
            );

            sum_x += combine_bytes(data[0], data[1]);
            sum_y += combine_bytes(data[2], data[3]);
            sum_z += combine_bytes(data[4], data[5]);
        }

        const float ax_g =
            ((float)sum_x / AVERAGE_SAMPLES) / ACCEL_SENSITIVITY;
        const float ay_g =
            ((float)sum_y / AVERAGE_SAMPLES) / ACCEL_SENSITIVITY;
        const float az_g =
            ((float)sum_z / AVERAGE_SAMPLES) / ACCEL_SENSITIVITY;

        const float roll_deg =
            atan2f(ay_g, az_g) * RAD_TO_DEG;

        const float pitch_deg =
            atan2f(-ax_g, sqrtf(ay_g * ay_g + az_g * az_g)) * RAD_TO_DEG;

        ESP_LOGI(
            TAG,
            "Ax=%.3f g, Ay=%.3f g, Az=%.3f g | Roll=%.1f deg, Pitch=%.1f deg",
            ax_g, ay_g, az_g, roll_deg, pitch_deg
        );

        vTaskDelay(pdMS_TO_TICKS(OUTPUT_PERIOD_MS));
    }
}