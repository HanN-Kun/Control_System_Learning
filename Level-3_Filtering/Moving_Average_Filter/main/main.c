#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define MPU6050_ADDRESS      0x68
#define I2C_SDA_GPIO         21
#define I2C_SCL_GPIO         22
#define I2C_FREQUENCY_HZ     100000

#define MPU_REG_GYRO_XOUT_H  0x43
#define MPU_REG_CONFIG       0x1A
#define MPU_REG_GYRO_CONFIG  0x1B
#define MPU_REG_PWR_MGMT_1   0x6B

#define GYRO_SENSITIVITY     131.0f
#define SAMPLE_PERIOD_MS     10
#define WINDOW_SIZE          10

static const char *TAG = "MOVING_AVG";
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

    ESP_ERROR_CHECK(mpu_write_register(MPU_REG_PWR_MGMT_1, 0x00));
    ESP_ERROR_CHECK(mpu_write_register(MPU_REG_CONFIG, 0x03));

    // FS_SEL = 0: ±250 degrees per second.
    ESP_ERROR_CHECK(mpu_write_register(MPU_REG_GYRO_CONFIG, 0x00));

    vTaskDelay(pdMS_TO_TICKS(100));

    float samples[WINDOW_SIZE] = {0};
    float moving_sum = 0.0f;
    int sample_index = 0;
    int sample_count = 0;
    int log_counter = 0;

    TickType_t last_wake_time = xTaskGetTickCount();

    ESP_LOGI(TAG, "Sampling X-axis gyro at 100 Hz; average window = 10 samples");

    while (1) {
        uint8_t gyro_data[2];

        ESP_ERROR_CHECK(
            mpu_read_registers(
                MPU_REG_GYRO_XOUT_H,
                gyro_data,
                sizeof(gyro_data)
            )
        );

        const int16_t raw_x =
            combine_bytes(gyro_data[0], gyro_data[1]);

        const float raw_rate_dps =
            (float)raw_x / GYRO_SENSITIVITY;

        if (sample_count == WINDOW_SIZE) {
            moving_sum -= samples[sample_index];
        } else {
            sample_count++;
        }

        samples[sample_index] = raw_rate_dps;
        moving_sum += raw_rate_dps;

        sample_index = (sample_index + 1) % WINDOW_SIZE;

        log_counter++;
        if (log_counter >= 10) {
            const float filtered_rate_dps =
                moving_sum / (float)sample_count;

            ESP_LOGI(
                TAG,
                "Raw X rate=%+.3f deg/s, moving average=%+.3f deg/s",
                raw_rate_dps,
                filtered_rate_dps
            );

            log_counter = 0;
        }

        vTaskDelayUntil(
            &last_wake_time,
            pdMS_TO_TICKS(SAMPLE_PERIOD_MS)
        );
    }
}