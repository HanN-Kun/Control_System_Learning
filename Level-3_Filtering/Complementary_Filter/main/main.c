#include <stdint.h>
#include <math.h>

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define MPU6050_ADDRESS       0x68
#define I2C_SDA_GPIO          21
#define I2C_SCL_GPIO          22
#define I2C_FREQUENCY_HZ      100000

#define MPU_REG_ACCEL_XOUT_H  0x3B
#define MPU_REG_CONFIG        0x1A
#define MPU_REG_GYRO_CONFIG   0x1B
#define MPU_REG_ACCEL_CONFIG  0x1C
#define MPU_REG_PWR_MGMT_1    0x6B

#define GYRO_SENSITIVITY      131.0f
#define ACCEL_SENSITIVITY     16384.0f
#define RAD_TO_DEG            57.2957795f

#define SAMPLE_PERIOD_MS      10
#define CALIBRATION_SAMPLES   500
#define FILTER_ALPHA          0.98f

static const char *TAG = "COMPLEMENTARY";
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

static esp_err_t read_mpu_sample(int16_t accel[3], int16_t gyro[3])
{
    uint8_t data[14];

    esp_err_t result =
        mpu_read_registers(MPU_REG_ACCEL_XOUT_H, data, sizeof(data));

    if (result != ESP_OK) {
        return result;
    }

    accel[0] = combine_bytes(data[0], data[1]);
    accel[1] = combine_bytes(data[2], data[3]);
    accel[2] = combine_bytes(data[4], data[5]);

    // Bytes 6 and 7 are temperature; gyro data starts at byte 8.
    gyro[0] = combine_bytes(data[8], data[9]);
    gyro[1] = combine_bytes(data[10], data[11]);
    gyro[2] = combine_bytes(data[12], data[13]);

    return ESP_OK;
}

static void calculate_accel_angles(const int16_t accel[3],
                                   float *roll_deg,
                                   float *pitch_deg)
{
    const float ax_g = (float)accel[0] / ACCEL_SENSITIVITY;
    const float ay_g = (float)accel[1] / ACCEL_SENSITIVITY;
    const float az_g = (float)accel[2] / ACCEL_SENSITIVITY;

    *roll_deg = atan2f(ay_g, az_g) * RAD_TO_DEG;

    *pitch_deg =
        atan2f(-ax_g, sqrtf(ay_g * ay_g + az_g * az_g)) * RAD_TO_DEG;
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

    // Gyroscope ±250 deg/s and accelerometer ±2g.
    ESP_ERROR_CHECK(mpu_write_register(MPU_REG_GYRO_CONFIG, 0x00));
    ESP_ERROR_CHECK(mpu_write_register(MPU_REG_ACCEL_CONFIG, 0x00));

    vTaskDelay(pdMS_TO_TICKS(100));

    ESP_LOGI(TAG, "Keep the sensor still: gyro bias calibration started");

    int64_t gyro_sum[3] = {0, 0, 0};
    TickType_t calibration_wake_time = xTaskGetTickCount();

    for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
        int16_t accel[3];
        int16_t gyro[3];

        ESP_ERROR_CHECK(read_mpu_sample(accel, gyro));

        for (int axis = 0; axis < 3; axis++) {
            gyro_sum[axis] += gyro[axis];
        }

        vTaskDelayUntil(
            &calibration_wake_time,
            pdMS_TO_TICKS(SAMPLE_PERIOD_MS)
        );
    }

    float gyro_bias_raw[3];

    for (int axis = 0; axis < 3; axis++) {
        gyro_bias_raw[axis] =
            (float)gyro_sum[axis] / (float)CALIBRATION_SAMPLES;
    }

    ESP_LOGI(
        TAG,
        "Bias raw X=%.1f, Y=%.1f, Z=%.1f",
        gyro_bias_raw[0],
        gyro_bias_raw[1],
        gyro_bias_raw[2]
    );

    int16_t accel[3];
    int16_t gyro[3];
    ESP_ERROR_CHECK(read_mpu_sample(accel, gyro));

    float filtered_roll_deg;
    float filtered_pitch_deg;

    calculate_accel_angles(
        accel,
        &filtered_roll_deg,
        &filtered_pitch_deg
    );

    int64_t previous_time_us = esp_timer_get_time();
    TickType_t sample_wake_time = xTaskGetTickCount();
    int log_counter = 0;

    ESP_LOGI(TAG, "Complementary filter running");

    while (1) {
        vTaskDelayUntil(
            &sample_wake_time,
            pdMS_TO_TICKS(SAMPLE_PERIOD_MS)
        );

        ESP_ERROR_CHECK(read_mpu_sample(accel, gyro));

        const int64_t now_us = esp_timer_get_time();
        float dt = (float)(now_us - previous_time_us) / 1000000.0f;
        previous_time_us = now_us;

        if (dt <= 0.0f || dt > 0.1f) {
            dt = (float)SAMPLE_PERIOD_MS / 1000.0f;
        }

        const float gyro_x_dps =
            ((float)gyro[0] - gyro_bias_raw[0]) / GYRO_SENSITIVITY;

        const float gyro_y_dps =
            ((float)gyro[1] - gyro_bias_raw[1]) / GYRO_SENSITIVITY;

        float accel_roll_deg;
        float accel_pitch_deg;

        calculate_accel_angles(
            accel,
            &accel_roll_deg,
            &accel_pitch_deg
        );

        filtered_roll_deg =
            FILTER_ALPHA *
                (filtered_roll_deg + gyro_x_dps * dt) +
            (1.0f - FILTER_ALPHA) * accel_roll_deg;

        filtered_pitch_deg =
            FILTER_ALPHA *
                (filtered_pitch_deg + gyro_y_dps * dt) +
            (1.0f - FILTER_ALPHA) * accel_pitch_deg;

        log_counter++;

        if (log_counter >= 10) {
            ESP_LOGI(
                TAG,
                "dt=%.4f s | Acc roll/pitch=%+.1f/%+.1f deg | "
                "Filtered roll/pitch=%+.1f/%+.1f deg",
                dt,
                accel_roll_deg,
                accel_pitch_deg,
                filtered_roll_deg,
                filtered_pitch_deg
            );

            log_counter = 0;
        }
    }
}