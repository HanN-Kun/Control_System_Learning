#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define MPU6050_ADDRESS       0x68

#define I2C_SDA_GPIO          21
#define I2C_SCL_GPIO          22
#define I2C_FREQUENCY_HZ      100000

#define MPU_REG_SMPLRT_DIV    0x19
#define MPU_REG_CONFIG        0x1A
#define MPU_REG_GYRO_CONFIG   0x1B
#define MPU_REG_GYRO_XOUT_H   0x43
#define MPU_REG_PWR_MGMT_1    0x6B
#define MPU_REG_WHO_AM_I      0x75

#define GYRO_SENSITIVITY      131.0f
#define SAMPLE_COUNT          500
#define SAMPLE_PERIOD_MS      10

static const char *TAG = "MPU_BIAS";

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
        mpu_handle,
        &start_reg,
        1,
        data,
        length,
        1000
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
        i2c_master_bus_add_device(
            bus_handle,
            &device_config,
            &mpu_handle
        )
    );

    uint8_t who_am_i = 0;
    ESP_ERROR_CHECK(mpu_read_registers(MPU_REG_WHO_AM_I, &who_am_i, 1));
    ESP_LOGI(TAG, "WHO_AM_I = 0x%02X", who_am_i);

    // Sensörü uyandır.
    ESP_ERROR_CHECK(mpu_write_register(MPU_REG_PWR_MGMT_1, 0x00));

    // DLPF ayarı ve yaklaşık 100 Hz örnekleme hızı.
    ESP_ERROR_CHECK(mpu_write_register(MPU_REG_CONFIG, 0x03));
    ESP_ERROR_CHECK(mpu_write_register(MPU_REG_SMPLRT_DIV, 9));

    // FS_SEL = 0: ±250 derece/saniye.
    ESP_ERROR_CHECK(mpu_write_register(MPU_REG_GYRO_CONFIG, 0x00));

    // Sensörün ayarlarının oturması için bekle.
    vTaskDelay(pdMS_TO_TICKS(100));

    int64_t sum[3] = {0, 0, 0};
    int16_t minimum[3] = {INT16_MAX, INT16_MAX, INT16_MAX};
    int16_t maximum[3] = {INT16_MIN, INT16_MIN, INT16_MIN};

    TickType_t last_wake_time = xTaskGetTickCount();

    ESP_LOGI(TAG, "Keep the sensor completely still for about 5 seconds");

    for (int sample = 0; sample < SAMPLE_COUNT; sample++) {
        uint8_t gyro_data[6];

        ESP_ERROR_CHECK(
            mpu_read_registers(
                MPU_REG_GYRO_XOUT_H,
                gyro_data,
                sizeof(gyro_data)
            )
        );

        const int16_t gyro[3] = {
            combine_bytes(gyro_data[0], gyro_data[1]),
            combine_bytes(gyro_data[2], gyro_data[3]),
            combine_bytes(gyro_data[4], gyro_data[5]),
        };

        for (int axis = 0; axis < 3; axis++) {
            sum[axis] += gyro[axis];

            if (gyro[axis] < minimum[axis]) {
                minimum[axis] = gyro[axis];
            }

            if (gyro[axis] > maximum[axis]) {
                maximum[axis] = gyro[axis];
            }
        }

        vTaskDelayUntil(
            &last_wake_time,
            pdMS_TO_TICKS(SAMPLE_PERIOD_MS)
        );
    }

    const char *axis_name[3] = {"X", "Y", "Z"};

    ESP_LOGI(TAG, "Calibration results from %d samples:", SAMPLE_COUNT);

    for (int axis = 0; axis < 3; axis++) {
        const float mean_raw =
            (float)sum[axis] / (float)SAMPLE_COUNT;

        const float bias_dps =
            mean_raw / GYRO_SENSITIVITY;

        const float range_dps =
            ((float)maximum[axis] - (float)minimum[axis])
            / GYRO_SENSITIVITY;

        ESP_LOGI(
            TAG,
            "%s: mean=%+.2f raw, bias=%+.4f deg/s, range=%.4f deg/s",
            axis_name[axis],
            mean_raw,
            bias_dps,
            range_dps
        );
    }
}