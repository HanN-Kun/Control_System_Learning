#include <math.h>
#include <stdio.h>
#include <string.h>

#include "driver/dac_oneshot.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define IMU_UART        UART_NUM_2
#define IMU_RX_GPIO     16
#define DIST_GPIO       GPIO_NUM_26
#define TS_MS           5               // 200 Hz
#define TS_S            (TS_MS / 1000.0f)
#define RUN_SAMPLES     2000            // 10 s
#define DISARM_MS       1000
#define LOG_EVERY       10              // 50 ms
#define STEP_DEG        20.0f
#define RATE_LIMIT      200.0f          // deg/s

typedef struct {
    const char *name;
    bool cascade;
    float kp_angle, kp_rate, ki_rate;
} config_t;

static const config_t configs[] = {
    {"ANGLE_P",  false, 0.04f, 0.0f,  0.0f},   // rate dongusu yok
    {"CAS_PP",   true,  4.0f,  0.01f, 0.0f},
    {"CAS_PPI",  true,  4.0f,  0.01f, 0.03f},
    {"CAS_FAST", true,  15.0f, 0.01f, 0.03f},  // dis dongu cok hizli
};

#define NUM_CONFIGS (sizeof(configs) / sizeof(configs[0]))

static const char *TAG = "HIL_CAS";
static float angle_deg, rate_dps;
static int64_t last_frame_us;
static dac_oneshot_handle_t dac;

static void tick_cb(void *arg)
{
    xTaskNotifyGive((TaskHandle_t)arg);
}

static void imu_poll(void)
{
    static uint8_t f[7];
    uint8_t buf[64];
    int n;

    while ((n = uart_read_bytes(IMU_UART, buf, sizeof(buf), 0)) > 0) {
        for (int i = 0; i < n; i++) {
            memmove(f, f + 1, sizeof(f) - 1);
            f[6] = buf[i];
            if (f[0] == 0xAA && f[1] == 0x55 &&
                f[6] == (f[2] ^ f[3] ^ f[4] ^ f[5])) {
                angle_deg = (int16_t)(f[2] | (f[3] << 8)) / 100.0f;
                rate_dps = (int16_t)(f[4] | (f[5] << 8)) / 10.0f;
                last_frame_us = esp_timer_get_time();
            }
        }
    }
}

static bool imu_fresh(void)
{
    return esp_timer_get_time() - last_frame_us < 50000;
}

// cmd: -1..1 tork komutu -> 0.15..3.15 V
static void write_cmd(float cmd)
{
    const float volts = 1.65f + 1.5f * cmd;
    ESP_ERROR_CHECK(dac_oneshot_output_voltage(
        dac, (uint8_t)lroundf(volts * 255.0f / 3.3f)));
}

static void disarm(void)
{
    ESP_ERROR_CHECK(gpio_set_level(DIST_GPIO, 0));
    ESP_ERROR_CHECK(dac_oneshot_output_voltage(dac, 0));
}

static float clampf(float x, float limit)
{
    return fminf(fmaxf(x, -limit), limit);
}

void app_main(void)
{
    const dac_oneshot_config_t dac_cfg = {.chan_id = DAC_CHAN_0};  // GPIO25
    ESP_ERROR_CHECK(dac_oneshot_new_channel(&dac_cfg, &dac));

    ESP_ERROR_CHECK(gpio_reset_pin(DIST_GPIO));
    ESP_ERROR_CHECK(gpio_set_direction(DIST_GPIO, GPIO_MODE_OUTPUT));
    disarm();

    const uart_config_t uart_cfg = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(IMU_UART, 512, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(IMU_UART, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(IMU_UART, UART_PIN_NO_CHANGE, IMU_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    vTaskDelay(pdMS_TO_TICKS(500));
    imu_poll();
    if (!imu_fresh()) {
        ESP_LOGE(TAG, "STM32'den veri yok. PA9->RX2, GND ve STM32 kodunu "
                      "kontrol et");
        return;
    }
    ESP_LOGI(TAG, "Telemetri tamam");

    const esp_timer_create_args_t timer_args = {
        .callback = tick_cb,
        .arg = xTaskGetCurrentTaskHandle(),
        .name = "control",
    };
    esp_timer_handle_t timer;
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer));

    float step_end[NUM_CONFIGS], over[NUM_CONFIGS];
    float dist_peak[NUM_CONFIGS], dist_end[NUM_CONFIGS];
    uint32_t missed = 0;

    printf("ctrl,t_ms,ref_deg,angle_deg,rate_ref,rate_dps,cmd_pct\n");

    for (int c = 0; c < NUM_CONFIGS; c++) {
        const config_t *g = &configs[c];
        float integral = 0.0f;
        float peak = 0.0f, step_sum = 0.0f, d_peak = 0.0f, d_sum = 0.0f;

        disarm();
        vTaskDelay(pdMS_TO_TICKS(DISARM_MS));
        uart_flush_input(IMU_UART);
        write_cmd(0.0f);
        vTaskDelay(pdMS_TO_TICKS(20));
        imu_poll();

        ulTaskNotifyTake(pdTRUE, 0);
        ESP_ERROR_CHECK(esp_timer_start_periodic(timer, TS_MS * 1000));

        for (int k = 0; k < RUN_SAMPLES; k++) {
            missed += ulTaskNotifyTake(pdTRUE, portMAX_DELAY) - 1;
            imu_poll();

            if (!imu_fresh()) {
                disarm();
                ESP_LOGE(TAG, "Failsafe: telemetri kesildi");
                return;
            }

            const float t = k * TS_S;
            const float ref = (t >= 1.0f && t < 4.0f) ? STEP_DEG : 0.0f;
            ESP_ERROR_CHECK(gpio_set_level(DIST_GPIO, t >= 6.0f));

            float rate_ref = 0.0f;
            float cmd;

            if (g->cascade) {
                rate_ref = clampf(g->kp_angle * (ref - angle_deg), RATE_LIMIT);
                const float e = rate_ref - rate_dps;
                const float v = g->kp_rate * e + integral;
                cmd = clampf(v, 1.0f);
                if (!((v > 1.0f && e > 0) || (v < -1.0f && e < 0))) {
                    integral += g->ki_rate * TS_S * e;
                }
            } else {
                cmd = clampf(g->kp_angle * (ref - angle_deg), 1.0f);
            }
            write_cmd(cmd);

            if (t >= 1.0f && t < 4.0f) {
                peak = fmaxf(peak, angle_deg);
                if (t >= 3.5f) {
                    step_sum += angle_deg;
                }
            }
            if (t >= 6.0f) {
                d_peak = fmaxf(d_peak, fabsf(angle_deg));
                if (t >= 9.5f) {
                    d_sum += angle_deg;
                }
            }

            if (k % LOG_EVERY == 0) {
                printf("%s,%d,%.0f,%.2f,%.1f,%.1f,%.0f\n", g->name,
                       k * TS_MS, ref, angle_deg, rate_ref, rate_dps,
                       cmd * 100);
            }
        }

        ESP_ERROR_CHECK(esp_timer_stop(timer));
        disarm();

        over[c] = fmaxf(peak - STEP_DEG, 0.0f);
        step_end[c] = step_sum / 100.0f;
        dist_peak[c] = d_peak;
        dist_end[c] = d_sum / 100.0f;
    }

    for (int c = 0; c < NUM_CONFIGS; c++) {
        ESP_LOGI(TAG, "%-8s angle=%.1f deg, overshoot=%.1f deg, "
                      "dist_peak=%.1f deg, dist_end=%.1f deg",
                 configs[c].name, step_end[c], over[c], dist_peak[c],
                 dist_end[c]);
    }
    ESP_LOGI(TAG, "missed=%lu", (unsigned long)missed);
}