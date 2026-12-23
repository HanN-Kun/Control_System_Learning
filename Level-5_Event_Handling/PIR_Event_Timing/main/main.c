#include <stdint.h>

#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PIR_GPIO             GPIO_NUM_27
#define PIR_WARMUP_SECONDS   60
#define POLL_PERIOD_MS       20

static const char *TAG = "PIR_TIMING";

void app_main(void)
{
    const gpio_config_t pir_config = {
        .pin_bit_mask = 1ULL << PIR_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    ESP_ERROR_CHECK(gpio_config(&pir_config));

    ESP_LOGI(
        TAG,
        "PIR warm-up: keep the sensor view clear for %d seconds",
        PIR_WARMUP_SECONDS
    );

    for (int remaining = PIR_WARMUP_SECONDS;
         remaining > 0;
         remaining -= 10) {
        ESP_LOGI(TAG, "Warm-up time remaining: %d seconds", remaining);
        vTaskDelay(pdMS_TO_TICKS(10000));
    }

    int previous_level = gpio_get_level(PIR_GPIO);
    uint32_t event_count = 0;
    int64_t event_start_us = 0;

    ESP_LOGI(TAG, "Monitoring started");

    if (previous_level == 1) {
        event_count = 1;
        event_start_us = esp_timer_get_time();
        ESP_LOGI(
            TAG,
            "Motion output is already HIGH; event %lu started",
            (unsigned long)event_count
        );
    }

    while (1) {
        const int current_level = gpio_get_level(PIR_GPIO);

        if (current_level != previous_level) {
            const int64_t now_us = esp_timer_get_time();

            if (current_level == 1) {
                event_count++;
                event_start_us = now_us;

                ESP_LOGI(
                    TAG,
                    "Event %lu started: PIR output HIGH",
                    (unsigned long)event_count
                );
            } else {
                const int64_t duration_ms =
                    (now_us - event_start_us) / 1000;

                ESP_LOGI(
                    TAG,
                    "Event %lu ended: PIR output LOW, HIGH duration=%lld ms",
                    (unsigned long)event_count,
                    (long long)duration_ms
                );
            }

            previous_level = current_level;
        }

        vTaskDelay(pdMS_TO_TICKS(POLL_PERIOD_MS));
    }
}