#include <inttypes.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define SAMPLE_PERIOD_MS 100

static const char *TAG = "SAMPLING";

void app_main(void)
{
    const TickType_t period_ticks = pdMS_TO_TICKS(SAMPLE_PERIOD_MS);

    if (period_ticks == 0) {
        ESP_LOGE(TAG, "Sample period is shorter than one FreeRTOS tick");
        return;
    }

    TickType_t last_wake_time = xTaskGetTickCount();
    int64_t previous_sample_us = 0;
    uint32_t sample_number = 0;

    ESP_LOGI(TAG, "Fixed-rate sampling started: target period = %d ms",
             SAMPLE_PERIOD_MS);

    while (1) {
        const int64_t now_us = esp_timer_get_time();
        sample_number++;

        if (previous_sample_us == 0) {
            ESP_LOGI(TAG, "n=%" PRIu32 ", t=%" PRId64 " us, first sample",
                     sample_number, now_us);
        } else {
            const int64_t dt_us = now_us - previous_sample_us;
            const int64_t target_us = (int64_t)SAMPLE_PERIOD_MS * 1000;
            const int64_t timing_error_us = dt_us - target_us;

            ESP_LOGI(TAG,
                     "n=%" PRIu32 ", t=%" PRId64 " us, dt=%" PRId64
                     " us, error=%" PRId64 " us",
                     sample_number, now_us, dt_us, timing_error_us);
        }

        previous_sample_us = now_us;

        vTaskDelayUntil(&last_wake_time, period_ticks);
    }
}