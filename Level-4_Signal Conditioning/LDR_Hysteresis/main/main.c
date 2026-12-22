#include <stdbool.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define LDR_ADC_UNIT          ADC_UNIT_1
#define LDR_ADC_CHANNEL       ADC_CHANNEL_6  // GPIO34

// Aydınlık eşiği karanlık eşiğinden yüksek olmalı.
#define BRIGHT_ON_THRESHOLD   2500
#define BRIGHT_OFF_THRESHOLD  1800

#define SAMPLE_PERIOD_MS      100
#define LOG_EVERY_SAMPLES     5

static const char *TAG = "LDR_HYSTERESIS";

void app_main(void)
{
    adc_oneshot_unit_handle_t adc_handle;

    const adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = LDR_ADC_UNIT,
    };

    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_config, &adc_handle));

    const adc_oneshot_chan_cfg_t channel_config = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_ATTEN_DB_12,
    };

    ESP_ERROR_CHECK(
        adc_oneshot_config_channel(
            adc_handle,
            LDR_ADC_CHANNEL,
            &channel_config
        )
    );

    bool bright_state = false;
    int sample_counter = 0;

    ESP_LOGI(TAG, "LDR hysteresis control started");
    ESP_LOGI(
        TAG,
        "Initial thresholds: ON=%d, OFF=%d",
        BRIGHT_ON_THRESHOLD,
        BRIGHT_OFF_THRESHOLD
    );

    while (1) {
        int raw_value = 0;

        ESP_ERROR_CHECK(
            adc_oneshot_read(
                adc_handle,
                LDR_ADC_CHANNEL,
                &raw_value
            )
        );

        if (!bright_state && raw_value >= BRIGHT_ON_THRESHOLD) {
            bright_state = true;
            ESP_LOGI(TAG, "Transition: DARK -> BRIGHT, raw=%d", raw_value);
        } else if (bright_state &&
                   raw_value <= BRIGHT_OFF_THRESHOLD) {
            bright_state = false;
            ESP_LOGI(TAG, "Transition: BRIGHT -> DARK, raw=%d", raw_value);
        }

        sample_counter++;

        if (sample_counter >= LOG_EVERY_SAMPLES) {
            ESP_LOGI(
                TAG,
                "raw=%d, state=%s",
                raw_value,
                bright_state ? "BRIGHT" : "DARK"
            );
            sample_counter = 0;
        }

        vTaskDelay(pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
    }
}