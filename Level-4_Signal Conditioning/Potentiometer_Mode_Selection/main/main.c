#include <stdbool.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define POT_ADC_UNIT              ADC_UNIT_1
#define POT_ADC_CHANNEL           ADC_CHANNEL_6  // GPIO34

// LOW -> MEDIUM geçişi ve geri dönüş eşikleri
#define LOW_TO_MEDIUM_ON          1450
#define MEDIUM_TO_LOW_ON          1200

// MEDIUM -> HIGH geçişi ve geri dönüş eşikleri
#define MEDIUM_TO_HIGH_ON         2850
#define HIGH_TO_MEDIUM_ON         2650

#define SAMPLE_PERIOD_MS          100
#define LOG_EVERY_SAMPLES         5

typedef enum {
    MODE_LOW = 0,
    MODE_MEDIUM,
    MODE_HIGH
} control_mode_t;

static const char *TAG = "POT_MODE";

static const char *mode_name(control_mode_t mode)
{
    switch (mode) {
        case MODE_LOW:
            return "LOW";

        case MODE_MEDIUM:
            return "MEDIUM";

        case MODE_HIGH:
            return "HIGH";

        default:
            return "UNKNOWN";
    }
}

static int mode_limit_percent(control_mode_t mode)
{
    switch (mode) {
        case MODE_LOW:
            return 30;

        case MODE_MEDIUM:
            return 60;

        case MODE_HIGH:
            return 100;

        default:
            return 0;
    }
}

static control_mode_t initial_mode_from_raw(int raw_value)
{
    if (raw_value < LOW_TO_MEDIUM_ON) {
        return MODE_LOW;
    }

    if (raw_value < MEDIUM_TO_HIGH_ON) {
        return MODE_MEDIUM;
    }

    return MODE_HIGH;
}

static control_mode_t update_mode(control_mode_t current_mode, int raw_value)
{
    switch (current_mode) {
        case MODE_LOW:
            if (raw_value >= MEDIUM_TO_HIGH_ON) {
                return MODE_HIGH;
            }

            if (raw_value >= LOW_TO_MEDIUM_ON) {
                return MODE_MEDIUM;
            }

            return MODE_LOW;

        case MODE_MEDIUM:
            if (raw_value <= MEDIUM_TO_LOW_ON) {
                return MODE_LOW;
            }

            if (raw_value >= MEDIUM_TO_HIGH_ON) {
                return MODE_HIGH;
            }

            return MODE_MEDIUM;

        case MODE_HIGH:
            if (raw_value <= MEDIUM_TO_LOW_ON) {
                return MODE_LOW;
            }

            if (raw_value <= HIGH_TO_MEDIUM_ON) {
                return MODE_MEDIUM;
            }

            return MODE_HIGH;

        default:
            return initial_mode_from_raw(raw_value);
    }
}

void app_main(void)
{
    adc_oneshot_unit_handle_t adc_handle;

    const adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = POT_ADC_UNIT,
    };

    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_config, &adc_handle));

    const adc_oneshot_chan_cfg_t channel_config = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_ATTEN_DB_12,
    };

    ESP_ERROR_CHECK(
        adc_oneshot_config_channel(
            adc_handle,
            POT_ADC_CHANNEL,
            &channel_config
        )
    );

    int raw_value = 0;
    ESP_ERROR_CHECK(
        adc_oneshot_read(adc_handle, POT_ADC_CHANNEL, &raw_value)
    );

    control_mode_t current_mode = initial_mode_from_raw(raw_value);

    ESP_LOGI(TAG, "Potentiometer mode selector started");
    ESP_LOGI(
        TAG,
        "Initial mode=%s, control limit=%d%%, raw=%d",
        mode_name(current_mode),
        mode_limit_percent(current_mode),
        raw_value
    );

    int sample_counter = 0;

    while (1) {
        ESP_ERROR_CHECK(
            adc_oneshot_read(adc_handle, POT_ADC_CHANNEL, &raw_value)
        );

        const control_mode_t new_mode =
            update_mode(current_mode, raw_value);

        if (new_mode != current_mode) {
            ESP_LOGI(
                TAG,
                "Mode changed: %s -> %s, control limit=%d%%, raw=%d",
                mode_name(current_mode),
                mode_name(new_mode),
                mode_limit_percent(new_mode),
                raw_value
            );

            current_mode = new_mode;
        }

        sample_counter++;

        if (sample_counter >= LOG_EVERY_SAMPLES) {
            ESP_LOGI(
                TAG,
                "raw=%d, mode=%s, control limit=%d%%",
                raw_value,
                mode_name(current_mode),
                mode_limit_percent(current_mode)
            );

            sample_counter = 0;
        }

        vTaskDelay(pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
    }
}