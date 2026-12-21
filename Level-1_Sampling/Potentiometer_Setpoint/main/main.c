#include "esp_err.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define POT_ADC_UNIT       ADC_UNIT_1
#define POT_ADC_CHANNEL    ADC_CHANNEL_6  // GPIO34
#define ADC_RAW_MAX        4095
#define SAMPLE_PERIOD_MS   100

static const char *TAG = "POT_SETPOINT";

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
        adc_oneshot_config_channel(adc_handle, POT_ADC_CHANNEL, &channel_config)
    );

    ESP_LOGI(TAG, "Potentiometer setpoint reading started");

    while (1) {
        int raw_value = 0;

        esp_err_t result =
            adc_oneshot_read(adc_handle, POT_ADC_CHANNEL, &raw_value);

        if (result == ESP_OK) {
            float setpoint_percent =
                ((float)raw_value * 100.0f) / ADC_RAW_MAX;

            ESP_LOGI(TAG, "raw=%d, setpoint=%.1f%%",
                     raw_value, setpoint_percent);
        } else {
            ESP_LOGE(TAG, "ADC read failed: %s", esp_err_to_name(result));
        }

        vTaskDelay(pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
    }
}