#include "esp_err.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define POT_ADC_UNIT       ADC_UNIT_1
#define POT_ADC_CHANNEL    ADC_CHANNEL_6  // GPIO34
#define SAMPLE_PERIOD_MS   1000

static const char *TAG = "ADC_CHECK";

void app_main(void)
{
    adc_oneshot_unit_handle_t adc_handle;
    adc_cali_handle_t calibration_handle;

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

    const adc_cali_line_fitting_config_t calibration_config = {
        .unit_id = POT_ADC_UNIT,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .default_vref = 1100,
    };

    ESP_ERROR_CHECK(
        adc_cali_create_scheme_line_fitting(
            &calibration_config,
            &calibration_handle
        )
    );

    ESP_LOGI(TAG, "ADC and multimeter comparison started");

    while (1) {
        int raw_value = 0;
        int voltage_mv = 0;

        esp_err_t result =
            adc_oneshot_read(adc_handle, POT_ADC_CHANNEL, &raw_value);

        if (result == ESP_OK) {
            result = adc_cali_raw_to_voltage(
                calibration_handle,
                raw_value,
                &voltage_mv
            );
        }

        if (result == ESP_OK) {
            ESP_LOGI(
                TAG,
                "raw=%d, ESP32 voltage=%d mV",
                raw_value,
                voltage_mv
            );
        } else {
            ESP_LOGE(TAG, "ADC operation failed: %s", esp_err_to_name(result));
        }

        vTaskDelay(pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
    }
}