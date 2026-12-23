#include <math.h>
#include <stdio.h>

#include "driver/dac_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define ADC_CH          ADC_CHANNEL_6   // GPIO34
#define TS_MS           20
#define PHASE_SAMPLES   500             // 10 s
#define AVG_SAMPLES     50              // son 1 s
#define ADC_OVERSAMPLE  8
#define DAC_LOW         39              // yaklasik 0.5 V
#define DAC_HIGH        155             // yaklasik 2.0 V
#define TAU_NOMINAL_S   1.0f

static const char *TAG = "RC_STEP";
static int step_log[PHASE_SAMPLES];

static void tick_cb(void *arg)
{
    xTaskNotifyGive((TaskHandle_t)arg);
}

static int read_mv(adc_oneshot_unit_handle_t adc, adc_cali_handle_t cali)
{
    int sum = 0;
    for (int i = 0; i < ADC_OVERSAMPLE; i++) {
        int raw = 0;
        ESP_ERROR_CHECK(adc_oneshot_read(adc, ADC_CH, &raw));
        sum += raw;
    }
    int mv = 0;
    ESP_ERROR_CHECK(adc_cali_raw_to_voltage(cali, sum / ADC_OVERSAMPLE, &mv));
    return mv;
}

void app_main(void)
{
    adc_oneshot_unit_handle_t adc;
    const adc_oneshot_unit_init_cfg_t unit_cfg = {.unit_id = ADC_UNIT_1};
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &adc));

    const adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc, ADC_CH, &chan_cfg));

    adc_cali_handle_t cali;
    const adc_cali_line_fitting_config_t cali_cfg = {
        .unit_id = ADC_UNIT_1,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .default_vref = 1100,
    };
    ESP_ERROR_CHECK(adc_cali_create_scheme_line_fitting(&cali_cfg, &cali));

    dac_oneshot_handle_t dac;
    const dac_oneshot_config_t dac_cfg = {.chan_id = DAC_CHAN_0};  // GPIO25
    ESP_ERROR_CHECK(dac_oneshot_new_channel(&dac_cfg, &dac));

    const esp_timer_create_args_t timer_args = {
        .callback = tick_cb,
        .arg = xTaskGetCurrentTaskHandle(),
        .name = "sample",
    };
    esp_timer_handle_t timer;
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer));

    const int levels[3] = {DAC_LOW, DAC_HIGH, DAC_LOW};
    const float a = expf(-(TS_MS / 1000.0f) / TAU_NOMINAL_S);
    float model_mv = 0.0f;
    int sum_y0 = 0, sum_yf = 0, k_total = 0;
    uint32_t missed = 0;

    printf("t_ms,u_mV,y_mV,model_mV\n");
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, TS_MS * 1000));

    for (int phase = 0; phase < 3; phase++) {
        const int u_mv = levels[phase] * 3300 / 255;

        for (int k = 0; k < PHASE_SAMPLES; k++, k_total++) {
            missed += ulTaskNotifyTake(pdTRUE, portMAX_DELAY) - 1;

            const int y_mv = read_mv(adc, cali);
            ESP_ERROR_CHECK(dac_oneshot_output_voltage(dac, levels[phase]));

            if (k_total == 0) {
                model_mv = y_mv;
            }
            printf("%d,%d,%d,%.0f\n", k_total * TS_MS, u_mv, y_mv, model_mv);
            model_mv = a * model_mv + (1.0f - a) * u_mv;

            if (phase == 0 && k >= PHASE_SAMPLES - AVG_SAMPLES) {
                sum_y0 += y_mv;
            }
            if (phase == 1) {
                step_log[k] = y_mv;
                if (k >= PHASE_SAMPLES - AVG_SAMPLES) {
                    sum_yf += y_mv;
                }
            }
        }
    }

    ESP_ERROR_CHECK(esp_timer_stop(timer));
    ESP_ERROR_CHECK(dac_oneshot_output_voltage(dac, 0));

    const int y0 = sum_y0 / AVG_SAMPLES;
    const int yf = sum_yf / AVG_SAMPLES;
    const float target = y0 + 0.632f * (yf - y0);

    for (int k = 0; k < PHASE_SAMPLES; k++) {
        if (step_log[k] >= target) {
            ESP_LOGI(TAG, "y0=%d mV, yf=%d mV, tau=%.2f s, missed=%lu",
                     y0, yf, k * TS_MS / 1000.0f, (unsigned long)missed);
            return;
        }
    }
    ESP_LOGE(TAG, "63.2%% seviyesine ulasilamadi, baglantilari kontrol et");
}