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
#define TS_S            (TS_MS / 1000.0f)
#define ADC_OVERSAMPLE  8
#define LOW_SAMPLES     400             // 8 s
#define HIGH_SAMPLES    500             // 10 s
#define AVG_SAMPLES     50              // son 1 s
#define REF_LOW         1.2f            // V
#define REF_HIGH        1.9f            // V
#define U_MAX           3.3f
#define TAU_S           0.78f           // olculen tau

typedef struct {
    const char *name;
    float kp, ki, kd;
} pid_gains_t;

static const pid_gains_t controllers[] = {
    {"P",   2.0f, 0.0f,         0.0f},
    {"PI",  2.0f, 2.0f / TAU_S, 0.0f},
    {"PID", 2.0f, 2.0f / TAU_S, 0.2f},
};

#define NUM_CONTROLLERS (sizeof(controllers) / sizeof(controllers[0]))

static const char *TAG = "RC_PID";

static void tick_cb(void *arg)
{
    xTaskNotifyGive((TaskHandle_t)arg);
}

static float read_volts(adc_oneshot_unit_handle_t adc, adc_cali_handle_t cali)
{
    int sum = 0;
    for (int i = 0; i < ADC_OVERSAMPLE; i++) {
        int raw = 0;
        ESP_ERROR_CHECK(adc_oneshot_read(adc, ADC_CH, &raw));
        sum += raw;
    }
    int mv = 0;
    ESP_ERROR_CHECK(adc_cali_raw_to_voltage(cali, sum / ADC_OVERSAMPLE, &mv));
    return mv / 1000.0f;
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
        .name = "control",
    };
    esp_timer_handle_t timer;
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer));

    float ess_mv[NUM_CONTROLLERS];
    float overshoot_mv[NUM_CONTROLLERS];
    float rise_s[NUM_CONTROLLERS];
    static float y_log[HIGH_SAMPLES];
    uint32_t missed = 0;

    printf("ctrl,t_ms,r_mV,y_mV,u_mV\n");
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, TS_MS * 1000));

    for (int c = 0; c < NUM_CONTROLLERS; c++) {
        const pid_gains_t *g = &controllers[c];
        float integral = 0.0f;
        float y_prev = 0.0f;
        float y0_sum = 0.0f, yss_sum = 0.0f, y_peak = 0.0f;

        for (int k = 0; k < LOW_SAMPLES + HIGH_SAMPLES; k++) {
            missed += ulTaskNotifyTake(pdTRUE, portMAX_DELAY) - 1;

            const float r = (k < LOW_SAMPLES) ? REF_LOW : REF_HIGH;
            const float y = read_volts(adc, cali);

            if (k == 0) {
                y_prev = y;
            }

            const float e = r - y;
            integral += g->ki * TS_S * e;
            const float d = -g->kd * (y - y_prev) / TS_S;  // olcumun turevi
            y_prev = y;

            float u = g->kp * e + integral + d;
            u = fminf(fmaxf(u, 0.0f), U_MAX);

            ESP_ERROR_CHECK(dac_oneshot_output_voltage(
                dac, (uint8_t)lroundf(u * 255.0f / U_MAX)));

            printf("%s,%d,%.0f,%.0f,%.0f\n", g->name, k * TS_MS,
                   r * 1000, y * 1000, u * 1000);

            if (k >= LOW_SAMPLES - AVG_SAMPLES && k < LOW_SAMPLES) {
                y0_sum += y;
            }
            if (k >= LOW_SAMPLES) {
                const int i = k - LOW_SAMPLES;
                y_log[i] = y;
                y_peak = fmaxf(y_peak, y);
                if (i >= HIGH_SAMPLES - AVG_SAMPLES) {
                    yss_sum += y;
                }
            }
        }

        const float y0 = y0_sum / AVG_SAMPLES;
        const float yss = yss_sum / AVG_SAMPLES;
        int i10 = -1, i90 = -1;

        for (int i = 0; i < HIGH_SAMPLES; i++) {
            if (i10 < 0 && y_log[i] >= y0 + 0.1f * (yss - y0)) {
                i10 = i;
            }
            if (i90 < 0 && y_log[i] >= y0 + 0.9f * (yss - y0)) {
                i90 = i;
            }
        }

        ess_mv[c] = (REF_HIGH - yss) * 1000;
        overshoot_mv[c] = fmaxf(y_peak - REF_HIGH, 0.0f) * 1000;
        rise_s[c] = (i90 - i10) * TS_S;
    }

    ESP_ERROR_CHECK(esp_timer_stop(timer));
    ESP_ERROR_CHECK(dac_oneshot_output_voltage(dac, 0));

    for (int c = 0; c < NUM_CONTROLLERS; c++) {
        ESP_LOGI(TAG, "%-3s ess=%.0f mV, overshoot=%.0f mV, rise=%.2f s",
                 controllers[c].name, ess_mv[c], overshoot_mv[c], rise_s[c]);
    }
    ESP_LOGI(TAG, "missed=%lu", (unsigned long)missed);
}