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
#define SETTLE_SAMPLES  500             // 10 s
#define STEP_SAMPLES    400             // 8 s
#define NOISE_SAMPLES   200             // son 4 s
#define LOG_EVERY       5               // 100 ms
#define REF_LOW         1.2f            // V
#define REF_HIGH        1.8f            // V
#define U_MAX           3.3f
#define PLANT_GAIN      0.825f
#define TAU_S           0.64f
#define KP              2.4f
#define KI              (KP / TAU_S)

typedef struct {
    const char *name;
    float kd;
    float tf;   // turev filtresi zaman sabiti (s), 0 = filtresiz
} config_t;

static const config_t configs[] = {
    {"PI",       0.0f, 0.0f},
    {"PID_RAW",  0.2f, 0.0f},
    {"PID_F50",  0.2f, 0.05f},
    {"PID_F200", 0.2f, 0.2f},
};

#define NUM_CONFIGS (sizeof(configs) / sizeof(configs[0]))

static const char *TAG = "RC_DFILT";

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

static void write_volts(dac_oneshot_handle_t dac, float u)
{
    ESP_ERROR_CHECK(dac_oneshot_output_voltage(
        dac, (uint8_t)lroundf(u * 255.0f / U_MAX)));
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

    // Devre kontrolu
    write_volts(dac, REF_LOW / PLANT_GAIN);
    vTaskDelay(pdMS_TO_TICKS(8000));
    const float check = read_volts(adc, cali);
    if (check < 0.9f || check > 1.35f) {
        ESP_LOGE(TAG, "Devre kontrolu: %.0f mV (beklenen ~1200)", check * 1000);
        write_volts(dac, 0.0f);
        return;
    }
    ESP_LOGI(TAG, "Devre tamam: %.0f mV", check * 1000);

    const esp_timer_create_args_t timer_args = {
        .callback = tick_cb,
        .arg = xTaskGetCurrentTaskHandle(),
        .name = "control",
    };
    esp_timer_handle_t timer;
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer));

    float noise_mv[NUM_CONFIGS], rise_s[NUM_CONFIGS], over_mv[NUM_CONFIGS];
    uint32_t missed = 0;

    printf("ctrl,t_ms,r_mV,y_mV,u_mV,d_mV\n");
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, TS_MS * 1000));

    for (int c = 0; c < NUM_CONFIGS; c++) {
        const config_t *cfg = &configs[c];
        const float alpha = TS_S / (cfg->tf + TS_S);
        float integral = REF_LOW / PLANT_GAIN;
        float y_prev = read_volts(adc, cali);
        float d = 0.0f;
        float u_sum = 0.0f, u_sq_sum = 0.0f, y_peak = 0.0f;
        int i10 = -1, i90 = -1;

        for (int k = 0; k < SETTLE_SAMPLES + STEP_SAMPLES; k++) {
            missed += ulTaskNotifyTake(pdTRUE, portMAX_DELAY) - 1;

            const float r = (k < SETTLE_SAMPLES) ? REF_LOW : REF_HIGH;
            const float y = read_volts(adc, cali);
            const float e = r - y;

            const float d_raw = -cfg->kd * (y - y_prev) / TS_S;
            d += alpha * (d_raw - d);
            y_prev = y;

            const float v = KP * e + integral + d;
            const float u = fminf(fmaxf(v, 0.0f), U_MAX);
            write_volts(dac, u);

            if (!((v > U_MAX && e > 0) || (v < 0 && e < 0))) {
                integral += KI * TS_S * e;
            }

            if (k % LOG_EVERY == 0) {
                printf("%s,%d,%.0f,%.0f,%.0f,%.0f\n", cfg->name, k * TS_MS,
                       r * 1000, y * 1000, u * 1000, d * 1000);
            }

            if (k >= SETTLE_SAMPLES) {
                const int i = k - SETTLE_SAMPLES;
                y_peak = fmaxf(y_peak, y);
                if (i10 < 0 && y >= REF_LOW + 0.1f * (REF_HIGH - REF_LOW)) {
                    i10 = i;
                }
                if (i90 < 0 && y >= REF_LOW + 0.9f * (REF_HIGH - REF_LOW)) {
                    i90 = i;
                }
                if (i >= STEP_SAMPLES - NOISE_SAMPLES) {
                    const float du = u - REF_HIGH / PLANT_GAIN;
                    u_sum += du;
                    u_sq_sum += du * du;
                }
            }
        }

        const float mean = u_sum / NOISE_SAMPLES;
        noise_mv[c] =
            sqrtf(fmaxf(u_sq_sum / NOISE_SAMPLES - mean * mean, 0.0f)) * 1000;
        rise_s[c] = (i90 - i10) * TS_S;
        over_mv[c] = fmaxf(y_peak - REF_HIGH, 0.0f) * 1000;
    }

    ESP_ERROR_CHECK(esp_timer_stop(timer));
    write_volts(dac, 0.0f);

    for (int c = 0; c < NUM_CONFIGS; c++) {
        ESP_LOGI(TAG, "%-8s u_noise=%.1f mV, rise=%.2f s, overshoot=%.0f mV",
                 configs[c].name, noise_mv[c], rise_s[c], over_mv[c]);
    }
    ESP_LOGI(TAG, "missed=%lu", (unsigned long)missed);
}