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
#define LOG_EVERY       5
#define REF_LOW         1.0f
#define REF_HIGH        2.0f
#define U_MAX           3.3f
#define D_TF            0.05f
#define BAND_V          0.05f

typedef struct {
    const char *name;
    bool open_loop;
    float kp, ki, kd;
} config_t;

static const config_t configs[] = {
    {"OPEN", true,  0.0f, 0.0f, 0.0f},
    {"P",    false, 2.0f, 0.0f, 0.0f},
    {"PI",   false, 1.0f, 1.0f, 0.0f},
    {"PID",  false, 2.0f, 4.0f, 0.5f},
};

#define NUM_CONFIGS (sizeof(configs) / sizeof(configs[0]))

static const char *TAG = "HIL_2ND";
static float y_log[HIGH_SAMPLES];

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

    // HIL baglanti kontrolu
    write_volts(dac, REF_LOW);
    vTaskDelay(pdMS_TO_TICKS(10000));
    const float check = read_volts(adc, cali);
    if (fabsf(check - REF_LOW) > 0.2f) {
        ESP_LOGE(TAG, "y=%.0f mV (beklenen ~1000). STM32 ve kablolari "
                      "kontrol et", check * 1000);
        write_volts(dac, 0.0f);
        return;
    }
    ESP_LOGI(TAG, "HIL tamam: %.0f mV", check * 1000);

    const esp_timer_create_args_t timer_args = {
        .callback = tick_cb,
        .arg = xTaskGetCurrentTaskHandle(),
        .name = "control",
    };
    esp_timer_handle_t timer;
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer));

    float ess_mv[NUM_CONFIGS], over_mv[NUM_CONFIGS], settle_s[NUM_CONFIGS];
    uint32_t missed = 0;

    printf("ctrl,t_ms,r_mV,y_mV,u_mV\n");
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, TS_MS * 1000));

    for (int c = 0; c < NUM_CONFIGS; c++) {
        const config_t *g = &configs[c];
        float integral = (g->ki > 0.0f) ? REF_LOW : 0.0f;
        float y_prev = read_volts(adc, cali);
        float d = 0.0f;

        for (int k = 0; k < LOW_SAMPLES + HIGH_SAMPLES; k++) {
            missed += ulTaskNotifyTake(pdTRUE, portMAX_DELAY) - 1;

            const float r = (k < LOW_SAMPLES) ? REF_LOW : REF_HIGH;
            const float y = read_volts(adc, cali);
            const float e = r - y;

            const float d_raw = -g->kd * (y - y_prev) / TS_S;
            d += (TS_S / (D_TF + TS_S)) * (d_raw - d);
            y_prev = y;

            const float v = g->open_loop ? r : g->kp * e + integral + d;
            const float u = fminf(fmaxf(v, 0.0f), U_MAX);
            write_volts(dac, u);

            if (!((v > U_MAX && e > 0) || (v < 0 && e < 0))) {
                integral += g->ki * TS_S * e;
            }

            if (k >= LOW_SAMPLES) {
                y_log[k - LOW_SAMPLES] = y;
            }
            if (k % LOG_EVERY == 0) {
                printf("%s,%d,%.0f,%.0f,%.0f\n", g->name, k * TS_MS,
                       r * 1000, y * 1000, u * 1000);
            }
        }

        float yss = 0.0f, peak = 0.0f;
        for (int i = 0; i < HIGH_SAMPLES; i++) {
            peak = fmaxf(peak, y_log[i]);
            if (i >= HIGH_SAMPLES - 50) {
                yss += y_log[i] / 50.0f;
            }
        }
        int last_out = 0;
        for (int i = 0; i < HIGH_SAMPLES; i++) {
            if (fabsf(y_log[i] - yss) > BAND_V) {
                last_out = i;
            }
        }
        ess_mv[c] = (REF_HIGH - yss) * 1000;
        over_mv[c] = fmaxf(peak - yss, 0.0f) * 1000;
        settle_s[c] = (last_out + 1) * TS_S;
    }

    ESP_ERROR_CHECK(esp_timer_stop(timer));
    write_volts(dac, 0.0f);

    for (int c = 0; c < NUM_CONFIGS; c++) {
        ESP_LOGI(TAG, "%-4s ess=%.0f mV, overshoot=%.0f mV, settle=%.2f s",
                 configs[c].name, ess_mv[c], over_mv[c], settle_s[c]);
    }
    ESP_LOGI(TAG, "missed=%lu", (unsigned long)missed);
}