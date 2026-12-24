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
#define SETTLE_SAMPLES  400             // 8 s
#define HIGH_SAMPLES    500             // 10 s
#define DOWN_SAMPLES    600             // 12 s
#define LOG_EVERY       5               // 100 ms
#define REF_LOW         1.2f            // V
#define REF_HIGH        2.4f            // V, bilerek erisilemez
#define U_MAX           2.6f            // yapay eyleyici siniri
#define DAC_VREF        3.3f
#define PLANT_GAIN      0.825f          // 4.7k / (1k + 4.7k)
#define TAU_S           0.64f
#define KP              2.4f
#define KI              (KP / TAU_S)

typedef enum { AW_NONE, AW_CLAMP, AW_BACKCALC } aw_mode_t;

static const char *names[] = {"NONE", "CLAMP", "BACKCALC"};
static const char *TAG = "RC_AW";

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
        dac, (uint8_t)lroundf(u * 255.0f / DAC_VREF)));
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

    // Devre kontrolu: 4.7k takiliysa cikis yaklasik 1.2 V olur.
    write_volts(dac, REF_LOW / PLANT_GAIN);
    vTaskDelay(pdMS_TO_TICKS(8000));
    const float check = read_volts(adc, cali);
    if (check < 0.9f || check > 1.35f) {
        ESP_LOGE(TAG, "Devre kontrolu: %.0f mV (beklenen ~1200). "
                      "Baglantilari ve 4.7k direncini kontrol et",
                 check * 1000);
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

    float exit_s[3], fall_s[3], under_mv[3];
    uint32_t missed = 0;
    const int step_down = SETTLE_SAMPLES + HIGH_SAMPLES;
    const int total = step_down + DOWN_SAMPLES;

    printf("mode,t_ms,r_mV,y_mV,u_mV,i_mV\n");
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, TS_MS * 1000));

    for (int m = AW_NONE; m <= AW_BACKCALC; m++) {
        float integral = REF_LOW / PLANT_GAIN;
        float y_min = REF_HIGH;
        exit_s[m] = -1.0f;
        fall_s[m] = -1.0f;

        for (int k = 0; k < total; k++) {
            missed += ulTaskNotifyTake(pdTRUE, portMAX_DELAY) - 1;

            const bool high = (k >= SETTLE_SAMPLES && k < step_down);
            const float r = high ? REF_HIGH : REF_LOW;
            const float y = read_volts(adc, cali);
            const float e = r - y;

            const float v = KP * e + integral;           // sinirsiz cikis
            const float u = fminf(fmaxf(v, 0.0f), U_MAX); // uygulanan cikis
            write_volts(dac, u);

            float di = KI * TS_S * e;
            if (m == AW_CLAMP &&
                ((v > U_MAX && e > 0) || (v < 0 && e < 0))) {
                di = 0.0f;
            }
            if (m == AW_BACKCALC) {
                di += (TS_S / TAU_S) * (u - v);
            }
            integral += di;

            if (k % LOG_EVERY == 0) {
                printf("%s,%d,%.0f,%.0f,%.0f,%.0f\n", names[m], k * TS_MS,
                       r * 1000, y * 1000, u * 1000, integral * 1000);
            }

            if (k >= step_down) {
                const float t = (k - step_down) * TS_S;
                if (exit_s[m] < 0 && u < U_MAX) {
                    exit_s[m] = t;
                }
                if (fall_s[m] < 0 && y <= REF_LOW + 0.05f) {
                    fall_s[m] = t;
                }
                y_min = fminf(y_min, y);
            }
        }
        under_mv[m] = fmaxf(REF_LOW - y_min, 0.0f) * 1000;
    }

    ESP_ERROR_CHECK(esp_timer_stop(timer));
    write_volts(dac, 0.0f);

    for (int m = AW_NONE; m <= AW_BACKCALC; m++) {
        ESP_LOGI(TAG, "%-8s sat_exit=%.2f s, fall=%.2f s, undershoot=%.0f mV",
                 names[m], exit_s[m], fall_s[m], under_mv[m]);
    }
    ESP_LOGI(TAG, "missed=%lu", (unsigned long)missed);
}