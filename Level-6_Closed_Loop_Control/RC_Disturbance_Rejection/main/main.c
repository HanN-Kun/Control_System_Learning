#include <math.h>
#include <stdio.h>

#include "driver/dac_oneshot.h"
#include "driver/gpio.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define ADC_CH          ADC_CHANNEL_6   // GPIO34
#define LOAD_GPIO       GPIO_NUM_26
#define TS_MS           20
#define TS_S            (TS_MS / 1000.0f)
#define ADC_OVERSAMPLE  8
#define SETTLE_SAMPLES  400             // 8 s
#define PHASE_SAMPLES   500             // 10 s
#define LOG_EVERY       5               // 100 ms
#define AVG_WINDOW      5
#define REF             1.5f            // V
#define U_MAX           3.3f
#define PLANT_GAIN      0.825f
#define TAU_S           0.64f
#define KP              2.4f
#define KI              (KP / TAU_S)
#define ONSET_V         0.035f
#define BAND_V          0.030f

static const char *names[] = {"P", "PI"};
static const char *TAG = "RC_DIST";
static float err_log[2][PHASE_SAMPLES];  // [0]: yuk ON, [1]: yuk OFF

static void tick_cb(void *arg)
{
    xTaskNotifyGive((TaskHandle_t)arg);
}

// ON: pin LOW cikis (direnc GND'ye). OFF: pin bosta.
static void set_load(bool on)
{
    ESP_ERROR_CHECK(gpio_set_direction(
        LOAD_GPIO, on ? GPIO_MODE_OUTPUT : GPIO_MODE_DISABLE));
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

static void report(const char *ctrl, const char *event, const float *err)
{
    int onset = -1, last_out = -1;
    float peak = 0.0f, final_sum = 0.0f;

    for (int i = 0; i < PHASE_SAMPLES; i++) {
        if (onset < 0 && fabsf(err[i]) > ONSET_V) {
            onset = i;
        }
        if (onset >= 0) {
            if (fabsf(err[i]) > fabsf(peak)) {
                peak = err[i];
            }
            if (fabsf(err[i]) > BAND_V) {
                last_out = i;
            }
        }
        if (i >= PHASE_SAMPLES - 100) {
            final_sum += err[i];
        }
    }

    if (onset < 0) {
        ESP_LOGW(TAG, "%-2s %-8s: yuk degisimi algilanmadi", ctrl, event);
    } else if (last_out >= PHASE_SAMPLES - 25) {
        ESP_LOGI(TAG, "%-2s %-8s: peak=%.0f mV, toparlanmadi, final_err=%.0f mV",
                 ctrl, event, peak * 1000, final_sum * 10);
    } else {
        ESP_LOGI(TAG, "%-2s %-8s: peak=%.0f mV, recovery=%.2f s, final_err=%.0f mV",
                 ctrl, event, peak * 1000, (last_out - onset + 1) * TS_S,
                 final_sum * 10);
    }
}

void app_main(void)
{
    const gpio_config_t load_cfg = {
        .pin_bit_mask = 1ULL << LOAD_GPIO,
        .mode = GPIO_MODE_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&load_cfg));
    ESP_ERROR_CHECK(gpio_set_level(LOAD_GPIO, 0));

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

    // Devre kontrolu (yuk kapali)
    write_volts(dac, REF / PLANT_GAIN);
    ESP_LOGI(TAG, "Devre kontrolu...");
    vTaskDelay(pdMS_TO_TICKS(8000));
    const float check = read_volts(adc, cali);
    if (fabsf(check - REF) > 0.15f) {
        ESP_LOGE(TAG, "Cikis %.0f mV (beklenen ~1500). Devreyi kontrol et",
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

    printf("ctrl,t_ms,r_mV,y_mV,u_mV,load\n");
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, TS_MS * 1000));

    for (int c = 0; c < 2; c++) {
        const bool use_i = (c == 1);
        const float bias = REF / PLANT_GAIN;
        float integral = bias;
        float window[AVG_WINDOW];
        float window_sum = REF * AVG_WINDOW;
        bool load = false;
        for (int i = 0; i < AVG_WINDOW; i++) {
            window[i] = REF;
        }

        for (int k = 0; k < SETTLE_SAMPLES + 2 * PHASE_SAMPLES; k++) {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

            if (k == SETTLE_SAMPLES) {
                load = true;
                set_load(load);
            }
            if (k == SETTLE_SAMPLES + PHASE_SAMPLES) {
                load = false;
                set_load(load);
            }

            const float y = read_volts(adc, cali);
            const float e = REF - y;
            const float v = (use_i ? integral : bias) + KP * e;
            const float u = fminf(fmaxf(v, 0.0f), U_MAX);
            write_volts(dac, u);

            if (use_i && !((v > U_MAX && e > 0) || (v < 0 && e < 0))) {
                integral += KI * TS_S * e;
            }

            window_sum += y - window[k % AVG_WINDOW];
            window[k % AVG_WINDOW] = y;

            if (k >= SETTLE_SAMPLES) {
                const int i = k - SETTLE_SAMPLES;
                err_log[i / PHASE_SAMPLES][i % PHASE_SAMPLES] =
                    window_sum / AVG_WINDOW - REF;
            }

            if (k % LOG_EVERY == 0) {
                printf("%s,%d,%.0f,%.0f,%.0f,%d\n", names[c], k * TS_MS,
                       REF * 1000, y * 1000, u * 1000, load);
            }
        }

        report(names[c], "LOAD_ON", err_log[0]);
        report(names[c], "LOAD_OFF", err_log[1]);
    }

    ESP_ERROR_CHECK(esp_timer_stop(timer));
    write_volts(dac, 0.0f);
    ESP_LOGI(TAG, "Test bitti");
}