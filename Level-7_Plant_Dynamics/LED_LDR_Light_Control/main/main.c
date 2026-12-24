#include <math.h>
#include <stdio.h>

#include "driver/ledc.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define ADC_CH          ADC_CHANNEL_6   // GPIO34
#define LED_GPIO        2
#define TS_MS           20
#define TS_S            (TS_MS / 1000.0f)
#define ADC_OVERSAMPLE  32
#define DUTY_MAX        4095
#define MIN_SPAN_MV     150
#define KP              0.5f
#define KI              4.0f
#define LOG_EVERY       5               // 100 ms

typedef struct {
    float ref;          // LED'in olculen araligina gore (0..1)
    int samples;
} phase_t;

static const phase_t phases[] = {
    {0.3f, 300},        // 6 s
    {0.7f, 300},        // 6 s
    {0.5f, 300},        // 6 s
    {0.5f, 750},        // 15 s, ortam isigi bozucusu
};

static const char *TAG = "LIGHT_CTRL";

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

static void set_led(float u)
{
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0,
                                  (uint32_t)lroundf(u * DUTY_MAX)));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0));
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

    const ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_12_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = 5000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    const ledc_channel_config_t channel_cfg = {
        .gpio_num = LED_GPIO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel_cfg));

    // 1) Statik karakteristik: duty -> sensor gerilimi
    int y_min = 0, y_max = 0;
    printf("duty_pct,y_mV\n");
    for (int step = 0; step <= 10; step++) {
        set_led(step / 10.0f);
        vTaskDelay(pdMS_TO_TICKS(1500));
        const int mv = read_mv(adc, cali);
        printf("%d,%d\n", step * 10, mv);
        if (step == 0) {
            y_min = mv;
        }
        y_max = mv;
    }

    const int span = y_max - y_min;
    if (span < MIN_SPAN_MV) {
        ESP_LOGE(TAG, "LDR LED'i yeterince gormuyor: fark=%d mV (en az %d). "
                      "LDR'yi yaklastir ve isigi golgele", span, MIN_SPAN_MV);
        set_led(0.0f);
        return;
    }
    ESP_LOGI(TAG, "Aralik: %d - %d mV", y_min, y_max);

    // 2) PI kontrol
    const esp_timer_create_args_t timer_args = {
        .callback = tick_cb,
        .arg = xTaskGetCurrentTaskHandle(),
        .name = "control",
    };
    esp_timer_handle_t timer;
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer));

    float integral = 0.0f;
    int k_total = 0;
    uint32_t missed = 0;

    set_led(0.0f);
    printf("t_ms,r_mV,y_mV,duty_pct\n");
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, TS_MS * 1000));

    for (int p = 0; p < 4; p++) {
        if (p == 3) {
            ESP_LOGW(TAG, ">>> SIMDI ORTAM ISIGINI DEGISTIR (15 s) <<<");
        }
        const int r_mv = y_min + (int)(phases[p].ref * span);

        for (int k = 0; k < phases[p].samples; k++, k_total++) {
            missed += ulTaskNotifyTake(pdTRUE, portMAX_DELAY) - 1;

            const int y_mv = read_mv(adc, cali);
            const float e = (float)(r_mv - y_mv) / span;   // normalize hata
            const float v = KP * e + integral;
            const float u = fminf(fmaxf(v, 0.0f), 1.0f);
            set_led(u);

            if (!((v > 1.0f && e > 0) || (v < 0.0f && e < 0))) {
                integral += KI * TS_S * e;
            }

            if (k_total % LOG_EVERY == 0) {
                printf("%d,%d,%d,%.1f\n", k_total * TS_MS, r_mv, y_mv,
                       u * 100);
            }
        }
    }

    ESP_ERROR_CHECK(esp_timer_stop(timer));
    set_led(0.0f);
    ESP_LOGI(TAG, "Test bitti, missed=%lu", (unsigned long)missed);
}