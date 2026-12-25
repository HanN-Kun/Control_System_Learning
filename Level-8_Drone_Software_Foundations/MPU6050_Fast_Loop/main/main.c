#include <math.h>
#include <stdio.h>

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define SDA_GPIO    21
#define SCL_GPIO    22
#define MPU_ADDR    0x68

#define TS_US       2000            // 500 Hz
#define DT_S        0.002f
#define CAL_N       1000            // 2 s
#define STILL_N     2000            // 4 s
#define MOVE_N      3000            // 6 s
#define PRINT_N     250             // 0.5 s
#define NF          3
#define MAX_LAG     50              // 100 ms
#define PLOT_EVERY  10
#define PLOT_N      (MOVE_N / PLOT_EVERY)
#define COMP_A      0.996f

static const float fc[NF] = {100.0f, 30.0f, 10.0f};
static const char *TAG = "IMU_LOOP";

typedef struct {
    float ay, az, gx;               // g, g, deg/s
} imu_t;

typedef struct {
    int n;
    float mean, m2, min, max;
} stat_t;

static i2c_master_dev_handle_t mpu;
static TaskHandle_t loop_task;
static float ref_deg;               // baslangic acisi
static float raw[MOVE_N], filt[NF][MOVE_N];
static float p_acc[PLOT_N], p_gyro[PLOT_N], p_comp[PLOT_N];

static void stat_add(stat_t *s, float x)
{
    if (s->n == 0) {
        s->min = s->max = x;
    }
    s->min = fminf(s->min, x);
    s->max = fmaxf(s->max, x);
    s->n++;
    const float d = x - s->mean;
    s->mean += d / s->n;
    s->m2 += d * (x - s->mean);
}

static float stat_std(const stat_t *s)
{
    return s->n > 1 ? sqrtf(s->m2 / (s->n - 1)) : 0.0f;
}

static float wrap180(float a)
{
    while (a > 180.0f) {
        a -= 360.0f;
    }
    while (a < -180.0f) {
        a += 360.0f;
    }
    return a;
}

static void mpu_write(uint8_t reg, uint8_t value)
{
    const uint8_t data[2] = {reg, value};
    ESP_ERROR_CHECK(i2c_master_transmit(mpu, data, sizeof(data), 20));
}

static void mpu_read_regs(uint8_t reg, uint8_t *buf, size_t len)
{
    ESP_ERROR_CHECK(i2c_master_transmit_receive(mpu, &reg, 1, buf, len, 20));
}

static float be16(const uint8_t *p)
{
    return (float)(int16_t)((p[0] << 8) | p[1]);
}

static imu_t mpu_read(void)
{
    uint8_t b[14];
    mpu_read_regs(0x3B, b, sizeof(b));
    return (imu_t){
        .ay = be16(&b[2]) / 8192.0f,        // +-4 g
        .az = be16(&b[4]) / 8192.0f,
        .gx = be16(&b[8]) / 65.5f,          // +-500 deg/s
    };
}

static void mpu_init(void)
{
    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = SDA_GPIO,
        .scl_io_num = SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));
    ESP_ERROR_CHECK(i2c_master_probe(bus, MPU_ADDR, 100));

    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU_ADDR,
        .scl_speed_hz = 400000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &mpu));

    mpu_write(0x6B, 0x80);                  // reset
    vTaskDelay(pdMS_TO_TICKS(100));
    mpu_write(0x6B, 0x01);                  // uyandir, gyro saati
    vTaskDelay(pdMS_TO_TICKS(50));
    mpu_write(0x19, 0x00);                  // 1 kHz ornekleme
    mpu_write(0x1A, 0x01);                  // donanim filtresi ~188 Hz
    mpu_write(0x1B, 0x08);                  // +-500 deg/s
    mpu_write(0x1C, 0x08);                  // +-4 g
    vTaskDelay(pdMS_TO_TICKS(100));

    uint8_t id;
    mpu_read_regs(0x75, &id, 1);
    ESP_LOGI(TAG, "WHO_AM_I=0x%02X", id);
}

static void tick_cb(void *arg)
{
    xTaskNotifyGive(loop_task);
}

static uint32_t wait_tick(void)             // kacirilan periyot sayisi
{
    return ulTaskNotifyTake(pdTRUE, portMAX_DELAY) - 1;
}

static void start_loop(esp_timer_handle_t timer)
{
    ulTaskNotifyTake(pdTRUE, 0);
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, TS_US));
}

static float acc_angle(const imu_t *m)
{
    return wrap180(atan2f(m->ay, m->az) * 57.2958f - ref_deg);
}

static void lpf_step(float *y, float x)
{
    for (int i = 0; i < NF; i++) {
        const float tau = 1.0f / (6.2832f * fc[i]);
        y[i] += DT_S / (tau + DT_S) * (x - y[i]);
    }
}

// y sinyalinin x'e gore gecikmesi (capraz korelasyon)
static float delay_ms(const float *x, const float *y)
{
    float r[MAX_LAG + 1];
    int best = 0;

    for (int lag = 0; lag <= MAX_LAG; lag++) {
        float num = 0.0f, den = 0.0f;
        for (int k = MAX_LAG; k < MOVE_N; k++) {
            num += y[k] * x[k - lag];
            den += x[k - lag] * x[k - lag];
        }
        r[lag] = num / sqrtf(den);
        if (r[lag] > r[best]) {
            best = lag;
        }
    }

    float frac = 0.0f;
    if (best > 0 && best < MAX_LAG) {
        const float c = r[best - 1] - 2.0f * r[best] + r[best + 1];
        if (c != 0.0f) {
            frac = 0.5f * (r[best - 1] - r[best + 1]) / c;
        }
    }
    return (best + frac) * DT_S * 1000.0f;
}

static void imu_task(void *arg)
{
    loop_task = xTaskGetCurrentTaskHandle();
    mpu_init();

    const esp_timer_create_args_t timer_args = {
        .callback = tick_cb,
        .name = "imu",
    };
    esp_timer_handle_t timer;
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer));

    // 1) Gyro bias ve baslangic acisi
    ESP_LOGW(TAG, "Kart masada HAREKETSIZ kalsin (6 s)");
    vTaskDelay(pdMS_TO_TICKS(2000));
    float bias = 0.0f, sum_ay = 0.0f, sum_az = 0.0f;
    start_loop(timer);
    for (int k = 0; k < CAL_N; k++) {
        wait_tick();
        const imu_t c = mpu_read();
        bias += c.gx;
        sum_ay += c.ay;
        sum_az += c.az;
    }
    bias /= CAL_N;
    ref_deg = atan2f(sum_ay, sum_az) * 57.2958f;

    // 2) Hareketsiz: zamanlama ve gurultu
    stat_t period = {0}, read_time = {0}, noise_raw = {0}, noise_acc = {0};
    stat_t noise_f[NF] = {0};
    float y[NF] = {0};
    float drift = 0.0f;
    uint32_t missed = 0;
    int64_t last = 0;

    ulTaskNotifyTake(pdTRUE, 0);
    for (int k = 0; k < STILL_N; k++) {
        missed += wait_tick();
        const int64_t t0 = esp_timer_get_time();
        const imu_t m = mpu_read();
        const int64_t t1 = esp_timer_get_time();

        if (k > 0) {
            stat_add(&period, (float)(t0 - last));
        }
        last = t0;
        stat_add(&read_time, (float)(t1 - t0));

        const float g = m.gx - bias;
        lpf_step(y, g);
        drift += g * DT_S;
        stat_add(&noise_raw, g);
        stat_add(&noise_acc, acc_angle(&m));
        for (int i = 0; i < NF; i++) {
            if (k > 100) {
                stat_add(&noise_f[i], y[i]);
            }
        }
    }
    ESP_ERROR_CHECK(esp_timer_stop(timer));

    // 3) Hareket: gecikme ve aci tahmini
    ESP_LOGW(TAG, "2 s sonra karti X ekseni etrafinda 6 s boyunca "
                  "saniyede 2-3 kez saga sola eg");
    vTaskDelay(pdMS_TO_TICKS(2000));
    ESP_LOGW(TAG, "SIMDI HAREKET ETTIR");

    start_loop(timer);
    wait_tick();
    imu_t m = mpu_read();
    float gyro_ang = acc_angle(&m);
    float comp = gyro_ang;
    float energy = 0.0f;
    for (int i = 0; i < NF; i++) {
        y[i] = 0.0f;
    }

    for (int k = 0; k < MOVE_N; k++) {
        missed += wait_tick();
        m = mpu_read();
        const float g = m.gx - bias;
        const float acc = acc_angle(&m);

        lpf_step(y, g);
        raw[k] = g;
        for (int i = 0; i < NF; i++) {
            filt[i][k] = y[i];
        }
        energy += g * g;
        gyro_ang = wrap180(gyro_ang + g * DT_S);
        const float pred = comp + g * DT_S;
        comp = wrap180(pred + (1.0f - COMP_A) * wrap180(acc - pred));

        if (k % PLOT_EVERY == 0) {
            p_acc[k / PLOT_EVERY] = acc;
            p_gyro[k / PLOT_EVERY] = gyro_ang;
            p_comp[k / PLOT_EVERY] = comp;
        }
    }
    ESP_ERROR_CHECK(esp_timer_stop(timer));
    ESP_LOGW(TAG, "Hareket bitti");

    // 4) Dongu icinde printf etkisi
    uint32_t missed_print = 0;
    start_loop(timer);
    for (int k = 0; k < PRINT_N; k++) {
        missed_print += wait_tick();
        m = mpu_read();
        printf("p,%d,%.3f,%.3f,%.3f\n", k, m.ay, m.az, m.gx - bias);
    }
    ESP_ERROR_CHECK(esp_timer_stop(timer));

    // 5) Sonuclar
    printf("t_ms,acc_deg,gyro_deg,comp_deg,rate_raw,rate_f10\n");
    for (int k = 0; k < PLOT_N; k++) {
        printf("%d,%.2f,%.2f,%.2f,%.1f,%.1f\n", k * PLOT_EVERY * 2,
               p_acc[k], p_gyro[k], p_comp[k], raw[k * PLOT_EVERY],
               filt[2][k * PLOT_EVERY]);
    }

    ESP_LOGI(TAG, "period us: avg=%.1f std=%.1f min=%.0f max=%.0f",
             period.mean, stat_std(&period), period.min, period.max);
    ESP_LOGI(TAG, "i2c read us: avg=%.0f max=%.0f", read_time.mean,
             read_time.max);
    ESP_LOGI(TAG, "ref=%.1f deg, bias=%.2f deg/s, drift=%.3f deg/4s, "
                  "acc noise=%.3f deg",
             ref_deg, bias, drift, stat_std(&noise_acc));
    ESP_LOGI(TAG, "RAW  noise=%.3f deg/s", stat_std(&noise_raw));

    const bool moved = sqrtf(energy / MOVE_N) > 20.0f;
    for (int i = 0; i < NF; i++) {
        ESP_LOGI(TAG, "F%-3.0f noise=%.3f deg/s, delay=%.1f ms (teori %.1f)",
                 fc[i], stat_std(&noise_f[i]),
                 moved ? delay_ms(raw, filt[i]) : -1.0f,
                 1000.0f / (6.2832f * fc[i]));
    }
    if (!moved) {
        ESP_LOGE(TAG, "Hareket yetersiz: gecikme olculemedi (-1)");
    }
    ESP_LOGI(TAG, "missed=%lu, missed_printf=%lu/%d",
             (unsigned long)missed, (unsigned long)missed_print, PRINT_N);

    ESP_ERROR_CHECK(esp_timer_delete(timer));
    vTaskDelete(NULL);
}

void app_main(void)
{
    xTaskCreatePinnedToCore(imu_task, "imu", 8192, NULL,
                            configMAX_PRIORITIES - 3, NULL, 1);
}