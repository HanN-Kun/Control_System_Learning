#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_err.h"
#include "esp_gap_bt_api.h"
#include "esp_hidh.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#define LOOP_MS         10              // 100 Hz
#define DT_S            0.01f
#define LINK_TIMEOUT_US 200000
#define DEADZONE        0.08f
#define MAX_ANGLE       20.0f           // deg
#define MAX_YAW_RATE    90.0f           // deg/s
#define ANGLE_SLEW      60.0f           // deg/s
#define YAW_SLEW        360.0f          // deg/s^2
#define THR_SLEW        100.0f          // %/s

typedef enum { ST_IDLE, ST_SCANNING, ST_CONNECTING, ST_CONNECTED } state_t;

typedef struct {
    uint8_t lx, ly, rx, ry, r2;
    int64_t last_us;
    uint32_t count;
    int64_t max_gap_us;
} input_t;

static const char *TAG = "DS4";
static volatile state_t state = ST_IDLE;
static volatile bool scan_done, found;
static esp_bd_addr_t pad_bda;
static input_t input;
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;

static void gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *p)
{
    if (event == ESP_BT_GAP_DISC_RES_EVT && !found) {
        for (int i = 0; i < p->disc_res.num_prop; i++) {
            const esp_bt_gap_dev_prop_t *prop = &p->disc_res.prop[i];
            if (prop->type != ESP_BT_GAP_DEV_PROP_COD) {
                continue;
            }
            const uint32_t cod = *(uint32_t *)prop->val;
            const uint32_t kind = esp_bt_gap_get_cod_minor_dev(cod) & 0x0F;
            if (esp_bt_gap_get_cod_major_dev(cod) == 5 &&   // peripheral
                (kind == 1 || kind == 2)) {                 // joystick/pad
                memcpy(pad_bda, p->disc_res.bda, sizeof(pad_bda));
                found = true;
                esp_bt_gap_cancel_discovery();
            }
        }
    } else if (event == ESP_BT_GAP_DISC_STATE_CHANGED_EVT &&
               p->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STOPPED) {
        scan_done = true;
    } else if (event == ESP_BT_GAP_CFM_REQ_EVT) {
        esp_bt_gap_ssp_confirm_reply(p->cfm_req.bda, true);
    }
}

static void hidh_cb(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    const esp_hidh_event_data_t *p = data;

    switch ((esp_hidh_event_t)id) {
    case ESP_HIDH_OPEN_EVENT:
        if (p->open.status == ESP_OK) {
            ESP_LOGI(TAG, "Kumanda baglandi");
            state = ST_CONNECTED;
        } else {
            ESP_LOGW(TAG, "Baglanti acilamadi, tekrar aranacak");
            state = ST_IDLE;
        }
        break;
    case ESP_HIDH_CLOSE_EVENT:
        ESP_LOGW(TAG, "Kumanda baglantisi kapandi");
        state = ST_IDLE;
        break;
    case ESP_HIDH_INPUT_EVENT: {
        const uint8_t *d = p->input.data;
        if (p->input.report_id == 0x11 && p->input.length >= 11) {
            d += 2;                                 // uzun rapor
        } else if (p->input.report_id != 0x01 || p->input.length < 9) {
            break;
        }
        const int64_t now = esp_timer_get_time();
        portENTER_CRITICAL(&lock);
        const int64_t gap = now - input.last_us;
        if (input.count > 0 && gap > input.max_gap_us) {
            input.max_gap_us = gap;
        }
        input.lx = d[0];
        input.ly = d[1];
        input.rx = d[2];
        input.ry = d[3];
        input.r2 = d[8];
        input.last_us = now;
        input.count++;
        portEXIT_CRITICAL(&lock);
        break;
    }
    default:
        break;
    }
}

static void bt_init(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_BLE));
    esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    cfg.mode = ESP_BT_MODE_CLASSIC_BT;
    ESP_ERROR_CHECK(esp_bt_controller_init(&cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT));
    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    ESP_ERROR_CHECK(esp_bt_gap_register_callback(gap_cb));
    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_NONE;
    ESP_ERROR_CHECK(esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE,
                                                  &iocap, sizeof(iocap)));
    ESP_ERROR_CHECK(esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE,
                                             ESP_BT_NON_DISCOVERABLE));

    const esp_hidh_config_t hid_cfg = {
        .callback = hidh_cb,
        .event_stack_size = 4096,
    };
    ESP_ERROR_CHECK(esp_hidh_init(&hid_cfg));
}

static void connection_step(void)
{
    static int64_t started;

    if (state == ST_IDLE) {
        found = false;
        scan_done = false;
        if (esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY,
                                       4, 0) == ESP_OK) {
            ESP_LOGI(TAG, "Araniyor... (SHARE + PS)");
            state = ST_SCANNING;
        }
    } else if (state == ST_SCANNING && scan_done) {
        if (found) {
            state = ST_CONNECTING;
            started = esp_timer_get_time();
            if (!esp_hidh_dev_open(pad_bda, ESP_HID_TRANSPORT_BT, 0)) {
                state = ST_IDLE;
            }
        } else {
            state = ST_IDLE;
        }
    } else if (state == ST_CONNECTING &&
               esp_timer_get_time() - started > 15000000) {
        state = ST_IDLE;
    }
}

// 0..255 -> -1..1, ortada olu bolge
static float stick(uint8_t raw)
{
    const float n = fmaxf(fminf((raw - 128) / 127.0f, 1.0f), -1.0f);
    if (fabsf(n) < DEADZONE) {
        return 0.0f;
    }
    return copysignf((fabsf(n) - DEADZONE) / (1.0f - DEADZONE), n);
}

static float slew(float now, float target, float rate)
{
    const float step = rate * DT_S;
    return now + fmaxf(fminf(target - now, step), -step);
}

void app_main(void)
{
    bt_init();

    float roll = 0, pitch = 0, yaw = 0, thr = 0;
    bool armed = false, link_was = false;
    uint32_t losses = 0, last_count = 0, k = 0;
    TickType_t wake = xTaskGetTickCount();

    printf("sp,t_ms,link,armed,rx,ry,roll,pitch,yaw,thr\n");

    while (true) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(LOOP_MS));
        connection_step();

        input_t in;
        portENTER_CRITICAL(&lock);
        in = input;
        portEXIT_CRITICAL(&lock);

        const bool link = state == ST_CONNECTED && in.count > 0 &&
                          esp_timer_get_time() - in.last_us < LINK_TIMEOUT_US;

        float t_roll = 0, t_pitch = 0, t_yaw = 0, t_thr = 0;
        if (link) {
            t_roll = stick(in.rx) * MAX_ANGLE;
            t_pitch = -stick(in.ry) * MAX_ANGLE;
            t_yaw = stick(in.lx) * MAX_YAW_RATE;
            t_thr = in.r2 * 100.0f / 255.0f;

            // cubuklar ortada ve R2 birakilmadan komut kabul etme
            if (!armed && t_roll == 0 && t_pitch == 0 && t_yaw == 0 &&
                t_thr < 5.0f) {
                armed = true;
                ESP_LOGI(TAG, "Komutlar aktif");
            }
        } else {
            armed = false;
        }
        if (!armed) {
            t_roll = t_pitch = t_yaw = t_thr = 0;
        }

        if (link_was && !link) {
            losses++;
            ESP_LOGW(TAG, "LINK KAYBI: hedefler sifira iniyor");
        }
        link_was = link;

        roll = slew(roll, t_roll, ANGLE_SLEW);
        pitch = slew(pitch, t_pitch, ANGLE_SLEW);
        yaw = slew(yaw, t_yaw, YAW_SLEW);
        thr = slew(thr, t_thr, THR_SLEW);

        k++;
        if (state == ST_CONNECTED && k % 10 == 0) {
            printf("sp,%lld,%d,%d,%u,%u,%.1f,%.1f,%.0f,%.0f\n",
                   esp_timer_get_time() / 1000, link, armed, in.rx, in.ry,
                   roll, pitch, yaw, thr);
        }
        if (k % 500 == 0) {                 // 5 s
            ESP_LOGI(TAG, "rapor=%.0f Hz, en uzun aralik=%.1f ms, "
                          "link kaybi=%lu",
                     (in.count - last_count) / 5.0f, in.max_gap_us / 1000.0f,
                     (unsigned long)losses);
            last_count = in.count;
            portENTER_CRITICAL(&lock);
            input.max_gap_us = 0;
            portEXIT_CRITICAL(&lock);
        }
    }
}