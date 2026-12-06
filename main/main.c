#include <stdio.h>
#include <stdlib.h>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_http_server.h"
#include "web_ui.h"
#include "dsp_audio.h"

#define PIN_DAC_XSMT    2
#define PIN_IR_IN       7
#define PIN_ENC_A       8
#define PIN_ENC_B       9
#define PIN_ENC_SW      10
#define PIN_BTN_1       11
#define PIN_BTN_2       12
#define PIN_BTN_3       14
#define PIN_BTN_4       21
#define PIN_BTN_5       47
#define PIN_TRIGGER     13
#define PIN_LED_PWR     39

static int learnIrSlot = -1;

static void init_default_config(void) {
    memset(&cfg, 0, sizeof(cfg));
    cfg.powerOn = true; cfg.muted = false; cfg.inputMode = 0; cfg.autoReturnSec = 4;
    cfg.masterVol = 0.65f; cfg.subVol = 1.0f; cfg.xoverFreq = 80.0f;
    cfg.loudness = true; cfg.sleepTimerMin = 20;
    cfg.btnAction[0] = 2; cfg.btnAction[1] = 1; cfg.btnAction[2] = 3;
    cfg.btnAction[3] = 4; cfg.btnAction[4] = 5; cfg.btnAction[5] = 2;
    float defF[NUM_BANDS] = {100,160,250,400,630,1000,1600,2500,4000,6300,8000,10000,13000,16000, 32,45,58,72,90,115};
    for (int i = 0; i < NUM_BANDS; i++) {
        cfg.bands[i].freq = defF[i]; cfg.bands[i].q = (i >= 14) ? 3.0f : 1.4f; cfg.bands[i].gain = 0.0f;
    }
}

static void save_config(void) {
    nvs_handle_t h;
    if (nvs_open("dsp", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, "cfg", &cfg, sizeof(cfg)); nvs_commit(h); nvs_close(h);
    }
}

static void load_config(void) {
    init_default_config();
    nvs_handle_t h;
    if (nvs_open("dsp", NVS_READONLY, &h) == ESP_OK) {
        size_t sz = sizeof(cfg); nvs_get_blob(h, "cfg", &cfg, &sz); nvs_close(h);
    }
    update_dsp_filters();
}

static void apply_power_state(void) {
    if (cfg.powerOn) {
        gpio_set_level(PIN_TRIGGER, 1);
        vTaskDelay(pdMS_TO_TICKS(80));
        gpio_set_level(PIN_DAC_XSMT, cfg.muted ? 0 : 1);
    } else {
        gpio_set_level(PIN_DAC_XSMT, 0);
        vTaskDelay(pdMS_TO_TICKS(60));
        gpio_set_level(PIN_TRIGGER, 0);
    }
}

static void execute_action(int act) {
    if (act == 1) { cfg.powerOn = !cfg.powerOn; apply_power_state(); }
    else if (act == 2) { cfg.muted = !cfg.muted; if (cfg.powerOn) gpio_set_level(PIN_DAC_XSMT, cfg.muted ? 0 : 1); }
    else if (act == 3) cfg.inputMode = (cfg.inputMode + 1) % 3;
    else if (act == 4) cfg.subVol = (cfg.subVol > 0.05f) ? 0.0f : 1.0f;
    else if (act == 5) { cfg.loudness = !cfg.loudness; update_dsp_filters(); }
}

static void ui_control_task(void *arg) {
    int lastEncA = gpio_get_level(PIN_ENC_A);
    int lastBtn[6] = {1, 1, 1, 1, 1, 1};
    int pins[6] = {PIN_ENC_SW, PIN_BTN_1, PIN_BTN_2, PIN_BTN_3, PIN_BTN_4, PIN_BTN_5};
    int phase = 0;

    while (1) {
        int encA = gpio_get_level(PIN_ENC_A);
        if (encA != lastEncA && encA == 0) {
            if (!cfg.powerOn) { cfg.powerOn = true; apply_power_state(); }
            cfg.muted = false; gpio_set_level(PIN_DAC_XSMT, 1);
            cfg.masterVol += (gpio_get_level(PIN_ENC_B) != encA) ? 0.02f : -0.02f;
            if (cfg.masterVol > 1.0f) cfg.masterVol = 1.0f;
            if (cfg.masterVol < 0.0f) cfg.masterVol = 0.0f;
            update_dsp_filters();
        }
        lastEncA = encA;

        for (int i = 0; i < 6; i++) {
            int st = gpio_get_level(pins[i]);
            if (st == 0 && lastBtn[i] == 1) { execute_action(cfg.btnAction[i]); vTaskDelay(pdMS_TO_TICKS(180)); }
            lastBtn[i] = st;
        }

        if (gpio_get_level(PIN_IR_IN) == 0) {
            uint32_t code = 0;
            int64_t t0 = esp_timer_get_time();
            while (gpio_get_level(PIN_IR_IN) == 0 && (esp_timer_get_time() - t0) < 12000);
            int64_t lowLen = esp_timer_get_time() - t0;
            if (lowLen > 3500 && lowLen < 10500) {
                while (gpio_get_level(PIN_IR_IN) == 1 && (esp_timer_get_time() - t0) < 16000);
                for (int b = 0; b < 32; b++) {
                    int64_t tb = esp_timer_get_time();
                    while (gpio_get_level(PIN_IR_IN) == 0 && (esp_timer_get_time() - tb) < 2000);
                    int64_t th = esp_timer_get_time();
                    while (gpio_get_level(PIN_IR_IN) == 1 && (esp_timer_get_time() - th) < 3000);
                    if ((esp_timer_get_time() - th) > 2500) break;
                    code = (code << 1) | ((esp_timer_get_time() - th) > 1000 ? 1 : 0);
                }
                if (code != 0) {
                    if (learnIrSlot >= 0 && learnIrSlot < 5) { cfg.irCodes[learnIrSlot] = code; learnIrSlot = -1; save_config(); }
                    else if (code == cfg.irCodes[0]) execute_action(1);
                    else if (code == cfg.irCodes[1]) { cfg.muted = false; gpio_set_level(PIN_DAC_XSMT, 1); cfg.masterVol = fminf(1.0f, cfg.masterVol + 0.03f); update_dsp_filters(); }
                    else if (code == cfg.irCodes[2]) { cfg.masterVol = fmaxf(0.0f, cfg.masterVol - 0.03f); update_dsp_filters(); }
                    else if (code == cfg.irCodes[3]) execute_action(2);
                    else if (code == cfg.irCodes[4]) execute_action(3);
                    vTaskDelay(pdMS_TO_TICKS(120));
                }
            }
        }

        if (cfg.powerOn && cfg.sleepTimerMin > 0 && (esp_timer_get_time() / 1000 - lastAudioTime) > (int64_t)cfg.sleepTimerMin * 60000) {
            cfg.powerOn = false; apply_power_state();
        }

        phase = (phase + 1) % 40;
        uint32_t duty = 15;
        if (learnIrSlot >= 0) duty = (phase % 4 < 2) ? 255 : 0;
        else if (cfg.powerOn && cfg.muted) duty = (phase < 20) ? 220 : 10;
        else if (cfg.powerOn) duty = 240;
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
        vTaskDelay(pdMS_TO_TICKS(15));
    }
}
static esp_err_t root_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t state_handler(httpd_req_t *req) {
    char *buf = malloc(4096);
    int len = snprintf(buf, 4096,
        "{\"pwr\":%s,\"mute\":%s,\"in\":%d,\"vol\":%.2f,\"svol\":%.2f,\"xo\":%.0f,\"inv\":%s,\"loud\":%s,\"dm\":%.1f,\"ds\":%.1f,\"slp\":%d,\"btns\":[%d,%d,%d,%d,%d,%d],\"eq\":[",
        cfg.powerOn?"true":"false", cfg.muted?"true":"false", cfg.inputMode, cfg.masterVol, cfg.subVol, cfg.xoverFreq,
        cfg.subInvert?"true":"false", cfg.loudness?"true":"false", cfg.mainDelayMs, cfg.subDelayMs, cfg.sleepTimerMin,
        cfg.btnAction[0], cfg.btnAction[1], cfg.btnAction[2], cfg.btnAction[3], cfg.btnAction[4], cfg.btnAction[5]);
    for (int i = 0; i < NUM_BANDS; i++) {
        len += snprintf(buf + len, 4096 - len, "{\"f\":%.0f,\"q\":%.1f,\"g\":%.1f}%s", cfg.bands[i].freq, cfg.bands[i].q, cfg.bands[i].gain, (i < NUM_BANDS - 1) ? "," : "");
    }
    len += snprintf(buf + len, 4096 - len, "]}");
    httpd_resp_set_type(req, "application/json");
    esp_err_t res = httpd_resp_send(req, buf, len);
    free(buf);
    return res;
}

static esp_err_t api_handler(httpd_req_t *req) {
    char q[256], val[32];
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
        if (httpd_query_key_value(q, "cmd", val, sizeof(val)) == ESP_OK) execute_action(strcmp(val, "pwr") == 0 ? 1 : 2);
        if (httpd_query_key_value(q, "vol", val, sizeof(val)) == ESP_OK) cfg.masterVol = atof(val);
        if (httpd_query_key_value(q, "svol", val, sizeof(val)) == ESP_OK) cfg.subVol = atof(val);
        if (httpd_query_key_value(q, "xo", val, sizeof(val)) == ESP_OK) cfg.xoverFreq = atof(val);
        if (httpd_query_key_value(q, "inv", val, sizeof(val)) == ESP_OK) cfg.subInvert = atoi(val);
        if (httpd_query_key_value(q, "loud", val, sizeof(val)) == ESP_OK) cfg.loudness = atoi(val);
        if (httpd_query_key_value(q, "dm", val, sizeof(val)) == ESP_OK) cfg.mainDelayMs = atof(val);
        if (httpd_query_key_value(q, "ds", val, sizeof(val)) == ESP_OK) cfg.subDelayMs = atof(val);
        if (httpd_query_key_value(q, "in", val, sizeof(val)) == ESP_OK) cfg.inputMode = atoi(val);
        if (httpd_query_key_value(q, "slp", val, sizeof(val)) == ESP_OK) cfg.sleepTimerMin = atoi(val);
        if (httpd_query_key_value(q, "learn", val, sizeof(val)) == ESP_OK) learnIrSlot = atoi(val);
        if (httpd_query_key_value(q, "b", val, sizeof(val)) == ESP_OK) {
            int bi = atoi(val);
            if (httpd_query_key_value(q, "a", val, sizeof(val)) == ESP_OK && bi >= 0 && bi < 6) cfg.btnAction[bi] = atoi(val);
        }
        if (httpd_query_key_value(q, "eq", val, sizeof(val)) == ESP_OK) {
            int idx = atoi(val);
            if (idx >= 0 && idx < NUM_BANDS) {
                if (httpd_query_key_value(q, "f", val, sizeof(val)) == ESP_OK) cfg.bands[idx].freq = atof(val);
                if (httpd_query_key_value(q, "q", val, sizeof(val)) == ESP_OK) cfg.bands[idx].q = atof(val);
                if (httpd_query_key_value(q, "g", val, sizeof(val)) == ESP_OK) cfg.bands[idx].gain = atof(val);
            }
        }
        if (httpd_query_key_value(q, "save", val, sizeof(val)) == ESP_OK) save_config();
        update_dsp_filters();
    }
    return httpd_resp_send(req, "OK", 2);
}

void app_main(void) {
    nvs_flash_init();
    load_config();

    gpio_config_t out_c = { .pin_bit_mask = (1ULL<<PIN_DAC_XSMT)|(1ULL<<PIN_TRIGGER), .mode = GPIO_MODE_OUTPUT };
    gpio_config(&out_c);
    gpio_config_t in_c = {
        .pin_bit_mask = (1ULL<<PIN_ENC_A)|(1ULL<<PIN_ENC_B)|(1ULL<<PIN_ENC_SW)|(1ULL<<PIN_BTN_1)|
                        (1ULL<<PIN_BTN_2)|(1ULL<<PIN_BTN_3)|(1ULL<<PIN_BTN_4)|(1ULL<<PIN_BTN_5)|(1ULL<<PIN_IR_IN),
        .mode = GPIO_MODE_INPUT, .pull_up_en = 1
    };
    gpio_config(&in_c);

    ledc_timer_config_t lt = { .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_8_BIT, .timer_num = LEDC_TIMER_0, .freq_hz = 1000, .clk_cfg = LEDC_AUTO_CLK };
    ledc_timer_config(&lt);
    ledc_channel_config_t lc = { .gpio_num = PIN_LED_PWR, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_0, .timer_sel = LEDC_TIMER_0, .duty = 20 };
    ledc_channel_config(&lc);

    apply_power_state();
    init_i2s_ports();
    init_spdif_direct();

    esp_netif_init(); esp_event_loop_create_default(); esp_netif_create_default_wifi_ap();
    wifi_init_config_t wc = WIFI_INIT_CONFIG_DEFAULT(); esp_wifi_init(&wc);
    wifi_config_t ap = { .ap = { .ssid = "ESP32-DSP", .password = "12345678", .max_connection = 4, .authmode = WIFI_AUTH_WPA2_PSK } };
    esp_wifi_set_mode(WIFI_MODE_AP); esp_wifi_set_config(WIFI_IF_AP, &ap); esp_wifi_start();

    httpd_handle_t srv = NULL; httpd_config_t hc = HTTPD_DEFAULT_CONFIG();
    if (httpd_start(&srv, &hc) == ESP_OK) {
        httpd_uri_t u1 = { .uri = "/", .method = HTTP_GET, .handler = root_handler };
        httpd_uri_t u2 = { .uri = "/state", .method = HTTP_GET, .handler = state_handler };
        httpd_uri_t u3 = { .uri = "/api", .method = HTTP_GET, .handler = api_handler };
        httpd_register_uri_handler(srv, &u1); httpd_register_uri_handler(srv, &u2); httpd_register_uri_handler(srv, &u3);
    }

    lastAudioTime = esp_timer_get_time() / 1000;
    xTaskCreatePinnedToCore(dsp_audio_task, "dsp_task", 8192, NULL, configMAX_PRIORITIES - 1, NULL, 1);
    xTaskCreatePinnedToCore(ui_control_task, "ui_task", 4096, NULL, 5, NULL, 0);
}



