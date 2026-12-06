#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/ringbuf.h"
#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "driver/rmt_rx.h"
#include "driver/ledc.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_http_server.h"
#include "esp_timer.h"

// ==================== РАСПИНОВКА GPIO ====================
#define PIN_I2S0_BCLK   4
#define PIN_I2S0_LRCK   5
#define PIN_I2S0_DOUT   6   // ЦАП №1 (Колонки)
#define PIN_I2S0_DIN    17  // Вход Bluetooth QCC5125

#define PIN_I2S1_BCLK   15
#define PIN_I2S1_LRCK   16
#define PIN_I2S1_DOUT   1   // ЦАП №2 (Сабвуфер)

#define PIN_DAC_XSMT    2   // Управление сном обоих ЦАП (1=Вкл, 0=Сон)
#define PIN_SPDIF_IN    18  // Прямой оптический приёмник
#define PIN_IR_IN       7   // ИК-приёмник VS1838B
#define PIN_ENC_A       8
#define PIN_ENC_B       9
#define PIN_ENC_SW      10
#define PIN_BTN_1       11
#define PIN_BTN_2       12
#define PIN_BTN_3       14
#define PIN_BTN_4       21
#define PIN_BTN_5       47
#define PIN_TRIGGER     13  // Реле питания усилителей
#define PIN_LED_PWR     39  // Светодиод у кнопки питания

#define SAMPLE_RATE     44100.0f
#define NUM_BANDS       20  // 0..13 = Колонки (14 полос), 14..19 = Сабвуфер (6 полос)
#define FRAMES_PER_BUF  256

// ==================== СТРУКТУРЫ НАСТРОЕК ====================
typedef struct {
    float freq;
    float q;
    float gain;
} eq_band_t;

typedef struct {
    bool powerOn;
    bool muted;
    int inputMode;      // 0 = Авто (BT приоритет), 1 = Оптика ТВ, 2 = Bluetooth
    int autoReturnSec;  // Секунд до возврата на оптику после паузы BT
    float masterVol;    // 0.0 .. 1.0
    float subVol;       // 0.0 .. 1.5
    float xoverFreq;    // Частота раздела 40..160 Гц
    bool subInvert;     // Фаза саба 0/180
    float mainDelayMs;  // Задержка колонок 0..25 мс
    float subDelayMs;   // Задержка саба 0..25 мс
    float bassBoost;    // Быстрый бас -12..+12 дБ
    bool loudness;      // Тонкомпенсация
    int sleepTimerMin;  // Автосон при тишине (0 = выкл)
    int btnAction[6];   // 0=EncSW, 1..5=Btn1..5 (1=Pwr, 2=Mute, 3=Input, 4=SubToggle, 5=Loudness)
    uint32_t irCodes[5];// 0=Pwr, 1=Vol+, 2=Vol-, 3=Mute, 4=Input
    eq_band_t bands[NUM_BANDS];
} dsp_config_t;

static dsp_config_t cfg;
static int __attribute__((unused)) activeSource = 1; // 1 = Оптика, 2 = BT
static int learnIrSlot = -1; // -1 = нет обучения, 0..4 = ждём кнопку пульта
static int64_t lastBtSignalTime = 0;
static int64_t lastAudioTime = 0;

// ==================== ФИЛЬТРЫ (BIQUAD) ====================
typedef struct {
    float b0, b1, b2, a1, a2;
    float z1L, z2L, z1R, z2R;
} biquad_t;

static biquad_t eqFilters[NUM_BANDS];
static biquad_t hpfMain1, hpfMain2; // Кроссовер колонок 24 дБ/окт
static biquad_t lpfSub1, lpfSub2;   // Кроссовер саба 24 дБ/окт
static biquad_t shelfBass;

// Кольцевые буферы задержки (до 30 мс на 44.1 кГц = 1323 сэмпла)
#define MAX_DELAY_SAMPLES 1400
static float delayBufMainL[MAX_DELAY_SAMPLES], delayBufMainR[MAX_DELAY_SAMPLES];
static float delayBufSub[MAX_DELAY_SAMPLES];
static int delayIdx = 0;

// Буфер приёма оптики SPDIF (RMT -> PCM)
#define SPDIF_BUF_LEN 4096
static volatile int16_t spdifRing[SPDIF_BUF_LEN * 2];
static volatile uint32_t spdifHead = 0, spdifTail = 0;
static volatile float spdifRateRatio = 48000.0f / 44100.0f;

static i2s_chan_handle_t tx_chan0, rx_chan0, tx_chan1;

// ==================== РАСЧЁТ ФИЛЬТРОВ ====================
static void calc_peaking(biquad_t *f, float f0, float Q, float dB) {
    if (f0 < 20.0f) f0 = 20.0f;
    if (f0 > 20000.0f) f0 = 20000.0f;
    if (Q < 0.2f) Q = 0.2f;
    float A = powf(10.0f, dB / 40.0f);
    float w0 = 2.0f * M_PI * f0 / SAMPLE_RATE;
    float alpha = sinf(w0) / (2.0f * Q);
    float cosw0 = cosf(w0);
    float a0 = 1.0f + alpha / A;
    f->b0 = (1.0f + alpha * A) / a0;
    f->b1 = (-2.0f * cosw0) / a0;
    f->b2 = (1.0f - alpha * A) / a0;
    f->a1 = (-2.0f * cosw0) / a0;
    f->a2 = (1.0f - alpha / A) / a0;
}

static void calc_butterworth_lpf(biquad_t *f, float f0) {
    float w0 = 2.0f * M_PI * f0 / SAMPLE_RATE;
    float alpha = sinf(w0) / 1.41421356f;
    float cosw0 = cosf(w0);
    float a0 = 1.0f + alpha;
    f->b0 = ((1.0f - cosw0) * 0.5f) / a0;
    f->b1 = (1.0f - cosw0) / a0;
    f->b2 = f->b0;
    f->a1 = (-2.0f * cosw0) / a0;
    f->a2 = (1.0f - alpha) / a0;
}

static void calc_butterworth_hpf(biquad_t *f, float f0) {
    float w0 = 2.0f * M_PI * f0 / SAMPLE_RATE;
    float alpha = sinf(w0) / 1.41421356f;
    float cosw0 = cosf(w0);
    float a0 = 1.0f + alpha;
    f->b0 = ((1.0f + cosw0) * 0.5f) / a0;
    f->b1 = -(1.0f + cosw0) / a0;
    f->b2 = f->b0;
    f->a1 = (-2.0f * cosw0) / a0;
    f->a2 = (1.0f - alpha) / a0;
}

static void update_dsp_filters(void) {
    for (int i = 0; i < NUM_BANDS; i++) {
        calc_peaking(&eqFilters[i], cfg.bands[i].freq, cfg.bands[i].q, cfg.bands[i].gain);
    }
    calc_butterworth_hpf(&hpfMain1, cfg.xoverFreq);
    calc_butterworth_hpf(&hpfMain2, cfg.xoverFreq);
    calc_butterworth_lpf(&lpfSub1, cfg.xoverFreq);
    calc_butterworth_lpf(&lpfSub2, cfg.xoverFreq);

    float effectiveBass = cfg.bassBoost + (cfg.loudness ? (1.0f - cfg.masterVol) * 6.0f : 0.0f);
    calc_peaking(&shelfBass, 75.0f, 0.7f, effectiveBass);
}

static inline float run_bq_L(biquad_t *f, float x) {
    float y = f->b0 * x + f->z1L;
    f->z1L = f->b1 * x - f->a1 * y + f->z2L;
    f->z2L = f->b2 * x - f->a2 * y;
    return y;
}

static inline float run_bq_R(biquad_t *f, float x) {
    float y = f->b0 * x + f->z1R;
    f->z1R = f->b1 * x - f->a1 * y + f->z2R;
    f->z2R = f->b2 * x - f->a2 * y;
    return y;
}

// ==================== ПАМЯТЬ NVS ====================
static void init_default_config(void) {
    memset(&cfg, 0, sizeof(cfg));
    cfg.powerOn = true;
    cfg.muted = false;
    cfg.inputMode = 0;
    cfg.autoReturnSec = 4;
    cfg.masterVol = 0.65f;
    cfg.subVol = 1.0f;
    cfg.xoverFreq = 80.0f;
    cfg.subInvert = false;
    cfg.mainDelayMs = 0.0f;
    cfg.subDelayMs = 0.0f;
    cfg.bassBoost = 0.0f;
    cfg.loudness = true;
    cfg.sleepTimerMin = 20;
    cfg.btnAction[0] = 2; // Нажатие энкодера = Mute
    cfg.btnAction[1] = 1; // Кнопка 1 = Power
    cfg.btnAction[2] = 3; // Кнопка 2 = Вход
    cfg.btnAction[3] = 4; // Кнопка 3 = Саб вкл/выкл
    cfg.btnAction[4] = 5; // Кнопка 4 = Loudness
    cfg.btnAction[5] = 2; // Кнопка 5 = Mute

    float defFreqs[NUM_BANDS] = {
        100, 160, 250, 400, 630, 1000, 1600, 2500, 4000, 6300, 8000, 10000, 13000, 16000, // Колонки (14)
        32, 45, 58, 72, 90, 115 // Сабвуфер (6 полос от комнатных мод)
    };
    for (int i = 0; i < NUM_BANDS; i++) {
        cfg.bands[i].freq = defFreqs[i];
        cfg.bands[i].q = (i >= 14) ? 3.0f : 1.4f;
        cfg.bands[i].gain = 0.0f;
    }
}

static void save_config(void) {
    nvs_handle_t h;
    if (nvs_open("dsp", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, "cfg", &cfg, sizeof(cfg));
        nvs_commit(h);
        nvs_close(h);
    }
}

static void load_config(void) {
    init_default_config();
    nvs_handle_t h;
    if (nvs_open("dsp", NVS_READONLY, &h) == ESP_OK) {
        size_t sz = sizeof(cfg);
        nvs_get_blob(h, "cfg", &cfg, &sz);
        nvs_close(h);
    }
    update_dsp_filters();
}

// ==================== УПРАВЛЕНИЕ ПИТАНИЕМ, СНОМ И СВЕТОДИОДОМ ====================
static void apply_power_state(void) {
    if (cfg.powerOn) {
        gpio_set_level(PIN_TRIGGER, 1);
        vTaskDelay(pdMS_TO_TICKS(80));
        gpio_set_level(PIN_DAC_XSMT, cfg.muted ? 0 : 1);
    } else {
        gpio_set_level(PIN_DAC_XSMT, 0); // Мягкий Mute ЦАПов до отключения реле
        vTaskDelay(pdMS_TO_TICKS(60));
        gpio_set_level(PIN_TRIGGER, 0);  // Обесточиваем усилители
    }
}

static void init_gpio_and_led(void) {
    gpio_config_t out_conf = {
        .pin_bit_mask = (1ULL << PIN_DAC_XSMT) | (1ULL << PIN_TRIGGER),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = 0, .pull_down_en = 0, .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&out_conf);

    gpio_config_t in_conf = {
        .pin_bit_mask = (1ULL << PIN_ENC_A) | (1ULL << PIN_ENC_B) | (1ULL << PIN_ENC_SW) |
                        (1ULL << PIN_BTN_1) | (1ULL << PIN_BTN_2) | (1ULL << PIN_BTN_3) |
                        (1ULL << PIN_BTN_4) | (1ULL << PIN_BTN_5) | (1ULL << PIN_IR_IN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = 1, .pull_down_en = 0, .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&in_conf);

    // ШИМ для плавного светодиода на лицевой панели
    ledc_timer_config_t led_timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_8_BIT,
        .timer_num = LEDC_TIMER_0, .freq_hz = 1000, .clk_cfg = LEDC_AUTO_CLK
    };
    ledc_timer_config(&led_timer);
    ledc_channel_config_t led_ch = {
        .gpio_num = PIN_LED_PWR, .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0, .timer_sel = LEDC_TIMER_0, .duty = 20, .hpoint = 0
    };
    ledc_channel_config(&led_ch);
}

// ==================== ПРЯМОЙ ПРИЁМ ОПТИКИ SPDIF ЧЕРЕЗ RMT ====================
static rmt_channel_handle_t spdif_rx_chan = NULL;
static rmt_symbol_word_t spdif_raw_syms[512];
static uint32_t spdif_shift = 0;
static uint8_t spdif_half_bit = 0, spdif_bit_cnt = 0;
static bool spdif_synced = false;
static int16_t spdif_left = 0;

static void decode_spdif_symbols(const rmt_symbol_word_t *syms, size_t count) {
    // Разрешение RMT = 80 МГц (1 тик = 12.5 нс). Для 48 кГц: 1UI ~ 13 тиков, 2UI ~ 26 тиков, 3UI ~ 39 тиков
    for (size_t i = 0; i < count; i++) {
        uint16_t d[2] = { syms[i].duration0, syms[i].duration1 };
        for (int k = 0; k < 2; k++) {
            uint16_t dur = d[k];
            if (dur < 6 || dur > 55) continue;
