#pragma GCC diagnostic warning "-Wall"
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wunused-variable"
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
static int activeSource = 1; // 1 = Оптика, 2 = BT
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
    for (size_t i = 0; i < count; i++) {
        uint16_t d[2] = { syms[i].duration0, syms[i].duration1 };
        for (int k = 0; k < 2; k++) {
            uint16_t dur = d[k];
            if (dur < 6 || dur > 55) continue;
            if (dur > 31) {
                spdif_synced = true;
                spdif_bit_cnt = 0;
                spdif_half_bit = 0;
                spdif_shift = 0;
            } else if (spdif_synced) {
                if (dur > 19) {
                    spdif_shift >>= 1;
                    spdif_bit_cnt++;
                    spdif_half_bit = 0;
                } else {
                    if (++spdif_half_bit == 2) {
                        spdif_shift = (spdif_shift >> 1) | 0x80000000UL;
                        spdif_bit_cnt++;
                        spdif_half_bit = 0;
                    }
                }
                if (spdif_bit_cnt == 28) {
                    int16_t pcm16 = (int16_t)((spdif_shift >> 12) & 0xFFFF);
                    static bool isRight = false;
                    if (!isRight) {
                        spdif_left = pcm16;
                    } else {
                        uint32_t next = (spdifHead + 1) % SPDIF_BUF_LEN;
                        if (next != spdifTail) {
                            spdifRing[spdifHead * 2] = spdif_left;
                            spdifRing[spdifHead * 2 + 1] = pcm16;
                            spdifHead = next;
                        }
                    }
                    isRight = !isRight;
                    spdif_synced = false;
                }
            }
        }
    }
}

static bool IRAM_ATTR on_spdif_rx_done(rmt_channel_handle_t ch, const rmt_rx_done_event_data_t *edata, void *user) {
    decode_spdif_symbols(edata->received_symbols, edata->num_symbols);
    rmt_receive_config_t rx_cfg = { .signal_range_min_ns = 100, .signal_range_max_ns = 1000 };
    rmt_receive(ch, spdif_raw_syms, sizeof(spdif_raw_syms), &rx_cfg);
    return false;
}

static void init_spdif_direct(void) {
    rmt_rx_channel_config_t rx_chan_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 80000000,
        .mem_block_symbols = 512,
        .gpio_num = PIN_SPDIF_IN,
    };
    rmt_new_rx_channel(&rx_chan_cfg, &spdif_rx_chan);
    rmt_rx_event_callbacks_t cbs = { .on_recv_done = on_spdif_rx_done };
    rmt_rx_register_event_callbacks(spdif_rx_chan, &cbs, NULL);
    rmt_enable(spdif_rx_chan);
    rmt_receive_config_t rx_cfg = { .signal_range_min_ns = 100, .signal_range_max_ns = 1000 };
    rmt_receive(spdif_rx_chan, spdif_raw_syms, sizeof(spdif_raw_syms), &rx_cfg);
}

static void init_i2s_ports(void) {
    i2s_chan_config_t chan0_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan0_cfg.auto_clear = true;
    i2s_new_channel(&chan0_cfg, &tx_chan0, &rx_chan0);

    i2s_std_config_t std0_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(44100),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED, .bclk = PIN_I2S0_BCLK, .ws = PIN_I2S0_LRCK,
            .dout = PIN_I2S0_DOUT, .din = PIN_I2S0_DIN, .invert_flags = { false, false, false }
        }
    };
    std0_cfg.clk_cfg.clk_src = I2S_CLK_SRC_APLL;
    i2s_channel_init_std_mode(tx_chan0, &std0_cfg);
    i2s_channel_init_std_mode(rx_chan0, &std0_cfg);
    i2s_channel_enable(tx_chan0);
    i2s_channel_enable(rx_chan0);

    i2s_chan_config_t chan1_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
    chan1_cfg.auto_clear = true;
    i2s_new_channel(&chan1_cfg, &tx_chan1, NULL);

    i2s_std_config_t std1_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(44100),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED, .bclk = PIN_I2S1_BCLK, .ws = PIN_I2S1_LRCK,
            .dout = PIN_I2S1_DOUT, .din = I2S_GPIO_UNUSED, .invert_flags = { false, false, false }
        }
    };
    std1_cfg.clk_cfg.clk_src = I2S_CLK_SRC_APLL;
    i2s_channel_init_std_mode(tx_chan1, &std1_cfg);
    i2s_channel_enable(tx_chan1);
}

static void dsp_audio_task(void *arg) {
    int16_t btBuf[FRAMES_PER_BUF * 2];
    int16_t outMain[FRAMES_PER_BUF * 2];
    int16_t outSub[FRAMES_PER_BUF * 2];
    size_t bytesRead = 0, bytesWritten = 0;
    float resamplePhase = 0.0f;
    float prevL = 0, prevR = 0, currL = 0, currR = 0;

    while (1) {
        i2s_channel_read(rx_chan0, btBuf, sizeof(btBuf), &bytesRead, portMAX_DELAY);

        bool btActiveNow = false;
        for (int i = 0; i < FRAMES_PER_BUF * 2; i += 8) {
            if (abs(btBuf[i]) > 25) { btActiveNow = true; break; }
        }
        int64_t nowMs = esp_timer_get_time() / 1000;
        if (btActiveNow) lastBtSignalTime = nowMs;

        if (cfg.inputMode == 1) activeSource = 1;
        else if (cfg.inputMode == 2) activeSource = 2;
        else {
            if (btActiveNow || (nowMs - lastBtSignalTime < cfg.autoReturnSec * 1000)) activeSource = 2;
            else activeSource = 1;
        }

        float volGain = (!cfg.powerOn || cfg.muted) ? 0.0f : (cfg.masterVol * cfg.masterVol);
        int dMainSamp = (int)(cfg.mainDelayMs * 44.1f);
        int dSubSamp  = (int)(cfg.subDelayMs * 44.1f);
        if (dMainSamp >= MAX_DELAY_SAMPLES) dMainSamp = MAX_DELAY_SAMPLES - 1;
        if (dSubSamp >= MAX_DELAY_SAMPLES)  dSubSamp = MAX_DELAY_SAMPLES - 1;

        for (int i = 0; i < FRAMES_PER_BUF; i++) {
            float inL = 0.0f, inR = 0.0f;

            if (activeSource == 2) {
                inL = btBuf[i * 2] / 32768.0f;
                inR = btBuf[i * 2 + 1] / 32768.0f;
            } else {
                uint32_t avail = (spdifHead - spdifTail + SPDIF_BUF_LEN) % SPDIF_BUF_LEN;
                float driftAdjust = ((float)avail - (SPDIF_BUF_LEN / 2)) * 0.00002f;
                resamplePhase += (spdifRateRatio + driftAdjust);
                while (resamplePhase >= 1.0f) {
                    resamplePhase -= 1.0f;
                    prevL = currL; prevR = currR;
                    if (spdifTail != spdifHead) {
                        currL = spdifRing[spdifTail * 2] / 32768.0f;
                        currR = spdifRing[spdifTail * 2 + 1] / 32768.0f;
                        spdifTail = (spdifTail + 1) % SPDIF_BUF_LEN;
                    } else {
                        currL = 0.0f; currR = 0.0f;
                    }
                }
                inL = prevL + (currL - prevL) * resamplePhase;
                inR = prevR + (currR - prevR) * resamplePhase;
            }

            if (fabsf(inL) > 0.001f || fabsf(inR) > 0.001f) lastAudioTime = nowMs;

            inL = run_bq_L(&shelfBass, inL);
            inR = run_bq_R(&shelfBass, inR);

            float mL = run_bq_L(&hpfMain2, run_bq_L(&hpfMain1, inL));
            float mR = run_bq_R(&hpfMain2, run_bq_R(&hpfMain1, inR));
            for (int b = 0; b < 14; b++) {
                mL = run_bq_L(&eqFilters[b], mL);
                mR = run_bq_R(&eqFilters[b], mR);
            }

            float mono = (inL + inR) * 0.5f;
            float s = run_bq_L(&lpfSub2, run_bq_L(&lpfSub1, mono));
            for (int b = 14; b < NUM_BANDS; b++) {
                s = run_bq_L(&eqFilters[b], s);
            }
            if (cfg.subInvert) s = -s;

            delayBufMainL[delayIdx] = mL;
            delayBufMainR[delayIdx] = mR;
            delayBufSub[delayIdx]   = s;

            int idxM = (delayIdx - dMainSamp + MAX_DELAY_SAMPLES) % MAX_DELAY_SAMPLES;
            int idxS = (delayIdx - dSubSamp  + MAX_DELAY_SAMPLES) % MAX_DELAY_SAMPLES;
            delayIdx = (delayIdx + 1) % MAX_DELAY_SAMPLES;

            float finalML = delayBufMainL[idxM] * volGain;
            float finalMR = delayBufMainR[idxM] * volGain;
            float finalS  = delayBufSub[idxS] * volGain * cfg.subVol;

            if (finalML > 0.99f) finalML = 0.99f; else if (finalML < -0.99f) finalML = -0.99f;
            if (finalMR > 0.99f) finalMR = 0.99f; else if (finalMR < -0.99f) finalMR = -0.99f;
            if (finalS  > 0.99f) finalS  = 0.99f; else if (finalS  < -0.99f) finalS  = -0.99f;

            outMain[i * 2]     = (int16_t)(finalML * 32767.0f);
            outMain[i * 2 + 1] = (int16_t)(finalMR * 32767.0f);
            outSub[i * 2]      = (int16_t)(finalS  * 32767.0f);
            outSub[i * 2 + 1]  = (int16_t)(finalS  * 32767.0f);
        }

        i2s_channel_write(tx_chan0, outMain, sizeof(outMain), &bytesWritten, portMAX_DELAY);
        i2s_channel_write(tx_chan1, outSub,  sizeof(outSub),  &bytesWritten, portMAX_DELAY);
    }
}
static void execute_action(int act) {
    if (act == 1) {
        cfg.powerOn = !cfg.powerOn;
        apply_power_state();
    } else if (act == 2) {
        cfg.muted = !cfg.muted;
        if (cfg.powerOn) gpio_set_level(PIN_DAC_XSMT, cfg.muted ? 0 : 1);
    } else if (act == 3) {
        cfg.inputMode = (cfg.inputMode + 1) % 3;
    } else if (act == 4) {
        cfg.subVol = (cfg.subVol > 0.05f) ? 0.0f : 1.0f;
    } else if (act == 5) {
        cfg.loudness = !cfg.loudness;
        update_dsp_filters();
    }
}

static void ui_control_task(void *arg) {
    int lastEncA = gpio_get_level(PIN_ENC_A);
    int lastBtnState[6] = {1, 1, 1, 1, 1, 1};
    int btnPins[6] = {PIN_ENC_SW, PIN_BTN_1, PIN_BTN_2, PIN_BTN_3, PIN_BTN_4, PIN_BTN_5};
    int ledBlinkPhase = 0;

    while (1) {
        int encA = gpio_get_level(PIN_ENC_A);
        if (encA != lastEncA && encA == 0) {
            if (!cfg.powerOn) { cfg.powerOn = true; apply_power_state(); }
            cfg.muted = false;
            gpio_set_level(PIN_DAC_XSMT, 1);
            if (gpio_get_level(PIN_ENC_B) != encA) cfg.masterVol += 0.02f;
            else cfg.masterVol -= 0.02f;
            if (cfg.masterVol > 1.0f) cfg.masterVol = 1.0f;
            if (cfg.masterVol < 0.0f) cfg.masterVol = 0.0f;
            update_dsp_filters();
        }
        lastEncA = encA;

        for (int i = 0; i < 6; i++) {
            int st = gpio_get_level(btnPins[i]);
            if (st == 0 && lastBtnState[i] == 1) {
                execute_action(cfg.btnAction[i]);
                vTaskDelay(pdMS_TO_TICKS(180));
            }
            lastBtnState[i] = st;
        }

        if (gpio_get_level(PIN_IR_IN) == 0) {
            uint32_t code = 0;
            int64_t t0 = esp_timer_get_time();
            while (gpio_get_level(PIN_IR_IN) == 0 && (esp_timer_get_time() - t0) < 12000);
            int64_t startLow = esp_timer_get_time() - t0;
            if (startLow > 3500 && startLow < 10500) {
                while (gpio_get_level(PIN_IR_IN) == 1 && (esp_timer_get_time() - t0) < 16000);
                for (int b = 0; b < 32; b++) {
                    int64_t tb = esp_timer_get_time();
                    while (gpio_get_level(PIN_IR_IN) == 0 && (esp_timer_get_time() - tb) < 2000);
                    int64_t th = esp_timer_get_time();
                    while (gpio_get_level(PIN_IR_IN) == 1 && (esp_timer_get_time() - th) < 3000);
                    int64_t highLen = esp_timer_get_time() - th;
                    if (highLen > 2500) break;
                    code = (code << 1) | (highLen > 1000 ? 1 : 0);
                }
                if (code != 0) {
                    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 255);
                    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
                    if (learnIrSlot >= 0 && learnIrSlot < 5) {
                        cfg.irCodes[learnIrSlot] = code;
                        learnIrSlot = -1;
                        save_config();
                    } else {
                        if (code == cfg.irCodes[0]) execute_action(1);
                        else if (code == cfg.irCodes[1]) {
                            cfg.muted = false; gpio_set_level(PIN_DAC_XSMT, 1);
                            cfg.masterVol = fminf(1.0f, cfg.masterVol + 0.03f);
                            update_dsp_filters();
                        } else if (code == cfg.irCodes[2]) {
                            cfg.masterVol = fmaxf(0.0f, cfg.masterVol - 0.03f);
                            update_dsp_filters();
                        } else if (code == cfg.irCodes[3]) execute_action(2);
                        else if (code == cfg.irCodes[4]) execute_action(3);
                    }
                    vTaskDelay(pdMS_TO_TICKS(120));
                }
            }
        }

        if (cfg.powerOn && cfg.sleepTimerMin > 0) {
            if ((esp_timer_get_time() / 1000 - lastAudioTime) > (int64_t)cfg.sleepTimerMin * 60000) {
                cfg.powerOn = false;
                apply_power_state();
            }
        }

        ledBlinkPhase = (ledBlinkPhase + 1) % 40;
        uint32_t duty = 15;
        if (learnIrSlot >= 0) duty = (ledBlinkPhase % 4 < 2) ? 255 : 0;
        else if (cfg.powerOn && cfg.muted) duty = (ledBlinkPhase < 20) ? 220 : 10;
        else if (cfg.powerOn) duty = 240;
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);

        vTaskDelay(pdMS_TO_TICKS(15));
    }
}

static const char INDEX_HTML[] =
"<!DOCTYPE html><html lang='ru'><head><meta charset='UTF-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>ESP32-S3 2.1 DSP</title><style>"
"body{font-family:sans-serif;background:#111;color:#eee;margin:0;padding:12px}"
".card{background:#1d1d1d;border-radius:10px;padding:12px;margin-bottom:12px}"
".row{display:flex;justify-content:space-between;align-items:center;margin:6px 0;gap:6px}"
"input[type=range]{width:100%;accent-color:#00bcd4}"
"input[type=number],select{background:#2b2b2b;color:#fff;border:1px solid #444;border-radius:5px;padding:4px}"
"button{background:#00bcd4;color:#000;border:none;border-radius:6px;padding:8px 12px;font-weight:bold;cursor:pointer}"
".btn-dark{background:#333;color:#fff}.btn-red{background:#e53935;color:#fff}"
".band{border-bottom:1px solid #2b2b2b;padding:6px 0;font-size:13px}"
"</style></head><body>"
"<h3 style='text-align:center;color:#00bcd4;margin:4px 0 12px'>ESP32-S3 2.1 Audio DSP (44.1 kHz)</h3>"
"<div class='card'>"
"<div class='row'><button id='pwrBtn' onclick='cmd(\"pwr\")'>Питание: ВКЛ</button>"
"<button id='muteBtn' class='btn-dark' onclick='cmd(\"mute\")'>Mute</button>"
"<select id='inMode' onchange='setMain()'><option value='0'>Вход: Авто</option><option value='1'>Оптика ТВ</option><option value='2'>Bluetooth</option></select></div>"
"<div class='row'><span>Громкость: <b id='vT'>65</b>%</span><span>Саб: <b id='svT'>100</b>%</span></div>"
"<input type='range' id='vol' min='0' max='100' oninput='setMain()'>"
"<input type='range' id='svol' min='0' max='150' oninput='setMain()'>"
"<div class='row'><span>Кроссовер: <b id='xoT'>80</b> Гц</span><label><input type='checkbox' id='inv' onchange='setMain()'> Фаза 180°</label><label><input type='checkbox' id='loud' onchange='setMain()'> Loudness</label></div>"
"<input type='range' id='xo' min='40' max='160' oninput='setMain()'>"
"<div class='row'><span>Задержка колонок: <b id='dmT'>0</b> мс</span><span>Задержка саба: <b id='dsT'>0</b> мс</span></div>"
"<input type='range' id='dm' min='0' max='25' step='0.2' oninput='setMain()'>"
"<input type='range' id='ds' min='0' max='25' step='0.2' oninput='setMain()'>"
"<div class='row'><span>Автосон (мин, 0=выкл):</span><input type='number' id='slp' style='width:55px' onchange='setMain()'></div>"
"</div>"
"<div class='card'><b>Обучение ИК-пульта ТВ</b>"
"<div class='row'><button class='btn-dark' onclick='learn(0)'>Питание</button><button class='btn-dark' onclick='learn(1)'>Громк +</button><button class='btn-dark' onclick='learn(2)'>Громк -</button><button class='btn-dark' onclick='learn(3)'>Mute</button><button class='btn-dark' onclick='learn(4)'>Вход</button></div>"
"<div id='irMsg' style='font-size:12px;color:#00bcd4'></div></div>"
"<div class='card'><b>Назначение кнопок (0=Энкодер, 1..5=Кнопки)</b><div id='btns'></div></div>"
"<div class='card'><b>20-полосный PEQ (1-14: Колонки, 15-20: Сабвуфер)</b><div id='eq'></div></div>"
"<button style='width:100%;padding:12px' onclick='fetch(\"/api?save=1\").then(()=>alert(\"Сохранено!\"))'>Сохранить всё в память ESP32</button>"
"<script>"
"const acts=['Откл','Питание','Mute','Смена входа','Саб Вкл/Выкл','Loudness'];"
"async function load(){const s=await(await fetch('/state')).json();"
"document.getElementById('pwrBtn').innerText=s.pwr?'Питание: ВКЛ':'Питание: ВЫКЛ';"
"document.getElementById('pwrBtn').className=s.pwr?'':'btn-red';"
"document.getElementById('muteBtn').className=s.mute?'btn-red':'btn-dark';"
"document.getElementById('inMode').value=s.in;"
"document.getElementById('vol').value=Math.round(s.vol*100);document.getElementById('vT').innerText=Math.round(s.vol*100);"
"document.getElementById('svol').value=Math.round(s.svol*100);document.getElementById('svT').innerText=Math.round(s.svol*100);"
"document.getElementById('xo').value=s.xo;document.getElementById('xoT').innerText=s.xo;"
"document.getElementById('inv').checked=s.inv;document.getElementById('loud').checked=s.loud;"
"document.getElementById('dm').value=s.dm;document.getElementById('dmT').innerText=s.dm;"
"document.getElementById('ds').value=s.ds;document.getElementById('dsT').innerText=s.ds;"
"document.getElementById('slp').value=s.slp;"
"let bh='';s.btns.forEach((a,i)=>{bh+=`<div class='row'><span>Кнопка ${i}</span><select onchange='fetch(\"/api?b=${i}&a=\"+this.value)'>`+acts.map((n,v)=>`<option value='${v}' ${a==v?'selected':''}>${n}</option>`).join('')+`</select></div>`;});"
"document.getElementById('btns').innerHTML=bh;"
"let eh='';s.eq.forEach((b,i)=>{eh+=`<div class='band'><div class='row'><b>${i<14?'Кол':'Саб'} ${i+1}</b><div>Гц:<input type='number' style='width:55px' value='${b.f}' onchange='sb(${i},this.value,${b.q},${b.g})'> Q:<input type='number' step='0.1' style='width:45px' value='${b.q}' onchange='sb(${i},${b.f},this.value,${b.g})'></div><b id='gt${i}'>${b.g}дБ</b></div><input type='range' min='-15' max='15' step='0.5' value='${b.g}' oninput='document.getElementById(\"gt${i}\").innerText=this.value+\"дБ\";sb(${i},${b.f},${b.q},this.value)'></div>`;});"
"document.getElementById('eq').innerHTML=eh;}"
"function setMain(){const v=vol.value/100,sv=svol.value/100,x=xo.value,iv=inv.checked?1:0,ld=loud.checked?1:0,m1=dm.value,m2=ds.value,im=inMode.value,sl=slp.value;"
"vT.innerText=vol.value;svT.innerText=svol.value;xoT.innerText=x;dmT.innerText=m1;dsT.innerText=m2;"
