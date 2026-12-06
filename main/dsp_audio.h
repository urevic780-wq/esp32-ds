#pragma once
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2s_std.h"
#include "driver/rmt_rx.h"
#include "esp_timer.h"

#define PIN_I2S0_BCLK   4
#define PIN_I2S0_LRCK   5
#define PIN_I2S0_DOUT   6
#define PIN_I2S0_DIN    17
#define PIN_I2S1_BCLK   15
#define PIN_I2S1_LRCK   16
#define PIN_I2S1_DOUT   1
#define PIN_SPDIF_IN    18

#define SAMPLE_RATE     48000.0f
#define NUM_BANDS       20
#define FRAMES_PER_BUF  256
#define MAX_DELAY_SAMPLES 1500
#define SPDIF_BUF_LEN   4096

typedef struct { float freq, q, gain; } eq_band_t;

typedef struct {
    bool powerOn, muted;
    int inputMode, autoReturnSec;
    float masterVol, subVol, xoverFreq;
    bool subInvert;
    float mainDelayMs, subDelayMs, bassBoost;
    bool loudness;
    int sleepTimerMin;
    int btnAction[6];
    uint32_t irCodes[5];
    eq_band_t bands[NUM_BANDS];
} dsp_config_t;

static dsp_config_t cfg;
static int activeSource = 1;
static int64_t lastBtSignalTime = 0, lastAudioTime = 0;

typedef struct { float b0, b1, b2, a1, a2, z1L, z2L, z1R, z2R; } biquad_t;
static biquad_t eqFilters[NUM_BANDS], hpfMain1, hpfMain2, lpfSub1, lpfSub2, shelfBass;
static float delayBufMainL[MAX_DELAY_SAMPLES], delayBufMainR[MAX_DELAY_SAMPLES], delayBufSub[MAX_DELAY_SAMPLES];
static int delayIdx = 0;

static volatile int32_t spdifRing[SPDIF_BUF_LEN * 2];
static volatile uint32_t spdifHead = 0, spdifTail = 0;
static i2s_chan_handle_t tx_chan0, rx_chan0, tx_chan1;

static void calc_peaking(biquad_t *f, float f0, float Q, float dB) {
    if (f0 < 20.0f) f0 = 20.0f;
    if (f0 > 20000.0f) f0 = 20000.0f;
    if (Q < 0.2f) Q = 0.2f;
    float A = powf(10.0f, dB / 40.0f);
    float w0 = 2.0f * M_PI * f0 / SAMPLE_RATE;
    float alpha = sinf(w0) / (2.0f * Q);
    float cosw0 = cosf(w0);
    float a0 = 1.0f + alpha / A;
    f->b0 = (1.0f + alpha * A) / a0; f->b1 = (-2.0f * cosw0) / a0; f->b2 = (1.0f - alpha * A) / a0;
    f->a1 = (-2.0f * cosw0) / a0; f->a2 = (1.0f - alpha / A) / a0;
}

static void calc_bw_lpf(biquad_t *f, float f0) {
    float w0 = 2.0f * M_PI * f0 / SAMPLE_RATE;
    float alpha = sinf(w0) / 1.41421356f, cosw0 = cosf(w0), a0 = 1.0f + alpha;
    f->b0 = ((1.0f - cosw0) * 0.5f) / a0; f->b1 = (1.0f - cosw0) / a0; f->b2 = f->b0;
    f->a1 = (-2.0f * cosw0) / a0; f->a2 = (1.0f - alpha) / a0;
}

static void calc_bw_hpf(biquad_t *f, float f0) {
    float w0 = 2.0f * M_PI * f0 / SAMPLE_RATE;
    float alpha = sinf(w0) / 1.41421356f, cosw0 = cosf(w0), a0 = 1.0f + alpha;
    f->b0 = ((1.0f + cosw0) * 0.5f) / a0; f->b1 = -(1.0f + cosw0) / a0; f->b2 = f->b0;
    f->a1 = (-2.0f * cosw0) / a0; f->a2 = (1.0f - alpha) / a0;
}

static void update_dsp_filters(void) {
    for (int i = 0; i < NUM_BANDS; i++) calc_peaking(&eqFilters[i], cfg.bands[i].freq, cfg.bands[i].q, cfg.bands[i].gain);
    calc_bw_hpf(&hpfMain1, cfg.xoverFreq); calc_bw_hpf(&hpfMain2, cfg.xoverFreq);
    calc_bw_lpf(&lpfSub1, cfg.xoverFreq);  calc_bw_lpf(&lpfSub2, cfg.xoverFreq);
    float effBass = cfg.bassBoost + (cfg.loudness ? (1.0f - cfg.masterVol) * 6.0f : 0.0f);
    calc_peaking(&shelfBass, 75.0f, 0.7f, effBass);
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

static rmt_channel_handle_t spdif_rx_chan = NULL;
static rmt_symbol_word_t spdif_raw_syms[512];
static uint32_t spdif_shift = 0;
static uint8_t spdif_half_bit = 0, spdif_bit_cnt = 0;
static bool spdif_synced = false;
static int32_t spdif_left = 0;

static void decode_spdif_symbols(const rmt_symbol_word_t *syms, size_t count) {
    for (size_t i = 0; i < count; i++) {
        uint16_t d[2] = { syms[i].duration0, syms[i].duration1 };
        for (int k = 0; k < 2; k++) {
            uint16_t dur = d[k];
            if (dur < 6 || dur > 55) continue;
            if (dur > 31) {
                spdif_synced = true; spdif_bit_cnt = 0; spdif_half_bit = 0; spdif_shift = 0;
            } else if (spdif_synced) {
                if (dur > 19) { spdif_shift >>= 1; spdif_bit_cnt++; spdif_half_bit = 0; }
                else if (++spdif_half_bit == 2) {
                    spdif_shift = (spdif_shift >> 1) | 0x80000000UL; spdif_bit_cnt++; spdif_half_bit = 0;
                }
                if (spdif_bit_cnt == 28) {
                    // Извлекаем все 24 бита звука и сдвигаем в 32-битный формат
                    int32_t pcm32 = (int32_t)((spdif_shift >> 4) & 0x00FFFFFF) << 8;
                    static bool isRight = false;
                    if (!isRight) spdif_left = pcm32;
                    else {
                        uint32_t next = (spdifHead + 1) % SPDIF_BUF_LEN;
                        if (next != spdifTail) {
                            spdifRing[spdifHead * 2] = spdif_left;
                            spdifRing[spdifHead * 2 + 1] = pcm32;
                            spdifHead = next;
                        }
                    }
                    isRight = !isRight; spdif_synced = false;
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
        .clk_src = RMT_CLK_SRC_DEFAULT, .resolution_hz = 80000000,
        .mem_block_symbols = 512, .gpio_num = PIN_SPDIF_IN,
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
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(48000),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = { .mclk = I2S_GPIO_UNUSED, .bclk = PIN_I2S0_BCLK, .ws = PIN_I2S0_LRCK,
                      .dout = PIN_I2S0_DOUT, .din = PIN_I2S0_DIN, .invert_flags = { false, false, false } }
    };
    i2s_channel_init_std_mode(tx_chan0, &std0_cfg);
    i2s_channel_init_std_mode(rx_chan0, &std0_cfg);
    i2s_channel_enable(tx_chan0);
    i2s_channel_enable(rx_chan0);

    i2s_chan_config_t chan1_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
    chan1_cfg.auto_clear = true;
    i2s_new_channel(&chan1_cfg, &tx_chan1, NULL);
    i2s_std_config_t std1_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(48000),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = { .mclk = I2S_GPIO_UNUSED, .bclk = PIN_I2S1_BCLK, .ws = PIN_I2S1_LRCK,
                      .dout = PIN_I2S1_DOUT, .din = I2S_GPIO_UNUSED, .invert_flags = { false, false, false } }
    };
    i2s_channel_init_std_mode(tx_chan1, &std1_cfg);
    i2s_channel_enable(tx_chan1);
}

static void dsp_audio_task(void *arg) {
    int32_t btBuf[FRAMES_PER_BUF * 2], outMain[FRAMES_PER_BUF * 2], outSub[FRAMES_PER_BUF * 2];
    size_t bytesRead = 0, bytesWritten = 0;
    float resamplePhase = 0.0f, prevL = 0, prevR = 0, currL = 0, currR = 0;
    const float scaleIn = 1.0f / 2147483648.0f;

    while (1) {
        i2s_channel_read(rx_chan0, btBuf, sizeof(btBuf), &bytesRead, portMAX_DELAY);
        bool btActiveNow = false;
        for (int i = 0; i < FRAMES_PER_BUF * 2; i += 8) if (llabs((long long)btBuf[i]) > 1500000LL) { btActiveNow = true; break; }
        int64_t nowMs = esp_timer_get_time() / 1000;
        if (btActiveNow) lastBtSignalTime = nowMs;

        if (cfg.inputMode == 1) activeSource = 1;
        else if (cfg.inputMode == 2) activeSource = 2;
        else activeSource = (btActiveNow || (nowMs - lastBtSignalTime < cfg.autoReturnSec * 1000)) ? 2 : 1;

        float volGain = (!cfg.powerOn || cfg.muted) ? 0.0f : (cfg.masterVol * cfg.masterVol);
        int dMain = (int)(cfg.mainDelayMs * 48.0f), dSub = (int)(cfg.subDelayMs * 48.0f);
        if (dMain >= MAX_DELAY_SAMPLES) dMain = MAX_DELAY_SAMPLES - 1;
        if (dSub >= MAX_DELAY_SAMPLES) dSub = MAX_DELAY_SAMPLES - 1;

        for (int i = 0; i < FRAMES_PER_BUF; i++) {
            float inL = 0.0f, inR = 0.0f;
            if (activeSource == 2) {
                // Bluetooth 32 бит / 48 кГц бит-в-бит
                inL = (float)btBuf[i * 2] * scaleIn;
                inR = (float)btBuf[i * 2 + 1] * scaleIn;
            } else {
                // Оптика 24 бита / 48 кГц (мягкая микро-подстройка под кварц ТВ)
                uint32_t avail = (spdifHead - spdifTail + SPDIF_BUF_LEN) % SPDIF_BUF_LEN;
                resamplePhase += (1.0f + ((float)avail - (SPDIF_BUF_LEN / 2)) * 0.000015f);
                while (resamplePhase >= 1.0f) {
                    resamplePhase -= 1.0f; prevL = currL; prevR = currR;
                    if (spdifTail != spdifHead) {
                        currL = (float)spdifRing[spdifTail * 2] * scaleIn;
                        currR = (float)spdifRing[spdifTail * 2 + 1] * scaleIn;
                        spdifTail = (spdifTail + 1) % SPDIF_BUF_LEN;
                    } else { currL = 0.0f; currR = 0.0f; }
                }
                inL = prevL + (currL - prevL) * resamplePhase;
                inR = prevR + (currR - prevR) * resamplePhase;
            }
            if (fabsf(inL) > 0.0005f || fabsf(inR) > 0.0005f) lastAudioTime = nowMs;

            inL = run_bq_L(&shelfBass, inL); inR = run_bq_R(&shelfBass, inR);
            float mL = run_bq_L(&hpfMain2, run_bq_L(&hpfMain1, inL));
            float mR = run_bq_R(&hpfMain2, run_bq_R(&hpfMain1, inR));
            for (int b = 0; b < 14; b++) { mL = run_bq_L(&eqFilters[b], mL); mR = run_bq_R(&eqFilters[b], mR); }

            float s = run_bq_L(&lpfSub2, run_bq_L(&lpfSub1, (inL + inR) * 0.5f));
            for (int b = 14; b < NUM_BANDS; b++) s = run_bq_L(&eqFilters[b], s);
            if (cfg.subInvert) s = -s;

            delayBufMainL[delayIdx] = mL; delayBufMainR[delayIdx] = mR; delayBufSub[delayIdx] = s;
            int idxM = (delayIdx - dMain + MAX_DELAY_SAMPLES) % MAX_DELAY_SAMPLES;
            int idxS = (delayIdx - dSub  + MAX_DELAY_SAMPLES) % MAX_DELAY_SAMPLES;
            delayIdx = (delayIdx + 1) % MAX_DELAY_SAMPLES;

            float fML = delayBufMainL[idxM] * volGain, fMR = delayBufMainR[idxM] * volGain;
            float fS  = delayBufSub[idxS] * volGain * cfg.subVol;
            if (fML > 0.99f) fML = 0.99f; else if (fML < -0.99f) fML = -0.99f;
            if (fMR > 0.99f) fMR = 0.99f; else if (fMR < -0.99f) fMR = -0.99f;
            if (fS  > 0.99f) fS  = 0.99f; else if (fS  < -0.99f) fS  = -0.99f;

            outMain[i * 2] = (int32_t)(fML * 2147483000.0f); outMain[i * 2 + 1] = (int32_t)(fMR * 2147483000.0f);
            outSub[i * 2]  = (int32_t)(fS  * 2147483000.0f); outSub[i * 2 + 1]  = (int32_t)(fS  * 2147483000.0f);
        }
        i2s_channel_write(tx_chan0, outMain, sizeof(outMain), &bytesWritten, portMAX_DELAY);
        i2s_channel_write(tx_chan1, outSub,  sizeof(outSub),  &bytesWritten, portMAX_DELAY);
    }
}
