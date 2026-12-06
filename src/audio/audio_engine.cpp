#include "audio/audio_engine.h"

#include <atomic>
#include <math.h>
#include <string.h>
#include <driver/i2s.h>
#include <esp_intr_alloc.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

AudioEngine Audio;

namespace {

static const uint8_t WT_BITS = 11;
static const uint16_t WT_SIZE = (1U << WT_BITS); // 2048 mẫu
static const uint32_t WT_FRAC_BITS = 32U - WT_BITS;
static const float WT_FRAC_INV = 1.0f / (float)(1UL << WT_FRAC_BITS);

// Bảng wavetable lưu trong DRAM nội (tránh PSRAM để đảm bảo không cache miss khi render)
static float s_wtBright[WT_SIZE + 1];
static float s_wtMellow[WT_SIZE + 1];

struct Voice {
    bool active;
    bool released;
    uint8_t key;
    uint32_t ph1;
    uint32_t ph2;
    uint32_t inc1;
    uint32_t inc2;
    float attackPos;
    float attackInc;
    float attackFrom;
    float e1;
    float e2;
    float k1;
    float k2;
    float rel;
    float kRel;
    float bright;
    float kBright;
    float noiseEnv;
    float kNoise;
    float lp;
    float gain;
    float gainL;
    float gainR;
    float level;
    uint32_t order;
};

static Voice s_voices[MAX_POLYPHONY];
static uint32_t s_voiceOrder = 0;
static uint32_t s_noiseSeed = 0x12345678UL;

static float s_masterGain = 0.0f;
static float s_limEnv = 0.0f;

static float s_mixL[AUDIO_BLOCK_FRAMES];
static float s_mixR[AUDIO_BLOCK_FRAMES];
static int16_t s_audioBuf[AUDIO_BLOCK_FRAMES * 2];

static QueueHandle_t s_cmdQueue = NULL;
static TaskHandle_t s_audioTask = NULL;
static std::atomic<uint32_t> s_renderBusyUs(0);
static std::atomic<uint8_t> s_volumePct(VOL_DEFAULT);
static std::atomic<uint8_t> s_activeVoices(0);
static std::atomic<bool> s_running(false);

static void normalizeTable(float* tbl) {
    float peak = 0.0f;
    for (uint16_t i = 0; i < WT_SIZE; ++i) {
        float a = fabsf(tbl[i]);
        if (a > peak) {
            peak = a;
        }
    }
    if (peak > 1e-6f) {
        float inv = 1.0f / peak;
        for (uint16_t i = 0; i < WT_SIZE; ++i) {
            tbl[i] *= inv;
        }
    }
    tbl[WT_SIZE] = tbl[0]; // Phần tử bảo vệ cho nội suy tuyến tính
}

static void buildWavetables() {
    static const float BRIGHT_HARMONICS[] = {
        1.0f, 0.60f, 0.40f, 0.28f, 0.20f, 0.14f,
        0.10f, 0.075f, 0.055f, 0.04f, 0.03f, 0.02f
    };
    static const float MELLOW_HARMONICS[] = {
        1.0f, 0.35f, 0.12f, 0.05f, 0.02f
    };

    const size_t nBright = sizeof(BRIGHT_HARMONICS) / sizeof(BRIGHT_HARMONICS[0]);
    const size_t nMellow = sizeof(MELLOW_HARMONICS) / sizeof(MELLOW_HARMONICS[0]);

    for (uint16_t i = 0; i < WT_SIZE; ++i) {
        float theta = (2.0f * (float)M_PI * (float)i) / (float)WT_SIZE;

        float sb = 0.0f;
        for (size_t h = 0; h < nBright; ++h) {
            sb += BRIGHT_HARMONICS[h] * sinf((float)(h + 1) * theta);
        }
        s_wtBright[i] = sb;

        float sm = 0.0f;
        for (size_t h = 0; h < nMellow; ++h) {
            sm += MELLOW_HARMONICS[h] * sinf((float)(h + 1) * theta);
        }
        s_wtMellow[i] = sm;
    }

    normalizeTable(s_wtBright);
    normalizeTable(s_wtMellow);
}

static inline float IRAM_ATTR lookupTable(const float* tbl, uint32_t ph) {
    uint32_t idx = ph >> WT_FRAC_BITS;
    float frac = (float)(ph & ((1UL << WT_FRAC_BITS) - 1UL)) * WT_FRAC_INV;
    float a = tbl[idx];
    float b = tbl[idx + 1];
    return a + (b - a) * frac;
}

static inline float IRAM_ATTR softClip(float x) {
    if (x >= 3.0f) {
        return 1.0f;
    }
    if (x <= -3.0f) {
        return -1.0f;
    }
    float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

static void startVoice(Voice& v, uint8_t key, uint8_t velocity) {
    bool wasActive = v.active;
    float prevLevel = wasActive ? v.level : 0.0f;

    float midi = (float)(MIDI_NOTE_BASE + key);
    float f = 440.0f * powf(2.0f, (midi - 69.0f) / 12.0f);

    if (!wasActive) {
        v.ph1 = 0;
        v.ph2 = 0;
    }

    v.inc1 = (uint32_t)((double)f * 4294967296.0 / (double)SAMPLE_RATE);
    v.inc2 = (uint32_t)((double)f * 1.0012 * 4294967296.0 / (double)SAMPLE_RATE);

    float ps = powf(261.63f / f, 0.5f);
    float tau1 = 0.25f * ps;
    float tau2 = 2.80f * ps;
    float tauBright = 0.30f * ps;

    v.k1 = expf(-1.0f / (tau1 * (float)SAMPLE_RATE));
    v.k2 = expf(-1.0f / (tau2 * (float)SAMPLE_RATE));
    v.kBright = expf(-1.0f / (tauBright * (float)SAMPLE_RATE));

    v.e1 = 0.55f;
    v.e2 = 0.45f;
    v.bright = 1.0f;
    v.rel = 1.0f;
    v.kRel = expf(-1.0f / (0.10f * (float)SAMPLE_RATE));
    v.released = false;

    v.attackPos = 0.0f;
    v.attackInc = 1.0f / (0.003f * (float)SAMPLE_RATE);
    v.attackFrom = prevLevel;

    v.noiseEnv = 0.6f;
    v.kNoise = expf(-1.0f / (0.006f * (float)SAMPLE_RATE));
    v.lp = 0.0f;

    v.gain = ((float)velocity / 127.0f) * 0.28f;
    float pan = 0.25f + 0.50f * ((float)key / (float)(NUM_PIANO_KEYS - 1));
    v.gainL = cosf(pan * ((float)M_PI * 0.5f));
    v.gainR = sinf(pan * ((float)M_PI * 0.5f));

    v.key = key;
    v.order = ++s_voiceOrder;
    v.active = true;
}

static int allocateVoice(uint8_t key) {
    // 1. Ưu tiên retrigger voice đang active cùng phím
    for (int i = 0; i < MAX_POLYPHONY; ++i) {
        if (s_voices[i].active && s_voices[i].key == key) {
            return i;
        }
    }
    // 2. Voice rảnh
    for (int i = 0; i < MAX_POLYPHONY; ++i) {
        if (!s_voices[i].active) {
            return i;
        }
    }
    // 3. Voice đã nhả (released) có mức âm lượng thấp nhất
    int bestRelIdx = -1;
    float lowestLevel = 1e9f;
    for (int i = 0; i < MAX_POLYPHONY; ++i) {
        if (s_voices[i].released && s_voices[i].level < lowestLevel) {
            lowestLevel = s_voices[i].level;
            bestRelIdx = i;
        }
    }
    if (bestRelIdx >= 0) {
        return bestRelIdx;
    }
    // 4. Voice cũ nhất (order nhỏ nhất)
    int oldestIdx = 0;
    uint32_t oldestOrder = s_voices[0].order;
    for (int i = 1; i < MAX_POLYPHONY; ++i) {
        if (s_voices[i].order < oldestOrder) {
            oldestOrder = s_voices[i].order;
            oldestIdx = i;
        }
    }
    return oldestIdx;
}

} // namespace

bool AudioEngine::begin() {
    buildWavetables();
    memset(s_voices, 0, sizeof(s_voices));

    float initVol = (float)s_volumePct.load() / 100.0f;
    s_masterGain = initVol * initVol;
    s_limEnv = 0.0f;
    s_running.store(false);
    s_activeVoices.store(0);

    s_cmdQueue = xQueueCreate(AUDIO_QUEUE_LEN, sizeof(AudioCmd));
    if (s_cmdQueue == NULL) {
        Serial.println("[Audio] Failed to create FreeRTOS command queue");
        return false;
    }

    // Cấu hình I2S Legacy cho PCM5102A (không dùng designated initializer theo chuẩn C++11)
    i2s_config_t i2sCfg = {};
    i2sCfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
    i2sCfg.sample_rate = SAMPLE_RATE;
    i2sCfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
    i2sCfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
    i2sCfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
    i2sCfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
    i2sCfg.dma_buf_count = I2S_DMA_BUF_COUNT;
    i2sCfg.dma_buf_len = I2S_DMA_BUF_LEN;
    i2sCfg.use_apll = false; // ESP32-S3 không hỗ trợ APLL
    i2sCfg.tx_desc_auto_clear = true;
    i2sCfg.fixed_mclk = 0;

    esp_err_t err = i2s_driver_install(I2S_NUM_0, &i2sCfg, 0, NULL);
    if (err != ESP_OK) {
        Serial.printf("[Audio] i2s_driver_install failed: %d\n", (int)err);
        vQueueDelete(s_cmdQueue);
        s_cmdQueue = NULL;
        return false;
    }

    i2s_pin_config_t pinCfg = {};
    pinCfg.mck_io_num = I2S_PIN_NO_CHANGE;
    pinCfg.bck_io_num = PIN_I2S_BCLK;
    pinCfg.ws_io_num = PIN_I2S_LRC;
    pinCfg.data_out_num = PIN_I2S_DIN;
    pinCfg.data_in_num = I2S_PIN_NO_CHANGE;

    err = i2s_set_pin(I2S_NUM_0, &pinCfg);
    if (err != ESP_OK) {
        Serial.printf("[Audio] i2s_set_pin failed: %d\n", (int)err);
        i2s_driver_uninstall(I2S_NUM_0);
        vQueueDelete(s_cmdQueue);
        s_cmdQueue = NULL;
        return false;
    }

    err = i2s_zero_dma_buffer(I2S_NUM_0);
    if (err != ESP_OK) {
        Serial.printf("[Audio] Warning: i2s_zero_dma_buffer returned %d\n", (int)err);
    }

    BaseType_t ok = xTaskCreatePinnedToCore(
        taskEntry,
        "AudioTask",
        AUDIO_TASK_STACK,
        this,
        AUDIO_TASK_PRIO,
        &s_audioTask,
        AUDIO_TASK_CORE
    );
    if (ok != pdPASS) {
        Serial.println("[Audio] Failed to create AudioTask on Core 0");
        s_audioTask = NULL;
        i2s_driver_uninstall(I2S_NUM_0);
        vQueueDelete(s_cmdQueue);
        s_cmdQueue = NULL;
        return false;
    }

    return true;
}

bool AudioEngine::noteOn(uint8_t key, uint8_t velocity) {
    if (s_cmdQueue == NULL || key >= NUM_PIANO_KEYS) {
        return false;
    }
    AudioCmd cmd;
    cmd.type = AudioCmdType::NoteOn;
    cmd.key = key;
    cmd.velocity = velocity;
    return (xQueueSend(s_cmdQueue, &cmd, 0) == pdTRUE);
}

bool AudioEngine::noteOff(uint8_t key) {
    if (s_cmdQueue == NULL || key >= NUM_PIANO_KEYS) {
        return false;
    }
    AudioCmd cmd;
    cmd.type = AudioCmdType::NoteOff;
    cmd.key = key;
    cmd.velocity = 0;
    return (xQueueSend(s_cmdQueue, &cmd, 0) == pdTRUE);
}

void AudioEngine::allNotesOff() {
    if (s_cmdQueue == NULL) {
        return;
    }
    AudioCmd cmd;
    cmd.type = AudioCmdType::AllOff;
    cmd.key = 0;
    cmd.velocity = 0;
    xQueueSend(s_cmdQueue, &cmd, 0);
}

void AudioEngine::setVolume(uint8_t pct) {
    s_volumePct.store(clampv<uint8_t>(pct, VOL_MIN, VOL_MAX));
}

uint8_t AudioEngine::activeVoices() const {
    return s_activeVoices.load();
}

bool AudioEngine::isRunning() const {
    return s_running.load();
}

uint32_t AudioEngine::renderBusyMicros() const {
    return s_renderBusyUs.load(std::memory_order_relaxed);
}

void AudioEngine::taskEntry(void* arg) {
    AudioEngine* self = static_cast<AudioEngine*>(arg);
    self->taskLoop();
}

void AudioEngine::taskLoop() {
    AudioCmd cmd;
    for (;;) {
        while (xQueueReceive(s_cmdQueue, &cmd, 0) == pdTRUE) {
            handleCommand(cmd);
        }

        uint32_t renderStartUs = (uint32_t)esp_timer_get_time();
        renderBlock(s_audioBuf);
        s_renderBusyUs.fetch_add((uint32_t)esp_timer_get_time() - renderStartUs,
                                 std::memory_order_relaxed);

        size_t bytesWritten = 0;
        esp_err_t err = i2s_write(I2S_NUM_0, s_audioBuf, sizeof(s_audioBuf),
                                  &bytesWritten, pdMS_TO_TICKS(100));
        if (err != ESP_OK) vTaskDelay(pdMS_TO_TICKS(5));

        if (!s_running.load()) {
            s_running.store(true);
        }
    }
}

void AudioEngine::handleCommand(const AudioCmd& cmd) {
    switch (cmd.type) {
    case AudioCmdType::NoteOn: {
        if (cmd.key < NUM_PIANO_KEYS) {
            int idx = allocateVoice(cmd.key);
            startVoice(s_voices[idx], cmd.key, cmd.velocity);
        }
        break;
    }
    case AudioCmdType::NoteOff: {
        for (int i = 0; i < MAX_POLYPHONY; ++i) {
            if (s_voices[i].active && !s_voices[i].released && s_voices[i].key == cmd.key) {
                s_voices[i].released = true;
            }
        }
        break;
    }
    case AudioCmdType::AllOff: {
        for (int i = 0; i < MAX_POLYPHONY; ++i) {
            if (s_voices[i].active) {
                s_voices[i].released = true;
            }
        }
        break;
    }
    }
}

void IRAM_ATTR AudioEngine::renderBlock(int16_t* out) {
    memset(s_mixL, 0, sizeof(s_mixL));
    memset(s_mixR, 0, sizeof(s_mixR));

    uint8_t activeCount = 0;

    for (int vi = 0; vi < MAX_POLYPHONY; ++vi) {
        Voice& v = s_voices[vi];
        if (!v.active) {
            continue;
        }

        for (uint16_t i = 0; i < AUDIO_BLOCK_FRAMES; ++i) {
            float mellowVal = lookupTable(s_wtMellow, v.ph1);
            float brightVal = lookupTable(s_wtBright, v.ph1);
            float osc1 = mellowVal + v.bright * (brightVal - mellowVal);
            float osc2 = lookupTable(s_wtBright, v.ph2);
            float osc = (osc1 + 0.35f * osc2) * (1.0f / 1.35f);

            float env = (v.e1 + v.e2) * v.rel;
            v.e1 *= v.k1;
            v.e2 *= v.k2;
            if (v.released) {
                v.rel *= v.kRel;
            }
            if (v.attackPos < 1.0f) {
                env = v.attackFrom + (env - v.attackFrom) * v.attackPos;
                v.attackPos += v.attackInc;
            }
            v.bright *= v.kBright;

            // Tiếng gõ búa nhẹ đầu nốt
            s_noiseSeed = s_noiseSeed * 1664525UL + 1013904223UL;
            float n = (float)(int32_t)s_noiseSeed * (1.0f / 2147483648.0f);
            v.lp += 0.15f * (n - v.lp);
            float thump = v.lp * v.noiseEnv;
            v.noiseEnv *= v.kNoise;

            float s = (osc * env + thump) * v.gain;
            s_mixL[i] += s * v.gainL;
            s_mixR[i] += s * v.gainR;

            v.ph1 += v.inc1;
            v.ph2 += v.inc2;
            v.level = env;

            if (v.attackPos >= 1.0f &&
                ((v.released && env < 3e-4f) || ((v.e1 + v.e2) < 3e-4f))) {
                v.active = false;
                break;
            }
        }

        if (v.active) {
            activeCount++;
        }
    }

    s_activeVoices.store(activeCount);

    float volNorm = (float)s_volumePct.load() / 100.0f;
    float targetGain = volNorm * volNorm;

    for (uint16_t i = 0; i < AUDIO_BLOCK_FRAMES; ++i) {
        s_masterGain += (targetGain - s_masterGain) * 0.001f;

        float l = s_mixL[i] * s_masterGain;
        float r = s_mixR[i] * s_masterGain;

        // Peak Limiter
        float absL = fabsf(l);
        float absR = fabsf(r);
        float peak = (absL > absR) ? absL : absR;
        float coeff = (peak > s_limEnv) ? 0.02f : 0.0002f;
        s_limEnv += (peak - s_limEnv) * coeff;
        float gr = (s_limEnv > 0.8f) ? (0.8f / s_limEnv) : 1.0f;

        l *= gr;
        r *= gr;

        float outL = clampv<float>(softClip(l), -1.0f, 1.0f) * 0.95f * 32767.0f;
        float outR = clampv<float>(softClip(r), -1.0f, 1.0f) * 0.95f * 32767.0f;

        out[i * 2] = (int16_t)outL;
        out[i * 2 + 1] = (int16_t)outR;
    }
}
