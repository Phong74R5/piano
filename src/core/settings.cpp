#include "core/settings.h"
#include "core/config.h"
#include "core/songs.h"

#include <Preferences.h>
#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>

namespace Settings {

static const char* NVS_NAMESPACE = "piano";
static const uint8_t NVS_SCHEMA_VER = 1;

static Preferences s_prefs;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static std::atomic<uint8_t> s_volume(VOL_DEFAULT);
static std::atomic<uint8_t> s_ledBrightness(LED_BRI_DEFAULT);
static std::atomic<uint8_t> s_lcdBrightness(LCD_BRI_DEFAULT);
static std::atomic<uint16_t> s_tempo(TEMPO_DEFAULT);
static std::atomic<uint8_t> s_mode(0);
static std::atomic<uint8_t> s_song(0);

static bool s_dirty = false;
static uint32_t s_lastChangeMs = 0;

static uint8_t clampSong(uint8_t s) {
    if (SONG_COUNT == 0) {
        return 0;
    }
    return clampv<uint8_t>(s, 0, (uint8_t)(SONG_COUNT - 1));
}

void begin() {
    if (!s_prefs.begin(NVS_NAMESPACE, false)) {
        Serial.println("[Settings] Failed to open NVS namespace 'piano'");
        return;
    }

    uint8_t ver = s_prefs.getUChar("ver", 0);
    if (ver != NVS_SCHEMA_VER) {
        s_volume.store(VOL_DEFAULT);
        s_ledBrightness.store(LED_BRI_DEFAULT);
        s_lcdBrightness.store(LCD_BRI_DEFAULT);
        s_tempo.store(TEMPO_DEFAULT);
        s_mode.store(0);
        s_song.store(0);

        saveNow();
        s_prefs.putUChar("ver", NVS_SCHEMA_VER);
        Serial.println("[Settings] Initialized default values in NVS");
    } else {
        uint8_t vol = clampv<uint8_t>(s_prefs.getUChar("vol", VOL_DEFAULT), VOL_MIN, VOL_MAX);
        uint8_t ledb = clampv<uint8_t>(s_prefs.getUChar("ledb", LED_BRI_DEFAULT), LED_BRI_MIN, LED_BRI_MAX);
        uint8_t lcdb = clampv<uint8_t>(s_prefs.getUChar("lcdb", LCD_BRI_DEFAULT), LCD_BRI_MIN, LCD_BRI_MAX);
        uint16_t bpm = clampv<uint16_t>(s_prefs.getUShort("bpm", TEMPO_DEFAULT), TEMPO_MIN, TEMPO_MAX);
        uint8_t md = clampv<uint8_t>(s_prefs.getUChar("mode", 0), 0, 2);
        uint8_t sg = clampSong(s_prefs.getUChar("song", 0));

        s_volume.store(vol);
        s_ledBrightness.store(ledb);
        s_lcdBrightness.store(lcdb);
        s_tempo.store(bpm);
        s_mode.store(md);
        s_song.store(sg);
    }

    portENTER_CRITICAL(&s_mux);
    s_dirty = false;
    s_lastChangeMs = millis();
    portEXIT_CRITICAL(&s_mux);
}

uint8_t volume() {
    return s_volume.load();
}

void setVolume(uint8_t v) {
    s_volume.store(clampv<uint8_t>(v, VOL_MIN, VOL_MAX));
}

uint8_t ledBrightness() {
    return s_ledBrightness.load();
}

void setLedBrightness(uint8_t v) {
    s_ledBrightness.store(clampv<uint8_t>(v, LED_BRI_MIN, LED_BRI_MAX));
}

uint8_t lcdBrightness() {
    return s_lcdBrightness.load();
}

void setLcdBrightness(uint8_t v) {
    s_lcdBrightness.store(clampv<uint8_t>(v, LCD_BRI_MIN, LCD_BRI_MAX));
}

uint16_t tempo() {
    return s_tempo.load();
}

void setTempo(uint16_t bpm) {
    s_tempo.store(clampv<uint16_t>(bpm, TEMPO_MIN, TEMPO_MAX));
}

uint8_t mode() {
    return s_mode.load();
}

void setMode(uint8_t m) {
    s_mode.store(clampv<uint8_t>(m, 0, 2));
}

uint8_t song() {
    return s_song.load();
}

void setSong(uint8_t s) {
    s_song.store(clampSong(s));
}

void requestSave() {
    uint32_t now = millis();
    portENTER_CRITICAL(&s_mux);
    s_dirty = true;
    s_lastChangeMs = now;
    portEXIT_CRITICAL(&s_mux);
}

void service(uint32_t nowMs, bool audioIdle) {
    bool shouldSave = false;

    portENTER_CRITICAL(&s_mux);
    if (s_dirty) {
        int32_t elapsed = (int32_t)(nowMs - s_lastChangeMs);
        if (elapsed >= (int32_t)SETTINGS_SAVE_DELAY_MS &&
            (audioIdle || elapsed >= (int32_t)SETTINGS_SAVE_FORCE_MS)) {
            s_dirty = false;
            shouldSave = true;
        }
    }
    portEXIT_CRITICAL(&s_mux);

    // Ghi Flash làm cả 2 core tạm dừng chạy code từ Flash trong vài ms,
    // nên chỉ ghi sau khi hoãn >= 3s và ưu tiên lúc Audio Engine đang rảnh.
    if (shouldSave) {
        saveNow();
    }
}

void saveNow() {
    s_prefs.putUChar("ver", NVS_SCHEMA_VER);
    s_prefs.putUChar("vol", s_volume.load());
    s_prefs.putUChar("ledb", s_ledBrightness.load());
    s_prefs.putUChar("lcdb", s_lcdBrightness.load());
    s_prefs.putUShort("bpm", s_tempo.load());
    s_prefs.putUChar("mode", s_mode.load());
    s_prefs.putUChar("song", s_song.load());
}

void factoryReset() {
    s_volume.store(VOL_DEFAULT);
    s_ledBrightness.store(LED_BRI_DEFAULT);
    s_lcdBrightness.store(LCD_BRI_DEFAULT);
    s_tempo.store(TEMPO_DEFAULT);
    s_mode.store(0);
    s_song.store(0);

    portENTER_CRITICAL(&s_mux);
    s_dirty = false;
    s_lastChangeMs = millis();
    portEXIT_CRITICAL(&s_mux);

    saveNow();
}

} // namespace Settings
