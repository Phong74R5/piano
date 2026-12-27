/**
 * @file settings.cpp
 * @brief Triển khai lưu trữ cấu hình NVS với bản sao RAM nguyên tử và cơ chế ghi trễ bảo vệ Flash.
 *
 * Phần cứng / Lưu trữ:
 * - Phân vùng NVS trên SPI Flash nội bộ ESP32-S3, truy cập thông qua lớp Preferences
 *   của Arduino-ESP32 dưới namespace "piano".
 *
 * Cơ chế bảo vệ Flash (Wear Leveling) & Chống giật âm thanh:
 * - Mỗi lần ghi SPI Flash trên ESP32-S3 sẽ vô hiệu hóa Flash cache trên cả hai core trong
 *   vài mili-giây, dễ gây ngắt quãng âm thanh nếu Audio Engine đang phát.
 * - Vì vậy, các setter chỉ ghi vào std::atomic trên RAM; thao tác ghi Flash thật được gom
 *   lại bởi service() sau ít nhất SETTINGS_SAVE_DELAY_MS (3 giây) không có thay đổi mới,
 *   ưu tiên thời điểm audioIdle == true (hoặc ép ghi sau SETTINGS_SAVE_FORCE_MS = 30 giây).
 *
 * Mô hình đồng bộ (Thread-safety):
 * - 10 biến cấu hình là std::atomic -> đọc/ghi lock-free an toàn từ mọi task trên Core 0/1.
 * - Trạng thái hoãn ghi (s_dirty, s_lastChangeMs) được bảo vệ bằng spinlock s_mux
 *   (portENTER_CRITICAL / portEXIT_CRITICAL) vì requestSave() có thể gọi từ nhiều task.
 * - Đối tượng s_prefs chỉ được truy cập từ setup() hoặc UiTask (Core 1), và tuyệt đối
 *   không bao giờ gọi thao tác Flash khi đang giữ critical section.
 */

#include "core/settings.h"
#include "core/app_log.h"
#include "core/config.h"
#include "core/songs.h"

#include <Preferences.h>
#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>

namespace Settings {

// ============================================================================
// HẰNG SỐ NVS & TRẠNG THÁI NỘI BỘ
// ============================================================================

static const char* const TAG = "Settings";
static const char* NVS_NAMESPACE = "piano"; // Tên không gian khóa NVS dành riêng cho cấu hình đàn
static const uint8_t NVS_SCHEMA_VER = 1;    // Phiên bản lược đồ NVS; tăng giá trị này khi thay đổi cấu trúc khóa

static Preferences s_prefs;                            // Handle NVS (chỉ dùng trong setup() và UiTask)
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED; // Spinlock bảo vệ s_dirty và s_lastChangeMs

// Bộ đệm RAM nguyên tử cho từng tham số — đảm bảo đọc/ghi tức thì và lock-free trên Dual-Core
static std::atomic<uint8_t> s_volume(VOL_DEFAULT);          // Âm lượng tổng (%)
static std::atomic<uint8_t> s_ledBrightness(LED_BRI_DEFAULT); // Độ sáng dải LED phím (%)
static std::atomic<uint8_t> s_lcdBrightness(LCD_BRI_DEFAULT); // Độ sáng đèn nền LCD (%)
static std::atomic<uint16_t> s_tempo(TEMPO_DEFAULT);        // Tốc độ nhịp Tempo (BPM)
static std::atomic<uint8_t> s_mode(0);                      // Chế độ chơi (0=FreePlay, 1=Practice, 2=Demo)
static std::atomic<uint8_t> s_song(0);                      // Chỉ số bài hát mẫu (0..SONG_COUNT-1)
static std::atomic<uint8_t> s_instrument(INSTRUMENT_DEFAULT); // Chỉ số bộ tiếng nhạc cụ (0..INSTRUMENT_COUNT-1)
static std::atomic<uint8_t> s_uiTheme(0);                   // Chủ đề giao diện: 0 = Tối (Dark), 1 = Sáng (Light)
static std::atomic<int8_t> s_octaveShift(OCTAVE_DEFAULT);   // Độ dịch quãng tám (-2..+2)
static std::atomic<uint8_t> s_reverbLevel(REVERB_DEFAULT);  // Mức độ vang Stereo Hall Reverb (%)

// Trạng thái cơ chế ghi trễ (được bảo vệ bởi s_mux)
static bool s_dirty = false;        // true khi RAM có thay đổi chưa được đồng bộ xuống NVS
static uint32_t s_lastChangeMs = 0; // Mốc millis() của lần requestSave() gần nhất

// ============================================================================
// HÀM PHỤ TRỢ NỘI BỘ
// ============================================================================

/**
 * @brief Giới hạn chỉ số bài hát trong phạm vi hợp lệ [0, SONG_COUNT - 1].
 *
 * Xử lý an toàn trường hợp biên SONG_COUNT == 0 để tránh tràn dưới unsigned (0 - 1).
 */
static uint8_t clampSong(uint8_t s) {
    if (SONG_COUNT == 0) {
        return 0;
    }
    return clampv<uint8_t>(s, 0, (uint8_t)(SONG_COUNT - 1));
}

// ============================================================================
// KHỞI TẠO & NẠP CẤU HÌNH TỪ NVS
// ============================================================================

/**
 * @brief Mở namespace NVS và khôi phục cấu hình vào RAM (hoặc ghi mặc định lần đầu).
 *
 * Chỉ gọi trong setup() trước khi khởi chạy các FreeRTOS task. Mọi giá trị đọc từ Flash
 * đều được kẹp (clampv) theo giới hạn của config.h để đề phòng dữ liệu NVS bị sai lệch.
 */
void begin() {
    // Tham số readOnly = false để cho phép vừa đọc vừa ghi trên namespace "piano"
    if (!s_prefs.begin(NVS_NAMESPACE, false)) {
        ESP_LOGE(TAG, "Failed to open NVS namespace 'piano'");
        return;
    }

    uint8_t ver = s_prefs.getUChar("ver", 0);
    if (ver != NVS_SCHEMA_VER) {
        // Lần khởi động đầu tiên hoặc lược đồ NVS thay đổi: nạp bộ mặc định và khởi tạo Flash
        s_volume.store(VOL_DEFAULT);
        s_ledBrightness.store(LED_BRI_DEFAULT);
        s_lcdBrightness.store(LCD_BRI_DEFAULT);
        s_tempo.store(TEMPO_DEFAULT);
        s_mode.store(0);
        s_song.store(0);
        s_instrument.store(INSTRUMENT_DEFAULT);
        s_uiTheme.store(0);
        s_octaveShift.store(OCTAVE_DEFAULT);
        s_reverbLevel.store(REVERB_DEFAULT);

        saveNow();
        s_prefs.putUChar("ver", NVS_SCHEMA_VER);
        ESP_LOGI(TAG, "Initialized default values in NVS");
    } else {
        // Lược đồ hợp lệ: đọc từng khóa (kèm giá trị dự phòng) và kẹp vào dải an toàn
        uint8_t vol = clampv<uint8_t>(s_prefs.getUChar("vol", VOL_DEFAULT), VOL_MIN, VOL_MAX);
        uint8_t ledb = clampv<uint8_t>(s_prefs.getUChar("ledb", LED_BRI_DEFAULT), LED_BRI_MIN, LED_BRI_MAX);
        uint8_t lcdb = clampv<uint8_t>(s_prefs.getUChar("lcdb", LCD_BRI_DEFAULT), LCD_BRI_MIN, LCD_BRI_MAX);
        uint16_t bpm = clampv<uint16_t>(s_prefs.getUShort("bpm", TEMPO_DEFAULT), TEMPO_MIN, TEMPO_MAX);
        uint8_t md = clampv<uint8_t>(s_prefs.getUChar("mode", 0), 0, 2);
        uint8_t sg = clampSong(s_prefs.getUChar("song", 0));
        uint8_t inst = clampv<uint8_t>(s_prefs.getUChar("inst", INSTRUMENT_DEFAULT), 0, (uint8_t)(INSTRUMENT_COUNT - 1));
        uint8_t theme = clampv<uint8_t>(s_prefs.getUChar("theme", 0), 0, 1);
        int8_t oct = clampv<int8_t>(s_prefs.getChar("oct", OCTAVE_DEFAULT), OCTAVE_MIN, OCTAVE_MAX);
        uint8_t rev = clampv<uint8_t>(s_prefs.getUChar("rev", REVERB_DEFAULT), REVERB_MIN, REVERB_MAX);

        s_volume.store(vol);
        s_ledBrightness.store(ledb);
        s_lcdBrightness.store(lcdb);
        s_tempo.store(bpm);
        s_mode.store(md);
        s_song.store(sg);
        s_instrument.store(inst);
        s_uiTheme.store(theme);
        s_octaveShift.store(oct);
        s_reverbLevel.store(rev);
    }

    // Đặt lại cờ dirty sau khi nạp xong cấu hình từ NVS
    portENTER_CRITICAL(&s_mux);
    s_dirty = false;
    s_lastChangeMs = millis();
    portEXIT_CRITICAL(&s_mux);
}

// ============================================================================
// GETTER / SETTER TRONG RAM (LOCK-FREE, THREAD-SAFE)
// ============================================================================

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

uint8_t instrument() {
    return s_instrument.load();
}

void setInstrument(uint8_t inst) {
    s_instrument.store(clampv<uint8_t>(inst, 0, (uint8_t)(INSTRUMENT_COUNT - 1)));
}

uint8_t uiTheme() {
    return s_uiTheme.load();
}

void setUiTheme(uint8_t theme) {
    s_uiTheme.store(clampv<uint8_t>(theme, 0, 1));
}

int8_t octaveShift() {
    return s_octaveShift.load();
}

void setOctaveShift(int8_t oct) {
    s_octaveShift.store(clampv<int8_t>(oct, OCTAVE_MIN, OCTAVE_MAX));
}

uint8_t reverbLevel() {
    return s_reverbLevel.load();
}

void setReverbLevel(uint8_t pct) {
    s_reverbLevel.store(clampv<uint8_t>(pct, REVERB_MIN, REVERB_MAX));
}

// ============================================================================
// CƠ CHẾ GHI TRỄ NVS (FLASH WEAR LEVELING & AUDIO-IDLE GATING)
// ============================================================================

/**
 * @brief Đánh dấu RAM đã thay đổi và làm mới cửa sổ debounce ghi Flash.
 *
 * Bảo vệ bằng spinlock s_mux nên an toàn gọi từ bất kỳ task nào (UI, CLI, MQTT).
 */
void requestSave() {
    uint32_t now = millis();
    portENTER_CRITICAL(&s_mux);
    s_dirty = true;
    s_lastChangeMs = now;
    portEXIT_CRITICAL(&s_mux);
}

/**
 * @brief Kiểm tra ngưỡng hoãn ghi và thực hiện đồng bộ NVS khi điều kiện thỏa mãn.
 *
 * Quy tắc kích hoạt ghi Flash (giảm hao mòn và tránh khựng tiếng):
 * 1. Đã qua ít nhất SETTINGS_SAVE_DELAY_MS (3 giây) kể từ lần thay đổi cuối cùng
 *    (gom toàn bộ chuỗi nhấn nút liên tiếp thành 1 lượt ghi).
 * 2. Audio Engine đang rảnh (audioIdle == true), HOẶC đã chờ quá ngưỡng ép ghi
 *    SETTINGS_SAVE_FORCE_MS (30 giây) khi người dùng chơi đàn liên tục không nghỉ.
 *
 * Lưu ý RTOS: cờ s_dirty được xóa bên trong critical section, còn lời gọi saveNow()
 * thực thi ngoài spinlock để tránh giữ khóa khi SPI Flash tạm dừng cache.
 *
 * @param nowMs     Thời điểm hiện tại (millis()).
 * @param audioIdle true nếu không có giọng âm thanh nào đang ngân.
 */
void service(uint32_t nowMs, bool audioIdle) {
    bool shouldSave = false;

    portENTER_CRITICAL(&s_mux);
    if (s_dirty) {
        // Phép trừ ép kiểu sang int32_t xử lý an toàn trường hợp tràn bộ đếm millis() 32-bit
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

/**
 * @brief Ghi trực tiếp toàn bộ bản sao RAM hiện tại xuống các khóa NVS.
 *
 * NVS tầng dưới của ESP-IDF tự so sánh với giá trị cũ và bỏ qua ghi vật lý
 * đối với các khóa không đổi, hạn chế hao mòn ô nhớ Flash.
 * Chỉ được gọi từ setup() hoặc UiTask (Core 1).
 */
void saveNow() {
    s_prefs.putUChar("ver", NVS_SCHEMA_VER);
    s_prefs.putUChar("vol", s_volume.load());
    s_prefs.putUChar("ledb", s_ledBrightness.load());
    s_prefs.putUChar("lcdb", s_lcdBrightness.load());
    s_prefs.putUShort("bpm", s_tempo.load());
    s_prefs.putUChar("mode", s_mode.load());
    s_prefs.putUChar("song", s_song.load());
    s_prefs.putUChar("inst", s_instrument.load());
    s_prefs.putUChar("theme", s_uiTheme.load());
    s_prefs.putChar("oct", s_octaveShift.load());
    s_prefs.putUChar("rev", s_reverbLevel.load());
}

/**
 * @brief Khôi phục toàn bộ thông số về giá trị gốc và ghi ngay xuống Flash NVS.
 *
 * Xóa sạch cờ s_dirty trước khi gọi saveNow() để tránh service() ghi lặp lại lần nữa.
 * Chỉ được gọi từ setup() hoặc UiTask (Core 1).
 */
void factoryReset() {
    s_volume.store(VOL_DEFAULT);
    s_ledBrightness.store(LED_BRI_DEFAULT);
    s_lcdBrightness.store(LCD_BRI_DEFAULT);
    s_tempo.store(TEMPO_DEFAULT);
    s_mode.store(0);
    s_song.store(0);
    s_instrument.store(INSTRUMENT_DEFAULT);
    s_uiTheme.store(0);
    s_octaveShift.store(OCTAVE_DEFAULT);
    s_reverbLevel.store(REVERB_DEFAULT);

    portENTER_CRITICAL(&s_mux);
    s_dirty = false;
    s_lastChangeMs = millis();
    portEXIT_CRITICAL(&s_mux);

    saveNow();
}

} // namespace Settings
