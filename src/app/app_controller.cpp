/**
 * @file app_controller.cpp
 * @brief Triển khai máy trạng thái ứng dụng AppController cho Đàn Piano Số ESP32-S3.
 *
 * Chức năng cốt lõi:
 * - Điều phối 3 chế độ chơi: FreePlay (chơi tự do kèm dịch quãng tám), Practice (tập đàn
 *   theo LED mục tiêu, thống kê đúng/sai) và Demo (bộ phát bước nhịp theo BPM, gate 85%).
 * - Quản lý bản đồ nốt MIDI đầy đủ 128 nốt (bitmask 128-bit tách thành cặp uint64_t Lo/Hi)
 *   kết hợp giữa bàn phím vật lý 37 phím và MIDI ngoài (USB-MIDI / BLE-MIDI).
 * - Theo dõi ánh xạ ngược MIDI -> LED có bộ đếm tham chiếu (reference counting) và lưu
 *   mã nốt đã gửi trên mỗi phím vật lý để chống kẹt nốt (stuck note) khi đổi octaveShift.
 * - Duy trì bộ chốt bám sự kiện đánh nốt (sticky hit latch) bảo đảm UI 30 FPS không bao
 *   giờ bỏ sót các nốt nhấn nhanh.
 *
 * Ngữ cảnh FreeRTOS & Đảm bảo đồng bộ (Thread-safety):
 * - Toàn bộ trạng thái làm việc (s_workSnap, các bitmask/bảng ánh xạ/con trỏ bài hát) chỉ
 *   được chỉnh sửa bởi một luồng duy nhất là InputTask (Core 1) và trong setup().
 * - Các task khác gửi lệnh không chặn qua FreeRTOS queue s_cmdQueue (postCommand()).
 * - Spinlock s_mux chỉ bảo vệ hai đoạn mã cực ngắn không gọi ngoại vi:
 *   (1) sao chép nguyên khối s_workSnap <-> s_sharedSnap và
 *   (2) thao tác đọc/ghi/xóa nguyên tử các biến chốt hit s_hitLatch*.
 */

#include "app/app_controller.h"
#include "audio/audio_engine.h"
#include "core/app_log.h"
#include "core/config.h"
#include "drivers/led_controller.h"
#include "drivers/power_manager.h"
#include "core/settings.h"
#include "core/songs.h"
#include "usb/usb_manager.h"

#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <freertos/queue.h>

AppController App;

namespace {

// ============================================================================
// TRẠNG THÁI NỘI BỘ (CHỈ INPUT TASK GHI; ĐỒNG BỘ SNAPSHOT/LATCH QUA s_mux)
// ============================================================================

static const char* const TAG = "App";
static QueueHandle_t s_cmdQueue = NULL;                  // Hàng đợi lệnh liên task (độ sâu APP_CMD_QUEUE_LEN)
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED; // Spinlock bảo vệ s_sharedSnap và bộ chốt hit s_hitLatch*

static AppSnapshot s_workSnap;   // Bản làm việc cục bộ của InputTask (chưa chia sẻ trực tiếp)
static AppSnapshot s_sharedSnap; // Bản chụp ổn định đã publish cho UiTask / các task khác đọc

// Theo dõi trạng thái giữ phím và nốt MIDI
static uint64_t s_phyHeldMask = 0;  // Bitmask 37 phím vật lý đang nhấn giữ (bit 0..36)
static uint64_t s_midiHeldMask = 0; // Bitmask 37 phím hiển thị đang sáng do nguồn MIDI ngoài giữ
static uint64_t s_midiNoteLo = 0;   // Bitmask 64 nốt MIDI thấp (0..63) đang giữ từ nguồn MIDI ngoài
static uint64_t s_midiNoteHi = 0;   // Bitmask 64 nốt MIDI cao (64..127) đang giữ từ nguồn MIDI ngoài

// Bộ chốt bám (sticky hit latch): tích lũy OR mọi sự kiện Note-On cho đến khi UI gọi consumeHits()
static uint64_t s_hitLatchKeyMask = 0; // Bitmask 37 phím hiển thị vừa được đánh
static uint64_t s_hitLatchMidiLo = 0;  // Bitmask 64 nốt MIDI thấp (0..63) vừa được đánh
static uint64_t s_hitLatchMidiHi = 0;  // Bitmask 64 nốt MIDI cao (64..127) vừa được đánh

static uint32_t s_cmdDropLastLogMs = 0; // Mốc thời gian log cảnh báo tràn hàng đợi (giới hạn 1 lần/giây)

// Ánh xạ ngược nốt MIDI -> phím LED + bộ đếm tham chiếu chống tắt nhầm LED khi nhiều nốt chồng lên cùng phím
static uint8_t s_midiNoteToKey[128] = {};          // Với mỗi nốt MIDI 0..127: phím LED đang gắn (0..36) hoặc 0xFF
static uint8_t s_midiKeyRefCnt[NUM_PIANO_KEYS] = {}; // Số nốt MIDI ngoài đang cùng giữ sáng mỗi phím LED

// Theo dõi riêng cho Practice và chống kẹt nốt khi đổi dịch quãng tám
static uint64_t s_practiceSoundingMask = 0;       // Bitmask phím thực sự đã phát tiếng trong Practice (bấm sai không bật bit này)
static uint8_t s_sentMidiNote[NUM_PIANO_KEYS] = {}; // Mã nốt MIDI đã phát lúc nhấn phím k (để nhả đúng nốt đó dù đổi octaveShift)
static uint16_t s_practiceCursor = 0;             // Con trỏ chỉ số hiện tại trong mảng SONGS[song].notes ở chế độ Practice

// ============================================================================
// HÀM PHỤ TRỢ BITMASK MIDI 128-BIT, ÁNH XẠ PHÍM & BỘ CHỐT HIT LATCH
// ============================================================================

/**
 * @brief Bật bit tương ứng với mã nốt MIDI (0..127) trên bitmask 128-bit tách đôi (lo/hi).
 *
 * Nốt 0..63 nằm ở thanh ghi lo (bit note), nốt 64..127 nằm ở thanh ghi hi (bit note - 64).
 */
static inline void setMidiBit(uint64_t& lo, uint64_t& hi, uint8_t note) {
    if (note < 64U) lo |= (1ULL << note);
    else if (note < 128U) hi |= (1ULL << (note - 64U));
}

/**
 * @brief Xóa bit tương ứng với mã nốt MIDI (0..127) trên bitmask 128-bit tách đôi (lo/hi).
 */
static inline void clearMidiBit(uint64_t& lo, uint64_t& hi, uint8_t note) {
    if (note < 64U) lo &= ~(1ULL << note);
    else if (note < 128U) hi &= ~(1ULL << (note - 64U));
}

/**
 * @brief Trả về màu LED RGB 24-bit chủ đạo tương ứng với nhạc cụ đang chọn ở chế độ FreePlay.
 *
 * Bảng màu tương phản cao giúp người chơi nhận biết ngay bộ tiếng đang dùng trên dải LED phím.
 */
static uint32_t freePlayLedColor() {
    switch ((Instrument)Settings::instrument()) {
    case Instrument::GrandPiano:    return 0x0A84FF; // Xanh dương (#0A84FF)
    case Instrument::ElectricPiano: return 0x32ADE6; // Xanh lơ (#32ADE6)
    case Instrument::PipeOrgan:     return 0xAF52DE; // Tím (#AF52DE)
    case Instrument::NylonGuitar:   return 0xFF9F0A; // Cam (#FF9F0A)
    case Instrument::WarmStrings:   return 0x30D158; // Xanh lá (#30D158)
    case Instrument::MusicBox:      return 0xFFD60A; // Vàng (#FFD60A)
    default:                        return COLOR_FREE;
    }
}

/**
 * @brief Tính mã nốt MIDI đầu ra từ chỉ số phím vật lý sau khi cộng độ dịch quãng tám.
 *
 * Công thức: MIDI_NOTE_BASE (48 = C3) + key + octaveShift * 12, kẹp an toàn trong [12, 108] (C0..C8).
 */
static uint8_t shiftedMidiNote(uint8_t key) {
    int n = (int)MIDI_NOTE_BASE + (int)key + (int)Settings::octaveShift() * 12;
    return (uint8_t)clampv<int>(n, 12, 108);
}

/**
 * @brief Ánh xạ mã nốt MIDI sang chỉ số phím hiển thị (0..36) trên LED và bàn phím ảo LCD.
 *
 * Chỉ ánh xạ khi nốt MIDI rơi ĐÚNG vào cửa sổ 37 phím hiện tại tính theo octaveShift;
 * trả về 0xFF nếu nằm ngoài dải (Audio Engine vẫn phát đủ toàn bộ dải 128 nốt MIDI).
 */
static uint8_t mapMidiNoteToVisualKey(uint8_t midiNote) {
    int base = (int)MIDI_NOTE_BASE + (int)Settings::octaveShift() * 12;
    int top = base + (int)NUM_PIANO_KEYS - 1;
    int note = (int)midiNote;
    if (note < base || note > top) {
        return 0xFFU;
    }
    return (uint8_t)(note - base);
}

/**
 * @brief Chốt (OR) một sự kiện đánh nốt mới vào bộ chốt bám (sticky hit latch).
 *
 * Bảo vệ bằng spinlock s_mux để đồng bộ nguyên tử với hàm consumeHits() gọi từ UiTask.
 */
static void latchNoteHit(uint8_t visualKey, uint8_t midiNote) {
    portENTER_CRITICAL(&s_mux);
    if (visualKey < NUM_PIANO_KEYS) {
        s_hitLatchKeyMask |= (1ULL << visualKey);
    }
    setMidiBit(s_hitLatchMidiLo, s_hitLatchMidiHi, midiNote);
    portEXIT_CRITICAL(&s_mux);
}

/**
 * @brief Xóa sạch toàn bộ bộ chốt bám sự kiện đánh nốt (dùng khi reset chế độ hoặc Panic).
 */
static void clearHitLatch() {
    portENTER_CRITICAL(&s_mux);
    s_hitLatchKeyMask = 0;
    s_hitLatchMidiLo = 0;
    s_hitLatchMidiHi = 0;
    portEXIT_CRITICAL(&s_mux);
}

/**
 * @brief Hợp nhất trạng thái giữ phím vật lý và MIDI ngoài vào các bitmask của s_workSnap.
 *
 * Kết hợp s_midiNoteLo/Hi (nốt từ USB/BLE MIDI) với các nốt đang giữ từ phím vật lý
 * (lấy đúng mã nốt đã lưu trong s_sentMidiNote[k] để phản ánh chính xác octaveShift).
 *
 * @param markHit Nếu true (vừa có sự kiện Note-On), cập nhật thêm lastHitMask/midiLastLo/Hi
 *                và tăng bộ đếm noteSeq để UI nhận diện sự kiện đánh nốt mới.
 */
static void syncMidiSnapshotMasks(bool markHit) {
    uint64_t lo = s_midiNoteLo;
    uint64_t hi = s_midiNoteHi;
    for (uint8_t k = 0; k < NUM_PIANO_KEYS; ++k) {
        if (s_phyHeldMask & (1ULL << k)) {
            uint8_t mn = (s_sentMidiNote[k] > 0) ? s_sentMidiNote[k] : (uint8_t)(MIDI_NOTE_BASE + k);
            setMidiBit(lo, hi, mn);
        }
    }
    s_workSnap.heldMask = s_phyHeldMask | s_midiHeldMask;
    s_workSnap.midiHeldLo = lo;
    s_workSnap.midiHeldHi = hi;
    if (markHit) {
        s_workSnap.lastHitMask = s_workSnap.heldMask;
        s_workSnap.midiLastLo = lo;
        s_workSnap.midiLastHi = hi;
        s_workSnap.noteSeq++;
    }
}

// ============================================================================
// TRẠNG THÁI BỘ PHÁT TỰ ĐỘNG DEMO & HÀM PHỤ TRỢ BÀI HÁT
// ============================================================================

static int8_t s_demoActiveNote = -1; // Chỉ số phím đang phát âm trong Demo (-1 = đang lặng / đã gate-off)
static uint16_t s_demoCursor = 0;    // Con trỏ bước nốt kế tiếp trong mảng SONGS[song].notes
static uint32_t s_demoNextNoteMs = 0; // Mốc thời gian millis() phát bước nốt kế tiếp
static uint32_t s_demoNoteOffMs = 0;  // Mốc thời gian millis() tắt nốt hiện tại (85% trường độ)

/**
 * @brief Đếm tổng số nốt nhạc chơi được (loại bỏ dấu lặng N_REST) trong một bài hát.
 *
 * Dùng làm tổng tiến độ (s_workSnap.total) trong chế độ Practice.
 */
static uint16_t countPlayableNotes(uint8_t songIdx) {
    if (songIdx >= SONG_COUNT) {
        return 0;
    }
    const Song& s = SONGS[songIdx];
    uint16_t cnt = 0;
    for (uint16_t i = 0; i < s.count; ++i) {
        if (s.notes[i].key < NUM_PIANO_KEYS) {
            cnt++;
        }
    }
    return cnt;
}

/**
 * @brief Tìm chỉ số phần tử nốt chơi được đầu tiên kể từ startIdx (bỏ qua mọi N_REST).
 *
 * @return Chỉ số nốt hợp lệ tiếp theo, hoặc s.count nếu đã đến cuối bài hát.
 */
static uint16_t findNextPlayable(uint8_t songIdx, uint16_t startIdx) {
    if (songIdx >= SONG_COUNT) {
        return 0;
    }
    const Song& s = SONGS[songIdx];
    uint16_t idx = startIdx;
    while (idx < s.count && s.notes[idx].key >= NUM_PIANO_KEYS) {
        idx++;
    }
    return idx;
}

/**
 * @brief Cập nhật nốt mục tiêu hiện tại và danh sách 4 nốt xem trước cho chế độ Practice.
 */
static void updatePracticePreview() {
    s_workSnap.nextCount = 0;
    for (uint8_t i = 0; i < 4; ++i) {
        s_workSnap.nextKeys[i] = -1;
    }

    if (s_workSnap.song >= SONG_COUNT) {
        s_workSnap.currentKey = -1;
        return;
    }

    const Song& s = SONGS[s_workSnap.song];
    if (s_practiceCursor >= s.count || s_workSnap.finished) {
        s_workSnap.currentKey = -1;
        return;
    }

    s_workSnap.currentKey = (int8_t)s.notes[s_practiceCursor].key;
    uint16_t idx = findNextPlayable(s_workSnap.song, (uint16_t)(s_practiceCursor + 1));
    while (idx < s.count && s_workSnap.nextCount < 4) {
        s_workSnap.nextKeys[s_workSnap.nextCount++] = (int8_t)s.notes[idx].key;
        idx = findNextPlayable(s_workSnap.song, (uint16_t)(idx + 1));
    }
}

/**
 * @brief Cập nhật danh sách tối đa 4 nốt chơi được kế tiếp tính từ fromCursor cho chế độ Demo.
 */
static void updateDemoPreview(uint16_t fromCursor) {
    s_workSnap.nextCount = 0;
    for (uint8_t i = 0; i < 4; ++i) {
        s_workSnap.nextKeys[i] = -1;
    }

    if (s_workSnap.song >= SONG_COUNT) {
        return;
    }

    const Song& s = SONGS[s_workSnap.song];
    uint16_t idx = findNextPlayable(s_workSnap.song, fromCursor);
    while (idx < s.count && s_workSnap.nextCount < 4) {
        s_workSnap.nextKeys[s_workSnap.nextCount++] = (int8_t)s.notes[idx].key;
        idx = findNextPlayable(s_workSnap.song, (uint16_t)(idx + 1));
    }
}

/**
 * @brief Tăng số phiên bản và xuất bản nguyên khối s_workSnap sang s_sharedSnap.
 *
 * Đoạn critical section chỉ thực hiện phép gán struct trong RAM (vài trăm nano-giây).
 */
static void publishSnapshot() {
    s_workSnap.version++;
    portENTER_CRITICAL(&s_mux);
    s_sharedSnap = s_workSnap;
    portEXIT_CRITICAL(&s_mux);
}

// ============================================================================
// CHUYỂN ĐỔI TRẠNG THÁI CHẾ ĐỘ, XỬ LÝ LỆNH & BỘ PHÁT BƯỚC DEMO
// ============================================================================

/**
 * @brief Đặt lại toàn bộ trạng thái phát, LED, MIDI và tiến độ bài hát cho chế độ hiện hành.
 *
 * @param nowMs         Thời điểm hiện tại (millis()).
 * @param autoStartDemo false (mặc định): chế độ DEMO dừng ở trạng thái "SAN SANG" chờ người dùng
 *                      nhấn nút SEL để tránh tự phát âm thanh khi khởi động hoặc chuyển bài;
 *                      true: tự động chạy ngay (dùng khi nhấn SEL phát lại bài đã kết thúc).
 */
static void resetModeState(uint32_t nowMs, bool autoStartDemo = false) {
    // Tắt sạch mọi nốt đang phát trên loa, USB-MIDI và dải LED phím
    Audio.allNotesOff();
    Usb.sendAllNotesOff();
    Leds.clearAll();

    // Xóa trạng thái MIDI ngoài, bộ chốt hit và bảng ánh xạ ngược
    s_midiHeldMask = 0;
    s_midiNoteLo = 0;
    s_midiNoteHi = 0;
    clearHitLatch();
    memset(s_midiNoteToKey, 0xFF, sizeof(s_midiNoteToKey));
    memset(s_midiKeyRefCnt, 0, sizeof(s_midiKeyRefCnt));
    memset(s_sentMidiNote, 0, sizeof(s_sentMidiNote));

    // Giữ lại bitmask phím vật lý đang bị đè để tránh sai lệch trạng thái khi nhả tay
    s_workSnap.heldMask = s_phyHeldMask;
    s_workSnap.lastHitMask = 0;
    s_workSnap.midiHeldLo = 0;
    s_workSnap.midiHeldHi = 0;
    s_workSnap.midiLastLo = 0;
    s_workSnap.midiLastHi = 0;
    s_practiceSoundingMask = 0;
    s_demoActiveNote = -1;
    s_demoCursor = 0;

    // Đặt lại các trường tiến độ và thống kê bài hát
    s_workSnap.pos = 0;
    s_workSnap.total = 0;
    s_workSnap.currentKey = -1;
    for (uint8_t i = 0; i < 4; ++i) {
        s_workSnap.nextKeys[i] = -1;
    }
    s_workSnap.nextCount = 0;
    s_workSnap.correct = 0;
    s_workSnap.wrong = 0;
    s_workSnap.finished = false;
    s_workSnap.paused = false;
    s_workSnap.started = false;
    s_workSnap.lastWrongKey = -1;
    s_workSnap.lastWrongMs = 0;

    if (s_workSnap.mode == PlayMode::Practice) {
        // Nạp bài tập: bỏ qua dấu lặng đầu bài và bật LED xanh lá tại nốt mục tiêu đầu tiên
        s_workSnap.total = countPlayableNotes(s_workSnap.song);
        s_practiceCursor = findNextPlayable(s_workSnap.song, 0);
        if (s_practiceCursor >= SONGS[s_workSnap.song].count) {
            s_workSnap.finished = true;
            Leds.setTarget(-1, 0);
        } else {
            updatePracticePreview();
            Leds.setTarget(s_workSnap.currentKey, COLOR_TARGET);
        }
    } else if (s_workSnap.mode == PlayMode::Demo) {
        // Chuẩn bị bộ phát Demo với độ trễ khởi động 600 ms
        s_workSnap.total = (s_workSnap.song < SONG_COUNT) ? SONGS[s_workSnap.song].count : 0;
        s_demoNextNoteMs = nowMs + 600UL;
        s_workSnap.paused = !autoStartDemo; // Không tự chạy khi khởi động / đổi chế độ / đổi bài
        updateDemoPreview(0);
    }

    publishSnapshot();
}

/**
 * @brief Thực thi một lệnh đã rút ra từ hàng đợi s_cmdQueue trong ngữ cảnh InputTask.
 *
 * @param cmd   Gói lệnh (UI, CLI, MQTT hoặc MIDI từ USB/BLE).
 * @param nowMs Thời điểm hiện tại (millis()).
 */
static void handleCommand(const AppCmd& cmd, uint32_t nowMs) {
    switch (cmd.type) {
    case AppCmdType::SetMode: {
        uint8_t m = clampv<uint8_t>(cmd.arg, 0, 2);
        s_workSnap.mode = (PlayMode)m;
        resetModeState(nowMs);
        break;
    }
    case AppCmdType::SelectSong: {
        uint8_t sg = (SONG_COUNT > 0) ? clampv<uint8_t>(cmd.arg, 0, (uint8_t)(SONG_COUNT - 1)) : 0;
        s_workSnap.song = sg;
        resetModeState(nowMs);
        break;
    }
    case AppCmdType::Restart: {
        resetModeState(nowMs);
        break;
    }
    case AppCmdType::TogglePause: {
        if (s_workSnap.mode == PlayMode::Demo) {
            if (s_workSnap.finished) {
                resetModeState(nowMs, true); // Phát lại từ đầu ngay theo yêu cầu người dùng
            } else if (!s_workSnap.paused) {
                // Đang phát -> chuyển sang Tạm dừng và ngắt nốt đang kêu
                s_workSnap.paused = true;
                if (s_demoActiveNote >= 0) {
                    Audio.noteOff((uint8_t)s_demoActiveNote);
                    Usb.sendNoteOff((uint8_t)(MIDI_NOTE_BASE + s_demoActiveNote));
                    Leds.keyReleased((uint8_t)s_demoActiveNote, 200);
                    s_demoActiveNote = -1;
                }
                publishSnapshot();
            } else {
                // Đang sẵn sàng / tạm dừng -> tiếp tục phát
                s_workSnap.paused = false;
                if (s_workSnap.started && s_demoCursor > 0) {
                    // Lùi con trỏ lại 1 bước để phát lại trọn vẹn nốt vừa bị cắt ngang lúc tạm dừng
                    s_demoCursor--;
                    s_workSnap.pos = s_demoCursor;
                }
                // Nếu mới bắt đầu lần đầu thì chờ nhẹ 300 ms; nếu tiếp tục sau pause thì phát ngay
                s_demoNextNoteMs = s_workSnap.started ? nowMs : (nowMs + 300UL);
                publishSnapshot();
            }
        }
        break;
    }
    case AppCmdType::Panic: {
        // Cắt khẩn cấp mọi giọng âm thanh và nốt MIDI bị kẹt nhưng vẫn giữ nguyên tiến độ bài
        Audio.allNotesOff();
        Usb.sendAllNotesOff();
        s_midiHeldMask = 0;
        s_midiNoteLo = 0;
        s_midiNoteHi = 0;
        clearHitLatch();
        memset(s_midiNoteToKey, 0xFF, sizeof(s_midiNoteToKey));
        memset(s_midiKeyRefCnt, 0, sizeof(s_midiKeyRefCnt));
        memset(s_sentMidiNote, 0, sizeof(s_sentMidiNote));
        s_workSnap.heldMask = s_phyHeldMask;
        s_workSnap.lastHitMask = 0;
        s_workSnap.midiHeldLo = 0;
        s_workSnap.midiHeldHi = 0;
        s_workSnap.midiLastLo = 0;
        s_workSnap.midiLastHi = 0;
        s_practiceSoundingMask = 0;
        s_demoActiveNote = -1;
        Leds.clearAll();
        // Khôi phục lại đèn LED mục tiêu nếu đang dở bài trong chế độ Practice
        if (s_workSnap.mode == PlayMode::Practice && !s_workSnap.finished) {
            Leds.setTarget(s_workSnap.currentKey, COLOR_TARGET);
        }
        publishSnapshot();
        break;
    }
    case AppCmdType::MidiNoteOn: {
        if (cmd.arg < 128U) {
            uint8_t mn = cmd.arg;
            uint8_t vel = (cmd.vel > 0) ? cmd.vel : KEY_VELOCITY;
            uint8_t ledKey = mapMidiNoteToVisualKey(mn);
            // Nếu nốt MIDI này từng gắn vào phím LED khác (do đổi octaveShift khi đang giữ nốt),
            // giải phóng ref-count trên phím LED cũ trước để tránh kẹt sáng LED cũ
            if (s_midiNoteToKey[mn] < NUM_PIANO_KEYS && s_midiNoteToKey[mn] != ledKey) {
                uint8_t oldKey = s_midiNoteToKey[mn];
                if (s_midiKeyRefCnt[oldKey] > 0 && --s_midiKeyRefCnt[oldKey] == 0) {
                    Leds.keyReleased(oldKey, 350);
                    s_midiHeldMask &= ~(1ULL << oldKey);
                }
                s_midiNoteToKey[mn] = 0xFFU;
            }
            // Chỉ bật LED và tăng ref-count khi nốt MIDI rơi đúng vào dải 37 phím hiện tại
            if (ledKey < NUM_PIANO_KEYS) {
                if (s_midiNoteToKey[mn] == 0xFFU) {
                    s_midiNoteToKey[mn] = ledKey;
                    s_midiKeyRefCnt[ledKey]++;
                }
                Leds.keyHeld(ledKey, freePlayLedColor());
                s_midiHeldMask |= (1ULL << ledKey);
            }
            // Phát âm thanh đầy đủ 128 nốt MIDI, cập nhật bitmask 128-bit và chốt hit latch
            Audio.noteOnMidi(mn, vel);
            setMidiBit(s_midiNoteLo, s_midiNoteHi, mn);
            latchNoteHit(ledKey, mn);
            syncMidiSnapshotMasks(true);
            publishSnapshot();
        }
        break;
    }
    case AppCmdType::MidiNoteOff: {
        if (cmd.arg < 128U) {
            uint8_t mn = cmd.arg;
            Audio.noteOffMidi(mn);
            // Tra ngược phím LED đã lưu lúc Note-On để tắt đúng phím kể cả khi octaveShift đã đổi
            uint8_t ledKey = s_midiNoteToKey[mn];
            s_midiNoteToKey[mn] = 0xFFU;
            if (ledKey < NUM_PIANO_KEYS && s_midiKeyRefCnt[ledKey] > 0) {
                if (--s_midiKeyRefCnt[ledKey] == 0) {
                    Leds.keyReleased(ledKey, 350);
                    s_midiHeldMask &= ~(1ULL << ledKey);
                }
            }
            clearMidiBit(s_midiNoteLo, s_midiNoteHi, mn);
            syncMidiSnapshotMasks(false);
            publishSnapshot();
        }
        break;
    }
    }
}

/**
 * @brief Bộ định thời phát từng bước nốt (step sequencer) cho chế độ Demo.
 *
 * - Sử dụng phép so sánh chênh lệch ép kiểu int32_t an toàn qua mốc tràn millis() 32-bit.
 * - Ngắt nốt tại mốc 85% trường độ (gate) để tạo độ tách bạch giữa các nốt lặp liền nhau.
 * - Cập nhật Power.notifyActivity() ở mỗi bước để hệ thống không tự ngủ giữa bài Demo.
 *
 * @param nowMs Thời điểm hiện tại (millis()).
 */
static void tickDemo(uint32_t nowMs) {
    if (s_workSnap.mode != PlayMode::Demo || s_workSnap.paused || s_workSnap.finished) {
        return;
    }
    if (s_workSnap.song >= SONG_COUNT) {
        return;
    }

    const Song& song = SONGS[s_workSnap.song];
    bool dirty = false;

    // Giai đoạn 1: Tắt nốt đang kêu khi hết 85% trường độ (gate-off)
    if (s_demoActiveNote >= 0 && (int32_t)(nowMs - s_demoNoteOffMs) >= 0) {
        Audio.noteOff((uint8_t)s_demoActiveNote);
        Usb.sendNoteOff((uint8_t)(MIDI_NOTE_BASE + s_demoActiveNote));
        Leds.keyReleased((uint8_t)s_demoActiveNote, 200);
        s_demoActiveNote = -1;
    }

    // Giai đoạn 2: Đến thời điểm bước sang nốt tiếp theo trong bản nhạc
    if ((int32_t)(nowMs - s_demoNextNoteMs) >= 0) {
        if (s_demoCursor >= song.count) {
            // Hết bài hát: bảo đảm tắt nốt cuối và đánh dấu hoàn thành
            if (s_demoActiveNote >= 0) {
                Audio.noteOff((uint8_t)s_demoActiveNote);
                Usb.sendNoteOff((uint8_t)(MIDI_NOTE_BASE + s_demoActiveNote));
                Leds.keyReleased((uint8_t)s_demoActiveNote, 200);
                s_demoActiveNote = -1;
            }
            s_workSnap.finished = true;
            s_workSnap.currentKey = -1;
            s_workSnap.pos = s_workSnap.total;
            s_workSnap.nextCount = 0;
            dirty = true;
        } else {
            s_workSnap.started = true;
            const SongNote& sn = song.notes[s_demoCursor];

            // Phòng hờ trường hợp nốt trước chưa kịp gate-off
            if (s_demoActiveNote >= 0) {
                Audio.noteOff((uint8_t)s_demoActiveNote);
                Usb.sendNoteOff((uint8_t)(MIDI_NOTE_BASE + s_demoActiveNote));
                Leds.keyReleased((uint8_t)s_demoActiveNote, 200);
                s_demoActiveNote = -1;
            }

            // Đổi trường độ (đơn vị 1/16) sang mili-giây theo BPM hiện tại:
            // 1 phách nốt đen (L4 = 4) = 60000 / bpm ms => 1 đơn vị 1/16 = 60000 / (bpm * 4) ms
            uint16_t bpm = Settings::tempo();
            uint32_t durMs = ((uint32_t)sn.len * 60000UL) / ((uint32_t)bpm * 4UL);
            if (durMs < 40UL) {
                durMs = 40UL;
            }

            if (sn.key < NUM_PIANO_KEYS) {
                // Bước nốt chơi được: phát âm thanh, gửi USB-MIDI và chiếu sáng LED màu Demo
                Audio.noteOn(sn.key, DEMO_VELOCITY);
                Usb.sendNoteOn((uint8_t)(MIDI_NOTE_BASE + sn.key), DEMO_VELOCITY);
                Leds.keyHeld(sn.key, COLOR_DEMO);
                s_demoActiveNote = (int8_t)sn.key;
                s_workSnap.currentKey = (int8_t)sn.key;

                // Tính thời điểm gate-off ở 85% trường độ (giữ tối thiểu 10 ms khoảng nghỉ nếu nốt quá ngắn)
                uint32_t gateMs = (durMs * 85UL) / 100UL;
                if (gateMs < 20UL && durMs > 20UL) {
                    gateMs = durMs - 10UL;
                }
                s_demoNoteOffMs = s_demoNextNoteMs + gateMs;
            } else {
                // Dấu lặng (N_REST): không phát tiếng nhưng vẫn tiến nhịp bình thường
                s_workSnap.currentKey = -1;
            }

            // Giữ hệ thống tỉnh táo trong lúc đang phát nhạc Demo
            Power.notifyActivity();

            s_demoCursor++;
            s_workSnap.pos = s_demoCursor;
            updateDemoPreview(s_demoCursor);
            s_demoNextNoteMs += durMs;

            // Chống dồn nhịp (catch-up clamp) nếu CPU bị chậm trễ hơn 1 trường độ nốt
            if ((int32_t)(nowMs - s_demoNextNoteMs) > (int32_t)durMs) {
                s_demoNextNoteMs = nowMs + durMs;
            }
            dirty = true;
        }
    }

    if (dirty) {
        publishSnapshot();
    }
}

} // namespace

// ============================================================================
// CÁC PHƯƠNG THỨC CÔNG KHAI CỦA AppController
// ============================================================================

/**
 * @brief Khởi tạo hàng đợi lệnh FreeRTOS và đặt trạng thái khởi đầu của ứng dụng.
 */
void AppController::begin(PlayMode m, uint8_t song) {
    s_cmdQueue = xQueueCreate(APP_CMD_QUEUE_LEN, sizeof(AppCmd));
    if (s_cmdQueue == NULL) ESP_LOGE(TAG, "Failed to create command queue");
    s_phyHeldMask = 0;
    s_midiHeldMask = 0;

    memset(&s_workSnap, 0, sizeof(s_workSnap));
    s_workSnap.mode = (PlayMode)clampv<uint8_t>((uint8_t)m, 0, 2);
    s_workSnap.song = (SONG_COUNT > 0) ? clampv<uint8_t>(song, 0, (uint8_t)(SONG_COUNT - 1)) : 0;
    s_workSnap.currentKey = -1;
    s_workSnap.lastWrongKey = -1;

    resetModeState(millis());
}

/**
 * @brief Đẩy lệnh vào hàng đợi s_cmdQueue ở chế độ không chặn (timeout = 0).
 *
 * Nếu hàng đợi đầy, ghi log cảnh báo giới hạn tối đa 1 lần mỗi giây để tránh ngập UART.
 */
bool AppController::postCommand(const AppCmd& cmd) {
    if (s_cmdQueue == NULL) {
        return false;
    }
    if (xQueueSend(s_cmdQueue, &cmd, 0) != pdTRUE) {
        uint32_t now = millis();
        if ((uint32_t)(now - s_cmdDropLastLogMs) >= 1000UL) {
            s_cmdDropLastLogMs = now;
            ESP_LOGW(TAG, "App command queue full (%u), dropped MIDI/UI event", (unsigned)APP_CMD_QUEUE_LEN);
        }
        return false;
    }
    return true;
}

/**
 * @brief Xử lý sự kiện nhấn/nhả phím đàn vật lý (chạy trong InputTask - Core 1).
 *
 * - FreePlay & Demo: người dùng có thể đệm tự do bất cứ lúc nào kèm dịch quãng tám;
 *   mã nốt MIDI thực phát được lưu vào s_sentMidiNote[k] để khi nhả tay luôn gửi đúng
 *   noteOff tương ứng (chống kẹt nốt nếu octaveShift bị thay đổi lúc đang giữ phím).
 * - Practice:
 *   + Khi đang tập: nhấn đúng currentKey mới phát tiếng, tăng điểm đúng và chuyển đèn
 *     sang nốt tiếp theo; nhấn sai bị tắt tiếng, tăng bộ đếm sai và nháy LED đỏ 2 lần.
 *   + Khi đã xong bài (finished == true): cho phép chơi tự do trên dải gốc C3..C6.
 *   + Khi nhả phím: chỉ tắt tiếng nếu phím đó đã thực sự phát âm (s_practiceSoundingMask).
 */
void AppController::onInput(const InputEvent& ev) {
    if (ev.id >= NUM_PIANO_KEYS) {
        return;
    }

    uint8_t k = ev.id;
    bool down = (ev.type == InputType::KeyDown);
    bool up = (ev.type == InputType::KeyUp);
    if (!down && !up) {
        return;
    }

    // Cập nhật bitmask 37 phím vật lý đang được giữ
    if (down) {
        s_phyHeldMask |= (1ULL << k);
    } else {
        s_phyHeldMask &= ~(1ULL << k);
    }

    switch (s_workSnap.mode) {
    case PlayMode::FreePlay:
    case PlayMode::Demo: {
        if (down) {
            uint8_t mn = shiftedMidiNote(k);
            s_sentMidiNote[k] = mn; // Ghi nhớ mã nốt thực phát để nhả chính xác khi KeyUp
            Audio.noteOnMidi(mn, KEY_VELOCITY);
            Usb.sendNoteOn(mn, KEY_VELOCITY);
            Leds.keyHeld(k, freePlayLedColor());
            latchNoteHit(k, mn);
        } else {
            uint8_t mn = (s_sentMidiNote[k] > 0) ? s_sentMidiNote[k] : (uint8_t)(MIDI_NOTE_BASE + k);
            s_sentMidiNote[k] = 0;
            Audio.noteOffMidi(mn);
            Usb.sendNoteOff(mn);
            Leds.keyReleased(k, 450);
        }
        break;
    }
    case PlayMode::Practice: {
        if (s_workSnap.finished) {
            // Đã hoàn thành bài tập: cho phép đánh tự do trên dải C3..C6
            if (down) {
                uint8_t mn = (uint8_t)(MIDI_NOTE_BASE + k);
                s_sentMidiNote[k] = mn;
                Audio.noteOn(k, KEY_VELOCITY);
                Usb.sendNoteOn(mn, KEY_VELOCITY);
                s_practiceSoundingMask |= (1ULL << k);
                Leds.keyHeld(k, COLOR_FREE);
            } else if (s_practiceSoundingMask & (1ULL << k)) {
                s_practiceSoundingMask &= ~(1ULL << k);
                s_sentMidiNote[k] = 0;
                Audio.noteOff(k);
                Usb.sendNoteOff((uint8_t)(MIDI_NOTE_BASE + k));
                Leds.keyReleased(k, 450);
            }
        } else if (down) {
            if ((int8_t)k == s_workSnap.currentKey) {
                // Bấm ĐÚNG nốt mục tiêu: phát tiếng, sáng màu xanh ngọc và tiến tới nốt kế tiếp
                uint8_t mn = (uint8_t)(MIDI_NOTE_BASE + k);
                s_sentMidiNote[k] = mn;
                Audio.noteOn(k, KEY_VELOCITY);
                Usb.sendNoteOn(mn, KEY_VELOCITY);
                s_practiceSoundingMask |= (1ULL << k);
                Leds.keyHeld(k, COLOR_CORRECT);
                s_workSnap.correct++;
                s_workSnap.pos++;

                s_practiceCursor = findNextPlayable(s_workSnap.song, (uint16_t)(s_practiceCursor + 1));
                if (s_practiceCursor >= SONGS[s_workSnap.song].count) {
                    s_workSnap.finished = true;
                    s_workSnap.currentKey = -1;
                    s_workSnap.nextCount = 0;
                    Leds.setTarget(-1, 0);
                } else {
                    updatePracticePreview();
                    Leds.setTarget(s_workSnap.currentKey, COLOR_TARGET);
                }
            } else {
                // Bấm SAI nốt mục tiêu: giữ im lặng, ghi nhận lỗi cho UI và nháy LED đỏ 2 nhịp (150 ms)
                s_workSnap.wrong++;
                s_workSnap.lastWrongKey = (int8_t)k;
                s_workSnap.lastWrongMs = ev.timeMs;
                Leds.flash(k, COLOR_WRONG, 2, 150);
            }
        } else {
            // Nhả phím trong Practice: chỉ gửi noteOff nếu phím này trước đó đã phát tiếng (bấm đúng)
            if (s_practiceSoundingMask & (1ULL << k)) {
                s_practiceSoundingMask &= ~(1ULL << k);
                s_sentMidiNote[k] = 0;
                Audio.noteOff(k);
                Usb.sendNoteOff((uint8_t)(MIDI_NOTE_BASE + k));
                Leds.keyReleased(k, 250);
            }
        }
        break;
    }
    }

    syncMidiSnapshotMasks(down);
    publishSnapshot();
}

/**
 * @brief Vòng lặp dịch vụ định kỳ trong InputTask (xả hàng đợi lệnh + chạy nhịp Demo).
 */
void AppController::tick(uint32_t nowMs) {
    if (s_cmdQueue != NULL) {
        AppCmd cmd;
        // Rút cạn toàn bộ lệnh hiện có trong hàng đợi mà không chặn
        while (xQueueReceive(s_cmdQueue, &cmd, 0) == pdTRUE) {
            handleCommand(cmd, nowMs);
        }
    }

    tickDemo(nowMs);
}

/**
 * @brief Sao chép nguyên khối bản chụp trạng thái s_sharedSnap dưới spinlock s_mux.
 */
void AppController::getSnapshot(AppSnapshot& out) const {
    portENTER_CRITICAL(&s_mux);
    out = s_sharedSnap;
    portEXIT_CRITICAL(&s_mux);
}

/**
 * @brief Đọc và xóa nguyên tử (atomic read-and-clear) toàn bộ các bitmask chốt hit.
 *
 * Đảm bảo không bị mất sự kiện Note-On xảy ra đồng thời trên InputTask giữa bước đọc và bước xóa.
 */
bool AppController::consumeHits(uint64_t& keyMaskOut, uint64_t& midiLoOut, uint64_t& midiHiOut) {
    portENTER_CRITICAL(&s_mux);
    keyMaskOut = s_hitLatchKeyMask;
    midiLoOut = s_hitLatchMidiLo;
    midiHiOut = s_hitLatchMidiHi;
    s_hitLatchKeyMask = 0;
    s_hitLatchMidiLo = 0;
    s_hitLatchMidiHi = 0;
    portEXIT_CRITICAL(&s_mux);
    return (keyMaskOut != 0ULL) || (midiLoOut != 0ULL) || (midiHiOut != 0ULL);
}
