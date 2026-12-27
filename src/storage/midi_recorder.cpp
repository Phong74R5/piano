// ============================================================================
// midi_recorder.cpp — Bộ ghi âm & phát lại Standard MIDI File (SMF Format 0)
// ============================================================================
// Vai trò module & kiến trúc dữ liệu:
//   - Ghi diễn tấu phím đàn ra tập tin chuẩn Standard MIDI File Format 0
//     (/recordings/REC_*.mid) trên microSD (FAT32, bus FSPI qua SdCard):
//       * Độ phân giải: REC_PPQN = 500 ticks/phách @ 120 BPM (500,000 us/phách)
//         => 1 tick = 1 ms chính xác, không sai số làm tròn thời gian.
//       * Luồng Producer -> Consumer: các hook onNoteOn/Off/AllNotesOff/
//         onInstrumentChanged nạp nhanh sự kiện vào hàng đợi vòng s_evRing[128]
//         dưới spinlock s_mux (tuyệt đối không chạm SD); hàm tick() trên Core 1
//         xả hàng đợi, mã hóa delta-time bằng VLQ (Variable-Length Quantity)
//         vào đệm RAM 1024 byte rồi mới flush xuống SD theo ngưỡng >= 512 byte
//         (khớp sector FAT32) hoặc sau mỗi 1.5 giây.
//       * Khi dừng ghi (stopRecording): tự nhả mọi nốt còn dính theo bitmask
//         128-bit s_recHeldLo/Hi, ghi Meta End-of-Track (FF 2F 00) và seek(18)
//         vá lại độ dài 4-byte Big-Endian của chunk MTrk.
//   - Phát lại tệp .mid từ microSD bằng bộ phân tích luồng có đệm 512 byte:
//       * Hỗ trợ đầy đủ VLQ, Running Status, Meta Events (Set Tempo 0x51,
//         End-of-Track 0x2F), SysEx (0xF0/0xF7) và bỏ qua kênh 10 (trống GM).
//       * Định thời theo đồng hồ micro giây esp_timer_get_time(), giới hạn
//         burst tối đa 32 sự kiện/tick và kẹp trễ 250 ms chống dồn nhịp khi
//         thẻ SD đọc chậm.
//       * Ánh xạ 128 nốt MIDI -> 37 phím LED có đếm tham chiếu (s_playNoteToKey[128]
//         + s_playKeyRefCnt[37]): an toàn tuyệt đối kể cả khi người dùng đổi dịch
//         quãng tám (octaveShift) ngay trong lúc bài đang phát.
//       * Chốt sự kiện Hit Latch (s_playHitLatchMask / MidiLo / MidiHi) giúp UI
//         LCD (~33 FPS) không bỏ sót các nốt đánh cực ngắn giữa 2 khung hình.
//
// Ranh giới Core & thứ tự khóa chống deadlock (Core 1):
//   - Toàn bộ hàm công khai và tick() thực thi trên Core 1 (InputTask/UiTask/
//     UsbTask); âm thanh gửi lock-free sang AudioEngine (Core 0).
//   - Thứ tự khóa bắt buộc: s_ctrlMutex (mutex module) -> SdCard.lock() (mutex
//     bus FSPI). Spinlock s_mux chỉ dùng cho sao chép RAM siêu ngắn (tuyệt đối
//     không gọi I/O thẻ nhớ hay hàm chặn bên trong critical section).
// ============================================================================

#include "storage/midi_recorder.h"
#include "audio/audio_engine.h"
#include "core/app_log.h"
#include "core/config.h"
#include "core/settings.h"
#include "drivers/led_controller.h"
#include "drivers/power_manager.h"
#include "drivers/rtc_manager.h"
#include "storage/sd_storage.h"
#include "usb/usb_manager.h"

#include <Arduino.h>
#include <SD.h>
#include <atomic>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <freertos/semphr.h>

MidiRecorder MidiRec;

namespace {

// ============================================================================
// HẰNG SỐ ĐỊNH DẠNG SMF FORMAT 0 & KÍCH THƯỚC BỘ ĐỆM
// ============================================================================
static const char* const TAG = "MidiRec";
static const char* const REC_DIR = "/recordings"; // Thư mục lưu tệp .mid trên thẻ microSD
static const uint16_t REC_PPQN = 500;          // 500 ticks/quarter @ 120 BPM (500000 us) => 1 tick = 1 ms chính xác
static const uint32_t REC_TEMPO_US = 500000UL; // Tempo chuẩn mặc định 120 BPM (500,000 micro giây mỗi nốt đen)

static const size_t REC_QUEUE_CAP = 128;   // Sức chứa hàng đợi vòng sự kiện giữa hook và trình xả SD
static const size_t REC_OUT_BUF_CAP = 1024; // Đệm RAM gom byte ghi SD (flush khi >= 512 B hoặc 1500 ms)
static const size_t PLAY_CACHE_CAP = 512;  // Đệm đọc luồng phát lại khớp 1 sector microSD (512 byte)

// Loại sự kiện MIDI thu nhận từ các hook thời gian thực
enum class RecEvKind : uint8_t {
    NoteOn = 0,        // Nhấn nốt (d1 = cao độ MIDI 0..127, d2 = velocity 0..127)
    NoteOff = 1,       // Nhả nốt (d1 = cao độ MIDI 0..127)
    ProgramChange = 2  // Đổi nhạc cụ (d1 = mã chương trình General MIDI 0..127)
};

// Bản ghi sự kiện nằm trong hàng đợi vòng s_evRing
struct RecEvent {
    uint32_t timeMs; // Mốc thời gian millis() lúc phát sinh sự kiện
    RecEvKind kind;  // Loại sự kiện
    uint8_t d1;      // Byte dữ liệu 1 (số nốt MIDI hoặc số chương trình GM)
    uint8_t d2;      // Byte dữ liệu 2 (velocity; bằng 0 với NoteOff/ProgramChange)
};

// ============================================================================
// KHÓA ĐỒNG BỘ & TRẠNG THÁI GHI ÂM (RECORDING STATE)
// ============================================================================
static SemaphoreHandle_t s_ctrlMutex = NULL;        // Mutex điều phối vòng đời file ghi/phát & danh sách tệp
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED; // Spinlock bảo vệ ring buffer và snapshot trạng thái

// Cờ nguyên tử cho phép các task kiểm tra nhanh trạng thái mà không cần lấy mutex
static std::atomic<bool> s_recording(false);
static std::atomic<bool> s_playing(false);

// Hàng đợi vòng sự kiện ghi MIDI (bảo vệ bằng spinlock s_mux)
static RecEvent s_evRing[REC_QUEUE_CAP];
static uint16_t s_evHead = 0; // Vị trí ghi kế tiếp (Producer: onNoteOn/Off/...)
static uint16_t s_evTail = 0; // Vị trí đọc kế tiếp (Consumer: drainRecEventsLocked)

// Bộ đệm ghi & thống kê phiên ghi hiện tại (chỉ truy cập khi đã giữ s_ctrlMutex)
static uint8_t s_recOutBuf[REC_OUT_BUF_CAP];
static size_t s_recOutLen = 0;        // Số byte đang chờ flush trong s_recOutBuf
static File s_recFile;                // Tay cầm tệp .mid đang mở ghi trên FAT32
static uint32_t s_recStartMs = 0;     // Mốc millis() bắt đầu phiên ghi
static uint32_t s_recLastEvMs = 0;    // Mốc millis() của sự kiện gần nhất để tính delta-time
static uint32_t s_recTrackBytes = 0;  // Tổng số byte payload MTrk đã ghi xuống thẻ SD (dùng vá offset 18)
static uint32_t s_recEventCount = 0;  // Bộ đếm số sự kiện NoteOn đã ghi
static uint64_t s_recHeldLo = 0;      // Bitmask 128-bit (nốt 0..63) theo dõi nốt đang giữ để tự nhả khi stop
static uint64_t s_recHeldHi = 0;      // Bitmask 128-bit (nốt 64..127) theo dõi nốt đang giữ
static uint32_t s_recLastFlushMs = 0; // Thời điểm flush đệm ghi gần nhất xuống microSD

// Nhóm hàm thao tác tập hợp bit 128-bit biểu diễn toàn bộ 128 cao độ MIDI (0..127)
static inline void setMidiBit(uint64_t& lo, uint64_t& hi, uint8_t note) {
    if (note < 64U) lo |= (1ULL << note);
    else if (note < 128U) hi |= (1ULL << (note - 64U));
}

static inline void clearMidiBit(uint64_t& lo, uint64_t& hi, uint8_t note) {
    if (note < 64U) lo &= ~(1ULL << note);
    else if (note < 128U) hi &= ~(1ULL << (note - 64U));
}

static inline bool testMidiBit(uint64_t lo, uint64_t hi, uint8_t note) {
    if (note < 64U) return (lo & (1ULL << note)) != 0ULL;
    if (note < 128U) return (hi & (1ULL << (note - 64U))) != 0ULL;
    return false;
}

// ============================================================================
// TRẠNG THÁI PHÁT LẠI SMF (.mid) & BẢNG ĐẾM THAM CHIẾU 128 NỐT -> 37 PHÍM
// ============================================================================
struct PendingMidiEvent {
    bool valid;           // true nếu đã đọc trước thành công sự kiện kế tiếp từ luồng SMF
    uint32_t deltaTicks;  // Độ trễ tương đối so với sự kiện trước (đơn vị tick theo PPQN của file)
    uint8_t status;       // Byte trạng thái MIDI (0x80..0xEF, 0xF0/0xF7 SysEx, hoặc 0xFF Meta)
    uint8_t d1;           // Byte dữ liệu 1 (cao độ nốt / số chương trình)
    uint8_t d2;           // Byte dữ liệu 2 (velocity / giá trị CC)
    uint8_t metaType;     // Mã loại Meta Event khi status == 0xFF (0x51 = Tempo, 0x2F = End of Track)
    uint32_t metaTempoUs; // Giá trị tempo 24-bit (micro giây/phách) khi metaType == 0x51
    bool endOfTrack;      // true nếu chạm Meta End-of-Track (0x2F) hoặc kết thúc chunk MTrk
};

static File s_playFile;                       // Tay cầm tệp .mid đang mở đọc
static uint8_t s_playCache[PLAY_CACHE_CAP];   // Bộ đệm đọc tuần tự 512 byte từ microSD
static size_t s_playCachePos = 0;             // Vị trí con trỏ đọc hiện tại trong s_playCache
static size_t s_playCacheLen = 0;             // Số byte hợp lệ hiện có trong s_playCache
static uint32_t s_playTrackEndPos = 0;        // Offset tuyệt đối kết thúc chunk MTrk trong tệp
static uint32_t s_playFilePos = 0;            // Offset tuyệt đối byte tiếp theo sẽ đọc
static uint16_t s_playPpqn = REC_PPQN;        // PPQN đọc từ header MThd của tệp đang phát
static uint32_t s_playTempoUs = REC_TEMPO_US; // Tempo hiện hành (micro giây/nốt đen), cập nhật động qua Meta 0x51
static uint8_t s_playRunningStatus = 0;       // Byte trạng thái lưu giữ cho chuẩn MIDI Running Status
static int64_t s_playNextEvUs = 0;            // Thời điểm tuyệt đối (esp_timer_get_time) để bắn s_nextEv
static uint32_t s_playStartMs = 0;            // Mốc millis() bắt đầu phiên phát lại

// Các bitmask & chốt sự kiện chia sẻ sang UI (bảo vệ bằng spinlock s_mux)
static uint64_t s_playHeldMask = 0;           // 37 phím vật lý đang sáng/giữ hiện tại
static uint64_t s_playLastMask = 0;           // Ảnh chụp 37 phím ở nốt NoteOn gần nhất
static uint64_t s_playMidiLo = 0;             // 128 nốt MIDI đang giữ (nốt 0..63)
static uint64_t s_playMidiHi = 0;             // 128 nốt MIDI đang giữ (nốt 64..127)
static uint64_t s_playLastMidiLo = 0;         // Ảnh chụp MIDI 0..63 ở nốt NoteOn gần nhất
static uint64_t s_playLastMidiHi = 0;         // Ảnh chụp MIDI 64..127 ở nốt NoteOn gần nhất
static uint64_t s_playHitLatchMask = 0;       // Chốt mọi phím 0..36 vừa đánh (UI xóa khi gọi consumePlayHits)
static uint64_t s_playHitLatchMidiLo = 0;     // Chốt mọi nốt MIDI 0..63 vừa đánh
static uint64_t s_playHitLatchMidiHi = 0;     // Chốt mọi nốt MIDI 64..127 vừa đánh

// Bảng ánh xạ ngược & đếm tham chiếu (chỉ truy cập khi đã giữ s_ctrlMutex):
// Ghi nhớ chính xác phím vật lý (0..36 hoặc 0xFF nếu ngoài dải) mà mỗi nốt MIDI [0..127]
// đã bật LED, kèm số nốt đang trỏ vào từng phím s_playKeyRefCnt[0..36] để khi tắt nốt hoặc
// đổi octave giữa bài luôn nhả đúng LED cũ và không tắt nhầm phím còn nốt khác giữ.
static uint8_t s_playNoteToKey[128] = {};
static uint8_t s_playKeyRefCnt[NUM_PIANO_KEYS] = {};
static uint32_t s_playNoteSeq = 0;            // Bộ đếm tăng mỗi khi phát một NoteOn hợp lệ
static PendingMidiEvent s_nextEv = {};        // Sự kiện SMF đã giải mã trước và đang chờ đến hạn

// Siêu dữ liệu trạng thái & bộ đệm danh sách tệp .mid đã lưu (bảo vệ bằng s_mux)
static char s_curName[40] = "";
static char s_lastMsg[48] = "";
static MidiRecFileInfo s_files[MIDI_REC_MAX_FILES];
static uint8_t s_fileCount = 0;

// ============================================================================
// HÀM TIỆN ÍCH CHUNG, ÁNH XẠ MIDI & XỬ LÝ BIG-ENDIAN
// ============================================================================

/** @brief Cập nhật chuỗi thông báo trạng thái gần nhất an toàn dưới spinlock s_mux. */
static void setLastMessage(const char* msg) {
    portENTER_CRITICAL(&s_mux);
    strlcpy(s_lastMsg, (msg != NULL) ? msg : "", sizeof(s_lastMsg));
    portEXIT_CRITICAL(&s_mux);
}

/**
 * @brief Ánh xạ chỉ số nhạc cụ nội bộ sang mã chương trình General MIDI Level 1 (0..127).
 * @note Ghi vào thông điệp Program Change (0xC0) đầu track để tệp .mid nghe đúng tiếng trên DAW.
 */
static uint8_t instrumentToGmProgram(uint8_t inst) {
    switch ((Instrument)inst) {
    case Instrument::GrandPiano:    return 0;  // Acoustic Grand Piano
    case Instrument::ElectricPiano: return 4;  // Electric Piano 1 (piano điện thanh rung)
    case Instrument::PipeOrgan:     return 19; // Church / Pipe Organ
    case Instrument::NylonGuitar:   return 24; // Acoustic Guitar (nylon)
    case Instrument::WarmStrings:   return 48; // String Ensemble 1
    case Instrument::MusicBox:      return 10; // Music Box
    default:                        return 0;
    }
}

/**
 * @brief Ánh xạ cao độ MIDI [0..127] sang chỉ số phím vật lý [0..36] theo dịch quãng tám hiện tại.
 * @return Chỉ số phím 0..36 nếu nốt nằm trong dải 37 phím hiện hành; trả 0xFFU nếu ngoài dải.
 */
static uint8_t midiNoteToPianoKey(uint8_t midiNote) {
    int base = (int)MIDI_NOTE_BASE + (int)Settings::octaveShift() * 12;
    int top = base + (int)NUM_PIANO_KEYS - 1;
    int note = (int)midiNote;
    if (note < base || note > top) {
        return 0xFFU;
    }
    return (uint8_t)(note - base);
}

/** @brief Kiểm tra tên tệp có hậu tố ".mid" (không phân biệt hoa/thường). */
static bool hasMidExtension(const char* name) {
    size_t len = strlen(name);
    if (len < 4) return false;
    const char* ext = name + len - 4;
    return (strcasecmp(ext, ".mid") == 0);
}

// Nhóm hàm đọc/ghi số nguyên Big-Endian theo đặc tả Standard MIDI File
static void writeBe16(uint8_t* dst, uint16_t v) {
    dst[0] = (uint8_t)((v >> 8) & 0xFFU);
    dst[1] = (uint8_t)(v & 0xFFU);
}

static void writeBe32(uint8_t* dst, uint32_t v) {
    dst[0] = (uint8_t)((v >> 24) & 0xFFU);
    dst[1] = (uint8_t)((v >> 16) & 0xFFU);
    dst[2] = (uint8_t)((v >> 8) & 0xFFU);
    dst[3] = (uint8_t)(v & 0xFFU);
}

static uint16_t readBe16(const uint8_t* p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static uint32_t readBe32(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8)  | (uint32_t)p[3];
}

// ============================================================================
// BỘ MÃ HÓA VLQ & BỘ ĐỆM GHI TỆP SMF RA MICROSD (GỌI KHI ĐÃ GIỮ s_ctrlMutex)
// ============================================================================

/**
 * @brief Đẩy toàn bộ dữ liệu đang gom trong s_recOutBuf xuống tệp .mid trên thẻ microSD.
 * @note Phải gọi khi đã giữ s_ctrlMutex; hàm tự lấy SdCard.lock(1000) theo đúng thứ tự khóa.
 * @return true nếu không có dữ liệu chờ hoặc ghi đủ số byte thành công.
 */
static bool flushRecBufferLocked() {
    if (s_recOutLen == 0) {
        return true;
    }
    if (!SdCard.lock(1000)) {
        return false;
    }
    bool ok = false;
    if (s_recFile) {
        size_t wr = s_recFile.write(s_recOutBuf, s_recOutLen);
        if (wr == s_recOutLen) {
            s_recTrackBytes += (uint32_t)wr;
            s_recOutLen = 0;
            ok = true;
        }
    }
    SdCard.unlock();
    return ok;
}

/**
 * @brief Nối một khối byte vào bộ đệm ghi s_recOutBuf; tự động flush ra SD nếu sắp tràn.
 */
static bool appendRecBytesLocked(const uint8_t* data, size_t len) {
    if (s_recOutLen + len > REC_OUT_BUF_CAP) {
        if (!flushRecBufferLocked()) {
            return false;
        }
    }
    if (len > REC_OUT_BUF_CAP) {
        return false;
    }
    memcpy(s_recOutBuf + s_recOutLen, data, len);
    s_recOutLen += len;
    return true;
}

/**
 * @brief Mã hóa một giá trị delta-time sang chuẩn MIDI VLQ (Variable-Length Quantity).
 * @details Tách giá trị thành từng nhóm 7 bit (từ LSB lên MSB): byte cuối có bit 7 = 0,
 *          tất cả các byte đứng trước có bit 7 = 1 báo hiệu còn tiếp tục, rồi đảo thứ tự
 *          để ghi theo chuẩn Big-Endian (MSB trước).
 */
static bool appendVlqLocked(uint32_t val) {
    uint8_t tmp[5];
    int n = 0;
    tmp[n++] = (uint8_t)(val & 0x7FU); // Byte cuối: bit tiếp diễn (bit 7) = 0
    val >>= 7;
    while (val > 0 && n < 5) {
        tmp[n++] = (uint8_t)((val & 0x7FU) | 0x80U); // Các byte cao hơn: đặt bit 7 = 1
        val >>= 7;
    }
    uint8_t ordered[5];
    for (int i = 0; i < n; ++i) {
        ordered[i] = tmp[n - 1 - i]; // Đảo ngược sang thứ tự MSB -> LSB
    }
    return appendRecBytesLocked(ordered, (size_t)n);
}

/**
 * @brief Chọn đường dẫn tệp .mid mới không trùng lặp trong /recordings/.
 * @details Tự tạo thư mục /recordings nếu chưa có. Ưu tiên đặt tên theo thời gian thực
 *          từ RTC (REC_YYYYMMDD_HHMMSS.mid) khi lịch hợp lệ (2024..2099) để danh sách
 *          tự động sắp xếp đúng thứ tự thời gian; dự phòng bằng REC_0001.mid..REC_9999.mid.
 * @note Phải gọi khi đã giữ cả s_ctrlMutex lẫn SdCard.lock().
 */
static bool chooseNextMidPath(char* pathOut, size_t pathSz, char* nameOut, size_t nameSz) {
    if (!SD.exists(REC_DIR)) {
        if (!SD.mkdir(REC_DIR)) {
            return false;
        }
    }

    RtcDateTime dt;
    Rtc.getNow(dt);
    if (dt.year >= 2024 && dt.year <= 2099 && dt.month >= 1 && dt.month <= 12 && dt.day >= 1 && dt.day <= 31) {
        snprintf(nameOut, nameSz, "REC_%04u%02u%02u_%02u%02u%02u.mid",
                 (unsigned)dt.year, (unsigned)dt.month, (unsigned)dt.day,
                 (unsigned)dt.hour, (unsigned)dt.minute, (unsigned)dt.second);
        snprintf(pathOut, pathSz, "%s/%s", REC_DIR, nameOut);
        if (!SD.exists(pathOut)) {
            return true;
        }
    }

    for (uint16_t idx = 1; idx <= 9999; ++idx) {
        snprintf(nameOut, nameSz, "REC_%04u.mid", (unsigned)idx);
        snprintf(pathOut, pathSz, "%s/%s", REC_DIR, nameOut);
        if (!SD.exists(pathOut)) {
            return true;
        }
    }
    return false;
}

// ============================================================================
// TRÌNH PHÂN TÍCH LUỒNG SMF (.mid) CÓ BỘ ĐỆM ĐỌC 512 BYTE
// ============================================================================

/**
 * @brief Đọc tuần tự 1 byte từ chunk MTrk thông qua bộ đệm 512 byte s_playCache.
 * @details Khi đệm cạn, tự động lấy SdCard.lock(500) để đọc thêm 1 khối 512 byte từ
 *          thẻ microSD nhằm tối ưu thông lượng FAT32 và giảm thiểu thời gian chiếm bus FSPI.
 * @return false nếu đã chạm biên s_playTrackEndPos hoặc lỗi đọc SD/hết tệp.
 */
static bool playReadByte(uint8_t& out) {
    if (s_playFilePos >= s_playTrackEndPos) {
        return false;
    }
    if (s_playCachePos >= s_playCacheLen) {
        if (!SdCard.lock(500)) {
            return false;
        }
        int n = s_playFile ? s_playFile.read(s_playCache, PLAY_CACHE_CAP) : 0;
        SdCard.unlock();
        if (n <= 0) {
            return false;
        }
        s_playCachePos = 0;
        s_playCacheLen = (size_t)n;
    }
    out = s_playCache[s_playCachePos++];
    s_playFilePos++;
    return true;
}

/** @brief Bỏ qua count byte liên tiếp trong luồng MTrk (dùng cho Meta/SysEx không sử dụng). */
static bool playSkipBytes(uint32_t count) {
    uint8_t dummy = 0;
    for (uint32_t i = 0; i < count; ++i) {
        if (!playReadByte(dummy)) {
            return false;
        }
    }
    return true;
}

/**
 * @brief Giải mã giá trị VLQ (tối đa 4 byte = 28 bit theo chuẩn SMF) từ luồng phát lại.
 * @return false nếu chạm EOF giữa chừng trước khi kết thúc chuỗi VLQ.
 */
static bool playReadVlq(uint32_t& out) {
    out = 0;
    for (int i = 0; i < 4; ++i) {
        uint8_t b = 0;
        if (!playReadByte(b)) {
            return false;
        }
        out = (out << 7) | (uint32_t)(b & 0x7FU);
        if ((b & 0x80U) == 0) { // Bit 7 = 0 đánh dấu byte cuối của VLQ
            return true;
        }
    }
    return true;
}

/**
 * @brief Đọc và giải mã hoàn chỉnh một sự kiện MIDI kế tiếp từ chunk MTrk.
 * @param ev Cấu trúc nhận kết quả (deltaTicks, status, d1/d2, metaType/metaTempoUs, endOfTrack).
 * @details Xử lý đầy đủ 4 nhóm cú pháp chuẩn SMF:
 *          1. Running Status (byte kế tiếp < 0x80 tái sử dụng status kênh gần nhất).
 *          2. Meta Event (0xFF): nhận diện End-of-Track (0x2F) và Set Tempo 24-bit (0x51).
 *          3. SysEx Event (0xF0 / 0xF7): đọc chiều dài VLQ và bỏ qua phần thân.
 *          4. Channel Voice Message (0x80..0xEF): phân biệt gói 1 byte data (0xC0/0xD0)
 *             và gói 2 byte data (0x80/0x90/0xA0/0xB0/0xE0).
 * @return true nếu giải mã được một sự kiện hợp lệ (kể cả Meta End-of-Track); false khi EOF/lỗi định dạng.
 */
static bool playParseNextEvent(PendingMidiEvent& ev) {
    memset(&ev, 0, sizeof(ev));

    // Bước 1: Đọc delta-time (đơn vị tick theo PPQN của tệp)
    uint32_t delta = 0;
    if (!playReadVlq(delta)) {
        ev.endOfTrack = true;
        return false;
    }
    ev.deltaTicks = delta;

    // Bước 2: Đọc byte đầu sau delta-time để phân biệt Status mới hay Running Status
    uint8_t b = 0;
    if (!playReadByte(b)) {
        ev.endOfTrack = true;
        return false;
    }

    uint8_t status = 0;
    uint8_t firstData = 0;
    bool haveFirstData = false;

    if (b & 0x80U) {
        status = b;
        // Chỉ lưu Running Status cho Channel Voice Messages (0x80..0xEF); bỏ qua Meta/SysEx (>= 0xF0)
        if (status < 0xF0U) {
            s_playRunningStatus = status;
        }
    } else {
        // Running Status: byte b chính là byte dữ liệu đầu tiên của lệnh kênh trước đó
        if (s_playRunningStatus < 0x80U) {
            ev.endOfTrack = true;
            return false;
        }
        status = s_playRunningStatus;
        firstData = b;
        haveFirstData = true;
    }

    ev.status = status;

    // Bước 3: Nhánh Meta Event (0xFF <type> <len:VLQ> <payload>)
    if (status == 0xFFU) {
        uint8_t metaType = 0;
        uint32_t len = 0;
        if (!playReadByte(metaType) || !playReadVlq(len)) {
            ev.endOfTrack = true;
            return false;
        }
        ev.metaType = metaType;
        if (metaType == 0x2FU) {
            // Meta 0x2F: End of Track
            playSkipBytes(len);
            ev.endOfTrack = true;
            ev.valid = true;
            return true;
        }
        if (metaType == 0x51U && len == 3U) {
            // Meta 0x51: Set Tempo (24-bit Big-Endian = số micro giây trên mỗi nốt đen)
            uint8_t t[3] = {};
            if (!playReadByte(t[0]) || !playReadByte(t[1]) || !playReadByte(t[2])) {
                ev.endOfTrack = true;
                return false;
            }
            ev.metaTempoUs = ((uint32_t)t[0] << 16) | ((uint32_t)t[1] << 8) | (uint32_t)t[2];
        } else {
            // Các Meta Event khác (tên track, lời bài hát, nhịp...) đều bỏ qua gọn nhẹ
            if (!playSkipBytes(len)) {
                ev.endOfTrack = true;
                return false;
            }
        }
        ev.valid = true;
        return true;
    }

    // Bước 4: Nhánh System Exclusive (0xF0 / 0xF7 <len:VLQ> <payload>)
    if (status == 0xF0U || status == 0xF7U) {
        uint32_t len = 0;
        if (!playReadVlq(len) || !playSkipBytes(len)) {
            ev.endOfTrack = true;
            return false;
        }
        ev.valid = true;
        return true;
    }

    // Bước 5: Nhánh Channel Voice Message (0x80..0xEF)
    uint8_t hi = (uint8_t)(status & 0xF0U);
    if (!haveFirstData) {
        if (!playReadByte(firstData)) {
            ev.endOfTrack = true;
            return false;
        }
    }
    ev.d1 = firstData;

    // Program Change (0xC0) & Channel Pressure (0xD0) chỉ có 1 byte data; các lệnh khác có 2 byte data
    if (hi != 0xC0U && hi != 0xD0U) {
        if (!playReadByte(ev.d2)) {
            ev.endOfTrack = true;
            return false;
        }
    }

    ev.valid = true;
    return true;
}

// ============================================================================
// DỌN DẸP PHÁT LẠI, QUÉT THƯ MỤC & XẢ SỰ KIỆN GHI (GIỮ s_ctrlMutex)
// ============================================================================

/**
 * @brief Tắt toàn bộ nốt MIDI (Audio + USB) và nhả sạch 37 LED phím khi dừng hoặc kết thúc phát lại.
 */
static void releaseAllPlayNotes() {
    uint64_t mask = 0;
    uint64_t lo = 0;
    uint64_t hi = 0;
    // Lấy bản sao các bitmask và xóa sạch toàn bộ trạng thái phát dưới critical section ngắn
    portENTER_CRITICAL(&s_mux);
    mask = s_playHeldMask;
    lo = s_playMidiLo;
    hi = s_playMidiHi;
    s_playHeldMask = 0;
    s_playLastMask = 0;
    s_playMidiLo = 0;
    s_playMidiHi = 0;
    s_playLastMidiLo = 0;
    s_playLastMidiHi = 0;
    s_playHitLatchMask = 0;
    s_playHitLatchMidiLo = 0;
    s_playHitLatchMidiHi = 0;
    portEXIT_CRITICAL(&s_mux);

    // Xóa bảng ánh xạ ngược và bộ đếm tham chiếu LED
    memset(s_playNoteToKey, 0xFF, sizeof(s_playNoteToKey));
    memset(s_playKeyRefCnt, 0, sizeof(s_playKeyRefCnt));

    // Gửi NoteOff ra cả bộ tổng hợp âm thanh nội bộ và cổng USB-MIDI cho mọi nốt còn đang bật
    for (uint8_t n = 0; n < 128U; ++n) {
        if (testMidiBit(lo, hi, n)) {
            Audio.noteOffMidi(n);
            Usb.sendNoteOff(n);
        }
    }
    // Chuyển các phím LED đang giữ sang hiệu ứng mờ dần 220 ms
    for (uint8_t k = 0; k < NUM_PIANO_KEYS; ++k) {
        if (mask & (1ULL << k)) {
            Leds.keyReleased(k, 220);
        }
    }
}

/**
 * @brief Dừng phiên phát lại nội bộ, đóng tệp SD và xóa bộ đệm đọc (yêu cầu đã giữ s_ctrlMutex).
 */
static void stopPlaybackInternalLocked(const char* msg) {
    s_playing.store(false, std::memory_order_release);
    releaseAllPlayNotes();
    if (SdCard.lock(1000)) {
        if (s_playFile) {
            s_playFile.close();
        }
        SdCard.unlock();
    }
    s_playCachePos = 0;
    s_playCacheLen = 0;
    s_nextEv.valid = false;
    if (msg != NULL) {
        setLastMessage(msg);
    }
}

/**
 * @brief Quét thư mục /recordings/ trên microSD và giữ tối đa 16 tệp .mid mới nhất (tên giảm dần).
 * @details Dùng thuật toán sắp xếp chèn (insertion sort) ngay trong lúc duyệt thư mục để
 *          không phải cấp phát động bộ nhớ heap. Yêu cầu đã giữ s_ctrlMutex.
 */
static void refreshFileListLocked() {
    uint8_t cnt = 0;
    MidiRecFileInfo tmp[MIDI_REC_MAX_FILES];
    memset(tmp, 0, sizeof(tmp));

    if (SdCard.lock(1000)) {
        if (SD.exists(REC_DIR)) {
            File dir = SD.open(REC_DIR);
            if (dir && dir.isDirectory()) {
                File entry = dir.openNextFile();
                while (entry) {
                    if (!entry.isDirectory()) {
                        // Tách phần tên tệp cơ sở (vì API SD trên ESP32 có thể trả về đường dẫn đầy đủ)
                        const char* full = entry.name();
                        const char* base = strrchr(full, '/');
                        base = (base != NULL) ? (base + 1) : full;
                        if (hasMidExtension(base)) {
                            // Giữ danh sách theo thứ tự tên giảm dần (tệp mới nhất lên chỉ số 0)
                            MidiRecFileInfo item;
                            strlcpy(item.name, base, sizeof(item.name));
                            item.sizeBytes = (uint32_t)entry.size();

                            uint8_t pos = cnt;
                            while (pos > 0 && strcmp(item.name, tmp[pos - 1].name) > 0) {
                                if (pos < MIDI_REC_MAX_FILES) {
                                    tmp[pos] = tmp[pos - 1];
                                }
                                pos--;
                            }
                            if (pos < MIDI_REC_MAX_FILES) {
                                tmp[pos] = item;
                                if (cnt < MIDI_REC_MAX_FILES) {
                                    cnt++;
                                }
                            }
                        }
                    }
                    entry.close();
                    entry = dir.openNextFile();
                }
                dir.close();
            }
        }
        SdCard.unlock();
    }

    // Cập nhật đồng bộ danh sách tệp sang mảng chia sẻ dưới spinlock ngắn
    portENTER_CRITICAL(&s_mux);
    s_fileCount = cnt;
    if (cnt > 0) {
        memcpy(s_files, tmp, (size_t)cnt * sizeof(MidiRecFileInfo));
    }
    portEXIT_CRITICAL(&s_mux);
}

/**
 * @brief Rút toàn bộ sự kiện chờ từ hàng đợi vòng s_evRing, mã hóa VLQ + MIDI vào đệm ghi s_recOutBuf.
 * @note Phải gọi khi đã giữ s_ctrlMutex. Nếu lỗi ghi thẻ SD, tự động hạ cờ s_recording để dừng an toàn.
 */
static void drainRecEventsLocked() {
    for (;;) {
        RecEvent ev;
        bool hasEv = false;
        // Rút 1 sự kiện từ đầu đuôi (tail) của hàng đợi vòng dưới spinlock cực ngắn
        portENTER_CRITICAL(&s_mux);
        if (s_evTail != s_evHead) {
            ev = s_evRing[s_evTail];
            s_evTail = (uint16_t)((s_evTail + 1U) % REC_QUEUE_CAP);
            hasEv = true;
        }
        portEXIT_CRITICAL(&s_mux);

        if (!hasEv) {
            break;
        }

        // Vì REC_PPQN = 500 tại 120 BPM => hiệu thời gian tính bằng mili giây chính là delta-time (ticks)
        uint32_t dtMs = (uint32_t)(ev.timeMs - s_recLastEvMs);
        s_recLastEvMs = ev.timeMs;

        bool ok = appendVlqLocked(dtMs);
        if (ok) {
            if (ev.kind == RecEvKind::NoteOn) {
                uint8_t mn = (uint8_t)(ev.d1 & 0x7FU);
                uint8_t msg[3] = {0x90U, mn, (uint8_t)(ev.d2 & 0x7FU)}; // Note On kênh 1 (0x90)
                ok = appendRecBytesLocked(msg, 3);
                setMidiBit(s_recHeldLo, s_recHeldHi, mn);
                s_recEventCount++;
            } else if (ev.kind == RecEvKind::NoteOff) {
                uint8_t mn = (uint8_t)(ev.d1 & 0x7FU);
                uint8_t msg[3] = {0x80U, mn, 0x00U}; // Note Off kênh 1 (0x80, release velocity = 0)
                ok = appendRecBytesLocked(msg, 3);
                clearMidiBit(s_recHeldLo, s_recHeldHi, mn);
            } else if (ev.kind == RecEvKind::ProgramChange) {
                uint8_t msg[2] = {0xC0U, (uint8_t)(ev.d1 & 0x7FU)}; // Program Change kênh 1 (0xC0)
                ok = appendRecBytesLocked(msg, 2);
            }
        }

        if (!ok) {
            setLastMessage("SD write error");
            ESP_LOGE(TAG, "Write failed during recording");
            s_recording.store(false, std::memory_order_release);
            break;
        }
    }
}

} // namespace

// ============================================================================
// PHƯƠNG THỨC CÔNG KHAI CỦA MidiRecorder (THỰC THI TRÊN CORE 1)
// ============================================================================

void MidiRecorder::begin() {
    if (s_ctrlMutex == NULL) {
        s_ctrlMutex = xSemaphoreCreateMutex();
    }
    if (SdCard.available()) {
        refreshFileList();
    }
}

bool MidiRecorder::startRecording() {
    if (s_ctrlMutex == NULL) {
        begin();
    }
    if (s_ctrlMutex == NULL || xSemaphoreTake(s_ctrlMutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
        return false;
    }

    // Idempotent: nếu đang ghi thì giữ nguyên phiên hiện tại
    if (s_recording.load(std::memory_order_acquire)) {
        xSemaphoreGive(s_ctrlMutex);
        return true;
    }

    // Dừng phát lại nếu đang chạy (chỉ cho phép 1 trong 2 chế độ ghi/phát tại một thời điểm)
    if (s_playing.load(std::memory_order_acquire)) {
        stopPlaybackInternalLocked(NULL);
    }

    // Kiểm tra và tự động mount lại nếu người dùng vừa cắm nóng thẻ microSD
    if (!SdCard.ensureMounted()) {
        setLastMessage("No microSD card");
        ESP_LOGW(TAG, "Cannot start: microSD not available");
        xSemaphoreGive(s_ctrlMutex);
        return false;
    }

    char pathBuf[48];
    char nameBuf[40];
    bool opened = false;
    if (SdCard.lock(1000)) {
        if (chooseNextMidPath(pathBuf, sizeof(pathBuf), nameBuf, sizeof(nameBuf))) {
            s_recFile = SD.open(pathBuf, FILE_WRITE);
            if (s_recFile) {
                // Ghi phần đầu chuẩn SMF Format 0:
                //   [0..13]  Chunk MThd (14B): chữ ký "MThd", độ dài = 6, format = 0, số track = 1, 500 PPQN
                //   [14..21] Header MTrk (8B): chữ ký "MTrk", chiều dài payload = 0 (sẽ seek(18) vá lại lúc stop)
                uint8_t hdr[22];
                memcpy(hdr + 0, "MThd", 4);
                writeBe32(hdr + 4, 6U);
                writeBe16(hdr + 8, 0U);        // Format 0 (đơn track)
                writeBe16(hdr + 10, 1U);       // 1 Track
                writeBe16(hdr + 12, REC_PPQN); // 500 PPQN
                memcpy(hdr + 14, "MTrk", 4);
                writeBe32(hdr + 18, 0U);       // Placeholder chiều dài chunk MTrk, vá lại khi stopRecording()
                if (s_recFile.write(hdr, sizeof(hdr)) == sizeof(hdr)) {
                    opened = true;
                } else {
                    s_recFile.close();
                }
            }
        }
        SdCard.unlock();
    }

    if (!opened) {
        setLastMessage("SD write error");
        ESP_LOGE(TAG, "Failed to create .mid file on microSD");
        xSemaphoreGive(s_ctrlMutex);
        return false;
    }

    // Xóa sạch hàng đợi vòng sự kiện cũ và cập nhật tên tệp đang ghi
    portENTER_CRITICAL(&s_mux);
    s_evHead = 0;
    s_evTail = 0;
    strlcpy(s_curName, nameBuf, sizeof(s_curName));
    snprintf(s_lastMsg, sizeof(s_lastMsg), "REC %s", nameBuf);
    portEXIT_CRITICAL(&s_mux);

    uint32_t now = millis();
    s_recStartMs = now;
    s_recLastEvMs = now;
    s_recLastFlushMs = now;
    s_recOutLen = 0;
    s_recTrackBytes = 0;
    s_recEventCount = 0;
    s_recHeldLo = 0;
    s_recHeldHi = 0;

    // Ghi 2 sự kiện mở đầu tại delta = 0:
    //   1) Meta Set Tempo 120 BPM (0x07A120 = 500,000 us/phách => 1 tick = 1 ms với 500 PPQN)
    //   2) Program Change (0xC0) ứng với nhạc cụ người dùng đang chọn
    uint8_t initTrack[10] = {
        0x00U, 0xFFU, 0x51U, 0x03U, 0x07U, 0xA1U, 0x20U,
        0x00U, 0xC0U, instrumentToGmProgram(Settings::instrument())
    };
    appendRecBytesLocked(initTrack, sizeof(initTrack));

    // Bật cờ recording với memory_order_release để các hook bắt đầu ghi nhận sự kiện
    s_recording.store(true, std::memory_order_release);
    ESP_LOGI(TAG, "Recording SMF -> %s (500 PPQN, inst=%s)",
             pathBuf, AudioEngine::instrumentName(Settings::instrument()));

    xSemaphoreGive(s_ctrlMutex);
    return true;
}

bool MidiRecorder::stopRecording() {
    if (s_ctrlMutex == NULL) {
        return false;
    }
    if (xSemaphoreTake(s_ctrlMutex, pdMS_TO_TICKS(1500)) != pdTRUE) {
        return false;
    }

    if (!s_recording.load(std::memory_order_acquire) && !s_recFile) {
        xSemaphoreGive(s_ctrlMutex);
        return false;
    }

    // Hạ cờ ghi trước để chặn sự kiện mới rồi xả cạn các sự kiện còn tồn trong hàng đợi vòng
    s_recording.store(false, std::memory_order_release);
    drainRecEventsLocked();

    // Tự động chèn NoteOff cho tất cả nốt MIDI còn đánh dấu đang giữ nhằm đảm bảo file .mid không dính nốt
    uint32_t now = millis();
    for (uint8_t n = 0; n < 128U; ++n) {
        if (testMidiBit(s_recHeldLo, s_recHeldHi, n)) {
            uint32_t dt = (uint32_t)(now - s_recLastEvMs);
            s_recLastEvMs = now;
            appendVlqLocked(dt);
            uint8_t msg[3] = {0x80U, (uint8_t)(n & 0x7FU), 0x00U};
            appendRecBytesLocked(msg, 3);
            clearMidiBit(s_recHeldLo, s_recHeldHi, n);
        }
    }

    // Ghi Meta End-of-Track (delta=0, FF 2F 00) và đẩy toàn bộ bộ đệm RAM xuống microSD
    static const uint8_t kEot[4] = {0x00U, 0xFFU, 0x2FU, 0x00U};
    appendRecBytesLocked(kEot, sizeof(kEot));
    flushRecBufferLocked();

    // Quay về offset 18 để vá đúng tổng chiều dài 4-byte Big-Endian của chunk MTrk rồi đóng tệp
    if (SdCard.lock(1500)) {
        if (s_recFile) {
            uint8_t lenBe[4];
            writeBe32(lenBe, s_recTrackBytes);
            s_recFile.seek(18);
            s_recFile.write(lenBe, 4);
            s_recFile.flush();
            s_recFile.close();
        }
        SdCard.unlock();
    }

    char savedName[40];
    portENTER_CRITICAL(&s_mux);
    strlcpy(savedName, s_curName, sizeof(savedName));
    snprintf(s_lastMsg, sizeof(s_lastMsg), "Saved %s", savedName);
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "Saved %s (%lu notes, %lu bytes)",
             savedName, (unsigned long)s_recEventCount,
             (unsigned long)(22UL + s_recTrackBytes));

    // Cập nhật ngay danh sách bản ghi để tệp mới xuất hiện ở vị trí đầu tiên trên UI
    refreshFileListLocked();
    xSemaphoreGive(s_ctrlMutex);
    return true;
}

bool MidiRecorder::toggleRecording() {
    if (isRecording()) {
        stopRecording();
        return false;
    }
    return startRecording();
}

bool MidiRecorder::startPlayback(const char* nameOrPath) {
    if (nameOrPath == NULL || nameOrPath[0] == '\0') {
        return false;
    }
    if (s_ctrlMutex == NULL) {
        begin();
    }
    if (s_ctrlMutex == NULL || xSemaphoreTake(s_ctrlMutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
        return false;
    }

    // Nếu đang ghi âm thì nhả mutex gọi stopRecording() để đóng sạch tệp ghi rồi mới chiếm lại mutex
    if (s_recording.load(std::memory_order_acquire)) {
        xSemaphoreGive(s_ctrlMutex);
        stopRecording();
        if (xSemaphoreTake(s_ctrlMutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
            return false;
        }
    }

    if (s_playing.load(std::memory_order_acquire)) {
        stopPlaybackInternalLocked(NULL);
    }

    if (!SdCard.ensureMounted()) {
        setLastMessage("No microSD card");
        xSemaphoreGive(s_ctrlMutex);
        return false;
    }

    // Chuẩn hóa đường dẫn đầy đủ: chấp nhận tên cơ sở (tự ghép /recordings/) hoặc đường dẫn tuyệt đối
    char fullPath[64];
    const char* baseName = nameOrPath;
    if (nameOrPath[0] == '/') {
        strlcpy(fullPath, nameOrPath, sizeof(fullPath));
        const char* slash = strrchr(nameOrPath, '/');
        if (slash != NULL) baseName = slash + 1;
    } else {
        snprintf(fullPath, sizeof(fullPath), "%s/%s", REC_DIR, nameOrPath);
    }

    // Mở tệp và kiểm tra cấu trúc chuẩn SMF (MThd + dò chunk MTrk đầu tiên)
    bool ok = false;
    uint16_t ppqn = REC_PPQN;
    uint32_t trackEnd = 0;
    uint32_t trackStart = 0;

    if (SdCard.lock(1000)) {
        s_playFile = SD.open(fullPath, FILE_READ);
        if (s_playFile) {
            uint8_t mthd[14];
            if (s_playFile.read(mthd, 14) == 14 && memcmp(mthd, "MThd", 4) == 0) {
                uint32_t hdrLen = readBe32(mthd + 4);
                uint16_t div = readBe16(mthd + 12);
                // Chỉ lấy division kiểu PPQN (bit 15 == 0); bỏ qua chế độ khung hình SMPTE (bit 15 == 1)
                if (div > 0 && (div & 0x8000U) == 0) {
                    ppqn = div;
                }
                // Bỏ qua các byte mở rộng nếu header MThd dài hơn 6 byte chuẩn
                if (hdrLen > 6U) {
                    s_playFile.seek(8U + hdrLen);
                }
                // Dò tuần tự các chunk cho tới khi gặp chunk MTrk đầu tiên có dữ liệu (Format 0 chỉ có 1 track)
                uint8_t chdr[8];
                while (s_playFile.read(chdr, 8) == 8) {
                    uint32_t clen = readBe32(chdr + 4);
                    if (memcmp(chdr, "MTrk", 4) == 0 && clen > 0) {
                        trackStart = (uint32_t)s_playFile.position();
                        trackEnd = trackStart + clen;
                        ok = true;
                        break;
                    }
                    s_playFile.seek((uint32_t)s_playFile.position() + clen);
                }
            }
            if (!ok) {
                s_playFile.close();
            }
        }
        SdCard.unlock();
    }

    if (!ok) {
        setLastMessage("Invalid MIDI file");
        ESP_LOGW(TAG, "Cannot play %s (missing or invalid SMF)", fullPath);
        xSemaphoreGive(s_ctrlMutex);
        return false;
    }

    // Khởi tạo trạng thái bộ đệm đọc 512 B và tham số thời gian phát
    s_playCachePos = 0;
    s_playCacheLen = 0;
    s_playFilePos = trackStart;
    s_playTrackEndPos = trackEnd;
    s_playPpqn = ppqn;
    s_playTempoUs = REC_TEMPO_US;
    s_playRunningStatus = 0;
    s_playStartMs = millis();

    // Xóa sạch mọi bitmask hiển thị & chốt sự kiện của phiên phát trước
    portENTER_CRITICAL(&s_mux);
    s_playHeldMask = 0;
    s_playLastMask = 0;
    s_playMidiLo = 0;
    s_playMidiHi = 0;
    s_playLastMidiLo = 0;
    s_playLastMidiHi = 0;
    s_playHitLatchMask = 0;
    s_playHitLatchMidiLo = 0;
    s_playHitLatchMidiHi = 0;
    strlcpy(s_curName, baseName, sizeof(s_curName));
    snprintf(s_lastMsg, sizeof(s_lastMsg), "Play %s", baseName);
    portEXIT_CRITICAL(&s_mux);

    memset(s_playNoteToKey, 0xFF, sizeof(s_playNoteToKey));
    memset(s_playKeyRefCnt, 0, sizeof(s_playKeyRefCnt));

    // Tắt nốt/LED cũ và đảm bảo hệ thống thức dậy + bật ampli loa trước khi phát
    Audio.allNotesOff();
    Leds.clearAll();
    Power.notifyActivity();
    Power.setAmpEnabled(true);

    // Đọc trước sự kiện đầu tiên; nếu tệp rỗng hoặc chỉ có End-of-Track thì dừng ngay
    if (!playParseNextEvent(s_nextEv) || s_nextEv.endOfTrack) {
        stopPlaybackInternalLocked("Empty MIDI file");
        xSemaphoreGive(s_ctrlMutex);
        return false;
    }

    // Tính mốc thời gian micro giây của sự kiện đầu tiên theo công thức: us = deltaTicks * (tempoUs / ppqn)
    int64_t usPerTick = (int64_t)s_playTempoUs / (int64_t)s_playPpqn;
    if (usPerTick < 1) usPerTick = 1;
    s_playNextEvUs = esp_timer_get_time() + (int64_t)s_nextEv.deltaTicks * usPerTick;

    s_playing.store(true, std::memory_order_release);
    ESP_LOGI(TAG, "Playing %s (PPQN=%u)", fullPath, (unsigned)ppqn);

    xSemaphoreGive(s_ctrlMutex);
    return true;
}

bool MidiRecorder::startPlaybackIndex(uint8_t idx) {
    MidiRecFileInfo info;
    if (!getFileInfo(idx, info)) {
        refreshFileList();
        if (!getFileInfo(idx, info)) {
            setLastMessage("No recordings");
            return false;
        }
    }
    return startPlayback(info.name);
}

bool MidiRecorder::playLatest() {
    refreshFileList();
    if (fileCount() == 0) {
        setLastMessage("No recordings");
        return false;
    }
    return startPlaybackIndex(0);
}

bool MidiRecorder::stopPlayback() {
    if (s_ctrlMutex == NULL) {
        return false;
    }
    if (xSemaphoreTake(s_ctrlMutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
        return false;
    }
    if (!s_playing.load(std::memory_order_acquire)) {
        xSemaphoreGive(s_ctrlMutex);
        return false;
    }
    stopPlaybackInternalLocked("Playback stopped");
    ESP_LOGI(TAG, "Playback stopped");
    xSemaphoreGive(s_ctrlMutex);
    return true;
}

// ============================================================================
// HOOK THU NHẬN SỰ KIỆN NON-BLOCKING (CHỈ ĐẨY VÀO RING BUFFER RAM)
// ============================================================================

void MidiRecorder::onNoteOn(uint8_t midiNote, uint8_t velocity) {
    if (!s_recording.load(std::memory_order_acquire) || midiNote >= 128U) {
        return;
    }
    RecEvent ev = {millis(), RecEvKind::NoteOn, midiNote, velocity};
    portENTER_CRITICAL(&s_mux);
    uint16_t next = (uint16_t)((s_evHead + 1U) % REC_QUEUE_CAP);
    // Nếu ring buffer đầy thì bỏ qua sự kiện mới thay vì chặn luồng quét phím/MIDI
    if (next != s_evTail) {
        s_evRing[s_evHead] = ev;
        s_evHead = next;
    }
    portEXIT_CRITICAL(&s_mux);
}

void MidiRecorder::onNoteOff(uint8_t midiNote) {
    if (!s_recording.load(std::memory_order_acquire) || midiNote >= 128U) {
        return;
    }
    RecEvent ev = {millis(), RecEvKind::NoteOff, midiNote, 0};
    portENTER_CRITICAL(&s_mux);
    uint16_t next = (uint16_t)((s_evHead + 1U) % REC_QUEUE_CAP);
    if (next != s_evTail) {
        s_evRing[s_evHead] = ev;
        s_evHead = next;
    }
    portEXIT_CRITICAL(&s_mux);
}

void MidiRecorder::onAllNotesOff() {
    if (!s_recording.load(std::memory_order_acquire)) {
        return;
    }
    // Phát sinh NoteOff vào ring buffer cho từng nốt đang đánh dấu giữ trong bitmask 128-bit
    uint32_t now = millis();
    for (uint8_t n = 0; n < 128U; ++n) {
        if (testMidiBit(s_recHeldLo, s_recHeldHi, n)) {
            RecEvent ev = {now, RecEvKind::NoteOff, n, 0};
            portENTER_CRITICAL(&s_mux);
            uint16_t next = (uint16_t)((s_evHead + 1U) % REC_QUEUE_CAP);
            if (next != s_evTail) {
                s_evRing[s_evHead] = ev;
                s_evHead = next;
            }
            portEXIT_CRITICAL(&s_mux);
        }
    }
}

void MidiRecorder::onInstrumentChanged(uint8_t inst) {
    if (!s_recording.load(std::memory_order_acquire)) {
        return;
    }
    RecEvent ev = {millis(), RecEvKind::ProgramChange, instrumentToGmProgram(inst), 0};
    portENTER_CRITICAL(&s_mux);
    uint16_t next = (uint16_t)((s_evHead + 1U) % REC_QUEUE_CAP);
    if (next != s_evTail) {
        s_evRing[s_evHead] = ev;
        s_evHead = next;
    }
    portEXIT_CRITICAL(&s_mux);
}

// ============================================================================
// VÒNG BƠM ĐỊNH KỲ TRONG InputTask (CORE 1)
// ============================================================================

void MidiRecorder::tick(uint32_t nowMs) {
    // Nhánh 1: Xả sự kiện MIDI đang ghi từ ring buffer sang s_recOutBuf và flush xuống thẻ SD
    if (s_recording.load(std::memory_order_acquire)) {
        // Dùng timeout = 0 (try-lock) để không bao giờ làm trễ nhịp quét ma trận phím
        if (s_ctrlMutex != NULL && xSemaphoreTake(s_ctrlMutex, 0) == pdTRUE) {
            if (s_recording.load(std::memory_order_acquire)) {
                drainRecEventsLocked();
                // Chỉ ghi xuống microSD khi đủ 1 sector (512 B) hoặc sau 1.5 giây để tối ưu độ bền thẻ
                if (s_recOutLen >= 512U || (s_recOutLen > 0 && (uint32_t)(nowMs - s_recLastFlushMs) >= 1500U)) {
                    flushRecBufferLocked();
                    s_recLastFlushMs = nowMs;
                }
            }
            xSemaphoreGive(s_ctrlMutex);
        }
        return;
    }

    // Nhánh 2: Phát lại luồng SMF (.mid) kèm AudioEngine, USB-MIDI & 37 LED phím có đếm tham chiếu
    if (!s_playing.load(std::memory_order_acquire)) {
        return;
    }
    if (s_ctrlMutex == NULL || xSemaphoreTake(s_ctrlMutex, 0) != pdTRUE) {
        return;
    }

    int64_t nowUs = esp_timer_get_time();
    uint8_t burst = 0;

    // Xử lý mọi sự kiện đã đến hạn (tối đa 32 sự kiện/tick để tránh chiếm CPU quá lâu khi hợp âm dày)
    while (s_playing.load(std::memory_order_acquire) && s_nextEv.valid && nowUs >= s_playNextEvUs && burst < 32) {
        burst++;
        const PendingMidiEvent ev = s_nextEv;

        if (ev.endOfTrack) {
            stopPlaybackInternalLocked("Playback finished");
            ESP_LOGI(TAG, "Playback finished");
            break;
        }

        if (ev.status == 0xFFU) {
            // Cập nhật động tempo bài nhạc khi gặp Meta Event Set Tempo (0x51)
            if (ev.metaType == 0x51U && ev.metaTempoUs > 0) {
                s_playTempoUs = ev.metaTempoUs;
            }
        } else {
            uint8_t hi = (uint8_t)(ev.status & 0xF0U);
            uint8_t ch = (uint8_t)(ev.status & 0x0FU);
            if (hi == 0x90U && ev.d2 > 0) {
                // Sự kiện Note On (velocity > 0), bỏ qua kênh 10 (ch == 9: bộ gõ GM Percussion)
                if (ch != 9U) {
                    uint8_t mn = (uint8_t)(ev.d1 & 0x7FU);
                    uint8_t key = midiNoteToPianoKey(mn);
                    // Nếu nốt này trước đó đang gắn LED ở phím khác (do người dùng vừa đổi octaveShift),
                    // giảm ref-count và nhả sạch phím cũ trước khi gán sang phím mới
                    if (s_playNoteToKey[mn] < NUM_PIANO_KEYS && s_playNoteToKey[mn] != key) {
                        uint8_t oldKey = s_playNoteToKey[mn];
                        if (s_playKeyRefCnt[oldKey] > 0 && --s_playKeyRefCnt[oldKey] == 0) {
                            Leds.keyReleased(oldKey, 240);
                            portENTER_CRITICAL(&s_mux);
                            s_playHeldMask &= ~(1ULL << oldKey);
                            portEXIT_CRITICAL(&s_mux);
                        }
                        s_playNoteToKey[mn] = 0xFFU;
                    }
                    // Gán nốt MIDI vào phím vật lý trong dải 37 phím và tăng bộ đếm tham chiếu LED
                    if (key < NUM_PIANO_KEYS) {
                        if (s_playNoteToKey[mn] == 0xFFU) {
                            s_playNoteToKey[mn] = key;
                            s_playKeyRefCnt[key]++;
                        }
                        Leds.keyHeld(key, COLOR_DEMO);
                    }
                    // Phát đồng thời ra bộ tổng hợp âm thanh nội (Core 0) và cổng USB-MIDI
                    Audio.noteOnMidi(mn, ev.d2);
                    Usb.sendNoteOn(mn, ev.d2);
                    // Cập nhật các bitmask đang giữ, ảnh chụp gần nhất và bộ chốt Hit Latch cho UI
                    portENTER_CRITICAL(&s_mux);
                    if (key < NUM_PIANO_KEYS) {
                        s_playHeldMask |= (1ULL << key);
                        s_playHitLatchMask |= (1ULL << key);
                    }
                    s_playLastMask = s_playHeldMask;
                    setMidiBit(s_playMidiLo, s_playMidiHi, mn);
                    setMidiBit(s_playHitLatchMidiLo, s_playHitLatchMidiHi, mn);
                    s_playLastMidiLo = s_playMidiLo;
                    s_playLastMidiHi = s_playMidiHi;
                    s_playNoteSeq++;
                    portEXIT_CRITICAL(&s_mux);
                    Power.notifyActivity();
                }
            } else if (hi == 0x80U || (hi == 0x90U && ev.d2 == 0)) {
                // Sự kiện Note Off chuẩn (0x80) hoặc Note On với velocity = 0 theo quy ước Running Status
                if (ch != 9U) {
                    uint8_t mn = (uint8_t)(ev.d1 & 0x7FU);
                    Audio.noteOffMidi(mn);
                    Usb.sendNoteOff(mn);
                    // Tra bảng ánh xạ ngược để tắt đúng phím LED mà nốt này đã bật (bất chấp octave đã đổi)
                    uint8_t key = s_playNoteToKey[mn];
                    s_playNoteToKey[mn] = 0xFFU;
                    bool ledOff = false;
                    if (key < NUM_PIANO_KEYS && s_playKeyRefCnt[key] > 0) {
                        if (--s_playKeyRefCnt[key] == 0) {
                            Leds.keyReleased(key, 240);
                            ledOff = true;
                        }
                    }
                    portENTER_CRITICAL(&s_mux);
                    clearMidiBit(s_playMidiLo, s_playMidiHi, mn);
                    if (ledOff) {
                        s_playHeldMask &= ~(1ULL << key);
                    }
                    portEXIT_CRITICAL(&s_mux);
                }
            } else if (hi == 0xC0U) {
                // Giữ nguyên nhạc cụ người dùng đã chọn trên đàn (không để Program Change trong tệp .mid ghi đè)
                ESP_LOGD(TAG, "Ignored SMF Program Change ch=%u prog=%u",
                         (unsigned)(ev.status & 0x0FU), (unsigned)ev.d1);
            }
        }

        // Giải mã trước sự kiện kế tiếp từ bộ đệm luồng 512 byte
        if (!playParseNextEvent(s_nextEv)) {
            stopPlaybackInternalLocked("Playback finished");
            ESP_LOGI(TAG, "Playback finished (EOF)");
            break;
        }

        // Cộng dồn delta-time theo tempo hiện hành để không bị trượt nhịp tích lũy
        int64_t usPerTick = (int64_t)s_playTempoUs / (int64_t)s_playPpqn;
        if (usPerTick < 1) usPerTick = 1;
        s_playNextEvUs += (int64_t)s_nextEv.deltaTicks * usPerTick;
        // Chống dồn nhịp (catch-up burst) nếu thẻ microSD bị trễ đọc quá 250 ms
        if ((nowUs - s_playNextEvUs) > 250000LL) {
            s_playNextEvUs = nowUs;
        }
    }

    xSemaphoreGive(s_ctrlMutex);
}

// ============================================================================
// HÀM TRUY VẤN TRẠNG THÁI, CHỐT SỰ KIỆN & LIỆT KÊ BẢN GHI (THREAD-SAFE)
// ============================================================================

bool MidiRecorder::isRecording() const {
    return s_recording.load(std::memory_order_acquire);
}

bool MidiRecorder::isPlaying() const {
    return s_playing.load(std::memory_order_acquire);
}

uint64_t MidiRecorder::playHeldMask() const {
    uint64_t m = 0;
    portENTER_CRITICAL(&s_mux);
    m = s_playHeldMask;
    portEXIT_CRITICAL(&s_mux);
    return m;
}

void MidiRecorder::getStatus(MidiRecStatus& out) const {
    bool rec = s_recording.load(std::memory_order_acquire);
    bool ply = s_playing.load(std::memory_order_acquire);
    out.recording = rec;
    out.playing = ply;
    out.elapsedMs = rec ? (uint32_t)(millis() - s_recStartMs)
                        : (ply ? (uint32_t)(millis() - s_playStartMs) : 0U);
    out.eventCount = s_recEventCount;
    out.fileBytes = 22U + s_recTrackBytes + (uint32_t)s_recOutLen;
    // Sao chép nhất quán toàn bộ bitmask và chuỗi thông báo dưới spinlock s_mux
    portENTER_CRITICAL(&s_mux);
    out.playHeldMask = s_playHeldMask;
    out.playLastMask = s_playLastMask;
    out.playMidiLo = s_playMidiLo;
    out.playMidiHi = s_playMidiHi;
    out.playLastMidiLo = s_playLastMidiLo;
    out.playLastMidiHi = s_playLastMidiHi;
    out.playNoteSeq = s_playNoteSeq;
    strlcpy(out.fileName, s_curName, sizeof(out.fileName));
    strlcpy(out.lastMessage, s_lastMsg, sizeof(out.lastMessage));
    portEXIT_CRITICAL(&s_mux);
}

bool MidiRecorder::consumePlayHits(uint64_t& keyMaskOut, uint64_t& midiLoOut, uint64_t& midiHiOut) {
    // Đọc và xóa nguyên tử các thanh ghi chốt sự kiện vừa phát kể từ khung hình UI trước
    portENTER_CRITICAL(&s_mux);
    keyMaskOut = s_playHitLatchMask;
    midiLoOut = s_playHitLatchMidiLo;
    midiHiOut = s_playHitLatchMidiHi;
    s_playHitLatchMask = 0;
    s_playHitLatchMidiLo = 0;
    s_playHitLatchMidiHi = 0;
    portEXIT_CRITICAL(&s_mux);
    return (keyMaskOut != 0ULL) || (midiLoOut != 0ULL) || (midiHiOut != 0ULL);
}

uint8_t MidiRecorder::refreshFileList() {
    if (s_ctrlMutex == NULL) {
        begin();
    }
    if (!SdCard.ensureMounted()) {
        portENTER_CRITICAL(&s_mux);
        s_fileCount = 0;
        portEXIT_CRITICAL(&s_mux);
        return 0;
    }
    if (s_ctrlMutex != NULL && xSemaphoreTake(s_ctrlMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
        refreshFileListLocked();
        xSemaphoreGive(s_ctrlMutex);
    }
    return fileCount();
}

uint8_t MidiRecorder::fileCount() const {
    uint8_t c = 0;
    portENTER_CRITICAL(&s_mux);
    c = s_fileCount;
    portEXIT_CRITICAL(&s_mux);
    return c;
}

bool MidiRecorder::getFileInfo(uint8_t idx, MidiRecFileInfo& out) const {
    bool ok = false;
    portENTER_CRITICAL(&s_mux);
    if (idx < s_fileCount) {
        out = s_files[idx];
        ok = true;
    }
    portEXIT_CRITICAL(&s_mux);
    return ok;
}

void MidiRecorder::listFiles(Stream& io) {
    if (!SdCard.ensureMounted()) {
        io.println("microSD: NOT MOUNTED");
        return;
    }
    io.printf("microSD: %llu MiB total | %llu MiB used\n",
              (unsigned long long)(SdCard.capacityBytes() / (1024ULL * 1024ULL)),
              (unsigned long long)(SdCard.usedBytes() / (1024ULL * 1024ULL)));
    uint8_t cnt = refreshFileList();
    if (cnt == 0) {
        io.println("No .mid recordings in /recordings yet.");
        return;
    }
    io.println("MIDI Recordings (/recordings):");
    for (uint8_t i = 0; i < cnt; ++i) {
        MidiRecFileInfo info;
        if (getFileInfo(i, info)) {
            io.printf("  [%u] %s  (%lu bytes)\n", (unsigned)i, info.name, (unsigned long)info.sizeBytes);
        }
    }
    io.println("Use 'PLAY <index>' or 'PLAY <filename>' to play back with LEDs.");
}
