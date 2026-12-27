#pragma once

// ============================================================================
// midi_recorder.h — Trình ghi âm & phát lại Standard MIDI File (SMF Format 0)
// ============================================================================
// Vai trò module:
//   - Ghi lại diễn tấu phím đàn thành tập tin chuẩn SMF Format 0 (.mid) lưu trong
//     thư mục /recordings/ trên thẻ microSD với độ phân giải 500 PPQN tại tempo
//     cố định 120 BPM (500,000 us/phách => 1 tick = 1 ms chính xác).
//   - Đọc luồng và phát lại tập tin .mid từ microSD bằng bộ đệm đọc 512 byte,
//     đồng thời phát âm thanh qua AudioEngine (Core 0), xuất USB-MIDI và điều
//     khiển sáng/tắt 37 LED phím đàn có đếm tham chiếu (128 nốt -> 37 phím).
//
// Ranh giới lõi CPU & mô hình đồng bộ:
//   - Mọi thao tác I/O microSD (tạo file, flush bộ đệm ghi, đọc luồng phát, quét
//     thư mục) chỉ thực thi trên Core 1 (chủ yếu trong InputTask::tick() và các
//     lệnh điều khiển từ UiTask/UsbTask), tuyệt đối không chạy trên Core 0.
//   - Các hook ghi nhận sự kiện (onNoteOn/Off, onAllNotesOff, onInstrumentChanged)
//     hoàn toàn non-blocking: chỉ ghi vào ring buffer RAM dưới spinlock ngắn,
//     không bao giờ chạm trực tiếp bus SPI/SD.
//   - Thứ tự khóa chuẩn chống deadlock: s_ctrlMutex -> SdCard.lock() (còn spinlock
//     s_mux chỉ bọc thao tác sao chép biến RAM siêu ngắn, không bao giờ gọi I/O).
// ============================================================================

#include <stddef.h>
#include <stdint.h>

// Số lượng tập tin .mid tối đa lưu trong bộ đệm danh sách hiển thị UI (sắp xếp mới nhất trước)
static const uint8_t MIDI_REC_MAX_FILES = 16;

/**
 * @brief Thông tin tóm tắt của một bản ghi .mid nằm trong /recordings/.
 */
struct MidiRecFileInfo {
    char name[36];      // Tên tập tin cơ sở (không bao gồm tiền tố "/recordings/")
    uint32_t sizeBytes; // Kích thước tập tin trên thẻ nhớ (byte)
};

/**
 * @brief Ảnh chụp nhanh (snapshot) trạng thái ghi/phát MIDI dùng cho LCD và lệnh USB-CDC.
 */
struct MidiRecStatus {
    bool recording;          // true nếu đang ghi âm vào thẻ microSD
    bool playing;            // true nếu đang phát lại một tệp .mid
    uint32_t elapsedMs;      // Thời lượng đã ghi hoặc đã phát kể từ lúc bắt đầu (ms)
    uint32_t eventCount;     // Số sự kiện NoteOn đã mã hóa trong phiên ghi hiện tại
    uint32_t fileBytes;      // Ước lượng dung lượng tệp .mid đang ghi (22B header + track + đệm RAM)
    uint64_t playHeldMask;   // Bitmask 37 phím vật lý (bit 0..36) đang giữ khi phát lại
    uint64_t playLastMask;   // Bitmask 37 phím tại thời điểm nốt NoteOn gần nhất được phát
    uint64_t playMidiLo;     // Bitmask các nốt MIDI 0..63 hiện đang kêu trong phiên phát lại
    uint64_t playMidiHi;     // Bitmask các nốt MIDI 64..127 hiện đang kêu trong phiên phát lại
    uint64_t playLastMidiLo; // Bitmask MIDI 0..63 tại thời điểm phát NoteOn gần nhất
    uint64_t playLastMidiHi; // Bitmask MIDI 64..127 tại thời điểm phát NoteOn gần nhất
    uint32_t playNoteSeq;    // Bộ đếm tăng đơn điệu mỗi khi có NoteOn mới (giúp UI nhận diện cập nhật)
    char fileName[40];       // Tên tệp .mid đang ghi hoặc đang phát
    char lastMessage[48];    // Thông báo trạng thái/lỗi gần nhất hiển thị lên giao diện
};

/**
 * @brief Lớp quản lý toàn bộ chu trình ghi âm, phát lại và liệt kê tệp SMF (.mid).
 */
class MidiRecorder {
public:
    /**
     * @brief Khởi tạo mutex điều khiển nội bộ và quét trước danh sách tệp nếu microSD đã sẵn sàng.
     */
    void begin();

    // ------------------------------------------------------------------------
    // Nhóm điều khiển ghi âm (SMF Format 0: 500 PPQN @ 120 BPM => 1 tick = 1 ms)
    // ------------------------------------------------------------------------

    /**
     * @brief Bắt đầu phiên ghi âm mới vào /recordings/ (tự đặt tên theo RTC hoặc số thứ tự).
     * @return true nếu mở tệp và ghi header 22 byte thành công; false nếu thiếu thẻ hoặc lỗi ghi.
     * @note Tự động dừng playback nếu đang phát lại trước khi mở tệp ghi mới.
     */
    bool startRecording();

    /**
     * @brief Kết thúc phiên ghi: xả đệm, tự nhả nốt còn dính, ghi End-of-Track và vá chiều dài MTrk.
     * @return true nếu hoàn tất đóng tệp và cập nhật lại danh sách bản ghi.
     */
    bool stopRecording();

    /**
     * @brief Đảo nhanh trạng thái ghi âm (đang ghi -> dừng và trả false; đang dừng -> bắt đầu).
     * @return true nếu đang ở trạng thái ghi sau khi gọi; false nếu đã dừng hoặc khởi tạo lỗi.
     */
    bool toggleRecording();

    // ------------------------------------------------------------------------
    // Nhóm điều khiển phát lại tệp .mid (kèm phát âm thanh, USB-MIDI & 37 LED phím)
    // ------------------------------------------------------------------------

    /**
     * @brief Mở và phát lại một tệp .mid theo tên tệp cơ sở hoặc đường dẫn đầy đủ trên microSD.
     * @param nameOrPath Tên tệp trong /recordings/ (vd: "REC_0001.mid") hoặc đường dẫn bắt đầu bằng '/'.
     * @return true nếu đọc header MThd/MTrk hợp lệ và lên lịch sự kiện đầu tiên thành công.
     */
    bool startPlayback(const char* nameOrPath);

    /**
     * @brief Phát lại tệp .mid theo chỉ số [0..fileCount()-1] trong danh sách đã sắp xếp.
     * @param idx Chỉ số bản ghi (0 = bản ghi mới nhất).
     * @return true nếu tìm thấy chỉ số hợp lệ và phát thành công.
     */
    bool startPlaybackIndex(uint8_t idx);

    /**
     * @brief Quét lại thư mục /recordings/ và phát ngay bản ghi mới nhất (chỉ số 0).
     * @return true nếu có ít nhất một tệp hợp lệ và bắt đầu phát thành công.
     */
    bool playLatest();

    /**
     * @brief Dừng phiên phát lại hiện hành, nhả toàn bộ nốt đang kêu/LED và đóng tệp microSD.
     * @return true nếu đang phát và đã dừng thành công.
     */
    bool stopPlayback();

    // ------------------------------------------------------------------------
    // Hook nhận sự kiện nốt nhạc chuẩn MIDI 0..127 (non-blocking, không chạm SD)
    // ------------------------------------------------------------------------

    /** @brief Ghi nhận sự kiện nhấn nốt (MIDI 0..127, velocity 0..127) vào ring buffer RAM. */
    void onNoteOn(uint8_t midiNote, uint8_t velocity);

    /** @brief Ghi nhận sự kiện nhả nốt (MIDI 0..127) vào ring buffer RAM. */
    void onNoteOff(uint8_t midiNote);

    /** @brief Đẩy lệnh NoteOff cho mọi nốt còn đang đánh dấu giữ khi có sự kiện AllNotesOff. */
    void onAllNotesOff();

    /** @brief Ghi nhận sự kiện đổi nhạc cụ (ánh xạ sang mã General MIDI Program Change). */
    void onInstrumentChanged(uint8_t inst);

    // ------------------------------------------------------------------------
    // Vòng bơm định kỳ & truy vấn trạng thái (gọi từ Core 1)
    // ------------------------------------------------------------------------

    /**
     * @brief Hàm tick định kỳ gọi trong InputTask (Core 1).
     * @param nowMs Thời gian hệ thống hiện tại tính bằng mili giây (millis()).
     * @details Khi ghi: xả ring buffer và mã hóa VLQ ra đệm 1 KiB, flush xuống SD khi >= 512 B hoặc 1.5 s.
     *          Khi phát: kiểm tra hạn micro giây và phát tối đa 32 sự kiện MIDI đến hạn mỗi lần gọi.
     */
    void tick(uint32_t nowMs);

    /** @brief Kiểm tra trạng thái đang ghi âm (atomic acquire). */
    bool isRecording() const;

    /** @brief Kiểm tra trạng thái đang phát lại tệp .mid (atomic acquire). */
    bool isPlaying() const;

    /** @brief Lấy bitmask 37 phím vật lý đang giữ trong lúc phát lại (thread-safe). */
    uint64_t playHeldMask() const;

    /** @brief Sao chép toàn bộ trạng thái ghi/phát hiện tại vào cấu trúc MidiRecStatus (thread-safe). */
    void getStatus(MidiRecStatus& out) const;

    /**
     * @brief Đọc và xóa chốt (latch) tất cả phím/nốt vừa phát từ tệp .mid kể từ lần đọc trước.
     * @param keyMaskOut Nhận bitmask các phím 0..36 vừa được kích hoạt.
     * @param midiLoOut  Nhận bitmask các nốt MIDI 0..63 vừa được kích hoạt.
     * @param midiHiOut  Nhận bitmask các nốt MIDI 64..127 vừa được kích hoạt.
     * @return true nếu có ít nhất một nốt mới được chốt kể từ lần gọi trước.
     * @note Giúp giao diện LCD (~33 FPS) không bỏ sót các nốt đánh cực ngắn (staccato).
     */
    bool consumePlayHits(uint64_t& keyMaskOut, uint64_t& midiLoOut, uint64_t& midiHiOut);

    // ------------------------------------------------------------------------
    // Quản lý danh sách bản ghi .mid trong /recordings/
    // ------------------------------------------------------------------------

    /**
     * @brief Quét lại thư mục /recordings/ trên microSD và sắp xếp tên giảm dần (mới nhất trước).
     * @return Số tệp .mid hợp lệ tìm được (tối đa MIDI_REC_MAX_FILES = 16).
     */
    uint8_t refreshFileList();

    /** @brief Trả về số lượng tệp .mid hiện có trong bộ đệm danh sách (thread-safe). */
    uint8_t fileCount() const;

    /**
     * @brief Lấy thông tin tên và kích thước của bản ghi tại chỉ số idx [0..fileCount()-1].
     * @return true nếu idx hợp lệ; false nếu vượt quá số lượng tệp hiện có.
     */
    bool getFileInfo(uint8_t idx, MidiRecFileInfo& out) const;

    /**
     * @brief In thông tin dung lượng microSD và liệt kê danh sách tệp .mid ra luồng Stream (USB-CDC).
     */
    void listFiles(class Stream& io);
};

extern MidiRecorder MidiRec;
