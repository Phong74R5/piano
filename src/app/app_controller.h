/**
 * @file app_controller.h
 * @brief Bộ điều khiển trạng thái trung tâm của ứng dụng đàn piano (AppController).
 *
 * Vai trò chính:
 * - Hợp nhất mọi nguồn đầu vào nốt nhạc và lệnh điều khiển: ma trận 37 phím vật lý,
 *   sự kiện MIDI từ USB/BLE, và lệnh thay đổi chế độ/bài hát từ UI/CLI/MQTT.
 * - Điều phối đầu ra đồng bộ tới Audio Engine (I2S), USB-MIDI Out, dải 37 LED phím
 *   và xuất bản bản chụp trạng thái (AppSnapshot) cho giao diện LCD.
 * - Thực thi máy trạng thái 3 chế độ chơi: FreePlay, Practice (tập theo đèn) và Demo (tự phát).
 *
 * Mô hình đa luồng FreeRTOS (Single-Writer / Multi-Reader):
 * - Writer duy nhất: InputTask (Core 1) chạy onInput() và tick() cập nhật trạng thái làm việc.
 * - Giao tiếp từ các task khác (UiTask, UsbTask, BleMidi, NetTask): gửi lệnh bất đồng bộ,
 *   không chặn qua hàng đợi FreeRTOS bằng postCommand().
 * - Đọc trạng thái an toàn: UiTask/LedTask đọc bản sao nhất quán qua getSnapshot() và
 *   rút chốt sự kiện đánh nốt (sticky hit latch) qua consumeHits() dưới spinlock ngắn.
 */

#pragma once

#include <stdint.h>
#include "drivers/key_matrix.h"

// ============================================================================
// CÁC CHẾ ĐỘ CHƠI & LỆNH ĐIỀU KHIỂN BẤT ĐỒNG BỘ
// ============================================================================

/**
 * @brief Ba chế độ vận hành chính của đàn piano.
 */
enum class PlayMode : uint8_t {
    FreePlay = 0, // Chơi tự do 37 phím (hỗ trợ dịch quãng tám & màu LED theo nhạc cụ)
    Practice = 1, // Tập đàn theo LED chỉ dẫn xanh lá; chỉ tiến nốt khi bấm đúng phím mục tiêu
    Demo = 2      // Tự động phát bài hát mẫu theo BPM (dừng sẵn sàng cho tới khi nhấn SEL)
};

/**
 * @brief Phân loại lệnh gửi vào hàng đợi bất đồng bộ của AppController.
 */
enum class AppCmdType : uint8_t {
    SetMode,     // Chuyển chế độ chơi (arg = 0..2 tương ứng PlayMode)
    SelectSong,  // Chọn bài hát mẫu mới (arg = 0..SONG_COUNT-1) và đặt lại trạng thái
    Restart,     // Khởi động lại bài đang tập/phát từ đầu
    TogglePause, // Phát / Tạm dừng (hoặc phát lại từ đầu nếu đã kết thúc) trong chế độ Demo
    Panic,       // Tắt khẩn cấp mọi nốt đang kêu (All Notes Off) để xử lý nốt kẹt
    MidiNoteOn,  // Nhận nốt MIDI bật từ nguồn ngoài USB/BLE (arg = 0..127, vel = 0..127)
    MidiNoteOff  // Nhận nốt MIDI tắt từ nguồn ngoài USB/BLE (arg = 0..127)
};

/**
 * @brief Gói lệnh truyền qua hàng đợi FreeRTOS (s_cmdQueue) sang InputTask.
 */
struct AppCmd {
    AppCmdType type; // Loại lệnh cần thực thi
    uint8_t arg;     // Tham số chính: chỉ số mode, chỉ số bài hát, hoặc mã nốt MIDI (0..127)
    uint8_t vel;     // Lực nhấn MIDI velocity (0..127; chỉ dùng cho MidiNoteOn, 0 = dùng mặc định)
};

// ============================================================================
// BẢN CHỤP TRẠNG THÁI CHIA SẺ (SNAPSHOT) CHO UI & LED
// ============================================================================

/**
 * @brief Bản chụp trạng thái nhất quán (immutable copy) của ứng dụng tại một thời điểm.
 *
 * Được sao chép nguyên khối từ InputTask sang UiTask thông qua getSnapshot() dưới spinlock,
 * tránh tình trạng dữ liệu bị xé (torn read) giữa các trường liên quan.
 */
struct AppSnapshot {
    uint32_t version;    // Số phiên bản tăng dần mỗi lần publish (UI so sánh để tránh vẽ lại thừa)
    PlayMode mode;       // Chế độ chơi hiện tại
    uint8_t song;        // Chỉ số bài hát mẫu đang chọn (0..SONG_COUNT-1)
    uint64_t heldMask;   // Bitmask 37 phím hiển thị đang giữ (bit k: phím vật lý OR MIDI trong dải)
    uint64_t lastHitMask;// Bản chụp heldMask tại thời điểm đánh nốt (Note-On) gần nhất
    uint64_t midiHeldLo; // Bitmask 64 nốt MIDI thấp (0..63) đang giữ (vật lý đã dịch quãng + MIDI ngoài)
    uint64_t midiHeldHi; // Bitmask 64 nốt MIDI cao (64..127) đang giữ (bit 0 ứng với nốt MIDI 64)
    uint64_t midiLastLo; // Bản chụp 64 nốt MIDI thấp tại sự kiện Note-On gần nhất
    uint64_t midiLastHi; // Bản chụp 64 nốt MIDI cao tại sự kiện Note-On gần nhất
    uint32_t noteSeq;    // Bộ đếm tăng mỗi khi có sự kiện đánh nốt mới (bắt được cả nốt đánh lặp lại)
    uint16_t pos;        // Vị trí tiến độ hiện tại (Practice: số nốt đã bấm đúng; Demo: chỉ số bước)
    uint16_t total;      // Tổng độ dài bài (Practice: tổng nốt chơi được; Demo: tổng bước gồm dấu lặng)
    int8_t currentKey;   // Phím mục tiêu (Practice) hoặc phím đang phát (Demo), -1 nếu nghỉ/xong
    int8_t nextKeys[4];  // Hàng đợi xem trước tối đa 4 nốt chơi được kế tiếp (bỏ qua N_REST)
    uint8_t nextCount;   // Số phần tử hợp lệ trong mảng nextKeys[] (0..4)
    uint16_t correct;    // Số lần bấm đúng trong phiên Practice hiện tại
    uint16_t wrong;      // Số lần bấm sai trong phiên Practice hiện tại
    bool finished;       // true khi đã hoàn thành toàn bộ bài hát (Practice/Demo)
    bool paused;         // true khi chế độ Demo đang ở trạng thái sẵn sàng hoặc tạm dừng
    bool started;        // true khi chế độ Demo đã bắt đầu phát ít nhất một bước nốt
    int8_t lastWrongKey; // Chỉ số phím bấm sai gần nhất trong Practice (-1 nếu chưa sai)
    uint32_t lastWrongMs;// Mốc thời gian millis() của lần bấm sai gần nhất (để UI hiển thị cảnh báo)
};

// ============================================================================
// LỚP ĐIỀU KHIỂN ỨNG DỤNG TRUNG TÂM
// ============================================================================

class AppController {
public:
    /**
     * @brief Khởi tạo hàng đợi lệnh và trạng thái ban đầu của ứng dụng.
     *
     * Gọi một lần trong setup() trước khi tạo InputTask. Chế độ Demo khởi đầu ở trạng thái
     * dừng sẵn sàng (không tự phát khi bật máy).
     *
     * @param m    Chế độ chơi ban đầu (đọc từ Settings).
     * @param song Chỉ số bài hát mẫu ban đầu (đọc từ Settings).
     */
    void begin(PlayMode m, uint8_t song);

    /**
     * @brief Gửi lệnh điều khiển hoặc sự kiện MIDI vào hàng đợi (không chặn, thread-safe).
     *
     * Có thể gọi an toàn từ mọi FreeRTOS task (UiTask, UsbTask, BleMidi, NetTask).
     *
     * @param cmd Gói lệnh cần đưa vào hàng đợi.
     * @return true nếu đưa vào hàng đợi thành công; false nếu hàng đợi chưa tạo hoặc đã đầy.
     */
    bool postCommand(const AppCmd& cmd); // Không chặn, có thể gọi từ bất kỳ task nào

    /**
     * @brief Xử lý sự kiện nhấn/nhả phím đàn vật lý (KeyDown/KeyUp).
     *
     * Chỉ được gọi từ InputTask (Core 1) thông qua callback của KeyMatrix.
     *
     * @param ev Sự kiện phím đàn đã qua chống dội.
     */
    void onInput(const InputEvent& ev);  // Chỉ xử lý phím đàn trong Input Task

    /**
     * @brief Xả toàn bộ lệnh trong hàng đợi và cập nhật bộ định thời chế độ Demo.
     *
     * Chạy định kỳ trong InputTask (Core 1) mỗi INPUT_MIDI_TICK_MS (2 ms) khi Active.
     *
     * @param nowMs Thời điểm hiện tại (millis()).
     */
    void tick(uint32_t nowMs);           // Chạy trong Input Task mỗi 2 ms

    /**
     * @brief Đọc bản chụp trạng thái mới nhất (thread-safe, không chặn).
     *
     * Có thể gọi từ bất kỳ task nào (UiTask, LedTask, NetTask).
     *
     * @param out Tham chiếu nhận bản sao toàn bộ AppSnapshot hiện tại.
     */
    void getSnapshot(AppSnapshot& out) const;

    /**
     * @brief Lấy và xóa nguyên tử (read-and-clear) bộ chốt sự kiện đánh nốt (sticky hit latch).
     *
     * Tích lũy (OR) tất cả các phím 37-bit và nốt MIDI 128-bit đã xảy ra Note-On kể từ
     * lần đọc trước, bảo đảm khung hình LCD (~30 FPS) không bao giờ bỏ sót những cú đánh
     * nốt cực nhanh (thời gian giữ phím nhỏ hơn 30 ms). Thread-safe dưới spinlock.
     *
     * @param keyMaskOut Nhận bitmask 37 phím hiển thị vừa được đánh.
     * @param midiLoOut  Nhận bitmask 64 nốt MIDI thấp (0..63) vừa được đánh.
     * @param midiHiOut  Nhận bitmask 64 nốt MIDI cao (64..127) vừa được đánh.
     * @return true nếu có ít nhất một phím hoặc nốt MIDI vừa được chốt.
     */
    bool consumeHits(uint64_t& keyMaskOut, uint64_t& midiLoOut, uint64_t& midiHiOut);
};

/// Thể hiện toàn cục duy nhất của bộ điều khiển ứng dụng.
extern AppController App;
