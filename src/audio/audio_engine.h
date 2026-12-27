#pragma once

// ============================================================================
// audio_engine.h — Bộ tổng hợp âm thanh đa âm thời gian thực (Core 0 DSP)
// ============================================================================
// Vai trò module:
//   - Tổng hợp âm thanh đa âm (MAX_POLYPHONY = 8 voice) cho 6 nhạc cụ độc lập
//     bằng kỹ thuật Wavetable (512 mẫu Q15) kết hợp điều biến pha FM, bộ lọc
//     thông thấp 2 cực biến thiên theo bao biên độ và tiếng xung kích đầu nốt.
//   - Hậu kỳ Stereo Hall Reverb kiểu Schroeder chạy ở nửa tần số mẫu 22.05 kHz,
//     bộ gõ nhịp Metronome chuẩn mẫu (sample-accurate), bộ giới hạn đỉnh mượt
//     (Peak Limiter) và nén mềm bậc 3 (Soft-Clipper).
//   - Xuất luồng PCM stereo 16-bit @ 44.1 kHz qua ngoại vi I2S0 DMA (8 đệm x
//     128 khung) tới bộ giải mã DAC ngoài PCM5102A (BCLK/LRC/DIN).
//
// Ranh giới lõi CPU & mô hình đồng bộ (Core 0 vs Core 1):
//   - AudioTask chạy chuyên biệt trên Core 0 (AUDIO_TASK_CORE = 0, độ ưu tiên
//     AUDIO_TASK_PRIO = 18 — thấp hơn stack BLE 19-20 để tránh nghẽn Bluetooth).
//   - Tất cả hàm công khai (noteOn/Off, setVolume, setInstrument, setSustain,
//     setMetronome, setSuspended, ...) đều an toàn khi gọi từ Core 1 (InputTask,
//     UiTask, UsbTask, PowerTask) theo cơ chế lock-free:
//       * Sự kiện nốt/pedal truyền qua FreeRTOS queue (gửi non-blocking, timeout=0).
//       * Tham số cấu hình & chỉ số đo truyền qua biến std::atomic.
//   - Không sử dụng mutex khóa chéo với vòng DSP để đảm bảo không bao giờ gây
//     đói dữ liệu (underrun) trên I2S DMA.
// ============================================================================

#include <stdint.h>
#include "core/config.h"

/**
 * @brief Danh sách 6 nhạc cụ tích hợp sẵn trong bộ tổng hợp âm thanh.
 * @note  Thứ tự chỉ số (0..5) khớp với mảng tên hiển thị, hệ số reverb và
 *        bảng ánh xạ sang mã chương trình General MIDI khi ghi tệp .mid.
 */
enum class Instrument : uint8_t {
    GrandPiano = 0,    // Đại dương cầm 3 dây + lọc 2 cực + tiếng búa nỉ
    ElectricPiano = 1, // Piano điện thanh rung: FM 1:1 + chuông tine 7:1 + tremolo stereo
    PipeOrgan = 2,     // Đàn ống Drawbar + sub-octave 16' + chorus + rotary LFO
    NylonGuitar = 3,   // Đàn dây nilon: lọc 2 cực tắt nhanh + tiếng móng gảy
    WarmStrings = 4,   // Dàn dây kéo giao hưởng: 3 dao động detune ±7 cent, attack chậm
    MusicBox = 5,      // Hộp nhạc / Celesta: chuông FM 3:1 + hài lệch 4.02x
    Count = 6          // Tổng số nhạc cụ hợp lệ (dùng làm biên kiểm tra)
};

/**
 * @brief Loại lệnh điều khiển giọng đàn gửi từ Core 1 sang AudioTask (Core 0).
 */
enum class AudioCmdType : uint8_t {
    NoteOn,    // Kích hoạt (hoặc retrigger) một nốt MIDI với vận tốc cho trước
    NoteOff,   // Nhả phím: chuyển voice sang release hoặc sustained nếu đang bật pedal ảo
    AllOff,    // Nhả khẩn cấp toàn bộ voice đang phát (bỏ qua trạng thái sustain)
    SustainOff // Giải phóng đồng loạt các voice đang giữ bởi pedal vang ảo
};

/**
 * @brief Bản tin lệnh đẩy qua hàng đợi FreeRTOS s_cmdQueue (kích thước gọn 3 byte).
 */
struct AudioCmd {
    AudioCmdType type; // Loại thao tác âm thanh cần thực thi trên Core 0
    uint8_t note;      // Nốt MIDI chuẩn 0..127 (C3 = 48 .. C6 = 84)
    uint8_t velocity;  // Lực nhấn 0..127 (ảnh hưởng âm lượng, độ mở filter và độ sâu FM)
};

/**
 * @brief Lớp quản lý toàn bộ đường ống tổng hợp DSP và phát I2S DMA.
 */
class AudioEngine {
public:
    /**
     * @brief Khởi tạo toàn bộ tài nguyên âm thanh và kích hoạt luồng DSP trên Core 0.
     * @details Dựng 5 bảng wavetable 512 mẫu, xóa bộ đệm reverb, tạo hàng đợi lệnh,
     *          cài đặt driver I2S0 Master TX (44.1 kHz, 16-bit stereo) cho PCM5102A
     *          và tạo AudioTask ghim cố định trên Core 0.
     * @return true nếu khởi tạo thành công toàn bộ, false nếu lỗi cấp phát/I2S.
     */
    bool begin();

    /**
     * @brief Phát nốt theo đúng cao độ MIDI 0..127 (không cộng thêm dịch quãng tám).
     * @param midiNote Số nốt MIDI chuẩn [0..127].
     * @param velocity Lực đánh [0..127], mặc định KEY_VELOCITY.
     * @return true nếu lệnh được đẩy thành công vào hàng đợi (non-blocking).
     * @note Tự động đánh thức AudioTask nếu đang ở trạng thái sleep/suspended và
     *       chuyển tiếp sự kiện sang MidiRecorder khi đang ghi âm.
     */
    bool noteOnMidi(uint8_t midiNote, uint8_t velocity = KEY_VELOCITY);

    /**
     * @brief Gửi lệnh nhả nốt theo cao độ MIDI 0..127 (non-blocking).
     * @param midiNote Số nốt MIDI chuẩn [0..127].
     * @return true nếu đẩy lệnh thành công vào hàng đợi.
     */
    bool noteOffMidi(uint8_t midiNote);

    /**
     * @brief Phát nốt theo chỉ số phím vật lý trên bàn phím 37 phím (0..36 -> C3..C6).
     * @param key      Chỉ số phím [0..NUM_PIANO_KEYS - 1], ánh xạ cố định vào MIDI 48..84.
     * @param velocity Lực đánh [0..127].
     * @return true nếu hợp lệ và đẩy lệnh thành công.
     */
    bool noteOn(uint8_t key, uint8_t velocity = KEY_VELOCITY);

    /**
     * @brief Nhả nốt theo chỉ số phím vật lý 0..36 (ánh xạ cố định vào MIDI 48..84).
     * @param key Chỉ số phím [0..NUM_PIANO_KEYS - 1].
     * @return true nếu hợp lệ và đẩy lệnh thành công.
     */
    bool noteOff(uint8_t key);

    /**
     * @brief Đưa tất cả voice đang hoạt động (kể cả đang sustain) vào pha tắt tiếng (release).
     * @note Non-blocking; đồng thời báo cho MidiRecorder nếu đang ghi âm để tránh dính nốt.
     */
    void allNotesOff();

    /**
     * @brief Đặt âm lượng tổng [VOL_MIN..VOL_MAX] (%).
     * @note Áp dụng đường cong bình phương (vol^2) và làm mượt một cực trong renderBlock.
     */
    void setVolume(uint8_t pct);

    /**
     * @brief Chọn nhạc cụ hiện hành [0..Instrument::Count - 1].
     * @note Áp dụng cho các nốt mới kích hoạt sau đó; ghi nhận Program Change nếu đang thu MIDI.
     */
    void setInstrument(uint8_t idx);

    /** @brief Lấy chỉ số nhạc cụ hiện đang chọn [0..5] (thread-safe, atomic). */
    uint8_t instrument() const;

    /** @brief Lưu giá trị dịch quãng tám [OCTAVE_MIN..OCTAVE_MAX] (atomic). */
    void setOctaveShift(int8_t oct);

    /** @brief Lấy giá trị dịch quãng tám hiện tại (atomic). */
    int8_t octaveShift() const;

    /**
     * @brief Đặt cường độ vang Stereo Hall Reverb [REVERB_MIN..REVERB_MAX] (%).
     * @note Giá trị 50% tương ứng hệ số 1.0x mức wet mặc định của từng nhạc cụ.
     */
    void setReverbLevel(uint8_t pct);

    /** @brief Lấy phần trăm mức vang reverb hiện tại (atomic). */
    uint8_t reverbLevel() const;

    /**
     * @brief Bật hoặc tắt pedal vang ảo (virtual sustain pedal).
     * @note Khi chuyển từ bật sang tắt, tự động đẩy lệnh SustainOff để nhả mọi voice đang giữ.
     */
    void setSustain(bool on);

    /** @brief Kiểm tra trạng thái pedal vang ảo hiện tại (atomic acquire). */
    bool sustain() const;

    /** @brief Bật/tắt bộ gõ nhịp Metronome chuẩn mẫu chạy trên Core 0 (atomic release). */
    void setMetronome(bool on);

    /** @brief Kiểm tra bộ gõ nhịp Metronome đang bật hay tắt (atomic acquire). */
    bool metronome() const;

    /** @brief Đặt tốc độ nhịp Metronome trong dải [TEMPO_MIN..TEMPO_MAX] BPM. */
    void setMetronomeBpm(uint16_t bpm);

    /** @brief Lấy chỉ số phách hiện tại của nhịp 4/4 [0..3] (0 = phách mạnh đầu ô nhịp). */
    uint8_t metronomeBeat() const;

    /** @brief Trả về tổng số nhạc cụ hỗ trợ (hằng số 6). */
    static uint8_t instrumentCount();

    /** @brief Trả về tên đầy đủ của nhạc cụ (chuỗi hằng trong Flash, tự kẹp về 0 nếu ngoài dải). */
    static const char* instrumentName(uint8_t idx);

    /** @brief Trả về tên viết tắt 5 ký tự của nhạc cụ dùng cho giao diện LCD gọn. */
    static const char* instrumentShortName(uint8_t idx);

    /** @brief Lấy số voice đang tổng hợp âm thanh ở block DSP gần nhất [0..MAX_POLYPHONY]. */
    uint8_t activeVoices() const;

    /** @brief Kiểm tra AudioTask đã đi vào vòng lặp đẩy I2S DMA ổn định hay chưa. */
    bool isRunning() const;

    /**
     * @brief Tạm dừng hoặc khôi phục bộ tổng hợp DSP và ngoại vi I2S trên Core 0 khi Sleep.
     * @param suspend true để dừng xung I2S (đưa PCM5102A về ngủ chờ power-down tiết kiệm pin);
     *                false để đánh thức tức thì AudioTask qua xTaskNotifyGive().
     */
    void setSuspended(bool suspend);

    /** @brief Kiểm tra AudioEngine hiện đang ở trạng thái tạm dừng (sleep) hay không. */
    bool isSuspended() const;

    /** @brief Trả về tổng tích lũy thời gian CPU (micro giây) dành cho renderBlock() trên Core 0. */
    uint32_t renderBusyMicros() const;

private:
    static void taskEntry(void* arg);       // Điểm vào FreeRTOS Task (chuyển tiếp sang taskLoop)
    void taskLoop();                        // Vòng lặp chính trên Core 0: sleep/resume, nhận lệnh, render & ghi I2S DMA
    void handleCommand(const AudioCmd& cmd); // Áp dụng một lệnh NoteOn/NoteOff/AllOff/SustainOff vào mảng voice
    void renderBlock(int16_t* out);         // Tổng hợp 128 khung stereo + reverb 22.05 kHz + metronome + limiter
};

extern AudioEngine Audio;
