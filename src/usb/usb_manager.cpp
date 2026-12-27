/**
 * @file usb_manager.cpp
 * @brief Triển khai thiết bị TinyUSB Composite (USB-MIDI 1.0 + USB-CDC) và bộ thông dịch lệnh CLI.
 *
 * Giao diện phần cứng & Giao thức USB:
 * - Chạy trên bộ điều khiển USB OTG nội của ESP32-S3 (GPIO19 D-, GPIO20 D+) khi ARDUINO_USB_MODE == 0.
 * - Công bố đồng thời hai lớp thiết bị USB chuẩn class-compliant (không cần cài driver trên Host):
 *   + USB Audio Class / MIDI Streaming 1.0 (chiếm 2 interface: Audio Control + MIDI Streaming, 1 endpoint song công).
 *   + USB-CDC ACM Serial (cổng COM ảo phục vụ dòng lệnh CLI song song với UART0).
 * - Gói sự kiện USB-MIDI có kích thước cố định 4 byte: [0]=(Cable<<4)|CIN, [1]=Status, [2]=Data1, [3]=Data2.
 * - Bộ lọc MIDI đầu vào kiểm tra chặt mã CIN (4 bit thấp byte 0) để loại bỏ gói SysEx/System Common,
 *   bỏ qua kênh 10 (GM Percussion) và Program Change, đồng thời xử lý Note On/Off, CC 7 (Volume) và CC 120/123 (Panic).
 *
 * Ngữ cảnh FreeRTOS & An toàn luồng:
 * - UsbTask chạy trên Core 1 (chu kỳ 2 ms, ưu tiên USB_TASK_PRIO = 4).
 * - Hàng đợi FreeRTOS s_midiTxQueue (độ dài USB_MIDI_TX_QUEUE_LEN = 128 gói) tách rời đường gửi không chặn
 *   từ InputTask/AppController với đường truyền phần cứng TinyUSB trong UsbTask.
 * - UsbTask cũng gọi BleMidi.pollTx() và BleProvision.poll() mỗi chu kỳ 2 ms để gom các tác vụ I/O truyền thông.
 */
#include "usb/usb_manager.h"
#include "app/app_controller.h"
#include "audio/audio_engine.h"
#include "core/app_log.h"
#include "core/config.h"
#include "network/ble_midi.h"
#include "network/ble_provisioning.h"
#include "network/net_ota_manager.h"
#include "drivers/power_manager.h"
#include "drivers/rtc_manager.h"
#include "core/settings.h"
#include "storage/midi_recorder.h"
#include "storage/sd_storage.h"
#include "ui/ui_manager.h"

#include <Arduino.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

// Chỉ bật chồng giao thức TinyUSB khi cấu hình biên dịch chọn USB-OTG (ARDUINO_USB_MODE == 0).
// Nếu ARDUINO_USB_MODE == 1 (Hardware CDC/JTAG), firmware tự hạ cấp xuống chỉ dùng UART0 CLI.
#if defined(ARDUINO_USB_MODE) && (ARDUINO_USB_MODE == 0)
#include "USB.h"
#include "USBCDC.h"
#include "esp32-hal-tinyusb.h"
extern "C" {
#include "tusb.h"
#include "class/midi/midi_device.h"
}
#define PIANO_HAS_TINYUSB 1
#else
#define PIANO_HAS_TINYUSB 0
#endif

UsbManager Usb;

namespace {

// ============================================================================
// CẤU TRÚC GÓI USB-MIDI, BIẾN TĨNH & CALLBACK DESCRIPTOR TINYUSB
// ============================================================================

/// Nhãn log cho module USB & CLI.
static const char* const TAG = "USB";

/**
 * @brief Gói sự kiện USB-MIDI 1.0 cố định 4 byte dùng trong hàng đợi phát s_midiTxQueue.
 * - bytes[0]: nibble cao = Cable Number (0), nibble thấp = Code Index Number (CIN).
 * - bytes[1..3]: Byte trạng thái MIDI (Status) và tối đa 2 byte dữ liệu 7-bit (Data1, Data2).
 */
struct MidiPacket {
    uint8_t bytes[4];
};

/// Hàng đợi FreeRTOS truyền gói MIDI 4-byte không chặn từ InputTask/AppController sang UsbTask.
static QueueHandle_t s_midiTxQueue = NULL;

#if PIANO_HAS_TINYUSB && ENABLE_USB_CDC
/// Đối tượng cổng nối tiếp ảo Native USB-CDC phục vụ dòng lệnh CLI.
static USBCDC s_usbSerial(0);
#endif

#if PIANO_HAS_TINYUSB && ENABLE_USB_MIDI
/**
 * @brief Callback do tầng esp32-hal-tinyusb gọi khi lắp ghép USB Configuration Descriptor.
 * @param dst Con trỏ bộ đệm nhận khối descriptor USB-MIDI.
 * @param itf Con trỏ chỉ số interface hiện tại; được tăng thêm 2 (Audio Control + MIDI Streaming).
 * @return Độ dài khối descriptor MIDI đã ghi (TUD_MIDI_DESC_LEN).
 */
static uint16_t loadMidiDescriptor(uint8_t* dst, uint8_t* itf) {
    uint8_t strIdx = tinyusb_add_string_descriptor("ESP32-S3 Piano MIDI");
    uint8_t epNum  = tinyusb_get_free_duplex_endpoint();
    // Endpoint OUT = epNum, Endpoint IN = 0x80 | epNum, kích thước gói Bulk tối đa = 64 byte (Full-Speed)
    uint8_t desc[TUD_MIDI_DESC_LEN] = {
        TUD_MIDI_DESCRIPTOR(*itf, strIdx, epNum, (uint8_t)(0x80U | epNum), 64)
    };
    memcpy(dst, desc, TUD_MIDI_DESC_LEN);
    *itf = (uint8_t)(*itf + 2U); // Audio Control + MIDI Streaming = 2 interfaces
    return TUD_MIDI_DESC_LEN;
}
#endif

/// Bộ đệm gom dòng lệnh CLI đến từ cổng UART0 (Serial), tối đa 159 ký tự + '\0'.
static char s_uartLine[160];
static size_t s_uartLen = 0;

#if PIANO_HAS_TINYUSB && ENABLE_USB_CDC
/// Bộ đệm gom dòng lệnh CLI đến từ cổng Native USB-CDC, tối đa 159 ký tự + '\0'.
static char s_usbLine[160];
static size_t s_usbLen = 0;
#endif

} // namespace

// ============================================================================
// KHỞI TẠO TINYUSB COMPOSITE & HÀNG ĐỢI PHÁT MIDI
// ============================================================================

void UsbManager::begin() {
    s_midiTxQueue = xQueueCreate(USB_MIDI_TX_QUEUE_LEN, sizeof(MidiPacket));
    if (s_midiTxQueue == NULL) ESP_LOGE(TAG, "Failed to create MIDI TX queue");

#if PIANO_HAS_TINYUSB
    // Thiết lập thông tin định danh USB; dùng deviceId làm serial để phân biệt nhiều đàn trên cùng máy tính
    USB.productName("ESP32-S3 Digital Piano");
    USB.manufacturerName("PianoPCB");
    USB.serialNumber(NetOta.deviceId());
    // Đổi bcdDevice lên 0x0201 để hệ điều hành Host bỏ cache descriptor cũ (trước đây chưa có MIDI)
    // và nhận dạng lại từ đầu thiết bị composite USB-MIDI + USB-CDC.
    USB.firmwareVersion(0x0201);

#if ENABLE_USB_MIDI
    tinyusb_enable_interface(USB_INTERFACE_MIDI, TUD_MIDI_DESC_LEN, loadMidiDescriptor);
#endif

#if ENABLE_USB_CDC
    s_usbSerial.begin(115200);
#endif

    USB.begin();
    ESP_LOGI(TAG, "Native TinyUSB Composite (USB-MIDI + USB-CDC) ready on GPIO19/20");
#else
    ESP_LOGW(TAG, "ARDUINO_USB_MODE=1 -> UART0 CLI only (TinyUSB MIDI disabled)");
#endif

}

void UsbManager::startTask() {
    if (xTaskCreatePinnedToCore(
        taskEntry,
        "UsbTask",
        USB_TASK_STACK,
        this,
        USB_TASK_PRIO,
        NULL,
        USB_TASK_CORE
    ) != pdPASS) ESP_LOGE(TAG, "Failed to create UsbTask");
}

// ============================================================================
// API PHÁT MIDI KHÔNG CHẶN (ĐỊNH TUYẾN SONG SONG BLE-MIDI + USB-MIDI)
// ============================================================================

void UsbManager::sendNoteOn(uint8_t midiNote, uint8_t velocity) {
    // Chuyển tiếp đồng thời sang kênh BLE-MIDI không dây (tự bỏ qua nếu BLE đang tắt/chưa kết nối)
    BleMidi.sendNoteOn(midiNote, velocity);
#if PIANO_HAS_TINYUSB && ENABLE_USB_MIDI
    if (s_midiTxQueue == NULL) {
        return;
    }
    // Đóng gói chuẩn USB-MIDI 4 byte: Cable 0, CIN=0x09 (Note On), Status=0x90|ch, dữ liệu kẹp 7-bit (& 0x7F)
    MidiPacket pkt;
    pkt.bytes[0] = 0x09U; // Cable 0, CIN = Note On
    pkt.bytes[1] = (uint8_t)(0x90U | (USB_MIDI_CHANNEL & 0x0FU));
    pkt.bytes[2] = (uint8_t)(midiNote & 0x7FU);
    pkt.bytes[3] = (uint8_t)(velocity & 0x7FU);
    // Timeout = 0 đảm bảo không bao giờ chặn InputTask nếu hàng đợi đầy
    xQueueSend(s_midiTxQueue, &pkt, 0);
#else
    (void)midiNote;
    (void)velocity;
#endif
}

void UsbManager::sendNoteOff(uint8_t midiNote) {
    BleMidi.sendNoteOff(midiNote);
#if PIANO_HAS_TINYUSB && ENABLE_USB_MIDI
    if (s_midiTxQueue == NULL) {
        return;
    }
    // Đóng gói chuẩn USB-MIDI 4 byte: Cable 0, CIN=0x08 (Note Off), Status=0x80|ch, velocity=0
    MidiPacket pkt;
    pkt.bytes[0] = 0x08U; // Cable 0, CIN = Note Off
    pkt.bytes[1] = (uint8_t)(0x80U | (USB_MIDI_CHANNEL & 0x0FU));
    pkt.bytes[2] = (uint8_t)(midiNote & 0x7FU);
    pkt.bytes[3] = 0x00U;
    xQueueSend(s_midiTxQueue, &pkt, 0);
#else
    (void)midiNote;
#endif
}

void UsbManager::sendAllNotesOff() {
    BleMidi.sendAllNotesOff();
#if PIANO_HAS_TINYUSB && ENABLE_USB_MIDI
    if (s_midiTxQueue == NULL) {
        return;
    }
    // Đóng gói Control Change CC 123 (All Notes Off): Cable 0, CIN=0x0B, Status=0xB0|ch
    MidiPacket pkt;
    pkt.bytes[0] = 0x0BU; // Cable 0, CIN = Control Change
    pkt.bytes[1] = (uint8_t)(0xB0U | (USB_MIDI_CHANNEL & 0x0FU));
    pkt.bytes[2] = 123U;  // CC 123: All Notes Off
    pkt.bytes[3] = 0x00U;
    xQueueSend(s_midiTxQueue, &pkt, 0);
#endif
}

bool UsbManager::isMounted() const {
#if PIANO_HAS_TINYUSB
    return tud_mounted();
#else
    return false;
#endif
}

// ============================================================================
// XỬ LÝ GÓI USB-MIDI ĐI VÀO TỪ MÁY TÍNH / DAW (LỌC CIN & KÊNH MIDI)
// ============================================================================

void UsbManager::processInboundMidi() {
#if PIANO_HAS_TINYUSB && ENABLE_USB_MIDI
    if (!tud_midi_mounted()) {
        return;
    }
    uint8_t pkt[4];
    while (tud_midi_available()) {
        if (!tud_midi_packet_read(pkt)) {
            break;
        }
        // Kiểm tra chuẩn USB-MIDI CIN (4 bit thấp byte 0) để bỏ qua gói SysEx / System Common
        // (CIN 0x02..0x07, 0x0F), tránh giải mã nhầm byte dữ liệu thành nốt ảo.
        uint8_t cin    = (uint8_t)(pkt[0] & 0x0FU);
        uint8_t status = (uint8_t)(pkt[1] & 0xF0U);
        uint8_t ch     = (uint8_t)(pkt[1] & 0x0FU);
        uint8_t data1  = (uint8_t)(pkt[2] & 0x7FU);
        uint8_t data2  = (uint8_t)(pkt[3] & 0x7FU);

        if (cin == 0x09U && status == 0x90U) {
            if (ch == 9U) {
                continue; // Bỏ qua kênh 10 (GM Percussion / Trống) để không trộn tiếng trống vào đàn piano
            }
            // Theo chuẩn MIDI 1.0: Note On với velocity == 0 có ý nghĩa tương đương Note Off
            if (data2 > 0) {
                Power.notifyActivity();
                AppCmd cmd = {AppCmdType::MidiNoteOn, data1, data2};
                App.postCommand(cmd);
            } else {
                AppCmd cmd = {AppCmdType::MidiNoteOff, data1, 0};
                App.postCommand(cmd);
            }
        } else if (cin == 0x08U && status == 0x80U) {
            if (ch == 9U) {
                continue;
            }
            AppCmd cmd = {AppCmdType::MidiNoteOff, data1, 0};
            App.postCommand(cmd);
        } else if (cin == 0x0CU && status == 0xC0U) {
            // Giữ nguyên nhạc cụ người dùng đã chọn trên đàn (tránh MIDI/DAW gửi Program Change làm nhảy tiếng đàn)
            ESP_LOGD(TAG, "Ignored USB-MIDI Program Change ch=%u prog=%u",
                     (unsigned)ch, (unsigned)data1);
        } else if (cin == 0x0BU && status == 0xB0U) {
            if (data1 == 7U) {
                // CC 7: Âm lượng chính (Main Volume), quy đổi 0..127 -> 0..100% có làm tròn (+63)
                uint8_t pct = (uint8_t)(((uint16_t)data2 * 100U + 63U) / 127U);
                Settings::setVolume(pct);
                Audio.setVolume(pct);
                Settings::requestSave();
            } else if (data1 == 120U || data1 == 123U) {
                // CC 120 (All Sound Off) hoặc CC 123 (All Notes Off) -> phát lệnh Panic tắt sạch nốt
                AppCmd cmd = {AppCmdType::Panic, 0, 0};
                App.postCommand(cmd);
            }
        }
    }
#endif
}

// ============================================================================
// BỘ PHÂN TÍCH VÀ THỰC THI DÒNG LỆNH CLI (DÙNG CHUNG CHO UART0 & USB-CDC)
// ============================================================================

void UsbManager::executeCliCommand(Stream& io, char* line) {
    // Cắt bỏ khoảng trắng, tab và ký tự xuống dòng thừa ở đầu và cuối chuỗi lệnh
    while (*line == ' ' || *line == '\t') {
        line++;
    }
    size_t n = strlen(line);
    while (n > 0 && (line[n - 1] == ' ' || line[n - 1] == '\t' || line[n - 1] == '\r' || line[n - 1] == '\n')) {
        line[--n] = '\0';
    }
    if (n == 0) {
        return;
    }

    // --- Lệnh trợ giúp: liệt kê toàn bộ cú pháp CLI ---
    if (strcasecmp(line, "HELP") == 0) {
        io.println("=== PIANO S3 USB/UART CLI ===");
        io.println("  STATUS                       - Show RTC, power, audio, USB, network and OTA status");
        io.println("  INST [0..5]                  - List or select instrument (alias: VOICE)");
        io.println("  TEST                         - Play C-major arpeggio + chord on current instrument");
        io.println("  DEMO                         - Start/pause built-in Demo song playback");
        io.println("  REC [ON|OFF|LIST]            - Record SMF .mid to microSD / list saved files");
        io.println("  PLAY [idx|file] | STOP       - Play back saved .mid (with 37-key LEDs) or stop");
        io.println("  BLE [ON|OFF]                 - Enable or disable wireless BLE-MIDI");
        io.println("  PROV [ON|OFF]                - Start/stop ESP BLE Wi-Fi Provisioning (WiFiProv)");
        io.println("  BTN <MENU|CFG|UP|DOWN|SEL>   - Simulate 5 UI buttons (short: m / c / u / d / s)");
        io.println("  THEME [DARK|LIGHT]           - Switch LCD UI appearance (Apple Dark/Light)");
        io.println("  SLEEP                        - Enter Sleep screen immediately (Piano Logo + Clock)");
        io.println("  VOL <0..100>                 - Set audio volume percent");
        io.println("  TIME YYYY-MM-DD HH:MM:SS     - Set RTC time");
        io.println("  WIFI \"<ssid>\" <password>   - Save WiFi (quote SSIDs with spaces)");
        io.println("  MQTT <mqtt://host:port>      - Save MQTT broker address");
        io.println("  NET ON | NET OFF             - Enable or disable WiFi and MQTT");
        io.println("  OTA <http://.../fw.bin>      - Start HTTP firmware update");
        return;
    }

    // --- Nhóm lệnh âm thanh: chọn nhạc cụ (INST/VOICE), thử loa (TEST), phát nhạc mẫu (DEMO) ---
    if (strcasecmp(line, "INST") == 0 || strcasecmp(line, "VOICE") == 0) {
        uint8_t cur = Settings::instrument();
        io.println("Instruments:");
        for (uint8_t i = 0; i < AudioEngine::instrumentCount(); ++i) {
            io.printf("  %s %u: %s\n", (i == cur) ? "*" : " ", (unsigned)i, AudioEngine::instrumentName(i));
        }
        io.println("Usage: INST <0..5>");
        return;
    }

    if (strncasecmp(line, "INST ", 5) == 0 || strncasecmp(line, "VOICE ", 6) == 0) {
        const char* arg = (line[4] == ' ') ? (line + 5) : (line + 6);
        int idx = atoi(arg);
        uint8_t clamped = (uint8_t)clampv<int>(idx, 0, (int)AudioEngine::instrumentCount() - 1);
        Settings::setInstrument(clamped);
        Audio.setInstrument(clamped);
        Settings::requestSave();
        io.printf("Instrument set to [%u] %s\n", (unsigned)clamped, AudioEngine::instrumentName(clamped));
        return;
    }

    if (strcasecmp(line, "TEST") == 0) {
        Power.notifyActivity();
        Power.setAmpEnabled(true);
        uint8_t vol = Settings::volume();
        if (vol < 30) {
            vol = VOL_DEFAULT;
            Settings::setVolume(vol);
            Audio.setVolume(vol);
        }
        uint8_t inst = Settings::instrument();
        io.printf("[AudioTest] inst=[%u] %s | running=%s vol=%u%% pins: BCK=%d DIN=%d LRC=%d MUTE=%d\n",
                  (unsigned)inst, AudioEngine::instrumentName(inst),
                  Audio.isRunning() ? "YES" : "NO",
                  (unsigned)vol,
                  PIN_I2S_BCLK, PIN_I2S_DIN, PIN_I2S_LRC, AMP_MUTE_PIN);
        // Rải hợp âm C major (C4-E4-G4-C5) rồi giữ hợp âm nghe độ ấm và vang Stereo Reverb
        static const uint8_t kNotes[4] = {12, 16, 19, 24};
        for (uint8_t i = 0; i < 4; ++i) {
            Audio.noteOn(kNotes[i], 108);
            vTaskDelay(pdMS_TO_TICKS(260));
        }
        vTaskDelay(pdMS_TO_TICKS(900));
        for (uint8_t i = 0; i < 4; ++i) {
            Audio.noteOff(kNotes[i]);
        }
        io.println("[AudioTest] Done (C4-E4-G4-C5 chord).");
        return;
    }

    if (strcasecmp(line, "DEMO") == 0) {
        Power.notifyActivity();
        Power.setAmpEnabled(true);
        AppSnapshot snap;
        App.getSnapshot(snap);
        if (snap.mode != PlayMode::Demo) {
            App.postCommand({AppCmdType::SetMode, (uint8_t)PlayMode::Demo, 0});
            App.postCommand({AppCmdType::TogglePause, 0, 0});
            io.println("[AudioTest] DEMO started (type DEMO again to pause).");
        } else {
            App.postCommand({AppCmdType::TogglePause, 0, 0});
            io.printf("[AudioTest] DEMO %s.\n", (snap.paused || snap.finished) ? "resumed" : "paused");
        }
        return;
    }

    // --- Nhóm lệnh thu & phát tệp Standard MIDI File (.mid) trên thẻ microSD ---
    if (strcasecmp(line, "REC") == 0 || strcasecmp(line, "REC ON") == 0 || strcasecmp(line, "REC START") == 0) {
        if (MidiRec.startRecording()) {
            MidiRecStatus rs;
            MidiRec.getStatus(rs);
            io.printf("[MidiRec] Recording SMF -> /recordings/%s (type 'REC OFF' to save)\n", rs.fileName);
        } else {
            MidiRecStatus rs;
            MidiRec.getStatus(rs);
            io.printf("[MidiRec] Start failed: %s\n", rs.lastMessage);
            Ui.notify("MICROSD", rs.lastMessage, UiToastKind::Warn, true);
        }
        return;
    }

    if (strcasecmp(line, "REC OFF") == 0 || strcasecmp(line, "REC STOP") == 0) {
        if (MidiRec.stopRecording()) {
            MidiRecStatus rs;
            MidiRec.getStatus(rs);
            io.printf("[MidiRec] Saved /recordings/%s (%lu notes, %lu bytes)\n",
                      rs.fileName, (unsigned long)rs.eventCount, (unsigned long)rs.fileBytes);
        } else {
            io.println("[MidiRec] Not currently recording.");
        }
        return;
    }

    if (strcasecmp(line, "REC LIST") == 0 || strcasecmp(line, "SD") == 0) {
        MidiRec.listFiles(io);
        return;
    }

    if (strcasecmp(line, "PLAY") == 0) {
        if (MidiRec.isPlaying()) {
            MidiRec.stopPlayback();
            io.println("[MidiRec] Playback stopped.");
        } else if (MidiRec.playLatest()) {
            MidiRecStatus rs;
            MidiRec.getStatus(rs);
            io.printf("[MidiRec] Playing latest: /recordings/%s (with 37-key LEDs)\n", rs.fileName);
        } else {
            MidiRecStatus rs;
            MidiRec.getStatus(rs);
            io.printf("[MidiRec] Play failed: %s\n", rs.lastMessage);
            Ui.notify("MICROSD", rs.lastMessage, UiToastKind::Warn, true);
        }
        return;
    }

    if (strncasecmp(line, "PLAY ", 5) == 0) {
        const char* arg = line + 5;
        while (*arg == ' ') arg++;
        bool ok = false;
        // Nếu đối số là số nguyên không có dấu chấm -> chọn theo chỉ số danh sách; ngược lại mở theo tên tệp
        if (arg[0] >= '0' && arg[0] <= '9' && strchr(arg, '.') == NULL) {
            ok = MidiRec.startPlaybackIndex((uint8_t)atoi(arg));
        } else {
            ok = MidiRec.startPlayback(arg);
        }
        MidiRecStatus rs;
        MidiRec.getStatus(rs);
        if (ok) {
            io.printf("[MidiRec] Playing /recordings/%s (with 37-key LEDs)\n", rs.fileName);
        } else {
            io.printf("[MidiRec] Play failed: %s\n", rs.lastMessage);
            Ui.notify("MICROSD", rs.lastMessage, UiToastKind::Warn, true);
        }
        return;
    }

    if (strcasecmp(line, "STOP") == 0) {
        if (MidiRec.isPlaying()) {
            MidiRec.stopPlayback();
            io.println("[MidiRec] Playback stopped.");
        } else if (MidiRec.isRecording()) {
            MidiRec.stopRecording();
            io.println("[MidiRec] Recording saved & stopped.");
        } else {
            Audio.allNotesOff();
            io.println("Stopped (all notes off).");
        }
        return;
    }

    // --- Giả lập nhấn/nhả 5 nút điều khiển UI qua CLI: BTN <tên|0..4> hoặc gõ tắt m/c/u/d/s ---
    {
        const char* btnArg = NULL;
        if (strncasecmp(line, "BTN ", 4) == 0) {
            btnArg = line + 4;
            while (*btnArg == ' ') btnArg++;
        } else if (strcasecmp(line, "m") == 0 || strcasecmp(line, "c") == 0 ||
                   strcasecmp(line, "u") == 0 || strcasecmp(line, "d") == 0 ||
                   strcasecmp(line, "s") == 0 ||
                   strcasecmp(line, "MENU") == 0 || strcasecmp(line, "CONFIG") == 0 ||
                   strcasecmp(line, "CFG") == 0 || strcasecmp(line, "UP") == 0 ||
                   strcasecmp(line, "DOWN") == 0 || strcasecmp(line, "DN") == 0 ||
                   strcasecmp(line, "SEL") == 0 || strcasecmp(line, "SELECT") == 0) {
            btnArg = line;
        }
        if (btnArg != NULL) {
            int8_t id = -1;
            const char* name = "";
            if (strcasecmp(btnArg, "m") == 0 || strcasecmp(btnArg, "MENU") == 0 || strcmp(btnArg, "0") == 0) {
                id = BTN_MENU; name = "MENU";
            } else if (strcasecmp(btnArg, "c") == 0 || strcasecmp(btnArg, "CONFIG") == 0 || strcasecmp(btnArg, "CFG") == 0 || strcmp(btnArg, "1") == 0) {
                id = BTN_CONFIG; name = "CONFIG";
            } else if (strcasecmp(btnArg, "u") == 0 || strcasecmp(btnArg, "UP") == 0 || strcmp(btnArg, "2") == 0) {
                id = BTN_UP; name = "UP";
            } else if (strcasecmp(btnArg, "d") == 0 || strcasecmp(btnArg, "DOWN") == 0 || strcasecmp(btnArg, "DN") == 0 || strcmp(btnArg, "3") == 0) {
                id = BTN_DOWN; name = "DOWN";
            } else if (strcasecmp(btnArg, "s") == 0 || strcasecmp(btnArg, "SEL") == 0 || strcasecmp(btnArg, "SELECT") == 0 ||
                       strcasecmp(btnArg, "OK") == 0 || strcmp(btnArg, "4") == 0) {
                id = BTN_SEL; name = "SEL";
            }
            if (id >= 0) {
                Power.notifyActivity();
                uint32_t now = millis();
                InputEvent evPress = {InputType::ButtonPress, (uint8_t)id, now};
                InputEvent evRel = {InputType::ButtonRelease, (uint8_t)id, now};
                Ui.postButton(evPress);
                Ui.postButton(evRel);
                io.printf("[BTN] %s\n", name);
            } else {
                io.println("Usage: BTN <MENU|CFG|UP|DOWN|SEL> (or 0..4)");
            }
            return;
        }
    }

    // --- Nhóm lệnh không dây BLE-MIDI (chuẩn Bluetooth LE MIDI 1.0) & xóa ghép nối ---
    if (strcasecmp(line, "BLE") == 0 || strcasecmp(line, "BLE ON") == 0 || strcasecmp(line, "BLEMIDI ON") == 0) {
        if (strcasecmp(line, "BLE") == 0) {
            io.printf("BLE-MIDI: %s (use 'BLE ON' or 'BLE OFF')\n",
                      BleMidi.isConnected() ? "CONNECTED" : (BleMidi.isEnabled() ? "ADVERTISING" : "OFF"));
        } else {
            BleMidi.setEnabled(true);
            io.println("BLE-MIDI enabled (device name: 'ESP32-S3 Piano').");
        }
        return;
    }

    if (strcasecmp(line, "BLE OFF") == 0 || strcasecmp(line, "BLEMIDI OFF") == 0) {
        BleMidi.setEnabled(false);
        io.println("BLE-MIDI disabled.");
        return;
    }

    if (strcasecmp(line, "BLE CLEAR") == 0) {
        BleMidi.clearBonds();
        io.println("Cleared BLE bond list.");
        return;
    }

    // --- Nhóm lệnh cấp phát thông tin Wi-Fi qua BLE (ESP BLE Provisioning) ---
    if (strcasecmp(line, "PROV") == 0 || strcasecmp(line, "PROV ON") == 0 || strcasecmp(line, "PROV START") == 0) {
        if (strcasecmp(line, "PROV") == 0 && BleProvision.isActive()) {
            io.printf("WiFiProv BLE: ACTIVE (name='%s', PoP='%s'; use 'PROV OFF' to stop)\n",
                      BleProvision.serviceName(), BleProvision.popCode());
        } else if (BleProvision.start()) {
            io.printf("WiFiProv BLE started: name='%s' | PoP='%s'\n",
                      BleProvision.serviceName(), BleProvision.popCode());
            io.println("Open 'ESP BLE Provisioning' app -> I don't have a QR code -> BLE.");
        } else {
            io.println("Failed to start WiFiProv BLE.");
        }
        return;
    }

    if (strcasecmp(line, "PROV OFF") == 0 || strcasecmp(line, "PROV STOP") == 0) {
        BleProvision.stop();
        io.println("WiFiProv BLE stopped.");
        return;
    }

    // --- Nhóm lệnh hệ thống: chế độ ngủ Sleep, chuyển giao diện Sáng/Tối và chỉnh âm lượng ---
    if (strcasecmp(line, "SLEEP") == 0) {
        Power.enterSleep();
        io.println("Entered Sleep mode (Piano Logo + Clock). Press any key or button to wake.");
        return;
    }

    if (strcasecmp(line, "THEME") == 0) {
        io.printf("UI Theme: %s (use 'THEME DARK' or 'THEME LIGHT')\n",
                  Settings::uiTheme() ? "LIGHT" : "DARK");
        return;
    }

    if (strncasecmp(line, "THEME ", 6) == 0) {
        const char* arg = line + 6;
        while (*arg == ' ') arg++;
        if (strcasecmp(arg, "LIGHT") == 0 || strcmp(arg, "1") == 0) {
            Settings::setUiTheme(1);
            Settings::requestSave();
            io.println("UI Appearance set to LIGHT (Apple).");
        } else if (strcasecmp(arg, "DARK") == 0 || strcmp(arg, "0") == 0) {
            Settings::setUiTheme(0);
            Settings::requestSave();
            io.println("UI Appearance set to DARK (Apple).");
        } else {
            io.println("Usage: THEME <DARK|LIGHT>");
        }
        return;
    }

    if (strncasecmp(line, "VOL ", 4) == 0) {
        int v = atoi(line + 4);
        uint8_t pct = (uint8_t)clampv<int>(v, (int)VOL_MIN, (int)VOL_MAX);
        Settings::setVolume(pct);
        Audio.setVolume(pct);
        Settings::requestSave();
        io.printf("Volume set to %u%%\n", (unsigned)pct);
        return;
    }

    // --- Lệnh chẩn đoán tổng hợp: in trạng thái FW, RTC, Nguồn, Âm thanh, microSD, Heap và Mạng ---
    if (strcasecmp(line, "STATUS") == 0) {
        RtcDateTime dt;
        Rtc.getNow(dt);
        uint8_t tempMsb = 0;
        uint8_t tempLsb = 0;
        bool tempRead = Rtc.temperatureRaw(tempMsb, tempLsb);
        PowerStatus pwr = Power.status();
        NetOtaStatus ns;
        NetOta.getStatus(ns);

        io.printf("FW: %s | Partition: %s | ID: %s\n",
                  FW_VERSION_STR, NetOta.activePartitionLabel(), NetOta.deviceId());
        io.printf("RTC (%s): %04u-%02u-%02u %02u:%02u:%02u",
                  Rtc.isHardwarePresent() ? (RTC_USE_DS1307 ? "DS1307" : "DS3231MZ") : "INTERNAL",
                  (unsigned)dt.year, (unsigned)dt.month, (unsigned)dt.day,
                  (unsigned)dt.hour, (unsigned)dt.minute, (unsigned)dt.second);
        if (RTC_USE_DS1307 && Rtc.isHardwarePresent()) {
            io.println(" | Temp: N/A (DS1307 has no temperature sensor)");
        } else if (tempRead && Rtc.temperatureValid()) {
            io.printf(" | Temp: %.2f C | Raw: 0x%02X 0x%02X (last good read)\n",
                      Rtc.temperatureC(), tempMsb, tempLsb);
        } else if (tempRead) {
            io.printf(" | Temp: N/A | Raw: 0x%02X 0x%02X (invalid reserved bits)\n",
                      tempMsb, tempLsb);
        } else {
            io.println(" | Temp: N/A (read failed / unavailable)");
        }
        io.printf("Power: %.2fV (%u%%) | USB 5V: %s | Amp: %s | Sleep: %s | CPU: %lu MHz\n",
                  pwr.batteryV, (unsigned)pwr.percent,
                  pwr.onAdapter ? "YES" : "NO", pwr.ampOn ? "ON" : "MUTE",
                  pwr.idle ? "YES" : "NO", (unsigned long)getCpuFrequencyMhz());
        io.printf("Audio: %s | Inst: [%u] %s | Vol: %u%% | Voices: %u | I2S(BCK=%d DIN=%d LRC=%d)\n",
                  Audio.isSuspended() ? "PAUSED" : (Audio.isRunning() ? "RUN" : "STOP"),
                  (unsigned)Settings::instrument(), AudioEngine::instrumentName(Settings::instrument()),
                  (unsigned)Settings::volume(), (unsigned)Audio.activeVoices(),
                  PIN_I2S_BCLK, PIN_I2S_DIN, PIN_I2S_LRC);
        MidiRecStatus rs;
        MidiRec.getStatus(rs);
        io.printf("SD: %s (%llu MiB, %u .mid) | MIDI: %s",
                  SdCard.available() ? "OK" : "NONE",
                  (unsigned long long)(SdCard.capacityBytes() / (1024ULL * 1024ULL)),
                  (unsigned)MidiRec.fileCount(),
                  rs.recording ? "RECORDING" : (rs.playing ? "PLAYING" : "IDLE"));
        if (rs.recording || rs.playing) {
            io.printf(" (%s, %lus)", rs.fileName, (unsigned long)(rs.elapsedMs / 1000UL));
        }
        io.println();
        io.printf("Heap: free=%lu B | min=%lu B | largest=%lu B | total=%lu B | tasks=%u\n",
                  (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMinFreeHeap(),
                  (unsigned long)ESP.getMaxAllocHeap(), (unsigned long)ESP.getHeapSize(),
                  (unsigned)uxTaskGetNumberOfTasks());
        io.printf("USB Mounted: %s | BLE-MIDI: %s | WiFiProv: %s | Net: %s | WiFi: %s (%s) | MQTT: %s\n",
                  isMounted() ? "YES" : "NO",
                  BleMidi.isConnected() ? "CONNECTED" : (BleMidi.isEnabled() ? "ADV" : "OFF"),
                  BleProvision.isActive() ? BleProvision.serviceName() : "OFF",
                  ns.enabled ? "ON" : "STANDBY",
                  ns.wifiConnected ? "OK" : "DOWN", ns.ipStr,
                  ns.mqttConnected ? "OK" : "DOWN");
        return;
    }

    // --- Lệnh cài đặt thời gian RTC theo định dạng YYYY-MM-DD HH:MM:SS ---
    if (strncasecmp(line, "TIME ", 5) == 0) {
        int y, mo, d, h, mi, s;
        if (sscanf(line + 5, "%d-%d-%d %d:%d:%d", &y, &mo, &d, &h, &mi, &s) == 6) {
            RtcDateTime dt;
            dt.year = (uint16_t)y;
            dt.month = (uint8_t)mo;
            dt.day = (uint8_t)d;
            dt.hour = (uint8_t)h;
            dt.minute = (uint8_t)mi;
            dt.second = (uint8_t)s;
            dt.dayOfWeek = 1;
            bool ok = Rtc.setDateTime(dt);
            io.printf("RTC set %04d-%02d-%02d %02d:%02d:%02d -> %s\n",
                      y, mo, d, h, mi, s, ok ? "OK" : "ERR");
        } else {
            io.println("Usage: TIME YYYY-MM-DD HH:MM:SS");
        }
        return;
    }

    // --- Nhóm lệnh cấu hình mạng Wi-Fi, MQTT Broker, bật/tắt tầng mạng và cập nhật OTA ---
    if (strncasecmp(line, "WIFI ", 5) == 0) {
        // Hỗ trợ tên mạng (SSID) có dấu cách theo 3 dạng cú pháp:
        //   WIFI "Ten Mang" matkhau123   (khuyên dùng: bọc SSID trong ngoặc kép hoặc ngoặc đơn)
        //   WIFI Ten Mang matkhau123     (tách token cuối cùng làm mật khẩu)
        //   WIFI "Ten Mang"              (mạng mở không mật khẩu)
        char ssid[33] = "";
        char pass[65] = "";
        char* p = line + 5;
        while (*p == ' ') p++;

        if (*p == '"' || *p == '\'') {
            // Nhánh 1: SSID được bọc trong cặp dấu ngoặc kép hoặc ngoặc đơn
            char q = *p++;
            char* end = strchr(p, q);
            if (end == NULL) {
                io.println("Error: missing closing quote in SSID");
                return;
            }
            *end = '\0';
            strlcpy(ssid, p, sizeof(ssid));
            char* r = end + 1;
            while (*r == ' ') r++;
            size_t rl = strlen(r);
            // Tự động gỡ cặp ngoặc bọc quanh mật khẩu nếu người dùng cũng đặt mật khẩu trong dấu ngoặc
            if (rl >= 2 && (r[0] == '"' || r[0] == '\'') && r[rl - 1] == r[0]) {
                r[rl - 1] = '\0';
                r++;
            }
            strlcpy(pass, r, sizeof(pass));
        } else {
            // Nhánh 2: Không có dấu ngoặc -> lấy từ sau khoảng trắng cuối cùng làm mật khẩu
            size_t len = strlen(p);
            while (len > 0 && p[len - 1] == ' ') p[--len] = '\0';
            char* sp = strrchr(p, ' ');
            if (sp != NULL) {
                strlcpy(pass, sp + 1, sizeof(pass));
                while (sp > p && *(sp - 1) == ' ') sp--;
                *sp = '\0';
            }
            strlcpy(ssid, p, sizeof(ssid));
        }

        // Kiểm tra tính hợp lệ: SSID không rỗng và mật khẩu WPA2 (nếu có) phải từ 8 ký tự trở lên
        if (ssid[0] == '\0') {
            io.println("Usage: WIFI \"<ssid>\" <password>  (example: WIFI \"My Network\" password123)");
        } else if (pass[0] != '\0' && strlen(pass) < 8) {
            io.println("Error: WPA2 password must have at least 8 characters. Quote SSIDs with spaces.");
        } else {
            NetOta.configureWifi(ssid, pass);
            io.printf("Saved WiFi SSID='%s' (%s); connecting.\n",
                      ssid, pass[0] ? "password set" : "open network");
        }
        return;
    }

    if (strncasecmp(line, "MQTT ", 5) == 0) {
        char* uri = line + 5;
        while (*uri == ' ') uri++;
        if (*uri != '\0') {
            NetOta.configureMqtt(uri);
            io.printf("Saved MQTT broker='%s'.\n", uri);
        } else {
            io.println("Usage: MQTT mqtt://broker:1883");
        }
        return;
    }

    if (strcasecmp(line, "NET ON") == 0) {
        NetOta.setEnabled(true);
        io.println("WiFi/MQTT enabled.");
        return;
    }
    if (strcasecmp(line, "NET OFF") == 0) {
        NetOta.setEnabled(false);
        io.println("WiFi/MQTT disabled (standby).");
        return;
    }

    if (strncasecmp(line, "OTA ", 4) == 0) {
        char* url = line + 4;
        while (*url == ' ') url++;
        if (NetOta.requestOta(url)) {
            io.printf("OTA requested: %s\n", url);
        } else {
            io.println("Cannot start OTA (update in progress or empty URL).");
        }
        return;
    }

    io.printf("Unknown command: '%s' (type HELP for commands)\n", line);
}

// ============================================================================
// ĐỌC LUỒNG CLI KHÔNG CHẶN & VÒNG LẶP FREERTOS UsbTask (CORE 1, CHU KỲ 2 MS)
// ============================================================================

void UsbManager::processCliStream(Stream& io, char* buf, size_t& len, size_t cap) {
    // Rút toàn bộ ký tự sẵn có từ bộ đệm nhận; kết thúc dòng khi gặp CR hoặc LF
    while (io.available() > 0) {
        int ch = io.read();
        if (ch < 0) {
            break;
        }
        if (ch == '\r' || ch == '\n') {
            if (len > 0) {
                buf[len] = '\0';
                executeCliCommand(io, buf);
                len = 0;
            }
        } else if (len + 1 < cap) {
            // Chừa 1 byte cuối cho ký tự kết thúc chuỗi '\0', bỏ qua phần vượt ngưỡng tránh tràn buffer
            buf[len++] = (char)ch;
        }
    }
}

void UsbManager::taskEntry(void* arg) {
    UsbManager* self = static_cast<UsbManager*>(arg);
    self->taskLoop();
}

void UsbManager::taskLoop() {
    TickType_t lastWake = xTaskGetTickCount();
    MidiPacket pkt;

    for (;;) {
        // 1. Xả hàng đợi USB-MIDI TX ra thiết bị TinyUSB (độ trễ tối đa 2 ms)
#if PIANO_HAS_TINYUSB && ENABLE_USB_MIDI
        if (s_midiTxQueue != NULL) {
            if (tud_midi_mounted()) {
                while (xQueueReceive(s_midiTxQueue, &pkt, 0) == pdTRUE) {
                    tud_midi_packet_write(pkt.bytes);
                }
            } else {
                // Xả bỏ gói tồn trong queue khi chưa cắm cáp USB để tránh đầy hàng đợi và phát trễ lúc cắm lại
                while (xQueueReceive(s_midiTxQueue, &pkt, 0) == pdTRUE) {}
            }
        }
#else
        (void)pkt;
#endif

        // 1B. Bơm hàng đợi phát BLE-MIDI không dây và dọn dẹp phiên cấp phát Wi-Fi BLE khi hết hạn
        BleMidi.pollTx();
        BleProvision.poll();

        // 2. Đọc và lọc các gói USB-MIDI từ máy tính / DAW gửi vào đàn
        processInboundMidi();

        // 3. Xử lý dòng lệnh CLI song song trên cả UART0 (Serial) và Native USB-CDC
        processCliStream(Serial, s_uartLine, s_uartLen, sizeof(s_uartLine));
#if PIANO_HAS_TINYUSB && ENABLE_USB_CDC
        if (s_usbSerial) {
            processCliStream(s_usbSerial, s_usbLine, s_usbLen, sizeof(s_usbLine));
        }
#endif

        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(USB_TASK_PERIOD_MS));
    }
}
