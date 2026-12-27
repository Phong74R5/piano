/**
 * @file ble_midi.cpp
 * @brief Cài đặt bộ quản lý Bluetooth LE MIDI 1.0 (MMA) sử dụng ngăn xếp NimBLE trên ESP32-S3.
 *
 * Kiến trúc giao thức & phần cứng:
 * - Triển khai một GATT Server BLE mang dịch vụ Bluetooth LE MIDI 1.0 chuẩn MMA
 *   (Service UUID 03b80e5a-..., Characteristic UUID 7772e5db-...) với đầy đủ quyền
 *   READ, WRITE, WRITE_NR (Write Without Response) và NOTIFY.
 * - Gói quảng bá (Advertising) chứa Flags + UUID 128-bit (21 byte <= 31 byte BLE legacy);
 *   gói Scan Response chứa tên thiết bị và tham số kết nối ưa thích (7.5 ms - 22.5 ms)
 *   nhằm tối ưu độ trễ khi chơi đàn.
 *
 * Vòng đời bộ nhớ & đồng tồn tại giữa NimBLE và Bluedroid (WiFiProv):
 * - ESP32-S3 chỉ có một bộ điều khiển Bluetooth phần cứng duy nhất, do đó NimBLE (BLE-MIDI)
 *   và Bluedroid (BleProvisioning) KHÔNG thể hoạt động song song.
 * - Trước khi bật NimBLE, setEnabled(true) chủ động gọi BleProvision.stop() NGOÀI phạm vi
 *   khóa s_ctrlMutex (tránh đảo thứ tự khóa/deadlock với s_provMutex) và chờ 100 ms để
 *   Bluedroid trả bộ điều khiển BT về trạng thái IDLE.
 * - Khi tắt BLE-MIDI, setEnabled(false) ngắt toàn bộ kết nối, dừng quảng bá rồi gọi
 *   NimBLEDevice::deinit(true) để thu hồi hoàn toàn SRAM cho hệ thống và sẵn sàng nhường
 *   phần cứng BT cho WiFiProv khi cần.
 *
 * Mô hình đa luồng & ngữ cảnh FreeRTOS:
 * - s_ctrlMutex: tuần tự hóa khởi tạo/hủy NimBLE và thao tác trên đối tượng GATT Server.
 * - s_enabled, s_connected, s_subscribed: cờ nguyên tử (std::atomic<bool>, acquire/release)
 *   cho phép kiểm tra nhanh không khóa từ mọi task (Core 0 NimBLE host, Core 1 Input/USB/UI).
 * - s_txQueue: hàng đợi FreeRTOS 64 phần tử BleMidiMsg; producer gửi không chặn (timeout = 0)
 *   từ InputTask/MidiRec, consumer xả tối đa 8 gói mỗi lượt trong pollTx() trên UsbTask (Core 1).
 * - s_rxInSysEx: trạng thái giải mã SysEx đa gói, chỉ truy cập tuần tự trong callback NimBLE host.
 */

#include "network/ble_midi.h"
#include "network/ble_provisioning.h"
#include "app/app_controller.h"
#include "audio/audio_engine.h"
#include "core/app_log.h"
#include "core/config.h"
#include "core/settings.h"
#include "drivers/power_manager.h"

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>

BleMidiManager BleMidi;

namespace {

// ============================================================================
// 1. HẰNG SỐ GIAO THỨC BLUETOOTH LE MIDI 1.0 (MMA) & CẤU TRÚC HÀNG ĐỢI TX
// ============================================================================

static const char* const TAG = "BLE-MIDI";

// Cặp UUID 128-bit theo đặc tả chuẩn Bluetooth LE MIDI 1.0 (MMA)
static const char* const BLE_MIDI_SERVICE_UUID = "03b80e5a-ede8-4b33-a751-6ce34ec4c700";
static const char* const BLE_MIDI_CHAR_UUID    = "7772e5db-3868-4112-a1a9-f2669d106bf3";
static const char* const BLE_MIDI_DEVICE_NAME  = "ESP32-S3 Piano";

/**
 * @brief Bản ghi thông điệp MIDI 3 byte chuẩn lưu trong hàng đợi phát BLE (`s_txQueue`).
 */
struct BleMidiMsg {
    uint8_t status; ///< Byte trạng thái MIDI (bit 7 = 1, ví dụ 0x90 Note On, 0x80 Note Off, 0xB0 CC).
    uint8_t d1;     ///< Byte dữ liệu thứ nhất (7-bit: số nốt hoặc số bộ điều khiển CC).
    uint8_t d2;     ///< Byte dữ liệu thứ hai (7-bit: velocity hoặc giá trị CC).
};

// ============================================================================
// 2. TÀI NGUYÊN RTOS & TRẠNG THÁI NỘI BỘ
// ============================================================================

static QueueHandle_t s_txQueue = NULL;         ///< Hàng đợi TX không chặn (64 bản ghi BleMidiMsg).
static SemaphoreHandle_t s_ctrlMutex = NULL;   ///< Mutex bảo vệ chu trình khởi tạo/tắt ngăn xếp NimBLE.

static NimBLEServer* s_server = NULL;          ///< Con trỏ GATT Server hiện hành (bảo vệ bởi s_ctrlMutex).
static NimBLEService* s_service = NULL;        ///< Con trỏ GATT Service MIDI 1.0.
static NimBLECharacteristic* s_midiChar = NULL;///< Con trỏ Characteristic I/O dữ liệu BLE-MIDI.
static bool s_bleInited = false;               ///< true khi NimBLEDevice và GATT Service đã khởi tạo.

static std::atomic<bool> s_enabled(false);     ///< Cờ bật/tắt dịch vụ BLE-MIDI (đọc không khóa).
static std::atomic<bool> s_connected(false);   ///< Cờ có ít nhất một thiết bị trung tâm đang kết nối.
static std::atomic<bool> s_subscribed(false);  ///< Cờ máy khách đã bật CCCD Notify trên MIDI Characteristic.
static bool s_rxInSysEx = false;               ///< Trạng thái đang nằm trong chuỗi SysEx trải nhiều gói BLE.

// ============================================================================
// 3. ĐIỀU PHỐI SỰ KIỆN MIDI NHẬN TỪ BLE SANG BỘ ĐIỀU KHIỂN ỨNG DỤNG
// ============================================================================

/**
 * @brief Ánh xạ thông điệp MIDI đã giải mã sang lệnh nội bộ của đàn piano (`App`, `Settings`, `Audio`).
 *
 * Quy tắc xử lý:
 * - Bỏ qua hoàn toàn kênh 10 (ch == 9, chuẩn General MIDI Percussion/Trống) để tránh các
 *   tệp MIDI đa kênh phát ra nốt đàn không mong muốn ở kênh trống.
 * - Bỏ qua Program Change (0xC0) để bảo toàn nhạc cụ người dùng đã chọn trực tiếp trên đàn.
 * - Hỗ trợ CC 7 (Channel Volume: ánh xạ tuyến tính 0..127 -> 0..100%) và CC 120/123 (Panic).
 *
 * @param status Byte trạng thái MIDI (0x80..0xEF).
 * @param d1 Byte dữ liệu thứ nhất (7-bit).
 * @param d2 Byte dữ liệu thứ hai (7-bit; bằng 0 đối với thông điệp 1 byte dữ liệu).
 */
static void dispatchInboundMidi(uint8_t status, uint8_t d1, uint8_t d2) {
    uint8_t hi = (uint8_t)(status & 0xF0U); // Nibble cao: loại thông điệp MIDI
    uint8_t ch = (uint8_t)(status & 0x0FU); // Nibble thấp: chỉ số kênh MIDI 0..15 (tương ứng kênh 1..16)
    if (hi == 0x90U && d2 > 0) {
        if (ch == 9U) {
            return; // Lọc bỏ kênh 10 (bộ gõ/trống chuẩn General MIDI)
        }
        // Báo có hoạt động người dùng để ngăn hệ thống tự động đi vào chế độ ngủ
        Power.notifyActivity();
        AppCmd cmd = {AppCmdType::MidiNoteOn, d1, d2};
        App.postCommand(cmd);
    } else if (hi == 0x80U || (hi == 0x90U && d2 == 0)) {
        // Chuẩn MIDI cho phép Note On với velocity = 0 đóng vai trò Note Off
        if (ch == 9U) {
            return; // Lọc bỏ kênh 10 (General MIDI Percussion)
        }
        AppCmd cmd = {AppCmdType::MidiNoteOff, d1, 0};
        App.postCommand(cmd);
    } else if (hi == 0xC0U) {
        // Giữ nguyên nhạc cụ người dùng đã chọn trên đàn (tránh phần mềm BLE-MIDI gửi Program Change làm đổi tiếng)
        ESP_LOGD(TAG, "Ignored BLE-MIDI Program Change ch=%u prog=%u",
                 (unsigned)ch, (unsigned)d1);
    } else if (hi == 0xB0U) {
        if (d1 == 7U) {
            // CC 7 (Channel Volume): quy đổi 0..127 sang 0..100% có làm tròn (+63 tương đương +0.5 bước)
            uint8_t pct = (uint8_t)(((uint16_t)d2 * 100U + 63U) / 127U);
            Settings::setVolume(pct);
            Audio.setVolume(pct);
            Settings::requestSave();
        } else if (d1 == 120U || d1 == 123U) {
            // CC 120 (All Sound Off) hoặc CC 123 (All Notes Off): ngắt khẩn cấp mọi nốt đang phát
            AppCmd cmd = {AppCmdType::Panic, 0, 0};
            App.postCommand(cmd);
        }
    }
}

// ============================================================================
// 4. BỘ GIẢI MÃ KHUNG CHUẨN BLUETOOTH LE MIDI 1.0 (MMA)
// ============================================================================

/**
 * @brief Giải mã đầy đủ một gói ATT Write theo đặc tả Bluetooth LE MIDI 1.0 (MMA).
 *
 * Định dạng khung gói tin BLE-MIDI 1.0:
 * - Byte 0 (Header): `1 0 T12..T7` (bit 7 = 1, mang 6 bit cao của dấu thời gian 13-bit).
 * - Theo sau là một hoặc nhiều bản ghi sự kiện MIDI dạng:
 *   + `[TimestampLow (1 T6..T0)] [Status (1xxx xxxx)] [Data1] [Data2]`
 *   + Hoặc sự kiện nối tiếp dùng Running Status (bỏ qua byte Status khi cùng loại/kênh)
 *   + Hoặc thông điệp System Realtime (0xF8..0xFF, xen giữa mà không hủy Running Status)
 *   + Hoặc thông điệp System Common (0xF1..0xF3, hủy Running Status và tiêu thụ 1..2 byte)
 *   + Hoặc chuỗi SysEx bắt đầu bằng 0xF0 và kết thúc bằng `[Ts] 0xF7` (có thể trải qua nhiều gói BLE).
 *
 * @param data Con trỏ tới payload GATT Write nhận từ thiết bị trung tâm.
 * @param len Độ dài payload tính bằng byte (gói hợp lệ cần tối thiểu 2 byte và bit 7 của byte 0 = 1).
 */
static void parseBleMidiPacket(const uint8_t* data, size_t len) {
    if (len < 2 || (data[0] & 0x80U) == 0) {
        return;
    }
    size_t i = 1; // Bỏ qua byte Header (bit 7 = 1, chứa 6 bit cao của timestamp)
    uint8_t runningStatus = 0;

    // Tự phục hồi khi bị mất gói kết thúc SysEx: nếu gói mới khởi đầu bằng cặp [Ts][Status != 0xF7]
    // (cả 2 byte đều có bit 7 = 1) thì xác định chuỗi SysEx trước đã đứt và thoát chế độ SysEx
    if (s_rxInSysEx && len >= 3 && (data[1] & 0x80U) && (data[2] & 0x80U) && data[2] != 0xF7U) {
        s_rxInSysEx = false;
    }

    while (i < len) {
        // Khi đang ở giữa chuỗi SysEx nhiều gói: bỏ qua mọi byte thân cho đến khi gặp 0xF7 (EOX)
        if (s_rxInSysEx) {
            if (data[i] == 0xF7U) {
                // Kết thúc SysEx không kèm timestamp riêng
                s_rxInSysEx = false;
                i++;
            } else if ((data[i] & 0x80U) && (i + 1 < len) && data[i + 1] == 0xF7U) {
                // Kết thúc SysEx đúng chuẩn BLE-MIDI: [TimestampLow][0xF7]
                s_rxInSysEx = false;
                i += 2;
            } else {
                i++;
            }
            continue;
        }

        // Bỏ qua byte Timestamp Low (bit 7 = 1) đứng trước mỗi sự kiện mới trong gói
        if (data[i] & 0x80U) {
            i++;
            if (i >= len) break;
        }

        uint8_t status = 0;
        if (data[i] & 0x80U) {
            // Byte có bit 7 = 1 tại đây là Status byte mới (không phải dữ liệu)
            status = data[i++];
            if (status == 0xF0U) {
                // Bắt đầu thông điệp System Exclusive (SysEx): chuyển sang chế độ bỏ qua đến 0xF7
                s_rxInSysEx = true;
                runningStatus = 0;
                continue;
            }
            if (status >= 0xF8U) {
                // System Realtime (Timing Clock 0xF8, Active Sensing 0xFE, ...): 0 byte dữ liệu,
                // theo chuẩn MIDI 1.0 KHÔNG làm xóa runningStatus hiện hành
                continue;
            }
            if (status >= 0xF0U) {
                // System Common (0xF1..0xF7): xóa runningStatus và bỏ qua đúng số byte dữ liệu
                // để con trỏ `i` không bị lệch làm mất các sự kiện nốt nằm phía sau trong cùng gói
                runningStatus = 0;
                if (status == 0xF1U || status == 0xF3U) {
                    // 0xF1 (MTC Quarter Frame) và 0xF3 (Song Select): 1 byte dữ liệu 7-bit
                    if (i < len && (data[i] & 0x80U) == 0) i++;
                } else if (status == 0xF2U) {
                    // 0xF2 (Song Position Pointer): 2 byte dữ liệu 7-bit
                    if (i + 1 < len && (data[i] & 0x80U) == 0 && (data[i + 1] & 0x80U) == 0) i += 2;
                }
                continue;
            }
            // Channel Voice/Mode status (0x80..0xEF): lưu lại làm runningStatus cho sự kiện kế tiếp
            runningStatus = status;
        } else {
            // Byte có bit 7 = 0: dữ liệu nối tiếp sử dụng lại runningStatus trước đó
            if (runningStatus < 0x80U) {
                // Gói lỗi định dạng (chưa có status hợp lệ trước dữ liệu) -> dừng giải mã gói này
                break;
            }
            status = runningStatus;
        }

        // Trích xuất đúng số byte dữ liệu 7-bit theo nibble cao của byte status
        uint8_t hi = (uint8_t)(status & 0xF0U);
        if (hi == 0xC0U || hi == 0xD0U) {
            // Program Change (0xC0) / Channel Pressure (0xD0): 1 byte dữ liệu
            if (i >= len || (data[i] & 0x80U)) break;
            uint8_t d1 = (uint8_t)(data[i++] & 0x7FU);
            dispatchInboundMidi(status, d1, 0);
        } else if (hi == 0x80U || hi == 0x90U || hi == 0xA0U || hi == 0xB0U || hi == 0xE0U) {
            // Note Off / Note On / Poly Pressure / Control Change / Pitch Bend: 2 byte dữ liệu
            if (i + 1 >= len || (data[i] & 0x80U) || (data[i + 1] & 0x80U)) break;
            uint8_t d1 = (uint8_t)(data[i++] & 0x7FU);
            uint8_t d2 = (uint8_t)(data[i++] & 0x7FU);
            dispatchInboundMidi(status, d1, d2);
        } else {
            break;
        }
    }
}

// ============================================================================
// 5. BỘ XỬ LÝ SỰ KIỆN GAP & CALLBACK GATT SERVER / CHARACTERISTIC
// ============================================================================

/**
 * @brief Bộ xử lý sự kiện GAP tùy biến của NimBLE dùng cho chẩn đoán ngắt kết nối và mã hóa.
 * @param event Con trỏ cấu trúc sự kiện GAP từ ngăn xếp NimBLE host.
 * @param arg Tham số ngữ cảnh người dùng (không dùng).
 * @return Luôn trả về 0 theo quy ước callback của NimBLE.
 */
static int customGapHandler(ble_gap_event* event, void* arg) {
    (void)arg;
    if (event == NULL) {
        return 0;
    }
    if (event->type == BLE_GAP_EVENT_DISCONNECT) {
        // Ghi log địa chỉ thiết bị đối tác và mã lý do HCI (8 bit thấp) khi rớt kết nối
        NimBLEAddress addr(event->disconnect.conn.peer_ota_addr);
        ESP_LOGI(TAG, "Disconnect peer=%s reason=0x%02X (%d)",
                 addr.toString().c_str(),
                 (unsigned)(event->disconnect.reason & 0xFF),
                 event->disconnect.reason);
    } else if (event->type == BLE_GAP_EVENT_ENC_CHANGE) {
        // Theo dõi kết quả đàm phán mã hóa liên kết BLE (status != 0 báo hiệu lỗi ghép nối/khóa)
        if (event->enc_change.status != 0) {
            ESP_LOGW(TAG, "Enc change status=%d", event->enc_change.status);
        } else {
            ESP_LOGD(TAG, "Enc change status=%d", event->enc_change.status);
        }
    }
    return 0;
}

/**
 * @brief Callback vòng đời kết nối GATT Server (chạy trong ngữ cảnh NimBLE host task).
 */
class PianoBleServerCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* srv, ble_gap_conn_desc* desc) override {
        (void)srv;
        s_connected.store(true, std::memory_order_release);
        NimBLEAddress addr(desc->peer_ota_addr);
        // Mỗi đơn vị conn_itvl theo chuẩn BLE bằng 1.25 ms
        ESP_LOGI(TAG, "Connected peer=%s itvl=%.2fms",
                 addr.toString().c_str(),
                 (double)desc->conn_itvl * 1.25);
    }

    void onDisconnect(NimBLEServer* srv, ble_gap_conn_desc* desc) override {
        (void)desc;
        // Chỉ hạ cờ kết nối/đăng ký khi không còn bất kỳ máy khách nào nối tới server
        bool stillConn = (srv->getConnectedCount() > 0);
        s_connected.store(stillConn, std::memory_order_release);
        if (!stillConn) {
            s_subscribed.store(false, std::memory_order_release);
            s_rxInSysEx = false; // Đặt lại bộ giải mã SysEx cho phiên kết nối kế tiếp
        }
    }

    void onMTUChange(uint16_t mtu, ble_gap_conn_desc* desc) override {
        (void)desc;
        ESP_LOGD(TAG, "MTU=%u", (unsigned)mtu);
    }

    void onAuthenticationComplete(ble_gap_conn_desc* desc) override {
        ESP_LOGD(TAG, "Auth complete enc=%u bonded=%u",
                 (unsigned)desc->sec_state.encrypted,
                 (unsigned)desc->sec_state.bonded);
    }
};

/**
 * @brief Callback xử lý thao tác GATT Read/Write/Subscribe trên MIDI Data I/O Characteristic.
 */
class PianoBleMidiCharCallbacks : public NimBLECharacteristicCallbacks {
    void onRead(NimBLECharacteristic* ch, ble_gap_conn_desc* desc) override {
        (void)desc;
        // Chuẩn Bluetooth LE MIDI 1.0 (MMA): phản hồi GATT Read bằng gói rỗng (0 byte)
        ch->setValue((const uint8_t*)nullptr, 0);
    }

    void onWrite(NimBLECharacteristic* ch, ble_gap_conn_desc* desc) override {
        (void)desc;
        if (!s_enabled.load(std::memory_order_acquire)) {
            return;
        }
        NimBLEAttValue val = ch->getValue();
        if (val.size() > 0) {
            parseBleMidiPacket(val.data(), val.size());
        }
    }

    void onSubscribe(NimBLECharacteristic* ch, ble_gap_conn_desc* desc, uint16_t subValue) override {
        (void)desc;
        // Cập nhật cờ s_subscribed để pollTx() chỉ phát Notify khi có máy khách đã bật CCCD
        bool sub = (ch->getSubscribedCount() > 0);
        s_subscribed.store(sub, std::memory_order_release);
        ESP_LOGI(TAG, "Subscribe=%u (notify %s)",
                 (unsigned)subValue,
                 sub ? "ON" : "OFF");
    }
};

static PianoBleServerCallbacks s_serverCb;
static PianoBleMidiCharCallbacks s_charCb;

/**
 * @brief Đẩy một thông điệp MIDI 3 byte vào hàng đợi TX không chặn (`xTicksToWait = 0`).
 * @note Bỏ qua ngay lập tức nếu BLE-MIDI chưa bật, chưa kết nối hoặc chưa bật GATT Notify.
 */
static void enqueueTx(uint8_t status, uint8_t d1, uint8_t d2) {
    if (!s_enabled.load(std::memory_order_acquire) ||
        !s_connected.load(std::memory_order_acquire) ||
        !s_subscribed.load(std::memory_order_acquire) ||
        s_txQueue == NULL) {
        return;
    }
    BleMidiMsg msg = {status, d1, d2};
    xQueueSend(s_txQueue, &msg, 0);
}

} // namespace

// ============================================================================
// 6. CÁC PHƯƠNG THỨC CÔNG KHAI CỦA BleMidiManager
// ============================================================================

void BleMidiManager::begin() {
    if (s_ctrlMutex == NULL) {
        s_ctrlMutex = xSemaphoreCreateMutex();
    }
    if (s_txQueue == NULL) {
        // Hàng đợi 64 sự kiện đủ hấp thụ các hợp âm/chạy ngón nhanh giữa hai chu kỳ pollTx()
        s_txQueue = xQueueCreate(64, sizeof(BleMidiMsg));
    }
}

bool BleMidiManager::setEnabled(bool enable) {
    if (s_ctrlMutex == NULL) {
        begin();
    }
    // Tắt WiFiProv (Bluedroid) TRƯỚC khi lấy s_ctrlMutex để tránh xung đột BT controller
    // và ngăn nguy cơ đảo thứ tự khóa (deadlock) giữa s_ctrlMutex và s_provMutex
    if (enable && BleProvision.isActive()) {
        ESP_LOGI(TAG, "Stopping WiFiProv (Bluedroid) before starting NimBLE...");
        BleProvision.stop();
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    if (s_ctrlMutex == NULL || xSemaphoreTake(s_ctrlMutex, pdMS_TO_TICKS(1500)) != pdTRUE) {
        return false;
    }

    // Tránh thao tác dư thừa nếu ngăn xếp đã ở đúng trạng thái yêu cầu
    if (enable == s_enabled.load(std::memory_order_acquire)) {
        xSemaphoreGive(s_ctrlMutex);
        return true;
    }

    if (enable) {
        if (!s_bleInited) {
            NimBLEDevice::init(BLE_MIDI_DEVICE_NAME);
            NimBLEDevice::setPower(ESP_PWR_LVL_P9); // Công suất phát tối đa +9 dBm cho liên kết ổn định
            NimBLEDevice::setMTU(185);              // MTU đủ lớn cho gói đa sự kiện hoặc SysEx
            NimBLEDevice::setCustomGapHandler(customGapHandler);
            // Chính sách bảo mật linh hoạt: bật bonding & Secure Connections (không ép MITM)
            // với năng lực I/O không hiển thị/nhập liệu -> thiết bị trung tâm có thể kết nối
            // trực tiếp không cần ghép nối cấp hệ điều hành, đồng thời vẫn chấp nhận ghép nối
            // Just-Works theo chuẩn BLE khi máy khách yêu cầu mã hóa liên kết
            NimBLEDevice::setSecurityAuth(true, false, true);
            NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);

            s_server = NimBLEDevice::createServer();
            s_server->setCallbacks(&s_serverCb, false);
            s_server->advertiseOnDisconnect(true); // Tự phát quảng bá lại khi máy khách ngắt kết nối

            s_service = s_server->createService(BLE_MIDI_SERVICE_UUID);
            s_midiChar = s_service->createCharacteristic(
                BLE_MIDI_CHAR_UUID,
                NIMBLE_PROPERTY::READ |
                NIMBLE_PROPERTY::WRITE |
                NIMBLE_PROPERTY::NOTIFY |
                NIMBLE_PROPERTY::WRITE_NR
            );
            s_midiChar->setCallbacks(&s_charCb);
            s_midiChar->setValue((const uint8_t*)nullptr, 0);
            s_service->start();

            // Đóng gói quảng bá BLE Legacy (giới hạn 31 byte/gói):
            // - Gói Adv: Flags (3B) + 128-bit MIDI Service UUID (18B) = 21B <= 31B
            // - Gói Scan Response: Tên thiết bị (16B) + Slave Connection Interval Range (6B) <= 31B
            NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
            NimBLEAdvertisementData advData;
            advData.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
            advData.setCompleteServices(NimBLEUUID(BLE_MIDI_SERVICE_UUID));
            adv->setAdvertisementData(advData);

            NimBLEAdvertisementData scanResp;
            scanResp.setName(BLE_MIDI_DEVICE_NAME);
            // Tham số chu kỳ kết nối ưa thích: 0x06 * 1.25 = 7.5 ms đến 0x12 * 1.25 = 22.5 ms
            scanResp.setPreferredParams(0x06, 0x12);
            adv->setScanResponseData(scanResp);
            adv->setScanResponse(true);

            s_bleInited = true;
        }

        s_enabled.store(true, std::memory_order_release);
        NimBLEDevice::startAdvertising();
        ESP_LOGI(TAG, "NimBLE enabled as '%s' (%s, free heap=%lu B)",
                 BLE_MIDI_DEVICE_NAME,
                 NimBLEDevice::getAddress().toString().c_str(),
                 (unsigned long)ESP.getFreeHeap());
    } else {
        s_enabled.store(false, std::memory_order_release);
        if (s_bleInited) {
            if (s_server != NULL) {
                // Tắt tự quảng bá lại trước khi chủ động ngắt mọi thiết bị đang kết nối
                s_server->advertiseOnDisconnect(false);
                std::vector<uint16_t> peers = s_server->getPeerDevices();
                for (uint16_t connId : peers) {
                    s_server->disconnect(connId);
                }
            }
            NimBLEDevice::stopAdvertising();
            vTaskDelay(pdMS_TO_TICKS(50)); // Cho phép gói Disconnect hoàn tất trước khi deinit
            // Tắt hẳn NimBLE + BT controller và giải phóng toàn bộ đối tượng server/adv (clearAll = true)
            NimBLEDevice::deinit(true);
            s_midiChar = NULL;
            s_service = NULL;
            s_server = NULL;
            s_bleInited = false;
        }
        s_connected.store(false, std::memory_order_release);
        s_subscribed.store(false, std::memory_order_release);
        // Xả sạch hàng đợi TX tồn đọng để không phát sót nốt cũ khi bật lại
        if (s_txQueue != NULL) {
            BleMidiMsg drop;
            while (xQueueReceive(s_txQueue, &drop, 0) == pdTRUE) {}
        }
        ESP_LOGI(TAG, "Disabled & stack freed (free heap=%lu B)",
                 (unsigned long)ESP.getFreeHeap());
    }

    xSemaphoreGive(s_ctrlMutex);
    return true;
}

bool BleMidiManager::toggle() {
    bool next = !isEnabled();
    setEnabled(next);
    return isEnabled();
}

bool BleMidiManager::isEnabled() const {
    return s_enabled.load(std::memory_order_acquire);
}

bool BleMidiManager::isConnected() const {
    return s_connected.load(std::memory_order_acquire);
}

void BleMidiManager::sendNoteOn(uint8_t midiNote, uint8_t velocity) {
    // Đóng gói chuẩn MIDI Note On (0x9n) và che 7-bit dữ liệu (bit 7 luôn = 0)
    enqueueTx((uint8_t)(0x90U | (USB_MIDI_CHANNEL & 0x0FU)),
              (uint8_t)(midiNote & 0x7FU),
              (uint8_t)(velocity & 0x7FU));
}

void BleMidiManager::sendNoteOff(uint8_t midiNote) {
    // Đóng gói chuẩn MIDI Note Off (0x8n) với lực nhả velocity = 0
    enqueueTx((uint8_t)(0x80U | (USB_MIDI_CHANNEL & 0x0FU)),
              (uint8_t)(midiNote & 0x7FU),
              0x00U);
}

void BleMidiManager::sendAllNotesOff() {
    // Đóng gói Control Change CC 123 (All Notes Off) trên kênh MIDI cấu hình
    enqueueTx((uint8_t)(0xB0U | (USB_MIDI_CHANNEL & 0x0FU)), 123U, 0x00U);
}

void BleMidiManager::clearBonds() {
    if (!s_bleInited) {
        ESP_LOGW(TAG, "Enable BLE first, then run BLE CLEAR");
        return;
    }
    int n = NimBLEDevice::getNumBonds();
    NimBLEDevice::deleteAllBonds();
    ESP_LOGI(TAG, "Cleared %d bonded device(s)", n);
}

void BleMidiManager::pollTx() {
    if (s_txQueue == NULL) {
        return;
    }

    BleMidiMsg msg;
    // Nếu liên kết chưa sẵn sàng gửi Notify: xả bỏ toàn bộ gói cũ trong hàng đợi TX
    if (!s_enabled.load(std::memory_order_acquire) ||
        !s_connected.load(std::memory_order_acquire) ||
        !s_subscribed.load(std::memory_order_acquire) ||
        s_midiChar == NULL) {
        while (xQueueReceive(s_txQueue, &msg, 0) == pdTRUE) {}
        return;
    }

    // Giới hạn tối đa 8 gói Notify mỗi chu kỳ pollTx() để tránh tràn bộ đệm mbuf BLE
    // và giữ độ trễ vòng lặp UsbTask ổn định
    uint8_t sent = 0;
    while (sent < 8 && xQueueReceive(s_txQueue, &msg, 0) == pdTRUE) {
        // Khung chuẩn Bluetooth LE MIDI 1.0 (5 byte cho mỗi sự kiện MIDI 3 byte):
        // - ts: dấu thời gian 13-bit đơn vị 1 ms (0..8191 ms, xoay vòng theo & 0x1FFF)
        // - pkt[0]: Header byte        = 1 0 [ts12..ts7]  (0x80 | ((ts >> 7) & 0x3F))
        // - pkt[1]: Timestamp Low byte = 1   [ts6..ts0]   (0x80 | (ts & 0x7F))
        // - pkt[2..4]: Status, Data1, Data2
        uint32_t ts = millis() & 0x1FFFUL;
        uint8_t pkt[5];
        pkt[0] = (uint8_t)(0x80U | ((ts >> 7) & 0x3FU));
        pkt[1] = (uint8_t)(0x80U | (ts & 0x7FU));
        pkt[2] = msg.status;
        pkt[3] = msg.d1;
        pkt[4] = msg.d2;
        s_midiChar->notify(pkt, sizeof(pkt), true);
        sent++;
    }
}
