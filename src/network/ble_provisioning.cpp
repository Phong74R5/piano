/**
 * @file ble_provisioning.cpp
 * @brief Cài đặt cấp phát thông tin Wi-Fi qua BLE sử dụng Espressif WiFiProv (Bluedroid + Security 1).
 *
 * Kiến trúc & đồng tồn tại giữa Bluedroid (WiFiProv) và NimBLE (BLE-MIDI):
 * - Thư viện WiFiProv của Arduino-ESP32 2.0.x dựa trên ngăn xếp Bluedroid, còn BleMidi
 *   dựa trên NimBLE; hai ngăn xếp này dùng chung bộ điều khiển Bluetooth phần cứng duy nhất
 *   nên được thiết kế luân phiên độc quyền (mutually exclusive):
 *   1. Trước khi khởi chạy WiFiProv, start() gọi BleMidi.setEnabled(false) NGOÀI s_provMutex
 *      (tránh đảo thứ tự khóa/deadlock với s_ctrlMutex) và tạm dừng NetOta để thu hồi RAM.
 *   2. Khởi tạo WiFiProv BẮT BUỘC dùng WIFI_PROV_SCHEME_HANDLER_NONE (không dùng FREE_BTDM/FREE_BLE)
 *      và releaseBluedroidController() KHÔNG gọi esp_bt_mem_release(), nhằm bảo toàn vùng nhớ
 *      BT controller cho phép NimBLE BLE-MIDI khởi động lại bình thường mà không cần reboot.
 *   3. Khi kết thúc phiên (ARDUINO_EVENT_PROV_DEINIT), thao tác lưu NVS và tắt Bluedroid
 *      được trì hoãn 250 ms rồi thực thi trong poll() (ngữ cảnh UsbTask, Core 1) thay vì
 *      chạy trực tiếp bên trong event loop của ESP-IDF/Wi-Fi để tránh race condition nội bộ.
 *
 * Cơ chế vá lỗi quét AP trên Arduino-ESP32 2.0.17:
 * - Bọc hàm linker (`--wrap=_ZN13WiFiScanClass9_scanDoneEv`) ngăn WiFiScanClass tự ý gọi
 *   esp_wifi_scan_get_ap_records() cướp bộ đệm kết quả quét Wi-Fi của wifi_prov_mgr.
 *
 * Đồng bộ đa luồng:
 * - s_provMutex: bảo vệ vòng đời start()/stop()/poll() và lời gọi xuống Bluedroid/wifi_prov_mgr.
 * - s_spin (portMUX_TYPE): spinlock ngắn bảo vệ bản chụp trạng thái (s_state, s_version, s_ssid,
 *   s_pass, s_msg) giữa Arduino Wi-Fi event callback và các task đọc UI/CLI.
 * - Cờ nguyên tử (s_active, s_provRunning, s_cleanupPending, s_savePending) sử dụng acquire/release.
 */

#include "network/ble_provisioning.h"
#include "core/app_log.h"
#include "core/config.h"
#include "network/ble_midi.h"
#include "network/net_ota_manager.h"

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiProv.h>
#include <atomic>
#include <esp_bt.h>
#include <esp_bt_main.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <stdio.h>
#include <string.h>
#include <wifi_provisioning/manager.h>

BleProvisioning BleProvision;

// ============================================================================
// 1. VÁ LỖI LINKER WRAP CHO WiFiScanClass::_scanDone() TRÊN ARDUINO-ESP32 2.0.17
// ============================================================================

/**
 * @brief Bọc ký hiệu linker `WiFiScanClass::_scanDone()` để bảo vệ kết quả quét AP của WiFiProv.
 *
 * Nguyên nhân: Trong Arduino-ESP32 2.0.17, `WiFiScanClass::_scanDone()` không kiểm tra cờ
 * `WIFI_SCANNING_BIT` trước khi gọi `esp_wifi_scan_get_ap_records()`, dẫn đến việc nó tự
 * đọc và giải phóng danh sách AP do `wifi_prov_mgr` khởi xướng trước khi `wifi_prov_mgr`
 * kịp trả về danh sách mạng Wi-Fi cho ứng dụng cấu hình BLE.
 */
extern "C" void __real__ZN13WiFiScanClass9_scanDoneEv();
extern "C" void __wrap__ZN13WiFiScanClass9_scanDoneEv() {
    if (BleProvision.isActive() || (WiFiGenericClass::getStatusBits() & WIFI_SCANNING_BIT) == 0) {
        return;
    }
    __real__ZN13WiFiScanClass9_scanDoneEv();
}

namespace {

// ============================================================================
// 2. TÀI NGUYÊN ĐỒNG BỘ & BIẾN TRẠNG THÁI NỘI BỘ
// ============================================================================

static const char* const TAG = "BLE-PROV";
static SemaphoreHandle_t s_provMutex = NULL;               ///< Mutex tuần tự hóa start(), stop() và poll().
static portMUX_TYPE s_spin = portMUX_INITIALIZER_UNLOCKED; ///< Spinlock bảo vệ trạng thái chia sẻ với UI/callback.

static bool s_eventRegistered = false;                 ///< Đảm bảo chỉ đăng ký WiFi.onEvent() một lần duy nhất.
static std::atomic<bool> s_active(false);              ///< true trong suốt phiên provisioning cho tới khi dọn xong.
static std::atomic<bool> s_provRunning(false);         ///< true khi wifi_prov_mgr đang chạy và chưa bị deinit.
static std::atomic<bool> s_cleanupPending(false);      ///< true khi cần poll() giải phóng Bluedroid sau trễ 250 ms.
static std::atomic<bool> s_savePending(false);         ///< true khi cần lưu SSID/mật khẩu vừa kết nối vào NVS.
static uint32_t s_cleanupAtMs = 0;                     ///< Mốc millis() dự kiến thực hiện dọn dẹp Bluedroid.

static BleProvState s_state = BleProvState::Idle;      ///< Trạng thái hiện tại của máy trạng thái provisioning.
static uint32_t s_version = 0;                         ///< Số phiên bản tăng sau mỗi chuyển trạng thái cho UI.
static char s_service[20] = "";                        ///< Tên dịch vụ quảng bá BLE ("PROV_XXXXXX").
static char s_pop[12] = "";                            ///< Mã xác thực PoP ("XXXXXX", 24-bit từ eFuse MAC).
static char s_ssid[64] = "";                           ///< Bộ đệm tạm lưu SSID nhận từ ứng dụng cấu hình.
static char s_pass[64] = "";                           ///< Bộ đệm tạm lưu mật khẩu Wi-Fi (xóa sạch bằng memset sau khi dùng).
static char s_msg[40] = "Ready";                       ///< Thông điệp trạng thái ngắn hiển thị lên LCD.
static bool s_received = false;                        ///< true nếu đã nhận được SSID khác rỗng trong phiên hiện tại.
static bool s_credSuccess = false;                     ///< true nếu Wi-Fi STA xác thực kết nối thành công với thông tin mới.

// ============================================================================
// 3. CÁC HÀM TRỢ GIÚP NỘI BỘ (ĐỊNH DANH, TRẠNG THÁI & THU HỒI BLUEDROID)
// ============================================================================

/**
 * @brief Khởi tạo lười mutex điều phối `s_provMutex` nếu chưa tồn tại.
 */
static void ensureMutex() {
    if (s_provMutex == NULL) {
        s_provMutex = xSemaphoreCreateMutex();
    }
}

/**
 * @brief Sinh tên dịch vụ BLE (`PROV_XXXXXX`) và mã PoP (`XXXXXX`) cố định từ 24 bit cao của eFuse MAC.
 */
static void initIdentifiers() {
    if (s_service[0] != '\0') {
        return;
    }
    const uint32_t id = (uint32_t)((ESP.getEfuseMac() >> 24) & 0xFFFFFFULL);
    snprintf(s_service, sizeof(s_service), "PROV_%06X", (unsigned)id);
    snprintf(s_pop, sizeof(s_pop), "%06X", (unsigned)id);
}

/**
 * @brief Cập nhật trạng thái, thông điệp hiển thị và tăng `s_version` (yêu cầu caller đang giữ `s_spin`).
 */
static void setStateLocked(BleProvState st, const char* msg) {
    s_state = st;
    if (msg != nullptr) {
        strlcpy(s_msg, msg, sizeof(s_msg));
    }
    s_version++;
}

/**
 * @brief Cập nhật trạng thái provisioning an toàn dưới spinlock `s_spin`.
 */
static void setState(BleProvState st, const char* msg) {
    portENTER_CRITICAL(&s_spin);
    setStateLocked(st, msg);
    portEXIT_CRITICAL(&s_spin);
}

/**
 * @brief Đưa ngăn xếp Bluedroid và bộ điều khiển Bluetooth phần cứng về trạng thái IDLE.
 *
 * Trình tự tắt đúng theo máy trạng thái ESP-IDF:
 * `bluedroid_disable -> bluedroid_deinit -> bt_controller_disable -> bt_controller_deinit`.
 *
 * @note TUYỆT ĐỐI KHÔNG gọi `esp_bt_mem_release()` vì vùng nhớ đã giải phóng cho BT không thể
 *       cấp phát lại lúc chạy, sẽ làm NimBLE BLE-MIDI không thể khởi động nếu chưa reboot.
 */
static void releaseBluedroidController() {
#if CONFIG_BLUEDROID_ENABLED
    esp_bluedroid_status_t bdSt = esp_bluedroid_get_status();
    if (bdSt == ESP_BLUEDROID_STATUS_ENABLED) {
        esp_err_t err = esp_bluedroid_disable();
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "esp_bluedroid_disable err=%d", (int)err);
        }
        bdSt = esp_bluedroid_get_status();
    }
    if (bdSt == ESP_BLUEDROID_STATUS_INITIALIZED) {
        esp_err_t err = esp_bluedroid_deinit();
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "esp_bluedroid_deinit err=%d", (int)err);
        }
    }

    esp_bt_controller_status_t ctSt = esp_bt_controller_get_status();
    if (ctSt == ESP_BT_CONTROLLER_STATUS_ENABLED) {
        esp_err_t err = esp_bt_controller_disable();
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "esp_bt_controller_disable err=%d", (int)err);
        }
        ctSt = esp_bt_controller_get_status();
    }
    if (ctSt == ESP_BT_CONTROLLER_STATUS_INITED) {
        esp_err_t err = esp_bt_controller_deinit();
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "esp_bt_controller_deinit err=%d", (int)err);
        }
    }
#endif
}

// ============================================================================
// 4. BỘ XỬ LÝ SỰ KIỆN ARDUINO WI-FI / WIFI_PROV
// ============================================================================

/**
 * @brief Callback nhận các sự kiện vòng đời provisioning từ vòng lặp sự kiện Wi-Fi của Arduino-ESP32.
 *
 * Chạy trong ngữ cảnh task sự kiện mạng của Arduino; tránh ghi NVS nặng hoặc deinit
 * Bluedroid trực tiếp trong callback mà ủy thác sang `BleProvisioning::poll()`.
 *
 * @param event Con trỏ cấu trúc sự kiện Arduino Wi-Fi/Prov.
 */
static void onProvisionEvent(arduino_event_t* event) {
    if (event == NULL) {
        return;
    }

    switch (event->event_id) {
    case ARDUINO_EVENT_PROV_START:
        // Dịch vụ BLE GATT Provisioning đã bắt đầu phát quảng bá
        s_provRunning.store(true, std::memory_order_release);
        setState(BleProvState::Advertising, "Scan QR or BLE");
        ESP_LOGI(TAG, "Advertising '%s' | PoP: %s", s_service, s_pop);
        break;

    case ARDUINO_EVENT_WIFI_SCAN_DONE:
        // Ghi log số lượng điểm truy cập quét được để chẩn đoán quá trình dò mạng
        if (s_active.load(std::memory_order_acquire)) {
            ESP_LOGI(TAG, "Wi-Fi scan done: %u AP(s) found",
                     (unsigned)event->event_info.wifi_scan_done.number);
        }
        break;

    case ARDUINO_EVENT_PROV_CRED_RECV:
        // Đã nhận SSID và mật khẩu đã giải mã từ ứng dụng cấu hình; wifi_prov_mgr đang thử kết nối AP
        portENTER_CRITICAL(&s_spin);
        snprintf(s_ssid, sizeof(s_ssid), "%s",
                 (const char*)event->event_info.prov_cred_recv.ssid);
        snprintf(s_pass, sizeof(s_pass), "%s",
                 (const char*)event->event_info.prov_cred_recv.password);
        s_received = (s_ssid[0] != '\0');
        s_credSuccess = false;
        setStateLocked(BleProvState::Connecting, "Connecting WiFi...");
        portEXIT_CRITICAL(&s_spin);
        ESP_LOGI(TAG, "Credentials received for SSID '%s'", s_ssid);
        break;

    case ARDUINO_EVENT_PROV_CRED_FAIL: {
        // Kết nối thử thất bại: phân biệt sai mật khẩu (AUTH_ERROR) và không tìm thấy AP
        wifi_prov_sta_fail_reason_t reason = event->event_info.prov_fail_reason;
        const char* errMsg = (reason == WIFI_PROV_STA_AUTH_ERROR)
                           ? "Wrong pass, retry"
                           : "AP not found, retry";
        ESP_LOGW(TAG, "Failed (%s); resetting state for retry", errMsg);
        portENTER_CRITICAL(&s_spin);
        s_credSuccess = false;
        s_received = false;
        memset(s_pass, 0, sizeof(s_pass)); // Xóa mật khẩu sai khỏi RAM ngay lập tức
        setStateLocked(BleProvState::Failed, errMsg);
        portEXIT_CRITICAL(&s_spin);
        // Đặt lại máy trạng thái wifi_prov_mgr để người dùng nhập lại mà không cần mở lại BLE
        wifi_prov_mgr_reset_sm_state_on_failure();
        break;
    }

    case ARDUINO_EVENT_PROV_CRED_SUCCESS:
        // Wi-Fi STA đã xác thực và nhận IP thành công với thông tin vừa cấp phát
        portENTER_CRITICAL(&s_spin);
        s_credSuccess = true;
        setStateLocked(BleProvState::Success, "WiFi connected!");
        portEXIT_CRITICAL(&s_spin);
        ESP_LOGI(TAG, "Wi-Fi connected successfully");
        break;

    case ARDUINO_EVENT_PROV_END:
        // Lưu ý: lớp WiFiGeneric.cpp của Arduino đã tự gọi wifi_prov_mgr_deinit() trước khi phát sự kiện này
        s_provRunning.store(false, std::memory_order_release);
        ESP_LOGI(TAG, "Provisioning session ended");
        break;

    case ARDUINO_EVENT_PROV_DEINIT: {
        // Trình quản lý provisioning đã hoàn tất hủy: quyết định lưu NVS nếu kết nối thành công
        bool shouldSave = false;
        portENTER_CRITICAL(&s_spin);
        shouldSave = (s_received && s_credSuccess && s_ssid[0] != '\0');
        if (!shouldSave && s_state != BleProvState::Success) {
            setStateLocked(BleProvState::Idle, "Stopped");
        }
        portEXIT_CRITICAL(&s_spin);

        s_provRunning.store(false, std::memory_order_release);
        if (shouldSave) {
            s_savePending.store(true, std::memory_order_release);
        }
        // Dọn dẹp Bluedroid sau 250 ms ở ngoài event loop (trong poll()) để tránh race condition nội bộ IDF
        s_cleanupAtMs = millis() + 250UL;
        s_cleanupPending.store(true, std::memory_order_release);
        break;
    }

    default:
        break;
    }
}

} // namespace

// ============================================================================
// 5. CÁC PHƯƠNG THỨC CÔNG KHAI CỦA BleProvisioning
// ============================================================================

void BleProvisioning::beginIfNeeded() {
    initIdentifiers();
    // Không tự bật Bluedroid lúc boot để tiết kiệm RAM/pin; người dùng kích hoạt từ Settings -> Change WiFi hoặc CLI 'PROV ON'
}

bool BleProvisioning::start() {
#if !CONFIG_BLUEDROID_ENABLED
    ESP_LOGE(TAG, "Bluedroid is unavailable in this firmware build");
    return false;
#else
    initIdentifiers();
    ensureMutex();
    if (s_provMutex == NULL) {
        return false;
    }

    // Nếu phiên đang hoạt động bình thường (không ở trạng thái chờ dọn dẹp) thì trả về ngay
    if (s_active.load(std::memory_order_acquire) && !s_cleanupPending.load(std::memory_order_acquire)) {
        return true;
    }

    // Tắt BLE-MIDI (NimBLE) TRƯỚC khi khóa s_provMutex để tránh đảo thứ tự khóa (deadlock)
    // với s_ctrlMutex của BleMidi và chờ 100 ms cho bộ điều khiển BT dừng hoàn toàn
    if (BleMidi.isEnabled()) {
        ESP_LOGI(TAG, "Stopping BLE-MIDI (NimBLE) before starting WiFiProv (Bluedroid)...");
        BleMidi.setEnabled(false);
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    if (xSemaphoreTake(s_provMutex, pdMS_TO_TICKS(2000)) != pdTRUE) {
        return false;
    }

    // Hoàn tất thu hồi Bluedroid còn tồn đọng từ phiên trước (nếu poll() chưa kịp chạy)
    if (s_cleanupPending.load(std::memory_order_acquire)) {
        releaseBluedroidController();
        s_cleanupPending.store(false, std::memory_order_release);
        s_active.store(false, std::memory_order_release);
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    if (s_active.load(std::memory_order_acquire)) {
        xSemaphoreGive(s_provMutex);
        return true;
    }

    // Đảm bảo Bluedroid + BT controller ở trạng thái sạch (IDLE) trước khi WiFiProv khởi tạo
    releaseBluedroidController();

    // Đặt lại toàn bộ bộ đệm thông tin cũ và chuyển trạng thái hiển thị sang Advertising
    portENTER_CRITICAL(&s_spin);
    s_ssid[0] = '\0';
    memset(s_pass, 0, sizeof(s_pass));
    s_received = false;
    s_credSuccess = false;
    setStateLocked(BleProvState::Advertising, "Scan QR or BLE");
    portEXIT_CRITICAL(&s_spin);
    s_savePending.store(false, std::memory_order_release);

    if (!s_eventRegistered) {
        WiFi.onEvent(onProvisionEvent);
        s_eventRegistered = true;
    }

    s_active.store(true, std::memory_order_release);
    s_provRunning.store(true, std::memory_order_release);

    // Dừng MQTT trước để giải phóng ~15-20 KiB RAM cho Bluedroid và không spam lỗi DNS/TLS lúc đang đổi Wi-Fi
    NetOta.pauseForProvisioning();

    // Tắt auto-reconnect và đưa Wi-Fi STA về trạng thái rảnh hoàn toàn (không connecting/scanning)
    // kể cả khi trước đó đang mất mạng cũ (WL_DISCONNECTED) hoặc đang WIFI_OFF, tránh lỗi ESP_ERR_WIFI_STATE
    // làm WiFiProv không quét được danh sách AP.
    WiFi.setAutoReconnect(false);
    WiFi.mode(WIFI_STA);
    esp_wifi_scan_stop();
    WiFi.disconnect(false, false);
    vTaskDelay(pdMS_TO_TICKS(150));
    // Ngắt thêm lần nữa phòng trường hợp event DISCONNECTED cũ trong hàng đợi vừa kích hoạt reconnect
    esp_wifi_disconnect();
    esp_wifi_scan_stop();
    vTaskDelay(pdMS_TO_TICKS(50));

    char qrBuf[96];
    getQrPayload(qrBuf, sizeof(qrBuf));
    ESP_LOGI(TAG, "Starting WiFiProv BLE: name='%s' | PoP='%s' (free heap=%lu B, maxblk=%lu B)",
             s_service, s_pop, (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMaxAllocHeap());
    ESP_LOGI(TAG, "QR payload: %s", qrBuf);

    // Khởi chạy phiên cấp phát Wi-Fi qua BLE theo chuẩn Espressif Security 1 (Curve25519 + AES-CTR + PoP).
    // - BẮT BUỘC dùng WIFI_PROV_SCHEME_HANDLER_NONE (KHÔNG dùng FREE_BTDM/FREE_BLE) để không giải phóng
    //   vĩnh viễn vùng nhớ BLE của NimBLE BLE-MIDI.
    // - Tham số cuối reset_provisioned = true để luôn cho phép ghi đè mạng Wi-Fi mới.
    WiFiProv.beginProvision(WIFI_PROV_SCHEME_BLE,
                            WIFI_PROV_SCHEME_HANDLER_NONE,
                            WIFI_PROV_SECURITY_1,
                            s_pop,
                            s_service,
                            nullptr,
                            nullptr,
                            true);

    // Đảm bảo STA đã start ở chế độ WIFI_MODE_STA & sẵn sàng nhận lệnh scan sau reset_provisioned
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_start();

    // Kiểm tra hậu điều kiện xem Bluedroid đã thực sự chuyển sang trạng thái ENABLED chưa
    if (esp_bluedroid_get_status() != ESP_BLUEDROID_STATUS_ENABLED) {
        ESP_LOGE(TAG, "Failed to start Bluedroid provisioning stack");
        wifi_prov_mgr_deinit();
        releaseBluedroidController();
        s_provRunning.store(false, std::memory_order_release);
        s_active.store(false, std::memory_order_release);
        setState(BleProvState::Failed, "BLE start failed");
        xSemaphoreGive(s_provMutex);
        NetOta.resumeAfterProvisioning();
        return false;
    }

    ESP_LOGI(TAG, "Ready (free heap=%lu B, maxblk=%lu B)",
             (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMaxAllocHeap());
    xSemaphoreGive(s_provMutex);
    return true;
#endif
}

void BleProvisioning::stop() {
#if CONFIG_BLUEDROID_ENABLED
    ensureMutex();
    if (s_provMutex == NULL || xSemaphoreTake(s_provMutex, pdMS_TO_TICKS(2500)) != pdTRUE) {
        return;
    }

    bool wasActive = s_active.load(std::memory_order_acquire) ||
                     s_provRunning.load(std::memory_order_acquire) ||
                     s_cleanupPending.load(std::memory_order_acquire);

    // Dừng và giải phóng wifi_prov_mgr nếu phiên vẫn đang chạy
    if (s_provRunning.load(std::memory_order_acquire)) {
        wifi_prov_mgr_stop_provisioning();
        vTaskDelay(pdMS_TO_TICKS(150));
        wifi_prov_mgr_deinit();
        vTaskDelay(pdMS_TO_TICKS(150));
        s_provRunning.store(false, std::memory_order_release);
    }

    // Chỉ thu hồi Bluedroid + BT controller khi BLE-MIDI (NimBLE) không đang chiếm dụng BT
    if (wasActive ||
        esp_bluedroid_get_status() != ESP_BLUEDROID_STATUS_UNINITIALIZED ||
        esp_bt_controller_get_status() != ESP_BT_CONTROLLER_STATUS_IDLE) {
        if (!BleMidi.isEnabled()) {
            releaseBluedroidController();
        }
    }

    // Sao chép an toàn thông tin Wi-Fi (nếu vừa kết nối thành công) rồi xóa mật khẩu khỏi biến tĩnh
    char ssidCopy[64] = "";
    char passCopy[64] = "";
    bool doSave = s_savePending.exchange(false, std::memory_order_acq_rel);
    portENTER_CRITICAL(&s_spin);
    if (!doSave && s_received && s_credSuccess && s_ssid[0] != '\0') {
        doSave = true;
    }
    if (doSave) {
        strlcpy(ssidCopy, s_ssid, sizeof(ssidCopy));
        strlcpy(passCopy, s_pass, sizeof(passCopy));
    }
    memset(s_pass, 0, sizeof(s_pass));
    s_received = false;
    s_credSuccess = false;
    if (s_state != BleProvState::Success) {
        setStateLocked(BleProvState::Idle, "Stopped");
    }
    portEXIT_CRITICAL(&s_spin);

    s_cleanupPending.store(false, std::memory_order_release);
    s_active.store(false, std::memory_order_release);

    if (wasActive) {
        ESP_LOGI(TAG, "Stopped & Bluedroid released (free heap=%lu B)",
                 (unsigned long)ESP.getFreeHeap());
    }

    // Nhả mutex trước khi ghi NVS và đánh thức NetTask để tránh giữ khóa khi thao tác I/O
    xSemaphoreGive(s_provMutex);

    if (doSave && ssidCopy[0] != '\0') {
        NetOta.configureWifi(ssidCopy, passCopy);
        memset(passCopy, 0, sizeof(passCopy)); // Xóa mật khẩu tạm trên stack ngay sau khi lưu NVS
        ESP_LOGI(TAG, "Saved Wi-Fi '%s' to NVS & enabled NetOta", ssidCopy);
    }
    NetOta.resumeAfterProvisioning();
#endif
}

bool BleProvisioning::toggle() {
    if (isActive()) {
        stop();
        return false;
    }
    return start();
}

void BleProvisioning::poll() {
    // Đường đi nhanh không khóa khi không có tác vụ dọn dẹp trì hoãn
    if (!s_cleanupPending.load(std::memory_order_acquire)) {
        return;
    }
    // So sánh thời gian có dấu an toàn khi millis() tràn 32-bit (~49.7 ngày)
    if ((int32_t)(millis() - s_cleanupAtMs) < 0) {
        return;
    }

    ensureMutex();
    // Lấy mutex không chặn (timeout = 0) để không bao giờ làm trễ chu kỳ USB-MIDI trong UsbTask
    if (s_provMutex == NULL || xSemaphoreTake(s_provMutex, 0) != pdTRUE) {
        return;
    }

    if (s_cleanupPending.load(std::memory_order_acquire)) {
        char ssidCopy[64] = "";
        char passCopy[64] = "";
        bool doSave = s_savePending.exchange(false, std::memory_order_acq_rel);
        if (doSave) {
            portENTER_CRITICAL(&s_spin);
            strlcpy(ssidCopy, s_ssid, sizeof(ssidCopy));
            strlcpy(passCopy, s_pass, sizeof(passCopy));
            memset(s_pass, 0, sizeof(s_pass));
            s_received = false;
            s_credSuccess = false;
            portEXIT_CRITICAL(&s_spin);
        }

        // Giải phóng Bluedroid + BT controller về IDLE để BLE-MIDI (NimBLE) sẵn sàng sử dụng lại
        if (!BleMidi.isEnabled()) {
            releaseBluedroidController();
        }

        s_cleanupPending.store(false, std::memory_order_release);
        s_active.store(false, std::memory_order_release);
        portENTER_CRITICAL(&s_spin);
        s_version++; // Thông báo UiTask vẽ lại trạng thái mới sau khi hoàn tất thu hồi
        portEXIT_CRITICAL(&s_spin);

        ESP_LOGI(TAG, "Cleanup complete (free heap=%lu B); BLE-MIDI ready",
                 (unsigned long)ESP.getFreeHeap());

        // Nhả mutex trước khi lưu NVS và cho phép NetTask chạy lại
        xSemaphoreGive(s_provMutex);

        if (doSave && ssidCopy[0] != '\0') {
            NetOta.configureWifi(ssidCopy, passCopy);
            memset(passCopy, 0, sizeof(passCopy));
            ESP_LOGI(TAG, "Saved Wi-Fi '%s' to NVS & enabled NetOta", ssidCopy);
        }
        NetOta.resumeAfterProvisioning();
        return;
    }

    xSemaphoreGive(s_provMutex);
}

bool BleProvisioning::isActive() const {
    return s_active.load(std::memory_order_acquire);
}

void BleProvisioning::getStatus(BleProvStatus& out) const {
    initIdentifiers();
    // Chụp nhất quán nhóm biến thay đổi động dưới spinlock
    portENTER_CRITICAL(&s_spin);
    out.state = s_state;
    out.version = s_version;
    strlcpy(out.ssid, s_ssid, sizeof(out.ssid));
    strlcpy(out.message, s_msg, sizeof(out.message));
    portEXIT_CRITICAL(&s_spin);

    out.active = s_active.load(std::memory_order_acquire);
    strlcpy(out.serviceName, s_service, sizeof(out.serviceName));
    strlcpy(out.pop, s_pop, sizeof(out.pop));
}

void BleProvisioning::getQrPayload(char* out, size_t outSz) const {
    if (out == nullptr || outSz == 0) {
        return;
    }
    initIdentifiers();
    // Định dạng JSON chuẩn của ứng dụng Espressif BLE Provisioning (phiên bản v1, transport BLE)
    snprintf(out, outSz,
             "{\"ver\":\"v1\",\"name\":\"%s\",\"pop\":\"%s\",\"transport\":\"ble\"}",
             s_service, s_pop);
}

const char* BleProvisioning::serviceName() const {
    initIdentifiers();
    return s_service;
}

const char* BleProvisioning::popCode() const {
    initIdentifiers();
    return s_pop;
}
