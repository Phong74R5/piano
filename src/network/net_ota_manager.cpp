/**
 * @file net_ota_manager.cpp
 * @brief Cài đặt máy trạng thái Wi-Fi STA, khách hàng MQTT, đồng bộ NTP -> RTC và HTTP OTA.
 *
 * Kiến trúc & các phân hệ chính:
 * 1. Xác nhận phân vùng OTA khi khởi động (Rollback Protection):
 *    - `begin()` gọi `esp_ota_mark_app_valid_cancel_rollback()` nhằm xác nhận firmware hiện
 *      tại đã khởi động thành công, ngăn ESP-IDF bootloader tự khôi phục về phân vùng cũ.
 *    - Đọc nhãn phân vùng chạy thực tế (`app0`/`app1`) và sinh `s_deviceId` 6 ký tự hex từ
 *      24 bit cao của địa chỉ eFuse MAC.
 * 2. Máy trạng thái mạng trong `NetTask` (Core 1, ưu tiên thấp `NET_TASK_PRIO = 1`):
 *    - Pha tạm dừng Provisioning (`s_provPaused || BleProvision.isActive()`): hủy `esp_mqtt_client`
 *      để trả lại ~15-20 KiB RAM cho Bluedroid, bảo toàn cờ `s_configDirty` và chờ tín hiệu
 *      tiếp tục (`ulTaskNotifyTake`).
 *    - Pha áp dụng cấu hình (`s_configDirty`): dựng lại các topic MQTT theo prefix mới, tắt hẳn
 *      Wi-Fi (`WIFI_OFF`) khi chuyển về chế độ chờ tắt mạng, hoặc kích hoạt kết nối lại ngay.
 *    - Pha cập nhật HTTP OTA (`s_otaRequested`): kiểm tra mức pin an toàn (`>= OTA_MIN_BAT_PCT`
 *      khi không cắm nguồn adapter), ngắt âm thanh và khóa mạch khuếch đại Class-D chống tiếng rè
 *      khi ghi Flash, cập nhật tiến độ theo mốc 10%, khởi động lại khi thành công (hoặc mở lại
 *      loa nếu lỗi).
 *    - Pha duy trì Wi-Fi STA: tắt `WiFi.setAutoReconnect(false)` để tự kiểm soát chu kỳ retry
 *      15 giây (tránh xung đột quét AP với WiFiProv), bật `WiFi.setSleep(true)` (modem sleep)
 *      nhằm giảm dòng tiêu thụ khi chạy pin.
 *    - Pha đồng bộ NTP & MQTT: khởi chạy SNTP múi giờ `ICT-7` (UTC+7), ghi đồng bộ một lần
 *      xuống RTC phần cứng (DS1307/DS3231MZ) khi thời gian epoch hợp lệ (`> 1700000000`),
 *      khởi tạo `esp_mqtt_client` kèm LWT (Last Will and Testament) và gửi bản tin telemetry
 *      JSON định kỳ mỗi `NET_STATUS_INTERVAL_MS` (30 giây).
 *
 * Đồng bộ đa luồng:
 * - Spinlock `s_mux` (`portMUX_TYPE`) bảo vệ mọi biến cấu hình/trạng thái chia sẻ giữa
 *   `NetTask`, task sự kiện của `esp_mqtt_client`, `UiTask` và `UsbTask` (CLI/Provisioning).
 * - Không thực hiện tác vụ I/O chặn (NVS, Wi-Fi, MQTT, Flash) bên trong miền găng spinlock.
 */

#include "network/net_ota_manager.h"
#include "network/ble_provisioning.h"
#include "app/app_controller.h"
#include "audio/audio_engine.h"
#include "core/app_log.h"
#include "core/config.h"
#include "drivers/power_manager.h"
#include "drivers/rtc_manager.h"
#include "core/settings.h"

#include <Arduino.h>
#include <HTTPUpdate.h>
#include <Preferences.h>
#include <Update.h>
#include <WiFi.h>
#include <WiFiClient.h>
#include <esp_ota_ops.h>
#include <esp_sntp.h>
#include <mqtt_client.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <freertos/task.h>

NetOtaManager NetOta;

namespace {

// ============================================================================
// 1. HẰNG SỐ LOG, NVS & TÀI NGUYÊN ĐỒNG BỘ / TRẠNG THÁI NỘI BỘ
// ============================================================================

static const char* const TAG_NET  = "NetOTA";
static const char* const TAG_MQTT = "MQTT";
static const char* const TAG_OTA  = "OTA";
static const char* const NET_NVS_NS = "piano_net"; ///< Namespace NVS lưu cấu hình mạng bền vững.

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED; ///< Spinlock bảo vệ biến chia sẻ giữa các task & callback MQTT.
static TaskHandle_t s_netTask = NULL;                     ///< Handle FreeRTOS của NetTask (chỉ tạo khi mạng được bật/OTA).
static bool s_starting = false;                           ///< Cờ chống tạo trùng NetTask khi nhiều caller gọi đồng thời.
static esp_mqtt_client_handle_t s_mqttClient = NULL;      ///< Handle phiên MQTT ESP-IDF (chỉ thao tác từ NetTask).

// Cấu hình mạng đọc từ NVS (hoặc giá trị mặc định trong config.h)
static bool s_enabled = (NET_DEFAULT_ENABLED != 0);       ///< Trạng thái bật/tắt phân hệ mạng (false = chế độ chờ tắt mạng).
static char s_wifiSsid[64] = "";                          ///< Tên mạng Wi-Fi đang cấu hình.
static char s_wifiPass[64] = "";                          ///< Mật khẩu Wi-Fi đang cấu hình.
static char s_mqttUri[128] = "";                          ///< Broker URI cấu hình mới nhất (có thể chưa áp dụng).
static char s_activeMqttUri[128] = "";                    ///< Broker URI đang được áp dụng cho phiên s_mqttClient hiện tại.
static char s_topicPrefix[32] = "";                       ///< Tiền tố topic MQTT (mặc định NET_TOPIC_PREFIX).

// Định danh thiết bị, tên phân vùng chạy & bộ topic MQTT đã dựng sẵn
static char s_deviceId[16] = "000000";                    ///< Mã định danh thiết bị 6 ký tự hex viết hoa từ eFuse MAC.
static char s_clientId[32] = "piano_s3_000000";           ///< MQTT Client ID dạng "<prefix>_<deviceId>".
static char s_topicStatus[64] = "";                       ///< Topic telemetry & LWT: "<prefix>/<deviceId>/status".
static char s_topicCmd[64] = "";                          ///< Topic nhận lệnh riêng thiết bị: "<prefix>/<deviceId>/cmd".
static char s_topicOtaAll[64] = "";                       ///< Topic broadcast cập nhật OTA toàn đội: "<prefix>/all/ota".
static char s_topicOtaProg[64] = "";                      ///< Topic báo cáo tiến trình/lỗi OTA: "<prefix>/<deviceId>/ota_prog".
static char s_partLabel[20] = "app0";                     ///< Nhãn phân vùng OTA hiện đang chạy ("app0" / "app1").

// Trạng thái vận hành thời gian thực (bảo vệ bởi s_mux)
static bool s_wifiConnected = false;                      ///< true khi Wi-Fi STA đang ở trạng thái WL_CONNECTED.
static bool s_mqttConnected = false;                      ///< true khi đã kết nối thành công tới MQTT broker.
static bool s_ntpSynced = false;                          ///< true sau khi đồng bộ xong giờ NTP xuống RTC phần cứng.
static bool s_ntpStarted = false;                         ///< true sau khi đã gọi configTzTime() khởi chạy SNTP.
static bool s_otaUpdating = false;                        ///< true trong khi quá trình tải/ghi HTTP OTA đang diễn ra.
static uint8_t s_otaProgress = 0;                         ///< Tiến độ OTA hiện tại (0..100%).
static int8_t s_rssi = 0;                                 ///< Cường độ sóng Wi-Fi gần nhất (dBm).
static char s_ipStr[20] = "0.0.0.0";                      ///< Địa chỉ IPv4 hiện tại dạng chuỗi.
static char s_otaMessage[48] = "";                        ///< Thông điệp trạng thái/lỗi OTA gần nhất.

// Cờ điều phối máy trạng thái bên trong NetTask
static bool s_otaRequested = false;                       ///< Cờ đánh dấu có yêu cầu OTA đang chờ NetTask thực thi.
static char s_pendingOtaUrl[192] = "";                    ///< URL tệp firmware `.bin` của yêu cầu OTA đang chờ.
static bool s_configDirty = false;                        ///< Cờ báo cấu hình Wi-Fi/MQTT/enable vừa thay đổi cần nạp lại.
static bool s_provPaused = false;                         ///< Cờ tạm dừng mạng do BleProvisioning yêu cầu.
static uint32_t s_lastStatusPubMs = 0;                    ///< Mốc millis() lần gửi telemetry gần nhất (0 = gửi ngay).
static uint32_t s_lastWifiAttemptMs = 0;                  ///< Mốc millis() lần gọi WiFi.begin() gần nhất (chu kỳ retry 15 giây).
static uint8_t s_lastReportedOtaDecile = 255;             ///< Mốc hàng chục phần trăm OTA (0..10) đã ghi log gần nhất.

// ============================================================================
// 2. HÀM TIỆN ÍCH CHUỖI, TOPIC & PHÂN TÍCH JSON KHÔNG CẤP PHÁT HEAP
// ============================================================================

/**
 * @brief Sao chép chuỗi an toàn vào bộ đệm cố định, luôn đảm bảo kết thúc bằng `'\0'`.
 * @param dst Bộ đệm đích.
 * @param dstSz Kích thước bộ đệm đích (byte).
 * @param src Chuỗi nguồn (nếu `nullptr` sẽ ghi chuỗi rỗng).
 */
static void copyStr(char* dst, size_t dstSz, const char* src) {
    if (dstSz == 0) {
        return;
    }
    if (src == nullptr) {
        dst[0] = '\0';
        return;
    }
    strncpy(dst, src, dstSz - 1);
    dst[dstSz - 1] = '\0';
}

/**
 * @brief Dựng lại `s_clientId` và 4 topic MQTT chuẩn dựa trên `prefix` (hoặc `NET_TOPIC_PREFIX` nếu rỗng).
 */
static void rebuildTopics(const char* prefix) {
    const char* pfx = (prefix[0] != '\0') ? prefix : NET_TOPIC_PREFIX;
    snprintf(s_clientId,     sizeof(s_clientId),     "%s_%s",           pfx, s_deviceId);
    snprintf(s_topicStatus,  sizeof(s_topicStatus),  "%s/%s/status",    pfx, s_deviceId);
    snprintf(s_topicCmd,     sizeof(s_topicCmd),     "%s/%s/cmd",       pfx, s_deviceId);
    snprintf(s_topicOtaAll,  sizeof(s_topicOtaAll),  "%s/all/ota",      pfx);
    snprintf(s_topicOtaProg, sizeof(s_topicOtaProg), "%s/%s/ota_prog",  pfx, s_deviceId);
}

/**
 * @brief Trích xuất giá trị kiểu chuỗi của một khóa `"key"` trong payload JSON phẳng (zero-allocation).
 * @param json Chuỗi JSON đầu vào.
 * @param key Tên trường cần tìm (không gồm dấu ngoặc kép).
 * @param out Bộ đệm đích nhận chuỗi trích xuất.
 * @param outSz Kích thước bộ đệm đích (byte).
 * @return true nếu tìm thấy và trích xuất hợp lệ, false nếu thiếu khóa hoặc sai cú pháp.
 */
static bool extractJsonString(const char* json, const char* key, char* out, size_t outSz) {
    char pat[32];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char* p = strstr(json, pat);
    if (!p) {
        return false;
    }
    p = strchr(p + strlen(pat), ':');
    if (!p) {
        return false;
    }
    p++;
    while (*p == ' ' || *p == '\t') {
        p++;
    }
    if (*p != '"') {
        return false;
    }
    p++;
    const char* end = strchr(p, '"');
    if (!end) {
        return false;
    }
    size_t len = (size_t)(end - p);
    if (len >= outSz) {
        len = outSz - 1;
    }
    memcpy(out, p, len);
    out[len] = '\0';
    return true;
}

/**
 * @brief Trích xuất giá trị số nguyên thập phân của một khóa `"key"` trong payload JSON phẳng.
 * @param json Chuỗi JSON đầu vào.
 * @param key Tên trường cần tìm.
 * @param outVal Tham chiếu nhận giá trị nguyên đã phân tích.
 * @return true nếu tìm thấy số nguyên hợp lệ, false nếu không tìm thấy hoặc không phải số.
 */
static bool extractJsonInt(const char* json, const char* key, int& outVal) {
    char pat[32];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char* p = strstr(json, pat);
    if (!p) {
        return false;
    }
    p = strchr(p + strlen(pat), ':');
    if (!p) {
        return false;
    }
    p++;
    while (*p == ' ' || *p == '\t') {
        p++;
    }
    char* endPtr = nullptr;
    long v = strtol(p, &endPtr, 10);
    if (endPtr == p) {
        return false;
    }
    outVal = (int)v;
    return true;
}

// ============================================================================
// 3. XỬ LÝ LỆNH ĐIỀU KHIỂN TỪ XA & CALLBACK SỰ KIỆN ESP-MQTT
// ============================================================================

/**
 * @brief Giải mã và thực thi payload nhận từ các topic lệnh MQTT (`cmd` hoặc `all/ota`).
 *
 * Các định dạng payload hỗ trợ:
 * - Chuỗi URL thuần (`http://...` hoặc `https://...`): kích hoạt HTTP OTA ngay (dùng cho topic `all/ota`).
 * - JSON `{"cmd":"ota","url":"http://..."}`: xếp lịch cập nhật OTA trên `NetTask`.
 * - JSON `{"cmd":"volume","val":0..100}`: đổi âm lượng tức thời và hẹn lưu NVS.
 * - JSON `{"cmd":"mode","val":0..2}`: đổi chế độ chơi đàn qua hàng đợi lệnh `App`.
 * - JSON `{"cmd":"song","val":0..255}`: chọn bài nhạc qua hàng đợi lệnh `App`.
 * - JSON `{"cmd":"reboot"}`: tắt mạch khuếch đại chống nổ loa, chờ 150 ms rồi khởi động lại MCU.
 */
static void handleMqttPayload(const char* payload) {
    if (!payload || payload[0] == '\0') {
        return;
    }
    ESP_LOGI(TAG_MQTT, "Command received: %s", payload);

    // Hỗ trợ gửi trực tiếp URL ("http://..." hoặc "https://...") tới topic broadcast all/ota
    if (strncmp(payload, "http://", 7) == 0 || strncmp(payload, "https://", 8) == 0) {
        NetOta.requestOta(payload);
        return;
    }

    char cmd[24] = "";
    if (!extractJsonString(payload, "cmd", cmd, sizeof(cmd))) {
        return;
    }

    if (strcmp(cmd, "ota") == 0) {
        char url[192] = "";
        if (extractJsonString(payload, "url", url, sizeof(url)) && url[0] != '\0') {
            NetOta.requestOta(url);
        }
    } else if (strcmp(cmd, "volume") == 0) {
        int val = 0;
        if (extractJsonInt(payload, "val", val)) {
            uint8_t nv = (uint8_t)clampv<int>(val, VOL_MIN, VOL_MAX);
            Settings::setVolume(nv);
            Audio.setVolume(nv);
            Settings::requestSave();
        }
    } else if (strcmp(cmd, "mode") == 0) {
        int val = 0;
        if (extractJsonInt(payload, "val", val)) {
            uint8_t m = (uint8_t)clampv<int>(val, 0, 2);
            AppCmd ac = {AppCmdType::SetMode, m, 0};
            App.postCommand(ac);
            Settings::setMode(m);
            Settings::requestSave();
        }
    } else if (strcmp(cmd, "song") == 0) {
        int val = 0;
        if (extractJsonInt(payload, "val", val)) {
            uint8_t sg = (uint8_t)clampv<int>(val, 0, 255);
            AppCmd ac = {AppCmdType::SelectSong, sg, 0};
            App.postCommand(ac);
            Settings::setSong(sg);
            Settings::requestSave();
        }
    } else if (strcmp(cmd, "reboot") == 0) {
        ESP_LOGW(TAG_MQTT, "Reboot command received");
        // Khóa cứng Amp Class-D trước khi reset để triệt tiếng "bụp" trên loa
        Power.setAmpEnabled(false);
        vTaskDelay(pdMS_TO_TICKS(150));
        ESP.restart();
    }
}

/**
 * @brief Bộ xử lý sự kiện bất đồng bộ từ task nền `esp_mqtt_client`.
 *
 * - `MQTT_EVENT_CONNECTED`: đánh dấu đã kết nối, xóa mốc `s_lastStatusPubMs` để ép `NetTask`
 *   gửi ngay bản tin telemetry đầu tiên và đăng ký (QoS 1) hai topic lệnh `cmd` và `all/ota`.
 * - `MQTT_EVENT_DISCONNECTED`: hạ cờ `s_mqttConnected`.
 * - `MQTT_EVENT_DATA`: sao chép tối đa 255 byte dữ liệu thành chuỗi kết thúc null và xử lý lệnh.
 */
static void mqttEventHandler(void* handlerArgs, esp_event_base_t base, int32_t eventId, void* eventData) {
    (void)handlerArgs;
    (void)base;
    esp_mqtt_event_handle_t event = (esp_mqtt_event_handle_t)eventData;

    switch ((esp_mqtt_event_id_t)eventId) {
    case MQTT_EVENT_CONNECTED: {
        portENTER_CRITICAL(&s_mux);
        s_mqttConnected = true;
        s_lastStatusPubMs = 0; // Ép gửi telemetry ngay sau khi kết nối
        portEXIT_CRITICAL(&s_mux);

        esp_mqtt_client_subscribe(event->client, s_topicCmd, 1);
        esp_mqtt_client_subscribe(event->client, s_topicOtaAll, 1);
        ESP_LOGI(TAG_MQTT, "Connected; subscribed: %s & %s", s_topicCmd, s_topicOtaAll);
        break;
    }
    case MQTT_EVENT_DISCONNECTED: {
        portENTER_CRITICAL(&s_mux);
        s_mqttConnected = false;
        portEXIT_CRITICAL(&s_mux);
        ESP_LOGW(TAG_MQTT, "Broker disconnected");
        break;
    }
    case MQTT_EVENT_DATA: {
        if (event->data != NULL && event->data_len > 0) {
            char buf[256];
            size_t n = (size_t)event->data_len;
            if (n >= sizeof(buf)) {
                n = sizeof(buf) - 1;
            }
            memcpy(buf, event->data, n);
            buf[n] = '\0';
            handleMqttPayload(buf);
        }
        break;
    }
    default:
        break;
    }
}

} // namespace

// ============================================================================
// 4. KHỞI TẠO PHÂN VÙNG OTA, NẠP CẤU HÌNH NVS & VÒNG ĐỜI TASK
// ============================================================================

void NetOtaManager::begin() {
    // Xác nhận ảnh firmware hiện tại hoạt động tốt (hủy cơ chế rollback tự động của bootloader sau OTA)
    esp_ota_mark_app_valid_cancel_rollback();

    // Ghi nhận nhãn phân vùng đang thực thi (app0 / app1) để báo cáo lên telemetry và CLI
    const esp_partition_t* running = esp_ota_get_running_partition();
    if (running != NULL) {
        copyStr(s_partLabel, sizeof(s_partLabel), running->label);
    }

    // Sinh mã định danh thiết bị 24-bit (6 ký tự hex) từ eFuse MAC duy nhất của chip ESP32-S3
    uint64_t mac = ESP.getEfuseMac();
    snprintf(s_deviceId, sizeof(s_deviceId), "%06X", (unsigned)((mac >> 24) & 0xFFFFFFULL));

    // Đọc cấu hình mạng từ NVS (nếu chưa có trong NVS thì lấy giá trị mặc định trong config.h)
    Preferences prefs;
    if (prefs.begin(NET_NVS_NS, true)) {
        bool en = prefs.getBool("en", (NET_DEFAULT_ENABLED != 0));
        String ssid = prefs.getString("ssid", NET_DEFAULT_WIFI_SSID);
        String pass = prefs.getString("pass", NET_DEFAULT_WIFI_PASS);
        String uri  = prefs.getString("mqtt", NET_DEFAULT_MQTT_URI);
        String pfx  = prefs.getString("pfx",  NET_TOPIC_PREFIX);
        prefs.end();

        portENTER_CRITICAL(&s_mux);
        s_enabled = en;
        copyStr(s_wifiSsid, sizeof(s_wifiSsid), ssid.c_str());
        copyStr(s_wifiPass, sizeof(s_wifiPass), pass.c_str());
        copyStr(s_mqttUri, sizeof(s_mqttUri), uri.c_str());
        copyStr(s_topicPrefix, sizeof(s_topicPrefix), pfx.c_str());
        portEXIT_CRITICAL(&s_mux);
    } else {
        portENTER_CRITICAL(&s_mux);
        s_enabled = (NET_DEFAULT_ENABLED != 0);
        copyStr(s_wifiSsid, sizeof(s_wifiSsid), NET_DEFAULT_WIFI_SSID);
        copyStr(s_wifiPass, sizeof(s_wifiPass), NET_DEFAULT_WIFI_PASS);
        copyStr(s_mqttUri, sizeof(s_mqttUri), NET_DEFAULT_MQTT_URI);
        copyStr(s_topicPrefix, sizeof(s_topicPrefix), NET_TOPIC_PREFIX);
        portEXIT_CRITICAL(&s_mux);
    }

    ESP_LOGI(TAG_NET, "DeviceID=%s | Partition=%s | FW=%s | NetEnabled=%s",
             s_deviceId, s_partLabel, FW_VERSION_STR, s_enabled ? "ON" : "STANDBY");
    // Đánh dấu bẩn để NetTask dựng topic và áp dụng cấu hình ngay trong vòng lặp đầu tiên
    portENTER_CRITICAL(&s_mux);
    s_configDirty = true;
    portEXIT_CRITICAL(&s_mux);
}

void NetOtaManager::startTaskIfEnabled() {
    bool shouldStart;
    portENTER_CRITICAL(&s_mux);
    shouldStart = s_enabled && s_wifiSsid[0] != '\0';
    portEXIT_CRITICAL(&s_mux);
    if (shouldStart) ensureTaskStarted();
}

void NetOtaManager::ensureTaskStarted() {
    // Dùng cờ s_starting dưới spinlock để bảo đảm NetTask chỉ được tạo tối đa một lần
    portENTER_CRITICAL(&s_mux);
    bool create = s_netTask == NULL && !s_starting;
    if (create) s_starting = true;
    portEXIT_CRITICAL(&s_mux);
    if (create) {
        TaskHandle_t task = NULL;
        BaseType_t result = xTaskCreatePinnedToCore(
            taskEntry,
            "NetTask",
            NET_TASK_STACK,
            this,
            NET_TASK_PRIO,
            &task,
            NET_TASK_CORE
        );
        portENTER_CRITICAL(&s_mux);
        s_netTask = result == pdPASS ? task : NULL;
        s_starting = false;
        portEXIT_CRITICAL(&s_mux);
        if (result != pdPASS) ESP_LOGE(TAG_NET, "Failed to create NetTask");
    }
}

// ============================================================================
// 5. CẤU HÌNH ĐỘNG (NVS), ĐIỀU PHỐI PROVISIONING & TRUY VẤN TRẠNG THÁI
// ============================================================================

void NetOtaManager::setEnabled(bool enable) {
    Preferences prefs;
    if (prefs.begin(NET_NVS_NS, false)) {
        prefs.putBool("en", enable);
        prefs.end();
    }

    portENTER_CRITICAL(&s_mux);
    s_enabled = enable;
    s_configDirty = true;
    portEXIT_CRITICAL(&s_mux);

    if (enable) {
        ensureTaskStarted();
    }
}

void NetOtaManager::configureWifi(const char* ssid, const char* pass) {
    if (ssid == nullptr) {
        return;
    }
    // Lưu bền vững SSID/mật khẩu và tự động bật cờ kết nối mạng trong NVS
    Preferences prefs;
    if (prefs.begin(NET_NVS_NS, false)) {
        prefs.putString("ssid", ssid);
        prefs.putString("pass", (pass != nullptr) ? pass : "");
        prefs.putBool("en", true);
        prefs.end();
    }

    portENTER_CRITICAL(&s_mux);
    copyStr(s_wifiSsid, sizeof(s_wifiSsid), ssid);
    copyStr(s_wifiPass, sizeof(s_wifiPass), (pass != nullptr) ? pass : "");
    s_enabled = true;
    s_configDirty = true;
    portEXIT_CRITICAL(&s_mux);

    ensureTaskStarted();
}

void NetOtaManager::configureMqtt(const char* brokerUri, const char* topicPrefix) {
    if (brokerUri == nullptr) {
        return;
    }
    Preferences prefs;
    if (prefs.begin(NET_NVS_NS, false)) {
        prefs.putString("mqtt", brokerUri);
        if (topicPrefix != nullptr && topicPrefix[0] != '\0') {
            prefs.putString("pfx", topicPrefix);
        }
        prefs.end();
    }

    portENTER_CRITICAL(&s_mux);
    copyStr(s_mqttUri, sizeof(s_mqttUri), brokerUri);
    if (topicPrefix != nullptr && topicPrefix[0] != '\0') {
        copyStr(s_topicPrefix, sizeof(s_topicPrefix), topicPrefix);
    }
    s_configDirty = true;
    portEXIT_CRITICAL(&s_mux);

}

bool NetOtaManager::requestOta(const char* url) {
    if (url == nullptr || url[0] == '\0') {
        return false;
    }
    // Từ chối xếp hàng thêm yêu cầu nếu một phiên OTA khác đang chạy
    bool accepted = false;
    portENTER_CRITICAL(&s_mux);
    if (!s_otaUpdating) {
        copyStr(s_pendingOtaUrl, sizeof(s_pendingOtaUrl), url);
        s_otaRequested = true;
        accepted = true;
    }
    portEXIT_CRITICAL(&s_mux);

    if (accepted) {
        ensureTaskStarted();
    }
    return accepted;
}

void NetOtaManager::pauseForProvisioning() {
    TaskHandle_t task = NULL;
    portENTER_CRITICAL(&s_mux);
    s_provPaused = true;
    s_wifiConnected = false;
    s_mqttConnected = false;
    copyStr(s_ipStr, sizeof(s_ipStr), "0.0.0.0");
    task = s_netTask;
    portEXIT_CRITICAL(&s_mux);

    // Đánh thức NetTask ngay để hủy esp_mqtt_client và chờ tối đa 600 ms cho tới khi RAM được giải phóng
    if (task != NULL) {
        xTaskNotifyGive(task);
        uint32_t t0 = millis();
        while (s_mqttClient != NULL && (uint32_t)(millis() - t0) < 600UL) {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }
}

void NetOtaManager::resumeAfterProvisioning() {
    TaskHandle_t task = NULL;
    portENTER_CRITICAL(&s_mux);
    s_provPaused = false;
    s_lastWifiAttemptMs = 0; // Ép thử kết nối Wi-Fi ngay khi quay lại hoạt động
    task = s_netTask;
    portEXIT_CRITICAL(&s_mux);

    if (task != NULL) {
        xTaskNotifyGive(task);
    }
}

bool NetOtaManager::isEnabled() const {
    bool v;
    portENTER_CRITICAL(&s_mux);
    v = s_enabled;
    portEXIT_CRITICAL(&s_mux);
    return v;
}

bool NetOtaManager::isWifiConnected() const {
    bool v;
    portENTER_CRITICAL(&s_mux);
    v = s_wifiConnected;
    portEXIT_CRITICAL(&s_mux);
    return v;
}

bool NetOtaManager::isMqttConnected() const {
    bool v;
    portENTER_CRITICAL(&s_mux);
    v = s_mqttConnected;
    portEXIT_CRITICAL(&s_mux);
    return v;
}

bool NetOtaManager::isUpdating() const {
    bool v;
    portENTER_CRITICAL(&s_mux);
    v = s_otaUpdating;
    portEXIT_CRITICAL(&s_mux);
    return v;
}

uint8_t NetOtaManager::otaProgress() const {
    uint8_t v;
    portENTER_CRITICAL(&s_mux);
    v = s_otaProgress;
    portEXIT_CRITICAL(&s_mux);
    return v;
}

void NetOtaManager::getStatus(NetOtaStatus& out) const {
    portENTER_CRITICAL(&s_mux);
    out.enabled       = s_enabled;
    out.wifiConnected = s_wifiConnected;
    out.mqttConnected = s_mqttConnected;
    out.ntpSynced     = s_ntpSynced;
    out.otaUpdating   = s_otaUpdating;
    out.otaProgress   = s_otaProgress;
    out.rssi          = s_rssi;
    copyStr(out.ssid, sizeof(out.ssid), s_wifiSsid);
    copyStr(out.ipStr, sizeof(out.ipStr), s_ipStr);
    copyStr(out.otaMessage, sizeof(out.otaMessage), s_otaMessage);
    portEXIT_CRITICAL(&s_mux);
}

const char* NetOtaManager::deviceId() const {
    return s_deviceId;
}

const char* NetOtaManager::activePartitionLabel() const {
    return s_partLabel;
}

// ============================================================================
// 6. QUẢN LÝ PHIÊN MQTT, TELEMETRY & CẬP NHẬT FIRMWARE HTTP OTA
// ============================================================================

void NetOtaManager::startMqttClient() {
    if (s_mqttClient != NULL || s_activeMqttUri[0] == '\0') {
        return;
    }

    // Cấu hình MQTT kèm Last Will and Testament (LWT): nếu thiết bị mất điện/mất mạng đột ngột,
    // broker sẽ tự động phát bản tin retained {"online":false} lên topic status
    esp_mqtt_client_config_t mqttCfg;
    memset(&mqttCfg, 0, sizeof(mqttCfg));
    mqttCfg.uri = s_activeMqttUri;
    mqttCfg.client_id = s_clientId;
    mqttCfg.lwt_topic = s_topicStatus;
    mqttCfg.lwt_msg = "{\"online\":false}";
    mqttCfg.lwt_qos = 1;
    mqttCfg.lwt_retain = 1;
    mqttCfg.keepalive = 30;

    s_mqttClient = esp_mqtt_client_init(&mqttCfg);
    if (s_mqttClient != NULL) {
        esp_mqtt_client_register_event(s_mqttClient, MQTT_EVENT_ANY, mqttEventHandler, NULL);
        esp_mqtt_client_start(s_mqttClient);
        ESP_LOGI(TAG_MQTT, "Connecting to %s...", s_activeMqttUri);
    }
}

void NetOtaManager::stopMqttClient() {
    if (s_mqttClient != NULL) {
        esp_mqtt_client_stop(s_mqttClient);
        esp_mqtt_client_destroy(s_mqttClient);
        s_mqttClient = NULL;
    }
    portENTER_CRITICAL(&s_mux);
    s_mqttConnected = false;
    portEXIT_CRITICAL(&s_mux);
}

void NetOtaManager::publishTelemetry() {
    if (s_mqttClient == NULL || !isMqttConnected()) {
        return;
    }
    // Thu thập ảnh trạng thái phần cứng hiện tại từ Power, RTC và Settings
    PowerStatus pwr = Power.status();
    RtcDateTime dt;
    Rtc.getNow(dt);

    // Nếu cảm biến nhiệt RTC khả dụng (DS3231MZ) thì ghi số thực 2 chữ số thập phân, ngược lại ghi null
    char tempJson[20];
    if (Rtc.temperatureValid()) {
        snprintf(tempJson, sizeof(tempJson), "%.2f", Rtc.temperatureC());
    } else {
        snprintf(tempJson, sizeof(tempJson), "null");
    }
    char json[256];
    snprintf(json, sizeof(json),
             "{\"online\":true,\"fw\":\"%s\",\"part\":\"%s\",\"ip\":\"%s\",\"rssi\":%d,"
             "\"bat_v\":%.2f,\"bat_pct\":%u,\"adapter\":%s,\"mode\":%u,\"vol\":%u,"
             "\"rtc\":\"%04u-%02u-%02u %02u:%02u:%02u\",\"temp_c\":%s}",
             FW_VERSION_STR, s_partLabel, s_ipStr, (int)s_rssi,
             pwr.batteryV, (unsigned)pwr.percent, pwr.onAdapter ? "true" : "false",
             (unsigned)Settings::mode(), (unsigned)Settings::volume(),
             (unsigned)dt.year, (unsigned)dt.month, (unsigned)dt.day,
             (unsigned)dt.hour, (unsigned)dt.minute, (unsigned)dt.second,
             tempJson);

    // Phát bản tin telemetry lên topic status (QoS 0, retain = 1 để máy khách mới mở thấy trạng thái ngay)
    esp_mqtt_client_publish(s_mqttClient, s_topicStatus, json, 0, 0, 1);
}

void NetOtaManager::publishOtaProgress(const char* state, uint8_t pct, const char* msg) {
    if (s_mqttClient == NULL || !isMqttConnected()) {
        return;
    }
    char json[160];
    snprintf(json, sizeof(json),
             "{\"state\":\"%s\",\"progress\":%u,\"msg\":\"%s\"}",
             state ? state : "", (unsigned)pct, msg ? msg : "");
    // Phát bản tin tiến trình OTA không retain (chỉ mang ý nghĩa trong phiên cập nhật hiện tại)
    esp_mqtt_client_publish(s_mqttClient, s_topicOtaProg, json, 0, 0, 0);
}

void NetOtaManager::performOta(const char* url) {
    // Khóa an toàn năng lượng: từ chối ghi Flash OTA khi dùng pin yếu (< OTA_MIN_BAT_PCT) và không cắm nguồn
    PowerStatus pwr = Power.status();
    if (!pwr.onAdapter && pwr.batteryPresent && pwr.percent < OTA_MIN_BAT_PCT) {
        ESP_LOGW(TAG_OTA, "Update rejected: low battery (%u%% < %u%%)",
                 (unsigned)pwr.percent, (unsigned)OTA_MIN_BAT_PCT);
        portENTER_CRITICAL(&s_mux);
        copyStr(s_otaMessage, sizeof(s_otaMessage), "Low battery (<20%); connect power");
        portEXIT_CRITICAL(&s_mux);
        publishOtaProgress("error", 0, "low_battery");
        return;
    }

    if (WiFi.status() != WL_CONNECTED) {
        ESP_LOGE(TAG_OTA, "WiFi disconnected");
        publishOtaProgress("error", 0, "wifi_disconnected");
        return;
    }

    ESP_LOGI(TAG_OTA, "Downloading firmware: %s", url);
    portENTER_CRITICAL(&s_mux);
    s_otaUpdating = true;
    s_otaProgress = 0;
    copyStr(s_otaMessage, sizeof(s_otaMessage), "Downloading firmware...");
    portEXIT_CRITICAL(&s_mux);
    s_lastReportedOtaDecile = 0;
    publishOtaProgress("downloading", 0, "started");

    // Tắt toàn bộ nốt nhạc và khóa cứng Amp Class-D (AMP_MUTE_PIN = LOW) chống rè khi ghi Flash
    // (quá trình xóa/ghi SPI Flash tạm dừng bộ nhớ đệm cache nên luồng I2S có thể bị hụt mẫu)
    Audio.allNotesOff();
    vTaskDelay(pdMS_TO_TICKS(60));
    Power.setAmpEnabled(false);
    vTaskDelay(pdMS_TO_TICKS(40));

    // Đăng ký callback tiến độ Update: cập nhật s_otaProgress cho UI và ghi log mỗi bội số 10% (decile)
    Update.onProgress([](size_t curr, size_t total) {
        uint8_t pct = (total > 0) ? (uint8_t)((curr * 100UL) / total) : 0;
        portENTER_CRITICAL(&s_mux);
        s_otaProgress = pct;
        portEXIT_CRITICAL(&s_mux);
        uint8_t decile = (uint8_t)(pct / 10U);
        if (decile != s_lastReportedOtaDecile) {
            s_lastReportedOtaDecile = decile;
            ESP_LOGI(TAG_OTA, "Progress: %u%%", (unsigned)pct);
        }
    });

    // Tắt tự reboot của HTTPUpdate để chủ động phát bản tin MQTT "rebooting" và xả log trước khi khởi động lại
    httpUpdate.rebootOnUpdate(false);
    WiFiClient client;
    t_httpUpdate_return ret = httpUpdate.update(client, String(url));

    if (ret == HTTP_UPDATE_OK) {
        portENTER_CRITICAL(&s_mux);
        s_otaProgress = 100;
        copyStr(s_otaMessage, sizeof(s_otaMessage), "Update complete; restarting...");
        portEXIT_CRITICAL(&s_mux);
        publishOtaProgress("rebooting", 100, "ok");
        ESP_LOGI(TAG_OTA, "Update complete; restarting ESP32-S3");
        vTaskDelay(pdMS_TO_TICKS(500));
        ESP.restart();
    } else {
        String err = httpUpdate.getLastErrorString();
        ESP_LOGE(TAG_OTA, "Update failed (%d): %s", (int)httpUpdate.getLastError(), err.c_str());
        portENTER_CRITICAL(&s_mux);
        s_otaUpdating = false;
        copyStr(s_otaMessage, sizeof(s_otaMessage), err.c_str());
        portEXIT_CRITICAL(&s_mux);
        publishOtaProgress("error", s_otaProgress, err.c_str());

        // Mở lại mạch khuếch đại loa để đàn tiếp tục chơi bình thường nếu OTA thất bại
        Power.setAmpEnabled(true);
    }
}

// ============================================================================
// 7. VÒNG LẶP MÁY TRẠNG THÁI MẠNG (NetTask)
// ============================================================================

void NetOtaManager::taskEntry(void* arg) {
    NetOtaManager* self = static_cast<NetOtaManager*>(arg);
    self->taskLoop();
}

void NetOtaManager::taskLoop() {
    for (;;) {
        bool en = false;
        bool dirty = false;
        bool doOta = false;
        bool paused = false;
        char ssid[64];
        char pass[64];
        char otaUrl[192];

        // Bước 1: Chụp ảnh đồng nhất cấu hình và cờ yêu cầu hiện tại dưới spinlock
        portENTER_CRITICAL(&s_mux);
        en = s_enabled;
        dirty = s_configDirty;
        s_configDirty = false;
        doOta = s_otaRequested;
        s_otaRequested = false;
        paused = s_provPaused;
        copyStr(ssid, sizeof(ssid), s_wifiSsid);
        copyStr(pass, sizeof(pass), s_wifiPass);
        copyStr(otaUrl, sizeof(otaUrl), s_pendingOtaUrl);
        portEXIT_CRITICAL(&s_mux);

        // Bước 2: Nếu BLE Provisioning đang chạy -> dừng MQTT giải phóng RAM và tạm ngủ chờ tín hiệu resume
        if (paused || BleProvision.isActive()) {
            if (s_mqttClient != NULL) {
                stopMqttClient();
            }
            // Bảo toàn cờ s_configDirty (nếu cấu hình mới vừa lưu) để áp dụng sau khi provisioning xong
            if (dirty) {
                portENTER_CRITICAL(&s_mux);
                s_configDirty = true;
                portEXIT_CRITICAL(&s_mux);
            }
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
            continue;
        }

        // Bước 3: Áp dụng cấu hình mới (Wi-Fi / MQTT / bật-tắt mạng)
        if (dirty) {
            stopMqttClient();
            char prefix[sizeof(s_topicPrefix)];
            portENTER_CRITICAL(&s_mux);
            copyStr(s_activeMqttUri, sizeof(s_activeMqttUri), s_mqttUri);
            copyStr(prefix, sizeof(prefix), s_topicPrefix);
            portEXIT_CRITICAL(&s_mux);
            rebuildTopics(prefix);
            if (!en) {
                // Chuyển về chế độ chờ tắt mạng: ngắt Wi-Fi và tắt hẳn khối RF để tiết kiệm năng lượng
                WiFi.disconnect(true);
                WiFi.mode(WIFI_OFF);
                portENTER_CRITICAL(&s_mux);
                s_wifiConnected = false;
                s_ntpStarted = false;
                copyStr(s_ipStr, sizeof(s_ipStr), "0.0.0.0");
                portEXIT_CRITICAL(&s_mux);
                ESP_LOGI(TAG_NET, "WiFi/MQTT disabled (standby)");
            } else {
                portENTER_CRITICAL(&s_mux);
                s_wifiConnected = false;
                portEXIT_CRITICAL(&s_mux);
                s_lastWifiAttemptMs = 0; // Ép thử kết nối Wi-Fi ngay lập tức
            }
        }

        // Bước 4: Thực thi yêu cầu cập nhật HTTP OTA (nếu có)
        if (doOta && otaUrl[0] != '\0') {
            performOta(otaUrl);
        }

        // Bước 5: Máy trạng thái duy trì Wi-Fi STA, khởi chạy SNTP, MQTT và gửi telemetry định kỳ
        uint32_t now = millis();
        if (en && ssid[0] != '\0' && !BleProvision.isActive()) {
            wl_status_t st = WiFi.status();
            if (st != WL_CONNECTED) {
                // Mất kết nối Wi-Fi: hạ cờ trạng thái và dừng phiên MQTT cũ
                if (isWifiConnected()) {
                    portENTER_CRITICAL(&s_mux);
                    s_wifiConnected = false;
                    copyStr(s_ipStr, sizeof(s_ipStr), "0.0.0.0");
                    portEXIT_CRITICAL(&s_mux);
                    stopMqttClient();
                }
                // Tự động thử kết nối lại theo chu kỳ 15 giây (tránh tràn 32-bit bằng phép trừ unsigned)
                if (s_lastWifiAttemptMs == 0 || (uint32_t)(now - s_lastWifiAttemptMs) >= 15000UL) {
                    if (BleProvision.isActive()) {
                        continue;
                    }
                    s_lastWifiAttemptMs = now;
                    WiFi.setAutoReconnect(false); // NetTask tự retry mỗi 15 giây, tránh spam connect làm nghẽn WiFiProv scan
                    WiFi.mode(WIFI_STA);
                    WiFi.setSleep(true); // Chế độ Modem Sleep giúp giảm dòng tiêu thụ khi vận hành bằng pin
                    WiFi.begin(ssid, pass);
                    ESP_LOGI(TAG_NET, "Connecting to WiFi '%s'...", ssid);
                }
            } else {
                // Đã có Wi-Fi: cập nhật IP và cường độ sóng RSSI dưới spinlock
                IPAddress ip = WiFi.localIP();
                char ipBuf[20];
                snprintf(ipBuf, sizeof(ipBuf), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
                int8_t rssiVal = (int8_t)WiFi.RSSI();

                bool justConnected = false;
                portENTER_CRITICAL(&s_mux);
                if (!s_wifiConnected) {
                    justConnected = true;
                }
                s_wifiConnected = true;
                s_rssi = rssiVal;
                copyStr(s_ipStr, sizeof(s_ipStr), ipBuf);
                portEXIT_CRITICAL(&s_mux);

                if (justConnected) {
                    ESP_LOGI(TAG_NET, "WiFi OK! IP=%s RSSI=%d dBm", ipBuf, (int)rssiVal);
                    if (!s_ntpStarted) {
                        // Thiết lập múi giờ POSIX ICT-7 (UTC+7) và 2 máy chủ NTP dự phòng
                        configTzTime("ICT-7", "pool.ntp.org", "time.nist.gov");
                        s_ntpStarted = true;
                    }
                }
                if (s_mqttClient == NULL) {
                    startMqttClient();
                }

                // Tự đồng bộ giờ NTP xuống RTC phần cứng một lần sau khi SNTP hoàn tất
                // Ngưỡng epoch > 1700000000L (sau tháng 11/2023) lọc bỏ thời gian hệ thống chưa hợp lệ
                if (s_ntpStarted && !s_ntpSynced && sntp_get_sync_status() == SNTP_SYNC_STATUS_COMPLETED) {
                    time_t nowEpoch = time(NULL);
                    if (nowEpoch > 1700000000L) {
                        struct tm tmv;
                        localtime_r(&nowEpoch, &tmv);
                        RtcDateTime dt;
                        dt.year   = (uint16_t)(tmv.tm_year + 1900);
                        dt.month  = (uint8_t)(tmv.tm_mon + 1);
                        dt.day    = (uint8_t)tmv.tm_mday;
                        dt.hour   = (uint8_t)tmv.tm_hour;
                        dt.minute = (uint8_t)tmv.tm_min;
                        dt.second = (uint8_t)tmv.tm_sec;
                        dt.dayOfWeek = (uint8_t)(tmv.tm_wday + 1); // tm_wday (0..6) -> chuẩn RTC (1..7)
                        Rtc.setDateTime(dt);

                        portENTER_CRITICAL(&s_mux);
                        s_ntpSynced = true;
                        portEXIT_CRITICAL(&s_mux);
                        ESP_LOGI(TAG_NET, "NTP synchronized to %s: %04u-%02u-%02u %02u:%02u:%02u",
                                 RTC_USE_DS1307 ? "DS1307" : "DS3231MZ",
                                 (unsigned)dt.year, (unsigned)dt.month, (unsigned)dt.day,
                                 (unsigned)dt.hour, (unsigned)dt.minute, (unsigned)dt.second);
                    }
                }

                // Phát bản tin telemetry JSON định kỳ mỗi NET_STATUS_INTERVAL_MS (30 giây) hoặc ngay khi vừa kết nối
                bool publish = false;
                portENTER_CRITICAL(&s_mux);
                if (s_mqttConnected &&
                    (s_lastStatusPubMs == 0 || (uint32_t)(now - s_lastStatusPubMs) >= NET_STATUS_INTERVAL_MS)) {
                    s_lastStatusPubMs = now;
                    publish = true;
                }
                portEXIT_CRITICAL(&s_mux);
                if (publish) publishTelemetry();
            }
        }

        // Bước 6: Ngủ tối đa 500 ms hoặc thức dậy tức thì khi có tín hiệu từ pause/resume provisioning
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
    }
}
