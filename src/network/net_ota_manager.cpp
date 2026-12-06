#include "network/net_ota_manager.h"
#include "app/app_controller.h"
#include "audio/audio_engine.h"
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

static const char* const NET_NVS_NS = "piano_net";

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t s_netTask = NULL;
static bool s_starting = false;
static esp_mqtt_client_handle_t s_mqttClient = NULL;

static bool s_enabled = (NET_DEFAULT_ENABLED != 0);
static char s_wifiSsid[64] = "";
static char s_wifiPass[64] = "";
static char s_mqttUri[128] = "";
static char s_activeMqttUri[128] = "";
static char s_topicPrefix[32] = "";

static char s_deviceId[16] = "000000";
static char s_clientId[32] = "piano_s3_000000";
static char s_topicStatus[64] = "";
static char s_topicCmd[64] = "";
static char s_topicOtaAll[64] = "";
static char s_topicOtaProg[64] = "";
static char s_partLabel[20] = "app0";

static bool s_wifiConnected = false;
static bool s_mqttConnected = false;
static bool s_ntpSynced = false;
static bool s_ntpStarted = false;
static bool s_otaUpdating = false;
static uint8_t s_otaProgress = 0;
static int8_t s_rssi = 0;
static char s_ipStr[20] = "0.0.0.0";
static char s_otaMessage[48] = "";

static bool s_otaRequested = false;
static char s_pendingOtaUrl[192] = "";
static bool s_configDirty = false;
static uint32_t s_lastStatusPubMs = 0;
static uint32_t s_lastWifiAttemptMs = 0;
static uint8_t s_lastReportedOtaDecile = 255;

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

static void rebuildTopics(const char* prefix) {
    const char* pfx = (prefix[0] != '\0') ? prefix : NET_TOPIC_PREFIX;
    snprintf(s_clientId,     sizeof(s_clientId),     "%s_%s",           pfx, s_deviceId);
    snprintf(s_topicStatus,  sizeof(s_topicStatus),  "%s/%s/status",    pfx, s_deviceId);
    snprintf(s_topicCmd,     sizeof(s_topicCmd),     "%s/%s/cmd",       pfx, s_deviceId);
    snprintf(s_topicOtaAll,  sizeof(s_topicOtaAll),  "%s/all/ota",      pfx);
    snprintf(s_topicOtaProg, sizeof(s_topicOtaProg), "%s/%s/ota_prog",  pfx, s_deviceId);
}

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

static void handleMqttPayload(const char* payload) {
    if (!payload || payload[0] == '\0') {
        return;
    }
    Serial.printf("[MQTT] Command received: %s\n", payload);

    // Hỗ trợ gửi trực tiếp URL ("http://...") tới topic all/ota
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
        Serial.println("[MQTT] Reboot command received");
        Power.setAmpEnabled(false);
        vTaskDelay(pdMS_TO_TICKS(150));
        ESP.restart();
    }
}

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
        Serial.printf("[MQTT] Connected; subscribed: %s & %s\n", s_topicCmd, s_topicOtaAll);
        break;
    }
    case MQTT_EVENT_DISCONNECTED: {
        portENTER_CRITICAL(&s_mux);
        s_mqttConnected = false;
        portEXIT_CRITICAL(&s_mux);
        Serial.println("[MQTT] Broker disconnected");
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

void NetOtaManager::begin() {
    // Xác nhận ảnh firmware hiện tại hoạt động tốt (hủy rollback tự động sau OTA)
    esp_ota_mark_app_valid_cancel_rollback();

    const esp_partition_t* running = esp_ota_get_running_partition();
    if (running != NULL) {
        copyStr(s_partLabel, sizeof(s_partLabel), running->label);
    }

    uint64_t mac = ESP.getEfuseMac();
    snprintf(s_deviceId, sizeof(s_deviceId), "%06X", (unsigned)((mac >> 24) & 0xFFFFFFULL));

    // Đọc cấu hình mạng từ NVS (nếu chưa có thì dùng mặc định từ config.h)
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

    Serial.printf("[NetOTA] DeviceID=%s | Partition=%s | FW=%s | NetEnabled=%s\n",
                  s_deviceId, s_partLabel, FW_VERSION_STR, s_enabled ? "ON" : "STANDBY");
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
        if (result != pdPASS) Serial.println("[NetOTA] Failed to create NetTask");
    }
}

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

void NetOtaManager::startMqttClient() {
    if (s_mqttClient != NULL || s_activeMqttUri[0] == '\0') {
        return;
    }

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
        Serial.printf("[MQTT] Connecting to %s...\n", s_activeMqttUri);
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
    PowerStatus pwr = Power.status();
    RtcDateTime dt;
    Rtc.getNow(dt);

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
    esp_mqtt_client_publish(s_mqttClient, s_topicOtaProg, json, 0, 0, 0);
}

void NetOtaManager::performOta(const char* url) {
    PowerStatus pwr = Power.status();
    if (!pwr.onAdapter && pwr.batteryPresent && pwr.percent < OTA_MIN_BAT_PCT) {
        Serial.printf("[OTA] Update rejected: low battery (%u%% < %u%%)\n",
                      (unsigned)pwr.percent, (unsigned)OTA_MIN_BAT_PCT);
        portENTER_CRITICAL(&s_mux);
        copyStr(s_otaMessage, sizeof(s_otaMessage), "Low battery (<20%); connect power");
        portEXIT_CRITICAL(&s_mux);
        publishOtaProgress("error", 0, "low_battery");
        return;
    }

    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("[OTA] Error: WiFi disconnected");
        publishOtaProgress("error", 0, "wifi_disconnected");
        return;
    }

    Serial.printf("[OTA] Downloading firmware: %s\n", url);
    portENTER_CRITICAL(&s_mux);
    s_otaUpdating = true;
    s_otaProgress = 0;
    copyStr(s_otaMessage, sizeof(s_otaMessage), "Downloading firmware...");
    portEXIT_CRITICAL(&s_mux);
    s_lastReportedOtaDecile = 0;
    publishOtaProgress("downloading", 0, "started");

    // Tắt toàn bộ nốt nhạc và khóa cứng Amp Class-D (AMP_MUTE_PIN = LOW) chống rè khi ghi Flash
    Audio.allNotesOff();
    vTaskDelay(pdMS_TO_TICKS(60));
    Power.setAmpEnabled(false);
    vTaskDelay(pdMS_TO_TICKS(40));

    Update.onProgress([](size_t curr, size_t total) {
        uint8_t pct = (total > 0) ? (uint8_t)((curr * 100UL) / total) : 0;
        portENTER_CRITICAL(&s_mux);
        s_otaProgress = pct;
        portEXIT_CRITICAL(&s_mux);
        uint8_t decile = (uint8_t)(pct / 10U);
        if (decile != s_lastReportedOtaDecile) {
            s_lastReportedOtaDecile = decile;
            Serial.printf("[OTA] Progress: %u%%\n", (unsigned)pct);
        }
    });

    httpUpdate.rebootOnUpdate(false);
    WiFiClient client;
    t_httpUpdate_return ret = httpUpdate.update(client, String(url));

    if (ret == HTTP_UPDATE_OK) {
        portENTER_CRITICAL(&s_mux);
        s_otaProgress = 100;
        copyStr(s_otaMessage, sizeof(s_otaMessage), "Update complete; restarting...");
        portEXIT_CRITICAL(&s_mux);
        publishOtaProgress("rebooting", 100, "ok");
        Serial.println("[OTA] Update complete; restarting ESP32-S3");
        vTaskDelay(pdMS_TO_TICKS(500));
        ESP.restart();
    } else {
        String err = httpUpdate.getLastErrorString();
        Serial.printf("[OTA] Update failed (%d): %s\n", (int)httpUpdate.getLastError(), err.c_str());
        portENTER_CRITICAL(&s_mux);
        s_otaUpdating = false;
        copyStr(s_otaMessage, sizeof(s_otaMessage), err.c_str());
        portEXIT_CRITICAL(&s_mux);
        publishOtaProgress("error", s_otaProgress, err.c_str());

        // Mở lại loa nếu OTA thất bại
        Power.setAmpEnabled(true);
    }
}

void NetOtaManager::taskEntry(void* arg) {
    NetOtaManager* self = static_cast<NetOtaManager*>(arg);
    self->taskLoop();
}

void NetOtaManager::taskLoop() {
    for (;;) {
        bool en = false;
        bool dirty = false;
        bool doOta = false;
        char ssid[64];
        char pass[64];
        char otaUrl[192];

        portENTER_CRITICAL(&s_mux);
        en = s_enabled;
        dirty = s_configDirty;
        s_configDirty = false;
        doOta = s_otaRequested;
        s_otaRequested = false;
        copyStr(ssid, sizeof(ssid), s_wifiSsid);
        copyStr(pass, sizeof(pass), s_wifiPass);
        copyStr(otaUrl, sizeof(otaUrl), s_pendingOtaUrl);
        portEXIT_CRITICAL(&s_mux);

        if (dirty) {
            stopMqttClient();
            char prefix[sizeof(s_topicPrefix)];
            portENTER_CRITICAL(&s_mux);
            copyStr(s_activeMqttUri, sizeof(s_activeMqttUri), s_mqttUri);
            copyStr(prefix, sizeof(prefix), s_topicPrefix);
            portEXIT_CRITICAL(&s_mux);
            rebuildTopics(prefix);
            if (!en) {
                WiFi.disconnect(true);
                WiFi.mode(WIFI_OFF);
                portENTER_CRITICAL(&s_mux);
                s_wifiConnected = false;
                s_ntpStarted = false;
                copyStr(s_ipStr, sizeof(s_ipStr), "0.0.0.0");
                portEXIT_CRITICAL(&s_mux);
                Serial.println("[NetOTA] WiFi/MQTT disabled (standby)");
            } else {
                s_lastWifiAttemptMs = 0;
            }
        }

        if (doOta && otaUrl[0] != '\0') {
            performOta(otaUrl);
        }

        uint32_t now = millis();
        if (en && ssid[0] != '\0') {
            wl_status_t st = WiFi.status();
            if (st != WL_CONNECTED) {
                if (isWifiConnected()) {
                    portENTER_CRITICAL(&s_mux);
                    s_wifiConnected = false;
                    copyStr(s_ipStr, sizeof(s_ipStr), "0.0.0.0");
                    portEXIT_CRITICAL(&s_mux);
                    stopMqttClient();
                }
                if (s_lastWifiAttemptMs == 0 || (uint32_t)(now - s_lastWifiAttemptMs) >= 15000UL) {
                    s_lastWifiAttemptMs = now;
                    WiFi.mode(WIFI_STA);
                    WiFi.setSleep(true); // Modem sleep giúp giảm dòng tiêu thụ khi dùng Pin 3S
                    WiFi.begin(ssid, pass);
                    Serial.printf("[NetOTA] Connecting to WiFi '%s'...\n", ssid);
                }
            } else {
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
                    Serial.printf("[NetOTA] WiFi OK! IP=%s RSSI=%d dBm\n", ipBuf, (int)rssiVal);
                    if (!s_ntpStarted) {
                        configTzTime("ICT-7", "pool.ntp.org", "time.nist.gov");
                        s_ntpStarted = true;
                    }
                }
                if (s_mqttClient == NULL) {
                    startMqttClient();
                }

                // Tự đồng bộ giờ NTP xuống RTC phần cứng một lần khi có mạng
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
                        dt.dayOfWeek = (uint8_t)(tmv.tm_wday + 1);
                        Rtc.setDateTime(dt);

                        portENTER_CRITICAL(&s_mux);
                        s_ntpSynced = true;
                        portEXIT_CRITICAL(&s_mux);
                        Serial.printf("[NetOTA] NTP synchronized to %s: %04u-%02u-%02u %02u:%02u:%02u\n",
                                      RTC_USE_DS1307 ? "DS1307" : "DS3231MZ",
                                      (unsigned)dt.year, (unsigned)dt.month, (unsigned)dt.day,
                                      (unsigned)dt.hour, (unsigned)dt.minute, (unsigned)dt.second);
                    }
                }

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

        vTaskDelay(pdMS_TO_TICKS(500));
    }
}
