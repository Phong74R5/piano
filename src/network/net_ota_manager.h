#pragma once

#include <stddef.h>
#include <stdint.h>

struct NetOtaStatus {
    bool enabled;
    bool wifiConnected;
    bool mqttConnected;
    bool ntpSynced;
    bool otaUpdating;
    uint8_t otaProgress; // 0..100
    int8_t rssi;
    char ipStr[20];
    char otaMessage[48];
};

class NetOtaManager {
public:
    void begin(); // Xác nhận OTA boot health, đọc cấu hình NVS; chỉ chạy WiFi nếu đang bật
    void startTaskIfEnabled();

    // Cấu hình động (lưu NVS namespace "piano_net", gọi được từ USB-CDC CLI hoặc code tương lai)
    void setEnabled(bool enable);
    void configureWifi(const char* ssid, const char* pass);
    void configureMqtt(const char* brokerUri, const char* topicPrefix = nullptr);
    bool requestOta(const char* url);

    bool isEnabled() const;
    bool isWifiConnected() const;
    bool isMqttConnected() const;
    bool isUpdating() const;
    uint8_t otaProgress() const;
    void getStatus(NetOtaStatus& out) const;
    const char* deviceId() const;
    const char* activePartitionLabel() const;

private:
    void ensureTaskStarted();
    static void taskEntry(void* arg);
    void taskLoop();
    void startMqttClient();
    void stopMqttClient();
    void publishTelemetry();
    void publishOtaProgress(const char* state, uint8_t pct, const char* msg);
    void performOta(const char* url);
};

extern NetOtaManager NetOta;
