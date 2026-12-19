#include "network/ble_provisioning.h"
#include "network/net_ota_manager.h"
#include "core/config.h"

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiProv.h>
#include <stdio.h>
#include <string.h>

BleProvisioning BleProvision;

namespace {
char s_service[20];
char s_pop[12];
char s_ssid[64];
char s_pass[64];
bool s_received = false;

void onProvisionEvent(arduino_event_t* event) {
    if (event->event_id == ARDUINO_EVENT_PROV_CRED_RECV) {
        snprintf(s_ssid, sizeof(s_ssid), "%s",
                 (const char*)event->event_info.prov_cred_recv.ssid);
        snprintf(s_pass, sizeof(s_pass), "%s",
                 (const char*)event->event_info.prov_cred_recv.password);
        s_received = s_ssid[0] != '\0';
    } else if (event->event_id == ARDUINO_EVENT_PROV_END && s_received) {
        NetOta.configureWifi(s_ssid, s_pass);
        memset(s_pass, 0, sizeof(s_pass));
        s_received = false;
        Serial.println("[BLE] Wi-Fi credentials saved; networking enabled");
    }
}
}

void BleProvisioning::beginIfNeeded() {
    Preferences prefs;
    bool configured = false;
    if (prefs.begin("piano_net", true)) {
        configured = prefs.getString("ssid", NET_DEFAULT_WIFI_SSID).length() != 0;
        prefs.end();
    }
    if (configured) return;

#if CONFIG_BLUEDROID_ENABLED
    const uint32_t id = (uint32_t)(ESP.getEfuseMac() & 0xFFFFFFULL);
    snprintf(s_service, sizeof(s_service), "PROV_%06X", id);
    snprintf(s_pop, sizeof(s_pop), "%06X", id);
    WiFi.onEvent(onProvisionEvent);
    Serial.printf("[BLE] Provisioning %s; proof of possession: %s\n", s_service, s_pop);
    WiFiProv.beginProvision(WIFI_PROV_SCHEME_BLE,
                            WIFI_PROV_SCHEME_HANDLER_FREE_BTDM,
                            WIFI_PROV_SECURITY_1, s_pop, s_service,
                            nullptr, nullptr, true);
#else
    Serial.println("[BLE] Bluedroid is unavailable in this firmware build");
#endif
}
