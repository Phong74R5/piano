#include "storage/sd_storage.h"
#include "core/config.h"

#include <Arduino.h>
#include <SPI.h>
#include <SD.h>

SdStorage SdCard;

namespace {
SPIClass s_sdSpi(FSPI);
bool s_mounted = false;
}

bool SdStorage::begin() {
    pinMode(PIN_SD_CS, OUTPUT);
    digitalWrite(PIN_SD_CS, HIGH);
    s_sdSpi.begin(PIN_SD_SCLK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS);
    s_mounted = SD.begin(PIN_SD_CS, s_sdSpi, 20000000U);
    if (s_mounted) {
        Serial.printf("[SD] microSD mounted, %llu MiB\n",
                      (unsigned long long)(SD.cardSize() / (1024ULL * 1024ULL)));
    } else {
        Serial.println("[SD] No usable microSD card");
    }
    return s_mounted;
}

bool SdStorage::available() const { return s_mounted; }
uint64_t SdStorage::capacityBytes() const { return s_mounted ? SD.cardSize() : 0; }
