// ============================================================================
// sd_storage.cpp — Trình điều khiển microSD trên bus FSPI & phát hiện cắm nóng
// ============================================================================
// Phần cứng & bus SPI:
//   - Sử dụng bộ điều khiển FSPI (SPI2/FSPI độc lập) của ESP32-S3:
//       * CS   = PIN_SD_CS   (GPIO 4, điều khiển thủ công mức LOW khi chọn thẻ)
//       * MOSI = PIN_SD_MOSI (GPIO 5)
//       * SCLK = PIN_SD_SCLK (GPIO 6)
//       * MISO = PIN_SD_MISO (GPIO 7, bật kéo lên nội tránh chân nổi 0x00)
//   - Tách riêng hoàn toàn khỏi bus HSPI của màn hình LCD ILI9341 để hai ngoại
//     vi có thể vận hành song song không cần phân chia lại chân hay tần số SPI.
//   - Pha nhận diện (probe) chạy ở 400 kHz theo đặc tả khởi tạo SD Card; pha
//     mount hệ thống tệp FAT32 hoạt động ở 20 MHz (20,000,000 Hz).
//
// Bối cảnh thực thi & đồng bộ luồng:
//   - Chỉ gọi từ các tác vụ trên Core 1 (setup, InputTask/MidiRecorder, UiTask,
//     UsbTask). Không truy cập từ AudioTask (Core 0) để tránh nghẽn luồng I2S.
//   - Mọi thao tác mount/remount và đọc/ghi tệp trên đối tượng SD toàn cục phải
//     tuần tự hóa thông qua FreeRTOS Mutex s_sdMutex (SdCard.lock() / unlock()).
// ============================================================================

#include "storage/sd_storage.h"
#include "core/app_log.h"
#include "core/config.h"

#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

SdStorage SdCard;

namespace {

// ============================================================================
// TRẠNG THÁI NỘI BỘ BUS FSPI & KHÓA ĐỒNG BỘ
// ============================================================================
static const char* const TAG = "SD";
SPIClass s_sdSpi(FSPI);             // Instance FSPI chuyên biệt cho khe microSD
SemaphoreHandle_t s_sdMutex = NULL; // Mutex FreeRTOS bảo vệ mọi giao dịch SPI/FAT32
bool s_spiInit = false;             // Cờ đánh dấu bus FSPI đã gọi begin() một lần
bool s_mounted = false;             // Trạng thái phân vùng FAT32 hiện đang mount

/**
 * @brief Khởi tạo phần cứng chân CS và bus FSPI một lần duy nhất (idempotent).
 * @details Đưa CS lên HIGH trước khi kích hoạt SPI để tránh thẻ nhận xung rác,
 *          đồng thời bật điện trở kéo lên nội trên MISO để đảm bảo khi không
 *          gắn thẻ (hoặc trên bo mạch trần chưa có pull-up ngoài) đường MISO
 *          luôn đọc về 0xFF thay vì trôi nổi 0x00.
 */
static void ensureSpiInit() {
    if (!s_spiInit) {
        pinMode(PIN_SD_CS, OUTPUT);
        digitalWrite(PIN_SD_CS, HIGH);
        s_sdSpi.begin(PIN_SD_SCLK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS);
        // Kéo lên nhẹ trên MISO tránh thả nổi 0x00 khi test board trần chưa có trở ngoài
        gpio_pullup_en((gpio_num_t)PIN_SD_MISO);
        s_spiInit = true;
    }
}

/**
 * @brief Probe nhanh phát hiện sự hiện diện của thẻ microSD bằng SPI thô (CMD0 + CMD8).
 * @details Thư viện SD.begin() mặc định sẽ thử lại rất lâu (~1 giây) và xuất nhiều
 *          log lỗi khi khe trống, gây giật giao diện LCD và phím đàn. Hàm này giao
 *          tiếp trực tiếp ở 400 kHz (~1 ms, hoàn toàn yên lặng) để kiểm tra chắc chắn
 *          có thẻ thật hay không trước khi gọi SD.begin().
 * @warning Chỉ được gọi khi thẻ chưa mount (!s_mounted) vì CMD0 sẽ reset trạng thái
 *          SPI nội bộ của thẻ đang hoạt động.
 * @return true nếu nhận được phản hồi hợp lệ của thẻ SDv1 hoặc SDv2/SDHC/SDXC.
 */
static bool probeCardPresent() {
    ensureSpiInit();

    // Khung lệnh chuẩn SPI SD 6 byte: [0x40 | cmd_idx, arg[31:24..0], CRC7 | stop_bit]
    static const uint8_t kCmd0[6] = {0x40, 0x00, 0x00, 0x00, 0x00, 0x95}; // CMD0: GO_IDLE_STATE (CRC cố định 0x95)
    static const uint8_t kCmd8[6] = {0x48, 0x00, 0x00, 0x01, 0xAA, 0x87}; // CMD8: SEND_IF_COND (VHS=2.7-3.6V, check=0xAA, CRC=0x87)

    bool present = false;
    s_sdSpi.beginTransaction(SPISettings(400000U, MSBFIRST, SPI_MODE0));

    // Thử tối đa 2 vòng nhằm vượt qua trạng thái dội tiếp điểm khi mới cắm nóng thẻ
    for (uint8_t attempt = 0; attempt < 2 && !present; ++attempt) {
        // Đặc tả SD yêu cầu >= 74 xung clock với CS=HIGH (10 byte = 80 xung) để đánh thức thẻ vào SPI mode
        digitalWrite(PIN_SD_CS, HIGH);
        for (uint8_t i = 0; i < 10; ++i) {
            s_sdSpi.transfer(0xFF);
        }

        // Kéo CS xuống LOW để chọn thẻ và phát 8 xung đệm trước byte đầu tiên của lệnh
        digitalWrite(PIN_SD_CS, LOW);
        s_sdSpi.transfer(0xFF);

        // Bước 1: Gửi CMD0 (GO_IDLE_STATE) và đọc tối đa 16 byte chờ phản hồi R1 == 0x01 (bit Idle = 1)
        for (uint8_t i = 0; i < sizeof(kCmd0); ++i) {
            s_sdSpi.transfer(kCmd0[i]);
        }
        bool gotIdle = false;
        for (uint8_t i = 0; i < 16; ++i) {
            if (s_sdSpi.transfer(0xFF) == 0x01U) {
                gotIdle = true;
                break;
            }
        }

        // Bước 2: Xác thực lại bằng CMD8 (tránh báo giả do nhiễu hoặc chân MISO bị kéo sai)
        if (gotIdle) {
            s_sdSpi.transfer(0xFF); // Khoảng nghỉ >= 8 xung clock (N_CR/N_RC) giữa 2 lệnh liên tiếp
            for (uint8_t i = 0; i < sizeof(kCmd8); ++i) {
                s_sdSpi.transfer(kCmd8[i]);
            }
            // Đợi byte R1 đầu tiên khác 0xFF (tối đa 16 byte theo đặc tả độ trễ N_CR)
            uint8_t r1 = 0xFFU;
            for (uint8_t i = 0; i < 16; ++i) {
                uint8_t b = s_sdSpi.transfer(0xFF);
                if (b != 0xFFU) {
                    r1 = b;
                    break;
                }
            }
            if (r1 == 0x01U) {
                // Thẻ SDv2 / SDHC / SDXC: đọc tiếp 4 byte phản hồi R7 và kiểm tra echo điện áp (0x01) + pattern (0xAA)
                uint8_t r7[4];
                for (uint8_t i = 0; i < 4; ++i) {
                    r7[i] = s_sdSpi.transfer(0xFF);
                }
                if ((r7[2] & 0x0FU) == 0x01U && r7[3] == 0xAAU) {
                    present = true;
                }
            } else if (r1 == 0x05U) {
                // Thẻ SDv1 cũ: bit 0 (Idle) + bit 2 (Illegal Command cho CMD8) => vẫn là thẻ hợp lệ
                present = true;
            }
        }

        // Nhả CS lên HIGH và bơm thêm 8 xung clock để thẻ đưa chân MISO về trạng thái trở kháng cao (High-Z)
        digitalWrite(PIN_SD_CS, HIGH);
        s_sdSpi.transfer(0xFF);
    }

    s_sdSpi.endTransaction();
    return present;
}

} // namespace

// ============================================================================
// PHƯƠNG THỨC CÔNG KHAI CỦA SdStorage
// ============================================================================

bool SdStorage::begin() {
    if (s_sdMutex == NULL) {
        s_sdMutex = xSemaphoreCreateMutex();
    }
    ensureSpiInit();

    // Kiểm tra nhanh có thẻ cắm trong khe hay không trước khi gọi SD.begin()
    if (!probeCardPresent()) {
        s_mounted = false;
        ESP_LOGW(TAG, "No microSD card detected");
        return false;
    }

    // Mount hệ thống tệp FAT32 trên bus FSPI ở tốc độ 20 MHz
    s_mounted = SD.begin(PIN_SD_CS, s_sdSpi, 20000000U);
    if (s_mounted) {
        ESP_LOGI(TAG, "microSD mounted, %llu MiB",
                 (unsigned long long)(SD.cardSize() / (1024ULL * 1024ULL)));
    } else {
        ESP_LOGW(TAG, "microSD detected but mount failed (check FAT32 format)");
    }
    return s_mounted;
}

bool SdStorage::ensureMounted() {
    // Giữ mutex độc quyền suốt quá trình kiểm tra/remount để tránh xung đột với task khác
    if (!lock(500)) {
        return false;
    }
    // Nhánh nhanh: thẻ đã mount và driver vẫn báo loại thẻ hợp lệ
    if (s_mounted && SD.cardType() != CARD_NONE) {
        unlock();
        return true;
    }
    // Nếu trước đó đã mount nhưng thẻ vừa bị rút ra, dọn dẹp phiên FATFS cũ trước khi thử lại
    if (s_mounted) {
        SD.end();
        s_mounted = false;
    }
    // Probe nhanh bằng CMD0+CMD8 xem có thẻ mới cắm nóng hay không
    if (!probeCardPresent()) {
        unlock();
        return false;
    }
    // Mount lại phân vùng FAT32 ở 20 MHz
    s_mounted = SD.begin(PIN_SD_CS, s_sdSpi, 20000000U);
    if (s_mounted) {
        ESP_LOGI(TAG, "microSD mounted, %llu MiB",
                 (unsigned long long)(SD.cardSize() / (1024ULL * 1024ULL)));
    } else {
        ESP_LOGW(TAG, "microSD detected but mount failed (check FAT32 format)");
    }
    unlock();
    return s_mounted;
}

bool SdStorage::available() const { return s_mounted; }
uint64_t SdStorage::capacityBytes() const { return s_mounted ? SD.cardSize() : 0; }
uint64_t SdStorage::usedBytes() const { return s_mounted ? SD.usedBytes() : 0; }

bool SdStorage::lock(uint32_t timeoutMs) {
    // Khởi tạo lười (lazy-init) phòng trường hợp lock() bị gọi trước begin()
    if (s_sdMutex == NULL) {
        s_sdMutex = xSemaphoreCreateMutex();
        if (s_sdMutex == NULL) {
            return false;
        }
    }
    return (xSemaphoreTake(s_sdMutex, pdMS_TO_TICKS(timeoutMs)) == pdTRUE);
}

void SdStorage::unlock() {
    if (s_sdMutex != NULL) {
        xSemaphoreGive(s_sdMutex);
    }
}
