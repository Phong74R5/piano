#include "ui/ui_manager.h"
#include "app/app_controller.h"
#include "audio/audio_engine.h"
#include "core/config.h"
#include "drivers/led_controller.h"
#include "network/net_ota_manager.h"
#include "drivers/power_manager.h"
#include "drivers/rtc_manager.h"
#include "core/settings.h"
#include "core/songs.h"
#include "usb/usb_manager.h"

#include <TFT_eSPI.h>
#include <stdio.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

UiManager Ui;

namespace {

static const int16_t BODY_H = SCREEN_H - TOPBAR_H; // 216 px

static inline uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return (uint16_t)(((r & 0xF8U) << 8) | ((g & 0xFCU) << 3) | (b >> 3));
}

// Bảng màu giao diện (RGB565)
static const uint16_t C_BG         = rgb565(12, 16, 26);
static const uint16_t C_TOPBAR     = rgb565(20, 27, 42);
static const uint16_t C_PANEL      = rgb565(24, 32, 48);
static const uint16_t C_PANEL_HI   = rgb565(34, 52, 86);
static const uint16_t C_BORDER     = rgb565(58, 72, 98);
static const uint16_t C_TEXT       = rgb565(240, 245, 255);
static const uint16_t C_MUTED      = rgb565(145, 160, 185);
static const uint16_t C_BLUE       = rgb565(0, 115, 240);
static const uint16_t C_GREEN      = rgb565(26, 175, 70);
static const uint16_t C_ORANGE     = rgb565(235, 130, 0);
static const uint16_t C_RED        = rgb565(220, 40, 40);
static const uint16_t C_RED_DARK   = rgb565(95, 20, 20);
static const uint16_t C_YELLOW     = rgb565(250, 210, 40);
static const uint16_t C_CYAN       = rgb565(45, 210, 230);
static const uint16_t C_KEY_WHITE  = rgb565(240, 244, 248);
static const uint16_t C_KEY_BLACK  = rgb565(26, 30, 38);
static const uint16_t C_KEY_BORDER = rgb565(65, 75, 92);

static TFT_eSPI s_tft;
static TFT_eSprite s_topSpr(&s_tft);
static TFT_eSprite s_bodySpr(&s_tft);

static QueueHandle_t s_btnQueue = NULL;

static Screen s_screen = Screen::Play;
static bool s_navDirty = true;

// Trạng thái Menu
static const uint8_t MENU_ITEM_COUNT = (uint8_t)(5 + SONG_COUNT);
static const uint8_t MENU_VISIBLE_ROWS = 7;
static uint8_t s_menuCursor = 1;
static uint8_t s_menuScroll = 0;

// Trạng thái Config (cuộn 6 mục, hiển thị 4 hàng cùng lúc)
static const uint8_t CONFIG_ITEM_COUNT = 6;
static const uint8_t CONFIG_VISIBLE_ROWS = 4;
static uint8_t s_configCursor = 0;
static uint8_t s_configScroll = 0;
static bool s_configEditing = false;
static uint8_t s_rtcEditHour = 0;
static uint8_t s_rtcEditMin = 0;

// Overlay âm lượng nhanh ở màn PLAY
static bool s_volOverlayActive = false;
static uint32_t s_volOverlayMs = 0;

static void createSpriteWithFallback(TFT_eSprite& spr, int16_t w, int16_t h, const char* tag) {
    spr.setColorDepth(16);
    if (spr.createSprite(w, h) != nullptr) {
        return;
    }
    Serial.printf("[UI] Canh bao: %s 16-bit that bai, thu 8-bit\n", tag);
    spr.setColorDepth(8);
    if (spr.createSprite(w, h) == nullptr) {
        Serial.printf("[UI] Loi cap phat sprite %s\n", tag);
    }
}

// ============================================================================
// NHẬN DIỆN HỢP ÂM TỪ BITMASK 25 PHÍM
// ============================================================================
static void identifyChord(uint32_t heldMask, char* out, size_t outSz) {
    static const char* const NOTE_PC[12] = {
        "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"
    };
    struct ChordTpl {
        uint16_t mask;
        const char* suffix;
    };
    static const ChordTpl TEMPLATES[] = {
        {(1U << 0) | (1U << 4) | (1U << 7),               ""},
        {(1U << 0) | (1U << 3) | (1U << 7),               "m"},
        {(1U << 0) | (1U << 3) | (1U << 6),               "dim"},
        {(1U << 0) | (1U << 4) | (1U << 8),               "aug"},
        {(1U << 0) | (1U << 2) | (1U << 7),               "sus2"},
        {(1U << 0) | (1U << 5) | (1U << 7),               "sus4"},
        {(1U << 0) | (1U << 4) | (1U << 7) | (1U << 10),  "7"},
        {(1U << 0) | (1U << 4) | (1U << 7) | (1U << 11),  "maj7"},
        {(1U << 0) | (1U << 3) | (1U << 7) | (1U << 10),  "m7"},
        {(1U << 0) | (1U << 7),                           "5"}
    };

    out[0] = '\0';
    if (heldMask == 0) {
        return;
    }

    uint16_t pcMask = 0;
    int8_t bassKey = -1;
    for (uint8_t k = 0; k < NUM_PIANO_KEYS; ++k) {
        if (heldMask & (1UL << k)) {
            if (bassKey < 0) {
                bassKey = (int8_t)k;
            }
            pcMask |= (uint16_t)(1U << (k % 12U));
        }
    }

    uint8_t pcCount = 0;
    for (uint8_t i = 0; i < 12; ++i) {
        if (pcMask & (1U << i)) {
            pcCount++;
        }
    }
    if (pcCount < 2 || bassKey < 0) {
        return;
    }

    uint8_t bassPc = (uint8_t)(bassKey % 12);
    const size_t nTpl = sizeof(TEMPLATES) / sizeof(TEMPLATES[0]);

    // Ưu tiên gốc hợp âm trùng nốt bass trước
    for (int pass = 0; pass < 2; ++pass) {
        for (uint8_t root = 0; root < 12; ++root) {
            if (pass == 0 && root != bassPc) {
                continue;
            }
            if (pass == 1 && root == bassPc) {
                continue;
            }

            uint16_t rotated = (uint16_t)(((pcMask >> root) | (pcMask << (12U - root))) & 0x0FFFU);
            for (size_t t = 0; t < nTpl; ++t) {
                if (rotated == TEMPLATES[t].mask) {
                    if (root == bassPc) {
                        snprintf(out, outSz, "%s%s", NOTE_PC[root], TEMPLATES[t].suffix);
                    } else {
                        snprintf(out, outSz, "%s%s/%s", NOTE_PC[root], TEMPLATES[t].suffix, NOTE_PC[bassPc]);
                    }
                    return;
                }
            }
        }
    }
}

// ============================================================================
// WIDGET BÀN PHÍM PIANO 25 PHÍM (C4..C6) DÙNG CHUNG
// ============================================================================
static void drawKeyboard(const uint16_t keyColors[NUM_PIANO_KEYS], int16_t yTop) {
    static const int8_t WHITE_MAP[12] = {0, -1, 1, -1, 2, 3, -1, 4, -1, 5, -1, 6};
    static const int8_t BLACK_AFTER[12] = {-1, 0, -1, 1, -1, -1, 3, -1, 4, -1, 5, -1};

    const int16_t x0 = 2;
    const int16_t whiteW = 21;
    const int16_t whiteH = 60;
    const int16_t blackW = 13;
    const int16_t blackH = 36;

    s_bodySpr.setTextFont(1);
    s_bodySpr.setTextDatum(BC_DATUM);

    // Vẽ 15 phím trắng trước
    for (uint8_t k = 0; k < NUM_PIANO_KEYS; ++k) {
        uint8_t oct = (uint8_t)(k / 12U);
        uint8_t semi = (uint8_t)(k % 12U);
        int8_t wLocal = WHITE_MAP[semi];
        if (wLocal < 0) {
            continue;
        }

        int16_t wIdx = (int16_t)oct * 7 + (int16_t)wLocal;
        int16_t wx = x0 + wIdx * whiteW;
        uint16_t fill = (keyColors[k] != 0) ? keyColors[k] : C_KEY_WHITE;

        s_bodySpr.fillRect(wx, yTop, whiteW - 1, whiteH, fill);
        s_bodySpr.drawRect(wx, yTop, whiteW - 1, whiteH, C_KEY_BORDER);

        if (semi == 0) {
            uint16_t lblCol = (keyColors[k] != 0) ? C_TEXT : rgb565(70, 80, 95);
            s_bodySpr.setTextColor(lblCol, fill);
            s_bodySpr.drawString(keyName(k), wx + (whiteW / 2), yTop + whiteH - 3);
        }
    }

    // Vẽ 10 phím đen đè lên trên
    for (uint8_t k = 0; k < NUM_PIANO_KEYS; ++k) {
        uint8_t oct = (uint8_t)(k / 12U);
        uint8_t semi = (uint8_t)(k % 12U);
        int8_t bLocal = BLACK_AFTER[semi];
        if (bLocal < 0) {
            continue;
        }

        int16_t wAfter = (int16_t)oct * 7 + (int16_t)bLocal;
        int16_t bx = x0 + (wAfter + 1) * whiteW - (blackW / 2);
        uint16_t fill = (keyColors[k] != 0) ? keyColors[k] : C_KEY_BLACK;

        s_bodySpr.fillRect(bx, yTop, blackW, blackH, fill);
        s_bodySpr.drawRect(bx, yTop, blackW, blackH, C_KEY_BORDER);
    }
}

// ============================================================================
// THANH TRẠNG THÁI TOP BAR (320x24)
// ============================================================================
static void drawTopBar(const AppSnapshot& app, const PowerStatus& pwr, uint8_t volPct,
                       const RtcDateTime& dt, bool usbOn, bool mqttOn, uint32_t nowMs) {
    s_topSpr.fillSprite(C_TOPBAR);
    s_topSpr.drawFastHLine(0, TOPBAR_H - 1, SCREEN_W, C_BORDER);

    // 1. Nhãn chế độ bên trái
    const char* modeStr = "FREE";
    uint16_t modeCol = C_BLUE;
    if (app.mode == PlayMode::Practice) {
        modeStr = "PRACTICE";
        modeCol = C_GREEN;
    } else if (app.mode == PlayMode::Demo) {
        modeStr = "DEMO";
        modeCol = C_ORANGE;
    }

    s_topSpr.fillRoundRect(4, 3, 68, 18, 4, modeCol);
    s_topSpr.setTextFont(2);
    s_topSpr.setTextDatum(MC_DATUM);
    s_topSpr.setTextColor(C_TEXT, modeCol);
    s_topSpr.drawString(modeStr, 38, 12);

    // 2. Biểu tượng loa + Âm lượng
    int16_t spkX = 76;
    uint16_t spkCol = pwr.idle ? C_YELLOW : C_TEXT;
    s_topSpr.fillRect(spkX, 9, 3, 6, spkCol);
    s_topSpr.fillTriangle(spkX + 3, 9, spkX + 7, 5, spkX + 7, 18, spkCol);
    s_topSpr.fillTriangle(spkX + 3, 9, spkX + 3, 14, spkX + 7, 18, spkCol);

    char volBuf[16];
    if (pwr.idle) {
        snprintf(volBuf, sizeof(volBuf), "MUTE");
    } else {
        snprintf(volBuf, sizeof(volBuf), "%u%%", (unsigned)volPct);
    }
    s_topSpr.setTextFont(2);
    s_topSpr.setTextDatum(ML_DATUM);
    s_topSpr.setTextColor(pwr.idle ? C_YELLOW : C_TEXT, C_TOPBAR);
    s_topSpr.drawString(volBuf, spkX + 10, 12);

    // 2B. Đồng hồ RTC (HH:MM) ở giữa thanh TopBar + chấm trạng thái USB / MQTT
    char clkBuf[10];
    snprintf(clkBuf, sizeof(clkBuf), "%02u%c%02u",
             (unsigned)dt.hour, ((dt.second % 2U) == 0U) ? ':' : ' ', (unsigned)dt.minute);
    s_topSpr.setTextFont(2);
    s_topSpr.setTextDatum(MC_DATUM);
    s_topSpr.setTextColor(C_CYAN, C_TOPBAR);
    s_topSpr.drawString(clkBuf, 152, 12);

    if (!pwr.lowBattery) {
        if (usbOn) {
            s_topSpr.fillRoundRect(175, 5, 22, 14, 3, C_BLUE);
            s_topSpr.setTextFont(1);
            s_topSpr.setTextDatum(MC_DATUM);
            s_topSpr.setTextColor(C_TEXT, C_BLUE);
            s_topSpr.drawString("USB", 186, 12);
        } else if (mqttOn) {
            s_topSpr.fillRoundRect(175, 5, 22, 14, 3, C_GREEN);
            s_topSpr.setTextFont(1);
            s_topSpr.setTextDatum(MC_DATUM);
            s_topSpr.setTextColor(C_TEXT, C_GREEN);
            s_topSpr.drawString("NET", 186, 12);
        }
    }

    // 3. Trạng thái nguồn bên phải
    if (pwr.lowBattery) {
        bool blinkOn = ((nowMs / 500UL) % 2UL) == 0UL;
        uint16_t bg = blinkOn ? C_RED : C_RED_DARK;
        uint16_t fg = blinkOn ? C_TEXT : C_YELLOW;
        char lowBuf[24];
        snprintf(lowBuf, sizeof(lowBuf), "PIN YEU %.1fV", pwr.batteryV);
        s_topSpr.fillRoundRect(196, 2, 120, 19, 4, bg);
        s_topSpr.setTextFont(2);
        s_topSpr.setTextDatum(MC_DATUM);
        s_topSpr.setTextColor(fg, bg);
        s_topSpr.drawString(lowBuf, 256, 11);
    } else if (pwr.onAdapter) {
        char pwrBuf[24];
        if (pwr.batteryPresent) {
            snprintf(pwrBuf, sizeof(pwrBuf), "AC %.1fV", pwr.batteryV);
        } else {
            snprintf(pwrBuf, sizeof(pwrBuf), "AC 15V");
        }
        // Biểu tượng phích cắm nhỏ
        int16_t wText = s_topSpr.textWidth(pwrBuf, 2);
        int16_t px = SCREEN_W - 6 - wText - 16;
        s_topSpr.fillRect(px, 6, 2, 4, C_CYAN);
        s_topSpr.fillRect(px + 5, 6, 2, 4, C_CYAN);
        s_topSpr.fillRect(px - 1, 10, 9, 5, C_CYAN);
        s_topSpr.drawFastVLine(px + 3, 15, 4, C_CYAN);

        s_topSpr.setTextFont(2);
        s_topSpr.setTextDatum(MR_DATUM);
        s_topSpr.setTextColor(C_CYAN, C_TOPBAR);
        s_topSpr.drawString(pwrBuf, SCREEN_W - 6, 12);
    } else {
        char batBuf[24];
        if (!pwr.batteryPresent) {
            snprintf(batBuf, sizeof(batBuf), "--.-V");
        } else {
            snprintf(batBuf, sizeof(batBuf), "%u%% %.1fV", (unsigned)pwr.percent, pwr.batteryV);
        }

        s_topSpr.setTextFont(2);
        int16_t wText = s_topSpr.textWidth(batBuf, 2);
        int16_t bx = SCREEN_W - 6 - wText - 28;
        int16_t by = 6;

        // Vẽ khung pin 22x11
        s_topSpr.drawRect(bx, by, 20, 11, C_TEXT);
        s_topSpr.fillRect(bx + 20, by + 3, 2, 5, C_TEXT);

        if (pwr.batteryPresent) {
            uint16_t fillCol = C_GREEN;
            if (pwr.percent <= 20) {
                fillCol = C_RED;
            } else if (pwr.percent <= 50) {
                fillCol = C_YELLOW;
            }
            int16_t fillW = (int16_t)(((int32_t)pwr.percent * 16L + 50L) / 100L);
            if (fillW > 0) {
                s_topSpr.fillRect(bx + 2, by + 2, fillW, 7, fillCol);
            }
        }

        s_topSpr.setTextDatum(MR_DATUM);
        s_topSpr.setTextColor(C_TEXT, C_TOPBAR);
        s_topSpr.drawString(batBuf, SCREEN_W - 6, 12);
    }

    s_topSpr.pushSprite(0, 0);
}

// ============================================================================
// VẼ MÀN HÌNH CHƠI ĐÀN (PLAY_SCREEN)
// ============================================================================
static void drawPlayScreen(const AppSnapshot& app, uint32_t nowMs) {
    s_bodySpr.fillSprite(C_BG);

    uint16_t keyColors[NUM_PIANO_KEYS];
    memset(keyColors, 0, sizeof(keyColors));

    if (app.mode == PlayMode::FreePlay) {
        s_bodySpr.setTextFont(2);
        s_bodySpr.setTextDatum(TC_DATUM);
        s_bodySpr.setTextColor(C_CYAN, C_BG);
        s_bodySpr.drawString("CHOI TU DO", SCREEN_W / 2, 8);

        char notesBuf[96];
        notesBuf[0] = '\0';
        size_t pos = 0;
        for (uint8_t k = 0; k < NUM_PIANO_KEYS; ++k) {
            if (app.heldMask & (1UL << k)) {
                keyColors[k] = C_BLUE;
                const char* nm = keyName(k);
                int n = snprintf(notesBuf + pos, sizeof(notesBuf) - pos, "%s%s",
                                 (pos > 0) ? " - " : "", nm);
                if (n > 0) {
                    pos += (size_t)n;
                }
                if (pos >= sizeof(notesBuf) - 6) {
                    break;
                }
            }
        }

        if (pos == 0) {
            s_bodySpr.setTextFont(4);
            s_bodySpr.setTextDatum(MC_DATUM);
            s_bodySpr.setTextColor(C_MUTED, C_BG);
            s_bodySpr.drawString("Bam phim de choi...", SCREEN_W / 2, 66);
        } else {
            s_bodySpr.setFreeFont(&FreeSansBold18pt7b);
            int16_t wFree = s_bodySpr.textWidth(notesBuf);
            s_bodySpr.setTextDatum(MC_DATUM);
            s_bodySpr.setTextColor(C_TEXT, C_BG);
            if (wFree <= SCREEN_W - 16) {
                s_bodySpr.drawString(notesBuf, SCREEN_W / 2, 58);
            } else {
                s_bodySpr.setTextFont(4);
                s_bodySpr.drawString(notesBuf, SCREEN_W / 2, 58);
            }
            s_bodySpr.setTextFont(2);

            char chordBuf[24];
            identifyChord(app.heldMask, chordBuf, sizeof(chordBuf));
            if (chordBuf[0] != '\0') {
                char line[40];
                snprintf(line, sizeof(line), "Hop am: %s", chordBuf);
                s_bodySpr.setTextFont(4);
                s_bodySpr.setTextDatum(MC_DATUM);
                s_bodySpr.setTextColor(C_YELLOW, C_BG);
                s_bodySpr.drawString(line, SCREEN_W / 2, 104);
            }
        }

        s_bodySpr.setTextFont(2);
        s_bodySpr.setTextDatum(BC_DATUM);
        s_bodySpr.setTextColor(C_MUTED, C_BG);
        s_bodySpr.drawString("UP/DOWN: Am luong   MENU: Che do", SCREEN_W / 2, 148);
    } else if (app.mode == PlayMode::Practice) {
        const char* title = (app.song < SONG_COUNT) ? SONGS[app.song].shortTitle : "--";
        uint16_t pct = (app.total > 0) ? (uint16_t)(((uint32_t)app.pos * 100UL) / app.total) : 0;

        s_bodySpr.setTextFont(2);
        s_bodySpr.setTextDatum(TL_DATUM);
        s_bodySpr.setTextColor(C_TEXT, C_BG);
        s_bodySpr.drawString(title, 10, 6);

        char progBuf[24];
        snprintf(progBuf, sizeof(progBuf), "%u/%u (%u%%)",
                 (unsigned)app.pos, (unsigned)app.total, (unsigned)pct);
        s_bodySpr.setTextDatum(TR_DATUM);
        s_bodySpr.setTextColor(C_GREEN, C_BG);
        s_bodySpr.drawString(progBuf, SCREEN_W - 10, 6);

        // Thanh tiến độ
        s_bodySpr.drawRect(10, 26, 300, 10, C_BORDER);
        int16_t fillW = (app.total > 0) ? (int16_t)(((int32_t)app.pos * 296L) / (int32_t)app.total) : 0;
        if (fillW > 0) {
            s_bodySpr.fillRect(12, 28, fillW, 6, C_GREEN);
        }

        if (app.finished) {
            s_bodySpr.fillRoundRect(24, 44, 272, 98, 8, C_PANEL);
            s_bodySpr.drawRoundRect(24, 44, 272, 98, 8, C_GREEN);

            s_bodySpr.setTextFont(4);
            s_bodySpr.setTextDatum(MC_DATUM);
            s_bodySpr.setTextColor(C_GREEN, C_PANEL);
            s_bodySpr.drawString("HOAN THANH!", SCREEN_W / 2, 68);

            char statBuf[40];
            snprintf(statBuf, sizeof(statBuf), "Dung: %u   Sai: %u",
                     (unsigned)app.correct, (unsigned)app.wrong);
            s_bodySpr.setTextFont(2);
            s_bodySpr.setTextColor(C_TEXT, C_PANEL);
            s_bodySpr.drawString(statBuf, SCREEN_W / 2, 98);

            s_bodySpr.setTextColor(C_YELLOW, C_PANEL);
            s_bodySpr.drawString("SEL: Choi lai", SCREEN_W / 2, 122);

            for (uint8_t k = 0; k < NUM_PIANO_KEYS; ++k) {
                if (app.heldMask & (1UL << k)) {
                    keyColors[k] = C_BLUE;
                }
            }
        } else {
            s_bodySpr.setTextFont(2);
            s_bodySpr.setTextDatum(TL_DATUM);
            s_bodySpr.setTextColor(C_MUTED, C_BG);
            s_bodySpr.drawString("Bam not:", 12, 46);

            s_bodySpr.setFreeFont(&FreeSansBold24pt7b);
            s_bodySpr.setTextDatum(MC_DATUM);
            s_bodySpr.setTextColor(C_GREEN, C_BG);
            const char* curName = (app.currentKey >= 0) ? keyName((uint8_t)app.currentKey) : "--";
            s_bodySpr.drawString(curName, 74, 88);
            s_bodySpr.setTextFont(2);

            // Danh sách 3-4 nốt kế tiếp
            s_bodySpr.setTextDatum(TL_DATUM);
            s_bodySpr.setTextColor(C_MUTED, C_BG);
            s_bodySpr.drawString("Tiep theo:", 152, 46);

            char nextBuf[40];
            nextBuf[0] = '\0';
            size_t npos = 0;
            for (uint8_t i = 0; i < app.nextCount && i < 4; ++i) {
                int n = snprintf(nextBuf + npos, sizeof(nextBuf) - npos, "%s%s",
                                 (i > 0) ? " " : "", keyName((uint8_t)app.nextKeys[i]));
                if (n > 0) {
                    npos += (size_t)n;
                }
            }
            if (npos == 0) {
                snprintf(nextBuf, sizeof(nextBuf), "(Het bai)");
            }
            s_bodySpr.setTextFont(4);
            s_bodySpr.setTextColor(C_TEXT, C_BG);
            s_bodySpr.drawString(nextBuf, 152, 66);

            char okBuf[20];
            char errBuf[20];
            snprintf(okBuf, sizeof(okBuf), "Dung: %u", (unsigned)app.correct);
            snprintf(errBuf, sizeof(errBuf), "Sai: %u", (unsigned)app.wrong);

            s_bodySpr.setTextFont(2);
            s_bodySpr.setTextColor(C_GREEN, C_BG);
            s_bodySpr.drawString(okBuf, 152, 108);
            s_bodySpr.setTextColor(C_RED, C_BG);
            s_bodySpr.drawString(errBuf, 236, 108);

            s_bodySpr.setTextDatum(BC_DATUM);
            s_bodySpr.setTextColor(C_MUTED, C_BG);
            s_bodySpr.drawString("SEL: Choi lai", SCREEN_W / 2, 148);

            if (app.currentKey >= 0 && app.currentKey < NUM_PIANO_KEYS) {
                keyColors[app.currentKey] = C_GREEN;
            }
            if (app.lastWrongKey >= 0 && app.lastWrongKey < NUM_PIANO_KEYS &&
                (uint32_t)(nowMs - app.lastWrongMs) < 300UL) {
                keyColors[app.lastWrongKey] = C_RED;
            }
        }
    } else {
        // DEMO_MODE
        const char* title = (app.song < SONG_COUNT) ? SONGS[app.song].shortTitle : "--";
        s_bodySpr.setTextFont(2);
        s_bodySpr.setTextDatum(TL_DATUM);
        s_bodySpr.setTextColor(C_TEXT, C_BG);
        s_bodySpr.drawString(title, 10, 6);

        char bpmBuf[20];
        snprintf(bpmBuf, sizeof(bpmBuf), "BPM %u", (unsigned)Settings::tempo());
        s_bodySpr.setTextDatum(TR_DATUM);
        s_bodySpr.setTextColor(C_ORANGE, C_BG);
        s_bodySpr.drawString(bpmBuf, SCREEN_W - 10, 6);

        s_bodySpr.drawRect(10, 26, 300, 10, C_BORDER);
        int16_t fillW = (app.total > 0) ? (int16_t)(((int32_t)app.pos * 296L) / (int32_t)app.total) : 0;
        if (fillW > 0) {
            s_bodySpr.fillRect(12, 28, fillW, 6, C_ORANGE);
        }

        const char* stStr = "DANG PHAT";
        uint16_t stCol = C_ORANGE;
        if (app.finished) {
            stStr = "KET THUC";
            stCol = C_CYAN;
        } else if (app.paused) {
            stStr = "TAM DUNG";
            stCol = C_YELLOW;
        }

        s_bodySpr.setTextFont(4);
        s_bodySpr.setTextDatum(MC_DATUM);
        s_bodySpr.setTextColor(stCol, C_BG);
        s_bodySpr.drawString(stStr, SCREEN_W / 2, 56);

        s_bodySpr.setFreeFont(&FreeSansBold24pt7b);
        s_bodySpr.setTextColor(C_TEXT, C_BG);
        const char* noteStr = (app.currentKey >= 0) ? keyName((uint8_t)app.currentKey) : "--";
        s_bodySpr.drawString(noteStr, SCREEN_W / 2, 102);
        s_bodySpr.setTextFont(2);

        s_bodySpr.setTextDatum(BC_DATUM);
        s_bodySpr.setTextColor(C_MUTED, C_BG);
        s_bodySpr.drawString(app.finished ? "SEL: Phat lai" : "SEL: Tam dung / Tiep tuc",
                             SCREEN_W / 2, 148);

        for (uint8_t k = 0; k < NUM_PIANO_KEYS; ++k) {
            if (app.heldMask & (1UL << k)) {
                keyColors[k] = C_BLUE;
            }
        }
        if (!app.finished && !app.paused &&
            app.currentKey >= 0 && app.currentKey < NUM_PIANO_KEYS) {
            keyColors[app.currentKey] = C_ORANGE;
        }
    }

    drawKeyboard(keyColors, BODY_H - 60);

    // Overlay âm lượng nhanh khi nhấn UP/DOWN tại PLAY_SCREEN
    if (s_volOverlayActive && (uint32_t)(nowMs - s_volOverlayMs) < 1500UL) {
        uint8_t vol = Settings::volume();
        s_bodySpr.fillRoundRect(50, 56, 220, 62, 8, C_TOPBAR);
        s_bodySpr.drawRoundRect(50, 56, 220, 62, 8, C_CYAN);

        char vBuf[24];
        snprintf(vBuf, sizeof(vBuf), "AM LUONG: %u%%", (unsigned)vol);
        s_bodySpr.setTextFont(4);
        s_bodySpr.setTextDatum(MC_DATUM);
        s_bodySpr.setTextColor(C_TEXT, C_TOPBAR);
        s_bodySpr.drawString(vBuf, SCREEN_W / 2, 76);

        s_bodySpr.drawRect(68, 96, 184, 10, C_BORDER);
        int16_t vw = (int16_t)(((int32_t)vol * 180L) / 100L);
        if (vw > 0) {
            s_bodySpr.fillRect(70, 98, vw, 6, C_CYAN);
        }
    }

    s_bodySpr.pushSprite(0, TOPBAR_H);
}

// ============================================================================
// MÀN HÌNH MENU (MENU_SCREEN)
// ============================================================================
static bool isMenuSelectable(uint8_t idx) {
    return (idx != 0 && idx != 4 && idx < MENU_ITEM_COUNT);
}

static void moveMenuCursor(int8_t dir) {
    for (uint8_t step = 0; step < MENU_ITEM_COUNT; ++step) {
        int16_t next = (int16_t)s_menuCursor + (int16_t)dir;
        if (next < 0) {
            next = (int16_t)(MENU_ITEM_COUNT - 1);
        } else if (next >= MENU_ITEM_COUNT) {
            next = 0;
        }
        s_menuCursor = (uint8_t)next;
        if (isMenuSelectable(s_menuCursor)) {
            break;
        }
    }

    if (s_menuCursor < s_menuScroll) {
        s_menuScroll = s_menuCursor;
        if (s_menuScroll == 1) {
            s_menuScroll = 0;
        }
    } else if (s_menuCursor >= (uint8_t)(s_menuScroll + MENU_VISIBLE_ROWS)) {
        s_menuScroll = (uint8_t)(s_menuCursor - MENU_VISIBLE_ROWS + 1);
    }
}

static void drawMenuScreen(const AppSnapshot& app) {
    s_bodySpr.fillSprite(C_BG);

    const int16_t rowH = 26;
    const int16_t yStart = 6;

    for (uint8_t row = 0; row < MENU_VISIBLE_ROWS; ++row) {
        uint8_t idx = (uint8_t)(s_menuScroll + row);
        if (idx >= MENU_ITEM_COUNT) {
            break;
        }

        int16_t ry = yStart + (int16_t)row * rowH;

        if (idx == 0 || idx == 4) {
            const char* hdr = (idx == 0) ? "CHE DO" : "BAI MAU";
            s_bodySpr.setTextFont(2);
            s_bodySpr.setTextDatum(ML_DATUM);
            s_bodySpr.setTextColor(C_CYAN, C_BG);
            s_bodySpr.drawString(hdr, 12, ry + rowH / 2);
            s_bodySpr.drawFastHLine(12, ry + rowH - 2, SCREEN_W - 24, C_BORDER);
            continue;
        }

        const char* label = "";
        bool isActive = false;
        if (idx >= 1 && idx <= 3) {
            static const char* const MODE_NAMES[3] = {"FREE PLAY", "PRACTICE", "DEMO"};
            uint8_t m = (uint8_t)(idx - 1);
            label = MODE_NAMES[m];
            isActive = ((uint8_t)app.mode == m);
        } else {
            uint8_t sIdx = (uint8_t)(idx - 5);
            if (sIdx < SONG_COUNT) {
                label = SONGS[sIdx].title;
                isActive = (app.song == sIdx);
            }
        }

        bool selected = (idx == s_menuCursor);
        uint16_t bg = selected ? C_PANEL_HI : C_PANEL;
        s_bodySpr.fillRoundRect(10, ry + 1, SCREEN_W - 20, rowH - 2, 4, bg);
        if (selected) {
            s_bodySpr.drawRoundRect(10, ry + 1, SCREEN_W - 20, rowH - 2, 4, C_YELLOW);
        }

        s_bodySpr.setTextFont(2);
        s_bodySpr.setTextDatum(ML_DATUM);
        s_bodySpr.setTextColor(selected ? C_YELLOW : C_TEXT, bg);
        s_bodySpr.drawString(label, 20, ry + rowH / 2);

        if (isActive) {
            s_bodySpr.setTextDatum(MR_DATUM);
            s_bodySpr.setTextColor(C_GREEN, bg);
            s_bodySpr.drawString("*", SCREEN_W - 20, ry + rowH / 2);
        }
    }

    s_bodySpr.setTextFont(2);
    s_bodySpr.setTextDatum(BC_DATUM);
    s_bodySpr.setTextColor(C_MUTED, C_BG);
    s_bodySpr.drawString("UP/DOWN: Chon   SEL: OK   MENU: Dong", SCREEN_W / 2, BODY_H - 4);

    s_bodySpr.pushSprite(0, TOPBAR_H);
}

// ============================================================================
// MÀN HÌNH CẤU HÌNH (CONFIG_SCREEN) & MÀN HÌNH TIẾN ĐỘ OTA
// ============================================================================
static void drawOtaScreen(const NetOtaStatus& ns) {
    s_bodySpr.fillSprite(C_BG);
    s_bodySpr.fillRoundRect(20, 28, 280, 152, 8, C_PANEL);
    s_bodySpr.drawRoundRect(20, 28, 280, 152, 8, C_CYAN);

    s_bodySpr.setTextFont(4);
    s_bodySpr.setTextDatum(MC_DATUM);
    s_bodySpr.setTextColor(C_CYAN, C_PANEL);
    s_bodySpr.drawString("CAP NHAT OTA", SCREEN_W / 2, 58);

    char pctBuf[16];
    snprintf(pctBuf, sizeof(pctBuf), "%u%%", (unsigned)ns.otaProgress);
    s_bodySpr.setFreeFont(&FreeSansBold18pt7b);
    s_bodySpr.setTextColor(C_YELLOW, C_PANEL);
    s_bodySpr.drawString(pctBuf, SCREEN_W / 2, 98);
    s_bodySpr.setTextFont(2);

    s_bodySpr.drawRect(40, 126, 240, 14, C_BORDER);
    int16_t fw = (int16_t)(((int32_t)ns.otaProgress * 236L) / 100L);
    if (fw > 0) {
        s_bodySpr.fillRect(42, 128, fw, 10, C_GREEN);
    }

    s_bodySpr.setTextColor(C_MUTED, C_PANEL);
    const char* msg = (ns.otaMessage[0] != '\0') ? ns.otaMessage : "Khong tat nguon...";
    s_bodySpr.drawString(msg, SCREEN_W / 2, 160);

    s_bodySpr.pushSprite(0, TOPBAR_H);
}

static void drawConfigScreen(const RtcDateTime& dt) {
    s_bodySpr.fillSprite(C_BG);

    s_bodySpr.setTextFont(2);
    s_bodySpr.setTextDatum(TL_DATUM);
    s_bodySpr.setTextColor(C_CYAN, C_BG);
    s_bodySpr.drawString("CAU HINH HE THONG", 12, 4);

    // Hiển thị trạng thái phần cứng DS3231 + nhiệt độ ở góc phải
    char rtcInfo[28];
    if (Rtc.isHardwarePresent()) {
        snprintf(rtcInfo, sizeof(rtcInfo), "DS3231 %.1fC", Rtc.temperatureC());
    } else {
        snprintf(rtcInfo, sizeof(rtcInfo), "RTC NOI");
    }
    s_bodySpr.setTextDatum(TR_DATUM);
    s_bodySpr.setTextColor(Rtc.isHardwarePresent() ? C_GREEN : C_MUTED, C_BG);
    s_bodySpr.drawString(rtcInfo, SCREEN_W - 12, 4);

    uint8_t dispHour = (s_configEditing && s_configCursor == 4) ? s_rtcEditHour : dt.hour;
    uint8_t dispMin  = (s_configEditing && s_configCursor == 5) ? s_rtcEditMin  : dt.minute;

    struct CfgItemView {
        const char* name;
        uint16_t val;
        uint16_t minVal;
        uint16_t maxVal;
        const char* unit;
        uint16_t barColor;
    };

    const CfgItemView items[CONFIG_ITEM_COUNT] = {
        {"Am luong loa",     Settings::volume(),        VOL_MIN,     VOL_MAX,     "%",    C_CYAN},
        {"Do sang LED",      Settings::ledBrightness(), LED_BRI_MIN, LED_BRI_MAX, "%",    C_GREEN},
        {"Do sang LCD",      Settings::lcdBrightness(), LCD_BRI_MIN, LCD_BRI_MAX, "%",    C_BLUE},
        {"Toc do DEMO",      Settings::tempo(),         TEMPO_MIN,   TEMPO_MAX,   " BPM", C_ORANGE},
        {"Chinh Gio (RTC)",  dispHour,                  0,           23,          " h",   C_YELLOW},
        {"Chinh Phut (RTC)", dispMin,                   0,           59,          " m",   C_YELLOW}
    };

    const int16_t yStart = 24;
    const int16_t itemH = 41;

    for (uint8_t row = 0; row < CONFIG_VISIBLE_ROWS; ++row) {
        uint8_t i = (uint8_t)(s_configScroll + row);
        if (i >= CONFIG_ITEM_COUNT) {
            break;
        }
        int16_t iy = yStart + (int16_t)row * itemH;
        bool selected = (i == s_configCursor);
        bool editing = (selected && s_configEditing);
        uint16_t bg = selected ? C_PANEL_HI : C_PANEL;

        s_bodySpr.fillRoundRect(10, iy, SCREEN_W - 20, itemH - 4, 5, bg);
        if (editing) {
            s_bodySpr.drawRoundRect(10, iy, SCREEN_W - 20, itemH - 4, 5, C_YELLOW);
        } else if (selected) {
            s_bodySpr.drawRoundRect(10, iy, SCREEN_W - 20, itemH - 4, 5, C_CYAN);
        }

        s_bodySpr.setTextFont(2);
        s_bodySpr.setTextDatum(TL_DATUM);
        s_bodySpr.setTextColor(selected ? C_TEXT : C_MUTED, bg);
        s_bodySpr.drawString(items[i].name, 20, iy + 5);

        char valBuf[24];
        if (i >= 4) {
            if (editing) {
                snprintf(valBuf, sizeof(valBuf), "< %02u%s >", (unsigned)items[i].val, items[i].unit);
            } else {
                snprintf(valBuf, sizeof(valBuf), "%02u%s", (unsigned)items[i].val, items[i].unit);
            }
        } else if (editing) {
            snprintf(valBuf, sizeof(valBuf), "< %u%s >", (unsigned)items[i].val, items[i].unit);
        } else {
            snprintf(valBuf, sizeof(valBuf), "%u%s", (unsigned)items[i].val, items[i].unit);
        }
        s_bodySpr.setTextDatum(TR_DATUM);
        s_bodySpr.setTextColor(editing ? C_YELLOW : C_TEXT, bg);
        s_bodySpr.drawString(valBuf, SCREEN_W - 20, iy + 5);

        // Thanh mức giá trị
        int16_t barX = 20;
        int16_t barY = iy + 24;
        int16_t barW = SCREEN_W - 40;
        s_bodySpr.drawRect(barX, barY, barW, 7, C_BORDER);
        uint16_t span = (uint16_t)(items[i].maxVal - items[i].minVal);
        int16_t fillW = (span > 0)
                            ? (int16_t)(((int32_t)(items[i].val - items[i].minVal) * (barW - 4)) / span)
                            : 0;
        if (fillW > 0) {
            s_bodySpr.fillRect(barX + 2, barY + 2, fillW, 3, items[i].barColor);
        }
    }

    s_bodySpr.setTextFont(2);
    s_bodySpr.setTextDatum(BC_DATUM);
    s_bodySpr.setTextColor(C_MUTED, C_BG);
    s_bodySpr.drawString(
        s_configEditing ? "UP/DOWN: Tang/Giam   SEL: Luu"
                        : "UP/DOWN: Chon   SEL: Sua   CFG: Dong",
        SCREEN_W / 2, BODY_H - 4);

    s_bodySpr.pushSprite(0, TOPBAR_H);
}

// ============================================================================
// XỬ LÝ 5 NÚT ĐIỀU KHIỂN UI (STATE MACHINE)
// ============================================================================
static void adjustConfigItem(uint8_t idx, int8_t dir) {
    switch (idx) {
    case 0: {
        int16_t v = (int16_t)Settings::volume() + (int16_t)dir * (int16_t)VOL_STEP;
        uint8_t nv = (uint8_t)clampv<int16_t>(v, VOL_MIN, VOL_MAX);
        Settings::setVolume(nv);
        Audio.setVolume(nv);
        break;
    }
    case 1: {
        int16_t v = (int16_t)Settings::ledBrightness() + (int16_t)dir * (int16_t)LED_BRI_STEP;
        uint8_t nv = (uint8_t)clampv<int16_t>(v, LED_BRI_MIN, LED_BRI_MAX);
        Settings::setLedBrightness(nv);
        Leds.setBrightness(nv);
        break;
    }
    case 2: {
        int16_t v = (int16_t)Settings::lcdBrightness() + (int16_t)dir * (int16_t)LCD_BRI_STEP;
        uint8_t nv = (uint8_t)clampv<int16_t>(v, LCD_BRI_MIN, LCD_BRI_MAX);
        Settings::setLcdBrightness(nv);
        Power.setBacklight(nv);
        break;
    }
    case 3: {
        int16_t v = (int16_t)Settings::tempo() + (int16_t)dir * (int16_t)TEMPO_STEP;
        uint16_t nv = (uint16_t)clampv<int16_t>(v, TEMPO_MIN, TEMPO_MAX);
        Settings::setTempo(nv);
        break;
    }
    case 4: {
        int16_t h = ((int16_t)s_rtcEditHour + (int16_t)dir + 24) % 24;
        s_rtcEditHour = (uint8_t)h;
        break;
    }
    case 5: {
        int16_t m = ((int16_t)s_rtcEditMin + (int16_t)dir + 60) % 60;
        s_rtcEditMin = (uint8_t)m;
        break;
    }
    default:
        break;
    }
}

static void syncConfigScroll() {
    if (s_configCursor < s_configScroll) {
        s_configScroll = s_configCursor;
    } else if (s_configCursor >= (uint8_t)(s_configScroll + CONFIG_VISIBLE_ROWS)) {
        s_configScroll = (uint8_t)(s_configCursor - CONFIG_VISIBLE_ROWS + 1);
    }
}

static void handleButton(const InputEvent& ev, uint32_t nowMs) {
    if (ev.type == InputType::ButtonRelease) {
        return;
    }

    bool isPress = (ev.type == InputType::ButtonPress);
    bool isRepeat = (ev.type == InputType::ButtonRepeat);
    if (!isPress && !isRepeat) {
        return;
    }

    // Chuyển màn hình Menu / Config
    if (isPress && ev.id == BTN_MENU) {
        if (s_screen == Screen::Menu) {
            s_screen = Screen::Play;
        } else {
            if (s_screen == Screen::Config) {
                s_configEditing = false;
                Settings::requestSave();
            }
            AppSnapshot snap;
            App.getSnapshot(snap);
            s_menuCursor = (uint8_t)(1 + clampv<uint8_t>((uint8_t)snap.mode, 0, 2));
            s_menuScroll = 0;
            s_volOverlayActive = false;
            s_screen = Screen::Menu;
        }
        s_navDirty = true;
        return;
    }

    if (isPress && ev.id == BTN_CONFIG) {
        if (s_screen == Screen::Config) {
            s_configEditing = false;
            Settings::requestSave();
            s_screen = Screen::Play;
        } else {
            s_configEditing = false;
            s_volOverlayActive = false;
            s_screen = Screen::Config;
        }
        s_navDirty = true;
        return;
    }

    if (s_screen == Screen::Play) {
        if (ev.id == BTN_UP || ev.id == BTN_DOWN) {
            int8_t dir = (ev.id == BTN_UP) ? 1 : -1;
            int16_t v = (int16_t)Settings::volume() + (int16_t)dir * (int16_t)VOL_STEP;
            uint8_t nv = (uint8_t)clampv<int16_t>(v, VOL_MIN, VOL_MAX);
            Settings::setVolume(nv);
            Audio.setVolume(nv);
            Settings::requestSave();
            s_volOverlayActive = true;
            s_volOverlayMs = nowMs;
            s_navDirty = true;
        } else if (isPress && ev.id == BTN_SEL) {
            AppSnapshot snap;
            App.getSnapshot(snap);
            if (snap.mode == PlayMode::Practice) {
                AppCmd cmd = {AppCmdType::Restart, 0, 0};
                App.postCommand(cmd);
            } else if (snap.mode == PlayMode::Demo) {
                AppCmd cmd = {AppCmdType::TogglePause, 0, 0};
                App.postCommand(cmd);
            } else {
                AppCmd cmd = {AppCmdType::Panic, 0, 0};
                App.postCommand(cmd);
            }
            s_navDirty = true;
        }
    } else if (s_screen == Screen::Menu) {
        if (ev.id == BTN_UP) {
            moveMenuCursor(-1);
            s_navDirty = true;
        } else if (ev.id == BTN_DOWN) {
            moveMenuCursor(1);
            s_navDirty = true;
        } else if (isPress && ev.id == BTN_SEL) {
            if (s_menuCursor >= 1 && s_menuCursor <= 3) {
                uint8_t m = (uint8_t)(s_menuCursor - 1);
                AppCmd cmd = {AppCmdType::SetMode, m, 0};
                App.postCommand(cmd);
                Settings::setMode(m);
                Settings::requestSave();
                s_screen = Screen::Play;
            } else if (s_menuCursor >= 5 && s_menuCursor < MENU_ITEM_COUNT) {
                uint8_t sg = (uint8_t)(s_menuCursor - 5);
                AppCmd selCmd = {AppCmdType::SelectSong, sg, 0};
                App.postCommand(selCmd);
                Settings::setSong(sg);

                AppSnapshot snap;
                App.getSnapshot(snap);
                if (snap.mode == PlayMode::FreePlay) {
                    uint8_t prac = (uint8_t)PlayMode::Practice;
                    AppCmd modeCmd = {AppCmdType::SetMode, prac, 0};
                    App.postCommand(modeCmd);
                    Settings::setMode(prac);
                }

                Settings::requestSave();
                s_screen = Screen::Play;
            }
            s_navDirty = true;
        }
    } else if (s_screen == Screen::Config) {
        if (!s_configEditing) {
            if (ev.id == BTN_UP) {
                s_configCursor = (s_configCursor == 0) ? (CONFIG_ITEM_COUNT - 1) : (uint8_t)(s_configCursor - 1);
                syncConfigScroll();
                s_navDirty = true;
            } else if (ev.id == BTN_DOWN) {
                s_configCursor = (uint8_t)((s_configCursor + 1) % CONFIG_ITEM_COUNT);
                syncConfigScroll();
                s_navDirty = true;
            } else if (isPress && ev.id == BTN_SEL) {
                if (s_configCursor == 4 || s_configCursor == 5) {
                    RtcDateTime dt;
                    Rtc.getNow(dt);
                    s_rtcEditHour = dt.hour;
                    s_rtcEditMin = dt.minute;
                }
                s_configEditing = true;
                s_navDirty = true;
            }
        } else {
            if (ev.id == BTN_UP) {
                adjustConfigItem(s_configCursor, 1);
                s_navDirty = true;
            } else if (ev.id == BTN_DOWN) {
                adjustConfigItem(s_configCursor, -1);
                s_navDirty = true;
            } else if (isPress && ev.id == BTN_SEL) {
                if (s_configCursor == 4 || s_configCursor == 5) {
                    RtcDateTime dt;
                    Rtc.getNow(dt);
                    if (s_configCursor == 4) {
                        dt.hour = s_rtcEditHour;
                    } else {
                        dt.minute = s_rtcEditMin;
                        dt.second = 0;
                    }
                    Rtc.setDateTime(dt);
                } else {
                    Settings::requestSave();
                }
                s_configEditing = false;
                s_navDirty = true;
            }
        }
    }
}

} // namespace

void UiManager::begin() {
    s_btnQueue = xQueueCreate(16, sizeof(InputEvent));

    s_tft.init();
    // Chế độ ngang 320x240 (đổi sang 3 nếu màn hình bị xoay ngược 180 độ)
    s_tft.setRotation(1);
    s_tft.fillScreen(C_BG);

    // Tạo màn hình chào khởi động trực tiếp (lần duy nhất vẽ thẳng lên s_tft)
    s_tft.setFreeFont(&FreeSansBold24pt7b);
    s_tft.setTextDatum(MC_DATUM);
    s_tft.setTextColor(C_CYAN, C_BG);
    s_tft.drawString("PIANO S3", SCREEN_W / 2, (SCREEN_H / 2) - 14);
    s_tft.setTextFont(2);
    s_tft.setTextColor(C_MUTED, C_BG);
    s_tft.drawString("ESP32-S3 Digital Piano", SCREEN_W / 2, (SCREEN_H / 2) + 26);

    createSpriteWithFallback(s_topSpr, SCREEN_W, TOPBAR_H, "TopBar");
    createSpriteWithFallback(s_bodySpr, SCREEN_W, BODY_H, "Body");

    Power.setBacklight(Settings::lcdBrightness());
}

void UiManager::postButton(const InputEvent& ev) {
    if (s_btnQueue == NULL) {
        return;
    }
    xQueueSend(s_btnQueue, &ev, 0);
}

void UiManager::run() {
    uint32_t lastAppVer = 0;
    uint32_t lastPwrVer = 0;
    PlayMode lastMode = PlayMode::FreePlay;
    uint8_t lastVol = 255;
    uint32_t lastBlinkStep = 0;
    uint8_t lastClockSec = 255;
    bool lastUsbMounted = false;
    bool lastMqttConn = false;
    bool lastOtaUpdating = false;
    uint8_t lastOtaPct = 255;
    bool prevWrongFlash = false;
    bool firstFrame = true;

    bool needBody = true;
    uint32_t lastBodyDrawMs = 0;

    TickType_t lastWake = xTaskGetTickCount();

    for (;;) {
        uint32_t now = millis();

        if (s_btnQueue != NULL) {
            InputEvent ev;
            while (xQueueReceive(s_btnQueue, &ev, 0) == pdTRUE) {
                handleButton(ev, now);
            }
        }

        // Bảo dưỡng ghi NVS an toàn trên Core 1
        Settings::service(now, Audio.activeVoices() == 0);

        AppSnapshot app;
        App.getSnapshot(app);
        PowerStatus pwr = Power.status();
        uint32_t pwrVer = Power.version();
        uint8_t curVol = Settings::volume();
        RtcDateTime dt;
        Rtc.getNow(dt);
        bool usbOn = Usb.isMounted();
        NetOtaStatus ns;
        NetOta.getStatus(ns);

        // Kiểm tra hết hạn overlay âm lượng
        if (s_volOverlayActive && (uint32_t)(now - s_volOverlayMs) >= 1500UL) {
            s_volOverlayActive = false;
            needBody = true;
        }

        // Kiểm tra hết hạn nháy đỏ phím sai trên LCD (300 ms)
        bool wrongFlashNow = (app.lastWrongKey >= 0 && (uint32_t)(now - app.lastWrongMs) < 300UL);
        if (prevWrongFlash && !wrongFlashNow) {
            needBody = true;
        }
        prevWrongFlash = wrongFlashNow;

        uint32_t blinkStep = now / 500UL;
        bool blinkChanged = (pwr.lowBattery && blinkStep != lastBlinkStep);
        if (blinkChanged) {
            lastBlinkStep = blinkStep;
        }

        bool clockChanged = (dt.second != lastClockSec);
        bool badgeChanged = (usbOn != lastUsbMounted) || (ns.mqttConnected != lastMqttConn);

        bool needTop = firstFrame ||
                       (pwrVer != lastPwrVer) ||
                       (app.mode != lastMode) ||
                       (curVol != lastVol) ||
                       clockChanged ||
                       badgeChanged ||
                       blinkChanged;

        if (ns.otaUpdating != lastOtaUpdating || (ns.otaUpdating && ns.otaProgress != lastOtaPct)) {
            needBody = true;
        }
        if (s_screen == Screen::Config && !s_configEditing && clockChanged && dt.second == 0) {
            needBody = true;
        }

        if (firstFrame || (app.version != lastAppVer) || s_navDirty) {
            needBody = true;
            s_navDirty = false;
        }

        if (needTop) {
            drawTopBar(app, pwr, curVol, dt, usbOn, ns.mqttConnected, now);
            lastPwrVer = pwrVer;
            lastMode = app.mode;
            lastVol = curVol;
            lastClockSec = dt.second;
            lastUsbMounted = usbOn;
            lastMqttConn = ns.mqttConnected;
        }

        if (needBody && (firstFrame || (uint32_t)(now - lastBodyDrawMs) >= UI_FRAME_MIN_MS)) {
            if (ns.otaUpdating) {
                drawOtaScreen(ns);
            } else if (s_screen == Screen::Play) {
                drawPlayScreen(app, now);
            } else if (s_screen == Screen::Menu) {
                drawMenuScreen(app);
            } else {
                drawConfigScreen(dt);
            }
            lastBodyDrawMs = now;
            lastAppVer = app.version;
            lastOtaUpdating = ns.otaUpdating;
            lastOtaPct = ns.otaProgress;
            needBody = false;
            firstFrame = false;
        }

        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(UI_TASK_PERIOD_MS));
    }
}
