#include "app/app_controller.h"
#include "audio/audio_engine.h"
#include "core/config.h"
#include "drivers/led_controller.h"
#include "drivers/power_manager.h"
#include "core/settings.h"
#include "core/songs.h"
#include "usb/usb_manager.h"

#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <freertos/queue.h>

AppController App;

namespace {

static QueueHandle_t s_cmdQueue = NULL;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static AppSnapshot s_workSnap;
static AppSnapshot s_sharedSnap;

static uint64_t s_phyHeldMask = 0;
static uint64_t s_midiHeldMask = 0;
static uint64_t s_practiceSoundingMask = 0;
static uint16_t s_practiceCursor = 0;

static int8_t s_demoActiveNote = -1;
static uint16_t s_demoCursor = 0;
static uint32_t s_demoNextNoteMs = 0;
static uint32_t s_demoNoteOffMs = 0;

static uint16_t countPlayableNotes(uint8_t songIdx) {
    if (songIdx >= SONG_COUNT) {
        return 0;
    }
    const Song& s = SONGS[songIdx];
    uint16_t cnt = 0;
    for (uint16_t i = 0; i < s.count; ++i) {
        if (s.notes[i].key < NUM_PIANO_KEYS) {
            cnt++;
        }
    }
    return cnt;
}

static uint16_t findNextPlayable(uint8_t songIdx, uint16_t startIdx) {
    if (songIdx >= SONG_COUNT) {
        return 0;
    }
    const Song& s = SONGS[songIdx];
    uint16_t idx = startIdx;
    while (idx < s.count && s.notes[idx].key >= NUM_PIANO_KEYS) {
        idx++;
    }
    return idx;
}

static void updatePracticePreview() {
    s_workSnap.nextCount = 0;
    for (uint8_t i = 0; i < 4; ++i) {
        s_workSnap.nextKeys[i] = -1;
    }

    if (s_workSnap.song >= SONG_COUNT) {
        s_workSnap.currentKey = -1;
        return;
    }

    const Song& s = SONGS[s_workSnap.song];
    if (s_practiceCursor >= s.count || s_workSnap.finished) {
        s_workSnap.currentKey = -1;
        return;
    }

    s_workSnap.currentKey = (int8_t)s.notes[s_practiceCursor].key;
    uint16_t idx = findNextPlayable(s_workSnap.song, (uint16_t)(s_practiceCursor + 1));
    while (idx < s.count && s_workSnap.nextCount < 4) {
        s_workSnap.nextKeys[s_workSnap.nextCount++] = (int8_t)s.notes[idx].key;
        idx = findNextPlayable(s_workSnap.song, (uint16_t)(idx + 1));
    }
}

static void updateDemoPreview(uint16_t fromCursor) {
    s_workSnap.nextCount = 0;
    for (uint8_t i = 0; i < 4; ++i) {
        s_workSnap.nextKeys[i] = -1;
    }

    if (s_workSnap.song >= SONG_COUNT) {
        return;
    }

    const Song& s = SONGS[s_workSnap.song];
    uint16_t idx = findNextPlayable(s_workSnap.song, fromCursor);
    while (idx < s.count && s_workSnap.nextCount < 4) {
        s_workSnap.nextKeys[s_workSnap.nextCount++] = (int8_t)s.notes[idx].key;
        idx = findNextPlayable(s_workSnap.song, (uint16_t)(idx + 1));
    }
}

static void publishSnapshot() {
    s_workSnap.version++;
    portENTER_CRITICAL(&s_mux);
    s_sharedSnap = s_workSnap;
    portEXIT_CRITICAL(&s_mux);
}

// autoStartDemo=false: DEMO dung o trang thai "SAN SANG", chi phat khi nguoi dung nhan SEL
static void resetModeState(uint32_t nowMs, bool autoStartDemo = false) {
    Audio.allNotesOff();
    Usb.sendAllNotesOff();
    Leds.clearAll();

    s_midiHeldMask = 0;
    s_workSnap.heldMask = s_phyHeldMask;
    s_practiceSoundingMask = 0;
    s_demoActiveNote = -1;
    s_demoCursor = 0;

    s_workSnap.pos = 0;
    s_workSnap.total = 0;
    s_workSnap.currentKey = -1;
    for (uint8_t i = 0; i < 4; ++i) {
        s_workSnap.nextKeys[i] = -1;
    }
    s_workSnap.nextCount = 0;
    s_workSnap.correct = 0;
    s_workSnap.wrong = 0;
    s_workSnap.finished = false;
    s_workSnap.paused = false;
    s_workSnap.started = false;
    s_workSnap.lastWrongKey = -1;
    s_workSnap.lastWrongMs = 0;

    if (s_workSnap.mode == PlayMode::Practice) {
        s_workSnap.total = countPlayableNotes(s_workSnap.song);
        s_practiceCursor = findNextPlayable(s_workSnap.song, 0);
        if (s_practiceCursor >= SONGS[s_workSnap.song].count) {
            s_workSnap.finished = true;
            Leds.setTarget(-1, 0);
        } else {
            updatePracticePreview();
            Leds.setTarget(s_workSnap.currentKey, COLOR_TARGET);
        }
    } else if (s_workSnap.mode == PlayMode::Demo) {
        s_workSnap.total = (s_workSnap.song < SONG_COUNT) ? SONGS[s_workSnap.song].count : 0;
        s_demoNextNoteMs = nowMs + 600UL;
        s_workSnap.paused = !autoStartDemo; // Khong tu chay khi khoi dong / doi che do / doi bai
        updateDemoPreview(0);
    }

    publishSnapshot();
}

static void handleCommand(const AppCmd& cmd, uint32_t nowMs) {
    switch (cmd.type) {
    case AppCmdType::SetMode: {
        uint8_t m = clampv<uint8_t>(cmd.arg, 0, 2);
        s_workSnap.mode = (PlayMode)m;
        resetModeState(nowMs);
        break;
    }
    case AppCmdType::SelectSong: {
        uint8_t sg = (SONG_COUNT > 0) ? clampv<uint8_t>(cmd.arg, 0, (uint8_t)(SONG_COUNT - 1)) : 0;
        s_workSnap.song = sg;
        resetModeState(nowMs);
        break;
    }
    case AppCmdType::Restart: {
        resetModeState(nowMs);
        break;
    }
    case AppCmdType::TogglePause: {
        if (s_workSnap.mode == PlayMode::Demo) {
            if (s_workSnap.finished) {
                resetModeState(nowMs, true); // Phat lai theo yeu cau nguoi dung
            } else if (!s_workSnap.paused) {
                s_workSnap.paused = true;
                if (s_demoActiveNote >= 0) {
                    Audio.noteOff((uint8_t)s_demoActiveNote);
                    Usb.sendNoteOff((uint8_t)(MIDI_NOTE_BASE + s_demoActiveNote));
                    Leds.keyReleased((uint8_t)s_demoActiveNote, 200);
                    s_demoActiveNote = -1;
                }
                publishSnapshot();
            } else {
                s_workSnap.paused = false;
                if (s_workSnap.started && s_demoCursor > 0) {
                    s_demoCursor--;
                    s_workSnap.pos = s_demoCursor;
                }
                s_demoNextNoteMs = s_workSnap.started ? nowMs : (nowMs + 300UL);
                publishSnapshot();
            }
        }
        break;
    }
    case AppCmdType::Panic: {
        Audio.allNotesOff();
        Usb.sendAllNotesOff();
        s_midiHeldMask = 0;
        s_workSnap.heldMask = s_phyHeldMask;
        s_practiceSoundingMask = 0;
        s_demoActiveNote = -1;
        Leds.clearAll();
        if (s_workSnap.mode == PlayMode::Practice && !s_workSnap.finished) {
            Leds.setTarget(s_workSnap.currentKey, COLOR_TARGET);
        }
        publishSnapshot();
        break;
    }
    case AppCmdType::MidiNoteOn: {
        if (cmd.arg < NUM_PIANO_KEYS) {
            uint8_t vel = (cmd.vel > 0) ? cmd.vel : KEY_VELOCITY;
            Audio.noteOn(cmd.arg, vel);
            Leds.keyHeld(cmd.arg, COLOR_FREE);
            s_midiHeldMask |= (1ULL << cmd.arg);
            s_workSnap.heldMask = s_phyHeldMask | s_midiHeldMask;
            publishSnapshot();
        }
        break;
    }
    case AppCmdType::MidiNoteOff: {
        if (cmd.arg < NUM_PIANO_KEYS) {
            Audio.noteOff(cmd.arg);
            Leds.keyReleased(cmd.arg, 350);
            s_midiHeldMask &= ~(1ULL << cmd.arg);
            s_workSnap.heldMask = s_phyHeldMask | s_midiHeldMask;
            publishSnapshot();
        }
        break;
    }
    }
}

static void tickDemo(uint32_t nowMs) {
    if (s_workSnap.mode != PlayMode::Demo || s_workSnap.paused || s_workSnap.finished) {
        return;
    }
    if (s_workSnap.song >= SONG_COUNT) {
        return;
    }

    const Song& song = SONGS[s_workSnap.song];
    bool dirty = false;

    // Tắt nốt đang kêu khi hết 85% trường độ
    if (s_demoActiveNote >= 0 && (int32_t)(nowMs - s_demoNoteOffMs) >= 0) {
        Audio.noteOff((uint8_t)s_demoActiveNote);
        Usb.sendNoteOff((uint8_t)(MIDI_NOTE_BASE + s_demoActiveNote));
        Leds.keyReleased((uint8_t)s_demoActiveNote, 200);
        s_demoActiveNote = -1;
    }

    if ((int32_t)(nowMs - s_demoNextNoteMs) >= 0) {
        if (s_demoCursor >= song.count) {
            if (s_demoActiveNote >= 0) {
                Audio.noteOff((uint8_t)s_demoActiveNote);
                Usb.sendNoteOff((uint8_t)(MIDI_NOTE_BASE + s_demoActiveNote));
                Leds.keyReleased((uint8_t)s_demoActiveNote, 200);
                s_demoActiveNote = -1;
            }
            s_workSnap.finished = true;
            s_workSnap.currentKey = -1;
            s_workSnap.pos = s_workSnap.total;
            s_workSnap.nextCount = 0;
            dirty = true;
        } else {
            s_workSnap.started = true;
            const SongNote& sn = song.notes[s_demoCursor];

            if (s_demoActiveNote >= 0) {
                Audio.noteOff((uint8_t)s_demoActiveNote);
                Usb.sendNoteOff((uint8_t)(MIDI_NOTE_BASE + s_demoActiveNote));
                Leds.keyReleased((uint8_t)s_demoActiveNote, 200);
                s_demoActiveNote = -1;
            }

            uint16_t bpm = Settings::tempo();
            uint32_t durMs = ((uint32_t)sn.len * 60000UL) / ((uint32_t)bpm * 4UL);
            if (durMs < 40UL) {
                durMs = 40UL;
            }

            if (sn.key < NUM_PIANO_KEYS) {
                Audio.noteOn(sn.key, DEMO_VELOCITY);
                Usb.sendNoteOn((uint8_t)(MIDI_NOTE_BASE + sn.key), DEMO_VELOCITY);
                Leds.keyHeld(sn.key, COLOR_DEMO);
                s_demoActiveNote = (int8_t)sn.key;
                s_workSnap.currentKey = (int8_t)sn.key;

                uint32_t gateMs = (durMs * 85UL) / 100UL;
                if (gateMs < 20UL && durMs > 20UL) {
                    gateMs = durMs - 10UL;
                }
                s_demoNoteOffMs = s_demoNextNoteMs + gateMs;
            } else {
                s_workSnap.currentKey = -1;
            }

            Power.notifyActivity();

            s_demoCursor++;
            s_workSnap.pos = s_demoCursor;
            updateDemoPreview(s_demoCursor);
            s_demoNextNoteMs += durMs;

            // Tránh dồn nhịp nếu CPU bị trễ quá 1 nốt
            if ((int32_t)(nowMs - s_demoNextNoteMs) > (int32_t)durMs) {
                s_demoNextNoteMs = nowMs + durMs;
            }
            dirty = true;
        }
    }

    if (dirty) {
        publishSnapshot();
    }
}

} // namespace

void AppController::begin(PlayMode m, uint8_t song) {
    s_cmdQueue = xQueueCreate(32, sizeof(AppCmd));
    if (s_cmdQueue == NULL) Serial.println("[App] Failed to create command queue");
    s_phyHeldMask = 0;
    s_midiHeldMask = 0;

    memset(&s_workSnap, 0, sizeof(s_workSnap));
    s_workSnap.mode = (PlayMode)clampv<uint8_t>((uint8_t)m, 0, 2);
    s_workSnap.song = (SONG_COUNT > 0) ? clampv<uint8_t>(song, 0, (uint8_t)(SONG_COUNT - 1)) : 0;
    s_workSnap.currentKey = -1;
    s_workSnap.lastWrongKey = -1;

    resetModeState(millis());
}

bool AppController::postCommand(const AppCmd& cmd) {
    if (s_cmdQueue == NULL) {
        return false;
    }
    return (xQueueSend(s_cmdQueue, &cmd, 0) == pdTRUE);
}

void AppController::onInput(const InputEvent& ev) {
    if (ev.id >= NUM_PIANO_KEYS) {
        return;
    }

    uint8_t k = ev.id;
    bool down = (ev.type == InputType::KeyDown);
    bool up = (ev.type == InputType::KeyUp);
    if (!down && !up) {
        return;
    }

    if (down) {
        s_phyHeldMask |= (1ULL << k);
    } else {
        s_phyHeldMask &= ~(1ULL << k);
    }
    s_workSnap.heldMask = s_phyHeldMask | s_midiHeldMask;

    switch (s_workSnap.mode) {
    case PlayMode::FreePlay:
    case PlayMode::Demo: {
        if (down) {
            Audio.noteOn(k, KEY_VELOCITY);
            Usb.sendNoteOn((uint8_t)(MIDI_NOTE_BASE + k), KEY_VELOCITY);
            Leds.keyHeld(k, COLOR_FREE);
        } else {
            Audio.noteOff(k);
            Usb.sendNoteOff((uint8_t)(MIDI_NOTE_BASE + k));
            Leds.keyReleased(k, 450);
        }
        break;
    }
    case PlayMode::Practice: {
        if (s_workSnap.finished) {
            if (down) {
                Audio.noteOn(k, KEY_VELOCITY);
                Usb.sendNoteOn((uint8_t)(MIDI_NOTE_BASE + k), KEY_VELOCITY);
                s_practiceSoundingMask |= (1ULL << k);
                Leds.keyHeld(k, COLOR_FREE);
            } else if (s_practiceSoundingMask & (1ULL << k)) {
                s_practiceSoundingMask &= ~(1ULL << k);
                Audio.noteOff(k);
                Usb.sendNoteOff((uint8_t)(MIDI_NOTE_BASE + k));
                Leds.keyReleased(k, 450);
            }
        } else if (down) {
            if ((int8_t)k == s_workSnap.currentKey) {
                Audio.noteOn(k, KEY_VELOCITY);
                Usb.sendNoteOn((uint8_t)(MIDI_NOTE_BASE + k), KEY_VELOCITY);
                s_practiceSoundingMask |= (1ULL << k);
                Leds.keyHeld(k, COLOR_CORRECT);
                s_workSnap.correct++;
                s_workSnap.pos++;

                s_practiceCursor = findNextPlayable(s_workSnap.song, (uint16_t)(s_practiceCursor + 1));
                if (s_practiceCursor >= SONGS[s_workSnap.song].count) {
                    s_workSnap.finished = true;
                    s_workSnap.currentKey = -1;
                    s_workSnap.nextCount = 0;
                    Leds.setTarget(-1, 0);
                } else {
                    updatePracticePreview();
                    Leds.setTarget(s_workSnap.currentKey, COLOR_TARGET);
                }
            } else {
                s_workSnap.wrong++;
                s_workSnap.lastWrongKey = (int8_t)k;
                s_workSnap.lastWrongMs = ev.timeMs;
                Leds.flash(k, COLOR_WRONG, 2, 150);
            }
        } else {
            if (s_practiceSoundingMask & (1ULL << k)) {
                s_practiceSoundingMask &= ~(1ULL << k);
                Audio.noteOff(k);
                Usb.sendNoteOff((uint8_t)(MIDI_NOTE_BASE + k));
                Leds.keyReleased(k, 250);
            }
        }
        break;
    }
    }

    publishSnapshot();
}

void AppController::tick(uint32_t nowMs) {
    if (s_cmdQueue != NULL) {
        AppCmd cmd;
        while (xQueueReceive(s_cmdQueue, &cmd, 0) == pdTRUE) {
            handleCommand(cmd, nowMs);
        }
    }

    tickDemo(nowMs);
}

void AppController::getSnapshot(AppSnapshot& out) const {
    portENTER_CRITICAL(&s_mux);
    out = s_sharedSnap;
    portEXIT_CRITICAL(&s_mux);
}
