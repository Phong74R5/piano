#pragma once

#include <stddef.h>
#include <stdint.h>

class Stream;

class UsbManager {
public:
    void begin(); // Khởi tạo Composite TinyUSB (USB-MIDI + USB-CDC) & tạo UsbTask trên Core 1

    // Gửi sự kiện MIDI ra máy tính/điện thoại (không chặn, gọi an toàn từ InputTask)
    void sendNoteOn(uint8_t midiNote, uint8_t velocity);
    void sendNoteOff(uint8_t midiNote);
    void sendAllNotesOff();

    bool isMounted() const; // True khi cổng USB Type-C đã kết nối & nhận dạng với PC/Host

private:
    static void taskEntry(void* arg);
    void taskLoop();
    void processInboundMidi();
    void processCliStream(Stream& io, char* buf, size_t& len, size_t cap);
    void executeCliCommand(Stream& io, char* line);
};

extern UsbManager Usb;
