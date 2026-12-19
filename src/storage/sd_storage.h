#pragma once

#include <stdint.h>

class SdStorage {
public:
    bool begin();
    bool available() const;
    uint64_t capacityBytes() const;
};

extern SdStorage SdCard;
