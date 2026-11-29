#pragma once

#include <stdint.h>

class SwVersion
{
public:
    static const char *get();
    static const uint8_t *getBytes();
    static uint8_t getByteCount();
};
