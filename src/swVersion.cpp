#include "swVersion.h"

namespace
{
constexpr char SOFTWARE_VERSION[] = "1.0.0";
constexpr uint8_t SOFTWARE_VERSION_BYTES[] = {1, 0, 0};
}

const char *SwVersion::get()
{
    return SOFTWARE_VERSION;
}

const uint8_t *SwVersion::getBytes()
{
    return SOFTWARE_VERSION_BYTES;
}

uint8_t SwVersion::getByteCount()
{
    return sizeof(SOFTWARE_VERSION_BYTES);
}
