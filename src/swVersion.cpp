#include "swVersion.h"

#ifndef SW_COMMIT_HASH
#error SW_COMMIT_HASH must be set by the PlatformIO pre-build script
#endif

#ifndef SW_COMMIT_HASH_BYTE_0
#error Commit hash bytes must be set by the PlatformIO pre-build script
#endif

namespace
{
constexpr char SOFTWARE_VERSION[] = "1.0.0+" SW_COMMIT_HASH;
constexpr uint8_t SOFTWARE_VERSION_BYTES[] = {
    1, 0, 0,
    SW_COMMIT_HASH_BYTE_0,
    SW_COMMIT_HASH_BYTE_1,
    SW_COMMIT_HASH_BYTE_2,
};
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
