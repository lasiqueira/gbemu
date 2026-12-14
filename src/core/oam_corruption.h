#pragma once
#include "constants.h"
#include <cstdint>

// The kind of CPU access that triggered the DMG OAM corruption bug
enum class OamCorruption : uint8_t
{
    Read,
    Write,
    ReadIncDec
};

// True for $FE00-$FEFF (OAM and the unusable area behind it), where an access or an IDU operation
// on the register can trigger the DMG OAM corruption bug. Inline: it runs on every CPU bus access.
inline bool is_oam_bug_range(uint16_t addr)
{
    return (addr & 0xFF00) == OAM_BASE;
}
