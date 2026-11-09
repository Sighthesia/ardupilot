/* Divider semantics: Infineon PDL cy_sysclk.h (divider register + 1).
 * Integration reference: https://github.com/ArduPilot/ardupilot
 */
#pragma once
#include <stdint.h>

namespace Infineon {
inline uint32_t uart_divider(uint32_t clock, uint32_t baud)
{
    if (baud == 0) {
        return 255;
    }
    const uint64_t denominator = uint64_t(baud) * 8;
    const uint64_t divisor = (clock + denominator / 2) / denominator;
    return divisor < 1 ? 0 : (divisor > 256 ? 255 : uint32_t(divisor - 1));
}
}
