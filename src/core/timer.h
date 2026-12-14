#pragma once
#include <cstdint>

// DIV/TIMA/TMA/TAC ($FF04-$FF07). Clocked by the CPU, so it runs twice as fast in CGB double speed.
struct Timer
{
    uint16_t div_counter = 0; // Internal 16-bit divider counter; DIV register = upper byte
    uint16_t tima_cycles = 0; // Cycle accumulator for TIMA increments
    uint8_t tima = 0;         // $FF05
    uint8_t tma = 0;          // $FF06
    uint8_t tac = 0;          // $FF07

    // Advance by the given number of CPU cycles. Returns true if TIMA overflowed (timer interrupt).
    bool tick(int cycles);
    uint8_t read(uint16_t addr) const;
    void write(uint16_t addr, uint8_t value);
};
