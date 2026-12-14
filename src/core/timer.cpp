#include "timer.h"
#include "io_registers.h"

bool Timer::tick(int cycles)
{
    div_counter = (div_counter + cycles);

    // Update TIMA increment if timer is enabled (TAC bit 2)
    if (!(tac & 0x04))
    {
        return false;
    }
    
    // TIMA increment thresholds (CPU cycles per tick)
    static const uint16_t tima_thresholds[4] = {1024, 16, 64, 256};
    uint16_t threshold = tima_thresholds[tac & 0x03];

    bool overflow = false;
    tima_cycles += cycles;
    while (tima_cycles >= threshold)
    {
        tima_cycles -= threshold;
        if (++tima == 0)
        {
            tima = tma; // Reset TIMA to TMA
            overflow = true;
        }
    }

    return overflow;
}

uint8_t Timer::read(uint16_t addr) const
{
    switch (addr)
    {
        case IO_DIV:  return static_cast<uint8_t>(div_counter >> 8);
        case IO_TIMA: return tima;
        case IO_TMA:  return tma;
        default:      return tac;
    }
}

void Timer::write(uint16_t addr, uint8_t value)
{
    switch (addr)
    {
        case IO_DIV: div_counter = 0; break; // any write resets the internal counter
        case IO_TIMA: tima = value; break;
        case IO_TMA: tma = value; break;
        default: tac = value; break;
    }
}
