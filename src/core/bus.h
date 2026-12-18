#pragma once
#include "apu.h"
#include "memory.h"
#include "ppu.h"

// What the CPU sees: memory plus the chips that run alongside every M-cycle. Each CPU access ticks
// the PPU, APU and timer through tick(), so the CPU drives the system without knowing about GameBoy.
// The chips are held by value (not by reference) so reaching them costs no extra pointer load, and 
// tick() is inline so the per-M-cycle work costs no extra calls.

struct Bus
{
    Memory memory;
    PPU ppu;
    APU apu;

    // Advance PPU/APU/timers by the given number of CPU cycles
    void tick(int cycles)
    {
        int sys = memory.to_real_time(cycles);
        ppu.step(sys, memory);
        apu.step(sys, cycles, memory);
        memory.tick_timers(cycles); // DIV/TIMA: CPU clock, don't halve
    }

    // DMG OAM corruption bug, triggered by CPU accesses and IDU operations on $FE00-$FEFF
    void oam_bug(OamCorruption type)
    {
        if (memory.cgb_mode) return;
        ppu.corrupt_oam(memory, type);
    }
};