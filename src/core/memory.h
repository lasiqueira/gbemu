#pragma once
#include "constants.h"
#include "oam_corruption.h"
#include "cartridge.h"
#include <cstdint>
#include <vector>
#include <string>

struct APU; // Forward declaration
struct GameBoy; // Forward declaration

struct Memory {
    Cartridge cart; // ROM, external RAM and MBC
    
    // Internal Game Boy memory
    uint8_t vram[0x4000]  = {}; // $8000-$9FFF: Video RAM (DMG) and CGB VRAM
    uint8_t vram_bank = 0; // Current VRAM bank (CGB only)
    uint8_t wram[0x8000]  = {}; // $C000-$DFFF: Work RAM
    uint8_t wram_bank = 1; // Current WRAM bank (CGB only)
    uint8_t oam[0xA0]     = {}; // $FE00-$FE9F: Sprite Attribute Table
    uint8_t io[0x80]      = {}; // $FF00-$FF7F: I/O Registers
    uint8_t hram[0x7F]    = {}; // $FF80-$FFFE: High RAM
    uint8_t ie_register = 0;  // $FFFF: Interrupt Enable
    uint8_t bg_palette_ram[CRAM_SIZE] = {}; // CGB BG CRAM: 8 palettes x 4 colours x 2 bytes
    uint8_t obj_palette_ram[CRAM_SIZE] = {}; // CGB OBJ CRAM: 8 palettes x 4 colours x 2 bytes
    uint8_t bcps = 0;   // $FF68
    uint8_t ocps = 0;   // $FF6A
    
    APU* apu = nullptr; // Pointer to APU for audio register access
    GameBoy* gameboy = nullptr; // Pointer to Game Boy

    // Serial output buffer (used in headless mode)
    std::string serial_output;

    // Joypad state
    uint8_t joypad_state = 0xFF; // Current button states (0 = pressed, 1 = released)

    // Timer state
    uint16_t div_counter = 0;  // Internal 16-bit divider counter; DIV register = upper byte
    uint16_t tima_cycles = 0;  // Cycle accumulator for TIMA increments

    // Hardware model, set by GameBoy::set_cartridge_mode(); gates CGB-only registers
    bool cgb_mode = false;
    bool dmg_compat = false; // CGB hardware running a DMG cartridge

    // CGB speed state (KEY1, $FF4D)
    bool double_speed = false;
    bool key1_armed = false;

    // CGB VRAM DMA (HDMA1-5, $FF51-$FF55)
    uint16_t hdma_source = 0; // low 4 bits always 0
    uint16_t hdma_dest = 0;   // offset inside VRAM, 0x0000-0x1FF0
    uint8_t hdma_blocks_left = 0; // $10-byte blocks still to copy
    bool hdma_active = false; // an HBlank transfer is running
    bool gdma_requested = false; // set by the $FF55 write, consumed by GameBoy

    // Convert CPU T-cycles at the current speed into real-time cycles (PPU/APU/RTC clock)
    int to_real_time(int cpu_cycles) const { return double_speed ? cpu_cycles >> 1 : cpu_cycles; }

    // Advance timer counters by the given number of CPU cycles
    void tick_timers(int cycles);
    
    // Read byte from memory
    uint8_t read(uint16_t addr) const;
    
    // Write byte to memory
    void write(uint16_t addr, uint8_t value);
    
    // Read 16-bit word (little-endian)
    uint16_t read_word(uint16_t addr) const;
    
    // Write 16-bit word (little-endian)
    void write_word(uint16_t addr, uint16_t value);

    // Read a byte from VRAM (used for PPU access)
    uint8_t read_vram(uint16_t addr) const;

    // Read a byte from OAM (used for PPU access)
    uint8_t read_oam(uint16_t addr) const;

    // Read a byte from I/O registers without side effects. Not to use for joypad or audio registers, as they have side effects on read.
    uint8_t read_io_raw(uint16_t addr) const;

    // Write a byte to I/O registers without side effects. Not to use for joypad or audio registers, as they have side effects on write.
    void write_io_raw(uint16_t addr, uint8_t value);

    void tick_cycle(int cycles);

    void oam_bug(OamCorruption type);

    uint8_t read_vram_bank(uint16_t addr, uint8_t bank) const;

    uint32_t wram_offset(uint16_t addr) const;
};