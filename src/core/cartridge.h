#pragma once
#include "constants.h"
#include <cstdint>
#include <string>
#include <vector>

enum class MBCType 
    {
        None,
        MBC1,
        MBC2,
        MBC3,
        MBC5
    };

struct MBC 
{
    MBCType  type = MBCType::None;
    uint32_t rtc_cycles = 0;
    uint16_t rom_bank = 1;
    uint8_t  ram_bank = 0;
    bool     ram_enabled = false;
    bool     banking_mode = false;
    uint8_t  rtc[5]         = {};
    uint8_t  rtc_latched[5] = {};
    uint8_t  latch_reg      = 0xFF;
    
    void tick_rtc(int cycles);

    // Advance the RTC by the given number of real-world seconds (used on load to
    // account for time that passed while the emulator was closed).
    void advance_rtc(int64_t seconds);
};

// The game cartridge: ROM, external (often battery-backed) RAM and the MBC that maps them
// into $0000-$7FFF and $A000-$BFFF.
struct Cartridge
{
    MBC mbc;
    std::vector<uint8_t> rom;
    std::vector<uint8_t> ext_ram;

    uint8_t cgb_flag = 0;
    uint16_t num_rom_banks = 2;
    uint8_t num_ram_banks = 0;
    bool has_battery = false;
    bool has_rtc = false;

    // Byte offsets into rom of the banks currently mapped at $0000-$3FFF and $4000-$7FFF. Recomputed
    // whenever an MBC register is written, so ROM reads (every opcode fetch) need no bank arithmetic.
    uint32_t rom_bank0_offset = 0;
    uint32_t rom_bankx_offset = ROM_BANK_SIZE;

    // Parse the header and set up the MBC and RAM for this ROM
    void load(const std::vector<uint8_t>& rom_data);

    // $0000-$7FFF. Inline: it runs on every opcode fetch.
    uint8_t read_rom(uint16_t addr) const
    {
        if (addr < ADDR_ROM_BANK0_END)
        {
            return rom[rom_bank0_offset + addr];
        }
        
        return rom[rom_bankx_offset + (addr - ADDR_ROM_BANK0_END)];    
    }
    
    uint8_t read_ram(uint16_t addr) const;            // $A000-$BFFF
    void write_control(uint16_t addr, uint8_t value); // $0000-$7FFF: MBC registers
    void write_mbc_register(uint16_t addr, uint8_t value);
    void update_rom_offsets();
    void write_ram(uint16_t addr, uint8_t value);     // $A000-$BFFF

    // Save and load battery-backed RAM (and the RTC) next to the ROM as <rom>.sav
    void save_battery(const std::string& rom_path) const;
    void load_battery(const std::string& rom_path);
};
