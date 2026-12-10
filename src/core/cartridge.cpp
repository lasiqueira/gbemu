#include "cartridge.h"
#include <cstdio>
#include <cstring>
#include <ctime>

void Cartridge::load(const std::vector<uint8_t>& rom_data)
{
    rom = rom_data;
    mbc = MBC{}; // Reset MBC state
    has_battery = false;
    has_rtc = false;

    cgb_flag = rom[ROM_HEADER_CGB_FLAG];
    uint8_t cart_type = rom[ROM_HEADER_CART_TYPE];
    uint8_t rom_size = rom[ROM_HEADER_ROM_SIZE];
    uint8_t ram_size = rom[ROM_HEADER_RAM_SIZE];

    // set MBC type and flags
    switch (cart_type)
    {
        case 0x00: mbc.type = MBCType::None; break;// ROM ONLY
        
        case 0x01: mbc.type = MBCType::MBC1; break;// MBC1
        case 0x02: mbc.type = MBCType::MBC1; break; // MBC1+RAM
        case 0x03: mbc.type = MBCType::MBC1; has_battery = true; break;// MBC1+RAM+BATT
        
        case 0x05: mbc.type = MBCType::MBC2; break;// MBC2
        case 0x06: mbc.type = MBCType::MBC2; has_battery = true; break;// MBC2+BATTERY
        
        case 0x0F: mbc.type = MBCType::MBC3; has_rtc = true; has_battery = true; break;// MBC3+RTC+BATT
        case 0x10: mbc.type = MBCType::MBC3; has_rtc = true; has_battery = true; break;// MBC3+RTC+RAM+BATT
        case 0x11: mbc.type = MBCType::MBC3; break;// MBC3
        case 0x12: mbc.type = MBCType::MBC3; break;// MBC3+RAM
        case 0x13: mbc.type = MBCType::MBC3; has_battery = true; break;// MBC3+RAM+BATT

        case 0x19: mbc.type = MBCType::MBC5; break;// MBC5
        case 0x1A: mbc.type = MBCType::MBC5; break;// MBC5+RAM
        case 0x1B: mbc.type = MBCType::MBC5; has_battery = true; break;// MBC5+RAM+BATT
        case 0x1C: mbc.type = MBCType::MBC5; break;// MBC5+RUMBLE
        case 0x1D: mbc.type = MBCType::MBC5; break;// MBC5+RUMBLE+RAM
        case 0x1E: mbc.type = MBCType::MBC5; has_battery = true; break;// MBC5+RUMBLE+RAM+BATT  
        //TODO rest of MBCs
    }

    // set ROM size
    num_rom_banks = 2 << rom_size; // 0=32KB(2 banks), 1=64KB(4 banks), 2=128KB(8 banks), etc.

    // set RAM size
    switch (ram_size)
    {
        case 0x00: num_ram_banks = 0; break; // No RAM
        case 0x01: num_ram_banks = 0; break; // unused
        case 0x02: num_ram_banks = 1; break; // 8KB RAM
        case 0x03: num_ram_banks = 4; break; // 32KB RAM (4 banks of 8KB each)
        case 0x04: num_ram_banks = 16; break; // 128KB RAM (16 banks of 8KB each)
        case 0x05: num_ram_banks = 8; break; // 64KB RAM (8 banks of 8KB each)
    }
    
    if (mbc.type == MBCType::MBC2)
    {
        ext_ram.resize(MBC2_RAM_SIZE, 0);
    }
    else
    {
        ext_ram.resize(num_ram_banks * RAM_BANK_SIZE, 0);
    }
    update_rom_offsets();
}

// $A000-$BFFF
uint8_t Cartridge::read_ram(uint16_t addr) const
{
    if (!mbc.ram_enabled) return 0xFF;
    
    if (mbc.type == MBCType::MBC2)
    {
        return ext_ram[addr & MBC2_RAM_MASK] | 0xF0; // upper 4 bits undefined, return as 1s
    }

    if (mbc.type == MBCType::MBC3 && mbc.ram_bank >= 0x08)
    {
        if (has_rtc)
        {
            return mbc.rtc_latched[mbc.ram_bank - 0x08];
        }

        return 0xFF;
    }

    if (!ext_ram.empty())
    {
        uint8_t bank = (mbc.type == MBCType::MBC1 && !mbc.banking_mode) ? 0 : mbc.ram_bank;
        uint32_t offset = bank * RAM_BANK_SIZE + (addr - ADDR_EXT_RAM_START);
        return ext_ram[offset % ext_ram.size()];
    }

    return 0xFF;
}

// $0000-$7FFF: MBC control registers
void Cartridge::write_control(uint16_t addr, uint8_t value)
{
    write_mbc_register(addr, value);
    update_rom_offsets();
}

void Cartridge::update_rom_offsets()
{
    uint32_t bank0 = 0;
    uint32_t bankx;
    if (mbc.type == MBCType::MBC1)
    {
        // MBC1 mode 1 also banks $0000-$3FFF with the upper bank bits
        if (mbc.banking_mode)
        {
            bank0 = (mbc.ram_bank << 5) % num_rom_banks;
        }
        bankx = ((mbc.ram_bank << 5) | mbc.rom_bank) % num_rom_banks;
    }
    else
    {
        bankx = mbc.rom_bank % num_rom_banks;
    }
    rom_bank0_offset = bank0 * ROM_BANK_SIZE;
    rom_bankx_offset = bankx * ROM_BANK_SIZE;
}

void Cartridge::write_mbc_register(uint16_t addr, uint8_t value)
{
    // RAM ENABLE: $0000-$1FFF (MBC1/MBC3), $0000-$3FFF (MBC2)
    if (addr < MBC_RAM_ENABLE_END)
    {
        if (mbc.type == MBCType::MBC2 && (addr & 0x100)) return; // bit 8 set = not RAM enable
        mbc.ram_enabled = (value & 0x0F) == MBC_RAM_ENABLE; // 0x0A enables RAM, any other value disables it
        return;
    }
    
    // ROM BANK NUMBER: $2000-$3FFF (MBC1/MBC3), $0000-$3FFF (MBC2)
    if (addr < ADDR_ROM_BANK0_END)
    {
        switch (mbc.type)
        {
            case MBCType::MBC1:
                mbc.rom_bank = value & 0x1F; 
                if (mbc.rom_bank == 0) mbc.rom_bank = 1;
                break;
            case MBCType::MBC2:
                if (addr & 0x100)
                {  // only when bit 8 of address is set
                    mbc.rom_bank = value & 0x0F; 
                    if (mbc.rom_bank == 0) mbc.rom_bank = 1; 
                }
                break;
            case MBCType::MBC3:
                mbc.rom_bank = value & 0x7F;
                if (mbc.rom_bank == 0) mbc.rom_bank = 1;
                break;
            case MBCType::MBC5:
                if (addr < MBC5_ROM_HIGH_ADDR)
                {
                    mbc.rom_bank = (mbc.rom_bank & 0x100) | value; // low 8 bits
                }
                else
                {
                    mbc.rom_bank = (mbc.rom_bank & 0xFF) | ((value & 0x01) << 8); // bit 9
                }
                break;
            default:
                break;    
        }
        return;
    }

    // RAM BANK NUMBER: $4000-$5FFF (MBC1), $4000-$5FFF (MBC3), not used in MBC2
    if (addr < MBC_RAM_BANK_END)
    {
        switch (mbc.type)
        {
            case MBCType::MBC1: mbc.ram_bank = value & 0x03; break;
            case MBCType::MBC3: mbc.ram_bank = value; break;
            case MBCType::MBC5: mbc.ram_bank = value & 0x0F; break;
            default: break;
        }
        return;
    }

    // Banking Mode (MBC1) / Latch Clock (MBC3): $6000-$7FFF
    switch (mbc.type)
    {
        case MBCType::MBC1:
            mbc.banking_mode = value & 0x01;
            break;
        case MBCType::MBC3:
            if (mbc.latch_reg == 0x00 && value == 0x01)
            {
                std::memcpy(mbc.rtc_latched, mbc.rtc, 5);
            }
            mbc.latch_reg = value;
            break;
        default:
            break;
    }
}

// $A000-$BFFF
void Cartridge::write_ram(uint16_t addr, uint8_t value)
{
    if (!mbc.ram_enabled) return;
    if (mbc.type == MBCType::MBC2)
    {
        ext_ram[addr & MBC2_RAM_MASK] = value & 0x0F;
    }
    else if (mbc.type == MBCType::MBC3 && mbc.ram_bank >= 0x08 && has_rtc)
    {
        mbc.rtc[mbc.ram_bank - 0x08] = value;
    }
    else if (!ext_ram.empty())
    {
        uint8_t bank = (mbc.type == MBCType::MBC1 && !mbc.banking_mode) ? 0 : mbc.ram_bank;
        uint32_t offset = bank * RAM_BANK_SIZE + (addr - ADDR_EXT_RAM_START);
        ext_ram[offset % ext_ram.size()] = value; 
    }
}

void MBC::advance_rtc(int64_t seconds)
{
    if (rtc[4] & 0x40) return; // RTC halted, don't advance

    int64_t s = rtc[0] + seconds;
    rtc[0] = s % 60;
    int64_t m = rtc[1] + s / 60;
    rtc[1] = m % 60;
    int64_t h = rtc[2] + m / 60;
    rtc[2] = h % 24;
    uint16_t day = rtc[3] | ((rtc[4] & 0x01) << 8);
    day += static_cast<uint16_t>(h / 24);
    if (day >= 512)
    {
        day %= 512;
        rtc[4] |= 0x80; // Set day carry flag
    }
    rtc[3] = day & 0xFF;
    rtc[4] = (rtc[4] & 0xFE) | ((day >> 8) & 0x01);
}

void MBC::tick_rtc(int cycles)
{
    if (type == MBCType::MBC3)
    {
        if (rtc[4] & 0x40)
        { // RTC halted
            return;
        }
        rtc_cycles += cycles;
        if (rtc_cycles >= CPU_FREQUENCY)
        {
            rtc_cycles -= CPU_FREQUENCY;
            //Increment rtc seconds
            if (++rtc[0] == 60)
            {
                rtc[0] = 0;
                if (++rtc[1] == 60)
                {
                    rtc[1] = 0;
                    if (++rtc[2] == 24)
                    {
                        rtc[2] = 0;
                        uint16_t day = rtc[3] | ((rtc[4] & 0x01) << 8);
                        day++;
                        if (day >= 512)
                        {
                            day = 0;
                            rtc[4] |= 0x80; // Set day carry flag
                        }
                        rtc[3] = day & 0xFF;
                        rtc[4] = (rtc[4] & 0xFE) | ((day >> 8) & 0x01); 
                    }
                }
            }
        }
    }
}

void Cartridge::save_battery(const std::string& rom_path) const
{
    if (!has_battery || ext_ram.empty()) return;
    std::string save_path = rom_path.find_last_of('.') != std::string::npos ? rom_path.substr(0, rom_path.find_last_of('.')) + ".sav" : rom_path + ".sav";
    FILE* file = fopen(save_path.c_str(), "wb");
    if (file)
    {
        fwrite(ext_ram.data(), 1, ext_ram.size(), file);
        if (has_rtc)
        {
            fwrite(mbc.rtc, 1, 5, file);
            int64_t now = static_cast<int64_t>(time(nullptr));
            fwrite(&now, sizeof(now), 1, file);
        }
        fclose(file);
    }
}

void Cartridge::load_battery(const std::string& rom_path)
{
    if (!has_battery) return;
    std::string save_path = rom_path.find_last_of('.') != std::string::npos ? rom_path.substr(0, rom_path.find_last_of('.')) + ".sav" : rom_path + ".sav";
    FILE* file = fopen(save_path.c_str(), "rb");
    if (file)
    {
        fseek(file, 0, SEEK_END);
        long file_size = ftell(file);
        fseek(file, 0, SEEK_SET);
        fread(ext_ram.data(), 1, ext_ram.size(), file);
        if (has_rtc && file_size >= (long)(ext_ram.size() + 5))
        {
            fread(mbc.rtc, 1, 5, file);
            if (file_size >= (long)(ext_ram.size() + 5 + sizeof(int64_t)))
            {
                int64_t saved_time = 0;
                fread(&saved_time, sizeof(saved_time), 1, file);
                int64_t elapsed = static_cast<int64_t>(time(nullptr)) - saved_time;
                if (elapsed > 0)
                {
                    mbc.advance_rtc(elapsed);
                }
            }
        }

        fclose(file);
    }
}
