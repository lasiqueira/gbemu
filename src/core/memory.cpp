#include "memory.h"
#include "constants.h"
#include "apu.h" 
#include "gameboy.h"
#include <cstdio>

// Registers that only exist for CGB cartridges (Pan Docs: "CGB Mode only")
static bool is_cgb_cart_only_register(uint16_t addr)
{
    return addr == IO_KEY1 || addr == IO_VBK || (addr >= IO_HDMA1 && addr <= IO_HDMA5)
        || addr == IO_RP || addr == IO_SVBK;
}

uint8_t Memory::read(uint16_t addr) const
{
    // Cartridge ROM: $0000-$7FFF
    if (addr < ADDR_VRAM_START)
    {
        return cart.read_rom(addr);
    }
    
    // VRAM: $8000-$9FFF
    if (addr < ADDR_EXT_RAM_START)
    {
        return read_vram_bank(addr, vram_bank);

    }
    
    // External RAM: $A000-$BFFF
    if (addr < ADDR_WRAM_START)
    {
        return cart.read_ram(addr);
    }
    
    // Work RAM: $C000-$DFFF
    if (addr < ADDR_ECHO_RAM_START)
    {
        return wram[wram_offset(addr)];
    }
    
    // Echo RAM: $E000-$FDFF (mirror of $C000-$DDFF)
    if (addr < OAM_BASE)
    {
        return wram[wram_offset(addr)];
    }
    
    // OAM: $FE00-$FE9F
    if (addr < ADDR_OAM_END)
    {
        return read_oam(addr);
    }
    
    // Prohibited area: $FEA0-$FEFF
    if (addr < ADDR_IO_START)
    {
        return 0xFF;
    }
    
    // I/O Registers: $FF00-$FF7F
    if (addr < ADDR_HRAM_START)
    {
        if (dmg_compat && is_cgb_cart_only_register(addr)) return 0xFF;
        // Joypad register (0xFF00)
        if (addr == IO_JOYPAD)
        {
            uint8_t joyp = io[0];
            uint8_t result = 0xC0; // Bits 6-7 always set
            
            // Bit 4: Select direction keys (0 = selected)
            // Bit 5: Select button keys (0 = selected)
            if (!(joyp & 0x10))
            { // Direction keys selected
                result |= 0x10;
                result |= (joypad_state >> 4) & 0x0F; // Bits 0-3: Right, Left, Up, Down
            }
            else if (!(joyp & 0x20))
            { // Button keys selected
                result |= 0x20;
                result |= joypad_state & 0x0F; // Bits 0-3: A, B, Select, Start
            }
            else
            {
                result |= 0x30; // Both unselected
                result |= 0x0F; // All buttons released
            }
            
            return result;
        }

        // Audio registers: $FF10-$FF26
        if (addr >= IO_NR10 && addr <= IO_WAVE_RAM_START - 1)
        {
            if (apu) return apu->on_register_read(addr);
            return io[addr - ADDR_IO_START];
        }
        
        // Wave RAM: 0xFF30 - 0xFF3F
        if (addr >= IO_WAVE_RAM_START && addr <= IO_WAVE_RAM_END)
        {
            if (apu) return apu->on_wave_ram_read(addr - IO_WAVE_RAM_START);
            return io[addr - ADDR_IO_START];
        }

        if (addr == IO_IF)
        {
            return io[addr - ADDR_IO_START] | IF_UNUSED_BITS;
        }

        if (addr == IO_VBK && cgb_mode) 
        {
            return vram_bank | VBK_UNUSED_BITS;
        }

        if (addr == IO_SVBK && cgb_mode)
        {
            return wram_bank | SVBK_UNUSED_BITS;
        }

        if (addr == IO_BGPI && cgb_mode)
        {
            return bcps | CRAM_INDEX_UNUSED;
        }

        if (addr == IO_OBPI && cgb_mode)
        {
            return ocps | CRAM_INDEX_UNUSED;
        }

        if (addr == IO_BGPD && cgb_mode)
        {
            return bg_palette_ram[bcps & CRAM_INDEX_MASK];
        }

        if (addr == IO_OBPD && cgb_mode)
        {
            return obj_palette_ram[ocps & CRAM_INDEX_MASK];
        }

        if (addr == IO_KEY1 && cgb_mode)
        {
            return (double_speed ? KEY1_DOUBLE_SPEED : 0) | (key1_armed ? KEY1_ARMED : 0) | KEY1_UNUSED_BITS;
        }

        if (addr >= IO_HDMA1 && addr <= IO_HDMA4 && cgb_mode)
        {
            return 0xFF; // write only
        }

        if (addr == IO_HDMA5 && cgb_mode)
        {
            return (hdma_active ? 0 : HDMA5_INACTIVE_BIT) | ((hdma_blocks_left - 1) & HDMA_LENGTH_MASK);
        }

        return io[addr - ADDR_IO_START];
    }
    
    // High RAM: $FF80-$FFFE
    if (addr < IO_IE)
    {
        return hram[addr - ADDR_HRAM_START];
    }
    
    // Interrupt Enable: $FFFF
    return ie_register;
}

void Memory::write(uint16_t addr, uint8_t value)
{
    
    // Cartridge MBC registers: $0000-$7FFF
    if (addr < ADDR_VRAM_START)
    {
        cart.write_control(addr, value);
        return;
    }

    // VRAM: $8000-$9FFF
    if (addr < ADDR_EXT_RAM_START)
    {
        vram[vram_bank * VRAM_BANK_SIZE + (addr - ADDR_VRAM_START)] = value;
        return;
    }
    
    // External RAM: $A000-$BFFF
    if (addr < ADDR_WRAM_START)
    {
        cart.write_ram(addr, value);
        return;
    }
    
    // Work RAM: $C000-$DFFF
    if (addr < ADDR_ECHO_RAM_START)
    {
        wram[wram_offset(addr)] = value;
        return;
    }
    
    // Echo RAM: $E000-$FDFF (mirror of $C000-$DDFF)
    if (addr < OAM_BASE)
    {
        wram[wram_offset(addr)] = value;
        return;
    }
    
    // OAM: $FE00-$FE9F
    if (addr < ADDR_OAM_END)
    {
        oam[addr - OAM_BASE] = value;
        return;
    }
    
    // Prohibited area: $FEA0-$FEFF
    if (addr < ADDR_IO_START)
    {
        return;
    }
    
    // I/O Registers: $FF00-$FF7F
    if (addr < ADDR_HRAM_START)
    {
        if (dmg_compat && is_cgb_cart_only_register(addr)) return;
        
        // Joypad register (0xFF00) - only bits 4-5 are writable
        if (addr == IO_JOYPAD)
        {
            io[0] = (value & 0x30) | 0xC0; // Keep only bits 4-5, set bits 6-7
        }
        // Serial transfer control (0xFF02)
        // Bit 7: Transfer Start, Bit 0: Clock Select (0=external/slave, 1=internal/master)
        // Only auto-complete when using internal clock (master mode, 0x81).
        // External clock (slave, 0x80) requires a real linked partner to clock the transfer;
        // without one it stalls forever — completing it would fake a second Game Boy.
        else if (addr == IO_SC)
        {
            io[0x02] = value;
            if ((value & 0x81) == 0x81)
            { // Transfer start + internal clock
                char c = static_cast<char>(io[0x01]);
                putchar(c);
                fflush(stdout);
                serial_output += c;
                io[0x02] &= ~0x80;  // Clear transfer-start bit (transfer complete)
                io[0x0F] |= INT_SERIAL;   // Request serial interrupt
            }
        }
        // DIV register (0xFF04): any write resets the internal counter
        else if (addr == IO_DIV)
        {
            div_counter = 0;
            io[0x04] = 0;
        }
        else if (addr == IO_LCDC)
        {
            io[0x40] = value;
        }
        // DMA transfer (0xFF46) - OAM DMA
        else if (addr == IO_DMA)
        {
            // DMA copies 160 bytes from XX00-XX9F to FE00-FE9F
            uint16_t source = value * 0x100;
            for (int i = 0; i < OAM_DMA_LENGTH; i++)
            {
                oam[i] = read(source + i);
            }
            io[0x46] = value;
        }

        // Audio Registers: 0xFF10 - 0xFF26
        else if (addr >= IO_NR10 && addr <= IO_NR52)
        {
            io[addr - ADDR_IO_START] = value; // Update the register file first
            if (apu) apu->on_register_write(addr, value); // Trigger APU logic
           
        }

        // Wave RAM: 0xFF30 - 0xFF3F
        else if (addr >= IO_WAVE_RAM_START && addr <= IO_WAVE_RAM_END)
        {
            io[addr - ADDR_IO_START] = value;
            if (apu) apu->on_wave_ram_write(addr - IO_WAVE_RAM_START, value);
        }

        // VRAM Bank register (0xFF4F) - only writable in CGB mode
        else if (addr == IO_VBK && cgb_mode) 
        {
            vram_bank = value & VBK_BANK_MASK;
        }

        // WRAM Bank register (0xFF70) - only writable in CGB mode
        else if (addr == IO_SVBK && cgb_mode)
        {
            wram_bank = value & SVBK_BANK_MASK;
            if (wram_bank == 0) wram_bank = 1; // Bank 0 is not switchable
        }

        else if (addr == IO_BGPI && cgb_mode)
        {
            bcps = value;
        }
        
        else if (addr == IO_OBPI && cgb_mode)
        {
            ocps = value;
        }

        else if (addr == IO_BGPD && cgb_mode)
        {
            uint8_t idx = bcps & CRAM_INDEX_MASK;
            bg_palette_ram[idx] = value;
            int colour = idx / CRAM_COLOUR_BYTES;
            uint16_t rgb555 = bg_palette_ram[colour * CRAM_COLOUR_BYTES] | (bg_palette_ram[colour * CRAM_COLOUR_BYTES + 1] << 8);
            gameboy->ppu.update_palette_color(false, colour, rgb555);
            if (bcps & CRAM_AUTO_INCREMENT) bcps = CRAM_AUTO_INCREMENT | ((idx + 1) & CRAM_INDEX_MASK);
        }

        else if (addr == IO_OBPD && cgb_mode)
        {
            uint8_t idx = ocps & CRAM_INDEX_MASK;
            obj_palette_ram[idx] = value;
            int colour = idx / CRAM_COLOUR_BYTES;
            uint16_t rgb555 = obj_palette_ram[colour * CRAM_COLOUR_BYTES] | (obj_palette_ram[colour * CRAM_COLOUR_BYTES + 1] << 8);
            gameboy->ppu.update_palette_color(true, colour, rgb555);
            if (ocps & CRAM_AUTO_INCREMENT) ocps = CRAM_AUTO_INCREMENT | ((idx + 1) & CRAM_INDEX_MASK);
        }
        
        else if (addr == IO_HDMA1 && cgb_mode)
        {
            hdma_source = (hdma_source & 0x00FF) | (value << 8);
        }
        
        else if (addr == IO_HDMA2 && cgb_mode)
        {
            hdma_source = (hdma_source & 0xFF00) | (value & HDMA_ADDR_ALIGN_MASK);
        }
        
        else if (addr == IO_HDMA3 && cgb_mode)
        {
            hdma_dest = (hdma_dest & 0x00FF) | ((value & HDMA_DEST_HIGH_MASK) << 8);
        }
        
        else if (addr == IO_HDMA4 && cgb_mode)
        {
            hdma_dest = (hdma_dest & 0xFF00) | (value & HDMA_ADDR_ALIGN_MASK);
        }

        else if (addr == IO_HDMA5 && cgb_mode)
        {
            if (hdma_active && !(value & HDMA5_HBLANK_MODE))
            {
                hdma_active = false; // cancel HBlank transfer
            }
            else
            {
                hdma_blocks_left = (value & HDMA_LENGTH_MASK) + 1;
                hdma_active = (value & HDMA5_HBLANK_MODE) != 0;
                gdma_requested = !hdma_active;
            }
        }

        else if (addr == IO_KEY1 && cgb_mode)
        {
            key1_armed = value & KEY1_ARMED; // bit 7 is read-only
        }
        else
        {
            io[addr - ADDR_IO_START] = value;
        }
        return;
    }
    
    // High RAM: $FF80-$FFFE
    if (addr < IO_IE)
    {
        hram[addr - ADDR_HRAM_START] = value;
        return;
    }
    
    // Interrupt Enable: $FFFF
    ie_register = value;
}

uint16_t Memory::read_word(uint16_t addr) const
{
    uint8_t low = read(addr);
    uint8_t high = read(addr + 1);
    return (high << 8) | low;
}

void Memory::write_word(uint16_t addr, uint16_t value)
{
    write(addr, value & 0xFF);
    write(addr + 1, (value >> 8) & 0xFF);
}

void Memory::tick_timers(int cycles)
{
    // Update DIV (internal 16-bit counter, upper byte exposed at 0xFF04)
    div_counter = (div_counter + cycles);
    io[0x04] = static_cast<uint8_t>(div_counter >> 8);

    // Update TIMA if timer is enabled (TAC bit 2)
    uint8_t tac = io[0x07];
    if ((tac & 0x04))
    {

        // TIMA increment thresholds (CPU cycles per tick)
        static const uint16_t tima_thresholds[4] = {1024, 16, 64, 256};
        uint16_t threshold = tima_thresholds[tac & 0x03];

        tima_cycles += cycles;
        while (tima_cycles >= threshold)
        {
            tima_cycles -= threshold;
            uint8_t tima = io[0x05];
            tima++;
            if (tima == 0)
            {
                io[0x05] = io[0x06]; // Reset TIMA to TMA
                io[0x0F] |= INT_TIMER;   // Request timer interrupt
            }
            else
            {
                io[0x05] = tima;
            }
        }
    }

    cart.mbc.tick_rtc(to_real_time(cycles)); // RTC runs in real time
}

uint8_t Memory::read_vram(uint16_t addr) const
{
    return read_vram_bank(addr, 0);
}

uint8_t Memory::read_oam(uint16_t addr) const
{
    return oam[addr - OAM_BASE];
}

uint8_t Memory::read_io_raw(uint16_t addr) const
{
    return io[addr - ADDR_IO_START];
}

void Memory::write_io_raw(uint16_t addr, uint8_t value)
{
    io[addr - ADDR_IO_START] = value;
}

void Memory::tick_cycle(int cycles)
{
    gameboy->on_memory_cycle(cycles);
}

void Memory::oam_bug(OamCorruption type)
{
    if (cgb_mode) return;
    gameboy->ppu.corrupt_oam(*this, type);
}

uint8_t Memory::read_vram_bank(uint16_t addr, uint8_t bank) const
{
    return vram[(bank * VRAM_BANK_SIZE) + (addr - ADDR_VRAM_START)];
}

uint32_t Memory::wram_offset(uint16_t addr) const {
    // Echo RAM mirrors $C000-$DDFF, so fold it down first
    if (addr >= ADDR_ECHO_RAM_START) addr -= ECHO_RAM_OFFSET;
    if (addr < ADDR_WRAM_BANKED_START) return addr - ADDR_WRAM_START; // fixed bank 0
    return wram_bank * WRAM_BANK_SIZE + (addr - ADDR_WRAM_BANKED_START); // banked
}