#pragma once
#include <cstdint>

// Every memory-mapped I/O register address ($FF00-$FFFF) in one place.

// I/O Register Addresses
constexpr uint16_t IO_JOYPAD = 0xFF00; // Joypad
constexpr uint16_t IO_SB     = 0xFF01; // Serial Transfer Data
constexpr uint16_t IO_SC     = 0xFF02; // Serial Transfer Control
constexpr uint16_t IO_DIV    = 0xFF04; // Divider Register
constexpr uint16_t IO_TIMA   = 0xFF05; // Timer Counter
constexpr uint16_t IO_TMA    = 0xFF06; // Timer Modulo
constexpr uint16_t IO_TAC    = 0xFF07; // Timer Control
constexpr uint16_t IO_IF     = 0xFF0F; // Interrupt Flag
constexpr uint16_t IO_LCDC   = 0xFF40; // LCD Control
constexpr uint16_t IO_STAT   = 0xFF41; // LCD Status
constexpr uint16_t IO_SCY    = 0xFF42; // Scroll Y
constexpr uint16_t IO_SCX    = 0xFF43; // Scroll X
constexpr uint16_t IO_LY     = 0xFF44; // LCD Y-Coordinate
constexpr uint16_t IO_LYC    = 0xFF45; // LY Compare
constexpr uint16_t IO_DMA    = 0xFF46; // DMA Transfer
constexpr uint16_t IO_BGP    = 0xFF47; // BG Palette Data
constexpr uint16_t IO_OBP0   = 0xFF48; // Object Palette 0
constexpr uint16_t IO_OBP1   = 0xFF49; // Object Palette 1
constexpr uint16_t IO_WY     = 0xFF4A; // Window Y Position
constexpr uint16_t IO_WX     = 0xFF4B; // Window X Position
constexpr uint16_t IO_IE     = 0xFFFF; // Interrupt Enable

// CGB registers
constexpr uint16_t IO_VBK    = 0xFF4F; // VRAM Bank
constexpr uint16_t IO_SVBK   = 0xFF70; // WRAM Bank
constexpr uint16_t IO_HDMA5  = 0xFF55; // HDMA5
constexpr uint16_t IO_OPRI   = 0xFF6C; // CGB (OAM-order) object priority
constexpr uint16_t IO_KEY1   = 0xFF4D; // CGB Speed Switch
constexpr uint16_t IO_BGPI   = 0xFF68; // BG Palette Index
constexpr uint16_t IO_BGPD   = 0xFF69; // BG Palette Data
constexpr uint16_t IO_OBPI   = 0xFF6A; // OBJ Palette Index
constexpr uint16_t IO_OBPD   = 0xFF6B; // OBJ Palette Data
constexpr uint16_t IO_HDMA1  = 0xFF51; // VRAM DMA source high
constexpr uint16_t IO_HDMA2  = 0xFF52; // VRAM DMA source low
constexpr uint16_t IO_HDMA3  = 0xFF53; // VRAM DMA destination high
constexpr uint16_t IO_HDMA4  = 0xFF54; // VRAM DMA destination low
constexpr uint16_t IO_RP     = 0xFF56; // Infrared port

// I/O AUDIO Register Addresses
constexpr uint16_t IO_NR10   = 0xFF10; // Channel 1 Sweep
constexpr uint16_t IO_NR11   = 0xFF11; // Channel 1 length timer & duty cycle
constexpr uint16_t IO_NR12   = 0xFF12; // Channel 1 volume & envelope
constexpr uint16_t IO_NR13   = 0xFF13; // Channel 1 period low [write-only]
constexpr uint16_t IO_NR14   = 0xFF14; // Channel 1 period high & control

constexpr uint16_t IO_NR21   = 0xFF16; // Channel 2 length timer & duty cycle
constexpr uint16_t IO_NR22   = 0xFF17; // Channel 2 volume & envelope
constexpr uint16_t IO_NR23   = 0xFF18; // Channel 2 period low [write-only]
constexpr uint16_t IO_NR24   = 0xFF19; // Channel 2 period high & control

constexpr uint16_t IO_NR30   = 0xFF1A; // Channel 3 DAC enable
constexpr uint16_t IO_NR31   = 0xFF1B; // Channel 3 length timer [write-only]
constexpr uint16_t IO_NR32   = 0xFF1C; // Channel 3 output level
constexpr uint16_t IO_NR33   = 0xFF1D; // Channel 3 period low [write-only]
constexpr uint16_t IO_NR34   = 0xFF1E; // Channel 3 period high & control
constexpr uint16_t IO_WAVE_RAM_START = 0xFF30; // Channel 3 wave pattern RAM (0xFF30-0xFF3F)
constexpr uint16_t IO_WAVE_RAM_END   = 0xFF3F; // End of Channel 3 wave pattern RAM

constexpr uint16_t IO_NR41   = 0xFF20; // Channel 4 length timer [write-only]
constexpr uint16_t IO_NR42   = 0xFF21; // Channel 4 volume & envelope
constexpr uint16_t IO_NR43   = 0xFF22; // Channel 4 frequency & randomness
constexpr uint16_t IO_NR44   = 0xFF23; // Channel 4 control

constexpr uint16_t IO_NR50   = 0xFF24; // Master volume & VIN panning
constexpr uint16_t IO_NR51   = 0xFF25; // Sound panning
constexpr uint16_t IO_NR52   = 0xFF26; // Audio master control
