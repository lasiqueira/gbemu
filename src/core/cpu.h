#pragma once
#include "oam_corruption.h"
#include <cstdint>
#include <vector>
#ifdef GBEMU_DEBUG
#include <deque>
#endif

// Debug flag - can be defined via CMake with -DGBEMU_DEBUG=ON
// Or uncomment the line below to always enable it:
// #define GBEMU_DEBUG

// Forward declaration
struct Memory;

// Flag bit positions
constexpr uint8_t FLAG_ZERO = 7;
constexpr uint8_t FLAG_SUBTRACT = 6;
constexpr uint8_t FLAG_HALF_CARRY = 5;
constexpr uint8_t FLAG_CARRY = 4;

// Flag helper functions
inline bool get_flag(uint8_t flags, uint8_t bit) { return (flags >> bit) & 1; }
inline void set_flag(uint8_t& flags, uint8_t bit, bool value) { 
    flags = value ? (flags | (1 << bit)) : (flags & ~(1 << bit)); 
}

// Register pair struct using union for 8-bit/16-bit access
struct RegisterPair
{
    union
    {
        struct
        {
            uint8_t low;  
            uint8_t high; 
        };
        uint16_t pair;
    };

    RegisterPair() : pair(0) {}
};

struct CPU
{
#ifdef GBEMU_DEBUG
    uint64_t instructions_executed = 0; // Total instructions executed (8 bytes) - debug only
    std::deque<uint16_t> pc_history; // History of recently executed PCs for debugging (stores last 10)

#endif
    
    // CPU registers - direct members for cleaner access (2 bytes each)
    RegisterPair bc; // Access as bc.high (B), bc.low (C), or bc.pair (BC)
    RegisterPair de; // Access as de.high (D), de.low (E), or de.pair (DE)
    RegisterPair hl; // Access as hl.high (H), hl.low (L), or hl.pair (HL)
    RegisterPair af; // Access as af.high (A), af.low (F), or af.pair (AF)
    
    uint16_t sp = 0; // Stack pointer
    uint16_t pc = 0; // Program counter

    bool ime = false; // Interrupt Master Enable Flag
    bool ime_scheduled = false; // Delayed IME enable
    bool stopped = false; // CPU stopped state
    bool halted = false; // CPU halted state
    bool halt_bug = false; // HALT bug state
    bool stop_executed = false; // Set by STOP; GameBoy consumes it to perform a CGB speed switch
    
    CPU();
    
    void print_state();
    void unimplemented_instruction(uint8_t opcode, const std::vector<uint8_t>& rom);
    int nop();
    int jp_a16(Memory& memory, uint16_t addr, bool condition = true);
    int xor_a(uint8_t value, int length = 1, int cycles = 4);
    int ld_rr_n16(uint16_t& dest, uint16_t value, int length = 3, int cycles = 12);
    int ld_r_n8(uint8_t& dest, uint8_t value, int length = 2, int cycles = 8);
    int ld_hlp_a(Memory& memory, bool increment);
    int dec_r(uint8_t& reg);
    int jr_e8(Memory& memory, int8_t offset, bool condition = true);
    int di();
    int ei();
    int ldh(Memory& memory, uint8_t offset, bool to_memory, int length = 1, int cycles = 8);
    int cp_a(uint8_t value, int length = 1, int cycles = 4);
    int ld_mem_n8(Memory& memory, uint16_t addr, uint8_t value, int length = 2, int cycles = 12);
    int ld_a_hlp(Memory& memory, bool increment);
    int inc_r(uint8_t& reg);
    int call_a16(Memory& memory, uint16_t addr, bool condition = true);
    int dec_rr(Memory& memory, uint16_t& regpair);
    int or_a(uint8_t value, int length = 1, int cycles = 4);
    int ret(Memory& memory, bool condition = true, int cycles_if_taken = 16, bool enable_interrupts = false, bool is_conditional = false);
    int cpl();
    int daa();
    int and_a(uint8_t value, int length = 1, int cycles = 4);
    int rst(Memory& memory, uint8_t addr);
    int add_a(uint8_t value, int length = 1, int cycles = 4);
    int pop_rr(Memory& memory, uint16_t& dest);
    int add_hl_rr(Memory& memory, uint16_t value);
    int inc_rr(Memory& memory, uint16_t& regpair);
    int push_rr(Memory& memory, uint16_t value);
    int jp_hl();
    int inc_mem_hl(Memory& memory);
    int dec_mem_hl(Memory& memory);
    int rlca();
    int rrca();
    int rla();
    int rra();
    int scf();
    int ccf();
    int halt(Memory& memory);
    int adc_a(uint8_t value, int length = 1, int cycles = 4);
    int sub_a(uint8_t value, int length = 1, int cycles = 4);
    int sbc_a(uint8_t value, int length = 1, int cycles = 4);
    int stop();
    int ld_mem_sp(Memory& memory, uint16_t addr);
    int add_sp_e8(Memory& memory, int8_t offset);
    int ld_hl_sp_e8(Memory& memory, int8_t offset);

    //CB-prefixed instructions
    int cb_execute_instruction(Memory& memory);
    int swap_r(uint8_t& reg);
    int swap_mem_hl(Memory& memory);
    int bit_r(uint8_t& reg, uint8_t bit);
    int bit_mem_hl(Memory& memory, uint8_t bit);
    int res(uint8_t bit, uint8_t& reg);
    int res_mem_hl(Memory& memory, uint8_t bit);
    int sla_r(uint8_t& reg);
    int sla_mem_hl(Memory& memory);
    int rlc_r(uint8_t& reg);
    int rlc_mem_hl(Memory& memory);
    int rrc_r(uint8_t& reg);
    int rrc_mem_hl(Memory& memory);
    int rl_r(uint8_t& reg);
    int rl_mem_hl(Memory& memory);
    int rr_r(uint8_t& reg);
    int rr_mem_hl(Memory& memory);
    int sra_r(uint8_t& reg);
    int sra_mem_hl(Memory& memory);
    int srl_r(uint8_t& reg);
    int srl_mem_hl(Memory& memory);
    int set(uint8_t bit, uint8_t& reg);
    int set_mem_hl(Memory& memory, uint8_t bit);
    
    // Execute one instruction, return cycles taken
    int execute_instruction(Memory& memory);

    // Memory access helpers for CPU instructions
    uint8_t bus_read(Memory& memory, uint16_t addr, OamCorruption type = OamCorruption::Read);
    void bus_write(Memory& memory, uint16_t addr, uint8_t value);
    uint16_t bus_read_word(Memory& memory, uint16_t addr);
    void bus_write_word(Memory& memory, uint16_t addr, uint16_t value);
    void tick_internal(Memory& memory);
};

