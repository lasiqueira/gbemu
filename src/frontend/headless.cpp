#include "headless.h"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <print>
#include <string>
#include <vector>

// Reads the background tile map (bank 0, $9800) as text, one string per non-blank row. Blargg's older test 
// shells (halt_bug, interrupt_time) only report on screen, using tile index == ASCII code.
static std::vector<std::string> read_screen_text(const Memory& memory)
{
    std::vector<std::string> rows;
    for (int row = 0; row < 32; ++row)
    {
        std::string line;
        for (int col = 0; col < 32; ++col)
        {
            uint8_t tile = memory.read_vram_bank(0x9800 + row * 32 + col, 0);
            line += (tile >= 0x20 && tile < 0x7F) ? static_cast<char>(tile) : '.';
        }
        while (!line.empty() && (line.back() == ' ' || line.back() == '.'))
        {
            line.pop_back();
        }
        if (!line.empty())
        {
            rows.push_back(line);
        }
    }
    return rows;
}

int run_bench(GameBoy& gameboy, int bench_frames)
{
    gameboy.running = true;
    auto start = std::chrono::steady_clock::now();
    int frames = 0;
    for (; frames < bench_frames && gameboy.running; ++frames)
    {
        gameboy.step_frame();
        gameboy.apu.sample_buffer.clear(); // nobody drains the audio in bench mode
    }
    double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    std::println("[bench] {} frames in {:.3f} s = {:.1f} fps ({:.1f}x real time)",
                 frames, seconds, frames / seconds, frames / seconds / FRAME_RATE);

    return 0;
}

int run_headless(GameBoy& gameboy, int timeout_seconds)
{
    gameboy.running = true;
    const int HEADLESS_TIMEOUT_FRAMES = 60 * timeout_seconds;
    // Signature written by blargg's init_text_out into ext_ram at offsets 1-3
    // $A001=$DE, $A002=$B0, $A003=$61 — indicates a RAM-output test has initialised
    auto ram_initialized = [&]() -> bool {
        const auto& r = gameboy.memory.cart.ext_ram;
        return r.size() >= 8 && r[1] == 0xDE && r[2] == 0xB0 && r[3] == 0x61;
    };

    bool finished = false;
    for (int frame = 0; frame < HEADLESS_TIMEOUT_FRAMES && gameboy.running; ++frame)
    {
        gameboy.step_frame();

        // Serial-output tests (cpu_instrs, instr_timing, mem_timing)
        const std::string& sout = gameboy.memory.serial_output;
        if (sout.find("Passed") != std::string::npos ||
            sout.find("passed") != std::string::npos ||
            sout.find("Failed") != std::string::npos ||
            sout.find("failed") != std::string::npos)
        {
            finished = true;
            break;
        }

        // RAM-output tests (mem_timing-2, dmg_sound, oam_bug, halt_bug)
        // ext_ram[0] = final_result: $80 = in progress, 0 = pass, other = fail
        if (ram_initialized() && gameboy.memory.cart.ext_ram[0] != 0x80)
        {
            // Print text output from ext_ram[4] onward (null-terminated string)
            const char* text = reinterpret_cast<const char*>(gameboy.memory.cart.ext_ram.data() + 4);
            std::printf("%s\n", text);
            fflush(stdout);
            finished = true;
            break;
        }

        // Screen-only tests (halt_bug, interrupt_time): look for the console verdict on the background map
        if (frame % 30 == 0)
        {
            const auto rows = read_screen_text(gameboy.memory);
            const bool verdict = std::any_of(rows.begin(), rows.end(), [](const std::string& r) {
                return r.find("Passed") != std::string::npos || r.find("Failed") != std::string::npos;
            });
            if (verdict)
            {
                for (const auto& r : rows) std::printf("%s\n", r.c_str());
                fflush(stdout);
                finished = true;
                break;
            }
        }
    }

    // No verdict before the timeout: dump whatever output exists so manual-comparison tests
    // such as interrupt_time can be read and stuck tests can be diagnosed.
    if (!finished)
    {
        std::printf("[no verdict before timeout] pc=%04X ime=%d halted=%d\n",
                    gameboy.cpu.pc, gameboy.cpu.ime ? 1 : 0, gameboy.cpu.halted ? 1 : 0);
        if (!gameboy.memory.serial_output.empty())
            std::printf("[serial output]\n%s\n", gameboy.memory.serial_output.c_str());
        if (ram_initialized())
            std::printf("[ext_ram output]\n%s\n",
                        reinterpret_cast<const char*>(gameboy.memory.cart.ext_ram.data() + 4));
        std::printf("[screen]\n");
        for (const auto& r : read_screen_text(gameboy.memory)) std::printf("%s\n", r.c_str());
        fflush(stdout);
    }
    return 0;
}
