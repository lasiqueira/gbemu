#include "cli.h"
#include "disassembler.h"
#include "gameboy.h"
#include "headless.h"
#include "sdl_app.h"
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <optional>
#include <print>
#include <utility>
#include <vector>

// Static so the large GameBoy object (VRAM, WRAM, frame buffer) lives outside the stack
static GameBoy gameboy;

static std::optional<std::vector<uint8_t>> read_rom_file(const std::string& rom_path)
{
    if (!std::filesystem::exists(rom_path))
    {
        std::println(std::cerr, "ROM file not found: {}", rom_path);
        return std::nullopt;
    }

    size_t file_size = std::filesystem::file_size(rom_path);

    // Open ROM file with fopen (faster than ifstream)
    FILE* file = fopen(rom_path.c_str(), "rb");
    if (!file)
    {
        std::println(std::cerr, "Failed to open ROM file.");
        return std::nullopt;
    }

    std::vector<uint8_t> rom(file_size);
    size_t bytes_read = fread(rom.data(), 1, file_size, file);
    fclose(file);

    if (bytes_read != file_size)
    {
        std::println(std::cerr, "Failed to read ROM file completely.");
        return std::nullopt;
    }
    return rom;
}

int main(int argc, char** argv)
{
    std::println("Game Boy Emulator");

    std::optional<Options> options = parse_args(argc, argv);
    if (!options) return 1;

    std::optional<std::vector<uint8_t>> rom = read_rom_file(options->rom_path);
    if (!rom) return 1;

    if (options->disassemble)
    {
        disassembler::disassemble_rom(*rom, 0, rom->size());
        return 0;
    }

    if (!apply_model_option(gameboy, options->model)) return 1;

    gameboy.load_rom(*rom, options->rom_path);

    std::println("ROM loaded: {} bytes", rom->size());
    std::println("Model selected: {}", gameboy.model == Model::DMG ? "DMG" : "CGB");
    std::println("CGB mode: {}", gameboy.cgb_mode ? "Yes" : "No");
    std::println("DMG compatibility mode: {}", gameboy.dmg_compat ? "Yes" : "No");
    std::println("Starting emulation...");
    std::println("");

    if (options->bench_frames > 0) return run_bench(gameboy, options->bench_frames);
    if (options->headless) return run_headless(gameboy, options->headless_timeout_seconds);

    App app{gameboy, std::move(*rom), options->rom_path};
    if (app.init() != 0)
    {
        std::println(std::cerr, "Failed to initialize SDL or ImGui.");
        app.shutdown();
        return 1;
    }

    app.run();

    gameboy.memory.cart.save_battery(app.rom_path); // Save battery RAM if applicable
    app.shutdown();
    return 0;
}
