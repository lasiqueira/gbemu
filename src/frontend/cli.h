#pragma once
#include "gameboy.h"
#include <optional>
#include <string>

struct Options
{
    std::string rom_path;
    bool disassemble = false;
    bool headless = false;
    int headless_timeout_seconds = 120; // emulated seconds, --timeout=N
    int bench_frames = 0; // --bench=N: run N frames headless as fast as possible and report the speed
    std::string model = "cgb"; // default model is cgb 
};

// Parses the command line. Prints the usage line and returns nullopt when no ROM path was given.
std::optional<Options> parse_args(int argc, char** argv);

// Applies --model=auto|dmg|cgb to the Game Boy. Returns false (after printing an error) for unknown model.
bool apply_model_option(GameBoy& gameboy, const std::string& model);
