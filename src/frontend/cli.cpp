#include "cli.h"
#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <print>

std::optional<Options> parse_args(int argc, char** argv)
{
    if (argc < 2)
    {
        std::println(std::cerr, "Usage: {} <rom_path> [--disassemble|-d] [--headless] [--timeout=SECONDS] [--bench=FRAMES] [--model=auto|dmg|cgb]", argv[0]);
        return std::nullopt;
    }

    Options options;
    options.rom_path = argv[1];

    for (int i = 2; i < argc; ++i)
    {
        std::string arg = argv[i];
        if (arg == "--disassemble" || arg == "-d")
            options.disassemble = true;
        else if (arg == "--headless")
            options.headless = true;
        else if (arg.rfind("--timeout=", 0) == 0)
            options.headless_timeout_seconds = std::max(1, std::atoi(arg.c_str() + 10));
        else if (arg.rfind("--bench=", 0) == 0)
            options.bench_frames = std::max(1, std::atoi(arg.c_str() + 8));
        else if (arg.rfind("--model=", 0) == 0)
            options.model = arg.substr(8);
    }

    return options;
}

bool apply_model_option(GameBoy& gameboy, const std::string& model)
{
    gameboy.model_is_auto = (model == "auto");
    if (gameboy.model_is_auto)
    {
        return true;
    }
        
    if (model == "dmg")
    {
        gameboy.requested_model = Model::DMG;
    }
    else if (model == "cgb")
    {
        gameboy.requested_model = Model::CGB;
    }
    else
    {
        std::println(std::cerr, "Unknown model: {}", model);
        return false;
    }

    return true;
}
