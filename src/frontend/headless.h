#pragma once
#include "gameboy.h"

// Runs the given number of frames as fast as possible and prints the speed. Returns the process exit code.
int run_bench(GameBoy& gameboy, int frames);

// Runs without a window until a blargg test reports a verdict (serial, cartridge RAM or screen) or the timeout expires. Returns the process exit code.
int run_headless(GameBoy& gameboy, int timeout_seconds);
