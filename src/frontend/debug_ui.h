#pragma once
#include "sdl_app.h"

#ifdef GBEMU_DEBUG
// Draws the CPU state, memory viewer and disassembly panels around the game screen.
void draw_debug_ui(App& app);
#endif
