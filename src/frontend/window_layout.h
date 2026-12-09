#pragma once

constexpr int DISPLAY_SCALE = 4; // 4x scaling for 160x144 screen
#ifdef GBEMU_DEBUG
constexpr int DISASM_PANEL_WIDTH = 300; // Width of disassembly panel
constexpr int MEMORY_PANEL_WIDTH = 500; // Width of memory viewer panel
constexpr int CPU_PANEL_HEIGHT = 230; // Height of CPU state panel
#endif

struct WindowLayout
{
    int game_x = 0;
    int game_y = 0;
    int game_width = 0;
    int game_height = 0;
    int window_width = 0;
    int window_height = 0;
    int center_x = 0;
    int center_width = 0;
    int center_height = 0;
    // Debug-only — zero in release builds
    int disasm_width = 0;
    int cpu_height = 0;
    int memory_width = 0;
};

WindowLayout compute_window_layout(int window_width, int window_height);
