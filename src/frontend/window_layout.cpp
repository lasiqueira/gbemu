#include "window_layout.h"
#include "ppu.h"

WindowLayout compute_window_layout(int window_width, int window_height)
{
    WindowLayout layout;
    layout.window_width = window_width;
    layout.window_height = window_height;
    
    #ifdef GBEMU_DEBUG
    layout.disasm_width = DISASM_PANEL_WIDTH;
    layout.cpu_height = CPU_PANEL_HEIGHT;
    layout.memory_width = MEMORY_PANEL_WIDTH;
    layout.center_x = layout.disasm_width;
    layout.center_width = window_width - layout.disasm_width - layout.memory_width;
    layout.center_height = window_height - layout.cpu_height;
    #else
    layout.center_x = 0;
    layout.center_width = window_width;
    layout.center_height = window_height;
    #endif

    float gb_aspect = (float) SCREEN_WIDTH / (float) SCREEN_HEIGHT;
    float center_aspect = (float) layout.center_width / (float) layout.center_height;

    int scaled_w, scaled_h;
    if (center_aspect > gb_aspect) {
        // wider than GB → pillarbox (bars on sides)
        scaled_h = layout.center_height;
        scaled_w = (int)(scaled_h * gb_aspect);
    } else {
        // taller → letterbox (bars on top/bottom)
        scaled_w = layout.center_width;
        scaled_h = (int)(scaled_w / gb_aspect);
    }

    layout.game_width  = scaled_w;
    layout.game_height = scaled_h;
    layout.game_x = layout.center_x + (layout.center_width  - scaled_w) / 2;
    layout.game_y = (layout.center_height - scaled_h) / 2;
    
    return layout;
}
