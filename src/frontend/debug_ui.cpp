#include "debug_ui.h"
#ifdef GBEMU_DEBUG
#include "disassembler.h"
#include "imgui.h"
#include <algorithm>
#include <format>
#include <string>

constexpr float MODEL_COMBO_WIDTH = 80.0f; // Width of the model combo box in the options row
constexpr int MEMORY_BYTES_PER_ROW = 16; // Bytes shown per row in the memory viewer
constexpr uint16_t MEMORY_ROW_MASK = 0xFFF0; // Rounds an address down to the start of its row
constexpr ImU32 HIGHLIGHT_COLOUR = IM_COL32(255, 255, 0, 255); // Marks the byte/instruction at PC

// Emulator options shared by the hotkeys. Kept in one function so a future ImGui front-end can reuse it.
static void draw_emulator_options(App& app)
{
    GameBoy& gameboy = app.gameboy;
    if (ImGui::Checkbox("Colour correction", &gameboy.ppu.color_correction))
    {
        gameboy.ppu.rebuild_palette_cache(gameboy.memory);
    }

    ImGui::SameLine();
    ImGui::SetNextItemWidth(MODEL_COMBO_WIDTH);
    const char* models[] = { "auto", "DMG", "CGB" };
    int current = gameboy.model_is_auto ? 0 : (gameboy.requested_model == Model::DMG ? 1 : 2);
    if (ImGui::Combo("Model", &current, models, IM_ARRAYSIZE(models)))
    {
        gameboy.model_is_auto = (current == 0);
        if (current != 0)
        {
            gameboy.requested_model = (current == 1) ? Model::DMG : Model::CGB;
        }
        app.reload_rom(); // the model only takes effect on a reload
    }
}

static void draw_cpu_panel(App& app)
{
    const GameBoy& gameboy = app.gameboy;
    const WindowLayout& window_layout = app.layout;
    // CPU State window - fixed below game screen
    ImGui::SetNextWindowPos(ImVec2(window_layout.center_x, window_layout.center_height), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(window_layout.center_width, window_layout.cpu_height), ImGuiCond_Always);
    ImGui::Begin("CPU State", nullptr, ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse);
    if (ImGui::BeginTable("cpu_row1", 4, ImGuiTableFlags_SizingStretchSame))
    {
        ImGui::TableNextColumn(); ImGui::Text("PC: 0x%04X", gameboy.cpu.pc);
        ImGui::TableNextColumn(); ImGui::Text("SP: 0x%04X", gameboy.cpu.sp);
        ImGui::TableNextColumn(); ImGui::Text("IME: %s", gameboy.cpu.ime ? "ON" : "OFF");
        ImGui::TableNextColumn(); ImGui::Text("Instructions: %llu", gameboy.cpu.instructions_executed);
        ImGui::EndTable();
    }
    
    ImGui::Separator();
    
    if (ImGui::BeginTable("cpu_regs", 2, ImGuiTableFlags_SizingStretchSame))
    {
        ImGui::TableNextColumn(); ImGui::Text("AF: 0x%04X  (A: 0x%02X  F: 0x%02X)", gameboy.cpu.af.pair, gameboy.cpu.af.high, gameboy.cpu.af.low);
        ImGui::TableNextColumn(); ImGui::Text("BC: 0x%04X  (B: 0x%02X  C: 0x%02X)", gameboy.cpu.bc.pair, gameboy.cpu.bc.high, gameboy.cpu.bc.low);
        ImGui::TableNextColumn(); ImGui::Text("DE: 0x%04X  (D: 0x%02X  E: 0x%02X)", gameboy.cpu.de.pair, gameboy.cpu.de.high, gameboy.cpu.de.low);
        ImGui::TableNextColumn(); ImGui::Text("HL: 0x%04X  (H: 0x%02X  L: 0x%02X)", gameboy.cpu.hl.pair, gameboy.cpu.hl.high, gameboy.cpu.hl.low);
        ImGui::EndTable();
    }
    
    ImGui::Separator();
    ImGui::Text("Flags:  Z: %d  N: %d  H: %d  C: %d",
        get_flag(gameboy.cpu.af.low, FLAG_ZERO),
        get_flag(gameboy.cpu.af.low, FLAG_SUBTRACT),
        get_flag(gameboy.cpu.af.low, FLAG_HALF_CARRY),
        get_flag(gameboy.cpu.af.low, FLAG_CARRY));
    ImGui::Separator();
    draw_emulator_options(app);
    ImGui::End();
}

static void draw_memory_panel(App& app)
{
    const GameBoy& gameboy = app.gameboy;
    const WindowLayout& window_layout = app.layout;
    // Memory viewer - fixed to the right
    ImGui::SetNextWindowPos(ImVec2(window_layout.center_x + window_layout.center_width, 0), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(window_layout.memory_width, window_layout.window_height), ImGuiCond_Always);
    ImGui::Begin("Memory Viewer", nullptr, ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse);
    ImGui::Text("Current Byte at PC: 0x%02X", gameboy.memory.read(gameboy.cpu.pc));
    ImGui::Separator();
    
    // Display memory around PC
    ImGui::BeginChild("MemoryScroll");
    float line_h = ImGui::GetTextLineHeightWithSpacing();
    int visible_rows = std::max(4, (int)(ImGui::GetContentRegionAvail().y / line_h));
    int half = visible_rows / 2;
    uint16_t start_addr = (gameboy.cpu.pc & MEMORY_ROW_MASK);
    for (int row = -half; row < half; row++)
    {
        uint16_t addr = start_addr + (row * MEMORY_BYTES_PER_ROW);
        ImGui::Text("%04X:", addr);
        ImGui::SameLine();
        
        for (int col = 0; col < MEMORY_BYTES_PER_ROW; col++)
        {
            uint16_t byte_addr = addr + col;
            uint8_t byte = gameboy.memory.read(byte_addr);
            
            // Highlight current PC
            if (byte_addr == gameboy.cpu.pc)
            {
                ImVec2 pos = ImGui::GetCursorScreenPos();
                ImVec2 size = ImGui::CalcTextSize("FF");
                ImGui::GetWindowDrawList()->AddRectFilled(pos, ImVec2(pos.x + size.x, pos.y + size.y), HIGHLIGHT_COLOUR);
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.0f, 0.0f, 0.0f, 1.0f));
                ImGui::Text("%02X", byte);
                ImGui::PopStyleColor();
            }
            else
            {
                ImGui::Text("%02X", byte);
            }
            
            if (col < MEMORY_BYTES_PER_ROW - 1) ImGui::SameLine();
        }
    }
    ImGui::EndChild();
    ImGui::End();
}

static void draw_disassembly_panel(App& app)
{
    const GameBoy& gameboy = app.gameboy;
    const WindowLayout& window_layout = app.layout;
    ImGui::SetNextWindowPos(ImVec2(0, 0), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(window_layout.disasm_width, window_layout.window_height), ImGuiCond_Always);
    ImGui::Begin("Disassembly", nullptr, ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse);
    ImGui::BeginChild("DisasmScroll");
    const auto& history = gameboy.cpu.pc_history;
    float line_h = ImGui::GetTextLineHeightWithSpacing();
    int visible_lines = std::max(4, (int)(ImGui::GetContentRegionAvail().y / line_h));
    size_t start = history.size() > (size_t)visible_lines ? history.size() - visible_lines : 0;

    for (size_t i = start; i < history.size(); i++)
    {
        uint16_t addr = history[i];
        uint8_t bytes[3] = {
            gameboy.memory.read(addr),
            gameboy.memory.read(addr + 1),
            gameboy.memory.read(addr + 2)
        };

        auto instr = disassembler::decode_instruction(bytes, 3);
        std::string line = std::format("{:04X}  {} {}", addr, instr.mnemonic, instr.operands);
        bool is_current = (i == history.size() - 1);
        if (is_current)
        {
            ImVec2 pos = ImGui::GetCursorScreenPos();
            ImVec2 size = ImGui::CalcTextSize(line.c_str());
            ImGui::GetWindowDrawList()->AddRectFilled(pos, ImVec2(pos.x + size.x, pos.y + size.y), HIGHLIGHT_COLOUR);
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.0f, 0.0f, 0.0f, 1.0f));
        }
        ImGui::TextUnformatted(line.c_str());
        if (is_current)
        {
            ImGui::PopStyleColor();
            ImGui::SetScrollHereY(1.0f);
        }
    }

    ImGui::EndChild();
    ImGui::End();
}

void draw_debug_ui(App& app)
{
    draw_cpu_panel(app);
    draw_memory_panel(app);
    draw_disassembly_panel(app);
}
#endif
