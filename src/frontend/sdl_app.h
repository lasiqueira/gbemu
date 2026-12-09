#pragma once
#include "gameboy.h"
#include "window_layout.h"
#include <SDL3/SDL.h>
#include <cstdint>
#include <string>
#include <vector>

// The windowed front-end: owns every SDL/ImGui resource and drives the Game Boy in real time.
struct App
{
    GameBoy& gameboy;
    std::vector<uint8_t> rom; // kept so F2/F3 and the model combo can reload it
    std::string rom_path;

    SDL_Window* window = nullptr;
    SDL_Renderer* renderer = nullptr;
    SDL_Texture* screen_texture = nullptr;
    SDL_Gamepad* gamepad = nullptr;
    SDL_AudioStream* audio_stream = nullptr;
    SDL_AudioDeviceID audio_device = 0;
    WindowLayout layout;
    bool paused = false;

    int init();
    void shutdown();
    void run(); // Main loop; returns when the window is closed
    void reload_rom();
    void update_window_title();

    void handle_key(const SDL_Event& event);
    void handle_gamepad_button(const SDL_Event& event);
    void set_joypad_button(uint8_t button, bool pressed);
};
