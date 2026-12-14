#include "sdl_app.h"
#include "debug_ui.h"
#include "imgui.h"
#include "imgui_impl_sdl3.h"
#include "imgui_impl_sdlrenderer3.h"
#include <algorithm>
#include <chrono>
#include <format>
#include <iostream>
#include <print>
#include <thread>

constexpr Uint8 WINDOW_BACKGROUND_GREY = 20; // Colour behind the game screen and panels

int App::init()
{   
        
    // Initialize SDL with video, gamepad, and audio support
    if (!SDL_Init(SDL_INIT_VIDEO | SDL_INIT_GAMEPAD | SDL_INIT_AUDIO))
    {
        std::println(std::cerr, "SDL_Init failed: {}", SDL_GetError());
        return 1;
    }

     // Open the first available gamepad
    gamepad = nullptr;
    int num_joysticks = 0;
    SDL_JoystickID* joysticks = SDL_GetGamepads(&num_joysticks);
    if (num_joysticks > 0)
    {
        gamepad = SDL_OpenGamepad(joysticks[0]);
        if (gamepad)
        {
            std::println("Gamepad connected: {}", SDL_GetGamepadName(gamepad));
        }
    }
    SDL_free(joysticks);
    #ifdef GBEMU_DEBUG
    int initial_window_width  = SCREEN_WIDTH * DISPLAY_SCALE + DISASM_PANEL_WIDTH + MEMORY_PANEL_WIDTH; // 1440
    int initial_window_height = SCREEN_HEIGHT * DISPLAY_SCALE + CPU_PANEL_HEIGHT;       // 776
    #else
    int initial_window_width  = SCREEN_WIDTH * DISPLAY_SCALE;
    int initial_window_height = SCREEN_HEIGHT * DISPLAY_SCALE;
    #endif
    // Compute window layout
    layout = compute_window_layout(initial_window_width, initial_window_height);

    window = SDL_CreateWindow(
        "Game Boy Emulator",
        layout.window_width, layout.window_height,
        SDL_WINDOW_RESIZABLE
    );
    

    
    if (!window)
    {
        std::println(std::cerr, "Failed to create window: {}", SDL_GetError());
        SDL_Quit();
        return 1;
    }
    
    #ifdef GBEMU_DEBUG
    // Minimum: panels (800px) + at least 1x game width (160px) and 1x game height (144px) + cpu strip
    SDL_SetWindowMinimumSize(window, DISASM_PANEL_WIDTH + MEMORY_PANEL_WIDTH + SCREEN_WIDTH, CPU_PANEL_HEIGHT + SCREEN_HEIGHT);
    #else
    SDL_SetWindowMinimumSize(window, SCREEN_WIDTH, SCREEN_HEIGHT);
    #endif

    // Create renderer
    renderer = SDL_CreateRenderer(window, nullptr);
    if (!renderer)
    {
        std::println(std::cerr, "Failed to create renderer: {}", SDL_GetError());
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }
    
    SDL_SetRenderVSync(renderer, 0); // Disable VSync, we'll control frame rate manually
    
    // Create texture for Game Boy screen
    screen_texture = SDL_CreateTexture(
        renderer,
        SDL_PIXELFORMAT_RGBA32,
        SDL_TEXTUREACCESS_STREAMING,
        SCREEN_WIDTH,
        SCREEN_HEIGHT
    );
    
    if (!screen_texture)
    {
        std::println(std::cerr, "Failed to create texture: {}", SDL_GetError());
        SDL_DestroyRenderer(renderer);
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }

    SDL_SetTextureScaleMode(screen_texture, SDL_SCALEMODE_NEAREST);

    // Initialize ImGui
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    
    // Setup ImGui style and font scale
    ImGui::StyleColorsDark();
    io.FontGlobalScale = 1.3f;  // Make font 30% bigger
    
    // Setup Platform/Renderer backends
    ImGui_ImplSDL3_InitForSDLRenderer(window, renderer);
    ImGui_ImplSDLRenderer3_Init(renderer);
    
    //Initiate SDL Audio Stream
    SDL_AudioSpec spec{};
    spec.format = SDL_AUDIO_S16;
    spec.channels = 2;
    spec.freq = AUDIO_SAMPLE_RATE;

    // Open the default playback device
    audio_device = SDL_OpenAudioDevice(
        SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK,
        &spec
    );

    if (!audio_device)
    {
        std::println(std::cerr, "Failed to open audio: {}", SDL_GetError());
        return 1;
    }

    audio_stream = SDL_CreateAudioStream(&spec, &spec);

    if (!audio_stream)
    {
        std::println(std::cerr, "Failed to create audio stream: {}", SDL_GetError());
        return 1;
    }

    SDL_BindAudioStream(audio_device, audio_stream);
    SDL_ResumeAudioDevice(audio_device);

    return 0;

}

void App::shutdown()
{

    ImGui_ImplSDLRenderer3_Shutdown();
    ImGui_ImplSDL3_Shutdown();
    ImGui::DestroyContext();
    
    SDL_DestroyTexture(screen_texture);
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    
    if (gamepad)
    {
        SDL_CloseGamepad(gamepad);
    }
    
    SDL_DestroyAudioStream(audio_stream);
    SDL_CloseAudioDevice(audio_device);
    
    SDL_Quit();
}

void App::update_window_title()
{
    const char* model = gameboy.model_is_auto ? "auto" : (gameboy.requested_model == Model::DMG ? "DMG" : "CGB");
    const char* running_as = !gameboy.cgb_mode ? "DMG" : (gameboy.dmg_compat ? "CGB (DMG compat)" : "CGB");
    std::string title = std::format("gbemu - {} [{} -> {}]", rom_path, model, running_as);
    SDL_SetWindowTitle(window, title.c_str());
}

void App::reload_rom()
{
    gameboy.memory.cart.save_battery(rom_path);
    bool color_correction = gameboy.ppu.color_correction;
    gameboy.load_rom(rom, rom_path);
    gameboy.ppu.color_correction = color_correction;
    gameboy.ppu.rebuild_palette_cache(gameboy.memory);
    SDL_ClearAudioStream(audio_stream);
    gameboy.running = true;
    update_window_title();
}

// Updates one joypad button (active low: 0 = pressed) and raises the joypad interrupt on a press.
// A mask of 0 means the input isn't mapped to any button and does nothing.
void App::set_joypad_button(uint8_t button, bool pressed)
{
    uint8_t& joypad = gameboy.memory.joypad_state;
    uint8_t prev = joypad;
    if (pressed) joypad &= ~button; else joypad |= button;

    // Raise joypad interrupt if any button transitioned to pressed (1->0)
    if (prev & ~joypad)
    {
        gameboy.memory.io[IO_IF - ADDR_IO_START] |= INT_JOYPAD;
    }
}

// Handle keyboard input for Game Boy joypad
void App::handle_key(const SDL_Event& event)
{
    if (event.type != SDL_EVENT_KEY_DOWN && event.type != SDL_EVENT_KEY_UP)
        return;
    
    if (event.type == SDL_EVENT_KEY_DOWN && !event.key.repeat)
    {
        switch (event.key.key)
        {
            case SDLK_F1: paused = !paused; return;
            case SDLK_F2: reload_rom(); return;
            case SDLK_F3:
                if (gameboy.model_is_auto)
                {
                    gameboy.model_is_auto = false;
                    gameboy.requested_model = Model::DMG;
                }
                else if (gameboy.requested_model == Model::DMG)
                {
                    gameboy.requested_model = Model::CGB;
                }
                else
                {
                    gameboy.model_is_auto = true;
                }
                reload_rom(); 
                return;
            case SDLK_F4:
                gameboy.ppu.color_correction = !gameboy.ppu.color_correction;
                gameboy.ppu.rebuild_palette_cache(gameboy.memory);
                return;
        }
    }


    bool pressed = (event.type == SDL_EVENT_KEY_DOWN);

    uint8_t button = 0;
    switch (event.key.key)
    {
        case SDLK_Z:      button = JOYPAD_A; break;
        case SDLK_X:      button = JOYPAD_B; break;
        case SDLK_RSHIFT:
        case SDLK_LSHIFT: button = JOYPAD_SELECT; break;
        case SDLK_RETURN: button = JOYPAD_START; break;
        case SDLK_RIGHT:  button = JOYPAD_RIGHT; break;
        case SDLK_LEFT:   button = JOYPAD_LEFT; break;
        case SDLK_UP:     button = JOYPAD_UP; break;
        case SDLK_DOWN:   button = JOYPAD_DOWN; break;
    }
    set_joypad_button(button, pressed);
}

void App::handle_gamepad_button(const SDL_Event& event)
{
    if (event.type != SDL_EVENT_GAMEPAD_BUTTON_DOWN && event.type != SDL_EVENT_GAMEPAD_BUTTON_UP)
        return;
    
    bool pressed = (event.type == SDL_EVENT_GAMEPAD_BUTTON_DOWN);

    // Map gamepad buttons to Game Boy buttons
    uint8_t button = 0;
    switch (event.gbutton.button)
    {
        case SDL_GAMEPAD_BUTTON_SOUTH:      button = JOYPAD_A; break;      // Xbox: A, PS: X, Switch: B
        case SDL_GAMEPAD_BUTTON_EAST:       button = JOYPAD_B; break;      // Xbox: B, PS: Circle, Switch: A
        case SDL_GAMEPAD_BUTTON_BACK:       button = JOYPAD_SELECT; break; // Xbox: Back/View, PS: Share, Switch: Minus
        case SDL_GAMEPAD_BUTTON_START:      button = JOYPAD_START; break;  // Xbox: Start/Menu, PS: Options, Switch: Plus
        case SDL_GAMEPAD_BUTTON_DPAD_RIGHT: button = JOYPAD_RIGHT; break;
        case SDL_GAMEPAD_BUTTON_DPAD_LEFT:  button = JOYPAD_LEFT; break;
        case SDL_GAMEPAD_BUTTON_DPAD_UP:    button = JOYPAD_UP; break;
        case SDL_GAMEPAD_BUTTON_DPAD_DOWN:  button = JOYPAD_DOWN; break;
    }
    set_joypad_button(button, pressed);
}

void App::run()
{
    // Pre-fill the audio queue with silence so the device has headroom against frame-time jitter.
    constexpr double AUDIO_TARGET_QUEUE_MS = 60.0;
    constexpr int AUDIO_BYTES_PER_SECOND = AUDIO_SAMPLE_RATE * 2 * static_cast<int>(sizeof(int16_t)); // stereo, 16-bit
    const int prefill_samples = static_cast<int>(AUDIO_BYTES_PER_SECOND * (AUDIO_TARGET_QUEUE_MS / 1000.0)) / static_cast<int>(sizeof(int16_t));
    std::vector<int16_t> silence(prefill_samples, 0);
    SDL_PutAudioStreamData(audio_stream, silence.data(), silence.size() * sizeof(int16_t));
    update_window_title();

    // Main loop
    bool quit = false;
    gameboy.running = true;
    
    // Frame timing, paced to the Game Boy's ~59.7 FPS
    auto next_frame = std::chrono::steady_clock::now();
    const auto frame_duration = std::chrono::duration<double>(1.0 / FRAME_RATE);
    while (!quit && gameboy.running)
    {        
        // Handle events
        SDL_Event event;
        int resize_w = 0, resize_h = 0;

        while (SDL_PollEvent(&event))
        {
            ImGui_ImplSDL3_ProcessEvent(&event);
            
            if (event.type == SDL_EVENT_QUIT)
            {
                quit = true;
            }
            else if (event.type == SDL_EVENT_GAMEPAD_ADDED)
            {
                // Open the newly connected gamepad if we don't have one
                if (!gamepad)
                {
                    gamepad = SDL_OpenGamepad(event.gdevice.which);
                    if (gamepad)
                    {
                        std::println("Gamepad connected: {}", SDL_GetGamepadName(gamepad));
                    }
                }
            }
            else if (event.type == SDL_EVENT_GAMEPAD_REMOVED)
            {
                // Close the disconnected gamepad
                if (gamepad && SDL_GetGamepadID(gamepad) == event.gdevice.which)
                {
                    std::println("Gamepad disconnected");
                    SDL_CloseGamepad(gamepad);
                    gamepad = nullptr;
                }
            }
            else if (event.type == SDL_EVENT_WINDOW_RESIZED)
            {
                resize_w = event.window.data1;
                resize_h = event.window.data2;
            }
            else if (event.type == SDL_EVENT_GAMEPAD_BUTTON_DOWN || 
                     event.type == SDL_EVENT_GAMEPAD_BUTTON_UP)
            {
                handle_gamepad_button(event);
            }
            else
            {
                handle_key(event);
            }
        }
        
        if (resize_w > 0)
        {
            layout = compute_window_layout(resize_w, resize_h);
            resize_w = resize_h = 0;
            next_frame = std::chrono::steady_clock::now(); // reset after resize

        }
        // Run one frame of emulation (~70224 cycles)
        // A paused emulator neither runs nor queues audio; rendering and ImGui keep going
        if (!paused)
        {
            gameboy.step_frame();

            SDL_PutAudioStreamData(
                audio_stream,
                gameboy.apu.sample_buffer.data(),
                gameboy.apu.sample_buffer.size() * sizeof(int16_t)
            );

            gameboy.apu.sample_buffer.clear();
        }
        
        // Update screen texture if frame is ready
        if (gameboy.ppu.frame_ready)
        {
            SDL_UpdateTexture(
                screen_texture,
                nullptr,
                gameboy.ppu.rgba_buffer.data(),
                SCREEN_WIDTH * 4
            );
            gameboy.ppu.frame_ready = false;
        }
        
        // Start ImGui frame
        ImGui_ImplSDLRenderer3_NewFrame();
        ImGui_ImplSDL3_NewFrame();
        ImGui::NewFrame();
        
#ifdef GBEMU_DEBUG
        draw_debug_ui(*this);
#endif
        
        // Render
        ImGui::Render();
        SDL_SetRenderDrawColor(renderer, WINDOW_BACKGROUND_GREY, WINDOW_BACKGROUND_GREY, WINDOW_BACKGROUND_GREY, SDL_ALPHA_OPAQUE);
        SDL_RenderClear(renderer);
        
        // Render Game Boy screen in top-left corner
        SDL_FRect game_rect = { (float)layout.game_x, (float)layout.game_y, (float)layout.game_width, (float)layout.game_height };
        SDL_RenderTexture(renderer, screen_texture, nullptr, &game_rect);
        
        // Render ImGui
        ImGui_ImplSDLRenderer3_RenderDrawData(ImGui::GetDrawData(), renderer);
        
        SDL_RenderPresent(renderer);

        // Pace on the audio queue: when it runs low, emulate slightly faster, when it fills up, slightly
        // slower. A fixed timer drifts against the sound card and underruns the queue, which pops.
        double queued_ms = SDL_GetAudioStreamQueued(audio_stream) * 1000.0 / AUDIO_BYTES_PER_SECOND;
        double adjust_ms = std::clamp((queued_ms - AUDIO_TARGET_QUEUE_MS) * 0.05, -1.0, 1.0);
        next_frame += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            frame_duration + std::chrono::duration<double, std::milli>(adjust_ms));

        auto now = std::chrono::steady_clock::now();
        if (next_frame < now)
            next_frame = now;

        std::this_thread::sleep_until(next_frame);

    }
}
