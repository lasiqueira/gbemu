#include "ppu.h"
#include "memory.h"
#include "constants.h"
#include <algorithm>

void PPU::step(int cycles, Memory& memory)
{
    uint8_t lcdc = memory.read_io_raw(IO_LCDC);
    
    // If LCD is disabled, reset PPU state and output white screen
    if (!(lcdc & LCDC_ENABLE))
    {
        if (!lcd_off)
        {
            lcd_off = true;
            mode = PPUMode::OAMSearch;
            mode_cycles = 0;
            scanline = 0;
            window_line_counter = 0;
            memory.write_io_raw(IO_LY, 0);
            rgba_buffer.fill(blank_rgba());
            frame_ready = true;
        }
        return;
    }
    
    if (lcd_off)
    {
        lcd_off = false;
        mode = PPUMode::OAMSearch;
        scanline = 0;
        mode_cycles = 4;
    }
    
    mode_cycles += cycles;

    switch (mode)
    {
        case PPUMode::OAMSearch:
            if (mode_cycles >= MODE_2_CYCLES)
            {
                mode_cycles -= MODE_2_CYCLES;
                scan_oam(memory);
                set_mode(PPUMode::Drawing, memory);
            }
            break;
            
        case PPUMode::Drawing:
            if (mode_cycles >= MODE_3_CYCLES)
            {
                mode_cycles -= MODE_3_CYCLES;
                render_scanline(memory);
                set_mode(PPUMode::HBlank, memory);
                hblank_started = true;
            }
            break;
            
        case PPUMode::HBlank:
            if (mode_cycles >= MODE_0_CYCLES)
            {
                mode_cycles -= MODE_0_CYCLES;
                scanline++;
                memory.write_io_raw(IO_LY, scanline);
                check_lyc(memory);
                
                if (scanline >= SCREEN_HEIGHT)
                {
                    // Enter V-Blank
                    set_mode(PPUMode::VBlank, memory);
                    request_interrupt(memory, INT_VBLANK);
                    frame_ready = true;
                }
                else
                {
                    set_mode(PPUMode::OAMSearch, memory);
                }
            }
            break;
            
        case PPUMode::VBlank:
            if (mode_cycles >= SCANLINE_CYCLES)
            {
                mode_cycles -= SCANLINE_CYCLES;
                scanline++;
                if (scanline >= SCANLINES_PER_FRAME)
                {
                    // Start new frame
                    scanline = 0;
                    window_line_counter = 0;
                    set_mode(PPUMode::OAMSearch, memory);
                }
                memory.write_io_raw(IO_LY, scanline);
                check_lyc(memory);
            }
            break;
    }
}

void PPU::render_scanline(Memory& memory)
{
    uint8_t lcdc = memory.read_io_raw(IO_LCDC);
    
    bool background_enabled = lcdc & LCDC_BG_ENABLE;
    bool window_enabled = lcdc & LCDC_WINDOW_ENABLE;
    // If BG is disabled, render white line
    if (!background_enabled && !(cgb_mode && !dmg_compat))
    {
        for (int x = 0; x < SCREEN_WIDTH; x++)
        {
            rgba_buffer[scanline * SCREEN_WIDTH + x] = blank_rgba(); // Lightest color
        }
        return;
    }
    
    uint8_t scy = memory.read_io_raw(IO_SCY);
    uint8_t scx = memory.read_io_raw(IO_SCX);
    // Background
    uint8_t bgp = memory.read_io_raw(IO_BGP);
    // Window 
    uint8_t wy = memory.read_io_raw(IO_WY);
    uint8_t wx = memory.read_io_raw(IO_WX);

    bool window_visible_this_line = window_enabled && (scanline >= wy);

    // Determine tile map and tile data addresses
    uint16_t tile_data_base = (lcdc & LCDC_TILE_DATA) ? TILE_DATA_BASE_UNSIGNED : TILE_DATA_BASE_SIGNED;
    bool signed_tile_ids = !(lcdc & LCDC_TILE_DATA);

    // determine tile maps
    uint16_t bg_tile_map = (lcdc & LCDC_BG_MAP) ? TILE_MAP_BASE_1 : TILE_MAP_BASE_0;
    uint16_t window_tile_map = (lcdc & LCDC_WINDOW_MAP) ? TILE_MAP_BASE_1 : TILE_MAP_BASE_0;

    bool window_rendered_this_line = false;
    
    TileBytes cached_tile_bytes = {0, 0};
    int cached_tile_x = -1;
    bool cached_was_window = false;

    int sprite_height = (lcdc & LCDC_OBJ_SIZE) ? SPRITE_HEIGHT_TALL : SPRITE_HEIGHT_NORMAL;
    for (int i = 0; i < visible_sprite_count; i++)
    {
        const Sprite& sprite = visible_sprites[i];
        int left = sprite.x - SPRITE_X_OFFSET;
        uint8_t palette = (sprite.attributes & SPRITE_PALETTE) ? memory.read_io_raw(IO_OBP1) : memory.read_io_raw(IO_OBP0);
        TileBytes row = fetch_sprite_row(sprite, sprite_height, memory);
        for (int px = std::max(0, left); px < std::min(SCREEN_WIDTH, left + TILE_SIZE_PX); px++)
        {
            if (sprite_line[px].present) continue;
            int pixel_x = px - left;
            if (sprite.attributes & SPRITE_FLIP_X) pixel_x = (TILE_SIZE_PX - 1) - pixel_x;
            int bit_pos = (TILE_SIZE_PX - 1) - pixel_x;
            uint8_t color_id = ((row.byte2 >> bit_pos) & 1) << 1 | ((row.byte1 >> bit_pos) & 1);
            if (color_id == 0) continue;
            
            uint32_t rgba;
            if (!cgb_mode)
                rgba = GB_PALETTE_RGBA32[(palette >> (color_id * 2)) & 3];
            else if (dmg_compat)
                rgba = obj_palette_rgba[((sprite.attributes & SPRITE_PALETTE) ? COLOURS_PER_PALETTE : 0) + ((palette >> (color_id * 2)) & 3)];
            else
                rgba = obj_palette_rgba[((sprite.attributes & CGB_ATTR_PALETTE_MASK) * COLOURS_PER_PALETTE) | color_id];
            sprite_line[px] = { rgba, sprite.attributes, true };
        }
    }

    // Render
    for (int x = 0; x < SCREEN_WIDTH; x++)
    {
        
        bool draw_window = window_visible_this_line && (x >= (wx - WINDOW_X_OFFSET));
        uint8_t pixel_x = draw_window ? x - (wx - WINDOW_X_OFFSET) : (x + scx) & 0xFF;
        uint8_t pixel_y = draw_window ? window_line_counter : (scanline + scy) & 0xFF;
        int tile_x = pixel_x / TILE_SIZE_PX;
        
        if (draw_window)
        {
            window_rendered_this_line = true;
        } 
        
        if (tile_x != cached_tile_x || draw_window != cached_was_window)
        {
            cached_tile_bytes = fetch_tile_row(pixel_x, pixel_y, draw_window ? window_tile_map : bg_tile_map, tile_data_base, signed_tile_ids, memory);
            cached_tile_x = tile_x;
            cached_was_window = draw_window;
        }

        int bit_pos = (cached_tile_bytes.attr & BG_ATTR_FLIP_X) ? (pixel_x % TILE_SIZE_PX) : (TILE_SIZE_PX - 1) - (pixel_x % TILE_SIZE_PX);
        uint8_t bg_color_id = ((cached_tile_bytes.byte2 >> bit_pos) & 1) << 1 | ((cached_tile_bytes.byte1 >> bit_pos) & 1);
        bool bg_attr_priority = cached_tile_bytes.attr & BG_ATTR_PRIORITY;
        uint8_t bg_color = (bgp >> (bg_color_id * 2)) & 0x03;
        
        uint32_t bg_rgba;
        if (!cgb_mode)
        {
            bg_rgba = GB_PALETTE_RGBA32[bg_color];
        }
        else if (dmg_compat)
        {
            bg_rgba = bg_palette_rgba[bg_color]; // BGP picks within BG palette 0
        }
        else
        {
            bg_rgba = bg_palette_rgba[((cached_tile_bytes.attr & CGB_ATTR_PALETTE_MASK) * COLOURS_PER_PALETTE) | bg_color_id];
        }
        
        bool     sprite_present = sprite_line[x].present;
        uint32_t sprite_rgba = sprite_line[x].rgba;
        uint8_t  sprite_attr = sprite_line[x].attributes;
        sprite_line[x].present = false; // reset for the next scanline

        uint32_t final_rgba;
        if (cgb_mode && !dmg_compat)
        {
            if (!sprite_present)
            {
                final_rgba = bg_rgba;
            }
            else if (!(lcdc & LCDC_BG_ENABLE))
            {
                final_rgba = sprite_rgba;
            }
            else if (!bg_attr_priority && !(sprite_attr & SPRITE_PRIORITY))
            {
                final_rgba = sprite_rgba;
            }
            else
            {
                final_rgba = (bg_color_id == 0) ? sprite_rgba : bg_rgba;
            }
                
        }
        else
        {
            if (!sprite_present)
            {
                final_rgba = bg_rgba;
            }
            else if (sprite_attr & SPRITE_PRIORITY)
            {
                final_rgba = bg_color_id == 0 ? sprite_rgba : bg_rgba;
            }
            else
            {
                final_rgba = sprite_rgba;
            }
        }
        

        rgba_buffer[scanline * SCREEN_WIDTH + x] = final_rgba;
    }

    if (window_rendered_this_line)
    {
        window_line_counter++;
    }
}

void PPU::set_mode(PPUMode new_mode, Memory& memory)
{
    mode = new_mode;
    
    uint8_t stat = memory.read_io_raw(IO_STAT);
    stat = (stat & ~STAT_MODE_MASK) | static_cast<uint8_t>(new_mode);
    memory.write_io_raw(IO_STAT, stat);
    
    // Request IO_STAT interrupt if enabled
    bool request_stat_int = false;
    switch (new_mode)
    {
        case PPUMode::HBlank:
            request_stat_int = stat & STAT_MODE0_INT;
            break;
        case PPUMode::VBlank:
            request_stat_int = stat & STAT_MODE1_INT;
            break;
        case PPUMode::OAMSearch:
            request_stat_int = stat & STAT_MODE2_INT;
            break;
        case PPUMode::Drawing:
            break;
    }
    
    if (request_stat_int)
    {
        request_interrupt(memory, INT_LCD_STAT);
    }
}

void PPU::request_interrupt(Memory& memory, uint8_t interrupt_bit)
{
    uint8_t if_reg = memory.read_io_raw(IO_IF);
    if_reg |= interrupt_bit;
    memory.write_io_raw(IO_IF, if_reg);
}

void PPU::check_lyc(Memory& memory)
{
    uint8_t lyc = memory.read_io_raw(IO_LYC);
    uint8_t stat = memory.read_io_raw(IO_STAT);
    if (scanline == lyc)
    {
        stat |= STAT_LYC_FLAG;
        if (stat & STAT_LYC_INT)
        {
            request_interrupt(memory, INT_LCD_STAT);
        }
    }
    else
    {
        stat &= ~STAT_LYC_FLAG;
    }
    memory.write_io_raw(IO_STAT, stat);
}

void PPU::scan_oam(Memory& memory)
{
    visible_sprite_count = 0;

    uint8_t lcdc = memory.read_io_raw(IO_LCDC);

    // If sprites are disabled, skip scanning OAM
    if (!(lcdc & LCDC_OBJ_ENABLE))
    {
        return; // Sprites are disabled
    }

    int sprite_height = (lcdc & LCDC_OBJ_SIZE) ? SPRITE_HEIGHT_TALL : SPRITE_HEIGHT_NORMAL;

    for (int i = 0; i < OAM_SPRITE_COUNT; i++)
    {
        // Each sprite takes 4 bytes in OAM
        uint16_t sprite_addr = OAM_BASE + (i * 4);

        // Read sprite attributes from OAM
        uint8_t y = memory.read_oam(sprite_addr);
        uint8_t x = memory.read_oam(sprite_addr + 1);
        uint8_t tile = memory.read_oam(sprite_addr + 2);
        uint8_t attributes = memory.read_oam(sprite_addr + 3);

        if (y == 0 || y >= SCREEN_HEIGHT + SPRITE_Y_OFFSET) continue; // Sprite is off-screen vertically

        int sprite_top = y - SPRITE_Y_OFFSET; // Adjust for sprite offset
        int sprite_bottom = sprite_top + sprite_height;

        if (scanline >= sprite_top && scanline < sprite_bottom)
        {
            visible_sprites[visible_sprite_count++] = {y, x, tile, attributes, static_cast<uint8_t>(i)};

            if (visible_sprite_count >= MAX_SPRITES_PER_LINE)
            {
                break; // Reached max sprites for this line
            }
        }
    }

    // DMG priority: lower X wins; ties broken by lower OAM index (already in order)
    bool dmg_priority = !cgb_mode || (memory.read_io_raw(IO_OPRI) & OPRI_DMG_PRIORITY);
    if (dmg_priority)
    {
        std::sort(visible_sprites.begin(), visible_sprites.begin() + visible_sprite_count,
            [](const Sprite& a, const Sprite& b) {
                if (a.x != b.x) return a.x < b.x;
                return a.oam_index < b.oam_index;
            });
    }
    
}

TileBytes PPU::fetch_sprite_row(const Sprite& sprite, int sprite_height, Memory& memory)
{
    uint8_t bank = (cgb_mode && !dmg_compat) ? ((sprite.attributes & CGB_ATTR_VRAM_BANK) ? 1 : 0) : 0;
    int pixel_y = scanline - (sprite.y - SPRITE_Y_OFFSET);
    if (sprite.attributes & SPRITE_FLIP_Y)
        pixel_y = (sprite_height - 1) - pixel_y;

    uint8_t tile_index = sprite.tile_index;
    if (sprite_height == SPRITE_HEIGHT_TALL)
    {
        if (pixel_y >= TILE_SIZE_PX) { tile_index = (sprite.tile_index & 0xFE) + 1; pixel_y -= TILE_SIZE_PX; }
        else                         { tile_index = sprite.tile_index & 0xFE; }
    }

    uint16_t tile_row_addr = ADDR_VRAM_START + tile_index * BYTES_PER_TILE + pixel_y * 2;
    return { memory.read_vram_bank(tile_row_addr, bank), memory.read_vram_bank(tile_row_addr + 1, bank) };
}

TileBytes PPU::fetch_tile_row(uint8_t pixel_x, uint8_t pixel_y, uint16_t tile_map_base, uint16_t tile_data_base, bool signed_tile_ids, Memory& memory)
{
    uint8_t tile_y = pixel_y / TILE_SIZE_PX;
    uint8_t tile_x = pixel_x / TILE_SIZE_PX;
    uint16_t tile_map_addr = tile_map_base + tile_y * TILE_MAP_COLS + tile_x;
    uint8_t attr = (cgb_mode && !dmg_compat) ? memory.read_vram_bank(tile_map_addr, 1) : 0;
    uint8_t bank = (attr & CGB_ATTR_VRAM_BANK) ? 1 : 0;
    uint8_t tile_id = memory.read_vram(tile_map_addr);
    
    // Get tile data address
    uint16_t tile_addr;
    if (signed_tile_ids)
    {
        int8_t signed_id = static_cast<int8_t>(tile_id);
        tile_addr = tile_data_base + (signed_id + SIGNED_TILE_ID_BIAS) * BYTES_PER_TILE;
    }
    else
    {
        tile_addr = tile_data_base + tile_id * BYTES_PER_TILE;
    }
    
    // Get pixel within tile
    uint8_t tile_pixel_y = pixel_y % TILE_SIZE_PX;
    if (attr & BG_ATTR_FLIP_Y)
    {
        tile_pixel_y = (TILE_SIZE_PX - 1) - tile_pixel_y; // Flip Y within the tile
    }
    
    // Each tile row is 2 bytes
    uint16_t tile_row_addr = tile_addr + tile_pixel_y * 2;
    TileBytes row_bytes;
    row_bytes.byte1 = memory.read_vram_bank(tile_row_addr, bank);
    row_bytes.byte2 = memory.read_vram_bank(tile_row_addr + 1, bank);

    row_bytes.attr = attr;
    
    return row_bytes;
}

int PPU::current_oam_row() const
{
    if (lcd_off || mode != PPUMode::OAMSearch) return -1;
    int row = mode_cycles / 4; // Each OAM row takes 4 cycles
    return row < OAM_ROWS ? row : -1;
}

// OAM corruption helpers. OAM is 20 rows of 4 16-bit words; the bug mixes a row with the previous one.
static uint16_t oam_word(const Memory& memory, int row, int word)
{
    int i = row * 8 + word * 2;
    return static_cast<uint16_t>(memory.oam[i]) | (static_cast<uint16_t>(memory.oam[i + 1]) << 8);
}

static void set_oam_word(Memory& memory, int row, int word, uint16_t value)
{
    int i = row * 8 + word * 2;
    memory.oam[i] = static_cast<uint8_t>(value & 0xFF);
    memory.oam[i + 1] = static_cast<uint8_t>((value >> 8) & 0xFF);
}

static void copy_oam_tail(Memory& memory, int dst, int src)
{
    std::memcpy(memory.oam + dst * 8 + 2, memory.oam + src * 8 + 2, 6);
}

static void copy_oam_row(Memory& memory, int dst, int src)
{
    std::memcpy(memory.oam + dst * 8, memory.oam + src * 8, 8);
}

static void write_corruption(Memory& memory, int row)
{
    if (row <= 0) return; // No previous row to copy from
    uint16_t a = oam_word(memory, row, 0);
    uint16_t b = oam_word(memory, row - 1, 0);
    uint16_t c = oam_word(memory, row - 1, 2);

    set_oam_word(memory, row, 0, static_cast<uint16_t>(((a ^ c) & (b ^ c)) ^ c));
    copy_oam_tail(memory, row, row - 1);
}

static void read_corruption(Memory& memory, int row)
{
    if (row <= 0) return; // No previous row to copy from
    uint16_t a = oam_word(memory, row, 0);
    uint16_t b = oam_word(memory, row - 1, 0);
    uint16_t c = oam_word(memory, row - 1, 2);

    set_oam_word(memory, row, 0, static_cast<uint16_t>(b | (a & c)));
    copy_oam_tail(memory, row, row - 1);
}

static void read_incdec_corruption(Memory& memory, int row)
{
    if (row >= 4 && row < OAM_ROWS - 1)
    {
        uint16_t a = oam_word(memory, row - 2, 0);
        uint16_t b = oam_word(memory, row - 1, 0);
        uint16_t c = oam_word(memory, row, 0);
        uint16_t d = oam_word(memory, row - 1, 2);
        set_oam_word(memory, row - 1, 0, static_cast<uint16_t>((b & (a | c | d)) | (a & c & d)));
        copy_oam_row(memory, row,     row - 1);
        copy_oam_row(memory, row - 2, row - 1);
    }
    read_corruption(memory, row); // applied regardless of the above
}

void PPU::corrupt_oam(Memory& memory, OamCorruption type)
{
    int row = current_oam_row();
    if (row < 0) return; // Not in OAM search mode

    switch (type)
    {
        case OamCorruption::Read: read_corruption(memory, row); break;
        case OamCorruption::Write: write_corruption(memory, row); break;
        case OamCorruption::ReadIncDec:  read_incdec_corruption(memory, row); break;
    }
}

uint32_t PPU::cgb_color_to_rgba(uint16_t rgb555) const
{
    uint8_t r5 = rgb555 & RGB555_CHANNEL_MASK;
    uint8_t g5 = (rgb555 >> 5) & RGB555_CHANNEL_MASK;
    uint8_t b5 = (rgb555 >> 10) & RGB555_CHANNEL_MASK;
    
    uint8_t r;
    uint8_t g;
    uint8_t b;

    if (color_correction)
    {
        // Approximates the CGB LCD, whose pigments bleed into each other. Each channel's weights
        // scale to 8x, the same scale as the plain path below.
        r = (r5 * 13 + g5 * 2 + b5) >> 1;
        g = (g5 * 3 + b5) << 1;
        b = (r5 * 3 + g5 * 2 + b5 * 11) >> 1;
    }
    else
    {
        r = r5 << 3;
        g = g5 << 3;
        b = b5 << 3;
    }
    return pack_rgba32(r, g, b);
}

uint32_t PPU::blank_rgba() const
{
    return cgb_mode ? cgb_color_to_rgba(CGB_WHITE_RGB555) : GB_PALETTE_RGBA32[0];
}

void PPU::update_palette_color(bool obj, int colour, uint16_t rgb555)
{
    if (obj)
    {
        obj_palette_rgba[colour] = cgb_color_to_rgba(rgb555);
    }
    else
    {
        bg_palette_rgba[colour] = cgb_color_to_rgba(rgb555);
    }
}

void PPU::rebuild_palette_cache(const Memory& memory)
{
    for (int i = 0; i < CRAM_COLOURS; i++)
    {
        uint16_t bg_color = memory.bg_palette_ram[i * CRAM_COLOUR_BYTES] | memory.bg_palette_ram[i * CRAM_COLOUR_BYTES + 1] << 8;
        uint16_t obj_color = memory.obj_palette_ram[i * CRAM_COLOUR_BYTES] | memory.obj_palette_ram[i * CRAM_COLOUR_BYTES + 1] << 8;
        update_palette_color(false, i, bg_color);
        update_palette_color(true, i, obj_color);
    }
}
