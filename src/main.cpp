#include <cstdio>
#include <cstring>
#include <cstdarg>
#include <cstdlib>
#include <strings.h>
#include <cmath>
#include <cctype>
#include <memory>
#include <new>
#include <pico/rand.h>

#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "hardware/vreg.h"
#include "hardware/watchdog.h"
#include "hardware/clocks.h"
#include <hardware/sync.h>
#include <hardware/flash.h>
#if PICO_RP2350
#include <hardware/structs/qmi.h>
#include "pico/bootrom.h"
#endif

#include "main.h"
#include "psram.h"
#include "game_genie.h"
#include "activity_led.h"
#include "clocks.h"
#include "nes_master_palettes.h"

#include <InfoNES.h>
#include <InfoNES_System.h>
#include <InfoNES_pAPU.h>

#include "InfoNES_Mapper.h"

#include "graphics.h"

#include "audio.h"
#include "ff.h"
#include "nespad.h"
#include "browser_api.h"
#include "resident_services.h"
#include "resident_keyboard.h"
#include "launcher_client.h"
#include "resident_high.h"
#if CH_EMBEDDED_RESIDENT
#include <pico/runtime_init.h>
#include "resident_activate_hw.h"
#include "resident_direct_boot.h"
#endif
#include "ui/ui_input.h"
#include "ui/ui_widgets.h"

#pragma GCC optimize("Ofast")

#define HOME_DIR (char*)"\\NES"
#define CONFIG_DIR "/.config/nes"

extern "C" const uint8_t __flash_binary_end[];
extern "C" char __flash_binary_start;

/* pico-launcher: the Resident that started this image (if any) owns the
   firmware flash; a .uf2 chosen in the browser is handed over to it. */
static ch_launcher_owner_t launcher_owner;
#if CH_EMBEDDED_RESIDENT
extern "C" const uint32_t __vectors[];
extern "C" void ch_application_menu_entry(void);
static ch_install_result_t launcher_install_result = CH_INSTALL_DENIED;
static bool launcher_install_failed; // reported by the browser
#if PICO_RP2040
/* RP2040 has no ROM boot record: direct is this image's own SDK BOOT2 in
   sector zero (an installed Resident's BOOT2 vectors to 0x10FC0100). */
static bool nes_direct_boot(const uint8_t *low = (const uint8_t *)XIP_BASE) {
    return ch_direct_boot_matches_p1((uintptr_t)&__flash_binary_start, (uintptr_t)__vectors,
        low, (uintptr_t)__ch_resident_bundle_start__,
        (uintptr_t)&ch_application_menu_entry);
}
#else
static boot_info_t launcher_boot_info;
static bool launcher_boot_info_valid;

// Capture the ROM's original boot route before SDK bootrom reset or any
// emulator initialization. No flash write or high-XIP probe at this stage.
static void nes_capture_boot_info() {
    launcher_boot_info_valid = rom_get_boot_info(&launcher_boot_info);
}
PICO_RUNTIME_INIT_FUNC_RUNTIME(nes_capture_boot_info, "00040");

static bool nes_direct_boot(const uint8_t *low = (const uint8_t *)__vectors) {
    return ch_direct_boot_matches(launcher_boot_info_valid, launcher_boot_info.boot_type,
        launcher_boot_info.partition, launcher_boot_info.tbyb_and_update_info,
        launcher_boot_info.reboot_params[0], (uintptr_t)&__flash_binary_start,
        (uintptr_t)__vectors, low,
        (uintptr_t)__ch_resident_bundle_start__, (uintptr_t)&ch_application_menu_entry);
}
#endif

/* The Resident stays in this image. When another firmware is chosen in the
   browser, it leaves an order and resets; here, before anything else uses the
   flash, the Resident is copied to the top and gets control to flash the UF2.
   What is already there is identified first (nes_browser_firmware() asks). */
static void nes_run_install_order() {
    const ch_install_order_t order = ch_launcher_take_install();
    if (!order.pending) return;
    launcher_install_failed = true; // success never returns
    if (launcher_owner.command || !nes_direct_boot()) return;
#if PICO_RP2040
    /* One internal SRAM sector: the frame buffer, not used yet (the video
       starts later); the RP2040 heap has no 4 KiB to spare. */
    extern uint8_t SCREEN[][256];
    auto *sector = (uint32_t *)&SCREEN[0][0];
#else
    // One temporary internal SRAM sector, not the core0 stack.
    auto *sector = (uint32_t *)malloc(CH_BUNDLE_SECTOR_SIZE);
    if (!sector) {
        launcher_install_result = CH_INSTALL_INVALID;
        return;
    }
#endif
    launcher_install_result = ch_resident_activate_request(CH_INSTALL_DIRECT,
        __vectors[1], CH_EMBEDDED_PROFILE, CH_EMBEDDED_VIDEO, CH_EMBEDDED_FLAGS, sector,
        order.overwrite_unknown, &order.hash);
#if !PICO_RP2040
    free(sector);
#endif
}
#endif

/* The cartridge in flash: one sector with its path, then the iNES image.
   At 1 MiB as before (the cartridge of the previous firmware stays), or
   after a larger firmware image. */
static uint32_t flash_target_offset() {
    const uint32_t end = ((((uintptr_t)__flash_binary_end - XIP_BASE) / FLASH_SECTOR_SIZE) + 4) * FLASH_SECTOR_SIZE;
    return end > 1024u * 1024u ? end : 1024u * 1024u;
}
#define FLASH_TARGET_OFFSET flash_target_offset()

/* Flash retains the last cartridge across power cycles.  A ROM loaded into
 * QSPI PSRAM replaces these pointers only until the next hardware reset. */
static char psram_rom_filename[256];
const char* rom_filename = nullptr;
const uint8_t* rom = nullptr;

/* The flash copy names a cartridge only with a plain NUL-terminated path */
static bool flash_rom_valid() {
    const char *name = (const char *)(XIP_BASE + FLASH_TARGET_OFFSET);
    if (name[0] != '\\' && name[0] != '/') return false;
    for (unsigned i = 1; i < 256; ++i) {
        if (!name[i]) return true;
        if ((uint8_t)name[i] < 0x20 || (uint8_t)name[i] == 0xff) return false;
    }
    return false;
}

static bool game_loaded = false;      // a cartridge is in flash/PSRAM
static bool rom_image_damaged = false; // a failed flash write left a partial ROM
static uint32_t game_load_generation = 0;
static char rom_dir[256];              // the directory of the loaded cartridge (main: \NES)
static char rom_name[80] = "";         // its file name

enum menu_type_e {
    NONE,
    INT,
    TEXT,
    ARRAY,
    SAVE,
    LOAD,
    RETURN,
    ROM_SELECT,
    START_RECORD,
    PLAY_RECORD,
    START_DEMO,
    CLOCKS,
    GAME_INI,
    UNLINK_ALL,
    HARD_RESET,
    CHEATS
};

struct semaphore vga_start_semaphore;
// set by the render core once text/graphics buffers are attached to the video driver
static volatile bool render_ready = false;
alignas(8) uint8_t SCREEN[NES_DISP_HEIGHT][NES_DISP_WIDTH]; // 61440 bytes
#if PICO_RP2350
// the buffer the game draws in ("Double buffer", see picture_ready())
static uint8_t (*screen_draw)[NES_DISP_WIDTH] = SCREEN;
#else
#define screen_draw SCREEN
#endif
uint16_t linebuffer[256] __aligned(4);

SETTINGS settings = {
    .version = 5,
    .show_fps = false,
    .flash_line = true,
    .flash_frame = true,
    .palette = RGB333,
    .snd_vol = 4,
    .player_1_input = COMBINED,
    .player_2_input = GAMEPAD1,
    .nes_palette = 0,
    .swap_ab = false,
    .inversion = false,
    .tv_system = 0,
    .tv_color = true,
    .nes_timing = 0,
    .tv_shift_lines = 0,
    .tv_shift_half_frame = 1,
    .demo_duration = 0,
    .demo_name = 1,
    .demo_timer = 1,
    .custom_base = 0,
    .custom_hue = 0,
    .custom_sat = 100,
    .overscan = 0,
    .double_buffer = 1,
    .tv_left = 0
};

/* Ctrl+Alt+Del, Ctrl+Home, Hard Reset and the UF2 handoff take the same
 * route.  Drop clk_sys before VREG; release QMI CS1 first so PSRAM does not
 * remain in QPI mode across reset. */
extern "C" void __no_inline_not_in_flash_func(nes_safe_reset)(void) {
    watchdog_enable(100, true); // failsafe in case QMI/clock transition stalls
#if PICO_RP2350
    save_and_disable_interrupts();
    nes_psram_prepare_reset();
    set_sys_clock_khz(150000, false);
    vreg_set_voltage(VREG_VOLTAGE_1_10);
    sleep_ms(10);
#else
    save_and_disable_interrupts();
    set_sys_clock_khz(125000, false);
#endif
    watchdog_reboot(0, 0, 10);
    while (true) tight_loop_contents();
}

/* RAM is short on RP2040: one file object, one file info and one path for
   the loader, the settings, the states, Demo and the menu.  They are used one
   after another, never nested (and static: the menu runs on InfoNES' deep
   stack). */
static FIL nes_file;
static FILINFO nes_info;
static char nes_path[512];

/* Common owns the one FATFS volume and keeps it mounted */
static inline FRESULT sd_mount() { return ch_services_sd_mount() ? FR_OK : FR_NOT_READY; }

#define CLOCKS_RESET_MAGIC 0x4B4C4352u
static volatile uint32_t __uninitialized_ram(clocks_reset_magic);

i2s_config_t i2s_config;

char fps_text[3] = { "0" };
int start_time;
int frames;

const BYTE NesPalette[64] = {
    0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f,
    0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x1b, 0x1c, 0x1d, 0x1e, 0x1f,
    0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x2b, 0x2c, 0x2d, 0x2e, 0x2f,
    0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x3b, 0x3c, 0x3d, 0x3e, 0x3f
};

const int __not_in_flash_func(NesPalette888)[] = {
    /**/
    RGB888(0x7c, 0x7c, 0x7c),
    RGB888(0x00, 0x00, 0xfc),
    RGB888(0x00, 0x00, 0xbc),
    RGB888(0x44, 0x28, 0xbc),

    RGB888(0x94, 0x00, 0x84),
    RGB888(0xa8, 0x00, 0x20),
    RGB888(0xa8, 0x10, 0x00),
    RGB888(0x88, 0x14, 0x00),

    RGB888(0x50, 0x30, 0x00),
    RGB888(0x00, 0x78, 0x00),
    RGB888(0x00, 0x68, 0x00),
    RGB888(0x00, 0x58, 0x00),

    RGB888(0x00, 0x40, 0x58),
    RGB888(0x00, 0x00, 0x00),
    RGB888(0x00, 0x00, 0x00),
    RGB888(0x00, 0x00, 0x00),

    RGB888(0xbc, 0xbc, 0xbc),
    RGB888(0x00, 0x78, 0xf8),
    RGB888(0x00, 0x58, 0xf8),
    RGB888(0x68, 0x44, 0xfc),

    RGB888(0xd8, 0x00, 0xcc),
    RGB888(0xe4, 0x00, 0x58),
    RGB888(0xf8, 0x38, 0x00),
    RGB888(0xe4, 0x5c, 0x10),

    RGB888(0xac, 0x7c, 0x00),
    RGB888(0x00, 0xb8, 0x00),
    RGB888(0x00, 0xa8, 0x00),
    RGB888(0x00, 0xa8, 0x44),

    RGB888(0x00, 0x88, 0x88),
    RGB888(0x00, 0x00, 0x00),
    RGB888(0x00, 0x00, 0x00),
    RGB888(0x00, 0x00, 0x00),

    RGB888(0xf8, 0xf8, 0xf8),
    RGB888(0x3c, 0xbc, 0xfc),
    RGB888(0x68, 0x88, 0xfc),
    RGB888(0x98, 0x78, 0xf8),

    RGB888(0xf8, 0x78, 0xf8),
    RGB888(0xf8, 0x58, 0x98),
    RGB888(0xf8, 0x78, 0x58),
    RGB888(0xfc, 0xa0, 0x44),

    RGB888(0xf8, 0xb8, 0x00),
    RGB888(0xb8, 0xf8, 0x18),
    RGB888(0x58, 0xd8, 0x54),
    RGB888(0x58, 0xf8, 0x98),

    RGB888(0x00, 0xe8, 0xd8),
    RGB888(0x78, 0x78, 0x78),
    RGB888(0x00, 0x00, 0x00),
    RGB888(0x00, 0x00, 0x00),

    RGB888(0xfc, 0xfc, 0xfc),
    RGB888(0xa4, 0xe4, 0xfc),
    RGB888(0xb8, 0xb8, 0xf8),
    RGB888(0xd8, 0xb8, 0xf8),

    RGB888(0xf8, 0xb8, 0xf8),
    RGB888(0xf8, 0xa4, 0xc0),
    RGB888(0xf0, 0xd0, 0xb0),
    RGB888(0xfc, 0xe0, 0xa8),

    RGB888(0xf8, 0xd8, 0x78),
    RGB888(0xd8, 0xf8, 0x78),
    RGB888(0xb8, 0xf8, 0xb8),
    RGB888(0xb8, 0xf8, 0xd8),

    RGB888(0x00, 0xfc, 0xfc),
    RGB888(0xf8, 0xd8, 0xf8),
    RGB888(0x00, 0x00, 0x00),
    RGB888(0x00, 0x00, 0x00),
    /**/
    /* Matthew Conte's Palette */
    /**/
    RGB888(0x80, 0x80, 0x80),
    RGB888(0x00, 0x00, 0xbb),
    RGB888(0x37, 0x00, 0xbf),
    RGB888(0x84, 0x00, 0xa6),
    RGB888(0xbb, 0x00, 0x6a),
    RGB888(0xb7, 0x00, 0x1e),
    RGB888(0xb3, 0x00, 0x00),
    RGB888(0x91, 0x26, 0x00),
    RGB888(0x7b, 0x2b, 0x00),
    RGB888(0x00, 0x3e, 0x00),
    RGB888(0x00, 0x48, 0x0d),
    RGB888(0x00, 0x3c, 0x22),
    RGB888(0x00, 0x2f, 0x66),
    RGB888(0x00, 0x00, 0x00),
    RGB888(0x05, 0x05, 0x05),
    RGB888(0x05, 0x05, 0x05),
    RGB888(0xc8, 0xc8, 0xc8),
    RGB888(0x00, 0x59, 0xff),
    RGB888(0x44, 0x3c, 0xff),
    RGB888(0xb7, 0x33, 0xcc),
    RGB888(0xff, 0x33, 0xaa),
    RGB888(0xff, 0x37, 0x5e),
    RGB888(0xff, 0x37, 0x1a),
    RGB888(0xd5, 0x4b, 0x00),
    RGB888(0xc4, 0x62, 0x00),
    RGB888(0x3c, 0x7b, 0x00),
    RGB888(0x1e, 0x84, 0x15),
    RGB888(0x00, 0x95, 0x66),
    RGB888(0x00, 0x84, 0xc4),
    RGB888(0x11, 0x11, 0x11),
    RGB888(0x09, 0x09, 0x09),
    RGB888(0x09, 0x09, 0x09),
    RGB888(0xff, 0xff, 0xff),
    RGB888(0x00, 0x95, 0xff),
    RGB888(0x6f, 0x84, 0xff),
    RGB888(0xd5, 0x6f, 0xff),
    RGB888(0xff, 0x77, 0xcc),
    RGB888(0xff, 0x6f, 0x99),
    RGB888(0xff, 0x7b, 0x59),
    RGB888(0xff, 0x91, 0x5f),
    RGB888(0xff, 0xa2, 0x33),
    RGB888(0xa6, 0xbf, 0x00),
    RGB888(0x51, 0xd9, 0x6a),
    RGB888(0x4d, 0xd5, 0xae),
    RGB888(0x00, 0xd9, 0xff),
    RGB888(0x66, 0x66, 0x66),
    RGB888(0x0d, 0x0d, 0x0d),
    RGB888(0x0d, 0x0d, 0x0d),
    RGB888(0xff, 0xff, 0xff),
    RGB888(0x84, 0xbf, 0xff),
    RGB888(0xbb, 0xbb, 0xff),
    RGB888(0xd0, 0xbb, 0xff),
    RGB888(0xff, 0xbf, 0xea),
    RGB888(0xff, 0xbf, 0xcc),
    RGB888(0xff, 0xc4, 0xb7),
    RGB888(0xff, 0xcc, 0xae),
    RGB888(0xff, 0xd9, 0xa2),
    RGB888(0xcc, 0xe1, 0x99),
    RGB888(0xae, 0xee, 0xb7),
    RGB888(0xaa, 0xf7, 0xee),
    RGB888(0xb3, 0xee, 0xff),
    RGB888(0xdd, 0xdd, 0xdd),
    RGB888(0x11, 0x11, 0x11),
    RGB888(0x11, 0x11, 0x11),
    /**/
};

/* The palettes of the menu: Default and Colorful (pico-nes), the Mesen set
   (nes_master_palettes.h), then CUSTOM: a base palette with its hue turned
   and its saturation scaled, luma kept (YIQ), so a game stays readable. */
#define NES_PALETTES (2 + NES_EXTRA_PALETTES)
#define NES_PALETTE_CUSTOM NES_PALETTES

static uint32_t nes_base_color(const uint8_t pal, const uint8_t i) {
    if (pal < 2) return (uint32_t)NesPalette888[i + 64 * pal];
    if (pal < NES_PALETTES) return nes_extra_palettes[pal - 2][i];
    return (uint32_t)NesPalette888[i];
}

static uint32_t nes_turn_color(const uint32_t c, const uint16_t hue, const uint8_t sat) {
    if (hue == 0 && sat == 100) return c;
    const float r = (float)((c >> 16) & 0xff), g = (float)((c >> 8) & 0xff), b = (float)(c & 0xff);
    const float y = 0.299f * r + 0.587f * g + 0.114f * b;
    float i = 0.596f * r - 0.274f * g - 0.322f * b;
    float q = 0.211f * r - 0.523f * g + 0.312f * b;
    const float a = (float)hue * 3.14159265f / 180.0f, s = (float)sat / 100.0f;
    const float ca = cosf(a) * s, sa = sinf(a) * s;
    const float i2 = i * ca - q * sa, q2 = i * sa + q * ca;
    i = i2; q = q2;
    const float rgb[3] = { y + 0.956f * i + 0.621f * q, y - 0.272f * i - 0.647f * q,
                           y - 1.106f * i + 1.703f * q };
    uint32_t out = 0;
    for (float v : rgb) {
        const int n = (int)(v + 0.5f);
        out = (out << 8) | (uint32_t)(n < 0 ? 0 : n > 255 ? 255 : n);
    }
    return out;
}

/* F6: a random turn of the palette in use, shown only (nothing saved or
   linked, the menu's palette is kept); a new game or palette ends it. */
static bool palette_temp_active = false;
static uint16_t palette_temp_hue = 0;
static uint8_t palette_temp_sat = 100;

void updatePalette(PALETTES palette) {
    uint8_t base = settings.nes_palette;
    uint16_t hue = 0;
    uint8_t sat = 100;
    if (base >= NES_PALETTE_CUSTOM) {
        base = settings.custom_base < NES_PALETTES ? settings.custom_base : 0;
        hue = settings.custom_hue;
        sat = settings.custom_sat;
    }
    if (palette_temp_active) {
        hue = palette_temp_hue;
        sat = palette_temp_sat;
    }
    // VGA RGB222 explicitly reduces the NES palette to the resistor DAC levels.
    // HDMI, composite TV and TFT must always receive unquantized RGB888.
    bool vga_rgb222 = false;
#ifdef VGA
    vga_rgb222 = SELECT_VGA && palette != RGB333;
#endif
    for (uint8_t i = 0; i < 64; i++) {
        const uint32_t c = nes_turn_color(nes_base_color(base, i), hue, sat);
        if (!vga_rgb222) {
            graphics_set_palette(i, c);
        }
        else {
            uint8_t r = (c >> (16 + 6)) & 0x3;
            uint8_t g = (c >> (8 + 6)) & 0x3;
            uint8_t b = (c >> (0 + 6)) & 0x3;
            r *= 42 * 2;
            g *= 42 * 2;
            b *= 42 * 2;
            graphics_set_palette(i, RGB888(r, g, b));
        }
    }
}

static void palette_random_turn(uint16_t &hue, uint8_t &sat) {
    hue = (uint16_t)(30 + get_rand_32() % 300);  // a visible turn
    sat = (uint8_t)(70 + get_rand_32() % 71);    // 70..140 %
}

struct input_bits_t {
    bool a: true;
    bool b: true;
    bool select: true;
    bool start: true;
    bool right: true;
    bool left: true;
    bool up: true;
    bool down: true;
    input_bits_t operator |(const input_bits_t& o) {
        input_bits_t res = {
            a      || o.a,
            b      || o.b,
            select || o.select,
            start  || o.start,
            right  || o.right,
            left   || o.left,
            up     || o.up,
            down   || o.down
        };
        return res;
    }
};

input_bits_t keyboard_bits = { false, false, false, false, false, false, false, false };
input_bits_t gamepad1_bits = { false, false, false, false, false, false, false, false };
static input_bits_t gamepad2_bits = { false, false, false, false, false, false, false, false };

static bool cheats_available = false;
static GameGenie::LoadResult cheat_load_result = GameGenie::LoadResult::Missing;
static volatile bool kbd_gg_mode = false;
static volatile int kbd_gg_key = -1;

void nespad_tick() {
    ch_services_gamepad_poll(); // NES/SNES pads, I2C joysticks, USB pads (Common)

    gamepad1_bits.a = settings.swap_ab ? (nespad_state & DPAD_B) != 0 : (nespad_state & DPAD_A) != 0;
    gamepad1_bits.b = settings.swap_ab ? (nespad_state & DPAD_A) != 0 : (nespad_state & DPAD_B) != 0;
    gamepad1_bits.select = (nespad_state & DPAD_SELECT) != 0;
    gamepad1_bits.start = (nespad_state & DPAD_START) != 0;
    gamepad1_bits.up = (nespad_state & DPAD_UP) != 0;
    gamepad1_bits.down = (nespad_state & DPAD_DOWN) != 0;
    gamepad1_bits.left = (nespad_state & DPAD_LEFT) != 0;
    gamepad1_bits.right = (nespad_state & DPAD_RIGHT) != 0;

    // second
    gamepad2_bits.a = settings.swap_ab ? (nespad_state2 & DPAD_B) != 0 : (nespad_state2 & DPAD_A) != 0;
    gamepad2_bits.b = settings.swap_ab ? (nespad_state2 & DPAD_A) != 0 : (nespad_state2 & DPAD_B) != 0;
    gamepad2_bits.select = (nespad_state2 & DPAD_SELECT) != 0;
    gamepad2_bits.start = (nespad_state2 & DPAD_START) != 0;
    gamepad2_bits.up = (nespad_state2 & DPAD_UP) != 0;
    gamepad2_bits.down = (nespad_state2 & DPAD_DOWN) != 0;
    gamepad2_bits.left = (nespad_state2 & DPAD_LEFT) != 0;
    gamepad2_bits.right = (nespad_state2 & DPAD_RIGHT) != 0;
}

static bool isInReport(hid_keyboard_report_t const* report, const unsigned char keycode) {
    for (unsigned char i: report->keycode) {
        if (i == keycode) {
            return true;
        }
    }
    return false;
}

static bool key_pressed(hid_keyboard_report_t const* report, hid_keyboard_report_t const* prev,
                        const unsigned char keycode) {
    return isInReport(report, keycode) && (!prev || !isInReport(prev, keycode));
}

extern "C" {
    volatile bool altPressed = false;
    volatile bool ctrlPressed = false;
    volatile uint8_t fxPressedV = 0; // 1..8 save slot, FX_LOAD | 1..8 load slot
}

static volatile bool palette_random_requested = false;         // F6
static volatile bool palette_random_persist_requested = false; // F7
static volatile bool palette_save_requested = false;           // F8
static volatile bool palette_default_requested = false;        // F9
static volatile bool filebrowser_toggle_requested = false;     // F10
static volatile bool browser_active = false;

/* Called by Common's keyboard poll (core1 loop, not an IRQ): from flash, it
   took 5.8 KB of RP2040 RAM as __not_in_flash_func. */
void process_kbd_report(hid_keyboard_report_t const* report,
                        hid_keyboard_report_t const* prev_report) {
    altPressed = (report->modifier & (KEYBOARD_MODIFIER_LEFTALT | KEYBOARD_MODIFIER_RIGHTALT)) != 0;
    ctrlPressed = (report->modifier & (KEYBOARD_MODIFIER_LEFTCTRL | KEYBOARD_MODIFIER_RIGHTCTRL)) != 0;
    const bool reset_clocks = ctrlPressed && !altPressed && isInReport(report, HID_KEY_HOME);
    if (reset_clocks || (altPressed && ctrlPressed && isInReport(report, HID_KEY_DELETE))) {
        if (reset_clocks) {
            clocks_reset_magic = CLOCKS_RESET_MAGIC;
            __dmb();
        }
        nes_safe_reset();
    }
    if (kbd_gg_mode) {
        // Letter keys overlap normal controller bindings (A, S, Z, X, O, P).
        // Do not let typing a Game Genie code move or close the editor.
        keyboard_bits.start = isInReport(report, HID_KEY_ENTER) || isInReport(report, HID_KEY_KEYPAD_ENTER);
        keyboard_bits.select = isInReport(report, HID_KEY_BACKSPACE) || isInReport(report, HID_KEY_KEYPAD_ADD);
        keyboard_bits.b = isInReport(report, HID_KEY_ESCAPE);
        keyboard_bits.a = false;
        keyboard_bits.up = isInReport(report, HID_KEY_ARROW_UP);
        keyboard_bits.down = isInReport(report, HID_KEY_ARROW_DOWN);
        keyboard_bits.left = isInReport(report, HID_KEY_ARROW_LEFT);
        keyboard_bits.right = isInReport(report, HID_KEY_ARROW_RIGHT);
        for (unsigned char key : report->keycode) {
            if (key >= HID_KEY_A && key <= HID_KEY_Z &&
                (!prev_report || !isInReport(prev_report, key))) {
                kbd_gg_key = 'A' + key - HID_KEY_A;
                break;
            }
        }
        return;
    }
    keyboard_bits.start = isInReport(report, HID_KEY_ENTER) || isInReport(report, HID_KEY_KEYPAD_ENTER);
    keyboard_bits.select = isInReport(report, HID_KEY_BACKSPACE) || isInReport(report, HID_KEY_ESCAPE) || isInReport(report, HID_KEY_KEYPAD_ADD);
    // P is "Play recording" in the browser of Common
    const bool key_o = isInReport(report, HID_KEY_O);
    const bool key_p = !browser_active && isInReport(report, HID_KEY_P);
    if (settings.swap_ab) {
        keyboard_bits.b = isInReport(report, HID_KEY_Z) || key_o || isInReport(report, HID_KEY_KEYPAD_0);
        keyboard_bits.a = isInReport(report, HID_KEY_X) || key_p || isInReport(report, HID_KEY_KEYPAD_DECIMAL);
    } else {
        keyboard_bits.a = isInReport(report, HID_KEY_Z) || key_o || isInReport(report, HID_KEY_KEYPAD_0);
        keyboard_bits.b = isInReport(report, HID_KEY_X) || key_p || isInReport(report, HID_KEY_KEYPAD_DECIMAL);
    }

    bool b7 = isInReport(report, HID_KEY_KEYPAD_7);
    bool b9 = isInReport(report, HID_KEY_KEYPAD_9);
    bool b1 = isInReport(report, HID_KEY_KEYPAD_1);
    bool b3 = isInReport(report, HID_KEY_KEYPAD_3);

    keyboard_bits.up = b7 || b9 || isInReport(report, HID_KEY_ARROW_UP) || isInReport(report, HID_KEY_W) || isInReport(report, HID_KEY_KEYPAD_8);
    keyboard_bits.down = b1 || b3 || isInReport(report, HID_KEY_ARROW_DOWN) || isInReport(report, HID_KEY_S) || isInReport(report, HID_KEY_KEYPAD_2) || isInReport(report, HID_KEY_KEYPAD_5);
    keyboard_bits.left = b7 || b1 || isInReport(report, HID_KEY_ARROW_LEFT) || isInReport(report, HID_KEY_A) || isInReport(report, HID_KEY_KEYPAD_4);
    keyboard_bits.right = b9 || b3 || isInReport(report, HID_KEY_ARROW_RIGHT)  || isInReport(report, HID_KEY_D) || isInReport(report, HID_KEY_KEYPAD_6);

    if (browser_active) { // the browser of Common has its own keys
        fxPressedV = 0;
        return;
    }
    if (ctrlPressed || altPressed) {
        // Ctrl/Alt + F1..F8: one event per F-key press (not repeated while held).
        // Bit 7 marks load (Alt); the event is consumed by InfoNES_PadState().
        for (uint8_t n = 1; n <= 8; ++n) {
            const uint8_t key = HID_KEY_F1 + n - 1;
            if (key_pressed(report, prev_report, key)) {
                fxPressedV = (uint8_t)(altPressed ? (FX_LOAD | n) : n);
                break;
            }
        }
    } else {
        if (key_pressed(report, prev_report, HID_KEY_F6)) palette_random_requested = true;
        if (key_pressed(report, prev_report, HID_KEY_F7)) palette_random_persist_requested = true;
        if (key_pressed(report, prev_report, HID_KEY_F8)) palette_save_requested = true;
        if (key_pressed(report, prev_report, HID_KEY_F9)) palette_default_requested = true;
    }
    if (key_pressed(report, prev_report, HID_KEY_F10)) filebrowser_toggle_requested = true;
}

inline bool checkNESMagic(const uint8_t* data) {
    bool ok = false;
    int nIdx;
    if (memcmp(data, "NES\x1a", 4) == 0) {
        // The full mapper number as InfoNES_Reset() takes it, not only the low nibble
        NesHeader_tag header;
        memcpy(&header, data, sizeof header);
        const int MapperNo = InfoNES_HeaderMapper(&header);
        for (nIdx = 0; MapperTable[nIdx].nMapperNo != -1; ++nIdx) {
            if (MapperTable[nIdx].nMapperNo == MapperNo) {
                ok = true;
                break;
            }
        }
    }
    return ok;
}

static int rapidFireMask = 0;
static int rapidFireMask2 = 0;
static int rapidFireCounter = 0;
static int rapidFireCounter2 = 0;
int save_slot = 0;
bool load();
bool save();

// Buttons of a gamepad hidden from the game after a quick save/load combo.
struct quick_mask_t {
    bool start;
    bool up;
    bool down;
};
static quick_mask_t quick_mask1 = {};
static quick_mask_t quick_mask2 = {};

static void quick_save_load(input_bits_t& pad, quick_mask_t& mask) {
    // A masked button stays masked until it is released.
    if (!pad.start) mask.start = false;
    if (!pad.up) mask.up = false;
    if (!pad.down) mask.down = false;

    // START+SELECT is the menu hotkey; UP+DOWN together is ambiguous.
    // mask.start set means this START press has already been used.
    if (pad.start && !pad.select && !mask.start && pad.up != pad.down) {
        if (pad.down) {
            save();
        } else {
            load();
        }
        mask.start = true;
        mask.up = pad.up;
        mask.down = pad.down;
    }

    if (mask.start) pad.start = false;
    if (mask.up) pad.up = false;
    if (mask.down) pad.down = false;
}

/* ------------------------------------------------------------------------
 * Input recording (murmHandheld standard, as Game Boy / Gamate): a movie of
 * the two NES pads from the cartridge's reset; a save state keeps the movie
 * position, loading it cuts the movie there ("cancelled future").
 * ---------------------------------------------------------------------- */
static constexpr uint32_t REPLAY_MAGIC = 0x31524D4Eu;       /* NMR1 */
static constexpr uint32_t REPLAY_STATE_MAGIC = 0x31534D4Eu; /* NMS1 */

typedef struct __attribute__((packed)) replay_header_s {
    uint32_t magic;
    uint16_t version;
    uint16_t header_size;
    uint32_t rom_size;
    uint64_t session_id;
    uint32_t total_frames;
    char rom_name[80];
} replay_header_t;

typedef struct __attribute__((packed)) replay_event_s {
    uint32_t frame;
    uint8_t pad1;
    uint8_t pad2;
} replay_event_t;

typedef struct __attribute__((packed)) replay_state_s {
    uint32_t magic;
    uint64_t session_id;
    uint32_t frame;
    uint32_t file_offset;
    uint8_t pad1;
    uint8_t pad2;
    uint8_t reserved[2];
} replay_state_t;

enum replay_mode_t : uint8_t { REPLAY_OFF = 0, REPLAY_RECORD, REPLAY_PLAYBACK };
enum replay_start_mode_t : uint8_t { REPLAY_START_NONE = 0, REPLAY_START_RECORD, REPLAY_START_PLAYBACK };
static replay_start_mode_t replay_start_mode = REPLAY_START_NONE;
static replay_mode_t replay_mode = REPLAY_OFF;
static FIL replay_file;
static bool replay_file_open = false;
static uint64_t replay_session_id = 0;
static uint32_t replay_frame = 0;
static uint32_t replay_total_frames = 0;
static uint8_t replay_pad1 = 0, replay_pad2 = 0;
static uint8_t replay_last_pad1 = 0xff, replay_last_pad2 = 0xff;
static bool replay_ignore_launch_enter = false;
static replay_event_t replay_next_event = {};
static bool replay_have_next_event = false;

/* The iNES image size by its header: the same cartridge in flash or PSRAM */
static uint32_t nes_rom_size() {
    return 16u + ((NesHeader.byInfo1 & 4) ? 512u : 0u) +
           (uint32_t)NesHeader.byRomSize * 0x4000u + (uint32_t)NesHeader.byVRomSize * 0x2000u;
}

static void replay_path(char *pathname, size_t size) {
    snprintf(pathname, size, CONFIG_DIR "/replay/%s.nmr", rom_name);
}

static void config_mkdirs() {
    f_mkdir("/.config");
    f_mkdir(CONFIG_DIR);
}

static void replay_stop() {
    if (replay_file_open) {
        if (replay_mode == REPLAY_RECORD) {
            const FSIZE_t end = f_tell(&replay_file);
            UINT bytes_written = 0;
            f_lseek(&replay_file, offsetof(replay_header_t, total_frames));
            f_write(&replay_file, &replay_frame, sizeof(replay_frame), &bytes_written);
            f_lseek(&replay_file, end);
            f_sync(&replay_file);
        }
        f_close(&replay_file);
    }
    replay_file_open = false;
    replay_mode = REPLAY_OFF;
    replay_have_next_event = false;
}

static bool replay_read_next() {
    UINT bytes_read = 0;
    replay_have_next_event = false;
    if (!replay_file_open || replay_mode != REPLAY_PLAYBACK)
        return false;
    if (FR_OK == f_read(&replay_file, &replay_next_event, sizeof(replay_next_event), &bytes_read) &&
        bytes_read == sizeof(replay_next_event)) {
        replay_have_next_event = true;
        return true;
    }
    return false;
}

static bool replay_start_recording() {
    replay_stop();
    if (FR_OK != sd_mount() || !rom_name[0])
        return false;
    config_mkdirs();
    f_mkdir(CONFIG_DIR "/replay");
    char pathname[256];
    replay_path(pathname, sizeof(pathname));
    if (FR_OK != f_open(&replay_file, pathname, FA_CREATE_ALWAYS | FA_WRITE))
        return false;

    replay_header_t header = {};
    header.magic = REPLAY_MAGIC;
    header.version = 1;
    header.header_size = sizeof(header);
    header.rom_size = nes_rom_size();
    header.session_id = time_us_64();
    snprintf(header.rom_name, sizeof(header.rom_name), "%s", rom_name);
    UINT bytes_written = 0;
    if (FR_OK != f_write(&replay_file, &header, sizeof(header), &bytes_written) || bytes_written != sizeof(header)) {
        f_close(&replay_file);
        return false;
    }
    f_sync(&replay_file);
    replay_file_open = true;
    replay_mode = REPLAY_RECORD;
    replay_session_id = header.session_id;
    replay_frame = 0;
    replay_total_frames = 0;
    replay_pad1 = replay_pad2 = 0;
    replay_last_pad1 = replay_last_pad2 = 0xff;
    replay_ignore_launch_enter = keyboard_bits.start;
    return true;
}

static bool replay_start_playback() {
    replay_stop();
    if (FR_OK != sd_mount() || !rom_name[0])
        return false;
    char pathname[256];
    replay_path(pathname, sizeof(pathname));
    if (FR_OK != f_open(&replay_file, pathname, FA_READ))
        return false;

    replay_header_t header = {};
    UINT bytes_read = 0;
    if (FR_OK != f_read(&replay_file, &header, sizeof(header), &bytes_read) ||
        bytes_read != sizeof(header) || header.magic != REPLAY_MAGIC || header.version != 1 ||
        header.header_size != sizeof(header) || header.rom_size != nes_rom_size() ||
        strncmp(header.rom_name, rom_name, sizeof(header.rom_name)) != 0) {
        f_close(&replay_file);
        return false;
    }
    replay_file_open = true;
    replay_mode = REPLAY_PLAYBACK;
    replay_session_id = header.session_id;
    replay_frame = 0;
    replay_total_frames = header.total_frames;
    replay_pad1 = replay_pad2 = 0;
    replay_ignore_launch_enter = false;
    replay_read_next();
    return true;
}

static void replay_checkpoint() {
    if (replay_mode != REPLAY_RECORD || !replay_file_open)
        return;
    const FSIZE_t end = f_tell(&replay_file);
    UINT bytes_written = 0;
    if (FR_OK != f_lseek(&replay_file, offsetof(replay_header_t, total_frames)) ||
        FR_OK != f_write(&replay_file, &replay_frame, sizeof(replay_frame), &bytes_written) ||
        bytes_written != sizeof(replay_frame) ||
        FR_OK != f_lseek(&replay_file, end) ||
        FR_OK != f_sync(&replay_file)) {
        replay_stop();
    }
}

/* One frame of the pads: recorded, or replaced by the movie */
static void replay_frame_pads(uint8_t &pad1, uint8_t &pad2) {
    if (replay_mode == REPLAY_RECORD) {
        if (replay_ignore_launch_enter) {
            // Enter that started the cartridge from the browser is not the
            // first START of the movie: hidden until released.
            if (keyboard_bits.start) {
                pad1 &= (uint8_t)~(1u << 3);
                pad2 &= (uint8_t)~(1u << 3);
            } else {
                replay_ignore_launch_enter = false;
            }
        }
        replay_pad1 = pad1;
        replay_pad2 = pad2;
        if (pad1 != replay_last_pad1 || pad2 != replay_last_pad2) {
            const replay_event_t event = { replay_frame, pad1, pad2 };
            UINT bytes_written = 0;
            if (FR_OK != f_write(&replay_file, &event, sizeof(event), &bytes_written) ||
                bytes_written != sizeof(event)) {
                replay_stop();
                return;
            }
            replay_last_pad1 = pad1;
            replay_last_pad2 = pad2;
        }
        ++replay_frame;
        if ((replay_frame % 60u) == 0)
            replay_checkpoint();
    } else if (replay_mode == REPLAY_PLAYBACK) {
        while (replay_have_next_event && replay_next_event.frame == replay_frame) {
            replay_pad1 = replay_next_event.pad1;
            replay_pad2 = replay_next_event.pad2;
            replay_read_next();
        }
        pad1 = replay_pad1;
        pad2 = replay_pad2;
        if (replay_have_next_event && replay_next_event.frame < replay_frame) {
            replay_stop();
            return;
        }
        ++replay_frame;
        if (replay_total_frames != 0 && replay_frame >= replay_total_frames)
            replay_stop();
    }
}

static replay_state_t replay_make_state() {
    replay_state_t state = {};
    if (replay_mode == REPLAY_RECORD && replay_file_open) {
        state.magic = REPLAY_STATE_MAGIC;
        state.session_id = replay_session_id;
        state.frame = replay_frame;
        state.file_offset = (uint32_t)f_tell(&replay_file);
        state.pad1 = replay_pad1;
        state.pad2 = replay_pad2;
    }
    return state;
}

static void replay_restore_state(const replay_state_t &state) {
    if (replay_mode != REPLAY_RECORD || !replay_file_open)
        return;
    if (state.magic != REPLAY_STATE_MAGIC || state.session_id != replay_session_id ||
        state.file_offset < sizeof(replay_header_t)) {
        replay_stop();
        return;
    }
    if (FR_OK != f_lseek(&replay_file, state.file_offset) || FR_OK != f_truncate(&replay_file)) {
        replay_stop();
        return;
    }
    f_sync(&replay_file);
    replay_frame = state.frame;
    replay_pad1 = state.pad1;
    replay_pad2 = state.pad2;
    replay_last_pad1 = replay_last_pad2 = 0xff;
    replay_ignore_launch_enter = false;
}

/* ------------------------------------------------------------------------
 * Demo: the cartridges of a directory one after another, each for the
 * "Demo time"; the name and the time left on screen (OSD).
 * ---------------------------------------------------------------------- */
static bool demo_active = false;
static char demo_dir[256];   // main: \NES
static char demo_current_name[80] = "";
static uint64_t demo_game_started_at = 0;
static uint64_t demo_title_until = 0;
static const uint16_t demo_seconds[] = { 15, 30, 45, 60, 120, 180, 300, 600 };

/* One text line over the bottom of the game picture (Demo, REC), drawn into
   the NES lines as they are finished: no change of the video drivers. */
#define OSD_Y 216
static char osd_text[44];
static volatile uint8_t osd_len = 0;

static void osd_set(const char *text) {
    if (!text || !text[0]) {
        osd_len = 0;
        return;
    }
    size_t len = strlen(text);
    if (len > sizeof(osd_text) - 1) len = sizeof(osd_text) - 1;
    osd_len = 0;
    memcpy(osd_text, text, len);
    osd_text[len] = '\0';
    __dmb();
    osd_len = (uint8_t)len;
}

static void osd_update() {
    char text[sizeof(osd_text)];
    text[0] = '\0';
    const uint64_t now = time_us_64();
    if (demo_active && demo_game_started_at) {
        const uint8_t idx = settings.demo_duration < count_of(demo_seconds) ? settings.demo_duration : 0;
        const uint64_t duration_us = (uint64_t)demo_seconds[idx] * 1000000ull;
        const uint64_t elapsed = now - demo_game_started_at;
        const unsigned left = (unsigned)((elapsed < duration_us ? duration_us - elapsed : 0) + 999999ull) / 1000000u;
        char title[32] = "";
        if (settings.demo_name && now < demo_title_until) {
            const char *dot = strrchr(demo_current_name, '.');
            size_t len = dot ? (size_t)(dot - demo_current_name) : strlen(demo_current_name);
            if (len > sizeof(title) - 1) len = sizeof(title) - 1;
            for (size_t i = 0; i < len; ++i)
                title[i] = demo_current_name[i] == '_' ? ' ' : demo_current_name[i];
            title[len] = '\0';
        }
        if (title[0] && settings.demo_timer) snprintf(text, sizeof(text), "%s  %us", title, left);
        else if (title[0]) snprintf(text, sizeof(text), "%s", title);
        else if (settings.demo_timer) snprintf(text, sizeof(text), "%us", left);
    } else if (replay_mode == REPLAY_RECORD) {
        const uint32_t s = replay_frame / 60u;
        snprintf(text, sizeof(text), "REC %02lu:%02lu:%02lu", (unsigned long)(s / 3600u),
                 (unsigned long)((s / 60u) % 60u), (unsigned long)(s % 60u));
    }
    if (strcmp(text, osd_len ? osd_text : "") != 0) osd_set(text);
}

static void osd_draw_line(const int line) {
    const unsigned len = osd_len;
    if (!len || line < OSD_Y || line >= OSD_Y + 8) return;
    const int row = line - OSD_Y;
    const int width = (int)len * 6;
    const int x0 = (NES_DISP_WIDTH - width) / 2;
    uint16_t *const dst = linebuffer;
    for (int x = x0 - 2; x < x0 + width + 2; ++x)
        if (x >= 0 && x < NES_DISP_WIDTH) dst[x] = 0x0F; // black
    for (unsigned c = 0; c < len; ++c) {
        uint8_t bits = font_6x8[(uint8_t)osd_text[c] * 8 + row];
        uint16_t *p = dst + x0 + (int)c * 6;
        for (int gx = 0; gx < 6; ++gx, bits >>= 1)
            if (bits & 1) p[gx] = 0x30; // white
    }
}

static uint8_t player_bits(const input_bits_t &s) {
    return (uint8_t)((s.a ? 1u << 0 : 0) | (s.b ? 1u << 1 : 0) | (s.select ? 1u << 2 : 0) |
                     (s.start ? 1u << 3 : 0) | (s.up ? 1u << 4 : 0) | (s.down ? 1u << 5 : 0) |
                     (s.left ? 1u << 6 : 0) | (s.right ? 1u << 7 : 0));
}

static input_bits_t player_input(const INPUT source, const input_bits_t &pad1, const input_bits_t &pad2) {
    switch (source) {
        case KEYBOARD: return keyboard_bits;
        case GAMEPAD1: return pad1;
        case GAMEPAD2: return pad2;
        case COMBINED: return keyboard_bits | pad1;
    }
    return {};
}

void InfoNES_PadState(DWORD* pdwPad1, DWORD* pdwPad2, DWORD* pdwSystem) {
    const uint8_t fx = fxPressedV;
    if (fx) {
        fxPressedV = 0;
        save_slot = fx & ~FX_LOAD;
        if (fx & FX_LOAD) {
            load();
        } else {
            save();
        }
    }

    // Quick save/load from joysticks: START+DOWN saves, START+UP loads
    // (current slot, same files as Ctrl/Alt+Fx and the menu).
    // Not used by real games. After the action START/UP/DOWN of that pad are
    // hidden from the game until each one is released, so neither the combo
    // nor its release reaches the game.
    input_bits_t pad1 = gamepad1_bits;
    input_bits_t pad2 = gamepad2_bits;
    quick_save_load(pad1, quick_mask1);
    quick_save_load(pad2, quick_mask2);

    uint8_t p1 = player_bits(player_input(settings.player_1_input, pad1, pad2));
    uint8_t p2 = player_bits(player_input(settings.player_2_input, pad1, pad2));
    replay_frame_pads(p1, p2); // recorded, or replaced by the movie

    ++rapidFireCounter;
    int rv = p1;
    if (rapidFireCounter & 2) {
        // 15 fire/sec
        rv &= ~rapidFireMask;
    }
    *pdwPad1 = rv;
    ++rapidFireCounter2;
    rv = p2;
    if (rapidFireCounter2 & 2) {
        // 15 fire/sec
        rv &= ~rapidFireMask2;
    }
    *pdwPad2 = rv;
    *pdwSystem = 0;
}

void InfoNES_MessageBox(const char* pszMsg, ...) {
    printf("[MSG]");
    va_list args;
    va_start(args, pszMsg);
    vprintf(pszMsg, args);
    va_end(args);
    printf("\n");
}

void InfoNES_Error(const char* pszMsg, ...) {
    printf("[Error]");
    va_list args;
    va_start(args, pszMsg);
    // vsnprintf(ErrorMessage, ERRORMESSAGESIZE, pszMsg, args);
    // printf("%s", ErrorMessage);
    va_end(args);
    printf("\n");
}

bool parseROM(const uint8_t* nesFile) {
    memcpy(&NesHeader, nesFile, sizeof(NesHeader));
    if (!checkNESMagic(NesHeader.byID)) {
        return false;
    }
    nesFile += sizeof(NesHeader);
    memset(SRAM, 0, SRAM_SIZE);
    if (NesHeader.byInfo1 & 4) {
        memcpy(&SRAM[0x1000], nesFile, 512);
        nesFile += 512;
    }
    auto romSize = NesHeader.byRomSize * 0x4000;
    ROM = (BYTE *)nesFile;
    nesFile += romSize;
    if (NesHeader.byVRomSize > 0) {
        auto vromSize = NesHeader.byVRomSize * 0x2000;
        VROM = (BYTE *)nesFile;
        nesFile += vromSize;
    }
    return true;
}

void InfoNES_ReleaseRom() {
    ROM = nullptr;
    VROM = nullptr;
}

// i2s_dma_write() copies into a separate DMA buffer before returning.
// One staging block is sufficient; no audio resources are reallocated on ROM changes.
static constexpr unsigned sound_frames = 44100 / 60;
static uint16_t sound_dma_buffer[sound_frames * 2] __aligned(4);
static int16_t sound_samples[sound_frames * 2];
static unsigned sound_pos = 0;
static bool sound_initialized = false;

void InfoNES_SoundInit() {
    sound_pos = 0;
    if (sound_initialized) {
        dma_channel_wait_for_finish_blocking(i2s_config.dma_channel);
        return;
    }
    i2s_config = i2s_get_default_config();
    i2s_config.sample_freq = 44100;
    i2s_config.dma_trans_count = sound_frames;
    i2s_config.dma_buf = sound_dma_buffer;
    i2s_volume(&i2s_config, 0);
    i2s_init(&i2s_config);
    sound_initialized = true;
}

int InfoNES_SoundOpen(int samples_per_sync, int sample_rate) {
    return 0;
}

void InfoNES_SoundClose() {
}

#define buffermax ((44100 / 60)*2)
int __not_in_flash_func(InfoNES_GetSoundBufferSize)() { return buffermax; }


void InfoNES_SoundOutput(int samples, const BYTE* wave1, const BYTE* wave2, const BYTE* wave3, const BYTE* wave4,
                         const BYTE* wave5, const BYTE* wave6) {
    static int max = 0;
    static int min = 30000;
    const int limit = settings.snd_vol ? INT16_MAX / settings.snd_vol : INT16_MAX;
    for (int i = 0; i < samples; i++) {
        int r, l;
        int w1 = *wave1++;
        int w2 = *wave2++;
        int w3 = *wave3++;
        int w4 = *wave4++;
        int w5 = *wave5++;
        l = w1 * 6 + w2 * 3 + w3 * 5 + w4 * 3 * 17 + w5 * 32;
        r = w1 * 3 + w2 * 6 + w3 * 5 + w4 * 3 * 17 + w5 * 32;
        if (wave6) { // the cartridge: a pulse channel of VRC6 is as loud as one of the console
            const int w6 = *wave6++ * 80;
            l += w6;
            r += w6;
        }
        max = MAX(l, max);
        min = MIN(l, min);
        l = MIN(l - 4000, limit);
        r = MIN(r - 4000, limit);
        sound_samples[sound_pos * 2] = (int16_t)l * settings.snd_vol;
        sound_samples[sound_pos * 2 + 1] = (int16_t)r * settings.snd_vol;
        if (++sound_pos == sound_frames) {
            sound_pos = 0;
            i2s_dma_write(&i2s_config, sound_samples);
        }
    }
}

void __not_in_flash_func(InfoNES_PreDrawLine)(int line) {
    InfoNES_SetLineBuffer(linebuffer, NES_DISP_WIDTH);
}

/* Overscan: the edges a TV of the time hid behind its frame, where many games
   leave wrong colours while they scroll.  Pixels at the left and at the right
   (multiples of 2), lines at the top and at the bottom. */
#define OVERSCAN_X 16
#define OVERSCAN_Y 8

static void overscan_draw_line(const int line) {
    volatile uint32_t *dst = (volatile uint32_t *)linebuffer; // volatile: no memset call
    const bool whole = line < OVERSCAN_Y || line >= NES_DISP_HEIGHT - OVERSCAN_Y;
    const int words = (whole ? NES_DISP_WIDTH / 2 : OVERSCAN_X) / 2;
    for (int i = 0; i < words; ++i) {
        dst[i] = 0x000F000Fu; // black
        dst[NES_DISP_WIDTH / 2 - 1 - i] = 0x000F000Fu;
    }
}

/* What is drawn over the line now and then: in flash, RP2040 has no RAM to spare.
   In the line buffer, before the line goes to the screen: the display may be at
   this very line, and would show what is under it for a moment */
static void __noinline draw_line_over(const int line) {
    if (settings.overscan) overscan_draw_line(line);
    osd_draw_line(line); // Demo / REC
}

void __not_in_flash_func(InfoNES_PostDrawLine)(int line) {
    if (settings.overscan || osd_len) draw_line_over(line);
    uint8_t *const dst = screen_draw[line];
    for (int x = 0; x < NES_DISP_WIDTH; x++) dst[x] = (uint8_t)linebuffer[x];
}

/* The sound output paces the game, at 59.8 frames per second, and the display
   has its own 60.  With one buffer the border between the old and the new
   picture runs over the screen every few seconds, with several of them a frame
   is shown twice then, a jerk of a scrolling picture.  So the frames of the game
   are made as long as those of the display (by the number of samples in a line,
   the pitch stays), and are complete PICTURE_MARGIN before the moment the video
   driver notes.  With one buffer every line is drawn that much before it is
   shown, and after the previous picture's line is.  A 50 Hz game on a 60 Hz
   display, or the other way round, keeps its own pace. */
#if PICO_RP2350
#define PICTURE_MARGIN 2000 // us

static uint32_t picture_period64(uint32_t) { return graphics_frame_period64; }
#else
#define PICTURE_MARGIN 4000 // us: a line may be late by this much, or early by the game's own time less this

/* 64 display frames in us, counted here to keep the driver's handler in RAM short */
static uint32_t picture_period64(const uint32_t nominal) {
    static uint32_t last = 0, counted_from = 0, frames = 0, period64 = 0;
    const uint32_t now = graphics_frame_us;
    const uint32_t passed = (now - last + nominal / 2) / nominal;
    last = now;
    frames += passed;
    if (passed > 4 || frames >= 64) {
        if (passed <= 4) period64 = (now - counted_from) * 64 / frames; // else: a pause, the menu
        counted_from = now;
        frames = 0;
    }
    return period64;
}
#endif

static void picture_sync() {
    static bool in_step = false;
    const int32_t nominal = g_NesRegion == NES_REGION_NTSC ? 1000000 / 60 : 1000000 / 50;
    const int32_t period64 = (int32_t)picture_period64((uint32_t)nominal);
    const int32_t period = period64 / 64;
    if (period < nominal - nominal / 100 || period > nominal + nominal / 100) {
        if (in_step) InfoNES_pAPUSetRegion();
        in_step = false;
        return;
    }
    in_step = true;
    /* The game runs ahead of its sound and then waits for it.  This frame would
       be complete `ahead` samples later, had the game run evenly; that is the
       latest moment for it, and the one to keep in step. */
    const int32_t ahead = MAX((int32_t)(sound_pos + i2s_dma_left(&i2s_config)) - (int32_t)sound_frames, 0);
    const int32_t since = (int32_t)((time_us_32() - graphics_frame_us) % (uint32_t)period);
    int32_t late = since + ahead * 10000 / 441 + PICTURE_MARGIN - period;
    late %= period;
    if (late > period / 2) late -= period;
    if (late < -period / 2) late += period;
    // 1/32 of the difference in a frame, 0.4 % of its length at most
    InfoNES_pAPUSetFrameTime((unsigned)(period64 - MIN(MAX(late * 2, -4096), 4096)));
}

#if PICO_RP2350
/* "Double buffer": a frame is drawn out of sight, and the display takes it when
   it is complete, at the start of a display frame.  So the border between the
   old and the new picture does not run over the screen.  There are three
   buffers, for neither side to wait for the other: the one on the screen, the
   newest complete one and the one being drawn.  SCREEN is the first of them;
   the other two are on the heap while a game is on the screen, the browser and
   its file editor need the heap too. */
static uint8_t (*screen_extra)[NES_DISP_WIDTH] = nullptr;

static void picture_show(uint8_t (*buffer)[NES_DISP_WIDTH]) {
    graphics_set_buffer(&buffer[0][0], NES_DISP_WIDTH, NES_DISP_HEIGHT);
}

/* The game comes to the screen: black.  Without memory for the buffers it is
   drawn straight on the screen, as with "Double buffer: OFF". */
static void picture_start() {
    if (settings.double_buffer && !screen_extra)
        screen_extra = (uint8_t (*)[NES_DISP_WIDTH])malloc(2 * sizeof SCREEN);
    if (screen_extra) memset(screen_extra, 0x0F, 2 * sizeof SCREEN);
    picture_show(SCREEN);
    screen_draw = screen_extra ? screen_extra : SCREEN;
}

/* A frame of the game is complete */
static void picture_ready() {
    if (!screen_extra) return;
    auto *const ready = screen_draw;
    picture_show(ready);
    __dmb(); // see graphics_frame_start()
    const uint8_t *const shown = graphics_shown_buffer;
    for (int i = 0; i < 3; ++i) {
        auto *const buffer = i ? screen_extra + (i - 1) * NES_DISP_HEIGHT : SCREEN;
        if (buffer != ready && &buffer[0][0] != shown) {
            screen_draw = buffer;
            break;
        }
    }
    picture_sync();
}
#endif

/* The browser, the menu, a message over an empty screen: the text is in SCREEN */
static void set_text_mode() {
#if PICO_RP2350
    picture_show(SCREEN);
    screen_draw = SCREEN;
#endif
    graphics_set_mode(TEXTMODE_DEFAULT);
#if PICO_RP2350
    free(screen_extra);
    screen_extra = nullptr;
#endif
}

/* Renderer loop on Pico's second core: the display, and Common's keyboard,
   gamepads and USB host */
void __scratch_x("render") render_core() {
    multicore_lockout_victim_init();
    graphics_init();

    auto* buffer = &SCREEN[0][0];
    graphics_set_buffer(buffer, NES_DISP_WIDTH, NES_DISP_HEIGHT);
    graphics_set_textbuffer(buffer);
    graphics_set_bgcolor(0x000000);
#if SOFTTV
    graphics_set_offset(0, 0); // the TV driver places the 256 pixels itself, with the real NES pixel width
#else
    graphics_set_offset(32, 0);
#endif

    updatePalette(settings.palette);
    graphics_set_flashmode(settings.flash_line, settings.flash_frame);
    render_ready = true;
    sem_acquire_blocking(&vga_start_semaphore);

    // 60 FPS loop
#define frame_tick (16666)
    uint64_t tick = time_us_64();
#ifdef TFT
    uint64_t last_renderer_tick = tick;
#endif
    uint64_t last_input_tick = tick;
    while (true) {
#ifdef TFT
        if (tick >= last_renderer_tick + frame_tick) {
            refresh_lcd();
            last_renderer_tick = tick;
        }
#endif
        if (tick >= last_input_tick + frame_tick * 1) {
            nespad_tick();
            last_input_tick = tick;
        }
        tick = time_us_64();

        ch_services_keyboard_poll();
        tight_loop_contents();
    }

    __unreachable();
}

/* Flash is an external chip, its size does not depend on RP2040/RP2350 or
 * the board header.  Read it from JEDEC ID (0x9F) like murmulator_os2:
 * the third ID byte is log2(capacity in bytes).  Called once from main()
 * before overclocking, core1 and PSRAM; falls back to the board default. */
static size_t flash_bytes = PICO_FLASH_SIZE_BYTES;

static void __no_inline_not_in_flash_func(detect_flash_size)(void) {
    uint8_t tx[4] = { 0x9f, 0, 0, 0 };
    uint8_t rx[4] = { 0 };
    const uint32_t ints = save_and_disable_interrupts();
#if !PICO_RP2040
    /* the SDK re-enters XIP with the boot-time QMI M0 timing */
    const uint32_t timing = qmi_hw->m[0].timing;
#endif
    flash_do_cmd(tx, rx, sizeof tx);
#if !PICO_RP2040
    qmi_hw->m[0].timing = timing;
#endif
    restore_interrupts(ints);
    /* 16 MiB is the XIP window of one chip select */
    if (rx[3] >= 20 && rx[3] <= 24)
        flash_bytes = (size_t)1 << rx[3];
}

/* The flash slot begins at 1 MiB and reserves one sector for the ROM path.
 * Keep a flash fallback for boards without a populated/working QSPI PSRAM. */
static size_t flash_rom_capacity(void) {
    // the top 260 KiB belong to the launcher or Murmulator OS: 256 KiB of code
    // and, below it, the sector with the original start of this firmware
    const size_t top = flash_bytes - 260u * 1024u;
    if (top <= FLASH_TARGET_OFFSET + FLASH_SECTOR_SIZE)
        return 0;
    return top - FLASH_TARGET_OFFSET - FLASH_SECTOR_SIZE;
}

/* RP2350 boot ROM flash operations restore the QMI M0 boot-time timing.
 * At the CPU's overclock this can make the next XIP fetch unreliable.
 * Restore the firmware's runtime timing BEFORE returning to XIP code. */
static void __no_inline_not_in_flash_func(nes_flash_write_sector)(uint32_t offset, const uint8_t* data) {
#if PICO_RP2350
    const uint32_t timing = qmi_hw->m[0].timing;
    const uint32_t rfmt = qmi_hw->m[0].rfmt;
    const uint32_t rcmd = qmi_hw->m[0].rcmd;
#endif
    flash_range_erase(offset, FLASH_SECTOR_SIZE);
    flash_range_program(offset, data, FLASH_SECTOR_SIZE);
#if PICO_RP2350
    qmi_hw->m[0].timing = timing;
    qmi_hw->m[0].rfmt = rfmt;
    qmi_hw->m[0].rcmd = rcmd;
    __asm volatile ("dsb; isb" ::: "memory");
#else
    clocks_flash_restore(); // the SSI divider of the Clocks menu
#endif
}

bool is_start_locked() {
    FIL fd;
    char pathname[256];
    snprintf(pathname, sizeof(pathname), CONFIG_DIR "/pico-nes.lock");
    bool res = FR_OK == f_open(&fd, pathname, FA_READ);
    f_close(&fd);
    return res;
}

void unlock_start() {
    char pathname[256];
    snprintf(pathname, sizeof(pathname), CONFIG_DIR "/pico-nes.lock");
    f_unlink(pathname);
}

void lock_start() {
    config_mkdirs();
    FIL fd;
    char pathname[256];
    snprintf(pathname, sizeof(pathname), CONFIG_DIR "/pico-nes.lock");
    FRESULT fr = f_open(&fd, pathname, FA_CREATE_NEW | FA_WRITE);
    if (fr == FR_OK) {
        UINT bw;
        f_write(&fd, &settings, sizeof(settings), &bw);
        f_close(&fd);
    }
}

static void rom_loaded(const char *pathname);

/* FatFs objects of the loader are the shared static ones: core0 runs it
   from Demo and the menu too, and a deep stack frame here ran past the 4 KB
   core0 stack in the Gamate emulator. */
bool filebrowser_loadfile(const char pathname[256]) {
    FIL &file = nes_file;
    FILINFO &fileinfo = nes_info;
    const int window_w = (int)TEXTMODE_COLS < 43 ? (int)TEXTMODE_COLS : 43;
    const int window_y = (TEXTMODE_ROWS - 5) / 2;
    const int window_x = ((int)TEXTMODE_COLS - window_w) / 2;

    draw_window("Loading ROM", window_x, window_y, window_w, 5);
    if (f_stat(pathname, &fileinfo) != FR_OK || fileinfo.fsize < 16) {
        draw_text("ROM missing or too small", window_x + 1, window_y + 2, 12, 1);
        sleep_ms(1200);
        return false;
    }

    const size_t load_size = fileinfo.fsize;
    const bool use_psram = nes_psram_available() &&
                           load_size <= nes_psram_size();
    if (!use_psram && load_size > flash_rom_capacity()) {
        draw_text("ROM exceeds available storage", window_x + 1, window_y + 2, 12, 1);
        sleep_ms(1200);
        return false;
    }
    if (f_open(&file, pathname, FA_READ) != FR_OK)
        return false;

    /* Reject malformed/unsupported ROMs before overwriting the cartridge.
     * An iNES trainer is included in the file size, not removed from RAM. */
    uint8_t header[16];
    UINT got = 0;
    const bool valid = f_read(&file, header, sizeof header, &got) == FR_OK &&
                       got == sizeof header && checkNESMagic(header) &&
                       load_size >= 16u + ((header[6] & 4u) ? 512u : 0u) +
                                        (size_t)header[4] * 16384u +
                                        (size_t)header[5] * 8192u;
    if (!valid || f_lseek(&file, 0) != FR_OK) {
        f_close(&file);
        draw_text("Invalid/unsupported NES ROM", window_x + 1, window_y + 2, 12, 1);
        sleep_ms(1200);
        return false;
    }

    draw_text(use_psram ? "Loading into QSPI PSRAM..." : "Loading into Flash...",
              window_x + 1, window_y + 2, 10, 1);
    UINT bytes_read = 0;
    size_t total_read = 0;
    FRESULT fr = FR_OK;

    if (use_psram) {
#if PICO_RP2350
        /* Discard the previous cartridge's cached data, including any dirty
         * lines, before replacing the contents of the same PSRAM addresses. */
        rom_flash_flush_cache();
#endif
        /* Loading through cached XIP creates dirty lines: a later reload can
         * evict those lines and overwrite newly loaded PSRAM contents. */
        uint8_t *dst = (uint8_t *)NES_PSRAM_UNCACHED_BASE;
        do {
            const UINT chunk = (UINT)((load_size - total_read) > 4096u ?
                                      4096u : load_size - total_read);
            fr = f_read(&file, dst + total_read, chunk, &bytes_read);
            total_read += bytes_read;
        } while (fr == FR_OK && bytes_read != 0 && total_read < load_size);
        f_close(&file);
        if (fr != FR_OK || total_read != load_size) {
            draw_text("PSRAM ROM load failed", window_x + 1, window_y + 2, 12, 1);
            sleep_ms(1200);
            return false;
        }
#if PICO_RP2350
        /* The previous ROM may still be in the XIP cache.  Now that all new
         * bytes were written through the uncached alias, discard old lines
         * before the CPU starts reading the new cartridge via cached XIP. */
        __dsb();
        rom_flash_flush_cache();
        __dsb();
#endif
        memcpy(psram_rom_filename, pathname, strlen(pathname) + 1);
        rom_filename = psram_rom_filename;
        rom = (const uint8_t *)NES_PSRAM_BASE;
        rom_loaded(pathname);
        /* PSRAM contents are lost on power-off; do not auto-resume the
         * older Flash ROM after reset. */
        lock_start();
        return true; // no reset: external PSRAM is not nonvolatile
    }

    /* Flash fallback: program complete padded sectors while core1 is
     * locked out.  Never write beyond the board's flash capacity. */
    static uint8_t buffer[FLASH_SECTOR_SIZE] __aligned(4);
    uint32_t target = FLASH_TARGET_OFFSET + FLASH_SECTOR_SIZE;
    bool failed = false;
    multicore_lockout_start_blocking();
    rom = nullptr; // the flash cartridge is being replaced
    rom_image_damaged = true;
    while (total_read < load_size) {
        memset(buffer, 0xff, sizeof(buffer));
        const UINT chunk = (UINT)((load_size - total_read) > sizeof(buffer) ?
                                  sizeof(buffer) : load_size - total_read);
        fr = f_read(&file, buffer, chunk, &bytes_read);
        if (fr != FR_OK || bytes_read != chunk) {
            failed = true;
            break;
        }
        total_read += bytes_read;
        const uint8_t *mapped = (const uint8_t *)(XIP_BASE + target);
        if (memcmp(mapped, buffer, sizeof(buffer)) != 0) {
            uint32_t ints = save_and_disable_interrupts();
            nes_flash_write_sector(target, buffer);
            restore_interrupts(ints);
            if (memcmp(mapped, buffer, sizeof(buffer)) != 0) {
                failed = true;
                break;
            }
        }
        target += FLASH_SECTOR_SIZE;
    }
    multicore_lockout_end_blocking();
    f_close(&file);
    if (failed || total_read != load_size) {
        draw_text("Flash ROM load failed", window_x + 1, window_y + 2, 12, 1);
        sleep_ms(1200);
        return false;
    }

    /* The first sector is a persistent filename, not ROM data.  Like the
     * Gamate Flash loader, do not erase an identical sector, and verify
     * every sector that was programmed before reporting success. */
    // ROM data has already been written and verified. Reuse its sector buffer.
    memset(buffer, 0xff, sizeof(buffer));
    const size_t pathname_len = strlen(pathname);
    if (pathname_len >= sizeof(buffer)) {
        draw_text("Flash ROM path too long", window_x + 1, window_y + 2, 12, 1);
        sleep_ms(1200);
        return false;
    }
    memcpy(buffer, pathname, pathname_len + 1);
    const uint8_t *name_flash = (const uint8_t *)(XIP_BASE + FLASH_TARGET_OFFSET);
    if (memcmp(name_flash, buffer, sizeof(buffer)) != 0) {
        multicore_lockout_start_blocking();
        const uint32_t ints = save_and_disable_interrupts();
        nes_flash_write_sector(FLASH_TARGET_OFFSET, buffer);
        restore_interrupts(ints);
        multicore_lockout_end_blocking();
        if (memcmp(name_flash, buffer, sizeof(buffer)) != 0) {
            draw_text("Flash filename verify failed", window_x + 1, window_y + 2, 12, 1);
            sleep_ms(1200);
            return false;
        }
    }
    /* The new cartridge is ready in XIP Flash.  Switch to it in place,
     * exactly as the PSRAM path does, without rebooting the RP2350. */
    rom_filename = (const char *)(XIP_BASE + FLASH_TARGET_OFFSET);
    rom = (const uint8_t *)(XIP_BASE + FLASH_TARGET_OFFSET + FLASH_SECTOR_SIZE);
    rom_loaded(pathname);
    unlock_start(); // the next power-on starts this cartridge
    return true;
}

static bool is_rom_filename(const char *name) {
    const char *dot = name ? strrchr(name, '.') : nullptr;
    return dot && !strcasecmp(dot, ".nes");
}

/* A cartridge is ready: its directory and name for Demo, R/P, the game
   palette and the movies */
static void rom_loaded(const char *pathname) {
    snprintf(rom_dir, sizeof(rom_dir), "%s", pathname);
    char *slash = strrchr(rom_dir, '\\');
    if (!slash) slash = strrchr(rom_dir, '/');
    if (slash) {
        snprintf(rom_name, sizeof(rom_name), "%.79s", slash + 1);
        *slash = '\0';
    } else {
        snprintf(rom_name, sizeof(rom_name), "%.79s", rom_dir);
        rom_dir[0] = '\0';
    }
    game_loaded = true;
    rom_image_damaged = false;
    ++game_load_generation;
}

/* Demo: the next cartridge of demo_dir after `after_name` (by name) */
static bool demo_load_next_rom(const char *after_name) {
    if (FR_OK != sd_mount())
        return false;

    char after[80] = { 0 };
    if (after_name && after_name[0])
        snprintf(after, sizeof(after), "%s", after_name);

    while (true) {
        static DIR dir;       // static: a small core0 stack (see filebrowser_loadfile)
        FILINFO &info = nes_info;
        if (FR_OK != f_opendir(&dir, demo_dir))
            return false;

        char best[80] = { 0 };
        while (f_readdir(&dir, &info) == FR_OK && info.fname[0] != '\0') {
            if (info.fattrib & AM_DIR)
                continue;
            if (!is_rom_filename(info.fname))
                continue;
            if (after[0] && strcmp(info.fname, after) <= 0)
                continue;
            if (!best[0] || strcmp(info.fname, best) < 0)
                snprintf(best, sizeof(best), "%.79s", info.fname);
        }
        f_closedir(&dir);

        if (!best[0])
            return false;

        if (snprintf(nes_path, 256, "%s\\%s", demo_dir, best) >= 256 ||
            !filebrowser_loadfile(nes_path)) {
            snprintf(after, sizeof(after), "%s", best);
            continue;
        }
        snprintf(demo_current_name, sizeof(demo_current_name), "%s", best);
        demo_game_started_at = time_us_64();
        demo_title_until = demo_game_started_at + 10000000ull;
        return true;
    }
}

/* ------------------------------------------------------------------------
 * The file browser of pico-launcher Common: cartridges, R/P recording, the
 * settings, the previous cartridge, Demo and (from a Resident) firmware.
 * ---------------------------------------------------------------------- */
void save_config();
static ch_browser_location_t fb_location; // main: \NES
enum fb_action_t : uint8_t { FB_NONE, FB_ROM, FB_SETTINGS, FB_DEMO, FB_PREVIOUS };
static fb_action_t fb_action = FB_NONE;

static bool nes_browser_geometry(void *, ui_video_info_t *info) {
    info->cols = TEXTMODE_COLS;
    info->rows = TEXTMODE_ROWS;
    return true;
}

static void nes_browser_draw(void *, const char *text, uint32_t length,
                             uint32_t x, uint32_t y, uint8_t fg, uint8_t bg) {
    // Common's clipped span is not necessarily NUL-terminated.
    char line[161];
    if (length >= sizeof line) length = sizeof line - 1;
    memcpy(line, text, length);
    line[length] = '\0';
    draw_text(line, x, y, fg, bg);
}

static bool nes_browser_load(void *, const char *path) {
    if (!path || !filebrowser_loadfile(path)) return false;
    fb_action = FB_ROM;
    return true;
}

static bool nes_browser_rom_selected(void *, const ch_browser_selection_t *sel) {
    return sel->path && !sel->is_directory && is_rom_filename(sel->filename);
}

static bool nes_browser_record(void *, const ch_browser_selection_t *sel) {
    if (!nes_browser_load(nullptr, sel->path)) return false;
    replay_start_mode = REPLAY_START_RECORD;
    return true;
}

static bool nes_browser_play(void *, const ch_browser_selection_t *sel) {
    if (!nes_browser_load(nullptr, sel->path)) return false;
    replay_start_mode = REPLAY_START_PLAYBACK;
    return true;
}

static bool nes_browser_settings(void *, const ch_browser_selection_t *) {
    fb_action = FB_SETTINGS;
    return true;
}

static bool nes_browser_demo(void *, const ch_browser_selection_t *sel) {
    snprintf(demo_dir, sizeof(demo_dir), "%s", sel->directory ? sel->directory : "\\NES");
    fb_action = FB_DEMO;
    return true;
}

/* SELECT / Backspace / Esc: back to the cartridge that is loaded */
static bool nes_browser_previous(void *, const ch_browser_selection_t *) {
    if (!game_loaded || rom_image_damaged) {
        ui_message_box("Previous ROM", rom_image_damaged ? "Previous ROM incomplete"
                                                         : "No previous ROM",
                       "Select a cartridge", 38, 13, 1);
        sleep_ms(1200);
        return false;
    }
    fb_action = FB_PREVIOUS;
    return true;
}

static bool nes_browser_disabled(void *, const ch_browser_selection_t *) {
    return false;
}

static bool firmware_message(const char *line1, const char *line2) {
    ui_message_box("Firmware", line1, line2, 38, 13, 1);
    sleep_ms(2500);
    return false;
}

#if CH_EMBEDDED_RESIDENT
/* NES was started by another loader (an older pico-launcher, Kickstart), which
   has put its own start into the first sector of the flash.  This is that sector
   as NES has it in its .uf2: RP2040: with our own BOOT2 (src/nes_boot2.S), as not
   every loader keeps the original; RP2350: with our reset vector, from the copy
   that the loader keeps to start us.  false: not such a start, leave it alone. */
#if PICO_RP2040
extern "C" const uint8_t nes_boot2[CH_BUNDLE_P1_BOOT2_SIZE - 4u];
#endif
static bool nes_own_first_sector(uint32_t *sector) {
    auto *const bytes = (uint8_t *)sector;
    const auto *low = (const uint8_t *)XIP_BASE;
    memcpy(bytes, low, CH_BUNDLE_SECTOR_SIZE);
#if PICO_RP2040
    memcpy(bytes, nes_boot2, sizeof nes_boot2);
    sector[sizeof nes_boot2 / 4u] = ch_bundle_boot2_crc(bytes);
#else
    const auto *kept = (const uint8_t *)(XIP_BASE + CH_HIGH_ZERO_OFFSET);
    if (ch_bundle_le32(kept + CH_BUNDLE_SECTOR_SIZE - 4u) != CH_INSTALL_ARCHIVE_MAGIC ||
        memcmp(low, kept, 4u) || memcmp(low + 8u, kept + 8u, CH_BUNDLE_SECTOR_SIZE - 12u))
        return false;
    sector[1] = ch_bundle_le32(kept + 4u);
#endif
    return nes_direct_boot(bytes);
}

/* Write it and reset: NES starts by itself, and the install order goes on as
   after BOOTSEL.  From RAM, core1 stopped, never returns: a first sector that
   cannot be written leaves only BOOTSEL. */
static void __no_inline_not_in_flash_func(nes_take_boot)(const uint32_t *sector) {
#if PICO_RP2040
    const auto recovery = (rom_reset_usb_boot_fn)rom_func_lookup_inline(ROM_FUNC_RESET_USB_BOOT);
#else
    const auto recovery = (rom_reboot_fn)rom_func_lookup_inline(ROM_FUNC_REBOOT);
#endif
    save_and_disable_interrupts();
    for (int attempt = 0; attempt < 3; ++attempt) {
        nes_flash_write_sector(0, (const uint8_t *)sector);
        const volatile uint32_t *written = (const volatile uint32_t *)XIP_BASE;
        uint32_t i = 0;
        while (i < CH_BUNDLE_SECTOR_SIZE / 4u && written[i] == sector[i]) ++i;
        if (i == CH_BUNDLE_SECTOR_SIZE / 4u) nes_safe_reset();
    }
#if PICO_RP2040
    recovery(0, 0);
#else
    recovery(REBOOT2_FLAG_REBOOT_TYPE_BOOTSEL | REBOOT2_FLAG_NO_RETURN_ON_SUCCESS, 10, 0, 0);
#endif
    while (true) tight_loop_contents();
}
#endif

/* Another firmware is flashed by the launcher's Resident from the top of the
   flash: the one that started NES, or the copy embedded in this image. */
static bool nes_browser_firmware(void *, const char *path) {
    const uint32_t image_start = (uint32_t)(uintptr_t)&__flash_binary_start;
    const bool resident = ch_launcher_owner_valid(launcher_owner, image_start);
    uint32_t command = CH_HANDOFF_FLASH, hash;
#if CH_EMBEDDED_RESIDENT
    std::unique_ptr<uint32_t[]> own_sector; // set: another loader is to be replaced
#endif
    if (!resident) {
        const ch_high_kind_t high = ch_high_identify_flash();
#if CH_EMBEDDED_RESIDENT
        const bool direct = nes_direct_boot();
        bool os_flashes = false;
#ifdef CH_HIGH_MOS_OWNER_MAGIC
        // An OS that starts and flashes the firmwares itself: it gets the .uf2
        os_flashes = high == CH_HIGH_MOS && !direct &&
            ch_high_word((const uint8_t *)XIP_BASE + CH_HIGH_OFFSET + CH_HIGH_MOS_OWNER_OFFSET) ==
                CH_HIGH_MOS_OWNER_MAGIC;
#endif
        if (high == CH_HIGH_MOS && !os_flashes)
            return firmware_message("Murmulator OS is in the top flash",
                                    direct ? "Kept. Flash this UF2 by BOOTSEL"
                                           : "Hard Reset, then run the UF2 there");
        if (!direct && !os_flashes) {
            own_sector.reset(new (std::nothrow) uint32_t[CH_BUNDLE_SECTOR_SIZE / 4u]);
            if (!own_sector) return firmware_message("Out of memory", "No flash changes made");
        }
        if (own_sector && !nes_own_first_sector(own_sector.get())) {
            char detail[36];
#if PICO_RP2040
            // the BOOT2 in sector zero: valid CRC, vectoring to another owner
            const uint8_t *boot2 = (const uint8_t *)XIP_BASE;
            snprintf(detail, sizeof detail, "BOOT2 CRC:%d foreign:%d",
                ch_bundle_boot2_valid(boot2), ch_bundle_boot2_foreign(boot2));
#else
            snprintf(detail, sizeof detail, "ROM:%d T:%02x P:%d U:%08lx",
                launcher_boot_info_valid, (unsigned)launcher_boot_info.boot_type,
                (int)launcher_boot_info.partition, (unsigned long)launcher_boot_info.reboot_params[0]);
#endif
            return firmware_message("Started by another loader", detail);
        }
        if (!os_flashes) command = CH_HANDOFF_INSTALL;
        if (own_sector) {
            if (!ch_browser_confirm("NES was started by another loader",
                                    "Replace it with the launcher of NES?",
                                    "Enter/START = Yes  Esc/SELECT = No"))
                return false;
            if (high == CH_HIGH_UNKNOWN) command = CH_HANDOFF_INSTALL_OVER; // the loader itself
        } else if (high == CH_HIGH_UNKNOWN) {
            if (!ch_browser_confirm("Unknown data in the top flash",
                                    "Overwrite it with the launcher?",
                                    "Enter/START = Yes  Esc/SELECT = No"))
                return false;
            command = CH_HANDOFF_INSTALL_OVER;
        }
#else
        return firmware_message(high == CH_HIGH_MOS ? "Murmulator OS is in the top flash"
                                                    : "Resident launcher not confirmed",
                                high == CH_HIGH_MOS ? "Hard Reset, then run the UF2 there"
                                                    : "Start NES from updated launcher");
#endif
    }
    save_config();
    if (!(resident ? ch_launcher_prepare_flash(launcher_owner, image_start, path, &hash)
                   : ch_launcher_write_request(path, &hash)))
        return firmware_message("Cannot prepare UF2 request", "No flash changes made");
    const bool copying = command != CH_HANDOFF_FLASH;
    if (copying)
        ui_message_box("Firmware", "Copying the launcher...", "The screen goes dark meanwhile",
                       38, 15, 1);
    if (!ch_services_sd_unmount()) {
        f_unlink(CH_HANDOFF_REQUEST_FILE);
        return firmware_message("Cannot unmount SD", "No flash changes made");
    }
    if (copying) sleep_ms(1000); // the message above
    ch_handoff_set(command, hash);
#if CH_EMBEDDED_RESIDENT
    if (own_sector) {
        multicore_lockout_start_blocking();
        nes_take_boot(own_sector.get());
    }
#endif
    nes_safe_reset();
    return false; // reset never returns
}

static const char *const *nes_browser_help(void *, size_t *count) {
    static const char *const lines[] = {
        "NES browser",
        "Enter/START  Open folder / run cartridge",
        "Arrows/WASD  Move; Home/End  First/last",
        "PgUp/PgDn    Move by half page",
        "R/P          Record/play selected ROM",
        "SELECT/Backspace/Esc  Previous ROM",
        "Pad B / X    Demo of this folder",
        "F10 or START+SELECT  Settings",
        "Tab          More footer shortcuts",
        "F3/F4        View/edit selected file",
        "F8/Delete    Delete",
        "UF2          Flash and start it (launcher)",
        "",
        "Esc/F1/F10/Enter closes Help"
    };
    *count = sizeof(lines) / sizeof(lines[0]);
    return lines;
}

static bool browser_f10_menu = false;

#if PICO_RP2040
/* RP2040: the browser of Common allocates ~9 KB (a page of names and its
   paths), and the emulator leaves the heap ~2 KB.  While the browser runs,
   the screen is text and SCREEN holds only its first few KB (from 6144, 2 KB of
   the HDMI driver's font): the rest serves
   the browser's allocations on core 0 (pico-nes 312 kept its file list
   there too).  Everything is freed before the browser returns. */
static volatile bool browser_arena_on = false;
static uint8_t *browser_arena_next = nullptr;
static unsigned browser_arena_live = 0;
/* 8-byte aligned: SCREEN is a byte array (it was at ...4fe), and Cortex-M0+
   faults on a misaligned word access (core 0 stopped, and with it the
   TV-SOFT signal of its timer) */
#define BROWSER_ARENA_BEGIN ((uint8_t *)(((uintptr_t)&SCREEN[0][0] + 8192u + 7u) & ~(uintptr_t)7u))
#define BROWSER_ARENA_END (&SCREEN[0][0] + sizeof(SCREEN))

static void *browser_arena_alloc(size_t n) {
    if (!browser_arena_on || get_core_num() != 0) return nullptr;
    if (!browser_arena_next) browser_arena_next = BROWSER_ARENA_BEGIN;
    n = (n + 7u) & ~(size_t)7u;
    if (n > (size_t)(BROWSER_ARENA_END - browser_arena_next)) return nullptr;
    void *p = browser_arena_next;
    browser_arena_next += n;
    ++browser_arena_live;
    return p;
}

static bool browser_arena_free(void *p) {
    if ((uint8_t *)p < BROWSER_ARENA_BEGIN || (uint8_t *)p >= BROWSER_ARENA_END) return false;
    if (browser_arena_live && --browser_arena_live == 0) browser_arena_next = nullptr;
    return true;
}

void *operator new(size_t n) { void *p = browser_arena_alloc(n); return p ? p : malloc(n); }
void *operator new[](size_t n) { void *p = browser_arena_alloc(n); return p ? p : malloc(n); }
void *operator new(size_t n, const std::nothrow_t &) noexcept {
    void *p = browser_arena_alloc(n);
    return p ? p : malloc(n);
}
void *operator new[](size_t n, const std::nothrow_t &) noexcept {
    void *p = browser_arena_alloc(n);
    return p ? p : malloc(n);
}
void operator delete(void *p) noexcept { if (p && !browser_arena_free(p)) free(p); }
void operator delete[](void *p) noexcept { if (p && !browser_arena_free(p)) free(p); }
void operator delete(void *p, size_t) noexcept { if (p && !browser_arena_free(p)) free(p); }
void operator delete[](void *p, size_t) noexcept { if (p && !browser_arena_free(p)) free(p); }
#define BROWSER_ARENA(on) (browser_arena_on = (on))
#else
#define BROWSER_ARENA(on) ((void)0)
#endif

/* The browser in text mode.  in_game: opened over a running game, closing
   it goes back there.  Results: fb_action FB_ROM (a cartridge is loaded),
   FB_DEMO, FB_SETTINGS (browser_f10_menu), FB_PREVIOUS or a closed browser
   (the loaded cartridge). */
static void filebrowser(const bool in_game) {
    static const ch_browser_association_t files[] = {
        {"nes", nes_browser_load, "Run "},
    };
    // The A/B swap of the emulator is kept: Demo is on the B button.
    const ch_browser_hotkey_t keys[] = {
        {0x13, 0, {"R", "Rec "}, nes_browser_rom_selected, nes_browser_record},
        {0x19, 0, {"P", "Play "}, nes_browser_rom_selected, nes_browser_play},
        {0x44, DPAD_START | DPAD_SELECT, {"F10", "Menu"}, nullptr, nes_browser_settings},
        {0x0e, DPAD_SELECT, {"Sel", "Prev"}, nullptr, nes_browser_previous},
        {0x01, 0, {}, nullptr, nes_browser_previous},
        {0x4e, 0, {}, nullptr, nes_browser_previous},
        {static_cast<uint16_t>(settings.swap_ab ? 0x2c : 0x2d),
         static_cast<uint32_t>(settings.swap_ab ? DPAD_A : DPAD_B),
         {settings.swap_ab ? "A/Z" : "B/X", "Demo "}, nullptr, nes_browser_demo},
        {0, static_cast<uint32_t>(settings.swap_ab ? DPAD_B : DPAD_A), {}, nes_browser_disabled,
         nes_browser_demo},
    };
    const ch_browser_callbacks_t callbacks{nullptr, nullptr, nullptr,
                                           nes_browser_firmware, nes_browser_help};
    const ch_browser_options_t options{files, sizeof(files) / sizeof(files[0]),
                                       keys, sizeof(keys) / sizeof(keys[0]), &fb_location};
    static const ui_video_backend_t video{nullptr, nes_browser_geometry, nes_browser_draw};

    browser_f10_menu = false;
    for (;;) {
        fb_action = FB_NONE;
        replay_start_mode = REPLAY_START_NONE;
        set_text_mode();
        browser_active = true;
        ui_input_flush();
        ch_services::input = 0;
        uint32_t storage = CH_UI_STORAGE_FLASH;
        if (nes_psram_available() && nes_psram_size() != 0) storage |= CH_UI_STORAGE_PSRAM;
        ui_browser_set_storage_services(storage);
        BROWSER_ARENA(true);
        const bool bound = ui_video_bind(&video);
#if CH_EMBEDDED_RESIDENT
        if (bound && launcher_install_failed) {
            char detail[36];
            snprintf(detail, sizeof detail, "Status: %u", (unsigned)launcher_install_result);
            launcher_install_failed = false;
            firmware_message(launcher_install_result == CH_INSTALL_OCCUPIED
                                 ? "The top flash is occupied" : "Cannot copy the launcher", detail);
        }
#endif
        const auto result = bound ? ch_browser_run_ex(&callbacks, &options) : CH_BROWSER_ERROR;
        BROWSER_ARENA(false);
        ui_video_unbind();
        ui_input_flush();
        browser_active = false;
        filebrowser_toggle_requested = false;
        if (result == CH_BROWSER_ERROR) {
            draw_text("Browser unavailable", 1, 1, 12, 0);
            sleep_ms(1000);
            fb_action = FB_SETTINGS; // the settings stay reachable
        }
        switch (fb_action) {
            case FB_ROM:
            case FB_DEMO:
                return;
            case FB_SETTINGS:
                browser_f10_menu = true;
                return;
            default: // FB_PREVIOUS or closed
                if (in_game || (game_loaded && !rom_image_damaged)) return;
                break;
        }
    }
}

// ABI menu entry belongs to the app's initialized CRT. The Resident
// transfers via the app reset vector; main opens the same browser.
extern "C" void ch_application_menu_entry(void) {
    filebrowser(false);
}

int menu(bool opened_by_hotkey = false);

/* What InfoNES_Menu() does next, asked by the menu or a frame (LoadFrame
   returns -2): FatFs, the browser and the cartridge loader run there, on
   InfoNES_Main's shallow stack, not inside the H-Sync call chain. */
enum pending_t : uint8_t { PENDING_NONE, PENDING_BROWSER, PENDING_RELAUNCH, PENDING_DEMO_NEXT };
static pending_t pending = PENDING_NONE;
static bool game_running = false;      // InfoNES runs the cartridge (it can be continued)
static bool menu_from_browser = false; // the menu was opened by F10 in the browser
static bool nes_video_failed = false;

// NES palette index $0F is black. Rows 0-3 and 236-239 are never drawn by InfoNES and
// SCREEN is shared with the text mode, so clear it before showing the game picture.
static void set_game_graphics_mode() {
    // graphics_set_mode() clears the buffer itself (VGA: memset 0 = NES grey,
    // HDMI: clrScr() writes text-mode spaces), so fill with black after it
    graphics_set_mode(GRAPHICSMODE_DEFAULT);
    memset(&SCREEN[0][0], 0x0F, sizeof SCREEN);
#if PICO_RP2350
    picture_start();
#endif
}

// NTSC / PAL / Dendy: the menu setting, or for "Auto" the ROM header,
// then the "(E)" / "(Europe)" tag of the file name for old iNES headers without a TV flag
static BYTE detect_nes_region() {
    if (settings.nes_timing)
        return settings.nes_timing - 1;
    BYTE region = InfoNES_HeaderRegion();
    if (region == NES_REGION_NTSC && (NesHeader.byInfo2 & 0x0c) != 0x08 &&
        (strstr(rom_filename, "(E)") || strstr(rom_filename, "(Europe)") || strstr(rom_filename, "(PAL)")))
        region = NES_REGION_PAL;
    return region;
}

static void apply_game_palette_on_load();

int InfoNES_Video() {
    game_genie.clear();
    cheats_available = false;
    cheat_load_result = GameGenie::LoadResult::Missing;
    game_running = false;
    if (!rom || !parseROM(reinterpret_cast<const uint8_t *>(rom))) {
        set_text_mode();
        ui_message_box("Cartridge", "Invalid or missing NES ROM", "Select a cartridge", 38, 13, 1);
        sleep_ms(1500);
        game_loaded = false;
        nes_video_failed = true;
        replay_start_mode = REPLAY_START_NONE;
        return 1;
    }
    // Load before CPU reset so that even reset-vector reads see enabled codes.
    cheat_load_result = game_genie.load(rom_filename, CONFIG_DIR "/cheats");
    InfoNES_SetRegion(detect_nes_region());
    if (InfoNES_Reset() < 0) {
        game_genie.clear();
        set_text_mode();
        ui_message_box("Cartridge", "Unsupported mapper", "Select a cartridge", 38, 13, 1);
        sleep_ms(1500);
        nes_video_failed = true;
        replay_start_mode = REPLAY_START_NONE;
        return 1;
    }
    cheats_available = true;
    apply_game_palette_on_load();
    // R/P, Start/Play recording: the movie starts with the cartridge's reset
    if (replay_start_mode == REPLAY_START_RECORD) replay_start_recording();
    else if (replay_start_mode == REPLAY_START_PLAYBACK) replay_start_playback();
    else replay_stop();
    replay_start_mode = REPLAY_START_NONE;
    osd_set(nullptr);
    set_game_graphics_mode();
    game_running = true;
    return 0;
}

/* Between the cartridges (InfoNES_Main): the pending action, else the
   browser.  0: start the cartridge that is loaded; 1: continue the game. */
int InfoNES_Menu() {
    const bool in_game = game_running;
    for (;;) {
        const pending_t action = pending;
        pending = PENDING_NONE;
        if (action == PENDING_RELAUNCH && game_loaded && !rom_image_damaged) {
            game_running = false;
            return 0;
        }
        if (action == PENDING_DEMO_NEXT && demo_active) {
            replay_stop();
            set_text_mode(); // the "Loading ROM" window is text: not over the game's picture
            if (demo_load_next_rom(demo_current_name)) {
                game_running = false;
                return 0;
            }
        }
        // The browser is a manual, non-demo state; it remounts FatFs, so the
        // movie is finished first.
        demo_active = false;
        replay_stop();
        filebrowser(in_game);
        if (fb_action == FB_ROM) {
            game_running = false;
            return 0;
        }
        if (fb_action == FB_DEMO) {
            demo_active = true;
            demo_current_name[0] = '\0';
            if (demo_load_next_rom(nullptr)) {
                game_running = false;
                return 0;
            }
            demo_active = false;
            ui_message_box("Demo", "No cartridges here", demo_dir, 38, 13, 1);
            sleep_ms(1200);
            continue;
        }
        if (browser_f10_menu) {
            browser_f10_menu = false;
            menu_from_browser = true;
            const int result = menu();
            menu_from_browser = false;
            if (pending != PENDING_NONE) continue;
            if (result == ROM_SELECT || !in_game) continue; // back to the browser
            break;                                          // F10 / Return: the game
        }
        if (in_game) break; // SELECT / Esc: back to the game
        if (game_loaded && !rom_image_damaged) {
            game_running = false;
            return 0; // the previous cartridge
        }
    }
    updatePalette(settings.palette);
    set_game_graphics_mode();
    return 1;
}

#ifdef TFT
extern "C" uint8_t INVERSION;
#endif

/* ------------------------------------------------------------------------
 * The settings (\NES\pico-nes.cfg), the palette of the settings and the
 * palettes linked to the games (/.config/nes/<game>.ini).
 * ---------------------------------------------------------------------- */
static struct {
    uint8_t palette, base, sat;
    uint16_t hue;
} palette_cfg;
static bool palette_from_game = false; // the palette in use came from the game's .ini
static bool game_ini_linked = false;

static void palette_cfg_capture() {
    palette_cfg.palette = settings.nes_palette;
    palette_cfg.base = settings.custom_base;
    palette_cfg.hue = settings.custom_hue;
    palette_cfg.sat = settings.custom_sat;
}

static void palette_cfg_restore() {
    settings.nes_palette = palette_cfg.palette;
    settings.custom_base = palette_cfg.base;
    settings.custom_hue = palette_cfg.hue;
    settings.custom_sat = palette_cfg.sat;
    palette_from_game = false;
}

static void settings_sanitize() {
    if (settings.tv_system > 1) settings.tv_system = 0;
    if (settings.nes_timing > 3) settings.nes_timing = 0;
    if (settings.tv_shift_lines > 1) settings.tv_shift_lines = 0;
    if (settings.tv_shift_half_frame > 1) settings.tv_shift_half_frame = 1;
    if (settings.nes_palette > NES_PALETTE_CUSTOM) settings.nes_palette = 0;
    if (settings.custom_base >= NES_PALETTES) settings.custom_base = 0;
    if (settings.custom_hue > 359) settings.custom_hue = 0;
    if (settings.custom_sat < 50 || settings.custom_sat > 150) settings.custom_sat = 100;
    if (settings.demo_duration >= count_of(demo_seconds)) settings.demo_duration = 0;
    if (settings.demo_name > 1) settings.demo_name = 1;
    if (settings.demo_timer > 1) settings.demo_timer = 1;
    if (settings.overscan > 1) settings.overscan = 0;
    if (settings.double_buffer > 1) settings.double_buffer = 1;
    if (settings.tv_left > 16) settings.tv_left = 0;
    if (save_slot > 8) save_slot = 0;
}

const char *config_platform_name();
const char *config_video_name();

/* /.config/nes/<platform>/<video>/emulator.cfg, as the other murmHandheld
   emulators; up to v3.1.2 \NES\pico-nes.cfg (read once, if there is no new one) */
static void config_path(char *pathname, size_t size, bool mkdirs) {
    if (mkdirs) {
        config_mkdirs();
        snprintf(pathname, size, CONFIG_DIR "/%s", config_platform_name());
        f_mkdir(pathname);
        snprintf(pathname, size, CONFIG_DIR "/%s/%s", config_platform_name(), config_video_name());
        f_mkdir(pathname);
    }
    snprintf(pathname, size, CONFIG_DIR "/%s/%s/emulator.cfg", config_platform_name(), config_video_name());
}

void load_config() {
    char pathname[256];
    config_path(pathname, sizeof(pathname), false);
    FIL &fd = nes_file;
    if (f_open(&fd, pathname, FA_READ) == FR_OK ||
        f_open(&fd, "\\NES\\pico-nes.cfg", FA_READ) == FR_OK) {
        UINT br;
        f_read(&fd, &settings, sizeof(settings), &br);
        f_close(&fd);
        // Older (shorter) packed configs leave appended fields at their defaults.
    }
    settings.version = 5;
    settings_sanitize();
#ifdef TFT
    INVERSION = settings.inversion;
#endif
    palette_cfg_capture();
    palette_from_game = false;
}

void save_config() {
    settings_sanitize();
    char pathname[256];
    FIL &fd = nes_file;
    if (sd_mount() != FR_OK) return;
    config_path(pathname, sizeof(pathname), true);
    FRESULT fr = f_open(&fd, pathname, FA_CREATE_ALWAYS | FA_WRITE);
    if (fr != FR_OK) return;
    // a game's linked palette is not the palette of the settings
    if (!palette_from_game) palette_cfg_capture();
    SETTINGS out = settings;
    out.nes_palette = palette_cfg.palette;
    out.custom_base = palette_cfg.base;
    out.custom_hue = palette_cfg.hue;
    out.custom_sat = palette_cfg.sat;
    UINT bw;
    f_write(&fd, &out, sizeof(out), &bw);
    f_close(&fd);
}

static bool game_palette_ini_path(char* pathname, size_t size) {
    if (!game_loaded || !rom_name[0]) return false;
    char basename[80];
    snprintf(basename, sizeof(basename), "%s", rom_name);
    char* dot = strrchr(basename, '.');
    if (dot && dot != basename) *dot = '\0';
    return snprintf(pathname, size, CONFIG_DIR "/%s.ini", basename) > 0;
}

static bool game_palette_ini_exists() {
    char pathname[256];
    FILINFO info;
    return game_palette_ini_path(pathname, sizeof(pathname)) &&
           FR_OK == f_stat(pathname, &info);
}

static bool write_game_palette_ini() {
    char pathname[256];
    if (!game_palette_ini_path(pathname, sizeof(pathname))) return false;
    config_mkdirs();
    char data[128];
    const int len = snprintf(data, sizeof(data),
        "[palette]\r\npalette=%u\r\nbase=%u\r\nhue=%u\r\nsat=%u\r\n",
        (unsigned)settings.nes_palette, (unsigned)settings.custom_base,
        (unsigned)settings.custom_hue, (unsigned)settings.custom_sat);
    if (len <= 0 || (size_t)len >= sizeof(data)) return false;
    FIL &file = nes_file;
    if (FR_OK != f_open(&file, pathname, FA_CREATE_ALWAYS | FA_WRITE)) return false;
    UINT written = 0;
    const FRESULT fr = f_write(&file, data, (UINT)len, &written);
    const FRESULT close_fr = f_close(&file);
    return fr == FR_OK && written == (UINT)len && close_fr == FR_OK;
}

static bool load_game_palette_ini() {
    char pathname[256];
    if (!game_palette_ini_path(pathname, sizeof(pathname))) return false;
    FIL &file = nes_file;
    if (FR_OK != f_open(&file, pathname, FA_READ)) return false;
    char data[160] = { 0 };
    UINT bytes_read = 0;
    const FRESULT fr = f_read(&file, data, sizeof(data) - 1, &bytes_read);
    f_close(&file);
    if (fr != FR_OK || bytes_read == 0) return false;
    unsigned palette, base, hue, sat;
    if (4 != sscanf(data, "[palette]\r\npalette=%u\r\nbase=%u\r\nhue=%u\r\nsat=%u",
                    &palette, &base, &hue, &sat)) return false;
    if (palette > NES_PALETTE_CUSTOM || base >= NES_PALETTES || hue > 359 || sat < 50 || sat > 150)
        return false;
    settings.nes_palette = (uint8_t)palette;
    settings.custom_base = (uint8_t)base;
    settings.custom_hue = (uint16_t)hue;
    settings.custom_sat = (uint8_t)sat;
    return true;
}

static void apply_game_palette_on_load() {
    // Every game starts from the palette of the settings, not from the
    // previous game's linked one.  A linked .ini then sets the palette of
    // this game only.
    palette_cfg_restore();
    palette_temp_active = false;
    game_ini_linked = game_palette_ini_exists();
    palette_from_game = load_game_palette_ini();
    updatePalette(settings.palette);
}

static void link_game_palette() {
    if (write_game_palette_ini()) {
        game_ini_linked = true;
        palette_from_game = true;
    }
}

static bool game_ini_action() {
    if (!game_loaded) return false;
    char pathname[256];
    if (!game_palette_ini_path(pathname, sizeof(pathname))) return false;
    if (game_ini_linked) {
        const FRESULT fr = f_unlink(pathname);
        if (fr == FR_OK || fr == FR_NO_FILE) {
            game_ini_linked = false;
            if (palette_from_game) palette_cfg_restore(); // back to the palette of the settings
        }
    } else {
        link_game_palette();
    }
    return false;
}

static DIR game_ini_dir;

/* the next .ini file of a game in game_ini_dir: its name is in nes_info */
static bool next_game_ini() {
    FILINFO &info = nes_info;
    while (f_readdir(&game_ini_dir, &info) == FR_OK && info.fname[0]) {
        if (info.fattrib & AM_DIR) continue;
        const size_t len = strlen(info.fname);
        if (len >= 5 && strcasecmp(info.fname + len - 4, ".ini") == 0) return true;
    }
    return false;
}

static bool any_game_ini = false; // is there anything to unlink

static void find_game_ini() {
    any_game_ini = false;
    if (sd_mount() != FR_OK || f_opendir(&game_ini_dir, CONFIG_DIR) != FR_OK) return;
    any_game_ini = next_game_ini();
    f_closedir(&game_ini_dir);
}

/* "Unlink all sticky game palettes": the game .ini files are moved to
   /.config/nes/unlinked/ (kept on the card, can be moved back) */
static unsigned unlink_all_game_palettes() {
    static const char unlinked[] = CONFIG_DIR "/unlinked";
    const FILINFO &info = nes_info;
    static char from[300], to[320];
    unsigned moved = 0;
    if (sd_mount() != FR_OK) return 0;
    config_mkdirs();
    f_mkdir(unlinked);
    if (f_opendir(&game_ini_dir, CONFIG_DIR) != FR_OK) return 0;
    while (next_game_ini()) {
        snprintf(from, sizeof(from), CONFIG_DIR "/%s", info.fname);
        snprintf(to, sizeof(to), "%s/%s", unlinked, info.fname);
        f_unlink(to); // an older copy of the same game
        if (f_rename(from, to) == FR_OK) ++moved;
    }
    f_closedir(&game_ini_dir);
    if (game_ini_linked) {
        game_ini_linked = false;
        if (palette_from_game) palette_cfg_restore();
    }
    return moved;
}

/* F6..F9 in the game */
static void handle_palette_hotkeys() {
    bool changed = false;
    if (palette_random_requested) { // F6: shown only, the menu's palette kept
        palette_random_requested = false;
        palette_random_turn(palette_temp_hue, palette_temp_sat);
        palette_temp_active = true;
        changed = true;
    }
    if (palette_random_persist_requested) { // F7: a random CUSTOM, linked to the game
        palette_random_persist_requested = false;
        if (settings.nes_palette < NES_PALETTE_CUSTOM) settings.custom_base = settings.nes_palette;
        settings.nes_palette = NES_PALETTE_CUSTOM;
        uint16_t hue;
        uint8_t sat;
        palette_random_turn(hue, sat); // SETTINGS is packed: no references to its fields
        settings.custom_hue = hue;
        settings.custom_sat = sat;
        palette_temp_active = false;
        link_game_palette();
        changed = true;
    }
    if (palette_save_requested) { // F8: the palette on screen, linked to the game
        palette_save_requested = false;
        if (palette_temp_active) { // an F6 palette becomes the game's CUSTOM one
            if (settings.nes_palette < NES_PALETTE_CUSTOM) settings.custom_base = settings.nes_palette;
            settings.nes_palette = NES_PALETTE_CUSTOM;
            settings.custom_hue = palette_temp_hue;
            settings.custom_sat = palette_temp_sat;
            palette_temp_active = false;
        }
        link_game_palette();
        changed = true;
    }
    if (palette_default_requested) { // F9: Default, shown only
        palette_default_requested = false;
        settings.nes_palette = 0;
        palette_temp_active = false;
        changed = true;
    }
    if (changed) updatePalette(settings.palette);
}

typedef bool (*menu_callback_t)();

enum menu_visibility_e : uint8_t {
    MENU_ALWAYS,
    MENU_VGA_ONLY,
    MENU_VGA_RGB333_ONLY
};

typedef struct __attribute__((__packed__)) {
    const char* text;
    menu_type_e type;
    const void* value;
    menu_callback_t callback;
    uint8_t max_value;
    char value_list[NES_PALETTE_CUSTOM + 1][10];
    menu_visibility_e visibility = MENU_ALWAYS;
} MenuItem;

/* /.config/nes/<cartridge>.save, <cartridge>_<slot>.save (as the other
   murmHandheld emulators) */
static void state_path(char *path, size_t size) {
    if (save_slot) snprintf(path, size, CONFIG_DIR "/%s_%d.save", rom_name, save_slot);
    else snprintf(path, size, CONFIG_DIR "/%s.save", rom_name);
}

/* Up to v3.1.2: \NES\<the cartridge path, _ for other characters>.save */
static void legacy_state_path(char *path, size_t size) {
    int n = snprintf(path, size, "\\NES\\");
    for (const char *p = rom_filename; *p && n + 16 < (int)size; ++p)
        path[n++] = (isalpha((unsigned char)*p) || isdigit((unsigned char)*p)) ? *p : '_';
    if (save_slot) n += snprintf(path + n, size - n, "_%d", save_slot);
    snprintf(path + n, size - n, ".save");
}

bool save() {
    if (!rom_filename || !rom_name[0]) return false;
    /* Finish the movie's metadata before another file is written; the save
       state keeps the movie position. */
    if (replay_mode == REPLAY_RECORD)
        replay_checkpoint();
    const replay_state_t replay_state = replay_make_state();
    state_path(nes_path, sizeof(nes_path));
    config_mkdirs();
    return save_state(nes_path, &replay_state, sizeof(replay_state));
}

bool load() {
    if (!rom_filename || !rom_name[0]) return false;
    replay_state_t replay_state = {};
    state_path(nes_path, sizeof(nes_path));
    if (!load_state(nes_path, &replay_state, sizeof(replay_state))) {
        legacy_state_path(nes_path, sizeof(nes_path)); // a state of an older version
        if (!load_state(nes_path, &replay_state, sizeof(replay_state))) return false;
    }
    replay_restore_state(replay_state); // the movie is cut at the state ("cancelled future")
    return true;
}

/* ------------------------------------------------------------------------
 * Clocks (CPU, VREG, flash and PSRAM), as in the other murmHandheld
 * emulators: /.config/nes/<platform>/<video>/clocks.cfg
 * ---------------------------------------------------------------------- */
#if PICO_RP2350
static const uint16_t cpu_freqs[] = { 252, 366, 378, 396, 404, 408, 412, 416, 420, 424, 432, 504, 528 };
static const uint16_t flash_opts[] = { 66, 84, 100, 133, 166 };
static const int16_t volt_opts[] = { CLOCKS_VOLTAGE_AUTO, VREG_VOLTAGE_1_30, VREG_VOLTAGE_1_35,
    VREG_VOLTAGE_1_40, VREG_VOLTAGE_1_50, VREG_VOLTAGE_1_60, VREG_VOLTAGE_1_65,
    VREG_VOLTAGE_1_70, VREG_VOLTAGE_1_80 };
static const char* const volt_labels[] = { "Auto", "1.30 V", "1.35 V", "1.40 V", "1.50 V",
    "1.60 V", "1.65 V", "1.70 V", "1.80 V" };
#define CONFIG_FLASH_KEY "flash_freq"
#else
static const uint16_t cpu_freqs[] = { 252, 366, 378, 396, 404, 408, 412, 416, 420, 424, 432 };
static const uint16_t flash_opts[] = { 2, 4, 6, 8 };
static const int16_t volt_opts[] = { CLOCKS_VOLTAGE_AUTO };
#define CONFIG_FLASH_KEY "flash_div"
#endif
static const uint16_t psram_opts[] = { 66, 84, 100, 133, 166 };

struct clock_settings_t {
    uint16_t cpu, flash, psram;
    int16_t voltage;
    bool hdmi_long; // HDMI only: a whole PIO divider and a longer line
    bool operator==(const clock_settings_t& o) const {
        return cpu == o.cpu && flash == o.flash && psram == o.psram && voltage == o.voltage &&
               hdmi_long == o.hdmi_long;
    }
};

// the board's former fixed clock is the default
static constexpr clock_settings_t clocks_default = { CPU_FREQ, CLOCKS_FLASH_DEFAULT,
    NES_PSRAM_DEFAULT_MHZ, CLOCKS_VOLTAGE_AUTO, false };
static clock_settings_t clocks_now = clocks_default;

template<typename T, size_t N>
static uint8_t clock_index(const T (&values)[N], int value, uint8_t fallback = 0xff) {
    for (size_t i = 0; i < N; ++i)
        if (values[i] == value) return (uint8_t)i;
    return fallback;
}

const char *config_platform_name() {
#if PICO_RP2350
    return "rp2350";
#else
    return "rp2040";
#endif
}

const char *config_video_name() {
#if defined(TFT)
    return "TFT";
#elif defined(SOFTTV)
    return "TV-SOFT";
#elif defined(TV)
    return "TV";
#elif defined(HDMI)
    return SELECT_VGA ? "VGA" : "HDMI";
#else
    return "VGA";
#endif
}

static bool video_is_hdmi() {
#if defined(HDMI)
    return !SELECT_VGA;
#else
    return false;
#endif
}

static void clocks_config_path(char* path, size_t size, bool mkdirs) {
    if (mkdirs) {
        config_mkdirs();
        snprintf(path, size, CONFIG_DIR "/%s", config_platform_name());
        f_mkdir(path);
        snprintf(path, size, CONFIG_DIR "/%s/%s", config_platform_name(), config_video_name());
        f_mkdir(path);
    }
    snprintf(path, size, CONFIG_DIR "/%s/%s/clocks.cfg", config_platform_name(), config_video_name());
}

static bool clocks_load_config(clock_settings_t& result) {
    char path[256];
    clocks_config_path(path, sizeof path, false);
    FIL &file = nes_file;
    if (f_open(&file, path, FA_READ) != FR_OK) return false;
    char data[128] = {};
    UINT got = 0;
    const FRESULT fr = f_read(&file, data, sizeof data - 1, &got);
    const FRESULT close_fr = f_close(&file);
    if (fr != FR_OK || close_fr != FR_OK || !got || got == sizeof data - 1) return false;
    unsigned cpu, flash, psram, hdmi_long = 0; // the last one: not in the older files
    int voltage;
    if (sscanf(data, "cpu_freq=%u\n" CONFIG_FLASH_KEY "=%u\npsram_freq=%u\nvoltage=%d\nhdmi_long_line=%u",
               &cpu, &flash, &psram, &voltage, &hdmi_long) < 4) return false;
    if (clock_index(cpu_freqs, (int)cpu) == 0xff || clock_index(flash_opts, (int)flash) == 0xff ||
        clock_index(psram_opts, (int)psram) == 0xff || clock_index(volt_opts, voltage) == 0xff)
        return false;
    result = { (uint16_t)cpu, (uint16_t)flash, (uint16_t)psram, (int16_t)voltage,
               video_is_hdmi() && hdmi_long == 1 };
    return true;
}

static bool clocks_save_config() {
    char path[256], data[128];
    if (sd_mount() != FR_OK) return false;
    clocks_config_path(path, sizeof path, true);
    const int len = snprintf(data, sizeof data,
        "cpu_freq=%u\r\n" CONFIG_FLASH_KEY "=%u\r\npsram_freq=%u\r\nvoltage=%d\r\n%s",
        (unsigned)clocks_now.cpu, (unsigned)clocks_now.flash, (unsigned)clocks_now.psram,
        (int)clocks_now.voltage, !video_is_hdmi() ? "" :
        clocks_now.hdmi_long ? "hdmi_long_line=1\r\n" : "hdmi_long_line=0\r\n");
    if (len <= 0 || len >= (int)sizeof data) return false;
    FIL &file = nes_file;
    if (f_open(&file, path, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK) return false;
    UINT written = 0;
    const FRESULT fr = f_write(&file, data, (UINT)len, &written);
    const FRESULT close_fr = f_close(&file);
    return fr == FR_OK && close_fr == FR_OK && written == (UINT)len;
}

static bool clocks_apply(const clock_settings_t& s) {
    if (render_ready) multicore_lockout_start_blocking();
    const bool ok = clocks_set(s.cpu, s.flash, s.voltage);
    if (ok) {
        clocks_now = s;
        nes_psram_set_max_mhz(s.psram);
        nes_psram_reclock();
#if defined(HDMI)
        hdmi_set_long_line(s.hdmi_long);
#endif
        adjust_clk();
        if (sound_initialized) i2s_reclock(&i2s_config);
        ch_services_reclock(); // gamepad, keyboard and SD of Common
    }
    if (render_ready) multicore_lockout_end_blocking();
    return ok;
}

enum : uint8_t {
    MENU_BTN_UP     = 1u << 0,
    MENU_BTN_DOWN   = 1u << 1,
    MENU_BTN_LEFT   = 1u << 2,
    MENU_BTN_RIGHT  = 1u << 3,
    MENU_BTN_START  = 1u << 4,
    MENU_BTN_SELECT = 1u << 5,
    MENU_BTN_BACK   = 1u << 6,
    MENU_BTN_A      = 1u << 7
};

static uint8_t menu_buttons() {
    uint8_t buttons = 0;
    if (gamepad1_bits.up || keyboard_bits.up) buttons |= MENU_BTN_UP;
    if (gamepad1_bits.down || keyboard_bits.down) buttons |= MENU_BTN_DOWN;
    if (gamepad1_bits.left || keyboard_bits.left) buttons |= MENU_BTN_LEFT;
    if (gamepad1_bits.right || keyboard_bits.right) buttons |= MENU_BTN_RIGHT;
    if (gamepad1_bits.start || keyboard_bits.start) buttons |= MENU_BTN_START;
    if (gamepad1_bits.select || keyboard_bits.select) buttons |= MENU_BTN_SELECT;
    if (gamepad1_bits.b || keyboard_bits.b) buttons |= MENU_BTN_BACK;
    if (gamepad1_bits.a || keyboard_bits.a) buttons |= MENU_BTN_A;
    return buttons;
}

static void __noinline clocks_menu() {
    enum { ITEM_CPU, ITEM_VOLT, ITEM_FLASH, ITEM_PSRAM, ITEM_HDMI };
    uint8_t items[5];
    unsigned count = 0;
    items[count++] = ITEM_CPU;
#if PICO_RP2350
    items[count++] = ITEM_VOLT;
#endif
    items[count++] = ITEM_FLASH;
    if (nes_psram_available()) items[count++] = ITEM_PSRAM;
    if (video_is_hdmi()) items[count++] = ITEM_HDMI;
#if PICO_RP2350
    const uint32_t help_row = video_is_hdmi() ? 15 : 12;
#else
    const uint32_t help_row = 12; // no PSRAM lines: the HDMI ones are in their place
#endif

    uint8_t cpu_idx, flash_idx, psram_idx, volt_idx, hdmi_idx;
    const auto sync = [&]() {
        cpu_idx = clock_index(cpu_freqs, clocks_now.cpu, 0);
        flash_idx = clock_index(flash_opts, clocks_now.flash, 0);
        psram_idx = clock_index(psram_opts, clocks_now.psram, 0);
        volt_idx = clock_index(volt_opts, clocks_now.voltage, 0);
        hdmi_idx = clocks_now.hdmi_long;
    };
    sync();
    bool applied = false;
    unsigned cursor = 0;
    uint8_t previous = menu_buttons();
    draw_window("Clocks", 0, 0, TEXTMODE_COLS, TEXTMODE_ROWS);
    for (;;) {
        const uint8_t held = menu_buttons();
        const uint8_t pressed = held & ~previous;
        previous = held;
        // B, or Select / Esc / Backspace, or F10
        if ((pressed & (MENU_BTN_BACK | MENU_BTN_SELECT)) || filebrowser_toggle_requested) {
            filebrowser_toggle_requested = false;
            if (applied && !clocks_save_config()) {
                draw_text("Clock settings not saved!", 2, 22, 12, 0);
                sleep_ms(1200);
            }
            return;
        }
        if ((pressed & MENU_BTN_DOWN) && cursor + 1 < count) ++cursor;
        if ((pressed & MENU_BTN_UP) && cursor) --cursor;
        uint8_t* value = &cpu_idx;
        unsigned max = count_of(cpu_freqs) - 1;
        switch (items[cursor]) {
            case ITEM_VOLT: value = &volt_idx; max = count_of(volt_opts) - 1; break;
            case ITEM_FLASH: value = &flash_idx; max = count_of(flash_opts) - 1; break;
            case ITEM_PSRAM: value = &psram_idx; max = count_of(psram_opts) - 1; break;
            case ITEM_HDMI: value = &hdmi_idx; max = 1; break;
            default: break;
        }
        if ((pressed & MENU_BTN_RIGHT) && *value < max) ++*value;
        if ((pressed & MENU_BTN_LEFT) && *value) --*value;
        if (pressed & (MENU_BTN_A | MENU_BTN_START)) {
            const clock_settings_t selected = { cpu_freqs[cpu_idx], flash_opts[flash_idx],
                psram_opts[psram_idx], volt_opts[volt_idx], hdmi_idx != 0 };
            if (clocks_apply(selected)) {
                applied = true;
                draw_text("Applied                    ", 2, 22, 10, 0);
            } else {
                draw_text("PLL cannot make this clock ", 2, 22, 12, 0);
            }
            sync();
        }
        const auto colour = [&](uint8_t i) { return items[cursor] == i ? 0 : 7; };
        const auto bg = [&](uint8_t i) { return items[cursor] == i ? 15 : 0; };
        char line[40];
        snprintf(line, sizeof line, "CPU clock: %3u MHz", (unsigned)cpu_freqs[cpu_idx]);
        draw_text(line, 2, 2, colour(ITEM_CPU), bg(ITEM_CPU));
#if PICO_RP2350
        snprintf(line, sizeof line, "Voltage:   %-6s", volt_labels[volt_idx]);
        draw_text(line, 2, 3, colour(ITEM_VOLT), bg(ITEM_VOLT));
#endif
        snprintf(line, sizeof line, "  VREG: %4lu mV     ", (unsigned long)clocks_voltage_mv());
        draw_text(line, 2, 4, 6, 0);
#if PICO_RP2350
        snprintf(line, sizeof line, "Flash max: %3u MHz", (unsigned)flash_opts[flash_idx]);
#else
        snprintf(line, sizeof line, "Flash div: %3u    ", (unsigned)flash_opts[flash_idx]);
#endif
        draw_text(line, 2, 6, colour(ITEM_FLASH), bg(ITEM_FLASH));
        snprintf(line, sizeof line, "  Flash: %3lu MHz     ",
                 (unsigned long)((clocks_flash_hz() + MHZ / 2) / MHZ));
        draw_text(line, 2, 7, 6, 0);
#if PICO_RP2350
        snprintf(line, sizeof line, "PSRAM max: %3u MHz", (unsigned)psram_opts[psram_idx]);
        draw_text(line, 2, 9, nes_psram_available() ? colour(ITEM_PSRAM) : 6, bg(ITEM_PSRAM));
        if (nes_psram_available())
            snprintf(line, sizeof line, "  PSRAM: %3lu MHz     ",
                     (unsigned long)((nes_psram_clock_hz() + MHZ / 2) / MHZ));
        else
            snprintf(line, sizeof line, "  No PSRAM            ");
        draw_text(line, 2, 10, 6, 0);
#endif
#if defined(HDMI)
        if (video_is_hdmi()) {
            snprintf(line, sizeof line, "HDMI line: %s", hdmi_idx ? "Long    " : "Standard");
            draw_text(line, 2, help_row - 3, colour(ITEM_HDMI), bg(ITEM_HDMI));
            // what the PIO does now: 10 bits per pixel, 31.5 kHz
            const uint32_t pixels = hdmi_line_pixels();
            const uint32_t div100 = (clock_get_hz(clk_sys) / 3150 + pixels / 2) / pixels;
            snprintf(line, sizeof line, "  Divider %lu.%02lu, %lu pixels ",
                     (unsigned long)(div100 / 100), (unsigned long)(div100 % 100), (unsigned long)pixels);
            draw_text(line, 2, help_row - 2, 6, 0);
        }
#endif
        draw_text("Left/Right: change A/Start: apply", 2, help_row, 7, 0);
        draw_text("B/Esc: back and save applied clocks", 2, help_row + 1, 7, 0);
        draw_text("No picture: Ctrl+Home to reset", 2, 18, 7, 0);
        draw_text("Or hold Select while powering on", 2, 19, 7, 0);
        sleep_ms(25);
    }
}

#define NES_PALETTE_NAMES "Default", "Colorful", "Mesen", "Unsatur.", "YUV", "Nestopia", \
    "Composite", "NES Class", "Original", "PVM", "Sony CXA", "CUSTOM"


/* The order of the murmHandheld menu (Game Boy, WonderSwan, Gamate,
   Supervision, NES): game actions first, then Demo, the settings, Hard Reset
   last.  At most TEXTMODE_ROWS - 2 lines (the title and the build line). */
const MenuItem menu_items[] = {
    { "Return to game", RETURN, nullptr, nullptr, 0, {} },
    { "Save state: %i", INT, &save_slot, &save, 8, {} },
    { "Load state: %i", INT, &save_slot, &load, 8, {} },
    { "Reset to ROM select", ROM_SELECT, nullptr, nullptr, 0, {} },
    { "Start recording game", START_RECORD, nullptr, nullptr, 0, {} },
    { "Play recording game", PLAY_RECORD, nullptr, nullptr, 0, {} },
#if !(PICO_RP2350 && SOFTTV) // no row left for it there
    { "", NONE, nullptr, nullptr, 0, {} },
#endif
    { "Demo time:      %s", ARRAY, &settings.demo_duration, nullptr, 7,
      { "15 sec", "30 sec", "45 sec", "1 min", "2 min", "3 min", "5 min", "10 min" } },
    { "Demo name OSD:  %s", ARRAY, &settings.demo_name, nullptr, 1, { "OFF", "ON " } },
    { "Demo timer OSD: %s", ARRAY, &settings.demo_timer, nullptr, 1, { "OFF", "ON " } },
    { "Start Demo", START_DEMO, nullptr, nullptr, 0, {} },
#if !SOFTTV // no row left for it there
    { "", NONE, nullptr, nullptr, 0, {} },
#endif
    { "Player 1: %s", ARRAY, &settings.player_1_input, nullptr, 3, { "Keyboard ", "Gamepad 1", "Gamepad 2", "Combined " } },
    { "Player 2: %s", ARRAY, &settings.player_2_input, nullptr, 2, { "Keyboard ", "Gamepad 1", "Gamepad 2" } },
    { "Swap AB <> BA: %s", ARRAY, &settings.swap_ab, nullptr, 1, {"NO ", "YES"} },
    { "Volume: %d", INT, &settings.snd_vol, nullptr, 8, {} },
#if VGA
    { "Flash line: %s", ARRAY, &settings.flash_line, nullptr, 1, { "NO ", "YES" }, MENU_VGA_RGB333_ONLY },
    { "Flash frame: %s", ARRAY, &settings.flash_frame, nullptr, 1, { "NO ", "YES" }, MENU_VGA_RGB333_ONLY },
    { "VGA Mode: %s", ARRAY, &settings.palette, nullptr, 1, { "RGB333", "RGB222" }, MENU_VGA_ONLY },
#endif
#if TFT
    { "Investion %s", ARRAY, &settings.inversion, nullptr, 1, { "NO ", "YES" } },
#endif
#if SOFTTV
    { "TV system %s", ARRAY, &settings.tv_system, nullptr, 1, { "PAL ", "NTSC" } },
    { "Colors: %s", ARRAY, &settings.tv_color, nullptr, 1, { "NO ", "YES" } },
    { "Shift Lines: %s", ARRAY, &settings.tv_shift_lines, nullptr, 1, { "NO ", "YES" } },
    { "Shift half frame: %s", ARRAY, &settings.tv_shift_half_frame, nullptr, 1, { "NO ", "YES" } },
    { "Picture left: %2d px", INT, &settings.tv_left, nullptr, 16, {} },
#endif
#if PICO_RP2350
    { "Double buffer: %s", ARRAY, &settings.double_buffer, nullptr, 1, { "OFF", "ON " } },
#endif
    { "Overscan: %s", ARRAY, &settings.overscan, nullptr, 1, { "OFF", "ON " } },
    { "NES Palette: %-9s", ARRAY, &settings.nes_palette, nullptr, NES_PALETTE_CUSTOM, { NES_PALETTE_NAMES } },
    { "", GAME_INI, nullptr, &game_ini_action, 0, {} },
    { "Timing: %s", ARRAY, &settings.nes_timing, nullptr, 3, { "Auto ", "NTSC ", "PAL  ", "Dendy" } },
    { "Game Genie", CHEATS, nullptr, nullptr, 0, {} },
    { "Clocks", CLOCKS, nullptr, nullptr, 0, {} },
#if !SOFTTV && !(PICO_RP2350 && VGA) // no row left for it there
    { "", NONE, nullptr, nullptr, 0, {} },
#endif
    { "Unlink all sticky game palettes", UNLINK_ALL, nullptr, nullptr, 0, {} },
    { "Hard Reset", HARD_RESET, nullptr, nullptr, 0, {} },
};
#define MENU_ITEMS_NUMBER (sizeof(menu_items) / sizeof (MenuItem))
static_assert(MENU_ITEMS_NUMBER <= TEXTMODE_ROWS - 2, "the menu must fit the screen");

static bool menu_item_visible(const MenuItem& item) {
#ifdef VGA
    if (item.visibility == MENU_VGA_ONLY)
        return SELECT_VGA;
    if (item.visibility == MENU_VGA_RGB333_ONLY)
        return SELECT_VGA && settings.palette == RGB333;
#endif
    return true;
}

/* the items that need the running cartridge are grey without it,
   "Unlink all sticky game palettes" without a linked palette */
static bool menu_item_available(const MenuItem& item, const bool running) {
    if (item.type == NONE) return false;
    if (item.type == RETURN) return running;
    if (item.type == CHEATS) return running && cheats_available;
    if (item.type == UNLINK_ALL) return any_game_ini;
    if (item.callback == &save || item.callback == &load || item.type == GAME_INI)
        return running && game_loaded;
    if (item.type == START_RECORD || item.type == PLAY_RECORD)
        return menu_from_browser ? is_rom_filename(fb_location.filename)
                                 : running && game_loaded && !rom_image_damaged;
    return true;
}

static void __noinline cheat_add_menu() {
    static constexpr char alphabet[] = "APZLGITYEOXUKSVN";
    uint8_t digits[8] = {};
    unsigned count = 8, cursor = 0;
    uint8_t previous = menu_buttons();
    const char* message = "";
    kbd_gg_key = -1;
    kbd_gg_mode = true;
    draw_window("Enter Game Genie code", 0, 0, TEXTMODE_COLS, TEXTMODE_ROWS);
    draw_text("Arrows: edit/move  Select: length", 1, 6, 7, 0);
    draw_text("Start: add  B/Esc: back", 1, 7, 7, 0);
    draw_text("Type letters or use arrows", 1, 8, 7, 0);
    for (;;) {
        const uint8_t held = menu_buttons();
        const uint8_t pressed = held & ~previous;
        previous = held;
        if (pressed & MENU_BTN_BACK) break;
        if (pressed & MENU_BTN_SELECT) {
            count = count == 8 ? 6 : 8;
            if (cursor >= count) cursor = count - 1;
        }
        if (pressed & MENU_BTN_LEFT) cursor = (cursor + count - 1) % count;
        if (pressed & MENU_BTN_RIGHT) cursor = (cursor + 1) % count;
        if (pressed & MENU_BTN_UP) digits[cursor] = (digits[cursor] + 1) & 15;
        if (pressed & MENU_BTN_DOWN) digits[cursor] = (digits[cursor] + 15) & 15;
        const int key = kbd_gg_key;
        if (key >= 0) {
            kbd_gg_key = -1;
            const char* digit = strchr(alphabet, key);
            if (digit) {
                digits[cursor] = digit - alphabet;
                cursor = (cursor + 1) % count;
            }
        }
        if (pressed || key >= 0) message = "";
        char code[9];
        for (unsigned i = 0; i < count; ++i) code[i] = alphabet[digits[i]];
        code[count] = '\0';
        if (pressed & MENU_BTN_START) {
            if (game_genie.add_manual(code)) break;
            message = "Invalid code or cheat list full";
        }
        char line[33];
        snprintf(line, sizeof line, "%-32s", message);
        draw_text(line, 1, 10, 12, 0);
        snprintf(line, sizeof line, "%-8s", code);
        draw_text(line, 1, 3, 7, 0);
        char selected[] = {code[cursor], '\0'};
        draw_text(selected, 1 + cursor, 3, 0, 15);
        sleep_ms(25);
    }
    kbd_gg_mode = false;
    kbd_gg_key = -1;
}

static void __noinline cheat_menu() {
    unsigned cursor = 0, offset = 0;
    const unsigned rows = TEXTMODE_ROWS - 3;
    uint8_t previous = menu_buttons();
    draw_window("Game Genie", 0, 0, TEXTMODE_COLS, TEXTMODE_ROWS);
    for (;;) {
        const uint8_t held = menu_buttons();
        const uint8_t pressed = held & ~previous;
        previous = held;
        if (pressed & (MENU_BTN_BACK | MENU_BTN_SELECT)) return;
        if ((pressed & MENU_BTN_DOWN) && cursor < game_genie.count()) ++cursor;
        if ((pressed & MENU_BTN_UP) && cursor) --cursor;
        if (cursor < offset) offset = cursor;
        if (cursor >= offset + rows) offset = cursor - rows + 1;
        if (pressed & MENU_BTN_START) {
            if (cursor) game_genie.toggle(cursor - 1);
            else {
                cheat_add_menu();
                previous = menu_buttons();
                draw_window("Game Genie", 0, 0, TEXTMODE_COLS, TEXTMODE_ROWS);
            }
        }
        const char* add = "Add code...";
        if (cheat_load_result == GameGenie::LoadResult::Error) add = "Add code... (.cht read error)";
        if (cheat_load_result == GameGenie::LoadResult::Limited) add = "Add code... (.cht limit reached)";
        const int width = TEXTMODE_COLS - 2;
        char line[TEXTMODE_COLS + 1];
        for (unsigned row = 0; row < rows; ++row) {
            const unsigned item = offset + row;
            if (!item) snprintf(line, sizeof line, "%-*.*s", width, width, add);
            else if (item <= game_genie.count())
                snprintf(line, sizeof line, "[%c] %-*.*s", game_genie.enabled(item - 1) ? 'X' : ' ',
                         width - 4, width - 4, game_genie.label(item - 1));
            else snprintf(line, sizeof line, "%-*s", width, "");
            draw_text(line, 1, row + 1, item == cursor ? 0 : 7, item == cursor ? 15 : 0);
        }
        draw_text("Start: select  B/Select: back", 1, TEXTMODE_ROWS - 2, 7, 0);
        sleep_ms(25);
    }
}

static void menu_draw_frame() {
    clrScr(0);
    char footer[TEXTMODE_COLS];
    snprintf(footer, TEXTMODE_COLS, ":: %s ::", PICO_PROGRAM_NAME);
    draw_text(footer, TEXTMODE_COLS / 2 - strlen(footer) / 2, 0, 11, 1);
    snprintf(footer, TEXTMODE_COLS, ":: %s build %s %s ::", PICO_PROGRAM_VERSION_STRING, __DATE__,
             __TIME__);
    draw_text(footer, TEXTMODE_COLS / 2 - strlen(footer) / 2, TEXTMODE_ROWS - 1, 11, 1);
}

static void __noinline menu_message(const char *text) {
    char line[TEXTMODE_COLS + 1];
    snprintf(line, sizeof(line), " %s ", text);
    draw_text(line, 1, TEXTMODE_ROWS - 1, 12, 1);
    sleep_ms(1300);
}

/* The settings: START+SELECT in the game (running = true), F10 or Menu in
   the browser.  ROM_SELECT: open the browser; `pending` asks InfoNES_Menu()
   for a cartridge start (Start/Play recording, Start Demo). */
int menu(bool opened_by_hotkey) {
    const bool running = game_running;
    bool exit = false;
    bool select_rom = false;
    set_text_mode();
    int current_item = 0;
    int last_visible_count = -1;
    const uint8_t palette_before[4] = { settings.nes_palette, settings.custom_base,
                                        (uint8_t)(settings.custom_hue >> 1), settings.custom_sat };
    /* a launcher started this firmware (/.firmware): Hard Reset returns there */
    const bool return_to_launcher =
#if CH_EMBEDDED_RESIDENT
        !nes_direct_boot() && // nobody to return to: the marker is a leftover
#endif
        f_stat("/.firmware", &nes_info) == FR_OK && !(nes_info.fattrib & AM_DIR);
    find_game_ini();
    // Consume the Start+Select combination which opened the menu. In
    // particular, releasing Enter before Backspace must NOT close it.
    bool wait_hotkey_release = opened_by_hotkey;
    uint8_t prev_buttons = menu_buttons();
    filebrowser_toggle_requested = false;
    while (!exit) {
        sleep_ms(25);
        if (filebrowser_toggle_requested) { // F10: game -> browser -> settings -> game
            filebrowser_toggle_requested = false;
            break;
        }
        const uint8_t held = menu_buttons();
        uint8_t pressed = held & (uint8_t)~prev_buttons;
        prev_buttons = held;
        if (wait_hotkey_release) {
            pressed = 0;
            if (!(held & (MENU_BTN_START | MENU_BTN_SELECT)))
                wait_hotkey_release = false;
        }
        const bool activate = (pressed & MENU_BTN_START) && !(held & MENU_BTN_SELECT);
        // HDMI is built with VGA enabled, but uses its own RGB888 palette.
        // Hide VGA controls there, and hide dither controls in VGA RGB222.
        int visible[MENU_ITEMS_NUMBER];
        int visible_count = 0;
        for (int i = 0; i < (int)MENU_ITEMS_NUMBER; ++i) {
            if (menu_item_visible(menu_items[i]))
                visible[visible_count++] = i;
        }
        const auto selectable = [&](int i) { return menu_item_available(menu_items[i], running); };
        int current_pos = -1;
        for (int p = 0; p < visible_count; ++p)
            if (visible[p] == current_item) current_pos = p;
        if (current_pos < 0 || !selectable(current_item)) {
            current_pos = 0;
            while (current_pos < visible_count && !selectable(visible[current_pos])) ++current_pos;
            if (current_pos == visible_count) current_pos = 0;
            current_item = visible[current_pos];
        }
        auto move_cursor = [&](int direction) {
            for (int n = 0; n < visible_count; ++n) {
                current_pos = (current_pos + visible_count + direction) % visible_count;
                if (selectable(visible[current_pos])) break;
            }
            current_item = visible[current_pos];
        };
        if (pressed & MENU_BTN_DOWN)
            move_cursor(1);
        if (pressed & MENU_BTN_UP)
            move_cursor(-1);

        // RGB333/RGB222 changes the menu height while it is open.
        // Clear old rows and restore the header/footer on layout changes.
        if (visible_count != last_visible_count) {
            menu_draw_frame();
            last_visible_count = visible_count;
        }
        for (int row = 0; row < visible_count; ++row) {
            int i = visible[row];
            uint8_t y = row + ((TEXTMODE_ROWS - visible_count) >> 1);
            uint8_t x = TEXTMODE_COLS / 2 - 10;
            uint8_t color = selectable(i) ? 0xFF : 6;
            uint8_t bg_color = 0x00;
            if (current_item == i) {
                color = 0x01;
                bg_color = 0xFF;
            }
            const MenuItem* item = &menu_items[i];
            if (i == current_item) {
                if (item->type == CHEATS && activate) {
                    cheat_menu();
                    prev_buttons = menu_buttons();
                    last_visible_count = -1;
                    break; // redraw the main menu on the next iteration
                }
                if (item->type == CLOCKS && activate) {
                    clocks_menu();
                    prev_buttons = menu_buttons();
                    last_visible_count = -1;
                    break;
                }
                switch (item->type) {
                    case INT:
                    case ARRAY:
                        if (item->max_value != 0) {
                            auto* value = (uint8_t *)item->value;
                            if ((pressed & MENU_BTN_RIGHT) && *value < item->max_value) {
                                (*value)++;
                            }
                            if ((pressed & MENU_BTN_LEFT) && *value > 0) {
                                (*value)--;
                            }
#if SOFTTV
                            graphics_set_tv_shift(settings.tv_left); // seen at once
#endif
                        }
                        break;
                    case RETURN:
                        if (activate)
                            exit = true;
                        break;
                    case ROM_SELECT:
                        if (activate) {
                            /* Return to InfoNES_Main before opening the browser:
                             * FatFs must not run inside the HSync call stack. */
                            select_rom = true;
                            exit = true;
                        }
                        break;
                    case START_RECORD:
                    case PLAY_RECORD:
                        if (activate) {
                            if (menu_from_browser) {
                                // the cartridge under the browser cursor (as R / P)
                                snprintf(nes_path, sizeof(nes_path), "%s\\%s", fb_location.directory, fb_location.filename);
                                const bool loaded = filebrowser_loadfile(nes_path);
                                last_visible_count = -1;
                                while (menu_buttons() & MENU_BTN_START) sleep_ms(10);
                                prev_buttons = menu_buttons();
                                if (!loaded) break;
                            }
                            replay_start_mode = item->type == START_RECORD ? REPLAY_START_RECORD
                                                                           : REPLAY_START_PLAYBACK;
                            demo_active = false;
                            pending = PENDING_RELAUNCH;
                            exit = true;
                        }
                        break;
                    case START_DEMO:
                        if (activate) {
                            // the directory of the running cartridge, or the browser's one
                            snprintf(demo_dir, sizeof(demo_dir), "%s",
                                     running && !menu_from_browser && game_loaded ? rom_dir
                                                                                 : fb_location.directory);
                            demo_active = true;
                            demo_current_name[0] = '\0';
                            pending = PENDING_DEMO_NEXT;
                            exit = true;
                        }
                        break;
                    case UNLINK_ALL:
                        if (activate) {
                            char line[TEXTMODE_COLS];
                            snprintf(line, sizeof(line), "Unlinked: %u (to " CONFIG_DIR "/unlinked)",
                                     unlink_all_game_palettes());
                            find_game_ini();
                            while (menu_buttons() & MENU_BTN_START) sleep_ms(10);
                            menu_message(line);
                            prev_buttons = menu_buttons();
                            last_visible_count = -1;
                        }
                        break;
                    case HARD_RESET:
                        if (activate) {
                            // START held during pico-launcher boot selects USB update mode.
                            while (menu_buttons() & MENU_BTN_START) sleep_ms(10);
                            prev_buttons = menu_buttons();
                            const FRESULT fr = return_to_launcher ? f_unlink("/.firmware") : FR_OK;
                            if (fr == FR_OK || fr == FR_NO_FILE) {
                                replay_stop();
                                save_config();
                                nes_safe_reset();
                            }
                            menu_message("Cannot remove /.firmware");
                            last_visible_count = -1;
                            prev_buttons = menu_buttons();
                        }
                        break;
                    default:
                        break;
                }
                if (nullptr != item->callback && activate) {
                    if (item->type == GAME_INI) {
                        item->callback();
                        find_game_ini();
                    }
                    else exit = item->callback();
                }
            }
            static char result[80];
            switch (item->type) {
                case INT:
                    snprintf(result, TEXTMODE_COLS, item->text, *(uint8_t *)item->value);
                    break;
                case ARRAY:
                    snprintf(result, TEXTMODE_COLS, item->text, item->value_list[*(uint8_t *)item->value]);
                    break;
                case TEXT:
                    snprintf(result, TEXTMODE_COLS, item->text, item->value);
                    break;
                case GAME_INI:
                    snprintf(result, TEXTMODE_COLS, "%s", game_ini_linked ? "Unlink game palette  "
                                                                          : "Link palette to game ");
                    break;
                case HARD_RESET:
                    snprintf(result, TEXTMODE_COLS, "%s", return_to_launcher ? "Return to launcher" : item->text);
                    break;
                case CLOCKS: // as in pico-gameboy; padded: drawn over the previous line
                    snprintf(result, TEXTMODE_COLS, "Clocks: %u MHz, flash %lu MHz  ", (unsigned)clocks_now.cpu,
                             (unsigned long)((clocks_flash_hz() + MHZ / 2) / MHZ));
                    break;
                default:
                    snprintf(result, TEXTMODE_COLS, "%s", item->text);
            }
            draw_text(result, x, y, color, bg_color);
        }
        if ((pressed & MENU_BTN_BACK) ||
            ((pressed & MENU_BTN_SELECT) && !(held & MENU_BTN_START))) {
            exit = true;
        }
        #ifdef TFT
        if (INVERSION != settings.inversion) {
            save_config();
            nes_safe_reset();
        }
        #endif
    }
    graphics_set_flashmode(settings.flash_line, settings.flash_frame);
#if SOFTTV
    graphics_set_tv(settings.tv_system == 0, settings.tv_color,
                    settings.tv_shift_lines, settings.tv_shift_half_frame);
#endif
    if (running) InfoNES_SetRegion(detect_nes_region()); // timing may have been changed in the menu

    const uint8_t palette_after[4] = { settings.nes_palette, settings.custom_base,
                                       (uint8_t)(settings.custom_hue >> 1), settings.custom_sat };
    if (memcmp(palette_before, palette_after, sizeof(palette_after)) != 0) {
        palette_temp_active = false;
        // a game's linked palette changed in the menu stays the game's one
        if (palette_from_game && game_ini_linked) write_game_palette_ini();
    }
    updatePalette(settings.palette);
    if (running && !select_rom && pending == PENDING_NONE) set_game_graphics_mode();
    save_config();
    return select_rom ? ROM_SELECT : 0;
}


int InfoNES_LoadFrame() {
    // Require BOTH buttons released before accepting another Start+Select.
    // This avoids reopening the menu when one key is held or released later.
    static bool menu_hotkey_armed = true;
    const uint8_t held = menu_buttons();
    const bool start = (held & MENU_BTN_START) != 0;
    const bool select = (held & MENU_BTN_SELECT) != 0;
    if (!start && !select)
        menu_hotkey_armed = true;
    handle_palette_hotkeys();
    if (filebrowser_toggle_requested) { // F10: the browser over the game
        filebrowser_toggle_requested = false;
        pending = PENDING_BROWSER;
        return -2;
    }
    if (menu_hotkey_armed && start && select) {
        menu_hotkey_armed = false;
        const uint64_t menu_started_at = time_us_64();
        const int result = menu(true);
        if (demo_active && demo_game_started_at) { // the menu does not eat the Demo time
            const uint64_t pause = time_us_64() - menu_started_at;
            demo_game_started_at += pause;
            demo_title_until += pause;
        }
        if (result == ROM_SELECT) {
            pending = PENDING_BROWSER;
            return -2;
        }
        if (pending != PENDING_NONE) return -2; // Start/Play recording, Start Demo
    }
    if (demo_active && demo_game_started_at) {
        const uint8_t idx = settings.demo_duration < count_of(demo_seconds) ? settings.demo_duration : 0;
        if (time_us_64() - demo_game_started_at >= (uint64_t)demo_seconds[idx] * 1000000ull) {
            pending = PENDING_DEMO_NEXT;
            return -2;
        }
    }
    osd_update();
    frames++;
#if PICO_RP2350
    picture_ready();
#else
    picture_sync();
#endif

    return 0;
}

// connection is possible 00->00 (external pull down)
static int test_0000_case(uint32_t pin0, uint32_t pin1, int res) {
    gpio_init(pin0);
    gpio_set_dir(pin0, GPIO_OUT);
    sleep_ms(33);
    gpio_put(pin0, 1);

    gpio_init(pin1);
    gpio_set_dir(pin1, GPIO_IN);
    gpio_pull_down(pin1); /// external pulled down (so, just to ensure)
    sleep_ms(33);
    if ( gpio_get(pin1) ) { // 1 -> 1, looks really connected
        res |= (1 << 5) | 1;
    }
    gpio_deinit(pin0);
    gpio_deinit(pin1);
    return res;
}

// connection is possible 01->01 (no external pull up/down)
static int test_0101_case(uint32_t pin0, uint32_t pin1, int res) {
    gpio_init(pin0);
    gpio_set_dir(pin0, GPIO_OUT);
    sleep_ms(33);
    gpio_put(pin0, 1);

    gpio_init(pin1);
    gpio_set_dir(pin1, GPIO_IN);
    gpio_pull_down(pin1);
    sleep_ms(33);
    if ( gpio_get(pin1) ) { // 1 -> 1, looks really connected
        res |= (1 << 5) | 1;
    }
    gpio_deinit(pin0);
    gpio_deinit(pin1);
    return res;
}

// connection is possible 11->11 (externally pulled up)
static int test_1111_case(uint32_t pin0, uint32_t pin1, int res) {
    gpio_init(pin0);
    gpio_set_dir(pin0, GPIO_OUT);
    sleep_ms(33);
    gpio_put(pin0, 0);

    gpio_init(pin1);
    gpio_set_dir(pin1, GPIO_IN);
    gpio_pull_up(pin1); /// external pulled up (so, just to ensure)
    sleep_ms(33);
    if ( !gpio_get(pin1) ) { // 0 -> 0, looks really connected
        res |= 1;
    }
    gpio_deinit(pin0);
    gpio_deinit(pin1);
    return res;
}

static int testPins(uint32_t pin0, uint32_t pin1) {
    int res = 0b000000;
    /// do not try to test butter psram this way
#ifdef BUTTER_PSRAM_GPIO
    if (pin0 == BUTTER_PSRAM_GPIO || pin1 == BUTTER_PSRAM_GPIO) return res;
#endif
    if (pin0 == PICO_DEFAULT_LED_PIN || pin1 == PICO_DEFAULT_LED_PIN) return res; // LED
    if (pin0 == 23 || pin1 == 23) return res; // SMPS Power
    if (pin0 == 24 || pin1 == 24) return res; // VBus sense
    // try pull down case (passive)
    gpio_init(pin0);
    gpio_set_dir(pin0, GPIO_IN);
    gpio_pull_down(pin0);
    gpio_init(pin1);
    gpio_set_dir(pin1, GPIO_IN);
    gpio_pull_down(pin1);
    sleep_ms(33);
    int pin0vPD = gpio_get(pin0);
    int pin1vPD = gpio_get(pin1);
    gpio_deinit(pin0);
    gpio_deinit(pin1);
    /// try pull up case (passive)
    gpio_init(pin0);
    gpio_set_dir(pin0, GPIO_IN);
    gpio_pull_up(pin0);
    gpio_init(pin1);
    gpio_set_dir(pin1, GPIO_IN);
    gpio_pull_up(pin1);
    sleep_ms(33);
    int pin0vPU = gpio_get(pin0);
    int pin1vPU = gpio_get(pin1);
    gpio_deinit(pin0);
    gpio_deinit(pin1);

    res = (pin0vPD << 4) | (pin0vPU << 3) | (pin1vPD << 2) | (pin1vPU << 1);

    if (pin0vPD == 1) {
        if (pin0vPU == 1) { // pin0vPD == 1 && pin0vPU == 1
            if (pin1vPD == 1) { // pin0vPD == 1 && pin0vPU == 1 && pin1vPD == 1
                if (pin1vPU == 1) { // pin0vPD == 1 && pin0vPU == 1 && pin1vPD == 1 && pin1vPU == 1
                    // connection is possible 11->11 (externally pulled up)
                    return test_1111_case(pin0, pin1, res);
                } else { // pin0vPD == 1 && pin0vPU == 1 && pin1vPD == 1 && pin1vPU == 0
                    // connection is impossible
                    return res;
                }
            } else { // pin0vPD == 1 && pin0vPU == 1 && pin1vPD == 0
                if (pin1vPU == 1) { // pin0vPD == 1 && pin0vPU == 1 && pin1vPD == 0 && pin1vPU == 1
                    // connection is impossible
                    return res;
                } else { // pin0vPD == 1 && pin0vPU == 1 && pin1vPD == 0 && pin1vPU == 0
                    // connection is impossible
                    return res;
                }
            }
        } else {  // pin0vPD == 1 && pin0vPU == 0
            if (pin1vPD == 1) { // pin0vPD == 1 && pin0vPU == 0 && pin1vPD == 1
                if (pin1vPU == 1) { // pin0vPD == 1 && pin0vPU == 0 && pin1vPD == 1 && pin1vPU == 1
                    // connection is impossible
                    return res;
                } else { // pin0vPD == 1 && pin0vPU == 0 && pin1vPD == 1 && pin1vPU == 0
                    // connection is possible 10->10 (pulled up on down, and pulled down on up?)
                    return res |= (1 << 5) | 1; /// NOT SURE IT IS POSSIBLE TO TEST SUCH CASE (TODO: think about real cases)
                }
            } else { // pin0vPD == 1 && pin0vPU == 0 && pin1vPD == 0
                if (pin1vPU == 1) { // pin0vPD == 1 && pin0vPU == 0 && pin1vPD == 0 && pin1vPU == 1
                    // connection is impossible
                    return res;
                } else { // pin0vPD == 1 && pin0vPU == 0 && pin1vPD == 0 && pin1vPU == 0
                    // connection is impossible
                    return res;
                }
            }
        }
    } else { // pin0vPD == 0
        if (pin0vPU == 1) { // pin0vPD == 0 && pin0vPU == 1
            if (pin1vPD == 1) { // pin0vPD == 0 && pin0vPU == 1 && pin1vPD == 1
                if (pin1vPU == 1) { // pin0vPD == 0 && pin0vPU == 1 && pin1vPD == 1 && pin1vPU == 1
                    // connection is impossible
                    return res;
                } else { // pin0vPD == 0 && pin0vPU == 1 && pin1vPD == 1 && pin1vPU == 0
                    // connection is impossible
                    return res;
                }
            } else { // pin0vPD == 0 && pin0vPU == 1 && pin1vPD == 0
                if (pin1vPU == 1) { // pin0vPD == 0 && pin0vPU == 1 && pin1vPD == 0 && pin1vPU == 1
                    // connection is possible 01->01 (no external pull up/down)
                    return test_0101_case(pin0, pin1, res);
                } else { // pin0vPD == 0 && pin0vPU == 1 && pin1vPD == 0 && pin1vPU == 0
                    // connection is impossible
                    return res;
                }
            }
        } else {  // pin0vPD == 0 && pin0vPU == 0
            if (pin1vPD == 1) { // pin0vPD == 0 && pin0vPU == 0 && pin1vPD == 1
                if (pin1vPU == 1) { // pin0vPD == 0 && pin0vPU == 0 && pin1vPD == 1 && pin1vPU == 1
                    // connection is impossible
                    return res;
                } else { // pin0vPD == 0 && pin0vPU == 0 && pin1vPD == 1 && pin1vPU == 0
                    // connection is impossible
                    return res;
                }
            } else { // pin0vPD == 0 && pin0vPU == 0 && pin1vPD == 0
                if (pin1vPU == 1) { // pin0vPD == 0 && pin0vPU == 0 && pin1vPD == 0 && pin1vPU == 1
                    // connection is impossible
                    return res;
                } else { // pin0vPD == 0 && pin0vPU == 0 && pin1vPD == 0 && pin1vPU == 0
                    // connection is possible 00->00 (externally pulled down)
                    return test_0000_case(pin0, pin1, res);
                }
            }
        }
    }
    return res;
}

int main() {
    activity_led_init(); // the LED: SD card and flash erase/program only
    // the default directory (set here: not 768 bytes of .data)
    strcpy(rom_dir, "\\NES");
    strcpy(demo_dir, "\\NES");
    strcpy(fb_location.directory, "\\NES");
    /* The Resident's menu request, before take_owner() clears it: an older
       Resident, or a firmware it does not hand ownership to, gets the
       legacy MENU_READY, which take_owner() discards. */
    const uint32_t launcher_request = ch_handoff_pending();
    const bool launcher_menu_request = launcher_request == CH_HANDOFF_MENU_READY ||
                                       launcher_request == CH_HANDOFF_OWNER_MENU_READY;
    launcher_owner = ch_launcher_take_owner((uint32_t)(uintptr_t)&__flash_binary_start);
#if CH_EMBEDDED_RESIDENT
    nes_run_install_order();
#endif
    detect_flash_size();
    const bool clocks_reset = clocks_reset_magic == CLOCKS_RESET_MAGIC;
    clocks_reset_magic = 0;
    if (!clocks_set(clocks_default.cpu, clocks_default.flash, clocks_default.voltage))
        clocks_now.cpu = (uint16_t)(clock_get_hz(clk_sys) / MHZ);

    /* Configure QMI CS1 before either core starts using ROM pointers.  On
     * RP2040 or boards without PSRAM, the loader retains its Flash fallback. */
    nes_psram_init();

    #if defined(VGA) || defined(HDMI) // SELECT_VGA lives in vga-nextgen: not linked for TFT / TV / SOFTTV
#if ZERO2
    SELECT_VGA = false; // RP2350-PiZero has only mini-HDMI, no VGA
#else
    uint8_t link = testPins(VGA_BASE_PIN, VGA_BASE_PIN + 1);
    SELECT_VGA = (link == 0) || (link == 0x1F);
#endif
    #endif

    memset(&SCREEN[0][0], 0, sizeof SCREEN);

    /* Common's keyboard, gamepads (NES, I2C, USB) and USB host: polled on
       core1 (render_core), initialized here, before the other PIO users
       claim their machines */
    ch_keyboard_set_report_hook(process_kbd_report);
    ch_services_input_use_core1();
    ch_services_input_init();
#if PICO_RP2350
    /* QSPI PSRAM CS1 is the second NES pad's data pin on some boards
       (RP2350 Pi Zero: GPIO 8): the pad may not take it from the PSRAM. */
    if (nes_psram_cs1_gpio() >= 0)
        gpio_set_function((uint)nes_psram_cs1_gpio(), GPIO_FUNC_XIP_CS1);
#endif

    if (sd_mount() == FR_OK) {
        f_mkdir(HOME_DIR);
        load_config();
#if CH_EMBEDDED_RESIDENT
        if (launcher_install_failed) f_unlink(CH_HANDOFF_REQUEST_FILE);
#endif
    }
#if SOFTTV
    graphics_set_tv(settings.tv_system == 0, settings.tv_color,
                    settings.tv_shift_lines, settings.tv_shift_half_frame);
    graphics_set_tv_shift(settings.tv_left);
#endif

    sem_init(&vga_start_semaphore, 0, 1);
    multicore_launch_core1(render_core);
    sem_release(&vga_start_semaphore);
    // Do not draw the first menu before the video driver has its text buffer:
    // draw_text() into a NULL text_buffer is lost (the file browser frame is drawn only once).
    while (!render_ready) tight_loop_contents();

    // Give the input poller time to sample SELECT on startup.
    sleep_ms(100);
    if (clocks_reset || gamepad1_bits.select || keyboard_bits.select) {
        clocks_save_config(); // Ctrl+Home / Select at power-on: the firmware's clocks
    } else {
        clock_settings_t saved;
        if (clocks_load_config(saved) && !(saved == clocks_now))
            clocks_apply(saved);
    }

    // The cartridge kept in flash, unless the last start of it did not finish
    if (flash_rom_valid()) {
        rom_filename = (const char *)(XIP_BASE + FLASH_TARGET_OFFSET);
        rom = (const uint8_t *)(XIP_BASE + FLASH_TARGET_OFFSET + FLASH_SECTOR_SIZE);
        rom_loaded(rom_filename);
        snprintf(fb_location.directory, sizeof(fb_location.directory), "%s", rom_dir);
        snprintf(fb_location.filename, sizeof(fb_location.filename), "%s", rom_name);
    }
    /* The launcher asks for the menu (Return to launcher removed /.firmware,
       and the Resident hands an ABI firmware its own menu): the browser, not
       the cartridge in flash. */
    bool start_from_game = game_loaded && !launcher_menu_request &&
                           !is_start_locked() && parseROM(reinterpret_cast<const uint8_t *>(rom));
#if CH_EMBEDDED_RESIDENT
    if (launcher_install_failed) start_from_game = false; // the browser tells why
#endif
    lock_start();
    while (true) {
        start_from_game = InfoNES_Main(start_from_game) && !nes_video_failed;
        nes_video_failed = false;
    }
}
