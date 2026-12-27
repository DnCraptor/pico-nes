// fxPressedV: keyboard Ctrl/Alt + F1..F8 event; this bit marks load (Alt).
#define FX_LOAD 0x80

enum PALETTES {
    RGB333,
    RBG222,
};

enum INPUT {
    KEYBOARD,
    GAMEPAD1,
    GAMEPAD2,
    COMBINED,
};

typedef struct __attribute__((__packed__)) {
    uint8_t version;
    bool show_fps;
    bool flash_line;
    bool flash_frame;
    PALETTES palette;
    uint8_t snd_vol;
    INPUT player_1_input;
    INPUT player_2_input;
    uint8_t nes_palette;
    bool swap_ab;
    bool inversion;
    uint8_t tv_system; // TV-SOFT: 0 - PAL, 1 - NTSC
    bool tv_color;     // TV-SOFT: colour on/off
    uint8_t nes_timing; // 0 - auto (ROM header), 1 - NTSC, 2 - PAL, 3 - Dendy
    uint8_t tv_shift_lines;      // TV-SOFT: 0 - NO, 1 - YES
    uint8_t tv_shift_half_frame; // TV-SOFT: 0 - NO, 1 - YES
    // version 5: the murmHandheld standard
    uint8_t demo_duration; // 15 s .. 10 min
    uint8_t demo_name;     // Demo name OSD
    uint8_t demo_timer;    // Demo timer OSD
    uint8_t custom_base;   // CUSTOM palette: the palette it turns
    uint16_t custom_hue;   // CUSTOM palette: 0..359 degrees
    uint8_t custom_sat;    // CUSTOM palette: 50..150 %
    uint8_t overscan;      // 1 - the edges a TV hides are black
    uint8_t double_buffer; // RP2350: 1 - only complete frames are shown
    uint8_t tv_left;       // TV-SOFT: the picture to the left, 0..16 pixels
} SETTINGS;
