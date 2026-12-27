#ifdef __cplusplus
extern "C" {
#endif

#include "stdbool.h"
#include "stdio.h"
#include "stdint.h"

extern bool SELECT_VGA;

#ifdef TFT
#include "st7789.h"
#endif
#ifdef HDMI
#include "hdmi.h"
void hdmi_graphics_set_palette(uint8_t i, uint32_t color888);
void hdmi_graphics_init();
#endif
#ifdef VGA
#include "vga.h"
#endif
#ifdef TV
#include "tv.h"
#endif
#ifdef SOFTTV
#include "tv-software.h"
#endif
#include "font6x8.h"
#include "font8x8.h"
#include "font8x16.h"
#ifndef RGB888
#define RGB888(r, g, b) (((r) << 16) | ((g) << 8 ) | (b))
#endif
enum graphics_mode_t {
    TEXTMODE_DEFAULT,
    GRAPHICSMODE_DEFAULT,

    TEXTMODE_53x30,

    TEXTMODE_160x100,

    CGA_160x200x16,
    CGA_320x200x4,
    CGA_640x200x2,

    TGA_320x200x16,
    EGA_320x200x16x4,
    VGA_320x240x256,
    VGA_320x200x256x4,
    // planar VGA
};
void hdmi_graphics_set_mode(enum graphics_mode_t mode);
size_t getCols();

// Буффер текстового режима
extern uint8_t* text_buffer;

void graphics_init();

void graphics_set_mode(enum graphics_mode_t mode);

void graphics_set_buffer(uint8_t* buffer, uint16_t width, uint16_t height);

void graphics_set_offset(int x, int y);

void graphics_set_palette(uint8_t i, uint32_t color);

void graphics_set_textbuffer(uint8_t* buffer);

void graphics_set_bgcolor(uint32_t color888);

void graphics_set_flashmode(bool flash_line, bool flash_frame);

void draw_text(const char string[81], uint32_t x, uint32_t y, uint8_t color, uint8_t bgcolor);
void draw_window(const char title[81], uint32_t x, uint32_t y, uint32_t width, uint32_t height);

void clrScr(uint8_t color);

/* After a clk_sys change (the Clocks menu): the video PIO dividers */
void adjust_clk(void);

/* time_us_32() of the moment a frame of the game must be complete for, set by the
   video driver once per picture.  RP2350: the start of the display frame, below.
   RP2040: the last line of the picture has been shown; the only buffer is drawn
   while it is shown, a little ahead of the display. */
extern volatile uint32_t graphics_frame_us;

#if PICO_RP2350
/* The picture buffer may change at every frame ("Double buffer").  A video
   driver calls graphics_frame_start() before the first line of its frame, with
   the address of the pointer graphics_set_buffer() sets, and shows the buffer
   it gets to the end of the frame. */
extern uint8_t *volatile graphics_shown_buffer;    // on the screen now
extern volatile uint32_t graphics_frame_period64;  // 64 frames in us; no value yet: far from any real one
uint8_t *graphics_frame_start(uint8_t *const volatile *next);
#endif

#ifdef __cplusplus
}
#endif
