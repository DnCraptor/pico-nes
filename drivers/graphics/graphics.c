#include "graphics.h"
#include <string.h>

volatile uint32_t graphics_frame_us;

#if PICO_RP2350
#include "pico.h"
#include "hardware/sync.h"
#include "hardware/timer.h"

uint8_t *volatile graphics_shown_buffer;
volatile uint32_t graphics_frame_period64;

uint8_t *__not_in_flash_func(graphics_frame_start)(uint8_t *const volatile *next) {
    static uint32_t frames = 0, counted_from = 0;
    uint8_t *buffer;
    /* The other core sets *next and then reads graphics_shown_buffer; here it is
       the other way round.  So at least one of the two sees the other's write,
       and the buffer taken here is never the one chosen there to draw in. */
    do {
        buffer = *next;
        graphics_shown_buffer = buffer;
        __dmb();
    } while (buffer != *next);

    const uint32_t now = time_us_32();
    graphics_frame_us = now;
    if ((++frames & 63u) == 0) {
        graphics_frame_period64 = now - counted_from;
        counted_from = now;
    }
    return buffer;
}
#endif

void draw_text(const char string[TEXTMODE_COLS + 1], uint32_t x, uint32_t y, uint8_t color, uint8_t bgcolor) {
    uint8_t* t_buf = text_buffer + TEXTMODE_COLS * 2 * y + 2 * x;
    for (int xi = TEXTMODE_COLS * 2; xi--;) {
        if (!*string) break;
        *t_buf++ = *string++;
        *t_buf++ = bgcolor << 4 | color & 0xF;
    }
}

void draw_window(const char title[TEXTMODE_COLS + 1], uint32_t x, uint32_t y, uint32_t width, uint32_t height) {
    char line[width + 1];
    memset(line, 0, sizeof line);
    width--;
    height--;
    // Рисуем рамки

    memset(line, 0xCD, width); // ═══


    line[0] = 0xC9; // ╔
    line[width] = 0xBB; // ╗
    draw_text(line, x, y, 11, 1);

    line[0] = 0xC8; // ╚
    line[width] = 0xBC; //  ╝
    draw_text(line, x, height + y, 11, 1);

    memset(line, ' ', width);
    line[0] = line[width] = 0xBA;

    for (int i = 1; i < height; i++) {
        draw_text(line, x, y + i, 11, 1);
    }

    snprintf(line, width - 1, " %s ", title);
    draw_text(line, x + (width - strlen(line)) / 2, y, 14, 3);
}
