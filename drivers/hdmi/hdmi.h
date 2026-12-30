#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "inttypes.h"
#include "stdbool.h"

#include "hardware/pio.h"

#define PIO_VIDEO pio0
#define PIO_VIDEO_ADDR pio0
#define VIDEO_DMA_IRQ (DMA_IRQ_0)

#ifndef HDMI_BASE_PIN
#define HDMI_BASE_PIN (6)
#endif

#if defined(ZERO) || defined(ZERO2)
    #define HDMI_PIN_RGB_notBGR (0)
    #define HDMI_PIN_invert_diffpairs (0)
    #define beginHDMI_PIN_data (HDMI_BASE_PIN)
    #define beginHDMI_PIN_clk (HDMI_BASE_PIN+6)
#else
    #define HDMI_PIN_RGB_notBGR (1)
    #define HDMI_PIN_invert_diffpairs (1)
    #define beginHDMI_PIN_data (HDMI_BASE_PIN+2)
    #define beginHDMI_PIN_clk (HDMI_BASE_PIN)
#endif

#define TEXTMODE_COLS 53
#define TEXTMODE_ROWS 30

#define RGB888(r, g, b) ((r<<16) | (g << 8 ) | b )

// TODO: Сделать настраиваемо
static const uint8_t textmode_palette[16] = {
    200, 201, 202, 203, 204, 205, 206, 207, 208, 209, 210, 211, 212, 213, 214, 215
};

void graphics_set_flashmode(bool flash_line, bool flash_frame);

/* "HDMI line" of the Clocks menu.  true: a whole PIO divider at any CPU clock,
   and a line as much longer.  In effect after adjust_clk(). */
void hdmi_set_long_line(bool on);
uint32_t hdmi_line_pixels(void); // the whole line as it is sent now

#ifdef __cplusplus
}
#endif
