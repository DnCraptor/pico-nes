#pragma once
/* The built-in LED: on while the SD card is accessed or the flash is erased
 * or programmed (activity_led.c); XIP reads do not touch it. */
#ifdef __cplusplus
extern "C" {
#endif
void activity_led_init(void);
#ifdef __cplusplus
}
#endif
