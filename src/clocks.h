#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* RP2350: flash clock limit in MHz. RP2040: the boot2 SSI divider. */
#if PICO_RP2350
#define CLOCKS_FLASH_DEFAULT 84u // pico-nes ran its flash at up to 88 MHz
#else
#define CLOCKS_FLASH_DEFAULT 4u
#endif
#define CLOCKS_VOLTAGE_AUTO (-1)

/* The caller must lock out core 1 and update peripheral dividers afterwards.
 * Returns false without changing clocks if the PLL cannot make cpu_mhz. */
bool clocks_set(uint32_t cpu_mhz, uint32_t flash, int voltage);
uint32_t clocks_flash_hz(void);
uint32_t clocks_voltage_mv(void);
/* Restore the XIP divider immediately after a flash operation, from RAM. */
void clocks_flash_restore(void);

#ifdef __cplusplus
}
#endif
