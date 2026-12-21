/* The built-in LED of the murmHandheld emulators (Game Boy, WonderSwan, NES,
 * Gamate, Supervision) shows the work with the external storage:
 *   - on while the SD card is accessed (the FatFs disk_* calls),
 *   - on while the flash is erased or programmed,
 *   - off otherwise.
 * Reads through XIP (the flash, the QSPI PSRAM) do not touch it.
 * The calls are wrapped at link time (-Wl,--wrap=..., see CMakeLists.txt). */
#include <pico.h>
#include <hardware/gpio.h>
#include "ff.h"
#include "diskio.h"
#include "activity_led.h"

#ifdef PICO_DEFAULT_LED_PIN
#define LED_SET(on) gpio_put(PICO_DEFAULT_LED_PIN, on)
#else
#define LED_SET(on) ((void)0)
#endif

void activity_led_init(void) {
#ifdef PICO_DEFAULT_LED_PIN
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    gpio_put(PICO_DEFAULT_LED_PIN, false);
#endif
}

DSTATUS __real_disk_initialize(BYTE pdrv);
DRESULT __real_disk_read(BYTE pdrv, BYTE *buff, LBA_t sector, UINT count);
DRESULT __real_disk_write(BYTE pdrv, const BYTE *buff, LBA_t sector, UINT count);
DRESULT __real_disk_ioctl(BYTE pdrv, BYTE cmd, void *buff);

DSTATUS __wrap_disk_initialize(BYTE pdrv) {
    LED_SET(true);
    const DSTATUS result = __real_disk_initialize(pdrv);
    LED_SET(false);
    return result;
}

DRESULT __wrap_disk_read(BYTE pdrv, BYTE *buff, LBA_t sector, UINT count) {
    LED_SET(true);
    const DRESULT result = __real_disk_read(pdrv, buff, sector, count);
    LED_SET(false);
    return result;
}

DRESULT __wrap_disk_write(BYTE pdrv, const BYTE *buff, LBA_t sector, UINT count) {
    LED_SET(true);
    const DRESULT result = __real_disk_write(pdrv, buff, sector, count);
    LED_SET(false);
    return result;
}

DRESULT __wrap_disk_ioctl(BYTE pdrv, BYTE cmd, void *buff) {
    LED_SET(true);
    const DRESULT result = __real_disk_ioctl(pdrv, cmd, buff);
    LED_SET(false);
    return result;
}

/* Called with XIP off (interrupts disabled): these wrappers run from RAM. */
void __real_flash_range_erase(uint32_t flash_offs, size_t count);
void __real_flash_range_program(uint32_t flash_offs, const uint8_t *data, size_t count);

void __not_in_flash_func(__wrap_flash_range_erase)(uint32_t flash_offs, size_t count) {
    LED_SET(true);
    __real_flash_range_erase(flash_offs, count);
    LED_SET(false);
}

void __not_in_flash_func(__wrap_flash_range_program)(uint32_t flash_offs, const uint8_t *data,
                                                     size_t count) {
    LED_SET(true);
    __real_flash_range_program(flash_offs, data, count);
    LED_SET(false);
}
