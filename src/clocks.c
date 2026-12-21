/* Clock controller ported from pico-gameboy (via pico-gamate). */
#include "clocks.h"

#include <pico/stdlib.h>
#include <hardware/clocks.h>
#include <hardware/sync.h>
#include <hardware/vreg.h>
#if PICO_RP2350
#include <hardware/structs/qmi.h>
#else
#include <hardware/structs/ssi.h>
#include <hardware/structs/vreg_and_chip_reset.h>
#endif

static uint32_t flash_setting = CLOCKS_FLASH_DEFAULT;
static uint32_t flash_divisor;
static uint32_t clk_hz;

#if PICO_RP2350
/* As in pico-gameboy: allow a small overshoot for integer division. */
static uint32_t __not_in_flash_func(divisor_for)(const uint32_t clock_hz) {
    const uint32_t max_hz = flash_setting * 1000000u;
    uint32_t d = (clock_hz + max_hz - (max_hz >> 4) - 1u) / max_hz;
    if (d < 2u) d = 2u;
    if (d > 255u) d = 255u;
    return d;
}

/* Sample the flash data at the falling SCK edge (RXDELAY = the divisor in
 * half clk_sys cycles, at most 7), as the SDK boot2 and the bootrom do; the
 * old ~4 ns was too early for W25Q128FV (25% drive, tCLQV 6-7 ns).  Above
 * 100 MHz add a clk_sys cycle of chip select setup (tSLCH 5 ns). */
static void __no_inline_not_in_flash_func(flash_timing_set)(const uint32_t clock_hz, const uint32_t d) {
    const uint32_t rx = d < 7u ? d : 7u;
    const uint32_t setup = clock_hz / d > 100000000u ? 1u : 0u;
    qmi_hw->m[0].timing = 0x60007000u |
                          setup << QMI_M0_TIMING_SELECT_SETUP_LSB |
                          rx << QMI_M0_TIMING_RXDELAY_LSB |
                          d << QMI_M0_TIMING_CLKDIV_LSB;
    __asm volatile ("dsb; isb" ::: "memory");
}

static int voltage_in_use = -1;

static enum vreg_voltage voltage_for(const uint32_t cpu_mhz, const int voltage) {
    if (voltage != CLOCKS_VOLTAGE_AUTO) return (enum vreg_voltage)voltage;
    return cpu_mhz > 378u ? VREG_VOLTAGE_1_70 : VREG_VOLTAGE_1_60;
}

static uint32_t voltage_mv(const int v) {
    static const uint16_t high[] = { 1350, 1400, 1500, 1600, 1650, 1700, 1800, 1900, 2000,
                                     2350, 2500, 2650, 2800, 3000, 3150, 3300 };
    if (v < 0) return 1100;
    if (v <= VREG_VOLTAGE_1_30) return 550u + 50u * (uint32_t)v;
    const unsigned i = (unsigned)v - VREG_VOLTAGE_1_30 - 1u;
    return i < sizeof high / sizeof high[0] ? high[i] : 0;
}
#else
static uint32_t __not_in_flash_func(divisor_for)(const uint32_t clock_hz) {
    (void)clock_hz;
    uint32_t d = flash_setting;
    d += d & 1u;
    if (d < 2u) d = 2u;
    if (d > 254u) d = 254u;
    return d;
}

static void __no_inline_not_in_flash_func(flash_timing_set)(const uint32_t clock_hz, const uint32_t d) {
    (void)clock_hz;
    ssi_hw->ssienr = 0;
    ssi_hw->baudr = d;
    ssi_hw->ssienr = 1;
}
#endif

/* Core 1 is locked out during the timing transition. The larger
 * of the old/new clk_sys determines the intermediate flash divider. */
static void __no_inline_not_in_flash_func(clocks_switch)(const uint32_t old_hz,
    const uint32_t new_hz, const uint32_t vco, const uint pd1, const uint pd2) {
    const uint32_t ints = save_and_disable_interrupts();
    const uint32_t hi = new_hz > old_hz ? new_hz : old_hz;
    flash_timing_set(hi, divisor_for(hi));
    if (new_hz != old_hz)
        set_sys_clock_pll(vco, pd1, pd2);
    clk_hz = new_hz;
    flash_divisor = divisor_for(new_hz);
    flash_timing_set(new_hz, flash_divisor);
    restore_interrupts(ints);
}

bool clocks_set(const uint32_t cpu_mhz, const uint32_t flash, const int voltage) {
    uint vco, pd1, pd2;
    if (cpu_mhz == 0 || flash == 0 ||
        !check_sys_clock_khz(cpu_mhz * 1000u, &vco, &pd1, &pd2))
        return false;

    const uint32_t old_hz = clock_get_hz(clk_sys);
    const uint32_t new_hz = cpu_mhz * 1000000u;
#if PICO_RP2350
    const enum vreg_voltage v = voltage_for(cpu_mhz, voltage);
    const bool v_up = voltage_mv(v) > voltage_mv(voltage_in_use);
    vreg_disable_voltage_limit();
    if (v_up) {
        vreg_set_voltage(v);
        voltage_in_use = v;
        sleep_ms(10);
    }
#else
    (void)voltage;
    hw_set_bits(&vreg_and_chip_reset_hw->vreg, VREG_AND_CHIP_RESET_VREG_VSEL_BITS);
    if (new_hz > old_hz) sleep_ms(33);
#endif

    flash_setting = flash;
    clocks_switch(old_hz, new_hz, vco, pd1, pd2);

#if PICO_RP2350
    if (!v_up && v != voltage_in_use) {
        vreg_set_voltage(v);
        voltage_in_use = v;
    }
#endif
    return true;
}

uint32_t clocks_flash_hz(void) {
    return flash_divisor ? clk_hz / flash_divisor : 0;
}

uint32_t clocks_voltage_mv(void) {
#if PICO_RP2350
    return voltage_in_use < 0 ? 0 : voltage_mv(voltage_in_use);
#else
    return flash_divisor ? 1300u : 0;
#endif
}

void __no_inline_not_in_flash_func(clocks_flash_restore)(void) {
    if (flash_divisor) flash_timing_set(clk_hz, flash_divisor);
}
