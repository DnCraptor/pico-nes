

# pico-nes
Raspberry Pi Pico NES (Nintendo Entertainment System) / Dendy Emulator for [MURMULATOR](https://github.com/AlexEkb4ever/MURMULATOR_classical_scheme) devboard 

[![Build and create a release when tag is pushed](https://github.com/xrip/pico-nes/actions/workflows/BuildAndRelease.yml/badge.svg)](https://github.com/xrip/pico-nes/actions/workflows/BuildAndRelease.yml)


<img src="https://img001.prntscr.com/file/img001/oFZiPeAETB6Pes5C0NGyWg.png" width="400"> <img src="https://img001.prntscr.com/file/img001/6xOwQx0uQLqURuGjo4GwSg.png" width="400">
<img src="https://img001.prntscr.com/file/img001/avmHNeQPT0mjt49Ds0imSA.png" width="400">


Murmulator devboard have MicroSD card slot, PS/2 keyboard input and VGA output

# Hardware needed
To get it working you should have an Murmulator (development) board with VGA output. Schematics available here at https://github.com/AlexEkb4ever/MURMULATOR_classical_scheme
![Murmulator Schematics](https://github.com/javavi/pico-infonesPlus/blob/main/assets/Murmulator-1_BSchem.JPG)

# pico-launcher

The file browser and the SD, keyboard and gamepad services come from the
`launcher` submodule (pico-launcher Common), as in the Game Boy, WonderSwan,
Gamate and Supervision emulators. Initialize it before building:

```
git submodule update --init launcher
```

Configure then checks out the current pico-launcher `main` in `launcher/`
(CMake option `LAUNCHER_FOLLOW_MAIN`, ON by default), so a launcher change
needs no new submodule revision here. Without network or with local changes
in `launcher/` the build uses what is checked out; `-DLAUNCHER_FOLLOW_MAIN=OFF`
builds the recorded revision (release builds).

A `.uf2` chosen in the browser is flashed by the launcher. When the launcher
started this firmware, it gets control at once. Otherwise (NES flashed by
BOOTSEL) the copy of the launcher inside this firmware is used: every build
for RP2040 and RP2350 carries one for its board and video, VGA-HDMI too. It
stays in the lower flash; only when a `.uf2` is chosen is it copied to the top
256 KB, where it flashes the `.uf2`. Starting NES writes nothing there.

What is already in the top flash is found first:

| Top flash | What happens |
| --- | --- |
| empty | the launcher is copied |
| the launcher | it is updated if it differs |
| Murmulator OS / MOS2 | it is kept; run the `.uf2` from the OS or by BOOTSEL |
| something else | NES asks; without a "Yes" nothing is written |

NES started by another loader (an older pico-launcher, Kickstart) asks whether to
replace it with the launcher of NES. "Yes" takes the start of the flash back from
that loader and copies the launcher as above. "No" writes nothing. Murmulator OS
is not replaced: one that flashes the firmwares itself (0.3.7 and newer, RP2040)
gets the `.uf2`, unless NES was flashed over it by BOOTSEL.

The `.uf2` of a launcher (v4 or newer, for the same chip) replaces the launcher
itself (since 332). It asks first; the installed firmware stays. Do not turn the
power off meanwhile: if it fails, the launcher is gone, and the board can be
flashed only from outside, by BOOTSEL.

# Builds

The name of a release file is `<board>-nes-<video>-<sound>-<version>.uf2`, for
example `m1p1-nes-VGA-HDMI-I2S-327.uf2`.

| Prefix | Board | Chip | Video | Sound |
| --- | --- | --- | --- | --- |
| `m1p1` | Murmulator 1.x | RP2040 | VGA-HDMI, VGA, TV, TV-SOFT, TFT-ST7789, TFT-ILI9341 | I2S, PWM |
| `m1p2` | Murmulator 1.x | RP2350 | the same | I2S, PWM |
| `m2p1` | Murmulator 2.0 | RP2040 | VGA-HDMI, VGA, TFT-ST7789, TFT-ILI9341 | I2S, PWM |
| `m2p2` | Murmulator 2.0 | RP2350 | the same | I2S, PWM |
| `PCp1` | Olimex RP2040-PICO-PC | RP2040 | VGA-HDMI (HDMI only on this board) | PWM |
| `PCp2` | Olimex RP2040-PICO-PC | RP2350 | the same | PWM |
| `z0p2` | Waveshare RP2350-PiZero | RP2350B | VGA-HDMI (HDMI only on this board) | I2S, PWM |

| Video | |
| --- | --- |
| VGA-HDMI | VGA or HDMI, found at power-on |
| VGA | VGA always, nothing is looked for |
| TV-SOFT | composite video, PAL or NTSC |
| TV | R, G, B and sync at the line rate of a TV, for an RGB input |
| TFT-ST7789, TFT-ILI9341 | SPI display with this controller |

| Sound | |
| --- | --- |
| I2S | TDA1387 DAC |
| PWM | PWM on the audio pins of the board |

To build one variant, comment out `set(HDMI ON)` and `set(I2S ON)` in
`CMakeLists.txt` (they are stronger than `-D`) and set the options:

```
cmake -G Ninja -B build -DCMAKE_BUILD_TYPE=MinSizeRel -DLAUNCHER_FOLLOW_MAIN=OFF \
  -DPICO_PLATFORM=rp2350 -DPICO_BOARD=murmulator2 -DHDMI=ON -DI2S=ON
cmake --build build
```

`PICO_BOARD` is `murmulator`, `murmulator2`, `olimex-pico-pc` or `rp2350pizero`,
`PICO_PLATFORM` is `rp2040` or `rp2350`. Video: `HDMI` (VGA-HDMI), `TV`,
`SOFTTV`, `TFT` (ST7789), `TFT` with `ILI9341`, none of them for VGA. Without
`I2S` the sound is PWM.

# Controls

Player 1 / Player 2 input sources (keyboard, gamepad 1, gamepad 2 or keyboard + gamepad 1 combined) are selected in the in-game menu.
"Swap AB <> BA" in the menu swaps A and B on both the keyboard and the gamepads.

## Gamepads
NES/Dendy/SNES gamepads (two ports), USB gamepads (XInput, DualShock 4 /
DualSense, HID pads; gamepad 1) and the murmulator I2C joysticks on the NES
connector (Wii, PCF8574/PCF8575 and MCP23017 button boards, NES and SEGA pads
through them; found at power-on) are read by Common.

| Gamepad | Action |
|---|---|
| D-pad / analog sticks (USB) | D-pad |
| A, B, START, SELECT | NES buttons |
| START + SELECT | Open the in-game menu |
| START + DOWN | Quick save (current slot) |
| START + UP | Quick load (current slot) |

Quick save/load works on both gamepads. Hold the direction first and then press START:
if START is pressed first, the game sees it alone for a frame and may pause.
After a quick save/load, START/UP/DOWN of that gamepad are hidden from the game until released.

## Keyboard (PS/2 or USB)

| Keys | Action |
|---|---|
| Arrows, W A S D, NumPad 8 4 6 2 5 (7 9 1 3 diagonals) | D-pad |
| Z, O, NumPad 0 | A |
| X, P, NumPad . | B |
| Enter, NumPad Enter | START |
| Backspace, Esc, NumPad + | SELECT |
| Enter + Backspace (START + SELECT) | Open the in-game menu |
| Ctrl + F1..F8 | Save to slot 1..8 (also makes it the current slot) |
| Alt + F1..F8 | Load from slot 1..8 (also makes it the current slot) |
| F6 | A random palette on the fly (shown only, nothing saved or linked) |
| F7 | A random CUSTOM palette, linked to the game |
| F8 | Link the palette on screen to the game |
| F9 | Default palette |
| F10 | Game -> browser -> settings -> game |
| Ctrl + Home | Restart with the firmware's clocks (also: SELECT held at power-on) |
| Ctrl + Alt + Del | Reboot the device |

## Saves
As in the other murmHandheld emulators, everything of the emulator is in
`/.config/nes/` on the SD card: save states (`<cartridge>.save`,
`<cartridge>_<slot>.save`), the settings
(`<platform>/<video>/emulator.cfg`, with `clocks.cfg`), the game palettes
and the recordings. States and settings of older versions (`\NES\*.save`,
`\NES\pico-nes.cfg`) are still read.
Game Genie codes are read from `<cartridge>.cht`: next to the cartridge or, when
there is none, in `/.config/nes/cheats/`.
The current slot is 0 at start-up: the menu Save/Load items use the slot shown there,
gamepad quick save/load uses the slot last selected with Ctrl/Alt + Fx or in the menu.

## File browser (pico-launcher Common)

| Key / button | Action |
|---|---|
| Enter / START | Open folder / run cartridge |
| R / P | Record / play the input of the cartridge under the cursor |
| SELECT / Backspace / Esc | Back to the previous cartridge |
| Pad B / X | Demo of this folder |
| F10 / START + SELECT | Settings |
| F1 | Help (more keys) |

## Menu (the murmHandheld order)
Return to game, Save state, Load state, Reset to ROM select, Start recording
game, Play recording game, Demo time / name OSD / timer OSD, Start Demo, the
settings (players, Swap AB, volume, video options, Double buffer (RP2350),
Overscan, NES Palette, Link palette to game, Timing, Game Genie, Clocks), Unlink
all sticky game palettes, Hard Reset (Return to launcher when the launcher
started this firmware) last.
"Double buffer: ON" (RP2350, the default) shows only complete frames: no border
between the old and the new picture runs over the screen, and NTSC games keep
the exact pace of a 60 Hz display (PAL and Dendy ones of a 50 Hz one). The
picture comes about 10 ms later than with OFF. RP2040 has no memory for more
buffers: there the game keeps the same pace and draws every line just before it
is shown, always; a 50 Hz game on a 60 Hz display still shows the border.
"Overscan: ON" blackens the edges a TV used to hide (16 pixels at the left and
at the right, 8 lines at the top and at the bottom): many games leave columns
of wrong colours there while they scroll. OFF by default.
"Picture left" (TV-SOFT) moves the picture 0..16 pixels to the left, for a
display that shows it too far to the right and cuts its right edge. 0, the
default, is the place a real console gives it. The menu moves at once, too.
Items that need a running cartridge are grey without it, "Unlink all sticky game
palettes" is grey when no game has a linked palette. From the browser,
Start / Play recording use the cartridge under the cursor.

| Button | In-game menu |
|---|---|
| UP / DOWN | Select item |
| LEFT / RIGHT | Change value |
| START | Activate item |
| SELECT / B / Esc | Close menu |

In the Game Genie code editor: LEFT/RIGHT move the cursor, UP/DOWN change the letter,
letters can be typed on the keyboard, SELECT toggles 6/8-letter codes, START adds the code, B (Esc on the keyboard) cancels.

## Palettes
NES Palette: Default and Colorful (pico-nes), the Mesen set (Mesen default,
Unsaturated v6, YUV v3, Nestopia RGB, Composite Direct, NES Classic,
Original Hardware, PVM Style, Sony CXA2025AS; from Mesen, GPL-3.0) and
CUSTOM: a palette with its hue turned and its saturation scaled, brightness
kept. A palette linked to a game (F7, F8, "Link palette to game") is stored
in `/.config/nes/<game>.ini` and used for that game only; the settings keep
their own palette. "Unlink all sticky game palettes" moves the `.ini` files
to `/.config/nes/unlinked/`.

## Recording and Demo
A recording is the input of both NES pads from the cartridge's reset
(`/.config/nes/replay/<game>.nmr`). A save state keeps the movie position:
loading it during recording continues the movie from there. Demo plays the
cartridges of a folder one after another for the "Demo time", with the name
and the time left on screen (OSD).

## Clocks
Menu -> Clocks: CPU clock, voltage (RP2350), flash and PSRAM speed, applied at
once and saved to `/.config/nes/<platform>/<video>/clocks.cfg` when they work.
The default is the board's former fixed clock.

HDMI has one more line there, "HDMI line". HDMI sends its bits at 252 MHz, so at
a CPU clock of 378 MHz the divider is 1.5 and the bits are 1 and 2 clocks long in
turn; some monitors may lose the picture now and then because of that.
- Standard (the default): 800 pixels in a line, as in all the older versions.
- Long: the divider is a whole number (1 up to 432 MHz, 2 at 504 and 528 MHz), so
  all the bits are equal, and the line is as much longer: 1200 pixels at 378 MHz.
  The picture stays 640x480 at 60 Hz and 31.5 kHz, only its blanking grows. This
  is not a standard timing: a monitor may refuse it.

At 252 and 504 MHz both are the same. The line below it shows the divider and the
pixels in use. No picture: Ctrl+Home resets the clocks, or hold Select while
powering on.

## Activity LED
The built-in LED is on only while the SD card is accessed or the flash is
erased/programmed; reads through XIP leave it off.

## TODO:

- [ ] Murmulator 2.0 (m2p1, m2p2): no TV and TV-SOFT builds. `TV_BASE_PIN` is
  fixed at 6 in `drivers/tv/tv.h:8` and `drivers/tv-software/tv-software.h:8`
  and in the same files of `launcher/`; on this board GPIO 6-13 are the SD card,
  the PSRAM, the sound and only a part of the video, which is on GPIO 12-19.
  They compile, but cannot work.
- [ ] RP2040-PiZero (z0p1, `boards/rp2040pizero.h`): does not build. The
  launcher has no profile for it (`launcher/cmake/LauncherTargets.cmake:252`,
  called from `CMakeLists.txt:220`).
- [ ] Olimex PICO-PC (PCp1, PCp2): the PWM sound is on GPIO 26 and 27
  (`boards/olimex-pico-pc.h`, `AUDIO_PWM_PIN`), Murmulator OS 2 has it on GPIO
  27 and 28 of this board. Check it on the board: one channel may be silent.
- [ ] RP2040 builds: little RAM left (m1p1 TV-SOFT MinSizeRel: ~99 %, gcc
  13.2), the -O3 builds (Release) do not fit. A smaller CHR/mapper RAM
  layout (DRAM 40 KB, ChrBuf 32 KB) would give room.
- [ ] m1p1 VGA-HDMI-I2S, HDMI: some monitors lose the signal for a few seconds
  now and then (315, "ultimate" board; 327, a 1920x1080 monitor, which also
  shows extra bright pixels). Another one (1280x1024 through an HDMI-DVI
  adapter) has a perfect picture. Suspected, not confirmed: the HDMI PIO runs at
  252 MHz from the 378 MHz system clock, so with the divider 1.5 the bits are 1
  and 2 clocks long in turn, 0.33 of a bit off. To check on such a monitor:
  Menu -> Clocks -> "HDMI line: Long" (330; divider 1, all bits equal), or CPU
  clock 252 MHz, where the games may be too slow on RP2040.
  "Long" gave a good picture on two monitors (UAT of 330).
- [x] m1p1 VGA-HDMI-I2S 330 (UAT): the picture is lost for a second while the
  cursor of the file browser moves, with either "HDMI line". Fixed in 331,
  confirmed on the board: the line handler of the text screen read the flash.
- [ ] m1p1 VGA-HDMI-I2S 315 (UAT): under VGA Full Quiet did not start. Fixed,
  not yet confirmed on the board: it (MMC3, NES 2.0, 32 KB CHR-RAM) got its
  CHR-RAM from the heap, which has no 32 KB on RP2040, now from DRAM. It
  reaches the game in the emulator core run on a PC.
- [ ] m1p2 VGA-HDMI-I2S 317 (UAT): two one-line stripes in Full Quiet. Fixed,
  not yet confirmed on the board: a line was rendered after all of its CPU
  clocks, with the CHR bank the MMC3 IRQ handler sets for the next line.
- [x] Young Indiana Jones Chronicles (UAT, VGA): the playfield under the status
  bar jumps by one line in some frames. Fixed, confirmed on the board: the VRAM
  address went to the next line after all CPU clocks of a line, and the MMC3
  IRQ handler of the game writes $2006 right there: in some frames just before
  that point, in others just after it.
- [ ] Castlevania III (MMC5, RP2350 only): crash during the intro. Fixed, not
  yet confirmed on a board: the IRQ of line 239 came a line late, and the NMI
  interrupted its handler and returned to it with another PRG bank.

# Contributors
![GitHub Contributors Image](https://contrib.rocks/image?repo=xrip/pico-nes)
