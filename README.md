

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

The `m1p2launcher` build carries no launcher: it is made to be started by one.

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
`\NES\pico-nes.cfg`) are still read. Game Genie `.cht` files stay next to the
cartridge.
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

## Activity LED
The built-in LED is on only while the SD card is accessed or the flash is
erased/programmed; reads through XIP leave it off.

## TODO:

- [ ] RP2040 builds: little RAM left (m1p1 TV-SOFT MinSizeRel: ~99 %, gcc
  13.2), the -O3 builds (Release) do not fit. A smaller CHR/mapper RAM
  layout (DRAM 40 KB, ChrBuf 32 KB) would give room.
- [ ] m1p1 VGA-HDMI-I2S 315 (UAT, "ultimate" board: the M1 pinout with a
  shift register driving real AY-3-8910 chips (HW AY) in place of I2S, not
  in use there): under HDMI the screen blinks (signal on/off). The HDMI PIO runs at 252 MHz from the 378 MHz
  system clock (fractional divider 1.5); cause not found yet.
- [ ] m1p1 VGA-HDMI-I2S 315 (UAT): under VGA Full Quiet and Akumajou Densetsu
  did not start. Fixed, not yet confirmed on the board: Map24 (VRC6) selected
  8 KB instead of 16 KB banks at $8000 (Akumajou Densetsu: blank screen);
  Full Quiet (MMC3, NES 2.0, 32 KB CHR-RAM) got its CHR-RAM from the heap,
  which has no 32 KB on RP2040, now from DRAM. Both reach the game in the
  emulator core run on a PC.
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
