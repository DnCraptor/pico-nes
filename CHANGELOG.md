# v3.3.2 (332)
- pico-launcher v5 inside: the `.uf2` of another launcher (v4 or newer, for the same chip) can be chosen in the file browser. The launcher asks, then replaces itself; the installed firmware stays. Do not turn the power off meanwhile: if it fails, the launcher is gone, and the board can be flashed only from outside, by BOOTSEL


# v3.3.1 (331)
- HDMI: the text screen (file browser, menu) is sent without a single read of the flash: the font, the colours and all the code of the line handler are in RAM (the font in an unused part of the picture buffer). Before, a line could be late while the browser kept the flash busy with its redraw; such a line is dropped, and a monitor may lose the picture for a second
- File browser: a `.uf2` is flashed also when NES was started by another loader (an older pico-launcher, Kickstart). NES asks whether to replace that loader with its own launcher, in place of the message "Started by another loader"
- File browser: Murmulator OS that flashes the firmwares itself (0.3.7 and newer, RP2040) gets the chosen `.uf2` also when it has started NES without passing the ownership


# v3.3.0 (330)
- HDMI: Menu -> Clocks -> "HDMI line: Standard / Long". "Long" sends all the bits equally long, with a whole divider of the CPU clock (1 in place of 1.5 at 378 MHz), and makes the line longer to keep the same 640x480 picture at 60 Hz. For monitors that lose the picture now and then or show extra bright pixels; some monitors may refuse such a line, so Standard, as before, is the default. No picture: Ctrl+Home, or hold Select while powering on


# v3.2.9 (329)
- Sound: the two pulse channels and the triangle play the exact notes. They were too high, by about 1 % in the middle and up to 5 % for the highest notes, each channel by its own amount, so they were out of tune with each other and with the sound of VRC6
- Sound: the sweep unit does not change the frequency of a pulse channel that it mutes. The frequency ran below zero, with a division by zero on the way


# v3.2.8 (328)
- Mappers 24 and 26 (Konami VRC6): the sound of the cartridge, two pulse channels and a sawtooth (Akumajou Densetsu, Madara, Esper Dream 2). Their registers are in the quick saves; the older saves load as before
- Mappers 24 and 26: an interrupt that the game takes back is not served any more. In the intro of Akumajou Densetsu the castle was torn apart: only the clouds above it move, then the picture fades out
- Mapper 26: the interrupt registers and the mirroring as on the chip, which is that of mapper 24 with two address lines the other way round
- Game Genie: `<cartridge>.cht` is also looked for in `/.config/nes/cheats/` when there is none next to the cartridge
- Sound: at the highest volumes the loudest moments are cut, not turned into clicks


# v3.2.7 (327)
- Mapper 90: the line counter takes its value through the mask in $C006, which Mortal Kombat II Special sets anew for each arena. The names under the health bars were cut, and most of the arenas had letters and rubbish in place of the background


# v3.2.6 (326)
- Mapper 90: Mortal Kombat II Special starts. The name tables stay in the console's memory, as on the boards of these cartridges, and the line counter of the mapper follows the hardware
- Mapper 4: the status bar of Mickey's Safari in Letterland does not jump any more. The line counter also counts while the game has the picture off, and the Acclaim board gives its interrupt a little later, as the real one
- Palette: values above $3F are cut to 6 bits, as in the PPU (Castlevania III / Akumajou Densetsu writes $FF and got random colours for some frames)
- TV-SOFT: "Picture left" moves the picture up to 16 pixels to the left, for displays that show it too far to the right


# v3.2.5 (325)
- Sound: samples that a game plays with the CPU ($4011) are heard also while the DPCM channel is off (the finishing blows and the title of Battletoads & Double Dragon were silent), at their right moment in the line and with all 7 bits


# v3.2.4 (324)
- PWM sound: no samples are lost between two blocks. Up to 0.4 % of them were on RP2040, which slowed the game down as much, and a line still ran over the picture about every 20 seconds
- Overscan and the Demo / REC text: the edges and the text do not flicker any more where the display meets the line that is being drawn
- Demo: "Loading ROM" is shown on a text screen between two games, not as a coloured bar over the picture


# v3.2.3 (323)
- RP2040: NTSC games keep the pace of a 60 Hz display (PAL and Dendy ones of a 50 Hz one) and draw every line just before it is shown, so no line runs over the moving picture any more. No second buffer and no added delay; a game that does not reach its full speed is shown as before


# v3.2.2 (322)
- Menu, RP2350: Double buffer ON / OFF, ON by default. Only complete frames are shown and the game keeps the pace of the display, so no line runs over the moving picture any more; the picture comes about 10 ms later than with OFF


# v3.2.1 (321)
- Menu: "Unlink all sticky game palettes" is grey when no game has a linked palette


# v3.2.0 (320)
- Sprite DMA takes its 513 CPU clocks, and the V-Blank and sprite 0 hit flags change at the right moment of the line (Adventure Island II: the island and the left leaves of the title palm did not move with the palm)
- No NMI from sprite 0 hit any more: the bit was taken from the PPU master / slave select (The Addams Family - Pugsley's Scavenger Hunt: the game hung after the start)
- A line is 113 2/3 CPU clocks, not 114, and a horizontal scroll change applies to a whole line (Pugsley's Scavenger Hunt: no more broken lines in the waving title)
- The left 8 pixels: hiding the sprites there no longer hides the background


# v3.1.9 (319)
- MMC5: the scanline IRQ comes at the start of its line, not a line later (Castlevania III: the game crashed during the intro, its last pictures were scrambled)
- UNROM 512 (mapper 30, 32 KB CHR-RAM) on RP2040 too; 32 KB of RAM freed on RP2350
- Mappers 13 (CPROM) and 96 (Oeka Kids): their CHR-RAM of more than 8 KB no longer overwrites the nametables and other memory
- Quick saves are complete for every mapper: graphics banks, mapper registers and memory, PPUCTRL (older saves still load, as before)
- Menu: Overscan ON / OFF hides the picture edges a TV used to hide (wrong colours there while scrolling)


# v3.1.8 (318)
- The launcher is no longer written to the top flash when NES starts: it stays inside the firmware and is copied there only to flash another `.uf2`
- The top flash is checked first: Murmulator OS / MOS2 is kept, unknown data is overwritten only after a "Yes"
- VGA-HDMI builds carry the launcher too
- ROMs in flash no longer reach the sector below the launcher (the last 260 KB are reserved, not 256)
- MMC3 split screens: no more one-line stripes (Full Quiet) and no one-line jumps of the playfield (Young Indiana Jones Chronicles)


# v3.1.7 (317)
- Mapper 24 (VRC6): the program banks at $8000 are 16 KB (Akumajou Densetsu stayed on a blank screen)
- Banked CHR-RAM up to 32 KB works on RP2040 too (Full Quiet did not start)


# v3.1.6 (316)
- ROM check: the whole mapper number is looked at, not its low half only. Some supported games were refused as "Invalid/unsupported NES ROM"
- TV-SOFT, PAL: the picture does not jitter any more
- RP2040 builds carry the launcher too


# v3.1.5 (315)
- RP2040: no more blue screen (no TV signal) at the file browser
- RP2040 TV-SOFT: less jitter
- Hard Reset / Return to launcher opens the browser, not the last cartridge again


# v3.1.4 (314)
- RP2040: no more hang at the file browser ("Reset to ROM select" and the start from the launcher)


# v3.1.3 (313)
- File browser, SD card, keyboards and gamepads come from pico-launcher Common: NES / SNES pads, I2C joysticks, USB keyboards and gamepads. RP2350 builds for one video output carry the launcher itself: a `.uf2` can be started from the browser
- Recording and playing of the input of a game, Demo of a folder
- Palettes: nine palettes of Mesen and CUSTOM; F6..F9; a palette can be linked to a game
- Menu: a new order, Clocks (CPU, flash, voltage, PSRAM)
- The built-in LED shows the work of the SD card and the flash
- Save states and settings are in `/.config/nes/`; the older ones are still read


# v3.1.2 (312)
- Quick save / load from gamepads (both ports and USB XInput): START + DOWN saves, START + UP loads (current slot)
- Ctrl + F1..F8 / Alt + F1..F8 now save / load once per key press (no repeated saves while held or when Ctrl / Alt is released first)
- USB keyboard: Ctrl / Alt detection fixed, so Ctrl / Alt + Fx and Ctrl + Alt + Del work
- README: controls section for gamepad and keyboard
- Game Genie: cheat codes from a `.cht` file or typed in the menu


# v3.1.1 (311)
- Menu: Hard Reset
- Save states: loading does not take the addresses of the graphics banks from the file any more
- Writes to CHR-ROM are ignored, they do not get into the name tables
- TV-SOFT: colours after a change of the TV system, a clean start of the picture


# v3.1.0 (310)
- TV-SOFT: the TV settings are saved


# v3.0.9 (309)
- Mapper 4: CHR-RAM of more than 8 KB (Full Quiet)


# v3.0.8 (308)
- A game starts from the browser without a reboot; the browser opens at the last selected file
- PSRAM: no more leftovers of the previous game
- RP2350: flash timing is kept after a game is written to the flash
- Reading $2002 no longer changes the name table (3D Block)


# v3.0.7 (307)
- New mappers: 30 (RP2350), 85 (RP2350), 152, 153, 154, 155, 156, 159, 184, 190, 206, 207, 210
- NTSC, PAL and Dendy timing: found by the ROM header and the file name, or set in the menu
- RP2350: games are loaded into PSRAM when the board has it; the size of the flash is read from the chip
- The screen is filled with the backdrop colour, no more grey lines and edges
- TV-SOFT: PAL / NTSC and colour in the menu, the pixels are as wide as those of the console
- Menu: only the items of the current video output are shown


# v3.0.6 (306)
- Waveshare RP2350-PiZero: HDMI, I2S and PWM sound
- Olimex PICO-PC with RP2350
- New mappers, RP2350: 5 (MMC5, Castlevania III) and 19 (Namco 163)
- TFT: a hardware reset at the start, colour inversion in the menu
- PWM sound fixed
- File browser: PageUp, PageDown, Home, End


# v3.0.5 (305)
- VGA or HDMI is found at power-on, one build for both
- Olimex RP2040-PICO-PC and Waveshare RP2040-PiZero


# v3.0.4 (304)
- Menu: Swap AB <> BA
- After power-on the file browser is shown; the game in the flash starts by itself only right after it was written there
- Overclocking adjusted


# v3.0.3 (303)
- Murmulator 2.0


# v3.0.2 (302)
- RP2350 (Raspberry Pi Pico 2)
- Ctrl + F1..F8 saves, Alt + F1..F8 loads, Ctrl + Alt + Del resets
- More keys of the keyboard are used


# v3.0.0 
- VGA / HDMI / TFT / TV Out composite outputs added
- File browser reworked 


# v2.2.0
- HDMI output support
```
HDMI_BASEPIN 6 6
```

# v2.1.0b
- TFT pins updated:
```
  TFT_CS_PIN (6)
  TFT_RST_PIN (8)
  TFT_DC_PIN (10)
  TFT_DATA_PIN (12)
  TFT_CLK_PIN (13)
  TFT_LED_PIN (9)
```
# v2.1.0
- I2S Audio support PCM5102 CS4334
- TFT Displays support: ILI9341 ST7789
- Fixes and optimizations

# v2.0.0

**Release by @DnCraptor**
- If no SD card available, there is option to drag&drop roms directly to Pico flash  
- Pico as SD card reader mode 
- Ability to have builtin roms stored compressed in pico flash
 

# v1.5.0

- Filebrowser now with folders
- Emulator settings saved to sdcard

# v1.4.2

MMC1 fixes by @AlexEkb4ever

# v1.4.0

- Most mappers enabled. 
- Added 212 mapper for XXX-in-1 like cartridges.
- Default overclocking now 272Mhz - this must run on every pico.

# v1.3.2

ingame change palettte rgb222 <> rgb333

# v1.3.0

New videodriver added. Now you can select some video options in menu. 
Thanks to @AlexEkb4ever

# v1.2.0

Added ability to save and load gamestate. One per rom.

# v1.1.0

Two players support, player1/2 input selectable from ingame menu

# v1.0.1

Ingame menu on START+SELECT

# v1.0.0

Stable 60 fps with fps limit

# v0.2.2

Double keypress in menu fix

# v0.2.1

Fast load previous rom after reboot, prevents PICO flash wearoff also
