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


# v3.1.2 (312)
- Quick save / load from gamepads (both ports and USB XInput): START + DOWN saves, START + UP loads (current slot)
- Ctrl + F1..F8 / Alt + F1..F8 now save / load once per key press (no repeated saves while held or when Ctrl / Alt is released first)
- USB keyboard: Ctrl / Alt detection fixed, so Ctrl / Alt + Fx and Ctrl + Alt + Del work
- README: controls section for gamepad and keyboard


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
