

# pico-nes
Raspberry Pi Pico NES (Nintendo Entertainment System) / Dendy Emulator for [MURMULATOR](https://github.com/AlexEkb4ever/MURMULATOR_classical_scheme) devboard 

[![Build and create a release when tag is pushed](https://github.com/xrip/pico-nes/actions/workflows/BuildAndRelease.yml/badge.svg)](https://github.com/xrip/pico-nes/actions/workflows/BuildAndRelease.yml)


<img src="https://img001.prntscr.com/file/img001/oFZiPeAETB6Pes5C0NGyWg.png" width="400"> <img src="https://img001.prntscr.com/file/img001/6xOwQx0uQLqURuGjo4GwSg.png" width="400">
<img src="https://img001.prntscr.com/file/img001/avmHNeQPT0mjt49Ds0imSA.png" width="400">


Murmulator devboard have MicroSD card slot, PS/2 keyboard input and VGA output

# Hardware needed
To get it working you should have an Murmulator (development) board with VGA output. Schematics available here at https://github.com/AlexEkb4ever/MURMULATOR_classical_scheme
![Murmulator Schematics](https://github.com/javavi/pico-infonesPlus/blob/main/assets/Murmulator-1_BSchem.JPG)

# Controls

Player 1 / Player 2 input sources (keyboard, gamepad 1, gamepad 2 or keyboard + gamepad 1 combined) are selected in the in-game menu.
"Swap AB <> BA" in the menu swaps A and B on both the keyboard and the gamepads.

## Gamepad
NES/Dendy gamepads (two ports) and USB XInput gamepads (gamepad 1) are supported.

| Gamepad | Action |
|---|---|
| D-pad / analog sticks (XInput) | D-pad |
| A, B, START, SELECT | NES buttons |
| START + SELECT | Open the in-game menu |
| Guide (XInput) | Same as START + SELECT |
| START + DOWN | Quick save (current slot) |
| START + UP | Quick load (current slot) |

Quick save/load works on both gamepads. Hold the direction first and then press START:
if START is pressed first, the game sees it alone for a frame and may pause.
After a quick save/load, START/UP/DOWN of that gamepad are hidden from the game until released.

## Keyboard (PS/2)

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
| Ctrl + Alt + Del | Reboot the device |

## Saves
Save states are stored on the SD card in the `NES` directory.
The current slot is 0 at start-up: the menu Save/Load items always use slot 0,
gamepad quick save/load uses the slot last selected with Ctrl/Alt + Fx (slot 0 until then).

## Menus and file browser
Gamepad 1 and the keyboard both work here.

| Button | File browser | In-game menu |
|---|---|---|
| UP / DOWN | Move cursor | Select item |
| LEFT / RIGHT | Previous / next page | Change value |
| START | Open file or directory | Activate item |
| SELECT | Back | Close menu |
| B | | Close menu |
| PgUp / PgDn, Home / End (keyboard) | Half page up/down, first / last file | |

In the Game Genie code editor: LEFT/RIGHT move the cursor, UP/DOWN change the letter,
letters can be typed on the keyboard, SELECT toggles 6/8-letter codes, START adds the code, B (Esc on the keyboard) cancels.

# Contributors
![GitHub Contributors Image](https://contrib.rocks/image?repo=xrip/pico-nes)
