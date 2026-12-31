# Tang_TTL2HDMI

With help of Claude Sonnet 5.5/5.6 on free plan.

Converter from MDA, Hercules, CGA and EGA (TTL video, DB9) to HDMI, based on the Sipeed Tang Nano 20K (GW2AR-18).
The output is 1280x720 at 60 Hz. Settings are made with the two buttons on the board and can be saved as profiles per card.

## Supported modes

| Mode | Picture | H / V (nominal) | Pixel clock |
|---|---|---|---|
| CGA, EGA 200 lines | 640x200 | 15.7 kHz / 60 Hz | 14.318 MHz |
| EGA 350 lines (`EGA2`) | 640x350 | 21.85 kHz / 60 Hz | 16.257 MHz |
| MDA | 720x350 | 18.4 kHz / 50 Hz | 16.257 MHz |
| Hercules | 720x348 (graphics) | about MDA | about 16 MHz |

Cards differ from these values. N OFFSET and N AUTO adjust for that.

## What you need

- Sipeed Tang Nano 20K
- DB9 connector or cable to the graphics card
- Level shifting from 5 V TTL to 3.3 V: resistor dividers or a 74LVC245
- Gowin EDA (`gw_sh`) and `openFPGALoader`

## Wiring

**The FPGA inputs are 3.3 V. Never connect the card's 5 V signals directly.**

**Leave the LCD (ribbon cable) connector of the Tang Nano empty.** The TTL inputs use the same FPGA pins.

### DB9 to Tang Nano 20K

| DB9 pin | CGA | EGA | MDA / Hercules | Signal | FPGA pin |
|---|---|---|---|---|---|
| 1 | GND | GND | GND | | GND |
| 2 | GND | r (secondary red) | GND | `in_raw[0]` | 77 |
| 3 | R | R | - | `in_raw[1]` | 27 |
| 4 | G | G | - | `in_raw[2]` | 28 |
| 5 | B | B | - | `in_raw[3]` | 25 |
| 6 | Intensity | g (secondary green) | Intensity | `in_raw[4]` | 26 |
| 7 | reserved | b (secondary blue) | Video | `in_raw[5]` | 29 |
| 8 | HSYNC | HSYNC | HSYNC | `in_raw[6]` | 30 |
| 9 | VSYNC | VSYNC | VSYNC | `in_raw[7]` | 31 |

"FPGA pin" is the package pin number. Compare it with the labels on your board before the first power-up.
Check the DB9 pinout against your card as well.


### Level shifter, option A: resistor dividers

One divider per signal (DB9 pins 2 to 9):

    DB9 signal ---[ 499R ]---+--- FPGA pin
                             |
                           [ 1k ]
                             |
                            GND


Higher values (1.2k / 2.2k) load the card less, but make the edges slower.

### Level shifter, option B: 74LVC245

| 74LVC245 pin | Connect to |
|---|---|
| 20 (VCC) | 3V3 of the Tang Nano, with 100 nF to GND |
| 10 (GND) | common GND |
| 1 (DIR) | 3V3 (direction A to B) |
| 19 (OE) | GND |
| 2..9 (A1..A8) | DB9 pins 2..9 |
| 18..11 (B1..B8) | `in_raw[0]`..`in_raw[7]` |

Add 10k from DB9 pin 7 to GND. A CGA card leaves this pin floating.


## Build

From the project root:

    gw_sh build.tcl

The bitstream is `impl/pnr/Tang_TTL2HDMI.fs`. The build is set up for the Tang Nano 20K.

Check the timing report (`impl/pnr/*.tr.html`) after every build:

- The capture clock must reach 123.75 MHz and the pixel clock 74.25 MHz. The margin of the capture clock is small.
- Violations on paths between these two clocks are expected. They are synchronised crossings (see `constraints/timing.sdc`).

`build.tcl` merges all `.cst` files into `build/merged.cst`, because `gw_sh` only uses the last one.
A new constraint file has to be added to that list.

## Program

    openFPGALoader -b tangnano20k -f impl/pnr/Tang_TTL2HDMI.fs

`-f` writes the flash, so the design survives power off. Without `-f` it is only loaded into SRAM.
Saved profiles are kept when a new bitstream is written.

## First start

1. The OSD is shown at start, on page `MODE SELECT`.
2. `DETECTED` should show the mode of the card.
3. Shimmering picture: select `N AUTO` with S1 and press S2. It works best on a screen with plenty of text.
4. Move the picture with `X0` and `Y0` if needed.
5. Save the settings with `SAVE`.

LEDs: LED0..2 mode number in binary (1 CGA/EGA, 2 EGA2, 3 MDA, 4 Hercules), LED3 mode valid, LED4 horizontal lock, LED5 activity.

## On screen display

The left block shows the detected mode and all settings. **S1** moves the `>` marker to the next entry and **S2** changes that entry.
The line at the bottom names what S2 currently does. The right block shows measurements for diagnosis.

| Line | What it shows | What S2 does (S1 page) |
|---|---|---|
| `DETECTED` | Active mode: `NO MODE`, `CGA/EGA`, `EGA2`, `MDA`, `HERCULES` (the forced one, if you force a mode) | Display only |
| `MODE SELECT` | `AUTO` or a forced mode | 1: cycles AUTO, MDA, CGA/EGA, EGA2, HERCULES |
| `X0` | Horizontal start of the capture window in dots (hex) | 2: picture left (X0 +4)<br>3: picture right (X0 -4) |
| `Y0` | Vertical start of the capture window in lines (hex) | 4: picture up (Y0 +2)<br>5: picture down (Y0 -2) |
| `Y ANCHOR` | `TOP`: Y0 counts from VSYNC. `BOTTOM`: Y0 also follows the frame length, for cards whose frame length changes between text and graphics | 6: toggles TOP / BOTTOM |
| `SCALE` | Scale preset number (see below) | 7: cycles 2, 4, 5, 6 |
| `N OFFSET` | Correction to the pixels per line N (signed hex), used against shimmer. `40 > 48` means set to 40, rescaled to 48 for the current line frequency | 8: N +1<br>9: N -1 |
| `N AUTO` | `IDLE`, `RUN hh`, `DONE hh`, `FAIL` or `STOP` | 10: starts the search; press again to abort |
| `PROFILE` | `0 DEFAULT`, `n <name>` or `n EMPTY` | 11: steps 0, 1 to 8, 0 and loads at once |
| `SAVE` | Target slot: name, `FREE` or `SAVED` | 12: short press picks the slot, hold 2 s to save |
| `DELETE` | `-`, `HOLD S2` or `DELETED` | 13: hold 2 s to delete the selected profile and load DEFAULT |

After the last page comes page 0: the OSD is hidden and S2 does nothing. S1 brings it back.

- X0, Y0, anchor, scale and N offset are kept separately for each mode. A profile stores all of them plus MODE SELECT.
- Unsaved changes are lost at power off, or when you step onto a used profile or DEFAULT.

### Scale presets

| Preset | Size CGA/EGA | Size MDA/Hercules | Scaling (horizontal x vertical) | Source lines shown | Default for |
|---|---|---|---|---|---|
| 2 | 704x512 | 768x512 | 1 x 2 | 256 | |
| 4 | 1056x720 | 1152x720 | 1.5 x 3 | 240 | CGA/EGA |
| 5 | 1056x720 | 1152x720 | 1.5 x 2 | 360 | EGA2, MDA, Hercules |
| 6 | 704x360 | 768x360 | 1 x 1 | 360 | |

## Profiles on the PC

Profile 0 (`DEFAULT`) is built in. Slots 1 to 8 are stored in the SPI flash at `0x700000`.
Names and values can be edited on the PC:

    openFPGALoader -b tangnano20k --external-flash --dump-flash -o 0x700000 --file-size 576 profiles.bin
    python3 tools/pftool.py bin2txt profiles.bin profiles.txt
    # edit profiles.txt
    python3 tools/pftool.py txt2bin profiles.txt profiles.bin
    openFPGALoader -b tangnano20k --external-flash -o 0x700000 profiles.bin

Power the Tang off and on afterwards. Keep a copy of the first dump as a backup.
