# PiCOLECO-VR

A ColecoVision flash multicart on a Raspberry Pi Pico clone, with 256K ROMs, a new menu, and a USB
link to the PC that works while the cart is in a running console.

PiCOLECO-VR is a fork of [PiCOLECO](https://github.com/aotta/PiCOLECO) by Andrea Ottaviani (aotta),
made with his blessing. It is based on his firmware 1.0c and replaces the firmware and the menu only.

**This firmware is compatible with, and intended for, the original PiCOLECO hardware.** If you already
have a PiCOLECO cart, it is a firmware update: nothing on the cart changes. The console needs no
changes either. A PICO9918, an F18A and a Super Game Module are put to use when they are there, and
none of them is required.

| | |
|---|---|
| ![Title screen](Pictures/vr/title.png) | ![The menu in 80x48](Pictures/vr/menu-80x48.png) |
| Title screen | The menu in 80x48 on a PICO9918, with the details panel |
| ![The menu in 40x24](Pictures/vr/menu-40x24.png) | ![The PC control panel](Pictures/vr/gui.png) |
| The menu in 40x24 on a TMS9928A | `tools/picoleco_gui.py`, the PC control panel |

![The cart](Pictures/picocv1.jpg)

The cart (photo from the original project)

The menu pictures are from an emulator running the real menu program; the title is the image
`tools/mktitle.py` makes for it (the menu adds the firmware version and the video chip below).

## What is different from PiCOLECO

* **ROMs up to 4M**: plain ROMs up to 32K, MegaCart ROMs of 64K, 128K and 256K, and 16K-banked ROMs
  that start with a cartridge header, from the Pico's memory; 512K to 4M MegaCarts from flash.
* **USB while in the console.** The cart is a 15 MB drive and a serial port on the PC at the same time,
  with the ColecoVision powered and running. No more pulling the cart to change its ROMs.
* **Control from the PC**: upload a ROM into RAM and run it, start a stored ROM, reset the console,
  return to the menu. There is a command line tool and a small window for it.
* **A new menu**: folders, long file names, a details panel, free space, and live updates when the PC
  changes the files. 80x48 or 80x24 text on a PICO9918 or F18A, 40x24 on a TMS9928A.
* **Fast start**: the menu is up about 20 ms after the cart gets power.
* **Hardware detection**: PICO9918, F18A and the Super Game Module are detected and shown, and each
  ROM is checked for whether it needs the SGM.
* **Settings** in a text file on the cart, including keypad keys that start a ROM directly.

## Hardware

The hardware is the original PiCOLECO cart, unchanged: the same PCB and the same Pico clone. Build
it as described in the [original project](https://github.com/aotta/PiCOLECO): the KiCad
project and gerbers are in `PCB`, a printable shell is in `3DModel`. You need the PCB, a diode, a push
button and the Pico clone.

**The Pico must be the "purple" clone with 16 MB of flash.** Its pinout is not that of an original
Raspberry Pi Pico. Fitting an original Pico may damage your hardware.

About USB in a powered console: the original project warns against connecting the Pico to a PC while
the cart is in a powered console. This fork is built to be used exactly that way, on the original PCB
with its diode, and has been without trouble. I see no risk in it, but see the disclaimer below.

## Disclaimer

This is a hobby project, provided as it is, with no warranty of any kind. You build and use it at your
own risk. Neither the author of this fork nor the author of the original project accepts
responsibility for damage to your console, your PC, your cart or anything else, however it is caused.
See `LICENSE` for the terms.

## Installing the firmware

Get the `.uf2` file from the [latest release](https://github.com/visrealm/picoleco-vr/releases/latest). Hold
the button on the Pico while connecting it to the PC, and copy the `.uf2` file onto the drive that
appears. If the cart already runs PiCOLECO-VR, `picoleco.py bootsel` puts it in that mode without the button.

Firmware files are published on the repository's Releases page, not kept in the repository. Between
releases, the `firmware-linux` artifact of the latest run under Actions is a current build, or build
it yourself (see below).

A new cart formats its storage the first time it is connected to a PC. Storage that already holds
data is never formatted unasked: if the cart cannot read it, `picoleco.py info` reports
`storage=damaged` and the files are left alone until you run `picoleco.py format`. The storage format
is the same as in every version of the original firmware, so files survive a change of firmware in
either direction. Keep a copy of your ROMs all the same.

## Using the cart

Connect the cart to the PC and copy ROMs onto the `PICOLECO-VR` drive, in folders if you like. Files
ending in `.rom`, `.col`, `.bin` or `.cv` are listed. A folder shows up to 99 entries.

In the menu:

| Control | Does |
|---|---|
| Up, down | move the selection |
| Left, right | previous, next page |
| Either fire button | open the folder or start the ROM |
| Keypad key | start the ROM given to that key in `PICOLECO.CFG` |

`..` at the top of a folder goes back up. With 80 columns the list shows the size, the type and what
the ROM wants of a Super Game Module: `Yes` if it needs the module's RAM, `AY` if it only uses its
sound chip. That column fills in a moment after the page appears, because the cart reads through each
ROM to find out. Entries are dimmed when they cannot run: too big for the cart, or needing an SGM that the
console does not have. A `*` after the size marks a ROM that runs from flash (see below). With 48 rows a panel below the list describes the selected file: exact size,
type and bank count, CRC32, start address and the title from its header.

The title bar shows a USB symbol while a PC is connected. The button on the cart restarts it and
returns to the same folder and entry. That position is kept through a reset, not through power off.

When a ROM starts, the cart puts a PICO9918 or F18A back to its stock registers, and a PICO9918 back
to its configured palette, so a game never inherits the previous one's video state.

While a game runs the drive reads as empty, because the game then owns the memory the filesystem
needs. It returns with the menu.

## Settings: PICOLECO.CFG

A text file in the root of the drive, one setting to a line. All of it is optional. It takes effect
the next time the menu starts.

    columns=40          40 column menu, even on an F18A or PICO9918
    rows=24             80x24 on a PICO9918 that could show 80x48
    title=off           no title screen
    sgm_scan=off        do not check each page's ROMs for SGM use
    extensions=off      list names without .rom, .col, .bin
    big_roms=off        do not run 512K to 4M MegaCart ROMs (see below)
    key1=Games/x.rom    keypad 1 starts that ROM; key0 to key9, key* and key# are available

A key with a ROM works from the title screen and from the menu. Held down at power on, it starts the
ROM as soon as the cart is up. Lines that are not settings are ignored, so `#` can start a comment.

### ROMs over 256K

The method is from [mvancopp1's fork](https://github.com/mvancopp1/PiCOLECO) of PiCOLECO.

On unless `big_roms=off` is set. A MegaCart ROM of 512K, 1M, 2M or 4M does not fit in the Pico's memory, so it is
read from the flash chip while it runs. For that the cart runs the flash chip at 120 MHz, faster than
this firmware otherwise does, which has only been checked on one cart. Such a ROM takes a second
or two longer to start with a PC connected, while the cart waits until it can leave the flash chip
to the game. USB keeps working. A kind of command the cart has not handled since the ROM started
can cost the game a late read or two; the control panel's regular status checks do not. ROMs of
256K and less are not affected by the setting.

A MegaCart's banks are selected at `$FFC0-$FFFF`, which is enough for 1M. 2M and 4M ROMs select theirs
at `$FF00-$FFFF`, as in mvancopp1's firmware.

## From the PC

`tools/picoleco.py` talks to the cart over its serial port. It needs Python 3 and
`pip install pyserial`, and finds the port by itself.

    picoleco.py run game.rom          upload into the cart's RAM and start it (nothing is stored)
    picoleco.py launch NAME           start a ROM stored on the cart
    picoleco.py reset                 restart the running game, or the menu
    picoleco.py menu                  back to the menu
    picoleco.py put game.rom [NAME]   store a file on the cart (the menu must be showing)
    picoleco.py ls [DIR]              list files
    picoleco.py get NAME              print a small text file, such as PICOLECO.CFG
    picoleco.py rm NAME               delete a file
    picoleco.py format                erase the storage and start empty (asks first)
    picoleco.py info                  state, console hardware, timings, memory
    picoleco.py reboot | bootsel      restart the Pico, or put it in UF2 mode

Paths on the cart are written without a leading slash: `launch Games/x.rom`. The protocol is plain
text lines, so a terminal program works as well.

`tools/picoleco_gui.py` is a window onto the same commands. It shows the cart's state and the
console's hardware, browses the stored ROMs, uploads and deletes, edits the settings, and can run a
ROM from the PC again each time the file changes, which suits an edit, build, test loop.
With `pip install tkinterdnd2` it also takes files dragged onto it: on the run box to run a ROM, on
the list to store files in the folder shown.

How a reset from the PC works: the cart has no reset line to the console. It "parks" the Z80 on a few
bytes of code that turn the screen and sound off and loop, swaps the ROM, then restarts the console
through the cartridge port.

## Building

The firmware is in `Source/VSC-PICOLECO-SDK2` and builds with pico-sdk 2.2.0 and the Arm GNU
toolchain:

    cmake -S Source/VSC-PICOLECO-SDK2 -B build -G Ninja -DPICO_SDK_FETCH_FROM_GIT=ON -DPICO_SDK_FETCH_FROM_GIT_TAG=2.2.0
    cmake --build build

The result is `build/PICOLECO_cart.uf2`. Add `-DPICOLECO_DIAG=ON` for extra bench commands over USB
(`boottrace`, `parktest`, `flashtest`, `fakeconsole`); they cost memory and are left out by default.

The menu is a ColecoVision program, `Source/CVBasic/menu.bas`. Its compiled form is committed as
`menu_rom.h`, so the firmware builds without CVBasic. After changing the menu, compile it again with
the [visrealm fork of CVBasic](https://github.com/visrealm/CVBasic) and
[gasm80](https://github.com/visrealm/gasm80):

    python tools/mkmenu.py <folder with cvbasic, gasm80 and cvbasic_prologue.asm / _epilogue.asm>

The title screen is `Source/CVBasic/title.bas`, drawn by `tools/mktitle.py` (it needs Pillow,
`pip install pillow`, and takes its font from the CVBasic prologue):

    python tools/mktitle.py PiCOLECO "ColecoVision multicart" <CVBasic library folder>/cvbasic_prologue.asm Source/CVBasic/title.bas [preview.png]

`Source/VSC-PICOLECO-SDK2/test/run_fs_test.sh` runs the flash filesystem layer on the PC against
simulated flash. CI builds the firmware on Linux, Windows and macOS for every push, runs that test and
compiles the menu from source.

A ROM of 256K takes all of the Pico's main memory, so everything the firmware needs while a game runs
fits in the remaining 8K (see `memmap_picoleco.ld`). The protocol between the firmware and the menu is
described under MENU PROTOCOL in `coleco_cart.c`.

`Source/VSC-PICOLECO` is the original project's firmware source, kept for reference.

## Credits

* **Andrea Ottaviani (aotta)** for [PiCOLECO](https://github.com/aotta/PiCOLECO): the hardware, the
  original firmware and menu. More about the original on the
  [AtariAge forum](https://forums.atariage.com/topic/366660-picoleco-a-diy-multicart-for-colecovision/).
* **Robin Edwards** for [A8PicoCart](https://github.com/robinhedwards/A8PicoCart), the source of the
  flash filesystem and USB drive code.
* **Oscar Toledo G.** for [CVBasic](https://nanochess.org/), in which the menu is written.
* **mvancopp1**, whose [fork](https://github.com/mvancopp1/PiCOLECO) of PiCOLECO showed how to run
  ROMs too big for the Pico's memory: straight from flash, through a table of where each piece of
  the file is. The `big_roms` setting here follows that method. That fork goes further, with
  save files and more.

![PiCOLECO](Pictures/picocv3.jpg)
