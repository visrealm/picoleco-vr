# PiCOLECO
Colecovision flash multicart based on Pico clone

**NEW** version 1.0a uploaded with partial support for Megacart switch banking roms up to 128kb

version 1.0c uploaded (fixed sprite bug in Pac-Man Compilation), porting to SDK 2.2 in progress

version 1.0d uploaded (both controller works in file selector menu)

**LAST NEWS** mvancopp1 made several improvements to Picoleco in last weeks, he did a great work and I suggest everyone to check is new versions here: https://github.com/mvancopp1/PiCOLECO 


## usb-256k branch: 256k ROMs, USB while in the console, upload/reset from the PC

Based on **1.0c** (the firmware in 1.0c and 1.0d is identical; 1.0d only changed the menu ROM, so this
build embeds the 1.0c menu, extracted from `PICOLECO_1.0c.uf2`). **Not yet tested on real hardware.**

* **256k MegaCart ROMs.** The ROM buffer is now the whole 256k of main RAM and is served exactly as before.
  Everything else the firmware needs while a game runs lives in the 8k of scratch RAM (`memmap_picoleco.ld`).
  Sizes are mapped as: up to 32k plain, 64k / 128k / 256k MegaCart (16k banks, `$FFC0+`).
* **USB works while the cart is in a powered console.** The cart no longer chooses between "USB" and
  "cartridge" at power-up. The drive is there whenever the menu is showing (or there is no console);
  it reads as "no disk" while a game is loaded, because the game then owns the RAM the filesystem needs.
* **Serial command port** (the CDC interface) for uploading and resetting, driven by `tools/picoleco.py`
  (needs `pip install pyserial`):

      picoleco.py run game.rom          upload into RAM and start it (nothing is written to flash)
      picoleco.py reset                 restart the running game (or the menu)
      picoleco.py menu                  back to the menu
      picoleco.py put game.rom [NAME]   store a ROM on the cart (menu showing; --menu to go there first)
      picoleco.py launch NAME           start a ROM stored on the cart
      picoleco.py ls / rm / info / reboot / bootsel

  It is plain text, so a terminal works too (`info`, `reset`, `menu`...).

How a reset from USB works: the cart "parks" the console by answering every cartridge read with `RST 0`
apart from a tiny stub (interrupts off, screen blanked, sound off, loop). The ROM can then be swapped at
leisure, and the console is restarted the same way. `info` reports `last_park` / `last_boot` (whether the
console was actually seen doing it on the bus) and `stack_free` (lowest core 0 stack margin so far).

Build: `Source/VSC-PICOLECO-SDK2`, pico-sdk 2.2.0, Release. `test/run_fs_test.sh` runs the flash
filesystem layer on the PC against simulated flash.


PiCOLECO is a multicart DIY yourself based on cheap "purple" Raspberry Pi Pico clone.
It should works for all roms up to 32k, but there's no enough RAM on Pico to handle 128k or larger multirom.

**WARNING!** "purple" Pico has not the same pinout of original Raspberry "green" ones, you MUST use the clone or you may damage your hardware.

**NOTE** FAT FS used for flash file management is quite simple, you can't use FILENAME LONGER THAN 32 BYTES INCLUDED SUFFIX!!!!! 
PLEASE RENAME YOUR BIN FILES OR THE GAMES WON'T START AT ALL!!!

![ScreenShot](https://raw.githubusercontent.com/aotta/PiCOLECO/main/Pictures/picocv1.jpg)
![ScreenShot](https://raw.githubusercontent.com/aotta/PiCOLECO/main/Pictures/picocv2.jpg)

Kicad project and gerbers files for the pcb are in the PCB folder, you need only a diode and a push buttons for resetting the cart if needed or want restart. 
Add you pico clone, and flash the firmware ".uf2" in the Pico by connecting it while pressing button on Pico and drop it in the opened windows on PC.
After flashed with firmware, and every time you have to change your ROMS repository, you can simply connect the Pico to PC and drag&drop "BIN" files  into.

More info on AtariAge forum: https://forums.atariage.com/topic/366660-picoleco-a-diy-multicart-for-colecovision/


Even if the diode should protect your console, **DO NOT CONNECT PICO WHILE INSERTED IN A POWERED ON CONSOLE!**


## Credits
Thank to Robin Robin Edwards and his A8PicoCart (https://github.com/robinhedwards/A8PicoCart), i found very smart his way to manage the Flash RAM and the USB updates, so i admit i took large parte of his code for it!.
I used also the new and fantastic CVBasic for writing menu and file selector in Colecovision, thank to Oscar Toledo (https://nanochess.org/) for creating it.



![ScreenShot](https://raw.githubusercontent.com/aotta//PiCOLECO/main/Pictures/picocv3.jpg)
![ScreenShot](https://raw.githubusercontent.com/aotta//PiCOLECO/main/Pictures/picocv4.jpg)
