/*
//                       PiCOLECO MultiCART by Andrea Ottaviani 2024
//
//  COLECOVISION  multicart based on Raspberry Pico board -
//
//  More info on https://github.com/aotta/ 
//
//   parts of code are directly from the A8PicoCart project by Robin Edwards 2023
//  
//   Needs to be a release NOT debug build for the cartridge emulation to work
// 
//   Edit myboard.h depending on the type of flash memory on the pico clone//
//
//   v. 1.0 2024-05-15 : Initial version for Pi Pico 
//   v. 1.0c 2025-11-05: fix bug pacman compilation-porting to sdk 2.2
//   usb-256k           : 256k MegaCart, USB (CDC + drive) alive while in the console,
//                        ROM upload / reset from the PC. See README.
*/


#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pico/multicore.h"
#include "hardware/gpio.h"
#include "pico/platform.h"
#include "pico/stdlib.h"
#include "hardware/vreg.h"
#include "hardware/clocks.h"
#include "pico/divider.h"
#include "hardware/flash.h"
#include "hardware/sync.h"


#include "hardware/structs/bus_ctrl.h"
#include "hardware/structs/timer.h"
#include "hardware/structs/ssi.h"
#include "hardware/structs/xip_ctrl.h"

#include "menu_rom.h"

#include "tusb.h"
#include "ff.h"
#include "fatfs_disk.h"
#include "coleco_cart.h"

// Pico pin usage definitions

#define A0_PIN    0
#define A1_PIN    1
#define A2_PIN    2
#define A3_PIN    3
#define A4_PIN    4
#define A5_PIN    5
#define A6_PIN    6
#define A7_PIN    7
#define A8_PIN    8
#define A9_PIN    9
#define A10_PIN  10
#define A11_PIN  11
#define A12_PIN  12
#define A13_PIN  13
#define A14_PIN  14
#define A15_PIN  15  // non collegato
#define D0_PIN   16
#define D1_PIN   17
#define D2_PIN   18
#define D3_PIN   19
#define D4_PIN   20
#define D5_PIN   21
#define D6_PIN   22
#define D7_PIN   23
#define FCE0_PIN 24
#define FCE1_PIN 25
#define FCE2_PIN 26
#define FCE3_PIN 27

// Pico pin usage masks

#define A0_PIN_MASK     0x00000001L //gpio 0
#define A1_PIN_MASK     0x00000002L
#define A2_PIN_MASK     0x00000004L
#define A3_PIN_MASK     0x00000008L
#define A4_PIN_MASK     0x00000010L
#define A5_PIN_MASK     0x00000020L
#define A6_PIN_MASK     0x00000040L
#define A7_PIN_MASK     0x00000080L
#define A8_PIN_MASK     0x00000100L
#define A9_PIN_MASK     0x00000200L
#define A10_PIN_MASK    0x00000400L
#define A11_PIN_MASK    0x00000800L
#define A12_PIN_MASK    0x00001000L
#define A13_PIN_MASK    0x00002000L
#define A14_PIN_MASK    0x00004000L  //gpio 14
#define A15_PIN_MASK    0x00008000L // NON COLLEGETO
#define D0_PIN_MASK     0x00010000L //gpio 16
#define D1_PIN_MASK     0x00020000L
#define D2_PIN_MASK     0x00040000L
#define D3_PIN_MASK     0x00080000L
#define D4_PIN_MASK     0x00100000L
#define D5_PIN_MASK     0x00200000L  // gpio 21
#define D6_PIN_MASK     0x00400000L
#define D7_PIN_MASK     0x00800000L

#define FCE0_PIN_MASK   0x01000000L //gpio 24 enable $8000
#define FCE1_PIN_MASK   0x02000000L //gpio 25 enable $a000
#define FCE2_PIN_MASK   0x04000000L //gpio 26 enable $c000
#define FCE3_PIN_MASK   0x08000000L //gpio 27 enable $e000

// Aggregate Pico pin usage masks
#define ALL_GPIO_MASK  	0x0FFF7FFFL
#define BUS_PIN_MASK    0x00007FFFL
#define DATA_PIN_MASK   0x00FF0000L
#define FLAG_MASK       0x0F000000L
#define ALWAYS_IN_MASK  (BUS_PIN_MASK | FLAG_MASK)
#define ALWAYS_OUT_MASK (DATA_PIN_MASK )

#define SET_DATA_MODE_OUT   gpio_set_dir_out_masked(DATA_PIN_MASK)
#define SET_DATA_MODE_IN    gpio_set_dir_in_masked(DATA_PIN_MASK)
// We're going to erase and reprogram a region 256k from the start of flash.
// Once done, we can access this at XIP_BASE + 256k.


// Memory layout (see memmap_picoleco.ld)
//
//  ROM[]  is the whole 256k of main RAM, so a 256k MegaCart is served from RAM
//         just like everything else.
//  SVC    variables ("service zone") overlay the top 100k of ROM[]. They hold
//         what is only needed while no game is loaded: directory listing,
//         paths, the flash FS map. svc_enter() brings the zone to life,
//         svc_leave() must be called before a ROM is loaded over it.
//  Everything else (USB, stacks, the serving loops) lives in the 8k of scratch RAM.
#define SVC_BSS __attribute__((section(".svc_bss")))
extern char __svc_start__[], __svc_end__[];
extern char __svc_code_start__[], __svc_code_end__[], __svc_code_source__[];

extern unsigned char ROM[];         // = start of main RAM, ROM_SIZE bytes
#define BINLENGTH  1024*128+1       // what the menu clears: must stay below the service zone
SVC_BSS unsigned char files[256*100];
SVC_BSS char curPath[256];
SVC_BSS char path[256];
int fileda=0,filea=0;
volatile char cmd=0;
SVC_BSS char errorBuf[40];
bool cmd_executing;
volatile int bankswitch;        // 0=menu 1=32k 2=128k megacart 3=55AA>32k 4=64k megacart 5=256k megacart
int bksw=0;
int romsize;
int lastpos;

static volatile int cart_state = CART_NOCONSOLE;
static bool svc_active = false;
static volatile int park_go;
static volatile uint8_t park_quiet;     // core1 leaves the parked console without an answer
static uint8_t last_park, last_boot;     // what the bus looked like after the last USB park / start
static uint32_t core1_stack[64];

int cart_error;                          // blink code once error() has been called

static void svc_enter(void);
static void svc_leave(void);
static void utoa_dec(char *dst, unsigned v);


////////////////////////////////////////////////////////////////////////////////////
//                     Error(N)
////////////////////////////////////////////////////////////////////////////////////
void error(int numblink){
 	multicore_lockout_start_blocking();	

	gpio_set_dir(PICO_DEFAULT_LED_PIN,GPIO_OUT);
  cart_state = CART_ERROR;
  cart_error = numblink;
  while(1){
    // as before this never returns, but USB stays alive so that the PC can
    // still see what happened and reboot the cart ("reboot" / "bootsel")
    for(int i=0;i<numblink;i++) {
      gpio_put(PICO_DEFAULT_LED_PIN,true);
      usb_sleep_ms(600);
      gpio_put(PICO_DEFAULT_LED_PIN,false);
      usb_sleep_ms(500);
    }
  usb_sleep_ms(2000);
  usb_cmd_task();
  }
}

/*
 Theory of Operation
 -------------------
 Colecovision sends command to mcu on cart by writing to F000 (CMD), F001 (parameter) and menu (E002-E641) 
 Colecovision must be running from RAM when it sends a command, since the mcu on the cart will
 go away at that point. Colecovision polls 6001 until it reads $1.
*/
#pragma GCC push_options
#pragma GCC optimize ("O3")

// bank number -> offset in ROM[]. In RAM (not on core1's stack as it used to
// be) so that entering core1_serve() never has to touch flash.
// MegaCarts over 256k: the table of flash addresses sits in ROM[] above the fixed bank
#define BIG_TABLE 0x4000
#define BIG_MIN   (512 * 1024)
#define BIG_MAX   (4096 * 1024)
// The addresses that select a bank, from $8000: 64 banks is all that $FFC0-$FFFF can.
// 2M and 4M use $FF00-$FFFF, as in mvancopp1's PiCOLECO
#define MEGA_SIZE (1024 * 1024)
#define MEGA_HOT  0x7fc0
#define BIG_HOT   0x7f00
static uint32_t __not_in_flash("cart") big_mask;
static uint32_t __not_in_flash("cart") lookup_bank[16]= {
	0x0,0x4000,0x8000,0xc000,0x10000,0x14000,0x18000,0x1c000,
	0x20000,0x24000,0x28000,0x2c000,0x30000,0x34000,0x38000,0x3c000};

// MegaCart over 256k (see cart_launch): $8000-$BFFF, the last bank, is in
// ROM[]; the banked half is read straight from flash, through a table of
// where each 512 bytes of the file are. Measured on a console: the address is there
// 145ns before the chip enable, which lasts 560ns, and a flash read takes 216ns.
// So the byte is worked out as soon as the address is there, and all 4 bytes that a
// flash read fetches are kept. Assembly, because every cycle counts (4.2ns): it takes
// ~90 from the address to the data, 52 of them the flash, and a cache miss on core0 can
// hold the flash up for 51 more. The console wants the byte after ~155.
// (in the service zone, which these ROMs leave alone: see big_clock)
#define BIG_FIRST  (0x4000 >> 9)                // the first table entry is for $C000
static void __attribute__((noinline, noreturn, section(".svc_code.big"))) core1_big(void) {
	register uint32_t sio   __asm__("r1") = SIO_BASE;
	register uint32_t table __asm__("r4") = (uint32_t)(ROM + BIG_TABLE) - BIG_FIRST * 4;
	register uint32_t flags __asm__("r7") = FLAG_MASK;
	register uint32_t data  __asm__("r0") = DATA_PIN_MASK;
	register uint32_t hot   __asm__("r2") = (big_mask >= MEGA_SIZE / 0x4000 ? BIG_HOT : MEGA_HOT) >> 2;
	register uint32_t mask  __asm__("r3") = big_mask;
	register uint32_t rom   __asm__("r5") = (uint32_t)ROM;
	__asm__ volatile (
		".syntax unified            \n"
		// r0 pins  r1 SIO  r4 table of the bank  r5 address / 4 of the word in r6  r7 chip enables
		"	mov  r8, r0             \n"     // data pins
		"	mov  r9, r2             \n"     // first address / 4 that selects a bank
		"	mov  r10, r3            \n"     // banks - 1
		"	mov  r11, r5            \n"     // ROM[]
		"	mov  lr, r4             \n"     // table of bank 0
		"	movs r5, #0             \n"     // (no word yet)
		"	b    1f                 \n"

		"8:	str  r3, [r1, %[oeclr]] \n"     // the console has let go
		"1:	ldr  r0, [r1, %[in]]    \n"
		"	lsls r2, r0, #17        \n"
		"	bpl  4f                 \n"
		"	lsrs r2, r2, #19        \n"
		"	cmp  r2, r9             \n"
		"	bhs  5f                 \n"
		"	cmp  r2, r5             \n"
		"	beq  2f                 \n"
		// another 4 bytes: table[address / 512] + address % 512
		"	lsrs r3, r2, #7         \n"
		"	lsls r3, r3, #2         \n"
		"	ldr  r3, [r4, r3]       \n"
		"	lsls r5, r2, #25        \n"
		"	lsrs r5, r5, #23        \n"
		"	ldr  r6, [r1, %[in]]    \n"
		"	eors r6, r0             \n"
		"	lsls r6, r6, #17        \n"
		"	bne  7f                 \n"     // the address was still changing
		"	ldr  r6, [r3, r5]       \n"
		"	mov  r5, r2             \n"
		// the byte
		"2:	lsls r2, r0, #30        \n"
		"	lsrs r2, r2, #27        \n"
		"	mov  r3, r6             \n"
		"	lsrs r3, r2             \n"
		"	lsls r3, r3, #24        \n"
		"	lsrs r3, r3, #8         \n"
		"3:	str  r3, [r1, %[out]]   \n"     // (the data pins are the only outputs)
		"	mov  r3, r8             \n"
		"	ldr  r2, [r1, %[in]]    \n"
		"	mvns r2, r2             \n"
		"	tst  r2, r7             \n"
		"	beq  6f                 \n"
		"9:	str  r3, [r1, %[oeset]] \n"
		// until the address or the chip enable goes
		"0:	ldr  r2, [r1, %[in]]    \n"
		"	eors r2, r0             \n"
		"	lsls r2, r2, #17        \n"
		"	bne  8b                 \n"
		"	ldr  r2, [r1, %[in]]    \n"
		"	mvns r2, r2             \n"
		"	tst  r2, r7             \n"
		"	bne  0b                 \n"
		"	b    8b                 \n"

		// not selected yet
		"6:	ldr  r2, [r1, %[in]]    \n"
		"	eors r2, r0             \n"
		"	lsls r2, r2, #17        \n"
		"	bne  1b                 \n"
		"	ldr  r2, [r1, %[in]]    \n"
		"	mvns r2, r2             \n"
		"	tst  r2, r7             \n"
		"	beq  6b                 \n"
		"	b    9b                 \n"

		// $8000-$BFFF: the fixed bank
		"4:	lsls r2, r0, #18        \n"
		"	lsrs r2, r2, #18        \n"
		"	mov  r3, r11            \n"
		"	ldrb r3, [r3, r2]       \n"
		"	lsls r3, r3, #16        \n"
		"	b    3b                 \n"

		// a bank, once it is selected
		"5:	ldr  r2, [r1, %[in]]    \n"
		"	eors r2, r0             \n"
		"	lsls r2, r2, #17        \n"
		"	bne  1b                 \n"
		"	ldr  r2, [r1, %[in]]    \n"
		"	mvns r2, r2             \n"
		"	tst  r2, r7             \n"
		"	beq  5b                 \n"
		"	mov  r4, r10            \n"
		"	ands r4, r0             \n"
		"	lsls r4, r4, #7         \n"     // 32 table entries to a 16k bank
		"	add  r4, lr             \n"
		"5:	ldr  r2, [r1, %[in]]    \n"
		"	eors r2, r0             \n"
		"	lsls r2, r2, #17        \n"
		"	beq  5b                 \n"
		"7:	movs r5, #0             \n"     // forget the word
		"	b    1b                 \n"
		: "+r" (sio), "+r" (table), "+r" (flags), "+r" (data), "+r" (hot), "+r" (mask), "+r" (rom)
		: [in] "I" (SIO_GPIO_IN_OFFSET), [out] "I" (SIO_GPIO_OUT_OFFSET),
		  [oeset] "I" (SIO_GPIO_OE_SET_OFFSET), [oeclr] "I" (SIO_GPIO_OE_CLR_OFFSET)
		: "r6", "r8", "r9", "r10", "r11", "lr", "cc", "memory");
	__builtin_unreachable();
}

static void __not_in_flash_func(core1_serve)(void) {
    uint32_t addr;
    char dataWrite=0;
    uint32_t pins;
    uint8_t bank=0;
	uint8_t Ena_bank=0;

    gpio_set_dir_in_masked(ALWAYS_IN_MASK);
    // Initial conditions
    SET_DATA_MODE_IN;
    

// /*
    while(bankswitch==0) {	
	pins=gpio_get_all();
	Ena_bank=((pins & FLAG_MASK)>>FCE0_PIN);
	if (Ena_bank!=0b1111) {
		addr = (pins & BUS_PIN_MASK);
		if (Ena_bank==0b0111) {
			// $E000-$EFFF: the info block. $F000+: a read is a command
			// ($F0xx) or a selection ($F1xx) from the menu program.
			SET_DATA_MODE_OUT;
			gpio_put_masked(DATA_PIN_MASK,ROM[addr]<<16);
			SET_DATA_MODE_IN;
			// Only an address that holds still counts: while the address
			// lines settle, a read of the info block can look like one.
			if (addr>0x7000) {
				uint32_t want = pins & (BUS_PIN_MASK | FLAG_MASK);
				int n = 0;
				while (n < 6 && (gpio_get_all() & (BUS_PIN_MASK | FLAG_MASK)) == want) n++;
				if (n == 6) {
					if (addr>=0x7100) ROM[0xf001]=addr-0x7100;
					else ROM[0xf000]=addr-0x7000;
				}
			}
		  } else {
			SET_DATA_MODE_OUT;
    		gpio_put_masked(DATA_PIN_MASK,ROM[addr]<<16);
    		SET_DATA_MODE_IN;
		}
	} 	
  }	  // game choosen at this point!
//*/


  if (bankswitch==1) {
    while (1) {
  	  pins=gpio_get_all();
	  Ena_bank=((pins & FLAG_MASK)>>FCE0_PIN);	
	  addr = (pins & BUS_PIN_MASK);
	  if (Ena_bank!=0b1111) {
		addr = (pins & BUS_PIN_MASK);
		SET_DATA_MODE_OUT;
   		gpio_put_masked(DATA_PIN_MASK,ROM[addr]<<16);
   		SET_DATA_MODE_IN;
	  }  	
    }	  
   } else if ((bankswitch==2)||(bankswitch==4)||(bankswitch==5)) { //megacart 128k / 64k / 256k
	bank=0;
	int romBankMask;
	if (bankswitch==2) {
		romBankMask=7;
	} else if (bankswitch==5) {
		romBankMask=15;
	} else {
		romBankMask=3;
	}
    while (1) {
  	  pins=gpio_get_all();
  	  Ena_bank=((pins & FLAG_MASK)>>FCE0_PIN);	
	  addr = (pins & BUS_PIN_MASK);
	  switch (Ena_bank) {
        case 0b1111: break;
    	case 0b1110:
    	/////////////////// $8000 /////////////////// 
    	case 0b1101: 	
    	/////////////////// $A000 /////////////////// 
			SET_DATA_MODE_OUT;
    		gpio_put_masked(DATA_PIN_MASK,ROM[addr+lookup_bank[romBankMask]]<<16);
			SET_DATA_MODE_IN;      
	  		break;
	   	case 0b1011: 	
    	/////////////////// $C000 /////////////////// 
	   	case 0b0111: 	
    	/////////////////// $E000 /////////////////// 
			if (addr>=0x7fc0) {
		   		bank=((addr & romBankMask));
			} else {
			SET_DATA_MODE_OUT;
    		gpio_put_masked(DATA_PIN_MASK,ROM[addr+lookup_bank[bank]-0x4000]<<16);
			SET_DATA_MODE_IN;
			}   
	  		break;
	  }	
	}
    } else if (bankswitch==6) {
	core1_big();
    } else if (bankswitch==3) {
	  while (1) {
		bank=1;
		pins=gpio_get_all();
  	  	Ena_bank=((pins & FLAG_MASK)>>FCE0_PIN);	
	  	addr = (pins & BUS_PIN_MASK);
		  if (Ena_bank!=0b1111) {
     		if (addr<0x4000) {
				SET_DATA_MODE_OUT;
				gpio_put_masked(DATA_PIN_MASK,ROM[addr]<<16);
				SET_DATA_MODE_IN;
			} else { 
        	  	SET_DATA_MODE_OUT;
				if (addr==0x7f80) {
					gpio_put_masked(DATA_PIN_MASK,0);
				} else {
   					gpio_put_masked(DATA_PIN_MASK,ROM[addr+(bank-1)*0x4000]<<16);
   					SET_DATA_MODE_IN;
				}
			}
		} else {
			  if (addr==0x7f90) bank=1;
			  if (addr==0x7fa0) bank=2;
			  if (addr==0x7fb0) bank=3;
		}  
	}
   }
}

void core1_main(void) {
	multicore_lockout_victim_init();	
	core1_serve();
}

/*
 Parking (USB "run" / "reset" / "menu" / "launch")
 -------------------------------------------------
 To swap the ROM under a running console the CV is first "parked": core1 stops
 serving the game and serves park_img instead, with RST 0 ($C7) everywhere
 else. Whatever the game was doing, its next opcode fetch from the cartridge
 restarts the BIOS, which finds the $55,$AA header and jumps straight into the
 stub: interrupts off, VDP interrupt off + screen blanked, sound off, then it
 waits in a loop in its own RAM for PARK_GO at PARK_LOOP. ROM[] is not used at
 all meanwhile, so it can be reloaded at leisure.

 To start the new ROM core0 sets park_go and core1 answers with PARK_GO. The CV
 then does a RST 0, and the BIOS reads the cartridge header 61 T-states = 17us
 after that answer, by which time we are serving the ROM. The CV looks every
 35 T-states = 9.8us and can miss the first answer, so it gets PARK_GO for longer
 than that. Any other read until then gets a RST 0 ($C7).
 No bus contention is involved in either direction.
*/
#define PARK_LOOP 0x61          // what the console reads while it waits...
#define PARK_GO   0x5A          // ...for this value
#define PARK_GO_US 13           // how long it is there
static uint8_t __not_in_flash("cart") park_img[PARK_LOOP + 1] = {
	0x55, 0xAA,                 // $8000 header: start right away, no logo screen
	0,0,0,0,0,0,0,0,
	0x24, 0x80,                 // $800A start address = $8024
	0xC3, 0x24, 0x80,           // $800C JP $8024, for a console that has lost its BIOS: see below
	0xC7,0xC7,0xC7,0xC7,0xC7,0xC7,0xC7,0xC7,0xC7,     // $800F RST vectors
	0xC7,0xC7,0xC7,0xC7,0xC7,0xC7,0xC7,0xC7,0xC7,
	0xC7,0xC7,0xC7,             // $8021 NMI vector
	0xF3,                       // $8024 DI
	0x3E, 0x0F, 0xD3, 0x7F,     //       LD A,$0F / OUT ($7F),A   BIOS in, in case a crash has put the RAM of a
	                            //       Super Game Module there: the CPU then runs on into $8000
	0xDB, 0xBF,                 //       IN A,($BF)     VDP status: clear int, reset the control latch
	0x3E, 0xC0, 0xD3, 0xBF,     //       R50 = $C0: the menu leaves an F18A / PICO9918 unlocked and in
	0x3E, 0xB2, 0xD3, 0xBF,     //       80 columns; this puts its registers back and locks it, and
	                            //       on a PICO9918 (bit 6) the palette too
	                            //       (a TMS9928A takes it as R2, which every game sets anyway)
	0x3E, 0x80, 0xD3, 0xBF,     //       LD A,$80 / OUT ($BF),A
	0x3E, 0x81, 0xD3, 0xBF,     //       LD A,$81 / OUT ($BF),A   R1 = 16k, blank, no interrupt
	0x3E, 0x9F, 0xD3, 0xFF,     //       sound: all four channels off
	0x3E, 0xBF, 0xD3, 0xFF,
	0x3E, 0xDF, 0xD3, 0xFF,
	0x3E, 0xFF, 0xD3, 0xFF,
	0x21, 0x59, 0x80,           // $804B LD HL,$8059     wait in the console's RAM
	0x11, 0x00, 0x70,           //       LD DE,$7000
	0x01, 0x08, 0x00,           //       LD BC,8
	0xED, 0xB0,                 //       LDIR
	0xC3, 0x00, 0x70,           //       JP $7000
	0x3A, PARK_LOOP, 0x80,      // $8059 LD A,($8000+PARK_LOOP)
	0xFE, PARK_GO,              //       CP PARK_GO
	0x20, 0xF9,                 //       JR NZ,$7000
	0xC7,                       //       RST 0
	0x00,                       // $8061 (PARK_LOOP)
};

static void __not_in_flash_func(core1_park)(void) {
    uint32_t pins, addr, d, t0, now;
    int started=0;

	multicore_lockout_victim_init();	// error() still needs to be able to stop us
    gpio_set_dir_in_masked(ALWAYS_IN_MASK);
    SET_DATA_MODE_IN;

    while (!park_go) {
		if (park_quiet) continue;
		pins=gpio_get_all();
		if (((pins & FLAG_MASK)>>FCE0_PIN)!=0b1111) {
			addr = (pins & BUS_PIN_MASK);
			d = 0xC7;
			if (addr < sizeof(park_img)) d = park_img[addr];
			SET_DATA_MODE_OUT;
			gpio_put_masked(DATA_PIN_MASK,d<<16);
			SET_DATA_MODE_IN;
		}
    }
    // go: PARK_GO, and RST 0 on any other read, for PARK_GO_US from the first one, then the ROM
    t0 = timer_hw->timerawl;
    while (1) {
		pins=gpio_get_all();
		if (((pins & FLAG_MASK)>>FCE0_PIN)!=0b1111) {
			SET_DATA_MODE_OUT;
			gpio_put_masked(DATA_PIN_MASK,((pins & BUS_PIN_MASK)==PARK_LOOP ? PARK_GO : 0xC7)<<16);
			SET_DATA_MODE_IN;
			if (!started) { started=1; t0 = timer_hw->timerawl; }
		}
		now = timer_hw->timerawl;
		if (started) { if ((now - t0) >= PARK_GO_US) break; }
		else if ((now - t0) >= 100000) break;       // nobody is reading the cartridge
    }
    core1_serve();
}
#pragma GCC pop_options
////////////////////////////////////////////////////////////////////////////////////
//                     MENU Reset
////////////////////////////////////////////////////////////////////////////////////    

// Force the console to restart: put RST 0 ($C7) on its data bus for 3ms while
// no chip enable is active, three times, as the original does.
static void reset_pulse(void) {
  uint32_t t0 = timer_hw->timerawl;
  // wait for the cartridge to be deselected (give up after 100ms)
  while ((((gpio_get_all() & FLAG_MASK)>>FCE0_PIN)!=0b1111) && ((timer_hw->timerawl - t0) < 100000));
  SET_DATA_MODE_OUT;
  gpio_put_masked(DATA_PIN_MASK,0xc7<<16);
  t0 = timer_hw->timerawl;
  while ((timer_hw->timerawl - t0) < 3000);
  SET_DATA_MODE_IN;
}

void reset() {
  reset_pulse();
  reset_pulse();
  reset_pulse();
}       

////////////////////////////////////////////////////////////////////////////////////

typedef struct {
	char isDir;
	char filename[13];
	char long_filename[64];
	uint32_t size;
	char sgm;               // 0 not looked at yet, 1 no, 2 uses its sound chip, 3 needs its RAM
} DIR_ENTRY;
static uint8_t sgm_fitted;  // the menu found a Super Game Module in the console
// settings from PICOLECO.CFG (see menu_config)
#define OPT_COL40 1
#define OPT_ROW24 2
#define OPT_NOTITLE 4
#define OPT_NOSCAN 8
#define OPT_NOEXT 16
#define OPT_NOBIG 32      // no ROMs over 256k (those are served from flash)
static uint8_t menu_opts;
int cart_sgm(void) { return sgm_fitted; }
static uint8_t vdp_kind, vdp_ver;     // as the menu reports them: 1 TMS9928A, 2 F18A, 3 PICO9918; its firmware version
void cart_hw(int out[4]);

int num_dir_entries = 0; // how many entries in the current directory

int entry_compare(const void* p1, const void* p2)
{
	DIR_ENTRY* e1 = (DIR_ENTRY*)p1;
	DIR_ENTRY* e2 = (DIR_ENTRY*)p2;
	if (!strcmp(e1->filename, "..")) return -1;
	if (!strcmp(e2->filename, "..")) return 1;
	if (e1->isDir && !e2->isDir) return -1;
	else if (!e1->isDir && e2->isDir) return 1;
	else return strcasecmp(e1->long_filename, e2->long_filename);
}

char *get_filename_ext(char *filename) {
    char *dot = strrchr(filename, '.');
    if(!dot || dot == filename) return "";
    return dot + 1;
}

int is_valid_file(char *filename) {
	char *ext = get_filename_ext(filename);
	return strcasecmp(ext, "ROM") == 0 || strcasecmp(ext, "COL") == 0 ||
	       strcasecmp(ext, "BIN") == 0 || strcasecmp(ext, "CV") == 0;
}

SVC_BSS FILINFO fno;

// Adds up the files in folder p and the folders in it: bytes of every
// file, and how many are ROMs. p is the global path, put back as it was.
static void dir_scan(char *p, int depth, uint32_t *bytes, unsigned *roms) {
	DIR d;
	size_t len = strlen(p);
	if (f_opendir(&d, p) != FR_OK) return;
	while (f_readdir(&d, &fno) == FR_OK && fno.fname[0]) {
		if (fno.fattrib & (AM_HID | AM_SYS)) continue;
		if (fno.fattrib & AM_DIR) {
			if (depth < 4 && len + 2 + strlen(fno.fname) < sizeof(path)) {
				p[len] = '/'; strcpy(p + len + 1, fno.fname);
				dir_scan(p, depth + 1, bytes, roms);
				p[len] = 0;
			}
		} else {
			*bytes += fno.fsize;
			if (is_valid_file(fno.fname)) (*roms)++;
		}
	}
	f_closedir(&d);
}

int read_directory(char *path) {
	int ret = 0;
	num_dir_entries = 0;
	DIR_ENTRY *dst = (DIR_ENTRY *)&files[0];

    if (!fatfs_is_mounted())
       mount_fatfs_disk();

	FATFS FatFs;
	if (f_mount(&FatFs, "", 1) == FR_OK) {
		DIR dir;
		if (f_opendir(&dir, path) == FR_OK) {
			if (path[0]) {      // not the root: the way back up comes first
				dst->isDir = 1;
				strcpy(dst->filename, "..");
				strcpy(dst->long_filename, "..");
				dst->size = 0; dst->sgm = 0;
				dst++;
				num_dir_entries++;
			}
			while (num_dir_entries < 99) {
				if (f_readdir(&dir, &fno) != FR_OK || fno.fname[0] == 0)
					break;
				if (fno.fattrib & (AM_HID | AM_SYS))
					continue;
				dst->isDir = fno.fattrib & AM_DIR ? 1 : 0;
				if (!dst->isDir)
					if (!is_valid_file(fno.fname)) continue;
				// copy file record to first ram block
				// long file name
				strncpy(dst->long_filename, fno.fname, 63);
				dst->long_filename[63] = 0;
				dst->size = fno.fsize; dst->sgm = 0;
				// 8.3 name
				if (fno.altname[0])
		            strcpy(dst->filename, fno.altname);
				else {	// no altname when lfn is 8.3
					strncpy(dst->filename, fno.fname, 12);
					dst->filename[12] = 0;
				}
	            dst++;
				num_dir_entries++;
			}
			f_closedir(&dir);
		}
		else
			strcpy(errorBuf, "Can't read directory");
		f_mount(0, "", 1);
		qsort((DIR_ENTRY *)&files[0], num_dir_entries, sizeof(DIR_ENTRY), entry_compare);
		ret = 1;
	}
	else
		strcpy(errorBuf, "Can't read flash memory");
	return ret;
}

int filesize(char *filename) {

	FATFS FatFs;
	int car_file = 0;
	UINT br = 0;

	if (f_mount(&FatFs, "", 1) != FR_OK) {
		error(1);
		return 0;
	}

	FIL fil;
	if (f_open(&fil, filename, FA_READ) != FR_OK) {
		usb_sleep_ms(10000);
		error(2);
		goto cleanup;
	}

	//int bytes_to_read = 128 * 1024;
	int byteslong = f_size(&fil);
	romsize=byteslong;
	char tmp[2]={0,0};
    unsigned char *dst = &tmp[0];

	f_read(&fil,dst,2,&br);
	bksw=1;
    if (romsize>(32*1024)) {
		bksw=2;
		if (romsize<128*1024) bksw=4;	
		if (romsize>128*1024) bksw=5;	// 256k megacart
    	if ((tmp[0]==0x55) && (tmp[1]==0xAA)) bksw=3; //poi rimetti
	
	}

closefile:
	f_close(&fil);
cleanup:
	f_mount(0, "", 1);

	return byteslong;
}


/* load file in  ROM */

int load_file(char *filename) {
	FATFS FatFs;
	UINT br = 0;
	UINT bw = 0;

	
	if (f_mount(&FatFs, "", 1) != FR_OK) {
		error(1);
	}
	FIL fil;
	if (f_open(&fil, filename, FA_READ) != FR_OK) {
		error(2);
	}
	unsigned char *dst = &ROM[0];
	// read the file to flash RAM
	if (f_read(&fil, dst, ROM_SIZE, &br) != FR_OK) {
	//	ROM[6002+30]='!';
		error(3);
	}
   //ROM[6002+46]='w';
closefile:
	f_close(&fil);
	    
cleanup:
	f_mount(0, "", 1);

	return br;
}

////////////////////////////////////////////////////////////////////////////////////
//                     filelist
////////////////////////////////////////////////////////////////////////////////////

/*
 MENU PROTOCOL (version 2)
 -------------------------
 The cartridge port has no write line, so the menu program (Source/CVBasic/
 menu.bas) talks to us by reading: a read of $F000+n is command n (MENU_CMD_*),
 a read of $F100+n selects entry n (1 = first on the page). Command $20+n
 asks for pages of n entries. We answer through
 the info block at $E000 (ROM[0x6000]) and then increment its sequence number,
 which is what the menu waits for.

   +0  'P','C'   present once the cart is ready
   +2  2         protocol version
   +3  sequence number
   +4  status    0 ok, 1 = message at +96 is an error
   +5  1 while a PC is connected over USB (kept up to date, no sequence change)
   +6  page, pages (page counts from 0)
   +8  entries on this page, entries in the directory (255 max)
   +10 page as text, "1/3", 6 characters
   +16 firmware version, 16 characters, zero padded
   +32 build date, 16
   +48 current directory, 48
   +96 message, 31
   +127 entry the menu should start on
   +$A80 directory summary as text ("12 items, 14.9M free"), 32
   +128 up to 40 entries of 64 bytes:
        +0  flags: 1 directory, 2 cannot be run (too big)
        +1  size as text, 6 characters, right aligned
        +7  type as text, 8 characters
        +16 name, 48 characters, zero padded
*/
#define INFO        0x6000
#define INFO_ENT(n) (INFO + 128 + (n) * 64)
#define PAGE_MAX    40
static int page_len = 20;       // entries per page: the menu says how many it shows

static const char *menu_msg;        // error to show with the next answer
static uint32_t free_kb;            // free space on the cart, from the last listing
SVC_BSS static FATFS probe_fs;
SVC_BSS static FIL probe_fil;

// A ROM over 256k that can be run from flash: a MegaCart of 512k, 1M, 2M or 4M (unless big_roms=off)
static bool big_ok(uint32_t size) {
	return !(menu_opts & OPT_NOBIG) && size >= BIG_MIN && size <= BIG_MAX && !(size & (size - 1));
}
static void put_field(unsigned char *d, const char *s, int n) {
	int i = 0;
	for (; i < n && s[i]; i++) d[i] = s[i];
	for (; i < n; i++) d[i] = 0;
}

static void put_right(unsigned char *d, const char *s, int n) {
	int len = strlen(s);
	memset(d, ' ', n);
	if (len > n) len = n;
	memcpy(d + n - len, s, len);
}

// entries da..a-1 of the directory become the page the menu shows
void filelist(DIR_ENTRY* en,int da, int a)
{
	char txt[12];
	if (a > num_dir_entries) a = num_dir_entries;
	int n = a - da;
	if (n > page_len) n = page_len;
	memset(&ROM[INFO_ENT(0)], 0, PAGE_MAX * 64);
	bool mounted = (f_mount(&probe_fs, "", 1) == FR_OK);
	if (mounted) {
		DWORD ncl; FATFS *fs;
		if (f_getfree("", &ncl, &fs) == FR_OK) free_kb = ncl * fs->csize / 2;
		// a folder's size is what is in it
		for (int i = 0; i < n; i++) {
			DIR_ENTRY *e = &en[da + i];
			if (!e->isDir || !strcmp(e->filename, "..")) continue;
			uint32_t bytes = 0; unsigned roms = 0;
			strcpy(path, curPath); strcat(path, "/"); strcat(path, e->filename);
			dir_scan(path, 0, &bytes, &roms);
			e->size = bytes;
		}
	}
	for (int i = 0; i < n; i++) {
		DIR_ENTRY *e = &en[da + i];
		unsigned char *d = &ROM[INFO_ENT(i)];
		const char *type = "";
		if (e->isDir) {
			d[0] = 1;
			if (strcmp(e->filename, "..")) {
				utoa_dec(txt, (e->size + 1023) / 1024);
				strcat(txt, "K ");
				put_right(d + 1, txt, 6);
				type = "<DIR>";
			} else type = "<UP>";
		} else {
			utoa_dec(txt, (e->size + 1023) / 1024);
			strcat(txt, e->size > ROM_SIZE && big_ok(e->size) ? "K*" : "K ");   // *: runs partly from flash
			put_right(d + 1, txt, 6);
			if (e->size > ROM_SIZE) {
				if (big_ok(e->size)) type = "MegaCart"; else { d[0] = 2; type = "TOO BIG"; }
			}
			else if (e->size <= 32 * 1024) type = "ROM";
			else {
				// a banked ROM that starts with a header is not a MegaCart
				unsigned char hdr[2] = {0, 0};
				UINT br;
				type = "MegaCart";
				strcpy(path, curPath); strcat(path, "/"); strcat(path, e->filename);
				if (mounted && f_open(&probe_fil, path, FA_READ) == FR_OK) {
					f_read(&probe_fil, hdr, 2, &br);
					f_close(&probe_fil);
					if (hdr[0] == 0x55 && hdr[1] == 0xAA) type = "Banked";
				}
			}
		}
		put_field(d + 7, type, 8);
		if (!e->isDir && (menu_opts & OPT_NOEXT)) {     // the name without .rom / .col / .bin
			char nm[64];
			strcpy(nm, e->long_filename);
			char *dot = strrchr(nm, '.');
			if (dot && dot != nm) *dot = 0;
			put_field(d + 16, nm, 48);
		} else
		put_field(d + 16, e->long_filename, 48);
	}
	if (mounted) f_mount(0, "", 1);
}

// The list area of the 80-column menu, ready drawn: page_len rows of 80
// characters at $C000 and their colours at $D000, which the menu copies to the
// VDP in one go (building them a character at a time in BASIC takes seconds).
// Layout, character codes and colours must match menu.bas.
#define LIST_CHARS  0x4000
#define LIST_ATTRS  0x5000
static void render_list(int n) {
	int total = num_dir_entries;
	int thumb0 = 0, thumb1 = page_len - 1;
	if (total > page_len) {
		thumb0 = fileda * page_len / total;
		thumb1 = thumb0 + page_len * page_len / total;
	}
	for (int i = 0; i < page_len; i++) {
		unsigned char *ch = &ROM[LIST_CHARS + i * 80];
		unsigned char *at = &ROM[LIST_ATTRS + i * 80];
		unsigned char *e = &ROM[INFO_ENT(i)];
		unsigned char colour = 0xE4;                    // grey on dark blue
		memset(ch, ' ', 80);
		if (i < n) {
			for (int k = 0; k < 48; k++) ch[3 + k] = (e[16 + k] >= 32 && e[16 + k] < 127) ? e[16 + k] : ' ';
			memcpy(ch + 55, e + 1, 6);
			for (int k = 0; k < 8; k++) ch[65 + k] = e[7 + k] ? e[7 + k] : ' ';
			if (e[0] & 1) { colour = 0xB4; ch[1] = 13; ch[2] = 14; }  // directory: light yellow, with a folder beside it
			if (e[0] & 2) colour = 0x54;                // cannot run: light blue
			DIR_ENTRY *de = (DIR_ENTRY *)&files[0] + fileda + i;
			e[0] &= 3; e[15] = 0;
			if (!e[0] && de->sgm >= 2) {
				e[15] = de->sgm;                    // the menu draws the same when it redraws a row
				memcpy(ch + 74, de->sgm == 3 ? "Yes" : "AY ", 3);
				if (de->sgm == 3 && !sgm_fitted) { colour = 0x54; e[0] |= 4; }   // needs a module that is not there
			}
		} else if (n == 0 && i == 1)
			memcpy(ch + 3, "(no ROMs here)", 14);
		ch[0] = 2;                                      // window border
		ch[79] = total <= page_len ? 2 : (i >= thumb0 && i <= thumb1) ? 8 : 7;   // border / scroll bar
		memset(at, colour, 80);
		at[0] = at[79] = 0xE4;
	}
}

// Where the menu was, kept in RAM that a reset of the cart does not clear (the
// on-board reset button) but that does not survive power off.
static struct {
	uint32_t magic;
	uint16_t fileda;
	uint8_t sel, sum;
	char path[80];
} keep __attribute__((section(".uninitialized_data")));
#define KEEP_MAGIC 0x504C4B31
static uint8_t keep_sel;

static uint8_t keep_sum(void) {
	uint8_t s = 0x5A + keep.fileda + (keep.fileda >> 8) + keep.sel;
	for (unsigned i = 0; i < sizeof(keep.path); i++) s += keep.path[i];
	return s;
}
static void keep_save(void) {
	keep.magic = 0;
	if (strlen(curPath) >= sizeof(keep.path)) return;
	memset(keep.path, 0, sizeof(keep.path));
	strcpy(keep.path, curPath);
	keep.fileda = fileda;
	keep.sel = keep_sel;
	keep.sum = keep_sum();
	keep.magic = KEEP_MAGIC;
}
// (call with the service zone alive and empty)
static void keep_restore(void) {
	keep_sel = 0;
	if (keep.magic != KEEP_MAGIC || keep.sum != keep_sum() || keep.path[sizeof(keep.path) - 1]) return;
	strcpy(curPath, keep.path);
	fileda = keep.fileda;
	keep_sel = keep.sel;
}

static void text_add(char *d, const char *s) { strcat(d, s); }
static void text_num(char *d, unsigned v) { utoa_dec(d + strlen(d), v); }

// Details of the selected entry for the menu's panel: three rows of 80
// characters at $DD00 (only shown with 48 rows).
#define DETAIL_CHARS 0x5D00
SVC_BSS static unsigned char crc_buf[512];
static int mapper_for(const unsigned char *hdr, int size);
static uint32_t crc32_update(uint32_t c, const unsigned char *p, int n) {
	static const uint32_t t[16] = {
		0x00000000,0x1DB71064,0x3B6E20C8,0x26D930AC,0x76DC4190,0x6B6B51F4,0x4DB26158,0x5005713C,
		0xEDB88320,0xF00F9344,0xD6D6A3E8,0xCB61B38C,0x9B64C2B0,0x86D3D2D4,0xA00AE278,0xBDBDF21C };
	while (n--) { c ^= *p++; c = t[c & 15] ^ (c >> 4); c = t[c & 15] ^ (c >> 4); }
	return c;
}
static void detail_row(int row, const char *s) {
	unsigned char *d = &ROM[DETAIL_CHARS + row * 80];
	int i = 0;
	memset(d, ' ', 80);
	for (; s[i] && i < 76; i++) d[2 + i] = (s[i] >= 32 && s[i] < 127) ? s[i] : ' ';
	d[0] = d[79] = 2;
}
// Does a ROM use a Super Game Module? Needing its RAM shows as LD A,1 / OUT ($53),A;
// using only its sound chip as OUT ($50),A with OUT ($51),A a few bytes on.
static void sgm_scan(DIR_ENTRY *e) {
	UINT br = 0;
	uint32_t w = 0, pos = 0, sel_at = 0;
	char found = 1;
	if (e->isDir || e->size > ROM_SIZE) { e->sgm = 1; return; }
	strcpy(path, curPath); strcat(path, "/"); strcat(path, e->filename);
	if (f_mount(&probe_fs, "", 1) != FR_OK) return;
	if (f_open(&probe_fil, path, FA_READ) == FR_OK) {
		while (found != 3 && f_read(&probe_fil, crc_buf, sizeof(crc_buf), &br) == FR_OK && br) {
			for (UINT i = 0; i < br; i++) {
				w = (w << 8) | crc_buf[i];
				pos++;
				if (w == 0x3E01D353) { found = 3; break; }
				if ((w & 0xFFFF) == 0xD350) sel_at = pos;
				else if ((w & 0xFFFF) == 0xD351 && sel_at && pos - sel_at <= 8) found = 2;
			}
		}
		f_close(&probe_fil);
		e->sgm = found;
	}
	f_mount(0, "", 1);
}

// The second pass over a page: one file each time round while the menu is idle,
// then the list is drawn again with what was found.
static bool scan_on, scan_changed;
static void scan_step(void) {
	if (!scan_on) return;
	DIR_ENTRY *en = (DIR_ENTRY *)&files[0];
	int to = filea > num_dir_entries ? num_dir_entries : filea;
	for (int i = fileda; i < to; i++)
		if (!en[i].sgm) {
			sgm_scan(&en[i]);
			if (!en[i].sgm) en[i].sgm = 1;      // could not be read: do not try again
			if (en[i].sgm >= 2) scan_changed = true;
			return;
		}
	if (scan_changed) {
		if (*(volatile unsigned char *)&ROM[0xf000]) return;    // a command first; it draws the list too
		render_list(to - fileda);
		ROM[INFO + 3]++;
	}
	scan_on = scan_changed = false;
}

// PICOLECO.CFG in the root of the cart, one setting to a line:
//   columns=40        the 40 column menu on an F18A / PICO9918 too
//   rows=24           80x24 on a PICO9918 that could do 80x48
//   title=off         no title screen
//   sgm_scan=off      do not look through each page's ROMs for SGM use
//   extensions=off    list names without .rom / .col / .bin
//   big_roms=off      no MegaCarts of 512k to 4M (they are served from flash)
//   key1=Games/x.rom  keypad 1 (also 0-9, * and #) starts that ROM, from the title or the menu
// Anything else is ignored (so # starts a comment).
static bool cfg_stale = true;
static uint16_t key_mask;
SVC_BSS static char key_path[12][80];
SVC_BSS static char cfg_buf[1536];
static bool cfg_is(const char *v, const char *want) {
	for (; *want; v++, want++) if ((*v | 0x20) != *want) return false;
	return *v == 0;
}
static void menu_config(void) {
	UINT br = 0;
	cfg_stale = false;
	menu_opts = 0;
	key_mask = 0;
	if (f_mount(&probe_fs, "", 1) != FR_OK) return;
	if (f_open(&probe_fil, "PICOLECO.CFG", FA_READ) == FR_OK) {
		f_read(&probe_fil, cfg_buf, sizeof(cfg_buf) - 1, &br);
		f_close(&probe_fil);
		cfg_buf[br] = 0;
		for (char *line = cfg_buf, *next; line && *line; line = next) {
			next = strchr(line, '\n');
			if (next) *next++ = 0;
			char *eq = strchr(line, '=');
			if (!eq) continue;
			// key: lower case, no blanks. value: blanks trimmed from both ends
			char *k = line, *ke = eq, *v = eq + 1, *ve = v + strlen(v);
			while (*k == ' ' || *k == '\t') k++;
			while (ke > k && (ke[-1] == ' ' || ke[-1] == '\t')) ke--;
			*ke = 0;
			for (char *q = k; *q; q++) if (*q >= 'A' && *q <= 'Z') *q += 32;
			while (*v == ' ' || *v == '\t') v++;
			while (ve > v && (ve[-1] == ' ' || ve[-1] == '\t' || ve[-1] == '\r')) ve--;
			*ve = 0;
			if (!strcmp(k, "columns") && cfg_is(v, "40")) menu_opts |= OPT_COL40;
			else if (!strcmp(k, "rows") && cfg_is(v, "24")) menu_opts |= OPT_ROW24;
			else if (!strcmp(k, "title") && cfg_is(v, "off")) menu_opts |= OPT_NOTITLE;
			else if (!strcmp(k, "sgm_scan") && cfg_is(v, "off")) menu_opts |= OPT_NOSCAN;
			else if (!strcmp(k, "extensions") && cfg_is(v, "off")) menu_opts |= OPT_NOEXT;
			else if (!strcmp(k, "big_roms") && cfg_is(v, "off")) menu_opts |= OPT_NOBIG;
			else if (!strncmp(k, "key", 3) && k[3] && !k[4] && *v) {
				int n = k[3] >= '0' && k[3] <= '9' ? k[3] - '0' : k[3] == '*' ? 10 : k[3] == '#' ? 11 : -1;
				if (*v == '/') v++;
				if (n >= 0 && strlen(v) < sizeof(key_path[0])) { strcpy(key_path[n], v); key_mask |= 1 << n; }
			}
		}
	}
	f_mount(0, "", 1);
}
int cart_menu_opts(void) { return menu_opts; }

static void render_detail(int numfile) {
	static const char hex[] = "0123456789ABCDEF";
	char txt[100];
	DIR_ENTRY *e = (DIR_ENTRY *)&files[0] + numfile;
	detail_row(0, ""); detail_row(1, ""); detail_row(2, "");
	if (numfile < 0 || numfile >= num_dir_entries) return;
	strcpy(txt, "Name:   "); text_add(txt, e->long_filename);
	detail_row(0, txt);
	if (e->isDir) {
		if (!strcmp(e->filename, "..")) { detail_row(1, "Back to the folder above"); return; }
		uint32_t bytes = 0; unsigned roms = 0;
		strcpy(path, curPath); strcat(path, "/"); strcat(path, e->filename);
		if (f_mount(&probe_fs, "", 1) == FR_OK) { dir_scan(path, 0, &bytes, &roms); f_mount(0, "", 1); }
		strcpy(txt, "Size:   "); text_num(txt, bytes); text_add(txt, " bytes     Type: Folder, ");
		text_num(txt, roms); text_add(txt, roms == 1 ? " ROM" : " ROMs");
		detail_row(1, txt);
		return;
	}
	uint32_t crc = 0xFFFFFFFF, done = 0;
	unsigned char first[2] = {0, 0}, hdr[64];
	UINT br = 0;
	bool ok = false;
	memset(hdr, 0, sizeof(hdr));
	strcpy(path, curPath); strcat(path, "/"); strcat(path, e->filename);
	if (f_mount(&probe_fs, "", 1) == FR_OK) {
		if (f_open(&probe_fil, path, FA_READ) == FR_OK) {
			ok = true;
			while (done < e->size) {
				if (f_read(&probe_fil, crc_buf, sizeof(crc_buf), &br) != FR_OK || !br) { ok = false; break; }
				if (!done) { first[0] = crc_buf[0]; first[1] = crc_buf[1]; }
				crc = crc32_update(crc, crc_buf, br);
				done += br;
			}
			// the cartridge header: at the start, or in a MegaCart's last 16k
			int m = mapper_for(first, e->size);
			uint32_t at = (m == 2 || m == 4 || m == 5) ? e->size - 0x4000 : 0;
			if (ok && f_lseek(&probe_fil, at) == FR_OK) f_read(&probe_fil, hdr, sizeof(hdr), &br);
			f_close(&probe_fil);
			strcpy(txt, "Size:   "); text_num(txt, e->size); text_add(txt, " bytes     Type: ");
			text_add(txt, big_ok(e->size) ? "MegaCart, runs from flash" :
			              e->size > ROM_SIZE ? "too big (256K max)" :
			              m == 1 ? "ROM" : m == 3 ? "banked, 16K pages" :
			              m == 4 ? "MegaCart, 4 banks" : m == 2 ? "MegaCart, 8 banks" : "MegaCart, 16 banks");
			if (ok) {
				char *p = txt + strlen(txt);
				crc = ~crc;
				int gap = 76 - 15 - (int)strlen(txt);  // the panel is 76 wide: closer up for a long line
				if (gap > 5) gap = 5;
				if (gap < 1) gap = 1;
				memset(p, ' ', gap); p += gap;
				strcpy(p, "CRC32: "); p += 7;
				for (int i = 28; i >= 0; i -= 4) *p++ = hex[(crc >> i) & 15];
				*p = 0;
			}
			detail_row(1, txt);
			// title text after the header, if that is what is there
			int n = 0;
			while (n < (int)sizeof(hdr) - 0x24 && hdr[0x24 + n] >= 32 && hdr[0x24 + n] < 127) n++;
			if (!e->sgm) sgm_scan(e);
			strcpy(txt, "Start:  $");
			{ char *p = txt + strlen(txt); unsigned a = hdr[10] | (hdr[11] << 8);
			  for (int i = 12; i >= 0; i -= 4) *p++ = hex[(a >> i) & 15]; *p = 0; }
			if (e->sgm >= 2) text_add(txt, e->sgm == 3 ? "   SGM: required" : "   SGM: sound (AY) only");
			if (n >= 4) {
				text_add(txt, "   Title: ");
				char *p = txt + strlen(txt);
				memcpy(p, &hdr[0x24], n); p[n] = 0;
			}
			detail_row(2, txt);
		}
		f_mount(0, "", 1);
	}
}

// Everything else in the info block, then tell the menu its answer is ready.
static void menu_done(void) {
	unsigned char *b = &ROM[INFO];
	char txt[16];
	int n = (filea > num_dir_entries ? num_dir_entries : filea) - fileda;
	int pages = (num_dir_entries + page_len - 1) / page_len;
	if (n < 0) n = 0;
	if (pages < 1) pages = 1;
	scan_on = false; scan_changed = false;      // (armed below, once the settings are known)
	if (cfg_stale) menu_config();
	ROM[INFO + 0xAA0] = menu_opts;
	scan_on = !(menu_opts & OPT_NOSCAN);
	for (int k = 0; k < 12; k++) ROM[INFO + 0xAA4 + k] = (key_mask >> k) & 1;     // keypad keys that start a ROM
	b[2] = 2;
	b[4] = menu_msg ? 1 : 0;
	b[6] =  fileda / page_len;
	b[7] = pages;
	b[8] = n;
	b[9] = num_dir_entries > 255 ? 255 : num_dir_entries;
	utoa_dec(txt,  fileda / page_len + 1);
	strcat(txt, "/");
	utoa_dec(txt + strlen(txt), pages);
	put_right(b + 10, txt, 6);
	put_field(b + 16, PICOLECO_VERSION, 16);
	put_field(b + 32, __DATE__, 16);
	put_field(b + 48, curPath[0] ? curPath : "/", 48);
	put_field(b + 96, menu_msg ? menu_msg : "", 31);
	menu_msg = 0;
	b[127] = keep_sel;                  // entry to start on
	{	// "12 items, 14.9M free" for the window's bottom border
		char t[40];
		t[0] = 0;
		text_num(t, num_dir_entries - (curPath[0] ? 1 : 0));
		text_add(t, " items, ");
		text_num(t, free_kb / 1024); text_add(t, ".");
		text_num(t, (free_kb % 1024) * 10 / 1024);
		text_add(t, "M free");
		put_field(&ROM[INFO + 0xA80], t, 32);
	}
	keep_save();
	render_list(n);
	b[0] = 'P'; b[1] = 'C';
	b[3]++;
}

////////////////////////////////////////////////////////////////////////////////////
//                     ColecoMenu
////////////////////////////////////////////////////////////////////////////////////
void colecoMenu(int tipo) { // 1=start,2=next page, 3=prev page, 4=dir up
  int maxfile=0;
  int ret=0;
  if (cfg_stale) menu_config();   // the settings decide how names are listed

 switch (tipo) {
    case 1:
    /////////////////// TIPO 1 /////////////////// 
      ret = read_directory(curPath);
		  if (!(ret)) error(1);
		  if (fileda>=num_dir_entries) fileda=0;
		  filea=fileda+page_len;
		  if (filea>num_dir_entries) filea=num_dir_entries;
		  filelist((DIR_ENTRY *)&files[0],fileda,filea);

      break;
    case 2: 	
/////////////////// TIPO 2 /////////////////// 
	 if (filea<num_dir_entries) {
        maxfile=page_len;
		    if ((filea+maxfile)>num_dir_entries) maxfile=num_dir_entries-filea;
   	    fileda=filea;
		    filea=fileda+maxfile;
    		filelist((DIR_ENTRY *)&files[0],fileda,filea); 
      }
      break;
    case 3:    
	 /////////////////// TIPO 3 /////////////////// 
   	  if (fileda>=page_len) {
  	    fileda=fileda-page_len;
		    filea=fileda+page_len;
		    filelist((DIR_ENTRY *)&files[0],fileda,filea);	
	    }
	   
    break;
  }
}
////////////////////////////////////////////////////////////////////////////////////
//                     Directory Up
////////////////////////////////////////////////////////////////////////////////////
void DirUp() {
	int len = strlen(curPath);
	if (len>0) {
		while (len && curPath[--len] != '/');
		curPath[len] = 0;
	}

}
////////////////////////////////////////////////////////////////////////////////////
//                     LOAD Game
////////////////////////////////////////////////////////////////////////////////////
static void utoa_dec(char *dst, unsigned v) {    // sprintf("%d") without dragging printf in
	char tmp[10];
	int n=0;
	do { tmp[n++] = '0' + (v % 10); v /= 10; } while (v);
	while (n) *dst++ = tmp[--n];
	*dst = 0;
}

// returns 1 when a game was started, 0 when we are still in the menu
int cart_launch(const char *name);
static void big_clock(bool on);
static void big_wait(void);
static void big_hold(void);
static bool big_pending;

int LoadGame(){
	int numfile=ROM[0xf001]+fileda-1;
	DIR_ENTRY *entry = (DIR_ENTRY *)&files[0];

	if (numfile<0 || numfile>=num_dir_entries) return 0;
	entry += numfile;
	keep_sel = entry->isDir ? 0 : numfile - fileda;
	if (!entry->isDir) keep_save();
	if (entry->isDir && !strcmp(entry->filename, "..")) {
		// up a directory, back to the page we came from
		DirUp();
		fileda=lastpos;
		lastpos=0;
		colecoMenu(1);
		return 0;
	}
	if (entry->isDir) {
		if (strlen(curPath) + 14 >= sizeof(curPath)) return 0;
		lastpos=fileda;
		strcat(curPath, "/");
		strcat(curPath, entry->filename);
		fileda=0;
		colecoMenu(1);
		return 0;
	}
	if (entry->size > ROM_SIZE && !big_ok(entry->size)) {
		menu_msg = (menu_opts & OPT_NOBIG) ? "TOO BIG (256K MAX)" : "NOT 512K, 1M, 2M OR 4M";
		return 0;
	}
	// open by the 8.3 name: it always fits
	strcpy(path, curPath);
	strcat(path, "/");
	strcat(path, entry->filename);
	// Start it the same way a USB "launch" does: park the console, load, reboot
	// it into the ROM. If that fails the console is put back in the menu.
	cart_launch(path);
	return 1;
}
////////////////////////////////////////////////////////////////////////////////////
//                     Service zone
////////////////////////////////////////////////////////////////////////////////////

// Sleep while keeping USB alive (but without running PC commands).
void usb_sleep_ms(uint32_t ms) {
	absolute_time_t t = make_timeout_time_ms(ms);
	do {
		usb_pump();
		msc_task();
	} while (!time_reached(t));
}

// Bring the service zone (top of ROM[]) to life: only legal while no ROM
// larger than BINLENGTH is being served.
static void svc_enter(void) {
	if (svc_active) return;
	// the flash erase/program routines run from the zone (see memmap_picoleco.ld)
	memcpy(__svc_code_start__, __svc_code_source__, __svc_code_end__ - __svc_code_start__);
	memset(__svc_start__, 0, __svc_end__ - __svc_start__);
	svc_active = true;
	mount_fatfs_disk();
	msc_set_media(true);
}

// The zone is about to be overwritten by a ROM.
static void svc_leave(void) {
	if (!svc_active) return;
	msc_set_media(false);
	detach_fatfs_disk();
	svc_active = false;
}

bool cart_svc_active(void) { return svc_active; }
int cart_get_state(void) { return cart_state; }

////////////////////////////////////////////////////////////////////////////////////
//                     core1 / console bus helpers
////////////////////////////////////////////////////////////////////////////////////

static void core1_stop(void) {
	multicore_reset_core1();
	SET_DATA_MODE_IN;
}

static void core1_start(void (*fn)(void)) {
	for (unsigned i=0; i<sizeof(core1_stack)/4; i++) core1_stack[i] = 0xA5A5A5A5;
	multicore_launch_core1_with_stack(fn, core1_stack, sizeof(core1_stack));
}

// The four chip enables idle high and at most one is ever low, so any of them
// high means there is a powered console around us. Unplugged (or console off)
// they all read low.
static inline bool ce_any_high(void) {
	return (gpio_get_all() & FLAG_MASK) != 0;
}

// Watch the bus for a read of cartridge offset addr ($8000+addr).
static bool __not_in_flash_func(bus_wait_read)(uint32_t addr, uint32_t timeout_us) {
	uint32_t t0 = timer_hw->timerawl;
	const uint32_t want = addr | (FLAG_MASK & ~FCE0_PIN_MASK);
	do {
		for (int i=0; i<64; i++)
			if ((gpio_get_all() & (BUS_PIN_MASK | FLAG_MASK)) == want) return true;
	} while ((timer_hw->timerawl - t0) < timeout_us);
	return false;
}

#ifdef PICOLECO_DIAG
// Diagnostic: record every change of the address / chip-enable lines.
static uint32_t __not_in_flash_func(bus_trace)(uint32_t *buf, uint32_t n, uint32_t timeout_us) {
	uint32_t ints = save_and_disable_interrupts();
	uint32_t t0 = timer_hw->timerawl, last = ~0u, i = 0, idle = 0;
	while (i < n) {
		uint32_t p = gpio_get_all() & (BUS_PIN_MASK | FLAG_MASK);
		if (p != last) { last = p; buf[i++] = p; idle = 0; }
		else if (++idle > 256) { idle = 0; if ((timer_hw->timerawl - t0) >= timeout_us) break; }
	}
	restore_interrupts(ints);
	return i;
}

// Diagnostic ("parktest"): park the console and trace the bus while it happens
// (first n1 samples, at ROM) and again half a second later (n2 samples).
// ROM[] is overwritten; follow with cart_goto_menu().
void cart_parktest(uint32_t n1, uint32_t n2, uint32_t *got1, uint32_t *got2) {
	uint32_t *buf = (uint32_t *)ROM;
	core1_stop();
	park_go = 0;
	core1_start(core1_park);
	*got1 = bus_trace(buf, n1, 200000);
	usb_sleep_ms(500);
	*got2 = bus_trace(buf + n1, n2, 200000);
}
#endif

#ifdef PICOLECO_DIAG
// Diagnostic ("flashtest"): checksum n bytes of flash through XIP with the
// flash clock divider set to div and the given RX sample delay. Lives in the
// service zone and runs with interrupts off, so nothing executes from flash
// while the interface is at the speed under test.
static uint32_t __attribute__((noinline, section(".svc_code.flashsum"))) flash_sum(uint32_t n, uint32_t div, uint32_t dly) {
	uint32_t ints = save_and_disable_interrupts();
	const volatile uint32_t *p = (const volatile uint32_t *)XIP_BASE;
	uint32_t sum = 0, old_dly = ssi_hw->rx_sample_dly;
	ssi_hw->ssienr = 0; ssi_hw->baudr = div; ssi_hw->rx_sample_dly = dly; ssi_hw->ssienr = 1;
	xip_ctrl_hw->flush = 1;
	while (!(xip_ctrl_hw->stat & XIP_STAT_FLUSH_READY_BITS));
	for (uint32_t i = 0; i < n / 4; i++) sum = ((sum << 1) | (sum >> 31)) ^ p[i];
	ssi_hw->ssienr = 0; ssi_hw->baudr = PICO_FLASH_SPI_CLKDIV; ssi_hw->rx_sample_dly = old_dly; ssi_hw->ssienr = 1;
	xip_ctrl_hw->flush = 1;
	while (!(xip_ctrl_hw->stat & XIP_STAT_FLUSH_READY_BITS));
	restore_interrupts(ints);
	return sum;
}

// returns the number of passes whose checksum differs from the reference
int cart_flashtest(uint32_t khz, uint32_t div, uint32_t dly, uint32_t passes, uint32_t *ref_out) {
	const uint32_t n = 4u << 20;
	if (!svc_active) return -1;
	uint32_t ref = flash_sum(n, PICO_FLASH_SPI_CLKDIV, 1);
	if (flash_sum(n, PICO_FLASH_SPI_CLKDIV, 1) != ref) return -2;
	*ref_out = ref;
	if (!set_sys_clock_khz(khz, false)) return -3;
	int bad = 0;
	for (uint32_t i = 0; i < passes; i++) {
		if (flash_sum(n, div, dly) != ref) bad++;
		usb_pump();
	}
	set_sys_clock_khz(270000, false);
	return bad;
}
#endif

// Take the console away from whatever it is running and hold it in the park stub.
static bool cart_park(void) {
	big_pending = false;
	core1_stop();
	park_go = 0;
	core1_start(core1_park);
	bool ok = bus_wait_read(PARK_LOOP, 300000);
	if (!ok) {
		// not executing from the cartridge (RAM/BIOS loop?): the old trick
		reset();
		ok = bus_wait_read(PARK_LOOP, 300000);
	}
	last_park = ok;
	return ok;
}

// Start serving ROM[] (per bankswitch) to a parked console and reboot it.
static bool cart_unpark(void) {
	uint32_t ints = save_and_disable_interrupts();
	park_go = 1;
	// the BIOS reads the header at $8000 some 15-20us from now
	bool ok = bus_wait_read(0, 5000);
	restore_interrupts(ints);
	if (!ok) {
		usb_sleep_ms(120);      // let core1 give up waiting and start serving
		reset();
		ok = bus_wait_read(0, 100000);
	}
	last_boot = ok;
	return ok;
}

////////////////////////////////////////////////////////////////////////////////////
//                     Menu
////////////////////////////////////////////////////////////////////////////////////

#define MENU_CMD_HELLO  6           // menu -> cart: "I have just been started" (see cart_boot_menu)

// The menu program (built from Source/CVBasic/menu.bas, see tools/mkmenu.py).
// It detects the VDP itself and, on a PICO9918, resets its registers.
static void menu_image(void) {
	bankswitch = 0;
	memset(ROM,0,BINLENGTH);
	memcpy(ROM,menu_rom,sizeof(menu_rom));
}

// Console just appeared (power on): the original start-up sequence.
// Start-up timing, for "info" (microseconds since the timer started, which is
// just before main): when cart_init ran, when core1 started serving the menu,
// when the menu program reported in, and how many extra resets it took.
static uint32_t boot_stat[4];
void cart_hw(int out[4]) { out[0] = vdp_kind; out[1] = vdp_ver; out[2] = page_len; out[3] = free_kb; }
void cart_boot_stats(uint32_t out[4]) { for (int i=0;i<4;i++) out[i]=boot_stat[i]; }

// A powered console holds at least three chip enables high at any instant.
// Sample for a little while so that noise on an unpowered slot cannot pass.
static bool __not_in_flash_func(console_powered)(uint32_t us) {
	uint32_t t0 = timer_hw->timerawl;
	do {
		if (!ce_any_high()) return false;
	} while ((timer_hw->timerawl - t0) < us);
	return true;
}

// Put the menu ROM in the buffer and have core1 answer the console.
static void menu_serve(void) {
	menu_image();
	core1_stop();
	core1_start(core1_main);
	if (!boot_stat[1]) boot_stat[1] = timer_hw->timerawl;
}

// The first thing the menu does is read $F000+MENU_CMD_HELLO, which core1
// leaves in ROM[0xf000] like any other menu command.
static bool wait_menu_hello(uint32_t timeout_us) {
	uint32_t t0 = timer_hw->timerawl;
	do {
		// (core1 writes this behind the compiler's back)
		if (*(volatile unsigned char *)&ROM[0xf000] == MENU_CMD_HELLO) {
			sgm_fitted = 0; vdp_kind = 0; vdp_ver = 0;     // the menu says so again
			cfg_stale = true;
			if (!boot_stat[2]) boot_stat[2] = timer_hw->timerawl;
			ROM[0xf000] = 0;
			return true;
		}
	} while ((timer_hw->timerawl - t0) < timeout_us);
	return false;
}

// Serve the menu to a console that has just appeared and get it running.
//
// A bus trace of a cold power-on shows why this takes a reset: the BIOS looks
// for a cartridge that wants to start at once ($55 $AA at $8000) within a
// moment of power-on, long before an RP2040 can be up; when we arrive (about
// 5ms in) it is already clearing VRAM for its own title screen. It reads $8000
// once more some 230ms later, but only for the $AA $55 of a normal game, and
// finding $55 it shows "turn game off before inserting cartridge".
// So: serve, restart the console straight away (as the original firmware does,
// but without first waiting most of a second), and the BIOS finds us. If the
// console was still in reset, the pulse is harmless and it finds us anyway.
// Called before USB is up, and again whenever a console appears later.
static void cart_boot_menu(void) {
	menu_serve();
	reset();
	if (!wait_menu_hello(500000)) {
		reset();
		boot_stat[3]++;
		wait_menu_hello(1000000);
	}
}

// Second half: fill in the first directory page (needs the service zone).
static void cart_start_menu(void) {
	svc_enter();
	fileda=0;
	curPath[0]=0;
	keep_restore();
	cart_state = CART_MENU;
	colecoMenu(1);
	if (curPath[0] && num_dir_entries == 0) {   // that folder is gone
		curPath[0]=0; fileda=0; keep_sel=0;
		colecoMenu(1);
	}
	menu_done();        // the menu waits for this before it reads the list
}

// Back to the menu from anywhere (USB). 0 = ok, 1 = ok but console not seen restarting
int cart_goto_menu(void) {
	if (cart_state == CART_NOCONSOLE || cart_state == CART_ERROR) return -1;
	cart_park();
	big_clock(false);
	if (svc_active) svc_leave();        // forget whatever the menu was looking at
	svc_enter();
	menu_image();
	fileda=0;
	lastpos=0;
	keep_restore();
	// first page of the root directory (not fatal if there is no filesystem yet)
	filea=0;
	if (read_directory(curPath)) {
		if (fileda>=num_dir_entries) fileda=0;
		filea=fileda+page_len;
		if (filea>num_dir_entries) filea=num_dir_entries;
		filelist((DIR_ENTRY *)&files[0],fileda,filea);
	}
	menu_done();
	cart_state = CART_MENU;
	return cart_unpark() ? 0 : 1;
}

// The PC changed something on the cart (USB drive write, "put", "rm"): once
// it has been quiet for a moment, list the directory again. The menu notices
// the new sequence number and redraws.
static bool fs_dirty;
static absolute_time_t fs_dirty_at;
void cart_fs_changed(void) {
	fs_dirty = true;
	fs_dirty_at = get_absolute_time();
}

static void menu_task(void) {
	ROM[INFO + 5] = usb_connected();    // the menu shows a USB plug while a PC is connected
	if (fs_dirty && absolute_time_diff_us(fs_dirty_at, get_absolute_time()) > 1500000) {
		fs_dirty = false;
		colecoMenu(1);      // same page if it still exists
		menu_done();
	}

	// (core1 writes this behind the compiler's back)
	cmd=*(volatile unsigned char *)&ROM[0xf000];
	if (!cmd) { scan_step(); return; }
	ROM[0xf000]=0;
	switch (cmd) {
	case MENU_CMD_HELLO:  // the menu was restarted (console reset button): same place
		sgm_fitted = 0; vdp_kind = 0; vdp_ver = 0;
		cfg_stale = true;
		colecoMenu(1);
		break;
	case 1:               // read file list
		fileda=0;
		keep_sel=0;
		colecoMenu(1);
		break;
	default:
		if (cmd >= 0x60 && cmd < 0x6C) {            // a keypad key that PICOLECO.CFG gives a ROM
			if (!(key_mask & (1 << (cmd - 0x60)))) { ROM[INFO + 3]++; return; }
			cart_launch(key_path[cmd - 0x60]);      // (the console comes back to the menu if that fails)
			return;
		}
		if (cmd >= 0x50 && cmd <= 0x52) { vdp_kind = cmd - 0x4F; ROM[INFO + 3]++; return; }   // which VDP
		if (cmd >= 0x80) { vdp_ver = cmd & 0x7F; ROM[INFO + 3]++; return; }                   // PICO9918 firmware
		if (cmd <= 0x20 || cmd > 0x20 + PAGE_MAX) return;
		page_len = cmd - 0x20;      // the menu's page size
		fileda -= fileda % page_len;
		colecoMenu(1);
		break;
	case 9:               // the menu found a Super Game Module
		sgm_fitted = 1;
		ROM[INFO + 3]++;
		return;
	case 7:               // details of the selection, for the panel
		keep_sel=ROM[0xf001]-1;
		render_detail(keep_sel+fileda);
		keep_save();
		ROM[INFO + 3]++;
		return;
	case 2:               // run / open the selection
		if (LoadGame()) return;     // the console is no longer in this menu
		break;
	case 3:               // next page
		keep_sel=0;
		colecoMenu(2);
		break;
	case 4:               // previous page
		keep_sel=0;
		colecoMenu(3);
		break;
	case 5:               // up a directory, back to the page we came from
		DirUp();
		fileda=lastpos;
		lastpos=0;
		colecoMenu(1);
		break;
	}
	menu_done();
}

////////////////////////////////////////////////////////////////////////////////////
//                     USB entry points (called from usb_cmd.c, main loop context)
////////////////////////////////////////////////////////////////////////////////////

static int mapper_for(const unsigned char *hdr, int size) {
	// same rules as filesize()
	int m=1;
	if (size>(32*1024)) {
		m=2;
		if (size<128*1024) m=4;
		if (size>128*1024) m=5;
		if ((hdr[0]==0x55) && (hdr[1]==0xAA)) m=3;
	}
	return m;
}

// "run": park the console and hand ROM[] to the caller to fill.
int cart_usb_begin(void) {
	if (cart_state == CART_NOCONSOLE || cart_state == CART_ERROR) return -1;
	cart_park();
	big_clock(false);
	svc_leave();
	bankswitch = 1;
	memset(ROM, 0xFF, ROM_SIZE);
	return 0;
}

// ROM[] now holds size bytes: start it. mapper 0 = work it out like the menu does.
// 0 = ok, 1 = started but the console was not seen restarting
int cart_usb_start(int size, int mapper) {
	if (mapper < 1 || mapper > 5) mapper = mapper_for(ROM, size);
	romsize = size;
	bksw = mapper;
	bankswitch = mapper;
	cart_state = CART_GAME;
	return cart_unpark() ? 0 : 1;
}

// "reset": restart whatever is running
int cart_restart(void) {
	if (cart_state == CART_GAME) {
		cart_park();
		if (bankswitch == 6) {          // from flash: wait for the cache to settle again
			big_hold();
			return 0;
		}
		usb_sleep_ms(50);
		return cart_unpark() ? 0 : 1;
	}
	return cart_goto_menu();
}

// Running a ROM from flash, the way mvancopp1's fork of PiCOLECO does
// (https://github.com/mvancopp1/PiCOLECO): a table of where each 512 bytes of
// the file are. Flash reads are only fast enough with the flash clock doubled
// (120 MHz: system clock 240 MHz / 2), and only if they do not go through the
// XIP cache, where a miss fetches 8 bytes and is late now and then: core1 reads
// through the uncached alias of the flash, 4 bytes fetched per read, ~200ns.
// The cache is left to the rest of the firmware, which runs from it without
// touching the flash once it is warm, so USB stays up. A cache miss on core0
// holds up core1's read (measured: 217ns alone, up to 433ns behind a miss, which
// is too late), so the console is only let go once the cache has settled: see
// big_wait(). After that, only something new from the PC (a command that has
// not been used since the ROM started) can make a read of the game late.
static bool big_fast, big_pending;
static uint32_t big_miss;
static absolute_time_t big_since, big_from;

static inline uint32_t xip_misses(void) { return xip_ctrl_hw->ctr_acc - xip_ctrl_hw->ctr_hit; }

// the console stays parked until big_wait() lets it go
static void big_hold(void) {
	big_miss = xip_misses();
	big_since = big_from = get_absolute_time();
	big_pending = true;
}

// (from cart_task) start the parked console once nothing has missed the cache
// for a while: long enough to have seen the PC's regular traffic, if there is a PC
static void big_wait(void) {
	absolute_time_t now = get_absolute_time();
	uint32_t m = xip_misses();
	if (m != big_miss) { big_miss = m; big_since = now; }
	if (absolute_time_diff_us(big_since, now) > (tud_mounted() ? 1500000 : 250000)
	 || absolute_time_diff_us(big_from, now) > 6000000) {
		big_pending = false;
		cart_unpark();
	}
}
static void __attribute__((noinline, section(".svc_code.bigclk"))) flash_clkdiv(uint32_t div) {
	uint32_t ints = save_and_disable_interrupts();
	ssi_hw->ssienr = 0; ssi_hw->baudr = div; ssi_hw->rx_sample_dly = 1; ssi_hw->ssienr = 1;
	xip_ctrl_hw->flush = 1;
	while (!(xip_ctrl_hw->stat & XIP_STAT_FLUSH_READY_BITS));
	restore_interrupts(ints);
}

// (core1 is parked whenever this is called: nothing is reading the flash for the
// console, and ROM[] holds nothing that is still wanted)
static void big_clock(bool on) {
	if (on == big_fast) return;
	// flash_clkdiv lives in the service zone; a ROM may have been loaded over it
	if (!svc_active) memcpy(__svc_code_start__, __svc_code_source__, __svc_code_end__ - __svc_code_start__);
	// core1 runs slowly while the clock changes: its answers would come so late that
	// they upset the console's next read, and no answer is as good as "not yet"
	park_quiet = 1;
	busy_wait_us_32(2);
	if (on) {
		set_sys_clock_khz(240000, false);
		flash_clkdiv(2);
	} else {
		flash_clkdiv(PICO_FLASH_SPI_CLKDIV);
		set_sys_clock_khz(270000, false);
	}
	park_quiet = 0;
	big_fast = on;
}

static int cart_big_start(int size) {
	romsize = size;
	big_mask = size / 0x4000 - 1;
	bksw = 6;
	bankswitch = 6;
	big_clock(true);
	cart_state = CART_GAME;
	big_hold();
	return 0;
}

// "launch": start a ROM that is stored on the cart.
// <0: error (console is left in the menu), 0 ok, 1 started but not seen restarting
int cart_launch(const char *name) {
	FATFS FatFs;
	FIL fil;
	UINT br = 0;
	unsigned char hdr[2] = {0,0};
	int rc = -2, size;

	if (cart_state == CART_NOCONSOLE || cart_state == CART_ERROR) return -1;
	cart_park();
	big_clock(false);
	// only read access is needed, and that works from the flash copy of the FS map
	svc_leave();
	if (f_mount(&FatFs, "", 1) != FR_OK) goto fail;
	rc = -3;
	if (f_open(&fil, name, FA_READ) != FR_OK) goto unmount;
	size = f_size(&fil);
	rc = -4;
	if (big_ok(size)) {
		// Too big for RAM: note where each 512 bytes of it are in flash, keep
		// only the fixed bank (the last 16k) in RAM.
		const uint8_t **tbl = (const uint8_t **)(ROM + BIG_TABLE);
		memset(ROM, 0xFF, BIG_TABLE + BIG_MAX / 512 * 4);    // (not the service zone: flash_clkdiv is there)
		rc = -5;
		for (int off = 0; off < size; off += 512) {
			unsigned char b;
			if (f_lseek(&fil, off) != FR_OK || f_read(&fil, &b, 1, &br) != FR_OK || br != 1) goto closefile;
			const uint8_t *at = flash_fs_sector_xip(fil.sect);
			if (!at) goto closefile;
			tbl[off >> 9] = at + (XIP_NOCACHE_NOALLOC_BASE - XIP_BASE);      // read past the XIP cache
		}
		if (f_lseek(&fil, size - 0x4000) != FR_OK || f_read(&fil, ROM, 0x4000, &br) != FR_OK || br != 0x4000) goto closefile;
		f_close(&fil);
		f_mount(0, "", 1);
		return cart_big_start(size);
	}
	if (size > ROM_SIZE || size < 2) goto closefile;
	memset(ROM, 0xFF, ROM_SIZE);
	rc = -5;
	if (f_read(&fil, ROM, size, &br) != FR_OK || (int)br != size) goto closefile;
	f_close(&fil);
	f_mount(0, "", 1);
	hdr[0] = ROM[0]; hdr[1] = ROM[1];
	return cart_usb_start(size, mapper_for(hdr, size));

closefile:
	f_close(&fil);
unmount:
	f_mount(0, "", 1);
fail:
	cart_goto_menu();
	return rc;
}

// Bench testing without a console: pull the chip enables up so that the cart
// believes it is in a powered ColecoVision (nothing answers on the bus).
void cart_fake_console(bool on) {
	for (int p=FCE0_PIN; p<=FCE3_PIN; p++) gpio_set_pulls(p, on, !on);
}

unsigned cart_core1_stack_free(void) {
	unsigned i=0;
	while (i<sizeof(core1_stack)/4 && core1_stack[i]==0xA5A5A5A5) i++;
	return i*4;
}

void cart_get_info(cart_info_t *info) {
	info->state = cart_state;
	info->console = ce_any_high();
	info->mapper = bankswitch;
	info->romsize = (cart_state == CART_GAME) ? romsize : 0;
	info->svc = svc_active;
	info->parked = last_park;
	info->booted = last_boot;
	info->error = cart_error;
}

////////////////////////////////////////////////////////////////////////////////////
//                     Colecovision Cart Main
////////////////////////////////////////////////////////////////////////////////////

static bool early_serving;      // cart_init already has the console in the menu

#ifdef PICOLECO_DIAG
// Diagnostic ("boottrace"): what the console's bus was doing when we came up.
// Pairs of (pins, microseconds): the first BOOT_TRACE_RAW address/chip-enable
// changes whatever they are, then only cartridge reads, for up to 400ms.
#define BOOT_TRACE_AT   0x21000     // in ROM[]: above what the menu uses, below the service zone
#define BOOT_TRACE_MAX  2400
#define BOOT_TRACE_RAW  400
static uint32_t boot_trace_n;
static void __not_in_flash_func(boot_trace)(void) {
	uint32_t *buf = (uint32_t *)&ROM[BOOT_TRACE_AT];
	uint32_t t0 = timer_hw->timerawl, last = ~0u, n = 0, idle = 0;
	while (n < BOOT_TRACE_MAX) {
		uint32_t p = gpio_get_all() & (BUS_PIN_MASK | FLAG_MASK);
		if (p != last) {
			last = p;
			uint32_t ce = p & FLAG_MASK;
			if (n < BOOT_TRACE_RAW || (ce != FLAG_MASK && ce != 0)) { buf[2*n] = p; buf[2*n+1] = timer_hw->timerawl; n++; }
		}
		if (++idle > 64) { idle = 0; if ((timer_hw->timerawl - t0) >= 400000) break; }
	}
	boot_trace_n = n;
}
uint32_t cart_boot_trace(const uint32_t **buf) { *buf = (const uint32_t *)&ROM[BOOT_TRACE_AT]; return boot_trace_n; }
#endif

void cart_init(void)
{
 	// overclocking isn't necessary for most functions - but XEGS carts weren't working without it
	// I guess we might as well have it on all the time.
	set_sys_clock_khz(270000, true);

	// NOTE: do not give core1 bus priority here. Its serving loop is fetched
	// from the same scratch RAM bank that holds core0's stack and data, and
	// with strict priority core0 (USB, menu commands) gets starved.

	gpio_init_mask(ALL_GPIO_MASK);
	boot_stat[0] = timer_hw->timerawl;

	// The usual case: the console powers us and is waiting in reset. Serve the
	// menu before anything else, so that its BIOS finds a cartridge when it
	// looks and starts the menu without having to be reset.
	if (console_powered(200)) {
#ifdef PICOLECO_DIAG
		menu_serve();
		boot_trace();
#endif
		cart_boot_menu();
		early_serving = true;
	}
	svc_enter();
}

// called continuously from the main loop
void cart_task(void)
{
	static absolute_time_t seen;       // last time a chip enable was high
	static absolute_time_t since;      // ...and since when they have been
	static bool counting;

	if (cart_state == CART_NOCONSOLE) {
		// console there? (cart_init may already be serving it)
		(void)since; (void)counting;
		if (early_serving || console_powered(300)) {
			if (!early_serving) cart_boot_menu();
			early_serving = false;
			seen = get_absolute_time();
			cart_start_menu();
		}
		return;
	}

	// console switched off while USB keeps us alive: get off its bus
	if (ce_any_high()) seen = get_absolute_time();
	else if (absolute_time_diff_us(seen, get_absolute_time()) > 100000) {
		core1_stop();
		cart_state = CART_NOCONSOLE;
		svc_leave();
		svc_enter();
		return;
	}

	if (big_pending) big_wait();
	if (cart_state == CART_MENU) menu_task();
}
