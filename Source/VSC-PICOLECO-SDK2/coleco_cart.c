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

#include "rom.h"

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
SVC_BSS unsigned char nomefiles[32*25];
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
static uint32_t __not_in_flash("cart") lookup_bank[16]= {
	0x0,0x4000,0x8000,0xc000,0x10000,0x14000,0x18000,0x1c000,
	0x20000,0x24000,0x28000,0x2c000,0x30000,0x34000,0x38000,0x3c000};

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
	 	  if ((addr >= 0x7000)) {		
			if (addr>=0x7100) {
				SET_DATA_MODE_OUT;
    			gpio_put_masked(DATA_PIN_MASK,ROM[addr]<<16);
    			SET_DATA_MODE_IN;
				ROM[0xf001]=addr-0x7100;
		    } else {	
		    SET_DATA_MODE_OUT;
    		gpio_put_masked(DATA_PIN_MASK,ROM[addr]<<16);
    		SET_DATA_MODE_IN;
			ROM[0xf000]=addr-0x7000;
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
 spins on a JP to itself at PARK_LOOP. ROM[] is not used at all meanwhile, so
 it can be reloaded at leisure.

 To start the new ROM core0 sets park_go. The CV is fetching the JP from us, so
 we answer every cartridge read with $C7 for a few microseconds: the next
 opcode fetch (at most 10 T-states = 2.8us away) is a RST 0. The BIOS then needs
 at least LD SP,nn + JP nn + the start of LD HL,($8000) = ~10us before it
 reads the cartridge header, by which time (6us) we are serving the ROM.
 No bus contention is involved in either direction.
*/
#define PARK_LOOP 0x40
static uint8_t __not_in_flash("cart") park_img[PARK_LOOP + 3] = {
	0x55, 0xAA,                 // $8000 header: start right away, no logo screen
	0,0,0,0,0,0,0,0,
	0x24, 0x80,                 // $800A start address = $8024
	0xC7,0xC7,0xC7,0xC7,0xC7,0xC7,0xC7,0xC7,0xC7,0xC7,0xC7,0xC7,     // $800C RST vectors
	0xC7,0xC7,0xC7,0xC7,0xC7,0xC7,0xC7,0xC7,0xC7,
	0xC7,0xC7,0xC7,             // $8021 NMI vector
	0xF3,                       // $8024 DI
	0xDB, 0xBF,                 //       IN A,($BF)     VDP status: clear int, reset the control latch
	0x3E, 0x80, 0xD3, 0xBF,     //       LD A,$80 / OUT ($BF),A
	0x3E, 0x81, 0xD3, 0xBF,     //       LD A,$81 / OUT ($BF),A   R1 = 16k, blank, no interrupt
	0x3E, 0x9F, 0xD3, 0xFF,     //       sound: all four channels off
	0x3E, 0xBF, 0xD3, 0xFF,
	0x3E, 0xDF, 0xD3, 0xFF,
	0x3E, 0xFF, 0xD3, 0xFF,
	0x00,                       // $803F NOP
	0xC3, PARK_LOOP, 0x80,      // $8040 JP $8040
};

static void __not_in_flash_func(core1_park)(void) {
    uint32_t pins, addr, d, t0, now;
    int started=0;

	multicore_lockout_victim_init();	// error() still needs to be able to stop us
    gpio_set_dir_in_masked(ALWAYS_IN_MASK);
    SET_DATA_MODE_IN;

    while (!park_go) {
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
    // go: RST 0 on every cartridge read for 5-6us from the first one, then the ROM
    t0 = timer_hw->timerawl;
    while (1) {
		pins=gpio_get_all();
		if (((pins & FLAG_MASK)>>FCE0_PIN)!=0b1111) {
			SET_DATA_MODE_OUT;
			gpio_put_masked(DATA_PIN_MASK,0xC7<<16);
			SET_DATA_MODE_IN;
			if (!started) { started=1; t0 = timer_hw->timerawl; }
		}
		now = timer_hw->timerawl;
		if (started) { if ((now - t0) >= 6) break; }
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
	char long_filename[32];
	char full_path[210];
} DIR_ENTRY;	// 256 bytes = 256 entries in 64k

int num_dir_entries = 0; // how many entries in the current directory

int entry_compare(const void* p1, const void* p2)
{
	DIR_ENTRY* e1 = (DIR_ENTRY*)p1;
	DIR_ENTRY* e2 = (DIR_ENTRY*)p2;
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
	if (strcasecmp(ext, "BIN") == 0 || strcasecmp(ext, "ROM") == 0  || strcasecmp(ext, "CV") )
		return 1;
	return 0;
}

SVC_BSS FILINFO fno;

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
				strncpy(dst->long_filename, fno.fname, 31);
				dst->long_filename[31] = 0;
				// 8.3 name
				if (fno.altname[0])
		            strcpy(dst->filename, fno.altname);
				else {	// no altname when lfn is 8.3
					strncpy(dst->filename, fno.fname, 12);
					dst->filename[12] = 0;
				}
				dst->full_path[0] = 0; // path only for search results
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
	ROM[6002+45]='r';
    usb_sleep_ms(600);	  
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

void filelist(DIR_ENTRY* en,int da, int a)
{
  // "[" + 31 characters + "]" + NUL
  char longfilename[36];
  char tmp[36];


  for(int i=0;i<32*20;i++) ROM[6002+i]=0;
    for(int n = 0;n<(a-da);n++) {
		memset(longfilename,0,sizeof(longfilename));
	
	 	if (en[n+da].isDir) {
			strcpy(longfilename,"[");
			ROM[7100+n]=1;
			strcat(longfilename, en[n+da].long_filename);
			strcat(longfilename, "]");		
	 	} else {
			ROM[7100+n]=0;
			strcpy(longfilename, en[n+da].long_filename);
 		/// rimuovo il .bin
      		memset(tmp,0,sizeof(tmp));
      		int j=31;
      		int dot=0;
      		while ((longfilename[j]!='.')&&(j>0)) {
      			dot=j;
      			j--;
      		}
      		for (int i=0;i<j;i++) tmp[i]=longfilename[i];
      		tmp[j]=0;      
      		memcpy(longfilename,tmp,sizeof(tmp));
	 	}

	 	for(int i=0;i<31;i++) {
      		ROM[6002+i+(n*32)]=longfilename[i];
	  		if ((ROM[6002+i+(n*32)])<=31) ROM[6002+i+(n*32)]=32;
     	}
		memcpy(&nomefiles[32*n], longfilename, 31);
		nomefiles[32*n+31]=0;
	}
	//ROM[7130]=da;ROM[7131]=a;ROM[7132]=num_dir_entries;
  }

////////////////////////////////////////////////////////////////////////////////////
//                     ColecoMenu
////////////////////////////////////////////////////////////////////////////////////
void colecoMenu(int tipo) { // 1=start,2=next page, 3=prev page, 4=dir up
  int numfile=0;
  int maxfile=0;
  int ret=0;
  int rootpos[255];

 switch (tipo) {
    case 1:
    /////////////////// TIPO 1 /////////////////// 
      ret = read_directory(curPath);
		  if (!(ret)) error(1);
		  maxfile=20;
		  if (maxfile>num_dir_entries) maxfile=num_dir_entries;
		  filea=fileda+maxfile;
		  filelist((DIR_ENTRY *)&files[0],fileda,filea);
		  //sleep_ms(1400);

      break;
    case 2: 	
/////////////////// TIPO 2 /////////////////// 
	 if (filea<num_dir_entries) {
        maxfile=20;
		    if ((filea+maxfile)>num_dir_entries) maxfile=num_dir_entries-filea;
   	    fileda=filea;
		    filea=fileda+maxfile;
    		filelist((DIR_ENTRY *)&files[0],fileda,filea); 
      }
      break;
    case 3:    
	 /////////////////// TIPO 3 /////////////////// 
   	  if (fileda>=20) {
  	    fileda=fileda-20;
		    filea=fileda+20;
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

int LoadGame(){ 
  int numfile=0;
  int numErr=0;
  int romLen=0;
  char longfilename[32];
  
  char firstbyte=0x0;

    numfile=ROM[0xf001]+fileda-1;    
	
	DIR_ENTRY *entry = (DIR_ENTRY *)&files[0];
    
	strcpy(longfilename,entry[numfile].long_filename);
    if (entry[numfile].isDir)
	{	// directory
	    lastpos=fileda;
     	strcat(curPath, "/");
		strcat(curPath, entry[numfile].filename);
		ROM[0xf000]=1; // re-read dir, path is changed
		colecoMenu(1);
	} else {
	    memset(path,0,sizeof(path));
		strcat(path,curPath);
		strcat(path, "/");
		// open by the 8.3 name: the long name kept in the list is cut at 31
		// characters, so a longer one would not be found
		strcat(path,entry[numfile].filename);
		// the "Loading" screen shows the long name
		{
			unsigned k = strlen(curPath) + 1;
			for (unsigned i=0;i<sizeof(path);i++) ROM[6002+i]=path[i];
			for (unsigned i=0;i<31 && k+i<sizeof(path)-1;i++) {
				ROM[6002+k+i]=longfilename[i];
				if (!longfilename[i]) break;
			}
		}
		romsize=filesize(path);
		char str[8];
		memset(str,32,8);
        utoa_dec(str, romsize);
		for (int i=0;i<8;i++) {
			ROM[6002+32+i]=str[i];
		}
		if (bksw==2) {
			ROM[6002+42]='B';
			ROM[6002+43]='S';
		} else if (bksw==3) {
			ROM[6002+42]='B';
			ROM[6002+43]='3';
		} else if (bksw==4) {
			ROM[6002+42]='B';
			ROM[6002+43]='4';
		} else {
			ROM[6002+42]='N';
			ROM[6002+43]='B';
		}
	

		if (romsize > ROM_SIZE) {
			// does not fit: say so on the "Loading ROM" screen and go back to the menu
			memcpy(&ROM[6002+64], "TOO BIG (256K MAX)", 18);
			usb_sleep_ms(2500);
			cart_goto_menu();
			return 1;
		}
		// let the "Loading" screen be seen, then start the game the same way a
		// USB "launch" does: park the console, load, reboot it into the ROM.
		// (The original switched the mapper under the running menu and then
		// forced a reset by driving the bus, which leaves the console stuck if
		// it ends up looping inside the freshly loaded ROM.)
		usb_sleep_ms(700);
		cart_launch(path);
		return 1;
	
	/* 
		ROM[6002+45]='L';
	    sleep_ms(600);
		if ((bksw==2)&&(ROM[0x1c000]!=0x55)) error(5);
	
		memset(str,32,8);
		sprintf(str, "%d", br);
		for (int i=0;i<8;i++) {
			ROM[6002+46+i]=str[i];
		}
    */
		
	    //memcpy(ROM,flashROM,romsize);
        //write_file("/last.bin");
		
		//sleep_ms(50); // time to let core1 realize...
	
		//reset(); 
	
		//sleep_ms(300);
 		//reset();
		//sleep_ms(300);
 		//reset(); // just to be sure
		
  }
  return 0;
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

// Take the console away from whatever it is running and hold it in the park stub.
static bool cart_park(void) {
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

/*
 VDP clean-up before the menu
 ----------------------------
 The cartridge cannot reach the VDP, but the menu program can. This Z80 routine
 is patched into unused space in the menu ROM and made its entry point, so it
 runs every time the menu starts (power on, reset button, USB "menu"). It
 unlocks F18A mode, reads status register 1, and if that identifies a PICO9918
 (ID bits $E8) writes $80 to register 50, which puts every VDP register back to
 its boot value and locks the VDP again. A game that left the PICO9918 in an
 enhanced mode therefore cannot spoil the menu or the next game.
 On a real TMS9918 the same writes land on R1/R7 (register numbers wrap at 8),
 the ID test fails (the first status read clears the flags that could fake it)
 and the menu sets R0-R7 itself straight afterwards.
*/
#define MENU_START      0x8594      // entry point of the 1.0c menu ROM
#define VDP_STUB_OFFSET 0x3F00      // inside the menu ROM's $22 filler, 0x1f95-0x4035
static const uint8_t vdp_stub[] = {
	0xF3,                                               // DI
	0xDB, 0xBF,                                         // IN A,($BF)    reset the control latch
	0x3E, 0x82, 0xD3, 0xBF, 0x3E, 0x81, 0xD3, 0xBF,     // R1  = $82     blank, VDP interrupt off
	0x3E, 0x1C, 0xD3, 0xBF, 0x3E, 0xB9, 0xD3, 0xBF,     // R57 = $1C     unlock
	0x3E, 0x1C, 0xD3, 0xBF, 0x3E, 0xB9, 0xD3, 0xBF,     // R57 = $1C     ...twice
	0x3E, 0x01, 0xD3, 0xBF, 0x3E, 0x8F, 0xD3, 0xBF,     // R15 = 1       select status register 1 (ID)
	0xDB, 0xBF,                                         // IN A,($BF)    discard (clears a real 9918's flags)
	0xDB, 0xBF,                                         // IN A,($BF)
	0xE6, 0xE8, 0xFE, 0xE8,                             // AND $E8 / CP $E8
	0x20, 0x08,                                         // JR NZ,+8      not a PICO9918
	0x3E, 0x80, 0xD3, 0xBF, 0x3E, 0xB2, 0xD3, 0xBF,     // R50 = $80     reset all registers (and lock)
	0x3E, 0x00, 0xD3, 0xBF, 0x3E, 0x8F, 0xD3, 0xBF,     // R15 = 0       status register 0 again (R7 on a 9918)
	0xDB, 0xBF,                                         // IN A,($BF)
	0x01, 0x00, 0x20,                                   // LD BC,$2000   ~55ms for the reset to settle
	0x0B, 0x78, 0xB1, 0x20, 0xFB,                       // DEC BC / LD A,B / OR C / JR NZ,-5
	0xC3, MENU_START & 0xFF, MENU_START >> 8,           // JP menu
};

static void menu_image(void) {
	bankswitch = 0;
	memset(ROM,0,BINLENGTH);
	memcpy(ROM,_acsplash,sizeof(_acsplash));
	// only patch the menu ROM this was written for
	if (ROM[10] == (MENU_START & 0xFF) && ROM[11] == (MENU_START >> 8) &&
	    ROM[VDP_STUB_OFFSET] == 0x22 && ROM[VDP_STUB_OFFSET + sizeof(vdp_stub) - 1] == 0x22) {
		memcpy(&ROM[VDP_STUB_OFFSET], vdp_stub, sizeof(vdp_stub));
		ROM[10] = VDP_STUB_OFFSET & 0xFF;
		ROM[11] = 0x80 | (VDP_STUB_OFFSET >> 8);
	}
}

// Console just appeared (power on): the original start-up sequence.
static void cart_start_menu(void) {
	svc_enter();
	menu_image();

	usb_sleep_ms(400);

	core1_stop();
	core1_start(core1_main);
	usb_sleep_ms(200);
	reset();
	usb_sleep_ms(200);

	ROM[5999]=123;
	fileda=0;
	cart_state = CART_MENU;
	colecoMenu(1); // POI VIA

	// Initial conditions
	curPath[0]=0;
}

// Back to the menu from anywhere (USB). 0 = ok, 1 = ok but console not seen restarting
int cart_goto_menu(void) {
	if (cart_state == CART_NOCONSOLE || cart_state == CART_ERROR) return -1;
	cart_park();
	if (svc_active) svc_leave();        // forget whatever the menu was looking at
	svc_enter();
	menu_image();
	ROM[5999]=123;
	fileda=0;
	lastpos=0;
	// first page of the root directory (not fatal if there is no filesystem yet)
	if (read_directory(curPath)) {
		int maxfile=20;
		if (maxfile>num_dir_entries) maxfile=num_dir_entries;
		filea=fileda+maxfile;
		filelist((DIR_ENTRY *)&files[0],fileda,filea);
	}
	cart_state = CART_MENU;
	return cart_unpark() ? 0 : 1;
}

static void menu_task(void) {
	cmd_executing=false;
	cmd=ROM[0xf000];

	if ((cmd>0)&&!(cmd_executing)) {
	  switch (cmd) {
	  case 1:  // read file list
		cmd_executing=true;
		ROM[0xf000]=0;
		ROM[5999]=0;
		fileda=0;
		colecoMenu(1);
		ROM[5999]=1;
		break;
	  case 2:  // run file list
		cmd_executing=true;
		ROM[0xf000]=0;
		ROM[5999]=0;
		if (!LoadGame())
			ROM[5999]=1;
		break;
	  case 3:  // next page
		usb_sleep_ms(200);
		cmd_executing=true;
		ROM[0xf000]=0;
		ROM[5999]=0;
		colecoMenu(2);
		ROM[5999]=1;
		break;
	  case 4:  // prev page
		cmd_executing=true;
		ROM[0xf000]=0;
		ROM[5999]=0;
		colecoMenu(3);
		ROM[5999]=1;
		break;
	  case 5:  // up dir
		cmd_executing=true;
		ROM[0xf000]=0;
		ROM[5999]=0;
		DirUp();
		fileda=lastpos;
		colecoMenu(1);
		ROM[5999]=1;
		break;
	  }
	}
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
		usb_sleep_ms(50);
		return cart_unpark() ? 0 : 1;
	}
	return cart_goto_menu();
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
	// only read access is needed, and that works from the flash copy of the FS map
	svc_leave();
	if (f_mount(&FatFs, "", 1) != FR_OK) goto fail;
	rc = -3;
	if (f_open(&fil, name, FA_READ) != FR_OK) goto unmount;
	size = f_size(&fil);
	rc = -4;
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

void cart_init(void)
{
 	// overclocking isn't necessary for most functions - but XEGS carts weren't working without it
	// I guess we might as well have it on all the time.
	set_sys_clock_khz(270000, true);

	// NOTE: do not give core1 bus priority here. Its serving loop is fetched
	// from the same scratch RAM bank that holds core0's stack and data, and
	// with strict priority core0 (USB, menu commands) gets starved.

	gpio_init_mask(ALL_GPIO_MASK);
	svc_enter();
}

// called continuously from the main loop
void cart_task(void)
{
	static absolute_time_t seen;       // last time a chip enable was high
	static absolute_time_t since;      // ...and since when they have been
	static bool counting;

	if (cart_state == CART_NOCONSOLE) {
		// console there? (a chip enable high every time we look, for 5ms)
		if (!ce_any_high()) counting = false;
		else if (!counting) { counting = true; since = get_absolute_time(); }
		else if (absolute_time_diff_us(since, get_absolute_time()) > 5000) {
			counting = false;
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

	if (cart_state == CART_MENU) menu_task();
}
