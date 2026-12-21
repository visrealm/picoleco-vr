// host stand-in for the pico-sdk: 16MB of simulated NOR flash mapped at XIP_BASE
#include <stdint.h>
#include <stddef.h>
#define XIP_BASE 0x10000000u
#define FLASH_SECTOR_SIZE 4096u
#define FLASH_PAGE_SIZE 256u
void flash_range_erase(uint32_t offs, size_t count);
void flash_range_program(uint32_t offs, const uint8_t *data, size_t count);
