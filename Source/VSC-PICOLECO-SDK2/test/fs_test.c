// Host test for the flash filesystem changes (service zone / reading with the
// sector map taken from flash). Build + run: test/run_fs_test.sh
//
// Flash is simulated with NOR semantics (program can only clear bits, erase
// sets a whole 4k sector), mapped at the real XIP address so flash_fs.c runs
// unmodified.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <windows.h>
#else
#include <sys/mman.h>
#endif
#include "hardware/flash.h"
#include "ff.h"
#include "fatfs_disk.h"

#define FLASH_BYTES (16u * 1024 * 1024)
static uint8_t *flash;
static unsigned erases, programs;

void flash_range_erase(uint32_t offs, size_t count) {
    if (offs % FLASH_SECTOR_SIZE || count % FLASH_SECTOR_SIZE || offs + count > FLASH_BYTES) { printf("BAD ERASE %x %zu\n", offs, count); exit(1); }
    memset(flash + offs, 0xFF, count); erases++;
}
void flash_range_program(uint32_t offs, const uint8_t *data, size_t count) {
    if (offs % FLASH_PAGE_SIZE || count % FLASH_PAGE_SIZE || offs + count > FLASH_BYTES) { printf("BAD PROGRAM %x %zu\n", offs, count); exit(1); }
    for (size_t i = 0; i < count; i++) {
        if ((flash[offs + i] & data[i]) != data[i]) { printf("PROGRAM OVER UNERASED FLASH at %x\n", (unsigned)(offs + i)); exit(1); }
        flash[offs + i] &= data[i];
    }
    programs++;
}

// the service zone tables, so the test can trash them like a loaded ROM would
extern uint8_t used_bitmap[];
extern struct { uint8_t header[8]; uint16_t sectors[30716]; } fs_map;

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

static uint8_t pat(unsigned seed, unsigned i) { return (uint8_t)((i * 2654435761u + seed * 97u) >> 13); }

static uint8_t big[300 * 1024];

static void put(const char *name, unsigned seed, unsigned size) {
    FATFS fs; FIL f; UINT bw;
    for (unsigned i = 0; i < size; i++) big[i] = pat(seed, i);
    CHECK(f_mount(&fs, "", 1) == FR_OK);
    CHECK(f_open(&f, name, FA_WRITE | FA_CREATE_ALWAYS) == FR_OK);
    for (unsigned o = 0; o < size; o += 4096) {       // 4k at a time, like "put"
        unsigned n = size - o < 4096 ? size - o : 4096;
        CHECK(f_write(&f, big + o, n, &bw) == FR_OK && bw == n);
    }
    CHECK(f_close(&f) == FR_OK);
    f_mount(0, "", 1);
}

static int verify(const char *name, unsigned seed, unsigned size) {
    FATFS fs; FIL f; UINT br = 0; int ok = 1;
    memset(big, 0x5A, sizeof big);
    if (f_mount(&fs, "", 1) != FR_OK) return 0;
    if (f_open(&f, name, FA_READ) != FR_OK) { f_mount(0, "", 1); return 0; }
    if (f_size(&f) != size) ok = 0;
    if (f_read(&f, big, sizeof big, &br) != FR_OK || br != size) ok = 0;
    for (unsigned i = 0; ok && i < size; i++) if (big[i] != pat(seed, i)) ok = 0;
    f_close(&f); f_mount(0, "", 1);
    return ok;
}

int main(void) {
#ifdef _WIN32
    flash = VirtualAlloc((void *)(uintptr_t)XIP_BASE, FLASH_BYTES, MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE);
#else
    flash = mmap((void *)(uintptr_t)XIP_BASE, FLASH_BYTES, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0);
#endif
    if (flash != (void *)(uintptr_t)XIP_BASE) { printf("cannot map simulated flash\n"); return 2; }
    memset(flash, 0xFF, FLASH_BYTES);

    // blank cart: no filesystem
    CHECK(!mount_fatfs_disk());
    CHECK(!flash_fs_present());
    create_fatfs_disk();
    CHECK(fatfs_is_mounted() && flash_fs_attached() && flash_fs_present());

    put("GAME32.ROM", 1, 32768);
    put("MEGA128.ROM", 2, 131072);
    put("MEGA256.ROM", 3, 262144);
    put("a long file name for a game.rom", 4, 16384);
    fatfs_disk_sync();
    CHECK(!flash_fs_dirty());
    CHECK(verify("MEGA256.ROM", 3, 262144));

    // --- a game gets loaded: service zone is detached, then overwritten ---
    detach_fatfs_disk();
    CHECK(fatfs_is_mounted() && !flash_fs_attached());
    memset(&fs_map, 0xC7, sizeof fs_map);
    memset(used_bitmap, 0xC7, 3840);
    CHECK(verify("MEGA256.ROM", 3, 262144));
    CHECK(verify("GAME32.ROM", 1, 32768));
    CHECK(verify("a long file name for a game.rom", 4, 16384));
    {   // writes must be refused while detached, without touching flash
        FATFS fs; FIL f; UINT bw = 0; unsigned e = erases, p = programs;
        CHECK(f_mount(&fs, "", 1) == FR_OK);
        FRESULT r = f_open(&f, "NOPE.ROM", FA_WRITE | FA_CREATE_ALWAYS);
        if (r == FR_OK) { f_write(&f, big, 4096, &bw); r = f_close(&f); }
        CHECK(r != FR_OK);
        f_mount(0, "", 1);
        CHECK(e == erases && p == programs);
    }

    // --- back to the menu: zone zeroed and re-mounted ---
    memset(&fs_map, 0, sizeof fs_map);
    memset(used_bitmap, 0, 3840);
    CHECK(mount_fatfs_disk());
    CHECK(verify("MEGA128.ROM", 2, 131072));
    put("NEW.ROM", 5, 65536);
    put("MEGA256.ROM", 6, 262144);          // replace in place
    { FATFS fs; CHECK(f_mount(&fs, "", 1) == FR_OK); CHECK(f_unlink("GAME32.ROM") == FR_OK); f_mount(0, "", 1); }
    // unsynced changes must still be seen (RAM map), and survive a detach (which syncs)
    CHECK(verify("NEW.ROM", 5, 65536));
    detach_fatfs_disk();
    memset(&fs_map, 0xC7, sizeof fs_map);
    memset(used_bitmap, 0xC7, 3840);
    CHECK(verify("NEW.ROM", 5, 65536));
    CHECK(verify("MEGA256.ROM", 6, 262144));
    CHECK(verify("MEGA128.ROM", 2, 131072));
    CHECK(!verify("GAME32.ROM", 1, 32768));

    // --- a PC left the volume marked dirty (as Windows does): cleared on the next mount ---
    {
        FATFS fs; uint8_t s[512];
        memset(&fs_map, 0, sizeof fs_map);
        memset(used_bitmap, 0, 3840);
        CHECK(mount_fatfs_disk());
        CHECK(f_mount(&fs, "", 1) == FR_OK);
        CHECK(fs.fs_type == FS_FAT16);
        LBA_t vb = fs.volbase, fb = fs.fatbase;
        f_mount(0, "", 1);
        fatfs_disk_read(s, vb, 1); s[0x25] |= 0x01; fatfs_disk_write(s, vb, 1);
        fatfs_disk_read(s, fb, 1); s[3] &= 0x7F;    fatfs_disk_write(s, fb, 1);
        detach_fatfs_disk();
        memset(&fs_map, 0, sizeof fs_map);
        memset(used_bitmap, 0, 3840);
        CHECK(mount_fatfs_disk());
        fatfs_disk_read(s, vb, 1); CHECK(!(s[0x25] & 0x01));
        fatfs_disk_read(s, fb, 1); CHECK(s[3] & 0x80);
        CHECK(!flash_fs_dirty());
        // already clean: mounting again writes nothing
        unsigned e = erases, p = programs;
        detach_fatfs_disk();
        memset(&fs_map, 0, sizeof fs_map);
        memset(used_bitmap, 0, 3840);
        CHECK(mount_fatfs_disk());
        CHECK(e == erases && p == programs);
        CHECK(verify("NEW.ROM", 5, 65536));
        detach_fatfs_disk();
    }

    // --- churn: fill/rewrite enough to force sector reuse (erase-with-copy path) ---
    memset(&fs_map, 0, sizeof fs_map);
    memset(used_bitmap, 0, 3840);
    CHECK(mount_fatfs_disk());
    for (int round = 0; round < 3; round++) {
        char name[32];
        for (int i = 0; i < 52; i++) {
            sprintf(name, "FILL%02d.ROM", i);
            put(name, 100 + round * 64 + i, 262144 - i * 512);
        }
        fatfs_disk_sync();
        for (int i = 0; i < 52; i += 7) {
            sprintf(name, "FILL%02d.ROM", i);
            CHECK(verify(name, 100 + round * 64 + i, 262144 - i * 512));
        }
    }
    detach_fatfs_disk();
    memset(&fs_map, 0xC7, sizeof fs_map);
    CHECK(verify("FILL51.ROM", 100 + 2 * 64 + 51, 262144 - 51 * 512));
    CHECK(verify("NEW.ROM", 5, 65536));

    printf("%u erases, %u programs\n", erases, programs);
    printf(fails ? "FAILED (%d)\n" : "ALL PASSED\n", fails);
    return fails != 0;
}
