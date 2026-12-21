#!/bin/sh
# Host test of the flash filesystem layer (needs a native gcc, e.g. MSYS2 ucrt64).
cd "$(dirname "$0")/.." || exit 1
${CC:-gcc} -O1 -w -DSVC_TEST -Itest/mock -I. -Ifatfs -o test/fs_test.exe \
    test/fs_test.c flash_fs.c fatfs_disk.c fatfs/ff.c fatfs/ffunicode.c fatfs/diskio.c || exit 1
test/fs_test.exe
