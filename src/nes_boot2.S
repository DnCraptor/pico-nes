/* A second copy of this firmware's BOOT2 (RP2040), without its checksum: the
   first one, at the start of the flash, is replaced by a loader that starts NES
   (nes_own_first_sector() in main.cpp).  252 bytes, padded as by pad_checksum of
   the SDK. */
.section .rodata.nes_boot2, "a", %progbits
.p2align 2
.global nes_boot2
.type nes_boot2, %object
nes_boot2:
    .incbin NES_BOOT2_BIN
    .org nes_boot2 + 252, 0
.size nes_boot2, . - nes_boot2
