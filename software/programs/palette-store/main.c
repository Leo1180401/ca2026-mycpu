// SPDX-License-Identifier: MIT

#include <mmio.h>
#include <stdint.h>
#include <stdio.h>

static volatile uint32_t ram_word;

__attribute__((noinline, noclone)) static void store_loop(uintptr_t address,
                                                          uint32_t value)
{
    __asm__ volatile(
        "    li t0, 32\n"
        "1:\n"
        "    sw %1, 0(%0)\n"
        "    addi t0, t0, -1\n"
        "    nop\n"
        "    nop\n"
        "    bnez t0, 1b\n"
        :
        : "r"(address), "r"(value)
        : "t0", "memory");
}

int main(void)
{
    const uint32_t palette_entry = VGA_BASE + VGA_PALETTE + 4u;
    const uint32_t color = 0x00123456u;

    store_loop((uintptr_t) &ram_word, color);
    store_loop(palette_entry, color);

    int pass = ram_word == color && mmio_read32(palette_entry) == color;
    printf("palette-store: %s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}