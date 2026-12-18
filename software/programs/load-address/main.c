// SPDX-License-Identifier: MIT

#include <stdint.h>
#include <stdio.h>

static const uint32_t value = 42;
static const uint32_t *const table[] = {&value, &value, &value};

int main(void)
{
    uint32_t result;

    __asm__ volatile(
        "    mv t2, %1\n"
        "    li t0, 8\n"
        "1:\n"
        "    lw a1, 8(t2)\n"
        "    lw s0, 0(a1)\n"
        "    addi t0, t0, -1\n"
        "    nop\n"
        "    nop\n"
        "    bnez t0, 1b\n"
        "    mv %0, s0\n"
        : "=r"(result)
        : "r"(table)
        : "t0", "t2", "a1", "s0", "memory");

    printf("load-address: %u\n", (unsigned) result);
    return result == 42 ? 0 : 1;
}
