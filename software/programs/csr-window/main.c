// SPDX-License-Identifier: MIT

#include <stdint.h>
#include <stdio.h>

int main(void)
{
    uint32_t sum;

    __asm__ volatile(
        "    csrw mhpmevent3, zero\n"
        "    csrw mhpmcounter3, zero\n"
        "    li t0, 16\n"
        "    li %0, 0\n"
        "1:\n"
        "    csrr t1, mhpmcounter3\n"
        "    add %0, %0, t1\n"
        "    addi t0, t0, -1\n"
        "    nop\n"
        "    nop\n"
        "    bnez t0, 1b\n"
        : "=&r"(sum)
        :
        : "t0", "t1");

    printf("csr-window: %u\n", (unsigned) sum);
    return sum == 0 ? 0 : 1;
}
