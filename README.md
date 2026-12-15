# MyCPU · RISC-V CPU and SoC in Chisel

An implementation of five CPU design tasks for the Computer Architecture course at National Cheng Kung University. The project starts with a single-cycle RV32I core and ends with a pipelined RV32IM system connected to memory and peripherals through AXI4-Lite.

The final T5 program regression passed **20/20** programs, including the four RV32I assembly quizzes. The performance experiments compare pipeline variants, quantify RAM wait states, and trace memory and device accesses at the AXI handshake level.

## Implementation

| Task | Directory | Main changes |
| --- | --- | --- |
| T1 | [`1-single-cycle/`](1-single-cycle/) | RV32I fetch, decode, execute, memory access, and writeback. Includes branch redirects, byte-lane writes, and a memory-mapped bus. |
| T2 | [`2-rv32im/`](2-rv32im/) | RV32M instruction decoding, multiplication, and multi-cycle division with 34- and 66-cycle configurations. |
| T3 | [`3-csr-trap/`](3-csr-trap/) | Machine-mode CSRs, exceptions, timer interrupts, `mret`, `wfi`, and hardware performance counters. |
| T4 | [`4-pipeline/`](4-pipeline/) | Five-stage pipeline with Stall, Forward, and EarlyBranch variants. Handles data hazards, redirects, precise traps, and delayed memory responses. |
| T5 | [`5-soc/`](5-soc/) | AXI4-Lite master, protocol checker, crossbar, device adapters, and VGA framebuffer and palette logic. |

Assembly exercises and bare-metal applications live in [`software/programs/`](software/programs/). The software runtime is in [`software/runtime/`](software/runtime/), and simulation support is in [`sim/`](sim/).

## Build and verify

The environment used for these runs was Ubuntu on WSL2, with a RISC-V bare-metal GCC toolchain, Java 17, sbt 1.13.1, GNU Make, and Verilator 5.054. GTKWave was used to inspect FST traces.

From the repository root, with the course dependencies installed:

```bash
make -C 5-soc verilator
make -C 5-soc test
make -C 5-soc test-programs
make -C 5-soc quiz
```

Run the multimedia checks with:

```bash
make -C 5-soc check-vga
UV_PYTHON=3.12 make -C 5-soc check-qr
```

The QR check uses `uv`. Selecting Python 3.12 resolved the decoder dependency on the WSL setup used here.

| Verification | Result |
| --- | --- |
| T5 Chisel hardware tests | 106/106 across 13 suites |
| T5 Forward ACT4 tests | 101/101 |
| ISA tests on Stall, Forward, and EarlyBranch | 61/61 for each variant |
| Final T5 program regression | 20/20, including all four quiz programs |
| Assembly quiz checks | 21 RV32I routines checked |
| VGA and QR checks | Reference frames matched, and the injected faults were detected |

The T5 Forward quiz performance score was **77.8/100**. Earlier `rv32emu` and retire-log co-simulation runs each passed 17/17 programs before the final quiz revisions.

## Performance highlights

These results use simulated clock cycles. CPI is calculated from the hardware performance counter intervals. The Q3 store costs use the cycle count around each store loop.

| Experiment | Configuration | Result |
| --- | --- | --- |
| Q1 · T4 versus T5 | DureMark, EarlyBranch, `rv32im_zicsr` | 1,226,249 → 1,687,001 cycles, with 921,147 retired instructions in each run. |
| Q2 · RAM wait states | QR table L, EarlyBranch, `RAM_WAIT=0` versus `3` | CPI increased from 1.774 to 4.757. The [pre-run prediction](notes/t5-q2.md) was 5.232. |
| Q3 · RAM versus VGA | EarlyBranch, `RAM_WAIT=0`, 1,024 stores per destination | RAM took 7.004 cycles/store and the VGA palette took 8.004. The measured AW/W-to-B latency was one cycle for RAM and two for VGA. |

In Q2, the largest increase was in instruction-side wait cycles. The sampled instruction fetch and data load each took four cycles from AR to R. In Q3, the additional cycle comes from `MemPortSlave` buffering the AXI address and data before issuing the VGA write.

## Coursework and AI assistance

The task framework, test harnesses, and course documentation are from the [course repository](https://github.com/sysprog21/ca2026-mycpu). I implemented the exercises in this fork, ran the tests and benchmarks locally, and inspected the GTKWave traces. AI assistance included explaining the design contracts, drafting code and test scripts, diagnosing failures, and organizing the measured results.

For detailed explanations of the CPU and SoC design, source code, verification methods, and performance measurements, see the [Lab 3 report on HackMD](https://hackmd.io/@Leo1209/HJ0j6OYCze).