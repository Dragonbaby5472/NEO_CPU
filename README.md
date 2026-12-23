# NEO CPU

NEO CPU 是一款以 SystemVerilog 設計的高效能 64-bit RISC-V 處理器核心，採用 8-wide Superscalar Out-of-Order 微架構，支援雙執行緒同步多執行緒技術（SMT2）、浮點運算與 RISC-V Vector Extension。

## Architecture Overview

| Specification | Configuration |
|---|---|
| Architecture | 64-bit RISC-V |
| Microarchitecture | 8-wide Superscalar Out-of-Order |
| Hardware Threads | 2-way SMT |
| Decode / Rename / Dispatch / Retire | 8 / 8 / 8 / 8 |
| Reorder Buffer | 512 entries |
| Integer Physical Registers | 512 × 64-bit |
| Integer Execution | 4 Clusters, 8 ALUs |
| Branch Predictor | TAGE + SC, ITTAGE, Loop Predictor, RAS |
| Floating Point | FP16 / FP32 / FP64 |
| Vector Extension | VLEN = 256 bits, ELEN = 64 bits |
| L1 Instruction Cache | 64 KiB, 16-way |
| L1 Data Cache | 64 KiB, 16-way |
| L2 Cache | 2 MiB, 8-way |
| Memory Interface | 2 × 512-bit ACE |
| Peripheral Interface | 64-bit AXI4 |

![NEO CPU block diagram](docs/block_diagram.svg)

## Instruction Set Support

**RV64GCBVH**（浮點與向量需設定 `FP=1`）

| Category | Extensions |
|---|---|
| Base | RV64I, Zicsr, Zifencei, Zicntr, Zihpm |
| Multiply / Atomic | M, A |
| Compressed | C, Zcb |
| Bit Manipulation / Conditional | B (Zba, Zbb, Zbs), Zicond |
| Floating Point | F, D, Zfh, Zfa |
| Vector | V 1.0, Zvfh, Zvbb, Zvkt |
| Cache Management | Zicbom, Zicboz |
| Virtual Memory | Sv39, Sv48, Svnapot, Svpbmt, Svinval, Svade, Svadu |
| Hypervisor | H (Sv39x4, Sv48x4) |
| Privileged | M / S / U, Sstc, Sscofpmf, Smepmp |


## Key Features

- 8-wide 超純量亂序執行架構
- SMT2 雙硬體執行緒
- 多層次分支預測與推測執行
- 分散式整數執行叢集
- 記憶體相依性預測與硬體預取
- 支援浮點與 256-bit 向量運算
- 整合 MMU、TLB 與多層快取
- 支援 M / S / U 特權模式

## Performance

| Benchmark | Performance |
|---|---:|
| CoreMark/MHz | **9.349** |

CoreMark 成績來自開發版本的整核 RTL 模擬，迭代次數為16次

## RTL Structure

- **Top Module:** `neo_cpu_tile`
- **Language:** SystemVerilog
- **File List:** `NEO_CPU_rtl/filelist.f`
- **RTL Source:** `NEO_CPU_rtl/rtl/`

設定 `FP=1` 可啟用浮點及向量運算單元。

## Project Status

目前已完成主要 CPU 微架構與整核 RTL 模擬，
但是整個合成後拉完了，
持續進行效能最佳化、功能驗證及硬體實作。

## Author

Designed by Tsai Yu-Chen
