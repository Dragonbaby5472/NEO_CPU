# NEO CPU

NEO CPU 是一款以 SystemVerilog 設計的高效能 64-bit RISC-V 處理器核心，採用超純量亂序執行架構，支援 SMT2、浮點與向量運算。

## Architecture Overview

| Specification | Configuration |
|---|---|
| Architecture | 64-bit RISC-V |
| Microarchitecture | 8-wide Superscalar Out-of-Order |
| Hardware Threads | 2-way SMT |
| Floating Point | FP16 / FP32 / FP64 |
| Vector | RISC-V Vector Extension |
| Virtual Memory | MMU / TLB |
| Coherent Memory Interface | AMBA ACE |
| Peripheral Interface | AMBA AXI4 |

```mermaid
flowchart LR
    IF[Instruction Frontend] --> EX[Out-of-Order Execution]
    EX --> RT[Retirement]
    EX <--> MEM[Memory Subsystem]
    MEM <--> BUS[System Interconnect]
```

*Conceptual overview; not a block-level description of the implementation.*

## Performance

| Benchmark | Result |
|---|---:|
| CoreMark/MHz | **9.349** |

CoreMark 成績來自完整開發版本的整核 RTL 模擬，迭代次數為 16 次。

## RTL Source Examples

本 repository 提供由 NEO CPU 設計整理出的部分通用 SystemVerilog 模組，供研究成果與 RTL coding style 展示。

| Source | Description |
|---|---|
| `neo_rv_mux2.sv` | Valid/ready two-input merge |
| `neo_rv_fifo.sv` | Parameterized flow-control FIFO |
| `neo_rr_select.sv` | Circular priority selector |
| `neo_sram.sv` | Behavioral memory models |
| `neo_rf_1r1w.sv` | Parameterized register-file RAM |
| `neo_amo_math_pkg.sv` | RISC-V atomic arithmetic helper |
| `neo_rv_channel_checker.sv` | SystemVerilog Assertions for flow control |

公開版本為獨立 RTL 範例，並非完整 CPU source release；不包含完整核心整合及供整核合成或模擬的建置環境。上述效能與 Linux Demo 均來自完整開發版本。

## Linux Demo

為了驗證 NEO CPU 支援 Linux，我在 RTL 模擬中建置 behavioral SoC，並以 Spike 進行逐指令比對。完整 Linux 啟動至關機流程分別使用 394 段與 40 段兩種切分方式完成驗證，兩種方式的所有片段均成功執行。

影片從 Linux 開機後的狀態接續，展示兩位使用者同時登入、執行程式與監看效能。客製化的 `neotop` 可在 RTL 模擬中快速更新使用情況，展示兩個 hart 的正常運作與 Linux 工作分派。

> 影片為完整開發版本 RTL 模擬錄製結果，經過加速播放。

https://github.com/user-attachments/assets/eb6cf3cc-1aa2-45bf-ba42-a48cf11fccc6

## Author

Designed by Tsai Yu-Chen
