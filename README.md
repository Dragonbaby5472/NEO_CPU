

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

<img width="1600" height="1060" alt="block_diagram" src="https://github.com/user-attachments/assets/1af1df1b-c4de-4be6-b4ed-b3844430bd88" />

## Performance

| Benchmark | Result |
|---|---:|
| CoreMark/MHz | **9.349** |

CoreMark 成績來自完整開發版本的整核 RTL 模擬，迭代次數為 16 次。


## Linux Demo

為了驗證 NEO CPU 支援 Linux，我在 RTL 模擬中建置 behavioral SoC，並以 Spike 進行逐指令比對。完整 Linux 啟動至關機流程分別使用 394 段與 40 段兩種切分方式完成驗證，兩種方式的所有片段均成功執行。

影片從 Linux 開機後的狀態接續，展示兩位使用者同時登入、執行程式與監看效能。客製化的 `neotop` 可在 RTL 模擬中快速更新使用情況，展示兩個 hart 的正常運作與 Linux 工作分派。

> 影片為完整開發版本 RTL 模擬錄製結果，經過加速播放。

https://github.com/user-attachments/assets/58e6a674-1307-473a-96fe-0b0e0b12c7d8



## Author

Designed by Tsai Yu-Chen
