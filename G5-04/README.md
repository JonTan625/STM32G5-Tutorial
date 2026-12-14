# G5-04｜280 MHz 时钟树、8 KB ICACHE 与 SysTick 非阻塞节拍

状态：以文章开头的“本篇状态”为准。

## 相对官方例程的改动

基于 `STM32G5-HAL2.0.0` 官方例程 `examples/hal/cortex/get_systick/`（目标板 `NUCLEO-G564RE`）：

1. `application/main.c`：将一次性测完质数即退出常亮的流程改为 `while (ExecStatus != EXEC_STATUS_ERROR)` 持续调度循环，移除未使用的 `success_handler()` 以保持 `-Wall` 0 warning。
2. `application/example.c`：在 `app_init()` 中采样 280 MHz 时钟树（`SYSCLK`/`HCLK`/`PCLK1`）、`FLASH->ACR` 等待周期（`6 WS`）与 `SysTick->LOAD`（`279 999`），执行一次 `uint32_t` 无符号回绕自检（`g_wrap_test_delta == 32`），开启 8 KB 2-way `ICACHE` 硬件命中/缺失计数器并跑完一次质数基准；随后在 `app_process()` 中完全弃用 `HAL_Delay()`，以无符号减法 `(uint32_t)(now - last) >= period` 并发调度 100 ms 高频计数、500 ms `PG3`（`LD1`）闪灯与 1 000 ms `ICACHE` 采样三路任务，空闲时执行 `__WFI()`。

完整差异见 `hal_cortex_get_systick_g5_04.diff`。

## 放回与构建步骤

1. 将官方 `STM32G5-HAL2.0.0` 解压到独立目录（保持原有目录结构）。
2. 将本目录 `application/main.c` 与 `application/example.c` 覆盖到 `<SDK 根目录>/examples/hal/cortex/get_systick/application/`（或在 SDK 根目录执行 `git apply hal_cortex_get_systick_g5_04.diff`）。
3. 进入 `<SDK 根目录>/examples/hal/cortex/get_systick/NUCLEO-G564RE/cmake/` 执行：

```bash
cmake --preset debug_GCC_NUCLEO-G564RE
cmake --build --preset debug_GCC_NUCLEO-G564RE --clean-first

cmake --preset release_GCC_NUCLEO-G564RE
cmake --build --preset release_GCC_NUCLEO-G564RE --clean-first
```

## 参考构建结果（GCC 14.3.1 / CMake 4.4.0 / Ninja 1.13.2）

- `debug_GCC_NUCLEO-G564RE`（`-g3 -O0`）：27/27 0 error 0 warning，`text = 15304 B`，`data = 96 B`，`bss = 2032 B`
- `release_GCC_NUCLEO-G564RE`（`-Os`）：27/27 0 error 0 warning，`text = 7856 B`，`data = 96 B`，`bss = 2032 B`
