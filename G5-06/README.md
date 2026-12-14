# G5-06｜USART2 空闲线循环 DMA、环形缓冲与 ORE 自动恢复

状态：以文章开头的“本篇状态”为准。

## 相对官方例程的改动

基于 `STM32G5-HAL2.0.0` 官方例程 `examples/hal/uart/reception_to_idle_circular_dma/`（目标板 `NUCLEO-G564RE`）：

1. `generated/hal/stm32g5xx_hal_conf.h`：仅 1 行改动，将 `USE_HAL_UART_GET_LAST_ERRORS` 从 `0U` 开启为 `1U`，使错误回调可通过 `HAL_UART_GetLastErrorCodes()` 获取已被 `HAL_UART_IRQHandler()` 清除前的真实 `FE/NE/ORE/PE` 掩码。
2. `application/main.c`：去掉主循环每次迭代强行点亮 `MX_STATUS_LED`（`PG3`）的语句，交由串口命令控制，保持持续非阻塞调度循环。
3. `application/example.c`：
   - 修复官方例程三处实战隐患：补齐 HAL2 独立的半传输回调 `HAL_UART_RegisterRxHalfCpltCallback()`（采用固定半区推进 + `TC` 读硬件写指针防 `HT+TC` 同挂重搬）；将 `HAL_UART_ReceiveToIdle_DMA()` 移到 `app_init()` 仅启动一次；在 `on_uart_error()` 中记录 `HAL_UART_GetLastErrorCodes()` 并置恢复标志，主循环恢复前先冲刷 `USART2->RDR`（`LL_USART_RequestRxDataFlush`）并清残行。
   - 引入 256 字节（2 的幂）无锁 SPSC 环形缓冲 `spsc_ring_t`（`__DMB()` 保序 + 丢包与高水位统计）及开机自检 `rb_run_selftest()`（推 260 B 验证收 256 / 丢 4）。
   - 主循环实现非阻塞按行命令解析（`\r`/`\n` 切帧），支持 `HELP`、`STATUS`、`LED ON`、`LED OFF`、`LED TOGGLE`、`ECHO <text>`，超长行（>63 字符）与未知命令均有确定回复，空闲时执行 `__WFI()`。

完整差异见 `hal_uart_idle_dma_g5_06.diff`。

## 放回与构建步骤

1. 将官方 `STM32G5-HAL2.0.0` 解压到独立目录（保持原有目录结构）。
2. 将本目录 `application/main.c`、`application/example.c` 覆盖到 `<SDK 根目录>/examples/hal/uart/reception_to_idle_circular_dma/application/`，并将 `generated/hal/stm32g5xx_hal_conf.h` 覆盖到 `<SDK 根目录>/examples/hal/uart/reception_to_idle_circular_dma/NUCLEO-G564RE/generated/hal/`（或在 SDK 根目录执行 `git apply hal_uart_idle_dma_g5_06.diff`）。
3. 进入 `<SDK 根目录>/examples/hal/uart/reception_to_idle_circular_dma/NUCLEO-G564RE/cmake/` 执行：

```bash
cmake --preset debug_GCC_NUCLEO-G564RE
cmake --build --preset debug_GCC_NUCLEO-G564RE --clean-first

cmake --preset release_GCC_NUCLEO-G564RE
cmake --build --preset release_GCC_NUCLEO-G564RE --clean-first
```

## 参考构建结果（GCC 14.3.1 / CMake 4.4.0 / Ninja 1.13.2）

- 官方原版 Debug：`text = 24608 B`，`data = 188 B`，`bss = 2132 B`（24/24 0 warning）
- 官方原版 Release：`text = 11688 B`，`data = 188 B`，`bss = 2140 B`（24/24 0 warning）
- `#06` 改写版 Debug（`-g3 -O0`）：24/24 0 error 0 warning，`text = 29840 B`，`data = 196 B`，`bss = 2508 B`
- `#06` 改写版 Release（`-Os`）：24/24 0 error 0 warning，`text = 16016 B`，`data = 196 B`，`bss = 2508 B`
