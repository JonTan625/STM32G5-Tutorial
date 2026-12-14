# G5-08｜TIM6 精确时基、PWM 预装载与 TIM8 互补死区

状态：以文章开头的“本篇状态”为准。

## 相对官方例程的改动

基于 `STM32G5-HAL2.0.0` 官方例程 `examples/hal/tim/deadtime_insertion/`（目标板 `NUCLEO-G564RE`）：

1. `application/main.c`：将一次性启动后停在 `success_handler()` 的结构改为 `while (ExecStatus != EXEC_STATUS_ERROR)` 持续调度循环，移除未调用函数以保持 `-Wall` 0 warning。
2. `application/example.c`：
   - 新增基本定时器 `TIM6`（`APB1` 2 倍频得 `280 MHz`，`PSC = 279`、`ARR = 999` → 精准 `1.000 ms` 中断），通过强符号 `TIM6_IRQHandler()` 清 `TIM6->SR.UIF` 驱动 `g_tim6_ticks_ms`，与 `SysTick` 交叉比对差值 `g_systick_tim6_diff`。
   - 将 `TIM8`（`PC6 / Arduino D7` 输出 `TIM8_CH1`，`PA10 / Arduino D5` 输出 `TIM8_CH1N`）重配为电源常用 **20.000 kHz** 互补 PWM（`PSC = 0`、`ARR = 13 999`、`DTS = DIV1`），显式同时开启 `ARPE`（`HAL_TIM_EnableAutoReloadPreload`）与 `OC1PE`，配置 `DTG = 140 (0x8C)` 得到 **543 ns** 上下沿死区，启动前手发 `EGR.UG` 装入影子寄存器。
   - 内建 `dtg_run_selftest()` 校验 `RM0514 §41.6.20` 四段死区公式（`357 / 543 / 1 143 / 3 657 ns`）与硬件四不变量校验（`g_tim_hw_check_mask == 0x0F`：ARPE / OC1PE / MOE / CH1+CH1N）。
   - 主循环按 `TIM6` 每 500 ms 非阻塞平滑扫频 5 档占空比（`10% / 25% / 50% / 75% / 90%`）并同步翻转 `PG3`（`LD1`），空闲时 `__WFI()`。

完整差异见 `hal_tim_deadtime_g5_08.diff`。

## 放回与构建步骤

1. 将官方 `STM32G5-HAL2.0.0` 解压到独立目录（保持原有目录结构）。
2. 将本目录 `application/main.c` 与 `application/example.c` 覆盖到 `<SDK 根目录>/examples/hal/tim/deadtime_insertion/application/`（或在 SDK 根目录执行 `git apply hal_tim_deadtime_g5_08.diff`）。
3. 进入 `<SDK 根目录>/examples/hal/tim/deadtime_insertion/NUCLEO-G564RE/cmake/` 执行：

```bash
cmake --preset debug_GCC_NUCLEO-G564RE
cmake --build --preset debug_GCC_NUCLEO-G564RE --clean-first

cmake --preset release_GCC_NUCLEO-G564RE
cmake --build --preset release_GCC_NUCLEO-G564RE --clean-first
```

## 参考构建结果（GCC 14.3.1 / CMake 4.4.0 / Ninja 1.13.2）

- 官方原版 Debug：`text = 14080 B`，`data = 96 B`，`bss = 1960 B`（24/24 0 warning）
- 官方原版 Release：`text = 7672 B`，`data = 96 B`，`bss = 1960 B`（24/24 0 warning）
- `#08` 改写版 Debug（`-g3 -O0`）：24/24 0 error 0 warning，`text = 16176 B`，`data = 104 B`，`bss = 2072 B`
- `#08` 改写版 Release（`-Os`）：24/24 0 error 0 warning，`text = 8728 B`，`data = 104 B`，`bss = 2072 B`
