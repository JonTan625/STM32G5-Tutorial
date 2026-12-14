# G5-03｜GPIO 底层与 EXTI 按键中断（PC13 → EXTI13 → PG3）

状态：以文章开头的“本篇状态”为准。

## 相对官方例程的改动

基于 `STM32G5-HAL2.0.0` 官方例程 `examples/hal/gpio/exti/`（目标板 `NUCLEO-G564RE`）：

1. `application/main.c`：将一次性执行后退出常亮的流程改为持续事件循环（`while (ExecStatus != EXEC_STATUS_ERROR)` 反复调用 `app_process()`），移除未使用的 `success_handler()` 以保持 `-Wall` 0 warning。
2. `application/example.c`：在 `app_init()` 中直接注册回调并使能 `EXTI13` 中断；`UserDetectedExtiCallback()` 仅记录 `g_exti_raw_irq_count`、`GPIOC->IDR` 快照、`EXTI->RPR1` 清零实证并置位 `g_btn_event_flag`（绝不调用 `HAL_Delay()`）；`app_process()` 通过 `__WFI()` 等待事件并在主循环完成 `50 ms` 软件防抖屏蔽与 `PG3`（`LD1`）翻转。

完整差异见 `hal_gpio_exti_g5_03.diff`。

## 放回与构建步骤

1. 将官方 `STM32G5-HAL2.0.0` 解压到独立目录（保持原有目录结构）。
2. 将本目录 `application/main.c` 与 `application/example.c` 覆盖到 `<SDK 根目录>/examples/hal/gpio/exti/application/`（或在 SDK 根目录执行 `git apply hal_gpio_exti_g5_03.diff`）。
3. 进入 `<SDK 根目录>/examples/hal/gpio/exti/NUCLEO-G564RE/cmake/` 执行：

```bash
cmake --preset debug_GCC_NUCLEO-G564RE
cmake --build --preset debug_GCC_NUCLEO-G564RE --clean-first

cmake --preset release_GCC_NUCLEO-G564RE
cmake --build --preset release_GCC_NUCLEO-G564RE --clean-first
```

## 参考构建结果（GCC 14.3.1 / CMake 4.4.0 / Ninja 1.13.2）

- `debug_GCC_NUCLEO-G564RE`（`-g3 -O0`）：28/28 0 error 0 warning，`text = 17248 B`，`data = 96 B`，`bss = 2016 B`
- `release_GCC_NUCLEO-G564RE`（`-Os`）：28/28 0 error 0 warning，`text = 8488 B`，`data = 96 B`，`bss = 2016 B`
