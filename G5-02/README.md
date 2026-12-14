# G5-02｜点亮 NUCLEO-G564RE 第一颗灯（LD1 = PG3）

状态：以文章开头的“本篇状态”为准。

## 相对官方例程的改动

基于 `STM32G5-HAL2.0.0` 官方例程 `examples/hal/gpio/toggle/`（目标板 `NUCLEO-G564RE`）：

1. `application/main.c`：`EXAMPLE_LOOP_DELAY_MS` 从 `100U` 改为 `500U`（1 Hz 亮灭周期，10 秒 10 闪，便于手机秒表自检）。
2. `application/example.c`：新增 `volatile uint32_t g_toggle_count` 与 `volatile uint32_t g_pg3_odr_snapshot`，每次翻转后递增计数并读取 `GPIOG->ODR` Bit 3 状态，便于调试器 Watch 窗口与外设寄存器视图交叉核对。

完整差异见 `hal_gpio_toggle_g5_02.diff`。

## 放回与构建步骤

1. 将官方 `STM32G5-HAL2.0.0` 解压到独立目录（保持原有目录结构）。
2. 将本目录 `application/main.c` 与 `application/example.c` 覆盖到 `<SDK 根目录>/examples/hal/gpio/toggle/application/`（或在 SDK 根目录执行 `git apply hal_gpio_toggle_g5_02.diff`）。
3. 进入 `<SDK 根目录>/examples/hal/gpio/toggle/NUCLEO-G564RE/cmake/` 执行：

```bash
cmake --preset debug_GCC_NUCLEO-G564RE
cmake --build --preset debug_GCC_NUCLEO-G564RE --clean-first

cmake --preset release_GCC_NUCLEO-G564RE
cmake --build --preset release_GCC_NUCLEO-G564RE --clean-first
```

## 参考构建结果（GCC 14.3.1 / CMake 4.4.0 / Ninja 1.13.2）

- `debug_GCC_NUCLEO-G564RE`（`-g3 -O0`）：0 error 0 warning，`text = 10088 B`，`data = 96 B`，`bss = 1912 B`
- `release_GCC_NUCLEO-G564RE`（`-Os`）：0 error 0 warning，`text = 5496 B`，`data = 96 B`，`bss = 1912 B`
