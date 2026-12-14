# G5-05｜独立 CubeMX2 分层工程与 USART2 printf 日志

状态：以文章开头的“本篇状态”为准。

## 目录结构与设计边界

本篇彻底脱离官方 `examples/` 目录树，以独立的 `g5_05_uart_log.ioc2` 与完全隔离的用户层 `app/` 组织工程：

- `g5_05_uart_log.ioc2`：独立 CubeMX2 工程配置文件（已解除 `isLinkedIoc2` / `isReadOnlyIoc2` 只读锁，配置 280 MHz `PLL1`、`8 KB ICACHE`、`PG3` 推挽输出、`USART2` `PA2/PA3` AF7 `115200 8N1`，并在 `UserCode` 组登记 `../app/*.c/.h`）。
- `app/main.c`：入口顺序调用 `mx_system_init()`、`app_log_init()` 与非阻塞主循环 `app_log_step()`，并实现 `HardFault_Handler()`。
- `app/retarget_printf.h` / `app/retarget_printf.c`：定义强符号 `int _write(int file, char *ptr, int len)` 覆盖 `utilities/syscalls/syscalls.c` 的弱符号，调用 `HAL_UART_Transmit()` 整块发送，并通过 `setvbuf(stdout, NULL, _IONBF, 0U)` 关闭行缓冲，维护 `g_printf_write_calls` 与 `g_printf_tx_bytes` 观察计数器。
- `app/app_uart_log.h` / `app/app_uart_log.c`：调用 `mx_usart2_uart_init()` 绑定 `printf`，快照 `USART2->BRR/CR1/ISR`，开机打印芯片主频、PCLK1 与 `BRR` 寄存器值，并在主循环以无符号回绕节拍并发驱动 500 ms `PG3` 闪灯与 1 500 ms 串口心跳日志（与闪灯错相使日志中的 `LD1` 状态交替显示 `1/0`），空闲时执行 `__WFI()`。

## 复现与构建步骤

1. 将本目录的 `g5_05_uart_log.ioc2` 与 `app/` 复制到一个干净工作目录（例如 `my_g5_uart_log/`）。
2. 用 STM32CubeMX2 1.2.0 命令行（或图形界面）生成独立 CMake 工程（Windows 跨盘符场景务必带 `--source include-packs-from-local`，保持外置 `app/` 务必带 `--make-user-code-local false`）：

```bash
cube mx ide-project generate ^
  -p g5_05_uart_log.ioc2 ^
  --format CMake ^
  --build-target .debug_GCC+NUCLEO-G564RE .release_GCC+NUCLEO-G564RE ^
  --destination project_root ^
  --source include-packs-from-local ^
  --make-user-code-local false ^
  --diff keep_user -f
```

3. 进入 `project_root/` 执行双预设构建：

```bash
cmake --preset debug_GCC_NUCLEO-G564RE
cmake --build --preset debug_GCC_NUCLEO-G564RE --clean-first

cmake --preset release_GCC_NUCLEO-G564RE
cmake --build --preset release_GCC_NUCLEO-G564RE --clean-first
```

4. 再次重复第 2 步原地重新生成，可验证 `app/` 下 5 个文件 SHA-256 零变动且 `cmake/files.cmake` / `cmake/flags.cmake` 自动保留 `../app/*.c/.h` 与 `../app` 头文件路径。

## 参考构建结果（GCC 14.3.1 / CMake 4.4.0 / Ninja 1.13.2）

- `debug_GCC_NUCLEO-G564RE`（`-g3 -O0`）：25/25 0 error 0 warning，`text = 20592 B`，`data = 112 B`，`bss = 2016 B`
- `release_GCC_NUCLEO-G564RE`（`-Os`）：25/25 0 error 0 warning，`text = 12608 B`，`data = 112 B`，`bss = 2016 B`；`_write` 强符号位于 `0x08000e48`（`retarget_printf.c:22`）
