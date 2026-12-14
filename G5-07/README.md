# G5-07｜【项目一】按键与串口双控状态机控制器

状态：以文章开头的“本篇状态”为准。

## 项目定位与四模块分层

本工程是 STM32G5 基础篇（`#01`～`#07`）的阶段一闭环实战项目，完全脱离官方 `examples/` 目录树，以独立 CubeMX2 配置文件 `g5_07_fsm_ctrl.ioc2` 配合完全解耦的 4 模块用户层 `app/` 组织：

- `g5_07_fsm_ctrl.ioc2`：独立配置文件（280 MHz `PLL1`、`8 KB ICACHE`、`PG3` 推挽输出、`USART2` `PA2/PA3` AF7 + `GPDMA1_CH0` 请求号 23 循环链表 DMA，并在 `UserCode` 组登记 `../app/*` 全部 7 个文件）。
- `app/btn_debounce.h/.c`：`PC13`（`B1`）下拉输入初始化 + 10 ms 周期采样软件消抖状态机（`<30 ms` 弹跳拒收、`30～999 ms` 松手发短按、`≥1 000 ms` 按住即时发长按），内建合成波形开机自检 `btn_run_selftest()`。
- `app/uart_cmd.h/.c`：`USART2` `HT + TC + IDLE` 三路循环 DMA + 256 B 无锁 SPSC 环形缓冲 + `ORE/FE/NE/PE` 自动恢复 + 命令行解析（输出 `uart_cmd_msg_t`），内建环形缓冲自检 `uart_cmd_rb_selftest()`。
- `app/fsm_ctrl.h/.c`：五态有限状态机唯一真源（`OFF` / `SLOW` 1 Hz / `FAST` 5 Hz / `HEARTBEAT` 80-120-80-720 ms 双闪 / `LOCKED` 常亮安全锁）+ 非阻塞 `PG3` 节拍驱动 + 7 步全路径开机自检 `fsm_run_selftest()`。
- `app/main.c`：极简总装入口（开机校验 `g_selftest_mask == 0x07`、汇总按键与串口事件喂给 `fsm_dispatch()`、即时上报 `[<ms> ms] EVT ...` 迁移、2 s 可开关遥测与空闲 `__WFI()`）。

## 复现与构建步骤

1. 将本目录的 `g5_07_fsm_ctrl.ioc2` 与 `app/` 复制到一个干净工作目录（例如 `my_g5_project1/`）。
2. 用 STM32CubeMX2 1.2.0 生成独立 CMake 工程（随工程拷贝本地 Pack 规避 Windows 跨盘符报错，保持外置 `app/`）：

```bash
cube mx ide-project generate ^
  -p g5_07_fsm_ctrl.ioc2 ^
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

## 参考构建结果（GCC 14.3.1 / CMake 4.4.0 / Ninja 1.13.2）

- `debug_GCC_NUCLEO-G564RE`（`-g3 -O0`）：26/26 0 error 0 warning，`text = 33392 B`，`data = 204 B`，`bss = 2556 B`（原地重生成前后 `app/` 7 文件 SHA-256 零变动）
- `release_GCC_NUCLEO-G564RE`（`-Os`）：26/26 0 error 0 warning，`text = 18120 B`，`data = 204 B`，`bss = 2556 B`（原地重生成前后 `app/` 7 文件 SHA-256 零变动）
