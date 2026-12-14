# G5-09｜输入捕获与低功耗脉冲计数：一根杜邦线板内自环实测

配套文章：`STM32G5 #09｜输入捕获与低功耗脉冲计数：一根杜邦线测频率占空比 + LPTIM 边界`  
开发板：`NUCLEO-G564RE`（`STM32G564RET3`，MB2067 Rev B02）  
官方底座：`STM32G5-HAL2.0.0/examples/hal/tim/pwm_input`

## 文件清单

- `application/main.c`：无条件绑定 `mx_basic_stdio_init()`（绕过官方 `flags.cmake` 默认 `USE_TRACE=0`），让 `USART2` VCP（115200 8N1）开箱即输出遥测。
- `application/example.c`：
  - 内置 `TIM2_CH1`（`PA10 / AF2 / Arduino D5 / CN9-6`）1 MHz 影子预装载 PWM 测试源，每 2 秒自动轮换 5 组频率/占空比（`1 kHz/25%`、`2.5 kHz/50%`、`10 kHz/75%`、`50 kHz/20%`、`100 Hz/10%`）；
  - `TIM8_CH1`（`PC6 / AF4 / Arduino D7 / CN9-8`，启动前补开内部下拉 `LL_GPIO_PULL_DOWN` 防悬空）PWM 输入模式捕获，将 `CH2` 改为轮询启动（`CC2IE = 0`）使中断开销减半，并加入切频首两拍丢弃、`CC1OF` 过捕获计数、PRIMASK 原子保护的 200 ms 断线/恒直流看门狗与 `0.1%` 占空比输出；
  - 开机校验 4 项硬件寄存器不变量（`g_ic_hw_check_mask == 0x0F`）与 4 项定时/LPTIM 边界自检（`g_boundary_selftest_ok == 1`）。
- `hal_tim_pwm_input_g5_09.diff`：相对官方原始 `examples/hal/tim/pwm_input` 的标准 unified diff。

## 使用方法（不改 `generated/` 与 `cmake/`）

1. 将 `application/main.c` 与 `application/example.c` 覆盖复制到 `STM32G5-HAL2.0.0/examples/hal/tim/pwm_input/application/`（或在 SDK 根目录执行 `git apply hal_tim_pwm_input_g5_09.diff`）。
2. 进入 `examples/hal/tim/pwm_input/NUCLEO-G564RE/cmake/` 执行构建：

```bash
cmake --preset debug_GCC_NUCLEO-G564RE
cmake --build --preset debug_GCC_NUCLEO-G564RE --clean-first
cmake --preset release_GCC_NUCLEO-G564RE
cmake --build --preset release_GCC_NUCLEO-G564RE --clean-first
```

## 接线与无示波器验证

- **接线**：用 **1 根杜邦线** 短接 `CN9 pin 6 (D5 / PA10)` 与 `CN9 pin 8 (D7 / PC6)`（同排仅隔 1 脚）。
- **上电看串口**：打开 STLINK-V3EC 虚拟串口（`115200 8N1`），确认开机横幅 `hw_mask=0x0F`、`boundary_ok=1`；插线后每 500 ms 输出 `st=LOCKED` 与 5 档实测值（观察 P3 `50 kHz` 档的 `±1 tick = ±5%` 量化误差），拔线 200 ms 内立即切换为 `st=DC_LOW(wire_open?)` 且 `LD1 (PG3)` 熄灭。

## 本轮构建记录（GCC 14.3.1）

| 版本与预设 | Flash (`.text`) | RAM (`.data` / `.bss`) | 编译结果 |
|---|---|---|---|
| 官方基线 Debug | 18 712 B | 96 B / 2 080 B | 29/29，0 warn |
| 官方基线 Release | 9 408 B | 96 B / 2 080 B | 29/29，0 warn |
| `#09` 改写版 Debug | 30 184 B | 112 B / 2 272 B | 29/29，0 warn |
| `#09` 改写版 Release | 17 192 B | 112 B / 2 272 B | 29/29，0 warn |

> 当前已完成资料核对与 4 预设编译验证；实板与串口捕获输出待接入 `NUCLEO-G564RE` 样板后补测。
