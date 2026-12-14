# G5-11｜8 通道 DAC 与 OPAMP 片内互联：DAC6 → OPAMP3（PB1）跟随与 PGA 实测

配套文章：`STM32G5 #11｜8 通道 DAC 与 OPAMP 互联：OPAMP3 跟随输出 DAC6（PB1）与 PGA 实测`  
开发板：`NUCLEO-G564RE`（`STM32G564RET3`，MB2067 Rev B02）  
官方底座：`STM32G5-HAL2.0.0/examples/hal/opamp/interconnect_adc_dac`

## 文件清单

- `application/main.c`：无条件调用 `mx_basic_stdio_init()` 绑定 `USART2` VCP（115200 8N1），将原单次停机结构改为 `while (ExecStatus != EXEC_STATUS_ERROR)` 持续调度循环，并补 `mx_system_init()` 失败安全 `fatal_trap()`。
- `application/example.c`：
  - **修复官方例程缺陷**：移除官方对无缓冲内部 `DAC6` 错误调用的 `HAL_DAC_CalibrateChannelBuffer()`（`RM0514 §28.4.14` 与 `stm32g5xx_hal_dac.c:1024` 实证 `DAC5..10` 无缓冲且触发参数断言）；改为对 `OPAMP3` 在高速外部输出模式（`OPAHSM = 1`, `OPAINTOEN = 0`）下执行真实用户失调自校准 `HAL_OPAMP_Calibrate()`，读回对比出厂与用户 trim 值；
  - **片内零接线三模式动态闭环轮演**（每 4 秒切换一档，50 ms 步进，16 点正弦/轨边探针）：
    - `M0_FOLLOWER_1x`：`DAC6 → OPAMP3 1× 跟随 → PB1 (CN10-24/26)` + `ADC1_IN12` 同脚回采（`250～3 050 mV` 线性正弦 + 末尾 `0 mV / 3 300 mV` 轨边探针验证 `VOLSAT/VOHSAT`）；
    - `M1_PGA_2x`：`OPAMP3` 切同相 `2×` PGA（`200～1 300 mV → 400～2 600 mV`），实算实时增益 `g_meas_gain_x100`；
    - `M2_PGA_4x_CLIP`：`OPAMP3` 切同相 `4×` PGA（`150～900 mV → 600～3 600 mV`），线性段 4× 放大 + 波峰直观展示 `VOHSAT (~3 200 mV)` 物理削顶（避开 `ES0656 Die44A_ES_37` 退化的 `16 / -1 / -3` 档位）；
  - 每次调 `HAL_OPAMP_SetConfig()` 后显式重绑 `VP_SEL = DAC6_CH1`（规避 HAL2 重置为 `IO0` 隐患）；
  - 内建 4 项硬件寄存器不变量校验（`g_analog_hw_check_mask == 0x0F`）与数学自检（`g_math_selftest_ok == 1`），持续推送 `Teleplot` 四曲线（`>dac_mv`、`>exp_mv`、`>adc_mv`、`>err_mv`）。
- `hal_opamp_dac6_pb1_g5_11.diff`：相对官方原始 `examples/hal/opamp/interconnect_adc_dac` 的标准 unified diff。

## 使用方法（零侵入 `generated/` 与 `cmake/`）

1. 将本目录下 `application/main.c` 与 `application/example.c` 覆盖复制到 `STM32G5-HAL2.0.0/examples/hal/opamp/interconnect_adc_dac/application/`（或在 SDK 根目录直接执行 `git apply hal_opamp_dac6_pb1_g5_11.diff`）。
2. 进入 `examples/hal/opamp/interconnect_adc_dac/NUCLEO-G564RE/cmake/` 执行双预设构建：

```bash
cmake --preset debug_GCC_NUCLEO-G564RE
cmake --build --preset debug_GCC_NUCLEO-G564RE --clean-first
cmake --preset release_GCC_NUCLEO-G564RE
cmake --build --preset release_GCC_NUCLEO-G564RE --clean-first
```

## 零接线自检与可选示波器/万用表验证

- **零接线 Teleplot 自检**：仅插 `CN1` USB-C 线，打开 VS Code `Teleplot` 选 STLINK-V3EC 串口（`115200 8N1`）：
  - 开机横幅确认 `hw_mask=0x0F (exp 0x0F) | math_ok=1` 及出厂/用户 `trim` 值；
  - 实时观察 `M0 (1×)` 时 `adc_mv` 与 `dac_mv` 重合（仅 0 / 3 300 mV 探针处出现 ≤100 mV 轨边饱和）、`M1 (2×)` 时 `adc_mv` 精准翻倍（切入 `M2` 时打印 `prev_gain ≈ 2.00x`）、`M2 (4×)` 时波峰在 `~3 200 mV` 附近平顶削波。
- **可选示波器/万用表探针**：表笔/探头直接夹 Morpho **`CN10 pin 24`（或 `pin 26`，均连 `PB1 / OPAMP3_VOUT`）** 与 `GND`，无需拆线即可同步量到物理模拟波形（注意负载约束：`RL ≥ 4 kΩ`、`CL ≤ 50 pF`、`ILOAD_PGA ≤ 270 µA`）。

## 本轮构建记录（GCC 14.3.1）

| 版本与预设 | Flash (`.text`) | RAM (`.data` / `.bss`) | 编译结果 |
|---|---|---|---|
| 官方基线 Debug | 21 712 B | 96 B / 2 064 B | 33/33，0 warn |
| 官方基线 Release | 10 648 B | 96 B / 2 064 B | 33/33，0 warn |
| `#11` 改写版 Debug | 31 056 B | 112 B / 2 160 B | 33/33，0 warn |
| `#11` 改写版 Release | 17 376 B | 112 B / 2 160 B | 33/33，0 warn |

> 当前已完成资料核对与 4 预设编译验证；实板 `PB1` 物理波形与 `Teleplot` 实测曲线待接入 `NUCLEO-G564RE` 样板后补测。
