# G5-12｜20 ns 超快比较器 COMP：零接线测翻转点、迟滞窗口与硬件过流保护

配套文章：`STM32G5 #12｜20 ns 超快比较器 COMP：零接线测翻转点、迟滞窗口与硬件过流保护`  
开发板：`NUCLEO-G564RE`（`STM32G564RET3`，MB2067 Rev B02）  
官方底座：`STM32G5-HAL2.0.0/examples/hal/comp/dac_it`

## 文件清单

- `application/main.c`：补齐 `mx_system_init()` 失败安全 `fatal_trap()`，无条件调用 `mx_basic_stdio_init()` 绑定 `USART2` VCP（115200 8N1），运行非阻塞持续调度主循环。
- `application/example.c`：
  - **12 位阈值升级与真正断离 `PA4`**：将官方 `mx_dac1.c` 默认的 8 位精度（`12.94 mV/LSB`，粗于 10 mV 迟滞）重配为 12 位右对齐（`0.806 mV/LSB`），并按 `RM0514 §28.7.9` 将 `DAC1` 设为 `MODE1 = 011`（无缓冲纯片内路由，彻底断离板载 `PA4 / SB14 VBUS_DETECT`，不再调用缓冲校准）；
  - **片内零接线斜坡源与示波器引出**：承接 `#11` 经内联 `LL_DAC` + `LL_OPAMP` 启动 `DAC6 (12b) → OPAMP3 (Follower) → PB1 (COMP1_INP2 / CN10-24/26)`，并将 `PA6 (CN10-34)` 复用为 `AF13 (COMP1_OUT)` 供可选示波器/逻辑分析仪探针直测（注：`NUCLEO-G564RE` Arduino `D12` 为 `PC11`）；
  - **开机硬件过流关断与延迟代差自检**：配置 `TIM8->AF1 = TIM_AF1_BKCMP1E`（显式清除复位默认 `BKINE=1`），按 `RM0514 §41.3.18 / §41.6.20` 分步同步写入 `TIM8->BDTR`（`BKP` → `BKP|BKE` → 延时 → 清 `BIF` → 直接写 `MOE` → 延时），预装 `DAC6 DHR12R1` 后再读 `DWT->CYCCNT` 并触发阶跃至 `2 400 mV`，实证硬件不经 CPU 直接拉低 `TIM8->BDTR.MOE (1→0)` 并置位 `TIM8->SR.BIF=1`，同时精确记录 `COMP1_IRQHandler` 响应周期数；
  - **四阶段零接线扫频轮演**（每 4.0 s 切档，全程 `Teleplot` 四曲线 `>inp_mv`、`>inm_mv`、`>comp1_out`、`>win_in`）：
    - `M0_HYST0_BASE`：`HYST = 0`，实测翻转点与片上失调 `Voffset`（`DS14920 ±5 mV`）；
    - `M1_HYST2_20mV`：`HYST = 2`（20 mV typ），实证单边向下迟滞（`V_TH+ ≈ V_INM`，`V_TH- ≈ V_INM - 20 mV`）；
    - `M2_HYST7_HAL70_DS95mV`：实测戳破 HAL2 枚举名 `HAL_COMP_INPUT_HYSTERESIS_70MV`（`HYST=7` 在 STM32G564 实为 `95 mV typ`，范围 `78～118 mV`）；
    - `M3_WIN_1216_2200mV`：绕开 `HAL_COMP_WINDOW_SetConfig()`（`stm32g5xx_hal_comp.c:993-1004`）CSR 掩码缺陷，用 `LL_COMP` 干净配通 `COMP1 (2 200 mV) + COMP2 (VREFINT ~1 216 mV)` 共享 `PB1` 的硬件窗口比较器。
- `hal_comp_dac_it_g5_12.diff`：相对官方原始 `examples/hal/comp/dac_it` 的标准 unified diff。

## 使用方法（零侵入 `generated/` 与 `cmake/`）

1. 将本目录下 `application/main.c` 与 `application/example.c` 覆盖复制到 `STM32G5-HAL2.0.0/examples/hal/comp/dac_it/application/`（或在 SDK 根目录执行 `git apply hal_comp_dac_it_g5_12.diff`）。
2. 进入 `examples/hal/comp/dac_it/NUCLEO-G564RE/cmake/` 执行双预设构建：

```bash
cmake --preset debug_GCC_NUCLEO-G564RE
cmake --build --preset debug_GCC_NUCLEO-G564RE --clean-first
cmake --preset release_GCC_NUCLEO-G564RE
cmake --build --preset release_GCC_NUCLEO-G564RE --clean-first
```

## 零接线自检与可选示波器验证

- **零接线 Teleplot 自检**：仅插 `CN1` USB-C 线，打开 VS Code `Teleplot` 选 STLINK-V3EC 串口（`115200 8N1`）：
  - 开机横幅确认 `hw_mask=0x0F(exp 0x0F) | TIM8_BKIN_ok=1` 与 `ISR_latency` 周期数；
  - 实时观察 `M0 (0 mV)` → `M1 (20 mV)` → `M2 (95 mV)` 迟滞宽度递增，以及 `M3` 中 `win_in` 仅在 `~1 216～2 200 mV` 区间拉高。
- **可选示波器探针**：CH1 夹 Morpho `CN10-24/26`（`PB1 / COMP1_INP2`），CH2 夹 Morpho **`CN10-34`**（`PA6 / COMP1_OUT`），可直接观察模拟三角波与 15～21 ns 陡峭方波翻转。

## 本轮构建记录（GCC 14.3.1）

| 预设 | 状态 | `text` (B) | `data` (B) | `bss` (B) |
|---|---|---:|---:|---:|
| 官方基线 Debug | 33/33, 0 error 0 warning | 19 088 | 96 | 2 016 |
| 官方基线 Release | 33/33, 0 error 0 warning | 9 368 | 96 | 2 024 |
| `#12` 改写版 Debug | 33/33, 0 error 0 warning | 30 352 | 112 | 2 088 |
| `#12` 改写版 Release | 33/33, 0 error 0 warning | 16 992 | 112 | 2 088 |
