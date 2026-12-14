# G5-10｜5 MSPS 高速 ADC 与 GPDMA 乒乓采集：校准、VREFBUF、DTS 与 Teleplot 波形

配套文章：`STM32G5 #10｜5 MSPS 高速 ADC 与 GPDMA 乒乓采集：校准、VREFBUF、DTS 与定时触发`  
开发板：`NUCLEO-G564RE`（`STM32G564RET3`，MB2067 Rev B02）  
官方底座：`STM32G5-HAL2.0.0/examples/hal/adc/trigger_timer_dma`

## 文件清单

- `generated/hal/stm32g5xx_hal_conf.h`：仅 1 行改动，将 `USE_HAL_DMA_LINKEDLIST` 从 `0U` 开启为 `1U`，解锁 GPDMA 链表循环乒乓模式。
- `application/main.c`：无条件调用 `mx_basic_stdio_init()` 绑定 `USART2` VCP（`PA2`，115200 8N1），确保开箱即输出 `Teleplot` 实时波形。
- `application/example.c`：
  - 将 `ADC1` 升级为 `TIM8_TRGO`（精准 `1.000 kHz`）硬件触发的 3 通道规则扫描（`Rank 1: PA0/A0`、`Rank 2: VREFINT`、`Rank 3: TEMPSENSOR`）；
  - 将 `GPDMA1_CH1` 升级为自回环链表节点 `HAL_DMA_SetConfigPeriphLinkedListCircularXfer()`（8 字节对齐 `non_cacheable_area`），配合 `HAL_ADC_REG_StartConv_DMA()` 自动打开 `ADC1_CFGR1.DMNGT = 11`（`DMA_UNLIMITED`）与 `HT/TC` 双半区乒乓回调；
  - 集成 `HAL_ADC_Start()` → `HAL_ADC_Calibrate()` → 读回 `CALFACT_S/D`、只读审计 `VREFBUF->CSR`（防止默认 `SB21=ON` 短路 3.3 V）、片上数字温度传感器 `DTS` 实时对照，以及 `Teleplot`（`>vdda_mv` / `>pa0_mv` / `>temp_adc_c` / `>temp_dts_c`）四路串口曲线推送。
- `hal_adc_pingpong_g5_10.diff`：相对官方原始 `examples/hal/adc/trigger_timer_dma` 的完整 unified diff。

## 使用方法

1. 将本目录下 `application/` 覆盖复制到 `STM32G5-HAL2.0.0/examples/hal/adc/trigger_timer_dma/application/`，并将 `generated/hal/stm32g5xx_hal_conf.h` 覆盖复制到 `STM32G5-HAL2.0.0/examples/hal/adc/trigger_timer_dma/NUCLEO-G564RE/generated/hal/`（或在 SDK 根目录直接执行 `git apply hal_adc_pingpong_g5_10.diff`）。
2. 进入 `examples/hal/adc/trigger_timer_dma/NUCLEO-G564RE/cmake/` 执行构建：

```bash
cmake --preset debug_GCC_NUCLEO-G564RE
cmake --build --preset debug_GCC_NUCLEO-G564RE --clean-first
cmake --preset release_GCC_NUCLEO-G564RE
cmake --build --preset release_GCC_NUCLEO-G564RE --clean-first
```

## 零外接自检与 Teleplot 波形观察

- **零外接上电**：插上 `CN1` USB-C 线，打开 VS Code `Teleplot` 扩展（或 `VOFA+`），选择 STLINK-V3EC 串口（`115200 8N1`）：
  - 开机横幅打印 `hw_mask=0x0F (exp 0x0F) | math_ok=1 | dts_rdy=1`；
  - 自动绘制 4 条实时曲线（`vdda_mv` 约 `3300 mV`，`temp_adc_c` 与 `temp_dts_c` 随手指捂住主芯片同步缓慢攀升），每 ~1 s 附带一行 `ht/tc/ovr` 统计。
- **可选单线阶跃测试**：拿 1 根杜邦线将 `PA0 (CN8-1 / A0)` 交替轻触 `GND (CN6-6)` 与 `3V3 (CN6-4)`，在 `Teleplot` 上直接观察 `pa0_mv` 的 `0 mV ↔ 3300 mV` 干净方波阶跃。

## 本轮构建记录（GCC 14.3.1）

| 版本与预设 | Flash (`.text`) | RAM (`.data` / `.bss`) | 编译结果 |
|---|---|---|---|
| 官方基线 Debug | 24 800 B | 102 B / 2 144 B | 31/31，0 warn |
| 官方基线 Release | 11 824 B | 102 B / 2 144 B | 31/31，0 warn |
| `#10` 改写版 Debug | 35 856 B | 344 B / 2 240 B | 31/31，0 warn |
| `#10` 改写版 Release | 19 328 B | 340 B / 2 252 B | 31/31，0 warn |

> 当前已完成资料核对与 4 预设编译验证；实板与 `Teleplot` 实测曲线待接入 `NUCLEO-G564RE` 样板后补测。
