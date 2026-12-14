# STM32G5-Tutorial

公众号「JonTan 嵌入式实验室」STM32G5 系列（`#02` 起）的配套代码与资料。

- **主线板卡**：`NUCLEO-G564RE`（PCB `MB2067` Rev B02，`STM32G564RET3`，LQFP64）
- **软件基线**：`STM32G5-HAL2.0.0`、`STM32CubeMX2`、`arm-none-eabi-gcc 14.3.1`、`CMake` + `Ninja`

## 使用方式

本仓库包含两类工程，请按对应 `G5-NN/README.md` 操作：

- **官方例程改写篇**（含 `*.diff`，如 `G5-02`～`G5-04`、`G5-06`、`G5-08`～`G5-10`）：
  1. 从 ST 官方获取 `STM32G5-HAL2.0.0` 并解压到独立目录（保持原有目录层级）。
  2. 按对应 `G5-NN/README.md` 将改写文件覆写回官方例程对应路径（或在 SDK 根目录执行 `git apply *.diff`）。
  3. 在官方例程的 `NUCLEO-G564RE/cmake` 目录执行：
     ```bash
     cmake --preset debug_GCC_NUCLEO-G564RE
     cmake --build --preset debug_GCC_NUCLEO-G564RE --clean-first
     ```
     （Release 构建将 `debug` 替换为 `release`。）
- **独立 CubeMX2 分层工程篇**（含 `*.ioc2` + `app/`，如 `G5-05`、`G5-07`）：
  1. 将该目录下的 `.ioc2` 与 `app/` 复制到干净工作目录。
  2. 按该目录 `README.md` 中的 `cube mx ide-project generate` 命令生成独立 CMake 工程，再执行上述 `cmake --preset` / `cmake --build` 双预设构建。

每个目录仅提供改动/新增源码、相对官方例程的 `diff` 与使用说明，不含 ST 完整 SDK。ELF/map 等构建产物含本机路径信息，已从仓库排除，请按上述步骤自行构建。

每篇实际验证状态（资料核对 / 构建通过 / 实板通过 / 读者复现），以对应文章开头的「本篇状态」为准。

## 目录

| 目录 | 篇目 |
|---|---|
| [G5-02](G5-02/) | 零基础起步：CubeMX2 + VS Code 环境搭建，点亮 NUCLEO-G564RE 第一颗灯 |
| [G5-03](G5-03/) | GPIO 底层与 EXTI 按键中断：从 PG3 推挽输出追到 PC13 中断回调 |
| [G5-04](G5-04/) | 280 MHz 时钟树与非阻塞节拍：PLL、ART 缓存与 SysTick 干掉 HAL_Delay |
| [G5-05](G5-05/) | 脱离官方例程 + 串口日志：用 CubeMX2 建分层工程，打通 USART2 printf |
| [G5-06](G5-06/) | 串口收命令与空闲线循环 DMA：环形缓冲、ORE 恢复与标准收包范式 |
| [G5-07](G5-07/) | 【项目一】按键与串口双控状态机控制器 |
| [G5-08](G5-08/) | 定时器核心：TIM6 精确时基、PWM 预装载与高级定时器 TIM8 互补死区 |
| [G5-09](G5-09/) | 输入捕获与低功耗脉冲计数：一根杜邦线测频率占空比 + LPTIM 边界 |
| [G5-10](G5-10/) | 5 MSPS 高速 ADC 与 GPDMA 乒乓采集：校准、VREFBUF、DTS 与定时触发 |
| [G5-11](G5-11/) | 8 通道 DAC 与 OPAMP 互联：OPAMP3 跟随输出 DAC6（PB1）与 PGA 实测 |
| [G5-12](G5-12/) | 20 ns 超快比较器 COMP：零接线测翻转点、迟滞窗口与硬件过流保护 |

## 许可

改写自 ST 官方例程的文件保留 ST 原版权声明，遵循文件头及 ST 软件包许可证。芯片手册内容版权归 STMicroelectronics 所有。
