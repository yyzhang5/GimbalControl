# GimbalControl

本仓库包含基于 TI C2000 F28379D 双核控制器的云台视觉跟踪固件。工程拆分为 CPU1 与 CPU2 两个 Code Composer Studio（CCS）项目，通过片上共享 RAM 协同工作。

## 工程组成

| 工程 | 主要职责 | 入口文件 |
|---|---|---|
| `BIT_SK_CCD_CPU1` | 云台电机控制与视觉跟踪。包含 M1、M2 两轴的电流、速度和位置控制，以及多种图像跟踪控制分支。 | `BIT_main_cpu1.c` |
| `BIT_SK_CCD_CPU2` | 串口接收目标数据，并将解析出的数据写入共享 RAM，供 CPU1 使用。 | `BIT_main_cpu2.c` |

基本数据流：

```text
外部目标数据 → CPU2 串口接收与解析 → 共享 RAM → CPU1 跟踪算法与电机控制 → 云台
```

CPU2 的串口接收处理位于 `source/A_Interrupts.c`；CPU1 的电机控制与跟踪中断处理主要位于 `User_source/A_Interrupts.c`，控制算法和配置分别见 `User_source/A_Functions.c` 与 `User_include/`。

## 使用与构建

1. 使用 CCS 分别导入 `BIT_SK_CCD_CPU1` 和 `BIT_SK_CCD_CPU2` 目录中的现有项目。
2. 检查 CCS 项目所需的 C2000 工具链、TI 库路径以及 `.ccxml` 目标配置是否适配本机环境和实际控制板。
3. 分别构建两个项目，并按双核调试配置加载到对应 CPU。CPU1 会配置 CPU2 使用的共享 RAM 区域；CPU2 在共享 RAM 就绪后继续运行。

具体烧录、启动和通信设置应结合所用控制板、外设接线及上位机数据格式确认；本 README 不替代硬件调试说明。

## 相关文档

- [`VisualServo_Readme.md`](VisualServo_Readme.md)：视觉跟踪控制方法及参数调试说明。