<div align="center">

# Mobile-Targeting-System（移动打靶系统）

**基于 STM32F407ZGT6 + FreeRTOS 的移动打靶控制系统**  
三层软件解耦架构 · 底盘编码器前馈 + 视觉 PID 复合控制 · 自制扩展底板 PCB

[![MCU](https://img.shields.io/badge/MCU-STM32F407ZGT6-03234B?style=flat-square&logo=stmicroelectronics&logoColor=white)](#硬件设计与源文件)
[![RTOS](https://img.shields.io/badge/RTOS-FreeRTOS-2E7D32?style=flat-square)](#3-freertos-任务调度与同步机制)
[![Build](https://img.shields.io/badge/Build-CMake%20%2B%20Ninja-064F8C?style=flat-square&logo=cmake&logoColor=white)](#编译构建)
[![Hardware](https://img.shields.io/badge/PCB-EasyEDA%20Pro-1E88E5?style=flat-square)](Hardware/Mobile_Targeting_System_PCB.eprj2)
[![License](https://img.shields.io/badge/License-MIT-F59E0B?style=flat-square)](LICENSE)

[实物与演示](#实物与演示) · [硬件设计](#硬件设计与源文件) · [系统架构](#系统架构) · [核心算法](#核心技术亮点) · [工程目录](#工程目录结构) · [编译构建](#编译构建)

</div>

---

系统使用 **STM32CubeMX + CMake + CLion** 构建，由双编码器直流底盘、12 路灰度循迹阵列、K230 视觉模块与双轴闭环步进激光云台组成，围绕**三层软件解耦**、**前馈 + PID 运动控制**与**多任务实时调度**展开设计。

| 核心维度 | 关键指标 / 设计亮点 |
| :--- | :--- |
| **控制周期与安全** | 云台 `10 ms` / 底盘 `20 ms` 严格 `osDelayUntil` 等周期调度；`35 ms` 视觉帧超时保护；双轴软限位（`±800 / ±400 pulse`） |
| **运动控制策略** | 编码器差分一阶低通前馈 + 分段位置式 PI（带死区停机、输出限幅与积分抗饱和），解决高速移动跟踪滞后 |
| **软件工程架构** | `App → Middleware → Driver → HAL` 严格单向依赖，全工程仅 `task_init.c` 接触外设句柄，业务层零硬件耦合 |
| **通信与并发安全** | 无锁 SPSC 环形缓冲（位掩码 + `__DMB()`）+ `UART DMA` 异常自恢复 + 基于 `BASEPRI` 的 RTOS 临界区封装 |

---

## 实物与演示

<table>
  <tr>
    <td align="center" width="50%">
      <img src="assets/hardware_overview.jpg" alt="移动打靶系统整车实物图" width="100%" />
      <br />
      <sub>整车与双轴步进云台实物</sub>
    </td>
    <td align="center" width="50%">
      <img src="assets/pcb_layout.jpg" alt="配套扩展板 PCB 实物图" width="100%" />
      <br />
      <sub>自制扩展底板 PCB 实物</sub>
    </td>
  </tr>
</table>

### 运行效果对比演示（低速纯 PID vs 提速前馈 + PID）

| 控制策略 | 运行工况 | 效果说明 |
| :--- | :--- | :--- |
| **纯 PID 闭环** | 低速移动 | 底盘低速运行时，仅依赖 K230 视觉误差反馈即可完成稳定跟踪打靶 |
| **前馈 + PID 复合控制** | **提速移动** | 底盘明显提速后，受视觉帧率与响应滞后影响，纯 PID 难以跟上；叠加底盘编码器差分前馈补偿后，高速移动下依然能够稳定锁靶 |

**1. 低速移动：纯 PID 闭环跟踪演示**

https://github.com/user-attachments/assets/ccf23a87-a833-4abf-bcab-f30c7604bc41

**2. 提速移动：前馈补偿 + PID 复合控制演示**

https://github.com/user-attachments/assets/341cd09c-457c-4a21-be21-5c7646c10701

---

## 硬件设计与源文件

> [!TIP]
> 完整嘉立创 EDA 专业版工程源文件已开源：[`Hardware/Mobile_Targeting_System_PCB.eprj2`](Hardware/Mobile_Targeting_System_PCB.eprj2)（可直接导入嘉立创 EDA 专业版查看原理图、PCB 与 BOM）。

### 1. 扩展底板原理图（Schematic）

<p align="center">
  <img src="assets/schematic.png" alt="移动打靶系统扩展底板原理图" width="100%" />
  <br />
  <sub>基于 FK407M2-ZGT6 核心板的扩展底板原理图（支持 12V 输入分压检测、双开关电源管理、双路 TB6612 电机驱动、双轴步进接口、K230 视觉串口、12 路灰度阵列与 OLED/VOFA 调试口）</sub>
</p>

### 2. PCB 2D 布局与布线（Top Layer）

<p align="center">
  <img src="assets/pcb_2d.png" alt="移动打靶系统 PCB 2D 布局图" width="72%" />
  <br />
  <sub>扩展底板 PCB 布局与布线（大电流电机电源与逻辑供电分区布局，集成独立总开关与电机开关）</sub>
</p>

<details>
<summary><b>硬件外设与引脚映射速查（点击展开）</b></summary>

| 模块 / 功能 | 使用外设 | 对应引脚 | 说明 |
| :--- | :--- | :--- | :--- |
| K230 视觉通信 | `UART4` | `PC10 (TX)` / `PA1 (RX)` | 115200，12 字节自定义帧（`AA AA 06 ... 55 55`） |
| 步进云台 X 轴 | `UART5` | `PC12 (TX)` / `PD2 (RX)` | 16 细分（3200 pulse/rev），软限位 ±800 |
| 步进云台 Y 轴 | `USART2` | `PD5 (TX)` / `PD6 (RX)` | 16 细分（3200 pulse/rev），软限位 ±400 |
| VOFA 调参串口 | `USART3` | `PB10 (TX)` / `PB11 (RX)` | 115200，支持波形上报与指令收发 |
| 左右电机 PWM | `TIM4` | `PD12 (CH1)` / `PD13 (CH2)` | 驱动 TB6612 + MG513X 直流减速电机 |
| 电机方向控制 | `GPIO` | `PE7 / PE8`（左）、`PE9 / PE10`（右） | 方向已在绑定层统一修正 |
| 左右轮编码器 | `TIM2` / `TIM3` | `PA15 / PB3`（左）、`PB4 / PB5`（右） | 32 位 / 16 位编码器接口模式 |
| 12 路灰度阵列 | `GPIO` | `PG0, PG1, PG5~PG14` | 对称加权输出归一化偏航偏差 |
| OLED 显示屏 | `I2C2` | `PF0 (SDA)` / `PF1 (SCL)` | 400 kHz，显示电压与系统状态 |
| 按键与外设输出 | `GPIO` | `PG2~PG4`（按键）、`PF10~PF12`（LED）、`PE2/PE3`（激光/蜂鸣器） | 按键低电平有效，继电器高电平有效 |
| 电池电压检测 | `ADC1` | `PA2 (IN2)` | 分压采样（恢复系数 10） |

</details>

---

## 系统架构

### 1. 硬件组成与通信链路

```mermaid
flowchart LR
    K230["K230 视觉模块<br/>(UART4 自定义帧)"] -->|偏差数据| MCU["STM32F407ZGT6<br/>(FreeRTOS)"]
    Gray["12 路灰度阵列<br/>(PG0~PG14)"] -->|循迹状态| MCU
    Enc["左右编码器<br/>(TIM2 / TIM3)"] -->|速度与位移反馈| MCU
    MCU -->|TIM4 PWM + TB6612| Chassis["双直流电机底盘<br/>(MG513X)"]
    MCU -->|UART5 / USART2| Gimbal["双轴闭环步进云台<br/>(X/Y 轴 + 激光)"]
    MCU -->|I2C2 / USART3| UI["OLED 状态显示<br/>VOFA 波形调参"]
```

### 2. 软件三层解耦设计

参考嵌入式与车规工程分层思路，所有手写代码收敛在 `User/` 下，采用严格的单向依赖：

```text
App（应用任务层） → Middleware（设备、协议与控制算法） → Driver（外设最小抽象） → STM32 HAL
```

> [!NOTE]
> **唯一装配入口，业务零硬件依赖**：全工程仅有 `task_init.c` 接触 STM32 外设句柄（`UART / I2C / TIM / ADC / GPIO`），通过依赖注入完成全部模块与任务初始化；上层业务任务（底盘、云台、OLED、按键、指示）不直接引入任何硬件外设头文件。

* **无锁 SPSC 缓冲与串口错误自恢复**：`drv_uart` 实现 `ReceiveToIdle_DMA` 与 `HAL_UART_ErrorCallback`（自动清除 `ORE/FE/NE/PE` 错误并重启 DMA，防止电机干扰导致通信卡死）；视觉接收链路采用 2 的幂次位掩码 + 2 段 `memcpy` + `__DMB()` 内存屏障的无锁环形缓冲 `ring_buffer`。
* **RTOS 规范并发与消息队列解耦**：按键与底盘任务间通过 FreeRTOS `osMessageQueue`（`task_chassis_post_cmd`）异步解耦，临界区统一使用基于 `BASEPRI` 的 FreeRTOS 感知封装（`rtos_critical.h`），串口归属由 `mod_uart_guard` 登记防冲突。

---

## 核心技术亮点

### 1. 云台双轴前馈 + PID 复合闭环（`task_gimbal` + `feedforward`）

```mermaid
flowchart LR
    Enc["底盘编码器差分位移"] --> FF["一阶低通前馈补偿器<br/>(feedforward.c)"]
    K230["K230 视觉帧<br/>(Δx, Δy, timestamp)"] --> Watchdog{"帧超时检测<br/>(> 35 ms 停机)"}
    Watchdog -->|有效| PID["分段控制<br/>死区 / 小误差 P / 大误差 PI"]
    FF -->|X 轴前馈叠加| Sum(("+"))
    PID --> Sum
    Sum --> Limit["输出限幅 & 软件限位<br/>(X: ±800 / Y: ±400 pulse)"]
    Limit --> Stepper["双轴闭环步进云台<br/>(10 ms osDelayUntil)"]
```

* **独立前馈补偿模块**：在 `Middleware/Algorithm/feedforward.c` 中封装了一阶低通平滑前馈补偿器；直线移动打靶时实时读取底盘编码器差分位移，平滑滤波后叠加至云台 X 轴 PID 输出，有效抵消高速移动带来的视觉跟踪滞后。
* **分段控制与严格等周期调度**：任务主循环采用 `osDelayUntil` 保证 10 ms 严格绝对周期，包含误差死区停机、小误差区纯比例微调、大误差区位置式 PI（带输出限幅与积分抗饱和）。
* **工程安全保护**：内置双轴软件限位（X 轴 `±800 pulse`、Y 轴 `±400 pulse`）与基于视觉帧 `timestamp_ms` 时间戳的毫秒级超时保护（超过 35 ms 无新帧自动停机）。

### 2. 底盘状态机与多环闭环（`task_chassis`）
* 通过 FreeRTOS 命令队列消费按键事件，统一由状态迁移入口维护 `OFF / PREPARE / ON / STOP` 四态，支持**直线保持（位置外环 + 速度内环）**与 **12 路加权灰度循迹**两种运行模式，主循环采用 `osDelayUntil` 固定周期调度，并接入 VOFA 实时输出波形。

### 3. FreeRTOS 任务调度与同步机制

| 任务名 | 优先级 | 栈空间 | 职责与同步机制 |
| :--- | :---: | :---: | :--- |
| `InitTask` | `Realtime7` | 1 KB | 系统启动最高优先级，完成全部外设与模块绑定后释放初始化闸门 |
| `StepperTask` | `Realtime` | 4 KB | 10 ms 周期消费 K230 视觉帧，执行云台前馈 + PID 双轴闭环控制 |
| `DccTask` | `Realtime` | 2 KB | 20 ms 周期消费命令消息队列（`osMessageQueue`），维护底盘状态机与直线/循迹闭环 |
| `KeyTask` | `Low` | 512 B | 独立扫描按键并消抖，通过消息队列投递底盘命令并触发声光反馈 |
| `GpioTask` | `Low` | 512 B | 控制三色指示灯、蜂鸣器与激光继电器 |
| `OledTask` | `Low` | 512 B | 周期刷新电池电压、当前模式与底盘状态 |
| `TestTask` | `High` | 512 B | 预留的 VOFA 联调测试任务（正式运行默认挂起） |

---

## 工程目录结构

核心手写代码全部位于 `User/` 目录下，按**应用任务层 / 中间件层 / 底层驱动层**划分：

```text
Mobile-Targeting-System
├── assets/                       # 实物图、原理图、PCB 图与低速/高速对比演示视频
├── Hardware/                     # 硬件工程源文件
│   └── Mobile_Targeting_System_PCB.eprj2  # 自制扩展底板 PCB 源文件（嘉立创 EDA 专业版）
├── User/                         # 核心手写代码（三层解耦）
│   ├── App/                      # 应用任务层（task_init / chassis / gimbal / indicator / key / oled / test）
│   ├── Middleware/               # 中间件层
│   │   ├── Inc/ & Src/           #   外设模块与通信协议（电机、步进、灰度、K230、VOFA、OLED、串口守卫）
│   │   └── Algorithm/            #   算法与基础组件（PID、一阶低通前馈、无锁 SPSC 环形缓冲、RTOS 临界区）
│   └── Driver/                   # 底层驱动层（GPIO、PWM、编码器、UART、ADC、按键最小抽象）
├── Core/                         # CubeMX 生成的外设与 RTOS 初始化代码
├── Drivers/ & Middlewares/       # STM32 HAL 库与 FreeRTOS 源码
├── cmake/                        # 交叉编译工具链配置
├── CMakeLists.txt                # CMake 构建脚本
├── CMakePresets.json             # Debug / Release 预设
└── Mobile_Targeting_System.ioc
```

---

## 编译构建

开发环境：`CLion` + `STM32CubeCLT`（`arm-none-eabi-gcc` / `cmake` / `ninja`）+ `ST-LINK`

```bash
# 配置并编译 Debug 固件
cmake --preset Debug
cmake --build --preset Debug
```

编译产物位于 `build/Debug/Mobile_Targeting_System.elf`。
