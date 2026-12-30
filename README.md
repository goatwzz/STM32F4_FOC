# STM32F4_FOC — 双电机 FOC 控制器、触觉力反馈与 FOC Studio 上位机

基于 **STM32F407VE** 的完整双轴无刷电机 FOC 软硬件开源工程，包含：**20 kHz 硬实时电流闭环固件、非对称双向力反馈与多模式触觉旋钮引擎、PyQt5 实时示波器上位机（FOC Studio）、立创 EDA PCB 工程、SolidWorks 3D 结构件** 以及 **15 项全自动离线回归验证套件**。

> 预编译固件（`.elf`/`.bin`）与 Windows 单文件上位机 `FOC_Studio.exe` 请直接前往本仓库 **[Releases](../../releases)** 下载。
>
> **核心技术文档**：
> - **[硬件选型、电气规格与电源分配说明 (docs/HARDWARE_SELECTION.md)](docs/HARDWARE_SELECTION.md)** — 完整 BOM 选型、L6234 驱动能力、Power Tree 电源树、电机适配范围与无线串口调参指南
> - **[软件分层架构与实时控制框图 (docs/SOFTWARE_ARCHITECTURE.md)](docs/SOFTWARE_ARCHITECTURE.md)** — 20 kHz / 1 kHz / 200 Hz 任务时序、串级闭环与触觉力反馈数据流

---

## 实机外观与上位机界面

| 双电机 FOC 驱动板与测试台实物 | FOC Studio 硬件启动页 |
| :---: | :---: |
| ![FOC驱动板实物](Hardware/Photos/FOC_V1.0_rig.jpg) | ![FOC Studio 启动页](docs/FOC_Studio_Splash.png) |

![FOC Studio 双轴实时联调示波器](docs/FOC_Studio.png)

---

## 核心特性

### 1. 硬实时双轴 FOC 闭环（STM32F407VE）
- **20 kHz d/q 电流环（50 µs 硬中断，实测约 9 µs）**：256 点线性插值 LUT `FOC_SinCos`、Clarke/Park 变换、梯形积分 PI、动态母线电压前馈补偿与电压矢量抗饱和、SVPWM 输出。
- **1 kHz 速度环 + 200 Hz 位置环**：串级三闭环，内置多阶谐波共振抑制与非对称加速度斜坡，低速平稳、高速低纹波。
- **全面硬件与运行保护**：过流、过速、电流跟踪误差、编码器/前台看门狗超时、母线电压（6.0–24.0 V）与双路 NTC 温度（95 °C）实时监控保护，支持一键停机复归与零位复用。

### 2. 触觉旋钮工作台与非对称双向力反馈（`foc_haptics.c`）
- **非对称双向力反馈（主从力缩放）**：
  - 空载随动（≤ 180 RPM）：双轴柔顺轻盈同步，无人工限速反刹；
  - 对侧受阻（真堵转门控）：自动判别主手端与受阻端——**手拧端叠加 3.2× 强阻挡墙（最高 320 mA）**，**受阻端温柔封顶 100 mA**，不较劲、松手不猛弹，双向完全通用。
- **多模式软件定义旋钮**：三档机械定位（±60° / 180 mA）、单向齿轮棘轮、纯弹簧、0–100% 无级阻尼弹簧（0.65 ms 低延迟速度阻尼，零自激振荡）、自由拨盘、惯性滑行、PID 精密双轴绝对复位（±0.06° 到位自动停机）。

### 3. FOC Studio 桌面上位机（PyQt5）
- **点击确认进入**的实物全息扫描启动页（点击左上角 Logo 可随时重播）。
- **实时多通道示波器**：30 FPS 节流 + 像素级降采样，支持位置 / 转速 / 实测 `Iq` 波形、滚轮缩放、冻结波形与 CSV 实时导出。
- **实时状态遥测**：顶部响应式显示 `VBUS` 母线电压与双路 `NTC1 / NTC2` 温度，侧边栏仅选模式不误启动，支持回车执行目标值。

---

## 硬件配置一览

| 模块 | 规格 / 型号 |
| :--- | :--- |
| 主控 MCU | STM32F407VET6 (Cortex-M4 @ 168 MHz, FPU) |
| 功率驱动 | 双路 L6234 三相无刷驱动桥（TIM1 / TIM8 互补 PWM） |
| 电流采样 | INA240A2 高精度相电流检测（ADC1 / ADC2 注入通道） |
| 角度传感 | 双路 MT6816 14-bit 磁编码器（SPI1 / SPI2） |
| 电压与测温 | 母线分压 + 双路 NTC 热敏电阻（ADC3 连续 EMA 采样） |
| 板载交互 | 1.14 寸 ST7789 LCD、编码旋钮、WS2812 RGB、蜂鸣器、W25Q32 Flash |
| 通信接口 | UART1 115200 bps（64B 无锁 SPSC 队列 + CRC16 二进制协议） |

---

## 工程目录结构

```text
STM32F4_FOC/
├── Core/
│   ├── Inc/ & Src/
│   │   ├── foc_config.h          # 电机参数、PI 增益与保护阈值统一入口
│   │   ├── foc_math.c            # LUT SinCos / Clarke / Park / SVPWM
│   │   ├── torque_control.c      # 20kHz 电流环 / 1kHz 速度环 / 200Hz 位置环 / 保护状态机
│   │   ├── foc_haptics.c         # 零 HAL 依赖触觉与非对称双向力反馈引擎
│   │   ├── foc_trial.c / trace.c # 64B 无锁串口协议与 20kHz 电流追踪缓冲
│   │   └── board_demo.c          # 板级主循环、ADC3 温压、MT6816、LCD/RGB/遥测
├── Hardware/
│   ├── PCB/                      # 立创 EDA 专业版工程 (.epro)、原理图 PDF、网表
│   ├── CAD/                      # SolidWorks 3D 结构件（电池仓、电机转接固定座）
│   └── Photos/                   # 实机高清照片
├── tools/
│   ├── foc_console.py            # FOC Studio 主窗口与模式控制
│   ├── foc_widgets.py            # 暗色主题、实物启动页、自绘表盘与示波器
│   ├── demo_link.py              # 串口收发、心跳遥测与原点持久化
│   ├── verify_foc.py             # 15 项全自动回归验证入口
│   └── build_foc.ps1 / build_console.ps1
├── tests/                        # 宿主 C 仿真测试 (test_foc.c) 与 4×PyQt5 UI 自动化测试
├── docs/
│   ├── HARDWARE_SELECTION.md     # 完整硬件选型、驱动能力、电源树与电机适配说明
│   ├── SOFTWARE_ARCHITECTURE.md  # 完整软件分层架构、实时中断时序与数据流框图
│   └── FOC_STUDIO.md             # 上位机使用与联调说明
├── Drivers/ & cmake/             # STM32F4 HAL 与 CMake 工具链配置
└── CMakeLists.txt / FOC_V1.0.ioc # CMake 与 STM32CubeMX 工程文件
```

> 详细软件分层与实时调度框图请阅读：**[docs/SOFTWARE_ARCHITECTURE.md](docs/SOFTWARE_ARCHITECTURE.md)**

---

## 快速构建与验证

### 1. 编译固件（ARM GCC + CMake）
```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File tools/build_foc.ps1 -Preset DAPLinkDebug
powershell -NoProfile -ExecutionPolicy Bypass -File tools/build_foc.ps1 -Preset DAPLinkRelease
```

### 2. 运行 15 项全量回归（宿主仿真 + UI 自动化 + 固件零警告编译）
```powershell
python tools/verify_foc.py
```

### 3. 运行或打包 FOC Studio 上位机
```powershell
# 源码运行
python tools/live_console.py

# 打包为单文件 desktop/FOC_Studio.exe
powershell -NoProfile -ExecutionPolicy Bypass -File tools/build_console.ps1
```

---

## 开源许可与致谢
- 速度与 d/q 电流 PI 梯形积分参考 [SimpleFOC](https://github.com/simplefoc/Arduino-FOC)（[MIT License](docs/SimpleFOC-LICENSE.txt)）。
- 上电默认关闭功率桥输出；实机调试前请确认供电电压与编码器接线正常。
