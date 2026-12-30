# STM32F407 双电机 FOC 软件架构文档

本文档完整描述 `FOC_V1.0` 工程在整理重构后的**软件分层架构、实时调度时序、双轴 FOC 与触觉控制数据流**以及核心源码模块职责。

---

## 1. 完整软件分层架构框图

```mermaid
flowchart TD
    subgraph L5["5. 桌面上位机与离线验证层 (PC / Python)"]
        UI["FOC Studio 桌面端\ntools/foc_console.py (主控与布局)\ntools/foc_widgets.py (自绘仪表/示波器/主题)"]
        LINK["串口协议与遥测层\ntools/demo_link.py\ntools/axis_feedback.py"]
        VER["15 项自动化回归套件\ntools/verify_foc.py\ntests/test_foc.c + 4×Qt UI测试"]
        UI <--> LINK
        VER -.->|"宿主仿真 & 固件编译校验"| L3
    end

    subgraph L4["4. 板级应用与人机交互层 (STM32 Foreground)"]
        DEMO["板级总控调度\nCore/Src/board_demo.c\n(主循环 / LCD / 旋钮 / 按键 / ADC3温压 / 遥测)"]
        TRIAL["串口命令解析器\nCore/Src/foc_trial.c\n(64B 无锁 SPSC 环形队列 + CRC16)"]
        MUI["LCD 渲染状态机\nCore/Src/motor_ui.c"]
        DEMO <--> TRIAL
        DEMO --> MUI
    end

    subgraph L3["3. FOC 实时控制与触觉引擎层 (STM32 Core Control)"]
        TC["FOC 三闭环与安全核心\nCore/Src/torque_control.c\n(20kHz 电流环 / 1kHz 速度环 / 200Hz 位置环\n谐波抑制 / 标定诊断 / 故障与温压保护)"]
        HAP["触觉与双向力反馈引擎\nCore/Src/foc_haptics.c\n(非对称双向力反馈 / 真堵转门控\n三档 / 棘轮 / 弹簧阻尼 / 滑行 / PID复位)"]
        MATH["FOC 数学底层\nCore/Src/foc_math.c\n(256点 LUT SinCos / Clarke / Park / SVPWM)"]
        OL["开环自检驱动\nCore/Src/open_loop_motor.c"]
        TRC["20kHz 冻结追踪缓冲\nCore/Src/foc_trace.c"]
        TC <--> HAP
        TC --> MATH
        TC --> TRC
    end

    subgraph L2["2. 外设驱动与安全抽象层 (BSP / HAL Drivers)"]
        DRV_PWM["PWM & 桥臂使能\nmotor_pwm.h / motor_enable.h / motor_safety.h"]
        DRV_SENS["传感与采集\nmt6816.c (SPI 14-bit 磁编)\nfoc_current_sense.h (INA240 电流)"]
        DRV_UI["外设显示与指示\nst7789.c (LCD) / ws2812.c (RGB)\nbuzzer.c / w25q32.c (Flash)"]
        HAL["STM32F4 HAL & 中断入口\nmain.c / stm32f4xx_it.c / stm32f4xx_hal_msp.c"]
    end

    subgraph L1["1. 硬件物理层 (STM32F407VE + 功率板)"]
        HW["TIM1/TIM8 互补PWM + L6234 功率桥\nADC1/ADC2 注入相电流 + ADC3 VBUS/2×NTC\nSPI1/SPI2 双 MT6816 + UART1 (115200)"]
    end

    LINK <==>|"UART1 二进制帧 + 5Hz/50Hz 遥测"| TRIAL
    DEMO --> TC
    DEMO --> OL
    TC --> DRV_PWM
    TC --> DRV_SENS
    MUI --> DRV_UI
    DEMO --> DRV_UI
    DRV_PWM --> HAL
    DRV_SENS --> HAL
    DRV_UI --> HAL
    HAL --> HW
```

---

## 2. 实时中断与多速率任务调度框图

```mermaid
flowchart LR
    subgraph ISR20K["20 kHz 硬实时中断 (50 us 周期, -O2)"]
        ADC_INJ["TIM1/TIM8 触发\nADC1/ADC2 注入采样\n(~9 us / 1500 cycles)"]
        FOC_CUR["TorqueControl_CurrentSample()\nLUT SinCos → Clarke/Park\nd/q 梯形PI + 动态母线前馈\n电压矢量抗饱和 → SVPWM"]
        ADC_INJ --> FOC_CUR
    end

    subgraph TICK1K["1 kHz 中断/时基 (1 ms)"]
        SYSTICK["SysTick_Handler()\nBoardDemo_Tick1ms()\nTorqueControl_Tick1ms()\n看门狗 / 死线监控"]
    end

    subgraph UART_ISR["异步中断 (零阻塞)"]
        UART_RX["USART1 RXNE/ORE 中断\nTrial_Byte() → 64B 无锁环形队列"]
        ADC3_IRQ["ADC3 转换完成/错误恢复\n8点 EMA → VBUS + NTC1/NTC2"]
    end

    subgraph MAIN_LOOP["主循环非阻塞调度 (BoardDemo_Process)"]
        ENC["MT6816 双轴编码器读取\n位置/速度/fast_velocity 更新"]
        OUTER["TorqueControl_Process()\n200 Hz 位置环 → 1 kHz 速度/触觉环\n调用 FOC_Haptics_ComputeLink/Knob\n过流/过速/跟踪/温压故障判定"]
        CMD["Trial_Process()\n指令校验与模式切换"]
        TELEM["LCD 局部刷新 + WS2812\nUART1 50Hz 实时流 / 5Hz 空闲心跳"]
        ENC --> OUTER --> CMD --> TELEM
    end

    FOC_CUR -.->|"更新 iq/id 实测与追踪"| OUTER
    OUTER -.->|"下发 iq_target (关中断保护)"| FOC_CUR
    ADC3_IRQ -.->|"TorqueControl_UpdateBusAndTemp()"| OUTER
    UART_RX -.->|"无锁 SPSC 读取"| CMD
```

---

## 3. 双向力反馈与触觉模式数据流

```mermaid
flowchart LR
    POS["双轴位置 pos[0..1]\n低延迟速度 fast_velocity[0..1]"] --> MODE{"运行模式"}

    MODE -->|"位置/速度/电流"| CASCADE["三闭环串级\n位置 200Hz (非对称斜坡)\n→ 速度 1kHz (谐波共振抑制)\n→ 电流 20kHz"]

    MODE -->|"旋钮工作台\nfoc_haptics.c"| KNOB["三档 (±60° 180mA)\n棘轮 (M1进齿 / M2锁止)\n纯弹簧 / 阻尼弹簧 (fast_velocity)\n惯性滑行 / PID 精密复位 (±0.06°)"]

    MODE -->|"双向力反馈\nfoc_haptics.c"| HAPTIC["角差 delta & 相对速度 relative\n→ 主动/受阻判别 link_wall_bias\n→ 对侧真堵转门控 blocked1/2"]
    HAPTIC -->|"空载随动 (<=180 RPM)"| FREE["双侧温柔跟踪 (<=100 mA)\n0 人工限速反刹"]
    HAPTIC -->|"对侧真实受阻"| ASYM["手拧端: 3.2× 强阻挡墙 (<=320 mA)\n受阻端: 温柔封顶 (<=100 mA)"]

    CASCADE --> IQ["iq_target[0..1]\n送入 20 kHz FOC 电流环"]
    KNOB --> IQ
    FREE --> IQ
    ASYM --> IQ
```

---

## 4. 核心目录与模块清单

| 层级 | 文件路径 | 职责说明 |
| :--- | :--- | :--- |
| **配置与数学** | `Core/Inc/foc_config.h` | 电机极对数、PI 增益、电流/速度/温压保护阈值单一配置入口 |
| **配置与数学** | `Core/Src/foc_math.c` | 256 点线性插值 `FOC_SinCos()`、Clarke/Park、SVPWM、角度差分 |
| **FOC 核心** | `Core/Src/torque_control.c` | 20 kHz 电流环、1 kHz 速度环、200 Hz 位置环、谐波抑制、标定与保护状态机 |
| **触觉引擎** | `Core/Src/foc_haptics.c` | 零 HAL 依赖的纯算法触觉模块：非对称双向力反馈、三档/棘轮/弹簧/阻尼/滑行/复位 |
| **通信与追踪** | `Core/Src/foc_trial.c` / `foc_trace.c` | 64 字节无锁 SPSC UART1 协议解析、CRC16 校验、20 kHz 电流冻结缓冲 |
| **板级调度** | `Core/Src/board_demo.c` / `motor_ui.c` | 主循环编排、ADC3 母线与双 NTC 采集、MT6816 采样、LCD/RGB/蜂鸣器与遥测 |
| **桌面通信** | `tools/demo_link.py` / `axis_feedback.py` | 串口收发、心跳与 `ntc:` 遥测解析、原点持久化、阻力与波形数据转换 |
| **桌面组件** | `tools/foc_widgets.py` | PyQt5 暗色主题样式、自绘 `Dial`、`AxisPanel`、`Scope`（30 FPS 节流+降采样） |
| **桌面主控** | `tools/foc_console.py` / `live_console.py` | `FOC Studio` 主窗口、仅选模式不误启动逻辑、双轴复位自动停机、CSV 导出 |
| **回归验证** | `tools/verify_foc.py` / `tests/test_foc.c` | 15 项自动化检查（主机仿真、4×Qt UI 自动化、Debug/Release 零警告构建） |
