# FOC V1.0 硬件与驱动核对

依据 Hardware 内 2026-12-28 导出的 EPRO、两份 TEL 和两份 PDF，以及当前 Core 和 FOC_V1.0.ioc。检查范围为设计网络及静态代码。没有贴片生产记录、实际线束或示波器波形，不能据此认定已装板参数或铜箔导通。未改固件。

## 优先核实物料

|位置|原理图标值|工程料号属性|判断与验证|
|---|---|---|---|
|C44、C45，U11 第49、73脚 VCAP1/2|各 2.2 µF|0603CG200J500NT，C91702，20 pF|优先核对实际贴片清单。两者相差 110000 倍，不能按该料号直接下单。|
|R16，U12 MT3608 反馈上臂|200 kΩ|52.3 kΩ|R20 为 10 kΩ，反馈倍率将从 21 变为 6.23。核实装料和 VGS 实测电压后再判断电流 PI 的 12 V 假设。|
|R19，U12 使能上拉|100 kΩ|10 kΩ|核对使能上拉，不参与上述分压。|
|R18、R21，U13 降压反馈|52.3 kΩ、10 kΩ|62 kΩ、12 kΩ|两组分压比接近，仍应统一物料属性并核实 5 V。|
|R40，PC0 电池采样上臂|10 kΩ|11 kΩ|R42 为 1 kΩ。board_demo.c 中倍率 11 符合图纸。若装了 11 kΩ，实际倍率 12，显示约低 8.33%。|

优先查实际贴片 BOM 或领料记录。必要时断电放电后隔离器件测量，在路读数可能受并联支路影响。上述冲突不等同实物故障。VCCBAT 经 U13 得到 5 V，U12 从 5 V 升压产生驱动电源 VGS。PC0 测量 VCCBAT，不能用其代替 VGS。U4、U15 分别提供数字和模拟 3.3 V。

## 电机信号链

|逻辑轴|板上网络及桥|CH1/2/3 对应桥输入|使能|ADC 物理顺序|送入 Clarke 的 A/B|编码器软件绑定|
|---|---|---|---|---|---|---|
|M1|M2，U9，CN5|TIM1 PE9/11/13 → IN1/2/3|PC4|ADC2 PA2/PA3|+PA2、−PA3|SPI1 CN1|
|M2|M1，U3，CN3|TIM8 PC6/7/8 → IN2/1/3|PD15|ADC1 PA0/PA1|−PA1、+PA0|SPI2 CN4|

正负号指扣除各自零偏后乘的符号。L6234 PowerSO20 的 7/4/14 脚为 IN1/2/3，6/5/15 脚为 OUT1/2/3。U5、U6 的 IN+ 在驱动侧，U7、U2 的 IN+ 在电机侧。四只采样电阻 R31/R8/R9/R10 均 10 mΩ，INA240A2 增益 50，REF 分别接数字 3.3 V 和 AGND。按 3.320 V 参考，约 1.622 mA/码，100 mA 约 62 码。board_demo.c 的整数换算向零截断到 mA。实际增益仍需基准电流及 VREF+ 实测。

保留 foc_config.h 的 ADC_GROUP、ENABLE_INDEX、CURRENT_SWAP_AB 和符号。motor_pwm.h 按通道顺序写入，foc_current_sense.h 补偿 TIM8 相序。与 docs/CONFIRMED_MAPPING_FIX.md 的独立激励结果一致。软件把 CN1 编码器配 CN5 电机，CN4 配 CN3，线束机械归属须现场确认。

## 接线与时序

主板 CN1/CN4 第 1 至 6 脚为 3V3、CS、SCK、MISO、MOSI、GND。子板 CN1 顺序相反，按脚号须 1→6、2→5、3→4、4→3、5→2、6→1。断电用通断档确认，不能单看插头外观。MT6816 使用 SPI 模式 3，两路 10.5 MHz，周期约 95 ns，满足手册 64 ns 最小周期。代码读取 03/04、偶校验、磁场标志和 05 状态。未实测 CS 间隔及信号质量。

main.c 使用 HSI 16 MHz 经 PLL 得 168 MHz。图中 X2 为 8 MHz，ioc 与 stm32f4xx_hal_conf.h 为 25 MHz。切换 HSE 前同步修改并重算 PLL。TIM1/8 中心对齐 ARR 4199，约 20.005 kHz。board_demo.c 设 CCR4=4000，ADC2 由 TIM1_CC4 触发，ADC1 由 TIM8_CC4 触发。ADC 时钟 21 MHz，两路顺序采样按每路 15+12 周期估算共 2.57 µs。两相有约 1.29 µs 时间差。需实测 PWM 边沿、放大器输出稳定窗口及中断耗时，不能由静态配置判定噪声来源。

PC1/2 的 NTC 为 10 kΩ、B25/50=3380 K，与温度公式一致。上拉来自 VCC3V3，ADC 参考来自 AVCC3V3，公式假设两者相等。ADC3 电池、温度路径用于显示，未见相应停机判据。使能网只连接 MCU 与各桥三只 EN，未见外置下拉。main.c 初始化写低，motor_safety.h 异常时关闭两桥。复位至 GPIO 初始化这一段应测量 EN 电平。

SPI3 PC10/11/12 共享 LCD 与 Flash，PA15 和 PE0 独立片选。PD0/1 控制 LCD，PB0 背光。PA9/10 接 CH340N，PB10/11 接 H1，PA11/12 接 CAN 收发器。PD9/10/11 为旋钮和按键，PD8 蜂鸣器，PB6 串联 RGB 灯，PD4 用户灯。这里只核对引脚，未验证所有设备协议及总线负载。

## 数据文件

- U11.csv 含 100 个封装脚、网络、CubeMX 信号和其他连接点。空白网络表示 TEL 未列连接。
- FOC_nets.csv 有 525 条，517 条按位号和脚号与 PCB 相同。CN3/CN5/U20 的 8 条按独立 PAD 网络匹配，末列为 PCB 对象 ID。主板两个电机端子按 PCB 坐标 X 从小到大分别为 OUT2/1/3 和 OUT3/2/1，不能按相同左右顺序接线。
- MT6816_nets.csv 有 21 条，全部按位号和脚号匹配。网络匹配不代替 DRC。
- 两份 parts.csv 是 EPRO 器件库属性与原理图实例属性合并后按位号去重的清单，不能直接用作生产 BOM。空字段请查 PDF。

参考 [STM32F407](https://www.st.com/resource/en/datasheet/stm32f407ve.pdf)、[L6234](https://www.st.com/resource/en/datasheet/l6234.pdf)、[INA240](https://www.ti.com/lit/ds/symlink/ina240.pdf)、[MT6816 Rev 2.1](https://jht-tech.com/static/upload/file/20221220/1671515893168539.pdf)、[C91702](https://www.lcsc.com/fr/product-detail/C91702.html)。
