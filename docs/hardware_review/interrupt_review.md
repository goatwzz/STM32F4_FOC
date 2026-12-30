# 控制中断与启动检查

仅做主机故障注入，Core 未修改。使用 tests/run_host_tests.ps1 的 gcc 参数，分别将 tests/test_foc.c 替换为本目录下的测试入口。保留 -Itests。两个入口各自包含原测试夹具，独立编译。

## 标定切换与故障中断

check_bridge.c 使用原始 mock。两个编码器样本发布后，在下一次读取 PRIMASK 时模拟 900 mA 过流。注入函数断言当时状态已为过流且两使能均低。随后恢复前台并执行一次 1 ms 检查。位 0 表示 PD15，位 1 表示 PC4。

|模拟时刻|路径|原代码 EN 掩码|临时补丁后|
|---|---|---|---|
|150 ms|切换到第二桥|1|0|
|300 ms|同时使能|3|0|
|152 ms|无响应后进入路由诊断|1|0|

三次最终状态均为过流。torque_control.c 的 Disable 会撤销使能，但前台在调用 Align 后、拿到锁前可被抢占。恢复后没有再次确认状态。故障状态下 Tick1ms 不再按运行状态检查，不能依赖下一次 Tick 自动关断。bridge_guard.diff 在两处持锁后复查状态，仅针对这条路径，临时副本通过原 8412 项断言。未烧录，未验证实际引脚。

## PWM 启动失败

fail_pwm.c 需要把 -include 指向 tests/foc_hal_mock.h 的临时副本，将 HAL_TIM_PWM_Start 函数体换成以下内容。

    extern unsigned failed;
    (void)t;
    if (channel == TIM_CHANNEL_2) { failed++; return HAL_ERROR; }
    return HAL_OK;

强制第二通道启动失败一次，假设 CH4 触发和采样自检通过，由测试设置采样就绪。闭环接受启动，开环也接受启动，两次 EN 掩码均为 2。未模拟整块板的 ADC 和 UI。open_loop_motor.c 的初始化遇错只停机退出循环，board_demo.c 无法获知失败。建议将六通道启动结果作为独立的启动条件，失败保持禁止使能，完整重新初始化成功后才能恢复。上述补丁未覆盖本项。

## 其他静态检查

foc_math.c 的 Clarke/Park 和逆变换符号匹配，零序注入保持未削顶时的线电压差。方向由标定扫角确定，电角度和 Iq 命令均应用方向。速度与位置以编码器坐标为准。ADC 共享 IRQ 优先级 0，USART1 为 3，SysTick 为 15，两个 DMA Stream0 同为 0。现有 ADC 计时从进入中断开始，无法测量进入前等待时间。实际采样稳定窗口和最坏响应延时仍待实测。两项故障注入都不能证明正常运行中的低速波动起因。
