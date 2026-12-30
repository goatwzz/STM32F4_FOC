# 旋钮工作台交付复核 · 2026-12-29

本轮修订了滑行接速和复位请求优先级。先前测试只检查终点，[旧版轨迹](measurements/knob_motion6/motion.csv)显示 M2 在切换后短暂反向。现在已在转动的轴达到 2.1 rad/s 时直接接速，从静止起推保留 12 ms 确认时间。复位等待回执期间禁用应用参数和子模式选择，停止可用。

|空载实板记录|方向|滑行帧数|复位末 15 帧双轴最大角误差|
|---|---|---:|---:|
|[试次 2](measurements/knob_motion7/motion.csv)|正|601|0.900°|
|试次 3|反|602|0.586°|
|[试次 10](measurements/knob_motion8/motion.csv)|正|601|0.936°|
|试次 11|反|601|0.868°|

每段由三档动作提供初速度，持续滑行约 12 秒，按约 50 Hz 遥测逐帧检查。两轴同向转速均处于 8～100 RPM，未发现中途反转或停转。复位按相对启动方向取模 360° 计算，累计圈数保留。该测试不覆盖采样间隔内的瞬时变化。

[上位机实板记录](measurements/knob_fx4/FOC_Logs/)覆盖七次档位指令、六种手感、阻尼 0%、100%、55%、复位及跨模式切换。试次 12 在自由拨盘模式停止心跳约 950 ms 后，板端回报 heartbeat，空闲、故障为零且标定有效。手动制停、棘轮反向阻力和弹簧恢复力在仿真中检查，未用测力计标定。LCD 实物未目视确认。

[软件验证](verification_results.json)通过，另执行了 tests/test_knob_ui.py、tests/test_console_layout.py 和 tests/test_recovery_ui.py。固件 ELF SHA256 为 E5EAA1F6CC0CC8D85FB4297E74587F4A9B2918E6E18CF1A19CB681C7245BAD2D。上位机 SHA256 为 0435C6C5A983E4A5E64EF73ECFC4F6E9D244D24610D96203C01459DCE32556D8。
