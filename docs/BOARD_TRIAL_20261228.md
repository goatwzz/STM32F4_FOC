# 2026-12-28 双轴实测及烧录记录

## VS Code

用户配置 profiles/-63442e7a/keybindings.json 把 F8 映射到 Flash DAPLink OpenOCD。仅在使用该用户配置时生效。项目的 [.vscode/tasks.json](../.vscode/tasks.json) 依次执行 Configure Debug、Build Debug，再用 xPack OpenOCD、cmsis-dap.cfg、stm32f4x.cfg、SWD 100 kHz 对 build/DAPLinkDebug/FOC_V1.0.elf 执行 program、verify、reset、exit。

F5 启动 [.vscode/launch.json](../.vscode/launch.json) 的 Cortex-Debug。预任务 Build Debug。配置了 loadFiles，postLaunchCommands 又显式执行 monitor reset halt、load、monitor reset halt，可能重复加载。runToEntryPoint 为 main。退出调试时 postDebugTask 执行 Reset Run DAPLink OpenOCD。本轮未改快捷键或 VS Code 配置。

## 板上版本与恢复

原板 512 KiB [备份](../backups/board_before_trial_20261228.bin)。一次写入中断，重连后读回前 17426 字节匹配，剩余区已擦除，补写后校验成功。之后使用 cmsis-dap quirk enable 和 adapter speed 500 直接烧录并校验。尚未隔离 USB 故障根因。

最终 [Debug ELF](../backups/board_trial_c443c98f.elf) SHA256 为 C443C98F3DE888FC7EE3F5E4D2B3585DE94777F7923B046B9AB02679ECCEE34A。中间版与最终版均报告 foc-trial-20261228，按文件时间和哈希区分。最终参数为电流 P/I 0.10、250，速度 P/I 0.0144、0.015，速度滤波 5 ms，速度周期 2 ms，位置 P 12，位置周期 10 ms。未改电流及超时门限。已在整屏清零和绘制字符串之间减少编码器等待。

## COM24 实机

[首次 10 mA](measurements/trial_20261228_161521_136989.txt) 标定通过后编码器超时停机。另有两轮在启动前因编码器读取未通过而拒绝，见 [M2](measurements/trial_20261228_162118_486984.txt) 和 [M1](measurements/trial_20261228_162433_852832.txt)。不能从现有数据根除或判定偶发读数异常。初版 [35 RPM](measurements/trial_20261228_162049_783068.txt) 快速估速误差 RMS 12.30、14.47 RPM。各版滤波和时序不同，不能直接据此推断机械波动降低比例。

下表为最终固件，两轴每轮各 512 帧完整快速记录，均正常停止。位置误差为目标减末帧读数，保持状态以 UI 码 7 判定。

|试验|M1|M2|
|---|---:|---:|
|[10 mA，0.5 s](measurements/trial_20261228_162558_772886.json) Iq 误差 RMS|2.05 mA|2.07 mA|
|[35 RPM，5 s](measurements/trial_20261228_162614_840097.json) 末约 1.02 s 估速均值|35.10 RPM|34.83 RPM|
|同窗口估速误差 RMS|7.37 RPM|7.91 RPM|
|[+90°，4.5 s](measurements/trial_20261228_162630_475486.json) 已保持|−0.24°|−0.24°|
|[−90°，4.5 s](measurements/trial_20261228_162645_811812.json) 已保持|−0.45°|−0.79°|

35 RPM 试验从第 11 条 RUN 至最后一条按累计位置和 ADC 计数折算平均 34.01、34.03 RPM。短时估速仍有波动。数据来自板载传感器，未独立测量轴速、母线电压或电流。位置试验为相对位移，不代表其他负载、角度或大范围长期稳定性。停止时界面为位置页，下一次按键启动沿用原始 360° 目标。
