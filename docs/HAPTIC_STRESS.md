# 双轴压力测试

正式固件 SHA-256 为 5A07B1997ADDCBBB8CFE95F8A688BB3FEB646937686F4776FF674CD69D51FC3E，桌面程序为 4F156DE83DAD8613EF4945B0AEC96AAFFEC04BC1F6A62BE75724B5E02EB344BA。手动模式默认 100 秒，单向和双向默认反馈上限均为 100 mA。旋钮和端点使用同一 100 mA 上限。联调两轴从 75 RPM 起渐进制动。200 RPM 独立超速停机保持有效。

## 验证范围

2026-12-29 实板压力测试通过。205.97 秒记录 9957 帧，试次内最大间隔 24 ms，实测 Iq 峰值 85 mA。60 次换档最大末段偏差 1.5011° 以内，50 次切换、3 次心跳中断均符合预期。最后 100 秒空载记录 4980 帧，跨度 99987 ms，最大位置偏移 0.0573°，两轴实测 Iq 峰值分别为 5 和 9 mA。试次 79 回报 done，状态空闲，未报故障，标定有效。

板子经 DAPLink 烧录并核验，在 COM24 运行。[常规换档](measurements/full_knob/gears.csv)覆盖 11 个档位点。[模式回归](measurements/full_demo/live.csv)包括正反向单向、双向联调，±45°、±10 RPM、5 mA 短时电流演示及心跳中断。[上位机记录](measurements/full_ui/FOC_Logs)包括换档、波形冻结、切换模式和停止。[软件验证](verification_results.json)包含 Debug、Release 编译和主机测试。

压力脚本只在双轴空载、周围无遮挡、已标定时运行。关闭占用串口的上位机。运行后电机会自行转动。输出目录需为新目录，避免覆盖上次日志。

```powershell
python tools/stress_haptics.py COM24 docs/measurements/stress_repeat
```

- 连续 10 组，每组按 1、3、2、3、1、2 换档。每次取 60 帧，末 20 帧两轴各自偏差均须不超过 4°，同时核对档位。
- 连续 50 次模式切换，核对旧试次主动停机回执、新试次编号和目标。静止联调期间监测角度、转速和实测电流。
- 在双向、M1 主动、M2 主动三种模式分别停止发送心跳，持续读串口，要求板端报告 heartbeat、空闲且仍已标定。
- 100 秒双向空载运行，要求定时完成、采样跨度至少 99.8 秒、至少 4900 帧。各试次内相邻板端时间戳间隔须为 1～80 ms。

[汇总](measurements/full_stress/summary.json) · [逐帧数据](measurements/full_stress/live.csv)

## 受阻模型

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File tests/run_blocked_stress.ps1
```

离线使用 PMSM 模型施加运动，切换两侧主动轴、同向与镜像、正负方向，组合 30、100、175 RPM 与 30°、90°、147°、185°。每次保持 200 ms，检查反力方向及给定，释放 1.5 秒后检查位置与速度。共 96 组，最大模拟残差 0.0439°。[模型数据](measurements/full_stress/model.csv)

100 mA 指电流给定上限。空载静止时仅提供维持对齐所需的电流。此测试未验证持续 100 mA 负载、温升、机械堵转力矩或人为拨动时不会超速。
