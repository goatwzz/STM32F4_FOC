# 双轴中速反馈复测 · 2026-12-29

固件 ELF SHA256 为 F22E9E7DBAD92E97CBABE365589CE039A71612617D375ED3C0899C6B25E52A40。空载，COM24，速度模式。其他模式、超速判断、日志和显示滤波均保持原样。

速度 PI 将最新编码器增量测速与原滤波反馈混合。按目标转速绝对值，12 RPM 以下只用原滤波反馈，12～26 RPM 线性增加新增反馈权重，26～100 RPM 权重为 78%，100～125 RPM 逐渐降至零。控制器看到的瞬时值和日志中的滤波反馈因此有差异。使用位移差分交叉核对，两种方法均来自同一编码器。

## 结果

![双轴速度误差与波形](measurements/ripple_mid_long/comparison.png)

按 20、35、50、70、100、−35、−50 RPM 七档，双轴共 14 个工况，分别计算各工况相对基准的 RMS 改善比例再等权平均。每段跳过 1000 + 11 × |目标 RPM| 毫秒，约 50 Hz 采样。

|反馈权重上限|稳态时间|原速度反馈 RMS 平均降幅|约 20 ms 位移差分 RMS 平均降幅|
|---|---|---:|---:|
|[原版](measurements/ripple_mid_base/metrics.csv)|3 秒|—|—|
|[28%](measurements/ripple_lead/metrics.csv)|3 秒|16.2%|9.6%|
|[53%](measurements/ripple_lead2/metrics.csv)|3 秒|22.9%|17.4%|
|[78%](measurements/ripple_lead3b/metrics.csv)|3 秒|27.9%|23.8%|
|[78% 延长复测](measurements/ripple_mid_long/metrics.csv)|12 秒|28.5%|24.5%|

第一组权重从 15 RPM 起到 30 RPM 达到上限。第三组首次测试被中断，板端心跳超时停机，该段未计入。后续扫速脚本每档停机后保存一次数据。

[长测验收](measurements/ripple_mid_long/acceptance.csv) 有明确目标的 12 项中通过 9 项。20 RPM 两轴、35 RPM 的 M1 未通过。70 RPM 缺少预设目标，仅报告实测值。[同长度短测](measurements/ripple_lead3b/acceptance.csv) 通过 8 项，100 RPM 的 M1 短测超标。100 RPM 的 Iq 标准差从 13.46、11.52 mA 变为短测 12.30、15.02 mA，长测 15.30、12.31 mA。高频电流峰值及负载温升尚未验证。

[边界复测](measurements/ripple_mid_edges/metrics.csv) · [固件回归](verification_results.json)
