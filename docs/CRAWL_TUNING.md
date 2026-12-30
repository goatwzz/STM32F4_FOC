# 低速控制复测

2026-12-29，双轴空载。保留 5 ms 基础测速滤波及原电流限幅。调整低速比例增益，独立设定 20 RPM 插值点，在 15 RPM 以下按 PI 相位修正周期补偿，重点抑制每转 14 次的波动。未对机械原因作定论。

## 同条件 5 RPM 比较

前后均取约 12 秒稳态串口数据。两轴原始速度反馈误差 RMS 从 1.085、1.239 降至 0.658、0.789 RPM。由约 100 ms 位移差分算出的误差 RMS 从 0.879、0.984 降至 0.383、0.456 RPM。两项指标来自同一编码器，无法替代独立测速。

![原始反馈](measurements/ripple_crawl/comparison.png)

## 复查依据

- [原版长测](measurements/ripple_long/metrics.csv) 和 [低速长测](measurements/ripple_crawl/acceptance.csv)。±5、±10 RPM 均满足本项目稳态目标，20 RPM 未达到 1 RPM 上限。10 RPM 正转 M2 接近边界。约 12 秒的稳态数据不能代表持续运行温升。
- [首次补测](measurements/ripple_crawl_check/live.csv) 中 M2 在 35 RPM 时三次掉速，段内相对位置约 123°，100 RPM 加速中短时接近零速。不同试次的相对位置没有统一绝对零点。[重新检查后复测](measurements/ripple_crawl_repeat/acceptance.csv) 未复现接近停转，20、35、50、100 RPM 的 RMS 仍超目标，200 RPM 达标。
- [额外中速补偿试验](measurements/ripple_mid1/metrics.csv) 中 20 RPM 误差上升，35 RPM 摩擦模型也有退步，未保留。第一次恢复源码时增量构建沿用了中速版，ripple_crawl_return 数据不计入最终结果。强制重编译后与已验证 ELF 哈希 90C30709 开头的备份完全相同，重新烧录校验并做了[最终回测](measurements/ripple_crawl_verified/metrics.csv)。
- 离线执行 `python tools/speed_acceptance.py docs/measurements/ripple_crawl`。按每段位置拟合平均速度，要求偏差不超过 1%，并检查原始速度对目标的 RMS。目标为 ±5 RPM 下 0.8 RPM、±10 RPM 下 1 RPM、绝对转速 20～50 RPM 下 5%、100～200 RPM 下 3%。未设置目标的速度标记 REVIEW。仅评价稳态，判据属于本项目。
- 空载扫速工具额外检查持续低速且电流给定偏高的记录，触发时发送停机并结束测试。此功能只作用于测试脚本。
