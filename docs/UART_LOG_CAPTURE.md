# UART1 原始日志采集

当前待烧录固件为 `ui-session-cal-20261111`，新增标定/界面状态与耗时遥测，见 [说明](UI_SESSION_CALIBRATION_20261111.md)。开环已取消 10 秒自动停机，`-StopAfterOpenLoop` 仅在你按 KEY3 停机后结束接收，不会发送停机命令。下述旧版实测保留为历史依据。

FOC 故障诊断需要保留报文前缀和完整字段。VOFA+ 的曲线 CSV 可能只包含选中的数值通道，不能替代原始串口文本。2026-11-10 收到的 `vofa+.csv` 只有 I0～I3 四列、188 行，严格交替的两种行与历史 `motor:` / `current:` 报文吻合；其中没有控制故障码、Ud/Uq、角度、CCR 或快速记录头尾。由此不能判断本次 OVERSPEED，也不能单凭 CSV 证明板上固件版本。

2026-11-11 的 `route-matrix-20261111` 版在归属检查失败后保存六组合矩阵，停止后循环发送 `route_status/route_diag`。因此可以等屏幕显示 **MAP DATA READY** 后再接收 15 秒，无需在启动前保持串口打开；细节见 [本轮说明](WIRING_MATRIX_DIAGNOSTIC.md)。快速 RUN 环形记录仍使用原来的 `trace_begin/trace_end` 格式。

## 接线与端口

当前固件 `speed-ref-ramp-20261111` 的最新实测和同固件开环对照见 [最新结果](REFERENCE_RAMP_RESULT_AND_AB_TEST_20261111.md)。速度/位置模式输出 `outer_trace`，直接电流模式输出 `trace`，都用 `trace_begin/trace_end` 包围；必须在启动前接收。开环没有这类快速记录，可加 `-StopAfterOpenLoop`，脚本识别到开环运行并停止后自动保存普通遥测。

USB 转串口的 RX 接开发板 PA9（UART1 TX），GND 共地，3.3 V TTL。接收日志不需要连接模块 TX/VCC。端口号选择实际 USB 转串口模块所用的 COM 口。

## 直接保存到当前工程

先在 VOFA+ 或其他串口工具中断开同一 COM 口，再在工程根目录运行。脚本只接收，不发送复位信号或电机命令。

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File tools/capture_uart1.ps1 -ListPorts
powershell -NoProfile -ExecutionPolicy Bypass -File tools/capture_uart1.ps1 -Port COM3
```

`COM3` 是例子，替换为实际端口。看到 `Receiving ...` 后再开始一次测试，等待打印 `trace_end received.`；默认最长等待 120 秒，Ctrl+C 提前结束也会关闭串口并保存已接收内容。

文件自动保存为：

```text
D:\Stm32cubemx_projects\FOC_V1.0\docs\measurements\uart1_年月日_时分秒_毫秒_COM口.txt
```

终端会打印确切路径。将该 TXT 文件发送给我即可。文件是原始文本，不会把不同报文压缩成四个曲线通道。确认看到 `trace_begin:` 和 `trace_end:` 才表示快速记录已包含完整头尾；还需分析每台样本数和序号才能判断记录完整性。

若提示端口无法打开，先检查端口号和其他软件占用。若检测到 `legacy motor/current frames`，说明接收到早期报文格式，需要核对所接 UART 和所烧录固件。采集脚本不会刷写或改变当前程序。
