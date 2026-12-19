# Task 2 腕部时序与缓降对照

## 2026-12-20 棋盘格与同步诊断

- 实机采集已由现有会话 `outputs/wrist-latency-calib/session-20261220-021457` 完成。三轮 8×5 棋盘格、24.86 mm、腕部 1280×720、combo 轨迹。用下方命令在独立目录复算，避免覆盖采集报告。
- 本轮离线复核通过。速度相关建议值 57.77 ms。采集时 25 ms、复算时工作树配置 56 ms、建议值三组对应的静物 XY 标准差中位数为 1.21 / 0.66 / 0.72 mm，伪速度 P95 中位数为 28.6 / 21.2 / 21.4 mm/s，超过 25 mm/s 共 47 / 20 / 21 帧。每轮建议值按工具各轮估计计算。报告和终端按当前配置标注对照组。棋盘格结果不能代替蓝块闭环验收。
- 实机入口带 `--motion-log` 时记录控制线程消费的观测。按 `sample_id` 关联 `pick_sample` 或 `descent`、`pick_decision` 及流式动作的 `pick_stream`。后者记录写入返回或拦截时刻，实际下发角见相邻 `stream.sent`。平滑运动中额外的腕部复核记为 `pick_guard`。各 `*_s` 时间点使用同一单调时钟，外层 `t` 为日志启动后的相对秒数。
- 从 `frame_seq`、`receive_s`、`exposure_est_s`、`joint_s`、`joint_deg`、`history_start_s`、`q_image_deg` 核对曝光估计与关节历史。无新帧时接收信息为空，`obs_s` 可仍指向上一帧。曝光估计早于历史起点时插值会夹到端点。
- 受监护按[手册](Task2实机调试与协作学习手册.md)先做只读检查与悬停验证。需要原图时在主入口参数中同时提供 `--motion-log <本轮目录>/motion.jsonl --wrist-frames <本轮目录>/wrist`，图像目录须尚不存在。后台最多排队 8 帧。核对 `raw_png` 文件存在、`queue_full` 和退出时 `wrist_frames_closed.failed`，缺图不能当作相机断帧。原图默认关闭，需预留磁盘空间并对照有无存图的控制周期。待实机检查日志配对、耗时、静止块误报和移动保护。

```bash
.venv-arm/bin/python -m task2_visual_servoing.scripts.calibrate_wrist_latency \
  --replay outputs/wrist-latency-calib/session-20261220-021457 --out-dir "$(mktemp -d)"
```
