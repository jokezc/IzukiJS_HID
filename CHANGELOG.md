# 更新日志

本项目的所有重要变更都会记录在此文件。

格式遵循 [Keep a Changelog](https://keepachangelog.com/zh-CN/1.1.0/)，
版本号遵循 [语义化版本](https://semver.org/lang/zh-CN/)。

## [未发布]

### 修复

- 按住超时（固件 `1.0.1`）：带 `KEEP_DOWN` 的手势帧或 `CMD_KEY` 按下之后，3 秒内没有新帧，
  固件自动抬起触点、松开按键（`IZUKI_HOLD_WATCHDOG_MS`）。避免 App 被杀而系统 HID 仍连着时，
  手指一直按在屏幕上。只计算帧与帧之间的空闲，单帧内用 `dt` 表达的长按不受影响。

### 新增

- 通过蓝牙标准「设备信息」服务的 Firmware Revision 特征（0x2A26）上报固件版本，
  当前为 `1.0.1`（`main/izuki_proto.h` 的 `IZUKI_FW_VERSION`，每次改固件都要升级）。

### 计划中

- 多指触摸：扩展 HID 报告并在协议中加入 pointer id。
- 硬件复位 / 出厂重置指令。
- CI 构建校验（`.github/workflows/build.yml`）。

## [0.1.0] - 2026-10-08

首个版本。

### 新增

- ESP32-C3 BLE-HID 固件：暴露**单触点多点触控数字板**（绝对坐标 `0..32767`）与
  **6KRO 键盘**，配对后以 `Izuki-HID-XXXXXX`（BT MAC 后 3 字节）广播。
- 自定义 GATT 控制通道：Control / Event 两个特征。
- 控制协议 v2：握手、分辨率设置、点击、滑动、按键、文本、Ping、以及带轨迹的复杂手势。
- 固件侧手势插值与停顿处理（`CMD_GESTURE`），每段 `dt` 内坐标不变即原地按住。

[未发布]: https://github.com/BUGJI/IzukiJS_HID/compare/v0.1.0...HEAD
[0.1.0]: https://github.com/BUGJI/IzukiJS_HID/releases/tag/v0.1.0
