# chitu-regress-ios — iPhone / iPad / macOS 实机验收工具

面向 **chitu-pro2-cfw** 的原生 SwiftUI 验收与报告导出工具，支持 **iOS 16+、iPadOS 16+ 与 macOS 14+**，直接调用苹果原生 `GameController`、`CoreHaptics` 与 `CoreBluetooth` 框架，导出的 JSON 与 Markdown 报告格式与 [`tools/chitu-regress`](../chitu-regress/README.md) 保持一致。

## 核心测试覆盖

- **GC1–GC7 原生手柄自动化验收**：
  - `GC1` 控制器发现与 `GCExtendedGamepad` 配置识别，兼容 Switch 1 Pro 蓝牙、Xbox 经典蓝牙 `045E:02E0`、Xbox Series BLE `045E:0B13` 与 USB-C 有线直连。
  - `GC2` 系统电量与充放电状态上报检查。
  - `GC3` 双摇杆回中死区与零粘连按键检查。
  - `GC4` `CoreHaptics` 左右握把 HD 线性马达独立震动脉冲。
  - `GC5` `CoreHaptics` 左右扳机震动脉冲，专测 Xbox Series BLE `045E:0B13` 四马达扳机震动；不支持扳机震动的模式自动跳过。
  - `GC6` 6 轴体感 `GCMotion` 重力模长与静置角速度噪声检查，Switch 模式下验证静置约 `1.0g`。
  - `GC7` 实时输入与双摇杆 360° 八扇区扫圈覆盖率统计。
- **KR1–KR8 莫派 BLE `kr` 协议验收**：
  - 经 `CoreBluetooth` 直连 `Mobapad-Pro2-HD` 服务 `0xFF00` / `0xFF01` / `0xFF02`，覆盖版本与 MAC 查询、142 字节 11 分片配置读取、20 键改键表 8 分片解析、`M3` 改键 / 摇杆死区 / 休眠时间写读还原，以及 `0x84/0B` 充电底座自动启停状态查询。
  - 支持一键勾选只读模式，零写入闪存。
- **原生报告导出**：
  - 内置 Markdown 与 JSON 实时预览，点击导出即可通过隔空投送 AirDrop、文件 App 或邮件传回电脑存档。
- **内置局域网 MCP 远程控制服务**：
  - 基于苹果原生 `Network.framework` 提供标准 Streamable HTTP JSON-RPC 2.0 MCP 接口，并自动广播 Bonjour 服务 `_chitu-mcp._tcp`；用户只需在 iPhone / iPad 完成蓝牙配对并打开开关，电脑端 AI Agent 即可远程读取手柄状态、单独触发四马达震动、执行 `GC1–GC7` / `KR1–KR8` 并直接拉回报告与日志。
  - 开启期间自动阻止屏幕自动锁定，并默认启用随机 6 位 Bearer Token 认证，确保局域网安全。
  - iPhone 和 iPad 上的「后台常驻（用音轨实现）」默认开启，随 MCP 服务启动和停止，也可单独关闭。每秒轻敲一次木鱼，手柄连接时音调略高，可以与游戏声音混播。两个音色的音源峰值均限制在 −54 dBFS，App 会记住开关的选择。木鱼采样来自 jonopodmore 以 CC0 发布的实录。[原始录音](https://freesound.org/people/jonopodmore/sounds/607215/)

## 远程 MCP 协同测试流程

1. 在 iPhone / iPad 的系统「设置 → 蓝牙」中完成手柄配对。
2. 打开 `Chitu Regress`，在首页开启 **开启局域网 MCP 服务**，界面会显示局域网地址 `http://<iPhone-IP>:8765/mcp` 与随机 6 位令牌。
3. 在同一局域网的电脑上，可直接用零依赖脚本 `tools/chitu-regress-ios/chitu_ios_mcp.py` 以两种方式接入：
   - **作为标准 stdio MCP Server 注册**到任意支持 MCP 的客户端：
     ```json
     {
       "mcpServers": {
         "chitu-regress-ios": {
           "command": "python3",
           "args": [
             "tools/chitu-regress-ios/chitu_ios_mcp.py",
             "--url", "http://<iPhone-IP>:8765/mcp",
             "--token", "<6位令牌>"
           ]
         }
       }
     }
     ```
   - **命令行直连调试**，无需重启客户端；macOS 上还支持 `--discover` 通过 Bonjour 自动发现设备：
     ```sh
     python3 tools/chitu-regress-ios/chitu_ios_mcp.py --discover --token <6位令牌> health
     python3 tools/chitu-regress-ios/chitu_ios_mcp.py --discover --token <6位令牌> call get_device_status
     python3 tools/chitu-regress-ios/chitu_ios_mcp.py --discover --token <6位令牌> call play_haptic_pulse '{"locality":"left_trigger","intensity":0.8}'
     python3 tools/chitu-regress-ios/chitu_ios_mcp.py --discover --token <6位令牌> call run_all_regression '{"include_ble_kr":true}'
     ```

暴露的 9 个 MCP 工具：`get_device_status`、`refresh_controllers`、`reset_interactive_tracking`、`play_haptic_pulse`、`run_gamepad_suite`、`run_ble_kr_suite`、`run_all_regression`、`get_latest_report`、`get_logs`。

验证锁屏后的 MCP 时，从设备主屏幕打开 App，启动服务并手动锁屏。静置十分钟后，在 Mac 上对首页显示的地址执行一次 `health`。返回中的 `app_in_background` 和 `diagnostic_audio_playing` 应同时为 `true`。随后用同一地址和令牌调用 `get_device_status` 可验证带认证的请求。

## 在 iPhone / iPad 上部署运行

1. 在装有 Xcode 的 Mac 上直接双击打开 `tools/chitu-regress-ios/ChituRegressiOS.xcodeproj`。
2. 选中 `ChituRegressiOS` Target，进入 **Signing & Capabilities**，选择你的 Apple Developer Team，必要时修改 Bundle Identifier。
3. 连接 iPhone 或 iPad，点击运行即可安装到真机。
4. 在 iPhone / iPad 的系统「设置 → 蓝牙」中先配对手柄，打开 App 即可一键验收并 AirDrop 导出报告。

> 若习惯使用 `xcodegen`，也可在 `tools/chitu-regress-ios/` 目录执行 `xcodegen generate` 重新生成工程文件。

## 在 macOS 命令行编译与单元测试

本目录同时是标准 Swift Package，在装有 Xcode 16 及以上的 Mac 上可直接运行全部核心协议与报告单元测试，并编译 macOS 版可执行程序；仅安装 Command Line Tools 的 Mac 也可直接执行 `swift build -c release`：

```sh
cd tools/chitu-regress-ios
swift test
swift build -c release
```
