# Chitu Flasher Android

Mobapad Pro2-HD 免 Root 纯 Android 刷写工具，GPL-3.0-or-later 开源实现，原生支持中文与英文双语并可一键切换。单台 Android 8.0 及以上手机即可闭环完成原厂固件首次刷入、锁定原厂恢复区与 1 MiB 完整备份导出、日常换版升级与一键回滚，无需 Windows 电脑、无需 Root、无需额外驱动。

## 界面与核心能力

- **顶部状态图标栏**：右上角以紧凑图标实时展示 `BLE` 手柄、`USB` UBOOT `4C4A:2342`、中英文快速切换与局域网 `MCP` 状态，未检测呈灰色、待授权呈琥珀色、就绪呈绿色。
- **双场景分页**：拆分为「原厂 → CFW」与「日常维护」两个独立 Tab，共享当前已校验的目标 `_bankA.bin` 固件。
- **清晰两步首次刷写引导**：步骤 1 无线蓝牙首次写入临时分区并重启；步骤 2 无需重选 `.bin` 文件，App 自动识别板载原厂固件与刚写入的 CFW，通过 USB-C 锁定原厂恢复区并导出本机 1 MiB 完整备份。
- **整齐无折行 USB-OTG 工具箱**：采用 2x2 对称网格与独立底栏危险回滚按钮，中英文下均不折行。
- **常驻底部状态条与实时日志**：固定停靠在屏幕底部，任意页面与滚动位置均可随时查看进度条、取消可中断任务、展开或复制自动滚底的等宽操作日志。
- **离线镜像验真**：支持 `_bankA.bin`、`.enc.bin` 与 `.dec.bin`，本地完成 `0xFE7F` 双分区头、`CRC-16`、`0xA80F` 往返解扰与 6 项 `app_area_head` 目录校验。
- **无线 BLE OTA 与 USB-C OTG 原始 BOT SCSI**：通过免 Root `BluetoothGatt` 直连 `0xFF00` / `0xFF10`，并通过 `UsbManager` + `claimInterface(force=true)` 剥离系统存储驱动高速访问 `BR23UBOOT1.00` `4C4A:2342`，约 9 秒完成全量锁定、备份与 Bank A 字节级回读校验。
- **与 `tools/flash_safe.py` 等价的硬件安全不变量**：
  - 单一绑定 USB 句柄，多设备接入自动拒绝；
  - 锁定恢复区前先完整读取 1 MiB Flash，把未动过的原厂固件写入 Bank B `seq=1` 并回读校验 `CRC-16`，保存完整 1 MiB 备份并核对落盘长度，全部通过后才写 Bank A 并执行字节级回读校验；
  - 快刷 Bank A 强制比对设备 `key_mac` `0x0FF000` 与所选 1 MiB 备份一致，且校验当前 Bank B 健康与 `target_seq > live_bankB_seq`；
  - 一键回滚先完整校验 Bank B 原厂恢复分区，仅擦除 Bank A 首 4 KB 启动头并复位。

## 局域网 MCP 自动化桥接

App 内嵌零依赖 HTTP JSON-RPC 2.0 MCP 服务，默认监听 `0.0.0.0:8766` 并生成随机 6 位 Bearer Token，支持在手机 USB-C 插着手柄时由宿主机通过局域网 Wi-Fi 直接驱动测试或读取日志。点顶部终端图标可查看地址、Token 并一键复制命令：

```bash
python3 tools/chitu-flasher-android/chitu_android_mcp.py \
  --url http://<phone-lan-ip>:8766/mcp --token <6-char-token> call get_status
```

同时支持以标准 `stdio` MCP Server 模式接入任意 MCP 客户端。

## 源码合规与 BR23 USB Loader 说明

本目录只包含纯 GPL-3.0-or-later 源码，不提交任何第三方二进制固件或 Loader。USB-OTG 模式所需的 11 KB `br23loader.bin` 严格锁定上游提交与 `SHA-256` 校验和：

- 运行时首次执行 USB-OTG 操作时自动从上游 `kagaimiq/jl-uboot-tool` 固定提交拉取、验真并缓存到应用私有目录；
- 离线手机可在「日常维护」Tab 点击「导入 Loader」离线导入 `br23loader.bin`；
- 本地自编译 APK 若希望默认内嵌离线可用，可在执行 `python3 tools/fetch_deps.py --skip-toolchain --skip-sdk` 后追加 `-PbundleBr23Loader=true` 参数。

## 本地编译与测试

需要 JDK 17 与 Android SDK Platform 35：

```bash
cd tools/chitu-flasher-android
./gradlew testDebugUnitTest assembleDebug
```

产物位于 `app/build/outputs/apk/debug/app-debug.apk`。若需打包离线内嵌 Loader 的本地调试包：

```bash
./gradlew assembleDebug -PbundleBr23Loader=true
```
