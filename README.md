# chitu-pro2-cfw

[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](LICENSE)
[![Target: Mobapad Pro2-HD](https://img.shields.io/badge/Target-Mobapad%20Pro2--HD-0a7ea4.svg)](docs/hardware-bsp.md)
[![Safety: Dual-Bank Safe](https://img.shields.io/badge/Flash-Dual--Bank%20Safe-2ea043.svg)](#3-步完成备份刷机和退回原厂)

**Mobapad Pro2-HD 赤兔 2 HD** 手柄的开源第三方固件，基于杰理 AC6951C 平台从零重写，完整开源。

> *Clean-room GPL-3.0 custom firmware for Mobapad Pro2-HD, featuring 1000 Hz wired Xbox XInput, standard Switch Pro USB and Bluetooth with sleep remote wake-up and Amiibo NFC, optional 7.5 ms Xbox Series BLE, full Mobapad App 2.9.0+ support, and Dual-Bank safe flashing.*

> [!IMPORTANT]
> **刷前先看这 3 件事**
> 1. **不用买 `USB_KEY` 烧录器，免 Root 安卓手机也能单机闭环**：配套开源 App **[Chitu Flasher Android](tools/chitu-flasher-android/README.md)** 可在单台未 Root 安卓手机上完成首次无线蓝牙刷入、USB-C 锁定原厂恢复区与 1 MB 完整备份、后续 3 秒换版和一键回滚，无需 Windows 电脑；也同样支持电脑端 Python 命令行。进入 CFW 后插普通 USB-C 数据线持续按住 **`X + Y + Home` 满两秒** 随时可进 `BR23UBOOT1.00`。
> 2. **双区防变砖，随时退回原厂**：锁定双区后本固件固定运行在 A 区，B 区原封不动保留原厂固件，原厂校准和出厂 MAC 全程只读不碰，随时 10 秒无损退回原厂。
> 3. **首次无线写入后务必锁定恢复区并备份**：通过手机 App 步骤 2 或电脑端 `flash_safe.py normalize` 导出 1 MB 完整备份、把原厂固件锁定到 B 区恢复槽并校验写回 A 区；后续升级强制校验备份与 B 区健康状态。请勿用外部工具乱擦引导区和出厂参数区。

---

## 为什么要刷这个固件？

### 相比原厂 `0.22` 解决了什么

| 体验维度 | 原厂 `0.22` 的问题 | 刷完本固件的变化 |
|---|---|---|
| **跨平台有线稳定度** | 接 Linux、Mac 或部分安卓设备容易断连、认不出 | 修好 USB 协议兼容问题，Win11、Linux、Mac 26.5、安卓插上就稳，不掉线 |
| **Switch 有线兼容** | 端点和参数不标准，Moonlight 等客户端容易拒认 | 改成标准 Switch Pro 协议，Switch、Moonlight、Steam、Mac 和 Linux 原生直认，体感和 HD 震动全有 |
| **PC 有线延迟** | 只有常规回报率 | 插电脑默认免驱直连 Xbox 360 模式，**实测满速 1000 Hz**；莫派 App 里可随时切 500、250 或 125 Hz，另留可选 Xbox Series 有线模式 |
| **Xbox 无线体验** | 仅经典蓝牙，存在蓝牙描述冲突，部分安卓右摇杆轴序错乱 | **标准版**修好冲突和轴序，且 Switch 与 PC 独立记忆配对，拨档不顶号。<br>**Xbox 低延迟蓝牙版**支持 Xbox Series BLE，实测延迟 **7.5 ms**、峰值 203 Hz，带原生截屏键、扳机震动和电量显示 |
| **6 轴体感精度** | 静置存在明显重力偏移 | 自动修正出厂重力基准，支持平放两秒自校准，静置误差低于 0.1% |
| **原厂功能保留** | — | 莫派官方 App 2.9.0+ 全功能、Switch 休眠远程唤醒与刷 Amiibo、HD 线性马达音圈保护、关机静默充电、充电底座 5 灯灯带和所有机身快捷键全部保留 |
| **开源与可维护性** | 闭源黑盒，等官方更新 | 全代码 GPL-3.0 开源，双区防变砖，`X + Y + Home` 物理救砖，支持隐藏橙灯 USB 串口诊断终端 |

### 实测现状与已知限制

- **已经真机跑通的平台**
  - **Nintendo Switch 实机**：有线和蓝牙连接、深度休眠远程唤醒、6 轴体感、HD 震动、游戏内实体 Amiibo 刷卡。
  - **Windows 11**：有线 1000 Hz Xbox、Switch 有线、经典蓝牙 Xbox 同时连莫派 App，以及 Xbox 低延迟蓝牙版的 7.5 ms 连接、截屏键、扳机震动和冷启动自动回连。
  - **Linux 与 macOS 26.5**：Switch 和 Xbox 有线蓝牙直认，Mac 原生支持 6 轴体感和 HD 震动。
  - **iPadOS 26.5**：USB-C 有线与蓝牙直认 Switch Pro 与经典蓝牙 Xbox，实测 6 轴体感静置 1.000g、系统电量、四马达握把与扳机独立震动及并发莫派 BLE 协议，并通过内置局域网 MCP 远程跑通 50 项验收。
  - **安卓手机**：兼容莫派官方 App 2.9.0，Root 设备已跑通免驱动直连回归测试；**免 Root Android 16 手机已用配套 `Chitu Flasher` 端到端跑通纯原厂首次 BLE OTA、USB-C OTG 锁定恢复区、1 MB 备份导出与 Bank A 字节级回读校验全流程**。
- **目前不支持或待实机验收的地方**
  - **不能直连 Xbox Series 或 Xbox One 主机**：微软主机强制要求专用硬件加密芯片，第三方固件无法绕过。
  - **暂不支持模拟 Switch 2 Pro 手柄原生协议**：Switch 2 主机本身向下兼容 Switch 1 Pro 手柄，可以按 Switch 1 Pro 模式连接游玩，但暂不支持 Switch 2 Pro 手柄的独占协议特性，如无线唤醒 Switch 2 主机、C 键与私有 BLE 或 WinUSB 协议；代码架构已预留扩展位，详见 [Switch 2 Pro 协议进展笔记](docs/protocol-switch2-notes.md)。
  - **Mac 不能直接走 USB 刷机**：macOS 系统内核会锁死刷机磁盘，备份和刷机请用免 Root 安卓手机 `Chitu Flasher`、Windows、Linux，或者 Mac 里的 Linux 虚拟机。
  - **待真机最后验收的少量边角项**：Switch 游戏内实体 Amiibo 写入；原装充电底座离座唤醒与体感瞄准已实机跑通，满电灭灯与全部灯带细节待长测核验；苹果设备下的 Xbox 低延迟蓝牙模式。

---

## 选哪个版本？

两版固件共用同一套个人配置区与 `NS` 档绑定区，互刷不丢改键、宏与校准设置；但两版 `PC` 档分别走经典蓝牙与低延迟 BLE，互刷后需在主机端删除旧的 Xbox 蓝牙绑定再重新配对：

| 固件版本 | 编译产物路径 | `PC` 档无线方式 | 莫派 App 蓝牙连接 | 适合谁 |
|---|---|---|---|---|
| **标准双蓝牙版**，默认推荐 | `build/pro2hd/chitu_pro2_pro2hd_bankA.bin` | 经典蓝牙 Xbox，Switch 与 PC 独立记主机 | **所有档位全程同时在线** | 绝大多数玩家，随时连手机 App 改键调灯 |
| **Xbox 低延迟蓝牙版** | `build/pro2hd_xbox_ble/chitu_pro2_pro2hd_xbox_ble_bankA.bin` | Xbox Series 低延迟 BLE，7.5 ms + 截屏键 + 扳机震动 | 插线或拨到 `NS` 档时在线，无线玩 PC 时休眠 | 追求极低无线延迟和原生截屏键的 Win11 玩家 |

> 本仓库与 GitHub Releases 不附带预编译 `.bin` 固件包，下方准备工作可通过 `make fetch-deps && make editions` 一键编出以上两版刷机包，首次引导与后续互刷均可任选其一；纯 GPL-3.0 开源且不含任何第三方闭源组件的免 Root 安卓刷机工具 `Chitu Flasher` APK 可直接从 GitHub Releases 下载，也可由 `tools/chitu-flasher-android/` 本地编译。

### 背面三档开关怎么用

| 背面拨档 | 插 USB 线 | 拔线用蓝牙 |
|---|---|---|
| **`NS`** | 🔵 Switch 1 Pro 有线，含 6 轴体感、HD 震动和 Amiibo | 🔵 Switch 1 Pro 蓝牙，支持休眠远程唤醒主机、底座配对、NFC 和 HOME 灯 |
| **`PC`** | 🟢 Xbox 360 有线，默认 **1000 Hz**，可选 Xbox Series 模式 | 🟢 标准版走经典蓝牙 Xbox，低延迟版走 Xbox Series BLE |
| **`OFF`** | 🔴 静默充电，充满灭灯，不弹多余串口；单按 `Home` 3 秒解锁 🟠 橙灯诊断串口 | ⚫ 深度软关机，待机微安级功耗 |

> 连发、震动档位、零死区、机身录宏、物理校准和 12 级灯光说明，请看 **[用户使用说明书](docs/user-manual.md)**。

---

## 3 步完成备份、刷机和退回原厂

### 为什么首次用无线引导，后续升级推荐插 USB 走 UBOOT？

原厂固件的隐藏软进刷机模式接口存在固件缺陷，无法直接拉起 `BR23UBOOT1.00`，但原厂自带的蓝牙 OTA 可以安全把本固件写入**非活动槽**，另一槽原厂固件毫发无损。因此首次无硬件上车只需借一次蓝牙 OTA 引导进入 CFW，立刻就解锁了 CFW 修复好的免拆 UBOOT 入口；随后执行一次备份与双区锁定操作，导出 1 MB 完整备份并把原厂固件永久锁在 B 区恢复槽。此后日常升级和双版互刷一律插 USB 线 3 秒仅写 A 区，个人改键、宏与校准全部保留，且随时可 10 秒无损退回 B 区原厂固件。

### 准备工作

1. **确认原厂固件版本**：若你的手柄当前版本早于官方 `0.22`，请先通过莫派官方 App 升级至官方 `0.22` 及以上版本，再开始下方流程。
2. **准备数据线与目标固件**：准备一根支持数据传输的普通 USB-C 数据线。仓库不含预编译 `.bin`，请在 **macOS Apple Silicon、Linux 或 Windows WSL2** 上执行以下命令，一键拉取工具链、杰理开源 SDK、刷机工具并同时编出两版 `_bankA.bin`：

```sh
make fetch-deps
make editions
```

编译完成后会产出：
- 标准双蓝牙版：`build/pro2hd/chitu_pro2_pro2hd_bankA.bin`
- Xbox 低延迟蓝牙版：`build/pro2hd_xbox_ble/chitu_pro2_pro2hd_xbox_ble_bankA.bin`

3. **选择刷机终端**：
   - **免 Root 安卓手机，最推荐**：无需在电脑装 Python 或驱动，把编好的 `_bankA.bin` 传到手机并安装 GitHub Releases 提供的 `Chitu Flasher` APK 即可单机闭环完成全部刷写与备份。
   - **PC 命令行**：需要 Python 3.10 以上环境，并**直连电脑原生 USB 口**以避开部分扩展坞 Hub。在刚才拉完依赖的 Linux / macOS 终端运行 `pip install -r third_party/jl-uboot-tool/requirements.txt bleak pyserial`；若仅在 Windows 上执行刷机，请先把编好的 `_bankA.bin` 拷到 Windows，再执行：
     ```powershell
     python tools\fetch_deps.py --skip-toolchain --skip-sdk
     pip install -r third_party\jl-uboot-tool\requirements.txt bleak pyserial
     ```
     Linux 发行版若禁止全局 `pip install`，可先执行 `python3 -m venv .venv` 或 `uv venv .venv`，安装依赖后改用 `.venv/bin/python` 运行下方脚本。

### 第 1 步：首次从原厂固件免拆上车、锁定恢复区并备份

- **方式 A · 免 Root 安卓手机单机闭环，最推荐，彻底脱离电脑双机切换**
  1. 在 Android 8.0 及以上手机安装 GitHub Releases 中的 **`Chitu Flasher`** APK，或在本地执行 `cd tools/chitu-flasher-android && ./gradlew assembleDebug` 自行编译，并把目标 `_bankA.bin` 存入手机下载目录。App 原生支持中 / 英文界面一键切换。
  2. 打开 **Chitu Flasher**，切到 **「原厂 → CFW」** 标签页，点 **「选择固件」** 载入并验真 `_bankA.bin`。
  3. 将原厂手柄拨至 `PC`、`BT` 或 `NS` 档并按 `Home` 唤醒，点击 **「步骤 1：开始无线 BLE 刷入」**，授予蓝牙权限。约 2.5 分钟通过免 Root 蓝牙直连将 CFW 写入临时分区并自动重启进入 CFW。
  4. 等手柄重启后，用普通 USB-C 数据线将手柄直接插到安卓手机，依次点击 **「步骤 2A：BLE 一键进 UBOOT」**——也可长按 `X + Y + Home` 满 2 秒至四灯齐亮进入 `4C4A:2342`——允许系统 USB 权限弹窗至顶部 USB 图标变绿，再点击 **「步骤 2B：锁定原厂恢复区并保存 1 MiB 备份」**。步骤 2 无需重选固件文件，App 会自动识别并复用步骤 1 已写入手柄的 CFW，约 **9 秒**完成 1 MiB 备份导出、将原厂固件永久锁定到 B 区恢复槽并校验写入 A 区，若 B 区本就是原厂则免擦写 2 秒完成备份。

- **方式 B · PC 命令行零硬件工具**
  1. **无线 BLE OTA 引导上车**：把处于原厂固件的手柄拨至 **`NS` 档**，短按 `Home` 唤醒，在 **macOS 或 Linux** 上执行无线引导——macOS 需先在系统设置中为 `Terminal.app` 开启蓝牙权限。约 2 分钟写入非活动槽并自动重启进入 CFW。下面以标准双蓝牙版为例，若想直接安装 Xbox 低延迟蓝牙版，把固件路径换成 `build/pro2hd_xbox_ble/chitu_pro2_pro2hd_xbox_ble_bankA.bin` 即可：
     ```sh
     python3 tools/chitu_ota.py ble-ota build/pro2hd/chitu_pro2_pro2hd_bankA.bin
     ```
     > **Windows 11 首次引导提示**：原厂固件蓝牙广播携带 `0x1812` 服务，Windows 11 系统蓝牙栈会阻塞未配对 GATT 连接，且原厂 USB HID 存在启动枚举竞态，因此纯 Windows 11 无法直接发起首次引导。**只有 Windows 11 电脑的玩家强烈建议直接使用上方方式 A，用任意未 Root 安卓手机一台设备跑完整个首次刷写与备份**；若使用 macOS 或 Linux 跑完无线引导，重启进入 CFW 后广播自动切为 `0xFF00`，Windows 11 即可正常完成后续全部 UBOOT 备份与刷写。
  2. **插线进入刷机模式 `BR23UBOOT1.00`**：手柄重启进入 CFW 后，保持开关在 `NS` 档，用普通 USB-C 数据线直连 **Windows、Linux 或已直通 USB 的 Linux 虚拟机**的原生 USB 口——**用 macOS 跑完第 1 小步的玩家请在此把线插到 Windows 或 Linux，不要在 macOS 原生系统下执行 `flash_safe.py`**。接好线后**持续按住 `X + Y + Home` 满 2 秒**——约 0.2 秒紫灯亮起是长按预警信号请勿松手，一直按满 2 秒待 4 颗玩家灯全亮并自动重启进入 `BR23UBOOT1.00` 再松手；也可在已插好 USB 线且开关不在 `OFF` 档时运行 `python3 tools/chitu_ota.py ble-ota --uboot`。约 1 秒后电脑识别出刷机盘 `BR23UBOOT1.00`。
  3. **一键锁定双区并导出 1 MB 备份**：脚本会在同一会话内导出 1 MB 闪存、先把未动的原厂固件确认或写入 B 区并全包 CRC-16 回读校验、保存 `backup_1m.bin`，最后再把目标 CFW 写入 A 区。如需刷入 Xbox 低延迟蓝牙版，把下方镜像路径替换为 `build/pro2hd_xbox_ble/chitu_pro2_pro2hd_xbox_ble_bankA.bin` 即可：
     - **Windows 10 / 11**，以管理员权限打开终端：
       ```powershell
       python tools\flash_safe.py normalize --out backup_1m.bin build\pro2hd\chitu_pro2_pro2hd_bankA.bin
       ```
     - **Linux**，装好 [udev 规则](tools/chitu-regress/99-chitu-pro2.rules) 后可省略 `--sudo`：
       ```sh
       python3 tools/flash_safe.py --sudo --device /dev/sg0 normalize --out backup_1m.bin \
         build/pro2hd/chitu_pro2_pro2hd_bankA.bin
       ```

- **方式 C · 已有 `USB_KEY` 或 Flipper Zero 脉冲工具**
  直接向 Type-C 口发送 `0x16EF` 脉冲进入 `BR23UBOOT1.00`。若原机此前经官方 App 升级过、B 区已存在有效原厂固件，先运行 `flash_safe.py backup --out backup_1m.bin` 导出 1 MB 原始备份，再执行第 2 步 `flash` 即可；若原机从未做过官方 OTA、原厂固件仅在 A 区而 B 区为空，`backup` 会因 B 区无镜像而安全拦截，此时直接运行上方方式 B 第 3 小步的 `flash_safe.py normalize --out backup_1m.bin <目标 _bankA.bin>`，或在安卓 `Chitu Flasher` 执行步骤 2B，自动将 A 区原厂固件锁定至 B 区并保存 1 MB 备份。

> **多次官方 OTA 机型的 `BANK_SEQ` 提示**：默认编出的固件序号为 `BANK_SEQ=3`。若你的手柄历史上经莫派官方 App 多次 OTA 导致 B 区原厂镜像序号大于或等于 `3`，无论 `normalize` 还是 `flash` 都会出于引导安全拒绝写入并打印当前 `live Bank-B seq`；按提示用更高序号重新打包，例如 `make editions BANK_SEQ=5`，再重试即可。

### 第 2 步：后续 3 秒升级新版或两版互刷，仅写 A 区

- **免 Root 安卓手机**：用 USB-C 线直连手机，进入 `BR23UBOOT1.00`，在 **Chitu Flasher** 切到 **「日常维护」** 标签页，选取目标 `_bankA.bin` 与本机 1 MiB 备份，点击 **「安全快刷 Bank A」**，约 3 秒完成校验刷写与重启。
- **PC 命令行**：先用普通 USB-C 数据线直连 Windows 或 Linux 原生 USB 口，**持续按住 `X + Y + Home` 满 2 秒**进入 `BR23UBOOT1.00`——紫灯亮起为预警请勿松手，等 4 灯全亮自动重启后再松手，再执行刷写；如需切换至 Xbox 低延迟蓝牙版，把路径换成 `build/pro2hd_xbox_ble/chitu_pro2_pro2hd_xbox_ble_bankA.bin` 即可：
  - **Windows 10 / 11**，以管理员权限打开终端：
    ```powershell
    python tools\flash_safe.py flash --backup backup_1m.bin build\pro2hd\chitu_pro2_pro2hd_bankA.bin
    ```
  - **Linux**：
    ```sh
    python3 tools/flash_safe.py --sudo --device /dev/sg0 flash --backup backup_1m.bin \
      build/pro2hd/chitu_pro2_pro2hd_bankA.bin
    ```

> **刷机与换版本后必须注意：删除主机端旧蓝牙绑定**
> - **首次从原厂固件刷入本固件**、**在标准双蓝牙版与 Xbox 低延迟蓝牙版之间互刷**，或**执行退回原厂**后，请先在 Windows、macOS、iPadOS、iOS、Android 或 Switch 的系统蓝牙列表里**删除或忽略旧的手柄设备**，再切到目标档位长按 `CFG` 2 秒或 `CFG + Home` 2 秒重新配对；Switch 也可在 `NS` 档插线连底座一键重绑。
> - **同版本日常重刷或升级**时，手柄内部改键、宏、校准与绑定区原则上保留；但若主机缓存了旧的蓝牙描述符或密钥，出现连不上、连上秒断、按键错位或 App 读数异常，同样先在主机端删除旧蓝牙记录再重新配对即可解决。

### 第 3 步：随时 10 秒退回原厂固件

先插上 USB-C 线进入 `BR23UBOOT1.00`，再执行一键回退。工具会先现场核验 B 区原厂恢复固件完整无损，再清掉 A 区引导头；重启后立刻回到原封不动的 B 区原厂固件，原厂设置和校准毫发无损：

- **免 Root 安卓手机**：在 **Chitu Flasher**「日常维护」页点击 **「一键回滚至原厂固件」** 并确认。
- **Windows 10 / 11**，以管理员权限打开终端：
  ```powershell
  python tools\flash_safe.py rollback
  ```
- **Linux**：
  ```sh
  python3 tools/flash_safe.py --sudo --device /dev/sg0 rollback
  ```

> **退回原厂后的提示**：退回原厂固件后，CFW 提供的 `X + Y + Home`、`usb-uboot` 与 `ble-ota --uboot` 免拆进刷机模式入口会随 A 区清除而失效；日后如需再次刷回本固件，重新走第 1 步的安卓 App / PC 无线引导或使用 `USB_KEY` 即可。

<details>
<summary><b>展开查看：Mac 刷机办法，以及刷完 CFW 后进入刷机模式的 4 种方法</b></summary>

- **Mac 用户**：macOS 可以正常编译固件、跑自动化测试和发蓝牙无线引导或软进指令，但系统自带的存储驱动会独占 `BR23UBOOT1.00` 磁盘，导致用户态刷机工具没法直接读写。备份、锁定恢复区和刷机请使用免 Root 安卓手机 `Chitu Flasher`、Windows、Linux，或者 Mac 里的 Linux 虚拟机直通 USB 执行 `flash_safe.py`。
- **已经刷入本固件后，随时可以通过以下 4 种方式重新进入刷机模式**：
  1. **物理组合键**：插 USB 线，持续按住 **`X + Y + Home` 满两秒**——约 0.2 秒亮紫灯是预警不要松手，按满两秒待 4 颗玩家灯全亮自动重启即进。
  2. **USB 命令行**：`python3 tools/chitu_ota.py usb-uboot`，适用于已解锁隐藏 CDC 串口 `1209:5242`，或在 Linux 下拨至 `NS` 档直连 USB。
  3. **蓝牙命令行**：`python3 tools/chitu_ota.py ble-ota --uboot`，需提前插好目标电脑的 USB-C 线且手柄不在 `OFF` 档。
  4. **测试工具或诊断串口**：`chitu-regress reboot --target uboot`，或在隐藏串口终端直接输入 `uboot`。

</details>

---

## 给开发者：本地编译与实机回归测试

### 1. 一键拉取依赖并编译

仓库里不含任何闭源二进制文件。运行 `make fetch-deps` 会自动下载并校验 `pi32v2-llvm` 工具链、杰理官方开源 SDK 和刷机工具到 `./third_party/`，支持 macOS Apple Silicon、Linux 与 Windows WSL2：

```sh
# 拉取编译工具链、SDK 和刷机工具
make fetch-deps

# 一次编译标准双蓝牙版与 Xbox 低延迟蓝牙版，也可用 CFG_SOURCE=backup_1m.bin 提取原机配置块
make editions

# 运行主机 C 单元测试与 ELF 静态安全检查
make test

# 编译 AC6951C V1.1 红板开发板固件
make BOARD=devboard all
```

### 2. 跨平台实机测试工具

[`tools/chitu-regress/`](tools/chitu-regress/README.md) 是用 Rust 写的单文件测试工具，零运行时依赖，已在 Windows 11、Linux、macOS 26.5 和安卓 Root 手机实测跑通：

```sh
# 运行 26 项桌面协议单测并编译本地工具，也可用 make regress-cross 交叉编译 7 平台发行包
make regress-test && make regress-cli

# 常用实机测试命令
chitu-regress scan --ble                              # 扫描有线与蓝牙设备
chitu-regress hil                                     # 8 项硬件在环门禁检查
chitu-regress switch --test-nfc                       # Switch 有线、6 轴体感、HD 震动与 NFC
chitu-regress xbox                                    # Xbox 有线 1000 Hz 与震动测试
chitu-regress kr --transport usb                      # 莫派 App 协议测试，也支持 --transport ble
chitu-regress reboot --target cdc --kr-transport usb  # 免手动切换诊断串口或刷机模式
```

> Linux 普通用户免 `sudo` 运行：把 [`tools/chitu-regress/99-chitu-pro2.rules`](tools/chitu-regress/99-chitu-pro2.rules) 复制到 `/etc/udev/rules.d/`，再执行 `sudo udevadm control --reload-rules && sudo udevadm trigger`。

- **免 Root 安卓端一站式刷机 App**：[`tools/chitu-flasher-android/`](tools/chitu-flasher-android/README.md) 基于 Kotlin、原生 `BluetoothGatt` 与 `UsbManager` 原始 BOT SCSI 编写，支持中 / 英文界面一键切换，单台未 Root 安卓手机即可闭环完成原厂固件无线首次刷入、USB-C OTG 锁定恢复区并保存 1 MiB 备份、日常 3 秒换版与一键回滚，并内置局域网 MCP 自动化桥接 `chitu_android_mcp.py`。
- **iPhone / iPad / macOS 原生验收 App**：[`tools/chitu-regress-ios/`](tools/chitu-regress-ios/README.md) 基于 SwiftUI、苹果原生 `GameController`、`GCMotion` 6 轴体感、`CoreHaptics` 四马达独立震动与 `CoreBluetooth` `kr` 协议编写，支持隔空投送 AirDrop 导出报告，并内置局域网 MCP 远程控制服务与 Bonjour 自动发现，配对手柄后可由电脑端 Agent 直接远程执行全部验收。

---

## 目录结构与文档导航

```text
chitu-pro2-cfw/
├── boards/               # Pro2-HD 与 AC6951C 开发板引脚定义
├── include/ & src/       # USB 驱动、双模蓝牙、协议栈、外设驱动、输入引擎与安全存储
├── ld/pro2hd.ld          # BR23 链接脚本与 ROM 符号表
├── tests/                # 宿主机 C 单元测试套件
├── tools/                # 依赖拉取、打包校验、防呆刷机、静态审计与跨平台测试工具
└── docs/                 # 用户说明书、架构设计、硬件引脚与各子系统技术文档
```

<details>
<summary><b>展开查看主要源码模块清单</b></summary>

- **板级与启动**：`boards/board_{pro2hd,devboard}_cfg.h`、`src/startup.S`、`src/crt_init.c`、`src/br23_irq.c`
- **USB 有线**：`src/usb_core.c`、`src/usb_xbox360.c`、`src/usb_xbox_gip.c`、`src/usb_switch1.c`、`src/usb_cdc.c`
- **双模蓝牙与协议**：`src/bt_sdk_glue.c`、`src/bt_core.c`、`src/bt_edr_switch1.c`、`src/bt_edr_switch_wake.c`、`src/bt_edr_xbox.c`、`src/bt_ble_hogp.c`、`src/bt_ble_kr.c`、`src/switch1_proto.c`
- **硬件驱动**：`src/hw_input.c`、`src/hw_imu.c`、`src/hw_nfc.c`、`src/hw_haptics.c`、`src/hw_led.c`、`src/hw_dock.c`、`src/hw_power.c`、`src/hw_nvram.c`
- **输入引擎与安全存储**：`src/cfw_input_engine.c`、`src/bt_bond_store.c`、`src/cfw_cfg_store.c`、`src/cfw_ota.c`、`src/main.c`
- **工具链与测试**：`tools/fetch_deps.py`、`tools/pack_chitu.py`、`tools/flash_safe.py`、`tools/chitu_ota.py`、`tools/elf_audit.py`、`tools/hil_gate.py`、`tools/chitu-flasher-android/`、`tools/chitu-regress/`、`tools/chitu-regress-ios/`

</details>

- **[用户使用说明书](docs/user-manual.md)**：按键说明、模式切换、灯效速查、App 配套、校准与刷机步骤
- **[更新日志](CHANGELOG.md)**：完整版本变更记录
- [架构设计与开发里程碑](docs/architecture.md)
- [macOS Apple Silicon 工具链适配指南](docs/toolchain-macos.md)
- [Pro2-HD 完整硬件引脚与外设映射](docs/hardware-bsp.md)
- [HD 线性马达波形合成说明](docs/haptics-dac.md)
- [Switch 1 Pro 协议与 NFC 说明](docs/protocol-switch-nfc.md)
- [Switch 2 Pro 协议进展笔记](docs/protocol-switch2-notes.md)
- [LED 12 级状态机复刻](docs/led-state-machine.md)
- [低功耗休眠与唤醒链](docs/power-sleep.md)
- [Flash 双区与参数区布局](docs/storage-vm.md)

---

## 开源协议与免责声明

本项目所有自研代码、链接脚本、工具和文档均基于 **GNU General Public License v3.0 / GPL-3.0-or-later** 开源，详见 [LICENSE](LICENSE)。仓库不打包也不分发任何芯片原厂闭源库或厂商固件。

> **免责声明**：本项目为独立社区开源固件，与莫派 Mobapad、Nintendo、Microsoft、杰理科技均无任何官方关联，文中商标归各自权利人所有。刷写第三方固件存在固有风险，首次刷机请务必通过 `tools/flash_safe.py normalize` 或 `backup` 保存完整 1 MB 原始备份；本固件按 GPL-3.0 协议按现状提供，不承担任何硬件损坏或数据丢失责任。
