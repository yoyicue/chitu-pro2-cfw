# Mobapad Pro2-HD 开源固件架构设计

> **目标硬件**：Mobapad Pro2-HD 赤兔 2 HD，硬件码 `0113A0`，主控杰理 AC6951C / BR23 / `pi32v2`，内置 1 MiB Flash。  
> **软件底座**：基于杰理官方开源 `fw-AC63_BT_SDK` `ac63_bt_sdk_release_v2.1.0` 提供的底层静态库，可通过 `make fetch-deps` 自动拉取并校验摘要至 `third_party/`，由 `tools/elf_audit.py` 在构建期自动核验 ABI 结构体偏移；全部业务协议、输入引擎、外设驱动与电源底座管理均为独立自研实现，支持 macOS arm64 与 Linux 原生 `pi32v2-llvm 23.1.6` LTO 构建。  
> **安全兜底**：双 Bank 隔离策略——Bank A `0x003000` 刷写 CFW，Bank B `0x07C000` 永久锁定保留官方 `0.22` 固件，绝不擦写 `uboot.boot`、原厂 VM `0x0F5000` 与 `key_mac` `0x0FFF40`。

---

## 1. 产品目标与核心边界

| 维度 | v1.00 已实现核心能力 | v2.0+ 扩展预留 |
|---|---|---|
| **有线 USB** | 默认 `PC` 档为 **Xbox 360 XInput** `045E:028E`，默认 1000 Hz，Windows、macOS、Linux、Android 全平台免驱即插即用加震动<br>可选 `mode gip` 切换 **Xbox Series GIP** `045E:0B12`，非 Xbox 主机免加密直通并带原生 Share 键<br>`NS` 档为 **Switch 1 Pro** `057E:2009`，支持完整 `0x80`/`0x81` 握手、`DEVICE_QUALIFIER` STALL、标准 `EP1 OUT 0x01`、`0x603D` `2047` 修复与 USB `kr` 通道<br>**隐藏 USB CDC 调试终端** `1209:5242`，`OFF` 档插线长按 `Home` 3 秒或发送 `kr 0x53/12` 解锁 | `usb_switch2_pro` Switch 2 Pro 有线支持 |
| **无线游戏双版本构建** | **标准双蓝牙版** `XBOX_BT=edr` 为默认推荐：Switch 1 Pro 经典蓝牙 `057E:2009` MAC `0x58` 加 Xbox Wireless 经典蓝牙 `045E:02E0` MAC `0x55`，**全程并发莫派 App BLE** `Mobapad-Pro2-HD` MAC `0x59`，双主机独立配对槽互不顶号<br>**Xbox Series BLE 低延迟版** `XBOX_BT=ble`：Switch 1 Pro 经典蓝牙加 **Xbox Series BLE HOGP** `045E:0B13` MAC `0x54`，实测 7.5 ms 峰值 203 Hz、原生 Share 键、4 马达扳机震动、`0x180F` 与 Report 4 系统电量；插 USB、切 `NS` 档或放底座待机时自动开启 App BLE | `ble_switch2_pro` Switch 2 无线支持 |
| **上位机配置与底座** | 完整兼容莫派 `kr` 协议约 53 条命令，支持 BLE `FF00` 与 USB `0x05/0x04` 双通道：20 键映射与连发、3×80 步机身与 App 宏、摇杆与扳机曲线、体感映射、灯光、回报率、校准、实时按键测试与 `0x53/10` 免拆进 UBOOT；完整支持充电底座自动启停 `PA0` 与 `PA8` 5 灯灯带 | 后续独立上位机与 iOS / iPadOS 测试工具 |
| **体感与 NFC** | 23 种以上 IMU 芯片自动探测与精准 6 轴自标定，自动修正只读 `VM37` 的 Z 轴重力偏置；`MFRC522` 加 `PB7/PB9` 互斥仲裁器实现真 Switch Amiibo NTAG215 540B 读写 | 高阶体感自定义扩展 |
| **触觉反馈** | Audio DAC `DACL/DACR` HD 线性马达合成，支持 Switch HD 双频波形与 Xbox 4 马达或左右握把映射，硬限制增益不超过 80% 即 `13107/16384` | 高级波形与扳机混音定制 |
| **开发与验机** | 编译期切换 `BOARD=devboard` 红板与 `BOARD=pro2hd` 真机，配套宿主机 C 单测 `make test`、ELF 静态审计、HIL 门禁与 4 平台 Rust 回归 CLI [tools/chitu-regress/](../tools/chitu-regress/README.md) | 持续扩展真机自动化回归矩阵 |

---

## 2. 系统总体分层架构

```mermaid
flowchart TD
    subgraph L0["L0 硬件抽象与板级层 HAL / BSP"]
        BSP_DEV["board_devboard_cfg.h 红板 V1.1"]
        BSP_PRO["board_pro2hd_cfg.h 真机 48 脚全外设与 PA0 底座检测"]
        SDK_BASE["fw-AC63_BT_SDK 底层静态库"]
    end

    subgraph L1["L1 输入采集、总线仲裁与底座感知"]
        KEY["hw_input.c 按键矩阵、三档拨杆与 12-bit 摇杆"]
        BUS["PB7/PB9 总线互斥仲裁器"]
        IMU["hw_imu.c 6 轴 IMU 软件 I2C 与精准 Z 轴标定"]
        NFC["hw_nfc.c MFRC522 软件 SPI 与 Switch 0x31 独占总线"]
        DOCK["hw_dock.c 充电底座状态机与拿起回连"]
    end

    subgraph L2["L2 统一状态与输入处理引擎"]
        ENG["cfw_input_engine.c 20 槽映射、连发、宏、曲线与体感映射"]
        STATE["gp_state_t 规范手柄状态"]
    end

    subgraph L3["L3 输出与反馈层"]
        DAC["hw_haptics.c Audio DAC HD 线性马达 80% 限幅"]
        LED["hw_led.c 12 级 LED 状态机与 PA8 5 灯底座灯带"]
    end

    subgraph L4["L4 多模协议与配置层"]
        USB["usb_core.c X360 1000Hz / GIP / Switch1 / CDC"]
        EDR["经典蓝牙 bt_edr_switch1.c 与 bt_edr_xbox.c"]
        BLE["BLE 引擎 bt_ble_kr.c 与 bt_ble_hogp.c"]
    end

    subgraph L5["L5 独立双区存储与电源管理"]
        NVM["bt_bond_store 0x0F0000 + cfw_cfg_store 0x0F2000 + 只读原厂区"]
        PWR["hw_power.c P33 8 步防漏电关断含 PA0 Hi-Z"]
    end

    L0 --> L1
    BUS --> IMU
    BUS --> NFC
    KEY & IMU & DOCK --> ENG --> STATE
    STATE --> USB & EDR & BLE
    USB & EDR & BLE --> DAC & LED
    BLE <--> NVM
    USB <--> NVM
    L5 --> L0
```

---

## 3. 五大关键架构与防冲突设计

### 3.1 双版本无线架构与多身份 MAC 隔离

CFW 沿用 `key_mac` 第 3 字节派生机制彻底隔离不同无线协议身份，防止主机 GATT 与 SDP 缓存碰撞，并在编译期通过 `XBOX_BT=edr` 或 `XBOX_BT=ble` 提供两种发行版，执行 `make editions` 可一次产出双版本：

| 无线身份 | 广播或 SDP 名称 | MAC 第 3 字节 | 所属版本与核心能力 |
|---|---|---|---|
| **Switch 1 Pro 经典蓝牙** | `Pro Controller` | `0x58` | 双版本标配：L2CAP `0x11/0x13` 与 SDP `057E:2009`，支持 6 轴、HD 震动、Amiibo NFC `0x31`、HOME 灯 `0x38` 与隔空唤醒主机 |
| **Xbox Wireless 经典蓝牙** | `Xbox Wireless Controller` | `0x55` | **标准双蓝牙版** `XBOX_BT=edr` 默认启用：修复 SDP 错位与轴序问题 `045E:02E0`，独立配对槽与 Switch 互不顶号，PC 无线游玩期间全程并发在线莫派 App BLE |
| **Xbox Series BLE HOGP** | `Xbox Wireless Controller` | `0x54` | **Xbox BLE 低延迟版** `XBOX_BT=ble`：PnP ID 为 `045E:0B13`、Appearance `0x03C4`、标准电池 `0x180F` 加 Report `0x04` 电池位域、HID Input `0x01`、Share `0x02`、4 马达扳机震动 Output `0x03`；BLE SM 加密配对，实测 7.5 ms 峰值 203 Hz 低延迟 |
| **莫派 App 配置通道** | `Mobapad-Pro2-HD` | `0x59` | `0xFF00` 服务免加密直通兼容官方 App，加 `0xFF10` 安全守卫；标准双蓝牙版在 `NS` 与 `PC` 有线无线全程并发在线，Xbox BLE 版在 USB 有线、`NS` 档及底座充电待机态自动切出 |

> **双版本分工原因**：BR23 单射频在 Xbox Series BLE 7.5 ms 高速加密回报同时强开第二路 BLE 并发广播会带来间隔抖动与部分主机配对冲突。拆分为 `XBOX_BT=edr` 随时连 App 改键版与 `XBOX_BT=ble` 极致 7.5 ms BLE 低延迟版后，两条路线都能保证稳定零丢帧。

### 3.2 USB 多模协议引擎

[src/usb_core.c](../src/usb_core.c) 按背面三档开关与诊断解锁状态动态切换 4 个内置 USB Profile：
1. **`usb_xbox360` `045E:028E`，`PC` 档有线默认主力**：标准 `FF/5D/01` 接口与 20 字节 XInput 报文，默认 **1000 Hz**，可在 App 切换 125、250、500 或 1000 Hz；Windows 10/11 `xusb22.sys`、Linux `xpad`、macOS 与 Android 全平台免驱即插即用并支持震动。
2. **`usb_xbox_gip` `045E:0B12`，可选 `mode gip`**：标准 GIP `FF/47/D0` 接口与 MS OS `XGIP10`，支持 Announce、Power Mode、Ack、LED、含原生 Share 键的 Input 与 Rumble；仅面向非 Xbox 主机，真 Xbox 主机需要微软加密认证芯片。
3. **`usb_switch1` `057E:2009`，`NS` 档有线**：203 字节标准 HID 描述符，完整实现 `0x80` 到 `0x81` 有线握手状态机与 USB `kr` 直连通道，详见 [protocol-switch-nfc.md](protocol-switch-nfc.md)，并同时解决三项常见兼容性缺陷：
   - 标准 `EP1 IN 0x81` 与 `EP1 OUT 0x01`，兼容未改版 Moonlight 与 Steam；
   - EP0 收到 `DEVICE_QUALIFIER` 请求时规范返回 STALL，根治 Android 与 Linux `-110` 断流；
   - 虚拟 SPI `0x603D` 摇杆 `below` 与 `above` 均设为 `0x7FF` 即 `2047`，避免越界。
4. **`usb_cdc` `1209:5242`，隐藏串口诊断终端**：日常不枚举；`OFF` 档插线长按 `Home` 3 秒或发送 `kr 0x53/12` 解锁，用于实时硬件自检、HIL 门禁与模式切换。

未来新增 `usb_switch2_pro` 或 `ble_switch2_pro` 时只需注册新协议实例，不动底层硬件驱动，详见 [protocol-switch2-notes.md](protocol-switch2-notes.md)。

### 3.3 传感器管线、`PB7/PB9` 互斥与物理标定

- **摇杆归一化**：[src/hw_input.c](../src/hw_input.c) 默认只读继承出厂 `VM ID 38` 4 轴校准表，实测真机物理范围约 `710..3260`，同时也支持用户重校准并存入 CFW 独立配置区；经单边线性映射、径向死区、三段折线曲线或方形轨迹后输出标准 16-bit 坐标。
- **6 轴 IMU 与精准 Z 轴标定**：[src/hw_imu.c](../src/hw_imu.c) 支持 23 种以上 IMU 芯片自动探测；静态自标定时在连续稳定窗口内对 6 轴全量扣偏，Z 轴扣除偏置并精准保留 `+1.000g` 重力基准，同时 Switch 虚拟 SPI `0x6020` 统一返回干净零偏模板，消除原厂约 `0.12g` 静态重力偏置。
- **`PB7/PB9` 分时仲裁**：[src/hw_nfc.c](../src/hw_nfc.c) 在正常游戏态保持总线归属 200 Hz IMU 采样；仅当 Switch `0x31` 协议进入 Amiibo 扫描读写时由互斥锁切给 `MFRC522`，完成后立即关闭 13.56 MHz 射频并恢复 I2C 空闲高阻态。

### 3.4 硬件安全红线与独立双区存储隔离

1. **线性马达保护红线**：[src/hw_haptics.c](../src/hw_haptics.c) 在写入 `JL_AUDIO` 缓冲区前强制硬饱和限幅不超过 `13107`，即满幅 `16384` 的 80%，任何异常主机震动包都无法击穿音圈安全上限。
2. **Flash 硬保护与独立 Ping-Pong 存储**，详见 [storage-vm.md](storage-vm.md)：
   - 永不擦写引导区 `0x000000..0x002FFF`、Bank B 官方 `0.22` 兜底区 `0x07C000..0x0D7FFF`、原厂 VM 分区 `0x0F5000..0x0FDFFF` 与 `key_mac` `0x0FF000..0x0FFFFF`；
   - 只读继承原厂 Audio DAC Trim、BT RF 校准、`key_mac`、IMU 与摇杆出厂校准；
   - CFW 全部可写数据落在独立双区扇区，均带单调序号、CRC-16 与写后回读校验，修改后 3 秒去抖落盘，关机重启前强制立即刷盘：
     - `0x0F0000..0x0F1FFF`，2 × 4 KB Ping-Pong，[src/bt_bond_store.c](../src/bt_bond_store.c) 保存蓝牙配对密钥与 NS / Xbox 独立主机 MAC；
     - `0x0F2000..0x0F3FFF`，2 × 4 KB Ping-Pong，[src/cfw_cfg_store.c](../src/cfw_cfg_store.c) 保存 20 键映射、连发、宏、曲线、灯效、回报率、`dock_wake` 与自定义校准覆盖。

### 3.5 硬件物理交互规范

全部用户态按键与灯效速查见 [user-manual.md](user-manual.md) 与 [led-state-machine.md](led-state-machine.md)：

| 交互场景 | 物理操作 | 固件行为 |
|---|---|---|
| **唤醒与回连主机** | 休眠态短按 `Home` | P33 唤醒，自动回连对应档位已绑定的 Switch 或 Xbox 主机，LOGO 1 Hz 慢闪 |
| **强制重新配对** | 长按 `CFG` 2 秒或 `CFG + Home` 2 秒，未连接时也可长按 `Home` 3 秒 | 断开旧连接进入可发现配对态，LOGO 2 Hz 快闪；Switch 建连后立即上报 `L`/`R` 响应主机激活 |
| **插线自动配对 Switch** | `NS` 档 USB 线插 Switch 底座 | 自动切至 Switch 有线模式并同步主机蓝牙 MAC，拔线即无线直连 |
| **充电底座自动启停** | 放上底座 `PB5=1` 且 `PA0=0` 且无 USB 枚举，或拿起手柄 | 开启 `dock_wake` 时放座自动断开游戏蓝牙、LOGO 转红灯充电或满电熄灭并点亮 `PA8` 5 灯流光灯带，保留 App BLE 预览灯效；拿起立即熄灭灯带并自动回连，详见 [src/hw_dock.c](../src/hw_dock.c) |
| **背面三档模式切换** | 拨动背面 3 档开关 `PA3`/`PC3` | 切换 `NS`、`OFF`、`PC` 模式，灯效遵循 [led-state-machine.md](led-state-machine.md) 12 级优先级状态机 |
| **摇杆与 6 轴标定** | 关机态 `- + A + Home` 校摇杆、`十字键上 + Home` 校 6 轴，或 App 内触发 | 6 轴算法含精准 Z 轴扣偏，校准结果写入 CFW 独立配置区 |
| **维护与救砖入口** | 插线长按 `X + Y + Home` 2 秒进 UBOOT；`OFF` 档插线长按 `Home` 3 秒解锁 CDC | 随时免拆进入 `BR23UBOOT1.00` 或隐藏 CDC 诊断终端 |

---

## 4. 仓库目录结构与双 Bank 构建刷写流

```text
chitu-pro2-cfw/
├── Makefile                     # BOARD=pro2hd|devboard, XBOX_BT=edr|ble, make fetch-deps|editions|test
├── ld/pro2hd.ld                 # XIP 0x01E000C0 + 25-bit PC 回绕 MaskROM 别名
├── boards/
│   ├── board_pro2hd_cfg.h       # Pro2-HD 48 脚硬件 BSP 含 PA0 底座检测与 PB11 供电锁存
│   └── board_devboard_cfg.h     # AC6951C V1.1 红板开发板 BSP
├── include/                     # 全部模块头文件
├── src/
│   ├── startup.S / crt_init.c / br23_irq.c / main.c
│   ├── hw_input.c / hw_imu.c / hw_nfc.c / hw_haptics.c / hw_led.c / hw_dock.c / hw_power.c / hw_nvram.c
│   ├── cfw_cfg_store.c / cfw_input_engine.c / cfw_ota.c / bt_bond_store.c
│   ├── usb_core.c / usb_xbox360.c / usb_xbox_gip.c / usb_switch1.c / usb_cdc.c
│   └── bt_sdk_glue.c / bt_core.c / bt_edr_switch1.c / bt_edr_xbox.c / bt_ble_hogp.c / bt_ble_kr.c / switch1_proto.c
├── tests/                       # 宿主机全模块 C 回归测试套件
├── docs/                        # 硬件、协议、架构、工具链与用户说明书
└── tools/
    ├── fetch_deps.py            # 一键拉取 pi32v2-llvm、fw-AC63_BT_SDK 与 cfg_tool.bin
    ├── pack_chitu.py            # app.bin -> isd 容器 -> ENC 0xA80F -> 32B Bank A 刷机包与校验
    ├── flash_safe.py            # 安全 UBOOT 备份、Bank A 刷写与 Bank B 一键回退
    ├── chitu_ota.py             # 免拆 BLE/USB 进 UBOOT 与镜像校验 CLI
    ├── elf_audit.py             # ELF 符号与内存 Flash 边界静态审计
    ├── hil_gate.py              # 8 项实机 HIL 门禁自动化验收脚本
    └── chitu-regress/           # 跨平台 Rust 回归测试 CLI，支持 Win / macOS / Linux / Android
```

### 双 Bank 零风险构建与刷测流程
1. 运行 `make fetch-deps && make editions && make test` 构建两个真机版本并跑完宿主机 C 单测与 `elf_audit.py`。
2. 运行 `python3 tools/chitu_ota.py ble-ota --uboot`，用普通 USB-C 线免拆进入 `BR23UBOOT1.00`。
3. 运行 `python3 tools/flash_safe.py backup --out backup_1m.bin` 完成首次全片 1 MiB 备份并校验。
4. 运行 `python3 tools/flash_safe.py flash --backup backup_1m.bin build/pro2hd/chitu_pro2_pro2hd_bankA.bin` 仅刷写 Bank A `0x003000`。
5. 随时运行 `python3 tools/flash_safe.py rollback` 擦除 Bank A 首 4 KB 选路头，10 秒无损切回 Bank B 官方 `0.22`。

---

## 5. 工程里程碑与完成状态

| 阶段 | 验证平台 | 核心交付物 | 状态 |
|---|---|---|---|
| **M0 底座与双 Bank 工具** | 红板 AC6951C V1.1 | `pack_chitu.py`、`startup.S`/`crt_init.c`/`br23_irq.c`、官方 `.a` LTO 闭环 | 已完成 |
| **M1 协议全栈打通** | 红板与真机 | USB 四模式、经典蓝牙 Switch1 与 Xbox、BLE HOGP 与莫派 `kr`、Audio DAC HD 震动 | 已完成 |
| **M2 真机 Bank A 与独立存储** | Pro2-HD 真机 | 全量按键矩阵、12-bit 摇杆、6 轴 IMU 精准 Z 轴标定、`0x0F0000`/`0x0F2000` 双区存储、P33 8 步软关机 | 已完成 |
| **M3 与 v1.00 全功能闭环** | 真机 + 跨平台回归 | 20 键映射连发宏、12 级 LED 与 `PA8` 灯带、充电底座状态机与 `PA0` 实机核验、真 Switch Amiibo NFC、`chitu-regress` 4 平台回归与双版本发行 | 已完成，双版本零警告编译、宿主机测试与实机 HIL G1–G8 全部 PASS |

---

## 6. 与官方 `0.22` 固件的核心差异

| 模块 | 官方 `0.22` | `chitu-pro2-cfw` v1.00 | 收益 |
|---|---|---|---|
| **USB Xbox 有线** | 私有 `2345:E06E`，设备类 `00/00/00` | 默认标准 **Xbox 360 XInput** `045E:028E` 1000 Hz 加可选 **Xbox Series GIP** `045E:0B12` | 全平台免驱即插即用，实测 1000.0 Hz 零丢帧与原生震动 |
| **USB Switch 有线** | OUT 端点 `0x02`、未 STALL `DEVICE_QUALIFIER`、`0x603D` `below=2048` | 标准 `EP1 OUT 0x01`、`DEVICE_QUALIFIER` STALL、完整 `0x80`/`0x81` 握手、`0x603D` `below=2047` 与 USB `kr` | 根治 Android / Linux `-110` 断流，连未改版 Moonlight 也能免 Root 直出 6 轴 |
| **无线 PC 与移动档** | 经典蓝牙 SDP 错位，无标准 BLE 电量服务 | 双版本按需选择：标准双蓝牙版修复 `045E:02E0` 且**全程并发 App BLE**；Xbox BLE 版提供 `045E:0B13` 7.5 ms 203 Hz、Share、4 马达扳机震动与原生电量 | 消除双身份错位，兼顾随时连 App 改键与极致 BLE 低延迟 |
| **6 轴 IMU 标定** | Z 轴残留约 `0.12g` 静置偏置 | 6 轴全校含 Z 轴 `1.000g` 精准基准，自动修正只读 `VM37` | 静置合加速度回归 `1.000g`，消除静态重力偏置 |
| **存储与刷机安全** | 无线 OTA 交替覆写双 Bank，配置写入 `VM ID 44` | Bank A 刷 CFW、Bank B 永留 `0.22` 兜底；原厂 `VM` 与 `key_mac` 只读，CFW 独立双区 `0x0F0000`/`0x0F2000` | 断电安全、零污染原厂参数、10 秒无损回退 `0.22` |
| **SDK 与构建链** | 旧版 SDK 与 Windows 私有工具链 | `fw-AC63_BT_SDK` 加 macOS / Linux 原生 `pi32v2-llvm 23.1.6` LTO、自动化单测与 Rust 回归 CLI | 全开源可复现编译，预留 Switch 2 Pro 扩展槽 |

### 远期扩展方向
- Switch 2 Pro `057E:2069` 原生协议插件，见 [protocol-switch2-notes.md](protocol-switch2-notes.md)
- iOS / iPadOS 原生 `GCController`、`CoreHaptics` 与 `CoreBluetooth` 自动化验收与报告导出工具
- 独立开源上位机客户端，支持虚拟 Amiibo 管理与高级波形自定义
