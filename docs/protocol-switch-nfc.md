# Mobapad Pro2-HD Switch 蓝牙与 USB 协议、虚拟 SPI Flash 及 NFC / Amiibo 规范

> **定位**：任天堂 Switch 1 Pro 原生兼容技术参考手册，涵盖有线握手、子命令、虚拟 SPI 参数、6 轴体感与 Amiibo / NTAG215 读写。  
> **对应源码**：[src/switch1_proto.c](../src/switch1_proto.c)、[src/usb_switch1.c](../src/usb_switch1.c)、[src/bt_edr_switch1.c](../src/bt_edr_switch1.c)、[src/hw_nfc.c](../src/hw_nfc.c)。

---

## 1. Switch `0x01` 子命令协议

Switch 主机通过蓝牙或 USB 发送 **Output Report `0x01`**，前 9 字节为包序号加 8 字节 HD 震动载荷，第 10 字节为子命令码；手柄通过 **Input Report `0x21`** 应答，其中 `b[13]` 为 ACK 状态、`b[14]` 回显子命令码、`b[15..]` 为应答数据：

| 子命令码 | Switch 协议名称 | CFW 处理行为与应答 |
|---:|---|---|
| **`0x01`** | Bluetooth Manual Pairing | 处理有线插底座一键配对步骤 1..4，记录 Switch 主机蓝牙 MAC 至独立绑定区 `0x0F0000` 并返回配对挑战应答 |
| **`0x02`** | Request Device Info | 返回固件版本、手柄类型 `0x03` 即 Pro Controller、6 字节 `0x58` 身份 MAC 与配色启用标志 |
| **`0x03`** | Set Input Report Mode | 支持 `0x30` 标准含 6 轴全量报告、`0x31` 362 字节含 NFC / IR MCU 载荷、`0x3F` 精简模式 |
| **`0x04`** | Trigger Buttons Elapsed Time | 返回 ACK `0x83, 0x04` |
| **`0x10`** | **SPI Flash Read** | 返回虚拟 SPI 校准与配色模板，详见第 2 节 |
| **`0x11`** | **SPI Flash Write** | 支持主机或工具写入 `0x6050` 手柄配色等虚拟区域 |
| **`0x21`** | **Set NFC/IR MCU Config** | 返回 36 字节标准 MCU 配置应答，支持固件与 NFC 模块就绪协商 |
| **`0x22`** | **Set NFC/IR MCU State** | 切换 MCU 休眠、待机与 NFC 轮询工作态 |
| **`0x30`** | **Set Player Lights** | 更新 P1–P4 玩家编号灯常亮与闪烁掩码，对应 `PC5/PC4/PC3/PC2` |
| **`0x38`** | **Set HOME Light** | 解析 Switch 下发的 HOME 指示灯状态并联动 LOGO 提示 |
| **`0x40`** | **Enable IMU** | 参数 `1` 时开启 6 轴陀螺仪与加速度计连续 3 槽数据上报 |
| **`0x48`** | Enable Vibration | 开启 HD 震动通道，配合 `0x01` 与 `0x10` 8 字节震动载荷 |
| **`0x50`** | **Get Regulated Voltage** | 返回换算后的电池工作电压字段 |

### 1.1 Switch 1 Pro USB 有线握手协议 `0x80` / `0x81`

Switch 底座、Linux `hid-nintendo`、macOS SDL、Steam 与 Moonlight 通过 USB `057E:2009` 枚举成功后，不会直接收发 `0x30` 报告，而是先执行 `0x80` 下发与 `0x81` 回复的初始化握手：

| Host 下发 `EP1 OUT` | 协议语义 | 手柄回复 `EP1 IN` 64 字节补零 | 说明 |
|---|---|---|---|
| **`80 01`** | Request MAC / Type | `81 01 00 03 <6B MAC_LE>` | `0x03` 表示 Pro Controller；Switch 身份 MAC 第 3 字节派生为 `0x58` |
| **`80 02`** | Handshake | `81 02 00 03 <6B MAC_LE>` | 握手应答，建连与提速后各发 1 次 |
| **`80 03`** | Set 3Mbps Baudrate | `81 03 00 ...` | 模拟原装桥接提速，随后主机再发 `80 02` 复核 |
| **`80 04`** | Disable USB Timeout | `81 04` 或进入直通态 | 进入纯 USB HID 通信态，此后完全复用上表 `0x01` 子命令、`0x10` 震动与 `0x30`/`0x31` 64 字节输入报告，每帧含 3 槽 6 轴数据 |
| **`80 05`** | Re-enable USB Timeout | — | 退出纯有线锁态 |

### 1.2 CFW 修复的三项原厂 USB 兼容性缺陷

1. **标准 `DEVICE_QUALIFIER` STALL**：EP0 收到 `GET_DESCRIPTOR` 请求 `DEVICE_QUALIFIER` 时返回规范 STALL，彻底根治 Android 与部分 Linux 主机枚举 `-110` 断流问题。
2. **标准 `EP1 OUT 0x01` 端点**：将中断 OUT 端点严格对齐正版 Switch Pro 的 `0x01`，兼容未修改版 Moonlight、Steam、Linux `hid-nintendo` 与 macOS。
3. **虚拟 SPI `0x603D` 范围修正**：摇杆 `below`/`above` 均规范填 `0x7FF` 即 `2047`，避免超过 Moonlight `SwitchProCodec` 校验上界。

---

## 2. 虚拟 SPI Flash 应答规范

Switch 主机连接 Pro Controller 后会通过子命令 `0x10` 连续读取出厂与用户校准区域。每条回复前 7 字节为 `ACK=0x90, SUB=0x10, ADDR_LE[4], LEN`：

| SPI 地址 | 长度 | 应答数据规范 | 语义说明 |
|---|---:|---|---|
| **`0x6000`** | `0x10` | 16 字节序列号区 | 出厂序列号 |
| **`0x6020`** | `0x18` | `origin=(0,0,0)`、`acc_sens=16384`、`gyro_sens=13371` | 出厂 6 轴 IMU 校准；驱动层已完成包含 Z 轴 `1.000g` 重力基准的精确扣偏，因此直接上报零偏干净值 |
| **`0x603D`** | `0x19` | `ff f7 7f 00 08 80 00 08 80 00 08 80 00 08 80 ff f7 7f ff ...` | 出厂双摇杆校准，理想 12-bit 中心 `0x800=2048`，单边满量程 `0x7FF=2047` |
| **`0x6050`** | `0x0D` | 机身 `#323232`、按键 `#FFFFFF`、左握把、右握把 RGB | 手柄在 Switch 界面显示的配色，支持动态覆盖 |
| **`0x6080`** | `0x18` | `50 fd 00 00 c6 0f 0f 30 61 96 30 f3 d4 14 54 41 15 54 c7 79 9c 33 36 63` | 标准 Pro Controller 摇杆死区与死角参数 |
| **`0x6098`** | `0x12` | `0f 30 61 96 30 f3 d4 14 54 41 15 54 c7 79 9c 33 36 63` | 摇杆扩展参数 |
| **`0x8010`** | `0x16` | 无用户覆盖时返回全 `FF` | 用户摇杆校准区 |
| **`0x8026`** / **`0x8028`** | `0x1A` / `0x18` | 同步干净 6 轴校准模板 | 用户 IMU 校准区 |

---

## 3. NFC / Amiibo 读卡器与 Switch `0x31` MCU 桥接

Pro2-HD 内置一颗兼容 `MFRC522` / `FM17522` 的 13.56 MHz ISO14443A 读卡芯片，经软件 4 线 SPI 挂载在 `PA2` `SCK`、`PB6` `CS` 低有效、`PB9` `MOSI`、`PB7` `MISO`，与 6 轴 IMU 共享 `PB7`/`PB9` 并通过总线互斥锁分时独占。

### 3.1 MFRC522 射频初始化与防干扰读卡

- **上电 31 对射频参数**：驱动初始化写入完整 31 对板载天线匹配寄存器，核心包括 `TxControlReg 0x14 = 0x83` 开启 TX1/TX2 载波、`TxASKReg 0x15 = 0x40` 设定 100% ASK 调制、`RFCfgReg 0x26 = 0x5F` 设定接收增益，以及 `0x2A..0x2D` 内部定时器配置。
- **静默接收窗口**：发帧期间先关闭无关数字噪声并采用动态静默 SPI 轮询窗口，防止数字信号耦合进 LNA；支持硬件 TX/RX CRC、1 ms `HLTA`、RF 断电重激活防死锁、NTAG215 7 字节 UID 识别、32 字节 `READ_SIG` 签名读取、`PWD_AUTH` 校验以及完整 540 字节 135 页读写。
- **按需供电**：退出 Amiibo 扫描后立即关闭 13.56 MHz 射频载波并切回 200 Hz IMU 采样。

### 3.2 Switch `0x31` 报告封装与 CRC-8-SMBUS

当 Switch 主机通过 `0x03` 切换至报告模式 `0x31`，并通过 Output Report `0x11` 发送 NFC 轮询与读页请求时，手柄拼装 **313 字节 MCU 载荷**，包含前 312 字节数据与末尾 1 字节 CRC-8-SMBUS 校验，多项式 `0x07`、初值 `0x00`：

- **`0x2A` NFC 状态包**：
  - `mcu[0..7]` 填 `2A 00 05 00 00 09 31 <nfc_state>`，`mcu[8..10]` 填 `00 00 00`。
  - 检测到 NTAG215 标签时，`mcu[11..15]` 填 `01 01 02 00 07`，`mcu[16..22]` 填 7 字节标签 UID。
- **`0x3A` NTAG215 读卡数据包**：按主机 `0x11` 请求中 `data[26..34]` 的 9 字节读页区间表分段封装：
  - **第 1 片 `mcu[3]=0x01`**：`mcu[0..2]` 为 `3A 00 07`，`mcu[5..6]` 编码分片长度与终包位 `0x08`——单包探测为 `08 40`，两包 540 字节全读为 `01 31`；`mcu[7..14]` 为 `02 00 00 00 01 02 00 07`，`mcu[15..21]` 为 7 字节 UID，`mcu[22..25]` 填 4 字节 `0x00`，`mcu[26..57]` 为 32 字节 ECC 签名，`mcu[58..66]` 回显 9 字节读区间，`mcu[67..311]` 放前 245 字节页数据。
  - **第 2 片 `mcu[3]=0x02`**：`mcu[0..2]` 为 `3A 00 07`，`mcu[5..6]` 为 `09 27` 即终包标志加 295 字节，`mcu[7..301]` 放剩余 295 字节页数据，两片合计完整 540 字节；每片连续发送 3 帧后转入 `0x2A` 完成态 `state=0x04`。

---

*相关文档：[hardware-bsp.md](hardware-bsp.md)、[haptics-dac.md](haptics-dac.md)、[architecture.md](architecture.md)。*
