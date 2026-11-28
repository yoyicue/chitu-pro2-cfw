# Switch 2 Pro 协议社区进展与 Pro2-HD CFW 适配评估

> **调研日期**：2026-11-25  
> **目标设备**：Nintendo Switch 2 Pro Controller，`VID:PID = 057E:2069`  
> **用途**：为 [architecture.md](architecture.md) 的 v2.0 `switch2_pro` 插件槽沉淀社区公开协议边界与硬件可行性结论。

---

## 1. 总体成熟度结论

截至 2026 年底，社区对 Switch 2 Pro 协议的公开研究已覆盖约 **80% 至 90%** 的通信细节：
- **主机侧驱动**：有线 USB 已被 **SDL3 `SDL_hidapi_switch2.c`** 与 **Linux 内核**原生支持；无线 BLE 已有多个跨平台用户态桥接方案可用。
- **设备侧模拟**：广播唤醒信标 Wake Beacon 已有 ESP32 复现案例，但完整的 BLE 加密配对、SPI 校准检验及主机系统升级后的边界兼容性仍在社区迭代中，需要配合真实 Switch 2 主机联调。

---

## 2. 相比 Switch 1 Pro 的底层协议变化

| 维度 | Switch 1 Pro `057E:2009` | Switch 2 Pro `057E:2069` |
|---|---|---|
| **无线传输层** | 经典蓝牙 BR/EDR，L2CAP `0x11/0x13` 加 SDP | **纯 BLE 私有 128-bit UUID GATT 服务**，如 `ab7de9be-...`，不走标准 BLE HOGP `0x1812` |
| **有线初始化** | `0x80` → `0x81` HID 握手 | 上电默认静默休眠，需主机经 **WinUSB / Vendor Bulk** 下发初始化唤醒命令后才开始吐帧 |
| **输入报告与回报率** | `Report ID 0x30`，USB 约 125 Hz / BT 约 60 Hz | **`Report ID 0x09`**，约 **250 Hz / 4 ms** 轮询，新增 **C 键 Chat** 与背键位域，部分模式涉及 `0x05` 辅助报告 |
| **震动输出** | `Output 0x01 / 0x10` 8 字节双频 HD 震动 | **`Output 0x02`** 新版 HD 震动载荷 |
| **休眠唤醒主机** | 经典蓝牙向已绑定主机发页寻呼 Page | **31 字节 BLE Manufacturer Data 唤醒信标**，无需经典蓝牙 |

---

## 3. 已公开的关键协议细节

### 3.1 有线 USB `057E:2069`
- **唤醒机制**：插线枚举后默认处于低功耗静默态，必须收到主机通过 WinUSB / Vendor Bulk 发送的初始化唤醒命令后才启动数据流。
- **标准输入报告 `Report ID 0x09` 约 250 Hz**：
  - `Offset 0`：Report ID = `0x09`
  - `Offset 1`：帧计数器，约每 4 ms 递增
  - `Offset 2`：常量标识 `0x23`
  - `Offset 3..5`：扩展按键位域，含标准键、背键及新增 **C 键**
  - 后续字节：摇杆轴数据与高频 6 轴 IMU 数据，配合 SPI 校准表换算。
- **震动**：经 **HID Output Report `0x02`** 下发。

### 3.2 无线 BLE 私有 GATT 与主机唤醒信标
- **PC 与 Linux 蓝牙栈默认识别原因**：Switch 2 Pro 不暴露标准 `0x1812` HOGP，而是使用任天堂私有 128-bit UUID GATT 特征；社区工具如 `switch2-controllers-linux`、`ns2pro-bridge`、`switch2bridge-macos` 多通过原始 L2CAP ATT Socket 直接通信并映射为 `uinput` 或虚拟 USB 设备。
- **31 字节 BLE 广播与唤醒包 `ADV_IND` Manufacturer Data**：
  - 内嵌任天堂 `VID 0x057E` 与 Pro Controller 2 `PID 0x2069` 小端序；
  - **`Byte 16` 状态与唤醒标志**：`0x00` 为常规广播或配对模式，**`0x81` 为唤醒休眠中的 Switch 2 主机**；
  - **`Byte 17..22`**：目标 Switch 2 主机的 6 字节蓝牙 MAC 反序，常规配对态填全 `0x00`；
  - **认证机制**：唤醒信标依赖已建立的 **BLE Bonding** 关系作为合法性门槛。

---

## 4. 社区核心开源参考项目

| 项目或来源 | 核心参考价值 |
|---|---|
| `ndeadly/switch2_controller_research` | BLE GATT 特征布局、`ADV_IND` 三态广播格式与 SPI 镜像研究文档 |
| `alexvnesta/switch2controller` | ESP32 BLE 唤醒信标与配对握手实现 |
| `SDL3` `SDL_hidapi_switch2.c` | 跨平台有线初始化、按键、摇杆、6 轴与震动解析权威实现 |
| `Cookiekira/ns2pro-bridge` | Linux BLE 到虚拟有线 USB `057E:2069` 桥接 |
| `Altureus/Windows-Switch2-Pro-Controller` `procon2` | Windows WinUSB 唤醒、`0x09` 报告解析与 `0x02` 震动实现 |

---

## 5. 对 Pro2-HD AC6951C / BR23 的可行性与排期评估

1. **硬件能力完全满足**：
   - BR23 的 `btctrler.a` 与 `btstack.a` 原生支持自定义 128-bit 私有 BLE GATT 服务与自定义 31 字节 Manufacturer Data 广播，具备发送 `0x81` 唤醒信标与运行私有 GATT 的全部硬件能力；
   - BR23 的 `JL_USB` 硬件支持多端点 Vendor Bulk 加 HID 复合接口，可满足有线唤醒与 250 Hz 上报；
   - Pro2-HD 带有实体背键与组合键，可在逻辑层映射 Switch 2 新增的 **C 键** 与背键。
2. **开发节奏**：
   - Switch 2 主机向下兼容 **Switch 1 Pro `057E:2009`**，当前 v1.00 已完成 Switch 1 Pro 与 Xbox 双蓝牙、有线全功能闭环；
   - 待具备真 Switch 2 主机联调条件后，直接在既有 USB 与 BLE 协议层挂入 `usb_switch2_pro` 与 `ble_switch2_pro` 插件即可。
