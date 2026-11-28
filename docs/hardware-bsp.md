# Mobapad Pro2-HD 完整硬件引脚与外设映射

> **目标硬件**：Mobapad Pro2-HD，硬件码 `0113A0`，主控为杰理 AC6951C / BR23 / `pi32v2`，LQFP48 7×7 mm 封装。  
> **配套实现**：[boards/board_pro2hd_cfg.h](../boards/board_pro2hd_cfg.h) 与 [src/hw_input.c](../src/hw_input.c)。

---

## 1. AC6951C LQFP48 完整 48 脚映射总表

物理脚号依据 `AC6951C Datasheet V1.7` Table 1-1，含双键合引脚标注 `PA5/PA4`、`PA2/PA1`、`PA0/PC7`。由于 LQFP48 有效 GPIO 数量紧张，板级电路采用了高密度分时复用设计：`PC0..PC5` 与 `PA12` 在 LED 驱动、低有效按键、高有效按键与模式开关之间三向复用；`PB6`、`PB7`、`PB9`、`PA2` 在 IMU 软件 I2C、NFC 软件 SPI 与按键扫描之间复用。编写驱动时必须遵循第 6 节的分时切换与防冲突时序。

| 脚号 | 芯片引脚名 | 类型 | 本机主功能 | 复用功能 | 驱动模块 |
|---:|---|---|---|---|---|
| **1** | `PB4` | I/O | 电池分压 ADC，通道 `AD_CH_PB4 = 7` | — | [src/hw_power.c](../src/hw_power.c) |
| **2** | `VBAT` | P | 电池电源输入 | — | 电源域 |
| **3** | `VDDIO` | P | 3.3V IO 电源输出 | — | 电源域 |
| **4** | `RTVDDD33` | P | RTC 域电源 | — | 电源域 |
| **5** | `PR1` | P33 I/O | 按键 `L` / `LB`，低有效 | 经 `P3_PORT_IN` bit1 读取 | [src/hw_input.c](../src/hw_input.c) |
| **6** | `PR0` | P33 I/O | 按键 `R` / `RB`，低有效 | 经 `P3_PORT_IN` bit0 读取 | [src/hw_input.c](../src/hw_input.c) |
| **7** | `PB3` | I/O | 扳机微动 `ZR` / `RT`，直读输入 | — | [src/hw_input.c](../src/hw_input.c) |
| **8** | `PB2` | I/O 高压 | 高压耐受脚，原厂长按复位脚 | 未用于按键扫描 | 系统复位 |
| **9** | `PB1` | I/O 上拉 | 按键 `Home` / `GUIDE`，低有效，内置上拉 | P33 下降沿开机唤醒源 | [src/hw_input.c](../src/hw_input.c) |
| **10** | `PB0` | I/O 高压 | 高压耐受脚，备用 | — | 电源域 |
| **11** | `BT_AVDD` | P | 蓝牙射频电源 | — | 射频域 |
| **12** | `BT_RF` | RF | 2.4 GHz 蓝牙天线 | — | 射频域 |
| **13** | `VSSIO` | P | 地 | — | 电源域 |
| **14** | `BT_OSCI` | I | 24 MHz 晶振输入 | — | 时钟域 |
| **15** | `BT_OSCO` | O | 24 MHz 晶振输出 | — | 时钟域 |
| **16** | `PC5` | I/O | 编号灯 1 Player 1，低有效 | 低有效键 `B` / `A`；高有效键 `L3` | [src/hw_led.c](../src/hw_led.c) |
| **17** | `PC4` | I/O | 编号灯 2 Player 2，低有效 | 低有效键 `X` / `Y`；高有效键 `R3` | [src/hw_led.c](../src/hw_led.c) |
| **18** | `PC3` | I/O | 编号灯 3 Player 3，低有效 | 低有效键 `Y` / `X`；高有效模式开关 PC 档 | [src/hw_led.c](../src/hw_led.c) |
| **19** | `PC2` | I/O | 编号灯 4 Player 4，低有效 | 低有效键方向键上；高有效扩展键 `M1` | [src/hw_led.c](../src/hw_led.c) |
| **20** | `PC1` | I/O | 辅助状态灯 1，低有效 | 低有效键方向键左；高有效扩展键 `M2` | [src/hw_led.c](../src/hw_led.c) |
| **21** | `PC0` | I/O | 辅助状态灯 0，低有效 | 低有效键方向键右；高有效扩展键 `CFG` | [src/hw_led.c](../src/hw_led.c) |
| **22** | `PA12` | I/O | 扩展状态灯，低有效 | 低有效键方向键下；高有效扩展键 `M3` | [src/hw_led.c](../src/hw_led.c) |
| **23** | `USBDM` | I/O 4 mA | USB D-，有线 HID / XInput / CDC | 硬件救援通道 DATA | [src/usb_core.c](../src/usb_core.c) |
| **24** | `USBDP` | I/O 4 mA | USB D+，有线 HID / XInput / CDC | 硬件救援通道 CLK | [src/usb_core.c](../src/usb_core.c) |
| **25** | `PA10` | I/O | 扳机微动 `ZL` / `LT`，直读输入 | — | [src/hw_input.c](../src/hw_input.c) |
| **26** | `PA9` | I/O | 备用 | — | — |
| **27** | `PA8` | I/O | 高有效按键与模式开关选通脚 | 充电底座 5 灯 WS2812 RGB 灯带数据 | [src/hw_led.c](../src/hw_led.c) |
| **28** | `PA7` | I/O | LOGO WS2812 RGB 数据，GRB 序 | 单色灯公共使能，键扫前拉低、刷新后拉高 | [src/hw_led.c](../src/hw_led.c) |
| **29** | `PA6` | I/O | 外置 12-bit 摇杆 ADC `CLK`，输出 | — | [src/hw_input.c](../src/hw_input.c) |
| **30** | `PA5`/`PA4` | I/O | `PA5` 为外置 12-bit 摇杆 ADC `DATA`，输入 | — | [src/hw_input.c](../src/hw_input.c) |
| **31** | `PA3` | I/O | 按键 `A` / `B`，低有效 | 高有效模式开关 NS 档 | [src/hw_input.c](../src/hw_input.c) |
| **32** | `PA2`/`PA1` | I/O | `PA2` 为 NFC 软件 SPI `SCK` | 低有效按键 `Capture` 截图 | [src/hw_nfc.c](../src/hw_nfc.c) |
| **33** | `PA0`/`PC7` | I/O | USB-C 与充电底座区分检测，无上下拉浮空输入 | `PA0=1` 为 USB-C 线，`PA0=0` 且 `PB5=1` 为充电底座；休眠置 Hi-Z | [src/hw_dock.c](../src/hw_dock.c) |
| **34** | `MIC` | I | 麦克风输入，未用 | — | — |
| **35** | `HPVDD` | P | 功放电源 | — | 音频域 |
| **36** | `DACVSS` | P | DAC 地 | — | 音频域 |
| **37** | `VCOM` | P | DAC 参考电压 | — | 音频域 |
| **38** | `DACVDD` | P | DAC 电源 | — | 音频域 |
| **39** | `DACL` | O | 左 HD 线性马达模拟输出 Audio DAC L | `JL_AUDIO->DAC_VL0` 低 16 位增益 | [src/hw_haptics.c](../src/hw_haptics.c) |
| **40** | `DACR` | O | 右 HD 线性马达模拟输出 Audio DAC R | `JL_AUDIO->DAC_VL0` 高 16 位增益 | [src/hw_haptics.c](../src/hw_haptics.c) |
| **41** | `FMIP` | I | FM 输入，未用 | — | — |
| **42** | `PB11` | I/O | 外设与功放 3.3V 供电使能 | 开机强驱拉高后 `PB3/6/7/8/9` 上拉全部生效 | [src/main.c](../src/main.c) |
| **43** | `PB10` | I/O | 备用 | — | — |
| **44** | `PB9` | I/O | IMU 软件 I2C `SDA` | NFC 软件 SPI `MOSI` | [src/hw_imu.c](../src/hw_imu.c) |
| **45** | `PB8` | I/O | 外置 12-bit 摇杆 ADC `CS` / `SYNC`，低有效输出 | — | [src/hw_input.c](../src/hw_input.c) |
| **46** | `PB7` | I/O | IMU 软件 I2C `SCL` | NFC 软件 SPI `MISO`；低有效键 `+` / `START` | [src/hw_imu.c](../src/hw_imu.c) |
| **47** | `PB6` | I/O | NFC 软件 SPI `CS`，低有效 | 低有效键 `-` / `BACK` | [src/hw_nfc.c](../src/hw_nfc.c) |
| **48** | `PB5` | I/O 高压 | VBUS 5V 充电与接入检测 | P33 上升沿插电唤醒源；MaskROM UART ISP 脚 | [src/hw_power.c](../src/hw_power.c) |

> **关于 `PA15` 的说明**：AC6951C LQFP48 封装并未引出 `PA15`，驱动中无需对该脚做实际扫描。

---

## 2. 按键扫描拓扑与逻辑位映射

### 2.1 14 路低有效按键

低有效按键在读到 `0` 时判定按下，读到 `1` 时判定松开。其中 `L` 与 `R` 接在 P33 电源域的 `PR1` 和 `PR0` 上，需要经 P33 寄存器 `P3_PORT_IN` 的 bit1 与 bit0 读取，不能按普通 `PA1`/`PA0` 处理。

| 序号 | 实际引脚 | 物理脚 | 逻辑按键 Switch / Xbox | 复用说明 |
|---:|---|---:|---|---|
| 0 | **`PR1`** P33 | 5 | `L` / `LB` | P33 独立读 |
| 1 | **`PR0`** P33 | 6 | `R` / `RB` | P33 独立读 |
| 2 | **`PB6`** | 47 | `-` / `BACK` | 复用 NFC `CS` |
| 3 | **`PC4`** | 17 | `X` / `Y` | 复用编号灯 2 |
| 4 | **`PC3`** | 18 | `Y` / `X` | 复用编号灯 3 |
| 5 | **`PA2`** | 32 | `Capture` / `Share` | 复用 NFC `SCK` |
| 6 | **`PB1`** | 9 | `Home` / `GUIDE` | 内置上拉，兼唤醒键 |
| 7 | **`PA3`** | 31 | `A` / `B` | 复用高有效开关 NS 档 |
| 8 | **`PC5`** | 16 | `B` / `A` | 复用编号灯 1 |
| 9 | **`PC1`** | 20 | 方向键左 | 复用辅助灯 1 |
| 10 | **`PA12`** | 22 | 方向键下 | 复用扩展灯 |
| 11 | **`PC2`** | 19 | 方向键上 | 复用编号灯 4 |
| 12 | **`PC0`** | 21 | 方向键右 | 复用辅助灯 0 |
| 13 | **`PB7`** | 46 | `+` / `START` | 复用 IMU `SCL` 与 NFC `MISO` |

### 2.2 高有效按键与背面三档模式开关

利用外围二极管隔离网络，在同一组 IO 上切换上下拉与 `PA8` 选通相位，可以在 `PC0..PC5`、`PA3`、`PA12` 8 根线上再复用出 `L3`、`R3`、背键与功能键以及背面三档拨动开关：

| 引脚 | 物理脚 | 高有效逻辑功能 | 说明 |
|---|---:|---|---|
| `PC4` | 17 | `R3` | 右摇杆下压 |
| `PC5` | 16 | `L3` | 左摇杆下压 |
| `PC0` | 21 | `CFG` 设置键 | 机身组合键修饰与配对键 |
| `PC2` | 19 | `GL` / `M1` | 左背键 |
| `PC1` | 20 | `GR` / `M2` | 右背键 |
| `PA12` | 22 | `M` / `M3` | 正面宏功能键 |
| `PC3` | 18 | 背面拨档 `PC` | 高电平时进入 PC / Xbox 档 |
| `PA3` | 31 | 背面拨档 `NS` | 高电平时进入 Switch 档 |

当 `PA3` 与 `PC3` 高有效采样均为 `0` 时，判定背面三档开关处于中间 **`OFF`** 档。

### 2.3 L2 / R2 机械微动扳机直读

Pro2-HD 采用机械微动扳机开关，由独立 GPIO 直接读取：
- **`ZL` / `LT`**：直读 `PA10` 第 25 脚。
- **`ZR` / `RT`**：直读 `PB3` 第 7 脚。
- 在 Xbox 模式下触发时输出满行程 `255` 或用户配置的扳机曲线映射值，未触发输出 `0`。

---

## 3. 摇杆外置 12-bit ADC 与电池片内 ADC

### 3.1 双霍尔摇杆外置 12-bit 采样协芯片

AC6951C 片内 SAR ADC 仅为 10-bit，而 Pro2-HD 霍尔摇杆分辨率为 12-bit，取值范围 `0..4095`，理论中心 `2048`。主机通过 3 根 GPIO 位模拟同步串行协议，每次从板载 12-bit 摇杆采样协芯片读取 13 字节帧：

- **硬件引脚**：
  - `PB8` 第 45 脚：`STICK_CS` / `SYNC`，输出，传输前拉低。
  - `PA6` 第 29 脚：`STICK_CLK`，输出时钟。
  - `PA5` 第 30 脚：`STICK_DATA` / `MISO`，输入，MSB-first，上升沿后采样。
- **13 字节帧格式**：
  - `buf[0..1]`：12-bit 小端通道 0，对应 **RX 右摇杆 X**。
  - `buf[2..3]`：12-bit 小端通道 1，对应 **RY 右摇杆 Y**。
  - `buf[4..5]`：12-bit 小端通道 2，对应 **LX 左摇杆 X**。
  - `buf[6..7]`：12-bit 小端通道 3，对应 **LY 左摇杆 Y**。
  - `buf[8..11]`：4 字节扩展数据，参与校验和。
  - `buf[12]`：8-bit 累加校验和，等于 `buf[0..11]` 之和取低 8 位；校验失败或全 0 丢弃整帧。
- **实测物理有效行程**：每台手柄的霍尔摇杆物理输出区间约为 `710..3260`，而非满幅 `0..4095`。驱动启动时自动只读继承原厂 `VM ID 38` 校准表或用户重新校准后的参数，按单边线性归一化到标准 16-bit 轴范围。

### 3.2 电池电压与充电状态检测

- **片内 10-bit SAR ADC**：`JL_ADC` 位于 `0x1E3100`，使用 3 个通道：
  1. `AD_CH_PB4 = 0x07`：`PB4` 第 1 脚外接电池分压电路，为主电量检测通道。
  2. `AD_CH_VBAT = 0x50000F`：片内 1/4 VBAT 采样。
  3. `AD_CH_PMU_VBG = 0x00000F`：片内基准电压，用于换算校准。
- **电源与底座区分**：
  - `PB5` 第 48 脚：VBUS 5V 接入检测，高电平表示已接 USB 线或放上充电底座。
  - `PA0` 第 33 脚：必须配置为无上下拉纯数字输入 `DIE=1, DIR=1, PU=0, PD=0`。插普通 USB-C 数据线时分压节点拉高读为 `1`，放上原装充电底座触点时读为 `0`。切忌开启内部下拉，否则高阻 USB-C 采样分压会被拉低导致误判在座。

---

## 4. IMU 软件 I2C 与 NFC 软件 SPI 共用总线

板载 6 轴 IMU 典型芯片为 ST `LSM330TR`，7-bit I2C 地址 `0x6B`，写地址 `0xD6`、读地址 `0xD7`，同时也兼容 23 种以上同类 IMU 芯片自动探测；板载 NFC 读卡芯片兼容 `MFRC522` / `FM17522`。两者共用 `PB7` 与 `PB9` 两根线：

| 引脚 | 物理脚 | IMU 软件 I2C | NFC 软件 4 线 SPI | 按键复用 |
|---|---:|---|---|---|
| `PB7` | 46 | `IMU_SCL` | `NFC_MISO` | `+` / `START` |
| `PB9` | 44 | `IMU_SDA` | `NFC_MOSI` | — |
| `PA2` | 32 | — | `NFC_SCK` | `Capture` |
| `PB6` | 47 | — | `NFC_CS`，低有效 | `-` / `BACK` |

- **MFRC522 寻址规则**：读寄存器发送高位置 1 的地址字节 `((reg << 1) & 0x7E) | 0x80`，写寄存器发送 `(reg << 1) & 0x7E`。
- **互斥原则**：正常游戏态总线归属 IMU 并以约 200 Hz 采样；仅当 Switch `0x31` 协议开启 Amiibo 读卡时拉低 `PB6` 接管总线，操作结束后立刻拉高 `PB6`、关闭 13.56 MHz 射频并恢复 IMU I2C。详见 [src/hw_imu.c](../src/hw_imu.c) 与 [src/hw_nfc.c](../src/hw_nfc.c)。

---

## 5. HD 线性马达 Audio DAC 驱动

Pro2-HD 未使用 MCPWM，而是通过 AC6951C 片内立体声 **Audio DAC** 经板载音频功放直接驱动左右两颗 ALPS 宽频线性马达，与 Switch Pro 手柄 HD 震动同架构：

- **Pin 39 `DACL`**：左 HD 线性马达模拟输出，硬件数字增益对应 `JL_AUDIO->DAC_VL0` 地址 `0x1E2F20` 的低 16 位。
- **Pin 40 `DACR`**：右 HD 线性马达模拟输出，硬件数字增益对应 `JL_AUDIO->DAC_VL0` 的高 16 位。
- **硬件安全上限**：满量程为 `16384`，驱动层硬限幅 `<= 13107` 即 80%，并禁止任何非零直流偏置。详见 [haptics-dac.md](haptics-dac.md)。

---

## 6. LED 3 路输出与分时复用防冲突准则

Pro2-HD 共有 3 路物理灯光输出，完整状态机见 [led-state-machine.md](led-state-machine.md)：
1. **LOGO RGB 灯**：`PA7` 第 28 脚，单颗 WS2812，GRB 顺序，800 kHz 位模拟驱动，发送期间关闭中断。
2. **底座 5 灯 RGB 灯带**：`PA8` 第 27 脚，WS2812，GRB 顺序，800 kHz 位模拟驱动，仅在检测到充电底座在座或诊断强制开启时驱动，复位后输出低电平防止串扰。
3. **7 颗单色指示灯**：低电平有效，其中 `PC5`、`PC4`、`PC3`、`PC2` 分别对应玩家灯 P1、P2、P3、P4，`PC0`、`PC1`、`PA12` 为辅助与扩展状态灯。

### 驱动开发的 4 条硬件铁律
1. **LED 与按键分时窗口**：`PC0..PC5` 与 `PA12` 平时保持推挽输出以维持 LED 亮度；每次扫描按键前先切换为输入与对应上下拉，等待 2 至 5 µs 电平稳定后采样，采样完成立即恢复 LED 输出，占空比大于 95%，肉眼无闪烁。
2. **IMU、NFC 与按键互斥**：访问 IMU I2C 时保持 `PB6` 为高电平；访问 NFC SPI 时暂停 IMU 轮询；扫描 `PB6`、`PB7`、`PA2` 按键前先确保两条总线空闲。
3. **WS2812 关中断时长控制**：发送单颗 LOGO 数据需约 30 µs，发送 5 颗灯带数据需约 150 µs，必须控制在蓝牙 Sniff 容限内并避免阻塞摇杆采样。
4. **上电供电与复位保护**：开机先强驱拉高 `PB11` 使能外设 3.3V 供电并等待 45 ms 稳压后再依次探测 IMU、Audio DAC 与 MFRC522，可避免冷启动探测失败。

---

## 7. 板级配置文件参考

完整 BSP 定义位于 [boards/board_pro2hd_cfg.h](../boards/board_pro2hd_cfg.h)，核心引脚宏如下：

```c
/* 1. 独立直连外设引脚 */
#define PIN_VBAT_ADC            IO_PORTB_04     /* Pin 1,  AD_CH_PB4 (7) */
#define PIN_VBUS_DET            IO_PORTB_05     /* Pin 48, VBUS 5V 检测 (PU=0, PD=0) */
#define PIN_DOCK_USB_SENSE      IO_PORTA_00     /* Pin 33, USB-C=1 / 充电底座=0 (PU=0, PD=0) */
#define PIN_PWR_EN              IO_PORTB_11     /* Pin 42, 外设与功放 3.3V 供电使能 */
#define PIN_TRIG_ZL             IO_PORTA_10     /* Pin 25, 左扳机微动 ZL/LT */
#define PIN_TRIG_ZR             IO_PORTB_03     /* Pin 7,  右扳机微动 ZR/RT */
#define PIN_LED_LOGO_WS2812     IO_PORTA_07     /* Pin 28, LOGO WS2812 (GRB) */
#define PIN_LED_STRIP_WS2812    IO_PORTA_08     /* Pin 27, 底座 5 灯 WS2812 (GRB) */

/* 2. 外置 12-bit 摇杆 ADC 3 线同步串口 */
#define PIN_STICK_CS            IO_PORTB_08     /* Pin 45, 输出低有效 */
#define PIN_STICK_CLK           IO_PORTA_06     /* Pin 29, 输出时钟 */
#define PIN_STICK_DATA          IO_PORTA_05     /* Pin 30, 输入 MSB-first */

/* 3. IMU 与 NFC 共用总线 */
#define PIN_IMU_SCL             IO_PORTB_07     /* Pin 46, 复用 NFC_MISO 与按键 '+' */
#define PIN_IMU_SDA             IO_PORTB_09     /* Pin 44, 复用 NFC_MOSI */
#define PIN_NFC_CS              IO_PORTB_06     /* Pin 47, 低有效，复用按键 '-' */
#define PIN_NFC_SCK             IO_PORTA_02     /* Pin 32, 复用按键 Capture */
#define IMU_I2C_ADDR_7BIT       0x6B            /* 写 0xD6 / 读 0xD7 */

/* 4. 玩家编号灯与电源按键 */
#define PIN_LED_P1              IO_PORTC_05     /* Pin 16 */
#define PIN_LED_P2              IO_PORTC_04     /* Pin 17 */
#define PIN_LED_P3              IO_PORTC_03     /* Pin 18 */
#define PIN_LED_P4              IO_PORTC_02     /* Pin 19 */
#define PIN_BTN_HOME            IO_PORTB_01     /* Pin 9,  内置上拉，低有效 */
#define PIN_BTN_A_OR_MODESW_NS  IO_PORTA_03     /* Pin 31, 低有效=A / 高有效=NS 档 */
```

---

*相关文档：[led-state-machine.md](led-state-machine.md)、[power-sleep.md](power-sleep.md)、[haptics-dac.md](haptics-dac.md)、[protocol-switch-nfc.md](protocol-switch-nfc.md)。*
