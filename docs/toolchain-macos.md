# pi32v2 工具链 macOS Apple Silicon 与 Linux 构建指南

> **目标平台**：macOS arm64 与 Linux 原生编译、LTO 链接、打包 **杰理 AC6951C / BR23 / `pi32v2` / `-mcpu=r3`** 固件。  
> **实测验证**：零 Docker、零 Windows 虚拟机，已通过仓库根目录 [Makefile](../Makefile) 完成双版本真机固件与开发板目标编译、跨静态库 LTO 链接、宿主机回归测试 `make test`、ELF 静态边界审计 [tools/elf_audit.py](../tools/elf_audit.py) 与 `ENC 0xA80F` / Bank A 打包校验。

---

## 1. 工具链来源与本地布局

- **上游项目**：`jvitkauskas/pi32v2-llvm`，版本 `clang 23.1.6` / `LLD 23.1.6`，目标架构 `pi32v2`。
- **一键获取依赖**：在仓库根目录执行 `make fetch-deps`，调用 [tools/fetch_deps.py](../tools/fetch_deps.py) 自动拉取工具链、杰理开源 `fw-AC63_BT_SDK` 与 `cfg_tool.bin` 至 `third_party/` 并生成 `local.mk`：
  - 工具链目录：`third_party/pi32v2-llvm/pi32v2-llvm-23.1.6-1-macos-arm64/bin/`，Linux 下为对应 x86_64 目录。
  - BR23 SDK 目录：`third_party/fw-AC63_BT_SDK/`，锁定官方公开版本 `ac63_bt_sdk_release_v2.1.0` 并由 [tools/fetch_deps.py](../tools/fetch_deps.py) 与 [tools/elf_audit.py](../tools/elf_audit.py) 自动校验静态库摘要与内部结构体偏移。

| 工具名 | 指向 | 用途 |
|---|---|---|
| `pi32v2-clang` / `pi32v2-clang++` | `clang-23` | C / C++ 编译，支持 `-target pi32v2 -mcpu=r3 -flto` |
| `pi32v2-ld.lld` / `pi32v2-ld` | `lld` | 链接器，原生支持 LLVM Bitcode LTO |
| `pi32v2-ar` / `pi32v2-ranlib` | `llvm-ar` | 静态库解包与打包，替代 macOS 自带 BSD `ar` |
| `pi32v2-objcopy` / `pi32v2-strip` | `llvm-objcopy` | ELF 转裸 `app.bin`，按 LMA 连续输出 |
| `pi32v2-objdump` | `llvm-objdump` | ELF 段表与生成指令检查 |
| `pi32v2-nm` / `pi32v2-readelf` / `pi32v2-size` | LLVM 同名工具 | 符号检查、段布局与体积统计 |

---

## 2. 适配杰理 BR23 SDK 的四个关键要点

### 2.1 官方 `.a` 静态库 LLVM Bitcode 原生 LTO 兼容
杰理官方 SDK `third_party/fw-AC63_BT_SDK/cpu/br23/liba/*.a` 内的 `.o` 成员是 **LLVM IR Bitcode**，而非传统 ELF 机器码。

- **实测结论**：macOS arm64 与 Linux 的 `pi32v2-ld.lld` LLD 23.1.6 可直接读取并原生 LTO 链接全套官方静态库——包括 `system.a`、`cpu.a`、`btctrler.a`、`btstack.a`、`crypto_toolbox_*.a`、`bt_hash_enc.a` 与 `update.a`，无需降级 LLVM，也无需借助 Windows 或 Docker。
- [src/main.c](../src/main.c) 与 [src/bt_sdk_glue.c](../src/bt_sdk_glue.c) 直接跨库链接全套蓝牙与底层系统库，零警告通过全程序 LTO。

### 2.2 MaskROM 跨区调用与 25-bit PC 回绕
BR23 的代码 XIP 区位于 `0x01E000C0`，而 MaskROM 跳板如 `memcpy`、`memset`、`chip_crc16` 位于物理地址 `0x001127a4..0x001127f0`，定义见 `fw-AC63_BT_SDK/cpu/br23/maskrom_stubs.ld`。

- **报错现象**：直接包含 `maskrom_stubs.ld` 时，`pi32v2-ld.lld` 会报重定位越界：
  ```text
  relocation R_PI32V2_LONG_JUMP_23M2 out of range: -15166618 is not in [-2097152, 2097151]; references 'memcpy'
  ```
- **原因**：`pi32v2` 拥有 **25-bit PC**，在 `0x02000000` 处回绕到 `0x00000000`。上游 `pi32v2-ld.lld` 会严格校验重定位范围。
- **标准解法**：见 [ld/pro2hd.ld](../ld/pro2hd.ld)，在链接脚本中将 MaskROM stubs 定义为其 **25-bit PC 回绕别名** `0x02000000 | addr`：
  ```ld
  memcpy     = ABSOLUTE(0x021127a8); /* (0x01E000xx + offset) & 0x01FFFFFF == 0x001127a8 */
  memset     = ABSOLUTE(0x021127b4);
  chip_crc16 = ABSOLUTE(0x021127e0);
  ```
  这样既保持了 `pi32v2-ld.lld` 的严格重定位检查，又生成正确的硬件跳转指令。该别名适用于 XIP `code0` `0x01E000C0` 中的代码；若在 SRAM `ram0` 的 `.data_code` 中直接调用 MaskROM，则改用函数指针间接调用或物理地址 `0x001127xx`。

### 2.3 禁止用 macOS 系统 `/usr/bin/ar` 操作杰理 `.a`
杰理 `.a` 归档成员名采用带尾部斜杠的 GNU 风格，macOS 自带 BSD `ar` 解包时会报 `No such file` 或 `Operation not permitted`。请始终使用工具链自带的 `pi32v2-ar` 与 `pi32v2-nm`：

```sh
BIN=third_party/pi32v2-llvm/pi32v2-llvm-23.1.6-1-macos-arm64/bin
$BIN/pi32v2-nm -A third_party/fw-AC63_BT_SDK/cpu/br23/liba/cpu.a | grep " T doe$"
$BIN/pi32v2-ar t  third_party/fw-AC63_BT_SDK/cpu/br23/liba/update.a
```

### 2.4 使用 `elf_audit.py` 与 `pi32v2-objdump` 检查构建产物
- `pi32v2-objdump` 为 LLVM 风格，不支持 GNU `-b binary`。
- 查看本工程 ELF 段表与符号余量时，优先运行 `make test` 调用 [tools/elf_audit.py](../tools/elf_audit.py) 自动审计。

---

## 3. 标准编译、测试与打包流程

完整工程构建规则定义在仓库根目录 [Makefile](../Makefile)，核心参数如下：

```make
CFLAGS := \
    -target pi32v2 -mcpu=r3 -Os -flto \
    -ffunction-sections -fdata-sections \
    -fno-builtin -fno-stack-protector \
    -Wall -Wextra $(BOARD_DEF) $(XBOX_BT_DEF) \
    -DCONFIG_CPU_BR23=1 -DCONFIG_FREE_RTOS_ENABLE=1 \
    -Iinclude -Iboards -isystem $(SDK_INC) ...

LDFLAGS := -T ld/pro2hd.ld --gc-sections --wrap=request_irq ...
```

常用一键命令：

```sh
make fetch-deps                         # 首次拉取工具链与 fw-AC63_BT_SDK 到 third_party/
make editions                           # 一键构建两个真机发行版 Bank A 刷机包
make BOARD=pro2hd XBOX_BT=edr bank      # 仅构建标准双蓝牙版 -> build/pro2hd/chitu_pro2_pro2hd_bankA.bin
make BOARD=pro2hd XBOX_BT=ble bank      # 仅构建 Xbox BLE 低延迟版 -> build/pro2hd_xbox_ble/..._bankA.bin
make BOARD=devboard                     # 构建 AC6951C V1.1 红板开发板镜像
make test                               # 编译双版本 + 运行 8 组宿主机 C 回归测试 + elf_audit.py 静态审计
make verify                             # 校验生成的 _bankA.bin 容器头、CRC、ENC 0xA80F 与 32B 选路头
make regress-test                       # 运行 tools/chitu-regress Rust 单元测试
```

> **安全刷机工作流**：首次刷机前，用普通 USB-C 数据线连接手柄，运行 `python3 tools/chitu_ota.py ble-ota --uboot` 免拆进入 `BR23UBOOT1.00`，然后通过 [tools/flash_safe.py](../tools/flash_safe.py) 依次完成全片 1 MiB 备份 `backup`、Bank A 刷写 `flash` 与随时 10 秒回退官方 0.22 `rollback`。详见 [user-manual.md](user-manual.md)。

---

## 4. 已落地的 SDK 接入与链接要点

1. **全套官方 `.a` 原生 LTO 闭环**：[Makefile](../Makefile) 的 `SDK_LIBS` 完整链接 `system.a`、`cpu.a`、`btctrler.a`、`btstack.a`、`crypto_toolbox_*.a`、`bt_hash_enc.a`、`update.a` 与 `libclang_rt.builtins.a`，双版本均零警告通过。
2. **中断向量、启动与静态边界审计**：
   - [src/startup.S](../src/startup.S) 与 [src/crt_init.c](../src/crt_init.c) 完成 `.data` 与 `.bss` 初始化、时钟配置与看门狗喂狗；
   - [src/br23_irq.c](../src/br23_irq.c) 配合 `--wrap=request_irq` 接管 `_IRQ_MEM_ADDR` 中断向量表并跟踪最长关中断时长，实机 HIL 门禁测得 `irq_off` 约 36 µs；
   - [tools/elf_audit.py](../tools/elf_audit.py) 在每次 `make test` 中强制核验符号完整性、段地址边界与 Flash、SRAM 余量。
3. **无外部私有二进制依赖**：
   - Audio DAC 线性马达合成由 [src/hw_haptics.c](../src/hw_haptics.c) 直接驱动 `JL_AUDIO` 寄存器实现，含 80% 音圈保护硬限幅，不依赖 `media.a`；
   - Xbox Series BLE HOGP [src/bt_ble_hogp.c](../src/bt_ble_hogp.c)、莫派 App `kr` GATT [src/bt_ble_kr.c](../src/bt_ble_kr.c)、Switch 1 Pro EDR [src/bt_edr_switch1.c](../src/bt_edr_switch1.c) 与 Xbox 经典蓝牙 EDR [src/bt_edr_xbox.c](../src/bt_edr_xbox.c) 均为独立实现，直接复用 `btctrler.a` 与 `btstack.a` 底层协议栈。
