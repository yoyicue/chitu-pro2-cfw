/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * chitu-pro2-cfw Linker Script for JieLi AC6951C (BR23 / pi32v2)
 * M2.2: Dual-Mode Bluetooth (BLE + Classic EDR) + JieLi FreeRTOS RTOS + USB
 *
 * Flash XIP layout (inside PRCT bank payload):
 *   0x01E00000 .. 0x01E000BF : 0xC0-byte JieLi isd container header (6 x 32B entries)
 *   0x01E000C0 .. 0x01E78FFF : app.bin XIP region (max 0x78F40 = 495,424 B in Bank A)
 *   0x000F5000 .. 0x000FDFFF : VM non-volatile storage (36 KB, preserved read-only)
 *   0x000FF000 .. 0x000FFFFF : key_mac (4 KB, preserved read-only)
 *
 * Internal SRAM layout:
 *   0x00000000 .. 0x0002BDBF : ram0 (175.4 KB; stops before _MASK_MEM_BEGIN = 0x2BDC0)
 *     - .ram_code copied to physical 0x00000000 (linked at 25-bit PC alias 0x02000000)
 *     - .data placed at physical 0x00000000 + SIZEOF(.ram_code)
 *     - .irq_stack (2 KB supervisor stack + stack_magic + boot_info)
 *     - .bss (BT controller/stack pools + RTOS + app BSS)
 *     - _HEAP_BEGIN .. _HEAP_END (0x0002BDC0)
 *   0x0002BDC0 .. 0x0002BEFF : MaskROM reserved RAM
 *   0x0002BF00 .. 0x0002BFFF : IRQ vector table (_IRQ_MEM_ADDR = 0x2BF00, 64 x 4B)
 *   0x0002C000 .. 0x0002FF7F : ram1 (MMU TLB 0x1200 @ 0x2C000 + _HEAP1)
 *   0x0002FF80 .. 0x0002FFFF : UPDATA_BEG (128 B boot/update handoff)
 */

ENTRY(_start)
PROVIDE(_stack = _cpu0_sstack_end);

/*
 * BR23 MaskROM stubs (physical 0x001127a4..0x001127f4).
 *
 * BR23 pi32v2 uses a 25-bit PC (wraps at 0x02000000). Using the 25-bit wrapped
 * alias (0x02000000 | addr) lets upstream pi32v2-ld.lld emit the exact same
 * call instructions as vendor GNU ld's --dont-complain-call-overflow while
 * keeping strict relocation range checking intact.
 */
memmem               = ABSOLUTE(0x021127a4);
memcpy               = ABSOLUTE(0x021127a8);
memmove              = ABSOLUTE(0x021127ac);
memcmp               = ABSOLUTE(0x021127b0);
memset               = ABSOLUTE(0x021127b4);
strcmp               = ABSOLUTE(0x021127b8);
strcpy               = ABSOLUTE(0x021127bc);
strlen               = ABSOLUTE(0x021127c0);
strncmp              = ABSOLUTE(0x021127c4);
strstr               = ABSOLUTE(0x021127c8);
flush_dcache         = ABSOLUTE(0x021127cc);
flushinv_dcache      = ABSOLUTE(0x021127d0);
sfc_suspend          = ABSOLUTE(0x021127d4);
sfc_resume           = ABSOLUTE(0x021127d8);
chip_crc16           = ABSOLUTE(0x021127e0);
nvram_set_boot_state = ABSOLUTE(0x021127f0);
chip_reset           = ABSOLUTE(0x021127f4);

_IRQ_MEM_ADDR        = ABSOLUTE(0x0002bf00);
_MASK_MEM_BEGIN      = ABSOLUTE(0x0002bdc0);
_MASK_MEM_SIZE       = ABSOLUTE(0x0000012c);

RAM_LIMIT_L          = 0x00000000;
RAM_LIMIT_H          = 0x0002c000;
ISR_SIZE             = 0x00000100;
ISR_BASE             = RAM_LIMIT_H - ISR_SIZE;
RAM_BEGIN            = RAM_LIMIT_L;
RAM_END              = _MASK_MEM_BEGIN;
RAM_SIZE             = RAM_END - RAM_BEGIN;

RAM1_LIMIT_L         = 0x0002c000;
RAM1_LIMIT_H         = 0x00030000;
UPDATA_SIZE          = 0x00000080;
UPDATA_BEG           = RAM1_LIMIT_H - UPDATA_SIZE;
RAM1_BEGIN           = RAM1_LIMIT_L;
RAM1_END             = RAM1_LIMIT_H - UPDATA_SIZE;
RAM1_SIZE            = RAM1_END - RAM1_BEGIN;

BANK_SIZE            = 5 * 1024;
CODE_BEG             = 0x01e000c0;
UPDATA_BREDR_BASE_BEG = 0x000f9000;

MEMORY
{
    code0    (rx)  : ORIGIN = 0x01E000C0, LENGTH = 0x00078F40
    ram_code (rx)  : ORIGIN = 0x02000000, LENGTH = 0x00010000
    ram0     (rwx) : ORIGIN = 0x00000000, LENGTH = 0x0002BDC0
    ram1     (rwx) : ORIGIN = 0x0002C000, LENGTH = 0x00003F80
}

SECTIONS
{
    .text 0x01E000C0 : ALIGN(4)
    {
        _text_begin = .;
        text_code_begin = .;
        PROVIDE(text_rodata_begin = .);

        KEEP(*(.startup.text))
        KEEP(*(.startup.text*))

        bank_stub_start = .;
        *(.bank.stub.*)
        bank_stub_size = . - bank_stub_start;

        *(.gpio_ram)
        *(.LED_code)
        *(.LED_const)
        . = ALIGN(4);
        *(.usr_timer_const)
        *(.usr_timer_code)
        *(.timer_const)
        *(.timer_code)
        *(.cbuf_const)
        *(.cbuf_code)
        . = ALIGN(4);

        /* ---- BT Controller Code & Const ---- */
        btctler_code_start = .;

        BTCTLER_CONTROLLER_CODE_START = .;
        *(.bt_rf_const)
        *(.bt_rf_code)
        *(.vendor_manager_const)
        *(.vendor_manager_code)
        *(.device_manager_const)
        *(.device_manager_code)
        *(.hci_controller_const)
        *(.hci_controller_code)
        *(.hci_interface_const)
        *(.hci_interface_code)
        BTCTLER_CONTROLLER_CODE_SIZE = ABSOLUTE(. - BTCTLER_CONTROLLER_CODE_START);

        BTCTLER_LE_CONTROLLER_CODE_START = .;
        *(.ble_rf_const)
        *(.ble_rf_code)
        *(.ble_ll_const)
        *(.ble_ll_code)
        *(.ble_hci_const)
        *(.ble_hci_code)
        BTCTLER_LE_CONTROLLER_CODE_SIZE = ABSOLUTE(. - BTCTLER_LE_CONTROLLER_CODE_START);

        BTCTLER_CL_CODE_START = .;
        *(.bredr_irq)
        *(.bredr_irq_code)
        *(.bredr_irq_const)
        *(.classic_lmp_const)
        *(.classic_lmp_linkbulk_const)
        *(.classic_lmp_code)
        *(.classic_lmp_linkbulk_code)
        *(.classic_hci_const)
        *(.classic_hci_code)

        LMP_ENC_CODE_START = .;
        *(.classic_lmp_auth_const)
        *(.classic_lmp_bigint_const)
        *(.classic_lmp_crypt_const)
        *(.classic_lmp_ecdh_const)
        *(.classic_lmp_hmac_const)
        *(.classic_lmp_auth_code)
        *(.classic_lmp_bigint_code)
        *(.classic_lmp_crypt_code)
        *(.classic_lmp_ecdh_code)
        *(.classic_lmp_hmac_code)
        LMP_ENC_CODE_SIZE = ABSOLUTE(. - LMP_ENC_CODE_START);

        *(.classic_rf_const)
        *(.classic_rf_code)
        *(.classic_bb_const)
        *(.classic_bb_code)
        BTCTLER_CL_CODE_SIZE = ABSOLUTE(. - BTCTLER_CL_CODE_START);

        . = ALIGN(4);
        *(.classic_tws_const)
        *(.classic_tws_code)
        *(.classic_tws_code.esco)
        *(.tws_media_sync_code)
        *(.tws_media_sync_const)
        *(.tws_data_forward_code)
        *(.tws_data_forward_const)

        . = ALIGN(4);
        tws_func_stub_begin = .;
        KEEP(*(.tws_func_stub))
        tws_func_stub_end = .;

        *(.lmp_irq_code)
        *(.link_bulk_code)
        *(.frame_irq_code)
        . = ALIGN(4);
        *(.link_task_const)
        *(.link_task_code)
        . = ALIGN(4);
        *(.classic_irq_const)
        *(.classic_irq_code)
        . = ALIGN(4);
        *(.tws_irq_code)
        . = ALIGN(4);
        tws_sync_call_begin = .;
        KEEP(*(.tws_sync_call))
        tws_sync_call_end = .;

        . = ALIGN(4);
        tws_sync_channel_begin = .;
        KEEP(*(.tws_sync_channel.0))
        KEEP(*(.tws_sync_channel.1))
        KEEP(*(.tws_sync_channel.2))
        KEEP(*(.tws_sync_channel.3))
        KEEP(*(.tws_sync_channel.4))
        KEEP(*(.tws_sync_channel.5))
        KEEP(*(.tws_sync_channel.6))
        KEEP(*(.tws_sync_channel.7))
        KEEP(*(.tws_sync_channel.8))
        KEEP(*(.tws_sync_channel.9))
        KEEP(*(.tws_sync_channel.10))
        KEEP(*(.tws_sync_channel.11))
        KEEP(*(.tws_sync_channel.12))
        KEEP(*(.tws_sync_channel.13))
        tws_sync_channel_end = .;

        btctler_code_end = .;
        . = ALIGN(4);

        /* ---- BT Stack Code & Const ---- */
        btstack_code_start = .;

        a2dp_source_media_codec_begin = .;
        KEEP(*(.a2dp_source_media_codec))
        a2dp_source_media_codec_end = .;

        a2dp_sink_media_probe_begin = .;
        KEEP(*(.a2dp_sink_media_probe))
        a2dp_sink_media_probe_end = .;

        a2dp_sink_media_codec_begin = .;
        KEEP(*(.a2dp_sink_media_codec))
        a2dp_sink_media_codec_end = .;

        a2dp_event_handler_begin = .;
        KEEP(*(.a2dp_event_handler))
        a2dp_event_handler_end = .;

        sdp_record_item_begin = .;
        KEEP(*(.sdp_record_item))
        sdp_record_item_end = .;

        bt_sleep_begin = .;
        KEEP(*(.bt_sleep))
        bt_sleep_end = .;

        *(.bt_stack_const)
        *(.bt_stack_code)
        *(.ble_db_const)
        *(.ble_db_code)
        *(.ble_sm_const)
        *(.ble_sm_code)
        *(.ble_att_const)
        *(.ble_att_code)
        *(.ble_gatt_const)
        *(.ble_gatt_code)

        BTSTACK_LE_HOST_MESH_CODE_START = .;
        *(.ble_mesh_code)
        *(.ble_mesh_tinycrypt_code)
        *(.ble_mesh_const)
        *(.ble_mesh_tinycrypt_const)
        BTSTACK_LE_HOST_MESH_CODE_SIZE = ABSOLUTE(. - BTSTACK_LE_HOST_MESH_CODE_START);

        btstack_code_end = .;
        . = ALIGN(4);
        BTSTACK_CODE_TOTAL_SIZE = btstack_code_end - btstack_code_start;

        /* ---- System & Crypto Code/Tables ---- */
        system_text_start = .;

        _device_node_begin = .;
        PROVIDE(device_node_begin = .);
        KEEP(*(.device))
        _device_node_end = .;
        PROVIDE(device_node_end = .);

        config_target_begin = .;
        PROVIDE(config_target_begin = .);
        KEEP(*(.config_target))
        config_target_end = .;
        PROVIDE(config_target_end = .);

        system_code_begin = .;
        KEEP(*(.system.*.text))
        system_code_end = .;
        . = ALIGN(4);
        system_code_size = system_code_end - system_code_begin;

        vfs_ops_begin = .;
        KEEP(*(.vfs_operations))
        vfs_ops_end = .;

        _lib_version_begin = .;
        PROVIDE(lib_version_begin = .);
        KEEP(*(.lib_version))
        _lib_version_end = .;
        PROVIDE(lib_version_end = .);

        _initcall_begin = .;
        PROVIDE(initcall_begin = .);
        KEEP(*(.initcall))
        _initcall_end = .;
        PROVIDE(initcall_end = .);

        _early_initcall_begin = .;
        PROVIDE(early_initcall_begin = .);
        KEEP(*(.early.initcall))
        _early_initcall_end = .;
        PROVIDE(early_initcall_end = .);

        _late_initcall_begin = .;
        PROVIDE(late_initcall_begin = .);
        KEEP(*(.late.initcall))
        _late_initcall_end = .;
        PROVIDE(late_initcall_end = .);

        _platform_initcall_begin = .;
        PROVIDE(platform_initcall_begin = .);
        KEEP(*(.platform.initcall))
        _platform_initcall_end = .;
        PROVIDE(platform_initcall_end = .);

        _module_initcall_begin = .;
        PROVIDE(module_initcall_begin = .);
        KEEP(*(.module.initcall))
        _module_initcall_end = .;
        PROVIDE(module_initcall_end = .);

        _sys_event_handler_begin = .;
        PROVIDE(sys_event_handler_begin = .);
        KEEP(*(.sys_event.4.handler))
        KEEP(*(.sys_event.3.handler))
        KEEP(*(.sys_event.2.handler))
        KEEP(*(.sys_event.1.handler))
        KEEP(*(.sys_event.0.handler))
        _sys_event_handler_end = .;
        PROVIDE(sys_event_handler_end = .);

        _syscfg_arg_begin = .;
        PROVIDE(syscfg_arg_begin = .);
        KEEP(*(.syscfg.arg))
        _syscfg_arg_end = .;
        PROVIDE(syscfg_arg_end = .);

        _syscfg_handler_begin = .;
        PROVIDE(syscfg_handler_begin = .);
        KEEP(*(.syscfg.handler))
        _syscfg_handler_end = .;
        PROVIDE(syscfg_handler_end = .);

        _syscfg_ops_begin = .;
        PROVIDE(syscfg_ops_begin = .);
        KEEP(*(.syscfg.2.ops))
        KEEP(*(.syscfg.1.ops))
        KEEP(*(.syscfg.0.ops))
        _syscfg_ops_end = .;
        PROVIDE(syscfg_ops_end = .);

        _server_info_begin = .;
        PROVIDE(server_info_begin = .);
        KEEP(*(.server_info))
        _server_info_end = .;
        PROVIDE(server_info_end = .);

        _bus_device_begin = .;
        PROVIDE(bus_device_begin = .);
        KEEP(*(.bus_device))
        _bus_device_end = .;
        PROVIDE(bus_device_end = .);

        _sys_power_hal_ops_begin = .;
        PROVIDE(sys_power_hal_ops_begin = .);
        KEEP(*(.sys_power_hal_ops))
        _sys_power_hal_ops_end = .;
        PROVIDE(sys_power_hal_ops_end = .);

        . = ALIGN(4);
        lp_target_begin = .;
        PROVIDE(lp_target_begin = .);
        KEEP(*(.lp_target))
        lp_target_end = .;
        PROVIDE(lp_target_end = .);

        . = ALIGN(4);
        deepsleep_target_begin = .;
        PROVIDE(deepsleep_target_begin = .);
        KEEP(*(.deepsleep_target))
        deepsleep_target_end = .;
        PROVIDE(deepsleep_target_end = .);

        crypto_begin = .;
        *(.crypto_ecdh_code)
        *(.crypto_ecdh_const)
        *(.crypto_bigint_code)
        *(.crypto_bigint_const)
        *(.crypto_code)
        *(.crypto_const)
        *(.ECDH_sample_code)
        *(.ECDH_sample_const)
        *(.uECC_code)
        *(.uECC_const)
        *(.hmac_code)
        *(.hmac_const)
        *(.hash_sample_code)
        *(.hash_sample_const)
        *(.aes_cmac_sample_code)
        *(.aes_cmac_sample_const)
        crypto_end = .;
        crypto_size = . - crypto_begin;

        *(.mem_code)
        *(.mem_const)
        *(.os_port_code)
        *(.os_port_const)

        __movable_function_start = .;
        *(movable.text.*)
        *(movable.stub.*)
        *(movable.region.*)
        __movable_function_end = .;
        __movable_function_size = __movable_function_end - __movable_function_start;

        system_text_end = .;
        system_code_total_size = system_text_end - system_text_start;

        /* ---- Update & Driver Code/Const ---- */
        . = ALIGN(4);
        update_target_begin = .;
        PROVIDE(update_target_begin = .);
        KEEP(*(.update_target))
        update_target_end = .;
        PROVIDE(update_target_end = .);

        update_code_start = .;
        *(.update_const)
        *(.update_code)
        *(.update_code*)
        update_code_end = .;
        UPDATE_CODE_TOTAL_SIZE = update_code_end - update_code_start;

        driver_code_start = .;
        . = ALIGN(4);
        _SPI_CODE_START = .;
        *(.spi_code)
        . = ALIGN(4);
        _SPI_CODE_END = .;

        clock_critical_handler_begin = .;
        KEEP(*(.clock_critical_txt))
        clock_critical_handler_end = .;

        CLOCK_CODE_START = .;
        *(.clock_code)
        *(.clock_const)
        CLOCK_CODE_SIZE = ABSOLUTE(. - CLOCK_CODE_START);

        *(.debug_code)
        *(.debug_const)
        *(.power_code)
        *(.power_const)
        *(.uart_code)
        *(.uart_const)
        driver_code_end = .;
        . = ALIGN(4);

        *(.text)
        *(.text*)
        *(.LOG_TAG_CONST*)
        *(.rodata)
        *(.rodata.str*)
        . = ALIGN(4);

        __VERSION_BEGIN = .;
        KEEP(*(.version))
        __VERSION_END = .;
        . = ALIGN(4);

        text_code_end = .;
        _text_end = .;
    } > code0

    /*
     * SRAM-resident executable code (RTOS scheduler, critical sections, P33/SFC helpers).
     * Linked at VMA 0x02000000 (25-bit PC wrapped alias for physical SRAM 0x00000000)
     * so all cross-calls code0 <-> ram_code <-> MaskROM stay strictly within pi32v2-ld.lld's
     * [-4MB, +4MB] R_PI32V2_LONG_JUMP_23M2 range. Copied to physical 0x00000000 by crt_init.
     */
    .ram_code 0x02000000 : ALIGN(4)
    {
        _ram_code_vma = .;
        *(.flushinv_icache)
        *(.volatile_ram_code)
        *(.volatile_ram_code*)
        *(.os_critical_code)
        *(.os_code)
        *(.bt_updata_ram_code)
        . = ALIGN(4);
        _ram_code_end = .;
    } > ram_code AT> code0

    _ram_code_lma  = LOADADDR(.ram_code);
    _ram_code_size = _ram_code_end - _ram_code_vma;

    _data_code_begin     = ORIGIN(ram0);
    bank_code_run_addr   = ORIGIN(ram0);
    common_code_run_addr = ORIGIN(ram0);
    _data_code_end       = ORIGIN(ram0) + _ram_code_size;

    /* Initialized data in physical SRAM right after .ram_code */
    .data (ORIGIN(ram0) + _ram_code_size) : ALIGN(4)
    {
        _data_vma = .;
        _cpu_store_begin = .;

        *(.data_magic)
        *(.os_const)
        . = ALIGN(4);
        *(.data_code)
        *(.data_code*)
        /* Keep LTO switch/constant tables (.rodata.cst*) in SRAM so .volatile_ram_code
         * SPI NOR routines (spi_read_dma/spi_write_dma) never fetch XIP while SFC is suspended. */
        *(.rodata.cst*)
        *(.data)
        *(.data*)
        . = ALIGN(32);

        btstack_data_start = .;
        *(.bt_stack_data)
        *(.ble_db_data)
        *(.ble_sm_data)
        *(.ble_att_data)
        *(.ble_gatt_data)
        BTSTACK_LE_HOST_MESH_DATA_START = .;
        . = ALIGN(4);
        _net_buf_pool_list = .;
        *(._net_buf_pool.static.*)
        *(.ble_mesh_data)
        *(.ble_mesh_tinycrypt_data)
        BTSTACK_LE_HOST_MESH_DATA_SIZE = ABSOLUTE(. - BTSTACK_LE_HOST_MESH_DATA_START);
        btstack_data_end = .;
        . = ALIGN(4);

        btctler_data_start = .;
        BTCTLER_CONTROLLER_DATA_START = .;
        *(.bt_rf_data)
        *(.vendor_manager_data)
        *(.device_manager_data)
        *(.hci_controller_data)
        *(.hci_interface_data)
        BTCTLER_CONTROLLER_DATA_SIZE = ABSOLUTE(. - BTCTLER_CONTROLLER_DATA_START);

        BTCTLER_LE_CONTROLLER_DATA_START = .;
        *(.ble_ll_data)
        *(.ble_hci_data)
        *(.classic_hci_data)
        *(.ble_rf_data)
        BTCTLER_LE_CONTROLLER_DATA_SIZE = ABSOLUTE(. - BTCTLER_LE_CONTROLLER_DATA_START);

        BTCTLER_CL_DATA_START = .;
        *(.classic_lmp_data)
        *(.classic_lmp_auth_data)
        *(.classic_lmp_bigint_data)
        *(.classic_lmp_crypt_data)
        *(.classic_lmp_ecdh_data)
        *(.classic_lmp_linkbulk_data)
        *(.classic_lmp_hmac_data)
        *(.classic_rf_data)
        *(.classic_bb_data)
        BTCTLER_CL_DATA_SIZE = ABSOLUTE(. - BTCTLER_CL_DATA_START);
        btctler_data_end = .;
        . = ALIGN(4);

        system_data_start = .;
        _static_hi_timer_begin = .;
        PROVIDE(static_hi_timer_begin = .);
        KEEP(*(.hi_timer))
        _static_hi_timer_end = .;
        PROVIDE(static_hi_timer_end = .);

        _sys_cpu_timer_begin = .;
        PROVIDE(sys_cpu_timer_begin = .);
        KEEP(*(.sys_cpu_timer))
        _sys_cpu_timer_end = .;
        PROVIDE(sys_cpu_timer_end = .);

        _sys_config_begin = .;
        PROVIDE(sys_config_begin = .);
        KEEP(*(.sys_cfg))
        _sys_config_end = .;
        PROVIDE(sys_config_end = .);

        _app_begin = .;
        PROVIDE(app_begin = .);
        KEEP(*(.app))
        _app_end = .;
        PROVIDE(app_end = .);

        _os_begin = .;
        PROVIDE(os_begin = .);
        *(.os_str)
        *(.os_data)
        _os_end = .;
        PROVIDE(os_end = .);

        *(.crypto_ecdh_data)
        *(.crypto_data)
        *(.mem_data)
        *(.os_port_data)
        *(.uECC_data)
        *(.ECDH_sample_data)

        __movable_slot_start = .;
        *(movable.slot.*)
        __movable_slot_end = .;
        system_data_end = .;
        . = ALIGN(4);

        update_data_start = .;
        update_data_end = .;

        driver_data_start = .;
        CLOCK_DATA_START = .;
        *(.clock_data)
        CLOCK_DATA_SIZE = ABSOLUTE(. - CLOCK_DATA_START);
        *(.debug_data)
        *(.power_data)
        *(.uart_data)
        driver_data_end = .;
        . = ALIGN(4);

        _data_end = .;
    } > ram0 AT> code0

    _data_lma  = LOADADDR(.data);
    _data_size = _data_end - _data_vma;

    .irq_stack (NOLOAD) : ALIGN(32)
    {
        KEEP(*(.stack_magic))
        _cpu0_sstack_begin = .;
        PROVIDE(cpu0_sstack_begin = .);
        *(.stack)
        . = MAX(., _cpu0_sstack_begin + 0x800);
        _cpu0_sstack_end = .;
        PROVIDE(cpu0_sstack_end = .);
        _stack = .;
        _stack_end = .;
        KEEP(*(.stack_magic0))
        . = ALIGN(4);
        KEEP(*(.boot_info))
        . = ALIGN(4);
    } > ram0

    .bss (NOLOAD) : ALIGN(32)
    {
        _bss_start = .;
        *(.bss)
        *(.bss*)
        *(COMMON)
        *(.volatile_ram)
        . = ALIGN(32);

        btctler_bss_start = .;
        BTCTLER_CONTROLLER_BSS_START = .;

        *(.bd_base)
        *(.bredr_rxtx_bulk)

        acl_tx_pool = .;
        *(.bredr_tx_bulk)
        acl_tx_pool_end = acl_tx_pool + (3 * 1024);
        . = acl_tx_pool_end;

        acl_rx_pool = .;
        *(.bredr_rx_bulk)
        acl_rx_pool_end = acl_rx_pool + (12 * 1024);
        . = acl_rx_pool_end;

        tws_bulk_pool = .;
        tws_bulk_pool_end = tws_bulk_pool;
        . = tws_bulk_pool_end;

        *(.bt_rf_bss)
        *(.hci_controller_bss)
        *(.hci_interface_bss)
        *(.device_manager_bss)
        *(.vendor_manager_bss)
        BTCTLER_CONTROLLER_BSS_SIZE = ABSOLUTE(. - BTCTLER_CONTROLLER_BSS_START);

        BTCTLER_LE_CONTROLLER_BSS_START = .;
        *(.ble_hci_bss)
        *(.ble_ll_bss)
        *(.ble_rf_bss)
        BTCTLER_LE_CONTROLLER_BSS_SIZE = ABSOLUTE(. - BTCTLER_LE_CONTROLLER_BSS_START);

        BTCTLER_CL_BSS_START = .;
        *(.classic_rf_bss)
        *(.classic_lmp_bss)
        *(.classic_lmp_auth_bss)
        *(.classic_lmp_bigint_bss)
        *(.classic_lmp_crypt_bss)
        *(.classic_lmp_ecdh_bss)
        *(.classic_lmp_linkbulk_bss)
        *(.classic_lmp_hmac_bss)
        *(.classic_bb_bss)
        *(.classic_hci_bss)
        BTCTLER_CL_BSS_SIZE = ABSOLUTE(. - BTCTLER_CL_BSS_START);
        btctler_bss_end = .;

        btstack_bss_start = .;
        *(.bt_stack_bss)
        *(.ble_db_bss)
        *(.ble_sm_bss)
        *(.ble_att_bss)
        *(.ble_gatt_bss)
        *(.btstack_pool)
        BTSTACK_LE_HOST_MESH_BSS_START = .;
        *(.ble_mesh_bss)
        *(.ble_mesh_tinycrypt_bss)
        BTSTACK_LE_HOST_MESH_BSS_SIZE = ABSOLUTE(. - BTSTACK_LE_HOST_MESH_BSS_START);
        btstack_bss_end = .;

        system_bss_start = .;
        . = ALIGN(4);
        *(.os_bss)
        *(.mem_heap)
        *(.memp_memory_x)
        *(.mem_bss)
        *(.os_port_bss)
        *(.uECC_bss)
        *(.ECDH_sample_bss)
        system_bss_end = .;

        update_bss_start = .;
        *(.update_bss)
        update_bss_end = .;

        driver_bss_start = .;
        CLOCK_BSS_START = .;
        *(.clock_bss)
        CLOCK_BSS_SIZE = ABSOLUTE(. - CLOCK_BSS_START);
        *(.debug_bss)
        *(.power_bss)
        *(.uart_bss)
        *(.sd_var)
        driver_bss_end = .;

        . = ALIGN(32);
        NVRAM_DATA_START = .;
        *(.non_volatile_ram)
        NVRAM_DATA_SIZE = ABSOLUTE(. - NVRAM_DATA_START);
        . = ALIGN(4);
        NVRAM_END = .;
        _nv_pre_begin = .;

        . = ALIGN(32);
        _bss_end = .;
        _cpu_store_end = .;
        _prp_store_begin = .;
        _prp_store_end = .;
        overlay_begin = .;
        overlay_end = .;
        RAM_USED = .;
    } > ram0

    _bss_size = _bss_end - _bss_start;

    .mmu_tlb (NOLOAD) : ALIGN(0x4000)
    {
        *(.mmu_tlb_segment)
    } > ram1

    .bss1 (NOLOAD) : ALIGN(32)
    {
        _bss1_start = .;
        _bss1_end = .;
    } > ram1

    RAM1_USED = .;

    /* SDK runtime symbol exports */
    text_begin  = ADDR(.text);
    text_size   = SIZEOF(.text);
    text_end    = ADDR(.text) + SIZEOF(.text);
    bss_begin   = ADDR(.bss);
    bss_size    = SIZEOF(.bss);
    bss1_begin  = ADDR(.bss1);
    bss1_size   = SIZEOF(.bss1);
    data_addr   = ORIGIN(ram0);
    data_begin  = _ram_code_lma;
    data_size   = _ram_code_size + _data_size;
    bank_code_load_addr = _data_lma + _data_size;
    psram_vaddr = 0;
    psram_laddr = 0;
    psram_text_size = 0;

    _HEAP_BEGIN = RAM_USED;
    PROVIDE(HEAP_BEGIN = RAM_USED);
    _HEAP_END = RAM_END;
    PROVIDE(HEAP_END = RAM_END);
    _HEAP_SIZE = _HEAP_END - _HEAP_BEGIN;
    PROVIDE(HEAP_SIZE = _HEAP_END - _HEAP_BEGIN);

    _HEAP1_BEGIN = RAM1_USED;
    PROVIDE(HEAP1_BEGIN = RAM1_USED);
    _HEAP1_END = RAM1_END;
    PROVIDE(HEAP1_END = RAM1_END);
    _HEAP1_SIZE = _HEAP1_END - _HEAP1_BEGIN;
    PROVIDE(HEAP1_SIZE = _HEAP1_END - _HEAP1_BEGIN);

    _MALLOC_SIZE = _HEAP_SIZE + _HEAP1_SIZE;
    PROVIDE(MALLOC_SIZE = _HEAP_SIZE + _HEAP1_SIZE);

    /DISCARD/ :
    {
        *(.comment)
        *(.note*)
        *(.eh_frame*)
    }
}
