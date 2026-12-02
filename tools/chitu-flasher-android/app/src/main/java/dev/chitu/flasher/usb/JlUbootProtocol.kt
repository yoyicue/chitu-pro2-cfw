// SPDX-License-Identifier: GPL-3.0-or-later
package dev.chitu.flasher.usb

import dev.chitu.flasher.core.JieLiCrypto
import dev.chitu.flasher.core.L10n

/**
 * Clean-room JieLi BR23 UBOOT1.00 + USB Loader V2 SCSI command client.
 * Matches the wire protocol of upstream kagaimiq/jl-uboot-tool for chip family BR23.
 */
class JlUbootClient(private val transport: ScsiTransport) : AutoCloseable {

    companion object {
        const val BR23_LOADER_ADDR = 0x12000
        const val BR23_LOADER_CHUNK = 512
        const val BR23_LOADER_ARG_SPI_NOR = 0x0001

        // UBOOT1.00 & Loader V2 opcodes
        const val CMD_ERASE_FLASH_BLOCK = 0xFB00
        const val CMD_ERASE_FLASH_SECTOR = 0xFB01
        const val CMD_WRITE_FLASH = 0xFB04
        const val CMD_WRITE_MEMORY = 0xFB06
        const val CMD_JUMP_TO_MEMORY = 0xFB08
        const val CMD_READ_KEY = 0xFC09
        const val CMD_GET_ONLINE_DEVICE = 0xFC0A
        const val CMD_RUN_APP = 0xFC0C
        const val CMD_GET_USB_BUFF_SIZE = 0xFC14
        const val CMD_READ_FLASH = 0xFD05

        const val DEV_TYPE_SPI0_NOR = 0x03
        const val DEV_TYPE_SPI1_NOR = 0x16
    }

    data class InquiryInfo(
        val vendor: String,
        val product: String,
        val revision: String,
    )

    data class OnlineDeviceInfo(
        val type: Int,
        val id: Long,
    ) {
        val typeName: String
            get() = when (type) {
                0x00 -> "None"
                0x01 -> "SDRAM"
                0x02 -> "SD card"
                0x03 -> "SPI NOR flash (SPI0)"
                0x04 -> "SPI NAND flash (SPI0)"
                0x05 -> "OTP"
                0x16 -> "SPI NOR flash (SPI1)"
                0x17 -> "SPI NAND flash (SPI1)"
                else -> "0x%02x".format(type)
            }

        val isSpiNor: Boolean get() = type == DEV_TYPE_SPI0_NOR || type == DEV_TYPE_SPI1_NOR
    }

    data class SessionInfo(
        val inquiry: InquiryInfo,
        val loaderUploaded: Boolean,
        val chipKey: Int?,
        val onlineDevice: OnlineDeviceInfo,
        val flashIoMax: Int,
    )

    var flashIoMax: Int = 512
        private set

    fun inquiry(): InquiryInfo {
        val cdb = byteArrayOf(0x12, 0x00, 0x00, 0x00, 0x24, 0x00)
        val data = ByteArray(36)
        transport.execute(cdb, dataIn = data)
        return InquiryInfo(
            vendor = String(data, 8, 8, Charsets.US_ASCII).trim(),
            product = String(data, 16, 16, Charsets.US_ASCII).trim(),
            revision = String(data, 32, 4, Charsets.US_ASCII).trim(),
        )
    }

    private fun buildCdb(cmd: Int, args: ByteArray = ByteArray(0)): ByteArray {
        val cdb = ByteArray(16) { 0xFF.toByte() }
        JieLiCrypto.putU16Be(cdb, 0, cmd)
        require(args.size <= 14) { "CDB args too long: ${args.size}" }
        System.arraycopy(args, 0, cdb, 2, args.size)
        return cdb
    }

    private fun cmdExec(cmd: Int, args: ByteArray = ByteArray(0), timeoutMs: Int = 10_000): ByteArray {
        val resp = ByteArray(16)
        transport.execute(buildCdb(cmd, args), dataIn = resp, timeoutMs = timeoutMs)
        val rcmd = JieLiCrypto.u16Be(resp, 0)
        if (rcmd != cmd) {
            throw ScsiException(
                "JieLi 命令响应不匹配: sent=0x%04x, got=0x%04x (%s)"
                    .format(cmd, rcmd, JieLiCrypto.toHex(resp))
            )
        }
        return resp.copyOfRange(2, 16)
    }

    private fun cmdExecDataIn(cmd: Int, args: ByteArray, length: Int, timeoutMs: Int = 10_000): ByteArray {
        val buf = ByteArray(length)
        val got = transport.execute(buildCdb(cmd, args), dataIn = buf, timeoutMs = timeoutMs)
        if (got != length) {
            throw ScsiException("JieLi Data-In 长度不足 (cmd=0x%04x, got=$got/$length)".format(cmd))
        }
        return buf
    }

    private fun cmdExecDataOut(cmd: Int, args: ByteArray, data: ByteArray, timeoutMs: Int = 10_000) {
        val sent = transport.execute(buildCdb(cmd, args), dataOut = data, timeoutMs = timeoutMs)
        if (sent != data.size) {
            throw ScsiException("JieLi Data-Out 长度不足 (cmd=0x%04x, sent=$sent/${data.size})".format(cmd))
        }
    }

    /**
     * Upload MengLi-encrypted br23loader.bin into BR23 SRAM (0x12000) when in raw ROM UBOOT1.00
     * mode, jump into Loader V2, and verify SPI NOR Flash is online.
     *
     * Matches jl-uboot-tool strictly: never sends unsupported Loader V2 commands (like 0xFC0A)
     * to raw ROM UBOOT1.00 before uploading br23loader.bin, because ROM UBOOT sets an error state
     * on unrecognized opcodes.
     */
    fun initializeBr23(
        loaderBytes: ByteArray,
        onLog: (String) -> Unit = {},
    ): SessionInfo {
        if (transport is UsbBotScsiTransport) {
            onLog(L10n.t("USB BOT pipe: ${transport.endpointSummary()}", "USB BOT 通道: ${transport.endpointSummary()}"))
        }
        val inq = inquiry()
        onLog("USB SCSI INQUIRY: vendor=${inq.vendor}, product=${inq.product}, rev=${inq.revision}")
        if (!inq.vendor.equals("BR23", ignoreCase = true)) {
            throw ScsiException(
                L10n.t(
                    "Unsupported chip family '${inq.vendor}'; this tool only supports BR23 (AC6951C)",
                    "芯片族不匹配: 检测到 '${inq.vendor}'，本工具仅支持 BR23 (AC6951C)",
                )
            )
        }

        var uploaded = false
        if (inq.product == "UBOOT1.00") {
            val needUpload = loaderBytes.isNotEmpty()
            if (needUpload) {
                Br23LoaderManager.verifyLoaderBytes(loaderBytes)
                onLog(
                    L10n.t(
                        "Uploading BR23 USB Loader to SRAM (0x12000, ${loaderBytes.size} B)...",
                        "正在加载 BR23 USB Loader 到 SRAM (0x12000, ${loaderBytes.size} B)...",
                    )
                )
                var firstChunkErr: Exception? = null
                try {
                    var off = 0
                    while (off < loaderBytes.size) {
                        val end = minOf(loaderBytes.size, off + BR23_LOADER_CHUNK)
                        val chunk = loaderBytes.copyOfRange(off, end)
                        memWrite(BR23_LOADER_ADDR + off, chunk)
                        off = end
                    }
                    memJump(BR23_LOADER_ADDR, BR23_LOADER_ARG_SPI_NOR)
                    uploaded = true
                    onLog(
                        L10n.t(
                            "BR23 USB Loader started (arg=0x%04x)",
                            "BR23 USB Loader 启动成功 (arg=0x%04x)",
                        ).format(BR23_LOADER_ARG_SPI_NOR)
                    )
                } catch (e: Exception) {
                    firstChunkErr = e
                    val alreadyOnline = try {
                        getOnlineDevice().isSpiNor
                    } catch (_: Exception) {
                        false
                    }
                    if (alreadyOnline) {
                        onLog(L10n.t("BR23 USB Loader already resident; skipping upload", "检测到 BR23 USB Loader 已常驻，跳过重复加载"))
                        firstChunkErr = null
                    }
                }
                if (firstChunkErr != null) {
                    throw firstChunkErr
                }
            }
        }

        val online = getOnlineDevice()
        if (!online.isSpiNor) {
            throw ScsiException(
                L10n.t(
                    "No online SPI NOR Flash detected (type=${online.typeName}, id=0x%06x)",
                    "未检测到在线 SPI NOR Flash (type=${online.typeName}, id=0x%06x)",
                ).format(online.id)
            )
        }
        val key = try {
            readChipKey()
        } catch (_: Exception) {
            null
        }
        flashIoMax = try {
            val sz = getUsbBufferSize()
            sz.coerceIn(256, 16_384)
        } catch (_: Exception) {
            512
        }

        onLog(
            L10n.t(
                "SPI NOR ready: ${online.typeName} ID=0x%06x, ChipKey=%s, USB buf=%d B",
                "SPI NOR 就绪: ${online.typeName} ID=0x%06x, ChipKey=%s, USB块=%d B",
            ).format(
                online.id,
                key?.let { "0x%04x".format(it) } ?: "N/A",
                flashIoMax,
            )
        )

        return SessionInfo(
            inquiry = inq,
            loaderUploaded = uploaded,
            chipKey = key,
            onlineDevice = online,
            flashIoMax = flashIoMax,
        )
    }

    fun memWrite(addr: Int, data: ByteArray) {
        val args = ByteArray(9)
        JieLiCrypto.putU32Be(args, 0, addr.toLong() and 0xFFFF_FFFFL)
        JieLiCrypto.putU16Be(args, 4, data.size)
        args[6] = 0x00
        JieLiCrypto.putU16Le(args, 7, JieLiCrypto.crc16Jl(data))
        cmdExecDataOut(CMD_WRITE_MEMORY, args, data)
    }

    fun memJump(addr: Int, arg: Int) {
        val args = ByteArray(6)
        JieLiCrypto.putU32Be(args, 0, addr.toLong() and 0xFFFF_FFFFL)
        JieLiCrypto.putU16Be(args, 4, arg)
        cmdExec(CMD_JUMP_TO_MEMORY, args, timeoutMs = 10_000)
    }

    fun readChipKey(arg: Int = 0xAC6900): Int {
        val args = ByteArray(4)
        JieLiCrypto.putU32Be(args, 0, arg.toLong() and 0xFFFF_FFFFL)
        val resp = cmdExec(CMD_READ_KEY, args)
        val reversed = byteArrayOf(resp[5], resp[4])
        val decoded = JieLiCrypto.crcCipher(reversed)
        return JieLiCrypto.u16Le(decoded, 0)
    }

    fun getOnlineDevice(): OnlineDeviceInfo {
        val resp = cmdExec(CMD_GET_ONLINE_DEVICE)
        return OnlineDeviceInfo(
            type = resp[0].toInt() and 0xFF,
            id = JieLiCrypto.u32Le(resp, 2),
        )
    }

    fun getUsbBufferSize(): Int {
        val resp = cmdExec(CMD_GET_USB_BUFF_SIZE)
        return JieLiCrypto.u32Be(resp, 0).toInt()
    }

    fun flashReadChunk(addr: Int, size: Int): ByteArray {
        val args = ByteArray(6)
        JieLiCrypto.putU32Be(args, 0, addr.toLong() and 0xFFFF_FFFFL)
        JieLiCrypto.putU16Be(args, 4, size)
        return cmdExecDataIn(CMD_READ_FLASH, args, size)
    }

    fun flashRead(
        addr: Int,
        length: Int,
        onProgress: (done: Int, total: Int) -> Unit = { _, _ -> },
    ): ByteArray {
        val out = ByteArray(length)
        var done = 0
        while (done < length) {
            val n = minOf(flashIoMax, length - done)
            val chunk = flashReadChunk(addr + done, n)
            System.arraycopy(chunk, 0, out, done, n)
            done += n
            onProgress(done, length)
        }
        return out
    }

    fun flashEraseBlock64k(addr: Int) {
        val args = ByteArray(4)
        JieLiCrypto.putU32Be(args, 0, addr.toLong() and 0xFFFF_FFFFL)
        cmdExec(CMD_ERASE_FLASH_BLOCK, args, timeoutMs = 15_000)
    }

    fun flashEraseSector4k(addr: Int) {
        val args = ByteArray(4)
        JieLiCrypto.putU32Be(args, 0, addr.toLong() and 0xFFFF_FFFFL)
        cmdExec(CMD_ERASE_FLASH_SECTOR, args, timeoutMs = 10_000)
    }

    fun flashEraseRange(
        addr: Int,
        length: Int,
        onProgress: (done: Int, total: Int) -> Unit = { _, _ -> },
    ) {
        val start = addr and 0xFFF.inv()
        val end = (addr + length + 0xFFF) and 0xFFF.inv()
        val total = end - start
        var cur = start
        while (cur < end) {
            val step = if ((cur and 0xFFFF) == 0 && (end - cur) >= 0x10000) {
                flashEraseBlock64k(cur)
                0x10000
            } else {
                flashEraseSector4k(cur)
                0x1000
            }
            cur += step
            onProgress(cur - start, total)
        }
    }

    fun flashWriteChunk(addr: Int, data: ByteArray) {
        val args = ByteArray(9)
        JieLiCrypto.putU32Be(args, 0, addr.toLong() and 0xFFFF_FFFFL)
        JieLiCrypto.putU16Be(args, 4, data.size)
        args[6] = 0x00
        JieLiCrypto.putU16Le(args, 7, JieLiCrypto.crc16Jl(data))
        cmdExecDataOut(CMD_WRITE_FLASH, args, data, timeoutMs = 10_000)
    }

    fun flashEraseAndWrite(
        addr: Int,
        data: ByteArray,
        onEraseProgress: (done: Int, total: Int) -> Unit = { _, _ -> },
        onWriteProgress: (done: Int, total: Int) -> Unit = { _, _ -> },
    ) {
        flashEraseRange(addr, data.size, onEraseProgress)
        var done = 0
        while (done < data.size) {
            val n = minOf(flashIoMax, data.size - done)
            val chunk = data.copyOfRange(done, done + n)
            flashWriteChunk(addr + done, chunk)
            done += n
            onWriteProgress(done, data.size)
        }
    }

    fun resetAndRunApp(code: Int = 1) {
        val args = ByteArray(4)
        JieLiCrypto.putU32Be(args, 0, code.toLong() and 0xFFFF_FFFFL)
        try {
            cmdExec(CMD_RUN_APP, args, timeoutMs = 3_000)
        } catch (_: ScsiException) {
            // Expected when BR23 resets immediately and drops USB before sending CSW.
        }
    }

    override fun close() {
        transport.close()
    }
}
