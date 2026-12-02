// SPDX-License-Identifier: GPL-3.0-or-later
package dev.chitu.flasher.usb

import android.hardware.usb.UsbConstants
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbDeviceConnection
import android.hardware.usb.UsbEndpoint
import android.hardware.usb.UsbInterface
import android.hardware.usb.UsbManager
import dev.chitu.flasher.core.JieLiCrypto
import dev.chitu.flasher.core.L10n

class ScsiException(message: String, cause: Throwable? = null) : RuntimeException(message, cause)

/**
 * Abstract SCSI command transport so JlUbootProtocol and FlashSafeEngine can be exhaustively
 * unit-tested on JVM with an in-memory 1 MiB NOR Flash mock.
 */
interface ScsiTransport : AutoCloseable {
    fun execute(
        cdb: ByteArray,
        dataOut: ByteArray? = null,
        dataIn: ByteArray? = null,
        timeoutMs: Int = 5_000,
    ): Int
}

/**
 * Unrooted Android USB Mass Storage Bulk-Only Transport (BOT, USB MSC 1.0) over UsbManager.
 * Calls claimInterface(iface, force = true) to detach kernel usb-storage cleanly without root.
 */
class UsbBotScsiTransport private constructor(
    private val connection: UsbDeviceConnection,
    private val usbInterface: UsbInterface,
    private val epIn: UsbEndpoint,
    private val epOut: UsbEndpoint,
    val deviceName: String,
) : ScsiTransport {

    companion object {
        const val UBOOT_VID = 0x4C4A
        const val UBOOT_PID = 0x2342

        private const val CBW_SIGNATURE = 0x43425355L // "USBC"
        private const val CSW_SIGNATURE = 0x53425355L // "USBS"
        private const val CBW_SIZE = 31
        private const val CSW_SIZE = 13
        private const val MAX_BULK_CHUNK = 16_384

        fun findUbootDevices(usbManager: UsbManager): List<UsbDevice> =
            usbManager.deviceList.values
                .filter { it.vendorId == UBOOT_VID && it.productId == UBOOT_PID }
                .sortedBy { it.deviceName }

        fun openSingleBr23Device(usbManager: UsbManager): UsbBotScsiTransport {
            val matches = findUbootDevices(usbManager)
            if (matches.isEmpty()) {
                throw ScsiException(
                    L10n.t(
                        "BR23UBOOT1.00 (4C4A:2342) USB device not found. Connect USB-C and enter UBOOT mode.",
                        "未检测到 BR23UBOOT1.00 (4C4A:2342) USB 设备。请确认 USB-C 线已插好且手柄已进入 UBOOT 模式。",
                    )
                )
            }
            if (matches.size > 1) {
                throw ScsiException(
                    L10n.t(
                        "Detected ${matches.size} BR23UBOOT1.00 devices; refusing to operate. Keep only 1 controller connected.",
                        "检测到 ${matches.size} 台 BR23UBOOT1.00 (4C4A:2342) 设备，为防止误刷已拒绝操作，请只连接 1 台手柄。",
                    )
                )
            }
            return open(usbManager, matches[0])
        }

        fun open(usbManager: UsbManager, device: UsbDevice): UsbBotScsiTransport {
            if (!usbManager.hasPermission(device)) {
                throw ScsiException(
                    L10n.t(
                        "USB permission not granted for ${device.deviceName}. Tap the USB icon in header to authorize.",
                        "尚未获得 USB 设备 ${device.deviceName} 访问权限，请先点击顶部 USB 图标授权。",
                    )
                )
            }

            var chosenIface: UsbInterface? = null
            var chosenIn: UsbEndpoint? = null
            var chosenOut: UsbEndpoint? = null

            for (i in 0 until device.interfaceCount) {
                val iface = device.getInterface(i)
                if (iface.interfaceClass != UsbConstants.USB_CLASS_MASS_STORAGE) continue
                var epIn: UsbEndpoint? = null
                var epOut: UsbEndpoint? = null
                for (e in 0 until iface.endpointCount) {
                    val ep = iface.getEndpoint(e)
                    if (ep.type != UsbConstants.USB_ENDPOINT_XFER_BULK) continue
                    if (ep.direction == UsbConstants.USB_DIR_IN) epIn = ep
                    if (ep.direction == UsbConstants.USB_DIR_OUT) epOut = ep
                }
                if (epIn != null && epOut != null) {
                    chosenIface = iface
                    chosenIn = epIn
                    chosenOut = epOut
                    if (iface.interfaceSubclass == 0x06 && iface.interfaceProtocol == 0x50) break
                }
            }

            val iface = chosenIface
                ?: throw ScsiException("USB 设备 4C4A:2342 未暴露 Mass Storage Bulk 接口")
            val epIn = chosenIn!!
            val epOut = chosenOut!!

            val conn = usbManager.openDevice(device)
                ?: throw ScsiException("UsbManager.openDevice() 失败，请重新插拔 USB 线并再次授权")

            if (!conn.claimInterface(iface, true)) {
                conn.close()
                throw ScsiException(
                    "claimInterface(force=true) 失败：系统存储驱动占用无法释放，请稍等 1 秒重试或重插 USB 线。"
                )
            }

            return UsbBotScsiTransport(conn, iface, epIn, epOut, device.deviceName)
        }
    }

    private var nextTag: Long = 1L
    private var closed = false
    private var inRequestSense = false

    fun endpointSummary(): String =
        "dev=$deviceName iface=${usbInterface.id}(cls=${usbInterface.interfaceClass}/sub=${usbInterface.interfaceSubclass}/proto=${usbInterface.interfaceProtocol}) " +
            "epIn=0x%02x(mps=%d) epOut=0x%02x(mps=%d)".format(
                epIn.address,
                epIn.maxPacketSize,
                epOut.address,
                epOut.maxPacketSize,
            )

    @Synchronized
    override fun execute(
        cdb: ByteArray,
        dataOut: ByteArray?,
        dataIn: ByteArray?,
        timeoutMs: Int,
    ): Int {
        if (closed) throw ScsiException("USB BOT 传输通道已关闭")
        require(cdb.size in 1..16) { "Invalid CDB length ${cdb.size}" }
        require(!(dataOut != null && dataIn != null)) { "Bidirectional SCSI I/O is not supported" }

        val transferLen = dataOut?.size ?: dataIn?.size ?: 0
        val tag = nextTag++
        if (nextTag > 0x7FFF_FFFFL) nextTag = 1L

        val cbw = ByteArray(CBW_SIZE)
        JieLiCrypto.putU32Le(cbw, 0, CBW_SIGNATURE)
        JieLiCrypto.putU32Le(cbw, 4, tag)
        JieLiCrypto.putU32Le(cbw, 8, transferLen.toLong())
        cbw[12] = if (dataIn != null && transferLen > 0) 0x80.toByte() else 0x00.toByte()
        cbw[13] = 0x00
        cbw[14] = cdb.size.toByte()
        System.arraycopy(cdb, 0, cbw, 15, cdb.size)

        val cbwSent = connection.bulkTransfer(epOut, cbw, CBW_SIZE, timeoutMs)
        if (cbwSent != CBW_SIZE) {
            resetRecovery()
            throw ScsiException("BOT CBW 发送失败 (sent=$cbwSent/$CBW_SIZE, cdb=${JieLiCrypto.toHex(cdb)})")
        }

        var transferred = 0
        var dataStalled = false

        if (dataOut != null && dataOut.isNotEmpty()) {
            while (transferred < dataOut.size) {
                val chunk = minOf(MAX_BULK_CHUNK, dataOut.size - transferred)
                val n = connection.bulkTransfer(epOut, dataOut, transferred, chunk, timeoutMs)
                if (n < 0) {
                    clearHalt(epOut)
                    dataStalled = true
                    break
                }
                transferred += n
                if (n < chunk) break
            }
        } else if (dataIn != null && dataIn.isNotEmpty()) {
            while (transferred < dataIn.size) {
                val chunk = minOf(MAX_BULK_CHUNK, dataIn.size - transferred)
                val n = connection.bulkTransfer(epIn, dataIn, transferred, chunk, timeoutMs)
                if (n < 0) {
                    clearHalt(epIn)
                    dataStalled = true
                    break
                }
                transferred += n
                if (n < chunk) break
            }
        }

        val csw = ByteArray(CSW_SIZE)
        var cswRead = connection.bulkTransfer(epIn, csw, CSW_SIZE, timeoutMs)
        if (cswRead < 0) {
            clearHalt(epIn)
            cswRead = connection.bulkTransfer(epIn, csw, CSW_SIZE, timeoutMs)
        }
        if (cswRead != CSW_SIZE) {
            resetRecovery()
            throw ScsiException(
                "BOT CSW 读取失败 (read=$cswRead/$CSW_SIZE, xfer=$transferred/$transferLen, stalled=$dataStalled)"
            )
        }

        val sig = JieLiCrypto.u32Le(csw, 0)
        val cswTag = JieLiCrypto.u32Le(csw, 4)
        val residue = JieLiCrypto.u32Le(csw, 8)
        val status = csw[12].toInt() and 0xFF

        if (sig != CSW_SIGNATURE || cswTag != tag) {
            resetRecovery()
            throw ScsiException(
                "BOT CSW 签名或 Tag 不匹配 (sig=0x%08x, tag=%d/%d, csw=%s)"
                    .format(sig, cswTag, tag, JieLiCrypto.toHex(csw))
            )
        }

        when (status) {
            0x00 -> {
                if (dataStalled) {
                    throw ScsiException("BOT 数据阶段 STALL (xfer=$transferred/$transferLen, residue=$residue)")
                }
                return transferred
            }
            0x01 -> {
                val senseInfo = if (!inRequestSense) {
                    fetchSenseSummary()
                } else {
                    ""
                }
                throw ScsiException(
                    "SCSI 命令失败 (status=0x01, cdb=${JieLiCrypto.toHex(cdb)}, xfer=$transferred/$transferLen, " +
                        "stalled=$dataStalled, residue=$residue$senseInfo)"
                )
            }
            0x02 -> {
                resetRecovery()
                throw ScsiException(
                    "BOT 阶段错误 (status=0x02, cdb=${JieLiCrypto.toHex(cdb)}, xfer=$transferred/$transferLen)，已执行总线恢复"
                )
            }
            else -> {
                resetRecovery()
                throw ScsiException("BOT 未知 CSW 状态 0x%02x (csw=${JieLiCrypto.toHex(csw)})".format(status))
            }
        }
    }

    private fun fetchSenseSummary(): String {
        inRequestSense = true
        return try {
            val sense = ByteArray(18)
            val got = execute(
                cdb = byteArrayOf(0x03, 0x00, 0x00, 0x00, 0x12, 0x00),
                dataIn = sense,
                timeoutMs = 2_000,
            )
            if (got >= 14) {
                val sk = sense[2].toInt() and 0x0F
                val asc = sense[12].toInt() and 0xFF
                val ascq = sense[13].toInt() and 0xFF
                ", sense=SK:0x%02x/ASC:0x%02x/ASCQ:0x%02x [%s]".format(
                    sk,
                    asc,
                    ascq,
                    JieLiCrypto.toHex(sense.copyOf(got)),
                )
            } else {
                ", sense_len=$got"
            }
        } catch (e: Exception) {
            ", sense_err=${e.message}"
        } finally {
            inRequestSense = false
        }
    }

    fun resetRecovery() {
        try {
            connection.controlTransfer(0x21, 0xFF, 0, usbInterface.id, null, 0, 2_000)
        } catch (_: Exception) {
        }
        clearHalt(epIn)
        clearHalt(epOut)
    }

    private fun clearHalt(ep: UsbEndpoint) {
        try {
            connection.controlTransfer(0x02, 0x01, 0, ep.address, null, 0, 2_000)
        } catch (_: Exception) {
        }
    }

    @Synchronized
    override fun close() {
        if (closed) return
        closed = true
        try {
            connection.releaseInterface(usbInterface)
        } catch (_: Exception) {
        }
        try {
            connection.close()
        } catch (_: Exception) {
        }
    }
}
