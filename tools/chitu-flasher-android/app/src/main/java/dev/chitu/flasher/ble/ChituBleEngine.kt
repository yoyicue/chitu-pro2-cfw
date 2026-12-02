// SPDX-License-Identifier: GPL-3.0-or-later
package dev.chitu.flasher.ble

import android.annotation.SuppressLint
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothGatt
import android.bluetooth.BluetoothGattCallback
import android.bluetooth.BluetoothGattCharacteristic
import android.bluetooth.BluetoothGattDescriptor
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothProfile
import android.bluetooth.BluetoothStatusCodes
import android.bluetooth.le.ScanCallback
import android.bluetooth.le.ScanResult
import android.bluetooth.le.ScanSettings
import android.content.Context
import android.os.Build
import dev.chitu.flasher.core.ChituImage
import dev.chitu.flasher.core.JieLiCrypto
import dev.chitu.flasher.core.L10n
import kotlinx.coroutines.CompletableDeferred
import kotlinx.coroutines.TimeoutCancellationException
import kotlinx.coroutines.channels.Channel
import kotlinx.coroutines.delay
import kotlinx.coroutines.sync.Mutex
import kotlinx.coroutines.sync.withLock
import kotlinx.coroutines.withTimeout
import java.util.UUID

/**
 * Unrooted Android BluetoothGatt engine implementing:
 *  1) Mobapad-Pro2-HD BLE scan (distinguishing stock HOGP 0x1812 vs CFW 0xFF00)
 *  2) 0xFF00 (FF01/FF02) 0x84/01 identity verification & 0x53/10 hands-free UBOOT trigger
 *  3) 0xFF10 (FF11/FF12) Dual-Bank BLE OTA (0x50 -> 0x51 -> 0x52 -> 0x53)
 */
class ChituBleEngine(private val context: Context) {

    companion object {
        const val TARGET_NAME_SUBSTR = "Mobapad-Pro2-HD"

        val UUID_SVC_FF00: UUID = UUID.fromString("0000ff00-0000-1000-8000-00805f9b34fb")
        val UUID_CHAR_FF01: UUID = UUID.fromString("0000ff01-0000-1000-8000-00805f9b34fb")
        val UUID_CHAR_FF02: UUID = UUID.fromString("0000ff02-0000-1000-8000-00805f9b34fb")
        val UUID_SVC_FF10: UUID = UUID.fromString("0000ff10-0000-1000-8000-00805f9b34fb")
        val UUID_CHAR_FF11: UUID = UUID.fromString("0000ff11-0000-1000-8000-00805f9b34fb")
        val UUID_CHAR_FF12: UUID = UUID.fromString("0000ff12-0000-1000-8000-00805f9b34fb")
        val UUID_CCCD: UUID = UUID.fromString("00002902-0000-1000-8000-00805f9b34fb")
        val UUID_HID_1812: UUID = UUID.fromString("00001812-0000-1000-8000-00805f9b34fb")

        fun parseBleUbootAck(pkt: ByteArray): Int? {
            if (pkt.size >= 5 && pkt[1] == 0x53.toByte() && pkt[2] == 0x10.toByte()) {
                return pkt[4].toInt() and 0xFF
            }
            return null
        }

        fun buildReadyPacket(encLen: Int, encCrc16: Int): ByteArray = byteArrayOf(
            0x08,
            0x50,
            0x00,
            ((encCrc16 ushr 8) and 0xFF).toByte(),
            (encCrc16 and 0xFF).toByte(),
            ((encLen ushr 16) and 0xFF).toByte(),
            ((encLen ushr 8) and 0xFF).toByte(),
            (encLen and 0xFF).toByte(),
        )
    }

    data class ScannedController(
        val device: BluetoothDevice,
        val name: String,
        val address: String,
        val rssi: Int,
        val advertisesHid1812: Boolean,
        val advertisesFf00: Boolean,
    ) {
        val modeHint: String
            get() = when {
                advertisesHid1812 -> L10n.t("Stock/HOGP ADV (0x1812)", "原厂/HOGP 广播 (0x1812)")
                advertisesFf00 -> L10n.t("CFW ADV (0xFF00)", "CFW 广播 (0xFF00)")
                else -> "Pro2-HD BLE"
            }
    }

    data class OtaProgress(
        val sentBytes: Int,
        val totalBytes: Int,
        val bytesPerSecond: Double,
    )

    private fun bluetoothAdapter(): BluetoothAdapter {
        val mgr = context.getSystemService(Context.BLUETOOTH_SERVICE) as? BluetoothManager
            ?: throw IllegalStateException(L10n.t("Bluetooth service unavailable", "系统不支持蓝牙服务"))
        val adapter = mgr.adapter
            ?: throw IllegalStateException(L10n.t("No Bluetooth adapter found", "未检测到蓝牙适配器"))
        if (!adapter.isEnabled) {
            throw IllegalStateException(L10n.t("Please turn on Bluetooth in system settings", "请先在系统设置中打开蓝牙"))
        }
        return adapter
    }

    @SuppressLint("MissingPermission")
    suspend fun scanControllers(
        durationMs: Long = 5000L,
        onLog: (String) -> Unit = {},
    ): List<ScannedController> {
        val adapter = bluetoothAdapter()
        val scanner = adapter.bluetoothLeScanner
            ?: throw IllegalStateException(L10n.t("BLE scanner unavailable; ensure Bluetooth is enabled", "BLE 扫描器不可用，请确认蓝牙已开启"))

        val found = LinkedHashMap<String, ScannedController>()
        val lock = Any()
        val callback = object : ScanCallback() {
            override fun onScanResult(callbackType: Int, result: ScanResult) {
                val dev = result.device ?: return
                val name = result.scanRecord?.deviceName ?: dev.name ?: ""
                if (!name.contains(TARGET_NAME_SUBSTR, ignoreCase = false)) return
                val uuids = result.scanRecord?.serviceUuids.orEmpty().map { it.uuid }
                val entry = ScannedController(
                    device = dev,
                    name = name,
                    address = dev.address,
                    rssi = result.rssi,
                    advertisesHid1812 = uuids.contains(UUID_HID_1812),
                    advertisesFf00 = uuids.contains(UUID_SVC_FF00),
                )
                synchronized(lock) {
                    val isNew = !found.containsKey(dev.address)
                    found[dev.address] = entry
                    if (isNew) {
                        onLog(
                            L10n.t(
                                "Found controller: ${entry.name} [${entry.address}] RSSI=${entry.rssi} (${entry.modeHint})",
                                "发现手柄: ${entry.name} [${entry.address}] RSSI=${entry.rssi} (${entry.modeHint})",
                            )
                        )
                    }
                }
            }

            override fun onScanFailed(errorCode: Int) {
                onLog(L10n.t("BLE scan failed with errorCode=$errorCode", "BLE 扫描返回错误码: $errorCode"))
            }
        }

        val settings = ScanSettings.Builder()
            .setScanMode(ScanSettings.SCAN_MODE_LOW_LATENCY)
            .build()

        onLog(L10n.t("Scanning for $TARGET_NAME_SUBSTR (${durationMs / 1000}s)...", "开始扫描 $TARGET_NAME_SUBSTR (${durationMs / 1000}s)..."))
        scanner.startScan(null, settings, callback)
        try {
            delay(durationMs)
        } finally {
            try {
                scanner.stopScan(callback)
            } catch (_: Exception) {
            }
        }

        return synchronized(lock) { found.values.sortedByDescending { it.rssi } }
    }

    @SuppressLint("MissingPermission")
    private class GattSession(
        private val context: Context,
        private val device: BluetoothDevice,
        private val onLog: (String) -> Unit,
    ) : AutoCloseable {

        private val opMutex = Mutex()
        private val connectedDeferred = CompletableDeferred<Unit>()
        private val servicesDeferred = CompletableDeferred<Unit>()

        @Volatile
        private var pendingWrite: CompletableDeferred<Int>? = null

        @Volatile
        private var pendingDescWrite: CompletableDeferred<Int>? = null

        @Volatile
        private var disconnected = false

        val ff02Channel = Channel<ByteArray>(Channel.UNLIMITED)
        val ff11Channel = Channel<ByteArray>(Channel.UNLIMITED)

        private var gatt: BluetoothGatt? = null

        private val callback = object : BluetoothGattCallback() {
            override fun onConnectionStateChange(g: BluetoothGatt, status: Int, newState: Int) {
                if (newState == BluetoothProfile.STATE_CONNECTED && status == BluetoothGatt.GATT_SUCCESS) {
                    if (!connectedDeferred.isCompleted) {
                        connectedDeferred.complete(Unit)
                    }
                    g.discoverServices()
                } else {
                    disconnected = true
                    val err = IllegalStateException(
                        L10n.t(
                            "BLE disconnected (status=$status, state=$newState)",
                            "BLE 连接断开 (status=$status, state=$newState)",
                        )
                    )
                    if (!connectedDeferred.isCompleted) connectedDeferred.completeExceptionally(err)
                    if (!servicesDeferred.isCompleted) servicesDeferred.completeExceptionally(err)
                    pendingWrite?.completeExceptionally(err)
                    pendingDescWrite?.completeExceptionally(err)
                    ff02Channel.close(err)
                    ff11Channel.close(err)
                }
            }

            override fun onServicesDiscovered(g: BluetoothGatt, status: Int) {
                if (status == BluetoothGatt.GATT_SUCCESS) {
                    servicesDeferred.complete(Unit)
                } else {
                    servicesDeferred.completeExceptionally(
                        IllegalStateException(L10n.t("GATT service discovery failed (status=$status)", "GATT 服务发现失败 (status=$status)"))
                    )
                }
            }

            override fun onCharacteristicWrite(
                g: BluetoothGatt,
                characteristic: BluetoothGattCharacteristic,
                status: Int,
            ) {
                pendingWrite?.complete(status)
            }

            override fun onDescriptorWrite(
                g: BluetoothGatt,
                descriptor: BluetoothGattDescriptor,
                status: Int,
            ) {
                pendingDescWrite?.complete(status)
            }

            override fun onCharacteristicChanged(
                g: BluetoothGatt,
                characteristic: BluetoothGattCharacteristic,
                value: ByteArray,
            ) {
                dispatchNotify(characteristic.uuid, value.copyOf())
            }

            @Deprecated("Deprecated in Android 13")
            override fun onCharacteristicChanged(
                g: BluetoothGatt,
                characteristic: BluetoothGattCharacteristic,
            ) {
                if (Build.VERSION.SDK_INT < Build.VERSION_CODES.TIRAMISU) {
                    @Suppress("DEPRECATION")
                    val v = characteristic.value?.copyOf() ?: return
                    dispatchNotify(characteristic.uuid, v)
                }
            }
        }

        private fun dispatchNotify(uuid: UUID, data: ByteArray) {
            when (uuid) {
                UUID_CHAR_FF02 -> ff02Channel.trySend(data)
                UUID_CHAR_FF11 -> ff11Channel.trySend(data)
            }
        }

        suspend fun connectAndDiscover(timeoutMs: Long = 15_000L) {
            gatt = device.connectGatt(context, false, callback, BluetoothDevice.TRANSPORT_LE)
                ?: throw IllegalStateException("connectGatt returned null")
            withTimeout(timeoutMs) {
                connectedDeferred.await()
                servicesDeferred.await()
            }
            try {
                gatt?.requestConnectionPriority(BluetoothGatt.CONNECTION_PRIORITY_HIGH)
            } catch (_: Exception) {
            }
        }

        fun findChar(serviceUuid: UUID, charUuid: UUID): BluetoothGattCharacteristic? =
            gatt?.getService(serviceUuid)?.getCharacteristic(charUuid)

        suspend fun setNotify(
            characteristic: BluetoothGattCharacteristic,
            enable: Boolean,
            timeoutMs: Long = 5_000L,
        ) = opMutex.withLock {
            val g = gatt ?: throw IllegalStateException(L10n.t("GATT not connected", "GATT 未连接"))
            if (!g.setCharacteristicNotification(characteristic, enable)) {
                throw IllegalStateException("setCharacteristicNotification(${characteristic.uuid}) failed")
            }
            val cccd = characteristic.getDescriptor(UUID_CCCD)
                ?: throw IllegalStateException("Missing CCCD (0x2902) on ${characteristic.uuid}")
            val payload = if (enable) {
                BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE
            } else {
                BluetoothGattDescriptor.DISABLE_NOTIFICATION_VALUE
            }
            val deferred = CompletableDeferred<Int>()
            pendingDescWrite = deferred
            try {
                val started = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
                    g.writeDescriptor(cccd, payload) == BluetoothStatusCodes.SUCCESS
                } else {
                    @Suppress("DEPRECATION")
                    cccd.value = payload
                    @Suppress("DEPRECATION")
                    g.writeDescriptor(cccd)
                }
                if (!started) throw IllegalStateException("writeDescriptor(${characteristic.uuid}) failed to start")
                val st = withTimeout(timeoutMs) { deferred.await() }
                if (st != BluetoothGatt.GATT_SUCCESS) {
                    throw IllegalStateException("writeDescriptor(${characteristic.uuid}) failed (status=$st)")
                }
            } finally {
                pendingDescWrite = null
            }
        }

        suspend fun writeNoResponse(
            characteristic: BluetoothGattCharacteristic,
            data: ByteArray,
            timeoutMs: Long = 4_000L,
        ) = opMutex.withLock {
            val g = gatt ?: throw IllegalStateException(L10n.t("GATT not connected", "GATT 未连接"))
            if (disconnected) throw IllegalStateException(L10n.t("BLE disconnected", "BLE 已断开"))
            val deferred = CompletableDeferred<Int>()
            pendingWrite = deferred
            try {
                val started = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
                    g.writeCharacteristic(
                        characteristic,
                        data,
                        BluetoothGattCharacteristic.WRITE_TYPE_NO_RESPONSE,
                    ) == BluetoothStatusCodes.SUCCESS
                } else {
                    @Suppress("DEPRECATION")
                    characteristic.writeType = BluetoothGattCharacteristic.WRITE_TYPE_NO_RESPONSE
                    @Suppress("DEPRECATION")
                    characteristic.value = data
                    @Suppress("DEPRECATION")
                    g.writeCharacteristic(characteristic)
                }
                if (!started) throw IllegalStateException("writeCharacteristic(${characteristic.uuid}) failed to start")
                val st = withTimeout(timeoutMs) { deferred.await() }
                if (st != BluetoothGatt.GATT_SUCCESS) {
                    throw IllegalStateException("writeCharacteristic(${characteristic.uuid}) failed (status=$st)")
                }
            } finally {
                pendingWrite = null
            }
        }

        override fun close() {
            val g = gatt
            gatt = null
            if (g != null) {
                try {
                    g.disconnect()
                } catch (_: Exception) {
                }
                try {
                    g.close()
                } catch (_: Exception) {
                }
            }
            ff02Channel.close()
            ff11Channel.close()
            onLog(L10n.t("BLE GATT session closed", "BLE GATT 会话已关闭"))
        }
    }

    suspend fun runBleOta(
        device: BluetoothDevice,
        image: ChituImage.VerifiedImage,
        pacingMs: Long = 6L,
        onProgress: (OtaProgress) -> Unit = {},
        onLog: (String) -> Unit = {},
    ) {
        val enc = image.encPayload
        val total = enc.size
        val crc = image.encCrc16
        onLog(
            L10n.t(
                "Preparing BLE OTA: ${image.fileName} ($total B, ENC CRC16=0x%04x)",
                "准备 BLE OTA: ${image.fileName} ($total B, ENC CRC16=0x%04x)",
            ).format(crc)
        )

        GattSession(context, device, onLog).use { sess ->
            onLog(L10n.t("Connecting unrooted BLE GATT (${device.address})...", "正在免 Root 连接 BLE GATT (${device.address})..."))
            sess.connectAndDiscover()
            onLog(L10n.t("GATT services discovered", "GATT 服务发现完成"))

            // Step 0: Best-effort 0xFF00 identity pre-check (0x84/01 -> proj=562115 hw=0113a0)
            val ff01 = sess.findChar(UUID_SVC_FF00, UUID_CHAR_FF01)
            val ff02 = sess.findChar(UUID_SVC_FF00, UUID_CHAR_FF02)
            if (ff01 != null && ff02 != null) {
                try {
                    sess.setNotify(ff02, true)
                    delay(80)
                    sess.writeNoResponse(ff01, byteArrayOf(0x05, 0x84.toByte(), 0x01, 0x00, 0x00))
                    val ver = withTimeout(2_500L) {
                        while (true) {
                            val pkt = sess.ff02Channel.receive()
                            if (pkt.size >= 17 && pkt[1] == 0x84.toByte()) return@withTimeout pkt
                        }
                        @Suppress("UNREACHABLE_CODE")
                        ByteArray(0)
                    }
                    val proj = JieLiCrypto.toHex(ver.copyOfRange(4, 7), "")
                    val fw = JieLiCrypto.toHex(ver.copyOfRange(10, 14), "")
                    val hw = JieLiCrypto.toHex(ver.copyOfRange(14, 17), "")
                    if (proj != "562115" || hw != "0113a0") {
                        throw IllegalStateException(
                            L10n.t(
                                "Unexpected controller identity: proj=$proj hw=$hw (expected 562115 / 0113a0)",
                                "设备身份不匹配: proj=$proj hw=$hw (期望 562115 / 0113a0)",
                            )
                        )
                    }
                    onLog(
                        L10n.t(
                            "Verified Pro2-HD identity (proj=$proj, hw=$hw, fw=$fw)",
                            "身份核验通过: Pro2-HD (proj=$proj, hw=$hw, fw=$fw)",
                        )
                    )
                } catch (e: IllegalStateException) {
                    if (e.message?.contains("562115") == true) throw e
                    onLog(L10n.t("Skipping 0x84/01 identity pre-check (${e.message}); proceeding on 0xFF10", "跳过 0x84/01 身份预检 (${e.message})，继续 0xFF10 OTA"))
                } catch (e: Exception) {
                    onLog(L10n.t("Skipping 0x84/01 identity pre-check (${e.message}); proceeding on 0xFF10", "跳过 0x84/01 身份预检 (${e.message})，继续 0xFF10 OTA"))
                } finally {
                    try {
                        sess.setNotify(ff02, false)
                    } catch (_: Exception) {
                    }
                }
            }

            val ff11 = sess.findChar(UUID_SVC_FF10, UUID_CHAR_FF11)
                ?: throw IllegalStateException(L10n.t("Device missing OTA control char 0xFF11", "设备缺少 OTA 控制特征 0xFF11"))
            val ff12 = sess.findChar(UUID_SVC_FF10, UUID_CHAR_FF12)
                ?: throw IllegalStateException(L10n.t("Device missing OTA data char 0xFF12", "设备缺少 OTA 数据特征 0xFF12"))

            sess.setNotify(ff11, true)
            delay(100)

            // Step 1: Ready (0x50)
            onLog(L10n.t("Sending OTA Ready (0x50)...", "发送 OTA Ready (0x50)..."))
            sess.writeNoResponse(ff11, buildReadyPacket(total, crc))
            val readyRsp = withTimeout(5_000L) { sess.ff11Channel.receive() }
            if (readyRsp.size < 4 || readyRsp[1] != 0x50.toByte() || readyRsp[2] != 0x00.toByte() || readyRsp[3] != 0x00.toByte()) {
                val code = if (readyRsp.size >= 4) readyRsp[3].toInt() and 0xFF else 0xFF
                if (code == 0x03) {
                    throw IllegalStateException(
                        L10n.t(
                            "Refused (status=0x03): Controller is already running from Bank A; Bank B stock recovery slot is write-protected! Connect USB-C and use Maintenance -> Flash Bank A.",
                            "手柄拒绝无线写入 (status=0x03)：当前正运行在 Bank A，Bank B 原厂恢复分区受写保护！请插上 USB-C 线并在「日常维护」使用 UBOOT 快刷。",
                        )
                    )
                }
                throw IllegalStateException(L10n.t("OTA Ready failed: ${JieLiCrypto.toHex(readyRsp)}", "OTA Ready 失败: ${JieLiCrypto.toHex(readyRsp)}"))
            }

            // Step 2: Query block size (0x51)
            sess.writeNoResponse(ff11, byteArrayOf(0x03, 0x51, 0x00))
            val blkRsp = withTimeout(3_000L) { sess.ff11Channel.receive() }
            if (blkRsp.size < 5 || blkRsp[1] != 0x51.toByte() || blkRsp[2] != 0x00.toByte()) {
                throw IllegalStateException(L10n.t("OTA block size query failed: ${JieLiCrypto.toHex(blkRsp)}", "OTA 块大小协商失败: ${JieLiCrypto.toHex(blkRsp)}"))
            }
            val rawBlkSz = ((blkRsp[3].toInt() and 0xFF) shl 8) or (blkRsp[4].toInt() and 0xFF)
            val blkSz = if (rawBlkSz in 20..4096) rawBlkSz else 400
            onLog(
                L10n.t(
                    "Negotiated block size: $blkSz B — streaming 20B chunks (${pacingMs}ms pacing)...",
                    "协商块大小: $blkSz B，开始传输 (单包 20B，间隔 ${pacingMs}ms)...",
                )
            )

            // Step 3: Stream 20-byte chunks on FF12 and await 0x52 ACK every blkSz bytes
            val t0 = System.nanoTime()
            var sent = 0
            while (sent < total) {
                val blkEnd = minOf(total, sent + blkSz)
                while (sent < blkEnd) {
                    val chunkEnd = minOf(blkEnd, sent + 20)
                    val chunk = enc.copyOfRange(sent, chunkEnd)
                    sess.writeNoResponse(ff12, chunk)
                    sent = chunkEnd
                    if (pacingMs > 0L) delay(pacingMs)
                }
                val ack = withTimeout(8_000L) { sess.ff11Channel.receive() }
                if (ack.size < 4 || ack[1] != 0x52.toByte() || ack[3] != 0x00.toByte()) {
                    throw IllegalStateException(
                        L10n.t("Block ACK error @ $sent/$total: ${JieLiCrypto.toHex(ack)}", "块校验失败 @ $sent/$total: ${JieLiCrypto.toHex(ack)}")
                    )
                }
                if (ack.size >= 8) {
                    val devOff = JieLiCrypto.u32Be(ack, 4).toInt()
                    if (devOff != blkEnd) {
                        throw IllegalStateException(
                            L10n.t(
                                "Block offset mismatch: device=$devOff, expected=$blkEnd (${JieLiCrypto.toHex(ack)})",
                                "块偏移不一致: device=$devOff, expected=$blkEnd (${JieLiCrypto.toHex(ack)})",
                            )
                        )
                    }
                }
                val elapsedS = maxOf(0.001, (System.nanoTime() - t0) / 1e9)
                onProgress(OtaProgress(sent, total, sent / elapsedS))
            }

            // Step 4: Finalize & commit (0x53)
            delay(100)
            onLog(L10n.t("Transfer complete — sending 0x53 commit & full CRC-16 check...", "传输完成，发送 0x53 提交并校验整包 CRC-16..."))
            sess.writeNoResponse(ff11, byteArrayOf(0x03, 0x53, 0x00))
            val fin = withTimeout(10_000L) { sess.ff11Channel.receive() }
            if (fin.size >= 4 && fin[1] == 0x53.toByte() && fin[2] == 0x00.toByte() && fin[3] == 0x00.toByte()) {
                onLog(
                    L10n.t(
                        "Full CRC-16 verified & header committed! Controller rebooting into CFW...",
                        "整包 CRC-16 校验通过，双分区头已提交！手柄正在自动重启进入自制固件...",
                    )
                )
                return
            }
            throw IllegalStateException(L10n.t("OTA Finalize failed: ${JieLiCrypto.toHex(fin)}", "OTA Finalize 失败: ${JieLiCrypto.toHex(fin)}"))
        }
    }

    suspend fun triggerBleUboot(
        device: BluetoothDevice,
        isUsbUbootPresent: () -> Boolean,
        onLog: (String) -> Unit = {},
    ) {
        var currentDevice = device
        var everWrote = false
        var lastErr = L10n.t("no 0x53/10 ACK and no USB 4C4A:2342 detected", "未收到 0x53/10 ACK 且未检测到 USB 4C4A:2342")
        val cmdPkt = byteArrayOf(0x06, 0x53, 0x10, 0x01, 0x01, 0x02)

        try {
            val scanned = scanControllers(durationMs = 2_500L, onLog = onLog)
            val matched = scanned.firstOrNull { it.address.equals(device.address, ignoreCase = true) }
                ?: scanned.singleOrNull()
            if (matched != null) {
                currentDevice = matched.device
                onLog(
                    L10n.t(
                        "Refreshed BLE advertisement cache: ${matched.address} (${matched.modeHint})",
                        "已刷新手柄广播缓存: ${matched.address} (${matched.modeHint})",
                    )
                )
            }
        } catch (_: Exception) {
        }

        for (attempt in 1..4) {
            if (everWrote && isUsbUbootPresent()) {
                onLog(L10n.t("Confirmed USB BR23UBOOT1.00 (4C4A:2342) enumerated!", "已确认 USB BR23UBOOT1.00 (4C4A:2342) 枚举成功！"))
                return
            }
            try {
                GattSession(context, currentDevice, onLog).use { sess ->
                    onLog(
                        L10n.t(
                            "Attempt $attempt/4: connecting ${currentDevice.address} to send BLE 0x53/10 UBOOT...",
                            "第 $attempt/4 次连接 ${currentDevice.address} 发送 BLE 0x53/10 进 UBOOT...",
                        )
                    )
                    sess.connectAndDiscover(timeoutMs = 10_000L)
                    val ff01 = sess.findChar(UUID_SVC_FF00, UUID_CHAR_FF01)
                        ?: throw IllegalStateException(L10n.t("Missing 0xFF01 control characteristic", "未找到 0xFF01 控制特征"))
                    val ff02 = sess.findChar(UUID_SVC_FF00, UUID_CHAR_FF02)
                    var hasFf02 = false
                    if (ff02 != null) {
                        try {
                            sess.setNotify(ff02, true)
                            hasFf02 = true
                        } catch (e: Exception) {
                            onLog(L10n.t("FF02 notify unavailable (${e.message}); falling back to USB detection", "FF02 订阅不可用 (${e.message})，改用 USB 枚举检测"))
                        }
                    }

                    everWrote = true
                    sess.writeNoResponse(ff01, cmdPkt)

                    var ackStatus: Int? = null
                    if (hasFf02) {
                        try {
                            ackStatus = withTimeout(1_500L) {
                                while (true) {
                                    val pkt = sess.ff02Channel.receive()
                                    val st = parseBleUbootAck(pkt)
                                    if (st != null) {
                                        onLog(L10n.t("FF02 ACK: ${JieLiCrypto.toHex(pkt)}", "收到 FF02 ACK: ${JieLiCrypto.toHex(pkt)}"))
                                        return@withTimeout st
                                    }
                                }
                                @Suppress("UNREACHABLE_CODE")
                                null
                            }
                        } catch (_: TimeoutCancellationException) {
                        }
                    }

                    if (ackStatus != null) {
                        if (ackStatus != 0) {
                            throw IllegalStateException(
                                L10n.t(
                                    "Controller rejected 0x53/10 UBOOT (status=0x%02x)",
                                    "手柄拒绝 0x53/10 进 UBOOT (status=0x%02x)",
                                ).format(ackStatus)
                            )
                        }
                        delay(300)
                        onLog(
                            L10n.t(
                                "Controller rebooting into BR23UBOOT1.00 (4C4A:2342)! Keep USB-C data cable plugged in.",
                                "手柄已确认进入 BR23UBOOT1.00 (4C4A:2342)！请确认 USB-C 数据线已插好。",
                            )
                        )
                        return
                    }

                    if (waitForUsbUboot(isUsbUbootPresent, 4_000L)) {
                        onLog(L10n.t("Confirmed USB BR23UBOOT1.00 (4C4A:2342) enumerated!", "已确认 USB BR23UBOOT1.00 (4C4A:2342) 枚举成功！"))
                        return
                    }
                    lastErr = L10n.t("no FF02 ACK and 4C4A:2342 did not enumerate", "未收到 FF02 ACK 且 4C4A:2342 未枚举")
                }
            } catch (e: Exception) {
                if (e.message?.contains("0x53/10") == true) throw e
                if (everWrote && waitForUsbUboot(isUsbUbootPresent, 4_000L)) {
                    onLog(L10n.t("BLE dropped on reboot — confirmed 4C4A:2342 enumerated!", "手柄进 UBOOT 后断开 BLE，已确认 4C4A:2342 枚举成功！"))
                    return
                }
                lastErr = e.message ?: e.javaClass.simpleName
                onLog(L10n.t("Attempt $attempt/4 failed: $lastErr", "第 $attempt/4 次尝试失败: $lastErr"))
                delay(800)
            }
        }

        if (everWrote && isUsbUbootPresent()) {
            onLog(L10n.t("Confirmed USB BR23UBOOT1.00 (4C4A:2342) enumerated!", "已确认 USB BR23UBOOT1.00 (4C4A:2342) 枚举成功！"))
            return
        }
        throw IllegalStateException(
            L10n.t(
                "Failed to trigger BLE UBOOT after 4 attempts: $lastErr",
                "BLE 触发 UBOOT 失败 (4 次重试均未成功): $lastErr",
            )
        )
    }

    private suspend fun waitForUsbUboot(isUsbUbootPresent: () -> Boolean, timeoutMs: Long): Boolean {
        val deadline = System.currentTimeMillis() + timeoutMs
        while (System.currentTimeMillis() < deadline) {
            if (isUsbUbootPresent()) return true
            delay(150)
        }
        return isUsbUbootPresent()
    }
}
