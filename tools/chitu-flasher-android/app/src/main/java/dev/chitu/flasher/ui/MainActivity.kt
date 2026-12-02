// SPDX-License-Identifier: GPL-3.0-or-later
package dev.chitu.flasher.ui

import android.Manifest
import android.annotation.SuppressLint
import android.app.PendingIntent
import android.content.BroadcastReceiver
import android.content.ClipData
import android.content.ClipboardManager
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.content.pm.PackageManager
import android.content.res.ColorStateList
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbManager
import android.net.Uri
import android.os.Build
import android.os.Bundle
import android.os.PowerManager
import android.provider.OpenableColumns
import android.util.Base64
import android.view.View
import android.view.WindowManager
import android.widget.Toast
import androidx.activity.result.contract.ActivityResultContracts
import androidx.appcompat.app.AppCompatActivity
import androidx.appcompat.app.AppCompatDelegate
import androidx.core.content.ContextCompat
import androidx.core.os.LocaleListCompat
import androidx.core.view.ViewCompat
import androidx.core.view.WindowInsetsCompat
import androidx.lifecycle.lifecycleScope
import com.google.android.material.dialog.MaterialAlertDialogBuilder
import com.google.android.material.tabs.TabLayout
import dev.chitu.flasher.R
import dev.chitu.flasher.ble.ChituBleEngine
import dev.chitu.flasher.core.ChituImage
import dev.chitu.flasher.core.JieLiCrypto
import dev.chitu.flasher.core.L10n
import dev.chitu.flasher.databinding.ActivityMainBinding
import dev.chitu.flasher.mcp.ChituMcpServer
import dev.chitu.flasher.usb.Br23LoaderManager
import dev.chitu.flasher.usb.FlashSafeEngine
import dev.chitu.flasher.usb.JlUbootClient
import dev.chitu.flasher.usb.UsbBotScsiTransport
import kotlinx.coroutines.CancellationException
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import org.json.JSONArray
import org.json.JSONObject
import java.io.File
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

class MainActivity : AppCompatActivity() {

    companion object {
        private const val ACTION_USB_PERMISSION = "dev.chitu.flasher.USB_PERMISSION"
    }

    private enum class PendingSaveAction {
        BACKUP_ONLY,
        NORMALIZE,
    }

    private lateinit var binding: ActivityMainBinding
    private lateinit var usbManager: UsbManager
    private lateinit var bleEngine: ChituBleEngine
    private lateinit var loaderManager: Br23LoaderManager
    private lateinit var mcpServer: ChituMcpServer

    @Volatile
    private var selectedFirmware: ChituImage.VerifiedImage? = null

    @Volatile
    private var loadedBackupBytes: ByteArray? = null

    @Volatile
    private var loadedBackupInfo: ChituImage.Backup1mInfo? = null

    @Volatile
    private var loadedBackupName: String? = null

    @Volatile
    private var selectedBleController: ChituBleEngine.ScannedController? = null

    @Volatile
    private var lastScannedControllers: List<ChituBleEngine.ScannedController> = emptyList()

    @Volatile
    private var lastProgressText: String = ""

    private var activeJob: Job? = null
    private var activeJobCancellable: Boolean = false
    private var wakeLock: PowerManager.WakeLock? = null
    private var pendingBleAction: (() -> Unit)? = null
    private var pendingSaveAction: PendingSaveAction? = null
    private var logExpanded: Boolean = false

    private val timeFmt = SimpleDateFormat("HH:mm:ss", Locale.US)
    private val logLock = Any()
    private val logLines = ArrayDeque<String>(400)

    private val usbReceiver = object : BroadcastReceiver() {
        override fun onReceive(context: Context, intent: Intent) {
            when (intent.action) {
                ACTION_USB_PERMISSION -> {
                    val granted = intent.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false)
                    val dev = extractUsbDevice(intent)
                    appendLog(
                        if (granted) {
                            L10n.t(
                                "USB permission granted: ${dev?.deviceName ?: "4C4A:2342"}",
                                "USB 权限已授予: ${dev?.deviceName ?: "4C4A:2342"}",
                            )
                        } else {
                            L10n.t(
                                "USB permission denied for 4C4A:2342",
                                "USB 权限被拒绝，无法访问 4C4A:2342",
                            )
                        }
                    )
                    refreshUsbStatus()
                }
                UsbManager.ACTION_USB_DEVICE_ATTACHED -> {
                    val dev = extractUsbDevice(intent)
                    if (dev != null && dev.vendorId == UsbBotScsiTransport.UBOOT_VID &&
                        dev.productId == UsbBotScsiTransport.UBOOT_PID
                    ) {
                        appendLog(
                            L10n.t(
                                "Detected BR23UBOOT1.00 (4C4A:2342): ${dev.deviceName}",
                                "检测到 BR23UBOOT1.00 (4C4A:2342) 接入: ${dev.deviceName}",
                            )
                        )
                        if (!usbManager.hasPermission(dev)) {
                            requestUsbPermission(dev)
                        }
                    }
                    refreshUsbStatus()
                }
                UsbManager.ACTION_USB_DEVICE_DETACHED -> {
                    val dev = extractUsbDevice(intent)
                    if (dev != null && dev.vendorId == UsbBotScsiTransport.UBOOT_VID &&
                        dev.productId == UsbBotScsiTransport.UBOOT_PID
                    ) {
                        appendLog(
                            L10n.t(
                                "BR23UBOOT1.00 (4C4A:2342) disconnected",
                                "BR23UBOOT1.00 (4C4A:2342) 已断开",
                            )
                        )
                    }
                    refreshUsbStatus()
                }
            }
        }
    }

    private val blePermissionLauncher =
        registerForActivityResult(ActivityResultContracts.RequestMultiplePermissions()) { results ->
            val allGranted = results.values.all { it }
            if (allGranted) {
                appendLog(L10n.t("Bluetooth permissions granted", "蓝牙权限已就绪"))
                val action = pendingBleAction
                pendingBleAction = null
                action?.invoke()
            } else {
                pendingBleAction = null
                appendLog(L10n.t("Bluetooth permissions denied", "蓝牙权限未授予，无法扫描或连接手柄"))
            }
        }

    private val pickFirmwareLauncher =
        registerForActivityResult(ActivityResultContracts.OpenDocument()) { uri ->
            if (uri != null) loadFirmwareUri(uri)
        }

    private val pickBackupLauncher =
        registerForActivityResult(ActivityResultContracts.OpenDocument()) { uri ->
            if (uri != null) loadBackupUri(uri)
        }

    private val pickLoaderLauncher =
        registerForActivityResult(ActivityResultContracts.OpenDocument()) { uri ->
            if (uri != null) importLoaderUri(uri)
        }

    private val createBackupLauncher =
        registerForActivityResult(ActivityResultContracts.CreateDocument("application/octet-stream")) { uri ->
            val action = pendingSaveAction
            pendingSaveAction = null
            if (uri == null || action == null) {
                appendLog(L10n.t("Backup destination selection cancelled", "已取消选择备份保存路径"))
                return@registerForActivityResult
            }
            when (action) {
                PendingSaveAction.BACKUP_ONLY -> runBackup(uri)
                PendingSaveAction.NORMALIZE -> runNormalize(uri)
            }
        }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        syncLocaleFlag()

        binding = ActivityMainBinding.inflate(layoutInflater)
        setContentView(binding.root)
        lastProgressText = getString(R.string.status_idle)

        ViewCompat.setOnApplyWindowInsetsListener(binding.rootContainer) { v, insets ->
            val bars = insets.getInsets(WindowInsetsCompat.Type.systemBars())
            v.setPadding(bars.left, bars.top, bars.right, bars.bottom)
            insets
        }

        // Keep controls tightly wrapped on portrait screens (zero dead gap) while capping height on
        // short/landscape screens so the flexible log dock always retains generous space.
        binding.rootContainer.addOnLayoutChangeListener { root, _, top, _, bottom, _, _, _, _ ->
            if (logExpanded) return@addOnLayoutChangeListener
            val availH = (bottom - top) - root.paddingTop - root.paddingBottom
            if (availH <= 0) return@addOnLayoutChangeListener
            val maxControlsH = (availH * 0.62f).toInt()
            val child = binding.controlsScrollView.getChildAt(0) ?: return@addOnLayoutChangeListener
            val contentH = child.measuredHeight
            val desiredH = if (contentH > maxControlsH) maxControlsH else android.view.ViewGroup.LayoutParams.WRAP_CONTENT
            val lp = binding.controlsScrollView.layoutParams
            if (lp.height != desiredH) {
                lp.height = desiredH
                binding.controlsScrollView.post { binding.controlsScrollView.layoutParams = lp }
            }
        }

        usbManager = getSystemService(Context.USB_SERVICE) as UsbManager
        bleEngine = ChituBleEngine(this)
        loaderManager = Br23LoaderManager(this)
        mcpServer = ChituMcpServer(
            scope = lifecycleScope,
            port = ChituMcpServer.DEFAULT_PORT,
            handler = buildMcpHandler(),
            onLog = { postLog(it) },
        )

        registerUsbReceiver()
        bindTabsAndButtons()
        refreshUsbStatus()
        refreshBleStatus()
        refreshLoaderStatus()
        mcpServer.start()
        refreshMcpStatus()
        appendLog(
            L10n.t(
                "Chitu Flasher ready (Unrooted BLE + USB-OTG BOT SCSI + LAN MCP).",
                "Chitu Flasher 就绪 (免 Root BLE + USB-OTG BOT SCSI + LAN MCP)。",
            )
        )

        handleIntent(intent)
    }

    private fun syncLocaleFlag() {
        val activeLocale = resources.configuration.locales.get(0) ?: Locale.getDefault()
        L10n.isChinese = activeLocale.language.equals("zh", ignoreCase = true)
    }

    private fun switchLanguage(targetLang: String) {
        val tag = if (targetLang.startsWith("zh", ignoreCase = true)) "zh" else "en"
        L10n.isChinese = (tag == "zh")
        AppCompatDelegate.setApplicationLocales(LocaleListCompat.forLanguageTags(tag))
    }

    override fun onNewIntent(intent: Intent) {
        super.onNewIntent(intent)
        handleIntent(intent)
    }

    override fun onDestroy() {
        super.onDestroy()
        mcpServer.stop()
        activeJob?.cancel()
        releaseWakeLock()
        try {
            unregisterReceiver(usbReceiver)
        } catch (_: Exception) {
        }
    }

    private fun handleIntent(intent: Intent?) {
        if (intent?.action == UsbManager.ACTION_USB_DEVICE_ATTACHED) {
            val dev = extractUsbDevice(intent)
            if (dev != null && dev.vendorId == UsbBotScsiTransport.UBOOT_VID &&
                dev.productId == UsbBotScsiTransport.UBOOT_PID
            ) {
                appendLog(
                    L10n.t(
                        "System attached BR23UBOOT1.00 USB device: ${dev.deviceName}",
                        "系统传递 BR23UBOOT1.00 USB 设备: ${dev.deviceName}",
                    )
                )
                refreshUsbStatus()
            }
        }
    }

    private fun registerUsbReceiver() {
        val filter = IntentFilter().apply {
            addAction(ACTION_USB_PERMISSION)
            addAction(UsbManager.ACTION_USB_DEVICE_ATTACHED)
            addAction(UsbManager.ACTION_USB_DEVICE_DETACHED)
        }
        ContextCompat.registerReceiver(this, usbReceiver, filter, ContextCompat.RECEIVER_NOT_EXPORTED)
    }

    private fun selectTab(index: Int) {
        binding.tabLayout.getTabAt(index)?.select()
        binding.tabFirstFlash.visibility = if (index == 0) View.VISIBLE else View.GONE
        binding.tabMaintenance.visibility = if (index == 1) View.VISIBLE else View.GONE
    }

    private fun bindTabsAndButtons() {
        binding.tabLayout.addOnTabSelectedListener(object : TabLayout.OnTabSelectedListener {
            override fun onTabSelected(tab: TabLayout.Tab) {
                binding.tabFirstFlash.visibility = if (tab.position == 0) View.VISIBLE else View.GONE
                binding.tabMaintenance.visibility = if (tab.position == 1) View.VISIBLE else View.GONE
            }
            override fun onTabUnselected(tab: TabLayout.Tab) {}
            override fun onTabReselected(tab: TabLayout.Tab) {}
        })

        binding.pillBle.setOnClickListener {
            withBlePermissions { runBleScan(autoContinue = null) }
        }

        binding.pillUsb.setOnClickListener {
            val devs = UsbBotScsiTransport.findUbootDevices(usbManager)
            when {
                devs.isEmpty() -> appendLog(getString(R.string.toast_no_usb))
                devs.size > 1 -> appendLog(getString(R.string.toast_multi_usb))
                usbManager.hasPermission(devs[0]) -> appendLog(
                    L10n.t(
                        "USB 4C4A:2342 authorized & ready (${devs[0].deviceName})",
                        "USB 4C4A:2342 已授权就绪 (${devs[0].deviceName})",
                    )
                )
                else -> requestUsbPermission(devs[0])
            }
            refreshUsbStatus()
        }

        binding.pillLang.setOnClickListener {
            if (activeJob?.isActive == true) {
                toast(getString(R.string.toast_job_busy))
                return@setOnClickListener
            }
            switchLanguage(if (L10n.isChinese) "en" else "zh")
        }

        binding.pillMcp.setOnClickListener {
            showMcpDialog()
        }

        binding.btnPickFirmware.setOnClickListener {
            pickFirmwareLauncher.launch(arrayOf("*/*"))
        }

        binding.btnImportLoader.setOnClickListener {
            pickLoaderLauncher.launch(arrayOf("*/*"))
        }

        binding.btnBleOta.setOnClickListener {
            val fw = selectedFirmware
            if (fw == null) {
                toast(getString(R.string.toast_pick_fw_first))
                return@setOnClickListener
            }
            withBlePermissions {
                val target = selectedBleController
                if (target != null) {
                    runBleOta(target, fw)
                } else {
                    runBleScan { picked -> runBleOta(picked, fw) }
                }
            }
        }

        val ubootClick = View.OnClickListener {
            withBlePermissions {
                val target = selectedBleController
                if (target != null) {
                    runBleUboot(target)
                } else {
                    runBleScan { picked -> runBleUboot(picked) }
                }
            }
        }
        binding.btnBleUboot.setOnClickListener(ubootClick)
        binding.btnBleUbootMaint.setOnClickListener(ubootClick)

        binding.btnNormalize.setOnClickListener {
            if (!ensureSingleAuthorizedUsb()) return@setOnClickListener
            pendingSaveAction = PendingSaveAction.NORMALIZE
            val ts = SimpleDateFormat("yyyyMMdd_HHmm", Locale.US).format(Date())
            createBackupLauncher.launch("chitu_backup_1MiB_$ts.bin")
        }

        binding.btnPickBackup.setOnClickListener {
            pickBackupLauncher.launch(arrayOf("*/*"))
        }

        binding.btnFlashBankA.setOnClickListener {
            val fw = selectedFirmware
            val bk = loadedBackupBytes
            if (fw == null || !fw.isDualBankA) {
                toast(getString(R.string.toast_need_bank_a))
                return@setOnClickListener
            }
            if (bk == null) {
                toast(getString(R.string.toast_need_backup))
                return@setOnClickListener
            }
            if (!ensureSingleAuthorizedUsb()) return@setOnClickListener
            runFlashBankA(bk, fw)
        }

        binding.btnInspectFlash.setOnClickListener {
            if (!ensureSingleAuthorizedUsb()) return@setOnClickListener
            runInspectFlash()
        }

        binding.btnBackupOnly.setOnClickListener {
            if (!ensureSingleAuthorizedUsb()) return@setOnClickListener
            pendingSaveAction = PendingSaveAction.BACKUP_ONLY
            val ts = SimpleDateFormat("yyyyMMdd_HHmm", Locale.US).format(Date())
            createBackupLauncher.launch("chitu_backup_1MiB_$ts.bin")
        }

        binding.btnRollback.setOnClickListener {
            if (!ensureSingleAuthorizedUsb()) return@setOnClickListener
            MaterialAlertDialogBuilder(this)
                .setTitle(R.string.dialog_rollback_title)
                .setMessage(R.string.dialog_rollback_msg)
                .setNegativeButton(R.string.btn_cancel, null)
                .setPositiveButton(R.string.dialog_rollback_confirm) { _, _ -> runRollback() }
                .show()
        }

        binding.btnCancelJob.setOnClickListener {
            if (activeJobCancellable) {
                appendLog(L10n.t("Cancellation requested by user...", "用户请求取消当前任务..."))
                activeJob?.cancel()
            } else {
                toast(getString(R.string.toast_no_cancel_flash))
            }
        }

        binding.btnToggleLogHeight.setOnClickListener {
            logExpanded = !logExpanded
            binding.controlsScrollView.visibility = if (logExpanded) View.GONE else View.VISIBLE
            binding.btnToggleLogHeight.setText(if (logExpanded) R.string.btn_collapse else R.string.btn_expand)
            scrollLogToBottom()
        }

        binding.btnCopyLog.setOnClickListener {
            val text = synchronized(logLock) { logLines.joinToString("\n") }
            val cb = getSystemService(Context.CLIPBOARD_SERVICE) as ClipboardManager
            cb.setPrimaryClip(ClipData.newPlainText("ChituFlasherLog", text))
            toast(getString(R.string.toast_log_copied))
        }

        binding.btnClearLog.setOnClickListener {
            synchronized(logLock) { logLines.clear() }
            binding.tvLog.text = ""
        }
    }

    private fun showMcpDialog() {
        val url = mcpServer.endpointUrl()
        val tok = mcpServer.token
        val cliCmd = "python3 tools/chitu-flasher-android/chitu_android_mcp.py --url $url --token $tok call get_status"
        MaterialAlertDialogBuilder(this)
            .setTitle(if (mcpServer.running) R.string.dialog_mcp_title_running else R.string.dialog_mcp_title_stopped)
            .setMessage("Endpoint:\n$url\n\nBearer Token:\n$tok\n\nCLI:\n$cliCmd")
            .setNeutralButton(if (mcpServer.running) R.string.dialog_mcp_stop else R.string.dialog_mcp_start) { _, _ ->
                if (mcpServer.running) {
                    mcpServer.stop()
                    appendLog(L10n.t("MCP server stopped", "MCP 服务已手动停止"))
                } else {
                    mcpServer.start()
                }
                refreshMcpStatus()
            }
            .setNegativeButton(R.string.dialog_mcp_copy) { _, _ ->
                val cb = getSystemService(Context.CLIPBOARD_SERVICE) as ClipboardManager
                cb.setPrimaryClip(ClipData.newPlainText("ChituMcp", "--url $url --token $tok"))
                toast(getString(R.string.toast_mcp_copied))
            }
            .setPositiveButton(R.string.dialog_close, null)
            .show()
    }

    private fun requiredBlePermissions(): Array<String> =
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
            arrayOf(Manifest.permission.BLUETOOTH_SCAN, Manifest.permission.BLUETOOTH_CONNECT)
        } else {
            arrayOf(Manifest.permission.ACCESS_FINE_LOCATION)
        }

    private fun withBlePermissions(action: () -> Unit) {
        val missing = requiredBlePermissions().filter {
            ContextCompat.checkSelfPermission(this, it) != PackageManager.PERMISSION_GRANTED
        }
        if (missing.isEmpty()) {
            action()
        } else {
            pendingBleAction = action
            blePermissionLauncher.launch(missing.toTypedArray())
        }
    }

    private fun extractUsbDevice(intent: Intent): UsbDevice? =
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
            intent.getParcelableExtra(UsbManager.EXTRA_DEVICE, UsbDevice::class.java)
        } else {
            @Suppress("DEPRECATION")
            intent.getParcelableExtra(UsbManager.EXTRA_DEVICE)
        }

    private fun requestUsbPermission(device: UsbDevice) {
        val flags = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) PendingIntent.FLAG_MUTABLE else 0
        val pi = PendingIntent.getBroadcast(
            this,
            0,
            Intent(ACTION_USB_PERMISSION).setPackage(packageName),
            flags,
        )
        appendLog(
            L10n.t(
                "Requesting Android USB permission: ${device.deviceName} (4C4A:2342)...",
                "正在向系统申请 USB 权限: ${device.deviceName} (4C4A:2342)...",
            )
        )
        usbManager.requestPermission(device, pi)
    }

    private fun ensureSingleAuthorizedUsb(): Boolean {
        val devs = UsbBotScsiTransport.findUbootDevices(usbManager)
        if (devs.isEmpty()) {
            toast(getString(R.string.toast_no_usb))
            refreshUsbStatus()
            return false
        }
        if (devs.size > 1) {
            toast(getString(R.string.toast_multi_usb))
            refreshUsbStatus()
            return false
        }
        if (!usbManager.hasPermission(devs[0])) {
            requestUsbPermission(devs[0])
            toast(getString(R.string.toast_grant_usb))
            return false
        }
        return true
    }

    private fun refreshBleStatus() {
        val c = selectedBleController
        val color = getColor(if (c != null) R.color.status_ok else R.color.status_inactive)
        binding.ivBleIcon.imageTintList = ColorStateList.valueOf(color)
        binding.tvBleBadge.setTextColor(color)
        updateHeaderSubtitle()
    }

    private fun refreshUsbStatus() {
        val devs = UsbBotScsiTransport.findUbootDevices(usbManager)
        val color = when {
            devs.isEmpty() -> getColor(R.color.status_inactive)
            devs.size > 1 -> getColor(R.color.status_err)
            usbManager.hasPermission(devs[0]) -> getColor(R.color.status_ok)
            else -> getColor(R.color.status_warn)
        }
        binding.ivUsbIcon.imageTintList = ColorStateList.valueOf(color)
        binding.tvUsbBadge.setTextColor(color)
        updateHeaderSubtitle()
    }

    private fun refreshMcpStatus() {
        val color = getColor(if (mcpServer.running) R.color.status_ok else R.color.status_inactive)
        binding.ivMcpIcon.imageTintList = ColorStateList.valueOf(color)
        binding.tvMcpBadge.setTextColor(color)
    }

    private fun updateHeaderSubtitle() {
        val blePart = selectedBleController?.let { "BLE ${it.address.takeLast(8)}" }
            ?: getString(R.string.header_ble_none)
        val devs = UsbBotScsiTransport.findUbootDevices(usbManager)
        val usbPart = when {
            devs.isEmpty() -> getString(R.string.header_usb_none)
            devs.size > 1 -> getString(R.string.header_usb_multi)
            usbManager.hasPermission(devs[0]) -> getString(R.string.header_usb_ready)
            else -> getString(R.string.header_usb_pending)
        }
        binding.tvHeaderSub.text = "$blePart  |  $usbPart"
    }

    private fun refreshLoaderStatus() {
        if (loaderManager.isReadyOffline()) {
            binding.tvLoaderStatus.setText(R.string.loader_ready_offline)
            binding.tvLoaderStatus.setTextColor(getColor(R.color.status_ok))
        } else {
            binding.tvLoaderStatus.setText(R.string.loader_not_cached)
            binding.tvLoaderStatus.setTextColor(getColor(R.color.text_secondary))
        }
    }

    private fun applyVerifiedFirmware(verified: ChituImage.VerifiedImage) {
        selectedFirmware = verified
        val kindStr = when (verified.kind) {
            ChituImage.ImageKind.DUAL_BANK_A -> "Dual-Bank seq=${verified.bankSeq}"
            ChituImage.ImageKind.ENC_A80F -> L10n.t("ENC (BLE only)", "ENC (仅 BLE)")
            ChituImage.ImageKind.DEC_RAW -> L10n.t("DEC (BLE only)", "DEC (仅 BLE)")
        }
        val freeLabel = L10n.t("free %.1f KB", "余 %.1f KB").format(verified.freeBytesInBankA / 1024.0)
        binding.tvFirmwareInfo.text =
            "${verified.fileName}\n$kindStr | ${verified.encPayload.size} B | CRC=0x%04x | $freeLabel"
                .format(verified.encCrc16)
        binding.tvFirmwareInfo.setTextColor(getColor(R.color.status_ok))
    }

    private fun applyVerifiedBackup(raw: ByteArray, info: ChituImage.Backup1mInfo, name: String) {
        loadedBackupBytes = raw
        loadedBackupInfo = info
        loadedBackupName = name
        binding.tvBackupInfo.text = L10n.t(
            "Loaded: $name | key_mac=${info.keyMacFingerprint} | Bank B seq=${info.bankBSeq} (CRC=0x%04x)",
            "已载入: $name | key_mac=${info.keyMacFingerprint} | Bank B seq=${info.bankBSeq} (CRC=0x%04x)",
        ).format(info.bankBCrc)
        binding.tvBackupInfo.setTextColor(getColor(R.color.status_ok))
    }

    private fun loadFirmwareUri(uri: Uri) {
        val name = queryDisplayName(uri) ?: "firmware.bin"
        launchExclusiveJob(label = L10n.t("Verifying $name...", "校验固件 $name..."), cancellable = true) {
            val raw = withContext(Dispatchers.IO) {
                contentResolver.openInputStream(uri)?.use { it.readBytes() }
                    ?: throw IllegalStateException(L10n.t("Failed to read selected file", "无法读取所选文件"))
            }
            val verified = withContext(Dispatchers.Default) {
                ChituImage.parseAndVerifyImage(raw, name)
            }
            applyVerifiedFirmware(verified)
            appendLog(
                L10n.t(
                    "Firmware verified: ${verified.fileName} (seq=${verified.bankSeq}, ENC=${verified.encPayload.size} B, CRC=0x%04x, SHA256=${verified.sha256Hex.take(16)})",
                    "固件验真通过: ${verified.fileName} (seq=${verified.bankSeq}, ENC=${verified.encPayload.size} B, CRC=0x%04x, SHA256=${verified.sha256Hex.take(16)})",
                ).format(verified.encCrc16)
            )
        }
    }

    private fun loadBackupUri(uri: Uri) {
        val name = queryDisplayName(uri) ?: "backup_1m.bin"
        launchExclusiveJob(label = L10n.t("Verifying 1 MiB backup...", "校验 1 MiB 备份..."), cancellable = true) {
            val raw = withContext(Dispatchers.IO) {
                contentResolver.openInputStream(uri)?.use { it.readBytes() }
                    ?: throw IllegalStateException(L10n.t("Failed to read backup file", "无法读取备份文件"))
            }
            val info = withContext(Dispatchers.Default) {
                ChituImage.validateBackup1mBytes(raw)
            }
            applyVerifiedBackup(raw, info, name)
            appendLog(
                L10n.t(
                    "1 MiB backup verified: $name (key_mac=${info.keyMacFingerprint}, Bank B seq=${info.bankBSeq}, CRC=0x%04x)",
                    "1 MiB 备份验真通过: $name (key_mac=${info.keyMacFingerprint}, Bank B seq=${info.bankBSeq}, CRC=0x%04x)",
                ).format(info.bankBCrc)
            )
        }
    }

    private fun importLoaderUri(uri: Uri) {
        launchExclusiveJob(label = L10n.t("Verifying & importing BR23 Loader...", "验证并导入 BR23 Loader..."), cancellable = true) {
            val bytes = withContext(Dispatchers.IO) {
                contentResolver.openInputStream(uri)?.use { it.readBytes() }
                    ?: throw IllegalStateException(L10n.t("Failed to read loader file", "无法读取 Loader 文件"))
            }
            withContext(Dispatchers.IO) {
                loaderManager.importVerifiedLoader(bytes)
            }
            refreshLoaderStatus()
            appendLog(
                L10n.t(
                    "BR23 USB Loader imported & SHA-256 verified (${bytes.size} B)",
                    "BR23 USB Loader 导入并验真成功 (${bytes.size} B)",
                )
            )
        }
    }

    private fun runBleScan(autoContinue: ((ChituBleEngine.ScannedController) -> Unit)?) {
        launchExclusiveJob(label = L10n.t("Scanning BLE controllers (5s)...", "扫描 BLE 手柄 (5s)..."), cancellable = true) {
            setIndeterminateProgress(true)
            val list = bleEngine.scanControllers(durationMs = 5_000L) { msg -> postLog(msg) }
            lastScannedControllers = list
            setIndeterminateProgress(false)
            when {
                list.isEmpty() -> {
                    selectedBleController = null
                    refreshBleStatus()
                    appendLog(
                        L10n.t(
                            "No Mobapad-Pro2-HD found. Switch to PC/BT/NS and press Home to wake.",
                            "未扫描到 Mobapad-Pro2-HD，请拨到 PC/BT/NS 按 Home 唤醒后再试。",
                        )
                    )
                }
                list.size == 1 -> {
                    selectedBleController = list[0]
                    refreshBleStatus()
                    appendLog(
                        L10n.t(
                            "Selected controller: ${list[0].name} [${list[0].address}]",
                            "已选定唯一手柄: ${list[0].name} [${list[0].address}]",
                        )
                    )
                    autoContinue?.invoke(list[0])
                }
                else -> {
                    val labels = list.map { "${it.name} [${it.address}]\nRSSI=${it.rssi} | ${it.modeHint}" }
                        .toTypedArray()
                    MaterialAlertDialogBuilder(this@MainActivity)
                        .setTitle(R.string.dialog_pick_ble_title)
                        .setItems(labels) { _, which ->
                            selectedBleController = list[which]
                            refreshBleStatus()
                            appendLog(
                                L10n.t(
                                    "Selected controller: ${list[which].address}",
                                    "已手动选定手柄: ${list[which].address}",
                                )
                            )
                            autoContinue?.invoke(list[which])
                        }
                        .show()
                }
            }
        }
    }

    private fun runBleOta(
        target: ChituBleEngine.ScannedController,
        image: ChituImage.VerifiedImage,
        pacingMs: Long = 6L,
    ) {
        launchExclusiveJob(label = L10n.t("Wireless BLE install running...", "无线 BLE 刷入中..."), cancellable = true) {
            bleEngine.runBleOta(
                device = target.device,
                image = image,
                pacingMs = pacingMs,
                onProgress = { p ->
                    val pct = (p.sentBytes * 1000L / maxOf(1, p.totalBytes)).toInt()
                    val remS = if (p.bytesPerSecond > 10.0) {
                        ((p.totalBytes - p.sentBytes) / p.bytesPerSecond).toInt()
                    } else {
                        -1
                    }
                    val eta = if (remS >= 0) L10n.t(" | ETA ${remS}s", " | 剩余 ${remS}s") else ""
                    val txt = "BLE OTA: ${p.sentBytes}/${p.totalBytes} B (${pct / 10}%)$eta"
                    lastProgressText = txt
                    runOnUiThread {
                        binding.progressBar.isIndeterminate = false
                        binding.progressBar.progress = pct
                        binding.tvProgressLabel.text = txt
                    }
                },
                onLog = { msg -> postLog(msg) },
            )
            appendLog(
                L10n.t(
                    "Wireless install complete! Wait 2 s for reboot, connect USB-C, and run Step 2 to lock stock recovery & back up.",
                    "无线首次写入完成！等待 2 秒重启后插上 USB-C 线，执行步骤 2 锁定原厂恢复区并备份 1 MiB。",
                )
            )
            toast(getString(R.string.toast_ble_ota_done))
        }
    }

    private fun runBleUboot(target: ChituBleEngine.ScannedController) {
        launchExclusiveJob(label = L10n.t("Triggering UBOOT via BLE...", "通过 BLE 触发 UBOOT..."), cancellable = true) {
            setIndeterminateProgress(true)
            bleEngine.triggerBleUboot(
                device = target.device,
                isUsbUbootPresent = { UsbBotScsiTransport.findUbootDevices(usbManager).isNotEmpty() },
                onLog = { msg -> postLog(msg) },
            )
            refreshUsbStatus()
            toast(getString(R.string.toast_ble_uboot_done))
        }
    }

    private fun runInspectFlash() {
        launchExclusiveJob(label = L10n.t("Inspecting live Flash...", "正在读取 Flash 诊断..."), cancellable = false) {
            val loaderBytes = loaderManager.getOrFetchVerifiedLoader { postLog(it) }
            runOnUiThread { refreshLoaderStatus() }
            val report = withContext(Dispatchers.IO) {
                UsbBotScsiTransport.openSingleBr23Device(usbManager).use { transport ->
                    JlUbootClient(transport).use { client ->
                        FlashSafeEngine.inspectLiveFlash(
                            client = client,
                            loaderBytes = loaderBytes,
                            onProgress = { postProgress(it) },
                            onLog = { postLog(it) },
                        )
                    }
                }
            }
            val emptyLbl = L10n.t("Empty / Invalid", "空 / 无效")
            val summary = buildString {
                appendLine(
                    L10n.t(
                        "Chip: ${report.session.inquiry.vendor} (${report.session.onlineDevice.typeName})",
                        "芯片: ${report.session.inquiry.vendor} (${report.session.onlineDevice.typeName})",
                    )
                )
                appendLine(
                    "Flash ID: 0x%06x | ChipKey: %s".format(
                        report.session.onlineDevice.id,
                        report.session.chipKey?.let { "0x%04x".format(it) } ?: "N/A",
                    )
                )
                appendLine(
                    "key_mac: " + if (report.keyMacBlank) {
                        L10n.t("BLANK!", "空!")
                    } else {
                        L10n.t("Valid (${report.keyMacFingerprint})", "有效 (${report.keyMacFingerprint})")
                    }
                )
                val cfwTag = "CFW"
                val stockTag = L10n.t("Stock", "原厂")
                appendLine(
                    "Bank A: " + (report.bankA?.let {
                        "[${if (it.isCfw) cfwTag else stockTag}] seq=${it.seq}, ${it.size} B, CRC=0x%04x".format(it.crc)
                    } ?: emptyLbl)
                )
                appendLine(
                    "Bank B: " + (report.bankB?.let {
                        "[${if (it.isCfw) cfwTag else stockTag}] seq=${it.seq}, ${it.size} B, CRC=0x%04x".format(it.crc)
                    } ?: emptyLbl)
                )
            }
            MaterialAlertDialogBuilder(this@MainActivity)
                .setTitle(R.string.dialog_inspect_title)
                .setMessage(summary.trim())
                .setPositiveButton(R.string.dialog_ok, null)
                .show()
        }
    }

    private fun runBackup(outputUri: Uri) {
        launchExclusiveJob(label = L10n.t("Exporting 1 MiB backup...", "导出 1 MiB 完整备份..."), cancellable = false) {
            val loaderBytes = loaderManager.getOrFetchVerifiedLoader { postLog(it) }
            runOnUiThread { refreshLoaderStatus() }
            var savedBytes: ByteArray? = null
            val info = withContext(Dispatchers.IO) {
                UsbBotScsiTransport.openSingleBr23Device(usbManager).use { transport ->
                    JlUbootClient(transport).use { client ->
                        FlashSafeEngine.backup(
                            client = client,
                            loaderBytes = loaderBytes,
                            saveBackup = { bytes ->
                                writeUriBytesStrict(outputUri, bytes)
                                savedBytes = bytes
                            },
                            onProgress = { postProgress(it) },
                            onLog = { postLog(it) },
                        )
                    }
                }
            }
            if (savedBytes != null) {
                val name = queryDisplayName(outputUri) ?: "backup_1MiB.bin"
                applyVerifiedBackup(savedBytes!!, info, name)
            }
            toast(getString(R.string.toast_backup_done))
        }
    }

    private fun runNormalize(outputUri: Uri) {
        // Optional: if user picked a _bankA.bin, use it; otherwise reuse Step-1 CFW already on controller!
        val fw = selectedFirmware?.takeIf { it.isDualBankA }
        launchExclusiveJob(
            label = L10n.t("Locking stock recovery & saving backup...", "锁定原厂恢复区并保存 1 MiB 备份..."),
            cancellable = false,
        ) {
            val loaderBytes = loaderManager.getOrFetchVerifiedLoader { postLog(it) }
            runOnUiThread { refreshLoaderStatus() }
            var savedBytes: ByteArray? = null
            val res = withContext(Dispatchers.IO) {
                UsbBotScsiTransport.openSingleBr23Device(usbManager).use { transport ->
                    JlUbootClient(transport).use { client ->
                        FlashSafeEngine.normalize(
                            client = client,
                            loaderBytes = loaderBytes,
                            targetImage = fw,
                            saveBackup = { bytes ->
                                writeUriBytesStrict(outputUri, bytes)
                                savedBytes = bytes
                            },
                            onProgress = { postProgress(it) },
                            onLog = { postLog(it) },
                        )
                    }
                }
            }
            if (savedBytes != null) {
                val name = queryDisplayName(outputUri) ?: "backup_1MiB.bin"
                applyVerifiedBackup(savedBytes!!, res.backupInfo, name)
            }
            refreshUsbStatus()
            toast(getString(R.string.toast_lock_backup_done))
        }
    }

    private fun runFlashBankA(backup1m: ByteArray, fw: ChituImage.VerifiedImage) {
        launchExclusiveJob(label = L10n.t("Flashing Bank A...", "安全快刷 Bank A..."), cancellable = false) {
            val loaderBytes = loaderManager.getOrFetchVerifiedLoader { postLog(it) }
            runOnUiThread { refreshLoaderStatus() }
            withContext(Dispatchers.IO) {
                UsbBotScsiTransport.openSingleBr23Device(usbManager).use { transport ->
                    JlUbootClient(transport).use { client ->
                        FlashSafeEngine.flashBankA(
                            client = client,
                            loaderBytes = loaderBytes,
                            backup1mBytes = backup1m,
                            targetImage = fw,
                            onProgress = { postProgress(it) },
                            onLog = { postLog(it) },
                        )
                    }
                }
            }
            refreshUsbStatus()
            toast(getString(R.string.toast_flash_done))
        }
    }

    private fun runRollback() {
        launchExclusiveJob(label = L10n.t("Rolling back to stock firmware...", "安全回滚至原厂固件..."), cancellable = false) {
            val loaderBytes = loaderManager.getOrFetchVerifiedLoader { postLog(it) }
            runOnUiThread { refreshLoaderStatus() }
            withContext(Dispatchers.IO) {
                UsbBotScsiTransport.openSingleBr23Device(usbManager).use { transport ->
                    JlUbootClient(transport).use { client ->
                        FlashSafeEngine.rollbackToBankB(
                            client = client,
                            loaderBytes = loaderBytes,
                            onProgress = { postProgress(it) },
                            onLog = { postLog(it) },
                        )
                    }
                }
            }
            refreshUsbStatus()
            toast(getString(R.string.toast_rollback_done))
        }
    }

    private fun writeUriBytesStrict(uri: Uri, data: ByteArray) {
        val os = contentResolver.openOutputStream(uri, "wt")
            ?: throw IllegalStateException(
                L10n.t(
                    "Unable to open backup output URI; aborted safely before touching Bank A",
                    "无法打开备份输出文件，已中止操作且未触碰 Bank A",
                )
            )
        os.use {
            it.write(data)
            it.flush()
        }
        val checkLen = contentResolver.openInputStream(uri)?.use { ins ->
            var sum = 0L
            val buf = ByteArray(16_384)
            while (true) {
                val n = ins.read(buf)
                if (n <= 0) break
                sum += n
            }
            sum
        } ?: -1L
        if (checkLen != data.size.toLong()) {
            throw IllegalStateException(
                L10n.t(
                    "Saved backup size mismatch ($checkLen != ${data.size}); aborted before touching Bank A",
                    "备份文件落盘长度校验失败 ($checkLen != ${data.size})，已中止且未触碰 Bank A",
                )
            )
        }
    }

    private fun saveInternalBackupStrict(filename: String, data: ByteArray): File {
        val dir = File(filesDir, "backups").apply { mkdirs() }
        val safeName = filename.replace(Regex("[^A-Za-z0-9._-]"), "_")
        val dst = File(dir, safeName)
        val tmp = File(dir, ".$safeName.tmp")
        tmp.writeBytes(data)
        if (tmp.length() != data.size.toLong()) {
            tmp.delete()
            throw IllegalStateException(L10n.t("Internal backup write truncated", "内部备份落盘长度异常"))
        }
        if (!tmp.renameTo(dst)) {
            dst.writeBytes(data)
            tmp.delete()
        }
        return dst
    }

    private fun launchExclusiveJob(
        label: String,
        cancellable: Boolean,
        block: suspend () -> Unit,
    ) {
        if (activeJob?.isActive == true) {
            toast(getString(R.string.toast_job_busy))
            return
        }
        activeJobCancellable = cancellable
        lastProgressText = label
        setBusyUi(true, label, cancellable)
        acquireWakeLock()
        activeJob = lifecycleScope.launch {
            try {
                block()
                lastProgressText = getString(R.string.status_done)
                binding.progressBar.isIndeterminate = false
                binding.progressBar.progress = 1000
                binding.tvProgressLabel.text = lastProgressText
            } catch (_: CancellationException) {
                appendLog(L10n.t("Operation cancelled", "任务已取消"))
                lastProgressText = getString(R.string.status_cancelled)
                binding.tvProgressLabel.text = lastProgressText
                binding.progressBar.isIndeterminate = false
                binding.progressBar.progress = 0
            } catch (t: Throwable) {
                val msg = t.message ?: t.javaClass.simpleName
                appendLog("[ERROR] $msg")
                lastProgressText = getString(R.string.status_failed_fmt, msg)
                binding.tvProgressLabel.text = lastProgressText
                binding.progressBar.isIndeterminate = false
                binding.progressBar.progress = 0
                MaterialAlertDialogBuilder(this@MainActivity)
                    .setTitle(R.string.dialog_error_title)
                    .setMessage(msg)
                    .setPositiveButton(R.string.dialog_ok, null)
                    .show()
            } finally {
                activeJob = null
                activeJobCancellable = false
                setBusyUi(false, null, false)
                releaseWakeLock()
                refreshUsbStatus()
                refreshBleStatus()
            }
        }
    }

    private fun setBusyUi(busy: Boolean, label: String?, cancellable: Boolean) {
        if (label != null) binding.tvProgressLabel.text = label
        binding.btnCancelJob.isEnabled = busy && cancellable
        val enabled = !busy
        binding.pillBle.isEnabled = enabled
        binding.pillUsb.isEnabled = enabled
        binding.pillLang.isEnabled = enabled
        binding.btnPickFirmware.isEnabled = enabled
        binding.btnImportLoader.isEnabled = enabled
        binding.btnBleOta.isEnabled = enabled
        binding.btnBleUboot.isEnabled = enabled
        binding.btnBleUbootMaint.isEnabled = enabled
        binding.btnNormalize.isEnabled = enabled
        binding.btnPickBackup.isEnabled = enabled
        binding.btnFlashBankA.isEnabled = enabled
        binding.btnInspectFlash.isEnabled = enabled
        binding.btnBackupOnly.isEnabled = enabled
        binding.btnRollback.isEnabled = enabled
        if (busy) {
            window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        } else {
            window.clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        }
    }

    private fun setIndeterminateProgress(indeterminate: Boolean) {
        runOnUiThread {
            binding.progressBar.isIndeterminate = indeterminate
            if (!indeterminate) binding.progressBar.progress = 0
        }
    }

    private fun postProgress(u: FlashSafeEngine.ProgressUpdate) {
        val pct = if (u.total > 0) (u.done * 1000L / u.total).toInt().coerceIn(0, 1000) else 0
        val txt = "${u.stage}: ${u.done}/${u.total} B (${pct / 10}%)"
        lastProgressText = txt
        runOnUiThread {
            binding.progressBar.isIndeterminate = false
            binding.progressBar.progress = pct
            binding.tvProgressLabel.text = txt
        }
    }

    @SuppressLint("WakelockTimeout")
    private fun acquireWakeLock() {
        releaseWakeLock()
        try {
            val pm = getSystemService(Context.POWER_SERVICE) as PowerManager
            wakeLock = pm.newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "ChituFlasher::FlashLock").apply {
                acquire(15 * 60 * 1000L)
            }
        } catch (_: Exception) {
        }
    }

    private fun releaseWakeLock() {
        try {
            if (wakeLock?.isHeld == true) wakeLock?.release()
        } catch (_: Exception) {
        }
        wakeLock = null
    }

    private fun queryDisplayName(uri: Uri): String? {
        contentResolver.query(uri, arrayOf(OpenableColumns.DISPLAY_NAME), null, null, null)?.use { c ->
            if (c.moveToFirst()) {
                val idx = c.getColumnIndex(OpenableColumns.DISPLAY_NAME)
                if (idx >= 0) return c.getString(idx)
            }
        }
        return uri.lastPathSegment
    }

    private fun postLog(line: String) {
        runOnUiThread { appendLog(line) }
    }

    private fun appendLog(line: String) {
        val entry = "[${timeFmt.format(Date())}] $line"
        val rendered = synchronized(logLock) {
            if (logLines.size >= 350) logLines.removeFirst()
            logLines.addLast(entry)
            logLines.joinToString("\n")
        }
        binding.tvLog.text = rendered
        scrollLogToBottom()
    }

    private fun scrollLogToBottom() {
        binding.logScrollView.post {
            binding.logScrollView.fullScroll(View.FOCUS_DOWN)
        }
    }

    private fun toast(msg: String) {
        Toast.makeText(this, msg, Toast.LENGTH_SHORT).show()
    }

    // -------------------------------------------------------------------------
    // Embedded LAN MCP Tool Handler
    // -------------------------------------------------------------------------

    private fun mcpTextResult(text: String, isError: Boolean = false): JSONObject =
        JSONObject().apply {
            put("content", JSONArray().put(JSONObject().put("type", "text").put("text", text)))
            put("isError", isError)
        }

    private fun buildStatusJson(): JSONObject {
        val usbDevs = JSONArray()
        for (d in UsbBotScsiTransport.findUbootDevices(usbManager)) {
            usbDevs.put(
                JSONObject().apply {
                    put("device_name", d.deviceName)
                    put("vid", "0x%04x".format(d.vendorId))
                    put("pid", "0x%04x".format(d.productId))
                    put("product_name", d.productName ?: "")
                    put("has_permission", usbManager.hasPermission(d))
                    put("interface_count", d.interfaceCount)
                }
            )
        }
        val bleObj = selectedBleController?.let {
            JSONObject().apply {
                put("name", it.name)
                put("address", it.address)
                put("rssi", it.rssi)
                put("mode_hint", it.modeHint)
            }
        }
        val fwObj = selectedFirmware?.let {
            JSONObject().apply {
                put("file_name", it.fileName)
                put("kind", it.kind.name)
                put("bank_seq", it.bankSeq ?: JSONObject.NULL)
                put("enc_size", it.encPayload.size)
                put("enc_crc16", "0x%04x".format(it.encCrc16))
                put("sha256", it.sha256Hex)
            }
        }
        val bkObj = loadedBackupInfo?.let {
            JSONObject().apply {
                put("file_name", loadedBackupName ?: "")
                put("key_mac_fingerprint", it.keyMacFingerprint)
                put("bank_b_seq", it.bankBSeq)
                put("bank_b_size", it.bankBSize)
                put("bank_b_crc", "0x%04x".format(it.bankBCrc))
            }
        }
        return JSONObject().apply {
            put("app", "chitu-flasher-android")
            put("version", "1.0.2")
            put("locale", if (L10n.isChinese) "zh" else "en")
            put("busy", activeJob?.isActive == true)
            put("progress", lastProgressText)
            put("loader_ready_offline", loaderManager.isReadyOffline())
            put("usb_uboot_devices", usbDevs)
            put("ble_selected", bleObj ?: JSONObject.NULL)
            put("firmware_selected", fwObj ?: JSONObject.NULL)
            put("backup_loaded", bkObj ?: JSONObject.NULL)
        }
    }

    private fun toolSchema(
        name: String,
        desc: String,
        props: JSONObject = JSONObject(),
        required: List<String> = emptyList(),
    ): JSONObject =
        JSONObject().apply {
            put("name", name)
            put("description", desc)
            put(
                "inputSchema",
                JSONObject().apply {
                    put("type", "object")
                    put("properties", props)
                    if (required.isNotEmpty()) {
                        put("required", JSONArray(required))
                    }
                },
            )
        }

    private fun buildMcpHandler(): ChituMcpServer.McpToolHandler = object : ChituMcpServer.McpToolHandler {
        override fun getHealth(): JSONObject = buildStatusJson().put("status", "ok")

        override fun listTools(): JSONArray = JSONArray().apply {
            put(toolSchema("get_status", "Get current USB UBOOT, BLE, firmware, backup, loader, locale, and job progress status."))
            put(
                toolSchema(
                    "get_logs",
                    "Read recent console log lines from Chitu Flasher.",
                    JSONObject().put("limit", JSONObject().put("type", "integer")),
                )
            )
            put(
                toolSchema(
                    "switch_tab",
                    "Switch active UI tab ('first_flash' or 'maintenance').",
                    JSONObject().put("tab", JSONObject().put("type", "string")),
                    listOf("tab"),
                )
            )
            put(
                toolSchema(
                    "set_language",
                    "Switch app UI language ('zh' or 'en').",
                    JSONObject().put("lang", JSONObject().put("type", "string")),
                    listOf("lang"),
                )
            )
            put(
                toolSchema(
                    "scan_ble",
                    "Scan for Mobapad-Pro2-HD BLE controllers and auto-select if unique.",
                    JSONObject().put("duration_ms", JSONObject().put("type", "integer")),
                )
            )
            put(
                toolSchema(
                    "select_ble",
                    "Select a scanned BLE controller by MAC address.",
                    JSONObject().put("address", JSONObject().put("type", "string")),
                    listOf("address"),
                )
            )
            put(toolSchema("request_usb_permission", "Prompt Android USB permission dialog for connected 4C4A:2342."))
            put(toolSchema("trigger_ble_uboot", "Send 0x53/10 hands-free UBOOT command over BLE."))
            put(
                toolSchema(
                    "upload_firmware",
                    "Upload and verify a firmware image (_bankA.bin/.enc.bin/.dec.bin) encoded in base64.",
                    JSONObject()
                        .put("filename", JSONObject().put("type", "string"))
                        .put("data_base64", JSONObject().put("type", "string")),
                    listOf("filename", "data_base64"),
                )
            )
            put(
                toolSchema(
                    "upload_backup",
                    "Upload and verify a 1 MiB Flash backup encoded in base64.",
                    JSONObject()
                        .put("filename", JSONObject().put("type", "string"))
                        .put("data_base64", JSONObject().put("type", "string")),
                    listOf("filename", "data_base64"),
                )
            )
            put(
                toolSchema(
                    "run_ble_ota",
                    "Start wireless BLE OTA asynchronously using selected controller and verified firmware.",
                    JSONObject().put("pacing_ms", JSONObject().put("type", "integer")),
                )
            )
            put(
                toolSchema(
                    "usb_probe_br23",
                    "Low-level USB BOT probe on connected 4C4A:2342: logs endpoints, INQUIRY, optional Loader V2 init, online device, chip key.",
                    JSONObject().put("init_loader", JSONObject().put("type", "boolean")),
                )
            )
            put(toolSchema("inspect_flash", "Read-only live Flash diagnostic (key_mac, Bank A, Bank B, chip key, Flash ID)."))
            put(
                toolSchema(
                    "run_backup",
                    "Dump full 1 MiB Flash, verify key_mac & Bank B CRC-16, and save to app backups directory.",
                    JSONObject().put("filename", JSONObject().put("type", "string")),
                )
            )
            put(
                toolSchema(
                    "run_normalize",
                    "Lock untouched stock firmware into Bank B recovery slot, save verified 1 MiB backup, flash CFW to Bank A, verify readback, and reset.",
                    JSONObject().put("filename", JSONObject().put("type", "string")),
                )
            )
            put(toolSchema("run_flash_bank_a", "Run hardware-safe Bank A flash using loaded 1 MiB backup and verified _bankA.bin."))
            put(
                toolSchema(
                    "run_rollback",
                    "Verify live Bank B CRC-16, erase ONLY 4 KB Bank A header, and reset to stock firmware.",
                    JSONObject().put("confirm", JSONObject().put("type", "boolean")),
                    listOf("confirm"),
                )
            )
            put(
                toolSchema(
                    "export_backup",
                    "Export a saved 1 MiB backup from app storage as base64 (or list saved backups if filename omitted).",
                    JSONObject().put("filename", JSONObject().put("type", "string")),
                )
            )
        }

        override suspend fun callTool(name: String, arguments: JSONObject): JSONObject {
            return try {
                when (name) {
                    "get_status" -> mcpTextResult(buildStatusJson().toString(2))
                    "get_logs" -> {
                        val limit = arguments.optInt("limit", 80).coerceIn(1, 350)
                        val lines = synchronized(logLock) { logLines.takeLast(limit) }
                        mcpTextResult(lines.joinToString("\n"))
                    }
                    "switch_tab" -> {
                        val tab = arguments.optString("tab", "first_flash")
                        val idx = if (tab == "maintenance") 1 else 0
                        withContext(Dispatchers.Main) { selectTab(idx) }
                        mcpTextResult("Switched to tab=$tab")
                    }
                    "set_language" -> {
                        val lang = arguments.optString("lang", "en")
                        withContext(Dispatchers.Main) { switchLanguage(lang) }
                        mcpTextResult("Switched locale to $lang (Activity recreating; MCP port will restart with a new token)")
                    }
                    "request_usb_permission" -> {
                        val devs = UsbBotScsiTransport.findUbootDevices(usbManager)
                        if (devs.isEmpty()) return mcpTextResult("No 4C4A:2342 device connected", isError = true)
                        val d = devs[0]
                        if (usbManager.hasPermission(d)) {
                            mcpTextResult("Already authorized: ${d.deviceName}")
                        } else {
                            withContext(Dispatchers.Main) { requestUsbPermission(d) }
                            mcpTextResult("Requested Android USB permission dialog for ${d.deviceName}")
                        }
                    }
                    "scan_ble" -> {
                        val dur = arguments.optLong("duration_ms", 4_000L).coerceIn(1_000L, 15_000L)
                        val list = bleEngine.scanControllers(durationMs = dur) { postLog("[MCP] $it") }
                        lastScannedControllers = list
                        if (list.size == 1) {
                            selectedBleController = list[0]
                            withContext(Dispatchers.Main) { refreshBleStatus() }
                        }
                        val arr = JSONArray()
                        for (c in list) {
                            arr.put(
                                JSONObject()
                                    .put("name", c.name)
                                    .put("address", c.address)
                                    .put("rssi", c.rssi)
                                    .put("mode_hint", c.modeHint)
                            )
                        }
                        mcpTextResult(JSONObject().put("controllers", arr).toString(2))
                    }
                    "select_ble" -> {
                        val addr = arguments.optString("address", "")
                        val match = lastScannedControllers.firstOrNull { it.address.equals(addr, ignoreCase = true) }
                            ?: return mcpTextResult("Controller $addr not in last scan; call scan_ble first", isError = true)
                        selectedBleController = match
                        withContext(Dispatchers.Main) { refreshBleStatus() }
                        mcpTextResult("Selected ${match.name} [${match.address}]")
                    }
                    "upload_firmware" -> {
                        val fn = arguments.optString("filename", "firmware_bankA.bin")
                        val b64 = arguments.optString("data_base64", "")
                        val raw = Base64.decode(b64, Base64.DEFAULT)
                        val verified = ChituImage.parseAndVerifyImage(raw, fn)
                        withContext(Dispatchers.Main) {
                            applyVerifiedFirmware(verified)
                            appendLog(
                                L10n.t(
                                    "[MCP] Uploaded & verified firmware: ${verified.fileName} (seq=${verified.bankSeq}, CRC=0x%04x)",
                                    "[MCP] 已上传并验真固件: ${verified.fileName} (seq=${verified.bankSeq}, CRC=0x%04x)",
                                ).format(verified.encCrc16)
                            )
                        }
                        mcpTextResult(buildStatusJson().getJSONObject("firmware_selected").toString(2))
                    }
                    "upload_backup" -> {
                        val fn = arguments.optString("filename", "backup_1m.bin")
                        val b64 = arguments.optString("data_base64", "")
                        val raw = Base64.decode(b64, Base64.DEFAULT)
                        val info = ChituImage.validateBackup1mBytes(raw)
                        saveInternalBackupStrict(fn, raw)
                        withContext(Dispatchers.Main) {
                            applyVerifiedBackup(raw, info, fn)
                            appendLog(
                                L10n.t(
                                    "[MCP] Uploaded & verified 1 MiB backup: $fn (key_mac=${info.keyMacFingerprint})",
                                    "[MCP] 已上传并验真 1 MiB 备份: $fn (key_mac=${info.keyMacFingerprint})",
                                )
                            )
                        }
                        mcpTextResult(buildStatusJson().getJSONObject("backup_loaded").toString(2))
                    }
                    "trigger_ble_uboot" -> {
                        val target = selectedBleController
                            ?: return mcpTextResult("No BLE controller selected; call scan_ble first", isError = true)
                        bleEngine.triggerBleUboot(
                            device = target.device,
                            isUsbUbootPresent = { UsbBotScsiTransport.findUbootDevices(usbManager).isNotEmpty() },
                            onLog = { postLog("[MCP] $it") },
                        )
                        withContext(Dispatchers.Main) { refreshUsbStatus() }
                        mcpTextResult(buildStatusJson().toString(2))
                    }
                    "run_ble_ota" -> {
                        val target = selectedBleController
                            ?: return mcpTextResult("No BLE controller selected; call scan_ble first", isError = true)
                        val fw = selectedFirmware
                            ?: return mcpTextResult("No verified firmware selected; call upload_firmware first", isError = true)
                        if (activeJob?.isActive == true) {
                            return mcpTextResult("Another job is already running", isError = true)
                        }
                        val pacing = arguments.optLong("pacing_ms", 6L).coerceIn(1L, 30L)
                        withContext(Dispatchers.Main) { runBleOta(target, fw, pacing) }
                        mcpTextResult("BLE OTA started asynchronously (${fw.fileName}, ${fw.encPayload.size} B). Poll get_status / get_logs.")
                    }
                    "usb_probe_br23" -> {
                        val initLoader = arguments.optBoolean("init_loader", true)
                        val loaderBytes = if (initLoader) {
                            loaderManager.getOrFetchVerifiedLoader { postLog("[MCP] $it") }
                        } else {
                            ByteArray(0)
                        }
                        val out = withContext(Dispatchers.IO) {
                            UsbBotScsiTransport.openSingleBr23Device(usbManager).use { transport ->
                                val sb = JSONObject()
                                sb.put("endpoints", transport.endpointSummary())
                                JlUbootClient(transport).use { client ->
                                    if (!initLoader) {
                                        val inq = client.inquiry()
                                        sb.put("vendor", inq.vendor)
                                        sb.put("product", inq.product)
                                        sb.put("revision", inq.revision)
                                    } else {
                                        val sess = client.initializeBr23(loaderBytes) { postLog("[MCP] $it") }
                                        sb.put("vendor", sess.inquiry.vendor)
                                        sb.put("product", sess.inquiry.product)
                                        sb.put("loader_uploaded", sess.loaderUploaded)
                                        sb.put("online_type", sess.onlineDevice.typeName)
                                        sb.put("flash_id", "0x%06x".format(sess.onlineDevice.id))
                                        sb.put("chip_key", sess.chipKey?.let { "0x%04x".format(it) } ?: "N/A")
                                        sb.put("flash_io_max", sess.flashIoMax)
                                    }
                                }
                                sb
                            }
                        }
                        withContext(Dispatchers.Main) { refreshLoaderStatus() }
                        mcpTextResult(out.toString(2))
                    }
                    "inspect_flash" -> {
                        val loaderBytes = loaderManager.getOrFetchVerifiedLoader { postLog("[MCP] $it") }
                        val report = withContext(Dispatchers.IO) {
                            UsbBotScsiTransport.openSingleBr23Device(usbManager).use { transport ->
                                JlUbootClient(transport).use { client ->
                                    FlashSafeEngine.inspectLiveFlash(
                                        client = client,
                                        loaderBytes = loaderBytes,
                                        onProgress = { postProgress(it) },
                                        onLog = { postLog("[MCP] $it") },
                                    )
                                }
                            }
                        }
                        val json = JSONObject().apply {
                            put("vendor", report.session.inquiry.vendor)
                            put("flash_type", report.session.onlineDevice.typeName)
                            put("flash_id", "0x%06x".format(report.session.onlineDevice.id))
                            put("chip_key", report.session.chipKey?.let { "0x%04x".format(it) } ?: "N/A")
                            put("key_mac_blank", report.keyMacBlank)
                            put("key_mac_fingerprint", report.keyMacFingerprint)
                            put(
                                "bank_a",
                                report.bankA?.let {
                                    JSONObject()
                                        .put("seq", it.seq)
                                        .put("size", it.size)
                                        .put("crc16", "0x%04x".format(it.crc))
                                        .put("cfg_tool_ok", it.cfgToolOk)
                                        .put("is_cfw", it.isCfw)
                                } ?: JSONObject.NULL,
                            )
                            put(
                                "bank_b",
                                report.bankB?.let {
                                    JSONObject()
                                        .put("seq", it.seq)
                                        .put("size", it.size)
                                        .put("crc16", "0x%04x".format(it.crc))
                                        .put("cfg_tool_ok", it.cfgToolOk)
                                        .put("is_cfw", it.isCfw)
                                } ?: JSONObject.NULL,
                            )
                        }
                        mcpTextResult(json.toString(2))
                    }
                    "run_backup" -> {
                        val ts = SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date())
                        val fn = arguments.optString("filename", "chitu_backup_1MiB_$ts.bin")
                        val loaderBytes = loaderManager.getOrFetchVerifiedLoader { postLog("[MCP] $it") }
                        var savedFile: File? = null
                        var savedRaw: ByteArray? = null
                        val info = withContext(Dispatchers.IO) {
                            UsbBotScsiTransport.openSingleBr23Device(usbManager).use { transport ->
                                JlUbootClient(transport).use { client ->
                                    FlashSafeEngine.backup(
                                        client = client,
                                        loaderBytes = loaderBytes,
                                        saveBackup = { bytes ->
                                            savedFile = saveInternalBackupStrict(fn, bytes)
                                            savedRaw = bytes
                                        },
                                        onProgress = { postProgress(it) },
                                        onLog = { postLog("[MCP] $it") },
                                    )
                                }
                            }
                        }
                        if (savedRaw != null) {
                            withContext(Dispatchers.Main) { applyVerifiedBackup(savedRaw!!, info, fn) }
                        }
                        val json = JSONObject().apply {
                            put("saved_file", savedFile?.name ?: fn)
                            put("key_mac_fingerprint", info.keyMacFingerprint)
                            put("bank_b_seq", info.bankBSeq)
                            put("bank_b_size", info.bankBSize)
                            put("bank_b_crc", "0x%04x".format(info.bankBCrc))
                        }
                        mcpTextResult(json.toString(2))
                    }
                    "run_normalize" -> {
                        val fw = selectedFirmware?.takeIf { it.isDualBankA }
                        val ts = SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date())
                        val fn = arguments.optString("filename", "chitu_backup_1MiB_$ts.bin")
                        val loaderBytes = loaderManager.getOrFetchVerifiedLoader { postLog("[MCP] $it") }
                        var savedFile: File? = null
                        var savedRaw: ByteArray? = null
                        val res = withContext(Dispatchers.IO) {
                            UsbBotScsiTransport.openSingleBr23Device(usbManager).use { transport ->
                                JlUbootClient(transport).use { client ->
                                    FlashSafeEngine.normalize(
                                        client = client,
                                        loaderBytes = loaderBytes,
                                        targetImage = fw,
                                        saveBackup = { bytes ->
                                            savedFile = saveInternalBackupStrict(fn, bytes)
                                            savedRaw = bytes
                                        },
                                        onProgress = { postProgress(it) },
                                        onLog = { postLog("[MCP] $it") },
                                    )
                                }
                            }
                        }
                        if (savedRaw != null) {
                            withContext(Dispatchers.Main) {
                                applyVerifiedBackup(savedRaw!!, res.backupInfo, fn)
                                refreshUsbStatus()
                            }
                        }
                        val json = JSONObject().apply {
                            put("bank_b_promoted", res.bankBPromoted)
                            put("bank_a_written", res.bankAWritten)
                            put("used_onboard_cfw", res.usedOnboardCfw)
                            put("saved_backup", savedFile?.name ?: fn)
                            put("key_mac_fingerprint", res.backupInfo.keyMacFingerprint)
                            put("bank_b_seq", res.backupInfo.bankBSeq)
                            put("bank_b_crc", "0x%04x".format(res.backupInfo.bankBCrc))
                            put("bank_a_seq", res.bankASeq)
                            put("bank_a_crc", "0x%04x".format(res.bankACrc))
                        }
                        mcpTextResult(json.toString(2))
                    }
                    "run_flash_bank_a" -> {
                        val fw = selectedFirmware
                            ?: return mcpTextResult("No verified firmware selected", isError = true)
                        val bk = loadedBackupBytes
                            ?: return mcpTextResult("No verified 1 MiB backup loaded", isError = true)
                        val loaderBytes = loaderManager.getOrFetchVerifiedLoader { postLog("[MCP] $it") }
                        val res = withContext(Dispatchers.IO) {
                            UsbBotScsiTransport.openSingleBr23Device(usbManager).use { transport ->
                                JlUbootClient(transport).use { client ->
                                    FlashSafeEngine.flashBankA(
                                        client = client,
                                        loaderBytes = loaderBytes,
                                        backup1mBytes = bk,
                                        targetImage = fw,
                                        onProgress = { postProgress(it) },
                                        onLog = { postLog("[MCP] $it") },
                                    )
                                }
                            }
                        }
                        withContext(Dispatchers.Main) { refreshUsbStatus() }
                        val json = JSONObject()
                            .put("bank_a_seq", res.bankASeq)
                            .put("bank_a_crc", "0x%04x".format(res.bankACrc))
                            .put("live_bank_b_seq", res.liveBankB.seq)
                            .put("live_bank_b_crc", "0x%04x".format(res.liveBankB.crc))
                        mcpTextResult(json.toString(2))
                    }
                    "run_rollback" -> {
                        if (!arguments.optBoolean("confirm", false)) {
                            return mcpTextResult("Refused: pass confirm=true to execute Bank A rollback.", isError = true)
                        }
                        val loaderBytes = loaderManager.getOrFetchVerifiedLoader { postLog("[MCP] $it") }
                        val liveB = withContext(Dispatchers.IO) {
                            UsbBotScsiTransport.openSingleBr23Device(usbManager).use { transport ->
                                JlUbootClient(transport).use { client ->
                                    FlashSafeEngine.rollbackToBankB(
                                        client = client,
                                        loaderBytes = loaderBytes,
                                        onProgress = { postProgress(it) },
                                        onLog = { postLog("[MCP] $it") },
                                    )
                                }
                            }
                        }
                        withContext(Dispatchers.Main) { refreshUsbStatus() }
                        mcpTextResult("Rolled back cleanly to Bank B stock firmware (seq=${liveB.seq}, CRC=0x%04x)".format(liveB.crc))
                    }
                    "export_backup" -> {
                        val dir = File(filesDir, "backups")
                        val fn = arguments.optString("filename", "")
                        if (fn.isEmpty()) {
                            val list = dir.listFiles()?.map { "${it.name} (${it.length()} B)" }.orEmpty()
                            mcpTextResult(JSONArray(list).toString(2))
                        } else {
                            val f = File(dir, fn.replace(Regex("[^A-Za-z0-9._-]"), "_"))
                            if (!f.isFile) return mcpTextResult("Backup not found: $fn", isError = true)
                            val b64 = Base64.encodeToString(f.readBytes(), Base64.NO_WRAP)
                            mcpTextResult(
                                JSONObject()
                                    .put("filename", f.name)
                                    .put("size", f.length())
                                    .put("sha256", JieLiCrypto.sha256Hex(f.readBytes()))
                                    .put("data_base64", b64)
                                    .toString()
                            )
                        }
                    }
                    else -> mcpTextResult("Unknown tool: $name", isError = true)
                }
            } catch (t: Throwable) {
                val msg = t.message ?: t.javaClass.simpleName
                postLog("[MCP ERROR] $name: $msg")
                mcpTextResult("ERROR: $msg", isError = true)
            }
        }
    }
}
