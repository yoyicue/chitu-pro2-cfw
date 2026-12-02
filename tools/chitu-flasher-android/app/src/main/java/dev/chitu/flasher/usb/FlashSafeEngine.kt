// SPDX-License-Identifier: GPL-3.0-or-later
package dev.chitu.flasher.usb

import dev.chitu.flasher.core.ChituImage
import dev.chitu.flasher.core.JieLiCrypto
import dev.chitu.flasher.core.L10n

/**
 * Hardware-safety-enforcing Flash engine with 100% parity to tools/flash_safe.py:
 *   1. Single bound USB device handle for the entire session (zero device drift).
 *   2. Never writes Bank A before verifying key_mac & live Bank B CRC-16.
 *   3. In `normalize`, promotes untouched stock firmware to Bank B (seq=1), verifies Bank B
 *      readback CRC-16, and persists the 1 MiB backup BEFORE touching Bank A.
 *   4. In `flashBankA`, asserts live key_mac matches supplied 1 MiB backup and targetSeq > liveBankB.seq.
 *   5. In `rollbackToBankB`, verifies live Bank B CRC-16 BEFORE erasing only 4 KB at 0x003000.
 */
object FlashSafeEngine {

    data class ProgressUpdate(
        val stage: String,
        val done: Int,
        val total: Int,
    )

    data class LiveFlashReport(
        val session: JlUbootClient.SessionInfo,
        val keyMacBlank: Boolean,
        val keyMacFingerprint: String,
        val bankA: ChituImage.BankSlotInfo?,
        val bankB: ChituImage.BankSlotInfo?,
    )

    data class NormalizeResult(
        val bankBPromoted: Boolean,
        val bankAWritten: Boolean,
        val usedOnboardCfw: Boolean,
        val backupInfo: ChituImage.Backup1mInfo,
        val bankASeq: Int,
        val bankACrc: Int,
    )

    data class FlashResult(
        val bankASeq: Int,
        val bankACrc: Int,
        val liveBankB: ChituImage.BankSlotInfo,
    )

    private fun verifyLiveBankB(
        client: JlUbootClient,
        onProgress: (ProgressUpdate) -> Unit,
        onLog: (String) -> Unit,
    ): ChituImage.BankSlotInfo {
        val hdrRaw = client.flashRead(ChituImage.BANK_B_ADDR, 0x1000)
        val hdr = ChituImage.parseBankBHeader(hdrRaw)
        val alignedLen = (((32 + hdr.size) + 0xFFF) / 0x1000) * 0x1000
        val readLen = minOf(alignedLen, ChituImage.BANK_B_END_LIMIT - ChituImage.BANK_B_ADDR)
        onLog(
            L10n.t(
                "Reading & CRC-verifying live Bank B (0x07C000, ${32 + hdr.size} B, seq=${hdr.seq})...",
                "正在回读并校验设备当前 Bank B 恢复区 (0x07C000, ${32 + hdr.size} B, seq=${hdr.seq})...",
            )
        )
        val stage = L10n.t("Verify Bank B", "校验 Bank B 恢复区")
        val bankRaw = client.flashRead(ChituImage.BANK_B_ADDR, readLen) { d, t ->
            onProgress(ProgressUpdate(stage, d, t))
        }
        val info = ChituImage.validateBankBBytes(bankRaw)
        onLog(
            L10n.t(
                "[OK] Live Bank B healthy: seq=${info.seq}, ${info.size} B, CRC=0x%04x",
                "[OK] 设备 Bank B 恢复区健康: seq=${info.seq}, ${info.size} B, CRC=0x%04x",
            ).format(info.crc)
        )
        return info
    }

    private fun verifyLiveBankAReadback(
        client: JlUbootClient,
        expectedRawBankA: ByteArray,
        onProgress: (ProgressUpdate) -> Unit,
        onLog: (String) -> Unit,
    ) {
        onLog(
            L10n.t(
                "Verifying written Bank A readback (${expectedRawBankA.size} B)...",
                "正在回读校验刚写入的 Bank A (${expectedRawBankA.size} B)...",
            )
        )
        val stage = L10n.t("Verify Bank A", "回读校验 Bank A")
        val rb = client.flashRead(ChituImage.BANK_A_ADDR, expectedRawBankA.size) { d, t ->
            onProgress(ProgressUpdate(stage, d, t))
        }
        val expectedCrc = JieLiCrypto.crc16Jl(expectedRawBankA)
        val actualCrc = JieLiCrypto.crc16Jl(rb)
        if (!rb.contentEquals(expectedRawBankA)) {
            throw IllegalStateException(
                L10n.t(
                    "Bank A readback mismatch (expected CRC=0x%04x, actual=0x%04x)! Bank B is untouched — retry or rollback.",
                    "Bank A 写入回读校验失败 (expected CRC=0x%04x, actual=0x%04x)！Bank B 恢复区未受影响，请勿断电重试或直接回滚。",
                ).format(expectedCrc, actualCrc)
            )
        }
        onLog(
            L10n.t(
                "[OK] Bank A readback matched byte-for-byte (CRC=0x%04x)",
                "[OK] Bank A 回读字节级校验完全一致 (CRC=0x%04x)",
            ).format(actualCrc)
        )
    }

    fun inspectLiveFlash(
        client: JlUbootClient,
        loaderBytes: ByteArray,
        onProgress: (ProgressUpdate) -> Unit = {},
        onLog: (String) -> Unit = {},
    ): LiveFlashReport {
        val sess = client.initializeBr23(loaderBytes, onLog)
        onLog(L10n.t("Reading key_mac (0x0FF000)...", "读取 key_mac (0x0FF000)..."))
        val km = client.flashRead(ChituImage.KEY_MAC_ADDR, ChituImage.KEY_MAC_SIZE)
        val kmBlank = ChituImage.isKeyMacBlank(km)
        val kmFp = ChituImage.keyMacFingerprint(km)

        val bankA = readOptionalSlot(
            client,
            ChituImage.BANK_A_ADDR,
            ChituImage.BANK_A_MAX,
            L10n.t("Read Bank A", "读取 Bank A"),
            onProgress,
        )
        val bankB = readOptionalSlot(
            client,
            ChituImage.BANK_B_ADDR,
            ChituImage.BANK_B_END_LIMIT - ChituImage.BANK_B_ADDR,
            L10n.t("Read Bank B", "读取 Bank B"),
            onProgress,
        )

        val emptyLbl = L10n.t("empty/invalid", "空/无效")
        onLog(
            L10n.t(
                "Diagnostics complete: key_mac=%s, Bank A=%s, Bank B=%s",
                "诊断完成: key_mac=%s, Bank A=%s, Bank B=%s",
            ).format(
                if (kmBlank) "BLANK!" else "OK ($kmFp)",
                bankA?.let { "seq=${it.seq} size=${it.size} CRC=0x%04x".format(it.crc) } ?: emptyLbl,
                bankB?.let { "seq=${it.seq} size=${it.size} CRC=0x%04x".format(it.crc) } ?: emptyLbl,
            )
        )
        return LiveFlashReport(
            session = sess,
            keyMacBlank = kmBlank,
            keyMacFingerprint = kmFp,
            bankA = bankA,
            bankB = bankB,
        )
    }

    private fun readOptionalSlot(
        client: JlUbootClient,
        addr: Int,
        maxLen: Int,
        label: String,
        onProgress: (ProgressUpdate) -> Unit,
    ): ChituImage.BankSlotInfo? {
        val hdrRaw = client.flashRead(addr, 0x1000)
        val hdr = JieLiCrypto.xor32FixedFfff(hdrRaw, 0)
        val hcrc = JieLiCrypto.u16Le(hdr, 0)
        val flag = JieLiCrypto.u16Le(hdr, 2)
        val sz = JieLiCrypto.u32Le(hdr, 8)
        if (flag != ChituImage.DUAL_BANK_FLAG || hcrc != JieLiCrypto.crc16Jl(hdr, 2, 30)) {
            return null
        }
        if (sz < 64L || 32L + sz > maxLen.toLong()) return null
        val total = 32 + sz.toInt()
        val raw = client.flashRead(addr, total) { d, t ->
            onProgress(ProgressUpdate(label, d, t))
        }
        return ChituImage.parseValidFe7fSlot(raw, maxLen)
    }

    fun backup(
        client: JlUbootClient,
        loaderBytes: ByteArray,
        saveBackup: (ByteArray) -> Unit,
        onProgress: (ProgressUpdate) -> Unit = {},
        onLog: (String) -> Unit = {},
    ): ChituImage.Backup1mInfo {
        client.initializeBr23(loaderBytes, onLog)
        onLog(L10n.t("Dumping full 1 MiB Flash (0x000000..0x100000)...", "开始读取完整 1 MiB Flash (0x000000..0x100000)..."))
        val stage = L10n.t("Dump 1 MiB Backup", "读取 1 MiB 完整备份")
        val raw = client.flashRead(0x0, ChituImage.FLASH_SIZE) { d, t ->
            onProgress(ProgressUpdate(stage, d, t))
        }
        val info = ChituImage.validateBackup1mBytes(raw)
        onLog(
            L10n.t(
                "[OK] 1 MiB backup verified: key_mac=${info.keyMacFingerprint}, Bank B seq=${info.bankBSeq}, ${info.bankBSize} B, CRC=0x%04x",
                "[OK] 1 MiB 备份验真通过: key_mac=${info.keyMacFingerprint}, Bank B seq=${info.bankBSeq}, ${info.bankBSize} B, CRC=0x%04x",
            ).format(info.bankBCrc)
        )
        saveBackup(raw)
        onLog(L10n.t("[DONE] Full 1 MiB backup saved!", "[DONE] 1 MiB 完整备份已保存！"))
        return info
    }

    /**
     * Exact power-fail-safe port of tools/flash_safe.py `cmd_normalize`:
     * locks untouched stock firmware into Bank B (seq=1), saves verified 1 MiB backup,
     * and ensures CFW sits in Bank A (using the CFW already written by Step 1 when
     * `targetImage == null`, or flashing the explicitly supplied `_bankA.bin`).
     */
    fun normalize(
        client: JlUbootClient,
        loaderBytes: ByteArray,
        targetImage: ChituImage.VerifiedImage? = null,
        saveBackup: (ByteArray) -> Unit,
        onProgress: (ProgressUpdate) -> Unit = {},
        onLog: (String) -> Unit = {},
    ): NormalizeResult {
        if (targetImage != null && (!targetImage.isDualBankA || targetImage.bankSeq == null)) {
            throw IllegalArgumentException(
                L10n.t(
                    "Optional target image must be a Dual-Bank _bankA.bin with a valid 32-byte 0xFE7F header",
                    "若显式指定目标固件，必须是带 32 字节 0xFE7F 双分区头的 _bankA.bin",
                )
            )
        }

        client.initializeBr23(loaderBytes, onLog)
        onLog(
            L10n.t(
                "Step 1/5: Dumping live 1 MiB Flash to inspect dual-bank slots...",
                "步骤 1/5: 正在读取完整 1 MiB Flash 以检查双分区状态...",
            )
        )
        val s1 = L10n.t("1/5 Dump 1 MiB Flash", "1/5 读取 1 MiB Flash")
        val liveRaw = client.flashRead(0x0, ChituImage.FLASH_SIZE) { d, t ->
            onProgress(ProgressUpdate(s1, d, t))
        }
        val km = liveRaw.copyOfRange(ChituImage.KEY_MAC_ADDR, ChituImage.KEY_MAC_ADDR + ChituImage.KEY_MAC_SIZE)
        if (ChituImage.isKeyMacBlank(km)) {
            throw IllegalStateException(
                L10n.t(
                    "Live key_mac sector (0x0FF000) is blank; aborting safely",
                    "设备 key_mac 扇区 (0x0FF000) 为空，已中止操作以保护硬件",
                )
            )
        }

        val aInfo = ChituImage.parseValidFe7fSlot(
            liveRaw.copyOfRange(ChituImage.BANK_A_ADDR, ChituImage.BANK_B_ADDR),
            ChituImage.BANK_B_ADDR - ChituImage.BANK_A_ADDR,
        )
        val bInfo = ChituImage.parseValidFe7fSlot(
            liveRaw.copyOfRange(ChituImage.BANK_B_ADDR, ChituImage.BANK_B_END_LIMIT),
            ChituImage.BANK_B_END_LIMIT - ChituImage.BANK_B_ADDR,
        )

        val backupBytes = liveRaw.copyOf()
        var promotedBankB = false
        var needWriteBankA = true
        var usedOnboardCfw = false
        var finalBankASnap: ByteArray? = null
        var finalBankASeq = 0
        var finalBankACrc = 0

        if (bInfo != null && (aInfo == null || bInfo.seq < aInfo.seq)) {
            if (bInfo.isCfw) {
                throw IllegalStateException(
                    L10n.t(
                        "Refused: Bank B holds CFW instead of stock firmware!",
                        "拒绝操作: 当前 Bank B 存放的是自制固件而非原厂恢复固件！",
                    )
                )
            }
            onLog(
                L10n.t(
                    "Step 2/5: Bank B already holds stock recovery image (seq=${bInfo.seq}, ${bInfo.size} B, CRC=0x%04x) — leaving Bank B untouched!",
                    "步骤 2/5: Bank B 已存有原厂恢复固件 (seq=${bInfo.seq}, ${bInfo.size} B, CRC=0x%04x)，保持 Bank B 原封不动！",
                ).format(bInfo.crc)
            )
            if (targetImage != null) {
                val targetSeq = targetImage.bankSeq!!
                if (targetSeq <= bInfo.seq) {
                    throw IllegalStateException(
                        L10n.t(
                            "Refused: target Bank A seq=$targetSeq must be > live Bank B seq=${bInfo.seq}! Repack with BANK_SEQ=${bInfo.seq + 1}.",
                            "拒绝写入: 目标 Bank A 镜像 seq=$targetSeq 必须严格大于设备当前 Bank B seq=${bInfo.seq}！请使用 BANK_SEQ=${bInfo.seq + 1} 重新打包。",
                        )
                    )
                }
                finalBankASnap = targetImage.rawBytes.copyOf()
                finalBankASeq = targetSeq
                finalBankACrc = targetImage.encCrc16
            } else {
                if (aInfo == null || !aInfo.isCfw) {
                    throw IllegalStateException(
                        L10n.t(
                            "No CFW detected in Bank A yet; complete Step 1 wireless install first or select a _bankA.bin image.",
                            "Bank A 中尚未检测到已安装的 CFW；请先完成步骤 1 无线刷入，或在顶部选择目标 _bankA.bin 固件。",
                        )
                    )
                }
                // Both Bank B (stock, lower seq) and Bank A (CFW, higher seq) are already in final positions!
                needWriteBankA = false
                usedOnboardCfw = true
                finalBankASeq = aInfo.seq
                finalBankACrc = aInfo.crc
                onLog(
                    L10n.t(
                        "Bank A already holds Step-1 CFW (seq=${aInfo.seq}, CRC=0x%04x) — zero Flash writes needed!",
                        "Bank A 已直接存有步骤 1 写入的 CFW (seq=${aInfo.seq}, CRC=0x%04x)，无需重复擦写 Flash！",
                    ).format(aInfo.crc)
                )
            }
        } else if (aInfo != null && (bInfo == null || bInfo.seq > aInfo.seq)) {
            if (aInfo.isCfw) {
                throw IllegalStateException(
                    L10n.t(
                        "Refused to overwrite Bank B: live Bank A contains CFW, not untouched stock firmware!",
                        "拒绝覆盖 Bank B: 当前 Bank A 存放的是 CFW 而非未动过的原厂固件！",
                    )
                )
            }
            if (targetImage != null) {
                val targetSeq = targetImage.bankSeq!!
                if (aInfo.crc == targetImage.encCrc16) {
                    throw IllegalStateException(
                        L10n.t(
                            "Refused: live Bank A CRC (0x%04x) matches target CFW (not an untouched stock image)!",
                            "拒绝覆盖 Bank B: 当前 Bank A 的 CRC (0x%04x) 与目标自制固件相同，并非未动过的原厂固件！",
                        ).format(aInfo.crc)
                    )
                }
                if (targetSeq <= 1) {
                    throw IllegalStateException(
                        L10n.t(
                            "Refused: target Bank A seq=$targetSeq must be > 1",
                            "拒绝操作: 目标 Bank A seq=$targetSeq 必须大于 1",
                        )
                    )
                }
                finalBankASnap = targetImage.rawBytes.copyOf()
                finalBankASeq = targetSeq
                finalBankACrc = targetImage.encCrc16
            } else {
                if (bInfo == null) {
                    throw IllegalStateException(
                        L10n.t(
                            "Bank B is empty (Step 1 wireless install has not been run yet); please select a target _bankA.bin image first.",
                            "Bank B 为空（尚未执行步骤 1 无线刷入）；请先在顶部选择目标 _bankA.bin 固件。",
                        )
                    )
                }
                if (!bInfo.isCfw || aInfo.crc == bInfo.crc) {
                    throw IllegalStateException(
                        L10n.t(
                            "No CFW detected in Bank B (CRC=0x%04x); complete Step 1 wireless install first or select a target _bankA.bin.",
                            "Bank B 中未检测到 CFW (CRC=0x%04x)；请先完成步骤 1 无线刷入，或选择目标 _bankA.bin。",
                        ).format(bInfo.crc)
                    )
                }
                val onboardSeq = 3
                val onboardBankA = ChituImage.makeBankHeader(bInfo.enc, onboardSeq) + bInfo.enc
                ChituImage.parseAndVerifyImage(onboardBankA, "onboard_cfw_bankA.bin")
                finalBankASnap = onboardBankA
                finalBankASeq = onboardSeq
                finalBankACrc = bInfo.crc
                usedOnboardCfw = true
                onLog(
                    L10n.t(
                        "Reusing Step-1 CFW already on controller (Bank B, ${bInfo.size} B, CRC=0x%04x) — no .bin file needed!",
                        "直接复用步骤 1 已写入手柄的板载 CFW (Bank B, ${bInfo.size} B, CRC=0x%04x)，无需重选固件文件！",
                    ).format(bInfo.crc)
                )
            }

            val canonB = ChituImage.makeBankHeader(aInfo.enc, 1) + aInfo.enc
            if (ChituImage.BANK_B_ADDR + canonB.size > ChituImage.BANK_B_END_LIMIT) {
                throw IllegalStateException(
                    L10n.t("Untouched Bank A stock image exceeds Bank B capacity", "原厂 Bank A 镜像超出 Bank B 容量上限")
                )
            }

            onLog(
                L10n.t(
                    "Step 2/5: Locking untouched stock firmware (${aInfo.size} B, CRC=0x%04x) into Bank B recovery slot (0x07C000, seq=1)...",
                    "步骤 2/5: 将未动过的原厂固件 (${aInfo.size} B, CRC=0x%04x) 写入并锁定至 Bank B 恢复区 (0x07C000, seq=1)...",
                ).format(aInfo.crc)
            )
            val s2e = L10n.t("2/5 Erase Bank B", "2/5 擦除 Bank B")
            val s2w = L10n.t("2/5 Write Bank B Stock Recovery", "2/5 写入 Bank B 原厂恢复区")
            client.flashEraseAndWrite(
                addr = ChituImage.BANK_B_ADDR,
                data = canonB,
                onEraseProgress = { d, t -> onProgress(ProgressUpdate(s2e, d, t)) },
                onWriteProgress = { d, t -> onProgress(ProgressUpdate(s2w, d, t)) },
            )
            val liveB = verifyLiveBankB(client, onProgress, onLog)
            if (liveB.seq != 1 || liveB.crc != aInfo.crc) {
                throw IllegalStateException(
                    L10n.t(
                        "Bank B readback mismatch (got seq=${liveB.seq} CRC=0x%04x)! Aborted safely before touching Bank A.",
                        "Bank B 回读结果与原厂镜像不一致 (got seq=${liveB.seq} CRC=0x%04x)！已中止，Bank A 未被触碰。",
                    ).format(liveB.crc)
                )
            }
            System.arraycopy(canonB, 0, backupBytes, ChituImage.BANK_B_ADDR, canonB.size)
            promotedBankB = true
        } else {
            throw IllegalStateException(
                L10n.t(
                    "Unable to identify an untouched lower-seq stock recovery image in Bank A or Bank B; Flash untouched!",
                    "无法在 Bank A 或 Bank B 识别未动过的较低 seq 原厂恢复镜像，已中止且未修改 Flash！",
                )
            )
        }

        onLog(
            L10n.t(
                "Step 3/5: Verifying & saving full 1 MiB backup BEFORE touching Bank A...",
                "步骤 3/5: 正在校验并保存完整 1 MiB 备份 (保存成功前绝不触碰 Bank A)...",
            )
        )
        val backupInfo = ChituImage.validateBackup1mBytes(backupBytes)
        saveBackup(backupBytes)
        onLog(
            L10n.t(
                "[OK] 1 MiB backup saved (key_mac=${backupInfo.keyMacFingerprint}, Bank B seq=${backupInfo.bankBSeq}, CRC=0x%04x)",
                "[OK] 1 MiB 完整备份已落盘 (key_mac=${backupInfo.keyMacFingerprint}, Bank B seq=${backupInfo.bankBSeq}, CRC=0x%04x)",
            ).format(backupInfo.bankBCrc)
        )

        if (needWriteBankA) {
            val snapImg = finalBankASnap!!
            onLog(
                L10n.t(
                    "Step 4/5: Writing ONLY Bank A (0x003000, ${snapImg.size} B, seq=$finalBankASeq) — Bank B & key_mac untouched...",
                    "步骤 4/5: 仅写入 Bank A (0x003000, ${snapImg.size} B, seq=$finalBankASeq) — Bank B 与 key_mac 绝对不碰...",
                )
            )
            val s4e = L10n.t("4/5 Erase Bank A", "4/5 擦除 Bank A")
            val s4w = L10n.t("4/5 Write Bank A CFW", "4/5 写入 Bank A CFW")
            client.flashEraseAndWrite(
                addr = ChituImage.BANK_A_ADDR,
                data = snapImg,
                onEraseProgress = { d, t -> onProgress(ProgressUpdate(s4e, d, t)) },
                onWriteProgress = { d, t -> onProgress(ProgressUpdate(s4w, d, t)) },
            )
            verifyLiveBankAReadback(client, snapImg, onProgress, onLog)
        } else {
            onLog(
                L10n.t(
                    "Step 4/5: Skipped Bank A write (already holds verified Step-1 CFW).",
                    "步骤 4/5: 跳过 Bank A 写入（已存有验证通过的步骤 1 CFW）。",
                )
            )
        }

        onLog(
            L10n.t(
                "Step 5/5: All checks passed — resetting controller into CFW...",
                "步骤 5/5: 校验全部通过，正在复位手柄启动自制固件...",
            )
        )
        client.resetAndRunApp(1)
        onLog(
            L10n.t(
                "[DONE] Stock recovery locked, 1 MiB backup saved, and CFW ready!",
                "[DONE] 原厂恢复区已锁定、1 MiB 备份已保存，CFW 就绪！",
            )
        )

        return NormalizeResult(
            bankBPromoted = promotedBankB,
            bankAWritten = needWriteBankA,
            usedOnboardCfw = usedOnboardCfw,
            backupInfo = backupInfo,
            bankASeq = finalBankASeq,
            bankACrc = finalBankACrc,
        )
    }

    /**
     * Exact hardware-safe port of tools/flash_safe.py `cmd_flash`.
     */
    fun flashBankA(
        client: JlUbootClient,
        loaderBytes: ByteArray,
        backup1mBytes: ByteArray,
        targetImage: ChituImage.VerifiedImage,
        onProgress: (ProgressUpdate) -> Unit = {},
        onLog: (String) -> Unit = {},
    ): FlashResult {
        onLog(
            L10n.t(
                "Step 1/4: Verifying 1 MiB backup & target _bankA.bin image...",
                "步骤 1/4: 校验本机 1 MiB 备份与目标 _bankA.bin 固件...",
            )
        )
        val bkInfo = ChituImage.validateBackup1mBytes(backup1mBytes)
        val backupKeyMac = backup1mBytes.copyOfRange(
            ChituImage.KEY_MAC_ADDR,
            ChituImage.KEY_MAC_ADDR + ChituImage.KEY_MAC_SIZE,
        )
        if (!targetImage.isDualBankA || targetImage.bankSeq == null) {
            throw IllegalArgumentException(
                L10n.t(
                    "Safe flash requires a Dual-Bank _bankA.bin image with a valid 32-byte 0xFE7F header",
                    "安全刷写必须使用带 32 字节 0xFE7F 双分区头的 _bankA.bin 固件包",
                )
            )
        }
        val targetSeq = targetImage.bankSeq
        val snapImg = targetImage.rawBytes.copyOf()
        onLog(
            L10n.t(
                "[OK] Backup valid (key_mac=${bkInfo.keyMacFingerprint}, Bank B seq=${bkInfo.bankBSeq}, CRC=0x%04x)",
                "[OK] 备份有效 (key_mac=${bkInfo.keyMacFingerprint}, Bank B seq=${bkInfo.bankBSeq}, CRC=0x%04x)",
            ).format(bkInfo.bankBCrc)
        )

        client.initializeBr23(loaderBytes, onLog)

        onLog(
            L10n.t(
                "Step 2/4: Verifying live key_mac ownership & live Bank B health on the same USB handle...",
                "步骤 2/4: 在同一 USB 句柄上核验设备 key_mac 归属与当前 Bank B 健康状态...",
            )
        )
        val liveKeyMac = client.flashRead(ChituImage.KEY_MAC_ADDR, ChituImage.KEY_MAC_SIZE)
        if (!liveKeyMac.contentEquals(backupKeyMac)) {
            throw IllegalStateException(
                L10n.t(
                    "Connected controller key_mac (${ChituImage.keyMacFingerprint(liveKeyMac)}) does not match selected 1 MiB backup (${bkInfo.keyMacFingerprint}); refusing to flash!",
                    "连接的手柄 key_mac (${ChituImage.keyMacFingerprint(liveKeyMac)}) 与所选 1 MiB 备份 (${bkInfo.keyMacFingerprint}) 不匹配！拒绝使用其他手柄的备份继续刷写。",
                )
            )
        }
        onLog(L10n.t("[OK] Live key_mac matches supplied backup!", "[OK] 本机 key_mac 完全匹配！"))

        val liveB = verifyLiveBankB(client, onProgress, onLog)
        if (targetSeq <= liveB.seq) {
            throw IllegalStateException(
                L10n.t(
                    "Refused: target Bank A seq=$targetSeq must be > live Bank B seq=${liveB.seq}!",
                    "拒绝刷写: 目标 Bank A seq=$targetSeq 必须严格大于当前 Bank B seq=${liveB.seq}！",
                )
            )
        }

        onLog(
            L10n.t(
                "Step 3/4: Writing ONLY Bank A (0x003000, ${snapImg.size} B, seq=$targetSeq) — Bank B & key_mac untouched...",
                "步骤 3/4: 仅写入 Bank A (0x003000, ${snapImg.size} B, seq=$targetSeq) — Bank B 与 key_mac 绝对不碰...",
            )
        )
        val s3e = L10n.t("3/4 Erase Bank A", "3/4 擦除 Bank A")
        val s3w = L10n.t("3/4 Write Bank A", "3/4 写入 Bank A")
        client.flashEraseAndWrite(
            addr = ChituImage.BANK_A_ADDR,
            data = snapImg,
            onEraseProgress = { d, t -> onProgress(ProgressUpdate(s3e, d, t)) },
            onWriteProgress = { d, t -> onProgress(ProgressUpdate(s3w, d, t)) },
        )
        verifyLiveBankAReadback(client, snapImg, onProgress, onLog)

        onLog(L10n.t("Step 4/4: Resetting controller into new firmware...", "步骤 4/4: 复位手柄启动新固件..."))
        client.resetAndRunApp(1)
        onLog(L10n.t("[DONE] Bank A flashed & controller reset!", "[DONE] Bank A 安全刷写完成，手柄已重启！"))

        return FlashResult(
            bankASeq = targetSeq,
            bankACrc = targetImage.encCrc16,
            liveBankB = liveB,
        )
    }

    /**
     * Exact hardware-safe port of tools/flash_safe.py `cmd_rollback`.
     */
    fun rollbackToBankB(
        client: JlUbootClient,
        loaderBytes: ByteArray,
        onProgress: (ProgressUpdate) -> Unit = {},
        onLog: (String) -> Unit = {},
    ): ChituImage.BankSlotInfo {
        client.initializeBr23(loaderBytes, onLog)
        onLog(
            L10n.t(
                "Step 1/2: Verifying live Bank B (0x07C000) stock recovery image...",
                "步骤 1/2: 强校验当前设备 Bank B (0x07C000) 原厂恢复固件...",
            )
        )
        val liveB = verifyLiveBankB(client, onProgress, onLog)

        onLog(
            L10n.t(
                "Step 2/2: Erasing ONLY Bank A 4 KB selector sector (0x003000..0x003FFF) and resetting to stock firmware...",
                "步骤 2/2: 仅擦除 Bank A 首扇区 4 KB (0x003000..0x003FFF) 并复位回原厂固件...",
            )
        )
        val stage = L10n.t("Erase Bank A header (4 KB)", "擦除 Bank A 启动头 (4 KB)")
        onProgress(ProgressUpdate(stage, 0, 0x1000))
        client.flashEraseSector4k(ChituImage.BANK_A_ADDR)
        onProgress(ProgressUpdate(stage, 0x1000, 0x1000))
        client.resetAndRunApp(1)
        onLog(
            L10n.t(
                "[DONE] Rolled back safely to Bank B stock firmware (seq=${liveB.seq}, CRC=0x%04x)!",
                "[DONE] 已安全回滚至 Bank B 原厂固件 (seq=${liveB.seq}, CRC=0x%04x)！",
            ).format(liveB.crc)
        )
        return liveB
    }
}
