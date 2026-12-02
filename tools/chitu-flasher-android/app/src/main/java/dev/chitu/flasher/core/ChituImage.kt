// SPDX-License-Identifier: GPL-3.0-or-later
package dev.chitu.flasher.core

/**
 * Clean-room Pro2-HD firmware image & 1 MiB Flash backup verifier.
 * Enforces identical cryptographic and structural invariants to tools/pack_chitu.py and tools/flash_safe.py.
 */
object ChituImage {
    const val FLASH_SIZE = 0x100000
    const val BANK_A_ADDR = 0x003000
    const val BANK_A_MAX = 0x00079000 // 0x003000..0x07BFFF (484 KB)
    const val BANK_B_ADDR = 0x07C000
    const val BANK_B_END_LIMIT = 0x0F0000
    const val KEY_MAC_ADDR = 0x0FF000
    const val KEY_MAC_SIZE = 0x1000
    const val HEADER_SIZE = 0xC0
    const val PRCT_SIZE = 0x000F5000
    const val DUAL_BANK_FLAG = 0xFE7F

    private val APP_AREA_HEAD = "app_area_head".encodeToByteArray()
    private val CFG_TOOL_PREFIX = "cfg_tool.bin\u0000".encodeToByteArray()
    private val CFW_BANNER_MARKER = "CHITU-PRO2-CFW:".encodeToByteArray()

    // Exact 20-byte tail observed in BR23 dual-bank selector headers (tools/pack_chitu.py)
    private val DUAL_BANK_TAIL20 = byteArrayOf(
        0xA9.toByte(), 0x52.toByte(), 0x85.toByte(), 0x2B.toByte(),
        0x77.toByte(), 0xCF.toByte(), 0x9E.toByte(), 0x1D.toByte(),
        0x3A.toByte(), 0x74.toByte(), 0xE8.toByte(), 0xD0.toByte(),
        0xA0.toByte(), 0x01.toByte(), 0xE2.toByte(), 0x55.toByte(),
        0xFF.toByte(), 0xB9.toByte(), 0x61.toByte(), 0x2D.toByte(),
    )

    enum class ImageKind {
        DUAL_BANK_A,
        ENC_A80F,
        DEC_RAW,
    }

    data class VerifiedImage(
        val fileName: String,
        val kind: ImageKind,
        val rawBytes: ByteArray,
        val encPayload: ByteArray,
        val encCrc16: Int,
        val bankSeq: Int?,
        val appBinSize: Int,
        val cfgToolSize: Int,
        val sha256Hex: String,
    ) {
        val totalBankSize: Int get() = encPayload.size + 32
        val freeBytesInBankA: Int get() = BANK_A_MAX - totalBankSize
        val isDualBankA: Boolean get() = kind == ImageKind.DUAL_BANK_A && bankSeq != null
    }

    data class BankHeader(
        val seq: Int,
        val size: Int,
        val dataCrc: Int,
    )

    data class BankSlotInfo(
        val seq: Int,
        val size: Int,
        val crc: Int,
        val enc: ByteArray,
        val cfgToolOk: Boolean,
        val isCfw: Boolean = false,
    )

    data class Backup1mInfo(
        val bankBSeq: Int,
        val bankBSize: Int,
        val bankBCrc: Int,
        val cfgToolOk: Boolean,
        val keyMacFingerprint: String,
    )

    private fun hasAppAreaHead(buf: ByteArray, offset: Int = 0): Boolean {
        if (buf.size < offset + HEADER_SIZE) return false
        for (i in APP_AREA_HEAD.indices) {
            if (buf[offset + 16 + i] != APP_AREA_HEAD[i]) return false
        }
        return true
    }

    private fun startsWithBytes(buf: ByteArray, offset: Int, prefix: ByteArray): Boolean {
        if (buf.size < offset + prefix.size) return false
        for (i in prefix.indices) {
            if (buf[offset + i] != prefix[i]) return false
        }
        return true
    }

    fun containsBytes(haystack: ByteArray, needle: ByteArray): Boolean {
        if (needle.isEmpty() || haystack.size < needle.size) return false
        val first = needle[0]
        val maxStart = haystack.size - needle.size
        var i = 0
        while (i <= maxStart) {
            if (haystack[i] == first) {
                var j = 1
                while (j < needle.size && haystack[i + j] == needle[j]) j++
                if (j == needle.size) return true
            }
            i++
        }
        return false
    }

    fun isCfwDecImage(dec: ByteArray): Boolean = containsBytes(dec, CFW_BANNER_MARKER)

    fun makeBankHeader(encPayload: ByteArray, seqNum: Int): ByteArray {
        require(encPayload.size + 32 <= BANK_A_MAX) {
            "Dual-bank image 0x${(encPayload.size + 32).toString(16)} exceeds Bank A limit 0x${BANK_A_MAX.toString(16)}"
        }
        val dcrc = JieLiCrypto.crc16Jl(encPayload)
        val body = ByteArray(30)
        JieLiCrypto.putU16Le(body, 0, DUAL_BANK_FLAG)
        JieLiCrypto.putU16Le(body, 2, dcrc)
        JieLiCrypto.putU16Le(body, 4, seqNum and 0xFFFF)
        JieLiCrypto.putU32Le(body, 6, encPayload.size.toLong())
        System.arraycopy(DUAL_BANK_TAIL20, 0, body, 10, 20)

        val hcrc = JieLiCrypto.crc16Jl(body)
        val plain = ByteArray(32)
        JieLiCrypto.putU16Le(plain, 0, hcrc)
        System.arraycopy(body, 0, plain, 2, 30)
        return JieLiCrypto.xor32FixedFfff(plain)
    }

    fun extractCfgFromDec(dec: ByteArray): ByteArray? {
        if (!hasAppAreaHead(dec)) return null
        for (idx in 0 until 6) {
            val base = idx * 32
            val hcrc = JieLiCrypto.u16Le(dec, base)
            val dcrc = JieLiCrypto.u16Le(dec, base + 2)
            val addr = JieLiCrypto.u32Le(dec, base + 4).toInt()
            val size = JieLiCrypto.u32Le(dec, base + 8).toInt()
            if (startsWithBytes(dec, base + 16, CFG_TOOL_PREFIX)) {
                if (hcrc != JieLiCrypto.crc16Jl(dec, base + 2, 30)) {
                    throw IllegalArgumentException("Corrupt cfg_tool.bin ISD directory header CRC")
                }
                if (addr < 0 || size <= 0 || addr + size > dec.size) {
                    throw IllegalArgumentException("Corrupt cfg_tool.bin range (addr=0x${addr.toString(16)}, size=$size)")
                }
                val blob = dec.copyOfRange(addr, addr + size)
                if (JieLiCrypto.crc16Jl(blob) != dcrc) {
                    throw IllegalArgumentException("Corrupt cfg_tool.bin payload CRC")
                }
                return blob
            }
        }
        return null
    }

    fun parseAndVerifyImage(raw: ByteArray, fileName: String = "firmware.bin"): VerifiedImage {
        if (raw.size < HEADER_SIZE) {
            throw IllegalArgumentException(
                L10n.t(
                    "Firmware image too small (${raw.size} B < $HEADER_SIZE B)",
                    "固件文件过小 (${raw.size} B < $HEADER_SIZE B)",
                )
            )
        }

        val kind: ImageKind
        val encPayload: ByteArray
        val dec: ByteArray
        var bankSeq: Int? = null

        val tryDualBank = raw.size >= 32 + HEADER_SIZE
        val hdrTry = if (tryDualBank) JieLiCrypto.xor32FixedFfff(raw, 0) else null
        val isDualBank = if (hdrTry != null) {
            val hcrc = JieLiCrypto.u16Le(hdrTry, 0)
            val flag = JieLiCrypto.u16Le(hdrTry, 2)
            val sz = JieLiCrypto.u32Le(hdrTry, 8)
            flag == DUAL_BANK_FLAG &&
                hcrc == JieLiCrypto.crc16Jl(hdrTry, 2, 30) &&
                sz == (raw.size - 32).toLong()
        } else {
            false
        }

        if (isDualBank && hdrTry != null) {
            val dcrc = JieLiCrypto.u16Le(hdrTry, 4)
            val seq = JieLiCrypto.u16Le(hdrTry, 6)
            encPayload = raw.copyOfRange(32, raw.size)
            val calcDcrc = JieLiCrypto.crc16Jl(encPayload)
            if (calcDcrc != dcrc) {
                throw IllegalArgumentException(
                    L10n.t(
                        "Dual-Bank data CRC-16 mismatch (hdr=0x%04x, calc=0x%04x)",
                        "Dual-Bank 数据 CRC-16 不匹配 (hdr=0x%04x, calc=0x%04x)",
                    ).format(dcrc, calcDcrc)
                )
            }
            kind = ImageKind.DUAL_BANK_A
            bankSeq = seq
            dec = JieLiCrypto.encScramble(encPayload)
        } else if (hasAppAreaHead(raw)) {
            kind = ImageKind.DEC_RAW
            dec = raw
            encPayload = JieLiCrypto.encScramble(raw)
        } else {
            kind = ImageKind.ENC_A80F
            encPayload = raw
            dec = JieLiCrypto.encScramble(raw)
        }

        if (!hasAppAreaHead(dec)) {
            throw IllegalArgumentException(
                L10n.t(
                    "Not a valid Pro2-HD firmware image (missing app_area_head after 0xA80F decode)",
                    "不是有效的 Pro2-HD 固件镜像 (0xA80F 解扰后缺少 app_area_head)",
                )
            )
        }

        var appBinSize = 0
        var cfgToolSize = 0

        for (i in 0 until 6) {
            val base = i * 32
            val hcrc = JieLiCrypto.u16Le(dec, base)
            val dcrc = JieLiCrypto.u16Le(dec, base + 2)
            val addr = JieLiCrypto.u32Le(dec, base + 4)
            val size = JieLiCrypto.u32Le(dec, base + 8)
            val calcHcrc = JieLiCrypto.crc16Jl(dec, base + 2, 30)
            if (hcrc != calcHcrc) {
                throw IllegalArgumentException(
                    L10n.t(
                        "ISD directory entry [$i] header CRC mismatch (hdr=0x%04x, calc=0x%04x)",
                        "ISD 目录项 [$i] 头 CRC 校验失败 (hdr=0x%04x, calc=0x%04x)",
                    ).format(hcrc, calcHcrc)
                )
            }
            when (i) {
                0 -> {
                    val calcDcrc = JieLiCrypto.crc16Jl(dec, 0x20, dec.size - 0x20)
                    if (dcrc != calcDcrc || size != dec.size.toLong() || size > PRCT_SIZE.toLong()) {
                        throw IllegalArgumentException(
                            L10n.t(
                                "app_area_head payload mismatch (dcrc=0x%04x/0x%04x, size=0x%x/0x%x)",
                                "app_area_head 载荷校验失败 (dcrc=0x%04x/0x%04x, size=0x%x/0x%x)",
                            ).format(dcrc, calcDcrc, size, dec.size)
                        )
                    }
                }
                1, 2 -> {
                    val addrInt = addr.toInt()
                    val sizeInt = size.toInt()
                    if (addr < 0 || size < 0 || addr + size > dec.size.toLong()) {
                        throw IllegalArgumentException(
                            L10n.t("ISD entry [$i] range out of bounds", "ISD 目录项 [$i] 范围越界")
                        )
                    }
                    val calcDcrc = JieLiCrypto.crc16Jl(dec, addrInt, sizeInt)
                    if (dcrc != calcDcrc) {
                        throw IllegalArgumentException(
                            L10n.t(
                                "ISD entry [$i] payload CRC mismatch (hdr=0x%04x, calc=0x%04x)",
                                "ISD 目录项 [$i] 数据 CRC 校验失败 (hdr=0x%04x, calc=0x%04x)",
                            ).format(dcrc, calcDcrc)
                        )
                    }
                    if (i == 1) appBinSize = sizeInt else cfgToolSize = sizeInt
                }
            }
        }

        val rtEnc = JieLiCrypto.encScramble(dec)
        if (!rtEnc.contentEquals(encPayload)) {
            throw IllegalArgumentException(
                L10n.t("ENC 0xA80F round-trip check failed", "ENC 0xA80F 往返自检失败")
            )
        }

        if (encPayload.size + 32 > BANK_A_MAX) {
            throw IllegalArgumentException(
                L10n.t(
                    "Image size 0x%x exceeds Bank A limit 0x%x",
                    "镜像大小 0x%x 超出 Bank A 上限 0x%x",
                ).format(encPayload.size + 32, BANK_A_MAX)
            )
        }

        return VerifiedImage(
            fileName = fileName,
            kind = kind,
            rawBytes = raw.copyOf(),
            encPayload = encPayload,
            encCrc16 = JieLiCrypto.crc16Jl(encPayload),
            bankSeq = bankSeq,
            appBinSize = appBinSize,
            cfgToolSize = cfgToolSize,
            sha256Hex = JieLiCrypto.sha256Hex(raw),
        )
    }

    fun parseBankBHeader(hdrRaw: ByteArray): BankHeader {
        if (hdrRaw.size < 32) {
            throw IllegalArgumentException(
                L10n.t(
                    "Bank B header too short (${hdrRaw.size} B < 32 B)",
                    "Bank B 头数据不足 (${hdrRaw.size} B < 32 B)",
                )
            )
        }
        val hdr = JieLiCrypto.xor32FixedFfff(hdrRaw, 0)
        val hcrc = JieLiCrypto.u16Le(hdr, 0)
        val flag = JieLiCrypto.u16Le(hdr, 2)
        val dcrc = JieLiCrypto.u16Le(hdr, 4)
        val seq = JieLiCrypto.u16Le(hdr, 6)
        val sz = JieLiCrypto.u32Le(hdr, 8)
        if (flag != DUAL_BANK_FLAG || hcrc != JieLiCrypto.crc16Jl(hdr, 2, 30)) {
            throw IllegalArgumentException(
                L10n.t(
                    "Bank B (0x07C000) does not contain a valid 0xFE7F dual-bank header",
                    "Bank B (0x07C000) 缺少有效的 0xFE7F 双分区头",
                )
            )
        }
        if (sz < 64L || BANK_B_ADDR.toLong() + 32L + sz > BANK_B_END_LIMIT.toLong()) {
            throw IllegalArgumentException(
                L10n.t(
                    "Bank B image size 0x${sz.toString(16)} out of range",
                    "Bank B 镜像大小 0x${sz.toString(16)} 越界",
                )
            )
        }
        return BankHeader(seq = seq, size = sz.toInt(), dataCrc = dcrc)
    }

    fun validateBankBBytes(bankBRaw: ByteArray): BankSlotInfo {
        val hdr = parseBankBHeader(bankBRaw)
        if (bankBRaw.size < 32 + hdr.size) {
            throw IllegalArgumentException(
                L10n.t(
                    "Bank B readback truncated (${bankBRaw.size} B < ${32 + hdr.size} B)",
                    "Bank B 回读截断 (${bankBRaw.size} B < ${32 + hdr.size} B)",
                )
            )
        }
        val encB = bankBRaw.copyOfRange(32, 32 + hdr.size)
        val calcDcrc = JieLiCrypto.crc16Jl(encB)
        if (calcDcrc != hdr.dataCrc) {
            throw IllegalArgumentException(
                L10n.t(
                    "Bank B CRC-16 mismatch (hdr=0x%04x, calc=0x%04x)",
                    "Bank B CRC-16 校验失败 (hdr=0x%04x, calc=0x%04x)",
                ).format(hdr.dataCrc, calcDcrc)
            )
        }
        val decB = JieLiCrypto.encScramble(encB)
        if (!hasAppAreaHead(decB)) {
            throw IllegalArgumentException(
                L10n.t(
                    "Bank B decode did not yield app_area_head",
                    "Bank B 解扰后缺少 app_area_head",
                )
            )
        }
        val cfgOk = try {
            extractCfgFromDec(decB) != null
        } catch (_: IllegalArgumentException) {
            false
        }
        return BankSlotInfo(
            seq = hdr.seq,
            size = hdr.size,
            crc = hdr.dataCrc,
            enc = encB,
            cfgToolOk = cfgOk,
            isCfw = isCfwDecImage(decB),
        )
    }

    fun parseValidFe7fSlot(slotRaw: ByteArray, maxLen: Int): BankSlotInfo? {
        if (slotRaw.size < 32) return null
        val hdr = JieLiCrypto.xor32FixedFfff(slotRaw, 0)
        val hcrc = JieLiCrypto.u16Le(hdr, 0)
        val flag = JieLiCrypto.u16Le(hdr, 2)
        val dcrc = JieLiCrypto.u16Le(hdr, 4)
        val seq = JieLiCrypto.u16Le(hdr, 6)
        val sz = JieLiCrypto.u32Le(hdr, 8)
        if (flag != DUAL_BANK_FLAG || hcrc != JieLiCrypto.crc16Jl(hdr, 2, 30)) return null
        if (sz < 64L || 32L + sz > maxLen.toLong() || slotRaw.size.toLong() < 32L + sz) return null
        val enc = slotRaw.copyOfRange(32, 32 + sz.toInt())
        if (JieLiCrypto.crc16Jl(enc) != dcrc) return null
        val dec = JieLiCrypto.encScramble(enc)
        if (!hasAppAreaHead(dec)) return null
        val cfgOk = try {
            extractCfgFromDec(dec) != null
        } catch (_: IllegalArgumentException) {
            false
        }
        return BankSlotInfo(
            seq = seq,
            size = sz.toInt(),
            crc = dcrc,
            enc = enc,
            cfgToolOk = cfgOk,
            isCfw = isCfwDecImage(dec),
        )
    }

    fun isKeyMacBlank(keyMac4k: ByteArray): Boolean {
        if (keyMac4k.size != KEY_MAC_SIZE) return true
        val allFf = keyMac4k.all { it == 0xFF.toByte() }
        val all00 = keyMac4k.all { it == 0x00.toByte() }
        return allFf || all00
    }

    fun keyMacFingerprint(keyMac4k: ByteArray): String =
        JieLiCrypto.sha256Hex(keyMac4k).take(12)

    fun validateBackup1mBytes(raw: ByteArray): Backup1mInfo {
        if (raw.size != FLASH_SIZE) {
            throw IllegalArgumentException(
                L10n.t(
                    "Backup size ${raw.size} B != expected 1 MiB ($FLASH_SIZE B)",
                    "备份文件大小 ${raw.size} B != 期望 1 MiB ($FLASH_SIZE B)",
                )
            )
        }
        val km = raw.copyOfRange(KEY_MAC_ADDR, KEY_MAC_ADDR + KEY_MAC_SIZE)
        if (isKeyMacBlank(km)) {
            throw IllegalArgumentException(
                L10n.t(
                    "key_mac sector (0x0FF000) is blank — invalid backup",
                    "key_mac 扇区 (0x0FF000) 全空，备份无效",
                )
            )
        }
        val bInfo = validateBankBBytes(raw.copyOfRange(BANK_B_ADDR, BANK_B_END_LIMIT))
        return Backup1mInfo(
            bankBSeq = bInfo.seq,
            bankBSize = bInfo.size,
            bankBCrc = bInfo.crc,
            cfgToolOk = bInfo.cfgToolOk,
            keyMacFingerprint = keyMacFingerprint(km),
        )
    }
}
