// SPDX-License-Identifier: GPL-3.0-or-later
package dev.chitu.flasher.core

import java.security.MessageDigest

/**
 * Clean-room JieLi BR23 CRC-16, ENC scrambler, Dual-Bank header XOR, and MengLi cipher routines.
 * Matches tools/pack_chitu.py and tools/chitu_ota.py bit-for-bit.
 */
object JieLiCrypto {
    const val ENC_KEY = 0xA80F

    // 16-byte JieLi keystream seed used by BR23 READ_KEY (0xFC09) decoding.
    private val CRC_CIPHER_MAGIC = byteArrayOf(
        0xC3.toByte(), 0xCF.toByte(), 0xC0.toByte(), 0xE8.toByte(),
        0xCE.toByte(), 0xD2.toByte(), 0xB0.toByte(), 0xAE.toByte(),
        0xC4.toByte(), 0xE3.toByte(), 0xA3.toByte(), 0xAC.toByte(),
        0xD3.toByte(), 0xF1.toByte(), 0xC1.toByte(), 0xD6.toByte(),
    )

    /**
     * Non-reflected CRC-16/XMODEM (poly 0x1021, default init 0x0000), matching binascii.crc_hqx.
     */
    fun crc16Jl(
        data: ByteArray,
        offset: Int = 0,
        length: Int = data.size - offset,
        init: Int = 0x0000,
    ): Int {
        require(offset >= 0 && length >= 0 && offset + length <= data.size) {
            "Invalid slice offset=$offset length=$length size=${data.size}"
        }
        var crc = init and 0xFFFF
        for (i in offset until offset + length) {
            crc = crc xor ((data[i].toInt() and 0xFF) shl 8)
            for (bit in 0 until 8) {
                crc = if ((crc and 0x8000) != 0) {
                    ((crc shl 1) xor 0x1021) and 0xFFFF
                } else {
                    (crc shl 1) and 0xFFFF
                }
            }
        }
        return crc
    }

    /**
     * JieLi ENC 32-byte block LFSR scrambler/descrambler (symmetric XOR).
     */
    fun encScramble(data: ByteArray, key: Int = ENC_KEY): ByteArray {
        val out = ByteArray(data.size)
        var off = 0
        while (off < data.size) {
            var reg = (key xor (off ushr 2)) and 0xFFFF
            val end = minOf(data.size, off + 32)
            for (i in off until end) {
                out[i] = ((data[i].toInt() and 0xFF) xor (reg and 0xFF)).toByte()
                reg = (((reg shl 1) and 0xFFFF) xor (if ((reg and 0x8000) != 0) 0x1021 else 0)) and 0xFFFF
            }
            off += 32
        }
        return out
    }

    /**
     * Fixed-seed 0xFFFF 32-byte LFSR XOR used for Dual-Bank 0xFE7F headers.
     */
    fun xor32FixedFfff(block32: ByteArray, offset: Int = 0): ByteArray {
        require(offset >= 0 && offset + 32 <= block32.size) {
            "Expected at least 32 bytes from offset=$offset (size=${block32.size})"
        }
        val out = ByteArray(32)
        var reg = 0xFFFF
        for (i in 0 until 32) {
            out[i] = ((block32[offset + i].toInt() and 0xFF) xor (reg and 0xFF)).toByte()
            reg = (((reg shl 1) and 0xFFFF) xor (if ((reg and 0x8000) != 0) 0x1021 else 0)) and 0xFFFF
        }
        return out
    }

    /**
     * JieLi CRC-based stream cipher (used to decode READ_KEY response bytes).
     */
    fun crcCipher(data: ByteArray, key: Long = 0xFFFFFFFFL): ByteArray {
        val out = ByteArray(data.size)
        val hiLe = byteArrayOf(
            ((key ushr 16) and 0xFF).toByte(),
            ((key ushr 24) and 0xFF).toByte(),
        )
        var crc = crc16Jl(hiLe, 0, 2, (key and 0xFFFF).toInt())
        for (i in data.indices) {
            crc = crc16Jl(CRC_CIPHER_MAGIC, i % CRC_CIPHER_MAGIC.size, 1, crc)
            out[i] = ((data[i].toInt() and 0xFF) xor (crc and 0xFF)).toByte()
        }
        return out
    }

    fun sha256Hex(data: ByteArray): String {
        val digest = MessageDigest.getInstance("SHA-256").digest(data)
        return buildString(digest.size * 2) {
            for (b in digest) {
                append("%02x".format(b.toInt() and 0xFF))
            }
        }
    }

    fun toHex(data: ByteArray, sep: String = " "): String =
        data.joinToString(sep) { "%02x".format(it.toInt() and 0xFF) }

    fun u16Le(buf: ByteArray, off: Int): Int =
        (buf[off].toInt() and 0xFF) or ((buf[off + 1].toInt() and 0xFF) shl 8)

    fun u32Le(buf: ByteArray, off: Int): Long =
        (buf[off].toLong() and 0xFFL) or
            ((buf[off + 1].toLong() and 0xFFL) shl 8) or
            ((buf[off + 2].toLong() and 0xFFL) shl 16) or
            ((buf[off + 3].toLong() and 0xFFL) shl 24)

    fun u16Be(buf: ByteArray, off: Int): Int =
        ((buf[off].toInt() and 0xFF) shl 8) or (buf[off + 1].toInt() and 0xFF)

    fun u32Be(buf: ByteArray, off: Int): Long =
        ((buf[off].toLong() and 0xFFL) shl 24) or
            ((buf[off + 1].toLong() and 0xFFL) shl 16) or
            ((buf[off + 2].toLong() and 0xFFL) shl 8) or
            (buf[off + 3].toLong() and 0xFFL)

    fun putU16Le(buf: ByteArray, off: Int, value: Int) {
        buf[off] = (value and 0xFF).toByte()
        buf[off + 1] = ((value ushr 8) and 0xFF).toByte()
    }

    fun putU32Le(buf: ByteArray, off: Int, value: Long) {
        buf[off] = (value and 0xFF).toByte()
        buf[off + 1] = ((value ushr 8) and 0xFF).toByte()
        buf[off + 2] = ((value ushr 16) and 0xFF).toByte()
        buf[off + 3] = ((value ushr 24) and 0xFF).toByte()
    }

    fun putU16Be(buf: ByteArray, off: Int, value: Int) {
        buf[off] = ((value ushr 8) and 0xFF).toByte()
        buf[off + 1] = (value and 0xFF).toByte()
    }

    fun putU32Be(buf: ByteArray, off: Int, value: Long) {
        buf[off] = ((value ushr 24) and 0xFF).toByte()
        buf[off + 1] = ((value ushr 16) and 0xFF).toByte()
        buf[off + 2] = ((value ushr 8) and 0xFF).toByte()
        buf[off + 3] = (value and 0xFF).toByte()
    }
}
