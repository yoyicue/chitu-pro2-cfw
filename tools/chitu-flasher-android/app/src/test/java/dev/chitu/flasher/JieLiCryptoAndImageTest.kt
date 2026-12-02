// SPDX-License-Identifier: GPL-3.0-or-later
package dev.chitu.flasher

import dev.chitu.flasher.ble.ChituBleEngine
import dev.chitu.flasher.core.ChituImage
import dev.chitu.flasher.core.JieLiCrypto
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class JieLiCryptoAndImageTest {

    companion object {
        private val NAME_APP_HEAD = byteArrayOf(
            'a'.code.toByte(), 'p'.code.toByte(), 'p'.code.toByte(), '_'.code.toByte(),
            'a'.code.toByte(), 'r'.code.toByte(), 'e'.code.toByte(), 'a'.code.toByte(),
            '_'.code.toByte(), 'h'.code.toByte(), 'e'.code.toByte(), 'a'.code.toByte(),
            'd'.code.toByte(), 0x00, 0xFF.toByte(), 0xFF.toByte(),
        )
        private val NAME_APP_BIN = byteArrayOf(
            'a'.code.toByte(), 'p'.code.toByte(), 'p'.code.toByte(), '.'.code.toByte(),
            'b'.code.toByte(), 'i'.code.toByte(), 'n'.code.toByte(), 0x00,
            0xFF.toByte(), 0xFF.toByte(), 0xFF.toByte(), 0xFF.toByte(),
            0xFF.toByte(), 0xFF.toByte(), 0xFF.toByte(), 0xFF.toByte(),
        )
        private val NAME_CFG_TOOL = byteArrayOf(
            'c'.code.toByte(), 'f'.code.toByte(), 'g'.code.toByte(), '_'.code.toByte(),
            't'.code.toByte(), 'o'.code.toByte(), 'o'.code.toByte(), 'l'.code.toByte(),
            '.'.code.toByte(), 'b'.code.toByte(), 'i'.code.toByte(), 'n'.code.toByte(),
            0x00, 0xFF.toByte(), 0xFF.toByte(), 0xFF.toByte(),
        )
        private val NAME_VM = byteArrayOf(
            'V'.code.toByte(), 'M'.code.toByte(), 0x00, 0xFF.toByte(),
            0xFF.toByte(), 0xFF.toByte(), 0xFF.toByte(), 0xFF.toByte(),
            0xFF.toByte(), 0xFF.toByte(), 0xFF.toByte(), 0xFF.toByte(),
            0x00, 0x90.toByte(), 0x00, 0x00,
        )
        private val NAME_PRCT = byteArrayOf(
            'P'.code.toByte(), 'R'.code.toByte(), 'C'.code.toByte(), 'T'.code.toByte(),
            0x00, 0xFF.toByte(), 0xFF.toByte(), 0xFF.toByte(),
            0xFF.toByte(), 0xFF.toByte(), 0xFF.toByte(), 0xFF.toByte(),
            'C'.code.toByte(), 'O'.code.toByte(), 'D'.code.toByte(), 'E'.code.toByte(),
        )
        private val NAME_BTIF = byteArrayOf(
            'B'.code.toByte(), 'T'.code.toByte(), 'I'.code.toByte(), 'F'.code.toByte(),
            0x00, 0xFF.toByte(), 0xFF.toByte(), 0xFF.toByte(),
            0xFF.toByte(), 0xFF.toByte(), 0xFF.toByte(), 0xFF.toByte(),
            'A'.code.toByte(), 'U'.code.toByte(), 'T'.code.toByte(), 'O'.code.toByte(),
        )

        private fun makeIsdEntry(
            dcrc: Int,
            addr: Long,
            size: Long,
            flags: Int,
            rsv: Int,
            name16: ByteArray,
        ): ByteArray {
            val body = ByteArray(30)
            JieLiCrypto.putU16Le(body, 0, dcrc)
            JieLiCrypto.putU32Le(body, 2, addr)
            JieLiCrypto.putU32Le(body, 6, size)
            JieLiCrypto.putU16Le(body, 10, flags)
            JieLiCrypto.putU16Le(body, 12, rsv)
            System.arraycopy(name16, 0, body, 14, 16)
            val out = ByteArray(32)
            JieLiCrypto.putU16Le(out, 0, JieLiCrypto.crc16Jl(body))
            System.arraycopy(body, 0, out, 2, 30)
            return out
        }

        fun buildSyntheticDec(
            seed: Int,
            appSize: Int = 4096,
            cfgSize: Int = 880,
            withCfwBanner: Boolean = false,
        ): ByteArray {
            val app = ByteArray(appSize) { ((it * 31 + seed) and 0xFF).toByte() }
            if (withCfwBanner) {
                val banner = "CHITU-PRO2-CFW:pro2hd:v1.0.2".encodeToByteArray()
                System.arraycopy(banner, 0, app, 128, banner.size)
            }
            val cfg = ByteArray(cfgSize) { ((it * 17 + seed + 7) and 0xFF).toByte() }
            val cfgAddr = ChituImage.HEADER_SIZE + app.size
            val totalSize = cfgAddr + cfg.size

            val e1 = makeIsdEntry(JieLiCrypto.crc16Jl(app), ChituImage.HEADER_SIZE.toLong(), app.size.toLong(), 0xFF82, 0, NAME_APP_BIN)
            val e2 = makeIsdEntry(JieLiCrypto.crc16Jl(cfg), cfgAddr.toLong(), cfg.size.toLong(), 0xFF82, 0, NAME_CFG_TOOL)
            val e3 = makeIsdEntry(0xFFFF, 0x000F5000L, 0x00009000L, 0x8112, 0, NAME_VM)
            val e4 = makeIsdEntry(0xFFFF, 0x00000000L, ChituImage.PRCT_SIZE.toLong(), 0x8292, 0, NAME_PRCT)
            val e5 = makeIsdEntry(0xFFFF, 0x000FE000L, 0x00001000L, 0x8192, 1, NAME_BTIF)

            val tail = e1 + e2 + e3 + e4 + e5 + app + cfg
            val e0 = makeIsdEntry(JieLiCrypto.crc16Jl(tail), 0x01E000C0L, totalSize.toLong(), 0xFF83, 1, NAME_APP_HEAD)
            return e0 + tail
        }

        fun buildSyntheticBankImage(
            seed: Int,
            seq: Int,
            appSize: Int = 4096,
            withCfwBanner: Boolean = false,
        ): ByteArray {
            val dec = buildSyntheticDec(seed, appSize, withCfwBanner = withCfwBanner)
            val enc = JieLiCrypto.encScramble(dec)
            return ChituImage.makeBankHeader(enc, seq) + enc
        }
    }

    @Test
    fun testGoldenCryptoVectors() {
        val sample = byteArrayOf(
            0x12, 0x34, 0x56, 0x78,
            0x9A.toByte(), 0xBC.toByte(), 0xDE.toByte(), 0xF0.toByte(),
        )
        assertEquals(0x341A, JieLiCrypto.crc16Jl(sample))
        assertEquals("3d90d7b4d47d831a", JieLiCrypto.toHex(JieLiCrypto.crcCipher(sample), ""))

        val big = ByteArray(100) { (it * 7 + 3).toByte() }
        val scrambled = JieLiCrypto.encScramble(big)
        assertFalse(big.contentEquals(scrambled))
        assertArrayEquals(big, JieLiCrypto.encScramble(scrambled))

        val blk32 = ByteArray(32) { it.toByte() }
        assertArrayEquals(blk32, JieLiCrypto.xor32FixedFfff(JieLiCrypto.xor32FixedFfff(blk32)))
    }

    @Test
    fun testParseAndVerifyAllThreeFormats() {
        val dec = buildSyntheticDec(seed = 1)
        val enc = JieLiCrypto.encScramble(dec)
        val bank = ChituImage.makeBankHeader(enc, 3) + enc

        val vDec = ChituImage.parseAndVerifyImage(dec, "fw.dec.bin")
        assertEquals(ChituImage.ImageKind.DEC_RAW, vDec.kind)
        assertNull(vDec.bankSeq)
        assertEquals(4096, vDec.appBinSize)
        assertEquals(880, vDec.cfgToolSize)

        val vEnc = ChituImage.parseAndVerifyImage(enc, "fw.enc.bin")
        assertEquals(ChituImage.ImageKind.ENC_A80F, vEnc.kind)
        assertEquals(vDec.encCrc16, vEnc.encCrc16)

        val vBank = ChituImage.parseAndVerifyImage(bank, "fw_bankA.bin")
        assertEquals(ChituImage.ImageKind.DUAL_BANK_A, vBank.kind)
        assertTrue(vBank.isDualBankA)
        assertEquals(3, vBank.bankSeq)
        assertEquals(vDec.encCrc16, vBank.encCrc16)
    }

    @Test(expected = IllegalArgumentException::class)
    fun testRejectCorruptedBankImage() {
        val bank = buildSyntheticBankImage(seed = 2, seq = 3)
        bank[bank.size - 1] = (bank[bank.size - 1].toInt() xor 0xFF).toByte()
        ChituImage.parseAndVerifyImage(bank, "corrupt_bankA.bin")
    }

    @Test
    fun testValidateBackup1mAndRejectBlankKeyMac() {
        val flash = ByteArray(ChituImage.FLASH_SIZE) { 0xFF.toByte() }
        val bankB = buildSyntheticBankImage(seed = 10, seq = 1)
        System.arraycopy(bankB, 0, flash, ChituImage.BANK_B_ADDR, bankB.size)

        // Blank key_mac must fail
        var failed = false
        try {
            ChituImage.validateBackup1mBytes(flash)
        } catch (_: IllegalArgumentException) {
            failed = true
        }
        assertTrue(failed)

        // Populate key_mac
        flash[ChituImage.KEY_MAC_ADDR] = 0x5A
        flash[ChituImage.KEY_MAC_ADDR + 1] = 0xA5.toByte()
        val info = ChituImage.validateBackup1mBytes(flash)
        assertEquals(1, info.bankBSeq)
        assertTrue(info.cfgToolOk)
        assertNotNull(info.keyMacFingerprint)
    }

    @Test
    fun testBlePacketHelpers() {
        val ready = ChituBleEngine.buildReadyPacket(0x040123, 0xABCD)
        assertEquals("08 50 00 ab cd 04 01 23", JieLiCrypto.toHex(ready))
        assertEquals(0x00, ChituBleEngine.parseBleUbootAck(byteArrayOf(0x05, 0x53, 0x10, 0x01, 0x00)))
        assertEquals(0x03, ChituBleEngine.parseBleUbootAck(byteArrayOf(0x05, 0x53, 0x10, 0x01, 0x03)))
        assertNull(ChituBleEngine.parseBleUbootAck(byteArrayOf(0x05, 0x84.toByte(), 0x01, 0x00, 0x00)))
    }
}
