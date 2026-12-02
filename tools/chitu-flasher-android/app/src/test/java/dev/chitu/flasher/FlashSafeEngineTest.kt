// SPDX-License-Identifier: GPL-3.0-or-later
package dev.chitu.flasher

import dev.chitu.flasher.core.ChituImage
import dev.chitu.flasher.core.JieLiCrypto
import dev.chitu.flasher.usb.Br23LoaderManager
import dev.chitu.flasher.usb.FlashSafeEngine
import dev.chitu.flasher.usb.JlUbootClient
import dev.chitu.flasher.usb.ScsiException
import dev.chitu.flasher.usb.ScsiTransport
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File

/**
 * Full-fidelity in-memory BR23 UBOOT1.00 + Loader V2 + 1 MiB SPI NOR Flash simulator tests
 * proving every hardware safety invariant in FlashSafeEngine.
 */
class FlashSafeEngineTest {

    private class SimulatedBr23Transport(
        val flash: ByteArray = ByteArray(ChituImage.FLASH_SIZE) { 0xFF.toByte() },
        var loaderActive: Boolean = false,
    ) : ScsiTransport {
        var resetCount = 0
        var uploadedBytes = 0
        var erasedRanges = mutableListOf<Pair<Int, Int>>()
        var commandHistory = mutableListOf<Int>()

        override fun execute(cdb: ByteArray, dataOut: ByteArray?, dataIn: ByteArray?, timeoutMs: Int): Int {
            val op0 = cdb[0].toInt() and 0xFF
            if (op0 == 0x12) {
                commandHistory.add(0x12)
                // SCSI INQUIRY
                val dst = dataIn!!
                dst.fill(0)
                "BR23    ".encodeToByteArray().copyInto(dst, 8)
                "UBOOT1.00       ".encodeToByteArray().copyInto(dst, 16)
                "1.00".encodeToByteArray().copyInto(dst, 32)
                return dst.size
            }

            val cmd = JieLiCrypto.u16Be(cdb, 0)
            commandHistory.add(cmd)
            when (cmd) {
                JlUbootClient.CMD_WRITE_MEMORY -> {
                    val data = dataOut!!
                    val expectedCrc = JieLiCrypto.u16Le(cdb, 9)
                    assertEquals(JieLiCrypto.crc16Jl(data), expectedCrc)
                    uploadedBytes += data.size
                    return data.size
                }
                JlUbootClient.CMD_JUMP_TO_MEMORY -> {
                    val addr = JieLiCrypto.u32Be(cdb, 2).toInt()
                    val arg = JieLiCrypto.u16Be(cdb, 6)
                    assertEquals(JlUbootClient.BR23_LOADER_ADDR, addr)
                    assertEquals(JlUbootClient.BR23_LOADER_ARG_SPI_NOR, arg)
                    loaderActive = true
                    return fillCmdResp(cmd, dataIn!!)
                }
                JlUbootClient.CMD_GET_ONLINE_DEVICE -> {
                    if (!loaderActive) throw ScsiException("Loader not active")
                    val dst = dataIn!!
                    fillCmdResp(cmd, dst)
                    dst[2] = JlUbootClient.DEV_TYPE_SPI0_NOR.toByte()
                    JieLiCrypto.putU32Le(dst, 4, 0x00EF4014L)
                    return dst.size
                }
                JlUbootClient.CMD_READ_KEY -> {
                    if (!loaderActive) throw ScsiException("Loader not active")
                    val dst = dataIn!!
                    fillCmdResp(cmd, dst)
                    val encoded = JieLiCrypto.crcCipher(byteArrayOf(0x0F, 0xA8.toByte()))
                    dst[6] = encoded[1]
                    dst[7] = encoded[0]
                    return dst.size
                }
                JlUbootClient.CMD_GET_USB_BUFF_SIZE -> {
                    if (!loaderActive) throw ScsiException("Loader not active")
                    val dst = dataIn!!
                    fillCmdResp(cmd, dst)
                    JieLiCrypto.putU32Be(dst, 2, 4096L)
                    return dst.size
                }
                JlUbootClient.CMD_READ_FLASH -> {
                    if (!loaderActive) throw ScsiException("Loader not active")
                    val addr = JieLiCrypto.u32Be(cdb, 2).toInt()
                    val len = JieLiCrypto.u16Be(cdb, 6)
                    System.arraycopy(flash, addr, dataIn!!, 0, len)
                    return len
                }
                JlUbootClient.CMD_ERASE_FLASH_BLOCK -> {
                    if (!loaderActive) throw ScsiException("Loader not active")
                    val addr = JieLiCrypto.u32Be(cdb, 2).toInt()
                    flash.fill(0xFF.toByte(), addr, addr + 0x10000)
                    erasedRanges.add(addr to 0x10000)
                    return fillCmdResp(cmd, dataIn!!)
                }
                JlUbootClient.CMD_ERASE_FLASH_SECTOR -> {
                    if (!loaderActive) throw ScsiException("Loader not active")
                    val addr = JieLiCrypto.u32Be(cdb, 2).toInt()
                    flash.fill(0xFF.toByte(), addr, addr + 0x1000)
                    erasedRanges.add(addr to 0x1000)
                    return fillCmdResp(cmd, dataIn!!)
                }
                JlUbootClient.CMD_WRITE_FLASH -> {
                    if (!loaderActive) throw ScsiException("Loader not active")
                    val addr = JieLiCrypto.u32Be(cdb, 2).toInt()
                    val data = dataOut!!
                    for (i in data.indices) {
                        // Simulate NOR Flash AND-programming semantics
                        flash[addr + i] = (flash[addr + i].toInt() and data[i].toInt()).toByte()
                    }
                    return data.size
                }
                JlUbootClient.CMD_RUN_APP -> {
                    resetCount++
                    throw ScsiException("Simulated USB disconnect on reset")
                }
                else -> throw ScsiException("Unexpected SCSI cmd 0x%04x".format(cmd))
            }
        }

        private fun fillCmdResp(cmd: Int, dst: ByteArray): Int {
            dst.fill(0)
            JieLiCrypto.putU16Be(dst, 0, cmd)
            return dst.size
        }

        override fun close() {}
    }

    private fun testLoaderBytes(): ByteArray {
        // Use the real locally fetched loader if available (so SHA-256 matches); else pre-activate loader.
        val path = File("../../third_party/jl-uboot-tool/data/loaderblobs/usb/br23loader.bin")
        return if (path.isFile) path.readBytes() else ByteArray(0)
    }

    private fun makeFlash(keyMacByte: Byte): ByteArray {
        val flash = ByteArray(ChituImage.FLASH_SIZE) { 0xFF.toByte() }
        for (i in 0 until 64) {
            flash[ChituImage.KEY_MAC_ADDR + i] = ((keyMacByte.toInt() + i) and 0xFF).toByte()
        }
        return flash
    }

    @Test
    fun testNormalizePromotesBankAToBankBAndWritesCfwToBankA() {
        val loader = testLoaderBytes()
        val flash = makeFlash(0x42)
        val stockBankA = JieLiCryptoAndImageTest.buildSyntheticBankImage(seed = 11, seq = 1)
        val cfwBootBankB = JieLiCryptoAndImageTest.buildSyntheticBankImage(seed = 99, seq = 2)
        val targetCfw = ChituImage.parseAndVerifyImage(
            JieLiCryptoAndImageTest.buildSyntheticBankImage(seed = 99, seq = 3),
            "cfw_bankA.bin",
        )
        System.arraycopy(stockBankA, 0, flash, ChituImage.BANK_A_ADDR, stockBankA.size)
        System.arraycopy(cfwBootBankB, 0, flash, ChituImage.BANK_B_ADDR, cfwBootBankB.size)

        val sim = SimulatedBr23Transport(flash, loaderActive = loader.isEmpty())
        var savedBackup: ByteArray? = null
        val res = JlUbootClient(sim).use { client ->
            FlashSafeEngine.normalize(
                client = client,
                loaderBytes = loader,
                targetImage = targetCfw,
                saveBackup = { savedBackup = it.copyOf() },
            )
        }

        assertTrue(res.bankBPromoted)
        if (loader.isNotEmpty()) {
            // Regression guard: INQUIRY must be followed directly by CMD_WRITE_MEMORY (never CMD_GET_ONLINE_DEVICE first!)
            assertEquals(0x12, sim.commandHistory[0])
            assertEquals(JlUbootClient.CMD_WRITE_MEMORY, sim.commandHistory[1])
        }
        assertEquals(1, res.backupInfo.bankBSeq)
        assertEquals(3, res.bankASeq)
        assertEquals(1, sim.resetCount)
        assertNotNull(savedBackup)

        // Verify live Bank B now holds original stock image with seq=1
        val liveB = ChituImage.validateBankBBytes(
            sim.flash.copyOfRange(ChituImage.BANK_B_ADDR, ChituImage.BANK_B_END_LIMIT)
        )
        assertEquals(1, liveB.seq)
        assertEquals(JieLiCrypto.crc16Jl(stockBankA.copyOfRange(32, stockBankA.size)), liveB.crc)

        // Verify live Bank A holds target CFW with seq=3
        val liveA = ChituImage.parseValidFe7fSlot(
            sim.flash.copyOfRange(ChituImage.BANK_A_ADDR, ChituImage.BANK_B_ADDR),
            ChituImage.BANK_B_ADDR - ChituImage.BANK_A_ADDR,
        )
        assertNotNull(liveA)
        assertEquals(3, liveA!!.seq)
        assertEquals(targetCfw.encCrc16, liveA.crc)
    }

    @Test
    fun testNormalizeRefusesIfBackupWriteFailsBeforeTouchingBankA() {
        val flash = makeFlash(0x55)
        val stockBankB = JieLiCryptoAndImageTest.buildSyntheticBankImage(seed = 11, seq = 1)
        val oldBankA = JieLiCryptoAndImageTest.buildSyntheticBankImage(seed = 50, seq = 2)
        val targetCfw = ChituImage.parseAndVerifyImage(
            JieLiCryptoAndImageTest.buildSyntheticBankImage(seed = 99, seq = 3),
            "cfw_bankA.bin",
        )
        System.arraycopy(oldBankA, 0, flash, ChituImage.BANK_A_ADDR, oldBankA.size)
        System.arraycopy(stockBankB, 0, flash, ChituImage.BANK_B_ADDR, stockBankB.size)
        val beforeA = flash.copyOfRange(ChituImage.BANK_A_ADDR, ChituImage.BANK_B_ADDR)

        val sim = SimulatedBr23Transport(flash, loaderActive = true)
        var failed = false
        try {
            JlUbootClient(sim).use { client ->
                FlashSafeEngine.normalize(
                    client = client,
                    loaderBytes = ByteArray(0),
                    targetImage = targetCfw,
                    saveBackup = { throw IllegalStateException("Disk full") },
                )
            }
        } catch (_: IllegalStateException) {
            failed = true
        }
        assertTrue(failed)
        assertEquals(0, sim.resetCount)
        assertArrayEquals(beforeA, sim.flash.copyOfRange(ChituImage.BANK_A_ADDR, ChituImage.BANK_B_ADDR))
    }

    @Test
    fun testFlashBankARejectsMismatchedKeyMacAndSucceedsWhenMatched() {
        val flash = makeFlash(0x77)
        val stockBankB = JieLiCryptoAndImageTest.buildSyntheticBankImage(seed = 11, seq = 1)
        System.arraycopy(stockBankB, 0, flash, ChituImage.BANK_B_ADDR, stockBankB.size)

        val wrongBackup = flash.copyOf()
        wrongBackup[ChituImage.KEY_MAC_ADDR] = 0x99.toByte()

        val targetCfw = ChituImage.parseAndVerifyImage(
            JieLiCryptoAndImageTest.buildSyntheticBankImage(seed = 88, seq = 3),
            "cfw_bankA.bin",
        )

        val sim = SimulatedBr23Transport(flash, loaderActive = true)
        var rejected = false
        try {
            JlUbootClient(sim).use { client ->
                FlashSafeEngine.flashBankA(client, ByteArray(0), wrongBackup, targetCfw)
            }
        } catch (_: IllegalStateException) {
            rejected = true
        }
        assertTrue(rejected)
        assertTrue(sim.erasedRanges.isEmpty())

        // Now with matching backup -> succeeds and preserves Bank B & key_mac
        val goodBackup = flash.copyOf()
        val beforeB = flash.copyOfRange(ChituImage.BANK_B_ADDR, ChituImage.BANK_B_END_LIMIT)
        val res = JlUbootClient(sim).use { client ->
            FlashSafeEngine.flashBankA(client, ByteArray(0), goodBackup, targetCfw)
        }
        assertEquals(3, res.bankASeq)
        assertEquals(1, sim.resetCount)
        assertArrayEquals(beforeB, sim.flash.copyOfRange(ChituImage.BANK_B_ADDR, ChituImage.BANK_B_END_LIMIT))
    }

    @Test
    fun testRollbackErasesOnlyBankASelectorSectorAndRefusesCorruptBankB() {
        val flash = makeFlash(0x21)
        val stockBankB = JieLiCryptoAndImageTest.buildSyntheticBankImage(seed = 11, seq = 1)
        val cfwBankA = JieLiCryptoAndImageTest.buildSyntheticBankImage(seed = 77, seq = 3)
        System.arraycopy(cfwBankA, 0, flash, ChituImage.BANK_A_ADDR, cfwBankA.size)
        System.arraycopy(stockBankB, 0, flash, ChituImage.BANK_B_ADDR, stockBankB.size)
        val beforeB = flash.copyOfRange(ChituImage.BANK_B_ADDR, ChituImage.BANK_B_END_LIMIT)

        val sim = SimulatedBr23Transport(flash, loaderActive = true)
        JlUbootClient(sim).use { client ->
            FlashSafeEngine.rollbackToBankB(client, ByteArray(0))
        }
        assertEquals(listOf(ChituImage.BANK_A_ADDR to 0x1000), sim.erasedRanges)
        assertEquals(1, sim.resetCount)
        assertNull(
            ChituImage.parseValidFe7fSlot(
                sim.flash.copyOfRange(ChituImage.BANK_A_ADDR, ChituImage.BANK_B_ADDR),
                ChituImage.BANK_B_ADDR - ChituImage.BANK_A_ADDR,
            )
        )
        assertArrayEquals(beforeB, sim.flash.copyOfRange(ChituImage.BANK_B_ADDR, ChituImage.BANK_B_END_LIMIT))

        // Corrupt Bank B -> rollback must refuse and erase nothing!
        sim.flash[ChituImage.BANK_B_ADDR + 100] = (sim.flash[ChituImage.BANK_B_ADDR + 100].toInt() xor 0xFF).toByte()
        sim.erasedRanges.clear()
        var refused = false
        try {
            JlUbootClient(sim).use { client ->
                FlashSafeEngine.rollbackToBankB(client, ByteArray(0))
            }
        } catch (_: IllegalArgumentException) {
            refused = true
        }
        assertTrue(refused)
        assertTrue(sim.erasedRanges.isEmpty())
    }

    @Test
    fun testNormalizeWithoutTargetImageReusesOnboardStep1Cfw() {
        val flash = makeFlash(0x33)
        val stockBankA = JieLiCryptoAndImageTest.buildSyntheticBankImage(seed = 11, seq = 1, withCfwBanner = false)
        val cfwBootBankB = JieLiCryptoAndImageTest.buildSyntheticBankImage(seed = 99, seq = 2, withCfwBanner = true)
        System.arraycopy(stockBankA, 0, flash, ChituImage.BANK_A_ADDR, stockBankA.size)
        System.arraycopy(cfwBootBankB, 0, flash, ChituImage.BANK_B_ADDR, cfwBootBankB.size)

        val sim = SimulatedBr23Transport(flash, loaderActive = true)
        var savedBackup: ByteArray? = null
        val res = JlUbootClient(sim).use { client ->
            FlashSafeEngine.normalize(
                client = client,
                loaderBytes = ByteArray(0),
                targetImage = null,
                saveBackup = { savedBackup = it.copyOf() },
            )
        }

        assertTrue(res.bankBPromoted)
        assertTrue(res.bankAWritten)
        assertTrue(res.usedOnboardCfw)
        assertEquals(3, res.bankASeq)
        assertEquals(1, res.backupInfo.bankBSeq)
        assertNotNull(savedBackup)

        val liveA = ChituImage.parseValidFe7fSlot(
            sim.flash.copyOfRange(ChituImage.BANK_A_ADDR, ChituImage.BANK_B_ADDR),
            ChituImage.BANK_B_ADDR - ChituImage.BANK_A_ADDR,
        )
        val liveB = ChituImage.validateBankBBytes(
            sim.flash.copyOfRange(ChituImage.BANK_B_ADDR, ChituImage.BANK_B_END_LIMIT)
        )
        assertNotNull(liveA)
        assertTrue(liveA!!.isCfw)
        assertFalse(liveB.isCfw)
        assertEquals(JieLiCrypto.crc16Jl(cfwBootBankB.copyOfRange(32, cfwBootBankB.size)), liveA.crc)
        assertEquals(JieLiCrypto.crc16Jl(stockBankA.copyOfRange(32, stockBankA.size)), liveB.crc)
    }

    @Test
    fun testNormalizeWithoutTargetImageSkipsWritesWhenAlreadyCanonical() {
        val flash = makeFlash(0x44)
        val stockBankB = JieLiCryptoAndImageTest.buildSyntheticBankImage(seed = 11, seq = 2, withCfwBanner = false)
        val cfwBankA = JieLiCryptoAndImageTest.buildSyntheticBankImage(seed = 99, seq = 3, withCfwBanner = true)
        System.arraycopy(cfwBankA, 0, flash, ChituImage.BANK_A_ADDR, cfwBankA.size)
        System.arraycopy(stockBankB, 0, flash, ChituImage.BANK_B_ADDR, stockBankB.size)

        val sim = SimulatedBr23Transport(flash, loaderActive = true)
        var savedBackup: ByteArray? = null
        val res = JlUbootClient(sim).use { client ->
            FlashSafeEngine.normalize(
                client = client,
                loaderBytes = ByteArray(0),
                targetImage = null,
                saveBackup = { savedBackup = it.copyOf() },
            )
        }

        assertFalse(res.bankBPromoted)
        assertFalse(res.bankAWritten)
        assertTrue(res.usedOnboardCfw)
        assertTrue(sim.erasedRanges.isEmpty())
        assertEquals(1, sim.resetCount)
        assertNotNull(savedBackup)
    }

    @Test
    fun testNormalizeWithoutTargetImageRejectsStockOnlyController() {
        val flash = makeFlash(0x66)
        val stockOldB = JieLiCryptoAndImageTest.buildSyntheticBankImage(seed = 10, seq = 1, withCfwBanner = false)
        val stockNewA = JieLiCryptoAndImageTest.buildSyntheticBankImage(seed = 11, seq = 2, withCfwBanner = false)
        System.arraycopy(stockNewA, 0, flash, ChituImage.BANK_A_ADDR, stockNewA.size)
        System.arraycopy(stockOldB, 0, flash, ChituImage.BANK_B_ADDR, stockOldB.size)

        val sim = SimulatedBr23Transport(flash, loaderActive = true)
        var rejected = false
        try {
            JlUbootClient(sim).use { client ->
                FlashSafeEngine.normalize(client, ByteArray(0), null, saveBackup = {})
            }
        } catch (_: IllegalStateException) {
            rejected = true
        }
        assertTrue(rejected)
        assertTrue(sim.erasedRanges.isEmpty())
    }

    @Test
    fun testLoaderSha256Constant() {
        val loader = testLoaderBytes()
        if (loader.isNotEmpty()) {
            Br23LoaderManager.verifyLoaderBytes(loader)
            assertEquals(Br23LoaderManager.EXPECTED_SIZE, loader.size)
            assertFalse(JieLiCrypto.sha256Hex(loader).isEmpty())
        }
    }
}
