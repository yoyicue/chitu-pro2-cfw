// SPDX-License-Identifier: GPL-3.0-or-later
package dev.chitu.flasher.usb

import android.content.Context
import dev.chitu.flasher.core.JieLiCrypto
import dev.chitu.flasher.core.L10n
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.withContext
import java.io.File
import java.net.HttpURLConnection
import java.net.URL

/**
 * Manages the 11,264-byte BR23 USB Flash loader binary strictly pinned by SHA-256 so the
 * source repository remains 100% clean-room GPL-3.0-or-later with zero bundled third-party blobs.
 *
 * Lookup order:
 *   1. Cached copy in app-private storage (verified against pinned SHA-256)
 *   2. Optional locally-staged build asset (`-PbundleBr23Loader=true`, verified against pinned SHA-256)
 *   3. One-time HTTPS fetch from pinned upstream commit of kagaimiq/jl-uboot-tool (verified by SHA-256)
 *   4. Manual import via Android Storage Access Framework (verified by SHA-256)
 */
class Br23LoaderManager(private val context: Context) {

    companion object {
        const val EXPECTED_SIZE = 11_264
        const val EXPECTED_SHA256 =
            "7384429e33ee1f340fbffe46aa928a0099c163e1374a40f6f9f27468a6f16ddf"
        const val UPSTREAM_COMMIT = "adb3f18889e88ac512ce0a3c4d8cc3d3cb30696a"
        const val UPSTREAM_URL =
            "https://raw.githubusercontent.com/kagaimiq/jl-uboot-tool/$UPSTREAM_COMMIT/data/loaderblobs/usb/br23loader.bin"

        private const val ASSET_PATH = "loaders/br23loader.bin"

        fun verifyLoaderBytes(bytes: ByteArray) {
            if (bytes.size != EXPECTED_SIZE) {
                throw IllegalArgumentException(
                    L10n.t(
                        "br23loader.bin size mismatch (${bytes.size} B != expected $EXPECTED_SIZE B)",
                        "br23loader.bin 大小不匹配 (${bytes.size} B != 期望 $EXPECTED_SIZE B)",
                    )
                )
            }
            val sha = JieLiCrypto.sha256Hex(bytes)
            if (sha != EXPECTED_SHA256) {
                throw IllegalArgumentException(
                    L10n.t(
                        "br23loader.bin SHA-256 mismatch: got $sha, expected $EXPECTED_SHA256",
                        "br23loader.bin SHA-256 校验失败: got $sha, expected $EXPECTED_SHA256",
                    )
                )
            }
        }
    }

    private fun cacheFile(): File = File(File(context.filesDir, "loaders"), "br23loader.bin")

    fun isReadyOffline(): Boolean = loadLocalVerifiedOrNull() != null

    fun loadLocalVerifiedOrNull(): ByteArray? {
        val cached = cacheFile()
        if (cached.isFile) {
            val bytes = cached.readBytes()
            if (bytes.size == EXPECTED_SIZE && JieLiCrypto.sha256Hex(bytes) == EXPECTED_SHA256) {
                return bytes
            }
            cached.delete()
        }
        return try {
            val bytes = context.assets.open(ASSET_PATH).use { it.readBytes() }
            verifyLoaderBytes(bytes)
            saveVerifiedToCache(bytes)
            bytes
        } catch (_: Exception) {
            null
        }
    }

    fun importVerifiedLoader(bytes: ByteArray): ByteArray {
        verifyLoaderBytes(bytes)
        saveVerifiedToCache(bytes)
        return bytes
    }

    suspend fun getOrFetchVerifiedLoader(onLog: (String) -> Unit = {}): ByteArray =
        withContext(Dispatchers.IO) {
            loadLocalVerifiedOrNull()?.let {
                onLog(L10n.t("BR23 USB Loader cached locally (SHA-256 verified)", "BR23 USB Loader 本地缓存已就绪 (SHA-256 校验通过)"))
                return@withContext it
            }

            onLog(L10n.t("Fetching BR23 USB Loader once (11 KB, SHA-256 pinned)...", "正在首次联网拉取 BR23 USB Loader (11 KB，严格锁定 SHA-256)..."))
            val conn = (URL(UPSTREAM_URL).openConnection() as HttpURLConnection).apply {
                connectTimeout = 15_000
                readTimeout = 20_000
                requestMethod = "GET"
                setRequestProperty("User-Agent", "chitu-flasher-android/1.0")
            }
            val bytes = try {
                val code = conn.responseCode
                if (code != HttpURLConnection.HTTP_OK) {
                    throw IllegalStateException(
                        L10n.t(
                            "Failed to download br23loader.bin (HTTP $code); use 'Import Loader' offline.",
                            "下载 br23loader.bin 失败 (HTTP $code)，可在「日常维护」点「导入 Loader」离线加载",
                        )
                    )
                }
                conn.inputStream.use { it.readBytes() }
            } finally {
                conn.disconnect()
            }

            verifyLoaderBytes(bytes)
            saveVerifiedToCache(bytes)
            onLog(L10n.t("BR23 USB Loader downloaded & SHA-256 verified (${bytes.size} B)", "BR23 USB Loader 下载并完成 SHA-256 验真 (${bytes.size} B)"))
            bytes
        }

    private fun saveVerifiedToCache(bytes: ByteArray) {
        val dst = cacheFile()
        dst.parentFile?.mkdirs()
        val tmp = File(dst.parentFile, ".br23loader.bin.tmp")
        tmp.writeBytes(bytes)
        if (!tmp.renameTo(dst)) {
            dst.writeBytes(bytes)
            tmp.delete()
        }
    }
}
