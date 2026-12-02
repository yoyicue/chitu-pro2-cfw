// SPDX-License-Identifier: GPL-3.0-or-later
package dev.chitu.flasher.core

import java.util.Locale

/**
 * Lightweight JVM-safe localization helper for pure-Kotlin core, BLE, and USB protocol engines.
 * Synchronized with the active Android resource locale by MainActivity.
 */
object L10n {
    @Volatile
    var isChinese: Boolean = Locale.getDefault().language.equals("zh", ignoreCase = true)

    fun t(en: String, zh: String): String = if (isChinese) zh else en
}
