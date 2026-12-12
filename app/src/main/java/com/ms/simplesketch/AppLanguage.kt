package com.ms.simplesketch

import android.app.Activity
import android.content.Context
import androidx.appcompat.app.AppCompatDelegate
import androidx.core.os.LocaleListCompat

/**
 * Arayüz dili (2026-12-12). Varsayılan: sistem dili — Türkçe sistemde Türkçe, başka her
 * sistemde İngilizce (values/ İngilizce, values-tr/ Türkçe). Açılış ekranındaki küre
 * düğmesiyle uygulama içinden de seçilir; seçim AppCompat'in uygulama dili olarak saklanır
 * (Android 13+ sistem, altında manifestteki AppLocalesMetadataHolderService).
 *
 * Çekirdek (C++) metinleri ayrı bir bayrakla seçilir: [syncNative] etkinliğin GERÇEKTE
 * kullandığı dili bildirir, böylece Kotlin ve çekirdek metinleri hep aynı dilde olur.
 */
object AppLanguage {
    private val options = listOf(
        "" to R.string.language_system,     // boş = sistem dili
        "en" to R.string.language_english,
        "tr" to R.string.language_turkish,
    )

    /** Etkinliğin kaynaklarının dili: "tr" ya da "en" (values-tr yoksa İngilizce kullanılır). */
    fun uiCode(context: Context): String =
        if (context.resources.configuration.locales[0].language == "tr") "tr" else "en"

    fun syncNative(context: Context, nativeLib: NativeLib) = nativeLib.setLanguage(uiCode(context))

    fun showPicker(activity: Activity) {
        val current = AppCompatDelegate.getApplicationLocales().let { if (it.isEmpty) "" else it[0]?.language ?: "" }
        val labels = options.map { activity.getString(it.second) }.toTypedArray()
        val checked = options.indexOfFirst { it.first == current }.coerceAtLeast(0)
        SketchDialogs.builder(activity)
            .setTitle(R.string.language)
            .setSingleChoiceItems(labels, checked) { dialog, which ->
                dialog.dismiss()
                val code = options[which].first
                if (code == current) return@setSingleChoiceItems
                // Etkinlikler yeniden kurulur (açılış ekranı: kaybolacak durum yok).
                AppCompatDelegate.setApplicationLocales(
                    if (code.isEmpty()) LocaleListCompat.getEmptyLocaleList()
                    else LocaleListCompat.forLanguageTags(code))
            }
            .setNegativeButton(R.string.action_cancel, null)
            .show()
    }
}
