package com.ms.simplesketch

import android.content.Context
import androidx.core.graphics.ColorUtils

/**
 * Çizim zemini paleti (Ayarlar). Serbest renk seçici YOK (kullanıcı kararı 2026-12-22): orta tonda hiçbir çizgi rengi
 * okunmuyor. Koyular bugünkü lacivertten parlak olmamalı; açıklarda çizgiler çekirdekte koyulaştırılır (CanvasTheme.h).
 */
enum class CanvasBackground(val id: String, val nameRes: Int, val color: Int) {
    NAVY("navy", R.string.background_navy, 0xFF1A334D.toInt()),
    BLACK("black", R.string.background_black, 0xFF000000.toInt()),
    CHARCOAL("charcoal", R.string.background_charcoal, 0xFF1E1E1E.toInt()),
    SLATE("slate", R.string.background_slate, 0xFF26323A.toInt()),
    FOREST("forest", R.string.background_forest, 0xFF0F2E22.toInt()),
    PLUM("plum", R.string.background_plum, 0xFF2A1A3A.toInt()),
    WHITE("white", R.string.background_white, 0xFFFFFFFF.toInt()),
    LIGHT_GRAY("light_gray", R.string.background_light_gray, 0xFFECEFF1.toInt()),
    CREAM("cream", R.string.background_cream, 0xFFFFF8E1.toInt()),
    LIGHT_BLUE("light_blue", R.string.background_light_blue, 0xFFE3F2FD.toInt()),
    MINT("mint", R.string.background_mint, 0xFFE0F2E5.toInt()),
    SAND("sand", R.string.background_sand, 0xFFF0E4CC.toInt());

    val isLight get() = ColorUtils.calculateLuminance(color) > 0.4

    companion object {
        private const val PREFS = "SimpleSketchPrefs"
        private const val KEY = "canvas_background"

        fun current(context: Context): CanvasBackground {
            val id = context.getSharedPreferences(PREFS, Context.MODE_PRIVATE).getString(KEY, null)
            return entries.firstOrNull { it.id == id } ?: NAVY
        }

        fun save(context: Context, background: CanvasBackground) =
            context.getSharedPreferences(PREFS, Context.MODE_PRIVATE).edit().putString(KEY, background.id).apply()
    }
}
