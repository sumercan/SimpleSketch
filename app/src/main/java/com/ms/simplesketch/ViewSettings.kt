package com.ms.simplesketch

import android.content.Context

/** Kalıcı görünüm ve çizim ayarları. Hem Ayarlar hem tuvaldeki Görünüm kartı AYNI değeri okuyup yazar. */
object ViewSettings {
    private const val PREFS = "SimpleSketchPrefs"      // ProjectStore ile aynı dosya
    private const val KEY_RULER = "ruler_enabled"
    private const val KEY_GRID = "grid_enabled"
    private const val KEY_FINGER = "finger_mode"
    private const val KEY_SIZE_BAR = "size_bar"
    private const val KEY_CONSTRAINTS = "constraint_view"

    private fun prefs(context: Context) = context.getSharedPreferences(PREFS, Context.MODE_PRIVATE)

    fun ruler(context: Context) = prefs(context).getBoolean(KEY_RULER, true)
    fun setRuler(context: Context, on: Boolean) = prefs(context).edit().putBoolean(KEY_RULER, on).apply()

    /** Izgara açıkken çizilen noktalar ızgaraya da yapışır (tek anahtar). */
    fun grid(context: Context) = prefs(context).getBoolean(KEY_GRID, false)
    fun setGrid(context: Context, on: Boolean) = prefs(context).edit().putBoolean(KEY_GRID, on).apply()

    /** Parmak modu ([FingerAim]); false = kalem modu: çizim ucun değdiği yerden, bas-sürükle-kaldır. */
    fun fingerMode(context: Context) = prefs(context).getBoolean(KEY_FINGER, true)
    fun setFingerMode(context: Context, on: Boolean) = prefs(context).edit().putBoolean(KEY_FINGER, on).apply()

    /** Çizerken ölçü ver ([DrawnSizeBar]); varsayılan açık (kullanıcı kararı 2026-12-26). */
    fun sizeBar(context: Context) = prefs(context).getBoolean(KEY_SIZE_BAR, true)
    fun setSizeBar(context: Context, on: Boolean) = prefs(context).edit().putBoolean(KEY_SIZE_BAR, on).apply()

    /** Kısıt ve ölçülerin AÇILIŞTAKİ görünümü; çizerken düğmeyle değiştirmek bunu değiştirmez. */
    internal fun constraintView(context: Context) =
        ConstraintView.entries.getOrElse(prefs(context).getInt(KEY_CONSTRAINTS, 0)) { ConstraintView.AUTO }
    internal fun setConstraintView(context: Context, view: ConstraintView) = prefs(context).edit().putInt(KEY_CONSTRAINTS, view.ordinal).apply()
}

/** Kısıt ve ölçü simgeleri (native constraint_view::Mode, aynı sıra). Düğme bu sırayla döner. */
internal enum class ConstraintView(val nameRes: Int, val noteRes: Int, val icon: Int) {
    AUTO(R.string.constraints_auto, R.string.constraints_auto_note, R.drawable.ic_constraints_auto),
    HIDE_ALL(R.string.constraints_hide_all, R.string.constraints_hide_all_note, R.drawable.ic_constraints_hidden),
    SHOW_ALL(R.string.constraints_show_all, R.string.constraints_show_all_note, R.drawable.ic_show_constraints),
    /** Yalnız tek tek gizlenenler gizli; düğmeyle seçilmez, listedeki göz geçirir. Alıştırmalar da bunu kullanır. */
    CUSTOM(R.string.constraints_custom, R.string.constraints_custom, R.drawable.ic_show_constraints);

    val next get() = when (this) { AUTO -> HIDE_ALL; HIDE_ALL -> SHOW_ALL; else -> AUTO }
}
