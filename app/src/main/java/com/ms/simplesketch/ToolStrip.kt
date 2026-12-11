package com.ms.simplesketch

import android.content.Context
import android.util.AttributeSet
import android.widget.HorizontalScrollView
import android.widget.LinearLayout

/**
 * Alt bardaki araç panellerinin (Çizim, Düzenleme, Kısıtlamalar, Boyutlar) ortak şeridi.
 *
 * STANDART (kullanıcı isteği 2026-10-08): her ikon yuvası en az [MIN_SLOT_DP] genişliğinde.
 * Bu, Android'in önerdiği 48dp'lik en küçük dokunma hedefi + 8dp boşluk; dp yoğunluktan
 * bağımsız olduğu için her telefonda fiziksel olarak aynı boyut (~9 mm hedef). Eskiden
 * ikonlar ekran genişliğine EŞİT bölünüyordu — 17 ikonlu Kısıtlamalar panelinde 360dp'lik
 * bir telefonda ikon başına ~21dp kalıyor, yanlış ikona basılıyordu.
 *
 * - Sığıyorsa yuvalar ekranı eşit paylaşır (eski görünüm).
 * - Sığmıyorsa yuvalar en az [MIN_SLOT_DP] olur ve şerit yana kaydırılır; sağ kenarda
 *   her zaman yarım bir ikon görünür ki devamı olduğu belli olsun.
 *
 * Şeridin TEK çocuğu ikonların durduğu yatay LinearLayout'tur ([row]); XML'de de öyle
 * yazılmalı. Çocuk genişlikleri burada verilir — çocuklara weight/genişlik yazmak gereksiz.
 */
class ToolStrip @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null
) : HorizontalScrollView(context, attrs) {

    val row: LinearLayout
        get() = getChildAt(0) as LinearLayout

    private val minSlotPx = (MIN_SLOT_DP * resources.displayMetrics.density).toInt()

    init {
        isHorizontalScrollBarEnabled = false
        isHorizontalFadingEdgeEnabled = true
        setFadingEdgeLength((FADE_DP * resources.displayMetrics.density).toInt())
        isFillViewport = true
    }

    override fun onMeasure(widthMeasureSpec: Int, heightMeasureSpec: Int) {
        val available = MeasureSpec.getSize(widthMeasureSpec) - paddingLeft - paddingRight
        val slots = (0 until row.childCount).map { row.getChildAt(it) }.filter { it.visibility != GONE }
        if (available > 0 && slots.isNotEmpty()) {
            val slot = if (slots.size * minSlotPx <= available) {
                available / slots.size
            } else {
                // Sığmıyor: sağ kenarda YARIM bir ikon görünsün ki kaydırılabildiği belli
                // olsun (siyah zeminde solma tek başına fark edilmiyor — emülatörde
                // görüldü). fit = tam sığan yuva sayısı; available/(fit - 0.5) her zaman
                // available/fit'ten, dolayısıyla minSlotPx'ten büyük.
                val fit = available / minSlotPx
                if (fit >= 1) (available / (fit - 0.5f)).toInt() else minSlotPx
            }
            for (child in slots) {
                val lp = child.layoutParams as LinearLayout.LayoutParams
                // setLayoutParams DEĞİL: ölçüm zaten sürüyor, yeni bir layout istemeye gerek yok.
                lp.width = slot
                lp.weight = 0f
            }
        }
        super.onMeasure(widthMeasureSpec, heightMeasureSpec)
    }

    companion object {
        /** İkon yuvası en küçük genişliği: 48dp dokunma hedefi + 8dp boşluk. */
        const val MIN_SLOT_DP = 56
        private const val FADE_DP = 32
    }
}
