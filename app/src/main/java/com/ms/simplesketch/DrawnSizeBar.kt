package com.ms.simplesketch

import android.view.Gravity
import android.view.View
import android.widget.LinearLayout
import android.widget.TextView
import java.math.BigDecimal
import java.math.RoundingMode

/**
 * Az önce çizilen şeklin ölçüleri (2026-12-26, kullanıcı kararı: pencere kendiliğinden AÇILMAZ, çizimi yavaşlatır). Çizgi, daire ya da dikdörtgen
 * bitince alt şeridin üstünde belirir; sayıya dokununca bildik değer penceresi açılır. Dokunulmazsa hiçbir şey eklenmez, sıradaki
 * şekil çizilir. Verilmiş ölçü yeşildir. Parmak modunda ilk nokta konunca aynı yerde onun X / Y'si durur: yazılan koordinat,
 * şekil bitince Sabit Nokta olur; Nokta aracında çizilen noktanın kendi yeridir (bir uca ya da eksene yapışan noktada çıkmaz). Kaynak: GLESRenderer::getDrawnSizes; araç bırakılınca ya da değişince kaybolur.
 */
internal class DrawnSizeBar(private val bar: LinearLayout, private val onPickPoint: () -> Unit, private val onPick: (index: Int) -> Unit) {
    /** Ayarlar → Çizim → Çizerken ölçü ver; alıştırmalarda yalnız [FirstDrawingTutorial] açar. */
    var allowed = false
        set(value) { if (field != value) { field = value; render() } }

    private val ctx = bar.context
    private val dp = ctx.resources.displayMetrics.density
    private class Field(val root: View, val label: TextView, val value: TextView)
    private val fields = List(2) { newField(it) }
    private val pending = DoubleArray(SIZE)     // GL iş parçacığı yazar ([pending] kilidiyle)
    private val shown = DoubleArray(SIZE)
    private val refresh = Runnable { synchronized(pending) { pending.copyInto(shown) }; render() }

    /** GL iş parçacığı, her kareden sonra; [0] tür (0 = yok), sonra her ölçü için değer ve verilmiş mi. */
    fun update(state: DoubleArray) {
        synchronized(pending) {
            if (state.contentEquals(pending)) return
            state.copyInto(pending)
        }
        bar.removeCallbacks(refresh)
        bar.post(refresh)
    }

    /** Alıştırma: görünen ölçünün düğmesi (dikdörtgende 0 En, 1 Boy); şerit o an ölçü göstermiyorsa null. */
    fun sizeField(index: Int): View? =
        fields[index].root.takeIf { bar.visibility == View.VISIBLE && shown[0].toInt() in LINE..RECT && it.visibility == View.VISIBLE }
    val fieldViews: List<View> get() = fields.map { it.root }

    private fun render() {
        val labels = when (shown[0].toInt()) {
            LINE -> listOf(ctx.getString(R.string.size_length))
            CIRCLE -> listOf(ctx.getString(R.string.size_radius))
            RECT -> listOf(ctx.getString(R.string.size_width), ctx.getString(R.string.size_height))
            POINT -> listOf("X", "Y")
            else -> emptyList()
        }
        bar.visibility = if (allowed && labels.isNotEmpty()) View.VISIBLE else View.GONE
        fields.forEachIndexed { i, f ->
            f.root.visibility = if (i < labels.size) View.VISIBLE else View.GONE
            if (i >= labels.size) return@forEachIndexed
            val given = shown[2 + 2 * i] != 0.0
            f.label.text = labels[i]
            f.value.text = BigDecimal(shown[1 + 2 * i]).setScale(3, RoundingMode.HALF_UP).stripTrailingZeros().toPlainString()
            f.value.setTextColor(ctx.getColor(if (given) R.color.sketch_success else R.color.sketch_accent))
            f.root.contentDescription = "${f.label.text} ${f.value.text}"
        }
    }

    private fun newField(index: Int): Field {
        fun text(size: Float, color: Int) = TextView(ctx).apply { textSize = size; setTextColor(ctx.getColor(color)); maxLines = 1 }
        val label = text(12f, R.color.sketch_text_muted)
        val value = text(18f, R.color.sketch_accent)
        val root = LinearLayout(ctx).apply {
            orientation = LinearLayout.VERTICAL
            gravity = Gravity.CENTER_VERTICAL
            minimumWidth = (72 * dp).toInt()
            setPadding((14 * dp).toInt(), 0, (14 * dp).toInt(), 0)
            setBackgroundResource(android.util.TypedValue().also { ctx.theme.resolveAttribute(android.R.attr.selectableItemBackground, it, true) }.resourceId)
            addView(label); addView(value)
            setOnClickListener { if (shown[0].toInt() == POINT) onPickPoint() else onPick(index) }
        }
        bar.addView(root, LinearLayout.LayoutParams(LinearLayout.LayoutParams.WRAP_CONTENT, LinearLayout.LayoutParams.MATCH_PARENT))
        return Field(root, label, value)
    }

    companion object {
        const val SIZE = 5
        private const val LINE = 1; private const val CIRCLE = 2; private const val RECT = 3; private const val POINT = 4
    }
}
