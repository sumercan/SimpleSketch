package com.ms.simplesketch

import android.view.Gravity
import android.view.HapticFeedbackConstants
import android.view.View
import android.widget.ImageView
import android.widget.LinearLayout
import android.widget.PopupWindow
import android.widget.TextView

/**
 * Boş tuvale BASILI TUTUNCA açılan küçük menü (1.2.0, kullanıcı isteği 2026-12-17; eskiden ≡ menüsündeydi):
 * Geri Al, İleri Al ve Seç (artıyla seçme, 2026-12-23; silme seçilinin yanındaki çöp kutusunda: [SelectionButtons]).
 * Geri / İleri menüyü KAPATMAZ (art arda basılabilsin).
 * Dışarı dokunmak ya da geri tuşu kapatır; o dokunuş tuvale geçmez.
 */
internal object EditPopup {
    /** [state]: NativeLib.getEditState; [run] komutu çalıştırır, bitince verilen işlevi arayüz iş parçacığında çağırır. */
    fun show(anchor: View, x: Float, y: Float, canSelect: Boolean, state: () -> Int, run: (command: Int, done: () -> Unit) -> Unit): PopupWindow {
        val ctx = anchor.context
        val dp = ctx.resources.displayMetrics.density
        fun px(v: Int) = (v * dp).toInt()
        val row = LinearLayout(ctx).apply {
            setBackgroundResource(R.drawable.bg_view_card)
            clipToOutline = true
        }
        val popup = PopupWindow(row, LinearLayout.LayoutParams.WRAP_CONTENT, LinearLayout.LayoutParams.WRAP_CONTENT, true)
        popup.elevation = 8 * dp
        popup.animationStyle = android.R.style.Animation_Dialog

        fun button(icon: Int, name: Int, color: Int): LinearLayout = LinearLayout(ctx).apply {
            orientation = LinearLayout.VERTICAL
            gravity = Gravity.CENTER
            minimumWidth = px(76)
            setPadding(px(10), 0, px(10), 0)
            setBackgroundResource(R.drawable.bg_view_row)
            contentDescription = ctx.getString(name)
            addView(ImageView(ctx).apply { setImageResource(icon); setColorFilter(ctx.getColor(color)) },
                LinearLayout.LayoutParams(px(24), px(24)))
            addView(TextView(ctx).apply {
                setText(name); textSize = 12f; setTextColor(ctx.getColor(color)); setPadding(0, px(4), 0, 0)
                setSingleLine()
            }, LinearLayout.LayoutParams(LinearLayout.LayoutParams.WRAP_CONTENT, LinearLayout.LayoutParams.WRAP_CONTENT))
            row.addView(this, LinearLayout.LayoutParams(LinearLayout.LayoutParams.WRAP_CONTENT, px(64)))
        }
        val undo = button(R.drawable.ic_undo, R.string.menu_undo, R.color.sketch_text)
        val redo = button(R.drawable.ic_redo, R.string.menu_redo, R.color.sketch_text)
        val select = button(R.drawable.ic_select, R.string.menu_select, R.color.sketch_text)
        fun refresh() {
            val s = state()
            undo.isEnabled = s and 1 != 0; redo.isEnabled = s and 2 != 0
            for (b in listOf(undo, redo)) b.alpha = if (b.isEnabled) 1f else 0.35f
        }
        refresh()
        undo.setOnClickListener { run(R.string.menu_undo, ::refresh) }
        redo.setOnClickListener { run(R.string.menu_redo, ::refresh) }
        select.visibility = if (canSelect) View.VISIBLE else View.GONE
        select.setOnClickListener { popup.dismiss(); run(R.string.menu_select) {} }

        // Parmağın üstünde, ortalı; ekran kenarından taşmaz. Üstte yer yoksa altına.
        row.measure(View.MeasureSpec.UNSPECIFIED, View.MeasureSpec.UNSPECIFIED)
        val w = row.measuredWidth; val h = row.measuredHeight
        val loc = IntArray(2).also(anchor::getLocationInWindow)
        val m = px(8)
        val left = (loc[0] + x.toInt() - w / 2).coerceIn(loc[0] + m, maxOf(loc[0] + m, loc[0] + anchor.width - w - m))
        val above = loc[1] + y.toInt() - h - px(28)
        val top = if (above >= loc[1] + m) above else loc[1] + y.toInt() + px(28)
        anchor.performHapticFeedback(HapticFeedbackConstants.LONG_PRESS)
        popup.showAtLocation(anchor, Gravity.NO_GRAVITY, left, top)
        return popup
    }
}
