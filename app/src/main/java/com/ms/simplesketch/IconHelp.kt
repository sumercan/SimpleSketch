package com.ms.simplesketch

import android.annotation.SuppressLint
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.os.Handler
import android.os.Looper
import android.text.SpannableString
import android.text.Spanned
import android.text.style.StyleSpan
import android.util.TypedValue
import android.view.Gravity
import android.view.MotionEvent
import android.view.View
import android.view.ViewGroup
import android.widget.ImageButton
import android.widget.PopupWindow
import android.widget.TextView
import androidx.core.content.ContextCompat

/**
 * Alt bar ve araç panellerindeki ikonların kısa açıklamaları — ikona UZUN BASINCA
 * ikonun hemen üstünde küçük bir baloncukta gösterilir (kullanıcı isteği 2026-10-08:
 * yeni ya da unutmuş bir kullanıcı ikonun ne işe yaradığını öğrenebilsin). Uzun basma
 * tıklamayı TETİKLEMEZ: yalnızca açıklamayı gösterir, mod değişmez. Baloncuk parmak
 * basılıyken durur, bırakınca [HIDE_AFTER_RELEASE_MS] sonra kaybolur.
 *
 * Neden toast değil: toast ekranın altında alt barın üstüne binip ikonları örtüyordu ve
 * Android 12+ onu iki satırda kesiyor (kullanıcı ikisini karşılaştırıp baloncuğu seçti).
 *
 * Neden Android'in KENDİ tooltip'i (setTooltipText) değil: emülatörde (Android 15)
 * çalıştı ama kullanıcının telefonunda (Samsung, Android 17) hiç çıkmadı — ölçüldü:
 * uzun basma algılanmıyor, parmak kalkınca normal TIKLAMA çalışıyordu. Uzun basmayı
 * kendimiz yakalıyoruz (toast sürümünde o telefonda çalışan yol) ve baloncuğu kendimiz
 * çiziyoruz; böylece her sürümde aynı davranır.
 *
 * Anahtar ikonun `contentDescription`'ı (dile göre değişir; eşleme kaynak kimlikleriyle).
 * Yeni bir ikon eklerken buraya da bir satır ekle; eksikse yalnızca ikonun adı gösterilir. Aynı metin
 * çizim ekranının üstündeki ipucu satırında da durur: dokunuşları SIRASIYLA, parmağın ne zaman
 * kalkacağıyla birlikte yaz (kullanıcı isteği 2026-12-16) ve native davranışla (drawing/tools,
 * ModeDispatcher) karşılaştır.
 */
object IconHelp {

    // İkon adı (contentDescription) → açıklama; ikisi de dile göre değişir, eşleme
    // kaynak kimlikleriyle yapılır (arayüz dili, 2026-12-12).
    private val texts = listOf(
        // Alt bar
        R.string.desc_menu to R.string.help_menu,
        R.string.desc_draw to R.string.help_draw,
        R.string.panel_edit to R.string.help_edit,
        R.string.panel_constraints to R.string.help_constraints,
        R.string.panel_dimensions to R.string.help_dimensions,
        R.string.constraint_list_title to R.string.help_constraint_list,
        R.string.panel_view to R.string.help_view,
        R.string.menu_zoom_fit to R.string.help_zoom_fit,

        // Çizim
        R.string.tool_construction to R.string.help_construction,
        R.string.shape_point to R.string.help_point,
        R.string.shape_line to R.string.help_line,
        R.string.shape_arc to R.string.help_arc,
        R.string.shape_circle to R.string.help_circle,
        R.string.shape_rectangle to R.string.help_rectangle,
        R.string.shape_polyline to R.string.help_polyline,
        R.string.shape_polygon to R.string.help_polygon,
        R.string.shape_ellipse to R.string.help_ellipse,

        // Düzenleme
        R.string.tool_trim to R.string.help_trim,
        R.string.tool_extend to R.string.help_extend,
        R.string.tool_fillet to R.string.help_fillet,
        R.string.tool_chamfer to R.string.help_chamfer,
        R.string.tool_offset to R.string.help_offset,
        R.string.tool_mirror to R.string.help_mirror,
        R.string.tool_array to R.string.help_array,
        R.string.tool_rotate to R.string.help_rotate,
        R.string.tool_scale to R.string.help_scale,
        R.string.tool_box_select to R.string.help_box_select,

        // Kısıtlamalar
        R.string.tool_intersection to R.string.help_intersection,
        R.string.settings_constraints to R.string.help_constraint_view,
        R.string.tool_show_construction to R.string.help_show_construction,
        R.string.tool_snap to R.string.help_snap,
        R.string.tool_grid to R.string.help_grid,
        R.string.tool_ruler to R.string.help_ruler,
        R.string.tool_ortho to R.string.help_ortho,
        R.string.tool_tangent to R.string.help_tangent,
        R.string.tool_horizontal to R.string.help_horizontal,
        R.string.tool_vertical to R.string.help_vertical,
        R.string.tool_parallel to R.string.help_parallel,
        R.string.tool_coincident to R.string.help_coincident,
        R.string.tool_equal_length to R.string.help_equal_length,
        R.string.tool_fixed_point to R.string.help_fixed_point,
        R.string.tool_symmetric to R.string.help_symmetric,
        R.string.tool_delete_constraint to R.string.help_delete_constraint,

        // Boyutlar
        R.string.tool_distance to R.string.help_distance,
        R.string.tool_radius to R.string.help_radius,
        R.string.tool_distance_h to R.string.help_distance_h,
        R.string.tool_distance_v to R.string.help_distance_v,
        R.string.tool_angle to R.string.help_angle,
    )

    /** Parmak modunda ([FingerAim]) farklı kullanılan çizim araçları. */
    private val aimTexts = mapOf(
        R.string.shape_point to R.string.help_point_aim,
        R.string.shape_line to R.string.help_line_aim,
        R.string.shape_arc to R.string.help_arc_aim,
        R.string.shape_circle to R.string.help_circle_aim,
        R.string.shape_rectangle to R.string.help_rectangle_aim,
        R.string.shape_polyline to R.string.help_polyline_aim,
        R.string.shape_polygon to R.string.help_polygon_aim,
        R.string.shape_ellipse to R.string.help_ellipse_aim,
    )

    private const val HIDE_AFTER_RELEASE_MS = 2500L

    private val handler = Handler(Looper.getMainLooper())
    private var bubble: PopupWindow? = null
    private val hideBubble = Runnable { dismiss() }

    /** Açıklamanın başındaki araç adını ("Yay:") kalın yapar. */
    fun styled(text: String): CharSequence {
        val end = text.indexOf(':')
        if (end <= 0) return text
        return SpannableString(text).apply {
            setSpan(StyleSpan(Typeface.BOLD), 0, end + 1, Spanned.SPAN_EXCLUSIVE_EXCLUSIVE)
        }
    }

    fun textFor(ctx: android.content.Context, description: CharSequence?, aim: Boolean = ViewSettings.fingerMode(ctx)): String? {
        val d = description?.toString() ?: return null
        val name = texts.firstOrNull { ctx.getString(it.first) == d } ?: return d
        val aimed = if (aim) aimTexts[name.first] else null
        return ctx.getString(aimed ?: name.second)
    }

    /**
     * [root] altındaki açıklaması olan TÜM düğmelere (ImageButton, Görünüm kartının satırları) uzun basma baloncuğu bağlar.
     * Panel ikonları kodla eklendiği için tüm kurulumdan SONRA çağrılmalı.
     */
    @SuppressLint("ClickableViewAccessibility")   // dokunuşu TÜKETMİYOR, yalnızca izliyor
    fun attachAll(root: View) {
        if (root is ImageButton || (root.isClickable && root.contentDescription != null)) {
            if (root.contentDescription == null) return
            root.setOnLongClickListener { textFor(it.context, it.contentDescription)?.let { text -> show(it, text) }; true }
            root.setOnTouchListener { _, e ->
                if (e.actionMasked == MotionEvent.ACTION_UP || e.actionMasked == MotionEvent.ACTION_CANCEL) {
                    handler.removeCallbacks(hideBubble)
                    if (bubble != null) handler.postDelayed(hideBubble, HIDE_AFTER_RELEASE_MS)
                }
                false
            }
            return
        }
        if (root is ViewGroup) for (i in 0 until root.childCount) attachAll(root.getChildAt(i))
    }

    /** Açık baloncuğu kapatır (ör. ekrandan çıkılırken). */
    fun dismiss() {
        handler.removeCallbacks(hideBubble)
        try { bubble?.dismiss() } catch (_: Exception) { }
        bubble = null
    }

    private fun show(anchor: View, text: String) {
        dismiss()
        val ctx = anchor.context
        val dm = ctx.resources.displayMetrics
        fun dp(v: Float) = TypedValue.applyDimension(TypedValue.COMPLEX_UNIT_DIP, v, dm).toInt()

        val label = TextView(ctx).apply {
            this.text = styled(text)
            setTextColor(ContextCompat.getColor(ctx, R.color.sketch_text))
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 14f)
            setPadding(dp(12f), dp(8f), dp(12f), dp(8f))
            maxWidth = minOf(dp(300f), dm.widthPixels - dp(32f))
            background = GradientDrawable().apply {
                cornerRadius = dp(8f).toFloat()
                setColor(ContextCompat.getColor(ctx, R.color.sketch_surface_variant))
                setStroke(dp(1f), ContextCompat.getColor(ctx, R.color.sketch_outline))
            }
        }
        label.measure(
            View.MeasureSpec.makeMeasureSpec(dm.widthPixels, View.MeasureSpec.AT_MOST),
            View.MeasureSpec.makeMeasureSpec(0, View.MeasureSpec.UNSPECIFIED)
        )
        val w = label.measuredWidth
        val h = label.measuredHeight

        // İkonun ORTASININ üstünde; ekran kenarına taşarsa içeri itilir (kaydırılan
        // panellerde en sağdaki ikon da ekranın kenarında olabilir).
        val loc = IntArray(2)
        anchor.getLocationOnScreen(loc)
        val margin = dp(8f)
        val x = (loc[0] + anchor.width / 2 - w / 2).coerceIn(margin, maxOf(margin, dm.widthPixels - w - margin))
        val y = maxOf(margin, loc[1] - h - dp(6f))

        bubble = PopupWindow(label, w, h, /*focusable=*/false).apply {
            isTouchable = false          // altındaki dokunuşları ÇALMASIN
            showAtLocation(anchor.rootView, Gravity.NO_GRAVITY, x, y)
        }
    }
}
