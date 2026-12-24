package com.ms.simplesketch

import android.content.Context
import android.graphics.Canvas
import android.graphics.Paint
import android.graphics.RectF
import android.graphics.Typeface
import android.os.SystemClock
import android.view.Gravity
import android.view.View
import android.view.ViewGroup
import android.widget.LinearLayout
import android.widget.TextView
import androidx.appcompat.app.AlertDialog
import androidx.core.content.ContextCompat
import androidx.recyclerview.widget.LinearLayoutManager
import androidx.recyclerview.widget.PagerSnapHelper
import androidx.recyclerview.widget.RecyclerView
import kotlin.math.min

/**
 * "Nasıl Kullanılır → Hareketler" (2026-12-16, kullanıcı isteği: uzun yardım metni okununca unutuluyor, görsel olsun):
 * yana kaydırılan kartlar; her birinde hareket eden parmak + TEK cümle. Animasyonlar [GestureView]'da koddan çizilir
 * (video / görsel dosyası yok). Rehberli ilk çizim: [Tutorial].
 */
object GestureGuide {
    internal enum class Kind(val text: Int) {
        DRAW(R.string.gesture_draw), ZOOM(R.string.gesture_zoom), PAN(R.string.gesture_pan),
        EXIT_TOOL(R.string.gesture_exit_tool), EDIT_MENU(R.string.gesture_edit_menu),
        MOVE_SELECTION(R.string.gesture_move_selection),
        EDIT_DIMENSION(R.string.gesture_edit_dimension),
        ICON_HELP(R.string.gesture_icon_help)
    }

    fun show(context: Context) {
        val builder = SketchDialogs.builder(context)
        val ctx = builder.context
        val dm = ctx.resources.displayMetrics
        fun dp(v: Int) = (v * dm.density).toInt()
        val kinds = Kind.entries
        val viewHeight = min(dp(220), (dm.heightPixels * 0.34f).toInt())

        val dots = TextView(ctx).apply {
            gravity = Gravity.CENTER
            textSize = 16f
            letterSpacing = 0.3f
            setTextColor(ctx.getColor(R.color.sketch_accent))
            importantForAccessibility = View.IMPORTANT_FOR_ACCESSIBILITY_NO
        }
        val layout = LinearLayoutManager(ctx, RecyclerView.HORIZONTAL, false)
        val pager = RecyclerView(ctx).apply {
            layoutManager = layout
            overScrollMode = View.OVER_SCROLL_NEVER
            adapter = object : RecyclerView.Adapter<RecyclerView.ViewHolder>() {
                override fun getItemCount() = kinds.size
                override fun onCreateViewHolder(parent: ViewGroup, viewType: Int): RecyclerView.ViewHolder {
                    val card = LinearLayout(ctx).apply {
                        orientation = LinearLayout.VERTICAL
                        layoutParams = RecyclerView.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT)
                        setPadding(dp(20), dp(8), dp(20), 0)
                        addView(GestureView(ctx), LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, viewHeight))
                        addView(SketchDialogs.label(ctx, "").apply {
                            textSize = 16f
                            gravity = Gravity.CENTER
                            minLines = 3       // kartlar arasında yükseklik zıplamasın
                            setPadding(0, dp(12), 0, 0)
                        })
                    }
                    return object : RecyclerView.ViewHolder(card) {}
                }
                override fun onBindViewHolder(holder: RecyclerView.ViewHolder, position: Int) {
                    val card = holder.itemView as LinearLayout
                    (card.getChildAt(0) as GestureView).kind = kinds[position]
                    (card.getChildAt(1) as TextView).setText(
                        if (kinds[position] == Kind.DRAW && ViewSettings.fingerMode(ctx)) R.string.gesture_draw_aim else kinds[position].text)
                }
            }
        }
        PagerSnapHelper().attachToRecyclerView(pager)
        val content = LinearLayout(ctx).apply {
            orientation = LinearLayout.VERTICAL
            addView(pager)
            addView(dots)
        }
        val dialog = builder.setTitle(R.string.help_gestures)
            .setView(content)
            .setNegativeButton(R.string.action_close, null)
            .setPositiveButton(R.string.action_next, null)
            .show()
        val next = dialog.getButton(AlertDialog.BUTTON_POSITIVE)
        var page = 0
        fun showPage(p: Int) {
            page = p
            dots.text = kinds.indices.joinToString("") { if (it == p) "●" else "○" }
            next.setText(if (p == kinds.lastIndex) R.string.help_ok else R.string.action_next)
            dialog.getButton(AlertDialog.BUTTON_NEGATIVE).visibility = if (p == kinds.lastIndex) View.INVISIBLE else View.VISIBLE
        }
        showPage(0)
        pager.addOnScrollListener(object : RecyclerView.OnScrollListener() {
            override fun onScrollStateChanged(rv: RecyclerView, state: Int) {
                if (state != RecyclerView.SCROLL_STATE_IDLE) return
                val p = layout.findFirstCompletelyVisibleItemPosition()
                if (p >= 0) showPage(p)
            }
        })
        next.setOnClickListener {
            if (page == kinds.lastIndex) dialog.dismiss() else { showPage(page + 1); pager.smoothScrollToPosition(page) }
        }
    }
}

/** Parmak simgesi (daire + hale): basılıyken dolu, havadayken yalnız çember. [GestureView] ve [TutorialOverlay] ortak. */
internal class FingerPainter(context: Context) {
    private val dp = context.resources.displayMetrics.density
    private val color = context.getColor(R.color.sketch_grip)
    private val paint = Paint(Paint.ANTI_ALIAS_FLAG)

    fun draw(canvas: Canvas, x: Float, y: Float, pressed: Boolean, alpha: Float = 1f) {
        val a = (alpha.coerceIn(0f, 1f) * 255).toInt()
        paint.color = color
        if (pressed) {
            paint.style = Paint.Style.FILL
            paint.alpha = a * 70 / 255
            canvas.drawCircle(x, y, 22 * dp, paint)
            paint.alpha = a
            canvas.drawCircle(x, y, 11 * dp, paint)
        } else {
            paint.style = Paint.Style.STROKE
            paint.strokeWidth = 2 * dp
            paint.alpha = a
            canvas.drawCircle(x, y, 13 * dp, paint)
        }
    }
}

/** Tek hareketin döngüsel animasyonu. Zaman [LOOP_MS] içinde 0…1. */
internal class GestureView(context: Context) : View(context) {
    var kind = GestureGuide.Kind.DRAW
        set(value) { field = value; start = SystemClock.uptimeMillis(); invalidate() }

    private val dp = resources.displayMetrics.density
    private var start = SystemClock.uptimeMillis()
    private val finger = FingerPainter(context)
    private val bg = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = 0xFF1A334D.toInt() }        // tuval rengi
    private val grid = Paint().apply { color = 0x22FFFFFF; strokeWidth = dp }
    private val shape = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = 0xFFC8C8C8.toInt(); strokeWidth = 3 * dp; style = Paint.Style.STROKE; strokeCap = Paint.Cap.ROUND
    }
    private val dim = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = 0xFF6FA8FF.toInt(); strokeWidth = 1.5f * dp }
    private val text = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = 0xFF6FA8FF.toInt(); textSize = 20 * dp; textAlign = Paint.Align.CENTER; typeface = Typeface.DEFAULT_BOLD
    }
    private val chip = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = context.getColor(R.color.sketch_bg) }
    private val lineIcon = ContextCompat.getDrawable(context, R.drawable.ic_line)!!.mutate()
    private val rectIcon = ContextCompat.getDrawable(context, R.drawable.ic_rect)!!.mutate()
    private val menuIcons = listOf(R.drawable.ic_undo, R.drawable.ic_redo, R.drawable.ic_select)
        .map { ContextCompat.getDrawable(context, it)!!.mutate() }
    private val moveIcon = ContextCompat.getDrawable(context, R.drawable.ic_move)!!.mutate()
    private val trashIcon = ContextCompat.getDrawable(context, R.drawable.ic_trash)!!.mutate()
    private val box = RectF()
    private val fingerMode = ViewSettings.fingerMode(context)
    private val cross = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = context.getColor(R.color.sketch_grip); strokeWidth = 2 * dp }

    init { importantForAccessibility = IMPORTANT_FOR_ACCESSIBILITY_NO }   // cümle zaten altında

    /** t, [a, b] aralığında 0 → 1 (yumuşak geçişli). */
    private fun ramp(t: Float, a: Float, b: Float): Float {
        val x = ((t - a) / (b - a)).coerceIn(0f, 1f)
        return x * x * (3 - 2 * x)
    }
    private fun lerp(a: Float, b: Float, k: Float) = a + (b - a) * k

    override fun onDraw(canvas: Canvas) {
        val w = width.toFloat(); val h = height.toFloat()
        val t = ((SystemClock.uptimeMillis() - start) % LOOP_MS) / LOOP_MS.toFloat()
        box.set(0f, 0f, w, h)
        canvas.save()
        canvas.clipRect(box)
        canvas.drawRoundRect(box, 12 * dp, 12 * dp, bg)
        when (kind) {
            GestureGuide.Kind.DRAW -> if (fingerMode) drawAimed(canvas, w, h, t) else draw(canvas, w, h, t)
            GestureGuide.Kind.ZOOM -> zoom(canvas, w, h, t)
            GestureGuide.Kind.PAN -> pan(canvas, w, h, t)
            GestureGuide.Kind.EXIT_TOOL -> exitTool(canvas, w, h, t)
            GestureGuide.Kind.EDIT_MENU -> editMenu(canvas, w, h, t)
            GestureGuide.Kind.MOVE_SELECTION -> moveSelection(canvas, w, h, t)
            GestureGuide.Kind.EDIT_DIMENSION -> editDimension(canvas, w, h, t)
            GestureGuide.Kind.ICON_HELP -> iconHelp(canvas, w, h, t)
        }
        canvas.restore()
        postInvalidateOnAnimation()      // görünmeyen (ayrılmış) görünümde kendiliğinden durur
    }

    private fun grid(c: Canvas, w: Float, h: Float, ox: Float, oy: Float, step: Float) {
        var x = ox % step; while (x < w) { if (x >= 0) c.drawLine(x, 0f, x, h, grid); x += step }
        var y = oy % step; while (y < h) { if (y >= 0) c.drawLine(0f, y, w, y, grid); y += step }
    }

    private fun draw(c: Canvas, w: Float, h: Float, t: Float) {
        grid(c, w, h, w / 2, h / 2, 28 * dp)
        val k = ramp(t, 0.18f, 0.62f)
        val x0 = w * 0.25f; val y0 = h * 0.7f
        val x = lerp(x0, w * 0.75f, k); val y = lerp(y0, h * 0.3f, k)
        if (t > 0.15f) c.drawLine(x0, y0, x, y, shape)
        finger.draw(c, x, y, pressed = t in 0.1f..0.7f, alpha = 1f - ramp(t, 0.8f, 0.9f))
    }

    /** Parmak modu ([FingerAim]): artı parmağın üstünde; ilk kalkış başlangıcı, ikincisi bitişi koyar. */
    private fun drawAimed(c: Canvas, w: Float, h: Float, t: Float) {
        grid(c, w, h, w / 2, h / 2, 28 * dp)
        val x0 = w * 0.3f; val y0 = h * 0.5f; val x1 = w * 0.72f; val y1 = h * 0.22f
        val first = t < 0.42f
        val k = if (first) ramp(t, 0.06f, 0.3f) else ramp(t, 0.5f, 0.78f)
        val x = if (first) lerp(x0 - 40 * dp, x0, k) else lerp(x0 + 14 * dp, x1, k)
        val y = if (first) lerp(y0 + 14 * dp, y0, k) else lerp(y0 - 6 * dp, y1, k)
        val down = t in 0.04f..0.34f || t in 0.46f..0.84f
        if (t > 0.34f) c.drawCircle(x0, y0, 3 * dp, cross)
        if (t > 0.46f) c.drawLine(x0, y0, if (t > 0.84f) x1 else x, if (t > 0.84f) y1 else y, shape)
        if (down) for (s in intArrayOf(-1, 1)) {
            c.drawLine(x + s * 3 * dp, y, x + s * 14 * dp, y, cross)
            c.drawLine(x, y + s * 3 * dp, x, y + s * 14 * dp, cross)
        }
        finger.draw(c, x, y + 52 * dp, down, 1f - ramp(t, 0.88f, 0.96f))
    }

    private fun zoom(c: Canvas, w: Float, h: Float, t: Float) {
        val k = ramp(t, 0.2f, 0.5f) - ramp(t, 0.62f, 0.92f)
        val s = lerp(0.6f, 1.25f, k)
        grid(c, w, h, w / 2, h / 2, 28 * dp * s)
        c.drawRect(w / 2 - 46 * dp * s, h / 2 - 30 * dp * s, w / 2 + 46 * dp * s, h / 2 + 30 * dp * s, shape)
        val d = lerp(24 * dp, 84 * dp, k)
        val down = t in 0.12f..0.95f
        finger.draw(c, w / 2 - d, h / 2 + d * 0.5f, down)
        finger.draw(c, w / 2 + d, h / 2 - d * 0.5f, down)
    }

    private fun pan(c: Canvas, w: Float, h: Float, t: Float) {
        val k = ramp(t, 0.2f, 0.5f) - ramp(t, 0.62f, 0.92f)
        val dx = lerp(-40 * dp, 50 * dp, k)
        grid(c, w, h, w / 2 + dx, h / 2, 28 * dp)
        c.drawCircle(w / 2 + dx, h * 0.36f, 28 * dp, shape)
        finger.draw(c, w / 2 + dx, h * 0.78f, t in 0.12f..0.95f)
    }

    private fun exitTool(c: Canvas, w: Float, h: Float, t: Float) {
        grid(c, w, h, w / 2, h / 2, 28 * dp)
        val active = t < 0.45f
        val cx = w / 2; val cy = h * 0.82f
        c.drawRoundRect(cx - 30 * dp, cy - 22 * dp, cx + 30 * dp, cy + 22 * dp, 10 * dp, 10 * dp, chip)
        lineIcon.setTint(context.getColor(if (active) R.color.purple_500 else R.color.white))
        icon(c, lineIcon, cx, cy)
        val alpha = ramp(t, 0.1f, 0.25f) - ramp(t, 0.7f, 0.85f)
        val down = t in 0.35f..0.45f
        finger.draw(c, w / 2 - 30 * dp, h * 0.36f, down, alpha)
        finger.draw(c, w / 2 + 30 * dp, h * 0.28f, down, alpha)
    }

    private fun editMenu(c: Canvas, w: Float, h: Float, t: Float) {
        grid(c, w, h, w / 2, h / 2, 28 * dp)
        val a = ramp(t, 0.38f, 0.45f) - ramp(t, 0.88f, 0.95f)
        if (a > 0f) {
            val cy = h * 0.32f
            chip.alpha = (a * 255).toInt()
            c.drawRoundRect(w / 2 - 84 * dp, cy - 26 * dp, w / 2 + 84 * dp, cy + 26 * dp, 14 * dp, 14 * dp, chip)
            chip.alpha = 255
            menuIcons.forEachIndexed { i, d ->
                d.setTint(context.getColor(R.color.white))
                d.alpha = (a * 255).toInt()
                icon(c, d, w / 2 + (i - 1) * 54 * dp, cy)
            }
        }
        finger.draw(c, w / 2, h * 0.72f, t in 0.12f..0.75f, 1f - ramp(t, 0.8f, 0.9f))
    }

    /** Seçili çizgi taşı tutamağıyla kayar, çöp kutusu sürüklerken gizlenir ([SelectionButtons]). */
    private fun moveSelection(c: Canvas, w: Float, h: Float, t: Float) {
        grid(c, w, h, w / 2, h / 2, 28 * dp)
        val k = ramp(t, 0.28f, 0.6f) - ramp(t, 0.94f, 1f)
        val dx = lerp(-34 * dp, 34 * dp, k); val dy = lerp(18 * dp, -18 * dp, k)
        val x = w / 2 + dx; val y = h * 0.32f + dy
        c.drawLine(x - 44 * dp, y + 12 * dp, x + 44 * dp, y - 12 * dp, cross)
        val by = y + 58 * dp
        val down = t in 0.2f..0.66f
        c.drawCircle(x - 30 * dp, by, 20 * dp, chip)
        moveIcon.setTint(context.getColor(R.color.sketch_accent)); icon(c, moveIcon, x - 30 * dp, by)
        if (!down) {
            c.drawCircle(x + 30 * dp, by, 20 * dp, chip)
            trashIcon.setTint(context.getColor(R.color.sketch_danger)); icon(c, trashIcon, x + 30 * dp, by)
        }
        finger.draw(c, x - 30 * dp, by + 8 * dp, down, ramp(t, 0.06f, 0.16f) - ramp(t, 0.72f, 0.82f))
    }

    private fun editDimension(c: Canvas, w: Float, h: Float, t: Float) {
        grid(c, w, h, w / 2, h / 2, 28 * dp)
        val k = ramp(t, 0.5f, 0.65f) - ramp(t, 0.95f, 1f)
        val half = lerp(50 * dp, 80 * dp, k)
        val top = h * 0.2f; val bottom = h * 0.56f; val yd = h * 0.68f
        c.drawRect(w / 2 - half, top, w / 2 + half, bottom, shape)
        c.drawLine(w / 2 - half, bottom, w / 2 - half, yd + 4 * dp, dim)
        c.drawLine(w / 2 + half, bottom, w / 2 + half, yd + 4 * dp, dim)
        c.drawLine(w / 2 - half, yd, w / 2 + half, yd, dim)
        c.drawText(if (k > 0.5f) "80" else "50", w / 2, yd + 24 * dp, text)
        val down = t in 0.2f..0.26f || t in 0.32f..0.38f
        finger.draw(c, w / 2 + 2 * dp, yd + 18 * dp, down, ramp(t, 0f, 0.12f) - ramp(t, 0.42f, 0.5f))
    }

    private fun iconHelp(c: Canvas, w: Float, h: Float, t: Float) {
        val cx = w / 2; val cy = h * 0.76f
        c.drawRoundRect(cx - 30 * dp, cy - 22 * dp, cx + 30 * dp, cy + 22 * dp, 10 * dp, 10 * dp, chip)
        rectIcon.setTint(context.getColor(R.color.white))
        icon(c, rectIcon, cx, cy)
        val a = ramp(t, 0.35f, 0.42f) - ramp(t, 0.88f, 0.95f)
        if (a > 0f) {
            val al = (a * 255).toInt()
            chip.alpha = al
            c.drawRoundRect(w * 0.14f, h * 0.12f, w * 0.86f, h * 0.48f, 10 * dp, 10 * dp, chip)
            chip.alpha = 255
            // Baloncuk içi: yazı yerine çizgiler (dil bağımsız)
            dim.alpha = al; dim.strokeWidth = 5 * dp; dim.strokeCap = Paint.Cap.ROUND
            c.drawLine(w * 0.2f, h * 0.22f, w * 0.5f, h * 0.22f, dim)
            dim.alpha = al / 2
            c.drawLine(w * 0.2f, h * 0.3f, w * 0.8f, h * 0.3f, dim)
            c.drawLine(w * 0.2f, h * 0.38f, w * 0.68f, h * 0.38f, dim)
            dim.alpha = 255; dim.strokeWidth = 1.5f * dp
        }
        finger.draw(c, cx + 8 * dp, cy + 8 * dp, t in 0.12f..0.75f, 1f - ramp(t, 0.8f, 0.9f))
    }

    private fun icon(c: Canvas, d: android.graphics.drawable.Drawable, cx: Float, cy: Float) {
        val r = (14 * dp).toInt()
        d.setBounds(cx.toInt() - r, cy.toInt() - r, cx.toInt() + r, cy.toInt() + r)
        d.draw(c)
    }

    private companion object { const val LOOP_MS = 3600L }
}
