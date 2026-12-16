package com.ms.simplesketch

import android.annotation.SuppressLint
import android.content.Context
import android.graphics.Canvas
import android.graphics.Paint
import android.graphics.PointF
import android.graphics.RectF
import android.graphics.drawable.GradientDrawable
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.view.Gravity
import android.view.View
import android.view.ViewGroup
import android.widget.LinearLayout
import android.widget.TextView
import androidx.coordinatorlayout.widget.CoordinatorLayout
import org.json.JSONObject
import java.math.BigDecimal
import java.math.RoundingMode
import kotlin.math.abs
import kotlin.math.sin

/**
 * "Deneyerek öğren": GERÇEK çizim ekranında rehberli ilk çizim (2026-12-16, kullanıcı kararı). Her seferinde tek görev;
 * kullanıcı görevi yapınca ✓ ve sonraki adım. MainActivity'yi [ProjectStore.EXTRA_TUTORIAL] ile açınca çalışır; o etkinlik
 * hiçbir yere KAYDETMEZ (draftWritable=false, dosya yok), kullanıcının çizimine dokunmaz.
 *
 * Adımlar olaylarla değil DURUMLA izlenir ([tick]: araç modu + sahnenin JSON'u): kullanıcı boşa dokunup araçtan çıksa,
 * diyaloğu kapatsa da hedef kendiliğinden doğru düğmeye döner. Sıradaki hedef dışındaki düğmeler kapalıdır.
 */
internal class Tutorial(private val host: Host) {

    /** MainActivity'nin rehbere açtığı uçlar. */
    interface Host {
        val context: Context
        val root: CoordinatorLayout
        val nativeLib: NativeLib
        val mode: Int
        val drawShape: Int
        val shapePanelOpen: Boolean
        val dimensionPanelOpen: Boolean
        val btnDraw: View
        val btnRect: View
        val btnDimension: View
        val btnDistance: View
        /** Rehber sürerken (hedef olmadıkça) kapalı duracak bütün düğmeler. */
        val allButtons: List<View>
        fun worldToScreen(x: Double, y: Double): PointF?
        fun exitTool()
        fun finishTutorial()
    }

    private class Edge(val horizontal: Boolean, val mx: Double, val my: Double, val y: Double, val index: Int)
    private class Dim(val gcIndex: Int, val shapeIndex: Int, val value: Double)

    private val ctx = host.context
    private val dp = ctx.resources.displayMetrics.density
    private val handler = Handler(Looper.getMainLooper())
    private val overlay = TutorialOverlay(ctx)
    private val card = LinearLayout(ctx)
    private val stepText = TextView(ctx)
    private val skip = TextView(ctx)
    private val taskText = TextView(ctx)

    private var step = 0
    private var celebrating = false
    /** Değer diyaloğunun başlığına eklenecek sayı: klavye açılınca kart ekrandan kayıyor, ne yazılacağı görünsün. */
    var suggestedValue: Int? = null
        private set
    private var valuesBefore: List<Double> = emptyList()

    private val ticker = object : Runnable {
        override fun run() { tick(); handler.postDelayed(this, TICK_MS) }
    }

    @SuppressLint("SetTextI18n")
    fun start() {
        val pad = (14 * dp).toInt()
        card.apply {
            orientation = LinearLayout.VERTICAL
            setPadding(pad, pad / 3, pad, pad)
            elevation = 24 * dp
            isClickable = true          // karta dokunmak altındaki tuvale geçmesin
            background = cardBackground(R.color.sketch_accent)
        }
        val top = LinearLayout(ctx).apply { gravity = Gravity.CENTER_VERTICAL }
        stepText.apply { textSize = 13f; setTextColor(ctx.getColor(R.color.sketch_text_muted)) }
        skip.apply {
            setText(R.string.tutorial_skip)
            textSize = 15f
            gravity = Gravity.CENTER
            minHeight = (48 * dp).toInt(); minWidth = (56 * dp).toInt()
            setTextColor(ctx.getColor(R.color.sketch_accent))
            setOnClickListener { host.finishTutorial() }
        }
        taskText.apply {
            textSize = 18f
            setTextColor(ctx.getColor(R.color.sketch_text))
            accessibilityLiveRegion = View.ACCESSIBILITY_LIVE_REGION_POLITE
        }
        top.addView(stepText, LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f))
        top.addView(skip)
        card.addView(top); card.addView(taskText)

        overlay.elevation = 20 * dp     // alt çubuğun da üstünde
        host.root.addView(overlay, CoordinatorLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT))
        host.root.addView(card, CoordinatorLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT).apply {
            gravity = Gravity.TOP
            setMargins(pad, (34 * dp).toInt(), pad, 0)
        })
        show(null, "")
        resume()
    }

    fun resume() { handler.removeCallbacks(ticker); handler.post(ticker) }
    fun pause() {
        handler.removeCallbacksAndMessages(null)
        if (celebrating) nextStep()     // bekleyen geçiş silindi: kaybolmasın
    }

    private fun nextStep() {
        celebrating = false
        step++
        card.background = cardBackground(R.color.sketch_accent)
        taskText.setTextColor(ctx.getColor(R.color.sketch_text))
    }

    private fun cardBackground(stroke: Int) = GradientDrawable().apply {
        cornerRadius = 14 * dp
        setColor(ctx.getColor(R.color.sketch_surface_variant))
        setStroke((2 * dp).toInt(), ctx.getColor(stroke))
    }

    // ── Durum izleme ────────────────────────────────────────────────────────

    private fun tick() {
        if (celebrating || step > LAST_STEP) return
        val (edges, dims) = readScene() ?: return
        when (step) {
            0 -> if (rectangleArmed()) complete(R.string.tutorial_ok_tool) else askRectangleTool()
            1 -> when {
                edges.size >= 4 -> { host.exitTool(); complete(R.string.tutorial_ok_drawn) }
                !rectangleArmed() -> askRectangleTool()
                else -> { show(null, ctx.getString(R.string.tutorial_draw)); overlay.showDrag() }
            }
            2 -> if (dims.isNotEmpty()) complete(R.string.tutorial_ok_length)
                 else askLength(edges.filter { it.horizontal }.minByOrNull { it.y }, R.string.tutorial_length_first)
            3 -> {
                val done = edges.filter { e -> dims.any { it.shapeIndex == e.index } }
                if (done.any { it.horizontal } && done.any { !it.horizontal }) {
                    valuesBefore = dims.map { it.value }
                    complete(R.string.tutorial_ok_second)
                } else {
                    // İlk adımda hangi yön ölçülendiyse şimdi öbürü.
                    val wantHorizontal = done.none { it.horizontal }
                    askLength(edges.filter { it.horizontal == wantHorizontal }.minByOrNull { if (wantHorizontal) it.y else it.mx },
                              if (wantHorizontal) R.string.tutorial_length_other else R.string.tutorial_length_second)
                }
            }
            4 -> {
                if (valuesBefore.isEmpty()) valuesBefore = dims.map { it.value }
                if (dims.map { it.value } != valuesBefore) { complete(R.string.tutorial_ok_edited, 2600L); return }
                val horizontal = edges.filter { it.horizontal }.map { it.index }
                val dim = dims.firstOrNull { it.shapeIndex in horizontal } ?: dims.firstOrNull() ?: return
                val target = if (abs(dim.value - 80.0) < 1e-6) 50 else 80
                suggestedValue = target
                if (host.mode != 3) host.exitTool()     // çift dokunma yalnız araç seçili değilken çalışır
                show(null, ctx.getString(R.string.tutorial_edit, shortNumber(dim.value), target))
                edges.firstOrNull { it.index == dim.shapeIndex }?.let { e -> findLabel(e, dim.gcIndex)?.let { overlay.showPoint(it, doubleTap = true) } }
            }
            5 -> {
                step++      // son kart: artık izlenecek bir şey yok
                // Dokunulacak tek yer "Bitir": menü burada çalışmaz, o yüzden gösterilmez de (kullanıcı geri bildirimi).
                show(null, ctx.getString(R.string.tutorial_finish))
                stepText.text = ""
                skip.setText(R.string.tutorial_done)
                skip.setTextColor(ctx.getColor(R.color.sketch_bg))
                skip.setPadding((20 * dp).toInt(), 0, (20 * dp).toInt(), 0)
                skip.background = GradientDrawable().apply {
                    cornerRadius = 12 * dp
                    setColor(ctx.getColor(R.color.sketch_accent))
                }
            }
        }
    }

    private fun rectangleArmed() = host.mode == 2 && host.drawShape == RECTANGLE

    private fun askRectangleTool() {
        if (host.shapePanelOpen) show(host.btnRect, ctx.getString(R.string.tutorial_pick_rect))
        else show(host.btnDraw, ctx.getString(R.string.tutorial_pick_draw))
    }

    private fun askLength(edge: Edge?, text: Int) {
        when {
            host.mode == MODE_LENGTH -> {
                suggestedValue = if (step == 2) 50 else 30
                show(null, ctx.getString(text))
                edge?.let { e -> host.worldToScreen(e.mx, e.my)?.let { overlay.showPoint(it, doubleTap = false) } }
            }
            host.dimensionPanelOpen -> show(host.btnDistance, ctx.getString(R.string.tutorial_pick_distance))
            else -> show(host.btnDimension, ctx.getString(if (step == 2) R.string.tutorial_pick_dimension else R.string.tutorial_pick_dimension_again))
        }
    }

    private fun show(target: View?, text: String) {
        for (b in host.allButtons) {
            b.isEnabled = b === target
            b.alpha = if (b === target) 1f else 0.3f
        }
        overlay.showTarget(target)
        stepText.text = ctx.getString(R.string.tutorial_step, (step + 1).coerceAtMost(LAST_STEP), LAST_STEP)
        if (taskText.text.toString() != text) taskText.text = text
    }

    private fun complete(message: Int, holdMs: Long = 1100L) {
        celebrating = true
        show(null, "✓ " + ctx.getString(message))
        card.background = cardBackground(R.color.sketch_success)
        taskText.setTextColor(ctx.getColor(R.color.sketch_success))
        handler.postDelayed({ nextStep() }, holdMs)
    }

    private fun readScene(): Pair<List<Edge>, List<Dim>>? = try {
        val root = JSONObject(host.nativeLib.saveProject())
        val shapes = root.getJSONArray("shapes")
        val edges = (0 until shapes.length()).mapNotNull { i ->
            val s = shapes.getJSONObject(i)
            if (s.getString("type") != "Line") return@mapNotNull null
            val x1 = s.getDouble("x1"); val y1 = s.getDouble("y1"); val x2 = s.getDouble("x2"); val y2 = s.getDouble("y2")
            Edge(abs(x2 - x1) >= abs(y2 - y1), (x1 + x2) / 2, (y1 + y2) / 2, (y1 + y2) / 2, i)
        }
        val geo = root.getJSONArray("geometric")
        val dims = (0 until geo.length()).mapNotNull { i ->
            val g = geo.getJSONObject(i)
            if (g.getString("type") != "length") null else Dim(i, g.getInt("index"), g.getDouble("value"))
        }
        edges to dims
    } catch (_: Exception) { null }

    /** Ölçü YAZISININ ekrandaki yeri: yerleşim native'de; kenarın çevresi hitTestDimensionAt ile taranır. */
    private fun findLabel(e: Edge, gcIndex: Int): PointF? {
        val c = host.worldToScreen(e.mx, e.my) ?: return null
        val hits = ArrayList<PointF>()
        var d = -90f
        while (d <= 90f) {
            val p = if (e.horizontal) PointF(c.x, c.y + d * dp) else PointF(c.x + d * dp, c.y)
            if (host.nativeLib.hitTestDimensionAt(p.x, p.y) == gcIndex) hits.add(p)
            d += 3f
        }
        if (hits.isEmpty()) return c
        return PointF(hits.map { it.x }.average().toFloat(), hits.map { it.y }.average().toFloat())
    }

    private fun shortNumber(v: Double) =
        BigDecimal(v).setScale(3, RoundingMode.HALF_UP).stripTrailingZeros().toPlainString()

    private companion object {
        const val TICK_MS = 200L
        const val LAST_STEP = 5         // numaralı adım sayısı; 5. dizin = bitiş kartı
        const val RECTANGLE = 4         // DrawShape
        const val MODE_LENGTH = 12
    }
}

/** Rehberin tuval üstü katmanı: hedef düğme/nokta çevresinde yanıp sönen halka, sürükleyen parmak. Dokunuşu geçirir. */
@SuppressLint("ViewConstructor")
internal class TutorialOverlay(context: Context) : View(context) {
    private val dp = resources.displayMetrics.density
    private val finger = FingerPainter(context)
    private val ring = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE; strokeWidth = 3 * dp; color = context.getColor(R.color.sketch_grip)
    }
    private val ghost = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE; strokeWidth = 2 * dp; color = context.getColor(R.color.sketch_grip); alpha = 150
        pathEffect = android.graphics.DashPathEffect(floatArrayOf(8 * dp, 6 * dp), 0f)
    }
    private var target: View? = null
    private var point: PointF? = null
    private var doubleTap = false
    private var drag = false
    private val box = RectF()
    private val mine = IntArray(2)
    private val theirs = IntArray(2)

    init { importantForAccessibility = IMPORTANT_FOR_ACCESSIBILITY_NO; isClickable = false }

    /** Hedefi değiştirir (null = halka yok); nokta ve sürükleme de temizlenir. */
    fun showTarget(view: View?) {
        if (view != null && view !== target) view.post { view.requestRectangleOnScreen(android.graphics.Rect(0, 0, view.width, view.height)) }
        target = view; point = null; drag = false
        invalidate()
    }
    fun showPoint(p: PointF, doubleTap: Boolean) { point = p; this.doubleTap = doubleTap; invalidate() }
    fun showDrag() { drag = true; invalidate() }

    override fun onWindowFocusChanged(hasWindowFocus: Boolean) {
        super.onWindowFocusChanged(hasWindowFocus)
        invalidate()
    }

    override fun onDraw(canvas: Canvas) {
        if (!hasWindowFocus()) return       // değer diyaloğu açık: arkasında parmak oynamasın
        val now = SystemClock.uptimeMillis()
        val pulse = (0.5 + 0.5 * sin(now / 180.0)).toFloat()
        ring.alpha = (110 + 145 * pulse).toInt()
        target?.takeIf { it.isShown }?.let { v ->
            getLocationInWindow(mine); v.getLocationInWindow(theirs)
            val cx = theirs[0] - mine[0] + v.width / 2f
            val cy = theirs[1] - mine[1] + v.height / 2f
            canvas.drawCircle(cx, cy, (22 + 5 * pulse) * dp, ring)
        }
        point?.let { p ->
            canvas.drawCircle(p.x, p.y, (24 + 5 * pulse) * dp, ring)
            val t = (now % 1800L) / 1800f
            val down = if (doubleTap) t in 0.3f..0.38f || t in 0.48f..0.56f else t in 0.35f..0.55f
            finger.draw(canvas, p.x, p.y, down, 0.85f)
        }
        if (drag) {
            // Kullanıcının çizeceği dikdörtgenin örneği: basar, çapraz sürükler, kaldırır.
            val t = (now % 3200L) / 3200f
            val k = ((t - 0.15f) / 0.5f).coerceIn(0f, 1f).let { it * it * (3 - 2 * it) }
            val x0 = width * 0.24f; val y0 = height * 0.36f
            val x = x0 + width * 0.56f * k; val y = y0 + height * 0.2f * k
            box.set(x0, y0, x, y)
            if (t > 0.12f) canvas.drawRect(box, ghost)
            finger.draw(canvas, x, y, t in 0.08f..0.75f, if (t > 0.85f) (1f - t) / 0.15f else 1f)
        }
        if (target != null || point != null || drag) postInvalidateOnAnimation()
    }
}
