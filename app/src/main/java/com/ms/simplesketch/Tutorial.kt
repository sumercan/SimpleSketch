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
import kotlin.math.sin

/**
 * GERÇEK çizim ekranında rehberli alıştırma (2026-12-16, kullanıcı kararı). Her seferinde tek görev; kullanıcı görevi
 * yapınca ✓ ve sonraki adım. Adımlar alt sınıflarda: [FirstDrawingTutorial] (ilk çizim), [ToolsTutorial] (yardımcı araçlar). MainActivity'yi [ProjectStore.EXTRA_TUTORIAL] ile açınca çalışır; o etkinlik
 * hiçbir yere KAYDETMEZ (draftWritable=false, dosya yok), kullanıcının çizimine dokunmaz.
 *
 * Adımlar olaylarla değil DURUMLA izlenir ([tick]: araç modu + sahnenin JSON'u): kullanıcı boşa dokunup araçtan çıksa,
 * diyaloğu kapatsa da hedef kendiliğinden doğru düğmeye döner. Sıradaki hedef dışındaki düğmeler kapalıdır.
 */
internal abstract class Tutorial(protected val host: Host, private val stepCount: Int) {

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
        val btnLine: View
        val btnView: View
        /** Görünüm kartının anahtar satırları; isSelected = açık. */
        val rulerRow: View
        val gridRow: View
        val snapRow: View
        val orthoRow: View
        val viewCardOpen: Boolean
        val editPopupOpen: Boolean
        fun closeViewCard()
        fun closeEditPopup()
        fun startToolsTutorial()
        /** Rehber sürerken (hedef olmadıkça) kapalı duracak bütün düğmeler. */
        val allButtons: List<View>
        fun worldToScreen(x: Double, y: Double): PointF?
        fun exitTool()
        fun finishTutorial()
    }

    protected val ctx = host.context
    protected val dp = ctx.resources.displayMetrics.density
    private val handler = Handler(Looper.getMainLooper())
    protected val overlay = TutorialOverlay(ctx)
    private val card = LinearLayout(ctx)
    private val stepText = TextView(ctx)
    private val skip = TextView(ctx)
    private val taskText = TextView(ctx)

    protected var step = 0
        private set
    private var finished = false
    private var celebrating = false
    /** Değer diyaloğunun başlığına eklenecek sayı: klavye açılınca kart ekrandan kayıyor, ne yazılacağı görünsün. */
    var suggestedValue: Int? = null
        protected set
    /** Basılı tutma menüsünde ([EditPopup]) bu adımda çalışan komutlar, NativeLib.getEditState bitleri; 0 = menü açılmaz. */
    open val editCommands get() = 0

    private val ticker = object : Runnable {
        override fun run() { tickIfActive(); handler.postDelayed(this, TICK_MS) }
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

    /** Sahneye bakıp o anki görevi gösterir ya da [complete] ile geçer. Son adımdan sonra [finishCard]. */
    protected abstract fun tick()

    private fun tickIfActive() { if (!celebrating && !finished) tick() }

    /** Son kart: artık izlenecek bir şey yok. Dokunulacak tek yer "Bitir" (ve varsa [next]): menü burada çalışmaz,
     *  o yüzden gösterilmez de (kullanıcı geri bildirimi). */
    protected fun finishCard(text: Int, next: Int? = null, onNext: () -> Unit = {}) {
        finished = true
        show(null, ctx.getString(text))
        stepText.text = ""
        skip.setText(R.string.tutorial_done)
        if (next == null) { fill(skip); return }
        card.addView(TextView(ctx).apply {
            setText(next)
            textSize = 16f
            gravity = Gravity.CENTER
            minHeight = (52 * dp).toInt()
            fill(this)
            setOnClickListener { onNext() }
        }, LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT)
            .apply { topMargin = (14 * dp).toInt() })
    }

    private fun fill(button: TextView) {
        button.setTextColor(ctx.getColor(R.color.sketch_bg))
        button.setPadding((20 * dp).toInt(), 0, (20 * dp).toInt(), 0)
        button.background = GradientDrawable().apply {
            cornerRadius = 12 * dp
            setColor(ctx.getColor(R.color.sketch_accent))
        }
    }

    protected fun show(target: View?, text: String) {
        for (b in host.allButtons) {
            b.isEnabled = b === target
            b.alpha = if (b === target) 1f else 0.3f
        }
        // Görünüm kartının satırında halka simgenin çevresinde dursun.
        overlay.showTarget((target as? ViewGroup)?.getChildAt(0) ?: target)
        stepText.text = ctx.getString(R.string.tutorial_step, step + 1, stepCount)
        if (taskText.text.toString() != text) taskText.text = text
    }

    protected fun complete(message: Int, holdMs: Long = 1100L) {
        celebrating = true
        show(null, "✓ " + ctx.getString(message))
        card.background = cardBackground(R.color.sketch_success)
        taskText.setTextColor(ctx.getColor(R.color.sketch_success))
        handler.postDelayed({ nextStep() }, holdMs)
    }

    private companion object { const val TICK_MS = 200L }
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
    private var tap = Tap.SINGLE
    private var drag = false
    private var lineFrom: PointF? = null
    private var lineTo = PointF()
    private var lineEnd = PointF()
    private var twoFingers = false
    private val box = RectF()
    private val mine = IntArray(2)
    private val theirs = IntArray(2)

    init { importantForAccessibility = IMPORTANT_FOR_ACCESSIBILITY_NO; isClickable = false }

    /** Hedefi değiştirir (null = halka yok); nokta ve sürükleme de temizlenir. */
    fun showTarget(view: View?) {
        if (view != null && view !== target) view.post { view.requestRectangleOnScreen(android.graphics.Rect(0, 0, view.width, view.height)) }
        target = view; point = null; drag = false; lineFrom = null; twoFingers = false
        invalidate()
    }
    enum class Tap { SINGLE, DOUBLE, HOLD }
    fun showPoint(p: PointF, tap: Tap) { point = p; this.tap = tap; invalidate() }
    /** Parmak [from] → [to] sürükler; örnek çizgi [end]'e uzanır (ortho'da parmak eğri gitse de çizgi düz). */
    fun showLine(from: PointF, to: PointF, end: PointF = to) { lineFrom = from; lineTo = to; lineEnd = end; invalidate() }
    fun showTwoFingerTap() { twoFingers = true; invalidate() }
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
            val down = when (tap) {
                Tap.SINGLE -> t in 0.35f..0.55f
                Tap.DOUBLE -> t in 0.3f..0.38f || t in 0.48f..0.56f
                Tap.HOLD -> t in 0.15f..0.85f
            }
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
        lineFrom?.let { from ->
            val t = (now % 3200L) / 3200f
            val k = ((t - 0.15f) / 0.5f).coerceIn(0f, 1f).let { it * it * (3 - 2 * it) }
            canvas.drawCircle(from.x, from.y, (14 + 4 * pulse) * dp, ring)
            if (t > 0.12f) canvas.drawLine(from.x, from.y, from.x + (lineEnd.x - from.x) * k, from.y + (lineEnd.y - from.y) * k, ghost)
            finger.draw(canvas, from.x + (lineTo.x - from.x) * k, from.y + (lineTo.y - from.y) * k, t in 0.08f..0.75f,
                if (t > 0.85f) (1f - t) / 0.15f else 1f)
        }
        if (twoFingers) {
            val down = (now % 1800L) / 1800f in 0.35f..0.5f
            finger.draw(canvas, width / 2f - 32 * dp, height * 0.54f, down)
            finger.draw(canvas, width / 2f + 32 * dp, height * 0.5f, down)
        }
        if (target != null || point != null || drag || lineFrom != null || twoFingers) postInvalidateOnAnimation()
    }
}
