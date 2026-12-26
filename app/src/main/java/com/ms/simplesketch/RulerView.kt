package com.ms.simplesketch

import android.content.Context
import android.graphics.Canvas
import android.graphics.Paint
import android.graphics.PointF
import android.graphics.Rect
import android.graphics.Typeface
import android.util.AttributeSet
import android.view.View
import java.util.Locale
import kotlin.math.abs
import kotlin.math.ceil
import kotlin.math.floor
import kotlin.math.log10
import kotlin.math.max
import kotlin.math.pow
import kotlin.math.roundToInt
import kotlin.math.roundToLong

/**
 * Kenar cetveli (üstte X, solda Y; [showScale] ile kapanır) ve yeni çizimin ilk görünümünde eksen adları (X, Y). Yalnız GÖSTERGE: sahneye, çözücüye, oturum
 * kaydına dokunmaz; tıklanabilir olmadığı için dokunuşlar alttaki tuvale geçer.
 *
 * Görünüm her karede GL thread'inden gelir ([update], native getRulerView): tuvalle aynı piksel koordinatları, rakamlı
 * aralık = ızgara aralığı (SnapManager::computeGridSpacing), yani rakamlı çizgiler ızgarayla çakışır.
 */
class RulerView @JvmOverloads constructor(context: Context, attrs: AttributeSet? = null) : View(context, attrs) {

    private val dp = resources.displayMetrics.density
    /** Şeridin kalınlığı (px). */
    val thickness = SIZE_DP * dp

    private val background = Paint()
    private val edge = Paint().apply { strokeWidth = max(1f, dp * 0.75f) }
    private val major = Paint().apply { strokeWidth = max(1f, dp * 0.75f) }
    private val minor = Paint().apply { strokeWidth = max(1f, dp * 0.75f) }
    private val zeroX = Paint().apply { strokeWidth = 1.5f * dp }   // X = 0: Y ekseninin rengi
    private val zeroY = Paint().apply { strokeWidth = 1.5f * dp }   // Y = 0: X ekseninin rengi
    private val label = Paint(Paint.ANTI_ALIAS_FLAG).apply { textSize = 10f * dp; typeface = Typeface.DEFAULT }

    private val axisName = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        textSize = 16f * dp; typeface = Typeface.DEFAULT_BOLD; textAlign = Paint.Align.CENTER
    }

    init { setLightCanvas(false) }

    /** Şerit yarı saydam: renkleri tuvalin zeminine uyar (açık zeminde koyu yazı). */
    fun setLightCanvas(light: Boolean) {
        fun pick(dark: Int, onLight: Int) = context.getColor(if (light) onLight else dark)
        background.color = pick(R.color.sketch_bg, R.color.white)
        background.alpha = 150
        edge.color = pick(R.color.sketch_outline, R.color.ruler_light_edge)
        major.color = pick(R.color.sketch_text, R.color.ruler_light_text)
        minor.color = pick(R.color.sketch_text_muted, R.color.ruler_light_minor)
        label.color = major.color
        zeroX.color = pick(R.color.sketch_axis_y, R.color.ruler_light_axis_y)
        zeroY.color = pick(R.color.sketch_axis_x, R.color.ruler_light_axis_x)
        // Eksen adı çizgi ya da ızgara üstünde de okunsun
        axisName.setShadowLayer(2f * dp, 0f, 0f, context.getColor(if (light) R.color.white else R.color.black))
        invalidate()
    }

    /** Cetvel şeritleri görünsün mü (eksen adları bundan bağımsız). */
    var showScale = true
        set(value) { field = value; invalidate() }

    /** Tuvali örten kutular (araç ipucu satırı, Özellikler paneli; bu görünümün koordinatında): Y adı bunların altına yazılır. */
    var covers: List<Rect> = emptyList()
        set(value) { if (field != value) { field = value; invalidate() } }

    // GL thread'i yazar, arayüz thread'i okur: [pending] kilidiyle.
    private val pending = DoubleArray(5)
    private val shown = DoubleArray(5)      // piksel/birim, orijin ekran x, orijin ekran y, rakamlı aralık (birim), ilk görünüm mü
    private val redraw = Runnable {
        synchronized(pending) { pending.copyInto(shown) }
        invalidate()
    }

    /** Dünya → ekran (arayüz thread'i, son çizilen kare); görünüm henüz gelmediyse null. */
    fun worldToScreen(x: Double, y: Double): PointF? =
        if (shown[0] > 0.0) PointF((shown[1] + x * shown[0]).toFloat(), (shown[2] - y * shown[0]).toFloat()) else null

    /** Ekrandaki yere en yakın ızgara köşesi; eksen üstüne düşmez (orada nokta eksene yapışır). */
    fun gridCorner(p: PointF): PointF? {
        val scale = shown[0]; val step = shown[3]
        if (!(scale > 0.0) || !(step > 0.0)) return null
        fun corner(v: Double) = (v / step).roundToInt().let { if (it != 0) it else if (v < 0) -1 else 1 } * step
        return worldToScreen(corner((p.x - shown[1]) / scale), corner((shown[2] - p.y) / scale))
    }

    /** GL thread'i: görünüm değiştiyse yeniden çizdirir (değişmediyse arayüz thread'ine hiç iş düşmez). */
    fun update(view: DoubleArray) {
        synchronized(pending) {
            if (view.contentEquals(pending)) return
            view.copyInto(pending)
        }
        removeCallbacks(redraw)
        post(redraw)
    }

    override fun onDraw(canvas: Canvas) {
        drawAxisNames(canvas)
        if (!showScale) return
        val w = width.toFloat()
        val h = height.toFloat()
        val t = thickness
        canvas.drawRect(0f, 0f, w, t, background)
        canvas.drawRect(0f, t, t, h, background)
        canvas.drawLine(t, t, w, t, edge)
        canvas.drawLine(t, t, t, h, edge)

        val scale = shown[0]
        val spacing = shown[3]
        if (!(scale > 0.0) || !(spacing > 0.0)) return
        val stepPx = spacing * scale
        val parts = subdivisions(spacing, stepPx)
        val decimals = max(0, -floor(log10(spacing) + 1e-9).toInt())

        drawAxis(canvas, shown[1], w, 1, stepPx, parts, spacing, decimals, horizontal = true)
        drawAxis(canvas, shown[2], h, -1, stepPx, parts, spacing, decimals, horizontal = false)
    }

    /** X: yatay eksenin sağ ucunda, çizginin üstünde; Y: düşey eksenin üst ucunda, çizginin sağında. YALNIZ yeni
     *  çizimin ilk görünümünde (kullanıcı kararı 2026-12-17): amaç başlayana yön göstermek; sonra çizimin üstüne gelirdi. */
    private fun drawAxisNames(canvas: Canvas) {
        if (!(shown[0] > 0.0) || shown[4] != 1.0) return
        val ox = shown[1].toFloat(); val oy = shown[2].toFloat()
        val gap = 6f * dp; val cap = axisName.textSize * 0.72f      // büyük harf yüksekliği
        axisName.color = zeroY.color
        canvas.drawText("X", width - 16f * dp, oy - gap, axisName)
        val x = ox + gap + cap / 2
        var top = if (showScale) thickness else 0f
        for (r in covers) if (x + cap / 2 > r.left && x - cap / 2 < r.right) top = max(top, r.bottom.toFloat())
        axisName.color = zeroX.color
        canvas.drawText("Y", x, top + gap + cap, axisName)
    }

    /** [origin]: 0'ın ekrandaki yeri; [sign]: ekran artışına göre değer yönü (Y yukarı artar → -1). */
    private fun drawAxis(canvas: Canvas, origin: Double, length: Float, sign: Int, stepPx: Double, parts: Int,
                         spacing: Double, decimals: Int, horizontal: Boolean) {
        val t = thickness
        val minorPx = stepPx / parts
        val first = ceil((t - origin) / minorPx).toLong()
        val last = floor((length - origin) / minorPx).toLong()
        if (last - first > MAX_TICKS) return

        for (n in first..last) {
            val p = (origin + n * minorPx).toFloat()
            val isMajor = n % parts == 0L
            val len = when {
                isMajor -> 11f * dp
                parts % 2 == 0 && n % (parts / 2) == 0L -> 7f * dp
                else -> 4f * dp
            }
            val paint = if (isMajor) major else minor
            if (horizontal) canvas.drawLine(p, t - len, p, t, paint) else canvas.drawLine(t - len, p, t, p, paint)
        }
        val o = origin.toFloat()
        if (o in t..length) {
            if (horizontal) canvas.drawLine(o, 0f, o, t, zeroX) else canvas.drawLine(0f, o, t, o, zeroY)
        }

        // Rakamlar: sığmıyorsa 2., 5., 10. … bölüntüde bir yazılır. Her zaman 0'dan sayılır, kaydırınca atlamaz.
        // Bir bölüntü fazladan bakılır: çizgisi ekranın hemen dışında kalan rakamın ucu görünmeye devam etsin.
        val firstMajor = floor((t - origin) / stepPx).toLong()
        val lastMajor = ceil((length - origin) / stepPx).toLong()
        val widest = max(label.measureText(format(firstMajor * spacing, decimals)),
                         label.measureText(format(lastMajor * spacing, decimals))) + 8f * dp
        val every = LABEL_STEPS.firstOrNull { it * stepPx >= widest } ?: LABEL_STEPS.last()
        val save = canvas.save()
        if (horizontal) canvas.clipRect(t, 0f, length, t) else canvas.clipRect(0f, t, t, length)
        for (m in firstMajor..lastMajor) {
            if (m % every != 0L) continue
            val p = (origin + m * stepPx).toFloat()
            val text = format(sign * m * spacing, decimals)
            if (horizontal) {
                canvas.drawText(text, p + 3f * dp, 10f * dp, label)
            } else {
                canvas.save()
                canvas.rotate(-90f, 10f * dp, p - 3f * dp)
                canvas.drawText(text, 10f * dp, p - 3f * dp, label)
                canvas.restore()
            }
        }
        canvas.restoreToCount(save)
    }

    companion object {
        private const val SIZE_DP = 22f
        private const val MAX_TICKS = 2000L
        private val LABEL_STEPS = longArrayOf(1, 2, 5, 10, 20, 50)

        /** Rakamlı iki çizgi arasındaki bölüntü: değerler yuvarlak kalsın (1→0.1, 2→0.2, 5→0.5); darsa 5 ya da 4. */
        private fun subdivisions(spacing: Double, stepPx: Double): Int {
            if (stepPx / 10 >= 5.0) return 10
            val lead = (spacing / 10.0.pow(floor(log10(spacing) + 1e-9))).roundToInt()
            return if (lead == 2) 4 else 5
        }

        private fun format(v: Double, decimals: Int): String =
            if (decimals == 0) v.roundToLong().toString()
            else String.format(Locale.US, "%.${decimals}f", if (abs(v) < 1e-12) 0.0 else v)
    }
}
