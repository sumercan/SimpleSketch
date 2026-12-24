package com.ms.simplesketch

import android.annotation.SuppressLint
import android.graphics.PointF
import android.graphics.RectF
import android.view.MotionEvent
import android.view.View
import android.widget.ImageButton

/**
 * Seçili şeklin yanındaki iki düğme (2026-12-23, kullanıcı isteği: "taşırken şekil parmağın altında kalıyor"):
 * TAŞI tutamağı sürüklenince şekil aynı miktarda kayar (GLESRenderer::dragSelection), çöp kutusu siler. Yalnız araç seçili
 * değilken görünür; sürüklerken çöp kutusu gizlenir. Bir UÇ seçiliyken çöp kutusu yoktur (şeklin tamamını silerdi).
 */
internal class SelectionButtons(
    private val move: ImageButton, private val delete: ImageButton,
    /** Tuval: durum çubuğu payı yüzünden düğmelerin (kapsayıcı) koordinatından kayıktır; hesaplar tuval koordinatında. */
    private val canvas: View,
    private val drag: (action: Int, x: Float, y: Float) -> Unit, private val onMoved: () -> Unit,
    /** Düğmelerin durabileceği alan (tuval koordinatı) ve içindeki örtülü köşeler; alan yoksa null. */
    private val freeArea: () -> Pair<RectF, List<RectF>>?
) {
    /** Alıştırmalarda düğmeler yalnız kendi adımında çıkar (taşıma: SelectTutorial, Phase.Move; silme: SelectTutorial). */
    var moveAllowed = true
        set(value) { if (field != value) { field = value; place() } }
    var deleteAllowed = true
        set(value) { if (field != value) { field = value; place() } }

    private val dp = move.resources.displayMetrics.density
    private val pending = DoubleArray(5)     // GL iş parçacığı yazar ([pending] kilidiyle)
    private var pendingShown = false
    private val shown = DoubleArray(5)
    private var visible = false
    var dragging = false
        private set
    private var grabX = 0f; private var grabY = 0f
    private val refresh = Runnable {
        synchronized(pending) { pending.copyInto(shown); visible = pendingShown }
        if (!dragging) place()
    }

    init {
        @SuppressLint("ClickableViewAccessibility")
        move.setOnTouchListener { v, e ->
            when (e.actionMasked) {
                MotionEvent.ACTION_DOWN -> {
                    dragging = true
                    grabX = e.x; grabY = e.y
                    v.isPressed = true
                    delete.visibility = View.GONE
                    drag(0, v.x + e.x - canvas.x, v.y + e.y - canvas.y)
                }
                MotionEvent.ACTION_MOVE -> if (dragging) {
                    val x = v.x + e.x; val y = v.y + e.y      // v.x az önceki kaymayı da içerir
                    v.x = x - grabX; v.y = y - grabY
                    drag(2, x - canvas.x, y - canvas.y)
                }
                // ACTION_POINTER_UP: tutan parmak kalktı, ikincisi hâlâ ekranda. Sürükleme biter; yoksa sıra 0'a geçen ikinci
                // parmak tutamağı kendi yerine sıçratırdı.
                MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL, MotionEvent.ACTION_POINTER_UP -> if (dragging && e.actionIndex == 0) {
                    drag(1, v.x + e.x - canvas.x, v.y + e.y - canvas.y)
                    v.isPressed = false
                    dragging = false
                    onMoved()
                    v.postDelayed(refresh, 60)     // son kare çizilsin: düğmeler şeklin yeni yerine geçer
                }
            }
            true
        }
    }

    /** GL iş parçacığı, her kareden sonra; box = null: seçim yok. */
    fun update(box: DoubleArray?) {
        synchronized(pending) {
            if (box == null && !pendingShown || box != null && pendingShown && box.contentEquals(pending)) return
            pendingShown = box != null
            box?.copyInto(pending)
        }
        move.removeCallbacks(refresh)
        move.post(refresh)
    }

    /** Alt şerit, liste ya da ipucu açılıp kapanınca yeniden yerleştirir. */
    fun relayout() { if (visible && !dragging) place() }

    private fun place() {
        val flags = shown[0].toInt()
        val free = if (visible && flags and 4 == 0) freeArea() else null
        val canMove = moveAllowed && flags and 1 != 0
        val canDelete = deleteAllowed && flags and 2 != 0
        val at = free?.let { (area, covers) -> spot(area, covers, if (canMove && canDelete) 2 else 1) }
        show(move, at != null && canMove, at)
        show(delete, at != null && canDelete, at?.let { if (canMove) PointF(it.x + (SIZE + GAP) * dp, it.y) else it })
    }

    private fun show(b: View, on: Boolean, at: PointF?) {
        if (on && at != null) { b.x = canvas.x + at.x; b.y = canvas.y + at.y }
        val v = if (on) View.VISIBLE else View.GONE
        if (b.visibility != v) b.visibility = v
    }

    /** Sol üst köşe: şeklin altı, üstü, sağı, solu; sığan ilk yer. Hiçbiri sığmazsa alanın altı. Şekil ekranda değilse null. */
    private fun spot(area: RectF, covers: List<RectF>, count: Int): PointF? {
        val w = (count * SIZE + (count - 1) * GAP) * dp; val h = SIZE * dp
        val box = RectF(shown[1].toFloat(), shown[2].toFloat(), shown[3].toFloat(), shown[4].toFloat())
        if (box.right < area.left || box.left > area.right || box.bottom < area.top || box.top > area.bottom) return null
        box.left = box.left.coerceAtLeast(area.left); box.right = box.right.coerceAtMost(area.right)
        box.top = box.top.coerceAtLeast(area.top); box.bottom = box.bottom.coerceAtMost(area.bottom)
        if (area.width() < w || area.height() < h) return null
        fun x(v: Float) = v.coerceIn(area.left, area.right - w)
        fun y(v: Float) = v.coerceIn(area.top, area.bottom - h)
        val far = AWAY * dp
        val cx = x(box.centerX() - w / 2); val cy = y(box.centerY() - h / 2)
        val spots = listOf(PointF(cx, box.bottom + far), PointF(cx, box.top - far - h), PointF(box.right + far, cy), PointF(box.left - far - w, cy))
        fun fits(p: PointF) = p.x >= area.left && p.x + w <= area.right && p.y >= area.top && p.y + h <= area.bottom &&
            covers.none { it.intersects(p.x, p.y, p.x + w, p.y + h) }
        return spots.firstOrNull(::fits) ?: PointF(x(area.left), y(area.bottom - h))
    }

    private companion object { const val SIZE = 56; const val GAP = 24; const val AWAY = 36 }
}
