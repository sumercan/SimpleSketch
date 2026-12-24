package com.ms.simplesketch

import android.graphics.PointF
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.view.MotionEvent
import kotlin.math.hypot

/**
 * Parmak modu (Ayarlar → Çizim biçimi; 2026-12-23, kullanıcı: "çizim parmağın altında kalıyor").
 *
 * Çizim araçlarında: parmak basılı kalınca ya da kayınca, [OFFSET_DP] yukarısında artı belirir; nokta parmak KALKINCA
 * artının ucuna konur. Kısa dokunuş noktayı doğrudan parmağın değdiği yere koyar (artı hiç görünmez). Şekillerin nokta
 * sırası çekirdekte: DrawingManager::aim. Kısıtlama, ölçü ve düzenleme araçlarında aynı jest SEÇER: artının altındaki
 * parlar, kaldırınca seçilir (GLESRenderer::aimTouch, core/AimTarget.cpp). Basılı tutma menüsündeki Seç de aynı yolu kullanır.
 * Araç seçili değilken bir UÇ sürüklenirse uç da parmağın üstüne süzülür ([lift]).
 *
 * Telefonun tanıdığı kalem (S Pen) ve fare bu yola girmez: ucu zaten görünür.
 */
internal class FingerAim(density: Float, private val slop: Float, private val send: (phase: Int, x: Float, y: Float) -> Unit) {
    private val offset = OFFSET_DP * density
    private val handler = Handler(Looper.getMainLooper())
    private val showCross = Runnable { begin() }
    private var x = 0f; private var y = 0f
    private var downX = 0f; private var downY = 0f
    private var aiming = false
    private class Sample(val time: Long, val x: Float, val y: Float)
    private val trail = ArrayDeque<Sample>()

    /** Bu jest nişan alma jesti mi (iniş anında belirlenir, parmak kalkana dek sürer). */
    var active = false
        private set

    /** Alıştırma: konacak noktayı denetler; null = konmasın, başka nokta = oraya otursun. */
    var filter: ((PointF) -> PointF?)? = null

    fun down(px: Float, py: Float) {
        active = true; aiming = false
        x = px; y = py; downX = px; downY = py
        trail.clear(); remember()
        handler.postDelayed(showCross, TAP_MS)
    }

    fun move(px: Float, py: Float) {
        if (!active) return
        x = px; y = py
        remember()
        if (aiming) send(MOVE, x, y - offset)
        else if (hypot(x - downX, y - downY) > slop) begin()
    }

    fun up(px: Float, py: Float) {
        if (!active) return
        handler.removeCallbacks(showCross)
        active = false
        val at = if (aiming) steadyPoint().apply { y -= offset } else PointF(px, py)
        val to = filter?.let { it(at) } ?: if (filter == null) at else null
        when {
            to != null -> send(if (aiming) PLACE else TAP, to.x, to.y)
            aiming -> send(ABORT, 0f, 0f)
        }
        aiming = false
    }

    private fun remember() {
        val now = SystemClock.uptimeMillis()
        trail.addLast(Sample(now, x, y))
        while (trail.size > 2 && trail[1].time <= now - LIFT_MS) trail.removeFirst()
    }

    /**
     * Konacak nokta GÖRÜLEN artıdır, kalkış olayının koordinatı değil. Parmak kalkarken yuvarlanıp birkaç piksel kayar:
     * son [LIFT_MS] içindeki küçük kayma sayılmaz; büyükse kullanıcı gerçekten hareket ediyordur, son görülen yer alınır.
     */
    private fun steadyPoint(): PointF {
        val before = SystemClock.uptimeMillis() - LIFT_MS
        val s = trail.lastOrNull { it.time <= before } ?: return PointF(x, y)
        return if (hypot(s.x - x, s.y - y) <= slop) PointF(s.x, s.y) else PointF(x, y)
    }

    /** İkinci parmak indi ya da sistem dokunuşu aldı: konmuş noktalar kalır, bu jest nokta koymaz. */
    fun abort() {
        handler.removeCallbacks(showCross)
        if (aiming) send(ABORT, 0f, 0f)
        active = false; aiming = false
    }

    private fun begin() {
        handler.removeCallbacks(showCross)
        aiming = true
        send(BEGIN, x, y - offset)
    }

    // ── Uç sürükleme ──
    private var liftFrom: PointF? = null
    private var lifted = 0f

    fun startLift(px: Float, py: Float) { liftFrom = PointF(px, py); lifted = 0f }
    fun endLift() { liftFrom = null; lifted = 0f }

    /** Ucun parmaktan ne kadar yukarıda olacağı. Kayılan yolun YARISI kadar artar: aşağı çekerken de uç hep parmakla aynı
     *  yöne gider; geri dönünce azalmaz. */
    fun lift(px: Float, py: Float): Float {
        val from = liftFrom ?: return 0f
        lifted = maxOf(lifted, minOf(offset, (hypot(px - from.x, py - from.y) - slop) / 2))
        return lifted
    }

    companion object {
        const val OFFSET_DP = 64f
        private const val TAP_MS = 200L
        private const val LIFT_MS = 60L
        // DrawingManager::AimPhase
        private const val BEGIN = 0; private const val MOVE = 1; private const val PLACE = 2; private const val ABORT = 3; private const val TAP = 4

        fun isFinger(e: MotionEvent) = e.getToolType(0).let { it == MotionEvent.TOOL_TYPE_FINGER || it == MotionEvent.TOOL_TYPE_UNKNOWN }
    }
}
