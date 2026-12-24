package com.ms.simplesketch

import android.graphics.PointF
import org.json.JSONObject
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/**
 * "Seç, taşı, sil" alıştırması (1.3.0): basılı tutma menüsündeki Seç, taşıma okları, çöp kutusu, yeşil şeklin gizlenen
 * kısıtları ve Görünüm'deki "Kısıt ve ölçüler" satırı. Hiçbir ayarı kalıcı değiştirmez.
 */
internal class SelectTutorial(host: Host) : Tutorial(host, stepCount = 6) {

    private class Ring(val x: Double, val y: Double, val radius: Double, val fixed: Boolean)
    private var movedFrom: Ring? = null
    private var viewWasHidden = false

    override val editCommands get() = if (step == 0) SELECT_COMMAND else 0

    override fun tick() {
        val rings = readRings() ?: return
        val free = rings.firstOrNull { !it.fixed }
        val selected = host.nativeLib.getEditState() and SELECTED != 0
        host.allowMove(step == 2)
        host.allowDelete(step == 3)
        when (step) {
            0 -> when {
                host.selectAiming -> complete(R.string.select_ok_menu)
                host.editPopupOpen -> show(null, ctx.getString(R.string.select_tap_select))
                else -> { show(null, ctx.getString(R.string.select_hold)); host.worldToScreen(HOLD.first, HOLD.second)?.let { overlay.showPoint(it, TutorialOverlay.Tap.HOLD) } }
            }
            1 -> when {
                selected -> { movedFrom = free; complete(R.string.select_ok_selected) }
                !host.selectAiming -> previousStep()
                free != null -> {
                    show(null, ctx.getString(if (host.penInUse) R.string.select_aim_pen else R.string.select_aim))
                    rim(free, 45.0)?.let { if (host.penInUse) overlay.showPoint(it, TutorialOverlay.Tap.SINGLE) else overlay.showAim(listOf(it)) }
                }
            }
            2 -> {
                val from = movedFrom ?: free.also { movedFrom = it } ?: return
                when {
                    host.movingSelection || free == null -> return
                    hypot(free.x - from.x, free.y - from.y) > MOVED_ENOUGH -> complete(R.string.select_ok_moved, 1800L)
                    !selected -> selectAgain(free)
                    else -> show(host.btnMove, ctx.getString(R.string.select_move_it))
                }
            }
            3 -> when {
                free == null -> complete(R.string.select_ok_deleted)
                !selected -> selectAgain(free)
                else -> show(host.btnDelete, ctx.getString(R.string.select_delete_it))
            }
            4 -> {
                if (host.constraintView != ConstraintView.AUTO) host.showConstraintsAs(ConstraintView.AUTO)
                if (selected) { complete(R.string.select_ok_green, 2600L); return }
                show(null, ctx.getString(R.string.select_green))
                rings.firstOrNull { it.fixed }?.let { r -> rim(r, 45.0)?.let { overlay.showPoint(it, TutorialOverlay.Tap.SINGLE) } }
            }
            5 -> {
                if (host.constraintView == ConstraintView.HIDE_ALL) viewWasHidden = true
                when {
                    viewWasHidden && host.constraintView == ConstraintView.SHOW_ALL -> { complete(R.string.select_ok_view, 1800L); host.closeViewCard() }
                    !host.viewCardOpen -> show(host.btnView, ctx.getString(R.string.tools_open_view))
                    else -> show(host.constraintViewRow, ctx.getString(if (viewWasHidden) R.string.select_view_show else R.string.select_view_hide))
                }
            }
            else -> finishPractice(Guide.SELECT, ctx.getString(R.string.select_finish))
        }
    }

    /** Seçim kayboldu (iki parmak, boş yere dokunma): bu adımda doğrudan daireye dokunup yeniden seçilir. */
    private fun selectAgain(ring: Ring) {
        show(null, ctx.getString(R.string.select_again))
        rim(ring, 45.0)?.let { overlay.showPoint(it, TutorialOverlay.Tap.SINGLE) }
    }

    override fun touchTarget(p: PointF): PointF? {
        if (busy) return null
        val rings = readRings() ?: return null
        val selected = host.nativeLib.getEditState() and SELECTED != 0
        return when (step) {
            0 -> if (host.selectAiming) null else host.worldToScreen(HOLD.first, HOLD.second)?.takeIf { near(it, p) }.also { if (it == null) nudge(R.string.select_nudge_empty) }
            1 -> if (host.penInUse) onRing(rings.firstOrNull { !it.fixed }, p) else p      // artının yeri aimTarget'ta denetlenir
            2, 3 -> if (selected) { nudge(R.string.lesson_nudge_button); null } else onRing(rings.firstOrNull { !it.fixed }, p)
            4 -> onRing(rings.firstOrNull { it.fixed }, p)
            else -> { nudge(R.string.lesson_nudge_button); null }
        }
    }

    override fun aimTarget(p: PointF): PointF? =
        if (busy || step != 1) null else onRing(readRings()?.firstOrNull { !it.fixed }, p)

    private fun near(a: PointF, b: PointF) = hypot(a.x - b.x, a.y - b.y) <= REACH_DP * dp

    /** Dairenin çizgisinin [p]'ye en yakın yeri; uzaksa null ve kart titrer. */
    private fun onRing(ring: Ring?, p: PointF): PointF? {
        val best = ring?.let { r -> (0 until 360 step 10).mapNotNull { rim(r, it.toDouble()) }.minByOrNull { hypot(it.x - p.x, it.y - p.y) } }
        return best?.takeIf { near(it, p) }.also { if (it == null) nudge(R.string.select_nudge_ring) }
    }

    private fun rim(ring: Ring, degrees: Double) = Math.toRadians(degrees).let { host.worldToScreen(ring.x + ring.radius * cos(it), ring.y + ring.radius * sin(it)) }

    private fun readRings(): List<Ring>? = try {
        if (!host.sceneReady) null else {
            val root = JSONObject(host.nativeLib.saveProject())
            val shapes = root.getJSONArray("shapes"); val geo = root.getJSONArray("geometric")
            val fixed = (0 until geo.length()).map { geo.getJSONObject(it).getInt("index") }.toSet()
            (0 until shapes.length()).mapNotNull { i ->
                val s = shapes.getJSONObject(i)
                if (s.getString("type") != "Ring") null else Ring(s.getDouble("x"), s.getDouble("y"), s.getDouble("radius"), i in fixed)
            }
        }
    } catch (_: Exception) { null }

    companion object {
        /** İki çizgi arasında serbest bir daire (taşınıp silinecek) ve ölçüleri tamam, yeşil bir daire. */
        const val SCENE = """{"shapes":[
            {"type":"Ring","x":-45,"y":22,"radius":14,"segments":64,"thickness":1,"r":0.7,"g":0.7,"b":0.7},
            {"type":"Ring","x":45,"y":-22,"radius":20,"segments":64,"thickness":1,"r":0.7,"g":0.7,"b":0.7},
            {"type":"Line","x1":-82,"y1":44,"x2":-14,"y2":44,"thickness":1,"r":0.7,"g":0.7,"b":0.7}],
            "geometric":[{"index":1,"type":"fixed_point","gripA":"CENTER_POINT_RING","value":45,"valueY":-22},{"index":1,"type":"radius","value":20}],
            "coincident":[],"intersections":[]}"""
        const val SELECT_COMMAND = 1 shl 30     // getEditState'te böyle bir bit yok: Geri / İleri Al soluk kalır
        private val HOLD = 45.0 to 35.0
        private const val SELECTED = 4          // NativeLib.getEditState
        private const val MOVED_ENOUGH = 8.0
        private const val REACH_DP = 36
    }
}
