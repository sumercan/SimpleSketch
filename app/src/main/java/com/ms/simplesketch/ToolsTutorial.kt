package com.ms.simplesketch

import android.graphics.PointF
import android.view.View
import org.json.JSONObject
import kotlin.math.abs
import kotlin.math.hypot

/**
 * "Yardımcı araçlar" alıştırması (1.2.0): Cetvel, Izgara, Snap, Ortho; basılı tutarak geri alma, çöp kutusuyla silme. Anahtarlar Görünüm
 * kartında olduğu için her adım önce o düğmeyi gösterir. Cetvelin kalıcı ayarına dokunmaz (bkz. MainActivity.setupViewCard).
 */
internal class ToolsTutorial(host: Host) : Tutorial(host, stepCount = 6) {

    private class Line(val x1: Double, val y1: Double, val x2: Double, val y2: Double) {
        val ends get() = listOf(x1 to y1, x2 to y2)
        fun straight() = abs(x2 - x1) < EPS || abs(y2 - y1) < EPS
        fun touches(o: Line) = ends.any { (x, y) -> o.ends.any { (ox, oy) -> hypot(x - ox, y - oy) < EPS } }
    }

    private var rulerWasOff = false
    /** O adımın aracı açılmadan önceki çizgi sayısı: yalnız sonra çizilenler sayılır. */
    private var linesBefore = 0
    private var cardTicks = 0

    override val editCommands get() = when (step) {
        4 -> UNDO
        else -> 0
    }

    override fun tick() {
        host.allowDelete(step == 5)
        val lines = readLines() ?: return
        when (step) {
            0 -> {
                val on = host.rulerRow.isSelected
                if (!on) rulerWasOff = true
                when {
                    on && rulerWasOff -> { complete(R.string.tools_ok_ruler); host.closeViewCard() }
                    !host.viewCardOpen -> show(host.btnView, ctx.getString(R.string.tools_open_view))
                    else -> show(host.rulerRow, ctx.getString(if (on) R.string.tools_ruler_off else R.string.tools_ruler_on))
                }
            }
            1 -> if (ready(host.gridRow, R.string.tools_grid_on, lines)) {
                if (lines.size > linesBefore) complete(R.string.tools_ok_grid)
                else { show(null, ctx.getString(R.string.tools_grid_draw)); showLine(target(0.25f, 0.6f), target(0.7f, 0.45f)) }
            }
            2 -> if (ready(host.snapRow, R.string.tools_snap_on, lines)) {
                val added = lines.drop(linesBefore)
                if (added.any { n -> lines.any { it !== n && it.touches(n) } }) { complete(R.string.tools_ok_snap); return }
                show(null, ctx.getString(if (added.isEmpty()) R.string.tools_snap_draw else R.string.tools_snap_retry))
                val from = lines.first().ends.mapNotNull { (x, y) -> host.worldToScreen(x, y) }
                    .maxByOrNull { p -> roomAround(p) } ?: return
                // Örnek çizgi var olanların üstünden geçmesin: ucuna ve ortasına birlikte bakılır.
                showLine(from, SPOTS.map { target(it.first, it.second) }.maxBy {
                    minOf(clearance(it, lines), 2 * clearance(PointF((from.x + it.x) / 2, (from.y + it.y) / 2), lines, axes = false))
                })
            }
            3 -> if (ready(host.orthoRow, R.string.tools_ortho_on, lines)) {
                if (lines.drop(linesBefore).any { it.straight() }) { complete(R.string.tools_ok_ortho); return }
                show(null, ctx.getString(R.string.tools_ortho_draw))
                // Parmak bilerek eğri gider, örnek çizgi düz kalır.
                val y = listOf(0.42f, 0.52f, 0.66f).maxBy { clearance(target(0.25f, it), lines) }
                showLine(target(0.25f, y), at(0.7f, y - 0.04f), target(0.7f, y))
            }
            4 -> when {
                host.nativeLib.getEditState() and REDO != 0 -> { linesBefore = lines.size; host.closeEditPopup(); complete(R.string.tools_ok_undo) }
                host.mode != 3 -> { show(null, ctx.getString(R.string.tools_leave_tool)); overlay.showTwoFingerTap() }
                host.editPopupOpen -> show(null, ctx.getString(R.string.tools_tap_undo))
                else -> askHold(R.string.tools_hold, lines)
            }
            5 -> when {
                lines.size < linesBefore -> complete(R.string.tools_ok_delete)
                host.nativeLib.getEditState() and SELECTED != 0 -> show(host.btnDelete, ctx.getString(R.string.tools_tap_delete))
                else -> {
                    show(null, ctx.getString(R.string.tools_select))
                    // Ortası ekranda en rahat dokunulan çizgi.
                    lines.mapNotNull { host.worldToScreen((it.x1 + it.x2) / 2, (it.y1 + it.y2) / 2) }
                        .maxByOrNull { roomAround(it) }?.let { overlay.showPoint(it, TutorialOverlay.Tap.SINGLE) }
                }
            }
            else -> finishPractice(Guide.TOOLS, ctx.getString(R.string.tools_finish))
        }
    }

    /** Çizilecek örnek çizgi; parmak modunda önce başlangıç, konunca bitiş gösterilir. */
    private fun showLine(from: PointF, to: PointF, end: PointF = to) {
        if (!host.fingerMode) overlay.showLine(from, to, end)
        else overlay.showAim(if (placedPoints == 0) listOf(from) else listOf(lastAim?.let(::onGrid) ?: from, end))
    }

    private fun askHold(text: Int, lines: List<Line>) {
        show(null, ctx.getString(text))
        overlay.showPoint(SPOTS.map { at(it.first, it.second) }.maxBy { clearance(it, lines) }, TutorialOverlay.Tap.HOLD)
    }

    /** Anahtar açık, kart kapalı ve Çizgi aracı seçili mi? Değilse sıradaki düğmeyi gösterir. */
    private fun ready(row: View, askOn: Int, lines: List<Line>): Boolean {
        if (!row.isSelected) {
            linesBefore = lines.size
            cardTicks = 0
            if (host.viewCardOpen) show(row, ctx.getString(askOn)) else show(host.btnView, ctx.getString(R.string.tools_open_view_again))
            return false
        }
        if (host.viewCardOpen) {        // açıldığı görülsün, sonra tuvali açmak için kart kapansın
            show(null, ctx.getString(askOn))
            row.alpha = 1f
            if (++cardTicks >= 4) host.closeViewCard()
            return false
        }
        if (host.mode == 2 && host.drawShape == LINE) return true
        if (host.shapePanelOpen) show(host.btnLine, ctx.getString(R.string.tools_pick_line))
        else show(host.btnDraw, ctx.getString(R.string.tutorial_pick_draw))
        return false
    }

    private fun at(fx: Float, fy: Float) = PointF(overlay.width * fx, overlay.height * fy)

    /** Çizilecek nokta: ızgara açıkken köşede durur, yoksa parmak hedefe gidince artı yandaki köşeye yapışıyordu (kullanıcı 2026-12-26). */
    private fun target(fx: Float, fy: Float) = onGrid(at(fx, fy))
    private fun onGrid(p: PointF) = if (host.gridRow.isSelected) host.gridCorner(p) ?: p else p

    /** Ucun ekran kenarına ve üstteki karta uzaklığı (görünür, rahat dokunulan ucu seçmek için). */
    private fun roomAround(p: PointF) =
        minOf(p.x, overlay.width - p.x, minOf(p.y - overlay.height * 0.3f, overlay.height * 0.75f - p.y))

    /** Ekranda p'nin çizgilere ve eksenlere en küçük uzaklığı (eksene dokunmak ekseni seçer). */
    private fun clearance(p: PointF, lines: List<Line>, axes: Boolean = true): Float {
        val o = host.worldToScreen(0.0, 0.0) ?: return 0f
        return lines.mapNotNull { l ->
            val a = host.worldToScreen(l.x1, l.y1); val b = host.worldToScreen(l.x2, l.y2)
            if (a == null || b == null) null else segmentDistance(p, a, b)
        }.plus(if (axes) listOf(abs(p.x - o.x), abs(p.y - o.y)) else emptyList()).minOrNull() ?: 0f
    }

    private fun segmentDistance(p: PointF, a: PointF, b: PointF): Float {
        val dx = b.x - a.x; val dy = b.y - a.y
        val len2 = dx * dx + dy * dy
        val t = if (len2 < 1f) 0f else (((p.x - a.x) * dx + (p.y - a.y) * dy) / len2).coerceIn(0f, 1f)
        return hypot(p.x - a.x - t * dx, p.y - a.y - t * dy)
    }

    private fun readLines(): List<Line>? = try {
        val shapes = JSONObject(host.nativeLib.saveProject()).getJSONArray("shapes")
        (0 until shapes.length()).map { shapes.getJSONObject(it) }.filter { it.getString("type") == "Line" }
            .map { Line(it.getDouble("x1"), it.getDouble("y1"), it.getDouble("x2"), it.getDouble("y2")) }
    } catch (_: Exception) { null }

    private companion object {
        const val LINE = 1              // DrawShape
        const val EPS = 1e-6
        const val UNDO = 1; const val REDO = 2; const val SELECTED = 4      // NativeLib.getEditState
        /** Boş yer adayları (ekran oranı): kartın altı, Görünüm düğmesinin ve şeridin üstü. */
        val SPOTS = listOf(0.25f to 0.42f, 0.5f to 0.42f, 0.78f to 0.42f, 0.25f to 0.55f, 0.78f to 0.55f,
                           0.25f to 0.68f, 0.45f to 0.68f, 0.66f to 0.68f)
    }
}
