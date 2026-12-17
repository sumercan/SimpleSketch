package com.ms.simplesketch

import android.graphics.PointF
import org.json.JSONObject
import java.math.BigDecimal
import java.math.RoundingMode
import kotlin.math.abs

/** "Deneyerek öğren": dikdörtgen çiz, iki ölçü ver, bir ölçüyü değiştir. */
internal class FirstDrawingTutorial(host: Host) : Tutorial(host, stepCount = 5) {

    private class Edge(val horizontal: Boolean, val mx: Double, val my: Double, val y: Double, val index: Int)
    private class Dim(val gcIndex: Int, val shapeIndex: Int, val value: Double)

    private var valuesBefore: List<Double> = emptyList()

    override fun tick() {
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
                edges.firstOrNull { it.index == dim.shapeIndex }?.let { e -> findLabel(e, dim.gcIndex)?.let { overlay.showPoint(it, TutorialOverlay.Tap.DOUBLE) } }
            }
            else -> finishCard(R.string.tutorial_finish, R.string.tutorial_next_tools) { host.startToolsTutorial() }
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
                edge?.let { e -> host.worldToScreen(e.mx, e.my)?.let { overlay.showPoint(it, TutorialOverlay.Tap.SINGLE) } }
            }
            host.dimensionPanelOpen -> show(host.btnDistance, ctx.getString(R.string.tutorial_pick_distance))
            else -> show(host.btnDimension, ctx.getString(if (step == 2) R.string.tutorial_pick_dimension else R.string.tutorial_pick_dimension_again))
        }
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
        const val RECTANGLE = 4         // DrawShape
        const val MODE_LENGTH = 12
    }
}
