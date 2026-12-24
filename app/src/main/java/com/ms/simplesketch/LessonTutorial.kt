package com.ms.simplesketch

import android.graphics.PointF
import android.os.SystemClock
import org.json.JSONObject
import kotlin.math.hypot

/** Tek aracın alıştırması ([Lesson]); her [Phase] bir adım. */
internal class LessonTutorial(host: Host, private val lesson: Lesson) : Tutorial(host, stepCount = lesson.phases.size) {

    private var dragStep = -1
    private var dragFrom = 0.0 to 0.0
    private var followFrom = 0.0 to 0.0
    private var listOpenTicks = 0

    override fun stepLabel(): String {
        val all = lesson.group.lessons
        return ctx.getString(R.string.lesson_step, ctx.getString(lesson.title), all.indexOf(lesson) + 1, all.size)
    }

    override fun tick() {
        val scene = readScene() ?: return
        host.allowMove(lesson.phases.getOrNull(step) is Phase.Move)
        when (val phase = lesson.phases.getOrNull(step)) {
            is Phase.Use -> {
                suggestedValue = phase.value
                if (phase.done(scene)) { complete(phase.ok); showResult(scene); return }
                if (!toolReady()) return
                val tap = nextTap(phase, scene)
                show(null, if (phase.value == null) ctx.getString(tap.text) else ctx.getString(tap.text, phase.value))
                point(scene, tap.spot, TutorialOverlay.Tap.SINGLE)
            }
            is Phase.Drag -> {
                val now = phase.spot(scene) ?: return
                val other = phase.follow(scene) ?: return
                if (dragStep != step) { dragStep = step; dragFrom = now; followFrom = other; host.exitTool() }
                if (!touching && distance(now, dragFrom) > DRAG_ENOUGH && distance(other, followFrom) > DRAG_ENOUGH) { complete(phase.ok, 2600L); return }
                show(null, ctx.getString(phase.text))
                val from = host.worldToScreen(now.first, now.second) ?: return
                val to = host.worldToScreen(now.first + phase.dx, now.second + phase.dy) ?: return
                overlay.showLine(from, to)
            }
            is Phase.Move -> {
                if (host.movingSelection) return
                val a = phase.a(scene) ?: return
                val b = phase.b(scene) ?: return
                if (dragStep != step) { dragStep = step; dragFrom = a; followFrom = b; host.exitTool() }
                when {
                    distance(a, dragFrom) > DRAG_ENOUGH && distance(b, followFrom) > DRAG_ENOUGH -> complete(phase.ok, 2600L)
                    scene.selected < phase.selected -> { dragStep = -1; previousStep() }
                    else -> show(host.btnMove, ctx.getString(phase.text))
                }
            }
            is Phase.Draw -> {
                suggestedValue = phase.value
                if (touching) return
                val stroke = strokes(phase).firstOrNull { !it.done(scene) }
                if (stroke == null) { complete(phase.ok, 1800L); showResult(scene); return }
                if (aims(phase)) releasedAt = 0L        // yanlış yere nokta konmaz (aimTarget): baştan almaya gerek yok
                else checkRelease(scene, phase, stroke)
                if (!toolReady(phase)) return
                show(null, ctx.getString(stroke.text))
                val path = stroke.path.mapNotNull { screen(scene, it) }
                if (aims(phase) && stroke.text != R.string.lesson_polyline_aim_3) { if (path.isNotEmpty()) overlay.showAim(path, stroke.ghost) }
                else if (path.size == 1) overlay.showPoint(path[0], TutorialOverlay.Tap.SINGLE) else overlay.showStroke(path, stroke.ghost)
            }
            is Phase.ConstructionOn ->
                if (host.constructionMode) complete(phase.ok, 1800L)
                else if (!host.panelOpen(lesson.group)) openPanel()
                else show(host.shapeButton(-1), ctx.getString(phase.text))
            is Phase.TapLabel -> {
                if (phase.done(scene)) { complete(phase.ok); return }
                if (!toolReady()) return
                show(null, ctx.getString(phase.text))
                label(scene, phase)?.let { overlay.showPoint(it, TutorialOverlay.Tap.SINGLE) }
            }
            is Phase.OpenList ->
                if (host.constraintListOpen) { if (++listOpenTicks > 2) complete(R.string.lesson_ok_list) }
                else show(host.btnConstraintList, ctx.getString(phase.text))
            is Phase.InList ->
                if (phase.done(scene)) complete(phase.ok)
                else if (!host.constraintListOpen) show(host.btnConstraintList, ctx.getString(R.string.lesson_list_1))
                else show(null, ctx.getString(phase.text))
            null -> {
                finishPractice(lesson, ctx.getString(R.string.lesson_finish, ctx.getString(lesson.title), ctx.getString(lesson.sub)))
                showResult(scene)
            }
        }
    }

    /** Hazır sahne bir sonraki karede yüklenir; o zamana dek null. */
    private fun readScene() = try {
        if (host.sceneReady) LessonScene(JSONObject(host.nativeLib.saveProject()), host.nativeLib.getEditState()) else null
    } catch (_: Exception) { null }

    private fun nextTap(phase: Phase.Use, scene: LessonScene) = phase.taps[scene.selected.coerceIn(0, phase.taps.size - 1)]

    /** Hareket bitti ama istenen çizilmedi (kısa kaldı, çoklu çizgi erken bitti): sahne baştan yüklenir, nasıl yapılacağı söylenir. */
    private fun checkRelease(scene: LessonScene, phase: Phase.Draw, stroke: Stroke) {
        // Şekil parmak kalktıktan sonraki karede oluşur.
        if (releasedAt == 0L || SystemClock.uptimeMillis() - releasedAt < 350L) return
        releasedAt = 0L
        val touched = touchedStroke ?: return
        if (phase.strokes.indexOf(stroke) > phase.strokes.indexOf(touched)) return      // o hareket işini yaptı, sıradakine geçildi
        if (phase.shape >= 0 && (scene.shapeCount > 0 || scene.sequenceActive)) host.nativeLib.loadPracticeScene(lesson.scene)
        nudge(if (touched.path.size == 1) R.string.lesson_nudge_tap else R.string.lesson_nudge_stroke)
    }
    private var touchedStroke: Stroke? = null

    /** Yalnız istenen yer çalışır: başka yere dokunuş araçtan çıkarır, şekli kaydırır ya da yanlış ölçü verirdi. Yakına düşen
     *  parmak hedefin üstüne oturtulur. */
    override fun touchTarget(p: PointF): PointF? {
        if (busy) return null
        val phase = lesson.phases.getOrNull(step) ?: return null
        val scene = readScene() ?: return null
        val spots: List<PointF> = when (phase) {
            is Phase.Use, is Phase.TapLabel -> {
                if (host.mode != lesson.mode) { nudge(R.string.lesson_nudge_button); return null }
                if (host.fingerMode) return p       // seçilecek yer kalkışta belli olur: aimTarget
                tapSpots(phase, scene)
            }
            is Phase.Drag -> if (dragStep == step) listOfNotNull(screen(scene, phase.spot)) else return null
            is Phase.Draw -> {
                if (!toolSelected(phase)) { nudge(R.string.lesson_nudge_button); return null }
                if (aims(phase)) return p       // parmak her yere inebilir; konan nokta aimTarget'ta denetlenir
                val stroke = phase.strokes.firstOrNull { !it.done(scene) } ?: return null
                touchedStroke = stroke
                listOfNotNull(screen(scene, stroke.path[0]))
            }
            is Phase.Move -> { nudge(R.string.lesson_nudge_drag); return null }
            is Phase.OpenList, is Phase.ConstructionOn -> { nudge(R.string.lesson_nudge_button); return null }
            is Phase.InList -> return null
        }
        val near = nearest(spots, p)
        if (near == null) nudge(if (phase is Phase.Drag || (phase is Phase.Draw && (touchedStroke?.path?.size ?: 0) > 1)) R.string.lesson_nudge_drag else R.string.lesson_nudge_tap)
        return near
    }

    private fun tapSpots(phase: Phase, scene: LessonScene) =
        if (phase is Phase.Use) nextTap(phase, scene).zone.mapNotNull { screen(scene, it) } else listOfNotNull(label(scene, phase as Phase.TapLabel))

    private fun nearest(spots: List<PointF>, p: PointF) =
        spots.minByOrNull { hypot(it.x - p.x, it.y - p.y) }?.takeIf { hypot(it.x - p.x, it.y - p.y) <= REACH_DP * dp }

    private fun aims(phase: Phase.Draw) = host.fingerMode && phase.shape >= 0
    private fun strokes(phase: Phase.Draw) = if (aims(phase)) phase.aimStrokes else phase.strokes

    override fun aimTarget(p: PointF): PointF? {
        if (busy) return null
        val phase = lesson.phases.getOrNull(step) ?: return null
        val scene = readScene() ?: return null
        if (phase is Phase.Use || phase is Phase.TapLabel)
            return nearest(tapSpots(phase, scene), p).also { if (it == null) nudge(R.string.lesson_nudge_tap) }
        if (phase !is Phase.Draw) return null
        val target = strokes(phase).firstOrNull { !it.done(scene) }?.let { screen(scene, it.path.last()) } ?: return null
        if (hypot(target.x - p.x, target.y - p.y) <= REACH_DP * dp) return target
        nudge(R.string.lesson_nudge_aim)
        return null
    }

    private fun screen(scene: LessonScene, spot: Spot) = spot(scene)?.let { (x, y) -> host.worldToScreen(x, y) }

    private fun label(scene: LessonScene, phase: Phase.TapLabel) =
        phase.spot(scene)?.let { (x, y) -> findDimensionLabel(x, y, horizontal = true, scene.indexOf(phase.type)) }

    private fun showResult(scene: LessonScene) { lesson.result?.let { point(scene, it, TutorialOverlay.Tap.NONE) } }

    private fun point(scene: LessonScene, spot: Spot, tap: TutorialOverlay.Tap) {
        screen(scene, spot)?.let { overlay.showPoint(it, tap) }
    }

    private fun toolSelected(phase: Phase?) = host.mode == lesson.mode && (phase !is Phase.Draw || phase.shape < 0 || host.drawShape == phase.shape)

    /** Araç seçili mi? Değilse önce şeridi, sonra aracı gösterir. */
    private fun toolReady(phase: Phase.Draw? = null): Boolean {
        if (toolSelected(phase)) return true
        if (!host.panelOpen(lesson.group)) { openPanel(); return false }
        val drawing = phase != null && phase.shape >= 0
        val name = ctx.getString(if (lesson == Lesson.CONSTRUCTION) R.string.shape_line else lesson.title)
        show(if (drawing) host.shapeButton(phase!!.shape) else host.toolButton(lesson),
            ctx.getString(phase?.pick ?: R.string.lesson_pick_tool, name, phase?.value ?: 0))
        return false
    }

    private fun openPanel() = show(host.panelButton(lesson.group), ctx.getString(when (lesson.group) {
        LessonGroup.DRAWING -> R.string.lesson_open_drawing
        LessonGroup.CONSTRAINTS -> R.string.lesson_open_constraints
        LessonGroup.DIMENSIONS -> R.string.lesson_open_dimensions
        LessonGroup.EDITING -> R.string.lesson_open_editing
    }))

    private companion object {
        const val DRAG_ENOUGH = 12.0      // dünya birimi
        const val REACH_DP = 36           // hedeften bu kadar uzağa kadar dokunuş kabul
    }
}
