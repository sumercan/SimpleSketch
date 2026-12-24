package com.ms.simplesketch

import org.json.JSONArray
import org.json.JSONObject
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/**
 * Araç alıştırmalarının İÇERİĞİ (2026-12-22, kullanıcı isteği: araçların ne yaptığı bilinmiyor). Her araç 10-20
 * saniyelik ayrı bir alıştırma: şekil hazır gelir, kullanıcı yalnız o aracı dener. Çalıştıran: [LessonTutorial]; liste: [LessonsActivity].
 *
 * Koordinatlar dünya birimi; görünüm sabit (NativeLib.loadPracticeScene): orijin tuvalin ortasında, 360dp'de x ±95 görünür. Kart üstte,
 * araç şeridi altta kaldığı için |y| <= 60. Uçlar birbirine ve eksenlere 10 birimden yakın olmasın (dokunma payı 5).
 */
internal class LessonScene(root: JSONObject, editState: Int = 0) {
    private val shapes: JSONArray = root.getJSONArray("shapes")
    private val constraints: JSONArray = root.optJSONArray("geometric") ?: JSONArray()
    val constraintCount get() = constraints.length()
    val joints = root.optJSONArray("coincident")?.length() ?: 0
    val intersections = root.optJSONArray("intersections")?.length() ?: 0

    /** NativeLib.getEditState bitleri. */
    val selected = (editState shr 3) and 255
    /** Yayın merkezi kondu ya da çoklu çizgi sürüyor. */
    val sequenceActive = editState and (1 shl 11) != 0
    /** Parmak modu: yarım şeklin konmuş nokta sayısı. */
    val placed = (editState shr 12) and 3
    val shapeCount get() = shapes.length()

    fun shape(i: Int): JSONObject? = shapes.optJSONObject(i)
    fun all(type: String) = (0 until shapes.length()).map { shapes.getJSONObject(it) }.filter { it.getString("type") == type }
    fun has(vararg types: String) = (0 until constraints.length()).any { constraints.getJSONObject(it).getString("type") in types }
    fun indexOf(type: String) = (0 until constraints.length()).firstOrNull { constraints.getJSONObject(it).getString("type") == type } ?: -1
}

private val ARC_PATH: List<Spot> = (0..12).map { i -> polar(-10, -25, 50, 10.0 * i) }

/** Sahnede dokunulacak yer; şeklin O ANKİ konumundan hesaplanır. */
internal typealias Spot = (LessonScene) -> Pair<Double, Double>?

/** [spot]: işaretin yeri; [zone]: kabul edilen yerler (o şeklin başka yerine dokunmak da olur, bkz. LessonTutorial.touchTarget). */
internal class Tap(val text: Int, val spot: Spot, val zone: List<Spot> = listOf(spot))

/** Tek parmak hareketi: [path] tek noktaysa dokunuş, çoksa basıp sürükleme. [done] olmadan bitmez; eksik çizilirse sahne baştan yüklenir. */
internal class Stroke(val text: Int, val path: List<Spot>, val ghost: TutorialOverlay.Ghost = TutorialOverlay.Ghost.PATH,
    /** Parmak modunda aynı hareket (boşsa [aimed] kendisi böler): */ val aim: List<Stroke> = emptyList(), val done: (LessonScene) -> Boolean) {

    /** Parmak modu ([FingerAim]): sürükleme iki noktaya bölünür. Hedef her zaman [path]'in SONUDUR. */
    fun aimed(): List<Stroke> = when {
        aim.isNotEmpty() -> aim
        path.size == 1 -> listOf(Stroke(R.string.lesson_aim_point, path, done = done))
        else -> listOf(Stroke(R.string.lesson_aim_start, path.take(1)) { it.placed >= 1 || done(it) },
                       Stroke(R.string.lesson_aim_end, path, ghost, done = done))
    }
}

internal sealed interface Phase {
    /** Aracı seçtirir, sırayla dokundurur. [value]: değer diyaloğunda yazılacak sayı. */
    class Use(val taps: List<Tap>, val ok: Int, val value: Int? = null, val done: (LessonScene) -> Boolean) : Phase
    /** Araçtan çıkıp şekli sürükletir: kısıtın korunduğu görülsün. [follow]: birlikte oynaması GEREKEN öbür nokta; oynamadan ✓ verilmez. */
    class Drag(val text: Int, val spot: Spot, val dx: Double, val dy: Double, val follow: Spot = spot,
        val ok: Int = R.string.lesson_ok_drag) : Phase
    /** Seçili şekilleri taşıma oklarıyla taşıtır; [a] ve [b] birlikte yer değiştirmeli. [selected] kadar şekil seçili değilse önceki adıma dönülür. */
    class Move(val text: Int, val a: Spot, val b: Spot, val ok: Int, val selected: Int) : Phase
    /** Tuvalde sürükletir (çizim araçları, Kutu Seç). [shape]: çizim aracının native DrawShape'i, -1 = dersin kendi aracı. */
    class Draw(val shape: Int, val strokes: List<Stroke>, val ok: Int, val value: Int? = null, val pick: Int = R.string.lesson_pick_tool) : Phase {
        val aimStrokes by lazy { strokes.flatMap { it.aimed() } }
    }
    /** Yardımcı Mod düğmesini açtırır. */
    class ConstructionOn(val text: Int, val ok: Int) : Phase
    /** Aracı seçtirip ölçünün SAYISINA dokundurur (yeri native'den aranır). */
    class TapLabel(val text: Int, val type: String, val spot: Spot, val ok: Int, val done: (LessonScene) -> Boolean) : Phase
    class OpenList(val text: Int) : Phase
    class InList(val text: Int, val ok: Int, val done: (LessonScene) -> Boolean) : Phase
}

internal enum class LessonGroup(val title: Int, val sub: Int, val intro: Int, val icon: Int) {
    DRAWING(R.string.lessons_drawing, R.string.lessons_drawing_sub, R.string.lessons_drawing_intro, R.drawable.ic_polyline),
    CONSTRAINTS(R.string.lessons_constraints, R.string.lessons_constraints_sub, R.string.lessons_constraints_intro, R.drawable.ic_tangent),
    DIMENSIONS(R.string.lessons_dimensions, R.string.lessons_dimensions_sub, R.string.lessons_dimensions_intro, R.drawable.ic_distance),
    EDITING(R.string.lessons_editing, R.string.lessons_editing_sub, R.string.lessons_editing_intro, R.drawable.ic_trim);

    val lessons get() = Lesson.entries.filter { it.group == this }
}

/** [button]: aracın kendi şeridindeki sırası, [mode]: MainActivity.setMode numarası (setup…Buttons); çizimde düğme [Phase.Draw.shape]'ten bulunur. */
internal enum class Lesson(
    val group: LessonGroup, val button: Int, val mode: Int, override val icon: Int, override val title: Int, override val sub: Int,
    val scene: String, val phases: List<Phase>,
    /** Bitince halkayla gösterilecek küçük sonuç (gözden kaçmasın). */
    val result: Spot? = null,
) : Practice {
    HORIZONTAL(LessonGroup.CONSTRAINTS, 3, 7, R.drawable.ic_horizontal, R.string.tool_horizontal, R.string.lesson_horizontal_sub,
        scene(line(-60, 5, 55, 45)), listOf(
            Phase.Use(listOf(tapLine(R.string.lesson_horizontal_1, 0, 0.7)), R.string.lesson_ok_constraint) { it.has("horizontal") },
            Phase.Drag(R.string.lesson_horizontal_drag, end(0, 2), -5.0, -45.0))),
    VERTICAL(LessonGroup.CONSTRAINTS, 4, 8, R.drawable.ic_vertical, R.string.tool_vertical, R.string.lesson_vertical_sub,
        scene(line(20, -45, 50, 50)), listOf(
            Phase.Use(listOf(tapLine(R.string.lesson_vertical_1, 0, 0.7)), R.string.lesson_ok_constraint) { it.has("vertical") },
            Phase.Drag(R.string.lesson_vertical_drag, end(0, 2), 30.0, -5.0))),
    COINCIDENT(LessonGroup.CONSTRAINTS, 0, 20, R.drawable.ic_point_on_shape, R.string.tool_coincident, R.string.lesson_coincident_sub,
        scene(line(-70, -30, -25, 35), line(25, 45, 70, -30)), listOf(
            Phase.Use(listOf(Tap(R.string.lesson_coincident_1, end(0, 2)), Tap(R.string.lesson_coincident_2, end(1, 1))),
                R.string.lesson_ok_joined) { it.joints > 0 },
            Phase.Drag(R.string.lesson_coincident_drag, end(0, 2), 25.0, -40.0, follow = end(1, 1)))),
    PARALLEL(LessonGroup.CONSTRAINTS, 5, 9, R.drawable.ic_parallel, R.string.tool_parallel, R.string.lesson_parallel_sub,
        scene(line(-60, 20, 60, 50), line(-60, -20, 60, -50), constraints = fixedStart(0, -60, 20) + "," + fixedStart(1, -60, -20)), listOf(
            Phase.Use(listOf(tapLine(R.string.lesson_parallel_1, 0, 0.7), tapLine(R.string.lesson_parallel_2, 1, 0.7)),
                R.string.lesson_ok_constraint) { it.has("parallel") },
            Phase.Drag(R.string.lesson_parallel_drag, end(0, 2), 0.0, -45.0, follow = end(1, 2)))),
    EQUAL(LessonGroup.CONSTRAINTS, 6, 10, R.drawable.ic_equal_length, R.string.tool_equal_length, R.string.lesson_equal_sub,
        scene(line(-70, 40, 60, 40), line(-70, -35, -25, -35), constraints = fixedStart(0, -70, 40) + "," + fixedStart(1, -70, -35)), listOf(
            Phase.Use(listOf(tapLine(R.string.lesson_equal_1, 0, 0.7), tapLine(R.string.lesson_equal_2, 1, 0.75)),
                R.string.lesson_ok_constraint) { it.has("equal_length") },
            Phase.Drag(R.string.lesson_equal_drag, end(0, 2), -45.0, 0.0, follow = end(1, 2)))),
    TANGENT(LessonGroup.CONSTRAINTS, 2, 11, R.drawable.ic_tangent, R.string.tool_tangent, R.string.lesson_tangent_sub,
        scene(line(-75, -50, 75, -50), ring(-35, -15, 20)), listOf(
            Phase.Use(listOf(tapLine(R.string.lesson_tangent_1, 0, 0.75), tapRim(R.string.lesson_tangent_2, 1)),
                R.string.lesson_ok_constraint) { it.has("tangent") },
            Phase.Drag(R.string.lesson_tangent_drag, center(1), 60.0, 30.0))),
    SYMMETRIC(LessonGroup.CONSTRAINTS, 7, 32, R.drawable.ic_symmetric, R.string.tool_symmetric, R.string.lesson_symmetric_sub,
        scene(ring(-55, 35, 12), ring(35, 15, 12)), listOf(
            Phase.Use(listOf(Tap(R.string.lesson_symmetric_1, center(0)), Tap(R.string.lesson_symmetric_2, center(1)),
                tapYAxis(R.string.lesson_symmetric_3, -40)), R.string.lesson_ok_constraint) { it.has("symmetric") },
            Phase.Drag(R.string.lesson_symmetric_drag, center(0), 25.0, -50.0, follow = center(1)))),
    FIXED_POINT(LessonGroup.CONSTRAINTS, 8, 31, R.drawable.ic_fixed_point, R.string.tool_fixed_point, R.string.lesson_fixed_sub,
        scene(ring(35, 30, 20)), listOf(
            Phase.Use(listOf(Tap(R.string.lesson_fixed_1, center(0))), R.string.lesson_ok_fixed) { it.has("fixed_point") })),
    INTERSECTION(LessonGroup.CONSTRAINTS, 1, 5, R.drawable.ic_intersection, R.string.tool_intersection, R.string.lesson_intersection_sub,
        scene(line(-50, -40, 65, 45), line(-50, 45, 65, -30)), listOf(
            Phase.Use(listOf(tapLine(R.string.lesson_intersection_1, 0, 0.85, avoid = 0.35..0.7), tapLine(R.string.lesson_intersection_2, 1, 0.85, avoid = 0.35..0.7)),
                R.string.lesson_ok_intersection) { it.intersections > 0 }),
        result = { 11.07 to 5.14 }),
    DELETE_CONSTRAINT(LessonGroup.CONSTRAINTS, 9, 18, R.drawable.ic_delete_constraint, R.string.tool_delete_constraint, R.string.lesson_delete_sub,
        scene(line(-80, 25, 40, 25), constraints = LENGTH_120), listOf(
            Phase.TapLabel(R.string.lesson_delete_1, "length", on(0, 0.5), R.string.lesson_ok_deleted) { it.constraintCount == 0 })),
    CONSTRAINT_LIST(LessonGroup.CONSTRAINTS, -1, 3, R.drawable.ic_constraint_list, R.string.lesson_list_title, R.string.lesson_list_sub,
        scene(line(-80, 25, 40, 25), constraints = """{"index":0,"type":"horizontal"},$LENGTH_120"""), listOf(
            Phase.OpenList(R.string.lesson_list_1),
            Phase.InList(R.string.lesson_list_2, R.string.lesson_ok_deleted) { it.constraintCount < 2 })),

    DISTANCE(LessonGroup.DIMENSIONS, 0, 12, R.drawable.ic_distance, R.string.tool_distance, R.string.lesson_distance_sub,
        scene(line(-55, 45, 45, 45), ring(-45, -25, 12), ring(40, -40, 12)), listOf(
            Phase.Use(listOf(tapLine(R.string.lesson_distance_1, 0, 0.7)), R.string.lesson_ok_dimension, 80) { it.has("length") },
            Phase.Use(listOf(Tap(R.string.lesson_distance_2, center(1)), Tap(R.string.lesson_distance_3, center(2))),
                R.string.lesson_ok_dimension, 70) { it.has("distance_direct") })),
    RADIUS(LessonGroup.DIMENSIONS, 1, 13, R.drawable.ic_radius, R.string.tool_radius, R.string.lesson_radius_sub,
        scene(ring(30, 15, 33)), listOf(
            Phase.Use(listOf(tapRim(R.string.lesson_radius_1, 0)), R.string.lesson_ok_dimension, 20) { it.has("radius") })),
    DISTANCE_H(LessonGroup.DIMENSIONS, 2, 14, R.drawable.ic_distance_h, R.string.tool_distance_h, R.string.lesson_distance_h_sub,
        scene(ring(-50, 35, 12), ring(35, -25, 12)), listOf(
            Phase.Use(listOf(Tap(R.string.lesson_two_1, center(0)), Tap(R.string.lesson_two_2, center(1))),
                R.string.lesson_ok_dimension, 60) { it.has("distance_h") })),
    DISTANCE_V(LessonGroup.DIMENSIONS, 3, 15, R.drawable.ic_distance_v, R.string.tool_distance_v, R.string.lesson_distance_v_sub,
        scene(ring(-50, 35, 12), ring(35, -25, 12)), listOf(
            Phase.Use(listOf(Tap(R.string.lesson_two_1, center(0)), Tap(R.string.lesson_two_2, center(1))),
                R.string.lesson_ok_dimension, 40) { it.has("distance_v") })),
    ANGLE(LessonGroup.DIMENSIONS, 4, 16, R.drawable.ic_angle, R.string.tool_angle, R.string.lesson_angle_sub,
        scene(line(-55, -30, 65, -30), line(-55, -30, 40, 45),
            joints = """{"pin":"GRIP","members":[{"index":0,"type":"START_POINT"},{"index":1,"type":"START_POINT"}]}"""), listOf(
            Phase.Use(listOf(tapLine(R.string.lesson_angle_1, 0, 0.75, avoid = 0.0..0.25), tapLine(R.string.lesson_angle_2, 1, 0.75, avoid = 0.0..0.25)),
                R.string.lesson_ok_dimension, 30) { it.has("angle") })),

    POINT(LessonGroup.DRAWING, 0, 2, R.drawable.ic_point, R.string.shape_point, R.string.lesson_point_sub, scene(), listOf(
        Phase.Draw(0, listOf(Stroke(R.string.lesson_point_1, listOf(at(-25, 20))) { it.all("Point").isNotEmpty() }), R.string.lesson_ok_point)),
        result = { s -> s.all("Point").firstOrNull()?.let { it.getDouble("x") to it.getDouble("y") } }),
    LINE(LessonGroup.DRAWING, 0, 2, R.drawable.ic_line, R.string.shape_line, R.string.lesson_line_sub, scene(), listOf(
        Phase.Draw(1, listOf(Stroke(R.string.lesson_line_1, listOf(at(-55, -30), at(50, 35))) { s -> s.all("Line").any { it.lineLength() >= LONG } }),
            R.string.lesson_ok_drawn))),
    ARC(LessonGroup.DRAWING, 0, 2, R.drawable.ic_arc, R.string.shape_arc, R.string.lesson_arc_sub, scene(), listOf(
        Phase.Draw(2, listOf(
            Stroke(R.string.lesson_arc_1, listOf(at(-10, -25)),
                aim = listOf(Stroke(R.string.lesson_arc_aim_1, listOf(at(-10, -25))) { it.sequenceActive || it.all("Arc").isNotEmpty() })) {
                it.sequenceActive || it.all("Arc").isNotEmpty() },
            Stroke(R.string.lesson_arc_2, ARC_PATH, aim = listOf(
                Stroke(R.string.lesson_arc_aim_2, ARC_PATH.take(1)) { it.placed >= 2 || it.all("Arc").isNotEmpty() },
                Stroke(R.string.lesson_arc_aim_3, ARC_PATH) { s -> s.all("Arc").any { it.arcSweep() >= 45.0 } })) { s ->
                s.all("Arc").any { it.arcSweep() >= 45.0 } }),
            R.string.lesson_ok_drawn))),
    CIRCLE(LessonGroup.DRAWING, 0, 2, R.drawable.ic_ring, R.string.shape_circle, R.string.lesson_circle_sub, scene(), listOf(
        Phase.Draw(3, listOf(Stroke(R.string.lesson_circle_1, listOf(at(-15, 15), at(25, 15)), TutorialOverlay.Ghost.CIRCLE) { s ->
            s.all("Ring").any { it.getDouble("radius") >= WIDE } }), R.string.lesson_ok_drawn))),
    RECTANGLE(LessonGroup.DRAWING, 0, 2, R.drawable.ic_rect, R.string.shape_rectangle, R.string.lesson_rectangle_sub, scene(), listOf(
        Phase.Draw(4, listOf(Stroke(R.string.lesson_rectangle_1, listOf(at(-55, 45), at(45, -30)), TutorialOverlay.Ghost.RECT) { s ->
            s.all("Line").let { l -> l.size == 4 && l.all { it.lineLength() >= WIDE } } }), R.string.lesson_ok_drawn))),
    POLYLINE(LessonGroup.DRAWING, 0, 2, R.drawable.ic_polyline, R.string.shape_polyline, R.string.lesson_polyline_sub, scene(), listOf(
        Phase.Draw(5, listOf(
            Stroke(R.string.lesson_polyline_1, listOf(at(-60, -35), at(-30, 40))) { s ->
                s.all("Line").count { it.lineLength() >= WIDE }.let { it >= 2 || (it == 1 && s.sequenceActive) } },
            Stroke(R.string.lesson_polyline_2, listOf(end(0, 2), at(40, 25)), aim = listOf(
                Stroke(R.string.lesson_polyline_aim_2, listOf(end(0, 2), at(40, 25))) { s -> s.all("Line").count { it.lineLength() >= WIDE } >= 2 })) { s ->
                s.all("Line").count { it.lineLength() >= WIDE } >= 2 },
            Stroke(R.string.lesson_polyline_3, listOf(at(30, -40)), aim = listOf(
                Stroke(R.string.lesson_polyline_aim_3, listOf(end(1, 2))) { !it.sequenceActive && it.joints > 0 })) { !it.sequenceActive && it.joints > 0 }), R.string.lesson_ok_polyline))),
    POLYGON(LessonGroup.DRAWING, 0, 2, R.drawable.ic_polygon, R.string.shape_polygon, R.string.lesson_polygon_sub, scene(), listOf(
        Phase.Draw(6, listOf(Stroke(R.string.lesson_polygon_1, listOf(at(-10, 5), at(35, 5)), TutorialOverlay.Ghost.HEXAGON) { s ->
            s.all("Line").let { l -> l.size == 6 && l.all { it.lineLength() >= WIDE } } }), R.string.lesson_ok_drawn, value = 6, pick = R.string.lesson_polygon_pick))),
    ELLIPSE(LessonGroup.DRAWING, 0, 2, R.drawable.ic_ellipse, R.string.shape_ellipse, R.string.lesson_ellipse_sub, scene(), listOf(
        Phase.Draw(7, listOf(Stroke(R.string.lesson_ellipse_1, listOf(at(-55, 40), at(45, -20)), TutorialOverlay.Ghost.ELLIPSE) { s ->
            s.all("Ellipse").any { it.getDouble("rx") >= WIDE / 2 && it.getDouble("ry") >= WIDE / 2 } }), R.string.lesson_ok_drawn))),
    CONSTRUCTION(LessonGroup.DRAWING, 0, 2, R.drawable.ic_construction, R.string.tool_construction, R.string.lesson_construction_sub, scene(), listOf(
        Phase.ConstructionOn(R.string.lesson_construction_1, R.string.lesson_ok_construction_on),
        Phase.Draw(1, listOf(Stroke(R.string.lesson_construction_2, listOf(at(-55, -30), at(50, 35))) { s ->
            s.all("Line").any { it.lineLength() >= LONG && it.optBoolean("isConstruction") } }), R.string.lesson_ok_construction))),

    TRIM(LessonGroup.EDITING, 0, 17, R.drawable.ic_trim, R.string.tool_trim, R.string.lesson_trim_sub,
        scene(line(-70, 20, 70, 20), line(-30, -40, -30, 55), line(30, -40, 30, 55)), listOf(
            Phase.Use(listOf(Tap(R.string.lesson_trim_1, on(0, 0.5), (36..64 step 4).map { on(0, it / 100.0) })), R.string.lesson_ok_trim) { s ->
                s.shapeCount == 4 && s.all("Line").none { minOf(it.getDouble("x1"), it.getDouble("x2")) < 0 && maxOf(it.getDouble("x1"), it.getDouble("x2")) > 0 } })),
    EXTEND(LessonGroup.EDITING, 1, 19, R.drawable.ic_extend, R.string.tool_extend, R.string.lesson_extend_sub,
        scene(line(-65, 20, 5, 20), line(50, -40, 50, 55)), listOf(
            Phase.Use(listOf(Tap(R.string.lesson_extend_1, on(0, 0.85), (60..100 step 5).map { on(0, it / 100.0) })), R.string.lesson_ok_extend) { s ->
                s.number(0, "x2") near 50.0 })),
    FILLET(LessonGroup.EDITING, 2, 21, R.drawable.ic_fillet, R.string.tool_fillet, R.string.lesson_fillet_sub, CORNER, listOf(
        Phase.Use(listOf(tapLine(R.string.lesson_corner_1, 0, 0.5, avoid = 0.8..1.0), tapLine(R.string.lesson_fillet_2, 1, 0.5, avoid = 0.0..0.25)),
            R.string.lesson_ok_fillet, 25) { s -> s.all("Arc").any { it.arcRadius() near 25.0 } })),
    CHAMFER(LessonGroup.EDITING, 3, 22, R.drawable.ic_chamfer, R.string.tool_chamfer, R.string.lesson_chamfer_sub, CORNER, listOf(
        Phase.Use(listOf(tapLine(R.string.lesson_corner_1, 0, 0.5, avoid = 0.8..1.0), tapLine(R.string.lesson_chamfer_2, 1, 0.5, avoid = 0.0..0.25)),
            R.string.lesson_ok_chamfer, 20) { s -> s.shapeCount == 3 && s.number(0, "x2") near 25.0 })),
    OFFSET(LessonGroup.EDITING, 4, 23, R.drawable.ic_offset, R.string.tool_offset, R.string.lesson_offset_sub, scene(ring(20, 10, 22)), listOf(
        // Hedef halkanın 2 birim DIŞI: kopyanın hangi yana düşeceğini dokunulan taraf belirler.
        Phase.Use(listOf(Tap(R.string.lesson_offset_1, polar(20, 10, 24, 45.0), (0 until 360 step 15).map { polar(20, 10, 24, it.toDouble()) })),
            R.string.lesson_ok_offset, 15) { s -> s.number(0, "radius") near 22.0 && s.number(1, "radius") near 37.0 })),
    MIRROR(LessonGroup.EDITING, 5, 24, R.drawable.ic_mirror, R.string.tool_mirror, R.string.lesson_mirror_sub, scene(line(-70, -30, -25, 45)), listOf(
        Phase.Use(listOf(tapLine(R.string.lesson_mirror_1, 0, 0.5), tapYAxis(R.string.lesson_mirror_2, -45)), R.string.lesson_ok_mirror) { s ->
            s.number(1, "x1") near 70.0 && s.number(1, "x2") near 25.0 })),
    ARRAY(LessonGroup.EDITING, 6, 25, R.drawable.ic_array, R.string.tool_array, R.string.lesson_array_sub, scene(ring(-60, 20, 12)), listOf(
        // Aralık iki dokunuşun farkı: ikisi de tek noktaya oturtulur ki kopyalar ekrandan taşmasın.
        Phase.Use(listOf(Tap(R.string.lesson_array_1, rim(0, 45.0)), Tap(R.string.lesson_array_2, { s -> rim(0, 45.0)(s)?.let { (x, y) -> x + 35 to y } })),
            R.string.lesson_ok_array, 4) { s -> s.all("Ring").map { it.getDouble("x") }.sorted().let { x -> x.size == 4 && x[3] near 45.0 } })),
    ROTATE(LessonGroup.EDITING, 7, 26, R.drawable.ic_rotate, R.string.tool_rotate, R.string.lesson_rotate_sub, scene(ring(45, 20, 12)), listOf(
        Phase.Use(listOf(tapRim(R.string.lesson_array_1, 0), Tap(R.string.lesson_rotate_2, at(0, 0))), R.string.lesson_ok_rotate, 4) { s ->
            s.all("Ring").let { r -> r.size == 4 && r.any { it.getDouble("x") near -45.0 } } })),
    SCALE(LessonGroup.EDITING, 8, 27, R.drawable.ic_scale, R.string.tool_scale, R.string.lesson_scale_sub, scene(ring(25, 10, 16)), listOf(
        Phase.Use(listOf(tapRim(R.string.lesson_scale_1, 0), Tap(R.string.lesson_scale_2, center(0))), R.string.lesson_ok_scale, 2) { s ->
            s.number(0, "radius") near 32.0 })),
    BOX_SELECT(LessonGroup.EDITING, 9, 28, R.drawable.ic_box_select, R.string.tool_box_select, R.string.lesson_box_sub,
        scene(ring(-50, 40, 12), ring(-15, 15, 12), ring(60, -40, 12)), listOf(
            Phase.Draw(-1, listOf(Stroke(R.string.lesson_box_1,
                listOf({ s -> center(0)(s)?.let { (x, y) -> x - 25 to y + 20 } }, { s -> center(1)(s)?.let { (x, y) -> x + 25 to y - 23 } }),
                TutorialOverlay.Ghost.RECT) { it.selected == 2 }), R.string.lesson_ok_box),
            Phase.Move(R.string.lesson_box_drag, center(0), center(1), R.string.lesson_ok_box_drag, selected = 2)))
}

private const val WIDE = 18.0     // çizimde en küçük kabul edilen boy (dünya birimi)
private const val LONG = 40.0

/** Yuvarlat ve Pah'ın köşesi. */
private val CORNER = scene(line(-55, -35, 45, -35), line(45, -35, 45, 45),
    joints = """{"pin":"GRIP","members":[{"index":0,"type":"END_POINT"},{"index":1,"type":"START_POINT"}]}""")

private infix fun Double.near(other: Double) = abs(this - other) < 0.01
private fun LessonScene.number(shape: Int, key: String) = shape(shape)?.optDouble(key) ?: Double.NaN
private fun JSONObject.lineLength() = hypot(getDouble("x2") - getDouble("x1"), getDouble("y2") - getDouble("y1"))
private fun JSONObject.arcRadius() = hypot(getDouble("sx") - getDouble("cx"), getDouble("sy") - getDouble("cy"))
/** Başlangıçtan bitişe saat yönünün tersine açıklık, derece. */
private fun JSONObject.arcSweep(): Double {
    fun angle(p: String) = Math.toDegrees(kotlin.math.atan2(getDouble("${p}y") - getDouble("cy"), getDouble("${p}x") - getDouble("cx")))
    return (angle("e") - angle("s") + 720.0) % 360.0
}
private fun polar(x: Int, y: Int, radius: Int, degrees: Double): Spot =
    { x + radius * cos(Math.toRadians(degrees)) to y + radius * sin(Math.toRadians(degrees)) }

private const val LENGTH_120 = """{"index":0,"type":"length","value":120}"""

private fun line(x1: Int, y1: Int, x2: Int, y2: Int) =
    """{"type":"Line","x1":$x1,"y1":$y1,"x2":$x2,"y2":$y2,"thickness":1,"r":0.7,"g":0.7,"b":0.7}"""
private fun ring(x: Int, y: Int, radius: Int) =
    """{"type":"Ring","x":$x,"y":$y,"radius":$radius,"segments":64,"thickness":1,"r":0.7,"g":0.7,"b":0.7}"""
private fun scene(vararg shapes: String, constraints: String = "", joints: String = "") =
    """{"shapes":[${shapes.joinToString(",")}],"geometric":[$constraints],"coincident":[$joints],"intersections":[]}"""

/** Sol uç yerinde: serbest çizgi ucundan çekilince boyu ve açısı değişmeden bütünüyle kayar, eşitlik / paralellik görünmez. */
private fun fixedStart(shape: Int, x: Int, y: Int) =
    """{"index":$shape,"type":"fixed_point","gripA":"START_POINT","value":$x,"valueY":$y}"""

/** Çizginin herhangi bir yeri; [avoid]: başka şekle ya da uca yakın kesim (oran). */
private fun tapLine(text: Int, shape: Int, hint: Double = 0.7, avoid: ClosedFloatingPointRange<Double> = 2.0..2.0) =
    Tap(text, on(shape, hint), (2..18).map { it * 0.05 }.filter { it !in avoid }.map { on(shape, it) })
private fun tapRim(text: Int, shape: Int) = Tap(text, rim(shape, 45.0), (0 until 360 step 15).map { rim(shape, it.toDouble()) })
private fun tapYAxis(text: Int, y: Int) = Tap(text, at(0, y), (-120..120 step 5).filter { it !in -10..10 }.map { at(0, it) })

private fun at(x: Int, y: Int): Spot = { x.toDouble() to y.toDouble() }
/** Çizginin 1. ya da 2. ucu. */
private fun end(shape: Int, which: Int): Spot = { s -> s.shape(shape)?.let { it.getDouble("x$which") to it.getDouble("y$which") } }
/** Çizgi üzerinde [t] oranındaki nokta. */
private fun on(shape: Int, t: Double): Spot = { s ->
    s.shape(shape)?.let {
        val x1 = it.getDouble("x1"); val y1 = it.getDouble("y1")
        x1 + t * (it.getDouble("x2") - x1) to y1 + t * (it.getDouble("y2") - y1)
    }
}
private fun center(shape: Int): Spot = { s -> s.shape(shape)?.let { it.getDouble("x") to it.getDouble("y") } }
private fun rim(shape: Int, degrees: Double): Spot = { s ->
    s.shape(shape)?.let {
        val a = Math.toRadians(degrees); val r = it.getDouble("radius")
        it.getDouble("x") + r * cos(a) to it.getDouble("y") + r * sin(a)
    }
}

internal fun distance(a: Pair<Double, Double>, b: Pair<Double, Double>) = hypot(a.first - b.first, a.second - b.second)
