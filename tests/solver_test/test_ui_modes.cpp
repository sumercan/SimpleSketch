// test_ui_modes.cpp — SANAL PARMAK testleri (2026-11-25). Her dokunma modunu gerçek GLESRenderer
// üzerinden, ekran pikseliyle ve Kotlin davranışı taklit edilerek sürer (bkz. ui_session.h).
// Amaç: kapsam raporunda HİÇ çalışmamış görünen ModeDispatcher yollarını (Kırp, Uzat, Yuvarlat, Pah,
// Öteleme, Aynala, Dizi, Döndür, Ölçekle, Simetri, ölçü modları, kısıt silme, diyalog akışları,
// ölçü etiketi) masaüstünde, emülatörsüz denetlemek. Her test sonunda sceneOk() değişmezleri.
// Yeni test: işlevi buraya ekle + register_ui_modes() içine RUN(test_adi); yaz.
#include <sstream>
#include <fstream>
#include "constraints/ConstraintVisibility.h"
#include "ui_session.h"
#include "../../app/src/main/cpp/core/ModeDispatcher.h"
#include <random>

static void dumpScene(ShapeBox& box, const char* tag) {
    printf("  [SAHNE] %s\n", tag);
    for (Shape* sh : box.shapes) {
        if (auto* l = dynamic_cast<Line*>(sh)) printf("    Line (%.4f,%.4f)-(%.4f,%.4f)%s%s\n", l->x1, l->y1, l->x2, l->y2, l->isChamferEdge ? " pah" : "", l->isConstruction ? " yrd" : "");
        else if (auto* a = dynamic_cast<Arc*>(sh)) printf("    Arc c(%.4f,%.4f) r%.4f\n", a->getCenterX(), a->getCenterY(), a->getRadius());
        else if (auto* r = dynamic_cast<Ring*>(sh)) printf("    Ring c(%.4f,%.4f) r%.4f\n", r->x, r->y, r->radius);
        else if (auto* p = dynamic_cast<Point*>(sh)) printf("    Point (%.4f,%.4f)\n", p->x, p->y);
    }
}

// Görünür alan: x ∈ [-100, 100], y ∈ [-185, 185] (UiRig: 5.4 px / birim, dokunma toleransı 5 birim).

static void test_ui_draw_line_rect_circle() {
    printf("test_ui_draw_line_rect_circle\n");
    ShapeBox box; UiSession s(box);
    Line* l = s.drawLine(-60, 40, -10, 70);
    check(l && approx(l->x1, -60, 0.1) && approx(l->y1, 40, 0.1) && approx(l->x2, -10, 0.1) && approx(l->y2, 70, 0.1),
          "UI çizgi: parmağın başladığı/bittiği yerde (0.1 birim — parmak çözünürlüğü)");
    const int rectAdded = s.drawRect(10, 10, 60, 50);
    check(rectAdded == 4, "UI dikdörtgen: 4 kenar eklenir (eklenen " + std::to_string(rectAdded) + ")");
    Ring* c = s.drawCircle(-40, -50, 20);
    check(c && approx(c->x, -40, 0.1) && approx(c->y, -50, 0.1) && approx(c->radius, 20, 0.2), "UI daire: merkez ve yarıçap parmakla uyumlu");
    s.sceneOk("UI çizim");
}

// Yardımcı mod (1.2.0): açıkken her araç yardımcı şekil üretir; kapanınca normale döner; tek geri alma adımı.
// ── KISITLARI OTO GİZLE (2026-12-23): constraints/ConstraintVisibility.h ──
static void test_constraints_auto_hide() {
    printf("test_constraints_auto_hide\n");
    using namespace constraint_view;
    ShapeBox box; UiSession s(box);
    // A: sol ucu sabit, yatay, 60 → yeşil. B: yalnız boyu var → gri. A ile B paralel.
    Line* a = s.drawLine(-70, 40, -10, 42);
    Line* b = s.drawLine(-70, -40, 0, -44);
    s.setMode(FIXED_POINT); s.tap(-70, 40); s.answerFixed(-70, 40);
    s.setMode(HORIZONTAL); s.tap(-30, a->y1);
    s.setMode(LENGTH); s.tap(-40, a->y1); s.answer(60);
    s.setMode(LENGTH); s.tap(-35, -42); s.answer(70);
    s.setMode(SELECT);
    check(a->isFullyConstrained && !b->isFullyConstrained, "Sahne: biri yeşil, biri gri");
    auto gc = [&](GeometricConstraintType t, Shape* sh) -> GeometricConstraint& {
        for (auto& g : box.geometricConstraints) if (g.type == t && g.shape == sh) return g;
        printf("  [ÖLÇÜM] kısıt yok\n"); static GeometricConstraint none; return none;
    };
    auto listHidden = [&] { std::string t = box.constraintListText(); int n = 0; for (size_t i = 0; (i = t.find("|1\n", i)) != std::string::npos; ++i) ++n; return n; };
    auto label = [&](Shape* sh) {   // ölçünün sayısı dokunulabilir mi
        const GeometricConstraint& g = gc(GC_LENGTH, sh);
        DimensionLabelLayout::Box lb;
        if (!DimensionLabelLayout::labelBox(&box, g, 1.0f, lb)) return false;
        const int i = s.u.r.hitTestDimensionAt(UiRig::sx((lb.minX + lb.maxX) / 2), UiRig::sy((lb.minY + lb.maxY) / 2));
        return i >= 0 && &box.geometricConstraints[i] == &g;
    };
    const std::string saved = box.save();
    s.frame(); check(label(a) && label(b), "Varsayılan (CUSTOM): iki ölçü de görünür");
    mode = AUTO; s.frame();
    check(isHidden(gc(GC_LENGTH, a)) && isHidden(gc(GC_HORIZONTAL, a)) && !isHidden(gc(GC_LENGTH, b)), "Oto: yeşilin kısıtları gizli, grininki görünür");
    check(!label(a) && label(b) && listHidden() == 3, "Oto: gizli ölçüye dokunulamaz, listede soluk");
    check(box.save() == saved, "Oto gizleme çizim dosyasını değiştirmez");
    s.tap(-25, 40);
    check(a->isSelected() && !isHidden(gc(GC_LENGTH, a)) && label(a), "Yeşil şekil seçilince ölçüsü görünür ve dokunulur");
    check(listHidden() == 3, "Seçim listedeki göz durumunu değiştirmez");
    s.setMode(DELETE_CONSTRAINT); check(!isHidden(gc(GC_LENGTH, a)), "Kısıtlama Sil'de gizli yeşil kısıtlar görünür");
    s.setMode(SELECT); check(isHidden(gc(GC_LENGTH, a)), "Araçtan çıkınca yeniden gizlenir");

    // Yeşil ile gri arasındaki kısıt: hepsi yeşil değil → görünür.
    s.setMode(PARALLEL); s.tap(-25, 40); s.tap(-20, -43); s.setMode(SELECT);
    bool found = false;
    for (auto& g : box.geometricConstraints) if (g.type == GC_PARALLEL) { found = true; check(!isHidden(g), "Biri gri olan ikili kısıt görünür kalır"); }
    check(found, "Paralel kuruldu");

    // Tek göz: oto'da yeşil ölçüyü geri getirir, dosyada kalır; tek tek gizlenen gri oto'da da gizli.
    int ia = (int)(&gc(GC_LENGTH, a) - &box.geometricConstraints[0]), ib = (int)(&gc(GC_LENGTH, b) - &box.geometricConstraints[0]);
    box.setConstraintHidden('G', ia, false); box.setConstraintHidden('G', ib, true); s.frame();
    check(mode == AUTO && !isHidden(box.geometricConstraints[ia]) && isHidden(box.geometricConstraints[ib]), "Oto: göz tek tek göster / gizle");
    ShapeBox copy; copy.load(box.save(), true);
    check(copy.geometricConstraints[ia].pinned && copy.geometricConstraints[ib].hidden, "Göz seçimleri kaydedilip yüklenir");
    mode = SHOW_ALL; check(listHidden() == 0, "Hepsini göster: tek tek gizlenen de görünür");
    mode = HIDE_ALL; s.frame(); check(listHidden() == (int)box.geometricConstraints.size() && !label(b), "Hepsini gizle");
    mode = AUTO; check(!isHidden(box.geometricConstraints[ia]) && isHidden(box.geometricConstraints[ib]), "Düğme turu tek tek seçimleri silmez");
    mode = HIDE_ALL; box.setConstraintHidden('G', ib, false);
    check(mode == CUSTOM && listHidden() == (int)box.geometricConstraints.size() - 1 && !isHidden(box.geometricConstraints[ib]), "Hepsi gizliyken göz yalnız o satırı açar");
    // Oradan oto'ya dönünce topluca gizlenenler gizli KALMAZ; kullanıcının kendi gizlediği kalır (dosyadan sonra da).
    const int ip = (int)(std::find_if(box.geometricConstraints.begin(), box.geometricConstraints.end(), [](auto& g) { return g.type == GC_PARALLEL; }) - box.geometricConstraints.begin());
    check(isHidden(box.geometricConstraints[ip]), "Hepsi gizliden açılan tek göz: paralel hâlâ gizli");
    copy.load(box.save(), true);
    mode = AUTO; check(!isHidden(box.geometricConstraints[ip]) && !isHidden(copy.geometricConstraints[ip]), "Oto'ya dönünce topluca gizlenen kısıt yeniden görünür");
    box.setConstraintHidden('G', ip, true); mode = HIDE_ALL; box.setConstraintHidden('G', ib, false); mode = AUTO;
    check(isHidden(box.geometricConstraints[ip]) && !isHidden(box.geometricConstraints[ib]), "Tek tek gizlenen, turdan sonra da gizli");
    mode = CUSTOM;
    s.sceneOk("Oto gizleme", 1e-6, /*undoCheck=*/false);   // göz düğmesi geçmişe adım yazmaz
}

// ── ARAÇLARDA ARTI (2026-12-23): parlayan (ModeDispatcher::aimTarget) ile kaldırınca aracın aldığı AYNI olmalı ──
struct AimTargetProbe {
    // Aracın dokunuşla yazdığı her şey: seçim adımları + kareye ertelenen işler.
    static std::vector<const void*> picked(GLESRenderer& r) {
        return {r.intersectionShape1, r.coincidentFirstShape, r.pairFirstShape, r.dimFirstShape, r.angleFirstShape, r.filletFirstShape,
                r.chamferFirstShape, r.mirrorFirstShape, r.symFirstShape, r.symSecondShape, r.arrayFirstShape, r.rotateFirstShape, r.scaleFirstShape,
                r.pendingIntersectionA, r.pendingIntersectionB, r.pendingCoincidentMaster, r.pendingCoincidentSlave, r.pendingGeometricShape,
                r.pendingPairA, r.pendingPairB, r.pendingDimensionShape, r.pendingDimPairA, r.pendingDimPairB, r.pendingFixedPointShape,
                r.pendingAngleA, r.pendingAngleB, r.pendingPointOnOwner, r.pendingPointOnTarget, r.pendingFilletA, r.pendingFilletB,
                r.pendingChamferA, r.pendingChamferB, r.pendingOffsetShape, r.pendingMirrorShape, r.pendingMirrorAxisLine,
                r.pendingSymA, r.pendingSymB, r.pendingSymAxisLine, r.pendingArrayShape, r.pendingRotateShape, r.pendingScaleShape};
    }
    static std::vector<int> refs(GLESRenderer& r) {
        return {(int)r.coincidentFirstIsAxis, (int)r.pendingCoincidentCategory, (int)r.pendingDimPairBRef, (int)r.pendingAngleAxisRef,
                (int)r.pendingMirrorAxisRef, (int)r.pendingSymAxisRef, r.pendingDeleteGeomIndex, r.pendingDeleteCoincidentIndex,
                (int)r.pendingTrimQueue.size(), (int)r.pendingExtendQueue.size()};
    }
    static AimTarget target(GLESRenderer& r, double x, double y) { r.pickScale = GLESRenderer::kAimPickScale; return ModeDispatcher::aimTarget(&r, (float)x, (float)y); }
    // Parlama denetimini ATLAYARAK aracın kendisine sor.
    static void rawPick(GLESRenderer& r, double x, double y) { r.aimPlacing = true; r.handleTouch(ACTION_DOWN, UiRig::sx(x), UiRig::sy(y)); r.aimPlacing = false; }
    // Döndür / Ölçekle'nin ikinci adımı şekli değil dönme noktasının KOORDİNATINI saklar.
    static bool pivotIs(GLESRenderer& r, int m, double x, double y) {
        return m == ROTATE ? r.pendingRotateShape && std::hypot(r.pendingRotatePivotX - x, r.pendingRotatePivotY - y) < 1e-4
                           : r.pendingScaleShape && std::hypot(r.pendingScalePivotX - x, r.pendingScalePivotY - y) < 1e-4;
    }
    static bool deletes(GLESRenderer& r, const AimTarget& t) { return r.pendingDeleteGeomIndex == t.geom && r.pendingDeleteCoincidentIndex == t.coincident; }
    static bool icon(GLESRenderer& r, const GeometricConstraint& gc, float& x, float& y) { return r.constraintIconAnchor(gc, 0, x, y); }
    static Shape* first(GLESRenderer& r) {
        for (Shape* s : {r.intersectionShape1, r.coincidentFirstShape, r.pairFirstShape, r.dimFirstShape, r.angleFirstShape, r.filletFirstShape,
                         r.chamferFirstShape, r.mirrorFirstShape, r.symSecondShape, r.symFirstShape, r.arrayFirstShape, r.rotateFirstShape, r.scaleFirstShape}) if (s) return s;
        return nullptr;
    }
};

static void test_aim_target_matches_tools() {
    printf("test_aim_target_matches_tools\n");
    ShapeBox box; UiSession s(box);
    s.drawLine(-60, 50, -10, 60); s.drawLine(-60, 40, -52, 41); s.drawRect(-70, 10, -20, -30);   // ikincisi kısacık
    s.drawCircle(40, 40, 18); s.drawCircle(45, -40, 9); s.drawLine(10, -10, 60, -12);
    s.setMode(LENGTH); s.tap(-35, 55); s.answer(50);
    s.setMode(COINCIDENT); s.tap(60, -12); s.tap(40, 40);
    auto near = [&](Shape* a, ShapeType g, Shape* b) {      // üst üste uçlardan herhangi biri aynı yerdir
        double ax, ay; if (!box.getGripPosition(a, g, ax, ay)) return a == b;
        for (BasicShape* p : box.points) { double x, y; if (p->parent == b && box.getGripPosition(b, p->shape_type, x, y) && std::hypot(x - ax, y - ay) < 3) return true; }
        return a == b;
    };
    const int modes[] = {INTERSECTION, COINCIDENT, HORIZONTAL, VERTICAL, PARALLEL, EQUAL_LENGTH, TANGENT, LENGTH, RADIUS, DISTANCE_H, DISTANCE_V, ANGLE,
                         TRIM, DELETE_CONSTRAINT, EXTEND, POINT_ON_SHAPE, FILLET, CHAMFER, OFFSET, MIRROR, ARRAY, ROTATE, SCALE, EQUAL_RADIUS, CONCENTRIC, FIXED_POINT, SYMMETRIC};
    std::mt19937 rng(7); std::uniform_real_distribution<double> ux(-75, 70), uy(-55, 70), uj(-3, 3);
    using P = AimTargetProbe;
    auto point = [&](int m, double& x, double& y) {     // yarısı şekillerin dibinden, kalanı her yerden
        x = ux(rng); y = uy(rng);
        if ((m == EQUAL_RADIUS || m == CONCENTRIC) && rng() % 2) {
            const bool big = rng() % 2; const double a = ux(rng), rr = (big ? 18 : 9) + uj(rng);
            x = (big ? 40 : 45) + rr * std::cos(a); y = (big ? 40 : -40) + rr * std::sin(a); return;
        }
        float ix, iy;
        if (m == DELETE_CONSTRAINT && rng() % 2 && P::icon(s.u.r, box.geometricConstraints[rng() % box.geometricConstraints.size()], ix, iy)) {
            x = ix + uj(rng); y = iy + uj(rng); return;
        }
        if (rng() % 2) { BasicShape* p = box.points[rng() % box.points.size()]; double gx, gy;
            if (box.getGripPosition(p->parent, p->shape_type, gx, gy)) { x = gx + uj(rng); y = gy + uj(rng); } }
        else if (rng() % 3 == 0) (rng() % 2 ? x : y) = uj(rng);
    };
    for (int m : modes) {
        int bad = 0, hits = 0, seconds = 0;
        for (int k = 0; k < 400; ++k) {
            s.u.r.setMode(m); s.warning();
            for (int step = 0; step < 3; ++step) {
                double x, y; point(m, x, y);
                Shape* first = P::first(s.u.r);
                const AimTarget t = P::target(s.u.r, x, y);
                const auto p0 = P::picked(s.u.r); const auto r0 = P::refs(s.u.r);
                P::rawPick(s.u.r, x, y);
                const auto p1 = P::picked(s.u.r); const auto r1 = P::refs(s.u.r);
                const bool changed = p0 != p1 || r0 != r1;
                bool ok = true;
                if (t.kind == AimTarget::NOTHING) ok = !changed || s.u.r.getLastTouchWasMiss();
                else if (t.kind == AimTarget::SHAPE || t.kind == AimTarget::GRIP) {
                    ++hits; ok = r0 != r1 || (first && P::first(s.u.r) == first && t.shape == first);     // kuyruk (Kırp, Uzat) / aynı şekil: tazeleme
                    if (first && !P::first(s.u.r) && t.shape == first) ok = true;                            // iptal
                    for (size_t i = 0; i < p1.size(); ++i) if (p1[i] && p1[i] != p0[i] && near(t.shape, t.kind == AimTarget::GRIP ? t.part : NONE, (Shape*)p1[i])) ok = true;
                    if (m == POINT_ON_SHAPE || m == COINCIDENT || m == SYMMETRIC || m == LENGTH || m == DISTANCE_H || m == DISTANCE_V) ok = ok || (first && near(t.shape, t.part, first));
                    double gx, gy;
                    if ((m == ROTATE || m == SCALE) && first && t.shape != first)
                        ok = box.getGripPosition(t.shape, t.part, gx, gy) && P::pivotIs(s.u.r, m, gx, gy);
                } else if (t.kind == AimTarget::CONSTRAINT) { ++hits; ok = P::deletes(s.u.r, t); }
                else ok = changed;
                if (first) ++seconds;
                if (!ok) { if (!bad++) printf("  [ÖLÇÜM] mod %d adım %d (%.3f, %.3f): tür %d şekil %p\n", m, step, x, y, (int)t.kind, (void*)t.shape); }
                if (!P::first(s.u.r) || s.u.r.getLastTouchWasMiss()) break;
            }
            s.u.r.onSceneReplaced();      // ertelenen işler uygulanmasın: sahne sabit kalsın
        }
        check(bad == 0 && hits > 20, "Mod " + std::to_string(m) + ": parlayan = seçilen (" + std::to_string(hits) + " isabet, " + std::to_string(seconds) + " ikinci adım)");
    }
}

// Kırp: yanan aralık silinenin ta kendisi. Kırpmadan önce aralıkta olan her nokta sonra şekilsiz, dışındaki her nokta şekilli.
static void test_aim_trim_lights_removed_piece() {
    printf("test_aim_trim_lights_removed_piece\n");
    std::mt19937 rng(3); std::uniform_real_distribution<double> u(0, 1);
    int bad = 0, parts = 0, runs = 0;
    for (int k = 0; k < 120; ++k) {
        ShapeBox box; UiSession s(box);
        Shape* t = nullptr;
        if (k % 3 == 0) t = s.drawLine(-60, 5, 60, 12);
        else if (k % 3 == 1) t = s.drawCircle(0, 0, 40);
        else { t = box.create_arc(0, 0, 40, 0, -20, 34.641, 3, 1, 1, 1); }
        for (int c = 0; c < k % 5; ++c) { const double x = -50 + 100 * u(rng); s.drawLine(x, -70, x + 12 * u(rng), 70); }
        const auto at = [&](double p) -> std::pair<double, double> {
            if (auto* l = dynamic_cast<Line*>(t)) return {l->x1 + (l->x2 - l->x1) * p, l->y1 + (l->y2 - l->y1) * p};
            if (auto* a = dynamic_cast<Arc*>(t)) { const double w = a->body->getStartAngle() + p; return {a->getCenterX() + a->getRadius() * std::cos(w), a->getCenterY() + a->getRadius() * std::sin(w)}; }
            auto* r = dynamic_cast<Ring*>(t); return {r->x + r->radius * std::cos(p), r->y + r->radius * std::sin(p)};
        };
        const double span = k % 3 == 0 ? 1.0 : k % 3 == 1 ? 2 * M_PI : dynamic_cast<Arc*>(t)->body->getSweepAngle();
        const auto hit = at(span * (0.05 + 0.9 * u(rng)));
        double from, to; if (!TrimTool::goneSpan(&box, t, hit.first, hit.second, from, to)) { ++bad; continue; }
        std::vector<std::pair<std::pair<double, double>, bool>> pts;
        for (int i = 1; i < 60; ++i) {
            const double p = span * i / 60, m = span * 0.01;
            const bool in = (p > from + m && p < to - m) || (p + 2 * M_PI > from + m && p + 2 * M_PI < to - m && k % 3 == 1);
            const bool out = (p < from - m || p > to + m) && !(k % 3 == 1 && p + 2 * M_PI > from - m && p + 2 * M_PI < to + m);
            if (in || out) pts.push_back({at(p), in});
        }
        const std::vector<Shape*> cutters(box.shapes.begin() + 1, box.shapes.end());
        s.setMode(TRIM); s.aimPlace(hit.first, hit.second);
        for (const auto& q : pts) {
            bool alive = false, onCutter = false;
            for (Shape* o : box.shapes) {
                if (!TrimTool::pointLiesOnShape(o, q.first.first, q.first.second, 1e-3)) continue;
                (std::find(cutters.begin(), cutters.end(), o) != cutters.end() ? onCutter : alive) = true;
            }
            if (!onCutter && alive == q.second) ++bad;
        }
        ++runs; parts += to - from < span - 1e-6;
    }
    check(bad == 0 && runs == 120 && parts > 40, "Yanan parça = silinen parça (" + std::to_string(runs) + " kırpma, " + std::to_string(parts) + " kısmi, hatalı nokta " + std::to_string(bad) + ")");
}

static void test_aim_picks_short_line() {
    printf("test_aim_picks_short_line\n");
    ShapeBox box; UiSession s(box);
    s.drawLine(-60, 0, -4, 0); Line* kisa = s.drawLine(-4, 0, 4, 0); s.drawLine(4, 0, 60, 0);
    s.setMode(LENGTH); s.tap(0, 0.3);
    check(!s.dialogOpen(), "Dokunuş: kısa çizginin ortası bir uca gider (eski davranış)");
    s.setMode(LENGTH); s.aimPlace(0, 0.3);
    check(s.dialogOpen(), "Artı: aynı yerde kısa çizginin kendisi seçilir");
    check(s.answer(9) && std::fabs(kisa->x2 - kisa->x1 - 9) < 1e-6, "Ölçü kısa çizgiye verildi");

    // Boşta kaldırmak: araçta kalır, ilk seçim durur; ikinci parmak artıyı kaldırır.
    s.setMode(PARALLEL); s.aimPlace(-30, 0.5); check(kisa && box.shapes[0]->isSelected(), "İlk çizgi seçildi");
    s.aimPlace(20, 60); check(!s.u.r.getLastTouchWasMiss() && box.shapes[0]->isSelected(), "Boşta kaldırınca araç ve ilk seçim durur");
    s.aim(DrawingManager::AIM_BEGIN, 30, 0); s.aimAbort(); check(box.geometricConstraints.size() == 1 && box.shapes[0]->isSelected(), "Yakınlaştırma hiçbir şey seçmez");
    s.setMode(HORIZONTAL); s.aimTap(20, 60); check(s.u.r.getLastTouchWasMiss(), "Kısa dokunuş boşta: eskisi gibi ıska");
    s.setMode(SELECT); const std::string before = box.save(); s.aimPlace(-30, 0); check(box.save() == before, "Araç yokken artı yok");
}

// ── PARMAK MODU (2026-12-23): artı parmağın üstünde, nokta kalkışta konur (DrawingManager::aim) ──
static void test_finger_aim_every_shape() {
    printf("test_finger_aim_every_shape\n");
    ShapeBox box; UiSession s(box);
    const double tol = 1e-3;   // ekran pikselinin float yuvarlaması
    auto near = [&](double a, double b) { return std::fabs(a - b) < tol; };

    s.pickShape(SHAPE_POINT); s.aimPlace(-60, 80);
    auto* p = dynamic_cast<Point*>(s.lastShape());
    check(box.shapes.size() == 1 && p && near(p->x, -60) && near(p->y, 80), "Nokta: tek kalkışta artının olduğu yere");

    s.pickShape(SHAPE_LINE); s.aimPlace(-50, 20);
    check(box.shapes.size() == 1 && s.u.r.drawing()->placedPoints() == 1, "Çizgi: ilk kalkış yalnız başlangıcı koyar");
    s.aimPlace(40, 35);
    auto* l = dynamic_cast<Line*>(s.lastShape());
    check(box.shapes.size() == 2 && l && near(l->x1, -50) && near(l->y1, 20) && near(l->x2, 40) && near(l->y2, 35), "Çizgi: ikinci kalkış bitişi koyar");
    check(s.u.r.drawing()->placedPoints() == 0, "Çizgi bitince yarım şekil kalmaz");

    s.pickShape(SHAPE_RING); s.aimPlace(10, -40); s.aimPlace(30, -40);
    auto* r = dynamic_cast<Ring*>(s.lastShape());
    check(r && near(r->x, 10) && near(r->y, -40) && near(r->radius, 20), "Daire: merkez, sonra yarıçap");

    s.pickShape(SHAPE_ELLIPSE); s.aimPlace(-80, -60); s.aimPlace(-40, -80);
    auto* e = dynamic_cast<Ellipse*>(s.lastShape());
    check(e && near(e->cx, -60) && near(e->cy, -70) && near(e->rx, 20) && near(e->ry, 10), "Elips: kutunun iki köşesi");

    size_t n = box.shapes.size();
    s.pickShape(SHAPE_RECT); s.aimPlace(50, -60); s.aimPlace(80, -80);
    check(box.shapes.size() == n + 4, "Dikdörtgen: iki köşe → 4 çizgi");
    n = box.shapes.size();
    s.pickShape(SHAPE_POLYGON); s.u.r.setPolygonSides(6); s.aimPlace(50, 60); s.aimPlace(70, 60);
    check(box.shapes.size() > n, "Çokgen: merkez, sonra köşe");
    s.sceneOk("Parmak modu, bütün şekiller");
}

static void test_finger_aim_arc() {
    printf("test_finger_aim_arc\n");
    // Bitiş noktasına KISA yoldan uzanır; kaydırılınca yönü izler ve 180°'yi geçer.
    struct Case { double from, to, expectStart, expectSweep; const char* name; } cases[] = {
        {90, 90, 0, 90, "doğrudan 90°'ye konur"},
        {-90, -90, 270, 90, "doğrudan -90°'ye: saat yönünde 90"},
        {100, 270, 0, 270, "100°'den 270°'ye kaydırılır: büyük yay"},
        {-100, -300, 60, 300, "saat yönünde 300°"},
    };
    for (auto& c : cases) {
        ShapeBox box; UiSession s(box);
        s.pickShape(SHAPE_ARC); s.aimPlace(0, 0); s.aimPlace(40, 0);
        check(box.shapes.empty() && s.u.r.drawing()->placedPoints() == 2, "Yay: iki nokta kondu, şekil yok");
        auto at = [](double deg) { return std::pair{40 * std::cos(deg * M_PI / 180), 40 * std::sin(deg * M_PI / 180)}; };
        s.aim(DrawingManager::AIM_BEGIN, at(c.from).first, at(c.from).second);
        for (int i = 1; i <= 20; ++i) { auto q = at(c.from + (c.to - c.from) * i / 20); s.aim(DrawingManager::AIM_MOVE, q.first, q.second); }
        s.aim(DrawingManager::AIM_PLACE, at(c.to).first, at(c.to).second);
        Arc* a = findArc(box);
        const double st = a ? std::fmod(a->body->getStartAngle() * 180 / M_PI + 720.0, 360.0) : -1, sw = a ? a->body->getSweepAngle() * 180 / M_PI : -1;
        const double dSt = std::fabs(std::remainder(st - c.expectStart, 360.0));
        if (!a || dSt > 0.01 || std::fabs(sw - c.expectSweep) > 0.01) printf("  [ÖLÇÜM] %s: başlangıç %.3f süpürme %.3f\n", c.name, st, sw);
        check(a && dSt < 0.01 && std::fabs(sw - c.expectSweep) < 0.01, std::string("Yay ") + c.name);
    }
    // Süpürürken yakınlaştırma: merkez ve başlangıç kalır, izleme baştan alınır (önceki dolanma sayılmaz).
    ShapeBox box; UiSession s(box);
    s.pickShape(SHAPE_ARC); s.aimPlace(0, 0); s.aimPlace(40, 0);
    s.aim(DrawingManager::AIM_BEGIN, 0, 40);
    for (int d = 90; d <= 300; d += 10) s.aim(DrawingManager::AIM_MOVE, 40 * std::cos(d * M_PI / 180), 40 * std::sin(d * M_PI / 180));
    s.aimAbort();
    check(s.u.r.drawing()->placedPoints() == 2 && box.shapes.empty(), "Yakınlaştırma: yayın merkezi ve başlangıcı kaybolmaz");
    s.aimTap(0, 40);
    Arc* a = findArc(box);
    check(a && std::fabs(a->body->getSweepAngle() * 180 / M_PI - 90) < 0.01, "Yakınlaştırmadan sonra yay baştan ölçülür");
    s.sceneOk("Parmak modu, yay");
}

static void test_finger_aim_polyline() {
    printf("test_finger_aim_polyline\n");
    ShapeBox box; UiSession s(box);
    s.pickShape(SHAPE_POLYLINE);
    s.aimPlace(-50, 0); s.aimPlace(0, 30); s.aimPlace(2, 30);      // 2 birimlik kısa parça da çizilir
    s.aimTap(50, 0);                                               // kısa dokunuş da nokta koyar
    check(countLines(box) == 3 && box.coincidentGroups.size() == 2, "Çoklu çizgi: 4 nokta → 3 bağlı parça");
    s.aimTap(50.5, 0.5);
    check(countLines(box) == 3 && s.u.r.drawing()->placedPoints() == 0, "Son noktaya yeniden dokunmak bitirir");
    s.aimPlace(-50, -50);
    check(countLines(box) == 3 && s.u.r.drawing()->placedPoints() == 1, "Sonraki nokta yeni zincir başlatır");
    s.setMode(SELECT);
    check(s.u.r.drawing()->placedPoints() == 0, "Araçtan çıkınca yarım zincir bırakılır");

    // Snap açık: başlangıca dönünce kapanır.
    ShapeBox b2; UiSession t(b2, true);
    t.pickShape(SHAPE_POLYLINE);
    t.aimPlace(-50, 13); t.aimPlace(30, 47); t.aimPlace(21, -38); t.aimPlace(-49, 14);
    check(countLines(b2) == 3 && b2.coincidentGroups.size() == 3 && t.u.r.drawing()->placedPoints() == 0, "Snap ile başlangıca dönünce üçgen kapanır");
    t.sceneOk("Parmak modu, kapalı çoklu çizgi");
}

// ── SEÇ + TAŞI TUTAMAĞI (2026-12-23): parmak tutamakta (şekilden uzakta), şekil aynı miktarda kayar ──
static void dragHandle(UiSession& s, double fx, double fy, double dx, double dy, int steps = 12) {
    s.u.r.dragSelection(ACTION_DOWN, UiRig::sx(fx), UiRig::sy(fy)); s.frame();
    for (int i = 1; i <= steps; ++i) { s.u.r.dragSelection(ACTION_MOVE, UiRig::sx(fx + dx * i / steps), UiRig::sy(fy + dy * i / steps)); s.frame(); }
    s.u.r.dragSelection(ACTION_UP, UiRig::sx(fx + dx), UiRig::sy(fy + dy)); s.frame();
}

// Metamorfik tohum 21: küçük yuvarlatmada R sayısı teğet simgesinin üstüne biniyor. Simgenin ortasına dokunmak iki yönde de
// simgeyi, sayının simgesiz yerine dokunmak sayıyı seçmeli.
static void test_symbol_under_number() {
    printf("test_symbol_under_number\n");
    for (double m : {1.0, -1.0}) {
        const std::string tag = m > 0 ? " (A)" : " (aynada)";
        ShapeBox box; UiSession s(box, /*snap=*/true);
        s.drawLine(m * -49.339389801025391, 0, m * 15.434346774458319, -81.096740154095897);
        s.drawRect(m * -23.829688457598976, 31.611440897045412, m * -48.380458133945481, -5.2776714523215134);
        s.setMode(20); s.tap(m * 15.434349060058594, -81.096733093261719); s.tap(m * -20.77882194519043, 28.560567855834957); fuzzCloseDialogs(s);
        s.setMode(21); s.tap(m * -49.343325466479882, -29.653786565425584); s.tap(m * -4.7789396953944561, -52.492559147892933);
        check(s.answer(3.0670486089665667), "Yuvarlatma kuruldu" + tag);
        fuzzCloseDialogs(s);
        auto count = [&](GeometricConstraintType t) { int n = 0; for (auto& gc : box.geometricConstraints) n += gc.type == t; return n; };
        check(count(GC_TANGENT) == 2 && count(GC_RADIUS) == 1, "İki teğet, bir yarıçap" + tag);
        s.setMode(DELETE_CONSTRAINT); s.tap(m * -43.938179079655725, -6.3667424447513978);
        check(count(GC_TANGENT) == 1 && count(GC_RADIUS) == 1, "Simgenin ortasına dokununca simge silinir, sayı değil" + tag);
        DimensionLabelLayout::Box lb;
        for (auto& gc : box.geometricConstraints) if (gc.type == GC_RADIUS) check(DimensionLabelLayout::labelBox(&box, gc, 1.f, lb), "Sayının yeri var" + tag);
        s.setMode(DELETE_CONSTRAINT); s.tap(lb.minX + 1, lb.minY + 1);
        check(count(GC_TANGENT) == 1 && count(GC_RADIUS) == 0, "Sayının boş köşesine dokununca sayı silinir" + tag);
    }
}
static void test_selection_handle() {
    printf("test_selection_handle\n");
    auto near = [](double a, double b) { return std::fabs(a - b) < 2e-3; };
    double v[5];
    {
        ShapeBox box; UiSession s(box);
        Line* a = s.drawLine(-40, 0, 0, 10); Line* b = s.drawLine(-40, 3, 0, 13);
        s.setMode(SELECT);
        check(!s.u.r.getSelectionBox(v), "Seçim yokken düğme yok");
        s.aimPlace(-20, 5, -30, -20);
        check(a->isSelected() && !b->isSelected(), "Seç: artının altındaki çizgi seçilir");
        s.aimPlace(-20, 8);
        check(!a->isSelected() && b->isSelected(), "Yeniden Seç: önceki seçim bırakılır");
        s.aimPlace(-20, 8);
        check(b->isSelected(), "Seçili şekil yeniden seçilince seçili kalır");
        s.aimPlace(60, 60);
        check(b->isSelected(), "Boşta kaldırmak seçimi değiştirmez");
        check(s.u.r.getSelectionBox(v) && (int)v[0] == 3 && std::fabs(v[1] - UiRig::sx(-40)) < 0.5 && std::fabs(v[2] - UiRig::sy(13)) < 0.5 &&
              std::fabs(v[3] - UiRig::sx(0)) < 0.5 && std::fabs(v[4] - UiRig::sy(3)) < 0.5, "Düğmelerin kutusu çizginin ekrandaki yeri");
        const std::string before = box.save();
        dragHandle(s, 0, -40, 0, 0);
        check(box.save() == before && b->isSelected(), "Tutamağa dokunmak hiçbir şeyi oynatmaz");
        dragHandle(s, 0, -40, 25, 30);
        check(near(b->x1, -15) && near(b->y1, 33) && near(b->x2, 25) && near(b->y2, 43), "Çizgi parmakla aynı miktarda kayar");
        check(near(a->x1, -40) && near(a->y1, 0) && b->isSelected(), "Öbür çizgi yerinde, seçim sürer");
        const std::string after = box.save();
        box.undo(); s.u.r.onSceneReplaced(); s.frame();
        check(box.save() == before, "Taşıma tek geri alma adımı");
        box.redo(); s.u.r.onSceneReplaced(); s.frame();
        check(box.save() == after, "İleri al son yeri getirir");
        s.sceneOk("Taşı tutamağı, çizgi");
    }
    {   // uç: yalnız o uç; daire: yarıçap değişmez, merkez kayar
        ShapeBox box; UiSession s(box);
        Line* a = s.drawLine(-40, 0, 0, 10); Ring* c = s.drawCircle(50, 20, 12);
        s.setMode(SELECT);
        s.aimPlace(0, 10);
        check(s.u.r.getSelectionBox(v) && (int)v[0] == 1, "Uç seçiliyken çöp kutusu yok");
        dragHandle(s, 20, -30, 10, 5);
        check(near(a->x1, -40) && near(a->y1, 0) && near(a->x2, 10) && near(a->y2, 15), "Yalnız seçili uç taşınır");
        s.aimPlace(62, 20);
        check(c->isSelected() && !a->isSelected(), "Daire kenarından seçilir");
        dragHandle(s, 20, -30, -20, -35);
        check(near(c->radius, 12) && near(c->getCenterX(), 30) && near(c->getCenterY(), -15), "Daire taşınır, yarıçapı değişmez");
        s.drag(18, -15, 10, -15);
        check(!near(c->radius, 12) && c->isSelected(), "Kenarından doğrudan çekmek eskisi gibi yarıçapı değiştirir; seçili kalır");
        // Birlikte seçilenlerden birini DOĞRUDAN tutup sürüklemek: hepsi taşınır, tutulan da seçili kalır (eskiden griye dönüyordu).
        for (auto* sh : box.shapes) ShapeRepository::selectWholeShape(sh);
        const double ax = a->x1, cx = c->getCenterX();
        const float mx = (a->x1 + a->x2) / 2, my = (a->y1 + a->y2) / 2;
        s.drag(mx, my, mx + 6, my - 4);
        check(near(a->x1, ax + 6) && near(c->getCenterX(), cx + 6), "Seçilenler birlikte sürüklenir");
        std::vector<BasicShape*> pts, bodies; a->getSubShapes(pts, bodies);
        bool whole = !bodies.empty(); for (auto* q : bodies) whole = whole && q->isSelected;
        check(whole && c->isSelected(), "Birlikte sürüklenen şekillerin hepsi seçili kalır");
        double after[5];
        check(s.u.r.getSelectionBox(after) && (int)after[0] == 3, "Toplu sürükleme bitince taşı ve sil düğmeleri döner");
        s.tap(mx + 6, my - 4);
        a->getSubShapes(pts, bodies);
        check(!a->isSelected() && c->isSelected(), "Sürüklemeden dokunmak yalnız o şeklin seçimini kaldırır");
        const size_t many = box.shapes.size();
        fuzzDeleteSelected(s);
        check(box.shapes.size() == many - 1 && std::find(box.shapes.begin(), box.shapes.end(), (Shape*)a) != box.shapes.end(), "Seçimden çıkarılan şekil silinmez");
        s.tap((a->x1 + a->x2) / 2, (a->y1 + a->y2) / 2);
        check(ShapeRepository::selectedPart(&box).count == 1 && !ShapeRepository::selectedPart(&box).grip, "Gövdesinden seçildi");
        s.tap(a->x2, a->y2);
        check(ShapeRepository::selectedPart(&box).grip, "Seçili çizginin ucuna dokununca yalnız uç seçilir");
        s.sceneOk("Taşı tutamağı, uç ve daire");
    }
    {   // köşede bağlı üçgen: komşular izler, köşeler açılmaz; kutuyla seçilen hepsi birlikte
        ShapeBox box; UiSession s(box, true);
        s.pickShape(SHAPE_POLYLINE);
        s.aimPlace(-50, 13); s.aimPlace(30, 47); s.aimPlace(21, -38); s.aimPlace(-49, 14);
        s.setMode(SELECT);
        s.aimPlace(-10, 30);
        dragHandle(s, 0, -60, 9, 12);
        check(worstCoincidentGap(box) < 1e-6, "Üçgenin kenarı taşınınca köşeler kapalı");
        for (auto* sh : box.shapes) sh->clearSelection();
        for (auto* sh : box.shapes) ShapeRepository::selectWholeShape(sh);
        std::vector<double> xs; for (auto* sh : box.shapes) xs.push_back(sh->getIntersectionData().line.x1);
        dragHandle(s, 0, -60, -14, 6);
        bool all = true;
        for (size_t i = 0; i < box.shapes.size(); ++i) all = all && near(box.shapes[i]->getIntersectionData().line.x1, xs[i] - 14);
        check(all && worstCoincidentGap(box) < 1e-6, "Birden çok şekil birlikte kayar");
        const std::string after = box.save();
        box.undo(); s.u.r.onSceneReplaced(); s.frame(); box.redo(); s.u.r.onSceneReplaced(); s.frame();
        check(box.save() == after, "Toplu taşımanın son karesi de geçmişte");
        // Kare gecikirse birden çok hareket tek kareye düşer: hiçbiri kaybolmamalı (seçim parmağın gerisinde kalıyordu).
        for (auto* sh : box.shapes) ShapeRepository::selectWholeShape(sh);      // geri al / ileri al seçimi bıraktı
        const double was = box.shapes[0]->getIntersectionData().line.x1;
        s.u.r.dragSelection(ACTION_DOWN, UiRig::sx(0), UiRig::sy(-60)); s.frame();
        for (int i = 1; i <= 12; ++i) { s.u.r.dragSelection(ACTION_MOVE, UiRig::sx(2 * i), UiRig::sy(-60)); if (i % 4 == 0) s.frame(); }
        s.u.r.dragSelection(ACTION_UP, UiRig::sx(24), UiRig::sy(-60)); s.frame();
        check(near(box.shapes[0]->getIntersectionData().line.x1, was + 24), "Geciken karede toplu taşıma hareket kaybetmez");
        s.sceneOk("Taşı tutamağı, üçgen");
    }
    {   // kesişim noktası taşımadan sonra yeni yerinde; kendisi taşınamaz
        ShapeBox box; UiSession s(box);
        Line* a = s.drawLine(-40, 0, 40, 0.5); s.drawLine(10, -30, 11, 30);
        s.setMode(INTERSECTION); s.tap(-20, 0.1); s.tap(10.8, 20);
        s.setMode(SELECT);
        auto* p = dynamic_cast<Point*>(box.shapes.back());
        check(p != nullptr, "Kesişim noktası oluştu"); if (!p) return;
        s.aimPlace(p->x, p->y);
        check(p->isSelected() && s.u.r.getSelectionBox(v) && ((int)v[0] & 1) == 0, "Kesişim noktasında taşı düğmesi yok");
        s.aimPlace(-20, 0.1);
        dragHandle(s, 0, -50, 0, 12);
        p = dynamic_cast<Point*>(box.shapes.back());
        check(p && near(p->y, a->y1 + (a->y2 - a->y1) * (p->x - a->x1) / (a->x2 - a->x1)) && p->y > 10, "Taşıma bitince kesişim noktası yeni yerinde");
        for (auto* sh : box.shapes) if (dynamic_cast<Line*>(sh)) ShapeRepository::selectWholeShape(sh);
        dragHandle(s, 0, -50, 7, -5);
        p = dynamic_cast<Point*>(box.shapes.back());
        check(p && near(p->y, a->y1 + (a->y2 - a->y1) * (p->x - a->x1) / (a->x2 - a->x1)), "Toplu taşımada da");
        for (auto* sh : box.shapes) if (dynamic_cast<Line*>(sh)) ShapeRepository::selectWholeShape(sh);
        const double wasX = a->x1, qx = a->x1 + 0.25 * (a->x2 - a->x1), qy = a->y1 + 0.25 * (a->y2 - a->y1);
        s.drag(qx, qy, qx + 6, qy + 9);
        p = dynamic_cast<Point*>(box.shapes.back());
        check(near(a->x1, wasX + 6) && p && near(p->y, a->y1 + (a->y2 - a->y1) * (p->x - a->x1) / (a->x2 - a->x1)), "Parmakla toplu taşımada da");
        s.sceneOk("Taşı tutamağı, kesişim");
    }
}

static void test_finger_aim_interruptions() {
    printf("test_finger_aim_interruptions\n");
    ShapeBox box; UiSession s(box, true);
    s.drawLine(-60, 40, 20, 70);
    const std::string before = box.save();
    s.pickShape(SHAPE_LINE);
    s.aimPlace(21, 69);                       // öbür çizginin ucuna yakalanır
    s.aim(DrawingManager::AIM_BEGIN, 50, 0); s.aimAbort();
    check(s.u.r.drawing()->placedPoints() == 1, "Yakınlaştırma: çizginin başlangıcı kalır");
    s.aimTap(20, 70);
    check(s.u.r.drawing()->placedPoints() == 1 && countLines(box) == 1, "Aynı yere ikinci dokunuş şekli düşürmez");
    s.aimPlace(63, 11);
    check(countLines(box) == 2 && box.coincidentGroups.size() == 1, "Araya yakınlaştırma girse de uç çakışık olur");
    s.sceneOk("Parmak modu, yakalama");
    s.box.undo(); s.u.r.onSceneReplaced(); s.frame();
    check(countLines(box) == 1, "Çizgi ve çakışığı tek geri alma adımı");
    s.pickShape(SHAPE_RING); s.aimPlace(0, -40);
    check(!s.u.r.isIdleForRecording(), "Yarım şekil varken kayıt parçası döndürülmez");
    s.setMode(SELECT); s.frame();
    check(box.save() == before && s.u.r.drawing()->placedPoints() == 0, "Yarım daire araçtan çıkınca iz bırakmaz");
    // Kalem yolu değişmedi: parmak modunda başlanıp kalemle bitirilen çizgi yeni jest sayılır.
    s.pickShape(SHAPE_LINE); s.aimPlace(-80, -60);
    s.drag(-30, -63, 41, -88);
    auto* l = dynamic_cast<Line*>(s.lastShape());
    check(countLines(box) == 2 && l && std::fabs(l->x1 + 30) < 0.01, "Kalemle basıp sürüklemek eskisi gibi tek jest");
}

static void test_ui_construction_mode() {
    printf("test_ui_construction_mode\n");
    ShapeBox box; UiSession s(box);
    Line* plain = s.drawLine(-60, 60, -20, 60);
    check(plain && !plain->isConstruction, "Yardımcı mod kapalı: çizgi normal");
    s.u.r.setConstructionMode(true);
    const DrawShape tools[] = {SHAPE_POINT, SHAPE_LINE, SHAPE_RING, SHAPE_RECT, SHAPE_POLYLINE, SHAPE_POLYGON, SHAPE_ELLIPSE};
    double y = 40;
    for (DrawShape t : tools) {
        const size_t n = box.shapes.size();
        s.setMode(DRAW); s.u.r.setDrawShape(t); s.frame();
        s.drag(-40, y, -22, y - 11);
        bool all = box.shapes.size() > n;
        for (size_t i = n; i < box.shapes.size(); ++i) all = all && box.shapes[i]->isConstruction;
        check(all, "Yardımcı mod açık: araç " + std::to_string((int)t) + " yardımcı şekil üretti");
        y -= 18;
    }
    check(!box.shapes.front()->isConstruction, "Önceden çizilen çizgi normal kaldı");
    const size_t full = box.shapes.size();
    const std::string saved = box.save();
    box.undo(); s.u.r.onSceneReplaced(); s.frame();
    check(box.shapes.size() == full - 1, "Yardımcı elips tek geri alma adımı");
    box.redo(); s.u.r.onSceneReplaced(); s.frame();
    check(box.save() == saved && box.shapes.back()->isConstruction, "Yinele: elips yine yardımcı");
    s.u.r.setConstructionMode(false);
    Line* again = s.drawLine(20, 60, 60, 60);
    check(again && !again->isConstruction, "Yardımcı mod kapandı: çizgi normal");
}

// Basılı tutma menüsü yalnız boş alanda açılır ve boş alana inmek seçimi korur (yoksa Seçileni Sil hiç görünmezdi).
static void test_ui_empty_canvas_touch_keeps_selection() {
    printf("test_ui_empty_canvas_touch_keeps_selection\n");
    ShapeBox box; UiSession s(box);
    Line* l = s.drawLine(-60, 60, -20, 60);
    s.u.ev(ACTION_DOWN, 40, -50); check(!s.u.r.isTouchOnEmptyCanvas(), "Çizim modunda boş alan sayılmaz");
    s.u.r.cancelActiveGesture(); s.setMode(SELECT);
    s.tap(-40, 60); check(l && l->isSelected(), "Çizgi seçildi");
    s.u.ev(ACTION_DOWN, 40, -50);
    check(s.u.r.isTouchOnEmptyCanvas(), "SELECT: boş alan"); check(l->isSelected(), "Boş alana inmek seçimi korur");
    s.u.r.cancelActiveGesture(); check(!s.u.r.isTouchOnEmptyCanvas(), "İptal sonrası kaydırma yok");
    s.u.ev(ACTION_UP, 40, -50); s.frame(); check(l->isSelected(), "Parmak kalkınca seçim sürüyor");
    s.u.ev(ACTION_DOWN, -30, 60); check(!s.u.r.isTouchOnEmptyCanvas(), "SELECT: şeklin üstü boş alan değil");
    s.u.ev(ACTION_UP, -30, 60); s.frame();
}

static void test_ui_still_press_adds_no_undo_step() {
    printf("test_ui_still_press_adds_no_undo_step\n");
    ShapeBox box; UiSession s(box);
    s.drawLine(-60, -40, 20, 20); s.u.r.setSnapEnabled(true); s.drawLine(20, 20, 60, -40);
    s.setMode(SELECT);
    const size_t n = box.history.undoStack.size(); const std::string before = box.save();
    const float x = 44.4f, y = -16.7f;
    s.u.ev(ACTION_DOWN, x, y); s.frame();
    for (float d : {0.0f, 0.0f, 0.2f, -0.2f}) { s.u.ev(ACTION_MOVE, x + d, y); s.frame(); }
    s.u.ev(ACTION_UP, x, y); s.frame();
    check(box.save() == before, "Basılı tutup seçmek (titreyen parmakla bile) hiçbir şeyi oynatmaz");
    check(box.history.undoStack.size() == n, "Seçmek geri alma adımı eklemez");
    s.u.ev(ACTION_DOWN, x, y); s.frame();
    s.u.ev(ACTION_MOVE, x + 20, y); s.frame(); s.u.ev(ACTION_UP, x + 20, y); s.frame();
    check(box.save() != before && box.history.undoStack.size() == n + 1, "Gerçek sürükleme taşır ve TEK adım yazar");
}

static void test_ui_geometric_constraint_modes() {
    printf("test_ui_geometric_constraint_modes\n");
    ShapeBox box; UiSession s(box);
    Line* a = s.drawLine(-70, 20, -20, 35);
    Line* b = s.drawLine(10, -20, 60, 10);
    if (!a || !b) { check(false, "UI kısıt: çizgiler çizilemedi"); return; }
    s.setMode(HORIZONTAL); s.tap((a->x1 + a->x2) / 2, (a->y1 + a->y2) / 2);
    check(std::fabs(a->y1 - a->y2) < 1e-9 && countGc(box, GC_HORIZONTAL) == 1, "UI Yatay: gövdeye dokunuş çizgiyi yatay yapar");
    check(s.mode == HORIZONTAL, "UI Yatay: Kotlin modda kalır (çıkış ancak boş alana dokununca)");
    s.setMode(PARALLEL);
    s.tap((a->x1 + a->x2) / 2, (a->y1 + a->y2) / 2);
    s.tap((b->x1 + b->x2) / 2, (b->y1 + b->y2) / 2);
    const double cross = (a->x2 - a->x1) * (b->y2 - b->y1) - (a->y2 - a->y1) * (b->x2 - b->x1);
    check(countGc(box, GC_PARALLEL) == 1 && std::fabs(cross) < 1e-6, "UI Paralel: iki gövde dokunuşu → paralel (çapraz çarpım " + std::to_string(cross) + ")");
    s.setMode(EQUAL_LENGTH);
    s.tap((a->x1 + a->x2) / 2, (a->y1 + a->y2) / 2);
    s.tap((b->x1 + b->x2) / 2, (b->y1 + b->y2) / 2);
    check(countGc(box, GC_EQUAL_LENGTH) == 1 && std::fabs(lineLen(a) - lineLen(b)) < 1e-6, "UI Eş Uzunluk: iki çizgi eşit boy");
    s.sceneOk("UI geometrik kısıtlar");
}

static void test_ui_length_and_distance_dialogs() {
    printf("test_ui_length_and_distance_dialogs\n");
    ShapeBox box; UiSession s(box);
    Line* a = s.drawLine(-60, 30, -10, 30);
    Line* b = s.drawLine(20, -40, 50, -10);
    if (!a || !b) { check(false, "UI ölçü: çizgiler çizilemedi"); return; }
    // Uzunluk: gövdeye tek dokunuş → diyalog, varsayılan = mevcut boy
    s.setMode(LENGTH); s.tap((a->x1 + a->x2) / 2, a->y1);
    check(s.dialogOpen() && approx(s.dialogDefault(), lineLen(a), 1e-6) && s.dialogTitle() == "Uzunluk",
          "UI Uzunluk: diyalog mevcut boyla dolu açılır (başlık: " + s.dialogTitle() + ")");
    s.answer(42.125);
    check(std::fabs(lineLen(a) - 42.125) < 1e-9 && countGc(box, GC_LENGTH) == 1, "UI Uzunluk: 42.125 tam uygulanır (1e-9)");
    check(s.mode == SELECT, "UI Uzunluk: diyalog sonrası SELECT'e dönülür (Kotlin)");
    // Mesafe: uç → uç
    s.setMode(LENGTH); s.tap(a->x1, a->y1); s.tap(b->x1, b->y1);
    check(s.dialogOpen() && s.dialogTitle() == "Mesafe", "UI Mesafe: iki uca dokunuş → Mesafe diyaloğu");
    s.answer(80);
    check(std::fabs(std::hypot(a->x1 - b->x1, a->y1 - b->y1) - 80) < 1e-9, "UI Mesafe: iki uç arası 80 (1e-9)");
    // Yatay mesafe: uç → Y ekseni
    s.setMode(DISTANCE_H); s.tap(b->x2, b->y2); s.tap(0, 120);
    check(s.dialogOpen() && s.dialogTitle() == "Yatay mesafe", "UI Yatay mesafe: uç + Y ekseni → diyalog");
    s.answer(55);
    check(std::fabs(std::fabs(b->x2) - 55) < 1e-9, "UI Yatay mesafe: ucun Y eksenine yatay uzaklığı 55");
    // Tanımsız kombinasyon: Yatay mesafe + X ekseni → reddedilir, diyalog açılmaz
    s.setMode(DISTANCE_H); s.tap(a->x2, a->y2); s.tap(80, 0);
    check(!s.dialogOpen() && !s.warning().empty(), "UI Yatay mesafe + X ekseni: diyalogsuz reddedilir, uyarı verilir");
    s.sceneOk("UI ölçü diyalogları");
}

static void test_ui_dialog_cancel_leaves_scene_unchanged() {
    printf("test_ui_dialog_cancel_leaves_scene_unchanged\n");
    ShapeBox box; UiSession s(box);
    Line* a = s.drawLine(-50, 0 + 20, 30, 20);
    if (!a) { check(false, "UI iptal: çizgi yok"); return; }
    const std::string before = box.save();
    s.setMode(LENGTH); s.tap(-10, 20);
    check(s.cancelDialog(), "UI iptal: diyalog açılmıştı");
    s.exitToSelect();
    check(box.save() == before && box.geometricConstraints.empty(), "UI iptal: sahne ve kısıt listesi değişmedi");
    // Bir sonraki dokunuş eski bekleyen ölçüyü HORTLATMAMALI
    s.setMode(HORIZONTAL); s.tap(-10, 20);
    check(!s.dialogOpen() && countGc(box, GC_LENGTH) == 0, "UI iptal: sonraki işlemde eski ölçü diyaloğu geri gelmez");
    s.sceneOk("UI diyalog iptali");
}

static void test_ui_angle_and_radius_modes() {
    printf("test_ui_angle_and_radius_modes\n");
    ShapeBox box; UiSession s(box);
    Line* a = s.drawLine(-60, 20, -10, 20);
    Line* b = s.drawLine(-60, 20, -30, 60);
    Ring* c = s.drawCircle(40, -40, 15);
    if (!a || !b || !c) { check(false, "UI açı: şekiller yok"); return; }
    s.setMode(ANGLE); s.tap(-20, 20); s.tap((b->x1 + b->x2) / 2, (b->y1 + b->y2) / 2);
    check(s.dialogOpen() && s.dialogTitle() == "Açı (°)", "UI Açı: iki çizgi gövdesi → açı diyaloğu");
    s.answer(60);
    check(approx(dirAngleDeg(a, b), 60, 1e-6) || approx(dirAngleDeg(a, b), 120, 1e-6), "UI Açı: 60° uygulandı (" + std::to_string(dirAngleDeg(a, b)) + ")");
    s.setMode(ANGLE); s.tap((b->x1 + b->x2) / 2 + 0.0, (b->y1 + b->y2) / 2); s.tap(80, 0);
    check(s.dialogOpen(), "UI Açı: çizgi + X ekseni → diyalog");
    s.cancelDialog(); s.exitToSelect();
    s.setMode(RADIUS); s.tap(c->x + c->radius, c->y);
    check(s.dialogOpen() && s.dialogTitle() == "Yarıçap" && approx(s.dialogDefault(), c->radius, 1e-6), "UI Yarıçap: daire gövdesi → diyalog mevcut yarıçapla");
    s.answer(12.5);
    check(std::fabs(c->radius - 12.5) < 1e-9, "UI Yarıçap: 12.5 tam");
    s.sceneOk("UI açı + yarıçap");
}

static void test_ui_fixed_point_dialog() {
    printf("test_ui_fixed_point_dialog\n");
    ShapeBox box; UiSession s(box);
    Line* a = s.drawLine(-40, -30, 20, 10);
    if (!a) { check(false, "UI sabit nokta: çizgi yok"); return; }
    const double x0 = a->x1, y0 = a->y1;
    s.setMode(FIXED_POINT); s.tap(a->x1, a->y1);
    check(s.fixedOpen() && approx(s.u.r.getPendingFixedPointDefaultX(), x0, 1e-9) && approx(s.u.r.getPendingFixedPointDefaultY(), y0, 1e-9),
          "UI Sabit Nokta: diyalog ucun TAM koordinatıyla dolu");
    s.answerFixedDefault();
    check(a->x1 == x0 && a->y1 == y0, "UI Sabit Nokta: düzenlenmeden onay → uç kıpırdamadı (bit bit)");
    s.setMode(FIXED_POINT); s.tap(a->x2, a->y2);
    s.answerFixed(25.375, 12.5);
    check(std::fabs(a->x2 - 25.375) < 1e-9 && std::fabs(a->y2 - 12.5) < 1e-9, "UI Sabit Nokta: (25.375, 12.5) tam");
    s.sceneOk("UI sabit nokta");
}

static void test_ui_trim_and_extend() {
    printf("test_ui_trim_and_extend\n");
    ShapeBox box; UiSession s(box);
    // Haç: yatay çizgi, dikey çizgi; yatayın sağ ucunu kırp
    Line* h = s.drawLine(-60, 0 + 30, 60, 30);
    Line* v = s.drawLine(0, -10, 0, 70);
    if (!h || !v) { check(false, "UI kırp: çizgiler yok"); return; }
    s.setMode(TRIM); s.tap(40, 30);
    double maxX = -1e9;
    for (Shape* sh : box.shapes) if (auto* l = dynamic_cast<Line*>(sh)) if (std::fabs(l->y1 - 30) < 1e-6 && std::fabs(l->y2 - 30) < 1e-6) maxX = std::max({maxX, l->x1, l->x2});
    check(std::fabs(maxX - 0.0) < 1e-6 && countLines(box) == 2, "UI Kırp: yatayın sağ parçası dikeyde biter (maxX " + std::to_string(maxX) + ")");
    check(s.mode == TRIM, "UI Kırp: yapışkan mod");
    s.sceneOk("UI kırp");
    // Uzat: kısa çizgi dikeye kadar uzar
    Line* k = s.drawLine(-50, 55, -20, 55);
    if (!k) { check(false, "UI uzat: çizgi yok"); return; }
    s.setMode(EXTEND); s.tap(-22, 55);
    check(std::fabs(std::max(k->x1, k->x2) - 0.0) < 1e-6, "UI Uzat: sağ uç dikey çizgiye ulaşır (" + std::to_string(std::max(k->x1, k->x2)) + ")");
    s.sceneOk("UI uzat");
}

static void test_ui_fillet_and_chamfer() {
    printf("test_ui_fillet_and_chamfer\n");
    ShapeBox box; UiSession s(box);
    s.drawRect(-50, -30, 50, 40);
    // Sağ üst köşe: üst kenar + sağ kenar → yuvarlat r=8
    s.setMode(FILLET); s.tap(30, 40); s.tap(50, 20);
    check(s.dialogOpen() && s.dialogTitle() == "Yuvarlatma yarıçapı", "UI Yuvarlat: iki kenar → yarıçap diyaloğu");
    s.answer(8);
    Arc* f = findArc(box);
    check(f && std::fabs(f->getRadius() - 8) < 1e-9 && std::fabs(f->getCenterX() - 42) < 1e-4 && std::fabs(f->getCenterY() - 32) < 1e-4,
          "UI Yuvarlat: r=8 yay köşeden 8 içeride");
    check(s.mode == FILLET, "UI Yuvarlat: yapışkan");
    s.sceneOk("UI yuvarlat");
    // Sol alt köşe: pah 5
    s.setMode(CHAMFER); s.tap(-30, -30); s.tap(-50, -10);
    check(s.dialogOpen() && s.dialogTitle() == "Pah mesafesi", "UI Pah: iki kenar → mesafe diyaloğu");
    const int before = countLines(box);
    s.answer(5);
    check(countLines(box) == before + 1, "UI Pah: bir pah kenarı eklendi");
    bool found = false;
    for (Shape* sh : box.shapes) if (auto* l = dynamic_cast<Line*>(sh)) if (l->isChamferEdge) found = std::fabs(lineLen(l) - 5 * std::sqrt(2.0)) < 1e-6;
    check(found, "UI Pah: pah kenarı 5√2 boyunda");
    s.sceneOk("UI pah");
}

static void test_ui_offset() {
    printf("test_ui_offset\n");
    ShapeBox box; UiSession s(box);
    Line* a = s.drawLine(-50, 0 + 10, 50, 10);
    Ring* c = s.drawCircle(0, -60, 20);
    if (!a || !c) { check(false, "UI öteleme: şekil yok"); return; }
    s.setMode(OFFSET); s.tap(0, 12);
    check(s.dialogOpen() && s.dialogTitle() == "Öteleme mesafesi", "UI Öteleme: gövde → mesafe diyaloğu");
    s.answer(7.5);
    bool parallelAt = false;
    for (Shape* sh : box.shapes) if (auto* l = dynamic_cast<Line*>(sh)) if (l != a && std::fabs(perpDistD(l->x1, l->y1, a) - 7.5) < 1e-9 && std::fabs(perpDistD(l->x2, l->y2, a) - 7.5) < 1e-9 && l->y1 > a->y1) parallelAt = true;
    check(parallelAt, "UI Öteleme: dokunulan tarafta (yukarı) 7.5 ötede kopya");
    s.setMode(OFFSET); s.tap(0, -60 + 18);   // dairenin İÇİNE yakın
    s.answer(5);
    bool inner = false;
    for (Shape* sh : box.shapes) if (auto* r = dynamic_cast<Ring*>(sh)) if (r != c && std::fabs(c->radius - r->radius - 5) < 1e-9 && r->x == c->x && r->y == c->y) inner = true;
    check(inner, "UI Öteleme: daire içten → r 15");
    s.sceneOk("UI öteleme");
}

static void test_ui_mirror_and_symmetric() {
    printf("test_ui_mirror_and_symmetric\n");
    ShapeBox box; UiSession s(box);
    Line* a = s.drawLine(20, 10, 60, 40);
    if (!a) { check(false, "UI aynala: çizgi yok"); return; }
    s.setMode(MIRROR); s.tap(40, 25); s.tap(0, 120);   // Y ekseni
    bool mirrored = false;
    for (Shape* sh : box.shapes) if (auto* l = dynamic_cast<Line*>(sh)) if (l != a &&
        std::fabs(l->x1 + a->x1) < 1e-9 && std::fabs(l->y1 - a->y1) < 1e-9 && std::fabs(l->x2 + a->x2) < 1e-9 && std::fabs(l->y2 - a->y2) < 1e-9) mirrored = true;
    check(mirrored, "UI Aynala: Y eksenine göre kopya");
    s.sceneOk("UI aynala");
    // Simetri: iki ayrı çizginin uçları, eksen = X ekseni
    Line* p = s.drawLine(-70, 60, -40, 70);
    Line* q = s.drawLine(-70, -50, -40, -80);
    if (!p || !q) { check(false, "UI simetri: çizgiler yok"); return; }
    const double qx1 = q->x1, qy1 = q->y1, px1 = p->x1, py1 = p->y1;
    const int symBefore = countGc(box, GC_SYMMETRIC);   // Aynala kopyasını da Simetri kısıtlarıyla bağlar
    s.setMode(SYMMETRIC); s.tap(p->x2, p->y2); s.tap(q->x2, q->y2); s.tap(-90, 0);
    printf("  [ÖLÇÜM] simetri: p uç (%.12f, %.12f)  q uç (%.12f, %.12f)  gc=%d\n", p->x2, p->y2, q->x2, q->y2, countGc(box, GC_SYMMETRIC));
    const double slideP = std::hypot(p->x1 - px1, p->y1 - py1), slideQ = std::hypot(q->x1 - qx1, q->y1 - qy1);
    printf("  [ÖLÇÜM] simetri: KISITSIZ başlangıç uçlarının kayması p %.2e  q %.2e; q (%.4f,%.4f)-(%.4f,%.4f) boy %.4f (önce %.4f)\n", slideP, slideQ, q->x1, q->y1, q->x2, q->y2, lineLen(q), std::hypot(30.0, 30.0));
    // BULGU 2 (2026-11-25): q'nun kısıtsız başlangıç ucu 11.24 birim kayıyordu (GC_SYMMETRIC hardPositionedGrips'te yoktu).
    check(slideP < 1e-6 && slideQ < 1e-6, "UI Simetri: kısıta katılmayan uçlar YERİNDE kalır");
    check(countGc(box, GC_SYMMETRIC) == symBefore + 1 && std::fabs(p->x2 - q->x2) < 1e-9 && std::fabs(p->y2 + q->y2) < 1e-9,
          "UI Simetri: iki uç X eksenine göre simetrik");
    s.sceneOk("UI simetri");
}

static void test_ui_array_rotate_scale() {
    printf("test_ui_array_rotate_scale\n");
    ShapeBox box; UiSession s(box);
    Ring* c = s.drawCircle(-60, 60, 8);
    if (!c) { check(false, "UI dizi: daire yok"); return; }
    // Dizi: daire → adım vektörü (+25, 0) → adet 4
    s.setMode(ARRAY); s.tap(-52, 60); s.tap(-27, 60);
    check(s.dialogOpen(), "UI Dizi: şekil + adım → adet diyaloğu (" + s.dialogTitle() + ")");
    s.answer(4);
    check(countRings(box) == 4, "UI Dizi: 4 daire (" + std::to_string(countRings(box)) + ")");
    s.sceneOk("UI dizi");
    // Döndür: çizgi, pivot = orijin, 90°, 2 örnek
    Line* a = s.drawLine(20, -20, 60, -20);
    if (!a) { check(false, "UI döndür: çizgi yok"); return; }
    s.setMode(ROTATE); s.tap(40, -20); s.tap(0, 0);
    check(s.u.r.isPendingRotateRequest(), "UI Döndür: şekil + pivot → açı diyaloğu");
    s.answerRotate(90, 2, false);
    bool rotated = false;
    for (Shape* sh : box.shapes) if (auto* l = dynamic_cast<Line*>(sh)) if (l != a &&
        std::fabs(l->x1 - (-a->y1)) < 1e-9 && std::fabs(l->y1 - a->x1) < 1e-9 && std::fabs(l->x2 - (-a->y2)) < 1e-9 && std::fabs(l->y2 - a->x2) < 1e-9) rotated = true;
    check(rotated, "UI Döndür: kopya, orijinalin orijin etrafında tam 90° dönmüşü (1e-9)");
    s.sceneOk("UI döndür");
    // Ölçekle: bağımsız daire, pivot merkezi, ×2 yerinde
    Ring* d = s.drawCircle(60, 60, 10);
    if (!d) { check(false, "UI ölçekle: daire yok"); return; }
    const double r0 = d->radius, cx0 = d->x, cy0 = d->y;
    s.setMode(SCALE); s.tap(70, 60); s.tap(60, 30);   // pivot: boş alan (60,30)
    check(s.u.r.isPendingScaleRequest(), "UI Ölçekle: şekil + pivot → katsayı diyaloğu");
    s.answerScale(2, false);
    check(std::fabs(d->radius - 2 * r0) < 1e-9 && std::fabs(d->y - (30 + 2 * (cy0 - 30))) < 1e-4 && std::fabs(d->x - cx0) < 1e-4,
          "UI Ölçekle: yerinde ×2 (yarıçap tam), merkez pivottan 2 kat uzakta");
    s.sceneOk("UI ölçekle");
}

static void test_ui_delete_constraint_by_icon() {
    printf("test_ui_delete_constraint_by_icon\n");
    ShapeBox box; UiSession s(box);
    Line* a = s.drawLine(-50, 30, 40, 34);
    if (!a) { check(false, "UI kısıt sil: çizgi yok"); return; }
    s.setMode(HORIZONTAL); s.tap(0, 32);
    if (countGc(box, GC_HORIZONTAL) != 1) { check(false, "UI kısıt sil: Yatay eklenemedi"); return; }
    float ix = 0, iy = 0;
    const bool anchor = ConstraintHitTester::constraintIconAnchor(box.geometricConstraints[0], 0, 1.0f, ix, iy);
    s.setMode(DELETE_CONSTRAINT); s.tap(ix, iy);
    check(anchor && countGc(box, GC_HORIZONTAL) == 0, "UI Kısıt Sil: ikona dokunuş Yatay'ı siler");
    check(s.mode == DELETE_CONSTRAINT, "UI Kısıt Sil: yapışkan");
    s.sceneOk("UI kısıt sil");
}

// Kısıtlama Sil ölçünün SAYISINA dokununca da siler (2026-12-22, alıştırmada görüldü: sayı çapadan 8 px'ten uzaktaydı).
static void test_ui_delete_constraint_by_dimension_number() {
    printf("test_ui_delete_constraint_by_dimension_number\n");
    ShapeBox box; UiSession s(box);
    if (!s.drawLine(-80, 25, 40, 25)) { check(false, "UI ölçü sil: çizgi yok"); return; }
    s.setMode(LENGTH); s.tap(-20, 25); s.answer(120);
    if (countGc(box, GC_LENGTH) != 1) { check(false, "UI ölçü sil: ölçü eklenemedi"); return; }
    DimensionLabelLayout::Box lb;
    const bool has = DimensionLabelLayout::labelBox(&box, box.geometricConstraints.back(), 1.0f, lb);
    const float lx = (lb.minX + lb.maxX) / 2, ly = (lb.minY + lb.maxY) / 2;
    s.setMode(DELETE_CONSTRAINT); s.tap(lx, ly + 40);
    check(has && countGc(box, GC_LENGTH) == 1, "UI ölçü sil: uzağa dokunuş silmez");
    s.setMode(DELETE_CONSTRAINT); s.tap(lx, ly);
    check(countGc(box, GC_LENGTH) == 0 && box.shapes.size() == 1, "UI ölçü sil: sayıya dokunuş ölçüyü siler, çizgi kalır");
    s.sceneOk("UI ölçü sil");
}

static void test_ui_dimension_label_edit_and_drag() {
    printf("test_ui_dimension_label_edit_and_drag\n");
    ShapeBox box; UiSession s(box);
    Line* a = s.drawLine(-40, 20, 40, 20);
    if (!a) { check(false, "UI etiket: çizgi yok"); return; }
    s.setMode(LENGTH); s.tap(0, 20); s.answer(60);
    int gi = -1;
    for (int i = 0; i < (int)box.geometricConstraints.size(); ++i) if (box.geometricConstraints[i].type == GC_LENGTH) gi = i;
    float lx = 0, ly = 0;
    const bool hasLabel = gi >= 0 && ConstraintHitTester::dimensionLabelAnchor(box.geometricConstraints[gi], 1.0f, lx, ly);
    const int hit = s.u.r.hitTestDimensionAt(UiRig::sx(lx), UiRig::sy(ly));
    check(hasLabel && hit == gi, "UI etiket: etiketin üstüne dokunuş o ölçüyü bulur (" + std::to_string(hit) + ")");
    if (hit != gi) return;
    // Kısa dokunuş → düzenleme diyaloğu
    s.u.r.beginDimensionEdit(hit); s.frame();
    check(s.dialogOpen() && approx(s.dialogDefault(), 60, 1e-9), "UI etiket: düzenleme diyaloğu mevcut değerle (60)");
    s.answer(72.5);
    check(std::fabs(lineLen(a) - 72.5) < 1e-9 && countGc(box, GC_LENGTH) == 1, "UI etiket: değer düzenlendi, ölçü çoğalmadı");
    // Uzun basma → sürükle: etiket kayar, geometri kıpırdamaz
    const std::string geomBefore = std::to_string(a->x1) + std::to_string(a->y1) + std::to_string(a->x2) + std::to_string(a->y2);
    ConstraintHitTester::dimensionLabelAnchor(box.geometricConstraints[gi], 1.0f, lx, ly);
    s.u.r.beginDimensionDrag(gi); s.frame();
    for (int k = 1; k <= 8; ++k) { s.u.r.updateDimensionDrag(UiRig::sx(lx), UiRig::sy(ly + 2.0 * k)); s.frame(); }
    s.u.r.endDimensionDrag(); s.frame();
    float lx2 = 0, ly2 = 0;
    ConstraintHitTester::dimensionLabelAnchor(box.geometricConstraints[gi], 1.0f, lx2, ly2);
    const std::string geomAfter = std::to_string(a->x1) + std::to_string(a->y1) + std::to_string(a->x2) + std::to_string(a->y2);
    check(std::hypot(lx2 - lx, ly2 - ly) > 5 && geomBefore == geomAfter, "UI etiket: sürükleme etiketi taşır, çizgiye dokunmaz");
    s.sceneOk("UI ölçü etiketi");
}

// Az önce çizilen şeklin ölçü şeridi (Kotlin DrawnSizeBar).
static void test_ui_drawn_size_bar() {
    printf("test_ui_drawn_size_bar\n");
    ShapeBox box; UiSession s(box);
    double v[5];
    const auto sizes = [&] { s.u.r.getDrawnSizes(v); return (int)v[0]; };
    const auto pick = [&](int part) { s.u.r.beginSizeOf(s.u.r.drawnShapeIndex(part)); };
    check(sizes() == 0, "UI şerit: boş çizimde yok");
    Line* a = s.drawLine(-60, 50, -20, 50);
    check(a && sizes() == 1 && approx(v[1], 40, 1e-4) && v[2] == 0.0, "UI şerit: çizgi boyu");
    check(countGc(box, GC_LENGTH) == 0, "UI şerit: dokunulmazsa ölçü eklenmez");
    pick(1); s.frame();
    check(!s.dialogOpen(), "UI şerit: çizgide ikinci ölçü yok");
    pick(0); s.frame();
    check(s.dialogOpen() && approx(s.dialogDefault(), 40, 1e-4), "UI şerit: diyalog çizilen boyla açılır");
    s.answer(50);
    check(a && std::fabs(lineLen(a) - 50) < 1e-9 && countGc(box, GC_LENGTH) == 1, "UI şerit: çizgi 50 olur");
    check(s.mode == DRAW && sizes() == 1 && approx(v[1], 50, 1e-9) && v[2] == 1.0, "UI şerit: araç açık kalır, ölçü verilmiş görünür");
    pick(0); s.frame(); s.answer(55);
    check(a && std::fabs(lineLen(a) - 55) < 1e-9 && countGc(box, GC_LENGTH) == 1, "UI şerit: ikinci kez düzenler, çoğaltmaz");
    pick(0); s.frame(); s.cancelDialog();
    check(sizes() == 1 && approx(v[1], 55, 1e-9), "UI şerit: İptal bir şey değiştirmez");

    s.drawRect(-40, -10, 30, -50);
    check(sizes() == 3 && approx(v[1], 70, 1e-4) && approx(v[3], 40, 1e-4), "UI şerit: dikdörtgen en ve boy");
    pick(0); s.frame(); s.answer(80);
    pick(1); s.frame(); s.answer(30);
    check(sizes() == 3 && approx(v[1], 80, 1e-9) && approx(v[3], 30, 1e-9) && v[2] == 1.0 && v[4] == 1.0, "UI şerit: 80 x 30");
    Ring* c = s.drawCircle(50, 50, 12);
    check(c && sizes() == 2 && approx(v[1], 12, 1e-4), "UI şerit: daire yarıçapı");
    pick(0); s.frame(); s.answer(15);
    check(c && std::fabs(c->radius - 15) < 1e-9 && countGc(box, GC_RADIUS) == 1, "UI şerit: daire 15 olur");

    s.pickShape(SHAPE_LINE);
    check(sizes() == 0, "UI şerit: araç değişince kaybolur");
    s.aimPlace(-60, 70); s.aimPlace(-30, 70);
    check(sizes() == 1 && approx(v[1], 30, 1e-4), "UI şerit: parmak modunda çizgi boyu");
    s.setMode(SELECT);
    check(sizes() == 0, "UI şerit: araç bırakılınca kaybolur");
    s.drawLine(-60, -70, -20, -70);
    box.undo(); s.u.r.onSceneReplaced(); s.frame();
    check(sizes() == 0, "UI şerit: geri alınan şekil şeritte kalmaz");
    s.sceneOk("UI ölçü şeridi");
}

// Yarım şeklin ilk noktası (şeritte X / Y): yazılan koordinat, şekil bitince Sabit Nokta olur.
static void test_ui_first_point_coordinates() {
    printf("test_ui_first_point_coordinates\n");
    ShapeBox box; UiSession s(box);
    double v[5];
    const auto kind = [&] { s.u.r.getDrawnSizes(v); return (int)v[0]; };
    const auto type = [&](double x, double y) { s.u.r.beginFirstPoint(); s.frame(); const bool open = s.answerFixed(x, y); s.frame(); return open; };
    const auto pick = [&](int part) { s.u.r.beginSizeOf(s.u.r.drawnShapeIndex(part)); s.frame(); };

    // Dokunulmazsa kısıt yok; araya diyalog girmez.
    s.pickShape(SHAPE_LINE);
    s.aimPlace(5.4, -11.2);
    check(kind() == 4 && approx(v[1], 5.4, 1e-4) && approx(v[3], -11.2, 1e-4) && v[2] == 0.0, "UI ilk nokta: X / Y görünür");
    s.aimPlace(45, -11);
    check(kind() == 1 && box.shapes.size() == 1 && countGc(box, GC_FIXED_POINT) == 0, "UI ilk nokta: dokunulmazsa kısıt yok");

    // 0, 0 yazılır, çizime devam edilir.
    s.aimPlace(5.4, 20);
    s.u.r.beginFirstPoint(); s.frame();
    check(s.fixedOpen() && approx(s.u.r.getPendingFixedPointDefaultY(), 20, 1e-4), "UI ilk nokta: diyalog konan yerle açılır");
    s.u.r.cancelFixedPointRequest(); s.frame();
    check(kind() == 4 && v[2] == 0.0 && approx(v[3], 20, 1e-4), "UI ilk nokta: İptal bir şey değiştirmez");
    check(type(0, 0) && kind() == 4 && v[1] == 0.0 && v[3] == 0.0 && v[2] == 1.0, "UI ilk nokta: 0, 0 oldu");
    check(box.shapes.size() == 1 && countGc(box, GC_FIXED_POINT) == 0, "UI ilk nokta: şekil bitmeden kısıt yok");
    s.aimPlace(30, 40);
    Line* a = dynamic_cast<Line*>(s.lastShape());
    check(box.shapes.size() == 2 && a && a->x1 == 0.0 && a->y1 == 0.0 && approx(a->x2, 30, 1e-4), "UI ilk nokta: çizgi 0, 0'dan başlar");
    check(countGc(box, GC_FIXED_POINT) == 1, "UI ilk nokta: Sabit Nokta eklendi");
    pick(0); s.answer(60);
    check(a && std::fabs(lineLen(a) - 60) < 1e-9 && std::hypot(a->x1, a->y1) < 1e-9, "UI ilk nokta: uzunluk verilince baş kıpırdamaz");
    box.undo(); s.u.r.onSceneReplaced(); s.frame(); box.undo(); s.u.r.onSceneReplaced(); s.frame();
    check(box.shapes.size() == 1 && countGc(box, GC_FIXED_POINT) == 0, "UI ilk nokta: çizgi ve sabitleme tek geri alma adımı");

    // Yarıda bırakılan şekil ve sıradaki şekil iz taşımaz.
    s.aimPlace(-50, 50); type(-40, 40);
    s.setMode(SELECT); s.pickShape(SHAPE_LINE);
    check(kind() == 0 && box.shapes.size() == 1, "UI ilk nokta: yarım şekil iz bırakmaz");
    s.aimPlace(-60, 60); check(kind() == 4 && v[2] == 0.0, "UI ilk nokta: sonraki nokta serbest");
    s.aimPlace(-20, 60);
    check(countGc(box, GC_FIXED_POINT) == 0, "UI ilk nokta: eski koordinat sonraki şekle geçmez");

    // Daire: merkez + yarıçap; dikdörtgen: köşe + en + boy → tam kısıtlı.
    s.pickShape(SHAPE_RING); s.aimPlace(40, 40); type(-7.125, 33.5); s.aimPlace(10, 40);
    Ring* c = dynamic_cast<Ring*>(s.lastShape());
    pick(0); s.answer(12.5);
    check(c && std::hypot(c->x + 7.125, c->y - 33.5) < 1e-9 && std::fabs(c->radius - 12.5) < 1e-9 && c->isFullyConstrained, "UI ilk nokta: daire tam kısıtlı");
    for (const auto& to : {glm::dvec2(50, -10), glm::dvec2(-50, -10), glm::dvec2(50, -70), glm::dvec2(-50, -70)}) {
        s.pickShape(SHAPE_RECT); s.aimPlace(3, -42); type(2, -40);
        const size_t n = box.shapes.size();
        s.aimPlace(to.x, to.y);
        if (box.shapes.size() != n + 4) { check(false, "UI ilk nokta: dikdörtgen yok"); continue; }
        pick(0); s.answer(37.25); pick(1); s.answer(21.75);
        double x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9; bool green = true;
        for (size_t i = n; i < n + 4; ++i) {
            auto* l = static_cast<Line*>(box.shapes[i]);
            x0 = std::min({x0, l->x1, l->x2}); x1 = std::max({x1, l->x1, l->x2}); y0 = std::min({y0, l->y1, l->y2}); y1 = std::max({y1, l->y1, l->y2});
            green = green && l->isFullyConstrained;
        }
        const double cx = to.x > 0 ? x0 : x1, cy = to.y > -40 ? y0 : y1;
        check(std::hypot(cx - 2, cy + 40) < 1e-8 && std::fabs(x1 - x0 - 37.25) < 1e-8 && std::fabs(y1 - y0 - 21.75) < 1e-8 && green,
              "UI ilk nokta: dikdörtgen köşesi sabit, tam kısıtlı (" + std::to_string((int)to.x) + ", " + std::to_string((int)to.y) + ")");
        kind(); check(v[0] == 3.0 && v[2] == 1.0 && v[4] == 1.0, "UI ilk nokta: en ve boy verildi");
    }

    // Snap ile bir uca / orijine yapışan nokta: yeri zaten bağlı, X / Y çıkmaz.
    ShapeBox box2; UiSession t(box2, true);
    t.drawLine(-60, 33, -20, 47);
    t.pickShape(SHAPE_LINE); t.aimPlace(-20.3, 47.2);
    t.u.r.getDrawnSizes(v); check(v[0] == 0.0, "UI ilk nokta: uca yapışınca X / Y yok");
    t.u.r.beginFirstPoint(); t.frame(); check(!t.fixedOpen(), "UI ilk nokta: uca yapışınca diyalog yok");
    t.aimPlace(20, 71);
    t.aimPlace(0.3, -0.2);
    t.u.r.getDrawnSizes(v); check(v[0] == 0.0, "UI ilk nokta: orijine yapışınca X / Y yok");
    t.aimAbort(); t.setMode(SELECT);
    // Serbest ilk nokta sabitlenir, ikinci uç var olan uca yapışır: ikisi birden durur.
    t.pickShape(SHAPE_LINE); t.aimPlace(-47, -55); t.u.r.beginFirstPoint(); t.frame(); t.answerFixed(-50, -50);
    t.aimPlace(-60.2, 33.1);
    check(countGc(box2, GC_FIXED_POINT) == 1 && box2.coincidentGroups.size() >= 2, "UI ilk nokta: baş sabit, uç yapışık");
    s.sceneOk("UI ilk nokta"); t.sceneOk("UI ilk nokta snap");
}

// Nokta aracı: konan noktanın X / Y'si şeritte durur, yazılan değer Sabit Nokta olur (kullanıcı isteği 2026-12-26).
static void test_ui_drawn_point_coordinates() {
    printf("test_ui_drawn_point_coordinates\n");
    ShapeBox box; UiSession s(box);
    double v[5];
    const auto kind = [&] { s.u.r.getDrawnSizes(v); return (int)v[0]; };
    const auto open = [&] { s.u.r.beginSizeOf(s.u.r.drawnShapeIndex(0)); return s.fixedOpen(); };
    s.pickShape(SHAPE_POINT);
    check(kind() == 0 && s.u.r.drawnShapeIndex(0) == -1, "UI nokta: çizmeden şerit yok");
    s.aimPlace(20, 30); s.frame();
    check(box.shapes.size() == 1 && kind() == 4 && approx(v[1], 20, 1e-4) && approx(v[3], 30, 1e-4) && v[2] == 0.0, "UI nokta: X / Y görünür");
    check(open(), "UI nokta: değer penceresi açılır");
    s.u.r.cancelFixedPointRequest(); s.frame();
    check(kind() == 4 && v[2] == 0.0 && countGc(box, GC_FIXED_POINT) == 0, "UI nokta: İptal bir şey değiştirmez");
    open(); s.answerFixed(-12.125, 7.5); s.frame();
    auto* p = dynamic_cast<Point*>(box.shapes[0]);
    check(p && std::hypot(p->x + 12.125, p->y - 7.5) < 1e-9 && countGc(box, GC_FIXED_POINT) == 1 && p->isFullyConstrained, "UI nokta: yazılan yere sabitlendi, yeşil");
    check(kind() == 4 && v[2] == 1.0 && v[4] == 1.0 && approx(v[1], -12.125, 1e-9), "UI nokta: şerit verilmiş gösterir");
    open(); s.answerFixed(0, 0); s.frame();
    check(p && std::hypot(p->x, p->y) < 1e-9 && countGc(box, GC_FIXED_POINT) == 1, "UI nokta: yeniden yazınca eski yer kalkar");
    s.aimPlace(60, -40); s.frame();
    check(box.shapes.size() == 2 && kind() == 4 && v[2] == 0.0 && approx(v[1], 60, 1e-4) && countGc(box, GC_FIXED_POINT) == 1, "UI nokta: sonraki nokta serbest başlar");
    s.tap(-60, 50); s.frame();
    check(box.shapes.size() == 3 && kind() == 4 && approx(v[1], -60, 1e-4), "UI nokta: kalemle konunca da görünür");
    s.pickShape(SHAPE_LINE);
    check(kind() == 0, "UI nokta: araç değişince kaybolur");
    s.aimPlace(-80, -60); s.aimPlace(-30, -70); s.frame();
    s.u.r.setSnapEnabled(true);
    s.pickShape(SHAPE_POINT); s.aimPlace(-80, -60); s.frame();
    check(box.shapes.size() == 5 && kind() == 0 && s.u.r.drawnShapeIndex(0) == -1, "UI nokta: bir uca yapışan noktada şerit yok");
    box.undo(); s.u.r.onSceneReplaced(); s.frame();
    check(kind() == 0, "UI nokta: geri alınca iz kalmaz");
}

// Dikdörtgene yalnız En verilince ölçüsüz Boy (ve üst kenarın yeri) kaymaz, tekrarlanan düzenlemede de birikmez (2026-12-26).
static void test_ui_width_keeps_undimensioned_height() {
    printf("test_ui_width_keeps_undimensioned_height\n");
    for (int edge : {2, 3}) {             // 2: En (alt kenar), 3: Boy (sol kenar)
        ShapeBox box; UiSession s(box);
        s.drawRect(-45, 60, 56.852, 60 - 83.333);
        auto L = [&](int i) { return static_cast<Line*>(box.shapes[i]); };
        Line* sized = L(edge); Line* other = L(5 - edge);
        const double keep = lineLen(other);
        double worst = 0, miss = 0; bool ok = true;
        for (int k = 0; k < 40; ++k) {
            const double v = k % 2 ? 100.0 : 50.0;
            ok = ok && box.addLength(sized, v);
            worst = std::max(worst, std::fabs(lineLen(other) - keep));
            miss = std::max(miss, std::fabs(lineLen(sized) - v));
        }
        printf("  %s 50 <-> 100, 40 kez: ölçüsüz kenar en çok %.1e kaydı, ölçü hatası %.1e\n", edge == 2 ? "En" : "Boy", worst, miss);
        check(ok && miss < 1e-9, "Ölçü her seferinde tam uygulanır");
        check(worst < 1e-9, "Ölçüsüz kenarın boyu değişmez");
        check(hardResidualMax(box, sized) < 1e-9 && box.consumeConstraintWarning().empty(), "Kısıtlar tam, uyarı yok");
    }
}

static void test_ui_box_select_and_delete() {
    printf("test_ui_box_select_and_delete\n");
    ShapeBox box; UiSession s(box);
    s.drawLine(-60, 40, -30, 60);
    s.drawLine(-50, 10, -20, 20);
    Line* far = s.drawLine(40, -40, 70, -60);
    s.setMode(BOX_SELECT); s.drag(-80, 80, -10, 0);
    int sel = 0; for (Shape* sh : box.shapes) if (sh->isSelected()) ++sel;
    check(sel == 2 && !(far && far->isSelected()), "UI Kutu seçimi: kutu içindeki 2 çizgi seçili, dışarıdaki değil (" + std::to_string(sel) + ")");
    box.deleteSelected(); s.u.r.onSceneReplaced(); s.frame();
    check(countLines(box) == 1, "UI Kutu seçimi + Sil: 1 çizgi kalır");
    s.sceneOk("UI kutu seçimi");
}

// BULGU 1 (2026-11-25): Döndür/Ölçekle'de pivot için şeklin KENDİ grip'ine dokunmak seçimi iptal ediyordu.
// Artık yalnız GÖVDEYE dokunuş iptal eder; merkez/uç pivot olur.
static void test_ui_rotate_scale_pivot_on_own_grip() {
    printf("test_ui_rotate_scale_pivot_on_own_grip\n");
    ShapeBox box; UiSession s(box);
    Ring* d = s.drawCircle(40, 50, 10);
    if (!d) { check(false, "UI kendi merkezi: daire yok"); return; }
    const double cx = d->x, cy = d->y, r0 = d->radius;
    s.setMode(SCALE); s.tap(cx + r0, cy); s.tap(cx, cy);   // gövde, sonra KENDİ merkezi
    check(s.u.r.isPendingScaleRequest(), "UI Ölçekle: daire + kendi merkezi → katsayı diyaloğu (eskiden iptal)");
    s.answerScale(2, false);
    check(d->x == cx && d->y == cy && std::fabs(d->radius - 2 * r0) < 1e-12, "UI Ölçekle: kendi merkezi etrafında ×2, merkez bit bit sabit");
    s.sceneOk("UI ölçekle kendi merkezi");
    d = lastRingOf(box);   // sceneOk'taki geri al/yinele sahneyi yeniden yükler → eski işaretçi bayat
    if (!d) { check(false, "UI kendi merkezi: geri al/yinele sonrası daire yok"); return; }
    // Gövdeye ikinci dokunuş hâlâ iptal
    s.setMode(SCALE); s.tap(d->x + d->radius, d->y); s.tap(d->x - d->radius, d->y);
    check(!s.dialogOpen(), "UI Ölçekle: aynı dairenin GÖVDESİNE ikinci dokunuş iptal eder");
    // Çizgi kendi ucu etrafında 90°
    Line* a = s.drawLine(-60, -20, -20, -20);
    if (!a) { check(false, "UI kendi ucu: çizgi yok"); return; }
    const int lines0 = countLines(box);
    s.setMode(ROTATE); s.tap(-40, -20); s.tap(a->x1, a->y1);
    check(s.u.r.isPendingRotateRequest(), "UI Döndür: çizgi + kendi ucu → açı diyaloğu (eskiden iptal)");
    s.answerRotate(90, 2, false);
    bool ok = false;
    for (Shape* sh : box.shapes) if (auto* l = dynamic_cast<Line*>(sh)) if (l != a && !l->isConstruction &&
        l->x1 == a->x1 && l->y1 == a->y1 && std::fabs(l->x2 - a->x1) < 1e-9 && std::fabs(l->y2 - (a->y1 + (a->x2 - a->x1))) < 1e-9) ok = true;
    check(ok && countLines(box) > lines0, "UI Döndür: kopya kendi ucu etrafında tam 90° (1e-9)");
    s.sceneOk("UI döndür kendi ucu");
    // Yay kendi merkezi etrafında tam tur 3 örnek
    s.setMode(DRAW); s.u.r.setDrawShape(SHAPE_ARC); s.frame();
    // (Yay aracı: merkez dokunuşu + uçtan uca sürükleme — test_constraints'teki tarifle aynı)
    s.tap(-50, 60); s.u.ev(ACTION_DOWN, -30, 60); s.frame(); s.u.ev(ACTION_MOVE, -40, 77); s.frame(); s.u.ev(ACTION_UP, -50, 80); s.frame();
    Arc* arc = lastArcOf(box);
    if (!arc) { check(false, "UI kendi merkezi: yay çizilemedi"); return; }
    const int arcs0 = countArcs(box);
    s.setMode(ROTATE); s.tap(arc->getCenterX() + arc->getRadius() * std::cos(M_PI / 4), arc->getCenterY() + arc->getRadius() * std::sin(M_PI / 4));
    s.tap(arc->getCenterX(), arc->getCenterY());
    check(s.u.r.isPendingRotateRequest(), "UI Döndür: yay + kendi merkezi → diyalog");
    s.answerRotate(0, 3, true);
    check(countArcs(box) == arcs0 + 2, "UI Döndür: yay kendi merkezi etrafında 3'lü tam tur (" + std::to_string(countArcs(box) - arcs0) + " kopya)");
    s.sceneOk("UI döndür yay kendi merkezi");
    // Halka kendi merkezi etrafında döndürülürse kopyalar ÜST ÜSTE biner: ne oluyor? (ölçüm)
    Ring* c = s.drawCircle(-60, -70, 8);
    if (!c) return;
    const int rings0 = countRings(box);
    s.setMode(ROTATE); s.tap(c->x + c->radius, c->y); s.tap(c->x, c->y);
    s.answerRotate(90, 2, false);
    const std::string w = s.warning();
    check(countRings(box) == rings0 && !w.empty(), "UI Döndür: halka kendi merkezi etrafında → üst üste kopya YOK, uyarı var (" + w + ")");
    s.sceneOk("UI döndür halka kendi merkezi");
}

// ── RASTGELE SENARYO ÜRETECİNİN BULDUĞU HATALAR (2026-11-25/26; docs/history/h6). Diziler üretecin küçülttüğü
// en kısa tekrarlar (ekran koordinatları üretecin bastığı gibi). ──

// A: dikdörtgenin yatay kenarına Dikey → eskiden Yatay silinip köşeler kopuyordu (artık 0.6, uyarısız).
static void test_fuzz_found_vertical_on_rect_edge_is_rejected() {
    printf("test_fuzz_found_vertical_on_rect_edge_is_rejected\n");
    ShapeBox box; UiSession s(box, /*snap=*/false);
    s.drawRect(8.2290054933047543, 38.118375655024607, -38.430979567160165, 20.366948594260425);
    const std::string before = box.save();
    s.setMode(8); s.tap(-10.270533779922719, 38.118373870849609);
    const std::string w = s.warning();
    check(!w.empty() && box.save() == before, "Dikdörtgen kenarına Dikey: reddedilir, uyarı verilir, sahne + kısıtlar bire bir aynı");
    s.sceneOk("Dikdörtgen kenarına Dikey");
}

// A2: fırlayan çözüm kendi tutarlılık sınırını gevşetiyordu (çizgi y = −64 933, artık 11, uyarısız).
static void test_fuzz_found_runaway_coincident_is_rejected() {
    printf("test_fuzz_found_runaway_coincident_is_rejected\n");
    // Sahne: özgün dizinin (çizgi, çizgi, Yatay Mesafe, Dikey, Öteleme) Çakışık'tan önceki hâli — dosyadan (2026-11-29: Yatay/
    // Dikey'in bağlı çizgide adımlı yaklaşması Dikey adımının sonucunu değiştirdi, dokunuşlar artık o noktalara düşmüyordu).
    std::ifstream in("data/fuzz_runaway_coincident.json");
    if (!in) { check(false, "Kaçak Çakışık: data/fuzz_runaway_coincident.json okunamadı (test dizininden koşun)"); return; }
    std::stringstream buf; buf << in.rdbuf();
    ShapeBox box; box.load(buf.str(), false);
    UiSession s(box, /*snap=*/true);
    s.u.r.onSceneReplaced(); s.frame();
    const std::string before = box.save();
    s.setMode(20); s.tap(51.221336746607264, 50.731029848822097); s.tap(-3.1923471878483309e-12, -91.902123193102682);
    const std::string w = s.warning();
    check(!w.empty() && box.save() == before, "Mesafeyle çelişen Çakışık: reddedilir, sahne bire bir aynı (fırlama yok)");
    s.sceneOk("Fırlayan çakışık");
}

// B: yay ucu dosyaya ham Snap noktası olarak yazılıyordu (gerçek uçtan 1.15 birim).
static void test_fuzz_found_arc_end_saved_on_circle() {
    printf("test_fuzz_found_arc_end_saved_on_circle\n");
    ShapeBox box; UiSession s(box, /*snap=*/true);
    s.drawRect(8.1472000820262167, -11.526630116403027, -12.073051918325739, 42.478157230973693);
    fuzzArc(s, 10.619256555120629, -92.796982757685981, 15.585759665628395, 86.985642448438114, -204.03851951491274);
    Arc* a = lastArcOf(box);
    double worst = a ? 0 : 1e9;
    if (a) for (ShapeType g : {START_POINT, END_POINT}) {
        double x, y; box.getGripPosition(a, g, x, y);
        worst = std::max(worst, std::fabs(std::hypot(x - a->getCenterX(), y - a->getCenterY()) - a->getRadius()));
    }
    const json j = json::parse(box.save());
    double fileWorst = 0;
    for (const auto& sh : j["shapes"]) if (sh["type"] == "Arc") for (const char* k : {"s", "e"}) {
        const double x = sh[std::string(k) + "x"].get<double>(), y = sh[std::string(k) + "y"].get<double>();
        fileWorst = std::max(fileWorst, std::fabs(std::hypot(x - sh["cx"].get<double>(), y - sh["cy"].get<double>()) - std::hypot(sh["sx"].get<double>() - sh["cx"].get<double>(), sh["sy"].get<double>() - sh["cy"].get<double>())));
    }
    check(a && worst < 1e-9 && fileWorst < 1e-9, "Yay uçları çemberin üzerinde — bellekte ve DOSYADA (1e-9)");
    s.sceneOk("Snap'li yay ucu");
}

// C: köşeyi kendi kenarına "Nokta Şekil Üzerinde" → fazlalık oturumda kalıyor, yüklemede siliniyordu.
static void test_fuzz_found_redundant_point_on_shape_dropped_live() {
    printf("test_fuzz_found_redundant_point_on_shape_dropped_live\n");
    ShapeBox box; UiSession s(box, /*snap=*/false);
    s.drawRect(-46.727230087644344, -85.071817583965355, 11.571455479846996, -53.304663531730881);
    s.setMode(20); s.tap(-46.72723388671875, -85.07180785809976); s.tap(-27.793357497466552, -85.071807858096307);
    check(countGc(box, GC_POINT_ON_SHAPE) == 0, "Köşe kendi kenarına: fazlalık Nokta Şekil Üzerinde oturumda da tutulmaz");
    s.sceneOk("Fazlalık Nokta Şekil Üzerinde");
}

// Pair: Döndür kopyaları + Paralel → donmasız son deneme tutarsız sonucu kabul ediyordu (artık 0.24).
static void test_fuzz_found_parallel_free_attempt_must_satisfy() {
    printf("test_fuzz_found_parallel_free_attempt_must_satisfy\n");
    ShapeBox box; UiSession s(box, /*snap=*/false);
    s.drawRect(-68.01043734210063, -68.013846360113462, -36.857271771992714, -15.692376167332306);
    s.setMode(26); s.tap(-50.376305413568474, -15.692378997802734); s.tap(-36.857269287109375, -15.692378997802734); s.answerRotate(15.786211066336975, 3, false);
    s.setMode(9); s.tap(-39.564675027539081, -70.829983690812483); s.tap(-45.166798495449733, -61.67162198337045);
    s.sceneOk("Döndür + Paralel");
}

// Uzat: taşınan uca bağlı Simetri bırakılmıyordu (artık 78, uyarısız).
static void test_fuzz_found_extend_releases_symmetric() {
    printf("test_fuzz_found_extend_releases_symmetric\n");
    ShapeBox box; UiSession s(box, /*snap=*/false);
    fuzzArc(s, 62.593189655431189, -108.39508463366191, 9.2685279576680468, 58.888741106832917, -52.75309883611186);
    fuzzArc(s, 57.155123634301901, -39.756720078592878, 26.596032502911111, 120.94287005248856, 69.07195433876592);
    s.drawLine(67.839669297225385, 1.6457164359175351, -54.357945867347524, -18.352153286593904);
    s.setMode(20); s.tap(62.593185424804688, -108.39508056640625); s.tap(-54.357944488525391, -18.35215950012207);
    s.drawLine(2.9589019385610698, 15.026824659303315, -53.768508408243306, 29.462709870041635);
    s.setMode(27); s.tap(64.493592009469253, -68.535570500335709); s.tap(19.508422615578951, 98.504742674263497); s.answerScale(1.321053678098123, false);
    s.setMode(SELECT); s.drag(80.534522892370731, -88.641905747357839, 79.590909663232821, -107.01640220586783);
    s.setMode(32); s.tap(82.412981851180348, -47.82573605327854); s.tap(43.479896545410156, -16.945821762084961); s.tap(-25.517381090209113, 22.273410969597993);
    s.drawRect(-24.968359222450204, -39.507110685328385, -0.27665104618485259, -85.592395872763802);
    s.setMode(12); s.tap(-24.968355178833008, -39.507106781005859); s.tap(69.670761630282612, -23.628907113188209); if (s.dialogOpen()) s.answer(s.dialogDefault() * 1.3028988083912396);
    s.setMode(19); s.tap(75.364018274924348, 8.202947510423467);
    s.sceneOk("Uzat + Simetri");
}

// Tohum 11 (2026-11-26, F → G): dikey çizgi + yay köşesine Yuvarlat R 6.04 → yan zincirdeki 7 birimlik çizgi 755'e
// fırlıyor, Paralel 2.6e-3 artıkla bozuk kalıyordu, uyarı yoktu. Önce kapı eklendi (ShapeBox::runCornerToolGuarded:
// tutarsızsa REDDET + GERİ AL); KÖK sonra bulundu: kırpılan #6'nın bir önceki adımda eklenen Eşit Uzunluk'u (#6 = #8)
// bırakılmıyordu (Uzunluk bırakılıyordu). Kullanıcı kararı: Uzat/Yuvarlat/Pah Eşit Uzunluk'u da bırakır → Yuvarlat
// tutarlı olarak BAŞARIR. Kapı güvenlik ağı olarak kalır.
static void test_fuzz_found_fillet_releases_equal_length() {
    printf("test_fuzz_found_fillet_releases_equal_length\n");
    ShapeBox box; UiSession s(box, /*snap=*/true);
    s.drawRect(-8.6628224432445364, 78.182892059974364, 30.498922271281806, 37.532117560891677);
    s.setMode(27); s.tap(16.840829340531087, 37.532115936279297); s.tap(11.952412737640671, 74.719909236664307); s.answerScale(0.79838058763549247, false); fuzzCloseDialogs(s);
    s.setMode(21); s.tap(26.759585760000078, 64.692035540351725); s.tap(15.204707837321422, 77.484703108682382); s.answer(6.5937922509334719) || s.cancelDialog(); fuzzCloseDialogs(s);
    s.setMode(13); s.tap(23.358836428469736, 76.660015915148463); if (s.dialogOpen()) s.answer(s.dialogDefault() * 0.85032935492870498); fuzzCloseDialogs(s);
    s.setMode(25); s.tap(8.9858785254399596, 77.098128450655537); s.tap(-0.50414912657683786, 92.43848174656253); s.answer(3) || s.cancelDialog(); fuzzCloseDialogs(s);
    s.setMode(18); s.tap(-18.980049133300653, 107.77882303074331); fuzzCloseDialogs(s);
    s.setMode(24); s.tap(26.369844065813954, 57.726275760146557); s.tap(5.790752537418683e-15, 56.180818439251148); fuzzCloseDialogs(s);
    s.setMode(23); s.tap(-7.4036610307697757, 77.450826649462996); s.answer(10.154978271466867) || s.cancelDialog(); fuzzCloseDialogs(s);
    s.setMode(17); s.tap(6.4439581594470861, 105.28830529640696); fuzzCloseDialogs(s);
    s.setMode(12); s.tap(7.4438053208998483, 75.710577379323794); s.tap(-64.954248989383132, 0); if (s.dialogOpen()) s.answer(s.dialogDefault() * 0.77178659138927319); fuzzCloseDialogs(s);
    s.setMode(SELECT); s.drag(-13.674699756390758, 17.596735597799753, 8.8913929105055516, 9.8137717999058367);
    s.setMode(18); s.tap(-3.8720784425182808, 86.831944820960402); fuzzCloseDialogs(s);
    s.setMode(26); s.tap(-3.8720471078731569, 71.230924474968873); s.tap(62.77602125336756, -77.611380557473211); s.answerRotate(20.027283002185538, 2, false); fuzzCloseDialogs(s);
    s.setMode(8); s.tap(-8.413545790966479, 107.77882303073197); fuzzCloseDialogs(s);
    s.setMode(10); s.tap(-8.5985746561221443, 110.54063333343188); s.tap(-3.8776493821899161, 71.077798329612278); fuzzCloseDialogs(s);
    int eq0 = 0; for (auto& g : box.geometricConstraints) eq0 += g.type == GC_EQUAL_LENGTH;
    const int arcs0 = countArcs(box);
    s.setMode(21); s.tap(-8.5980008295022241, 102.66855511026412); s.tap(-11.697690022967844, 82.061746783835673);
    const bool asked = s.dialogOpen();
    s.answer(6.0401284600567093) || s.cancelDialog();
    fuzzCloseDialogs(s);
    int eq1 = 0; for (auto& g : box.geometricConstraints) eq1 += g.type == GC_EQUAL_LENGTH;
    Arc* fa = lastArcOf(box);
    bool radiusDim = false; for (auto& g : box.geometricConstraints) radiusDim = radiusDim || (g.type == GC_RADIUS && g.shape == fa);
    check(asked, "Yuvarlat tohum 11: yarıçap diyaloğu açıldı");
    check(countArcs(box) == arcs0 + 1 && fa && std::fabs(fa->getRadius() - 6.0401284600567093) < 1e-9 && radiusDim,
          "Yuvarlat tohum 11: yay eklendi, R 6.0401 ölçülü (1e-9)");
    check(eq1 == eq0 - 1, "Yuvarlat tohum 11: kırpılan çizginin Eşit Uzunluk'u bırakıldı (" + std::to_string(eq0) + " → " + std::to_string(eq1) + ")");
    s.sceneOk("Yuvarlat tohum 11");
}

// Tohum 4 (2026-11-26, G): Döndür'ün yardımcı kolu (kollar birbirine Eşit Uzunluk) daireye uzatılınca Eşit Uzunluk
// bırakılmıyordu → artık 25, uyarı yok; yeniden yüklemede daire yarıçapı 14.57 → 10.72. Uzunluk ile aynı sınıf: bırakılır.
static void test_fuzz_found_extend_releases_equal_length() {
    printf("test_fuzz_found_extend_releases_equal_length\n");
    ShapeBox box; UiSession s(box, /*snap=*/true);
    // 2026-12-02: Ölçekle pinli grubu artık GERÇEKTEN ölçekleyip ötelediği için (eskiden dikdörtgeni x'te geriyordu, metamorfik
    // tohum 66) Döndür grubu +37.061 x'e kayar; daire ve Uzat dokunuşu aynı kadar kaydırıldı (kol–daire düzeni aynı).
    Ring* c = s.drawCircle(-77.670574237413518 + 37.061, 53.110535419950821, 14.574257391038874);
    if (!c) { check(false, "Uzat + Eşit Uzunluk: daire yok"); return; }
    const double r0 = c->radius;
    s.drawLine(-78.53297787378952, -39.544592867086848, -28.12112587826352, 26.987935996073759);
    s.setMode(26); s.tap(-51.370368015980191, -3.69593887717852); s.tap(28.810430914426902, -113.1083318676352); s.answerRotate(113.70403069013885, 2, false); fuzzCloseDialogs(s);
    s.drawRect(-1.5144778084646475, 81.165758397459342, -28.131642319493114, 34.572794971177458);
    s.setMode(27); s.tap(-2.4881520145497647e-10, 25.885042183986052); s.tap(76.66187286454435, 3.5658135446906271e-12); s.answerScale(1.4834322302951128, false); fuzzCloseDialogs(s);
    int eq0 = 0; for (auto& g : box.geometricConstraints) eq0 += g.type == GC_EQUAL_LENGTH;
    s.setMode(19); s.tap(-65.776606654823013 + 37.061, 21.038776980747304); fuzzCloseDialogs(s);
    int eq1 = 0; bool onCircle = false; Shape* extended = nullptr;
    for (auto& g : box.geometricConstraints) {
        eq1 += g.type == GC_EQUAL_LENGTH;
        if (g.type == GC_POINT_ON_SHAPE && g.shapeB == c) { onCircle = true; extended = g.shape; }
    }
    // KULLANICI KARARI (2026-11-27): Uzat YARDIMCI (isConstruction) çizgiyi de hedef alabilir — bu davranış istenen.
    check(extended && extended->isConstruction, "Uzat + Eşit Uzunluk: uzatılan, Döndür'ün YARDIMCI kolu (kullanıcı kararı: izinli)");
    check(onCircle && eq1 == eq0 - 1, "Uzat + Eşit Uzunluk: kol daireye uzadı, kolun Eşit Uzunluk'u bırakıldı (" + std::to_string(eq0) + " → " + std::to_string(eq1) + ")");
    check(c->radius == r0, "Uzat + Eşit Uzunluk: daire yarıçapı bit bit aynı");
    s.sceneOk("Uzat + Eşit Uzunluk");
}

// Tohum 4 (2026-11-26, ikinci tekrar, 21 eylem): son dokunuş Dikey bir çizgiyi Yatay'a çeviriyor (90° döndürür); zincirin
// uzak ucunda (Dikey kenar) 4.2e-3 artık kalıyor, eski sınır (1e-5 × açıklık + float tabanı) bunu "tutarlı" sayıp uyarısız
// KABUL ediyordu. Kullanıcı kararı: genel sınır 1e-6 × açıklık, float tabanı yok → REDDET + GERİ AL + uyarı.
// K1 (2026-11-28): bu sahne eskiden oturumun 130 birimlik bir Çakışık sıçramasıyla (adımlı yaklaşma öncesi) oluşuyordu;
// adımlı yaklaşma o adımda başka bir sahne verdiği için son adım artık tutarlı çözülüyor. Ret kuralı, o zamanki sahneden
// (data/fuzz_seed4_horizontal_far_chain.json, son adımdan önceki hâl) sınanır.
static void test_fuzz_found_horizontal_far_chain_rejected() {
    printf("test_fuzz_found_horizontal_far_chain_rejected\n");
    std::ifstream in("data/fuzz_seed4_horizontal_far_chain.json");
    if (!in) { check(false, "Yatay uzak zincir: data/fuzz_seed4_horizontal_far_chain.json okunamadı (test dizininden koşun)"); return; }
    std::stringstream buf; buf << in.rdbuf();
    ShapeBox box; box.load(buf.str(), false);
    UiSession s(box, /*snap=*/true);
    s.u.r.onSceneReplaced();
    const std::string before = box.save();
    s.setMode(7); s.tap(-19.490819460489192, -76.122115973058783);
    const std::string w = s.warning();
    fuzzCloseDialogs(s);
    check(!w.empty(), "Yatay uzak zincir: tutarsız sonuç uyarıyla reddedildi (" + w + ")");
    // Yüklenen yayın uç koordinatı dosyadan okunur, geri yüklemede merkez/yarıçap/açıdan yeniden hesaplanır (son bit).
    std::string why;
    check(UiSession::jsonClose(json::parse(box.save()), json::parse(before), 1e-12, "$", &why), "Yatay uzak zincir: sahne işlem öncesine döndü (1e-12) " + why);
    s.sceneOk("Yatay uzak zincir reddi");
}

// Tohum 19 (2026-11-26, H): Pah'ın sanal köşe noktası #4 üzerinde ("Nokta Şekil Üzerinde"); NŞÜ aracıyla #4'ün UCUNA
// bağlanmak isteniyor, çözücü reddediyor. linkCoincident fazlalık NŞÜ'yü silmişti, ret yalnız grupları geri yüklüyordu →
// sahnede geçmişe yazılmamış değişiklik, geri al → yinele 12 ≠ 13 kısıt. Artık kısıt listesi de geri yüklenir.
static void test_fuzz_found_rejected_coincident_restores_constraints() {
    printf("test_fuzz_found_rejected_coincident_restores_constraints\n");
    ShapeBox box; UiSession s(box, /*snap=*/true);
    s.drawRect(42.504894971652774, 50.486728402624351, -3.7556781010392939, 96.871130393361213);
    s.setMode(10); s.tap(13.272674087233243, 96.871124267578125); s.tap(42.504894256591797, 73.507008709427737); fuzzCloseDialogs(s);
    s.setMode(22); s.tap(23.058457788358695, 54.366230010895698); s.tap(4.0913037204280336e-11, 75.489409294106366); s.answer(7.4406095729764417) || s.cancelDialog(); fuzzCloseDialogs(s);
    s.setMode(SELECT); s.drag(3.9624355761302676, 57.844404007788, -13.605161878033869, 50.138246334256557);
    s.setMode(21); s.tap(5.0228624241800439, 52.555992420603332); s.tap(-1.8609656192160845e-24, 81.943480635349076); s.answer(7.0338270848590376) || s.cancelDialog(); fuzzCloseDialogs(s);
    const std::string before = box.save();
    const size_t undoDepth = box.history.undoStack.size();
    s.setMode(20); s.tap(7.4406142036520047, 50.164534837409029); s.tap(0.25398626487076204, 58.645565227452643);
    const std::string w = s.warning();
    fuzzCloseDialogs(s);
    check(!w.empty(), "Reddedilen çakışıklık: uyarı var (" + w + ")");
    check(box.save() == before, "Reddedilen çakışıklık: sahne (silinen Nokta Şekil Üzerinde dahil) bire bir geri geldi");
    check(box.history.undoStack.size() == undoDepth, "Reddedilen çakışıklık: geçmişe yazılmadı");
    s.sceneOk("Reddedilen çakışıklık");
}

// Seçileni Sil: köşedeki Mesafe ölçüsü köşenin hangi kenarının ucuna bağlıysa o kenar silinince düşüyordu (2026-11-27,
// metamorfik test; Kırp'taki kuralın aynısı). Artık köşe noktası öbür kenarda yaşıyorsa ölçüyü o devralır.
static void test_delete_edge_keeps_corner_distance() {
    printf("test_delete_edge_keeps_corner_distance\n");
    for (int which = 0; which < 2; ++which) {
        ShapeBox box; UiSession s(box, false);
        s.drawRect(-20, -15, 20, 15);
        Ring* c = s.drawCircle(60, 60, 5);
        // (20, 15) köşesinin iki kenarı: sağ (dikey) ve üst (yatay)
        Line* right = nullptr; Line* top = nullptr; ShapeType gr = NONE;
        for (Shape* sh : box.shapes) if (auto* l = dynamic_cast<Line*>(sh)) {
            const bool vert = std::fabs(l->x1 - l->x2) < 1e-9, horz = std::fabs(l->y1 - l->y2) < 1e-9;
            if (vert && std::fabs(l->x1 - 20) < 1e-3) right = l;   // dokunuş float: köşe ~1e-5 içinde
            if (horz && std::fabs(l->y1 - 15) < 1e-3) top = l;
        }
        if (!right || !top || !c) { check(false, "Sil + köşe mesafesi: sahne kurulamadı"); return; }
        gr = std::fabs(right->y1 - 15) < 1e-3 ? START_POINT : END_POINT;
        double cx0, cy0, kx, ky;
        box.getGripPosition(c, CENTER_POINT_RING, cx0, cy0); box.getGripPosition(right, gr, kx, ky);
        const double d0 = std::hypot(cx0 - kx, cy0 - ky);
        check(box.addDistance(c, CENTER_POINT_RING, right, gr, GC_DISTANCE_DIRECT, d0), "Sil + köşe mesafesi: ölçü sağ kenarın ucuna kondu");
        // which 0: ölçüyü taşıyan SAĞ kenar silinir; 1: öbür (üst) kenar silinir
        s.setMode(SELECT);
        if (which == 0) s.tap(20, 0); else s.tap(0, 15);   // gövdeye dokun → yalnız o kenar seçili
        const size_t n0 = box.shapes.size();
        fuzzDeleteSelected(s);
        check(box.shapes.size() == n0 - 1, "Sil + köşe mesafesi: yalnız bir kenar silindi");
        Line* survivor = which == 0 ? top : right;
        bool found = false;
        for (auto& g : box.geometricConstraints)
            if (g.type == GC_DISTANCE_DIRECT && ((g.shape == c && g.shapeB == survivor) || (g.shapeB == c && g.shape == survivor))) found = true;
        check(found, std::string("Sil + köşe mesafesi: ") + (which == 0 ? "sağ" : "üst") + " kenar silindi, ölçü köşede (öbür kenarda) duruyor");
        s.sceneOk(std::string("Sil + köşe mesafesi ") + (which == 0 ? "sağ" : "üst"));
    }
}

// Fuzz tohum 27 (2026-11-27): Nokta Şekil Üzerinde'nin GRUP ön taşıması (metamorfik düzeltme) 42 üyeli pivot grubunu
// (Döndür kopyaları) 60 birim birlikte taşıyınca 2.4e-5 platosuna oturuyordu; yeniden yükleme 1e-3 kaydırıyordu. Artık
// plato görülünce yalnız-sahip ön taşıması da denenir, iyisi tutulur (bkz. PointOnShapeConstraint.cpp).
// K1 (2026-11-28): sahne eskiden 6. adımdaki 85 birimlik bir Çakışık sıçramasıyla oluşuyordu; adımlı yaklaşma o adımda başka
// bir sahne verdiğinden sonraki Dizi/Döndür adımları başka şekillere dokunuyor. Son adım, o zamanki sahneden sınanır
// (data/fuzz_seed27_point_on_shape_plateau.json, son adımdan önceki hâl). NOT: yaklaşma ucu önce hedefe götürdüğü için grup ön
// taşıması artık ~0 mesafe kat ediyor ve plato bu adımda hiç oluşmuyor — test SONUCU (kabul + platosuz) korur; yalnız-sahip
// yedek denemesini tek başına korumaz (yaklaşma ulaşamayınca o yol yine çalışır).
static void test_fuzz_found_point_on_shape_group_premove_plateau() {
    printf("test_fuzz_found_point_on_shape_group_premove_plateau\n");
    std::ifstream in("data/fuzz_seed27_point_on_shape_plateau.json");
    if (!in) { check(false, "Tohum 27: data/fuzz_seed27_point_on_shape_plateau.json okunamadı (test dizininden koşun)"); return; }
    std::stringstream buf; buf << in.rdbuf();
    ShapeBox box; box.load(buf.str(), false);
    UiSession s(box, /*snap=*/true);
    s.u.r.onSceneReplaced();
    const size_t gc0 = box.geometricConstraints.size();
    s.setMode(20); s.tap(-50.007446387270711, 41.935302616922513); s.tap(10.176204032593601, -18.245517352517769); fuzzCloseDialogs(s);
    check(box.geometricConstraints.size() == gc0 + 1, "Tohum 27: Nokta Şekil Üzerinde kabul edildi");
    check(s.worstResidual() < 1e-7, "Tohum 27: platoda kalmadı (artık " + std::to_string(s.worstResidual()) + ")");
    s.sceneOk("Tohum 27 Nokta Şekil Üzerinde");
}

// Fuzz tohum 11 (2026-11-29): reddedilen Mesafe Y'nin ara çözümü (settleAfterDimensionChange → recalculateAll) bir çizgi–yay
// eklemine rootSide yazıyordu; DimensionEditGuard geometriyi ve kısıtları geri yüklüyor, eklem tarafı kaydını bırakıyordu →
// geçmişe yazılmamış değişiklik, geri al → yinele "$.coincident[14]: anahtar sayısı 3 ≠ 2". Fuzz her adımdan sonra
// kaydet/yükle + geri al/yinele denetler; dizi o sırayla oynatılır (denetimsiz oynatmada hata görünmüyor).
struct FuzzBudgetPin {   // dizideki ölçü adımları adımlı yaklaşmanın süre bütçesine takılmasın (ASan + paralel yükte takılıyordu)
    int saved = DimensionalConstraints::continuationBudgetMs;
    FuzzBudgetPin() { DimensionalConstraints::continuationBudgetMs = 600000; }
    ~FuzzBudgetPin() { DimensionalConstraints::continuationBudgetMs = saved; }
};
static void seed11Step(UiSession& s) { std::string w; s.roundTrips(&w, 1e-3); s.undoRedoStable(&w); s.u.r.resetView(); }
static void test_fuzz_found_rejected_distance_restores_joint_side() {
    printf("test_fuzz_found_rejected_distance_restores_joint_side\n");
    FuzzBudgetPin pin;
    ShapeBox box; UiSession s(box, /*snap=*/true);
    s.drawRect(-8.6628224432445364, 78.182892059974364, 30.498922271281806, 37.532117560891677); seed11Step(s);
    s.setMode(27); s.tap(16.840829340531087, 37.532115936279297); s.tap(11.952412737640671, 74.719909236664307); s.answerScale(0.79838058763549247, false); fuzzCloseDialogs(s); seed11Step(s);
    s.setMode(21); s.tap(26.759585760000075, 64.692035540301134); s.tap(15.204707837321445, 77.484703108368848); s.answer(6.5937922509334719) || s.cancelDialog(); fuzzCloseDialogs(s); seed11Step(s);
    s.setMode(13); s.tap(23.35883642846953, 76.660015914835299); if (s.dialogOpen()) s.answer(s.dialogDefault() * 0.85032935492870498); fuzzCloseDialogs(s); seed11Step(s);
    s.setMode(25); s.tap(8.9858785109417525, 77.09812844593759); s.tap(-0.50414914107504494, 92.438481741844583); s.answer(3) || s.cancelDialog(); fuzzCloseDialogs(s); seed11Step(s);
    s.setMode(24); s.tap(26.369844032311189, 57.726275757920753); s.tap(8.4184400838369105e-13, 56.180818437659241); fuzzCloseDialogs(s); seed11Step(s);
    s.setMode(23); s.tap(-7.4036610205949192, 77.450826644747039); s.answer(10.154978271466867) || s.cancelDialog(); fuzzCloseDialogs(s); seed11Step(s);
    s.setMode(17); s.tap(6.4439581259521317, 105.28830529167917); fuzzCloseDialogs(s); seed11Step(s);
    s.setMode(12); s.tap(7.3897959768242103, 75.710577380413611); s.tap(-64.954248989383132, 0); if (s.dialogOpen()) s.answer(s.dialogDefault() * 0.77178659138927319); fuzzCloseDialogs(s); seed11Step(s);
    s.setMode(SELECT); s.drag(-13.654263640478327, 17.596735598371279, 8.9118290264179834, 9.8137718004773618); seed11Step(s);
    s.setMode(18); s.tap(-3.8766513878183582, 86.831913951408936); fuzzCloseDialogs(s); seed11Step(s);
    std::vector<int> sides0;
    for (const auto& g : box.coincidentGroups) sides0.push_back(g.rootSide);
    const size_t undoDepth = box.history.undoStack.size();
    s.setMode(14); s.tap(-5.6111752456251249, 27.751713868558713); s.tap(0, -58.439801532653497); if (s.dialogOpen()) s.answer(s.dialogDefault() * 0.83676370215431595);
    const std::string w = s.warning();
    fuzzCloseDialogs(s);
    check(!w.empty(), "Tohum 11: Mesafe Y reddedildi (" + w + ")");
    check(box.history.undoStack.size() == undoDepth, "Tohum 11: reddedilen ölçü geçmişe yazılmadı");
    std::vector<int> sides1;
    for (const auto& g : box.coincidentGroups) sides1.push_back(g.rootSide);
    check(sides0 == sides1, "Tohum 11: reddedilen ölçü eklem tarafı hafızasını (rootSide) değiştirmedi");
    s.sceneOk("Tohum 11 reddedilen Mesafe Y");
}

// Fuzz tohum 5 (2026-11-29): Uzat'ın yeni ucu kTrimJoinEps (0.1) içinde İKİ AYRI noktaya düşüyordu — sınır çizgisinin ucu
// (0.041) ve uzatılan çizginin az önce bırakılan eski ortağı (0.073). İkisine de çakışık bağlanıyor, çözülmüyordu: iki grup
// birleşti, artık 0.073, uyarı yok. Artık yalnız en yakın tek noktaya bağlanır (eski ortaklar aday değil), uç oraya
// oturtulur, tutarsızsa alt-graf çözülür.
static void test_fuzz_found_extend_joins_single_nearest_point() {
    printf("test_fuzz_found_extend_joins_single_nearest_point\n");
    // Sahne: özgün dizinin Uzat'tan önceki hâli (data/; 2026-11-29 üst üste nokta/gövde seçim kuralı dizinin yolunu
    // değiştirdiği için dosyadan). Uzat doğrudan asıl hedefle (47) çağrılır — test seçimi değil bağlama kuralını bekçiler.
    std::ifstream in("data/fuzz_seed5_extend_two_points.json");
    if (!in) { check(false, "Tohum 5: data/fuzz_seed5_extend_two_points.json okunamadı (test dizininden koşun)"); return; }
    std::stringstream buf; buf << in.rdbuf();
    ShapeBox box; box.load(buf.str(), false);
    UiSession s(box, /*snap=*/false);
    s.u.r.onSceneReplaced(); s.frame();
    const size_t groups0 = box.coincidentGroups.size();
    Shape* target = box.shapes.size() > 47 ? box.shapes[47] : nullptr;
    if (!target) { check(false, "Tohum 5: sahne kurulamadı"); return; }
    check(box.extendAt(target, -75.169892213690801, 22.769395316878416), "Tohum 5: Uzat uygulandı");
    s.u.r.onSceneReplaced(); s.frame();
    int memberOf = 0;
    for (const auto& g : box.coincidentGroups)
        for (const auto& m : g.members) if (m.first == target && m.second == START_POINT) ++memberOf;
    check(memberOf == 1, "Tohum 5: uzatılan uç tek bir çakışık grupta");
    // Eski davranış iki grubu (11'in ucu + 24'ün ucu) birleştiriyordu: grup sayısı bir azalıyordu.
    check(box.coincidentGroups.size() == groups0, "Tohum 5: ayrık iki nokta birleştirilmedi (grup sayısı " +
          std::to_string(box.coincidentGroups.size()) + ", önce " + std::to_string(groups0) + ")");
    s.sceneOk("Tohum 5 Uzat");
}

// Uzat'ın tutarlılık kapısı (2026-11-29): yeni uç, sabitlenmiş bir noktaya kTrimJoinEps içinde düşer ama oraya
// varamaz (uzatılan çizgi Yatay + başı sabit, ortak nokta 0.05 yukarıda sabit). Sonuç tutarsız → REDDEDİLİR, sahne ve
// geçmiş işlem öncesine döner, uyarı verilir.
static void test_extend_rejects_unreachable_join() {
    printf("test_extend_rejects_unreachable_join\n");
    ShapeBox box; UiSession s(box, /*snap=*/false);
    Line* a = s.drawLine(0, 0, 10, 0);
    Line* b = s.drawLine(20, -10, 20, 10);
    Line* c = s.drawLine(30, 0.05, 20, 0.05);
    if (!a || !b || !c) { check(false, "Uzat kapısı: sahne kurulamadı"); return; }
    check(box.addHorizontal(a) && box.addFixedPoint(a, START_POINT, 0, 0), "Uzat kapısı: A yatay, başı sabit");
    check(box.addHorizontal(c) && box.addFixedPoint(c, END_POINT, 20, 0.05) && box.addFixedPoint(c, START_POINT, 30, 0.05),
          "Uzat kapısı: C sabit");
    box.pushState();
    const std::string before = box.save();
    const size_t undoDepth = box.history.undoStack.size();
    s.setMode(EXTEND); s.tap(9, 0);
    const std::string w = s.warning();
    fuzzCloseDialogs(s);
    check(w.find("Uzatma uygulanamadı") != std::string::npos, "Uzat kapısı: kapı uyarısı (" + w + ")");
    check(box.save() == before, "Uzat kapısı: sahne bire bir işlem öncesinde");
    check(box.history.undoStack.size() == undoDepth, "Uzat kapısı: geçmişe yazılmadı");
    s.sceneOk("Uzat kapısı");
}

// Fuzz tohum 31 adım 34 (2026-11-29): Kırp'ın kesim ucu, kesenin ucundan 0.0525 uzakta (kTrimJoinEps 0.1 içinde) — o uca
// (4 üyeli grup) çakışık bağlanıyor, çözülmüyordu: artık 0.052, uyarı yok. Artık uç ortağın tam konumuna oturtulur, sahne
// tutarsızsa parçanın alt-grafı çözülür. Sahne: özgün 34 adımlık dizinin son adımdan önceki hâli (basılan küçültülmüş dizi
// testte tek başına oynatılınca hatayı vermiyor; nedeni bulunmadı). Ölçüldü: kırpılan hedef dışındaki 135 şekil bire bir yerinde kalıyor.
static void test_fuzz_found_trim_near_join_is_solved() {
    printf("test_fuzz_found_trim_near_join_is_solved\n");
    std::ifstream in("data/fuzz_seed31_trim_near_join.json");
    if (!in) { check(false, "Tohum 31: data/fuzz_seed31_trim_near_join.json okunamadı (test dizininden koşun)"); return; }
    std::stringstream buf; buf << in.rdbuf();
    ShapeBox box; box.load(buf.str(), false);
    UiSession s(box, /*snap=*/true);
    s.u.r.onSceneReplaced(); s.frame();
    const size_t n0 = box.shapes.size();
    s.setMode(17); s.tap(11.171303527257997, 0.59757551932152442); fuzzCloseDialogs(s);
    check(box.shapes.size() == n0 + 1, "Tohum 31: Kırp uygulandı (hedef iki parçaya ayrıldı)");
    check(s.worstResidual() < 1e-7, "Tohum 31: Kırp sonrası sert kısıtlar sağlanıyor (artık " + std::to_string(s.worstResidual()) + ")");
    s.sceneOk("Tohum 31 Kırp");
}

// Kırp'ın tutarlılık kapısı (2026-11-29): kesim ucu, sabit bir noktaya kTrimJoinEps içinde düşer ama oraya varamaz (kalan
// parça Yatay + öbür ucu sabit, ortak nokta 0.05 yukarıda sabit). Sonuç tutarsız → REDDEDİLİR, sahne ve geçmiş işlem
// öncesine döner, uyarı verilir.
static void test_trim_rejects_unreachable_join() {
    printf("test_trim_rejects_unreachable_join\n");
    ShapeBox box; UiSession s(box, /*snap=*/false);
    Line* a = s.drawLine(-10, 0, 10, 0);
    Line* b = s.drawLine(0, -10, 0, 10);
    Line* c = s.drawLine(0.05, 0.05, 0.05, 10);
    if (!a || !b || !c) { check(false, "Kırp kapısı: sahne kurulamadı"); return; }
    check(box.addHorizontal(a) && box.addFixedPoint(a, END_POINT, 10, 0), "Kırp kapısı: A yatay, sağ ucu sabit");
    check(box.addVertical(c) && box.addFixedPoint(c, START_POINT, 0.05, 0.05), "Kırp kapısı: C sabit");
    box.pushState();
    const std::string before = box.save();
    const size_t undoDepth = box.history.undoStack.size();
    s.setMode(TRIM); s.tap(-5, 0);
    const std::string w = s.warning();
    fuzzCloseDialogs(s);
    check(w.find("Kırpma uygulanamadı") != std::string::npos, "Kırp kapısı: kapı uyarısı (" + w + ")");
    check(box.save() == before, "Kırp kapısı: sahne bire bir işlem öncesinde");
    check(box.history.undoStack.size() == undoDepth, "Kırp kapısı: geçmişe yazılmadı");
    s.sceneOk("Kırp kapısı");
}

// K2 — ÖLÇÜDE ORTADAN SİMETRİK (kullanıcı kararı 2026-11-29). Eksik kısıtlı şekle ölçü verince hangi tarafın oynayacağı LM çapa
// ağırlığının köşe topolojisine göre dağılımına bağlıydı. Ölçüldü (eski kod): serbest dikdörtgenin üst kenarı 40 → 28.8 —
// sağ kenar 10.83, sol 0.37 kayıyor, üst kenar 3e-4 iniyordu; dikdörtgen kenarı ile serbest çizgi arası yatay mesafe 60 → 40 —
// dikdörtgen 2.5, çizgi 17.5 kayıyor, aynalı çizimde 2.4897 / 17.5103. Artık iki grip'in orta noktası yerinde kalır.
static Line* k2FindLine(ShapeBox& box, double x1, double y1, double x2, double y2) {
    for (Shape* sh : box.shapes) if (auto* l = dynamic_cast<Line*>(sh)) {
        const bool fwd = std::hypot(l->x1 - x1, l->y1 - y1) < 1e-3 && std::hypot(l->x2 - x2, l->y2 - y2) < 1e-3;
        const bool rev = std::hypot(l->x1 - x2, l->y1 - y2) < 1e-3 && std::hypot(l->x2 - x1, l->y2 - y1) < 1e-3;
        if (fwd || rev) return l;
    }
    return nullptr;
}
static void test_k2_length_edit_is_symmetric() {
    printf("test_k2_length_edit_is_symmetric\n");
    const double corners[4][4] = {{-20, -15, 20, 15}, {20, -15, -20, 15}, {-20, 15, 20, -15}, {20, 15, -20, -15}};
    for (auto& c : corners) {
        ShapeBox box; UiSession s(box, false);
        s.drawRect(c[0], c[1], c[2], c[3]);
        Line* top = k2FindLine(box, -20, 15, 20, 15);
        Line* left = k2FindLine(box, -20, -15, -20, 15);
        Line* right = k2FindLine(box, 20, -15, 20, 15);
        if (!top || !left || !right) { check(false, "K2 uzunluk: sahne kurulamadı"); return; }
        // Parmakla çizilen köşeler float dokunuştan ~1e-6 kayık: kaymalar başlangıca göre ölçülür.
        const double l0 = left->x1, r0 = right->x1, y0 = top->y1, half = 0.5 * (std::fabs(r0 - l0) - 28.8);
        check(box.addLength(top, 28.8), "K2 uzunluk: kabul");
        box.pushState();
        const double dl = left->x1 - l0, dr = right->x1 - r0;
        char buf[160]; snprintf(buf, sizeof buf, "K2 uzunluk: iki yan eşit kayar (sol %.9f, sağ %.9f; beklenen ±%.9f)", dl, dr, half);
        check(std::fabs(dl - half) < 1e-7 && std::fabs(dr + half) < 1e-7, buf);
        check(std::fabs(top->y1 - y0) < 1e-7 && std::fabs(top->y2 - y0) < 1e-7, "K2 uzunluk: üst kenar yerinde");
        s.sceneOk("K2 uzunluk");
    }
    // Orta nokta tutulamıyorsa (sol üst köşe Sabit Nokta) eski yol: sabit köşe yerinde, öbür yan oynar.
    ShapeBox box; UiSession s(box, false);
    s.drawRect(-20, -15, 20, 15);
    Line* top = k2FindLine(box, -20, 15, 20, 15);
    Line* right = k2FindLine(box, 20, -15, 20, 15);
    if (!top || !right) { check(false, "K2 sabit köşe: sahne kurulamadı"); return; }
    const ShapeType tl = std::fabs(top->x1 + 20) < 1e-3 ? START_POINT : END_POINT;
    check(box.addFixedPoint(top, tl, -20, 15), "K2 sabit köşe: sol üst köşe sabit");
    check(box.addLength(top, 28.8), "K2 sabit köşe: kabul");
    box.pushState();
    double kx, ky; box.getGripPosition(top, tl, kx, ky);
    check(std::hypot(kx + 20, ky - 15) < 1e-9, "K2 sabit köşe: sabit köşe yerinde");
    check(std::fabs(right->x1 - 8.8) < 1e-7, "K2 sabit köşe: sağ yan 8.8'e geldi (" + std::to_string(right->x1) + ")");
    s.sceneOk("K2 sabit köşe");
}

static void test_k2_distance_edit_is_symmetric() {
    printf("test_k2_distance_edit_is_symmetric\n");
    for (int mir = 0; mir < 2; ++mir) {
        const double sg = mir ? -1 : 1;
        ShapeBox box; UiSession s(box, false);
        s.drawRect(sg * -50, 0, sg * -30, 20);
        Line* q = s.drawLine(sg * 30, 0, sg * 30, 20);
        Line* p = k2FindLine(box, sg * -30, 0, sg * -30, 20);
        if (!p || !q) { check(false, "K2 mesafe: sahne kurulamadı"); return; }
        const ShapeType pg = std::fabs(p->y1) < 1e-3 ? START_POINT : END_POINT;
        const double p0 = p->x1, q0 = q->x1, half = 0.5 * (std::fabs(q0 - p0) - 40);
        check(box.addDistance(p, pg, q, START_POINT, GC_DISTANCE_H, 40), "K2 mesafe: kabul");
        box.pushState();
        char buf[160]; snprintf(buf, sizeof buf, "K2 mesafe (ayna %d): iki taraf eşit kayar (dikdörtgen %.9f, çizgi %.9f; beklenen %.9f)",
                                mir, std::fabs(p->x1 - p0), std::fabs(q->x1 - q0), half);
        check(std::fabs(std::fabs(p->x1 - p0) - half) < 1e-7 && std::fabs(std::fabs(q->x1 - q0) - half) < 1e-7, buf);
        s.sceneOk("K2 mesafe");
    }
}

// Metamorfik tohum 16 (2026-11-29): serbest dikdörtgenin köşesi bir daire merkezine, eksen çizgisine göre Simetri — köşe
// 72 birim sıçrar (dikdörtgen bir Mesafe ile eksen çizgisine bağlı). A'da kabul, aynada (B) "çelişiyor" reddi; çözüm vardı.
// Artık eski deneme reddederse noktanın çakışıklık kümesi hedefe rijit ötelenip yeniden çözülür. Sahneler: adımdan önceki A ve
// aynası B (aynalı çizilen dikdörtgenin kenar sırası farklı; nokta konumla seçilir).
static void test_meta_found_symmetric_far_mirror_point() {
    printf("test_meta_found_symmetric_far_mirror_point\n");
    for (const char* tag : {"A", "B"}) {
        std::ifstream in(std::string("data/meta_seed16_symmetric_far_mirror_") + tag + ".json");
        if (!in) { check(false, "Tohum 16: sahne dosyası okunamadı (test dizininden koşun)"); return; }
        std::stringstream buf; buf << in.rdbuf();
        ShapeBox box; box.load(buf.str(), false);
        UiSession s(box, false);
        s.u.r.onSceneReplaced(); s.frame();
        const double sg = tag[0] == 'A' ? 1 : -1;
        Shape* r0 = box.shapes[0]; Line* ax = dynamic_cast<Line*>(box.shapes[1]);
        Line* corner = nullptr; ShapeType cg = NONE;
        for (int i = 3; i <= 6 && !corner; ++i) {
            auto* l = dynamic_cast<Line*>(box.shapes[i]);
            if (std::hypot(l->x1 - 29.172, l->y1 - sg * 132.628) < 0.01) { corner = l; cg = START_POINT; }
            else if (std::hypot(l->x2 - 29.172, l->y2 - sg * 132.628) < 0.01) { corner = l; cg = END_POINT; }
        }
        if (!ax || !corner) { check(false, "Tohum 16: sahne beklenen biçimde değil"); return; }
        const size_t gc0 = box.geometricConstraints.size();
        const bool ok = box.addSymmetric(r0, CENTER_POINT_RING, corner, cg, ax, CMC_GRIP);
        box.pushState();
        double cx, cy, kx, ky;
        box.getGripPosition(r0, CENTER_POINT_RING, cx, cy); box.getGripPosition(corner, cg, kx, ky);
        const double dx = ax->x2 - ax->x1, dy = ax->y2 - ax->y1, tt = ((cx - ax->x1) * dx + (cy - ax->y1) * dy) / (dx * dx + dy * dy);
        const double mx = 2 * (ax->x1 + tt * dx) - cx, my = 2 * (ax->y1 + tt * dy) - cy;
        check(ok && box.geometricConstraints.size() == gc0 + 1, std::string("Tohum 16 ") + tag + ": Simetri kabul edildi");
        check(std::hypot(kx - mx, ky - my) < 1e-7, std::string("Tohum 16 ") + tag + ": köşe daire merkezinin aynasında");
        s.sceneOk(std::string("Tohum 16 ") + tag);
    }
}

static size_t meta5Groups(bool b) {
    if (!b) { ShapeBox box; UiSession s(box, false); s.u.symInput = true;
        s.u.r.resetView(); s.drawRect(68.611580695756459, 18.343104324710737, 34.282318529829553, 1.0934342521220373);
        s.u.r.resetView(); s.setMode(20); s.tap(34.282314300537109, 1.0934361219406128); s.tap(34.282314300537109, 1.0934361219406128); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(27); s.tap(57.812609777603726, 0); s.tap(68.611587524414062, 0); s.answerScale(0.88423056366619079, true); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.drawRect(4.6044611932934458, 81.196496878705716, 52.00830075383282, 38.814550377467164);
        s.u.r.resetView(); s.drawRect(-75.086010785703166, 10.291729547840134, -56.491839079599913, 28.388250956559062);
        s.u.r.resetView(); s.setMode(20); s.tap(52.008308410644531, 81.196495056152344); s.tap(43.666589695298867, 0); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(25); s.tap(52.008308410644531, -24.887855534511257); s.tap(38.20876492559114, -0.46298816993692427); s.answer(4) || s.cancelDialog(); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(17); s.tap(11.893072093733551, 24.42487907409668); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(9); s.tap(22.380351249131401, 24.42487907409668); s.tap(-22.994616508483887, 33.788195783179837); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(20); s.tap(-75.086006164550781, 10.291712760925293); s.tap(38.188996379391355, -17.957048422588418); fuzzCloseDialogs(s); s.sceneOk("Metamorfik 5"); return box.coincidentGroups.size();
    } else { ShapeBox box; UiSession s(box, false); s.u.symInput = true;
        s.u.r.resetView(); s.drawRect(-68.611580695756459, -18.343104324710737, -34.282318529829553, -1.0934342521220373);
        s.u.r.resetView(); s.setMode(20); s.tap(-34.282314300537109, -1.0934361219406128); s.tap(-34.282314300537109, -1.0934361219406128); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(27); s.tap(-57.812609777603726, -0); s.tap(-68.611587524414062, -0); s.answerScale(0.88423056366619079, true); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.drawRect(-4.6044611932934458, -81.196496878705716, -52.00830075383282, -38.814550377467164);
        s.u.r.resetView(); s.drawRect(75.086010785703166, -10.291729547840134, 56.491839079599913, -28.388250956559062);
        s.u.r.resetView(); s.setMode(20); s.tap(-52.008308410644531, -81.196495056152344); s.tap(-43.666589695298867, -0); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(25); s.tap(-52.008308410644531, 24.887855534511257); s.tap(-38.20876492559114, 0.46298816993692427); s.answer(4) || s.cancelDialog(); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(17); s.tap(-11.893072093733551, -24.42487907409668); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(9); s.tap(-22.380351249131401, -24.42487907409668); s.tap(22.994616508483887, -33.788195783179837); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(20); s.tap(75.086006164550781, -10.291712760925293); s.tap(-38.188996379391355, 17.957048422588418); fuzzCloseDialogs(s); s.sceneOk("Metamorfik 5"); return box.coincidentGroups.size();
    }
    return 0;
}
// Metamorfik tohum 5 (2026-11-29): son Çakışık dokunuşu iki AYRI noktanın üst üste durduğu yere düşüyor (Dizi kopyalarının köşe grubu ile küçük dikdörtgenin köşesi aynı noktada (ayrı gruplar)).
// Seçim float mesafenin 1e-7 yuvarlamasına kalıyordu, 180° sahnede öbür nokta seçiliyordu → farklı grup sayısı. Artık farklı
// gruplardaki aynı-nokta adaylarında üstteki (en son çizilen) şekil kazanır (ModeDispatcher::findNearestGripSkippingBodies).
static void test_meta_found_seed5_overlap_pick() {
    printf("test_meta_found_seed5_overlap_pick\n");
    const size_t a = meta5Groups(false), b = meta5Groups(true);
    check(a == b, "Metamorfik 5: A ve 180° B aynı çakışık grup sayısı (" + std::to_string(a) + " / " + std::to_string(b) + ")");
}
static size_t meta45Groups(bool b) {
    if (!b) { ShapeBox box; UiSession s(box, true); s.u.symInput = true;
        s.u.r.resetView(); s.drawLine(17.836984865708502, -19.063835509735895, -76.902334152758911, 38.233429867573818);
        s.u.r.resetView(); s.drawRect(-69.853248120835161, -18.552647230478584, -37.44685353929637, -3.541829790117994);
        s.u.r.resetView(); s.setMode(SELECT); s.drag(-59.280876783384066, -18.552629470825195, -48.02906733974482, 2.9911286167962388);
        s.u.r.resetView(); s.drawCircle(-59.744936788990231, 104.82054348277194, 14.194234973133044);
        s.u.r.resetView(); s.drawCircle(57.308897864660707, 30.697861413184143, 22.408309077255822);
        s.u.r.resetView(); s.setMode(25); s.tap(65.205763038734091, 9.7271084334090503); s.tap(85.505628626707193, -13.628661071935269); s.answer(4) || s.cancelDialog(); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(SELECT); s.drag(-48.077901871623915, 2.9911155700683594, -68.077455332466641, -16.480217371865567);
        s.u.r.resetView(); s.setMode(20); s.tap(-76.902328491210938, 38.233421325683594); s.tap(39.031260919423104, 17.734039934878808); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(SELECT); s.drag(68.914372573580735, 49.866711068220155, 70.136543851584477, 46.079855458612528);
        s.u.r.resetView(); s.setMode(17); s.tap(-46.194587707506983, -7.4030383325778786); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(20); s.tap(-59.744941711425781, 104.82054901123047); s.tap(-46.194587707519531, -16.480220794677734); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(19); s.tap(61.974723056486511, 11.144647747861978); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(13); s.tap(60.926785262091897, 50.517483612746119); if (s.dialogOpen()) s.answer(s.dialogDefault() * 0.78860375949475514); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(17); s.tap(-91.888075191264136, 51.67926544024985); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(23); s.tap(60.219930649282617, 2.0377099389114903); s.answer(11.227409355059454) || s.cancelDialog(); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(24); s.tap(66.807860507294293, 18.153067286117881); s.tap(36.389959646706515, 32.145741511272185); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(13); s.tap(43.714732881846395, 39.432138355928807); if (s.dialogOpen()) s.answer(s.dialogDefault() * 0.8489275911590024); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(20); s.tap(77.331107485819075, 7.3576669054228514); s.tap(0, 33.44739523740305); fuzzCloseDialogs(s); s.sceneOk("Metamorfik 45"); return box.coincidentGroups.size();
    } else { ShapeBox box; UiSession s(box, true); s.u.symInput = true;
        s.u.r.resetView(); s.drawLine(-17.836984865708502, 19.063835509735895, 76.902334152758911, -38.233429867573818);
        s.u.r.resetView(); s.drawRect(69.853248120835161, 18.552647230478584, 37.44685353929637, 3.541829790117994);
        s.u.r.resetView(); s.setMode(SELECT); s.drag(59.280876783384066, 18.552629470825195, 48.02906733974482, -2.9911286167962388);
        s.u.r.resetView(); s.setMode(DRAW); s.u.r.setDrawShape(SHAPE_RING); s.frame(); s.drag(59.744936788990231, -104.82054348277194, 45.550701815857188, -104.82054348277194);
        s.u.r.resetView(); s.setMode(DRAW); s.u.r.setDrawShape(SHAPE_RING); s.frame(); s.drag(-57.308897864660707, -30.697861413184143, -79.71720694191653, -30.697861413184143);
        s.u.r.resetView(); s.setMode(25); s.tap(-65.205763038734091, -9.7271084334090503); s.tap(-85.505628626707193, 13.628661071935269); s.answer(4) || s.cancelDialog(); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(SELECT); s.drag(48.077901871623915, -2.9911155700683594, 68.077455332466641, 16.480217371865567);
        s.u.r.resetView(); s.setMode(20); s.tap(76.902328491210938, -38.233421325683594); s.tap(-39.031260919423104, -17.734039934878808); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(SELECT); s.drag(-68.914372573580735, -49.866711068220155, -70.136543851584477, -46.079855458612528);
        s.u.r.resetView(); s.setMode(17); s.tap(46.194587707506983, 7.4030383325778786); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(20); s.tap(59.744941711425781, -104.82054901123047); s.tap(46.194587707519531, 16.480220794677734); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(19); s.tap(-61.974723056486511, -11.144647747861978); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(13); s.tap(-60.926785262091897, -50.517483612746119); if (s.dialogOpen()) s.answer(s.dialogDefault() * 0.78860375949475514); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(17); s.tap(91.888075191264136, -51.67926544024985); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(23); s.tap(-60.219930649282617, -2.0377099389114903); s.answer(11.227409355059454) || s.cancelDialog(); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(24); s.tap(-66.807860507294293, -18.153067286117881); s.tap(-36.389959646706515, -32.145741511272185); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(13); s.tap(-43.714732881846395, -39.432138355928807); if (s.dialogOpen()) s.answer(s.dialogDefault() * 0.8489275911590024); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(20); s.tap(-77.331107485819075, -7.3576669054228514); s.tap(-0, -33.44739523740305); fuzzCloseDialogs(s); s.sceneOk("Metamorfik 45"); return box.coincidentGroups.size();
    }
    return 0;
}
// Metamorfik tohum 45 (2026-11-29): son Çakışık dokunuşu iki AYRI noktanın üst üste durduğu yere düşüyor (öteleme kopyası dairenin merkezi ile asıl dairenin grubu aynı noktada).
// Seçim float mesafenin 1e-7 yuvarlamasına kalıyordu, 180° sahnede öbür nokta seçiliyordu → farklı grup sayısı. Artık farklı
// gruplardaki aynı-nokta adaylarında üstteki (en son çizilen) şekil kazanır (ModeDispatcher::findNearestGripSkippingBodies).
static void test_meta_found_seed45_overlap_pick() {
    printf("test_meta_found_seed45_overlap_pick\n");
    const size_t a = meta45Groups(false), b = meta45Groups(true);
    check(a == b, "Metamorfik 45: A ve 180° B aynı çakışık grup sayısı (" + std::to_string(a) + " / " + std::to_string(b) + ")");
}

static size_t meta34Gc(bool b) {
    if (!b) { ShapeBox box; UiSession s(box, true); s.u.symInput = true;
        s.u.r.resetView(); fuzzArc(s, -7.0903538193600752, -63.085321195414522, 25.538507817397463, 82.592771118906953, -91.893647201249422);
        s.u.r.resetView(); s.setMode(DRAW); s.u.r.setDrawShape(SHAPE_POINT); s.frame(); s.tap(40.105485082804719, -1.4522330651682864);
        s.u.r.resetView(); s.setMode(12); s.tap(24.692362773350851, -68.712281371705515); s.tap(40.105484008789062, 0); if (s.dialogOpen()) s.answer(s.dialogDefault() * 1.1360258526478852); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.drawCircle(-22.8332305629757, 94.666794194935051, 16.965950285655659);
        s.u.r.resetView(); s.drawLine(-69.260907298029863, 27.143054444543793, 62.145426135173778, -115.96811231152221);
        s.u.r.resetView(); s.setMode(25); s.tap(-23.210107861599802, -18.907752932467567); s.tap(-21.09320832355073, 3.8531367322158658); s.answer(2) || s.cancelDialog(); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(27); s.tap(2.5114781183783208, -19.751559905487682); s.tap(52.883114705081944, 1.5399289982659182e-10); s.answerScale(1.5222819291288034, false); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(20); s.tap(79.30437057596852, -133.16853026297321); s.tap(52.883114705081944, 1.5399289982659182e-10); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(14); s.tap(52.883114705081944, 1.5399289982659182e-10); s.tap(-22.833229064941406, 94.666786193847656); if (s.dialogOpen()) s.answer(s.dialogDefault() * 1.0378853638374741); fuzzCloseDialogs(s);
        s.u.r.resetView(); auto t0 = std::chrono::steady_clock::now(); s.setMode(21); s.tap(-33.694923660228937, 87.407598161730093); s.tap(-27.816076785610463, 73.214824201952183); s.answer(7.6827273041644233) || s.cancelDialog(); fuzzCloseDialogs(s); (void)t0; s.sceneOk("Metamorfik 34"); return box.geometricConstraints.size();
    } else { ShapeBox box; UiSession s(box, true); s.u.symInput = true;
        s.u.r.resetView(); fuzzArc(s, 7.0903538193600752, 63.085321195414522, 25.538507817397463, 262.59277111890697, -91.893647201249422);
        s.u.r.resetView(); s.setMode(DRAW); s.u.r.setDrawShape(SHAPE_POINT); s.frame(); s.tap(-40.105485082804719, 1.4522330651682864);
        s.u.r.resetView(); s.setMode(12); s.tap(-24.692362773350851, 68.712281371705515); s.tap(-40.105484008789062, -0); if (s.dialogOpen()) s.answer(s.dialogDefault() * 1.1360258526478852); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(DRAW); s.u.r.setDrawShape(SHAPE_RING); s.frame(); s.drag(22.8332305629757, -94.666794194935051, 5.8672802773200416, -94.666794194935051);
        s.u.r.resetView(); s.drawLine(69.260907298029863, -27.143054444543793, -62.145426135173778, 115.96811231152221);
        s.u.r.resetView(); s.setMode(25); s.tap(23.210107861599802, 18.907752932467567); s.tap(21.09320832355073, -3.8531367322158658); s.answer(2) || s.cancelDialog(); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(27); s.tap(-2.5114781183783208, 19.751559905487682); s.tap(-52.883114705081944, -1.5399289982659182e-10); s.answerScale(1.5222819291288034, false); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(20); s.tap(-79.30437057596852, 133.16853026297321); s.tap(-52.883114705081944, -1.5399289982659182e-10); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(14); s.tap(-52.883114705081944, -1.5399289982659182e-10); s.tap(22.833229064941406, -94.666786193847656); if (s.dialogOpen()) s.answer(s.dialogDefault() * 1.0378853638374741); fuzzCloseDialogs(s);
        s.u.r.resetView(); auto t0 = std::chrono::steady_clock::now(); s.setMode(21); s.tap(33.694923660228937, -87.407598161730093); s.tap(27.816076785610463, -73.214824201952183); s.answer(7.6827273041644233) || s.cancelDialog(); fuzzCloseDialogs(s); (void)t0; s.sceneOk("Metamorfik 34"); return box.geometricConstraints.size();
    }
    return 0;
}
// Metamorfik tohum 34 (2026-11-29): köşeye (üç uç çakışık) konmuş Yatay Mesafe A'da 4. çizginin, 180° B'de 6. çizginin ucuna
// bağlanıyor (eşdeğer). Yuvarlat 4. çizginin o ucunu köşeden teğet noktasına taşıyınca A'da ölçü SİLİNİYORDU. Artık taşınan
// ucun konum kısıtları köşede kalan ortağa devredilir (ExtendTool::releaseConstraintsForEndpointMove). NOT: bu sahneye ancak
// üst üste nokta seçim kuralıyla (aynı gün) varılıyor; eski kodda test geçer — devrin asıl bekçisi bir sonraki test.
static void test_meta_found_seed34_fillet_keeps_corner_distance() {
    printf("test_meta_found_seed34_fillet_keeps_corner_distance\n");
    const size_t a = meta34Gc(false), b = meta34Gc(true);
    check(a == b, "Metamorfik 34: A ve 180° B aynı kısıt sayısı (" + std::to_string(a) + " / " + std::to_string(b) + ")");
}

// Uzat / Yuvarlat / Pah taşınan ucun köşe ortakları varsa konum kısıtını ortağa devreder (2026-11-29).
static void test_endpoint_move_hands_corner_dimension_to_partner() {
    printf("test_endpoint_move_hands_corner_dimension_to_partner\n");
    ShapeBox box; UiSession s(box, false);
    Line* l1 = s.drawLine(0, 0, 20, 0);
    Line* l2 = s.drawLine(20, 0, 20, 20);
    Line* wall = s.drawLine(30, -10, 30, 10);
    Ring* c = s.drawCircle(0, 40, 5);
    if (!l1 || !l2 || !wall || !c) { check(false, "Köşe ölçüsü devri: sahne kurulamadı"); return; }
    check(box.addCoincident(l1, END_POINT, l2, START_POINT), "Köşe ölçüsü devri: köşe çakışık");
    double kx, ky; box.getGripPosition(l1, END_POINT, kx, ky);
    check(box.addDistance(l1, END_POINT, c, CENTER_POINT_RING, GC_DISTANCE_H, std::fabs(kx - c->x)), "Köşe ölçüsü devri: köşeye yatay mesafe");
    box.pushState();
    s.setMode(EXTEND); s.tap(17, 0);
    fuzzCloseDialogs(s);
    check(std::fabs(l1->x2 - wall->x1) < 1e-9 && std::fabs(l1->x2 - 30) < 1e-3, "Köşe ölçüsü devri: çizgi duvara uzadı");
    bool onL2 = false, onL1 = false;
    for (const auto& g : box.geometricConstraints) if (g.type == GC_DISTANCE_H) {
        if ((g.shape == l2 && g.gripA == START_POINT) || (g.shapeB == l2 && g.gripB == START_POINT)) onL2 = true;
        if (g.shape == l1 || g.shapeB == l1) onL1 = true;
    }
    check(onL2 && !onL1, "Köşe ölçüsü devri: yatay mesafe köşede kalan çizginin ucuna geçti");
    double qx, qy; box.getGripPosition(l2, START_POINT, qx, qy);
    check(std::hypot(qx - kx, qy - ky) < 1e-9, "Köşe ölçüsü devri: köşe yerinde");
    s.sceneOk("Köşe ölçüsü devri");
}

// ÜST ÜSTE AYRI NOKTA / GÖVDE SEÇİMİ (2026-11-29, metamorfik tohum 5 / 45): aynı yerde duran iki AYRI uç ya da iki ayrı
// çizgi arasında seçim 1e-9 mertebesindeki mesafe farkına kalıyordu (aynalı çizimde öbürü). Artık üstteki (en son çizilen)
// şekil kazanır. Burada alttaki DAHA YAKIN kurulur (uç 1e-4, gövde 1e-9): eski kural alttakini seçerdi.
static void test_overlapping_pick_prefers_topmost() {
    printf("test_overlapping_pick_prefers_topmost\n");
    {   // iki ayrı uç (çakışık değil): Sabit Nokta aracının grip seçimi
        ShapeBox box; UiSession s(box, false);
        Line* low = box.create_line(0, 0, 20, 0, 2.0f, 1, 1, 1);
        Line* top = box.create_line(20, -1e-4, 20, -30, 2.0f, 1, 1, 1);   // 1e-4 uzak: float ayırt eder, "aynı nokta" eşiği içinde
        box.pushState(); s.u.r.onSceneReplaced(); s.frame();
        s.setMode(FIXED_POINT); s.tap(20, 0.5); s.answerFixedDefault(); fuzzCloseDialogs(s);
        bool onTop = false, onLow = false;
        for (const auto& g : box.geometricConstraints) if (g.type == GC_FIXED_POINT) { onTop |= g.shape == top; onLow |= g.shape == low; }
        check(onTop && !onLow, "Üst üste uçlar: Sabit Nokta üstteki (son çizilen) çizginin ucuna kondu");
    }
    {   // iki ayrı çizgi üst üste: en yakın gövde sorgusu
        ShapeBox box;
        Line* low = box.create_line(0, 0, 20, 0, 2.0f, 1, 1, 1);
        Line* top = box.create_line(0, -1e-9, 20, -1e-9, 2.0f, 1, 1, 1);
        const SelectionResult r = ShapeRepository::findShapeNearestBody(&box, 10, 0.5, 5);
        check(r.bShape && r.bShape->parent == top && r.bShape->parent != low, "Üst üste gövdeler: üstteki (son çizilen) çizgi seçildi");
    }
}

// YAY ARACI PARMAĞIN YÖNÜNÜ İZLER (2026-11-29, kullanıcı kararı). Eskiden yay hep başlangıçtan bitişe CCW kuruluyordu:
// saat yönünde 80° çizim 280° yay oluyordu. Artık süpürülen işaretli açı belirler; büyük yay (280°) iki yönde de çizilebilir.
static void test_arc_tool_follows_finger_direction() {
    printf("test_arc_tool_follows_finger_direction\n");
    struct Case { double a0, sweep; } cases[] = {{120, -80}, {120, 80}, {120, 280}, {120, -280}, {-30, -170}, {200, 10}};
    for (const auto& c : cases) {
        ShapeBox box; UiSession s(box, false);
        fuzzArc(s, 10, 10, 20, c.a0, c.sweep);
        Arc* a = lastArcOf(box);
        char tag[64]; snprintf(tag, sizeof tag, "Yay yönü (%g°, %+g°)", c.a0, c.sweep);
        if (!a) { check(false, std::string(tag) + ": yay oluşmadı"); continue; }
        const IntersectionData d = a->getIntersectionData();
        const double sw = std::fabs(d.arc.sweepAngle) * 180 / M_PI;
        const double midTrue = (c.a0 + c.sweep / 2) * M_PI / 180;
        const double mid = d.arc.startAngle + d.arc.sweepAngle / 2;
        const double dm = std::hypot(std::cos(mid) - std::cos(midTrue), std::sin(mid) - std::sin(midTrue));
        check(std::fabs(sw - std::fabs(c.sweep)) < 1e-3 && dm < 1e-4,
              std::string(tag) + ": süpürme " + std::to_string(sw) + "°, parmağın geçtiği taraf (orta nokta farkı " + std::to_string(dm) + ")");
        check(std::fabs(d.arc.radius - 20) < 1e-4, std::string(tag) + ": yarıçap başlangıç dokunuşundan (" + std::to_string(d.arc.radius) + ")");
        s.sceneOk(tag);
    }
    // Snap açıkken başlangıç bir noktaya yakalanır: saat yönünde çizilen yayda da o uç Çakışık alır (bağlama konuma göre).
    {
        ShapeBox box; UiSession s(box, /*snap=*/true);
        Line* l = s.drawLine(30, 10, 50, 10);
        if (!l) { check(false, "Yay yönü + Snap: çizgi yok"); return; }
        fuzzArc(s, 10, 10, 20, 0, -60);   // başlangıç (30, 10) = çizginin ucu; saat yönünde
        Arc* a = lastArcOf(box);
        if (!a) { check(false, "Yay yönü + Snap: yay oluşmadı"); return; }
        int linked = 0;
        for (const auto& g : box.coincidentGroups) {
            bool hasLine = false, hasArc = false;
            for (const auto& m : g.members) { hasLine |= m.first == l; hasArc |= m.first == a; }
            linked += hasLine && hasArc;
        }
        check(linked == 1, "Yay yönü + Snap: saat yönündeki yayın yakalanan ucu çizginin ucuna Çakışık");
        s.sceneOk("Yay yönü + Snap");
    }
}



static ShapeBox* meta37Scene(bool b, ShapeBox& box) {
    UiSession s(box, true); s.u.symInput = true;
    FuzzBudgetPin pin;
    if (!b) {
        s.u.r.resetView(); s.drawCircle(-28.466895428805188, -59.073984404904238, 20.713893070728439);
        s.u.r.resetView(); s.drawRect(-78.226980382618549, 29.118225934647427, -42.556012410094525, -10.360895973410123);
        s.u.r.resetView(); s.setMode(12); s.tap(-78.226982116699219, 11.558786821841917); if (s.dialogOpen()) s.answer(s.dialogDefault() * 0.9013998546553279); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(24); s.tap(-78.226982116699006, 16.232862390206964); s.tap(-65.810960391836375, -8.4145757567748127); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(17); s.tap(-61.299146865648396, -44.001043858279672); fuzzCloseDialogs(s);
    } else {
        s.u.r.resetView(); s.setMode(DRAW); s.u.r.setDrawShape(SHAPE_RING); s.frame(); s.drag(-28.466895428805188, 59.073984404904238, -7.7530023580767491, 59.073984404904238);
        s.u.r.resetView(); s.drawRect(-78.226980382618549, -29.118225934647427, -42.556012410094525, 10.360895973410123);
        s.u.r.resetView(); s.setMode(12); s.tap(-78.226982116699219, -11.558786821841917); if (s.dialogOpen()) s.answer(s.dialogDefault() * 0.9013998546553279); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(24); s.tap(-78.226982116699006, -16.232862390206964); s.tap(-65.810960391836375, 8.4145757567748127); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(17); s.tap(-61.299146865648396, 44.001043858279672); fuzzCloseDialogs(s);
    }
    s.sceneOk("Metamorfik 37 " + std::string(b ? "B" : "A"));
    return &box;
}
static ShapeBox* meta21Scene(bool b, ShapeBox& box) {
    UiSession s(box, true); s.u.symInput = true;
    FuzzBudgetPin pin;
    if (!b) {
        s.u.r.resetView(); fuzzArc(s, 65.320630686489409, -12.791387637740172, 22.333328019453887, 16.104692445212272, -55.076690839875511);
        s.u.r.resetView(); s.drawLine(-49.339383069451031, 3.4723857610639328, 70.856614905112593, 111.78450971428578);
        s.u.r.resetView(); s.drawLine(-49.339389801025391, 0, 15.434346774458319, -81.096740154095897);
        s.u.r.resetView(); s.drawRect(-23.829688457598976, 31.611440897045412, -48.380458133945481, -5.2776714523215134);
        s.u.r.resetView(); s.setMode(20); s.tap(-20.77882194519043, 0); s.tap(-20.77882194519043, 0); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(17); s.tap(4.6513010301543076, 53.990690831179691); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(20); s.tap(15.434349060058594, -81.096733093261719); s.tap(-20.77882194519043, 28.560567855834957); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(12); s.tap(15.434349060056379, -1.559031699507833e-13); s.tap(84.741678818513606, -28.502529299321814); if (s.dialogOpen()) s.answer(s.dialogDefault() * 0.90046986289904019); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(21); s.tap(-49.343325466479882, -29.653786565425584); s.tap(-4.7789396953944561, -52.492559147892933); s.answer(3.0670486089665667) || s.cancelDialog(); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(18); s.tap(-43.938179079655725, -6.3667424447513978); fuzzCloseDialogs(s);
    } else {
        s.u.r.resetView(); fuzzArc(s, -65.320630686489409, -12.791387637740172, 22.333328019453887, 163.89530755478773, 55.076690839875511);
        s.u.r.resetView(); s.drawLine(49.339383069451031, 3.4723857610639328, -70.856614905112593, 111.78450971428578);
        s.u.r.resetView(); s.drawLine(49.339389801025391, 0, -15.434346774458319, -81.096740154095897);
        s.u.r.resetView(); s.drawRect(23.829688457598976, 31.611440897045412, 48.380458133945481, -5.2776714523215134);
        s.u.r.resetView(); s.setMode(20); s.tap(20.77882194519043, 0); s.tap(20.77882194519043, 0); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(17); s.tap(-4.6513010301543076, 53.990690831179691); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(20); s.tap(-15.434349060058594, -81.096733093261719); s.tap(20.77882194519043, 28.560567855834957); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(12); s.tap(-15.434349060056379, -1.559031699507833e-13); s.tap(-84.741678818513606, -28.502529299321814); if (s.dialogOpen()) s.answer(s.dialogDefault() * 0.90046986289904019); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(21); s.tap(49.343325466479882, -29.653786565425584); s.tap(4.7789396953944561, -52.492559147892933); s.answer(3.0670486089665667) || s.cancelDialog(); fuzzCloseDialogs(s);
        s.u.r.resetView(); s.setMode(18); s.tap(43.938179079655725, -6.3667424447513978); fuzzCloseDialogs(s);
    }
    s.sceneOk("Metamorfik 21 " + std::string(b ? "B" : "A"));
    return &box;
}
// METAMORFİK GENİŞLETME (2026-11-29: Snap açık tohumlarda da aynalar) bulguları.
// Tohum 37: Aynala kopyası Kırp'la kısalınca kayıtlı Simetri'ler sırayla parçaya taşınıyor; karşı-uç devri (addSymmetryLike)
// önce eklediyse 7c'nin doğrudan eklemesi AYNI Simetri'yi ikinci kez koyuyordu (kayıt sırası kenar sırasına bağlı: A'da
// kopya, aynada yok).
static int countDuplicateSymmetric(const ShapeBox& box) {
    int dup = 0;
    const auto& v = box.geometricConstraints;
    for (size_t i = 0; i < v.size(); ++i) for (size_t j = i + 1; j < v.size(); ++j)
        if (v[i].type == GC_SYMMETRIC && v[j].type == GC_SYMMETRIC && v[i].axisShape == v[j].axisShape && v[i].axisRef == v[j].axisRef &&
            ((v[i].shape == v[j].shape && v[i].gripA == v[j].gripA && v[i].shapeB == v[j].shapeB && v[i].gripB == v[j].gripB) ||
             (v[i].shape == v[j].shapeB && v[i].gripA == v[j].gripB && v[i].shapeB == v[j].shape && v[i].gripB == v[j].gripA))) ++dup;
    return dup;
}
static void test_meta_found_seed37_trim_no_duplicate_symmetric() {
    printf("test_meta_found_seed37_trim_no_duplicate_symmetric\n");
    ShapeBox a, b; meta37Scene(false, a); meta37Scene(true, b);
    check(countDuplicateSymmetric(a) == 0 && countDuplicateSymmetric(b) == 0, "Metamorfik 37: Kırp sonrası yinelenen Simetri yok");
    check(a.geometricConstraints.size() == b.geometricConstraints.size(), "Metamorfik 37: A ve aynası aynı kısıt sayısı (" +
          std::to_string(a.geometricConstraints.size()) + " / " + std::to_string(b.geometricConstraints.size()) + ")");
}

// Tohum 21: yay üzerinde nokta denetimi (TrimTool::pointLiesOnShape) payı yalnız BİTİŞ tarafında tanıyordu. Yuvarlat'ın teğet
// noktası yayın başlangıcına düşünce Teğet ikonu gizleniyor, Kısıt Sil dokunuşu alttaki Çakışık'ı siliyordu (aynada Teğet'i).
static void test_meta_found_seed21_tangent_icon_at_arc_start() {
    printf("test_meta_found_seed21_tangent_icon_at_arc_start\n");
    ShapeBox a, b; meta21Scene(false, a); meta21Scene(true, b);
    check(a.geometricConstraints.size() == b.geometricConstraints.size() && a.coincidentGroups.size() == b.coincidentGroups.size(),
          "Metamorfik 21: Kısıt Sil A ve aynada aynı şeyi sildi (" + std::to_string(a.geometricConstraints.size()) + "/" +
          std::to_string(b.geometricConstraints.size()) + " kısıt, " + std::to_string(a.coincidentGroups.size()) + "/" +
          std::to_string(b.coincidentGroups.size()) + " grup)");
    // Doğrudan: yayın başlangıcının yuvarlama kadar gerisindeki nokta yayın üstündedir (iki uç simetrik).
    ShapeBox box;
    Arc* arc = box.create_arc(0, 0, 10, 0, 0, 10, 2.0f, 1, 1, 1);   // 0° → 90°
    const double e = 1e-9;
    check(TrimTool::pointLiesOnShape(arc, 10 * std::cos(-e), 10 * std::sin(-e), 0.5) &&
          TrimTool::pointLiesOnShape(arc, 10 * std::cos(M_PI / 2 + e), 10 * std::sin(M_PI / 2 + e), 0.5),
          "Yay üstünde nokta: başlangıcın da bitişin de hemen ötesi yayın üstünde sayılır");
}

// Tohum 4: Aynala kopyası dikdörtgenin köşesi 130 birim öteki Yuvarlat yayının merkezine Çakışık — A'da kabul, aynada bütün
// denemeler "çelişiyor". Artık denemeler düşerse noktanın çakışıklık kümesi hedefe rijit ötelenip çözülür (addCoincident).
static void test_meta_found_seed4_far_coincident_cluster_shift() {
    printf("test_meta_found_seed4_far_coincident_cluster_shift\n");
    for (const char* tag : {"A", "B"}) {
        std::ifstream in(std::string("data/meta_seed4_far_coincident_") + tag + ".json");
        if (!in) { check(false, "Metamorfik 4: sahne dosyası okunamadı (test dizininden koşun)"); return; }
        std::stringstream buf; buf << in.rdbuf();
        ShapeBox box; box.load(buf.str(), false);
        UiSession s(box, true); s.u.r.onSceneReplaced(); s.frame();
        const double sg = tag[0] == 'A' ? 1 : -1;
        Shape* ga = nullptr; ShapeType gt = NONE; Arc* arc = nullptr;
        for (Shape* sh : box.shapes) {
            if (auto* l = dynamic_cast<Line*>(sh)) {
                if (!ga && std::hypot(l->x1 - 16.9356, l->y1 - sg * -81.758) < 0.05) { ga = l; gt = START_POINT; }
                else if (!ga && std::hypot(l->x2 - 16.9356, l->y2 - sg * -81.758) < 0.05) { ga = l; gt = END_POINT; }
            }
            if (auto* x = dynamic_cast<Arc*>(sh)) if (std::hypot(x->getCenterX() - 3.5366, x->getCenterY() - sg * 50.879) < 0.05) arc = x;
        }
        if (!ga || !arc) { check(false, "Metamorfik 4: sahne beklenen biçimde değil"); return; }
        check(box.addCoincident(ga, gt, arc, CENTER_POINT_ARC), std::string("Metamorfik 4 ") + tag + ": uzak Çakışık kabul edildi");
        double gx, gy; box.getGripPosition(ga, gt, gx, gy);
        check(std::hypot(gx - arc->getCenterX(), gy - arc->getCenterY()) < 1e-7, std::string("Metamorfik 4 ") + tag + ": köşe yay merkezinde");
        s.sceneOk(std::string("Metamorfik 4 ") + tag);
    }
}


// Metamorfik tohum 12 (2026-11-29): dikeye yakın (−98.5°) bir Döndür kopyasına Yatay — 180°'ye 81.5° ya da 0°'ye 98.5° dönüş;
// bağlı yelpaze yapısı 100+ birim savruluyor ve A en yakın dalı, aynası uzak dalı seçiyordu. Artık bağlı çizgide büyük dönüş ≤ 15°'lik
// adımlarla (geçici doğrultu satırı) EN YAKIN yöne yapılır (GeometricConstraints approachAxisDirection). Sahneler: adımdan önceki A ve aynası B.
static void test_meta_found_seed12_horizontal_nearest_branch() {
    printf("test_meta_found_seed12_horizontal_nearest_branch\n");
    FuzzBudgetPin pin;   // adımlı yaklaşma süre bütçeli: ASan + yükte dolup eski yola düşüyordu
    for (const char* tag : {"A", "B"}) {
        std::ifstream in(std::string("data/meta_seed12_horizontal_far_") + tag + ".json");
        if (!in) { check(false, "Metamorfik 12: sahne dosyası okunamadı (test dizininden koşun)"); return; }
        std::stringstream buf; buf << in.rdbuf();
        ShapeBox box; box.load(buf.str(), false);
        UiSession s(box, true); s.u.symInput = true; s.u.r.onSceneReplaced(); s.frame();
        const double sg = tag[0] == 'A' ? 1 : -1;
        Line* l = box.shapes.size() > 2 ? dynamic_cast<Line*>(box.shapes[2]) : nullptr;
        if (!l) { check(false, "Metamorfik 12: sahne beklenen biçimde değil"); return; }
        // A çerçevesinde açı (B aynalı: x işareti çevrilir)
        auto angA = [&]() { return std::atan2(l->y2 - l->y1, sg * (l->x2 - l->x1)) * 180 / M_PI; };
        const double a0 = angA();
        s.setMode(7); s.tap(sg * -72.53901703185727, 39.050097125307964); fuzzCloseDialogs(s);
        const double a1 = angA();
        const double turned = std::fabs(std::remainder(a1 - a0, 360.0));
        char msg[160]; snprintf(msg, sizeof msg, "Metamorfik 12 %s: çizgi en yakın yataya döndü (%.2f° → %.2f°, dönüş %.2f°)", tag, a0, a1, turned);
        check(std::fabs(std::fabs(a1) - 180) < 1e-6 && turned < 90, msg);
        s.sceneOk(std::string("Metamorfik 12 ") + tag);
    }
}


// Yayın kendi açısı ARAYÜZDEN (Açı aracı → yay gövdesine tek dokunuş → diyalog): bitiş ucu tam kısıtlı bir çizginin ucuna
// Çakışık, başlangıç serbest → bitiş ve çizgi kıpırdamaz, başlangıç yeni açıya gider (kullanıcı kararı 2026-12-07).
static void test_ui_arc_self_angle_keeps_bound_end() {
    printf("test_ui_arc_self_angle_keeps_bound_end\n");
    ShapeBox box;
    Line* bar = box.create_line(-60, 0, -20, 0, 2.0f, 1, 1, 1);
    box.addFixedPoint(bar, START_POINT, -60, 0);
    box.addHorizontal(bar);
    box.addLength(bar, 40.0);
    // Merkez (10,0), r 30: başlangıç (10,30) = 90°, bitiş (−20,0) = 180° (çizginin ucu).
    Arc* arc = box.create_arc(10, 0, 10, 30, -20, 0, 2.0f, 1, 1, 1);
    box.linkCoincident(arc, END_POINT, bar, END_POINT);
    box.consumeConstraintWarning();
    box.pushState();
    UiSession s(box);
    const std::vector<double> bar0{bar->x1, bar->y1, bar->x2, bar->y2};
    double ex0, ey0; box.getGripPosition(arc, END_POINT, ex0, ey0);
    s.setMode(ANGLE);
    s.tap(10 + 30 * std::cos(0.75 * M_PI), 30 * std::sin(0.75 * M_PI));   // yay gövdesinin ortası (135°)
    check(s.dialogOpen() && approx(s.dialogDefault(), 90.0, 1e-6), "UI yay açısı: gövdeye tek dokunuş → diyalog mevcut 90° ile (" +
          std::to_string(s.dialogDefault()) + ")");
    s.answer(45);
    const std::string warn = s.warning();
    double ex, ey, sx, sy; box.getGripPosition(arc, END_POINT, ex, ey); box.getGripPosition(arc, START_POINT, sx, sy);
    double barMove = 0; const double barNow[4] = {bar->x1, bar->y1, bar->x2, bar->y2};
    for (int i = 0; i < 4; ++i) barMove = std::max(barMove, std::fabs(barNow[i] - bar0[i]));
    const double wantA = M_PI - M_PI / 4;   // bitiş 180° − 45°
    printf("  [ÖLÇÜM] süpürme %.12f°, bitiş kayması %.3g, çizgi kayması %.3g, başlangıç (%.9f, %.9f) beklenen (%.9f, %.9f)%s%s\n",
           arc->getSweepAngle() * 180 / M_PI, std::hypot(ex - ex0, ey - ey0), barMove, sx, sy,
           arc->getCenterX() + arc->getRadius() * std::cos(wantA), arc->getCenterY() + arc->getRadius() * std::sin(wantA),
           warn.empty() ? "" : ", uyarı: ", warn.c_str());
    check(warn.empty() && std::fabs(arc->getSweepAngle() * 180 / M_PI - 45.0) < 1e-9, "UI yay açısı: 45° uyarısız uygulandı");
    check(std::hypot(ex - ex0, ey - ey0) < 1e-9 && barMove < 1e-9, "UI yay açısı: bağlı bitiş ucu ve çizgi KIPIRDAMAZ");
    check(std::hypot(sx - (arc->getCenterX() + arc->getRadius() * std::cos(wantA)),
                     sy - (arc->getCenterY() + arc->getRadius() * std::sin(wantA))) < 1e-9 &&
          std::hypot(arc->getCenterX() - 10, arc->getCenterY()) < 1e-9 && std::fabs(arc->getRadius() - 30) < 1e-9,
          "UI yay açısı: serbest başlangıç ucu yeni açıda (135°), merkez ve yarıçap yerinde");
    s.sceneOk("UI yay açısı (bağlı bitiş)");
}

// Kenar cetveli (2026-12-15): getRulerView'in verdiği ölçek ve orijin, dokunuşun düştüğü dünya noktasıyla aynı olmalı
// (cetvelin okuduğu = çizilen). Yakınlaştırılmış, orijini ortada olmayan görünümde denenir.
static void test_ruler_view_matches_touch_mapping() {
    std::printf("test_ruler_view_matches_touch_mapping\n");
    ShapeBox box; UiSession s(box);
    double v[5];
    check(s.u.r.getRulerView(v) && v[4] == 1.0, "Yeni cizim: ilk gorunum (eksen adlari gorunur)");
    check(s.u.r.getRulerView(v) && std::fabs(v[0] - 5.4) < 1e-6 && std::fabs(v[1] - 540) < 1e-6 && std::fabs(v[2] - 1000) < 1e-6,
          "varsayilan gorunum: 5.4 px/birim, orijin ekran ortasinda");
    check(v[3] == SnapManager::computeGridSpacing(1.0), "rakamli aralik izgara araligiyla ayni");
    s.u.r.handleZoom(200.f, 300.f, 2.5f); s.frame();
    check(s.u.r.getRulerView(v) && std::fabs(v[0] - 13.5) < 1e-4, "2.5 kat yakinlasinca olcek 13.5 px/birim");
    check(v[4] == 0.0, "Yakinlastirinca ilk gorunum degil (eksen adlari gizlenir)");
    s.setMode(DRAW); s.u.r.setDrawShape(SHAPE_LINE); s.frame();
    const float px[2] = {310.f, 820.f}, py[2] = {450.f, 1370.f};
    s.u.r.handleTouch(ACTION_DOWN, px[0], py[0]); s.frame();
    s.u.r.handleTouch(ACTION_MOVE, px[1], py[1]); s.frame();
    s.u.r.handleTouch(ACTION_UP,   px[1], py[1]); s.frame();
    Line* l = dynamic_cast<Line*>(s.lastShape());
    check(l != nullptr, "cizgi cizildi");
    if (!l) return;
    auto near = [&](double wx, double wy, int i) {
        return std::fabs(v[1] + wx * v[0] - px[i]) < 0.01 && std::fabs(v[2] - wy * v[0] - py[i]) < 0.01;
    };
    check(near(l->x1, l->y1, 0) && near(l->x2, l->y2, 1), "cetvelin gosterdigi yer = dokunulan piksel (0.01 px)");
}

// Alttan açılan kısıt listesi (2026-12-19): çizim panelin üstünde ortalanır, panel kapanınca görünüm eski yerine döner.
static void test_bottom_inset_shifts_view_and_restores() {
    printf("test_bottom_inset_shifts_view_and_restores\n");
    ShapeBox box; UiSession s(box);
    box.create_ring(10, 20, 30, 2.0f, 64, 1, 1, 1); box.pushState(); s.frame();
    GLESRenderer& r = s.u.r;
    double a[5], b[5], c[5];
    r.zoomToFit(); r.getRulerView(a);
    r.setBottomInset(600); r.getRulerView(b);
    check(std::fabs(b[2] - (a[2] - 300)) < 0.1 && std::fabs(b[1] - a[1]) < 0.1 && b[0] == a[0], "panel açılınca çizim yarı yükseklik yukarı kayar");
    r.handleZoom(500, 500, 2.0f); r.getRulerView(b);
    r.setBottomInset(250); r.setBottomInset(0); r.getRulerView(c);
    check(std::fabs(c[2] - (b[2] + 300)) < 0.1, "yakınlaştırıp boyutlandırdıktan sonra da kapanınca aynı piksel kadar döner");
    r.setBottomInset(600); r.zoomToFit(); r.getRulerView(b);
    double top = b[2] - 50 * b[0], bottom = b[2] + 10 * b[0];   // dairenin üstü y=50, altı y=-10
    float h; { double full[5]; r.setBottomInset(0); r.getRulerView(full); h = (float)(2 * full[2] - 40 * full[0]); }
    check(std::fabs((top + bottom) / 2 - (h - 600) / 2) < 0.2, "Ekrana Sığdır boş alanın ortasına yerleştirir");
    check(top > 0 && bottom < h - 600, "çizim panelin arkasında kalmaz");
    r.setBottomInset(NAN); r.setBottomInset(-5); r.setBottomInset(1e9f);
    check(r.getBottomInset() == 0, "geçersiz yükseklik yok sayılır");
}

// Kullanıcı bildirimi (2026-12-19, telefon): dört daire, eş yarıçap 1↔2, 1↔3, 2↔4. 1↔2 gizlenince ekranda bir şey
// değişmiyordu: iki simgesi de 1↔3 ve 2↔4'ün simgelerinin TAM altındaydı.
static void test_shared_shape_icons_do_not_overlap() {
    printf("test_shared_shape_icons_do_not_overlap\n");
    using P = std::pair<float, float>;
    auto anchors = [](ShapeBox& b, float zoom) {
        DimensionLabelLayout::layout(&b, zoom);
        std::vector<std::vector<P>> out;
        for (const auto& gc : b.geometricConstraints) {
            std::vector<P> v;
            for (int side = 0; side < 2; ++side) { float x, y; if (ConstraintHitTester::constraintIconAnchor(gc, side, zoom, x, y)) v.push_back({x, y}); }
            out.push_back(v);
        }
        return out;
    };
    auto minGap = [](const std::vector<std::vector<P>>& a) {   // FARKLI kısıtların simgeleri arası en küçük uzaklık
        float m = 1e9f;
        for (size_t i = 0; i < a.size(); ++i) for (size_t j = i + 1; j < a.size(); ++j)
            for (auto& p : a[i]) for (auto& q : a[j]) m = std::min(m, std::hypot(p.first - q.first, p.second - q.second));
        return m;
    };
    {
        ShapeBox box; UiSession s(box);
        Ring* r[4];
        for (int k = 0; k < 4; ++k) r[k] = box.create_ring(k % 2 ? 60 : -60, k < 2 ? 60 : -60, 20 + k, 2.0f, 64, 1, 1, 1);
        check(box.addRadius(r[0], 20) && box.addEqualRadius(r[0], r[1]) && box.addEqualRadius(r[0], r[2]) && box.addEqualRadius(r[1], r[3]), "kurulum");
        for (float zoom : {0.5f, 1.0f, 10.0f}) {
            auto a = anchors(box, zoom);
            a.erase(a.begin());   // yarıçap ölçüsü simge değil
            check(minGap(a) >= 6.0f / zoom, "eş yarıçap simgeleri üst üste binmez");
        }
        const auto before = anchors(box, 1.0f);
        box.geometricConstraints[1].hidden = true;
        check(anchors(box, 1.0f) == before, "birini gizlemek ötekilerin yerini değiştirmez");
        box.geometricConstraints[1].hidden = false;
        // Kısıtlama Sil: ikinci simgeye dokunmak O kısıtı siler (1↔3, ilk daire üzerindeki ikinci simge).
        const P t = before[2][0];
        s.setMode(DELETE_CONSTRAINT); s.tap(t.first, t.second);
        int left13 = 0; for (auto& gc : box.geometricConstraints) if (gc.shape == r[0] && gc.shapeB == r[2]) ++left13;
        check(left13 == 0 && box.geometricConstraints.size() == 3, "simgeye dokunmak yalnız o kısıtı siler");
    }
    {
        ShapeBox box;
        Line* l[3]; for (int k = 0; k < 3; ++k) l[k] = box.create_line(-40, 30.0 * k, 40, 30.0 * k + k, 2.0f, 1, 1, 1);
        check(box.addParallel(l[0], l[1]) && box.addEqualLength(l[0], l[1]) && box.addEqualLength(l[0], l[2]), "çizgi kurulumu");
        check(minGap(anchors(box, 1.0f)) >= 6.0f, "paralel ve eş uzunluk simgeleri üst üste binmez");
        Ring* c[3]; for (int k = 0; k < 3; ++k) c[k] = box.create_ring(200 + k, 200, 10 + 10 * k, 2.0f, 64, 1, 1, 1);
        check(box.addConcentric(c[0], c[1]) && box.addConcentric(c[1], c[2]), "eş merkez kurulumu");
        check(minGap(anchors(box, 1.0f)) >= 6.0f, "eş merkezli simgeleri üst üste binmez");
    }
}

// Açı her yerde AYNI sayı (kullanıcı 2026-12-20: "30 derece yaptım, kısıt listesinde 330 görüyorum"): tuval etiketi, düzenleme
// penceresi ve kısıt listesi kısa açıyı gösterir; seçim sırası ve uç yönü sonucu değiştirmez. Saklanan değer 330 olabilir.
static const GeometricConstraint* onlyAngle(const ShapeBox& box) {
    const GeometricConstraint* g = nullptr;
    for (const auto& gc : box.geometricConstraints) if (gc.type == GC_ANGLE) { if (g) return nullptr; g = &gc; }
    return g;
}
static bool editOnlyAngle(UiSession& s, double v, bool useDefault) {
    const GeometricConstraint* g = onlyAngle(s.box);
    if (!g) return false;
    s.exitToSelect();
    s.u.r.beginDimensionEdit((int)(g - s.box.geometricConstraints.data())); s.frame();
    return s.answer(useDefault ? s.dialogDefault() : v);
}
static void test_angle_shown_same_everywhere_line_line() {
    printf("test_angle_shown_same_everywhere_line_line\n");
    for (int variant = 0; variant < 8; ++variant) {
        ShapeBox box; UiSession s(box);
        const double ex = 80 * std::cos(0.7), ey = 80 * std::sin(0.7);
        (variant & 1) ? box.create_line(90, 0, 0, 0, 2, 1, 1, 1) : box.create_line(0, 0, 90, 0, 2, 1, 1, 1);
        (variant & 2) ? box.create_line(ex, ey, 0, 0, 2, 1, 1, 1) : box.create_line(0, 0, ex, ey, 2, 1, 1, 1);
        s.setMode(ANGLE);
        if (variant & 4) { s.tap(ex / 2, ey / 2); s.tap(60, 0); } else { s.tap(60, 0); s.tap(ex / 2, ey / 2); }
        check(s.answer(30.0), "Açı penceresi açılmalı");
        const GeometricConstraint* g = onlyAngle(box);
        check(g != nullptr, "Açı eklenmeli"); if (!g) continue;
        const double stored = g->value;
        const std::string list = ConstraintList::describe(&box);
        check(list.find("Açı 30°") != std::string::npos && list.find("330") == std::string::npos, "Kısıt listesi 30° yazmalı: " + list);
        check(ConstraintHitTester::angleDisplayValueDeg(*g) == 30.0, "Tuval ve pencere değeri tam 30 olmalı");
        std::vector<double> before, after;
        auto coords = [&](std::vector<double>& out) { for (Shape* sh : box.shapes) if (auto* l = dynamic_cast<Line*>(sh)) out.insert(out.end(), {l->x1, l->y1, l->x2, l->y2}); };
        coords(before);
        check(editOnlyAngle(s, 0, true), "Değiştirmeden Uygula");
        coords(after);
        double moved = 0; for (size_t i = 0; i < before.size(); ++i) moved = std::max(moved, std::fabs(after[i] - before[i]));
        check(moved < 1e-9, "Değiştirmeden Uygula sahneyi oynatmamalı");
        g = onlyAngle(box); check(g && std::fabs(g->value - stored) < 1e-9, "Saklanan değer aynı kalmalı");
    }
}

// Çizgi-eksen: pencere kısa açıyla açılır; değiştirmeden Uygula çizgiyi eksenin öbür yanına AYNALAMAMALI (330 → 30 oluyordu).
// 180'e kadar yazılan değer çizginin bulunduğu yanda kalır, 180'den büyük yazılan yönlü açıdır (saat 3 = 0, saat 12 = 90).
static void test_axis_angle_edit_keeps_line_side() {
    printf("test_axis_angle_edit_keeps_line_side\n");
    const double D2R = M_PI / 180.0;
    for (int ax = 0; ax < 2; ++ax) for (int pinned = 0; pinned < 2; ++pinned) for (double dir : {25.0, 155.0, 205.0, 335.0}) {
        const double base = ax ? 90.0 : 0.0;
        const bool below = dir > 180.0;
        ShapeBox box; UiSession s(box);
        Line* l = box.create_line(0, 0, 80 * std::cos((base + dir) * D2R), 80 * std::sin((base + dir) * D2R), 2, 1, 1, 1);
        if (pinned) box.addFixedPoint(l, START_POINT, 0, 0);
        auto relDir = [&] { return std::atan2(l->y2 - l->y1, l->x2 - l->x1) / D2R - base; };
        auto expectDir = [&](double shown, const std::string& what) {
            const double want = below ? 360.0 - shown : shown;
            check(std::fabs(std::remainder(relDir() - want, 360.0)) < 1e-6, what + ": çizgi kendi yanında kalmalı");
            const GeometricConstraint* g = onlyAngle(box);
            check(g && std::fabs(ConstraintHitTester::angleDisplayValueDeg(*g) - shown) < 1e-10, what + ": gösterilen açı girilen sayı olmalı");
        };
        s.setMode(ANGLE); s.tap(l->x2 / 2, l->y2 / 2); if (ax) s.tap(0, 70); else s.tap(70, 0);
        check(s.dialogOpen() && std::fabs(s.dialogDefault() - 25.0) < 1e-4, "Yeni açı penceresi eksenle dar açıyı önermeli");
        const double first = (dir > 90 && dir < 270) ? 150.0 : 30.0;
        check(s.answer(first), "Açı uygulanmalı"); expectDir(first, "Yeni açı");
        check(editOnlyAngle(s, 0, true), "Değiştirmeden Uygula"); expectDir(first, "Değiştirmeden Uygula");
        const std::string list = ConstraintList::describe(&box);
        check(list.find(first == 30.0 ? "Açı 30°" : "Açı 150°") != std::string::npos, "Liste aynı sayıyı yazmalı: " + list);
        check(editOnlyAngle(s, 40.123456789, false), "40.123456789 yaz"); expectDir(40.123456789, "Düzenleme");
        // Düzenleme ölçünün yönünü korur; 180'i geçince çizgi aynı yönde dönmeye devam eder, yazılan sayı görünür.
        for (double v : {170.0, 180.0, 185.0, 200.0, 330.0, 180.0, 30.0}) {
            check(editOnlyAngle(s, v, false) && std::fabs(ConstraintHitTester::angleDisplayValueDeg(*onlyAngle(box)) - v) < 1e-9, "Eksen: yazılan sayı görünmeli");
            const double want = below ? -v : v;
            check(std::fabs(std::remainder(relDir() - want, 360.0)) < 1e-5, "Eksen: yön korunmalı " + std::to_string(v) + " → " + std::to_string(relDir()));
            float vx, vy, from, sweep;
            check(ConstraintHitTester::constraintAngleWedge(*onlyAngle(box), vx, vy, from, sweep) && std::fabs(std::fabs(sweep) / D2R - v) < 0.01 &&
                  std::hypot(vx, vy) < 100, "Eksen: yay 180'de de çizilmeli");
            check(editOnlyAngle(s, 0, true) && std::fabs(std::remainder(relDir() - want, 360.0)) < 1e-5, "Eksen: değiştirmeden Uygula yerinde kalır");
        }
    }
}

// KULLANICI 2026-12-20 (emülatör): iki çizgide 175 yazdı 5 göründü, sonra 85 yazdı 95 göründü. Uçlar birleşik değil (≈ 0.01
// boşluk); yan her seferinde geometriden tahmin ediliyordu. Kural: ne yazıldıysa etiket, yay, pencere ve liste ONU gösterir;
// kaydet/yükle ve geri al/ileri al sonrası da.
static void test_angle_typed_value_is_the_shown_value() {
    printf("test_angle_typed_value_is_the_shown_value\n");
    const double seq[] = {30, 175, 85, 120, 90, 60, 179.5, 5, 95, 90, 100, 185, 150, 330, 40.123456789, 270, 45};
    const double R2D = 180.0 / M_PI;
    for (int scene = 0; scene < 5; ++scene) for (int order = 0; order < 2; ++order) {
        ShapeBox box; UiSession s(box);
        Line *a = nullptr, *b = nullptr; bool corner = false;
        switch (scene) {
            case 0: a = box.create_line(-62.96295928955078, 115.64814758300781, 57.40740203857422, 115.64814758300781, 2, 1, 1, 1);   // kullanıcının çizgileri
                    b = box.create_line(-62.963197906479174, 115.64687551475666, 34.92745853661205, 59.12967866615104, 2, 1, 1, 1); corner = true; break;
            case 1: a = box.create_line(80, 0, 0, 0, 2, 1, 1, 1); b = box.create_line(0, 0, 60, 45, 2, 1, 1, 1); corner = true; break;       // tam köşe
            case 2: a = box.create_line(-60, 0, 60, 0, 2, 1, 1, 1); b = box.create_line(-45, -30, 50, 33, 2, 1, 1, 1); break;                  // X kesişme
            case 3: a = box.create_line(-60, 0, 60, 0, 2, 1, 1, 1); b = box.create_line(10, 20, 50, 60, 2, 1, 1, 1); break;                    // dokunmayan
            default: a = box.create_line(0, 0, 80, 0, 2, 1, 1, 1); b = box.create_line(60, -40, 0, 0, 2, 1, 1, 1); corner = true; break;      // uçlar ters sırada
        }
        Line* first = order ? b : a; Line* second = order ? a : b;
        for (double v : seq) {
            const std::string tag = "sahne " + std::to_string(scene) + " sıra " + std::to_string(order) + " yazılan " + std::to_string(v);
            if (!onlyAngle(box)) {
                s.setMode(ANGLE);
                auto tapOn = [&](Line* l, double t) { s.tap(l->x1 + (l->x2 - l->x1) * t, l->y1 + (l->y2 - l->y1) * t); };
                tapOn(first, 0.8); tapOn(second, 0.7);
                check(s.answer(v), tag + ": yeni açı");
            } else check(editOnlyAngle(s, v, false), tag + ": düzenleme");
            auto verify = [&](const std::string& when) {
                const GeometricConstraint* g = onlyAngle(box);
                check(g != nullptr, tag + when + ": açı durmalı"); if (!g) return;
                check(std::fabs(ConstraintHitTester::angleDisplayValueDeg(*g) - v) < 1e-9, tag + when + ": gösterilen " + std::to_string(ConstraintHitTester::angleDisplayValueDeg(*g)));
                float vx, vy, from, sweep;
                check(ConstraintHitTester::constraintAngleWedge(*g, vx, vy, from, sweep) && std::fabs(std::fabs(sweep) * R2D - v) < 0.01, tag + when + ": çizilen yay yazılan açı olmalı");
            };
            verify("");
            auto* la = dynamic_cast<Line*>(box.shapes[0]); auto* lb = dynamic_cast<Line*>(box.shapes[1]);
            if (corner) {   // köşede görünen açı = çizgi gövdeleri arasındaki açı (bütünleri değil)
                const double real = AngleConstraint::currentLineLineAngleDeg(la, lb);
                check(std::fabs(real - (v > 180 ? 360 - v : v)) < 1e-4, tag + ": köşenin gerçek açısı " + std::to_string(real));
            }
            check(editOnlyAngle(s, 0, true), tag + ": değiştirmeden Uygula"); verify(" (değiştirmeden Uygula)");
            const std::string saved = box.save(); check(box.load(saved), "yükleme"); s.frame(); verify(" (kaydet/yükle)");
            check(box.save() == saved, tag + ": kaydet/yükle aynı kalmalı");
        }
        // Geri al / ileri al yanı da taşır.
        s.exitToSelect();
        check(editOnlyAngle(s, 175.0, false) && editOnlyAngle(s, 85.0, false), "175 sonra 85");
        box.undo(); s.frame(); check(onlyAngle(box) && std::fabs(ConstraintHitTester::angleDisplayValueDeg(*onlyAngle(box)) - 175.0) < 1e-9, "Geri al → 175");
        box.redo(); s.frame(); check(onlyAngle(box) && std::fabs(ConstraintHitTester::angleDisplayValueDeg(*onlyAngle(box)) - 85.0) < 1e-9, "İleri al → 85");
    }
}

// KULLANICI 2026-12-20: X ekseninin üstünde sola yatık çizgiye 50 yazınca çizgi sağa devrildi (açı hep eksenin artı ucundan
// ölçülüyordu). YENİ ölçü çizgiyi en az döndüren yana uygulanır; düzenleme görünen yanda kalır. Dokunmayan iki çizgide de aynı.
static void test_new_angle_turns_line_the_least() {
    printf("test_new_angle_turns_line_the_least\n");
    const double D2R = M_PI / 180.0;
    for (int ax = 0; ax < 2; ++ax) for (int rev = 0; rev < 2; ++rev) for (double dir : {20.0, 60.0, 100.0, 130.0, 160.0, 200.0, 250.0, 290.0, 340.0})
        for (double typed : {10.0, 50.0, 85.0, 90.0, 95.0, 130.0, 170.0}) {
            const double base = ax ? 90.0 : 0.0, th = (base + dir) * D2R;
            // Yakın uç eksenden 1 birim uzakta (eksene değmiyor).
            const double nx = ax ? (dir < 180 ? -1.0 : 1.0) : 0.0, ny = ax ? 0.0 : (dir < 180 ? 1.0 : -1.0);
            const double fx = nx + 70 * std::cos(th), fy = ny + 70 * std::sin(th);
            ShapeBox box; UiSession s(box);
            Line* l = rev ? box.create_line(fx, fy, nx, ny, 2, 1, 1, 1) : box.create_line(nx, ny, fx, fy, 2, 1, 1, 1);
            const std::string tag = std::string(ax ? "Y" : "X") + " yön " + std::to_string(dir) + " yazılan " + std::to_string(typed) + (rev ? " ters" : "");
            s.setMode(ANGLE); s.tap((nx + fx) / 2, (ny + fy) / 2);
            // Eksende çizgiden uzak bir noktaya dokun.
            const double away = std::cos(dir * D2R) > 0 ? -70.0 : 70.0;
            if (ax) s.tap(0, away); else s.tap(away, 0);
            const double shortDir = dir > 180 ? 360 - dir : dir;
            check(s.dialogOpen() && std::fabs(s.dialogDefault() - std::min(shortDir, 180 - shortDir)) < 1e-4, tag + ": öneri dar açı");
            check(s.answer(typed), tag + ": uygulanmalı");
            auto turn = [&] { double d = std::atan2(l->y2 - l->y1, l->x2 - l->x1) / D2R - base - dir - (rev ? 180.0 : 0.0); return std::fabs(std::remainder(d, 360.0)); };
            const double least = std::min(std::fabs(typed - shortDir), std::fabs(180 - typed - shortDir));
            check(std::fabs(turn() - least) < 1e-4, tag + ": en az dönüş " + std::to_string(least) + " yerine " + std::to_string(turn()));
            auto shown = [&](double v, const char* when) {
                const GeometricConstraint* g = onlyAngle(box); float vx, vy, from, sweep;
                check(g && std::fabs(ConstraintHitTester::angleDisplayValueDeg(*g) - v) < 1e-9 &&
                      ConstraintHitTester::constraintAngleWedge(*g, vx, vy, from, sweep) && std::fabs(std::fabs(sweep) / D2R - v) < 0.01, tag + when + ": etiket ve yay yazılan sayı olmalı");
                // Yayın bir ucu eksende, öbürü çizginin doğrultusunda.
                if (g && ConstraintHitTester::constraintAngleWedge(*g, vx, vy, from, sweep)) {
                    const double line = std::atan2(l->y2 - l->y1, l->x2 - l->x1) / D2R;
                    check(std::fabs(std::remainder(from / D2R - base, 180.0)) < 0.01 && std::fabs(std::remainder((from + sweep) / D2R - line, 180.0)) < 0.01, tag + when + ": yay eksenle çizgi arasında");
                }
            };
            shown(typed, "");
            const double before = turn();
            check(editOnlyAngle(s, 0, true) && std::fabs(turn() - before) < 1e-6, tag + ": değiştirmeden Uygula yerinde"); shown(typed, " (Uygula)");
            const double wider = typed < 90 ? typed + 5 : typed - 5;   // düzenleme: aynı yan, tam 5° döner
            const double a0 = std::atan2(l->y2 - l->y1, l->x2 - l->x1) / D2R;
            check(editOnlyAngle(s, wider, false), tag + ": düzenleme"); shown(wider, " (düzenleme)");
            check(std::fabs(std::fabs(std::remainder(std::atan2(l->y2 - l->y1, l->x2 - l->x1) / D2R - a0, 360.0)) - 5.0) < 1e-4, tag + ": düzenleme 5° döndürmeli");
        }
    // Birbirine dokunmayan iki çizgi: 40° dar açı varken 130 yazınca 90° değil 10° dönmeli.
    for (int order = 0; order < 2; ++order) {
        ShapeBox box; UiSession s(box);
        Line* a = box.create_line(-60, 0, 60, 0, 2, 1, 1, 1);
        Line* b = box.create_line(0, 20, 50 * std::cos(40 * D2R), 20 + 50 * std::sin(40 * D2R), 2, 1, 1, 1);
        Line* f = order ? b : a; Line* g2 = order ? a : b;
        s.setMode(ANGLE); s.tap((f->x1 + f->x2 * 3) / 4, (f->y1 + f->y2 * 3) / 4); s.tap((g2->x1 + g2->x2 * 3) / 4, (g2->y1 + g2->y2 * 3) / 4);
        check(s.answer(130.0), "Dokunmayan çizgiler: 130");
        const double rel = std::remainder((std::atan2(b->y2 - b->y1, b->x2 - b->x1) - std::atan2(a->y2 - a->y1, a->x2 - a->x1)) / D2R, 360.0);
        check(std::fabs(rel - 50.0) < 1e-4 && std::fabs(ConstraintHitTester::angleDisplayValueDeg(*onlyAngle(box)) - 130.0) < 1e-9, "Dokunmayan çizgiler az dönmeli, 130 görünmeli: " + std::to_string(rel));
    }
}

// Dokunmayan iki çizgide 40° → 50° yazınca bir çizgi 120'den 573 birime uzayıp dikiliyordu: açının ölçüldüğü "yakın uç" çizgi
// dönerken çözüm içinde değişiyordu. Ölçülen uçlar kısıtta saklanır (GeometricConstraint::angleEnds).
static void test_detached_lines_angle_keeps_measured_ends() {
    printf("test_detached_lines_angle_keeps_measured_ends\n");
    const double D2R = M_PI / 180.0;
    for (int rev = 0; rev < 4; ++rev) for (int order = 0; order < 2; ++order) {
        ShapeBox box; UiSession s(box);
        const double bx = 50 * std::cos(40 * D2R), by = 20 + 50 * std::sin(40 * D2R);
        Line* a = (rev & 1) ? box.create_line(60, 0, -60, 0, 2, 1, 1, 1) : box.create_line(-60, 0, 60, 0, 2, 1, 1, 1);
        Line* b = (rev & 2) ? box.create_line(bx, by, 0, 20, 2, 1, 1, 1) : box.create_line(0, 20, bx, by, 2, 1, 1, 1);
        check(box.addAngleFromUser(order ? b : a, order ? a : b, CMC_GRIP, 40.0), "40 verilmeli");
        auto dirOf = [&](Line* l) { return std::atan2(l->y2 - l->y1, l->x2 - l->x1) / D2R; };
        auto lenOf = [&](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
        double prev = 40.0;
        for (double v : {50.0, 75.0, 100.0, 140.0, 100.0, 60.0, 20.0, 45.0}) {
            const double da = dirOf(a), db = dirOf(b);
            const std::string tag = "yön " + std::to_string(rev) + " sıra " + std::to_string(order) + " yazılan " + std::to_string(v);
            check(editOnlyAngle(s, v, false), tag + ": düzenleme");
            check(std::fabs(ConstraintHitTester::angleDisplayValueDeg(*onlyAngle(box)) - v) < 1e-9, tag + ": yazılan görünmeli");
            const double turned = std::fabs(std::remainder(dirOf(a) - da, 360.0)) + std::fabs(std::remainder(dirOf(b) - db, 360.0));
            check(std::fabs(turned - std::fabs(v - prev)) < 1e-3, tag + ": toplam dönüş yalnız fark kadar olmalı, " + std::to_string(turned));
            check(std::fabs(lenOf(a) - 120.0) < 1.0 && std::fabs(lenOf(b) - 50.0) < 1.0, tag + ": boylar korunmalı " + std::to_string(lenOf(a)) + " / " + std::to_string(lenOf(b)));
            prev = v;
        }
        check(s.sceneOk("dokunmayan çizgiler"), "Sahne tutarlı, kaydet/yükle ve geri al sağlam");
    }
}

// KULLANICI 2026-12-20: iki çizgide tam 180 yazınca ölçü ekrandan kayboluyor, 185'te çizgi dönmeye devam etmeyip yay öbür yana
// geçiyordu. İkinci çizgi 180'in üzerinden aynı yönde dönmeye devam eder; ilk seçilen yerinde durur.
static void test_angle_continues_past_180() {
    printf("test_angle_continues_past_180\n");
    const double D2R = M_PI / 180.0;
    for (int joined = 0; joined < 2; ++joined) for (int rev = 0; rev < 4; ++rev) for (int cw = 0; cw < 2; ++cw) {
        ShapeBox box; UiSession s(box);
        const double gap = joined ? 0.0 : 0.005, d0 = (cw ? -100.0 : 100.0) * D2R, ex = 50 * std::cos(d0), ey = gap + 50 * std::sin(d0);
        Line* a = (rev & 1) ? box.create_line(70, 0, 0, 0, 2, 1, 1, 1) : box.create_line(0, 0, 70, 0, 2, 1, 1, 1);
        Line* b = (rev & 2) ? box.create_line(ex, ey, 0, gap, 2, 1, 1, 1) : box.create_line(0, gap, ex, ey, 2, 1, 1, 1);
        if (joined) check(box.linkCoincident(b, (rev & 2) ? END_POINT : START_POINT, a, (rev & 1) ? END_POINT : START_POINT), "Uçlar bağlanmalı");
        s.setMode(ANGLE); s.tap(50, 0); s.tap(ex * 0.7, ey * 0.7);
        check(s.answer(150.0), "Yeni açı 150");
        for (double v : {170.0, 180.0, 185.0, 200.0, 270.0, 330.0, 190.0, 180.0, 175.0, 100.0}) {
            const std::string tag = std::string(joined ? "bağlı" : "boşluklu") + " yön " + std::to_string(rev) + (cw ? " saat" : " ters") + " yazılan " + std::to_string(v);
            const double ax = a->x1, ay = a->y1, ax2 = a->x2, ay2 = a->y2;
            check(editOnlyAngle(s, v, false), tag + ": uygulanmalı");
            const double dir = std::atan2(b->y2 - b->y1, b->x2 - b->x1) / D2R + ((rev & 2) ? 180.0 : 0.0);
            check(std::fabs(std::remainder(dir - (cw ? -v : v), 360.0)) < 1e-4, tag + ": ikinci çizgi aynı yönde dönmeli, " + std::to_string(dir));
            check(std::hypot(a->x1 - ax, a->y1 - ay) + std::hypot(a->x2 - ax2, a->y2 - ay2) < 1e-4, tag + ": ilk çizgi yerinde durmalı");
            auto visible = [&](const std::string& when) {
                const GeometricConstraint* g = onlyAngle(box); float vx, vy, from, sweep, lx, ly;
                check(g && std::fabs(ConstraintHitTester::angleDisplayValueDeg(*g) - v) < 1e-9, tag + when + ": yazılan görünmeli");
                check(g && ConstraintHitTester::constraintAngleWedge(*g, vx, vy, from, sweep) && std::hypot(vx, vy) < 0.1 &&
                      std::fabs(sweep / D2R - (cw ? -v : v)) < 0.01 && std::fabs(std::remainder(from / D2R, 360.0)) < 0.1, tag + when + ": yay köşede, aynı yönde çizilmeli");
                check(g && ConstraintHitTester::dimensionLabelAnchor(*g, 5.4f, lx, ly) && std::hypot(lx, ly) < 40, tag + when + ": etiket görünmeli");
            };
            visible("");
            const std::string saved = box.save(); check(box.load(saved) && box.save() == saved, tag + ": kaydet/yükle"); s.frame();
            a = dynamic_cast<Line*>(box.shapes[0]); b = dynamic_cast<Line*>(box.shapes[1]);
            visible(" (yükleme)");
        }
    }
}

static const char* const kArcBetweenTwoLines = R"JS({"coincident":[{"members":[{"index":1,"type":"END_POINT"},{"index":2,"type":"END_POINT"}],"pin":"GRIP","rootSide":-1},{"members":[{"index":0,"type":"END_POINT"},{"index":2,"type":"START_POINT"}],"pin":"GRIP","rootSide":-1},{"members":[{"index":2,"type":"CENTER_POINT_ARC"}],"pin":"ORIGIN"}],"geometric":[{"axisRef":"AXIS_Y","gripA":"START_POINT","gripB":"START_POINT","index":0,"indexB":1,"type":"symmetric"},{"axisRef":"AXIS_Y","gripA":"END_POINT","gripB":"END_POINT","index":0,"indexB":1,"type":"symmetric"},{"axisRef":"GRIP","index":0,"indexB":1,"type":"angle","value":330.0},{"index":1,"type":"length","value":118.0},{"index":1,"indexB":0,"type":"equal_length"},{"axisRef":"GRIP","gripA":"START_POINT","gripB":"START_POINT","index":0,"indexB":1,"sideSign":-1.0,"type":"distance_h","value":90.0}],"intersections":[],"shapes":[{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-45.0,"x2":-14.459352677902514,"y1":99.58396533489143,"y2":-14.395282167218618},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":44.99999999999999,"x2":14.459352677902515,"y1":99.58396533489143,"y2":-14.395282167218614},{"b":0.699999988079071,"cx":-1.6008922703106276e-18,"cy":2.796419770054757e-23,"ex":14.459352677902517,"ey":-14.395282167218616,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":-14.459352677902515,"sy":-14.395282167218618,"thickness":1.0,"type":"Arc"}]})JS";

// KULLANICI 2026-12-20 (telefondaki çizim): yayın merkezi orijinde, uçları iki simetrik çizgiye bağlı; boy 118, açı 30, ağız 90.
// Yarıçap ölçüsü yok → 1 serbestlik (çizgiler yukarı / aşağı kayar, yarıçap ve süpürme birlikte değişir). Çizim doğru olarak gri
// ama HİÇBİR yerinden sürüklenemiyordu: sürükleme yay süpürmesini donuk tutuyordu (Shape::dragFreesArcSweeps).
static void test_arc_sweep_is_the_only_freedom_drags() {
    printf("test_arc_sweep_is_the_only_freedom_drags\n");
    const std::string js = kArcBetweenTwoLines;
    // Tutulan yer (0 yay gövdesi, 1/2 çizgi gövdesi, 3/4 üst uç, 5/6 köşe) × yön.
    for (int where = 0; where < 7; ++where) for (double dy : {12.0, -12.0}) {
        ShapeBox box; check(box.load(js, true), "Sahne yüklenmeli"); UiSession s(box); s.frame();
        auto* a = dynamic_cast<Line*>(box.shapes[0]); auto* b = dynamic_cast<Line*>(box.shapes[1]); auto* arc = dynamic_cast<Arc*>(box.shapes[2]);
        check(!a->isFullyConstrained && !b->isFullyConstrained && !arc->isFullyConstrained, "1 serbestlik: yeşil olmamalı");
        Line* l = (where % 2) ? a : b;
        const double y0 = b->y2, r0 = arc->getRadius();
        double gx = 0, gy = -r0;
        if (where == 1 || where == 2) { gx = (l->x1 + l->x2) / 2; gy = (l->y1 + l->y2) / 2; }
        if (where == 3 || where == 4) { gx = l->x1; gy = l->y1; }
        if (where == 5 || where == 6) { gx = l->x2; gy = l->y2; }
        const std::string tag = "yer " + std::to_string(where) + " dy " + std::to_string(dy);
        s.setMode(SELECT); s.drag(gx, gy, gx, gy + dy, 12);
        if (where == 0) check(std::fabs(arc->getRadius() - (r0 - dy)) < 1e-2 || r0 - dy < 14.46, tag + ": yarıçap parmağı izlemeli, " + std::to_string(arc->getRadius()));
        else check(std::fabs(b->y2 - y0 - dy) < 1e-2, tag + ": şekil parmakla kaymalı, " + std::to_string(b->y2 - y0));
        check(std::fabs(b->y2 - y0) > 1.0, tag + ": kıpırdamalı");
        check(std::fabs(std::hypot(b->x2 - b->x1, b->y2 - b->y1) - 118) < 1e-6 && std::fabs(b->x1 - a->x1 - 90) < 1e-6 && std::hypot(arc->getCenterX(), arc->getCenterY()) < 1e-6 &&
              std::fabs(std::hypot(b->x2, b->y2) - arc->getRadius()) < 1e-6, tag + ": ölçüler ve bağlar korunmalı");
        check(box.consumeConstraintWarning().empty() && s.sceneOk(tag), tag + ": uyarı yok, sahne tutarlı");
    }
    // Yarıçap ölçüsü verilince çizim tamamen yeşil olur ve sürüklenemez.
    ShapeBox box; check(box.load(js, true), "Sahne yüklenmeli"); UiSession s(box); s.frame();
    s.setMode(RADIUS); s.tap(0, -dynamic_cast<Arc*>(box.shapes[2])->getRadius());
    check(s.answer(20.0), "Yarıçap 20 uygulanmalı");
    auto* b = dynamic_cast<Line*>(box.shapes[1]);
    for (Shape* sh : box.shapes) check(sh->isFullyConstrained, "Yarıçapla birlikte hepsi yeşil olmalı");
    check(std::fabs(std::hypot(b->x2, b->y2) - 20.0) < 1e-6, "Köşe R20 üzerinde");
    const double y0 = b->y2; s.setMode(SELECT); s.drag(b->x1, b->y1, b->x1, b->y1 + 15, 8);
    check(b->y2 == y0, "Yeşil çizim kıpırdamamalı");
}

// KULLANICI 2026-12-20/21: aynı çizimde yarıçap 20 → 10 "çelişiyor" diye reddediliyor (köşeler x = ±14.4594'te sabit, daha küçüğü
// olamaz), 20 → 14.5 ise mümkün olduğu hâlde reddediliyordu; kabul edilen değerler de tam oturmuyordu (14.7 → 14.700052).
// Ret artık girilebilecek sınırı söyler ve söylenen değer girilince kabul edilir.
static void test_radius_edit_reaches_and_reports_limit() {
    printf("test_radius_edit_reaches_and_reports_limit\n");
    struct Budget { int old = DimensionalConstraints::continuationBudgetMs; ~Budget() { DimensionalConstraints::continuationBudgetMs = old; } } budget;
    DimensionalConstraints::continuationBudgetMs = 60000;   // ASan / yüklü makinede süre sonucu değiştirmesin
    const double x = 45.0 - 118.0 * std::sin(15.0 * M_PI / 180.0);   // köşenin sabit x'i = en küçük yarıçap
    for (double from : {0.0, 14.46, 14.5, 20.0, 200.0}) for (double to : {3.0, 10.0, 14.45, 14.46, 14.5, 14.7, 16.0}) {
        const std::string tag = "R" + std::to_string(from) + " -> " + std::to_string(to);
        ShapeBox box; check(box.load(kArcBetweenTwoLines, true), "Sahne yüklenmeli"); UiSession s(box); s.frame();
        auto* arc = dynamic_cast<Arc*>(box.shapes[2]); auto* b = dynamic_cast<Line*>(box.shapes[1]);
        if (from > 0) check(DimensionalConstraints::addRadius(&box, arc, from), tag + ": ilk yarıçap");
        const double r0 = arc->getRadius(), y0 = b->y2; const size_t n0 = box.geometricConstraints.size();
        const bool ok = DimensionalConstraints::addRadius(&box, arc, to);
        const std::string w = box.consumeConstraintWarning();
        if (to < x) {
            check(!ok && w.find("en az 14.46 ") != std::string::npos, tag + ": sınır söylenmeli, '" + w + "'");
            check(arc->getRadius() == r0 && b->y2 == y0 && box.geometricConstraints.size() == n0, tag + ": ret hiçbir şeyi değiştirmemeli");
            if (to == 10.0) check(DimensionalConstraints::addRadius(&box, arc, 14.46), tag + ": söylenen değer girilince kabul edilmeli");
        } else {
            check(ok && w.empty(), tag + ": mümkün, kabul edilmeli '" + w + "'");
            check(std::fabs(arc->getRadius() - to) < 1e-6 && std::fabs(b->y2 + std::sqrt(to * to - x * x)) < 1e-5, tag + ": tam değer, " + std::to_string(arc->getRadius()));
        }
        check(s.sceneOk(tag), tag + ": sahne tutarlı");
    }
    // Çok büyük yarıçap (kullanıcı 900 denedi): 900 doğru; ~1446'dan sonrası (açıklık < 1.15°) şekli ters çevirmemeli, sınır aynı olmalı.
    for (double to : {900.0, 2000.0, 2515.0, 5000.0, 10000.0}) {
        const std::string tag = "büyük R " + std::to_string(to);
        ShapeBox big; check(big.load(kArcBetweenTwoLines, true), "Sahne yüklenmeli");
        auto* arc = dynamic_cast<Arc*>(big.shapes[2]); auto* b = dynamic_cast<Line*>(big.shapes[1]);
        check(DimensionalConstraints::addRadius(&big, arc, 20), tag + ": R20");
        const bool ok = DimensionalConstraints::addRadius(&big, arc, to);
        const std::string w = big.consumeConstraintWarning();
        if (to == 900.0) check(ok && std::fabs(b->y2 + std::sqrt(to * to - x * x)) < 1e-3, tag + ": kuram, y " + std::to_string(b->y2));
        else check(!ok && w.find("en çok 144") != std::string::npos && b->y2 < 0 && std::fabs(arc->getRadius() - 20) < 1e-9, tag + ": '" + w + "'");
    }
    // Üst ve alt sınır: merkezi orijinde daire, (50, 0)'dan çıkan 30'luk çizginin ucu daire üzerinde → R 20 … 80.
    for (double to : {10.0, 90.0, 79.9, 20.1}) {
        const std::string tag = "daire R -> " + std::to_string(to);
        ShapeBox box; UiSession s(box);
        Ring* c = s.drawCircle(0, 0, 40); Line* l = s.drawLine(50, 0, 32, 24);
        check(DimensionalConstraints::addFixedPoint(&box, c, CENTER_POINT_RING, 0, 0) && DimensionalConstraints::addFixedPoint(&box, l, START_POINT, 50, 0) &&
              DimensionalConstraints::addLength(&box, l, 30) && box.addPointOnShape(l, END_POINT, c) &&
              DimensionalConstraints::addRadius(&box, c, 40), tag + ": kurulum");
        box.consumeConstraintWarning();
        const bool ok = DimensionalConstraints::addRadius(&box, c, to);
        const std::string w = box.consumeConstraintWarning();
        if (to == 10.0) check(!ok && w.find("en az 20.0") != std::string::npos, tag + ": '" + w + "'");
        else if (to == 90.0) check(!ok && (w.find("en çok 80.00") != std::string::npos || w.find("en çok 79.9") != std::string::npos), tag + ": '" + w + "'");
        else check(ok && std::fabs(c->radius - to) < 1e-6, tag + ": kabul edilmeli, " + std::to_string(c->radius) + " '" + w + "'");
    }
    // Süre biterse kesin sınır iddia edilmez.
    {
        ShapeBox tb; check(tb.load(kArcBetweenTwoLines, true), "Sahne yüklenmeli");
        check(DimensionalConstraints::addRadius(&tb, tb.shapes[2], 20), "R20");
        DimensionalConstraints::continuationBudgetMs = 1;
        check(!DimensionalConstraints::addRadius(&tb, tb.shapes[2], 10), "Süre dolmalı");
        const std::string w = tb.consumeConstraintWarning();
        check(w.find("en az") == std::string::npos && w.find("çelişiyor") == std::string::npos, "Süre dolunca kesin sınır söylenmez: '" + w + "'");
        DimensionalConstraints::continuationBudgetMs = 60000;
    }
    // Başka ölçünün kilitlediği yarıçapın sınırı yoktur: genel uyarı kalır.
    ShapeBox box; UiSession s(box);
    Ring* p = s.drawCircle(-40, 0, 20); Ring* q = s.drawCircle(40, 0, 20);
    check(GeometricConstraints::addEqualRadius(&box, p, q) && DimensionalConstraints::addRadius(&box, p, 20), "kilit kurulumu");
    check(!DimensionalConstraints::addRadius(&box, q, 15) && box.consumeConstraintWarning().find("çelişiyor") != std::string::npos, "Kilitli yarıçap: genel uyarı");
}

// KULLANICI 2026-12-21 (Oppo): aynı çizimde Açı aracıyla yaya 20° verilince "1.1754 birimlik sapma" uyarısı çıkıyor, çizim bozuk ama
// yeşil kalıyordu: yay açısı yolu sonucu koşulsuz kabul ediyordu. Köşeler x = ±14.4594'te sabit → R = x / sin(açı / 2).
static void test_arc_angle_reaches_target_or_is_refused() {
    printf("test_arc_angle_reaches_target_or_is_refused\n");
    const double x = 45.0 - 118.0 * std::sin(15.0 * M_PI / 180.0);
    struct Budget { int old = DimensionalConstraints::continuationBudgetMs; ~Budget() { DimensionalConstraints::continuationBudgetMs = old; } } budget;
    DimensionalConstraints::continuationBudgetMs = 60000;
    for (double deg : {1.0, 20.0, 45.0, 120.0, 179.0, 180.0, 200.0, 340.0}) {
        const std::string tag = "yay açısı " + std::to_string(deg);
        ShapeBox box; check(box.load(kArcBetweenTwoLines, true), "Sahne yüklenmeli"); UiSession s(box); s.frame();
        auto* arc = dynamic_cast<Arc*>(box.shapes[2]); auto* b = dynamic_cast<Line*>(box.shapes[1]);
        const double r0 = arc->getRadius(), y0 = b->y2; const size_t n0 = box.geometricConstraints.size();
        const bool ok = box.addAngle(arc, nullptr, CMC_GRIP, deg);
        const std::string w = box.consumeConstraintWarning();
        if (deg > 10) {
            check(ok && w.empty(), tag + ": mümkün, uyarısız kabul edilmeli '" + w + "'");
            check(std::fabs(arc->getSweepAngle() * 180 / M_PI - deg) < 1e-5 && std::fabs(arc->getRadius() - x / std::sin(deg * M_PI / 360)) < 1e-4, tag + ": kuram, R " + std::to_string(arc->getRadius()));
        } else if (!ok) {   // R 1657 gerekir: ulaşılamazsa hiçbir şey değişmez
            check(!w.empty() && arc->getRadius() == r0 && b->y2 == y0 && box.geometricConstraints.size() == n0, tag + ": ret çizimi değiştirmemeli");
        }
        check(ConstraintSolver::isSubgraphConsistent(&box, arc) && s.sceneOk(tag), tag + ": sahne tutarlı");
    }
}

void register_ui_modes() {
    RUN(test_fuzz_found_point_on_shape_group_premove_plateau);
    RUN(test_delete_edge_keeps_corner_distance);
    RUN(test_ui_draw_line_rect_circle);
    RUN(test_constraints_auto_hide);
    RUN(test_aim_target_matches_tools);
    RUN(test_aim_trim_lights_removed_piece);
    RUN(test_aim_picks_short_line);
    RUN(test_finger_aim_every_shape);
    RUN(test_finger_aim_arc);
    RUN(test_finger_aim_polyline);
    RUN(test_finger_aim_interruptions);
    RUN(test_symbol_under_number);
    RUN(test_selection_handle);
    RUN(test_ui_construction_mode);
    RUN(test_ui_empty_canvas_touch_keeps_selection);
    RUN(test_ui_still_press_adds_no_undo_step);
    RUN(test_ui_geometric_constraint_modes);
    RUN(test_ui_length_and_distance_dialogs);
    RUN(test_ui_dialog_cancel_leaves_scene_unchanged);
    RUN(test_ui_angle_and_radius_modes);
    RUN(test_ui_fixed_point_dialog);
    RUN(test_ui_trim_and_extend);
    RUN(test_ui_fillet_and_chamfer);
    RUN(test_ui_offset);
    RUN(test_ui_mirror_and_symmetric);
    RUN(test_ui_array_rotate_scale);
    RUN(test_ui_delete_constraint_by_icon);
    RUN(test_ui_delete_constraint_by_dimension_number);
    RUN(test_ui_dimension_label_edit_and_drag);
    RUN(test_ui_drawn_size_bar);
    RUN(test_ui_drawn_point_coordinates);
    RUN(test_ui_width_keeps_undimensioned_height);
    RUN(test_ui_first_point_coordinates);
    RUN(test_ui_box_select_and_delete);
    RUN(test_ui_rotate_scale_pivot_on_own_grip);
    RUN(test_fuzz_found_vertical_on_rect_edge_is_rejected);
    RUN(test_fuzz_found_runaway_coincident_is_rejected);
    RUN(test_fuzz_found_arc_end_saved_on_circle);
    RUN(test_fuzz_found_redundant_point_on_shape_dropped_live);
    RUN(test_fuzz_found_parallel_free_attempt_must_satisfy);
    RUN(test_fuzz_found_extend_releases_symmetric);
    RUN(test_fuzz_found_fillet_releases_equal_length);
    RUN(test_fuzz_found_horizontal_far_chain_rejected);
    RUN(test_fuzz_found_rejected_coincident_restores_constraints);
    RUN(test_fuzz_found_extend_releases_equal_length);
    RUN(test_fuzz_found_rejected_distance_restores_joint_side);
    RUN(test_fuzz_found_extend_joins_single_nearest_point);
    RUN(test_extend_rejects_unreachable_join);
    RUN(test_fuzz_found_trim_near_join_is_solved);
    RUN(test_trim_rejects_unreachable_join);
    RUN(test_k2_length_edit_is_symmetric);
    RUN(test_k2_distance_edit_is_symmetric);
    RUN(test_meta_found_symmetric_far_mirror_point);
    RUN(test_meta_found_seed5_overlap_pick);
    RUN(test_meta_found_seed45_overlap_pick);
    RUN(test_meta_found_seed34_fillet_keeps_corner_distance);
    RUN(test_endpoint_move_hands_corner_dimension_to_partner);
    RUN(test_overlapping_pick_prefers_topmost);
    RUN(test_arc_tool_follows_finger_direction);
    RUN(test_meta_found_seed37_trim_no_duplicate_symmetric);
    RUN(test_meta_found_seed21_tangent_icon_at_arc_start);
    RUN(test_meta_found_seed4_far_coincident_cluster_shift);
    RUN(test_meta_found_seed12_horizontal_nearest_branch);
    RUN(test_ui_arc_self_angle_keeps_bound_end);
    RUN(test_ruler_view_matches_touch_mapping);
    RUN(test_bottom_inset_shifts_view_and_restores);
    RUN(test_shared_shape_icons_do_not_overlap);
    RUN(test_angle_shown_same_everywhere_line_line);
    RUN(test_axis_angle_edit_keeps_line_side);
    RUN(test_angle_typed_value_is_the_shown_value);
    RUN(test_new_angle_turns_line_the_least);
    RUN(test_detached_lines_angle_keeps_measured_ends);
    RUN(test_angle_continues_past_180);
    RUN(test_arc_sweep_is_the_only_freedom_drags);
    RUN(test_radius_edit_reaches_and_reports_limit);
    RUN(test_arc_angle_reaches_target_or_is_refused);
}
