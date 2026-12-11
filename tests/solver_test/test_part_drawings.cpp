// test_part_drawings.cpp — konu dosyası (tools/split_tests.py ile main.cpp'den çıkarıldı, 2026-11-19; testler AYNEN).
// Yeni test: işlevi buraya ekle + register_part_drawings() içine RUN(test_adi); yaz.
#include "test_common.h"
#include "dxf_roundtrip.h"


// Senaryonun kendisi sağlıklı kurulmalı: geometri tam, hiçbir kopma yok, TAM kısıtlı.
static void test_flange_plate_builds_fully_constrained() {
    printf("test_flange_plate_builds_fully_constrained (delikli flanş senaryosu)\n");
    ShapeBox box; FlangeFixture f; buildFlange(box, f);
    check(box.shapes.size() == 12, "4 kenar + 4 yuvarlatma yayı + 4 delik olmalı");
    check(f.arcs.size() == 4, "Dört köşe de yuvarlatılmalı");
    check(!box.hasPendingConstraintWarning(), "Kurulum boyunca hiçbir çelişki uyarısı çıkmamalı");
    check(approx(std::hypot(f.bottom->x2 - f.bottom->x1, f.bottom->y2 - f.bottom->y1), 170.0, 0.1),
          "Alt kenar verilen ölçüde olmalı");
    check(approx(f.bottom->x2, 15.0, 0.1) && approx(f.bottom->y2, 0.0, 0.1),
          "Sabit Nokta alt kenarın ucunu (15,0)'a kilitlemeli");
    for (int i = 0; i < 4; i++)
        check(approx(f.holes[i]->radius, 8.0, 0.05), "Eş yarıçap zinciri tüm delikleri 8'e getirmeli");
    check(approx(f.arcs[0]->getRadius(), 15.0, 0.05) && approx(f.arcs[3]->getRadius(), 15.0, 0.05),
          "Eş yarıçap zinciri tüm köşe yaylarını 15'e getirmeli");
    check(worstCoincidentGap(box) < 0.05, "Hiçbir çakışık nokta ayrık olmamalı");
    check(allFullyConstrained(box), "Ölçüler eksiksiz verildiğinde parça TAM kısıtlı olmalı");
    dxfRoundTripAssert(box, "flange_plate_builds_fully_constrained");
}

static void test_slot_two_circles_two_tangent_lines_solves() {
    printf("test_slot_two_circles_two_tangent_lines_solves (slot senaryosu)\n");
    ShapeBox box; SlotFixture s; buildSlot(box, s);
    check(!box.hasPendingConstraintWarning(), "Slot kurulumu çelişki uyarısı vermemeli");
    check(approx(s.c1->getCenterX(), 0.0, 0.05) && approx(s.c1->getCenterY(), 0.0, 0.05),
          "Sol merkez Sabit Nokta ile (0,0)'a kilitlenmeli");
    check(approx(s.c2->getCenterX(), 60.0, 0.05), "Merkezler arası yatay mesafe 60 olmalı");
    check(approx(s.c1->getCenterY(), s.c2->getCenterY(), 0.05),
          "İki Yatay teğet, merkezleri AYNI y'ye getirmeli");
    check(approx(s.c1->radius, 20.0, 0.05) && approx(s.c2->radius, 20.0, 0.05),
          "Eş yarıçap + yarıçap ölçüsü her iki daireyi de 20 yapmalı");
    check(approx(perpDist(s.c1->getCenterX(), s.c1->getCenterY(), s.lt), 20.0, 0.05) &&
          approx(perpDist(s.c2->getCenterX(), s.c2->getCenterY(), s.lb), 20.0, 0.05),
          "Çizgiler gerçekten teğet olmalı (merkez-çizgi dik uzaklığı = yarıçap)");
    dxfRoundTripAssert(box, "slot_two_circles_two_tangent_lines_solves");
}

// 20. teknik resim (kam / armut profili): farklı yarıçaplı iki daireye ortak dış teğet,
// uçlar daireler üzerinde, iç yaylar kırpılmış. Ölçü değişince teğet noktaları kuramla.
static void test_cam_profile_unequal_tangents() {
    printf("test_cam_profile_unequal_tangents\n");
    ShapeBox box;
    auto* base = box.create_ring(0.5f, -0.3f, 24.0f, 2.0f, 128, 1, 1, 1);
    auto* nose = box.create_ring(0.4f, 44.0f, 11.0f, 2.0f, 64, 1, 1, 1);
    auto* R = box.create_line(26, 6, 12, 47, 2.0f, 1, 1, 1);
    auto* L = box.create_line(-26, 6, -12, 47, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, base, CENTER_POINT_RING) &&
          box.addCoincidentToAxis(CMC_AXIS_Y, nose, CENTER_POINT_RING), "Merkezler");
    check(box.addRadius(base, 25.0f) && box.addRadius(nose, 10.0f) &&
          box.addDistance(base, CENTER_POINT_RING, nose, CENTER_POINT_RING, GC_DISTANCE_V, 45.0f, CMC_GRIP), "Ölçüler");
    // Cihazdaki sıra: halka önce seçilmiş de olabilir.
    check(box.addTangent(R, base) && box.addTangent(nose, R) && box.addTangent(L, base) && box.addTangent(nose, L), "Teğetler");
    check(box.addPointOnShape(R, START_POINT, base) && box.addPointOnShape(R, END_POINT, nose) &&
          box.addPointOnShape(L, START_POINT, base) && box.addPointOnShape(L, END_POINT, nose), "Uçlar dairelerde");
    check(box.trimAt(base, 0, 25), "Taban iç yayı kırpılmalı");
    Shape* noseNow = nullptr;
    for (Shape* s : box.shapes) if (auto* r = dynamic_cast<Ring*>(s)) if (r->y > 20) noseNow = r;
    check(noseNow && box.trimAt(noseNow, 0, 35), "Burun iç yayı kırpılmalı");
    std::vector<Arc*> arcs; std::vector<Line*> lines;
    for (Shape* s : box.shapes) {
        if (auto* a = dynamic_cast<Arc*>(s)) arcs.push_back(a);
        if (auto* l = dynamic_cast<Line*>(s)) lines.push_back(l);
    }
    check(arcs.size() == 2 && lines.size() == 2 && box.shapes.size() == 4, "2 yay + 2 çizgi");
    for (Shape* s : box.shapes) check(s->isFullyConstrained, "Profil tam kısıtlı");
    Arc* baseArc = nullptr; Arc* noseArc = nullptr;
    for (Arc* a : arcs) (a->getCenterY() > 20 ? noseArc : baseArc) = a;
    if (!baseArc || !noseArc) return;

    // Dış teğet: n = (√(1-s²), s), s = (R1-R2)/d; noktalar c1 + R1·n, c2 + R2·n.
    auto verify = [&](double d, double r1, double r2, const char* tag) {
        const double s = (r1 - r2) / d, c = std::sqrt(1 - s * s);
        for (Line* l : lines) {
            const double sg = l->x1 > 0 ? 1.0 : -1.0;
            const bool ok = approx(l->x1, sg * r1 * c, 1e-3) && approx(l->y1, r1 * s, 1e-3) &&
                            approx(l->x2, sg * r2 * c, 1e-3) && approx(l->y2, d + r2 * s, 1e-3);
            if (!ok) printf("  %s: (%.5f,%.5f)-(%.5f,%.5f)\n", tag, l->x1, l->y1, l->x2, l->y2);
            check(ok, tag);
        }
        check(approx(baseArc->getRadius(), r1, 1e-3) && approx(noseArc->getRadius(), r2, 1e-3) &&
              approx(noseArc->getCenterY(), d, 1e-3), tag);
    };
    verify(45, 25, 10, "45 / R25 / R10");
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_DISTANCE_V) {
            check(box.addDistance(gc.shape, gc.gripA, gc.shapeB, gc.gripB, GC_DISTANCE_V, 50.0f, CMC_GRIP), "45 → 50");
            break;
        }
    verify(50, 25, 10, "50");
    check(box.addRadius(noseArc, 12.0f), "R10 → R12");
    verify(50, 25, 12, "R12");
    check(box.addRadius(baseArc, 30.0f), "R25 → R30");
    verify(50, 30, 12, "R30");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    dxfRoundTripAssert(box, "cam_profile_unequal_tangents");
}

// 21. teknik resim (kırlangıç kızağı): profil içinde 60°'lik DAR iç köşe + Y eksenine simetri.
// Dialog dar yanı önermeli; açı ve derinlik düzenlenince yanak ucu kuramla (15 + h / tan α).
static void test_dovetail_acute_corner_angle() {
    printf("test_dovetail_acute_corner_angle\n");
    ShapeBox box;
    const float P[8][2] = {{-40.3f,0.4f},{40.6f,-0.2f},{39.7f,30.5f},{15.4f,29.6f},{22.4f,17.6f},{-21.5f,18.5f},{-14.6f,30.3f},{-39.6f,29.8f}};
    std::vector<Line*> L;
    for (int i = 0; i < 8; ++i) L.push_back(box.create_line(P[i][0], P[i][1], P[(i+1)%8][0], P[(i+1)%8][1], 2.0f, 1, 1, 1));
    for (int i = 0; i < 8; ++i) box.linkCoincident(L[i], END_POINT, L[(i+1)%8], START_POINT);
    check(box.addHorizontal(L[0]) && box.addVertical(L[1]) && box.addHorizontal(L[2]) && box.addHorizontal(L[4]) &&
          box.addHorizontal(L[6]) && box.addVertical(L[7]) && box.addCoincidentToAxis(CMC_AXIS_X, L[0], START_POINT), "Yatay/dikey");
    check(box.addSymmetric(L[0], START_POINT, L[0], END_POINT, nullptr, CMC_AXIS_Y) &&
          box.addSymmetric(L[2], END_POINT, L[6], START_POINT, nullptr, CMC_AXIS_Y) &&
          box.addSymmetric(L[4], START_POINT, L[4], END_POINT, nullptr, CMC_AXIS_Y), "Simetri");
    check(box.addLength(L[0], 80.0f) && box.addLength(L[1], 30.0f) &&
          box.addDistance(L[2], END_POINT, L[6], START_POINT, GC_DISTANCE_H, 30.0f, CMC_GRIP) &&
          box.addDistance(L[4], START_POINT, L[2], END_POINT, GC_DISTANCE_V, 12.0f, CMC_GRIP), "Ölçüler");
    const double sug = AngleConstraint::displayLineLineAngleDeg(L[3], L[4]);
    check(sug > 45.0 && sug < 75.0, "Dialog dar iç açıyı önermeli");
    auto verify = [&](double alphaDeg, double h, const char* tag) {
        const double x = 15.0 + h / std::tan(alphaDeg * M_PI / 180.0);
        const bool ok = approx(L[3]->x2, x, 1e-3) && approx(L[3]->y2, 30.0 - h, 1e-3) &&
                        approx(L[5]->x1, -x, 1e-3) && approx(L[5]->y1, 30.0 - h, 1e-3) &&
                        approx(L[3]->x1, 15.0, 1e-3) && approx(L[5]->x2, -15.0, 1e-3);
        if (!ok) printf("  %s: (%.5f,%.5f) / (%.5f,%.5f)\n", tag, L[3]->x2, L[3]->y2, L[5]->x1, L[5]->y1);
        check(ok, tag);
        for (Shape* s : box.shapes) check(s->isFullyConstrained, "Profil tam kısıtlı");
    };
    check(box.addAngleFromUser(L[3], L[4], CMC_GRIP, 60.0f), "60 kabul");
    verify(60, 12, "60 / 12");
    check(box.addAngleFromUser(L[3], L[4], CMC_GRIP, 55.0f), "55 kabul");
    verify(55, 12, "55 / 12");
    check(box.addDistance(L[4], START_POINT, L[2], END_POINT, GC_DISTANCE_V, 15.0f, CMC_GRIP), "Derinlik 15");
    verify(55, 15, "55 / 15");
    // 55° → 120° adımlamayla çözülüyor (~150 ms); ASan'da 2 sn tavanına dayanıyordu (ölçüldü
    // 2166 ms, ret) — sonuç süreye bağlı kalmasın (bkz. test_large_dimension_edit_steps_to_solution).
    const int savedBudget = DimensionalConstraints::continuationBudgetMs;
    DimensionalConstraints::continuationBudgetMs = 600000;
    check(box.addAngleFromUser(L[3], L[4], CMC_GRIP, 120.0f), "120: yanaklar içe döner");
    DimensionalConstraints::continuationBudgetMs = savedBudget;
    verify(120, 15, "120 / 15");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    dxfRoundTripAssert(box, "dovetail_acute_corner_angle");
}

static void test_curved_slot_internal_tangents() {
    printf("test_curved_slot_internal_tangents\n");
    for (bool dimsFirst : {false, true}) {
        ShapeBox box;
        CurvedSlot k = buildCurvedSlot(box, dimsFirst);
        if (!k.spine) { check(false, "Kanal kurulamadı"); continue; }
        // rIn, rCap, açı → dış = rIn + 2·rCap, kapak merkezleri rIn + rCap yarıçapında 0° ve α'da.
        auto verify = [&](double rIn, double rCap, double alphaDeg, const char* tag) {
            const double rMid = rIn + rCap, a = alphaDeg * M_PI / 180.0;
            const bool ok = approx(k.inner->getRadius(), rIn, 1e-3) && approx(k.outer->getRadius(), rIn + 2 * rCap, 1e-3) &&
                approx(k.cap1->getRadius(), rCap, 1e-3) && approx(k.cap2->getRadius(), rCap, 1e-3) &&
                approx(k.cap1->getCenterX(), rMid, 1e-3) && approx(k.cap1->getCenterY(), 0, 1e-3) &&
                approx(k.cap2->getCenterX(), rMid * std::cos(a), 1e-3) && approx(k.cap2->getCenterY(), rMid * std::sin(a), 1e-3) &&
                approx(k.outer->getCenterX(), 0, 1e-3) && approx(k.outer->getCenterY(), 0, 1e-3);
            if (!ok) printf("  %s (%s): iç %.5f dış %.5f kapak %.5f/%.5f c1 (%.5f,%.5f) c2 (%.5f,%.5f)\n", tag,
                            dimsFirst ? "ölçüler önce" : "teğetler önce", k.inner->getRadius(), k.outer->getRadius(),
                            k.cap1->getRadius(), k.cap2->getRadius(), k.cap1->getCenterX(), k.cap1->getCenterY(),
                            k.cap2->getCenterX(), k.cap2->getCenterY());
            check(ok, tag);
            box.pushState();
            for (Shape* s : box.shapes) if (!s->isConstruction) check(s->isFullyConstrained, "Kanal tam kısıtlı");
        };
        verify(30, 5, 60, "R30 / R5 / 60°");
        check(box.addRadius(k.cap1, 6.0f), "R5 → R6");
        verify(30, 6, 60, "R6");
        check(box.addAngleFromUser(k.spine, nullptr, CMC_AXIS_X, 90.0f), "60° → 90°");
        verify(30, 6, 90, "90°");
        check(box.addRadius(k.inner, 25.0f), "R30 → R25");
        verify(25, 6, 90, "R25");
        check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
        int internal = 0;
        for (const auto& gc : box.geometricConstraints) if (gc.type == GC_TANGENT && gc.sideSign < 0) ++internal;
        check(internal == 2, "İki iç teğet (kapaklar dış yaya)");
        // Kaydet / yükle: iç teğet türü korunmalı.
        ShapeBox re;
        check(re.load(box.save()), "Yüklenmeli");
        int internal2 = 0;
        for (const auto& gc : re.geometricConstraints) if (gc.type == GC_TANGENT && gc.sideSign < 0) ++internal2;
        check(internal2 == 2, "Yüklemeden sonra da iki iç teğet");
        double rOut = 0;
        for (Shape* s : re.shapes) if (auto* a = dynamic_cast<Arc*>(s)) rOut = std::max(rOut, (double)a->getRadius());
        check(approx(rOut, 37.0, 1e-3), "Yüklemeden sonra dış yay R37");
        dxfRoundTripAssert(box, std::string("curved_slot_internal_tangents ") + (dimsFirst ? "ölçüler önce" : "teğetler önce"));
    }
    // İkon: iç teğette değme noktası büyük yayın üzerinde, küçüğe bakan tarafta.
    {
        ShapeBox box;
        auto* big = box.create_ring(0, 0, 40, 2.0f, 64, 1, 1, 1);
        auto* small = box.create_ring(35, 0, 5, 2.0f, 32, 1, 1, 1);
        float tx, ty;
        check(ConstraintHitTester::constraintTangentPoint(small, big, tx, ty) && approx(tx, 40, 1e-3) && approx(ty, 0, 1e-3),
              "İç teğet ikonu (40, 0)'da");
        check(ConstraintHitTester::constraintTangentPoint(big, small, tx, ty) && approx(tx, 40, 1e-3) && approx(ty, 0, 1e-3),
              "Sıra değişince de (40, 0)");
    }
}

// 25. teknik resim (üç göbekli salıncak kolu): A R20 orijinde, B R12 X ekseninde 70, C R10 omurgayla
// 60 / 110°. A–B alt teğet çizgi, B–C içbükey R70 (iki göbeğe DIŞTAN teğet), C–A dışbükey R80 (iki
// göbeğe İÇTEN teğet); uçlar Nokta-Şekil-Üzerinde ile göbeklerde, göbeklerin iç yayları kırpılır.
// Eskiden yay ucunun PointOnShape biçiminde teğet eklem satırı yoktu: R80 79.99984'te kalıyor,
// teğetlik 5.8e-4 açık, yay uçları teğet noktasından 0.24 uzakta duruyordu (parça yeşil).
static void test_rocker_arm_mixed_arc_tangents() {
    printf("test_rocker_arm_mixed_arc_tangents\n");
    ShapeBox box;
    auto* A = box.create_ring(0.6f, -0.4f, 19.0f, 2.0f, 128, 1, 1, 1);
    auto* B = box.create_ring(69.0f, 0.8f, 13.0f, 2.0f, 128, 1, 1, 1);
    auto* C = box.create_ring(-21.5f, 55.0f, 11.0f, 2.0f, 128, 1, 1, 1);
    auto* a = box.create_ring(0.3f, 0.2f, 9.0f, 2.0f, 64, 1, 1, 1);
    auto* b = box.create_ring(69.5f, 0.5f, 6.5f, 2.0f, 64, 1, 1, 1);
    auto* c = box.create_ring(-21.0f, 55.4f, 4.6f, 2.0f, 64, 1, 1, 1);
    auto* L = box.create_line(3.0f, -19.0f, 71.0f, -13.0f, 2.0f, 1, 1, 1);
    Arc* cc = box.create_arc(55.0f, 82.0f, -11.5f, 60.5f, 68.5f, 13.0f, 2.0f, 1, 1, 1);    // içbükey, C → B
    Arc* cv = box.create_arc(46.0f, 38.0f, -31.0f, 60.0f, -16.5f, -12.0f, 2.0f, 1, 1, 1);  // dışbükey, C → A
    auto* sp = box.create_line(0, 0, -21.5f, 55.0f, 1.0f, 0.7f, 0.7f, 0.7f);
    sp->isConstruction = true;
    if (!cc || !cv) { check(false, "Yaylar oluşmalı"); return; }
    check(box.addCoincidentToAxis(CMC_ORIGIN, A, CENTER_POINT_RING) && box.addCoincidentToAxis(CMC_AXIS_X, B, CENTER_POINT_RING) &&
          box.addConcentric(a, A) && box.addConcentric(b, B) && box.addConcentric(c, C) &&
          box.addCoincident(sp, START_POINT, A, CENTER_POINT_RING) && box.addCoincident(sp, END_POINT, C, CENTER_POINT_RING), "Göbek yerleşimi");
    check(box.addRadius(A, 20.0f) && box.addRadius(B, 12.0f) && box.addRadius(C, 10.0f) &&
          box.addRadius(a, 10.0f) && box.addRadius(b, 6.0f) && box.addRadius(c, 5.0f) &&
          box.addDistance(A, CENTER_POINT_RING, B, CENTER_POINT_RING, GC_DISTANCE_H, 70.0f, CMC_GRIP) &&
          box.addLength(sp, 60.0f) && box.addAngleFromUser(sp, nullptr, CMC_AXIS_X, 110.0f), "Göbek ölçüleri");
    check(box.addTangent(L, A) && box.addTangent(L, B) &&
          box.addPointOnShape(L, START_POINT, A) && box.addPointOnShape(L, END_POINT, B), "Alt teğet çizgi");
    check(box.addTangent(cc, C) && box.addTangent(cc, B) &&
          box.addPointOnShape(cc, START_POINT, C) && box.addPointOnShape(cc, END_POINT, B) && box.addRadius(cc, 70.0f), "İçbükey R70");
    check(box.addTangent(cv, C) && box.addTangent(cv, A) &&
          box.addPointOnShape(cv, START_POINT, C) && box.addPointOnShape(cv, END_POINT, A) && box.addRadius(cv, 80.0f), "Dışbükey R80");
    int internal = 0;
    for (const auto& gc : box.geometricConstraints) if (gc.type == GC_TANGENT && gc.sideSign < 0) ++internal;
    check(internal == 2, "Dışbükey yay iki göbeğe içten teğet");

    // Kuram. İçbükey merkez: B'ye Rcc + rB, C'ye Rcc + rC, A'dan uzak yanda. Dışbükey merkez:
    // A'ya Rcv − rA, C'ye Rcv − rC, B'nin yanında. Değme noktaları merkezler doğrusunda.
    struct P { double x, y; };
    auto meet = [](P p, double rp, P q, double rq, P side, bool sameSide) {
        const double d = std::hypot(q.x - p.x, q.y - p.y), ux = (q.x - p.x) / d, uy = (q.y - p.y) / d;
        const double t = (rp * rp - rq * rq + d * d) / (2 * d), h = std::sqrt(std::max(0.0, rp * rp - t * t));
        P m1{p.x + t * ux - h * uy, p.y + t * uy + h * ux}, m2{p.x + t * ux + h * uy, p.y + t * uy - h * ux};
        const double s1 = (m1.x - p.x) * -uy + (m1.y - p.y) * ux, ss = (side.x - p.x) * -uy + (side.y - p.y) * ux;
        return ((s1 > 0) == (ss > 0)) == sameSide ? m1 : m2;
    };
    auto grip = [&](Shape* s, ShapeType g) { double x, y; box.getGripPosition(s, g, x, y); return P{x, y}; };
    auto near = [](P p, P q, double eps = 1e-3) { return std::hypot(p.x - q.x, p.y - q.y) < eps; };
    auto verify = [&](double dAB, double len, double angDeg, double rcc, double rcv, const char* tag) {
        const double rA = 20, rB = 12, rC = 10, th = angDeg * M_PI / 180.0;
        const P pa{0, 0}, pb{dAB, 0}, pc{len * std::cos(th), len * std::sin(th)};
        const double s = (rA - rB) / dAB, co = std::sqrt(1 - s * s);
        const P l1{rA * s, -rA * co}, l2{dAB + rB * s, -rB * co};
        const P p1 = meet(pb, rcc + rB, pc, rcc + rC, pa, false);
        const P p2 = meet(pa, rcv - rA, pc, rcv - rC, pb, true);
        auto along = [](P from, P to, double r) { const double d = std::hypot(to.x - from.x, to.y - from.y);
            return P{from.x + r * (to.x - from.x) / d, from.y + r * (to.y - from.y) / d}; };
        const P ccC = along(pc, p1, rC), ccB = along(pb, p1, rB), cvC = along(pc, p2, -rC), cvA = along(pa, p2, -rA);
        bool ok = near(P{L->x1, L->y1}, l1) && near(P{L->x2, L->y2}, l2) &&
                  near(P{cc->getCenterX(), cc->getCenterY()}, p1) && approx(cc->getRadius(), rcc, 1e-4) &&
                  near(P{cv->getCenterX(), cv->getCenterY()}, p2) && approx(cv->getRadius(), rcv, 1e-4) &&
                  near(grip(cc, START_POINT), ccC) && near(grip(cc, END_POINT), ccB) &&
                  near(grip(cv, START_POINT), cvC) && near(grip(cv, END_POINT), cvA);
        // Kırpılmış göbek yaylarının uçları da aynı değme noktalarında (eklemler kapalı).
        for (Shape* sh : box.shapes) {
            auto* q = dynamic_cast<Arc*>(sh);
            if (!q || q == cc || q == cv || q->isConstruction || sh->isFullyConstrained == false) continue;
            const P ctr{q->getCenterX(), q->getCenterY()}, qs = grip(q, START_POINT), qe = grip(q, END_POINT);
            if (near(ctr, pa) && approx(q->getRadius(), rA, 1e-3))      ok = ok && near(qs, cvA) && near(qe, l1);
            else if (near(ctr, pb) && approx(q->getRadius(), rB, 1e-3)) ok = ok && near(qs, l2) && near(qe, ccB);
            else if (near(ctr, pc) && approx(q->getRadius(), rC, 1e-3)) ok = ok && near(qs, ccC) && near(qe, cvC);
        }
        if (!ok) printf("  %s: L (%.5f,%.5f)-(%.5f,%.5f) cc c(%.5f,%.5f) R%.5f cv c(%.5f,%.5f) R%.5f | kuram cc (%.5f,%.5f) cv (%.5f,%.5f)\n", tag,
                        L->x1, L->y1, L->x2, L->y2, cc->getCenterX(), cc->getCenterY(), cc->getRadius(),
                        cv->getCenterX(), cv->getCenterY(), cv->getRadius(), p1.x, p1.y, p2.x, p2.y);
        check(ok, tag);
    };
    auto allGreen = [&]() {
        box.pushState();
        for (Shape* s : box.shapes) if (!s->isFullyConstrained) return false;
        return true;
    };
    check(allGreen(), "Kırpmadan önce tam kısıtlı");
    verify(70, 60, 110, 70, 80, "70 / 110° / R70 / R80 (göbekler halka)");

    // Kırp: yardımcı omurga da kesici olduğu için A ve C iki dokunuş ister.
    auto hubArc = [&](double cx, double cy, double r) -> Arc* {
        for (Shape* s : box.shapes) if (auto* q = dynamic_cast<Arc*>(s))
            if (!q->isConstruction && q != cc && q != cv && std::hypot(q->getCenterX() - cx, q->getCenterY() - cy) < 0.01 &&
                approx(q->getRadius(), r, 0.01)) return q;
        return nullptr;
    };
    const float cx = C->getCenterX(), cy = C->getCenterY();
    check(box.trimAt(A, 14.1f, 14.1f), "A kırp 1");
    check(box.trimAt(B, 58.0f, 0.0f), "B kırp");
    check(box.trimAt(C, cx, cy - 10.0f), "C kırp 1");
    Arc* Aa = hubArc(0, 0, 20); Arc* Ca = hubArc(cx, cy, 10);
    check(Aa && box.trimAt(Aa, -18.79f, 6.84f), "A kırp 2");
    check(Ca && box.trimAt(Ca, cx + 8.66f, cy - 5.0f), "C kırp 2");
    int arcs = 0, rings = 0;
    for (Shape* s : box.shapes) { if (dynamic_cast<Arc*>(s)) ++arcs; if (dynamic_cast<Ring*>(s)) ++rings; }
    check(arcs == 5 && rings == 3 && box.shapes.size() == 10, "5 yay + çizgi + 3 delik + omurga");
    check(allGreen(), "Kırpılmış profil tam kısıtlı");
    verify(70, 60, 110, 70, 80, "Kırpılmış profil");

    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_DISTANCE_H) {
            check(box.addDistance(gc.shape, gc.gripA, gc.shapeB, gc.gripB, GC_DISTANCE_H, 80.0f, CMC_GRIP), "70 → 80");
            break;
        }
    verify(80, 60, 110, 70, 80, "80");
    check(box.addAngleFromUser(sp, nullptr, CMC_AXIS_X, 100.0f), "110° → 100°");
    verify(80, 60, 100, 70, 80, "100°");
    check(box.addRadius(cc, 60.0f), "R70 → R60");
    verify(80, 60, 100, 60, 80, "R60");
    check(box.addRadius(cv, 90.0f), "R80 → R90");
    verify(80, 60, 100, 60, 90, "R90");
    check(allGreen(), "Düzenlemelerden sonra tam kısıtlı");

    // Dışa 2 öteleme: karışık zincir (çizgi + dış teğet + iç teğet eklemler).
    const size_t before = box.shapes.size();
    check(box.offsetAt(L, 40.0f, -20.0f, 2.0f), "Dışa 2 öteleme");
    check(box.shapes.size() == before + 6, "Kontur 6 parça");
    bool ok = true; int n = 0;
    for (size_t i = before; i < box.shapes.size(); ++i) {
        auto* q = dynamic_cast<Arc*>(box.shapes[i]);
        if (!q) continue;
        ++n;
        const double r = q->getRadius();
        if (std::hypot(q->getCenterX() - cc->getCenterX(), q->getCenterY() - cc->getCenterY()) < 1e-3) ok = ok && approx(r, 58.0, 1e-3);
        else if (std::hypot(q->getCenterX() - cv->getCenterX(), q->getCenterY() - cv->getCenterY()) < 1e-3) ok = ok && approx(r, 92.0, 1e-3);
        else ok = ok && (approx(r, 22.0, 1e-3) || approx(r, 14.0, 1e-3) || approx(r, 12.0, 1e-3));
        if (!ok) printf("  kontur: c(%.5f,%.5f) R%.5f\n", q->getCenterX(), q->getCenterY(), r);
    }
    check(ok && n == 5, "Kontur 22 / 14 / 12 / R58 / R92");
    check(allGreen(), "Kontur tam kısıtlı");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");

    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
    dxfRoundTripAssert(box, "rocker_arm_mixed_arc_tangents");
}

// 36. teknik resim — köşegen delikli plaka (2026-11-13). Birleşik Çakışık aracının üç kullanımı
// (arayüzde mode 20): köşe → ORİJİN (addCoincidentToAxis), köşegen uçları ve havşa merkezleri →
// NOKTA (addCoincident; Eş Merkezli düğmesinin yerini alan yol), delik merkezleri → köşegen GÖVDESİ
// (addPointOnShape). Delik merkezi kuramı: köşeden köşegen boyunca d → c = d·(W, H)/√(W² + H²).
static void test_diagonal_hole_plate_unified_coincident() {
    printf("test_diagonal_hole_plate_unified_coincident\n");
    ShapeBox box;
    auto* B = box.create_line(0.4f, -0.3f, 60.5f, 0.2f, 2.0f, 1, 1, 1);
    auto* R = box.create_line(60.5f, 0.2f, 59.7f, 40.6f, 2.0f, 1, 1, 1);
    auto* T = box.create_line(59.7f, 40.6f, -0.5f, 39.8f, 2.0f, 1, 1, 1);
    auto* L = box.create_line(-0.5f, 39.8f, 0.4f, -0.3f, 2.0f, 1, 1, 1);
    box.linkCoincident(B, END_POINT, R, START_POINT); box.linkCoincident(R, END_POINT, T, START_POINT);
    box.linkCoincident(T, END_POINT, L, START_POINT); box.linkCoincident(L, END_POINT, B, START_POINT);
    check(box.addHorizontal(B) && box.addHorizontal(T) && box.addVertical(L) && box.addVertical(R) &&
          box.addCoincidentToAxis(CMC_ORIGIN, B, START_POINT) && box.addLength(B, 60.0f) && box.addLength(R, 40.0f),
          "Dikdörtgen 60 × 40, sol alt köşe orijinde");
    auto* D = box.create_line(1.0f, 1.0f, 59.0f, 39.0f, 2.0f, 1, 1, 1);
    D->isConstruction = true;
    check(box.addCoincident(B, START_POINT, D, START_POINT) && box.addCoincident(R, END_POINT, D, END_POINT),
          "Yardımcı köşegen uçları köşelere çakışık (nokta–nokta)");
    auto* H1 = box.create_ring(13.0f, 7.5f, 4.3f, 2.0f, 64, 1, 1, 1);
    auto* H2 = box.create_ring(47.5f, 31.0f, 3.8f, 2.0f, 64, 1, 1, 1);
    auto* C1 = box.create_ring(12.0f, 8.4f, 7.4f, 2.0f, 64, 1, 1, 1);
    auto* C2 = box.create_ring(48.3f, 32.2f, 6.6f, 2.0f, 64, 1, 1, 1);
    check(box.addPointOnShape(H1, CENTER_POINT_RING, D) && box.addPointOnShape(H2, CENTER_POINT_RING, D),
          "Delik merkezleri köşegen üzerinde (nokta–gövde)");
    check(box.addRadius(H1, 4.0f) && box.addEqualLength(H1, H2) &&
          box.addDistance(H1, CENTER_POINT_RING, B, START_POINT, GC_DISTANCE_DIRECT, 15.0f) &&
          box.addDistance(H2, CENTER_POINT_RING, R, END_POINT, GC_DISTANCE_DIRECT, 15.0f), "Ø8, köşelere 15");
    check(box.addCoincident(H1, CENTER_POINT_RING, C1, CENTER_POINT_RING) &&
          box.addCoincident(H2, CENTER_POINT_RING, C2, CENTER_POINT_RING) &&
          box.addRadius(C1, 7.0f) && box.addEqualLength(C1, C2), "Havşa Ø14, merkezler deliğe çakışık");

    auto verify = [&](double W, double Hh, double d, const char* tag) {
        box.pushState();
        const double n = std::hypot(W, Hh), ux = W / n, uy = Hh / n;
        double worst = 0;
        auto pt = [&](double x, double y, double ex, double ey) { worst = std::max({worst, std::fabs(x - ex), std::fabs(y - ey)}); };
        pt(B->x1, B->y1, 0, 0); pt(B->x2, B->y2, W, 0); pt(R->x2, R->y2, W, Hh); pt(T->x2, T->y2, 0, Hh);
        pt(D->x1, D->y1, 0, 0); pt(D->x2, D->y2, W, Hh);
        pt(H1->x, H1->y, d * ux, d * uy); pt(H2->x, H2->y, W - d * ux, Hh - d * uy);
        pt(C1->x, C1->y, d * ux, d * uy); pt(C2->x, C2->y, W - d * ux, Hh - d * uy);
        worst = std::max({worst, std::fabs(H1->radius - 4.0), std::fabs(H2->radius - 4.0),
                          std::fabs(C1->radius - 7.0), std::fabs(C2->radius - 7.0)});
        bool green = true;
        for (Shape* s : box.shapes) green = green && s->isFullyConstrained;
        if (worst >= 1e-5 || !green) printf("  %s: en kötü %.2e, yeşil %d\n", tag, worst, (int)green);
        check(worst < 1e-5 && green, tag);
    };
    verify(60, 40, 15, "60 × 40, d 15");
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    check(box.addLength(B, 80.0f), "Genişlik 60 → 80");
    verify(80, 40, 15, "Genişlik 80: delikler köşegeni izler");
    check(box.addLength(R, 30.0f), "Yükseklik 40 → 30");
    verify(80, 30, 15, "Yükseklik 30");
    check(box.addDistance(H1, CENTER_POINT_RING, B, START_POINT, GC_DISTANCE_DIRECT, 20.0f), "Köşe mesafesi 15 → 20 (alt delik)");
    check(box.addDistance(H2, CENTER_POINT_RING, R, END_POINT, GC_DISTANCE_DIRECT, 20.0f), "Köşe mesafesi 15 → 20 (üst delik)");
    verify(80, 30, 20, "d 20");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
    dxfRoundTripAssert(box, "diagonal_hole_plate_unified_coincident");
}

// 40. teknik resim — elips pencereli altıgen kapak (2026-11-13). Az denenen iki araç birlikte:
// Çokgen (kısıtlı bütün: köşeler çevrel dairede, ardışık Eş Uzunluk) ve Elips (merkez çakışıklığı,
// yarı eksen ölçüleri, merkezden eksene mesafe, merkez Simetri'si). Altıgen merkezi orijinde, alt kenar
// yatay, ağız F; E1 merkezi X ekseninde, Y eksenine d (sol), yarı eksenler a × b; E2 = E1'in Y'ye simetriği.
static void test_hex_cover_ellipse_windows() {
    printf("test_hex_cover_ellipse_windows\n");
    ShapeBox box;
    check(box.create_polygon(0.4, -0.3, 30.0 / std::cos(M_PI / 6) * 1.03, 6, 2.0f, 1, 1, 1), "Altıgen");
    std::vector<Line*> E;
    for (Shape* s : box.shapes) if (auto* l = dynamic_cast<Line*>(s)) if (!l->isConstruction) E.push_back(l);
    Ring* circ = nullptr; for (Shape* s : box.shapes) if (auto* g = dynamic_cast<Ring*>(s)) circ = g;
    Line* bot = E[0]; Line* top = E[0];
    for (Line* l : E) { if (l->y1 + l->y2 < bot->y1 + bot->y2) bot = l; if (l->y1 + l->y2 > top->y1 + top->y2) top = l; }
    check(circ && box.addCoincidentToAxis(CMC_ORIGIN, circ, CENTER_POINT_RING) && box.addHorizontal(bot) &&
          box.addDistance(top, START_POINT, bot, NONE, GC_DISTANCE_DIRECT, 60.0), "Merkez orijinde, alt kenar yatay, ağız 60");
    auto* E1 = box.create_ellipse(-11.3, 0.6, 8.4, 4.7, 2.0f, 64, 1, 1, 1);
    auto* E2 = box.create_ellipse(12.5, -0.8, 7.6, 5.3, 2.0f, 64, 1, 1, 1);
    check(E1 && E2, "Elipsler");
    if (!E1 || !E2) return;
    check(box.addCoincidentToAxis(CMC_AXIS_X, E1, CENTER_POINT_ELLIPSE) &&
          box.addDistance(E1, CENTER_POINT_ELLIPSE, nullptr, NONE, GC_DISTANCE_H, 12.0, CMC_AXIS_Y) &&
          box.addEllipseAxis(E1, RX_POINT, 8.0) && box.addEllipseAxis(E1, RY_POINT, 5.0), "E1: X ekseninde, Y'ye 12, 8 × 5");
    check(box.addSymmetric(E1, CENTER_POINT_ELLIPSE, E2, CENTER_POINT_ELLIPSE, nullptr, CMC_AXIS_Y) &&
          box.addEllipseAxis(E2, RX_POINT, 8.0) && box.addEllipseAxis(E2, RY_POINT, 5.0), "E2: E1'in Y'ye simetriği, 8 × 5");

    auto verify = [&](double F, double d, double a, double b, const char* tag) {
        box.pushState();
        double worst = 0;
        const double R = F / 2 / std::cos(M_PI / 6);
        // Alt kenar yatay ve merkez orijinde → köşeler 60k doğrultusunda (0°, 60°, …), R uzakta.
        for (Line* l : E) for (auto pr : {std::make_pair((double)l->x1, (double)l->y1), std::make_pair((double)l->x2, (double)l->y2)}) {
            double best = 1e9;
            for (int k = 0; k < 6; ++k) { const double t = (60 * k) * M_PI / 180;
                best = std::min(best, std::hypot(pr.first - R * std::cos(t), pr.second - R * std::sin(t))); }
            worst = std::max(worst, best);
        }
        worst = std::max({worst, std::fabs(circ->radius - R), std::fabs(circ->x) + std::fabs(circ->y)});
        // E1 hangi tarafta kurulduysa orada kalır (başlangıçta solda).
        worst = std::max({worst, std::fabs(E1->cx + d), std::fabs(E1->cy), std::fabs(E2->cx - d), std::fabs(E2->cy),
                          std::fabs(E1->rx - a), std::fabs(E1->ry - b), std::fabs(E2->rx - a), std::fabs(E2->ry - b)});
        bool green = true;
        for (Shape* s : box.shapes) if (!s->isConstruction) green = green && s->isFullyConstrained;
        if (worst >= 1e-7 || !green) printf("  %s: en kötü %.2e, yeşil %d\n", tag, worst, (int)green);
        check(worst < 1e-7 && green, tag);
    };
    verify(60, 12, 8, 5, "Ağız 60, d 12, 8 × 5");
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    GeometricConstraint mouth{}; bool found = false;
    for (const auto& g : box.geometricConstraints) if (g.type == GC_DISTANCE_DIRECT && approx(g.value, 60.0, 1e-6)) { mouth = g; found = true; }
    check(found && box.addDistance(mouth.shape, mouth.gripA, mouth.shapeB, mouth.gripB, GC_DISTANCE_DIRECT, 70.0), "Ağız 60 → 70");
    verify(70, 12, 8, 5, "Ağız 70: elipsler yerinde");
    check(box.addDistance(E1, CENTER_POINT_ELLIPSE, nullptr, NONE, GC_DISTANCE_H, 15.0, CMC_AXIS_Y), "d 12 → 15");
    verify(70, 15, 8, 5, "d 15: E2 simetrik izler");
    check(box.addEllipseAxis(E1, RX_POINT, 9.0) && box.addEllipseAxis(E2, RX_POINT, 9.0), "Yarı eksen 8 → 9");
    verify(70, 15, 9, 5, "9 × 5");
    // Elipsler birbirine değecek kadar büyütülemez mi? Kısıt yok — bu yalnız geometri; uyarı beklenmez.
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
    dxfRoundTripAssert(box, "hex_cover_ellipse_windows");
}

// 41. teknik resim — gergi kolu (2026-11-13). Yeni: parça orijine değil SABİT NOKTA'ya bağlı; Kesişim
// noktası ÇİZGİ ile DAİRE arasında (39'da iki çizgi). Göbek R12 merkezi Sabit Nokta (fx, fy); yardımcı
// eksen göbek merkezinden θ açıyla, boy L; ucunda R8; göbekle eş merkezli yardımcı R daire; eksen ile
// dairenin kesişim noktasına Ø6 delik merkezi Çakışık. Kuram: delik = f + R·(cos θ, sin θ), uç = f + L·(…).
static void test_tension_arm_fixed_point_line_circle_intersection() {
    printf("test_tension_arm_fixed_point_line_circle_intersection\n");
    ShapeBox box;
    auto* hub = box.create_ring(19.4, 15.6, 12.3, 2.0f, 64, 1, 1, 1);
    check(box.addFixedPoint(hub, CENTER_POINT_RING, 20.0, 15.0) && box.addRadius(hub, 12.0), "Göbek R12, merkez Sabit Nokta (20, 15)");
    auto* A = box.create_line(21.0, 14.0, 70.0, 49.0, 2.0f, 1, 1, 1);
    A->isConstruction = true;
    check(box.addCoincident(hub, CENTER_POINT_RING, A, START_POINT) && box.addAngle(A, nullptr, CMC_AXIS_X, 35.0) && box.addLength(A, 60.0),
          "Yardımcı eksen: 35°, boy 60");
    auto* tip = box.create_ring(68.0, 50.0, 7.6, 2.0f, 64, 1, 1, 1);
    check(box.addCoincident(A, END_POINT, tip, CENTER_POINT_RING) && box.addRadius(tip, 8.0), "Uç R8");
    auto* C = box.create_ring(21.0, 16.0, 38.0, 2.0f, 64, 1, 1, 1);
    C->isConstruction = true;
    check(box.addCoincident(hub, CENTER_POINT_RING, C, CENTER_POINT_RING) && box.addRadius(C, 40.0), "Yardımcı daire R40, göbekle eş merkezli");
    box.addIntersection(A, C);
    Point* P = nullptr;
    for (Shape* s : box.shapes) if (auto* p = dynamic_cast<Point*>(s)) if (box.isDerivedIntersectionPoint(s)) P = p;
    const double c35 = std::cos(35 * M_PI / 180), s35 = std::sin(35 * M_PI / 180);
    check(P && approx(P->x, 20 + 40 * c35, 1e-6) && approx(P->y, 15 + 40 * s35, 1e-6), "Kesişim noktası eksen ile dairede");
    if (!P) return;
    auto* K = box.create_ring(52.0, 38.0, 3.3, 2.0f, 64, 1, 1, 1);
    check(box.addRadius(K, 3.0) && box.addCoincident(K, CENTER_POINT_RING, P, BODY_POINT), "Ø6 delik merkezi kesişim noktasında");
    check(!box.isDerivedIntersectionPoint(P), "Nokta terfi etti");

    auto verify = [&](double fx, double fy, double thDeg, double L, double R, const char* tag) {
        box.pushState();
        const double c = std::cos(thDeg * M_PI / 180), s = std::sin(thDeg * M_PI / 180);
        double worst = 0;
        auto pt = [&](double x, double y, double ex, double ey) { worst = std::max({worst, std::fabs(x - ex), std::fabs(y - ey)}); };
        pt(hub->x, hub->y, fx, fy); pt(C->x, C->y, fx, fy); pt(A->x1, A->y1, fx, fy); pt(A->x2, A->y2, fx + L * c, fy + L * s);
        pt(tip->x, tip->y, fx + L * c, fy + L * s); pt(P->x, P->y, fx + R * c, fy + R * s); pt(K->x, K->y, fx + R * c, fy + R * s);
        worst = std::max({worst, std::fabs(hub->radius - 12.0), std::fabs(tip->radius - 8.0), std::fabs(C->radius - R), std::fabs(K->radius - 3.0)});
        bool green = true;
        for (Shape* sh : box.shapes) if (!sh->isConstruction) green = green && sh->isFullyConstrained;
        if (worst >= 1e-7 || !green) printf("  %s: en kötü %.2e, yeşil %d\n", tag, worst, (int)green);
        check(worst < 1e-7 && green, tag);
    };
    verify(20, 15, 35, 60, 40, "(20, 15) / 35° / 60 / R40");
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    check(box.addAngleFromUser(A, nullptr, CMC_AXIS_X, 50.0), "Açı 35° → 50°");
    verify(20, 15, 50, 60, 40, "50°: delik kesişimi izler");
    check(box.addFixedPoint(hub, CENTER_POINT_RING, 25.0, 10.0), "Sabit nokta (20, 15) → (25, 10)");
    verify(25, 10, 50, 60, 40, "(25, 10): bütün kol taşınır");
    check(box.addRadius(C, 45.0), "Yardımcı daire R40 → 45");
    verify(25, 10, 50, 60, 45, "R45: delik eksen boyunca kayar");
    check(box.addLength(A, 70.0), "Eksen 60 → 70");
    verify(25, 10, 50, 70, 45, "Boy 70");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    // R > boy: terfi eden nokta çizgiye "nokta üzerinde" ile bağlı ve bu kısıt SONSUZ doğruyu kullanır
    // (bilinçli; SolidWorks/FreeCAD'deki point-on-line ile aynı) — delik eksenin UZANTISINA, ucun ötesine
    // kayar, ret yok. (İlk test sürümü ret bekliyordu.)
    check(box.addRadius(C, 75.0), "R75 > boy 70: delik eksenin uzantısına kayar");
    verify(25, 10, 50, 70, 75, "R75: delik ucun ötesinde, eksen doğrultusunda");
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
    dxfRoundTripAssert(box, "tension_arm_fixed_point_line_circle_intersection");
}

// 42. teknik resim — paralelkenar kılavuz plakası (2026-11-14). Yeni: iki ÇİZGİ arasındaki açı (önceki
// açılar hep eksene), Paralel + Eş Uzunluk ile kurulan paralelkenar, ve KISITLAMA SİL ile tasarım
// değişikliği (sol kenarın boyu silinip yerine üst kenarın X eksenine yüksekliği). Taban P0 (0,0) –
// P1 (W,0), sol kenar P0–P3 tabanla θ; P2 = P3 + (W, 0). Kuram: P3 = (s cos θ, s sin θ) ya da yükseklik
// h verilince (h / tan θ, h).
static void test_parallelogram_plate_delete_constraint() {
    printf("test_parallelogram_plate_delete_constraint\n");
    ShapeBox box;
    auto* B = box.create_line(0.3, -0.2, 59.4, 0.6, 2.0f, 1, 1, 1);     // taban P0 → P1
    auto* R = box.create_line(59.4, 0.6, 71.0, 27.5, 2.0f, 1, 1, 1);    // sağ P1 → P2
    auto* T = box.create_line(71.0, 27.5, 9.6, 28.4, 2.0f, 1, 1, 1);    // üst P2 → P3
    auto* L = box.create_line(9.6, 28.4, 0.3, -0.2, 2.0f, 1, 1, 1);     // sol P3 → P0
    check(box.addCoincident(B, END_POINT, R, START_POINT) && box.addCoincident(R, END_POINT, T, START_POINT) &&
          box.addCoincident(T, END_POINT, L, START_POINT) && box.addCoincident(L, END_POINT, B, START_POINT), "Kapalı dörtgen");
    check(box.addCoincidentToAxis(CMC_ORIGIN, B, START_POINT) && box.addHorizontal(B) && box.addLength(B, 60.0) &&
          box.addLength(L, 30.0), "Taban orijinden yatay 60, sol kenar 30");
    check(box.addAngle(B, L, CMC_GRIP, 70.0), "Taban – sol kenar 70°");
    check(box.addParallel(T, B) && box.addEqualLength(T, B), "Üst kenar tabana Paralel + Eş Uzunluk");

    auto allGreen = [&]() { bool g = true; for (Shape* s : box.shapes) if (!s->isConstruction) g = g && s->isFullyConstrained; return g; };
    auto verify = [&](double W, double px, double py, const char* tag) {
        box.pushState();
        double worst = 0;
        auto pt = [&](double x, double y, double ex, double ey) { worst = std::max({worst, std::fabs(x - ex), std::fabs(y - ey)}); };
        pt(B->x1, B->y1, 0, 0); pt(B->x2, B->y2, W, 0); pt(R->x1, R->y1, W, 0); pt(R->x2, R->y2, px + W, py);
        pt(T->x1, T->y1, px + W, py); pt(T->x2, T->y2, px, py); pt(L->x1, L->y1, px, py); pt(L->x2, L->y2, 0, 0);
        const bool green = allGreen();
        if (worst >= 1e-7 || !green) printf("  %s: en kötü %.2e, yeşil %d\n", tag, worst, (int)green);
        check(worst < 1e-7 && green, tag);
    };
    const double d70 = 70 * M_PI / 180, d60 = 60 * M_PI / 180;
    verify(60, 30 * std::cos(d70), 30 * std::sin(d70), "60 / 30 / 70°");
    check(box.consumeConstraintWarning().empty(), "Uyarısız");

    auto indexOf = [&](GeometricConstraintType t, Shape* s) {
        for (int i = 0; i < (int)box.geometricConstraints.size(); ++i)
            if (box.geometricConstraints[i].type == t && box.geometricConstraints[i].shape == s) return i;
        return -1;
    };
    // Arayüzdeki Kısıtlama Sil: removeGeometricConstraintAt + pushState (GLES_Renderer).
    const std::string before = box.save();
    const int iLen = indexOf(GC_LENGTH, L);
    check(iLen >= 0 && box.removeGeometricConstraintAt(iLen), "Sol kenarın 30'u silinir");
    box.pushState();
    check(indexOf(GC_LENGTH, L) < 0, "Kısıt gitti");
    check(!allGreen() && !L->isFullyConstrained && B->isFullyConstrained, "Sol kenar serbestleşir, taban yeşil kalır");
    check(approx(L->x1, 30 * std::cos(d70), 1e-7) && approx(L->y1, 30 * std::sin(d70), 1e-7), "Silme geometriyi oynatmaz");
    // Geri al / yinele şekilleri YENİDEN yaratır: işaretçiler (oluşturma sırasıyla) yeniden alınır.
    auto refetch = [&]() {
        std::vector<Line*> v;
        for (Shape* s : box.shapes) if (auto* l = dynamic_cast<Line*>(s)) v.push_back(l);
        check(v.size() == 4, "Dört kenar");
        if (v.size() == 4) { B = v[0]; R = v[1]; T = v[2]; L = v[3]; }
    };
    box.undo(); refetch();
    check(box.save() == before && allGreen(), "Geri al: 30 döner, yeşil");
    box.redo(); refetch();
    check(indexOf(GC_LENGTH, L) < 0 && !allGreen(), "Yinele: yine silinmiş");

    check(box.addDistance(T, END_POINT, nullptr, NONE, GC_DISTANCE_V, 25.0, CMC_AXIS_X), "Yerine üst kenar X eksenine 25");
    verify(60, 25 / std::tan(d70), 25, "Yükseklik 25 / 70°");
    check(box.addAngleFromUser(B, L, CMC_GRIP, 60.0), "Açı 70° → 60°");
    verify(60, 25 / std::tan(d60), 25, "Yükseklik 25 / 60°");
    check(box.addLength(B, 80.0), "Taban 60 → 80");
    verify(80, 25 / std::tan(d60), 25, "Taban 80: üst kenar Eş Uzunluk ile izler");
    // Paralel silinince üst kenar dönebilir (Eş Uzunluk + yükseklik yalnız P3'ü tutar).
    const int iPar = indexOf(GC_PARALLEL, T);
    check(iPar >= 0 && box.removeGeometricConstraintAt(iPar), "Paralel silinir");
    box.pushState();
    check(!T->isFullyConstrained && !R->isFullyConstrained && L->isFullyConstrained, "Üst ve sağ kenar serbest, sol kenar yeşil");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
    dxfRoundTripAssert(box, "parallelogram_plate_delete_constraint");
}

// (1) Dönme SERBESTken ölçü yarıçapı BELİRLEMEZ — ve uygulama bunu yeşil GÖSTERMEZ.
static void test_hexagon_vertical_dimension_alone_leaves_rotation_free() {
    printf("test_hexagon_vertical_dimension_alone_leaves_rotation_free\n");
    ShapeBox box;
    HexScene h = buildHexPinnedAtOrigin(box);
    check(box.addDistance(h.top, h.topGrip, h.bottom, h.botGrip, GC_DISTANCE_V, 26.8f, CMC_GRIP),
          "Dikey mesafe ölçüsü verilebilmeli");
    box.consumeConstraintWarning();
    box.pushState();
    check(approx(hexMeasuredV(h), 26.8, 0.01), "Ölçü verildiği anda TAM oturmalı");

    ConstraintSolver::updateFullyConstrainedFlags(&box);
    int green = 0;
    for (Shape* sh : box.shapes) if (sh->isFullyConstrained) green++;
    check(green == 0, "DÖNME serbest olduğu için sahne TAM KISITLI SAYILMAMALI (yeşil değil)");

    // Kullanıcının yaptığı: daireyi gövdesinden sürükle → altıgen büyür.
    double r0 = h.circle->radius;
    DeviceDrag d = deviceDragBegin(box, h.circle, BODY_RING, h.circle->x + h.circle->radius, h.circle->y);
    for (int k = 1; k <= 25; k++) deviceDragFrame(d, h.circle->x + h.circle->radius + 2.0f, h.circle->y);
    check(h.circle->radius > r0 * 2.0, "Altıgen gerçekten BÜYÜR (kullanıcının gördüğü)");
    // ...ama ölçü İHLAL EDİLMEZ: çözücü dönmeyi kullanarak onu sağlıyor.
    check(approx(hexMeasuredV(h), 26.8, 0.1), "Ölçünün KENDİSİ yine de sağlanmış olmalı");
    dxfRoundTripAssert(box, "hexagon_vertical_dimension_alone_leaves_rotation_free");
}

// (2) Yatay kısıtları dönmeyi kilitler → sahne tam kısıtlı VE ölçü TAM oturur.
// Bu test, düzeltilen erken-çıkış hatasını doğrudan yakalar (düzeltme öncesi 27.10).
static void test_hexagon_horizontal_edges_lock_rotation_and_dimension_settles() {
    printf("test_hexagon_horizontal_edges_lock_rotation_and_dimension_settles\n");
    ShapeBox box;
    HexScene h = buildHexPinnedAtOrigin(box);
    check(box.addHorizontal(h.top),    "Üst kenara Yatay verilebilmeli");    box.consumeConstraintWarning();
    check(box.addHorizontal(h.bottom), "Alt kenara Yatay verilebilmeli");    box.consumeConstraintWarning();
    check(box.addDistance(h.top, h.topGrip, h.bottom, h.botGrip, GC_DISTANCE_V, 26.8f, CMC_GRIP),
          "Dikey mesafe ölçüsü verilebilmeli");
    box.consumeConstraintWarning();
    box.pushState();

    check(approx(hexMeasuredV(h), 26.8, 0.01),
          "Ölçü TAM oturmalı (düzeltme öncesi 27.10 kalıyordu)");
    // Düzgün altıgende karşılıklı yatay kenarların arası 2*r*sin(60°) = r*√3.
    check(approx(h.circle->radius, 26.8 / std::sqrt(3.0), 0.01),
          "Yarıçap ölçüden türeyen değere gitmeli");
    for (int i = 0; i < 6; i++) {
        auto* e = dynamic_cast<Line*>(box.shapes[i]);
        check(approx(lineLen(e), h.circle->radius, 0.02), "Kenarlar eşit ve yarıçapa eşit kalmalı");
    }

    ConstraintSolver::updateFullyConstrainedFlags(&box);
    int green = 0;
    for (Shape* sh : box.shapes) if (sh->isFullyConstrained) green++;
    check(green == (int)box.shapes.size(), "Sahne TAM KISITLI olmalı (kullanıcının gördüğü yeşil)");

    // Tam kısıtlı sahne TAŞINMAMALI — kullanıcının gördüğü davranış DOĞRUDUR.
    double r0 = h.circle->radius;
    DeviceDrag d = deviceDragBegin(box, h.circle, CENTER_POINT_RING, h.circle->x, h.circle->y);
    for (int k = 1; k <= 25; k++) deviceDragFrame(d, h.circle->x + 3.0f, h.circle->y + 3.0f);
    check(std::hypot(h.circle->x, h.circle->y) < 0.05, "Merkez orijinde ÇİVİLİ kalmalı");
    check(approx(h.circle->radius, r0, 0.02), "Yarıçap ölçüyle sabit kalmalı");
    check(approx(hexMeasuredV(h), 26.8, 0.05), "Ölçü sürükleme boyunca korunmalı");
    dxfRoundTripAssert(box, "hexagon_horizontal_edges_lock_rotation_and_dimension_settles");
}

static void test_fully_constrained_hexagon_does_not_budge_when_dragged() {
    printf("test_fully_constrained_hexagon_does_not_budge_when_dragged\n");
    ShapeBox box;
    HexScene h = buildUserFullyConstrainedHex(box);

    ConstraintSolver::updateFullyConstrainedFlags(&box);
    int green = 0;
    for (Shape* sh : box.shapes) if (sh->isFullyConstrained) green++;
    check(green == (int)box.shapes.size(), "Sahne TAM KISITLI olmalı");

    // Kullanıcının baktığı "köşedeki bir noktanın koordinatı".
    std::vector<double> before = sketchSnapshot(box);
    double cornerX = h.top->x2, cornerY = h.top->y2;

    // Üç ayrı sürükleme denemesi — kullanıcının yaptığı gibi.
    DeviceDrag d1 = deviceDragBegin(box, h.circle, CENTER_POINT_RING, h.circle->x, h.circle->y);
    for (int k = 1; k <= 25; k++) deviceDragFrame(d1, h.circle->x + 3.0f, h.circle->y + 3.0f);
    DeviceDrag d2 = deviceDragBegin(box, h.circle, BODY_RING, h.circle->x + h.circle->radius, h.circle->y);
    for (int k = 1; k <= 25; k++) deviceDragFrame(d2, h.circle->x + h.circle->radius + 2.0f, h.circle->y);
    DeviceDrag d3 = deviceDragBegin(box, h.top, BODY_LINE, h.top->x1, h.top->y1);
    for (int k = 1; k <= 25; k++) deviceDragFrame(d3, h.top->x1 + 2.0f, h.top->y1 + 2.0f);

    check(d1.rejected == 25 && d2.rejected == 25 && d3.rejected == 25,
          "Tam kısıtlı şekilde HER kare reddedilmeli");
    // ASIL İDDİA: sapma TAM SIFIR (kullanıcı 0.02 ölçmüştü).
    check(snapshotDiff(before, sketchSnapshot(box)) < 1e-9,
          "Sahne BİT BİT aynı kalmalı — hiçbir koordinat kıpırdamamalı");
    check(std::fabs(h.top->x2 - cornerX) < 1e-9 && std::fabs(h.top->y2 - cornerY) < 1e-9,
          "Kullanıcının baktığı köşe koordinatı DEĞİŞMEMELİ");
    check(approx(hexMeasuredV(h), 26.8, 0.01), "Ölçü de aynen korunmalı");
    dxfRoundTripAssert(box, "fully_constrained_hexagon_does_not_budge_when_dragged");
}

// ═══════════════════════════════════════════════════════════════════════════
// TAM KISITLILIK ARTIK ŞEKİL BAŞINA (2026-09-01, kullanıcı cihazda bildirdi)
//
// Kullanıcı: *"Altıgenin içine serbest bir çizgi çizip bu çizginin bir ucunu orijine
// çakışık yaptığımda altıgenin yeşil rengi beyaza dönüyor. Altıgeni taşımaya
// çalıştığımda yine kıpırdanıyor. Yeniden hesapla butonuna tıkladığımda altıgen yine
// yeşil olmuyor."*
//
// Kök neden: `updateFullyConstrainedFlags` bayrağı BİLEŞEN başına hesaplıyordu. Orijin
// pini altıgenin merkezini ve çizginin ucunu AYNI çakışıklık grubuna (dolayısıyla aynı
// bağlı bileşene) sokuyor; bileşende serbestlik (çizginin ÖTEKİ ucu) olduğu için
// altıgen de "eksik kısıtlı" işaretleniyordu. Bu yalnızca RENK sorunu değildi: aynı
// bayrak "tam kısıtlı şekil sürüklemede kıpırdamasın" kapısını da besliyor, yani
// kullanıcı kıpırtıyı da geri kazanıyordu. "Yeniden Hesapla" da düzeltmiyordu çünkü
// hesaplama zaten doğruydu — SINIFLANDIRMA yanlıştı.
//
// Düzeltme: J'nin SIFIR UZAYI çıkarılıyor (`movableUnknowns`) ve bir şekil, KENDİ
// kanallarının hiçbiri oynayamıyorsa tam kısıtlı sayılıyor.

static void test_free_line_pinned_to_origin_does_not_unlock_the_hexagon() {
    printf("test_free_line_pinned_to_origin_does_not_unlock_the_hexagon\n");
    ShapeBox box;
    HexScene h = buildUserFullyConstrainedHex(box);
    ConstraintSolver::updateFullyConstrainedFlags(&box);
    for (Shape* sh : box.shapes) check(sh->isFullyConstrained, "Altıgen başta TAM KISITLI olmalı");

    // Altıgenin İÇİNE serbest bir çizgi; BİR ucu orijine çakışık.
    //
    // CİHAZDAKİ YOL (ÖNEMLİ): Çakışıklık modunda ikinci dokunuş ORİJİNİ değil, orijinde
    // DURAN dairenin MERKEZ GRİP'ini seçer — grip araması eksen/orijin testinden ÖNCE
    // koşar (bkz. handleCoincidentMode'daki "eksen/orijin testinden ÖNCE çalışır"
    // yorumu; bu bilinçli, yoksa eksene çakışık bir nokta bir daha asla seçilemezdi).
    // Yani sonuç grip-grip çakışıklığıdır ve çizgi altıgenle AYNI bağlı bileşene girer.
    // `addCoincidentToAxis(CMC_ORIGIN, ...)` ile yazılan bir repro bu birleşmeyi
    // ÜRETMEZ (ayrı, tek üyeli bir pin grubu açar) — ölçüldü, belirti çıkmıyordu.
    auto* free1 = box.create_line(0, 0, 8, 5, 2.0f, 1, 1, 1);
    check(box.addCoincident(free1, START_POINT, h.circle, CENTER_POINT_RING),
          "Çizginin ucu altıgenin merkeziyle çakışık yapılabilmeli");
    box.consumeConstraintWarning();
    box.pushState();
    {
        std::vector<Shape*> sg;
        ConstraintSolver::collectSubgraph(&box, h.circle, sg);
        check(std::find(sg.begin(), sg.end(), (Shape*)free1) != sg.end(),
              "Çizgi altıgenle AYNI bağlı bileşende olmalı (senaryonun ön koşulu)");
    }
    ConstraintSolver::updateFullyConstrainedFlags(&box);

    // ASIL İDDİA: altıgenin şekilleri YEŞİL kalmalı, yalnızca serbest çizgi değil.
    for (Shape* sh : box.shapes) {
        if (sh == free1) check(!sh->isFullyConstrained, "SERBEST çizgi tam kısıtlı OLMAMALI");
        else              check(sh->isFullyConstrained, "Altıgen YEŞİL kalmalı (beyaza dönmemeli)");
    }

    // ...ve kıpırtı kapısı da çalışmaya devam etmeli.
    std::vector<double> before = sketchSnapshot(box);
    DeviceDrag d = deviceDragBegin(box, h.circle, CENTER_POINT_RING, h.circle->x, h.circle->y);
    for (int k = 1; k <= 25; k++) deviceDragFrame(d, h.circle->x + 3.0f, h.circle->y + 3.0f);
    check(d.rejected == 25, "Altıgen sürüklemesi HÂLÂ tümüyle reddedilmeli");
    check(snapshotDiff(before, sketchSnapshot(box)) < 1e-9, "Sahne BİT BİT aynı kalmalı");

    // Serbest çizgi ise hâlâ sürüklenebilmeli.
    float fx0 = free1->x2, fy0 = free1->y2;
    DeviceDrag d2 = deviceDragBegin(box, free1, END_POINT, free1->x2, free1->y2);
    for (int k = 1; k <= 20; k++) deviceDragFrame(d2, free1->x2 + 1.5f, free1->y2 + 1.0f);
    check(d2.rejected == 0, "SERBEST çizgi sürüklenebilmeli");
    check(std::hypot(free1->x2 - fx0, free1->y2 - fy0) > 5.0, "Serbest ucu gerçekten taşınmalı");
    check(std::hypot(free1->x1, free1->y1) < 1e-3, "Orijine çakışık uç ORİJİNDE kalmalı");
    // Altıgen bu sürüklemeden de ETKİLENMEMELİ.
    check(approx(hexMeasuredV(h), 26.8, 1e-2), "Altıgenin ölçüsü korunmalı");
    check(std::hypot(h.circle->x, h.circle->y) < 1e-3, "Altıgenin merkezi orijinde kalmalı");
    dxfRoundTripAssert(box, "free_line_pinned_to_origin_does_not_unlock_the_hexagon");
}

// ═══════════════════════════════════════════════════════════════════════════
// SLOT ÇÖKÜYORDU: ÇEMBER ÇİFTİ GAUGE'ı (2026-09-01, kullanıcı bildirdi)
//
// Kullanıcı: *"Slotun dairelerini eş yarıçap ile eşitledim, birinin merkezini X eksenine
// çakışık yaptım, yarıçap verdim, son olarak ikinci dairenin merkezini de X eksenine
// çakışık yaptım — oldu ama ekranda iki içi boş kırmızı daire boş duruyor."* ve ardından
// *"dairelerden birinin merkezinden sürüklediğimde slot kopuyor ve 'Kısıtlamalar
// birbiriyle çelişiyor' uyarısı veriyor."*
//
// ÖLÇÜLDÜ: ikinci pin İKİ DAİREYİ AYNI NOKTAYA getiriyordu (c1=c2=(116.36, 0), merkez
// arası 193 → 0). "İçi boş kırmızı daireler" ortada kalan TÜRETİLMİŞ kesişim noktaları,
// sürüklemedeki çelişki de sahnenin TEKİLLEŞMESİNİN sonucuydu.
//
// KÖK NEDEN — gauge serbestliği (kLineShrinkKeepWeight ile BİREBİR aynı sınıf):
// iki dairenin MERKEZ MESAFESİNİ hiçbir denklem görmüyor. Teğet residual'ı (|d| - r)
// ölçek-bağımsız, çapa terimi de serbest yönde ~0'a iniyor. Üstelik çökmüş durum
// MATEMATİKSEL OLARAK GEÇERLİ: iki çakışık daireye ortak teğet çizmek her zaman mümkün.
// Çözüm: YUMUŞAK, TEK YÖNLÜ bir "yakınlaşmaya direnç" satırı (kCirclePairShrinkKeepWeight).
//
// ► KAPSAM ŞARTI — EN AZ İKİ ORTAK TEĞET. Kural "ortak bir çizgiye teğet her daire çifti"
// olarak yazılınca perf testi PATLADI: orada 60 daire aynı raya teğet, C(60,2) = 1770 çift
// → 1770 yumuşak satır, test paketi 10 dakikada bitmedi. İki ortak teğet şartı slotu
// (kapalı şekil) rayda dizili dairelerden ayırıyor ve perf testini 19 ms'de bırakıyor.

// Kullanıcının sahnesi: EĞİK slot, sonra iki merkez de X eksenine çakışık.
static void test_diagonal_slot_keeps_its_length_when_both_centers_pinned() {
    printf("test_diagonal_slot_keeps_its_length_when_both_centers_pinned\n");
    ShapeBox box;
    const float r = 30.0f;
    auto* c1 = box.create_ring(0, 20, r, 2.0f, 64, 1, 1, 1);
    auto* c2 = box.create_ring(180, 90, r, 2.0f, 64, 1, 1, 1);
    double dx = 180.0, dy = 70.0, L = std::hypot(dx, dy), ux = dx/L, uy = dy/L, nx = -uy, ny = ux;
    auto mk = [&](double sg) {
        return box.create_line((float)(0 + nx*sg*r - ux*60), (float)(20 + ny*sg*r - uy*60),
                               (float)(180 + nx*sg*r + ux*60), (float)(90 + ny*sg*r + uy*60),
                               2.0f, 1, 1, 1);
    };
    auto* top = mk(+1); auto* bot = mk(-1);
    check(box.addTangent(top, c1) && box.addTangent(top, c2), "Üst çizgi iki daireye teğet");
    box.consumeConstraintWarning();
    check(box.addTangent(bot, c1) && box.addTangent(bot, c2), "Alt çizgi iki daireye teğet");
    box.consumeConstraintWarning();
    double d0 = std::hypot(c2->x - c1->x, c2->y - c1->y);
    check(approx(d0, L, 0.01), "Başta merkez arası ~193 olmalı");

    check(box.addCoincidentToAxis(CMC_AXIS_X, c1, CENTER_POINT_RING), "Birinci merkez X eksenine");
    box.consumeConstraintWarning();
    check(box.addRadius(c1, r), "Yarıçap ölçüsü");                     box.consumeConstraintWarning();
    check(box.addEqualRadius(c1, c2), "Eş yarıçap");                   box.consumeConstraintWarning();
    check(box.addCoincidentToAxis(CMC_AXIS_X, c2, CENTER_POINT_RING), "İkinci merkez X eksenine");
    box.consumeConstraintWarning();

    check(approx(c1->y, 0.0, 0.05) && approx(c2->y, 0.0, 0.05), "İki merkez de X ekseninde olmalı");
    double d1 = std::hypot(c2->x - c1->x, c2->y - c1->y);
    check(d1 > 150.0, "SLOT ÇÖKMEMELİ (düzeltme öncesi merkez arası 0'a iniyordu)");
    check(approx(d1, d0, 1.0), "Slot BOYUNU korumalı — yalnızca yatay konuma dönmeli");
    check(approx(c1->radius, r, 0.05) && approx(c2->radius, r, 0.05), "Yarıçaplar korunmalı");
    // Teğetlikler hâlâ GERÇEKTEN sağlanmalı.
    check(approx(perpDist(c1->x, c1->y, top), r, 0.5) && approx(perpDist(c2->x, c2->y, top), r, 0.5),
          "Üst çizgi iki daireye de teğet kalmalı");
    check(approx(perpDist(c1->x, c1->y, bot), r, 0.5) && approx(perpDist(c2->x, c2->y, bot), r, 0.5),
          "Alt çizgi iki daireye de teğet kalmalı");

    // Ve merkezden sürükleme artık çelişki vermemeli (sahne tekil değil).
    DeviceDrag d = deviceDragBegin(box, c1, CENTER_POINT_RING, c1->x, c1->y);
    for (int k = 1; k <= 15; k++) deviceDragFrame(d, c1->x - 6.0f, c1->y);
    check(d.rejected == 0, "Merkezden sürükleme ÇELİŞKİ vermemeli");
    check(std::hypot(c2->x - c1->x, c2->y - c1->y) > 150.0, "Sürüklemede de slot çökmemeli");
    dxfRoundTripAssert(box, "diagonal_slot_keeps_its_length_when_both_centers_pinned");
}

// Tercih TEK YÖNLÜ: slot daireleri bilerek UZAKLAŞTIRILABİLMELİ.
static void test_slot_circles_can_still_be_pulled_apart() {
    printf("test_slot_circles_can_still_be_pulled_apart\n");
    ShapeBox box;
    const float r = 30.0f;
    auto* c1 = box.create_ring(0, 0, r, 2.0f, 64, 1, 1, 1);
    auto* c2 = box.create_ring(200, 0, r, 2.0f, 64, 1, 1, 1);
    auto* top = box.create_line(-60, r, 260, r, 2.0f, 1, 1, 1);
    auto* bot = box.create_line(-60, -r, 260, -r, 2.0f, 1, 1, 1);
    box.addTangent(top, c1); box.addTangent(top, c2);
    box.addTangent(bot, c1); box.addTangent(bot, c2); box.consumeConstraintWarning();
    double d0 = std::hypot(c2->x - c1->x, c2->y - c1->y);

    DeviceDrag d = deviceDragBegin(box, c2, CENTER_POINT_RING, c2->x, c2->y);
    for (int k = 1; k <= 20; k++) deviceDragFrame(d, c2->x + 8.0f, c2->y);
    double d1 = std::hypot(c2->x - c1->x, c2->y - c1->y);
    check(d1 > d0 + 100.0, "Slot UZATILABİLMELİ (tercih tek yönlü)");
    check(approx(perpDist(c2->x, c2->y, top), r, 0.5), "Teğetlik korunmalı");
    dxfRoundTripAssert(box, "slot_circles_can_still_be_pulled_apart");
}

// Yarıçap KISITI YOKKEN çökme başka yönde: mesafe 180'de kalıyor ama yarıçaplar
// 30 → 0.00'a iniyor; kullanıcı yine "x ekseni üzerinde tek çizgi" görüyor.
static void test_undimensioned_tilted_slot_rejected_before_radii_vanish() {
    printf("test_undimensioned_tilted_slot_rejected_before_radii_vanish\n");
    ShapeBox box;
    SlotRig s = buildTrimmedSlot(box, 45.0, 30, 180, /*dimensioned=*/false);
    check(box.addCoincidentToAxis(CMC_AXIS_X, s.a1, CENTER_POINT_ARC), "1. merkez eksene gelmeli");
    box.consumeConstraintWarning();
    check(!box.addCoincidentToAxis(CMC_AXIS_X, s.a2, CENTER_POINT_ARC),
          "Ölçüsüz eğik slotta 2. pin REDDEDİLMELİ");
    check(box.consumeConstraintWarning().find("yok ederdi") != std::string::npos,
          "Uyarı sebebi açıklamalı");
    check(s.a1->getRadius() > 15.0f, "1. yay YOK OLMAMALI");
    check(s.a2->getRadius() > 15.0f, "2. yay YOK OLMAMALI");
    dxfRoundTripAssert(box, "undimensioned_tilted_slot_rejected_before_radii_vanish");
}

// 21 derece, ÖLÇÜSÜZ: yay dördüncü kanalını kazandıktan sonra (2026-09-02) bu da
// hizalanabiliyor. Yaylar korunmalı — ölçü olmadığı için yarıçap bir miktar
// değişebilir ama YOK OLMAMALI.
static void test_undimensioned_moderately_tilted_slot_keeps_arcs() {
    printf("test_undimensioned_moderately_tilted_slot_keeps_arcs\n");
    ShapeBox box;
    SlotRig s = buildTrimmedSlot(box, 21.25, 30, 180, /*dimensioned=*/false);
    check(box.addCoincidentToAxis(CMC_AXIS_X, s.a1, CENTER_POINT_ARC), "1. merkez eksene gelmeli");
    box.consumeConstraintWarning();
    // 2026-09-02: eskiden REDDEDİLİYORDU (yay dönemiyordu); artık hizalanmalı.
    check(box.addCoincidentToAxis(CMC_AXIS_X, s.a2, CENTER_POINT_ARC), "2. pin artık KABUL edilmeli");
    box.consumeConstraintWarning();
    check(s.a1->getRadius() > 15.0f && s.a2->getRadius() > 15.0f, "Yaylar KORUNMALI");
    dxfRoundTripAssert(box, "undimensioned_moderately_tilted_slot_keeps_arcs");
}

// 10. teknik resim (2026-11-07): L braket, iç köşe R4 + dış köşe R12 (eş merkezli
// oluşuyor) + kullanıcının eklediği ARTIK Eş Merkezli. Kalınlık 8 → 10 bununla çelişir.
// Eskiden kabul ediliyordu: alt kenar 0.29 eğildi, yaylar eş merkezliliği kaybetti, her
// şey YEŞİL kaldı. Eş Merkezli olmadan aynı düzenleme MEŞRU: iç yay (12, 14)'e gider.
static const char* kLBracketScene = R"JSON({"coincident":[{"members":[{"index":0,"type":"END_POINT"},{"index":1,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":3,"type":"END_POINT"},{"index":4,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":4,"type":"END_POINT"},{"index":5,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":7,"type":"BODY_POINT"}],"pin":"ORIGIN"},{"members":[{"index":6,"type":"END_POINT"},{"index":2,"type":"END_POINT"}],"pin":"GRIP"},{"members":[{"index":6,"type":"START_POINT"},{"index":3,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":8,"type":"END_POINT"},{"index":0,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":8,"type":"START_POINT"},{"index":5,"type":"END_POINT"}],"pin":"GRIP"},{"members":[{"index":10,"type":"START_POINT"},{"index":2,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":10,"type":"END_POINT"},{"index":1,"type":"END_POINT"}],"pin":"GRIP"}],"geometric":[{"index":0,"type":"horizontal"},{"index":2,"type":"horizontal"},{"index":4,"type":"horizontal"},{"index":1,"type":"vertical"},{"index":3,"type":"vertical"},{"index":5,"type":"vertical"},{"axisRef":"GRIP","gripA":"BODY_POINT","gripB":"END_POINT","index":7,"indexB":0,"labelOffset":3.0,"type":"distance_direct","value":60.0},{"axisRef":"GRIP","gripA":"BODY_POINT","gripB":"START_POINT","index":7,"indexB":5,"labelOffset":-2.0,"type":"distance_direct","value":40.0},{"axisRef":"GRIP","gripA":"BODY_POINT","gripB":"START_POINT","index":9,"indexB":1,"labelOffset":-0.4000000059604645,"type":"distance_direct","value":8.0},{"index":4,"type":"length","value":8.0},{"index":6,"indexB":2,"type":"tangent"},{"index":6,"indexB":3,"type":"tangent"},{"index":6,"type":"radius","value":4.0},{"gripA":"BODY_POINT","index":7,"indexB":0,"type":"point_on_shape"},{"gripA":"BODY_POINT","index":7,"indexB":5,"type":"point_on_shape"},{"index":8,"indexB":0,"type":"tangent"},{"index":8,"indexB":5,"type":"tangent"},{"index":8,"type":"radius","value":12.0},{"gripA":"BODY_POINT","index":9,"indexB":2,"type":"point_on_shape"},{"gripA":"BODY_POINT","index":9,"indexB":1,"type":"point_on_shape"},{"index":10,"type":"length","value":2.8284270763397217},{"axisRef":"GRIP","index":2,"indexB":10,"type":"angle","value":135.0},{"axisRef":"GRIP","index":1,"indexB":10,"type":"angle","value":225.0},{"index":6,"indexB":8,"type":"concentric"}],"intersections":[],"shapes":[{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":12.0,"x2":60.0,"y1":1.904407076480652e-09,"y2":5.8126982338535527e-08},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":60.0,"x2":60.0,"y1":5.5739459270398584e-08,"y2":6.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":58.0,"x2":12.000000953674316,"y1":8.0,"y2":8.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":8.0,"x2":8.0,"y1":12.0,"y2":40.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":8.0,"x2":3.571328477391944e-08,"y1":40.0,"y2":40.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":6.004106722912184e-08,"x2":-9.932871414264355e-09,"y1":40.0,"y2":12.0},{"b":0.699999988079071,"cx":12.0,"cy":12.0,"ex":12.0,"ey":8.0,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":8.0,"sy":12.0,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":true,"r":0.699999988079071,"s":1.5,"type":"Point","x":-1.9971077236391466e-08,"y":-6.048446632433979e-09},{"b":0.699999988079071,"cx":12.0,"cy":12.0,"ex":12.0,"ey":0.0,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":0.0,"sy":11.999999046325684,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":true,"r":0.699999988079071,"s":1.5,"type":"Point","x":60.0,"y":8.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":true,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":58.0,"x2":60.0,"y1":8.0,"y2":6.0}]})JSON";

static void test_bracket_thickness_edit_conflicting_with_concentric_is_rejected() {
    printf("test_bracket_thickness_edit_conflicting_with_concentric_is_rejected\n");
    for (int withConc = 1; withConc >= 0; --withConc) {
        ShapeBox box;
        check(box.load(kLBracketScene), "L braket sahnesi yüklenmeli");
        if (!withConc)
            for (size_t i = 0; i < box.geometricConstraints.size(); ++i)
                if (box.geometricConstraints[i].type == GC_CONCENTRIC) { box.removeGeometricConstraintAt((int)i); break; }
        box.consumeConstraintWarning();
        GeometricConstraint t{};
        for (const auto& gc : box.geometricConstraints)
            if (gc.type == GC_DISTANCE_DIRECT && approx(gc.value, 8.0, 1e-6)) t = gc;
        auto* bottom = dynamic_cast<Line*>(box.shapes[0]);
        auto* inner  = dynamic_cast<Arc*>(box.shapes[6]);
        auto* outer  = dynamic_cast<Arc*>(box.shapes[8]);
        const bool ok = box.addDistance(t.shape, t.gripA, t.shapeB, t.gripB, GC_DISTANCE_DIRECT, 10.0f, t.axisRef);
        const std::string warn = box.consumeConstraintWarning();
        check(approx(bottom->y1, 0.0, 1e-5) && approx(bottom->y2, 0.0, 1e-5), "Alt kenar yatay ve yerinde kalmalı");
        check(approx(outer->getCenterX(), 12.0, 1e-4) && approx(outer->getCenterY(), 12.0, 1e-4), "Dış yay merkezi (12, 12)");
        if (withConc) {
            check(!ok && !warn.empty(), "Eş Merkezli ile çelişen kalınlık REDDEDİLMELİ ve bildirilmeli");
            check(approx(inner->getCenterX(), 12.0, 1e-4) && approx(inner->getCenterY(), 12.0, 1e-4),
                  "İç yay eş merkezli kalmalı (geometri geri alındı)");
        } else {
            check(ok && warn.empty(), "Eş Merkezli yokken kalınlık 10 meşru");
            check(approx(inner->getCenterX(), 12.0, 1e-4) && approx(inner->getCenterY(), 14.0, 1e-4),
                  "İç yay (12, 14)'e gitmeli");
        }
        dxfRoundTripAssert(box, std::string("bracket_thickness_edit ") + (withConc ? "Eş Merkezli (ret)" : "Eş Merkezsiz"));
    }
}

static void test_undimensioned_flat_slot_still_pins() {
    printf("test_undimensioned_flat_slot_still_pins\n");
    ShapeBox box;
    SlotRig s = buildTrimmedSlot(box, 0.0, 30, 180, /*dimensioned=*/false);
    check(box.addCoincidentToAxis(CMC_AXIS_X, s.a1, CENTER_POINT_ARC), "1. merkez eksene gelmeli");
    check(box.addCoincidentToAxis(CMC_AXIS_X, s.a2, CENTER_POINT_ARC), "2. merkez eksene gelmeli");
    check(box.consumeConstraintWarning().empty(), "Uyarı olmamalı");
    check(approx(slotSpan(s), 180.0, 1.0), "Boy korunmalı");
    check(approx(s.a1->getRadius(), 30.0, 1.0), "Yarıçap korunmalı");
    dxfRoundTripAssert(box, "undimensioned_flat_slot_still_pins");
}

// 8. teknik resim (2026-11-07): Ø120 flanş, Ø50 orta delik, PCD Ø90 (yardımcı) üzerinde
// 6×Ø10 delik. Cihazdaki sahne: ilk delik merkezi PCD üzerinde + Y eksenine pinli → tam
// kısıtlı. KULLANICI KARARI: Döndür'e toplam adet + "tam tur" → DAİRESEL DİZİ, kopyalar
// orijinale bağlı. Eskiden kopya bağımsızdı ve her delik ~7 elle işlem istiyordu.
static const char* kFlangeScene = R"JSON({"coincident":[{"members":[{"index":2,"type":"CENTER_POINT_RING"}],"pin":"ORIGIN"},{"members":[{"index":3,"type":"CENTER_POINT_RING"}],"pin":"AXIS_Y"}],"geometric":[{"index":0,"type":"radius","value":60.0},{"index":1,"type":"radius","value":25.0},{"index":2,"type":"radius","value":45.0},{"index":3,"type":"radius","value":5.0},{"index":2,"indexB":0,"type":"concentric"},{"index":2,"indexB":1,"type":"concentric"},{"gripA":"CENTER_POINT_RING","index":3,"indexB":2,"type":"point_on_shape"}],"intersections":[],"shapes":[{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"radius":60.0,"segments":64,"thickness":1.0,"type":"Ring","x":0.0,"y":0.0},{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"radius":25.0,"segments":64,"thickness":1.0,"type":"Ring","x":0.0,"y":0.0},{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":true,"r":0.699999988079071,"radius":45.0,"segments":64,"thickness":1.0,"type":"Ring","x":0.0,"y":0.0},{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"radius":5.0,"segments":64,"thickness":1.0,"type":"Ring","x":0.0,"y":45.0}]})JSON";

static void test_flange_polar_hole_pattern() {
    printf("test_flange_polar_hole_pattern\n");
    auto holesOf = [](const ShapeBox& b, Ring* first) {
        std::vector<Ring*> hs;
        for (Shape* s : b.shapes) if (auto* r = dynamic_cast<Ring*>(s))
            if (!r->isConstruction && (r == first || b.hasGeometricConstraintPair(first, r, GC_EQUAL_RADIUS)))
                hs.push_back(r);
        return hs;
    };
    // k. delik merkezi: (0, R) noktasının k·adım CCW döndürülmüşü.
    auto holesAt = [](const std::vector<Ring*>& hs, double R, double stepDeg, double rad, double tol) {
        bool ok = true;
        for (size_t k = 0; k < hs.size(); ++k) {
            double a = (90.0 + stepDeg * k) * M_PI / 180.0;
            ok = ok && approx(hs[k]->x, R * std::cos(a), tol) && approx(hs[k]->y, R * std::sin(a), tol) &&
                 approx(hs[k]->radius, rad, tol);
        }
        return ok;
    };
    auto allGreen = [](ShapeBox& b) {
        ConstraintSolver::updateFullyConstrainedFlags(&b);
        int n = 0;
        for (Shape* s : b.shapes) if (!s->isFullyConstrained) ++n;
        return n == 0;
    };

    {   // Tam tur, 6 adet, pivot = orijindeki merkez grip'i (cihazdaki dokunuş).
        ShapeBox box;
        check(box.load(kFlangeScene), "Flanş sahnesi yüklenmeli");
        box.pushState();
        auto* hole = dynamic_cast<Ring*>(box.shapes[3]);
        auto* pcd  = dynamic_cast<Ring*>(box.shapes[2]);
        check(allGreen(box), "Ön koşul: ilk delik ile tam kısıtlı");
        const int before = (int)box.shapes.size();
        check(box.rotateAt(hole, 0.0f, 0.0f, 360.0 / 6.0, 6), "6'lı dairesel dizi kurulmalı");
        box.consumeConstraintWarning();
        auto hs = holesOf(box, hole);
        check(hs.size() == 6, "6 delik (orijinal + 5 kopya)");
        check(realShapeCount(box) == 2 + 6, "Gerçek şekiller: dış, orta delik, 6 delik");
        check(holesAt(hs, 45.0, 60.0, 5.0, 1e-4), "Delikler PCD üzerinde 60° aralıkla, r5");
        check(allGreen(box), "Kopyalar da TAM kısıtlı doğmalı");

        // PCD ve delik çapını BİR KEZ düzenlemek bütün diziyi taşır.
        check(box.addRadius(pcd, 50.0f), "PCD 45 → 50");
        box.consumeConstraintWarning();
        check(holesAt(hs, 50.0, 60.0, 5.0, 1e-4), "Bütün delikler yeni PCD'ye taşınmalı");
        check(box.addRadius(hole, 6.0f), "Delik r5 → r6");
        box.consumeConstraintWarning();
        check(holesAt(hs, 50.0, 60.0, 6.0, 1e-4), "Bütün deliklerin yarıçapı izlemeli");
        check(allGreen(box), "Düzenlemeden sonra da tam kısıtlı");

        // Kaydet/yükle.
        ShapeBox loaded;
        check(loaded.load(box.save()), "Dizili flanş yüklenebilmeli");
        check(loaded.geometricConstraints.size() == box.geometricConstraints.size(),
              "Kısıt sayısı round-trip'te aynı");
        loaded.recalculateAll();
        auto* lh = dynamic_cast<Ring*>(loaded.shapes[3]);
        check(lh && holesAt(holesOf(loaded, lh), 50.0, 60.0, 6.0, 1e-4), "Yüklenen dizi yerinde");

        dxfRoundTripAssert(box, "flange_polar_hole_pattern 6'lı dizi");
        dxfRoundTripAssert(loaded, "flange_polar_hole_pattern 6'lı dizi (yüklenmiş)");
        box.undo(); box.undo(); box.undo();
        check((int)box.shapes.size() == before, "Undo diziyi (omurgalarıyla) kaldırmalı");
    }
    {   // 7 delik: adım double'da 360/7 — her kopya tam yerinde (birikme yok).
        ShapeBox box;
        check(box.load(kFlangeScene), "Flanş sahnesi yüklenmeli");
        auto* hole = dynamic_cast<Ring*>(box.shapes[3]);
        check(box.rotateAt(hole, 0.0f, 0.0f, 360.0 / 7.0, 7), "7'li dairesel dizi");
        box.consumeConstraintWarning();
        auto hs = holesOf(box, hole);
        check(hs.size() == 7 && holesAt(hs, 45.0, 360.0 / 7.0, 5.0, 1e-4), "7 delik tam 360/7 aralıkla");
        check(allGreen(box), "7'li dizi tam kısıtlı");
        dxfRoundTripAssert(box, "flange_polar_hole_pattern 7'li dizi");
    }
    {   // Üst üste binen dizi reddedilir, sahne değişmez.
        ShapeBox box;
        check(box.load(kFlangeScene), "Flanş sahnesi yüklenmeli");
        auto* hole = dynamic_cast<Ring*>(box.shapes[3]);
        const size_t n = box.shapes.size(), g = box.geometricConstraints.size();
        check(!box.rotateAt(hole, 0.0f, 0.0f, 60.0, 7), "60° × 7 kopyayı orijinalin üstüne düşürür → ret");
        box.consumeConstraintWarning();
        check(box.shapes.size() == n && box.geometricConstraints.size() == g, "Ret sahneyi değiştirmemeli");
    }
    {   // Grip'siz pivot: yardımcı pivot noktası açılır, dizi onunla birlikte taşınır.
        ShapeBox box;
        auto* r = box.create_ring(30, 0, 4, 1.0f, 32, 1, 1, 1);
        check(box.rotateAt(r, 10.0f, 0.0f, 90.0, 4), "Boş noktada pivotlu 4'lü dizi");
        box.consumeConstraintWarning();
        Point* pv = nullptr;
        for (Shape* s : box.shapes) if (auto* p = dynamic_cast<Point*>(s)) pv = p;
        check(pv && pv->isConstruction && approx(pv->x, 10.0, 1e-4) && approx(pv->y, 0.0, 1e-4),
              "Pivotta yardımcı nokta");
        auto hs = holesOf(box, r);
        check(hs.size() == 4, "4 örnek");
        if (pv && hs.size() == 4) {
            check(approx(hs[1]->x, 10.0, 1e-4) && approx(hs[1]->y, 20.0, 1e-4), "90°: (10,20)");
            check(approx(hs[2]->x, -10.0, 1e-4) && approx(hs[2]->y, 0.0, 1e-4), "180°: (-10,0)");
            check(approx(hs[3]->x, 10.0, 1e-4) && approx(hs[3]->y, -20.0, 1e-4), "270°: (10,-20)");
            check(box.addFixedPoint(pv, BODY_POINT, 0.0f, 0.0f), "Pivot orijine sabitlenebilmeli");
            box.consumeConstraintWarning();
            for (size_t k = 1; k < 4; ++k)
                check(approx(std::hypot(hs[k]->x - pv->x, hs[k]->y - pv->y),
                             std::hypot(hs[0]->x - pv->x, hs[0]->y - pv->y), 1e-3),
                      "Kopyalar pivottan orijinalle eşit uzaklıkta kalmalı");
        }
        dxfRoundTripAssert(box, "flange_polar_hole_pattern yardımcı pivot");
    }
}

void register_part_drawings() {
    RUN(test_flange_polar_hole_pattern);
    RUN(test_bracket_thickness_edit_conflicting_with_concentric_is_rejected);
    RUN(test_flange_plate_builds_fully_constrained);
    RUN(test_slot_two_circles_two_tangent_lines_solves);
    RUN(test_cam_profile_unequal_tangents);
    RUN(test_dovetail_acute_corner_angle);
    RUN(test_curved_slot_internal_tangents);
    RUN(test_rocker_arm_mixed_arc_tangents);
    RUN(test_diagonal_hole_plate_unified_coincident);
    RUN(test_hex_cover_ellipse_windows);
    RUN(test_tension_arm_fixed_point_line_circle_intersection);
    RUN(test_parallelogram_plate_delete_constraint);
    RUN(test_hexagon_vertical_dimension_alone_leaves_rotation_free);
    RUN(test_hexagon_horizontal_edges_lock_rotation_and_dimension_settles);
    RUN(test_fully_constrained_hexagon_does_not_budge_when_dragged);
    RUN(test_free_line_pinned_to_origin_does_not_unlock_the_hexagon);
    RUN(test_diagonal_slot_keeps_its_length_when_both_centers_pinned);
    RUN(test_slot_circles_can_still_be_pulled_apart);
    RUN(test_undimensioned_flat_slot_still_pins);
    RUN(test_undimensioned_moderately_tilted_slot_keeps_arcs);
    RUN(test_undimensioned_tilted_slot_rejected_before_radii_vanish);
}
