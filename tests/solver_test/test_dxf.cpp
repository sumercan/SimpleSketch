// test_dxf.cpp — DXF DIŞA AKTARMA (2026-11-27, storage/DxfExporter). Dışa aktarılan metin geri ayrıştırılır:
// sayılar bit bit aynı, yay uçları (CW çizilmiş yay dahil) gerçek uçlarla örtüşüyor, yardımcı geometri ve kesişimden
// türetilen noktalar yok, elips çokluçizgisinin kiriş hatası kEllipseChordTol altında, DXF yapısı (SECTION/ENDSEC/EOF) düzgün.
#include "ui_session.h"
#include "dxf_roundtrip.h"
#include "../../app/src/main/cpp/storage/DxfExporter.h"
#include <sstream>
#include <set>
#include <fstream>


static void test_dxf_export_geometry_exact() {
    printf("test_dxf_export_geometry_exact\n");
    ShapeBox box;
    Line* l = box.create_line(1.0 / 3.0, -2.718281828459045, 40.123456789012345, 7.0, 2.0f, 1, 1, 1);
    // CCW yay: 10°'den 100°'ye; CW çizilmiş (süpürme negatif) yay: uygulama CCW saklar — uçlar örtüşmeli
    Arc* a = box.create_arc(5, 5, 5 + 12 * std::cos(0.1745329), 5 + 12 * std::sin(0.1745329), 5 + 12 * std::cos(1.745329), 5 + 12 * std::sin(1.745329), 2.0f, 1, 1, 1);
    Ring* r = box.create_ring(-30.5, 20.25, 7.125f, 2.0f, 64, 1, 1, 1);
    Line* cons = box.create_line(-50, -50, 50, 50, 2.0f, 1, 1, 1);
    cons->isConstruction = true;
    Line* l2 = box.create_line(20, -10, 20, 20, 2.0f, 1, 1, 1);   // l'yi keser → türetilmiş kesişim noktası
    box.addIntersection(l, l2);   // Kesişim aracının yaptığı: türetilmiş nokta (dışa aktarılmamalı)
    int derivedPts = 0; for (auto& rec : box.intersectionRecords) derivedPts += (int)rec.resultPoints.size();

    bool structOk = false;
    const std::string dxf = DxfExporter::toDxf(&box);
    std::vector<DxfEnt> ents = parseEntities(dxf, &structOk);
    check(structOk && dxf.find("AC1009") != std::string::npos, "DXF: R12 yapısı (HEADER/ENTITIES/EOF)");
    int nLine = 0, nArc = 0, nCircle = 0, nPoint = 0;
    for (auto& e : ents) { nLine += e.type == "LINE"; nArc += e.type == "ARC"; nCircle += e.type == "CIRCLE"; nPoint += e.type == "POINT"; }
    check(nLine == 2 && nArc == 1 && nCircle == 1, "DXF: 2 çizgi, 1 yay, 1 daire (yardımcı çizgi yok): " +
          std::to_string(nLine) + "/" + std::to_string(nArc) + "/" + std::to_string(nCircle));
    printf("  %d varlık; türetilmiş kesişim noktası %d (yazılmamalı)\n", (int)ents.size(), derivedPts);
    check(derivedPts > 0, "DXF: sahnede türetilmiş kesişim noktası var (test anlamlı)");
    check(nPoint == 0, "DXF: kesişimden türetilen noktalar yazılmadı (" + std::to_string(derivedPts) + " türetilmiş vardı)");
    for (auto& e : ents) {
        if (e.type == "LINE" && gval(e, 10) != l2->x1)
            check(gval(e, 10) == l->x1 && gval(e, 20) == l->y1 && gval(e, 11) == l->x2 && gval(e, 21) == l->y2,
                  "DXF: çizgi uçları bit bit aynı (%.17g)");
        if (e.type == "CIRCLE")
            check(gval(e, 10) == r->x && gval(e, 20) == r->y && gval(e, 40) == r->radius, "DXF: daire bit bit aynı");
        if (e.type == "ARC") {
            const double cx = gval(e, 10), cy = gval(e, 20), R = gval(e, 40), a0 = gval(e, 50) * M_PI / 180, a1 = gval(e, 51) * M_PI / 180;
            double sx, sy, ex, ey;
            box.getGripPosition(a, START_POINT, sx, sy); box.getGripPosition(a, END_POINT, ex, ey);
            const double d0 = std::hypot(cx + R * std::cos(a0) - sx, cy + R * std::sin(a0) - sy);
            const double d1 = std::hypot(cx + R * std::cos(a1) - ex, cy + R * std::sin(a1) - ey);
            check(cx == a->getCenterX() && cy == a->getCenterY() && R == a->getRadius() && d0 < 1e-12 && d1 < 1e-12,
                  "DXF: yay merkez/yarıçap bit bit, uçlar 1e-12 içinde (" + std::to_string(std::max(d0, d1)) + ")");
        }
    }
}

// Arayüzden CW (saat yönünde) çizilen yay: uygulama tümleyen CCW yayı kurar; DXF de AYNI yayı (orta noktası dahil) vermeli.
static void test_dxf_export_arc_drawn_clockwise() {
    printf("test_dxf_export_arc_drawn_clockwise\n");
    ShapeBox box; UiSession s(box, false);
    fuzzArc(s, 10, 10, 20, 120, -80);
    Arc* a = lastArcOf(box);
    if (!a) { check(false, "DXF CW yay: yay çizilmedi"); return; }
    bool ok = false;
    std::vector<DxfEnt> ents = parseEntities(DxfExporter::toDxf(&box), &ok);
    const IntersectionData d = a->getIntersectionData();
    const double tm = d.arc.startAngle + d.arc.sweepAngle / 2;
    for (auto& e : ents) if (e.type == "ARC") {
        double a0 = gval(e, 50), a1 = gval(e, 51);
        double sweep = std::fmod(a1 - a0 + 720.0, 360.0);
        const double mid = (a0 + sweep / 2) * M_PI / 180;
        const double dm = std::hypot(std::cos(mid) - std::cos(tm), std::sin(mid) - std::sin(tm));
        check(dm < 1e-12 && std::fabs(sweep * M_PI / 180 - std::fabs(d.arc.sweepAngle)) < 1e-12,
              "DXF CW yay: aynı yay (orta nokta ve süpürme), tümleyeni değil");
    }
}

static void test_dxf_export_ellipse_chord_tolerance() {
    printf("test_dxf_export_ellipse_chord_tolerance\n");
    ShapeBox box; UiSession s(box, false);
    s.setMode(DRAW); s.u.r.setDrawShape(SHAPE_ELLIPSE); s.frame();
    s.drag(-40, -10, 40, 15);   // sınırlayıcı kutu köşeleri
    Ellipse* el = nullptr; for (Shape* sh : box.shapes) if (auto* e = dynamic_cast<Ellipse*>(sh)) el = e;
    if (!el) { check(false, "DXF elips: elips çizilmedi"); return; }
    bool ok = false;
    std::vector<DxfEnt> ents = parseEntities(DxfExporter::toDxf(&box), &ok);
    std::vector<std::pair<double, double>> v;
    for (auto& e : ents) if (e.type == "VERTEX") v.push_back({gval(e, 10), gval(e, 20)});
    double worst = 0;
    for (size_t i = 0; i < v.size(); ++i) {
        const auto p = v[i], q = v[(i + 1) % v.size()];
        // kirişin ortası ile elips arasındaki uzaklık: parametre ortasındaki elips noktasına göre (iyi yaklaşım)
        const double tp = std::atan2((p.second - el->cy) / el->ry, (p.first - el->cx) / el->rx);
        double tq = std::atan2((q.second - el->cy) / el->ry, (q.first - el->cx) / el->rx);
        if (tq < tp) tq += 2 * M_PI;
        for (int k = 1; k < 8; ++k) {
            const double t = tp + (tq - tp) * k / 8, f = (double)k / 8;
            const double ex = el->cx + el->rx * std::cos(t), ey = el->cy + el->ry * std::sin(t);
            const double cxp = p.first + (q.first - p.first) * f, cyp = p.second + (q.second - p.second) * f;
            worst = std::max(worst, std::hypot(ex - cxp, ey - cyp));
        }
    }
    printf("  elips rx %.3f ry %.3f: %zu köşe, en büyük kiriş hatası %.3e\n", el->rx, el->ry, v.size(), worst);
    check(!v.empty() && worst <= DxfExporter::kEllipseChordTol,
          "DXF elips: kapalı çokluçizgi, kiriş hatası " + std::to_string(worst) + " ≤ " + std::to_string(DxfExporter::kEllipseChordTol) +
          " (" + std::to_string(v.size()) + " köşe)");
}

// ══════════════════════════════════════════════════════════════════════════════════════════════════════
// UÇTAN UCA: KISITLAR DXF'TEN GERİ OKUNAN GEOMETRİDE DE SAĞLANIYOR MU? (2026-12-10, dxf_roundtrip.h)
// ══════════════════════════════════════════════════════════════════════════════════════════════════════

// Her kısıt türünü içeren tek sahne (API ile; yay, daire, elips, nokta, yardımcı eksen çizgisi).
static void buildAllConstraintTypesScene(ShapeBox& box) {
    Line* L1 = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    Line* L2 = box.create_line(50, 0, 50, 30, 2.0f, 1, 1, 1);
    Line* L3 = box.create_line(50, 30, 15, 38, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, L1, START_POINT), "tüm türler: L1 başı orijinde");
    check(box.addCoincident(L1, END_POINT, L2, START_POINT) && box.addCoincident(L2, END_POINT, L3, START_POINT), "tüm türler: Çakışık zincir");
    check(box.addHorizontal(L1) && box.addVertical(L2), "tüm türler: Yatay + Dikey");
    check(box.addLength(L1, 50.125) && box.addLength(L2, 30.5), "tüm türler: Uzunluk 50.125 / 30.5");
    check(box.addAngle(L2, L3, CMC_GRIP, 100.0), "tüm türler: Açı çizgi–çizgi 100°");
    Line* L4 = box.create_line(0, 45, 30, 47, 2.0f, 1, 1, 1);
    check(box.addParallel(L4, L1) && box.addEqualLength(L4, L3), "tüm türler: Paralel + Eş Uzunluk");
    printf("  (bilgi) L3 Açı X eksenine 167°: %s\n", box.addAngle(L3, nullptr, CMC_AXIS_X, 167.0) ? "kabul" : "ret");
    box.consumeConstraintWarning();
    // Yay: kendi açısı + yarıçap + ucu çizgiye çakışık
    Arc* A1 = box.create_arc(25, 70, 40, 70, 10, 70, 2.0f, 1, 1, 1);
    check(box.addRadius(A1, 15.25), "tüm türler: yay Yarıçap 15.25");
    check(box.addAngle(A1, nullptr, CMC_GRIP, 150.0), "tüm türler: yayın kendi açısı 150°");
    Line* L6 = box.create_line(A1->body->getStartX(), A1->body->getStartY(), 70, 90, 2.0f, 1, 1, 1);
    check(box.addCoincident(A1, START_POINT, L6, START_POINT), "tüm türler: yay ucu–çizgi ucu Çakışık");
    check(box.addAngle(L6, nullptr, CMC_AXIS_Y, 30.0), "tüm türler: Açı Y eksenine 30°");
    // Daireler: Eş Merkezli, Eş Yarıçap, Teğet (çizgi–daire, daire–daire)
    Ring* R1 = box.create_ring(80, 20, 8, 2.0f, 64, 1, 1, 1);
    Ring* R2 = box.create_ring(80, 20, 4, 2.0f, 64, 1, 1, 1);
    Ring* R3 = box.create_ring(110, 20, 8, 2.0f, 64, 1, 1, 1);
    check(box.addRadius(R1, 8.5) && box.addConcentric(R1, R2) && box.addRadius(R2, 4.125) && box.addEqualRadius(R1, R3),
          "tüm türler: Yarıçap + Eş Merkezli + Eş Yarıçap");
    Line* L5 = box.create_line(80, 28.5, 110, 28.5, 2.0f, 1, 1, 1);
    check(box.addTangent(L5, R1) && box.addTangent(L5, R3), "tüm türler: çizgi iki daireye Teğet");
    Ring* R4 = box.create_ring(95, -5, 5, 2.0f, 64, 1, 1, 1);
    check(box.addTangent(R4, R3), "tüm türler: daire–daire Teğet");
    printf("  (bilgi) yay–çizgi Teğet: %s\n", box.addTangent(A1, L4) ? "kabul" : "ret");
    box.consumeConstraintWarning();
    // Mesafeler: yatay (eksene), dikey (iki grip), noktadan doğruya
    check(box.addDistance(R3, CENTER_POINT_RING, nullptr, NONE, GC_DISTANCE_H, 112.375, CMC_AXIS_Y), "tüm türler: Yatay mesafe Y eksenine 112.375");
    check(box.addDistance(R1, CENTER_POINT_RING, L1, START_POINT, GC_DISTANCE_V, 21.0), "tüm türler: Dikey mesafe 21");
    Point* P2 = box.create_point(30, 15, 1, 1, 1, 4);
    check(box.addDistance(P2, BODY_POINT, L1, NONE, GC_DISTANCE_DIRECT, 15.75), "tüm türler: noktadan doğruya Mesafe 15.75");
    check(box.addDistance(P2, BODY_POINT, R1, CENTER_POINT_RING, GC_DISTANCE_DIRECT, 52.5), "tüm türler: nokta–merkez Mesafe 52.5");
    // Nokta Şekil Üzerinde: doğruya ve çembere
    Point* P = box.create_point(20, 0.5, 1, 1, 1, 4);
    Point* Q = box.create_point(88, 21, 1, 1, 1, 4);
    check(box.addPointOnShape(P, BODY_POINT, L1) && box.addPointOnShape(Q, BODY_POINT, R1), "tüm türler: Nokta Şekil Üzerinde (doğru, çember)");
    // Simetri: X eksenine göre iki nokta; yardımcı çizgi eksenine göre iki çizgi ucu; Sabit Nokta
    Point* S1 = box.create_point(-20, 10, 1, 1, 1, 4);
    Point* S2 = box.create_point(-21, -11, 1, 1, 1, 4);
    check(box.addSymmetric(S1, BODY_POINT, S2, BODY_POINT, nullptr, CMC_AXIS_X), "tüm türler: Simetri (X ekseni)");
    check(box.addFixedPoint(S1, BODY_POINT, -20.125, 10.25), "tüm türler: Sabit Nokta (-20.125, 10.25)");
    Line* ax = box.create_line(-40, -20, -45, 30, 2.0f, 1, 1, 1); ax->isConstruction = true;
    Line* W = box.create_line(-55, 5, -30, 12, 2.0f, 1, 1, 1);
    check(box.addSymmetric(W, START_POINT, W, END_POINT, ax, CMC_GRIP), "tüm türler: Simetri (yardımcı çizgi ekseni)");
    // Elips yarı ekseni
    Ellipse* E = box.create_ellipse(-60, 60, 15, 8, 2.0f, 64, 1, 1, 1);
    check(box.addEllipseAxis(E, RX_POINT, 15.5) && box.addEllipseAxis(E, RY_POINT, 7.25), "tüm türler: elips yarı eksenleri");
    check(box.consumeConstraintWarning().empty(), "tüm türler: uyarı yok");
    box.pushState();
}

static void test_dxf_roundtrip_all_constraint_types() {
    printf("test_dxf_roundtrip_all_constraint_types\n");
    ShapeBox box;
    buildAllConstraintTypesScene(box);
    std::set<int> types;
    for (const auto& gc : box.geometricConstraints) types.insert((int)gc.type);
    printf("  %zu geometrik kısıt (%zu tür), %zu çakışık grup\n", box.geometricConstraints.size(), types.size(), box.coincidentGroups.size());
    check(types.size() >= 15, "tüm türler: en az 15 farklı kısıt türü sahnede (" + std::to_string(types.size()) + ")");
    const std::string before = box.save();
    dxfRoundTripAssert(box, "tüm kısıt türleri");
    check(box.save() == before, "DXF kontrolü sahneyi değiştirmedi (bit bit)");

    // Öz-sınama: ölçüm gerçekten geometriye bakıyor mu? Bir çizgi ucunu 1e-3 kaydır (çözmeden) — model de DXF de görmeli.
    Line* L1 = dynamic_cast<Line*>(box.shapes[0]);
    L1->updateGrip(END_POINT, L1->x2 + 1e-3, L1->y2);
    DxfRoundTrip R = dxfRoundTripCheck(box);
    printf("  öz-sınama: uç 1e-3 kaydırıldı → model %.3e, DXF %.3e mm, çakışık açıklık %.3e\n", R.model.lenMax, R.dxf.lenMax, R.dxf.gapMax);
    check(R.mappingOk && R.model.lenMax > 0.9e-3 && R.dxf.lenMax > 0.9e-3 && R.dxf.gapMax > 0.9e-3 && !R.ok(),
          "öz-sınama: 1e-3'lük bozulma ölçülür ve kabul edilmez");
}

// CNC mutlak koordinatı (≈1.2e4) + küçük yay: derece dönüşümü ve büyük sayılar.
static void test_dxf_roundtrip_large_coordinates() {
    printf("test_dxf_roundtrip_large_coordinates\n");
    ShapeBox box;
    Line* l = box.create_line(12345.678901234, -9876.54321, 12399.000001, -9876.54321, 2.0f, 1, 1, 1);
    Arc* a = box.create_arc(12399.000001, -9875.54321, 12399.000001, -9876.54321, 12400.000001, -9875.54321, 2.0f, 1, 1, 1);
    check(box.addCoincident(l, END_POINT, a, START_POINT), "büyük koordinat: çizgi ucu–yay ucu Çakışık");
    check(box.addTangent(l, a), "büyük koordinat: Teğet");
    check(box.addRadius(a, 0.987654321), "büyük koordinat: R0.987654321");
    check(box.addHorizontal(l) && box.addLength(l, 53.3210987), "büyük koordinat: Yatay + Uzunluk");
    box.consumeConstraintWarning();
    dxfRoundTripAssert(box, "büyük koordinat (1.2e4) + küçük yay");
}

// ── CNC PARÇASI, DEĞERLER ÖLÇÜ DİYALOĞUNDAN (UiSession) ──
// Kotlin yolu: MainActivity.showDimensionValueDialog → valueOrExact (toDoubleOrNull) → NativeLib.applyDimensionValue(Double)
// → JNI jdouble → GLESRenderer::applyDimensionValue(double). Yani uygulamada değer DOUBLE gelir; asFloat = true yalnızca
// "Float olsaydı" karşılaştırması için (double)(float)v girer.
struct CncPlate { double W, H, holeR, holeDx, holeDy, hole2R, holeGap, filletR, chamfer; };
static const CncPlate kCnc{82.345, 51.234, 6.345, 15.125, 12.345, 4.321, 33.333, 5.678, 3.456};
static bool buildCncPlate(UiSession& s, bool asFloat) {
    ShapeBox& box = s.box;
    auto in = [&](double v) { return asFloat ? (double)(float)v : v; };
    if (s.drawRect(-40, -25, 40, 25) < 4) { check(false, "CNC: dikdörtgen çizilemedi"); return false; }
    s.setMode(FILLET); s.tap(30, 25); s.tap(40, 15);
    if (!s.answer(in(kCnc.filletR))) { check(false, "CNC: Yuvarlat diyaloğu açılmadı"); return false; }
    s.setMode(CHAMFER); s.tap(-30, -25); s.tap(-40, -15);
    if (!s.answer(in(kCnc.chamfer))) { check(false, "CNC: Pah diyaloğu açılmadı"); return false; }
    s.exitToSelect();
    auto corners = [&](double& tlx, double& tly, double& brx, double& bry) {   // keskin kalan köşeler: sol üst, sağ alt
        double xmin = 1e9, xmax = -1e9, ymin = 1e9, ymax = -1e9;
        for (Shape* sh : box.shapes) if (auto* l = dynamic_cast<Line*>(sh)) if (!l->isConstruction) {
            xmin = std::min({xmin, l->x1, l->x2}); xmax = std::max({xmax, l->x1, l->x2});
            ymin = std::min({ymin, l->y1, l->y2}); ymax = std::max({ymax, l->y1, l->y2});
        }
        tlx = xmin; tly = ymax; brx = xmax; bry = ymin;
    };
    double tlx, tly, brx, bry;
    corners(tlx, tly, brx, bry);
    s.setMode(DISTANCE_H); s.tap(tlx, tly); s.tap(brx, bry);
    if (!s.answer(in(kCnc.W))) { check(false, "CNC: genişlik diyaloğu açılmadı"); return false; }
    corners(tlx, tly, brx, bry);
    s.setMode(DISTANCE_V); s.tap(tlx, tly); s.tap(brx, bry);
    if (!s.answer(in(kCnc.H))) { check(false, "CNC: yükseklik diyaloğu açılmadı"); return false; }
    corners(tlx, tly, brx, bry);
    Ring* h1 = s.drawCircle(tlx + 18, tly - 14, 5);
    Ring* h2 = s.drawCircle(tlx + 50, tly - 30, 4);
    if (!h1 || !h2) { check(false, "CNC: delikler çizilemedi"); return false; }
    s.setMode(RADIUS); s.tap(h1->x + h1->radius, h1->y);
    if (!s.answer(in(kCnc.holeR))) { check(false, "CNC: delik yarıçap diyaloğu"); return false; }
    s.setMode(RADIUS); s.tap(h2->x + h2->radius, h2->y);
    if (!s.answer(in(kCnc.hole2R))) { check(false, "CNC: 2. delik yarıçap diyaloğu"); return false; }
    corners(tlx, tly, brx, bry);
    s.setMode(DISTANCE_H); s.tap(tlx, tly); s.tap(h1->x, h1->y);
    if (!s.answer(in(kCnc.holeDx))) { check(false, "CNC: delik X diyaloğu"); return false; }
    corners(tlx, tly, brx, bry);
    s.setMode(DISTANCE_V); s.tap(tlx, tly); s.tap(h1->x, h1->y);
    if (!s.answer(in(kCnc.holeDy))) { check(false, "CNC: delik Y diyaloğu"); return false; }
    s.setMode(LENGTH); s.tap(h1->x, h1->y); s.tap(h2->x, h2->y);
    if (!s.dialogOpen() || s.dialogTitle() != "Mesafe") { check(false, "CNC: delikler arası Mesafe diyaloğu (" + s.dialogTitle() + ")"); return false; }
    s.answer(in(kCnc.holeGap));
    const std::string w = box.consumeConstraintWarning();   // (s.warning() seçim bilgisini de döndürür)
    check(w.empty(), "CNC: kısıt uyarısı yok (" + w + ")");
    return true;
}
// DXF metninden ölçüleri geri oku, GİRİLEN double değerlere uzaklığını döndür (en kötü, mm).
static double cncMeasureFromDxf(ShapeBox& box, const char* tag) {
    bool ok = false;
    std::vector<DxfEnt> ents = parseEntities(DxfExporter::toDxf(&box), &ok);
    struct L { double x1, y1, x2, y2; };
    std::vector<L> lines; std::vector<std::array<double, 3>> circles; std::vector<double> arcR;
    for (auto& e : ents) {
        if (e.type == "LINE") lines.push_back({gval(e, 10), gval(e, 20), gval(e, 11), gval(e, 21)});
        else if (e.type == "CIRCLE") circles.push_back({gval(e, 10), gval(e, 20), gval(e, 40)});
        else if (e.type == "ARC") arcR.push_back(gval(e, 40));
    }
    if (lines.size() != 5 || circles.size() != 2 || arcR.size() != 1) {
        check(false, std::string("CNC ") + tag + ": DXF'te 5 çizgi, 2 daire, 1 yay olmalı");
        return 1e9;
    }
    double xL = 1e9, xR = -1e9, yB = 1e9, yT = -1e9;   // kenar çizgileri (eksene paralel olanlar)
    const L* ch = nullptr;
    for (auto& l : lines) {
        // eksene paralellik çözücü düzeyinde (~1e-11): kenar konumu iki ucun ortalaması
        if (std::fabs(l.x1 - l.x2) < 1e-6) { xL = std::min(xL, 0.5 * (l.x1 + l.x2)); xR = std::max(xR, 0.5 * (l.x1 + l.x2)); }
        else if (std::fabs(l.y1 - l.y2) < 1e-6) { yB = std::min(yB, 0.5 * (l.y1 + l.y2)); yT = std::max(yT, 0.5 * (l.y1 + l.y2)); }
        else ch = &l;
    }
    auto big = std::max_element(circles.begin(), circles.end(), [](auto& a, auto& b) { return a[2] < b[2]; });
    auto sml = std::min_element(circles.begin(), circles.end(), [](auto& a, auto& b) { return a[2] < b[2]; });
    struct M { const char* what; double got, want; };
    std::vector<M> ms = {
        {"genişlik", xR - xL, kCnc.W}, {"yükseklik", yT - yB, kCnc.H},
        {"delik R", (*big)[2], kCnc.holeR}, {"2. delik R", (*sml)[2], kCnc.hole2R},
        {"delik X (sol kenardan)", (*big)[0] - xL, kCnc.holeDx}, {"delik Y (üst kenardan)", yT - (*big)[1], kCnc.holeDy},
        {"delikler arası", std::hypot((*big)[0] - (*sml)[0], (*big)[1] - (*sml)[1]), kCnc.holeGap},
        {"yuvarlatma R", arcR[0], kCnc.filletR},
    };
    if (ch) {   // pah: köşe (xL, yB) ile pah uçları arası mesafeler
        const bool firstOnBottom = std::fabs(ch->y1 - yB) < std::fabs(ch->y2 - yB);
        const double bx = firstOnBottom ? ch->x1 : ch->x2, by = firstOnBottom ? ch->y1 : ch->y2;
        const double lx = firstOnBottom ? ch->x2 : ch->x1, ly = firstOnBottom ? ch->y2 : ch->y1;
        ms.push_back({"pah (alt kenarda)", std::hypot(bx - xL, by - yB), kCnc.chamfer});
        ms.push_back({"pah (sol kenarda)", std::hypot(lx - xL, ly - yB), kCnc.chamfer});
    } else ms.push_back({"pah çizgisi yok", 0, 1});
    double worst = 0;
    for (auto& m : ms) {
        printf("    %-24s DXF %.15g  girilen %.15g  fark %.2e\n", m.what, m.got, m.want, std::fabs(m.got - m.want));
        worst = std::max(worst, std::fabs(m.got - m.want));
    }
    return worst;
}
static void test_dxf_cnc_plate_dialog_values() {
    printf("test_dxf_cnc_plate_dialog_values\n");
    for (bool asFloat : {false, true}) {
        ShapeBox box; UiSession s(box, false);
        const char* tag = asFloat ? "Float taklidi" : "Double (uygulama yolu)";
        if (!buildCncPlate(s, asFloat)) continue;
        s.sceneOk(std::string("CNC plaka ") + tag);
        printf("  CNC plaka, %s: DXF'ten geri okunan ölçüler\n", tag);
        const double worst = cncMeasureFromDxf(box, tag);
        char b[160]; snprintf(b, sizeof b, ": DXF ölçüleri girilen değerlere en kötü %.2e mm (≤ 1e-3)", worst);
        check(worst <= 1e-3, std::string("CNC ") + tag + b);
        if (!asFloat) { snprintf(b, sizeof b, ": double yolda fark çözücü düzeyinde %.2e ≤ 1e-6", worst); check(worst <= 1e-6, std::string("CNC ") + tag + b); }
        dxfRoundTripAssert(box, std::string("CNC plaka ") + tag);
    }
}

// BAĞIMSIZ OKUYUCU İÇİN DÖKÜM (2026-11-29). SS_DXF_DUMP_DIR verilmezse hiçbir şey yapmaz. Örnek sahneleri <dizin>/<ad>.dxf olarak
// ve uygulamanın bildiği GERÇEK geometriyi <ad>.json olarak yazar; tools/dxf_verify.py (ezdxf) DXF'yi okuyup karşılaştırır.
static std::string jnum(double v) { char b[40]; snprintf(b, sizeof b, "%.17g", v); return b; }
static void dumpScene(const std::string& dir, const std::string& name, ShapeBox& box) {
    std::set<const Shape*> derived;
    for (const auto& rec : box.intersectionRecords) for (const Point* p : rec.resultPoints) derived.insert(p);
    std::ostringstream j; j << "{\"shapes\":[";
    bool first = true;
    auto sep = [&]() { if (!first) j << ","; first = false; };
    for (Shape* sh : box.shapes) {
        if (sh->isConstruction) continue;
        if (auto* l = dynamic_cast<Line*>(sh)) { sep(); j << "{\"t\":\"LINE\",\"x1\":" << jnum(l->x1) << ",\"y1\":" << jnum(l->y1) << ",\"x2\":" << jnum(l->x2) << ",\"y2\":" << jnum(l->y2) << "}"; }
        else if (auto* a = dynamic_cast<Arc*>(sh)) {
            const IntersectionData d = a->getIntersectionData(); sep();
            j << "{\"t\":\"ARC\",\"cx\":" << jnum(d.arc.cx) << ",\"cy\":" << jnum(d.arc.cy) << ",\"r\":" << jnum(d.arc.radius)
              << ",\"start\":" << jnum(d.arc.startAngle) << ",\"sweep\":" << jnum(d.arc.sweepAngle) << "}";
        } else if (auto* r = dynamic_cast<Ring*>(sh)) { sep(); j << "{\"t\":\"CIRCLE\",\"cx\":" << jnum(r->x) << ",\"cy\":" << jnum(r->y) << ",\"r\":" << jnum(r->radius) << "}"; }
        else if (auto* e = dynamic_cast<Ellipse*>(sh)) { sep(); j << "{\"t\":\"ELLIPSE\",\"cx\":" << jnum(e->cx) << ",\"cy\":" << jnum(e->cy) << ",\"rx\":" << jnum(e->rx) << ",\"ry\":" << jnum(e->ry) << "}"; }
        else if (auto* p = dynamic_cast<Point*>(sh)) { if (derived.count(p)) continue; sep(); j << "{\"t\":\"POINT\",\"x\":" << jnum(p->x) << ",\"y\":" << jnum(p->y) << "}"; }
    }
    j << "],\"chordTol\":" << jnum(DxfExporter::kEllipseChordTol) << "}";
    std::ofstream(dir + "/" + name + ".dxf") << DxfExporter::toDxf(&box);
    std::ofstream(dir + "/" + name + ".json") << j.str();
    printf("  döküm: %s (%zu şekil)\n", name.c_str(), box.shapes.size());
}
static void test_dxf_dump_for_external_reader() {
    const char* dir = getenv("SS_DXF_DUMP_DIR");
    if (!dir) return;
    printf("test_dxf_dump_for_external_reader\n");
    {   // 1. temel varlıklar: çizgi, CCW + CW çizilmiş yay, daire, elips, kullanıcı noktası, yardımcı çizgi, türetilmiş nokta
        ShapeBox box; UiSession s(box, false);
        Line* l = box.create_line(1.0 / 3.0, -2.718281828459045, 40.123456789012345, 7.0, 2.0f, 1, 1, 1);
        box.create_arc(5, 5, 5 + 12 * std::cos(0.1745329), 5 + 12 * std::sin(0.1745329), 5 + 12 * std::cos(1.745329), 5 + 12 * std::sin(1.745329), 2.0f, 1, 1, 1);
        fuzzArc(s, -60, 40, 20, 120, -80);
        box.create_ring(-30.5, 20.25, 7.125f, 2.0f, 64, 1, 1, 1);
        box.create_ellipse(70, -40, 40, 12.5, 2.0f, 64, 1, 1, 1);
        box.create_point(-12.375, 33.0625, 1, 1, 1, 4);
        Line* cons = box.create_line(-50, -50, 50, 50, 2.0f, 1, 1, 1); cons->isConstruction = true;
        Line* l2 = box.create_line(20, -10, 20, 20, 2.0f, 1, 1, 1);
        box.addIntersection(l, l2);
        dumpScene(dir, "temel", box);
    }
    {   // 2. gerçek bir oturum sahnesi (Dizi/Döndür kopyaları, 136 şekil; fuzz tohum 31)
        std::ifstream in("data/fuzz_seed31_trim_near_join.json");
        std::stringstream buf; buf << in.rdbuf();
        ShapeBox box; box.load(buf.str(), false);
        dumpScene(dir, "oturum_136_sekil", box);
    }
    {   // 3. büyük koordinatlar (CNC tezgâh mutlak koordinatı) + küçük yay
        ShapeBox box;
        box.create_line(12345.678901234, -9876.54321, 12399.000001, -9876.54321, 2.0f, 1, 1, 1);
        box.create_arc(12350, -9870, 12350.5, -9870, 12350, -9869.5, 2.0f, 1, 1, 1);
        dumpScene(dir, "buyuk_koordinat", box);
    }
    {   // 4. her kısıt türünü içeren sahne (dxf_roundtrip.h ile de doğrulanır)
        ShapeBox box; buildAllConstraintTypesScene(box);
        dumpScene(dir, "tum_kisit_turleri", box);
    }
    {   // 5. CNC plakası: ölçü diyaloğundan girilen değerler (delik, Yuvarlat, Pah)
        ShapeBox box; UiSession s(box, false);
        if (buildCncPlate(s, false)) dumpScene(dir, "cnc_plaka", box);
    }
}

void register_dxf() {
    RUN(test_dxf_export_geometry_exact);
    RUN(test_dxf_export_arc_drawn_clockwise);
    RUN(test_dxf_export_ellipse_chord_tolerance);
    RUN(test_dxf_roundtrip_all_constraint_types);
    RUN(test_dxf_roundtrip_large_coordinates);
    RUN(test_dxf_cnc_plate_dialog_values);
    RUN(test_dxf_dump_for_external_reader);
}
