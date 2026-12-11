// test_fillet_chamfer.cpp — konu dosyası (tools/split_tests.py ile main.cpp'den çıkarıldı, 2026-11-19; testler AYNEN).
// Yeni test: işlevi buraya ekle + register_fillet_chamfer() içine RUN(test_adi); yaz.
#include "test_common.h"
#include <functional>


static void test_fillet_keeps_corner_dimensions_on_virtual_corner() {
    printf("test_fillet_keeps_corner_dimensions_on_virtual_corner\n");
    ShapeBox box;
    FlangeScene f = buildDimensionedFlange(box);
    ConstraintSolver::updateFullyConstrainedFlags(&box);
    for (Shape* s : box.shapes) check(s->isFullyConstrained, "Ön koşul: yuvarlatmadan ÖNCE her şey tam kısıtlı");

    check(box.filletAt(f.top, -20, 50, f.left, -50, 20, 6.25f), "Sol üst köşe yuvarlatılmalı");
    box.consumeConstraintWarning();

    Point* vc = virtualCornerOf(box);
    check(vc != nullptr, "Eski köşeye bir YARDIMCI (sanal köşe) nokta konmalı");
    if (!vc) return;
    check(approx(vc->x, -50, 1e-4) && approx(vc->y, 50, 1e-4), "Sanal köşe eski köşede durmalı");
    check(countDims(box, GC_DISTANCE_H, 50) == 1 && countDims(box, GC_DISTANCE_V, 50) == 1,
          "Köşenin 50/50 konum ölçüleri SİLİNMEMELİ (sessizce siliniyordu)");
    check(countDims(box, GC_DISTANCE_DIRECT, 100) == 1,
          "Üst kenarın 100 ölçüsü sanal köşeden ölçülen mesafe olarak KALMALI");
    check(countDims(box, GC_LENGTH, 100) == 1, "Dokunulmayan sağ kenarın 100'ü aynen kalmalı");

    ConstraintSolver::updateFullyConstrainedFlags(&box);
    int notGreen = 0;
    for (Shape* s : box.shapes) if (!s->isFullyConstrained) notGreen++;
    check(notGreen == 0, "Yuvarlatmadan SONRA da plaka tam kısıtlı (yeşil) kalmalı");

    // Ölçü hâlâ CANLI: 100'ü 120 yapınca plaka genişler, yuvarlatma köşeyi izler.
    check(box.addDistance(vc, BODY_POINT, f.top, END_POINT, GC_DISTANCE_DIRECT, 120.0f, CMC_GRIP),
          "Sanal köşeden ölçülen 100 düzenlenebilmeli");
    box.consumeConstraintWarning();
    check(approx(f.top->x2, 70.0, 1e-3), "Üst kenar sanal köşeden 120 ölçmeli (x2 = -50 + 120)");
    check(approx(f.left->x1, -50.0, 1e-3), "Sol kenar konum ölçüsüyle yerinde kalmalı");
    check(approx(vc->x, -50, 1e-3) && approx(vc->y, 50, 1e-3), "Sanal köşe yerinde kalmalı");
    Arc* arc = nullptr;
    for (Shape* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) arc = a;
    check(arc && approx(arc->getRadius(), 6.25, 1e-3), "Yuvarlatma yarıçapı korunmalı");
    check(arc && approx(arc->getCenterX(), -43.75, 1e-3) && approx(arc->getCenterY(), 43.75, 1e-3),
          "Yuvarlatma köşede kalmalı");

    // Kaydet/yükle turu: nokta + taşınan ölçüler dosyadan sağ çıkmalı.
    ShapeBox loaded;
    check(loaded.load(box.save()), "Proje yeniden yüklenebilmeli");
    check(virtualCornerOf(loaded) != nullptr, "Sanal köşe kayıttan sağ çıkmalı");
    check(countDims(loaded, GC_DISTANCE_DIRECT, 120) == 1 && countDims(loaded, GC_DISTANCE_H, 50) == 1,
          "Taşınan ölçüler kayıttan sağ çıkmalı");
}

// Aynı köşeyi YENİDEN yuvarlatmak (yarıçap değiştirmek) ya da pahlamak ikinci bir
// sanal köşe AÇMAMALI; Pah aracı da ölçüleri aynı şekilde korumalı.
static void test_refillet_and_chamfer_reuse_virtual_corner() {
    printf("test_refillet_and_chamfer_reuse_virtual_corner\n");
    {
        ShapeBox box;
        FlangeScene f = buildDimensionedFlange(box);
        box.filletAt(f.top, -20, 50, f.left, -50, 20, 6.25f); box.consumeConstraintWarning();
        check(box.filletAt(f.top, -20, 50, f.left, -50, 20, 10.0f), "Aynı köşe yeniden yuvarlatılmalı");
        box.consumeConstraintWarning();
        int pts = 0;
        for (Shape* s : box.shapes) if (auto* p = dynamic_cast<Point*>(s)) if (p->isConstruction) pts++;
        check(pts == 1, "Yeniden yuvarlatma İKİNCİ bir sanal köşe açmamalı");
        check(countDims(box, GC_DISTANCE_H, 50) == 1 && countDims(box, GC_DISTANCE_DIRECT, 100) == 1,
              "Yeniden yuvarlatmada ölçüler korunmalı");
        ConstraintSolver::updateFullyConstrainedFlags(&box);
        int notGreen = 0;
        for (Shape* s : box.shapes) if (!s->isFullyConstrained) notGreen++;
        check(notGreen == 0, "Yeniden yuvarlatmadan sonra da tam kısıtlı");
    }
    {
        ShapeBox box;
        FlangeScene f = buildDimensionedFlange(box);
        check(box.chamferAt(f.top, -20, 50, f.left, -50, 20, 5.0f), "Köşe pahlanmalı");
        box.consumeConstraintWarning();
        check(virtualCornerOf(box) != nullptr, "Pah da sanal köşe koymalı");
        check(countDims(box, GC_DISTANCE_H, 50) == 1 && countDims(box, GC_DISTANCE_V, 50) == 1 &&
              countDims(box, GC_DISTANCE_DIRECT, 100) == 1,
              "Pah köşe ölçülerini SİLMEMELİ");
        check(approx(f.top->x1, -45.0, 1e-3), "Pah kenarı köşeden 5 kesmeli");
    }
}

// 28. teknik resim (sektör ayar plakası): iç R20 / dış R60 yay orijinde, alt kenar X ekseninde,
// eğik kenar 75° ve radyal, dört köşe R5 (çizgi–yay yuvarlatma), eğik kenara 12 / orijine 40
// mesafede Ø8 delik. Üç hata: (1) eğik kenar radyal değilken (1 serbestlik) parça yeşildi —
// tam kısıtlılık hesabı yay süpürmesini donuk tutuyordu; (2) yay merkezini kenarın doğrusuna
// koyan Nokta-Şekil-Üzerinde, kenar donukken çözümsüz uzlaşmayı kabul edip orijine sabit merkezi
// 0.046 kaydırıyordu; (3) çizgi–yay köşesi yuvarlatılınca köşe ucunun X ekseni bağı siliniyordu.
static void test_sector_plate_line_arc_fillets() {
    printf("test_sector_plate_line_arc_fillets\n");
    ShapeBox box;
    const double a75 = 75.0 * M_PI / 180.0;
    auto* L1 = box.create_line(20.4f, 0.3f, 59.6f, -0.2f, 2.0f, 1, 1, 1);
    Arc* Ao = box.create_arc(0.3f, 0.2f, 59.6f, -0.2f, 15.8f, 57.6f, 2.0f, 1, 1, 1);
    auto* L2 = box.create_line(15.8f, 57.6f, 5.3f, 19.6f, 2.0f, 1, 1, 1);
    Arc* Ai = box.create_arc(0.3f, 0.2f, 20.4f, 0.3f, 5.3f, 19.6f, 2.0f, 1, 1, 1);
    if (!Ao || !Ai) { check(false, "Yaylar oluşmalı"); return; }
    box.linkCoincident(L1, END_POINT, Ao, START_POINT); box.linkCoincident(Ao, END_POINT, L2, START_POINT);
    box.linkCoincident(L2, END_POINT, Ai, END_POINT);   box.linkCoincident(Ai, START_POINT, L1, START_POINT);
    check(box.addCoincidentToAxis(CMC_ORIGIN, Ai, CENTER_POINT_ARC) && box.addConcentric(Ao, Ai) &&
          box.addHorizontal(L1) && box.addCoincidentToAxis(CMC_AXIS_X, L1, START_POINT) &&
          box.addRadius(Ai, 20.0f) && box.addRadius(Ao, 60.0f) && box.addAngleFromUser(L1, L2, CMC_GRIP, 75.0f), "Sektör");
    auto offsetOfL2 = [&]() { return std::fabs(L2->x1 * L2->y2 - L2->y1 * L2->x2) / std::hypot(L2->x2 - L2->x1, L2->y2 - L2->y1); };
    box.pushState();
    check(!L2->isFullyConstrained && !Ai->isFullyConstrained && !Ao->isFullyConstrained,
          "Radyal kısıt yokken eğik kenar ve yaylar tam kısıtlı DEĞİL (kenar kayabilir)");

    check(box.addPointOnShape(Ai, CENTER_POINT_ARC, L2), "Merkez eğik kenarın doğrusunda");
    check(offsetOfL2() < 1e-4, "Eğik kenar radyal");
    check(std::hypot(Ai->getCenterX(), Ai->getCenterY()) < 1e-5 && approx(Ai->getRadius(), 20.0, 1e-5),
          "Sabit merkez yerinde, R20");
    box.pushState();
    for (Shape* s : box.shapes) check(s->isFullyConstrained, "Sektör tam kısıtlı");

    auto P = [](double r, double a) { return std::make_pair((float)(r * std::cos(a)), (float)(r * std::sin(a))); };
    const auto m1 = P(60, 0.6), m2 = P(60, 0.7), e = P(40, a75), i1 = P(20, 0.65);
    check(box.filletAt(L1, 40, 0, Ao, m1.first, m1.second, 5.0f), "Köşe 1 R5");
    check(box.filletAt(Ao, m2.first, m2.second, L2, e.first, e.second, 5.0f), "Köşe 2 R5");
    check(box.filletAt(L2, e.first, e.second, Ai, i1.first, i1.second, 5.0f), "Köşe 3 R5");
    check(box.filletAt(Ai, i1.first, i1.second, L1, 40, 0, 5.0f), "Köşe 4 R5");
    int virtualCorners = 0;
    for (Shape* s : box.shapes) if (dynamic_cast<Point*>(s) && s->isConstruction) ++virtualCorners;
    check(virtualCorners == 1, "Eksen bağlı köşede (alt iç) sanal köşe");
    box.pushState();
    for (Shape* s : box.shapes) check(s->isFullyConstrained, "Yuvarlatılmış sektör tam kısıtlı");

    auto* H = box.create_ring(25.0f, 28.0f, 3.6f, 2.0f, 64, 1, 1, 1);
    check(box.addRadius(H, 4.0f) && box.addDistance(H, CENTER_POINT_RING, L2, NONE, GC_DISTANCE_DIRECT, 12.0f) &&
          box.addDistance(H, CENTER_POINT_RING, nullptr, NONE, GC_DISTANCE_DIRECT, 40.0f, CMC_ORIGIN), "Delik");

    // Kuram: Ro dış, Ri iç, α sektör açısı; köşe yarıçapı r. Alt dış köşe merkezi
    // (√((Ro−r)² − r²), r), alt iç köşe merkezi (√((Ri+r)² − r²), r); delik açısı α − asin(12/40).
    Arc* bottomOuter = nullptr;
    for (Shape* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s))
        if (approx(a->getRadius(), 5.0, 1e-3) && a->getCenterX() > 40 && a->getCenterY() < 20) bottomOuter = a;
    auto verify = [&](double Ro, double alphaDeg, double rOuter, const char* tag) {
        box.pushState();
        const double al = alphaDeg * M_PI / 180.0, ha = al - std::asin(12.0 / 40.0);
        bool ok = std::fabs(L1->y1) < 1e-4 && std::fabs(L1->y2) < 1e-4 && approx(Ao->getRadius(), Ro, 1e-4) &&
                  std::fabs(std::sin(al) * L2->x1 - std::cos(al) * L2->y1) < 1e-3 && offsetOfL2() < 1e-3 &&
                  approx(H->getCenterX(), 40 * std::cos(ha), 1e-3) && approx(H->getCenterY(), 40 * std::sin(ha), 1e-3);
        if (bottomOuter) ok = ok && approx(bottomOuter->getCenterX(), std::sqrt((Ro - rOuter) * (Ro - rOuter) - rOuter * rOuter), 1e-3) &&
                              approx(bottomOuter->getCenterY(), rOuter, 1e-3);
        for (Shape* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s))
            if (approx(a->getRadius(), 5.0, 1e-3) && a->getCenterX() < 30 && a->getCenterY() < 10)   // alt iç köşe
                ok = ok && approx(a->getCenterX(), std::sqrt(25.0 * 25.0 - 25.0), 1e-3) && approx(a->getCenterY(), 5.0, 1e-3);
        bool green = true;
        for (Shape* s : box.shapes) green = green && s->isFullyConstrained;
        if (!ok || !green) printf("  %s: L1 y %.5f/%.5f, kenar sapması %.2e, delik (%.5f,%.5f), yeşil %d\n", tag, L1->y1, L1->y2,
                                  offsetOfL2(), H->getCenterX(), H->getCenterY(), (int)green);
        check(ok, tag);
        check(green, "Tam kısıtlı");
    };
    check(bottomOuter != nullptr, "Alt dış köşe yayı");
    verify(60, 75, 5, "R60 / 75°");
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_ANGLE && approx(gc.value, 75.0, 1e-3)) {
            Shape* a = gc.shape; Shape* b = gc.shapeB;
            check(box.addAngleFromUser(a, b, CMC_GRIP, 60.0f), "75° → 60°");
            break;
        }
    verify(60, 60, 5, "R60 / 60°");
    check(box.addRadius(Ao, 70.0f), "R60 → R70");
    verify(70, 60, 5, "R70 / 60°");
    check(bottomOuter && box.addRadius(bottomOuter, 8.0f), "Alt dış köşe R5 → R8 (alt kenar eksende kalır)");
    verify(70, 60, 8, "R70 / R8");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");

    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
    // İç yay silinince onun sanal köşesi de gider (silme kademesi yaylarda da).
    Ai->body->isSelected = true;
    box.deleteSelected();
    int left = 0;
    for (Shape* s : box.shapes) if (dynamic_cast<Point*>(s) && s->isConstruction) ++left;
    check(left == 0, "Yay silinince sanal köşesi de silinir");
}

// 29. teknik resim (altıgen flanş): Çokgen (köşeler çevrel dairede + kenarlar Eş Uzunluk), ağız 50,
// altı köşe R4, Ø20 orta delik, PCD 36'da 6 × Ø6 (Döndür). Tek köşe R4 → R5 olunca altıgen
// uyarısız çarpılıyordu: Eş Uzunluk kırpılmış parçaları eşitliyordu. Artık kırpılan kenarın Eş
// Uzunluğu köşeden köşeye uzanan yardımcı SANAL KENARA taşınıyor.
static void test_hex_flange_unequal_corner_fillets() {
    printf("test_hex_flange_unequal_corner_fillets\n");
    ShapeBox box;
    check(box.create_polygon(0.4f, -0.3f, (float)(25.0 / std::cos(M_PI / 6) * 1.03), 6, 2.0f, 1, 1, 1), "Altıgen");
    auto edges = [&]() { std::vector<Line*> v; for (Shape* s : box.shapes) if (auto* l = dynamic_cast<Line*>(s)) if (!l->isConstruction) v.push_back(l); return v; };
    Ring* circ = nullptr; for (Shape* s : box.shapes) if (auto* g = dynamic_cast<Ring*>(s)) circ = g;
    std::vector<Line*> E = edges();
    Line* bot = E[0]; Line* top = E[0];
    for (Line* l : E) { if (l->y1 + l->y2 < bot->y1 + bot->y2) bot = l; if (l->y1 + l->y2 > top->y1 + top->y2) top = l; }
    check(circ && box.addCoincidentToAxis(CMC_ORIGIN, circ, CENTER_POINT_RING) && box.addHorizontal(bot) &&
          box.addDistance(top, START_POINT, bot, NONE, GC_DISTANCE_DIRECT, 50.0f), "Merkez, yatay alt kenar, ağız 50");
    for (Line* l : edges()) {
        Line* nx = nullptr;
        for (Line* m : edges()) if (m != l && std::hypot(m->x1 - l->x2, m->y1 - l->y2) < 1e-3) nx = m;
        check(nx && box.filletAt(l, 0.5f * (l->x1 + l->x2), 0.5f * (l->y1 + l->y2), nx, 0.5f * (nx->x1 + nx->x2), 0.5f * (nx->y1 + nx->y2), 4.0f), "Köşe R4");
    }
    auto* hc = box.create_ring(0.3f, 0.2f, 9.6f, 2.0f, 64, 1, 1, 1);
    auto* h = box.create_ring(15.8f, 9.4f, 2.8f, 2.0f, 64, 1, 1, 1);
    auto* sp = box.create_line(0, 0, 15.8f, 9.4f, 1.0f, 0.7f, 0.7f, 0.7f);
    sp->isConstruction = true;
    check(box.addConcentric(hc, circ) && box.addRadius(hc, 10.0f) && box.addRadius(h, 3.0f) &&
          box.addDistance(h, CENTER_POINT_RING, nullptr, NONE, GC_DISTANCE_DIRECT, 18.0f, CMC_ORIGIN) &&
          box.addCoincidentToAxis(CMC_ORIGIN, sp, START_POINT) && box.addCoincident(sp, END_POINT, h, CENTER_POINT_RING) &&
          box.addAngleFromUser(sp, nullptr, CMC_AXIS_X, 30.0f) && box.rotateAt(h, 0, 0, 60.0, 6), "Delikler");

    // Kuram: ağız F; sanal köşeler F/2 / cos30 yarıçapında 60°'nin katlarında; r yarıçaplı köşe
    // yayının merkezi aynı doğrultuda (F/2 − r) / cos30; delikler 18 yarıçapta 30° + 60k.
    auto verify = [&](double F, const char* tag) {
        box.pushState();
        double worst = 0; int corners = 0, arcs = 0, holes = 0; bool green = true;
        auto angErr = [](double x, double y, double off) { double a = std::fmod(std::atan2(y, x) * 180 / M_PI - off + 720, 60.0); return std::min(a, 60 - a) * M_PI / 180 * std::hypot(x, y); };
        for (Shape* s : box.shapes) {
            if (auto* p = dynamic_cast<Point*>(s)) if (p->isConstruction) {
                ++corners; worst = std::max({worst, (double)std::fabs(std::hypot(p->x, p->y) - F / 2 / std::cos(M_PI / 6)), angErr(p->x, p->y, 0)});
            }
            if (s->isConstruction) continue;
            green = green && s->isFullyConstrained;
            if (auto* a = dynamic_cast<Arc*>(s)) {
                ++arcs; worst = std::max({worst, std::fabs(std::hypot(a->getCenterX(), a->getCenterY()) - (F / 2 - a->getRadius()) / std::cos(M_PI / 6)),
                                          angErr(a->getCenterX(), a->getCenterY(), 0)});
            }
            if (auto* g = dynamic_cast<Ring*>(s)) if (std::hypot(g->getCenterX(), g->getCenterY()) > 1) {
                ++holes; worst = std::max({worst, (double)std::fabs(std::hypot(g->getCenterX(), g->getCenterY()) - 18), angErr(g->getCenterX(), g->getCenterY(), 30)});
            }
            if (auto* l = dynamic_cast<Line*>(s)) {   // kenar doğrusu merkezden F/2 uzakta
                const double d = std::fabs(l->x1 * l->y2 - l->y1 * l->x2) / std::hypot(l->x2 - l->x1, l->y2 - l->y1);
                worst = std::max(worst, std::fabs(d - F / 2));
            }
        }
        if (worst >= 1e-3 || !green) printf("  %s: en kötü sapma %.2e, yeşil %d\n", tag, worst, (int)green);
        check(corners == 6 && arcs == 6 && holes == 6 && worst < 1e-3, tag);
        check(green, "Flanş tam kısıtlı");
    };
    verify(50, "Ağız 50, köşeler R4");
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_DISTANCE_DIRECT && approx(gc.value, 50.0, 1e-4)) {
            const GeometricConstraint g = gc;
            check(box.addDistance(g.shape, g.gripA, g.shapeB, g.gripB, GC_DISTANCE_DIRECT, 60.0f), "Ağız 50 → 60");
            break;
        }
    verify(60, "Ağız 60");
    Arc* one = nullptr;
    for (Shape* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) if (approx(a->getRadius(), 4.0, 1e-3) && !one) one = a;
    check(one && box.addRadius(one, 5.0f), "Tek köşe R4 → R5");
    verify(60, "Tek köşe R5: altıgen düzgün kalmalı");
    check(one && box.addRadius(one, 2.0f), "Aynı köşe R5 → R2");
    verify(60, "Tek köşe R2");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
}

// 35. teknik resim (kanallı yamuk plaka): ikizkenar yamuk — taban 80 X ekseninde Y'ye simetrik,
// yükseklik 30, bacaklar TABANLA 60° (çizgi–çizgi açı ölçüsü, eksene değil); içte 12 × 6 kanal,
// sol uç merkezi sol bacağa 10 DİK mesafede (nokta–çizgi), X eksenine 13; Dizi 3 × 20; üst köşeler
// pah 3. HATA: pah köşe açısını kilitlediği için (2026-09-01 kararı) tabana göre bacak açısı 60.1'e
// bile değiştirilemiyordu ("çelişiyor"). KULLANICI KARARI (2026-11-12): pah köşeyi izlesin — kesme
// mesafesi korunur; reddedilen düzenleme pahlar gevşetilip yeniden denenir.
namespace trap35 {
struct Seg { double x1, y1, x2, y2; };
// En kötü sapma; parts / green dışarı. W taban, th bacak açısı (derece), H yükseklik, c pah, p adım.
double deviation(ShapeBox& b, double W, double thDeg, double H, double c, double p, int& parts, bool& green, size_t& expect) {
    const double th = thDeg * M_PI / 180, a = W / 2 - H / std::tan(th);
    const double x0 = -W / 2 + (10 + 13 * std::cos(th)) / std::sin(th);
    std::vector<Seg> segs; std::vector<std::array<double, 3>> circs;
    const double lx = W / 2 - a, ly = -H, ll = std::hypot(lx, ly), ux = lx / ll, uy = ly / ll;
    for (int sg = -1; sg <= 1; sg += 2) {
        const double cx = sg * a, cy = H, lpx = cx + sg * ux * c, lpy = cy + uy * c;
        segs.push_back({sg * W / 2, 0, lpx, lpy});
        segs.push_back({lpx, lpy, cx - sg * c, H});
    }
    segs.push_back({-W / 2, 0, W / 2, 0}); segs.push_back({-(a - c), H, a - c, H});
    for (int k = 0; k < 3; ++k) {
        const double x = x0 + k * p;
        segs.push_back({x, 10, x + 12, 10}); segs.push_back({x, 16, x + 12, 16});
        circs.push_back({x, 13, 3}); circs.push_back({x + 12, 13, 3});
    }
    expect = segs.size() + circs.size();
    double worst = 0; parts = 0; green = true;
    for (Shape* s : b.shapes) {
        if (s->isConstruction) continue;
        double best = 1e9;
        if (auto* l = dynamic_cast<Line*>(s)) {
            for (auto& g : segs) {
                const double e1 = std::max(std::hypot(l->x1 - g.x1, l->y1 - g.y1), std::hypot(l->x2 - g.x2, l->y2 - g.y2));
                const double e2 = std::max(std::hypot(l->x1 - g.x2, l->y1 - g.y2), std::hypot(l->x2 - g.x1, l->y2 - g.y1));
                best = std::min(best, std::min(e1, e2));
            }
        } else if (auto* ar = dynamic_cast<Arc*>(s)) {
            for (auto& g : circs) best = std::min(best, std::max(std::hypot(ar->getCenterX() - g[0], ar->getCenterY() - g[1]), std::fabs(ar->getRadius() - g[2])));
        } else continue;
        ++parts; worst = std::max(worst, best); green = green && s->isFullyConstrained;
    }
    return worst;
}
}  // namespace trap35

static void test_trapezoid_slots_chamfer_follows_corner_angle() {
    printf("test_trapezoid_slots_chamfer_follows_corner_angle\n");
    ShapeBox box;
    auto* B = box.create_line(-40.5f, 0.3f, 39.6f, -0.2f, 2.0f, 1, 1, 1);
    auto* R = box.create_line(39.6f, -0.2f, 22.4f, 30.5f, 2.0f, 1, 1, 1);
    auto* T = box.create_line(22.4f, 30.5f, -22.9f, 29.6f, 2.0f, 1, 1, 1);
    auto* L = box.create_line(-22.9f, 29.6f, -40.5f, 0.3f, 2.0f, 1, 1, 1);
    box.linkCoincident(B, END_POINT, R, START_POINT); box.linkCoincident(R, END_POINT, T, START_POINT);
    box.linkCoincident(T, END_POINT, L, START_POINT); box.linkCoincident(L, END_POINT, B, START_POINT);
    check(box.addHorizontal(B) && box.addHorizontal(T) && box.addCoincidentToAxis(CMC_AXIS_X, B, START_POINT) &&
          box.addSymmetric(B, START_POINT, B, END_POINT, nullptr, CMC_AXIS_Y) && box.addLength(B, 80.0f) &&
          box.addDistance(T, START_POINT, nullptr, NONE, GC_DISTANCE_V, 30.0f, CMC_AXIS_X) &&
          box.addEqualLength(L, R) && box.addAngle(B, L, CMC_GRIP, 60.0f), "Yamuk: 80 / 30 / bacak–taban 60°");
    auto* S1 = box.create_line(-15.2f, 10.2f, -3.1f, 9.8f, 2.0f, 1, 1, 1);
    auto* S2 = box.create_line(-3.1f, 16.1f, -15.2f, 15.8f, 2.0f, 1, 1, 1);
    auto* AR = box.create_arc(-3.1f, 13.0f, -3.1f, 9.8f, -3.1f, 16.1f, 2.0f, 1, 1, 1);
    auto* AL = box.create_arc(-15.2f, 13.0f, -15.2f, 15.8f, -15.2f, 10.2f, 2.0f, 1, 1, 1);
    box.linkCoincident(S1, END_POINT, AR, START_POINT); box.linkCoincident(AR, END_POINT, S2, START_POINT);
    box.linkCoincident(S2, END_POINT, AL, START_POINT); box.linkCoincident(AL, END_POINT, S1, START_POINT);
    check(box.addHorizontal(S1) && box.addTangent(AR, S1) && box.addTangent(AR, S2) && box.addTangent(AL, S1) && box.addTangent(AL, S2) &&
          box.addRadius(AL, 3.0f) && box.addEqualRadius(AL, AR) && box.addLength(S1, 12.0f) &&
          box.addDistance(AL, CENTER_POINT_ARC, nullptr, NONE, GC_DISTANCE_V, 13.0f, CMC_AXIS_X) &&
          box.addDistance(AL, CENTER_POINT_ARC, L, NONE, GC_DISTANCE_DIRECT, 10.0f), "Kanal: sol merkez bacağa 10 dik");
    check(box.arrayAt(S1, 20.0f, 0.0f, 3), "Kanal × 3, adım 20");
    const double a0 = 40 - 30 / std::tan(M_PI / 3);
    check(box.chamferAt(T, (float)a0 - 8, 30, R, (float)a0 + 2, 26.5f, 3.0f) &&
          box.chamferAt(T, (float)-a0 + 8, 30, L, (float)-a0 - 2, 26.5f, 3.0f), "Üst köşeler pah 3");

    auto verify = [&](double W, double th, double H, double p, const char* tag) {
        box.pushState();
        int parts; bool green; size_t expect;
        const double worst = trap35::deviation(box, W, th, H, 3, p, parts, green, expect);
        if (worst >= 1e-5 || !green || parts != (int)expect) printf("  %s: %d/%zu parça, en kötü %.2e, yeşil %d\n", tag, parts, expect, worst, (int)green);
        check(worst < 1e-5 && green && parts == (int)expect, tag);
    };
    verify(80, 60, 30, 20, "80 / 60° / 30 / adım 20, pah 3");
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    check(box.addAngleFromUser(B, L, CMC_GRIP, 70.0f), "Bacak–taban 60° → 70° (pahlı üst köşe izler)");
    verify(80, 70, 30, 20, "70°: pah kesmesi 3 korunur, kanallar bacağı izler");
    check(box.addLength(B, 90.0f), "Taban 80 → 90");
    verify(90, 70, 30, 20, "Taban 90");
    Shape* spine = nullptr;
    for (const auto& g : box.geometricConstraints)
        if (g.type == GC_LENGTH && g.shape && g.shape->isConstruction && approx(g.value, 20.0, 1e-3)) spine = g.shape;
    check(spine && box.addLength(spine, 22.0f), "Adım 20 → 22");
    verify(90, 70, 30, 22, "Adım 22");
    GeometricConstraint hv{}; bool found = false;
    for (const auto& g : box.geometricConstraints) if (g.type == GC_DISTANCE_V && approx(g.value, 30.0, 1e-3)) { hv = g; found = true; }
    check(found && box.addDistance(hv.shape, hv.gripA, nullptr, NONE, GC_DISTANCE_V, 35.0f, hv.axisRef), "Yükseklik 30 → 35 (sanal köşedeki ölçü)");
    verify(90, 70, 35, 22, "Yükseklik 35");
    check(box.addAngleFromUser(B, L, CMC_GRIP, 50.0f), "Bacak–taban 70° → 50°");
    verify(90, 50, 35, 22, "50°");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
}

// Dik köşe (r=10): teğet noktaları köşeden tam r kadar uzakta olmalı,
// merkez köşeden r*sqrt(2) uzakta (açıortay üzerinde).
static void test_fillet_right_angle_geometry() {
    printf("test_fillet_right_angle_geometry\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);   // yatay, köşe (0,0)
    auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);   // dikey
    check(box.filletAt(h, 50, 0, v, 0, 50, 10.0f), "Dik köşe yuvarlatılmalı");

    Arc* a = findArc(box);
    check(a != nullptr, "Yay oluşturulmalı");
    if (!a) return;
    check(approx(a->getRadius(), 10.0, 0.1), "Yarıçap istenen değer olmalı");
    check(approx(a->getCenterX(), 10.0, 0.1) && approx(a->getCenterY(), 10.0, 0.1),
          "Merkez açıortay üzerinde, köşeden r*sqrt(2) uzakta olmalı");
    // Dik açıda teğet mesafesi = r
    check(approx(h->x1, 10.0, 0.1) && approx(h->y1, 0.0, 0.1),
          "Yatay çizgi teğet noktasına kadar kırpılmalı");
    check(approx(v->y1, 10.0, 0.1) && approx(v->x1, 0.0, 0.1),
          "Dikey çizgi teğet noktasına kadar kırpılmalı");
    check(approx(h->x2, 100.0, 0.1), "Uzak uçlar YERİNDE kalmalı");
    check(approx(v->y2, 100.0, 0.1), "Uzak uçlar YERİNDE kalmalı");
    // Süpürme küçük yay olmalı (dik köşede 90°)
    check(approx(a->body->getSweepAngle(), M_PI / 2.0, 0.05),
          "Fillet yayı KÜÇÜK yay olmalı (dik köşede 90°)");
}

// Yay gerçekten her iki çizgiye de teğet olmalı (merkezin çizgiye dik uzaklığı = r).
static void test_fillet_arc_is_tangent_to_both() {
    printf("test_fillet_arc_is_tangent_to_both\n");
    ShapeBox box;
    auto* a1 = box.create_line(0, 0, 120, 0, 2.0f, 1, 1, 1);
    auto* a2 = box.create_line(0, 0, 90, 90, 2.0f, 1, 1, 1);   // 45° köşe
    check(box.filletAt(a1, 60, 0, a2, 45, 45, 15.0f), "45° köşe yuvarlatılmalı");
    Arc* arc = findArc(box);
    check(arc != nullptr, "Yay oluşmalı");
    if (!arc) return;
    check(approx(perpDist(arc->getCenterX(), arc->getCenterY(), a1), arc->getRadius(), 0.2),
          "Yay birinci çizgiye teğet olmalı");
    check(approx(perpDist(arc->getCenterX(), arc->getCenterY(), a2), arc->getRadius(), 0.2),
          "Yay ikinci çizgiye teğet olmalı");
}

// Yuvarlatma kısıtlama kurmalı: yay uçları çizgi uçlarıyla çakışık + teğet.
static void test_fillet_creates_constraints() {
    printf("test_fillet_creates_constraints\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    box.filletAt(h, 50, 0, v, 0, 50, 10.0f);
    Arc* a = findArc(box);
    if (!a) { check(false, "yay yok"); return; }

    check(box.coincidentGroups.size() == 2, "Yayın İKİ ucu da çizgi uçlarıyla çakışık olmalı");
    check(box.hasGeometricConstraintPair(a, h, GC_TANGENT), "Yay yatay çizgiye teğet kısıtlanmalı");
    check(box.hasGeometricConstraintPair(a, v, GC_TANGENT), "Yay dikey çizgiye teğet kısıtlanmalı");
}

// ASIL DAVRANIŞ: çizgilerden biri taşınınca köşe bozulmadan uyum sağlamalı.
static void test_fillet_survives_drag() {
    printf("test_fillet_survives_drag\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    box.filletAt(h, 50, 0, v, 0, 50, 10.0f);
    Arc* a = findArc(box);
    if (!a) { check(false, "yay yok"); return; }

    // Dikey çizginin UZAK ucunu kaydır (köşe açısı değişir)
    v->updateFromGrip(END_POINT, 40, 100, 0, 0);
    check(box.enforceConstraintsStrict(v, END_POINT), "Sürükleme çelişki vermemeli");

    check(approx(perpDist(a->getCenterX(), a->getCenterY(), h), a->getRadius(), 1.0),
          "Sürükleme sonrası yay hâlâ yatay çizgiye teğet olmalı");
    check(approx(perpDist(a->getCenterX(), a->getCenterY(), v), a->getRadius(), 1.0),
          "Sürükleme sonrası yay hâlâ dikey çizgiye teğet olmalı");
    // Uçlar hâlâ birleşik mi?
    double sx, sy, ex, ey;
    box.getGripPosition(a, START_POINT, sx, sy);
    box.getGripPosition(a, END_POINT, ex, ey);
    double dh = std::fmin(std::hypot(sx - h->x1, sy - h->y1), std::hypot(ex - h->x1, ey - h->y1));
    double dv = std::fmin(std::hypot(sx - v->x1, sy - v->y1), std::hypot(ex - v->x1, ey - v->y1));
    check(dh < 1.0 && dv < 1.0, "Yay uçları çizgi uçlarıyla birleşik KALMALI");
}

// Dokunulan taraf farklıysa köşe de farklı olmalı (dört bölgeden hangisi?).
static void test_fillet_picks_touched_corner() {
    printf("test_fillet_picks_touched_corner\n");
    ShapeBox box;
    auto* h = box.create_line(-100, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, -100, 0, 100, 2.0f, 1, 1, 1);
    // SOL-ALT bölgeye dokun
    check(box.filletAt(h, -50, 0, v, 0, -50, 10.0f), "Sol-alt köşe yuvarlatılmalı");
    Arc* a = findArc(box);
    check(a != nullptr, "Yay oluşmalı");
    if (!a) return;
    check(a->getCenterX() < 0 && a->getCenterY() < 0,
          "Yay merkezi DOKUNULAN bölgede (sol-alt) olmalı");
}

// Paralel çizgiler ve çok büyük yarıçap reddedilmeli, mesaj verilmeli.
static void test_fillet_rejects_invalid() {
    printf("test_fillet_rejects_invalid\n");
    {
        ShapeBox box;
        auto* a = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
        auto* b = box.create_line(0, 30, 100, 30, 2.0f, 1, 1, 1);
        check(!box.filletAt(a, 50, 0, b, 50, 30, 10.0f), "Paralel çizgiler reddedilmeli");
        check(!box.consumeConstraintWarning().empty(), "Açıklayıcı mesaj verilmeli");
    }
    {
        ShapeBox box;
        auto* h = box.create_line(0, 0, 30, 0, 2.0f, 1, 1, 1);
        auto* v = box.create_line(0, 0, 0, 30, 2.0f, 1, 1, 1);
        check(!box.filletAt(h, 15, 0, v, 0, 15, 100.0f), "Çok büyük yarıçap reddedilmeli");
        check(!box.consumeConstraintWarning().empty(), "Açıklayıcı mesaj verilmeli");
        check(approx(h->x1, 0.0, 0.1) && approx(h->x2, 30.0, 0.1),
              "Reddedilince çizgiler DEĞİŞMEMELİ");
        check(findArc(box) == nullptr, "Reddedilince yay oluşmamalı");
    }
    {
        // Çizgi-daire ARTIK destekleniyor (2026-09-02) ama bu sahnede sığmıyor:
        // çizgi y=0, daire merkezi (50,50) r=20 → aradaki boşluk 30 birim, r=10'luk
        // bir yay iki tarafa da teğet olamaz. Ret sebebi "kapsam dışı" değil GEOMETRİ.
        ShapeBox box;
        auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
        auto* ring = box.create_ring(50, 50, 20, 2.0f, 32, 1, 1, 1);
        check(!box.filletAt(h, 50, 0, ring, 70, 50, 10.0f),
              "Sığmayan yarıçapta çizgi-daire yuvarlatması reddedilmeli");
        check(box.consumeConstraintWarning().find("sığmıyor") != std::string::npos,
              "Ret sebebi açıklanmalı");
    }
}

// Yuvarlatma geri alınabilmeli.
static void test_fillet_undo_restores() {
    printf("test_fillet_undo_restores\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    box.pushState();
    int before = (int)box.shapes.size();

    box.filletAt(h, 50, 0, box.shapes[1], 0, 50, 10.0f);
    check((int)box.shapes.size() == before + 1, "Yuvarlatma bir yay eklemeli");
    box.undo();
    check((int)box.shapes.size() == before, "Undo yayı kaldırmalı");
    check(findArc(box) == nullptr, "Undo sonrası yay kalmamalı");
}

// Aynı köşeye tekrar yuvarlatma uygulamak, üstüne İKİNCİ bir yay eklememelidir —
// eskisini yeni yarıçapla DEĞİŞTİRİR (kullanıcı 2026-08-21'de bildirdi: iki fillet
// üst üste biniyordu).
static void test_fillet_replaces_existing() {
    printf("test_fillet_replaces_existing\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    check(box.filletAt(h, 50, 0, v, 0, 50, 10.0f), "İlk yuvarlatma");
    int arcs = 0;
    for (auto* sh : box.shapes) if (dynamic_cast<Arc*>(sh)) arcs++;
    check(arcs == 1, "Önce tek yay olmalı");

    check(box.filletAt(h, 50, 0, v, 0, 50, 25.0f), "İkinci yuvarlatma da başarılı olmalı");
    arcs = 0;
    Arc* a = nullptr;
    for (auto* sh : box.shapes) if (auto* q = dynamic_cast<Arc*>(sh)) { arcs++; a = q; }
    check(arcs == 1, "Yine TEK yay olmalı (asıl regresyon)");
    if (!a) return;
    check(approx(a->getRadius(), 25.0, 0.2), "Yay YENİ yarıçapı almalı");
    check(approx(h->x1, 25.0, 0.2) && approx(v->y1, 25.0, 0.2),
          "Çizgiler yeni teğet noktalarına taşınmalı (bu örnekte GERİ uzayarak)");
    check(box.coincidentGroups.size() == 2, "Eski yayın çakışıklıkları da temizlenmeli");
    int tangents = 0;
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_TANGENT) tangents++;
    check(tangents == 2, "Yalnızca YENİ yayın iki teğetliği kalmalı");
}

// Değiştirme GEÇERSİZ bir yarıçapla denenirse mevcut yuvarlatma KAYBOLMAMALI.
static void test_fillet_invalid_retry_keeps_existing() {
    printf("test_fillet_invalid_retry_keeps_existing\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    box.filletAt(h, 50, 0, v, 0, 50, 10.0f);

    check(!box.filletAt(h, 50, 0, v, 0, 50, 500.0f), "Çok büyük yarıçap reddedilmeli");
    int arcs = 0;
    Arc* a = nullptr;
    for (auto* sh : box.shapes) if (auto* q = dynamic_cast<Arc*>(sh)) { arcs++; a = q; }
    check(arcs == 1, "Mevcut yuvarlatma KORUNMALI (silme doğrulamadan SONRA olmalı)");
    if (a) check(approx(a->getRadius(), 10.0, 0.2), "Eski yarıçap değişmemeli");
}

// Birbirine ulaşmayan çizgilerde çeşitli yerleşimler (kullanıcı bunun çalışmadığını
// bildirdi; kök neden UI hit-test'indeydi ama geometri tarafı da kilitlensin).
static void test_fillet_gapped_lines_variants() {
    printf("test_fillet_gapped_lines_variants\n");
    struct C { float ax1,ay1,ax2,ay2, bx1,by1,bx2,by2, tax,tay, tbx,tby, r; const char* name; };
    C cases[] = {
        {40,0,100,0,   0,40,0,100,    70,0,  0,70,  10, "L boşluklu"},
        {80,0,200,0,   0,80,0,200,   140,0,  0,140, 10, "boşluk büyük"},
        {60,20,160,60, 20,60,60,160, 110,40, 40,110,10, "eğik, boşluklu"},
        {60,0,200,0,   60,20,200,80, 130,0, 130,50, 10, "dar açı, boşluklu"},
    };
    for (auto& c : cases) {
        ShapeBox box;
        auto* la = box.create_line(c.ax1,c.ay1,c.ax2,c.ay2, 2.0f,1,1,1);
        auto* lb = box.create_line(c.bx1,c.by1,c.bx2,c.by2, 2.0f,1,1,1);
        check(box.filletAt(la, c.tax,c.tay, lb, c.tbx,c.tby, c.r),
              "Birbirine ulaşmayan çizgiler de yuvarlatılabilmeli");
        Arc* a = nullptr;
        for (auto* sh : box.shapes) if (auto* q = dynamic_cast<Arc*>(sh)) a = q;
        check(a != nullptr, "Yay oluşmalı");
        if (!a) continue;
        check(approx(perpDist(a->getCenterX(), a->getCenterY(), la), a->getRadius(), 0.3) &&
              approx(perpDist(a->getCenterX(), a->getCenterY(), lb), a->getRadius(), 0.3),
              "Yay her iki çizgiye de teğet olmalı");
    }
}

// ── Pah (Chamfer) ────────────────────────────────────────────────────────────
// Yuvarlat ile aynı köşe-bulma iskeleti, sadece köşeye yay yerine düz bir kesme
// çizgisi konuyor. "distance" doğrudan köşeden ölçülür (trigonometrik dönüşüm yok).
static Line* findChamferLine(ShapeBox& box) {
    for (auto* s : box.shapes) {
        auto* l = dynamic_cast<Line*>(s);
        if (l && l->isChamferEdge) return l;
    }
    return nullptr;
}

// Dik köşe (distance=10): kesme noktaları köşeden tam 10 uzakta olmalı.
static void test_chamfer_right_angle_geometry() {
    printf("test_chamfer_right_angle_geometry\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);   // yatay, köşe (0,0)
    auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);   // dikey
    check(box.chamferAt(h, 50, 0, v, 0, 50, 10.0f), "Dik köşe pahlanmalı");

    Line* c = findChamferLine(box);
    check(c != nullptr, "Pah çizgisi oluşturulmalı");
    if (!c) return;
    check(approx(h->x1, 10.0, 0.1) && approx(h->y1, 0.0, 0.1),
          "Yatay çizgi kesme noktasına kadar kırpılmalı");
    check(approx(v->y1, 10.0, 0.1) && approx(v->x1, 0.0, 0.1),
          "Dikey çizgi kesme noktasına kadar kırpılmalı");
    check(approx(h->x2, 100.0, 0.1), "Uzak uçlar YERİNDE kalmalı");
    check(approx(v->y2, 100.0, 0.1), "Uzak uçlar YERİNDE kalmalı");
    // Pah çizgisi h ve v'nin kesme noktalarını birleştirmeli
    double d1 = std::hypot(c->x1 - h->x1, c->y1 - h->y1) + std::hypot(c->x2 - v->x1, c->y2 - v->y1);
    double d2 = std::hypot(c->x2 - h->x1, c->y2 - h->y1) + std::hypot(c->x1 - v->x1, c->y1 - v->y1);
    check(std::fmin(d1, d2) < 0.2, "Pah çizgisi iki kesme noktasını birleştirmeli");
}

// Pah kısıtlama kurmalı: çizginin İKİ ucu da köşe çizgilerinin uçlarıyla çakışık
// (tangent YOK — düz bir kesme, teğetlik kavramı burada anlamsız).
static void test_chamfer_creates_constraints() {
    printf("test_chamfer_creates_constraints\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    box.chamferAt(h, 50, 0, v, 0, 50, 10.0f);
    Line* c = findChamferLine(box);
    if (!c) { check(false, "pah cizgisi yok"); return; }

    check(box.coincidentGroups.size() == 2, "Pah çizgisinin İKİ ucu da köşe çizgileriyle çakışık olmalı");
    check(!box.hasGeometricConstraintPair(c, h, GC_TANGENT) && !box.hasGeometricConstraintPair(c, v, GC_TANGENT),
          "Pah'ta teğetlik kısıtlaması OLMAMALI");
}

// ASIL DAVRANIŞ: çizgilerden biri taşınınca köşe bozulmadan uyum sağlamalı.
static void test_chamfer_survives_drag() {
    printf("test_chamfer_survives_drag\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    box.chamferAt(h, 50, 0, v, 0, 50, 10.0f);
    Line* c = findChamferLine(box);
    if (!c) { check(false, "pah cizgisi yok"); return; }

    // Dikey çizginin UZAK ucunu kaydır (köşe açısı değişir)
    v->updateFromGrip(END_POINT, 40, 100, 0, 0);
    check(box.enforceConstraintsStrict(v, END_POINT), "Sürükleme çelişki vermemeli");

    // Uçlar hâlâ birleşik mi?
    double sx, sy, ex, ey;
    box.getGripPosition(c, START_POINT, sx, sy);
    box.getGripPosition(c, END_POINT, ex, ey);
    double dh = std::fmin(std::hypot(sx - h->x1, sy - h->y1), std::hypot(ex - h->x1, ey - h->y1));
    double dv = std::fmin(std::hypot(sx - v->x1, sy - v->y1), std::hypot(ex - v->x1, ey - v->y1));
    check(dh < 1.0 && dv < 1.0, "Pah çizgisinin uçları köşe çizgileriyle birleşik KALMALI");
}

// Dokunulan taraf farklıysa köşe de farklı olmalı.
static void test_chamfer_picks_touched_corner() {
    printf("test_chamfer_picks_touched_corner\n");
    ShapeBox box;
    auto* h = box.create_line(-100, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, -100, 0, 100, 2.0f, 1, 1, 1);
    // SOL-ALT bölgeye dokun
    check(box.chamferAt(h, -50, 0, v, 0, -50, 10.0f), "Sol-alt köşe pahlanmalı");
    Line* c = findChamferLine(box);
    check(c != nullptr, "Pah çizgisi oluşmalı");
    if (!c) return;
    check(c->x1 <= 0.01f && c->y1 <= 0.01f && c->x2 <= 0.01f && c->y2 <= 0.01f,
          "Pah çizgisi DOKUNULAN bölgede (sol-alt) olmalı");
}

// Paralel çizgiler ve çok büyük mesafe reddedilmeli, mesaj verilmeli.
static void test_chamfer_rejects_invalid() {
    printf("test_chamfer_rejects_invalid\n");
    {
        ShapeBox box;
        auto* a = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
        auto* b = box.create_line(0, 30, 100, 30, 2.0f, 1, 1, 1);
        check(!box.chamferAt(a, 50, 0, b, 50, 30, 10.0f), "Paralel çizgiler reddedilmeli");
        check(!box.consumeConstraintWarning().empty(), "Açıklayıcı mesaj verilmeli");
    }
    {
        ShapeBox box;
        auto* h = box.create_line(0, 0, 30, 0, 2.0f, 1, 1, 1);
        auto* v = box.create_line(0, 0, 0, 30, 2.0f, 1, 1, 1);
        check(!box.chamferAt(h, 15, 0, v, 0, 15, 100.0f), "Çok büyük mesafe reddedilmeli");
        check(!box.consumeConstraintWarning().empty(), "Açıklayıcı mesaj verilmeli");
        check(approx(h->x1, 0.0, 0.1) && approx(h->x2, 30.0, 0.1),
              "Reddedilince çizgiler DEĞİŞMEMELİ");
        check(findChamferLine(box) == nullptr, "Reddedilince pah çizgisi oluşmamalı");
    }
    {
        ShapeBox box;
        auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
        auto* ring = box.create_ring(50, 50, 20, 2.0f, 32, 1, 1, 1);
        check(!box.chamferAt(h, 50, 0, ring, 70, 50, 10.0f),
              "v1 kapsamı dışı (çizgi-daire) reddedilmeli");
    }
}

// Pah geri alınabilmeli.
static void test_chamfer_undo_restores() {
    printf("test_chamfer_undo_restores\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    box.pushState();
    int before = (int)box.shapes.size();

    box.chamferAt(h, 50, 0, box.shapes[1], 0, 50, 10.0f);
    check((int)box.shapes.size() == before + 1, "Pah bir çizgi eklemeli");
    box.undo();
    check((int)box.shapes.size() == before, "Undo pah çizgisini kaldırmalı");
    check(findChamferLine(box) == nullptr, "Undo sonrası pah çizgisi kalmamalı");
}

// Aynı köşeye tekrar pah uygulamak eskisini yeni mesafeyle DEĞİŞTİRİR
// (Fillet'teki aynı regresyonun kaynağı — üst üste binmemeli).
static void test_chamfer_replaces_existing() {
    printf("test_chamfer_replaces_existing\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    check(box.chamferAt(h, 50, 0, v, 0, 50, 10.0f), "İlk pah");
    int chamfers = 0;
    for (auto* sh : box.shapes) if (auto* l = dynamic_cast<Line*>(sh)) if (l->isChamferEdge) chamfers++;
    check(chamfers == 1, "Önce tek pah çizgisi olmalı");

    check(box.chamferAt(h, 50, 0, v, 0, 50, 25.0f), "İkinci pah da başarılı olmalı");
    chamfers = 0;
    for (auto* sh : box.shapes) if (auto* l = dynamic_cast<Line*>(sh)) if (l->isChamferEdge) chamfers++;
    check(chamfers == 1, "Yine TEK pah çizgisi olmalı (asıl regresyon)");
    check(approx(h->x1, 25.0, 0.2) && approx(v->y1, 25.0, 0.2),
          "Çizgiler yeni kesme noktalarına taşınmalı");
    check(box.coincidentGroups.size() == 2, "Eski pahın çakışıklıkları da temizlenmeli");
}

// Değiştirme GEÇERSİZ bir mesafeyle denenirse mevcut pah KAYBOLMAMALI.
static void test_chamfer_invalid_retry_keeps_existing() {
    printf("test_chamfer_invalid_retry_keeps_existing\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    box.chamferAt(h, 50, 0, v, 0, 50, 10.0f);

    check(!box.chamferAt(h, 50, 0, v, 0, 50, 500.0f), "Çok büyük mesafe reddedilmeli");
    int chamfers = 0;
    Line* c = nullptr;
    for (auto* sh : box.shapes) if (auto* l = dynamic_cast<Line*>(sh)) if (l->isChamferEdge) { chamfers++; c = l; }
    check(chamfers == 1, "Mevcut pah KORUNMALI (silme doğrulamadan SONRA olmalı)");
    if (c) check(approx(h->x1, 10.0, 0.2), "Eski kesme noktası değişmemeli");
}

// Bir üçgenin üçüncü kenarı, pah'ın onu yanlışlıkla "eski pah" sanıp silmesine
// yol AÇMAMALI — isChamferEdge bayrağı olmayan bir çizgi asla oldChamfer olarak
// seçilmemeli (kullanıcının gerçek geometrisi kaybolmasın).
static void test_chamfer_does_not_delete_real_triangle_edge() {
    printf("test_chamfer_does_not_delete_real_triangle_edge\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    // Üçgeni tamamlayan gerçek kenar: h'nin ucundan v'nin ucuna
    auto* hyp = box.create_line(100, 0, 0, 100, 2.0f, 1, 1, 1);
    box.linkCoincident(hyp, START_POINT, h, END_POINT);
    box.linkCoincident(hyp, END_POINT, v, END_POINT);
    box.pushState();
    int before = (int)box.shapes.size();

    check(box.chamferAt(h, 50, 0, v, 0, 50, 10.0f), "Köşe pahlanmalı");
    // hyp hâlâ shapes içinde olmalı (silinmemiş)
    bool hypStillThere = std::find(box.shapes.begin(), box.shapes.end(), hyp) != box.shapes.end();
    check(hypStillThere, "Gerçek üçgen kenarı SİLİNMEMELİ");
    check((int)box.shapes.size() == before + 1, "Yalnızca YENİ pah çizgisi eklenmeli, hyp silinmemeli");
}

// Birbirine ulaşmayan çizgilerde çeşitli yerleşimler.
static void test_chamfer_gapped_lines_variants() {
    printf("test_chamfer_gapped_lines_variants\n");
    struct C { float ax1,ay1,ax2,ay2, bx1,by1,bx2,by2, tax,tay, tbx,tby, d; const char* name; };
    C cases[] = {
        {40,0,100,0,   0,40,0,100,    70,0,  0,70,  10, "L boşluklu"},
        {80,0,200,0,   0,80,0,200,   140,0,  0,140, 10, "boşluk büyük"},
        {60,20,160,60, 20,60,60,160, 110,40, 40,110,10, "eğik, boşluklu"},
        {60,0,200,0,   60,20,200,80, 130,0, 130,50, 10, "dar açı, boşluklu"},
    };
    for (auto& c : cases) {
        ShapeBox box;
        auto* la = box.create_line(c.ax1,c.ay1,c.ax2,c.ay2, 2.0f,1,1,1);
        auto* lb = box.create_line(c.bx1,c.by1,c.bx2,c.by2, 2.0f,1,1,1);
        check(box.chamferAt(la, c.tax,c.tay, lb, c.tbx,c.tby, c.d),
              "Birbirine ulaşmayan çizgiler de pahlanabilmeli");
        Line* ch = findChamferLine(box);
        check(ch != nullptr, "Pah çizgisi oluşmalı");
    }
}

// ── Faz 1 araçlarının BİRLİKTE çalışması (entegrasyon testleri) ─────────────
// Her araç ayrı ayrı test edildi; burası TEK bir araçta görünmeyen, iki aracın
// ETKİLEŞİMİNDE ortaya çıkabilecek hataları arıyor (kullanıcı isteği: "farklı
// senaryolarda sorun çıkıyor mu görelim").

// GERÇEK BULUNAN HATA: bir köşeyi Yuvarlat, SONRA AYNI köşeyi Pahla — eski yay
// FilletTool'un kendi aradığı tipte değildi (CornerArtifacts eklenene kadar
// yalnızca Arc+GC_TANGENT aranıyordu, Chamfer'ın bıraktığı Line+isChamferEdge
// GÖRÜLMÜYORDU) — la/lb'nin ucu yeni kesme noktasına taşınınca eski yayla
// çakışıklığı/teğetliği KOPUYOR, yay sahnede YETİM kalıyordu. Aynı hata ters
// yönde de vardı (Pah sonra Yuvarlat). CornerArtifacts::findFilletArc/
// findChamferLine ikisi de HER İKİ tipe bakacak şekilde düzeltildi.
static void test_fillet_then_chamfer_same_corner_no_orphan() {
    printf("test_fillet_then_chamfer_same_corner_no_orphan\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    check(box.filletAt(h, 50, 0, v, 0, 50, 10.0f), "Önce yuvarlatma");
    check(findArc(box) != nullptr, "Yay oluşmalı");

    check(box.chamferAt(h, 50, 0, v, 0, 50, 10.0f), "Aynı köşeye pah da uygulanabilmeli");
    check(findArc(box) == nullptr, "Eski yay YETİM kalmamalı, silinmeli");
    int chamferLines = 0;
    for (auto* sh : box.shapes) if (auto* l = dynamic_cast<Line*>(sh)) if (l->isChamferEdge) chamferLines++;
    check(chamferLines == 1, "Tek bir pah çizgisi olmalı");
    check(box.coincidentGroups.size() == 2, "Yalnızca pah çizgisinin İKİ çakışıklığı kalmalı (yayınkiler silinmeli)");
}

// Ters yön: önce Pah, sonra AYNI köşeye Yuvarlat.
static void test_chamfer_then_fillet_same_corner_no_orphan() {
    printf("test_chamfer_then_fillet_same_corner_no_orphan\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    check(box.chamferAt(h, 50, 0, v, 0, 50, 10.0f), "Önce pah");
    Line* c = findChamferLine(box);
    check(c != nullptr, "Pah çizgisi oluşmalı");

    check(box.filletAt(h, 50, 0, v, 0, 50, 10.0f), "Aynı köşeye yuvarlatma da uygulanabilmeli");
    check(findChamferLine(box) == nullptr, "Eski pah çizgisi YETİM kalmamalı, silinmeli");
    Arc* a = findArc(box);
    check(a != nullptr, "Yay oluşmalı");
    check(box.coincidentGroups.size() == 2, "Yalnızca yayın İKİ çakışıklığı kalmalı (pahınkiler silinmeli)");
    check(box.hasGeometricConstraintPair(a, h, GC_TANGENT) && box.hasGeometricConstraintPair(a, v, GC_TANGENT),
          "Yay her iki çizgiye de teğet olmalı");
}

// Bir yuvarlatma yayının kendisi Öteleme/Aynala/Dizi/Döndür/Ölçekle ile
// kopyalanabilmeli — kaynak yayın teğetlik/çakışıklık kısıtları olması kopyalama
// mantığını (salt geometri okuyor) etkilememeli.
static void test_copy_tools_work_on_fillet_arc() {
    printf("test_copy_tools_work_on_fillet_arc\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    box.filletAt(h, 50, 0, v, 0, 50, 10.0f);
    Arc* arc = findArc(box);
    if (!arc) { check(false, "yay yok"); return; }
    float r = arc->getRadius(), cx = arc->getCenterX(), cy = arc->getCenterY();

    check(box.offsetAt(arc, cx + r + 5, cy, 5.0f), "Yay Ötelenebilmeli");
    check(box.mirrorAt(arc, nullptr, CMC_AXIS_X), "Yay Aynalanabilmeli");
    check(box.arrayAt(arc, 200.0f, 0.0f, 2), "Yay Dizilenebilmeli");
    check(box.rotateAt(arc, 0, 0, 30.0f), "Yay Döndürülebilmeli");
    check(box.scaleAt(arc, 0, 0, 2.0f), "Yay Ölçeklenebilmeli");
    // Orijinal yay hâlâ sağlam: yarıçap/merkez değişmemeli, kısıtları korunmalı.
    check(approx(arc->getRadius(), r, 0.05) && approx(arc->getCenterX(), cx, 0.05) &&
          approx(arc->getCenterY(), cy, 0.05), "Kopyalama işlemleri orijinal yayı BOZMAMALI");
    check(box.hasGeometricConstraintPair(arc, h, GC_TANGENT), "Orijinal yayın teğetliği KORUNMALI");
}

// Bir pah çizgisinin (isChamferEdge=true) kendisi de kopyalanabilmeli; KOPYA
// isChamferEdge bayrağını taşımamalı (bağımsız düz bir çizgi, "köşenin pahı"
// kavramsal olarak artık geçerli değil).
static void test_copy_tools_work_on_chamfer_line() {
    printf("test_copy_tools_work_on_chamfer_line\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    box.chamferAt(h, 50, 0, v, 0, 50, 10.0f);
    Line* c = findChamferLine(box);
    if (!c) { check(false, "pah cizgisi yok"); return; }

    check(box.mirrorAt(c, nullptr, CMC_AXIS_Y), "Pah çizgisi Aynalanabilmeli");
    Line* copy = dynamic_cast<Line*>(box.shapes.back());
    check(copy != nullptr, "Kopya bir Line olmalı");
    if (copy) check(!copy->isChamferEdge, "Kopya isChamferEdge TAŞIMAMALI");
    check(c->isChamferEdge, "Orijinal pah çizgisi bayrağını KORUMALI");
}

// Karma bir zincir: Yuvarlat → yayı Ötele → ötelenmiş kopyayı Aynala. Üç
// aracın art arda ürettiği geometri sağlam olmalı (undo ile de tek tek geri
// alınabilmeli).
static void test_chained_fillet_offset_mirror() {
    printf("test_chained_fillet_offset_mirror\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    box.pushState();
    int base = (int)box.shapes.size();

    check(box.filletAt(h, 50, 0, v, 0, 50, 10.0f), "1: yuvarlatma");
    Arc* arc = findArc(box);
    if (!arc) { check(false, "yay yok"); return; }
    check(box.offsetAt(arc, arc->getCenterX() + arc->getRadius() + 5, arc->getCenterY(), 5.0f), "2: yayı ötele");
    // 2026-11-07: öteleme bağlı ZİNCİRİN tamamını öteler (h' + yay' + v'), yay kopyası ortada.
    Arc* offsetArc = nullptr;
    for (Shape* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) if (a != arc) offsetArc = a;
    check(offsetArc != nullptr, "Ötelenmiş kopya bir Arc olmalı");
    if (!offsetArc) return;
    check(box.mirrorAt(offsetArc, nullptr, CMC_AXIS_Y), "3: ötelenmiş kopyayı aynala");
    Arc* mirrored = dynamic_cast<Arc*>(box.shapes.back());
    check(mirrored != nullptr, "Aynalanmış kopya bir Arc olmalı");
    if (mirrored) check(mirrored->getCenterX() < 0, "Aynalanmış kopya Y ekseninin karşı tarafında olmalı");

    // fillet(+1 yay) + zincir öteleme(+3) + aynala(+1); fillet h/v'yi SİLMEDİ (kırptı).
    check((int)box.shapes.size() == base + 5, "Zincir 5 yeni şekil eklemeli");

    box.undo(); // mirror'ı geri al
    check((int)box.shapes.size() == base + 4, "Undo yalnızca aynalamayı kaldırmalı");
    box.undo(); // offset'i geri al
    check((int)box.shapes.size() == base + 1, "Undo ötelemeyi (zinciriyle) kaldırmalı");
    box.undo(); // fillet'i geri al
    check((int)box.shapes.size() == base, "Undo yuvarlatmayı da kaldırınca başlangıca dönmeli");
    check(findArc(box) == nullptr, "Hiç yay kalmamalı");
}

// ── Entegrasyon testleri, ikinci tur ────────────────────────────────────────

// Fillet iki çizgi arasına konur; SONRA o iki çizgiden BİRİ silinirse yay da
// KADEMELİ olarak silinmeli (kullanıcı kararı: "yarım fillet" sahnede yetim
// bırakılmasın). Aynı kural Chamfer çizgisi için de geçerli.
static void test_deleting_one_fillet_line_cascades_to_arc() {
    printf("test_deleting_one_fillet_line_cascades_to_arc\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    box.filletAt(h, 50, 0, v, 0, 50, 10.0f);
    check(findArc(box) != nullptr, "Yay oluşmalı");

    h->body->isSelected = true; // Kırp/Öteleme gibi hitTest yerine doğrudan seç
    box.deleteSelected();

    check(std::find(box.shapes.begin(), box.shapes.end(), h) == box.shapes.end(), "h silinmeli");
    check(findArc(box) == nullptr, "Yay da KADEMELİ olarak silinmeli (yarım fillet sahnede kalmamalı)");
    check(std::find(box.shapes.begin(), box.shapes.end(), v) != box.shapes.end(), "v ETKİLENMEMELİ, kalmalı");
}

// Aynı kural Chamfer için de geçerli.
static void test_deleting_one_chamfer_line_cascades_to_chamfer_edge() {
    printf("test_deleting_one_chamfer_line_cascades_to_chamfer_edge\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    box.chamferAt(h, 50, 0, v, 0, 50, 10.0f);
    check(findChamferLine(box) != nullptr, "Pah çizgisi oluşmalı");

    v->body->isSelected = true;
    box.deleteSelected();

    check(std::find(box.shapes.begin(), box.shapes.end(), v) == box.shapes.end(), "v silinmeli");
    check(findChamferLine(box) == nullptr, "Pah çizgisi de KADEMELİ olarak silinmeli");
    check(std::find(box.shapes.begin(), box.shapes.end(), h) != box.shapes.end(), "h ETKİLENMEMELİ, kalmalı");
}

// Bir çizginin İKİ ucu da AYRI köşelerde yuvarlatılmışsa (iki farklı fillet
// yayına teğet), o çizgi silinince İKİSİ de kademeli silinmeli.
static void test_deleting_line_with_fillets_on_both_ends_cascades_to_both_arcs() {
    printf("test_deleting_line_with_fillets_on_both_ends_cascades_to_both_arcs\n");
    ShapeBox box;
    auto* mid = box.create_line(-50, 0, 150, 0, 2.0f, 1, 1, 1); // İKİ ucu da bir köşeye denk gelsin
    auto* left = box.create_line(-50, 0, -50, 50, 2.0f, 1, 1, 1);   // mid'in SOL ucundaki köşe
    auto* right = box.create_line(150, 0, 150, 50, 2.0f, 1, 1, 1);  // mid'in SAĞ ucundaki köşe
    check(box.filletAt(mid, -40, 0, left, -50, 10, 5.0f), "Sol köşe yuvarlatılmalı");
    check(box.filletAt(mid, 140, 0, right, 150, 10, 5.0f), "Sağ köşe yuvarlatılmalı");
    int arcs = 0;
    for (auto* sh : box.shapes) if (dynamic_cast<Arc*>(sh)) arcs++;
    check(arcs == 2, "İki ayrı yay oluşmalı");

    mid->body->isSelected = true;
    box.deleteSelected();

    arcs = 0;
    for (auto* sh : box.shapes) if (dynamic_cast<Arc*>(sh)) arcs++;
    check(arcs == 0, "mid silinince HER İKİ yay da kademeli silinmeli");
}

// ── Entegrasyon testleri, üçüncü tur: projenin TÜM geçmişi bir arada ────────
// Kullanıcı isteği: yalnızca bugünkü eklemeleri değil, projenin başından beri
// eklenen HER ŞEYİ (eski kısıtlama tipleri: Teğet/Paralel/Eş-uzunluk/Yarıçap/
// eksen-pin/Nokta-Şekil-Üzerinde) yeni Faz-1 araçlarıyla birlikte test et.

// Fillet VE Chamfer aynı sahnede bir arada kaydedilip yüklenince ikisi de
// sağlam kalmalı — özellikle Line::isChamferEdge bayrağı (2026-08-23'te
// eklendi) JSON'a yazılıp geri okunmalı, yoksa yükleme sonrası CornerArtifacts
// artık o pah çizgisini TANIMAZ, gelecekte "eskisini bul/değiştir" bozulurdu.
static void test_save_load_roundtrip_fillet_and_chamfer_together() {
    printf("test_save_load_roundtrip_fillet_and_chamfer_together\n");
    ShapeBox box;
    auto* h1 = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v1 = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    box.filletAt(h1, 50, 0, v1, 0, 50, 10.0f);
    auto* h2 = box.create_line(200, 0, 300, 0, 2.0f, 1, 1, 1);
    auto* v2 = box.create_line(200, 0, 200, 100, 2.0f, 1, 1, 1);
    check(box.chamferAt(h2, 250, 0, v2, 200, 50, 10.0f), "İkinci köşe pahlanabilmeli");
    check(findChamferLine(box) != nullptr, "Pah çizgisi kaydetmeden ÖNCE var olmalı");

    std::string data = box.save();
    ShapeBox loaded;
    check(loaded.load(data), "Yükleme başarılı olmalı");
    check(findArc(loaded) != nullptr, "Yay yüklemeden SONRA da var olmalı");
    Line* cham = findChamferLine(loaded);
    check(cham != nullptr, "Pah çizgisi yüklemeden SONRA da var olmalı");
    if (cham) check(cham->isChamferEdge, "isChamferEdge bayrağı YÜKLEMEDEN SONRA da true olmalı");

    // isChamferEdge gerçekten kalıcıysa: yüklenmiş sahnede AYNI köşeye tekrar
    // pah uygulamak eskisini DEĞİŞTİRMELİ (yeni bir tane EKLEMEMELİ).
    Line* lh2 = nullptr, *lv2 = nullptr;
    for (auto* s : loaded.shapes) {
        auto* l = dynamic_cast<Line*>(s);
        if (!l || l->isChamferEdge) continue;
        if (approx(l->y1, 0.0, 1.0) && approx(l->y2, 0.0, 1.0)) lh2 = l;
        else if (approx(l->x1, 200.0, 1.0) || approx(l->x2, 200.0, 1.0)) lv2 = l;
    }
    if (lh2 && lv2) {
        check(loaded.chamferAt(lh2, 250, 0, lv2, 200, 50, 15.0f), "Yüklenmiş sahnede aynı köşeye tekrar pah uygulanabilmeli");
        int chamferLines = 0;
        for (auto* s : loaded.shapes) if (auto* l = dynamic_cast<Line*>(s)) if (l->isChamferEdge) chamferLines++;
        check(chamferLines == 1, "Yükleme sonrası da 'eskisini değiştir' mantığı ÇALIŞMALI (isChamferEdge kalıcıydı)");
    }
}

// GERÇEK BULUNAN İKİNCİ HATA (2026-08-23): ilk "en az hareket" düzeltmesi yalnızca
// HİÇBİR çizgi H/V kilitli DEĞİLSE devreye giriyordu. Kullanıcı "hangi sırayla
// verirsem vereyim büyük açıya gidiyor" dedi — kök neden: chamfer'lanan köşenin
// çizgilerinden biri (çok yaygın bir kurulum: bir L köşesi genelde Yatay/Dikey
// kısıtlarıyla çizilir) H/V kilitliyse, value-flip'in ESKİ HALİ ("İKİSİ de H/V
// kilitli DEĞİLSE") bloğu YANLIŞLIKLA ATLIYORDU — oysa "kim sabit kalsın" (H/V
// önceliği) ile "value flip" TAMAMEN BAĞIMSIZ eksenler (rotationNeededForValue'nun
// kanıtladığı cebirsel özdeşlik): H/V kilidi sadece kimin sabit kalacağını
// belirliyor, dönüş MİKTARINI değil. Düzeltme: value-flip artık KOŞULSUZ deneniyor
// (yalnızca "her iki taraf da kilitli" durumunda zaten zararsız/etkisiz kalıyor).
static void test_angle_after_chamfer_with_one_hv_locked_is_order_independent() {
    printf("test_angle_after_chamfer_with_one_hv_locked_is_order_independent\n");
    float storedValues[2];
    float endX[2], endY[2];
    for (int order = 0; order < 2; ++order) {
        ShapeBox box;
        auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
        auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
        check(box.addHorizontal(h), "Yatay kısıtı kurulmalı"); // yalnızca h kilitli, v SERBEST
        box.chamferAt(h, 50, 0, v, 0, 50, 10.0f);
        bool ok = (order == 0) ? box.addAngle(h, v, CMC_GRIP, 60.0f)
                                : box.addAngle(v, h, CMC_GRIP, 60.0f);
        check(ok, "Pahlı köşede, H kilitli çizgi hangi sırada seçilirse seçilsin açı kurulmalı");
        check(approx(h->x1, 10.0, 0.1) && approx(h->y1, 0.0, 0.1) &&
              approx(h->x2, 100.0, 0.1) && approx(h->y2, 0.0, 0.1),
              "H kilitli çizgi HİÇ KIPIRDAMAMALI");
        storedValues[order] = box.geometricConstraints.back().value;
        endX[order] = v->x2; endY[order] = v->y2;
        double swing = std::fabs(std::remainder(
            std::atan2(v->y2 - v->y1, v->x2 - v->x1) * 180.0 / M_PI - 90.0, 360.0));
        check(swing < 45.0, "Serbest (v) çizgi BÜYÜK bir sıçrama yapmamalı, hangi sırada seçilirse seçilsin");
    }
    // İKİ SIRA da AYNI fiziksel sonucu üretmeli (v'nin serbest ucu aynı yerde).
    check(approx(endX[0], endX[1], 0.5) && approx(endY[0], endY[1], 0.5),
          "İki seçim sırası da AYNI geometrik sonucu üretmeli");
}

static void test_angle_order_independent_after_chamfer() {
    printf("test_angle_order_independent_after_chamfer\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    box.chamferAt(h, 50, 0, v, 0, 50, 10.0f);
    float hDx0 = h->x2 - h->x1, hDy0 = h->y2 - h->y1;
    float vDx0 = v->x2 - v->x1, vDy0 = v->y2 - v->y1;

    check(box.addAngle(v, h, CMC_GRIP, 60.0f), "Pahlı köşede açı kurulmalı (TERS sıra)");
    auto angleBetween = [](double ax, double ay, double bx, double by) {
        double a = std::atan2(ay, ax), b = std::atan2(by, bx);
        return std::fabs(std::remainder(b - a, 2.0 * M_PI)) * 180.0 / M_PI;
    };
    double resultAngle = angleBetween(h->x2 - h->x1, h->y2 - h->y1, v->x2 - v->x1, v->y2 - v->y1);
    check(approx(resultAngle, 60.0, 1.0), "Çizgiler arasındaki GERÇEK açı 60° olmalı");
    // Hiçbir çizgi orijinal yönünden 90°'den FAZLA sapmamalı (eski hata: 150° sıçrama).
    auto swingDeg = [](double odx, double ody, double ndx, double ndy) {
        double o = std::atan2(ody, odx), n = std::atan2(ndy, ndx);
        return std::fabs(std::remainder(n - o, 2.0 * M_PI)) * 180.0 / M_PI;
    };
    double hSwing = swingDeg(hDx0, hDy0, h->x2 - h->x1, h->y2 - h->y1);
    double vSwing = swingDeg(vDx0, vDy0, v->x2 - v->x1, v->y2 - v->y1);
    check(hSwing < 90.0 && vSwing < 90.0, "Ne h ne v büyük (>90°) bir sıçrama yapmamalı");
}

// GERÇEK cihaz hatasının kök nedenini kilitleyen regresyon: ConstraintResiduals.cpp'nin
// GC_ANGLE dalı, rotLine'ın pivot (menteşe) ucu x1/x2'den HANGİSİYSE ona göre hedef
// yönü DOĞRU işaretle uygulamıyordu — pivot x1'deyken (yukarıdaki
// test_angle_order_independent_after_chamfer'ın kurduğu sahne TAM OLARAK bu) tesadüfen
// doğru sonuç veriyordu, pivot x2'deyken (bu testte KASITLI olarak öyle kurulan sahne)
// hedef açı sessizce +180° kayıyordu (2026-08-24 cihazda bulundu: teşhis logu ile
// birebir doğrulandı — üç önceki düzeltme turu buna hiç bakmamıştı, hepsi pivot x1'de
// olan senaryolarla test edilmişti). Köşe burada, yukarıdaki testin AKSİNE, çizgilerin
// X2/Y2 (ikinci) ucunda kuruluyor — dokunuş noktaları X1/Y1 tarafını (uzak/kalan tarafı)
// işaret ediyor, bu yüzden ChamferTool X2 ucunu köşeye kırpıyor, pivot X2'de kalıyor.
static void test_angle_after_chamfer_pivot_at_second_endpoint() {
    printf("test_angle_after_chamfer_pivot_at_second_endpoint\n");
    ShapeBox box;
    auto* h = box.create_line(100, 0, 0, 0, 2.0f, 1, 1, 1);   // x2=(0,0) = köşe
    auto* v = box.create_line(0, 100, 0, 0, 2.0f, 1, 1, 1);   // x2=(0,0) = köşe
    box.chamferAt(h, 50, 0, v, 0, 50, 10.0f);
    // Pah'ın gerçekten x2 ucunu kırptığını doğrula (x1 uzak/kalan uç, DEĞİŞMEMELİ).
    check(approx(h->x1, 100.0, 0.1) && approx(h->y1, 0.0, 0.1), "h'nin uzak ucu (x1) değişmemeli");
    check(approx(v->x1, 0.0, 0.1) && approx(v->y1, 100.0, 0.1), "v'nin uzak ucu (x1) değişmemeli");
    check(!approx(h->x2, 0.0, 0.1) || !approx(h->y2, 0.0, 0.1), "h'nin köşe ucu (x2) pah ile kırpılmış olmalı");

    check(box.addAngle(h, v, CMC_GRIP, 60.0f), "Pahlı köşede (pivot x2'de) açı kurulmalı");
    auto angleBetween = [](double ax, double ay, double bx, double by) {
        double a = std::atan2(ay, ax), b = std::atan2(by, bx);
        return std::fabs(std::remainder(b - a, 2.0 * M_PI)) * 180.0 / M_PI;
    };
    double resultAngle = angleBetween(h->x2 - h->x1, h->y2 - h->y1, v->x2 - v->x1, v->y2 - v->y1);
    check(approx(resultAngle, 60.0, 1.0),
          "Çizgiler arasındaki GERÇEK açı 60° olmalı (DÜZELTME ÖNCESİ: sessizce 240° oluyordu)");
}

// Fillet'ın teğet noktaları TÜRETİLMİŞ DEĞİLDİR (2026-08-30'da ölçüldü): yayın ve
// çizgilerin uçları oraya çakışıklıkla bağlanır, `addIntersection`ın grip koruması
// kesişim işareti üretilmesini zaten engeller. Bu testin amacı o ölçümü SABİTLEMEK —
// "fillet sonrası iki türetilmiş nokta doğuyor" varsayımı YANLIŞTI.
static void test_fillet_tangent_points_are_not_derived() {
    printf("test_fillet_tangent_points_are_not_derived\n");
    ShapeBox box;
    auto* h = box.create_line(-30, 0, 100, 0, 2.0f, 1, 1, 1);   // köşeyi AŞAN çizgiler
    auto* v = box.create_line(0, -30, 0, 100, 2.0f, 1, 1, 1);
    check(box.filletAt(h, 50, 0, v, 0, 50, 10.0f), "Yuvarlatma başarılı olmalı");
    check(box.intersectionRecords.empty(),
          "Fillet teğet noktalarında türetilmiş kesişim noktası OLUŞMAMALI");
    check(box.coincidentGroups.size() == 2,
          "Teğet noktaları çakışıklık gruplarının normal grip'leridir");
}

// ═══════════════════════════════════════════════════════════════════════════
// SENARYONUN DEVAMI: YUVARLATILMIŞ / PAHLANMIŞ RAY PROFİLİ (2026-09-01)
//
// Kullanıcının seçtiği yön: "senaryoyu daha da büyütelim, daha fazla test."
// Elde hazır zemin `buildRailProfile` (ray üzerinde duran kapalı yamuk) idi;
// buradan devam olarak yamuğa Yuvarlatma (Fillet) ve Pah (Chamfer) uygulandı.
// Bu, PROFİLİ DEĞİŞTİREN araçları ilk kez ÖLÇÜLÜ, kapalı, tek bağlı bileşenli
// bir sahnede çalıştırıyor — ve iki gerçek bulgu çıkardı (ikisi de düzeltildi,
// aşağıdaki testler ikisini de kilitliyor):
//
//   1) YUVARLATMA YARIÇAPI HİÇ KAYDEDİLMİYORDU. İki teğetlik yalnızca yayın
//      sonsuz doğrulara DEĞDİĞİNİ söyler, ne kadar BÜYÜK olduğunu değil —
//      yarıçap serbest bir DOF'tu. Ölçüldü: üst çizgi 20 kare sürüklenince
//      yaylar 15 → 68.97 ve 15 → 33.50 oluyor, profil çarpılıyordu. Düzeltme:
//      `FilletTool` dialoga girilen yarıçapı yaya GC_RADIUS olarak bağlıyor.
//
//   2) TAŞINAN UCUN KONUM KISITLARI BIRAKILMIYORDU. Yuvarlat/Pah/Uzat bir ucu
//      taşırken çakışıklığı + GC_LENGTH'i bırakıyordu ama GC_POINT_ON_SHAPE ve
//      GC_FIXED_POINT'i bırakmıyordu. Sonuç SESSİZ bir çelişki: sahne artık
//      çözülemiyor (`enforceConstraintsStrict` bir daha HİÇ true dönmüyor) ve
//      ilk sürüklemede yay r ≈ 0'a ÇÖKÜYOR (ölçüldü: 10.000 → 0.001).
//      Düzeltme: `ExtendTool::releaseConstraintsForEndpointMove` bu ikisini de
//      bırakıyor — GC_LENGTH ile tam olarak aynı sınıf.
//
// ÖNEMLİ, BİLİNÇLİ İSTİSNA: GC_SYMMETRIC BIRAKILMIYOR. O bir "şurada dur"
// kilidi değil, İKİ grip arasında bir BAĞ — ucu taşımak çelişki yaratmaz,
// çözücü aynadaki eşi taşıyarak sağlar (ölçüldü, simetri hatası → 0.0000).
// Bırakılsaydı kullanıcının canlı simetrisi sebepsiz yere yok edilirdi.
// Bkz. test_fillet_keeps_the_symmetry_of_the_moved_grip.

struct FilletedRail { Line *h, *l2, *l3, *t; Arc *aL, *aR; };

// Ray profilini kurar ve İKİ TEPE köşesini `radius` ile yuvarlatır.
// Dokunma noktaları köşeden UZAK seçilir (hangi tarafın kalacağını belirler).
static FilletedRail buildFilletedRailProfile(ShapeBox& box, float radius) {
    FilletedRail f{};
    RailProfile p = buildRailProfile(box, /*anchorRail=*/true);
    f.h = p.h; f.l2 = p.l2; f.l3 = p.l3; f.t = p.t;
    box.filletAt(p.l2,  80, 41, p.t, 150, 80, radius); box.consumeConstraintWarning();
    box.filletAt(p.l3, 220, 41, p.t, 130, 80, radius); box.consumeConstraintWarning();
    std::vector<Arc*> arcs;
    for (Shape* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) arcs.push_back(a);
    if (arcs.size() == 2) { f.aL = arcs[0]; f.aR = arcs[1]; }
    return f;
}

// Yayın gerçekten iki çizgiye TEĞET olup olmadığı: merkezden sonsuz doğruya dik
// uzaklık = yarıçap. (Teğet residual'ı da tam olarak bunu ölçer.)
static double tangencyError(Arc* a, Line* l) {
    return std::fabs(perpDist(a->getCenterX(), a->getCenterY(), l) - a->getRadius());
}

// Yuvarlatılmış profilin BÜTÜN invaryantları tek yerde.
static void checkFilletedProfileIntact(FilletedRail& f, double radius, double eps, const char* tag) {
    std::string s(tag);
    check(approx(f.h->y1, f.h->y2, 0.15), s + ": ray yatay kalmalı");
    check(approx(f.t->y1, f.t->y2, 0.15), s + ": üst çizgi yatay kalmalı");
    check(approx(dirAngleDeg(f.h, f.l2), 120.0, 0.15), s + ": sol bacak açısı korunmalı");
    check(approx(dirAngleDeg(f.h, f.l3),  60.0, 0.15), s + ": sağ bacak açısı korunmalı");
    check(perpDist(f.l2->x2, f.l2->y2, f.h) < 0.15, s + ": sol ayak RAYDAN kopmamalı");
    check(perpDist(f.l3->x2, f.l3->y2, f.h) < 0.15, s + ": sağ ayak RAYDAN kopmamalı");
    check(approx(f.aL->getRadius(), radius, eps), s + ": sol yay yarıçapı korunmalı");
    check(approx(f.aR->getRadius(), radius, eps), s + ": sağ yay yarıçapı korunmalı");
    check(tangencyError(f.aL, f.l2) < eps && tangencyError(f.aL, f.t) < eps,
          s + ": sol yay iki çizgiye de teğet kalmalı");
    check(tangencyError(f.aR, f.l3) < eps && tangencyError(f.aR, f.t) < eps,
          s + ": sağ yay iki çizgiye de teğet kalmalı");
    // Köşe artık ÇAKIŞIK değil, yay ile KÖPRÜLENMİŞ: yayın uçları çizgilerin
    // uçlarına oturmalı (hangi ucun hangisi olduğu yayın yönüne göre değişir).
    auto touches = [](Arc* a, float x, float y) {
        return std::hypot(a->body->getStartX() - x, a->body->getStartY() - y) < 0.2 ||
               std::hypot(a->body->getEndX()   - x, a->body->getEndY()   - y) < 0.2;
    };
    check(touches(f.aL, f.l2->x1, f.l2->y1) && touches(f.aL, f.t->x1, f.t->y1),
          s + ": sol yay iki çizgiyi de birleştirmeli");
    check(touches(f.aR, f.l3->x1, f.l3->y1) && touches(f.aR, f.t->x2, f.t->y2),
          s + ": sağ yay iki çizgiyi de birleştirmeli");
}

// Kurulum: yuvarlatma profili KAPALI bırakıyor ve tüm kısıtlar yerine oturuyor.
static void test_filleted_rail_profile_builds_closed_and_tangent() {
    printf("test_filleted_rail_profile_builds_closed_and_tangent\n");
    ShapeBox box;
    FilletedRail f = buildFilletedRailProfile(box, 15.0f);
    check(f.aL && f.aR, "İki yuvarlatma yayı da oluşmalı");
    if (!f.aL || !f.aR) return;
    // + 2 SANAL KÖŞE: üst kenarın 100 ölçüsü artık iki sivri köşe arasında yaşıyor
    // (bkz. test_fillet_keeps_corner_dimensions_on_virtual_corner).
    check((int)box.shapes.size() == 8, "8 şekil: ray + 2 bacak + üst + 2 yay + 2 sanal köşe");
    check((int)box.coincidentGroups.size() == 4, "4 çakışıklık: her yay iki ucundan bağlı");
    int tan = 0, rad = 0;
    for (const auto& gc : box.geometricConstraints) {
        if (gc.type == GC_TANGENT) tan++;
        if (gc.type == GC_RADIUS)  rad++;
    }
    check(tan == 4, "Her yay iki çizgiye teğet: 4 teğetlik");
    check(rad == 2, "Her yayın yarıçapı ÖLÇÜ olarak kaydedilmiş olmalı");
    checkFilletedProfileIntact(f, 15.0, 0.05, "kurulum");
}

// BULGU 1'in doğrudan kaydı: dialoga girilen yarıçap bir ÖLÇÜDÜR.
static void test_fillet_records_its_radius_as_a_dimension() {
    printf("test_fillet_records_its_radius_as_a_dimension\n");
    ShapeBox box;
    FilletedRail f = buildFilletedRailProfile(box, 12.5f);
    if (!f.aL || !f.aR) return;
    check(box.hasGeometricConstraint(f.aL, GC_RADIUS), "Sol yayda yarıçap ölçüsü olmalı");
    check(box.hasGeometricConstraint(f.aR, GC_RADIUS), "Sağ yayda yarıçap ölçüsü olmalı");
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_RADIUS)
            check(approx(gc.value, 12.5, 0.001), "Ölçünün DEĞERİ kullanıcının girdiği yarıçap olmalı");
    check(approx(f.aL->getRadius(), 12.5, 0.05) && approx(f.aR->getRadius(), 12.5, 0.05),
          "Geometri de istenen yarıçapta olmalı");
}

// Yuvarlatma KISALTTIĞI çizginin uzunluk ölçüsünü bırakır — ölçü artık başka bir
// segmenti tarif ediyor olurdu. (Kırp'ın bilinen davranışıyla aynı sınıf.)
static void test_fillet_drops_the_length_dimension_of_the_shortened_line() {
    printf("test_fillet_drops_the_length_dimension_of_the_shortened_line\n");
    ShapeBox box;
    RailProfile p = buildRailProfile(box, true);
    check(box.hasGeometricConstraint(p.t, GC_LENGTH), "Önce üst çizgide uzunluk ölçüsü VAR");
    check(approx(lineLen(p.t), 100.0, 0.1), "Ölçü tutuyor");
    check(box.filletAt(p.l2, 80, 41, p.t, 150, 80, 15.0f), "Sol tepe köşesi yuvarlatılmalı");
    box.consumeConstraintWarning();
    check(!box.hasGeometricConstraint(p.t, GC_LENGTH),
          "Kısalan üst çizginin uzunluk ölçüsü BIRAKILMALI");
    check(lineLen(p.t) < 95.0, "Üst çizgi gerçekten kısalmış olmalı");
}

// ASIL KAZANIM: yarıçap ölçüsü sayesinde yuvarlatılmış profil sürüklemede RİJİT.
static void test_filleted_profile_stays_rigid_when_dragged() {
    printf("test_filleted_profile_stays_rigid_when_dragged\n");
    ShapeBox box;
    FilletedRail f = buildFilletedRailProfile(box, 15.0f);
    if (!f.aL || !f.aR) return;
    double leg0 = lineLen(f.l2), top0 = lineLen(f.t);

    // ÇOK KARELİ cihaz sürüklemesi şart (tek kare bu bileşende ~0.2 birim oynatır).
    DeviceDrag d = deviceDragBegin(box, f.t, BODY_LINE, f.t->x1, f.t->y1);
    for (int k = 1; k <= 20; k++) deviceDragFrame(d, f.t->x1 + 1.5f, f.t->y1 + 2.0f);
    check(d.rejected == 0, "Hiçbir kare reddedilmemeli");
    check(lineLen(f.l2) > leg0 + 10.0, "Profil gerçekten büyümüş olmalı");
    check(approx(lineLen(f.t), top0, 0.1), "Üst çizginin boyu değişmemeli (yayla köprülü köşe)");
    // Sürükleme sırasındaki artık, bilinen ve belgeli sınırdan geliyor: her kare
    // TEK bir LM çağrısı koşturur. Ek geçişler artığı tam sıfıra indiriyor.
    checkFilletedProfileIntact(f, 15.0, 0.1, "sürükleme");
    for (int i = 0; i < 5; i++) { box.enforceConstraintsStrict(f.h, NONE); box.consumeConstraintWarning(); }
    checkFilletedProfileIntact(f, 15.0, 0.02, "oturma");
    check(approx(lineLen(f.l2), lineLen(f.l3), 0.05), "Profil simetrik kalmalı");
}

// A/B KONTROLÜ — rijitliği sağlayan şeyin YARIÇAP ÖLÇÜSÜ olduğunun kanıtı.
// Ölçüler kaldırılıp AYNI sürükleme yapılınca yaylar şişiyor (ölçüldü: 15 → 68.97
// ve 15 → 33.50; iki yay birbirinden de ayrışıyor).
static void test_without_the_radius_dimension_the_fillet_arcs_balloon() {
    printf("test_without_the_radius_dimension_the_fillet_arcs_balloon\n");
    ShapeBox box;
    FilletedRail f = buildFilletedRailProfile(box, 15.0f);
    if (!f.aL || !f.aR) return;
    dropVirtualCorners(box);   // kontrol deneyi eski (sanal köşesiz) koşulda
    for (int i = (int)box.geometricConstraints.size() - 1; i >= 0; --i)
        if (box.geometricConstraints[i].type == GC_RADIUS) box.removeGeometricConstraintAt(i);
    box.consumeConstraintWarning();

    DeviceDrag d = deviceDragBegin(box, f.t, BODY_LINE, f.t->x1, f.t->y1);
    for (int k = 1; k <= 20; k++) deviceDragFrame(d, f.t->x1 + 1.5f, f.t->y1 + 2.0f);

    check(f.aL->getRadius() > 30.0 || f.aR->getRadius() > 30.0,
          "Ölçü YOKKEN en az bir yay belirgin biçimde şişmeli");
    check(std::fabs(f.aL->getRadius() - f.aR->getRadius()) > 5.0,
          "Ölçü YOKKEN iki yay birbirinden ayrışmalı");
    // Teğetlik yine de bozulmuyor — serbest olan yalnızca yayın BÜYÜKLÜĞÜ.
    check(tangencyError(f.aL, f.t) < 0.3 && tangencyError(f.aR, f.t) < 0.3,
          "Şişmiş olsalar da teğetlik matematiksel olarak korunmalı");
}

// Yuvarlatmadan SONRA verilen ölçü profili yeniden şekillendirir ama yayları BOZMAZ.
static void test_dimensioning_the_top_after_fillet_keeps_the_radii() {
    printf("test_dimensioning_the_top_after_fillet_keeps_the_radii\n");
    ShapeBox box;
    FilletedRail f = buildFilletedRailProfile(box, 15.0f);
    if (!f.aL || !f.aR) return;
    // Sanal köşe (2026-11-04) sonrası: üst kenarın 100'ü iki SİVRİ köşe arasında yaşıyor.
    // Kısalmış düz parçaya AYRICA uzunluk vermek aşırı kısıtlamadır ve SESSİZCE kabul
    // edilmemeli; yeniden boyutlandırma sivri köşe ölçüsünü düzenleyerek yapılır.
    Point* pL = nullptr; Point* pR = nullptr;
    for (Shape* s : box.shapes)
        if (auto* p = dynamic_cast<Point*>(s)) if (p->isConstruction) { if (!pL) pL = p; else pR = p; }
    check(pL && pR, "İki tepe köşesinde de sanal köşe olmalı");
    if (!pL || !pR) return;
    if (pL->x > pR->x) std::swap(pL, pR);
    check(!box.addLength(f.t, 60.0f), "Kısalmış düz parçaya ayrıca uzunluk vermek REDDEDİLMELİ (aşırı kısıtlı)");
    box.consumeConstraintWarning();
    check(box.addDistance(pL, BODY_POINT, pR, BODY_POINT, GC_DISTANCE_DIRECT, 80.0f, CMC_GRIP),
          "Sivri köşeler arası ölçü 100 → 80 düzenlenebilmeli");
    box.consumeConstraintWarning();
    check(approx(std::hypot(pR->x - pL->x, pR->y - pL->y), 80.0, 1e-3), "Sivri köşeler 80 aralıkta");
    // 120°'lik tepe köşesinde teğet mesafesi r/tan(60°): düz parça 80 − 2·15/√3.
    check(approx(lineLen(f.t), 80.0 - 2.0 * 15.0 / std::sqrt(3.0), 1e-2), "Düz parça köşelerden teğet payı kadar kısa");
    checkFilletedProfileIntact(f, 15.0, 0.05, "ölçü sonrası");
    check(approx(lineLen(f.l2), lineLen(f.l3), 0.05), "Profil simetrik kalmalı");
}

// Bütün sahne kaydet/yükle turundan sağ çıkmalı — teğetlikler VE yarıçap ölçüleri.
static void test_filleted_rail_profile_survives_save_load() {
    printf("test_filleted_rail_profile_survives_save_load\n");
    ShapeBox box;
    FilletedRail f = buildFilletedRailProfile(box, 15.0f);
    if (!f.aL || !f.aR) return;
    int sh0 = (int)box.shapes.size(), gc0 = (int)box.geometricConstraints.size(),
        cg0 = (int)box.coincidentGroups.size();

    std::string json = box.save();
    box.clear();
    box.load(json);

    check((int)box.shapes.size() == sh0, "Şekil sayısı korunmalı");
    check((int)box.geometricConstraints.size() == gc0, "Geometrik kısıtlar korunmalı");
    check((int)box.coincidentGroups.size() == cg0, "Çakışıklık grupları korunmalı");
    int tan = 0, rad = 0;
    for (const auto& gc : box.geometricConstraints) {
        if (gc.type == GC_TANGENT) tan++;
        if (gc.type == GC_RADIUS)  rad++;
    }
    check(tan == 4 && rad == 2, "4 teğetlik + 2 yarıçap ölçüsü korunmalı");
    for (Shape* s : box.shapes)
        if (auto* a = dynamic_cast<Arc*>(s))
            check(approx(a->getRadius(), 15.0, 0.05), "Yüklenen yay yarıçapı korunmalı");

    Line* nt = dynamic_cast<Line*>(box.shapes[3]);   // üst çizgi
    check(nt != nullptr, "Yüklenen üst çizgi bulunmalı");
    if (!nt) return;
    nt->updateFromGrip(BODY_LINE, nt->x1 + 10, nt->y1 + 15, 0, 0);
    check(box.enforceConstraintsStrict(nt, BODY_LINE), "Yükleme sonrası sürükleme çözülmeli");
}

// Yuvarlatılmış bir bacağı silmek KENDİ yayını da götürür, ÖTEKİ yayı bırakır.
static void test_deleting_a_filleted_leg_cascades_only_its_own_arc() {
    printf("test_deleting_a_filleted_leg_cascades_only_its_own_arc\n");
    ShapeBox box;
    FilletedRail f = buildFilletedRailProfile(box, 15.0f);
    if (!f.aL || !f.aR) return;
    Arc* keep = f.aR;
    f.l2->body->isSelected = true;
    box.deleteSelected();
    box.consumeConstraintWarning();
    check((int)box.shapes.size() == 5, "Bacak + KENDİ yayı + KENDİ sanal köşesi gitmeli (8 → 5)");
    int arcs = 0;
    bool keepAlive = false;
    for (Shape* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) { arcs++; if (a == keep) keepAlive = true; }
    check(arcs == 1 && keepAlive, "ÖTEKİ yay sahnede kalmalı");
}

// ───────────────────────────────────────────────────────────────────────────
// BULGU 2'nin regresyon testleri: taşınan ucun konum kısıtları bırakılıyor mu?
// ───────────────────────────────────────────────────────────────────────────

// Rayın SOL ucu (0,1.5)'e çivili ve sol bacağın ayağı `PointOnShape` ile rayda.
// Bu köşeyi yuvarlatmak İKİ ucu da taşır: çivi ve ayak kısıtı hükümsüz kalır.
// DÜZELTME ÖNCESİ ölçüldü: ikisi de sahnede kalıyor, enforceConstraintsStrict
// HİÇ true dönmüyor, ilk sürüklemede yay r 10.000 → 0.001'e ÇÖKÜYORDU.
static void test_fillet_releases_stale_pins_of_the_moved_ends() {
    printf("test_fillet_releases_stale_pins_of_the_moved_ends\n");
    ShapeBox box;
    RailProfile p = buildRailProfile(box, /*anchorRail=*/true);
    check(box.hasGeometricConstraint(p.h, GC_FIXED_POINT), "Ray başta ÇİVİLİ");
    check(box.hasGeometricConstraint(p.l2, GC_POINT_ON_SHAPE), "Sol ayak başta RAYDA");

    // ALT-SOL köşe: sol bacak × ray. Rayın START'ı ve bacağın END'i taşınır.
    check(box.filletAt(p.l2, 80, 41, p.h, 150, 1.5f, 10.0f), "Alt köşe yuvarlatılmalı");
    box.consumeConstraintWarning();

    check(!box.hasGeometricConstraint(p.h, GC_FIXED_POINT),
          "Taşınan ray ucunun ÇİVİSİ bırakılmalı");
    check(!box.hasGeometricConstraint(p.l2, GC_POINT_ON_SHAPE),
          "Taşınan bacak ucunun NOKTA-ŞEKİL-ÜZERİNDE kısıtı bırakılmalı");
    check(box.hasGeometricConstraint(p.l3, GC_POINT_ON_SHAPE),
          "DOKUNULMAYAN sağ ayağın kısıtı ETKİLENMEMELİ");

    // Sahne artık çelişkisiz: çözücü true dönmeli (düzeltme öncesi hep false'tu).
    for (int i = 0; i < 5; i++) {
        check(box.enforceConstraintsStrict(p.h, NONE), "Sahne çözülebilir kalmalı");
        box.consumeConstraintWarning();
    }
    Arc* arc = nullptr;
    for (Shape* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) arc = a;
    check(arc != nullptr, "Yuvarlatma yayı oluşmalı");
    if (!arc) return;
    check(approx(arc->getRadius(), 10.0, 0.05), "Yay istenen yarıçapta doğmalı");

    DeviceDrag d = deviceDragBegin(box, p.t, BODY_LINE, p.t->x1, p.t->y1);
    for (int k = 1; k <= 20; k++) deviceDragFrame(d, p.t->x1 + 1.0f, p.t->y1 + 1.0f);
    check(arc->getRadius() > 5.0, "Yay ÇÖKMEMELİ (düzeltme öncesi r 0.001'e iniyordu)");
    check(tangencyError(arc, p.l2) < 0.3, "Yay bacağa teğet kalmalı");
}

// Aynı bırakma yolu Pah'ta da geçerli (`ChamferTool` aynı fonksiyonu çağırıyor).
static void test_chamfer_releases_stale_pins_of_the_moved_ends() {
    printf("test_chamfer_releases_stale_pins_of_the_moved_ends\n");
    ShapeBox box;
    RailProfile p = buildRailProfile(box, /*anchorRail=*/true);
    check(box.chamferAt(p.l2, 80, 41, p.h, 150, 1.5f, 10.0f), "Alt köşe pahlanmalı");
    box.consumeConstraintWarning();
    check(!box.hasGeometricConstraint(p.h, GC_FIXED_POINT), "Taşınan ray ucunun ÇİVİSİ bırakılmalı");
    check(!box.hasGeometricConstraint(p.l2, GC_POINT_ON_SHAPE), "Taşınan ayak kısıtı bırakılmalı");
    for (int i = 0; i < 3; i++) {
        check(box.enforceConstraintsStrict(p.h, NONE), "Sahne çözülebilir kalmalı");
        box.consumeConstraintWarning();
    }
}

// BİLİNÇLİ İSTİSNA: GC_SYMMETRIC bırakılmaz. Aynalanmış+simetrik sahnede özgün
// profilin bir köşesini yuvarlatmak simetriyi YOK ETMEZ — çözücü aynadaki eşi
// taşıyarak sağlar (ölçüldü: kopyanın köşesi 499.918 → 502.806, simetri hatası
// 0.1449 → 0.0000). Bırakılsaydı kullanıcının canlı simetrisi sessizce ölürdü.
static void test_fillet_keeps_the_symmetry_of_the_moved_grip() {
    printf("test_fillet_keeps_the_symmetry_of_the_moved_grip\n");
    ShapeBox box;
    MirroredProfile s = buildMirroredSymmetricProfile(box);
    if (!s.c2 || !s.c3 || !s.ct) return;
    float copyCornerX0 = s.c2->x1;

    // Özgün profilin SOL TEPE köşesi — l2.START'ta bir GC_SYMMETRIC duruyor.
    check(box.filletAt(s.l2, 80, 41, s.t, 150, 80, 15.0f), "Köşe yuvarlatılmalı");
    box.consumeConstraintWarning();
    int sym = 0;
    for (const auto& gc : box.geometricConstraints) if (gc.type == GC_SYMMETRIC) sym++;
    check(sym == 6, "ALTI simetri de AYAKTA kalmalı (bırakılmamalı)");

    // Sanal köşe (2026-11-04): simetri artık ÖZGÜN profilin SİVRİ köşesine (sanal köşe)
    // bağlı. Eskiden kopyanın köşesi yuvarlatmanın TEĞET noktasına aynalanıp 2.9 birim
    // kayıyor, yuvarlatılmamış kopyanın bacağı bozuluyordu; şimdi kopya olduğu gibi kalır.
    for (int i = 0; i < 8; i++) { box.enforceConstraintsStrict(s.ax, NONE); box.consumeConstraintWarning(); }
    Point* vc = virtualCornerOf(box);
    check(vc != nullptr, "Yuvarlatılan köşede sanal köşe olmalı");
    if (!vc) return;
    check(std::fabs(s.c2->x1 - copyCornerX0) < 1e-3, "AYNADAKİ kopyanın köşesi YERİNDE kalmalı (sivri köşenin aynası)");
    check(std::fabs(signedPerpDist(vc->x, vc->y, s.ax) + signedPerpDist(s.c2->x1, s.c2->y1, s.ax)) < 1e-3 &&
          std::fabs(vc->y - s.c2->y1) < 1e-3, "Simetri sivri köşe ile kopyanın köşesi arasında TAM sağlanmalı");
    checkMirroredCopyIntact(s, "yuvarlatma sonrası");
}

// ───────────────────────────────────────────────────────────────────────────
// PAHLI PROFİL
// ───────────────────────────────────────────────────────────────────────────

struct ChamferedRail { Line *h, *l2, *l3, *t, *cL, *cR; };

static ChamferedRail buildChamferedRailProfile(ShapeBox& box, float distance) {
    ChamferedRail c{};
    RailProfile p = buildRailProfile(box, /*anchorRail=*/true);
    c.h = p.h; c.l2 = p.l2; c.l3 = p.l3; c.t = p.t;
    box.chamferAt(p.l2,  80, 41, p.t, 150, 80, distance); box.consumeConstraintWarning();
    box.chamferAt(p.l3, 220, 41, p.t, 130, 80, distance); box.consumeConstraintWarning();
    // Pah çizgileri sıradan değil bayraktan bulunur: aralarına sanal köşe noktaları da
    // giriyor (bkz. CornerArtifacts::preserveVirtualCorner).
    for (Shape* sh : box.shapes)
        if (auto* l = dynamic_cast<Line*>(sh)) if (l->isChamferEdge) { if (!c.cL) c.cL = l; else c.cR = l; }
    return c;
}

static void test_chamfered_rail_profile_builds_and_closes() {
    printf("test_chamfered_rail_profile_builds_and_closes\n");
    ShapeBox box;
    ChamferedRail c = buildChamferedRailProfile(box, 15.0f);
    check(c.cL && c.cR, "İki pah çizgisi de oluşmalı");
    if (!c.cL || !c.cR) return;
    check((int)box.shapes.size() == 8, "8 şekil: ray + 2 bacak + üst + 2 pah çizgisi + 2 sanal köşe");
    check((int)box.coincidentGroups.size() == 4, "4 çakışıklık: her pah iki ucundan bağlı");
    int tan = 0;
    for (const auto& gc : box.geometricConstraints) if (gc.type == GC_TANGENT) tan++;
    check(tan == 0, "Pah YAY üretmez, teğetlik de eklemez");
    check(!box.hasGeometricConstraint(c.t, GC_LENGTH), "Kısalan üst çizginin ölçüsü bırakılmalı");
    check(box.hasGeometricConstraint(c.cL, GC_LENGTH) && box.hasGeometricConstraint(c.cR, GC_LENGTH),
          "Her pah KENDİ kenar boyunu ÖLÇÜ olarak bağlamış olmalı");
    int chamferAngles = 0;
    for (const auto& gc : box.geometricConstraints) {
        if (gc.type != GC_ANGLE) continue;
        auto* sb = dynamic_cast<Line*>(gc.shapeB);
        if (sb && sb->isChamferEdge) chamferAngles++;
    }
    check(chamferAngles == 4, "Her pah İKİ açı kısıtı da bağlamalı (θ kilitlensin diye)");
    // Köşeler kapalı: pah çizgisinin uçları bacağın ve üst çizginin uçlarına oturuyor.
    check(std::hypot(c.cL->x1 - c.l2->x1, c.cL->y1 - c.l2->y1) < 0.1 ||
          std::hypot(c.cL->x2 - c.l2->x1, c.cL->y2 - c.l2->y1) < 0.1,
          "Sol pah bacağa bağlı");
    check(std::hypot(c.cL->x1 - c.t->x1, c.cL->y1 - c.t->y1) < 0.1 ||
          std::hypot(c.cL->x2 - c.t->x1, c.cL->y2 - c.t->y1) < 0.1,
          "Sol pah üst çizgiye bağlı");
    check(approx(lineLen(c.cL), lineLen(c.cR), 0.05), "İki pah simetrik olmalı");
}

// PAH DA KENDİ ÖLÇÜSÜNÜ BAĞLAR (2026-09-01, kullanıcı isteği) — ama Fillet'ten İKİ
// FARKI var, ikisi de burada kayda geçiyor:
//
//   1) ETİKET, KULLANICININ GİRDİĞİ SAYI DEĞİLDİR. `distance` köşeden bacak boyunca
//      ölçülen KESME mesafesidir; bağlanabilen ölçü ise pah KENARININ boyudur:
//      kenar = 2 * distance * sin(theta/2). Bu profilin tepe köşesi 120° olduğu için
//      15 girilince kenar 25.98 çıkar. Kesme mesafesini DOĞRUDAN ifade eden bir
//      kısıtlama tipi yok (pah kurulunca köşe NOKTASI artık sahnede değil).
//   2) TEK denklem iki DOF'u (d1, d2) tam kapatmaz — aynı kenar boyunu veren
//      asimetrik pahlar da vardır. Fillet'te bu sorun yok (iki teğetlik + yarıçap
//      yayı TAM belirler). Pratikte artık uyarılmıyor: aşağıdaki B kolu 20 karelik
//      sürüklemede iki pahın da ~26'da ve profilin simetrik kaldığını ölçüyor.
static void test_chamfer_binds_its_edge_length_as_a_dimension() {
    printf("test_chamfer_binds_its_edge_length_as_a_dimension\n");
    ShapeBox box;
    ChamferedRail c = buildChamferedRailProfile(box, 15.0f);
    if (!c.cL || !c.cR) return;
    // 120°'lik köşe: kenar = 2*15*sin(60°) = 25.98 — GİRİLEN 15 DEĞİL.
    double expected = 2.0 * 15.0 * std::sin((120.0 * M_PI / 180.0) / 2.0);
    check(approx(lineLen(c.cL), expected, 0.05), "Pah kenarı 2*d*sin(theta/2) olmalı");
    int lens = 0;
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_LENGTH) { lens++; check(approx(gc.value, expected, 0.05),
              "Ölçünün DEĞERİ pah KENARININ boyu olmalı (girilen kesme mesafesi DEĞİL)"); }
    check(lens == 2, "İki pahın da uzunluk ölçüsü olmalı");
}

// PAHIN İKİNCİ DENKLEMİ (açı) OLMADAN kenarın EĞİMİ serbest — uzunluk tek başına onu belirlemez.
// Eski çözücüde ölçüldü: yalnız-uzunlukla 20 karelik sürükleme sonunda sol pah 15x30°'den
// 13.51x15.65°'ye, sağ pah 18.43x45.09°'ye gidiyor (kenar BOYU ~26'da kalsa bile).
// SÖZLEŞME (2026-11-16, kullanıcı kararı): kısıtsız pah EĞİLEBİLİR de YERİNDE DE KALABİLİR — iki
// katmanlı sürükleme en az değişikliği seçtiği için eğmiyor; şart olan, BOY ÖLÇÜSÜNÜN korunması.
static void test_chamfer_without_its_angle_tilts_when_dragged() {
    printf("test_chamfer_without_its_angle_tilts_when_dragged\n");
    ShapeBox box;
    ChamferedRail c = buildChamferedRailProfile(box, 15.0f);
    if (!c.cL || !c.cR) return;
    dropVirtualCorners(box);   // kontrol deneyi eski (sanal köşesiz) koşulda
    // Pahların KENDİ açı kısıtlarını kaldır (profilin bacak açıları KALSIN).
    for (int i = (int)box.geometricConstraints.size() - 1; i >= 0; --i) {
        const auto& gc = box.geometricConstraints[i];
        if (gc.type != GC_ANGLE) continue;
        auto* sb = dynamic_cast<Line*>(gc.shapeB);
        if (sb && sb->isChamferEdge) box.removeGeometricConstraintAt(i);
    }
    box.consumeConstraintWarning();
    DeviceDrag d = deviceDragBegin(box, c.t, BODY_LINE, c.t->x1, c.t->y1);
    for (int k = 1; k <= 20; k++) deviceDragFrame(d, c.t->x1 + 1.5f, c.t->y1 + 2.0f);
    double a = 0, phi = 0;
    check(CornerArtifacts::chamferDisplay(&box, c.cL, a, phi), "Gösterim yine çözülmeli");
    printf("  pah açısı 30° → %.2f° (serbest; sözleşme yalnız boyu bağlar)\n", phi);
    check(approx(lineLen(c.cL), 25.98, 0.3), "Kenarın BOYU yine de korunur (uzunluk ölçüsü ayakta)");
}

// A/B KONTROLÜ — rijitliği sağlayan şeyin bu ölçü olduğunun kanıtı.
static void test_chamfer_corner_is_free_without_its_dimension() {
    printf("test_chamfer_corner_is_free_without_its_dimension\n");
    {   // A: ölçüler KALDIRILDI
        ShapeBox box;
        ChamferedRail c = buildChamferedRailProfile(box, 15.0f);
        if (!c.cL || !c.cR) return;
        double len0 = lineLen(c.cL);
        dropVirtualCorners(box);   // kontrol deneyi eski (sanal köşesiz) koşulda
        for (int i = (int)box.geometricConstraints.size() - 1; i >= 0; --i)
            if (box.geometricConstraints[i].type == GC_LENGTH) box.removeGeometricConstraintAt(i);
        box.consumeConstraintWarning();
        DeviceDrag d = deviceDragBegin(box, c.t, BODY_LINE, c.t->x1, c.t->y1);
        for (int k = 1; k <= 20; k++) deviceDragFrame(d, c.t->x1 + 1.5f, c.t->y1 + 2.0f);
        check(lineLen(c.cL) > len0 + 10.0 || lineLen(c.cR) > len0 + 10.0,
              "Ölçü YOKKEN pah çizgisi sürüklemede UZAR");
        // Eskiden "iki pah birbirinden AYRIŞIR" da isteniyordu; ölçüsüz pahların ayrışıp ayrışmaması
        // serbest (2026-11-16 kullanıcı kararı — bkz. test_chamfer_without_its_angle_tilts_when_dragged).
    }
    {   // B: aracın KENDİ bağladığı ölçülerle (elle hiçbir şey verilmiyor)
        ShapeBox box;
        ChamferedRail c = buildChamferedRailProfile(box, 15.0f);
        if (!c.cL || !c.cR) return;
        double len0 = lineLen(c.cL);
        DeviceDrag d = deviceDragBegin(box, c.t, BODY_LINE, c.t->x1, c.t->y1);
        for (int k = 1; k <= 20; k++) deviceDragFrame(d, c.t->x1 + 1.5f, c.t->y1 + 2.0f);
        check(d.rejected == 0, "Hiçbir kare reddedilmemeli");
        check(approx(lineLen(c.cL), len0, 0.2) && approx(lineLen(c.cR), len0, 0.2),
              "Pahlar sürükleme boyunca boylarını korumalı");
        check(approx(lineLen(c.l2), lineLen(c.l3), 0.3), "Profil simetrik kalmalı");
        check(approx(c.h->y1, c.h->y2, 0.15), "Ray yatay kalmalı");
        check(approx(dirAngleDeg(c.h, c.l2), 120.0, 0.2), "Sol bacak açısı korunmalı");
        check(approx(dirAngleDeg(c.h, c.l3),  60.0, 0.2), "Sağ bacak açısı korunmalı");
    }
}

// Pah ölçüsü kaydet/yükle turundan sağ çıkmalı.
static void test_chamfered_rail_profile_survives_save_load() {
    printf("test_chamfered_rail_profile_survives_save_load\n");
    ShapeBox box;
    ChamferedRail c = buildChamferedRailProfile(box, 15.0f);
    if (!c.cL || !c.cR) return;
    int sh0 = (int)box.shapes.size(), gc0 = (int)box.geometricConstraints.size();
    double len0 = lineLen(c.cL);
    std::string json = box.save();
    box.clear();
    box.load(json);
    check((int)box.shapes.size() == sh0, "Şekil sayısı korunmalı");
    check((int)box.geometricConstraints.size() == gc0, "Kısıtlar korunmalı");
    int lens = 0;
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_LENGTH) { lens++; check(approx(gc.value, len0, 0.05), "Pah ölçüsü korunmalı"); }
    check(lens == 2, "İki pah ölçüsü de korunmalı");
}

// Aynı köşede Pah → Yuvarlat → Pah: eski ölçü YIĞILMAMALI, her seferinde
// GÜNCEL pahın TEK bir ölçüsü olmalı (eski pah çizgisi silinirken ölçüsü de gider).
static void test_chamfer_then_fillet_then_chamfer_leaves_one_dimension() {
    printf("test_chamfer_then_fillet_then_chamfer_leaves_one_dimension\n");
    ShapeBox box;
    RailProfile p = buildRailProfile(box, true);
    check(box.chamferAt(p.l2, 80, 41, p.t, 150, 80, 15.0f), "Pah uygulanmalı");
    box.consumeConstraintWarning();
    check(box.filletAt(p.l2, 80, 41, p.t, 150, 80, 15.0f), "Aynı köşe yuvarlatılmalı");
    box.consumeConstraintWarning();
    int lens = 0, rads = 0;
    for (const auto& gc : box.geometricConstraints) {
        if (gc.type == GC_LENGTH) lens++;
        if (gc.type == GC_RADIUS) rads++;
    }
    check(lens == 0, "Silinen pahın uzunluk ölçüsü de gitmeli (üst çizginin ölçüsü zaten bırakılmıştı)");
    check(rads == 1, "Yuvarlatma kendi yarıçap ölçüsünü bağlamalı");
    check(box.chamferAt(p.l2, 80, 41, p.t, 150, 80, 12.0f), "Köşe tekrar pahlanmalı");
    box.consumeConstraintWarning();
    lens = 0; rads = 0;
    for (const auto& gc : box.geometricConstraints) {
        if (gc.type == GC_LENGTH) lens++;
        if (gc.type == GC_RADIUS) rads++;
    }
    check(rads == 0, "Silinen yayın yarıçap ölçüsü de gitmeli");
    check(lens == 1, "Yalnızca GÜNCEL pahın ölçüsü kalmalı (yığılma YOK)");
}

// ═══════════════════════════════════════════════════════════════════════════
// PAH ÖLÇÜSÜNÜN GÖSTERİMİ: "a x φ°" (2026-09-01, kullanıcı isteği)
//
// Kullanıcı: *"kenar uzunlukları 'a' olan bir dik üçgende hipotenüs bizim pahımızdır.
// Bu pah için kullandığımız ifade 'a x 45°'. Ben 5'lik bir pah istediğimde 5x45°'yi
// kastediyorum."* Sahnede SAKLANAN kısıtlama pah KENARININ boyu (GC_LENGTH) olmaya
// devam ediyor — çünkü çözücüde ölçülebilen büyüklük odur; kullanıcıya GÖSTERİLEN ve
// kullanıcıdan İSTENEN sayı ise kesme mesafesi `a`. Dönüşüm:
//     kenar = 2 * a * cos(φ),   φ = 90° - θ/2   (θ = iki bacak arasındaki açı)
// 90°'lik köşede φ = 45° ve kenar = a*√2 — kullanıcının tarif ettiği dik üçgen.
//
// Bu, GC_ANGLE'daki "gösterilen değer ≠ saklanan değer" deseninin (bkz.
// angleDisplayValueDeg, 2026-08-24) ikinci kullanıcısıdır.

// Kullanıcının KENDİ örneği: 90°'lik köşe, 5'lik pah → "5 x 45°".
static void test_chamfer_display_on_right_angle_is_a_by_45() {
    printf("test_chamfer_display_on_right_angle_is_a_by_45\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    box.addHorizontal(h); box.consumeConstraintWarning();
    box.addVertical(v);   box.consumeConstraintWarning();
    box.linkCoincident(h, START_POINT, v, START_POINT); box.consumeConstraintWarning();
    check(box.chamferAt(h, 50, 0, v, 0, 50, 5.0f), "Dik köşe pahlanmalı");
    box.consumeConstraintWarning();

    Line* ch = nullptr;
    for (Shape* s : box.shapes) { auto* l = dynamic_cast<Line*>(s); if (l && l->isChamferEdge) ch = l; }
    check(ch != nullptr, "Pah kenarı bulunmalı");
    if (!ch) return;
    check(approx(lineLen(ch), 5.0 * std::sqrt(2.0), 0.01), "Kenar hipotenüs olmalı: a*√2");

    double a = 0, phi = 0;
    check(CornerArtifacts::chamferDisplay(&box, ch, a, phi), "Gösterim çözülebilmeli");
    check(approx(a, 5.0, 0.01), "GÖSTERİLEN mesafe kullanıcının girdiği 5 olmalı");
    check(approx(phi, 45.0, 0.05), "Dik köşede açı 45° olmalı");
    // Ölçünün KENDİSİ hâlâ kenar boyu — gösterimle karıştırılmamalı.
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_LENGTH)
            check(approx(gc.value, 5.0 * std::sqrt(2.0), 0.01), "SAKLANAN değer kenar boyu olmalı");
}

// Dik OLMAYAN köşe: ray profilinin 120°'lik tepesi → φ = 30°, a = girilen 15.
static void test_chamfer_display_on_obtuse_corner() {
    printf("test_chamfer_display_on_obtuse_corner\n");
    ShapeBox box;
    ChamferedRail c = buildChamferedRailProfile(box, 15.0f);
    if (!c.cL || !c.cR) return;
    double a = 0, phi = 0;
    check(CornerArtifacts::chamferDisplay(&box, c.cL, a, phi), "Sol pahın gösterimi çözülebilmeli");
    check(approx(a, 15.0, 0.02), "GÖSTERİLEN mesafe girilen 15 olmalı (kenar 25.98 DEĞİL)");
    check(approx(phi, 30.0, 0.05), "120°'lik köşede açı 90-θ/2 = 30° olmalı");
    double a2 = 0, phi2 = 0;
    check(CornerArtifacts::chamferDisplay(&box, c.cR, a2, phi2), "Sağ pahın gösterimi de çözülebilmeli");
    check(approx(a2, 15.0, 0.02) && approx(phi2, 30.0, 0.05), "İki pah simetrik olduğu için aynı okunmalı");
    // Bağıntının kendisi: kenar = 2*a*cos(φ)
    check(approx(lineLen(c.cL), 2.0 * a * std::cos(phi * M_PI / 180.0), 0.02),
          "kenar = 2*a*cos(φ) bağıntısı tutmalı");
}

// Gösterim yalnızca PAH kenarları için çözülür — sıradan bir çizgide çalışmamalı.
static void test_chamfer_display_rejects_ordinary_lines() {
    printf("test_chamfer_display_rejects_ordinary_lines\n");
    ShapeBox box;
    ChamferedRail c = buildChamferedRailProfile(box, 15.0f);
    if (!c.cL) return;
    double a = 0, phi = 0;
    check(!CornerArtifacts::chamferDisplay(&box, c.t, a, phi), "Üst çizgi pah kenarı DEĞİL");
    check(!CornerArtifacts::chamferDisplay(&box, c.h, a, phi), "Ray pah kenarı DEĞİL");
    auto* lone = box.create_line(500, 500, 560, 500, 2.0f, 1, 1, 1);
    check(!CornerArtifacts::chamferDisplay(&box, lone, a, phi), "Bağımsız çizgi pah kenarı DEĞİL");
}

// Sürükledikten SONRA da gösterim tutarlı kalmalı (a ve φ canlı geometriden okunur).
static void test_chamfer_display_survives_drag() {
    printf("test_chamfer_display_survives_drag\n");
    ShapeBox box;
    ChamferedRail c = buildChamferedRailProfile(box, 15.0f);
    if (!c.cL || !c.cR) return;
    DeviceDrag d = deviceDragBegin(box, c.t, BODY_LINE, c.t->x1, c.t->y1);
    for (int k = 1; k <= 20; k++) deviceDragFrame(d, c.t->x1 + 1.5f, c.t->y1 + 2.0f);
    double a = 0, phi = 0;
    check(CornerArtifacts::chamferDisplay(&box, c.cL, a, phi), "Sürükleme sonrası da çözülmeli");
    check(approx(a, 15.0, 0.05), "Kesme mesafesi 15'te kalmalı");
    check(approx(phi, 30.0, 0.1), "Açı 30°'de kalmalı");
    double a2 = 0, phi2 = 0;
    check(CornerArtifacts::chamferDisplay(&box, c.cR, a2, phi2), "Sağ pah da çözülmeli");
    check(approx(a2, 15.0, 0.05) && approx(phi2, 30.0, 0.1), "Sağ pah da 15x30° kalmalı");
}

// ═══════════════════════════════════════════════════════════════════════════
// PAH KÖŞENİN AÇISINI KİLİTLER (2026-09-01, kullanıcı cihazda bildirdi)
//
// Kullanıcı: *"Kısıtlanmamış eğik çizgiler arasına pah yaptığımda ... pahı ya da
// çizgileri taşıdığımda pah bozuluyor. Ben çizgilerin sadece boyunun değişmesini,
// aralarındaki açının pahtan sonra kısıtlı olmasını beklerdim."*
//
// ÖLÇÜLDÜ (iki serbest eğik çizgi, uçları çakışık, 10'luk pah, 20+20 kare sürükleme):
// TEK açı kısıtıyla bacaklar arası açı 52.94° → 24.44° → 23.60°. Pahın kendi a/φ
// değerleri sabit kalıyor ama artık O KÖŞENİN pahı değil. Sebep DOF sayımı:
// köşede θ, d1, d2 = 3 serbestlik var; uzunluk + TEK açı yalnızca 2'sini kapatıyor.
// Bu üç kısıtlama tipiyle "simetrik pah + SERBEST θ" İFADE EDİLEMEZ — üçüncü
// denklem kaçınılmaz olarak θ'yı da kilitler. Kullanıcının beklentisi de bu.
//
// Çözüm: pah HER İKİ bacağa da açı bağlar (ikisi de 180° - φ; kısıtlama açıyı
// "köşeden DIŞA" bakan vektörler arasında ölçer, pah simetrik olduğu için iki
// bacak aynı değeri verir).

struct FreeCorner { Line *a, *b, *ch; };

// İki SERBEST eğik çizgi, uçları çakışık, aralarında pah. Hiçbir H/V/açı kısıtı YOK —
// kullanıcının bildirdiği durumun birebir aynısı.
static FreeCorner buildFreeChamferedCorner(ShapeBox& box, float distance) {
    FreeCorner c{};
    c.a = box.create_line(0, 0, 100, 40, 2.0f, 1, 1, 1);
    c.b = box.create_line(0, 0, 30, 110, 2.0f, 1, 1, 1);
    box.linkCoincident(c.a, START_POINT, c.b, START_POINT); box.consumeConstraintWarning();
    box.chamferAt(c.a, 80, 32, c.b, 24, 88, distance);    box.consumeConstraintWarning();
    for (Shape* s : box.shapes) { auto* l = dynamic_cast<Line*>(s); if (l && l->isChamferEdge) c.ch = l; }
    return c;
}

// Pahın kendi açı kısıtlarını kaldırır (bacakların BAŞKA açı kısıtları varsa onlara
// dokunmaz) — A/B kontrolü için.
static void stripChamferOwnAngles(ShapeBox& box) {
    for (int i = (int)box.geometricConstraints.size() - 1; i >= 0; --i) {
        const auto& gc = box.geometricConstraints[i];
        if (gc.type != GC_ANGLE) continue;
        auto* sa = dynamic_cast<Line*>(gc.shape);
        auto* sb = dynamic_cast<Line*>(gc.shapeB);
        if ((sa && sa->isChamferEdge) || (sb && sb->isChamferEdge)) box.removeGeometricConstraintAt(i);
    }
    box.consumeConstraintWarning();
}

static void test_chamfer_locks_the_corner_angle_of_free_lines() {
    printf("test_chamfer_locks_the_corner_angle_of_free_lines\n");
    ShapeBox box;
    FreeCorner c = buildFreeChamferedCorner(box, 10.0f);
    check(c.ch != nullptr, "Pah kenarı oluşmalı");
    if (!c.ch) return;
    double theta0 = dirAngleDeg(c.a, c.b);
    double aLen0 = lineLen(c.a), bLen0 = lineLen(c.b);
    double a0 = 0, phi0 = 0;
    check(CornerArtifacts::chamferDisplay(&box, c.ch, a0, phi0), "Gösterim çözülmeli");
    check(approx(a0, 10.0, 0.02), "Kurulumda kesme mesafesi 10 olmalı");
    check(approx(phi0, 90.0 - theta0 * 0.5, 0.05), "φ = 90 - θ/2 olmalı");

    // Kullanıcının yaptığı: bacağın UZAK ucunu sürükle, sonra pahın gövdesini sürükle.
    for (int k = 1; k <= 20; k++) {
        c.b->updateFromGrip(END_POINT, c.b->x2 + 2.0f, c.b->y2 - 1.5f, 0, 0);
        box.enforceConstraintsStrict(c.b, END_POINT); box.consumeConstraintWarning();
    }
    for (int k = 1; k <= 20; k++) {
        c.ch->updateFromGrip(BODY_LINE, c.ch->x1 + 1.0f, c.ch->y1 + 1.0f, 0, 0);
        box.enforceConstraintsStrict(c.ch, BODY_LINE); box.consumeConstraintWarning();
    }
    check(approx(dirAngleDeg(c.a, c.b), theta0, 0.1), "KÖŞE AÇISI korunmalı (kullanıcının beklentisi)");
    double a1 = 0, phi1 = 0;
    check(CornerArtifacts::chamferDisplay(&box, c.ch, a1, phi1), "Gösterim yine çözülmeli");
    check(approx(a1, 10.0, 0.05), "Kesme mesafesi 10'da kalmalı");
    check(approx(phi1, phi0, 0.1), "Pah açısı korunmalı");
    // Beklenen DEĞİŞİM: yalnızca bacak BOYLARI ("çizgilerin sadece boyunun değişmesi").
    check(std::fabs(lineLen(c.a) - aLen0) > 1.0 || std::fabs(lineLen(c.b) - bLen0) > 1.0,
          "Bacak BOYLARI serbest kalmalı — sürükleme bir işe yaramalı");
}

// A/B: pahın açı kısıtları kaldırılınca kullanıcının bildirdiği bozulma GERİ GELİR.
static void test_without_chamfer_angles_the_free_corner_collapses() {
    printf("test_without_chamfer_angles_the_free_corner_collapses\n");
    ShapeBox box;
    FreeCorner c = buildFreeChamferedCorner(box, 10.0f);
    if (!c.ch) return;
    double theta0 = dirAngleDeg(c.a, c.b);
    stripChamferOwnAngles(box);
    for (int k = 1; k <= 20; k++) {
        c.b->updateFromGrip(END_POINT, c.b->x2 + 2.0f, c.b->y2 - 1.5f, 0, 0);
        box.enforceConstraintsStrict(c.b, END_POINT); box.consumeConstraintWarning();
    }
    check(std::fabs(dirAngleDeg(c.a, c.b) - theta0) > 10.0,
          "Açı kısıtları YOKKEN köşe açısı KAYAR (kullanıcının bildirdiği bozulma)");
}

// Pah köşenin açısını kilitler AMA kullanıcı yine de o köşeye kendi açısını
// verebilmelidir (uygulamanın eski, kullanıcı bildirimiyle gelen akışı).
// AngleConstraint pahın kendi açılarını bırakıp yeni θ'ya göre yeniden kuruyor.
static void test_user_angle_on_chamfered_free_corner_still_works() {
    printf("test_user_angle_on_chamfered_free_corner_still_works\n");
    ShapeBox box;
    FreeCorner c = buildFreeChamferedCorner(box, 10.0f);
    if (!c.ch) return;
    check(box.addAngle(c.a, c.b, CMC_GRIP, 75.0f), "Pahlı köşeye açı verilebilmeli");
    box.consumeConstraintWarning();
    check(approx(dirAngleDeg(c.a, c.b), 75.0, 0.2), "Köşe yeni açıya gitmeli");
    double a1 = 0, phi1 = 0;
    check(CornerArtifacts::chamferDisplay(&box, c.ch, a1, phi1), "Pah gösterimi çözülmeli");
    // Pah SİMETRİK kalmalı: φ = 90 - θ/2. (Kesme mesafesi `a` DEĞİŞİR — kenarın boyu
    // korunuyor; bkz. AngleConstraint'teki gerekçe.)
    check(approx(phi1, 90.0 - 75.0 * 0.5, 0.3), "Pah yeni köşe açısına göre SİMETRİK kalmalı");
    check(lineLen(c.ch) > 1.0, "Pah kenarı çökmemeli");

    // Yeni açı da sürükleme boyunca korunmalı.
    for (int k = 1; k <= 20; k++) {
        c.b->updateFromGrip(END_POINT, c.b->x2 + 2.0f, c.b->y2 - 1.0f, 0, 0);
        box.enforceConstraintsStrict(c.b, END_POINT); box.consumeConstraintWarning();
    }
    check(approx(dirAngleDeg(c.a, c.b), 75.0, 0.3), "Kullanıcının açısı sürüklemede de korunmalı");
}

// Kullanıcının CİHAZDA ÇALIŞAN durumu bozulmamalı: yatay + dikey, 10'luk pah → 10x45°.
static void test_chamfer_on_hv_corner_still_reads_10_by_45() {
    printf("test_chamfer_on_hv_corner_still_reads_10_by_45\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    box.addHorizontal(h); box.consumeConstraintWarning();
    box.addVertical(v);   box.consumeConstraintWarning();
    box.linkCoincident(h, START_POINT, v, START_POINT); box.consumeConstraintWarning();
    check(box.chamferAt(h, 50, 0, v, 0, 50, 10.0f), "Dik köşe pahlanmalı");
    box.consumeConstraintWarning();
    Line* ch = nullptr;
    for (Shape* s : box.shapes) { auto* l = dynamic_cast<Line*>(s); if (l && l->isChamferEdge) ch = l; }
    check(ch != nullptr, "Pah kenarı bulunmalı");
    if (!ch) return;
    double a = 0, phi = 0;
    check(CornerArtifacts::chamferDisplay(&box, ch, a, phi), "Gösterim çözülmeli");
    check(approx(a, 10.0, 0.02) && approx(phi, 45.0, 0.05), "Kullanıcının gördüğü 10x45° olmalı");
    for (int k = 1; k <= 20; k++) {
        h->updateFromGrip(END_POINT, h->x2 + 2.0f, h->y2 + 1.0f, 0, 0);
        box.enforceConstraintsStrict(h, END_POINT); box.consumeConstraintWarning();
    }
    check(CornerArtifacts::chamferDisplay(&box, ch, a, phi), "Sürükleme sonrası da çözülmeli");
    check(approx(a, 10.0, 0.05) && approx(phi, 45.0, 0.1), "Sürüklemede de 10x45° kalmalı");
    check(approx(h->y1, h->y2, 0.05), "Yatay çizgi yatay kalmalı");
    check(lineLen(h) > 110.0, "Yatay çizginin BOYU değişmiş olmalı");
}

// Pah kenarının KOPYASI `isChamferEdge` bayrağını TAŞIMAMALI — taşısaydı
// CornerArtifacts::findChamferLine sahte bir "eski pah" bulup silmeye kalkardı.
static void test_copy_of_chamfer_edge_does_not_carry_the_flag() {
    printf("test_copy_of_chamfer_edge_does_not_carry_the_flag\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    box.addHorizontal(h);                               box.consumeConstraintWarning();
    box.addVertical(v);                                 box.consumeConstraintWarning();
    box.linkCoincident(h, START_POINT, v, START_POINT); box.consumeConstraintWarning();
    check(box.chamferAt(h, 50, 0, v, 0, 50, 10.0f), "Köşe pahlanmalı");
    box.consumeConstraintWarning();
    Line* ch = nullptr;
    for (Shape* s : box.shapes) { auto* l = dynamic_cast<Line*>(s); if (l && l->isChamferEdge) ch = l; }
    check(ch != nullptr, "Pah kenarı bulunmalı");
    if (!ch) return;
    int gc0 = (int)box.geometricConstraints.size();

    check(box.arrayAt(ch, 200, 0, 2), "Pah kenarı dizilenebilmeli");
    box.consumeConstraintWarning();
    (void)gc0;
    auto* cp = dynamic_cast<Line*>(lastRealShape(box));
    check(cp && !cp->isChamferEdge, "KOPYA isChamferEdge bayrağını TAŞIMAMALI");
}


// ═══════════════════════════════════════════════════════════════════════════
// DAİRE/YAY İÇEREN YUVARLATMA (2026-09-02, kullanıcı isteği)
//
// *"eğik bir yüzey ile başka bir eğik yüzey arasına ya da eğik bir yüzey ile bir çizgi
// arasına fillet ... iki daire arasında ve daire çizgi arasında fillet yapmamız mümkün
// müdür?"*  Çizgi-çizgi yolu DEĞİŞMEDİ; aşağısı yeni genel yolu ölçüyor.
// ═══════════════════════════════════════════════════════════════════════════
static Arc* newestArcOtherThan(ShapeBox& box, const std::vector<Shape*>& except) {
    Arc* found = nullptr;
    for (Shape* s : box.shapes) {
        auto* a = dynamic_cast<Arc*>(s);
        if (!a) continue;
        if (std::find(except.begin(), except.end(), s) != except.end()) continue;
        found = a;
    }
    return found;
}

static void test_fillet_between_line_and_arc() {
    printf("test_fillet_between_line_and_arc\n");
    ShapeBox box;
    // Yatay çizgi y=0 ve merkezi (0,60) olan, aşağı bakan yarım yay (r=40):
    // yayın en alt noktası (0,20), çizgiye 20 birim uzakta.
    auto* h = box.create_line(-100, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* a = box.create_arc(0, 60, -40, 60, 40, 60, 2.0f, 1, 1, 1);   // ALT yarım (180°..360°)
    check(a != nullptr, "Yay kurulmalı");
    // Boşluk 20 birim (yayın en altı y=20, çizgi y=0). Dış teğetlik koşulu
    // x² = 200r − 2000 olduğundan r ≥ 10 GEREKİR; 15 ile teğet nokta ≈ (23.0, 27.3).
    const double r = 15.0;
    check(box.filletAt(h, 40, 0, a, 25, 28, (float)r), "Çizgi-yay yuvarlatması kabul edilmeli");
    box.consumeConstraintWarning();

    Arc* f = newestArcOtherThan(box, { (Shape*)a });
    check(f != nullptr && f != a, "Yuvarlatma yayı oluşmalı");
    if (!f) return;
    check(approx(f->getRadius(), r, 0.05), "Yuvarlatma yarıçapı istenen değer olmalı");
    // Çizgiye teğet: merkez-doğru mesafesi = r
    check(approx(perpDist(f->getCenterX(), f->getCenterY(), h), r, 0.05),
          "Yuvarlatma yayı ÇİZGİYE teğet olmalı");
    // Yaya teğet: merkezler arası = R ± r
    const double dc = std::hypot(f->getCenterX() - a->getCenterX(),
                                 f->getCenterY() - a->getCenterY());
    check(approx(dc, a->getRadius() + r, 0.05) || approx(dc, std::fabs(a->getRadius() - r), 0.05),
          "Yuvarlatma yayı YAYA teğet olmalı");
    check(box.hasGeometricConstraintPair(f, h, GC_TANGENT), "Çizgiyle teğetlik kısıtı kurulmalı");
    check(box.hasGeometricConstraintPair(f, a, GC_TANGENT), "Yayla teğetlik kısıtı kurulmalı");
    check(box.hasGeometricConstraint(f, GC_RADIUS), "Yarıçap ÖLÇÜSÜ bağlanmalı");
}

static void test_fillet_between_two_arcs() {
    printf("test_fillet_between_two_arcs\n");
    ShapeBox box;
    // İki çeyrek yay (r=30), merkezleri (-50,0) ve (50,0); birbirlerine değmiyorlar.
    // Dış teğet köprü: merkez y ekseninde, √(2500+y²) = 30+r → r=40 için y=49.
    auto* a1 = box.create_arc(-50, 0, -20, 0, -50, 30, 2.0f, 1, 1, 1);   //   0°..90°
    auto* a2 = box.create_arc( 50, 0,  50, 30, 20,  0, 2.0f, 1, 1, 1);   //  90°..180°
    check(a1 && a2, "İki yay kurulmalı");
    const double r = 40.0;
    const bool ok = box.filletAt(a1, -21.8f, 10.3f, a2, 39.7f, 28.2f, (float)r);
    check(ok, "Yay-yay yuvarlatması kabul edilmeli");
    box.consumeConstraintWarning();
    if (!ok) return;
    Arc* f = newestArcOtherThan(box, { (Shape*)a1, (Shape*)a2 });
    check(f != nullptr, "Yuvarlatma yayı oluşmalı");
    if (!f) return;
    check(approx(f->getRadius(), r, 0.05), "Yarıçap istenen değer olmalı");
    for (Arc* other : { a1, a2 }) {
        const double dc = std::hypot(f->getCenterX() - other->getCenterX(),
                                     f->getCenterY() - other->getCenterY());
        check(approx(dc, other->getRadius() + r, 0.05) ||
              approx(dc, std::fabs(other->getRadius() - r), 0.05),
              "Yuvarlatma yayı her iki YAYA da teğet olmalı");
    }
    check(box.hasGeometricConstraintPair(f, a1, GC_TANGENT) &&
          box.hasGeometricConstraintPair(f, a2, GC_TANGENT), "İki teğetlik de kurulmalı");
}

// Tam daire, kullanıcının seçtiği davranışa göre YAYA dönüşür (FreeCAD gibi) —
// ama yalnızca ortada gerçekten bir KÖŞE varsa, yani daire diğer şekli KESİYORSA.
static void test_fillet_turns_a_crossed_circle_into_an_arc() {
    printf("test_fillet_turns_a_crossed_circle_into_an_arc\n");
    ShapeBox box;
    auto* h    = box.create_line(-100, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* ring = box.create_ring(0, 0, 40, 2.0f, 64, 1, 1, 1);   // çizgi daireyi KESİYOR
    box.addRadius(ring, 40.0f); box.consumeConstraintWarning();
    const size_t ringsBefore = box.shapes.size();

    const bool ok = box.filletAt(h, 80, 0, ring, 0, 40, 10.0f);
    check(ok, "Çizgi-daire yuvarlatması kabul edilmeli");
    box.consumeConstraintWarning();
    if (!ok) return;
    bool ringGone = true;
    for (Shape* s : box.shapes) if (s == (Shape*)ring) ringGone = false;
    check(ringGone, "Tam daire artık sahnede OLMAMALI (yaya dönüştü)");
    check(box.shapes.size() == ringsBefore + 1, "Daire yaya dönüştü + bir yuvarlatma yayı eklendi");
    int arcs = 0;
    Arc* converted = nullptr;
    for (Shape* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) { arcs++; if (approx(a->getRadius(), 40.0, 0.05)) converted = a; }
    check(arcs == 2, "Sahnede iki yay olmalı: dönüşen daire + yuvarlatma yayı");
    check(converted != nullptr, "Dönüşen yay 40 yarıçapını KORUMALI");
    check(converted && box.hasGeometricConstraint(converted, GC_RADIUS),
          "Dairenin YARIÇAP ölçüsü dönüşümde TAŞINMALI");
}

// Kesişmeyen iki daire (slot uçları gibi): ortada köşe YOK, bu yüzden daireler
// BÜTÜN kalır ve yuvarlatma yayı onları teğet olarak KÖPRÜLER.
static void test_fillet_bridges_two_separate_circles_without_cutting_them() {
    printf("test_fillet_bridges_two_separate_circles_without_cutting_them\n");
    ShapeBox box;
    auto* c1 = box.create_ring(-60, 0, 20, 2.0f, 64, 1, 1, 1);
    auto* c2 = box.create_ring( 60, 0, 20, 2.0f, 64, 1, 1, 1);
    const bool ok = box.filletAt(c1, -60, 20, c2, 60, 20, 60.0f);
    check(ok, "İki ayrık daire arasında köprü yuvarlatması kabul edilmeli");
    box.consumeConstraintWarning();
    if (!ok) return;
    bool bothAlive = false;
    int rings = 0;
    for (Shape* s : box.shapes) if (dynamic_cast<Ring*>(s)) rings++;
    bothAlive = (rings == 2);
    check(bothAlive, "Kesişmeyen daireler KIRPILMAMALI (yuvarlatılacak köşe yok)");
    Arc* f = newestArcOtherThan(box, {});
    check(f != nullptr, "Köprü yayı oluşmalı");
    if (!f) return;
    check(approx(f->getRadius(), 60.0, 0.1), "Köprü yayının yarıçapı istenen değer olmalı");
    for (Ring* c : { c1, c2 }) {
        const double dc = std::hypot(f->getCenterX() - c->getCenterX(),
                                     f->getCenterY() - c->getCenterY());
        check(approx(dc, c->radius + 60.0, 0.1) || approx(dc, std::fabs(c->radius - 60.0), 0.1),
              "Köprü yayı her iki daireye de teğet olmalı");
    }
    check(box.hasGeometricConstraintPair(f, c1, GC_TANGENT) &&
          box.hasGeometricConstraintPair(f, c2, GC_TANGENT), "İki teğetlik de kurulmalı");
}

// Dokunulan taraf kuralı daire/yay için de geçerli: aynı sahnede farklı taraflara
// dokunmak FARKLI köşeyi yuvarlatmalı.
static void test_fillet_with_arc_honours_the_touched_side() {
    printf("test_fillet_with_arc_honours_the_touched_side\n");
    auto run = [](float touchLineX, float touchArcX, float& outCx) {
        ShapeBox box;
        auto* h = box.create_line(-100, 0, 100, 0, 2.0f, 1, 1, 1);
        box.create_arc(0, 60, -40, 60, 40, 60, 2.0f, 1, 1, 1);
        Shape* a = box.shapes[1];
        const float ay = 60.0f - std::sqrt(40.0f * 40.0f - touchArcX * touchArcX);
        const bool ok = box.filletAt(h, touchLineX, 0, a, touchArcX, ay, 15.0f);
        if (!ok) { outCx = 1e9f; return; }
        Arc* f = nullptr;
        for (Shape* s : box.shapes) if (auto* q = dynamic_cast<Arc*>(s)) if (q != a) f = q;
        outCx = f ? f->getCenterX() : 1e9f;
    };
    float rightCx = 0, leftCx = 0;
    run(+40, +25, rightCx);
    run(-40, -25, leftCx);
    check(rightCx < 1e8f && leftCx < 1e8f, "İki taraf da yuvarlatılabilmeli");
    check(rightCx > 0 && leftCx < 0, "Yuvarlatma DOKUNULAN tarafta oluşmalı");
    check(approx(rightCx, -leftCx, 0.1), "İki taraf simetrik olmalı");
}


// İKİ KESİŞİM NOKTASINA DA YUVARLATMA (2026-09-02, kullanıcı bildirimi)
//
// *"birbiri ile kesişen iki dairenin kesiştiği iki noktaya da fillet yaptığımda sadece
// birisini görebiliyorum"* + *"ikinci oluştuğunda birinci koptu"*.
//
// Kök neden: `CornerArtifacts::findFilletArc` yalnızca "her ikisine de teğet bir yay"
// arar. İki ÇİZGİ bir kez kesiştiği için bu, çizgi-çizgi yolunda köşeyi TEK BAŞINA
// belirler — ama iki daire İKİ noktada kesişir, dolayısıyla ikinci yuvarlatma
// birincisini "eski artifact" sanıp SİLİYORDU (host'ta birebir üretildi: ilk yay
// (30, 49.64), ikinciden sonra sahnede yalnızca (30, −49.64) kalıyordu).
static void test_two_circles_can_be_filleted_at_both_intersections() {
    printf("test_two_circles_can_be_filleted_at_both_intersections\n");
    ShapeBox box;
    // r=50 iki daire, merkezleri 60 birim arayla → (30, ±40)'ta kesişiyorlar.
    Shape* A = box.create_ring(0,  0, 50, 2.0f, 1, 1, 1, 1);
    Shape* B = box.create_ring(60, 0, 50, 2.0f, 1, 1, 1, 1);
    check(box.filletAt(A, 8.7f, 49.2f, B, 51.3f, 49.2f, 8.0f), "ÜST köşe yuvarlatılmalı");
    box.consumeConstraintWarning();

    // Daireler yaya dönüştü; yeni işaretçileri bul (yarıçapı 50 olanlar).
    Shape *A2 = nullptr, *B2 = nullptr;
    for (Shape* s : box.shapes)
        if (auto* a = dynamic_cast<Arc*>(s))
            if (approx(a->getRadius(), 50.0, 0.1)) { (a->getCenterX() < 30 ? A2 : B2) = s; }
    check(A2 && B2, "İki daire de yaya dönüşmüş olmalı");
    if (!A2 || !B2) return;

    check(box.filletAt(A2, 8.7f, -49.2f, B2, 51.3f, -49.2f, 8.0f), "ALT köşe de yuvarlatılmalı");
    box.consumeConstraintWarning();

    int fillets = 0;
    bool upper = false, lower = false;
    for (Shape* s : box.shapes)
        if (auto* a = dynamic_cast<Arc*>(s))
            if (approx(a->getRadius(), 8.0, 0.1)) {
                fillets++;
                if (a->getCenterY() > 0) upper = true; else lower = true;
            }
    if (fillets != 2) printf("  [ÖLÇÜM] sahnedeki yuvarlatma yayı sayısı: %d\n", fillets);
    check(fillets == 2, "İKİ yuvarlatma yayı da sahnede kalmalı (hata: ikincisi birinciyi siliyordu)");
    check(upper && lower, "Biri üst biri alt köşede olmalı");
    // İkisi de gerçekten teğet olmalı — silinmemek yetmez.
    for (Shape* s : box.shapes) {
        auto* f = dynamic_cast<Arc*>(s);
        if (!f || !approx(f->getRadius(), 8.0, 0.1)) continue;
        for (Shape* host : { A2, B2 }) {
            double hx, hy, hr;
            GeometricConstraints::getCircleData(host, hx, hy, hr);
            const double dc = std::hypot(f->getCenterX() - hx, f->getCenterY() - hy);
            check(approx(dc, hr + 8.0, 0.1) || approx(dc, std::fabs(hr - 8.0), 0.1),
                  "Her yuvarlatma yayı iki yaya da teğet kalmalı");
        }
    }
}

// AYNI köşeyi yeniden yuvarlatmak eskisini DEĞİŞTİRMELİ (yenisini eklememeli) —
// yukarıdaki düzeltme bu davranışı bozmamalı.
static void test_refilleting_the_same_circle_corner_replaces_it() {
    printf("test_refilleting_the_same_circle_corner_replaces_it\n");
    ShapeBox box;
    Shape* A = box.create_ring(0,  0, 50, 2.0f, 1, 1, 1, 1);
    Shape* B = box.create_ring(60, 0, 50, 2.0f, 1, 1, 1, 1);
    check(box.filletAt(A, 8.7f, 49.2f, B, 51.3f, 49.2f, 8.0f), "İlk yuvarlatma");
    box.consumeConstraintWarning();
    Shape *A2 = nullptr, *B2 = nullptr;
    for (Shape* s : box.shapes)
        if (auto* a = dynamic_cast<Arc*>(s))
            if (approx(a->getRadius(), 50.0, 0.1)) { (a->getCenterX() < 30 ? A2 : B2) = s; }
    if (!A2 || !B2) { check(false, "Yaylar bulunmalı"); return; }
    check(box.filletAt(A2, 8.7f, 49.2f, B2, 51.3f, 49.2f, 14.0f), "AYNI köşe yeni yarıçapla");
    box.consumeConstraintWarning();
    int fillets = 0;
    for (Shape* s : box.shapes)
        if (auto* a = dynamic_cast<Arc*>(s))
            if (!approx(a->getRadius(), 50.0, 0.1)) fillets++;
    check(fillets == 1, "Aynı köşede TEK yuvarlatma yayı kalmalı (eskisi değişmeli)");
    for (Shape* s : box.shapes)
        if (auto* a = dynamic_cast<Arc*>(s))
            if (!approx(a->getRadius(), 50.0, 0.1))
                check(approx(a->getRadius(), 14.0, 0.1), "Kalan yay YENİ yarıçapı taşımalı");
}

// 10. teknik resim (2026-11-07, L braket): pah etiketi "%.1f" ile yazılıyordu — 1.25'lik pah
// "1.3x45*", 2'lik pah "2.0x45*" görünüyordu. Öteki etiketlerle aynı biçim olmalı.
static void test_chamfer_label_uses_display_decimals() {
    printf("test_chamfer_label_uses_display_decimals\n");
    for (float dist : {1.25f, 2.0f}) {
        ShapeBox box;
        auto* h = box.create_line(0, 0, 60, 0, 2.0f, 1, 1, 1);
        auto* v = box.create_line(0, 0, 0, 8, 2.0f, 1, 1, 1);
        box.addHorizontal(h); box.addVertical(v);
        box.linkCoincident(h, START_POINT, v, START_POINT);
        box.consumeConstraintWarning();
        check(box.chamferAt(h, 30, 0, v, 0, 4, dist), "Köşe pahlanmalı");
        box.consumeConstraintWarning();
        char buf[64] = {0};
        bool found = false;
        for (const auto& gc : box.geometricConstraints) {
            auto* l = dynamic_cast<Line*>(gc.shape);
            if (gc.type == GC_LENGTH && l && l->isChamferEdge)
                found = ConstraintHitTester::dimensionLabelText(&box, gc, buf, sizeof buf);
        }
        check(found, "Pah etiketi üretilmeli");
        const std::string want = dist == 2.0f ? "2x45*" : "1.25x45*";
        check(want == buf, "Pah etiketi tam değeri göstermeli");
    }
}

// ── Yuvarlat/Pah KAPISI (ShapeBox::runCornerToolGuarded) — DOĞRUDAN test (2026-11-27, docs/history/h6 açık 3a) ──
// Kapı F hatasıyla geldi (Yuvarlat tutarsız sonucu uyarısız bırakıyordu); kökü (Eşit Uzunluk bırakılmıyordu) düzeltilince
// gerçek araçlar kapıyı artık tetiklemiyor. Güvenlik ağı sessizce bozulmasın diye kapı YAPAY bir işlemle sınanır:
// işlem yeni bir çizgi yaratıp ona sağlanmayan bir Yatay kısıtı ekler (çözmeden) — Yuvarlat'ın tutarsız yay üretmesinin eşi.
struct ShapeBoxTestHook {
    static bool run(ShapeBox& b, Shape* a, const std::function<bool()>& op) {
        return b.runCornerToolGuardedFn(a, nullptr, "KAPI: tutarsız sonuç reddedildi.", op);
    }
};
static void test_corner_tool_gate_rejects_inconsistent_result() {
    printf("test_corner_tool_gate_rejects_inconsistent_result\n");
    // 1) Tutarlı sahne + tutarsız sonuç → REDDET + GERİ AL (kayıt, geçmiş, uyarı, sahne-değişti bayrağı)
    {
        ShapeBox box;
        box.create_rect(0, 0, 60, 40, 2.0f, 1, 1, 1);
        box.pushState();
        Line* edge = dynamic_cast<Line*>(box.shapes[0]);
        const std::string before = box.save();
        const size_t n0 = box.shapes.size(), gc0 = box.geometricConstraints.size(), undo0 = box.history.undoStack.size();
        box.pendingConstraintWarning.clear();
        const bool ok = ShapeBoxTestHook::run(box, edge, [&] {
            Line* bad = box.create_line(70, 0, 100, 25, 2.0f, 1, 1, 1);   // eğik çizgi …
            box.geometricConstraints.push_back({GC_HORIZONTAL, bad});     // … çözülmemiş Yatay: artık 25
            box.pushState();
            return true;
        });
        check(!ok, "Kapı: tutarsız sonuç reddedildi (false döndü)");
        check(box.shapes.size() == n0 && box.geometricConstraints.size() == gc0, "Kapı: yeni şekil ve kısıt geri alındı");
        check(box.save() == before, "Kapı: sahne işlem öncesi kayıtla bire bir aynı");
        check(box.history.undoStack.size() == undo0, "Kapı: geri al geçmişi işlem öncesine döndü");
        check(!box.pendingConstraintWarning.empty(), "Kapı: kullanıcıya uyarı bırakıldı");
        check(box.consumeSceneRestored(), "Kapı: renderer'a sahnenin değiştiği bildirildi (onSceneReplaced)");
    }
    // 2) Tutarlı sahne + tutarlı sonuç → kabul, dokunulmaz
    {
        ShapeBox box;
        box.create_rect(0, 0, 60, 40, 2.0f, 1, 1, 1);
        box.pushState();
        Line* edge = dynamic_cast<Line*>(box.shapes[0]);
        const size_t n0 = box.shapes.size();
        const bool ok = ShapeBoxTestHook::run(box, edge, [&] {
            Line* good = box.create_line(70, 0, 100, 0, 2.0f, 1, 1, 1);
            box.geometricConstraints.push_back({GC_HORIZONTAL, good});   // zaten yatay: sağlanıyor
            box.pushState();
            return true;
        });
        check(ok && box.shapes.size() == n0 + 1 && !box.consumeSceneRestored(), "Kapı: tutarlı sonuç kabul edildi, geri alınmadı");
    }
    // 3) İşlem ÖNCESİ tutarsız sahne → kapı karışmaz (ölçek alınamaz; bilinçli muafiyet, bkz. runCornerToolGuarded)
    {
        ShapeBox box;
        Line* pre = box.create_line(0, 0, 30, 20, 2.0f, 1, 1, 1);
        box.geometricConstraints.push_back({GC_HORIZONTAL, pre});       // önceden bozuk
        box.pushState();
        const size_t n0 = box.shapes.size();
        const bool ok = ShapeBoxTestHook::run(box, pre, [&] {
            Line* bad = box.create_line(70, 0, 100, 25, 2.0f, 1, 1, 1);
            box.geometricConstraints.push_back({GC_HORIZONTAL, bad});
            box.pushState();
            return true;
        });
        check(ok && box.shapes.size() == n0 + 1, "Kapı: önceden tutarsız sahnede işlem sonucu olduğu gibi kalır (muafiyet)");
    }
}

void register_fillet_chamfer() {
    RUN(test_corner_tool_gate_rejects_inconsistent_result);
    RUN(test_chamfer_label_uses_display_decimals);
    RUN(test_sector_plate_line_arc_fillets);
    RUN(test_hex_flange_unequal_corner_fillets);
    RUN(test_trapezoid_slots_chamfer_follows_corner_angle);
    RUN(test_fillet_right_angle_geometry);
    RUN(test_fillet_arc_is_tangent_to_both);
    RUN(test_fillet_creates_constraints);
    RUN(test_fillet_survives_drag);
    RUN(test_fillet_picks_touched_corner);
    RUN(test_fillet_rejects_invalid);
    RUN(test_fillet_undo_restores);
    RUN(test_fillet_replaces_existing);
    RUN(test_fillet_invalid_retry_keeps_existing);
    RUN(test_fillet_gapped_lines_variants);
    RUN(test_chamfer_right_angle_geometry);
    RUN(test_chamfer_creates_constraints);
    RUN(test_chamfer_survives_drag);
    RUN(test_chamfer_picks_touched_corner);
    RUN(test_chamfer_rejects_invalid);
    RUN(test_chamfer_undo_restores);
    RUN(test_chamfer_replaces_existing);
    RUN(test_chamfer_invalid_retry_keeps_existing);
    RUN(test_chamfer_does_not_delete_real_triangle_edge);
    RUN(test_fillet_keeps_corner_dimensions_on_virtual_corner);
    RUN(test_refillet_and_chamfer_reuse_virtual_corner);
    RUN(test_chamfer_gapped_lines_variants);
    RUN(test_fillet_then_chamfer_same_corner_no_orphan);
    RUN(test_chamfer_then_fillet_same_corner_no_orphan);
    RUN(test_copy_tools_work_on_fillet_arc);
    RUN(test_copy_tools_work_on_chamfer_line);
    RUN(test_chained_fillet_offset_mirror);
    RUN(test_deleting_one_fillet_line_cascades_to_arc);
    RUN(test_deleting_one_chamfer_line_cascades_to_chamfer_edge);
    RUN(test_deleting_line_with_fillets_on_both_ends_cascades_to_both_arcs);
    RUN(test_save_load_roundtrip_fillet_and_chamfer_together);
    RUN(test_angle_order_independent_after_chamfer);
    RUN(test_angle_after_chamfer_with_one_hv_locked_is_order_independent);
    RUN(test_angle_after_chamfer_pivot_at_second_endpoint);
    RUN(test_fillet_tangent_points_are_not_derived);
    RUN(test_filleted_rail_profile_builds_closed_and_tangent);
    RUN(test_fillet_records_its_radius_as_a_dimension);
    RUN(test_fillet_drops_the_length_dimension_of_the_shortened_line);
    RUN(test_filleted_profile_stays_rigid_when_dragged);
    RUN(test_without_the_radius_dimension_the_fillet_arcs_balloon);
    RUN(test_dimensioning_the_top_after_fillet_keeps_the_radii);
    RUN(test_filleted_rail_profile_survives_save_load);
    RUN(test_deleting_a_filleted_leg_cascades_only_its_own_arc);
    RUN(test_fillet_releases_stale_pins_of_the_moved_ends);
    RUN(test_chamfer_releases_stale_pins_of_the_moved_ends);
    RUN(test_fillet_keeps_the_symmetry_of_the_moved_grip);
    RUN(test_chamfered_rail_profile_builds_and_closes);
    RUN(test_chamfer_binds_its_edge_length_as_a_dimension);
    RUN(test_chamfer_corner_is_free_without_its_dimension);
    RUN(test_chamfer_without_its_angle_tilts_when_dragged);
    RUN(test_chamfered_rail_profile_survives_save_load);
    RUN(test_chamfer_then_fillet_then_chamfer_leaves_one_dimension);
    RUN(test_chamfer_display_on_right_angle_is_a_by_45);
    RUN(test_chamfer_display_on_obtuse_corner);
    RUN(test_chamfer_display_rejects_ordinary_lines);
    RUN(test_chamfer_display_survives_drag);
    RUN(test_chamfer_locks_the_corner_angle_of_free_lines);
    RUN(test_without_chamfer_angles_the_free_corner_collapses);
    RUN(test_user_angle_on_chamfered_free_corner_still_works);
    RUN(test_chamfer_on_hv_corner_still_reads_10_by_45);
    RUN(test_copy_of_chamfer_edge_does_not_carry_the_flag);
    RUN(test_fillet_between_line_and_arc);
    RUN(test_fillet_between_two_arcs);
    RUN(test_fillet_turns_a_crossed_circle_into_an_arc);
    RUN(test_fillet_bridges_two_separate_circles_without_cutting_them);
    RUN(test_fillet_with_arc_honours_the_touched_side);
    RUN(test_two_circles_can_be_filleted_at_both_intersections);
    RUN(test_refilleting_the_same_circle_corner_replaces_it);
}
