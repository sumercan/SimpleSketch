// test_trim_extend.cpp — konu dosyası (tools/split_tests.py ile main.cpp'den çıkarıldı, 2026-11-19; testler AYNEN).
// Yeni test: işlevi buraya ekle + register_trim_extend() içine RUN(test_adi); yaz.
#include <random>
#include "test_common.h"


// (4) ASIL SENARYO: slotu Kırp ile tamamla — 2 çizgi + 2 yay çıkmalı, hiçbir şekil
// yok olmamalı. Eskiden SOL daire (t = -1.6e-8 yüzünden) tümden siliniyordu.
static void test_slot_trim_produces_two_lines_and_two_arcs() {
    printf("test_slot_trim_produces_two_lines_and_two_arcs\n");
    ShapeBox box; SlotFixture s; buildSlot(box, s);

    auto lineNear = [&](float y) -> Line* {
        for (auto* sh : box.shapes) if (auto* l = dynamic_cast<Line*>(sh))
            if (std::fabs(l->y1 - y) < 1.5f) return l;
        return nullptr;
    };
    // Dört taşan ucu kırp (her kırpma şekli yeniden yarattığı için her seferinde yeniden bul)
    for (int k = 0; k < 4; k++) {
        float y = (k < 2) ? 20.0f : -20.0f;
        Line* l = lineNear(y);
        check(l != nullptr, "Kırpma sırasında teğet çizgi kaybolmamalı");
        if (!l) return;
        bool leftSide = (k % 2 == 0);
        box.trimAt(l, leftSide ? l->x1 + 1.0f : l->x2 - 1.0f, leftSide ? l->y1 : l->y2);
    }
    Line* top = lineNear(20.0f); Line* bot = lineNear(-20.0f);
    check(top && bot, "Kırpmadan sonra her iki teğet çizgi de DURMALI");
    if (top) check(approx(top->x1, 0.0, 0.1) && approx(top->x2, 60.0, 0.1),
                   "Üst çizgi tam değme noktaları arasında (0..60) kalmalı");
    if (bot) check(approx(bot->x1, 0.0, 0.1) && approx(bot->x2, 60.0, 0.1),
                   "Alt çizgi tam değme noktaları arasında (0..60) kalmalı");

    auto ringCount = [&] { int n = 0; for (auto* sh : box.shapes) if (dynamic_cast<Ring*>(sh)) n++; return n; };
    auto arcCount  = [&] { int n = 0; for (auto* sh : box.shapes) if (dynamic_cast<Arc*>(sh))  n++; return n; };

    // Sol daireyi kırp: İÇ yarısına (çember ÜZERİNDE) dokun → yay olmalı, YOK OLMAMALI
    { Ring* r = nullptr;
      for (auto* sh : box.shapes) if (auto* x = dynamic_cast<Ring*>(sh)) if (x->getCenterX() < 30) r = x;
      check(r != nullptr, "Sol daire kırpmadan önce durmalı");
      if (r) box.trimAt(r, 20.0f, 0.0f); }
    check(ringCount() == 1 && arcCount() == 1,
          "SOL daire YAYA dönüşmeli (eskiden t=-1.6e-8 yüzünden tümden SİLİNİYORDU)");

    { Ring* r = nullptr;
      for (auto* sh : box.shapes) if (auto* x = dynamic_cast<Ring*>(sh)) r = x;
      if (r) box.trimAt(r, 40.0f, 0.0f); }
    check(ringCount() == 0 && arcCount() == 2, "Sağ daire de yaya dönüşmeli");

    check(box.shapes.size() == 4, "Tamamlanmış slot: 2 çizgi + 2 yay");
    int halfArcs = 0;
    for (auto* sh : box.shapes)
        if (auto* a = dynamic_cast<Arc*>(sh))
            if (approx(a->body->getSweepAngle(), M_PI, 0.05)) halfArcs++;
    check(halfArcs == 2, "Her iki yay da YARIM daire (180°) olmalı");
    check(box.coincidentGroups.size() == 4,
          "Kırpma, dört köşede kesilen uçları birleştirmeli (4 çakışıklık grubu)");
}

// ── Trim (Kırpma) testleri ───────────────────────────────────────────────────

static int countLines(ShapeBox& box) {
    int n = 0; for (auto* s : box.shapes) if (dynamic_cast<Line*>(s)) n++; return n;
}
static int countArcs(ShapeBox& box) {
    int n = 0; for (auto* s : box.shapes) if (dynamic_cast<Arc*>(s)) n++; return n;
}
static int countRings(ShapeBox& box) {
    int n = 0; for (auto* s : box.shapes) if (dynamic_cast<Ring*>(s)) n++; return n;
}

// Ortadaki bir aralık kırpılınca çizgi İKİ parçaya bölünmeli.
static void test_trim_line_splits_in_middle() {
    printf("test_trim_line_splits_in_middle\n");
    ShapeBox box;
    auto* target = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    box.create_line(30, -10, 30, 10, 2.0f, 1, 1, 1); // (30,0)'da keser
    box.create_line(70, -10, 70, 10, 2.0f, 1, 1, 1); // (70,0)'da keser

    check(box.trimAt(target, 50, 0), "Ortadan kırpma başarılı dönmeli");
    check(countLines(box) == 4, "2 kesici + 2 parça = 4 çizgi olmalı (hedef ikiye bölündü)");

    // Parçalar [0,30] ve [70,100] olmalı — kesicilerin kendileri (dikey) hariç
    bool foundLeft = false, foundRight = false;
    for (auto* s : box.shapes) {
        auto* l = dynamic_cast<Line*>(s);
        if (!l || std::fabs(l->y1 - l->y2) > 0.1f) continue; // sadece yatay parçalar
        if (approx(l->x1, 0.0, 0.5) && approx(l->x2, 30.0, 0.5))  foundLeft = true;
        if (approx(l->x1, 70.0, 0.5) && approx(l->x2, 100.0, 0.5)) foundRight = true;
    }
    check(foundLeft,  "Sol parça [0,30] olmalı");
    check(foundRight, "Sağ parça [70,100] olmalı");
}

// Uçtaki bir aralık kırpılınca çizgi sadece KISALMALI (bölünmemeli).
// 2026-12-23, kullanıcı telefonda buldu: köşegenin çıkıntısını, dikey çizginin UCUNUN değdiği noktaya kadar kırpmak
// istedi; bir sonraki kesişime kadar gitti. Çözülmüş uç, doğrunun yuvarlama kadar (≤ 1e-9) berisinde kalabiliyor.
static void test_trim_stops_at_touching_end() {
    printf("test_trim_stops_at_touching_end\n");
    int bad = 0, n = 0;
    std::mt19937 rng(11); std::uniform_real_distribution<double> u(-1, 1);
    for (int k = 0; k < 200; ++k) {
        ShapeBox box;
        Line* d = box.create_line(-70 + 5 * u(rng), 65 + 5 * u(rng), 53, -65, 3, 1, 1, 1);
        Line* v = box.create_line(30, 40, 30, -41 + 3 * u(rng), 3, 1, 1, 1);
        Line* h = box.create_line(-46, 40, 30, 40, 3, 1, 1, 1);
        box.addCoincident(h, END_POINT, v, START_POINT);
        box.addPointOnShape(h, START_POINT, d); box.addPointOnShape(v, END_POINT, d);
        if (k % 2) { box.addVertical(v); box.addHorizontal(h); }
        const double cx = v->y2 < v->y1 ? v->x2 : v->x1, cy = std::min(v->y1, v->y2);
        const double tx = 0.5 * (cx + d->x2), ty = 0.5 * (cy + d->y2), sx = d->x1, sy = d->y1;
        ++n;
        if (!box.trimAt(d, tx, ty)) { ++bad; continue; }
        bool ok = false;
        for (Shape* s : box.shapes) if (auto* l = dynamic_cast<Line*>(s); l && l != v && l != h)
            ok = ok || (std::hypot(l->x1 - sx, l->y1 - sy) < 1e-6 && std::hypot(l->x2 - v->x2, l->y2 - v->y2) < 1e-6);
        if (!ok) ++bad;
    }
    check(bad == 0, "Kırpma değen uçta durur (" + std::to_string(n) + " denemede " + std::to_string(bad) + " hata)");
}

static void test_trim_line_shortens_at_end() {
    printf("test_trim_line_shortens_at_end\n");
    ShapeBox box;
    auto* target = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    box.create_line(30, -10, 30, 10, 2.0f, 1, 1, 1);

    check(box.trimAt(target, 10, 0), "Uçtan kırpma başarılı dönmeli");
    check(countLines(box) == 2, "1 kesici + 1 kalan parça = 2 çizgi olmalı (bölünme YOK)");
    for (auto* s : box.shapes) {
        auto* l = dynamic_cast<Line*>(s);
        if (!l || std::fabs(l->y1 - l->y2) > 0.1f) continue;
        check(approx(l->x1, 30.0, 0.5) && approx(l->x2, 100.0, 0.5),
              "Kalan parça [30,100] olmalı (dokunulan [0,30] silindi)");
    }
}

// Tam daire kırpılınca şekil TİPİ değişmeli: Ring → Arc.
static void test_trim_ring_becomes_arc() {
    printf("test_trim_ring_becomes_arc\n");
    ShapeBox box;
    auto* ring = box.create_ring(0, 0, 50, 2.0f, 64, 1, 1, 1);
    box.create_line(-100, 0, 100, 0, 2.0f, 1, 1, 1); // (-50,0) ve (50,0)'da keser

    check(box.trimAt(ring, 0, 50), "Daire kırpma başarılı dönmeli (üst yarı silinir)");
    check(countRings(box) == 0, "Kırpılan tam daire artık Ring OLMAMALI");
    check(countArcs(box) == 1, "Kırpılan tam daire tek bir Arc'a dönüşmeli");

    for (auto* s : box.shapes) {
        if (auto* a = dynamic_cast<Arc*>(s)) {
            check(approx(a->getRadius(), 50.0, 0.5), "Kalan yayın yarıçapı korunmalı");
            check(approx(a->body->getSweepAngle(), M_PI, 0.05),
                  "Üst yarı silinince kalan yay yarım daire (π) olmalı");
        }
    }
}

// Daire ikiye bölünecek şekilde kırpılınca merkezine bağlı ölçü iki parçaya KOPYALANMAMALI:
// parça merkezleri aynı noktaya bağlıyken iki kopya ölçü değiştirmeyi çelişkiye sokuyordu.
static void test_trim_split_circle_keeps_single_center_dimension() {
    printf("test_trim_split_circle_keeps_single_center_dimension\n");
    ShapeBox box;
    auto* head = box.create_ring(0, 0, 20, 2.0f, 64, 1, 1, 1);
    auto* tip  = box.create_ring(0, 100, 8, 2.0f, 64, 1, 1, 1);
    box.create_line( 8, -40,  8, 40, 2.0f, 1, 1, 1);
    box.create_line(-8, -40, -8, 40, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, head, CENTER_POINT_RING), "Baş merkezi orijine bağlanmalı");
    check(box.addCoincidentToAxis(CMC_AXIS_Y, tip, CENTER_POINT_RING), "Uç merkezi Y eksenine bağlanmalı");
    check(box.addDistance(head, CENTER_POINT_RING, tip, CENTER_POINT_RING, GC_DISTANCE_V, 100.0f, CMC_GRIP),
          "Merkezler arası dikey 100 eklenmeli");

    check(box.trimAt(head, 0, 20), "Üst yay kırpılmalı");
    Shape* arc = nullptr;
    for (auto* s : box.shapes) if (dynamic_cast<Arc*>(s)) arc = s;
    check(arc != nullptr && box.trimAt(arc, 0, -20), "Alt yay kırpılıp kalan yay ikiye bölünmeli");
    check(countArcs(box) == 2, "İki yay parçası kalmalı");

    int count = 0;
    GeometricConstraint dim{};
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_DISTANCE_V) { ++count; dim = gc; }
    check(count == 1, "Merkez ölçüsü tek kalmalı");

    std::vector<Arc*> arcs;
    for (auto* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) arcs.push_back(a);
    check(arcs.size() == 2 && box.findGroupFor(arcs[0], CENTER_POINT_ARC) >= 0 &&
          box.findGroupFor(arcs[0], CENTER_POINT_ARC) == box.findGroupFor(arcs[1], CENTER_POINT_ARC),
          "Parça merkezleri aynı Çakışık grubunda olmalı");

    check(box.addDistance(dim.shape, dim.gripA, dim.shapeB, dim.gripB, GC_DISTANCE_V, 110.0f, CMC_GRIP),
          "Tek kalan ölçü 110 yapılabilmeli");
    check(approx(tip->getCenterY(), 110.0, 1e-3), "Uç merkez 110'a gitmeli");
    for (auto* a : arcs) check(approx(a->getCenterY(), 0.0, 1e-3), "Baş parçaları orijinde kalmalı");
}

// 22. teknik resim (eğik uçlu lama): kısa çizilen kenarlar eğik çizgiye Uzat'ılır, eğiğin taşan
// uçları Kırp'ılır, eğik kenar X eksenine açıyla bağlanır. Köşelerde Çakışık + Uzat'ın
// Nokta-Şekil-Üzerinde'si birlikte kalıyor (fazlalık ama tutarlı): profil tam kısıtlı olmalı,
// açı ve boy değişince eğik kenar kuramla (x = L + 20 / tan α).
static void test_extend_trim_slanted_bar() {
    printf("test_extend_trim_slanted_bar\n");
    ShapeBox box;
    auto* left = box.create_line(0.3f, -0.2f, -0.4f, 20.3f, 2.0f, 1, 1, 1);
    auto* bot = box.create_line(0.3f, -0.2f, 40.0f, 0.5f, 2.0f, 1, 1, 1);
    auto* top = box.create_line(-0.4f, 20.3f, 35.0f, 19.6f, 2.0f, 1, 1, 1);
    auto* slant = box.create_line(58.0f, -3.0f, 72.0f, 24.0f, 2.0f, 1, 1, 1);
    box.linkCoincident(left, START_POINT, bot, START_POINT);
    box.linkCoincident(left, END_POINT, top, START_POINT);
    check(box.extendAt(bot, 39, 0.5f) && box.extendAt(top, 34, 19.6f), "Kenarlar eğiğe uzamalı");
    check(box.trimAt(slant, 58.3f, -2.4f), "Eğiğin alt taşan ucu kırpılmalı");
    Shape* rest = nullptr;
    for (Shape* s : box.shapes) if (auto* l = dynamic_cast<Line*>(s)) if (std::max(l->y1, l->y2) > 22) rest = l;
    check(rest && box.trimAt(rest, 71.5f, 23.0f), "Eğiğin üst taşan ucu kırpılmalı");
    check(box.shapes.size() == 4, "Dört kenar kalmalı");
    Line* sl = nullptr;
    for (Shape* s : box.shapes) if (auto* l = dynamic_cast<Line*>(s)) if (std::fabs(l->y2 - l->y1) > 10 && std::fabs(l->x2 - l->x1) > 3) sl = l;
    check(sl != nullptr, "Eğik kenar");
    if (!sl) return;
    check(box.addVertical(left) && box.addCoincidentToAxis(CMC_ORIGIN, left, START_POINT) && box.addHorizontal(bot) &&
          box.addHorizontal(top) && box.addLength(left, 20.0f) && box.addLength(bot, 60.0f), "Kısıtlar");
    auto verify = [&](double L, double alphaDeg, const char* tag) {
        const double x = L + 20.0 / std::tan(alphaDeg * M_PI / 180.0);
        const bool bottomEnd = sl->y1 < sl->y2;
        const double bx = bottomEnd ? sl->x1 : sl->x2, by = bottomEnd ? sl->y1 : sl->y2;
        const double tx = bottomEnd ? sl->x2 : sl->x1, ty = bottomEnd ? sl->y2 : sl->y1;
        const bool ok = approx(bx, L, 1e-3) && approx(by, 0, 1e-3) && approx(tx, x, 1e-3) && approx(ty, 20, 1e-3) &&
                        approx(std::max(top->x1, top->x2), x, 1e-3) && approx(std::max(bot->x1, bot->x2), L, 1e-3);
        if (!ok) printf("  %s: eğik (%.5f,%.5f)-(%.5f,%.5f)\n", tag, sl->x1, sl->y1, sl->x2, sl->y2);
        check(ok, tag);
        box.pushState();   // uygulama ölçü uygulandıktan sonra pushState yapar (bayraklar)
        for (Shape* s : box.shapes) check(s->isFullyConstrained, "Profil tam kısıtlı");
    };
    check(box.addAngleFromUser(sl, nullptr, CMC_AXIS_X, 60.0f), "60° kabul");
    verify(60, 60, "60 / 60°");
    check(box.addLength(bot, 70.0f), "70 kabul");
    verify(70, 60, "70 / 60°");
    check(box.addAngleFromUser(sl, nullptr, CMC_AXIS_X, 45.0f), "45° kabul");
    verify(70, 45, "70 / 45°");
    check(box.addAngleFromUser(sl, nullptr, CMC_AXIS_X, 120.0f), "120° kabul (geriye eğik)");
    verify(70, 120, "70 / 120°");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
}

// 31. teknik resim (kemerli kapak plakası): taban 60 X ekseninde Y eksenine simetrik, yan kenarlar
// Uzat ile TAM ÇEMBERE (R50, merkez (0, −10)) uzatılır, çember alttan kırpılıp kemer kalır, alt köşeler
// 4×45° pah. Kuram: yan kenarın üst ucu y = −10 + √(R² − (w/2)²). İçe öteleme sivri çizgi–yay
// köşelerinde taşıyıcıların kesişimine oturur; kemer kopyası göreli (radyal) bağla izler.
static void test_arched_plate_extend_to_circle() {
    printf("test_arched_plate_extend_to_circle\n");
    ShapeBox box;
    auto* B = box.create_line(-30.4f, 0.2f, 29.7f, -0.3f, 2.0f, 1, 1, 1);
    auto* R = box.create_line(29.7f, -0.3f, 30.2f, 19.6f, 2.0f, 1, 1, 1);
    auto* L = box.create_line(-30.4f, 0.2f, -29.8f, 20.3f, 2.0f, 1, 1, 1);
    auto* C = box.create_ring(0.3f, -9.6f, 49.5f, 2.0f, 128, 1, 1, 1);
    box.linkCoincident(B, END_POINT, R, START_POINT); box.linkCoincident(B, START_POINT, L, START_POINT);
    check(box.addHorizontal(B) && box.addCoincidentToAxis(CMC_AXIS_X, B, START_POINT) && box.addVertical(R) && box.addVertical(L) &&
          box.addSymmetric(B, START_POINT, B, END_POINT, nullptr, CMC_AXIS_Y) && box.addLength(B, 60.0f) &&
          box.addCoincidentToAxis(CMC_AXIS_Y, C, CENTER_POINT_RING) && box.addRadius(C, 50.0f) &&
          box.addDistance(C, CENTER_POINT_RING, nullptr, NONE, GC_DISTANCE_V, 10.0f, CMC_AXIS_X), "Taban, yanlar, çember");
    check(box.extendAt(R, 30.1f, 18.0f) && box.extendAt(L, -30.1f, 18.0f), "Yanlar çembere uzar");
    check(approx(R->y2, 30.0, 1e-4) && approx(L->y2, 30.0, 1e-4), "Uzatılan uçlar çemberde (y = 30)");
    check(box.trimAt(C, 0.0f, -60.0f), "Çember alttan kırpılır");
    Arc* arch = nullptr; for (Shape* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) arch = a;
    check(arch != nullptr, "Kemer yayı kalır");
    check(box.chamferAt(B, -15, 0, L, -30, 12, 4.0f) && box.chamferAt(B, 15, 0, R, 30, 12, 4.0f), "Alt köşeler pah 4");
    auto verify = [&](double w, double Rr, const char* tag) {
        box.pushState();
        const double yt = -10 + std::sqrt(Rr * Rr - w * w / 4);
        bool ok = arch && approx(arch->getRadius(), Rr, 1e-4) && approx(arch->getCenterY(), -10.0, 1e-4) && std::fabs(arch->getCenterX()) < 1e-4 &&
                  approx(R->x1, w / 2, 1e-4) && approx(R->y1, 4.0, 1e-4) && approx(R->y2, yt, 1e-4) &&
                  approx(L->x1, -w / 2, 1e-4) && approx(L->y2, yt, 1e-4) && approx(B->x1, -w / 2 + 4, 1e-4) && approx(B->x2, w / 2 - 4, 1e-4);
        bool green = true;
        for (Shape* s : box.shapes) green = green && s->isFullyConstrained;
        if (!ok || !green) printf("  %s: R (%.5f,%.5f)-(%.5f,%.5f) yeşil %d\n", tag, R->x1, R->y1, R->x2, R->y2, (int)green);
        check(ok, tag);
        check(green, "Plaka tam kısıtlı");
    };
    verify(60, 50, "60 / R50");
    // İçe 3 öteleme: sivri çizgi–yay köşeleri (2026-11-11'den beri destekli). Kuram: taban y = 3,
    // yanlar ±(w/2 − 3), pah ötelemesi x − |y| = w/2 − 4 − 3√2, kemer R − 3 eş merkezli.
    const size_t before = box.shapes.size();
    box.consumeConstraintWarning();
    check(box.offsetAt(B, 0.0f, 1.0f, 3.0f), "Sivri çizgi–yay köşeli zincir ötelenir");
    std::vector<Shape*> inner(box.shapes.begin() + before, box.shapes.end());
    auto verifyInner = [&](double w, double Rr, const char* tag) {
        box.pushState();
        const double half = w / 2 - 3, cham = w / 2 - 4 - 3 * std::sqrt(2.0), yt = -10 + std::sqrt((Rr - 3) * (Rr - 3) - half * half);
        bool ok = true; int lines = 0, arcs = 0;
        for (Shape* sh : inner) {
            if (sh->isConstruction) continue;
            ok = ok && sh->isFullyConstrained;
            if (auto* a = dynamic_cast<Arc*>(sh)) {
                ++arcs;
                ok = ok && approx(a->getRadius(), Rr - 3, 1e-4) && approx(a->getCenterY(), -10, 1e-4);
                double sx, sy, ex, ey; box.getGripPosition(a, START_POINT, sx, sy); box.getGripPosition(a, END_POINT, ex, ey);
                ok = ok && approx(std::fabs(sx), half, 1e-4) && approx(sy, yt, 1e-4) && approx(std::fabs(ex), half, 1e-4) && approx(ey, yt, 1e-4);
            } else if (auto* l = dynamic_cast<Line*>(sh)) {
                ++lines;
                for (int e = 0; e < 2; ++e) {
                    const double x = e ? l->x2 : l->x1, y = e ? l->y2 : l->y1;
                    const bool onBase = approx(y, 3.0, 1e-4) && std::fabs(x) <= cham + 3 + 1e-4;
                    const bool onSide = approx(std::fabs(x), half, 1e-4) && y >= 3 - 1e-4 && y <= yt + 1e-4;
                    const bool onCham = approx(std::fabs(x) - y, cham, 1e-4);
                    ok = ok && (onBase || onSide || onCham);
                }
            }
        }
        if (!ok) for (Shape* sh : inner) if (auto* l = dynamic_cast<Line*>(sh)) printf("  %s L (%.5f,%.5f)-(%.5f,%.5f)\n", tag, l->x1, l->y1, l->x2, l->y2);
        check(ok && lines == 5 && arcs == 1, tag);
    };
    verifyInner(60, 50, "İç kontur 60 / R50");
    check(box.consumeConstraintWarning().empty(), "Öteleme uyarısız");
    check(box.addRadius(arch, 60.0f), "R50 → R60");
    verify(60, 60, "60 / R60");
    verifyInner(60, 60, "İç kemer R57'yi izler");
    bool widened = false;
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_DISTANCE_DIRECT && approx(gc.value, 60.0, 1e-4)) {
            const GeometricConstraint g = gc;
            widened = box.addDistance(g.shape, g.gripA, g.shapeB, g.gripB, GC_DISTANCE_DIRECT, 70.0f);
            break;
        }
    check(widened, "Taban 60 → 70 (sanal köşeler arası)");
    verify(70, 60, "70 / R60");
    verifyInner(70, 60, "İç kontur 70 / R60");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
}

// Kırp, döngüsel şekilde dokunuş TAM bir kesimin üstündeyse ve kesim 0/2π'de iki kez görünüyorsa
// (float gürültüsü): eskiden dokunuştan uzak bir dilim ya da dairenin tamamı siliniyordu.
static void test_trim_circle_touch_on_cut_and_wrap_duplicate() {
    printf("test_trim_circle_touch_on_cut_and_wrap_duplicate\n");
    auto build = [](ShapeBox& b) {
        auto* c = b.create_ring(0, 0, 10.0f, 2.0f, 128, 1, 1, 1);
        b.create_line(0, 0, 20.0f, 2e-7f, 2.0f, 1, 1, 1);    // 0°'de biri hafif üstte,
        b.create_line(0, 0, 20.0f, -2e-7f, 2.0f, 1, 1, 1);   // öteki hafif altta (≈ 2π)
        b.create_line(0, 0, 0.0f, 20.0f, 2.0f, 1, 1, 1);     // 90°
        b.create_line(0, 0, -20.0f, 0.0f, 2.0f, 1, 1, 1);    // 180°
        return c;
    };
    auto keptSweep = [](ShapeBox& b, int& arcs) {
        arcs = 0; double sw = 0;
        for (Shape* s : b.shapes) if (auto* a = dynamic_cast<Arc*>(s)) { ++arcs; sw = a->getSweepAngle(); }
        return sw;
    };
    { ShapeBox b; Ring* c = build(b); int arcs;
      check(b.trimAt(c, 0.0f, 10.0f), "90°'deki kesimin üstüne dokunuş");
      const double sw = keptSweep(b, arcs);
      check(arcs == 1 && approx(sw, 1.5 * M_PI, 1e-3), "Yalnız (0°, 90°] dilimi gider");
      if (arcs != 1 || !approx(sw, 1.5 * M_PI, 1e-3)) printf("  yay %d, süpürme %.5f\n", arcs, sw); }
    { ShapeBox b; Ring* c = build(b); int arcs;
      check(b.trimAt(c, 10.0f, 0.0f), "0°'deki (çift görünen) kesimin üstüne dokunuş");
      const double sw = keptSweep(b, arcs);
      check(arcs == 1 && approx(sw, M_PI, 1e-3), "Yalnız (180°, 360°] dilimi gider, daire silinmez");
      if (arcs != 1 || !approx(sw, M_PI, 1e-3)) printf("  yay %d, süpürme %.5f\n", arcs, sw); }
}

// 39. teknik resim — kesişim merkezli plaka (2026-11-13). Az denenen iki alan: Kesişim aracının
// noktasına kısıt bağlamak (nokta TERFİ eder, iki köşegenin üzerinde kalır) ve Uzat (uç, sınır
// kenarına PointOnShape ile bağlanır). Dikdörtgen W × H orijinde; delik (W/2, H/2);
// yatay çizgi sol kenardan (y = 10) sağ kenara.
static void test_intersection_centered_plate_extend() {
    printf("test_intersection_centered_plate_extend\n");
    ShapeBox box;
    auto* B = box.create_line(0.4f, -0.3f, 80.5f, 0.2f, 2.0f, 1, 1, 1);
    auto* R = box.create_line(80.5f, 0.2f, 79.7f, 50.6f, 2.0f, 1, 1, 1);
    auto* T = box.create_line(79.7f, 50.6f, -0.5f, 49.8f, 2.0f, 1, 1, 1);
    auto* L = box.create_line(-0.5f, 49.8f, 0.4f, -0.3f, 2.0f, 1, 1, 1);
    box.linkCoincident(B, END_POINT, R, START_POINT); box.linkCoincident(R, END_POINT, T, START_POINT);
    box.linkCoincident(T, END_POINT, L, START_POINT); box.linkCoincident(L, END_POINT, B, START_POINT);
    check(box.addHorizontal(B) && box.addHorizontal(T) && box.addVertical(L) && box.addVertical(R) &&
          box.addCoincidentToAxis(CMC_ORIGIN, B, START_POINT) && box.addLength(B, 80.0f) && box.addLength(R, 50.0f),
          "Dikdörtgen 80 × 50 orijinde");
    auto* D1 = box.create_line(1.0f, 1.0f, 79.0f, 49.0f, 2.0f, 1, 1, 1);
    auto* D2 = box.create_line(79.0f, 1.0f, 1.0f, 49.0f, 2.0f, 1, 1, 1);
    D1->isConstruction = D2->isConstruction = true;
    check(box.addCoincident(B, START_POINT, D1, START_POINT) && box.addCoincident(R, END_POINT, D1, END_POINT) &&
          box.addCoincident(B, END_POINT, D2, START_POINT) && box.addCoincident(T, END_POINT, D2, END_POINT), "Köşegenler");
    box.addIntersection(D1, D2);
    Point* P = nullptr;
    for (Shape* s : box.shapes) if (auto* p = dynamic_cast<Point*>(s)) if (box.isDerivedIntersectionPoint(s)) P = p;
    check(P && approx(P->x, 40.0, 1e-3) && approx(P->y, 25.0, 1e-3), "Kesişim noktası (40, 25)");
    if (!P) return;
    auto* H = box.create_ring(36.0f, 29.0f, 5.4f, 2.0f, 64, 1, 1, 1);
    check(box.addRadius(H, 5.0f) && box.addCoincident(H, CENTER_POINT_RING, P, BODY_POINT), "Ø10 delik merkezi kesişim noktasında");
    check(!box.isDerivedIntersectionPoint(P), "Nokta terfi etti");
    auto* U = box.create_line(0.3f, 9.6f, 70.0f, 10.4f, 2.0f, 1, 1, 1);
    check(box.addPointOnShape(U, START_POINT, L) && box.addHorizontal(U) &&
          box.addDistance(U, START_POINT, nullptr, NONE, GC_DISTANCE_V, 10.0f, CMC_AXIS_X), "Yatay çizgi: sol kenarda, y = 10");
    check(box.extendAt(U, 68.0f, 10.0f), "Uzat: sağ kenara");

    auto verify = [&](double W, double Hh, const char* tag) {
        box.pushState();
        double worst = 0;
        auto pt = [&](double x, double y, double ex, double ey) { worst = std::max({worst, std::fabs(x - ex), std::fabs(y - ey)}); };
        pt(B->x1, B->y1, 0, 0); pt(R->x2, R->y2, W, Hh); pt(D1->x2, D1->y2, W, Hh); pt(D2->x1, D2->y1, W, 0);
        pt(P->x, P->y, W / 2, Hh / 2); pt(H->x, H->y, W / 2, Hh / 2);
        pt(U->x1, U->y1, 0, 10); pt(U->x2, U->y2, W, 10);
        worst = std::max(worst, std::fabs(H->radius - 5.0));
        bool green = true;
        for (Shape* s : box.shapes) green = green && s->isFullyConstrained;
        if (worst >= 1e-5 || !green) printf("  %s: en kötü %.2e, yeşil %d\n", tag, worst, (int)green);
        check(worst < 1e-5 && green, tag);
    };
    verify(80, 50, "80 × 50");
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    check(box.addLength(B, 100.0f), "Genişlik 80 → 100");
    verify(100, 50, "100 × 50: delik merkezde, çizgi ucu sağ kenarda");
    check(box.addLength(R, 40.0f), "Yükseklik 50 → 40");
    verify(100, 40, "100 × 40");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
}

// Uzat ucunun hassasiyeti (39. teknik resimde bulundu): kesişim sahne boyu kadar uzatılmış
// bir doğru üzerinde float ile bulunuyordu; yeni uç sınırdan birkaç float adımı (80'de 1.5e-5)
// içeride kalıyordu. Artık sınırın kendi geometrisiyle double hesaplanıyor. Ölçüt: uç ile
// sınır arasındaki uzaklık, uç koordinatının ~1 float adımı içinde (|x|·1.2e-7 + 1e-7).
static void test_extend_endpoint_lands_exactly_on_boundary() {
    printf("test_extend_endpoint_lands_exactly_on_boundary\n");
    auto lineDist = [](double px, double py, Line* b) {
        const double vx = b->x2 - b->x1, vy = b->y2 - b->y1;
        return std::fabs((px - b->x1) * vy - (py - b->y1) * vx) / std::hypot(vx, vy);
    };
    auto tol = [](double x, double y) { return std::max(std::fabs(x), std::fabs(y)) * 1.2e-7 + 1e-7; };
    double worst = 0;
    {   // çizgi → eğik çizgi (sahnede uzak bir şekil reach'i büyütür)
        ShapeBox box;
        auto* far = box.create_ring(900, 900, 5, 2.0f, 64, 1, 1, 1); (void)far;
        auto* bnd = box.create_line(83.3f, -7.1f, 71.9f, 61.7f, 2.0f, 1, 1, 1);
        auto* u = box.create_line(3.7f, 11.3f, 41.9f, 17.9f, 2.0f, 1, 1, 1);
        check(box.extendAt(u, 40.0f, 17.6f), "Çizgi → eğik çizgi uzatıldı");
        const double d = lineDist(u->x2, u->y2, bnd);
        worst = std::max(worst, d / tol(u->x2, u->y2));
        check(d <= tol(u->x2, u->y2), "Çizgi → çizgi: uç sınırın üzerinde");
    }
    {   // çizgi → daire
        ShapeBox box;
        auto* far = box.create_ring(-700, 800, 5, 2.0f, 64, 1, 1, 1); (void)far;
        auto* c = box.create_ring(61.3f, 23.7f, 17.9f, 2.0f, 64, 1, 1, 1);
        auto* u = box.create_line(-3.1f, 9.4f, 30.7f, 19.1f, 2.0f, 1, 1, 1);
        check(box.extendAt(u, 29.0f, 18.6f), "Çizgi → daire uzatıldı");
        const double d = std::fabs(std::hypot((double)u->x2 - c->x, (double)u->y2 - c->y) - c->radius);
        worst = std::max(worst, d / tol(u->x2, u->y2));
        check(d <= tol(u->x2, u->y2), "Çizgi → daire: uç çemberin üzerinde");
    }
    {   // yay → çizgi ve yay → daire
        for (int k = 0; k < 2; ++k) {
            ShapeBox box;
            auto* far = box.create_ring(800, -900, 5, 2.0f, 64, 1, 1, 1); (void)far;
            Line* bl = nullptr; Ring* bc = nullptr;
            if (k == 0) bl = box.create_line(-30.3f, -5.1f, -27.9f, 80.3f, 2.0f, 1, 1, 1);
            else        bc = box.create_ring(-37.3f, 41.9f, 13.1f, 2.0f, 64, 1, 1, 1);
            auto* a = box.create_arc(3.1f, 2.7f, 47.9f, 2.7f, 3.1f, 47.5f, 2.0f, 1, 1, 1);
            check(a && box.extendAt(a, 3.5f, 47.5f), k == 0 ? "Yay → çizgi uzatıldı" : "Yay → daire uzatıldı");
            if (!a) continue;
            const double ex = a->body->getEndX(), ey = a->body->getEndY();
            const double d = bl ? lineDist(ex, ey, bl) : std::fabs(std::hypot(ex - bc->x, ey - bc->y) - bc->radius);
            worst = std::max(worst, d / tol(ex, ey));
            check(d <= tol(ex, ey), k == 0 ? "Yay → çizgi: uç sınırın üzerinde" : "Yay → daire: uç çemberin üzerinde");
        }
    }
    printf("  en kötü uzaklık / tolerans: %.2f\n", worst);
}

// Yayın ortasından kırpma: kalan parça doğru açı aralığına sahip olmalı.
static void test_trim_arc() {
    printf("test_trim_arc\n");
    ShapeBox box;
    // Çeyrek yay: merkez (0,0), (50,0)'dan (0,50)'ye — start=0, sweep=π/2
    auto* arc = box.create_arc(0, 0, 50, 0, 0, 50, 2.0f, 1, 1, 1);
    box.create_line(0, 0, 100, 100, 2.0f, 1, 1, 1); // yayı 45°'de keser

    check(box.trimAt(arc, 49.75f, 4.99f), "Yay kırpma başarılı dönmeli (başlangıç tarafı silinir)");
    check(countArcs(box) == 1, "Uçtan kırpmada yay bölünmemeli, tek parça kalmalı");
    for (auto* s : box.shapes) {
        if (auto* a = dynamic_cast<Arc*>(s)) {
            check(approx(a->body->getStartAngle(), M_PI / 4.0, 0.05),
                  "Kalan yay 45°'den başlamalı (silinen [0°,45°])");
            check(approx(a->body->getSweepAngle(), M_PI / 4.0, 0.05),
                  "Kalan yayın süpürmesi 45° olmalı");
        }
    }
}

// Hiç kesişimi olmayan bir şekle Trim uygulanınca tamamı silinir (Fusion davranışı).
static void test_trim_without_intersection_deletes_whole() {
    printf("test_trim_without_intersection_deletes_whole\n");
    ShapeBox box;
    auto* target = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    check(box.trimAt(target, 50, 0), "Kesişimsiz kırpma da bir işlem sayılmalı");
    check(box.shapes.empty(), "Kesişimi olmayan şekil tamamen silinmeli");
}

// Kırpma, hedefe bağlı TÜM kısıtlamaları kaldırmalı — aksi halde bir sonraki
// enforceConstraints() eski geometriyi geri getirip kırpmayı görsel olarak GERİ ALIR.
static void test_trim_removes_constraints_of_target() {
    printf("test_trim_removes_constraints_of_target\n");
    ShapeBox box;
    auto* target = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    box.create_line(30, -10, 30, 10, 2.0f, 1, 1, 1);
    check(box.addLength(target, 100.0f), "Önce hedefe Uzunluk kısıtlaması eklenmeli");
    check(box.geometricConstraints.size() == 1, "Kısıtlama gerçekten eklenmiş olmalı");

    box.trimAt(target, 10, 0);
    // NOT: `target` artık silinmiş; adresi yeni parça tarafından yeniden
    // KULLANILMIŞ olabileceği için pointer karşılaştırması güvenilir değil.
    // Gerçekten önemli olan iki şey doğrudan kontrol ediliyor:
    check(!box.hasGeometricConstraint(box.shapes.empty() ? nullptr : box.shapes[0], GC_LENGTH),
          "Uzunluk kısıtlaması kırpmayla birlikte kaldırılmalı (yoksa kırpmayı geri alır)");
    for (const auto& gc : box.geometricConstraints) {
        check(gc.type != GC_LENGTH, "Hiçbir Uzunluk kısıtlaması kalmamalı");
        bool aLive = std::find(box.shapes.begin(), box.shapes.end(), gc.shape) != box.shapes.end();
        bool bLive = !gc.shapeB ||
                     std::find(box.shapes.begin(), box.shapes.end(), gc.shapeB) != box.shapes.end();
        check(aLive && bLive, "Kalan kısıtlamalar YAŞAYAN şekillere işaret etmeli (sarkan pointer yok)");
    }
    // Kırpılan uç kesicinin gövdesinde bittiği için orada bir "nokta şekil üzerinde"
    // kısıtlaması kurulmuş olmalı (kesici taşınınca uç kopmasın diye).
    bool hasPointOn = false;
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_POINT_ON_SHAPE) hasPointOn = true;
    check(hasPointOn, "Kırpılan uç kesiciye 'nokta şekil üzerinde' ile bağlanmalı");
}

// Kırpma sonrası undo çalışmalı ve çökmemeli (clear()/dangling regresyon ailesi).
static void test_trim_undo_restores() {
    printf("test_trim_undo_restores\n");
    ShapeBox box;
    box.pushState();
    auto* target = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    box.create_line(30, -10, 30, 10, 2.0f, 1, 1, 1);
    box.pushState();
    int before = (int)box.shapes.size();

    box.trimAt(target, 10, 0);
    box.undo();
    check((int)box.shapes.size() == before, "Undo kırpma öncesi şekil sayısını geri getirmeli");
}

// ── Kırpma sonrası uç birleşmesi ────────────────────────────────────────────
// Kullanıcının bildirdiği senaryo (2026-08-21): bir daireyi çizgiyle kesiştirip
// İKİSİNİN DE taşan kısmını kırpınca ortaya çıkan yay ile çizgi parçası uç uca
// değiyor ama daire merkezinden taşınınca çizgi ARKADA KALIYORDU — çünkü kırpma
// tüm kısıtlamaları siliyor, yenisini eklemiyordu.
static void test_trim_joins_cut_ends_of_two_shapes() {
    printf("test_trim_joins_cut_ends_of_two_shapes\n");
    ShapeBox box;
    auto* ring = box.create_ring(0, 0, 50, 2.0f, 64, 1, 1, 1);
    auto* line = box.create_line(-100, 20, 100, 20, 2.0f, 1, 1, 1);
    // Kiriş y=20'de: kesişimler x = ±sqrt(50² - 20²) = ±45.826
    const float xi = std::sqrt(50.0f * 50.0f - 20.0f * 20.0f);

    // 1) Çizginin SOL taşan kısmını kırp → sol uç (-xi, 20)'ye çekilir
    check(box.trimAt(line, -80, 20), "Çizginin sol taşan kısmı kırpılmalı");
    check(box.coincidentGroups.empty(),
          "Dairenin orada bir UCU yok (tam daire) — henüz birleşme olmamalı");

    // 2) Daireyi kirişin ÜSTÜNDE kalan kısmından kırp → Ring, yay'a dönüşür ve
    //    yayın uçları tam da kesişim noktalarında oluşur
    check(box.trimAt(ring, 0, 50), "Dairenin üst kısmı kırpılmalı");

    // Kırpılmış çizgiyi ve yayı bul
    Line* seg = nullptr; Arc* arc = nullptr;
    for (auto* sh : box.shapes) {
        if (auto* l = dynamic_cast<Line*>(sh)) seg = l;
        if (auto* a = dynamic_cast<Arc*>(sh))  arc = a;
    }
    check(seg != nullptr, "Kırpılmış çizgi parçası var olmalı");
    check(arc != nullptr, "Ring kırpılınca Arc'a dönüşmeli");
    if (!seg || !arc) return;

    check(!box.coincidentGroups.empty(),
          "Uç uca değen kesim uçları ÇAKIŞIK yapılmalı (asıl regresyon)");

    // Asıl davranış testi: yayı taşı, çizgi ucu ONU TAKİP ETMELİ
    float ex = seg->x1, ey = seg->y1;                 // çizginin yaya değen ucu
    check(std::fabs(ex - (-xi)) < 0.5f, "Çizginin sol ucu kesişim noktasında olmalı");
    // Yayı merkezinden taşı (kullanıcının yaptığı: "daireyi merkezinden tutup taşıdım")
    arc->updateFromGrip(CENTER_POINT_ARC, arc->getCenterX() + 30.0f,
                        arc->getCenterY() + 10.0f, 0, 0);
    box.enforceConstraints(arc, CENTER_POINT_ARC);
    check(!(approx(seg->x1, ex) && approx(seg->y1, ey)),
          "Yay taşınınca çizginin bağlı ucu da HAREKET ETMELİ");
    // ...ve sadece hareket etmiş olması yetmez: hâlâ yayın ucuna YAPIŞIK olmalı
    float d1 = std::hypot(seg->x1 - arc->body->getStartX(), seg->y1 - arc->body->getStartY());
    float d2 = std::hypot(seg->x1 - arc->body->getEndX(),   seg->y1 - arc->body->getEndY());
    check(std::fmin(d1, d2) < 0.5f,
          "Taşımadan sonra çizginin ucu yayın ucuyla ÇAKIŞIK kalmalı");
}

// Ters sırada kırpmak da aynı sonucu vermeli (önce daire, sonra çizgi).
static void test_trim_joins_cut_ends_reverse_order() {
    printf("test_trim_joins_cut_ends_reverse_order\n");
    ShapeBox box;
    auto* ring = box.create_ring(0, 0, 50, 2.0f, 64, 1, 1, 1);
    auto* line = box.create_line(-100, 20, 100, 20, 2.0f, 1, 1, 1);

    check(box.trimAt(ring, 0, 50), "Önce dairenin üstü kırpılmalı");
    check(box.trimAt(line, -80, 20), "Sonra çizginin solu kırpılmalı");
    check(!box.coincidentGroups.empty(),
          "Kırpma sırası ne olursa olsun uçlar çakışık yapılmalı");
}

// Yanlış pozitif olmamalı: ortada başka bir şeklin UCU yoksa çakışıklık kurulmaz.
static void test_trim_does_not_join_without_endpoint() {
    printf("test_trim_does_not_join_without_endpoint\n");
    ShapeBox box;
    auto* target = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    // Kesici çizgi hedefin ORTASINDAN geçiyor — kesim noktasında UCU YOK
    box.create_line(50, -50, 50, 50, 2.0f, 1, 1, 1);

    check(box.trimAt(target, 10, 0), "Kırpma yapılmalı");
    check(box.coincidentGroups.empty(),
          "Kesim noktasında başka şeklin UCU yoksa çakışıklık kurulmamalı");
}

// Kırpmanın DOKUNMADIĞI uç yeni bir bağ kazanmamalı (kullanıcının istemediği
// kısıtlama sessizce eklenmesin).
static void test_trim_does_not_join_untouched_end() {
    printf("test_trim_does_not_join_untouched_end\n");
    ShapeBox box;
    // A'nın sağ ucu ile B'nin sol ucu (100,0)'da değiyor ama kısıtlanmamış
    auto* a = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    box.create_line(100, 0, 100, 100, 2.0f, 1, 1, 1);
    // A'yı ortasından kesen üçüncü bir çizgi
    box.create_line(50, -50, 50, 50, 2.0f, 1, 1, 1);

    check(box.trimAt(a, 10, 0), "A'nın sol kısmı kırpılmalı");
    check(box.coincidentGroups.empty(),
          "Kırpmanın dokunmadığı uç (100,0) kendiliğinden bağlanmamalı");
}

// ── Kullanıcının bildirdiği silinme hatası (2026-08-21) ─────────────────────
// Sıra: (1) dairenin çizgi üstünde kalan parçasını kırp, (2) çizginin sağ taşanını
// kırp, (3) çizginin sol taşanını kırp → çizgi TAMAMEN siliniyordu.
// Kök neden isPointOnArc'ta: nokta tam yayın BAŞLANGIÇ açısındayken float
// yuvarlaması farkı kıl payı negatif yapıyor, wrap360 onu 0 yerine ~360'a taşıyıp
// noktayı yayın dışında sayıyordu. Böylece iki kesişimden yalnızca BİRİ bulunuyor;
// 3. adımda o tek kesişim çizginin kendi ucuna denk geldiği için (uçtaki temas
// bölmez) "kesici sınır yok" sanılıp şeklin tamamı siliniyordu.
// Eğik kiriş şart: eksene paralel durumlarda yuvarlama tesadüfen doğru tarafa düşüp
// hatayı gizliyordu (bu yüzden ilk elle seçilen senaryo hatayı göstermemişti).
static void test_trim_three_step_does_not_delete_line() {
    printf("test_trim_three_step_does_not_delete_line\n");
    const float cx = 0, cy = 0, rad = 50, chordOff = 20, angleDeg = 123;
    ShapeBox box;
    auto* ring = box.create_ring(cx, cy, rad, 2.0f, 64, 1, 1, 1);
    const float a = angleDeg * (float)M_PI / 180.0f;
    const float ux = std::cos(a), uy = std::sin(a), nx = -uy, ny = ux;
    const float mx = cx + nx * chordOff, my = cy + ny * chordOff, half = rad * 2.0f;
    auto* line = box.create_line(mx - ux*half, my - uy*half, mx + ux*half, my + uy*half, 2.0f, 1,1,1);

    check(box.trimAt(ring, cx + nx*rad, cy + ny*rad), "1) dairenin üst parçası kırpılmalı");
    Line* l = nullptr;
    for (auto* sh : box.shapes) if (auto* q = dynamic_cast<Line*>(sh)) l = q;
    check(l != nullptr, "Çizgi 1. adımdan sonra durmalı");
    if (!l) return;

    check(box.trimAt(l, mx + ux*rad*1.6f, my + uy*rad*1.6f), "2) çizginin sağ taşanı kırpılmalı");
    l = nullptr;
    for (auto* sh : box.shapes) if (auto* q = dynamic_cast<Line*>(sh)) l = q;
    check(l != nullptr, "Çizgi 2. adımdan sonra durmalı");
    if (!l) return;

    box.trimAt(l, mx - ux*rad*1.6f, my - uy*rad*1.6f);
    l = nullptr;
    for (auto* sh : box.shapes) if (auto* q = dynamic_cast<Line*>(sh)) l = q;
    check(l != nullptr, "3) SOL taşan kırpılınca çizgi TAMAMEN SİLİNMEMELİ (asıl regresyon)");
    if (!l) return;
    // Kalan parça kirişin daire İÇİNDEKİ kısmı olmalı: iki ucu da çember üzerinde
    float d1 = std::hypot(l->x1 - cx, l->y1 - cy), d2 = std::hypot(l->x2 - cx, l->y2 - cy);
    check(std::fabs(d1 - rad) < 0.5f && std::fabs(d2 - rad) < 0.5f,
          "Kalan çizgi parçasının iki ucu da çember üzerinde olmalı");
}

// ── Kırpma mevcut çakışıklıkları KORUMALI ───────────────────────────────────
// Üç çizgi uç uca bağlıyken ortadakini kırpınca, kırpmanın DOKUNMADIĞI uçtaki
// bağ da kopuyordu (removeConstraintsFor hepsini siliyor, hiçbiri geri gelmiyordu).
static void test_trim_preserves_untouched_end_coincidence() {
    printf("test_trim_preserves_untouched_end_coincidence\n");
    ShapeBox box;
    auto* mid   = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* right = box.create_line(100, 0, 100, 80, 2.0f, 1, 1, 1);
    box.addCoincident(mid, END_POINT, right, START_POINT);
    check(box.coincidentGroups.size() == 1, "Başlangıçta bir çakışıklık olmalı");
    // mid'i ortasından kesen çizgi
    box.create_line(50, -50, 50, 50, 2.0f, 1, 1, 1);

    check(box.trimAt(mid, 10, 0), "mid'in SOL kısmı kırpılmalı");
    Line* seg = nullptr;
    for (auto* sh : box.shapes) {
        auto* l = dynamic_cast<Line*>(sh);
        if (l && l != right && std::fabs(l->y1) < 0.1f && std::fabs(l->y2) < 0.1f) seg = l;
    }
    check(seg != nullptr, "Kırpılmış orta parça var olmalı");
    if (!seg) return;
    check(!box.coincidentGroups.empty(),
          "Kırpmanın dokunmadığı uçtaki çakışıklık KORUNMALI (asıl regresyon)");

    // Davranış testi: right'ı taşı, seg'in ucu takip etmeli
    right->updateFromGrip(BODY_LINE, 140, 40, 0, 0);
    box.enforceConstraints(right, BODY_LINE);
    check(approx(seg->x2, right->x1, 0.5) && approx(seg->y2, right->y1, 0.5),
          "Kırpma sonrası da uçlar birlikte hareket etmeli");
}

// Eksene sabitlenmiş (pin'li) bir uç kırpmadan sonra da pinli kalmalı.
static void test_trim_preserves_axis_pin_on_untouched_end() {
    printf("test_trim_preserves_axis_pin_on_untouched_end\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    box.addCoincidentToAxis(CMC_AXIS_X, l, START_POINT);
    check(box.gripPinCategory(l, START_POINT) == CMC_AXIS_X, "Başlangıçta pin olmalı");
    box.create_line(50, -50, 50, 50, 2.0f, 1, 1, 1);

    // SAĞ kısmı kırp → sol uç (pinli olan) dokunulmadan kalır
    check(box.trimAt(l, 80, 0), "Sağ kısım kırpılmalı");
    Line* seg = nullptr;
    for (auto* sh : box.shapes) {
        auto* q = dynamic_cast<Line*>(sh);
        if (q && std::fabs(q->y1) < 0.1f && std::fabs(q->y2) < 0.1f) seg = q;
    }
    check(seg != nullptr, "Kırpılmış parça var olmalı");
    if (!seg) return;
    check(box.gripPinCategory(seg, START_POINT) == CMC_AXIS_X,
          "Dokunulmamış uçtaki eksen pini kırpmadan sonra da KORUNMALI");
}

// ── Birbirini kesen iki daire: kırp, sonra taşı ─────────────────────────────
// Kullanıcının bildirdiği hata (2026-08-21): iki daireyi kesiştirip kesişen
// kısımları kırpınca uçlar çakışık yapılıyordu ama yaylardan biri taşınınca
// "Kısıtlamalar birbiriyle çelişiyor" uyarısı çıkıp diğer yay takip etmiyordu.
// Kök neden: readGripXY yay uçlarını çözücüde SABİT (donmuş) kabul ediyordu, yani
// yay-ucu ↔ yay-ucu çakışıklığı "sabit = sabit" kalıntısına dönüşüp asla
// sağlanamıyordu. Artık uç = merkez + r·(cos θ, sin θ) olarak ifade ediliyor.
static void setupTwoTrimmedCircles(ShapeBox& box, Arc*& a1, Arc*& a2) {
    auto* A = box.create_ring(0, 0, 50, 2.0f, 64, 1, 1, 1);
    auto* B = box.create_ring(60, 0, 50, 2.0f, 64, 1, 1, 1);   // kesişimler (30, ±40)
    box.trimAt(A, 50, 0);    // A'nın B içinde kalan (sağ) kısmı
    Ring* rb = nullptr;
    for (auto* s : box.shapes) if (auto* q = dynamic_cast<Ring*>(s)) rb = q;
    if (rb) box.trimAt(rb, 10, 0);  // B'nin A içinde kalan (sol) kısmı
    a1 = a2 = nullptr;
    for (auto* s : box.shapes) {
        auto* q = dynamic_cast<Arc*>(s);
        if (!q) continue;
        if (!a1) a1 = q; else a2 = q;
    }
}

static void test_two_trimmed_circles_move_together() {
    printf("test_two_trimmed_circles_move_together\n");
    ShapeBox box; Arc *a1 = nullptr, *a2 = nullptr;
    setupTwoTrimmedCircles(box, a1, a2);
    check(a1 && a2, "İki daire de yaya dönüşmeli");
    if (!a1 || !a2) return;
    check(box.coincidentGroups.size() == 2,
          "İki kesişim noktasının İKİSİ de çakışık yapılmalı");

    const float r1 = a1->getRadius(), r2 = a2->getRadius();
    const float c2x = a2->getCenterX(), c2y = a2->getCenterY();

    a1->updateFromGrip(CENTER_POINT_ARC, a1->getCenterX() + 20, a1->getCenterY() + 15, 0, 0);
    bool ok = box.enforceConstraintsStrict(a1, CENTER_POINT_ARC);
    check(ok, "Taşıma ÇELİŞKİ uyarısı vermemeli (asıl regresyon)");
    check(box.consumeConstraintWarning().empty(), "Uyarı mesajı üretilmemeli");

    check(approx(a2->getCenterX(), c2x + 20, 0.5) && approx(a2->getCenterY(), c2y + 15, 0.5),
          "Diğer yay AYNI ötelemeyle takip etmeli");
    check(approx(a1->getRadius(), r1, 0.5), "Sürüklenen yay DEFORME OLMAMALI (yarıçap sabit)");
    check(approx(a2->getRadius(), r2, 0.5), "Takip eden yayın da yarıçapı korunmalı");
}

// Uçlar taşımadan SONRA da çakışık kalmalı (sadece merkez değil, geometri de doğru).
static void test_two_trimmed_circles_stay_joined() {
    printf("test_two_trimmed_circles_stay_joined\n");
    ShapeBox box; Arc *a1 = nullptr, *a2 = nullptr;
    setupTwoTrimmedCircles(box, a1, a2);
    if (!a1 || !a2) { check(false, "kurulum"); return; }

    a1->updateFromGrip(CENTER_POINT_ARC, a1->getCenterX() - 35, a1->getCenterY() + 22, 0, 0);
    box.enforceConstraintsStrict(a1, CENTER_POINT_ARC);

    // a1'in her ucu, a2'nin uçlarından BİRİYLE çakışık olmalı
    for (ShapeType gt : { START_POINT, END_POINT }) {
        double ax, ay; box.getGripPosition(a1, gt, ax, ay);
        double sx, sy, ex, ey;
        box.getGripPosition(a2, START_POINT, sx, sy);
        box.getGripPosition(a2, END_POINT,   ex, ey);
        double d = std::fmin(std::hypot(ax - sx, ay - sy), std::hypot(ax - ex, ay - ey));
        check(d < 0.5, "Taşımadan sonra yay uçları çakışık KALMALI");
    }
}

// Ters yönde de çalışmalı: diğer yayı sürüklemek ilkini götürmeli.
static void test_two_trimmed_circles_move_together_reverse() {
    printf("test_two_trimmed_circles_move_together_reverse\n");
    ShapeBox box; Arc *a1 = nullptr, *a2 = nullptr;
    setupTwoTrimmedCircles(box, a1, a2);
    if (!a1 || !a2) { check(false, "kurulum"); return; }
    const float c1x = a1->getCenterX(), c1y = a1->getCenterY();

    a2->updateFromGrip(CENTER_POINT_ARC, a2->getCenterX() + 12, a2->getCenterY() - 18, 0, 0);
    check(box.enforceConstraintsStrict(a2, CENTER_POINT_ARC), "Ters yönde de çelişki olmamalı");
    check(approx(a1->getCenterX(), c1x + 12, 0.5) && approx(a1->getCenterY(), c1y - 18, 0.5),
          "İlk yay da AYNI ötelemeyle takip etmeli");
}

// ── Uzat (Extend) ───────────────────────────────────────────────────────────
// Trim'in tersi: dokunuşa en yakın uç, o yönde karşılaşılan İLK sınıra kadar uzar.
static void test_extend_line_end() {
    printf("test_extend_line_end\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    box.create_line(120, -50, 120, 50, 2.0f, 1, 1, 1);   // sınır

    check(box.extendAt(l, 45, 0), "Bitiş ucuna yakın dokunuş uzatmalı");
    check(approx(l->x2, 120.0) && approx(l->y2, 0.0), "Bitiş ucu sınıra kadar uzamalı");
    check(approx(l->x1, 0.0) && approx(l->y1, 0.0), "Diğer uç YERİNDE kalmalı");
}

static void test_extend_line_start() {
    printf("test_extend_line_start\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    box.create_line(-70, -50, -70, 50, 2.0f, 1, 1, 1);

    check(box.extendAt(l, 5, 0), "Başlangıç ucuna yakın dokunuş uzatmalı");
    check(approx(l->x1, -70.0) && approx(l->y1, 0.0), "Başlangıç ucu sınıra kadar uzamalı");
    check(approx(l->x2, 50.0), "Diğer uç YERİNDE kalmalı");
}

// Birden fazla sınır varsa EN YAKINI seçilmeli (arkadaki değil).
static void test_extend_stops_at_nearest_boundary() {
    printf("test_extend_stops_at_nearest_boundary\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    box.create_line(200, -50, 200, 50, 2.0f, 1, 1, 1);   // uzak sınır
    box.create_line(90,  -50, 90,  50, 2.0f, 1, 1, 1);   // YAKIN sınır

    check(box.extendAt(l, 50, 0), "Uzatma yapılmalı");
    check(approx(l->x2, 90.0), "En YAKIN sınırda durmalı, uzaktakine gitmemeli");
}

// Uzatma yönünde sınır yoksa hiçbir şey yapılmamalı (şekil bozulmamalı).
static void test_extend_without_boundary_does_nothing() {
    printf("test_extend_without_boundary_does_nothing\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    box.create_line(-70, -50, -70, 50, 2.0f, 1, 1, 1);   // yalnızca GERİDE sınır var

    check(!box.extendAt(l, 50, 0), "İleride sınır yokken uzatma başarısız olmalı");
    check(approx(l->x2, 50.0) && approx(l->y2, 0.0), "Şekil değişmemeli");
    check(!box.consumeConstraintWarning().empty(), "Kullanıcıya açıklayıcı mesaj verilmeli");
}

// Yay: uzatma süpürme açısını büyütür, merkez ve yarıçap DEĞİŞMEZ.
static void test_extend_arc_end() {
    printf("test_extend_arc_end\n");
    ShapeBox box;
    const float r = 50;
    auto* a = box.create_arc(0, 0, r, 0, 0, r, 2.0f, 1, 1, 1);   // 0° → 90°
    box.create_line(-r, -80, -r, 80, 2.0f, 1, 1, 1);             // 180°'de sınır
    const float sweep0 = a->body->getSweepAngle();

    check(box.extendAt(a, 0, r), "Bitiş ucundan uzatılmalı");
    check(a->body->getSweepAngle() > sweep0 + 0.1f, "Süpürme açısı BÜYÜMELİ");
    check(approx(a->getRadius(), r, 0.5), "Yarıçap değişmemeli");
    check(approx(a->getCenterX(), 0.0, 0.5) && approx(a->getCenterY(), 0.0, 0.5),
          "Merkez değişmemeli");
    check(approx(a->body->getEndX(), -r, 0.5) && approx(a->body->getEndY(), 0.0, 0.5),
          "Bitiş 180°'deki sınıra gelmeli");
}

// Kapalı eğrinin ucu yok: Ring uzatılamaz.
static void test_extend_ring_rejected() {
    printf("test_extend_ring_rejected\n");
    ShapeBox box;
    auto* ring = box.create_ring(0, 0, 50, 2.0f, 32, 1, 1, 1);
    box.create_line(-200, 0, 200, 0, 2.0f, 1, 1, 1);
    check(!box.extendAt(ring, 50, 0), "Tam daire uzatılamamalı");
}

// Uzatılan uç bir sınır şeklin UCUNA denk gelirse çakışık yapılmalı (köşe kaynağı).
static void test_extend_joins_when_landing_on_endpoint() {
    printf("test_extend_joins_when_landing_on_endpoint\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    auto* b = box.create_line(120, 0, 120, 90, 2.0f, 1, 1, 1); // UCU (120,0) tam yolda

    check(box.extendAt(l, 50, 0), "Uzatma yapılmalı");
    check(approx(l->x2, 120.0), "Sınıra ulaşmalı");
    check(!box.coincidentGroups.empty(), "Sınırın UCUNA denk gelince çakışık yapılmalı");

    b->updateFromGrip(BODY_LINE, 160, 30, 0, 0);
    box.enforceConstraints(b, BODY_LINE);
    check(approx(l->x2, b->x1, 0.5) && approx(l->y2, b->y1, 0.5),
          "Kaynaklanan uçlar birlikte hareket etmeli");
}

// Uzatma YÖNLE ilgili kısıtlamaları KORUMALI, uzunluğu kaldırmalı.
static void test_extend_keeps_direction_constraints() {
    printf("test_extend_keeps_direction_constraints\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 50, 3, 2.0f, 1, 1, 1);
    box.create_line(120, -50, 120, 50, 2.0f, 1, 1, 1);
    check(box.addHorizontal(l), "Yatay kısıtlaması eklenmeli");
    check(box.addLength(l, 50.0f), "Uzunluk kısıtlaması eklenmeli");
    check(box.geometricConstraints.size() == 2, "İki kısıtlama olmalı");

    check(box.extendAt(l, 50, 0), "Uzatma yapılmalı");
    check(box.hasGeometricConstraint(l, GC_HORIZONTAL), "Yatay kısıtlaması KORUNMALI");
    check(!box.hasGeometricConstraint(l, GC_LENGTH), "Uzunluk kısıtlaması KALKMALI");
    check(approx(l->y1, l->y2), "Yataylık hâlâ geçerli olmalı");
    check(approx(l->x2, 120.0), "Uzatma gerçekleşmiş olmalı");
}

// Uzatılmayan uçtaki çakışıklık KORUNMALI (Trim'in aksine şekil silinmiyor).
static void test_extend_preserves_other_end_coincidence() {
    printf("test_extend_preserves_other_end_coincidence\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    auto* other = box.create_line(0, 0, 0, 60, 2.0f, 1, 1, 1);
    box.addCoincident(l, START_POINT, other, START_POINT);
    box.create_line(120, -50, 120, 50, 2.0f, 1, 1, 1);
    check(box.coincidentGroups.size() == 1, "Başlangıçta bir çakışıklık olmalı");

    check(box.extendAt(l, 50, 0), "Bitiş ucu uzatılmalı");
    check(box.coincidentGroups.size() >= 1, "Diğer uçtaki çakışıklık KORUNMALI");
    other->updateFromGrip(BODY_LINE, 25, 25, 0, 0);
    box.enforceConstraints(other, BODY_LINE);
    check(approx(l->x1, other->x1, 0.5) && approx(l->y1, other->y1, 0.5),
          "Uzatmadan sonra da o uç birlikte hareket etmeli");
}

static void test_extend_undo_restores() {
    printf("test_extend_undo_restores\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    box.create_line(120, -50, 120, 50, 2.0f, 1, 1, 1);
    box.pushState();

    box.extendAt(l, 50, 0);
    box.undo();
    Line* after = nullptr;
    for (auto* sh : box.shapes) {
        auto* q = dynamic_cast<Line*>(sh);
        if (q && std::fabs(q->y1) < 0.1f && std::fabs(q->y2) < 0.1f) after = q;
    }
    check(after != nullptr, "Çizgi undo sonrası var olmalı");
    if (after) check(approx(after->x2, 50.0), "Undo uzatma öncesi uzunluğu geri getirmeli");
}

// ── Nokta şekil üzerinde (GC_POINT_ON_SHAPE) ────────────────────────────────
// Kullanıcının sorusu (2026-08-21): "bir çizgiyi diğer çizgiye kadar uzattığımızda
// birleştikleri nokta çakışık mı oluyor?" Cevap eskiden HAYIR'dı — uzatılan uç
// sınırın ORTASINA denk geldiğinde orada bağlanacak bir grip olmadığı için hiçbir
// kısıtlama kurulmuyordu ve şekil taşınınca uç kopuyordu.
static void test_extend_creates_point_on_shape() {
    printf("test_extend_creates_point_on_shape\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    auto* boundary = box.create_line(120, -50, 120, 50, 2.0f, 1, 1, 1);

    check(box.extendAt(l, 50, 0), "Uzatma yapılmalı");
    bool found = false;
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_POINT_ON_SHAPE && gc.shape == l &&
            gc.gripA == END_POINT && gc.shapeB == boundary) found = true;
    check(found, "Uzatılan uç sınıra 'nokta şekil üzerinde' ile bağlanmalı");
}

// Asıl davranış: sınır taşınınca uzatılan uç ONU TAKİP etmeli (kopmamalı).
static void test_extended_end_follows_boundary() {
    printf("test_extended_end_follows_boundary\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    auto* boundary = box.create_line(120, -50, 120, 50, 2.0f, 1, 1, 1);
    box.extendAt(l, 50, 0);
    check(approx(l->x2, 120.0), "Önce sınıra uzamış olmalı");

    // Sınırı 40 birim sağa taşı
    boundary->updateFromGrip(BODY_LINE, 160, 0, 0, 0);
    box.enforceConstraints(boundary, BODY_LINE);
    check(approx(l->x2, 160.0, 1.0),
          "Sınır taşınınca uzatılan uç ONU TAKİP etmeli (asıl regresyon)");
    check(approx(l->x1, 0.0, 0.5) && approx(l->y1, 0.0, 0.5), "Diğer uç yerinde kalmalı");
}

// Uzatılan uç sınırın UCUNA denk gelirse ÇAKIŞIK kurulur, point-on-shape DEĞİL
// (ikisi birden over-constrain olurdu).
static void test_extend_prefers_coincidence_over_point_on_shape() {
    printf("test_extend_prefers_coincidence_over_point_on_shape\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    box.create_line(120, 0, 120, 90, 2.0f, 1, 1, 1);   // UCU tam yolda

    check(box.extendAt(l, 50, 0), "Uzatma yapılmalı");
    check(!box.coincidentGroups.empty(), "Uca denk geldiği için ÇAKIŞIK kurulmalı");
    for (const auto& gc : box.geometricConstraints)
        check(gc.type != GC_POINT_ON_SHAPE,
              "Çakışıklık kurulduysa ayrıca point-on-shape EKLENMEMELİ");
}

// Daireye uzatma: uç dairenin ÇEMBERİ üzerinde kalmalı, daire taşınınca takip etmeli.
static void test_extend_to_circle_point_on_shape() {
    printf("test_extend_to_circle_point_on_shape\n");
    ShapeBox box;
    auto* l = box.create_line(-200, 0, -150, 0, 2.0f, 1, 1, 1);
    auto* ring = box.create_ring(0, 0, 50, 2.0f, 64, 1, 1, 1);   // (-50,0)'da kesişir

    check(box.extendAt(l, -150, 0), "Daireye kadar uzamalı");
    check(approx(l->x2, -50.0, 0.5), "Çemberin yakın tarafında durmalı");
    bool found = false;
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_POINT_ON_SHAPE && gc.shapeB == ring) found = true;
    check(found, "Daireye 'nokta şekil üzerinde' ile bağlanmalı");

    ring->updateFromGrip(CENTER_POINT_RING, 30, 0, 0, 0);
    box.enforceConstraints(ring, CENTER_POINT_RING);
    check(approx(std::hypot(l->x2 - ring->x, l->y2 - ring->y), ring->radius, 1.0),
          "Daire taşınınca uç çember ÜZERİNDE kalmalı");
}

// Köşeyi AŞAN çizgiler: fazlalık kırpılmalı (dokunulan taraflar kalır).
static void test_fillet_trims_crossing_lines() {
    printf("test_fillet_trims_crossing_lines\n");
    ShapeBox box;
    // İkisi de (0,0)'ı AŞIYOR
    auto* h = box.create_line(-40, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, -40, 0, 100, 2.0f, 1, 1, 1);
    check(box.filletAt(h, 50, 0, v, 0, 50, 10.0f), "Kesişen çizgilerde de çalışmalı");
    check(approx(h->x1, 10.0, 0.1), "Yatayın taşan (negatif) kısmı kırpılmalı");
    check(approx(v->y1, 10.0, 0.1), "Dikeyin taşan kısmı kırpılmalı");
}

// Köşeye ULAŞMAYAN çizgiler: uzatılmalı.
static void test_fillet_extends_short_lines() {
    printf("test_fillet_extends_short_lines\n");
    ShapeBox box;
    auto* h = box.create_line(40, 0, 100, 0, 2.0f, 1, 1, 1);   // (0,0)'a ulaşmıyor
    auto* v = box.create_line(0, 40, 0, 100, 2.0f, 1, 1, 1);
    check(box.filletAt(h, 70, 0, v, 0, 70, 10.0f), "Kısa çizgilerde uzatarak çalışmalı");
    check(approx(h->x1, 10.0, 0.1), "Yatay çizgi teğet noktasına UZAMALI");
    check(approx(v->y1, 10.0, 0.1), "Dikey çizgi teğet noktasına UZAMALI");
}

// Köşeyi AŞAN çizgiler: fazlalık kırpılmalı (dokunulan taraflar kalır).
static void test_chamfer_trims_crossing_lines() {
    printf("test_chamfer_trims_crossing_lines\n");
    ShapeBox box;
    auto* h = box.create_line(-40, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, -40, 0, 100, 2.0f, 1, 1, 1);
    check(box.chamferAt(h, 50, 0, v, 0, 50, 10.0f), "Kesişen çizgilerde de çalışmalı");
    check(approx(h->x1, 10.0, 0.1), "Yatayın taşan (negatif) kısmı kırpılmalı");
    check(approx(v->y1, 10.0, 0.1), "Dikeyin taşan kısmı kırpılmalı");
}

// Köşeye ULAŞMAYAN çizgiler: uzatılmalı.
static void test_chamfer_extends_short_lines() {
    printf("test_chamfer_extends_short_lines\n");
    ShapeBox box;
    auto* h = box.create_line(40, 0, 100, 0, 2.0f, 1, 1, 1);   // (0,0)'a ulaşmıyor
    auto* v = box.create_line(0, 40, 0, 100, 2.0f, 1, 1, 1);
    check(box.chamferAt(h, 70, 0, v, 0, 70, 10.0f), "Kısa çizgilerde uzatarak çalışmalı");
    check(approx(h->x1, 10.0, 0.1), "Yatay çizgi kesme noktasına UZAMALI");
    check(approx(v->y1, 10.0, 0.1), "Dikey çizgi kesme noktasına UZAMALI");
}

// Kırp, kopyalama araçlarının (Öteleme/Aynala/Dizi/Döndür/Ölçekle) ürettiği
// bağımsız kopyalar üzerinde de sıradan bir çizgi gibi çalışmalı.
static void test_trim_works_on_offset_copy() {
    printf("test_trim_works_on_offset_copy\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    box.offsetAt(h, 50, 5, 10.0f);
    Line* offsetCopy = dynamic_cast<Line*>(box.shapes.back());
    if (!offsetCopy) { check(false, "kopya yok"); return; }
    check(approx(offsetCopy->y1, 10.0, 0.1), "Ötelenmiş kopya y=10'da olmalı (repro varsayımı)");
    // Not: TrimTool kesişimlerini Geometry::intersect ile ANLIK hesaplar, kayıtlı
    // IntersectionRecord'a bağlı değil — addIntersection() burada GEREKMİYOR (ve
    // eklerse removeIntersectionsOf(target) o kaydı da silip sayaç beklentisini bozar).
    auto* crosser = box.create_line(30, -5, 30, 25, 2.0f, 1, 1, 1); // ötelenmiş kopyayı x=30'da kessin
    int before = (int)box.shapes.size();
    // DİKKAT: trimAt hedefi SİLER ve yerine kalan parçaları YENİ şekil olarak yaratır
    // (TrimTool.cpp "4. Hedefi kaldır" / "5. Kalan parçaları ... oluştur"). Yani
    // `offsetCopy` çağrıdan sonra SARKAN bir pointer'dır — okunursa ASan
    // heap-use-after-free verir. Sonucu listeden yeniden bul. (Uygulamada aynı
    // sarkma GLES_Renderer'ın pendingTrim bloğundaki cancel()+nullptr'larla kapanıyor.)
    check(box.trimAt(offsetCopy, 20, 10.0f), "Ötelenmiş kopya kırpılabilmeli");
    offsetCopy = nullptr; // sarkan pointer'ı kullanılamaz yap
    check((int)box.shapes.size() == before,
          "Uç segment kırpılınca sayı DEĞİŞMEZ: hedef silinir, tek parça doğar");
    // NOT: "eski pointer artık listede yok" diye bir kontrol YAZMA. Ölçüldü: ayrılan
    // bellek hemen yeni parçaya geri veriliyor, yani yeni şekil ÇOĞU ZAMAN AYNI
    // ADRESTE doğuyor (ASan karantinası bunu gizler, normal derleme gizlemez).
    // Sarkan bir pointer değerini karşılaştırmak bu yüzden hiçbir şey kanıtlamaz.
    Line* piece = nullptr;
    for (Shape* s : box.shapes) {
        auto* l = dynamic_cast<Line*>(s);
        if (l && l != h && l != crosser && approx(l->y1, 10.0, 0.5)) { piece = l; break; }
    }
    check(piece != nullptr, "Kırpmadan geriye y=10'da bir parça kalmalı");
    if (piece) {
        check(approx(piece->x1, 30.0, 0.5), "Kalan parça kesişim noktasından (x=30) başlamalı");
        check(approx(piece->x2, 100.0, 0.5), "Kalan parçanın kırpılmayan ucu (x=100) korunmalı");
    }
}

// Uzat: Dizi ile üretilen bir kopya, kısa bırakılıp bir sınıra uzatılabilmeli.
static void test_extend_works_on_array_copy() {
    printf("test_extend_works_on_array_copy\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 40, 0, 2.0f, 1, 1, 1); // (0,0)'a ulaşmıyor bir sınırdan
    box.arrayAt(h, 0.0f, 20.0f, 2); // tek kopya, y=20'de
    // Kopya orijinalin hemen ardından gelir; sondakiler dizinin yardımcı omurgaları.
    Line* copy = dynamic_cast<Line*>(box.shapes[1]);
    if (!copy) { check(false, "kopya yok"); return; }
    auto* boundary = box.create_line(70, -10, 70, 30, 2.0f, 1, 1, 1);
    check(box.extendAt(copy, 40, 20.0f), "Dizi kopyası uzatılabilmeli");
    check(approx(copy->x2, 70.0, 0.5), "Uç sınıra (x=70) kadar uzamalı");
}

// Uzat ile birleştirilmiş (welded) iki çizginin köşesi, Fillet/Chamfer'ın
// sonsuz-doğru kesişimi hesabıyla ÇAKIŞMALI — önceden var olan bir çakışıklık
// köşe tespitini bozmamalı.
static void test_fillet_works_on_extend_welded_corner() {
    printf("test_fillet_works_on_extend_welded_corner\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 40, 0, 2.0f, 1, 1, 1);   // (0,0)'a ulaşmıyor
    auto* v = box.create_line(0, 40, 0, 100, 2.0f, 1, 1, 1); // (0,0)'a ulaşmıyor
    // h'yi v'nin ucuna (0,40) DEĞİL, v'nin kendisine doğru uzat — burada basitçe
    // ikisini de gerçek köşede (0,0) BULUŞTURACAK şekilde elle çakışık yapalım
    // (Uzat'ın "welds" davranışının sonucu: iki ucun tam köşede birleşmesi).
    h->updateFromGrip(START_POINT, 0, 0, 0, 0); h->setupGPU();
    v->updateFromGrip(START_POINT, 0, 0, 0, 0); v->setupGPU();
    box.linkCoincident(h, START_POINT, v, START_POINT);
    check(box.coincidentGroups.size() == 1, "Köşe önceden çakışık olmalı (Uzat'ın welds sonucu simülasyonu)");

    check(box.filletAt(h, 20, 0, v, 0, 70, 10.0f), "ÖNCEDEN çakışık bir köşe de yuvarlatılabilmeli");
    Arc* arc = findArc(box);
    check(arc != nullptr, "Yay oluşmalı");
    if (arc) check(approx(arc->getRadius(), 10.0, 0.1), "Yarıçap doğru olmalı");
}

// SÖZLEŞME DEĞİŞTİ (2026-09-01): Nokta-Şekil-Üzerinde HEDEFİ kırpılınca kısıtlama artık
// DÜŞMÜYOR, noktanın hâlâ ÜZERİNDE kaldığı PARÇAYA taşınıyor. (Eski davranış: hedef
// silinip yeniden yaratıldığı için kısıtlama sessizce kayboluyordu. Çökme/dangling
// zaten yoktu, asıl endişe oydu.) Nokta hiçbir parçanın üzerinde kalmıyorsa kısıtlama
// yine düşer — orası artık meşru.
static void test_point_on_shape_target_trimmed_transfers_to_surviving_piece() {
    printf("test_point_on_shape_target_trimmed_transfers_to_surviving_piece\n");
    ShapeBox box;
    auto* rail = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* p = box.create_point(50, 0, 1, 1, 1, 3.0f);
    check(box.addPointOnShape(p, BODY_POINT, rail), "Nokta-şekil-üzerinde kurulmalı");
    auto hasPOSForP = [&](ShapeBox& b) {
        for (const auto& gc : b.geometricConstraints)
            if (gc.type == GC_POINT_ON_SHAPE && gc.shape == p) return true;
        return false;
    };
    check(hasPOSForP(box), "Point-on-shape kısıtı eklenmeli (p için)");

    // rail'i kırp (bölen bir kesişim yarat). Not: trim kendi iç mantığıyla
    // (kesim ucunu kesenle çakışık/point-on-shape yapma) YENİ point-on-shape
    // kısıtları da EKLEYEBİLİR (crosser'a) — o yüzden "hiç point-on-shape yok"
    // diye değil, SPESİFİK OLARAK p'ninki diye kontrol ediyoruz.
    auto* crosser = box.create_line(30, -10, 30, 10, 2.0f, 1, 1, 1);
    check(box.trimAt(rail, 10, 0.0f), "rail kırpılabilmeli (çökme/UB OLMAMALI)");

    // Kalan parça (30,0)-(100,0); nokta (50,0) HÂLÂ onun üzerinde → kısıt TAŞINMALI.
    check(hasPOSForP(box), "Kısıtlama kalan PARÇAYA taşınmalı (eskiden sessizce düşüyordu)");
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_POINT_ON_SHAPE && gc.shape == p) {
            check(gc.shapeB != nullptr, "Hedef boş OLMAMALI");
            // NOT: `gc.shapeB != rail` DİYE KONTROL EDİLEMEZ — silinen şeklin belleği
            // hemen yeni parçaya geri veriliyor, yeni şekil ÇOĞU ZAMAN AYNI ADRESTE
            // doğuyor (bu kod tabanının belgeli tuzağı, ASan turunda ölçüldü).
            // Bunun yerine GEOMETRİ kontrol edilir.
            auto* np = dynamic_cast<Line*>(gc.shapeB);
            check(np && approx(np->x1, 30.0, 0.5) && approx(np->x2, 100.0, 0.5),
                  "Hedef, noktanın üzerinde kaldığı KALAN parça olmalı");
        }
    check(approx(p->x, 50.0, 0.01), "Nokta kendisi SAĞLAM kalmalı");
    check(crosser != nullptr, "Kesen şekil sahnede");

    // Nokta KALDIRILAN parçanın üzerindeyse kısıtlama düşmeli (taşınacak yer yok).
    ShapeBox box2;
    auto* rail2 = box2.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* p2 = box2.create_point(10, 0, 1, 1, 1, 3.0f);
    box2.addPointOnShape(p2, BODY_POINT, rail2);   box2.consumeConstraintWarning();
    box2.create_line(30, -10, 30, 10, 2.0f, 1, 1, 1);
    check(box2.trimAt(rail2, 10, 0.0f), "rail2 kırpılabilmeli");
    box2.consumeConstraintWarning();
    bool still = false;
    for (const auto& gc : box2.geometricConstraints)
        if (gc.type == GC_POINT_ON_SHAPE && gc.shape == p2) still = true;
    check(!still, "Nokta KALDIRILAN parçadaysa kısıtlama düşmeli");
}

// Belirti (7)'nin AÇIKLAMASI: uzatılan uç hedefin tam UCUNA denk gelirse
// çakışıklık kurulur (gövdesine denk gelseydi nokta-şekil-üzerinde olurdu) —
// o andan sonra uzatılan çizgiyi sürüklemek hedefin ucunu da ÇEKER, yani hedef
// kısalır/uzar. Bu bir hata DEĞİL, çakışıklığın tanımı; test bu ayrımı dondurur.
static void test_extend_to_endpoint_welds_but_to_body_slides() {
    printf("test_extend_to_endpoint_welds_but_to_body_slides\n");
    {   // Uca uzatma → çakışıklık → sürükleme hedefin ucunu taşır
        ShapeBox box;
        auto* l1 = box.create_line(0, 0, 140, 0, 2.0f, 1, 1, 1);
        box.addCoincidentToAxis(CMC_ORIGIN, l1, START_POINT);
        box.addCoincidentToAxis(CMC_AXIS_X, l1, END_POINT);
        auto* l2 = box.create_line(140, -60, 140, -20, 2.0f, 1, 1, 1);
        check(box.extendAt(l2, 140, -20), "Uzatma başarılı olmalı");
        check(box.geometricConstraints.empty(), "Uca uzatmada nokta-şekil-üzerinde KURULMAMALI");
        l2->updateFromGrip(BODY_LINE, l2->x1 - 20, l2->y1, 0, 0);
        check(box.enforceConstraintsStrict(l2, BODY_LINE), "Sürükleme çelişki vermemeli");
        check(approx(lineLen(l1), 120.0, 1.0), "Çakışık uç sürüklenince ilk çizgi KISALIR (tanım gereği)");
    }
    {   // Gövdeye uzatma → nokta-şekil-üzerinde → sürükleme hedefi bozmaz
        ShapeBox box;
        auto* l1 = box.create_line(0, 0, 140, 0, 2.0f, 1, 1, 1);
        box.addCoincidentToAxis(CMC_ORIGIN, l1, START_POINT);
        box.addCoincidentToAxis(CMC_AXIS_X, l1, END_POINT);
        auto* l2 = box.create_line(68, -60, 71, -20, 2.0f, 1, 1, 1);
        check(box.extendAt(l2, 71, -20), "Uzatma başarılı olmalı");
        check(box.hasGeometricConstraint(l2, GC_POINT_ON_SHAPE),
              "Gövdeye uzatmada nokta-şekil-üzerinde kurulmalı");
        double before = lineLen(l1);
        l2->updateFromGrip(BODY_LINE, l2->x1 + 20, l2->y1, 0, 0);
        check(box.enforceConstraintsStrict(l2, BODY_LINE), "Sürükleme çelişki vermemeli");
        check(approx(lineLen(l1), before, 0.5), "İlk çizginin boyu DEĞİŞMEMELİ");
        check(approx(l2->y2, 0.0, 0.5), "Uzatılan uç ilk çizgi üzerinde KALMALI");
    }
}

// PAH ve UZAT da türetilmiş nokta DOĞURMAZ — fillet ile aynı sebepten.
// 2026-08-31'de kullanıcı cihazda "pah yaptım, kesişim yaptım, uzatma yaptım,
// hiçbirinde içi boş nokta görmedim" dedi ve türetilmiş noktaların normale
// dönüştüğünden şüphelendi. ÖLÇÜLDÜ: dönüşüm YOK — o iki akışta türetilmiş nokta
// hiç doğmuyor. Pah köşede çakışıklık grubu kurar; uzatılan uç sınırın üstünde bir
// GRİP olur; `addIntersection`ın grip koruması ikisinde de kesişim noktası
// üretilmesini bastırır. Kullanıcının gördüğü noktalar normal grip'lerdi.
// (Kesişim aracı ise doğuruyor — cihazda halka olarak doğrulandı.)
static void test_chamfer_and_extend_produce_no_derived_points() {
    printf("test_chamfer_and_extend_produce_no_derived_points\n");
    {
        ShapeBox box;
        auto* h = box.create_line(-30, 0, 100, 0, 2.0f, 1, 1, 1);
        auto* v = box.create_line(0, -30, 0, 100, 2.0f, 1, 1, 1);
        check(box.chamferAt(h, 50, 0, v, 0, 50, 10.0f), "Pah başarılı olmalı");
        check(box.intersectionRecords.empty(), "Pah TÜRETİLMİŞ nokta doğurmamalı");
        int derived = 0;
        for (Shape* s2 : box.shapes) if (s2->isDerivedPoint) derived++;
        check(derived == 0, "Pah sonrası halka çizilen nokta OLMAMALI");
    }
    {
        ShapeBox box;
        auto* l = box.create_line(0, 0, 40, 0, 2.0f, 1, 1, 1);
        box.create_line(70, -10, 70, 30, 2.0f, 1, 1, 1); // sınır
        check(box.extendAt(l, 40, 0), "Uzatma başarılı olmalı");
        check(box.intersectionRecords.empty(), "Uzatma TÜRETİLMİŞ nokta doğurmamalı");
        int derived = 0;
        for (Shape* s2 : box.shapes) if (s2->isDerivedPoint) derived++;
        check(derived == 0, "Uzatma sonrası halka çizilen nokta OLMAMALI");
    }
}

// Aynı yol Uzat'ın kendisinde de: uzatılan uç rayda "duruyorsa" o kısıt bırakılır.
static void test_extend_releases_point_on_shape_of_the_moved_end() {
    printf("test_extend_releases_point_on_shape_of_the_moved_end\n");
    ShapeBox box;
    auto* wall = box.create_line(200, -100, 200, 100, 2.0f, 1, 1, 1);
    auto* rail = box.create_line(0, 0, 300, 0, 2.0f, 1, 1, 1);
    box.addHorizontal(rail); box.consumeConstraintWarning();
    auto* seg  = box.create_line(20, 60, 100, 0, 2.0f, 1, 1, 1);
    box.addPointOnShape(seg, END_POINT, rail); box.consumeConstraintWarning();

    auto onShape = [&](Shape* who, Shape* curve) {
        for (const auto& gc : box.geometricConstraints)
            if (gc.type == GC_POINT_ON_SHAPE && gc.shape == who && gc.shapeB == curve) return true;
        return false;
    };
    check(onShape(seg, rail), "Uç başta RAYDA");

    // Uç, doğrultusu boyunca duvara kadar uzar: (200,-75). Orası RAYIN ÜZERİNDE
    // DEĞİL — eski kısıt bırakılmazsa sahne sessizce çelişkili kalırdı.
    check(box.extendAt(seg, 100, 0), "Uç duvara kadar uzatılmalı");
    box.consumeConstraintWarning();
    check(!onShape(seg, rail), "Taşınan ucun ESKİ ray kısıtı bırakılmalı");
    check(onShape(seg, wall), "Uzatma ucu YENİ sınıra (duvara) bağlamalı");
    check(std::fabs(seg->x2 - 200.0f) < 0.5f, "Uç duvara oturmalı");
    check(box.enforceConstraintsStrict(seg, NONE), "Uzatma sonrası sahne çözülebilir kalmalı");
    box.consumeConstraintWarning();
    check(std::fabs(seg->x2 - 200.0f) < 0.5f, "Çözümden sonra da duvarda kalmalı");
}

// ═══════════════════════════════════════════════════════════════════════════
// KIRPMA ARTIK GEÇERLİ KALAN KISITLAMALARI TAŞIYOR (2026-09-01, kullanıcı bildirdi)
//
// Kullanıcı: *"İki daire ve iki çizgi çizdim. Dairelerle çizgileri birbirlerine teğet
// yaptım. Çizgilerin daire teğetinin dışında kalan kısımlarından ikisini trimledim.
// DİĞER daireye olan teğet kopmuştu."* — klasik SLOT (kayış) çizimi.
//
// Kök neden: `trimAt` hedefi HER ZAMAN silip kalan parçaları YENİ şekil olarak
// yaratıyor, `removeConstraintsFor(hedef)` de onun TÜM kısıtlamalarını götürüyordu.
// Oysa bir çizgiyi kırpmak yalnızca KISALTIR — SONSUZ DOĞRUSU değişmez (yay/daire
// kırpıldığında merkez ve yarıçap değişmez). Yani doğrultuya/çembere bağlı kısıtlamalar
// GEÇERLİ KALIR ve taşınmalıdır.
//
// Sınıflandırma (bkz. TrimTool 3.6/7c):
//   DOĞRULTU/ÇEMBER (Teğet, Yatay, Dikey, Paralel, Açı, Eş Yarıçap, Eş Merkezli,
//                    Yarıçap) → her parçaya taşınır
//   BOYUT (Uzunluk, Eş Uzunluk)                                    → asla taşınmaz
//   GRİP'e bağlı (Sabit Nokta, Mesafe, Simetri, Nokta-Şekil-Üzerinde)
//                    → yalnızca o grip'in KONUMU bir parçada korunuyorsa

// Kullanıcının sahnesi: iki daire + iki teğet çizgi, taşan uçlar kırpılıyor.
static void test_slot_trim_keeps_the_other_tangent() {
    printf("test_slot_trim_keeps_the_other_tangent\n");
    ShapeBox box;
    auto* c1 = box.create_ring(0, 0, 30, 2.0f, 64, 1, 1, 1);
    auto* c2 = box.create_ring(200, 0, 30, 2.0f, 64, 1, 1, 1);
    auto* top = box.create_line(-60, 30, 260, 30, 2.0f, 1, 1, 1);
    auto* bot = box.create_line(-60, -30, 260, -30, 2.0f, 1, 1, 1);
    check(box.addTangent(top, c1) && box.addTangent(top, c2), "Üst çizgi iki daireye teğet");
    box.consumeConstraintWarning();
    check(box.addTangent(bot, c1) && box.addTangent(bot, c2), "Alt çizgi iki daireye teğet");
    box.consumeConstraintWarning();
    box.addIntersection(top, c1); box.addIntersection(top, c2);
    box.addIntersection(bot, c1); box.addIntersection(bot, c2);
    box.pushState();

    int tan0 = 0;
    for (const auto& gc : box.geometricConstraints) if (gc.type == GC_TANGENT) tan0++;
    check(tan0 == 4, "Başta DÖRT teğetlik olmalı");

    // Üst çizginin SOL taşan kısmını kırp.
    check(box.trimAt(top, -45, 30), "Taşan uç kırpılabilmeli");
    box.consumeConstraintWarning();

    Line* kept = nullptr;
    for (Shape* s : box.shapes) {
        auto* l = dynamic_cast<Line*>(s);
        if (l && l != bot && approx(l->y1, 30.0, 0.5)) kept = l;
    }
    check(kept != nullptr, "Kalan üst parça bulunmalı");
    if (!kept) return;
    check(approx(kept->x1, 0.0, 0.5), "Taşan kısım gerçekten kırpılmış olmalı");

    // ASIL İDDİA: kalan parça HÂLÂ İKİ daireye de teğet olmalı.
    check(box.hasGeometricConstraintPair(kept, c1, GC_TANGENT),
          "Kesimin YAPILDIĞI dairenin teğeti korunmalı");
    check(box.hasGeometricConstraintPair(kept, c2, GC_TANGENT),
          "DİĞER dairenin teğeti KORUNMALI (kullanıcının bildirdiği hata buydu)");
    check(box.hasGeometricConstraintPair(bot, c1, GC_TANGENT) &&
          box.hasGeometricConstraintPair(bot, c2, GC_TANGENT),
          "Dokunulmayan alt çizginin teğetleri etkilenmemeli");

    // Ve teğetlik GERÇEKTEN çalışmalı: daireyi büyütünce çizgi ona uymalı.
    check(box.addRadius(c2, 45.0f), "İkinci daireye yarıçap verilebilmeli");
    box.consumeConstraintWarning();
    check(approx(perpDist(c2->x, c2->y, kept), c2->radius, 0.5),
          "Kalan parça büyüyen daireye HÂLÂ teğet kalmalı");
    check(approx(perpDist(c1->x, c1->y, kept), c1->radius, 0.5),
          "İlk daireye de teğet kalmalı");
}

// Sınıflandırmanın öteki yarısı: BOYUT kısıtlamaları taşınMAZ, doğrultu kısıtlamaları
// taşınır, grip'e bağlı olanlar yalnızca o uç HAYATTA kaldıysa taşınır.
static void test_trim_transfers_only_the_constraints_that_stay_valid() {
    printf("test_trim_transfers_only_the_constraints_that_stay_valid\n");
    ShapeBox box;
    auto* rail = box.create_line(0, 0, 200, 0, 2.0f, 1, 1, 1);
    auto* other = box.create_line(0, 60, 200, 60, 2.0f, 1, 1, 1);
    box.addHorizontal(rail);                          box.consumeConstraintWarning();
    box.addParallel(rail, other);                     box.consumeConstraintWarning();
    box.addLength(rail, 200.0f);                      box.consumeConstraintWarning();
    box.addFixedPoint(rail, END_POINT, 200.0f, 0.0f); box.consumeConstraintWarning();
    // Kesici: x=40'ta dikey çizgi → sol parça (0..40) kırpılacak, sağ (40..200) kalacak.
    box.create_line(40, -10, 40, 10, 2.0f, 1, 1, 1);
    box.pushState();

    check(box.trimAt(rail, 10, 0.0f), "Sol parça kırpılabilmeli");
    box.consumeConstraintWarning();
    Line* kept = nullptr;
    for (Shape* s : box.shapes) {
        auto* l = dynamic_cast<Line*>(s);
        if (l && l != other && approx(l->y1, 0.0, 0.5) && approx(l->y2, 0.0, 0.5) &&
            lineLen(l) > 100.0) kept = l;
    }
    check(kept != nullptr, "Kalan parça bulunmalı");
    if (!kept) return;

    check(box.hasGeometricConstraint(kept, GC_HORIZONTAL), "YATAY taşınmalı (doğrultu)");
    check(box.hasGeometricConstraintPair(kept, other, GC_PARALLEL), "PARALEL taşınmalı (doğrultu)");
    check(!box.hasGeometricConstraint(kept, GC_LENGTH), "UZUNLUK taşınMAMALI (parça kısaldı)");
    check(box.hasGeometricConstraint(kept, GC_FIXED_POINT),
          "HAYATTA KALAN uçtaki Sabit Nokta taşınmalı");
    check(approx(kept->x2, 200.0, 0.05) && approx(kept->y2, 0.0, 0.05),
          "Çivili uç yerinde kalmalı");
}

// Kırpılan uçtaki grip kısıtlaması taşınMAMALI — o uç artık yok.
static void test_trim_drops_constraints_of_the_removed_end() {
    printf("test_trim_drops_constraints_of_the_removed_end\n");
    ShapeBox box;
    auto* rail = box.create_line(0, 0, 200, 0, 2.0f, 1, 1, 1);
    box.addHorizontal(rail);                       box.consumeConstraintWarning();
    box.addFixedPoint(rail, START_POINT, 0, 0);    box.consumeConstraintWarning();
    box.create_line(40, -10, 40, 10, 2.0f, 1, 1, 1);
    box.pushState();

    check(box.trimAt(rail, 10, 0.0f), "SOL parça (çivinin olduğu) kırpılabilmeli");
    box.consumeConstraintWarning();
    Line* kept = nullptr;
    for (Shape* s : box.shapes) {
        auto* l = dynamic_cast<Line*>(s);
        if (l && approx(l->y1, 0.0, 0.5) && approx(l->y2, 0.0, 0.5) && lineLen(l) > 100.0) kept = l;
    }
    check(kept != nullptr, "Kalan parça bulunmalı");
    if (!kept) return;
    check(box.hasGeometricConstraint(kept, GC_HORIZONTAL), "Doğrultu kısıtı taşınmalı");
    check(!box.hasGeometricConstraint(kept, GC_FIXED_POINT),
          "KIRPILAN uçtaki çivi taşınMAMALI (o uç artık yok)");
}

// Daire kırpılınca (yaya dönüşünce) ÇEMBERE bağlı kısıtlamalar korunmalı:
// merkez ve yarıçap değişmiyor.
static void test_trimming_a_circle_keeps_its_circle_constraints() {
    printf("test_trimming_a_circle_keeps_its_circle_constraints\n");
    ShapeBox box;
    auto* ring = box.create_ring(0, 0, 50, 2.0f, 64, 1, 1, 1);
    auto* other = box.create_ring(200, 0, 50, 2.0f, 64, 1, 1, 1);
    box.addEqualRadius(ring, other);   box.consumeConstraintWarning();
    box.addRadius(ring, 50.0f);        box.consumeConstraintWarning();
    // Kesici çizgi: daireyi ikiye böler.
    box.create_line(-80, 0, 80, 0, 2.0f, 1, 1, 1);
    box.pushState();

    check(box.trimAt(ring, 0, 50), "Dairenin üst yarısı kırpılabilmeli");
    box.consumeConstraintWarning();
    Arc* kept = nullptr;
    for (Shape* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) kept = a;
    check(kept != nullptr, "Kalan yay bulunmalı");
    if (!kept) return;
    check(approx(kept->getRadius(), 50.0, 0.5), "Yarıçap korunmalı");
    check(box.hasGeometricConstraint(kept, GC_RADIUS), "YARIÇAP ölçüsü taşınmalı");
    check(box.hasGeometricConstraintPair(kept, other, GC_EQUAL_RADIUS),
          "EŞ YARIÇAP taşınmalı (çember değişmedi)");
}

static void test_flat_trimmed_slot_pins_both_centers_to_axis() {
    printf("test_flat_trimmed_slot_pins_both_centers_to_axis\n");
    ShapeBox box;
    SlotRig s = buildTrimmedSlot(box, 0.0, 30, 180);
    check(box.addCoincidentToAxis(CMC_AXIS_X, s.a1, CENTER_POINT_ARC), "1. merkez eksene gelmeli");
    check(box.addCoincidentToAxis(CMC_AXIS_X, s.a2, CENTER_POINT_ARC), "2. merkez eksene gelmeli");
    check(box.consumeConstraintWarning().empty(), "Uyarı olmamalı");
    check(approx(slotSpan(s), 180.0, 1.0), "Slot boyu korunmalı");
    check(approx(s.a1->getCenterY(), 0.0, 0.05), "1. merkez X ekseninde");
    check(approx(s.a2->getCenterY(), 0.0, 0.05), "2. merkez X ekseninde");
}

static void test_slightly_tilted_trimmed_slot_still_pins() {
    printf("test_slightly_tilted_trimmed_slot_still_pins\n");
    ShapeBox box;
    SlotRig s = buildTrimmedSlot(box, 5.0, 30, 180);
    check(box.addCoincidentToAxis(CMC_AXIS_X, s.a1, CENTER_POINT_ARC), "1. merkez eksene gelmeli");
    check(box.addCoincidentToAxis(CMC_AXIS_X, s.a2, CENTER_POINT_ARC), "2. merkez eksene gelmeli");
    check(approx(slotSpan(s), 180.0, 1.0), "Küçük eğimde slot boyu korunmalı");
}

// ► 2026-09-02: bu test EskİDEN "2. pin REDDEDİLMELİ" diyordu. Reddin sebebi bir
// mimari sınırdı — yayın çözücüde açı kanalı yoktu, dolayısıyla uçları çizgilere
// çakışık bir slot DÖNDÜRÜLEMİYORDU. Yayın başlangıç açısı dördüncü kanal olunca
// (bkz. ConstraintSolver::channelCountFor) sınır kalktı: artık hizalanmalı.
static void test_steeply_tilted_trimmed_slot_now_aligns() {
    printf("test_steeply_tilted_trimmed_slot_now_aligns\n");
    ShapeBox box;
    SlotRig s = buildTrimmedSlot(box, 45.0, 30, 180);
    check(box.addCoincidentToAxis(CMC_AXIS_X, s.a1, CENTER_POINT_ARC), "1. merkez eksene gelmeli");
    box.consumeConstraintWarning();
    check(box.addCoincidentToAxis(CMC_AXIS_X, s.a2, CENTER_POINT_ARC),
          "45 derece eğik kırpılmış slot artık HİZALANABİLMELİ");
    check(box.consumeConstraintWarning().empty(), "Uyarı çıkmamalı");
    check(approx(slotSpan(s), 180.0, 1.0), "Slot boyu korunmalı (çökmemeli)");
    check(approx(s.a1->getRadius(), 30.0, 0.5) && approx(s.a2->getRadius(), 30.0, 0.5),
          "Yarıçaplar korunmalı");
    check(std::fabs(s.a1->getCenterY()) < 0.05 && std::fabs(s.a2->getCenterY()) < 0.05,
          "Her iki merkez de GERÇEKTEN X ekseninde olmalı");
}

// EMÜLATÖRDE GÖRÜLDÜ (2026-11-06, kama kanallı mil — DIN 6885, Ø30, kanal 8 × derinlik 4):
// daire kanal içinde kırpılınca kalan BÜYÜK yayın yalnızca BAŞLANGIÇ ucu kanal kenarına
// bağlanıyordu (bitiş ucu serbest), ardından kenarların daire dışına taşan uçları
// kırpılamıyordu.
static void test_keyway_shaft_trim() {
    printf("test_keyway_shaft_trim\n");
    ShapeBox box;
    check(box.load(R"JSON({"coincident":[{"members":[{"index":1,"type":"END_POINT"},{"index":2,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":2,"type":"END_POINT"},{"index":3,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":0,"type":"CENTER_POINT_RING"}],"pin":"ORIGIN"}],"geometric":[{"index":0,"type":"radius","value":15.0},{"index":2,"type":"horizontal"},{"index":1,"type":"vertical"},{"index":3,"type":"vertical"},{"axisRef":"AXIS_Y","gripA":"START_POINT","gripB":"START_POINT","index":2,"indexB":3,"type":"symmetric"},{"index":2,"type":"length","value":8.0},{"axisRef":"AXIS_X","gripA":"START_POINT","index":2,"sideSign":1.0,"type":"distance_v","value":11.0}],"intersections":[],"shapes":[{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"radius":15.0,"segments":64,"thickness":1.0,"type":"Ring","x":0.0,"y":0.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-4.0,"x2":-4.0,"y1":15.999998092651367,"y2":11.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-4.0,"x2":4.0,"y1":11.0,"y2":11.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":4.0,"x2":4.0,"y1":11.0,"y2":15.999998092651367}]})JSON"), "Kama kanalı sahnesi yüklenmeli");
    if (box.shapes.size() != 4) return;
    Shape* ring = box.shapes[0];
    auto* left = dynamic_cast<Line*>(box.shapes[1]);
    auto* right = dynamic_cast<Line*>(box.shapes[3]);
    check(box.trimAt(ring, 0.0f, 15.0f), "Daire kanal içinde kırpılabilmeli");
    Arc* arc = nullptr;
    for (Shape* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) arc = a;
    check(arc != nullptr, "Kırpılan daire yay olmalı");
    if (!arc) return;
    auto endTied = [&](ShapeType grip, Shape* line) {
        for (const auto& gc : box.geometricConstraints)
            if (gc.type == GC_POINT_ON_SHAPE && gc.shape == arc && gc.gripA == grip && gc.shapeB == line) return true;
        int g = box.findGroupFor(arc, grip);
        if (g >= 0) for (const auto& m : box.coincidentGroups[g].members) if (m.first == line) return true;
        return false;
    };
    double sx, sy, ex, ey;
    box.getGripPosition(arc, START_POINT, sx, sy);
    box.getGripPosition(arc, END_POINT, ex, ey);
    Line* atStart = sx < 0 ? left : right;
    Line* atEnd   = ex < 0 ? left : right;
    check(endTied(START_POINT, atStart), "Yayın başlangıç ucu kanal kenarına bağlı olmalı");
    check(endTied(END_POINT, atEnd), "Yayın BİTİŞ ucu da kanal kenarına bağlı olmalı (serbest kalıyordu)");

    const double yCut = std::sqrt(15.0 * 15.0 - 4.0 * 4.0);   // 14.4568
    check(box.trimAt(left, -4.0f, 15.3f), "Sol kenarın taşan ucu kırpılabilmeli");
    check(box.trimAt(right, 4.0f, 15.3f), "Sağ kenarın taşan ucu kırpılabilmeli");
    box.consumeConstraintWarning();
    double topLeft = -1, topRight = -1;
    for (Shape* s : box.shapes) if (auto* l = dynamic_cast<Line*>(s)) {
        if (std::fabs(l->x1 - l->x2) > 1e-3) continue;               // dikey kenarlar
        const double top = std::max(l->y1, l->y2);
        (l->x1 < 0 ? topLeft : topRight) = top;
    }
    check(approx(topLeft, yCut, 1e-4) && approx(topRight, yCut, 1e-4),
          "Kenarlar yayın uçlarında bitmeli (y = 14.4568)");
    ConstraintSolver::updateFullyConstrainedFlags(&box);
    int notGreen = 0;
    for (Shape* s : box.shapes) if (!s->isFullyConstrained) notGreen++;
    check(notGreen == 0, "Kama kanallı mil TAM kısıtlı olmalı");
}

void register_trim_extend() {
    RUN(test_keyway_shaft_trim);
    RUN(test_slot_trim_produces_two_lines_and_two_arcs);
    RUN(test_trim_line_splits_in_middle);
    RUN(test_trim_line_shortens_at_end);
    RUN(test_trim_stops_at_touching_end);
    RUN(test_trim_ring_becomes_arc);
    RUN(test_trim_split_circle_keeps_single_center_dimension);
    RUN(test_extend_trim_slanted_bar);
    RUN(test_arched_plate_extend_to_circle);
    RUN(test_trim_circle_touch_on_cut_and_wrap_duplicate);
    RUN(test_intersection_centered_plate_extend);
    RUN(test_extend_endpoint_lands_exactly_on_boundary);
    RUN(test_trim_arc);
    RUN(test_trim_without_intersection_deletes_whole);
    RUN(test_trim_removes_constraints_of_target);
    RUN(test_trim_undo_restores);
    RUN(test_trim_joins_cut_ends_of_two_shapes);
    RUN(test_trim_joins_cut_ends_reverse_order);
    RUN(test_trim_does_not_join_without_endpoint);
    RUN(test_trim_does_not_join_untouched_end);
    RUN(test_trim_three_step_does_not_delete_line);
    RUN(test_trim_preserves_untouched_end_coincidence);
    RUN(test_trim_preserves_axis_pin_on_untouched_end);
    RUN(test_two_trimmed_circles_move_together);
    RUN(test_two_trimmed_circles_stay_joined);
    RUN(test_two_trimmed_circles_move_together_reverse);
    RUN(test_extend_line_end);
    RUN(test_extend_line_start);
    RUN(test_extend_stops_at_nearest_boundary);
    RUN(test_extend_without_boundary_does_nothing);
    RUN(test_extend_arc_end);
    RUN(test_extend_ring_rejected);
    RUN(test_extend_joins_when_landing_on_endpoint);
    RUN(test_extend_keeps_direction_constraints);
    RUN(test_extend_preserves_other_end_coincidence);
    RUN(test_extend_undo_restores);
    RUN(test_extend_creates_point_on_shape);
    RUN(test_extended_end_follows_boundary);
    RUN(test_extend_prefers_coincidence_over_point_on_shape);
    RUN(test_extend_to_circle_point_on_shape);
    RUN(test_fillet_trims_crossing_lines);
    RUN(test_fillet_extends_short_lines);
    RUN(test_chamfer_trims_crossing_lines);
    RUN(test_chamfer_extends_short_lines);
    RUN(test_trim_works_on_offset_copy);
    RUN(test_extend_works_on_array_copy);
    RUN(test_fillet_works_on_extend_welded_corner);
    RUN(test_point_on_shape_target_trimmed_transfers_to_surviving_piece);
    RUN(test_extend_to_endpoint_welds_but_to_body_slides);
    RUN(test_chamfer_and_extend_produce_no_derived_points);
    RUN(test_extend_releases_point_on_shape_of_the_moved_end);
    RUN(test_slot_trim_keeps_the_other_tangent);
    RUN(test_trim_transfers_only_the_constraints_that_stay_valid);
    RUN(test_trim_drops_constraints_of_the_removed_end);
    RUN(test_trimming_a_circle_keeps_its_circle_constraints);
    RUN(test_flat_trimmed_slot_pins_both_centers_to_axis);
    RUN(test_slightly_tilted_trimmed_slot_still_pins);
    RUN(test_steeply_tilted_trimmed_slot_now_aligns);
}
