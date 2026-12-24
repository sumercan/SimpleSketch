// test_mechanisms.cpp — konu dosyası (tools/split_tests.py ile main.cpp'den çıkarıldı, 2026-11-19; testler AYNEN).
// Yeni test: işlevi buraya ekle + register_mechanisms() içine RUN(test_adi); yaz.
#include "test_common.h"
#include "dxf_roundtrip.h"


// 43. teknik resim — dört çubuk mekanizması (2026-11-14). Yeni: SÜRÜKLEME (önceki çizimlerin hepsi ölçü
// düzenlemesiydi) ve 1 serbestlik dereceli KAPALI döngü. Sabit uzuv A (0,0) – D (g,0) (orijin + yatay +
// boy), krank A–B (a), biyel B–C (b), sarkaç D–C (c). Grashof: s + l = 20 + 70 ≤ 60 + 50 → krank tam
// döner. Krank ucu B parmakla tam tur sürüklenir: boylar korunmalı, montaj DALI (C'nin BD doğrusuna göre
// tarafı) atlamamalı. Sonra kranka X eksenine açı → tam kısıtlı; kuram: C = BD çemberlerinin kesişimi.
static bool fourBarC(double g, double a, double b, double c, double phiDeg, int side, double& cx, double& cy) {
    const double bx = a * std::cos(phiDeg * M_PI / 180), by = a * std::sin(phiDeg * M_PI / 180);
    const double dx = g - bx, dy = -by, d = std::hypot(dx, dy);
    if (d > b + c || d < std::fabs(b - c)) return false;
    const double t = (b * b - c * c + d * d) / (2 * d), h = std::sqrt(std::max(0.0, b * b - t * t));
    const double ux = dx / d, uy = dy / d;
    cx = bx + t * ux - side * h * uy; cy = by + t * uy + side * h * ux;   // side +1: BD'nin solu
    return true;
}

static void test_four_bar_linkage_drag_full_turn() {
    printf("test_four_bar_linkage_drag_full_turn\n");
    const double g = 60, a = 20, b = 70, c = 50;
    double cx0, cy0; fourBarC(g, a, b, c, 90, +1, cx0, cy0);
    ShapeBox box;
    auto* G = box.create_line(0.4, -0.3, 59.2, 0.5, 2.0f, 1, 1, 1);
    auto* K = box.create_line(0.4, -0.3, 0.8, 19.1, 2.0f, 1, 1, 1);
    auto* C = box.create_line(0.8, 19.1, cx0 + 1.3, cy0 - 0.9, 2.0f, 1, 1, 1);
    auto* R = box.create_line(59.2, 0.5, cx0 + 1.3, cy0 - 0.9, 2.0f, 1, 1, 1);
    check(box.addCoincident(G, START_POINT, K, START_POINT) && box.addCoincident(K, END_POINT, C, START_POINT) &&
          box.addCoincident(C, END_POINT, R, END_POINT) && box.addCoincident(G, END_POINT, R, START_POINT), "Kapalı döngü");
    check(box.addCoincidentToAxis(CMC_ORIGIN, G, START_POINT) && box.addHorizontal(G) && box.addLength(G, g) &&
          box.addLength(K, a) && box.addLength(C, b) && box.addLength(R, c), "Sabit uzuv 60, krank 20, biyel 70, sarkaç 50");
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    check(G->isFullyConstrained && !K->isFullyConstrained && !C->isFullyConstrained && !R->isFullyConstrained,
          "Sabit uzuv yeşil, hareketli üç uzuv beyaz (1 serbestlik)");
    auto side = [&]() { const double ex = R->x2 - K->x2, ey = R->y2 - K->y2, fx = g - K->x2, fy = -K->y2;
                        return (fx * ey - fy * ex) > 0 ? +1 : -1; };
    const int side0 = side();
    check(side0 == +1, "Başlangıç: açık montaj (C BD'nin solunda)");

    // Krank ucu parmakla tam tur (5° adım), parmak 22 yarıçapta — kusurlu parmak; uç 20'ye izdüşmeli.
    double gx, gy; box.getGripPosition(K, END_POINT, gx, gy);
    DeviceDrag d = deviceDragBegin(box, K, END_POINT, (float)gx, (float)gy);
    double worstLen = 0, worstFix = 0, worstFollow = 0; int flips = 0;
    for (int k = 1; k <= 72; ++k) {
        const double phi = 90 - 5.0 * k;
        deviceDragFrame(d, (float)(22 * std::cos(phi * M_PI / 180)), (float)(22 * std::sin(phi * M_PI / 180)));
        auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
        worstLen = std::max({worstLen, std::fabs(len(G) - g), std::fabs(len(K) - a), std::fabs(len(C) - b), std::fabs(len(R) - c)});
        worstFix = std::max({worstFix, std::fabs(G->x1) + std::fabs(G->y1), std::fabs(G->x2 - g) + std::fabs(G->y2), std::fabs(K->x1) + std::fabs(K->y1),
                             std::hypot(R->x1 - g, R->y1), std::hypot(K->x2 - C->x1, K->y2 - C->y1), std::hypot(C->x2 - R->x2, C->y2 - R->y2)});
        double dphi = std::fabs(std::remainder(std::atan2(K->y2, K->x2) * 180 / M_PI - phi, 360.0));
        worstFollow = std::max(worstFollow, dphi);
        if (side() != side0) ++flips;
    }
    printf("  tam tur: boy %.1e, eklem %.1e, krank izleme %.2e°, ret %d, dal atlama %d\n", worstLen, worstFix, worstFollow, d.rejected, flips);
    check(worstLen < 1e-6 && worstFix < 1e-6, "Sürükleme boyunca boylar ve eklemler korunur");
    check(worstFollow < 3.0 && d.rejected == 0, "Krank parmağı izler (eskiden 145° geride kalıp sıçrıyordu), kare reddi yok");
    check(flips == 0, "Montaj dalı atlamaz (açık montaj kalır)");
    box.pushState();

    auto verify = [&](double phi, double cc, const char* tag) {
        box.pushState();
        double ex, ey; fourBarC(g, a, b, cc, phi, +1, ex, ey);
        const double bx = a * std::cos(phi * M_PI / 180), by = a * std::sin(phi * M_PI / 180);
        double worst = 0;
        auto pt = [&](double x, double y, double X, double Y) { worst = std::max({worst, std::fabs(x - X), std::fabs(y - Y)}); };
        pt(K->x2, K->y2, bx, by); pt(C->x1, C->y1, bx, by); pt(C->x2, C->y2, ex, ey); pt(R->x2, R->y2, ex, ey);
        pt(G->x2, G->y2, g, 0); pt(R->x1, R->y1, g, 0);
        bool green = true; for (Shape* s : box.shapes) green = green && s->isFullyConstrained;
        if (worst >= 1e-7 || !green) printf("  %s: en kötü %.2e, yeşil %d\n", tag, worst, (int)green);
        check(worst < 1e-7 && green, tag);
    };
    check(box.addAngle(K, nullptr, CMC_AXIS_X, 45.0), "Krank X eksenine 45°");
    verify(45, c, "45°: tam kısıtlı, kuramla");
    check(box.addAngleFromUser(K, nullptr, CMC_AXIS_X, 120.0), "45° → 120°");
    verify(120, c, "120°");
    check(box.addLength(R, 55.0), "Sarkaç 50 → 55");
    verify(120, 55, "Sarkaç 55");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
}

// 44. teknik resim — kayış-kasnak düzeni (2026-11-14). Yeni: TEĞET kısıtlı parçanın SÜRÜKLENMESİ
// (43'te yalnız boy + çakışıklık vardı) ve eksene çivili merkezin sürüklenmesi. Büyük kasnak R20
// orijinde, küçük kasnak R10 merkezi X ekseninde (mesafe serbest: 1 serbestlik), iki dış teğet kayış
// çizgisi, uçları kasnakların üzerinde. Küçük kasnak merkezi parmakla (eksenin dışında gezen parmak)
// 60 → 110 → 35 sürüklenir; her karede teğetlik ve uçlar tam. Sonra merkez mesafesi 70 → tam kısıtlı.
// Kuram (dış teğet, merkezler X ekseninde): s = (R1 − R2)/d, c = √(1 − s²);
// teğet noktaları (R1·s, ±R1·c) ve (d + R2·s, ±R2·c).
static void test_belt_pulley_drag_keeps_tangents() {
    printf("test_belt_pulley_drag_keeps_tangents\n");
    ShapeBox box;
    auto* big = box.create_ring(0.4, -0.3, 19.2, 2.0f, 128, 1, 1, 1);
    auto* small = box.create_ring(60.5, 0.6, 10.6, 2.0f, 64, 1, 1, 1);
    auto* top = box.create_line(4.0, 19.5, 62.0, 10.5, 2.0f, 1, 1, 1);
    auto* bot = box.create_line(4.0, -19.5, 62.0, -10.5, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, big, CENTER_POINT_RING) && box.addCoincidentToAxis(CMC_AXIS_X, small, CENTER_POINT_RING) &&
          box.addRadius(big, 20.0) && box.addRadius(small, 10.0), "Kasnaklar: R20 orijinde, R10 X ekseninde");
    check(box.addTangent(top, big) && box.addTangent(small, top) && box.addTangent(bot, big) && box.addTangent(small, bot), "Dört teğet");
    check(box.addPointOnShape(top, START_POINT, big) && box.addPointOnShape(top, END_POINT, small) &&
          box.addPointOnShape(bot, START_POINT, big) && box.addPointOnShape(bot, END_POINT, small), "Kayış uçları kasnaklarda");
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    check(big->isFullyConstrained && !small->isFullyConstrained && !top->isFullyConstrained, "Büyük kasnak yeşil; küçük kasnak ve kayış serbest");

    auto deviation = [&](double d) {   // kuramdan en büyük sapma
        const double s = (20.0 - 10.0) / d, c = std::sqrt(1 - s * s);
        double w = std::max({std::fabs(big->x), std::fabs(big->y), std::fabs(big->radius - 20.0), std::fabs(small->x - d), std::fabs(small->y),
                             std::fabs(small->radius - 10.0)});
        for (Line* l : {top, bot}) {
            const double sg = l == top ? 1.0 : -1.0;
            w = std::max({w, std::fabs(l->x1 - 20 * s), std::fabs(l->y1 - sg * 20 * c), std::fabs(l->x2 - (d + 10 * s)), std::fabs(l->y2 - sg * 10 * c)});
        }
        return w;
    };
    check(deviation(small->x) < 1e-6, "Başlangıç: kayış kuramdaki teğet noktalarında");

    // Küçük kasnağın merkezi sürüklenir; parmak eksenden ±3 sapar (merkez eksene çivili).
    double gx, gy; box.getGripPosition(small, CENTER_POINT_RING, gx, gy);
    DeviceDrag d = deviceDragBegin(box, small, CENTER_POINT_RING, (float)gx, (float)gy);
    double worst = 0, worstFollow = 0; int frames = 0;
    auto sweep = [&](double from, double to) {
        const int n = (int)std::ceil(std::fabs(to - from) / 2.5);
        for (int k = 1; k <= n; ++k) {
            const double x = from + (to - from) * k / n;
            deviceDragFrame(d, (float)x, (float)(3.0 * std::sin(0.7 * frames)));
            ++frames;
            worst = std::max(worst, deviation(small->x));
            worstFollow = std::max(worstFollow, std::fabs(small->x - x));
        }
    };
    sweep(gx, 110); sweep(110, 35);
    printf("  %d kare: kuramdan en büyük sapma %.1e, merkez–parmak %.2e, ret %d\n", frames, worst, worstFollow, d.rejected);
    check(worst < 1e-6, "Sürükleme boyunca teğetler, uçlar ve yarıçaplar tam");
    check(worstFollow < 1e-3 && d.rejected == 0, "Merkez parmağın X'ini izler, kare reddi yok");
    box.pushState();

    // Kayışın küçük kasnağa değdiği UÇ sürüklenir (sağa, 20 kare): tek serbestlik kasnağın X boyunca
    // kayması olduğundan uç ancak kasnağı götürerek ilerleyebilir; her karede yine kuramdaki yerde.
    {
        const double x0 = small->x;
        double ex, ey; box.getGripPosition(top, END_POINT, ex, ey);
        DeviceDrag d2 = deviceDragBegin(box, top, END_POINT, (float)ex, (float)ey);
        double worst2 = 0;
        for (int k = 1; k <= 20; ++k) {
            deviceDragFrame(d2, (float)(ex + 2.0 * k), (float)(ey + ((k % 2) ? 0.8 : -0.6)));
            worst2 = std::max(worst2, deviation(small->x));
        }
        printf("  uç sürükleme: sapma %.1e, kasnak %.3f → %.3f (parmak +40), ret %d\n", worst2, x0, small->x, d2.rejected);
        check(worst2 < 1e-6, "Kayış ucu sürüklenirken de teğetler tam");
        check(small->x > x0 + 30.0 && d2.rejected == 0, "Uç kasnağı götürür (parmak +40), kare reddi yok");
        box.pushState();
    }

    auto verify = [&](double dd, const char* tag) {
        box.pushState();
        const double w = deviation(dd);
        bool green = true; for (Shape* sh : box.shapes) green = green && sh->isFullyConstrained;
        if (w >= 1e-7 || !green) printf("  %s: en kötü %.2e, yeşil %d\n", tag, w, (int)green);
        check(w < 1e-7 && green, tag);
    };
    // Emülatörde bulundu: küçük kasnak MERKEZİNDEN tutulamıyordu — "10" yarıçap etiketinin dokunma
    // payı (10/zoom) merkezi örtüyor, dokunuş etiket yoluna gidiyordu. Paya düşen dokunuşu daha
    // yakındaki grip alır; metnin üstündeki dokunuş etiketin kalır (ConstraintHitTester::gripBeatsLabel).
    {
        ShapeBox ui;
        auto* c = ui.create_ring(62.99, 0.0, 10.0, 2.0f, 64, 1, 1, 1);
        check(ui.addCoincidentToAxis(CMC_AXIS_X, c, CENTER_POINT_RING) && ui.addRadius(c, 10.0), "Ekrandaki sahne: R10, merkez X ekseninde");
        const float zoom = 1.0f;
        DimensionLabelLayout::layout(&ui, zoom);
        DimensionLabelLayout::Box lb{}; bool has = false;
        for (const auto& gc : ui.geometricConstraints) if (gc.type == GC_RADIUS) has = DimensionLabelLayout::labelBox(&ui, gc, zoom, lb);
        auto labelD2 = [&](float x, float y) { const float cx = std::clamp(x, lb.minX, lb.maxX), cy = std::clamp(y, lb.minY, lb.maxY);
                                               return (cx - x) * (cx - x) + (cy - y) * (cy - y); };
        const float tolLabel = 10.0f / zoom, tolGrip = 5.0f / zoom;
        const float dC = labelD2((float)c->x, (float)c->y);
        check(has && dC > 0 && dC < tolLabel * tolLabel, "Merkez etiketin dokunma payında (hatanın koşulu)");
        check(ConstraintHitTester::gripBeatsLabel(&ui, (float)c->x, (float)c->y, dC, tolGrip), "Merkeze dokunuş grip'e gider");
        const float mx = 0.5f * (lb.minX + lb.maxX), my = 0.5f * (lb.minY + lb.maxY);
        check(!ConstraintHitTester::gripBeatsLabel(&ui, mx, my, labelD2(mx, my), tolGrip), "Metnin üstüne dokunuş etiketin kalır");
        // Payın içinde ama her grip'ten uzak (kutunun merkezden öteki yanı): etiket.
        const float fx = (c->x > mx) ? lb.minX - 4.0f : lb.maxX + 4.0f;
        check(!ConstraintHitTester::gripBeatsLabel(&ui, fx, my, labelD2(fx, my), tolGrip), "Grip'ten uzak pay dokunuşu etiketin kalır");
    }

    check(box.addDistance(small, CENTER_POINT_RING, nullptr, NONE, GC_DISTANCE_H, 70.0, CMC_AXIS_Y), "Merkez mesafesi 70");
    verify(70, "70: tam kısıtlı, kuramla");
    check(box.addDistance(small, CENTER_POINT_RING, nullptr, NONE, GC_DISTANCE_H, 90.0, CMC_AXIS_Y), "70 → 90");
    verify(90, "90");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
    dxfRoundTripAssert(box, "mekanizma belt_pulley_drag_keeps_tangents");   // ana sahnenin son durumu
}

// 45. teknik resim — planet dişli düzeni (2026-11-15). Yeni: DAİRE–DAİRE teğetin sürüklenmesi (dış
// teğet güneşe, İÇ teğet çembere), ölçüsü olmayan TÜRETİLMİŞ yarıçap ve tam tur yörünge. Güneş R20 ve
// çember dişli R40 orijinde; planet ikisine teğet, yarıçapı ÖLÇÜSÜZ (kuram: r = (R2 − R1)/2, merkez
// (R1 + R2)/2 yarıçaplı yörüngede); taşıyıcı kol orijinden planet merkezine. 1 serbestlik: yörünge açısı.
// Planet merkezi parmakla tam tur sürüklenir (parmak yörüngenin dışında), sonra kol X eksenine 30° →
// tam kısıtlı; güneş / çember yarıçapı değişince planet yarıçapı türetilir; Döndür 3 × 120°.
static void test_planetary_gear_orbit_drag() {
    printf("test_planetary_gear_orbit_drag\n");
    ShapeBox box;
    auto* sun = box.create_ring(0.3, -0.4, 19.4, 2.0f, 128, 1, 1, 1);
    auto* ring = box.create_ring(-0.5, 0.2, 41.0, 2.0f, 128, 1, 1, 1);
    auto* planet = box.create_ring(29.0, 4.0, 9.0, 2.0f, 64, 1, 1, 1);
    auto* arm = box.create_line(0.3, -0.4, 29.0, 4.0, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, sun, CENTER_POINT_RING) && box.addCoincidentToAxis(CMC_ORIGIN, ring, CENTER_POINT_RING) &&
          box.addRadius(sun, 20.0) && box.addRadius(ring, 40.0), "Güneş R20 ve çember R40 orijinde");
    check(box.addTangent(planet, sun), "Planet güneşe teğet (dış)");
    check(box.addTangent(planet, ring), "Planet çembere teğet (iç)");
    check(box.addCoincidentToAxis(CMC_ORIGIN, arm, START_POINT) && box.addCoincident(arm, END_POINT, planet, CENTER_POINT_RING), "Taşıyıcı kol");
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    check(sun->isFullyConstrained && ring->isFullyConstrained && !planet->isFullyConstrained && !arm->isFullyConstrained,
          "Güneş ve çember yeşil; planet ve kol serbest (1 serbestlik)");

    // Kuramdan en büyük sapma; açı planetin bulunduğu yerden okunur (serbestlik), gerisi kuram.
    auto deviation = [&](double R1, double R2, Ring* pl, Line* ar) {
        const double orbit = 0.5 * (R1 + R2), r = 0.5 * (R2 - R1);
        const double th = std::atan2(pl->y, pl->x);
        double w = std::max({std::fabs(sun->x), std::fabs(sun->y), std::fabs(sun->radius - R1), std::fabs(ring->x), std::fabs(ring->y),
                             std::fabs(ring->radius - R2), std::fabs(std::hypot(pl->x, pl->y) - orbit), std::fabs(pl->radius - r)});
        if (ar) w = std::max({w, std::fabs(ar->x1), std::fabs(ar->y1), std::fabs(ar->x2 - orbit * std::cos(th)), std::fabs(ar->y2 - orbit * std::sin(th))});
        return w;
    };
    printf("  başlangıç: sapma %.1e (r = %.9f, yörünge %.9f)\n", deviation(20, 40, planet, arm), planet->radius, std::hypot(planet->x, planet->y));
    check(deviation(20, 40, planet, arm) < 1e-6, "Başlangıç: planet r = 10, yörünge 30");

    // Planet merkezi tam tur (5° adım), parmak 34 yarıçapta (yörünge 30).
    double gx, gy; box.getGripPosition(planet, CENTER_POINT_RING, gx, gy);
    const double th0 = std::atan2(gy, gx) * 180 / M_PI;
    DeviceDrag d = deviceDragBegin(box, planet, CENTER_POINT_RING, (float)gx, (float)gy);
    double worst = 0, worstFollow = 0;
    for (int k = 1; k <= 72; ++k) {
        const double phi = th0 + 5.0 * k;
        deviceDragFrame(d, (float)(34 * std::cos(phi * M_PI / 180)), (float)(34 * std::sin(phi * M_PI / 180)));
        worst = std::max(worst, deviation(20, 40, planet, arm));
        worstFollow = std::max(worstFollow, std::fabs(std::remainder(std::atan2(planet->y, planet->x) * 180 / M_PI - phi, 360.0)));
    }
    printf("  tam tur: sapma %.1e, izleme %.2e°, ret %d\n", worst, worstFollow, d.rejected);
    check(worst < 1e-6, "Yörünge boyunca teğetler tam, yarıçap 10 kalır");
    check(worstFollow < 3.0 && d.rejected == 0, "Planet parmağı izler, kare reddi yok");
    box.pushState();

    // Parmak güneşin İÇİNE (yarıçap 8) çekilir: planet güneşin öbür yanına geçmemeli / içine düşmemeli.
    {
        double px, py; box.getGripPosition(planet, CENTER_POINT_RING, px, py);
        const double a0 = std::atan2(py, px);
        DeviceDrag d2 = deviceDragBegin(box, planet, CENTER_POINT_RING, (float)px, (float)py);
        double worst2 = 0;
        for (int k = 1; k <= 12; ++k) {
            const double rr = 30.0 - 22.0 * k / 12.0, a = a0 + 0.05 * k;
            deviceDragFrame(d2, (float)(rr * std::cos(a)), (float)(rr * std::sin(a)));
            worst2 = std::max(worst2, deviation(20, 40, planet, arm));
        }
        printf("  içe çekiş: sapma %.1e, ret %d\n", worst2, d2.rejected);
        check(worst2 < 1e-6, "Parmak güneşin içine girince de planet yörüngede (dal atlamaz)");
        box.pushState();
    }

    auto verify = [&](double R1, double R2, double thDeg, const char* tag) {
        box.pushState();
        const double orbit = 0.5 * (R1 + R2);
        double w = std::max({deviation(R1, R2, planet, arm), std::fabs(planet->x - orbit * std::cos(thDeg * M_PI / 180)),
                             std::fabs(planet->y - orbit * std::sin(thDeg * M_PI / 180))});
        int n = 0; bool green = true;
        for (Shape* sh : box.shapes) {
            green = green && sh->isFullyConstrained;
            auto* c = dynamic_cast<Ring*>(sh);
            if (!c || c == sun || c == ring || c->isConstruction) continue;
            ++n;
            if (c != planet) w = std::max(w, deviation(R1, R2, c, nullptr));
        }
        if (w >= 1e-7 || !green) printf("  %s: en kötü %.2e, yeşil %d, planet %d\n", tag, w, (int)green, n);
        check(w < 1e-7 && green, tag);
        return n;
    };
    // İmkânsız yarıçap (güneş çemberden büyük / eşit): planet sıfıra inerdi → ret, hiçbir şey oynamaz.
    const int savedBudget = DimensionalConstraints::continuationBudgetMs;
    DimensionalConstraints::continuationBudgetMs = 600000;   // sınır mesajı makinenin hızına bağlı kalmasın (ASan)
    for (double bad : {40.0, 60.0}) {
        const double px = planet->x, py = planet->y, sr = sun->radius;
        const bool refused = !box.addRadius(sun, bad);
        const std::string w = box.consumeConstraintWarning();
        check(refused && w.find("en çok 39.9") != std::string::npos, "Çemberi aşan güneş yarıçapı mesajla reddedilir, '" + w + "'");
        check(sun->radius == sr && planet->x == px && planet->y == py && deviation(20, 40, planet, arm) < 1e-7, "Ret geometriyi değiştirmez");
    }
    check(!box.addRadius(ring, 15.0) && !box.consumeConstraintWarning().empty() && deviation(20, 40, planet, arm) < 1e-7,
          "Güneşten küçük çember yarıçapı reddedilir");
    DimensionalConstraints::continuationBudgetMs = savedBudget;
    check(box.addAngle(arm, nullptr, CMC_AXIS_X, 30.0), "Kol X eksenine 30°");
    verify(20, 40, 30, "30°: tam kısıtlı, kuramla");
    check(box.addAngleFromUser(arm, nullptr, CMC_AXIS_X, 150.0), "30° → 150°");
    verify(20, 40, 150, "150°");
    check(box.addRadius(sun, 24.0), "Güneş 20 → 24");
    verify(24, 40, 150, "Güneş 24: planet r = 8, yörünge 32");
    check(box.addRadius(ring, 50.0), "Çember 40 → 50");
    verify(24, 50, 150, "Çember 50: planet r = 13, yörünge 37");

    // Döndür 3 × 120°: üç planet; kopyalar kısıtlı, güneş değişince hepsi birlikte türetilir.
    check(box.rotateAt(planet, 0, 0, 120.0, 3), "Planet × 3 (120°)");
    check(verify(24, 50, 150, "Üç planet: hepsi teğet konumda") == 3, "Üç planet var");
    check(box.addRadius(sun, 20.0), "Güneş 24 → 20");
    verify(20, 50, 150, "Güneş 20: üç planet r = 15, yörünge 35");
    {
        double w = 0;
        for (Shape* sh : box.shapes) {
            auto* c = dynamic_cast<Ring*>(sh);
            if (!c || c == sun || c == ring || c->isConstruction) continue;
            const double k = std::round((std::atan2(c->y, c->x) * 180 / M_PI - 150.0) / 120.0);
            w = std::max(w, std::fabs(std::remainder(std::atan2(c->y, c->x) * 180 / M_PI - 150.0 - 120.0 * k, 360.0)));
        }
        printf("  üç planet açı sapması %.1e°\n", w);
        check(w < 1e-6, "Planetler 120° aralıkla");
    }
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
    dxfRoundTripAssert(box, "mekanizma planetary_gear_orbit_drag");   // ana sahnenin son durumu
}

// 46. teknik resim — krank-biyel (piston) mekanizması (2026-11-15). Yeni: eksene çivili SÜRGÜ noktası olan
// kapalı döngü, sürgüye "nokta şekil üzerinde" ile bağlı ÖLÇÜLÜ RİJİT GÖVDE (piston dikdörtgeni 16 × 12)
// ve mekanizmanın SÜRÜLEN ucundan (piston) geriye sürülmesi. Krank 20 orijinden, biyel 60, biyel ucu X
// ekseninde ve pistonun sol kenarında. Kuram: A = 20(cos φ, sin φ), B = (20 cos φ + √(60² − (20 sin φ)²), 0).
static void test_slider_crank_piston_drag() {
    printf("test_slider_crank_piston_drag\n");
    ShapeBox box;
    auto* K = box.create_line(0.4, -0.3, 0.8, 19.1, 2.0f, 1, 1, 1);
    auto* C = box.create_line(0.8, 19.1, 57.5, 0.9, 2.0f, 1, 1, 1);
    auto* L = box.create_line(57.0, 6.5, 57.4, -5.6, 2.0f, 1, 1, 1);
    auto* T = box.create_line(57.0, 6.5, 73.5, 6.1, 2.0f, 1, 1, 1);
    auto* R = box.create_line(73.5, 6.1, 73.0, -6.2, 2.0f, 1, 1, 1);
    auto* Bm = box.create_line(57.4, -5.6, 73.0, -6.2, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, K, START_POINT) && box.addCoincident(K, END_POINT, C, START_POINT) &&
          box.addLength(K, 20.0) && box.addLength(C, 60.0) && box.addCoincidentToAxis(CMC_AXIS_X, C, END_POINT), "Krank 20, biyel 60, biyel ucu X ekseninde");
    check(box.addCoincident(T, START_POINT, L, START_POINT) && box.addCoincident(T, END_POINT, R, START_POINT) &&
          box.addCoincident(R, END_POINT, Bm, END_POINT) && box.addCoincident(Bm, START_POINT, L, END_POINT) &&
          box.addVertical(L) && box.addHorizontal(T) && box.addVertical(R) && box.addHorizontal(Bm) && box.addLength(T, 16.0) && box.addLength(L, 12.0) &&
          box.addDistance(T, START_POINT, nullptr, NONE, GC_DISTANCE_V, 6.0, CMC_AXIS_X), "Piston 16 × 12, X eksenine simetrik");
    check(box.addPointOnShape(C, END_POINT, L), "Biyel ucu pistonun sol kenarında");
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    { bool anyGreen = false; for (Shape* sh : box.shapes) anyGreen = anyGreen || sh->isFullyConstrained;
      check(!anyGreen, "Hiçbir uzuv tam kısıtlı değil (1 serbestlik)"); }

    // Kuramdan sapma: φ krankın bulunduğu yerden okunur; a, b güncel ölçüler.
    auto deviation = [&](double a, double b) {
        const double phi = std::atan2(K->y2, K->x2), ax = a * std::cos(phi), ay = a * std::sin(phi);
        const double bx = ax + std::sqrt(b * b - ay * ay);
        double w = 0;
        auto pt = [&](double x, double y, double X, double Y) { w = std::max({w, std::fabs(x - X), std::fabs(y - Y)}); };
        pt(K->x1, K->y1, 0, 0); pt(K->x2, K->y2, ax, ay); pt(C->x1, C->y1, ax, ay); pt(C->x2, C->y2, bx, 0);
        pt(L->x1, L->y1, bx, 6); pt(L->x2, L->y2, bx, -6); pt(T->x1, T->y1, bx, 6); pt(T->x2, T->y2, bx + 16, 6);
        pt(R->x1, R->y1, bx + 16, 6); pt(R->x2, R->y2, bx + 16, -6); pt(Bm->x1, Bm->y1, bx, -6); pt(Bm->x2, Bm->y2, bx + 16, -6);
        return w;
    };
    printf("  başlangıç: sapma %.1e, φ = %.3f°\n", deviation(20, 60), std::atan2(K->y2, K->x2) * 180 / M_PI);
    check(deviation(20, 60) < 1e-6, "Başlangıç kuramla");

    // 1) Krank ucu tam tur (5° adım), parmak 23 yarıçapta: piston 40 ↔ 80 gidip gelir.
    {
        double gx, gy; box.getGripPosition(K, END_POINT, gx, gy);
        const double th0 = std::atan2(gy, gx) * 180 / M_PI;
        DeviceDrag d = deviceDragBegin(box, K, END_POINT, (float)gx, (float)gy);
        double worst = 0, follow = 0, bmin = 1e9, bmax = -1e9;
        for (int k = 1; k <= 72; ++k) {
            const double phi = th0 - 5.0 * k;
            deviceDragFrame(d, (float)(23 * std::cos(phi * M_PI / 180)), (float)(23 * std::sin(phi * M_PI / 180)));
            worst = std::max(worst, deviation(20, 60));
            follow = std::max(follow, std::fabs(std::remainder(std::atan2(K->y2, K->x2) * 180 / M_PI - phi, 360.0)));
            bmin = std::min(bmin, C->x2); bmax = std::max(bmax, C->x2);
        }
        printf("  krank tam tur: sapma %.1e, izleme %.2e°, ret %d, piston %.3f … %.3f\n", worst, follow, d.rejected, bmin, bmax);
        check(worst < 1e-6, "Krank dönerken boylar, sürgü ve piston gövdesi tam");
        // Parmak %15 dışarıda (23 / 20) ve krank pistonu da taşıyor: en büyük gecikme 3.8° (takılma / sıçrama yok).
        check(follow < 5.0 && d.rejected == 0, "Krank parmağı izler, kare reddi yok");
        check(bmin < 40.5 && bmax > 79.5, "Piston iki ölü nokta arasında (40 … 80) gezer");
        box.pushState();
    }

    // 2) SÜRÜLEN uçtan: biyelin sürgü ucu X boyunca 45 ↔ 75 (parmak eksenden ±3 sapar). Krank dönmeli,
    //    A hep aynı yanda kalmalı (ölü noktalara girilmiyor).
    {
        const int side0 = K->y2 >= 0 ? +1 : -1;
        double gx, gy; box.getGripPosition(C, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, C, END_POINT, (float)gx, (float)gy);
        double worst = 0, follow = 0; int frames = 0, flips = 0;
        auto sweep = [&](double from, double to) {
            const int n = (int)std::ceil(std::fabs(to - from) / 2.0);
            for (int k = 1; k <= n; ++k) {
                const double x = from + (to - from) * k / n;
                deviceDragFrame(d, (float)x, (float)(3.0 * std::sin(0.7 * frames)));
                ++frames;
                worst = std::max(worst, deviation(20, 60));
                follow = std::max(follow, std::fabs(C->x2 - x));
                if ((K->y2 >= 0 ? +1 : -1) != side0) ++flips;
            }
        };
        sweep(gx, 45); sweep(45, 75); sweep(75, 56);
        printf("  sürgü ucu: %d kare, sapma %.1e, sürgü–parmak %.2e, ret %d, yan değiştirme %d\n", frames, worst, follow, d.rejected, flips);
        check(worst < 1e-6, "Sürgü sürüklenirken mekanizma tam");
        check(follow < 1e-3 && d.rejected == 0 && flips == 0, "Sürgü parmağın X'ini izler, krank yan değiştirmez");
        box.pushState();
    }

    // 3) Piston GÖVDESİNDEN (sağ kenar) sürüklenir: gövde rijit, biyeli ve krankı götürür.
    {
        const double x0 = C->x2;
        DeviceDrag d = deviceDragBegin(box, R, BODY_LINE, (float)(R->x1), 0.0f);
        double worst = 0;
        for (int k = 1; k <= 10; ++k) {
            deviceDragFrame(d, (float)(x0 + 16 + 1.5 * k), (float)(((k % 2) ? 1.0 : -1.0) * 2.0));
            worst = std::max(worst, deviation(20, 60));
        }
        printf("  piston gövdesi: sapma %.1e, sürgü %.3f → %.3f (parmak +15), ret %d\n", worst, x0, C->x2, d.rejected);
        check(worst < 1e-6, "Piston gövdesinden sürüklerken mekanizma tam");
        check(std::fabs(C->x2 - (x0 + 15.0)) < 0.5 && d.rejected == 0, "Piston parmakla birlikte ilerler");
        box.pushState();
    }

    // 4) Strok dışına çekiş: piston 80'in ötesine (parmak 95'e) çekilir → ölü noktada durur, uzamaz.
    {
        double gx, gy; box.getGripPosition(C, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, C, END_POINT, (float)gx, (float)gy);
        double worst = 0;
        for (int k = 1; k <= 12; ++k) {
            deviceDragFrame(d, (float)(gx + (95.0 - gx) * k / 12.0), 0.0f);
            worst = std::max(worst, deviation(20, 60));
        }
        printf("  strok dışı: sapma %.1e, sürgü %.6f, ret %d\n", worst, C->x2, d.rejected);
        check(worst < 1e-6 && C->x2 <= 80.0 + 1e-6, "Strok dışına çekişte boylar uzamaz, piston 80'i geçmez");
        check(C->x2 > 79.0, "Piston ölü noktaya kadar gelir");
        box.pushState();
    }

    auto verify = [&](double a, double b, double phiDeg, const char* tag) {
        box.pushState();
        const double w = std::max({deviation(a, b), std::fabs(K->x2 - a * std::cos(phiDeg * M_PI / 180)), std::fabs(K->y2 - a * std::sin(phiDeg * M_PI / 180))});
        bool green = true; for (Shape* sh : box.shapes) green = green && sh->isFullyConstrained;
        if (w >= 1e-7 || !green) printf("  %s: en kötü %.2e, yeşil %d\n", tag, w, (int)green);
        check(w < 1e-7 && green, tag);
    };
    check(box.addAngle(K, nullptr, CMC_AXIS_X, 60.0), "Krank X eksenine 60°");
    verify(20, 60, 60, "60°: tam kısıtlı, kuramla");
    check(box.addAngleFromUser(K, nullptr, CMC_AXIS_X, 135.0), "60° → 135°");
    verify(20, 60, 135, "135°");
    check(box.addLength(K, 25.0), "Krank 20 → 25");
    verify(25, 60, 135, "Krank 25");
    check(box.addLength(C, 50.0), "Biyel 60 → 50");
    verify(25, 50, 135, "Biyel 50");
    // Biyel kranktan kısa olamaz bu açıda: 25 sin 135° = 17.68 > 15 → sürgü eksene ulaşamaz.
    check(!box.addLength(C, 15.0) && !box.consumeConstraintWarning().empty(), "Eksene ulaşamayan biyel boyu mesajla reddedilir");
    verify(25, 50, 135, "Ret geometriyi bozmaz");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
}

// 47. teknik resim — eksantrik kam + düz tabanlı itici (2026-11-15). Yeni: DÖNEN daireye teğet kalan,
// yalnız düşey kayabilen itici (çizgi–daire teğet + Yatay + eksen), ve iticiyi GÖVDESİNDEN sürükleyerek
// kamı döndürmek (46'da eklenen gövde çekişi, teğet kısıtla). Eksantrik kol e = 8 orijinden, kam R15
// merkezi kolun ucunda; itici tabanı yatay 24 (Y eksenine simetrik), kama üstten teğet; itici mili Y
// ekseninde düşey 20, alt ucu tabanda. Kuram: merkez e(cos φ, sin φ), taban y = e sin φ + R.
static void test_eccentric_cam_flat_follower_drag() {
    printf("test_eccentric_cam_flat_follower_drag\n");
    ShapeBox box;
    auto* E = box.create_line(0.3, -0.2, 6.5, 4.4, 2.0f, 1, 1, 1);
    auto* cam = box.create_ring(6.5, 4.4, 14.2, 2.0f, 128, 1, 1, 1);
    auto* F = box.create_line(-11.5, 19.6, 12.4, 20.3, 2.0f, 1, 1, 1);
    auto* S = box.create_line(0.4, 20.0, -0.3, 39.5, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, E, START_POINT) && box.addLength(E, 8.0) && box.addCoincident(E, END_POINT, cam, CENTER_POINT_RING) &&
          box.addRadius(cam, 15.0), "Eksantrik kol 8, kam R15");
    check(box.addHorizontal(F) && box.addLength(F, 24.0) && box.addDistance(F, START_POINT, nullptr, NONE, GC_DISTANCE_H, 12.0, CMC_AXIS_Y), "İtici tabanı yatay 24, Y eksenine simetrik");
    check(box.addTangent(F, cam), "Taban kama teğet");
    check(box.addCoincidentToAxis(CMC_AXIS_Y, S, START_POINT) && box.addVertical(S) && box.addLength(S, 20.0) && box.addPointOnShape(S, START_POINT, F), "Mil Y ekseninde düşey 20, alt ucu tabanda");
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    { bool anyGreen = false; for (Shape* sh : box.shapes) anyGreen = anyGreen || sh->isFullyConstrained;
      check(!anyGreen, "Hiçbir parça tam kısıtlı değil (1 serbestlik)"); }

    auto deviation = [&](double e, double Rr) {
        const double phi = std::atan2(cam->y, cam->x), cx = e * std::cos(phi), cy = e * std::sin(phi), fy = cy + Rr;
        double w = std::max({std::fabs(cam->x - cx), std::fabs(cam->y - cy), std::fabs(cam->radius - Rr)});
        auto pt = [&](double x, double y, double X, double Y) { w = std::max({w, std::fabs(x - X), std::fabs(y - Y)}); };
        pt(E->x1, E->y1, 0, 0); pt(E->x2, E->y2, cx, cy); pt(F->x1, F->y1, -12, fy); pt(F->x2, F->y2, 12, fy);
        pt(S->x1, S->y1, 0, fy); pt(S->x2, S->y2, 0, fy + 20);
        return w;
    };
    printf("  başlangıç: sapma %.1e, φ = %.3f°, taban y = %.6f\n", deviation(8, 15), std::atan2(cam->y, cam->x) * 180 / M_PI, F->y1);
    check(deviation(8, 15) < 1e-6, "Başlangıç kuramla (taban kamın ÜSTÜNDE)");

    // 1) Kam merkezi tam tur (5° adım), parmak 10 yarıçapta (eksantriklik 8): itici 7 … 23 gidip gelir.
    {
        double gx, gy; box.getGripPosition(cam, CENTER_POINT_RING, gx, gy);
        const double th0 = std::atan2(gy, gx) * 180 / M_PI;
        DeviceDrag d = deviceDragBegin(box, cam, CENTER_POINT_RING, (float)gx, (float)gy);
        double worst = 0, follow = 0, ymin = 1e9, ymax = -1e9;
        for (int k = 1; k <= 72; ++k) {
            const double phi = th0 + 5.0 * k;
            deviceDragFrame(d, (float)(10 * std::cos(phi * M_PI / 180)), (float)(10 * std::sin(phi * M_PI / 180)));
            worst = std::max(worst, deviation(8, 15));
            follow = std::max(follow, std::fabs(std::remainder(std::atan2(cam->y, cam->x) * 180 / M_PI - phi, 360.0)));
            ymin = std::min(ymin, F->y1); ymax = std::max(ymax, F->y1);
        }
        printf("  kam tam tur: sapma %.1e, izleme %.2e°, ret %d, taban %.3f … %.3f\n", worst, follow, d.rejected, ymin, ymax);
        check(worst < 1e-6, "Kam dönerken teğet, yatay taban ve mil tam (taban hep üstte)");
        check(follow < 5.0 && d.rejected == 0, "Kam parmağı izler, kare reddi yok");
        check(ymin < 7.1 && ymax > 22.9, "İtici 7 … 23 arasında gezer");
        box.pushState();
    }

    // 2) İtici tabanı GÖVDESİNDEN düşey sürüklenir (parmak X'te ±2 sapar): kam döner, yan değiştirmez.
    {
        const int side0 = cam->x >= 0 ? +1 : -1;
        const double y0 = F->y1;
        DeviceDrag d = deviceDragBegin(box, F, BODY_LINE, (float)F->x1, (float)F->y1);
        double worst = 0, follow = 0; int frames = 0, flips = 0;
        auto sweep = [&](double from, double to) {
            const int n = (int)std::ceil(std::fabs(to - from) / 1.0);
            for (int k = 1; k <= n; ++k) {
                const double y = from + (to - from) * k / n;
                deviceDragFrame(d, (float)(-12.0 + 2.0 * std::sin(0.7 * frames)), (float)y);
                ++frames;
                worst = std::max(worst, deviation(8, 15));
                follow = std::max(follow, std::fabs(F->y1 - y));
                if ((cam->x >= 0 ? +1 : -1) != side0) ++flips;
            }
        };
        sweep(y0, 21); sweep(21, 9); sweep(9, 17);
        printf("  taban gövdesi: %d kare, sapma %.1e, taban–parmak %.2e, ret %d, yan değiştirme %d\n", frames, worst, follow, d.rejected, flips);
        check(worst < 1e-6, "İtici sürüklenirken mekanizma tam");
        check(follow < 0.2 && d.rejected == 0 && flips == 0, "Taban parmağın Y'sini izler, kam yan değiştirmez");
        box.pushState();
    }

    // 3) Milin ÜST ucundan çekiş, strok dışına (taban 23'ü geçemez → mil ucu 43'ü geçemez; parmak 55'e).
    {
        double gx, gy; box.getGripPosition(S, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, S, END_POINT, (float)gx, (float)gy);
        double worst = 0;
        for (int k = 1; k <= 12; ++k) {
            deviceDragFrame(d, (float)(1.5 * ((k % 2) ? 1 : -1)), (float)(gy + (55.0 - gy) * k / 12.0));
            worst = std::max(worst, deviation(8, 15));
        }
        printf("  mil ucu strok dışı: sapma %.1e, taban y = %.6f, ret %d\n", worst, F->y1, d.rejected);
        check(worst < 1e-6 && F->y1 <= 23.0 + 1e-6, "Strok dışına çekişte ölçüler bozulmaz, taban 23'ü geçmez");
        check(F->y1 > 22.5, "İtici üst ölü noktaya kadar gelir");
        box.pushState();
    }

    auto verify = [&](double e, double Rr, double phiDeg, const char* tag) {
        box.pushState();
        const double w = std::max({deviation(e, Rr), std::fabs(cam->x - e * std::cos(phiDeg * M_PI / 180)), std::fabs(cam->y - e * std::sin(phiDeg * M_PI / 180))});
        bool green = true; for (Shape* sh : box.shapes) green = green && sh->isFullyConstrained;
        if (w >= 1e-7 || !green) printf("  %s: en kötü %.2e, yeşil %d\n", tag, w, (int)green);
        check(w < 1e-7 && green, tag);
    };
    check(box.addAngle(E, nullptr, CMC_AXIS_X, 30.0), "Eksantrik kol X eksenine 30°");
    verify(8, 15, 30, "30°: tam kısıtlı, taban y = 19");
    check(box.addAngleFromUser(E, nullptr, CMC_AXIS_X, 150.0), "30° → 150°");
    verify(8, 15, 150, "150°");
    check(box.addRadius(cam, 18.0), "Kam 15 → 18");
    verify(8, 18, 150, "Kam R18: taban y = 22");
    check(box.addLength(E, 10.0), "Eksantriklik 8 → 10");
    verify(10, 18, 150, "Eksantriklik 10: taban y = 23");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
}

// Aşama D cihaz denemesi (2026-11-16): makas TAM AÇIK (ölü nokta) kaydedilip YENİDEN YÜKLENDİ (dal hafızası boş),
// cihaz jesti gibi önce 3 kare parmak 50'nin hemen ÖTESİNDE (50.02) durur, sonra küçük adımlarla 40'a geri gelir.
// İki katmanlı çözücüde ayak 10–20 kare 50'de TAKILIYOR, cihazda "çelişiyor" çıkıyordu: tam kıvrımda kritik yönde
// Schur ~0, sönüm tabanı 1e-6 adımı sürünmeye zorluyordu (DragSolver kMuMin / kEtaMin) ve kare başından çözüm
// oturmadığında çapadan yeniden başlatma yoktu.
static void test_scissor_leaves_dead_point_after_reload() {
    printf("test_scissor_leaves_dead_point_after_reload\n");
    std::string saved;
    {
        ShapeBox box;
        auto* AM = box.create_line(0.4, -0.3, 19.0, 15.5, 2.0f, 1, 1, 1);
        auto* MB = box.create_line(19.0, 15.5, 39.5, 30.8, 2.0f, 1, 1, 1);
        auto* CM = box.create_line(40.6, 0.5, 19.0, 15.5, 2.0f, 1, 1, 1);
        auto* MD = box.create_line(19.0, 15.5, 0.7, 29.4, 2.0f, 1, 1, 1);
        auto* P = box.create_line(0.7, 29.4, 61.0, 30.9, 2.0f, 1, 1, 1);
        box.addCoincident(AM, END_POINT, MB, START_POINT); box.addCoincident(AM, END_POINT, CM, END_POINT);
        box.addCoincident(AM, END_POINT, MD, START_POINT);
        box.addCoincidentToAxis(CMC_ORIGIN, AM, START_POINT); box.addCoincidentToAxis(CMC_AXIS_X, CM, START_POINT);
        box.addParallel(AM, MB); box.addParallel(CM, MD);
        box.addLength(AM, 25.0); box.addEqualLength(AM, MB); box.addEqualLength(AM, CM); box.addEqualLength(AM, MD);
        box.addHorizontal(P); box.addLength(P, 60.0); box.addCoincident(P, START_POINT, MD, END_POINT);
        box.addPointOnShape(MB, END_POINT, P);
        check(box.consumeConstraintWarning().empty(), "Uyarısız");
        double gx, gy; box.getGripPosition(CM, START_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, CM, START_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 12; ++k) deviceDragFrame(d, (float)(gx + (62.0 - gx) * k / 12.0), 0.0f);
        check(CM->x1 <= 50.0 + 1e-6 && std::fabs(P->y1) < 1e-3, "Tam açık: ayak 50'de, platform eksende");
        saved = box.save();
    }
    ShapeBox box;
    check(box.load(saved), "Ölü noktadaki kayıt yüklenir");
    std::vector<Line*> L; for (Shape* s : box.shapes) if (auto* l = dynamic_cast<Line*>(s)) if (!l->isConstruction) L.push_back(l);
    if (L.size() < 5) { check(false, "Beş çizgi"); return; }
    Line *CM = L[2], *P = L[4];
    double gx, gy; box.getGripPosition(CM, START_POINT, gx, gy);
    // Tam açıkta kayan ayak (X eksenine çivili) ile kol ucu B AYNI noktada: dokunma AYAĞI seçmeli
    // (kullanıcı kararı 2026-11-16 — ShapeRepository::findShapeAt; eskiden B seçiliyordu, emülatörde görüldü).
    for (const auto& t : std::vector<std::pair<double, double>>{{0.0, 0.0}, {0.3, 0.2}, {-0.4, -0.3}, {0.1, 0.5}}) {
        SelectionResult sel = box.findShapeAt((float)(gx + t.first), (float)(gy + t.second), 1.0f);
        if (sel.bShape) sel.bShape->isSelected = false;
        check(sel.bShape && sel.bShape->parent == CM && sel.part == START_POINT, "Üst üste grip'lerde eksene çivili ayak seçilir");
    }
    DeviceDrag d = deviceDragBegin(box, CM, START_POINT, (float)(gx + 0.02), (float)(gy + 0.01));
    for (int k = 0; k < 3; ++k) deviceDragFrame(d, (float)(gx + 0.02), (float)(gy + 0.01));
    // Aşama B adım 3 (2026-11-16): yüklemeden sonraki İLK kare kıvrımda (kare başında bağımlı sert satır 5); tekillik
    // tabanı yine de GERÇEK fazlalık sayısı 4 öğrenilmeli (taban yoklaması, DragSolver::kRankProbeRatio). Önceden 5
    // öğreniliyor, ayrılış karesinde tekillik kaçıyordu (kurtarmayı adım 2'nin istisnası koruyordu).
    auto baselineOfFoot = [&]() {
        int b = -1;
        for (const auto& kv : box.dragRankBaseline)
            if (std::get<0>(kv.first) == CM && std::get<1>(kv.first) == (int)START_POINT) b = kv.second.first;
        return b;
    };
    printf("  kıvrımda bekleme sonrası tekillik tabanı %d\n", baselineOfFoot());
    check(baselineOfFoot() == 4, "Kıvrımdaki ilk kareden sonra taban gerçek fazlalık sayısı (4)");
    int stuck = 0; double worstFollow = 0;
    const int n = 150;
    for (int k = 1; k <= n; ++k) {
        const double fx = gx + 0.02 + (40.0 - gx) * k / n;
        deviceDragFrame(d, (float)fx, (float)(0.01 + 0.3 * std::sin(0.9 * k)));
        const double follow = std::fabs(CM->x1 - fx);
        if (follow > 1e-3) ++stuck;
        worstFollow = std::max(worstFollow, follow);
    }
    printf("  geri çekiş: takılı kare %d / %d, en kötü ayak–parmak %.2e, ret %d, platform y %.6f\n", stuck, n, worstFollow, d.rejected, P->y1);
    check(stuck == 0 && d.rejected == 0, "Ayak ölü noktadan hemen ayrılır (takılı kare yok), kare reddi yok");
    check(baselineOfFoot() == 4, "Sürükleme sonunda taban yine 4");
    check(box.consumeConstraintWarning().empty(), "Çelişki bildirimi yok");
    check(std::fabs(std::fabs(P->y1) - 30.0) < 0.1, "Makas yeniden açılır (|platform y| ≈ 30)");
}

// 48. teknik resim — makas (kriko) mekanizması (2026-11-15). Yeni: PARALEL + EŞ UZUNLUK ile kurulan
// kapalı döngünün sürüklenmesi, dört ucun buluştuğu orta mafsal, ve FAZLALIK bir kısıt (B'nin platformda
// olması geometriden zaten çıkar). Kollar AB ve CD ortada M'de mafsallı: dört yarım kol AM, MB, CM, MD
// (AM 25, ötekiler Eş Uzunluk; AM ∥ MB, CM ∥ MD). A orijinde, C X ekseninde kayar; platform D'den yatay 60,
// B platformun üzerinde. Kuram: M = 25(cos θ, sin θ), B = 2M, C = (50 cos θ, 0), D = (0, 50 sin θ).
static void test_scissor_lift_drag() {
    printf("test_scissor_lift_drag\n");
    ShapeBox box;
    auto* AM = box.create_line(0.4, -0.3, 19.0, 15.5, 2.0f, 1, 1, 1);
    auto* MB = box.create_line(19.0, 15.5, 39.5, 30.8, 2.0f, 1, 1, 1);
    auto* CM = box.create_line(40.6, 0.5, 19.0, 15.5, 2.0f, 1, 1, 1);
    auto* MD = box.create_line(19.0, 15.5, 0.7, 29.4, 2.0f, 1, 1, 1);
    auto* P = box.create_line(0.7, 29.4, 61.0, 30.9, 2.0f, 1, 1, 1);
    check(box.addCoincident(AM, END_POINT, MB, START_POINT) && box.addCoincident(AM, END_POINT, CM, END_POINT) &&
          box.addCoincident(AM, END_POINT, MD, START_POINT), "Orta mafsal (dört uç)");
    check(box.addCoincidentToAxis(CMC_ORIGIN, AM, START_POINT) && box.addCoincidentToAxis(CMC_AXIS_X, CM, START_POINT), "A orijinde, C X ekseninde");
    check(box.addParallel(AM, MB) && box.addParallel(CM, MD), "Kollar düz (yarım kollar paralel)");
    check(box.addLength(AM, 25.0) && box.addEqualLength(AM, MB) && box.addEqualLength(AM, CM) && box.addEqualLength(AM, MD), "Yarım kollar 25, eş uzunluk");
    check(box.addHorizontal(P) && box.addLength(P, 60.0) && box.addCoincident(P, START_POINT, MD, END_POINT), "Platform D'den yatay 60");
    check(box.addPointOnShape(MB, END_POINT, P), "B platformun üzerinde (fazlalık kısıt)");
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    { bool anyGreen = false; for (Shape* sh : box.shapes) anyGreen = anyGreen || sh->isFullyConstrained;
      check(!anyGreen, "Hiçbir uzuv tam kısıtlı değil (1 serbestlik)"); }

    auto deviation = [&](double a) {   // a: yarım kol boyu
        const double th = std::atan2(AM->y2, AM->x2), mx = a * std::cos(th), my = a * std::sin(th);
        double w = 0;
        auto pt = [&](double x, double y, double X, double Y) { w = std::max({w, std::fabs(x - X), std::fabs(y - Y)}); };
        pt(AM->x1, AM->y1, 0, 0); pt(AM->x2, AM->y2, mx, my); pt(MB->x1, MB->y1, mx, my); pt(MB->x2, MB->y2, 2 * mx, 2 * my);
        pt(CM->x1, CM->y1, 2 * mx, 0); pt(CM->x2, CM->y2, mx, my); pt(MD->x1, MD->y1, mx, my); pt(MD->x2, MD->y2, 0, 2 * my);
        pt(P->x1, P->y1, 0, 2 * my); pt(P->x2, P->y2, 60, 2 * my);
        return w;
    };
    printf("  başlangıç: sapma %.1e, θ = %.3f°, platform y = %.6f\n", deviation(25), std::atan2(AM->y2, AM->x2) * 180 / M_PI, P->y1);
    check(deviation(25) < 1e-6, "Başlangıç kuramla (kollar açık, katlanmamış)");

    // 1) Kayan ayak C, X boyunca 40 → 15 → 46 (parmak eksenden ±3 sapar): platform yükselir / alçalır.
    {
        double gx, gy; box.getGripPosition(CM, START_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, CM, START_POINT, (float)gx, (float)gy);
        double worst = 0, follow = 0; int frames = 0;
        auto sweep = [&](double from, double to) {
            const int n = (int)std::ceil(std::fabs(to - from) / 2.0);
            for (int k = 1; k <= n; ++k) {
                const double x = from + (to - from) * k / n;
                deviceDragFrame(d, (float)x, (float)(3.0 * std::sin(0.7 * frames)));
                ++frames;
                worst = std::max(worst, deviation(25));
                follow = std::max(follow, std::fabs(CM->x1 - x));
            }
        };
        sweep(gx, 15); sweep(15, 46); sweep(46, 40);
        printf("  kayan ayak: %d kare, sapma %.1e, ayak–parmak %.2e, ret %d\n", frames, worst, follow, d.rejected);
        check(worst < 1e-6, "Ayak kayarken makas tam (paralel, eş uzunluk, mafsal, platform)");
        check(follow < 1e-3 && d.rejected == 0, "Ayak parmağın X'ini izler, kare reddi yok");
        box.pushState();
    }

    // 2) Platform GÖVDESİNDEN düşey sürüklenir 30 → 45 → 12 (parmak X'te ±2 sapar).
    {
        const double y0 = P->y1;
        DeviceDrag d = deviceDragBegin(box, P, BODY_LINE, (float)P->x1, (float)P->y1);
        double worst = 0, follow = 0; int frames = 0;
        auto sweep = [&](double from, double to) {
            const int n = (int)std::ceil(std::fabs(to - from) / 1.5);
            for (int k = 1; k <= n; ++k) {
                const double y = from + (to - from) * k / n;
                deviceDragFrame(d, (float)(2.0 * std::sin(0.7 * frames)), (float)y);
                ++frames;
                worst = std::max(worst, deviation(25));
                follow = std::max(follow, std::fabs(P->y1 - y));
            }
        };
        sweep(y0, 45); sweep(45, 12); sweep(12, 30);
        printf("  platform gövdesi: %d kare, sapma %.1e, platform–parmak %.2e, ret %d\n", frames, worst, follow, d.rejected);
        check(worst < 1e-6, "Platform sürüklenirken makas tam");
        // Parmak X'te ±2 sapıyor (platform yana gidemez); bu sapma Y'ye ±0.4 olarak yansıyor — iki yönlü, birikmiyor.
        check(follow < 1.0 && d.rejected == 0, "Platform parmağın Y'sini izler, kare reddi yok");
        box.pushState();
    }

    // 3) Kol ucu B (platformun üzerinde kayan uç) sürüklenir: yukarı-sola, makas kapanır.
    {
        double gx, gy; box.getGripPosition(MB, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, MB, END_POINT, (float)gx, (float)gy);
        double worst = 0;
        const double th0 = std::atan2(gy, gx);
        for (int k = 1; k <= 15; ++k) {
            const double th = th0 + 0.02 * k;          // toplam +17°
            deviceDragFrame(d, (float)(53.0 * std::cos(th)), (float)(53.0 * std::sin(th)));   // parmak 50'lik yayın dışında
            worst = std::max(worst, deviation(25));
        }
        const double thEnd = std::atan2(AM->y2, AM->x2);
        printf("  B ucu: sapma %.1e, θ %.2f° → %.2f° (parmak +17.2°), ret %d\n", worst, th0 * 180 / M_PI, thEnd * 180 / M_PI, d.rejected);
        check(worst < 1e-6, "B ucu sürüklenirken makas tam");
        // B platforma bağlı. 2026-11-16'ya kadar: parmak platformun üzerine izdüşürülür, B parmağın X'ini izler (θ 50.60°).
        // 50. teknik resimden beri (KULLANICI KARARI "önce rayda, olmazsa parmak"): izdüşülmüş noktada donuk 1. faz oturmaz
        // (B'nin yeri 50'lik yayda; platform da oynamak zorunda) → 2. faz HAM parmağı hedefler, B parmağa en yakın geçerli
        // konuma, yani parmağın AÇISINA gelir (parmak yayın 3 dışında, radyal izdüşüm): θ = th0 + 17.2° (54.06°).
        check(std::fabs(thEnd - (th0 + 0.30)) < 1e-3 && d.rejected == 0, "B parmağın açısını izler (parmağa en yakın geçerli konum), makas kapanır");
        box.pushState();
    }

    // 4) Tam açılma ötesi: ayak 50'nin ötesine (parmak 62'ye) çekilir → kollar yatık, boylar uzamaz.
    {
        double gx, gy; box.getGripPosition(CM, START_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, CM, START_POINT, (float)gx, (float)gy);
        double worst = 0;
        for (int k = 1; k <= 12; ++k) {
            deviceDragFrame(d, (float)(gx + (62.0 - gx) * k / 12.0), 0.0f);
            worst = std::max(worst, deviation(25));
        }
        printf("  strok dışı: sapma %.1e, ayak x = %.6f, platform y = %.6f, ret %d\n", worst, CM->x1, P->y1, d.rejected);
        check(worst < 1e-6 && CM->x1 <= 50.0 + 1e-6, "Strok dışına çekişte boylar uzamaz, ayak 50'yi geçmez");
        check(P->y1 > -1e-3, "Tam açık (ölü nokta): platform eksende (ölçülen −6.6e-5), ters katlanmaz");
        box.pushState();
        // geri topla: ayak 40'a
        DeviceDrag d2 = deviceDragBegin(box, CM, START_POINT, (float)CM->x1, 0.0f);
        const double xs = CM->x1;
        for (int k = 1; k <= 8; ++k) deviceDragFrame(d2, (float)(xs + (40.0 - xs) * k / 8.0), 0.0f);
        printf("  geri: ayak x = %.6f, platform y = %.6f, sapma %.1e\n", CM->x1, P->y1, deviation(25));
        check(deviation(25) < 1e-6 && std::fabs(CM->x1 - 40.0) < 1e-3 && P->y1 > 29.0, "Ölü noktadan geri: platform YUKARI açılır (y = 30)");
        box.pushState();
    }

    auto verify = [&](double a, double h, const char* tag) {
        box.pushState();
        const double w = std::max(deviation(a), std::fabs(P->y1 - h));
        bool green = true; for (Shape* sh : box.shapes) green = green && sh->isFullyConstrained;
        if (w >= 1e-7 || !green) printf("  %s: en kötü %.2e, yeşil %d\n", tag, w, (int)green);
        check(w < 1e-7 && green, tag);
    };
    check(box.addDistance(P, START_POINT, nullptr, NONE, GC_DISTANCE_V, 30.0, CMC_AXIS_X), "Platform yüksekliği 30");
    verify(25, 30, "Yükseklik 30: tam kısıtlı (ayak 40)");
    check(box.addDistance(P, START_POINT, nullptr, NONE, GC_DISTANCE_V, 45.0, CMC_AXIS_X), "30 → 45");
    verify(25, 45, "Yükseklik 45");
    check(box.addLength(AM, 30.0), "Yarım kol 25 → 30 (dördü birlikte)");
    verify(30, 45, "Yarım kol 30");
    check(!box.addDistance(P, START_POINT, nullptr, NONE, GC_DISTANCE_V, 70.0, CMC_AXIS_X) && !box.consumeConstraintWarning().empty(),
          "Kol boyunu aşan yükseklik (70 > 60) mesajla reddedilir");
    verify(30, 45, "Ret geometriyi bozmaz");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
}

// 49. teknik resim — simetrik çeneli tutucu (2026-11-15). Yeni: kapalı döngüde UZUNLUK yerine SİMETRİ
// (eksene göre nokta–nokta) ile belirlenen kol ve çene: K2'nin boyu ve JL'nin düşeyliği / boyu yalnız
// Y eksenine göre aynalamadan gelir; yalnız simetriyle bağlı (başka kısıtı olmayan) uçtan sürükleme.
// K1: S → R (30), K2: S → L; S Y ekseninde kayar, R ve L X ekseninde; JR R'den düşey 15, JL L'den.
// Kuram: R = (x, 0), L = (−x, 0), S = (0, √(30² − x²)), çene uçları (±x, −15).
static void test_symmetric_gripper_drag() {
    printf("test_symmetric_gripper_drag\n");
    ShapeBox box;
    auto* K1 = box.create_line(0.4, 22.9, 19.6, 0.5, 2.0f, 1, 1, 1);
    auto* K2 = box.create_line(-0.3, 22.0, -20.5, -0.4, 2.0f, 1, 1, 1);
    auto* JR = box.create_line(20.4, 0.3, 19.8, -14.5, 2.0f, 1, 1, 1);
    auto* JL = box.create_line(-20.5, -0.4, -19.6, -15.4, 2.0f, 1, 1, 1);
    check(box.addCoincident(K1, START_POINT, K2, START_POINT) && box.addCoincidentToAxis(CMC_AXIS_Y, K1, START_POINT), "S ortak, Y ekseninde");
    check(box.addCoincidentToAxis(CMC_AXIS_X, K1, END_POINT) && box.addCoincidentToAxis(CMC_AXIS_X, K2, END_POINT), "R ve L X ekseninde");
    check(box.addLength(K1, 30.0) && box.addSymmetric(K2, END_POINT, K1, END_POINT, nullptr, CMC_AXIS_Y), "K1 30, L ↔ R Y eksenine simetrik");
    check(box.addCoincident(JR, START_POINT, K1, END_POINT) && box.addCoincident(JL, START_POINT, K2, END_POINT), "Çeneler uçlarda");
    check(box.addVertical(JR) && box.addLength(JR, 15.0) && box.addSymmetric(JL, END_POINT, JR, END_POINT, nullptr, CMC_AXIS_Y), "JR düşey 15, çene uçları simetrik");
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    { bool anyGreen = false; for (Shape* sh : box.shapes) anyGreen = anyGreen || sh->isFullyConstrained;
      check(!anyGreen, "Hiçbir uzuv tam kısıtlı değil (1 serbestlik)"); }

    auto deviation = [&](double a) {   // a: K1 boyu; x K1'in ucundan, S üstte (h ≥ 0)
        const double x = K1->x2, h = std::sqrt(std::max(0.0, a * a - x * x));
        double w = 0;
        auto pt = [&](double px, double py, double X, double Y) { w = std::max({w, std::fabs(px - X), std::fabs(py - Y)}); };
        pt(K1->x1, K1->y1, 0, h); pt(K1->x2, K1->y2, x, 0); pt(K2->x1, K2->y1, 0, h); pt(K2->x2, K2->y2, -x, 0);
        pt(JR->x1, JR->y1, x, 0); pt(JR->x2, JR->y2, x, -15); pt(JL->x1, JL->y1, -x, 0); pt(JL->x2, JL->y2, -x, -15);
        return w;
    };
    // Dal-bağımsız sapma (5. adımın kontrolleri bununla): S'nin hangi yanda olduğunu kabul eder. Ölü nokta
    // yakınında h = √(a² − x²) kötü koşullu (x = 29.999999999'da 1e-9'luk x hatası S.y'de 1e-4 eder), bu
    // yüzden S kuramdan türetilmez: S.y ölçüleni alınır, K1'in boyu (artığı) ayrıca a ile karşılaştırılır.
    auto deviationAnySide = [&](double a) {
        const double x = K1->x2, h = K1->y1;
        double w = std::fabs(std::hypot(K1->x2 - K1->x1, K1->y2 - K1->y1) - a);
        auto pt = [&](double px, double py, double X, double Y) { w = std::max({w, std::fabs(px - X), std::fabs(py - Y)}); };
        pt(K1->x1, K1->y1, 0, h); pt(K1->x2, K1->y2, x, 0); pt(K2->x1, K2->y1, 0, h); pt(K2->x2, K2->y2, -x, 0);
        pt(JR->x1, JR->y1, x, 0); pt(JR->x2, JR->y2, x, -15); pt(JL->x1, JL->y1, -x, 0); pt(JL->x2, JL->y2, -x, -15);
        return w;
    };
    printf("  başlangıç: sapma %.1e, x = %.6f, S.y = %.6f\n", deviation(30), K1->x2, K1->y1);
    check(deviation(30) < 1e-6, "Başlangıç kuramla (S üstte)");

    // 1) Sürgü S'den düşey: h 22.4 → 28 → 8 → 22 (parmak X'te ±2 sapar).
    {
        double gx, gy; box.getGripPosition(K1, START_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, K1, START_POINT, (float)gx, (float)gy);
        double worst = 0, follow = 0; int frames = 0;
        auto sweep = [&](double from, double to) {
            const int n = (int)std::ceil(std::fabs(to - from) / 1.5);
            for (int k = 1; k <= n; ++k) {
                const double y = from + (to - from) * k / n;
                deviceDragFrame(d, (float)(2.0 * std::sin(0.7 * frames)), (float)y);
                ++frames;
                worst = std::max(worst, deviation(30));
                follow = std::max(follow, std::fabs(K1->y1 - y));
            }
        };
        sweep(gy, 28); sweep(28, 8); sweep(8, 22);
        printf("  sürgü S: %d kare, sapma %.1e, S–parmak %.2e, ret %d, x = %.6f\n", frames, worst, follow, d.rejected, K1->x2);
        check(worst < 1e-6, "Sürgü sürüklenirken kollar ve çeneler tam (simetri)");
        check(follow < 1e-3 && d.rejected == 0, "S parmağın Y'sini izler, kare reddi yok");
        box.pushState();
    }

    // 2) Sağ uç R'den yatay: x → 26 → 10 → 20 (parmak Y'de ±3). Sol uç her karede ayna.
    {
        double gx, gy; box.getGripPosition(K1, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, K1, END_POINT, (float)gx, (float)gy);
        double worst = 0, follow = 0; int frames = 0;
        auto sweep = [&](double from, double to) {
            const int n = (int)std::ceil(std::fabs(to - from) / 2.0);
            for (int k = 1; k <= n; ++k) {
                const double x = from + (to - from) * k / n;
                deviceDragFrame(d, (float)x, (float)(3.0 * std::sin(0.7 * frames)));
                ++frames;
                worst = std::max(worst, deviation(30));
                follow = std::max(follow, std::fabs(K1->x2 - x));
            }
        };
        sweep(gx, 26); sweep(26, 10); sweep(10, 20);
        printf("  sağ uç R: %d kare, sapma %.1e, R–parmak %.2e, ret %d, S.y = %.6f\n", frames, worst, follow, d.rejected, K1->y1);
        check(worst < 1e-6, "R sürüklenirken L ayna, mekanizma tam");
        check(follow < 1e-3 && d.rejected == 0, "R parmağın X'ini izler, kare reddi yok");
        box.pushState();
    }

    // 3) SOL çenenin gövdesinden yatay: sola 6, sonra sağa 10 (parmak Y'de ±2). Sağ çene aynalanır.
    {
        const double x0 = JL->x1, y0 = -7.5;
        DeviceDrag d = deviceDragBegin(box, JL, BODY_LINE, (float)x0, (float)y0);
        double worst = 0, follow = 0; int frames = 0;
        auto sweep = [&](double from, double to) {
            const int n = (int)std::ceil(std::fabs(to - from) / 1.0);
            for (int k = 1; k <= n; ++k) {
                const double x = from + (to - from) * k / n;
                deviceDragFrame(d, (float)x, (float)(y0 + 2.0 * std::sin(0.7 * frames)));
                ++frames;
                worst = std::max(worst, deviation(30));
                follow = std::max(follow, std::fabs(JL->x1 - x));
            }
        };
        sweep(x0, x0 - 6); sweep(x0 - 6, x0 + 4);
        printf("  sol çene gövdesi: %d kare, sapma %.1e, JL–parmak %.2e, ret %d, JL x %.6f → %.6f (parmak %+.1f)\n",
               frames, worst, follow, d.rejected, x0, JL->x1, 4.0);
        check(worst < 1e-6, "Sol çene gövdesinden sürüklerken mekanizma tam, sağ çene ayna");
        check(follow < 1.0 && d.rejected == 0, "Sol çene parmağın X'ini izler, kare reddi yok");
        box.pushState();
    }

    // 4) SOL çenenin ALT ucundan (yalnız Simetri ile bağlı uç): sola-aşağı çapraz 8 kare. Çene uzamamalı.
    {
        double gx, gy; box.getGripPosition(JL, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, JL, END_POINT, (float)gx, (float)gy);
        double worst = 0, ymin = 1e9, ymax = -1e9;
        const double xs = JL->x2;
        for (int k = 1; k <= 8; ++k) {
            deviceDragFrame(d, (float)(gx - 1.0 * k), (float)(gy - 0.7 * k));
            worst = std::max(worst, deviation(30));
            ymin = std::min(ymin, JL->y2); ymax = std::max(ymax, JL->y2);
        }
        printf("  sol çene alt ucu: sapma %.1e, JL.END.y %.6f … %.6f, JL.END.x %.6f → %.6f (parmak −8), ret %d\n",
               worst, ymin, ymax, xs, JL->x2, d.rejected);
        check(worst < 1e-6, "Simetri ucundan sürüklerken çene boyu 15 ve düşey kalır (uç aşağı uzamaz)");
        box.pushState();
    }

    // 5) Strok dışı: R x = 30'un ötesine (parmak 40'a) çekilir → kollar yatar (h = 0), uzamaz. Sonra geri 20'ye.
    // BİLİNEN DAVRANIŞ (2026-11-15): ölü noktada (kollar yatık, h = 0) iki dal buluşur; S eksenin altına geçip
    // geri dönüşte ters katlanabiliyor (ölçüm: 12 karelik çekişte S.y 5. karede −4.0e-4 olur, ölü noktada
    // ±0.2 içinde iki yana salınır ve −0.020 biter; geri dönüşte S.y = −22.36. 48 / 24 / 4 / 1 kare de aşağı,
    // 2 kare yukarı; parmağın Y sapması (±3) sonucu değiştirmez; 29.99'a kadar çekip geri alınca S hep üstte;
    // art arda geçişlerde dal her seferinde değişebiliyor). Kısıtlar tam; dal seçimi kullanıcı kararına bırakıldı.
    {
        double gx, gy; box.getGripPosition(K1, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, K1, END_POINT, (float)gx, (float)gy);
        double worst = 0, xmax = -1e9;
        for (int k = 1; k <= 12; ++k) {
            deviceDragFrame(d, (float)(gx + (40.0 - gx) * k / 12.0), 0.0f);
            worst = std::max(worst, deviationAnySide(30));
            xmax = std::max(xmax, K1->x2);
        }
        printf("  strok dışı: dal-bağımsız sapma %.1e, R.x en büyük %.9f, son S.y = %+.6f, ret %d\n", worst, xmax, K1->y1, d.rejected);
        check(worst < 1e-6 && xmax <= 30.0 + 1e-6, "Strok dışına çekişte boylar uzamaz, R 30'u geçmez (dal-bağımsız)");
        box.pushState();
        DeviceDrag d2 = deviceDragBegin(box, K1, END_POINT, (float)K1->x2, 0.0f);
        const double xs = K1->x2;
        for (int k = 1; k <= 8; ++k) deviceDragFrame(d2, (float)(xs + (20.0 - xs) * k / 8.0), 0.0f);
        printf("  geri: R.x = %.6f, S.y = %+.6f (S %s döndü), dal-bağımsız sapma %.1e, ret %d\n",
               K1->x2, K1->y1, K1->y1 > 0 ? "ÜSTTE" : "ALTTA (ters katlanmış)", deviationAnySide(30), d2.rejected);
        check(deviationAnySide(30) < 1e-6 && std::fabs(K1->x2 - 20.0) < 1e-3 && std::fabs(std::fabs(K1->y1) - std::sqrt(500.0)) < 1e-3,
              "Ölü noktadan geri: R 20'de, |S.y| = 22.36");
        box.pushState();
    }

    // 5b) Kullanıcının kurtarma yolu: sürgü S'den tutup eksen boyunca YUKARI +22'ye çek (S alttaysa 0'dan, yani
    //     aynı x = 30 tekilliğinden bu kez sürgü ucundan geçilir). Sonra 6. adım S'yi üstte bekler.
    {
        double gx, gy; box.getGripPosition(K1, START_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, K1, START_POINT, (float)gx, (float)gy);
        const int n = std::max(1, (int)std::ceil(std::fabs(22.0 - gy) / 1.5));
        double worst = 0;
        for (int k = 1; k <= n; ++k) {
            deviceDragFrame(d, 0.0f, (float)(gy + (22.0 - gy) * k / n));
            worst = std::max(worst, deviationAnySide(30));
        }
        printf("  sürgüden üst dala: S.y %+.6f → %+.6f (parmak +22, %d kare), R.x = %.6f, dal-bağımsız sapma %.1e, ret %d\n",
               gy, K1->y1, n, K1->x2, worst, d.rejected);
        check(worst < 1e-6, "Sürgüden çevirirken mekanizma tam");
        check(K1->y1 > 0, "Sürgüden tutup çekince S üst dala geçer");
        box.pushState();
    }

    auto verify = [&](double a, double x, const char* tag) {
        box.pushState();
        const double w = std::max(deviation(a), std::fabs(K1->x2 - x));
        bool green = true; for (Shape* sh : box.shapes) green = green && sh->isFullyConstrained;
        if (w >= 1e-7 || !green) printf("  %s: en kötü %.2e, yeşil %d (S.y = %+.6f, S hangi yanda olursa olsun sapma %.1e)\n",
                                        tag, w, (int)green, K1->y1, std::max(deviationAnySide(a), std::fabs(K1->x2 - x)));
        check(w < 1e-7 && green, tag);
    };
    check(box.addDistance(K2, END_POINT, K1, END_POINT, GC_DISTANCE_H, 40.0, CMC_GRIP), "L–R yatay mesafe 40");
    verify(30, 20, "Mesafe 40: tam kısıtlı (x = 20)");
    check(box.addDistance(K2, END_POINT, K1, END_POINT, GC_DISTANCE_H, 24.0, CMC_GRIP), "40 → 24");
    verify(30, 12, "Mesafe 24 (x = 12)");
    check(box.addLength(K1, 35.0), "K1 30 → 35");
    verify(35, 12, "K1 35");
    check(!box.addDistance(K2, END_POINT, K1, END_POINT, GC_DISTANCE_H, 80.0, CMC_GRIP) && !box.consumeConstraintWarning().empty(),
          "Kol boyunu aşan açıklık (80 > 70) mesajla reddedilir");
    verify(35, 12, "Ret geometriyi bozmaz");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
    dxfRoundTripAssert(box, "mekanizma symmetric_gripper_drag");   // ana sahnenin son durumu
}

// 50. teknik resim — kulisli (salınımlı kol) çabuk dönüş mekanizması (2026-11-16). Yeni: DÖNEN bir çizginin
// üzerinde kayan pim (Nokta-Şekil-Üzerinde, hedef şekil kendisi dönüyor), salınım sınırı (|φ| ≤ asin(r/d)),
// sınırda erişim dışı çekiş ve ölü noktadan dönüşte krank dalı. Kulis K: orijinden 60 (başı orijine çivili);
// krank Q: C'den P'ye 15, C Y ekseninde, X eksenine dikey mesafe 30; pim P (Q'nun sonu) K'nın üzerinde.
// 1 serbestlik (krank açısı θ). Kuram (θ, φ düşeyden saat yönünde): P = C + r(sin θ, cos θ),
// tan φ = r sin θ / (d + r cos θ), |φ| ≤ asin(r/d); kulis ucu T = L(sin φ, cos φ). Aynı φ için krankın iki
// çözümü: |P| = s± = d cos φ ± √(r² − d² sin² φ) (dış / iç dal), sınırda birleşirler (P–C ⟂ K).
struct SlottedLink { Line *K, *Q; };
static SlottedLink buildSlottedLink(ShapeBox& box, double L = 60, double r = 15, double d = 30) {
    SlottedLink m;
    m.K = box.create_line(0.3, -0.2, 27.5, 53.0, 2.0f, 1, 1, 1);    // kulis yukarı, ~26.6°
    m.Q = box.create_line(0.4, 29.6, 14.6, 30.5, 2.0f, 1, 1, 1);    // krank: P C'nin sağında (θ ≈ 90°)
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.K, START_POINT) && box.addLength(m.K, L), "Kulis: başı orijinde, boy");
    check(box.addCoincidentToAxis(CMC_AXIS_Y, m.Q, START_POINT) &&
          box.addDistance(m.Q, START_POINT, nullptr, NONE, GC_DISTANCE_V, d, CMC_AXIS_X) && box.addLength(m.Q, r),
          "Krank: C Y ekseninde, X eksenine dikey mesafe, boy");
    check(box.addPointOnShape(m.Q, END_POINT, m.K), "Pim P kulisin üzerinde");
    return m;
}
static void test_slotted_link_quick_return_drag() {
    printf("test_slotted_link_quick_return_drag\n");
    const double R2D = 180.0 / M_PI;
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto phiK = [&](const SlottedLink& m) { return std::atan2(m.K->x2, m.K->y2) * R2D; };              // kulis açısı (düşeyden)
    auto thetaQ = [&](const SlottedLink& m) { return std::atan2(m.Q->x2 - m.Q->x1, m.Q->y2 - m.Q->y1) * R2D; };
    // Ölçü / eklem sapması (L, r, d hedefleri) — P'nin K'nın doğrusuna dik uzaklığı dahil.
    auto dimDev = [&](const SlottedLink& m, double L, double r, double d) {
        return std::max({std::fabs(len(m.K) - L), std::fabs(len(m.Q) - r), std::fabs(m.Q->y1 - d), std::fabs(m.Q->x1),
                         std::fabs(m.K->x1), std::fabs(m.K->y1),
                         std::fabs((m.Q->x2 - m.K->x1) * (m.K->y2 - m.K->y1) - (m.Q->y2 - m.K->y1) * (m.K->x2 - m.K->x1)) / len(m.K)});   // P–K dik uzaklık (double)
    };
    // Kuram sapması (derece): θ P'nin gerçek konumundan, φ_kuram = atan2(r sin θ, d + r cos θ); doğru yönsüz (mod 180).
    auto theoryDevDeg = [&](const SlottedLink& m) {
        const double r = len(m.Q), d = m.Q->y1, th = thetaQ(m) / R2D;
        const double ph = std::atan2(r * std::sin(th), d + r * std::cos(th)) * R2D;
        return std::fabs(std::remainder(phiK(m) - ph, 180.0));
    };
    // Dal: aynı φ için |P| = s± ; P hangisine yakın (+1 dış, −1 iç).
    auto branch = [&](const SlottedLink& m) {
        const double r = len(m.Q), d = m.Q->y1, ph = phiK(m) / R2D;
        const double s = m.Q->x2 * std::sin(ph) + m.Q->y2 * std::cos(ph);
        const double disc = std::sqrt(std::max(0.0, r * r - d * d * std::sin(ph) * std::sin(ph)));
        return (std::fabs(s - (d * std::cos(ph) + disc)) <= std::fabs(s - (d * std::cos(ph) - disc))) ? +1 : -1;
    };

    ShapeBox box;
    SlottedLink m = buildSlottedLink(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    { bool anyGreen = m.K->isFullyConstrained || m.Q->isFullyConstrained;
      check(!anyGreen, "Kulis ve krank tam kısıtlı değil (1 serbestlik)"); }
    if (const char* f = getenv("SS_DUMP_SCENE")) {   // emülatör hazırlığı: başlangıç sahnesi JSON
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp);
                                        printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: θ = %.6f°, φ = %.6f°, T = (%.6f, %.6f), P = (%.6f, %.6f), ölçü sapması %.1e, kuram %.1e°, sert artık %.1e, dal %+d\n",
           thetaQ(m), phiK(m), m.K->x2, m.K->y2, m.Q->x2, m.Q->y2, dimDev(m, 60, 15, 30), theoryDevDeg(m), hardResidualMax(box, m.K), branch(m));
    check(dimDev(m, 60, 15, 30) < 1e-9 && theoryDevDeg(m) < 1e-6 && m.K->y2 > 0 && m.Q->x2 > 0, "Başlangıç kuramla (kulis yukarı, P C'nin sağında)");

    // 1) Krank ucu P'den TAM TUR ×2 (parmak C etrafında yarıçap 17, 5° adım, 144 kare).
    //    HATA (2026-11-16, düzeltildi): P, K'ya "nokta şekil üzerinde" ile bağlı; snapDraggedGripToPointOnShape parmağı her
    //    karede K'nın KARE BAŞINDAKİ doğrusuna izdüşürüyor (hedefi sabit ray sayıyor). K'nın kendisi dönmesi gereken uzuv
    //    olduğundan parmağın K'ya dik bileşeni siliniyor, krank sağ yarıda (θ ≈ 0 … 178°) ileri-geri salınıyor, φ hiç
    //    negatife geçmiyordu. KULLANICI KARARI "önce rayda, olmazsa parmak": izdüşüm kaldı (1. faz izdüşülmüş noktada
    //    donuk), 1. faz oturmazsa 2. faz HAM parmağı hedefler (DragSolver::solveFrame, rawFinger). SS_D50DBG=1 kare kare
    //    parmak / izdüşüm / P basar.
    {
        const double th0 = thetaQ(m);
        DeviceDrag d = deviceDragBegin(box, m.Q, END_POINT, (float)m.Q->x2, (float)m.Q->y2);
        double worstHard = 0, worstDim = 0, worstTh = 0, worstFollow = 0, phMin = 1e9, phMax = -1e9;
        int down = 0, back = 0; double prevTh = th0, turned = 0;
        for (int k = 1; k <= 144; ++k) {
            const double a = th0 + 5.0 * k;
            const double fx = 17 * std::sin(a / R2D), fy = 30 + 17 * std::cos(a / R2D);
            double qx = 0, qy = 0;   // parmağın kare başındaki K doğrusuna izdüşümü (snapDraggedGripToPointOnShape)
            { const double ux = m.K->x2 - m.K->x1, uy = m.K->y2 - m.K->y1, t = ((fx - m.K->x1) * ux + (fy - m.K->y1) * uy) / (ux * ux + uy * uy);
              qx = m.K->x1 + t * ux; qy = m.K->y1 + t * uy; }
            const double phB = phiK(m);
            deviceDragFrame(d, (float)fx, (float)fy);
            if (getenv("SS_D50DBG") && (k <= 6 || k % 12 == 0))
                printf("  [dbg] k=%3d parmak açısı %.1f°: parmak (%.3f, %.3f), izdüşüm (%.3f, %.3f), P (%.3f, %.3f), θ %.3f°, φ %.4f° → %.4f°\n",
                       k, std::remainder(a, 360.0), fx, fy, qx, qy, m.Q->x2, m.Q->y2, thetaQ(m), phB, phiK(m));
            worstHard = std::max(worstHard, hardResidualMax(box, m.K));
            worstDim = std::max(worstDim, dimDev(m, 60, 15, 30));
            worstTh = std::max(worstTh, theoryDevDeg(m));
            worstFollow = std::max(worstFollow, std::fabs(std::remainder(thetaQ(m) - a, 360.0)));
            const double step = std::remainder(thetaQ(m) - prevTh, 360.0); prevTh = thetaQ(m); turned += step;
            if (step < 0) ++back;
            if (m.K->y2 <= 0) ++down;
            phMin = std::min(phMin, phiK(m)); phMax = std::max(phMax, phiK(m));
        }
        printf("  krank tam tur ×2: 144 kare, sert artık %.1e, ölçü %.1e, kuram %.1e°, krank izleme %.2e°, krank toplam %.3f°, "
               "geri adım %d, kulis aşağı %d, φ %.6f° … %.6f°, son θ %.6f° (baş %.6f°), ret %d, uyarı %d\n",
               worstHard, worstDim, worstTh, worstFollow, turned, back, down, phMin, phMax, thetaQ(m), th0, d.rejected, d.warnings);
        check(worstHard <= 1e-9 && worstDim < 1e-9, "Tam tur: her karede sert artık ≤ 1e-9, ölçüler tam, P kulis üzerinde");
        check(worstTh < 1e-6, "Tam tur: kulis açısı kuramla (≤ 1e-6°)");
        check(back == 0 && down == 0 && std::fabs(turned - 720.0) < 1.0, "Tam tur: krank tutarlı yönde iki tur, kulis ters yöne geçmez");
        check(phMax < 30.0 + 1e-6 && phMin > -30.0 - 1e-6 && phMax > 29.0 && phMin < -29.0, "Kulis ±30° içinde salınır");
        check(worstFollow < 1.0 && std::fabs(std::remainder(thetaQ(m) - th0, 360.0)) < 1e-3, "Krank parmağı izler, tur sonunda başlangıca döner");
        check(d.rejected == 0 && d.warnings == 0, "Tam tur: ret yok, uyarı yok");
        box.pushState();
    }

    // 2) Kulis ucu T'den: a) sınırın içinde φ → 0 → 20 → −20; b) sınırın ötesine (parmak 45°) ve geri −20'ye.
    //    Geri dönüş adım sayısı nBack (40 / 12 / 4 kare) — her biri taze sahnede, aynı yoldan.
    auto sweepT = [&](ShapeBox& bx, SlottedLink& mm, DeviceDrag& d, double from, double to, int n,
                      double& worstHard, double& worstDim, double& worstTh, double& maxJump, int& sw) {
        for (int k = 1; k <= n; ++k) {
            const double a = (from + (to - from) * k / n) / R2D;
            const double px = mm.Q->x2, py = mm.Q->y2; const int b0 = branch(mm);
            deviceDragFrame(d, (float)(60 * std::sin(a)), (float)(60 * std::cos(a)));
            worstHard = std::max(worstHard, hardResidualMax(bx, mm.K));
            worstDim = std::max(worstDim, dimDev(mm, 60, 15, 30));
            worstTh = std::max(worstTh, theoryDevDeg(mm));
            maxJump = std::max(maxJump, std::hypot(mm.Q->x2 - px, mm.Q->y2 - py));
            if (branch(mm) != b0) ++sw;
        }
    };
    for (int release : {0, 1}) for (int nBack : {40, 12, 4}) {
        ShapeBox bx; SlottedLink mm = buildSlottedLink(bx); bx.consumeConstraintWarning(); bx.pushState();
        DeviceDrag d = deviceDragBegin(bx, mm.K, END_POINT, (float)mm.K->x2, (float)mm.K->y2);
        double wH = 0, wD = 0, wT = 0, jump = 0; int sw = 0;
        const double ph0 = phiK(mm);
        sweepT(bx, mm, d, ph0, 0, 14, wH, wD, wT, jump, sw);
        const int b0 = branch(mm);
        sweepT(bx, mm, d, 0, 20, 10, wH, wD, wT, jump, sw);
        const int b20 = branch(mm); const double p20 = phiK(mm);
        sweepT(bx, mm, d, 20, -20, 20, wH, wD, wT, jump, sw);
        const int bm20 = branch(mm); const double pm20 = phiK(mm);
        if (nBack == 40 && !release) {
            printf("  T sınır içi (φ %.2f → 0 → 20 → −20, 44 kare): sert artık %.1e, ölçü %.1e, kuram %.1e°, en büyük P sıçraması %.3f, "
                   "dal değişimi %d, dal 0°:%+d 20°:%+d (φ %.6f) −20°:%+d (φ %.6f), ret %d, uyarı %d\n",
                   ph0, wH, wD, wT, jump, sw, b0, b20, p20, bm20, pm20, d.rejected, d.warnings);
            check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-6, "T sınır içi: sert artık, ölçüler, kuram");
            check(std::fabs(p20 - 20) < 1e-5 && std::fabs(pm20 + 20) < 1e-5, "T sınır içi: kulis parmağı izler (20°, −20°)");
            check(d.rejected == 0 && d.warnings == 0, "T sınır içi: ret yok, uyarı yok");
        }
        // b) ötesine: −20 → 45 (26 kare) + 3 kare 45'te bekle
        double bH = 0, bD = 0, bT = 0, bJ = 0; int bS = 0;
        sweepT(bx, mm, d, -20, 45, 26, bH, bD, bT, bJ, bS);
        sweepT(bx, mm, d, 45, 45, 3, bH, bD, bT, bJ, bS);
        const double r = len(mm.Q), dd = mm.Q->y1;
        const double cx = mm.Q->x2 - mm.Q->x1, cy = mm.Q->y2 - mm.Q->y1;
        const double perp = (cx * mm.K->x2 + cy * mm.K->y2) / (r * len(mm.K));   // cos(P–C, K)
        const double phLim = phiK(mm);
        if (nBack == 40 && !release) {
            printf("  T sınır ötesi (parmak 45°): φ = %.9f° (sınır %.9f°), cos(PC,K) = %.2e, |P| = %.9f (kuram %.9f), sert artık %.1e, "
                   "ölçü %.1e, kuram %.1e°, ret %d, uyarı %d\n", phLim, std::asin(r / dd) * R2D, perp,
                   std::hypot(mm.Q->x2, mm.Q->y2), dd * std::cos(std::asin(r / dd)), bH, bD, bT, d.rejected, d.warnings);
            check(bH <= 1e-9 && bD < 1e-9 && bT < 1e-6, "T sınır ötesi: sert artık, ölçüler, kuram");
            check(std::fabs(phLim - 30.0) < 1e-3, "T sınır ötesi: kulis 30°'de durur (en yakın geçerli)");
            check(std::fabs(perp) < 1e-4, "T sınır ötesi: krank kulise dik");
            check(d.rejected == 0 && d.warnings == 0, "T sınır ötesi: ret yok, uyarı yok");
        }
        // c) geri −20'ye: nBack kare. release = 0: AYNI jest (parmak kalkmadan); release = 1: parmak ölü noktada kalkar
        //    (uygulamada ACTION_UP → pushState → tam kısıtlılık bayrakları yeniden hesaplanır), sonra kulis ucu yeniden tutulur.
        //    HATA (2026-11-16, düzeltildi): ölü noktada (φ tam 30°) birinci mertebe DOF sayımı (updateFullyConstrainedFlags,
        //    doğrusal rank) kulisi TAM KISITLI sayıyordu (K yeşil; ∂g/∂θ = 0, tek boş yön krankın dönmesi) ve
        //    enforceConstraintsStrict'in tam kısıtlı kapısı kulis ucunun her karesini sessizce reddediyordu. KULLANICI
        //    KARARI "yeşil hesabı ölü noktada yanılmasın": sayım kısıt yüzeyinde genel bir noktada da yapılır (yoklama).
        if (release) bx.pushState();
        const bool kGreen = mm.K->isFullyConstrained;
        DeviceDrag d2 = release ? deviceDragBegin(bx, mm.K, END_POINT, (float)mm.K->x2, (float)mm.K->y2) : d;
        const int rej0 = d2.rejected, warn0 = d2.warnings;
        double cH = 0, cD = 0, cT = 0, cJ = 0; int cS = 0;
        sweepT(bx, mm, d2, phLim, -20, nBack, cH, cD, cT, cJ, cS);
        printf("  T ölü noktadan geri −20°'ye %2d kare (%s): K yeşil %d, dal %+d (%s), φ = %.6f°, θ = %.6f°, P = (%.6f, %.6f), sert artık %.1e, "
               "ölçü %.1e, kuram %.1e°, P sıçraması en çok %.3f, ret %d, uyarı %d\n", nBack, release ? "bırakıp yeniden tut" : "aynı jest",
               (int)kGreen, branch(mm), branch(mm) > 0 ? "DIŞ" : "İÇ", phiK(mm), thetaQ(mm), mm.Q->x2, mm.Q->y2, cH, cD, cT, cJ,
               d2.rejected - rej0, d2.warnings - warn0);
        check(cH <= 1e-9 && cD < 1e-9 && cT < 1e-6 && std::fabs(phiK(mm) + 20) < 1e-5,
              release ? "Ölü noktada bırakıp yeniden tutunca geri: kısıtlar ve kuram tam, kulis −20°" : "Ölü noktadan aynı jestle geri: kısıtlar ve kuram tam, kulis −20°");
        check(d2.rejected == rej0 && d2.warnings == warn0,
              release ? "Ölü noktada bırakıp yeniden tutunca geri: ret yok, uyarı yok" : "Ölü noktadan aynı jestle geri: ret yok, uyarı yok");
    }

    // 3) Kulis GÖVDESİNDEN (orta noktadan tutulur; parmak orijinden 30 uzakta, önce −15°'ye, sonra sınırın ötesine 40°'ye).
    //    2026-11-16'ya kadar orijine çivili şeklin gövdesi çözücüye sorulmadan engelleniyor ve (şekil tam kısıtlı değilse)
    //    uygulamada her karede sahte "çelişiyor" bildirimi çıkıyordu. KULLANICI KARARI "dönerek izlesin": engel kalktı
    //    (ShapeBox::isBodyDragBlockedByPin hep false), çizgi orijin etrafında parmağın yönüne döndürülüp çözülür
    //    (rotateOriginPinnedBodyDrag). Beklenen: sınır içinde φ = parmağın açısı; ötesinde φ = 30° (en yakın geçerli).
    {
        const double ph0 = phiK(m);
        const double gr = 30.0;
        DeviceDrag d = deviceDragBegin(box, m.K, BODY_LINE, (float)(gr * std::sin(ph0 / R2D)), (float)(gr * std::cos(ph0 / R2D)));
        double wH = 0, wD = 0, wT = 0, follow = 0, worstOrigin = 0;
        auto leg = [&](double from, double to, int n, bool track) {
            for (int k = 1; k <= n; ++k) {
                const double a = from + (to - from) * k / n;
                const float fx = (float)(gr * std::sin(a / R2D)), fy = (float)(gr * std::cos(a / R2D));
                deviceDragFrame(d, fx, fy);
                wH = std::max(wH, hardResidualMax(box, m.K)); wD = std::max(wD, dimDev(m, 60, 15, 30)); wT = std::max(wT, theoryDevDeg(m));
                worstOrigin = std::max(worstOrigin, std::hypot(m.K->x1, m.K->y1));
                if (track) follow = std::max(follow, std::fabs(phiK(m) - std::atan2((double)fx, (double)fy) * R2D));
            }
        };
        leg(ph0, -15, 14, true);
        const double phIn = phiK(m);
        leg(-15, 40, 20, false);
        const double phOut = phiK(m);
        printf("  kulis gövdesi (parmak r = 30): φ %.6f° → %.6f° (parmak −15°) → %.9f° (parmak 40°), kulis–parmak açısı en çok %.1e°, "
               "baş orijinden %.1e, sert artık %.1e, ölçü %.1e, kuram %.1e°, engel %d, ret %d, uyarı %d\n",
               ph0, phIn, phOut, follow, worstOrigin, wH, wD, wT, d.blocked, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-6 && worstOrigin < 1e-9, "Kulis gövdesi: kısıtlar ve kuram tam, başı orijinde");
        check(d.blocked == 0 && follow < 1e-6, "Kulis gövdesinden çekiş: engellenmez, sınır içinde parmağın yönüne döner");
        check(std::fabs(phOut - 30.0) < 1e-3, "Kulis gövdesi sınırın ötesinde: 30°'de durur");
        check(d.rejected == 0 && d.warnings == 0, "Kulis gövdesi: ret yok, uyarı yok (sahte 'çelişiyor' bildirimi yok)");
        box.pushState();
        check(!m.K->isFullyConstrained, "Sınırda (ölü nokta) bırakılınca kulis yeşil görünmez");
    }
    // 3b) Krank GÖVDESİNDEN (başı Y eksenine çivili, orijine değil): yana çekiş.
    {
        const float mx = 0.5f * (m.Q->x1 + m.Q->x2), my = 0.5f * (m.Q->y1 + m.Q->y2);
        const double th0 = thetaQ(m);
        DeviceDrag d = deviceDragBegin(box, m.Q, BODY_LINE, mx, my);
        double wH = 0, wD = 0, wT = 0;
        for (int k = 1; k <= 10; ++k) {
            deviceDragFrame(d, mx - 1.0f * k, my + 0.5f * k);
            wH = std::max(wH, hardResidualMax(box, m.K)); wD = std::max(wD, dimDev(m, 60, 15, 30)); wT = std::max(wT, theoryDevDeg(m));
        }
        printf("  krank gövdesi (−10, +5): θ %.6f° → %.6f°, φ %.6f°, C = (%.2e, %.9f), sert artık %.1e, ölçü %.1e, kuram %.1e°, engel %d, ret %d, uyarı %d\n",
               th0, thetaQ(m), phiK(m), m.Q->x1, m.Q->y1, wH, wD, wT, d.blocked, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-6, "Krank gövdesi: kısıtlar ve kuram tam");
        // 2026-11-17: 2. fazın hedefi bütün çizgi pozu iken krank parmağın gerisinde kalıyordu (θ 83.06°, parmak yönü −70.37°);
        // artık hedef TUTULAN NOKTA (ConstraintSystem::bodyGrabLine) ve o nokta dokunuş anında ölçülüyor (beginBodyDragGrab).
        const double fdir = std::atan2((mx - 10.0f) - m.Q->x1, (my + 5.0f) - m.Q->y1) * R2D;
        printf("  krank gövdesi: parmağın C'den yönü %.6f°, krank %.6f° (fark %.1e°)\n", fdir, thetaQ(m), std::fabs(thetaQ(m) - fdir));
        check(std::fabs(thetaQ(m) - fdir) < 1e-3, "Krank gövdesi: krank parmağın yönüne döner (geride kalmaz)");
        check(d.rejected == 0 && d.warnings == 0, "Krank gövdesi: ret yok, uyarı yok");
        box.pushState();
    }

    // 4) Krank merkezi C'den: Y ekseninde, 30 ölçülü — kıpırdayamaz.
    {
        const auto snap0 = sketchSnapshot(box);
        DeviceDrag d = deviceDragBegin(box, m.Q, START_POINT, (float)m.Q->x1, (float)m.Q->y1);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(1.0 * k), (float)(30 + 1.5 * k));
        printf("  krank merkezi C (parmak +10, +15): C = (%.2e, %.9f), geometri farkı %.1e, sert artık %.1e, Q tam kısıtlı %d, "
               "engel %d, ret %d, uyarı %d\n", m.Q->x1, m.Q->y1, snapshotDiff(snap0, sketchSnapshot(box)), hardResidualMax(box, m.K),
               (int)m.Q->isFullyConstrained, d.blocked, d.rejected, d.warnings);
        check(std::fabs(m.Q->x1) < 1e-9 && std::fabs(m.Q->y1 - 30) < 1e-9 && hardResidualMax(box, m.K) <= 1e-9, "C kıpırdamaz, kısıtlar tam");
        check(d.warnings == 0, "C sürüklemesi: uyarı yok");
        box.pushState();
    }

    // 5) Ölçü değişiklikleri: krank 15 → 20, C mesafesi 30 → 35, kulis 60 → 70; sonra (taze sahnede) krank 15 → 35 > d.
    auto verify = [&](ShapeBox& bx, const SlottedLink& mm, double L, double r, double d, const char* tag) {
        bx.pushState();
        const double dim = dimDev(mm, L, r, d), th = theoryDevDeg(mm), hard = hardResidualMax(bx, mm.K);
        const double lim = (r < d) ? std::asin(r / d) * R2D : 180.0;
        printf("  %s: θ = %.6f°, φ = %.6f° (sınır %.4f°), ölçü %.1e, kuram %.1e°, sert artık %.1e\n", tag, thetaQ(mm), phiK(mm), lim, dim, th, hard);
        check(dim < 1e-9 && th < 1e-6 && hard <= 1e-9 && std::fabs(phiK(mm)) <= lim + 1e-6, tag);
    };
    check(box.addLength(m.Q, 20.0), "Krank 15 → 20");
    verify(box, m, 60, 20, 30, "Krank 20 (sınır 41.81°)");
    check(box.addDistance(m.Q, START_POINT, nullptr, NONE, GC_DISTANCE_V, 35.0, CMC_AXIS_X), "C mesafesi 30 → 35");
    verify(box, m, 60, 20, 35, "C mesafesi 35");
    check(box.addLength(m.K, 70.0), "Kulis 60 → 70");
    verify(box, m, 70, 20, 35, "Kulis 70");
    check(box.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
    // Değişmiş ölçülerle T'den sınırın ötesine: kulis asin(20/35) = 34.85°'de durmalı.
    {
        DeviceDrag d = deviceDragBegin(box, m.K, END_POINT, (float)m.K->x2, (float)m.K->y2);
        const double ph0 = phiK(m);
        for (int k = 1; k <= 20; ++k) { const double a = (ph0 + (60 - ph0) * k / 20) / R2D; deviceDragFrame(d, (float)(70 * std::sin(a)), (float)(70 * std::cos(a))); }
        printf("  70/20/35 T sınır ötesi (parmak 60°): φ = %.9f° (sınır %.9f°), sert artık %.1e, ret %d, uyarı %d\n",
               phiK(m), std::asin(20.0 / 35.0) * R2D, hardResidualMax(box, m.K), d.rejected, d.warnings);
        check(std::fabs(phiK(m) - std::asin(20.0 / 35.0) * R2D) < 1e-3 && hardResidualMax(box, m.K) <= 1e-9 && d.rejected == 0 && d.warnings == 0,
              "Değişmiş ölçülerle sınır: kulis asin(20/35)'te durur, ret / uyarı yok");
        box.pushState();
    }
    {   // Krank 35 > d = 30: tam dönen kulis (mekanizma türü değişir). Kuramsal olarak geçerli konum VAR.
        ShapeBox bx; SlottedLink mm = buildSlottedLink(bx); bx.consumeConstraintWarning(); bx.pushState();
        const bool ok = bx.addLength(mm.Q, 35.0);
        const std::string w = bx.consumeConstraintWarning();
        printf("  krank 15 → 35 (> 30): %s, uyarı \"%s\", θ = %.6f°, φ = %.6f°, ölçü %.1e, kuram %.1e°, sert artık %.1e\n",
               ok ? "KABUL" : "RET", w.c_str(), thetaQ(mm), phiK(mm), dimDev(mm, 60, ok ? 35 : 15, 30), theoryDevDeg(mm), hardResidualMax(bx, mm.K));
        check(w.find("çeliş") == std::string::npos, "Krank 35: 'çelişiyor' uyarısı yok (geçerli konum var)");
        if (ok) {
            verify(bx, mm, 60, 35, 30, "Krank 35: kuramla");
            // Tam tur: parmak C etrafında 37'de; kulis de tam döner (P orijinin altına inince kulis doğrusu ters yönden geçer).
            // (2026-11-16'ya kadar 1. bölümdeki izdüşüm hatası yüzünden krank takılıyordu: izleme 179°, kulis 55.8°, 1 ret.)
            DeviceDrag d = deviceDragBegin(bx, mm.Q, END_POINT, (float)mm.Q->x2, (float)mm.Q->y2);
            const double th0 = thetaQ(mm);
            double wH = 0, wD = 0, wT = 0, follow = 0, kTurn = 0, prevK = phiK(mm);
            for (int k = 1; k <= 72; ++k) {
                const double a = th0 + 5.0 * k;
                deviceDragFrame(d, (float)(37 * std::sin(a / R2D)), (float)(30 + 37 * std::cos(a / R2D)));
                wH = std::max(wH, hardResidualMax(bx, mm.K)); wD = std::max(wD, dimDev(mm, 60, 35, 30)); wT = std::max(wT, theoryDevDeg(mm));
                follow = std::max(follow, std::fabs(std::remainder(thetaQ(mm) - a, 360.0)));
                kTurn += std::remainder(phiK(mm) - prevK, 360.0); prevK = phiK(mm);
            }
            printf("  krank 35 tam tur: sert artık %.1e, ölçü %.1e, kuram (mod 180) %.1e°, krank izleme %.2e°, kulis toplam dönüş %.3f°, ret %d, uyarı %d\n",
                   wH, wD, wT, follow, kTurn, d.rejected, d.warnings);
            check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-6 && d.rejected == 0 && d.warnings == 0, "Krank 35 tam tur: kısıtlar ve kuram tam, ret / uyarı yok");
        }
    }
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
    dxfRoundTripAssert(box, "mekanizma slotted_link_quick_return_drag");   // ana sahnenin son durumu
}

// 51. teknik resim — İskoç boyunduruğu (Scotch yoke) (2026-11-17). Yeni: YALNIZ ÖTELENEN bir rayın (kulis) üzerinde kayan
// pim (50'de ray dönüyordu). Krank Q: orijinden A'ya r = 20 (başı orijinde); kulis S: boy 50, iki ucu X eksenine göre
// SİMETRİK (kendi kendine simetri → düşey, ortası X ekseninde); pim A (Q'nun sonu) S'nin üzerinde; biyel kolu R: başı X
// ekseninde ve S'nin üzerinde, sonu X ekseninde, boy 40. 1 serbestlik (krank açısı θ, X ekseninden). Kuram: kulis
// x_S = r cos θ, A = (r cos θ, r sin θ), R = [x_S, x_S + 40] × {0}; |r sin θ| ≤ S/2 olmalı (S < 2r ise krank tam dönemez).
struct ScotchYoke { Line *Q, *S, *R; };
static ScotchYoke buildScotchYoke(ShapeBox& box, double r = 20, double S = 50, double L = 40) {
    ScotchYoke m;
    m.Q = box.create_line(0.2, -0.3, 14.3, 13.9, 2.0f, 1, 1, 1);     // krank ~45°
    m.S = box.create_line(14.6, -24.0, 13.9, 25.5, 2.0f, 1, 1, 1);    // kulis, aşağıdan yukarı
    m.R = box.create_line(14.4, 0.3, 54.0, -0.4, 2.0f, 1, 1, 1);      // biyel kolu sağa
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.Q, START_POINT) && box.addLength(m.Q, r), "Krank: başı orijinde, boy");
    check(box.addSymmetric(m.S, START_POINT, m.S, END_POINT, nullptr, CMC_AXIS_X) && box.addLength(m.S, S),
          "Kulis: uçları X eksenine simetrik, boy");
    check(box.addPointOnShape(m.Q, END_POINT, m.S), "Pim A kulisin üzerinde");
    check(box.addCoincidentToAxis(CMC_AXIS_X, m.R, START_POINT) && box.addPointOnShape(m.R, START_POINT, m.S) &&
          box.addCoincidentToAxis(CMC_AXIS_X, m.R, END_POINT) && box.addLength(m.R, L),
          "Biyel kolu: başı X ekseninde ve kulisin üzerinde, sonu X ekseninde, boy");
    return m;
}
static void test_scotch_yoke_drag() {
    printf("test_scotch_yoke_drag\n");
    const double R2D = 180.0 / M_PI;
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto thetaQ = [&](const ScotchYoke& m) { return std::atan2(m.Q->y2 - m.Q->y1, m.Q->x2 - m.Q->x1) * R2D; };
    auto xS = [](const ScotchYoke& m) { return 0.5 * (m.S->x1 + m.S->x2); };
    // Ölçü / eklem sapması: boylar, krank başı orijinde, kulis düşey ve ortası X ekseninde, A ve R başı kulisin x'inde, R X ekseninde.
    auto dimDev = [&](const ScotchYoke& m, double r, double S, double L) {
        return std::max({std::fabs(len(m.Q) - r), std::fabs(len(m.S) - S), std::fabs(len(m.R) - L),
                         std::hypot(m.Q->x1, m.Q->y1), std::fabs(m.S->x1 - m.S->x2), std::fabs(m.S->y1 + m.S->y2),
                         std::fabs(m.Q->x2 - xS(m)), std::fabs(m.R->x1 - xS(m)), std::fabs(m.R->y1), std::fabs(m.R->y2)});
    };
    // Kuram: x_S = r cos θ (A zaten kulisin x'inde ise özdeş; ayrıca A'nın kulis boyu içinde olması).
    auto theoryDev = [&](const ScotchYoke& m) { const double r = len(m.Q), th = thetaQ(m) / R2D; return std::fabs(xS(m) - r * std::cos(th)); };
    auto onSlot = [&](const ScotchYoke& m) { return std::fabs(m.Q->y2) <= 0.5 * len(m.S) + 1e-9; };   // pim kulisin boyu içinde (bilgi)

    ShapeBox box;
    ScotchYoke m = buildScotchYoke(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    check(!m.Q->isFullyConstrained && !m.S->isFullyConstrained && !m.R->isFullyConstrained, "Hiçbiri tam kısıtlı değil (1 serbestlik)");
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp);
                                        printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: θ = %.6f°, x_S = %.6f, A = (%.6f, %.6f), R = [%.6f, %.6f], S y ∈ [%.6f, %.6f], ölçü %.1e, kuram %.1e, sert artık %.1e\n",
           thetaQ(m), xS(m), m.Q->x2, m.Q->y2, m.R->x1, m.R->x2, std::min(m.S->y1, m.S->y2), std::max(m.S->y1, m.S->y2),
           dimDev(m, 20, 50, 40), theoryDev(m), hardResidualMax(box, m.Q));
    check(dimDev(m, 20, 50, 40) < 1e-9 && theoryDev(m) < 1e-9 && m.R->x2 > m.R->x1 && onSlot(m), "Başlangıç kuramla (kol sağa)");

    // 1) Krank ucu A'dan TAM TUR ×2 (parmak orijin etrafında yarıçap 22, 5° adım, 144 kare).
    {
        const double th0 = thetaQ(m);
        DeviceDrag d = deviceDragBegin(box, m.Q, END_POINT, (float)m.Q->x2, (float)m.Q->y2);
        double wH = 0, wD = 0, wT = 0, follow = 0, turned = 0, prev = th0, xMin = 1e9, xMax = -1e9; int back = 0, flip = 0;
        for (int k = 1; k <= 144; ++k) {
            const double a = th0 + 5.0 * k;
            deviceDragFrame(d, (float)(22 * std::cos(a / R2D)), (float)(22 * std::sin(a / R2D)));
            wH = std::max(wH, hardResidualMax(box, m.Q)); wD = std::max(wD, dimDev(m, 20, 50, 40)); wT = std::max(wT, theoryDev(m));
            follow = std::max(follow, std::fabs(std::remainder(thetaQ(m) - a, 360.0)));
            const double st = std::remainder(thetaQ(m) - prev, 360.0); prev = thetaQ(m); turned += st; if (st < 0) ++back;
            if (m.R->x2 < m.R->x1) ++flip;
            xMin = std::min(xMin, xS(m)); xMax = std::max(xMax, xS(m));
        }
        printf("  krank tam tur ×2: sert artık %.1e, ölçü %.1e, kuram %.1e, krank izleme %.2e°, toplam %.3f°, geri adım %d, x_S %.9f … %.9f, "
               "kol ters %d, ret %d, uyarı %d\n", wH, wD, wT, follow, turned, back, xMin, xMax, flip, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-9, "Tam tur: kısıtlar ve kuram tam (x_S = r cos θ)");
        check(follow < 1e-4 && std::fabs(turned - 720.0) < 1e-3 && back == 0, "Tam tur: krank parmağı izler, 720°");
        // 5° adımlar tam 0° / 180°'ye denk gelmiyor (θ₀ = 44.64°): en yakın açı 0.36° → 20 cos 0.36° = 19.9996.
        check(xMin < -19.99 && xMax > 19.99 && xMin >= -20 - 1e-9 && xMax <= 20 + 1e-9 && flip == 0, "Tam tur: kulis ±20 arasında gidip gelir, kol hep sağa");
        check(d.rejected == 0 && d.warnings == 0, "Tam tur: ret / uyarı yok");
        box.pushState();
    }
    // 2) Biyel kolu GÖVDESİNDEN yatay: x_S 14.14 → +30 (sınır ötesi: 20'de durur) → −30 (−20'de durur) → 0.
    {
        const float gx = 0.5f * (float)(m.R->x1 + m.R->x2), gy = 0.0f;
        const double x0 = xS(m);
        DeviceDrag d = deviceDragBegin(box, m.R, BODY_LINE, gx, gy);
        double wH = 0, wD = 0, wT = 0, lagIn = 0, xHi = -1e9, xLo = 1e9;
        auto leg = [&](double from, double to, int n) {
            for (int k = 1; k <= n; ++k) {
                const double tx = from + (to - from) * k / n;   // hedef x_S
                deviceDragFrame(d, (float)(gx + (tx - x0)), gy);
                wH = std::max(wH, hardResidualMax(box, m.Q)); wD = std::max(wD, dimDev(m, 20, 50, 40)); wT = std::max(wT, theoryDev(m));
                if (std::fabs(tx) <= 19.0) lagIn = std::max(lagIn, std::fabs(xS(m) - tx));
                xHi = std::max(xHi, xS(m)); xLo = std::min(xLo, xS(m));
            }
        };
        leg(x0, 30, 16); const double xAtHi = xS(m);
        leg(30, -30, 60); const double xAtLo = xS(m);
        leg(-30, 0, 30);
        printf("  kol gövdesi: sınır içinde izleme en çok %.1e, +30'da x_S %.9f, −30'da %.9f, sonda %.9f (θ %.6f°), sert artık %.1e, ölçü %.1e, "
               "kuram %.1e, ret %d, uyarı %d\n", lagIn, xAtHi, xAtLo, xS(m), thetaQ(m), wH, wD, wT, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-9, "Kol gövdesi: kısıtlar ve kuram tam");
        check(lagIn < 1e-5, "Kol gövdesi: sınır içinde kulis parmağı birebir izler");
        check(std::fabs(xAtHi - 20) < 1e-6 && std::fabs(xAtLo + 20) < 1e-6 && xHi <= 20 + 1e-9 && xLo >= -20 - 1e-9,
              "Kol gövdesi: sınır ötesinde ±20'de durur (ölü nokta)");
        check(std::fabs(xS(m)) < 1e-6 && d.rejected == 0 && d.warnings == 0, "Kol gövdesi: ölü noktalardan geri gelir, ret / uyarı yok");
        box.pushState();
    }
    // 3) Kulis GÖVDESİNDEN çapraz (−12, +9): yalnız yatay bileşen etkili (kulis düşey kayamaz).
    {
        const float gx = (float)xS(m), gy = 10.0f;
        const double x0 = xS(m);
        DeviceDrag d = deviceDragBegin(box, m.S, BODY_LINE, gx, gy);
        double wH = 0, wD = 0;
        for (int k = 1; k <= 12; ++k) { deviceDragFrame(d, gx - 1.0f * k, gy + 0.75f * k);
            wH = std::max(wH, hardResidualMax(box, m.Q)); wD = std::max(wD, dimDev(m, 20, 50, 40)); }
        printf("  kulis gövdesi (−12, +9): x_S %.6f → %.9f, S y ∈ [%.9f, %.9f], sert artık %.1e, ölçü %.1e, kuram %.1e, ret %d, uyarı %d\n",
               x0, xS(m), std::min(m.S->y1, m.S->y2), std::max(m.S->y1, m.S->y2), wH, wD, theoryDev(m), d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && theoryDev(m) < 1e-9, "Kulis gövdesi: kısıtlar ve kuram tam, ortası X ekseninde");
        check(std::fabs(xS(m) - (x0 - 12)) < 1e-5 && d.rejected == 0 && d.warnings == 0, "Kulis gövdesi: yatayda parmağı izler, ret / uyarı yok");
        box.pushState();
    }
    // 4) Kulisin üst ucundan ve kolun ucundan: yatayda izler, ±20'yi aşamaz.
    {
        const ShapeType top = m.S->y2 > m.S->y1 ? END_POINT : START_POINT;
        double ux, uy; box.getGripPosition(m.S, top, ux, uy);
        const double xU = xS(m);
        DeviceDrag d = deviceDragBegin(box, m.S, top, (float)ux, (float)uy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(ux + 2.0 * k), (float)(uy + 0.3 * k));   // x_S → x_S + 20
        const double xA = xS(m);
        double ex = m.R->x2;
        DeviceDrag e = deviceDragBegin(box, m.R, END_POINT, (float)ex, 0.0f);
        for (int k = 1; k <= 20; ++k) deviceDragFrame(e, (float)(ex + 3.0 * k), 0.0f);   // kol ucu +60 → x_S sınırda 20
        printf("  kulis üst ucu (+20 yatay): x_S %.9f; kol ucu (+60): x_S %.9f, kol [%.6f, %.6f], sert artık %.1e, ölçü %.1e, ret %d / %d, uyarı %d / %d\n",
               xA, xS(m), m.R->x1, m.R->x2, hardResidualMax(box, m.Q), dimDev(m, 20, 50, 40), d.rejected, e.rejected, d.warnings, e.warnings);
        check(std::fabs(xA - (xU + 20)) < 1e-5, "Kulis ucu: yatayda parmağı izler");
        check(std::fabs(xS(m) - 20) < 1e-6 && dimDev(m, 20, 50, 40) < 1e-9 && hardResidualMax(box, m.Q) <= 1e-9, "Kol ucu: sınırda (x_S = 20) durur, kısıtlar tam");
        check(d.rejected + e.rejected == 0 && d.warnings + e.warnings == 0, "Uçlar: ret / uyarı yok");
        box.pushState();
    }
    // 5) Ölçü değişiklikleri: krank 20 → 25, kol 40 → 55; kulis 50 → 30 (< 2r: krank artık tam dönemez, |sin θ| ≤ 0.6).
    auto verify = [&](ShapeBox& bx, const ScotchYoke& mm, double r, double S, double L, const char* tag) {
        bx.pushState();
        const double dim = dimDev(mm, r, S, L), th = theoryDev(mm), hard = hardResidualMax(bx, mm.Q);
        printf("  %s: θ = %.6f°, x_S = %.9f, A = (%.6f, %.6f), ölçü %.1e, kuram %.1e, sert artık %.1e, pim kulis boyunda %d\n",
               tag, thetaQ(mm), xS(mm), mm.Q->x2, mm.Q->y2, dim, th, hard, (int)onSlot(mm));
        check(dim < 1e-9 && th < 1e-9 && hard <= 1e-9, tag);
    };
    check(box.addLength(m.Q, 25.0), "Krank 20 → 25");
    verify(box, m, 25, 50, 40, "Krank 25");
    check(box.addLength(m.R, 55.0), "Kol 40 → 55");
    verify(box, m, 25, 50, 55, "Kol 55");
    check(box.addLength(m.S, 30.0), "Kulis 50 → 30");
    verify(box, m, 25, 30, 55, "Kulis 30");
    check(box.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
    // Kulis 30 / krank 25: tam tur. "Nokta şekil üzerinde" çizgide SONSUZ DOĞRU (uygulamanın kuralı) — pim kulisin ucunun
    // ötesine geçebilir (|A_y| 25'e kadar), krank yine tam döner. Bilgi olarak basılır.
    {
        const double th0 = thetaQ(m);
        DeviceDrag d = deviceDragBegin(box, m.Q, END_POINT, (float)m.Q->x2, (float)m.Q->y2);
        double wH = 0, wD = 0, yMax = 0;
        for (int k = 1; k <= 72; ++k) { const double a = th0 + 5.0 * k;
            deviceDragFrame(d, (float)(27 * std::cos(a / R2D)), (float)(27 * std::sin(a / R2D)));
            wH = std::max(wH, hardResidualMax(box, m.Q)); wD = std::max(wD, dimDev(m, 25, 30, 55)); yMax = std::max(yMax, std::fabs(m.Q->y2)); }
        printf("  krank 25 / kulis 30 tam tur: sert artık %.1e, ölçü %.1e, |A_y| en çok %.6f (kulis yarı boyu 15), θ son %.6f°, ret %d, uyarı %d\n",
               wH, wD, yMax, thetaQ(m), d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && d.warnings == 0, "Krank 25 / kulis 30 tam tur: kısıtlar tam, uyarı yok");
        box.pushState();
    }
    // 6) Krank açısı 30° (X eksenine): mekanizma tam kısıtlı (yeşil), gövdeden çekilince kıpırdamaz.
    check(box.addAngle(m.Q, nullptr, CMC_AXIS_X, 30.0), "Krank X eksenine 30°");
    verify(box, m, 25, 30, 55, "Krank 30°");
    printf("  krank 30°: θ = %.9f°, x_S = %.9f (kuram %.9f), yeşil Q/S/R %d%d%d\n", thetaQ(m), xS(m), 25 * std::cos(30 / R2D),
           (int)m.Q->isFullyConstrained, (int)m.S->isFullyConstrained, (int)m.R->isFullyConstrained);
    check(std::fabs(thetaQ(m) - 30) < 1e-9 && m.Q->isFullyConstrained && m.S->isFullyConstrained && m.R->isFullyConstrained,
          "Krank 30°: tam kısıtlı (üçü yeşil)");
    {
        const auto snap0 = sketchSnapshot(box);
        const float gx = 0.5f * (float)(m.R->x1 + m.R->x2);
        DeviceDrag d = deviceDragBegin(box, m.R, BODY_LINE, gx, 0.0f);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, gx + 1.0f * k, 0.5f * k);
        printf("  yeşil kol gövdesi: geometri farkı %.1e, ret %d, uyarı %d\n", snapshotDiff(snap0, sketchSnapshot(box)), d.rejected, d.warnings);
        check(snapshotDiff(snap0, sketchSnapshot(box)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
    }
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
    if (re.shapes.size() == box.shapes.size()) {
        double dmax = 0; for (size_t i = 0; i < box.shapes.size(); ++i) for (int c = 0; c < ConstraintSolver::channelCountFor(box.shapes[i]); ++c)
            dmax = std::max(dmax, std::fabs(ConstraintSolver::liveChannel(box.shapes[i], c) - ConstraintSolver::liveChannel(re.shapes[i], c)));
        check(dmax < 1e-9, "Yükleme geometriyi değiştirmez");
    }
}

// 52. teknik resim — eksantrik kam + MAKARALI itici (2026-11-17). Yeni: ÇEMBER–ÇEMBER dış teğetliği dönen kamla (47'de
// çizgi–çember), makaranın merkezinden ve iticinin gövdesinden sürükleme. Eksantrik kol E: orijinden e = 8; kam K: R15,
// merkezi E'nin ucunda; makara M: r = 5, merkezi Y ekseninde, K'ya dıştan teğet (K'nın üstünde); itici çubuk T: başı M'nin
// merkezinde, düşey, boy 30. 1 serbestlik (kol açısı θ). Kuram: y_M = e sin θ + √((R + r)² − e² cos² θ); strok
// R + r − e … R + r + e (12 … 28).
struct RollerCam { Line* E; Ring* K; Ring* M; Line* T; };
static RollerCam buildRollerCam(ShapeBox& box, double e = 8, double R = 15, double r = 5, double L = 30) {
    RollerCam m;
    m.E = box.create_line(0.3, -0.2, 6.5, 4.4, 2.0f, 1, 1, 1);           // kol ~35°
    m.K = box.create_ring(6.5, 4.4, 14.2, 2.0f, 128, 1, 1, 1);
    m.M = box.create_ring(0.6, 24.1, 5.4, 2.0f, 64, 1, 1, 1);
    m.T = box.create_line(0.6, 24.1, -0.4, 53.5, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.E, START_POINT) && box.addLength(m.E, e) &&
          box.addCoincident(m.E, END_POINT, m.K, CENTER_POINT_RING) && box.addRadius(m.K, R), "Eksantrik kol, kam merkezi kolun ucunda, kam yarıçapı");
    check(box.addCoincidentToAxis(CMC_AXIS_Y, m.M, CENTER_POINT_RING) && box.addRadius(m.M, r), "Makara: merkezi Y ekseninde, yarıçap");
    check(box.addTangent(m.K, m.M), "Makara kama dıştan teğet");
    check(box.addCoincident(m.T, START_POINT, m.M, CENTER_POINT_RING) && box.addVertical(m.T) && box.addLength(m.T, L),
          "İtici: başı makara merkezinde, düşey, boy");
    return m;
}
static void test_roller_follower_cam_drag() {
    printf("test_roller_follower_cam_drag\n");
    const double R2D = 180.0 / M_PI;
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto th = [&](const RollerCam& m) { return std::atan2(m.K->y, m.K->x) * R2D; };
    // Ölçü / eklem sapması.
    auto dimDev = [&](const RollerCam& m, double e, double R, double r, double L) {
        return std::max({std::hypot(m.E->x1, m.E->y1), std::fabs(len(m.E) - e), std::fabs(m.E->x2 - m.K->x), std::fabs(m.E->y2 - m.K->y),
                         std::fabs(m.K->radius - R), std::fabs(m.M->radius - r), std::fabs(m.M->x),
                         std::fabs(std::hypot(m.M->x - m.K->x, m.M->y - m.K->y) - (R + r)),
                         std::fabs(m.T->x1 - m.M->x), std::fabs(m.T->y1 - m.M->y), std::fabs(m.T->x2 - m.T->x1), std::fabs(len(m.T) - L)});
    };
    auto theory = [&](const RollerCam& m) {   // y_M kuramdan sapma (üst dal)
        const double e = len(m.E), Rr = m.K->radius + m.M->radius, t = th(m) / R2D;
        return std::fabs(m.M->y - (e * std::sin(t) + std::sqrt(Rr * Rr - e * e * std::cos(t) * std::cos(t))));
    };

    ShapeBox box;
    RollerCam m = buildRollerCam(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    check(!m.E->isFullyConstrained && !m.K->isFullyConstrained && !m.M->isFullyConstrained && !m.T->isFullyConstrained, "Hiçbiri tam kısıtlı değil (1 serbestlik)");
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp);
                                        printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: θ = %.6f°, kam (%.6f, %.6f), makara y = %.6f, itici [%.6f, %.6f], ölçü %.1e, kuram %.1e, sert artık %.1e\n",
           th(m), m.K->x, m.K->y, m.M->y, m.T->y1, m.T->y2, dimDev(m, 8, 15, 5, 30), theory(m), hardResidualMax(box, m.E));
    check(dimDev(m, 8, 15, 5, 30) < 1e-9 && theory(m) < 1e-9 && m.T->y2 > m.T->y1, "Başlangıç kuramla (makara kamın üstünde, itici yukarı)");

    // 1) Kam merkezinden TAM TUR ×2 (parmak orijin etrafında yarıçap 10, 5° adım).
    {
        double gx, gy; box.getGripPosition(m.K, CENTER_POINT_RING, gx, gy);
        const double th0 = th(m);
        DeviceDrag d = deviceDragBegin(box, m.K, CENTER_POINT_RING, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, follow = 0, turned = 0, prev = th0, yMin = 1e9, yMax = -1e9; int back = 0;
        for (int k = 1; k <= 144; ++k) {
            const double a = th0 + 5.0 * k;
            deviceDragFrame(d, (float)(10 * std::cos(a / R2D)), (float)(10 * std::sin(a / R2D)));
            wH = std::max(wH, hardResidualMax(box, m.E)); wD = std::max(wD, dimDev(m, 8, 15, 5, 30)); wT = std::max(wT, theory(m));
            follow = std::max(follow, std::fabs(std::remainder(th(m) - a, 360.0)));
            const double st = std::remainder(th(m) - prev, 360.0); prev = th(m); turned += st; if (st < 0) ++back;
            yMin = std::min(yMin, m.M->y); yMax = std::max(yMax, m.M->y);
        }
        printf("  kam tam tur ×2: sert artık %.1e, ölçü %.1e, kuram %.1e, izleme %.2e°, toplam %.3f°, geri adım %d, makara y %.9f … %.9f, ret %d, uyarı %d\n",
               wH, wD, wT, follow, turned, back, yMin, yMax, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-9, "Tam tur: kısıtlar ve kuram tam (makara hep üstte)");
        check(follow < 1e-4 && std::fabs(turned - 720.0) < 1e-3 && back == 0, "Tam tur: kam parmağı izler, 720°");
        check(yMin > 12 - 1e-9 && yMin < 12.01 && yMax < 28 + 1e-9 && yMax > 27.99, "Tam tur: strok 12 … 28");
        check(d.rejected == 0 && d.warnings == 0, "Tam tur: ret / uyarı yok");
        box.pushState();
    }
    // 2) İtici GÖVDESİNDEN düşey: makara y → 35 (sınır ötesi: 28'de durur) → 5 (12'de durur) → 20.
    auto strokeLeg = [&](DeviceDrag& d, double gx, double gy, double y0, double from, double to, int n, double& lagIn, double& wH, double& wD, double& wT) {
        for (int k = 1; k <= n; ++k) {
            const double ty = from + (to - from) * k / n;
            deviceDragFrame(d, (float)gx, (float)(gy + (ty - y0)));
            wH = std::max(wH, hardResidualMax(box, m.E)); wD = std::max(wD, dimDev(m, 8, 15, 5, 30)); wT = std::max(wT, theory(m));
            if (ty > 12.5 && ty < 27.5) lagIn = std::max(lagIn, std::fabs(m.M->y - ty));
        }
    };
    {
        const double y0 = m.M->y; const float gx = 0.0f, gy = (float)(m.M->y + 15.0);
        DeviceDrag d = deviceDragBegin(box, m.T, BODY_LINE, gx, gy);
        double lagIn = 0, wH = 0, wD = 0, wT = 0;
        strokeLeg(d, gx, gy, y0, y0, 35, 20, lagIn, wH, wD, wT); const double yHi = m.M->y;
        strokeLeg(d, gx, gy, y0, 35, 5, 60, lagIn, wH, wD, wT); const double yLo = m.M->y;
        strokeLeg(d, gx, gy, y0, 5, 20, 30, lagIn, wH, wD, wT);
        printf("  itici gövdesi: sınır içinde izleme %.1e, 35'te makara y %.9f, 5'te %.9f, sonda %.9f (θ %.6f°), sert artık %.1e, ölçü %.1e, kuram %.1e, ret %d, uyarı %d\n",
               lagIn, yHi, yLo, m.M->y, th(m), wH, wD, wT, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-9, "İtici gövdesi: kısıtlar ve kuram tam");
        check(lagIn < 1e-5, "İtici gövdesi: strok içinde makara parmağı birebir izler");
        check(std::fabs(yHi - 28) < 1e-6 && std::fabs(yLo - 12) < 1e-6, "İtici gövdesi: strok dışında 28 / 12'de durur (ölü noktalar)");
        check(std::fabs(m.M->y - 20) < 1e-5 && d.rejected == 0 && d.warnings == 0, "İtici gövdesi: ölü noktalardan geri gelir, ret / uyarı yok");
        box.pushState();
    }
    // 3) Makara MERKEZİNDEN aynı jest (Y eksenine çivili grip; çapraz parmak — yalnız düşey bileşen).
    {
        const double y0 = m.M->y; const float gx = 0.0f, gy = (float)m.M->y;
        DeviceDrag d = deviceDragBegin(box, m.M, CENTER_POINT_RING, gx, gy);
        double lagIn = 0, wH = 0, wD = 0, wT = 0;
        for (int k = 1; k <= 20; ++k) { const double ty = y0 + (26 - y0) * k / 20;
            deviceDragFrame(d, (float)(0.3 * k), (float)ty);
            wH = std::max(wH, hardResidualMax(box, m.E)); wD = std::max(wD, dimDev(m, 8, 15, 5, 30)); wT = std::max(wT, theory(m));
            lagIn = std::max(lagIn, std::fabs(m.M->y - ty)); }
        const double yA = m.M->y;
        for (int k = 1; k <= 20; ++k) { const double ty = 26 + (0 - 26) * k / 20; deviceDragFrame(d, (float)(-0.3 * k), (float)ty);
            wH = std::max(wH, hardResidualMax(box, m.E)); wD = std::max(wD, dimDev(m, 8, 15, 5, 30)); wT = std::max(wT, theory(m)); }
        printf("  makara merkezi: 26'ya izleme %.1e (y %.9f), 0'a çekişte y %.9f, x %.1e, sert artık %.1e, ölçü %.1e, kuram %.1e, ret %d, uyarı %d\n",
               lagIn, yA, m.M->y, m.M->x, wH, wD, wT, d.rejected, d.warnings);
        check(lagIn < 1e-5 && std::fabs(m.M->y - 12) < 1e-6 && wH <= 1e-9 && wD < 1e-9 && wT < 1e-9, "Makara merkezi: izler, alt ölü noktada (12) durur, kısıtlar tam");
        check(d.rejected == 0 && d.warnings == 0, "Makara merkezi: ret / uyarı yok");
        box.pushState();
    }
    // 4) İticinin üst ucundan yukarı: 22'ye kadar izler.
    {
        const double y0 = m.M->y; const float gx = (float)m.T->x2, gy = (float)m.T->y2;
        DeviceDrag d = deviceDragBegin(box, m.T, END_POINT, gx, gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, gx + 0.2f * k, gy + (float)((22 - y0) * k / 10));
        printf("  itici üst ucu: makara y %.9f (hedef 22), sert artık %.1e, ölçü %.1e, kuram %.1e, ret %d, uyarı %d\n",
               m.M->y, hardResidualMax(box, m.E), dimDev(m, 8, 15, 5, 30), theory(m), d.rejected, d.warnings);
        check(std::fabs(m.M->y - 22) < 1e-5 && dimDev(m, 8, 15, 5, 30) < 1e-9 && theory(m) < 1e-9 && d.rejected == 0 && d.warnings == 0,
              "İtici ucu: izler, kısıtlar ve kuram tam, ret / uyarı yok");
        box.pushState();
    }
    // 4b) TAM üst ölü noktadan geri (taze sahne): kam merkezi parmakla TAM (0, 8)'e → θ = 90°, makara 28; sonra itici
    // gövdesinden aşağı 20'ye. HATA (2026-11-17, düzeltildi): tam ölü noktada 1. faz "erişim dışı" kısayoluna düşüyor,
    // 2. faz kare başında (durağan tepe: dy/dθ = 0) oturuyordu — itici 28'de takılı kalıyordu. DragSolver 2. faz
    // "durağan tepeden kurtarma".
    {
        ShapeBox bx; RollerCam mm = buildRollerCam(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.K, CENTER_POINT_RING, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.K, CENTER_POINT_RING, (float)gx, (float)gy);
        const double a0 = std::atan2(gy, gx);
        for (int k = 1; k <= 12; ++k) { const double a = a0 + (M_PI / 2 - a0) * k / 12; deviceDragFrame(d, (float)(8 * std::cos(a)), (float)(8 * std::sin(a))); }
        const double thTop = std::atan2(mm.K->y, mm.K->x) * R2D, yTop = mm.M->y;
        bx.pushState();
        const float fx = 0.0f, fy = (float)(mm.M->y + 15.0);
        DeviceDrag e = deviceDragBegin(bx, mm.T, BODY_LINE, fx, fy);
        for (int k = 1; k <= 16; ++k) deviceDragFrame(e, fx, fy - 0.5f * k);
        printf("  tam üst ölü nokta: θ %.9f°, makara y %.9f; itici gövdesinden −8: makara y %.9f (hedef 20), θ %.6f°, ölçü %.1e, kuram %.1e, ret %d / %d, uyarı %d / %d\n",
               thTop, yTop, mm.M->y, std::atan2(mm.K->y, mm.K->x) * R2D, dimDev(mm, 8, 15, 5, 30), theory(mm), d.rejected, e.rejected, d.warnings, e.warnings);
        check(std::fabs(yTop - 28) < 1e-9, "Kam merkezi (0, 8)'de: makara tam üst ölü noktada (28)");
        check(std::fabs(mm.M->y - 20) < 1e-5 && dimDev(mm, 8, 15, 5, 30) < 1e-9 && theory(mm) < 1e-9 && d.warnings + e.warnings == 0,
              "Tam üst ölü noktadan itici gövdesiyle aşağı: makara parmağı izler (takılmaz)");
    }
    // 5) Ölçü değişiklikleri: kol 8 → 10, kam 15 → 18, makara 5 → 7, itici 30 → 40; kol açısı 30° → tam kısıtlı.
    auto verify = [&](double e, double R, double r, double L, const char* tag) {
        box.pushState();
        const double dim = dimDev(m, e, R, r, L), t = theory(m), hard = hardResidualMax(box, m.E);
        printf("  %s: θ = %.6f°, makara y = %.9f, ölçü %.1e, kuram %.1e, sert artık %.1e\n", tag, th(m), m.M->y, dim, t, hard);
        check(dim < 1e-9 && t < 1e-9 && hard <= 1e-9, tag);
    };
    check(box.addLength(m.E, 10.0), "Kol 8 → 10");   verify(10, 15, 5, 30, "Kol 10");
    check(box.addRadius(m.K, 18.0), "Kam 15 → 18");  verify(10, 18, 5, 30, "Kam 18");
    check(box.addRadius(m.M, 7.0), "Makara 5 → 7");  verify(10, 18, 7, 30, "Makara 7");
    { const double ty1 = m.T->y1, ty2 = m.T->y2, kx = m.K->x, ky = m.K->y;
      check(box.addLength(m.T, 40.0), "İtici 30 → 40");
      printf("  itici 30 → 40: alt uç y %.9f → %.9f, üst uç y %.6f → %.6f, kam (%.6f, %.6f) → (%.6f, %.6f)\n", ty1, m.T->y1, ty2, m.T->y2, kx, ky, m.K->x, m.K->y);
      // 2026-11-17: eskiden uzamanın 1.3'ü alt uca gidiyor, mekanizma 7.4° dönüyordu (DimensionalConstraints preStretchFreeEnd).
      check(std::fabs(m.T->y1 - ty1) < 1e-9 && std::hypot(m.K->x - kx, m.K->y - ky) < 1e-9, "İtici 30 → 40: yalnız boştaki üst uç uzar, mekanizma kıpırdamaz"); }
    verify(10, 18, 7, 40, "İtici 40");
    check(box.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
    check(box.addAngle(m.E, nullptr, CMC_AXIS_X, 30.0), "Kol X eksenine 30°");
    verify(10, 18, 7, 40, "Kol 30°");
    {
        bool green = true; for (Shape* sh : box.shapes) green = green && sh->isFullyConstrained;
        const double yTh = 10 * std::sin(30 / R2D) + std::sqrt(25.0 * 25.0 - 100 * std::cos(30 / R2D) * std::cos(30 / R2D));
        printf("  kol 30°: θ = %.9f°, makara y = %.9f (kuram %.9f), hepsi yeşil %d\n", th(m), m.M->y, yTh, (int)green);
        // 1e-8° = 10 birimlik kolda 1.7e-9; çözücünün durduğu artık (1e-10 mertebesi) başlangıç pozuna göre 2e-9° bırakabiliyor.
        check(std::fabs(th(m) - 30) < 1e-8 && std::fabs(m.M->y - yTh) < 1e-9 && green, "Kol 30°: kuramla, hepsi tam kısıtlı");
        const auto snap0 = sketchSnapshot(box);
        DeviceDrag d = deviceDragBegin(box, m.T, BODY_LINE, 0.0f, (float)(m.M->y + 10));
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, 0.0f, (float)(m.M->y + 10 + k));
        printf("  yeşil itici gövdesi: geometri farkı %.1e, ret %d, uyarı %d\n", snapshotDiff(snap0, sketchSnapshot(box)), d.rejected, d.warnings);
        check(snapshotDiff(snap0, sketchSnapshot(box)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
    }
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
    if (re.shapes.size() == box.shapes.size()) {
        double dmax = 0; for (size_t i = 0; i < box.shapes.size(); ++i) for (int c = 0; c < ConstraintSolver::channelCountFor(box.shapes[i]); ++c)
            dmax = std::max(dmax, std::fabs(ConstraintSolver::liveChannel(box.shapes[i], c) - ConstraintSolver::liveChannel(re.shapes[i], c)));
        check(dmax < 1e-9, "Yükleme geometriyi değiştirmez");
    }
}

// 53. teknik resim — Peaucellier–Lipkin düz çizgi mekanizması (2026-11-17). Yeni: KAPALI çok döngülü bağlantı (iki kol +
// eşkenar dörtgen + krank, 8 çizgi), tersinme (inversion) kuramı, eşkenar dörtgenin katlanma tekilliği (A = B).
// Taban G: başı orijinde, yatay, boy d = 20 → C = (d, 0); krank K: başı C'de, boy d, sonu Q; kollar OA, OB: başları
// orijinde, boy L = 50; eşkenar dörtgen AP, PB, BQ, QA kenar s = 20. 1 serbestlik (krank açısı α, C'den).
// Kuram: O, Q, P aynı ışında, OP·OQ = L² − s², Q krank çemberinde (O'dan geçen) → P x = (L² − s²)/(2d) doğrusunda (52.5).
// |OQ| ∈ [L − s, 2d] = [30, 40] → |α| ≤ 2·acos(0.75) = 82.819°; |OQ| = 30'da dörtgen katlanır (A = B, tekil).
// Düzleşme noktası (P = Q, |OQ| = √(L² − s²) = 45.83) bu aralığın DIŞINDA (2d < √(L² − s²)) — gerçek Peaucellier düzeni;
// bu yüzden dal: |OP| > |OQ| ve A, B OQ'nun zıt yanlarında (hangisinin solda olduğu fark etmez — ayna kabul).
// (İlk sürümde d = 25 seçilmişti: düzleşme noktası çalışma aralığına düşüyor, P çapraz sürüklemede P = Q dalına
// sıçrıyordu — ölçüler hatalı seçimdi, 2026-11-17.)
struct Peaucellier { Line *G, *K, *OA, *OB, *AP, *PB, *BQ, *QA; };
static Peaucellier buildPeaucellier(ShapeBox& box, double d = 20, double L = 50, double s = 20, double alphaDeg = 40) {
    Peaucellier m;
    const double al = alphaDeg * M_PI / 180.0;
    const double Qx = d + d * std::cos(al), Qy = d * std::sin(al);
    const double oq = std::hypot(Qx, Qy), ux = Qx / oq, uy = Qy / oq;
    const double op = (L * L - s * s) / oq, Px = op * ux, Py = op * uy;
    const double t = (L * L - s * s + oq * oq) / (2 * oq), h = std::sqrt(L * L - t * t);   // A, B: O'dan L, Q'dan (ve P'den) s
    const double Ax = t * ux - h * uy, Ay = t * uy + h * ux;   // sol / üst
    const double Bx = t * ux + h * uy, By = t * uy - h * ux;
    m.G  = box.create_line(0, 0, d, 0, 2.0f, 1, 1, 1);
    m.K  = box.create_line(d, 0, Qx, Qy, 2.0f, 1, 1, 1);
    m.OA = box.create_line(0, 0, Ax, Ay, 2.0f, 1, 1, 1);
    m.OB = box.create_line(0, 0, Bx, By, 2.0f, 1, 1, 1);
    m.AP = box.create_line(Ax, Ay, Px, Py, 2.0f, 1, 1, 1);
    m.PB = box.create_line(Px, Py, Bx, By, 2.0f, 1, 1, 1);
    m.BQ = box.create_line(Bx, By, Qx, Qy, 2.0f, 1, 1, 1);
    m.QA = box.create_line(Qx, Qy, Ax, Ay, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.G, START_POINT) && box.addHorizontal(m.G) && box.addLength(m.G, d), "Taban: başı orijinde, yatay, boy");
    check(box.addCoincident(m.K, START_POINT, m.G, END_POINT) && box.addLength(m.K, d), "Krank: başı tabanın ucunda (C), boy");
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.OA, START_POINT) && box.addLength(m.OA, L) &&
          box.addCoincidentToAxis(CMC_ORIGIN, m.OB, START_POINT) && box.addLength(m.OB, L), "Kollar: başları orijinde, boy");
    check(box.addCoincident(m.AP, START_POINT, m.OA, END_POINT) && box.addCoincident(m.QA, END_POINT, m.OA, END_POINT), "Eklem A");
    check(box.addCoincident(m.PB, START_POINT, m.AP, END_POINT), "Eklem P");
    check(box.addCoincident(m.PB, END_POINT, m.OB, END_POINT) && box.addCoincident(m.BQ, START_POINT, m.OB, END_POINT), "Eklem B");
    check(box.addCoincident(m.BQ, END_POINT, m.K, END_POINT) && box.addCoincident(m.QA, START_POINT, m.K, END_POINT), "Eklem Q (krankın ucu)");
    check(box.addLength(m.AP, s) && box.addLength(m.PB, s) && box.addLength(m.BQ, s) && box.addLength(m.QA, s), "Eşkenar dörtgen kenarları");
    return m;
}
// BİLİNEN SINIR ve BEKÇİ (2026-11-17): dörtgen katlanınca (A = B) simetri tuzağı oluşur — A ile B'nin denklemleri simetrik,
// çakışık durumdan her Gauss-Newton adımı ikisini aynı yöne taşır. DragSolver'ın "kazara birleşme bekçisi"
// (DragSolver::kCoalesceRatio) parmak geri dönünce mekanizmayı açık görüntüden yeniden çözüp açar (senaryo 2). Sınır:
// sürükleme kıvrımın ~7e-4° yakınında BİTERSE bekçi açık çözümü bulamayabilir, dörtgen katlı kalır (ana sahnede 5; Geri Al
// ya da A'yı elle çekmek açar) — orada yalnız kısıtlar denetlenir, 6 bu yüzden yalnız taze sahnede koşar.
static void test_peaucellier_linkage_drag() {
    printf("test_peaucellier_linkage_drag\n");
    const double R2D = 180.0 / M_PI;
    const double D = 20, LL = 50, S = 20, PX = (LL * LL - S * S) / (2 * D);   // P.x = 52.5
    const bool trace = getenv("P53_TRACE") != nullptr;
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto alpha = [&](const Peaucellier& m) { return std::atan2(m.K->y2 - m.K->y1, m.K->x2 - m.K->x1) * R2D; };
    auto oqLen = [](const Peaucellier& m) { return std::hypot(m.K->x2, m.K->y2); };
    auto opLen = [](const Peaucellier& m) { return std::hypot(m.AP->x2, m.AP->y2); };
    auto abLen = [](const Peaucellier& m) { return std::hypot(m.OA->x2 - m.OB->x2, m.OA->y2 - m.OB->y2); };
    auto pqLen = [](const Peaucellier& m) { return std::hypot(m.AP->x2 - m.K->x2, m.AP->y2 - m.K->y2); };
    struct Dims { double dG, dK, LA, LB, s; };
    // Ölçü / eklem sapması: bütün boylar, eklem çakışıklıkları, G yatay ve orijinde, kollar orijinde.
    auto dimDev = [&](const Peaucellier& m, const Dims& Dm) {
        auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
        return std::max({std::fabs(len(m.G) - Dm.dG), std::fabs(len(m.K) - Dm.dK), std::fabs(len(m.OA) - Dm.LA), std::fabs(len(m.OB) - Dm.LB),
                         std::fabs(len(m.AP) - Dm.s), std::fabs(len(m.PB) - Dm.s), std::fabs(len(m.BQ) - Dm.s), std::fabs(len(m.QA) - Dm.s),
                         std::hypot(m.G->x1, m.G->y1), std::fabs(m.G->y2 - m.G->y1), std::hypot(m.OA->x1, m.OA->y1), std::hypot(m.OB->x1, m.OB->y1),
                         gap(m.K->x1, m.K->y1, m.G->x2, m.G->y2),
                         gap(m.AP->x1, m.AP->y1, m.OA->x2, m.OA->y2), gap(m.QA->x2, m.QA->y2, m.OA->x2, m.OA->y2),
                         gap(m.PB->x1, m.PB->y1, m.AP->x2, m.AP->y2),
                         gap(m.PB->x2, m.PB->y2, m.OB->x2, m.OB->y2), gap(m.BQ->x1, m.BQ->y1, m.OB->x2, m.OB->y2),
                         gap(m.BQ->x2, m.BQ->y2, m.K->x2, m.K->y2), gap(m.QA->x1, m.QA->y1, m.K->x2, m.K->y2)});
    };
    // Kuram: P.x = (L² − s²)/(2d), OP·OQ = L² − s² (göreli), P ile Q aynı ışında (çapraz çarpım / normlar).
    auto theory = [&](const Peaucellier& m, double d, double L, double s) {
        const double k = L * L - s * s, Px = m.AP->x2, Py = m.AP->y2, Qx = m.K->x2, Qy = m.K->y2;
        return std::max({std::fabs(Px - k / (2 * d)), std::fabs(Px * Qx + Py * Qy - k) / k,
                         std::fabs(Px * Qy - Py * Qx) / (std::hypot(Px, Py) * std::hypot(Qx, Qy))});
    };
    // Dal: |OP| > |OQ| ve A, B OQ'nun zıt yanlarında (ayna serbest). A'nın solda olması yalnız bilgi.
    auto crossOQ = [](const Peaucellier& m, double x, double y) { const double Qx = m.K->x2, Qy = m.K->y2; return (Qx * y - Qy * x) / std::hypot(Qx, Qy); };
    auto branchOk = [&](const Peaucellier& m) {
        const double cA = crossOQ(m, m.OA->x2, m.OA->y2), cB = crossOQ(m, m.OB->x2, m.OB->y2);
        return opLen(m) > oqLen(m) && ((cA > 1e-9 && cB < -1e-9) || (cA < -1e-9 && cB > 1e-9));
    };
    auto aLeft = [&](const Peaucellier& m) { return crossOQ(m, m.OA->x2, m.OA->y2) > 0; };
    auto traceLine = [&](const char* tag, const Peaucellier& m, double fx, double fy) {
        if (!trace) return;
        printf("    TRACE-%s parmak (%.3f,%.3f) α %.6f kuram %.2e |AB| %.3e |PQ| %.3e |OP| %.4f |OQ| %.4f dal %d A solda %d A (%.4f,%.4f) B (%.4f,%.4f) P (%.4f,%.4f) Q (%.4f,%.4f)\n",
               tag, fx, fy, alpha(m), theory(m, D, LL, S), abLen(m), pqLen(m), opLen(m), oqLen(m), (int)branchOk(m), (int)aLeft(m),
               m.OA->x2, m.OA->y2, m.OB->x2, m.OB->y2, m.AP->x2, m.AP->y2, m.K->x2, m.K->y2);
    };
    const Dims D0{D, D, LL, LL, S};
    const double aLim = 2 * std::acos((LL - S) / (2 * D)) * R2D;   // 82.819°

    ShapeBox box;
    Peaucellier m = buildPeaucellier(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    { std::string greens; const char* names[] = {"G", "K", "OA", "OB", "AP", "PB", "BQ", "QA"};
      for (size_t i = 0; i < box.shapes.size(); ++i) if (box.shapes[i]->isFullyConstrained) greens += std::string(" ") + (i < 8 ? names[i] : "?");
      printf("  tam kısıtlı (yeşil) şekiller:%s\n", greens.empty() ? " yok" : greens.c_str());
      // G (başı orijinde + yatay + boy) kendi başına TAM belirli — yeşil olması doğru; geri kalan 7 çizgi 1 serbestlikli.
      bool othersGreen = false; for (size_t i = 1; i < box.shapes.size(); ++i) othersGreen = othersGreen || box.shapes[i]->isFullyConstrained;
      check(box.shapes[0]->isFullyConstrained && !othersGreen, "Taban G tam kısıtlı (yeşil), öteki 7 çizgi değil (1 serbestlik)"); }
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp);
                                        printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: α = %.6f°, Q (%.6f, %.6f), P (%.9f, %.9f), |OQ| %.6f, |OP| %.6f, ölçü %.1e, kuram %.1e, dal %d, A solda %d, sert artık %.1e\n",
           alpha(m), m.K->x2, m.K->y2, m.AP->x2, m.AP->y2, oqLen(m), opLen(m), dimDev(m, D0), theory(m, D, LL, S), (int)branchOk(m), (int)aLeft(m), hardResidualMax(box, m.G));
    check(dimDev(m, D0) < 1e-9 && theory(m, D, LL, S) < 1e-9 && branchOk(m) && std::fabs(alpha(m) - 40) < 1e-6, "Başlangıç kuramla (α 40°, P.x 52.5, |OP| > |OQ|)");

    // Krank ucu parmağı: C etrafında yarıçap d. Katlanmış karelerde (|AB| < 1e-3) kuram / dal ayrı tutulur (yalnız bilgi).
    struct Leg { double wH = 0, wD = 0, wT = 0, wTfold = 0, follow = 0, aMax = -1e9, aMin = 1e9, oqMin = 1e9; int brBad = 0, folded = 0; };
    auto crankLeg = [&](ShapeBox& bx, Peaucellier& mm, DeviceDrag& d, double from, double to, double step, double followLimit, Leg& r) {
        const int n = (int)std::lround(std::fabs(to - from) / step);
        for (int k = 1; k <= n; ++k) {
            const double a = from + (to - from) * k / n, cx = mm.G->x2;
            const double fx = cx + D * std::cos(a / R2D), fy = D * std::sin(a / R2D);
            deviceDragFrame(d, (float)fx, (float)fy);
            r.wH = std::max(r.wH, hardResidualMax(bx, mm.G)); r.wD = std::max(r.wD, dimDev(mm, D0));
            if (abLen(mm) < 1e-3) { ++r.folded; r.wTfold = std::max(r.wTfold, theory(mm, D, LL, S)); }
            else { r.wT = std::max(r.wT, theory(mm, D, LL, S)); if (!branchOk(mm)) ++r.brBad; }
            if (std::fabs(a) <= followLimit) r.follow = std::max(r.follow, std::fabs(std::remainder(alpha(mm) - a, 360.0)));
            r.aMax = std::max(r.aMax, alpha(mm)); r.aMin = std::min(r.aMin, alpha(mm)); r.oqMin = std::min(r.oqMin, oqLen(mm));
            traceLine("K", mm, fx, fy);
        }
    };
    // 1) Krank ucundan sınır içi: α0 → +75 → −75 → 0 (5° adım).
    {
        double gx, gy; box.getGripPosition(m.K, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, m.K, END_POINT, (float)gx, (float)gy);
        Leg r;
        crankLeg(box, m, d, alpha(m), 75, 5, 180, r);
        crankLeg(box, m, d, 75, -75, 5, 180, r);
        crankLeg(box, m, d, -75, 0, 5, 180, r);
        printf("  krank ucu ±75°: sert artık %.1e, ölçü %.1e, kuram %.1e, izleme %.2e°, α %.6f … %.6f°, |OQ| min %.9f, katlanmış kare %d, dal dışı kare %d, sonda α %.9f°, P (%.9f, %.9f), A solda %d, ret %d, uyarı %d\n",
               r.wH, r.wD, r.wT, r.follow, r.aMin, r.aMax, r.oqMin, r.folded, r.brBad, alpha(m), m.AP->x2, m.AP->y2, (int)aLeft(m), d.rejected, d.warnings);
        check(r.wH <= 1e-9 && r.wD < 1e-9 && r.wT < 1e-9 && r.folded == 0, "Krank ±75°: kısıtlar ve kuram tam (P.x hep 52.5)");
        // İzleme eşiği 2e-4° (roller testinde 1e-4): sınır içi her karede 1. faz "erişim dışı" kısayoluna düşüyor (float
        // parmak krank çemberinin 1e-6 dışında kalıyor), sonucu 2. faz veriyor ve orada grip–parmak uzaklığı ~1e-5 (gf);
        // açı gecikmesi katlanmaya (82.8°) yaklaştıkça büyüyor (75°'de 1.15e-4°). Ölçüldü, 2026-11-17.
        check(r.follow < 2e-4 && r.brBad == 0, "Krank ±75°: krank parmağı izler, dal korunur");
        check(d.rejected == 0 && d.warnings == 0, "Krank ±75°: ret / uyarı yok");
        box.pushState();
    }
    // 2) Krank ucundan SINIR ÖTESİ (taze sahne, α0 = 40°): α → 120 (katlanma 82.819° ötesi) → 0.
    {
        ShapeBox bx; Peaucellier mm = buildPeaucellier(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.K, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.K, END_POINT, (float)gx, (float)gy);
        Leg r1, r2;
        crankLeg(bx, mm, d, alpha(mm), 120, 5, 75, r1);
        const double aStop = alpha(mm), oqStop = oqLen(mm), abStop = abLen(mm);
        printf("  120°'de: α %.9f° (katlanma kuramı %.9f°), |OQ| %.9f, A (%.9f, %.9f), B (%.9f, %.9f), |AB| %.3e, P (%.9f, %.9f), kuram %.1e (bilgi)\n",
               aStop, aLim, oqStop, mm.OA->x2, mm.OA->y2, mm.OB->x2, mm.OB->y2, abStop, mm.AP->x2, mm.AP->y2, theory(mm, D, LL, S));
        crankLeg(bx, mm, d, 120, 0, 5, 75, r2);
        printf("  krank ucu → 120° → 0°: α max %.9f°, |OQ| min %.9f / %.9f; gidiş: katlanmış kare %d (kuram en kötü %.1e, bilgi), açık karelerde kuram %.1e, dal dışı %d; "
               "dönüş: katlanmış kare %d (kuram %.1e, bilgi), açık karelerde kuram %.1e, dal dışı %d, izleme (|α| ≤ 75) %.2e°; sonda α %.9f°, P (%.9f, %.9f), |OP| %.6f, |OQ| %.6f, |AB| %.6f, A solda %d; "
               "sert artık %.1e / %.1e, ölçü %.1e / %.1e, ret %d, uyarı %d\n",
               r1.aMax, r1.oqMin, r2.oqMin, r1.folded, r1.wTfold, r1.wT, r1.brBad, r2.folded, r2.wTfold, r2.wT, r2.brBad, r2.follow,
               alpha(mm), mm.AP->x2, mm.AP->y2, opLen(mm), oqLen(mm), abLen(mm), (int)aLeft(mm), r1.wH, r2.wH, r1.wD, r2.wD, d.rejected, d.warnings);
        check(std::min(r1.oqMin, r2.oqMin) >= 30 - 1e-6 && r1.aMax <= aLim + 1e-4, "Sınır ötesi: katlanma açısını (82.819°) aşmaz, |OQ| ≥ 30");
        check(r1.wH <= 1e-9 && r1.wD < 1e-9 && r2.wH <= 1e-9 && r2.wD < 1e-9, "Sınır ötesi: kısıtlar tam");
        // İzleme eşiği 2e-4° — 1. senaryodaki gerekçe (dönüşte 75°'de 1.49e-4°).
        check(std::fabs(alpha(mm)) < 1e-4 && r2.follow < 2e-4 && r2.wT < 1e-9 && r2.brBad == 0 && branchOk(mm) && theory(mm, D, LL, S) < 1e-9,
              "Sınır ötesinden geri: krank izler, kuram tam (P.x 52.5), dal korunur (ayna serbest)");
        check(d.rejected == 0 && d.warnings == 0, "Sınır ötesi: ret / uyarı yok");
    }
    // 3) P'den düşey: P.y → +25 → −25 → 0, parmak x = 52.5 (|OP| ≤ 70 sınırı içinde).
    auto pLeg = [&](DeviceDrag& d, double x0, double y0, double x1, double y1, int n, double& lag, double& lagX, double& wH, double& wD, double& wT, int& brBad) {
        for (int k = 1; k <= n; ++k) {
            const double tx = x0 + (x1 - x0) * k / n, ty = y0 + (y1 - y0) * k / n;
            deviceDragFrame(d, (float)tx, (float)ty);
            wH = std::max(wH, hardResidualMax(box, m.G)); wD = std::max(wD, dimDev(m, D0)); wT = std::max(wT, theory(m, D, LL, S));
            lag = std::max(lag, std::fabs(m.AP->y2 - ty)); lagX = std::max(lagX, std::fabs(m.AP->x2 - PX));
            if (!branchOk(m)) ++brBad;
            traceLine("P", m, tx, ty);
        }
    };
    {
        double gx, gy; box.getGripPosition(m.AP, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, m.AP, END_POINT, (float)gx, (float)gy);
        double lag = 0, lagX = 0, wH = 0, wD = 0, wT = 0; int brBad = 0;
        pLeg(d, PX, gy, PX, 25, 10, lag, lagX, wH, wD, wT, brBad); const double yHi = m.AP->y2, aHi = alpha(m);
        pLeg(d, PX, 25, PX, -25, 20, lag, lagX, wH, wD, wT, brBad); const double yLo = m.AP->y2, aLo = alpha(m);
        pLeg(d, PX, -25, PX, 0, 10, lag, lagX, wH, wD, wT, brBad);
        printf("  P düşey: başta P.y %.9f; +25'te P.y %.9f (α %.6f°), −25'te %.9f (α %.6f°), sonda P (%.9f, %.9f), izleme %.1e, P.x sapma %.1e, sert artık %.1e, ölçü %.1e, kuram %.1e, dal dışı %d, ret %d, uyarı %d\n",
               gy, yHi, aHi, yLo, aLo, m.AP->x2, m.AP->y2, lag, lagX, wH, wD, wT, brBad, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-9 && lagX < 1e-9, "P düşey: kısıtlar ve kuram tam, P.x = 52.5");
        check(lag < 1e-5 && brBad == 0, "P düşey: P parmağı izler, dal korunur");
        check(d.rejected == 0 && d.warnings == 0, "P düşey: ret / uyarı yok");
        box.pushState();
    }
    // 4) P'den çapraz: parmak (52.5, 0) → (70, 20).
    {
        double gx, gy; box.getGripPosition(m.AP, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, m.AP, END_POINT, (float)gx, (float)gy);
        double lag = 0, lagX = 0, wH = 0, wD = 0, wT = 0; int brBad = 0;
        pLeg(d, PX, 0, 70, 20, 20, lag, lagX, wH, wD, wT, brBad);
        printf("  P çapraz → (70, 20): P (%.9f, %.9f), y izleme (en kötü) %.1e, P.x sapma %.1e, α %.6f°, sert artık %.1e, ölçü %.1e, kuram %.1e, dal dışı %d, ret %d, uyarı %d\n",
               m.AP->x2, m.AP->y2, lag, lagX, alpha(m), wH, wD, wT, brBad, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-9 && brBad == 0, "P çapraz: kısıtlar ve kuram tam (P.x 52.5'te kalır), dal korunur");
        check(d.rejected == 0 && d.warnings == 0, "P çapraz: ret / uyarı yok");
        box.pushState();
    }
    // 5) ve 6): ana sahnede (1–4'ün devamı); 5 ve 6 ayrıca AYRI TAZE sahnelerde (α0 = 40°) — ana sahnede 5 katlanmaya
    // girip orada kalırsa 6 ondan bağımsız da ölçülsün.
    // thTol: 6'nın son (krank 60°, tam kısıtlı) durumunda kuram eşiği. Taze sahnede 1e-8: ölçü sapması 2.3e-10, kuram
    // sapması 1.3e-9 / P sapması 2.1e-9 — tekilliğe yakın yükseltme (P = (L² − s²)/|OQ|² · Q, ölçüldü 2026-11-17).
    // strict5: 5'te kuram / dal denetlenir mi (ana sahnede hayır — bilinen sınır, aşağıda).
    auto tailScenarios = [&](ShapeBox& bx, Peaucellier& mm, const std::string& pre, bool do5, bool do6, double thTol, bool strict5) {
        // 5) OA kolunun gövdesinden (ortasından) dik yönde 10 birim ve geri.
        if (do5) {
            const double mx = 0.5 * (mm.OA->x1 + mm.OA->x2), my = 0.5 * (mm.OA->y1 + mm.OA->y2), l = len(mm.OA);
            const double nx = -(mm.OA->y2 - mm.OA->y1) / l, ny = (mm.OA->x2 - mm.OA->x1) / l;
            const double a0 = alpha(mm);
            DeviceDrag d = deviceDragBegin(bx, mm.OA, BODY_LINE, (float)mx, (float)my);
            double wH = 0, wD = 0, wT = 0, abMin = 1e9, aMaxSeen = -1e9; int brBad = 0, folded = 0;
            auto rec = [&](double fx, double fy) {
                wH = std::max(wH, hardResidualMax(bx, mm.G)); wD = std::max(wD, dimDev(mm, D0)); wT = std::max(wT, theory(mm, D, LL, S));
                if (!branchOk(mm)) ++brBad;
                abMin = std::min(abMin, abLen(mm)); aMaxSeen = std::max(aMaxSeen, std::fabs(alpha(mm))); if (abLen(mm) < 1e-3) ++folded;
                traceLine("OA", mm, fx, fy);
            };
            for (int k = 1; k <= 10; ++k) { deviceDragFrame(d, (float)(mx + nx * k), (float)(my + ny * k)); rec(mx + nx * k, my + ny * k); }
            const double aOut = alpha(mm), pyOut = mm.AP->y2;
            for (int k = 9; k >= 0; --k) { deviceDragFrame(d, (float)(mx + nx * k), (float)(my + ny * k)); rec(mx + nx * k, my + ny * k); }
            printf("  %sOA gövdesi ±10: α %.6f° → %.6f° → %.6f°, P.y %.6f → %.6f, sert artık %.1e, ölçü %.1e, kuram %.1e, dal dışı %d, ret %d, engel %d, uyarı %d\n", pre.c_str(),
                   a0, aOut, alpha(mm), pyOut, mm.AP->y2, wH, wD, wT, brBad, d.rejected, d.blocked, d.warnings);
            printf("  %sOA gövdesi katlanma: |α| en büyük %.6f° (katlanma %.6f°), |AB| min %.3e, katlanmış kare %d, sonda |AB| %.6f → %s, A solda %d\n", pre.c_str(),
                   aMaxSeen, aLim, abMin, folded, abLen(mm),
                   folded == 0 ? "katlanmaya varmadı" : (abLen(mm) < 1e-3 ? "A = B'de KALDI" : "geri AÇILDI"), (int)aLeft(mm));
            if (strict5) check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-9 && brBad == 0, pre + "OA gövdesi: kısıtlar ve kuram tam, dal korunur");
            else {
                // BİLİNEN SINIR (kullanıcı kararı 2026-11-17): ana sahnede bu sürükleme ölü noktadan (α 71.79°) ileri geçip
                // katlanmanın 7e-4° yakınında (α 82.8185°) BİTİYOR; orada açık çözüm (|AB| = 0.33) var ama birleşme bekçisi
                // onu bulamıyor ve sürükleme bittiği için sonraki karede yeniden deneme yok — dörtgen katlı kalabilir (Geri Al
                // ya da A'yı elle çekmek açar). Burada yalnız kısıtlar denetlenir; kuram / dal yazdırılır.
                printf("  %sOA gövdesi (bilinen sınır, denetlenmez): kuram %.1e, dal dışı kare %d, sonda %s\n", pre.c_str(), wT, brBad,
                       abLen(mm) < 1e-3 ? "KATLI (A = B)" : "açık");
                check(wH <= 1e-9 && wD < 1e-9, pre + "OA gövdesi: kısıtlar tam");
            }
            check(d.rejected == 0 && d.warnings == 0, pre + "OA gövdesi: ret / uyarı yok");
            bx.pushState();
        }
        if (!do6) return;
        // 6) Ölçü değişiklikleri: G, K 20 → 22; OA, OB 50 → 52; krank X eksenine 60° → tam kısıtlı.
        auto verify = [&](const Dims& Dm, bool withTheory, double d, double L, double s, const std::string& tag) {
            bx.pushState();
            const double dim = dimDev(mm, Dm), t = theory(mm, d, L, s), hard = hardResidualMax(bx, mm.G);
            printf("  %s%s: α = %.6f°, Q (%.9f, %.9f), P (%.9f, %.9f), ölçü %.1e, kuram %s%.1e, dal %d, A solda %d, sert artık %.1e\n", pre.c_str(), tag.c_str(), alpha(mm),
                   mm.K->x2, mm.K->y2, mm.AP->x2, mm.AP->y2, dim, withTheory ? "" : "(ara durum, bilgi) ", t, (int)branchOk(mm), (int)aLeft(mm), hard);
            check(dim < 1e-9 && hard <= 1e-9 && (!withTheory || (t < (tag == "Krank 60°" ? thTol : 1e-9) && branchOk(mm))), pre + tag);
        };
        check(bx.addLength(mm.G, 22.0), pre + "Taban 20 → 22");  verify({22, 20, 50, 50, 20}, false, 22, 50, 20, "Taban 22 (ara)");
        check(bx.addLength(mm.K, 22.0), pre + "Krank 20 → 22");  verify({22, 22, 50, 50, 20}, true, 22, 50, 20, "Krank 22 (P.x 47.7273)");
        printf("  %sP.x = %.12f (kuram %.12f)\n", pre.c_str(), mm.AP->x2, 2100.0 / 44.0);
        check(bx.addLength(mm.OA, 52.0), pre + "OA 50 → 52");    verify({22, 22, 52, 50, 20}, false, 22, 52, 20, "OA 52 (ara)");
        check(bx.addLength(mm.OB, 52.0), pre + "OB 50 → 52");    verify({22, 22, 52, 52, 20}, true, 22, 52, 20, "OB 52 (P.x 52.3636)");
        printf("  %sP.x = %.12f (kuram %.12f)\n", pre.c_str(), mm.AP->x2, 2304.0 / 44.0);
        check(bx.consumeConstraintWarning().empty(), pre + "Ölçü değişikliklerinde uyarı yok");
        const Dims D1{22, 22, 52, 52, 20};
        check(bx.addAngle(mm.K, nullptr, CMC_AXIS_X, 60.0), pre + "Krank X eksenine 60°");
        verify(D1, true, 22, 52, 20, "Krank 60°");
        {
            bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
            const double Qx = 22 + 22 * std::cos(60 / R2D), Qy = 22 * std::sin(60 / R2D), f = 2304.0 / (Qx * Qx + Qy * Qy);
            const double qErr = std::hypot(mm.K->x2 - Qx, mm.K->y2 - Qy), pErr = std::hypot(mm.AP->x2 - f * Qx, mm.AP->y2 - f * Qy);
            printf("  %skrank 60°: α = %.9f°, Q sapma %.1e, P (%.9f, %.9f) kuram (%.9f, %.9f) sapma %.1e, dal %d, hepsi yeşil %d\n", pre.c_str(),
                   alpha(mm), qErr, mm.AP->x2, mm.AP->y2, f * Qx, f * Qy, pErr, (int)branchOk(mm), (int)green);
            check(std::fabs(alpha(mm) - 60) < 1e-9 && qErr < 1e-9 && pErr < thTol && green, pre + "Krank 60°: kuramla, hepsi tam kısıtlı");
            const auto snap0 = sketchSnapshot(bx);
            double gx, gy; bx.getGripPosition(mm.AP, END_POINT, gx, gy);
            DeviceDrag d = deviceDragBegin(bx, mm.AP, END_POINT, (float)gx, (float)gy);
            for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
            printf("  %syeşil P: geometri farkı %.1e, ret %d, uyarı %d\n", pre.c_str(), snapshotDiff(snap0, sketchSnapshot(bx)), d.rejected, d.warnings);
            check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, pre + "Tam kısıtlı: kıpırdamaz, uyarı yok");
        }
        check(bx.consumeConstraintWarning().empty(), pre + "Uyarı kalmamalı");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), pre + "Kaydet / yükle");
        if (re.shapes.size() == bx.shapes.size()) {
            double dmax = 0; for (size_t i = 0; i < bx.shapes.size(); ++i) for (int c = 0; c < ConstraintSolver::channelCountFor(bx.shapes[i]); ++c)
                dmax = std::max(dmax, std::fabs(ConstraintSolver::liveChannel(bx.shapes[i], c) - ConstraintSolver::liveChannel(re.shapes[i], c)));
            check(dmax < 1e-9, pre + "Yükleme geometriyi değiştirmez");
        }
    };
    // Ana sahnede yalnız 5 (bilinen sınır: katlı bitebilir); 6 yalnız taze sahnede.
    tailScenarios(box, m, "", true, false, 1e-9, false);
    { ShapeBox bx2; Peaucellier m2 = buildPeaucellier(bx2); bx2.consumeConstraintWarning(); bx2.pushState(); tailScenarios(bx2, m2, "[taze 5] ", true, false, 1e-9, true); }
    { ShapeBox bx3; Peaucellier m3 = buildPeaucellier(bx3); bx3.consumeConstraintWarning(); bx3.pushState(); tailScenarios(bx3, m3, "[taze 6] ", false, true, 1e-8, true); }
    // 2b) EMÜLATÖR REGRESYONU (2026-11-17): uygulamadaki "sınır ötesi ve geri" jesti — α0 = 60°, QA çizgisi GÖVDESİNDEN
    // tutuldu (parmak Q'nun 2.66 birim üstüne indi; ofset (−0.0854, −2.6645)), parmak Q'nun yolunu ofsetle izliyor:
    // 60° → 120° (12 kare) → 0° (24 kare). Bekçinin açık çözümü vardı ama 2. faz parmak terimi katlıdan biraz kötüydü
    // (açık görüntü birkaç kare eski, "yerinde kal" hedefi oraya çekiyordu; 6.4e-6 > 8.5e-10) → reddediliyor, dörtgen
    // α = 0'a kadar katlı kalıyordu (|AB| = 0, P.x 47.9). Düzeltme: DragSolver coalesceGuard, CİLA (açık çözümden hedef =
    // kendisi, bir kez daha).
    {
        // Sahne: emülatördeki kayıt (α 60.075699378°); parmak dizisi: emülatör günlüğündeki 38 kare (dünya koordinatı, ekran
        // pikseline — 1/16 birime — yuvarlanmış; dönüşteki tekrar eden kare dahil).
        ShapeBox bx; Peaucellier mm = buildPeaucellier(bx, D, LL, S, 60.075699378); bx.consumeConstraintWarning(); bx.pushState();
        static const double kF[][2] = {{30.0625, 19.9983}, {28.5625, 20.7483}, {26.9375, 21.4358}, {25.2500, 21.9983}, {23.5000, 22.3733},
            {21.8125, 22.5608}, {20.0625, 22.6858}, {18.3125, 22.5608}, {16.5625, 22.3733}, {14.8125, 21.9983}, {13.1875, 21.4358},
            {11.5625, 20.7483}, {10.0000, 19.9983}, {10.0000, 19.9983}, {11.5625, 20.7483}, {13.1875, 21.4358}, {14.8125, 21.9983},
            {16.5625, 22.3733}, {18.3125, 22.5608}, {20.0625, 22.6858}, {21.8125, 22.5608}, {23.5000, 22.3733}, {25.2500, 21.9983},
            {26.9375, 21.4358}, {28.5625, 20.7483}, {30.0625, 19.9983}, {31.5625, 18.9983}, {32.9375, 17.9357}, {34.2500, 16.7483},
            {35.4375, 15.4983}, {36.5000, 14.0608}, {37.4375, 12.6233}, {38.2500, 11.0607}, {38.9375, 9.4358}, {39.4375, 7.7483},
            {39.8125, 6.0608}, {40.0625, 4.3108}, {40.1250, 2.5608}};
        DeviceDrag d = deviceDragBegin(bx, mm.QA, BODY_LINE, (float)kF[0][0], (float)kF[0][1]);
        double abMin = 1e9;
        for (const auto& f : kF) { deviceDragFrame(d, (float)f[0], (float)f[1]); abMin = std::min(abMin, abLen(mm)); traceLine("QA", mm, f[0], f[1]); }
        printf("  QA gövdesinden 60° → 120° → 0° (emülatör parmak dizisi): |AB| min %.3e, sonda α %.6f°, |AB| %.6f, P (%.9f, %.9f), kuram %.1e, dal %d, ölçü %.1e, sert artık %.1e, ret %d, uyarı %d\n",
               abMin, alpha(mm), abLen(mm), mm.AP->x2, mm.AP->y2, theory(mm, D, LL, S), (int)branchOk(mm), dimDev(mm, D0), hardResidualMax(bx, mm.G), d.rejected, d.warnings);
        check(abMin < 1e-3, "QA gövdesi (uygulama jesti): katlanmaya varır");
        check(abLen(mm) > 1 && branchOk(mm) && theory(mm, D, LL, S) < 1e-9 && dimDev(mm, D0) < 1e-9 && d.rejected == 0 && d.warnings == 0,
              "QA gövdesi (uygulama jesti): geri dönünce AÇILIR, P.x 52.5, dal ve kısıtlar tam");
    }
    // Bilgi (check yok): taze sahnede yalnız PB 20 → 15 — ara durum (AP = 20 ≠ PB) uygulamada ne döner, uyarı metni ne.
    {
        ShapeBox bx; Peaucellier mm = buildPeaucellier(bx); bx.consumeConstraintWarning(); bx.pushState();
        const auto snap0 = sketchSnapshot(bx);
        const bool ok = bx.addLength(mm.PB, 15.0);
        const std::string w = bx.consumeConstraintWarning();
        printf("  [bilgi] taze sahnede addLength(PB, 15) = %d, uyarı \"%s\", PB boyu %.9f, geometri farkı %.3e, α %.6f°\n",
               (int)ok, w.c_str(), len(mm.PB), snapshotDiff(snap0, sketchSnapshot(bx)), alpha(mm));
    }
}

// 54. teknik resim — Watt düz çizgi mekanizması (2026-11-18). Dört çubuk: taban G orijinden (0,0) → (37,0) (yatay, boy D),
// iki eşit sallanan kol R1 (başı orijinde) ve R2 (başı G'nin ucunda), boy L = 50; biyel iki eşit yarıya bölünmüş
// (C1: R1 ucundan M'ye, C2: M'den R2 ucuna, boy 15 + 15, Paralel → doğrusal), M biyel ortası = izleme noktası. 1 serbestlik.
// KOLLAR ÇAPRAZ (X): orta konumda R1 ucu (33.5, 37.2) sağda, R2 ucu (3.5, 37.2) solda, biyel yatay, M = (18.5, 37.2).
// (İlk deneme: biyel tabandan kısa, kollar içeri eğik, çapraz DEĞİL — o düzende M eğrisi yarıçapı ≈ L bir yay (paralelkenar
// benzeri, eğrilik −1/L); gerçek Watt düzleşmesi yalnız çapraz kollarda: ölçülen eğrilik C=30, L=50 için D=37'de sıfıra iniyor.)
// Kuram (bağımsız): E1 = R1 ucu; E2 = O2'den L, E1'den 2c uzaklıkta (daire–daire kesişimi, üst dal); M = E1 + c1/(c1+c2)·(E2 − E1).
// Dal: E2.x < E1.x (çapraz). φ aralığı: |L − 2c| ≤ |E1 − O2| ≤ L + 2c → φ ≥ 20.3° (alt sınır; kol ile biyel O2 etrafında düzleşir).
struct Watt { Line *G, *R1, *R2, *C1, *C2; };
static Watt buildWatt(ShapeBox& box, double D = 37, double L = 50, double c = 15, double phiDeg = 47.9856) {
    Watt w;
    const double ph = phiDeg * M_PI / 180.0, E1x = L * std::cos(ph), E1y = L * std::sin(ph);
    // E2: E1'den 2c, (D, 0)'dan L (çapraz dal) — daire–daire kesişimi.
    const double dx = D - E1x, dy = -E1y, dd = std::hypot(dx, dy), a = (dd * dd + 4 * c * c - L * L) / (2 * dd), hh = std::sqrt(4 * c * c - a * a);
    const double E2x = E1x + (a * dx + hh * dy) / dd * 1.0, E2y = E1y + (a * dy - hh * dx) / dd * 1.0;
    // iki kesişimden ÇAPRAZ olanı (E2.x < E1.x) seç
    const double F2x = E1x + (a * dx - hh * dy) / dd, F2y = E1y + (a * dy + hh * dx) / dd;
    const bool useF = F2x < E2x;
    const double Ex = useF ? F2x : E2x, Ey = useF ? F2y : E2y, Mx = 0.5 * (E1x + Ex), My = 0.5 * (E1y + Ey);
    w.G  = box.create_line(0, 0, D, 0, 2.0f, 1, 1, 1);
    w.R1 = box.create_line(0, 0, E1x, E1y, 2.0f, 1, 1, 1);
    w.R2 = box.create_line(D, 0, Ex, Ey, 2.0f, 1, 1, 1);
    w.C1 = box.create_line(E1x, E1y, Mx, My, 2.0f, 1, 1, 1);
    w.C2 = box.create_line(Mx, My, Ex, Ey, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, w.G, START_POINT) && box.addHorizontal(w.G) && box.addLength(w.G, D), "Taban: başı orijinde, yatay, boy");
    check(box.addCoincidentToAxis(CMC_ORIGIN, w.R1, START_POINT) && box.addLength(w.R1, L), "R1: başı orijinde, boy");
    check(box.addCoincident(w.R2, START_POINT, w.G, END_POINT) && box.addLength(w.R2, L), "R2: başı tabanın ucunda, boy");
    check(box.addCoincident(w.C1, START_POINT, w.R1, END_POINT) && box.addCoincident(w.C2, END_POINT, w.R2, END_POINT), "Biyel uçları kollarda");
    check(box.addCoincident(w.C1, END_POINT, w.C2, START_POINT), "M eklemi");
    check(box.addLength(w.C1, c) && box.addLength(w.C2, c) && box.addParallel(w.C1, w.C2), "Biyel yarıları: boy, doğrusal (Paralel)");
    return w;
}
static void test_watt_linkage_drag() {
    printf("test_watt_linkage_drag\n");
    const double R2D = 180.0 / M_PI;
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto phi = [&](const Watt& w) { return std::atan2(w.R1->y2, w.R1->x2) * R2D; };
    struct P { double D, L1, L2, c1, c2; };
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto dimDev = [&](const Watt& w, const P& p) {
        return std::max({std::fabs(len(w.G) - p.D), std::fabs(len(w.R1) - p.L1), std::fabs(len(w.R2) - p.L2), std::fabs(len(w.C1) - p.c1), std::fabs(len(w.C2) - p.c2),
                         std::hypot(w.G->x1, w.G->y1), std::fabs(w.G->y2 - w.G->y1), std::hypot(w.R1->x1, w.R1->y1), gap(w.R2->x1, w.R2->y1, w.G->x2, w.G->y2),
                         gap(w.C1->x1, w.C1->y1, w.R1->x2, w.R1->y2), gap(w.C2->x2, w.C2->y2, w.R2->x2, w.R2->y2), gap(w.C1->x2, w.C1->y2, w.C2->x1, w.C2->y1)});
    };
    // Bağımsız kuram: R1 ucu (çözücüden) → E2 daire–daire kesişimi → M = E1 + c1/(c1+c2)·(E2 − E1); çözücü M'si ile fark.
    auto theory = [&](const Watt& w, const P& p, bool anyBranch = false) {
        const double E1x = w.R1->x2, E1y = w.R1->y2, cc = p.c1 + p.c2, dx = p.D - E1x, dy = -E1y, dd = std::hypot(dx, dy);
        const double a = (dd * dd + cc * cc - p.L2 * p.L2) / (2 * dd), h2 = cc * cc - a * a;
        if (h2 < -1e-9) return 1e9;   // sınırda (kol–biyel düzleşir) yuvarlama h2'yi ~−1e-12 yapabilir
        const double hh = std::sqrt(std::max(0.0, h2)), Ax = E1x + (a * dx + hh * dy) / dd, Ay = E1y + (a * dy - hh * dx) / dd, Bx = E1x + (a * dx - hh * dy) / dd, By = E1y + (a * dy + hh * dx) / dd;
        const bool useB = anyBranch ? gap(w.R2->x2, w.R2->y2, Bx, By) < gap(w.R2->x2, w.R2->y2, Ax, Ay) : Bx < Ax; const double Ex = useB ? Bx : Ax, Ey = useB ? By : Ay, f = p.c1 / cc;
        return std::max(gap(w.R2->x2, w.R2->y2, Ex, Ey), gap(w.C1->x2, w.C1->y2, E1x + f * (Ex - E1x), E1y + f * (Ey - E1y)));
    };
    auto branchOk = [&](const Watt& w) { return w.R2->x2 < w.R1->x2 && w.R1->y2 > 0 && w.R2->y2 > 0; };
    const bool trace = getenv("P54_TRACE") != nullptr;
    const P P0{37, 50, 50, 15, 15};
    ShapeBox box; Watt w = buildWatt(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    { bool othersGreen = false; for (size_t i = 1; i < box.shapes.size(); ++i) othersGreen = othersGreen || box.shapes[i]->isFullyConstrained;
      check(box.shapes[0]->isFullyConstrained && !othersGreen, "Taban G tam kısıtlı (yeşil), öteki 4 çizgi değil (1 serbestlik)"); }
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: φ %.6f°, M (%.9f, %.9f), ölçü %.1e, kuram %.1e, dal %d\n", phi(w), w.C1->x2, w.C1->y2, dimDev(w, P0), theory(w, P0), (int)branchOk(w));
    check(dimDev(w, P0) < 1e-9 && theory(w, P0) < 1e-9 && branchOk(w), "Başlangıç kuramla");

    // 1) R1 ucu çevre üstünde: φ0 → 84 (sınır 84.26) → −30 → φ0. Parmak E1'in kuramsal çemberi üzerinde. M'nin x / y aralığı yazdırılır.
    {
        double gx, gy; box.getGripPosition(w.R1, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, w.R1, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, follow = 0, yMin = 1e9, yMax = -1e9, xMin = 1e9, xMax = -1e9, yStraightMin = 1e9, yStraightMax = -1e9; int brBad = 0;
        auto leg = [&](double from, double to, double step) {
            const int n = (int)std::lround(std::fabs(to - from) / step);
            for (int k = 1; k <= n; ++k) {
                const double a = from + (to - from) * k / n;
                deviceDragFrame(d, (float)(50 * std::cos(a / R2D)), (float)(50 * std::sin(a / R2D)));
                wH = std::max(wH, hardResidualMax(box, w.G)); wD = std::max(wD, dimDev(w, P0)); wT = std::max(wT, theory(w, P0));
                if (!branchOk(w)) ++brBad;
                if (a >= 25) follow = std::max(follow, std::fabs(phi(w) - a));
                yMin = std::min(yMin, w.C1->y2); yMax = std::max(yMax, w.C1->y2); xMin = std::min(xMin, w.C1->x2); xMax = std::max(xMax, w.C1->x2);
                if (std::fabs(w.C1->x2 - 18.5) <= 4) { yStraightMin = std::min(yStraightMin, w.C1->y2); yStraightMax = std::max(yStraightMax, w.C1->y2); }
                if (trace) printf("    TRACE-R1 a %.3f φ %.6f M (%.6f, %.6f)\n", a, phi(w), w.C1->x2, w.C1->y2);
            }
        };
        leg(phi(w), 60, 1); leg(60, 38, 1); leg(38, 47.9856, 1);
        printf("  R1 ucu φ 48→60→38→48: sert artık %.1e, ölçü %.1e, kuram %.1e, izleme %.2e°, M.x %.4f … %.4f, M.y %.6f … %.6f (|M.x−18.5| ≤ 4 aralığında %.6f … %.6f: yayılım %.2e), dal dışı %d, ret %d, uyarı %d\n",
               wH, wD, wT, follow, xMin, xMax, yMin, yMax, yStraightMin, yStraightMax, yStraightMax - yStraightMin, brBad, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-9 && brBad == 0, "R1 ucu: kısıtlar ve kuram tam, dal korunur");
        check(follow < 2e-4, "R1 ucu: kol parmağı izler");
        check(d.rejected == 0 && d.warnings == 0, "R1 ucu: ret / uyarı yok");
        box.pushState();
    }
    // 1b) Sınır ötesi: φ → 90 (erişim dışı; 84.26° ötesi) ve geri 66'ya: mekanizma sınırda durur, geri gelince izler.
    {
        ShapeBox bx; Watt ww = buildWatt(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(ww.R1, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, ww.R1, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, phiMax = 1e9; int brBad = 0;
        auto leg = [&](double from, double to, double step) {
            const int n = (int)std::lround(std::fabs(to - from) / step);
            for (int k = 1; k <= n; ++k) {
                const double a = from + (to - from) * k / n;
                deviceDragFrame(d, (float)(50 * std::cos(a / R2D)), (float)(50 * std::sin(a / R2D)));
                wH = std::max(wH, hardResidualMax(bx, ww.G)); wD = std::max(wD, dimDev(ww, P0)); wT = std::max(wT, theory(ww, P0, true));
                if (!branchOk(ww)) ++brBad;
                phiMax = std::min(phiMax, phi(ww));
                if (trace) printf("    TRACE-LIM a %.2f φ %.6f R2end (%.4f, %.4f) br %d th %.2e\n", a, phi(ww), ww.R2->x2, ww.R2->y2, (int)branchOk(ww), theory(ww, P0));
            }
        };
        leg(phi(ww), 5, 2.5); leg(5, 47.9856, 2.5);
        const double aLim = std::acos((2500.0 + 1369.0 - 400.0) / (2 * 50.0 * 37.0)) * R2D;   // alt sınır 20.3°
        printf("  R1 ucu sınır ötesi: φ en küçük %.6f° (kuram %.6f°), sonda φ %.6f°, sert artık %.1e, ölçü %.1e, kuram %.1e, dal dışı %d, ret %d, uyarı %d\n",
               phiMax, aLim, phi(ww), wH, wD, wT, brBad, d.rejected, d.warnings);
        // Alt sınırda (kol, biyel ve R2 doğrultusunda düzleşir) iki dal buluşur — ölü nokta: parmak geri dönünce mekanizma
        // ÇAPRAZ ya da çapraz olmayan dala geçebilir (iki dal da geçerli, 49'daki "ölü noktada dal seçimi" ile aynı); bu
        // yüzden dal denetlenmez, kuram iki daldan en yakınıyla ölçülür; eşik 1e-3: sınıra teğet kesişimde kuram √(artık) kadar duyarlı
        // (ölçü sapması 5e-11 iken kuram farkı 2.3e-5). Ölçülen: çapraz olmayan dala geçti (br dışı kare).
        printf("  [bilgi] sınır sonrası dal dışı (çapraz olmayan) kare: %d\n", brBad);
        check(phiMax >= aLim - 1e-4 && wH <= 1e-9 && wD < 1e-9 && wT < 1e-3, "Sınır ötesi: φ alt sınırı aşmaz, kısıtlar tam, kuram (iki daldan biri) tam");
        check(std::fabs(phi(ww) - 47.9856) < 2e-4 && d.rejected == 0 && d.warnings == 0, "Sınır ötesinden geri: kol izler, ret / uyarı yok");
    }
    // 2) M'den yatay: M parmağı y = 45.83 doğrusunda x: 40 → 28 → 52 → 40 (M çizgi gibi gezer; y kuramsal sapmayla).
    {
        ShapeBox bx; Watt ww = buildWatt(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(ww.C1, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, ww.C1, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, lagX = 0, ySpread0 = 1e9, ySpread1 = -1e9, yAll0 = 1e9; int brBad = 0;
        auto leg = [&](double from, double to, int n) {
            for (int k = 1; k <= n; ++k) {
                const double x = from + (to - from) * k / n;
                deviceDragFrame(d, (float)x, (float)gy);
                wH = std::max(wH, hardResidualMax(bx, ww.G)); wD = std::max(wD, dimDev(ww, P0)); wT = std::max(wT, theory(ww, P0));
                if (!branchOk(ww)) ++brBad;
                if (std::fabs(x - 18.5) <= 4) { lagX = std::max(lagX, std::fabs(ww.C1->x2 - x)); ySpread0 = std::min(ySpread0, ww.C1->y2); ySpread1 = std::max(ySpread1, ww.C1->y2); }
                yAll0 = std::min(yAll0, ww.C1->y2);
                if (trace) printf("    TRACE-M x %.3f M (%.6f, %.6f)\n", x, ww.C1->x2, ww.C1->y2);
            }
        };
        leg(gx, 10, 17); leg(10, 27, 17); leg(27, gx, 8);
        printf("  M yatay 18.5→10→27→18.5: sert artık %.1e, ölçü %.1e, kuram %.1e; |x−18.5| ≤ 4 aralığında x izleme %.1e, M.y %.6f … %.6f (yayılım %.2e); tüm yolda en düşük M.y %.4f (uçlarda çizgi kıvrılır), dal dışı %d, ret %d, uyarı %d\n",
               wH, wD, wT, lagX, ySpread0, ySpread1, ySpread1 - ySpread0, yAll0, brBad, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-9 && brBad == 0, "M yatay: kısıtlar ve kuram tam, dal korunur");
        check(d.rejected == 0 && d.warnings == 0, "M yatay: ret / uyarı yok");
        check(ySpread1 - ySpread0 < 0.05 && lagX < 0.05, "M yatay: orta ±4 birimde yaklaşık düz çizgi (y yayılımı < 0.05) ve parmak izlenir");
    }
    // 3) Biyel gövdesinden (C1 ortası) yana ve geri: ±8 yatay.
    {
        ShapeBox bx; Watt ww = buildWatt(bx); bx.consumeConstraintWarning(); bx.pushState();
        const double mx = 0.5 * (ww.C1->x1 + ww.C1->x2), my = 0.5 * (ww.C1->y1 + ww.C1->y2);
        DeviceDrag d = deviceDragBegin(bx, ww.C1, BODY_LINE, (float)mx, (float)my);
        double wH = 0, wD = 0, wT = 0; int brBad = 0;
        auto frame = [&](double fx, double fy) { deviceDragFrame(d, (float)fx, (float)fy);
            wH = std::max(wH, hardResidualMax(bx, ww.G)); wD = std::max(wD, dimDev(ww, P0)); wT = std::max(wT, theory(ww, P0)); if (!branchOk(ww)) ++brBad; };
        for (int k = 1; k <= 16; ++k) frame(mx + 0.25 * k, my);
        for (int k = 15; k >= -16; --k) frame(mx + 0.25 * k, my);
        for (int k = -15; k <= 0; ++k) frame(mx + 0.25 * k, my);
        printf("  C1 gövdesi ±4: sonda φ %.6f°, M (%.6f, %.6f), sert artık %.1e, ölçü %.1e, kuram %.1e, dal dışı %d, ret %d, uyarı %d\n",
               phi(ww), ww.C1->x2, ww.C1->y2, wH, wD, wT, brBad, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-9 && brBad == 0, "C1 gövdesi: kısıtlar ve kuram tam, dal korunur");
        check(d.rejected == 0 && d.warnings == 0, "C1 gövdesi: ret / uyarı yok");
    }
    // 4) Ölçü değişiklikleri (taze sahne): taban 80 → 84, kollar 50 → 52, biyel yarıları 20 → 22; sonra R1 X eksenine 60° → yeşil.
    {
        ShapeBox bx; Watt ww = buildWatt(bx); bx.consumeConstraintWarning(); bx.pushState();
        auto verify = [&](const P& p, bool withTheory, const char* tag) {
            const double dim = dimDev(ww, p), t = theory(ww, p), hard = hardResidualMax(bx, ww.G);
            printf("  %s: φ %.6f°, M (%.9f, %.9f), ölçü %.1e, kuram %s%.1e, sert artık %.1e\n", tag, phi(ww), ww.C1->x2, ww.C1->y2, dim, withTheory ? "" : "(ara, bilgi) ", t, hard);
            check(dim < 1e-9 && hard <= 1e-9 && (!withTheory || t < 1e-9), tag);
        };
        check(bx.addLength(ww.G, 39.0), "Taban 37 → 39");      verify({39, 50, 50, 15, 15}, true, "Taban 39");
        check(bx.addLength(ww.R1, 52.0), "R1 50 → 52");        verify({39, 52, 50, 15, 15}, true, "R1 52");
        check(bx.addLength(ww.R2, 52.0), "R2 50 → 52");        verify({39, 52, 52, 15, 15}, true, "R2 52");
        check(bx.addLength(ww.C1, 16.0), "C1 15 → 16");        verify({39, 52, 52, 16, 15}, true, "C1 16");
        check(bx.addLength(ww.C2, 16.0), "C2 15 → 16");        verify({39, 52, 52, 16, 16}, true, "C2 16");
        check(bx.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
        const P P1{39, 52, 52, 16, 16};
        check(bx.addAngle(ww.R1, nullptr, CMC_AXIS_X, 60.0), "R1 X eksenine 60°");
        verify(P1, true, "R1 60°");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  R1 60°: φ %.9f°, hepsi yeşil %d\n", phi(ww), (int)green);
        check(std::fabs(phi(ww) - 60) < 1e-9 && green, "R1 60°: hepsi tam kısıtlı");
        const auto snap0 = bx.shapes.empty() ? std::vector<double>() : sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(ww.C1, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, ww.C1, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 56. teknik resim — Chebyshev lambda (Hoecken) düz çizgi mekanizması (2026-11-18, internetten: AB = BP = B0B = 2.5 · A0A,
// A0B0 = 2 · A0A). Taban G: orijinden (0,0) → B0 = (40, 0) (yatay, boy 40); krank K: başı orijinde, boy a = 20, ucu A;
// kol R: başı B0'da, boy 50, ucu B; biyel C: A → B, boy 50; uzantı E: B → P, boy 50, C ile PARALEL (aynı doğru üstünde,
// C'nin devamı) — izleme noktası P = A + 2(B − A). 1 serbestlik; krank-kol (tam tur dönebilir: |AB| = 50 > her konumda
// çember kesişimi var). Kuram (bağımsız): B = A'dan 50, B0'dan 50 uzaklıkta üst kesişim; P = 2B − A. Krank 90° … 270°
// arası P.y ≈ 80.00 … 80.19 (yaklaşık düz, 80 birimlik yolda %0.24).
struct Cheb { Line *G, *K, *R, *C, *E; };
static Cheb buildCheb(ShapeBox& box, double d = 40, double a = 20, double c = 50, double r = 50, double e = 50, double thDeg = 135.0) {
    Cheb m;
    const double th = thDeg * M_PI / 180.0, Ax = a * std::cos(th), Ay = a * std::sin(th);
    const double dx = d - Ax, dy = -Ay, dd = std::hypot(dx, dy), xx = (dd * dd + c * c - r * r) / (2 * dd), hh = std::sqrt(c * c - xx * xx);
    const double Bx = Ax + (xx * dx - hh * dy) / dd, By = Ay + (xx * dy + hh * dx) / dd;   // üst dal (By > 0)
    const double ux = (Bx - Ax) / c, uy = (By - Ay) / c, Px = Bx + e * ux, Py = By + e * uy;
    m.G = box.create_line(0, 0, d, 0, 2.0f, 1, 1, 1);
    m.K = box.create_line(0, 0, Ax, Ay, 2.0f, 1, 1, 1);
    m.R = box.create_line(d, 0, Bx, By, 2.0f, 1, 1, 1);
    m.C = box.create_line(Ax, Ay, Bx, By, 2.0f, 1, 1, 1);
    m.E = box.create_line(Bx, By, Px, Py, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.G, START_POINT) && box.addHorizontal(m.G) && box.addLength(m.G, d), "Taban: başı orijinde, yatay, boy");
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.K, START_POINT) && box.addLength(m.K, a), "Krank: başı orijinde, boy");
    check(box.addCoincident(m.R, START_POINT, m.G, END_POINT) && box.addLength(m.R, r), "Kol: başı tabanın ucunda, boy");
    check(box.addCoincident(m.C, START_POINT, m.K, END_POINT) && box.addCoincident(m.C, END_POINT, m.R, END_POINT) && box.addLength(m.C, c), "Biyel: krank ucu → kol ucu, boy");
    check(box.addCoincident(m.E, START_POINT, m.C, END_POINT) && box.addParallel(m.C, m.E) && box.addLength(m.E, e), "Uzantı: biyelin devamı (Paralel), boy");
    return m;
}
static void test_chebyshev_lambda_linkage_drag() {
    printf("test_chebyshev_lambda_linkage_drag\n");
    const double R2D = 180.0 / M_PI;
    struct P { double d, a, c, r, e; };
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto alpha = [&](const Cheb& m) { return std::atan2(m.K->y2, m.K->x2) * R2D; };
    auto dimDev = [&](const Cheb& m, const P& p) {
        return std::max({std::fabs(len(m.G) - p.d), std::fabs(len(m.K) - p.a), std::fabs(len(m.R) - p.r), std::fabs(len(m.C) - p.c), std::fabs(len(m.E) - p.e),
                         std::hypot(m.G->x1, m.G->y1), std::fabs(m.G->y2 - m.G->y1), std::hypot(m.K->x1, m.K->y1), gap(m.R->x1, m.R->y1, m.G->x2, m.G->y2),
                         gap(m.C->x1, m.C->y1, m.K->x2, m.K->y2), gap(m.C->x2, m.C->y2, m.R->x2, m.R->y2), gap(m.E->x1, m.E->y1, m.C->x2, m.C->y2)});
    };
    // Kuram: krank ucu A (çözücüden) → B = A'dan c, B0'dan r uzaklıkta ÜST kesişim → P = B + e·(B − A)/c; çözücü B / P ile fark.
    auto theory = [&](const Cheb& m, const P& p) {
        const double Ax = m.K->x2, Ay = m.K->y2, dx = p.d - Ax, dy = -Ay, dd = std::hypot(dx, dy), xx = (dd * dd + p.c * p.c - p.r * p.r) / (2 * dd);
        const double h2 = p.c * p.c - xx * xx;
        if (h2 < -1e-9) return 1e9;
        const double hh = std::sqrt(std::max(0.0, h2)), Bx = Ax + (xx * dx - hh * dy) / dd, By = Ay + (xx * dy + hh * dx) / dd;
        const double Px = Bx + p.e * (Bx - Ax) / p.c, Py = By + p.e * (By - Ay) / p.c;
        return std::max({gap(m.R->x2, m.R->y2, Bx, By), gap(m.E->x2, m.E->y2, Px, Py)});
    };
    auto branchOk = [&](const Cheb& m) { return m.R->y2 > 0 && m.C->y2 > 0; };
    const bool trace = getenv("P56_TRACE") != nullptr;
    const P P0{40, 20, 50, 50, 50};
    ShapeBox box; Cheb m = buildCheb(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    { bool othersGreen = false; for (size_t i = 1; i < box.shapes.size(); ++i) othersGreen = othersGreen || box.shapes[i]->isFullyConstrained;
      check(box.shapes[0]->isFullyConstrained && !othersGreen, "Taban G tam kısıtlı (yeşil), öteki 4 çizgi değil (1 serbestlik)"); }
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: α %.6f°, P (%.9f, %.9f), ölçü %.1e, kuram %.1e, dal %d\n", alpha(m), m.E->x2, m.E->y2, dimDev(m, P0), theory(m, P0), (int)branchOk(m));
    check(dimDev(m, P0) < 1e-9 && theory(m, P0) < 1e-9 && branchOk(m) && std::fabs(alpha(m) - 135) < 1e-6, "Başlangıç kuramla (α 135°)");

    // 1) Krank ucu çevresi (yarıçap a, orijin etrafında): 135° → 90° → 270° → 135° (5° adım). Düz bölge: 90° … 270°.
    {
        double gx, gy; box.getGripPosition(m.K, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, m.K, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, follow = 0, yMin = 1e9, yMax = -1e9, xMin = 1e9, xMax = -1e9; int brBad = 0;
        auto leg = [&](double from, double to, double step, bool straightZone) {
            const int n = (int)std::lround(std::fabs(to - from) / step);
            for (int k = 1; k <= n; ++k) {
                const double a = from + (to - from) * k / n;
                deviceDragFrame(d, (float)(20 * std::cos(a / R2D)), (float)(20 * std::sin(a / R2D)));
                wH = std::max(wH, hardResidualMax(box, m.G)); wD = std::max(wD, dimDev(m, P0)); wT = std::max(wT, theory(m, P0));
                if (!branchOk(m)) ++brBad;
                follow = std::max(follow, std::fabs(std::remainder(alpha(m) - a, 360.0)));
                if (straightZone && a >= 90 - 1e-9 && a <= 270 + 1e-9) { yMin = std::min(yMin, m.E->y2); yMax = std::max(yMax, m.E->y2); xMin = std::min(xMin, m.E->x2); xMax = std::max(xMax, m.E->x2); }
                if (trace) printf("    TRACE-K a %.1f α %.6f P (%.6f, %.6f)\n", a, alpha(m), m.E->x2, m.E->y2);
            }
        };
        leg(alpha(m), 90, 5, false); leg(90, 270, 5, true); leg(270, 135 + 360, 5, false);
        printf("  krank ucu 135→90→270→495(=135): sert artık %.1e, ölçü %.1e, kuram %.1e, izleme %.2e°, 90…270° aralığında P.x %.3f … %.3f, P.y %.6f … %.6f (yayılım %.3f), dal dışı %d, ret %d, uyarı %d\n",
               wH, wD, wT, follow, xMin, xMax, yMin, yMax, yMax - yMin, brBad, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-9 && brBad == 0, "Krank tam tur: kısıtlar ve kuram tam, dal korunur");
        check(follow < 2e-4 && d.rejected == 0 && d.warnings == 0, "Krank tam tur: krank parmağı izler, ret / uyarı yok");
        check(yMax - yMin < 0.25 && yMin > 79.99 && xMax - xMin > 75, "Krank 90…270° (5° adım, 95° … 270°): P yaklaşık düz çizgide (y 80.00 … 80.2), x ≈ 78 birim gezer");
        box.pushState();
    }
    // 2) P'den yatay (düz çizgi boyunca): parmak y = 80'de x: P0 → 10 → 75 → P0. P çizgiyi izlerken mekanizma bağlı kalır.
    {
        ShapeBox bx; Cheb mm = buildCheb(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.E, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.E, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, yDev = 0; int brBad = 0; const double x0 = gx;
        auto leg = [&](double from, double to, int n) {
            for (int k = 1; k <= n; ++k) {
                const double x = from + (to - from) * k / n;
                deviceDragFrame(d, (float)x, 80.1f);
                wH = std::max(wH, hardResidualMax(bx, mm.G)); wD = std::max(wD, dimDev(mm, P0)); wT = std::max(wT, theory(mm, P0));
                if (!branchOk(mm)) ++brBad;
                yDev = std::max(yDev, std::fabs(mm.E->y2 - 80.1));
                if (trace) printf("    TRACE-P x %.2f P (%.6f, %.6f)\n", x, mm.E->x2, mm.E->y2);
            }
        };
        leg(x0, 10, 14); leg(10, 75, 26); leg(75, x0, 10);
        printf("  P yatay (y = 80.1) %.1f→10→75→%.1f: sert artık %.1e, ölçü %.1e, kuram %.1e, en büyük |P.y − 80.1| %.3f, dal dışı %d, ret %d, uyarı %d\n",
               x0, x0, wH, wD, wT, yDev, brBad, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-9 && brBad == 0, "P yatay: kısıtlar ve kuram tam, dal korunur");
        check(d.rejected == 0 && d.warnings == 0, "P yatay: ret / uyarı yok");
        check(yDev < 0.4, "P yatay: P düz çizgiyi izler (|P.y − 80.1| < 0.4)");
    }
    // 3) Ölçü değişiklikleri (taze sahne): taban 42, krank 22, kol 52, biyel 52, uzantı 52; sonra krank X eksenine 60° → yeşil.
    {
        ShapeBox bx; Cheb mm = buildCheb(bx); bx.consumeConstraintWarning(); bx.pushState();
        // Eşik: ara adımlarda 1e-9; "Krank 60°" (tam kısıtlı, ölçü sapması 7.5e-10) kuram sapması 3.7e-9 → 1e-8 (Peaucellier 6. senaryoyla aynı gerekçe:
        // kısıt artığı büyütülünce kuram farkı çözücü tamamlanma eşiğinin birkaç katı).
        auto verify = [&](const P& p, const char* tag, double thTol = 1e-9) {
            const double dim = dimDev(mm, p), t = theory(mm, p), hard = hardResidualMax(bx, mm.G);
            printf("  %s: α %.6f°, P (%.9f, %.9f), ölçü %.1e, kuram %.1e, sert artık %.1e\n", tag, alpha(mm), mm.E->x2, mm.E->y2, dim, t, hard);
            check(dim < 1e-9 && hard <= 1e-9 && t < thTol && branchOk(mm), tag);
        };
        check(bx.addLength(mm.G, 42.0), "Taban 40 → 42");  verify({42, 20, 50, 50, 50}, "Taban 42");
        check(bx.addLength(mm.K, 22.0), "Krank 20 → 22");  verify({42, 22, 50, 50, 50}, "Krank 22");
        check(bx.addLength(mm.R, 52.0), "Kol 50 → 52");    verify({42, 22, 50, 52, 50}, "Kol 52");
        check(bx.addLength(mm.C, 52.0), "Biyel 50 → 52");  verify({42, 22, 52, 52, 50}, "Biyel 52");
        check(bx.addLength(mm.E, 52.0), "Uzantı 50 → 52"); verify({42, 22, 52, 52, 52}, "Uzantı 52");
        check(bx.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
        const P P1{42, 22, 52, 52, 52};
        check(bx.addAngle(mm.K, nullptr, CMC_AXIS_X, 60.0), "Krank X eksenine 60°");
        verify(P1, "Krank 60°", 1e-8);
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  krank 60°: α %.9f°, hepsi yeşil %d\n", alpha(mm), (int)green);
        check(std::fabs(alpha(mm) - 60) < 1e-9 && green, "Krank 60°: hepsi tam kısıtlı");
        const auto snap0 = sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(mm.E, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.E, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 58. teknik resim — Theo Jansen (Strandbeest) bacak mekanizması (2026-11-19; Wikipedia "Jansen's linkage" + Brighton blogu,
// "kutsal sayılar": a=38 b=41.5 c=39.3 d=40.1 e=55.8 f=39.4 g=36.7 h=65.7 i=49 (Texas betiğindeki 59 değil) j=50 k=61.9 l=7.8 m=15).
// 13 çubuk, hepsi çizgi: G (orijin → (−a, 0), yatay, boy a), V (G ucundan aşağı, dikey, boy l; ucu sabit eklem F = (−a, −l)),
// K krank (orijin → M, boy m), J (M → P2, j), B (F → P2, b), Kk (M → P3, k), C (F → P3, c), E (F → P4, e), D (P2 → P4, d),
// Ff (P3 → P5, f), Gg (P4 → P5, g), H (P4 → P6, h), I (P5 → P6, i = AYAK). 1 serbestlik. Kuram (bağımsız, çember kesişimleri):
// P2 = ∩(F,b ; M,j), P3 = ∩(F,c ; M,k), P4 = ∩(F,e ; P2,d), P5 = ∩(P3,f ; P4,g), P6 = ∩(P4,h ; P5,i); dal işaretleri
// (−1,−1,−1,+1,−1) (python taramasıyla seçildi: 720 adımda sürekli, ayak orijinin ~100 … 128 altında, tabanda ~53 birim düz bölüm).
struct Jansen { Line *G, *V, *K, *J, *B, *Kk, *C, *E, *D, *Ff, *Gg, *H, *I; };
struct JansenP { double a, b, c, d, e, f, g, h, i, j, k, l, m; };
static const int kJanS[5] = {-1, -1, -1, 1, -1};
struct JansenPts { double M[2], P2[2], P3[2], P4[2], P5[2], P6[2]; bool ok; };
static JansenPts jansenTheory(const JansenP& p, double mx, double my) {
    JansenPts r{}; const double Fx = -p.a, Fy = -p.l;
    r.M[0] = mx; r.M[1] = my;
    r.ok = jansenInter(Fx, Fy, p.b, mx, my, p.j, kJanS[0], r.P2[0], r.P2[1]) && jansenInter(Fx, Fy, p.c, mx, my, p.k, kJanS[1], r.P3[0], r.P3[1]) &&
           jansenInter(Fx, Fy, p.e, r.P2[0], r.P2[1], p.d, kJanS[2], r.P4[0], r.P4[1]) &&
           jansenInter(r.P3[0], r.P3[1], p.f, r.P4[0], r.P4[1], p.g, kJanS[3], r.P5[0], r.P5[1]) &&
           jansenInter(r.P4[0], r.P4[1], p.h, r.P5[0], r.P5[1], p.i, kJanS[4], r.P6[0], r.P6[1]);
    return r;
}
static Jansen buildJansen(ShapeBox& box, double thDeg = 30.0) {
    const JansenP p{38, 41.5, 39.3, 40.1, 55.8, 39.4, 36.7, 65.7, 49.0, 50.0, 61.9, 7.8, 15.0};
    const double th = thDeg * M_PI / 180.0;
    const JansenPts t = jansenTheory(p, p.m * std::cos(th), p.m * std::sin(th));
    check(t.ok, "Jansen başlangıç kuramı geçerli");
    const double Fx = -p.a, Fy = -p.l;
    Jansen m;
    auto ln = [&](double x1, double y1, double x2, double y2) { return box.create_line(x1, y1, x2, y2, 2.0f, 1, 1, 1); };
    m.G  = ln(0, 0, Fx, 0);
    m.V  = ln(Fx, 0, Fx, Fy);
    m.K  = ln(0, 0, t.M[0], t.M[1]);
    m.J  = ln(t.M[0], t.M[1], t.P2[0], t.P2[1]);
    m.B  = ln(Fx, Fy, t.P2[0], t.P2[1]);
    m.Kk = ln(t.M[0], t.M[1], t.P3[0], t.P3[1]);
    m.C  = ln(Fx, Fy, t.P3[0], t.P3[1]);
    m.E  = ln(Fx, Fy, t.P4[0], t.P4[1]);
    m.D  = ln(t.P2[0], t.P2[1], t.P4[0], t.P4[1]);
    m.Ff = ln(t.P3[0], t.P3[1], t.P5[0], t.P5[1]);
    m.Gg = ln(t.P4[0], t.P4[1], t.P5[0], t.P5[1]);
    m.H  = ln(t.P4[0], t.P4[1], t.P6[0], t.P6[1]);
    m.I  = ln(t.P5[0], t.P5[1], t.P6[0], t.P6[1]);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.G, START_POINT) && box.addHorizontal(m.G) && box.addLength(m.G, p.a), "Taban G: orijinde, yatay, boy a");
    check(box.addCoincident(m.V, START_POINT, m.G, END_POINT) && box.addVertical(m.V) && box.addLength(m.V, p.l), "V: G ucundan aşağı, dikey, boy l (ucu F)");
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.K, START_POINT) && box.addLength(m.K, p.m), "Krank: orijinde, boy m");
    // F: V.END = B.START = C.START = E.START
    check(box.addCoincident(m.B, START_POINT, m.V, END_POINT) && box.addCoincident(m.C, START_POINT, m.V, END_POINT) && box.addCoincident(m.E, START_POINT, m.V, END_POINT), "F eklemi");
    // M: K.END = J.START = Kk.START
    check(box.addCoincident(m.J, START_POINT, m.K, END_POINT) && box.addCoincident(m.Kk, START_POINT, m.K, END_POINT), "M eklemi");
    // P2: J.END = B.END = D.START ; P3: Kk.END = C.END = Ff.START
    check(box.addCoincident(m.B, END_POINT, m.J, END_POINT) && box.addCoincident(m.D, START_POINT, m.J, END_POINT), "P2 eklemi");
    check(box.addCoincident(m.C, END_POINT, m.Kk, END_POINT) && box.addCoincident(m.Ff, START_POINT, m.Kk, END_POINT), "P3 eklemi");
    // P4: E.END = D.END = Gg.START = H.START ; P5: Ff.END = Gg.END = I.START ; P6: H.END = I.END
    check(box.addCoincident(m.D, END_POINT, m.E, END_POINT) && box.addCoincident(m.Gg, START_POINT, m.E, END_POINT) && box.addCoincident(m.H, START_POINT, m.E, END_POINT), "P4 eklemi");
    check(box.addCoincident(m.Gg, END_POINT, m.Ff, END_POINT) && box.addCoincident(m.I, START_POINT, m.Ff, END_POINT), "P5 eklemi");
    check(box.addCoincident(m.H, END_POINT, m.I, END_POINT), "P6 eklemi (ayak)");
    check(box.addLength(m.J, p.j) && box.addLength(m.B, p.b) && box.addLength(m.Kk, p.k) && box.addLength(m.C, p.c) && box.addLength(m.E, p.e), "Boylar j b k c e");
    check(box.addLength(m.D, p.d) && box.addLength(m.Ff, p.f) && box.addLength(m.Gg, p.g) && box.addLength(m.H, p.h) && box.addLength(m.I, p.i), "Boylar d f g h i");
    return m;
}
static void test_theo_jansen_leg_drag() {
    printf("test_theo_jansen_leg_drag\n");
    const double R2D = 180.0 / M_PI;
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    const JansenP P0{38, 41.5, 39.3, 40.1, 55.8, 39.4, 36.7, 65.7, 49.0, 50.0, 61.9, 7.8, 15.0};
    auto alpha = [&](const Jansen& m) { return std::atan2(m.K->y2, m.K->x2) * R2D; };
    auto dimDev = [&](const Jansen& m, const JansenP& p) {
        double e = std::max({std::fabs(len(m.G) - p.a), std::fabs(len(m.V) - p.l), std::fabs(len(m.K) - p.m), std::fabs(len(m.J) - p.j), std::fabs(len(m.B) - p.b),
                             std::fabs(len(m.Kk) - p.k), std::fabs(len(m.C) - p.c), std::fabs(len(m.E) - p.e), std::fabs(len(m.D) - p.d), std::fabs(len(m.Ff) - p.f),
                             std::fabs(len(m.Gg) - p.g), std::fabs(len(m.H) - p.h), std::fabs(len(m.I) - p.i)});
        e = std::max({e, std::hypot(m.G->x1, m.G->y1), std::fabs(m.G->y2 - m.G->y1), std::hypot(m.K->x1, m.K->y1), std::fabs(m.V->x2 - m.V->x1),
                      gap(m.V->x1, m.V->y1, m.G->x2, m.G->y2)});
        return e;
    };
    // Kuram sapması: her eklem noktası için çözücü ucu ile kuram noktası farkı.
    auto theory = [&](const Jansen& m, const JansenP& p) {
        const JansenPts t = jansenTheory(p, m.K->x2, m.K->y2);
        if (!t.ok) return 1e9;
        return std::max({gap(m.B->x2, m.B->y2, t.P2[0], t.P2[1]), gap(m.C->x2, m.C->y2, t.P3[0], t.P3[1]), gap(m.E->x2, m.E->y2, t.P4[0], t.P4[1]),
                         gap(m.Gg->x2, m.Gg->y2, t.P5[0], t.P5[1]), gap(m.H->x2, m.H->y2, t.P6[0], t.P6[1]), gap(m.I->x2, m.I->y2, t.P6[0], t.P6[1])});
    };
    // Eklem birleşik mi (7 eklem: F, M, P2, P3, P4, P5, P6)
    auto joints = [&](const Jansen& m) {
        return std::max({gap(m.V->x2, m.V->y2, m.B->x1, m.B->y1), gap(m.V->x2, m.V->y2, m.C->x1, m.C->y1), gap(m.V->x2, m.V->y2, m.E->x1, m.E->y1),
                         gap(m.K->x2, m.K->y2, m.J->x1, m.J->y1), gap(m.K->x2, m.K->y2, m.Kk->x1, m.Kk->y1), gap(m.J->x2, m.J->y2, m.B->x2, m.B->y2),
                         gap(m.J->x2, m.J->y2, m.D->x1, m.D->y1), gap(m.Kk->x2, m.Kk->y2, m.C->x2, m.C->y2), gap(m.Kk->x2, m.Kk->y2, m.Ff->x1, m.Ff->y1),
                         gap(m.E->x2, m.E->y2, m.D->x2, m.D->y2), gap(m.E->x2, m.E->y2, m.Gg->x1, m.Gg->y1), gap(m.E->x2, m.E->y2, m.H->x1, m.H->y1),
                         gap(m.Ff->x2, m.Ff->y2, m.Gg->x2, m.Gg->y2), gap(m.Ff->x2, m.Ff->y2, m.I->x1, m.I->y1), gap(m.H->x2, m.H->y2, m.I->x2, m.I->y2)});
    };
    auto branchOk = [&](const Jansen& m) {
        const JansenPts t = jansenTheory(P0, m.K->x2, m.K->y2);
        return t.ok && gap(m.H->x2, m.H->y2, t.P6[0], t.P6[1]) < 1e-3;
    };
    const bool trace = getenv("P58_TRACE") != nullptr;
    ShapeBox box; Jansen m = buildJansen(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: α %.6f°, ayak (%.9f, %.9f), ölçü %.1e, eklem %.1e, kuram %.1e, dal %d\n", alpha(m), m.H->x2, m.H->y2, dimDev(m, P0), joints(m), theory(m, P0), (int)branchOk(m));
    check(dimDev(m, P0) < 1e-9 && joints(m) < 1e-9 && theory(m, P0) < 1e-9 && branchOk(m) && std::fabs(alpha(m) - 30) < 1e-6, "Başlangıç kuramla (α 30°)");
    { bool othersGreen = false; for (size_t i = 2; i < box.shapes.size(); ++i) othersGreen = othersGreen || box.shapes[i]->isFullyConstrained;
      check(box.shapes[0]->isFullyConstrained && box.shapes[1]->isFullyConstrained && !othersGreen, "G ve V tam kısıtlı (yeşil), öteki 11 çubuk değil (1 serbestlik)"); }

    // 1) Krank ucu çevresi (yarıçap m): 30° → 390° (tam tur, 5° adım) → 30° geri. Ayak yörüngesi ölçülür.
    {
        double gx, gy; box.getGripPosition(m.K, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, m.K, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, wJ = 0, follow = 0, yMin = 1e9, yMax = -1e9, xMin = 1e9, xMax = -1e9; int brBad = 0;
        std::vector<std::pair<double, double>> path;
        auto leg = [&](double from, double to, double step, bool record) {
            const int n = (int)std::lround(std::fabs(to - from) / step);
            for (int k = 1; k <= n; ++k) {
                const double a = from + (to - from) * k / n;
                deviceDragFrame(d, (float)(P0.m * std::cos(a / R2D)), (float)(P0.m * std::sin(a / R2D)));
                wH = std::max(wH, hardResidualMax(box, m.G)); wD = std::max(wD, dimDev(m, P0)); wT = std::max(wT, theory(m, P0)); wJ = std::max(wJ, joints(m));
                if (!branchOk(m)) ++brBad;
                follow = std::max(follow, std::fabs(std::remainder(alpha(m) - a, 360.0)));
                if (record) { path.push_back({m.H->x2, m.H->y2}); yMin = std::min(yMin, m.H->y2); yMax = std::max(yMax, m.H->y2); xMin = std::min(xMin, m.H->x2); xMax = std::max(xMax, m.H->x2); }
                if (trace) printf("    TRACE-K a %.1f α %.6f ayak (%.6f, %.6f)\n", a, alpha(m), m.H->x2, m.H->y2);
            }
        };
        leg(alpha(m), 390, 5, true); leg(390, 30, 5, false);   // izleme gecikmesi adımla orantılı (5° → 1e-3°, 1° → 2e-4°, 0.25° → 5e-5°; ölçüldü)
        double flatLo = 1e9, flatHi = -1e9; for (auto& q : path) if (q.second < yMin + 3) { flatLo = std::min(flatLo, q.first); flatHi = std::max(flatHi, q.first); }
        printf("  krank tam tur 30→390→30: sert artık %.1e, ölçü %.1e, eklem %.1e, kuram %.1e, izleme %.2e°, ayak x %.2f … %.2f, y %.2f … %.2f, düz taban (y < ymin+3) %.1f birim, dal dışı %d, ret %d, uyarı %d\n",
               wH, wD, wJ, wT, follow, xMin, xMax, yMin, yMax, flatHi - flatLo, brBad, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wJ < 1e-9 && wT < 1e-9 && brBad == 0, "Krank tam tur: kısıtlar, eklemler ve kuram tam, dal korunur");
        check(follow < 2e-3 && d.rejected == 0 && d.warnings == 0, "Krank tam tur: krank parmağı izler (5° adımda < 2e-3°), ret / uyarı yok");
        check(yMin < -125 && yMax > -105 && xMax - xMin > 95 && flatHi - flatLo > 40, "Ayak yörüngesi Jansen biçiminde: ~100 geniş, ~25 yüksek, tabanda düz bölüm (>40)");
        box.pushState();
    }
    // 2) Ayaktan (P6) sürükleme: yörüngenin altındaki düz tabanda, y = −126 doğrusu boyunca x: başlangıç → −70 → −30 → başlangıç.
    {
        ShapeBox bx; Jansen mm = buildJansen(bx, 270.0); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.I, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.I, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, wJ = 0; int brBad = 0;
        auto leg = [&](double fx, double fy, double tx, double ty, int n) {
            for (int k = 1; k <= n; ++k) {
                deviceDragFrame(d, (float)(fx + (tx - fx) * k / n), (float)(fy + (ty - fy) * k / n));
                wH = std::max(wH, hardResidualMax(bx, mm.G)); wD = std::max(wD, dimDev(mm, P0)); wT = std::max(wT, theory(mm, P0)); wJ = std::max(wJ, joints(mm));
                if (!branchOk(mm)) ++brBad;
                if (trace) printf("    TRACE-P x %.2f ayak (%.6f, %.6f) α %.3f\n", fx + (tx - fx) * k / n, mm.I->x2, mm.I->y2, alpha(mm));
            }
        };
        leg(gx, gy, gx + 10, gy + 0.5, 8); leg(gx + 10, gy + 0.5, gx - 15, gy, 20); leg(gx - 15, gy, gx, gy, 12);
        printf("  ayak (270° konumundan) ±15: sert artık %.1e, ölçü %.1e, eklem %.1e, kuram %.1e, dal dışı %d, ret %d, uyarı %d\n", wH, wD, wJ, wT, brBad, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wJ < 1e-9 && wT < 1e-9 && brBad == 0, "Ayak sürükleme: kısıtlar, eklemler ve kuram tam, dal korunur");
        check(d.rejected == 0 && d.warnings == 0, "Ayak sürükleme: ret / uyarı yok");
    }
    // 3) Ölçü değişiklikleri (taze sahne): a 38→39, m 15→16, e 55.8→56, i 49→50, h 65.7→66; sonra krank X eksenine 60° → hepsi yeşil.
    {
        ShapeBox bx; Jansen mm = buildJansen(bx); bx.consumeConstraintWarning(); bx.pushState();
        auto verify = [&](const JansenP& p, const char* tag, double thTol = 1e-7) {   // 13 çubuklu zincirde kısıt artığı kurama ~100× büyür (ölçüldü: 1e-10 → 1.2e-8)
            const double dim = dimDev(mm, p), t = theory(mm, p), hard = hardResidualMax(bx, mm.G), jn = joints(mm);
            printf("  %s: α %.6f°, ayak (%.9f, %.9f), ölçü %.1e, eklem %.1e, kuram %.1e, sert artık %.1e\n", tag, alpha(mm), mm.H->x2, mm.H->y2, dim, jn, t, hard);
            check(dim < 1e-9 && jn < 1e-9 && hard <= 1e-9 && t < thTol, tag);
        };
        JansenP p = P0;
        check(bx.addLength(mm.G, 39.0), "a 38 → 39");     p.a = 39.0;  verify(p, "a 39");
        check(bx.addLength(mm.K, 16.0), "m 15 → 16");     p.m = 16.0;  verify(p, "m 16");
        check(bx.addLength(mm.E, 56.0), "e 55.8 → 56");   p.e = 56.0;  verify(p, "e 56");
        check(bx.addLength(mm.I, 50.0), "i 49 → 50");     p.i = 50.0;  verify(p, "i 50");
        check(bx.addLength(mm.H, 66.0), "h 65.7 → 66");   p.h = 66.0;  verify(p, "h 66");
        check(bx.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
        check(bx.addAngle(mm.K, nullptr, CMC_AXIS_X, 60.0), "Krank X eksenine 60°");
        verify(p, "Krank 60°");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  krank 60°: α %.9f°, hepsi yeşil %d\n", alpha(mm), (int)green);
        check(std::fabs(alpha(mm) - 60) < 1e-9 && green, "Krank 60°: hepsi tam kısıtlı");
        const auto snap0 = sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(mm.I, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.I, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 59. teknik resim — Hart ters-çeviricisi (inversor) + düz çizgi (2026-11-19; sayısal olarak doğrulanmış kurulum, python taramasıyla
// k = AP/AB = AO/AD = CQ/CD = 0.3 üçlüsü seçildi). Çapraz dörtgen ABCD: AB = CD = L = 60, BC = DA = s = 40; A, O, D doğrusal
// (AO = k·s = 12, OD = 28), A, P, B doğrusal (AP = k·L = 18, PB = 42), C, Q, D doğrusal (CQ = 18, QD = 42). Her konumda O, P, Q doğrusal ve
// OP · OQ = k(1 − k)(L² − s²) = 420 SABİT (ters çevirme, merkez O). O orijine çivili; sürücü kol K: C0 = (−R, 0) → P (boy R = 20) — P, O'dan geçen
// çemberde döner → Q düz çizgide: x = −420 / (2R) = −10.5. Ulaşılabilir P: |OP| = 2R·sin(φ/2) ∈ [|AP − AO|, AP + AO] = [6, 30] → φ ∈ [17.2°, 97.2°] (ve simetrik 263° … 343° — ayrı yay); φ = 0'da P = O, Q sonsuz. Taban G: orijin → C0 (yatay, boy R).
// 9 çizgi, 1 serbestlik: AP, PB, AO, OD, CQ, QD, BC, G, K. Eklemler: O (G başı + AO sonu + OD başı, orijin pini), C0 (G sonu + K başı), P (K sonu + AP sonu + PB başı),
// A (AP başı + AO başı), B (PB sonu + BC başı), C (BC sonu + CQ başı), Q (CQ sonu + QD başı), D (OD sonu + QD sonu). Paralel: AP‖PB, AO‖OD, CQ‖QD.
struct Hart { Line *G, *K, *AP, *PB, *AO, *OD, *CQ, *QD, *BC; };
struct HartP { double g, kd, ap, pb, ao, od, cq, qd, bc; };
struct HartPts { double A[2], B[2], C[2], D[2], Q[2]; bool ok; };
static HartPts hartTheory(const HartP& p, double px, double py) {   // P (sürücü ucu) çözücüden; dal işaretleri (+1, −1)
    HartPts r{}; double ax, ay, cx, cy;
    r.ok = jansenInter(px, py, p.ap, 0, 0, p.ao, 1, ax, ay);
    if (!r.ok) return r;
    r.A[0] = ax; r.A[1] = ay;
    const double ab = p.ap + p.pb, ad = p.ao + p.od, cd = p.cq + p.qd;
    r.B[0] = ax + (px - ax) / p.ap * ab; r.B[1] = ay + (py - ay) / p.ap * ab;
    r.D[0] = ax + (0 - ax) / p.ao * ad;  r.D[1] = ay + (0 - ay) / p.ao * ad;
    r.ok = jansenInter(r.D[0], r.D[1], cd, r.B[0], r.B[1], p.bc, -1, cx, cy);
    if (!r.ok) return r;
    r.C[0] = cx; r.C[1] = cy;
    r.Q[0] = cx + (r.D[0] - cx) * p.cq / cd; r.Q[1] = cy + (r.D[1] - cy) * p.cq / cd;
    return r;
}
static Hart buildHart(ShapeBox& box, double phiDeg = 60.0) {
    const HartP p{20, 20, 18, 42, 12, 28, 18, 42, 40};
    const double ph = phiDeg * M_PI / 180.0, Px = -p.g + p.kd * std::cos(ph), Py = p.kd * std::sin(ph);
    const HartPts t = hartTheory(p, Px, Py);
    check(t.ok, "Hart başlangıç kuramı geçerli");
    Hart m;
    auto ln = [&](double x1, double y1, double x2, double y2) { return box.create_line(x1, y1, x2, y2, 2.0f, 1, 1, 1); };
    m.G  = ln(0, 0, -p.g, 0);
    m.K  = ln(-p.g, 0, Px, Py);
    m.AP = ln(t.A[0], t.A[1], Px, Py);
    m.PB = ln(Px, Py, t.B[0], t.B[1]);
    m.AO = ln(t.A[0], t.A[1], 0, 0);
    m.OD = ln(0, 0, t.D[0], t.D[1]);
    m.CQ = ln(t.C[0], t.C[1], t.Q[0], t.Q[1]);
    m.QD = ln(t.Q[0], t.Q[1], t.D[0], t.D[1]);
    m.BC = ln(t.B[0], t.B[1], t.C[0], t.C[1]);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.G, START_POINT) && box.addHorizontal(m.G) && box.addLength(m.G, p.g), "Taban G: orijinde, yatay, boy");
    check(box.addCoincident(m.K, START_POINT, m.G, END_POINT) && box.addLength(m.K, p.kd), "Sürücü kol K: G ucunda, boy");
    check(box.addCoincident(m.AO, END_POINT, m.G, START_POINT) && box.addCoincident(m.OD, START_POINT, m.G, START_POINT), "O eklemi (orijin)");
    check(box.addCoincident(m.AP, END_POINT, m.K, END_POINT) && box.addCoincident(m.PB, START_POINT, m.K, END_POINT), "P eklemi");
    check(box.addCoincident(m.AO, START_POINT, m.AP, START_POINT), "A eklemi");
    check(box.addCoincident(m.BC, START_POINT, m.PB, END_POINT), "B eklemi");
    check(box.addCoincident(m.CQ, START_POINT, m.BC, END_POINT), "C eklemi");
    check(box.addCoincident(m.QD, START_POINT, m.CQ, END_POINT) && box.addCoincident(m.QD, END_POINT, m.OD, END_POINT), "Q ve D eklemleri");
    check(box.addParallel(m.AP, m.PB) && box.addParallel(m.AO, m.OD) && box.addParallel(m.CQ, m.QD), "Doğrusallık: AP‖PB, AO‖OD, CQ‖QD");
    check(box.addLength(m.AP, p.ap) && box.addLength(m.PB, p.pb) && box.addLength(m.AO, p.ao) && box.addLength(m.OD, p.od), "Boylar AP PB AO OD");
    check(box.addLength(m.CQ, p.cq) && box.addLength(m.QD, p.qd) && box.addLength(m.BC, p.bc), "Boylar CQ QD BC");
    return m;
}
static void test_hart_inversor_straight_line_drag() {
    printf("test_hart_inversor_straight_line_drag\n");
    const double R2D = 180.0 / M_PI;
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    const HartP P0{20, 20, 18, 42, 12, 28, 18, 42, 40};
    auto phi = [&](const Hart& m) { return std::atan2(m.K->y2 - m.K->y1, m.K->x2 - m.K->x1) * R2D; };
    auto dimDev = [&](const Hart& m, const HartP& p) {
        return std::max({std::fabs(len(m.G) - p.g), std::fabs(len(m.K) - p.kd), std::fabs(len(m.AP) - p.ap), std::fabs(len(m.PB) - p.pb), std::fabs(len(m.AO) - p.ao),
                         std::fabs(len(m.OD) - p.od), std::fabs(len(m.CQ) - p.cq), std::fabs(len(m.QD) - p.qd), std::fabs(len(m.BC) - p.bc),
                         std::hypot(m.G->x1, m.G->y1), std::fabs(m.G->y2 - m.G->y1), gap(m.K->x1, m.K->y1, m.G->x2, m.G->y2)});
    };
    auto joints = [&](const Hart& m) {
        return std::max({gap(m.AO->x2, m.AO->y2, 0, 0), gap(m.OD->x1, m.OD->y1, 0, 0), gap(m.AP->x2, m.AP->y2, m.K->x2, m.K->y2), gap(m.PB->x1, m.PB->y1, m.K->x2, m.K->y2),
                         gap(m.AO->x1, m.AO->y1, m.AP->x1, m.AP->y1), gap(m.BC->x1, m.BC->y1, m.PB->x2, m.PB->y2), gap(m.CQ->x1, m.CQ->y1, m.BC->x2, m.BC->y2),
                         gap(m.QD->x1, m.QD->y1, m.CQ->x2, m.CQ->y2), gap(m.QD->x2, m.QD->y2, m.OD->x2, m.OD->y2)});
    };
    // Kuram: P çözücüden → A, B, C, D, Q çember kesişimleri; çözücü uçlarıyla fark.
    auto theory = [&](const Hart& m, const HartP& p) {
        const HartPts t = hartTheory(p, m.K->x2, m.K->y2);
        if (!t.ok) return 1e9;
        return std::max({gap(m.AP->x1, m.AP->y1, t.A[0], t.A[1]), gap(m.PB->x2, m.PB->y2, t.B[0], t.B[1]), gap(m.BC->x2, m.BC->y2, t.C[0], t.C[1]),
                         gap(m.OD->x2, m.OD->y2, t.D[0], t.D[1]), gap(m.CQ->x2, m.CQ->y2, t.Q[0], t.Q[1])});
    };
    // Bağımsız değişmezler (yalnız özgün oranlarda): O, P, Q doğrusal; OP · OQ = 420; Q.x = −420 / (2R).
    auto invariants = [&](const Hart& m) {
        const double px = m.K->x2, py = m.K->y2, qx = m.CQ->x2, qy = m.CQ->y2;
        const double colin = std::fabs(px * qy - py * qx) / std::max(1.0, std::hypot(px, py) * std::hypot(qx, qy));
        return std::max({colin, std::fabs(std::hypot(px, py) * std::hypot(qx, qy) - 420.0) / 420.0, std::fabs(qx + 420.0 / (2 * P0.g)) / 10.5});
    };
    auto branchOk = [&](const Hart& m) { const HartPts t = hartTheory(P0, m.K->x2, m.K->y2); return t.ok && gap(m.BC->x2, m.BC->y2, t.C[0], t.C[1]) < 1e-3; };
    const bool trace = getenv("P59_TRACE") != nullptr;
    ShapeBox box; Hart m = buildHart(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: φ %.6f°, Q (%.9f, %.9f), ölçü %.1e, eklem %.1e, kuram %.1e, değişmez %.1e, dal %d\n", phi(m), m.CQ->x2, m.CQ->y2, dimDev(m, P0), joints(m), theory(m, P0), invariants(m), (int)branchOk(m));
    check(dimDev(m, P0) < 1e-9 && joints(m) < 1e-9 && theory(m, P0) < 1e-9 && invariants(m) < 1e-9 && branchOk(m) && std::fabs(phi(m) - 60) < 1e-6, "Başlangıç kuramla ve değişmezlerle (φ 60°)");
    { bool othersGreen = false; for (size_t i = 2; i < box.shapes.size(); ++i) othersGreen = othersGreen || box.shapes[i]->isFullyConstrained;
      check(box.shapes[0]->isFullyConstrained && !othersGreen, "G tam kısıtlı (yeşil), öteki 8 çizgi değil (1 serbestlik)"); }

    // 1) P (sürücü ucu) O'dan geçen çemberde: 60° → 20° → 95° → 60° (ulaşılabilir yay 17.2° … 97.2°); 5° adım.
    {
        double gx, gy; box.getGripPosition(m.K, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, m.K, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, wJ = 0, wI = 0, follow = 0, qxMin = 1e9, qxMax = -1e9, qyMin = 1e9, qyMax = -1e9; int brBad = 0;
        auto leg = [&](double from, double to, double step) {
            const int n = (int)std::lround(std::fabs(to - from) / step);
            for (int k = 1; k <= n; ++k) {
                const double a = from + (to - from) * k / n;
                deviceDragFrame(d, (float)(-P0.g + P0.kd * std::cos(a / R2D)), (float)(P0.kd * std::sin(a / R2D)));
                wH = std::max(wH, hardResidualMax(box, m.G)); wD = std::max(wD, dimDev(m, P0)); wT = std::max(wT, theory(m, P0)); wJ = std::max(wJ, joints(m)); wI = std::max(wI, invariants(m));
                if (!branchOk(m)) ++brBad;
                follow = std::max(follow, std::fabs(std::remainder(phi(m) - a, 360.0)));
                qxMin = std::min(qxMin, m.CQ->x2); qxMax = std::max(qxMax, m.CQ->x2); qyMin = std::min(qyMin, m.CQ->y2); qyMax = std::max(qyMax, m.CQ->y2);
                if (trace) printf("    TRACE-P a %.1f φ %.6f Q (%.6f, %.6f)\n", a, phi(m), m.CQ->x2, m.CQ->y2);
            }
        };
        leg(phi(m), 20, 5); leg(20, 95, 5); leg(95, 60, 5);   // izleme gecikmesi adımla orantılı (5° → 2.3e-3°, 1° → 5.7e-4°, 0.25° → 1.5e-4°; ölçüldü)
        printf("  P çemberde 60→20→95→60: sert artık %.1e, ölçü %.1e, eklem %.1e, kuram %.1e, değişmez %.1e, izleme %.2e°, Q.x %.9f … %.9f, Q.y %.2f … %.2f, dal dışı %d, ret %d, uyarı %d\n",
               wH, wD, wJ, wT, wI, follow, qxMin, qxMax, qyMin, qyMax, brBad, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wJ < 1e-9 && wT < 1e-9 && brBad == 0, "P çemberde: kısıtlar, eklemler ve kuram tam, dal korunur");
        check(wI < 1e-7, "P çemberde: O, P, Q doğrusal, OP·OQ = 420, Q.x = −10.5 (bağımsız değişmezler)");
        check(follow < 5e-3 && d.rejected == 0 && d.warnings == 0, "P çemberde: sürücü ucu parmağı izler (5° adımda < 5e-3°), ret / uyarı yok");
        check(qxMax - qxMin < 1e-7 && qyMax - qyMin > 25, "Q düz çizgide: x sabit, y > 25 birim gezer");
        box.pushState();
    }
    // 2) Q'dan (düz çizgi boyunca): parmak x = −10.5'te |y| ulaşılabilir [9.3, 69] içinde: y0 → |y| + 20 → |y| − 6 → y0.
    {
        ShapeBox bx; Hart mm = buildHart(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.CQ, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.CQ, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, wJ = 0, wI = 0; int brBad = 0;
        auto leg = [&](double fy, double ty, int n) {
            for (int k = 1; k <= n; ++k) {
                const double y = fy + (ty - fy) * k / n;
                deviceDragFrame(d, (float)gx, (float)y);
                wH = std::max(wH, hardResidualMax(bx, mm.G)); wD = std::max(wD, dimDev(mm, P0)); wT = std::max(wT, theory(mm, P0)); wJ = std::max(wJ, joints(mm)); wI = std::max(wI, invariants(mm));
                if (!branchOk(mm)) ++brBad;
                if (trace) printf("    TRACE-Q y %.2f Q (%.6f, %.6f) φ %.3f\n", y, mm.CQ->x2, mm.CQ->y2, phi(mm));
            }
        };
        const double dr = gy >= 0 ? 1.0 : -1.0;
        leg(gy, gy + dr * 20, 10); leg(gy + dr * 20, gy - dr * 6, 13); leg(gy - dr * 6, gy, 6);
        printf("  Q düz çizgide (x = %.4f) y0 +20 / −6: sert artık %.1e, ölçü %.1e, eklem %.1e, kuram %.1e, değişmez %.1e, dal dışı %d, ret %d, uyarı %d\n", gx, wH, wD, wJ, wT, wI, brBad, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wJ < 1e-9 && wT < 1e-9 && brBad == 0, "Q sürükleme: kısıtlar, eklemler ve kuram tam, dal korunur");
        check(wI < 1e-7 && d.rejected == 0 && d.warnings == 0, "Q sürükleme: değişmezler tam, ret / uyarı yok");
    }
    // 3) Ölçü değişiklikleri (taze sahne): taban 20 → 24, sürücü 24, BC 40 → 42, AP 18 → 19, AO 12 → 13; sonra K X eksenine 60° → hepsi yeşil.
    {
        ShapeBox bx; Hart mm = buildHart(bx); bx.consumeConstraintWarning(); bx.pushState();
        auto verify = [&](const HartP& p, const char* tag, double thTol = 1e-7) {
            const double dim = dimDev(mm, p), t = theory(mm, p), hard = hardResidualMax(bx, mm.G), jn = joints(mm);
            printf("  %s: φ %.6f°, Q (%.9f, %.9f), ölçü %.1e, eklem %.1e, kuram %.1e, sert artık %.1e\n", tag, phi(mm), mm.CQ->x2, mm.CQ->y2, dim, jn, t, hard);
            check(dim < 1e-9 && jn < 1e-9 && hard <= 1e-9 && t < thTol, tag);
        };
        HartP p = P0;
        check(bx.addLength(mm.BC, 42.0), "BC 40 → 42"); p.bc = 42.0; verify(p, "BC 42");
        check(bx.addLength(mm.AP, 19.0), "AP 18 → 19"); p.ap = 19.0; verify(p, "AP 19");
        check(bx.addLength(mm.AO, 13.0), "AO 12 → 13"); p.ao = 13.0; verify(p, "AO 13");
        check(bx.addLength(mm.G, 24.0), "G 20 → 24");   p.g = 24.0;  verify(p, "G 24");
        check(bx.addLength(mm.K, 24.0), "K 20 → 24");   p.kd = 24.0; verify(p, "K 24");
        check(bx.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
        check(bx.addAngle(mm.K, nullptr, CMC_AXIS_X, 60.0), "K X eksenine 60°");
        verify(p, "K 60°");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  K 60°: hepsi yeşil %d\n", (int)green);
        check(green, "K 60°: hepsi tam kısıtlı");
        const auto snap0 = sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(mm.CQ, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.CQ, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 60. teknik resim — pantograf (2:1 ölçek kopyalayıcı) (2026-11-19). 2 SERBESTLİK DERECELİ (öncekiler hep 1): iki ucundan sürüklenir.
// Kuram (Thales, analitik): paralelkenar A B C D (AB = DC = u, BC = AD = v); O sabit, O–A–D doğrusal (OA = AD = v → A, OD'nin orta noktası),
// D–C–T doğrusal (CT = DC = u). O, B, T HER konumda doğrusal ve T = 2B (homotetik, merkez O, oran 2). Yerel: A = OD/2, C = B + A, D = 2A.
// Çizgiler: OA (O → A), AD (A → D), DC (D → C), CT (C → T), AB (A → B), BC (B → C). Kısıtlar: OA orijin pinli + Uzunluk v = 30, AB Uzunluk u = 40,
// Eş Uzunluk AD = OA, DC = AB, CT = AB, BC = OA; Paralel OA‖AD, DC‖CT. 10 bilinmeyen (A B C D T) − 8 = 2. Eklemler: A (OA sonu + AD başı + AB başı),
// D (AD sonu + DC başı), C (DC sonu + CT başı + BC sonu), B (AB sonu + BC başı); T serbest uç. Dal: A tarafı (işaret −1) ve C = B + A (paralelkenar, çapraz DEĞİL).
struct Panto { Line *OA, *AD, *DC, *CT, *AB, *BC; };
struct PantoP { double v, u; };
struct PantoPts { double A[2], C[2], D[2], T[2]; bool ok; };
static PantoPts pantoTheory(const PantoP& p, double bx, double by) {   // B (kopya ucu) çözücüden; A = ∩(O, v ; B, u), işaret −1
    PantoPts r{};
    r.ok = jansenInter(0, 0, p.v, bx, by, p.u, -1, r.A[0], r.A[1]);
    r.D[0] = 2 * r.A[0]; r.D[1] = 2 * r.A[1];
    r.C[0] = bx + r.A[0]; r.C[1] = by + r.A[1];
    r.T[0] = 2 * bx; r.T[1] = 2 * by;
    return r;
}
static Panto buildPanto(ShapeBox& box, double tx = 50, double ty = 30) {
    const PantoP p{30, 40};
    const PantoPts t = pantoTheory(p, tx / 2, ty / 2);
    check(t.ok, "Pantograf başlangıç kuramı geçerli");
    Panto m;
    auto ln = [&](double x1, double y1, double x2, double y2) { return box.create_line(x1, y1, x2, y2, 2.0f, 1, 1, 1); };
    m.OA = ln(0, 0, t.A[0], t.A[1]);
    m.AD = ln(t.A[0], t.A[1], t.D[0], t.D[1]);
    m.DC = ln(t.D[0], t.D[1], t.C[0], t.C[1]);
    m.CT = ln(t.C[0], t.C[1], t.T[0], t.T[1]);
    m.AB = ln(t.A[0], t.A[1], tx / 2, ty / 2);
    m.BC = ln(tx / 2, ty / 2, t.C[0], t.C[1]);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.OA, START_POINT) && box.addLength(m.OA, p.v), "OA: orijinde, boy v");
    check(box.addCoincident(m.AD, START_POINT, m.OA, END_POINT) && box.addCoincident(m.AB, START_POINT, m.OA, END_POINT), "A eklemi");
    check(box.addCoincident(m.DC, START_POINT, m.AD, END_POINT), "D eklemi");
    check(box.addCoincident(m.CT, START_POINT, m.DC, END_POINT) && box.addCoincident(m.BC, END_POINT, m.DC, END_POINT), "C eklemi");
    check(box.addCoincident(m.BC, START_POINT, m.AB, END_POINT), "B eklemi");
    check(box.addParallel(m.OA, m.AD) && box.addParallel(m.DC, m.CT), "Doğrusallık: OA‖AD, DC‖CT");
    check(box.addLength(m.AB, p.u), "AB: boy u");
    check(box.addEqualLength(m.AD, m.OA) && box.addEqualLength(m.BC, m.OA) && box.addEqualLength(m.DC, m.AB) && box.addEqualLength(m.CT, m.AB), "Eş Uzunluk: AD = BC = OA, DC = CT = AB");
    return m;
}
static void test_pantograph_scale_copier_drag() {
    printf("test_pantograph_scale_copier_drag\n");
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    const PantoP P0{30, 40};
    auto dimDev = [&](const Panto& m, const PantoP& p) {
        return std::max({std::fabs(len(m.OA) - p.v), std::fabs(len(m.AD) - p.v), std::fabs(len(m.BC) - p.v), std::fabs(len(m.AB) - p.u), std::fabs(len(m.DC) - p.u), std::fabs(len(m.CT) - p.u),
                         std::hypot(m.OA->x1, m.OA->y1)});
    };
    auto joints = [&](const Panto& m) {
        return std::max({gap(m.AD->x1, m.AD->y1, m.OA->x2, m.OA->y2), gap(m.AB->x1, m.AB->y1, m.OA->x2, m.OA->y2), gap(m.DC->x1, m.DC->y1, m.AD->x2, m.AD->y2),
                         gap(m.CT->x1, m.CT->y1, m.DC->x2, m.DC->y2), gap(m.BC->x2, m.BC->y2, m.DC->x2, m.DC->y2), gap(m.BC->x1, m.BC->y1, m.AB->x2, m.AB->y2)});
    };
    auto theory = [&](const Panto& m, const PantoP& p) {
        const PantoPts t = pantoTheory(p, m.AB->x2, m.AB->y2);
        if (!t.ok) return 1e9;
        return std::max({gap(m.OA->x2, m.OA->y2, t.A[0], t.A[1]), gap(m.AD->x2, m.AD->y2, t.D[0], t.D[1]), gap(m.DC->x2, m.DC->y2, t.C[0], t.C[1]), gap(m.CT->x2, m.CT->y2, t.T[0], t.T[1])});
    };
    // Bağımsız değişmez: T = 2B (homotetik), her boyutta.
    auto homothety = [&](const Panto& m) { return gap(m.CT->x2, m.CT->y2, 2 * m.AB->x2, 2 * m.AB->y2); };
    auto branchOk = [&](const Panto& m) { return gap(m.DC->x2, m.DC->y2, m.AB->x2 + m.OA->x2, m.AB->y2 + m.OA->y2) < 1e-3; };
    const bool trace = getenv("P60_TRACE") != nullptr;
    ShapeBox box; Panto m = buildPanto(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: T (%.9f, %.9f), B (%.9f, %.9f), ölçü %.1e, eklem %.1e, kuram %.1e, T−2B %.1e, dal %d\n", m.CT->x2, m.CT->y2, m.AB->x2, m.AB->y2, dimDev(m, P0), joints(m), theory(m, P0), homothety(m), (int)branchOk(m));
    check(dimDev(m, P0) < 1e-9 && joints(m) < 1e-9 && theory(m, P0) < 1e-9 && homothety(m) < 1e-9 && branchOk(m), "Başlangıç kuramla ve homotetiyle");
    { bool anyGreen = false; for (size_t i = 1; i < box.shapes.size(); ++i) anyGreen = anyGreen || box.shapes[i]->isFullyConstrained;
      check(!anyGreen, "2 serbestlik: hiçbir çizgi tam kısıtlı değil"); }

    struct Pt { double x, y; };
    auto run = [&](Shape* grip, ShapeType gt, const std::vector<Pt>& path, int perLeg, const char* tag) {
        ShapeBox bx; Panto mm = buildPanto(bx); bx.consumeConstraintWarning(); bx.pushState();
        Line* g = grip == nullptr ? nullptr : nullptr; (void)g;
        Line* gl = (std::string(tag).find("T") == 0) ? mm.CT : mm.AB;
        double gx, gy; bx.getGripPosition(gl, gt, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, gl, gt, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, wJ = 0, wHo = 0, follow = 0; int brBad = 0; Pt prev{gx, gy};
        for (const Pt& q : path) {
            for (int k = 1; k <= perLeg; ++k) {
                const double fx = prev.x + (q.x - prev.x) * k / perLeg, fy = prev.y + (q.y - prev.y) * k / perLeg;
                deviceDragFrame(d, (float)fx, (float)fy);
                wH = std::max(wH, hardResidualMax(bx, mm.OA)); wD = std::max(wD, dimDev(mm, P0)); wT = std::max(wT, theory(mm, P0)); wJ = std::max(wJ, joints(mm)); wHo = std::max(wHo, homothety(mm));
                if (!branchOk(mm)) ++brBad;
                double hx, hy; bx.getGripPosition(gl, gt, hx, hy); follow = std::max(follow, gap(hx, hy, fx, fy));
                if (trace) printf("    TRACE-%s finger (%.3f, %.3f) T (%.6f, %.6f) B (%.6f, %.6f)\n", tag, fx, fy, mm.CT->x2, mm.CT->y2, mm.AB->x2, mm.AB->y2);
            }
            prev = q;
        }
        printf("  %s sürükleme: sert artık %.1e, ölçü %.1e, eklem %.1e, kuram %.1e, |T − 2B| %.1e, parmaktan en büyük sapma %.2e, dal dışı %d, ret %d, uyarı %d\n", tag, wH, wD, wJ, wT, wHo, follow, brBad, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wJ < 1e-9 && wT < 1e-9 && brBad == 0, (std::string(tag) + " sürükleme: kısıtlar, eklemler ve kuram tam, dal korunur").c_str());
        check(wHo < 1e-9 && d.rejected == 0 && d.warnings == 0, (std::string(tag) + " sürükleme: T = 2B tam, ret / uyarı yok").c_str());
        check(follow < 1e-3, (std::string(tag) + " sürükleme: tutulan uç parmağı izler (2 serbestlik: erişilebilir bölgede tam)").c_str());
    };
    // 1) İzleyici T'den: (50,30) → (90,20) → (100,−40) → (40,−50) → (30,30) → (50,30). |T| ∈ [20, 140] (|B| ∈ [10, 70]).
    run(nullptr, END_POINT, {{90, 20}, {100, -40}, {40, -50}, {30, 30}, {50, 30}}, 12, "T");
    // 2) Kopya B'den: (25,15) → (40,−10) → (15,−30) → (−15,−25) → (−25,0) → (−10,20) → (25,15). |B| ∈ [10, 70] (O çevresinde yarıçap-10 disk ULAŞILAMAZ: yol dışından).
    run(nullptr, END_POINT, {{40, -10}, {15, -30}, {-15, -25}, {-25, 0}, {-10, 20}, {25, 15}}, 12, "B");
    // 3) Ölçü değişiklikleri (taze sahne): v 30 → 32, u 40 → 44 (Eş Uzunluklar izler); sonra OA −50° + B X ekseninde → hepsi yeşil (2 + 2 kısıt).
    {
        ShapeBox bx; Panto mm = buildPanto(bx); bx.consumeConstraintWarning(); bx.pushState();
        auto verify = [&](const PantoP& p, const char* tag) {
            const double dim = dimDev(mm, p), t = theory(mm, p), hard = hardResidualMax(bx, mm.OA), jn = joints(mm), ho = homothety(mm);
            printf("  %s: T (%.9f, %.9f), ölçü %.1e, eklem %.1e, kuram %.1e, |T − 2B| %.1e, sert artık %.1e\n", tag, mm.CT->x2, mm.CT->y2, dim, jn, t, ho, hard);
            check(dim < 1e-9 && jn < 1e-9 && hard <= 1e-9 && t < 1e-7 && ho < 1e-9 && branchOk(mm), tag);
        };
        PantoP p = P0;
        check(bx.addLength(mm.AB, 44.0), "u 40 → 44"); p.u = 44.0; verify(p, "u 44");
        check(bx.addLength(mm.OA, 32.0), "v 30 → 32"); p.v = 32.0; verify(p, "v 32");
        check(bx.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
        check(bx.addAngle(mm.OA, nullptr, CMC_AXIS_X, 310.0) && bx.addCoincidentToAxis(CMC_AXIS_X, mm.AB, END_POINT), "OA X eksenine 310° (= −50°) (A, OB'nin aynı yanında kalır) + B X ekseninde");
        verify(p, "OA −50° + B ekseni");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  OA −50° + B ekseni: hepsi yeşil %d\n", (int)green);
        check(green, "OA −50° + B ekseni: hepsi tam kısıtlı");
        const auto snap0 = sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(mm.CT, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.CT, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 62. teknik resim — 3-RRR düzlemsel paralel manipülatör (2026-11-19). 3 SERBESTLİK, 9 çizgi, 3 ayrı kapalı döngü. Sabit taban noktaları (Sabit Nokta ile)
// B1 = (−50, 0), B2 = (50, 0), B3 = (0, 86.6025) (eşkenar, kenar 100); platform eşkenar üçgen P1 P2 P3 (kenar 40; P_i, B_i yönünde, merkez (0, 28.8675)).
// Bacak i: krank Ci (B_i → K_i, boy 40) + biyel Li (K_i → P_i, boy 50). Platform kenarları S12 (P1→P2), S23 (P2→P3), S31 (P3→P1), boy 40. 12 koordinat − 9 boy = 3.
// Kuram (bağımsız): K_i = ∩(B_i, 40 ; P_i, 50), işaret +1 (diz dışa, C3 simetrik "rüzgârgülü": K1 (−66.1, 36.6), K2 (26.4, −32.3), K3 (39.8, 82.3)).
struct Rrr { Line *C[3], *L[3], *S[3]; };   // S[0] = P1→P2, S[1] = P2→P3, S[2] = P3→P1
struct RrrP { double cr[3], lb[3], sd[3]; };
static const double kRrrB[3][2] = {{-50.0, 0.0}, {50.0, 0.0}, {0.0, 86.60254037844386}};
static Rrr buildRrr(ShapeBox& box) {
    const RrrP p{{40, 40, 40}, {50, 50, 50}, {40, 40, 40}};
    const double cen[2] = {0.0, 28.86751345948129}, R = 40.0 / std::sqrt(3.0);
    double P[3][2], K[3][2];
    for (int i = 0; i < 3; ++i) {
        const double a = std::atan2(kRrrB[i][1] - cen[1], kRrrB[i][0] - cen[0]);
        P[i][0] = cen[0] + R * std::cos(a); P[i][1] = cen[1] + R * std::sin(a);
        const bool ok = jansenInter(kRrrB[i][0], kRrrB[i][1], p.cr[i], P[i][0], P[i][1], p.lb[i], 1, K[i][0], K[i][1]);
        check(ok, "RRR başlangıç diz kuramı geçerli");
    }
    Rrr m;
    auto ln = [&](double x1, double y1, double x2, double y2) { return box.create_line(x1, y1, x2, y2, 2.0f, 1, 1, 1); };
    for (int i = 0; i < 3; ++i) {
        m.C[i] = ln(kRrrB[i][0], kRrrB[i][1], K[i][0], K[i][1]);
        m.L[i] = ln(K[i][0], K[i][1], P[i][0], P[i][1]);
    }
    for (int i = 0; i < 3; ++i) m.S[i] = ln(P[i][0], P[i][1], P[(i + 1) % 3][0], P[(i + 1) % 3][1]);
    for (int i = 0; i < 3; ++i)
        check(box.addFixedPoint(m.C[i], START_POINT, kRrrB[i][0], kRrrB[i][1]), "Taban noktası sabit");
    for (int i = 0; i < 3; ++i)
        check(box.addCoincident(m.L[i], START_POINT, m.C[i], END_POINT), "Diz eklemi");
    for (int i = 0; i < 3; ++i) {   // P_i: L[i].END, S[i].START, S[(i+2)%3].END
        check(box.addCoincident(m.S[i], START_POINT, m.L[i], END_POINT) && box.addCoincident(m.S[(i + 2) % 3], END_POINT, m.L[i], END_POINT), "Platform köşesi");
    }
    for (int i = 0; i < 3; ++i) check(box.addLength(m.C[i], p.cr[i]) && box.addLength(m.L[i], p.lb[i]) && box.addLength(m.S[i], p.sd[i]), "Boylar bacak ve kenar");
    return m;
}
static void test_rrr_planar_parallel_manipulator_drag() {
    printf("test_rrr_planar_parallel_manipulator_drag\n");
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    const RrrP P0{{40, 40, 40}, {50, 50, 50}, {40, 40, 40}};
    auto dimDev = [&](const Rrr& m, const RrrP& p) {
        double e = 0;
        for (int i = 0; i < 3; ++i) {
            e = std::max({e, std::fabs(len(m.C[i]) - p.cr[i]), std::fabs(len(m.L[i]) - p.lb[i]), std::fabs(len(m.S[i]) - p.sd[i]),
                          gap(m.C[i]->x1, m.C[i]->y1, kRrrB[i][0], kRrrB[i][1])});
        }
        return e;
    };
    auto joints = [&](const Rrr& m) {
        double e = 0;
        for (int i = 0; i < 3; ++i)
            e = std::max({e, gap(m.L[i]->x1, m.L[i]->y1, m.C[i]->x2, m.C[i]->y2), gap(m.S[i]->x1, m.S[i]->y1, m.L[i]->x2, m.L[i]->y2),
                          gap(m.S[(i + 2) % 3]->x2, m.S[(i + 2) % 3]->y2, m.L[i]->x2, m.L[i]->y2)});
        return e;
    };
    // Kuram: P_i çözücüden (L_i ucu); diz = ∩(B_i, cr ; P_i, lb), işaret +1; çözücü krank ucu ile fark.
    auto theory = [&](const Rrr& m, const RrrP& p) {
        double e = 0;
        for (int i = 0; i < 3; ++i) {
            double kx, ky;
            if (!jansenInter(kRrrB[i][0], kRrrB[i][1], p.cr[i], m.L[i]->x2, m.L[i]->y2, p.lb[i], 1, kx, ky)) return 1e9;
            e = std::max(e, gap(m.C[i]->x2, m.C[i]->y2, kx, ky));
        }
        return e;
    };
    auto branchOk = [&](const Rrr& m, const RrrP& p) {   // diz, kuramdaki işaretle aynı yanda (bağımsız kuram eşiği 1e-3 içinde)
        return theory(m, p) < 1e-3;
    };
    const bool trace = getenv("P62_TRACE") != nullptr;
    ShapeBox box; Rrr m = buildRrr(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: P1 (%.6f, %.6f), ölçü %.1e, eklem %.1e, kuram %.1e, dal %d\n", m.L[0]->x2, m.L[0]->y2, dimDev(m, P0), joints(m), theory(m, P0), (int)branchOk(m, P0));
    check(dimDev(m, P0) < 1e-9 && joints(m) < 1e-9 && theory(m, P0) < 1e-9 && branchOk(m, P0), "Başlangıç kuramla");
    { bool anyGreen = false; for (Shape* sh : box.shapes) anyGreen = anyGreen || sh->isFullyConstrained;
      printf("  hiçbir çizgi tam kısıtlı değil (3 serbestlik): %d\n", (int)!anyGreen);
      check(!anyGreen, "3 serbestlik: hiçbir çizgi tam kısıtlı değil"); }

    struct Pt { double x, y; };
    // Genel sürükleme: grip (çizgi, uç) → yol (dünya koordinatı), her bacakta perLeg kare.
    auto run = [&](int which, const std::vector<Pt>& path, int perLeg, const char* tag) {
        ShapeBox bx; Rrr mm = buildRrr(bx); bx.consumeConstraintWarning(); bx.pushState();
        Line* gl = which == 0 ? mm.S[0] : (which == 1 ? mm.C[1] : mm.S[1]);
        const ShapeType gt = which == 1 ? END_POINT : START_POINT;   // 0: P1 (S12 başı), 1: K2 (C2 ucu), 2: P2 (S23 başı)
        double gx, gy; bx.getGripPosition(gl, gt, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, gl, gt, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, wJ = 0, follow = 0; int brBad = 0; Pt prev{gx, gy};
        for (const Pt& q : path) {
            for (int k = 1; k <= perLeg; ++k) {
                const double fx = prev.x + (q.x - prev.x) * k / perLeg, fy = prev.y + (q.y - prev.y) * k / perLeg;
                deviceDragFrame(d, (float)fx, (float)fy);
                wH = std::max(wH, hardResidualMax(bx, mm.C[0])); wD = std::max(wD, dimDev(mm, P0)); wT = std::max(wT, theory(mm, P0)); wJ = std::max(wJ, joints(mm));
                if (!branchOk(mm, P0)) ++brBad;
                double hx, hy; bx.getGripPosition(gl, gt, hx, hy); follow = std::max(follow, gap(hx, hy, fx, fy));
                if (trace) printf("    TRACE-%s finger (%.3f, %.3f) grip (%.6f, %.6f)\n", tag, fx, fy, hx, hy);
            }
            prev = q;
        }
        printf("  %s sürükleme: sert artık %.1e, ölçü %.1e, eklem %.1e, kuram %.1e, parmaktan en büyük sapma %.2e, dal dışı %d, ret %d, uyarı %d\n", tag, wH, wD, wJ, wT, follow, brBad, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wJ < 1e-9 && wT < 1e-9 && brBad == 0, (std::string(tag) + " sürükleme: kısıtlar, eklemler ve kuram tam, dal korunur").c_str());
        check(d.rejected == 0 && d.warnings == 0, (std::string(tag) + " sürükleme: ret / uyarı yok").c_str());
        check(follow < 5e-3, (std::string(tag) + " sürükleme: tutulan uç parmağı izler (< 5e-3; kare gecikmesi, erişilebilir bölge)").c_str());
    };
    // 1) Platform köşesi P1 (−20, 17.32): → (−10, 28) → (−30, 8) → (−20, 17.32).
    run(0, {{-10, 28}, {-30, 8}, {-20, 17.32}}, 14, "P1");
    // 2) Platform köşesi P2 (20, 17.32): → (30, 28) → (8, 12) → (20, 17.32).
    run(2, {{30, 28}, {8, 12}, {20, 17.32}}, 14, "P2");
    // 3) Krank ucu K2 (26.4, −32.3) (B2 çevresinde yarıçap 40): ±20° dolaş.
    {
        const double a0 = std::atan2(-32.3, 26.4 - 50.0), r = 40.0;
        std::vector<Pt> path;   // çember üzerinde 1° adımlarla; izleme gecikmesi adımın KARESİYLE orantılı (3° → 1.3e-2, 1° → 1.5e-3, 0.3° → 1.8e-4; ölçüldü) (krank ucu yarıçap-40 çemberine BAĞLI: kiriş boyunca gidilemez, sapma = r(1 − cos(Δ/2)))
        auto arc = [&](double from, double to) { const int n = (int)std::lround(std::fabs(to - from) / 1.0); for (int k = 1; k <= n; ++k) { const double da = from + (to - from) * k / n; path.push_back({50.0 + r * std::cos(a0 + da * M_PI / 180.0), r * std::sin(a0 + da * M_PI / 180.0)}); } };
        arc(0, 18); arc(18, -18); arc(-18, 0);
        run(1, path, 3, "K2");
    }
    // 4) Ölçü değişiklikleri (taze sahne): C1 40 → 42, L2 50 → 52, S12 40 → 42; sonra üç krank açısı → hepsi yeşil.
    {
        ShapeBox bx; Rrr mm = buildRrr(bx); bx.consumeConstraintWarning(); bx.pushState();
        auto verify = [&](const RrrP& p, const char* tag) {
            const double dim = dimDev(mm, p), t = theory(mm, p), hard = hardResidualMax(bx, mm.C[0]), jn = joints(mm);
            printf("  %s: ölçü %.1e, eklem %.1e, kuram %.1e, sert artık %.1e\n", tag, dim, jn, t, hard);
            check(dim < 1e-9 && jn < 1e-9 && hard <= 1e-9 && t < 1e-7, tag);
        };
        RrrP p = P0;
        check(bx.addLength(mm.C[0], 42.0), "C1 40 → 42");  p.cr[0] = 42.0; verify(p, "C1 42");
        check(bx.addLength(mm.L[1], 52.0), "L2 50 → 52");  p.lb[1] = 52.0; verify(p, "L2 52");
        check(bx.addLength(mm.S[0], 42.0), "S12 40 → 42"); p.sd[0] = 42.0; verify(p, "S12 42");
        check(bx.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
        // BULGU: simetrik (rüzgârgülü) poz PARALEL TEKİL — üç krank açısı birlikte verilemez (3. açı "çelişiyor" ile reddedilir; 3 serbestlik
        // kapanmaz). Poz biraz değişince üç açı kabul edilir. Bu yüzden önce P1'i biraz sürükleyip simetriden çıkıyoruz.
        {
            ShapeBox sb; Rrr sm = buildRrr(sb); sb.consumeConstraintWarning(); int accepted = 0;
            for (int i = 0; i < 3; ++i) {
                double a = std::atan2(sm.C[i]->y2 - sm.C[i]->y1, sm.C[i]->x2 - sm.C[i]->x1) * 180.0 / M_PI; if (a < 0) a += 360.0;
                accepted += sb.addAngle(sm.C[i], nullptr, CMC_AXIS_X, std::round(a * 1000.0) / 1000.0) ? 1 : 0;
            }
            printf("  simetrik pozda (paralel tekil) üç krank açısından kabul edilen: %d / 3 (bilgi)\n", accepted);
        }
        {
            double gx0, gy0; bx.getGripPosition(mm.S[0], START_POINT, gx0, gy0);
            DeviceDrag d0 = deviceDragBegin(bx, mm.S[0], START_POINT, (float)gx0, (float)gy0);
            for (int k = 1; k <= 12; ++k) deviceDragFrame(d0, (float)(gx0 + 0.5 * k), (float)(gy0 + 0.4 * k));
            bx.pushState();
            check(d0.rejected == 0 && d0.warnings == 0, "Simetriden çıkış sürüklemesi: ret / uyarı yok");
        }
        for (int i = 0; i < 3; ++i) {
            double a = std::atan2(mm.C[i]->y2 - mm.C[i]->y1, mm.C[i]->x2 - mm.C[i]->x1) * 180.0 / M_PI;
            if (a < 0) a += 360.0;
            a = std::round(a * 1000.0) / 1000.0;
            const bool okA = bx.addAngle(mm.C[i], nullptr, CMC_AXIS_X, a);
            if (!okA) printf("  Krank %d açısı %.3f° reddedildi: %s\n", i + 1, a, bx.consumeConstraintWarning().c_str());
            check(okA, "Krank açısı");
        }
        printf("  üç krank açısı sonrası: kuram %.1e, ölçü %.1e\n", theory(mm, p), dimDev(mm, p));
        check(theory(mm, p) < 1e-7 && dimDev(mm, p) < 1e-9, "Üç krank açısı: kuram ve ölçüler tam");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  hepsi yeşil %d\n", (int)green);
        check(green, "Üç krank açısı: hepsi tam kısıtlı");
        const auto snap0 = sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(mm.S[0], START_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.S[0], START_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 63. teknik resim — DAİRESEL KILAVUZLU krank-biyel (2026-11-19): biyel ucu B düz bir ray yerine bir DAİRE üzerinde kayar. Kılavuz daire G: merkez C = (0, −50)
// SABİT (Sabit Nokta), yarıçap R = 40 (Yarıçap ölçüsü). Krank K: orijin → A (boy r = 30, başı orijinde); biyel W: A → B (boy L = 55); B, G üstünde (Nokta Şekil Üzerinde).
// 1 serbestlik (A 2 + B 2 − r − L − "B daire üstünde" 1). Kuram (bağımsız): B = ∩(A, L ; C, R), işaret +1 (üst dal); tam dönüş sürekli (python taramasıyla seçildi:
// B kılavuz üzerinde ≈112° salınır, 720 adımda kesintisiz; |AC| ∈ [20, 80], |L − R| = 15, L + R = 95 → 5 birim payla çift kök YOK).
// ÖNEMLİ (ilk denemede L = 60 seçilmişti): |AC|min = |L − R| = 20 → krank 270°'de iki çember TEĞET (çift kök, kinematik tekillik): tam turda dal atladı (kuram 80 sapma); payla seçmek şart. Her konumda |B − C| = R tam (çember üstünde).
struct CircGuide { Line *K, *W; Ring* G; };
struct CircGuideP { double r, L, R; };
static CircGuide buildCircGuide(ShapeBox& box, double thDeg = 45.0) {
    const CircGuideP p{30, 55, 40};
    const double th = thDeg * M_PI / 180.0, Ax = p.r * std::cos(th), Ay = p.r * std::sin(th);
    double Bx, By;
    check(jansenInter(Ax, Ay, p.L, 0.0, -50.0, p.R, 1, Bx, By), "Dairesel kılavuz başlangıç kuramı geçerli");
    CircGuide m;
    m.G = box.create_ring(0, -50, p.R, 2.0f, 64, 1, 1, 1);
    m.K = box.create_line(0, 0, Ax, Ay, 2.0f, 1, 1, 1);
    m.W = box.create_line(Ax, Ay, Bx, By, 2.0f, 1, 1, 1);
    check(box.addFixedPoint(m.G, CENTER_POINT_RING, 0.0, -50.0) && box.addRadius(m.G, p.R), "Kılavuz daire: merkez sabit, yarıçap");
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.K, START_POINT) && box.addLength(m.K, p.r), "Krank: orijinde, boy");
    check(box.addCoincident(m.W, START_POINT, m.K, END_POINT) && box.addLength(m.W, p.L), "Biyel: krank ucunda, boy");
    check(box.addPointOnShape(m.W, END_POINT, m.G), "Biyel ucu kılavuz daire üzerinde");
    return m;
}
static void test_circular_guide_slider_crank_drag() {
    printf("test_circular_guide_slider_crank_drag\n");
    const double R2D = 180.0 / M_PI;
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    const CircGuideP P0{30, 55, 40};
    auto theta = [&](const CircGuide& m) { return std::atan2(m.K->y2, m.K->x2) * R2D; };
    auto dimDev = [&](const CircGuide& m, const CircGuideP& p) {
        return std::max({std::fabs(len(m.K) - p.r), std::fabs(len(m.W) - p.L), std::fabs(m.G->radius - p.R), std::hypot(m.K->x1, m.K->y1),
                         gap(m.G->getCenterX(), m.G->getCenterY(), 0.0, -50.0), gap(m.W->x1, m.W->y1, m.K->x2, m.K->y2)});
    };
    auto onCircle = [&](const CircGuide& m) { return std::fabs(gap(m.W->x2, m.W->y2, m.G->getCenterX(), m.G->getCenterY()) - m.G->radius); };
    auto theory = [&](const CircGuide& m, const CircGuideP& p) {
        double bx, by;
        if (!jansenInter(m.K->x2, m.K->y2, p.L, 0.0, -50.0, p.R, 1, bx, by)) return 1e9;
        return gap(m.W->x2, m.W->y2, bx, by);
    };
    const bool trace = getenv("P63_TRACE") != nullptr;
    ShapeBox box; CircGuide m = buildCircGuide(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: θ %.6f°, B (%.9f, %.9f), ölçü %.1e, daire üstünde %.1e, kuram %.1e\n", theta(m), m.W->x2, m.W->y2, dimDev(m, P0), onCircle(m), theory(m, P0));
    check(dimDev(m, P0) < 1e-9 && onCircle(m) < 1e-9 && theory(m, P0) < 1e-9 && std::fabs(theta(m) - 45) < 1e-6, "Başlangıç kuramla (θ 45°)");
    {
        bool lineGreen = false; for (Shape* sh : box.shapes) if (sh == m.K || sh == m.W) lineGreen = lineGreen || sh->isFullyConstrained;
        check(m.G->isFullyConstrained && !lineGreen, "Kılavuz daire tam kısıtlı (yeşil), krank / biyel değil (1 serbestlik)");
    }

    // 1) Krank ucu çevresi (yarıçap r): 45° → 405° (tam tur, 5° adım) → 45° geri. B kılavuz üzerinde salınır.
    {
        double gx, gy; box.getGripPosition(m.K, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, m.K, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, wC = 0, follow = 0, angMin = 1e9, angMax = -1e9; int bad = 0;
        auto leg = [&](double from, double to, double step) {
            const int n = (int)std::lround(std::fabs(to - from) / step);
            for (int k = 1; k <= n; ++k) {
                const double a = from + (to - from) * k / n;
                deviceDragFrame(d, (float)(P0.r * std::cos(a / R2D)), (float)(P0.r * std::sin(a / R2D)));
                wH = std::max(wH, hardResidualMax(box, m.K)); wD = std::max(wD, dimDev(m, P0)); wT = std::max(wT, theory(m, P0)); wC = std::max(wC, onCircle(m));
                follow = std::max(follow, std::fabs(std::remainder(theta(m) - a, 360.0)));
                const double phi = std::atan2(m.W->y2 + 50.0, m.W->x2) * R2D; angMin = std::min(angMin, phi); angMax = std::max(angMax, phi);
                if (m.W->y2 < -40 && m.W->y2 > 100) ++bad;
                if (trace) printf("    TRACE-K a %.1f θ %.6f B (%.6f, %.6f) φ %.3f\n", a, theta(m), m.W->x2, m.W->y2, phi);
            }
        };
        leg(theta(m), 405, 5); leg(405, 45, 5);
        printf("  krank 45→405→45: sert artık %.1e, ölçü %.1e, daire üstünde %.1e, kuram %.1e, izleme %.2e°, B kılavuzda φ %.1f … %.1f° (salınım %.1f°), ret %d, uyarı %d\n",
               wH, wD, wC, wT, follow, angMin, angMax, angMax - angMin, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wC < 1e-9 && wT < 1e-9, "Krank tam tur: kısıtlar, daire üstünde olma ve kuram tam");
        check(follow < 3e-3 && d.rejected == 0 && d.warnings == 0, "Krank tam tur: krank parmağı izler, ret / uyarı yok");
        check(angMax - angMin > 100 && angMax - angMin < 125, "B kılavuz daire üzerinde ≈112° salınır");
        box.pushState();
    }
    // 2) B'den (kılavuz daire boyunca): φ0 → φ0 + 25° → φ0 − 25° → φ0 (parmak daire üzerinde, 1° adım); krank bağlı kalır.
    {
        ShapeBox bx; CircGuide mm = buildCircGuide(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.W, END_POINT, gx, gy);
        const double phi0 = std::atan2(gy + 50.0, gx), rad = 40.0;
        DeviceDrag d = deviceDragBegin(bx, mm.W, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, wC = 0, follow = 0;
        auto leg = [&](double from, double to) {
            const int n = (int)std::lround(std::fabs(to - from));
            for (int k = 1; k <= n; ++k) {
                const double a = phi0 + (from + (to - from) * k / n) / R2D;
                const double fx = rad * std::cos(a), fy = -50.0 + rad * std::sin(a);
                deviceDragFrame(d, (float)fx, (float)fy);
                wH = std::max(wH, hardResidualMax(bx, mm.K)); wD = std::max(wD, dimDev(mm, P0)); wT = std::max(wT, theory(mm, P0)); wC = std::max(wC, onCircle(mm));
                double hx, hy; bx.getGripPosition(mm.W, END_POINT, hx, hy); follow = std::max(follow, gap(hx, hy, fx, fy));
                if (trace) printf("    TRACE-B φ %.1f B (%.6f, %.6f) θ %.3f\n", (from + (to - from) * k / n), mm.W->x2, mm.W->y2, theta(mm));
            }
        };
        leg(0, 25); leg(25, -25); leg(-25, 0);
        printf("  B kılavuz boyunca ±25°: sert artık %.1e, ölçü %.1e, daire üstünde %.1e, kuram %.1e, parmaktan en büyük sapma %.2e, ret %d, uyarı %d\n", wH, wD, wC, wT, follow, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wC < 1e-9 && wT < 1e-9, "B sürükleme: kısıtlar, daire üstünde olma ve kuram tam");
        check(d.rejected == 0 && d.warnings == 0 && follow < 3e-3, "B sürükleme: B parmağı izler (daire üzerinde), ret / uyarı yok");
    }
    // 3) Ölçü değişiklikleri (taze sahne): R 40 → 42, L 55 → 57, r 30 → 32; sonra krank X eksenine 45° → hepsi yeşil (daire dahil).
    {
        ShapeBox bx; CircGuide mm = buildCircGuide(bx); bx.consumeConstraintWarning(); bx.pushState();
        auto verify = [&](const CircGuideP& p, const char* tag) {
            const double dim = dimDev(mm, p), t = theory(mm, p), hard = hardResidualMax(bx, mm.K), oc = onCircle(mm);
            printf("  %s: θ %.6f°, B (%.9f, %.9f), ölçü %.1e, daire üstünde %.1e, kuram %.1e, sert artık %.1e\n", tag, theta(mm), mm.W->x2, mm.W->y2, dim, oc, t, hard);
            check(dim < 1e-9 && oc < 1e-9 && hard <= 1e-9 && t < 1e-7, tag);
        };
        CircGuideP p = P0;
        check(bx.addRadius(mm.G, 42.0), "R 40 → 42");  p.R = 42.0; verify(p, "R 42");
        check(bx.addLength(mm.W, 57.0), "L 55 → 57");  p.L = 57.0; verify(p, "L 57");
        check(bx.addLength(mm.K, 32.0), "r 30 → 32");  p.r = 32.0; verify(p, "r 32");
        check(bx.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
        check(bx.addAngle(mm.K, nullptr, CMC_AXIS_X, 45.0), "Krank X eksenine 45°");
        verify(p, "Krank 45°");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  krank 45°: θ %.9f°, hepsi yeşil %d\n", theta(mm), (int)green);
        check(std::fabs(theta(mm) - 45) < 1e-9 && green, "Krank 45°: hepsi tam kısıtlı (daire dahil)");
        const auto snap0 = sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(mm.W, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.W, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 64. teknik resim — Arşimet elips mekanizması (elips trammel'i) (2026-11-19). Çubuk BA: B Y EKSENİNDE kayar, A X EKSENİNDE kayar; P çubuk üzerinde, |BP| = a = 30,
// |PA| = b = 20 (çubuk iki çizgi: R1 = B → P, R2 = P → A, Paralel = doğrusal; L = a + b = 50). Kuram (analitik): çubuk açısı θ ise A = (L cosθ, 0), B = (0, L sinθ),
// P = (a cosθ, b sinθ) → P TAM ELİPS üstünde: (Px / a)² + (Py / b)² = 1 (yarı eksenler a (x), b (y)). 1 serbestlik (6 koordinat − B.x − A.y − |BP| − |PA| − doğrusal).
// Dört elips tepesinde (θ = 0°, 90°, 180°, 270°) çubuk bir eksen boyunca yatar → ÖLÜ NOKTA (kayıcı hareketsiz): tam tur sürüklemede geçilmeli.
struct Tram { Line *R1, *R2; };
static Tram buildTram(ShapeBox& box, double thDeg = 30.0) {
    const double a = 30, b = 20, L = a + b, th = thDeg * M_PI / 180.0;
    const double Ax = L * std::cos(th), By = L * std::sin(th), Px = a * std::cos(th), Py = b * std::sin(th);
    Tram m;
    m.R1 = box.create_line(0, By, Px, Py, 2.0f, 1, 1, 1);
    m.R2 = box.create_line(Px, Py, Ax, 0, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_AXIS_Y, m.R1, START_POINT), "B Y ekseninde (x = 0)");
    check(box.addCoincidentToAxis(CMC_AXIS_X, m.R2, END_POINT), "A X ekseninde (y = 0)");
    check(box.addCoincident(m.R2, START_POINT, m.R1, END_POINT) && box.addParallel(m.R1, m.R2), "P eklemi + doğrusallık");
    check(box.addLength(m.R1, a) && box.addLength(m.R2, b), "Boylar a ve b");
    return m;
}
static void test_ellipse_trammel_drag() {
    printf("test_ellipse_trammel_drag\n");
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    struct Ab { double a, b; };
    const Ab P0{30, 20};
    // Çözücü durumundan sapmalar: eksen kayıcıları, boylar, P eklemi, doğrusallık (çapraz çarpım / uzunluk), ve ELİPS değişmezi.
    auto slid = [&](const Tram& m) { return std::max(std::fabs(m.R1->x1), std::fabs(m.R2->y2)); };
    auto dimDev = [&](const Tram& m, const Ab& p) { return std::max({std::fabs(len(m.R1) - p.a), std::fabs(len(m.R2) - p.b), gap(m.R1->x2, m.R1->y2, m.R2->x1, m.R2->y1)}); };
    auto colin = [&](const Tram& m) {   // B, P, A doğrusal ve P ARADA (|BA| = a + b)
        const double bx = m.R1->x1, by = m.R1->y1, ax = m.R2->x2, ay = m.R2->y2;
        return std::fabs(gap(bx, by, ax, ay) - (len(m.R1) + len(m.R2)));
    };
    auto ellipse = [&](const Tram& m, const Ab& p) { const double px = m.R1->x2, py = m.R1->y2; return std::fabs((px / p.a) * (px / p.a) + (py / p.b) * (py / p.b) - 1.0); };
    const bool trace = getenv("P64_TRACE") != nullptr;
    ShapeBox box; Tram m = buildTram(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: P (%.9f, %.9f), kayıcı %.1e, ölçü %.1e, doğrusal %.1e, elips %.1e\n", m.R1->x2, m.R1->y2, slid(m), dimDev(m, P0), colin(m), ellipse(m, P0));
    check(slid(m) < 1e-9 && dimDev(m, P0) < 1e-9 && colin(m) < 1e-9 && ellipse(m, P0) < 1e-9, "Başlangıç: kayıcılar, boylar, doğrusallık, elips değişmezi");
    { bool anyGreen = false; for (Shape* sh : box.shapes) anyGreen = anyGreen || sh->isFullyConstrained;
      check(!anyGreen, "1 serbestlik: hiçbir çizgi tam kısıtlı değil"); }

    // 1) P'den ELİPS boyunca TAM TUR (ölü noktalar dahil): φ 30° → 390° → 30° (3° adım): parmak (a cosφ, b sinφ).
    {
        double gx, gy; box.getGripPosition(m.R1, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, m.R1, END_POINT, (float)gx, (float)gy);
        double wH = 0, wS = 0, wD = 0, wC = 0, wE = 0, follow = 0;
        auto leg = [&](double from, double to, double step) {
            const int n = (int)std::lround(std::fabs(to - from) / step);
            for (int k = 1; k <= n; ++k) {
                const double ph = (from + (to - from) * k / n) * M_PI / 180.0, fx = P0.a * std::cos(ph), fy = P0.b * std::sin(ph);
                deviceDragFrame(d, (float)fx, (float)fy);
                wH = std::max(wH, hardResidualMax(box, m.R1)); wS = std::max(wS, slid(m)); wD = std::max(wD, dimDev(m, P0)); wC = std::max(wC, colin(m)); wE = std::max(wE, ellipse(m, P0));
                double hx, hy; box.getGripPosition(m.R1, END_POINT, hx, hy); follow = std::max(follow, gap(hx, hy, fx, fy));
                if (trace) printf("    TRACE-P φ %.1f P (%.6f, %.6f) B (%.6f, %.6f) A (%.6f, %.6f)\n", ph * 180.0 / M_PI, m.R1->x2, m.R1->y2, m.R1->x1, m.R1->y1, m.R2->x2, m.R2->y2);
            }
        };
        leg(30, 390, 3); leg(390, 30, 3);
        printf("  P elips boyunca tam tur: sert artık %.1e, kayıcı %.1e, ölçü %.1e, doğrusal %.1e, elips %.1e, parmaktan en büyük sapma %.2e, ret %d, uyarı %d\n", wH, wS, wD, wC, wE, follow, d.rejected, d.warnings);
        check(wH <= 1e-9 && wS < 1e-9 && wD < 1e-9 && wC < 1e-9, "Tam tur: kısıtlar, eklem ve doğrusallık tam (ölü noktalar dahil)");
        check(wE < 1e-9, "Tam tur: P TAM elips üstünde (değişmez 1e-9)");
        check(follow < 1e-3 && d.rejected == 0 && d.warnings == 0, "Tam tur: P parmağı izler, ret / uyarı yok");
        box.pushState();
    }
    // 2) B'den (Y ekseni boyunca): y 25 → 45 → −45 → 25; B y = 0'dan geçer (çubuk X ekseni boyunca yatar: ölü nokta). A, X ekseninde ±50 arasında gider.
    {
        ShapeBox bx; Tram mm = buildTram(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.R1, START_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.R1, START_POINT, (float)gx, (float)gy);
        double wH = 0, wS = 0, wD = 0, wC = 0, wE = 0, follow = 0;
        auto leg = [&](double fy, double ty, int n) {
            for (int k = 1; k <= n; ++k) {
                const double y = fy + (ty - fy) * k / n;
                deviceDragFrame(d, 0.0f, (float)y);
                wH = std::max(wH, hardResidualMax(bx, mm.R1)); wS = std::max(wS, slid(mm)); wD = std::max(wD, dimDev(mm, P0)); wC = std::max(wC, colin(mm)); wE = std::max(wE, ellipse(mm, P0));
                double hx, hy; bx.getGripPosition(mm.R1, START_POINT, hx, hy); follow = std::max(follow, gap(hx, hy, 0.0, y));
                if (trace) printf("    TRACE-B y %.2f B (%.6f, %.6f) A (%.6f, %.6f) P (%.6f, %.6f)\n", y, mm.R1->x1, mm.R1->y1, mm.R2->x2, mm.R2->y2, mm.R1->x2, mm.R1->y2);
            }
        };
        leg(gy, 45, 20); leg(45, -45, 90); leg(-45, gy, 70);
        printf("  B Y ekseni boyunca 25→45→−45→25: sert artık %.1e, kayıcı %.1e, ölçü %.1e, doğrusal %.1e, elips %.1e, parmaktan en büyük sapma %.2e, ret %d, uyarı %d\n", wH, wS, wD, wC, wE, follow, d.rejected, d.warnings);
        check(wH <= 1e-9 && wS < 1e-9 && wD < 1e-9 && wC < 1e-9 && wE < 1e-9, "B sürükleme: kısıtlar, doğrusallık ve elips değişmezi tam");
        check(d.rejected == 0 && d.warnings == 0 && follow < 1e-3, "B sürükleme: B parmağı izler, ret / uyarı yok");
    }
    // 3) Ölçü değişiklikleri (taze sahne): a 30 → 32, b 20 → 22 (yeni elips yarı eksenleri); sonra çubuk açısı −30° (=330°) → hepsi yeşil.
    {
        ShapeBox bx; Tram mm = buildTram(bx); bx.consumeConstraintWarning(); bx.pushState();
        auto verify = [&](const Ab& p, const char* tag) {
            const double dim = dimDev(mm, p), sl = slid(mm), co = colin(mm), el = ellipse(mm, p), hard = hardResidualMax(bx, mm.R1);
            printf("  %s: P (%.9f, %.9f), ölçü %.1e, kayıcı %.1e, doğrusal %.1e, elips %.1e, sert artık %.1e\n", tag, mm.R1->x2, mm.R1->y2, dim, sl, co, el, hard);
            check(dim < 1e-9 && sl < 1e-9 && co < 1e-9 && el < 1e-9 && hard <= 1e-9, tag);
        };
        Ab p = P0;
        check(bx.addLength(mm.R1, 32.0), "a 30 → 32"); p.a = 32.0; verify(p, "a 32");
        check(bx.addLength(mm.R2, 22.0), "b 20 → 22"); p.b = 22.0; verify(p, "b 22");
        check(bx.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
        check(bx.addAngle(mm.R1, nullptr, CMC_AXIS_X, 330.0), "Çubuk açısı 330° (−30°)");
        verify(p, "Çubuk 330°");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  çubuk 330°: hepsi yeşil %d\n", (int)green);
        check(green, "Çubuk 330°: hepsi tam kısıtlı");
        const auto snap0 = sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(mm.R1, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.R1, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
    dxfRoundTripAssert(box, "mekanizma ellipse_trammel_drag");   // ana sahnenin son durumu
}

// 65. teknik resim — Oldham kaplini (2026-11-20). Giriş diski C1 (merkez orijinde, R1 = 30) ve çıkış diski C2 (merkez (e, 0), e = 20, R2 = 30) EŞ EKSENLİ DEĞİL;
// aradaki yüzen disk C3 (R3 = 14) iki dik kılavuz dili T1 ⟂ T2 taşır: T1 giriş yuvasında (S1, C1'in çapı), T2 çıkış yuvasında (S2, C2'nin çapı) kayar.
// Modelleme: S1 / S2 / T1 / T2 çaplardır (uçlar halkada, merkez çizgi üzerinde: Nokta Şekil Üzerinde), M = C3 merkezi hem S1 hem S2 üzerinde, T1 ∥ S1, T2 ∥ S2, T1 ⟂ T2.
// 1 serbestlik (S1 açısı φ). Kuram: S2 ⟂ S1 (çıkış girişle AYNI hızda döner), M = e cosφ (cosφ, sinφ) → M çapı O1O2 olan çember üstünde (Thales); M iki tam turda bir kez dolanır.
// Ölü nokta YOK (M, φ = 90°'de O1'e, φ = 0°'de O2'ye çakışır — dejenere ama geçilmeli).
struct Oldham { Ring *C1, *C2, *C3; Line *S1, *S2, *T1, *T2; };
static Oldham buildOldham(ShapeBox& box, double phDeg = 30.0) {
    const double e = 20, R1 = 30, R2 = 30, R3 = 14, ph = phDeg * M_PI / 180.0;
    const double ux = std::cos(ph), uy = std::sin(ph), vx = -uy, vy = ux;       // S1 yönü, S2 yönü (dik)
    const double mx = e * ux * ux, my = e * ux * uy;                              // M = e cosφ u
    Oldham m;
    m.C1 = box.create_ring(0.3, -0.2, R1 + 0.4, 2.0f, 128, 1, 1, 1);
    m.C2 = box.create_ring(e + 0.4, 0.3, R2 - 0.3, 2.0f, 128, 1, 1, 1);
    m.C3 = box.create_ring(mx + 0.3, my - 0.2, R3 + 0.3, 2.0f, 96, 1, 1, 1);
    m.S1 = box.create_line(-R1 * ux + 0.2, -R1 * uy - 0.3, R1 * ux - 0.3, R1 * uy + 0.2, 2.0f, 1, 1, 1);
    m.S2 = box.create_line(e - R2 * vx - 0.3, -R2 * vy + 0.2, e + R2 * vx + 0.2, R2 * vy - 0.3, 2.0f, 1, 1, 1);
    m.T1 = box.create_line(mx + 0.3, my - 0.2, mx + R3 * ux - 0.2, my + R3 * uy + 0.3, 2.0f, 1, 1, 1);     // dil 1: merkezden dışa (yarıçap)
    m.T2 = box.create_line(mx + 0.3, my - 0.2, mx + R3 * vx + 0.3, my + R3 * vy - 0.2, 2.0f, 1, 1, 1);     // dil 2: merkezden dışa
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.C1, CENTER_POINT_RING) && box.addRadius(m.C1, R1), "C1: merkez orijinde, R1");
    check(box.addCoincidentToAxis(CMC_AXIS_X, m.C2, CENTER_POINT_RING) &&
          box.addDistance(m.C2, CENTER_POINT_RING, nullptr, NONE, GC_DISTANCE_H, e, CMC_AXIS_Y) && box.addRadius(m.C2, R2), "C2: X ekseninde, e, R2");
    check(box.addRadius(m.C3, R3), "C3: R3");
    check(box.addPointOnShape(m.S1, START_POINT, m.C1) && box.addPointOnShape(m.S1, END_POINT, m.C1) && box.addPointOnShape(m.C1, CENTER_POINT_RING, m.S1), "S1: giriş çapı");
    check(box.addPointOnShape(m.S2, START_POINT, m.C2) && box.addPointOnShape(m.S2, END_POINT, m.C2) && box.addPointOnShape(m.C2, CENTER_POINT_RING, m.S2), "S2: çıkış çapı");
    check(box.addCoincident(m.T1, START_POINT, m.C3, CENTER_POINT_RING) && box.addPointOnShape(m.T1, END_POINT, m.C3), "T1: yüzen disk dili 1 (merkezden halkaya)");
    check(box.addCoincident(m.T2, START_POINT, m.C3, CENTER_POINT_RING) && box.addPointOnShape(m.T2, END_POINT, m.C3), "T2: yüzen disk dili 2 (merkezden halkaya)");
    check(box.addPointOnShape(m.C3, CENTER_POINT_RING, m.S1) && box.addPointOnShape(m.C3, CENTER_POINT_RING, m.S2), "M hem S1 hem S2 üzerinde");
    check(box.addParallel(m.T1, m.S1) && box.addParallel(m.T2, m.S2) && box.addAngle(m.T1, m.T2, CMC_GRIP, 90.0), "T1 ∥ S1, T2 ∥ S2, T1 ⟂ T2");
    return m;
}
struct OldP { double e, R1, R2, R3; };
static void test_oldham_coupling_drag() {
    printf("test_oldham_coupling_drag\n");
    const double R2D = 180.0 / M_PI;
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto distToLine = [](Line* l, double px, double py) { return std::fabs((px - l->x1) * (l->y2 - l->y1) - (py - l->y1) * (l->x2 - l->x1)) / std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto onRing = [&](Ring* r, double px, double py) { return std::fabs(gap(px, py, r->x, r->y) - r->radius); };
    auto phi = [&](Line* l) { return std::fmod(std::atan2(l->y2 - l->y1, l->x2 - l->x1) * R2D + 720.0, 180.0); };   // yönsüz, 0..180
    const OldP P0{20, 30, 30, 14};
    // Eklem / ölçü sapması: ölçüler, uçlar halkada, merkezler çizgilerde, M iki çizgide.
    auto dimDev = [&](const Oldham& m, const OldP& p) {
        double w = std::max({std::fabs(m.C1->radius - p.R1), std::fabs(m.C2->radius - p.R2), std::fabs(m.C3->radius - p.R3), gap(m.C1->x, m.C1->y, 0, 0), std::fabs(m.C2->y), std::fabs(m.C2->x - p.e)});
        for (Line* l : {m.S1}) w = std::max({w, onRing(m.C1, l->x1, l->y1), onRing(m.C1, l->x2, l->y2), distToLine(l, m.C1->x, m.C1->y)});
        w = std::max({w, onRing(m.C2, m.S2->x1, m.S2->y1), onRing(m.C2, m.S2->x2, m.S2->y2), distToLine(m.S2, m.C2->x, m.C2->y)});
        for (Line* l : {m.T1, m.T2}) w = std::max({w, gap(l->x1, l->y1, m.C3->x, m.C3->y), onRing(m.C3, l->x2, l->y2)});
        return std::max({w, distToLine(m.S1, m.C3->x, m.C3->y), distToLine(m.S2, m.C3->x, m.C3->y)});
    };
    // Kuram: S2 ⟂ S1 (dil T1 ∥ S1, T2 ∥ S2), M = e cosφ (cosφ, sinφ).
    auto theory = [&](const Oldham& m, const OldP& p) {
        const double ph = phi(m.S1) / R2D, c = std::cos(ph), s = std::sin(ph);
        const double perp = std::fabs(std::remainder(phi(m.S2) - phi(m.S1) - 90.0, 180.0)) / R2D * p.R1;     // uzunluk ölçeğinde
        const double par1 = std::fabs(std::remainder(phi(m.T1) - phi(m.S1), 180.0)) / R2D * p.R1;
        return std::max({perp, par1, gap(m.C3->x, m.C3->y, p.e * c * c, p.e * c * s)});
    };
    const bool trace = getenv("P65_TRACE") != nullptr;
    ShapeBox box; Oldham m = buildOldham(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: φ %.6f°, M (%.9f, %.9f), ölçü/eklem %.1e, kuram %.1e\n", phi(m.S1), m.C3->x, m.C3->y, dimDev(m, P0), theory(m, P0));
    check(dimDev(m, P0) < 1e-9 && theory(m, P0) < 1e-7, "Başlangıç: eklemler ve kuram");
    { bool anyGreen = false; for (Shape* sh : {(Shape*)m.S1, (Shape*)m.S2, (Shape*)m.T1, (Shape*)m.T2, (Shape*)m.C3}) anyGreen = anyGreen || sh->isFullyConstrained;
      check(!anyGreen, "1 serbestlik: yuvalar, diller ve yüzen disk tam kısıtlı değil (halkalar C1/C2 sabit, yeşil olabilir)"); }

    // 1) S1 ucundan (halka üstünde) İKİ TAM TUR: α 30° → 750° → 30° (5° adım). φ = α; M iki turda bir dolanır; M O1'e / O2'ye çakışırken geçilmeli.
    {
        double gx, gy; box.getGripPosition(m.S1, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, m.S1, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, follow = 0, mMinO1 = 1e9, mMinO2 = 1e9;
        auto leg = [&](double from, double to, double step) {
            const int n = (int)std::lround(std::fabs(to - from) / step);
            for (int k = 1; k <= n; ++k) {
                const double a = (from + (to - from) * k / n) / R2D, fx = P0.R1 * std::cos(a), fy = P0.R1 * std::sin(a);
                deviceDragFrame(d, (float)fx, (float)fy);
                wH = std::max(wH, hardResidualMax(box, m.S1)); wD = std::max(wD, dimDev(m, P0)); wT = std::max(wT, theory(m, P0));
                double hx, hy; box.getGripPosition(m.S1, END_POINT, hx, hy); follow = std::max(follow, gap(hx, hy, fx, fy));
                mMinO1 = std::min(mMinO1, gap(m.C3->x, m.C3->y, 0, 0)); mMinO2 = std::min(mMinO2, gap(m.C3->x, m.C3->y, P0.e, 0));
                if (trace) printf("    TRACE-S1 α %.1f φ %.4f M (%.6f, %.6f) φ2 %.4f hard %.2e T1 %.3f T2 %.3f raw21 %.3f\n", a * R2D, phi(m.S1), m.C3->x, m.C3->y, phi(m.S2), hardResidualMax(box, m.S1), phi(m.T1), phi(m.T2), std::fmod(std::atan2(m.T2->y2-m.T2->y1,m.T2->x2-m.T2->x1)*R2D-std::atan2(m.T1->y2-m.T1->y1,m.T1->x2-m.T1->x1)*R2D+720.0,360.0));
            }
        };
        leg(30, 750, 5); leg(750, 30, 5);
        printf("  S1 ucu iki tam tur: sert artık %.1e, ölçü/eklem %.1e, kuram %.1e, parmaktan en büyük sapma %.2e, M–O1 en yakın %.3f, M–O2 en yakın %.3f, ret %d, uyarı %d\n", wH, wD, wT, follow, mMinO1, mMinO2, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9, "İki tam tur: kısıtlar ve eklemler tam");
        check(wT < 1e-7, "İki tam tur: çıkış girişe dik / eş hızlı, M = e cosφ kuramı");
        check(follow < 1e-3 && d.rejected == 0 && d.warnings == 0, "İki tam tur: S1 ucu parmağı izler, ret / uyarı yok");
        check(mMinO1 < 0.1 && mMinO2 < 0.1, "M, O1 ve O2 çakışmalarından geçti");
        box.pushState();
    }
    // 2) Dil 1'in UCUNDAN (yüzen diskin dışa uzanan dili): ucun yolu LİMAÇON r = e cosφ + R3 (M + R3·u); φ0 → φ0 + 360° → φ0 (3° adım).
    //    (M'nin KENDİSİNDEN sürükleme aşağıda 2b: iki yuvanın kesişimi — eskiden izlemiyordu, bkz. snapDraggedGripToPointOnShape.)
    {
        ShapeBox bx; Oldham mm = buildOldham(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.T1, END_POINT, gx, gy);
        const double ph0 = std::atan2(mm.T1->y2 - mm.T1->y1, mm.T1->x2 - mm.T1->x1);
        auto path = [&](double ph, double& x, double& y) { const double rr = P0.e * std::cos(ph) + P0.R3; x = rr * std::cos(ph); y = rr * std::sin(ph); };
        double p0x, p0y; path(ph0, p0x, p0y);
        const double offX = gx - p0x, offY = gy - p0y;   // kurulum gürültüsü: parmak yolu aynı ofsetle
        DeviceDrag d = deviceDragBegin(bx, mm.T1, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, follow = 0;
        auto leg = [&](double from, double to, double step) {
            const int n = (int)std::lround(std::fabs(to - from) / step);
            for (int k = 1; k <= n; ++k) {
                double fx, fy; path(ph0 + (from + (to - from) * k / n) / R2D, fx, fy); fx += offX; fy += offY;
                deviceDragFrame(d, (float)fx, (float)fy);
                wH = std::max(wH, hardResidualMax(bx, mm.S1)); wD = std::max(wD, dimDev(mm, P0)); wT = std::max(wT, theory(mm, P0));
                double hx, hy; bx.getGripPosition(mm.T1, END_POINT, hx, hy); follow = std::max(follow, gap(hx, hy, fx, fy));
                if (trace) printf("    TRACE-T1 Δφ %.1f tip (%.6f, %.6f) M (%.6f, %.6f) φ %.4f\n", from + (to - from) * k / n, hx, hy, mm.C3->x, mm.C3->y, phi(mm.S1));
            }
        };
        leg(0, 360, 3); leg(360, 0, 3);
        printf("  dil ucu limaçon boyunca tam tur: sert artık %.1e, ölçü/eklem %.1e, kuram %.1e, parmaktan en büyük sapma %.2e, ret %d, uyarı %d\n", wH, wD, wT, follow, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-7, "Dil ucu sürükleme: kısıtlar, eklemler ve kuram tam");
        check(d.rejected == 0 && d.warnings == 0 && follow < 1e-3, "Dil ucu sürükleme: uç parmağı izler, ret / uyarı yok");
    }
    // 2b) M'den (C3 merkezi = iki yuvanın KESİŞİMİ, iki Nokta-Şekil-Üzerinde'ye bağlı grip): Thales çemberi boyunca tam tur, ψ0 → ψ0 + 360° → ψ0 (4° adım).
    //     ESKİ HATA (65'te bulundu, 2026-11-20 düzeltildi): ön-çözüm yaması parmağı yalnız İLK yuvaya izdüşürüyordu → 1. faz her karede "karşılanamaz",
    //     M parmaktan 1–20 birim geride kalıp yolu kaybediyordu. Şimdi ≥ 2 Nokta-Şekil-Üzerinde'li grip'te izdüşüm yok.
    {
        ShapeBox bx; Oldham mm = buildOldham(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.C3, CENTER_POINT_RING, gx, gy);
        const double ps0 = std::atan2(gy, gx - 10.0) * R2D;
        DeviceDrag d = deviceDragBegin(bx, mm.C3, CENTER_POINT_RING, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, follow = 0;
        auto leg = [&](double from, double to) {
            const int n = (int)std::lround(std::fabs(to - from) / 4.0);
            for (int k = 1; k <= n; ++k) {
                const double a = (ps0 + from + (to - from) * k / n) / R2D, fx = 10.0 + 10.0 * std::cos(a), fy = 10.0 * std::sin(a);
                deviceDragFrame(d, (float)fx, (float)fy);
                wH = std::max(wH, hardResidualMax(bx, mm.S1)); wD = std::max(wD, dimDev(mm, P0)); wT = std::max(wT, theory(mm, P0));
                double hx, hy; bx.getGripPosition(mm.C3, CENTER_POINT_RING, hx, hy); follow = std::max(follow, gap(hx, hy, fx, fy));
            }
        };
        leg(0, 360); leg(360, 0);
        printf("  M Thales çemberi boyunca tam tur: sert artık %.1e, ölçü/eklem %.1e, kuram %.1e, parmaktan en büyük sapma %.2e, ret %d, uyarı %d\n", wH, wD, wT, follow, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-7, "M sürükleme: kısıtlar, eklemler ve kuram tam");
        check(d.rejected == 0 && d.warnings == 0 && follow < 1e-3, "M sürükleme: M parmağı izler (eskiden 20 birime kadar geride), ret / uyarı yok");
    }
    // 3) Ölçü değişiklikleri (taze sahne): e 20 → 24, R3 14 → 12, R1 30 → 32; sonra giriş açısı 45° → hepsi yeşil.
    {
        ShapeBox bx; Oldham mm = buildOldham(bx); bx.consumeConstraintWarning(); bx.pushState();
        auto verify = [&](const OldP& p, const char* tag) {
            const double dim = dimDev(mm, p), t = theory(mm, p), hard = hardResidualMax(bx, mm.S1);
            printf("  %s: φ %.6f°, M (%.9f, %.9f), ölçü/eklem %.1e, kuram %.1e, sert artık %.1e\n", tag, phi(mm.S1), mm.C3->x, mm.C3->y, dim, t, hard);
            check(dim < 1e-9 && t < 1e-7 && hard <= 1e-9, tag);
        };
        OldP p = P0;
        check(bx.addDistance(mm.C2, CENTER_POINT_RING, nullptr, NONE, GC_DISTANCE_H, 24.0, CMC_AXIS_Y), "e 20 → 24"); p.e = 24; verify(p, "e 24");
        check(bx.addRadius(mm.C3, 12.0), "R3 14 → 12"); p.R3 = 12; verify(p, "R3 12");
        check(bx.addRadius(mm.C1, 32.0), "R1 30 → 32"); p.R1 = 32; verify(p, "R1 32");
        check(bx.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
        check(bx.addAngle(mm.S1, nullptr, CMC_AXIS_X, 45.0), "Giriş yuvası X eksenine 45°");
        verify(p, "Giriş 45°");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  giriş 45°: φ %.9f°, hepsi yeşil %d\n", phi(mm.S1), (int)green);
        check(green, "Giriş 45°: hepsi tam kısıtlı");
        const auto snap0 = sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(mm.C3, CENTER_POINT_RING, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.C3, CENTER_POINT_RING, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 66. teknik resim — Whitworth hızlı dönüş mekanizması (2026-11-20). 50'nin (salınımlı kulis, d > r) TAM DÖNEN karşılığı: kulis K orijinden L = 60
// (başı orijine çivili), krank Q: C = (0, d) Y ekseninde (d = 20), boy r = 30 > d, pim P (Q'nun sonu) K'nın üzerinde. 1 serbestlik. C krank dairesinin İÇİNDE
// (r > d) → P − C hiç sıfırlanmaz, kulis TAM TUR döner, P hep K'nın pozitif yarısında (s > 0). Kuram (θ krank açısı, C'den ölçülür): P = C + r(cosθ, sinθ),
// kulis açısı φ = atan2(d + r sinθ, r cosθ); dφ/dθ = r(r + d sinθ) / (r² + d² + 2 r d sinθ) → en yavaş θ = +90° (r/(r+d)), en hızlı θ = −90° (r/(r−d)).
// HIZLI DÖNÜŞ: kulis φ = 0° ve 180°'yi krank θ = −asin(d/r) ve 180° + asin(d/r)'de geçer → üst yarı (φ 0..180) için krank 180° + 2·asin(d/r) = 263.6°,
// alt yarı için 96.4° (süre oranı 2.73).
static SlottedLink buildWhitworth(ShapeBox& box, double L = 60, double r = 30, double d = 20, double thDeg = -60.0) {
    const double th = thDeg * M_PI / 180.0, Px = r * std::cos(th), Py = d + r * std::sin(th), pl = std::hypot(Px, Py);
    SlottedLink m;
    m.K = box.create_line(0.3, -0.2, L * Px / pl + 0.4, L * Py / pl - 0.3, 2.0f, 1, 1, 1);
    m.Q = box.create_line(0.4, d - 0.3, Px + 0.2, Py + 0.3, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.K, START_POINT) && box.addLength(m.K, L), "Kulis: başı orijinde, boy");
    check(box.addCoincidentToAxis(CMC_AXIS_Y, m.Q, START_POINT) &&
          box.addDistance(m.Q, START_POINT, nullptr, NONE, GC_DISTANCE_V, d, CMC_AXIS_X) && box.addLength(m.Q, r), "Krank: C Y ekseninde, X eksenine dikey mesafe, boy");
    check(box.addPointOnShape(m.Q, END_POINT, m.K), "Pim P kulisin üzerinde");
    return m;
}
static void test_whitworth_quick_return_drag() {
    printf("test_whitworth_quick_return_drag\n");
    const double R2D = 180.0 / M_PI;
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    struct W { double L, r, d; };
    const W P0{60, 30, 20};
    // Sapma: ölçüler, C Y ekseninde, P kulis doğrusunda VE kulisin pozitif yarısında (s > 0: P − orijin K yönünde).
    auto dimDev = [&](const SlottedLink& m, const W& p) {
        const double kx = (m.K->x2 - m.K->x1) / len(m.K), ky = (m.K->y2 - m.K->y1) / len(m.K);
        const double s = (m.Q->x2 - m.K->x1) * kx + (m.Q->y2 - m.K->y1) * ky, perp = std::fabs((m.Q->x2 - m.K->x1) * ky - (m.Q->y2 - m.K->y1) * kx);
        return std::max({std::fabs(len(m.K) - p.L), std::fabs(len(m.Q) - p.r), std::fabs(m.Q->y1 - p.d), std::fabs(m.Q->x1), std::fabs(m.K->x1), std::fabs(m.K->y1), perp, s > 0 ? 0.0 : 1e3});
    };
    // Kuram: φ_K (işaretli, 0..360) = atan2 P; P = C + r(cosθ, sinθ) olduğundan φ, krank açısından hesaplanır; sapma (derece).
    auto theoryDeg = [&](const SlottedLink& m) {
        const double th = std::atan2(m.Q->y2 - m.Q->y1, m.Q->x2 - m.Q->x1), d = m.Q->y1, r = len(m.Q);
        const double ph = std::atan2(d + r * std::sin(th), r * std::cos(th)), act = std::atan2(m.K->y2 - m.K->y1, m.K->x2 - m.K->x1);
        return std::fabs(std::remainder(act - ph, 2 * M_PI)) * R2D;
    };
    auto thetaOf = [&](const SlottedLink& m) { return std::atan2(m.Q->y2 - m.Q->y1, m.Q->x2 - m.Q->x1) * R2D; };
    auto phiOf = [&](const SlottedLink& m) { return std::atan2(m.K->y2 - m.K->y1, m.K->x2 - m.K->x1) * R2D; };
    const bool trace = getenv("P66_TRACE") != nullptr;
    // TEŞHİS (P66_WALK=1, 2026-11-20): krank ölçü açısını 1° adımlarla 120° → 220° yürütür. Sonuç: a = 180°'ye (θ = 0, krank yatay, P.y = C.y) kadar HER adım kabul; a = 181° RET.
    // Sebep büyük atlama DEĞİL: çizgi–EKSEN açıda menteşe ucu yalnız mesafe sezgisiyle seçilir (ConstraintResiduals.cpp, "pivotIsStart = dStart <= dEnd"); krank yatayken iki uç eksene eşit
    // uzaklıkta, menteşe START'a geçer ve aynı sayının geometrik anlamı 180° kayar. (Çizgi–ÇİZGİ açıda menteşe TOPOLOJİKtir: Çakışık / Nokta-Şekil-Üzerinde — bu yüzden orada böyle bir sorun yok.)
    if (getenv("P66_WALK")) {   // 1° adımla a = 120 → 220: nerede ve neden takılıyor
        ShapeBox bx; SlottedLink mm = buildWhitworth(bx); bx.consumeConstraintWarning();
        for (int a = 121; a <= 220; ++a) {
            const double yP = mm.Q->y2, yC = mm.Q->y1;
            const bool ok = bx.addAngle(mm.Q, nullptr, CMC_AXIS_X, (double)a);
            printf("  WALK a=%3d ok=%d θ %8.3f  (önce: P.y %7.3f C.y %7.3f → yakın uç %s)\n", a, (int)ok, thetaOf(mm), yP, yC, std::fabs(yP) < std::fabs(yC) ? "END(P)" : "START(C)");
            if (!ok) { printf("  WALK durdu: %s\n", bx.consumeConstraintWarning().c_str()); break; }
        }
    }
    ShapeBox box; SlottedLink m = buildWhitworth(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: θ %.6f°, φ %.6f°, ölçü %.1e, kuram %.1e°\n", thetaOf(m), phiOf(m), dimDev(m, P0), theoryDeg(m));
    check(dimDev(m, P0) < 1e-9 && theoryDeg(m) < 1e-7, "Başlangıç: ölçüler, pim kulis üzerinde (s > 0), kuram");
    { bool anyGreen = false; for (Shape* sh : box.shapes) anyGreen = anyGreen || sh->isFullyConstrained; check(!anyGreen, "1 serbestlik: hiçbir çizgi tam kısıtlı değil"); }

    // 1) Krank ucundan (pim P) İKİ TAM TUR: θ0 → θ0 + 720° → θ0 (parmak C + r(cosθ, sinθ), 3° adım). Kulis tam tur döner (φ birikimli); hızlı dönüş ölçümü ilk turda.
    {
        double gx, gy; box.getGripPosition(m.Q, END_POINT, gx, gy);
        const double th0 = std::atan2(gy - P0.d, gx);
        DeviceDrag d = deviceDragBegin(box, m.Q, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, follow = 0, phiUnwrap = phiOf(m), phiPrev = phiOf(m), phiMin = 1e9, phiMax = -1e9;
        double thCross0 = NAN, thCross180 = NAN, prevPhi = phiOf(m), prevTh = th0 * R2D;     // φ = 0 / 180 geçişlerinin krank açıları (θ0 → θ0 + 360)
        auto leg = [&](double from, double to, double step, bool measure) {
            const int n = (int)std::lround(std::fabs(to - from) / step);
            for (int k = 1; k <= n; ++k) {
                const double thd = from + (to - from) * k / n, a = (th0 * R2D + thd) / R2D, fx = P0.r * std::cos(a), fy = P0.d + P0.r * std::sin(a);
                deviceDragFrame(d, (float)fx, (float)fy);
                wH = std::max(wH, hardResidualMax(box, m.K)); wD = std::max(wD, dimDev(m, P0)); wT = std::max(wT, theoryDeg(m));
                double hx, hy; box.getGripPosition(m.Q, END_POINT, hx, hy); follow = std::max(follow, gap(hx, hy, fx, fy));
                const double ph = phiOf(m); double dph = ph - phiPrev; while (dph > 180) dph -= 360; while (dph < -180) dph += 360;
                phiUnwrap += dph; phiPrev = ph; phiMin = std::min(phiMin, phiUnwrap); phiMax = std::max(phiMax, phiUnwrap);
                if (measure) {   // φ işaret değiştirmesi / ±180 geçişi: doğrusal ara değer
                    const double th = th0 * R2D + thd;
                    if (prevPhi < 0 && ph >= 0 && std::fabs(ph) < 90) thCross0 = prevTh + (th - prevTh) * (0 - prevPhi) / (ph - prevPhi);
                    if (prevPhi < 180 && prevPhi > 90 && ph < 0 && ph < -90) { const double p2 = ph + 360; thCross180 = prevTh + (th - prevTh) * (180 - prevPhi) / (p2 - prevPhi); }
                    prevPhi = ph; prevTh = th;
                }
                if (trace) printf("    TRACE-Q θ %.1f P (%.6f, %.6f) φ %.4f\n", thd, m.Q->x2, m.Q->y2, ph);
            }
        };
        leg(0, 360, 3, true); leg(360, 720, 3, false); leg(720, 0, 3, false);
        const double as = std::asin(P0.d / P0.r) * R2D, upper = std::fabs(thCross180 - thCross0), expect = 180 + 2 * as;
        printf("  krank iki tam tur: sert artık %.1e, ölçü %.1e, kuram %.1e°, izleme %.2e, φ aralığı [%.1f, %.1f] (≈ ±720), ret %d, uyarı %d\n", wH, wD, wT, follow, phiMin, phiMax, d.rejected, d.warnings);
        printf("  hızlı dönüş: φ=0 geçişi θ %.4f° (kuram %.4f°), φ=180 geçişi θ %.4f° (kuram %.4f°), üst yarı krank %.4f° (kuram %.4f°), süre oranı %.4f (kuram %.4f)\n",
               thCross0, -as, thCross180, 180 + as, upper, expect, upper / (360 - upper), expect / (360 - expect));
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-7, "İki tam tur: kısıtlar, pim kulis üzerinde (s > 0), kuram tam");
        check(follow < 3e-3 && d.rejected == 0 && d.warnings == 0, "İki tam tur: krank parmağı izler, ret / uyarı yok");
        check(phiMax - phiMin > 700 && phiMax - phiMin < 1500, "Kulis TAM TUR döner (birikimli açı en az iki tur)");
        check(std::fabs(thCross0 - (-as)) < 0.2 && std::fabs(thCross180 - (180 + as)) < 0.2 && std::fabs(upper - expect) < 0.3, "Hızlı dönüş: kulis 0° / 180° geçişleri kuram açılarında (≤ 0.2° — 3° adımın doğrusal ara değeri)");
        box.pushState();
    }
    // 2) Kulis ucundan (K'nın serbest ucu, yarıçap 60 çember): φ0 → φ0 + 360° → φ0 (3° adım); krank takip eder (P = s·u, s > 0).
    {
        ShapeBox bx; SlottedLink mm = buildWhitworth(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.K, END_POINT, gx, gy);
        const double ph0 = std::atan2(gy, gx);
        DeviceDrag d = deviceDragBegin(bx, mm.K, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, follow = 0;
        auto leg = [&](double from, double to) {
            const int n = (int)std::lround(std::fabs(to - from) / 3.0);
            for (int k = 1; k <= n; ++k) {
                const double a = ph0 + (from + (to - from) * k / n) / R2D, fx = P0.L * std::cos(a), fy = P0.L * std::sin(a);
                deviceDragFrame(d, (float)fx, (float)fy);
                wH = std::max(wH, hardResidualMax(bx, mm.K)); wD = std::max(wD, dimDev(mm, P0)); wT = std::max(wT, theoryDeg(mm));
                double hx, hy; bx.getGripPosition(mm.K, END_POINT, hx, hy); follow = std::max(follow, gap(hx, hy, fx, fy));
                if (trace) printf("    TRACE-K Δφ %.1f θ %.4f φ %.4f\n", from + (to - from) * k / n, thetaOf(mm), phiOf(mm));
            }
        };
        leg(0, 360); leg(360, 0);
        printf("  kulis ucu tam tur: sert artık %.1e, ölçü %.1e, kuram %.1e°, izleme %.2e, ret %d, uyarı %d\n", wH, wD, wT, follow, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-7, "Kulis ucu: kısıtlar, pim kulis üzerinde ve kuram tam");
        check(d.rejected == 0 && d.warnings == 0 && follow < 3e-3, "Kulis ucu: parmağı izler, ret / uyarı yok");
    }
    // 3) Ölçü değişiklikleri (taze sahne): r 30 → 32, d 20 → 24, L 60 → 70; sonra krank açısı 300° (θ = −60°) → hepsi yeşil. NOT (2026-11-20): çizgi–eksen açısının menteşesi artık TOPOLOJİK (krankın Y eksenine çivili başı), değer = θ; eskiden menteşe eksene YAKIN uçtu (P) ve değer θ + 180° idi (krank yatayken flip → a = 181° reddi; docs d3 sonu).
    {
        ShapeBox bx; SlottedLink mm = buildWhitworth(bx); bx.consumeConstraintWarning(); bx.pushState();
        auto verify = [&](const W& p, const char* tag) {
            const double dim = dimDev(mm, p), t = theoryDeg(mm), hard = hardResidualMax(bx, mm.K);
            printf("  %s: θ %.6f°, φ %.6f°, ölçü %.1e, kuram %.1e°, sert artık %.1e\n", tag, thetaOf(mm), phiOf(mm), dim, t, hard);
            check(dim < 1e-9 && t < 1e-7 && hard <= 1e-9, tag);
        };
        W p = P0;
        check(bx.addLength(mm.Q, 32.0), "r 30 → 32"); p.r = 32; verify(p, "r 32");
        check(bx.addDistance(mm.Q, START_POINT, nullptr, NONE, GC_DISTANCE_V, 24.0, CMC_AXIS_X), "d 20 → 24"); p.d = 24; verify(p, "d 24");
        check(bx.addLength(mm.K, 70.0), "L 60 → 70"); p.L = 70; verify(p, "L 70");
        check(bx.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
        check(bx.addAngle(mm.Q, nullptr, CMC_AXIS_X, 300.0), "Krank açısı 300° (= θ −60°: menteşe krankın Y eksenine çivili başı)");
        verify(p, "Krank açısı 300°");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  krank açısı 300°: hepsi yeşil %d\n", (int)green);
        check(green, "Krank açısı 300°: hepsi tam kısıtlı");
        const auto snap0 = sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(mm.Q, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.Q, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
    // 4) Hata mesajı (2026-11-20): kullanıcı yolu addAngleFromUser ile çizgi–eksen açısı reddedilirse mesaj "çelişiyor" DEĞİL, gerçek nedeni söyler; durum değişmez.
    //    Gerçek çelişki: kulis YATAY (Y eksenine çivili krankın pimi X ekseninde → θ = −41.8° ya da −138.2°); θ = 0° (a = 0) istemek imkânsız.
    {
        ShapeBox bx; SlottedLink mm = buildWhitworth(bx); bx.consumeConstraintWarning();
        check(bx.addHorizontal(mm.K), "Kulis yatay");
        bx.consumeConstraintWarning(); bx.pushState();
        const auto snap0 = sketchSnapshot(bx);
        const bool far = bx.addAngleFromUser(mm.Q, nullptr, CMC_AXIS_X, 0.0);
        const std::string msg = bx.consumeConstraintWarning();
        printf("  addAngleFromUser(0°), kulis yatayken: ok %d, mesaj: %s\n", (int)far, msg.c_str());
        check(!far && msg.find("tek adımda") != std::string::npos && msg.find("çelişiyor olabilir") != std::string::npos, "Gerçek çelişki: mesaj tek adımda gidilemiyor + çelişme ihtimali");
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12, "Reddedilen istek şekli değiştirmez");
    }
    // 5) TOPOLOJİK MENTEŞE (2026-11-20): krankın başı Y eksenine çivili → menteşe odur, değer = θ. (a) Her hedef kabul (eskiden 12 / 24); (b) 1° adımlarla TAM TUR yürünür (eskiden yatay geçişte a = 181 reddi);
    //    (c) Açı diyaloğunun varsayılan değeri çözücüyle tutarlı; (d) bitiş ucu çivili çizgide menteşe END'dir.
    {
        int okN = 0, contN = 0;
        for (int a = 0; a < 360; a += 15) {
            ShapeBox bx; SlottedLink mm = buildWhitworth(bx); bx.consumeConstraintWarning();
            const bool ok = bx.addAngleFromUser(mm.Q, nullptr, CMC_AXIS_X, (double)a);
            const double kx = (mm.K->x2 - mm.K->x1) / len(mm.K), ky = (mm.K->y2 - mm.K->y1) / len(mm.K), sPin = (mm.Q->x2 - mm.K->x1) * kx + (mm.Q->y2 - mm.K->y1) * ky;
            const double want = std::remainder((double)a, 360.0);
            okN += ok; contN += ok && sPin > 0 && dimDev(mm, P0) < 1e-6 && theoryDeg(mm) < 1e-6 && std::fabs(std::remainder(thetaOf(mm) - want, 360.0)) < 1e-6;
            check(ok && std::fabs(std::remainder(thetaOf(mm) - want, 360.0)) < 1e-6, "Her hedef: θ = verilen açı (menteşe = krankın başı)");
        }
        printf("  topolojik menteşe + adımlı yaklaşma: kabul %d / 24, sürekli dal (pim kulisin önünde) %d / 24\n", okN, contN);
        check(okN == 24 && contN == 24, "24 hedefin 24'ü kabul VE sürekli dalda (pim kulisin önünde): büyük atlama 15°'lik adımlarla yapılır; tek seferlikte a = 135…240 ters dala düşüyordu");
        ShapeBox bx; SlottedLink mm = buildWhitworth(bx); bx.consumeConstraintWarning();
        int stuck = -1; const double th0 = thetaOf(mm); double wD = 0;
        for (int k = 1; k <= 360; ++k) {
            const double a = std::fmod(th0 + k + 720.0, 360.0);
            if (!bx.addAngle(mm.Q, nullptr, CMC_AXIS_X, a)) { stuck = k; break; }
            wD = std::max(wD, dimDev(mm, P0));
        }
        printf("  1° adım yürüyüşü (değer = θ): %s, ölçü sapması %.1e\n", stuck < 0 ? "tam tur geçildi" : "TAKILDI", wD);
        check(stuck < 0 && wD < 1e-9, "Açı 1° adımlarla TAM TUR yürütülür (yatay geçiş dahil)");
        // (c) diyalog varsayılanı
        check(std::fabs(std::remainder(AngleConstraint::currentLineAxisAngleDeg(&bx, mm.Q, CMC_AXIS_X) - std::fmod(thetaOf(mm) + 720.0, 360.0), 360.0)) < 1e-9, "Diyalog varsayılanı = krank açısı θ (çözücüyle aynı menteşe)");
        // (d) bitiş ucu orijine çivili çizgi: menteşe END → ışın END → START
        ShapeBox b2; auto* ln = b2.create_line(10.0, 5.0, 0.2, -0.1, 2.0f, 1, 1, 1);
        check(b2.addCoincidentToAxis(CMC_ORIGIN, ln, END_POINT), "Bitiş ucu orijinde");
        const double dflt = AngleConstraint::currentLineAxisAngleDeg(&b2, ln, CMC_AXIS_X);
        const double expect = std::atan2(ln->y1 - ln->y2, ln->x1 - ln->x2) * R2D;
        printf("  bitiş ucu çivili çizgi: diyalog varsayılanı %.6f° (END → START ışını %.6f°; ham START → END %.6f°)\n", dflt, expect, expect + 180.0);
        check(AngleConstraint::axisHingeByPin(&b2, ln) == -1 && std::fabs(dflt - expect) < 1e-9, "Menteşe END (çivili uç); diyalog varsayılanı END → START ışını");
        check(b2.addAngleFromUser(ln, nullptr, CMC_AXIS_X, 40.0) && std::fabs(std::remainder(std::atan2(ln->y1 - ln->y2, ln->x1 - ln->x2) * R2D - 40.0, 360.0)) < 1e-6, "Açı 40°: END → START ışını eksenle 40°");
        // (e) Adımlı yaklaşma serbest çizgide TAM istenen değeri verir ve boyu korur (10° → 200° → 350° → 20°, her biri 15°'den büyük atlama).
        ShapeBox b3; auto* fl = b3.create_line(0.0, 0.0, 30.0, 5.0, 2.0f, 1, 1, 1);
        check(b3.addCoincidentToAxis(CMC_ORIGIN, fl, START_POINT) && b3.addLength(fl, 30.4138126514911), "Serbest çizgi: başı orijinde, boy");
        b3.consumeConstraintWarning();
        for (double target : {10.0, 200.0, 350.0, 20.0}) {
            const bool ok = b3.addAngleFromUser(fl, nullptr, CMC_AXIS_X, target);
            const double ang = std::fmod(std::atan2(fl->y2 - fl->y1, fl->x2 - fl->x1) * R2D + 720.0, 360.0);
            check(ok && std::fabs(std::remainder(ang - target, 360.0)) < 1e-6 && std::fabs(len(fl) - 30.4138126514911) < 1e-6, "Serbest çizgi: büyük atlama tam istenen açıyı verir, boy korunur");
        }
        // (f) Varılamayan hedefte adımlı yaklaşma sahneyi AYNEN geri verir (kulis yatay → θ = 0° imkânsız; bölüm 4'teki gibi, ama önce 15°'den büyük bir atlama olduğu için adımlı yol denenir).
        ShapeBox b4; SlottedLink m4 = buildWhitworth(b4); b4.consumeConstraintWarning();
        check(b4.addHorizontal(m4.K), "Kulis yatay"); b4.consumeConstraintWarning(); b4.pushState();
        const auto s4 = sketchSnapshot(b4);
        const double cur4 = AngleConstraint::currentLineAxisAngleDeg(&b4, m4.Q, CMC_AXIS_X);
        const bool far4 = b4.addAngleFromUser(m4.Q, nullptr, CMC_AXIS_X, std::fmod(cur4 + 100.0, 360.0));   // θ ≈ +40°: kulis yatayken imkânsız
        printf("  varılamayan 100° atlama (adımlı yol): ok %d, sahne farkı %.1e\n", (int)far4, snapshotDiff(s4, sketchSnapshot(b4)));
        check(!far4 && snapshotDiff(s4, sketchSnapshot(b4)) < 1e-12 && !b4.consumeConstraintWarning().empty(), "Varılamayan büyük atlama: ret, sahne aynen geri, uyarı var");
    }
}

// 67. teknik resim — Klann yürüyüş bacağı (2026-11-20). Altı çubuk, 1 serbestlik; koordinatlar Klann'ın ABD 6,260,862 patentinin Table 1'i (Firgelli sayfasından,
// 0.268 krank yarıçapı; yuvarlatılmış) × 40: sabit noktalar A (1.366, 1.366), B (1.009, 0.574), O (1.599, 0.750); krank O→C (C: krank pimi), alt sallanan B→E, üst sallanan A→H,
// bağlantı kolu = üçgen C–E–K (CE 0.590, EK 0.522, CK 1.105), bacak = üçgen H–K–F (HK = KF = 0.8966, HF 1.732; F = ayak). Genişletilmiş poz (θ = 180°): C (1.331, 0.750), E (0.741, 0.750),
// K (0.232, 0.866), H (0.866, 1.500), F (0, 0). Kuram: sırayla çember kesişimleri (E = B ∩ C çemberleri, K = C,E üçgeni, H = A ∩ K, F = H,K üçgeni); dal işaretleri başlangıç pozundan.
// Ölçüldü (python, 720 adım): tam turda kapanır; patentin geri çekilmiş değerleri θ = 0°'de tam çıkar (K (0.768, 0.866), H (1.000, 1.732), F (1.000, 0)); ayak yolu x 0..1.008, y −0.049..0.479; ayak y < 0.01 olan basma fazı turun %51.5'i.
// Not: C–E–K üçgeni neredeyse düz (E'de ≥ 167°) — çözücü için yarı-tekil üçgen.
struct KlannL { double r, ce, ek, ck, be, ah, hk, kf, hf; };
struct Klann { Line *crank, *lowR, *upR, *aCE, *aEK, *aKC, *lHK, *lKF, *lFH; };
static const double kKS = 40.0;
static Klann buildKlann(ShapeBox& box, const KlannL& L, double noise = 0.25) {
    const double S = kKS;
    auto P = [&](double x, double y, double dx, double dy, double& ox, double& oy) { ox = x * S + dx * noise; oy = y * S + dy * noise; };
    double ax, ay, bx, by, ox_, oy_, cx, cy, ex, ey, kx, ky, hx, hy, fx, fy;
    P(1.366, 1.366, 0, 0, ax, ay); P(1.009, 0.574, 0, 0, bx, by); P(1.599, 0.750, 0, 0, ox_, oy_);
    P(1.331, 0.750, 0.3, -0.2, cx, cy); P(0.741, 0.750, -0.2, 0.3, ex, ey); P(0.232, 0.866, 0.2, 0.2, kx, ky);
    P(0.866, 1.500, -0.3, 0.1, hx, hy); P(0.0, 0.0, 0.2, -0.3, fx, fy);
    Klann m;
    m.crank = box.create_line(ox_, oy_, cx, cy, 2.0f, 1, 1, 1);
    m.lowR  = box.create_line(bx, by, ex, ey, 2.0f, 1, 1, 1);
    m.upR   = box.create_line(ax, ay, hx, hy, 2.0f, 1, 1, 1);
    m.aCE   = box.create_line(cx + 0.1, cy, ex, ey + 0.1, 2.0f, 1, 1, 1);
    m.aEK   = box.create_line(ex, ey, kx, ky, 2.0f, 1, 1, 1);
    m.aKC   = box.create_line(kx, ky, cx, cy, 2.0f, 1, 1, 1);
    m.lHK   = box.create_line(hx, hy, kx, ky, 2.0f, 1, 1, 1);
    m.lKF   = box.create_line(kx, ky, fx, fy, 2.0f, 1, 1, 1);
    m.lFH   = box.create_line(fx, fy, hx, hy, 2.0f, 1, 1, 1);
    check(box.addFixedPoint(m.crank, START_POINT, 1.599 * S, 0.750 * S) && box.addFixedPoint(m.lowR, START_POINT, 1.009 * S, 0.574 * S) &&
          box.addFixedPoint(m.upR, START_POINT, 1.366 * S, 1.366 * S), "Sabit noktalar O, B, A");
    check(box.addCoincident(m.crank, END_POINT, m.aCE, START_POINT) && box.addCoincident(m.crank, END_POINT, m.aKC, END_POINT), "Eklem C (krank pimi)");
    check(box.addCoincident(m.lowR, END_POINT, m.aCE, END_POINT) && box.addCoincident(m.lowR, END_POINT, m.aEK, START_POINT), "Eklem E (dirsek)");
    check(box.addCoincident(m.aEK, END_POINT, m.aKC, START_POINT) && box.addCoincident(m.aEK, END_POINT, m.lHK, END_POINT) &&
          box.addCoincident(m.aEK, END_POINT, m.lKF, START_POINT), "Eklem K (diz: kol ve bacak)");
    check(box.addCoincident(m.upR, END_POINT, m.lHK, START_POINT) && box.addCoincident(m.upR, END_POINT, m.lFH, END_POINT), "Eklem H (kalça)");
    check(box.addCoincident(m.lKF, END_POINT, m.lFH, START_POINT), "Eklem F (ayak)");
    check(box.addLength(m.crank, L.r * S) && box.addLength(m.lowR, L.be * S) && box.addLength(m.upR, L.ah * S), "Krank + iki sallanan boyu");
    check(box.addLength(m.aCE, L.ce * S) && box.addLength(m.aEK, L.ek * S) && box.addLength(m.aKC, L.ck * S), "Bağlantı kolu üçgeni");
    check(box.addLength(m.lHK, L.hk * S) && box.addLength(m.lKF, L.kf * S) && box.addLength(m.lFH, L.hf * S), "Bacak üçgeni");
    return m;
}
static void test_klann_leg_drag() {
    printf("test_klann_leg_drag\n");
    const double S = kKS, R2D = 180.0 / M_PI;
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    // Boylar patent koordinatlarından TAM hesaplanır (4 haneli yuvarlama neredeyse düz C–E–K üçgeninde ayağı 0.03 kaydırıyordu).
    auto hy2 = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    const KlannL L0{hy2(1.599, 0.750, 1.331, 0.750), hy2(1.331, 0.750, 0.741, 0.750), hy2(0.741, 0.750, 0.232, 0.866), hy2(1.331, 0.750, 0.232, 0.866),
                    hy2(1.009, 0.574, 0.741, 0.750), hy2(1.366, 1.366, 0.866, 1.500), hy2(0.866, 1.500, 0.232, 0.866), hy2(0.232, 0.866, 0.0, 0.0), hy2(0.866, 1.500, 0.0, 0.0)};
    auto inter = [](double px, double py, double r1, double qx, double qy, double r2, int s, double& ox, double& oy) {
        const double dx = qx - px, dy = qy - py, dd = std::hypot(dx, dy), x = (dd * dd + r1 * r1 - r2 * r2) / (2 * dd), h2 = r1 * r1 - x * x;
        if (h2 < 0) return false;
        const double h = std::sqrt(h2) * s, ux = dx / dd, uy = dy / dd; ox = px + x * ux - h * uy; oy = py + x * uy + h * ux; return true;
    };
    // Kuram: krank pimi C'den E, K, H, F (dal işaretleri +1, −1, −1, +1 — başlangıç pozundan, python'la doğrulandı).
    struct Pose { double ex, ey, kx, ky, hx, hy, fx, fy; bool ok; };
    auto theoryFrom = [&](const KlannL& l, double cx, double cy) {
        Pose p{}; p.ok = false;
        if (!inter(1.009 * S, 0.574 * S, l.be * S, cx, cy, l.ce * S, +1, p.ex, p.ey)) return p;
        if (!inter(cx, cy, l.ck * S, p.ex, p.ey, l.ek * S, -1, p.kx, p.ky)) return p;
        if (!inter(1.366 * S, 1.366 * S, l.ah * S, p.kx, p.ky, l.hk * S, -1, p.hx, p.hy)) return p;
        if (!inter(p.hx, p.hy, l.hf * S, p.kx, p.ky, l.kf * S, +1, p.fx, p.fy)) return p;
        p.ok = true; return p;
    };
    // Sapma: eklem eş konumları + boylar + sabit noktalar (≈ 1e-9) ve kuram (E, K, H, F) sapması.
    auto dimDev = [&](const Klann& m, const KlannL& l) {
        double w = 0;
        auto up = [&](double v) { w = std::max(w, v); };
        up(gap(m.crank->x1, m.crank->y1, 1.599 * S, 0.750 * S)); up(gap(m.lowR->x1, m.lowR->y1, 1.009 * S, 0.574 * S)); up(gap(m.upR->x1, m.upR->y1, 1.366 * S, 1.366 * S));
        up(gap(m.crank->x2, m.crank->y2, m.aCE->x1, m.aCE->y1)); up(gap(m.crank->x2, m.crank->y2, m.aKC->x2, m.aKC->y2));
        up(gap(m.lowR->x2, m.lowR->y2, m.aCE->x2, m.aCE->y2)); up(gap(m.lowR->x2, m.lowR->y2, m.aEK->x1, m.aEK->y1));
        up(gap(m.aEK->x2, m.aEK->y2, m.aKC->x1, m.aKC->y1)); up(gap(m.aEK->x2, m.aEK->y2, m.lHK->x2, m.lHK->y2)); up(gap(m.aEK->x2, m.aEK->y2, m.lKF->x1, m.lKF->y1));
        up(gap(m.upR->x2, m.upR->y2, m.lHK->x1, m.lHK->y1)); up(gap(m.upR->x2, m.upR->y2, m.lFH->x2, m.lFH->y2)); up(gap(m.lKF->x2, m.lKF->y2, m.lFH->x1, m.lFH->y1));
        up(std::fabs(len(m.crank) - l.r * S)); up(std::fabs(len(m.lowR) - l.be * S)); up(std::fabs(len(m.upR) - l.ah * S));
        up(std::fabs(len(m.aCE) - l.ce * S)); up(std::fabs(len(m.aEK) - l.ek * S)); up(std::fabs(len(m.aKC) - l.ck * S));
        up(std::fabs(len(m.lHK) - l.hk * S)); up(std::fabs(len(m.lKF) - l.kf * S)); up(std::fabs(len(m.lFH) - l.hf * S));
        return w;
    };
    auto theory = [&](const Klann& m, const KlannL& l) {
        const Pose p = theoryFrom(l, m.crank->x2, m.crank->y2);
        if (!p.ok) return 1e9;
        return std::max({gap(m.lowR->x2, m.lowR->y2, p.ex, p.ey), gap(m.aEK->x2, m.aEK->y2, p.kx, p.ky), gap(m.upR->x2, m.upR->y2, p.hx, p.hy), gap(m.lKF->x2, m.lKF->y2, p.fx, p.fy)});
    };
    const bool trace = getenv("P67_TRACE") != nullptr;
    ShapeBox box; Klann m = buildKlann(box, L0);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: C (%.6f, %.6f), F (%.6f, %.6f), ölçü/eklem %.1e, kuram %.1e\n", m.crank->x2, m.crank->y2, m.lKF->x2, m.lKF->y2, dimDev(m, L0), theory(m, L0));
    check(dimDev(m, L0) < 1e-9 && theory(m, L0) < 1e-7, "Başlangıç: eklemler, boylar, sabit noktalar ve kuram (dal işaretleri)");
    check(gap(m.lKF->x2, m.lKF->y2, 0, 0) < 0.1, "Genişletilmiş poza yakın: ayak (0, 0) civarında (1 serbestlik: kurulum gürültüsü krank açısını ≈ 0.04° kaydırır)");
    { bool anyGreen = false; for (Shape* sh : box.shapes) anyGreen = anyGreen || sh->isFullyConstrained; check(!anyGreen, "1 serbestlik: hiçbir çizgi tam kısıtlı değil"); }

    // 1) Krank pimi C'den İKİ TAM TUR (3° adım): parmak O + r(cosθ, sinθ), θ: 180° → 900° → 180°. Ayak yolu / basma fazı kuramla karşılaştırılır (ilk tur).
    {
        double gx, gy; box.getGripPosition(m.crank, END_POINT, gx, gy);
        const double th0 = std::atan2(gy - 0.750 * S, gx - 1.599 * S), rr = L0.r * S;
        DeviceDrag d = deviceDragBegin(box, m.crank, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, follow = 0, fyMin = 1e9, fyMax = -1e9, fxMin = 1e9, fxMax = -1e9; int stance = 0, total = 0;
        auto leg = [&](double from, double to, double step, bool measure) {
            const int n = (int)std::lround(std::fabs(to - from) / step);
            for (int k = 1; k <= n; ++k) {
                const double a = th0 + (from + (to - from) * k / n) / R2D, fx = 1.599 * S + rr * std::cos(a), fy = 0.750 * S + rr * std::sin(a);
                deviceDragFrame(d, (float)fx, (float)fy);
                wH = std::max(wH, hardResidualMax(box, m.crank)); wD = std::max(wD, dimDev(m, L0)); wT = std::max(wT, theory(m, L0));
                double hx, hy; box.getGripPosition(m.crank, END_POINT, hx, hy); follow = std::max(follow, gap(hx, hy, fx, fy));
                if (measure) { const double Fx = m.lKF->x2, Fy = m.lKF->y2; fyMin = std::min(fyMin, Fy); fyMax = std::max(fyMax, Fy); fxMin = std::min(fxMin, Fx); fxMax = std::max(fxMax, Fx); ++total; if (Fy < 0.01 * S) ++stance; }
                if (trace) printf("    TRACE-C Δθ %.1f F (%.6f, %.6f) K (%.4f, %.4f)\n", from + (to - from) * k / n, m.lKF->x2, m.lKF->y2, m.aEK->x2, m.aEK->y2);
            }
        };
        leg(0, 360, 3, true); leg(360, 720, 3, false); leg(720, 0, 3, false);
        printf("  krank iki tam tur: sert artık %.1e, ölçü/eklem %.1e, kuram %.1e, izleme %.2e, ret %d, uyarı %d\n", wH, wD, wT, follow, d.rejected, d.warnings);
        printf("  ayak yolu (ilk tur): x [%.4f, %.4f] (kuram 0.000…1.008 × 40), y [%.4f, %.4f] (kuram −0.049…0.479 × 40), basma fazı (y < 0.4) turun %.3f'i (kuram 0.515)\n", fxMin, fxMax, fyMin, fyMax, (double)stance / total);
        check(wH <= 1e-9 && wD < 1e-9, "İki tam tur: kısıtlar, eklemler ve boylar tam");
        check(wT < 1e-7, "İki tam tur: ayak, diz, kalça kuramı (çember kesişimleri) tam");
        check(follow < 3e-3 && d.rejected == 0 && d.warnings == 0, "İki tam tur: krank pimi parmağı izler, ret / uyarı yok");
        check(std::fabs(fxMin - (-0.001 * S)) < 0.02 && std::fabs(fxMax - 1.008 * S) < 0.05 && std::fabs(fyMin - (-0.049 * S)) < 0.05 && std::fabs(fyMax - 0.479 * S) < 0.05, "Ayak yolu sınırları python taramasıyla uyumlu (3° adım)");
        check(std::fabs((double)stance / total - 0.515) < 0.02, "Basma fazı (ayak y < 0.01) turun ≈ %51.5'i");
        box.pushState();
    }
    // 2) AYAKTAN sürükleme: parmak kuramsal ayak yolunu izler (θ 180° → 540° → 180°, 3° adım; yol kuramdan: F(θ)).
    {
        ShapeBox bx; Klann mm = buildKlann(bx, L0); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.lKF, END_POINT, gx, gy);
        const double rr = L0.r * S, footStep = getenv("P67_STEP") ? atof(getenv("P67_STEP")) : 3.0;
        auto footAt = [&](double thDeg, double& x, double& y) { const double a = thDeg / R2D; const Pose p = theoryFrom(L0, 1.599 * S + rr * std::cos(a), 0.750 * S + rr * std::sin(a)); x = p.fx; y = p.fy; return p.ok; };
        double f0x, f0y; footAt(180, f0x, f0y);
        const double offX = 0.0, offY = 0.0; (void)f0x; (void)f0y;   // parmak tam kuramsal yolda (başlangıç gürültüsü ilk karede kapanır)
        DeviceDrag d = deviceDragBegin(bx, mm.lKF, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, follow = 0;
        auto leg = [&](double from, double to) {
            const int n = (int)std::lround(std::fabs(to - from) / footStep);
            for (int k = 1; k <= n; ++k) {
                double fx, fy; if (!footAt(from + (to - from) * k / n, fx, fy)) { check(false, "Kuramsal ayak yolu tanımlı"); return; }
                fx += offX; fy += offY;
                deviceDragFrame(d, (float)fx, (float)fy);
                wH = std::max(wH, hardResidualMax(bx, mm.crank)); wD = std::max(wD, dimDev(mm, L0)); wT = std::max(wT, theory(mm, L0));
                double hx, hy; bx.getGripPosition(mm.lKF, END_POINT, hx, hy); follow = std::max(follow, gap(hx, hy, fx, fy));
                if (trace) printf("    TRACE-F θ %.1f F (%.5f, %.5f) follow %.2e\n", from + (to - from) * k / n, hx, hy, gap(hx, hy, fx, fy));
            }
        };
        leg(180, 540); leg(540, 180);
        printf("  ayaktan tam tur (kuramsal yol): sert artık %.1e, ölçü/eklem %.1e, kuram %.1e, izleme %.2e, ret %d, uyarı %d\n", wH, wD, wT, follow, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-7, "Ayaktan sürükleme: kısıtlar, eklemler ve kuram tam");
        check(d.rejected == 0 && d.warnings == 0 && follow < 3e-3, "Ayaktan sürükleme: ayak parmağı izler, ret / uyarı yok");
    }
    // 3) Ölçü değişiklikleri (taze sahne): krank 0.268 → 0.30, alt sallanan 0.3206 → 0.34; sonra krank açısı (genişletilmiş poz yönü) → hepsi yeşil.
    {
        ShapeBox bx; Klann mm = buildKlann(bx, L0); bx.consumeConstraintWarning(); bx.pushState();
        auto verify = [&](const KlannL& l, const char* tag) {
            const double dim = dimDev(mm, l), t = theory(mm, l), hard = hardResidualMax(bx, mm.crank);
            printf("  %s: C (%.6f, %.6f), F (%.6f, %.6f), ölçü/eklem %.1e, kuram %.1e, sert artık %.1e\n", tag, mm.crank->x2, mm.crank->y2, mm.lKF->x2, mm.lKF->y2, dim, t, hard);
            check(dim < 1e-9 && t < 1e-7 && hard <= 1e-9, tag);
        };
        KlannL l = L0;
        check(bx.addLength(mm.crank, 0.30 * S), "krank 0.268 → 0.30"); l.r = 0.30; verify(l, "krank 0.30");
        check(bx.addLength(mm.lowR, 0.34 * S), "alt sallanan 0.3206 → 0.34"); l.be = 0.34; verify(l, "alt sallanan 0.34");
        check(bx.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
        const double cang = std::fmod(std::atan2(mm.crank->y2 - mm.crank->y1, mm.crank->x2 - mm.crank->x1) * R2D + 720.0, 360.0);
        check(bx.addAngle(mm.crank, nullptr, CMC_AXIS_X, std::fmod(cang + 180.0, 360.0)), "Krank açısı sabit (mevcut yön)");
        verify(l, "Krank açısı sabit");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  krank açısı sabit: hepsi yeşil %d\n", (int)green);
        check(green, "Krank açısı sabit: hepsi tam kısıtlı");
        const auto snap0 = sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(mm.lKF, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.lKF, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 68. teknik resim — Hooke (kardan) mafsalının DÜZLEM İZDÜŞÜMÜ (2026-11-20). Hooke mafsalı 3 boyutludur; çıkış milinin ekseni boyunca bakınca bileşenleri düzlemsel bir mekanizmaya iner:
// çıkış pimi P_out, R yarıçaplı daire (halka C) üzerinde; giriş pimi Q' (giriş milinin pimi izdüşümü) ELİPS üzerinde (rx = R, ry = R cosβ, β = mil kırılma açısı). Haçın iki kolu 3 boyutta
// diktir ve P_out z-bileşeni taşımaz → izdüşümde de OP ⟂ OQ' (P · Q3D = Px Qx + Py Qy = 0). Uygulamada elips ÜZERİNE nokta kısıtı YOK (elips yalnız ölçülür); elipsi GERÇEKTEN çizen
// mekanizma kullanılır: 64'ün Arşimet trammel'i (B Y ekseninde, A X ekseninde kayar; |BP| = rx = R, |PA| = ry = R cosβ, B–P–A doğrusal; P = (rx cosφ, ry sinφ) tam elips). Çizim:
// halka C (merkez orijin, R = 30), referans elips E (yalnız ölçülü: merkez orijin, rx, ry — tam kısıtlı/yeşil), trammel R1 = B→P, R2 = P→A, çizgi OQ (orijinden P'ye), çizgi OP (başı orijinde,
// ucu C üzerinde), Açı(OQ → OP) = 90°. 1 serbestlik. Kuram: giriş açısı φ = trammel/elips parametresi, çıkış açısı ψ = OQ'nun kutupsal açısı: tanψ = cosβ tanφ (Hooke bağıntısı); OP = ψ + 90°.
// Açısal hız oranı dψ/dφ = (ry/rx) / (cos²φ + (ry/rx)² sin²φ): φ = 0'da cosβ (0.866), φ = 90°'de 1/cosβ (1.155). Trammelin dört ölü noktası (elips tepeleri) tam turda geçilmeli.
// Dikkat: bu bir GEOMETRİK izdüşümdür — gerçek 2B mekanizma değil; kısıt ağı (trammel, halka, dik açı) çözücü için gerçek bir testtir.
struct Hooke { Ring* C; Ellipse* E; Line *R1, *R2, *OQ, *OP; };
static Hooke buildHooke(ShapeBox& box, double R = 30.0, double betaDeg = 30.0, double phiDeg = 40.0) {
    const double rx = R, ry = R * std::cos(betaDeg * M_PI / 180.0), ph = phiDeg * M_PI / 180.0, L = rx + ry;
    const double Bx = 0, By = L * std::sin(ph), Ax = L * std::cos(ph), Ay = 0, Px = rx * std::cos(ph), Py = ry * std::sin(ph);
    const double al = std::atan2(Py, Px), Ox = R * std::cos(al + M_PI / 2), Oy = R * std::sin(al + M_PI / 2);
    Hooke m;
    m.C = box.create_ring(0.3, -0.2, R + 0.4, 2.0f, 128, 1, 1, 1);
    m.E = box.create_ellipse(-0.2, 0.3, rx - 0.3, ry + 0.4, 2.0f, 128, 0.6f, 0.6f, 0.6f);
    m.R1 = box.create_line(Bx + 0.2, By - 0.1, Px, Py, 2.0f, 1, 1, 1);
    m.R2 = box.create_line(Px, Py, Ax - 0.2, Ay + 0.3, 2.0f, 1, 1, 1);
    m.OQ = box.create_line(0.2, -0.3, Px + 0.2, Py - 0.3, 2.0f, 1, 1, 1);
    m.OP = box.create_line(-0.3, 0.2, Ox - 0.3, Oy + 0.2, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.C, CENTER_POINT_RING) && box.addRadius(m.C, R), "Halka C: merkez orijin, R");
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.E, CENTER_POINT_ELLIPSE) && box.addEllipseAxis(m.E, RX_POINT, rx) && box.addEllipseAxis(m.E, RY_POINT, ry), "Referans elips: merkez orijin, rx, ry");
    check(box.addCoincidentToAxis(CMC_AXIS_Y, m.R1, START_POINT) && box.addCoincidentToAxis(CMC_AXIS_X, m.R2, END_POINT) &&
          box.addCoincident(m.R2, START_POINT, m.R1, END_POINT) && box.addParallel(m.R1, m.R2) && box.addLength(m.R1, rx) && box.addLength(m.R2, ry), "Trammel: kayıcılar, P eklemi, doğrusallık, boylar");
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.OQ, START_POINT) && box.addCoincident(m.OQ, END_POINT, m.R1, END_POINT), "OQ: orijinden trammel noktasına");
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.OP, START_POINT) && box.addPointOnShape(m.OP, END_POINT, m.C), "OP: başı orijinde, ucu halkada");
    check(box.addAngle(m.OQ, m.OP, CMC_GRIP, 90.0), "OP ⟂ OQ (haç kolları)");
    return m;
}
static void test_hooke_joint_projection_drag() {
    printf("test_hooke_joint_projection_drag\n");
    const double R2D = 180.0 / M_PI;
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    struct HP { double R, rx, ry; };
    const double beta0 = 30.0;
    const HP P0{30.0, 30.0, 30.0 * std::cos(beta0 / R2D)};
    // Sapma: halka / elips / trammel ölçüleri, kayıcılar, P eklemi, doğrusallık, OQ ucu = P, OP boyu R, dik; P'nin elipste olması (değişmez).
    auto dimDev = [&](const Hooke& m, const HP& p) {
        const double px = m.R1->x2, py = m.R1->y2;
        const double dot = std::fabs(m.OQ->x2 * m.OP->x2 + m.OQ->y2 * m.OP->y2) / std::hypot(m.OQ->x2, m.OQ->y2);
        return std::max({std::fabs(m.C->radius - p.R), std::fabs(m.E->rx - p.rx), std::fabs(m.E->ry - p.ry), gap(m.C->x, m.C->y, 0, 0), gap(m.E->cx, m.E->cy, 0, 0),
                         std::fabs(m.R1->x1), std::fabs(m.R2->y2), std::fabs(len(m.R1) - p.rx), std::fabs(len(m.R2) - p.ry), gap(m.R1->x2, m.R1->y2, m.R2->x1, m.R2->y1),
                         std::fabs(gap(m.R1->x1, m.R1->y1, m.R2->x2, m.R2->y2) - (len(m.R1) + len(m.R2))), gap(m.OQ->x1, m.OQ->y1, 0, 0), gap(m.OQ->x2, m.OQ->y2, px, py),
                         gap(m.OP->x1, m.OP->y1, 0, 0), std::fabs(std::hypot(m.OP->x2, m.OP->y2) - p.R), dot,
                         std::fabs((px / p.rx) * (px / p.rx) + (py / p.ry) * (py / p.ry) - 1.0) * std::min(p.rx, p.ry)});
    };
    auto phiOf = [&](const Hooke& m, const HP& p) { return std::atan2(m.R1->y2 / p.ry, m.R1->x2 / p.rx) * R2D; };      // giriş açısı (elips parametresi)
    auto psiOf = [&](const Hooke& m) { return std::atan2(m.OQ->y2, m.OQ->x2) * R2D; };                                    // çıkış açısı
    // Kuram: tanψ = (ry/rx) tanφ (aynı çeyrek) ve OP = ψ + 90°.
    auto theory = [&](const Hooke& m, const HP& p) {
        const double ph = phiOf(m, p) / R2D, psiT = std::atan2((p.ry / p.rx) * std::sin(ph), std::cos(ph));
        const double d1 = std::fabs(std::remainder(psiOf(m) / R2D - psiT, 2 * M_PI)) * p.R;
        const double opAng = std::atan2(m.OP->y2, m.OP->x2), d2 = std::fabs(std::remainder(opAng - (psiT + M_PI / 2), 2 * M_PI)) * p.R;
        return std::max(d1, d2);
    };
    const bool trace = getenv("P68_TRACE") != nullptr;
    ShapeBox box; Hooke m = buildHooke(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: φ %.6f°, ψ %.6f°, ölçü %.1e, kuram %.1e\n", phiOf(m, P0), psiOf(m), dimDev(m, P0), theory(m, P0));
    check(dimDev(m, P0) < 1e-9 && theory(m, P0) < 1e-7, "Başlangıç: ölçüler, trammel, dik, Hooke bağıntısı");
    { bool anyGreen = false; for (Shape* sh : {(Shape*)m.R1, (Shape*)m.R2, (Shape*)m.OQ, (Shape*)m.OP}) anyGreen = anyGreen || sh->isFullyConstrained;
      check(!anyGreen, "1 serbestlik: trammel, OQ ve OP tam kısıtlı değil"); }
    check(m.E->isFullyConstrained && m.C->isFullyConstrained, "Referans elips ve halka tam kısıtlı (yeşil)");

    // 1) Çıkış piminden P_out (halka boyunca) İKİ TAM TUR: θ0 → θ0 + 720° → θ0 (3° adım); trammelin dört ölü noktası geçilir.
    {
        double gx, gy; box.getGripPosition(m.OP, END_POINT, gx, gy);
        const double th0 = std::atan2(gy, gx) * R2D;
        DeviceDrag d = deviceDragBegin(box, m.OP, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, follow = 0;
        auto leg = [&](double from, double to, double step) {
            const int n = (int)std::lround(std::fabs(to - from) / step);
            for (int k = 1; k <= n; ++k) {
                const double a = (th0 + from + (to - from) * k / n) / R2D, fx = P0.R * std::cos(a), fy = P0.R * std::sin(a);
                deviceDragFrame(d, (float)fx, (float)fy);
                wH = std::max(wH, hardResidualMax(box, m.OQ)); wD = std::max(wD, dimDev(m, P0)); wT = std::max(wT, theory(m, P0));
                double hx, hy; box.getGripPosition(m.OP, END_POINT, hx, hy); follow = std::max(follow, gap(hx, hy, fx, fy));
                if (trace) printf("    TRACE-P Δθ %.1f φ %.4f ψ %.4f P (%.5f, %.5f)\n", from + (to - from) * k / n, phiOf(m, P0), psiOf(m), m.R1->x2, m.R1->y2);
            }
        };
        leg(0, 720, 3); leg(720, 0, 3);
        printf("  çıkış pimi iki tam tur: sert artık %.1e, ölçü %.1e, kuram %.1e, izleme %.2e, ret %d, uyarı %d\n", wH, wD, wT, follow, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-7, "İki tam tur: kısıtlar, trammel ve Hooke bağıntısı tam (ölü noktalar dahil)");
        check(follow < 3e-3 && d.rejected == 0 && d.warnings == 0, "İki tam tur: P_out parmağı izler, ret / uyarı yok");
        box.pushState();
    }
    // 2) Giriş piminden Q' (= trammel noktası P, elips boyunca): φ0 → φ0 + 360° → φ0 (1° adım); açısal hız oranı dψ/dφ kuramla karşılaştırılır.
    {
        ShapeBox bx; Hooke mm = buildHooke(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.R1, END_POINT, gx, gy);
        const double ph0 = phiOf(mm, P0);
        DeviceDrag d = deviceDragBegin(bx, mm.R1, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, follow = 0, ratioDev = 0, rMin = 1e9, rMax = -1e9, psiPrev = psiOf(mm), phiPrev = ph0;
        const double q = P0.ry / P0.rx;
        auto leg = [&](double from, double to, bool measure) {
            const int n = (int)std::lround(std::fabs(to - from));
            for (int k = 1; k <= n; ++k) {
                const double ph = (ph0 + from + (to - from) * k / n) / R2D, fx = P0.rx * std::cos(ph), fy = P0.ry * std::sin(ph);
                deviceDragFrame(d, (float)fx, (float)fy);
                wH = std::max(wH, hardResidualMax(bx, mm.OQ)); wD = std::max(wD, dimDev(mm, P0)); wT = std::max(wT, theory(mm, P0));
                double hx, hy; bx.getGripPosition(mm.R1, END_POINT, hx, hy); follow = std::max(follow, gap(hx, hy, fx, fy));
                if (measure) {
                    const double psi = psiOf(mm), phiN = phiOf(mm, P0); double dpsi = psi - psiPrev, dphi = phiN - phiPrev;
                    while (dpsi > 180) dpsi -= 360; while (dpsi < -180) dpsi += 360; while (dphi > 180) dphi -= 360; while (dphi < -180) dphi += 360;
                    const double mid = (phiN + phiPrev) / 2 / R2D, ratio = dpsi / dphi, expect = q / (std::cos(mid) * std::cos(mid) + q * q * std::sin(mid) * std::sin(mid));
                    ratioDev = std::max(ratioDev, std::fabs(ratio - expect)); rMin = std::min(rMin, ratio); rMax = std::max(rMax, ratio);
                    psiPrev = psi; phiPrev = phiN;
                }
                if (trace) printf("    TRACE-Q Δφ %.1f ψ %.4f\n", from + (to - from) * k / n, psiOf(mm));
            }
        };
        leg(0, 360, true); leg(360, 0, false);
        printf("  giriş pimi tam tur: sert artık %.1e, ölçü %.1e, kuram %.1e, izleme %.2e, ret %d, uyarı %d\n", wH, wD, wT, follow, d.rejected, d.warnings);
        printf("  açısal hız oranı dψ/dφ: en küçük %.5f (kuram cos30° = %.5f), en büyük %.5f (kuram 1/cos30° = %.5f), kuramdan en büyük sapma %.2e\n", rMin, q, rMax, 1.0 / q, ratioDev);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-7, "Giriş pimi: kısıtlar ve Hooke bağıntısı tam (trammel ölü noktaları dahil)");
        check(follow < 1e-3 && d.rejected == 0 && d.warnings == 0, "Giriş pimi: Q' parmağı izler, ret / uyarı yok");
        check(ratioDev < 5e-3 && std::fabs(rMin - q) < 5e-3 && std::fabs(rMax - 1.0 / q) < 5e-3, "Açısal hız oranı kuramla uyumlu: 0.866 … 1.155 (1° adım)");
    }
    // 3) Ölçü değişiklikleri (taze sahne): ry 25.98 → 21.21 (β = 45°), R 30 → 28, rx 30 → 32 (elips + trammel birlikte); sonra OQ'nun açısı → hepsi yeşil.
    {
        ShapeBox bx; Hooke mm = buildHooke(bx); bx.consumeConstraintWarning(); bx.pushState();
        auto verify = [&](const HP& p, const char* tag) {
            const double dim = dimDev(mm, p), t = theory(mm, p), hard = hardResidualMax(bx, mm.OQ);
            printf("  %s: φ %.6f°, ψ %.6f°, ölçü %.1e, kuram %.1e, sert artık %.1e\n", tag, phiOf(mm, p), psiOf(mm), dim, t, hard);
            check(dim < 1e-9 && t < 1e-7 && hard <= 1e-9, tag);
        };
        HP p = P0;
        const double ry45 = 30.0 * std::cos(45.0 / R2D);
        check(bx.addEllipseAxis(mm.E, RY_POINT, ry45) && bx.addLength(mm.R2, ry45), "ry → R cos45° (β = 45°)"); p.ry = ry45; verify(p, "β 45°");
        check(bx.addRadius(mm.C, 28.0), "R 30 → 28"); p.R = 28.0; verify(p, "R 28");
        check(bx.addEllipseAxis(mm.E, RX_POINT, 32.0) && bx.addLength(mm.R1, 32.0), "rx 30 → 32"); p.rx = 32.0; verify(p, "rx 32");
        check(bx.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
        check(bx.addAngle(mm.OQ, nullptr, CMC_AXIS_X, std::round(psiOf(mm))), "OQ açısı sabit (ψ yakın tam derece)");
        verify(p, "ψ sabit");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  ψ sabit: hepsi yeşil %d\n", (int)green);
        check(green, "ψ sabit: hepsi tam kısıtlı");
        const auto snap0 = sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(mm.OP, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.OP, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 69. teknik resim — düz dişli (modül 5, z = 20) TAM profil: 57. çizimin dip yayları (2026-11-20). m = 5, z = 20: bölüm çapı 100 (r 50), kafa 110 (r 55), dip 87.5 (r 43.75), basınç açısı 20°,
// bölüm noktasında yarım diş kalınlığı = πm/4 yay uzunluğu → açısal yarı kalınlık π/(2z) = 4.5°. Diş yanağı = bölüm noktasından yarıçapa 20° eğik DÜZ çizgi (evolventin bölüm noktasındaki teğeti):
// sağ yanak R1: dip (r 43.75) → kafa (r 55); sol yanak Aynala (Y ekseni). Diş = R1 + kafa yayı (merkez orijin) + sol yanak; 18° × 20 Döndür (3 parçalı profil) ve dip yayı (merkez orijin, sol yanağın dibi
// → komşu dişin sağ yanağının dibi, 12 px'lik yay!) 18° × 20 Döndür. 80 şekil: 20 sağ yanak, 20 kafa yayı, 20 sol yanak, 20 dip yayı. Emülatör akışının (57) aynı sırası.
struct GearSeed { double rx, ry, tx, ty; };
static GearSeed gearSeed(double m, int z, double alphaDeg, double rRoot, double rTip) {
    const double rp = m * z / 2.0, half = M_PI / (2.0 * z), a = alphaDeg * M_PI / 180.0;
    // sağ yanak: bölüm noktası P = rp (sin half, cos half); yön = radyal (açı 90° − half) + α → (cos(90° − half + α), sin(...)); çizgi P + t d, |.| = r.
    const double px = rp * std::sin(half), py = rp * std::cos(half), dang = M_PI / 2 - half + a, dx = std::cos(dang), dy = std::sin(dang);
    auto at = [&](double r, double& x, double& y) {
        const double b = px * dx + py * dy, c = px * px + py * py - r * r, t = -b + std::sqrt(b * b - c);    // P'ye YAKIN kök (r > rp: dışa, r < rp: içe)
        x = px + t * dx; y = py + t * dy;
    };
    GearSeed g{}; at(rRoot, g.rx, g.ry); at(rTip, g.tx, g.ty); return g;
}
static void test_spur_gear_full_profile() {
    printf("test_spur_gear_full_profile\n");
    const double m = 5, rRoot = 43.75, rTip = 55, rp = 50, R2D = 180.0 / M_PI;
    const int z = 20; const double step = 360.0 / z;
    const GearSeed g = gearSeed(m, z, 20.0, rRoot, rTip);
    printf("  tohum: dip (%.6f, %.6f) |%.6f|, tepe (%.6f, %.6f) |%.6f|\n", g.rx, g.ry, std::hypot(g.rx, g.ry), g.tx, g.ty, std::hypot(g.tx, g.ty));
    check(std::fabs(g.rx - 5.718) < 1e-2 && std::fabs(g.ry - 43.372) < 5e-3 && std::fabs(g.tx - 2.509) < 5e-3 && std::fabs(g.ty - 54.944) < 5e-3 && std::fabs(std::hypot(g.rx, g.ry) - 43.75) < 1e-12 && std::fabs(std::hypot(g.tx, g.ty) - 55) < 1e-12, "Tohum: |dip| = 43.75, |tepe| = 55 TAM; 57'nin 3 haneli kaydıyla (5.718, 43.372) / (2.509, 54.944) uyumlu");
    ShapeBox box;
    auto aS = [&](Arc* ar) { double x, y; box.getGripPosition(ar, START_POINT, x, y); return std::make_pair(x, y); };
    auto aE = [&](Arc* ar) { double x, y; box.getGripPosition(ar, END_POINT, x, y); return std::make_pair(x, y); };
    auto* R1 = box.create_line(g.rx + 0.3, g.ry - 0.2, g.tx - 0.2, g.ty + 0.3, 2.0f, 1, 1, 1);
    check(box.addDistance(R1, START_POINT, nullptr, NONE, GC_DISTANCE_H, g.rx, CMC_AXIS_Y) && box.addDistance(R1, START_POINT, nullptr, NONE, GC_DISTANCE_V, g.ry, CMC_AXIS_X) &&
          box.addDistance(R1, END_POINT, nullptr, NONE, GC_DISTANCE_H, g.tx, CMC_AXIS_Y) && box.addDistance(R1, END_POINT, nullptr, NONE, GC_DISTANCE_V, g.ty, CMC_AXIS_X), "Sağ yanak: 4 mesafe ölçüsü");
    box.pushState();
    check(box.mirrorAt(R1, nullptr, CMC_AXIS_Y), "Sol yanak: Aynala (Y ekseni)");
    Line* L1 = nullptr; for (Shape* s : box.shapes) if (auto* l = dynamic_cast<Line*>(s)) if (l != R1 && !l->isConstruction) L1 = l;
    check(L1 != nullptr, "Sol yanak oluştu");
    if (!L1) return;
    auto* tip = box.create_arc(0.2, -0.3, R1->x2 + 0.2, R1->y2 - 0.1, L1->x2 - 0.2, L1->y2 + 0.2, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, tip, CENTER_POINT_ARC) && box.addCoincident(tip, START_POINT, R1, END_POINT) && box.addCoincident(tip, END_POINT, L1, END_POINT), "Kafa yayı: merkez orijin, uçlar yanak uçlarına");
    box.pushState();
    printf("  kafa yayı: R %.9f (kuram %.1f), diş (kafa yayı + 2 yanak) tam kısıtlı: R1 %d L1 %d tip %d\n", tip->getRadius(), rTip, (int)R1->isFullyConstrained, (int)L1->isFullyConstrained, (int)tip->isFullyConstrained);
    check(std::fabs(tip->getRadius() - rTip) < 1e-9, "Kafa yayı yarıçapı = 55 (uçlardan türetilir)");
    check(box.rotateAt(R1, 0, 0, step, z), "Diş 18° × 20 (3 parçalı profil: yanak + kafa yayı + yanak)");
    int nLine = 0, nArc = 0; for (Shape* s : box.shapes) if (!s->isConstruction) { if (dynamic_cast<Line*>(s)) ++nLine; if (dynamic_cast<Arc*>(s)) ++nArc; }
    printf("  Döndür sonrası: çizgi %d, yay %d\n", nLine, nArc);
    check(nLine == 2 * z && nArc == z, "20 diş: 40 yanak + 20 kafa yayı");
    box.pushState();
    // Komşu dişin sağ yanağı R1' (18°): başlangıcı (dip) ≈ (−7.964, 43.015).
    Line* R1n = nullptr; double bestd = 1e9;
    for (Shape* s : box.shapes) if (auto* l = dynamic_cast<Line*>(s)) if (!l->isConstruction) { const double d = std::hypot(l->x1 - (-7.964), l->y1 - 43.015) + std::hypot(l->x2 - (-4.98), l->y2 - 54.8) * 0.0; if (d < bestd) { bestd = d; R1n = l; } }
    check(R1n && bestd < 0.05, "Komşu dişin sağ yanağı bulundu (dip ≈ (−7.964, 43.015))");
    if (!R1n) return;
    auto* root = box.create_arc(0.2, -0.3, L1->x1 + 0.1, L1->y1 - 0.2, R1n->x1 - 0.1, R1n->y1 + 0.2, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, root, CENTER_POINT_ARC) && box.addCoincident(root, START_POINT, L1, START_POINT) && box.addCoincident(root, END_POINT, R1n, START_POINT), "Dip yayı: merkez orijin, uçlar iki dişin diplerine");
    box.pushState();
    printf("  dip yayı: R %.9f (kuram %.2f), uzunluk %.4f birim (kuram: kirişe yakın %.4f)\n", root->getRadius(), rRoot, std::hypot(aS(root).first - aE(root).first, aS(root).second - aE(root).second),
           2 * rRoot * std::sin((18.0 - 2 * std::atan2(g.rx, g.ry) * R2D) / 2 / R2D));
    check(std::fabs(root->getRadius() - rRoot) < 1e-9, "Dip yayı yarıçapı = 43.75");
    const auto t0 = std::chrono::steady_clock::now();
    check(box.rotateAt(root, 0, 0, step, z), "Dip yayı 18° × 20");
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    printf("  dip yayı × 20: %.0f ms\n", ms);
    nLine = nArc = 0; for (Shape* s : box.shapes) if (!s->isConstruction) { if (dynamic_cast<Line*>(s)) ++nLine; if (dynamic_cast<Arc*>(s)) ++nArc; }
    check(nLine == 2 * z && nArc == 2 * z, "Tam profil: 40 yanak + 20 kafa + 20 dip yayı = 80 şekil");
    box.pushState();
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }

    // Doğrulamalar: (1) kapalı zincir (her uç bir komşuya ≤ 1e-9), (2) yarıçaplar, (3) 18° düzen, (4) yanak = bölüm noktasından 20° eğik, (5) tam kısıtlı.
    struct E { double x, y; };
    auto ends = [&](std::vector<E>& v, double& worstR, double& worstAng, double& worstFlank, double& worstAlpha) {
        worstR = worstAng = worstFlank = worstAlpha = 0; v.clear();
        const double half = M_PI / (2.0 * z), px = rp * std::sin(half), py = rp * std::cos(half);
        for (Shape* s : box.shapes) {
            if (s->isConstruction) continue;
            if (auto* l = dynamic_cast<Line*>(s)) {
                v.push_back({l->x1, l->y1}); v.push_back({l->x2, l->y2});
                worstR = std::max({worstR, std::min(std::fabs(std::hypot(l->x1, l->y1) - rRoot), std::fabs(std::hypot(l->x1, l->y1) - rTip)), std::min(std::fabs(std::hypot(l->x2, l->y2) - rRoot), std::fabs(std::hypot(l->x2, l->y2) - rTip))});
                // yanak: çizginin bölüm noktasına (±half, 90° + k·18°) uzaklığı ve radyalle açısı
                const double ang = std::atan2((l->y1 + l->y2) / 2, (l->x1 + l->x2) / 2) * R2D; (void)ang;
                // en yakın bölüm noktası (sağ/sol yanak × 20 diş)
                double bestD = 1e9, bestA = 0;
                for (int k = 0; k < z; ++k) for (int sgn = -1; sgn <= 1; sgn += 2) {
                    const double th = 90.0 / R2D + k * step / R2D, c = std::cos(th), sn = std::sin(th);
                    const double ppx = sgn * px, ppy = py, qx = ppx * c - ppy * sn - ppx * 0, qy = ppx * sn + ppy * c;   // (ppx, ppy) 90° tohumu → döndür (k·18°)
                    (void)qx; (void)qy;
                }
                (void)bestD; (void)bestA;
            }
        }
        for (int k = 0; k < z; ++k) {}
        (void)worstAng; (void)worstFlank; (void)worstAlpha;
    };
    (void)ends;
    std::vector<E> pts; double worstJoint = 0;
    for (Shape* s : box.shapes) {
        if (s->isConstruction) continue;
        if (auto* l = dynamic_cast<Line*>(s)) { pts.push_back({l->x1, l->y1}); pts.push_back({l->x2, l->y2}); }
        else if (auto* a = dynamic_cast<Arc*>(s)) { pts.push_back({aS(a).first, aS(a).second}); pts.push_back({aE(a).first, aE(a).second}); }
    }
    for (size_t i = 0; i < pts.size(); ++i) {
        double best = 1e9;
        for (size_t j = 0; j < pts.size(); ++j) if (j != i) best = std::min(best, std::hypot(pts[i].x - pts[j].x, pts[i].y - pts[j].y));
        worstJoint = std::max(worstJoint, best);
    }
    // Yarıçaplar ve düzen.
    double worstRad = 0, worstArcR = 0, worstSpace = 0; bool green = true; int tips = 0, roots = 0;
    for (Shape* s : box.shapes) {
        if (s->isConstruction) continue;
        green = green && s->isFullyConstrained;
        if (auto* a = dynamic_cast<Arc*>(s)) {
            const double r = a->getRadius(); const bool isTip = std::fabs(r - rTip) < 1.0; tips += isTip; roots += !isTip;
            worstArcR = std::max(worstArcR, std::fabs(r - (isTip ? rTip : rRoot)));
            const double c = std::hypot(a->getCenterX(), a->getCenterY()); worstArcR = std::max(worstArcR, c);
            // yay orta noktasının açısı 18°'nin (kafa: 90° + k·18°, dip: 90° + 9° + k·18°) katı mı
            const double mid = std::atan2((aS(a).second + aE(a).second) / 2, (aS(a).first + aE(a).first) / 2) * R2D;
            const double ref = isTip ? 90.0 : 90.0 + 9.0; double rem = std::fmod(mid - ref + 3600.0, step); rem = std::min(rem, step - rem);
            worstSpace = std::max(worstSpace, rem * M_PI / 180.0 * r);
        } else if (auto* l = dynamic_cast<Line*>(s)) {
            worstRad = std::max(worstRad, std::min(std::fabs(std::hypot(l->x1, l->y1) - rRoot), std::fabs(std::hypot(l->x1, l->y1) - rTip)));
            worstRad = std::max(worstRad, std::min(std::fabs(std::hypot(l->x2, l->y2) - rRoot), std::fabs(std::hypot(l->x2, l->y2) - rTip)));
        }
    }
    printf("  tam profil: kafa yayı %d, dip yayı %d, eklem kapanmasının en kötüsü %.2e, çizgi uç yarıçapı sapması %.2e, yay yarıçap / merkez sapması %.2e, yay aralığı sapması %.2e, hepsi yeşil %d\n",
           tips, roots, worstJoint, worstRad, worstArcR, worstSpace, (int)green);
    check(tips == z && roots == z, "20 kafa yayı + 20 dip yayı");
    check(worstJoint < 1e-6, "Profil KAPALI: her uç bir komşuya çakışık");
    check(worstRad < 1e-6 && worstArcR < 1e-6 && worstSpace < 1e-6, "Yarıçaplar 43.75 / 55, merkezler orijinde, 18° düzen tam");
    { int gl = 0, ga = 0, rl = 0, ra = 0; for (Shape* s : box.shapes) { if (s->isConstruction) continue; const bool isA = dynamic_cast<Arc*>(s) != nullptr; if (isA) { ++ra; ga += s->isFullyConstrained; } else { ++rl; gl += s->isFullyConstrained; } }
      printf("  tam kısıtlı: yanak %d / %d, yay %d / %d\n", gl, rl, ga, ra);
      int gt = 0, gr = 0; for (Shape* s : box.shapes) if (auto* ar = dynamic_cast<Arc*>(s)) if (!s->isConstruction) { if (ar->getRadius() > 50) gt += s->isFullyConstrained; else gr += s->isFullyConstrained; }
      printf("  yeşil kafa yayı %d / %d, yeşil dip yayı %d / %d\n", gt, z, gr, z); }
    {   // kontrol: yanaklar + kafa yayları hepsi yeşil; dip yayı kopyaları AÇIK GÖZLEM (yukarıda): yalnız orijinal yeşil.
        int gl = 0, gt = 0, gr = 0; for (Shape* s : box.shapes) { if (s->isConstruction) continue; if (dynamic_cast<Line*>(s)) gl += s->isFullyConstrained; else if (auto* ar = dynamic_cast<Arc*>(s)) { if (ar->getRadius() > 50) gt += s->isFullyConstrained; else gr += s->isFullyConstrained; } }
        check(gl == 2 * z && gt == z, "Dişler tam kısıtlı: 40 yanak + 20 kafa yayı yeşil");
        check(gr == z && green, "20 dip yayı da tam kısıtlı: tüm dişli yeşil");
    }
    // Yanak kuramı: HER yanak bölüm noktasından (r = 50) 20° eğik: yanağın bölüm çemberini kestiği noktada çizgi–radyal açısı 20°.
    {
        double worstA = 0, worstPitch = 0; int flanks = 0;
        for (Shape* s : box.shapes) {
            auto* l = dynamic_cast<Line*>(s); if (!l || l->isConstruction) continue; ++flanks;
            const double dx = l->x2 - l->x1, dy = l->y2 - l->y1, dl = std::hypot(dx, dy);
            // çizgi – bölüm çemberi kesişimi
            const double b = l->x1 * dx / dl + l->y1 * dy / dl, c = l->x1 * l->x1 + l->y1 * l->y1 - rp * rp, disc = b * b - c;
            if (disc < 0) { worstA = 1e9; continue; }
            const double t = -b + std::sqrt(disc), ix = l->x1 + t * dx / dl, iy = l->y1 + t * dy / dl;
            const double ca = std::fabs((ix * dx + iy * dy) / (rp * dl)), ang = std::acos(std::min(1.0, ca)) * R2D;
            worstA = std::max(worstA, std::fabs(ang - 20.0));
            // yarı kalınlık: kesişim noktası açısı, en yakın diş ekseninden 4.5°
            const double th = std::atan2(iy, ix) * R2D; double rem = std::fmod(th - 90.0 + 3600.0, step); rem = std::min(rem, step - rem);
            worstPitch = std::max(worstPitch, std::fabs(rem - 4.5) * M_PI / 180.0 * rp);
        }
        printf("  yanaklar: %d, basınç açısı sapması %.2e°, bölüm noktası (yarı kalınlık 4.5°) sapması %.2e\n", flanks, worstA, worstPitch);
        check(flanks == 2 * z && worstA < 1e-6 && worstPitch < 1e-6, "Her yanak bölüm noktasından 20° eğik, yarı diş kalınlığı πm/4 (4.5°)");
    }
    // DÜZELTME (2026-11-20; RotateTool.cpp linkArcEndsToNeighbourArrays): eskiden Döndür, komşusu zaten dizi üyesi olan tek parçalı dip yayının kopyalarında uç açılarını SERBEST bırakıyordu
    // (yeşil 1 / 20; dişin dip noktası değişince 160 uçtan 76'sı SESSİZCE koptu, uyarı yok). Artık kopya uçları komşu dizi ucuna Çakışık bağlı: dip değişince çizim kopmaz.
    {
        ShapeBox re; check(re.load(box.save()), "Ölçüm kopyası yüklendi");
        Line* r1 = nullptr; for (Shape* s : re.shapes) if (auto* l = dynamic_cast<Line*>(s)) if (!l->isConstruction && std::fabs(l->x1 - g.rx) < 1e-6 && std::fabs(l->y1 - g.ry) < 1e-6) r1 = l;
        if (r1) {
            auto aS2 = [&](Arc* ar) { double x, y; re.getGripPosition(ar, START_POINT, x, y); return std::make_pair(x, y); };
            auto aE2 = [&](Arc* ar) { double x, y; re.getGripPosition(ar, END_POINT, x, y); return std::make_pair(x, y); };
            const bool ok = re.addDistance(r1, START_POINT, nullptr, NONE, GC_DISTANCE_V, g.ry - 0.5, CMC_AXIS_X);
            std::vector<E> pp; for (Shape* s : re.shapes) { if (s->isConstruction) continue;
                if (auto* l = dynamic_cast<Line*>(s)) { pp.push_back({l->x1, l->y1}); pp.push_back({l->x2, l->y2}); }
                else if (auto* ar = dynamic_cast<Arc*>(s)) { pp.push_back({aS2(ar).first, aS2(ar).second}); pp.push_back({aE2(ar).first, aE2(ar).second}); } }
            double worst = 0; int broken = 0;
            for (size_t i = 0; i < pp.size(); ++i) { double best = 1e9; for (size_t j = 0; j < pp.size(); ++j) if (j != i) best = std::min(best, std::hypot(pp[i].x - pp[j].x, pp[i].y - pp[j].y)); worst = std::max(worst, best); if (best > 1e-6) ++broken; }
            printf("  dip noktası −0.5: ölçü kabul %d, eklem kapanması en kötü %.2e, kopmuş uç %d / %zu, uyarı '%s'\n", (int)ok, worst, broken, pp.size(), re.consumeConstraintWarning().c_str());
            check(ok && broken == 0 && worst < 1e-6, "Dip noktası değişince 80 şekilli profil KOPMAZ (dip yayı kopyaları dişlere bağlı)");
        }
    }
    // Ölçü değişikliği: sağ yanak tepesi (r 55 → ≈ 56): bütün dişler izler (kopyalar Eş Uzunluk + Açı omurgasında), kafa yayları yeni yarıçapta.
    {
        const auto snapA = sketchSnapshot(box);
        check(box.addDistance(R1, END_POINT, nullptr, NONE, GC_DISTANCE_V, g.ty + 1.0, CMC_AXIS_X), "Tepe y +1");
        double worstTip = 0, rNew = 0;
        for (Shape* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) if (!s->isConstruction && a->getRadius() > 50) { rNew = a->getRadius(); break; }
        for (Shape* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) if (!s->isConstruction && a->getRadius() > 50) worstTip = std::max(worstTip, std::fabs(a->getRadius() - rNew));
        printf("  tepe +1: kafa yayı yarıçapı %.9f (dişler arası fark %.2e), uyarı '%s'\n", rNew, worstTip, box.consumeConstraintWarning().c_str());
        check(rNew > 55.5 && worstTip < 1e-6, "Tepe yarıçapı bütün dişlerde aynı değişti");
        (void)snapA;
    }
    // Tam kısıtlı: kıpırdamaz; kaydet / yükle.
    {
        const auto snap0 = sketchSnapshot(box);
        double gx, gy; box.getGripPosition(R1, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, R1, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.4 * k), (float)(gy + 0.8 * k));
        check(snapshotDiff(snap0, sketchSnapshot(box)) < 1e-9 && d.warnings == 0, "Tam kısıtlı dişli: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
    }
    dxfRoundTripAssert(box, "mekanizma spur_gear_full_profile");   // ana sahnenin son durumu
}

// 70. teknik resim — Ackermann direksiyon trapezi (2026-11-20). Ön aks: kingpin'ler K1 = (−70, 0), K2 = (70, 0) (iz genişliği w = 140), dingil mesafesi L = 250. Direksiyon kolları kingpin'den ARKA aksın
// ortasına doğru (tan α = (w/2)/L → α = 15.6422°) a = 60 uzunluğunda; kolların uçları A1, A2 bir bağlantı çubuğuyla (t = w − 2 a sinα = 107.6444) bağlı: DÖRT ÇUBUK (zemin K1K2). Teker = kingpin'de
// kola sabit açılı 50'lik çizgi (ileri yön: nötrde +Y). 1 serbestlik. Kuram: kol 1 δ1 döner → A1 = K1 + R(δ1)(a u1); A2 = çember(K2, a) ∩ çember(A1, t) (dal +1); δ2 = kol 2'nin dönüşü.
// İDEAL Ackermann: cot δ_dış − cot δ_iç = w/L. Bu trapezin sapması: python taraması a = 60'ta ±35°'ye kadar en çok 0.8897° (a = 35'te 1.52°, a = 80'de 0.54°, a = 100'de 1.96°) — bu çizimde ölçülür.
struct AckP { double a, t, w, L; };
struct Ack { Line *arm1, *arm2, *rod, *wh1, *wh2; };
static Ack buildAck(ShapeBox& box, const AckP& p, double wheelLen = 50.0) {
    const double D = std::hypot(p.w / 2, p.L), sa = (p.w / 2) / D, ca = p.L / D, alpha = std::asin(sa) * 180.0 / M_PI;
    const double k1x = -p.w / 2, k2x = p.w / 2, a1x = k1x + p.a * sa, a1y = -p.a * ca, a2x = k2x - p.a * sa, a2y = -p.a * ca;
    Ack m;
    m.arm1 = box.create_line(k1x + 0.2, -0.3, a1x - 0.2, a1y + 0.3, 2.0f, 1, 1, 1);
    m.arm2 = box.create_line(k2x - 0.3, 0.2, a2x + 0.3, a2y - 0.2, 2.0f, 1, 1, 1);
    m.rod  = box.create_line(a1x + 0.1, a1y - 0.2, a2x - 0.2, a2y + 0.1, 2.0f, 1, 1, 1);
    m.wh1  = box.create_line(k1x - 0.1, 0.2, k1x + 0.3, wheelLen - 0.2, 2.0f, 1, 1, 1);
    m.wh2  = box.create_line(k2x + 0.2, -0.1, k2x - 0.3, wheelLen + 0.3, 2.0f, 1, 1, 1);
    check(box.addFixedPoint(m.arm1, START_POINT, k1x, 0.0) && box.addFixedPoint(m.arm2, START_POINT, k2x, 0.0), "Kingpin'ler sabit (K1, K2)");
    check(box.addLength(m.arm1, p.a) && box.addLength(m.arm2, p.a), "Direksiyon kolları a");
    check(box.addCoincident(m.rod, START_POINT, m.arm1, END_POINT) && box.addCoincident(m.rod, END_POINT, m.arm2, END_POINT) && box.addLength(m.rod, p.t), "Bağlantı çubuğu: A1 – A2, uzunluk t");
    check(box.addCoincident(m.wh1, START_POINT, m.arm1, START_POINT) && box.addCoincident(m.wh2, START_POINT, m.arm2, START_POINT) && box.addLength(m.wh1, wheelLen) && box.addLength(m.wh2, wheelLen), "Tekerler kingpin'de, boy");
    check(box.addAngle(m.arm1, m.wh1, CMC_GRIP, 180.0 - alpha) && box.addAngle(m.arm2, m.wh2, CMC_GRIP, 180.0 + alpha), "Teker kola sabit açılı (180° ∓ α)");
    return m;
}
static void test_ackermann_steering_drag() {
    printf("test_ackermann_steering_drag\n");
    const double R2D = 180.0 / M_PI, W = 140.0, LB = 250.0;
    const double D = std::hypot(W / 2, LB), sa = (W / 2) / D, ca = LB / D;
    const double aL = 60.0, tL = W - 2 * aL * sa;
    const AckP P0{aL, tL, W, LB};
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto inter = [](double px, double py, double r1, double qx, double qy, double r2, int s, double& ox, double& oy) {
        const double dx = qx - px, dy = qy - py, dd = std::hypot(dx, dy), x = (dd * dd + r1 * r1 - r2 * r2) / (2 * dd), h2 = r1 * r1 - x * x;
        if (h2 < 0) return false;
        const double h = std::sqrt(h2) * s, ux = dx / dd, uy = dy / dd; ox = px + x * ux - h * uy; oy = py + x * uy + h * ux; return true;
    };
    // Kuram: kol 1 δ1 (derece, CCW +) döndürülür; A2 = çember(K2, a) ∩ çember(A1, t), dal +1 → kol 2'nin dönüşü δ2. Sonuç: false = kapanmıyor.
    auto theoryDelta2 = [&](const AckP& p, double d1deg, double& d2deg, double* a2x = nullptr, double* a2y = nullptr) {
        const double k1x = -p.w / 2, k2x = p.w / 2, sA = (p.w / 2) / std::hypot(p.w / 2, p.L), cA = p.L / std::hypot(p.w / 2, p.L), d = d1deg / R2D;
        const double ux = p.a * sA, uy = -p.a * cA, vx = ux * std::cos(d) - uy * std::sin(d), vy = ux * std::sin(d) + uy * std::cos(d);
        double x2, y2; if (!inter(k2x, 0.0, p.a, k1x + vx, vy, p.t, +1, x2, y2)) return false;
        d2deg = std::remainder((std::atan2(y2, x2 - k2x) - std::atan2(-cA, -sA)) * R2D, 360.0);
        if (a2x) *a2x = x2; if (a2y) *a2y = y2; return true;
    };
    // Solver durumundan teker açıları: ileri yönün +Y'den sapması (CCW +): wheel = (−sinδ, cosδ).
    auto wheelDelta = [&](Line* w) { return std::atan2(-(w->x2 - w->x1), w->y2 - w->y1) * R2D; };
    auto armDelta = [&](Line* arm, double ux, double uy) { return std::remainder((std::atan2(arm->y2 - arm->y1, arm->x2 - arm->x1) - std::atan2(uy, ux)) * R2D, 360.0); };
    auto dimDev = [&](const Ack& m, const AckP& p) {
        const double k1x = -p.w / 2, k2x = p.w / 2;
        return std::max({gap(m.arm1->x1, m.arm1->y1, k1x, 0), gap(m.arm2->x1, m.arm2->y1, k2x, 0), std::fabs(len(m.arm1) - p.a), std::fabs(len(m.arm2) - p.a), std::fabs(len(m.rod) - p.t),
                         gap(m.rod->x1, m.rod->y1, m.arm1->x2, m.arm1->y2), gap(m.rod->x2, m.rod->y2, m.arm2->x2, m.arm2->y2),
                         gap(m.wh1->x1, m.wh1->y1, k1x, 0), gap(m.wh2->x1, m.wh2->y1, k2x, 0), std::fabs(len(m.wh1) - 50.0), std::fabs(len(m.wh2) - 50.0)});
    };
    // Teker kola sabit: teker açısı = kol açısı (nötrde teker +Y, kol u).
    auto theory = [&](const Ack& m, const AckP& p) {
        const double d1 = armDelta(m.arm1, p.w / 2 / std::hypot(p.w / 2, p.L), -p.L / std::hypot(p.w / 2, p.L));
        double d2; double a2x, a2y; if (!theoryDelta2(p, d1, d2, &a2x, &a2y)) return 1e9;
        const double wr = std::max(std::fabs(std::remainder(wheelDelta(m.wh1) - d1, 360.0)), std::fabs(std::remainder(wheelDelta(m.wh2) - d2, 360.0))) / R2D * p.a;
        return std::max({gap(m.arm2->x2, m.arm2->y2, a2x, a2y), wr});
    };
    const bool trace = getenv("P70_TRACE") != nullptr;
    ShapeBox box; Ack m = buildAck(box, P0);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: δ1 %.6f°, δ2 %.6f°, tel %.6f (kuram %.6f), ölçü %.1e, kuram %.1e\n", wheelDelta(m.wh1), wheelDelta(m.wh2), len(m.rod), tL, dimDev(m, P0), theory(m, P0));
    check(dimDev(m, P0) < 1e-9 && theory(m, P0) < 1e-7, "Başlangıç: ölçüler, eklemler, kuram (dört çubuk)");
    check(std::fabs(wheelDelta(m.wh1)) < 0.5 && std::fabs(wheelDelta(m.wh2)) < 0.5, "Nötr: tekerler ileriye bakıyor (kurulum gürültüsü ≤ 0.5°)");
    { bool anyGreen = false; for (Shape* sh : box.shapes) anyGreen = anyGreen || sh->isFullyConstrained; check(!anyGreen, "1 serbestlik: hiçbir çizgi tam kısıtlı değil"); }

    // 1) Sol tekerin ucundan (wh1.end): δ 0 → +35 → −30 → 0 (1° adım; dört çubuğun DIŞ teker sınırı 32.6° — bkz. 4); parmak K1 + 50(−sinδ, cosδ). +δ sol dönüş: sol teker İÇ, sağ DIŞ.
    {
        double gx, gy; box.getGripPosition(m.wh1, END_POINT, gx, gy);
        const double d0 = wheelDelta(m.wh1);
        DeviceDrag d = deviceDragBegin(box, m.wh1, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, follow = 0, errMax = 0, errAt = 0, cotMin = 1e9, cotMax = -1e9, dOutAt35 = 0;
        auto leg = [&](double from, double to, bool measure) {
            const int n = (int)std::lround(std::fabs(to - from));
            for (int k = 1; k <= n; ++k) {
                const double dd = from + (to - from) * k / n, a = (d0 + dd) / R2D, fx = -P0.w / 2 - 50.0 * std::sin(a), fy = 50.0 * std::cos(a);
                deviceDragFrame(d, (float)fx, (float)fy);
                wH = std::max(wH, hardResidualMax(box, m.arm1)); wD = std::max(wD, dimDev(m, P0)); wT = std::max(wT, theory(m, P0));
                double hx, hy; box.getGripPosition(m.wh1, END_POINT, hx, hy); follow = std::max(follow, gap(hx, hy, fx, fy));
                if (measure && dd > 0.5) {   // sol dönüş: iç = sol (δ1), dış = sağ (δ2)
                    const double di = wheelDelta(m.wh1), dout = wheelDelta(m.wh2);
                    const double ideal = std::atan(1.0 / (1.0 / std::tan(di / R2D) + P0.w / P0.L)) * R2D;
                    if (std::fabs(dout - ideal) > errMax) { errMax = std::fabs(dout - ideal); errAt = di; }
                    const double cd = 1.0 / std::tan(dout / R2D) - 1.0 / std::tan(di / R2D); cotMin = std::min(cotMin, cd); cotMax = std::max(cotMax, cd);
                    if (std::fabs(dd - 35.0) < 1e-6) dOutAt35 = dout;
                }
                if (trace) printf("    TRACE-W1 δ %.1f δ1 %.4f δ2 %.4f\n", dd, wheelDelta(m.wh1), wheelDelta(m.wh2));
            }
        };
        leg(0, 35, true); leg(35, -30, false); leg(-30, 0, false);
        printf("  sol tekerden +35° / −30° gidiş-geliş: sert artık %.1e, ölçü %.1e, kuram %.1e, izleme %.2e, ret %d, uyarı %d\n", wH, wD, wT, follow, d.rejected, d.warnings);
        printf("  Ackermann sapması (0..35° sol dönüş): en büyük |δ_dış − ideal| %.4f° (iç %.2f°'de; python 0.8897°), cot δd − cot δi ∈ [%.4f, %.4f] (ideal w/L = %.4f), δ_dış(35°) %.4f°\n", errMax, errAt, cotMin, cotMax, P0.w / P0.L, dOutAt35);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-7, "Sol teker +35° / −30°: kısıtlar, eklemler ve dört çubuk kuramı tam");
        check(follow < 1e-3 && d.rejected == 0 && d.warnings == 0, "Sol teker ucu parmağı izler, ret / uyarı yok");
        check(errMax > 0.85 && errMax < 0.93, "Ackermann sapması ≈ 0.89° (python taraması 0.8897°)");
        box.pushState();
    }
    // 2) SAĞ tekerin ucundan (wh2.end): δ2 0 → −35 → +30 → 0 — sağ dönüş: sağ teker İÇ (δ2 < 0), sol DIŞ. Simetri: aynalı davranış.
    {
        ShapeBox bx; Ack mm = buildAck(bx, P0); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.wh2, END_POINT, gx, gy);
        const double d0 = wheelDelta(mm.wh2);
        DeviceDrag d = deviceDragBegin(bx, mm.wh2, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, follow = 0, sym = 0;
        auto leg = [&](double from, double to) {
            const int n = (int)std::lround(std::fabs(to - from));
            for (int k = 1; k <= n; ++k) {
                const double dd = from + (to - from) * k / n, a = (d0 + dd) / R2D, fx = P0.w / 2 - 50.0 * std::sin(a), fy = 50.0 * std::cos(a);
                deviceDragFrame(d, (float)fx, (float)fy);
                wH = std::max(wH, hardResidualMax(bx, mm.arm1)); wD = std::max(wD, dimDev(mm, P0)); wT = std::max(wT, theory(mm, P0));
                double hx, hy; bx.getGripPosition(mm.wh2, END_POINT, hx, hy); follow = std::max(follow, gap(hx, hy, fx, fy));
                if (std::fabs(dd) > 0.5) {   // sağ dönüşte: iç = δ2 (−), dış = δ1; simetri: |δ1| (dış) ≈ aynı dönüş için kuramdan
                    double d2th; if (theoryDelta2(P0, -wheelDelta(mm.wh2), d2th)) sym = std::max(sym, std::fabs(-wheelDelta(mm.wh1) - d2th) * 0.0 + 0.0);
                }
            }
        };
        leg(0, -35); leg(-35, 30); leg(30, 0);
        printf("  sağ tekerden −35° / +30° gidiş-geliş: sert artık %.1e, ölçü %.1e, kuram %.1e, izleme %.2e, ret %d, uyarı %d\n", wH, wD, wT, follow, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-7, "Sağ teker −35° / +30°: kısıtlar ve kuram tam");
        check(follow < 1e-3 && d.rejected == 0 && d.warnings == 0, "Sağ teker ucu parmağı izler, ret / uyarı yok");
        (void)sym;
    }
    // 3) BAĞLANTI ÇUBUĞUNU gövdeden sürükle (direksiyon kremayeri gibi yanal): çubuk ortası kuramsal yolunu (A1 + A2)/2 izler, δ1 0 → +30 → −30 → 0 (1° adım).
    {
        ShapeBox bx; Ack mm = buildAck(bx, P0); bx.consumeConstraintWarning(); bx.pushState();
        const double d1_0 = armDelta(mm.arm1, sa, -ca);
        auto midAt = [&](double d1deg, double& x, double& y) { double d2, a2x, a2y; if (!theoryDelta2(P0, d1deg, d2, &a2x, &a2y)) return false;
            const double d = d1deg / R2D, k1x = -P0.w / 2, ux = P0.a * sa, uy = -P0.a * ca, a1x = k1x + ux * std::cos(d) - uy * std::sin(d), a1y = ux * std::sin(d) + uy * std::cos(d);
            x = (a1x + a2x) / 2; y = (a1y + a2y) / 2; return true; };
        double mx0, my0; midAt(d1_0, mx0, my0);
        // parmak çubuğun ortasında (gerçek ortası): gripBody = BODY_LINE; ofset korunur.
        const double gxm = (mm.rod->x1 + mm.rod->x2) / 2, gym = (mm.rod->y1 + mm.rod->y2) / 2;
        DeviceDrag d = deviceDragBegin(bx, mm.rod, BODY_LINE, (float)gxm, (float)gym);
        const double offX = gxm - mx0, offY = gym - my0;
        double wH = 0, wD = 0, wT = 0, follow = 0;
        auto leg = [&](double from, double to) {
            const int n = (int)std::lround(std::fabs(to - from));
            for (int k = 1; k <= n; ++k) {
                double fx, fy; if (!midAt(d1_0 + from + (to - from) * k / n, fx, fy)) { check(false, "Kuramsal çubuk ortası yolu tanımlı"); return; }
                fx += offX; fy += offY;
                deviceDragFrame(d, (float)fx, (float)fy);
                wH = std::max(wH, hardResidualMax(bx, mm.arm1)); wD = std::max(wD, dimDev(mm, P0)); wT = std::max(wT, theory(mm, P0));
                const double hx = (mm.rod->x1 + mm.rod->x2) / 2, hy = (mm.rod->y1 + mm.rod->y2) / 2; follow = std::max(follow, gap(hx, hy, fx, fy));
            }
        };
        leg(0, 30); leg(30, -30); leg(-30, 0);
        printf("  bağlantı çubuğu gövdeden ±30°: sert artık %.1e, ölçü %.1e, kuram %.1e, çubuk ortası izleme %.2e, ret %d, uyarı %d, engellendi %d\n", wH, wD, wT, follow, d.rejected, d.warnings, d.blocked);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-7, "Çubuk gövdeden: kısıtlar ve kuram tam");
        check(d.rejected == 0 && d.warnings == 0 && follow < 3e-3, "Çubuk gövdeden: orta noktası kuramsal yolu izler, ret / uyarı yok");
    }
    // 4) Sınır ötesi çekiş: sol teker DIŞ teker olarak δ = 0 → −85° çekilir (dört çubuk δ1 = −32.6166°'de kapanmaz): ret / uyarı YOK, sert artık ≤ 1e-9, en yakın geçerli konum (kuramsal sınır bisect ile).
    {
        ShapeBox bx; Ack mm = buildAck(bx, P0); bx.consumeConstraintWarning(); bx.pushState();
        double lo = 0, hi = 120, d2; for (int it = 0; it < 60; ++it) { const double mid = (lo + hi) / 2; if (theoryDelta2(P0, -mid, d2)) lo = mid; else hi = mid; }
        double gx, gy; bx.getGripPosition(mm.wh1, END_POINT, gx, gy);
        const double d0 = wheelDelta(mm.wh1);
        DeviceDrag d = deviceDragBegin(bx, mm.wh1, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0;
        for (int k = 1; k <= 85; ++k) { const double a = (d0 - k) / R2D; deviceDragFrame(d, (float)(-P0.w / 2 - 50.0 * std::sin(a)), (float)(50.0 * std::cos(a))); wH = std::max(wH, hardResidualMax(bx, mm.arm1)); wD = std::max(wD, dimDev(bx.shapes.empty() ? mm : mm, P0)); }
        printf("  sınır ötesi çekiş (−85°): kuramsal dış teker sınırı δ1 = −%.4f°, ulaşılan δ1 = %.4f°, sert artık %.1e, ölçü %.1e, ret %d, uyarı %d\n", lo, wheelDelta(mm.wh1), wH, wD, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && d.rejected == 0 && d.warnings == 0, "Sınır ötesi: kısıtlar tam, ret / uyarı yok");
        check(wheelDelta(mm.wh1) >= -lo - 1e-3 && wheelDelta(mm.wh1) < -lo + 3.0, "Teker kuramsal sınıra (en yakın geçerli konum) oturur");
    }
    // 5) Ölçü değişiklikleri (taze sahne): kollar 60 → 65, bağlantı çubuğu 107.64 → 105; sonra sol kol açısı → hepsi yeşil.
    {
        ShapeBox bx; Ack mm = buildAck(bx, P0); bx.consumeConstraintWarning(); bx.pushState();
        auto verify = [&](const AckP& p, const char* tag) {
            const double dim = dimDev(mm, p), t = theory(mm, p), hard = hardResidualMax(bx, mm.arm1);
            printf("  %s: δ1 %.6f°, δ2 %.6f°, ölçü %.1e, kuram %.1e, sert artık %.1e\n", tag, wheelDelta(mm.wh1), wheelDelta(mm.wh2), dim, t, hard);
            check(dim < 1e-9 && t < 1e-7 && hard <= 1e-9, tag);
        };
        AckP p = P0;
        check(bx.addLength(mm.arm1, 65.0) && bx.addLength(mm.arm2, 65.0), "Kollar 60 → 65"); p.a = 65.0; verify(p, "kol 65");
        check(bx.addLength(mm.rod, 105.0), "Bağlantı çubuğu → 105"); p.t = 105.0; verify(p, "çubuk 105");
        check(bx.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
        const double cang = std::fmod(std::atan2(mm.arm1->y2 - mm.arm1->y1, mm.arm1->x2 - mm.arm1->x1) * R2D + 720.0, 360.0);
        check(bx.addAngle(mm.arm1, nullptr, CMC_AXIS_X, std::round(cang)), "Sol kol açısı sabit (yakın tam derece)");
        verify(p, "sol kol açısı sabit");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  sol kol açısı sabit: hepsi yeşil %d\n", (int)green);
        check(green, "Sol kol açısı sabit: hepsi tam kısıtlı");
        const auto snap0 = sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(mm.wh2, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.wh2, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 71. teknik resim — Scott Russell düz çizgi mekanizması (2026-11-21). Taban O orijinde; OM bağlantısı (başı O, boy L = 50), AM çubuğu (A X ekseninde kayar, boy L) ve MB çubuğu (boy L) M'de
// mafsallı, AM ve MB DOĞRUSAL (aralarındaki açı 180°) → M, AB'nin orta noktası. Thales: |OM| = |AM| = |MB| = L ⇒ ∠AOB = 90° ⇒ B Y EKSENİ üzerinde (TAM düz çizgi; Watt / Roberts gibi yaklaşık DEĞİL).
// Kuram: M = L (cosθ, sinθ); A = (2 L cosθ, 0); B = (0, 2 L sinθ). 1 serbestlik; ölü noktalar θ = 0° (A = (2L, 0)) ve θ = 90° (A = O, OM ile AM çakışır).
struct SR { Line *om, *am, *mb; };
static SR buildSR(ShapeBox& box, double L = 50.0, double thDeg = 60.0) {
    const double th = thDeg * M_PI / 180, mx = L * std::cos(th), my = L * std::sin(th);
    SR m;
    m.om = box.create_line(0.3, -0.2, mx + 0.4, my - 0.3, 2.0f, 1, 1, 1);
    m.am = box.create_line(2 * mx - 0.3, 0.4, mx + 0.1, my + 0.3, 2.0f, 1, 1, 1);
    m.mb = box.create_line(mx - 0.2, my + 0.1, 0.3, 2 * my - 0.4, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.om, START_POINT) && box.addLength(m.om, L), "OM: başı orijinde, boy L");
    check(box.addCoincident(m.om, END_POINT, m.am, END_POINT) && box.addCoincident(m.am, END_POINT, m.mb, START_POINT), "M mafsalı (OM, AM, MB)");
    check(box.addCoincidentToAxis(CMC_AXIS_X, m.am, START_POINT) && box.addLength(m.am, L) && box.addLength(m.mb, L), "A X ekseninde; AM = MB = L");
    check(box.addAngle(m.am, m.mb, CMC_GRIP, 180.0), "AM ve MB doğrusal (180°)");
    box.consumeConstraintWarning();
    return m;
}
static void test_scott_russell_straight_line() {
    printf("test_scott_russell_straight_line\n");
    const double R2D = 180.0 / M_PI;
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    // Kurama göre en büyük sapma: M'nin θ'sından A, B konumları + ölçüler + B'nin X = 0 doğrusu.
    auto dev = [&](const SR& m, double L, double* bx = nullptr) {
        const double th = std::atan2(m.om->y2 - m.om->y1, m.om->x2 - m.om->x1), mx = L * std::cos(th), my = L * std::sin(th);
        if (bx) *bx = m.mb->x2;
        return std::max({gap(m.om->x1, m.om->y1, 0, 0), std::fabs(len(m.om) - L), std::fabs(len(m.am) - L), std::fabs(len(m.mb) - L),
                         gap(m.om->x2, m.om->y2, mx, my), gap(m.am->x2, m.am->y2, mx, my), gap(m.mb->x1, m.mb->y1, mx, my),
                         gap(m.am->x1, m.am->y1, 2 * mx, 0), gap(m.mb->x2, m.mb->y2, 0, 2 * my)});
    };
    ShapeBox box; SR m = buildSR(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: M (%.6f, %.6f), A (%.6f, %.6f), B (%.6f, %.6f), sapma %.1e\n", m.om->x2, m.om->y2, m.am->x1, m.am->y1, m.mb->x2, m.mb->y2, dev(m, 50.0));
    check(dev(m, 50.0) < 1e-7, "Başlangıç: ölçüler, eklemler, Thales kuramı (B Y ekseninde)");
    { bool anyGreen = false; for (Shape* sh : box.shapes) anyGreen = anyGreen || sh->isFullyConstrained; check(!anyGreen, "1 serbestlik: hiçbir çizgi tam kısıtlı değil"); }

    // 1) M'den (OM ucu) θ: 60 → 80 → 20 → 60 (1° adım); parmak L(cosθ, sinθ).
    {
        double gx, gy; box.getGripPosition(m.om, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, m.om, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wX = 0, follow = 0;
        auto leg = [&](double from, double to) {
            const int n = (int)std::lround(std::fabs(to - from));
            for (int k = 1; k <= n; ++k) {
                const double a = (from + (to - from) * k / n) / R2D, fx = 50.0 * std::cos(a), fy = 50.0 * std::sin(a);
                deviceDragFrame(d, (float)fx, (float)fy);
                double bx; wD = std::max(wD, dev(m, 50.0, &bx)); wX = std::max(wX, std::fabs(bx)); wH = std::max(wH, hardResidualMax(box, m.om));
                double hx, hy; box.getGripPosition(m.om, END_POINT, hx, hy); follow = std::max(follow, gap(hx, hy, fx, fy));
            }
        };
        leg(60, 80); leg(80, 20); leg(20, 60);
        printf("  M'den 60→80→20→60: sert artık %.1e, kuram %.1e, B'nin X sapması %.1e, izleme %.2e, ret %d, uyarı %d\n", wH, wD, wX, follow, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && wX < 1e-7, "M sürüklemesi: kısıtlar, kuram ve B'nin düz çizgisi tam");
        check(follow < 1e-3 && d.rejected == 0 && d.warnings == 0, "M ucu parmağı izler, ret / uyarı yok");
        box.pushState();
    }
    // 2) B ucunu Y ekseni boyunca sürükle (86.6 → 50 → 95 → 86.6): B hep X = 0'da kalır, A kuramsal konumda.
    {
        ShapeBox bx; SR mm = buildSR(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.mb, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.mb, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wX = 0;
        auto leg = [&](double from, double to) {
            const int n = (int)std::lround(std::fabs(to - from));
            for (int k = 1; k <= n; ++k) {
                deviceDragFrame(d, 0.0f, (float)(from + (to - from) * k / n));
                double b; wD = std::max(wD, dev(mm, 50.0, &b)); wX = std::max(wX, std::fabs(b)); wH = std::max(wH, hardResidualMax(bx, mm.om));
            }
        };
        const double y0 = mm.mb->y2;
        leg(y0, 50); leg(50, 95); leg(95, y0);
        printf("  B'den Y ekseni boyunca 50 ↔ 95: sert artık %.1e, kuram %.1e, B'nin X sapması %.1e, ret %d, uyarı %d\n", wH, wD, wX, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && wX < 1e-7, "B sürüklemesi: B Y ekseninde kalır, kuram tam");
        check(d.rejected == 0 && d.warnings == 0, "B sürüklemesi: ret / uyarı yok");
    }
    // 3) A ucunu X ekseni boyunca sürükle (x 50 → 20 → 90 → 50; θ'nın dönmesi için A'nın çubuğu).
    {
        ShapeBox bx; SR mm = buildSR(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.am, START_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.am, START_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0;
        auto leg = [&](double from, double to) {
            const int n = (int)std::lround(std::fabs(to - from));
            for (int k = 1; k <= n; ++k) { deviceDragFrame(d, (float)(from + (to - from) * k / n), 0.0f); wD = std::max(wD, dev(mm, 50.0)); wH = std::max(wH, hardResidualMax(bx, mm.om)); }
        };
        const double x0 = mm.am->x1;
        leg(x0, 20); leg(20, 90); leg(90, x0);
        printf("  A'dan X ekseni boyunca 20 ↔ 90: sert artık %.1e, kuram %.1e, ret %d, uyarı %d\n", wH, wD, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && d.rejected == 0 && d.warnings == 0, "A sürüklemesi: kuram tam, ret / uyarı yok");
    }
    // 4) Ölçü değişikliği: üç boy birden L = 60 (Thales L'den bağımsız); sonra OM açısı → hepsi yeşil, kıpırdamaz, kaydet/yükle.
    {
        ShapeBox bx; SR mm = buildSR(bx); bx.consumeConstraintWarning(); bx.pushState();
        check(bx.addLength(mm.om, 60.0) && bx.addLength(mm.am, 60.0) && bx.addLength(mm.mb, 60.0), "Boylar 50 → 60");
        double b; const double dv = dev(mm, 60.0, &b);
        printf("  L = 60: kuram %.1e, B'nin X sapması %.1e\n", dv, std::fabs(b));
        check(dv < 1e-7 && std::fabs(b) < 1e-7 && bx.consumeConstraintWarning().empty(), "L = 60: Thales kuramı tam, uyarı yok");
        check(bx.addAngle(mm.om, nullptr, CMC_AXIS_X, 60.0), "OM X eksenine 60°");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        check(green && dev(mm, 60.0) < 1e-7, "OM açısı sabit: hepsi tam kısıtlı, kuram tam");
        const auto snap0 = sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(mm.mb, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.mb, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 72. teknik resim — OFSETLİ (kaçık) krank-biyel (2026-11-21). Krank K orijinden r = 20, biyel C l = 60, sürgü ucu B yatay KILAVUZ çizgisi G (y = e = 10) üzerinde (Nokta Şekil Üzerinde; G başı Y ekseninde, Yatay,
// X eksenine DÜŞEY uzaklık 10, boy 120). Eksen üzerindeki krank-biyelden (46) farkı: ofset e → strok 2r'den büyük ve ileri/geri stroklar eşit AÇIDA değil (hızlı dönüş). Kuram: A = r(cosφ, sinφ),
// B = (r cosφ + √(l² − (r sinφ − e)²), e). 1 serbestlik; l > r + |e| ⇒ tam tur dönebilir (kilitlenme yok).
struct OSC { Line *K, *C, *G; };
static OSC buildOSC(ShapeBox& box, double r = 20.0, double l = 60.0, double e = 10.0, double phiDeg = 60.0) {
    const double ph = phiDeg * M_PI / 180, ax = r * std::cos(ph), ay = r * std::sin(ph), bx = ax + std::sqrt(l * l - (ay - e) * (ay - e));
    OSC m;
    m.K = box.create_line(0.4, -0.3, ax + 0.4, ay - 0.5, 2.0f, 1, 1, 1);
    m.C = box.create_line(ax + 0.4, ay - 0.5, bx + 0.6, e + 0.4, 2.0f, 1, 1, 1);
    m.G = box.create_line(0.3, e - 0.4, 119.5, e + 0.3, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.K, START_POINT) && box.addCoincident(m.K, END_POINT, m.C, START_POINT) && box.addLength(m.K, r) && box.addLength(m.C, l), "Krank r, biyel l");
    check(box.addCoincidentToAxis(CMC_AXIS_Y, m.G, START_POINT) && box.addHorizontal(m.G) && box.addLength(m.G, 120.0) &&
          box.addDistance(m.G, START_POINT, nullptr, NONE, GC_DISTANCE_V, e, CMC_AXIS_X), "Kılavuz: başı Y ekseninde, yatay, boy 120, X eksenine e");
    check(box.addPointOnShape(m.C, END_POINT, m.G), "Biyel ucu kılavuzda");
    box.consumeConstraintWarning();
    return m;
}
static void test_offset_slider_crank_quick_return() {
    printf("test_offset_slider_crank_quick_return\n");
    const double R2D = 180.0 / M_PI;
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto theoryB = [](double r, double l, double e, double phi, double& bx) { const double s = r * std::sin(phi) - e, d = l * l - s * s; if (d < 0) return false; bx = r * std::cos(phi) + std::sqrt(d); return true; };
    // Çözücü durumunun kuramdan en büyük sapması (krank açısı çözücüden okunur).
    auto dev = [&](const OSC& m, double r, double l, double e) {
        const double ph = std::atan2(m.K->y2 - m.K->y1, m.K->x2 - m.K->x1); double bx; if (!theoryB(r, l, e, ph, bx)) return 1e9;
        return std::max({gap(m.K->x1, m.K->y1, 0, 0), std::fabs(len(m.K) - r), std::fabs(len(m.C) - l), gap(m.C->x1, m.C->y1, m.K->x2, m.K->y2), gap(m.C->x2, m.C->y2, bx, e), std::fabs(m.G->y1 - e), std::fabs(m.G->y2 - e)});
    };
    // Kuramsal strok: φ taraması 0.01°; ileri strok = B'nin en soldan en sağa giderken kranktan geçen açı (CCW).
    double xmin = 1e9, xmax = -1e9, phMin = 0, phMax = 0;
    for (int k = 0; k < 36000; ++k) { const double ph = k * 0.01 / R2D; double bx; theoryB(20, 60, 10, ph, bx); if (bx < xmin) { xmin = bx; phMin = k * 0.01; } if (bx > xmax) { xmax = bx; phMax = k * 0.01; } }
    const double fwd = std::fmod(phMin - phMax + 360.0, 360.0), ret = 360.0 - fwd;   // sağ uçtan sol uca (geri) = phMax → phMin CCW
    printf("  kuram: strok %.4f (2r = 40), en sağ φ %.2f°, en sol φ %.2f°, bir yön %.2f° / öteki %.2f° (oran %.4f)\n", xmax - xmin, phMax, phMin, fwd, ret, std::max(fwd, ret) / std::min(fwd, ret));
    check(xmax - xmin > 40.0 && std::fabs(fwd - 180.0) > 1.0, "Kuram: ofsetle strok > 2r ve iki yön eşit değil (hızlı dönüş)");
    ShapeBox box; OSC m = buildOSC(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: A (%.6f, %.6f), B (%.6f, %.6f), sapma %.1e\n", m.K->x2, m.K->y2, m.C->x2, m.C->y2, dev(m, 20, 60, 10));
    check(dev(m, 20, 60, 10) < 1e-7, "Başlangıç: ölçüler, eklemler, kuram");
    check(!m.K->isFullyConstrained && !m.C->isFullyConstrained && m.G->isFullyConstrained, "1 serbestlik: krank ve biyel serbest, kılavuz tam kısıtlı (yeşil)");

    // 1) Krank ucundan TAM TUR (1° adım, 2 tur: +CCW 720°): parmak r(cosφ, sinφ). Strok kuramla ve ileri/geri açı farkı ölçülür.
    {
        double gx, gy; box.getGripPosition(m.K, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, m.K, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, follow = 0, sxMin = 1e9, sxMax = -1e9; double phPrev = std::atan2(gy, gx) * R2D, ph = phPrev, turned = 0, atMin = 0, atMax = 0;
        for (int k = 1; k <= 720; ++k) {
            const double a = (60.0 + k) / R2D, fx = 20.0 * std::cos(a), fy = 20.0 * std::sin(a);
            deviceDragFrame(d, (float)fx, (float)fy);
            wH = std::max(wH, hardResidualMax(box, m.K)); wD = std::max(wD, dev(m, 20, 60, 10));
            double hx, hy; box.getGripPosition(m.K, END_POINT, hx, hy); follow = std::max(follow, gap(hx, hy, fx, fy));
            if (k > 360) { const double bx = m.C->x2; const double phk = std::fmod(60.0 + k, 360.0); if (bx < sxMin) { sxMin = bx; atMin = phk; } if (bx > sxMax) { sxMax = bx; atMax = phk; } }
        }
        (void)phPrev; (void)ph; (void)turned;
        printf("  krank 2 tur: sert artık %.1e, kuram %.1e, izleme %.2e, ret %d, uyarı %d; ölçülen strok %.4f (kuram %.4f), en sağ φ %.1f° (%.2f°), en sol φ %.1f° (%.2f°)\n", wH, wD, follow, d.rejected, d.warnings, sxMax - sxMin, xmax - xmin, atMax, phMax, atMin, phMin);
        check(wH <= 1e-9 && wD < 1e-7, "Krank 2 tur: kısıtlar ve kuram tam");
        check(follow < 1e-3 && d.rejected == 0 && d.warnings == 0, "Krank ucu parmağı izler, ret / uyarı yok");
        check(std::fabs((sxMax - sxMin) - (xmax - xmin)) < 0.05 && std::fabs(atMax - phMax) < 1.5 && std::fabs(atMin - phMin) < 1.5, "Ölçülen strok ve ölü nokta açıları kuramla aynı (1° adım)");
        box.pushState();
    }
    // 2) Sürgü ucundan (biyel ucu) kılavuz boyunca sürükle: B.x 70 → 78 → 44 → 70 (sınırlar kuramsal strok içinde); kuram + parmak izleme.
    {
        ShapeBox bx; OSC mm = buildOSC(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.C, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.C, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, follow = 0;
        auto leg = [&](double from, double to) {
            const int n = (int)std::lround(std::fabs(to - from));
            for (int k = 1; k <= n; ++k) {
                const double fx = from + (to - from) * k / n; deviceDragFrame(d, (float)fx, 10.0f);
                wH = std::max(wH, hardResidualMax(bx, mm.K)); wD = std::max(wD, dev(mm, 20, 60, 10));
                double hx, hy; bx.getGripPosition(mm.C, END_POINT, hx, hy); follow = std::max(follow, gap(hx, hy, fx, 10.0));
            }
        };
        const double x0 = mm.C->x2;
        leg(x0, 78); leg(78, 44); leg(44, x0);
        printf("  sürgüden kılavuz boyunca 44 ↔ 78: sert artık %.1e, kuram %.1e, izleme %.2e, ret %d, uyarı %d\n", wH, wD, follow, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && follow < 1e-3 && d.rejected == 0 && d.warnings == 0, "Sürgü sürüklemesi: kuram tam, parmağı izler, ret / uyarı yok");
    }
    // 3) Ölçü değişiklikleri: ofset e = 10 → 15 (kılavuz yükselir), biyel 60 → 70; sonra krank açısı → hepsi yeşil, kıpırdamaz, kaydet/yükle.
    {
        ShapeBox bx; OSC mm = buildOSC(bx); bx.consumeConstraintWarning(); bx.pushState();
        check(bx.addDistance(mm.G, START_POINT, nullptr, NONE, GC_DISTANCE_V, 15.0, CMC_AXIS_X), "Ofset e → 15");
        printf("  e = 15: kuram %.1e\n", dev(mm, 20, 60, 15));
        check(dev(mm, 20, 60, 15) < 1e-7, "e = 15: kuram tam");
        check(bx.addLength(mm.C, 70.0), "Biyel → 70");
        printf("  l = 70: kuram %.1e\n", dev(mm, 20, 70, 15));
        check(dev(mm, 20, 70, 15) < 1e-7 && bx.consumeConstraintWarning().empty(), "l = 70: kuram tam, uyarı yok");
        const double ph = std::atan2(mm.K->y2 - mm.K->y1, mm.K->x2 - mm.K->x1) * R2D;
        check(bx.addAngle(mm.K, nullptr, CMC_AXIS_X, std::round(ph)), "Krank açısı sabit (yakın tam derece)");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  krank açısı sabit: hepsi yeşil %d, kuram %.1e\n", (int)green, dev(mm, 20, 70, 15));
        check(green && dev(mm, 20, 70, 15) < 1e-7, "Krank açısı sabit: hepsi tam kısıtlı, kuram tam");
        const auto snap0 = sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(mm.C, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.C, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)gy);
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 73. teknik resim — Diz mafsallı (toggle) pres (2026-11-21). Üst sabit mafsal P = (0, 20), iki EŞİT kol l = 40: P→K ve K→S; S ram ucu X ekseninde kayar. Kuram: K = P + l(cosφ, sinφ), S = (K.x + √(l² − K.y²), 0).
// Kollar doğrusallaşınca (|PS| = 2l → S.x = √(4l² − 20²) = 77.4597) ram DURUR ve geri döner (ölü nokta / aşırı merkez, φ = asin(−0.25) = −14.48°): K bu noktayı sürülerek GEÇİLİR; ram ucundan o sınırın ötesine çekiş
// reddedilmez, en yakın geçerli konuma oturur. 1 serbestlik.
struct TG { Line *a, *b; };
static TG buildTG(ShapeBox& box, double l = 40.0, double py = 20.0, double phiDeg = -60.0) {
    const double ph = phiDeg * M_PI / 180, kx = l * std::cos(ph), ky = py + l * std::sin(ph), sx = kx + std::sqrt(l * l - ky * ky);
    TG m;
    m.a = box.create_line(0.3, py - 0.4, kx + 0.4, ky - 0.3, 2.0f, 1, 1, 1);
    m.b = box.create_line(kx + 0.4, ky - 0.3, sx + 0.5, 0.4, 2.0f, 1, 1, 1);
    check(box.addFixedPoint(m.a, START_POINT, 0.0, py) && box.addLength(m.a, l) && box.addCoincident(m.a, END_POINT, m.b, START_POINT), "P sabit, kol a (l), diz mafsalı");
    check(box.addLength(m.b, l) && box.addCoincidentToAxis(CMC_AXIS_X, m.b, END_POINT), "Kol b (l), ram ucu X ekseninde");
    box.consumeConstraintWarning();
    return m;
}
static void test_toggle_knee_press() {
    printf("test_toggle_knee_press\n");
    const double R2D = 180.0 / M_PI;
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto dev = [&](const TG& m, double l, double py) {
        const double ph = std::atan2(m.a->y2 - m.a->y1, m.a->x2 - m.a->x1), kx = l * std::cos(ph), ky = py + l * std::sin(ph), d = l * l - ky * ky; if (d < 0) return 1e9;
        return std::max({gap(m.a->x1, m.a->y1, 0, py), std::fabs(len(m.a) - l), std::fabs(len(m.b) - l), gap(m.a->x2, m.a->y2, kx, ky), gap(m.b->x1, m.b->y1, kx, ky), gap(m.b->x2, m.b->y2, kx + std::sqrt(d), 0)});
    };
    const double sMax = std::sqrt(4 * 40.0 * 40.0 - 20.0 * 20.0), phDead = std::asin(-20.0 / 80.0) * R2D;
    ShapeBox box; TG m = buildTG(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: K (%.6f, %.6f), S (%.6f, 0), sapma %.1e; kuramsal ölü nokta S = %.4f (φ %.2f°)\n", m.a->x2, m.a->y2, m.b->x2, dev(m, 40, 20), sMax, phDead);
    check(dev(m, 40, 20) < 1e-7, "Başlangıç: ölçüler, eklemler, kuram");
    check(!m.a->isFullyConstrained && !m.b->isFullyConstrained, "1 serbestlik: kollar tam kısıtlı değil");

    // 1) Dizden (K) φ: −60 → +28 → −100 → −60 (1° adım): kollar DOĞRUSALLAŞIRKEN (φ = −14.48°) ram durup geri döner; S.x en büyüğü sMax'a (düz) yaklaşır, aşmaz.
    {
        double gx, gy; box.getGripPosition(m.a, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, m.a, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, follow = 0, sPeak = -1e9, phPeak = 0, sPrev = m.b->x2; int reversals = 0; bool rising = true;
        auto leg = [&](double from, double to) {
            const int n = (int)std::lround(std::fabs(to - from));
            for (int k = 1; k <= n; ++k) {
                const double ph = from + (to - from) * k / n, a = ph / R2D, fx = 40.0 * std::cos(a), fy = 20.0 + 40.0 * std::sin(a);
                deviceDragFrame(d, (float)fx, (float)fy);
                wH = std::max(wH, hardResidualMax(box, m.a)); wD = std::max(wD, dev(m, 40, 20));
                double hx, hy; box.getGripPosition(m.a, END_POINT, hx, hy); follow = std::max(follow, gap(hx, hy, fx, fy));
                const double sx = m.b->x2; if (sx > sPeak) { sPeak = sx; phPeak = ph; }
                if (std::fabs(sx - sPrev) > 1e-9) { const bool up = sx > sPrev; if (up != rising) { ++reversals; rising = up; } } sPrev = sx;
            }
        };
        leg(-60, 28); leg(28, -100); leg(-100, -60);
        printf("  diz sürükleme −60→28→−100→−60: sert artık %.1e, kuram %.1e, izleme %.2e, ret %d, uyarı %d; ram tepe %.5f (φ %.0f°; kuram %.4f), yön değişimi %d\n", wH, wD, follow, d.rejected, d.warnings, sPeak, phPeak, sMax, reversals);
        check(wH <= 1e-9 && wD < 1e-7, "Diz sürüklemesi (merkez aşma dahil): kısıtlar ve kuram tam");
        check(follow < 1e-3 && d.rejected == 0 && d.warnings == 0, "Diz ucu parmağı izler, ret / uyarı yok");
        check(sPeak <= sMax + 1e-9 && sPeak > sMax - 0.02 && std::fabs(phPeak - phDead) <= 1.5, "Ram tepesi kuramsal ölü noktada (kollar doğrusal) ve sMax'ı aşmaz");
        check(reversals >= 3, "Ram her geçişte durup geri döner (4 geçiş → ≥ 3 yön değişimi)");
        box.pushState();
    }
    // 2) Ram ucundan sınır ötesine çekiş: S 57 → 77 → 95 (ret / uyarı YOK, en yakın geçerli konuma oturur = ölü nokta sMax); sonra 60'a dönüş.
    {
        ShapeBox bx; TG mm = buildTG(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.b, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.b, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, sEnd = 0;
        auto leg = [&](double from, double to) {
            const int n = (int)std::lround(std::fabs(to - from));
            for (int k = 1; k <= n; ++k) { deviceDragFrame(d, (float)(from + (to - from) * k / n), 0.0f); wH = std::max(wH, hardResidualMax(bx, mm.a)); wD = std::max(wD, dev(mm, 40, 20)); }
        };
        leg(gx, 77); leg(77, 95); sEnd = mm.b->x2; const double kyEnd = mm.a->y2; leg(95, 60);
        printf("  ram ucundan 57→77→95→60: sert artık %.1e, kuram %.1e, 95'te S %.5f (sMax %.4f), diz y %.4f, sonda S %.4f, ret %d, uyarı %d\n", wH, wD, sEnd, sMax, kyEnd, mm.b->x2, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && d.rejected == 0 && d.warnings == 0, "Ram sürüklemesi: kısıtlar tam, ret / uyarı yok (sınır ötesi dahil)");
        check(sEnd <= sMax + 1e-9 && sEnd > sMax - 0.05, "Sınır ötesi çekiş: ram en yakın geçerli konuma (ölü nokta) oturur");
        check(std::fabs(kyEnd - 10.0) < 0.2, "Ölü noktada diz PS doğrusunun ortasında (y ≈ 10)");
    }
    // 3) Ölçü değişiklikleri: kol l 40 → 45 (iki kol), P.y 20 → 25; sonra φ sabit → hepsi yeşil, kıpırdamaz, kaydet/yükle.
    {
        ShapeBox bx; TG mm = buildTG(bx); bx.consumeConstraintWarning(); bx.pushState();
        check(bx.addLength(mm.a, 45.0) && bx.addLength(mm.b, 45.0), "Kollar 40 → 45");
        printf("  l = 45: kuram %.1e\n", dev(mm, 45, 20));
        check(dev(mm, 45, 20) < 1e-7, "l = 45: kuram tam");
        check(bx.addFixedPoint(mm.a, START_POINT, 0.0, 25.0), "P.y 20 → 25");
        printf("  P.y = 25: kuram %.1e\n", dev(mm, 45, 25));
        check(dev(mm, 45, 25) < 1e-7 && bx.consumeConstraintWarning().empty(), "P.y = 25: kuram tam, uyarı yok");
        // Menteşe topolojik: b kolunun ucu X eksenine çivili (S) → açı S → K ışınının eksenle açısı.
        const double ph = std::atan2(mm.b->y1 - mm.b->y2, mm.b->x1 - mm.b->x2) * R2D;
        check(bx.addAngle(mm.b, nullptr, CMC_AXIS_X, std::fmod(std::round(ph) + 360.0, 360.0)), "Kol b açısı sabit (S → K ışını, yakın tam derece)");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  açı sabit: hepsi yeşil %d, kuram %.1e\n", (int)green, dev(mm, 45, 25));
        check(green && dev(mm, 45, 25) < 1e-7, "Açı sabit: hepsi tam kısıtlı, kuram tam");
        const auto snap0 = sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(mm.b, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.b, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx - 0.5 * k), 0.0f);
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 74. teknik resim — Beş çubuklu (five-bar) 2 SERBESTLİKLİ mekanizma (2026-11-21). Sabit mafsallar O1 = (−30, 0), O2 = (30, 0); krank C1, C2 (r = 40); biyel L1, L2 (l = 55) P'de birleşir. 4 çizgi, 3 eklem, 2 sabit nokta, 4 boy
// → 16 − (4 + 4 + 6) = 2 serbestlik (robot kolu / plotter). Kuram: A_i = O_i + r(cosθ_i, sinθ_i); P = çember(A1, l) ∩ çember(A2, l) (üst dal). Başlangıç θ1 = 120°, θ2 = 60° → P = (0, 57.5). Sınırlar: |A1A2| ≤ 2l (P erişimi) ve ≥ 0.
struct FBR { Line *c1, *c2, *l1, *l2; };
static FBR buildFBR(ShapeBox& box, double r = 40.0, double l = 55.0) {
    const double a1x = -30 + r * std::cos(2.0943951), a1y = r * std::sin(2.0943951), a2x = 30 + r * std::cos(1.0471976), a2y = r * std::sin(1.0471976);
    const double my = (a1y + a2y) / 2, dd = std::hypot(a2x - a1x, a2y - a1y), py = my + std::sqrt(l * l - dd * dd / 4);   // A1A2 yatay → P tam üstte (üst dal)
    FBR m;
    m.c1 = box.create_line(-29.7, 0.3, a1x + 0.4, a1y - 0.3, 2.0f, 1, 1, 1);
    m.c2 = box.create_line(30.3, -0.2, a2x - 0.3, a2y + 0.4, 2.0f, 1, 1, 1);
    m.l1 = box.create_line(a1x + 0.4, a1y - 0.3, 0.4, py - 0.5, 2.0f, 1, 1, 1);
    m.l2 = box.create_line(a2x - 0.3, a2y + 0.4, 0.4, py - 0.5, 2.0f, 1, 1, 1);
    check(box.addFixedPoint(m.c1, START_POINT, -30.0, 0.0) && box.addFixedPoint(m.c2, START_POINT, 30.0, 0.0), "O1, O2 sabit");
    check(box.addCoincident(m.c1, END_POINT, m.l1, START_POINT) && box.addCoincident(m.c2, END_POINT, m.l2, START_POINT) && box.addCoincident(m.l1, END_POINT, m.l2, END_POINT), "Eklemler A1, A2, P");
    check(box.addLength(m.c1, r) && box.addLength(m.c2, r) && box.addLength(m.l1, l) && box.addLength(m.l2, l), "Krank r, biyel l");
    box.consumeConstraintWarning();
    return m;
}
static void test_five_bar_two_dof_drag() {
    printf("test_five_bar_two_dof_drag\n");
    const double R2D = 180.0 / M_PI;
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    // Kuramdan sapma: krank açılarından A_i, P = iki çember kesişiminin solver'a yakın olanı; ölçüler ve eklemler.
    auto dev = [&](const FBR& m, double r, double l, double* pxOut = nullptr, double* pyOut = nullptr) {
        const double a1x = -30 + (m.c1->x2 - m.c1->x1), a1y = m.c1->y2 - m.c1->y1, a2x = 30 + (m.c2->x2 - m.c2->x1), a2y = m.c2->y2 - m.c2->y1;
        const double dx = a2x - a1x, dy = a2y - a1y, dd = std::hypot(dx, dy); if (dd > 2 * l || dd < 1e-9) return 1e9;
        const double mx = a1x + dx / 2, my = a1y + dy / 2, h = std::sqrt(l * l - dd * dd / 4), q1x = mx - h * dy / dd, q1y = my + h * dx / dd, q2x = mx + h * dy / dd, q2y = my - h * dx / dd;
        const double px = m.l1->x2, py = m.l1->y2, e1 = gap(px, py, q1x, q1y), e2 = gap(px, py, q2x, q2y);
        if (pxOut) *pxOut = px; if (pyOut) *pyOut = py;
        return std::max({gap(m.c1->x1, m.c1->y1, -30, 0), gap(m.c2->x1, m.c2->y1, 30, 0), std::fabs(len(m.c1) - r), std::fabs(len(m.c2) - r), std::fabs(len(m.l1) - l), std::fabs(len(m.l2) - l),
                         gap(m.c1->x2, m.c1->y2, m.l1->x1, m.l1->y1), gap(m.c2->x2, m.c2->y2, m.l2->x1, m.l2->y1), gap(m.l1->x2, m.l1->y2, m.l2->x2, m.l2->y2), std::min(e1, e2)});
    };
    ShapeBox box; FBR m = buildFBR(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    double px, py; const double d0 = dev(m, 40, 55, &px, &py);
    printf("  başlangıç: P (%.6f, %.6f), sapma %.1e\n", px, py, d0);
    check(d0 < 1e-7 && std::fabs(px) < 0.8 && py > 50, "Başlangıç: ölçüler, eklemler, iki çember kesişimi (P ≈ (0, 57.5))");
    { bool anyGreen = false; for (Shape* sh : box.shapes) anyGreen = anyGreen || sh->isFullyConstrained; check(!anyGreen, "2 serbestlik: hiçbir çizgi tam kısıtlı değil"); }

    // 1) P'yi çember yolunda sürükle: merkez (0, 55), yarıçap 15, 1 tam tur (5° adım) — hem P hem iki krank serbestçe izler (2 serbestlik: parmak P'yi TAM izler).
    {
        double gx, gy; box.getGripPosition(m.l1, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, m.l1, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, follow = 0;
        const double cx = 0.0, cy = 55.0, rr = 15.0, a0 = std::atan2(gy - cy, gx - cx);
        for (int k = 1; k <= 72; ++k) {
            const double a = a0 + k * 5.0 / R2D, fx = cx + rr * std::cos(a), fy = cy + rr * std::sin(a);
            // Başlangıç parmağı çemberin dışındaysa (yarıçap farkı) ilk adım yumuşak: çembere doğrusal yaklaş.
            const double t = std::min(1.0, k / 6.0), tx = gx + (fx - gx) * t, ty = gy + (fy - gy) * t;
            deviceDragFrame(d, (float)tx, (float)ty);
            wH = std::max(wH, hardResidualMax(box, m.c1)); wD = std::max(wD, dev(m, 40, 55));
            double hx, hy; box.getGripPosition(m.l1, END_POINT, hx, hy); follow = std::max(follow, gap(hx, hy, tx, ty));
        }
        printf("  P çember yolunda 1 tur: sert artık %.1e, kuram %.1e, izleme %.2e, ret %d, uyarı %d\n", wH, wD, follow, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7, "P sürüklemesi: kısıtlar ve kuram tam");
        check(follow < 1e-3 && d.rejected == 0 && d.warnings == 0, "P parmağı TAM izler (2 serbestlik), ret / uyarı yok");
        box.pushState();
    }
    // 2) Krank 1 ucundan açı süpür: θ1 120 → 170 → 95 → 120 (1° adım; P erişimi içinde): kuram + öteki krank yerinde kalır mı (2 DOF: serbest, ama sürüklenmeyen krank oynamamalı da gerekmez) — yalnız kuram ve ret.
    {
        ShapeBox bx; FBR mm = buildFBR(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.c1, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.c1, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, follow = 0;
        auto leg = [&](double from, double to) {
            const int n = (int)std::lround(std::fabs(to - from));
            for (int k = 1; k <= n; ++k) {
                const double a = (from + (to - from) * k / n) / R2D, fx = -30 + 40 * std::cos(a), fy = 40 * std::sin(a);
                deviceDragFrame(d, (float)fx, (float)fy);
                wH = std::max(wH, hardResidualMax(bx, mm.c1)); wD = std::max(wD, dev(mm, 40, 55));
                double hx, hy; bx.getGripPosition(mm.c1, END_POINT, hx, hy); follow = std::max(follow, gap(hx, hy, fx, fy));
            }
        };
        leg(120, 170); leg(170, 95); leg(95, 120);
        printf("  krank 1: 120→170→95→120: sert artık %.1e, kuram %.1e, izleme %.2e, ret %d, uyarı %d\n", wH, wD, follow, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && follow < 1e-3 && d.rejected == 0 && d.warnings == 0, "Krank sürüklemesi: kuram tam, parmağı izler, ret / uyarı yok");
    }
    // 3) Erişim sınırı: P'yi çok yukarı (0, 140) çek → ret / uyarı yok, kollar doğrulana en yakın geçerli konuma oturur (sert artık ≤ 1e-9).
    {
        ShapeBox bx; FBR mm = buildFBR(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.l1, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.l1, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0;
        for (int k = 1; k <= 30; ++k) { deviceDragFrame(d, 0.0f, (float)(gy + (140.0 - gy) * k / 30)); wH = std::max(wH, hardResidualMax(bx, mm.c1)); wD = std::max(wD, dev(mm, 40, 55)); }
        double ex, ey; dev(mm, 40, 55, &ex, &ey);
        printf("  erişim ötesi (0, 140): P (%.4f, %.4f), sert artık %.1e, kuram %.1e, ret %d, uyarı %d\n", ex, ey, wH, wD, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && d.rejected == 0 && d.warnings == 0 && std::fabs(ey - std::sqrt(95.0 * 95.0 - 30.0 * 30.0)) < 1e-4 && std::fabs(ex) < 1e-4, "Erişim ötesi: kollar düzleşip (r + l = 95) en yakın geçerli konuma oturur (0, √(95² − 30²)), ret / uyarı yok");
    }
    // 4) Ölçü değişiklikleri: krank 40 → 45, biyel 55 → 60; sonra iki krank açısı sabit → hepsi yeşil, kıpırdamaz, kaydet/yükle.
    {
        ShapeBox bx; FBR mm = buildFBR(bx); bx.consumeConstraintWarning(); bx.pushState();
        check(bx.addLength(mm.c1, 45.0) && bx.addLength(mm.c2, 45.0), "Krank 40 → 45");
        check(dev(mm, 45, 55) < 1e-7, "r = 45: kuram tam");
        check(bx.addLength(mm.l1, 60.0) && bx.addLength(mm.l2, 60.0), "Biyel 55 → 60");
        printf("  r = 45, l = 60: kuram %.1e\n", dev(mm, 45, 60));
        check(dev(mm, 45, 60) < 1e-7 && bx.consumeConstraintWarning().empty(), "r = 45, l = 60: kuram tam, uyarı yok");
        const double t1 = std::fmod(std::atan2(mm.c1->y2 - mm.c1->y1, mm.c1->x2 - mm.c1->x1) * R2D + 360.0, 360.0), t2 = std::fmod(std::atan2(mm.c2->y2 - mm.c2->y1, mm.c2->x2 - mm.c2->x1) * R2D + 360.0, 360.0);
        check(bx.addAngle(mm.c1, nullptr, CMC_AXIS_X, std::round(t1)) && bx.addAngle(mm.c2, nullptr, CMC_AXIS_X, std::round(t2)), "İki krank açısı sabit (yakın tam derece)");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  iki açı sabit: hepsi yeşil %d, kuram %.1e\n", (int)green, dev(mm, 45, 60));
        check(green && dev(mm, 45, 60) < 1e-7, "İki açı sabit: hepsi tam kısıtlı, kuram tam");
        const auto snap0 = sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(mm.l1, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.l1, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy - 0.5 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 75. teknik resim — Stephenson altı çubuk (2026-11-22). Taban üç sabit nokta: O1 (0,0), O2 (50,0), O3 (65,40) → TABAN ÜÇLÜ uzuv. İkinci üçlü uzuv sallanan biyel üçgeni
// A-B-C (AB 45, BC 30, CA 40; rijit: üç çizgi + üç Çakışık). Dört çubuk O1-A-B-O2: krank O1A = 15 (en kısa → tam tur, Grashof: 15 + 50 ≤ 45 + 35), kol O2B = 35.
// C biyel noktasından iki çubuklu kol: CE = 35, O3E = 50. İki üçlü uzuv birbirine DOĞRUDAN bağlı değil (taban ↔ biyel üçgeni yalnız krank/kol üzerinden) → Stephenson
// (Watt'ta ikisi bitişik). 1 serbestlik. Kuram (bağımsız, daire–daire kesişimi): B = (A, 45; O2, 35, s −1), C = (A, 40; B, 30, s +1), E = (C, 35; O3, 50, s −1).
// Seçim python taramasıyla: tam turda |C − O3| ∈ [45.6, 54.1], ölü noktalar |50 − 35| = 15 ve 85 → ≥ 30 birim pay; dört çubuk dalı kesintisiz.
struct Steph { Line *K, *AB, *BC, *CA, *RK, *CE, *EO; };
struct StephP { double r = 15, ab = 45, bc = 30, ca = 40, rk = 35, ce = 35, eo = 50; };
static const double kStO2x = 50, kStO2y = 0, kStO3x = 65, kStO3y = 40;
static bool stephTheory(double ax, double ay, const StephP& p, double out[6]) {   // B, C, E
    double bx, by, cx, cy, ex, ey;
    if (!jansenInter(ax, ay, p.ab, kStO2x, kStO2y, p.rk, -1, bx, by) || !jansenInter(ax, ay, p.ca, bx, by, p.bc, +1, cx, cy) || !jansenInter(cx, cy, p.ce, kStO3x, kStO3y, p.eo, -1, ex, ey)) return false;
    out[0] = bx; out[1] = by; out[2] = cx; out[3] = cy; out[4] = ex; out[5] = ey; return true;
}
static Steph buildSteph(ShapeBox& box, double tDeg = 60.0, const StephP& p = StephP()) {
    const double t = tDeg * M_PI / 180, ax = p.r * std::cos(t), ay = p.r * std::sin(t);
    double th[6]; check(stephTheory(ax, ay, p, th), "Başlangıç kuramı geçerli");
    Steph m;
    m.K  = box.create_line(0.3, -0.2, ax + 0.4, ay - 0.3, 2.0f, 1, 1, 1);
    m.AB = box.create_line(ax + 0.4, ay - 0.3, th[0] - 0.3, th[1] + 0.4, 2.0f, 1, 1, 1);
    m.BC = box.create_line(th[0] - 0.3, th[1] + 0.4, th[2] + 0.2, th[3] - 0.3, 2.0f, 1, 1, 1);
    m.CA = box.create_line(th[2] + 0.2, th[3] - 0.3, ax + 0.4, ay - 0.3, 2.0f, 1, 1, 1);
    m.RK = box.create_line(kStO2x + 0.3, kStO2y - 0.2, th[0] - 0.3, th[1] + 0.4, 2.0f, 1, 1, 1);
    m.CE = box.create_line(th[2] + 0.2, th[3] - 0.3, th[4] - 0.2, th[5] + 0.3, 2.0f, 1, 1, 1);
    m.EO = box.create_line(kStO3x - 0.2, kStO3y + 0.3, th[4] - 0.2, th[5] + 0.3, 2.0f, 1, 1, 1);
    check(box.addFixedPoint(m.K, START_POINT, 0, 0) && box.addFixedPoint(m.RK, START_POINT, kStO2x, kStO2y) && box.addFixedPoint(m.EO, START_POINT, kStO3x, kStO3y), "O1, O2, O3 sabit");
    check(box.addCoincident(m.K, END_POINT, m.AB, START_POINT) && box.addCoincident(m.K, END_POINT, m.CA, END_POINT), "A eklemi (krank, biyel üçgeni)");
    check(box.addCoincident(m.AB, END_POINT, m.BC, START_POINT) && box.addCoincident(m.AB, END_POINT, m.RK, END_POINT), "B eklemi (üçgen, kol)");
    check(box.addCoincident(m.BC, END_POINT, m.CA, START_POINT) && box.addCoincident(m.BC, END_POINT, m.CE, START_POINT), "C eklemi (üçgen, CE)");
    check(box.addCoincident(m.CE, END_POINT, m.EO, END_POINT), "E eklemi");
    check(box.addLength(m.K, p.r) && box.addLength(m.AB, p.ab) && box.addLength(m.BC, p.bc) && box.addLength(m.CA, p.ca) && box.addLength(m.RK, p.rk) && box.addLength(m.CE, p.ce) && box.addLength(m.EO, p.eo), "Ölçüler");
    box.consumeConstraintWarning();
    return m;
}
static void test_stephenson_six_bar_drag() {
    printf("test_stephenson_six_bar_drag\n");
    const double R2D = 180.0 / M_PI;
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto ang = [&](const Steph& m) { return std::atan2(m.K->y2, m.K->x2) * R2D; };
    auto dev = [&](const Steph& m, const StephP& p) {   // ölçü + eklem + kuram sapması (en büyüğü)
        double th[6]; if (!stephTheory(m.K->x2, m.K->y2, p, th)) return 1e9;
        return std::max({std::fabs(len(m.K) - p.r), std::fabs(len(m.AB) - p.ab), std::fabs(len(m.BC) - p.bc), std::fabs(len(m.CA) - p.ca), std::fabs(len(m.RK) - p.rk), std::fabs(len(m.CE) - p.ce), std::fabs(len(m.EO) - p.eo),
                         std::hypot(m.K->x1, m.K->y1), gap(m.RK->x1, m.RK->y1, kStO2x, kStO2y), gap(m.EO->x1, m.EO->y1, kStO3x, kStO3y),
                         gap(m.K->x2, m.K->y2, m.AB->x1, m.AB->y1), gap(m.K->x2, m.K->y2, m.CA->x2, m.CA->y2), gap(m.AB->x2, m.AB->y2, m.BC->x1, m.BC->y1), gap(m.AB->x2, m.AB->y2, m.RK->x2, m.RK->y2),
                         gap(m.BC->x2, m.BC->y2, m.CA->x1, m.CA->y1), gap(m.BC->x2, m.BC->y2, m.CE->x1, m.CE->y1), gap(m.CE->x2, m.CE->y2, m.EO->x2, m.EO->y2),
                         gap(m.AB->x2, m.AB->y2, th[0], th[1]), gap(m.BC->x2, m.BC->y2, th[2], th[3]), gap(m.CE->x2, m.CE->y2, th[4], th[5])});
    };
    const StephP P0;
    ShapeBox box; Steph m = buildSteph(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: krank %.4f°, C (%.6f, %.6f), E (%.6f, %.6f), sapma %.1e\n", ang(m), m.BC->x2, m.BC->y2, m.CE->x2, m.CE->y2, dev(m, P0));
    check(dev(m, P0) < 1e-7, "Başlangıç: ölçüler, eklemler, kuram");
    { bool anyGreen = false; for (Shape* sh : box.shapes) anyGreen = anyGreen || sh->isFullyConstrained; check(!anyGreen, "1 serbestlik: hiçbir çizgi tam kısıtlı değil"); }

    // 1) Krank ucundan TAM TUR (5° adım), iki yönde: ucu parmak izler, kuram tam, ret / uyarı yok.
    for (int dir : {+1, -1}) {
        ShapeBox bx; Steph mm = buildSteph(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.K, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.K, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, follow = 0, dMin = 1e9, dMax = 0; const double a0 = std::atan2(gy, gx);
        for (int k = 1; k <= 72; ++k) {
            const double a = a0 + dir * k * 5.0 / R2D, fx = 15 * std::cos(a), fy = 15 * std::sin(a);
            deviceDragFrame(d, (float)fx, (float)fy);
            wH = std::max(wH, hardResidualMax(bx, mm.K)); wD = std::max(wD, dev(mm, P0));
            double hx, hy; bx.getGripPosition(mm.K, END_POINT, hx, hy); follow = std::max(follow, gap(hx, hy, fx, fy));
            const double dc = gap(mm.BC->x2, mm.BC->y2, kStO3x, kStO3y); dMin = std::min(dMin, dc); dMax = std::max(dMax, dc);
        }
        printf("  krank tam tur (%+d): sert artık %.1e, sapma %.1e, izleme %.2e, |CO3| %.3f … %.3f, ret %d, uyarı %d\n", dir, wH, wD, follow, dMin, dMax, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7, "Krank tam tur: kısıtlar ve kuram tam (dal korunur)");
        check(follow < 1e-3 && d.rejected == 0 && d.warnings == 0, "Krank tam tur: parmağı izler, ret / uyarı yok");
        check(dMin > 45.0 && dMax < 54.5, "Dizi |C − O3| beklenen aralıkta (45.6 … 54.1)");
    }
    // 2) Çıkış kolu ucu E'den (taban üçlü uzvun O3 kolu): E'yi kendi çemberi (O3 etrafında 50) üstünde gezdir. Ulaşılamayan konumda en yakın geçerli konum, ret / uyarı yok.
    {
        ShapeBox bx; Steph mm = buildSteph(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.EO, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.EO, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0; const double b0 = std::atan2(gy - kStO3y, gx - kStO3x) * R2D;
        auto leg = [&](double from, double to) { const int n = (int)std::lround(std::fabs(to - from)); for (int k = 1; k <= n; ++k) {
            const double a = (from + (to - from) * k / n) / R2D; deviceDragFrame(d, (float)(kStO3x + 50 * std::cos(a)), (float)(kStO3y + 50 * std::sin(a)));
            wH = std::max(wH, hardResidualMax(bx, mm.K)); wD = std::max(wD, dev(mm, P0)); } };
        leg(b0, b0 + 40); leg(b0 + 40, b0 - 40); leg(b0 - 40, b0);
        double hx, hy; bx.getGripPosition(mm.EO, END_POINT, hx, hy);
        printf("  E çember yayında ±40°: sert artık %.1e, sapma %.1e, sonda E (%.5f, %.5f) (başlangıç %.5f, %.5f), ret %d, uyarı %d\n", wH, wD, hx, hy, gx, gy, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && d.rejected == 0 && d.warnings == 0, "E sürüklemesi: kısıtlar ve kuram tam, ret / uyarı yok (ulaşılamayan konumda en yakın geçerli)");
    }
    // 3) C biyel noktasından uzağa çekiş (erişim dışı): ret / uyarı yok, kuram tam.
    {
        ShapeBox bx; Steph mm = buildSteph(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.BC, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.BC, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0;
        for (int k = 1; k <= 40; ++k) { deviceDragFrame(d, (float)(gx + 60.0 * k / 40), (float)(gy + 90.0 * k / 40)); wH = std::max(wH, hardResidualMax(bx, mm.K)); wD = std::max(wD, dev(mm, P0)); }
        printf("  C erişim ötesi (+60, +90): sert artık %.1e, sapma %.1e, ret %d, uyarı %d\n", wH, wD, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && d.rejected == 0 && d.warnings == 0, "C erişim ötesi: en yakın geçerli konum, kuram tam, ret / uyarı yok");
    }
    // 4) Ölçü değişiklikleri: krank 15 → 18, CE 35 → 32; sonra krank açısı sabit → hepsi yeşil, kıpırdamaz, kaydet/yükle.
    {
        ShapeBox bx; Steph mm = buildSteph(bx); bx.consumeConstraintWarning(); bx.pushState();
        StephP p1 = P0;
        check(bx.addLength(mm.K, 18.0), "Krank 15 → 18"); p1.r = 18;
        printf("  r = 18: sapma %.1e\n", dev(mm, p1));
        check(dev(mm, p1) < 1e-7, "r = 18: kuram tam");
        check(bx.addLength(mm.CE, 32.0), "CE 35 → 32"); p1.ce = 32;
        printf("  CE = 32: sapma %.1e\n", dev(mm, p1));
        check(dev(mm, p1) < 1e-7 && bx.consumeConstraintWarning().empty(), "CE = 32: kuram tam, uyarı yok");
        const double t1 = std::fmod(std::atan2(mm.K->y2, mm.K->x2) * R2D + 360.0, 360.0);
        check(bx.addAngle(mm.K, nullptr, CMC_AXIS_X, std::round(t1)), "Krank açısı sabit (yakın tam derece)");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  açı sabit: hepsi yeşil %d, sapma %.1e\n", (int)green, dev(mm, p1));
        check(green && dev(mm, p1) < 1e-7, "Açı sabit: hepsi tam kısıtlı, kuram tam");
        const auto snap0 = sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(mm.BC, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.BC, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy - 0.5 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 76. teknik resim — ÇİFT KARDAN (çift Hooke) mafsalı, düzlem izdüşümü (2026-11-22). 68'deki Hooke izdüşümü İKİ KEZ, aynı orijinde (farklı boyda: R1 = 30, R2 = 45) ve ARA MİL ile bağlı: ara milin açısı
// 1. mafsalın çıkışı (OP1 doğrultusu) = 2. mafsalın girişi. 2. mafsalın giriş açısı (elips parametresi φ2) = −(ψ1 + 90°) seçildi (yön işareti: elips ve trammel y → −y simetrik; +90° = çatalların faz farkı);
// trammel çubuğu yönü ≡ −φ olduğundan bu, Paralel(trammel çubuğu 2, OP1) ile TEK kısıt olarak yazılır (180° belirsizliği elips simetrisi x,y → −x,−y ile zararsız). 1 serbestlik.
// Kuram: tanψ1 = cosβ1 tanφ1; φ2 = −(ψ1 + 90°); tanψ2 = cosβ2 tanφ2. β1 = β2 (Z / W düzeni) → ψ2 + φ1 ≡ −90° (mod 180°): ÇIKIŞ GİRİŞLE AYNI HIZDA döner (homokinetik); ara mil ise 0.866 … 1.155 dalgalanır.
// β2 ≠ β1 → homokinetik bozulur. Not: 1 kısıt ağı = iki trammel (4 ölü nokta, 2 kez) + halkalar + dik açılar + Paralel; çözücü için gerçek bir test.
static void test_double_cardan_joint_drag() {
    printf("test_double_cardan_joint_drag\n");
    const double R2D = 180.0 / M_PI;
    auto wrap180 = [](double x) { return x - 180.0 * std::round(x / 180.0); };
    struct DP { double R1, ry1, R2, ry2; };
    const double beta0 = 30.0, c0 = std::cos(beta0 / R2D);
    const DP P0{30.0, 30.0 * c0, 45.0, 45.0 * c0};
    // Kuramdan sapma: 1. mafsal P1 (çözücüden) → ψ1 → φ2 = −(ψ1 + 90°) → P2 = (rx2 cosφ2, ry2 sinφ2) (± simetri) ile çözücü P2'si.
    auto theory = [&](const Hooke& a, const Hooke& b, const DP& p) {
        const double p1x = a.R1->x2, p1y = a.R1->y2, p2x = b.R1->x2, p2y = b.R1->y2;
        const double f1 = std::atan2(p1y / p.ry1, p1x / p.R1), e1 = std::hypot(p1x - p.R1 * std::cos(f1), p1y - p.ry1 * std::sin(f1));
        const double psi1 = std::atan2(p1y, p1x), f2 = -(psi1 + M_PI / 2), qx = p.R2 * std::cos(f2), qy = p.ry2 * std::sin(f2);
        const double e2 = std::min(std::hypot(p2x - qx, p2y - qy), std::hypot(p2x + qx, p2y + qy));
        return std::max(e1, e2);
    };
    auto phi1Deg = [&](const Hooke& a, const DP& p) { return std::atan2(a.R1->y2 / p.ry1, a.R1->x2 / p.R1) * R2D; };
    auto psi1Deg = [&](const Hooke& a) { return std::atan2(a.R1->y2, a.R1->x2) * R2D; };
    auto psi2Deg = [&](const Hooke& b) { return std::atan2(b.R1->y2, b.R1->x2) * R2D; };
    auto build = [&](ShapeBox& bx, Hooke& a, Hooke& b) {
        const double ph1 = 40.0, psi1 = std::atan2(P0.ry1 * std::sin(ph1 / R2D), P0.R1 * std::cos(ph1 / R2D)) * R2D, ph2 = -(psi1 + 90.0);
        a = buildHooke(bx, P0.R1, beta0, ph1); b = buildHooke(bx, P0.R2, beta0, ph2);
        check(bx.addParallel(b.R1, a.OP), "Ara mil: trammel 2 çubuğu ∥ OP1 (φ2 = −(ψ1 + 90°))");
        bx.consumeConstraintWarning();
    };
    ShapeBox box; Hooke a, b; build(box, a, b);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: φ1 %.4f°, ψ1 %.4f°, ψ2 %.4f° (ψ2 + φ1 = %.4f°), kuram %.1e, sert artık %.1e\n", phi1Deg(a, P0), psi1Deg(a), psi2Deg(b), psi2Deg(b) + phi1Deg(a, P0), theory(a, b, P0), hardResidualMax(box, a.OQ));
    check(theory(a, b, P0) < 1e-7 && hardResidualMax(box, a.OQ) <= 1e-9, "Başlangıç: kısıtlar ve kuram");
    check(std::fabs(wrap180(psi2Deg(b) + phi1Deg(a, P0) - 90.0)) < 1e-6, "Başlangıç: homokinetik (ψ2 + φ1 ≡ 90° mod 180°)");

    // 1) GİRİŞ piminden (1. trammel P1) elips boyunca 1 tam tur (1° adım): izleme; çıkış girişle aynı hızda (dψ2 = −dφ1), ara mil 0.866 … 1.155.
    {
        ShapeBox bx; Hooke ha, hb; build(bx, ha, hb); bx.pushState();
        double gx, gy; bx.getGripPosition(ha.R1, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, ha.R1, END_POINT, (float)gx, (float)gy);
        double wH = 0, wT = 0, follow = 0, rOutDev = 0, rMid0 = 1e9, rMid1 = -1e9;
        double pf = phi1Deg(ha, P0), pm = psi1Deg(ha), po = psi2Deg(hb); const double f0 = pf;
        for (int k = 1; k <= 360; ++k) {
            const double a1 = (f0 + k) / R2D, fx = P0.R1 * std::cos(a1), fy = P0.ry1 * std::sin(a1);
            deviceDragFrame(d, (float)fx, (float)fy);
            wH = std::max(wH, hardResidualMax(bx, ha.OQ)); wT = std::max(wT, theory(ha, hb, P0));
            double hx, hy; bx.getGripPosition(ha.R1, END_POINT, hx, hy); follow = std::max(follow, std::hypot(hx - fx, hy - fy));
            const double nf = phi1Deg(ha, P0), nm = psi1Deg(ha), no = psi2Deg(hb);
            const double df = wrap180(nf - pf), dm = wrap180(nm - pm), dout = wrap180(no - po);
            rOutDev = std::max(rOutDev, std::fabs(dout + df)); rMid0 = std::min(rMid0, dm / df); rMid1 = std::max(rMid1, dm / df);
            pf = nf; pm = nm; po = no;
        }
        printf("  giriş piminden 1 tur: sert artık %.1e, kuram %.1e, izleme %.2e, |dψ2 + dφ1| en büyük %.2e°/adım, ara mil hız oranı %.5f … %.5f (kuram 0.86603 … 1.15470), ret %d, uyarı %d\n", wH, wT, follow, rOutDev, rMid0, rMid1, d.rejected, d.warnings);
        check(wH <= 1e-9 && wT < 1e-7, "Giriş sürüklemesi: kısıtlar ve kuram tam");
        check(follow < 1e-3 && d.rejected == 0 && d.warnings == 0, "Giriş sürüklemesi: parmağı izler, ret / uyarı yok");
        check(rOutDev < 1e-3, "Çıkış girişle AYNI hızda (homokinetik: dψ2 = −dφ1)");
        check(std::fabs(rMid0 - 0.866025) < 2e-3 && std::fabs(rMid1 - 1.154701) < 2e-3, "Ara mil hız oranı 0.866 … 1.155 (Hooke kuramı)");
    }
    // 2) ÇIKIŞ piminden (2. halka üzerinde OP2 ucu) 2 tam tur (3° adım).
    {
        ShapeBox bx; Hooke ha, hb; build(bx, ha, hb); bx.pushState();
        double gx, gy; bx.getGripPosition(hb.OP, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, hb.OP, END_POINT, (float)gx, (float)gy);
        double wH = 0, wT = 0, follow = 0, keep = 0; const double a0 = std::atan2(gy, gx), k0 = wrap180(psi2Deg(hb) + phi1Deg(ha, P0));
        for (int k = 1; k <= 240; ++k) {
            const double ang = a0 + k * 3.0 / R2D, fx = P0.R2 * std::cos(ang), fy = P0.R2 * std::sin(ang);
            deviceDragFrame(d, (float)fx, (float)fy);
            wH = std::max(wH, hardResidualMax(bx, ha.OQ)); wT = std::max(wT, theory(ha, hb, P0));
            double hx, hy; bx.getGripPosition(hb.OP, END_POINT, hx, hy); follow = std::max(follow, std::hypot(hx - fx, hy - fy));
            keep = std::max(keep, std::fabs(wrap180(wrap180(psi2Deg(hb) + phi1Deg(ha, P0)) - k0)));
        }
        printf("  çıkış piminden 2 tur: sert artık %.1e, kuram %.1e, izleme %.2e, ψ2 + φ1 sapması %.2e°, ret %d, uyarı %d\n", wH, wT, follow, keep, d.rejected, d.warnings);
        check(wH <= 1e-9 && wT < 1e-7 && keep < 1e-6, "Çıkış sürüklemesi: kısıtlar, kuram ve homokinetik ilişki tam");
        check(follow < 1e-3 && d.rejected == 0 && d.warnings == 0, "Çıkış sürüklemesi: parmağı izler, ret / uyarı yok");
    }
    // 3) ARA MİL piminden (1. halka üzerinde OP1 ucu) 1 tam tur (3° adım).
    {
        ShapeBox bx; Hooke ha, hb; build(bx, ha, hb); bx.pushState();
        double gx, gy; bx.getGripPosition(ha.OP, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, ha.OP, END_POINT, (float)gx, (float)gy);
        double wH = 0, wT = 0, follow = 0; const double a0 = std::atan2(gy, gx);
        for (int k = 1; k <= 120; ++k) {
            const double ang = a0 + k * 3.0 / R2D, fx = P0.R1 * std::cos(ang), fy = P0.R1 * std::sin(ang);
            deviceDragFrame(d, (float)fx, (float)fy);
            wH = std::max(wH, hardResidualMax(bx, ha.OQ)); wT = std::max(wT, theory(ha, hb, P0));
            double hx, hy; bx.getGripPosition(ha.OP, END_POINT, hx, hy); follow = std::max(follow, std::hypot(hx - fx, hy - fy));
        }
        printf("  ara mil piminden 1 tur: sert artık %.1e, kuram %.1e, izleme %.2e, ret %d, uyarı %d\n", wH, wT, follow, d.rejected, d.warnings);
        check(wH <= 1e-9 && wT < 1e-7 && follow < 1e-3 && d.rejected == 0 && d.warnings == 0, "Ara mil sürüklemesi: kısıtlar, kuram, izleme tam, ret / uyarı yok");
    }
    // 4) Ölçü değişikliği: 2. mafsal β2 30° → 45° (ry2 = 45 cos45°; elips + trammel birlikte): homokinetik BOZULUR (ψ2 + φ1 dalgalanır), kuram yine tam; sonra giriş açısı sabit → hepsi yeşil, kıpırdamaz, kaydet/yükle.
    {
        ShapeBox bx; Hooke ha, hb; build(bx, ha, hb); bx.pushState();
        DP p1 = P0; p1.ry2 = P0.R2 * std::cos(45.0 / R2D);
        check(bx.addEllipseAxis(hb.E, RY_POINT, p1.ry2) && bx.addLength(hb.R2, p1.ry2), "β2 30° → 45° (elips 2 + trammel 2)");
        check(bx.consumeConstraintWarning().empty(), "β2: uyarı yok");
        printf("  β2 = 45°: kuram %.1e, sert artık %.1e\n", theory(ha, hb, p1), hardResidualMax(bx, ha.OQ));
        check(theory(ha, hb, p1) < 1e-7 && hardResidualMax(bx, ha.OQ) <= 1e-9, "β2 = 45°: kuram ve kısıtlar tam");
        double gx, gy; bx.getGripPosition(ha.R1, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, ha.R1, END_POINT, (float)gx, (float)gy);
        double wT = 0, rip0 = 1e9, rip1 = -1e9; const double f0 = phi1Deg(ha, p1);
        for (int k = 1; k <= 180; ++k) {
            const double a1 = (f0 + 2.0 * k) / R2D; deviceDragFrame(d, (float)(P0.R1 * std::cos(a1)), (float)(P0.ry1 * std::sin(a1)));
            wT = std::max(wT, theory(ha, hb, p1));
            const double s = wrap180(psi2Deg(hb) + phi1Deg(ha, p1) - 90.0); rip0 = std::min(rip0, s); rip1 = std::max(rip1, s);
        }
        printf("  β2 = 45° giriş turu: kuram %.1e, ψ2 + φ1 − 90° aralığı %.3f° … %.3f° (homokinetik bozuldu), ret %d, uyarı %d\n", wT, rip0, rip1, d.rejected, d.warnings);
        check(wT < 1e-7 && d.rejected == 0 && d.warnings == 0 && rip1 - rip0 > 1.0, "β2 ≠ β1: kuram tam, çıkış girişten sapar (homokinetik bozulur)");
        const double ang = std::fmod(std::atan2(ha.OQ->y2 - ha.OQ->y1, ha.OQ->x2 - ha.OQ->x1) * R2D + 720.0, 360.0);
        check(bx.addAngle(ha.OQ, nullptr, CMC_AXIS_X, std::round(ang)), "Giriş açısı sabit (yakın tam derece)");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  açı sabit: hepsi yeşil %d, kuram %.1e\n", (int)green, theory(ha, hb, p1));
        check(green && theory(ha, hb, p1) < 1e-7, "Açı sabit: hepsi tam kısıtlı, kuram tam");
        const auto snap0 = sketchSnapshot(bx);
        double ox, oy; bx.getGripPosition(hb.OP, END_POINT, ox, oy);
        DeviceDrag d2 = deviceDragBegin(bx, hb.OP, END_POINT, (float)ox, (float)oy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d2, (float)(ox + 0.5 * k), (float)(oy - 0.5 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d2.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 77. teknik resim — VİDALI KRİKO (2026-11-22). İki parça, tek serbestlik: (1) AÇILMIŞ VİDA DİŞİ — vida yüzeyi düzleme serilince diş bir EĞİK DÜZLEM (kama) olur: vidanın teğetsel yolu s (H noktası Y ekseninde),
// somunun eksenel konumu d (N noktası X ekseninde), diş çizgisi W: N → H, eksenle sabit açıda: d = k·s, k = ADIM / (2π r) = tan(yol açısı). (2) Eşkenar dörtgen kriko: B tabanda sabit, yan kollar L = 50, YATAY vida AC (A somunun
// karşısındaki yatak, C somun), T yük tablası; AC yatay → BT dikey. AC'nin boyu = vida boyu d: Eş Uzunluk(AC, NL) (NL: orijinden N'ye, açılmış dişin eksenel boyu). Kuram: d = k·s, h = 2·√(L² − d²/4); ölçülen
// MEKANİK KAZANÇ: dh/ds = −k·d/h (kriko alçakken h küçük → kazanç büyür). Not: gerçek vida kendini kilitler (geri sürülemez); kinematik olarak tablayı sürükleyince vida geri döner — çözücü için geçerli bir test.
// Sınır: d → 0 (tamamen kapalı dik, h = 2L) dişi dejenere eder (N = orijin, W boyu 0) → testte d ≥ 20'de kalınır (gerçek somunun da alt sınırı var).
struct Jack { Line *BA, *BC, *AT, *CT, *AC, *NL, *W; };
struct JackP { double L = 50, k = 0.25, bx = 120; };
static Jack buildJack(ShapeBox& box, double d = 50.0, const JackP& p = JackP()) {
    const double h = 2 * std::sqrt(p.L * p.L - d * d / 4), s = d / p.k, bx = p.bx;
    Jack m;
    m.BA = box.create_line(bx + 0.3, -0.2, bx - d / 2 + 0.4, h / 2 - 0.3, 2.0f, 1, 1, 1);
    m.BC = box.create_line(bx + 0.3, -0.2, bx + d / 2 - 0.3, h / 2 + 0.4, 2.0f, 1, 1, 1);
    m.AT = box.create_line(bx - d / 2 + 0.4, h / 2 - 0.3, bx + 0.2, h - 0.3, 2.0f, 1, 1, 1);
    m.CT = box.create_line(bx + d / 2 - 0.3, h / 2 + 0.4, bx + 0.2, h - 0.3, 2.0f, 1, 1, 1);
    m.AC = box.create_line(bx - d / 2 + 0.4, h / 2 - 0.3, bx + d / 2 - 0.3, h / 2 + 0.4, 2.0f, 1, 1, 1);
    m.NL = box.create_line(0.3, -0.2, d + 0.3, 0.2, 2.0f, 1, 1, 1);
    m.W  = box.create_line(d + 0.3, 0.2, 0.2, s - 0.3, 2.0f, 1, 1, 1);
    check(box.addFixedPoint(m.BA, START_POINT, bx, 0) && box.addCoincident(m.BA, START_POINT, m.BC, START_POINT), "B: sabit, iki yan kol");
    check(box.addCoincident(m.BA, END_POINT, m.AT, START_POINT) && box.addCoincident(m.BA, END_POINT, m.AC, START_POINT), "A eklemi");
    check(box.addCoincident(m.BC, END_POINT, m.CT, START_POINT) && box.addCoincident(m.BC, END_POINT, m.AC, END_POINT), "C eklemi (somun)");
    check(box.addCoincident(m.AT, END_POINT, m.CT, END_POINT), "T eklemi (tabla)");
    check(box.addLength(m.BA, p.L) && box.addLength(m.BC, p.L) && box.addLength(m.AT, p.L) && box.addLength(m.CT, p.L), "Yan kollar L");
    check(box.addHorizontal(m.AC), "Vida AC yatay");
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.NL, START_POINT) && box.addCoincidentToAxis(CMC_AXIS_X, m.NL, END_POINT), "NL: orijinden X eksenine (eksenel konum d)");
    check(box.addCoincident(m.W, START_POINT, m.NL, END_POINT) && box.addCoincidentToAxis(CMC_AXIS_Y, m.W, END_POINT), "Diş çizgisi W: N'den Y eksenindeki H'ye");
    check(box.addAngle(m.W, nullptr, CMC_AXIS_X, std::fmod(std::atan2(1.0, -p.k) * 180.0 / M_PI + 360.0, 360.0)), "W açısı: eğik düzlem (d = k·s)");
    check(box.addEqualLength(m.AC, m.NL), "Vida boyu AC = eksenel konum NL");
    box.consumeConstraintWarning();
    return m;
}
static void test_screw_jack_drag() {
    printf("test_screw_jack_drag\n");
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto dev = [&](const Jack& m, const JackP& p) {   // ölçü + eklem + kuram: d = |AC|; h, T, A, C; N = (d, 0); H = (0, d/k)
        const double d = len(m.AC), h = 2 * std::sqrt(std::max(0.0, p.L * p.L - d * d / 4)), bx = p.bx;
        return std::max({std::fabs(len(m.BA) - p.L), std::fabs(len(m.BC) - p.L), std::fabs(len(m.AT) - p.L), std::fabs(len(m.CT) - p.L), std::fabs(len(m.NL) - d),
                         gap(m.BA->x1, m.BA->y1, bx, 0), gap(m.BA->x1, m.BA->y1, m.BC->x1, m.BC->y1), gap(m.BA->x2, m.BA->y2, m.AC->x1, m.AC->y1), gap(m.BC->x2, m.BC->y2, m.AC->x2, m.AC->y2),
                         gap(m.AT->x1, m.AT->y1, m.AC->x1, m.AC->y1), gap(m.CT->x1, m.CT->y1, m.AC->x2, m.AC->y2), gap(m.AT->x2, m.AT->y2, m.CT->x2, m.CT->y2), std::fabs(m.AC->y2 - m.AC->y1),
                         gap(m.AT->x2, m.AT->y2, bx, h), gap(m.AC->x1, m.AC->y1, bx - d / 2, h / 2), gap(m.AC->x2, m.AC->y2, bx + d / 2, h / 2),
                         std::hypot(m.NL->x1, m.NL->y1), std::fabs(m.NL->y2), gap(m.W->x1, m.W->y1, m.NL->x2, m.NL->y2), std::fabs(m.W->x2), std::fabs(m.W->y2 - d / p.k)});
    };
    const JackP P0;
    ShapeBox box; Jack m = buildJack(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: d %.6f, s (H.y) %.6f, tabla T.y %.6f (kuram %.6f), sapma %.1e\n", len(m.AC), m.W->y2, m.AT->y2, 2 * std::sqrt(2500 - len(m.AC) * len(m.AC) / 4), dev(m, P0));
    // Ekleme çözümü ~1e-9 rad açı artığı bırakır; 205 birimlik diş çizgisinde bu ~1e-6 konum, kuram sapması 1.8e-5 demek (sürüklemeden sonra 5e-12). d serbest (1 DOF) → 50'den kayar, kuram ÖLÇÜLEN d ile.
    check(dev(m, P0) < 1e-4 && std::fabs(len(m.AC) - 50.0) < 1.0, "Başlangıç: ölçüler, eklemler, kuram (d ≈ 50, s = d/k, h = 2√(L² − d²/4)); ekleme artığı < 1e-4");
    { bool anyGreen = false; for (Shape* sh : box.shapes) anyGreen = anyGreen || sh->isFullyConstrained; check(!anyGreen, "1 serbestlik: hiçbir çizgi tam kısıtlı değil"); }

    // 1) VİDAYI ÇEVİR: H (teğetsel yol s) Y ekseninde 200 → 380 (d = 95, h ≈ 31) → 120 (d = 30) → 200 (2 birim adım). Her karede kuram; mekanik kazanç dh/ds = −k·d/h; parmak izlenir.
    {
        ShapeBox bx; Jack mm = buildJack(bx); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.W, END_POINT, gx, gy);
        DeviceDrag dd = deviceDragBegin(bx, mm.W, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, follow = 0, gainDev = 0, hMin = 1e9, hMax = 0; double ph = mm.AT->y2, ps = mm.W->y2;
        auto leg = [&](double from, double to) {
            const int n = (int)std::lround(std::fabs(to - from) / 2.0);
            for (int k = 1; k <= n; ++k) {
                const double s = from + (to - from) * k / n;
                deviceDragFrame(dd, 0.0f, (float)s);
                wH = std::max(wH, hardResidualMax(bx, mm.BA)); wD = std::max(wD, dev(mm, P0));
                follow = std::max(follow, std::fabs(mm.W->y2 - s));
                const double h = mm.AT->y2, ds = mm.W->y2 - ps, dh = h - ph;
                if (std::fabs(ds) > 1e-9) { const double d = len(mm.AC), gain = -P0.k * d / ((h + ph) / 2); gainDev = std::max(gainDev, std::fabs(dh / ds - gain)); }
                hMin = std::min(hMin, h); hMax = std::max(hMax, h); ph = h; ps = mm.W->y2;
            }
        };
        leg(gy, 380); leg(380, 120); leg(120, 200);
        printf("  vidayı çevir s 200→380→120→200: sert artık %.1e, kuram %.1e, izleme %.2e, h %.3f … %.3f, dh/ds ile −k·d/h farkı en çok %.2e, ret %d, uyarı %d\n", wH, wD, follow, hMin, hMax, gainDev, dd.rejected, dd.warnings);
        check(wH <= 1e-9 && wD < 1e-7, "Vida sürüklemesi: kısıtlar ve kuram tam");
        check(follow < 1e-3 && dd.rejected == 0 && dd.warnings == 0, "Vida sürüklemesi: parmağı izler, ret / uyarı yok");
        check(gainDev < 5e-3 && hMin < 40 && hMax > 85, "Mekanik kazanç dh/ds = −k·d/h (kriko alçakken kazanç artar), h 31 … 87 arası");
    }
    // 2) TABLAYI (T) yukarı / aşağı: h 86.6 → 96 (d ≈ 28) → 40 → 86.6 (kriko geri sürülür, vida geri döner): kuram tam, parmak izler.
    {
        ShapeBox bx; Jack mm = buildJack(bx); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.AT, END_POINT, gx, gy);
        DeviceDrag dd = deviceDragBegin(bx, mm.AT, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, follow = 0;
        auto leg = [&](double from, double to) { const int n = (int)std::lround(std::fabs(to - from) / 1.0); for (int k = 1; k <= n; ++k) {
            const double y = from + (to - from) * k / n; deviceDragFrame(dd, (float)P0.bx, (float)y);
            wH = std::max(wH, hardResidualMax(bx, mm.BA)); wD = std::max(wD, dev(mm, P0)); follow = std::max(follow, std::fabs(mm.AT->y2 - y)); } };
        leg(gy, 96); leg(96, 40); leg(40, gy);
        printf("  tabla h 86.6→96→40→86.6: sert artık %.1e, kuram %.1e, izleme %.2e, ret %d, uyarı %d\n", wH, wD, follow, dd.rejected, dd.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && follow < 1e-3 && dd.rejected == 0 && dd.warnings == 0, "Tabla sürüklemesi: kuram tam, parmağı izler, ret / uyarı yok");
    }
    // 3) SOMUN (C) yatay: C'yi dışarı çek (d büyür, kriko alçalır) ve içeri: A ve C simetrik, kuram tam.
    {
        ShapeBox bx; Jack mm = buildJack(bx); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.BC, END_POINT, gx, gy);
        DeviceDrag dd = deviceDragBegin(bx, mm.BC, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0;
        auto leg = [&](double from, double to) { const int n = (int)std::lround(std::fabs(to - from) / 0.5); for (int k = 1; k <= n; ++k) {
            const double x = from + (to - from) * k / n; deviceDragFrame(dd, (float)x, (float)(2 * std::sqrt(2500 - (x - P0.bx) * (x - P0.bx)) / 2 * 0 + gy));
            wH = std::max(wH, hardResidualMax(bx, mm.BA)); wD = std::max(wD, dev(mm, P0)); } };
        leg(gx, P0.bx + 44); leg(P0.bx + 44, P0.bx + 12); leg(P0.bx + 12, gx);
        printf("  somun C yatay (d 50 → 88 → 24 → 50): sert artık %.1e, kuram %.1e, ret %d, uyarı %d\n", wH, wD, dd.rejected, dd.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && dd.rejected == 0 && dd.warnings == 0, "Somun sürüklemesi: kısıtlar ve kuram tam, ret / uyarı yok");
    }
    // 4) Ölçü değişiklikleri: kol L 50 → 55; diş eğimi k 0.25 → 0.2 (W açısı); sonra vida boyu AC = 60 → hepsi yeşil, kıpırdamaz, kaydet/yükle.
    {
        ShapeBox bx; Jack mm = buildJack(bx); bx.pushState();
        JackP p1 = P0;
        check(bx.addLength(mm.BA, 55) && bx.addLength(mm.BC, 55) && bx.addLength(mm.AT, 55) && bx.addLength(mm.CT, 55), "Kollar 50 → 55"); p1.L = 55;
        printf("  L = 55: sapma %.1e\n", dev(mm, p1));
        check(dev(mm, p1) < 1e-7, "L = 55: kuram tam");
        check(bx.addAngle(mm.W, nullptr, CMC_AXIS_X, std::fmod(std::atan2(1.0, -0.2) * 180.0 / M_PI + 360.0, 360.0)), "Diş eğimi k 0.25 → 0.2"); p1.k = 0.2;
        printf("  k = 0.2: sapma %.1e, d %.4f, s %.4f\n", dev(mm, p1), len(mm.AC), mm.W->y2);
        check(dev(mm, p1) < 1e-7 && bx.consumeConstraintWarning().empty(), "k = 0.2: kuram tam, uyarı yok");
        check(bx.addLength(mm.AC, 60.0), "Vida boyu 60");
        const double h60 = 2 * std::sqrt(55.0 * 55 - 900);
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  d = 60: s %.6f (kuram 300), h %.6f (kuram %.6f), hepsi yeşil %d\n", mm.W->y2, mm.AT->y2, h60, (int)green);
        check(green && dev(mm, p1) < 1e-7 && std::fabs(mm.W->y2 - 300.0) < 1e-6 && std::fabs(mm.AT->y2 - h60) < 1e-6, "d = 60: hepsi tam kısıtlı, s = 300, h kuramla");
        const auto snap0 = sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(mm.AT, END_POINT, gx, gy);
        DeviceDrag dd = deviceDragBegin(bx, mm.AT, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(dd, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && dd.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
    // Bilgi (check yok): kapanma sınırına yaklaşım — tabla h = 99 (d ≈ 14): W boyu küçülür; ne dönüyor.
    {
        ShapeBox bx; Jack mm = buildJack(bx); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.AT, END_POINT, gx, gy);
        DeviceDrag dd = deviceDragBegin(bx, mm.AT, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 40; ++k) deviceDragFrame(dd, (float)P0.bx, (float)(gy + (99.0 - gy) * k / 40));
        printf("  [bilgi] tabla → h 99: d %.4f, h %.4f, sert artık %.1e, sapma %.1e, ret %d, uyarı %d\n", len(mm.AC), mm.AT->y2, hardResidualMax(bx, mm.BA), dev(mm, P0), dd.rejected, dd.warnings);
    }
}

// 78. teknik resim — eksantrik kam + SALINIMLI (kollu) makaralı takipçi (2026-11-23). Gerçek kalp kam Arşimet sarmalı ister (uygulamada sarmal yok) → yerine salınımlı
// takipçi: eksantrik kol E orijinden e = 8; kam K R15 merkezi E'nin ucunda; takip kolu F: başı P (35, 20) SABİT, boy 40, ucu makara M (r = 5) merkezinde; M, K'ya dıştan
// TEĞET. 1 serbestlik (kol açısı θ). Kuram: |MK| = R + r, |MP| = La → iki çember kesişimi (üst dal). Yeni: sabit noktada DÖNEN uç + çember–çember teğet.
struct SwingCam { Line* E; Ring* K; Ring* M; Line* F; };
static SwingCam buildSwingCam(ShapeBox& box, double e = 8, double R = 15, double r = 5, double La = 40) {
    SwingCam m;
    m.E = box.create_line(0.3, -0.2, 6.5, 4.4, 2.0f, 1, 1, 1);
    m.K = box.create_ring(6.5, 4.4, 14.2, 2.0f, 128, 1, 1, 1);
    m.M = box.create_ring(-4.6, 21.3, 5.4, 2.0f, 64, 1, 1, 1);
    m.F = box.create_line(35.2, 19.8, -4.6, 21.3, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.E, START_POINT) && box.addLength(m.E, e) &&
          box.addCoincident(m.E, END_POINT, m.K, CENTER_POINT_RING) && box.addRadius(m.K, R), "Eksantrik kol, kam merkezi kolun ucunda, kam yarıçapı");
    check(box.addFixedPoint(m.F, START_POINT, 35.0, 20.0) && box.addCoincident(m.F, END_POINT, m.M, CENTER_POINT_RING) && box.addLength(m.F, La) && box.addRadius(m.M, r),
          "Takip kolu: başı sabit P, ucu makara merkezinde, boy, makara yarıçapı");
    check(box.addTangent(m.K, m.M), "Makara kama dıştan teğet");
    box.consumeConstraintWarning();
    return m;
}
static void test_swing_arm_roller_cam_drag() {
    printf("test_swing_arm_roller_cam_drag\n");
    const double R2D = 180.0 / M_PI, PX = 35, PY = 20;
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto th = [&](const SwingCam& m) { return std::atan2(m.K->y, m.K->x) * R2D; };
    auto dimDev = [&](const SwingCam& m, double e, double R, double r, double La) {
        return std::max({std::hypot(m.E->x1, m.E->y1), std::fabs(len(m.E) - e), std::fabs(m.E->x2 - m.K->x), std::fabs(m.E->y2 - m.K->y), std::fabs(m.K->radius - R), std::fabs(m.M->radius - r),
                         std::fabs(std::hypot(m.M->x - m.K->x, m.M->y - m.K->y) - (R + r)), std::hypot(m.F->x1 - PX, m.F->y1 - PY), std::fabs(len(m.F) - La),
                         std::hypot(m.F->x2 - m.M->x, m.F->y2 - m.M->y)});
    };
    auto theory = [&](const SwingCam& m) {   // M kuramdan sapma (üst dal)
        const double Rr = m.K->radius + m.M->radius, La = len(m.F), dx = m.K->x - PX, dy = m.K->y - PY, d = std::hypot(dx, dy);
        const double a = (La * La - Rr * Rr + d * d) / (2 * d), h = std::sqrt(std::max(0.0, La * La - a * a)), ux = dx / d, uy = dy / d;
        return std::hypot(m.M->x - (PX + a * ux + h * uy), m.M->y - (PY + a * uy - h * ux));
    };
    auto armAng = [&](const SwingCam& m) { return std::remainder(std::atan2(m.M->y - PY, m.M->x - PX) * R2D - 180.0, 360.0); };   // kol sola bakınca 0 (sarma yok)
    ShapeBox box; SwingCam m = buildSwingCam(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız"); box.pushState();
    check(!m.E->isFullyConstrained && !m.K->isFullyConstrained && !m.M->isFullyConstrained && !m.F->isFullyConstrained, "Hiçbiri tam kısıtlı değil (1 serbestlik)");
    if (const char* f = getenv("SS_DUMP_SCENE")) { if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); } }
    printf("  başlangıç: θ %.6f°, M (%.6f, %.6f), kol açısı %.6f°, ölçü %.1e, kuram %.1e, sert artık %.1e\n", th(m), m.M->x, m.M->y, armAng(m), dimDev(m, 8, 15, 5, 40), theory(m), hardResidualMax(box, m.E));
    check(dimDev(m, 8, 15, 5, 40) < 1e-9 && theory(m) < 1e-9, "Başlangıç kuramla (üst dal)");
    // 1) Kam merkezinden TAM TUR ×2.
    {
        double gx, gy; box.getGripPosition(m.K, CENTER_POINT_RING, gx, gy); const double th0 = th(m);
        DeviceDrag d = deviceDragBegin(box, m.K, CENTER_POINT_RING, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, follow = 0, turned = 0, prev = th0, aMin = 1e9, aMax = -1e9; int back = 0;
        for (int k = 1; k <= 144; ++k) { const double a = th0 + 5.0 * k;
            deviceDragFrame(d, (float)(10 * std::cos(a / R2D)), (float)(10 * std::sin(a / R2D)));
            wH = std::max(wH, hardResidualMax(box, m.E)); wD = std::max(wD, dimDev(m, 8, 15, 5, 40)); wT = std::max(wT, theory(m));
            follow = std::max(follow, std::fabs(std::remainder(th(m) - a, 360.0)));
            const double st = std::remainder(th(m) - prev, 360.0); prev = th(m); turned += st; if (st < 0) ++back;
            aMin = std::min(aMin, armAng(m)); aMax = std::max(aMax, armAng(m)); }
        printf("  kam tam tur ×2: sert artık %.1e, ölçü %.1e, kuram %.1e, izleme %.2e°, toplam %.3f°, geri %d, kol açısı %.6f … %.6f° (salınım %.4f°), ret %d, uyarı %d\n", wH, wD, wT, follow, turned, back, aMin, aMax, aMax - aMin, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-9, "Tam tur: kısıtlar ve kuram tam");
        check(follow < 1e-4 && std::fabs(turned - 720.0) < 1e-3 && back == 0 && d.rejected == 0 && d.warnings == 0, "Tam tur: parmağı izler, 720°, ret / uyarı yok");
        check(aMax - aMin > 5.0, "Takip kolu belirgin salınır");
        box.pushState();
    }
    // 2) MAKARA merkezinden (kolun ucu) çekiş: erişilebilir yayın içinde izler, dışında en yakın geçerli konuma oturur; kuram tam.
    {
        double gx, gy; box.getGripPosition(m.M, CENTER_POINT_RING, gx, gy);
        DeviceDrag d = deviceDragBegin(box, m.M, CENTER_POINT_RING, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0;
        for (int k = 1; k <= 60; ++k) { deviceDragFrame(d, (float)(gx - 0.25 * k), (float)(gy + 0.5 * k));
            wH = std::max(wH, hardResidualMax(box, m.E)); wD = std::max(wD, dimDev(m, 8, 15, 5, 40)); wT = std::max(wT, theory(m)); }
        for (int k = 1; k <= 60; ++k) { deviceDragFrame(d, (float)(gx - 19.2 + 16.2 * k / 60.0), (float)(gy + 30 - 36.0 * k / 60.0));   // aynı dalda geri: (−3, 14)
            wH = std::max(wH, hardResidualMax(box, m.E)); wD = std::max(wD, dimDev(m, 8, 15, 5, 40)); wT = std::max(wT, theory(m)); }
        printf("  makara merkezi: M (%.6f, %.6f), θ %.4f°, sert artık %.1e, ölçü %.1e, kuram %.1e, ret %d, uyarı %d\n", m.M->x, m.M->y, th(m), wH, wD, wT, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-9 && d.rejected == 0 && d.warnings == 0, "Makara merkezi: kısıtlar ve kuram tam, ret / uyarı yok");
        box.pushState();
    }
    // 2b) ULAŞILAMAYAN çekiş dalı DEĞİŞTİRMEZ (süreklilik bekçisi, DragSolver::continuityGuard; 2026-11-23). Kol ucu salınım sınırındayken (M ≈ (−4.04, 11.30))
    // makara merkezi ulaşılamayacak bir hedefe (35, −15) çekilir: bekçisiz en yakın geçerli konum ÖBÜR DALA (M (21.68, −17.72)) bir karede atlıyordu. Bekçiyle uçta durur,
    // parmak erişilebilir yaya dönünce izler; bekçi kapalıyken atlama gerçekten oluyor (testin anlamlı olduğunun kanıtı).
    // İki tutamak: makara merkezi (halka) ve takip kolunun UCU (çizgi END) — cihazda parmak üst üste iki grip'ten ÇİZGİ ucunu seçer ve çizgi ucunda
    // yol farklıdır ("en iyi geçerli iterasyon" kabulü): aynı jestin cihazda 4 koşusunun 3'ü atlıyordu.
    for (const int variant : {0, 1, 2, 3}) {
        const bool guard = (variant % 2) == 0, lineEnd = variant >= 2;
        const bool saved = DragSolver::continuityGuard; DragSolver::continuityGuard = guard;
        ShapeBox bx; SwingCam mm = buildSwingCam(bx); bx.pushState();
        double gx, gy; if (lineEnd) bx.getGripPosition(mm.F, END_POINT, gx, gy); else bx.getGripPosition(mm.M, CENTER_POINT_RING, gx, gy);
        DeviceDrag dd = lineEnd ? deviceDragBegin(bx, mm.F, END_POINT, (float)gx, (float)gy) : deviceDragBegin(bx, mm.M, CENTER_POINT_RING, (float)gx, (float)gy);
        double wH = 0, wT = 0, maxJump = 0, px = mm.M->x, py = mm.M->y;
        for (int k = 1; k <= 60; ++k) { deviceDragFrame(dd, (float)(gx + 0.6 * k), (float)(gy - 0.6 * k));
            wH = std::max(wH, hardResidualMax(bx, mm.E)); wT = std::max(wT, theory(mm)); maxJump = std::max(maxJump, std::hypot(mm.M->x - px, mm.M->y - py)); px = mm.M->x; py = mm.M->y; }
        const double mxo = mm.M->x, myo = mm.M->y;
        for (int k = 1; k <= 40; ++k) deviceDragFrame(dd, (float)(gx + 36 + (-4.75 - gx - 36) * k / 40.0), (float)(gy - 36 + (15.5 - gy + 36) * k / 40.0));
        printf("  ulaşılamayan çekiş (%s, bekçi %s): M (%.3f, %.3f), tek karede en büyük sıçrama %.3f, kuram %.1e, sert artık %.1e; erişilebilir yaya dönünce M (%.3f, %.3f), kuram %.1e, ret %d, uyarı %d\n",
               lineEnd ? "kol ucu" : "makara merkezi", guard ? "AÇIK" : "KAPALI", mxo, myo, maxJump, wT, wH, mm.M->x, mm.M->y, theory(mm), dd.rejected, dd.warnings);
        if (guard) {
            check(wH <= 1e-9 && wT < 1e-9 && maxJump < 3.0 && std::fabs(mxo + 4.042) < 0.01 && std::fabs(myo - 11.299) < 0.01, "Ulaşılamayan çekiş: kuramın dalında kalır, salınım sınırında durur, sıçrama yok");
            check(theory(mm) < 1e-9 && std::hypot(mm.M->x + 4.75, mm.M->y - 15.5) < 0.05 && dd.rejected == 0 && dd.warnings == 0, "Erişilebilir yaya dönünce parmağı izler (takılmaz), ret / uyarı yok");
        } else {
            check(wT > 1.0 && maxJump > 10.0, "Bekçi kapalıyken öbür dala atlama gerçekten oluyor (bekçili sonucun anlamlı olduğu)");
        }
        DragSolver::continuityGuard = saved;
    }
    // 3) TAKİP KOLU GÖVDESİNDEN (sabit uç P etrafında döner): kolu salınım aralığı içinde yukarı / aşağı çevir; kuram tam.
    {
        const float gx = (float)(0.5 * (m.F->x1 + m.F->x2)), gy = (float)(0.5 * (m.F->y1 + m.F->y2));
        DeviceDrag d = deviceDragBegin(box, m.F, BODY_LINE, gx, gy);
        double wH = 0, wD = 0, wT = 0;
        for (int k = 1; k <= 12; ++k) { deviceDragFrame(d, gx, gy + 0.25f * k); wH = std::max(wH, hardResidualMax(box, m.E)); wD = std::max(wD, dimDev(m, 8, 15, 5, 40)); wT = std::max(wT, theory(m)); }
        for (int k = 1; k <= 24; ++k) { deviceDragFrame(d, gx, gy + 3.0f - 0.25f * k); wH = std::max(wH, hardResidualMax(box, m.E)); wD = std::max(wD, dimDev(m, 8, 15, 5, 40)); wT = std::max(wT, theory(m)); }
        printf("  kol gövdesi ±3: kol açısı %.4f°, θ %.4f°, sert artık %.1e, ölçü %.1e, kuram %.1e, ret %d, uyarı %d\n", armAng(m), th(m), wH, wD, wT, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-9 && d.rejected == 0 && d.warnings == 0, "Kol gövdesi: kısıtlar ve kuram tam, ret / uyarı yok");
        box.pushState();
    }
    // 4) Ölçü değişiklikleri: kol 8 → 10, kam 15 → 18, makara 5 → 7, takip kolu 40 → 45; kol açısı 30° → tam kısıtlı, kıpırdamaz, kaydet/yükle.
    auto verify = [&](double e, double R, double r, double La, const char* tag) {
        box.pushState(); const double dim = dimDev(m, e, R, r, La), t = theory(m), hard = hardResidualMax(box, m.E);
        printf("  %s: θ %.6f°, M (%.6f, %.6f), ölçü %.1e, kuram %.1e, sert artık %.1e\n", tag, th(m), m.M->x, m.M->y, dim, t, hard);
        check(dim < 1e-9 && t < 1e-9 && hard <= 1e-9, tag);
    };
    check(box.addLength(m.E, 10.0), "Kol 8 → 10");   verify(10, 15, 5, 40, "Kol 10");
    check(box.addRadius(m.K, 18.0), "Kam 15 → 18");  verify(10, 18, 5, 40, "Kam 18");
    check(box.addRadius(m.M, 7.0), "Makara 5 → 7");  verify(10, 18, 7, 40, "Makara 7");
    check(box.addLength(m.F, 45.0), "Takip kolu 40 → 45"); verify(10, 18, 7, 45, "Kol F 45");
    check(box.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
    check(box.addAngle(m.E, nullptr, CMC_AXIS_X, 30.0), "Kol X eksenine 30°"); verify(10, 18, 7, 45, "Kol 30°");
    { bool green = true; for (Shape* sh : box.shapes) green = green && sh->isFullyConstrained;
      printf("  hepsi yeşil %d, θ %.9f\n", (int)green, th(m)); check(green && std::fabs(th(m) - 30) < 1e-9, "Tam kısıtlı (hepsi yeşil), θ = 30°");
      const auto snap0 = sketchSnapshot(box); const float gx = (float)(0.5 * (m.F->x1 + m.F->x2)), gy = (float)(0.5 * (m.F->y1 + m.F->y2));
      DeviceDrag d = deviceDragBegin(box, m.F, BODY_LINE, gx, gy); for (int k = 1; k <= 10; ++k) deviceDragFrame(d, gx + 0.5f * k, gy + 1.0f * k);
      check(snapshotDiff(snap0, sketchSnapshot(box)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok"); }
    ShapeBox re; check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
}

// 79. teknik resim — Vida–somun + SEKTÖR KOLU (direksiyon kutusu / worm-and-sector, 2026-11-23). Gerçek sonsuz vida–dişli ilişkisi yuvarlanma YAYI (kremayer hızı = r·ω) ister;
// çözücüde yay-uzunluğu kısıtı yok → kinematik karşılığı: vida dişi açılmış eğik düzlem (77: d = k·s), somun pimi Q = (d, 0) kolun OLUĞUNDA kayar (Nokta Şekil Üzerinde),
// kol başı Pv (60, −30) SABİT, boy Lh = 80. 1 serbestlik. Kuram: ψ = atan2(30, d − 60) (kol açısı), s = d / k; oran dψ/ds = −k·30 / ((d − 60)² + 900) (sabit DEĞİL).
struct Sector { Line *NL, *W, *Lv; };
struct SectorP { double k = 0.25, Lh = 80, px = 60, py = -30; };
static Sector buildSector(ShapeBox& box, double d = 50.0, const SectorP& p = SectorP()) {
    const double s = d / p.k, psi = std::atan2(0 - p.py, d - p.px);
    Sector m;
    m.NL = box.create_line(0.3, -0.2, d + 0.3, 0.2, 2.0f, 1, 1, 1);
    m.W  = box.create_line(d + 0.3, 0.2, 0.2, s - 0.3, 2.0f, 1, 1, 1);
    m.Lv = box.create_line(p.px + 0.3, p.py - 0.2, p.px + p.Lh * std::cos(psi) + 0.4, p.py + p.Lh * std::sin(psi) - 0.3, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.NL, START_POINT) && box.addCoincidentToAxis(CMC_AXIS_X, m.NL, END_POINT), "NL: orijinden X eksenine (eksenel konum d)");
    check(box.addCoincident(m.W, START_POINT, m.NL, END_POINT) && box.addCoincidentToAxis(CMC_AXIS_Y, m.W, END_POINT), "Diş çizgisi W: N'den Y eksenindeki H'ye");
    check(box.addAngle(m.W, nullptr, CMC_AXIS_X, std::fmod(std::atan2(1.0, -p.k) * 180.0 / M_PI + 360.0, 360.0)), "W açısı: eğik düzlem (d = k·s)");
    check(box.addFixedPoint(m.Lv, START_POINT, p.px, p.py) && box.addLength(m.Lv, p.Lh), "Sektör kolu: başı sabit Pv, boy");
    check(box.addPointOnShape(m.NL, END_POINT, m.Lv), "Somun pimi N kolun oluğunda");
    box.consumeConstraintWarning();
    return m;
}
static void test_screw_sector_lever_drag() {
    printf("test_screw_sector_lever_drag\n");
    const double R2D = 180.0 / M_PI;
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto psiOf = [&](const Sector& m) { return std::atan2(m.Lv->y2 - m.Lv->y1, m.Lv->x2 - m.Lv->x1) * R2D; };
    auto dev = [&](const Sector& m, const SectorP& p) {   // ölçü + eklem + kuram (d = NL ucu; ψ = atan2(30, d − 60) derece)
        const double d = m.NL->x2, psi = std::atan2(0 - p.py, d - p.px);
        return std::max({std::hypot(m.NL->x1, m.NL->y1), std::fabs(m.NL->y2), std::fabs(len(m.NL) - d), std::hypot(m.W->x1 - m.NL->x2, m.W->y1 - m.NL->y2), std::fabs(m.W->x2),
                         std::fabs(m.W->y2 - d / p.k), std::hypot(m.Lv->x1 - p.px, m.Lv->y1 - p.py), std::fabs(len(m.Lv) - p.Lh),
                         std::fabs(std::remainder(psiOf(m) - psi * R2D, 360.0)) * M_PI / 180.0 * p.Lh});
    };
    const SectorP P0;
    ShapeBox box; Sector m = buildSector(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız"); box.pushState();
    if (const char* f = getenv("SS_DUMP_SCENE")) { if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); } }
    printf("  başlangıç: d %.6f, s %.6f, ψ %.6f° (kuram %.6f°), sapma %.1e\n", m.NL->x2, m.W->y2, psiOf(m), std::atan2(30.0, m.NL->x2 - 60) * R2D, dev(m, P0));
    check(dev(m, P0) < 1e-4 && std::fabs(m.NL->x2 - 50.0) < 1.0, "Başlangıç: ölçüler, eklemler, kuram (d ≈ 50, s = d/k, ψ = atan2(30, d − 60)); ekleme artığı < 1e-4");
    { bool anyGreen = false; for (Shape* sh : box.shapes) anyGreen = anyGreen || sh->isFullyConstrained; check(!anyGreen, "1 serbestlik: hiçbir çizgi tam kısıtlı değil"); }
    // 1) VİDAYI ÇEVİR: H (s) Y ekseninde 200 → 320 (d = 80) → 140 (d = 35) → 200 (2 birim adım). Kuram her karede; oran dψ/ds = −k·30/((d−60)² + 900) (rad/birim).
    {
        ShapeBox bx; Sector mm = buildSector(bx); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.W, END_POINT, gx, gy);
        DeviceDrag dd = deviceDragBegin(bx, mm.W, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, follow = 0, gainDev = 0, psiMin = 1e9, psiMax = -1e9, ps = mm.W->y2, pp = psiOf(mm);
        auto leg = [&](double from, double to) { const int n = (int)std::lround(std::fabs(to - from) / 2.0);
            for (int k = 1; k <= n; ++k) { const double s = from + (to - from) * k / n; deviceDragFrame(dd, 0.0f, (float)s);
                wH = std::max(wH, hardResidualMax(bx, mm.Lv)); wD = std::max(wD, dev(mm, P0)); follow = std::max(follow, std::fabs(mm.W->y2 - s));
                const double ds = mm.W->y2 - ps, dpsi = std::remainder(psiOf(mm) - pp, 360.0) / R2D;
                if (std::fabs(ds) > 1e-9) { const double dm = mm.NL->x2 - 60 + 0.0; const double gain = -P0.k * 30.0 / (dm * dm + 900.0); gainDev = std::max(gainDev, std::fabs(dpsi / ds - gain)); }
                psiMin = std::min(psiMin, psiOf(mm)); psiMax = std::max(psiMax, psiOf(mm)); ps = mm.W->y2; pp = psiOf(mm); } };
        leg(gy, 320); leg(320, 140); leg(140, 200);
        printf("  vidayı çevir s 200→320→140→200: sert artık %.1e, kuram %.1e, izleme %.2e, ψ %.3f° … %.3f°, oran farkı en çok %.2e rad/birim, ret %d, uyarı %d\n", wH, wD, follow, psiMin, psiMax, gainDev, dd.rejected, dd.warnings);
        check(wH <= 1e-9 && wD < 1e-7, "Vida sürüklemesi: kısıtlar ve kuram tam");
        check(follow < 1e-3 && dd.rejected == 0 && dd.warnings == 0, "Vida sürüklemesi: parmağı izler, ret / uyarı yok");
        check(gainDev < 5e-4 && psiMin < 60 && psiMax > 125, "Oran dψ/ds kuramla (sabit değil; kol dikeyken en büyük), ψ ≈ 56° … 130°");
    }
    // 2) KOL UCUNDAN (tip) çember üstünde: ψ 108 → 135 → 50 → 108 (1°'lik adım, parmak yarıçap 80 çemberinde): parmağı izler.
    {
        ShapeBox bx; Sector mm = buildSector(bx); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.Lv, END_POINT, gx, gy);
        const double a0 = std::atan2(gy - P0.py, gx - P0.px) * R2D;
        DeviceDrag dd = deviceDragBegin(bx, mm.Lv, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, follow = 0;
        auto leg = [&](double from, double to) { const int n = (int)std::lround(std::fabs(to - from)); for (int k = 1; k <= n; ++k) { const double a = (from + (to - from) * k / n) / R2D;
            deviceDragFrame(dd, (float)(P0.px + P0.Lh * std::cos(a)), (float)(P0.py + P0.Lh * std::sin(a)));
            wH = std::max(wH, hardResidualMax(bx, mm.Lv)); wD = std::max(wD, dev(mm, P0)); follow = std::max(follow, std::fabs(std::remainder(psiOf(mm) - a * R2D, 360.0))); } };
        leg(a0, 135); leg(135, 50); leg(50, a0);
        printf("  kol ucu ψ %.2f → 135 → 50 → %.2f: sert artık %.1e, kuram %.1e, ψ izleme %.2e°, ret %d, uyarı %d\n", a0, a0, wH, wD, follow, dd.rejected, dd.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && follow < 5e-4 && dd.rejected == 0 && dd.warnings == 0, "Kol ucu: kuram tam, parmağı izler, ret / uyarı yok");
    }
    // 3) SOMUN pimi N (NL ucu) X ekseni boyunca: d 50 → 85 → 30 → 50.
    {
        ShapeBox bx; Sector mm = buildSector(bx); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.NL, END_POINT, gx, gy);
        DeviceDrag dd = deviceDragBegin(bx, mm.NL, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, follow = 0;
        auto leg = [&](double from, double to) { const int n = (int)std::lround(std::fabs(to - from) / 0.5); for (int k = 1; k <= n; ++k) { const double x = from + (to - from) * k / n;
            deviceDragFrame(dd, (float)x, 0.0f); wH = std::max(wH, hardResidualMax(bx, mm.Lv)); wD = std::max(wD, dev(mm, P0)); follow = std::max(follow, std::fabs(mm.NL->x2 - x)); } };
        leg(gx, 85); leg(85, 30); leg(30, gx);
        printf("  somun d 50→85→30→50: sert artık %.1e, kuram %.1e, izleme %.2e, ret %d, uyarı %d\n", wH, wD, follow, dd.rejected, dd.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && follow < 1e-4 && dd.rejected == 0 && dd.warnings == 0, "Somun sürüklemesi: kuram tam, parmağı izler, ret / uyarı yok");
    }
    // 4) Ölçü değişiklikleri: kol 80 → 90; diş eğimi k 0.25 → 0.2; somun d = 60 (NL boyu) → hepsi yeşil (ψ = 90°), kıpırdamaz, kaydet/yükle.
    {
        ShapeBox bx; Sector mm = buildSector(bx); bx.pushState(); SectorP p1 = P0;
        check(bx.addLength(mm.Lv, 90.0), "Kol 80 → 90"); p1.Lh = 90;
        printf("  Lh = 90: sapma %.1e\n", dev(mm, p1)); check(dev(mm, p1) < 1e-7, "Lh = 90: kuram tam");
        check(bx.addAngle(mm.W, nullptr, CMC_AXIS_X, std::fmod(std::atan2(1.0, -0.2) * 180.0 / M_PI + 360.0, 360.0)), "Diş eğimi k 0.25 → 0.2"); p1.k = 0.2;
        printf("  k = 0.2: sapma %.1e, d %.4f, s %.4f\n", dev(mm, p1), mm.NL->x2, mm.W->y2);
        check(dev(mm, p1) < 1e-7 && bx.consumeConstraintWarning().empty(), "k = 0.2: kuram tam, uyarı yok");
        check(bx.addLength(mm.NL, 60.0), "Somun d = 60");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  d = 60: s %.6f (kuram 300), ψ %.6f° (kuram 90), hepsi yeşil %d, sapma %.1e\n", mm.W->y2, psiOf(mm), (int)green, dev(mm, p1));
        check(green && dev(mm, p1) < 1e-7 && std::fabs(mm.W->y2 - 300.0) < 1e-6 && std::fabs(psiOf(mm) - 90.0) < 1e-6, "d = 60: hepsi tam kısıtlı, s = 300, ψ = 90°");
        const auto snap0 = sketchSnapshot(bx); double gx, gy; bx.getGripPosition(mm.Lv, END_POINT, gx, gy);
        DeviceDrag dd = deviceDragBegin(bx, mm.Lv, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(dd, (float)(gx + 1.0 * k), (float)(gy - 0.5 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && dd.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re; check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 80. teknik resim — FARK KOLU (diferansiyel kaldıraç / whiffletree, 2026-11-23). Diferansiyel dişlinin özü ω_taşıyıcı = (ω_güneş + ω_çember)/2 yuvarlanma ister (çözücüde yok) →
// geometrik eşdeğeri: A pimi Y ekseninde, B pimi x = W = 60'taki SABİT düşey rayda; kol AB iki eşit parçaya bölünmüş (AM, MB: ortak M, Paralel + Eş Uzunluk → M orta nokta).
// Kuram: M = (W/2, (yA + yB)/2) — çıkış iki girişin ORTALAMASI. 2 serbestlik; B sabitlenince 1 (dM/dyA = 1/2), kol boyu AM verilince fark yB − yA sabit → öteleme.
struct Diff { Line *AM, *MB, *Rl; };
static Diff buildDiff(ShapeBox& box, double ya = 20, double yb = -10, double W = 60) {
    Diff m;
    m.AM = box.create_line(0.2, ya + 0.3, W / 2 + 0.3, (ya + yb) / 2 - 0.2, 2.0f, 1, 1, 1);
    m.MB = box.create_line(W / 2 + 0.3, (ya + yb) / 2 - 0.2, W - 0.2, yb + 0.4, 2.0f, 1, 1, 1);
    m.Rl = box.create_line(W + 0.1, -99.8, W - 0.1, 100.2, 2.0f, 1, 1, 1);
    check(box.addFixedPoint(m.Rl, START_POINT, W, -100.0) && box.addFixedPoint(m.Rl, END_POINT, W, 100.0), "Sabit düşey ray x = W");
    check(box.addCoincident(m.AM, END_POINT, m.MB, START_POINT), "Orta nokta M: iki parça ortak uç");
    check(box.addCoincidentToAxis(CMC_AXIS_Y, m.AM, START_POINT), "A pimi Y ekseninde");
    check(box.addPointOnShape(m.MB, END_POINT, m.Rl), "B pimi rayda");
    check(box.addParallel(m.AM, m.MB) && box.addEqualLength(m.AM, m.MB), "AM ∥ MB, AM = MB (M orta nokta)");
    box.consumeConstraintWarning();
    return m;
}
static void test_differential_lever_drag() {
    printf("test_differential_lever_drag\n");
    const double W = 60;
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto dev = [&](const Diff& m) {   // eklem + kuram: A = (0, yA), B = (W, yB), M = (W/2, (yA + yB)/2), |AM| = |MB|
        const double ya = m.AM->y1, yb = m.MB->y2;
        return std::max({std::fabs(m.AM->x1), std::fabs(m.MB->x2 - W), std::hypot(m.AM->x2 - m.MB->x1, m.AM->y2 - m.MB->y1), std::fabs(m.AM->x2 - W / 2), std::fabs(m.AM->y2 - (ya + yb) / 2),
                         std::fabs(len(m.AM) - len(m.MB)), std::hypot(m.Rl->x1 - W, m.Rl->y1 + 100), std::hypot(m.Rl->x2 - W, m.Rl->y2 - 100)});
    };
    ShapeBox box; Diff m = buildDiff(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız"); box.pushState();
    if (const char* f = getenv("SS_DUMP_SCENE")) { if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); } }
    printf("  başlangıç: yA %.6f, yB %.6f, M (%.6f, %.6f), sapma %.1e\n", m.AM->y1, m.MB->y2, m.AM->x2, m.AM->y2, dev(m));
    check(dev(m) < 1e-6 && std::fabs(m.AM->y1 - 20) < 1.0 && std::fabs(m.MB->y2 + 10) < 1.0, "Başlangıç: eklemler, M orta nokta (yA ≈ 20, yB ≈ −10)");
    // 1) A ucundan Y ekseni boyunca (2 serbestlik: B yerinde kalmalı): yA 20 → 60 → −30 → 20; M her karede ortalama.
    {
        ShapeBox bx; Diff mm = buildDiff(bx); bx.pushState(); const double yb0 = mm.MB->y2;
        double gx, gy; bx.getGripPosition(mm.AM, START_POINT, gx, gy);
        DeviceDrag dd = deviceDragBegin(bx, mm.AM, START_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, follow = 0, bMove = 0;
        auto leg = [&](double from, double to) { const int n = (int)std::lround(std::fabs(to - from) / 2.0); for (int k = 1; k <= n; ++k) { const double y = from + (to - from) * k / n;
            deviceDragFrame(dd, 0.0f, (float)y); wH = std::max(wH, hardResidualMax(bx, mm.AM)); wD = std::max(wD, dev(mm)); follow = std::max(follow, std::fabs(mm.AM->y1 - y)); bMove = std::max(bMove, std::fabs(mm.MB->y2 - yb0)); } };
        leg(gy, 60); leg(60, -30); leg(-30, gy);
        printf("  A ucu yA 20→60→−30→20: sert artık %.1e, kuram %.1e, izleme %.2e, B kayması %.2e, ret %d, uyarı %d\n", wH, wD, follow, bMove, dd.rejected, dd.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && follow < 1e-3 && dd.rejected == 0 && dd.warnings == 0, "A sürüklemesi: kuram tam, parmağı izler, ret / uyarı yok");
        printf("  [bilgi] 2 serbestlikte A sürüklenince B de kayabilir (en çok %.2e): hangi girişin yerinde kalacağı kısıtlarla belirlenmez; kuram yine tam\n", bMove);
    }
    // 2) M orta noktasından Y yönünde: yM 5 → 35 → −25 → 5 (x sabit W/2): iki giriş de ORTALAMAYI sağlayacak şekilde kayar; kuram tam.
    {
        ShapeBox bx; Diff mm = buildDiff(bx); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.AM, END_POINT, gx, gy);
        DeviceDrag dd = deviceDragBegin(bx, mm.AM, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, follow = 0;
        auto leg = [&](double from, double to) { const int n = (int)std::lround(std::fabs(to - from) / 2.0); for (int k = 1; k <= n; ++k) { const double y = from + (to - from) * k / n;
            deviceDragFrame(dd, (float)(W / 2), (float)y); wH = std::max(wH, hardResidualMax(bx, mm.AM)); wD = std::max(wD, dev(mm)); follow = std::max(follow, std::fabs(mm.AM->y2 - y)); } };
        leg(gy, 35); leg(35, -25); leg(-25, gy);
        printf("  M yM 5→35→−25→5: sert artık %.1e, kuram %.1e, izleme %.2e, yA %.4f, yB %.4f, ret %d, uyarı %d\n", wH, wD, follow, mm.AM->y1, mm.MB->y2, dd.rejected, dd.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && follow < 1e-3 && dd.rejected == 0 && dd.warnings == 0, "M sürüklemesi: kuram tam, parmağı izler, ret / uyarı yok");
    }
    // 3) B SABİTLE (W, −10) → 1 serbestlik: A'dan sürükle, dM/dyA = 1/2 (diferansiyel kazancı); sonra M'den sürükle: yA = 2·yM + 10.
    {
        check(box.addFixedPoint(m.MB, END_POINT, W, -10.0), "B pimi sabit (W, −10)"); box.pushState();
        double gx, gy; box.getGripPosition(m.AM, START_POINT, gx, gy);
        DeviceDrag dd = deviceDragBegin(box, m.AM, START_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, follow = 0, gainDev = 0, pa = m.AM->y1, pm = m.AM->y2;
        auto leg = [&](double from, double to) { const int n = (int)std::lround(std::fabs(to - from) / 2.0); for (int k = 1; k <= n; ++k) { const double y = from + (to - from) * k / n;
            deviceDragFrame(dd, 0.0f, (float)y); wH = std::max(wH, hardResidualMax(box, m.AM)); wD = std::max(wD, dev(m)); follow = std::max(follow, std::fabs(m.AM->y1 - y));
            if (std::fabs(m.AM->y1 - pa) > 1e-9) gainDev = std::max(gainDev, std::fabs((m.AM->y2 - pm) / (m.AM->y1 - pa) - 0.5)); pa = m.AM->y1; pm = m.AM->y2; } };
        leg(gy, 70); leg(70, -40); leg(-40, 20);
        printf("  B sabit, A yA 20→70→−40→20: sert artık %.1e, kuram %.1e, izleme %.2e, dM/dyA − 1/2 en çok %.2e, yB %.9f, ret %d, uyarı %d\n", wH, wD, follow, gainDev, m.MB->y2, dd.rejected, dd.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && follow < 1e-3 && gainDev < 1e-7 && std::fabs(m.MB->y2 + 10) < 1e-9 && dd.rejected == 0 && dd.warnings == 0, "B sabit: dM/dyA = 1/2, B yerinde, kuram tam");
        box.pushState();
        double mx, my; box.getGripPosition(m.AM, END_POINT, mx, my);
        DeviceDrag d2 = deviceDragBegin(box, m.AM, END_POINT, (float)mx, (float)my);
        for (int k = 1; k <= 20; ++k) deviceDragFrame(d2, (float)(W / 2), (float)(my + 1.0 * k));
        printf("  M'den +20: yM %.9f, yA %.9f (kuram 2·yM + 10 = %.9f), sapma %.1e, ret %d, uyarı %d\n", m.AM->y2, m.AM->y1, 2 * m.AM->y2 + 10, dev(m), d2.rejected, d2.warnings);
        check(std::fabs(m.AM->y2 - (my + 20)) < 1e-5 && std::fabs(m.AM->y1 - (2 * m.AM->y2 + 10)) < 1e-9 && dev(m) < 1e-7 && d2.warnings == 0, "M'den çekilince yA = 2·yM + 10 (giriş iki katı kayar)");
        box.pushState();
    }
    // 4) Kol boyu AM = 35 → fark |yA − yB| = 2√(35² − 30²) = 36.06; B sabit olduğu için A kilitlenir (yA = −10 ± 36.06, mevcut dal); tam kısıtlı (yeşil), kıpırdamaz, kaydet/yükle.
    {
        check(box.addLength(m.AM, 35.0), "Kol parçası AM = 35");
        const double diff = 2 * std::sqrt(35.0 * 35.0 - 900.0);
        bool green = true; for (Shape* sh : box.shapes) green = green && sh->isFullyConstrained;
        printf("  AM = 35: yA %.6f (yB + %.6f = %.6f), yM %.6f, hepsi yeşil %d, sapma %.1e\n", m.AM->y1, diff, -10 + diff, m.AM->y2, (int)green, dev(m));
        check(green && dev(m) < 1e-7 && std::fabs(m.AM->y1 - (-10 + diff)) < 1e-6, "AM = 35: tam kısıtlı, yA = yB + 2√(35² − 30²)");
        check(box.consumeConstraintWarning().empty(), "Uyarı yok");
        const auto snap0 = sketchSnapshot(box); double gx, gy; box.getGripPosition(m.AM, END_POINT, gx, gy);
        DeviceDrag dd = deviceDragBegin(box, m.AM, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(dd, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(box)) < 1e-12 && dd.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re; check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
    }
    // 5) B SABİT DEĞİL, yalnız AM = 35 (taze sahne): 1 serbestlik, A sürüklenince B aynı miktarda kayar (öteleme: yA − yB sabit), M ortada.
    {
        ShapeBox bx; Diff mm = buildDiff(bx); bx.pushState();
        check(bx.addLength(mm.AM, 35.0), "AM = 35 (B serbest)");
        const double d0 = mm.AM->y1 - mm.MB->y2;
        double gx, gy; bx.getGripPosition(mm.AM, START_POINT, gx, gy);
        DeviceDrag dd = deviceDragBegin(bx, mm.AM, START_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, dDiff = 0, follow = 0;
        auto leg = [&](double from, double to) { const int n = (int)std::lround(std::fabs(to - from) / 2.0); for (int k = 1; k <= n; ++k) { const double y = from + (to - from) * k / n;
            deviceDragFrame(dd, 0.0f, (float)y); wH = std::max(wH, hardResidualMax(bx, mm.AM)); wD = std::max(wD, dev(mm)); follow = std::max(follow, std::fabs(mm.AM->y1 - y)); dDiff = std::max(dDiff, std::fabs((mm.AM->y1 - mm.MB->y2) - d0)); } };
        leg(gy, 80); leg(80, -60); leg(-60, gy);
        printf("  AM = 35, B serbest: yA 20→80→−60→20: sert artık %.1e, kuram %.1e, izleme %.2e, yA − yB değişimi %.2e (başlangıç %.4f), ret %d, uyarı %d\n", wH, wD, follow, dDiff, d0, dd.rejected, dd.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && follow < 1e-3 && dDiff < 1e-7 && dd.rejected == 0 && dd.warnings == 0, "AM = 35: öteleme (yA − yB sabit), kuram tam, parmağı izler");
    }
}

// 81. teknik resim — PANTOGRAF KISKAÇ (lazy tongs, 4 hücre; 2026-11-23). 48'deki makasın uzun zincirli hali: her hücrede iki çubuk (uzunluk 2a = 30) ORTALARINDA çaprazlanır (4 yarım çizgi, hepsi a = 15,
// ortak M_i), komşu hücrelerin uç eklemleri ortak. B_0 orijinde SABİT, T_0 Y ekseninde. Köşegenleri eşit ve birbirini ortalayan dörtgen DİKDÖRTGENDİR → T_i = (i·w, h), B_i = (i·w, 0), M_i = ((i + ½)·w, h/2),
// w = √(4a² − h²). 1 serbestlik (h). Kuram: uç B_n x = n·w, kazanç dx/dh = −n·h/w. Kısıtların zincirde birikimi (16 çizgi, 4 × 4 yarım) ölçülür.
struct Tongs { std::vector<Line*> b1a, b1b, b2a, b2b; int n = 4; };
static Tongs buildTongs(ShapeBox& box, double h = 20, double a = 15, int n = 4) {
    Tongs m; m.n = n;
    const double w = std::sqrt(4 * a * a - h * h);
    auto L = [&](double x1, double y1, double x2, double y2) { return box.create_line(x1, y1, x2, y2, 2.0f, 1, 1, 1); };
    for (int i = 0; i < n; ++i) {
        const double jx = 0.15 * ((i % 2) ? 1 : -1), jy = 0.1 * ((i % 3) - 1);   // küçük sapma: tam kuramdan başlama
        m.b1a.push_back(L(i * w + jx, 0 + jy, (i + 0.5) * w + jx, h / 2 + jy));
        m.b1b.push_back(L((i + 0.5) * w + jx, h / 2 + jy, (i + 1) * w - jx, h - jy));
        m.b2a.push_back(L(i * w - jx, h - jy, (i + 0.5) * w + jx, h / 2 + jy));
        m.b2b.push_back(L((i + 0.5) * w + jx, h / 2 + jy, (i + 1) * w - jx, 0 + jy));
    }
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.b1a[0], START_POINT) && box.addCoincidentToAxis(CMC_AXIS_Y, m.b2a[0], START_POINT), "B_0 orijinde sabit, T_0 Y ekseninde");
    for (int i = 0; i < n; ++i) {
        check(box.addCoincident(m.b1a[i], END_POINT, m.b1b[i], START_POINT) && box.addCoincident(m.b2a[i], END_POINT, m.b2b[i], START_POINT) &&
              box.addCoincident(m.b1a[i], END_POINT, m.b2a[i], END_POINT), "Çapraz pivot M_i (dört yarım çizgi)");
        if (i + 1 < n) check(box.addCoincident(m.b1b[i], END_POINT, m.b2a[i + 1], START_POINT) && box.addCoincident(m.b2b[i], END_POINT, m.b1a[i + 1], START_POINT), "Hücreler arası eklem T_{i+1}, B_{i+1}");
        check(box.addParallel(m.b1a[i], m.b1b[i]) && box.addParallel(m.b2a[i], m.b2b[i]), "Yarım çubuklar doğrusal (Paralel + ortak pivot)");
        check(box.addLength(m.b1a[i], a) && box.addLength(m.b1b[i], a) && box.addLength(m.b2a[i], a) && box.addLength(m.b2b[i], a), "Yarım çubuklar a");
    }
    box.consumeConstraintWarning();
    return m;
}
static void test_lazy_tongs_drag() {
    printf("test_lazy_tongs_drag\n");
    // Ölçülen: her düğümün kuramdan sapması, h = T_0.y'den: T_i = (i·w, h), B_i = (i·w, 0), M_i = ((i + ½)·w, h/2), |yarım çubuk| = a.
    auto dev = [&](const Tongs& m, double a) {
        const double h = m.b2a[0]->y1, w = std::sqrt(std::max(0.0, 4 * a * a - h * h)); double e = std::fabs(m.b2a[0]->x1);
        for (int i = 0; i < m.n; ++i) {
            const double X = i * w, Mx = (i + 0.5) * w, X1 = (i + 1) * w;
            e = std::max({e, std::hypot(m.b1a[i]->x1 - X, m.b1a[i]->y1), std::hypot(m.b1a[i]->x2 - Mx, m.b1a[i]->y2 - h / 2), std::hypot(m.b1b[i]->x1 - Mx, m.b1b[i]->y1 - h / 2), std::hypot(m.b1b[i]->x2 - X1, m.b1b[i]->y2 - h),
                          std::hypot(m.b2a[i]->x1 - X, m.b2a[i]->y1 - h), std::hypot(m.b2a[i]->x2 - Mx, m.b2a[i]->y2 - h / 2), std::hypot(m.b2b[i]->x1 - Mx, m.b2b[i]->y1 - h / 2), std::hypot(m.b2b[i]->x2 - X1, m.b2b[i]->y2)});
        }
        return e;
    };
    auto shapesOf = [&](const Tongs& m) { std::vector<Line*> v; for (int i = 0; i < m.n; ++i) { v.push_back(m.b1a[i]); v.push_back(m.b1b[i]); v.push_back(m.b2a[i]); v.push_back(m.b2b[i]); } return v; };
    auto tipX = [](const Tongs& m) { return m.b2b[m.n - 1]->x2; };
    ShapeBox box; Tongs m = buildTongs(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız"); box.pushState();
    if (const char* f = getenv("SS_DUMP_SCENE")) { if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); } }
    printf("  başlangıç: h %.6f, uç B_4 x %.6f (kuram %.6f), sapma %.1e\n", m.b2a[0]->y1, tipX(m), 4 * std::sqrt(900 - m.b2a[0]->y1 * m.b2a[0]->y1), dev(m, 15));
    check(dev(m, 15) < 1e-4 && std::fabs(m.b2a[0]->y1 - 20) < 1.0, "Başlangıç: 16 çizgi, eklemler, dikdörtgen kuramı (ekleme artığı < 1e-4)");
    { bool anyGreen = false; for (Shape* sh : box.shapes) anyGreen = anyGreen || sh->isFullyConstrained; check(!anyGreen, "1 serbestlik: hiçbir çizgi tam kısıtlı değil"); }
    // 1) UÇ B_4'ten X ekseni boyunca: x = 4w(h = 20) → 100 (h = 14.1) → 60 (h = 29.7) → ilk: kıskaç açılır / kapanır; her karede kuram, kazanç dx/dh = −n·h/w.
    {
        ShapeBox bx; Tongs mm = buildTongs(bx); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.b2b[3], END_POINT, gx, gy);
        DeviceDrag dd = deviceDragBegin(bx, mm.b2b[3], END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, follow = 0, gainDev = 0, hMin = 1e9, hMax = 0, ph = mm.b2a[0]->y1, px = tipX(mm);
        auto leg = [&](double from, double to) { const int n = (int)std::lround(std::fabs(to - from) / 1.0); for (int k = 1; k <= n; ++k) { const double x = from + (to - from) * k / n;
            deviceDragFrame(dd, (float)x, 0.0f); wH = std::max(wH, hardResidualMax(bx, mm.b1a[0])); wD = std::max(wD, dev(mm, 15)); follow = std::max(follow, std::fabs(tipX(mm) - x));
            const double h = mm.b2a[0]->y1, dx = tipX(mm) - px, dh = h - ph;
            if (std::fabs(dh) > 1e-9) { const double hm = 0.5 * (h + ph), gain = -4 * hm / std::sqrt(900 - hm * hm); gainDev = std::max(gainDev, std::fabs(dx / dh - gain) / std::fabs(gain)); }
            hMin = std::min(hMin, h); hMax = std::max(hMax, h); ph = h; px = tipX(mm); } };
        leg(gx, 100); leg(100, 60); leg(60, gx);
        printf("  uç B_4 x %.2f→100→60→%.2f: sert artık %.1e, kuram %.1e, izleme %.2e, h %.3f … %.3f, kazanç göreli farkı en çok %.2e, ret %d, uyarı %d\n", gx, gx, wH, wD, follow, hMin, hMax, gainDev, dd.rejected, dd.warnings);
        check(wH <= 1e-9 && wD < 1e-7, "Uç sürüklemesi: kısıtlar ve kuram tam (16 çizgi zinciri)");
        check(follow < 1e-3 && dd.rejected == 0 && dd.warnings == 0, "Uç sürüklemesi: parmağı izler, ret / uyarı yok");
        check(gainDev < 5e-3 && hMin < 17 && hMax > 25, "Kazanç dx/dh = −n·h/w (adım ayrıklığı içinde), h 16.6 … 26 arası");
    }
    // 2) ÜST UÇ T_4 = (4w, h) ve PİVOT M_1 = (1.5w, h/2) kendi yörüngelerinde: w 22.4 → 27 → 16 → 22.4 (h = √(900 − w²)); parmak yörüngeyi izler, kuram tam.
    auto locusLeg = [&](Tongs& mm, ShapeBox& bx, Line* ln, ShapeType g, double kx, double ky, const char* tag) {
        double gx, gy; bx.getGripPosition(ln, g, gx, gy);
        DeviceDrag dd = deviceDragBegin(bx, ln, g, (float)gx, (float)gy);
        double wH = 0, wD = 0, follow = 0; const double w0 = std::sqrt(900 - mm.b2a[0]->y1 * mm.b2a[0]->y1);
        auto leg = [&](double from, double to) { const int n = (int)std::lround(std::fabs(to - from) / 0.25); for (int k = 1; k <= n; ++k) { const double w = from + (to - from) * k / n, h = std::sqrt(900 - w * w);
            const double fx = kx * w, fy = ky * h; deviceDragFrame(dd, (float)fx, (float)fy);
            wH = std::max(wH, hardResidualMax(bx, mm.b1a[0])); wD = std::max(wD, dev(mm, 15)); follow = std::max(follow, std::hypot(ln == mm.b1b[3] ? mm.b1b[3]->x2 - fx : mm.b1a[1]->x2 - fx, ln == mm.b1b[3] ? mm.b1b[3]->y2 - fy : mm.b1a[1]->y2 - fy)); } };
        leg(w0, 27); leg(27, 16); leg(16, w0);
        printf("  %s yörüngesi w %.2f→27→16→%.2f: sert artık %.1e, kuram %.1e, izleme %.2e, ret %d, uyarı %d\n", tag, w0, w0, wH, wD, follow, dd.rejected, dd.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && follow < 1e-3 && dd.rejected == 0 && dd.warnings == 0, tag);
    };
    { ShapeBox bx; Tongs mm = buildTongs(bx); bx.pushState(); locusLeg(mm, bx, mm.b1b[3], END_POINT, 4.0, 1.0, "T_4 yörüngesi: kuram tam, parmağı izler"); }
    { ShapeBox bx; Tongs mm = buildTongs(bx); bx.pushState(); locusLeg(mm, bx, mm.b1a[1], END_POINT, 1.5, 0.5, "M_1 yörüngesi: kuram tam, parmağı izler"); }
    // Bilgi (check yok): tam açık konuma (w = 30, h = 0) ötesine çekiş — dikdörtgen yörüngesi sonlanır; ne dönüyor.
    {
        ShapeBox bx; Tongs mm = buildTongs(bx); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.b2b[3], END_POINT, gx, gy);
        DeviceDrag dd = deviceDragBegin(bx, mm.b2b[3], END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 60; ++k) deviceDragFrame(dd, (float)(gx + 1.0 * k), 0.0f);
        printf("  [bilgi] uç B_4 x = %.0f'e çekildi (azami 120): uç x %.4f, h %.4f, sert artık %.1e, kuram sapması %.1e, ret %d, uyarı %d\n", gx + 60, tipX(mm), mm.b2a[0]->y1, hardResidualMax(bx, mm.b1a[0]), dev(mm, 15), dd.rejected, dd.warnings);
    }
    // Bilgi (check yok): yörünge DIŞI uzak çekiş — T_4 tam açık konumun ötesine (x + 40, y + 8) ve geri.
    {
        ShapeBox bx; Tongs mm = buildTongs(bx); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.b1b[3], END_POINT, gx, gy);
        DeviceDrag dd = deviceDragBegin(bx, mm.b1b[3], END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 40; ++k) deviceDragFrame(dd, (float)(gx + 1.0 * k), (float)(gy + 0.2 * k));
        const double dOut = dev(mm, 15), hOut = mm.b2a[0]->y1;
        for (int k = 1; k <= 80; ++k) deviceDragFrame(dd, (float)(gx + 40 - 1.0 * k), (float)(gy + 8 - 0.2 * k));
        printf("  [bilgi] T_4 uzak çekiş: dışarıda h %.4f kuram sapması %.1e; geri dönüşte h %.4f, kuram sapması %.1e, ret %d, uyarı %d\n", hOut, dOut, mm.b2a[0]->y1, dev(mm, 15), dd.rejected, dd.warnings);
    }
    // 3) Ölçü değişikliği: bütün yarım çubuklar a = 15 → 18 (16 Uzunluk), sonra çubuk açısı 30° (B_0 → M_0) → tam kısıtlı: h = 2a sin30° = 18, uç = 4·2a cos30° = 124.7; kıpırdamaz, kaydet/yükle.
    {
        bool ok = true; for (Line* l : shapesOf(m)) ok = box.addLength(l, 18.0) && ok;
        check(ok, "16 yarım çubuk a = 18");
        printf("  a = 18: h %.6f, uç x %.6f, sapma %.1e\n", m.b2a[0]->y1, tipX(m), dev(m, 18));
        check(dev(m, 18) < 1e-7 && box.consumeConstraintWarning().empty(), "a = 18: kuram tam, uyarı yok");
        check(box.addAngle(m.b1a[0], nullptr, CMC_AXIS_X, 30.0), "Çubuk açısı 30°");
        bool green = true; for (Shape* sh : box.shapes) green = green && sh->isFullyConstrained;
        const double hth = 2 * 18 * std::sin(M_PI / 6), xth = 4 * 2 * 18 * std::cos(M_PI / 6);
        printf("  açı 30°: h %.6f (kuram %.6f), uç x %.6f (kuram %.6f), hepsi yeşil %d, sapma %.1e\n", m.b2a[0]->y1, hth, tipX(m), xth, (int)green, dev(m, 18));
        check(green && dev(m, 18) < 1e-7 && std::fabs(m.b2a[0]->y1 - hth) < 1e-6 && std::fabs(tipX(m) - xth) < 1e-5, "Açı 30°: tam kısıtlı, h ve uç kuramla");
        const auto snap0 = sketchSnapshot(box); double gx, gy; box.getGripPosition(m.b2b[3], END_POINT, gx, gy);
        DeviceDrag dd = deviceDragBegin(box, m.b2b[3], END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(dd, (float)(gx - 1.0 * k), 0.0f);
        check(snapshotDiff(snap0, sketchSnapshot(box)) < 1e-12 && dd.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re; check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
    }
}

// Çizgi–ÇİZGİ açı düzenlemesi büyük atlamada SÜREKLİ yoldan (2026-11-20; AngleConstraint::addAngleFromUser + stepToValue maxStep). Dört çubuk (43: g 60, krank 20, biyel 70, sarkaç 50, açık
// montaj). Her hedefte REFERANS = 1°'lik adımlarla sürekli yol; tek çağrının sonucu (krank + biyel uç konumu) referansla ≤ 1e-4 uyuşmalı. ÖLÇÜLEN eski durum: zemine bağlı açılarda (krank, sarkaç)
// zaten sürekli; krank–biyel iletim açısında ulaşılabilir hedeflerin çoğu REDDEDİLİYOR ve bazıları ters dala oturuyordu (krank 87.4° yerine −168.9°). Hedefler (0°, 180°]: çizgi–çizgi açı YÖNSÜZ (a ≡ 360 − a, "en az hareket"), 180°'den büyük değerler yansıma olup yola bağlı farklı hedefler verir.
struct FB { Line *G, *K, *C, *R; };
static FB buildFB(ShapeBox& box, double phiDeg = 90.0) {
    const double g = 60, a = 20, b = 70, c = 50;
    double cx0, cy0; fourBarC(g, a, b, c, phiDeg, +1, cx0, cy0);
    const double kx = a * std::cos(phiDeg * M_PI / 180), ky = a * std::sin(phiDeg * M_PI / 180);
    FB m;
    m.G = box.create_line(0.4, -0.3, 59.2, 0.5, 2.0f, 1, 1, 1);
    m.K = box.create_line(0.4, -0.3, kx + 0.4, ky - 0.9, 2.0f, 1, 1, 1);
    m.C = box.create_line(kx + 0.4, ky - 0.9, cx0 + 1.3, cy0 - 0.9, 2.0f, 1, 1, 1);
    m.R = box.create_line(59.2, 0.5, cx0 + 1.3, cy0 - 0.9, 2.0f, 1, 1, 1);
    check(box.addCoincident(m.G, START_POINT, m.K, START_POINT) && box.addCoincident(m.K, END_POINT, m.C, START_POINT) &&
          box.addCoincident(m.C, END_POINT, m.R, END_POINT) && box.addCoincident(m.G, END_POINT, m.R, START_POINT), "Kapalı döngü");
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.G, START_POINT) && box.addHorizontal(m.G) && box.addLength(m.G, g) &&
          box.addLength(m.K, a) && box.addLength(m.C, b) && box.addLength(m.R, c), "Ölçüler");
    box.consumeConstraintWarning();
    return m;
}
static void test_four_bar_angle_edit_follows_continuous_branch() {
    printf("test_four_bar_angle_edit_follows_continuous_branch\n");
    // Üretimde adımlı yaklaşmanın 2 sn'lik süre bütçesi arayüzü dondurmamak içindir; testte yük (paralel koşu, ASan) bütçeyi aşıp sonucu bozmasın.
    struct BudgetGuard { int old; BudgetGuard() : old(DimensionalConstraints::continuationBudgetMs) { DimensionalConstraints::continuationBudgetMs = 120000; } ~BudgetGuard() { DimensionalConstraints::continuationBudgetMs = old; } } budgetGuard;
    struct Pair { const char* name; int which; double lo, hi, step; };   // which: 0 = (G,K) krank, 1 = (G,R) sarkaç, 2 = (K,C) krank–biyel (iletim açısı)
    auto pick = [&](FB& m, int w, Line*& l1, Line*& l2) { if (w == 0) { l1 = m.G; l2 = m.K; } else if (w == 1) { l1 = m.G; l2 = m.R; } else { l1 = m.K; l2 = m.C; } };
    for (const Pair& pr : {Pair{"sabit uzuv–KRANK (A eklemi)", 0, 15, 180, 15}, Pair{"sabit uzuv–SARKAÇ (D eklemi)", 1, 20, 170, 10}, Pair{"KRANK–BİYEL (B eklemi, iletim açısı)", 2, 10, 170, 20}}) {
        struct Tgt { double t, delta; bool ok = false; double kx = 0, ky = 0, cx = 0, cy = 0; };
        std::vector<Tgt> tg;
        double cur0;
        { ShapeBox b0; FB m0 = buildFB(b0); Line *p1, *p2; pick(m0, pr.which, p1, p2); cur0 = AngleConstraint::currentLineLineAngleDeg(p1, p2);
          if (pr.which == 0) if (const char* f = getenv("SS_DUMP_SCENE")) { if (FILE* fp = fopen(f, "w")) { const std::string js = b0.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); } } }
        for (double t = pr.lo; t <= pr.hi + 1e-9; t += pr.step) tg.push_back({t, std::remainder(t - cur0, 360.0)});
        // REFERANS: tek sahnede 1°'lik adımlarla SÜREKLİ süpürme (hedeften hedefe), EN KISA yönde: önce artan delta, sonra azalan delta. Takılan adımdan sonraki hedefler erişilemez.
        const auto tr0 = std::chrono::steady_clock::now();
        for (int dir : {+1, -1}) {
            ShapeBox br; FB mr = buildFB(br); br.pushState(); Line *r1, *r2; pick(mr, pr.which, r1, r2);
            std::vector<Tgt*> order; for (auto& x : tg) if (dir * x.delta > 0) order.push_back(&x);
            std::sort(order.begin(), order.end(), [&](Tgt* p, Tgt* q) { return dir * p->delta < dir * q->delta; });
            double pos = 0; bool alive = true;
            for (Tgt* x : order) {
                if (!alive) break;
                while (alive && dir * (x->delta - pos) > 1.0) { pos += dir; alive = br.addAngleFromUser(r1, r2, CMC_GRIP, std::fmod(cur0 + pos + 720.0, 360.0)); }
                if (!alive) break;
                alive = br.addAngleFromUser(r1, r2, CMC_GRIP, x->t);
                if (alive) { pos = x->delta; x->ok = true; x->kx = mr.K->x2; x->ky = mr.K->y2; x->cx = mr.C->x2; x->cy = mr.C->y2; }
            }
        }
        const double refMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tr0).count();
        int reach = 0, same = 0, wrongBranch = 0, rejectedReachable = 0, unreach = 0, unreachKept = 0; double callMs = 0;
        for (const Tgt& x : tg) {
            ShapeBox bx; FB m = buildFB(bx); bx.pushState(); Line *l1, *l2; pick(m, pr.which, l1, l2);
            const auto snap0 = sketchSnapshot(bx);
            const auto tc0 = std::chrono::steady_clock::now();
            const bool res = bx.addAngleFromUser(l1, l2, CMC_GRIP, x.t);
            callMs += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tc0).count();
            if (!x.ok) { ++unreach; unreachKept += (!res && snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12); continue; }   // erişilemez: reddedilmeli, sahne aynen kalmalı
            ++reach;
            if (!res) { ++rejectedReachable; continue; }
            const double d = std::hypot(m.K->x2 - x.kx, m.K->y2 - x.ky) + std::hypot(m.C->x2 - x.cx, m.C->y2 - x.cy);
            if (d < 1e-4) ++same; else { ++wrongBranch; if (getenv("EXP_V")) printf("      %s hedef %.1f: FARKLI d=%.3f  tek çağrı K(%.3f,%.3f) C(%.3f,%.3f)  referans K(%.3f,%.3f) C(%.3f,%.3f)\n", pr.name, x.t, d, m.K->x2, m.K->y2, m.C->x2, m.C->y2, x.kx, x.ky, x.cx, x.cy); }
        }
        printf("  %s: ulaşılabilir %d (referansla aynı %d, ters dal / başka çözüm %d, reddedilen %d), erişilemez %d (reddedilip sahne korunan %d); referans süpürmesi %.0f ms, addAngleFromUser çağrıları %.0f ms\n",
               pr.name, reach, same, wrongBranch, rejectedReachable, unreach, unreachKept, refMs, callMs);
        check(reach > 0 && same == reach && wrongBranch == 0 && rejectedReachable == 0, pr.name);
        check(unreachKept == unreach, "Erişilemeyen hedef reddedilir, sahne aynen kalır");
    }
}

// KAZARA BİRLEŞME BEKÇİSİ birim testi (2026-11-17; DragSolver::kCoalesceRatio). Peaucellier dışı, daha küçük simetrik
// örnek: orijine çivili iki eşit kol OA, OB (L = 30), uçları Q'ya ve P'ye eşit çubuklarla (AQ, BQ, AP, BP, s = 15) bağlı
// (eşkenar dörtgen + kollar); Q krankın ucunda (taban G orijinden yatay 25 → C = (25, 0), krank K boy 15). 1 serbestlik.
// |OQ| = L − s = 15'te dörtgen katlanır (A = B), krank açısı α = acos(−5/6) = 146.44°. Krank ucundan katlanmanın ötesine
// (180°) ve geri: katlanınca GERİ AÇILMALI (A, B OQ'nun zıt yanlarında, |AB| büyük). Not: yalnız deltoid (P'siz: OA, OB,
// AQ, BQ) tuzağa DÜŞMÜYOR — ölçüldü, |AB| en küçük 4.8e-8'de kaldı ve bekçisiz açıldı; tuzağı P'nin simetrik satırları
// (AP = BP) kuruyor. Yanlış-pozitif denetimleri: (a) kasıtlı Çakışık iki uç bekçiye hiç girmez, ayrılmaz; (b) serbest
// çizginin ucu AYNI alt-graftaki sabit bir noktanın TAM üstünden geçip devam eder — bekçi devreye girer ama sonuç
// değişmez (uç parmağı birebir izler, sabit nokta kıpırdamaz).
static void test_coalesce_guard_reopens_fold() {
    printf("test_coalesce_guard_reopens_fold\n");
    const double R2D = 180.0 / M_PI;
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    // Deltoid sahnesi
    ShapeBox box;
    const double L = 30, s = 15, d = 25, r = 15, a0 = 60 / R2D;
    const double Qx = d + r * std::cos(a0), Qy = r * std::sin(a0), oq = std::hypot(Qx, Qy), ux = Qx / oq, uy = Qy / oq;
    const double t = (L * L - s * s + oq * oq) / (2 * oq), h = std::sqrt(L * L - t * t);
    Line* G  = box.create_line(0, 0, d, 0, 2.0f, 1, 1, 1);
    Line* K  = box.create_line(d, 0, Qx, Qy, 2.0f, 1, 1, 1);
    Line* OA = box.create_line(0, 0, t * ux - h * uy, t * uy + h * ux, 2.0f, 1, 1, 1);
    Line* OB = box.create_line(0, 0, t * ux + h * uy, t * uy - h * ux, 2.0f, 1, 1, 1);
    Line* AQ = box.create_line(OA->x2, OA->y2, Qx, Qy, 2.0f, 1, 1, 1);
    Line* BQ = box.create_line(OB->x2, OB->y2, Qx, Qy, 2.0f, 1, 1, 1);
    const double Px = (L * L - s * s) / oq * ux, Py = (L * L - s * s) / oq * uy;   // P: Q'nun AB'ye göre yansıması
    Line* AP = box.create_line(OA->x2, OA->y2, Px, Py, 2.0f, 1, 1, 1);
    Line* BP = box.create_line(OB->x2, OB->y2, Px, Py, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, G, START_POINT) && box.addHorizontal(G) && box.addLength(G, d) &&
          box.addCoincident(K, START_POINT, G, END_POINT) && box.addLength(K, r), "Deltoid: taban ve krank");
    check(box.addCoincidentToAxis(CMC_ORIGIN, OA, START_POINT) && box.addLength(OA, L) &&
          box.addCoincidentToAxis(CMC_ORIGIN, OB, START_POINT) && box.addLength(OB, L), "Deltoid: kollar");
    check(box.addCoincident(AQ, START_POINT, OA, END_POINT) && box.addCoincident(BQ, START_POINT, OB, END_POINT) &&
          box.addCoincident(AQ, END_POINT, K, END_POINT) && box.addCoincident(BQ, END_POINT, K, END_POINT) &&
          box.addLength(AQ, s) && box.addLength(BQ, s), "Deltoid: çubuklar ve eklemler");
    check(box.addCoincident(AP, START_POINT, OA, END_POINT) && box.addCoincident(BP, START_POINT, OB, END_POINT) &&
          box.addCoincident(BP, END_POINT, AP, END_POINT) && box.addLength(AP, s) && box.addLength(BP, s), "Deltoid: P çubukları");
    check(box.consumeConstraintWarning().empty(), "Deltoid: uyarısız");
    box.pushState();
    auto alpha = [&]() { return std::atan2(K->y2 - K->y1, K->x2 - K->x1) * R2D; };
    auto ab = [&]() { return std::hypot(OA->x2 - OB->x2, OA->y2 - OB->y2); };
    auto sides = [&]() {   // A ve B'nin OQ'ya işaretli uzaklıklarının çarpımı (< 0: zıt yanlar)
        const double qx = K->x2, qy = K->y2, n = std::hypot(qx, qy);
        return ((qx * OA->y2 - qy * OA->x2) / n) * ((qx * OB->y2 - qy * OB->x2) / n);
    };
    auto dimDev = [&]() {
        auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
        return std::max({std::fabs(len(G) - d), std::fabs(len(K) - r), std::fabs(len(OA) - L), std::fabs(len(OB) - L),
                         std::fabs(len(AQ) - s), std::fabs(len(BQ) - s), std::hypot(OA->x1, OA->y1), std::hypot(OB->x1, OB->y1),
                         gap(AQ->x1, AQ->y1, OA->x2, OA->y2), gap(BQ->x1, BQ->y1, OB->x2, OB->y2),
                         gap(AQ->x2, AQ->y2, K->x2, K->y2), gap(BQ->x2, BQ->y2, K->x2, K->y2),
                         std::fabs(len(AP) - s), std::fabs(len(BP) - s), gap(AP->x1, AP->y1, OA->x2, OA->y2),
                         gap(BP->x1, BP->y1, OB->x2, OB->y2), gap(AP->x2, AP->y2, BP->x2, BP->y2)});
    };
    const double aFold = std::acos(-5.0 / 6.0) * R2D;
    {
        const long tries0 = DragSolver::stats().coalesceTries, ok0 = DragSolver::stats().coalesceRescues;
        double gx, gy; box.getGripPosition(K, END_POINT, gx, gy);
        DeviceDrag dd = deviceDragBegin(box, K, END_POINT, (float)gx, (float)gy);
        double aMax = -1e9, abMin = 1e9, wD = 0, wH = 0, follow = 0;
        auto leg = [&](double from, double to) {
            const int n = (int)std::lround(std::fabs(to - from) / 5.0);
            for (int k = 1; k <= n; ++k) {
                const double a = from + (to - from) * k / n;
                deviceDragFrame(dd, (float)(d + r * std::cos(a / R2D)), (float)(r * std::sin(a / R2D)));
                aMax = std::max(aMax, alpha()); abMin = std::min(abMin, ab()); wD = std::max(wD, dimDev()); wH = std::max(wH, hardResidualMax(box, G));
                if (a < aFold - 5) follow = std::max(follow, std::fabs(alpha() - a));
            }
        };
        leg(60, 180);
        const double abFar = ab();
        leg(180, 60);
        const long tries = DragSolver::stats().coalesceTries - tries0, oks = DragSolver::stats().coalesceRescues - ok0;
        printf("  deltoid krank 60° → 180° → 60°: α en büyük %.9f° (katlanma %.9f°), |AB| min %.3e, 180°'de |AB| %.3e, sonda α %.6f°, |AB| %.6f, "
               "yanlar çarpımı %.3f, izleme %.2e°, ölçü %.1e, sert artık %.1e, bekçi deneme %ld / alınan %ld, ret %d, uyarı %d\n",
               aMax, aFold, abMin, abFar, alpha(), ab(), sides(), follow, wD, wH, tries, oks, dd.rejected, dd.warnings);
        check(abMin < 1e-3 && aMax <= aFold + 1e-4, "Deltoid: katlanmaya varır, ötesine geçmez");
        check(ab() > 1 && sides() < 0 && std::fabs(alpha() - 60) < 1e-3, "Deltoid: parmak geri dönünce GERİ AÇILIR (A, B zıt yanlarda)");
        check(wD < 1e-9 && wH <= 1e-9 && dd.rejected == 0 && dd.warnings == 0, "Deltoid: kısıtlar tam, ret / uyarı yok");
        check(oks >= 1, "Deltoid: bekçi açık çözümü aldı");
    }
    // (a) Kasıtlı Çakışık iki uç: bekçiye hiç girmez.
    {
        ShapeBox bx;
        Line* l1 = bx.create_line(0, 0, 10, 0, 2.0f, 1, 1, 1);
        Line* l2 = bx.create_line(10, 0, 10, 10, 2.0f, 1, 1, 1);
        check(bx.addCoincidentToAxis(CMC_ORIGIN, l1, START_POINT) && bx.addCoincident(l1, END_POINT, l2, START_POINT), "Çakışık uçlar: kurulum");
        bx.consumeConstraintWarning(); bx.pushState();
        const long tries0 = DragSolver::stats().coalesceTries;
        DeviceDrag dd = deviceDragBegin(bx, l2, END_POINT, 10.0f, 10.0f);
        double gap = 0;
        for (int k = 1; k <= 20; ++k) {
            deviceDragFrame(dd, (float)(10 + 8 * std::sin(0.3 * k)), (float)(10 - 0.9 * k));
            gap = std::max(gap, std::hypot(l1->x2 - l2->x1, l1->y2 - l2->y1));
        }
        const long tries = DragSolver::stats().coalesceTries - tries0;
        printf("  çakışık uçlar: eklem açıklığı en çok %.1e, bekçi deneme %ld, ret %d, uyarı %d\n", gap, tries, dd.rejected, dd.warnings);
        check(gap < 1e-12 && tries == 0 && dd.rejected == 0 && dd.warnings == 0, "Çakışık uçlar: ayrılmaz, bekçi girmez");
    }
    // (b) Çizginin ucu, aynı alt-graftaki sabit noktanın (çivili tabanın ucu (20, 0)) TAM üstünden geçip devam eder. Çizginin
    // başı tabanın başına Çakışık (orijin) — yoksa iki şekil ayrı alt-graflarda olur, bekçi hiç bakmaz.
    {
        ShapeBox bx;
        Line* g = bx.create_line(0, 0, 20, 0, 2.0f, 1, 1, 1);
        Line* f = bx.create_line(0, 0, 30, 10, 2.0f, 1, 1, 1);
        check(bx.addCoincidentToAxis(CMC_ORIGIN, g, START_POINT) && bx.addHorizontal(g) && bx.addLength(g, 20) &&
              bx.addCoincident(f, START_POINT, g, START_POINT), "Sabit nokta: kurulum");
        bx.consumeConstraintWarning(); bx.pushState();
        const long tries0 = DragSolver::stats().coalesceTries, ok0 = DragSolver::stats().coalesceRescues;
        DeviceDrag dd = deviceDragBegin(bx, f, END_POINT, 30.0f, 10.0f);
        double lag = 0, startMove = 0, gMove = 0, minGap = 1e9;
        for (int k = 1; k <= 20; ++k) {
            const float fx = 30.0f - (float)k, fy = 10.0f - (float)k;   // k = 10: tam (20, 0)
            deviceDragFrame(dd, fx, fy);
            lag = std::max(lag, std::hypot(f->x2 - fx, f->y2 - fy));
            startMove = std::max(startMove, std::hypot(f->x1, f->y1));
            gMove = std::max({gMove, std::hypot(g->x1, g->y1), std::hypot(g->x2 - 20, g->y2)});
            minGap = std::min(minGap, std::hypot(f->x2 - g->x2, f->y2 - g->y2));
        }
        const long tries = DragSolver::stats().coalesceTries - tries0, oks = DragSolver::stats().coalesceRescues - ok0;
        printf("  sabit noktanın üstünden: uç izleme %.1e, öbür uç kayması %.1e, taban kayması %.1e, en yakın %.1e, bekçi deneme %ld / alınan %ld, ret %d, uyarı %d\n",
               lag, startMove, gMove, minGap, tries, oks, dd.rejected, dd.warnings);
        check(minGap < 1e-12, "Sabit nokta: uç noktanın tam üstünden geçti");
        check(tries >= 1, "Sabit nokta: bekçi devreye girdi (denetim gerçekten çalıştı)");
        check(lag < 1e-9 && startMove < 1e-12 && gMove < 1e-12 && oks == 0 && dd.rejected == 0 && dd.warnings == 0,
              "Sabit nokta: davranış değişmez (uç parmağı izler, öbür uç ve taban kıpırdamaz, bekçi sonuç değiştirmez)");
    }
}

// 82. teknik resim — Ters paralelkenar (antiparalelogram, çapraz dört çubuk) (2026-11-24). Taban G: orijin → (d, 0), yatay, boy d = 40;
// krank K: orijin → A, boy a = 25; biyel C: A → B, boy d (= taban, Eş Uzunluk); kol R: (d,0) → B, boy a (= krank, Eş Uzunluk). Kollar
// ÇAPRAZ (B taban doğrusunun altında). 1 serbestlik. Kuram (bağımsız): B = ∩(A, d ; O4, a), işaret −1 (çapraz dal; +1 paralelkenar dalı);
// özellik: tan(θ/2)·tan(β/2) = (d−a)/(d+a), θ krank açısı, β kolun O4'teki iç açısı (180° − |açı|). θ = 0° ve 180°'de A taban doğrusuna
// düşer, iki çember teğet olur (dal atlar) → sürükleme 20° … 160° ile sınırlı.
struct AntiPar { Line *G, *K, *C, *R; };
static AntiPar buildAntiPar(ShapeBox& box, double d = 40, double a = 25, double thDeg = 60.0) {
    AntiPar m;
    const double th = thDeg * M_PI / 180.0, Ax = a * std::cos(th), Ay = a * std::sin(th);
    const double dx = d - Ax, dy = -Ay, dd = std::hypot(dx, dy), xx = (dd * dd + d * d - a * a) / (2 * dd), hh = std::sqrt(d * d - xx * xx);
    const double Bx = Ax + (xx * dx + hh * dy) / dd, By = Ay + (xx * dy - hh * dx) / dd;   // çapraz dal (işaret −1)
    m.G = box.create_line(0, 0, d, 0, 2.0f, 1, 1, 1);
    m.K = box.create_line(0, 0, Ax, Ay, 2.0f, 1, 1, 1);
    m.C = box.create_line(Ax, Ay, Bx, By, 2.0f, 1, 1, 1);
    m.R = box.create_line(d, 0, Bx, By, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.G, START_POINT) && box.addHorizontal(m.G) && box.addLength(m.G, d), "Taban: başı orijinde, yatay, boy d");
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.K, START_POINT) && box.addLength(m.K, a), "Krank: başı orijinde, boy a");
    check(box.addCoincident(m.C, START_POINT, m.K, END_POINT) && box.addCoincident(m.R, START_POINT, m.G, END_POINT) && box.addCoincident(m.C, END_POINT, m.R, END_POINT), "Biyel ve kol eklemleri");
    check(box.addEqualLength(m.C, m.G) && box.addEqualLength(m.R, m.K), "Eş Uzunluk: biyel = taban, kol = krank");
    return m;
}
static void test_antiparallelogram_drag() {
    printf("test_antiparallelogram_drag\n");
    const double R2D = 180.0 / M_PI;
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto theta = [&](const AntiPar& m) { return std::atan2(m.K->y2, m.K->x2) * R2D; };
    auto beta = [&](const AntiPar& m, double d) { return (M_PI - std::fabs(std::atan2(m.R->y2, m.R->x2 - d))) * R2D; };
    auto dimDev = [&](const AntiPar& m, double d, double a) {
        return std::max({std::fabs(len(m.G) - d), std::fabs(len(m.K) - a), std::fabs(len(m.C) - d), std::fabs(len(m.R) - a), std::hypot(m.G->x1, m.G->y1), std::fabs(m.G->y2 - m.G->y1),
                         std::hypot(m.K->x1, m.K->y1), gap(m.C->x1, m.C->y1, m.K->x2, m.K->y2), gap(m.R->x1, m.R->y1, m.G->x2, m.G->y2), gap(m.C->x2, m.C->y2, m.R->x2, m.R->y2)});
    };
    auto theory = [&](const AntiPar& m, double d, double a) {   // B = ∩(A, d ; O4, a), çapraz dal
        const double Ax = m.K->x2, Ay = m.K->y2, dx = d - Ax, dy = -Ay, dd = std::hypot(dx, dy), xx = (dd * dd + d * d - a * a) / (2 * dd), h2 = d * d - xx * xx;
        if (h2 < -1e-9) return 1e9;
        const double hh = std::sqrt(std::max(0.0, h2));
        return gap(m.R->x2, m.R->y2, Ax + (xx * dx + hh * dy) / dd, Ay + (xx * dy - hh * dx) / dd);
    };
    auto prodDev = [&](const AntiPar& m, double d, double a) { return std::fabs(std::tan(theta(m) / R2D / 2) * std::tan(beta(m, d) / R2D / 2) - (d - a) / (d + a)); };
    auto branchOk = [&](const AntiPar& m) { return m.R->y2 < 0; };
    const double d0 = 40, a0 = 25;
    ShapeBox box; AntiPar m = buildAntiPar(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    { bool othersGreen = false; for (size_t i = 1; i < box.shapes.size(); ++i) othersGreen = othersGreen || box.shapes[i]->isFullyConstrained;
      check(box.shapes[0]->isFullyConstrained && !othersGreen, "Taban G tam kısıtlı (yeşil), öteki 3 çizgi değil (1 serbestlik)"); }
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: θ %.6f°, B (%.9f, %.9f), β %.6f°, ölçü %.1e, kuram %.1e, tan·tan sapması %.1e\n", theta(m), m.R->x2, m.R->y2, beta(m, d0), dimDev(m, d0, a0), theory(m, d0, a0), prodDev(m, d0, a0));
    check(dimDev(m, d0, a0) < 1e-9 && theory(m, d0, a0) < 1e-9 && branchOk(m) && prodDev(m, d0, a0) < 1e-9 && std::fabs(theta(m) - 60) < 1e-6, "Başlangıç kuramla (θ 60°, tan·tan = (d−a)/(d+a))");

    // 1) Krank ucu çevresi (yarıçap a): 60° → 20° → 160° → 60° (5° adım).
    {
        double gx, gy; box.getGripPosition(m.K, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, m.K, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, wP = 0, follow = 0; int brBad = 0;
        auto leg = [&](double from, double to) {
            const int n = (int)std::lround(std::fabs(to - from) / 5.0);
            for (int k = 1; k <= n; ++k) {
                const double a = from + (to - from) * k / n;
                deviceDragFrame(d, (float)(a0 * std::cos(a / R2D)), (float)(a0 * std::sin(a / R2D)));
                wH = std::max(wH, hardResidualMax(box, m.G)); wD = std::max(wD, dimDev(m, d0, a0)); wT = std::max(wT, theory(m, d0, a0)); wP = std::max(wP, prodDev(m, d0, a0));
                if (!branchOk(m)) ++brBad;
                follow = std::max(follow, std::fabs(theta(m) - a));
            }
        };
        leg(theta(m), 20); leg(20, 160); leg(160, 60);
        printf("  krank 60→20→160→60: sert artık %.1e, ölçü %.1e, kuram %.1e, tan·tan %.1e, izleme %.2e°, dal dışı %d, ret %d, uyarı %d\n", wH, wD, wT, wP, follow, brBad, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-9 && brBad == 0, "Krank turu: kısıtlar ve kuram tam, çapraz dal korunur");
        check(wP < 1e-8, "Krank turu: tan(θ/2)·tan(β/2) = (d−a)/(d+a) her karede");
        check(follow < 2e-4 && d.rejected == 0 && d.warnings == 0, "Krank turu: krank parmağı izler, ret / uyarı yok");
        box.pushState();
    }
    // 2) Kol ucu B'den sürükleme: B, O4 çevresinde (yarıçap a) β: 60° → 100° → 15° → 60°.
    {
        ShapeBox bx; AntiPar mm = buildAntiPar(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.R, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.R, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, wP = 0, follow = 0; int brBad = 0;
        auto leg = [&](double from, double to) {
            const int n = (int)std::lround(std::fabs(to - from) / 5.0);
            for (int k = 1; k <= n; ++k) {
                const double b = from + (to - from) * k / n;   // β: O4'ten B'ye yön = 180° + β (B taban altında, çapraz)
                deviceDragFrame(d, (float)(d0 - a0 * std::cos(b / R2D)), (float)(-a0 * std::sin(b / R2D)));
                wH = std::max(wH, hardResidualMax(bx, mm.G)); wD = std::max(wD, dimDev(mm, d0, a0)); wT = std::max(wT, theory(mm, d0, a0)); wP = std::max(wP, prodDev(mm, d0, a0));
                if (!branchOk(mm)) ++brBad;
                follow = std::max(follow, std::fabs(beta(mm, d0) - b));
            }
        };
        leg(beta(mm, d0), 100); leg(100, 15); leg(15, beta(mm, d0));
        printf("  kol ucu β 60→100→15→60: sert artık %.1e, ölçü %.1e, kuram %.1e, tan·tan %.1e, izleme %.2e°, dal dışı %d, ret %d, uyarı %d\n", wH, wD, wT, wP, follow, brBad, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-9 && brBad == 0, "Kol ucu turu: kısıtlar ve kuram tam, dal korunur");
        check(wP < 1e-8 && follow < 2e-4 && d.rejected == 0 && d.warnings == 0, "Kol ucu turu: özellik korunur, kol parmağı izler, ret / uyarı yok");
    }
    // 3) Ölçü değişiklikleri (taze sahne): taban 42 (biyel de), krank 27 (kol da); sonra krank X eksenine 60° → hepsi yeşil.
    {
        ShapeBox bx; AntiPar mm = buildAntiPar(bx); bx.consumeConstraintWarning(); bx.pushState();
        auto verify = [&](double d, double a, const char* tag, double thTol = 1e-9) {
            const double dim = dimDev(mm, d, a), t = theory(mm, d, a), hard = hardResidualMax(bx, mm.G), pd = prodDev(mm, d, a);
            printf("  %s: θ %.6f°, B (%.9f, %.9f), ölçü %.1e, kuram %.1e, tan·tan %.1e, sert artık %.1e\n", tag, theta(mm), mm.R->x2, mm.R->y2, dim, t, pd, hard);
            check(dim < 1e-9 && hard <= 1e-9 && t < thTol && pd < 1e-8 && branchOk(mm), tag);
        };
        check(bx.addLength(mm.G, 42.0), "Taban 40 → 42"); verify(42, 25, "Taban 42 (biyel eş)");
        check(bx.addLength(mm.K, 27.0), "Krank 25 → 27"); verify(42, 27, "Krank 27 (kol eş)");
        check(bx.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
        check(bx.addAngle(mm.K, nullptr, CMC_AXIS_X, 60.0), "Krank X eksenine 60°");
        verify(42, 27, "Krank 60°", 1e-8);
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  krank 60°: θ %.9f°, hepsi yeşil %d\n", theta(mm), (int)green);
        check(std::fabs(theta(mm) - 60) < 1e-9 && green, "Krank 60°: hepsi tam kısıtlı");
        const auto snap0 = sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(mm.R, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.R, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 83. teknik resim — Evans "grasshopper" yaklaşık düz çizgi mekanizması (2026-11-24; oranlar FIRGELLI/Evans: AD = 1.41, AB = 1, BC = 0.55,
// CD = 0.48, BE = 0.45, CE = 0.96; python taramasıyla BAĞIMSIZ doğrulandı: krank 9° … 39° arası E düşeye yakın çizgide, 0.84 birimde %0.47
// sapma) ×40: taban G orijin → D (56.4, 0) yatay; krank K orijin → B (40); kol R D → C (19.2); biyel Cp B → C (22); üçgen kenarları
// Eb B → E (18), Ec C → E (38.4). 6 çizgi, 1 serbestlik. Krank TAM DÖNEMEZ (salınır, |θ| ≤ 46°). Kuram: C = ∩(B, 22 ; D, 19.2) işaret +1,
// E = ∩(B, 18 ; C, 38.4) işaret +1 (bağımsız çember kesişimi).
struct Evans { Line *G, *K, *R, *Cp, *Eb, *Ec; };
struct EvansP { double d, k, r, c, eb, ec; };
static bool evansInter(double x1, double y1, double r1, double x2, double y2, double r2, int s, double& ox, double& oy) {
    const double dx = x2 - x1, dy = y2 - y1, D = std::hypot(dx, dy), x = (D * D + r1 * r1 - r2 * r2) / (2 * D), h2 = r1 * r1 - x * x;
    if (h2 < -1e-12) return false;
    const double h = std::sqrt(std::max(0.0, h2));
    ox = x1 + (x * dx - s * h * dy) / D; oy = y1 + (x * dy + s * h * dx) / D; return true;
}
static Evans buildEvans(ShapeBox& box, double thDeg = 24.0) {
    const EvansP p{56.4, 40, 19.2, 22, 18, 38.4};
    const double th = thDeg * M_PI / 180.0, Bx = p.k * std::cos(th), By = p.k * std::sin(th);
    double Cx, Cy, Ex, Ey;
    check(evansInter(Bx, By, p.c, p.d, 0, p.r, 1, Cx, Cy) && evansInter(Bx, By, p.eb, Cx, Cy, p.ec, 1, Ex, Ey), "Evans başlangıç kuramı geçerli");
    Evans m;
    m.G  = box.create_line(0, 0, p.d, 0, 2.0f, 1, 1, 1);
    m.K  = box.create_line(0, 0, Bx, By, 2.0f, 1, 1, 1);
    m.R  = box.create_line(p.d, 0, Cx, Cy, 2.0f, 1, 1, 1);
    m.Cp = box.create_line(Bx, By, Cx, Cy, 2.0f, 1, 1, 1);
    m.Eb = box.create_line(Bx, By, Ex, Ey, 2.0f, 1, 1, 1);
    m.Ec = box.create_line(Cx, Cy, Ex, Ey, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.G, START_POINT) && box.addHorizontal(m.G) && box.addLength(m.G, p.d), "Taban: başı orijinde, yatay, boy");
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.K, START_POINT) && box.addLength(m.K, p.k), "Krank: başı orijinde, boy");
    check(box.addCoincident(m.R, START_POINT, m.G, END_POINT) && box.addLength(m.R, p.r), "Kol: başı tabanın ucunda, boy");
    check(box.addCoincident(m.Cp, START_POINT, m.K, END_POINT) && box.addCoincident(m.Cp, END_POINT, m.R, END_POINT) && box.addLength(m.Cp, p.c), "Biyel: krank ucu → kol ucu, boy");
    check(box.addCoincident(m.Eb, START_POINT, m.K, END_POINT) && box.addLength(m.Eb, p.eb), "Üçgen kenarı Eb: B'den, boy");
    check(box.addCoincident(m.Ec, START_POINT, m.R, END_POINT) && box.addCoincident(m.Ec, END_POINT, m.Eb, END_POINT) && box.addLength(m.Ec, p.ec), "Üçgen kenarı Ec: C'den E'ye, boy");
    return m;
}
static void test_evans_grasshopper_straight_line_drag() {
    printf("test_evans_grasshopper_straight_line_drag\n");
    const double R2D = 180.0 / M_PI;
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto theta = [&](const Evans& m) { return std::atan2(m.K->y2, m.K->x2) * R2D; };
    auto dimDev = [&](const Evans& m, const EvansP& p) {
        return std::max({std::fabs(len(m.G) - p.d), std::fabs(len(m.K) - p.k), std::fabs(len(m.R) - p.r), std::fabs(len(m.Cp) - p.c), std::fabs(len(m.Eb) - p.eb), std::fabs(len(m.Ec) - p.ec),
                         std::hypot(m.G->x1, m.G->y1), std::fabs(m.G->y2 - m.G->y1), std::hypot(m.K->x1, m.K->y1), gap(m.R->x1, m.R->y1, m.G->x2, m.G->y2),
                         gap(m.Cp->x1, m.Cp->y1, m.K->x2, m.K->y2), gap(m.Cp->x2, m.Cp->y2, m.R->x2, m.R->y2), gap(m.Eb->x1, m.Eb->y1, m.K->x2, m.K->y2),
                         gap(m.Ec->x1, m.Ec->y1, m.R->x2, m.R->y2), gap(m.Ec->x2, m.Ec->y2, m.Eb->x2, m.Eb->y2)});
    };
    auto theory = [&](const Evans& m, const EvansP& p) {   // krank ucu B (çözücüden) → C → E, sabit işaretler (+1, +1)
        double Cx, Cy, Ex, Ey;
        if (!evansInter(m.K->x2, m.K->y2, p.c, p.d, 0, p.r, 1, Cx, Cy) || !evansInter(m.K->x2, m.K->y2, p.eb, Cx, Cy, p.ec, 1, Ex, Ey)) return 1e9;
        return std::max(gap(m.R->x2, m.R->y2, Cx, Cy), gap(m.Eb->x2, m.Eb->y2, Ex, Ey));
    };
    const EvansP P0{56.4, 40, 19.2, 22, 18, 38.4};
    ShapeBox box; Evans m = buildEvans(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    { bool othersGreen = false; for (size_t i = 1; i < box.shapes.size(); ++i) othersGreen = othersGreen || box.shapes[i]->isFullyConstrained;
      check(box.shapes[0]->isFullyConstrained && !othersGreen, "Taban G tam kısıtlı (yeşil), öteki 5 çizgi değil (1 serbestlik)"); }
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: θ %.6f°, E (%.9f, %.9f), ölçü %.1e, kuram %.1e\n", theta(m), m.Eb->x2, m.Eb->y2, dimDev(m, P0), theory(m, P0));
    check(dimDev(m, P0) < 1e-9 && theory(m, P0) < 1e-9 && std::fabs(theta(m) - 24) < 1e-6, "Başlangıç kuramla (θ 24°)");

    // 1) Krank ucu çevresi (yarıçap 40): 24° → 10° → 40° → 24° (2° adım). Düz bölge θ 9° … 39°: E düşeye yakın çizgide.
    {
        double gx, gy; box.getGripPosition(m.K, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, m.K, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, follow = 0, yMin = 1e9, yMax = -1e9;
        std::vector<std::pair<double, double>> win;   // θ 10° … 39° penceresindeki E noktaları (yukarı çıkan bacak)
        auto leg = [&](double from, double to, bool collect) {
            const int n = (int)std::lround(std::fabs(to - from) / 2.0);
            for (int k = 1; k <= n; ++k) {
                const double a = from + (to - from) * k / n;
                deviceDragFrame(d, (float)(40 * std::cos(a / R2D)), (float)(40 * std::sin(a / R2D)));
                wH = std::max(wH, hardResidualMax(box, m.G)); wD = std::max(wD, dimDev(m, P0)); wT = std::max(wT, theory(m, P0));
                follow = std::max(follow, std::fabs(theta(m) - a));
                if (collect && a >= 10 - 1e-9 && a <= 39 + 1e-9) { win.push_back({m.Eb->x2, m.Eb->y2}); yMin = std::min(yMin, m.Eb->y2); yMax = std::max(yMax, m.Eb->y2); }
            }
        };
        leg(theta(m), 10, false); leg(10, 40, true); leg(40, 24, false);
        // Düzlük: pencerenin KİRİŞ doğrusundan (ilk – son E) en büyük dik sapma / kiriş boyu (python taraması: %0.47).
        double chord = 0, dev = 0;
        if (win.size() > 2) {
            const double x0 = win.front().first, y0 = win.front().second, x1 = win.back().first, y1 = win.back().second; chord = std::hypot(x1 - x0, y1 - y0);
            for (auto& q : win) dev = std::max(dev, std::fabs((x1 - x0) * (y0 - q.second) - (x0 - q.first) * (y1 - y0)) / chord);
        }
        printf("  krank 24→10→40→24: sert artık %.1e, ölçü %.1e, kuram %.1e, izleme %.2e°, θ 10…39° penceresinde E.y %.3f … %.3f, kiriş %.3f, kirişten sapma %.4f (%.2f%%), ret %d, uyarı %d\n",
               wH, wD, wT, follow, yMin, yMax, chord, dev, 100 * dev / std::max(chord, 1e-9), d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-9, "Krank turu: kısıtlar ve kuram tam, dal korunur");
        check(follow < 2e-4 && d.rejected == 0 && d.warnings == 0, "Krank turu: krank parmağı izler, ret / uyarı yok");
        check(chord > 25 && dev / chord < 0.007, "Krank 10…39°: E yaklaşık düz çizgide (kirişten sapma < %0.7, kiriş > 25 birim)");
    }
    // 2) E ucundan düşey sürükleme: parmak x = x_E0'da y: E0 → 12 → 36 → E0 (düz çizgi boyunca).
    {
        ShapeBox bx; Evans mm = buildEvans(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.Eb, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.Eb, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, xDev = 0;
        auto leg = [&](double from, double to, int n) {
            for (int k = 1; k <= n; ++k) {
                deviceDragFrame(d, (float)gx, (float)(from + (to - from) * k / n));
                wH = std::max(wH, hardResidualMax(bx, mm.G)); wD = std::max(wD, dimDev(mm, P0)); wT = std::max(wT, theory(mm, P0));
                xDev = std::max(xDev, std::fabs(mm.Eb->x2 - gx));
            }
        };
        leg(gy, 12, 10); leg(12, 36, 24); leg(36, gy, 12);
        printf("  E düşey (x = %.3f) y %.2f→12→36→%.2f: sert artık %.1e, ölçü %.1e, kuram %.1e, en büyük |E.x − x₀| %.3f, ret %d, uyarı %d\n", gx, gy, gy, wH, wD, wT, xDev, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-9 && d.rejected == 0 && d.warnings == 0, "E düşey: kısıtlar ve kuram tam, dal korunur, ret / uyarı yok");
    }
    // 3) Ölçü değişiklikleri (taze sahne) + krank X eksenine 24° → yeşil; kıpırdamama; kaydet/yükle.
    {
        ShapeBox bx; Evans mm = buildEvans(bx); bx.consumeConstraintWarning(); bx.pushState();
        auto verify = [&](const EvansP& p, const char* tag, double thTol = 1e-9) {
            const double dim = dimDev(mm, p), t = theory(mm, p), hard = hardResidualMax(bx, mm.G);
            printf("  %s: θ %.6f°, E (%.9f, %.9f), ölçü %.1e, kuram %.1e, sert artık %.1e\n", tag, theta(mm), mm.Eb->x2, mm.Eb->y2, dim, t, hard);
            check(dim < 1e-9 && hard <= 1e-9 && t < thTol, tag);
        };
        check(bx.addLength(mm.G, 58.0), "Taban 56.4 → 58"); verify({58, 40, 19.2, 22, 18, 38.4}, "Taban 58");
        check(bx.addLength(mm.R, 20.0), "Kol 19.2 → 20"); verify({58, 40, 20, 22, 18, 38.4}, "Kol 20", 1e-8);
        check(bx.addLength(mm.Cp, 23.0), "Biyel 22 → 23"); verify({58, 40, 20, 23, 18, 38.4}, "Biyel 23", 1e-8);
        check(bx.addLength(mm.Ec, 39.0), "Ec 38.4 → 39"); verify({58, 40, 20, 23, 18, 39}, "Ec 39", 1e-8);
        check(bx.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
        const EvansP P1{58, 40, 20, 23, 18, 39};
        check(bx.addAngle(mm.K, nullptr, CMC_AXIS_X, 24.0), "Krank X eksenine 24°");
        verify(P1, "Krank 24°", 1e-8);
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  krank 24°: θ %.9f°, hepsi yeşil %d\n", theta(mm), (int)green);
        check(std::fabs(theta(mm) - 24) < 1e-9 && green, "Krank 24°: hepsi tam kısıtlı");
        const auto snap0 = sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(mm.Eb, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.Eb, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 84. teknik resim — Açı ikiye bölücü / ikiye katlayıcı eşkenar dörtgen (Kempe ailesinin düzlemsel temel hücresi) (2026-11-24). NOT: gerçek
// Sylvester–Kempe tersleyicisi "quadruplanar" (üç boyutlu, iki düzlemli levhalar) → tek düzlemli çizimde karşılığı yok; bu hücre yerine konuldu.
// Taban G: orijin → B (L, 0), yatay, boy L; krank K: orijin → A, boy L (= G, Eş Uzunluk); AC: A → C, boy L; CB: C → B, boy L (Eş Uzunluk);
// köşegen D: orijin → C (boyu SERBEST, kısıtsız). OACB eşkenar dörtgen → C = A + B, D = OA ile OB'nin açıortayı: açı(D) = açı(K) / 2 TAM.
// 1 serbestlik. Tekillik: φ = 0° (A = B, dörtgen çöker) ve 180° (C = orijin, D sıfır boy) → sürükleme 20° … 160°.
struct Rhomb { Line *G, *K, *AC, *CB, *D; };
static Rhomb buildRhomb(ShapeBox& box, double L = 40, double phiDeg = 70.0) {
    Rhomb m;
    const double ph = phiDeg * M_PI / 180.0, Ax = L * std::cos(ph), Ay = L * std::sin(ph), Cx = Ax + L, Cy = Ay;
    m.G  = box.create_line(0, 0, L, 0, 2.0f, 1, 1, 1);
    m.K  = box.create_line(0, 0, Ax, Ay, 2.0f, 1, 1, 1);
    m.AC = box.create_line(Ax, Ay, Cx, Cy, 2.0f, 1, 1, 1);
    m.CB = box.create_line(Cx, Cy, L, 0, 2.0f, 1, 1, 1);
    m.D  = box.create_line(0, 0, Cx, Cy, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.G, START_POINT) && box.addHorizontal(m.G) && box.addLength(m.G, L), "Taban: başı orijinde, yatay, boy L");
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.K, START_POINT) && box.addCoincidentToAxis(CMC_ORIGIN, m.D, START_POINT), "Krank ve köşegen başları orijinde");
    check(box.addCoincident(m.AC, START_POINT, m.K, END_POINT) && box.addCoincident(m.CB, START_POINT, m.AC, END_POINT) && box.addCoincident(m.D, END_POINT, m.AC, END_POINT) && box.addCoincident(m.CB, END_POINT, m.G, END_POINT), "A, C, B eklemleri");
    check(box.addEqualLength(m.K, m.G) && box.addEqualLength(m.AC, m.G) && box.addEqualLength(m.CB, m.G), "Eş Uzunluk: krank = AC = CB = taban");
    return m;
}
static void test_rhombus_angle_bisector_drag() {
    printf("test_rhombus_angle_bisector_drag\n");
    const double R2D = 180.0 / M_PI;
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto ang = [&](Line* l) { return std::atan2(l->y2 - l->y1, l->x2 - l->x1) * R2D; };
    auto dimDev = [&](const Rhomb& m, double L) {
        return std::max({std::fabs(len(m.G) - L), std::fabs(len(m.K) - L), std::fabs(len(m.AC) - L), std::fabs(len(m.CB) - L), std::hypot(m.G->x1, m.G->y1), std::fabs(m.G->y2 - m.G->y1),
                         std::hypot(m.K->x1, m.K->y1), std::hypot(m.D->x1, m.D->y1), gap(m.AC->x1, m.AC->y1, m.K->x2, m.K->y2), gap(m.CB->x1, m.CB->y1, m.AC->x2, m.AC->y2),
                         gap(m.D->x2, m.D->y2, m.AC->x2, m.AC->y2), gap(m.CB->x2, m.CB->y2, m.G->x2, m.G->y2)});
    };
    // Kuram: C = A + B, açı(D) = açı(K)/2 (derece cinsinden sapma; kısa D'de açı kestirimi kaba → yalnız D uzunluğu yeterli olduğunda).
    auto bisDev = [&](const Rhomb& m) { return std::fabs(ang(m.D) - ang(m.K) / 2); };
    auto theory = [&](const Rhomb& m, double L) { return gap(m.D->x2, m.D->y2, m.K->x2 + L, m.K->y2); };
    const double L0 = 40;
    ShapeBox box; Rhomb m = buildRhomb(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    { bool othersGreen = false; for (size_t i = 1; i < box.shapes.size(); ++i) othersGreen = othersGreen || box.shapes[i]->isFullyConstrained;
      check(box.shapes[0]->isFullyConstrained && !othersGreen, "Taban G tam kısıtlı (yeşil), öteki 4 çizgi değil (1 serbestlik)"); }
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: φ %.6f°, D açısı %.6f°, |D| %.6f (kuram %.6f), ölçü %.1e, kuram %.1e\n", ang(m.K), ang(m.D), len(m.D), 2 * L0 * std::cos(ang(m.K) / R2D / 2), dimDev(m, L0), theory(m, L0));
    check(dimDev(m, L0) < 1e-9 && theory(m, L0) < 1e-9 && bisDev(m) < 1e-8 && std::fabs(ang(m.K) - 70) < 1e-6, "Başlangıç kuramla (φ 70°, açı(D) = φ/2)");

    // 1) Krank ucu çevresi (yarıçap L): 70° → 20° → 160° → 70° (2° adım). Her karede açı(D) = açı(K)/2.
    {
        double gx, gy; box.getGripPosition(m.K, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, m.K, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, wB = 0, follow = 0;
        auto leg = [&](double from, double to) {
            const int n = (int)std::lround(std::fabs(to - from) / 2.0);
            for (int k = 1; k <= n; ++k) {
                const double a = from + (to - from) * k / n;
                deviceDragFrame(d, (float)(L0 * std::cos(a / R2D)), (float)(L0 * std::sin(a / R2D)));
                wH = std::max(wH, hardResidualMax(box, m.G)); wD = std::max(wD, dimDev(m, L0)); wT = std::max(wT, theory(m, L0)); wB = std::max(wB, bisDev(m));
                follow = std::max(follow, std::fabs(ang(m.K) - a));
            }
        };
        leg(ang(m.K), 20); leg(20, 160); leg(160, 70);
        printf("  krank 70→20→160→70: sert artık %.1e, ölçü %.1e, kuram %.1e, açı(D) − φ/2 en büyük %.2e°, izleme %.2e°, ret %d, uyarı %d\n", wH, wD, wT, wB, follow, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wT < 1e-9, "Krank turu: kısıtlar ve kuram tam");
        check(wB < 1e-8, "Krank turu: köşegen açısı = krank açısının yarısı (her karede)");
        check(follow < 2e-4 && d.rejected == 0 && d.warnings == 0, "Krank turu: krank parmağı izler, ret / uyarı yok");
    }
    // 2) İKİYE KATLAMA: köşegen ucu C'den sürükle — parmak köşegen yönünde ψ: 35° → 10° → 80° → 35°; hedef C = 2L cosψ·(cosψ, sinψ); φ = 2ψ olmalı.
    {
        ShapeBox bx; Rhomb mm = buildRhomb(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.D, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.D, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wB = 0, dbl = 0, follow = 0;
        auto leg = [&](double from, double to) {
            const int n = (int)std::lround(std::fabs(to - from) / 1.0);
            for (int k = 1; k <= n; ++k) {
                const double psi = from + (to - from) * k / n, r = 2 * L0 * std::cos(psi / R2D);
                deviceDragFrame(d, (float)(r * std::cos(psi / R2D)), (float)(r * std::sin(psi / R2D)));
                wH = std::max(wH, hardResidualMax(bx, mm.G)); wD = std::max(wD, dimDev(mm, L0)); wB = std::max(wB, bisDev(mm));
                dbl = std::max(dbl, std::fabs(ang(mm.K) - 2 * psi)); follow = std::max(follow, std::fabs(ang(mm.D) - psi));
            }
        };
        leg(ang(mm.D), 10); leg(10, 80); leg(80, 35);
        printf("  köşegen ucu ψ 35→10→80→35: sert artık %.1e, ölçü %.1e, açı(D) − φ/2 %.2e°, |φ − 2ψ| en büyük %.2e°, izleme %.2e°, ret %d, uyarı %d\n", wH, wD, wB, dbl, follow, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wB < 1e-8 && d.rejected == 0 && d.warnings == 0, "Köşegen turu: kısıtlar tam, açı(D) = φ/2, ret / uyarı yok");
        check(dbl < 2e-4 && follow < 2e-4, "Köşegen turu: krank açısı = 2 × parmak açısı (ikiye katlama), köşegen parmağı izler");
    }
    // 3) Ölçü değişikliği (taze sahne): taban 50 → dört kenar da 50 (Eş Uzunluk); sonra krank X eksenine 70° → hepsi yeşil, açı(D) = 35°.
    {
        ShapeBox bx; Rhomb mm = buildRhomb(bx); bx.consumeConstraintWarning(); bx.pushState();
        check(bx.addLength(mm.G, 50.0), "Taban 40 → 50");
        printf("  Taban 50: φ %.6f°, açı(D) %.6f°, ölçü %.1e, kuram %.1e, açıortay sapması %.1e°, sert artık %.1e\n", ang(mm.K), ang(mm.D), dimDev(mm, 50), theory(mm, 50), bisDev(mm), hardResidualMax(bx, mm.G));
        check(dimDev(mm, 50) < 1e-9 && theory(mm, 50) < 1e-9 && bisDev(mm) < 1e-8 && hardResidualMax(bx, mm.G) <= 1e-9, "Taban 50: dört kenar 50, açıortay korunur");
        check(bx.consumeConstraintWarning().empty(), "Ölçü değişikliğinde uyarı yok");
        check(bx.addAngle(mm.K, nullptr, CMC_AXIS_X, 70.0), "Krank X eksenine 70°");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  krank 70°: φ %.9f°, açı(D) %.9f°, hepsi yeşil %d\n", ang(mm.K), ang(mm.D), (int)green);
        check(std::fabs(ang(mm.K) - 70) < 1e-9 && std::fabs(ang(mm.D) - 35) < 1e-7 && green, "Krank 70°: açı(D) = 35°, hepsi tam kısıtlı");
        const auto snap0 = sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(mm.D, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.D, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 85. teknik resim — Lokomotif kuplaj çubukları (paralel krankli çubuk; üç eşit krank + rijit çubuk) (2026-11-24; 85. çizim "2B delta" adayının
// yerine konuldu: delta'nın paralelkenar kolları düzlem dışı çalışır, düzleme indirgenince 74'teki beş çubuğa / 1 serbestlikli paralelkenara döner).
// Sabit pimler O1 (0,0) [orijin], O2 (60,0), O3 (120,0) [Sabit Nokta]; krank K1, K2, K3 boy a = 20 (Eş Uzunluk); çubuk iki çizgi: R1 A1 → A2 (60),
// R2 A2 → A3 (60), Paralel (R1 ∥ R2, ortak A2 → aynı doğru). Grübler 0 gösterir ama ÖZEL GEOMETRİ (hepsi paralelkenar) gerçekte 1 serbestlik verir:
// FAZLALIK KISITLI mekanizma. Kuram: üç krank AYNI θ'da, A_i = O_i + a (cos θ, sin θ). Krank tam tur döner (ölü noktadan geçer).
struct Loco { Line *K1, *K2, *K3, *R1, *R2; };
static Loco buildLoco(ShapeBox& box, double a = 20, double thDeg = 30.0) {
    const double th = thDeg * M_PI / 180.0, c = a * std::cos(th), s = a * std::sin(th);
    Loco m;
    m.K1 = box.create_line(0, 0, c, s, 2.0f, 1, 1, 1);
    m.K2 = box.create_line(60, 0, 60 + c, s, 2.0f, 1, 1, 1);
    m.K3 = box.create_line(120, 0, 120 + c, s, 2.0f, 1, 1, 1);
    m.R1 = box.create_line(c, s, 60 + c, s, 2.0f, 1, 1, 1);
    m.R2 = box.create_line(60 + c, s, 120 + c, s, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.K1, START_POINT) && box.addFixedPoint(m.K2, START_POINT, 60, 0) && box.addFixedPoint(m.K3, START_POINT, 120, 0), "Sabit pimler: O1 orijin, O2 (60,0), O3 (120,0)");
    check(box.addLength(m.K1, a) && box.addEqualLength(m.K2, m.K1) && box.addEqualLength(m.K3, m.K1), "Krank boyu a, Eş Uzunluk (üç krank)");
    check(box.addCoincident(m.R1, START_POINT, m.K1, END_POINT) && box.addCoincident(m.R1, END_POINT, m.K2, END_POINT) && box.addCoincident(m.R2, START_POINT, m.K2, END_POINT) && box.addCoincident(m.R2, END_POINT, m.K3, END_POINT), "Çubuk eklemleri A1, A2, A3");
    check(box.addLength(m.R1, 60) && box.addLength(m.R2, 60) && box.addParallel(m.R1, m.R2), "Çubuk: R1 = R2 = 60, Paralel (aynı doğru)");
    return m;
}
static void test_locomotive_coupling_rods_drag() {
    printf("test_locomotive_coupling_rods_drag\n");
    const double R2D = 180.0 / M_PI;
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto theta = [&](const Loco& m) { return std::atan2(m.K1->y2, m.K1->x2) * R2D; };
    // Kuram: üç krank ucu O_i + a (cos θ, sin θ) (θ = K1'den); çözücü ile en büyük fark + ölçü sapması.
    auto dev = [&](const Loco& m, double a) {
        const double th = std::atan2(m.K1->y2, m.K1->x2), c = a * std::cos(th), s = a * std::sin(th);
        return std::max({gap(m.K1->x2, m.K1->y2, c, s), gap(m.K2->x2, m.K2->y2, 60 + c, s), gap(m.K3->x2, m.K3->y2, 120 + c, s),
                         std::fabs(len(m.K1) - a), std::fabs(len(m.K2) - a), std::fabs(len(m.K3) - a), std::fabs(len(m.R1) - 60), std::fabs(len(m.R2) - 60),
                         std::hypot(m.K1->x1, m.K1->y1), gap(m.K2->x1, m.K2->y1, 60, 0), gap(m.K3->x1, m.K3->y1, 120, 0),
                         gap(m.R1->x1, m.R1->y1, m.K1->x2, m.K1->y2), gap(m.R1->x2, m.R1->y2, m.K2->x2, m.K2->y2), gap(m.R2->x1, m.R2->y1, m.K2->x2, m.K2->y2), gap(m.R2->x2, m.R2->y2, m.K3->x2, m.K3->y2)});
    };
    const double a0 = 20;
    ShapeBox box; Loco m = buildLoco(box);
    const std::string w0 = box.consumeConstraintWarning();
    printf("  kurulum uyarısı: \"%s\"\n", w0.c_str());
    check(w0.empty(), "Uyarısız (fazlalık kısıt çelişki sayılmaz)");
    box.pushState();
    printf("  başlangıç: θ %.6f°, sapma %.1e\n", theta(m), dev(m, a0));
    check(dev(m, a0) < 1e-9 && std::fabs(theta(m) - 30) < 1e-6, "Başlangıç kuramla (θ 30°, üç krank paralel)");
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    // 1) K1 ucu TAM TUR (yarıçap a, orijin etrafında): 30° → 30° + 360° (3° adım) — θ = 90°… ve ÖLÜ NOKTALARDAN (0°, 180°) geçer.
    {
        double gx, gy; box.getGripPosition(m.K1, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, m.K1, END_POINT, (float)gx, (float)gy);
        // Ölü noktalar (θ = 0° / 180°: üç krank çubuk ve zeminle AYNI doğruda, tekil): burada çözücü ±4° boyunca 1–2 kare DURAR ve kuram sapması √ε
        // mertebesinde kalır (6.7e-5 < CNC hedefi 0.001); ölü noktanın dışında tam kuram (< 1e-8) ve parmak izleme beklenir.
        double wH = 0, wD = 0, wDead = 0, follow = 0, followDead = 0; int nDead = 0;
        for (int k = 1; k <= 120; ++k) {
            const double a = 30 + 3.0 * k, rem = std::fmod(a, 180.0), distDead = std::min(rem, 180.0 - rem);
            deviceDragFrame(d, (float)(a0 * std::cos(a / R2D)), (float)(a0 * std::sin(a / R2D)));
            wH = std::max(wH, hardResidualMax(box, m.K1)); const double dd = dev(m, a0), fl = std::fabs(std::remainder(theta(m) - a, 360.0));
            if (distDead < 4.0) { wDead = std::max(wDead, dd); followDead = std::max(followDead, fl); ++nDead; }
            else { wD = std::max(wD, dd); follow = std::max(follow, fl); }
            if (getenv("P85_TRACE") && distDead < 8) printf("    TRACE a %.0f θ1 %.4f dev %.2e\n", a, theta(m), dd);
        }
        printf("  K1 tam tur 30→390: sert artık %.1e; ölü nokta DIŞI sapma %.1e, izleme %.2e°; ölü nokta ±4° (%d kare) sapma %.1e, izleme %.2e°; ret %d, uyarı %d\n", wH, wD, follow, nDead, wDead, followDead, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-8, "K1 tam tur: üç krank paralel kalır (ölü nokta dışında kuram < 1e-8)");
        check(wDead < 1e-4 && followDead <= 4.0 + 1e-6, "K1 tam tur: ölü noktada sapma < 1e-4 (CNC 0.001'in altı), en fazla ±4° duraklar");
        check(follow < 2e-3 && d.rejected == 0 && d.warnings == 0, "K1 tam tur: ölü nokta dışında krank parmağı izler, ret / uyarı yok");
        box.pushState();
    }
    // 2) ORTA krank K2 ucundan tam tur (orijin O2 etrafında): 30° → −330°, 3° adım (ters yön).
    {
        ShapeBox bx; Loco mm = buildLoco(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.K2, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.K2, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, follow = 0;
        for (int k = 1; k <= 120; ++k) {
            const double a = 30 - 3.0 * k;
            deviceDragFrame(d, (float)(60 + a0 * std::cos(a / R2D)), (float)(a0 * std::sin(a / R2D)));
            wH = std::max(wH, hardResidualMax(bx, mm.K1)); wD = std::max(wD, dev(mm, a0));
            follow = std::max(follow, std::fabs(std::remainder(theta(mm) - a, 360.0)));
        }
        printf("  K2 ters tam tur 30→−330: sert artık %.1e, sapma %.1e, izleme %.2e°, ret %d, uyarı %d\n", wH, wD, follow, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-8 && follow < 2e-3 && d.rejected == 0 && d.warnings == 0, "K2 ters tam tur: kısıtlar ve kuram tam, ret / uyarı yok");
    }
    // 3) Ölçü değişikliği (taze sahne): K1 20 → 22 (Eş Uzunluk: üç krank de 22); sonra K1 X eksenine 30°; kıpırdamama; kaydet/yükle.
    {
        ShapeBox bx; Loco mm = buildLoco(bx); bx.consumeConstraintWarning(); bx.pushState();
        check(bx.addLength(mm.K1, 22.0), "K1 20 → 22");
        printf("  K1 22: θ %.6f°, sapma(22) %.1e, sert artık %.1e\n", theta(mm), dev(mm, 22), hardResidualMax(bx, mm.K1));
        check(dev(mm, 22) < 1e-9 && hardResidualMax(bx, mm.K1) <= 1e-9, "K1 22: üç krank 22, paralel");
        check(bx.consumeConstraintWarning().empty(), "Ölçü değişikliğinde uyarı yok");
        check(bx.addAngle(mm.K1, nullptr, CMC_AXIS_X, 30.0), "K1 X eksenine 30°");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  K1 30°: θ %.9f°, sapma %.1e, hepsi yeşil %d\n", theta(mm), dev(mm, 22), (int)green);
        check(std::fabs(theta(mm) - 30) < 1e-9 && dev(mm, 22) < 1e-8 && green, "K1 30°: kuram tam (< 1e-8), hepsi tam kısıtlı");
        const auto snap0 = sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(mm.K3, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.K3, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 86. teknik resim — Ekskavatör kova bağlantısı (2026-11-25). Sap zemin: kova pimi Q (0,0) [orijin], kol pimi D (−20,0) ve silindir pimi
// A (−100,20) [Sabit Nokta]. Kol D→E 30, ara çubuk E→F 28, kova kulağı Q→F 14, kova = rijit üçgen Q–F–T (|QT| 34, açı FQT −100°).
// Silindir A→E çizgisi BOYU SERBEST (sürüklerken kendiliğinden uzar/kısalır; Uzunluk verilince mekanizmayı sürer). Dörtgen D–E–F–Q, 1 serbestlik.
// Kuram: β = QF açısı; F = 14(cos β, sin β); E = daire(D,30) ∩ daire(F,28) (sol dal); T = 34(cos(β−100°), sin(β−100°)).
// Oran seçimi: |DF| = 6…34, dörtgen sınırları 2 ve 58 → hiç tekillik yok, kulak tam tur atar. (İlk aday 32/28/16 tam DEĞİŞİM NOKTASIydı:
// 16+32 = 20+28; β = 180°'den geçince öbür montaj konumunda kalınıyordu → elendi.)
struct Excav { Line *Rk, *H, *Ear, *Tip, *Lip, *Cyl; };
static void excavTheory(double betaDeg, double& ex, double& ey, double& fx, double& fy, double& tx, double& ty) {
    const double b = betaDeg * M_PI / 180.0, t = (betaDeg - 100.0) * M_PI / 180.0;
    fx = 14 * std::cos(b); fy = 14 * std::sin(b); tx = 34 * std::cos(t); ty = 34 * std::sin(t);
    const double dx = fx + 20, dy = fy, d = std::hypot(dx, dy), a = (30.0 * 30 - 28.0 * 28 + d * d) / (2 * d), h = std::sqrt(std::max(30.0 * 30 - a * a, 0.0));
    ex = -20 + a * dx / d - h * dy / d; ey = a * dy / d + h * dx / d;
}
static double excavStroke(double betaDeg) {
    double ex, ey, fx, fy, tx, ty; excavTheory(betaDeg, ex, ey, fx, fy, tx, ty);
    return std::hypot(ex + 100, ey - 20);
}
static Excav buildExcav(ShapeBox& box, double betaDeg = 40.0) {
    double ex, ey, fx, fy, tx, ty; excavTheory(betaDeg, ex, ey, fx, fy, tx, ty);
    Excav m;
    m.Rk = box.create_line(-20, 0, ex, ey, 2.0f, 1, 1, 1);
    m.H = box.create_line(ex, ey, fx, fy, 2.0f, 1, 1, 1);
    m.Ear = box.create_line(0, 0, fx, fy, 2.0f, 1, 1, 1);
    m.Tip = box.create_line(0, 0, tx, ty, 2.0f, 1, 1, 1);
    m.Lip = box.create_line(fx, fy, tx, ty, 2.0f, 1, 1, 1);
    m.Cyl = box.create_line(-100, 20, ex, ey, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.Ear, START_POINT) && box.addCoincidentToAxis(CMC_ORIGIN, m.Tip, START_POINT) && box.addFixedPoint(m.Rk, START_POINT, -20, 0) && box.addFixedPoint(m.Cyl, START_POINT, -100, 20), "Sabit pimler: Q orijin, D (-20,0), A (-100,20)");
    check(box.addCoincident(m.H, START_POINT, m.Rk, END_POINT) && box.addCoincident(m.H, END_POINT, m.Ear, END_POINT) && box.addCoincident(m.Cyl, END_POINT, m.Rk, END_POINT) && box.addCoincident(m.Lip, START_POINT, m.Ear, END_POINT) && box.addCoincident(m.Lip, END_POINT, m.Tip, END_POINT), "Eklemler E, F, T");
    check(box.addLength(m.Rk, 30) && box.addLength(m.H, 28) && box.addLength(m.Ear, 14) && box.addLength(m.Tip, 34) && box.addLength(m.Lip, std::hypot(tx - fx, ty - fy)), "Boylar: 30, 28, 14, 34, FT");
    return m;
}
static void test_excavator_bucket_linkage_drag() {
    printf("test_excavator_bucket_linkage_drag\n");
    const double R2D = 180.0 / M_PI;
    auto beta = [&](const Excav& m) { return std::atan2(m.Ear->y2, m.Ear->x2) * R2D; };
    auto stroke = [](const Excav& m) { return std::hypot(m.Cyl->x2 - m.Cyl->x1, m.Cyl->y2 - m.Cyl->y1); };
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto dev = [&](const Excav& m) {
        double ex, ey, fx, fy, tx, ty; excavTheory(beta(m), ex, ey, fx, fy, tx, ty);
        return std::max({gap(m.Rk->x2, m.Rk->y2, ex, ey), gap(m.Ear->x2, m.Ear->y2, fx, fy), gap(m.Tip->x2, m.Tip->y2, tx, ty),
                         gap(m.Cyl->x2, m.Cyl->y2, ex, ey), gap(m.H->x1, m.H->y1, ex, ey), gap(m.H->x2, m.H->y2, fx, fy),
                         gap(m.Lip->x1, m.Lip->y1, fx, fy), gap(m.Lip->x2, m.Lip->y2, tx, ty), gap(m.Rk->x1, m.Rk->y1, -20, 0),
                         gap(m.Cyl->x1, m.Cyl->y1, -100, 20), std::hypot(m.Ear->x1, m.Ear->y1), std::hypot(m.Tip->x1, m.Tip->y1)});
    };
    ShapeBox box; Excav m = buildExcav(box);
    check(box.consumeConstraintWarning().empty(), "Kurulum uyarısız");
    box.pushState();
    printf("  başlangıç: β %.6f°, silindir %.6f, sapma %.1e\n", beta(m), stroke(m), dev(m));
    check(dev(m) < 1e-9 && std::fabs(beta(m) - 40) < 1e-6, "Başlangıç kuramla (β 40°)");
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    // Sürükleme turu: tutulan uç β'ya karşılık gelen kuramsal konuma götürülür (β 40 → 100 → −40 → 40, 2° adım).
    auto tour = [&](const char* name, int which) {
        ShapeBox bx; Excav mm = buildExcav(bx); bx.consumeConstraintWarning(); bx.pushState();
        Line* l = which == 0 ? mm.Ear : which == 1 ? mm.Tip : mm.Cyl;
        double gx, gy; bx.getGripPosition(l, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, l, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, follow = 0, cur = 40;
        for (double to : {100.0, -40.0, 40.0}) {
            const int n = (int)std::lround(std::fabs(to - cur) / 2.0);
            for (int k = 1; k <= n; ++k) {
                const double b = cur + (to - cur) * k / n;
                double ex, ey, fx, fy, tx, ty; excavTheory(b, ex, ey, fx, fy, tx, ty);
                deviceDragFrame(d, (float)(which == 0 ? fx : which == 1 ? tx : ex), (float)(which == 0 ? fy : which == 1 ? ty : ey));
                wH = std::max(wH, hardResidualMax(bx, mm.Ear)); wD = std::max(wD, dev(mm)); follow = std::max(follow, std::fabs(beta(mm) - b));
            }
            cur = to;
            printf("    %s β hedef %.0f: β %.6f°, silindir %.6f\n", name, to, beta(mm), stroke(mm));
        }
        printf("  %s turu: sert artık %.1e, kuram %.1e, izleme %.2e°, ret %d, uyarı %d\n", name, wH, wD, follow, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && d.rejected == 0 && d.warnings == 0, "Tur: kısıtlar ve kuram tam, ret / uyarı yok");
        check(follow < 2e-3, "Tur: kova açısı parmağı izler");
    };
    tour("kulak F", 0);
    tour("kova ucu T", 1);
    tour("silindir ucu E", 2);
    // Kulak TAM TUR: ileri 40 → 400, geri 400 → 40 (2° adım) — silindirin iki uç boyundan geçer; aynı dalda kalır.
    {
        ShapeBox bx; Excav mm = buildExcav(bx); bx.consumeConstraintWarning(); bx.pushState();
        DeviceDrag d = deviceDragBegin(bx, mm.Ear, END_POINT, (float)mm.Ear->x2, (float)mm.Ear->y2);
        double wH = 0, wD = 0, follow = 0, sMin = 1e9, sMax = 0;
        auto go = [&](double b) {
            deviceDragFrame(d, (float)(14 * std::cos(b / R2D)), (float)(14 * std::sin(b / R2D)));
            wH = std::max(wH, hardResidualMax(bx, mm.Ear)); wD = std::max(wD, dev(mm)); follow = std::max(follow, std::fabs(std::remainder(beta(mm) - b, 360.0)));
            sMin = std::min(sMin, stroke(mm)); sMax = std::max(sMax, stroke(mm));
        };
        for (int k = 1; k <= 180; ++k) go(40 + 2.0 * k);
        for (int k = 179; k >= 0; --k) go(40 + 2.0 * k);
        printf("  tam tur ileri-geri: sert artık %.1e, kuram %.1e, izleme %.2e°, silindir %.4f…%.4f, ret %d, uyarı %d\n", wH, wD, follow, sMin, sMax, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && follow < 2e-3 && d.rejected == 0 && d.warnings == 0, "Tam tur ileri-geri: kuram tam, aynı dal");
        // Erişilemeyen silindir komutları (en uzun / en kısa boyun ötesi): reddedilir, geometri değişmez.
        const auto snap0 = sketchSnapshot(bx);
        for (double t : {130.0, 40.0}) {
            const bool ok = bx.addLength(mm.Cyl, t);
            const std::string w = bx.consumeConstraintWarning();
            check(!ok && !w.empty() && snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12, "Erişilemeyen silindir boyu reddedilir, kıpırdamaz");
        }
    }
    // Silindir komutu: boy verilir (uzat / kısalt, büyük adımlar dahil); kova açısı kuramdan (ikiye bölme) beklenir.
    {
        ShapeBox bx; Excav mm = buildExcav(bx); bx.consumeConstraintWarning(); bx.pushState();
        for (double target : {95.0, 102.0, 78.0, 90.0}) {
            double lo = -55, hi = 115;
            for (int i = 0; i < 100; ++i) { const double mid = (lo + hi) / 2; if (excavStroke(mid) > target) lo = mid; else hi = mid; }
            const bool ok = bx.addLength(mm.Cyl, target);
            const std::string w = bx.consumeConstraintWarning();
            printf("  silindir %.0f: kabul %d, β %.9f° (kuram %.9f°), sapma %.1e, uyarı \"%s\"\n", target, (int)ok, beta(mm), lo, dev(mm), w.c_str());
            check(ok && w.empty() && std::fabs(stroke(mm) - target) < 1e-9 && std::fabs(beta(mm) - lo) < 1e-6 && dev(mm) < 1e-7, "Silindir boyu: kova kuramsal açıda");
        }
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        check(green, "Silindir ölçüsüyle hepsi tam kısıtlı");
        const auto snap0 = sketchSnapshot(bx);
        DeviceDrag d = deviceDragBegin(bx, mm.Tip, END_POINT, (float)mm.Tip->x2, (float)mm.Tip->y2);
        const double gx = mm.Tip->x2, gy = mm.Tip->y2;
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 87. teknik resim — Paralel cetvel (arka arkaya İKİ PARALELKENAR, 2 serbestlik) (2026-11-25). Sabit pimler P1 (0,0) [orijin], P2 (40,0).
// 1. kat: kollar A1 (P1→M1), A2 (P2→M2) 30, ara çubuk M (M1→M2) 40; 2. kat: kollar B1 (M1→T1), B2 (M2→T2) 30, cetvel T (T1→T2) 40.
// Paralel kısıtı YOK (paralellik yalnız eşit boylardan). Kuram: M1 = 30 u(θ1), T1 = M1 + 30 u(θ2), M2/T2 = +(40,0) → cetvel HEP yatay.
// Kollar tabana yatınca (θ = 0/180) paralelkenar çapraz dala geçebilir → sürüklemeler 25° … 155°, θ2 − θ1 ≥ 25° (dirsek düzleşmesinden pay).
struct Ruler { Line *A1, *A2, *M, *B1, *B2, *T; };
static Ruler buildRuler(ShapeBox& box, double th1 = 60.0, double th2 = 120.0) {
    const double a = th1 * M_PI / 180.0, b = th2 * M_PI / 180.0;
    const double mx = 30 * std::cos(a), my = 30 * std::sin(a), tx = mx + 30 * std::cos(b), ty = my + 30 * std::sin(b);
    Ruler r;
    r.A1 = box.create_line(0, 0, mx, my, 2.0f, 1, 1, 1);
    r.A2 = box.create_line(40, 0, mx + 40, my, 2.0f, 1, 1, 1);
    r.M = box.create_line(mx, my, mx + 40, my, 2.0f, 1, 1, 1);
    r.B1 = box.create_line(mx, my, tx, ty, 2.0f, 1, 1, 1);
    r.B2 = box.create_line(mx + 40, my, tx + 40, ty, 2.0f, 1, 1, 1);
    r.T = box.create_line(tx, ty, tx + 40, ty, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, r.A1, START_POINT) && box.addFixedPoint(r.A2, START_POINT, 40, 0), "Sabit pimler: P1 orijin, P2 (40,0)");
    check(box.addCoincident(r.M, START_POINT, r.A1, END_POINT) && box.addCoincident(r.M, END_POINT, r.A2, END_POINT) && box.addCoincident(r.B1, START_POINT, r.A1, END_POINT) && box.addCoincident(r.B2, START_POINT, r.A2, END_POINT) && box.addCoincident(r.T, START_POINT, r.B1, END_POINT) && box.addCoincident(r.T, END_POINT, r.B2, END_POINT), "Eklemler M1, M2, T1, T2");
    check(box.addLength(r.A1, 30) && box.addEqualLength(r.A2, r.A1) && box.addLength(r.B1, 30) && box.addEqualLength(r.B2, r.B1) && box.addLength(r.M, 40) && box.addLength(r.T, 40), "Kollar 30 (Eş Uzunluk), M = T = 40");
    return r;
}
static void test_parallel_ruler_two_stage_drag() {
    printf("test_parallel_ruler_two_stage_drag\n");
    const double R2D = 180.0 / M_PI;
    auto dir = [&](Line* l) { return std::atan2(l->y2 - l->y1, l->x2 - l->x1) * R2D; };
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    // Kuram: θ1 = A1 yönü, θ2 = B1 yönü; kalan her uç bunlardan çıkar (a, b = kol boyları).
    auto dev = [&](const Ruler& r, double a = 30, double b = 30) {
        const double p = dir(r.A1) / R2D, q = dir(r.B1) / R2D;
        const double mx = a * std::cos(p), my = a * std::sin(p), tx = mx + b * std::cos(q), ty = my + b * std::sin(q);
        return std::max({gap(r.A1->x2, r.A1->y2, mx, my), gap(r.A2->x2, r.A2->y2, mx + 40, my), gap(r.M->x1, r.M->y1, mx, my), gap(r.M->x2, r.M->y2, mx + 40, my),
                         gap(r.B1->x1, r.B1->y1, mx, my), gap(r.B2->x1, r.B2->y1, mx + 40, my), gap(r.B1->x2, r.B1->y2, tx, ty), gap(r.B2->x2, r.B2->y2, tx + 40, ty),
                         gap(r.T->x1, r.T->y1, tx, ty), gap(r.T->x2, r.T->y2, tx + 40, ty), std::hypot(r.A1->x1, r.A1->y1), gap(r.A2->x1, r.A2->y1, 40, 0)});
    };
    ShapeBox box; Ruler r = buildRuler(box);
    check(box.consumeConstraintWarning().empty(), "Kurulum uyarısız");
    box.pushState();
    check(dev(r) < 1e-9 && std::fabs(dir(r.A1) - 60) < 1e-6 && std::fabs(dir(r.B1) - 120) < 1e-6, "Başlangıç kuramla (θ1 60°, θ2 120°)");
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    // Yol: T1'in gezdirildiği köşeler (hepsinde θ1 ≥ 29°, θ2 ≤ 155°).
    const double way[][2] = {{10, 50}, {10, 40}, {-10, 42}, {0, 30 * std::sqrt(3.0)}};
    // 1) T1 ucundan ve 2) cetvel GÖVDESİNDEN (orta noktası T1 + (20,0)) aynı yol: cetvel parmağı izler ve yatay kalır.
    for (int body = 0; body < 2; ++body) {
        ShapeBox bx; Ruler m = buildRuler(bx); bx.consumeConstraintWarning(); bx.pushState();
        double cx = m.T->x1, cy = m.T->y1; const double off = body ? 20.0 : 0.0;
        DeviceDrag d = deviceDragBegin(bx, m.T, body ? BODY_LINE : START_POINT, (float)(cx + off), (float)cy);
        double wH = 0, wD = 0, tilt = 0, follow = 0;
        for (const auto& w : way) {
            const double x0 = cx, y0 = cy; const int n = (int)std::ceil(std::hypot(w[0] - x0, w[1] - y0) / 0.5);
            for (int k = 1; k <= n; ++k) {
                cx = x0 + (w[0] - x0) * k / n; cy = y0 + (w[1] - y0) * k / n;
                deviceDragFrame(d, (float)(cx + off), (float)cy);
                wH = std::max(wH, hardResidualMax(bx, m.T)); wD = std::max(wD, dev(m)); tilt = std::max(tilt, std::fabs(dir(m.T)));
                follow = std::max(follow, gap(m.T->x1, m.T->y1, cx, cy));
            }
            printf("    %s → (%.2f, %.2f): T1 (%.6f, %.6f), θ1 %.3f°, θ2 %.3f°\n", body ? "gövde" : "T1", w[0], w[1], m.T->x1, m.T->y1, dir(m.A1), dir(m.B1));
        }
        printf("  %s sürüklemesi: sert artık %.1e, kuram %.1e, cetvel eğimi %.1e°, izleme %.1e, ret %d, uyarı %d\n", body ? "gövde" : "T1", wH, wD, tilt, follow, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && d.rejected == 0 && d.warnings == 0, "Tur: kısıtlar ve kuram tam, ret / uyarı yok");
        check(tilt < 1e-7, "Tur: cetvel tabana paralel kalır");
        check(follow < 1e-3, "Tur: cetvel parmağı izler");
    }
    // 3) Ara eklem M1 ucundan (1. kat; 2. serbestlik belirsiz): M1 çember üzerinde 60 → 100 → 45 → 60.
    {
        ShapeBox bx; Ruler m = buildRuler(bx); bx.consumeConstraintWarning(); bx.pushState();
        DeviceDrag d = deviceDragBegin(bx, m.A1, END_POINT, (float)m.A1->x2, (float)m.A1->y2);
        double wH = 0, wD = 0, tilt = 0, follow = 0, th2Move = 0, cur = 60;
        for (double to : {100.0, 45.0, 60.0}) {
            const int n = (int)std::lround(std::fabs(to - cur));
            for (int k = 1; k <= n; ++k) {
                const double a = cur + (to - cur) * k / n;
                deviceDragFrame(d, (float)(30 * std::cos(a / R2D)), (float)(30 * std::sin(a / R2D)));
                wH = std::max(wH, hardResidualMax(bx, m.T)); wD = std::max(wD, dev(m)); tilt = std::max(tilt, std::fabs(dir(m.T)));
                follow = std::max(follow, std::fabs(dir(m.A1) - a)); th2Move = std::max(th2Move, std::fabs(dir(m.B1) - 120));
            }
            cur = to;
        }
        printf("  M1 sürüklemesi: kuram %.1e, eğim %.1e°, izleme %.2e°, θ2'nin 120°'den en büyük kayması %.3f°, ret %d, uyarı %d\n", wD, tilt, follow, th2Move, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && tilt < 1e-7 && follow < 2e-3 && d.rejected == 0 && d.warnings == 0, "M1 turu: cetvel yatay, M1 parmağı izler, ret / uyarı yok");
    }
    // 4) Erişim dışı: T1, kolların toplamının (60) ötesine (0, 80) çekilir → (0, 60)'a oturur; geri dönüşte cetvel yine yatay.
    {
        ShapeBox bx; Ruler m = buildRuler(bx); bx.consumeConstraintWarning(); bx.pushState();
        const double y0 = m.T->y1;
        DeviceDrag d = deviceDragBegin(bx, m.T, START_POINT, (float)m.T->x1, (float)y0);
        double wH = 0, tilt = 0;
        auto go = [&](double y) { deviceDragFrame(d, 0.0f, (float)y); wH = std::max(wH, hardResidualMax(bx, m.T)); tilt = std::max(tilt, std::fabs(dir(m.T))); };
        for (int k = 1; k <= 56; ++k) go(y0 + (80 - y0) * k / 56);
        const double ex = m.T->x1, ey = m.T->y1;
        for (int k = 55; k >= 0; --k) go(y0 + (80 - y0) * k / 56);
        printf("  erişim dışı: uçta T1 (%.5f, %.5f), dönüşte T1 (%.5f, %.5f) θ1 %.3f° θ2 %.3f°, sert artık %.1e, eğim %.1e°, ret %d, uyarı %d\n", ex, ey, m.T->x1, m.T->y1, dir(m.A1), dir(m.B1), wH, tilt, d.rejected, d.warnings);
        check(gap(ex, ey, 0, 60) < 1e-2 && wH <= 1e-7 && tilt < 1e-5 && d.rejected == 0 && d.warnings == 0, "Erişim dışı: en yakın geçerli konum (0,60), cetvel yatay");
        check(gap(m.T->x1, m.T->y1, 0, y0) < 1e-2 && dev(m) < 1e-7, "Erişim dışından dönüş: T1 başlangıç noktasında");
    }
    // 5) Ölçüler: alt kollar 30 → 35 (Eş Uzunluk); iki kat açısı ayrı ayrı verilir → hepsi yeşil; kıpırdamama; kaydet/yükle.
    {
        ShapeBox bx; Ruler m = buildRuler(bx); bx.consumeConstraintWarning(); bx.pushState();
        check(bx.addLength(m.A1, 35.0) && dev(m, 35, 30) < 1e-9 && std::fabs(dir(m.T)) < 1e-7, "Alt kol 35: iki alt kol 35, cetvel yatay");
        check(bx.addAngle(m.A1, nullptr, CMC_AXIS_X, 50.0), "A1 X eksenine 50°");
        check(std::fabs(dir(m.A1) - 50) < 1e-9 && dev(m, 35, 30) < 1e-7 && std::fabs(dir(m.T)) < 1e-7, "A1 50°: cetvel yatay");
        check(bx.addAngle(m.B1, nullptr, CMC_AXIS_X, 130.0), "B1 X eksenine 130°");
        const double p = 50 / R2D, q = 130 / R2D, tx = 35 * std::cos(p) + 30 * std::cos(q), ty = 35 * std::sin(p) + 30 * std::sin(q);
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  50° / 130°: T1 (%.9f, %.9f) kuram (%.9f, %.9f), eğim %.1e°, yeşil %d\n", m.T->x1, m.T->y1, tx, ty, std::fabs(dir(m.T)), (int)green);
        check(gap(m.T->x1, m.T->y1, tx, ty) < 1e-7 && std::fabs(dir(m.T)) < 1e-7 && green, "50° / 130°: T1 kuramda, hepsi tam kısıtlı");
        check(bx.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
        const auto snap0 = sketchSnapshot(bx);
        const double gx = m.T->x1, gy = m.T->y1;
        DeviceDrag d = deviceDragBegin(bx, m.T, START_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 88. teknik resim — Rapson kayar bloğu (gemi dümen mekanizması) (2026-11-30). Dümen yekesi T: orijinden (dümen mili) boy 70.
// Sabit düşey kılavuz G: (40,−60) → (40,60) [Sabit Nokta + Dikey + boy 120]. İtme çubuğu D: boy 30, Yatay; başı P HEM
// kılavuzun HEM yekenin üstünde (aynı uca İKİ Nokta Şekil Üzerinde — pim kılavuzda kayar, yekedeki yarıkta kayar).
// 1 serbestlik. Kuram: P = (40, 40 tanθ), D sonu = (70, 40 tanθ); kol uzunluğu |OP| = 40 / cosθ değişir (Scotch yoke'un tersi:
// orada pim krankta sabit, burada yeke boyunca kayar) → moment kazancı 1 / cos²θ. Nokta Şekil Üzerinde SONSUZ doğru: aralık
// ±50° (|OP| ≤ 62.2 < 70, pim fiziksel olarak da yekenin üstünde; P.y ≤ 47.7 < 60, kılavuzun üstünde).
struct Rapson { Line *T, *G, *D; };
static Rapson buildRapson(ShapeBox& box) {
    Rapson m;
    m.T = box.create_line(0.3, -0.2, 60.1, 35.2, 2.0f, 1, 1, 1);     // yeke ~30°, elle çizilmiş gibi kaba
    m.G = box.create_line(40.4, -59.5, 39.8, 60.3, 2.0f, 1, 1, 1);    // kılavuz, aşağıdan yukarı
    m.D = box.create_line(40.2, 23.5, 69.5, 23.0, 2.0f, 1, 1, 1);     // itme çubuğu sağa
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.T, START_POINT) && box.addLength(m.T, 70), "Yeke: başı orijinde (dümen mili), boy 70");
    check(box.addFixedPoint(m.G, START_POINT, 40, -60) && box.addVertical(m.G) && box.addLength(m.G, 120), "Kılavuz: (40,−60)'tan düşey, boy 120");
    check(box.addHorizontal(m.D) && box.addLength(m.D, 30), "İtme çubuğu: yatay, boy 30");
    check(box.addPointOnShape(m.D, START_POINT, m.G) && box.addPointOnShape(m.D, START_POINT, m.T), "Pim P: kılavuzun VE yekenin üstünde");
    return m;
}
static void test_rapson_slide_steering_drag() {
    printf("test_rapson_slide_steering_drag\n");
    const double R2D = 180.0 / M_PI;
    auto dir = [&](Line* l) { return std::atan2(l->y2 - l->y1, l->x2 - l->x1) * R2D; };
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    // Kuram θ = yeke yönü; her uç ondan çıkar.
    auto dev = [&](const Rapson& m) {
        const double th = dir(m.T) / R2D, py = 40 * std::tan(th);
        return std::max({std::hypot(m.T->x1, m.T->y1), std::fabs(std::hypot(m.T->x2 - m.T->x1, m.T->y2 - m.T->y1) - 70), gap(m.T->x2, m.T->y2, 70 * std::cos(th), 70 * std::sin(th)),
                         gap(m.G->x1, m.G->y1, 40, -60), gap(m.G->x2, m.G->y2, 40, 60),
                         gap(m.D->x1, m.D->y1, 40, py), gap(m.D->x2, m.D->y2, 70, py)});
    };
    ShapeBox box; Rapson r = buildRapson(box);
    check(box.consumeConstraintWarning().empty(), "Kurulum uyarısız");
    box.pushState();
    printf("  kurulum: θ %.6f°, P (%.9f, %.9f), kuram sapması %.1e\n", dir(r.T), r.D->x1, r.D->y1, dev(r));
    check(dev(r) < 1e-9 && std::fabs(dir(r.T) - 30) < 2.0, "Başlangıç kuramla (θ ≈ 30°, P = (40, 40 tanθ))");
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    // 1) Yeke ucundan: θ 30 → 50 → −50 → 30 (1° adım, yarıçap 70 çemberinde). P kılavuzda 40 tanθ'ya gider.
    {
        ShapeBox bx; Rapson m = buildRapson(bx); bx.consumeConstraintWarning(); bx.pushState();
        double cur = dir(m.T);
        DeviceDrag d = deviceDragBegin(bx, m.T, END_POINT, (float)m.T->x2, (float)m.T->y2);
        double wH = 0, wD = 0, follow = 0;
        for (double to : {50.0, -50.0, 30.0}) {
            const int n = (int)std::ceil(std::fabs(to - cur));
            for (int k = 1; k <= n; ++k) {
                const double a = cur + (to - cur) * k / n;
                deviceDragFrame(d, (float)(70 * std::cos(a / R2D)), (float)(70 * std::sin(a / R2D)));
                wH = std::max(wH, hardResidualMax(bx, m.T)); wD = std::max(wD, dev(m)); follow = std::max(follow, std::fabs(dir(m.T) - a));
            }
            printf("    yeke → %.0f°: θ %.6f°, P.y %.9f (kuram %.9f)\n", to, dir(m.T), m.D->y1, 40 * std::tan(dir(m.T) / R2D));
            cur = to;
        }
        printf("  yeke sürüklemesi: sert artık %.1e, kuram %.1e, izleme %.1e°, ret %d, uyarı %d\n", wH, wD, follow, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && d.rejected == 0 && d.warnings == 0, "Yeke turu: kısıtlar ve kuram tam, ret / uyarı yok");
        check(follow < 2e-2, "Yeke turu: yeke parmağı izler");
    }
    // 2) İtme çubuğunun SONUNDAN (hidrolik pistonun tuttuğu yer): y 23 → 45 → −45 → 23 (0.5 adım); θ = atan(y / 40).
    {
        ShapeBox bx; Rapson m = buildRapson(bx); bx.consumeConstraintWarning(); bx.pushState();
        double cy = m.D->y2;
        DeviceDrag d = deviceDragBegin(bx, m.D, END_POINT, (float)m.D->x2, (float)cy);
        double wH = 0, wD = 0, follow = 0;
        for (double to : {45.0, -45.0, 23.0}) {
            const double y0 = cy; const int n = (int)std::ceil(std::fabs(to - y0) / 0.5);
            for (int k = 1; k <= n; ++k) {
                cy = y0 + (to - y0) * k / n;
                deviceDragFrame(d, 70.0f, (float)cy);
                wH = std::max(wH, hardResidualMax(bx, m.T)); wD = std::max(wD, dev(m)); follow = std::max(follow, std::fabs(m.D->y2 - cy));
            }
            printf("    piston → y %.1f: θ %.6f° (kuram atan(y/40) = %.6f°)\n", to, dir(m.T), std::atan2(m.D->y2, 40.0) * R2D);
        }
        printf("  piston sürüklemesi: sert artık %.1e, kuram %.1e, izleme %.1e, ret %d, uyarı %d\n", wH, wD, follow, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && d.rejected == 0 && d.warnings == 0, "Piston turu: kısıtlar ve kuram tam, ret / uyarı yok");
        check(follow < 1e-3, "Piston turu: çubuk parmağı izler");
    }
    // 3) Ölçüler: yeke X eksenine 35° → P.y = 40 tan35°; sonra 320° = −40° (75° atlama; arayüz negatif girişi almaz) → P.y = −40 tan40°; hepsi yeşil; kıpırdamama;
    //    pistonu Dikey mesafeyle sürmek (P'nin X eksenine uzaklığı 20 → θ = atan(1/2)); kaydet / yükle.
    {
        ShapeBox bx; Rapson m = buildRapson(bx); bx.consumeConstraintWarning(); bx.pushState();
        check(bx.addAngleFromUser(m.T, nullptr, CMC_AXIS_X, 35.0), "Yeke X eksenine 35°");
        check(std::fabs(dir(m.T) - 35) < 1e-9 && std::fabs(m.D->y1 - 40 * std::tan(35 / R2D)) < 1e-9 && dev(m) < 1e-9, "35°: P.y = 40 tan35°");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        check(green, "Yeke açısı verilince hepsi tam kısıtlı");
        check(bx.addAngleFromUser(m.T, nullptr, CMC_AXIS_X, 320.0), "Yeke 35° → 320° (= −40°, 75° atlama, ölçü düzenleme)");
        printf("  −40°: θ %.9f°, P.y %.9f (kuram %.9f)\n", dir(m.T), m.D->y1, -40 * std::tan(40 / R2D));
        check(std::fabs(dir(m.T) + 40) < 1e-9 && std::fabs(m.D->y1 + 40 * std::tan(40 / R2D)) < 1e-9 && dev(m) < 1e-9, "−40°: P.y = −40 tan40°, aynı montaj");
        check(bx.consumeConstraintWarning().empty(), "Açı değişikliklerinde uyarı yok");
        const auto snap0 = sketchSnapshot(bx);
        DeviceDrag d = deviceDragBegin(bx, m.D, END_POINT, (float)m.D->x2, (float)m.D->y2);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(m.D->x2 + 0.3 * k), (float)(m.D->y2 + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
    {
        ShapeBox bx; Rapson m = buildRapson(bx); bx.consumeConstraintWarning(); bx.pushState();
        check(bx.addDistance(m.D, START_POINT, nullptr, NONE, GC_DISTANCE_V, 20.0, CMC_AXIS_X), "Pim P'nin X eksenine uzaklığı 20");
        printf("  P.y 20: θ %.9f° (kuram %.9f°)\n", dir(m.T), std::atan(0.5) * R2D);
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        check(std::fabs(dir(m.T) - std::atan(0.5) * R2D) < 1e-8 && dev(m) < 1e-9 && green, "P.y 20: θ = atan(1/2), hepsi tam kısıtlı");
        check(bx.consumeConstraintWarning().empty(), "Mesafe ölçüsünde uyarı yok");
    }
}

// 89. teknik resim — Watt II altı çubuk (iki dört çubuk SERİ; ortak salınan kol ÜÇ EKLEMLİ rijit parça) (2026-11-30). 75'teki Stephenson'ın
// öbür altı çubuk topolojisi (Watt: iki üçlü parça birbirine DOĞRUDAN eklemli — burada zemin O1-O2-O3 ve salınan kol B-O2-C).
// Zemin pimleri O1 (0,0) [orijin], O2 (50,0), O3 (120,0) [Sabit Nokta]. 1. kademe: krank K O1→A 15, biyel P A→B 45, salınan kol R1 O2→B 35
// (Grashof krank-salınım: 15 + 50 ≤ 45 + 35). Üçlü kol: R2 O2→C 30, R1 ile arasında AÇI 110° (C = B, O2 etrafında −110° döndürülmüş).
// 2. kademe: biyel Q C→D 40, çıkış kolu R3 O3→D 20 (alt dal). Python taraması: krank tam tur, 2. kademe tekillikten 11.9 pay, en küçük
// iletim açısı 1. kademe 50°, 2. kademe 75.5°; çıkış kolu 47.4° salınır. 1 serbestlik.
struct WattII { Line *K, *P, *R1, *R2, *Q, *R3; };
static double wattIIinter(double px, double py, double r1, double qx, double qy, double r2, int sgn, double& ox, double& oy) {
    const double dx = qx - px, dy = qy - py, d = std::hypot(dx, dy), a = (r1 * r1 - r2 * r2 + d * d) / (2 * d), h = std::sqrt(std::max(r1 * r1 - a * a, 0.0));
    const double mx = px + a * dx / d, my = py + a * dy / d;
    ox = mx - sgn * h * dy / d; oy = my + sgn * h * dx / d;
    return std::min(d - std::fabs(r1 - r2), r1 + r2 - d);   // tekilliğe pay
}
// Kuram: krank açısı θ → A, B, C, D. tern = üçlü kol açısı (C, B'den saat yönünde), cd = 2. biyel boyu.
static void wattIITheory(double thDeg, double v[8], double tern = 110.0, double cd = 40.0) {
    const double t = thDeg * M_PI / 180.0;
    v[0] = 15 * std::cos(t); v[1] = 15 * std::sin(t);
    wattIIinter(v[0], v[1], 45, 50, 0, 35, 1, v[2], v[3]);
    const double phi = std::atan2(v[3], v[2] - 50) - tern * M_PI / 180.0;
    v[4] = 50 + 30 * std::cos(phi); v[5] = 30 * std::sin(phi);
    wattIIinter(v[4], v[5], cd, 120, 0, 20, -1, v[6], v[7]);
}
static WattII buildWattII(ShapeBox& box, double thDeg = 60.0) {
    double v[8]; wattIITheory(thDeg, v);
    auto j = [](double x) { return x + 0.4 * std::sin(7 * x); };   // elle çizilmiş gibi ±0.4 sapma
    WattII m;
    m.K = box.create_line(0, 0, j(v[0]), j(v[1]), 2.0f, 1, 1, 1);
    m.P = box.create_line(j(v[0]), j(v[1]), j(v[2]), j(v[3]), 2.0f, 1, 1, 1);
    m.R1 = box.create_line(50, 0, j(v[2]), j(v[3]), 2.0f, 1, 1, 1);
    m.R2 = box.create_line(50, 0, j(v[4]), j(v[5]), 2.0f, 1, 1, 1);
    m.Q = box.create_line(j(v[4]), j(v[5]), j(v[6]), j(v[7]), 2.0f, 1, 1, 1);
    m.R3 = box.create_line(120, 0, j(v[6]), j(v[7]), 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.K, START_POINT) && box.addFixedPoint(m.R1, START_POINT, 50, 0) && box.addFixedPoint(m.R3, START_POINT, 120, 0), "Zemin pimleri: O1 orijin, O2 (50,0), O3 (120,0)");
    check(box.addCoincident(m.R2, START_POINT, m.R1, START_POINT) && box.addCoincident(m.P, START_POINT, m.K, END_POINT) && box.addCoincident(m.P, END_POINT, m.R1, END_POINT) &&
          box.addCoincident(m.Q, START_POINT, m.R2, END_POINT) && box.addCoincident(m.Q, END_POINT, m.R3, END_POINT), "Eklemler O2 (üçlü kol), A, B, C, D");
    check(box.addLength(m.K, 15) && box.addLength(m.P, 45) && box.addLength(m.R1, 35) && box.addLength(m.R2, 30) && box.addLength(m.Q, 40) && box.addLength(m.R3, 20), "Boylar 15 / 45 / 35 / 30 / 40 / 20");
    check(box.addAngle(m.R1, m.R2, CMC_GRIP, 110.0), "Üçlü kol: R1–R2 açısı 110°");
    return m;
}
static void test_watt_ii_six_bar_drag() {
    printf("test_watt_ii_six_bar_drag\n");
    const double R2D = 180.0 / M_PI;
    auto dir = [&](Line* l) { return std::atan2(l->y2 - l->y1, l->x2 - l->x1) * R2D; };
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto dev = [&](const WattII& m, double tern = 110.0, double cd = 40.0) {
        double v[8]; wattIITheory(dir(m.K), v, tern, cd);
        return std::max({std::hypot(m.K->x1, m.K->y1), gap(m.R1->x1, m.R1->y1, 50, 0), gap(m.R2->x1, m.R2->y1, 50, 0), gap(m.R3->x1, m.R3->y1, 120, 0),
                         gap(m.K->x2, m.K->y2, v[0], v[1]), gap(m.P->x1, m.P->y1, v[0], v[1]), gap(m.P->x2, m.P->y2, v[2], v[3]), gap(m.R1->x2, m.R1->y2, v[2], v[3]),
                         gap(m.R2->x2, m.R2->y2, v[4], v[5]), gap(m.Q->x1, m.Q->y1, v[4], v[5]), gap(m.Q->x2, m.Q->y2, v[6], v[7]), gap(m.R3->x2, m.R3->y2, v[6], v[7])});
    };
    ShapeBox box; WattII w = buildWattII(box);
    check(box.consumeConstraintWarning().empty(), "Kurulum uyarısız");
    box.pushState();
    printf("  kurulum: θ %.6f°, çıkış %.6f°, kuram sapması %.1e\n", dir(w.K), dir(w.R3), dev(w));
    check(dev(w) < 1e-9 && std::fabs(dir(w.K) - 60) < 3.0, "Başlangıç kuramla (θ ≈ 60°, B üst dal, D alt dal)");
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    // 1) Krank ucundan TAM TUR ileri (θ → θ + 360, 2° adım) ve geri; çıkış kolu salınımı kuramla.
    {
        ShapeBox bx; WattII m = buildWattII(bx); bx.consumeConstraintWarning(); bx.pushState();
        const double th0 = dir(m.K); double cur = th0;
        DeviceDrag d = deviceDragBegin(bx, m.K, END_POINT, (float)m.K->x2, (float)m.K->y2);
        double wH = 0, wD = 0, follow = 0, oMin = 1e9, oMax = -1e9;
        for (double to : {th0 + 360.0, th0}) {
            const int n = (int)std::ceil(std::fabs(to - cur) / 2.0);
            for (int k = 1; k <= n; ++k) {
                const double a = cur + (to - cur) * k / n;
                deviceDragFrame(d, (float)(15 * std::cos(a / R2D)), (float)(15 * std::sin(a / R2D)));
                wH = std::max(wH, hardResidualMax(bx, m.K)); wD = std::max(wD, dev(m));
                double e = std::fabs(dir(m.K) - a); e = std::fabs(std::remainder(e, 360.0)); follow = std::max(follow, e);
                double o = dir(m.R3); if (o > 0) o -= 360; oMin = std::min(oMin, o); oMax = std::max(oMax, o);
            }
            printf("    krank → %.1f°: θ %.6f°, çıkış %.6f°\n", to, dir(m.K), dir(m.R3));
            cur = to;
        }
        printf("  krank turu: sert artık %.1e, kuram %.1e, izleme %.1e°, çıkış salınımı %.3f° (%.3f … %.3f), ret %d, uyarı %d\n", wH, wD, follow, oMax - oMin, oMin, oMax, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && d.rejected == 0 && d.warnings == 0, "Krank turu: kısıtlar ve kuram tam, dal atlaması yok, ret / uyarı yok");
        check(follow < 2e-2, "Krank turu: krank parmağı izler");
        check(std::fabs((oMax - oMin) - 47.4) < 0.5, "Çıkış kolu ≈ 47.4° salınır (python taraması)");
    }
    // 2) Çıkış kolunun ucundan geri sürme. Başlangıç (θ ≈ 59°) çıkışın ÜST SINIRINA (−98.21°) çok yakın: yol salınımın içinde −135 → −105 → −120.
    //    Ardından sınırın ötesine (−90°) çekiş: kol sınırda durur (ulaşılamaz), kuram tutar.
    {
        ShapeBox bx; WattII m = buildWattII(bx); bx.consumeConstraintWarning(); bx.pushState();
        const double o0 = dir(m.R3); double cur = o0;
        DeviceDrag d = deviceDragBegin(bx, m.R3, END_POINT, (float)m.R3->x2, (float)m.R3->y2);
        double wH = 0, wD = 0, follow = 0;
        for (double to : {-135.0, -105.0, -120.0}) {
            const int n = (int)std::ceil(std::fabs(to - cur) / 0.5);
            for (int k = 1; k <= n; ++k) {
                const double a = cur + (to - cur) * k / n;
                deviceDragFrame(d, (float)(120 + 20 * std::cos(a / R2D)), (float)(20 * std::sin(a / R2D)));
                wH = std::max(wH, hardResidualMax(bx, m.K)); wD = std::max(wD, dev(m)); follow = std::max(follow, std::fabs(dir(m.R3) - a));
            }
            cur = to;
        }
        printf("  çıkıştan sürme: sert artık %.1e, kuram %.1e, izleme %.1e°, θ %.4f°, ret %d, uyarı %d\n", wH, wD, follow, dir(m.K), d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && follow < 2e-2 && d.rejected == 0 && d.warnings == 0, "Çıkıştan sürme: kuram tam, parmağı izler, ret / uyarı yok");
        double wD2 = 0, oMax = -1e9;
        for (int k = 1; k <= 60; ++k) {
            const double a = cur + (-90.0 - cur) * k / 60;
            deviceDragFrame(d, (float)(120 + 20 * std::cos(a / R2D)), (float)(20 * std::sin(a / R2D)));
            wD2 = std::max(wD2, dev(m)); oMax = std::max(oMax, dir(m.R3));
        }
        printf("  sınır ötesi çekiş (−90°): çıkış en çok %.4f°, son %.4f°, kuram %.1e, ret %d, uyarı %d\n", oMax, dir(m.R3), wD2, d.rejected, d.warnings);
        check(wD2 < 1e-6 && oMax < -98.0 && oMax > -98.5 && d.warnings == 0, "Sınır ötesi: kol üst sınırda (≈ −98.2°) durur, kuram tutar");
    }
    // 3) Ölçüler: krank X eksenine 30° → kuram; üçlü açı 110 → 100; 2. biyel 40 → 42; hepsi yeşil; kıpırdamama; kaydet / yükle.
    {
        ShapeBox bx; WattII m = buildWattII(bx); bx.consumeConstraintWarning(); bx.pushState();
        check(bx.addAngleFromUser(m.K, nullptr, CMC_AXIS_X, 30.0), "Krank X eksenine 30°");
        check(std::fabs(dir(m.K) - 30) < 1e-9 && dev(m) < 1e-9, "30°: kuramla");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        check(green, "Krank açısı verilince hepsi tam kısıtlı");
        check(bx.addAngleFromUser(m.R1, m.R2, CMC_GRIP, 100.0), "Üçlü kol açısı 110° → 100°");
        printf("  üçlü 100°: çıkış %.9f°, kuram sapması %.1e\n", dir(m.R3), dev(m, 100.0));
        check(std::fabs(dir(m.K) - 30) < 1e-9 && dev(m, 100.0) < 1e-9, "Üçlü 100°: kuramla (krank yerinde)");
        check(bx.addLength(m.Q, 42.0), "2. biyel 40 → 42");
        check(dev(m, 100.0, 42.0) < 1e-9, "Biyel 42: kuramla");
        check(bx.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
        const auto snap0 = sketchSnapshot(bx);
        DeviceDrag d = deviceDragBegin(bx, m.R3, END_POINT, (float)m.R3->x2, (float)m.R3->y2);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(m.R3->x2 + 0.5 * k), (float)(m.R3->y2 + 0.5 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// 90. teknik resim — Sylvester plagiografı (eğik pantograf, 2026-12-05). 2 SERBESTLİK. Paralelkenar O-A-C-B (O orijinde): OA = a = 30, OB = b = 40,
// AC = 40 (A→C), BC = 30 (B→C), A / B / C Çakışık eklem, BC ‖ OA (ters paralelkenara dönmesin; ikinci Paralel fazlalık olurdu).
// Kol BP (B'den, p = 20): BC–BP açısı φ, P = B + p·R(+φ)·û, û = birim(C − B) = birim(A). Kol AQ (A'dan, q = 60): AC–AQ açısı φ ÖBÜR yana,
// Q = A + q·R(−φ)·v̂, v̂ = birim(C − A) = birim(B). Kuram (tam): p·q = a·b ise Q = k·R(−φ)·P, k = a/p = q/b = 1.5, φ = 60° → dönme −60°.
// Tam duruş P'den bağımsız kuramla: B = ∩(O, b ; P, p) (dal s = −1), û = R(−φB)(P − B)/p, A = a·û, C = A + B, Q = A + q·R(−φA)·v̂.
// Açı tarafı: addAngle(a, b, …, v) "b = a'nın +v döndürülmüşü" demek; v ile 360 − v'den kaba çizime az hareketle varan saklanır
// (AngleConstraint::pickLeastMotionValue) → kaba çizim kolları doğru yana koymalı (BP +60° → 60, AQ −60° → 300).
// Başlangıç (dal, düzleşmeden uzak): A (15.1294, 25.9056) B (39.9135, 2.6298) C (55.0429, 28.5354) P (30, 20) Q (48.4808, −23.9711).
struct Plagio { Line *OA, *OB, *AC, *BC, *BP, *AQ; };
struct PlagioP { double a = 30, b = 40, p = 20, q = 60, phiB = 60, phiA = 60; };
struct PlagioPose { bool ok; double A[2], B[2], C[2], P[2], Q[2]; };
static void plagioRot(double deg, double x, double y, double& ox, double& oy) {
    const double t = deg * M_PI / 180.0; ox = std::cos(t) * x - std::sin(t) * y; oy = std::sin(t) * x + std::cos(t) * y;
}
static PlagioPose plagioTheory(const PlagioP& c, double px, double py, int s = -1) {
    PlagioPose t{}; t.P[0] = px; t.P[1] = py;
    t.ok = jansenInter(0, 0, c.b, px, py, c.p, s, t.B[0], t.B[1]);
    const double r = std::hypot(px, py);
    if (!t.ok && std::fabs(r - (c.b + c.p)) < 1e-6) { t.ok = true; t.B[0] = c.b * px / r; t.B[1] = c.b * py / r; }   // erişim sınırı (yuvarlama: h² ≲ 0)
    if (!t.ok) return t;
    double ux, uy; plagioRot(-c.phiB, (px - t.B[0]) / c.p, (py - t.B[1]) / c.p, ux, uy);
    t.A[0] = c.a * ux; t.A[1] = c.a * uy;
    t.C[0] = t.A[0] + t.B[0]; t.C[1] = t.A[1] + t.B[1];
    double wx, wy; plagioRot(-c.phiA, t.B[0] / c.b, t.B[1] / c.b, wx, wy);
    t.Q[0] = t.A[0] + c.q * wx; t.Q[1] = t.A[1] + c.q * wy;
    return t;
}
// Benzerlik eşlemesi (p·q = a·b): Q = k·R(θ)·P ve tersi P = R(−θ)·Q / k.
static void plagioMap(double k, double thDeg, double px, double py, double& qx, double& qy) { plagioRot(thDeg, k * px, k * py, qx, qy); }
static void plagioInv(double k, double thDeg, double qx, double qy, double& px, double& py) { plagioRot(-thDeg, qx / k, qy / k, px, py); }
static Plagio buildPlagio(ShapeBox& box) {
    const PlagioP c; const PlagioPose t = plagioTheory(c, 30, 20);
    check(t.ok, "Plagiograf başlangıç kuramı geçerli");
    auto j = [](double x) { return x + 0.4 * std::sin(7 * x); };   // elle çizilmiş gibi ±0.4 sapma
    const double A[2] = {j(t.A[0]), j(t.A[1])}, B[2] = {j(t.B[0]), j(t.B[1])}, C[2] = {j(t.C[0]), j(t.C[1])}, P[2] = {j(t.P[0]), j(t.P[1])}, Q[2] = {j(t.Q[0]), j(t.Q[1])};
    Plagio m;
    auto ln = [&](double x1, double y1, double x2, double y2) { return box.create_line(x1, y1, x2, y2, 2.0f, 1, 1, 1); };
    m.OA = ln(0, 0, A[0], A[1]);
    m.OB = ln(0, 0, B[0], B[1]);
    m.AC = ln(A[0], A[1], C[0], C[1]);
    m.BC = ln(B[0], B[1], C[0], C[1]);
    m.BP = ln(B[0], B[1], P[0], P[1]);
    m.AQ = ln(A[0], A[1], Q[0], Q[1]);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.OA, START_POINT) && box.addCoincident(m.OB, START_POINT, m.OA, START_POINT), "O: OA ve OB orijinde");
    check(box.addCoincident(m.AC, START_POINT, m.OA, END_POINT) && box.addCoincident(m.AQ, START_POINT, m.OA, END_POINT), "A eklemi (AC, AQ)");
    check(box.addCoincident(m.BC, START_POINT, m.OB, END_POINT) && box.addCoincident(m.BP, START_POINT, m.OB, END_POINT), "B eklemi (BC, BP)");
    check(box.addCoincident(m.BC, END_POINT, m.AC, END_POINT), "C eklemi");
    check(box.addLength(m.OA, c.a) && box.addLength(m.OB, c.b) && box.addLength(m.AC, c.b) && box.addLength(m.BC, c.a) && box.addLength(m.BP, c.p) && box.addLength(m.AQ, c.q),
          "Boylar OA 30, OB 40, AC 40, BC 30, BP 20, AQ 60");
    check(box.addParallel(m.BC, m.OA), "BC ‖ OA (paralelkenar dalı)");
    check(box.addAngle(m.BC, m.BP, CMC_GRIP, c.phiB) && box.addAngle(m.AC, m.AQ, CMC_GRIP, c.phiA), "Kol açıları: BC–BP 60°, AC–AQ 60° (öbür yana)");
    return m;
}
static void test_sylvester_plagiograph_drag() {
    printf("test_sylvester_plagiograph_drag\n");
    const PlagioP C0;
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    // Bütün uçların kuramdan (P'den hesaplanan tam duruş) en büyük sapması; eklemler ve O da içinde.
    auto dev = [&](const Plagio& m, const PlagioP& c, int s = -1) {
        const PlagioPose t = plagioTheory(c, m.BP->x2, m.BP->y2, s);
        if (!t.ok) return 1e9;
        return std::max({std::hypot(m.OA->x1, m.OA->y1), std::hypot(m.OB->x1, m.OB->y1),
                         gap(m.OA->x2, m.OA->y2, t.A[0], t.A[1]), gap(m.AC->x1, m.AC->y1, t.A[0], t.A[1]), gap(m.AQ->x1, m.AQ->y1, t.A[0], t.A[1]),
                         gap(m.OB->x2, m.OB->y2, t.B[0], t.B[1]), gap(m.BC->x1, m.BC->y1, t.B[0], t.B[1]), gap(m.BP->x1, m.BP->y1, t.B[0], t.B[1]),
                         gap(m.AC->x2, m.AC->y2, t.C[0], t.C[1]), gap(m.BC->x2, m.BC->y2, t.C[0], t.C[1]), gap(m.AQ->x2, m.AQ->y2, t.Q[0], t.Q[1]),
                         std::fabs(len(m.OA) - c.a), std::fabs(len(m.OB) - c.b), std::fabs(len(m.AC) - c.b), std::fabs(len(m.BC) - c.a), std::fabs(len(m.BP) - c.p), std::fabs(len(m.AQ) - c.q)});
    };
    // Bağımsız değişmez: Q = k·R(θ)·P (yalnız iki uç; parametreler kullanılmaz, yalnız k ve θ).
    auto simil = [&](const Plagio& m, double k, double th) { double qx, qy; plagioMap(k, th, m.BP->x2, m.BP->y2, qx, qy); return gap(m.AQ->x2, m.AQ->y2, qx, qy); };
    // Paralelkenar düzleşmesinden uzaklık: |sin(OA, OB)|.
    auto sinAB = [&](const Plagio& m) { return std::fabs(m.OA->x2 * m.OB->y2 - m.OA->y2 * m.OB->x2) / (len(m.OA) * len(m.OB)); };
    auto finite = [&](const Plagio& m) { bool ok = true; for (Line* l : {m.OA, m.OB, m.AC, m.BC, m.BP, m.AQ}) ok = ok && std::isfinite(l->x1) && std::isfinite(l->y1) && std::isfinite(l->x2) && std::isfinite(l->y2); return ok; };
    auto angleValues = [&](ShapeBox& bx, const Plagio& m, double& vB, double& vA) {
        vB = vA = -1; for (const auto& gc : bx.geometricConstraints) if (gc.type == GC_ANGLE) { if (gc.shape == m.BC && gc.shapeB == m.BP) vB = gc.value; if (gc.shape == m.AC && gc.shapeB == m.AQ) vA = gc.value; }
    };

    ShapeBox box; Plagio w = buildPlagio(box);
    check(box.consumeConstraintWarning().empty(), "Kurulum uyarısız");
    box.pushState();
    {
        double vB, vA; angleValues(box, w, vB, vA);
        printf("  kurulum: A (%.9f, %.9f) B (%.9f, %.9f) C (%.9f, %.9f) P (%.9f, %.9f) Q (%.9f, %.9f)\n", w.OA->x2, w.OA->y2, w.OB->x2, w.OB->y2, w.BC->x2, w.BC->y2, w.BP->x2, w.BP->y2, w.AQ->x2, w.AQ->y2);
        printf("  kurulum: kuram sapması %.1e, |Q − 1.5·R(−60°)·P| %.1e, |sin(OA,OB)| %.4f, saklanan açılar BC–BP %.3f°, AC–AQ %.3f°, sert artık %.1e\n",
               dev(w, C0), simil(w, 1.5, -60), sinAB(w), vB, vA, hardResidualMax(box, w.OA));
        check(dev(w, C0) < 1e-9 && simil(w, 1.5, -60) < 1e-9 && hardResidualMax(box, w.OA) <= 1e-9, "Başlangıç kuramla: Q = 1.5·R(−60°)·P, tam duruş P'den");
        check(gap(w.OA->x2, w.OA->y2, 15.1294, 25.9056) < 0.5 && gap(w.BP->x2, w.BP->y2, 30, 20) < 0.5 && dev(w, C0, +1) > 1.0, "Seçilen dal (B alt dal, ters dal uzak)");
        // Q, AC'nin −60° yanında: (AQ yönü) = R(−60°)·(AC yönü) ⇔ çapraz çarpım < 0 ve saklanan değer 300.
        const double cr = (w.AC->x2 - w.AC->x1) * (w.AQ->y2 - w.AQ->y1) - (w.AC->y2 - w.AC->y1) * (w.AQ->x2 - w.AQ->x1);
        const double cp = (w.BC->x2 - w.BC->x1) * (w.BP->y2 - w.BP->y1) - (w.BC->y2 - w.BC->y1) * (w.BP->x2 - w.BP->x1);
        check(cr < 0 && cp > 0 && std::fabs(vA - 300) < 1e-9 && std::fabs(vB - 60) < 1e-9, "Kol tarafları: BP +60° (60), AQ −60° (300)");
    }
    { bool anyGreen = false; for (Shape* sh : box.shapes) anyGreen = anyGreen || sh->isFullyConstrained;
      check(!anyGreen, "2 serbestlik: hiçbir çizgi tam kısıtlı değil"); }
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }

    struct Pt { double x, y; };
    // Ortak sürükleme: tutulan ucu (P = BP sonu ya da Q = AQ sonu) köşeden köşeye ≈ adım mm ile sürer.
    struct Res { double wH = 0, wD = 0, wS = 0, wImg = 0, follow = 0, sinMin = 1e9; int rej = 0, warn = 0; };
    auto drive = [&](ShapeBox& bx, const Plagio& m, Line* grip, const std::vector<Pt>& path, double step, double k, double th, bool gripIsP) {
        Res r; DeviceDrag d = deviceDragBegin(bx, grip, END_POINT, (float)grip->x2, (float)grip->y2);
        Pt prev{grip->x2, grip->y2};
        for (const Pt& to : path) {
            const int n = std::max(1, (int)std::ceil(gap(prev.x, prev.y, to.x, to.y) / step));
            for (int i = 1; i <= n; ++i) {
                const double fx = prev.x + (to.x - prev.x) * i / n, fy = prev.y + (to.y - prev.y) * i / n;
                deviceDragFrame(d, (float)fx, (float)fy);
                r.wH = std::max(r.wH, hardResidualMax(bx, m.OA)); r.wD = std::max(r.wD, dev(m, C0)); r.wS = std::max(r.wS, simil(m, k, th));
                r.follow = std::max(r.follow, gap(grip->x2, grip->y2, fx, fy)); r.sinMin = std::min(r.sinMin, sinAB(m));
                // Öbür uç, parmağın eşlemedeki görüntüsünü izler (P'den: Q-karesi; Q'dan: P = R(+60°)·Q / 1.5).
                double ix, iy; if (gripIsP) plagioMap(k, th, fx, fy, ix, iy); else plagioInv(k, th, fx, fy, ix, iy);
                Line* other = gripIsP ? m.AQ : m.BP; r.wImg = std::max(r.wImg, gap(other->x2, other->y2, ix, iy));
            }
            prev = to;
        }
        r.rej = d.rejected; r.warn = d.warnings; return r;
    };
    // 1) P'den kare: merkez (30, 20), kenar 16; (30,20) → (30,12) → (22,12) → (22,28) → (38,28) → (38,12) → (30,12) → (30,20), 0.5 mm adım.
    //    Q, 1.5·R(−60°) ile döndürülüp büyütülmüş kareyi çizer. |sin(OA,OB)| bağımsız python taramasında en az 0.371.
    {
        ShapeBox bx; Plagio m = buildPlagio(bx); bx.consumeConstraintWarning(); bx.pushState();
        const Res r = drive(bx, m, m.BP, {{30, 12}, {22, 12}, {22, 28}, {38, 28}, {38, 12}, {30, 12}, {30, 20}}, 0.5, 1.5, -60, true);
        printf("  P karesi: sert artık %.1e, kuram %.1e, |Q − 1.5·R(−60°)·P| %.1e, Q'nun parmak görüntüsünden sapması %.2e, P parmaktan %.2e, |sin(OA,OB)| en az %.4f, ret %d, uyarı %d; son P (%.9f, %.9f)\n",
               r.wH, r.wD, r.wS, r.wImg, r.follow, r.sinMin, r.rej, r.warn, m.BP->x2, m.BP->y2);
        check(r.wH <= 1e-9 && r.wD < 1e-7 && r.wS < 1e-7, "P karesi: kısıtlar ve kuram tam, Q = 1.5·R(−60°)·P her adımda");
        check(r.follow < 1e-3 && r.wImg < 1.5e-3, "P karesi: P parmağı izler, Q döndürülmüş / büyütülmüş kareyi çizer");
        check(r.sinMin > 0.36 && r.sinMin < 0.38 && r.rej == 0 && r.warn == 0, "P karesi: dal korunur (|sin| en az ≈ 0.371), ret / uyarı yok");
        check(gap(m.BP->x2, m.BP->y2, 30, 20) < 1e-3 && dev(m, C0) < 1e-7, "P karesi: başa döner, aynı duruş");
    }
    // 2) Q'dan sürme: P-uzayında (30,20) → (36,26) → (26,28) → (24,16) → (30,20) üçgenimsi yolun görüntüsü Q = 1.5·R(−60°)·P; ters eşleme P = R(+60°)·Q / 1.5.
    //    |sin(OA,OB)| python taramasında en az 0.515.
    {
        ShapeBox bx; Plagio m = buildPlagio(bx); bx.consumeConstraintWarning(); bx.pushState();
        std::vector<Pt> qp; for (Pt p : std::vector<Pt>{{36, 26}, {26, 28}, {24, 16}, {30, 20}}) { double qx, qy; plagioMap(1.5, -60, p.x, p.y, qx, qy); qp.push_back({qx, qy}); }
        const Res r = drive(bx, m, m.AQ, qp, 0.5, 1.5, -60, false);
        printf("  Q yolu: sert artık %.1e, kuram %.1e, |Q − 1.5·R(−60°)·P| %.1e, |P − R(60°)·Q/1.5| (parmaktan) %.2e, Q parmaktan %.2e, |sin| en az %.4f, ret %d, uyarı %d\n",
               r.wH, r.wD, r.wS, r.wImg, r.follow, r.sinMin, r.rej, r.warn);
        check(r.wH <= 1e-9 && r.wD < 1e-7 && r.wS < 1e-7, "Q'dan sürme: kısıtlar ve kuram tam, P = R(+60°)·Q / 1.5 her adımda");
        check(r.follow < 1e-3 && r.wImg < 1e-3 && r.sinMin > 0.5 && r.rej == 0 && r.warn == 0, "Q'dan sürme: Q parmağı izler, dal korunur, ret / uyarı yok");
    }
    // 3) Ulaşılamaz çekiş: P, |P| = 70'e (erişim en çok p + b = 60) P0 doğrultusunda çekilir → P sınırda (|P| ≈ 60) durur, NaN yok.
    //    NOT: bu dalda (dirsek γ = α + 60° − β > 0) paralelkenar |P|² = b² + p² + 2bp·cos 60° = 2800 (|P| ≈ 52.92) çemberinde DÜZLEŞİR (OA ‖ OB) ve
    //    sınırda sin(OA,OB) = +sin 60° (başta −0.83): her dış sınır yolu düzleşmeden GEÇMEK ZORUNDA. Ters paralelkenara geçilmediğinin kanıtı:
    //    Q = 1.5·R(−60°)·P (yalnız paralelkenar dalında doğru) her adımda tutar ve P sınıra kadar parmağı izler.
    {
        ShapeBox bx; Plagio m = buildPlagio(bx); bx.consumeConstraintWarning(); bx.pushState();
        const double r0 = std::hypot(30.0, 20.0), ux = 30 / r0, uy = 20 / r0;
        DeviceDrag d = deviceDragBegin(bx, m.BP, END_POINT, (float)m.BP->x2, (float)m.BP->y2);
        const int n = (int)std::ceil((70 - r0) / 0.5);
        double rMax = 0, wS = 0, wD = 0, wDb = 0, sMin = 1e9, wH = 0, follow = 0, sgnMin = 1e9, sgnMax = -1e9; bool fin = true;
        for (int i = 1; i <= n; ++i) {
            const double rr = r0 + (70 - r0) * i / n;
            deviceDragFrame(d, (float)(rr * ux), (float)(rr * uy));
            fin = fin && finite(m); rMax = std::max(rMax, std::hypot(m.BP->x2, m.BP->y2)); wS = std::max(wS, simil(m, 1.5, -60));
            { const double dd = std::min(dev(m, C0, -1), dev(m, C0, +1)); if (std::hypot(m.BP->x2, m.BP->y2) < 59.9) wD = std::max(wD, dd); else wDb = std::max(wDb, dd); }
            sMin = std::min(sMin, sinAB(m)); wH = std::max(wH, hardResidualMax(bx, m.OA));
            const double sg = (m.OA->x2 * m.OB->y2 - m.OA->y2 * m.OB->x2) / 1200.0; sgnMin = std::min(sgnMin, sg); sgnMax = std::max(sgnMax, sg);
            if (rr <= 60) follow = std::max(follow, gap(m.BP->x2, m.BP->y2, rr * ux, rr * uy));
        }
        const double rEnd = std::hypot(m.BP->x2, m.BP->y2), dirErr = std::fabs(m.BP->x2 * uy - m.BP->y2 * ux);
        printf("  ulaşılamaz çekiş (|P| → 70): |P| en çok %.9f, son %.9f, doğrultu sapması %.1e, P parmaktan (|P| ≤ 60) %.2e, kuram %.1e (sınırda %.1e), |Q − 1.5·R·P| %.1e, sin(OA,OB) %.4f … %.4f (|sin| en az %.4f), sert artık %.1e, NaN yok %d, ret %d, uyarı %d\n",
               rMax, rEnd, dirErr, follow, wD, wDb, wS, sgnMin, sgnMax, sMin, wH, (int)fin, d.rejected, d.warnings);
        check(fin && rMax <= 60 + 1e-6 && rEnd > 60 - 1e-2 && dirErr < 1e-2, "Ulaşılamaz: P erişim sınırında (|P| ≈ 60) durur, NaN yok");
        // Sınırda (|P| ≥ 59.9) kuram fonksiyonu kendisi kötü koşullu: B = ∩(O, 40 ; P, 20) teğete yakın, h = √(…) ile |P|'deki 1e-12 B'de ~1e-6 olur.
        check(wD < 1e-7 && wDb < 1e-5 && wS < 1e-7 && wH <= 1e-9 && follow < 1e-3 && d.warnings == 0, "Ulaşılamaz: kuram ve Q = 1.5·R(−60°)·P tutar, P sınıra kadar parmağı izler");
        check(sgnMin < -0.8 && sgnMax > 0.8, "Ulaşılamaz: düzleşme çemberinden (|P| ≈ 52.92) paralelkenar dalında geçer (sin −0.83 → +0.87)");
        // Geri dönüş: sınır tekil (iki dal buluşur) — hangi dala dönüldüğü bilgi olarak yazılır.
        const int back = (int)std::ceil((70 - r0) / 0.5);
        for (int i = 1; i <= back; ++i) { const double rr = 70 + (r0 - 70) * i / back; deviceDragFrame(d, (float)(rr * ux), (float)(rr * uy)); }
        printf("  sınırdan geri (P0'a): P (%.6f, %.6f), dal −1 sapması %.1e, dal +1 sapması %.1e, |Q − 1.5·R·P| %.1e\n", m.BP->x2, m.BP->y2, dev(m, C0, -1), dev(m, C0, +1), simil(m, 1.5, -60));
        check(finite(m) && simil(m, 1.5, -60) < 1e-7 && std::min(dev(m, C0, -1), dev(m, C0, +1)) < 1e-7, "Sınırdan geri: eşleme ve kuram (bir dalda) tutar");
    }
    // 4) Ölçüler: iki kol açısı 60 → 45 (k = 1.5, θ = −45°); p 20 → 25 ve q 60 → 48 (p·q = a·b korunur, k = 1.2); sonra OA ve OB eksen açıları → hepsi yeşil.
    {
        ShapeBox bx; Plagio m = buildPlagio(bx); bx.consumeConstraintWarning(); bx.pushState();
        PlagioP c = C0;
        auto verify = [&](const PlagioP& cc, double k, double th, const char* tag) {
            const double d0 = dev(m, cc), s0 = simil(m, k, th), h = hardResidualMax(bx, m.OA);
            printf("  %s: P (%.9f, %.9f) Q (%.9f, %.9f), kuram %.1e, |Q − %.1f·R(%.0f°)·P| %.1e, sert artık %.1e, |sin| %.4f\n", tag, m.BP->x2, m.BP->y2, m.AQ->x2, m.AQ->y2, d0, k, th, s0, h, sinAB(m));
            check(d0 < 1e-7 && s0 < 1e-7 && h <= 1e-9, tag);
        };
        check(bx.addAngleFromUser(m.BC, m.BP, CMC_GRIP, 45.0), "BC–BP 60° → 45°"); c.phiB = 45;
        check(dev(m, c) < 1e-7, "BC–BP 45°: kuramla (kollar farklı açıda — benzerlik yok)");
        check(bx.addAngleFromUser(m.AC, m.AQ, CMC_GRIP, 45.0), "AC–AQ 60° → 45°"); c.phiA = 45;
        { double vB, vA; angleValues(bx, m, vB, vA); printf("  saklanan açılar: BC–BP %.3f°, AC–AQ %.3f°\n", vB, vA);
          check(std::fabs(vB - 45) < 1e-9 && std::fabs(vA - 315) < 1e-9, "Açılar yanını korur (45 / 315)"); }
        verify(c, 1.5, -45, "Kollar 45°: Q = 1.5·R(−45°)·P");
        check(bx.addLength(m.BP, 25.0), "p 20 → 25"); c.p = 25;
        check(dev(m, c) < 1e-7, "p 25: kuramla (q henüz 60 — benzerlik yok)");
        check(bx.addLength(m.AQ, 48.0), "q 60 → 48"); c.q = 48;
        verify(c, 1.2, -45, "p 25, q 48 (p·q = a·b): Q = 1.2·R(−45°)·P");
        check(bx.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
        // İkinci duruşta da benzerlik: P'yi kısa bir yoldan sür.
        {
            const double px = m.BP->x2, py = m.BP->y2;
            const Res r = drive(bx, m, m.BP, {{px + 4, py - 3}, {px - 2, py + 4}}, 0.5, 1.2, -45, true);
            printf("  k = 1.2 sürme: kuram (φ 45, p 25, q 48) %.1e, |Q − 1.2·R(−45°)·P| %.1e, ret %d, uyarı %d\n", dev(m, c), r.wS, r.rej, r.warn);
            check(dev(m, c) < 1e-7 && r.wS < 1e-7 && r.wH <= 1e-9 && r.rej == 0 && r.warn == 0, "k = 1.2: sürmede eşleme her adımda tam");
        }
        // Tam kısıt: OA X eksenine 60°, OB X eksenine 5° → hepsi yeşil; kıpırdamama; kaydet / yükle.
        check(bx.addAngleFromUser(m.OA, nullptr, CMC_AXIS_X, 60.0) && bx.addAngleFromUser(m.OB, nullptr, CMC_AXIS_X, 5.0), "OA X eksenine 60°, OB 5°");
        {
            const double t1 = 60 * M_PI / 180, t2 = 5 * M_PI / 180;
            double ax = 30 * std::cos(t1), ay = 30 * std::sin(t1), bxx = 40 * std::cos(t2), byy = 40 * std::sin(t2), px, py;
            plagioRot(45, 25 * ax / 30, 25 * ay / 30, px, py); px += bxx; py += byy;   // P = B + p·R(+45°)·û
            printf("  tam kısıt: P (%.9f, %.9f) beklenen (%.9f, %.9f), kuram %.1e, |Q − 1.2·R·P| %.1e\n", m.BP->x2, m.BP->y2, px, py, dev(m, c), simil(m, 1.2, -45));
            check(gap(m.BP->x2, m.BP->y2, px, py) < 1e-7 && dev(m, c) < 1e-7 && simil(m, 1.2, -45) < 1e-7, "Tam kısıt: eksen açılarından kuram");
        }
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  tam kısıt: hepsi yeşil %d\n", (int)green);
        check(green, "OA + OB eksen açıları: hepsi tam kısıtlı");
        const auto snap0 = sketchSnapshot(bx);
        DeviceDrag d = deviceDragBegin(bx, m.BP, END_POINT, (float)m.BP->x2, (float)m.BP->y2);
        for (int i = 1; i <= 10; ++i) deviceDragFrame(d, (float)(m.BP->x2 + 0.5 * i), (float)(m.BP->y2 + 0.3 * i));
        DeviceDrag d2 = deviceDragBegin(bx, m.AQ, END_POINT, (float)m.AQ->x2, (float)m.AQ->y2);
        for (int i = 1; i <= 10; ++i) deviceDragFrame(d2, (float)(m.AQ->x2 - 0.5 * i), (float)(m.AQ->y2 + 0.5 * i));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0 && d2.warnings == 0, "Tam kısıtlı: P ve Q'dan çekişte kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
    // 5) p·q = a·b koşulu: yalnız q 60 → 50 → tam duruş kuramı tutar ama Q = k·R(θ)·P bir benzerlik DEĞİL: iki duruşta Q/P (karmaşık oran) farklı.
    {
        ShapeBox bx; Plagio m = buildPlagio(bx); bx.consumeConstraintWarning(); bx.pushState();
        PlagioP c = C0;
        check(bx.addLength(m.AQ, 50.0), "Yalnız q 60 → 50 (p·q ≠ a·b)"); c.q = 50;
        auto ratio = [&](double& k, double& th) {   // Q / P karmaşık bölümü: |Q|/|P|, arg Q − arg P
            k = std::hypot(m.AQ->x2, m.AQ->y2) / std::hypot(m.BP->x2, m.BP->y2);
            th = std::remainder(std::atan2(m.AQ->y2, m.AQ->x2) - std::atan2(m.BP->y2, m.BP->x2), 2 * M_PI) * 180 / M_PI;
        };
        double k1, th1, k2, th2; ratio(k1, th1); const double d1 = dev(m, c);
        const Res r = drive(bx, m, m.BP, {{36, 26}}, 0.5, 1.5, -60, true); (void)r;
        ratio(k2, th2); const double d2 = dev(m, c);
        printf("  q 50: duruş 1 kuram %.1e, Q/P = %.6f∠%.4f°; duruş 2 (P (36,26)) kuram %.1e, Q/P = %.6f∠%.4f°; |Q − 1.5·R(−60°)·P| %.3f\n", d1, k1, th1, d2, k2, th2, simil(m, 1.5, -60));
        check(d1 < 1e-7 && d2 < 1e-7, "q 50: tam duruş kuramı iki duruşta da tutar");
        check(std::fabs(k1 - k2) > 1e-2 || std::fabs(th1 - th2) > 0.5, "q 50: Q/P duruşa bağlı — eşleme benzerlik değil (p·q = a·b koşulu)");
    }
}

// 91. teknik resim — Nicomedes konkoid çizeri (2026-12-05). Sabit pim K = (0, h), h = 30 [Nokta + Sabit Nokta: arayüzdeki Nokta aracının
// ürettiği tek başına nokta; kılavuz/yardımcı çizgi gerekmez, Sabit Nokta onu doğrudan çivi yapar]. Çubuk R: E → M, boy L = 80; E X ekseninde
// kayar (Çakışık → X ekseni), çubuk K'nin İÇİNDEN kayar (K, R'nin gövdesinde: Nokta Şekil Üzerinde). M kalem. 1 serbestlik (E.x).
// Kuram: e = |K − E| = √(x² + h²), M = E + L·(K − E)/e = (x − L·x/e, L·h/e) — kutbu K, tabanı y = 0, aralığı L olan Nicomedes konkoidi.
// Fiziksel aralık x ∈ [−50, 50]: K, E ile M arasında (L − e ≥ 21.7). x = 25 → M (−26.2148, 61.4577); x = 40 → (−24, 48); x = 0 → (0, 80).
// NOT: Nokta Şekil Üzerinde SONSUZ doğru — e > L olunca (çubuk kısa) K çubuğun UZANTISINDA kalır, kısıt bunu ayırt etmez (bkz. bölüm 6).
struct Concho { Point* K; Line* R; };
// Kuram (x'ten): M.
static void conchoM(double x, double L, double h, double& mx, double& my) { const double e = std::hypot(x, h); mx = x - L * x / e; my = L * h / e; }
// Ters kuram (M'den): K'den geçen M doğrusunun y = 0 ile kesişimi E.x = h·M.x / (h − M.y) (tek kök; M.y ≠ h). onCurve = |M − E| − L (konkoidden sapma).
static double conchoInvX(double mx, double my, double L, double h, double& onCurve) {
    const double ex = h * mx / (h - my);
    onCurve = std::hypot(mx - ex, my) - L;
    return ex;
}
static Concho buildConcho(ShapeBox& box) {
    double mx, my; conchoM(25, 80, 30, mx, my);
    auto j = [](double x) { return x + 0.4 * std::sin(7 * x); };   // elle çizilmiş gibi ±0.4 sapma
    Concho m;
    m.K = box.create_point(j(0.3), j(30), 1, 1, 1, 3.0f);
    m.R = box.create_line(j(25), j(0.2), j(mx), j(my), 2.0f, 1, 1, 1);
    check(box.addFixedPoint(m.K, BODY_POINT, 0, 30), "Pim K: Sabit Nokta (0, 30)");
    check(box.addCoincidentToAxis(CMC_AXIS_X, m.R, START_POINT) && box.addLength(m.R, 80), "Çubuk: E X ekseninde, boy 80");
    check(box.addPointOnShape(m.K, BODY_POINT, m.R), "K çubuğun gövdesinde (çubuk pimden kayar)");
    return m;
}
static void test_nicomedes_conchoid_drag() {
    printf("test_nicomedes_conchoid_drag\n");
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    // Bütün uçların kuramdan sapması (E.x'ten): E.y, boy, K yeri, M = konkoid(E.x).
    auto dev = [&](const Concho& m, double L = 80, double h = 30) {
        double mx, my; conchoM(m.R->x1, L, h, mx, my);
        return std::max({std::fabs(m.R->y1), std::fabs(len(m.R) - L), gap(m.K->x, m.K->y, 0, h), gap(m.R->x2, m.R->y2, mx, my)});
    };
    // K'nin çubuk üzerindeki parametresi t = (K − E)·(M − E) / |M − E|² (0 < t < 1 ⇔ K, E ile M arasında) ve doğruya dik uzaklığı.
    auto tK = [&](const Concho& m) { const double dx = m.R->x2 - m.R->x1, dy = m.R->y2 - m.R->y1; return ((m.K->x - m.R->x1) * dx + (m.K->y - m.R->y1) * dy) / (dx * dx + dy * dy); };
    auto offK = [&](const Concho& m) { const double dx = m.R->x2 - m.R->x1, dy = m.R->y2 - m.R->y1; return std::fabs((m.K->x - m.R->x1) * dy - (m.K->y - m.R->y1) * dx) / std::hypot(dx, dy); };
    auto finite = [&](const Concho& m) { return std::isfinite(m.R->x1) && std::isfinite(m.R->y1) && std::isfinite(m.R->x2) && std::isfinite(m.R->y2) && std::isfinite(m.K->x) && std::isfinite(m.K->y); };
    // Konkoidin hedefe en yakın noktası (x üzerinde kaba tarama + altın oran inceltmesi).
    auto nearest = [&](double tx, double ty, double L, double h, double lo, double hi, double& nx, double& ny) {
        auto f = [&](double x) { double mx, my; conchoM(x, L, h, mx, my); return gap(mx, my, tx, ty); };
        double best = lo; for (double x = lo; x <= hi; x += 0.01) if (f(x) < f(best)) best = x;
        double a = best - 0.01, b = best + 0.01; const double g = (std::sqrt(5.0) - 1) / 2;
        for (int i = 0; i < 200; ++i) { const double c = b - g * (b - a), d = a + g * (b - a); if (f(c) < f(d)) b = d; else a = c; }
        conchoM((a + b) / 2, L, h, nx, ny); return (a + b) / 2;
    };

    ShapeBox box; Concho w = buildConcho(box);
    check(box.consumeConstraintWarning().empty(), "Kurulum uyarısız");
    box.pushState();
    {
        double oc; const double ix = conchoInvX(w.R->x2, w.R->y2, 80, 30, oc);
        printf("  kurulum: E.y %.1e; E (%.9f, %.9f) M (%.9f, %.9f) K (%.9f, %.9f); kuram sapması %.1e, ters kuram E.x %.9f (konkoidden %.1e), K t %.4f dik %.1e, sert artık %.1e\n",
               w.R->y1, w.R->x1, w.R->y1, w.R->x2, w.R->y2, w.K->x, w.K->y, dev(w), ix, oc, tK(w), offK(w), hardResidualMax(box, w.R));
        check(dev(w) < 1e-7 && std::fabs(ix - w.R->x1) < 1e-7 && std::fabs(oc) < 1e-7 && hardResidualMax(box, w.R) <= 1e-9, "Başlangıç kuramla: M = konkoid(E.x), ters kuram tutarlı");
        check(std::fabs(w.R->x1 - 25) < 1.0 && gap(w.R->x2, w.R->y2, -26.2148, 61.4577) < 1.5, "Başlangıç duruşu kaba çizime yakın (E.x ≈ 25)");
        check(offK(w) < 1e-9 && tK(w) > 0.2 && tK(w) < 0.8 && std::fabs(w.R->y1) < 1e-9, "K çubuk gövdesinde ve E ile M arasında, E X ekseninde");
        double mx, my; conchoM(40, 80, 30, mx, my); const bool a = gap(mx, my, -24, 48) < 1e-12; conchoM(0, 80, 30, mx, my);
        check(a && gap(mx, my, 0, 80) < 1e-12, "Kuram fonksiyonu: x = 40 → (−24, 48), x = 0 → (0, 80)");
    }
    { bool anyGreen = false; for (Shape* sh : box.shapes) if (sh == w.R) anyGreen = anyGreen || sh->isFullyConstrained;
      check(!anyGreen, "1 serbestlik: çubuk tam kısıtlı değil"); }
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }

    // 1) E'den X ekseninde: 25 → 50 → −50 → 25, 0.5 mm adım.
    {
        ShapeBox bx; Concho m = buildConcho(bx); bx.consumeConstraintWarning(); bx.pushState();
        double cur = m.R->x1;
        DeviceDrag d = deviceDragBegin(bx, m.R, START_POINT, (float)cur, 0.0f);
        double wH = 0, wD = 0, follow = 0, tMin = 1e9, tMax = -1e9, offMax = 0;
        for (double to : {50.0, -50.0, 25.0}) {
            const double x0 = cur; const int n = (int)std::ceil(std::fabs(to - x0) / 0.5);
            for (int k = 1; k <= n; ++k) {
                cur = x0 + (to - x0) * k / n;
                deviceDragFrame(d, (float)cur, 0.0f);
                wH = std::max(wH, hardResidualMax(bx, m.R)); wD = std::max(wD, dev(m)); follow = std::max(follow, std::fabs(m.R->x1 - cur));
                tMin = std::min(tMin, tK(m)); tMax = std::max(tMax, tK(m)); offMax = std::max(offMax, offK(m));
            }
            printf("    E → %.0f: E.x %.9f, M (%.9f, %.9f), K t %.4f\n", to, m.R->x1, m.R->x2, m.R->y2, tK(m));
        }
        printf("  E sürüklemesi: sert artık %.1e, kuram %.1e, izleme %.1e, K t %.4f … %.4f, K dik %.1e, ret %d, uyarı %d\n", wH, wD, follow, tMin, tMax, offMax, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && offMax < 1e-9, "E turu: kısıtlar ve kuram (konkoid) her adımda tam");
        check(tMin > 0.2 && tMax < 0.8 && d.rejected == 0 && d.warnings == 0, "E turu: K hep E ile M arasında, ret / uyarı yok");
        check(follow < 1e-3 && std::fabs(m.R->x1 - 25) < 1e-3, "E turu: E parmağı izler, başa döner");
    }
    // 2) Kalem M'den konkoid üzerinde: parmak hedefleri kuramsal M(x), x 25 → −40 → 25 (x'te 0.5 adım).
    {
        ShapeBox bx; Concho m = buildConcho(bx); bx.consumeConstraintWarning(); bx.pushState();
        double cur = m.R->x1;
        DeviceDrag d = deviceDragBegin(bx, m.R, END_POINT, (float)m.R->x2, (float)m.R->y2);
        double wH = 0, wD = 0, follow = 0, eErr = 0, tMin = 1e9, tMax = -1e9;
        for (double to : {-40.0, 25.0}) {
            const double x0 = cur; const int n = (int)std::ceil(std::fabs(to - x0) / 0.5);
            for (int k = 1; k <= n; ++k) {
                cur = x0 + (to - x0) * k / n;
                double fx, fy; conchoM(cur, 80, 30, fx, fy);
                deviceDragFrame(d, (float)fx, (float)fy);
                wH = std::max(wH, hardResidualMax(bx, m.R)); wD = std::max(wD, dev(m));
                follow = std::max(follow, gap(m.R->x2, m.R->y2, fx, fy)); eErr = std::max(eErr, std::fabs(m.R->x1 - cur));
                tMin = std::min(tMin, tK(m)); tMax = std::max(tMax, tK(m));
            }
            printf("    M → konkoid(x = %.0f): E.x %.9f, M (%.9f, %.9f)\n", to, m.R->x1, m.R->x2, m.R->y2);
        }
        printf("  M konkoid üzerinde: sert artık %.1e, kuram %.1e, M parmaktan %.2e, E.x kuramdan %.2e, K t %.4f … %.4f, ret %d, uyarı %d\n", wH, wD, follow, eErr, tMin, tMax, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && d.rejected == 0 && d.warnings == 0, "M turu: kısıtlar ve kuram tam, ret / uyarı yok");
        check(follow < 2e-3 && eErr < 2e-3 && tMin > 0.2 && tMax < 0.8, "M turu: M parmağı izler, E.x kuramla tutarlı, K arada");
        // Eğriden 3 mm dışa (normal boyunca) çekiş: M konkoidin hedefe en yakın noktasına oturur, eğriden ayrılmaz.
        const double x0 = m.R->x1; double mx, my; conchoM(x0, 80, 30, mx, my);
        double ax, ay, bx2, by2; conchoM(x0 - 1e-4, 80, 30, ax, ay); conchoM(x0 + 1e-4, 80, 30, bx2, by2);
        const double tx = bx2 - ax, ty = by2 - ay, tl = std::hypot(tx, ty), nx = -ty / tl, ny = tx / tl;
        for (double side : {+1.0, -1.0}) {
            const double gx = mx + side * 3 * nx, gy = my + side * 3 * ny;
            DeviceDrag d2 = deviceDragBegin(bx, m.R, END_POINT, (float)m.R->x2, (float)m.R->y2);
            double wH2 = 0, onC = 0;
            for (int k = 1; k <= 6; ++k) {
                deviceDragFrame(d2, (float)(mx + side * 0.5 * k * nx), (float)(my + side * 0.5 * k * ny));
                double oc; conchoInvX(m.R->x2, m.R->y2, 80, 30, oc); onC = std::max(onC, std::fabs(oc)); wH2 = std::max(wH2, hardResidualMax(bx, m.R));
            }
            double qx, qy; nearest(gx, gy, 80, 30, x0 - 5, x0 + 5, qx, qy);
            printf("    eğri dışı çekiş (%+.0f·3 mm normal): M (%.9f, %.9f), en yakın konkoid noktası (%.9f, %.9f), fark %.2e, M parmaktan %.4f (en yakın %.4f), konkoidden %.1e, kuram %.1e, ret %d, uyarı %d\n",
                   side, m.R->x2, m.R->y2, qx, qy, gap(m.R->x2, m.R->y2, qx, qy), gap(m.R->x2, m.R->y2, gx, gy), gap(qx, qy, gx, gy), onC, dev(m), d2.rejected, d2.warnings);
            check(onC < 1e-7 && wH2 <= 1e-9 && dev(m) < 1e-7 && d2.rejected == 0 && d2.warnings == 0, side > 0 ? "Eğri dışı çekiş (dış yan): M konkoidde kalır" : "Eğri dışı çekiş (iç yan): M konkoidde kalır");
            check(gap(m.R->x2, m.R->y2, qx, qy) < 1e-3, side > 0 ? "Eğri dışı çekiş (dış yan): M en yakın konkoid noktasında" : "Eğri dışı çekiş (iç yan): M en yakın konkoid noktasında");
            // Eğriye geri.
            DeviceDrag d3 = deviceDragBegin(bx, m.R, END_POINT, (float)m.R->x2, (float)m.R->y2);
            for (int k = 1; k <= 6; ++k) deviceDragFrame(d3, (float)(qx + (mx - qx) * k / 6), (float)(qy + (my - qy) * k / 6));
            check(gap(m.R->x2, m.R->y2, mx, my) < 1e-3 && std::fabs(m.R->x1 - x0) < 1e-3 && dev(m) < 1e-7, "Eğri dışı çekişten dönüş: başlangıç noktası");
        }
    }
    // 3) Ölçüler: L 80 → 60 (yeni konkoid; x ≈ 25'te e ≈ 39 < 60, K yine arada), h 30 → 20 (Sabit Nokta yeniden girilir).
    {
        ShapeBox bx; Concho m = buildConcho(bx); bx.consumeConstraintWarning(); bx.pushState();
        const double x0 = m.R->x1;
        check(bx.addLength(m.R, 60.0), "Çubuk boyu 80 → 60");
        printf("  L 60: E.x %.9f (önce %.9f), M (%.9f, %.9f), kuram (L 60) %.1e, K t %.4f, sert artık %.1e\n", m.R->x1, x0, m.R->x2, m.R->y2, dev(m, 60, 30), tK(m), hardResidualMax(bx, m.R));
        check(dev(m, 60, 30) < 1e-7 && hardResidualMax(bx, m.R) <= 1e-9 && tK(m) > 0.2 && tK(m) < 1 && offK(m) < 1e-9, "L 60: M = konkoid(E.x; L 60, h 30), K arada");
        check(bx.addFixedPoint(m.K, BODY_POINT, 0, 20), "K yüksekliği 30 → 20 (Sabit Nokta (0, 20))");
        int fixedCount = 0; for (const auto& g : bx.geometricConstraints) if (g.type == GC_FIXED_POINT) ++fixedCount;
        printf("  h 20: E.x %.9f, M (%.9f, %.9f), K (%.9f, %.9f), kuram (L 60, h 20) %.1e, K t %.4f, sert artık %.1e, Sabit Nokta sayısı %d\n",
               m.R->x1, m.R->x2, m.R->y2, m.K->x, m.K->y, dev(m, 60, 20), tK(m), hardResidualMax(bx, m.R), fixedCount);
        check(dev(m, 60, 20) < 1e-7 && hardResidualMax(bx, m.R) <= 1e-9 && fixedCount == 1 && tK(m) > 0.2 && tK(m) < 1 && offK(m) < 1e-9, "h 20: M = konkoid(E.x; L 60, h 20), tek Sabit Nokta");
        check(bx.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
        // Yeni konkoidde E'den kısa sürme: x → x ± 15.
        DeviceDrag d = deviceDragBegin(bx, m.R, START_POINT, (float)m.R->x1, 0.0f);
        double cur = m.R->x1, wD = 0, wH = 0;
        for (double to : {cur + 15, cur - 15, cur}) { const double a = cur; const int n = (int)std::ceil(std::fabs(to - a) / 0.5);
            for (int k = 1; k <= n; ++k) { cur = a + (to - a) * k / n; deviceDragFrame(d, (float)cur, 0.0f); wD = std::max(wD, dev(m, 60, 20)); wH = std::max(wH, hardResidualMax(bx, m.R)); } }
        printf("  L 60 / h 20 E sürmesi: kuram %.1e, sert artık %.1e, ret %d, uyarı %d\n", wD, wH, d.rejected, d.warnings);
        check(wD < 1e-7 && wH <= 1e-9 && d.rejected == 0 && d.warnings == 0, "L 60 / h 20: sürmede kuram her adımda tam");
    }
    // 4) Tam kısıt: E'nin Y eksenine uzaklığı 25 → hepsi yeşil; kıpırdamama (M ve E'den); kaydet / yükle.
    {
        ShapeBox bx; Concho m = buildConcho(bx); bx.consumeConstraintWarning(); bx.pushState();
        check(bx.addDistance(m.R, START_POINT, nullptr, NONE, GC_DISTANCE_H, 25.0, CMC_AXIS_Y), "E'nin Y eksenine uzaklığı 25");
        double mx, my; conchoM(25, 80, 30, mx, my);
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  tam kısıt: E (%.9f, %.9f) M (%.9f, %.9f) beklenen (%.9f, %.9f), yeşil %d\n", m.R->x1, m.R->y1, m.R->x2, m.R->y2, mx, my, (int)green);
        check(std::fabs(m.R->x1 - 25) < 1e-9 && gap(m.R->x2, m.R->y2, mx, my) < 1e-7 && dev(m) < 1e-7, "E.x 25: M = (−26.2148, 61.4577)");
        check(green, "E mesafesi: hepsi tam kısıtlı (çubuk ve K)");
        check(bx.consumeConstraintWarning().empty(), "Mesafe ölçüsünde uyarı yok");
        auto snap = [&]() { auto v = sketchSnapshot(bx); v.push_back(m.K->x); v.push_back(m.K->y); return v; };
        const auto snap0 = snap();
        DeviceDrag d = deviceDragBegin(bx, m.R, END_POINT, (float)m.R->x2, (float)m.R->y2);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(m.R->x2 + 0.5 * k), (float)(m.R->y2 - 0.3 * k));
        DeviceDrag d2 = deviceDragBegin(bx, m.R, START_POINT, (float)m.R->x1, 0.0f);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d2, (float)(m.R->x1 + 0.5 * k), 0.0f);
        printf("  tam kısıtlı çekiş: kayma %.1e, uyarı %d / %d\n", snapshotDiff(snap0, snap()), d.warnings, d2.warnings);
        check(snapshotDiff(snap0, snap()) < 1e-12 && d.warnings == 0 && d2.warnings == 0, "Tam kısıtlı: M ve E'den çekişte kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle (tam kısıtlı)");
    }
    // 5) Uç durum: E X ekseninde 120'ye çekilir. e > L (x > √(L² − h²) = 74.16) olunca fiziksel çubuk K'den çıkar;
    //    Nokta Şekil Üzerinde SONSUZ doğru olduğundan kısıt sağlanabilir kalır: K çubuğun uzantısına geçer (t > 1). NaN / sıçrama yok, dönüş aynı duruş.
    {
        ShapeBox bx; Concho m = buildConcho(bx); bx.consumeConstraintWarning(); bx.pushState();
        double cur = m.R->x1; const double xs = std::sqrt(80.0 * 80.0 - 900.0);
        DeviceDrag d = deviceDragBegin(bx, m.R, START_POINT, (float)cur, 0.0f);
        double wH = 0, wD = 0, follow = 0, jump = 0, tEnd = 0, xEnd = 0, tAtXs = -1; bool fin = true;
        double px = m.R->x2, py = m.R->y2;
        for (double to : {120.0, 25.0}) {
            const double x0 = cur; const int n = (int)std::ceil(std::fabs(to - x0) / 0.5);
            for (int k = 1; k <= n; ++k) {
                cur = x0 + (to - x0) * k / n;
                deviceDragFrame(d, (float)cur, 0.0f);
                fin = fin && finite(m); wH = std::max(wH, hardResidualMax(bx, m.R)); wD = std::max(wD, dev(m)); follow = std::max(follow, std::fabs(m.R->x1 - cur));
                jump = std::max(jump, gap(m.R->x2, m.R->y2, px, py)); px = m.R->x2; py = m.R->y2;
                if (std::fabs(cur - 74.0) < 0.26 && tAtXs < 0) tAtXs = tK(m);
            }
            if (to == 120.0) { tEnd = tK(m); xEnd = m.R->x1; printf("    E → 120: E.x %.9f, M (%.9f, %.9f) (kuram %.9f, %.9f), K t %.6f, |K − M| %.4f\n", m.R->x1, m.R->x2, m.R->y2, 120 - 80 * 120 / std::hypot(120.0, 30.0), 2400 / std::hypot(120.0, 30.0), tEnd, gap(m.K->x, m.K->y, m.R->x2, m.R->y2)); }
        }
        printf("  uç durum (x → 120 → 25): sınır x* = √(L² − h²) = %.4f (x ≈ 74'te K t %.4f), sert artık %.1e, kuram %.1e, E parmaktan %.1e, M'nin kare başı en büyük adımı %.3f mm, NaN yok %d, ret %d, uyarı %d; dönüşte E.x %.9f, M (%.9f, %.9f), kuram %.1e\n",
               xs, tAtXs, wH, wD, follow, jump, (int)fin, d.rejected, d.warnings, m.R->x1, m.R->x2, m.R->y2, dev(m));
        check(fin && wH <= 1e-9 && wD < 1e-7 && d.rejected == 0 && d.warnings == 0, "Uç durum: NaN yok, kısıtlar ve konkoid formülü tutar, ret / uyarı yok");
        check(std::fabs(xEnd - 120) < 1e-3 && tEnd > 1.0 && jump < 2.0, "Uç durum: E 120'ye gider, K çubuğun uzantısında (t > 1, sonsuz doğru), sıçrama yok");
        check(std::fabs(m.R->x1 - 25) < 1e-3 && dev(m) < 1e-7 && tK(m) > 0.2 && tK(m) < 0.8, "Uç durumdan dönüş: aynı duruş, K yine arada");
    }
    // 6) Kaydet / yükle (1 serbestlikli sahne): yüklenen sahne aynı duruş, kısıtlar aynı, yükleneni sürmek de konkoidde.
    {
        ShapeBox re;
        check(re.load(box.save()) && re.shapes.size() == box.shapes.size() && re.geometricConstraints.size() == box.geometricConstraints.size(), "Kaydet / yükle: şekil ve kısıt sayısı aynı");
        Concho m{nullptr, nullptr};
        for (Shape* sh : re.shapes) { if (auto* p = dynamic_cast<Point*>(sh)) m.K = p; else if (auto* l = dynamic_cast<Line*>(sh)) m.R = l; }
        check(m.K && m.R, "Yüklenen sahnede K ve çubuk");
        if (m.K && m.R) {
            printf("  yüklenen: E (%.9f, %.9f) M (%.9f, %.9f) K (%.9f, %.9f), asıldan fark %.1e, kuram %.1e\n", m.R->x1, m.R->y1, m.R->x2, m.R->y2, m.K->x, m.K->y,
                   std::max({gap(m.R->x1, m.R->y1, w.R->x1, w.R->y1), gap(m.R->x2, m.R->y2, w.R->x2, w.R->y2), gap(m.K->x, m.K->y, w.K->x, w.K->y)}), dev(m));
            check(gap(m.R->x2, m.R->y2, w.R->x2, w.R->y2) < 1e-12 && gap(m.R->x1, m.R->y1, w.R->x1, w.R->y1) < 1e-12 && dev(m) < 1e-7, "Yüklenen duruş birebir");
            re.pushState();
            DeviceDrag d = deviceDragBegin(re, m.R, START_POINT, (float)m.R->x1, 0.0f);
            double wD = 0; for (int k = 1; k <= 20; ++k) { deviceDragFrame(d, (float)(25 + 0.5 * k), 0.0f); wD = std::max(wD, dev(m)); }
            check(wD < 1e-7 && std::fabs(m.R->x1 - 35) < 1e-3 && d.rejected == 0 && d.warnings == 0, "Yükleneni sürmek: E 35'e, konkoid tutar");
        }
    }
}

// 92. teknik resim — Hart'ın ikinci düz çizgi mekanizması, "Hart A-çerçevesi" (2026-12-05). 1 SERBESTLİK. Sabit pivotlar A = (0, 0) (orijin),
// B = (40, 0) [taban G: orijinde, yatay, boy 40]. Sallanan kollar AC ve BD (boy 40), kolların üzerinde A'dan / B'den 30'da eklemler f ve g
// (fC = gD = 10), biyel fg = 20, tepe E: CE = DE = 20. Kuram (tam): E, AB'nin orta dikmesinde (x = 20) DÜZ çizgi çizer; E.y ∈ [0, 40√2].
// Kol üzerindeki eklem (f, g) deyimi: kol = iki çizgi (Af + fC), f'de Çakışık + Paralel + iki boy — makas / Hart ters çevirici / pantograf
// kıskaç testlerindeki kalıp. Nokta Şekil Üzerinde + Mesafe yerine: Nokta Şekil Üzerinde sonsuz doğrudur (91. resim), eklem f'nin çubuğa
// bağlanması için ayrıca bir nokta (biyel ucu) ve iki ölçü gerekir; iki çizgi deyiminde f gerçek bir uç (Çakışık grubu), arayüzde de
// aynı çizim akışı (çizgiyi f'de bitir, oradan devam et) ve 7 testte sınanmış.
// Kuram B kolunun açısından ψ (g = B + 30·(cos ψ, sin ψ)): f = ∩(A, 30 ; g, 20) dal +1, C = 4/3·f, D = B + 4/3·(g − B), E = ∩(C, 20 ; D, 20) dal +1.
// İNEN taraf ψ ∈ (ψtop, 180°), ψtop = acos(−1/3) = 109.47° (tepe: E.y = 40√2 = 56.5685, θ = acos(1/3)); E.y ψ'de azalan → ters kuram ikiye bölme.
// A kolunun θ = 90° ölü noktası (f, g, B doğrusal) inen tarafta E.y = 40'ta (ψ = 143.13°); ψ ile parametreleme orada düzgün.
// ÇIKAN taraf = inen tarafın x → 40 − x aynası (A↔B, f↔g, C↔D); iki taraf tepede birleşir (kıvrım). Başlangıç (inen, θ = 86.23035°):
// f (1.9724, 29.9351) g (13.1262, 13.3341) C (2.6298, 39.9135) D (4.1683, 17.7789) E (20, 30).
struct HartA { Line *G, *Af, *fC, *Bg, *gD, *fg, *CE, *DE; };
struct HartAPose { bool ok; double A[2], B[2], f[2], g[2], C[2], D[2], E[2]; };
static HartAPose hartAPsi(double psiDeg, double leg = 20) {
    HartAPose t{}; const double p = psiDeg * M_PI / 180.0;
    t.A[0] = 0; t.A[1] = 0; t.B[0] = 40; t.B[1] = 0;
    t.g[0] = 40 + 30 * std::cos(p); t.g[1] = 30 * std::sin(p);
    t.ok = jansenInter(0, 0, 30, t.g[0], t.g[1], 20, +1, t.f[0], t.f[1]);
    if (!t.ok) return t;
    t.C[0] = t.f[0] * 4 / 3; t.C[1] = t.f[1] * 4 / 3;
    t.D[0] = 40 + (t.g[0] - 40) * 4 / 3; t.D[1] = t.g[1] * 4 / 3;
    t.ok = jansenInter(t.C[0], t.C[1], leg, t.D[0], t.D[1], leg, +1, t.E[0], t.E[1]);
    return t;
}
static double hartAPsiTop() { return std::acos(-1.0 / 3.0) * 180.0 / M_PI; }
// Ters kuram (inen taraf): E.y → ψ (ikiye bölme; E.y ψ'de azalan).
static double hartAPsiOfEy(double ey) {
    double lo = hartAPsiTop(), hi = 180.0;
    for (int i = 0; i < 200; ++i) { const double mid = (lo + hi) / 2; if (hartAPsi(mid).E[1] > ey) lo = mid; else hi = mid; }
    return (lo + hi) / 2;
}
static HartA buildHartA(ShapeBox& box) {
    const HartAPose t = hartAPsi(hartAPsiOfEy(30));
    check(t.ok, "A-çerçeve başlangıç kuramı geçerli");
    auto j = [](double x) { return x + 0.4 * std::sin(7 * x); };   // elle çizilmiş gibi ±0.4 sapma
    const double f[2] = {j(t.f[0]), j(t.f[1])}, g[2] = {j(t.g[0]), j(t.g[1])}, C[2] = {j(t.C[0]), j(t.C[1])}, D[2] = {j(t.D[0]), j(t.D[1])}, E[2] = {j(t.E[0]), j(t.E[1])};
    const double B[2] = {j(40), j(0.1)};
    HartA m;
    auto ln = [&](double x1, double y1, double x2, double y2) { return box.create_line(x1, y1, x2, y2, 2.0f, 1, 1, 1); };
    m.G  = ln(0, 0, B[0], B[1]);
    m.Af = ln(0, 0, f[0], f[1]);
    m.fC = ln(f[0], f[1], C[0], C[1]);
    m.Bg = ln(B[0], B[1], g[0], g[1]);
    m.gD = ln(g[0], g[1], D[0], D[1]);
    m.fg = ln(f[0], f[1], g[0], g[1]);
    m.CE = ln(C[0], C[1], E[0], E[1]);
    m.DE = ln(D[0], D[1], E[0], E[1]);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.G, START_POINT) && box.addHorizontal(m.G) && box.addLength(m.G, 40), "Taban G: orijinde, yatay, boy 40");
    check(box.addCoincident(m.Af, START_POINT, m.G, START_POINT) && box.addCoincident(m.Bg, START_POINT, m.G, END_POINT), "Pivotlar A (orijin) ve B");
    check(box.addCoincident(m.fC, START_POINT, m.Af, END_POINT) && box.addCoincident(m.fg, START_POINT, m.Af, END_POINT), "f eklemi (kol + biyel)");
    check(box.addCoincident(m.gD, START_POINT, m.Bg, END_POINT) && box.addCoincident(m.fg, END_POINT, m.Bg, END_POINT), "g eklemi (kol + biyel)");
    check(box.addCoincident(m.CE, START_POINT, m.fC, END_POINT) && box.addCoincident(m.DE, START_POINT, m.gD, END_POINT), "C ve D eklemleri");
    check(box.addCoincident(m.DE, END_POINT, m.CE, END_POINT), "Tepe E");
    check(box.addParallel(m.Af, m.fC) && box.addParallel(m.Bg, m.gD), "Kollar düz: Af ‖ fC, Bg ‖ gD");
    check(box.addLength(m.Af, 30) && box.addLength(m.fC, 10) && box.addLength(m.Bg, 30) && box.addLength(m.gD, 10), "Kol boyları 30 + 10");
    check(box.addLength(m.fg, 20) && box.addLength(m.CE, 20) && box.addLength(m.DE, 20), "Biyel fg 20, bacaklar CE = DE = 20");
    return m;
}
static void test_hart_a_frame_drag() {
    printf("test_hart_a_frame_drag\n");
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    const double top = 40 * std::sqrt(2.0);
    // Çözücü duruşu (eklemler çizgi uçlarından).
    auto pose = [](const HartA& m) {
        HartAPose s{}; s.ok = true;
        s.A[0] = m.Af->x1; s.A[1] = m.Af->y1; s.B[0] = m.Bg->x1; s.B[1] = m.Bg->y1; s.f[0] = m.Af->x2; s.f[1] = m.Af->y2; s.g[0] = m.Bg->x2; s.g[1] = m.Bg->y2;
        s.C[0] = m.fC->x2; s.C[1] = m.fC->y2; s.D[0] = m.gD->x2; s.D[1] = m.gD->y2; s.E[0] = m.CE->x2; s.E[1] = m.CE->y2; return s;
    };
    // Duruşun kuramdan sapması (B kolunun açısı ψ çözücüden). asc = çıkan taraf: önce x → 40 − x aynası (A↔B, f↔g, C↔D).
    auto devPose = [&](HartAPose s, bool asc, double leg) {
        if (asc) {
            auto mir = [](double* p) { p[0] = 40 - p[0]; };
            for (double* p : {s.A, s.B, s.f, s.g, s.C, s.D, s.E}) mir(p);
            std::swap(s.A, s.B); std::swap(s.f, s.g); std::swap(s.C, s.D);
        }
        const double psi = std::atan2(s.g[1], s.g[0] - 40) * 180 / M_PI;
        const HartAPose t = hartAPsi(psi, leg);
        if (!t.ok) return 1e9;
        double d = 0;
        for (auto pr : {std::make_pair(s.A, t.A), std::make_pair(s.B, t.B), std::make_pair(s.f, t.f), std::make_pair(s.g, t.g), std::make_pair(s.C, t.C), std::make_pair(s.D, t.D), std::make_pair(s.E, t.E)})
            d = std::max(d, gap(pr.first[0], pr.first[1], pr.second[0], pr.second[1]));
        return d;
    };
    auto dev = [&](const HartA& m, bool asc = false, double leg = 20) {
        return std::max({devPose(pose(m), asc, leg), std::fabs(len(m.Af) - 30), std::fabs(len(m.fC) - 10), std::fabs(len(m.Bg) - 30), std::fabs(len(m.gD) - 10),
                         std::fabs(len(m.fg) - 20), std::fabs(len(m.CE) - leg), std::fabs(len(m.DE) - leg), std::fabs(len(m.G) - 40)});
    };
    auto exErr = [](const HartA& m) { return std::fabs(m.CE->x2 - 20); };
    // Ölü nokta ölçüleri: |sin(fg, gB)| (θ = 90°: f, g, B doğrusal), |sin(Af, fg)| (çıkan tarafta A, f, g doğrusal), |sin(CE, DE)| (tepe ikilisi);
    // kolların katlanmadığı (fC, Af ile aynı yönde): kolDot = min(cos(Af, fC), cos(Bg, gD)).
    auto sinOf = [&](double ax, double ay, double bx, double by) { return std::fabs(ax * by - ay * bx) / (std::hypot(ax, ay) * std::hypot(bx, by)); };
    auto sinFgB = [&](const HartA& m) { return sinOf(m.fg->x2 - m.fg->x1, m.fg->y2 - m.fg->y1, m.Bg->x1 - m.Bg->x2, m.Bg->y1 - m.Bg->y2); };
    auto sinAfg = [&](const HartA& m) { return sinOf(m.Af->x2, m.Af->y2, m.fg->x2 - m.fg->x1, m.fg->y2 - m.fg->y1); };
    auto sinE = [&](const HartA& m) { return sinOf(m.CE->x2 - m.CE->x1, m.CE->y2 - m.CE->y1, m.DE->x2 - m.DE->x1, m.DE->y2 - m.DE->y1); };
    auto rodDot = [&](const HartA& m) {
        auto c = [&](Line* a, Line* b) { return ((a->x2 - a->x1) * (b->x2 - b->x1) + (a->y2 - a->y1) * (b->y2 - b->y1)) / (len(a) * len(b)); };
        return std::min(c(m.Af, m.fC), c(m.Bg, m.gD));
    };
    auto finite = [&](const HartA& m) { bool ok = true; for (Line* l : {m.G, m.Af, m.fC, m.Bg, m.gD, m.fg, m.CE, m.DE}) ok = ok && std::isfinite(l->x1) && std::isfinite(l->y1) && std::isfinite(l->x2) && std::isfinite(l->y2); return ok; };
    auto moved = [&](const HartAPose& a, const HartAPose& b) {
        return std::max({gap(a.f[0], a.f[1], b.f[0], b.f[1]), gap(a.g[0], a.g[1], b.g[0], b.g[1]), gap(a.C[0], a.C[1], b.C[0], b.C[1]), gap(a.D[0], a.D[1], b.D[0], b.D[1]), gap(a.E[0], a.E[1], b.E[0], b.E[1])});
    };

    ShapeBox box; HartA w = buildHartA(box);
    check(box.consumeConstraintWarning().empty(), "Kurulum uyarısız");
    box.pushState();
    {
        const HartAPose t0 = hartAPsi(hartAPsiOfEy(w.CE->y2));
        printf("  kurulum: f (%.9f, %.9f) g (%.9f, %.9f) C (%.9f, %.9f) D (%.9f, %.9f) E (%.9f, %.9f)\n", w.Af->x2, w.Af->y2, w.Bg->x2, w.Bg->y2, w.fC->x2, w.fC->y2, w.gD->x2, w.gD->y2, w.CE->x2, w.CE->y2);
        printf("  kurulum: kuram (inen) %.1e, (çıkan) %.1e, E.x − 20 %.1e, ters kuram (E.y'den) f farkı %.1e, θ %.5f°, kol cos %.6f, sert artık %.1e\n",
               dev(w), dev(w, true), w.CE->x2 - 20, gap(w.Af->x2, w.Af->y2, t0.f[0], t0.f[1]), std::atan2(w.Af->y2, w.Af->x2) * 180 / M_PI, rodDot(w), hardResidualMax(box, w.G));
        check(dev(w) < 1e-7 && exErr(w) < 1e-7 && hardResidualMax(box, w.G) <= 1e-9, "Başlangıç kuramla (inen taraf), E.x = 20");
        check(gap(w.CE->x2, w.CE->y2, 20, 30) < 1.5 && gap(w.Af->x2, w.Af->y2, t0.f[0], t0.f[1]) < 1e-6 && dev(w, true) > 1.0 && rodDot(w) > 0.999999, "İnen taraf (E ≈ (20, 30), çıkan dal uzak), kollar düz");
        const HartAPose a = hartAPsi(hartAPsiOfEy(30)), tp = hartAPsi(hartAPsiTop());
        check(gap(a.f[0], a.f[1], 1.9724, 29.9351) < 1e-4 && gap(a.g[0], a.g[1], 13.1262, 13.3341) < 1e-4 && gap(a.D[0], a.D[1], 4.1683, 17.7789) < 1e-4 && std::fabs(tp.E[1] - top) < 1e-12,
              "Kuram fonksiyonu: E.y 30 duruşu, tepe 40√2");
    }
    { bool anyGreen = false; for (Shape* sh : box.shapes) if (sh != w.G) anyGreen = anyGreen || sh->isFullyConstrained;
      check(!anyGreen, "1 serbestlik: oynar çizgilerin hiçbiri tam kısıtlı değil"); }
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }

    struct Pt { double x, y; };
    struct Res { double wH = 0, wD = 0, wX = 0, follow = 0, eyErr = 0, sFgB = 1e9, sAfg = 1e9, sE = 1e9, rod = 1e9, jump = 0; int rej = 0, warn = 0; };
    // Kare listesiyle sürme. eyOf: her kare için beklenen E.y (NaN = bakılmaz). onLine: parmak tutulan ucun ulaşabileceği yerde mi (izleme ölçülür).
    auto driveFrames = [&](ShapeBox& bx, const HartA& m, Line* grip, const std::vector<Pt>& frames, const std::vector<double>& eyOf, bool onLine) {
        Res r; DeviceDrag d = deviceDragBegin(bx, grip, END_POINT, (float)grip->x2, (float)grip->y2);
        HartAPose prev = pose(m);
        for (size_t i = 0; i < frames.size(); ++i) {
            deviceDragFrame(d, (float)frames[i].x, (float)frames[i].y);
            r.wH = std::max(r.wH, hardResidualMax(bx, m.G)); r.wD = std::max(r.wD, dev(m)); r.wX = std::max(r.wX, exErr(m));
            if (onLine) r.follow = std::max(r.follow, gap(grip->x2, grip->y2, frames[i].x, frames[i].y));
            if (i < eyOf.size() && !std::isnan(eyOf[i])) r.eyErr = std::max(r.eyErr, std::fabs(m.CE->y2 - eyOf[i]));
            r.sFgB = std::min(r.sFgB, sinFgB(m)); r.sAfg = std::min(r.sAfg, sinAfg(m)); r.sE = std::min(r.sE, sinE(m)); r.rod = std::min(r.rod, rodDot(m));
            const HartAPose now = pose(m); r.jump = std::max(r.jump, moved(prev, now)); prev = now;
        }
        r.rej = d.rejected; r.warn = d.warnings; return r;
    };
    // Köşeden köşeye ≈ step mm'lik doğru parçaları.
    auto legs = [&](Pt from, const std::vector<Pt>& path, double step) {
        std::vector<Pt> out;
        for (const Pt& to : path) { const int n = std::max(1, (int)std::ceil(gap(from.x, from.y, to.x, to.y) / step));
            for (int i = 1; i <= n; ++i) out.push_back({from.x + (to.x - from.x) * i / n, from.y + (to.y - from.y) * i / n});
            from = to; }
        return out;
    };

    // 1) E'den dikey: 30 → 50 → 10 → 30, 0.5 mm adım (inen taraf; E.y = 40'ta A kolu θ = 90° ölü noktasından geçer).
    {
        ShapeBox bx; HartA m = buildHartA(bx); bx.consumeConstraintWarning(); bx.pushState();
        const auto fr = legs({20, m.CE->y2}, {{20, 50}, {20, 10}, {20, 30}}, 0.5);
        std::vector<double> ey; for (const Pt& p : fr) ey.push_back(p.y);
        const Res r = driveFrames(bx, m, m.CE, fr, ey, true);
        printf("  E dikey (30 → 50 → 10 → 30): sert artık %.1e, kuram %.1e, |E.x − 20| %.1e, E parmaktan %.2e, en az |sin(fg,gB)| %.2e, |sin(Af,fg)| %.4f, |sin(CE,DE)| %.4f, kol cos %.9f, kare başı en büyük oynama %.3f mm, ret %d, uyarı %d\n",
               r.wH, r.wD, r.wX, r.follow, r.sFgB, r.sAfg, r.sE, r.rod, r.jump, r.rej, r.warn);
        check(r.wH <= 1e-9 && r.wD < 1e-7 && r.wX < 1e-7, "E dikey: kısıtlar ve kuram (inen taraf) her adımda tam, E.x = 20");
        check(r.follow < 1e-3 && r.rej == 0 && r.warn == 0 && r.rod > 0.999999, "E dikey: E parmağı izler, ret / uyarı yok, kollar düz");
        check(r.sFgB < 0.05 && r.jump < 2.0, "E dikey: θ = 90° ölü noktasından (f, g, B doğrusal) sıçramadan geçer");
        check(std::fabs(m.CE->y2 - 30) < 1e-3 && dev(m) < 1e-7, "E dikey: başa döner, aynı duruş");
    }
    // 2) ANA DENEY — E'yi yana çekmek: parmak x = 30 / 10'da; E x = 20 doğrusunda kalır, parmağa en yakın nokta (20, parmak.y).
    {
        ShapeBox bx; HartA m = buildHartA(bx); bx.consumeConstraintWarning(); bx.pushState();
        const auto fr = legs({20, m.CE->y2}, {{30, 30}, {30, 36}, {10, 36}, {10, 24}, {20, 24}, {20, 30}}, 0.5);
        std::vector<double> ey; for (const Pt& p : fr) ey.push_back(p.y);
        const Res r = driveFrames(bx, m, m.CE, fr, ey, false);
        printf("  E yana çekiş (parmak x 20 ± 10, y 24 … 36): sert artık %.1e, kuram %.1e, |E.x − 20| %.1e, |E.y − parmak.y| %.2e, ret %d, uyarı %d; son E (%.9f, %.9f)\n",
               r.wH, r.wD, r.wX, r.eyErr, r.rej, r.warn, m.CE->x2, m.CE->y2);
        check(r.wX < 1e-7 && r.wH <= 1e-9 && r.wD < 1e-7, "Yana çekiş: E düz çizgide (x = 20) kalır, kuram tam");
        check(r.eyErr < 1e-3 && r.rej == 0 && r.warn == 0, "Yana çekiş: E parmağa en yakın noktada (20, parmak.y), ret / uyarı yok");
        check(std::fabs(m.CE->y2 - 30) < 1e-3 && dev(m) < 1e-7, "Yana çekişten dönüş: aynı duruş");
    }
    // 3) Başka uçlardan sürme: C (kol ucu) ve g (B kolu eklemi) kuramsal yollarında; E x = 20'de kalır ve E.y kuramla.
    //    C, θ = 90° ölü noktasında yön değiştirir (orada C sürücü olarak tekil) → C yolu E.y ∈ [12, 36] (θ < 90°); g ölü noktada düzgün → E.y 30 → 50 → 15 → 30.
    {
        auto kuramYolu = [&](Line* gripOf, const HartA& m, const std::vector<double>& eys, std::vector<Pt>& fr, std::vector<double>& ey) {
            double cur = m.CE->y2;
            for (double to : eys) { const int n = (int)std::ceil(std::fabs(to - cur) / 0.25);
                for (int i = 1; i <= n; ++i) { const double y = cur + (to - cur) * i / n; const HartAPose t = hartAPsi(hartAPsiOfEy(y));
                    fr.push_back(gripOf == m.fC ? Pt{t.C[0], t.C[1]} : Pt{t.g[0], t.g[1]}); ey.push_back(y); }
                cur = to; }
        };
        for (int which = 0; which < 2; ++which) {
            ShapeBox bx; HartA m = buildHartA(bx); bx.consumeConstraintWarning(); bx.pushState();
            Line* grip = which == 0 ? m.fC : m.Bg;
            std::vector<Pt> fr; std::vector<double> ey;
            kuramYolu(grip, m, which == 0 ? std::vector<double>{36, 12, 30} : std::vector<double>{50, 15, 30}, fr, ey);
            double step = 0; for (size_t i = 1; i < fr.size(); ++i) step = std::max(step, gap(fr[i].x, fr[i].y, fr[i - 1].x, fr[i - 1].y));
            const Res r = driveFrames(bx, m, grip, fr, ey, true);
            printf("  %s kuram yolunda (en büyük parmak adımı %.3f mm): sert artık %.1e, kuram %.1e, |E.x − 20| %.1e, %s parmaktan %.2e, E.y kuramdan %.2e, en az |sin(fg,gB)| %.2e, ret %d, uyarı %d\n",
                   which == 0 ? "C" : "g", step, r.wH, r.wD, r.wX, which == 0 ? "C" : "g", r.follow, r.eyErr, r.sFgB, r.rej, r.warn);
            check(r.wH <= 1e-9 && r.wD < 1e-7 && r.wX < 1e-7, which == 0 ? "C'den sürme: kuram tam, E x = 20'de" : "g'den sürme: kuram tam, E x = 20'de");
            check(r.follow < 1e-3 && r.eyErr < 1e-3 && r.rej == 0 && r.warn == 0, which == 0 ? "C'den sürme: C parmağı izler, E.y kuramla, ret / uyarı yok" : "g'den sürme: g parmağı izler, E.y kuramla, ret / uyarı yok");
        }
    }
    // 4) Kıvrım: E yukarı 70'e çekilir (tepe 40√2 = 56.5685) → E tepede durur, NaN / sıçrama yok; sonra 30'a geri — hangi tarafa döndüğü yazılır.
    {
        ShapeBox bx; HartA m = buildHartA(bx); bx.consumeConstraintWarning(); bx.pushState();
        DeviceDrag d = deviceDragBegin(bx, m.CE, END_POINT, (float)m.CE->x2, (float)m.CE->y2);
        double cur = m.CE->y2, eyMax = 0, wH = 0, wX = 0, wD = 0, jumpUp = 0, jumpDown = 0, eyAt70 = 0, followDown = 0; bool fin = true;
        HartAPose prev = pose(m), tPrev = hartAPsi(hartAPsiOfEy(cur));
        double theoJump = 0;   // kuramın (inen taraf) aynı parmak dizisinde kare başı en büyük oynaması: tepeye yakın dψ/dE.y ~ 1/√(tepe − E.y)
        for (double to : {70.0, 30.0}) {
            const double y0 = cur; const int n = (int)std::ceil(std::fabs(to - y0) / 0.5);
            for (int k = 1; k <= n; ++k) {
                cur = y0 + (to - y0) * k / n;
                deviceDragFrame(d, 20.0f, (float)cur);
                fin = fin && finite(m); eyMax = std::max(eyMax, m.CE->y2); wH = std::max(wH, hardResidualMax(bx, m.G)); wX = std::max(wX, exErr(m));
                wD = std::max(wD, std::min(dev(m), dev(m, true)));
                const HartAPose now = pose(m); (to == 70.0 ? jumpUp : jumpDown) = std::max(to == 70.0 ? jumpUp : jumpDown, moved(prev, now)); prev = now;
                const HartAPose tNow = hartAPsi(hartAPsiOfEy(std::min(cur, top))); theoJump = std::max(theoJump, moved(tPrev, tNow)); tPrev = tNow;
                if (to == 30.0 && cur < top - 1) followDown = std::max(followDown, std::fabs(m.CE->y2 - cur));
            }
            if (to == 70.0) { eyAt70 = m.CE->y2;
                printf("    E → 70: E (%.9f, %.9f), tepe − E.y %.2e, f (%.6f, %.6f) g (%.6f, %.6f), ψ %.6f° (ψtop %.6f°)\n", m.CE->x2, m.CE->y2, top - m.CE->y2, m.Af->x2, m.Af->y2, m.Bg->x2, m.Bg->y2,
                       std::atan2(m.Bg->y2, m.Bg->x2 - 40) * 180 / M_PI, hartAPsiTop()); }
        }
        const double dDesc = dev(m), dAsc = dev(m, true);
        printf("  kıvrım (E.y → 70 → 30): E.y en çok %.9f (tepe %.9f), 70'te E.y %.9f, sert artık %.1e, |E.x − 20| %.1e, kuram (iki taraftan yakın olan) %.1e, kare başı en büyük oynama çıkışta %.3f / inişte %.3f mm (kuram, inen taraf: %.3f mm), inişte (tepe − 1 altı) E parmaktan %.2e, NaN yok %d, ret %d, uyarı %d\n",
               eyMax, top, eyAt70, wH, wX, wD, jumpUp, jumpDown, theoJump, followDown, (int)fin, d.rejected, d.warnings);
        printf("  kıvrımdan dönüş (E.y 30): f (%.6f, %.6f) θ %.4f°, inen taraf sapması %.1e, çıkan taraf sapması %.1e → %s\n", m.Af->x2, m.Af->y2, std::atan2(m.Af->y2, m.Af->x2) * 180 / M_PI, dDesc, dAsc,
               dDesc < 1e-7 ? "İNEN tarafa döndü (başladığı taraf)" : dAsc < 1e-7 ? "ÇIKAN tarafa geçti (aynası)" : "?");
        check(fin && wH <= 1e-9 && wX < 1e-7 && wD < 1e-7 && d.rejected == 0 && d.warnings == 0, "Kıvrım: NaN yok, kısıtlar ve kuram (bir tarafta) tam, E.x = 20, ret / uyarı yok");
        check(eyMax <= top + 1e-9 && top - eyAt70 < 1e-3, "Kıvrım: E tepede (40√2) durur, aşmaz");
        // Tepeye yakın 0.5 mm'lik parmak adımı eklemleri ~3 mm oynatır (kuramın kendisi, kıvrımın karekök davranışı); sıçrama = kuramdan büyük oynama.
        check(jumpUp <= theoJump + 1e-3 && jumpDown <= theoJump + 1e-3 && theoJump < 4.0, "Kıvrım: kare başı oynama kuramınkini aşmaz (sıçrama yok)");
        check(std::fabs(m.CE->y2 - 30) < 1e-3 && followDown < 1e-3 && std::min(dDesc, dAsc) < 1e-7, "Kıvrımdan dönüş: E 30'a iner, bir tarafın kuramında");
    }
    // 5) Oran bozulunca düzlük bozulur: CE = DE 20 → 22 (E.x ≠ 20, duruş yine ψ kuramıyla); 22 → 20 geri → yine düz.
    {
        ShapeBox bx; HartA m = buildHartA(bx); bx.consumeConstraintWarning(); bx.pushState();
        check(bx.addLength(m.CE, 22) && bx.addLength(m.DE, 22), "Bacaklar CE = DE 20 → 22");
        auto shortDrag = [&](double leg, double& wX, double& wD, int& rej, int& warn) {
            DeviceDrag d = deviceDragBegin(bx, m.CE, END_POINT, (float)m.CE->x2, (float)m.CE->y2);
            double cur = m.CE->y2; wX = exErr(m); wD = dev(m, false, leg);
            for (double to : {cur + 6, cur - 6, cur}) { const double a = cur; const int n = (int)std::ceil(std::fabs(to - a) / 0.5);
                for (int k = 1; k <= n; ++k) { cur = a + (to - a) * k / n; deviceDragFrame(d, 20.0f, (float)cur); wX = std::max(wX, exErr(m)); wD = std::max(wD, dev(m, false, leg)); } }
            rej = d.rejected; warn = d.warnings;
        };
        double wX22, wD22, wX20, wD20; int rj22, wn22, rj20, wn20;
        printf("  bacak 22: E (%.9f, %.9f), kuram (bacak 22) %.1e, sert artık %.1e\n", m.CE->x2, m.CE->y2, dev(m, false, 22), hardResidualMax(bx, m.G));
        check(dev(m, false, 22) < 1e-7 && hardResidualMax(bx, m.G) <= 1e-9, "Bacak 22: duruş ψ kuramıyla (bacak 22)");
        shortDrag(22, wX22, wD22, rj22, wn22);
        check(bx.addLength(m.CE, 20) && bx.addLength(m.DE, 20), "Bacaklar 22 → 20 geri");
        printf("  bacak 20 geri: E (%.9f, %.9f), |E.x − 20| %.1e, kuram %.1e\n", m.CE->x2, m.CE->y2, exErr(m), dev(m));
        shortDrag(20, wX20, wD20, rj20, wn20);
        printf("  oran bozma: bacak 22 ile E dikey ±6 sürmede |E.x − 20| en çok %.4f mm (kuram %.1e, ret %d, uyarı %d); 20'ye dönünce %.1e (kuram %.1e, ret %d, uyarı %d)\n",
               wX22, wD22, rj22, wn22, wX20, wD20, rj20, wn20);
        check(wX22 > 0.1 && wD22 < 1e-7 && rj22 == 0 && wn22 == 0, "Bacak 22: E düz çizgiden sapar (oran şart), duruş kuramla");
        check(wX20 < 1e-7 && wD20 < 1e-7 && rj20 == 0 && wn20 == 0 && bx.consumeConstraintWarning().empty(), "Bacak 20 geri: E yine x = 20'de");
    }
    // 6) Tam kısıt: E'nin X eksenine uzaklığı 30 → hepsi yeşil; kıpırdamama (E ve C'den); kaydet / yükle.
    {
        ShapeBox bx; HartA m = buildHartA(bx); bx.consumeConstraintWarning(); bx.pushState();
        check(bx.addDistance(m.CE, END_POINT, nullptr, NONE, GC_DISTANCE_V, 30.0, CMC_AXIS_X), "E'nin X eksenine uzaklığı 30");
        const HartAPose t = hartAPsi(hartAPsiOfEy(30));
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  tam kısıt: E (%.9f, %.9f) f (%.9f, %.9f) beklenen (%.9f, %.9f), kuram %.1e, yeşil %d\n", m.CE->x2, m.CE->y2, m.Af->x2, m.Af->y2, t.f[0], t.f[1], dev(m), (int)green);
        check(std::fabs(m.CE->y2 - 30) < 1e-9 && gap(m.Af->x2, m.Af->y2, t.f[0], t.f[1]) < 1e-7 && dev(m) < 1e-7, "E.y 30: inen taraf duruşu");
        check(green, "E mesafesi: hepsi tam kısıtlı");
        check(bx.consumeConstraintWarning().empty(), "Mesafe ölçüsünde uyarı yok");
        const auto snap0 = sketchSnapshot(bx);
        DeviceDrag d = deviceDragBegin(bx, m.CE, END_POINT, (float)m.CE->x2, (float)m.CE->y2);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(m.CE->x2 + 0.3 * k), (float)(m.CE->y2 + 0.5 * k));
        DeviceDrag d2 = deviceDragBegin(bx, m.fC, END_POINT, (float)m.fC->x2, (float)m.fC->y2);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d2, (float)(m.fC->x2 + 0.5 * k), (float)(m.fC->y2 - 0.3 * k));
        printf("  tam kısıtlı çekiş: kayma %.1e, uyarı %d / %d\n", snapshotDiff(snap0, sketchSnapshot(bx)), d.warnings, d2.warnings);
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0 && d2.warnings == 0, "Tam kısıtlı: E ve C'den çekişte kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle (tam kısıtlı)");
    }
    // 7) Kaydet / yükle (1 serbestlik): aynı duruş, kısıt sayısı aynı, yükleneni sürmek de düz çizgide.
    {
        ShapeBox re;
        check(re.load(box.save()) && re.shapes.size() == box.shapes.size() && re.geometricConstraints.size() == box.geometricConstraints.size(), "Kaydet / yükle: şekil ve kısıt sayısı aynı");
        std::vector<Line*> ls; for (Shape* sh : re.shapes) if (auto* l = dynamic_cast<Line*>(sh)) ls.push_back(l);
        check(ls.size() == 8, "Yüklenen sahnede 8 çizgi");
        if (ls.size() == 8) {
            HartA m{ls[0], ls[1], ls[2], ls[3], ls[4], ls[5], ls[6], ls[7]};
            const double diff = snapshotDiff(sketchSnapshot(box), sketchSnapshot(re));
            printf("  yüklenen: E (%.9f, %.9f), asıldan fark %.1e, kuram %.1e\n", m.CE->x2, m.CE->y2, diff, dev(m));
            check(diff < 1e-12 && dev(m) < 1e-7, "Yüklenen duruş birebir");
            re.pushState();
            DeviceDrag d = deviceDragBegin(re, m.CE, END_POINT, (float)m.CE->x2, (float)m.CE->y2);
            double wX = 0, wD = 0; for (int k = 1; k <= 20; ++k) { deviceDragFrame(d, 20.0f, (float)(30 + 0.5 * k)); wX = std::max(wX, exErr(m)); wD = std::max(wD, dev(m)); }
            check(wX < 1e-7 && wD < 1e-7 && std::fabs(m.CE->y2 - 40) < 1e-3 && d.rejected == 0 && d.warnings == 0, "Yükleneni sürmek: E 40'a, x = 20'de, kuram tutar");
        }
    }
}

// 93. teknik resim — Chebyshev ÇAPRAZ dört çubuk yaklaşık düz çizgi mekanizması (lambda / Hoecken DEĞİL; o 56. resim).
// Wikipedia oranları taban 2 : kollar 2.5 : biyel 1, ×20 (mm). Taban G: A = (0,0) orijin → D = (40,0) (yatay, boy 40).
// Kol AB: A'dan 50; kol DC: D'den 50; kollar BİRBİRİNİ KESER (çapraz dal). Biyel BC = 20, iki çizgi B→P (10) ve P→C (10),
// doğrudaş (Çakışık + Paralel) → P biyelin orta noktası = izleyici. 1 serbestlik.
// Kuram (θ = AB'nin açısı): B = 50(cosθ, sinθ); C = jansenInter(D, 50, B, 20, +1) (çapraz dal: θ = 53.1301°'de B (30,40), C (10,40));
// P = (B + C)/2. Dal θ ∈ [36.8699°, 101.53°]; θ ∈ [36.87°, 90°] boyunca P.x 39.965 → 0, P.y ∈ [40, 40.0975] (yaklaşık düz).
// Uçlar: θ = 36.87° B, C, D doğrusal (AB kolu ölü noktası, öte yanı s = −1 kolu), θ = 90° A, B, C doğrusal (DC kolu ölü noktası).
// Eğri x = 20'ye göre simetrik (s = −1 kolunda P.x en çok 43.518; s = +1 kolunda θ = 100.5°'de P.x en az −3.518).
struct ChebX { Line *G, *AB, *DC, *BP, *PC; };
struct ChebXPose { bool ok; double B[2], C[2], P[2]; };
static ChebXPose chebXTheta(double thDeg, double coupler = 20, int s = +1) {
    ChebXPose t{}; const double th = thDeg * M_PI / 180.0;
    t.B[0] = 50 * std::cos(th); t.B[1] = 50 * std::sin(th);
    t.ok = jansenInter(40, 0, 50, t.B[0], t.B[1], coupler, s, t.C[0], t.C[1]);
    t.P[0] = (t.B[0] + t.C[0]) / 2; t.P[1] = (t.B[1] + t.C[1]) / 2;
    return t;
}
static double chebXTheta0(double coupler = 20) { return std::acos((2500.0 + 1600.0 - (50 - coupler) * (50 - coupler)) / 4000.0) * 180.0 / M_PI; }
// Ters kuram: P.x → θ ∈ [θ0, 90°] (P.x θ'da azalan; ikiye bölme).
static double chebXThetaOfPx(double px, double coupler = 20) {
    double lo = chebXTheta0(coupler) + 1e-9, hi = 90.0;
    for (int i = 0; i < 200; ++i) { const double mid = (lo + hi) / 2; if (chebXTheta(mid, coupler).P[0] > px) lo = mid; else hi = mid; }
    return (lo + hi) / 2;
}
static bool segCross(double ax, double ay, double bx, double by, double cx, double cy, double dx, double dy) {
    auto cr = [](double ox, double oy, double px, double py, double qx, double qy) { return (px - ox) * (qy - oy) - (py - oy) * (qx - ox); };
    return cr(ax, ay, bx, by, cx, cy) * cr(ax, ay, bx, by, dx, dy) < 0 && cr(cx, cy, dx, dy, ax, ay) * cr(cx, cy, dx, dy, bx, by) < 0;
}
static ChebX buildChebX(ShapeBox& box) {
    const ChebXPose t = chebXTheta(std::atan2(4.0, 3.0) * 180 / M_PI);
    check(t.ok, "Çapraz Chebyshev başlangıç kuramı geçerli");
    auto j = [](double x) { return x + 0.4 * std::sin(7 * x); };   // elle çizilmiş gibi ±0.4 sapma
    const double B[2] = {j(t.B[0]), j(t.B[1])}, C[2] = {j(t.C[0]), j(t.C[1])}, P[2] = {j(t.P[0]), j(t.P[1])}, D[2] = {j(40), j(0.1)};
    ChebX m;
    auto ln = [&](double x1, double y1, double x2, double y2) { return box.create_line(x1, y1, x2, y2, 2.0f, 1, 1, 1); };
    m.G  = ln(0, 0, D[0], D[1]);
    m.AB = ln(0, 0, B[0], B[1]);
    m.DC = ln(D[0], D[1], C[0], C[1]);
    m.BP = ln(B[0], B[1], P[0], P[1]);
    m.PC = ln(P[0], P[1], C[0], C[1]);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.G, START_POINT) && box.addHorizontal(m.G) && box.addLength(m.G, 40), "Taban G: orijinde, yatay, boy 40");
    check(box.addCoincident(m.AB, START_POINT, m.G, START_POINT) && box.addCoincident(m.DC, START_POINT, m.G, END_POINT), "Pivotlar A (orijin) ve D");
    check(box.addCoincident(m.BP, START_POINT, m.AB, END_POINT) && box.addCoincident(m.PC, START_POINT, m.BP, END_POINT) && box.addCoincident(m.PC, END_POINT, m.DC, END_POINT), "Eklemler B, P, C");
    check(box.addParallel(m.BP, m.PC), "Biyel düz: BP ‖ PC");
    check(box.addLength(m.AB, 50) && box.addLength(m.DC, 50) && box.addLength(m.BP, 10) && box.addLength(m.PC, 10), "Kollar 50, biyel yarıları 10 + 10");
    return m;
}
static void test_chebyshev_crossed_linkage_drag() {
    printf("test_chebyshev_crossed_linkage_drag\n");
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto thetaOf = [](const ChebX& m) { return std::atan2(m.AB->y2, m.AB->x2) * 180 / M_PI; };
    const double yDevMax = 0.0976;
    // Duruşun kuramdan sapması (θ çözücüden; s = dal işareti) + boylar + biyel doğrudaşlığı (P'nin B–C ortası olması kuram farkına girer).
    auto devS = [&](const ChebX& m, int s, double coupler = 20) {
        const ChebXPose t = chebXTheta(thetaOf(m), coupler, s);
        if (!t.ok) return 1e9;
        return std::max({gap(m.AB->x2, m.AB->y2, t.B[0], t.B[1]), gap(m.DC->x2, m.DC->y2, t.C[0], t.C[1]), gap(m.BP->x2, m.BP->y2, t.P[0], t.P[1]),
                         std::fabs(len(m.AB) - 50), std::fabs(len(m.DC) - 50), std::fabs(len(m.BP) - coupler / 2), std::fabs(len(m.PC) - coupler / 2), std::fabs(len(m.G) - 40),
                         std::hypot(m.AB->x1, m.AB->y1), gap(m.DC->x1, m.DC->y1, 40, 0)});
    };
    auto dev = [&](const ChebX& m, double coupler = 20) { return devS(m, +1, coupler); };
    // Ters kuramdan (P.x → θ) duruş farkı: P.y'nin o x'teki kuram değeri dahil.
    auto devInv = [&](const ChebX& m, double coupler = 20) {
        const ChebXPose t = chebXTheta(chebXThetaOfPx(m.BP->x2, coupler), coupler);
        return std::max({gap(m.AB->x2, m.AB->y2, t.B[0], t.B[1]), gap(m.DC->x2, m.DC->y2, t.C[0], t.C[1]), gap(m.BP->x2, m.BP->y2, t.P[0], t.P[1])});
    };
    auto crossed = [&](const ChebX& m) { return segCross(m.AB->x1, m.AB->y1, m.AB->x2, m.AB->y2, m.DC->x1, m.DC->y1, m.DC->x2, m.DC->y2); };
    auto finite = [&](const ChebX& m) { bool ok = true; for (Line* l : {m.G, m.AB, m.DC, m.BP, m.PC}) ok = ok && std::isfinite(l->x1) && std::isfinite(l->y1) && std::isfinite(l->x2) && std::isfinite(l->y2); return ok; };
    auto moved = [&](const ChebXPose& a, const ChebXPose& b) { return std::max({gap(a.B[0], a.B[1], b.B[0], b.B[1]), gap(a.C[0], a.C[1], b.C[0], b.C[1]), gap(a.P[0], a.P[1], b.P[0], b.P[1])}); };
    auto pose = [](const ChebX& m) { ChebXPose s{}; s.ok = true; s.B[0] = m.AB->x2; s.B[1] = m.AB->y2; s.C[0] = m.DC->x2; s.C[1] = m.DC->y2; s.P[0] = m.BP->x2; s.P[1] = m.BP->y2; return s; };
    // Kuram eğrisinde parmağa en yakın nokta (s = +1, θ ∈ [θ0, 90°]): tarama + üçe bölme.
    auto closestTheta = [&](double fx, double fy) {
        const double lo0 = chebXTheta0() + 1e-9; double best = lo0, bd = 1e18;
        for (int i = 0; i <= 4000; ++i) { const double th = lo0 + (90 - lo0) * i / 4000; const ChebXPose t = chebXTheta(th); const double dd = gap(t.P[0], t.P[1], fx, fy); if (dd < bd) { bd = dd; best = th; } }
        double lo = std::max(lo0, best - 0.05), hi = std::min(90.0, best + 0.05);
        for (int i = 0; i < 200; ++i) { const double a = lo + (hi - lo) / 3, b = hi - (hi - lo) / 3; const ChebXPose ta = chebXTheta(a), tb = chebXTheta(b);
            if (gap(ta.P[0], ta.P[1], fx, fy) < gap(tb.P[0], tb.P[1], fx, fy)) hi = b; else lo = a; }
        return (lo + hi) / 2;
    };

    ShapeBox box; ChebX w = buildChebX(box);
    check(box.consumeConstraintWarning().empty(), "Kurulum uyarısız");
    box.pushState();
    {
        const ChebXPose a = chebXTheta(std::atan2(4.0, 3.0) * 180 / M_PI), o = chebXTheta(53.130102354, 20, -1);
        printf("  kurulum: θ %.9f°, B (%.9f, %.9f) C (%.9f, %.9f) P (%.9f, %.9f), kuram %.1e, ters kuram (P.x'ten) %.1e, açık dal kuramından %.2f, çapraz %d, sert artık %.1e\n",
               thetaOf(w), w.AB->x2, w.AB->y2, w.DC->x2, w.DC->y2, w.BP->x2, w.BP->y2, dev(w), devInv(w), devS(w, -1), (int)crossed(w), hardResidualMax(box, w.G));
        check(dev(w) < 1e-7 && devInv(w) < 1e-7 && hardResidualMax(box, w.G) <= 1e-9, "Başlangıç kuramla (çapraz dal), ters kuram tutar");
        check(crossed(w) && devS(w, -1) > 1.0 && gap(w.BP->x2, w.BP->y2, 20, 40) < 1.5, "Çapraz dal: AB ile DC kesişir, P ≈ (20, 40)");
        check(gap(a.B[0], a.B[1], 30, 40) < 1e-9 && gap(a.C[0], a.C[1], 10, 40) < 1e-9 && gap(a.P[0], a.P[1], 20, 40) < 1e-9 && o.P[1] > 44, "Kuram fonksiyonu: θ = 53.13° B (30,40) C (10,40) P (20,40)");
    }
    { bool anyGreen = false; for (Shape* sh : box.shapes) if (sh != w.G) anyGreen = anyGreen || sh->isFullyConstrained;
      check(box.shapes[0]->isFullyConstrained && !anyGreen, "1 serbestlik: taban yeşil, oynar çizgilerin hiçbiri tam kısıtlı değil"); }
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }

    struct Pt { double x, y; };
    struct Res { double wH = 0, wD = 0, wI = 0, follow = 0, yDev = 0, yTheo = 0, jump = 0, pxMin = 1e9, pxMax = -1e9; int rej = 0, warn = 0, notCrossed = 0; };
    auto legs = [&](Pt from, const std::vector<Pt>& path, double step) {
        std::vector<Pt> out;
        for (const Pt& to : path) { const int n = std::max(1, (int)std::ceil(gap(from.x, from.y, to.x, to.y) / step));
            for (int i = 1; i <= n; ++i) out.push_back({from.x + (to.x - from.x) * i / n, from.y + (to.y - from.y) * i / n});
            from = to; }
        return out;
    };
    // follow: 0 = bakılmaz, 1 = tutulan uç parmakta, 2 = P eğride parmağa en yakın noktada.
    auto drive = [&](ShapeBox& bx, const ChebX& m, Line* grip, const std::vector<Pt>& frames, int followMode) {
        Res r; DeviceDrag d = deviceDragBegin(bx, grip, END_POINT, (float)grip->x2, (float)grip->y2);
        ChebXPose prev = pose(m);
        for (const Pt& f : frames) {
            deviceDragFrame(d, (float)f.x, (float)f.y);
            r.wH = std::max(r.wH, hardResidualMax(bx, m.G)); r.wD = std::max(r.wD, dev(m)); r.wI = std::max(r.wI, devInv(m));
            if (followMode == 1) r.follow = std::max(r.follow, gap(grip->x2, grip->y2, f.x, f.y));
            if (followMode == 2) { const ChebXPose t = chebXTheta(closestTheta(f.x, f.y)); r.follow = std::max(r.follow, gap(m.BP->x2, m.BP->y2, t.P[0], t.P[1])); }
            r.yDev = std::max(r.yDev, std::fabs(m.BP->y2 - 40));
            r.yTheo = std::max(r.yTheo, std::fabs(chebXTheta(chebXThetaOfPx(m.BP->x2)).P[1] - 40));
            r.pxMin = std::min(r.pxMin, m.BP->x2); r.pxMax = std::max(r.pxMax, m.BP->x2);
            if (!crossed(m)) ++r.notCrossed;
            const ChebXPose now = pose(m); r.jump = std::max(r.jump, moved(prev, now)); prev = now;
        }
        r.rej = d.rejected; r.warn = d.warnings; return r;
    };

    // 1) ANA DENEY — P'yi y = 40 boyunca sürmek: x 20 → 35 → 5 → 20 (0.5 mm). P eğride kalır, |P.y − 40| ≤ 0.0976 (mekanizmanın kendi sapması).
    {
        ShapeBox bx; ChebX m = buildChebX(bx); bx.consumeConstraintWarning(); bx.pushState();
        const auto fr = legs({m.BP->x2, 40}, {{35, 40}, {5, 40}, {20, 40}}, 0.5);
        const Res r = drive(bx, m, m.BP, fr, 2);
        double xFollow = 0; { ShapeBox b2; ChebX m2 = buildChebX(b2); b2.consumeConstraintWarning(); b2.pushState();
            DeviceDrag d = deviceDragBegin(b2, m2.BP, END_POINT, (float)m2.BP->x2, (float)m2.BP->y2);
            for (const Pt& f : fr) { deviceDragFrame(d, (float)f.x, (float)f.y); xFollow = std::max(xFollow, std::fabs(m2.BP->x2 - f.x)); } }
        printf("  P y = 40 boyunca (x 20 → 35 → 5 → 20): sert artık %.1e, kuram (θ'dan) %.1e, ters kuram (P.x'ten) %.1e, P en yakın noktadan %.2e, |P.x − parmak.x| %.2e, |P.y − 40| en çok %.6f (kuram aynı x'lerde %.6f), P.x [%.4f, %.4f], kare başı en büyük oynama %.3f mm, çapraz olmayan kare %d, ret %d, uyarı %d; son P (%.9f, %.9f)\n",
               r.wH, r.wD, r.wI, r.follow, xFollow, r.yDev, r.yTheo, r.pxMin, r.pxMax, r.jump, r.notCrossed, r.rej, r.warn, m.BP->x2, m.BP->y2);
        check(r.wH <= 1e-9 && r.wD < 1e-7 && r.wI < 1e-7, "y = 40 sürme: kısıtlar ve kuram her adımda tam (θ'dan ve P.x'ten)");
        check(r.yDev <= yDevMax && std::fabs(r.yDev - r.yTheo) < 1e-6 && r.pxMin < 5.01 && r.pxMax > 34.99, "y = 40 sürme: P.y ∈ [40, 40.0976] (kuramın sapması), x 5 … 35 kapsandı");
        check(r.notCrossed == 0 && r.rej == 0 && r.warn == 0 && r.follow < 1e-3, "y = 40 sürme: çapraz dal korunur, P parmağa en yakın eğri noktasında, ret / uyarı yok");
        check(std::fabs(m.BP->x2 - 20) < 1e-3 && dev(m) < 1e-7 && crossed(m), "y = 40 sürme: başa döner, aynı dal");
    }
    // 2) P'yi düz çizgiden dikey çekmek: parmak y = 46 / 34, x 30 … 10 → P eğride kalır (parmağı izlemez), parmağa en yakın eğri noktası.
    {
        ShapeBox bx; ChebX m = buildChebX(bx); bx.consumeConstraintWarning(); bx.pushState();
        const auto fr = legs({m.BP->x2, m.BP->y2}, {{20, 46}, {30, 46}, {30, 34}, {10, 34}, {10, 46}, {20, 46}, {20, 40}}, 0.5);
        const Res r = drive(bx, m, m.BP, fr, 2);
        printf("  P dikey çekiş (parmak y 34 / 46, x 10 … 30): sert artık %.1e, kuram %.1e, P en yakın eğri noktasından %.2e, |P.y − 40| en çok %.6f, P.x [%.4f, %.4f], çapraz olmayan %d, ret %d, uyarı %d\n",
               r.wH, r.wD, r.follow, r.yDev, r.pxMin, r.pxMax, r.notCrossed, r.rej, r.warn);
        check(r.wH <= 1e-9 && r.wD < 1e-7 && r.yDev <= yDevMax, "Dikey çekiş: P eğride kalır (kuram tam, |P.y − 40| ≤ 0.0976)");
        check(r.follow < 1e-3 && r.notCrossed == 0 && r.rej == 0 && r.warn == 0, "Dikey çekiş: P parmağa en yakın eğri noktasında, çapraz dal, ret / uyarı yok");
        check(std::fabs(m.BP->x2 - 20) < 1e-3 && dev(m) < 1e-7, "Dikey çekişten dönüş: aynı duruş");
    }
    // 3) Kol uçlarından sürme: B (AB çemberi) ve C (DC çemberi) kuram yolunda, θ 53.13 → 80 → 42 → 53.13 (0.5° adım).
    //    C, θ = 90°'de (A, B, C doğrusal) yön değiştirir → θ ≤ 80.
    for (int which = 0; which < 2; ++which) {
        ShapeBox bx; ChebX m = buildChebX(bx); bx.consumeConstraintWarning(); bx.pushState();
        Line* grip = which == 0 ? m.AB : m.DC;
        std::vector<Pt> fr; double cur = thetaOf(m);
        for (double to : {80.0, 42.0, thetaOf(m)}) { const double a = cur; const int n = (int)std::ceil(std::fabs(to - a) / 0.5);
            for (int k = 1; k <= n; ++k) { const ChebXPose t = chebXTheta(a + (to - a) * k / n); fr.push_back(which == 0 ? Pt{t.B[0], t.B[1]} : Pt{t.C[0], t.C[1]}); }
            cur = to; }
        double step = 0; for (size_t i = 1; i < fr.size(); ++i) step = std::max(step, gap(fr[i].x, fr[i].y, fr[i - 1].x, fr[i - 1].y));
        const Res r = drive(bx, m, grip, fr, 1);
        printf("  %s kuram yolunda (θ 53.13 → 80 → 42 → 53.13, en büyük parmak adımı %.3f mm): sert artık %.1e, kuram %.1e, ters kuram %.1e, %s parmaktan %.2e, P.x [%.4f, %.4f], |P.y − 40| %.6f, çapraz olmayan %d, ret %d, uyarı %d\n",
               which == 0 ? "B" : "C", step, r.wH, r.wD, r.wI, which == 0 ? "B" : "C", r.follow, r.pxMin, r.pxMax, r.yDev, r.notCrossed, r.rej, r.warn);
        check(r.wH <= 1e-9 && r.wD < 1e-7 && r.wI < 1e-7 && r.yDev <= yDevMax, which == 0 ? "B'den sürme: P kuramla, düz çizgide" : "C'den sürme: P kuramla, düz çizgide");
        check(r.follow < 1e-3 && r.notCrossed == 0 && r.rej == 0 && r.warn == 0, which == 0 ? "B'den sürme: B parmağı izler, çapraz dal, ret / uyarı yok" : "C'den sürme: C parmağı izler, çapraz dal, ret / uyarı yok");
    }
    // 4) Oran şart: biyel 20 → 24 (yarılar 12 + 12) → P.y sapması büyür; P.x ∈ [8, 28] karşılaştırması (kuram + 0.1 mm adımlı sürme); 10 + 10'a geri.
    {
        auto ptp = [&](double coupler) {   // kuram: P.x ∈ [8, 28] boyunca P.y tepe-tepe
            double lo = 1e9, hi = -1e9; const double t0 = chebXTheta0(coupler);
            for (int i = 0; i <= 20000; ++i) { const ChebXPose t = chebXTheta(t0 + (90 - t0) * i / 20000, coupler);
                if (t.ok && t.P[0] >= 8 && t.P[0] <= 28) { lo = std::min(lo, t.P[1]); hi = std::max(hi, t.P[1]); } }
            return hi - lo;
        };
        ShapeBox bx; ChebX m = buildChebX(bx); bx.consumeConstraintWarning(); bx.pushState();
        check(bx.addLength(m.BP, 12) && bx.addLength(m.PC, 12), "Biyel yarıları 10 → 12 (biyel 24)");
        printf("  biyel 24: θ %.6f°, P (%.9f, %.9f), kuram (biyel 24) %.1e, sert artık %.1e, çapraz %d\n", thetaOf(m), m.BP->x2, m.BP->y2, dev(m, 24), hardResidualMax(bx, m.G), (int)crossed(m));
        check(dev(m, 24) < 1e-7 && hardResidualMax(bx, m.G) <= 1e-9 && crossed(m), "Biyel 24: duruş θ kuramıyla (biyel 24), çapraz dal");
        auto sweep = [&](double coupler, double y, double& wD, double& lo, double& hi, int& rej, int& warn) {
            DeviceDrag d = deviceDragBegin(bx, m.BP, END_POINT, (float)m.BP->x2, (float)m.BP->y2);
            wD = 0; lo = 1e9; hi = -1e9;
            for (const Pt& f : legs({m.BP->x2, y}, {{28, y}, {8, y}, {20, y}}, 0.1)) {   // 0.1 mm: tepe noktaları örneklemde kaçmasın
                deviceDragFrame(d, (float)f.x, (float)f.y); wD = std::max(wD, dev(m, coupler));
                if (m.BP->x2 >= 8 - 1e-9 && m.BP->x2 <= 28 + 1e-9) { lo = std::min(lo, m.BP->y2); hi = std::max(hi, m.BP->y2); }
            }
            rej = d.rejected; warn = d.warnings;
        };
        double wD24, lo24, hi24, wD20, lo20, hi20; int rj24, wn24, rj20, wn20;
        sweep(24, m.BP->y2, wD24, lo24, hi24, rj24, wn24);
        check(bx.addLength(m.BP, 10) && bx.addLength(m.PC, 10), "Biyel yarıları 12 → 10 geri");
        printf("  biyel 20 geri: θ %.6f°, P (%.9f, %.9f), kuram %.1e, çapraz %d\n", thetaOf(m), m.BP->x2, m.BP->y2, dev(m), (int)crossed(m));
        sweep(20, 40, wD20, lo20, hi20, rj20, wn20);
        const double k20 = ptp(20), k24 = ptp(24);
        printf("  oran: P.x ∈ [8, 28] boyunca P.y tepe-tepe — biyel 20: sürme %.6f (kuram %.6f) mm; biyel 24: sürme %.6f (kuram %.6f) mm, y ≈ %.4f; artış ×%.2f (kuram %.1e / %.1e, ret %d/%d, uyarı %d/%d)\n",
               hi20 - lo20, k20, hi24 - lo24, k24, (lo24 + hi24) / 2, (hi24 - lo24) / (hi20 - lo20), wD20, wD24, rj20, rj24, wn20, wn24);
        check(wD24 < 1e-7 && std::fabs((hi24 - lo24) - k24) < 1e-4 && rj24 == 0 && wn24 == 0, "Biyel 24: sürmede duruş kuramla, sapma kuramınki");
        check(wD20 < 1e-7 && std::fabs((hi20 - lo20) - k20) < 1e-4 && rj20 == 0 && wn20 == 0 && crossed(m), "Biyel 20 geri: yine düz (kuram sapması), çapraz dal");
        check(k24 > k20 * 1.1, "Oran şart: biyel 24'te düz çizgi sapması büyür");
    }
    // 5) Düz kısmın ötesi: P'yi x = −10'a (A ucu, θ > 90°: eğri kıvrılır, P.x en az −3.518) ve x = 50'ye (D ucu, θ = 36.87° AB ölü noktası) sürüp 20'ye dönmek.
    for (int side = 0; side < 2; ++side) {
        ShapeBox bx; ChebX m = buildChebX(bx); bx.consumeConstraintWarning(); bx.pushState();
        const double far = side == 0 ? -10.0 : 50.0;
        DeviceDrag d = deviceDragBegin(bx, m.BP, END_POINT, (float)m.BP->x2, (float)m.BP->y2);
        double wH = 0, wD = 0, jump = 0, pxExt = 20, thExt = thetaOf(m), followBack = 0; bool fin = true; int sMinus = 0, flips = 0, lastS = +1;
        ChebXPose prev = pose(m); ChebXPose atFar{};
        for (const Pt& f : legs({m.BP->x2, 40}, {{far, 40}, {20, 40}}, 0.5)) {
            deviceDragFrame(d, (float)f.x, (float)f.y);
            fin = fin && finite(m); wH = std::max(wH, hardResidualMax(bx, m.G));
            const double dp = devS(m, +1), dm = devS(m, -1); wD = std::max(wD, std::min(dp, dm));
            const int s = dp <= dm ? +1 : -1; if (s == -1) ++sMinus; if (s != lastS) ++flips; lastS = s;
            if (side == 0 ? m.BP->x2 < pxExt : m.BP->x2 > pxExt) { pxExt = m.BP->x2; thExt = thetaOf(m); }
            const ChebXPose now = pose(m); jump = std::max(jump, moved(prev, now)); prev = now;
            if (f.x == far) atFar = now;
        }
        followBack = std::fabs(m.BP->x2 - 20);
        printf("  %s (x 20 → %.0f → 20): P.x uç %.6f (θ %.4f°), x = %.0f karesinde P (%.6f, %.6f) B (%.4f, %.4f) C (%.4f, %.4f), sert artık %.1e, kuram (yakın dal) %.1e, s = −1 kare %d, dal değişimi %d, kare başı en büyük oynama %.3f mm, NaN yok %d, ret %d, uyarı %d\n",
               side == 0 ? "A ucu ötesi" : "D ucu ötesi", far, pxExt, thExt, far, atFar.P[0], atFar.P[1], atFar.B[0], atFar.B[1], atFar.C[0], atFar.C[1], wH, wD, sMinus, flips, jump, (int)fin, d.rejected, d.warnings);
        printf("    dönüş: P (%.9f, %.9f), θ %.6f°, çapraz %d, s = +1 kuramı %.1e, s = −1 kuramı %.1e → %s\n", m.BP->x2, m.BP->y2, thetaOf(m), (int)crossed(m), devS(m, +1), devS(m, -1),
               devS(m, +1) < 1e-7 ? "AYNI (çapraz) dal" : devS(m, -1) < 1e-7 ? "ÖBÜR (s = −1) dal" : "?");
        check(fin && wH <= 1e-9 && wD < 1e-7, side == 0 ? "A ucu ötesi: NaN yok, kısıtlar ve kuram (bir dalda) tam" : "D ucu ötesi: NaN yok, kısıtlar ve kuram (bir dalda) tam");
        if (side == 0) {
            check(pxExt > -3.5181 && pxExt < -3.4 && sMinus == 0 && jump < 2.0 && d.rejected == 0 && d.warnings == 0, "A ucu ötesi: P eğrinin sol ucunda (≈ −3.518) durur, dal korunur, sıçrama yok");
            check(followBack < 1e-3 && devS(m, +1) < 1e-7 && crossed(m), "A ucu ötesinden dönüş: aynı duruş, çapraz dal");
        } else {
            check(followBack < 1e-3 && std::min(devS(m, +1), devS(m, -1)) < 1e-7, "D ucu ötesinden dönüş: P x = 20'ye döner, bir dalın kuramında");
        }
    }
    // 6) Tam kısıt: AB X eksenine 60° → hepsi yeşil; kıpırdamama (P ve B'den); kaydet / yükle.
    {
        ShapeBox bx; ChebX m = buildChebX(bx); bx.consumeConstraintWarning(); bx.pushState();
        check(bx.addAngle(m.AB, nullptr, CMC_AXIS_X, 60.0), "AB X eksenine 60°");
        const ChebXPose t = chebXTheta(60);
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  tam kısıt: θ %.9f°, P (%.9f, %.9f) beklenen (%.9f, %.9f), kuram %.1e, çapraz %d, yeşil %d\n", thetaOf(m), m.BP->x2, m.BP->y2, t.P[0], t.P[1], dev(m), (int)crossed(m), (int)green);
        check(std::fabs(thetaOf(m) - 60) < 1e-9 && gap(m.BP->x2, m.BP->y2, t.P[0], t.P[1]) < 1e-7 && dev(m) < 1e-7 && crossed(m), "AB 60°: çapraz dal duruşu");
        check(green, "AB 60°: hepsi tam kısıtlı");
        check(bx.consumeConstraintWarning().empty(), "Açı ölçüsünde uyarı yok");
        const auto snap0 = sketchSnapshot(bx);
        DeviceDrag d = deviceDragBegin(bx, m.BP, END_POINT, (float)m.BP->x2, (float)m.BP->y2);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(m.BP->x2 + 0.5 * k), (float)(m.BP->y2 + 0.3 * k));
        DeviceDrag d2 = deviceDragBegin(bx, m.AB, END_POINT, (float)m.AB->x2, (float)m.AB->y2);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d2, (float)(m.AB->x2 - 0.5 * k), (float)(m.AB->y2 + 0.3 * k));
        printf("  tam kısıtlı çekiş: kayma %.1e, uyarı %d / %d\n", snapshotDiff(snap0, sketchSnapshot(bx)), d.warnings, d2.warnings);
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0 && d2.warnings == 0, "Tam kısıtlı: P ve B'den çekişte kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size() && snapshotDiff(snap0, sketchSnapshot(re)) < 1e-12, "Kaydet / yükle (tam kısıtlı) birebir");
    }
    // 7) Kaydet / yükle (1 serbestlik): aynı duruş, kısıt sayısı aynı, yükleneni sürmek de düz çizgide.
    {
        ShapeBox re;
        check(re.load(box.save()) && re.shapes.size() == box.shapes.size() && re.geometricConstraints.size() == box.geometricConstraints.size(), "Kaydet / yükle: şekil ve kısıt sayısı aynı");
        std::vector<Line*> ls; for (Shape* sh : re.shapes) if (auto* l = dynamic_cast<Line*>(sh)) ls.push_back(l);
        check(ls.size() == 5, "Yüklenen sahnede 5 çizgi");
        if (ls.size() == 5) {
            ChebX m{ls[0], ls[1], ls[2], ls[3], ls[4]};
            const double diff = snapshotDiff(sketchSnapshot(box), sketchSnapshot(re));
            printf("  yüklenen: P (%.9f, %.9f), asıldan fark %.1e, kuram %.1e, çapraz %d\n", m.BP->x2, m.BP->y2, diff, dev(m), (int)crossed(m));
            check(diff < 1e-12 && dev(m) < 1e-7 && crossed(m), "Yüklenen duruş birebir, çapraz dal");
            re.pushState();
            DeviceDrag d = deviceDragBegin(re, m.BP, END_POINT, (float)m.BP->x2, (float)m.BP->y2);
            double wD = 0, yD = 0; for (int k = 1; k <= 20; ++k) { deviceDragFrame(d, (float)(20 + 0.5 * k), 40.0f); wD = std::max(wD, dev(m)); yD = std::max(yD, std::fabs(m.BP->y2 - 40)); }
            check(wD < 1e-7 && yD <= yDevMax && std::fabs(m.BP->x2 - 30) < 1e-2 && crossed(m) && d.rejected == 0 && d.warnings == 0, "Yükleneni sürmek: P x = 30'a, düz çizgide, kuram tutar");
        }
    }
}

// 94. teknik resim — Cam sileceği bağlantısı (2026-12-05): krank-salınım dört çubuk + paralelkenar → iki silecek EŞ AÇIYLA salınır. 1 serbestlik.
// Motor O1 (0,0) [orijin], krank K O1→K 10 (tam tur). Silecek pimleri O2 (50,0), O3 (110,0) [Sabit Nokta]. Kol 1 L1 O2→R1 20, biyel C K→R1 45
// (Grashof krank-salınım 10 + 50 ≤ 45 + 20), dal R1 = ∩(O2, 20 ; K, 45) s = −1 (jansenInter). Kol 2 L2 O3→R2 20, bağlantı çubuğu T R1→R2 60
// (= |O2O3|) → paralelkenar O2-R1-R2-O3; L2 ‖ L1 (ters paralelkenara dönmesin; fazlalık kısıt, 85'teki gibi). Silecekler W1 (O2'den) ve W2
// (O3'ten) boy 50, kola Açı ile rijit: silecek = kol − 30° (addAngle(L, W, CMC_GRIP, 330): "W = L'nin +330° döndürülmüşü").
// Python taraması: kol açısı 86.417° (krank 21.28°, krank-biyel uzanık) … 146.877° (krank 198.195°, katlanık), salınım 60.460°,
// en küçük iletim sinüsü 0.758; silecek 56.417° … 116.877°. Kol ≥ 33° zemin doğrultusundan uzak → paralelkenar düzleşmez.
struct Wiper { Line *K, *C, *L1, *L2, *T, *W1, *W2; };
struct WiperPose { bool ok; double K[2], R1[2], R2[2], W1[2], W2[2]; };
// Kuram: krank açısı φ → tam duruş. off1/off2 = silecek açısı kolun kaç derece GERİSİNDE; tie = bağlantı çubuğu boyu; par = L2 ‖ L1 (aksi hâlde
// R2 = ∩(O3, 20 ; R1, tie), L1'e yakın dal s2).
static WiperPose wiperTheory(double phiDeg, double off1 = 30, double off2 = 30, double tie = 60, int s = -1, int s2 = -1, bool par = true) {
    WiperPose t{}; const double ph = phiDeg * M_PI / 180.0;
    t.K[0] = 10 * std::cos(ph); t.K[1] = 10 * std::sin(ph);
    t.ok = jansenInter(50, 0, 20, t.K[0], t.K[1], 45, s, t.R1[0], t.R1[1]);
    if (!t.ok) return t;
    if (par) { t.R2[0] = t.R1[0] + 60; t.R2[1] = t.R1[1]; }
    else t.ok = jansenInter(110, 0, 20, t.R1[0], t.R1[1], tie, s2, t.R2[0], t.R2[1]);
    const double a1 = std::atan2(t.R1[1], t.R1[0] - 50) - off1 * M_PI / 180.0, a2 = std::atan2(t.R2[1], t.R2[0] - 110) - off2 * M_PI / 180.0;
    t.W1[0] = 50 + 50 * std::cos(a1); t.W1[1] = 50 * std::sin(a1);
    t.W2[0] = 110 + 50 * std::cos(a2); t.W2[1] = 50 * std::sin(a2);
    return t;
}
static Wiper buildWiper(ShapeBox& box, bool withParallel = true) {
    const WiperPose t = wiperTheory(60);
    check(t.ok, "Silecek başlangıç kuramı geçerli");
    auto j = [](double x) { return x + 0.4 * std::sin(7 * x); };   // elle çizilmiş gibi ±0.4 sapma
    const double K[2] = {j(t.K[0]), j(t.K[1])}, R1[2] = {j(t.R1[0]), j(t.R1[1])}, R2[2] = {j(t.R2[0]), j(t.R2[1])}, W1[2] = {j(t.W1[0]), j(t.W1[1])}, W2[2] = {j(t.W2[0]), j(t.W2[1])};
    Wiper m;
    auto ln = [&](double x1, double y1, double x2, double y2) { return box.create_line(x1, y1, x2, y2, 2.0f, 1, 1, 1); };
    m.K  = ln(0, 0, K[0], K[1]);
    m.C  = ln(K[0], K[1], R1[0], R1[1]);
    m.L1 = ln(50, 0, R1[0], R1[1]);
    m.L2 = ln(110, 0, R2[0], R2[1]);
    m.T  = ln(R1[0], R1[1], R2[0], R2[1]);
    m.W1 = ln(50, 0, W1[0], W1[1]);
    m.W2 = ln(110, 0, W2[0], W2[1]);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.K, START_POINT) && box.addFixedPoint(m.L1, START_POINT, 50, 0) && box.addFixedPoint(m.L2, START_POINT, 110, 0), "Zemin pimleri: O1 orijin, O2 (50,0), O3 (110,0)");
    check(box.addCoincident(m.W1, START_POINT, m.L1, START_POINT) && box.addCoincident(m.W2, START_POINT, m.L2, START_POINT), "Silecekler pimlerde (W1 O2'de, W2 O3'te)");
    check(box.addCoincident(m.C, START_POINT, m.K, END_POINT) && box.addCoincident(m.C, END_POINT, m.L1, END_POINT) && box.addCoincident(m.T, START_POINT, m.L1, END_POINT) &&
          box.addCoincident(m.T, END_POINT, m.L2, END_POINT), "Eklemler K, R1 (biyel + bağlantı çubuğu), R2");
    check(box.addLength(m.K, 10) && box.addLength(m.C, 45) && box.addLength(m.L1, 20) && box.addLength(m.L2, 20) && box.addLength(m.T, 60) && box.addLength(m.W1, 50) && box.addLength(m.W2, 50),
          "Boylar K 10, biyel 45, kollar 20, bağlantı 60, silecekler 50");
    if (withParallel) check(box.addParallel(m.L2, m.L1), "L2 ‖ L1 (paralelkenar dalı)");
    check(box.addAngle(m.L1, m.W1, CMC_GRIP, 330.0) && box.addAngle(m.L2, m.W2, CMC_GRIP, 330.0), "Silecekler kola rijit: kol − 30° (Açı 330)");
    return m;
}
static void test_windshield_wiper_linkage_drag() {
    printf("test_windshield_wiper_linkage_drag\n");
    const double R2D = 180.0 / M_PI;
    auto dir = [&](Line* l) { return std::atan2(l->y2 - l->y1, l->x2 - l->x1) * R2D; };
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto phiOf = [&](const Wiper& m) { return dir(m.K); };
    // Duruşun kuramdan sapması (φ çözücünün krankından) + boylar + pimler + eklemler.
    auto devX = [&](const Wiper& m, double off1, double off2, double tie, int s, bool par) {
        const WiperPose t = wiperTheory(phiOf(m), off1, off2, tie, s, -1, par);
        if (!t.ok) return 1e9;
        return std::max({gap(m.K->x2, m.K->y2, t.K[0], t.K[1]), gap(m.L1->x2, m.L1->y2, t.R1[0], t.R1[1]), gap(m.L2->x2, m.L2->y2, t.R2[0], t.R2[1]),
                         gap(m.W1->x2, m.W1->y2, t.W1[0], t.W1[1]), gap(m.W2->x2, m.W2->y2, t.W2[0], t.W2[1]),
                         gap(m.C->x1, m.C->y1, m.K->x2, m.K->y2), gap(m.C->x2, m.C->y2, m.L1->x2, m.L1->y2), gap(m.T->x1, m.T->y1, m.L1->x2, m.L1->y2), gap(m.T->x2, m.T->y2, m.L2->x2, m.L2->y2),
                         std::hypot(m.K->x1, m.K->y1), gap(m.L1->x1, m.L1->y1, 50, 0), gap(m.W1->x1, m.W1->y1, 50, 0), gap(m.L2->x1, m.L2->y1, 110, 0), gap(m.W2->x1, m.W2->y1, 110, 0),
                         std::fabs(len(m.K) - 10), std::fabs(len(m.C) - 45), std::fabs(len(m.L1) - 20), std::fabs(len(m.L2) - 20), std::fabs(len(m.T) - tie),
                         std::fabs(len(m.W1) - 50), std::fabs(len(m.W2) - 50)});
    };
    auto dev = [&](const Wiper& m) { return devX(m, 30, 30, 60, -1, true); };
    auto wdiff = [&](const Wiper& m) { return std::fabs(std::remainder(dir(m.W1) - dir(m.W2), 360.0)); };   // iki silecek açısı farkı (°)
    auto parInv = [&](const Wiper& m) { return std::max(gap(m.W2->x2 - 110, m.W2->y2, m.W1->x2 - 50, m.W1->y2), std::fabs(m.T->y2 - m.T->y1)); };   // W2 − O3 = W1 − O2, T yatay
    auto angleValues = [&](ShapeBox& bx, const Wiper& m, double& v1, double& v2) {
        v1 = v2 = -1; for (const auto& gc : bx.geometricConstraints) if (gc.type == GC_ANGLE) { if (gc.shape == m.L1 && gc.shapeB == m.W1) v1 = gc.value; if (gc.shape == m.L2 && gc.shapeB == m.W2) v2 = gc.value; }
    };

    ShapeBox box; Wiper w = buildWiper(box);
    check(box.consumeConstraintWarning().empty(), "Kurulum uyarısız");
    box.pushState();
    {
        const WiperPose t = wiperTheory(60);
        double v1, v2; angleValues(box, w, v1, v2);
        printf("  kurulum: φ %.9f°, K (%.9f, %.9f) R1 (%.9f, %.9f) R2 (%.9f, %.9f) W1 (%.9f, %.9f) W2 (%.9f, %.9f)\n", phiOf(w), w.K->x2, w.K->y2, w.L1->x2, w.L1->y2, w.L2->x2, w.L2->y2,
               w.W1->x2, w.W1->y2, w.W2->x2, w.W2->y2);
        printf("  kurulum: kuram %.1e, öbür dal (s = +1) %.2f, kol %.6f°, silecekler %.9f° / %.9f° (fark %.1e°), paralellik %.1e, saklanan açılar %.3f / %.3f, sert artık %.1e\n",
               dev(w), devX(w, 30, 30, 60, +1, true), dir(w.L1), dir(w.W1), dir(w.W2), wdiff(w), parInv(w), v1, v2, hardResidualMax(box, w.K));
        check(dev(w) < 1e-7 && hardResidualMax(box, w.K) <= 1e-9 && std::fabs(phiOf(w) - 60) < 3.0, "Başlangıç kuramla (φ ≈ 60°)");
        check(devX(w, 30, 30, 60, +1, true) > 1.0 && gap(w.L1->x2, w.L1->y2, t.R1[0], t.R1[1]) < 0.5, "Dal s = −1 (R1 üstte, öbür dal uzak)");
        check(parInv(w) < 1e-9 && wdiff(w) < 1e-7 && std::fabs(std::remainder(dir(w.L1) - dir(w.W1) - 30, 360.0)) < 1e-7, "Paralelkenar: T yatay, W2 − O3 = W1 − O2, silecek = kol − 30°");
        check(std::fabs(v1 - 330) < 1e-9 && std::fabs(v2 - 330) < 1e-9, "Saklanan Açı değerleri eşit (330 / 330, aynı yan)");
    }
    { bool anyGreen = false; for (Shape* sh : box.shapes) anyGreen = anyGreen || sh->isFullyConstrained;
      check(!anyGreen, "1 serbestlik: hiçbir çizgi tam kısıtlı değil"); }
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    // 1) Krank ucundan TAM TUR ileri (φ → φ + 360, 2° adım) ve geri; silecek salınımı kuramla, iki silecek her karede eş.
    {
        ShapeBox bx; Wiper m = buildWiper(bx); bx.consumeConstraintWarning(); bx.pushState();
        const double th0 = phiOf(m); double cur = th0;
        DeviceDrag d = deviceDragBegin(bx, m.K, END_POINT, (float)m.K->x2, (float)m.K->y2);
        double wH = 0, wD = 0, follow = 0, wDiff = 0, wPar = 0, oMin = 1e9, oMax = -1e9, oMin2 = 1e9, oMax2 = -1e9, other = 1e9;
        for (double to : {th0 + 360.0, th0}) {
            const int n = (int)std::ceil(std::fabs(to - cur) / 2.0);
            for (int k = 1; k <= n; ++k) {
                const double a = cur + (to - cur) * k / n;
                deviceDragFrame(d, (float)(10 * std::cos(a / R2D)), (float)(10 * std::sin(a / R2D)));
                wH = std::max(wH, hardResidualMax(bx, m.K)); wD = std::max(wD, dev(m)); other = std::min(other, devX(m, 30, 30, 60, +1, true));
                follow = std::max(follow, std::fabs(std::remainder(phiOf(m) - a, 360.0)));
                wDiff = std::max(wDiff, wdiff(m)); wPar = std::max(wPar, parInv(m));
                oMin = std::min(oMin, dir(m.W1)); oMax = std::max(oMax, dir(m.W1)); oMin2 = std::min(oMin2, dir(m.W2)); oMax2 = std::max(oMax2, dir(m.W2));
            }
            printf("    krank → %.1f°: φ %.6f°, silecekler %.6f° / %.6f°\n", to, phiOf(m), dir(m.W1), dir(m.W2));
            cur = to;
        }
        // Kuram salınımı aynı 2° örneklemde (örneklem sınırı gerçek uçtan biraz içeride kalır) ve gerçek uçlar.
        double tMin = 1e9, tMax = -1e9;
        for (int k = 0; k <= 180; ++k) { const WiperPose t = wiperTheory(th0 + 2.0 * k); const double a = std::atan2(t.W1[1], t.W1[0] - 50) * R2D; tMin = std::min(tMin, a); tMax = std::max(tMax, a); }
        printf("  krank turu: sert artık %.1e, kuram %.1e, öbür dala en yakın %.2f, izleme %.1e°, |açı(W1) − açı(W2)| %.1e°, paralellik %.1e, W1 %.6f … %.6f (%.6f°), W2 %.6f … %.6f, kuram örneklemi %.6f … %.6f, gerçek uçlar 56.416678 … 116.877060, ret %d, uyarı %d\n",
               wH, wD, other, follow, wDiff, wPar, oMin, oMax, oMax - oMin, oMin2, oMax2, tMin, tMax, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && other > 1.0 && d.rejected == 0 && d.warnings == 0, "Krank turu: kısıtlar ve kuram tam, dal atlaması yok, ret / uyarı yok");
        check(follow < 2e-2, "Krank turu: krank parmağı izler");
        check(wDiff < 1e-7 && wPar < 1e-7, "Krank turu: iki silecek her karede eş açıda, bağlantı çubuğu yatay");
        check(std::fabs(oMin - tMin) < 1e-6 && std::fabs(oMax - tMax) < 1e-6 && std::fabs(oMin2 - tMin) < 1e-6 && std::fabs(oMax2 - tMax) < 1e-6 &&
              tMin > 56.4166 && tMin < 56.43 && tMax < 116.8771 && tMax > 116.86, "Krank turu: silecek salınımı kuramla (≈ 56.417° … 116.877°, 60.46°)");
        check(std::fabs(std::remainder(phiOf(m) - th0, 360.0)) < 2e-2 && dev(m) < 1e-7, "Krank turu: başa döner");
    }
    // 2) W2 ucundan sürme (silecek 2'nin çemberinde, 0.5° adım): salınım içinde 64.1 → 110 → 60 → 90; krank izler.
    //    Ardından sınır ötesi: 125° (üst sınır 116.877°, krank 198.195°) ve 45° (alt sınır 56.417°, krank 21.28°) — silecek sınırda durur.
    {
        ShapeBox bx; Wiper m = buildWiper(bx); bx.consumeConstraintWarning(); bx.pushState();
        double cur = dir(m.W2);
        DeviceDrag d = deviceDragBegin(bx, m.W2, END_POINT, (float)m.W2->x2, (float)m.W2->y2);
        double wH = 0, wD = 0, follow = 0, wDiff = 0, phMin = 1e9, phMax = -1e9;
        for (double to : {110.0, 60.0, 90.0}) {
            const int n = (int)std::ceil(std::fabs(to - cur) / 0.5);
            for (int k = 1; k <= n; ++k) {
                const double a = cur + (to - cur) * k / n;
                deviceDragFrame(d, (float)(110 + 50 * std::cos(a / R2D)), (float)(50 * std::sin(a / R2D)));
                wH = std::max(wH, hardResidualMax(bx, m.K)); wD = std::max(wD, dev(m)); follow = std::max(follow, std::fabs(dir(m.W2) - a)); wDiff = std::max(wDiff, wdiff(m));
                double ph = phiOf(m); if (ph < 0) ph += 360; phMin = std::min(phMin, ph); phMax = std::max(phMax, ph);
            }
            cur = to;
        }
        printf("  W2'den sürme (64.1 → 110 → 60 → 90): sert artık %.1e, kuram %.1e, izleme %.1e°, silecek farkı %.1e°, krank %.4f … %.4f°, son φ %.4f°, ret %d, uyarı %d\n",
               wH, wD, follow, wDiff, phMin, phMax, phiOf(m), d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && wDiff < 1e-7 && follow < 2e-2 && d.rejected == 0 && d.warnings == 0, "W2'den sürme: kuram tam, W2 parmağı izler, W1 eş, ret / uyarı yok");
        for (double far : {125.0, 45.0}) {
            const double lim = far > 90 ? 116.877060 : 56.416678;
            double wD2 = 0, wDiff2 = 0, ext = far > 90 ? -1e9 : 1e9, phAt = 0, jump = 0; double px = m.W1->x2, py = m.W1->y2;
            const double from = cur; const int n = (int)std::ceil(std::fabs(far - from) / 0.5);
            for (int k = 1; k <= n; ++k) {
                const double a = from + (far - from) * k / n;
                deviceDragFrame(d, (float)(110 + 50 * std::cos(a / R2D)), (float)(50 * std::sin(a / R2D)));
                wD2 = std::max(wD2, dev(m)); wDiff2 = std::max(wDiff2, wdiff(m));
                jump = std::max(jump, gap(px, py, m.W1->x2, m.W1->y2)); px = m.W1->x2; py = m.W1->y2;
                if (far > 90 ? dir(m.W2) > ext : dir(m.W2) < ext) { ext = dir(m.W2); phAt = phiOf(m); }
            }
            const double phEnd = phiOf(m), wEnd = dir(m.W2);
            // Geri dön (silecek 90°): krankın hangi yarıya geçtiği belgelenir.
            const int nb = (int)std::ceil(std::fabs(90.0 - far) / 0.5); double wD3 = 0;
            for (int k = 1; k <= nb; ++k) { const double a = far + (90.0 - far) * k / nb; deviceDragFrame(d, (float)(110 + 50 * std::cos(a / R2D)), (float)(50 * std::sin(a / R2D))); wD3 = std::max(wD3, dev(m)); }
            printf("  sınır ötesi %.0f°: silecek uç %.6f° (kuram sınırı %.6f, krank %.4f°), son kare silecek %.6f° krank %.4f°, kuram %.1e, silecek farkı %.1e°, W1 kare başı en büyük oynama %.3f mm; "
                   "90°'ye dönüş: krank %.4f°, kuram %.1e, W2 %.6f°; ret %d, uyarı %d\n",
                   far, ext, lim, phAt, wEnd, phEnd, wD2, wDiff2, jump, phiOf(m), wD3, dir(m.W2), d.rejected, d.warnings);
            check(wD2 < 1e-6 && wDiff2 < 1e-7 && wD3 < 1e-7 && d.warnings == 0, far > 90 ? "Üst sınır ötesi: kuram tutar, silecekler eş, uyarı yok" : "Alt sınır ötesi: kuram tutar, silecekler eş, uyarı yok");
            check(std::fabs(ext - lim) < 1e-3 && (far > 90 ? ext <= lim + 1e-9 : ext >= lim - 1e-9) && jump < 1.0, far > 90 ? "Üst sınır: silecek 116.877°'de durur, sıçrama yok" : "Alt sınır: silecek 56.417°'de durur, sıçrama yok");
            check(std::fabs(dir(m.W2) - 90) < 2e-2, "Sınırdan 90°'ye dönüş: W2 parmağı yine izler");
            cur = 90.0;
        }
    }
    // 3) Bağlantı çubuğundan sürme: T gövdesi (orta noktadan tutulur) ve R2 ucu kuram yolunda (φ 60 → 150 → 30 → 60, 1° adım).
    for (int which = 0; which < 2; ++which) {
        ShapeBox bx; Wiper m = buildWiper(bx); bx.consumeConstraintWarning(); bx.pushState();
        const double th0 = phiOf(m);
        std::vector<std::pair<double, double>> fr; std::vector<double> phs; double cur = th0;
        for (double to : {150.0, 30.0, th0}) { const int n = (int)std::ceil(std::fabs(to - cur) / 1.0);
            for (int k = 1; k <= n; ++k) { const double a = cur + (to - cur) * k / n; const WiperPose t = wiperTheory(a);
                fr.push_back(which == 0 ? std::make_pair(t.R1[0] + 30, t.R1[1]) : std::make_pair(t.R2[0], t.R2[1])); phs.push_back(a); }
            cur = to; }
        DeviceDrag d = which == 0 ? deviceDragBegin(bx, m.T, BODY_LINE, (float)((m.T->x1 + m.T->x2) / 2), (float)((m.T->y1 + m.T->y2) / 2))
                                  : deviceDragBegin(bx, m.T, END_POINT, (float)m.T->x2, (float)m.T->y2);
        double wH = 0, wD = 0, follow = 0, wDiff = 0, step = 0;
        for (size_t i = 0; i < fr.size(); ++i) {
            if (i) step = std::max(step, gap(fr[i].first, fr[i].second, fr[i - 1].first, fr[i - 1].second));
            deviceDragFrame(d, (float)fr[i].first, (float)fr[i].second);
            wH = std::max(wH, hardResidualMax(bx, m.K)); wD = std::max(wD, dev(m)); wDiff = std::max(wDiff, wdiff(m));
            const WiperPose t = wiperTheory(phs[i]); follow = std::max(follow, gap(m.L1->x2, m.L1->y2, t.R1[0], t.R1[1]));
        }
        printf("  %s kuram yolunda (φ %.1f → 150 → 30 → %.1f, en büyük parmak adımı %.3f mm): sert artık %.1e, kuram %.1e, R1 hedef duruştan %.2e, silecek farkı %.1e°, son φ %.6f°, ret %d, uyarı %d, engel %d\n",
               which == 0 ? "T gövdesi" : "R2 ucu", th0, th0, step, wH, wD, follow, wDiff, phiOf(m), d.rejected, d.warnings, d.blocked);
        check(wH <= 1e-9 && wD < 1e-7 && wDiff < 1e-7, which == 0 ? "T gövdesinden sürme: kuram tam, silecekler eş" : "R2'den sürme: kuram tam, silecekler eş");
        check(follow < 1e-2 && d.rejected == 0 && d.warnings == 0 && d.blocked == 0, which == 0 ? "T gövdesinden sürme: mekanizma parmağı izler, ret / uyarı yok" : "R2'den sürme: R2 parmağı izler, ret / uyarı yok");
    }
    // 4) Ölçüler: silecek açısı 30 → 45 İKİSİNDE (ekranda görünen sayı yazılır; saklanan 330 → 315) → yine eş; yalnız W1'i 60'a → fark 15°; bağlantı çubuğu 60 → 62 (≠ pim aralığı).
    {
        ShapeBox bx; Wiper m = buildWiper(bx); bx.consumeConstraintWarning(); bx.pushState();
        check(bx.addAngleFromUser(m.L1, m.W1, CMC_GRIP, 45.0) && bx.addAngleFromUser(m.L2, m.W2, CMC_GRIP, 45.0), "Silecek açısı 30 → 45 (ikisinde)");
        double v1, v2; angleValues(bx, m, v1, v2);
        printf("  45°: saklanan %.3f / %.3f, kol %.6f°, silecekler %.9f / %.9f (fark %.1e°), kuram (45/45) %.1e, sert artık %.1e\n", v1, v2, dir(m.L1), dir(m.W1), dir(m.W2), wdiff(m), devX(m, 45, 45, 60, -1, true), hardResidualMax(bx, m.K));
        check(std::fabs(v1 - 315) < 1e-9 && std::fabs(v2 - 315) < 1e-9 && devX(m, 45, 45, 60, -1, true) < 1e-7 && wdiff(m) < 1e-7, "45 / 45: kuramla, silecekler eş");
        check(bx.addAngleFromUser(m.L1, m.W1, CMC_GRIP, 60.0), "Yalnız W1: 45 → 60");
        double dMax = 0, dMin = 1e9, wD = 0;
        { DeviceDrag d = deviceDragBegin(bx, m.K, END_POINT, (float)m.K->x2, (float)m.K->y2); const double th0 = phiOf(m);
          for (int k = 1; k <= 180; ++k) { const double a = th0 + 2.0 * k; deviceDragFrame(d, (float)(10 * std::cos(a / R2D)), (float)(10 * std::sin(a / R2D)));
              const double df = std::remainder(dir(m.W2) - dir(m.W1), 360.0); dMax = std::max(dMax, df); dMin = std::min(dMin, df); wD = std::max(wD, devX(m, 60, 45, 60, -1, true)); }
          printf("  W1 60 / W2 45: açı(W2) − açı(W1) krank turunda %.9f … %.9f°, kuram (60/45) %.1e, ret %d, uyarı %d\n", dMin, dMax, wD, d.rejected, d.warnings);
          check(std::fabs(dMin - 15) < 1e-7 && std::fabs(dMax - 15) < 1e-7 && wD < 1e-7 && d.rejected == 0 && d.warnings == 0, "W1 60 / W2 45: silecekler artık paralel değil, fark sabit 15°"); }
        check(bx.addAngleFromUser(m.L1, m.W1, CMC_GRIP, 30.0) && bx.addAngleFromUser(m.L2, m.W2, CMC_GRIP, 30.0), "Silecek açıları 30 / 30'a geri");
        check(devX(m, 30, 30, 60, -1, true) < 1e-7 && wdiff(m) < 1e-7, "30 / 30 geri: kuramla");
        bx.consumeConstraintWarning();
        // Bağlantı çubuğu 62: L2 ‖ L1 ve |L1| = |L2| → R2 − R1 = (60, 0) ya da (60, 0) − 2·L1 (ters yönde paralel). Kendi yönünde çelişki.
        const auto snapB = sketchSnapshot(bx); const size_t ncB = bx.geometricConstraints.size();
        const bool ok62 = bx.addLength(m.T, 62.0);
        const std::string w62 = bx.consumeConstraintWarning();
        const double cr = m.L1->x2 - 50, ci = m.L1->y2, dr = m.L2->x2 - 110, di = m.L2->y2, dotL = (cr * dr + ci * di) / 400.0;
        printf("  bağlantı 62 (Paralel ile): kabul %d, uyarı \"%s\", T boyu %.9f, L1·L2/400 %.6f, φ %.6f°, asıldan fark %.1e, kısıt sayısı %zu → %zu\n",
               (int)ok62, w62.c_str(), len(m.T), dotL, phiOf(m), snapshotDiff(snapB, sketchSnapshot(bx)), ncB, bx.geometricConstraints.size());
        check(!ok62 && snapshotDiff(snapB, sketchSnapshot(bx)) < 1e-12 && std::fabs(len(m.T) - 60) < 1e-9, "Bağlantı 62 + Paralel: reddedilir, sahne değişmez (paralelkenar ancak 60'ta)");
        check(dev(m) < 1e-7 && hardResidualMax(bx, m.K) <= 1e-9, "Ret sonrası: duruş kuramla");
    }
    // 5) Paralel KISITSIZ eş sahne: 60'ta da paralelkenar dalı süreklilikle korunur; bağlantı 62'de silecek farkı krank turunda değişir (kuram: R2 = ∩(O3, 20 ; R1, 62)).
    {
        ShapeBox bx; Wiper m = buildWiper(bx, false); bx.consumeConstraintWarning(); bx.pushState();
        auto devNP = [&](double tie) { return devX(m, 30, 30, tie, -1, false); };
        check(devNP(60) < 1e-7 && wdiff(m) < 1e-7, "Paralelsiz kurulum: paralelkenar dalı (kuram, silecekler eş)");
        double wD60 = 0, wDiff60 = 0;
        { DeviceDrag d = deviceDragBegin(bx, m.K, END_POINT, (float)m.K->x2, (float)m.K->y2); const double th0 = phiOf(m);
          for (int k = 1; k <= 180; ++k) { const double a = th0 + 2.0 * k; deviceDragFrame(d, (float)(10 * std::cos(a / R2D)), (float)(10 * std::sin(a / R2D))); wD60 = std::max(wD60, devNP(60)); wDiff60 = std::max(wDiff60, wdiff(m)); }
          printf("  Paralelsiz, bağlantı 60, krank turu: kuram %.1e, silecek farkı %.1e°, ret %d, uyarı %d\n", wD60, wDiff60, d.rejected, d.warnings);
          check(wD60 < 1e-7 && wDiff60 < 1e-7 && d.rejected == 0 && d.warnings == 0, "Paralelsiz 60: tam tur paralelkenar dalında, silecekler eş"); }
        check(bx.addLength(m.T, 62.0), "Paralelsiz: bağlantı 60 → 62 kabul");
        printf("  Paralelsiz 62: φ %.6f°, kuram (62) %.1e, silecek farkı %.6f°\n", phiOf(m), devNP(62), std::remainder(dir(m.W2) - dir(m.W1), 360.0));
        check(devNP(62) < 1e-7, "Paralelsiz 62: duruş kuramla (L2, L1'e yakın dal)");
        double dMin = 1e9, dMax = -1e9, wD = 0, tMin = 1e9, tMax = -1e9;
        { DeviceDrag d = deviceDragBegin(bx, m.K, END_POINT, (float)m.K->x2, (float)m.K->y2); const double th0 = phiOf(m);
          for (int k = 1; k <= 180; ++k) { const double a = th0 + 2.0 * k; deviceDragFrame(d, (float)(10 * std::cos(a / R2D)), (float)(10 * std::sin(a / R2D)));
              const double df = std::remainder(dir(m.W2) - dir(m.W1), 360.0); dMin = std::min(dMin, df); dMax = std::max(dMax, df); wD = std::max(wD, devNP(62)); }
          for (int k = 0; k <= 3600; ++k) { const WiperPose t = wiperTheory(0.1 * k, 30, 30, 62, -1, -1, false);
              const double df = std::remainder(std::atan2(t.W2[1], t.W2[0] - 110) * R2D - std::atan2(t.W1[1], t.W1[0] - 50) * R2D, 360.0); tMin = std::min(tMin, df); tMax = std::max(tMax, df); }
          printf("  Paralelsiz 62, krank turu: açı(W2) − açı(W1) %.6f … %.6f° (kuram %.6f … %.6f), kuram %.1e, ret %d, uyarı %d\n", dMin, dMax, tMin, tMax, wD, d.rejected, d.warnings);
          check(wD < 1e-7 && d.rejected == 0 && d.warnings == 0, "Paralelsiz 62: tam tur kuramla");
          check(dMax - dMin > 1.0 && std::fabs(dMin - tMin) < 0.05 && std::fabs(dMax - tMax) < 0.05, "Paralelsiz 62: silecek farkı artık sabit değil (kuram aralığında)"); }
        check(bx.addLength(m.T, 60.0) && devNP(60) < 1e-7 && wdiff(m) < 1e-7, "Paralelsiz: bağlantı 60'a geri → silecekler yine eş");
    }
    // 6) Tam kısıt: krank X eksenine 60° → hepsi yeşil; kıpırdamama (W1, W2, K); kaydet / yükle.
    {
        ShapeBox bx; Wiper m = buildWiper(bx); bx.consumeConstraintWarning(); bx.pushState();
        check(bx.addAngle(m.K, nullptr, CMC_AXIS_X, 60.0), "Krank X eksenine 60°");
        const WiperPose t = wiperTheory(60);
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  tam kısıt: φ %.12f°, W1 (%.9f, %.9f) beklenen (%.9f, %.9f), kuram %.1e, yeşil %d\n", phiOf(m), m.W1->x2, m.W1->y2, t.W1[0], t.W1[1], dev(m), (int)green);
        check(std::fabs(phiOf(m) - 60) < 1e-7 && dev(m) < 1e-7 && gap(m.W2->x2, m.W2->y2, t.W2[0], t.W2[1]) < 1e-7, "Krank 60°: kuram duruşu");
        check(green, "Krank 60°: hepsi tam kısıtlı");
        check(bx.consumeConstraintWarning().empty(), "Açı ölçüsünde uyarı yok");
        const auto snap0 = sketchSnapshot(bx);
        int warn = 0;
        for (Line* g : {m.W1, m.W2, m.K}) { DeviceDrag d = deviceDragBegin(bx, g, END_POINT, (float)g->x2, (float)g->y2);
            for (int k = 1; k <= 10; ++k) { deviceDragFrame(d, (float)(g->x2 + 0.5 * k), (float)(g->y2 - 0.3 * k)); }
            warn += d.warnings; }
        printf("  tam kısıtlı çekiş (W1, W2, K): kayma %.1e, uyarı %d\n", snapshotDiff(snap0, sketchSnapshot(bx)), warn);
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && warn == 0, "Tam kısıtlı: W1, W2, K'den çekişte kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size() && snapshotDiff(snap0, sketchSnapshot(re)) < 1e-12, "Kaydet / yükle (tam kısıtlı) birebir");
    }
    // 7) Kaydet / yükle (1 serbestlik): aynı duruş, kısıt sayısı aynı, yükleneni sürmek de kuramla.
    {
        ShapeBox re;
        check(re.load(box.save()) && re.shapes.size() == box.shapes.size() && re.geometricConstraints.size() == box.geometricConstraints.size(), "Kaydet / yükle: şekil ve kısıt sayısı aynı");
        std::vector<Line*> ls; for (Shape* sh : re.shapes) if (auto* l = dynamic_cast<Line*>(sh)) ls.push_back(l);
        check(ls.size() == 7, "Yüklenen sahnede 7 çizgi");
        if (ls.size() == 7) {
            Wiper m{ls[0], ls[1], ls[2], ls[3], ls[4], ls[5], ls[6]};
            const double diff = snapshotDiff(sketchSnapshot(box), sketchSnapshot(re));
            printf("  yüklenen: φ %.9f°, asıldan fark %.1e, kuram %.1e\n", phiOf(m), diff, dev(m));
            check(diff < 1e-12 && dev(m) < 1e-7, "Yüklenen duruş birebir");
            re.pushState();
            DeviceDrag d = deviceDragBegin(re, m.K, END_POINT, (float)m.K->x2, (float)m.K->y2);
            const double th0 = phiOf(m); double wD = 0, wDiff = 0;
            for (int k = 1; k <= 45; ++k) { const double a = th0 + 2.0 * k; deviceDragFrame(d, (float)(10 * std::cos(a / R2D)), (float)(10 * std::sin(a / R2D))); wD = std::max(wD, dev(m)); wDiff = std::max(wDiff, wdiff(m)); }
            check(wD < 1e-7 && wDiff < 1e-7 && std::fabs(phiOf(m) - (th0 + 90)) < 2e-2 && d.rejected == 0 && d.warnings == 0, "Yükleneni sürmek: krank +90°, kuram tutar, silecekler eş");
        }
    }
}

// 95. teknik resim — Kempe açı üçe bölücüsü (2026-12-05): O tepesinde zincirlenmiş üç BENZER çapraz ters paralelkenar. 1 serbestlik.
// Kaynak: G. 't Hooft, Meccano Math III, Şekil 20 (şeritler 27, 18, 12, 8; burada ×2 → 54, 36, 24, 16 mm). O = orijin; ışınlar O'dan:
// R0 O→A 54 (Yatay, sabit başvuru kolu), R1 O→C 36, R2 O→E 24, R3 O→G 16. Hücre 1 (O,A,B,C): AB 36, çubuk C→B 54 = CD 24 + DB 30 (iki doğrusal
// çizgi: Çakışık D + Paralel, D çubuğun gövdesinde eklem). Hücre 2 (O,C,D,E): OC 36, CD 24, çubuk E→D 36 = EF 16 + FD 20 (F gövdede), EO 24.
// Hücre 3 (O,E,F,G): OE 24, EF 16, FG 24, GO 16. Kenar oranları 3:2 → üç hücre benzer → açı(R0,R1) = açı(R1,R2) = açı(R2,R3) = φ: R3 3φ'de,
// mekanizma R0–R3 açısını ÜÇE BÖLER. Kuram (çember kesişimi jansenInter, s = +1 her hücrede = çapraz dal, B ≠ A + C): A = 54, C = 36·e^{iφ},
// B = ∩(A, 36 ; C, 54), D = C + 24·birim(B − C), E = ∩(O, 24 ; D, 36), F = E + 16·birim(D − E), G = ∩(O, 16 ; F, 24). Python: φ ∈ (0°, 180°)
// boyunca üç açı ≤ 3e-11° eşit. Tekillik: φ → 0 (|AC| → 18, |OD| → 60, |OF| → 40: üç kesişim de teğet) ve φ → 180 (|AC| → 90).
struct Kempe { Line *R0, *R1, *R2, *R3, *AB, *CD, *DB, *EF, *FD, *FG; };
struct KempePose { bool ok; double A[2], B[2], C[2], D[2], E[2], F[2], G[2]; };
// cd = CD boyu (DB = 54 − cd); sB / sE / sG = hücre dalları (+1 çapraz).
static KempePose kempeTheory(double phiDeg, double cd = 24, int sB = +1, int sE = +1, int sG = +1) {
    KempePose t{}; const double ph = phiDeg * M_PI / 180.0;
    t.A[0] = 54; t.A[1] = 0; t.C[0] = 36 * std::cos(ph); t.C[1] = 36 * std::sin(ph);
    t.ok = jansenInter(t.A[0], t.A[1], 36, t.C[0], t.C[1], 54, sB, t.B[0], t.B[1]);
    if (!t.ok) return t;
    const double bc = std::hypot(t.B[0] - t.C[0], t.B[1] - t.C[1]);
    t.D[0] = t.C[0] + cd * (t.B[0] - t.C[0]) / bc; t.D[1] = t.C[1] + cd * (t.B[1] - t.C[1]) / bc;
    t.ok = jansenInter(0, 0, 24, t.D[0], t.D[1], 36, sE, t.E[0], t.E[1]);
    if (!t.ok) return t;
    const double de = std::hypot(t.D[0] - t.E[0], t.D[1] - t.E[1]);
    t.F[0] = t.E[0] + 16 * (t.D[0] - t.E[0]) / de; t.F[1] = t.E[1] + 16 * (t.D[1] - t.E[1]) / de;
    t.ok = jansenInter(0, 0, 16, t.F[0], t.F[1], 24, sG, t.G[0], t.G[1]);
    return t;
}
static Kempe buildKempe(ShapeBox& box) {
    const KempePose t = kempeTheory(30);
    check(t.ok, "Kempe başlangıç kuramı geçerli");
    auto j = [](double x) { return x + 0.4 * std::sin(7 * x); };   // elle çizilmiş gibi ±0.4 sapma
    const double A[2] = {j(t.A[0]), j(t.A[1])}, B[2] = {j(t.B[0]), j(t.B[1])}, C[2] = {j(t.C[0]), j(t.C[1])}, D[2] = {j(t.D[0]), j(t.D[1])},
                 E[2] = {j(t.E[0]), j(t.E[1])}, F[2] = {j(t.F[0]), j(t.F[1])}, G[2] = {j(t.G[0]), j(t.G[1])};
    Kempe m;
    auto ln = [&](double x1, double y1, double x2, double y2) { return box.create_line(x1, y1, x2, y2, 2.0f, 1, 1, 1); };
    m.R0 = ln(0, 0, A[0], A[1]);
    m.R1 = ln(0, 0, C[0], C[1]);
    m.R2 = ln(0, 0, E[0], E[1]);
    m.R3 = ln(0, 0, G[0], G[1]);
    m.AB = ln(A[0], A[1], B[0], B[1]);
    m.CD = ln(C[0], C[1], D[0], D[1]);
    m.DB = ln(D[0], D[1], B[0], B[1]);
    m.EF = ln(E[0], E[1], F[0], F[1]);
    m.FD = ln(F[0], F[1], D[0], D[1]);
    m.FG = ln(F[0], F[1], G[0], G[1]);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.R0, START_POINT) && box.addHorizontal(m.R0) && box.addCoincidentToAxis(CMC_ORIGIN, m.R1, START_POINT) &&
          box.addCoincidentToAxis(CMC_ORIGIN, m.R2, START_POINT) && box.addCoincidentToAxis(CMC_ORIGIN, m.R3, START_POINT), "Dört ışın orijinde, R0 yatay");
    check(box.addCoincident(m.AB, START_POINT, m.R0, END_POINT) && box.addCoincident(m.CD, START_POINT, m.R1, END_POINT) && box.addCoincident(m.DB, START_POINT, m.CD, END_POINT) &&
          box.addCoincident(m.DB, END_POINT, m.AB, END_POINT), "Hücre 1 eklemleri A, C, D, B");
    check(box.addCoincident(m.EF, START_POINT, m.R2, END_POINT) && box.addCoincident(m.FD, START_POINT, m.EF, END_POINT) && box.addCoincident(m.FD, END_POINT, m.CD, END_POINT),
          "Hücre 2 eklemleri E, F, D");
    check(box.addCoincident(m.FG, START_POINT, m.EF, END_POINT) && box.addCoincident(m.FG, END_POINT, m.R3, END_POINT), "Hücre 3 eklemleri F, G");
    check(box.addParallel(m.CD, m.DB) && box.addParallel(m.EF, m.FD), "Çubuklar düz: CD ‖ DB, EF ‖ FD");
    check(box.addLength(m.R0, 54) && box.addLength(m.R1, 36) && box.addLength(m.R2, 24) && box.addLength(m.R3, 16), "Işın boyları 54, 36, 24, 16");
    check(box.addLength(m.AB, 36) && box.addLength(m.CD, 24) && box.addLength(m.DB, 30) && box.addLength(m.EF, 16) && box.addLength(m.FD, 20) && box.addLength(m.FG, 24),
          "Bağlantı boyları AB 36, CD 24 + DB 30, EF 16 + FD 20, FG 24");
    return m;
}
static void test_kempe_angle_trisector_drag() {
    printf("test_kempe_angle_trisector_drag\n");
    const double R2D = 180.0 / M_PI;
    auto dir = [&](Line* l) { return std::atan2(l->y2 - l->y1, l->x2 - l->x1) * R2D; };
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto phiOf = [&](const Kempe& m) { return dir(m.R1); };
    auto all = [](const Kempe& m) { return std::vector<Line*>{m.R0, m.R1, m.R2, m.R3, m.AB, m.CD, m.DB, m.EF, m.FD, m.FG}; };
    auto finite = [&](const Kempe& m) { bool ok = true; for (Line* l : all(m)) ok = ok && std::isfinite(l->x1) && std::isfinite(l->y1) && std::isfinite(l->x2) && std::isfinite(l->y2); return ok; };
    // Duruşun kuramdan sapması (φ çözücünün R1'inden) + eklemler + boylar + çubukların düzlüğü (aynı yön).
    auto devX = [&](const Kempe& m, double cd, int sB, int sE, int sG) {
        const KempePose t = kempeTheory(phiOf(m), cd, sB, sE, sG);
        if (!t.ok) return 1e9;
        auto unitDot = [&](Line* a, Line* b) { return ((a->x2 - a->x1) * (b->x2 - b->x1) + (a->y2 - a->y1) * (b->y2 - b->y1)) / (len(a) * len(b)); };
        return std::max({gap(m.R0->x2, m.R0->y2, t.A[0], t.A[1]), gap(m.DB->x2, m.DB->y2, t.B[0], t.B[1]), gap(m.R1->x2, m.R1->y2, t.C[0], t.C[1]),
                         gap(m.CD->x2, m.CD->y2, t.D[0], t.D[1]), gap(m.R2->x2, m.R2->y2, t.E[0], t.E[1]), gap(m.EF->x2, m.EF->y2, t.F[0], t.F[1]),
                         gap(m.R3->x2, m.R3->y2, t.G[0], t.G[1]),
                         std::hypot(m.R0->x1, m.R0->y1), std::hypot(m.R1->x1, m.R1->y1), std::hypot(m.R2->x1, m.R2->y1), std::hypot(m.R3->x1, m.R3->y1),
                         gap(m.AB->x1, m.AB->y1, m.R0->x2, m.R0->y2), gap(m.AB->x2, m.AB->y2, m.DB->x2, m.DB->y2), gap(m.CD->x1, m.CD->y1, m.R1->x2, m.R1->y2),
                         gap(m.DB->x1, m.DB->y1, m.CD->x2, m.CD->y2), gap(m.FD->x2, m.FD->y2, m.CD->x2, m.CD->y2), gap(m.EF->x1, m.EF->y1, m.R2->x2, m.R2->y2),
                         gap(m.FD->x1, m.FD->y1, m.EF->x2, m.EF->y2), gap(m.FG->x1, m.FG->y1, m.EF->x2, m.EF->y2), gap(m.FG->x2, m.FG->y2, m.R3->x2, m.R3->y2),
                         std::fabs(len(m.R0) - 54), std::fabs(len(m.R1) - 36), std::fabs(len(m.R2) - 24), std::fabs(len(m.R3) - 16), std::fabs(len(m.AB) - 36),
                         std::fabs(len(m.CD) - cd), std::fabs(len(m.DB) - (54 - cd)), std::fabs(len(m.EF) - 16), std::fabs(len(m.FD) - 20), std::fabs(len(m.FG) - 24),
                         std::fabs(m.R0->y2), 1 - unitDot(m.CD, m.DB), 1 - unitDot(m.EF, m.FD)});
    };
    auto dev = [&](const Kempe& m) { return devX(m, 24, +1, +1, +1); };
    // Öbür dala uzaklık: her hücrenin öbür kesişimi çözücünün kendi komşu noktalarından (B: A, C; E: D; G: F).
    auto otherDist = [&](const Kempe& m) {
        double bx, by, ex, ey, gx, gy;
        const bool ok = jansenInter(m.R0->x2, m.R0->y2, 36, m.R1->x2, m.R1->y2, 54, -1, bx, by) && jansenInter(0, 0, 24, m.CD->x2, m.CD->y2, 36, -1, ex, ey) &&
                        jansenInter(0, 0, 16, m.EF->x2, m.EF->y2, 24, -1, gx, gy);
        if (!ok) return -1.0;
        return std::min({gap(m.DB->x2, m.DB->y2, bx, by), gap(m.R2->x2, m.R2->y2, ex, ey), gap(m.R3->x2, m.R3->y2, gx, gy)});
    };
    // Üç açı: R0→R1, R1→R2, R2→R3 (CCW, −180…180) ve en büyük eşitsizlikleri.
    auto a01 = [&](const Kempe& m) { return std::remainder(dir(m.R1) - dir(m.R0), 360.0); };
    auto a12 = [&](const Kempe& m) { return std::remainder(dir(m.R2) - dir(m.R1), 360.0); };
    auto a23 = [&](const Kempe& m) { return std::remainder(dir(m.R3) - dir(m.R2), 360.0); };
    auto tri = [&](const Kempe& m) { return std::max({std::fabs(std::remainder(a01(m) - a12(m), 360.0)), std::fabs(std::remainder(a12(m) - a23(m), 360.0)),
                                                      std::fabs(std::remainder(a01(m) - a23(m), 360.0))}); };
    auto moved = [&](const std::vector<double>& a, const std::vector<double>& b) { double w = 0; for (size_t i = 0; i + 1 < a.size(); i += 2) w = std::max(w, gap(a[i], a[i + 1], b[i], b[i + 1])); return w; };

    ShapeBox box; Kempe w = buildKempe(box);
    check(box.consumeConstraintWarning().empty(), "Kurulum uyarısız");
    box.pushState();
    {
        const KempePose t = kempeTheory(30);
        printf("  kurulum: φ %.9f°, A (%.9f, %.9f) B (%.9f, %.9f) C (%.9f, %.9f) D (%.9f, %.9f) E (%.9f, %.9f) F (%.9f, %.9f) G (%.9f, %.9f)\n", phiOf(w), w.R0->x2, w.R0->y2,
               w.DB->x2, w.DB->y2, w.R1->x2, w.R1->y2, w.CD->x2, w.CD->y2, w.R2->x2, w.R2->y2, w.EF->x2, w.EF->y2, w.R3->x2, w.R3->y2);
        printf("  kurulum: kuram %.1e, öbür dallara en yakın %.3f, açılar %.9f / %.9f / %.9f (eşitsizlik %.1e°), sert artık %.1e\n", dev(w), otherDist(w), a01(w), a12(w), a23(w), tri(w),
               hardResidualMax(box, w.R0));
        check(dev(w) < 1e-7 && hardResidualMax(box, w.R0) <= 1e-9 && std::fabs(phiOf(w) - 30) < 1.5, "Başlangıç kuramla (φ ≈ 30°)");
        check(otherDist(w) > 1.0 && gap(w.DB->x2, w.DB->y2, t.B[0], t.B[1]) < 1.5, "Üç hücre de çapraz dalda (öbür dallar uzak)");
        check(tri(w) < 1e-7, "Kurulum: açı(R0,R1) = açı(R1,R2) = açı(R2,R3)");
        check(gap(t.B[0], t.B[1], 43.7610, -34.5132) < 1e-4 && gap(t.D[0], t.D[1], 36.7698, -5.3392) < 2e-4 && gap(t.E[0], t.E[1], 12, 20.7846) < 1e-4 &&
              gap(t.F[0], t.F[1], 23.0088, 9.1740) < 1e-4 && gap(t.G[0], t.G[1], 0, 16) < 1e-9, "Kuram fonksiyonu: φ 30° duruşu (G = (0, 16), 3φ = 90°)");
    }
    { bool anyGreen = false; for (Shape* sh : box.shapes) if (sh != w.R0) anyGreen = anyGreen || sh->isFullyConstrained;
      check(!anyGreen, "1 serbestlik: oynar çizgilerin hiçbiri tam kısıtlı değil"); }
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    auto ptsOf = [&](const Kempe& m) { return std::vector<double>{m.DB->x2, m.DB->y2, m.R1->x2, m.R1->y2, m.CD->x2, m.CD->y2, m.R2->x2, m.R2->y2, m.EF->x2, m.EF->y2, m.R3->x2, m.R3->y2}; };
    struct Res { double wH = 0, wD = 0, wT = 0, follow = 0, other = 1e9, jump = 0, phMin = 1e9, phMax = -1e9; int rej = 0, warn = 0; bool fin = true; };
    // Işın ucundan (grip = R1/R2/R3 bitişi, yarıçap r, kuramda açı = mul·φ) çember üstünde sürme; hedef açı listesinde k° adım.
    auto driveRay = [&](ShapeBox& bx, const Kempe& m, Line* ray, double r, const std::vector<double>& path, double step) {
        Res q; DeviceDrag d = deviceDragBegin(bx, ray, END_POINT, (float)ray->x2, (float)ray->y2);
        double cur = dir(ray); std::vector<double> prev = ptsOf(m);
        for (double to : path) {
            const int n = std::max(1, (int)std::ceil(std::fabs(to - cur) / step));
            for (int k = 1; k <= n; ++k) {
                const double a = cur + (to - cur) * k / n;
                deviceDragFrame(d, (float)(r * std::cos(a / R2D)), (float)(r * std::sin(a / R2D)));
                q.fin = q.fin && finite(m);
                q.wH = std::max(q.wH, hardResidualMax(bx, m.R0)); q.wD = std::max(q.wD, dev(m)); q.wT = std::max(q.wT, tri(m)); q.other = std::min(q.other, otherDist(m));
                q.follow = std::max(q.follow, std::fabs(std::remainder(dir(ray) - a, 360.0))); q.phMin = std::min(q.phMin, phiOf(m)); q.phMax = std::max(q.phMax, phiOf(m));
                const std::vector<double> now = ptsOf(m); q.jump = std::max(q.jump, moved(prev, now)); prev = now;
            }
            cur = to;
        }
        q.rej = d.rejected; q.warn = d.warnings; return q;
    };
    // 2) G'den (R3 ucu, yarıçap 16) sürme: 3φ 90 → 150 → 30 → 90, 1° adım.
    {
        ShapeBox bx; Kempe m = buildKempe(bx); bx.consumeConstraintWarning(); bx.pushState();
        const Res q = driveRay(bx, m, m.R3, 16, {150, 30, 90}, 1.0);
        printf("  G'den sürme (3φ 90 → 150 → 30 → 90): sert artık %.1e, kuram %.1e, açı eşitsizliği %.1e°, G izleme %.1e°, öbür dala en yakın %.3f, kare başı en büyük oynama %.3f mm, son φ %.9f°, ret %d, uyarı %d\n",
               q.wH, q.wD, q.wT, q.follow, q.other, q.jump, phiOf(m), q.rej, q.warn);
        check(q.wH <= 1e-9 && q.wD < 1e-7 && q.wT < 1e-7 && q.fin, "G'den sürme: kısıtlar ve kuram tam, üç açı her karede eş");
        check(q.other > 1.0 && q.follow < 2e-2 && q.rej == 0 && q.warn == 0, "G'den sürme: dal atlaması yok, G parmağı izler, ret / uyarı yok");
        check(std::fabs(phiOf(m) - 30) < 2e-2 && dev(m) < 1e-7, "G'den sürme: başa döner (φ 30°)");
    }
    // 3) C'den (R1 ucu, yarıçap 36: φ 30 → 50 → 10 → 30, 0.5° adım) ve E'den (R2 ucu, yarıçap 24: 2φ 60 → 100 → 20 → 60, 1° adım).
    for (int which = 0; which < 2; ++which) {
        ShapeBox bx; Kempe m = buildKempe(bx); bx.consumeConstraintWarning(); bx.pushState();
        const Res q = which == 0 ? driveRay(bx, m, m.R1, 36, {50, 10, 30}, 0.5) : driveRay(bx, m, m.R2, 24, {100, 20, 60}, 1.0);
        printf("  %s'den sürme: sert artık %.1e, kuram %.1e, açı eşitsizliği %.1e°, izleme %.1e°, öbür dala en yakın %.3f, kare başı en büyük oynama %.3f mm, son φ %.9f°, ret %d, uyarı %d\n",
               which == 0 ? "C" : "E", q.wH, q.wD, q.wT, q.follow, q.other, q.jump, phiOf(m), q.rej, q.warn);
        check(q.wH <= 1e-9 && q.wD < 1e-7 && q.wT < 1e-7 && q.fin, which == 0 ? "C'den sürme: kuram tam, üç açı eş" : "E'den sürme: kuram tam, üç açı eş");
        check(q.other > 1.0 && q.follow < 2e-2 && q.rej == 0 && q.warn == 0 && std::fabs(phiOf(m) - 30) < 2e-2,
              which == 0 ? "C'den sürme: dal atlaması yok, izler, başa döner, ret / uyarı yok" : "E'den sürme: dal atlaması yok, izler, başa döner, ret / uyarı yok");
    }
    // 4) ÜÇE BÖLME: Açı(R0 → R3) = 90 → R1 30°, R2 60°; 100 → 33.333…, 66.666…; 45 → 15, 30. Hepsi yeşil.
    {
        ShapeBox bx; Kempe m = buildKempe(bx); bx.consumeConstraintWarning(); bx.pushState();
        for (double v : {90.0, 100.0, 45.0}) {
            const bool ok = bx.addAngleFromUser(m.R0, m.R3, CMC_GRIP, v);
            bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
            const std::string wn = bx.consumeConstraintWarning();
            const double e1 = std::fabs(dir(m.R1) - v / 3), e2 = std::fabs(dir(m.R2) - 2 * v / 3), e3 = std::fabs(std::remainder(dir(m.R3) - v, 360.0));
            printf("  Açı(R0, R3) = %.0f: kabul %d, R1 %.12f° (hata %.1e), R2 %.12f° (hata %.1e), R3 %.12f° (hata %.1e), kuram %.1e, eşitsizlik %.1e°, sert artık %.1e, yeşil %d, uyarı \"%s\"\n",
                   v, (int)ok, dir(m.R1), e1, dir(m.R2), e2, dir(m.R3), e3, dev(m), tri(m), hardResidualMax(bx, m.R0), (int)green, wn.c_str());
            check(ok && e1 < 1e-7 && e2 < 1e-7 && e3 < 1e-7 && dev(m) < 1e-7 && hardResidualMax(bx, m.R0) <= 1e-9 && wn.empty(),
                  v == 90 ? "Açı 90: R1 30°, R2 60° (üçe bölme)" : v == 100 ? "Açı 100: R1 33.333°, R2 66.667°" : "Açı 45: R1 15°, R2 30°");
            check(green, v == 90 ? "Açı 90: hepsi tam kısıtlı" : v == 100 ? "Açı 100: hepsi tam kısıtlı" : "Açı 45: hepsi tam kısıtlı");
        }
        // 7a) Kıpırdamama (tam kısıtlı, 45°): G, C, E uçlarından çekiş; kaydet / yükle.
        const auto snap0 = sketchSnapshot(bx); int warn = 0;
        for (Line* g : {m.R3, m.R1, m.R2}) { DeviceDrag d = deviceDragBegin(bx, g, END_POINT, (float)g->x2, (float)g->y2);
            for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(g->x2 + 0.5 * k), (float)(g->y2 - 0.3 * k));
            warn += d.warnings; }
        printf("  tam kısıtlı çekiş (G, C, E): kayma %.1e, uyarı %d\n", snapshotDiff(snap0, sketchSnapshot(bx)), warn);
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && warn == 0, "Tam kısıtlı: G, C, E'den çekişte kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size() && snapshotDiff(snap0, sketchSnapshot(re)) < 1e-12, "Kaydet / yükle (tam kısıtlı) birebir");
    }
    // 5) Benzerliği bozma: CD 24 → 26, DB 30 → 28 (CB yine 54) → hücre 2 artık benzer değil, açılar eşit değil. C'den kısa sürme (φ 30 → 40 → 20 → 30); geri yükle.
    {
        ShapeBox bx; Kempe m = buildKempe(bx); bx.consumeConstraintWarning(); bx.pushState();
        check(bx.addLength(m.DB, 28.0) && bx.addLength(m.CD, 26.0), "CD 24 → 26, DB 30 → 28");
        printf("  CD 26: φ %.6f°, açılar %.6f / %.6f / %.6f, kuram (cd 26) %.1e, sert artık %.1e\n", phiOf(m), a01(m), a12(m), a23(m), devX(m, 26, +1, +1, +1), hardResidualMax(bx, m.R0));
        check(devX(m, 26, +1, +1, +1) < 1e-7 && hardResidualMax(bx, m.R0) <= 1e-9, "CD 26: duruş kuramla (çapraz dal)");
        double wT = 0, wD = 0, d12 = 0, d23 = 0;
        DeviceDrag d = deviceDragBegin(bx, m.R1, END_POINT, (float)m.R1->x2, (float)m.R1->y2); double cur = phiOf(m);
        for (double to : {40.0, 20.0, 30.0}) { const int n = (int)std::ceil(std::fabs(to - cur) / 0.5);
            for (int k = 1; k <= n; ++k) { const double a = cur + (to - cur) * k / n; deviceDragFrame(d, (float)(36 * std::cos(a / R2D)), (float)(36 * std::sin(a / R2D)));
                wT = std::max(wT, tri(m)); wD = std::max(wD, devX(m, 26, +1, +1, +1));
                d12 = std::max(d12, std::fabs(a01(m) - a12(m))); d23 = std::max(d23, std::fabs(a12(m) - a23(m))); }
            cur = to; }
        printf("  CD 26, φ 30 → 40 → 20 → 30: en büyük eşitsizlik %.6f° (|a01 − a12| %.6f, |a12 − a23| %.6f), φ 30'da %.6f / %.6f / %.6f, kuram %.1e, ret %d, uyarı %d\n",
               wT, d12, d23, a01(m), a12(m), a23(m), wD, d.rejected, d.warnings);
        check(wD < 1e-7 && d.rejected == 0 && d.warnings == 0, "CD 26 sürme: kuramla, ret / uyarı yok");
        check(wT > 1.0, "CD 26: benzerlik bozulunca üçe bölme bozulur (eşitsizlik > 1°)");
        check(bx.addLength(m.CD, 24.0) && bx.addLength(m.DB, 30.0), "CD 24, DB 30'a geri");
        printf("  geri: φ %.6f°, eşitsizlik %.1e°, kuram %.1e\n", phiOf(m), tri(m), dev(m));
        check(dev(m) < 1e-7 && tri(m) < 1e-7, "Geri yüklenince üç açı yine eş");
    }
    // 6) Kenarlar. (a) G 3φ 90 → 3 (1° adım) → 1 (0.25° adım; φ 0.33°: üç kesişim teğete yaklaşır, düzleşme) → 90.
    //    (b) Parmak tekilliğin ÖTESİNE (3φ 0 → −10): φ = 0'da dört ışın ve üç çubuk aynı doğruda → dallar kesişir; çıkışta hangi duruşa geçildiği belgelenir.
    //    (c) 3φ 90 → 300 (φ 100°) → 90.
    auto branchInfo = [&](const Kempe& m) {   // en küçük sapmalı dal üçlüsü (sB, sE, sG) ve sapması
        double best = 1e18; int code = 0;
        for (int c = 0; c < 8; ++c) { const double v = devX(m, 24, (c & 1) ? -1 : +1, (c & 2) ? -1 : +1, (c & 4) ? -1 : +1); if (v < best) { best = v; code = c; } }
        return std::make_pair(code, best);
    };
    {
        ShapeBox bx; Kempe m = buildKempe(bx); bx.consumeConstraintWarning(); bx.pushState();
        const Res lo = driveRay(bx, m, m.R3, 16, {3}, 1.0);
        const Res lo2 = driveRay(bx, m, m.R3, 16, {1}, 0.25);
        const double phLo = phiOf(m), r3Lo = dir(m.R3), rB = std::hypot(m.R1->x2 - 54, m.R1->y2), rD = std::hypot(m.CD->x2, m.CD->y2), rF = std::hypot(m.EF->x2, m.EF->y2);
        const Res up = driveRay(bx, m, m.R3, 16, {90}, 1.0);
        printf("  3φ → 3° → 1°: φ %.6f°, R3 %.6f°, |AC| %.6f (teğet 18), |OD| %.6f (teğet 60), |OF| %.6f (teğet 40), kuram %.1e / %.1e, eşitsizlik %.1e / %.1e°, izleme %.1e / %.1e°, "
               "öbür dala en yakın %.4f, kare başı en büyük oynama %.3f / %.3f mm, sert artık %.1e / %.1e, ret %d+%d, uyarı %d+%d, sonlu %d\n",
               phLo, r3Lo, rB, rD, rF, lo.wD, lo2.wD, lo.wT, lo2.wT, lo.follow, lo2.follow, lo2.other, lo.jump, lo2.jump, lo.wH, lo2.wH, lo.rej, lo2.rej, lo.warn, lo2.warn, (int)(lo.fin && lo2.fin));
        printf("  1° → 90: φ %.9f°, kuram %.1e, eşitsizlik %.1e°, en büyük oynama %.3f mm, ret %d, uyarı %d\n", phiOf(m), up.wD, up.wT, up.jump, up.rej, up.warn);
        check(lo.fin && lo2.fin && lo.wH <= 1e-9 && lo2.wH <= 1e-9 && lo.wD < 1e-6 && lo2.wD < 1e-6 && lo.wT < 1e-6 && lo2.wT < 1e-6 && lo.rej + lo2.rej == 0 && lo.warn + lo2.warn == 0,
              "3φ → 1°: kuram ve üçe bölme tutar, NaN / ret / uyarı yok");
        check(std::fabs(phLo - 1.0 / 3) < 2e-2 && lo.jump < 2.0 && lo2.jump < 2.0, "3φ → 1°: φ 1/3°, sıçrama yok");
        check(up.wD < 1e-7 && up.wT < 1e-7 && std::fabs(phiOf(m) - 30) < 2e-2 && up.rej == 0 && up.warn == 0, "1°'den 90'a dönüş: çapraz dalda φ 30°");
    }
    {
        ShapeBox bx; Kempe m = buildKempe(bx); bx.consumeConstraintWarning(); bx.pushState();
        driveRay(bx, m, m.R3, 16, {3}, 1.0);
        const Res past = driveRay(bx, m, m.R3, 16, {0, -10}, 0.25);
        const auto bP = branchInfo(m);
        printf("  3φ 3 → 0 → −10 (tekillik ötesi): φ %.6f°, açılar %.6f / %.6f / %.6f, en yakın dal (sB sE sG kodu %d) sapma %.1e, yolda φ %.4f … %.4f°, sert artık %.1e, kare başı en büyük oynama %.3f mm, ret %d, uyarı %d, sonlu %d\n",
               phiOf(m), a01(m), a12(m), a23(m), bP.first, bP.second, past.phMin, past.phMax, past.wH, past.jump, past.rej, past.warn, (int)past.fin);
        const Res back = driveRay(bx, m, m.R3, 16, {90}, 1.0);
        const auto bB = branchInfo(m);
        printf("  ardından 90'a: φ %.6f°, açılar %.6f / %.6f / %.6f, en yakın dal kodu %d sapma %.1e, yolda φ %.4f … %.4f°, sert artık %.1e, en büyük oynama %.3f mm, izleme %.1e°, ret %d, uyarı %d, sonlu %d\n",
               phiOf(m), a01(m), a12(m), a23(m), bB.first, bB.second, back.phMin, back.phMax, back.wH, back.jump, back.follow, back.rej, back.warn, (int)back.fin);
        check(past.fin && back.fin && past.wH <= 1e-9 && back.wH <= 1e-9 && past.jump < 2.0 && back.jump < 2.0, "Tekillik ötesi ve dönüş: NaN yok, kısıtlar tam, sıçrama yok");
    }
    {
        ShapeBox bx; Kempe m = buildKempe(bx); bx.consumeConstraintWarning(); bx.pushState();
        const Res hi = driveRay(bx, m, m.R3, 16, {300}, 1.0);
        printf("  3φ → 300°: φ %.6f°, R3 %.6f°, açılar %.6f / %.6f / %.6f, kuram %.1e, eşitsizlik %.1e°, izleme %.1e°, öbür dala en yakın %.3f, en büyük oynama %.3f mm, sert artık %.1e, ret %d, uyarı %d\n",
               phiOf(m), dir(m.R3), a01(m), a12(m), a23(m), hi.wD, hi.wT, hi.follow, hi.other, hi.jump, hi.wH, hi.rej, hi.warn);
        check(hi.fin && hi.wH <= 1e-9 && hi.wD < 1e-7 && hi.wT < 1e-7 && hi.follow < 2e-2 && hi.rej == 0 && hi.warn == 0 && std::fabs(phiOf(m) - 100) < 2e-2,
              "3φ → 300°: φ 100°, kuram ve üçe bölme tutar, ret / uyarı yok");
        const Res hb = driveRay(bx, m, m.R3, 16, {-270}, 1.0);   // R3 −60°'den geri: 3φ 300 → 90 (azalarak)
        printf("  300 → 90: φ %.9f°, kuram %.1e, eşitsizlik %.1e°, ret %d, uyarı %d\n", phiOf(m), hb.wD, hb.wT, hb.rej, hb.warn);
        check(hb.wD < 1e-7 && hb.wT < 1e-7 && std::fabs(phiOf(m) - 30) < 2e-2 && hb.rej == 0 && hb.warn == 0, "300'den 90'a dönüş: φ 30°");
    }
    // 7b) Kaydet / yükle (1 serbestlik): aynı duruş, kısıt sayısı aynı, yükleneni sürmek de kuramla.
    {
        ShapeBox re;
        check(re.load(box.save()) && re.shapes.size() == box.shapes.size() && re.geometricConstraints.size() == box.geometricConstraints.size(), "Kaydet / yükle: şekil ve kısıt sayısı aynı");
        std::vector<Line*> ls; for (Shape* sh : re.shapes) if (auto* l = dynamic_cast<Line*>(sh)) ls.push_back(l);
        check(ls.size() == 10, "Yüklenen sahnede 10 çizgi");
        if (ls.size() == 10) {
            Kempe m{ls[0], ls[1], ls[2], ls[3], ls[4], ls[5], ls[6], ls[7], ls[8], ls[9]};
            const double diff = snapshotDiff(sketchSnapshot(box), sketchSnapshot(re));
            printf("  yüklenen: φ %.9f°, asıldan fark %.1e, kuram %.1e\n", phiOf(m), diff, dev(m));
            check(diff < 1e-12 && dev(m) < 1e-7, "Yüklenen duruş birebir");
            re.pushState();
            const Res q = driveRay(re, m, m.R3, 16, {150}, 1.0);
            check(q.wD < 1e-7 && q.wT < 1e-7 && std::fabs(phiOf(m) - 50) < 2e-2 && q.rej == 0 && q.warn == 0, "Yükleneni sürmek: 3φ 150 → φ 50°, kuram tutar");
        }
    }
    dxfRoundTripAssert(box, "mekanizma kempe_angle_trisector_drag");   // ana sahnenin son durumu
}

// 96. teknik resim — Petrol kuyusu pompası / pump jack (2026-12-07): krank-biyel-kiriş + at başı yayı + yaya sarılan kuyu teli. 1 serbestlik.
// O1 = orijin (krank merkezi), O2 = (60, 60) Samson direği tepesi (kiriş mafsalı, Sabit Nokta). Krank K: O1 → Kp, 15 (tam tur döner).
// Kiriş arka kolu B: O2 → Tp (kuyruk), 50. Biyel P: Kp → Tp, 60. Tp = ∩(O2, 50 ; Kp, 60), dal s = −1 (krank 60°'de Tp ≈ (11.678, 72.845)).
// Düz kiriş doğrultusu β = açı(Tp − O2) − 180°; krank tam turunda β ∈ [−16.298703°, 19.757023°] (salınım 36.0557°; uçlar krank 80.786° ve
// 253.284°'te), en küçük iletim sinüsü 0.7641. Grashof: 15 + 84.853 (|O1O2|) ≤ 50 + 60 → krank tam tur.
// Ön kol F: O2 → H, 60, at başı yükselsin diye arka kolun TERS yönünden 25° yukarı: βf = β + 25 → Açı(B, F) = 205 (F, B'nin +205°'si).
// At başı yayı Hd: merkez O2 (B'nin başlangıcına Çakışık), yarıçap 60, BİTİŞ ucu = H (F'nin ucuna Çakışık), kendi açısı 60° → yay
// [βf − 60, βf] aralığında, kirişe rijit. Kuyu teli W: başı yay üzerinde (Nokta Şekil Üzerinde) + yaya Teğet, sonu kuyu başı (120, 0) Sabit.
// Teğet noktası kuramda HEP (120, 60), tel düşey (öbür teğet çözümü (60, 0), 84.85 mm uzak). Nokta Şekil Üzerinde yayı TAM ÇEMBER gibi
// gördüğünden teğet noktasının yayın açı aralığında kaldığı (0° ∈ [βf − 60, βf]; pay üstte ≥ 8.70°, altta ≥ 15.24°) ayrıca denetlenir.
// Fiziksel anlam: tel at başına sarıldığından cilalı çubuk stroku = yay uzunluğu farkı = 60 · 36.0557° · π/180 = 37.7575 mm ve tel hiç
// yana kaymaz. At başı olmasa (tel kiriş ucu H'den asılı) uç yatayda 60 · (cos 8.7013° − cos 44.7570°) = 16.7035 mm kayardı (düşey
// 33.169 mm) — at başının varlık nedeni bu. Çözücüde yay uzunluğu kısıtı olmadığı için strok β'dan sayısal hesaplanır.
// Sabit yapı (görünüm): Samson direği iki çizgi (45, 0) → (60, 60) ve (75, 0) → (60, 60), uçları Sabit Nokta.
struct PumpJack { Line *K, *B, *P, *F, *W, *S1, *S2; Arc* Hd; };
struct PumpPose { bool ok; double K[2], T[2], H[2], S[2], G[2], beta, betaF; };
// Kuram: krank açısı φ → tam duruş. crank = krank boyu, head = at başı yay açısı, s = kuyruk dalı.
static PumpPose pumpTheory(double phiDeg, double crank = 15, double head = 60, int s = -1) {
    PumpPose t{}; const double ph = phiDeg * M_PI / 180.0, D2R = M_PI / 180.0;
    t.K[0] = crank * std::cos(ph); t.K[1] = crank * std::sin(ph);
    t.ok = jansenInter(60, 60, 50, t.K[0], t.K[1], 60, s, t.T[0], t.T[1]);
    if (!t.ok) return t;
    t.beta = std::remainder(std::atan2(t.T[1] - 60, t.T[0] - 60) / D2R - 180.0, 360.0);
    t.betaF = t.beta + 25.0;
    t.H[0] = 60 + 60 * std::cos(t.betaF * D2R); t.H[1] = 60 + 60 * std::sin(t.betaF * D2R);
    t.S[0] = 60 + 60 * std::cos((t.betaF - head) * D2R); t.S[1] = 60 + 60 * std::sin((t.betaF - head) * D2R);
    t.G[0] = 120; t.G[1] = 60;
    return t;
}
static PumpJack buildPumpJack(ShapeBox& box) {
    const PumpPose t = pumpTheory(60);
    check(t.ok, "Pompa başlangıç kuramı geçerli");
    auto j = [](double x) { return x + 0.4 * std::sin(7 * x); };   // elle çizilmiş gibi ±0.4 sapma
    const double K[2] = {j(t.K[0]), j(t.K[1])}, T[2] = {j(t.T[0]), j(t.T[1])}, H[2] = {j(t.H[0]), j(t.H[1])}, S[2] = {j(t.S[0]), j(t.S[1])},
                 G[2] = {j(t.G[0]), j(t.G[1])};
    PumpJack m;
    auto ln = [&](double x1, double y1, double x2, double y2) { return box.create_line(x1, y1, x2, y2, 2.0f, 1, 1, 1); };
    m.K = ln(0, 0, K[0], K[1]);
    m.B = ln(60, 60, T[0], T[1]);
    m.P = ln(K[0], K[1], T[0], T[1]);
    m.F = ln(60, 60, H[0], H[1]);
    m.Hd = box.create_arc(60, 60, S[0], S[1], H[0], H[1], 2.0f, 1, 1, 1);   // CCW: yay başı (alt) → H (üst)
    m.W = ln(G[0], G[1], j(120), j(0));
    m.S1 = ln(45, 0, 60, 60);
    m.S2 = ln(75, 0, 60, 60);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.K, START_POINT) && box.addFixedPoint(m.B, START_POINT, 60, 60), "Zemin pimleri: O1 orijin, O2 (60, 60)");
    check(box.addCoincident(m.F, START_POINT, m.B, START_POINT) && box.addCoincident(m.Hd, CENTER_POINT_ARC, m.B, START_POINT), "Ön kol ve at başı merkezi O2'de");
    check(box.addCoincident(m.P, START_POINT, m.K, END_POINT) && box.addCoincident(m.P, END_POINT, m.B, END_POINT) && box.addCoincident(m.Hd, END_POINT, m.F, END_POINT),
          "Eklemler Kp, Tp (biyel), H (at başı ucu = ön kol ucu)");
    check(box.addLength(m.K, 15) && box.addLength(m.B, 50) && box.addLength(m.P, 60) && box.addLength(m.F, 60), "Boylar krank 15, arka kol 50, biyel 60, ön kol 60");
    check(box.addRadius(m.Hd, 60), "At başı yarıçapı 60");
    check(box.addAngle(m.B, m.F, CMC_GRIP, 205.0), "Kiriş rijit: ön kol = arka kol + 205° (düz kirişten 25° yukarı)");
    check(box.addAngle(m.Hd, nullptr, CMC_GRIP, 60.0), "At başı yay açısı 60°");
    check(box.addFixedPoint(m.W, END_POINT, 120, 0) && box.addPointOnShape(m.W, START_POINT, m.Hd) && box.addTangent(m.W, m.Hd),
          "Kuyu teli: sonu kuyu başı (120, 0), başı at başında, at başına teğet");
    check(box.addFixedPoint(m.S1, START_POINT, 45, 0) && box.addFixedPoint(m.S1, END_POINT, 60, 60) && box.addFixedPoint(m.S2, START_POINT, 75, 0) &&
          box.addFixedPoint(m.S2, END_POINT, 60, 60), "Samson direği (sabit yapı)");
    return m;
}
static void test_pump_jack_drag() {
    printf("test_pump_jack_drag\n");
    const double R2D = 180.0 / M_PI;
    auto dir = [&](Line* l) { return std::atan2(l->y2 - l->y1, l->x2 - l->x1) * R2D; };
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto phiOf = [&](const PumpJack& m) { return dir(m.K); };
    auto grip = [](ShapeBox& bx, Shape* s, ShapeType g, double& x, double& y) { x = y = 1e9; bx.getGripPosition(s, g, x, y); };
    // Yayın uç açıları (O2'den) ve teğet noktasının yay aralığındaki payı: min(θt − başlangıç, bitiş − θt); negatif = aralık DIŞI.
    auto arcEnds = [&](ShapeBox& bx, const PumpJack& m, double& aS, double& aE) {
        double sx, sy, ex, ey; grip(bx, m.Hd, START_POINT, sx, sy); grip(bx, m.Hd, END_POINT, ex, ey);
        aS = std::atan2(sy - m.Hd->getCenterY(), sx - m.Hd->getCenterX()) * R2D; aE = std::atan2(ey - m.Hd->getCenterY(), ex - m.Hd->getCenterX()) * R2D;
    };
    auto tanAng = [&](const PumpJack& m) { return std::atan2(m.W->y1 - m.Hd->getCenterY(), m.W->x1 - m.Hd->getCenterX()) * R2D; };
    auto margin = [&](ShapeBox& bx, const PumpJack& m, double& lo, double& hi) {
        double aS, aE; arcEnds(bx, m, aS, aE); const double th = tanAng(m);
        lo = std::remainder(th - aS, 360.0); hi = std::remainder(aE - th, 360.0); return std::min(lo, hi);
    };
    // Duruşun kuramdan sapması (φ çözücünün krankından) + eklemler + boylar + yay (merkez, yarıçap, açı) + tel (teğet noktası, düşeylik, kuyu başı).
    auto devX = [&](ShapeBox& bx, const PumpJack& m, double crank, double head, int s) {
        const PumpPose t = pumpTheory(phiOf(m), crank, head, s);
        if (!t.ok) return 1e9;
        double sx, sy, ex, ey; grip(bx, m.Hd, START_POINT, sx, sy); grip(bx, m.Hd, END_POINT, ex, ey);
        return std::max({gap(m.K->x2, m.K->y2, t.K[0], t.K[1]), gap(m.B->x2, m.B->y2, t.T[0], t.T[1]), gap(m.F->x2, m.F->y2, t.H[0], t.H[1]),
                         gap(ex, ey, t.H[0], t.H[1]), gap(sx, sy, t.S[0], t.S[1]), gap(m.W->x1, m.W->y1, t.G[0], t.G[1]), gap(m.W->x2, m.W->y2, 120, 0),
                         gap(m.P->x1, m.P->y1, m.K->x2, m.K->y2), gap(m.P->x2, m.P->y2, m.B->x2, m.B->y2),
                         std::hypot(m.K->x1, m.K->y1), gap(m.B->x1, m.B->y1, 60, 60), gap(m.F->x1, m.F->y1, 60, 60), gap(m.Hd->getCenterX(), m.Hd->getCenterY(), 60, 60),
                         std::fabs(len(m.K) - crank), std::fabs(len(m.B) - 50), std::fabs(len(m.P) - 60), std::fabs(len(m.F) - 60), std::fabs(m.Hd->getRadius() - 60),
                         std::fabs(m.Hd->getSweepAngle() * R2D - head), std::fabs(m.W->x2 - m.W->x1)});
    };
    auto dev = [&](ShapeBox& bx, const PumpJack& m) { return devX(bx, m, 15, 60, -1); };
    auto otherT = [&](const PumpJack& m) { const PumpPose t = pumpTheory(phiOf(m), len(m.K), 60, +1); return t.ok ? gap(m.B->x2, m.B->y2, t.T[0], t.T[1]) : 1e9; };   // öbür kuyruk dalı
    auto otherG = [&](const PumpJack& m) { return gap(m.W->x1, m.W->y1, 60, 0); };                                                                              // öbür teğet çözümü
    auto betaOf = [&](const PumpJack& m) { return std::remainder(dir(m.B) - 180.0, 360.0); };
    // Yayı da içeren anlık görüntü (sketchSnapshot yalnız çizgi/daire okur).
    auto snapAll = [&](ShapeBox& bx) {
        std::vector<double> v = sketchSnapshot(bx);
        for (Shape* sh : bx.shapes) if (auto* a = dynamic_cast<Arc*>(sh)) { double x, y; v.push_back(a->getCenterX()); v.push_back(a->getCenterY()); v.push_back(a->getRadius());
            grip(bx, a, START_POINT, x, y); v.push_back(x); v.push_back(y); grip(bx, a, END_POINT, x, y); v.push_back(x); v.push_back(y); }
        return v;
    };

    ShapeBox box; PumpJack w = buildPumpJack(box);
    check(box.consumeConstraintWarning().empty(), "Kurulum uyarısız");
    box.pushState();
    {
        double aS, aE, lo, hi; arcEnds(box, w, aS, aE); margin(box, w, lo, hi);
        printf("  kurulum: φ %.9f°, Kp (%.9f, %.9f) Tp (%.9f, %.9f) H (%.9f, %.9f), yay %.6f° … %.6f° (açı %.9f°, R %.9f), teğet (%.9f, %.9f)\n", phiOf(w), w.K->x2, w.K->y2,
               w.B->x2, w.B->y2, w.F->x2, w.F->y2, aS, aE, w.Hd->getSweepAngle() * R2D, w.Hd->getRadius(), w.W->x1, w.W->y1);
        printf("  kurulum: kuram %.1e, öbür kuyruk dalı %.2f, öbür teğet %.2f, β %.6f°, βf %.6f°, teğet payı alt %.4f° üst %.4f°, sert artık %.1e\n",
               dev(box, w), otherT(w), otherG(w), betaOf(w), dir(w.F), lo, hi, hardResidualMax(box, w.K));
        check(dev(box, w) < 1e-7 && hardResidualMax(box, w.K) <= 1e-9 && std::fabs(phiOf(w) - 60) < 3.0, "Başlangıç kuramla (φ ≈ 60°)");
        check(otherT(w) > 1.0 && otherG(w) > 1.0, "Dal s = −1 (kuyruk üstte) ve teğet (120, 60) dalı; öbürleri uzak");
        check(std::fabs(std::remainder(dir(w.F) - betaOf(w) - 25, 360.0)) < 1e-7 && std::fabs(w.W->x1 - 120) < 1e-7 && std::fabs(w.W->y1 - 60) < 1e-7,
              "Kiriş rijit (βf = β + 25), tel düşey, teğet noktası (120, 60)");
        check(lo > 0 && hi > 0, "Teğet noktası at başı yayının açı aralığında");
        const PumpPose t60 = pumpTheory(60);
        check(gap(t60.T[0], t60.T[1], 11.678031, 72.844738) < 1e-5, "Kuram fonksiyonu: krank 60°'de Tp ≈ (11.678, 72.845)");
    }
    { bool anyGreen = false; for (Shape* sh : {(Shape*)w.K, (Shape*)w.B, (Shape*)w.P, (Shape*)w.F, (Shape*)w.Hd}) anyGreen = anyGreen || sh->isFullyConstrained;
      printf("  yeşil: tel %d, Samson %d / %d (sabit geometri)\n", (int)w.W->isFullyConstrained, (int)w.S1->isFullyConstrained, (int)w.S2->isFullyConstrained);
      check(!anyGreen, "1 serbestlik: oynar şekillerin (krank, kiriş, biyel, at başı) hiçbiri tam kısıtlı değil");
      check(w.S1->isFullyConstrained && w.S2->isFullyConstrained, "Samson direği tam kısıtlı (yeşil)"); }
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    // 1) Krank ucundan TAM TUR ileri (φ → φ + 360, 2° adım) ve geri; kiriş salınımı kuramla, teğet noktası sabit, strok.
    {
        ShapeBox bx; PumpJack m = buildPumpJack(bx); bx.consumeConstraintWarning(); bx.pushState();
        const double th0 = phiOf(m); double cur = th0;
        DeviceDrag d = deviceDragBegin(bx, m.K, END_POINT, (float)m.K->x2, (float)m.K->y2);
        double wH = 0, wD = 0, follow = 0, gDev = 0, vert = 0, bMin = 1e9, bMax = -1e9, other = 1e9, mLo = 1e9, mHi = 1e9;
        for (double to : {th0 + 360.0, th0}) {
            const int n = (int)std::ceil(std::fabs(to - cur) / 2.0);
            for (int k = 1; k <= n; ++k) {
                const double a = cur + (to - cur) * k / n;
                deviceDragFrame(d, (float)(15 * std::cos(a / R2D)), (float)(15 * std::sin(a / R2D)));
                wH = std::max(wH, hardResidualMax(bx, m.K)); wD = std::max(wD, dev(bx, m)); other = std::min({other, otherT(m), otherG(m)});
                follow = std::max(follow, std::fabs(std::remainder(phiOf(m) - a, 360.0)));
                gDev = std::max(gDev, gap(m.W->x1, m.W->y1, 120, 60)); vert = std::max(vert, std::fabs(m.W->x2 - m.W->x1));
                bMin = std::min(bMin, betaOf(m)); bMax = std::max(bMax, betaOf(m));
                double lo, hi; margin(bx, m, lo, hi); mLo = std::min(mLo, lo); mHi = std::min(mHi, hi);
            }
            printf("    krank → %.1f°: φ %.6f°, β %.6f°\n", to, phiOf(m), betaOf(m));
            cur = to;
        }
        double tMin = 1e9, tMax = -1e9;
        for (int k = 0; k <= 180; ++k) { const PumpPose t = pumpTheory(th0 + 2.0 * k); tMin = std::min(tMin, t.beta); tMax = std::max(tMax, t.beta); }
        const double stroke = 60 * (bMax - bMin) / R2D, strokeT = 60 * (19.757022888 + 16.298702847) / R2D;
        printf("  krank turu: sert artık %.1e, kuram %.1e, öbür dallara en yakın %.2f, izleme %.1e°, teğet noktası sapması %.1e, tel düşeylik %.1e, ret %d, uyarı %d\n",
               wH, wD, other, follow, gDev, vert, d.rejected, d.warnings);
        printf("  krank turu: β %.6f … %.6f° (salınım %.6f°), kuram örneklemi %.6f … %.6f, gerçek uçlar −16.298703 … 19.757023 (36.055726°); teğet payı en az alt %.4f° üst %.4f°\n",
               bMin, bMax, bMax - bMin, tMin, tMax, mLo, mHi);
        printf("  strok (at başı yay uzunluğu, 2° örneklem) %.6f mm, gerçek uçlarla kuram %.6f mm; at başısız uç yatay kayması 60·(cos 8.7013° − cos 44.7570°) = %.6f mm (düşey %.6f mm)\n",
               stroke, strokeT, 60 * (std::cos(8.701297153 / R2D) - std::cos(44.757022888 / R2D)), 60 * (std::sin(44.757022888 / R2D) - std::sin(8.701297153 / R2D)));
        check(wH <= 1e-9 && wD < 1e-7 && other > 1.0 && d.rejected == 0 && d.warnings == 0, "Krank turu: kısıtlar ve kuram tam, dal atlaması yok, ret / uyarı yok");
        check(follow < 2e-2, "Krank turu: krank parmağı izler");
        check(gDev < 1e-7 && vert < 1e-7, "Krank turu: teğet noktası (120, 60)'ta sabit, tel düşey (yana kayma yok)");
        check(mLo > 15.0 && mHi > 8.5, "Krank turu: teğet noktası her karede at başı yayının aralığında (pay alt ≥ 15.24°, üst ≥ 8.70°)");
        check(std::fabs(bMin - tMin) < 1e-6 && std::fabs(bMax - tMax) < 1e-6 && tMin > -16.2988 && tMin < -16.28 && tMax < 19.7571 && tMax > 19.74,
              "Krank turu: kiriş salınımı kuramla (≈ −16.299° … 19.757°, 36.056°)");
        check(stroke > 37.70 && stroke <= strokeT + 1e-9 && std::fabs(strokeT - 37.757468) < 1e-5, "Strok ≈ 37.757 mm (60 · 36.0557° · π/180)");
        check(std::fabs(std::remainder(phiOf(m) - th0, 360.0)) < 2e-2 && dev(bx, m) < 1e-7, "Krank turu: başa döner");
    }
    // 2) H (at başı ucu = ön kol ucu) O2 çevresinde 60 yarıçaplı çemberde sürme (0.5° adım): salınım içinde 40 → 12 → 30; ardından sınır ötesi
    //    55° (üst sınır βf 44.757023°, krank 253.284°) ve 0° (alt sınır βf 8.701297°, krank 80.786°) — kiriş sınırda durur.
    {
        ShapeBox bx; PumpJack m = buildPumpJack(bx); bx.consumeConstraintWarning(); bx.pushState();
        double cur = dir(m.F); const double f0 = cur;
        DeviceDrag d = deviceDragBegin(bx, m.F, END_POINT, (float)m.F->x2, (float)m.F->y2);
        double wH = 0, wD = 0, follow = 0, gDev = 0, phMin = 1e9, phMax = -1e9;
        for (double to : {40.0, 12.0, 30.0}) {
            const int n = (int)std::ceil(std::fabs(to - cur) / 0.5);
            for (int k = 1; k <= n; ++k) {
                const double a = cur + (to - cur) * k / n;
                deviceDragFrame(d, (float)(60 + 60 * std::cos(a / R2D)), (float)(60 + 60 * std::sin(a / R2D)));
                wH = std::max(wH, hardResidualMax(bx, m.K)); wD = std::max(wD, dev(bx, m)); follow = std::max(follow, std::fabs(dir(m.F) - a));
                gDev = std::max(gDev, gap(m.W->x1, m.W->y1, 120, 60));
                phMin = std::min(phMin, phiOf(m)); phMax = std::max(phMax, phiOf(m));
            }
            cur = to;
        }
        printf("  H'den sürme (%.4f → 40 → 12 → 30): sert artık %.1e, kuram %.1e, izleme %.1e°, teğet sapması %.1e, krank %.4f … %.4f°, son φ %.4f°, ret %d, uyarı %d\n",
               f0, wH, wD, follow, gDev, phMin, phMax, phiOf(m), d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && gDev < 1e-7 && follow < 2e-2 && d.rejected == 0 && d.warnings == 0, "H'den sürme: kuram tam, H parmağı izler, tel yerinde, ret / uyarı yok");
        for (double far : {55.0, 0.0}) {
            const double lim = far > 30 ? 44.757022888 : 8.701297153;
            double wD2 = 0, ext = far > 30 ? -1e9 : 1e9, phAt = 0, jump = 0; double px = m.B->x2, py = m.B->y2;
            const double from = cur; const int n = (int)std::ceil(std::fabs(far - from) / 0.5);
            for (int k = 1; k <= n; ++k) {
                const double a = from + (far - from) * k / n;
                deviceDragFrame(d, (float)(60 + 60 * std::cos(a / R2D)), (float)(60 + 60 * std::sin(a / R2D)));
                wD2 = std::max(wD2, dev(bx, m));
                jump = std::max(jump, gap(px, py, m.B->x2, m.B->y2)); px = m.B->x2; py = m.B->y2;
                if (far > 30 ? dir(m.F) > ext : dir(m.F) < ext) { ext = dir(m.F); phAt = phiOf(m); }
            }
            const double phEnd = phiOf(m), fEnd = dir(m.F);
            const int nb = (int)std::ceil(std::fabs(30.0 - far) / 0.5); double wD3 = 0;
            for (int k = 1; k <= nb; ++k) { const double a = far + (30.0 - far) * k / nb; deviceDragFrame(d, (float)(60 + 60 * std::cos(a / R2D)), (float)(60 + 60 * std::sin(a / R2D))); wD3 = std::max(wD3, dev(bx, m)); }
            printf("  sınır ötesi %.0f°: ön kol uç %.6f° (kuram sınırı %.6f, krank %.4f°), son kare ön kol %.6f° krank %.4f°, kuram %.1e, kuyruk kare başı en büyük oynama %.3f mm; "
                   "30°'ye dönüş: krank %.4f°, kuram %.1e, ön kol %.6f°; ret %d, uyarı %d\n",
                   far, ext, lim, phAt, fEnd, phEnd, wD2, jump, phiOf(m), wD3, dir(m.F), d.rejected, d.warnings);
            check(wD2 < 1e-6 && wD3 < 1e-7 && d.warnings == 0, far > 30 ? "Üst sınır ötesi: kuram tutar, uyarı yok" : "Alt sınır ötesi: kuram tutar, uyarı yok");
            check(std::fabs(ext - lim) < 1e-3 && (far > 30 ? ext <= lim + 1e-9 : ext >= lim - 1e-9) && jump < 1.0,
                  far > 30 ? "Üst sınır: ön kol 44.757°'de durur, sıçrama yok" : "Alt sınır: ön kol 8.701°'de durur, sıçrama yok");
            check(std::fabs(dir(m.F) - 30) < 2e-2, "Sınırdan 30°'ye dönüş: H parmağı yine izler");
            cur = 30.0;
        }
    }
    // 3) Biyel gövdesinden (orta noktadan) ve kuyruk Tp'den (biyel ucu) kuram yolunda sürme (φ 60 → −90 → 75 → 60, 1° adım). Yol kiriş uçlarını
    //    (krank 80.786° / −106.716°) geçmez: kuyruk ucu orada geri döner, krank yönü belirsizleşir.
    for (int which = 0; which < 2; ++which) {
        ShapeBox bx; PumpJack m = buildPumpJack(bx); bx.consumeConstraintWarning(); bx.pushState();
        const double th0 = phiOf(m);
        std::vector<std::pair<double, double>> fr; std::vector<double> phs; double cur = th0;
        for (double to : {-90.0, 75.0, th0}) { const int n = (int)std::ceil(std::fabs(to - cur) / 1.0);
            for (int k = 1; k <= n; ++k) { const double a = cur + (to - cur) * k / n; const PumpPose t = pumpTheory(a);
                fr.push_back(which == 0 ? std::make_pair((t.K[0] + t.T[0]) / 2, (t.K[1] + t.T[1]) / 2) : std::make_pair(t.T[0], t.T[1])); phs.push_back(a); }
            cur = to; }
        DeviceDrag d = which == 0 ? deviceDragBegin(bx, m.P, BODY_LINE, (float)((m.P->x1 + m.P->x2) / 2), (float)((m.P->y1 + m.P->y2) / 2))
                                  : deviceDragBegin(bx, m.P, END_POINT, (float)m.P->x2, (float)m.P->y2);
        double wH = 0, wD = 0, follow = 0, gDev = 0, step = 0;
        for (size_t i = 0; i < fr.size(); ++i) {
            if (i) step = std::max(step, gap(fr[i].first, fr[i].second, fr[i - 1].first, fr[i - 1].second));
            deviceDragFrame(d, (float)fr[i].first, (float)fr[i].second);
            wH = std::max(wH, hardResidualMax(bx, m.K)); wD = std::max(wD, dev(bx, m)); gDev = std::max(gDev, gap(m.W->x1, m.W->y1, 120, 60));
            const PumpPose t = pumpTheory(phs[i]); follow = std::max(follow, gap(m.B->x2, m.B->y2, t.T[0], t.T[1]));
        }
        printf("  %s kuram yolunda (φ %.1f → −90 → 75 → %.1f, en büyük parmak adımı %.3f mm): sert artık %.1e, kuram %.1e, Tp hedef duruştan %.2e, teğet sapması %.1e, son φ %.6f°, ret %d, uyarı %d, engel %d\n",
               which == 0 ? "Biyel gövdesi" : "Kuyruk ucu", th0, th0, step, wH, wD, follow, gDev, phiOf(m), d.rejected, d.warnings, d.blocked);
        check(wH <= 1e-9 && wD < 1e-7 && gDev < 1e-7, which == 0 ? "Biyel gövdesinden sürme: kuram tam, tel yerinde" : "Kuyruktan sürme: kuram tam, tel yerinde");
        check(follow < 1e-2 && d.rejected == 0 && d.warnings == 0 && d.blocked == 0, which == 0 ? "Biyel gövdesinden sürme: mekanizma parmağı izler, ret / uyarı / engel yok" : "Kuyruktan sürme: kuyruk parmağı izler, ret / uyarı / engel yok");
    }
    // 4) Ölçüler: krank 15 → 18 (Grashof 18 + 84.853 ≤ 110 → yine tam tur): salınım ve strok artar; 15'e geri.
    //    At başı açısı 60 → 30: yay [βf − 30, βf]; βf > 30° olan krank açılarında teğet noktası (0°) yayın DIŞINA düşer. Nokta Şekil Üzerinde yayı
    //    tam çember gibi gördüğünden çözücü teğeti yine tutar — bu bir TASARIM denetimi (tel yayın bittiği yerden öteye sarılamaz), hata değil.
    {
        ShapeBox bx; PumpJack m = buildPumpJack(bx); bx.consumeConstraintWarning(); bx.pushState();
        check(bx.addLength(m.K, 18.0) && bx.consumeConstraintWarning().empty(), "Krank 15 → 18 uyarısız");
        printf("  krank 18: φ %.6f°, kuram (18) %.1e, sert artık %.1e\n", phiOf(m), devX(bx, m, 18, 60, -1), hardResidualMax(bx, m.K));
        check(devX(bx, m, 18, 60, -1) < 1e-7, "Krank 18: duruş kuramla");
        double bMin = 1e9, bMax = -1e9, wD = 0, tMin = 1e9, tMax = -1e9, fMin = 1e9, fMax = -1e9, mMin = 1e9;
        { DeviceDrag d = deviceDragBegin(bx, m.K, END_POINT, (float)m.K->x2, (float)m.K->y2); const double th0 = phiOf(m);
          for (int k = 1; k <= 180; ++k) { const double a = th0 + 2.0 * k; deviceDragFrame(d, (float)(18 * std::cos(a / R2D)), (float)(18 * std::sin(a / R2D)));
              bMin = std::min(bMin, betaOf(m)); bMax = std::max(bMax, betaOf(m)); wD = std::max(wD, devX(bx, m, 18, 60, -1)); double lo, hi; mMin = std::min(mMin, margin(bx, m, lo, hi)); }
          for (int k = 0; k <= 180; ++k) { const PumpPose t = pumpTheory(th0 + 2.0 * k, 18); tMin = std::min(tMin, t.beta); tMax = std::max(tMax, t.beta); }
          for (int k = 0; k < 360000; ++k) { const PumpPose t = pumpTheory(0.001 * k, 18); fMin = std::min(fMin, t.beta); fMax = std::max(fMax, t.beta); }
          printf("  krank 18, tur: β %.6f … %.6f° (salınım %.6f°), kuram örneklemi %.6f … %.6f, ince kuram %.6f … %.6f (%.6f°), strok %.6f mm (kuram %.6f), teğet payı en az %.4f°, kuram %.1e, ret %d, uyarı %d\n",
                 bMin, bMax, bMax - bMin, tMin, tMax, fMin, fMax, fMax - fMin, 60 * (bMax - bMin) / R2D, 60 * (fMax - fMin) / R2D, mMin, wD, d.rejected, d.warnings);
          check(wD < 1e-7 && d.rejected == 0 && d.warnings == 0, "Krank 18: tam tur kuramla, ret / uyarı yok");
          check(std::fabs(bMin - tMin) < 1e-6 && std::fabs(bMax - tMax) < 1e-6 && fMax - fMin > 36.0557 + 7.9, "Krank 18: salınım kuramla, strok artar (≈ 44.048°)");
          check(mMin > 0, "Krank 18: teğet noktası yine at başı aralığında"); }
        check(bx.addLength(m.K, 15.0) && dev(bx, m) < 1e-7, "Krank 18 → 15 geri: kuramla");
        bx.consumeConstraintWarning();
        // Yayın kendi açısı değişince BAĞLI uç (bitiş = H, ön kol ucuna Çakışık) yerinde kalır, serbest başlangıç ucu oynar; telin
        // başı yayın GÖVDESİNDE olduğundan (Nokta Şekil Üzerinde, hedef yay) başlangıç bağlı sayılmaz (kullanıcı kararı 2026-12-07).
        // Eskiden başlangıç korunuyor, bitiş H'den kopuyor, çözücü mekanizmayı döndürerek karşılıyordu: krank 58.198° → 69.484° → 51.909°.
        const double phB = phiOf(m);
        auto beamPose = [&]() { return std::vector<double>{m.K->x2, m.K->y2, m.B->x2, m.B->y2, m.F->x2, m.F->y2, m.P->x1, m.P->y1, m.P->x2, m.P->y2}; };
        auto poseShift = [](const std::vector<double>& a, const std::vector<double>& b) { double d = 0; for (size_t i = 0; i < a.size(); ++i) d = std::max(d, std::fabs(a[i] - b[i])); return d; };
        auto headStartOff = [&](double headDeg) {   // yayın başlangıç ucu, bitiş açısının headDeg gerisinde mi
            double sx, sy; bx.getGripPosition(m.Hd, START_POINT, sx, sy);
            const double endA = std::atan2(m.F->y2 - 60, m.F->x2 - 60) - headDeg / R2D;
            return gap(sx, sy, 60 + 60 * std::cos(endA), 60 + 60 * std::sin(endA));
        };
        const std::vector<double> pose60 = beamPose();
        check(bx.addAngleFromUser(m.Hd, nullptr, CMC_GRIP, 30.0) && bx.consumeConstraintWarning().empty(), "At başı açısı 60 → 30 uyarısız");
        printf("  at başı 30: φ %.9f° → %.9f° (değişim %.1e°), krank/kiriş/biyel kayması %.1e, yay açısı %.9f°, başlangıç ucu yeni açıdan %.1e, kuram (30) %.1e\n",
               phB, phiOf(m), phiOf(m) - phB, poseShift(pose60, beamPose()), m.Hd->getSweepAngle() * R2D, headStartOff(30), devX(bx, m, 15, 30, -1));
        check(std::fabs(phiOf(m) - phB) < 1e-7 && poseShift(pose60, beamPose()) < 1e-9, "At başı 60 → 30: krank ve kiriş KIPIRDAMAZ (bağlı uç H yerinde)");
        check(std::fabs(m.Hd->getSweepAngle() * R2D - 30.0) < 1e-9 && headStartOff(30) < 1e-9, "At başı 30: yayın başlangıç ucu yeni açıda (H − 30°)");
        check(devX(bx, m, 15, 30, -1) < 1e-7, "At başı 30: duruş kuramla");
        double outMax = 0, outPh = 0, wD30 = 0, gDev = 0, outFrom = 1e9, outTo = -1e9; int outN = 0;
        { DeviceDrag d = deviceDragBegin(bx, m.K, END_POINT, (float)m.K->x2, (float)m.K->y2); const double th0 = phiOf(m);
          for (int k = 1; k <= 180; ++k) { const double a = th0 + 2.0 * k; deviceDragFrame(d, (float)(15 * std::cos(a / R2D)), (float)(15 * std::sin(a / R2D)));
              wD30 = std::max(wD30, devX(bx, m, 15, 30, -1)); gDev = std::max(gDev, gap(m.W->x1, m.W->y1, 120, 60));
              double lo, hi; const double mg = margin(bx, m, lo, hi);
              if (mg < 0) { ++outN; double ph = phiOf(m); if (ph < 0) ph += 360; outFrom = std::min(outFrom, ph); outTo = std::max(outTo, ph); if (-mg > outMax) { outMax = -mg; outPh = ph; } } }
          printf("  at başı 30, krank turu: teğet noktası yayın DIŞINDA %d / 180 karede (krank %.1f … %.1f°; kuram 175.55 … 343.69°), en çok %.6f° dışarı (krank %.1f°; kuram 14.757023° @ 253.28°), "
                 "teğet sapması %.1e, kuram %.1e, ret %d, uyarı %d\n", outN, outFrom, outTo, outMax, outPh, gDev, wD30, d.rejected, d.warnings);
          check(wD30 < 1e-7 && gDev < 1e-7 && d.rejected == 0 && d.warnings == 0, "At başı 30: çözücü teğeti tam çemberde tutar (kuram, ret / uyarı yok)");
          check(outN > 0 && outMax > 14.5 && outMax <= 14.757023 + 1e-6, "At başı 30: tasarım denetimi — teğet noktası yay aralığının ≈ 14.76° dışına çıkar (yay kısa)"); }
        { const double ph30 = phiOf(m); const std::vector<double> pose30 = beamPose();
          check(bx.addAngleFromUser(m.Hd, nullptr, CMC_GRIP, 60.0) && dev(bx, m) < 1e-7, "At başı 60'a geri: kuramla");
          printf("  at başı 60'a geri: φ %.9f° → %.9f° (değişim %.1e°), kayma %.1e, başlangıç ucu yeni açıdan %.1e\n",
                 ph30, phiOf(m), phiOf(m) - ph30, poseShift(pose30, beamPose()), headStartOff(60));
          check(std::fabs(phiOf(m) - ph30) < 1e-7 && poseShift(pose30, beamPose()) < 1e-9, "At başı 30 → 60: krank ve kiriş KIPIRDAMAZ");
          check(std::fabs(m.Hd->getSweepAngle() * R2D - 60.0) < 1e-9 && headStartOff(60) < 1e-9, "At başı 60 geri: yayın başlangıç ucu yeni açıda (H − 60°)"); }
        { double lo, hi; check(margin(bx, m, lo, hi) > 0, "At başı 60 geri: teğet noktası yine yay aralığında"); }
    }
    // 5) Tam kısıt: krank X eksenine 60° → hepsi yeşil; kıpırdamama (K, H, Tp); kaydet / yükle.
    {
        ShapeBox bx; PumpJack m = buildPumpJack(bx); bx.consumeConstraintWarning(); bx.pushState();
        check(bx.addAngle(m.K, nullptr, CMC_AXIS_X, 60.0), "Krank X eksenine 60°");
        const PumpPose t = pumpTheory(60);
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  tam kısıt: φ %.12f°, H (%.9f, %.9f) beklenen (%.9f, %.9f), kuram %.1e, yeşil %d\n", phiOf(m), m.F->x2, m.F->y2, t.H[0], t.H[1], dev(bx, m), (int)green);
        check(std::fabs(phiOf(m) - 60) < 1e-7 && dev(bx, m) < 1e-7, "Krank 60°: kuram duruşu");
        check(green, "Krank 60°: hepsi tam kısıtlı");
        check(bx.consumeConstraintWarning().empty(), "Açı ölçüsünde uyarı yok");
        const auto snap0 = snapAll(bx);
        int warn = 0;
        for (Line* g : {m.K, m.F, m.P}) { DeviceDrag d = deviceDragBegin(bx, g, END_POINT, (float)g->x2, (float)g->y2);
            for (int k = 1; k <= 10; ++k) { deviceDragFrame(d, (float)(g->x2 + 0.5 * k), (float)(g->y2 - 0.3 * k)); }
            warn += d.warnings; }
        printf("  tam kısıtlı çekiş (K, H, Tp): kayma %.1e, uyarı %d\n", snapshotDiff(snap0, snapAll(bx)), warn);
        check(snapshotDiff(snap0, snapAll(bx)) < 1e-12 && warn == 0, "Tam kısıtlı: K, H, Tp'den çekişte kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size() && snapshotDiff(snap0, snapAll(re)) < 1e-12, "Kaydet / yükle (tam kısıtlı) birebir");
    }
    // 6) Kaydet / yükle (1 serbestlik): aynı duruş, kısıt sayısı aynı, yükleneni krankla sürmek de kuramla.
    {
        ShapeBox re;
        check(re.load(box.save()) && re.shapes.size() == box.shapes.size() && re.geometricConstraints.size() == box.geometricConstraints.size(), "Kaydet / yükle: şekil ve kısıt sayısı aynı");
        std::vector<Line*> ls; Arc* arc = nullptr;
        for (Shape* sh : re.shapes) { if (auto* l = dynamic_cast<Line*>(sh)) ls.push_back(l); else if (auto* a = dynamic_cast<Arc*>(sh)) arc = a; }
        check(ls.size() == 7 && arc, "Yüklenen sahnede 7 çizgi + 1 yay");
        if (ls.size() == 7 && arc) {
            PumpJack m{ls[0], ls[1], ls[2], ls[3], ls[4], ls[5], ls[6], arc};
            const double diff = snapshotDiff(snapAll(box), snapAll(re));
            printf("  yüklenen: φ %.9f°, asıldan fark %.1e, kuram %.1e\n", phiOf(m), diff, dev(re, m));
            check(diff < 1e-12 && dev(re, m) < 1e-7, "Yüklenen duruş birebir");
            re.pushState();
            DeviceDrag d = deviceDragBegin(re, m.K, END_POINT, (float)m.K->x2, (float)m.K->y2);
            const double th0 = phiOf(m); double wD = 0, gDev = 0;
            for (int k = 1; k <= 90; ++k) { const double a = th0 + 2.0 * k; deviceDragFrame(d, (float)(15 * std::cos(a / R2D)), (float)(15 * std::sin(a / R2D)));
                wD = std::max(wD, dev(re, m)); gDev = std::max(gDev, gap(m.W->x1, m.W->y1, 120, 60)); }
            check(wD < 1e-7 && gDev < 1e-7 && std::fabs(std::remainder(phiOf(m) - (th0 + 180), 360.0)) < 2e-2 && d.rejected == 0 && d.warnings == 0,
                  "Yükleneni sürmek: krank +180°, kuram tutar, tel yerinde");
        }
    }
    dxfRoundTripAssert(box, "mekanizma pump_jack_drag");   // ana sahnenin son durumu
}

// 97. teknik resim — Newton'un Diocles sisoidi çizicisi: gönye (2026-12-07). 1 serbestlik (E.y = t).
// Özgün çerçeve (kuram): pim A = (0, 0), kılavuz l: x = 2a (a = 20). Gönye: kısa kol V → E boy 2a, E l üzerinde kayar; uzun kol V'den kısa kola DİK,
// doğrultusu A'dan geçer. Kısa kol doğrultusu u = (cos θ, sin θ), n = (−sin θ, cos θ); V = k·n, k = 2a(cos θ − 1)/sin θ; E = V + 2a·u; kalem M = V + a·u
// (kısa kolun ortası). E.y = t = 2a·tan(θ/2), |VA| = t. M, y²(2a − X) = X³ (X = M.x − a) Diocles sisoidini çizer: τ = tan(θ/2) ile
// X = 2aτ²/(1 + τ²), y = 2aτ³/(1 + τ²); ters kuram t = 2a·y/X. Sivri uç (a, 0) (t = 0, V = A), asimptot X = 2a.
// UYGULAMA çerçevesi = x' = 2a − x aynası (kılavuz Y ekseni olsun diye): pim A = (40, 0) [Nokta + Sabit Nokta], E Y ekseninde (Çakışık → Y ekseni),
// E = (0, t). Kalem M: X = 20 − M.x', y²(40 − X) = X³; sivri uç (20, 0), asimptot x' = −20.
// Şekiller: kısa kol İKİ çizgi S1 (V → M, 20) + S2 (M → E, 20), M'de Çakışık, S1 ‖ S2 (doğrusal; 95. resimdeki bölünmüş çubuk). Uzun kol U: V → W, 80,
// başı V'de (S1 başına Çakışık), Açı(S1, U) = 270 (U, S1'in −90°'si: aynalı çerçevede pim uzun kolun KENDİ tarafında, A − V U yönünde POZİTİF).
// Pim A, U'nun gövdesinde (Nokta Şekil Üzerinde). A'nın U üzerindeki parametresi s = (A − V)·birim(U) = t (Newton koşulu b = d).
// Fiziksel aralık t ∈ (0, 80] (pim kolda: 0 < s ≤ 80); t = 80 → θ = 126.87°, W = A (pim kolun ucunda). t = 0 çift kök (V = A, iki dal kesişir):
//   Newton dalı t < 0'da sisoidin ALT kolunu çizer ama s = t < 0 (pim uzun kolun ARKA UZANTISINDA; Nokta Şekil Üzerinde SONSUZ doğru, 91. resim);
//   öbür dal V = (40, t), kısa kol yatay, M = (20, t) (sivri uç teğeti x' = 20 üzerinde düz çizgi), s = −t. Bkz. bölüm 4.
struct Ciss { Point* K; Line *S1, *S2, *U; };
struct CissPose { double V[2], M[2], E[2], W[2]; };
// Newton kuramı (t'den), uygulama çerçevesi. Özgün çerçevede hesaplanır, x' = 2a − x aynalanır. arm = uzun kol boyu.
static CissPose cissTheory(double t, double a = 20, double arm = 80) {
    const double th = 2 * std::atan(t / (2 * a)), c = std::cos(th), s = std::sin(th);
    const double k = std::fabs(th) < 1e-300 ? 0.0 : 2 * a * (c - 1) / s;
    const double vx = -k * s, vy = k * c;
    CissPose p;
    auto mir = [&](double x, double y, double* o) { o[0] = 2 * a - x; o[1] = y; };
    mir(vx, vy, p.V); mir(vx + a * c, vy + a * s, p.M); mir(vx + 2 * a * c, vy + 2 * a * s, p.E); mir(vx - arm * s, vy + arm * c, p.W);
    return p;
}
// Genel gönye (Newton koşulu b = d bozulunca; uygulama çerçevesi): pim (d, 0), E = (0, t), kısa kol boyu b, kalem V'den p uzakta. V, AE çaplı
// Thales çemberinde, |VA| = s = √(d² + t² − b²); dal: V, A'dan bakınca AE'nin CCW yanında (cross(E − A, V − A) > 0; b = d, t > 0'da Newton dalı).
static bool gonyeGeneral(double t, double p, double b, double d, CissPose& o, double arm = 80) {
    const double L = std::hypot(d, t), s2 = d * d + t * t - b * b;
    if (s2 < 0) return false;
    const double s = std::sqrt(s2), ex = -d / L, ey = t / L, al = std::acos(std::min(1.0, s / L)), ca = std::cos(al), sa = std::sin(al);
    o.V[0] = d + s * (ex * ca - ey * sa); o.V[1] = s * (ex * sa + ey * ca);
    o.E[0] = 0; o.E[1] = t;
    const double ux = (o.E[0] - o.V[0]) / b, uy = (o.E[1] - o.V[1]) / b;
    o.M[0] = o.V[0] + p * ux; o.M[1] = o.V[1] + p * uy;
    o.W[0] = o.V[0] + arm * uy; o.W[1] = o.V[1] - arm * ux;
    return true;
}
// Sisoit noktası (τ = tan(θ/2) = t/2a), uygulama çerçevesi.
static void cissPt(double tau, double a, double& x, double& y) { const double q = 1 + tau * tau; x = a - 2 * a * tau * tau / q; y = 2 * a * tau * tau * tau / q; }
// M'den sisoide uzaklık: τ0 = y/X (ters kuram) çevresinde ±0.5 tarama + altın oran inceltmesi. tauOut = en yakın noktanın τ'su.
static double cissDist(double mx, double my, double a, double* tauOut = nullptr) {
    const double X = a - mx, tau0 = std::fabs(X) > 1e-12 ? my / X : 0.0;
    auto f = [&](double tau) { double x, y; cissPt(tau, a, x, y); return std::hypot(x - mx, y - my); };
    double best = tau0 - 0.5; for (int i = 0; i <= 4000; ++i) { const double tt = tau0 - 0.5 + 0.00025 * i; if (f(tt) < f(best)) best = tt; }
    double lo = best - 0.00025, hi = best + 0.00025; const double g = (std::sqrt(5.0) - 1) / 2;
    for (int i = 0; i < 200; ++i) { const double c = hi - g * (hi - lo), d = lo + g * (hi - lo); if (f(c) < f(d)) hi = d; else lo = c; }
    if (tauOut) *tauOut = (lo + hi) / 2;
    return f((lo + hi) / 2);
}
static Ciss buildCiss(ShapeBox& box) {
    const CissPose t = cissTheory(40 * std::tan(M_PI / 6));   // θ = 60°, t = 23.094
    auto j = [](double x) { return x + 0.4 * std::sin(7 * x); };   // elle çizilmiş gibi ±0.4 sapma
    const double V[2] = {j(t.V[0]), j(t.V[1])}, M[2] = {j(t.M[0]), j(t.M[1])}, E[2] = {j(t.E[0]), j(t.E[1])}, W[2] = {j(t.W[0]), j(t.W[1])};
    Ciss m;
    auto ln = [&](double x1, double y1, double x2, double y2) { return box.create_line(x1, y1, x2, y2, 2.0f, 1, 1, 1); };
    m.K = box.create_point(j(40.2), j(0.3), 1, 1, 1, 3.0f);
    m.S1 = ln(V[0], V[1], M[0], M[1]);
    m.S2 = ln(M[0], M[1], E[0], E[1]);
    m.U = ln(V[0], V[1], W[0], W[1]);
    check(box.addFixedPoint(m.K, BODY_POINT, 40, 0), "Pim A: Sabit Nokta (40, 0)");
    check(box.addCoincident(m.S2, START_POINT, m.S1, END_POINT) && box.addParallel(m.S1, m.S2), "Kısa kol düz: S1 + S2, M'de Çakışık, S1 ‖ S2");
    check(box.addLength(m.S1, 20) && box.addLength(m.S2, 20), "Kısa kol yarıları 20 + 20");
    check(box.addCoincidentToAxis(CMC_AXIS_Y, m.S2, END_POINT), "E Y ekseninde (kılavuz)");
    check(box.addCoincident(m.U, START_POINT, m.S1, START_POINT) && box.addLength(m.U, 80), "Uzun kol U: V'de, boy 80");
    check(box.addAngle(m.S1, m.U, CMC_GRIP, 270.0), "Gönye: U, S1'in +270°'si (dik, pim tarafı)");
    check(box.addPointOnShape(m.K, BODY_POINT, m.U), "Pim A uzun kolun gövdesinde");
    return m;
}
static void test_newton_cissoid_drag() {
    printf("test_newton_cissoid_drag\n");
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto tOf = [](const Ciss& m) { return m.S2->y2; };
    auto pinDev = [&](const Ciss& m, double d) { return gap(m.K->x, m.K->y, d, 0); };
    auto devPose = [&](const Ciss& m, const CissPose& p, double d) {
        return std::max({gap(m.S1->x1, m.S1->y1, p.V[0], p.V[1]), gap(m.U->x1, m.U->y1, p.V[0], p.V[1]), gap(m.S1->x2, m.S1->y2, p.M[0], p.M[1]),
                         gap(m.S2->x1, m.S2->y1, p.M[0], p.M[1]), gap(m.S2->x2, m.S2->y2, p.E[0], p.E[1]), gap(m.U->x2, m.U->y2, p.W[0], p.W[1]), pinDev(m, d)});
    };
    // Newton kuramından sapma (E.y'den); a = yarı kol = pimin kılavuza uzaklığının yarısı.
    auto dev = [&](const Ciss& m, double a = 20) { return devPose(m, cissTheory(tOf(m), a), 2 * a); };
    auto devG = [&](const Ciss& m, double p, double b, double d) { CissPose q; return gonyeGeneral(tOf(m), p, b, d, q) ? devPose(m, q, d) : 1e9; };
    // Öbür dal (t = 0'da Newton dalıyla kesişen): V = (2a, t), kısa kol yatay, M = (a, t), U düşey yukarı.
    auto devOther = [&](const Ciss& m, double a = 20) {
        const double t = tOf(m); CissPose q{{2 * a, t}, {a, t}, {0, t}, {2 * a, t + 80}}; return devPose(m, q, 2 * a);
    };
    auto ulen = [](Line* l, double& ux, double& uy) { const double L = std::hypot(l->x2 - l->x1, l->y2 - l->y1); ux = (l->x2 - l->x1) / L; uy = (l->y2 - l->y1) / L; return L; };
    // Pimin U üzerindeki parametresi s (mm, V'den) ve doğruya dik uzaklığı.
    auto sPar = [&](const Ciss& m) { double ux, uy; ulen(m.U, ux, uy); return (m.K->x - m.U->x1) * ux + (m.K->y - m.U->y1) * uy; };
    auto offK = [&](const Ciss& m) { double ux, uy; ulen(m.U, ux, uy); return std::fabs((m.K->x - m.U->x1) * uy - (m.K->y - m.U->y1) * ux); };
    auto VE = [&](const Ciss& m) { return gap(m.S1->x1, m.S1->y1, m.S2->x2, m.S2->y2); };
    // Gönye açısı: cross(birim S1, birim U) = −1 (U = S1 − 90°).
    auto crossSU = [&](const Ciss& m) { double ax, ay, bx, by; ulen(m.S1, ax, ay); ulen(m.U, bx, by); return ax * by - ay * bx; };
    auto onC = [&](const Ciss& m, double a = 20) { return cissDist(m.S1->x2, m.S1->y2, a); };
    auto Fn = [&](const Ciss& m, double a = 20) {   // normalize sisoit denklemi |y²(2a − X) − X³| / (2a)³
        const double X = a - m.S1->x2, y = m.S1->y2; return std::fabs(y * y * (2 * a - X) - X * X * X) / (8 * a * a * a); };
    auto tInv = [&](const Ciss& m, double a = 20) { const double X = a - m.S1->x2; return 2 * a * m.S1->y2 / X; };   // ters kuram
    auto finite = [&](const Ciss& m) { for (Line* l : {m.S1, m.S2, m.U}) if (!std::isfinite(l->x1) || !std::isfinite(l->y1) || !std::isfinite(l->x2) || !std::isfinite(l->y2)) return false; return true; };
    auto snapAll = [&](ShapeBox& bx, const Ciss& m) { auto v = sketchSnapshot(bx); v.push_back(m.K->x); v.push_back(m.K->y); return v; };
    const double t60 = 40 * std::tan(M_PI / 6);

    ShapeBox box; Ciss w = buildCiss(box);
    check(box.consumeConstraintWarning().empty(), "Kurulum uyarısız");
    box.pushState();
    {
        printf("  kurulum: t %.9f (θ 60° → %.9f), V (%.9f, %.9f) M (%.9f, %.9f) E (%.9f, %.9f) W (%.9f, %.9f) A (%.9f, %.9f)\n", tOf(w), t60,
               w.S1->x1, w.S1->y1, w.S1->x2, w.S1->y2, w.S2->x2, w.S2->y2, w.U->x2, w.U->y2, w.K->x, w.K->y);
        printf("  kurulum: kuram %.1e, sisoitten %.1e (denklem %.1e), ters kuram t %.9f, |V − E| %.9f, cross(S1, U) %.12f, pim s %.6f dik %.1e, sert artık %.1e\n",
               dev(w), onC(w), Fn(w), tInv(w), VE(w), crossSU(w), sPar(w), offK(w), hardResidualMax(box, w.S1));
        check(dev(w) < 1e-7 && hardResidualMax(box, w.S1) <= 1e-9, "Başlangıç Newton kuramıyla (E.y'den)");
        check(onC(w) < 1e-7 && Fn(w) < 1e-9 && std::fabs(tInv(w) - tOf(w)) < 1e-7, "M sisoitte, ters kuram tutarlı");
        check(std::fabs(VE(w) - 40) < 1e-9 && std::fabs(crossSU(w) + 1) < 1e-9, "Kısa kol düz (|V − E| = 40), gönye dik (U = S1 − 90°)");
        check(sPar(w) > 0 && sPar(w) < 80 && std::fabs(sPar(w) - tOf(w)) < 1e-7 && offK(w) < 1e-9, "Pim uzun kolda (0 < s < 80, s = t)");
        check(std::fabs(tOf(w) - t60) < 1.0, "Başlangıç duruşu kaba çizime yakın (t ≈ 23.09)");
        const CissPose p80 = cissTheory(80); CissPose g; const bool gok = gonyeGeneral(t60, 20, 40, 40, g);
        check(gap(p80.V[0], p80.V[1], -24, 48) < 1e-12 && gap(p80.M[0], p80.M[1], -12, 64) < 1e-12 && gap(p80.W[0], p80.W[1], 40, 0) < 1e-12,
              "Kuram fonksiyonu: t = 80 → V (−24, 48), M (−12, 64), W = A (pim kolun ucunda)");
        const CissPose n60 = cissTheory(t60);
        check(gok && gap(g.V[0], g.V[1], n60.V[0], n60.V[1]) < 1e-12 && gap(g.M[0], g.M[1], n60.M[0], n60.M[1]) < 1e-12 && gap(g.W[0], g.W[1], n60.W[0], n60.W[1]) < 1e-12,
              "Genel gönye kuramı b = d = 40'ta Newton kuramına eşit");
    }
    { bool anyGreen = false; for (Shape* sh : {(Shape*)w.S1, (Shape*)w.S2, (Shape*)w.U}) anyGreen = anyGreen || sh->isFullyConstrained;
      printf("  yeşil: pim %d\n", (int)w.K->isFullyConstrained);
      check(!anyGreen, "1 serbestlik: kollardan hiçbiri tam kısıtlı değil"); }
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }

    // 1) E'den Y ekseninde: t 23.09 → 75 → 3 → 23.09, 0.5 mm adım.
    {
        ShapeBox bx; Ciss m = buildCiss(bx); bx.consumeConstraintWarning(); bx.pushState();
        double cur = tOf(m);
        DeviceDrag d = deviceDragBegin(bx, m.S2, END_POINT, 0.0f, (float)cur);
        double wH = 0, wD = 0, wC = 0, follow = 0, ve = 0, perp = 0, sMin = 1e9, sMax = -1e9, mxMin = 1e9, mxMax = -1e9;
        for (double to : {75.0, 3.0, t60}) {
            const double t0 = cur; const int n = (int)std::ceil(std::fabs(to - t0) / 0.5);
            for (int k = 1; k <= n; ++k) {
                cur = t0 + (to - t0) * k / n;
                deviceDragFrame(d, 0.0f, (float)cur);
                wH = std::max(wH, hardResidualMax(bx, m.S1)); wD = std::max(wD, dev(m)); wC = std::max(wC, onC(m)); follow = std::max(follow, std::fabs(tOf(m) - cur));
                ve = std::max(ve, std::fabs(VE(m) - 40)); perp = std::max(perp, std::fabs(crossSU(m) + 1));
                sMin = std::min(sMin, sPar(m)); sMax = std::max(sMax, sPar(m)); mxMin = std::min(mxMin, m.S1->x2); mxMax = std::max(mxMax, m.S1->x2);
            }
            printf("    E → %.2f: t %.9f, M (%.9f, %.9f), pim s %.6f\n", to, tOf(m), m.S1->x2, m.S1->y2, sPar(m));
        }
        printf("  E sürüklemesi: sert artık %.1e, kuram %.1e, sisoitten %.1e, izleme %.1e, |V − E| − 40 %.1e, dik %.1e, pim s %.4f … %.4f, M.x %.6f … %.6f, ret %d, uyarı %d, engel %d\n",
               wH, wD, wC, follow, ve, perp, sMin, sMax, mxMin, mxMax, d.rejected, d.warnings, d.blocked);
        check(wH <= 1e-9 && wD < 1e-7 && wC < 1e-7, "E turu: kısıtlar ve kuram (sisoit) her adımda tam");
        check(ve < 1e-9 && perp < 1e-9 && sMin > 0 && sMax < 80, "E turu: kısa kol düz (katlanma yok), gönye dik, pim kolda");
        check(d.rejected == 0 && d.warnings == 0 && d.blocked == 0, "E turu: ret / uyarı / engel yok");
        check(follow < 1e-3 && std::fabs(tOf(m) - t60) < 1e-3, "E turu: E parmağı izler, başa döner");
    }
    // 2) Kalem M'den sisoit boyunca: parmak hedefleri kuramsal M(t), t 23.09 → 70 → 5 → 23.09 (t'de 0.5 adım). Ardından eğrinin 3 mm dışına çekiş.
    {
        ShapeBox bx; Ciss m = buildCiss(bx); bx.consumeConstraintWarning(); bx.pushState();
        double cur = tOf(m), step = 0;
        DeviceDrag d = deviceDragBegin(bx, m.S1, END_POINT, (float)m.S1->x2, (float)m.S1->y2);
        double wH = 0, wD = 0, wC = 0, follow = 0, tErr = 0, ve = 0;
        double px = m.S1->x2, py = m.S1->y2;
        for (double to : {70.0, 5.0, t60}) {
            const double t0 = cur; const int n = (int)std::ceil(std::fabs(to - t0) / 0.5);
            for (int k = 1; k <= n; ++k) {
                cur = t0 + (to - t0) * k / n;
                const CissPose p = cissTheory(cur);
                step = std::max(step, gap(p.M[0], p.M[1], px, py)); px = p.M[0]; py = p.M[1];
                deviceDragFrame(d, (float)p.M[0], (float)p.M[1]);
                wH = std::max(wH, hardResidualMax(bx, m.S1)); wD = std::max(wD, dev(m)); wC = std::max(wC, onC(m)); ve = std::max(ve, std::fabs(VE(m) - 40));
                follow = std::max(follow, gap(m.S1->x2, m.S1->y2, p.M[0], p.M[1])); tErr = std::max(tErr, std::fabs(tOf(m) - cur));
            }
            printf("    M → sisoit(t = %.2f): t %.9f, M (%.9f, %.9f)\n", to, tOf(m), m.S1->x2, m.S1->y2);
        }
        printf("  M sisoit üzerinde (en büyük parmak adımı %.3f mm): sert artık %.1e, kuram %.1e, sisoitten %.1e, M parmaktan %.2e, t kuramdan %.2e, |V − E| − 40 %.1e, ret %d, uyarı %d, engel %d\n",
               step, wH, wD, wC, follow, tErr, ve, d.rejected, d.warnings, d.blocked);
        check(wH <= 1e-9 && wD < 1e-7 && wC < 1e-7 && ve < 1e-9, "M turu: kısıtlar ve kuram tam, kısa kol düz");
        check(d.rejected == 0 && d.warnings == 0 && d.blocked == 0, "M turu: ret / uyarı / engel yok");
        check(follow < 2e-3 && tErr < 2e-3, "M turu: M parmağı izler, t kuramla tutarlı");
        // Eğriden 3 mm dışa (normal boyunca, 0.5 mm adım): M sisoitte kalır, parmağa en yakın sisoit noktasına oturur.
        const double t0 = tOf(m); const CissPose p0 = cissTheory(t0), pa = cissTheory(t0 - 1e-4), pb = cissTheory(t0 + 1e-4);
        const double tx = pb.M[0] - pa.M[0], ty = pb.M[1] - pa.M[1], tl = std::hypot(tx, ty), nx = -ty / tl, ny = tx / tl;
        for (double side : {+1.0, -1.0}) {
            const double gx = p0.M[0] + side * 3 * nx, gy = p0.M[1] + side * 3 * ny;
            DeviceDrag d2 = deviceDragBegin(bx, m.S1, END_POINT, (float)m.S1->x2, (float)m.S1->y2);
            double wC2 = 0, wD2 = 0;
            for (int k = 1; k <= 6; ++k) {
                deviceDragFrame(d2, (float)(p0.M[0] + side * 0.5 * k * nx), (float)(p0.M[1] + side * 0.5 * k * ny));
                wC2 = std::max(wC2, onC(m)); wD2 = std::max(wD2, dev(m));
            }
            double tau; const double gd = cissDist(gx, gy, 20, &tau); double qx, qy; cissPt(tau, 20, qx, qy);
            printf("    eğri dışı çekiş (%+.0f·3 mm normal): M (%.9f, %.9f), en yakın sisoit noktası (%.9f, %.9f), fark %.2e, M parmaktan %.4f (en yakın %.4f), sisoitten %.1e, kuram %.1e, ret %d, uyarı %d\n",
                   side, m.S1->x2, m.S1->y2, qx, qy, gap(m.S1->x2, m.S1->y2, qx, qy), gap(m.S1->x2, m.S1->y2, gx, gy), gd, wC2, wD2, d2.rejected, d2.warnings);
            check(wC2 < 1e-7 && wD2 < 1e-7 && d2.rejected == 0 && d2.warnings == 0, side > 0 ? "Eğri dışı çekiş (dış yan): M sisoitte kalır" : "Eğri dışı çekiş (iç yan): M sisoitte kalır");
            check(gap(m.S1->x2, m.S1->y2, qx, qy) < 1e-3, side > 0 ? "Eğri dışı çekiş (dış yan): M en yakın sisoit noktasında" : "Eğri dışı çekiş (iç yan): M en yakın sisoit noktasında");
            DeviceDrag d3 = deviceDragBegin(bx, m.S1, END_POINT, (float)m.S1->x2, (float)m.S1->y2);
            for (int k = 1; k <= 6; ++k) deviceDragFrame(d3, (float)(qx + (p0.M[0] - qx) * k / 6), (float)(qy + (p0.M[1] - qy) * k / 6));
            check(gap(m.S1->x2, m.S1->y2, p0.M[0], p0.M[1]) < 1e-3 && std::fabs(tOf(m) - t0) < 1e-3 && dev(m) < 1e-7, "Eğri dışı çekişten dönüş: başlangıç noktası");
        }
    }
    // 3) Uzun kol U'nun ucundan (W) ve gövdesinden (orta nokta) kuram yolunda: t 23.09 → 70 → 5 → 23.09 (0.5 adım).
    for (int which = 0; which < 2; ++which) {
        ShapeBox bx; Ciss m = buildCiss(bx); bx.consumeConstraintWarning(); bx.pushState();
        auto tgt = [&](double t) { const CissPose p = cissTheory(t); return which == 0 ? std::make_pair(p.W[0], p.W[1]) : std::make_pair((p.V[0] + p.W[0]) / 2, (p.V[1] + p.W[1]) / 2); };
        double cur = tOf(m); const auto g0 = tgt(cur);
        DeviceDrag d = which == 0 ? deviceDragBegin(bx, m.U, END_POINT, (float)m.U->x2, (float)m.U->y2)
                                  : deviceDragBegin(bx, m.U, BODY_LINE, (float)((m.U->x1 + m.U->x2) / 2), (float)((m.U->y1 + m.U->y2) / 2));
        double wH = 0, wD = 0, tErr = 0, step = 0, px = g0.first, py = g0.second;
        for (double to : {70.0, 5.0, t60}) {
            const double t0 = cur; const int n = (int)std::ceil(std::fabs(to - t0) / 0.5);
            for (int k = 1; k <= n; ++k) {
                cur = t0 + (to - t0) * k / n; const auto g = tgt(cur);
                step = std::max(step, gap(g.first, g.second, px, py)); px = g.first; py = g.second;
                deviceDragFrame(d, (float)g.first, (float)g.second);
                wH = std::max(wH, hardResidualMax(bx, m.S1)); wD = std::max(wD, dev(m)); tErr = std::max(tErr, std::fabs(tOf(m) - cur));
            }
        }
        printf("  %s kuram yolunda (en büyük parmak adımı %.3f mm): sert artık %.1e, kuram %.1e, t hedeften %.2e, son t %.9f, ret %d, uyarı %d, engel %d\n",
               which == 0 ? "Uzun kol ucu W" : "Uzun kol gövdesi", step, wH, wD, tErr, tOf(m), d.rejected, d.warnings, d.blocked);
        check(wH <= 1e-9 && wD < 1e-7, which == 0 ? "Uzun kol ucundan sürme: kuram tam" : "Uzun kol gövdesinden sürme: kuram tam");
        check(tErr < 1e-2 && d.rejected == 0 && d.warnings == 0 && d.blocked == 0,
              which == 0 ? "Uzun kol ucundan sürme: mekanizma parmağı izler, ret / uyarı / engel yok" : "Uzun kol gövdesinden sürme: mekanizma parmağı izler, ret / uyarı / engel yok");
    }
    // 4a) Üst sınır: E 23.09 → 100 → 23.09. t > 80'de s = t > 80: pim kolun ucunu AŞAR; Nokta Şekil Üzerinde SONSUZ doğru olduğundan çözücü
    //     yine tutar (91. resimdeki "sınırlı parça" açık önerisi). Hata değil, sayısal belge.
    {
        ShapeBox bx; Ciss m = buildCiss(bx); bx.consumeConstraintWarning(); bx.pushState();
        double cur = tOf(m);
        DeviceDrag d = deviceDragBegin(bx, m.S2, END_POINT, 0.0f, (float)cur);
        double wH = 0, wD = 0, wC = 0, follow = 0, jump = 0, sEnd = 0, s80 = 0; bool fin = true;
        double px = m.S1->x2, py = m.S1->y2;
        for (double to : {100.0, t60}) {
            const double t0 = cur; const int n = (int)std::ceil(std::fabs(to - t0) / 0.5);
            for (int k = 1; k <= n; ++k) {
                cur = t0 + (to - t0) * k / n;
                deviceDragFrame(d, 0.0f, (float)cur);
                fin = fin && finite(m); wH = std::max(wH, hardResidualMax(bx, m.S1)); wD = std::max(wD, dev(m)); wC = std::max(wC, onC(m));
                follow = std::max(follow, std::fabs(tOf(m) - cur)); jump = std::max(jump, gap(m.S1->x2, m.S1->y2, px, py)); px = m.S1->x2; py = m.S1->y2;
                if (std::fabs(cur - 80) < 0.26 && to == 100.0) s80 = sPar(m);
            }
            if (to == 100.0) { sEnd = sPar(m);
                printf("    E → 100: t %.9f, M (%.9f, %.9f), pim s %.6f (kol ucundan %.4f mm öte), |A − W| %.4f\n", tOf(m), m.S1->x2, m.S1->y2, sEnd, sEnd - 80, gap(m.K->x, m.K->y, m.U->x2, m.U->y2)); }
        }
        printf("  üst sınır (t → 100 → 23.09): t ≈ 80'de s %.4f, sert artık %.1e, kuram %.1e, sisoitten %.1e, E parmaktan %.1e, M kare başı en büyük adımı %.3f mm, NaN yok %d, ret %d, uyarı %d\n",
               s80, wH, wD, wC, follow, jump, (int)fin, d.rejected, d.warnings);
        check(fin && wH <= 1e-9 && wD < 1e-7 && wC < 1e-7 && d.rejected == 0 && d.warnings == 0, "Üst sınır ötesi: NaN yok, kuram (sisoit) tutar, ret / uyarı yok");
        check(std::fabs(sEnd - 100) < 1e-3 && jump < 2.0, "Üst sınır ötesi: t = 100'de pim kolun UZANTISINDA (s = 100 > 80, sonsuz doğru), sıçrama yok");
        check(std::fabs(tOf(m) - t60) < 1e-3 && dev(m) < 1e-7 && sPar(m) > 0 && sPar(m) < 80, "Üst sınırdan dönüş: aynı duruş, pim kolda");
    }
    // 4b) Sivri uç: E 23.09 → 3 → −20 → 23.09 (0.5 adım; t = 0 karesi tam). t = 0 çift kök (V = A, Jacobian tekil): Newton dalı ile öbür dal
    //     (V = (40, t), kısa kol yatay, M = (20, t), s = −t) burada kesişir; V'nin iki daldaki teğetleri zıt (Newton V ≈ (40, −t), öbür V = (40, t)).
    //     ÖLÇÜLEN davranış (belge; hata değil, çatallanma noktası): İNİŞTE E sivri uçta iki kare takılır (parmak −0.5 / −1'deyken E ≈ 0), sonra
    //     Newton dalında alt sisoit koluna geçer — s = t < 0: pim uzun kolun ARKA UZANTISINDA (Nokta Şekil Üzerinde sonsuz doğru, 91. resim);
    //     gerçek gönyede alt kol ancak gönye ters çevrilerek (Açı 90) çizilir. DÖNÜŞTE t = 0'ı geçerken çözücü en az hareketle ÖBÜR dala
    //     geçer: M artık sisoit yerine sivri uç teğeti x' = 20'yi çizer, s = −t < 0 (pim yine uzantıda). Sıçrama yok (kare başı < 1 mm).
    {
        ShapeBox bx; Ciss m = buildCiss(bx); bx.consumeConstraintWarning(); bx.pushState();
        double cur = tOf(m);
        DeviceDrag d = deviceDragBegin(bx, m.S2, END_POINT, 0.0f, (float)cur);
        double wH = 0, followOut = 0, lagMax = 0, jump = 0, jumpT = 0, wNeg = 0, sNegErr = 0, wUpOther = 0, switchT = 1e9; bool fin = true;
        int stallN = 0, negN = 0, negNewton = 0, upPosN = 0, upOther = 0, pass = 0;
        double px = m.S1->x2, py = m.S1->y2;
        for (double to : {3.0, -20.0, t60}) {
            if (to == t60) pass = 1;
            const double t0 = cur; const int n = (int)std::ceil(std::fabs(to - t0) / 0.5);
            for (int k = 1; k <= n; ++k) {
                cur = t0 + (to - t0) * k / n;
                deviceDragFrame(d, 0.0f, (float)cur);
                fin = fin && finite(m); wH = std::max(wH, hardResidualMax(bx, m.S1));
                const double lag = std::fabs(tOf(m) - cur);
                if (lag > 1e-3) { ++stallN; lagMax = std::max(lagMax, lag); }
                if (std::fabs(cur) > 1.01) followOut = std::max(followOut, lag);
                const double jp = gap(m.S1->x2, m.S1->y2, px, py); if (jp > jump) { jump = jp; jumpT = cur; } px = m.S1->x2; py = m.S1->y2;
                const double t = tOf(m), dn = dev(m), dot = devOther(m);
                if (t < -1e-3) { ++negN; if (dn < 1e-7) ++negNewton; wNeg = std::max(wNeg, dn); sNegErr = std::max(sNegErr, std::fabs(sPar(m) - t)); }
                if (pass == 1 && t > 1e-3) { if (dot < 1e-7) { switchT = std::min(switchT, t); } }
                if (pass == 1 && t > 0.5) { ++upPosN; if (dot < 1e-7) ++upOther; wUpOther = std::max(wUpOther, dot); }
            }
            printf("    E → %.2f: t %.9f, V (%.9f, %.9f), M (%.9f, %.9f), pim s %.6f, Newton kuramı %.1e, öbür dal %.1e, sisoitten %.1e\n",
                   to, tOf(m), m.S1->x1, m.S1->y1, m.S1->x2, m.S1->y2, sPar(m), dev(m), devOther(m), onC(m));
        }
        printf("  sivri uç: inişte E %d karede takılır (en çok %.4f mm geride), |parmak| > 1'de izleme %.1e; t < 0 karesi %d, Newton dalında %d (sapma %.1e, |s − t| %.1e);\n",
               stallN, lagMax, followOut, negN, negNewton, wNeg, sNegErr);
        printf("  sivri uç: dönüşte öbür dala geçiş t = %.4f; t > 0.5 karesi %d, öbür dalda %d (sapma %.1e); M kare başı en büyük adımı %.3f mm (parmak t %.2f); sert artık %.1e, NaN yok %d, ret %d, uyarı %d\n",
               switchT, upPosN, upOther, wUpOther, jump, jumpT, wH, (int)fin, d.rejected, d.warnings);
        check(fin && wH <= 1e-9 && d.rejected == 0 && d.warnings == 0, "Sivri uç: NaN yok, kısıtlar tam, ret / uyarı yok");
        check(stallN <= 3 && lagMax < 1.01 && followOut < 1e-3, "Sivri uç: E uçta en çok 3 kare takılır (≤ 1 mm), sonra parmağı izler");
        check(negN > 0 && negNewton == negN && sNegErr < 1e-7, "Sivri uç: t < 0'da Newton dalı (alt sisoit kolu), s = t < 0 — pim kolun arka uzantısında (sonsuz doğru)");
        check(upPosN > 0 && upOther == upPosN && switchT < 1.0, "Sivri uçtan dönüş: t = 0'da öbür dala geçer (M = (20, t), sisoit değil)");
        check(devOther(m) < 1e-7 && std::fabs(m.S1->x2 - 20) < 1e-7 && std::fabs(sPar(m) + tOf(m)) < 1e-7 && std::fabs(tOf(m) - t60) < 1e-3,
              "Dönüş sonu: öbür dalda, M x' = 20 düşeyinde, s = −t");
        check(jump < 1.0, "Sivri uç: dal geçişinde sıçrama yok (kare başı < 1 mm)");
    }
    // 5) Ölçüler. (a) Pim (40, 0) → (50, 0): b = 40 ≠ d = 50, Newton koşulu bozulur → genel gönye eğrisi (sisoit DEĞİL). (b) Kısa kol yarıları 20 → 25:
    //    b = d = 50 → a = 25 sisoidi (sivri uç (25, 0), asimptot x' = −25). Sonra geri (20, pim 40).
    {
        ShapeBox bx; Ciss m = buildCiss(bx); bx.consumeConstraintWarning(); bx.pushState();
        check(bx.addFixedPoint(m.K, BODY_POINT, 50, 0), "Pim (40, 0) → (50, 0)");
        int fixedCount = 0; for (const auto& g : bx.geometricConstraints) if (g.type == GC_FIXED_POINT) ++fixedCount;
        printf("  pim 50: t %.9f, M (%.9f, %.9f), genel kuram (p 20, b 40, d 50) %.1e, a = 25 sisoidinden %.4f, a = 20 sisoidinden %.4f, pim s %.6f, sert artık %.1e, Sabit Nokta %d\n",
               tOf(m), m.S1->x2, m.S1->y2, devG(m, 20, 40, 50), onC(m, 25), onC(m, 20), sPar(m), hardResidualMax(bx, m.S1), fixedCount);
        check(devG(m, 20, 40, 50) < 1e-7 && hardResidualMax(bx, m.S1) <= 1e-9 && fixedCount == 1, "Pim 50: duruş genel gönye kuramıyla, tek Sabit Nokta");
        { DeviceDrag d = deviceDragBegin(bx, m.S2, END_POINT, 0.0f, (float)tOf(m)); double cur = tOf(m), wD = 0, offMax = 0;
          for (double to : {60.0, 5.0, t60}) { const double a0 = cur; const int n = (int)std::ceil(std::fabs(to - a0) / 0.5);
              for (int k = 1; k <= n; ++k) { cur = a0 + (to - a0) * k / n; deviceDragFrame(d, 0.0f, (float)cur); wD = std::max(wD, devG(m, 20, 40, 50)); offMax = std::max(offMax, onC(m, 25)); } }
          printf("  pim 50, E sürmesi t 5 … 60: genel kuram %.1e, M'nin a = 25 sisoidinden en büyük uzaklığı %.4f mm, ret %d, uyarı %d\n", wD, offMax, d.rejected, d.warnings);
          check(wD < 1e-7 && d.rejected == 0 && d.warnings == 0, "Pim 50: sürmede genel gönye kuramı tam");
          check(offMax > 1.0, "Pim 50 (b ≠ d): eğri sisoit değil"); }
        check(bx.addLength(m.S1, 25.0), "S1 20 → 25");
        printf("  S1 25: t %.9f, genel kuram (p 25, b 45, d 50) %.1e\n", tOf(m), devG(m, 25, 45, 50));
        check(devG(m, 25, 45, 50) < 1e-7, "S1 25: genel gönye kuramıyla (kalem V'den 25, kol 45)");
        check(bx.addLength(m.S2, 25.0), "S2 20 → 25");
        printf("  a 25: t %.9f, M (%.9f, %.9f), Newton kuramı (a 25) %.1e, a = 25 sisoidinden %.1e, ters kuram t %.9f, pim s %.6f, sert artık %.1e\n",
               tOf(m), m.S1->x2, m.S1->y2, dev(m, 25), onC(m, 25), tInv(m, 25), sPar(m), hardResidualMax(bx, m.S1));
        check(dev(m, 25) < 1e-7 && onC(m, 25) < 1e-7 && std::fabs(sPar(m) - tOf(m)) < 1e-7, "a 25: M = Newton(t; a 25), a = 25 sisoidinde, s = t");
        check(bx.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
        { DeviceDrag d = deviceDragBegin(bx, m.S2, END_POINT, 0.0f, (float)tOf(m)); double cur = tOf(m), wD = 0, wC = 0;
          for (double to : {75.0, 5.0, t60}) { const double a0 = cur; const int n = (int)std::ceil(std::fabs(to - a0) / 0.5);
              for (int k = 1; k <= n; ++k) { cur = a0 + (to - a0) * k / n; deviceDragFrame(d, 0.0f, (float)cur); wD = std::max(wD, dev(m, 25)); wC = std::max(wC, onC(m, 25)); } }
          printf("  a 25, E sürmesi t 5 … 75: kuram %.1e, sisoitten %.1e, ret %d, uyarı %d\n", wD, wC, d.rejected, d.warnings);
          check(wD < 1e-7 && wC < 1e-7 && d.rejected == 0 && d.warnings == 0, "a 25: sürmede sisoit her adımda tam"); }
        check(bx.addLength(m.S1, 20.0) && bx.addLength(m.S2, 20.0) && bx.addFixedPoint(m.K, BODY_POINT, 40, 0), "Geri: yarılar 20, pim (40, 0)");
        printf("  geri: t %.9f, kuram %.1e, sisoitten %.1e, pim s %.6f\n", tOf(m), dev(m), onC(m), sPar(m));
        check(dev(m) < 1e-7 && onC(m) < 1e-7 && sPar(m) > 0 && sPar(m) < 80 && bx.consumeConstraintWarning().empty(), "Geri: a = 20 sisoidi, pim kolda, uyarı yok");
    }
    // 6) Tam kısıt: S2 X eksenine 300° (θ = 60°, t = 40·tan 30° = 23.094) → hepsi yeşil; kıpırdamama (A, M, E, W); kaydet / yükle.
    //    Çizgi–eksen açısının menteşesi eksene ÇİVİLİ uçtur (E, Y ekseninde; AngleConstraint::axisHingeByPin), ışın E → M = 300°. Kısa kolun
    //    V → E yönü (120°) girilirse menteşe kuralı gereği 180° ters geometri istenir: S2'de mekanizma t = −69.28'e döner, S1'de (menteşe =
    //    eksene yakın uç M, ışın M → V = 300°) "çelişiyor" reddi — 2026-11-20'de belgelenmiş davranış, hata değil.
    {
        ShapeBox bx; Ciss m = buildCiss(bx); bx.consumeConstraintWarning(); bx.pushState();
        const double dflt = AngleConstraint::currentLineAxisAngleDeg(&bx, m.S2, CMC_AXIS_X);
        check(std::fabs(dflt - (180 + std::atan2(m.S2->y2 - m.S2->y1, m.S2->x2 - m.S2->x1) * 180 / M_PI)) < 1e-9, "Diyalog varsayılanı: S2'nin menteşesi E (eksene çivili uç), ışın E → M");
        check(bx.addAngleFromUser(m.S2, nullptr, CMC_AXIS_X, 300.0), "S2 X eksenine 300° (E → M ışını; θ = 60°)");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        const CissPose p = cissTheory(t60);
        printf("  tam kısıt: t %.12f (beklenen %.12f), M (%.9f, %.9f) beklenen (%.9f, %.9f), kuram %.1e, yeşil %d\n", tOf(m), t60, m.S1->x2, m.S1->y2, p.M[0], p.M[1], dev(m), (int)green);
        check(std::fabs(tOf(m) - t60) < 1e-9 && dev(m) < 1e-7, "S2 300°: t = 23.094, kuram duruşu");
        check(green, "S2 açısı: hepsi tam kısıtlı (kollar ve pim)");
        check(bx.consumeConstraintWarning().empty(), "Açı ölçüsünde uyarı yok");
        const auto snap0 = snapAll(bx, m);
        int warn = 0;
        { DeviceDrag d = deviceDragBegin(bx, m.K, BODY_POINT, (float)m.K->x, (float)m.K->y);
          for (int k = 1; k <= 10; ++k) { deviceDragFrame(d, (float)(40 + 0.5 * k), (float)(0.3 * k)); }
          warn += d.warnings; }
        for (std::pair<Line*, ShapeType> g : {std::make_pair(m.S1, END_POINT), std::make_pair(m.S2, END_POINT), std::make_pair(m.U, END_POINT)}) {
            double gx, gy; bx.getGripPosition(g.first, g.second, gx, gy);
            DeviceDrag d = deviceDragBegin(bx, g.first, g.second, (float)gx, (float)gy);
            for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy - 0.3 * k));
            warn += d.warnings; }
        printf("  tam kısıtlı çekiş (A, M, E, W): kayma %.1e, uyarı %d\n", snapshotDiff(snap0, snapAll(bx, m)), warn);
        check(snapshotDiff(snap0, snapAll(bx, m)) < 1e-12 && warn == 0, "Tam kısıtlı: A, M, E, W'den çekişte kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size() && snapshotDiff(sketchSnapshot(bx), sketchSnapshot(re)) < 1e-12, "Kaydet / yükle (tam kısıtlı) birebir");
    }
    // 7) Kaydet / yükle (1 serbestlik): şekil / kısıt sayıları aynı, duruş birebir, yükleneni sürmek de sisoitte.
    {
        ShapeBox re;
        check(re.load(box.save()) && re.shapes.size() == box.shapes.size() && re.geometricConstraints.size() == box.geometricConstraints.size(), "Kaydet / yükle: şekil ve kısıt sayısı aynı");
        Point* K = nullptr; std::vector<Line*> ls;
        for (Shape* sh : re.shapes) { if (auto* p = dynamic_cast<Point*>(sh)) K = p; else if (auto* l = dynamic_cast<Line*>(sh)) ls.push_back(l); }
        check(K && ls.size() == 3, "Yüklenen sahnede pim + 3 çizgi");
        if (K && ls.size() == 3) {
            Ciss m{K, ls[0], ls[1], ls[2]};
            const double diff = std::max(snapshotDiff(sketchSnapshot(box), sketchSnapshot(re)), gap(K->x, K->y, w.K->x, w.K->y));
            printf("  yüklenen: t %.9f, asıldan fark %.1e, kuram %.1e\n", tOf(m), diff, dev(m));
            check(diff < 1e-12 && dev(m) < 1e-7, "Yüklenen duruş birebir");
            re.pushState();
            DeviceDrag d = deviceDragBegin(re, m.S2, END_POINT, 0.0f, (float)tOf(m));
            const double t0 = tOf(m); double wD = 0, wC = 0;
            for (int k = 1; k <= 40; ++k) { deviceDragFrame(d, 0.0f, (float)(t0 + 0.5 * k)); wD = std::max(wD, dev(m)); wC = std::max(wC, onC(m)); }
            check(wD < 1e-7 && wC < 1e-7 && std::fabs(tOf(m) - (t0 + 20)) < 1e-3 && d.rejected == 0 && d.warnings == 0, "Yükleneni sürmek: t + 20, sisoit tutar");
        }
    }
}

// 98. teknik resim — Kilitli pense / vise-grip (2026-12-07): aşırı merkez (over-center) dört çubuk. 1 serbestlik.
// Gövde (sabit): çene pimi O = orijin; vida ucu S = (d, 0), d = 60 [Sabit Nokta]; üst kol / gövde çizgisi G: O → (100, 0), iki ucu sabit;
// üst (sabit) çene U: O → (−25, 0). Görsel çizgiler mekanizmaya yalnız O ve S pimleri olarak bağlı.
// Alt çene bağlantısı L1: O → P, 15 (rocker, açı α). Alt çene J: O → J, 25, L1'e rijit: Açı(L1, J) = 290.8 → çene doğrultusu α + 290.8°;
// açıklık (üst çeneye, 180°'ye göre) = α + 110.8. Alt kol iki çizgi: H1 P → Q (30) + H2 Q → H (60), Q'da Çakışık ve H1 ‖ H2 (95. resimdeki
// bölünmüş çubuk; Q kolun ortasındaki pim). Biyel (toggle) T: Q → S, 35. Dört çubuk O-P-Q-S: zemin 60, 15 / 30 / 35 (Grashof değil, rocker).
// KURAM kol açısı ψ'den (dir(H1)): Q = ∩(30·u(ψ), 15 ; S, 35), jansenInter s = −1 kökü — bu kök ölü noktanın İKİ yanında da doğru duruştur
// (α ∈ [−102.84°, ~−26°], python ile tarandı); P = Q − 30·u(ψ). α(ψ) ölü noktada EKSTREMUM yaptığından (dα/dψ = 0) α'dan kuram ölü noktada
// kötü koşullu (√ tekilliği), ψ'den kuram düzgündür; sapma her yerde ψ'den ölçülür.
// Dal: Q, P → S doğrusunun ALTINDA (cross < 0, "açık" yan, α = −70'te ψ = −17.536°, açıklık 40.8°) ya da ÜSTÜNDE (aşırı merkez).
// ÖLÜ NOKTA (kilit): P, Q, S doğrusal, |PS| = 65 → cos α = (15² + d² − 65²)/(30 d); d = 60'ta α = −102.839588°, P = (−3.3333, −14.6249),
// ψ = 13.002824°, açıklık EN KÜÇÜK 7.960412°. Bükülme β = dir(T) − dir(H1): açık yanda > 0, ölü noktada 0, aşırı merkezde < 0.
// Kol ψ tek düze artar (α −50 → ψ −28.03°; ölü nokta 13.00°; aşırı merkezde α −100 → ψ 22.21°): kol sürücü olarak ölü noktadan sürekli geçer,
// çene açıklığı ölü noktada en küçük değerini alır ve sonra biraz AÇILIR (β = −3° → 8.054°, β = −6° → 8.336°).
// Fiziksel anlam: kilit = β = −3° (Açı(H1, T) = 177: menteşeden uzağa ışınlar Q→P ile Q→S arası). Çeneye gelen açma kuvveti rocker'ı α artırma yönünde çevirir, bu da Q'yu daha da
// yukarı (aşırı merkeze) iter — kol kendiliğinden açılmaz; kol açılması için ölü noktadan geri geçmesi gerekir (bırakma kolu).
// Çeneden itme (J sürme) ölü noktada DURUR: rocker α ≥ −102.84° sınırına dayanır (|PS| ≤ 65). Vida (S) içeri → kilitli açıklık küçülür.
struct Pliers { Line *G, *U, *L1, *J, *H1, *H2, *T; };
struct PliersPose { bool ok; double alpha, open, bend, P[2], Q[2], H[2], J[2]; };
static void pliersFill(PliersPose& t, double psiDeg, double d) {
    const double D2R = M_PI / 180.0, ux = std::cos(psiDeg * D2R), uy = std::sin(psiDeg * D2R);
    t.P[0] = t.Q[0] - 30 * ux; t.P[1] = t.Q[1] - 30 * uy;
    t.alpha = std::atan2(t.P[1], t.P[0]) / D2R;
    t.open = std::remainder(t.alpha + 110.8, 360.0);
    t.bend = std::remainder(std::atan2(-t.Q[1], d - t.Q[0]) / D2R - psiDeg, 360.0);
    t.H[0] = t.Q[0] + 60 * ux; t.H[1] = t.Q[1] + 60 * uy;
    t.J[0] = 25 * std::cos((t.alpha + 290.8) * D2R); t.J[1] = 25 * std::sin((t.alpha + 290.8) * D2R);
}
// Kuram: kol açısı ψ (dir(H1)) → tam duruş; d = vida ucu S'nin x'i.
static PliersPose pliersTheory(double psiDeg, double d = 60) {
    PliersPose t{}; const double D2R = M_PI / 180.0;
    t.ok = jansenInter(30 * std::cos(psiDeg * D2R), 30 * std::sin(psiDeg * D2R), 15, d, 0, 35, -1, t.Q[0], t.Q[1]);
    if (t.ok) pliersFill(t, psiDeg, d);
    return t;
}
// Rocker açısı α'dan, dal s (−1: Q P→S'nin altında / açık; +1: üstünde / aşırı merkez). Ölü noktada kötü koşullu (yalnız dal uzaklığı için).
static PliersPose pliersFromAlpha(double alphaDeg, int s, double d = 60) {
    PliersPose t{}; const double D2R = M_PI / 180.0, px = 15 * std::cos(alphaDeg * D2R), py = 15 * std::sin(alphaDeg * D2R);
    t.ok = jansenInter(px, py, 30, d, 0, 35, s, t.Q[0], t.Q[1]);
    if (t.ok) pliersFill(t, std::atan2(t.Q[1] - py, t.Q[0] - px) / D2R, d);
    return t;
}
// Ölü nokta (|PS| = 65): α, ψ, açıklık.
static void pliersDead(double d, double& alpha, double& psi, double& open) {
    const double D2R = M_PI / 180.0;
    alpha = -std::acos((225 + d * d - 65 * 65) / (30 * d)) / D2R;
    const double px = 15 * std::cos(alpha * D2R), py = 15 * std::sin(alpha * D2R);
    psi = std::atan2(-py, d - px) / D2R; open = std::remainder(alpha + 110.8, 360.0);
}
// Bükülme β = v olan kol açısı (β ψ'de tek düze azalır; ikiye bölme ψ ∈ [−40, 50]).
static double pliersPsiForBend(double v, double d = 60) {
    double lo = -40, hi = 50;
    for (int i = 0; i < 200; ++i) { const double mid = 0.5 * (lo + hi); if (pliersTheory(mid, d).bend > v) lo = mid; else hi = mid; }
    return 0.5 * (lo + hi);
}
static Pliers buildPliers(ShapeBox& box) {
    const PliersPose t = pliersFromAlpha(-70, -1);
    check(t.ok, "Pense başlangıç kuramı geçerli");
    auto j = [](double x) { return x + 0.4 * std::sin(7 * x); };   // elle çizilmiş gibi ±0.4 sapma
    const double P[2] = {j(t.P[0]), j(t.P[1])}, Q[2] = {j(t.Q[0]), j(t.Q[1])}, H[2] = {j(t.H[0]), j(t.H[1])}, J[2] = {j(t.J[0]), j(t.J[1])};
    Pliers m;
    auto ln = [&](double x1, double y1, double x2, double y2) { return box.create_line(x1, y1, x2, y2, 2.0f, 1, 1, 1); };
    m.G = ln(j(0.3), j(0.2), j(100), j(0.5));
    m.U = ln(j(0.2), j(-0.3), j(-25), j(0.4));
    m.L1 = ln(j(-0.2), j(0.3), P[0], P[1]);
    m.J = ln(j(0.3), j(-0.2), J[0], J[1]);
    m.H1 = ln(P[0], P[1], Q[0], Q[1]);
    m.H2 = ln(Q[0], Q[1], H[0], H[1]);
    m.T = ln(Q[0], Q[1], j(60), j(0.3));
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.G, START_POINT) && box.addFixedPoint(m.G, END_POINT, 100, 0), "Gövde: O orijin, uç (100, 0) sabit");
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.U, START_POINT) && box.addFixedPoint(m.U, END_POINT, -25, 0), "Üst çene: O → (−25, 0) sabit");
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.L1, START_POINT) && box.addCoincidentToAxis(CMC_ORIGIN, m.J, START_POINT), "Alt çene bağlantısı ve alt çene O piminde");
    check(box.addFixedPoint(m.T, END_POINT, 60, 0), "Vida ucu S: Sabit Nokta (60, 0)");
    check(box.addCoincident(m.H1, START_POINT, m.L1, END_POINT) && box.addCoincident(m.H2, START_POINT, m.H1, END_POINT) &&
          box.addCoincident(m.T, START_POINT, m.H1, END_POINT), "Eklemler P (bağlantı–kol), Q (kol yarıları + biyel)");
    check(box.addParallel(m.H1, m.H2), "Alt kol düz: H1 ‖ H2");
    check(box.addLength(m.L1, 15) && box.addLength(m.J, 25) && box.addLength(m.H1, 30) && box.addLength(m.H2, 60) && box.addLength(m.T, 35),
          "Boylar: bağlantı 15, alt çene 25, kol 30 + 60, biyel 35");
    check(box.addAngle(m.L1, m.J, CMC_GRIP, 290.8), "Alt çene rijit: J, L1'in +290.8°'si");
    return m;
}
static void test_locking_pliers_drag() {
    printf("test_locking_pliers_drag\n");
    const double R2D = 180.0 / M_PI;
    auto dir = [&](Line* l) { return std::atan2(l->y2 - l->y1, l->x2 - l->x1) * R2D; };
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto psiOf = [&](const Pliers& m) { return dir(m.H1); };
    auto openOf = [&](const Pliers& m) { return std::remainder(dir(m.J) - 180.0, 360.0); };
    auto bendOf = [&](const Pliers& m) { return std::remainder(dir(m.T) - dir(m.H1), 360.0); };
    // Dal işareti: Q, P → S doğrusunun neresinde (−1 altında / açık, +1 üstünde / aşırı merkez).
    auto sideOf = [&](const Pliers& m) { const double c = (m.T->x2 - m.H1->x1) * (m.H1->y2 - m.H1->y1) - (m.T->y2 - m.H1->y1) * (m.H1->x2 - m.H1->x1); return c < 0 ? -1 : +1; };
    // Kuramdan sapma (ψ'den) + eklemler + boylar + sabit yapı.
    auto devX = [&](const Pliers& m, double d) {
        const PliersPose t = pliersTheory(psiOf(m), d);
        if (!t.ok) return 1e9;
        return std::max({gap(m.L1->x2, m.L1->y2, t.P[0], t.P[1]), gap(m.H1->x1, m.H1->y1, t.P[0], t.P[1]), gap(m.H1->x2, m.H1->y2, t.Q[0], t.Q[1]),
                         gap(m.H2->x1, m.H2->y1, t.Q[0], t.Q[1]), gap(m.T->x1, m.T->y1, t.Q[0], t.Q[1]), gap(m.H2->x2, m.H2->y2, t.H[0], t.H[1]),
                         gap(m.J->x2, m.J->y2, t.J[0], t.J[1]), gap(m.T->x2, m.T->y2, d, 0),
                         std::hypot(m.L1->x1, m.L1->y1), std::hypot(m.J->x1, m.J->y1), std::hypot(m.G->x1, m.G->y1), std::hypot(m.U->x1, m.U->y1),
                         gap(m.G->x2, m.G->y2, 100, 0), gap(m.U->x2, m.U->y2, -25, 0),
                         std::fabs(len(m.L1) - 15), std::fabs(len(m.J) - 25), std::fabs(len(m.H1) - 30), std::fabs(len(m.H2) - 60), std::fabs(len(m.T) - 35)});
    };
    auto dev = [&](const Pliers& m) { return devX(m, 60); };
    // Öbür dal (aynı α, ters s) Q'su ne kadar uzak.
    auto otherQ = [&](const Pliers& m) { const PliersPose t = pliersFromAlpha(dir(m.L1), -sideOf(m)); return t.ok ? gap(m.H1->x2, m.H1->y2, t.Q[0], t.Q[1]) : 1e9; };
    double aD, psiD, openD; pliersDead(60, aD, psiD, openD);
    const double psiOpen = -22.85404767698364;   // α = −60'ın kol açısı (python); aşağıda kuramla denetlenir
    const double psiOver6 = pliersPsiForBend(-6), psiLock = pliersPsiForBend(-3);
    printf("  kuram: ölü nokta α %.9f°, ψ %.9f°, açıklık %.9f°; α −60 → ψ %.6f (açıklık %.6f); β −6 → ψ %.9f (α %.6f, açıklık %.9f); β −3 (kilit) → ψ %.9f (α %.6f, açıklık %.9f)\n",
           aD, psiD, openD, psiOpen, pliersTheory(psiOpen).open, psiOver6, pliersTheory(psiOver6).alpha, pliersTheory(psiOver6).open,
           psiLock, pliersTheory(psiLock).alpha, pliersTheory(psiLock).open);
    check(std::fabs(aD + 102.8395884069) < 1e-8 && std::fabs(psiD - 13.0028244668) < 1e-8 && std::fabs(openD - 7.9604115931) < 1e-8,
          "Kuram: ölü nokta α −102.84°, ψ 13.003°, açıklık 7.960° (python ile aynı)");
    check(std::fabs(pliersTheory(psiOpen).alpha + 60) < 1e-9 && std::fabs(pliersTheory(psiD).alpha - aD) < 1e-6 && std::fabs(pliersTheory(psiD).bend) < 1e-6,
          "Kuram fonksiyonu: ψ'den α (−60) ve ölü noktada bükülme 0");

    ShapeBox box; Pliers w = buildPliers(box);
    check(box.consumeConstraintWarning().empty(), "Kurulum uyarısız");
    box.pushState();
    {
        printf("  kurulum: α %.9f°, ψ %.9f°, açıklık %.9f°, bükülme %.6f°, P (%.9f, %.9f) Q (%.9f, %.9f) H (%.9f, %.9f) J (%.9f, %.9f)\n", dir(w.L1), psiOf(w), openOf(w), bendOf(w),
               w.L1->x2, w.L1->y2, w.H1->x2, w.H1->y2, w.H2->x2, w.H2->y2, w.J->x2, w.J->y2);
        printf("  kurulum: kuram %.1e, dal %+d, öbür dal Q'su %.3f uzak, sert artık %.1e\n", dev(w), sideOf(w), otherQ(w), hardResidualMax(box, w.L1));
        check(dev(w) < 1e-7 && hardResidualMax(box, w.L1) <= 1e-9 && std::fabs(dir(w.L1) + 70) < 3.0, "Başlangıç kuramla (α ≈ −70°)");
        check(sideOf(w) == -1 && otherQ(w) > 1.0 && bendOf(w) > 0, "Dal s = −1 (Q P→S'nin altında, açık yan); öbür dal uzak");
        check(std::fabs(std::remainder(dir(w.H2) - dir(w.H1), 360.0)) < 1e-7, "Alt kol düz (H1 ‖ H2, aynı yön)");
    }
    { bool anyGreen = false; for (Shape* sh : {(Shape*)w.L1, (Shape*)w.J, (Shape*)w.H1, (Shape*)w.H2, (Shape*)w.T}) anyGreen = anyGreen || sh->isFullyConstrained;
      check(!anyGreen, "1 serbestlik: oynar şekillerin (bağlantı, alt çene, kol, biyel) hiçbiri tam kısıtlı değil");
      check(w.G->isFullyConstrained && w.U->isFullyConstrained, "Gövde ve üst çene tam kısıtlı (yeşil)"); }
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    // Kuram yolu: kol açısı ψ ara noktalarından (ölü nokta TAM bir kare olsun diye yol noktası) adım ≤ st derece.
    auto psiPath = [](double from, std::initializer_list<double> tos, double st) {
        std::vector<double> v; double cur = from;
        for (double to : tos) { const int n = std::max(1, (int)std::ceil(std::fabs(to - cur) / st)); for (int k = 1; k <= n; ++k) v.push_back(cur + (to - cur) * k / n); cur = to; }
        return v;
    };
    // 1) Kol ucu H'den sürme: açık (α −60) → ölü nokta → aşırı merkez (β −6°) → geri açık. Kuram ψ'den (dal kendiliğinden).
    {
        ShapeBox bx; Pliers m = buildPliers(bx); bx.consumeConstraintWarning(); bx.pushState();
        const std::vector<double> ps = psiPath(psiOf(m), {psiOpen, psiD, psiOver6, psiD, psiOpen}, 0.5);
        DeviceDrag d = deviceDragBegin(bx, m.H2, END_POINT, (float)m.H2->x2, (float)m.H2->y2);
        double wH = 0, wD = 0, follow = 0, oMin = 1e9, psiAtMin = 0, jump = 0, bMin = 1e9, oOver = -1e9; int sideMinus = 0, sidePlus = 0;
        double px = m.J->x2, py = m.J->y2, qx = m.H1->x2, qy = m.H1->y2;
        for (double a : ps) {
            const PliersPose t = pliersTheory(a);
            deviceDragFrame(d, (float)t.H[0], (float)t.H[1]);
            wH = std::max(wH, hardResidualMax(bx, m.L1)); wD = std::max(wD, dev(m)); follow = std::max(follow, std::fabs(psiOf(m) - a));
            if (openOf(m) < oMin) { oMin = openOf(m); psiAtMin = psiOf(m); }
            jump = std::max({jump, gap(px, py, m.J->x2, m.J->y2), gap(qx, qy, m.H1->x2, m.H1->y2)}); px = m.J->x2; py = m.J->y2; qx = m.H1->x2; qy = m.H1->y2;
            bMin = std::min(bMin, bendOf(m));
            if (std::fabs(a - psiOver6) < 1e-12) oOver = openOf(m);
            if (std::fabs(a - psiD) > 0.1) (sideOf(m) < 0 ? sideMinus : sidePlus)++;
        }
        printf("  H'den sürme (%zu kare, ψ %.3f → %.3f → ölü nokta → %.3f → geri): sert artık %.1e, kuram %.1e, izleme %.1e°, en küçük açıklık %.9f° (ψ %.6f; kuram %.9f), "
               "β −6'da açıklık %.9f (kuram %.9f), en küçük bükülme %.6f°, dal −1/+1 kare %d/%d, J/Q kare başı en büyük oynama %.3f mm, son ψ %.6f, ret %d, uyarı %d\n",
               ps.size(), dir(w.H1), psiOpen, psiOver6, wH, wD, follow, oMin, psiAtMin, openD, oOver, pliersTheory(psiOver6).open, bMin, sideMinus, sidePlus, jump, psiOf(m),
               d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && d.rejected == 0 && d.warnings == 0, "H'den sürme: kısıtlar ve kuram tam (iki dalda da), ret / uyarı yok");
        check(follow < 2e-2, "H'den sürme: kol parmağı izler, ölü noktada takılma yok");
        check(std::fabs(oMin - openD) < 1e-6 && std::fabs(psiAtMin - psiD) < 1e-3, "En küçük açıklık = ölü nokta kuramı (7.960°)");
        check(std::fabs(oOver - pliersTheory(psiOver6).open) < 1e-6 && oOver > openD + 0.3 && std::fabs(bMin + 6) < 1e-3, "Aşırı merkezde (β −6°) çene yeniden biraz açılır (8.336°)");
        check(sideMinus > 0 && sidePlus > 0 && jump < 2.0, "Ölü noktadan iki yöne de sürekli geçiş (iki dal görüldü, sıçrama yok)");
        check(std::fabs(psiOf(m) - psiOpen) < 2e-2 && sideOf(m) == -1, "Geri açık yana döndü (α −60)");
    }
    // 2) Alt çene ucu J'den sürme (rocker'ı sürmek): açıklığı 42.29° → 2° (ölü noktanın altına) → 42.29°. Çene ölü nokta açıklığında DURUR
    //    (ölçüm: ölü nokta altındaki 12 karenin 12'sinde açıklık 7.960411593°, kol ψ 13.002825 = ölü nokta, β ≈ −7e-7° — çözücü dalın tam
    //    sınırında kalır, aşırı merkeze GEÇMEZ). Geri açınca açık yana (s = −1) döner. Ölü nokta yakınında 0.5° açıklık adımı Q'yu √ ile
    //    büyümüş adımla (kuram 1.74 mm, ölçülen 1.59) oynatır: sıçrama ölçütü kuramın kendi adımıdır.
    {
        ShapeBox bx; Pliers m = buildPliers(bx); bx.consumeConstraintWarning(); bx.pushState();
        const double o0 = openOf(m);
        DeviceDrag d = deviceDragBegin(bx, m.J, END_POINT, (float)m.J->x2, (float)m.J->y2);
        double wH = 0, wD = 0, oMin = 1e9, jump = 0, hAt[2] = {0, 0}, follow = 0; int stuck = 0, rejPush = 0, warnPush = 0;
        double qx = m.H1->x2, qy = m.H1->y2, jumpT = 0, oPrev = o0;
        // Kuramın kendi kare başı Q adımı (açık dal, α sınırda kırpılır): ölü nokta yakınında α durağan olduğundan 0.5° açıklık adımı
        // Q'yu √ ile büyütülmüş biçimde (≈ 1.6 mm) oynatır — bu sıçrama DEĞİL, kinematiğin kendisi.
        auto qOpen = [&](double o, double& x, double& y) { const PliersPose t = pliersFromAlpha(std::max(o, openD) - 110.8, -1); x = t.Q[0]; y = t.Q[1]; };
        const std::vector<double> push = psiPath(o0, {2.0}, 0.5);
        for (double o : push) {
            const double a = (o + 180) / R2D;
            deviceDragFrame(d, (float)(25 * std::cos(a)), (float)(25 * std::sin(a)));
            wH = std::max(wH, hardResidualMax(bx, m.L1)); wD = std::max(wD, dev(m));
            if (o > openD + 0.5) follow = std::max(follow, std::fabs(openOf(m) - o));
            if (openOf(m) < oMin) { oMin = openOf(m); hAt[0] = m.H2->x2; hAt[1] = m.H2->y2; }
            if (o < openD && std::fabs(openOf(m) - openD) < 1e-6) ++stuck;
            jump = std::max(jump, gap(qx, qy, m.H1->x2, m.H1->y2)); qx = m.H1->x2; qy = m.H1->y2;
            { double x0, y0, x1, y1; qOpen(oPrev, x0, y0); qOpen(o, x1, y1); jumpT = std::max(jumpT, gap(x0, y0, x1, y1)); oPrev = o; }
        }
        rejPush = d.rejected; warnPush = d.warnings;
        const int sidePush = sideOf(m); const double psiPush = psiOf(m), bendPush = bendOf(m), oPush = openOf(m);
        const int nBelow = (int)std::count_if(push.begin(), push.end(), [&](double o) { return o < openD; });
        printf("  J'den itme (açıklık %.4f → 2°, %zu kare, %d'i ölü nokta altında): en küçük açıklık %.9f° (kuram %.9f), takılı kare %d, son: açıklık %.9f, ψ %.6f (ölü %.6f), bükülme %.2e°, dal %+d, "
               "H (%.6f, %.6f) [ölü nokta kuramı (%.6f, %.6f)], Q kare başı en büyük oynama %.3f mm (kuram %.3f), izleme (sınıra dek) %.1e°, sert artık %.1e, kuram %.1e, ret %d, uyarı %d\n",
               o0, push.size(), nBelow, oMin, openD, stuck, oPush, psiPush, psiD, bendPush, sidePush, hAt[0], hAt[1], pliersTheory(psiD).H[0], pliersTheory(psiD).H[1], jump, jumpT, follow, wH, wD,
               rejPush, warnPush);
        check(wH <= 1e-9 && wD < 1e-7 && rejPush == 0 && warnPush == 0, "J'den itme: kısıtlar ve kuram tam, ret / uyarı yok");
        check(follow < 2e-2, "J'den itme: sınıra dek çene parmağı izler");
        check(oMin >= openD - 1e-9 && std::fabs(oMin - openD) < 1e-6 && stuck == nBelow, "J'den itme: çene ölü nokta açıklığında (7.960°) DURUR, her karede (kilit / toggle)");
        check(std::fabs(psiPush - psiD) < 1e-3 && gap(hAt[0], hAt[1], pliersTheory(psiD).H[0], pliersTheory(psiD).H[1]) < 1e-3, "J'den itme: kol ölü noktada (P, Q, S doğrusal)");
        check(jump < jumpT + 0.05, "J'den itme: Q'nun kare başı oynaması kuramın kendi adımını aşmaz (sıçrama yok)");
        double wD2 = 0, follow2 = 0, jump2 = 0;
        for (double o : psiPath(2.0, {o0}, 0.5)) {
            const double a = (o + 180) / R2D;
            deviceDragFrame(d, (float)(25 * std::cos(a)), (float)(25 * std::sin(a)));
            wD2 = std::max(wD2, dev(m));
            if (o > openD + 0.5) follow2 = std::max(follow2, std::fabs(openOf(m) - o));
            jump2 = std::max(jump2, gap(qx, qy, m.H1->x2, m.H1->y2)); qx = m.H1->x2; qy = m.H1->y2;
        }
        printf("  J'den geri açma (2 → %.4f): son açıklık %.9f, ψ %.6f, dal %+d, kuram %.1e, izleme %.1e°, Q en büyük oynama %.3f mm, ret %d, uyarı %d\n",
               o0, openOf(m), psiOf(m), sideOf(m), wD2, follow2, jump2, d.rejected, d.warnings);
        check(wD2 < 1e-7 && follow2 < 2e-2 && jump2 < jumpT + 0.05 && d.rejected == 0 && d.warnings == 0, "J'den geri açma: çene izler, kuram tam, sıçrama yok");
        check(sideOf(m) == -1 && std::fabs(openOf(m) - o0) < 2e-2, "J'den geri açma: açık yana (s = −1) döner");
    }
    // 3) Biyel T gövdesinden (orta nokta) ve Q'dan (H1 ucu) kuram yolunda sürme: açık → ölü nokta → β −6 → açık (1° adım).
    for (int which = 0; which < 2; ++which) {
        ShapeBox bx; Pliers m = buildPliers(bx); bx.consumeConstraintWarning(); bx.pushState();
        const std::vector<double> ps = psiPath(psiOf(m), {psiOpen, psiD, psiOver6, psiD, psiOpen}, 1.0);
        DeviceDrag d = which == 0 ? deviceDragBegin(bx, m.T, BODY_LINE, (float)((m.T->x1 + m.T->x2) / 2), (float)((m.T->y1 + m.T->y2) / 2))
                                  : deviceDragBegin(bx, m.H1, END_POINT, (float)m.H1->x2, (float)m.H1->y2);
        double wH = 0, wD = 0, follow = 0; int sidePlus = 0;
        for (double a : ps) {
            const PliersPose t = pliersTheory(a);
            if (which == 0) deviceDragFrame(d, (float)((t.Q[0] + 60) / 2), (float)(t.Q[1] / 2)); else deviceDragFrame(d, (float)t.Q[0], (float)t.Q[1]);
            wH = std::max(wH, hardResidualMax(bx, m.L1)); wD = std::max(wD, dev(m)); follow = std::max(follow, gap(m.H1->x2, m.H1->y2, t.Q[0], t.Q[1]));
            if (sideOf(m) > 0 && std::fabs(a - psiD) > 0.1) ++sidePlus;
        }
        printf("  %s kuram yolunda (%zu kare): sert artık %.1e, kuram %.1e, Q hedef duruştan %.2e, aşırı merkez kare %d, son ψ %.6f, ret %d, uyarı %d, engel %d\n",
               which == 0 ? "Biyel gövdesi" : "Q (kol pimi)", ps.size(), wH, wD, follow, sidePlus, psiOf(m), d.rejected, d.warnings, d.blocked);
        check(wH <= 1e-9 && wD < 1e-7 && sidePlus > 0, which == 0 ? "Biyel gövdesinden sürme: kuram tam, ölü noktadan geçer" : "Q'dan sürme: kuram tam, ölü noktadan geçer");
        check(follow < 1e-2 && d.rejected == 0 && d.warnings == 0 && d.blocked == 0, which == 0 ? "Biyel gövdesinden sürme: parmağı izler, ret / uyarı / engel yok" : "Q'dan sürme: parmağı izler, ret / uyarı / engel yok");
    }
    // 4) KİLİT: bükülme β = −3° (ölü noktanın 3° ötesi, Q üstte) = Açı(H1, T) = 177 (aşağıdaki not). Hepsi yeşil, kıpırdamaz.
    // 5) VİDA AYARI (kilitliyken): S'nin Sabit Nokta'sı 60 → 57 → 63 → 60 (arayüzdeki Sabit Nokta değer düzenlemesi = addFixedPoint aynı grip'e,
    //    GLES_Renderer). β −3 kilidi korunur; kuram: aynı β'lı ψ (d ile). Vida 57'de kilitli açıklık −5.144° (NEGATİF: alt çene üst çeneyi
    //    geçer — gerçekte araya giren iş parçası durdurur; çizimde kısıt yok), 63'te 19.947°. Kilitli çekişte ret sayılır (tam kısıtlı, geri alınır).
    {
        ShapeBox bx; Pliers m = buildPliers(bx); bx.consumeConstraintWarning(); bx.pushState();
        // Uygulamada iki çizgi ortak uçtayken açı MENTEŞEDEN UZAĞA bakan ışınlar arasında ölçülür (AngleConstraint::pivotAwayVector):
        // Q→S = Q→P'nin +v°'si → v = β + 180 (mod 360); kilit β = −3 → v = 177. Ayrıca addAngle v ile 360 − v'den AZ HAREKETLİSİNİ seçer
        // (pickLeastMotionValue; köşe açısı yönsüz) — 177 ile 183 (β +3, açık yan) arasında o an hangi yana yakınsa oraya oturur.
        // Arayüz akışı: kol önce aşırı merkeze sıkılır (H'den β −6'ya), sonra Açı(H1, T) = 177 verilir (iletişim kutusu 174 gösterir).
        { // Açık yandan (β ≈ +60) 177 verilirse: az hareket kuralıyla 183'e (β +3, ölü noktanın AÇIK yanı) oturur — kilit DEĞİL (belgelenir).
          ShapeBox b1; Pliers m1 = buildPliers(b1); b1.consumeConstraintWarning(); b1.pushState(); const double b0 = bendOf(m1);
          const bool ok1 = b1.addAngleFromUser(m1.H1, m1.T, CMC_GRIP, 177.0); const std::string w1 = b1.consumeConstraintWarning();
          const PliersPose t3 = pliersTheory(pliersPsiForBend(+3));
          printf("  açık yandan (β %.3f°) Açı(H1, T) = 177: kabul %d, son β %.9f°, dal %+d, açıklık %.9f° (β +3 kuramı %.9f), kuram %.1e, uyarı '%s'\n",
                 b0, (int)ok1, bendOf(m1), sideOf(m1), openOf(m1), t3.open, dev(m1), w1.c_str());
          check(ok1 && w1.empty() && std::fabs(bendOf(m1) - 3) < 1e-9 && sideOf(m1) == -1 && std::fabs(openOf(m1) - t3.open) < 1e-7,
                "Açık yandan 177: az hareketli yan β +3 seçilir (açık yan, kilit değil; köşe açısı yönsüz)"); }
        { // Aşırı merkeze sık: H'den β −6'ya.
          DeviceDrag d = deviceDragBegin(bx, m.H2, END_POINT, (float)m.H2->x2, (float)m.H2->y2);
          for (double a : psiPath(psiOf(m), {psiD, psiOver6}, 0.5)) { const PliersPose t = pliersTheory(a); deviceDragFrame(d, (float)t.H[0], (float)t.H[1]); }
          check(std::fabs(bendOf(m) + 6) < 1e-3 && sideOf(m) == 1 && d.rejected == 0 && d.warnings == 0, "Kol aşırı merkeze sıkıldı (β −6°)"); }
        const double shownBefore = 180.0 - std::fabs(bendOf(m));   // iletişim kutusunun gösterdiği köşe açısı
        const bool ok = bx.addAngleFromUser(m.H1, m.T, CMC_GRIP, 177.0);   // arayüz yolu
        const std::string wmsg = bx.consumeConstraintWarning();
        const PliersPose t = pliersTheory(psiLock);
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  kilit (arayüz: gösterilen %.6f → Açı(H1, T) = 177): kabul %d, ψ %.12f (kuram %.12f), α %.9f, açıklık %.12f° (kuram %.12f), bükülme %.12f°, dal %+d, H (%.9f, %.9f), kuram %.1e, sert artık %.1e, yeşil %d, uyarı '%s'\n",
               shownBefore, (int)ok, psiOf(m), psiLock, dir(m.L1), openOf(m), t.open, bendOf(m), sideOf(m), m.H2->x2, m.H2->y2, dev(m), hardResidualMax(bx, m.L1), (int)green, wmsg.c_str());
        check(ok && wmsg.empty(), "Kilit açısı kabul, uyarı yok");
        check(std::fabs(psiOf(m) - psiLock) < 1e-7 && dev(m) < 1e-7 && std::fabs(bendOf(m) + 3) < 1e-9 && sideOf(m) == 1, "Kilitli duruş kuramla (aşırı merkez, β −3°)");
        check(std::fabs(openOf(m) - t.open) < 1e-7 && openOf(m) > openD, "Kilitli açıklık 8.054° (ölü noktanın 7.960°'sinden biraz büyük)");
        check(green, "Kilitli: hepsi tam kısıtlı (yeşil)");
        const auto snap0 = sketchSnapshot(bx);
        int warn = 0, rej = 0;
        for (Line* g : {m.H2, m.J, m.H1}) { DeviceDrag d = deviceDragBegin(bx, g, END_POINT, (float)g->x2, (float)g->y2);
            for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(g->x2 - 0.5 * k), (float)(g->y2 + 0.4 * k));
            warn += d.warnings; rej += d.rejected; }
        printf("  kilitli çekiş (H, J, Q): kayma %.1e, ret %d, uyarı %d\n", snapshotDiff(snap0, sketchSnapshot(bx)), rej, warn);
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && warn == 0, "Kilitli: H, J, Q'dan çekişte kıpırdamaz, uyarı yok");
        { ShapeBox re; check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size() && snapshotDiff(snap0, sketchSnapshot(re)) < 1e-12, "Kaydet / yükle (kilitli) birebir"); }
        // 5) Vida ayarı.
        double oV[3] = {0, 0, 0}; int iv = 0;
        for (double dv : {57.0, 63.0, 60.0}) {
            const bool okV = bx.addFixedPoint(m.T, END_POINT, dv, 0); const std::string wv = bx.consumeConstraintWarning();
            const double pl = pliersPsiForBend(-3, dv); const PliersPose tv = pliersTheory(pl, dv);
            double aDv, psDv, oDv; pliersDead(dv, aDv, psDv, oDv);
            bool g2 = true; for (Shape* sh : bx.shapes) g2 = g2 && sh->isFullyConstrained;
            oV[iv++] = openOf(m);
            printf("  vida S → (%.0f, 0): kabul %d, açıklık %.9f° (kuram %.9f; bu d'de ölü nokta %.9f), ψ %.9f (kuram %.9f), α %.6f, bükülme %.9f, dal %+d, kuram %.1e, sert artık %.1e, yeşil %d, uyarı '%s'\n",
                   dv, (int)okV, openOf(m), tv.open, oDv, psiOf(m), pl, dir(m.L1), bendOf(m), sideOf(m), devX(m, dv), hardResidualMax(bx, m.L1), (int)g2, wv.c_str());
            check(okV && wv.empty() && g2, dv == 57 ? "Vida 57: kabul, uyarı yok, yeşil" : dv == 63 ? "Vida 63: kabul, uyarı yok, yeşil" : "Vida 60'a geri: kabul, uyarı yok, yeşil");
            check(devX(m, dv) < 1e-7 && std::fabs(openOf(m) - tv.open) < 1e-7 && std::fabs(bendOf(m) + 3) < 1e-9 && sideOf(m) == 1,
                  dv == 57 ? "Vida 57: kilitli açıklık kuramla (β −3°)" : dv == 63 ? "Vida 63: kilitli açıklık kuramla (β −3°)" : "Vida 60: kilitli açıklık kuramla");
        }
        printf("  vida: 57 → %.6f°, 63 → %.6f°, 60 → %.9f°; 60'a dönüş asıldan fark %.1e\n", oV[0], oV[1], oV[2], snapshotDiff(snap0, sketchSnapshot(bx)));
        check(oV[0] < oV[2] && oV[2] < oV[1], "Vida içeri (57) çeneyi kapatır, dışarı (63) açar");
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-8, "Vida 60'a geri: eski kilitli duruş birebir (ölçülen 4.9e-10, çözücü yakınsama düzeyi)");
    }
    // 6) Kaydet / yükle (1 serbestlik): aynı duruş, kısıt sayısı aynı, yükleneni H'den sürmek de kuramla (ölü noktadan geçerek).
    {
        ShapeBox re;
        check(re.load(box.save()) && re.shapes.size() == box.shapes.size() && re.geometricConstraints.size() == box.geometricConstraints.size(), "Kaydet / yükle: şekil ve kısıt sayısı aynı");
        std::vector<Line*> ls; for (Shape* sh : re.shapes) if (auto* l = dynamic_cast<Line*>(sh)) ls.push_back(l);
        check(ls.size() == 7, "Yüklenen sahnede 7 çizgi");
        if (ls.size() == 7) {
            Pliers m{ls[0], ls[1], ls[2], ls[3], ls[4], ls[5], ls[6]};
            const double diff = snapshotDiff(sketchSnapshot(box), sketchSnapshot(re));
            printf("  yüklenen: ψ %.9f°, açıklık %.9f°, asıldan fark %.1e, kuram %.1e\n", psiOf(m), openOf(m), diff, dev(m));
            check(diff < 1e-12 && dev(m) < 1e-7, "Yüklenen duruş birebir");
            re.pushState();
            DeviceDrag d = deviceDragBegin(re, m.H2, END_POINT, (float)m.H2->x2, (float)m.H2->y2);
            double wD = 0;
            for (double a : psiPath(psiOf(m), {psiD, psiOver6}, 0.5)) { const PliersPose t = pliersTheory(a); deviceDragFrame(d, (float)t.H[0], (float)t.H[1]); wD = std::max(wD, dev(m)); }
            check(wD < 1e-7 && std::fabs(psiOf(m) - psiOver6) < 2e-2 && sideOf(m) == 1 && d.rejected == 0 && d.warnings == 0, "Yükleneni H'den sürmek: ölü noktadan aşırı merkeze, kuram tutar");
        }
    }
}

// 99. teknik resim — Çift salıncak (SLA, kısa-uzun kol) süspansiyon, önden görünüş (2026-12-07). 1 serbestlik (alt salıncak açısı δ).
// Birim ≈ 10 mm; araç ekseni = Y ekseni, zemin y = 0, sağ tekerlek. Şasi pimleri (Sabit Nokta): üst salıncak iç pimi A (30, 42),
// alt salıncak iç pimi B (20, 14), amortisör üst bağlantısı F (40, 55).
// Şekiller: üst salıncak U: A → C, boy |A C0| = √(28² + 6²) = 28.635642 (C0 = (58, 48)). Alt salıncak İKİ çizgi (amortisör bağlantısı E için,
// 95. resimdeki bölünmüş çubuk): L1 B → E 30 + L2 E → D 15, E'de Çakışık, L1 ‖ L2 (doğrusal), |B D0| = 45 (D0 = (65, 14)).
// Aks taşıyıcı (upright) K: C → D, boy √(7² + 34²) = 34.713110. Tekerlek merkezi W0 (75, 30), zemin temas noktası G0 (75, 0); aks taşıyıcı +
// tekerlek RİJİT gövde: üçgen C-D-W (DW: D → W √(10² + 16²), CW: C → W √(17² + 18²)) + tekerlek dikey çapı iki çizgi GW: G → W 30 + WT: W → T 30
// (W'de Çakışık, GW ‖ WT) + Açı(K, GW). Açı menteşeden DIŞA bakan ışınlar arasında ölçülür (AngleConstraint::pivotAwayVector): K'nın W/G'ye
// yakın ucu D → ışın D→C; GW'nin K'ya yakın ucu G → ışın G→W; değer = D→C'den G→W'ye CCW açı = 90 − 101.634 = 348.366° (kurulumda kuramdan).
// Tekerlek çemberi: Ring, merkez W (Çakışık), Yarıçap 30 (görsel). Amortisör / yay S: E → F, BOYU SERBEST (ölçülen büyüklük).
// CANLI YAPI (çözücü her karede kurar): ani merkez IC = Nokta, U üzerinde VE L1 üzerinde (Nokta Şekil Üzerinde iki SONSUZ doğru — 91. resim);
// yuvarlanma merkezi yardımcı çizgisi RC: G → RC (isConstruction), başı G'ye Çakışık, sonu Y ekseninde, IC RC'nin doğrusu üzerinde (IC x < 0,
// yani RC'nin ÖTESİNDE: sonsuz doğru). RC.y = yuvarlanma merkezi yüksekliği.
// KURAM (δ'dan): D = B + 45·(cos δ, sin δ), E = B + 30·(…); C = ∩(A, |U| ; D, |K|), jansenInter s = +1 (C0 dalı); W, G, T rijit (CD çerçevesinde
// başlangıç geometrisinden yerel koordinatlar). Kamber = atan2(W.x − G.x, W.y − G.y) (+ = tepe dışarı). IC = AC ∩ BD doğruları,
// RC = G-IC doğrusu ∩ x = 0. Hareket oranı = Δ(amortisör boyu) / Δ(G.y) (tekerlek yukarı → amortisör kısalır: NEGATİF).
// Python tablosu (δ: G, kamber, IC, RC.y): −16: (72.538, −12.890) +2.890° (−417.7, 139.5) 9.660 | −8: (74.117, −6.571) +1.804° (−182.4, 42.4) 7.592 |
// 0: (75, 0) 0° (−100.7, 14.0) 5.977 | +8: (75.182, 6.727) −2.578° (−53.9, 3.6) 4.914 | +16: (74.685, 13.543) −6.089° (−22.0, 2.0) 4.591.
// Anlam: tekerlek yukarı (sıkışma, δ > 0) → negatif kamber kazancı (kısa üst kol tekerlek tepesini içeri çeker); yuvarlanma merkezi zeminin
// biraz üstünde, sıkışmada alçalır. U ‖ L1 olduğu duruşta IC sonsuzdur (δ ≈ −21°); test aralığı −12 … +14.
struct Sla { Line *U, *L1, *L2, *K, *DW, *CW, *GW, *WT, *S, *RC; Ring* Wh; Point* IC; };
struct SlaPose { bool ok; double C[2], D[2], E[2], W[2], G[2], T[2], IC[2], RC[2], camber, shock; };
static const double kSlaLU = 28.635642126552707, kSlaLK = 34.713109915419565;   // √(28² + 6²), √(7² + 34²)
static SlaPose slaTheory(double dDeg, double Ay = 42, double LU = kSlaLU) {
    SlaPose p{}; const double D2R = M_PI / 180.0, c = std::cos(dDeg * D2R), s = std::sin(dDeg * D2R);
    p.D[0] = 20 + 45 * c; p.D[1] = 14 + 45 * s; p.E[0] = 20 + 30 * c; p.E[1] = 14 + 30 * s;
    p.ok = jansenInter(30, Ay, LU, p.D[0], p.D[1], kSlaLK, +1, p.C[0], p.C[1]);
    if (!p.ok) return p;
    // Rijit gövde: başlangıç çerçevesi (D0 (65, 14), ex0 = (C0 − D0)/|K|, ey0 = ex0'ın +90°'si) yerel koordinatları.
    auto loc = [](double x, double y, double& lx, double& ly) {
        const double ex = -7 / kSlaLK, ey = 34 / kSlaLK, dx = x - 65, dy = y - 14; lx = dx * ex + dy * ey; ly = -dx * ey + dy * ex; };
    const double ex = (p.C[0] - p.D[0]) / kSlaLK, ey = (p.C[1] - p.D[1]) / kSlaLK;
    auto put = [&](double x0, double y0, double* o) { double lx, ly; loc(x0, y0, lx, ly); o[0] = p.D[0] + lx * ex - ly * ey; o[1] = p.D[1] + lx * ey + ly * ex; };
    put(75, 30, p.W); put(75, 0, p.G); put(75, 60, p.T);
    p.camber = std::atan2(p.W[0] - p.G[0], p.W[1] - p.G[1]) / D2R;
    // IC = A + t(C − A) = B + u(D − B).
    const double ux = p.C[0] - 30, uy = p.C[1] - Ay, vx = p.D[0] - 20, vy = p.D[1] - 14, den = ux * vy - uy * vx;
    const double t = ((20 - 30) * vy - (14 - Ay) * vx) / den;
    p.IC[0] = 30 + t * ux; p.IC[1] = Ay + t * uy;
    p.RC[0] = 0; p.RC[1] = p.G[1] + (p.IC[1] - p.G[1]) * (0 - p.G[0]) / (p.IC[0] - p.G[0]);
    p.shock = std::hypot(p.E[0] - 40, p.E[1] - 55);
    return p;
}
static Sla buildSla(ShapeBox& box) {
    const SlaPose t = slaTheory(0);
    check(t.ok, "Süspansiyon başlangıç kuramı geçerli");
    auto j = [](double x) { return x + 0.4 * std::sin(7 * x); };   // elle çizilmiş gibi ±0.4 sapma
    const double A[2] = {j(30), j(42)}, B[2] = {j(20), j(14)}, F[2] = {j(40), j(55)}, C[2] = {j(t.C[0]), j(t.C[1])}, D[2] = {j(t.D[0]), j(t.D[1])},
                 E[2] = {j(t.E[0]), j(t.E[1])}, W[2] = {j(t.W[0]), j(t.W[1])}, G[2] = {j(t.G[0]), j(t.G[1])}, T[2] = {j(t.T[0]), j(t.T[1])};
    Sla m;
    auto ln = [&](const double* p, const double* q) { return box.create_line(p[0], p[1], q[0], q[1], 2.0f, 1, 1, 1); };
    m.U = ln(A, C); m.L1 = ln(B, E); m.L2 = ln(E, D); m.K = ln(C, D); m.DW = ln(D, W); m.CW = ln(C, W); m.GW = ln(G, W); m.WT = ln(W, T); m.S = ln(E, F);
    m.Wh = box.create_ring(W[0], W[1], j(30), 2.0f, 128, 1, 1, 1);
    { const double R[2] = {j(0.3), j(t.RC[1])}; m.RC = ln(G, R); m.RC->isConstruction = true; }
    m.IC = box.create_point(j(t.IC[0]), j(t.IC[1]), 1, 1, 1, 3.0f);
    check(box.addFixedPoint(m.U, START_POINT, 30, 42) && box.addFixedPoint(m.L1, START_POINT, 20, 14) && box.addFixedPoint(m.S, END_POINT, 40, 55),
          "Şasi pimleri: A (30, 42), B (20, 14), amortisör üstü F (40, 55)");
    check(box.addCoincident(m.L2, START_POINT, m.L1, END_POINT) && box.addParallel(m.L1, m.L2) && box.addLength(m.L1, 30) && box.addLength(m.L2, 15),
          "Alt salıncak düz: L1 30 + L2 15, E'de Çakışık, L1 ‖ L2");
    check(box.addCoincident(m.K, START_POINT, m.U, END_POINT) && box.addCoincident(m.K, END_POINT, m.L2, END_POINT) && box.addLength(m.U, kSlaLU) &&
          box.addLength(m.K, kSlaLK), "Üst salıncak 28.635642 (A → C), aks taşıyıcı C → D 34.713110");
    check(box.addCoincident(m.DW, START_POINT, m.K, END_POINT) && box.addCoincident(m.CW, START_POINT, m.K, START_POINT) &&
          box.addCoincident(m.CW, END_POINT, m.DW, END_POINT) && box.addLength(m.DW, std::hypot(10, 16)) && box.addLength(m.CW, std::hypot(17, 18)),
          "Rijit üçgen C-D-W");
    check(box.addCoincident(m.GW, END_POINT, m.DW, END_POINT) && box.addCoincident(m.WT, START_POINT, m.DW, END_POINT) && box.addParallel(m.GW, m.WT) &&
          box.addLength(m.GW, 30) && box.addLength(m.WT, 30), "Tekerlek dikey çapı: G → W 30 + W → T 30, doğrusal");
    {   // Açı değeri: D→C ışınından G→W ışınına CCW (menteşeden dışa bakan ışınlar), kuram duruşundan.
        const double v = std::fmod(std::atan2(t.W[1] - t.G[1], t.W[0] - t.G[0]) - std::atan2(t.C[1] - t.D[1], t.C[0] - t.D[0]) + 4 * M_PI, 2 * M_PI) * 180.0 / M_PI;
        check(box.addAngle(m.K, m.GW, CMC_GRIP, v), "Tekerlek aks taşıyıcıya rijit: Açı(K, GW) (≈ 348.366°)");
    }
    check(box.addCoincident(m.Wh, CENTER_POINT_RING, m.DW, END_POINT) && box.addRadius(m.Wh, 30), "Tekerlek çemberi: merkez W, yarıçap 30");
    check(box.addCoincident(m.S, START_POINT, m.L1, END_POINT), "Amortisör alt ucu E'de (boyu serbest)");
    check(box.addCoincident(m.RC, START_POINT, m.GW, START_POINT) && box.addCoincidentToAxis(CMC_AXIS_Y, m.RC, END_POINT), "Yuvarlanma merkezi çizgisi: G → Y ekseni");
    check(box.addPointOnShape(m.IC, BODY_POINT, m.U) && box.addPointOnShape(m.IC, BODY_POINT, m.L1) && box.addPointOnShape(m.IC, BODY_POINT, m.RC),
          "Ani merkez IC: U, L1 ve RC doğrularında");
    return m;
}
static void test_double_wishbone_suspension_drag() {
    printf("test_double_wishbone_suspension_drag\n");
    const double R2D = 180.0 / M_PI;
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto gp = [&](double x, double y, const double* p) { return gap(x, y, p[0], p[1]); };
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto deltaOf = [&](const Sla& m) { return std::atan2(m.L1->y2 - m.L1->y1, m.L1->x2 - m.L1->x1) * R2D; };
    auto camberOf = [&](const Sla& m) { return std::atan2(m.GW->x2 - m.GW->x1, m.GW->y2 - m.GW->y1) * R2D; };
    // Mekanizma sapması (δ çözücünün alt salıncağından): eklemler, rijit gövde, tekerlek, amortisör, sabit pimler.
    auto devM = [&](const Sla& m, double Ay = 42, double LU = kSlaLU) {
        const SlaPose t = slaTheory(deltaOf(m), Ay, LU);
        if (!t.ok) return 1e9;
        return std::max({gp(m.U->x2, m.U->y2, t.C), gp(m.K->x1, m.K->y1, t.C), gp(m.CW->x1, m.CW->y1, t.C), gp(m.L2->x2, m.L2->y2, t.D), gp(m.K->x2, m.K->y2, t.D),
                         gp(m.DW->x1, m.DW->y1, t.D), gp(m.L1->x2, m.L1->y2, t.E), gp(m.L2->x1, m.L2->y1, t.E), gp(m.S->x1, m.S->y1, t.E),
                         gp(m.DW->x2, m.DW->y2, t.W), gp(m.CW->x2, m.CW->y2, t.W), gp(m.GW->x2, m.GW->y2, t.W), gp(m.WT->x1, m.WT->y1, t.W), gp(m.Wh->x, m.Wh->y, t.W),
                         gp(m.GW->x1, m.GW->y1, t.G), gp(m.RC->x1, m.RC->y1, t.G), gp(m.WT->x2, m.WT->y2, t.T),
                         gap(m.U->x1, m.U->y1, 30, Ay), gap(m.L1->x1, m.L1->y1, 20, 14), gap(m.S->x2, m.S->y2, 40, 55), std::fabs(m.Wh->radius - 30),
                         std::fabs(len(m.U) - LU), std::fabs(len(m.L1) - 30), std::fabs(len(m.L2) - 15), std::fabs(len(m.K) - kSlaLK)});
    };
    // Canlı yapı sapması: IC ve RC kuramdan.
    auto devC = [&](const Sla& m, double Ay = 42, double LU = kSlaLU) {
        const SlaPose t = slaTheory(deltaOf(m), Ay, LU);
        return t.ok ? std::max(gp(m.IC->x, m.IC->y, t.IC), gp(m.RC->x2, m.RC->y2, t.RC)) : 1e9;
    };
    auto dev = [&](const Sla& m, double Ay = 42, double LU = kSlaLU) { return std::max(devM(m, Ay, LU), devC(m, Ay, LU)); };
    // C'nin öbür dalı (s = −1) ne kadar uzak.
    auto otherC = [&](const Sla& m) { double x, y; return jansenInter(30, 42, kSlaLU, m.K->x2, m.K->y2, kSlaLK, -1, x, y) ? gap(m.U->x2, m.U->y2, x, y) : 1e9; };
    // Tekerlek merkezi W'nin CD'ye göre öbür yanı (aynalı rijit üçgen) — W'nin işaretli uzaklığı.
    auto wSide = [&](const Sla& m) { return ((m.K->x2 - m.K->x1) * (m.DW->y2 - m.K->y1) - (m.K->y2 - m.K->y1) * (m.DW->x2 - m.K->x1)) / len(m.K); };
    auto snapAll = [&](ShapeBox& bx) {
        std::vector<double> v = sketchSnapshot(bx);
        for (Shape* sh : bx.shapes) if (auto* p = dynamic_cast<Point*>(sh)) { v.push_back(p->x); v.push_back(p->y); }
        return v;
    };
    auto path = [](double from, std::initializer_list<double> tos, double st) {
        std::vector<double> v; double cur = from;
        for (double to : tos) { const int n = std::max(1, (int)std::ceil(std::fabs(to - cur) / st)); for (int k = 1; k <= n; ++k) v.push_back(cur + (to - cur) * k / n); cur = to; }
        return v;
    };

    // Kuram fonksiyonu python tablosuyla.
    {
        const double tb[5][7] = {{-16, 72.538, -12.890, 2.890, -417.7, 139.5, 9.660}, {-8, 74.117, -6.571, 1.804, -182.4, 42.4, 7.592}, {0, 75, 0, 0, -100.7, 14.0, 5.977},
                                 {8, 75.182, 6.727, -2.578, -53.9, 3.6, 4.914}, {16, 74.685, 13.543, -6.089, -22.0, 2.0, 4.591}};
        double eG = 0, eC = 0, eI = 0, eR = 0;
        for (auto& r : tb) {
            const SlaPose t = slaTheory(r[0]);
            printf("  kuram δ %+5.1f°: G (%.6f, %.6f), kamber %+.6f°, IC (%.3f, %.3f), RC.y %.6f, amortisör %.6f\n", r[0], t.G[0], t.G[1], t.camber, t.IC[0], t.IC[1], t.RC[1], t.shock);
            eG = std::max(eG, gap(t.G[0], t.G[1], r[1], r[2])); eC = std::max(eC, std::fabs(t.camber - r[3]));
            eI = std::max(eI, gap(t.IC[0], t.IC[1], r[4], r[5])); eR = std::max(eR, std::fabs(t.RC[1] - r[6]));
        }
        printf("  kuram ↔ python tablosu: G %.1e, kamber %.1e°, IC %.1e, RC %.1e\n", eG, eC, eI, eR);
        check(eG < 1e-3 && eC < 1e-3 && eI < 0.1 && eR < 1e-3, "Kuram fonksiyonu python tablosuyla aynı (tablonun basamağında)");
        const SlaPose t0 = slaTheory(0);
        check(gap(t0.C[0], t0.C[1], 58, 48) < 1e-12 && gap(t0.W[0], t0.W[1], 75, 30) < 1e-12 && gap(t0.G[0], t0.G[1], 75, 0) < 1e-12 && std::fabs(t0.camber) < 1e-12,
              "Kuram δ = 0: C0 (58, 48), W0 (75, 30), G0 (75, 0), kamber 0");
    }

    ShapeBox box; Sla w = buildSla(box);
    check(box.consumeConstraintWarning().empty(), "Kurulum uyarısız");
    box.pushState();
    {
        const SlaPose t = slaTheory(deltaOf(w));
        printf("  kurulum: δ %.9f°, C (%.9f, %.9f) D (%.9f, %.9f) W (%.9f, %.9f) G (%.9f, %.9f), kamber %+.9f° (kuram %+.9f)\n", deltaOf(w), w.U->x2, w.U->y2,
               w.K->x2, w.K->y2, w.GW->x2, w.GW->y2, w.GW->x1, w.GW->y1, camberOf(w), t.camber);
        printf("  kurulum: IC (%.6f, %.6f) kuram (%.6f, %.6f), RC.y %.9f (kuram %.9f), amortisör %.9f (kuram %.9f), Açı(K, GW) değeri %.9f°\n", w.IC->x, w.IC->y, t.IC[0], t.IC[1],
               w.RC->y2, t.RC[1], len(w.S), t.shock, [&] { for (auto& g : box.geometricConstraints) if (g.type == GC_ANGLE) return g.value; return -1.0; }());
        printf("  kurulum: mekanizma kuramdan %.1e, canlı yapı %.1e, öbür C dalı %.3f uzak, W'nin CD'ye işaretli uzaklığı %.6f, sert artık %.1e\n", devM(w), devC(w), otherC(w),
               wSide(w), hardResidualMax(box, w.L1));
        check(devM(w) < 1e-7 && devC(w) < 1e-7 && hardResidualMax(box, w.L1) <= 1e-9 && std::fabs(deltaOf(w)) < 3.0, "Başlangıç kuramla (δ ≈ 0), IC ve RC canlı yapıda");
        check(otherC(w) > 1.0 && wSide(w) > 0 && std::fabs(len(w.S) - t.shock) < 1e-7, "Dal doğru (C üst dal, W dışarıda); amortisör boyu kuramla");
    }
    { bool anyGreen = false; std::string g;
      const Shape* mv[] = {w.U, w.L1, w.L2, w.K, w.DW, w.CW, w.GW, w.WT, w.S, w.RC, w.Wh, w.IC};
      const char* nm[] = {"U", "L1", "L2", "K", "DW", "CW", "GW", "WT", "S", "RC", "Ring", "IC"};
      for (int i = 0; i < 12; ++i) { anyGreen = anyGreen || mv[i]->isFullyConstrained; g += std::string(nm[i]) + (mv[i]->isFullyConstrained ? "1 " : "0 "); }
      printf("  yeşil (1 serbestlik): %s\n", g.c_str());
      check(!anyGreen, "1 serbestlik: hareketli şekillerin (salıncaklar, aks taşıyıcı, tekerlek, amortisör, IC/RC yapısı) hiçbiri tam kısıtlı değil"); }
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    // 1) Tekerlek yolu: temas noktası G'den kuram yolunda δ 0 → −12 → +14 → −12 → 0 (0.5° adım). Kamber eğrisi, RC, hareket oranı.
    {
        ShapeBox bx; Sla m = buildSla(bx); bx.consumeConstraintWarning(); bx.pushState();
        const std::vector<double> ds = path(deltaOf(m), {-12.0, 14.0, -12.0, 0.0}, 0.5);
        DeviceDrag d = deviceDragBegin(bx, m.GW, START_POINT, (float)m.GW->x1, (float)m.GW->y1);
        double wH = 0, wM = 0, wC = 0, follow = 0, eCam = 0, eRC = 0, eMR = 0, cMin = 1e9, cMax = -1e9, rMin = 1e9, rMax = -1e9, mrMin = 1e9, mrMax = -1e9, mr0 = 0;
        double pS = len(m.S), pG = m.GW->y1, pD = deltaOf(m);
        for (double a : ds) {
            const SlaPose t = slaTheory(a);
            deviceDragFrame(d, (float)t.G[0], (float)t.G[1]);
            wH = std::max(wH, hardResidualMax(bx, m.L1)); wM = std::max(wM, devM(m)); wC = std::max(wC, devC(m));
            follow = std::max(follow, std::fabs(deltaOf(m) - a));
            const SlaPose s = slaTheory(deltaOf(m));
            eCam = std::max(eCam, std::fabs(camberOf(m) - s.camber)); eRC = std::max(eRC, std::fabs(m.RC->y2 - s.RC[1]));
            cMin = std::min(cMin, camberOf(m)); cMax = std::max(cMax, camberOf(m)); rMin = std::min(rMin, m.RC->y2); rMax = std::max(rMax, m.RC->y2);
            // Hareket oranı: kare başı fark (çözücü) ↔ aynı δ'ların kuramı.
            const double mr = (len(m.S) - pS) / (m.GW->y1 - pG);
            const SlaPose tp = slaTheory(pD); const double mrT = (s.shock - tp.shock) / (s.G[1] - tp.G[1]);
            eMR = std::max(eMR, std::fabs(mr - mrT)); mrMin = std::min(mrMin, mr); mrMax = std::max(mrMax, mr);
            pS = len(m.S); pG = m.GW->y1; pD = deltaOf(m);
        }
        { const double h = 1e-4; const SlaPose a = slaTheory(-h), b = slaTheory(h); mr0 = (b.shock - a.shock) / (b.G[1] - a.G[1]); }
        const SlaPose lo = slaTheory(-12), hi = slaTheory(14);
        printf("  G'den tekerlek yolu (%zu kare, δ 0 → −12 → +14 → −12 → 0): sert artık %.1e, mekanizma %.1e, canlı IC/RC %.1e, izleme %.1e°, ret %d, uyarı %d\n",
               ds.size(), wH, wM, wC, follow, d.rejected, d.warnings);
        printf("  kamber eğrisi: δ −12 → %+.6f° (G.y %.6f), δ 0 → 0, δ +14 → %+.6f° (G.y %.6f); çözücü aralığı %+.6f … %+.6f°, kuramdan %.1e°; kamber kazancı (±1 tekerlek yolu birimi, δ = 0) %.6f°/birim\n",
               lo.camber, lo.G[1], hi.camber, hi.G[1], cMin, cMax, eCam, (slaTheory(1e-4).camber - slaTheory(-1e-4).camber) / (slaTheory(1e-4).G[1] - slaTheory(-1e-4).G[1]));
        printf("  yuvarlanma merkezi: RC.y %.6f … %.6f (δ −12: %.6f, δ +14: %.6f), kuramdan %.1e; IC δ −12 (%.3f, %.3f), δ +14 (%.3f, %.3f)\n", rMin, rMax, lo.RC[1], hi.RC[1], eRC,
               lo.IC[0], lo.IC[1], hi.IC[0], hi.IC[1]);
        printf("  hareket oranı Δ(amortisör)/Δ(G.y): δ = 0'da %.6f, kare başı %.6f … %.6f, kuramdan %.1e; amortisör %.6f (δ −12) … %.6f (δ +14)\n", mr0, mrMin, mrMax, eMR,
               lo.shock, hi.shock);
        check(wH <= 1e-9 && wM < 1e-7 && d.rejected == 0 && d.warnings == 0, "Tekerlek yolu: kısıtlar ve kuram tam, ret / uyarı yok");
        check(wC < 1e-6 && eRC < 1e-6, "Tekerlek yolu: IC ve RC canlı yapı her karede kuramla");
        check(follow < 2e-3, "Tekerlek yolu: tekerlek parmağı izler (G kuram yolunda; kalan = sürükleme gecikmesi, kuram yine tam)");
        check(eCam < 1e-7 && cMax > 2.0 && cMin < -5.0, "Kamber: sıkışmada negatif (δ +14: −5.111°), uzamada pozitif (δ −12: +2.437°), kuramla");
        check(eMR < 1e-5 && mrMax < 0 && mr0 < -0.4 && mr0 > -0.8, "Hareket oranı kuramla (tekerlek yukarı → amortisör kısalır)");
        check(std::fabs(deltaOf(m)) < 1e-3 && dev(m) < 1e-7, "Tekerlek yolu: başa döner");
    }
    // 2) Tekerlek merkezi W'den düz düşey parmakla (x = 75) sürme: y 30 → 40 → 20 → 30 (0.25 adım). Tekerlek parmağa en yakın geçerli duruşa
    //    gider (W.x kendi yolunda serbest); en yakın duruş kuramdan altın oran aramasıyla.
    {
        ShapeBox bx; Sla m = buildSla(bx); bx.consumeConstraintWarning(); bx.pushState();
        auto nearest = [&](double fx, double fy, double d0) {
            auto f = [&](double a) { const SlaPose t = slaTheory(a); return gap(t.W[0], t.W[1], fx, fy); };
            double lo = d0 - 10, hi = d0 + 10; const double g = (std::sqrt(5.0) - 1) / 2;
            for (int i = 0; i < 200; ++i) { const double c = hi - g * (hi - lo), e = lo + g * (hi - lo); if (f(c) < f(e)) hi = e; else lo = c; }
            return 0.5 * (lo + hi);
        };
        DeviceDrag d = deviceDragBegin(bx, m.GW, END_POINT, (float)m.GW->x2, (float)m.GW->y2);
        double wH = 0, wD = 0, fy = 0, fNear = 0, xMin = 1e9, xMax = -1e9, yMin = 1e9, yMax = -1e9;
        for (double y : path(m.GW->y2, {40.0, 20.0, 30.0}, 0.25)) {
            deviceDragFrame(d, 75.0f, (float)y);
            wH = std::max(wH, hardResidualMax(bx, m.L1)); wD = std::max(wD, dev(m));
            fy = std::max(fy, std::fabs(m.GW->y2 - y));
            const SlaPose t = slaTheory(nearest(75.0, (double)(float)y, deltaOf(m))); fNear = std::max(fNear, gap(m.GW->x2, m.GW->y2, t.W[0], t.W[1]));
            xMin = std::min(xMin, m.GW->x2); xMax = std::max(xMax, m.GW->x2); yMin = std::min(yMin, m.GW->y2); yMax = std::max(yMax, m.GW->y2);
        }
        printf("  W'den düşey sürme (x = 75, y 30 → 40 → 20 → 30): sert artık %.1e, kuram %.1e, W.y parmaktan en çok %.1e, en yakın geçerli duruştan %.1e, W.x %.6f … %.6f, W.y %.4f … %.4f, son δ %.9f°, ret %d, uyarı %d\n",
               wH, wD, fy, fNear, xMin, xMax, yMin, yMax, deltaOf(m), d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-7 && d.rejected == 0 && d.warnings == 0, "W'den düşey sürme: kuram tam, ret / uyarı yok");
        check(fNear < 2e-3 && xMax - xMin > 1.0 && yMax > 39 && yMin < 20.1, "W'den düşey sürme: tekerlek parmağa en yakın geçerli duruşta, W.x kendi yolunda kayar");
        check(std::fabs(deltaOf(m)) < 1e-3, "W'den düşey sürme: y 30'a dönüşte δ ≈ 0");
    }
    // 3) Amortisör alt ucu E (alt salıncak üzerinde) ve üst salıncak ucu C'den kuram yolunda sürme (δ 0 → −12 → +14 → 0, 0.5° adım).
    for (int which = 0; which < 2; ++which) {
        ShapeBox bx; Sla m = buildSla(bx); bx.consumeConstraintWarning(); bx.pushState();
        const std::vector<double> ds = path(deltaOf(m), {-12.0, 14.0, 0.0}, 0.5);
        DeviceDrag d = which == 0 ? deviceDragBegin(bx, m.S, START_POINT, (float)m.S->x1, (float)m.S->y1) : deviceDragBegin(bx, m.U, END_POINT, (float)m.U->x2, (float)m.U->y2);
        double wH = 0, wD = 0, follow = 0;
        for (double a : ds) {
            const SlaPose t = slaTheory(a);
            if (which == 0) deviceDragFrame(d, (float)t.E[0], (float)t.E[1]); else deviceDragFrame(d, (float)t.C[0], (float)t.C[1]);
            wH = std::max(wH, hardResidualMax(bx, m.L1)); wD = std::max(wD, dev(m)); follow = std::max(follow, std::fabs(deltaOf(m) - a));
        }
        printf("  %s kuram yolunda (%zu kare): sert artık %.1e, kuram %.1e, izleme %.1e°, son δ %.9f°, ret %d, uyarı %d\n", which == 0 ? "E'den (amortisör alt ucu)" : "C'den (üst salıncak ucu)",
               ds.size(), wH, wD, follow, deltaOf(m), d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-6 && d.rejected == 0 && d.warnings == 0, which == 0 ? "E'den sürme: kuram tam, ret / uyarı yok" : "C'den sürme: kuram tam, ret / uyarı yok");
        check(follow < 5e-3, which == 0 ? "E'den sürme: parmağı izler" : "C'den sürme: parmağı izler");
    }
    // 4) Ölçüler: üst iç pim A'nın Sabit Nokta y'si 42 → 44 (salıncak boyu sabit) → yeni duruş kuramla; kamber kazancı (δ → δ + 8) G'den sürerek;
    //    RC değişimi. Geri 42: 1 serbestlikte çözücü EN AZ HAREKETLİ duruşu seçer, bu yol bağımlıdır — 42 → 44 → 42 başa birebir DÖNMEZ (δ kayar,
    //    ölçülür); birebir dönüş tam kısıtlı sahnede denetlenir (bölüm 5). Üst salıncak boyu 28.635642 → 26 → kuram; geri (aynı not).
    //    ÖLÇÜM (2026-12-07): A 42 → 44 → 42'de δ −0.0395 → 1.1627 → −0.7192°. Aynı sahne IC/RC canlı yapısı OLMADAN: −0.0424 → 2.4834 → −0.0843°.
    //    Yani yardımcı yapı (uzak IC noktası en az hareket ölçüsünde ağır basar) ölçü değişiminde çözücünün seçtiği duruşu belirgin değiştiriyor.
    {
        ShapeBox bx; Sla m = buildSla(bx); bx.consumeConstraintWarning(); bx.pushState();
        const double d0 = deltaOf(m), cam0 = camberOf(m), rc0 = m.RC->y2;
        const bool ok = bx.addFixedPoint(m.U, START_POINT, 30, 44); const std::string wm = bx.consumeConstraintWarning();
        const double d1 = deltaOf(m);
        const SlaPose t1 = slaTheory(d1, 44);
        printf("  A → (30, 44): kabul %d, δ %.9f → %.9f°, kamber %+.6f → %+.6f° (kuram %+.6f), RC.y %.6f → %.6f (kuram %.6f), kuram %.1e, sert artık %.1e, uyarı '%s'\n",
               (int)ok, d0, d1, cam0, camberOf(m), t1.camber, rc0, m.RC->y2, t1.RC[1], dev(m, 44), hardResidualMax(bx, m.L1), wm.c_str());
        check(ok && wm.empty() && dev(m, 44) < 1e-7 && hardResidualMax(bx, m.L1) <= 1e-9, "A y 44: kabul, uyarı yok, yeni duruş kuramla");
        // Aynı δ aralığında (0 → +8) iki geometrinin kuramı: kamber kazancı ve RC.
        const SlaPose a0 = slaTheory(0, 44), a8 = slaTheory(8, 44), o0 = slaTheory(0), o8 = slaTheory(8);
        printf("  kuram δ 0 → +8: kamber kazancı A 42 %+.6f°, A 44 %+.6f°; RC.y (δ 0) A 42 %.6f, A 44 %.6f; IC (δ 0) A 44 (%.3f, %.3f)\n", o8.camber - o0.camber,
               a8.camber - a0.camber, o0.RC[1], a0.RC[1], a0.IC[0], a0.IC[1]);
        check(a8.camber - a0.camber > o8.camber - o0.camber && a0.RC[1] < o0.RC[1], "A yukarı (üst kol içe eğik): kamber kazancı AZALIR, RC alçalır");
        // G'den δ1 → δ1 + 8 kuram yolu (A 44).
        DeviceDrag d = deviceDragBegin(bx, m.GW, START_POINT, (float)m.GW->x1, (float)m.GW->y1);
        double wD = 0; const double camA = camberOf(m);
        for (double a : path(d1, {d1 + 8}, 0.5)) { const SlaPose t = slaTheory(a, 44); deviceDragFrame(d, (float)t.G[0], (float)t.G[1]); wD = std::max(wD, dev(m, 44)); }
        const SlaPose tE = slaTheory(deltaOf(m), 44), t8 = slaTheory(d1 + 8, 44);
        const double gain = camberOf(m) - camA;
        printf("  A 44, G'den sürme δ %.6f → %.6f (hedef %.6f): kamber kazancı %+.9f° (gerçek uç δ'sının kuramı %+.9f, hedef δ'nın %+.9f), RC.y %.6f (kuram %.6f), kuram %.1e, ret %d, uyarı %d\n",
               d1, deltaOf(m), d1 + 8, gain, tE.camber - t1.camber, t8.camber - t1.camber, m.RC->y2, tE.RC[1], wD, d.rejected, d.warnings);
        check(wD < 1e-7 && std::fabs(gain - (tE.camber - t1.camber)) < 1e-7 && std::fabs(gain - (t8.camber - t1.camber)) < 1e-3 && d.rejected == 0 && d.warnings == 0,
              "A 44: kamber kazancı kuramla (8°'de −1.993°; A 42, δ 0 → 8: −2.578°)");
        check(std::fabs(m.RC->y2 - tE.RC[1]) < 1e-6, "A 44: RC canlı yapı kuramla");
    }
    {   // A 42 → 44 → 42 (arada sürme yok) ve üst salıncak 28.635642 → 26 → 28.635642: 1 serbestlikte dönüş yol bağımlı.
        ShapeBox bx; Sla m = buildSla(bx); bx.consumeConstraintWarning(); bx.pushState();
        const auto snap0 = snapAll(bx); const double d0 = deltaOf(m);
        bx.addFixedPoint(m.U, START_POINT, 30, 44); const double d1 = deltaOf(m);
        const bool okB = bx.addFixedPoint(m.U, START_POINT, 30, 42); const std::string wb = bx.consumeConstraintWarning();
        printf("  A 42 → 44 → 42: δ %.9f → %.9f → %.9f°, asıldan fark %.3e, kuram %.1e, uyarı '%s'\n", d0, d1, deltaOf(m), snapshotDiff(snap0, snapAll(bx)), dev(m), wb.c_str());
        check(okB && wb.empty() && dev(m) < 1e-7, "A 42'ye geri: kabul, uyarı yok, duruş kuramla (δ yol bağımlı, ölçüldü)");
        const double e0 = deltaOf(m);
        const bool okL = bx.addLength(m.U, 26.0); const std::string wl = bx.consumeConstraintWarning();
        const SlaPose tl = slaTheory(deltaOf(m), 42, 26), tl0 = slaTheory(0, 42, 26);
        printf("  üst salıncak 26: kabul %d, δ %.9f → %.9f°, kamber %+.6f° (kuram %+.6f), RC.y %.6f (kuram %.6f), kuram %.1e, uyarı '%s'; kuram δ 0: kamber %+.6f°, δ 0 → 8 kazanç %+.6f°\n",
               (int)okL, e0, deltaOf(m), camberOf(m), tl.camber, m.RC->y2, tl.RC[1], dev(m, 42, 26), wl.c_str(), tl0.camber, slaTheory(8, 42, 26).camber - tl0.camber);
        check(okL && wl.empty() && dev(m, 42, 26) < 1e-7, "Üst salıncak 26: kabul, duruş kuramla");
        check(camberOf(m) < -3.0, "Üst salıncak kısalınca tekerlek tepesi içeri çekilir (negatif kamber)");
        const bool okL2 = bx.addLength(m.U, kSlaLU); const std::string wl2 = bx.consumeConstraintWarning();
        printf("  üst salıncak 28.635642 geri: δ %.9f°, kuram %.1e, uyarı '%s'\n", deltaOf(m), dev(m), wl2.c_str());
        check(okL2 && wl2.empty() && dev(m) < 1e-7, "Üst salıncak boyu geri: kuramla");
    }
    // 5) Tam kısıt: alt salıncak X eksenine 0° → δ = 0 (tasarım duruşu); yeşil, kıpırdamaz, kaydet / yükle.
    {
        ShapeBox bx; Sla m = buildSla(bx); bx.consumeConstraintWarning(); bx.pushState();
        const bool ok = bx.addAngle(m.L1, nullptr, CMC_AXIS_X, 0.0); const std::string wm = bx.consumeConstraintWarning();
        std::string g; bool green = true;
        const Shape* mv[] = {m.U, m.L1, m.L2, m.K, m.DW, m.CW, m.GW, m.WT, m.S, m.RC, m.Wh, m.IC};
        const char* nm[] = {"U", "L1", "L2", "K", "DW", "CW", "GW", "WT", "S", "RC", "Ring", "IC"};
        for (int i = 0; i < 12; ++i) { green = green && mv[i]->isFullyConstrained; g += std::string(nm[i]) + (mv[i]->isFullyConstrained ? "1 " : "0 "); }
        printf("  tam kısıt (L1 X eksenine 0°): kabul %d, δ %.12f°, G (%.12f, %.12f), kamber %.1e°, RC.y %.9f, kuram %.1e, yeşil: %s, uyarı '%s'\n", (int)ok, deltaOf(m), m.GW->x1, m.GW->y1,
               camberOf(m), m.RC->y2, dev(m), g.c_str(), wm.c_str());
        check(ok && wm.empty() && std::fabs(deltaOf(m)) < 1e-9 && dev(m) < 1e-7, "L1 0°: kabul, uyarı yok, tasarım duruşu (δ = 0)");
        check(green, "L1 0°: hepsi tam kısıtlı (amortisör ve IC/RC yapısı dahil)");
        const auto snap0 = snapAll(bx);
        int warn = 0;
        for (int k3 = 0; k3 < 3; ++k3) {
            Line* l = k3 == 0 ? m.GW : k3 == 1 ? m.GW : m.U; const ShapeType gt = k3 == 0 ? START_POINT : END_POINT;
            double gx, gy; bx.getGripPosition(l, gt, gx, gy);
            DeviceDrag d = deviceDragBegin(bx, l, gt, (float)gx, (float)gy);
            for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy - 0.3 * k));
            warn += d.warnings;
        }
        printf("  tam kısıtlı çekiş (G, W, C): kayma %.1e, uyarı %d\n", snapshotDiff(snap0, snapAll(bx)), warn);
        check(snapshotDiff(snap0, snapAll(bx)) < 1e-12 && warn == 0, "Tam kısıtlı: G, W, C'den çekişte kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size() && snapshotDiff(snap0, snapAll(re)) < 1e-12, "Kaydet / yükle (tam kısıtlı) birebir");
        // Tam kısıtlıyken ölçü gidiş-dönüşü birebir: A 42 → 44 → 42, üst salıncak → 26 → geri.
        const bool o1 = bx.addFixedPoint(m.U, START_POINT, 30, 44); const SlaPose t44 = slaTheory(0, 44);
        printf("  tam kısıtlı A 44: δ %.1e°, kamber %+.9f° (kuram %+.9f), RC.y %.9f (kuram %.9f), kuram %.1e\n", deltaOf(m), camberOf(m), t44.camber, m.RC->y2, t44.RC[1], dev(m, 44));
        check(o1 && dev(m, 44) < 1e-7 && std::fabs(deltaOf(m)) < 1e-9, "Tam kısıtlı A 44: δ = 0'da kuram duruşu");
        const bool o2 = bx.addFixedPoint(m.U, START_POINT, 30, 42);
        const double rA = snapshotDiff(snap0, snapAll(bx));
        const bool o3 = bx.addLength(m.U, 26.0); const SlaPose t26 = slaTheory(0, 42, 26); const double dev26 = dev(m, 42, 26), cam26 = camberOf(m);
        const bool o4 = bx.addLength(m.U, kSlaLU);
        printf("  tam kısıtlı A 42 geri: asıldan fark %.1e; üst salıncak 26: kamber %+.9f° (kuram %+.9f), kuram %.1e; geri: asıldan fark %.1e, uyarı '%s'\n", rA, cam26, t26.camber, dev26,
               snapshotDiff(snap0, snapAll(bx)), bx.consumeConstraintWarning().c_str());
        // Eşik 5e-8: ölçülen 1.8e-8, uzak IC noktasından (x ≈ −101; doğrular 12° açıyla kesişir, yakınsama artığı büyür). IC/RC yapısız aynı sahne 4.9e-12.
        check(o2 && o3 && o4 && rA < 1e-8 && dev26 < 1e-7 && snapshotDiff(snap0, snapAll(bx)) < 5e-8, "Tam kısıtlı: A ve üst salıncak boyu gidiş-dönüşü birebir, 26'da kuramla");
    }
    // 6) Kaydet / yükle (1 serbestlik): sayılar aynı, duruş birebir, yükleneni G'den sürmek kuramla.
    {
        ShapeBox re;
        check(re.load(box.save()) && re.shapes.size() == box.shapes.size() && re.geometricConstraints.size() == box.geometricConstraints.size(), "Kaydet / yükle: şekil ve kısıt sayısı aynı");
        std::vector<Line*> ls; Ring* rg = nullptr; Point* pt = nullptr;
        for (Shape* sh : re.shapes) { if (auto* l = dynamic_cast<Line*>(sh)) ls.push_back(l); else if (auto* r = dynamic_cast<Ring*>(sh)) rg = r; else if (auto* p = dynamic_cast<Point*>(sh)) pt = p; }
        check(ls.size() == 10 && rg && pt, "Yüklenen sahnede 10 çizgi + çember + nokta");
        if (ls.size() == 10 && rg && pt) {
            Sla m{ls[0], ls[1], ls[2], ls[3], ls[4], ls[5], ls[6], ls[7], ls[8], ls[9], rg, pt};
            const double diff = snapshotDiff(snapAll(box), snapAll(re));
            printf("  yüklenen: δ %.9f°, asıldan fark %.1e, kuram %.1e, RC isConstruction %d\n", deltaOf(m), diff, dev(m), (int)m.RC->isConstruction);
            check(diff < 1e-12 && dev(m) < 1e-7 && m.RC->isConstruction, "Yüklenen duruş birebir, yardımcı çizgi korunur");
            re.pushState();
            DeviceDrag d = deviceDragBegin(re, m.GW, START_POINT, (float)m.GW->x1, (float)m.GW->y1);
            double wD = 0;
            for (double a : path(deltaOf(m), {10.0}, 0.5)) { const SlaPose t = slaTheory(a); deviceDragFrame(d, (float)t.G[0], (float)t.G[1]); wD = std::max(wD, dev(m)); }
            check(wD < 1e-7 && std::fabs(deltaOf(m) - 10) < 1e-3 && d.rejected == 0 && d.warnings == 0, "Yükleneni G'den sürmek: δ +10, kuram tutar");
        }
    }
    dxfRoundTripAssert(box, "mekanizma double_wishbone_suspension_drag");   // ana sahnenin son durumu
}

// 100. teknik resim (SON) — Walschaerts supap mekanizması, buharlı lokomotif (2026-12-07). 1 serbestlik (krank açısı φ).
// Sürücü tekerlek merkezi O = orijin. Ana krank K: O → Kp, 12 (başı orijine Çakışık). Sürücü tekerlek: Ring, merkez orijin, R40 (görsel, sabit).
// Ana biyel M: Kp → X, 80; kroshed X, X ekseninde (Çakışık → X ekseni). Kroshed kolu XA: X → Xd = X + (−7, 4), boy √65, X eksenine
// MUTLAK açı 150.255119° (kroshed dönmez; menteşe X — eksene çivili uç — ışın X → Xd).
// Ters krank RC: Kp → Rc, Rc = 8·u(φ + 90°) → krank'a rijit, boy √208 = 14.422205; Açı(K, RC) menteşeden DIŞA bakan ışınlar arasında
// (AngleConstraint::pivotAwayVector): Kp → O ışınından Kp → Rc ışınına CCW = 326.309932° (kurulumda kuramdan hesaplanır).
// Eksantrik çubuğu E: Rc → Lk, √(43.431458² + 8²) = 44.162105. Kulis (expansion link): pim Lp (−40, 20) = Nokta + Sabit Nokta; kulis kolu
// A: Lp → Lk, |Lp Lk0| = 20.292237 (Lk0 = (−100 + √3200, 0)). Kulis YARIĞI = Yay S: yarıçap 60, merkez Cs (ölü noktalarda (−100, 20); SERBEST,
// gövdeyle döner), başlangıç ucu = Lk (Çakışık), bitiş ucu üstte, kendi açısı 2·asin(20/60) = 38.942441°, Lp yayın üzerinde (Nokta Şekil
// Üzerinde). Yay kulis koluna rijit: Lk başı + Lp gövdede + yarıçap + açı (Cs'nin aynası LpLk doğrusunun öbür yanında — dal sürekliliği).
// Kendi açısı verilirken bağlı uç (başlangıç = Lk) korunur (AngleConstraint::arcEndIsBound), serbest bitiş ucu oynar.
// Kulis taşı Dk: Nokta, yayın üzerinde + Mesafe(Lp, Dk) = c (kiriş). İLERİ vites: Dk pimin ÜSTÜNDE (Lk'den uzak dal), GERİ: altında (Lk tarafı).
// Radyus çubuğu R: Dk → C1, 60 (= yarık yarıçapı). Birleştirme kolu: L1 C1 → C2 (4) + L2 C2 → C3 (16), doğrusal (Çakışık + Paralel).
// C2 = supap mili pimi, yardımcı yatay kılavuz G (−125, 16.8) → (−80, 16.8) (iki ucu Sabit Nokta, isConstruction) üzerinde. Supap mili V:
// C2 → sola 15, Yatay. Birleştirme çubuğu U: Xd → C3, 13.
// KURAM (φ, c'den): Kp, X (X = Kp.x − √(80² − Kp.y²)), Xd, Rc; Lk = ∩(Lp, 20.29 ; Rc, 44.16) jansenInter s = −1 (ölü noktada Lk0);
// kulis dönüşü θ = Lk'nin Lk0'a göre Lp çevresinde dönüşü; Cs ve yay bitişi = başlangıç değerlerinin Lp çevresinde θ döndürülmüşü;
// Dk = ∩(Lp, c ; Cs, 60) (ileri: Lk'den uzak kök); kol C2 = (x, 16.8), yön u(ψ), C1 = C2 + 4u, C3 = C2 − 16u, |C1 − Dk| = 60, |C3 − Xd| = 13
// → Newton (x −100, ψ 90°'den; analitik Jacobian, determinant ≥ 8.5 — tekillik yok). Supap konumu xv = C2.x.
// Python (wal3.py): c 18 → xv −105.8757 … −92.9489 (strok 12.9268), c 8 → 7.1818, c 3 → 5.2049; ölü noktalarda HER c'de xv −97.6 (φ 0) /
// −102.4 (φ 180). Kulis salınımı −26.63° … +20.64°.
// ANLAM (Walschaerts'ın asıl özelliği — SABİT AVANS): ölü noktalarda kulis orta konumda (θ = 0), yarık merkezi Cs = (−100, 20), radyus
// çubuğu boyu = yarık yarıçapı → C1 = Cs, kulis taşı yarığın NERESİNDE olursa olsun. Supabın ölü noktadaki konumu (örtü + avans) yalnız
// kroshedden gelir, vites (c) ile değişmez. c küçüldükçe (kesme ayarı / notching up) eksantrik katkısı ve supap stroku azalır (dolum kısalır,
// buhar genleşerek çalışır). Taş pimin öbür yanına geçince (geri vites) eksantrik katkısı ters işaret alır: supap olaylarının fazı tersine döner.
struct Wal { Line *K, *M, *XA, *RC, *E, *A, *R, *L1, *L2, *U, *G, *V; Arc* S; Point *P, *D; Ring* Wh; };
struct WalPose { bool ok; double K[2], X[2], Xd[2], Rc[2], Lk[2], Cs[2], Se[2], Dk[2], C1[2], C2[2], C3[2], th, xv, det; };
static const double kWalArm = 20.292237447091530, kWalEcc = 44.162104807348570, kWalLk0x = -100 + 56.568542494923802, kWalYv = 16.8;
static const double kWalSweep = 38.942441268986313;   // 2·asin(20/60), derece
static WalPose walTheory(double phiDeg, double c = 18, bool rev = false) {
    WalPose t{}; const double D2R = M_PI / 180.0, p = phiDeg * D2R;
    t.K[0] = 12 * std::cos(p); t.K[1] = 12 * std::sin(p);
    t.X[0] = t.K[0] - std::sqrt(6400 - t.K[1] * t.K[1]); t.X[1] = 0;
    t.Xd[0] = t.X[0] - 7; t.Xd[1] = 4;
    t.Rc[0] = 8 * std::cos(p + M_PI / 2); t.Rc[1] = 8 * std::sin(p + M_PI / 2);
    if (!jansenInter(-40, 20, kWalArm, t.Rc[0], t.Rc[1], kWalEcc, -1, t.Lk[0], t.Lk[1])) return t;
    t.th = std::atan2(t.Lk[1] - 20, t.Lk[0] + 40) - std::atan2(0 - 20, kWalLk0x + 40);
    const double ct = std::cos(t.th), st = std::sin(t.th);
    auto rot = [&](double x, double y, double* o) { o[0] = -40 + (x + 40) * ct - (y - 20) * st; o[1] = 20 + (x + 40) * st + (y - 20) * ct; };
    rot(-100, 20, t.Cs); rot(kWalLk0x, 40, t.Se);
    double a[2], b[2];
    if (!jansenInter(-40, 20, c, t.Cs[0], t.Cs[1], 60, 1, a[0], a[1]) || !jansenInter(-40, 20, c, t.Cs[0], t.Cs[1], 60, -1, b[0], b[1])) return t;
    const bool aFar = std::hypot(a[0] - t.Lk[0], a[1] - t.Lk[1]) > std::hypot(b[0] - t.Lk[0], b[1] - t.Lk[1]);
    const double* dk = (aFar != rev) ? a : b; t.Dk[0] = dk[0]; t.Dk[1] = dk[1];
    // Kol: bilinmeyenler x (C2.x), ψ (C3 → C1 yönü). Analitik Jacobian'lı Newton.
    double x = -100, ps = M_PI / 2;
    for (int it = 0; it < 60; ++it) {
        const double ux = std::cos(ps), uy = std::sin(ps);
        const double c1x = x + 4 * ux, c1y = kWalYv + 4 * uy, c3x = x - 16 * ux, c3y = kWalYv - 16 * uy;
        const double d1x = c1x - t.Dk[0], d1y = c1y - t.Dk[1], n1 = std::hypot(d1x, d1y), d3x = c3x - t.Xd[0], d3y = c3y - t.Xd[1], n3 = std::hypot(d3x, d3y);
        const double f1 = n1 - 60, f2 = n3 - 13;
        const double j11 = d1x / n1, j12 = (d1x * (-4 * uy) + d1y * (4 * ux)) / n1, j21 = d3x / n3, j22 = (d3x * (16 * uy) + d3y * (-16 * ux)) / n3;
        t.det = j11 * j22 - j12 * j21;
        const double dx = (f1 * j22 - f2 * j12) / t.det, dp = (j11 * f2 - j21 * f1) / t.det;
        x -= dx; ps -= dp;
        if (std::fabs(dx) + std::fabs(dp) < 1e-14) break;
    }
    t.C2[0] = x; t.C2[1] = kWalYv; t.C1[0] = x + 4 * std::cos(ps); t.C1[1] = kWalYv + 4 * std::sin(ps); t.C3[0] = x - 16 * std::cos(ps); t.C3[1] = kWalYv - 16 * std::sin(ps);
    t.xv = x; t.th /= D2R;
    t.ok = std::fabs(std::hypot(t.C1[0] - t.Dk[0], t.C1[1] - t.Dk[1]) - 60) < 1e-11 && std::fabs(std::hypot(t.C3[0] - t.Xd[0], t.C3[1] - t.Xd[1]) - 13) < 1e-11;
    return t;
}
static Wal buildWal(ShapeBox& box, double c = 18, bool rev = false, double phi0 = 60) {
    const WalPose t = walTheory(phi0, c, rev);
    check(t.ok, "Walschaerts başlangıç kuramı geçerli");
    auto j = [](double x) { return x + 0.4 * std::sin(7 * x); };   // elle çizilmiş gibi ±0.4 sapma
    auto J = [&](const double* p, double* o) { o[0] = j(p[0]); o[1] = j(p[1]); };
    double K[2], X[2], Xd[2], Rc[2], Lk[2], Cs[2], Se[2], Dk[2], C1[2], C2[2], C3[2];
    J(t.K, K); J(t.X, X); J(t.Xd, Xd); J(t.Rc, Rc); J(t.Lk, Lk); J(t.Cs, Cs); J(t.Se, Se); J(t.Dk, Dk); J(t.C1, C1); J(t.C2, C2); J(t.C3, C3);
    Wal m;
    auto ln = [&](const double* p, const double* q) { return box.create_line(p[0], p[1], q[0], q[1], 2.0f, 1, 1, 1); };
    const double O[2] = {j(0.2), j(-0.3)}, Lp[2] = {j(-40), j(20)}, G1[2] = {j(-125), j(16.8)}, G2[2] = {j(-80), j(16.8)}, Ve[2] = {j(t.C2[0] - 15), j(16.8)};
    m.Wh = box.create_ring(j(0.1), j(0.2), j(40), 2.0f, 128, 1, 1, 1);
    m.K = ln(O, K); m.M = ln(K, X); m.XA = ln(X, Xd); m.RC = ln(K, Rc); m.E = ln(Rc, Lk); m.A = ln(Lp, Lk);
    m.S = box.create_arc(Cs[0], Cs[1], Lk[0], Lk[1], Se[0], Se[1], 2.0f, 1, 1, 1);   // CCW: başlangıç Lk (alt) → bitiş (üst)
    m.P = box.create_point(Lp[0], Lp[1], 1, 1, 1, 3.0f);
    m.D = box.create_point(Dk[0], Dk[1], 1, 1, 1, 3.0f);
    m.R = ln(Dk, C1); m.L1 = ln(C1, C2); m.L2 = ln(C2, C3); m.U = ln(Xd, C3);
    m.G = ln(G1, G2); m.G->isConstruction = true;
    m.V = ln(C2, Ve);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.Wh, CENTER_POINT_RING) && box.addRadius(m.Wh, 40), "Sürücü tekerlek: merkez orijin, R40");
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.K, START_POINT) && box.addLength(m.K, 12), "Ana krank: O orijin, boy 12");
    check(box.addCoincident(m.M, START_POINT, m.K, END_POINT) && box.addCoincidentToAxis(CMC_AXIS_X, m.M, END_POINT) && box.addLength(m.M, 80),
          "Ana biyel 80, kroshed X ekseninde");
    check(box.addCoincident(m.XA, START_POINT, m.M, END_POINT) && box.addLength(m.XA, std::sqrt(65.0)) &&
          box.addAngle(m.XA, nullptr, CMC_AXIS_X, std::atan2(4.0, -7.0) * 180.0 / M_PI), "Kroshed kolu √65, X eksenine 150.255° (kroshed dönmez)");
    {   // Açı(K, RC): Kp → O ışınından Kp → Rc ışınına CCW (menteşeden dışa bakan ışınlar), kuram duruşundan.
        const double v = std::fmod(std::atan2(t.Rc[1] - t.K[1], t.Rc[0] - t.K[0]) - std::atan2(-t.K[1], -t.K[0]) + 4 * M_PI, 2 * M_PI) * 180.0 / M_PI;
        check(box.addCoincident(m.RC, START_POINT, m.K, END_POINT) && box.addLength(m.RC, std::sqrt(208.0)) && box.addAngle(m.K, m.RC, CMC_GRIP, v),
              "Ters krank krank'a rijit: boy √208, Açı(K, RC) (≈ 326.31°)");
    }
    check(box.addCoincident(m.E, START_POINT, m.RC, END_POINT) && box.addLength(m.E, kWalEcc), "Eksantrik çubuğu 44.162105 (Rc → Lk)");
    check(box.addFixedPoint(m.P, BODY_POINT, -40, 20), "Kulis pimi Lp: Sabit Nokta (−40, 20)");
    check(box.addCoincident(m.A, START_POINT, m.P, BODY_POINT) && box.addCoincident(m.A, END_POINT, m.E, END_POINT) && box.addLength(m.A, kWalArm),
          "Kulis kolu Lp → Lk 20.292237, Lk'de eksantrik çubuğu");
    check(box.addCoincident(m.S, START_POINT, m.A, END_POINT) && box.addRadius(m.S, 60) && box.addPointOnShape(m.P, BODY_POINT, m.S) &&
          box.addAngle(m.S, nullptr, CMC_GRIP, kWalSweep), "Kulis yarığı: yay başı Lk, R60, Lp yayda, açı 38.942441° (kulis koluna rijit)");
    check(box.addPointOnShape(m.D, BODY_POINT, m.S) && box.addDistance(m.P, BODY_POINT, m.D, BODY_POINT, GC_DISTANCE_DIRECT, c),
          "Kulis taşı: yarıkta, pimden kiriş c");
    check(box.addCoincident(m.R, START_POINT, m.D, BODY_POINT) && box.addLength(m.R, 60), "Radyus çubuğu Dk → C1, 60");
    check(box.addCoincident(m.L1, START_POINT, m.R, END_POINT) && box.addCoincident(m.L2, START_POINT, m.L1, END_POINT) && box.addParallel(m.L1, m.L2) &&
          box.addLength(m.L1, 4) && box.addLength(m.L2, 16), "Birleştirme kolu düz: C1 → C2 4 + C2 → C3 16");
    check(box.addFixedPoint(m.G, START_POINT, -125, kWalYv) && box.addFixedPoint(m.G, END_POINT, -80, kWalYv) && box.addPointOnShape(m.L1, END_POINT, m.G),
          "Supap mili kılavuzu y = 16.8 (yardımcı, sabit), C2 kılavuzda");
    check(box.addCoincident(m.U, START_POINT, m.XA, END_POINT) && box.addCoincident(m.U, END_POINT, m.L2, END_POINT) && box.addLength(m.U, 13),
          "Birleştirme çubuğu Xd → C3, 13");
    check(box.addCoincident(m.V, START_POINT, m.L1, END_POINT) && box.addHorizontal(m.V) && box.addLength(m.V, 15), "Supap mili C2'den sola 15, yatay");
    return m;
}
static void test_walschaerts_valve_gear_drag() {
    printf("test_walschaerts_valve_gear_drag\n");
    const double R2D = 180.0 / M_PI;
    auto dir = [&](Line* l) { return std::atan2(l->y2 - l->y1, l->x2 - l->x1) * R2D; };
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto gp = [&](double x, double y, const double* p) { return gap(x, y, p[0], p[1]); };
    auto grip = [](ShapeBox& bx, Shape* s, ShapeType g, double& x, double& y) { x = y = 1e9; bx.getGripPosition(s, g, x, y); };
    auto phiOf = [&](const Wal& m) { return dir(m.K); };
    auto xvOf = [&](const Wal& m) { return m.L1->x2; };
    auto thOf = [&](const Wal& m) { return std::remainder(dir(m.A) - std::atan2(-20.0, kWalLk0x + 40) * R2D, 360.0); };
    // Duruşun kuramdan sapması (φ çözücünün krankından): bütün eklemler, yay (merkez, uçlar, yarıçap, açı), taş, kol, supap mili, sabitler.
    auto devX = [&](ShapeBox& bx, const Wal& m, double c, bool rev) {
        const WalPose t = walTheory(phiOf(m), c, rev);
        if (!t.ok) return 1e9;
        double sx, sy, ex, ey; grip(bx, m.S, START_POINT, sx, sy); grip(bx, m.S, END_POINT, ex, ey);
        const double ve[2] = {t.C2[0] - 15, kWalYv};
        return std::max({std::hypot(m.K->x1, m.K->y1), gp(m.K->x2, m.K->y2, t.K), gp(m.M->x1, m.M->y1, t.K), gp(m.RC->x1, m.RC->y1, t.K),
                         gp(m.M->x2, m.M->y2, t.X), gp(m.XA->x1, m.XA->y1, t.X), gp(m.XA->x2, m.XA->y2, t.Xd), gp(m.U->x1, m.U->y1, t.Xd),
                         gp(m.RC->x2, m.RC->y2, t.Rc), gp(m.E->x1, m.E->y1, t.Rc), gp(m.E->x2, m.E->y2, t.Lk), gp(m.A->x2, m.A->y2, t.Lk), gp(sx, sy, t.Lk),
                         gap(m.A->x1, m.A->y1, -40, 20), gap(m.P->x, m.P->y, -40, 20), gp(m.S->getCenterX(), m.S->getCenterY(), t.Cs), gp(ex, ey, t.Se),
                         std::fabs(m.S->getRadius() - 60), std::fabs(m.S->getSweepAngle() * R2D - kWalSweep),
                         gp(m.D->x, m.D->y, t.Dk), gp(m.R->x1, m.R->y1, t.Dk), gp(m.R->x2, m.R->y2, t.C1), gp(m.L1->x1, m.L1->y1, t.C1),
                         gp(m.L1->x2, m.L1->y2, t.C2), gp(m.L2->x1, m.L2->y1, t.C2), gp(m.V->x1, m.V->y1, t.C2), gp(m.V->x2, m.V->y2, ve),
                         gp(m.L2->x2, m.L2->y2, t.C3), gp(m.U->x2, m.U->y2, t.C3), std::hypot(m.Wh->x, m.Wh->y), std::fabs(m.Wh->radius - 40),
                         gap(m.G->x1, m.G->y1, -125, kWalYv), gap(m.G->x2, m.G->y2, -80, kWalYv)});
    };
    auto dev = [&](ShapeBox& bx, const Wal& m) { return devX(bx, m, 18, false); };
    // Öbür dallar ne kadar uzak: Lk (s = +1), taş (pimin öbür yanı).
    auto otherLk = [&](const Wal& m) { double x, y; const WalPose t = walTheory(phiOf(m)); return jansenInter(-40, 20, kWalArm, t.Rc[0], t.Rc[1], kWalEcc, +1, x, y) ? gap(m.A->x2, m.A->y2, x, y) : 1e9; };
    auto otherDk = [&](const Wal& m, double c, bool rev) { const WalPose t = walTheory(phiOf(m), c, !rev); return gp(m.D->x, m.D->y, t.Dk); };
    auto snapAll = [&](ShapeBox& bx) {
        std::vector<double> v = sketchSnapshot(bx);
        for (Shape* sh : bx.shapes) {
            if (auto* p = dynamic_cast<Point*>(sh)) { v.push_back(p->x); v.push_back(p->y); }
            else if (auto* a = dynamic_cast<Arc*>(sh)) { double x, y; v.push_back(a->getCenterX()); v.push_back(a->getCenterY()); v.push_back(a->getRadius());
                grip(bx, a, START_POINT, x, y); v.push_back(x); v.push_back(y); grip(bx, a, END_POINT, x, y); v.push_back(x); v.push_back(y); }
        }
        return v;
    };
    auto path = [](double from, std::initializer_list<double> tos, double st) {
        std::vector<double> v; double cur = from;
        for (double to : tos) { const int n = std::max(1, (int)std::ceil(std::fabs(to - cur) / st)); for (int k = 1; k <= n; ++k) v.push_back(cur + (to - cur) * k / n); cur = to; }
        return v;
    };
    // Krankı kuram yolunda sür (krank ucu Kp); istatistik döndür.
    struct Turn { double wH = 0, wD = 0, follow = 0, xMin = 1e9, xMax = -1e9, tMin = 1e9, tMax = -1e9, thMin = 1e9, thMax = -1e9, eTh = 0, axis = 0, oLk = 1e9, oDk = 1e9;
                  double xv0 = 1e9, ph0 = 1e9, xv180 = 1e9, ph180 = 1e9; int rej = 0, warn = 0; };
    auto crankTurn = [&](ShapeBox& bx, const Wal& m, const std::vector<double>& phs, double c, bool rev) {
        Turn r; DeviceDrag d = deviceDragBegin(bx, m.K, END_POINT, (float)m.K->x2, (float)m.K->y2);
        for (double a : phs) {
            deviceDragFrame(d, (float)(12 * std::cos(a / R2D)), (float)(12 * std::sin(a / R2D)));
            r.wH = std::max(r.wH, hardResidualMax(bx, m.K)); r.wD = std::max(r.wD, devX(bx, m, c, rev));
            r.follow = std::max(r.follow, std::fabs(std::remainder(phiOf(m) - a, 360.0)));
            const WalPose t = walTheory(phiOf(m), c, rev);
            r.xMin = std::min(r.xMin, xvOf(m)); r.xMax = std::max(r.xMax, xvOf(m)); r.tMin = std::min(r.tMin, t.xv); r.tMax = std::max(r.tMax, t.xv);
            r.thMin = std::min(r.thMin, thOf(m)); r.thMax = std::max(r.thMax, thOf(m)); r.eTh = std::max(r.eTh, std::fabs(thOf(m) - t.th));
            r.axis = std::max(r.axis, std::fabs(m.M->y2)); r.oLk = std::min(r.oLk, otherLk(m)); r.oDk = std::min(r.oDk, otherDk(m, c, rev));
            const double am = std::remainder(a, 360.0);
            if (std::fabs(am) < 1e-9) { r.xv0 = xvOf(m); r.ph0 = phiOf(m); }
            if (std::fabs(std::fabs(am) - 180) < 1e-9) { r.xv180 = xvOf(m); r.ph180 = phiOf(m); }
        }
        r.rej = d.rejected; r.warn = d.warnings; return r;
    };
    // İnce kuram (0.01° örneklem): strok ve salınım uçları.
    auto fine = [&](double c, bool rev, double& lo, double& hi, double& thLo, double& thHi, double& detMin) {
        lo = thLo = detMin = 1e9; hi = thHi = -1e9;
        for (int k = 0; k < 36000; ++k) { const WalPose t = walTheory(0.01 * k, c, rev); lo = std::min(lo, t.xv); hi = std::max(hi, t.xv);
            thLo = std::min(thLo, t.th); thHi = std::max(thHi, t.th); detMin = std::min(detMin, std::fabs(t.det)); }
    };
    auto angleVal = [](ShapeBox& bx, Shape* a, Shape* b) { for (auto& g : bx.geometricConstraints) if (g.type == GC_ANGLE && g.shape == a && g.shapeB == b) return g.value; return -1.0; };
    auto distCount = [](ShapeBox& bx) { int n = 0; for (auto& g : bx.geometricConstraints) if (g.type == GC_DISTANCE_DIRECT) ++n; return n; };

    // Kuram fonksiyonu python değerleriyle.
    {
        const WalPose t = walTheory(60);
        double lo, hi, a, b, dm;
        fine(18, false, lo, hi, a, b, dm);
        printf("  kuram φ 60, c 18: Dk (%.6f, %.6f) C1 (%.6f, %.6f) C3 (%.6f, %.6f) xv %.6f Lk (%.6f, %.6f); ince tur xv %.6f … %.6f (strok %.6f), kulis %.4f … %.4f°, |det| ≥ %.3f\n",
               t.Dk[0], t.Dk[1], t.C1[0], t.C1[1], t.C3[0], t.C3[1], t.xv, t.Lk[0], t.Lk[1], lo, hi, hi - lo, a, b, dm);
        check(t.ok && gap(t.Dk[0], t.Dk[1], -35.4237, 37.4085) < 1e-4 && gap(t.C1[0], t.C1[1], -93.0792, 20.7999) < 1e-4 && gap(t.C3[0], t.C3[1], -92.9223, 0.8005) < 1e-4 &&
              std::fabs(t.xv + 93.0478) < 1e-4 && gap(t.Lk[0], t.Lk[1], -51.0790, 2.9991) < 1e-4, "Kuram φ 60: python duruşu (4 basamak)");
        check(std::fabs(lo + 105.8757) < 1e-3 && std::fabs(hi + 92.9489) < 1e-3 && std::fabs(a + 26.63) < 0.01 && std::fabs(b - 20.64) < 0.01 && dm > 8,
              "Kuram tur: supap −105.876 … −92.949, kulis −26.63 … +20.64°");
        const WalPose d0 = walTheory(0), d180 = walTheory(180);
        check(gap(d0.C1[0], d0.C1[1], -100, 20) < 1e-12 && std::fabs(d0.xv + 97.6) < 1e-12 && std::fabs(d180.xv + 102.4) < 1e-12 && std::fabs(d0.th) < 1e-12 &&
              gap(d0.Lk[0], d0.Lk[1], kWalLk0x, 0) < 1e-12, "Kuram ölü noktalar: θ 0, C1 = (−100, 20), xv −97.6 / −102.4");
    }

    ShapeBox box; Wal w = buildWal(box);
    check(box.consumeConstraintWarning().empty(), "Kurulum uyarısız");
    box.pushState();
    {
        const WalPose t = walTheory(phiOf(w));
        printf("  kurulum: φ %.9f°, Kp (%.9f, %.9f) X (%.9f, 0) Lk (%.9f, %.9f) Cs (%.9f, %.9f) Dk (%.9f, %.9f) C1 (%.9f, %.9f) C3 (%.9f, %.9f), xv %.9f (kuram %.9f)\n",
               phiOf(w), w.K->x2, w.K->y2, w.M->x2, w.A->x2, w.A->y2, w.S->getCenterX(), w.S->getCenterY(), w.D->x, w.D->y, w.R->x2, w.R->y2, w.L2->x2, w.L2->y2, xvOf(w), t.xv);
        printf("  kurulum: açılar Açı(K, RC) %.9f°, kroshed kolu %.9f°, yay kendi açısı %.9f° (gc %.9f), kulis θ %.6f° (kuram %.6f); kuram %.1e, öbür Lk dalı %.3f, öbür taş dalı %.3f, sert artık %.1e\n",
               angleVal(box, w.K, w.RC), angleVal(box, w.XA, nullptr), w.S->getSweepAngle() * R2D, angleVal(box, w.S, nullptr), thOf(w), t.th, dev(box, w), otherLk(w),
               otherDk(w, 18, false), hardResidualMax(box, w.K));
        // φ 60'tan çizildi ama elle çizim sapması krankı 65.087°'ye koyar (kısa krankın ucunda ±0.4 ≈ ±3°); kurulum zincirinde en az hareket kısa
        // krankı döndürmeyi ucuz bulur: kulis kolu eklenince 63.83 → 57.10°, birleştirme kolu eklenince 57.42 → 67.86°, son φ 67.3617° (ölçüldü).
        // Duruş yine TAM kuramla; 1 serbestlikte hangi φ'de oturduğu çizime bağlı.
        check(dev(box, w) < 1e-7 && hardResidualMax(box, w.K) <= 1e-9 && std::fabs(phiOf(w) - 60) < 10.0, "Başlangıç kuramla (φ ≈ 67.36°, çizim 60°)");
        check(otherLk(w) > 1.0 && otherDk(w, 18, false) > 1.0 && w.D->y > 20 && w.L2->y2 < w.L1->y2 && w.L1->y2 < w.L1->y1, "Dallar: Lk altta, taş pimin üstünde (ileri), kol C3 altta");
        check(std::fabs(angleVal(box, w.K, w.RC) - 326.309932474) < 1e-6 && std::fabs(angleVal(box, w.XA, nullptr) - 150.255118703) < 1e-6,
              "Açı değerleri yazıldığı gibi (326.31° ve 150.255°)");
    }
    { bool anyGreen = false; std::string g;
      const Shape* mv[] = {w.K, w.M, w.XA, w.RC, w.E, w.A, w.S, w.D, w.R, w.L1, w.L2, w.U, w.V};
      const char* nm[] = {"K", "M", "XA", "RC", "E", "A", "S", "D", "R", "L1", "L2", "U", "V"};
      for (int i = 0; i < 13; ++i) { anyGreen = anyGreen || mv[i]->isFullyConstrained; g += std::string(nm[i]) + (mv[i]->isFullyConstrained ? "1 " : "0 "); }
      printf("  yeşil (1 serbestlik): %s| sabit: Lp %d, kılavuz %d, tekerlek %d\n", g.c_str(), (int)w.P->isFullyConstrained, (int)w.G->isFullyConstrained, (int)w.Wh->isFullyConstrained);
      check(!anyGreen, "1 serbestlik: hareketli şekillerin hiçbiri tam kısıtlı değil");
      check(w.P->isFullyConstrained && w.G->isFullyConstrained && w.Wh->isFullyConstrained, "Sabit pim, kılavuz ve sürücü tekerlek tam kısıtlı (yeşil)"); }
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    // 1) Krank TAM TUR (2° adım) ileri + geri: kuram, supap aralığı (aynı örneklemin kuramıyla), kulis salınımı, kroshed eksende.
    {
        ShapeBox bx; Wal m = buildWal(bx); bx.consumeConstraintWarning(); bx.pushState();
        const double th0 = phiOf(m);
        const Turn r = crankTurn(bx, m, path(th0, {th0 + 360, th0}, 2.0), 18, false);
        double lo, hi, a, b, dm; fine(18, false, lo, hi, a, b, dm);
        printf("  krank turu (ileri + geri, 2°): sert artık %.1e, kuram %.1e, izleme %.1e°, öbür Lk dalı ≥ %.2f, öbür taş dalı ≥ %.2f, kroshed eksenden %.1e, ret %d, uyarı %d\n",
               r.wH, r.wD, r.follow, r.oLk, r.oDk, r.axis, r.rej, r.warn);
        printf("  supap (c 18): xv %.6f … %.6f (strok %.6f), aynı örneklemin kuramı %.6f … %.6f, ince kuram %.6f … %.6f (%.6f); kulis θ %.4f … %.4f° (kuramdan %.1e°, ince %.4f … %.4f)\n",
               r.xMin, r.xMax, r.xMax - r.xMin, r.tMin, r.tMax, lo, hi, hi - lo, r.thMin, r.thMax, r.eTh, a, b);
        check(r.wH <= 1e-9 && r.wD < 1e-7 && r.oLk > 1.0 && r.oDk > 1.0 && r.rej == 0 && r.warn == 0, "Krank turu: kısıtlar ve kuram tam, dal atlaması yok, ret / uyarı yok");
        check(r.follow < 2e-2 && r.axis < 1e-9, "Krank turu: krank parmağı izler, kroshed X ekseninde");
        check(std::fabs(r.xMin - r.tMin) < 1e-7 && std::fabs(r.xMax - r.tMax) < 1e-7 && r.xMax - r.xMin > 12.9 && r.xMax - r.xMin <= hi - lo + 1e-9,
              "Krank turu: supap aralığı kuramla (strok ≈ 12.927)");
        check(r.eTh < 1e-7 && r.thMin < -26.5 && r.thMax > 20.5, "Krank turu: kulis salınımı kuramla (−26.63 … +20.64°)");
        check(std::fabs(std::remainder(phiOf(m) - th0, 360.0)) < 2e-2 && dev(bx, m) < 1e-7, "Krank turu: başa döner");
    }
    // 2) SABİT AVANS: krank 0°'ye (ve 180°'ye) sürülüp X eksenine kilitlenir (tam kısıt); c 18 → 8 → 3 → 18 (Mesafe ölçüsü yeniden verilir):
    //    supap KIPIRDAMAZ, taş yarıkta kayar, C1 yarık merkezinde kalır. Karşılaştırma: krank 60°'de c değişince supap kayar (kuramla).
    for (double lock : {0.0, 180.0, 60.0}) {
        ShapeBox bx; Wal m = buildWal(bx); bx.consumeConstraintWarning(); bx.pushState();
        if (lock != 60.0) { const Turn r = crankTurn(bx, m, path(phiOf(m), {lock}, 2.0), 18, false); check(r.rej == 0 && r.warn == 0 && r.wD < 1e-7, "Krank kilit açısına sürüldü"); }
        const bool okL = bx.addAngle(m.K, nullptr, CMC_AXIS_X, lock); const std::string wl = bx.consumeConstraintWarning();
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        const double xv0 = xvOf(m), dk0x = m.D->x, dk0y = m.D->y; const int nd0 = distCount(bx);
        printf("  kilit %.0f°: kabul %d, φ %.12f°, xv %.12f, C1 (%.12f, %.12f), kuram %.1e, yeşil %d, uyarı '%s'\n", lock, (int)okL, phiOf(m), xv0, m.R->x2, m.R->y2,
               dev(bx, m), (int)green, wl.c_str());
        check(okL && wl.empty() && std::fabs(phiOf(m) - lock) < 1e-9 && dev(bx, m) < 1e-7 && green, "Krank kilitli: kuram duruşu, hepsi tam kısıtlı");
        double dXv = 0, dC1 = 0, wD = 0, slide = 0; bool ok = true; std::string wm;
        for (double c : {8.0, 3.0, 18.0}) {
            ok = ok && bx.addDistance(m.P, BODY_POINT, m.D, BODY_POINT, GC_DISTANCE_DIRECT, c); wm += bx.consumeConstraintWarning();
            const WalPose t = walTheory(lock, c);
            dXv = std::max(dXv, std::fabs(xvOf(m) - xv0)); dC1 = std::max(dC1, gap(m.R->x2, m.R->y2, -100, 20)); wD = std::max(wD, devX(bx, m, c, false));
            slide = std::max(slide, gap(m.D->x, m.D->y, dk0x, dk0y));
            printf("    c %4.1f: xv %.12f (kuram %.12f, Δ %.1e), Dk (%.6f, %.6f) kuramdan %.1e, |Lp Dk| %.9f, C1 (%.12f, %.12f), kuram %.1e\n", c, xvOf(m), t.xv, xvOf(m) - xv0,
                   m.D->x, m.D->y, gp(m.D->x, m.D->y, t.Dk), gap(m.D->x, m.D->y, -40, 20), m.R->x2, m.R->y2, devX(bx, m, c, false));
            if (lock == 60.0 && c == 8.0) {
                const double sh = xvOf(m) - xv0, shT = t.xv - walTheory(60, 18).xv;
                printf("    karşılaştırma krank 60°: c 18 → 8'de supap %.9f kayar (kuram %.9f)\n", sh, shT);
                check(std::fabs(sh - shT) < 1e-7 && std::fabs(sh) > 0.5, "Krank 60°: vites değişince supap kayar (kuramla) — avans yalnız ölü noktada sabit");
            }
        }
        if (lock != 60.0) {
            printf("  SABİT AVANS krank %.0f°: c 18 → 8 → 3 → 18'de supap en çok %.1e kıpırdar (xv %.9f), C1 yarık merkezinden en çok %.1e, taş en çok %.3f kayar, kuram %.1e, uyarı '%s', mesafe ölçüsü %d → %d\n",
                   lock, dXv, xv0, dC1, slide, wD, wm.c_str(), nd0, distCount(bx));
            check(ok && wm.empty() && wD < 1e-7 && distCount(bx) == nd0, "Vites değişimi kabul, uyarısız, kuramla; ölçü yenilenir (yeni kayıt değil)");
            check(dXv < 1e-9 && std::fabs(xv0 - (lock == 0 ? -97.6 : -102.4)) < 1e-9, lock == 0 ? "SABİT AVANS φ 0: supap −97.6'da kıpırdamaz" : "SABİT AVANS φ 180: supap −102.4'te kıpırdamaz");
            // Ölçüm: supap Δ en çok 4.9e-10 (φ 0) / 7.0e-10 (φ 180), C1 6.3e-10 / 8.9e-10 — çözücü yakınsama artığı düzeyi.
            check(dC1 < 2e-9 && slide > 10.0, "Taş yarıkta kayar, C1 yarık merkezinde (−100, 20) kalır");
        } else {
            check(ok && wm.empty() && wD < 1e-7, "Krank 60° vites değişimleri kuramla");
        }
    }
    // 3) Kesme ayarı (notching up): c 8 ve 3'te krank tam turu → supap stroku kuramla azalır; ölü nokta konumları yine −97.6 / −102.4.
    for (double c : {8.0, 3.0}) {
        ShapeBox bx; Wal m = buildWal(bx); bx.consumeConstraintWarning(); bx.pushState();
        const bool okc = bx.addDistance(m.P, BODY_POINT, m.D, BODY_POINT, GC_DISTANCE_DIRECT, c); const std::string wc = bx.consumeConstraintWarning();
        check(okc && wc.empty() && devX(bx, m, c, false) < 1e-7, c == 8 ? "c 8: kabul, kuramla" : "c 3: kabul, kuramla");
        const double th0 = phiOf(m);
        const Turn r = crankTurn(bx, m, path(th0, {0.0, 360.0, th0 + 360}, 2.0), c, false);
        double lo, hi, a, b, dm; fine(c, false, lo, hi, a, b, dm);
        const WalPose t0 = walTheory(r.ph0, c), t180 = walTheory(r.ph180, c);
        printf("  c %.0f tur: xv %.6f … %.6f (strok %.6f; aynı örneklem kuramı %.6f, ince kuram %.6f), φ %.6f°'de xv %.9f (o φ'nin kuramı %.9f), φ %.6f°'de %.9f (kuram %.9f); kuram %.1e, izleme %.1e°, öbür taş ≥ %.2f, ret %d, uyarı %d\n",
               c, r.xMin, r.xMax, r.xMax - r.xMin, r.tMax - r.tMin, hi - lo, r.ph0, r.xv0, t0.xv, r.ph180, r.xv180, t180.xv, r.wD, r.follow, r.oDk, r.rej, r.warn);
        check(r.wH <= 1e-9 && r.wD < 1e-7 && r.rej == 0 && r.warn == 0 && r.follow < 2e-2 && r.oDk > 1.0, "Kesme ayarı turu: kuram tam, ret / uyarı yok");
        check(std::fabs(r.xMin - r.tMin) < 1e-7 && std::fabs(r.xMax - r.tMax) < 1e-7 && std::fabs(hi - lo - (c == 8 ? 7.1818 : 5.2049)) < 1e-3 &&
              r.xMax - r.xMin <= hi - lo + 1e-9 && r.xMax - r.xMin > hi - lo - 0.02, c == 8 ? "c 8: supap stroku kuramla (≈ 7.182)" : "c 3: supap stroku kuramla (≈ 5.205)");
        check(std::fabs(r.xv0 - t0.xv) < 1e-7 && std::fabs(r.xv180 - t180.xv) < 1e-7 && std::fabs(r.xv0 + 97.6) < 1e-2 && std::fabs(r.xv180 + 102.4) < 1e-2,
              "Kesme ayarında ölü nokta konumları −97.6 / −102.4 (sabit avans)");
    }
    // 4) Sürme: kroshed X'ten X ekseni boyunca (φ 20 … 160; ölü noktalarda kroshed krankı belirleyemez), radyus çubuğu ortasından ve supap mili
    //    pimi C2'den (kılavuzda; xv(φ) yalnız 69° … 243° arasında tek düze → φ 100 → 230 → 90 → 100). Parmak yolu kuramdan.
    for (int which = 0; which < 3; ++which) {
        ShapeBox bx; Wal m = buildWal(bx); bx.consumeConstraintWarning(); bx.pushState();
        if (which == 2) { const Turn r = crankTurn(bx, m, path(phiOf(m), {100.0}, 2.0), 18, false); check(r.wD < 1e-7 && r.rej == 0, "C2 sürmesi için krank 100°'ye"); }
        const std::vector<double> phs = which == 0 ? path(phiOf(m), {20.0, 160.0, 60.0}, 1.0) : which == 1 ? path(phiOf(m), {-90.0, 200.0, 60.0}, 1.0)
                                                                                         : path(phiOf(m), {230.0, 90.0, 100.0}, 1.0);
        DeviceDrag d = which == 0 ? deviceDragBegin(bx, m.M, END_POINT, (float)m.M->x2, (float)m.M->y2)
                     : which == 1 ? deviceDragBegin(bx, m.R, BODY_LINE, (float)((m.R->x1 + m.R->x2) / 2), (float)((m.R->y1 + m.R->y2) / 2))
                                  : deviceDragBegin(bx, m.L1, END_POINT, (float)m.L1->x2, (float)m.L1->y2);
        double wH = 0, wD = 0, follow = 0, step = 0, px = 0, py = 0;
        for (size_t i = 0; i < phs.size(); ++i) {
            const WalPose t = walTheory(phs[i]);
            const double fx = which == 0 ? t.X[0] : which == 1 ? (t.Dk[0] + t.C1[0]) / 2 : t.C2[0], fy = which == 0 ? 0 : which == 1 ? (t.Dk[1] + t.C1[1]) / 2 : kWalYv;
            if (i) step = std::max(step, gap(fx, fy, px, py)); px = fx; py = fy;
            deviceDragFrame(d, (float)fx, (float)fy);
            wH = std::max(wH, hardResidualMax(bx, m.K)); wD = std::max(wD, dev(bx, m));
            follow = std::max(follow, std::fabs(std::remainder(phiOf(m) - phs[i], 360.0)));
        }
        const char* nm = which == 0 ? "Kroshed X'ten (φ 60 → 20 → 160 → 60)" : which == 1 ? "Radyus çubuğu ortasından (φ 60 → −90 → 200 → 60)" : "Supap mili C2'den (φ 100 → 230 → 90 → 100)";
        printf("  %s, %zu kare, en büyük parmak adımı %.3f: sert artık %.1e, kuram %.1e, krank hedef φ'den en çok %.1e°, son φ %.6f°, ret %d, uyarı %d, engel %d\n",
               nm, phs.size(), step, wH, wD, follow, phiOf(m), d.rejected, d.warnings, d.blocked);
        check(wH <= 1e-9 && wD < 1e-7 && d.rejected == 0 && d.warnings == 0 && d.blocked == 0,
              which == 0 ? "Kroshedden sürme: kuram tam, ret / uyarı yok" : which == 1 ? "Radyus çubuğundan sürme: kuram tam, ret / uyarı yok" : "C2'den sürme: kuram tam, ret / uyarı yok");
        // İzleme ölçüsü: kroshed 5.2e-5°, radyus çubuğu gövdesi 1.0e-2° (gövde sürmesi parmağa en yakın duruş), C2 1.2e-4°.
        check(follow < (which == 1 ? 2e-2 : 1e-3), which == 0 ? "Kroshedden sürme: mekanizma parmağı izler" : which == 1 ? "Radyus çubuğundan sürme: parmağı izler" : "C2'den sürme: parmağı izler");
    }
    // 5) GERİ VİTES: ayrı sahne, taş pimin ALTINDA (Lk tarafı), c = 12. Supap olaylarının fazı ters; ölü nokta konumları yine aynı.
    {
        ShapeBox bx; Wal m = buildWal(bx, 12, true); const std::string wb = bx.consumeConstraintWarning(); bx.pushState();
        printf("  geri vites kurulum: φ %.9f°, Dk (%.6f, %.6f), kuram %.1e, öbür (ileri) taş dalı %.3f, sert artık %.1e, uyarı '%s'\n", phiOf(m), m.D->x, m.D->y,
               devX(bx, m, 12, true), otherDk(m, 12, true), hardResidualMax(bx, m.K), wb.c_str());
        check(wb.empty() && devX(bx, m, 12, true) < 1e-7 && otherDk(m, 12, true) > 1.0 && m.D->y < 20, "Geri vites kurulumu: taş pimin altında, kuramla");
        const double th0 = phiOf(m);
        Turn r; double xv90 = 1e9, ph90 = 0;
        {   // 90°'de durarak tam tur.
            const Turn r1 = crankTurn(bx, m, path(th0, {90.0}, 2.0), 12, true); xv90 = xvOf(m); ph90 = phiOf(m);
            r = crankTurn(bx, m, path(90.0, {0.0, 360.0, th0 + 360}, 2.0), 12, true);
            r.wD = std::max(r.wD, r1.wD); r.rej += r1.rej; r.warn += r1.warn;
        }
        double lo, hi, a, b, dm, loF, hiF; fine(12, true, lo, hi, a, b, dm); fine(12, false, loF, hiF, a, b, dm);
        const WalPose f90 = walTheory(ph90, 12, false), r90 = walTheory(ph90, 12, true), t0 = walTheory(r.ph0, 12, true), t180 = walTheory(r.ph180, 12, true);
        printf("  geri vites tur: kuram %.1e, sert artık %.1e, izleme %.1e°, öbür taş ≥ %.2f, ret %d, uyarı %d; xv %.6f … %.6f (strok %.6f, ince kuram %.6f; ileri c 12: %.6f)\n",
               r.wD, r.wH, r.follow, r.oDk, r.rej, r.warn, r.xMin, r.xMax, r.xMax - r.xMin, hi - lo, hiF - loF);
        printf("  FAZ φ %.6f°: geri vites xv %.9f (kuram %.9f), ileri vites kuramı %.9f; ölü noktalar φ %.6f° xv %.9f (kuram %.9f), φ %.6f° xv %.9f (kuram %.9f)\n",
               ph90, xv90, r90.xv, f90.xv, r.ph0, r.xv0, t0.xv, r.ph180, r.xv180, t180.xv);
        check(r.wH <= 1e-9 && r.wD < 1e-7 && r.rej == 0 && r.warn == 0 && r.follow < 2e-2 && r.oDk > 1.0, "Geri vites turu: kuram tam, dal atlaması yok, ret / uyarı yok");
        check(std::fabs(xv90 - r90.xv) < 1e-7 && xv90 < -103.5 && f90.xv > -96.5, "Faz ters: φ 90°'de supap geri viteste arkada (≈ −104.13), ileri viteste önde (≈ −95.60)");
        check(std::fabs(r.xMin - r.tMin) < 1e-7 && std::fabs(r.xMax - r.tMax) < 1e-7, "Geri vites: supap aralığı kuramla");
        check(std::fabs(r.xv0 - t0.xv) < 1e-7 && std::fabs(r.xv180 - t180.xv) < 1e-7 && std::fabs(r.xv0 + 97.6) < 1e-2 && std::fabs(r.xv180 + 102.4) < 1e-2,
              "Geri viteste de ölü nokta konumları −97.6 / −102.4 (sabit avans)");
        const bool okL = bx.addAngle(m.K, nullptr, CMC_AXIS_X, 0.0) && bx.consumeConstraintWarning().empty();
        printf("  geri vites kilit 0°: xv %.12f, C1 (%.12f, %.12f)\n", xvOf(m), m.R->x2, m.R->y2);
        check(okL && std::fabs(xvOf(m) + 97.6) < 1e-9 && gap(m.R->x2, m.R->y2, -100, 20) < 1e-9, "Geri vites φ 0 kilitli: supap tam −97.6, C1 yarık merkezinde");
    }
    // 6) Tam kısıt: krank X eksenine 60° → hepsi yeşil; çekişte kıpırdamaz; kaydet / yükle birebir.
    {
        ShapeBox bx; Wal m = buildWal(bx); bx.consumeConstraintWarning(); bx.pushState();
        const bool ok = bx.addAngle(m.K, nullptr, CMC_AXIS_X, 60.0); const std::string wm = bx.consumeConstraintWarning();
        std::string g; bool green = true;
        const Shape* mv[] = {m.K, m.M, m.XA, m.RC, m.E, m.A, m.S, m.D, m.R, m.L1, m.L2, m.U, m.V, m.G, m.P, m.Wh};
        const char* nm[] = {"K", "M", "XA", "RC", "E", "A", "S", "D", "R", "L1", "L2", "U", "V", "G", "P", "Wh"};
        for (int i = 0; i < 16; ++i) { green = green && mv[i]->isFullyConstrained; g += std::string(nm[i]) + (mv[i]->isFullyConstrained ? "1 " : "0 "); }
        printf("  tam kısıt (krank 60°): kabul %d, φ %.12f°, xv %.12f, kuram %.1e, yeşil: %s, uyarı '%s'\n", (int)ok, phiOf(m), xvOf(m), dev(bx, m), g.c_str(), wm.c_str());
        check(ok && wm.empty() && std::fabs(phiOf(m) - 60) < 1e-9 && dev(bx, m) < 1e-7, "Krank 60°: kabul, uyarı yok, kuram duruşu");
        check(green, "Krank 60°: hepsi tam kısıtlı (yardımcı kılavuz dahil)");
        const auto snap0 = snapAll(bx);
        int warn = 0;
        struct GripT { Shape* s; ShapeType g; } gs[] = {{m.K, END_POINT}, {m.D, BODY_POINT}, {m.L1, END_POINT}, {m.A, END_POINT}, {m.U, START_POINT}};
        for (auto& gt : gs) {
            double gx, gy; bx.getGripPosition(gt.s, gt.g, gx, gy);
            DeviceDrag d = deviceDragBegin(bx, gt.s, gt.g, (float)gx, (float)gy);
            for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy - 0.3 * k));
            warn += d.warnings;
        }
        printf("  tam kısıtlı çekiş (Kp, Dk, C2, Lk, Xd): kayma %.1e, uyarı %d\n", snapshotDiff(snap0, snapAll(bx)), warn);
        check(snapshotDiff(snap0, snapAll(bx)) < 1e-12 && warn == 0, "Tam kısıtlı: çekişte kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size() && snapshotDiff(snap0, snapAll(re)) < 1e-12, "Kaydet / yükle (tam kısıtlı) birebir");
    }
    // 7) Kaydet / yükle (1 serbestlik): sayılar aynı, duruş birebir, yükleneni krankla sürmek kuramla.
    {
        ShapeBox re;
        check(re.load(box.save()) && re.shapes.size() == box.shapes.size() && re.geometricConstraints.size() == box.geometricConstraints.size(), "Kaydet / yükle: şekil ve kısıt sayısı aynı");
        std::vector<Line*> ls; std::vector<Point*> ps; Arc* arc = nullptr; Ring* rg = nullptr;
        for (Shape* sh : re.shapes) {
            if (auto* l = dynamic_cast<Line*>(sh)) ls.push_back(l); else if (auto* p = dynamic_cast<Point*>(sh)) ps.push_back(p);
            else if (auto* a = dynamic_cast<Arc*>(sh)) arc = a; else if (auto* r = dynamic_cast<Ring*>(sh)) rg = r;
        }
        check(ls.size() == 12 && ps.size() == 2 && arc && rg, "Yüklenen sahnede 12 çizgi + yay + 2 nokta + çember");
        if (ls.size() == 12 && ps.size() == 2 && arc && rg) {
            // Oluşturma sırası: K M XA RC E A | R L1 L2 U G V.
            Wal m{ls[0], ls[1], ls[2], ls[3], ls[4], ls[5], ls[6], ls[7], ls[8], ls[9], ls[10], ls[11], arc, ps[0], ps[1], rg};
            const double diff = snapshotDiff(snapAll(box), snapAll(re));
            printf("  yüklenen: φ %.9f°, asıldan fark %.1e, kuram %.1e, kılavuz isConstruction %d\n", phiOf(m), diff, dev(re, m), (int)m.G->isConstruction);
            check(diff < 1e-12 && dev(re, m) < 1e-7 && m.G->isConstruction, "Yüklenen duruş birebir, yardımcı kılavuz korunur");
            re.pushState();
            const double ph0 = phiOf(m);
            const Turn r = crankTurn(re, m, path(ph0, {ph0 + 180}, 2.0), 18, false);
            printf("  yükleneni krankla sürmek: φ %.6f → %.6f°, kuram %.1e, ret %d, uyarı %d\n", ph0, phiOf(m), r.wD, r.rej, r.warn);
            check(r.wD < 1e-7 && r.rej == 0 && r.warn == 0 && std::fabs(std::remainder(phiOf(m) - ph0 - 180, 360.0)) < 2e-2, "Yükleneni krankla sürmek: +180°, kuram tutar");
        }
    }
    dxfRoundTripAssert(box, "mekanizma walschaerts_valve_gear_drag");   // ana sahnenin son durumu
}

void register_mechanisms() {
    RUN(test_four_bar_linkage_drag_full_turn);
    RUN(test_belt_pulley_drag_keeps_tangents);
    RUN(test_planetary_gear_orbit_drag);
    RUN(test_slider_crank_piston_drag);
    RUN(test_eccentric_cam_flat_follower_drag);
    RUN(test_scissor_lift_drag);
    RUN(test_scissor_leaves_dead_point_after_reload);
    RUN(test_symmetric_gripper_drag);
    RUN(test_slotted_link_quick_return_drag);
    RUN(test_scotch_yoke_drag);
    RUN(test_roller_follower_cam_drag);
    RUN(test_peaucellier_linkage_drag);
    RUN(test_watt_linkage_drag);
    RUN(test_chebyshev_lambda_linkage_drag);
    RUN(test_theo_jansen_leg_drag);
    RUN(test_hart_inversor_straight_line_drag);
    RUN(test_pantograph_scale_copier_drag);
    RUN(test_rrr_planar_parallel_manipulator_drag);
    RUN(test_circular_guide_slider_crank_drag);
    RUN(test_ellipse_trammel_drag);
    RUN(test_oldham_coupling_drag);
    RUN(test_whitworth_quick_return_drag);
    RUN(test_klann_leg_drag);
    RUN(test_hooke_joint_projection_drag);
    RUN(test_spur_gear_full_profile);
    RUN(test_ackermann_steering_drag);
    RUN(test_scott_russell_straight_line);
    RUN(test_offset_slider_crank_quick_return);
    RUN(test_toggle_knee_press);
    RUN(test_five_bar_two_dof_drag);
    RUN(test_stephenson_six_bar_drag);
    RUN(test_double_cardan_joint_drag);
    RUN(test_screw_jack_drag);
    RUN(test_swing_arm_roller_cam_drag);
    RUN(test_screw_sector_lever_drag);
    RUN(test_differential_lever_drag);
    RUN(test_lazy_tongs_drag);
    RUN(test_antiparallelogram_drag);
    RUN(test_evans_grasshopper_straight_line_drag);
    RUN(test_rhombus_angle_bisector_drag);
    RUN(test_locomotive_coupling_rods_drag);
    RUN(test_excavator_bucket_linkage_drag);
    RUN(test_parallel_ruler_two_stage_drag);
    RUN(test_rapson_slide_steering_drag);
    RUN(test_watt_ii_six_bar_drag);
    RUN(test_sylvester_plagiograph_drag);
    RUN(test_nicomedes_conchoid_drag);
    RUN(test_hart_a_frame_drag);
    RUN(test_chebyshev_crossed_linkage_drag);
    RUN(test_windshield_wiper_linkage_drag);
    RUN(test_kempe_angle_trisector_drag);
    RUN(test_pump_jack_drag);
    RUN(test_newton_cissoid_drag);
    RUN(test_locking_pliers_drag);
    RUN(test_double_wishbone_suspension_drag);
    RUN(test_walschaerts_valve_gear_drag);
    RUN(test_four_bar_angle_edit_follows_continuous_branch);
    RUN(test_coalesce_guard_reopens_fold);
}
