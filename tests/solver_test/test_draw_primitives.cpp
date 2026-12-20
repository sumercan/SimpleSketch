// test_draw_primitives.cpp — konu dosyası (tools/split_tests.py ile main.cpp'den çıkarıldı, 2026-11-19; testler AYNEN).
// Yeni test: işlevi buraya ekle + register_draw_primitives() içine RUN(test_adi); yaz.
#include "test_common.h"


// Çokgen aracıyla üçgen (2026-11-17, kullanıcı telefonda: kenarından sürüklerken takılma ve atlamalar). Kenar
// gövdesinden çeşitli yollarla; kare başına köşe sıçraması parmak adımıyla karşılaştırılır.
static void test_polygon_triangle_edge_body_drag_smooth() {
    printf("test_polygon_triangle_edge_body_drag_smooth\n");
    struct Path { const char* name; std::function<std::pair<double,double>(int)> f; int n; };
    std::vector<Path> paths = {
        {"aşağı / geri",   [](int k) { double t = k < 30 ? k : 60 - k; return std::make_pair(0.0, -0.5 * t); }, 60},
        {"yana / geri",    [](int k) { double t = k < 30 ? k : 60 - k; return std::make_pair(0.5 * t, 0.0); }, 60},
        {"çapraz / geri",  [](int k) { double t = k < 30 ? k : 60 - k; return std::make_pair(0.4 * t, -0.4 * t); }, 60},
        {"daire (R 8)",    [](int k) { double a = 2 * M_PI * k / 72; return std::make_pair(8 * std::sin(a), 8 * (1 - std::cos(a))); }, 72},
    };
    for (int sides : {3, 4, 6})
    for (const auto& P : paths) {
        ShapeBox box; box.create_polygon(0, 0, 20, sides, 2.0f, 1, 1, 1); box.pushState();
        std::vector<Line*> edges; Ring* circ = nullptr;
        for (Shape* s : box.shapes) { if (auto* l = dynamic_cast<Line*>(s)) edges.push_back(l); else if (auto* r = dynamic_cast<Ring*>(s)) circ = r; }
        Line* e = nullptr;   // en alttaki kenar (y toplamı en küçük)
        for (Line* l : edges) if (!e || (l->y1 + l->y2) < (e->y1 + e->y2)) e = l;
        const double gx = 0.5 * (e->x1 + e->x2), gy = 0.5 * (e->y1 + e->y2), L0 = std::hypot(e->x2 - e->x1, e->y2 - e->y1);
        auto verts = [&]() { std::vector<double> v; for (Line* l : edges) { v.push_back(l->x1); v.push_back(l->y1); } v.push_back(circ->x); v.push_back(circ->y); v.push_back(circ->radius); return v; };
        const auto v0 = verts();
        DeviceDrag d = deviceDragBegin(box, e, BODY_LINE, gx, gy);
        auto prev = v0; double px = gx, py = gy;
        double worstRatio = 0, worstLag = 0, worstShape = 0; int worstK = -1;
        DragSolver::resetStats();
        for (int k = 1; k <= P.n; ++k) {
            auto o = P.f(k); const double fx = gx + o.first, fy = gy + o.second;
            deviceDragFrame(d, fx, fy);
            auto v = verts(); double jump = 0; for (size_t i = 0; i + 1 < v.size() - 1; i += 2) jump = std::max(jump, std::hypot(v[i] - prev[i], v[i+1] - prev[i+1]));
            const double step = std::hypot(fx - px, fy - py);
            const double lag = std::hypot(0.5 * (e->x1 + e->x2) - fx, 0.5 * (e->y1 + e->y2) - fy);   // tutulan nokta (kenar ortası) – parmak
            worstRatio = std::max(worstRatio, jump / std::max(step, 1e-9)); if (jump / std::max(step, 1e-9) >= worstRatio) worstK = k;
            worstLag = std::max(worstLag, lag);
            for (Line* l : edges) worstShape = std::max(worstShape, std::fabs(std::hypot(l->x2 - l->x1, l->y2 - l->y1) - L0));
            worstShape = std::max(worstShape, std::fabs(circ->radius - 20));
            prev = v; px = fx; py = fy;
        }
        double back = 0; { auto v = verts(); for (size_t i = 0; i < v.size(); ++i) back = std::max(back, std::fabs(v[i] - v0[i])); }
        if (P.f(P.n).first != 0 || P.f(P.n).second != 0) back = 0;   // başa dönmeyen yol yok; hepsi başa döner
        const auto& st = DragSolver::stats();
        printf("  %d-gen %-14s: kare/parmak adım oranı en çok %.3f (kare %d), parmak–tutulan nokta en çok %.1e, kenar / R sapması %.1e, başa dönüş %.1e, ret %d, uyarı %d, p1ok %ld p2 %ld, kare ms ort %.3f / en çok %.3f\n",
               sides, P.name, worstRatio, worstK, worstLag, worstShape, back, d.rejected, d.warnings, st.phase1Ok, st.phase2, st.frameMsSum / std::max(1L, st.frames), st.frameMsMax);
        const std::string tag = std::to_string(sides) + "-gen kenarından " + P.name;
        check(worstLag <= 1e-5, tag + ": kenar parmağı birebir izler (geride kalmaz)");
        check(worstRatio <= 1.0 + 1e-5, tag + ": köşeler kare başına parmak adımından fazla sıçramaz");
        check(worstShape <= 1e-6 && back <= 1e-6, tag + ": rijit taşınır (kenar / yarıçap aynı), başa döner");
        check(d.rejected == 0 && d.warnings == 0, tag + ": ret / uyarı yok");
    }
    // Köşeden (uç grip'i) dışa çekiş: köşede iki uç üst üste — kenarın BAŞI (daireye "nokta şekil üzerinde") ve önceki
    // kenarın SONU (yalnız çakışık). Ölçüm (yalnız basılır).
    for (int sides : {3, 6}) for (int which = 0; which < 2; ++which) {
        ShapeBox box; box.create_polygon(0, 0, 20, sides, 2.0f, 1, 1, 1); box.pushState();
        std::vector<Line*> ls; Ring* circ = nullptr;
        for (Shape* s : box.shapes) { if (auto* l = dynamic_cast<Line*>(s)) ls.push_back(l); else if (auto* r = dynamic_cast<Ring*>(s)) circ = r; }
        Line* e = which == 0 ? ls.front() : ls.back();   // ls.back()'in SONU = ls.front()'un BAŞI
        const ShapeType part = which == 0 ? START_POINT : END_POINT;
        double vx, vy; box.getGripPosition(e, part, vx, vy);
        DeviceDrag d = deviceDragBegin(box, e, part, vx, vy);
        for (int k = 1; k <= 20; ++k) deviceDragFrame(d, vx * (1 + 0.5 * k / 20), vy * (1 + 0.5 * k / 20));
        double gx, gy; box.getGripPosition(e, part, gx, gy);
        printf("  %d-gen KÖŞEDEN dışa (×1.5), %s: köşe (%.3f, %.3f) parmak (%.3f, %.3f), R %.4f, merkez (%.3f, %.3f), ret %d, uyarı %d\n",
               sides, which == 0 ? "kenarın BAŞI (dairede)" : "önceki kenarın SONU", gx, gy, vx * 1.5, vy * 1.5, circ->radius, circ->x, circ->y, d.rejected, d.warnings);
    }
    // Gerçek dokunma seçimiyle (findShapeAt, InputHandler gibi): her köşeye dokunulup dışa çekilir.
    for (int sides : {3, 4, 5, 6}) for (int v = 0; v < sides; ++v) {
        ShapeBox box; box.create_polygon(0, 0, 20, sides, 2.0f, 1, 1, 1); box.pushState();
        Ring* circ = nullptr; for (Shape* s : box.shapes) if (auto* r = dynamic_cast<Ring*>(s)) circ = r;
        const double a = 2 * M_PI * v / sides, vx = 20 * std::cos(a), vy = 20 * std::sin(a);
        SelectionResult sel = box.findShapeAt((float)(vx + 0.3), (float)(vy + 0.2), 3.0f);
        Shape* sh = sel.bShape ? sel.bShape->parent : nullptr;
        bool onCircle = false;
        for (const auto& gc : box.geometricConstraints) if (gc.type == GC_POINT_ON_SHAPE && gc.shape == sh && gc.gripA == sel.part) onCircle = true;
        DeviceDrag d = deviceDragBegin(box, sh, sel.part, vx, vy);
        for (int k = 1; k <= 20; ++k) deviceDragFrame(d, vx * (1 + 0.5 * k / 20), vy * (1 + 0.5 * k / 20));
        printf("  %d-gen köşe %d dokunuş: %s, R 20 → %.4f, ret %d\n", sides, v,
               sel.part == START_POINT ? (onCircle ? "kenarın BAŞI (dairede)" : "BAŞ") : sel.part == END_POINT ? "kenarın SONU" : "başka", circ->radius, d.rejected);
        double gx = 0, gy = 0; if (sh) box.getGripPosition(sh, sel.part, gx, gy);
        const std::string tag = std::to_string(sides) + "-gen köşe " + std::to_string(v);
        // 2026-11-17: eskiden yalnız köşe 0 büyüyordu (findShapeAt eşitlikte daireye bağlı BAŞI seçiyordu).
        check(!onCircle && std::hypot(gx - 1.5 * vx, gy - 1.5 * vy) < 1e-5, tag + ": dokunuş şekle bağlı olmayan ucu seçer, köşe parmağı izler");
        check(std::fabs(circ->radius - 20) > 4.0 && d.rejected == 0, tag + ": dışa çekilen köşe çokgeni büyütür, ret yok");
    }
}

// Dikdörtgenin KENARINI gövdeden sürüklemek (2026-11-17, kullanıcı telefonda: sağ kenar sağa çekilince
// dikdörtgen uzuyor, SOLA çekilince kısalmıyor, bütün gövde kayıyor). Ölçüsüz dikdörtgen: serbest ve sol alt köşesi
// orijinde; sağ kenar gövdesinden ±8 yatay, 10 kare (ModeDispatcher karesi: updateFromGrip + parmak + enforceConstraintsStrict).
static void test_rect_edge_body_drag_resizes_both_ways() {
    printf("test_rect_edge_body_drag_resizes_both_ways\n");
    for (int pinned = 0; pinned < 2; ++pinned)
    for (int sgn = -1; sgn <= 1; sgn += 2) {
        ShapeBox box; box.create_rect(0.0, 20.0, 30.0, 0.0, 2.0f, 1, 1, 1);
        Line *top = static_cast<Line*>(realShape(box, 0)), *right = static_cast<Line*>(realShape(box, 1)),
             *bot = static_cast<Line*>(realShape(box, 2)), *left = static_cast<Line*>(realShape(box, 3));
        if (pinned) box.addCoincidentToAxis(CMC_ORIGIN, bot, END_POINT);
        box.consumeConstraintWarning(); box.pushState();
        const double gx = 30, gy = 10;
        box.dragTrackValid = false; box.bodyDragPrevValid = false; box.beginBodyDragGrab(right, BODY_LINE, gx, gy);
        const double offX = right->x1 - gx, offY = right->y1 - gy;
        int rejected = 0, toasts = 0;
        for (int k = 1; k <= 10; ++k) {
            const double wx = gx + sgn * 8.0 * k / 10, wy = gy;
            const double ux = right->x1, uy = right->y1;
            right->updateFromGrip(BODY_LINE, wx, wy, offX, offY);
            box.projectBodyDragOntoPinnedAxis(right, BODY_LINE);
            box.bodyDragFingerX = wx; box.bodyDragFingerY = wy; box.bodyDragFingerValid = true;
            if (!box.enforceConstraintsStrict(right, BODY_LINE)) { rejected++; right->updateFromGrip(BODY_LINE, ux, uy, 0, 0); }
            if (!box.consumeConstraintWarning().empty()) toasts++;
        }
        top = static_cast<Line*>(realShape(box, 0)); right = static_cast<Line*>(realShape(box, 1));
        bot = static_cast<Line*>(realShape(box, 2)); left = static_cast<Line*>(realShape(box, 3));
        const double width = std::fabs(top->x2 - top->x1), height = std::fabs(right->y2 - right->y1);
        printf("  %s, sağ kenar %+.0f: sol x %.6f, sağ x %.6f, genişlik %.6f, yükseklik %.6f, alt y %.6f, ret %d, uyarı %d\n",
               pinned ? "köşe orijinde" : "serbest      ", sgn * 8.0, left->x1, right->x1, width, height, bot->y1, rejected, toasts);
        const std::string tag = std::string(pinned ? "köşe orijinde" : "serbest") + (sgn > 0 ? ", sağa" : ", sola");
        check(std::fabs(right->x1 - (30 + sgn * 8.0)) <= 1e-6, tag + ": sağ kenar parmağı izler");
        check(std::fabs(left->x1) <= 1e-6, tag + ": sol kenar yerinde kalır");
        check(std::fabs(width - (30 + sgn * 8.0)) <= 1e-6 && std::fabs(height - 20) <= 1e-6, tag + ": genişlik değişir, yükseklik aynı");
        check(rejected == 0 && toasts == 0, tag + ": ret / uyarı yok");
    }
}

// ── Dikdörtgen (Faz 2, 2026-08-25) ────────────────────────────────────────────
// Yeni bir primitif tipi DEĞİL: 4 bağımsız Line + köşelerde linkCoincident +
// kenarlarda addHorizontal/addVertical (CONTEXT.md "Faz 2" notu). Sırayla:
// [0]=üst, [1]=sağ, [2]=alt, [3]=sol; her kenarın END_POINT'i bir sonrakinin
// START_POINT'ine çakışık.
static void test_rect_creates_constrained_rectangle() {
    printf("test_rect_creates_constrained_rectangle\n");
    ShapeBox box;
    box.create_rect(0, 0, 100, 50, 2.0f, 1, 1, 1);
    box.pushState();
    check(box.shapes.size() == 4, "Dikdörtgen 4 çizgiden oluşmalı");

    auto* top    = dynamic_cast<Line*>(box.shapes[0]);
    auto* right  = dynamic_cast<Line*>(box.shapes[1]);
    auto* bottom = dynamic_cast<Line*>(box.shapes[2]);
    auto* left   = dynamic_cast<Line*>(box.shapes[3]);
    check(top && right && bottom && left, "4 şekil de Line olmalı");

    check(approx(top->x2, right->x1, 0.001) && approx(top->y2, right->y1, 0.001),
          "üst-sağ köşe tam çakışık");
    check(approx(right->x2, bottom->x1, 0.001) && approx(right->y2, bottom->y1, 0.001),
          "sağ-alt köşe tam çakışık");
    check(approx(bottom->x2, left->x1, 0.001) && approx(bottom->y2, left->y1, 0.001),
          "alt-sol köşe tam çakışık");
    check(approx(left->x2, top->x1, 0.001) && approx(left->y2, top->y1, 0.001),
          "sol-üst köşe tam çakışık");

    check(box.hasGeometricConstraint(top, GC_HORIZONTAL), "üst kenar yatay kısıtlı olmalı");
    check(box.hasGeometricConstraint(bottom, GC_HORIZONTAL), "alt kenar yatay kısıtlı olmalı");
    check(box.hasGeometricConstraint(right, GC_VERTICAL), "sağ kenar dikey kısıtlı olmalı");
    check(box.hasGeometricConstraint(left, GC_VERTICAL), "sol kenar dikey kısıtlı olmalı");

    // Ters sıradaki (sağ-alttan sol-üste) sürükleme de aynı 4'lü yapıyı üretmeli
    ShapeBox box2;
    box2.create_rect(100, 50, 0, 0, 2.0f, 1, 1, 1);
    box2.pushState();
    check(box2.shapes.size() == 4, "Ters sürüklemede de 4 çizgi oluşmalı");
}

// KULLANICI SENARYOSU: dikdörtgenin bir köşesinden tutup sürükle — dikdörtgen
// olma özelliği (yatay/dikey kenarlar + çakışık köşeler) KORUNMALI, karşı köşe
// yerinde kalmalı (gerçek CAD'deki "köşeden yeniden boyutlandırma" davranışı).
static void test_rect_corner_drag_preserves_rectangle() {
    printf("test_rect_corner_drag_preserves_rectangle\n");
    ShapeBox box;
    box.create_rect(0, 0, 100, 50, 2.0f, 1, 1, 1);
    box.pushState();
    auto* top    = dynamic_cast<Line*>(box.shapes[0]);
    auto* right  = dynamic_cast<Line*>(box.shapes[1]);
    auto* bottom = dynamic_cast<Line*>(box.shapes[2]);
    auto* left   = dynamic_cast<Line*>(box.shapes[3]);

    // top->END_POINT = üst-sağ köşe (100,50) → (150,80) sürüklenir
    bool ok = simulateGripDrag(box, top, END_POINT, 150.0f, 80.0f);
    check(ok, "köşe sürüklemesi çelişkisiz çözülmeli");

    check(approx(top->y1, top->y2, 0.5), "üst kenar sürükleme sonrası hâlâ yatay");
    check(approx(bottom->y1, bottom->y2, 0.5), "alt kenar sürükleme sonrası hâlâ yatay");
    check(approx(right->x1, right->x2, 0.5), "sağ kenar sürükleme sonrası hâlâ dikey");
    check(approx(left->x1, left->x2, 0.5), "sol kenar sürükleme sonrası hâlâ dikey");

    check(approx(top->x2, right->x1, 0.5) && approx(top->y2, right->y1, 0.5),
          "üst-sağ köşe sürükleme sonrası hâlâ çakışık");
    check(approx(right->x2, bottom->x1, 0.5) && approx(right->y2, bottom->y1, 0.5),
          "sağ-alt köşe sürükleme sonrası hâlâ çakışık");
    check(approx(bottom->x2, left->x1, 0.5) && approx(bottom->y2, left->y1, 0.5),
          "alt-sol köşe sürükleme sonrası hâlâ çakışık");
    check(approx(left->x2, top->x1, 0.5) && approx(left->y2, top->y1, 0.5),
          "sol-üst köşe sürükleme sonrası hâlâ çakışık");

    check(approx(top->x2, 150.0, 0.5) && approx(top->y2, 80.0, 0.5),
          "sürüklenen köşe hedefe ulaşmalı");
    // Sürüklenen köşenin çaprazdaki (alt-sol) köşesi ANKRAJ sayesinde orijinal
    // konumuna yakın kalmalı (bkz. Tikhonov çapa terimi — az-belirlenmiş sistem)
    check(approx(bottom->x2, 0.0, 3.0) && approx(bottom->y2, 0.0, 3.0),
          "karşı köşe (alt-sol) sürükleme sonrası yaklaşık yerinde kalmalı");
}

// ── Çokgen (Polygon) — Faz 2'nin üçüncü aracı (2026-08-25) ───────────────────
// Rectangle/Polyline'ın "Line + linkCoincident" desenini KAPALI bir döngüye
// genelliyor — H/V YOK (genel yönelim), son kenar İLK kenara da bağlanıyor.
static void test_polygon_creates_closed_constrained_loop() {
    printf("test_polygon_creates_closed_constrained_loop\n");
    ShapeBox box;
    check(box.create_polygon(0, 0, 100, 6, 2.0f, 1, 1, 1), "Düzgün altıgen oluşturulmalı");
    box.pushState();
    check(box.shapes.size() == 7, "Altıgen 6 kenar + 1 yardımcı çevrel daireden oluşmalı");

    for (int i = 0; i < 6; i++) {
        auto* a = dynamic_cast<Line*>(box.shapes[i]);
        auto* b = dynamic_cast<Line*>(box.shapes[(i + 1) % 6]);
        check(a && b, "Tüm şekiller Line olmalı");
        check(approx(a->x2, b->x1, 0.001) && approx(a->y2, b->y1, 0.001),
              "ardışık kenarların köşesi tam çakışık olmalı (son→ilk dahil)");
        double len = std::hypot(a->x2 - a->x1, a->y2 - a->y1);
        check(approx(len, 100.0, 1.0), "düzgün altıgende her kenar yarıçapa eşit uzunlukta olmalı");
    }

    auto* circle = dynamic_cast<Ring*>(box.shapes[6]);
    check(circle != nullptr, "7. şekil çevrel daire (Ring) olmalı");
    check(circle && circle->isConstruction, "Çevrel daire yardımcı (construction) olarak işaretlenmeli");
    check(circle && approx(circle->x, 0.0, 0.001) && approx(circle->y, 0.0, 0.001),
          "Çevrel dairenin merkezi çokgenin merkeziyle aynı olmalı");
    check(circle && approx(circle->radius, 100.0, 0.001),
          "Çevrel dairenin yarıçapı çokgenin yarıçapıyla aynı olmalı");
}

static void test_polygon_rejects_too_few_sides() {
    printf("test_polygon_rejects_too_few_sides\n");
    ShapeBox box;
    check(!box.create_polygon(0, 0, 100, 2, 2.0f, 1, 1, 1), "2 kenarlı çokgen reddedilmeli");
    check(box.hasPendingConstraintWarning(), "Reddedilince uyarı bırakılmalı");
    check(box.shapes.empty(), "Reddedilince hiçbir şekil oluşturulmamalı");
}

static void test_polygon_rejects_tiny_radius() {
    printf("test_polygon_rejects_tiny_radius\n");
    ShapeBox box;
    check(!box.create_polygon(0, 0, 0.1f, 5, 2.0f, 1, 1, 1), "Çok küçük yarıçaplı çokgen reddedilmeli");
    check(box.shapes.empty(), "Reddedilince hiçbir şekil oluşturulmamalı");
}

// KULLANICI SENARYOSU: çokgenin bir köşesinden tutup sürükle — komşu iki kenarın
// UCU peşinden gelmeli (Polyline'daki gibi), VE kritik olarak KAPALI döngü
// (son kenarın ilk kenara bağlantısı) sürüklemeden ETKİLENMEYEN uzak köşelerde
// hâlâ sağlam kalmalı.
static void test_polygon_vertex_drag_preserves_closed_loop() {
    printf("test_polygon_vertex_drag_preserves_closed_loop\n");
    ShapeBox box;
    box.create_polygon(0, 0, 100, 6, 2.0f, 1, 1, 1);
    box.pushState();
    auto* edge0 = dynamic_cast<Line*>(box.shapes[0]);
    auto* edge1 = dynamic_cast<Line*>(box.shapes[1]);
    auto* edge5 = dynamic_cast<Line*>(box.shapes[5]);

    // edge0'ın END_POINT'i = köşe(1) = edge1'in START_POINT'i
    bool ok = simulateGripDrag(box, edge0, END_POINT, 250.0f, 250.0f);
    check(ok, "köşe sürüklemesi çelişkisiz çözülmeli");

    // SÖZLEŞME DEĞİŞTİ (2026-08-30): köşe artık parmağın gittiği yere GİTMEZ.
    // Çokgen düzgün kalmaya kısıtlı (kenarlar eşit + köşeler çevrel dairede),
    // geriye yalnızca 4 serbestlik kalıyor: konum, yarıçap, dönme. Köşeyi çekmek
    // çokgeni BÜYÜTÜP DÖNDÜRÜR, deforme etmez — kullanıcının istediği tam bu
    // ("kenar uzunluklarının eşitliği taşırken bozulmamalı"). Eski test köşenin
    // hedefe ulaşmasını bekliyordu; o beklenti serbestçe deforme olan eski
    // çokgene aitti.
    {
        double mn = 1e18, mx = -1e18;
        for (int i = 0; i < 6; i++) {
            auto* l = dynamic_cast<Line*>(box.shapes[i]);
            double L = std::hypot(l->x2 - l->x1, l->y2 - l->y1);
            mn = std::min(mn, L); mx = std::max(mx, L);
        }
        check(mx - mn < 1.0, "Köşe sürüklendikten sonra kenarlar hâlâ EŞİT olmalı");
        check(mx > 100.0, "Köşeyi dışarı çekmek çokgeni BÜYÜTMELİ (kenar boyu artmalı)");
    }
    check(approx(edge0->x2, edge1->x1, 0.5) && approx(edge0->y2, edge1->y1, 0.5),
          "sürüklenen köşe komşu kenarla hâlâ çakışık olmalı");
    // Döngünün TAM KARŞI tarafındaki kapanış bağlantısı (edge5→edge0'ın START'ı,
    // yani sürüklenenden UZAK bir köşe) bu sürüklemeden dolayı KOPMAMALI.
    check(approx(edge5->x2, edge0->x1, 0.5) && approx(edge5->y2, edge0->y1, 0.5),
          "kapanış bağlantısı (son kenar→ilk kenar) sürüklemeden sonra da sağlam olmalı");
}

// ── Elips — Faz 2'nin son aracı, gerçek yeni bir primitif (2026-08-25) ───────
// Ring'in "merkez+yarıçap" desenini "merkez+iki bağımsız yarı-eksen (rx,ry)" olarak
// genelliyor. Eksen-hizalı (döndürme YOK, v1 kapsamı). Kesişim/Teğet/Paralel/Açı gibi
// "daire" varsayan kısıtlamalara KATILMIYOR — sadece Coincident (merkez üzerinden)
// destekleniyor, çözücünün 4-kanallı (cx,cy,rx,ry) şekiller ailesine katıldı.
static void test_ellipse_creates_correct_geometry() {
    printf("test_ellipse_creates_correct_geometry\n");
    ShapeBox box;
    auto* e = box.create_ellipse(10, 20, 50, 30, 2.0f, 64, 1, 1, 1);
    check(e != nullptr, "Elips oluşturulmalı");
    check(approx(e->cx, 10.0, 0.001) && approx(e->cy, 20.0, 0.001), "Merkez doğru olmalı");
    check(approx(e->rx, 50.0, 0.001) && approx(e->ry, 30.0, 0.001), "Yarı-eksenler doğru olmalı");
    check(box.shapes.size() == 1, "Tek bir şekil (Ellipse) oluşmalı — Ring'in aksine ekstra alt-şekil yok");
    check(approx(e->rxPoint->isSelected ? 1.0 : 0.0, 0.0, 0.001), "Başlangıçta hiçbir grip seçili olmamalı");
}

static void test_ellipse_center_drag_translates_whole_shape() {
    printf("test_ellipse_center_drag_translates_whole_shape\n");
    ShapeBox box;
    auto* e = box.create_ellipse(0, 0, 40, 20, 2.0f, 64, 1, 1, 1);
    e->updateFromGrip(CENTER_POINT_ELLIPSE, 100, 50, 0, 0);
    check(box.enforceConstraintsStrict(e, CENTER_POINT_ELLIPSE), "Merkez sürüklemesi kabul edilmeli");
    check(approx(e->cx, 100.0, 0.5) && approx(e->cy, 50.0, 0.5), "Merkez hedefe gitmeli");
    check(approx(e->rx, 40.0, 0.5) && approx(e->ry, 20.0, 0.5), "Yarı-eksenler DEĞİŞMEMELİ (sadece taşıma)");
}

static void test_ellipse_body_drag_translates_like_center() {
    printf("test_ellipse_body_drag_translates_like_center\n");
    ShapeBox box;
    auto* e = box.create_ellipse(0, 0, 40, 20, 2.0f, 64, 1, 1, 1);
    e->updateFromGrip(BODY_ELLIPSE, 30, 15, 0, 0);
    check(box.enforceConstraintsStrict(e, BODY_ELLIPSE), "Gövde sürüklemesi kabul edilmeli");
    check(approx(e->cx, 30.0, 0.5) && approx(e->cy, 15.0, 0.5),
          "Gövdeden tutmak Line/Arc gibi TÜM şekli ötelemeli (Ring'in 'gövde=yarıçap' istisnası YOK)");
    check(approx(e->rx, 40.0, 0.5) && approx(e->ry, 20.0, 0.5), "Yarı-eksenler ötelemede değişmemeli");
}

static void test_ellipse_rx_ry_grips_independent() {
    printf("test_ellipse_rx_ry_grips_independent\n");
    ShapeBox box;
    auto* e = box.create_ellipse(0, 0, 40, 20, 2.0f, 64, 1, 1, 1);

    e->updateFromGrip(RX_POINT, 70, 999, 0, 0); // Y bileşeni YOK SAYILMALI
    check(box.enforceConstraintsStrict(e, RX_POINT), "RX_POINT sürüklemesi kabul edilmeli");
    check(approx(e->rx, 70.0, 0.5), "rx hedefe gitmeli");
    check(approx(e->ry, 20.0, 0.5), "ry ETKİLENMEMELİ");
    check(approx(e->cx, 0.0, 0.5) && approx(e->cy, 0.0, 0.5), "Merkez ETKİLENMEMELİ");

    e->updateFromGrip(RY_POINT, 999, 55, 0, 0); // X bileşeni YOK SAYILMALI
    check(box.enforceConstraintsStrict(e, RY_POINT), "RY_POINT sürüklemesi kabul edilmeli");
    check(approx(e->ry, 55.0, 0.5), "ry hedefe gitmeli");
    check(approx(e->rx, 70.0, 0.5), "rx (bir önceki adımdan) ETKİLENMEMELİ");
}

// KULLANICI SENARYOSU: elipsin merkezi başka bir şeklin ucuyla çakışık yapılmış —
// o ucu sürükleyince elips de PEŞİNDEN gelmeli (genel coincidence propagasyonu,
// Line/Arc/Ring'de zaten çalışan mekanizmanın Ellipse'e de doğru bağlandığının kanıtı).
static void test_ellipse_center_follows_coincident_line_endpoint() {
    printf("test_ellipse_center_follows_coincident_line_endpoint\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* e = box.create_ellipse(100, 0, 20, 10, 2.0f, 64, 1, 1, 1);
    box.addCoincident(l, END_POINT, e, CENTER_POINT_ELLIPSE);

    l->updateFromGrip(END_POINT, 300, 40, 0, 0);
    check(box.enforceConstraintsStrict(l, END_POINT), "Çizgi ucu sürüklemesi kabul edilmeli");
    check(approx(l->x2, 300.0, 0.5) && approx(l->y2, 40.0, 0.5), "Çizgi ucu hedefe gitmeli");
    check(approx(e->cx, 300.0, 0.5) && approx(e->cy, 40.0, 0.5),
          "Elipsin merkezi çakışık olduğu çizgi ucunu TAKİP etmeli");
    check(approx(e->rx, 20.0, 0.5) && approx(e->ry, 10.0, 0.5), "Yarı-eksenler bu sürüklemeden etkilenmemeli");
}

// KULLANICI SENARYOSU (2026-08-25): elipsin RX_POINT/RY_POINT'ini (tek-eksenli reshape
// grip'i, bilinçli olarak coincidence-katılımsız — Ellipse.h'ye bkz.) bir çizginin ucuyla
// çakışık yapmaya çalışınca — kök neden: addCoincident eskiden SADECE 'a' tarafının
// konumunu doğruluyordu; 'b' tarafı (RX_POINT) hiç doğrulanmadan linkCoincident SESSİZCE
// bir grup oluşturuyordu, residual değerlendirmesi (readGripXY) o üye için (0,0)'a
// düşüyordu — SONRAKİ herhangi bir (ilgisiz) sürüklemede çizginin GERÇEK ucu orijine
// doğru çekiliyordu. addCoincident artık HER İKİ tarafı da doğruluyor, uyumsuzsa TEMİZ
// bir reddedişle (grup oluşmadan) sonuçlanıyor.
static void test_ellipse_rx_point_coincident_rejected_cleanly() {
    printf("test_ellipse_rx_point_coincident_rejected_cleanly\n");
    ShapeBox box;
    auto* l = box.create_line(50, 60, 200, 60, 2.0f, 1, 1, 1);
    auto* e = box.create_ellipse(0, 0, 40, 20, 2.0f, 64, 1, 1, 1);

    box.addCoincident(l, END_POINT, e, RX_POINT); // addCoincident void döner, sonucu geometri/uyarıdan ölçülür
    check(box.hasPendingConstraintWarning(), "Reddedilince uyarı bırakılmalı");
    check(box.coincidentGroups.empty(), "Hiçbir grup OLUŞMAMALI (eski hata: sessizce bir tane oluşuyordu)");
    check(approx(l->x2, 200.0, 0.001) && approx(l->y2, 60.0, 0.001), "Çizgi HİÇ değişmemeli");

    // Asıl regresyon: reddedilen denemeden SONRA bile, çizgiyi sürüklemek artık orijine
    // 'çekilmemeli' (eskiden bozuk grup kalıcı oluyor, SONRAKİ sürüklemede ortaya çıkıyordu).
    l->updateFromGrip(BODY_LINE, 400, 300, 0, 0);
    check(box.enforceConstraintsStrict(l, BODY_LINE), "Sürükleme kabul edilmeli");
    check(approx(l->x1, 400.0, 0.5) && approx(l->y1, 300.0, 0.5), "Çizginin sürüklenen ucu hedefe gitmeli");
    check(approx(l->x2, 550.0, 0.5) && approx(l->y2, 300.0, 0.5),
          "Çizginin DİĞER ucu ORİJİNE ÇEKİLMEMELİ — uzunluğu (150) koruyarak birlikte ötelenmeli");
}

static void test_ellipse_construction_toggle_and_save_load_roundtrip() {
    printf("test_ellipse_construction_toggle_and_save_load_roundtrip\n");
    ShapeBox box;
    auto* e = box.create_ellipse(5, 6, 25, 15, 2.0f, 48, 0.5f, 0.5f, 0.5f);
    e->body->isSelected = true;
    box.toggleConstructionSelected();
    check(e->isConstruction, "Elips de genel Yardımcı Geometri aç/kapa'ya katılmalı");

    std::string data = box.save();
    ShapeBox box2;
    check(box2.load(data), "Yükleme başarılı olmalı");
    check(box2.shapes.size() == 1, "Elips yüklenmeli");
    auto* e2 = dynamic_cast<Ellipse*>(box2.shapes[0]);
    check(e2 != nullptr, "Yüklenen şekil Ellipse olmalı");
    check(e2 && approx(e2->cx, 5.0, 0.001) && approx(e2->cy, 6.0, 0.001), "Merkez korunmalı");
    check(e2 && approx(e2->rx, 25.0, 0.001) && approx(e2->ry, 15.0, 0.001), "Yarı-eksenler korunmalı");
    check(e2 && e2->isConstruction, "isConstruction kayıt/yükleme sonrası KALICI olmalı");
}

// ── Kutu Seçimi (Faz 3, 2026-08-25) ───────────────────────────────────────────
// Dokunma/sürükleme katmanı (ModeDispatcher/InputHandler) native harness'e dahil değil
// (cihazda doğrulanmalı) — ama asıl "içine düşme" mantığı (ShapeRepository::selectInBox)
// GL'siz, doğrudan test edilebilir.
static void test_select_in_box_selects_only_shapes_inside() {
    printf("test_select_in_box_selects_only_shapes_inside\n");
    ShapeBox box;
    auto* inside_l  = box.create_line(10, 10, 40, 40, 2.0f, 1, 1, 1);     // tamamen kutunun içinde
    auto* outside_l = box.create_line(200, 200, 240, 240, 2.0f, 1, 1, 1); // tamamen dışında
    auto* straddle_l = box.create_line(-50, 20, 20, 20, 2.0f, 1, 1, 1);   // BİR ucu içeride
    auto* inside_ring = box.create_ring(20, 20, 5, 2.0f, 32, 1, 1, 1);    // merkezi içeride
    auto* inside_e = box.create_ellipse(30, 30, 8, 4, 2.0f, 32, 1, 1, 1); // merkezi içeride

    box.selectInBox(0, 0, 50, 50);

    check(inside_l->isSelected(), "Tamamen kutunun içindeki çizgi seçilmeli");
    check(!outside_l->isSelected(), "Tamamen dışındaki çizgi seçilMEMELİ");
    check(straddle_l->isSelected(), "Bir ucu içeride olan çizgi de seçilmeli (uç-tabanlı test)");
    check(inside_ring->isSelected(), "Merkezi içeride olan halka seçilmeli");
    check(inside_e->isSelected(), "Merkezi içeride olan elips de seçilmeli");
}

static void test_select_in_box_replaces_previous_selection() {
    printf("test_select_in_box_replaces_previous_selection\n");
    ShapeBox box;
    auto* a = box.create_line(10, 10, 20, 20, 2.0f, 1, 1, 1);
    auto* b = box.create_line(200, 200, 210, 210, 2.0f, 1, 1, 1);
    a->body->isSelected = true; // önceden A seçili

    // Kutu B'yi kapsıyor, A'yı KAPSAMIYOR — çağıran clearAllSelections() ile
    // TEMİZLEMELİ önce (selectInBox'ın kendisi eklemeli/additive, temizlemez).
    box.clearAllSelections();
    box.selectInBox(190, 190, 220, 220);

    check(!a->isSelected(), "Eski seçim (A) TEMİZLENMELİ");
    check(b->isSelected(), "Yeni kutunun içindeki B seçilmeli");
}

// KULLANICI BULDU (2026-08-25): kutu seçiminde gövdeler turuncu oluyordu ama uç
// noktaları OLMUYORDU — selectInBox artık grip noktalarını da (startPoint/endPoint/
// centerPoint/rxPoint/ryPoint) işaretliyor.
static void test_select_in_box_marks_grip_points_too() {
    printf("test_select_in_box_marks_grip_points_too\n");
    ShapeBox box;
    auto* l = box.create_line(10, 10, 40, 40, 2.0f, 1, 1, 1);
    auto* ring = box.create_ring(20, 20, 5, 2.0f, 32, 1, 1, 1);
    box.selectInBox(0, 0, 50, 50);

    check(l->body->isSelected, "Çizginin gövdesi seçili olmalı");
    check(l->startPoint->isSelected, "Çizginin BAŞLANGIÇ noktası da seçili olmalı");
    check(l->endPoint->isSelected, "Çizginin BİTİŞ noktası da seçili olmalı");
    check(ring->centerPoint->isSelected, "Halkanın merkez noktası da seçili olmalı");
}

// KÖK NEDEN REGRESYONU (2026-08-25): toplu taşımanın kendisi (translateSelectedBy)
// dokunma thread'inden DEĞİL, doğru katmandan (bu fonksiyon) çağrıldığında beklendiği
// gibi çalıştığını kilitler — asıl hata dokunma/GL thread ayrımındaydı (native harness
// bunu YAKALAYAMAZ), ama fonksiyonun KENDİSİNİN doğru geometriyi ürettiği burada
// doğrulanabilir.
static void test_translate_selected_by_moves_only_selected_shapes() {
    printf("test_translate_selected_by_moves_only_selected_shapes\n");
    ShapeBox box;
    auto* a = box.create_line(0, 0, 10, 0, 2.0f, 1, 1, 1);
    auto* b = box.create_ring(50, 50, 5, 2.0f, 32, 1, 1, 1);
    auto* c = box.create_line(100, 100, 110, 100, 2.0f, 1, 1, 1); // SEÇİLİ DEĞİL

    a->body->isSelected = true;
    b->body->isSelected = true;

    box.translateSelectedBy(20.0f, -5.0f);

    check(approx(a->x1, 20.0, 0.001) && approx(a->y1, -5.0, 0.001), "A'nın başlangıcı ötelenmeli");
    check(approx(a->x2, 30.0, 0.001) && approx(a->y2, -5.0, 0.001), "A'nın bitişi de AYNI delta kadar ötelenmeli");
    check(approx(b->x, 70.0, 0.001) && approx(b->y, 45.0, 0.001), "Halkanın merkezi ötelenmeli");
    check(approx(b->radius, 5.0, 0.001), "Halkanın yarıçapı DEĞİŞMEMELİ (sadece taşıma)");
    check(approx(c->x1, 100.0, 0.001) && approx(c->y1, 100.0, 0.001), "SEÇİLİ OLMAYAN C hiç etkilenmemeli");
}

// ── ÇOKGEN ARTIK KISITLI BİR BÜTÜN (2026-08-30 kullanıcı isteği) ────────────
// "taşırken dairesiyle birlikte asıl şekil de taşınsın", "kenar uzunluklarının
// eşitliği bozulmasın", "bir kenara uzunluk verince tüm kenarlar aynı uzunluğu alsın".
// create_polygon artık köşeleri çevrel daireye PointOnShape ile bağlıyor ve kenarları
// zincirleme eşit uzunluk yapıyor.

static std::vector<Line*> polyEdges(ShapeBox& box) {
    std::vector<Line*> e;
    for (auto* s : box.shapes) if (auto* l = dynamic_cast<Line*>(s)) e.push_back(l);
    return e;
}
static Ring* polyCircle(ShapeBox& box) {
    for (auto* s : box.shapes) if (auto* r = dynamic_cast<Ring*>(s)) return r;
    return nullptr;
}
static void edgeSpread(std::vector<Line*>& e, double& mn, double& mx) {
    mn = 1e18; mx = -1e18;
    for (auto* l : e) { double L = std::hypot(l->x2-l->x1, l->y2-l->y1);
        mn = std::min(mn, L); mx = std::max(mx, L); }
}
static void polyCentroid(std::vector<Line*>& e, double& cx, double& cy) {
    cx = cy = 0; for (auto* l : e) { cx += l->x1; cy += l->y1; }
    cx /= e.size(); cy /= e.size();
}

static void test_polygon_is_constrained_regular_on_creation() {
    printf("test_polygon_is_constrained_regular_on_creation\n");
    ShapeBox box;
    check(box.create_polygon(0, 0, 50, 6, 2.0f, 1, 1, 1), "Altıgen oluşmalı");
    auto e = polyEdges(box);
    Ring* c = polyCircle(box);
    check(e.size() == 6 && c != nullptr, "6 kenar + çevrel daire");
    check(c->isConstruction, "Çevrel daire yardımcı geometri olmalı");

    int pos = 0, eq = 0;
    for (const auto& gc : box.geometricConstraints) {
        if (gc.type == GC_POINT_ON_SHAPE && gc.shapeB == (Shape*)c) pos++;
        if (gc.type == GC_EQUAL_LENGTH) eq++;
    }
    check(pos == 6, "Her köşe çevrel daireye bağlanmalı (6 PointOnShape)");
    check(eq == 5, "Kenarlar ZİNCİR halinde eşitlenmeli (n-1 = 5), her çift değil");
    check(box.coincidentGroups.size() == 6, "Kapalı döngü: 6 köşe çakışıklığı");
}

// İSTEK 1: daireyi taşımak çokgeni de götürmeli (kare kare sürüklemede).
static void test_polygon_follows_its_circle_when_dragged() {
    printf("test_polygon_follows_its_circle_when_dragged\n");
    ShapeBox box;
    box.create_polygon(0, 0, 50, 6, 2.0f, 1, 1, 1);
    auto e = polyEdges(box);
    Ring* c = polyCircle(box);

    // Parmak kare kare hareket eder — tek sıçrama DEĞİL. (Tek sıçramada da çalışır ama
    // gerçek sürükleme budur ve rijit öteleme kare-kare farkla hesaplanıyor.)
    const int N = 20;
    for (int i = 1; i <= N; i++) {
        c->updateFromGrip(CENTER_POINT_RING, 100.0f * i / N, 60.0f * i / N, 0, 0);
        box.enforceConstraints(c, CENTER_POINT_RING);
    }
    check(approx(c->getCenterX(), 100.0, 0.5) && approx(c->getCenterY(), 60.0, 0.5),
          "Daire parmağın gittiği yere ULAŞMALI (yarı yolda kalmamalı)");
    double cx, cy; polyCentroid(e, cx, cy);
    check(std::hypot(cx - c->getCenterX(), cy - c->getCenterY()) < 1.0,
          "Çokgen daireyle BİRLİKTE gitmeli, geride kalmamalı");
    double mn, mx; edgeSpread(e, mn, mx);
    check(mx - mn < 0.5, "Taşıma sırasında kenarlar eşit kalmalı");
    check(approx(mn, 50.0, 1.0), "Taşıma kenarları KÜÇÜLTMEMELİ (eskiden 50→35.7 oluyordu)");
}

// İSTEK 2: bir köşeyi çekmek düzgünlüğü bozmamalı — çokgen büyür/döner, deforme olmaz.
static void test_polygon_stays_regular_when_vertex_dragged() {
    printf("test_polygon_stays_regular_when_vertex_dragged\n");
    ShapeBox box;
    box.create_polygon(0, 0, 50, 6, 2.0f, 1, 1, 1);
    auto e = polyEdges(box);
    e[0]->updateFromGrip(START_POINT, e[0]->x1 + 25, e[0]->y1 + 15, 0, 0);
    box.enforceConstraints(e[0], START_POINT);

    double mn, mx; edgeSpread(e, mn, mx);
    check(mx - mn < 1.0, "Köşe sürüklendikten sonra kenarlar hâlâ EŞİT (eskiden yayılım 26.8)");
    // Köşeler hâlâ çevrel dairenin üzerinde mi?
    Ring* c = polyCircle(box);
    for (auto* l : e) {
        double d = std::hypot(l->x1 - c->getCenterX(), l->y1 - c->getCenterY());
        check(std::fabs(d - c->radius) < 1.0, "Her köşe çevrel dairenin üzerinde kalmalı");
    }
}

// İSTEK 3: bir kenara uzunluk vermek TÜM kenarları o uzunluğa getirmeli.
static void test_polygon_length_on_one_edge_propagates_to_all() {
    printf("test_polygon_length_on_one_edge_propagates_to_all\n");
    ShapeBox box;
    box.create_polygon(0, 0, 50, 6, 2.0f, 1, 1, 1);
    auto e = polyEdges(box);
    check(box.addLength(e[0], 30.0f), "Kenara uzunluk verilebilmeli");

    double mn, mx; edgeSpread(e, mn, mx);
    check(approx(mn, 30.0, 0.5) && approx(mx, 30.0, 0.5),
          "TÜM kenarlar istenen uzunluğu almalı (eskiden yalnızca biri değişiyordu)");
    check(mx - mn < 0.5, "Kenarlar birbirine eşit kalmalı");
}

// Çevrel dairenin yarıçapını değiştirmek çokgeni düzgünce ölçekler.
static void test_polygon_scales_with_circle_radius() {
    printf("test_polygon_scales_with_circle_radius\n");
    ShapeBox box;
    box.create_polygon(0, 0, 50, 6, 2.0f, 1, 1, 1);
    auto e = polyEdges(box);
    Ring* c = polyCircle(box);
    c->setRadiusKeepingCenter(80.0f);
    box.enforceConstraints(c, BODY_RING);

    double mn, mx; edgeSpread(e, mn, mx);
    check(mx - mn < 0.5, "Ölçekleme sonrası kenarlar eşit kalmalı");
    // Düzgün altıgende kenar = yarıçap
    check(approx(mn, 80.0, 1.0), "Altıgende kenar boyu yarıçapa eşittir → 80 olmalı");
}

// ── GÖVDE SÜRÜKLEMESİNDE ARTIK-ÖTELEME (2026-08-30, çokgen ikinci turu) ─────
// Çözücü şekli parmağın bıraktığı yere götüremediyse kalan fark alt-grafa RİJİT
// uygulanır. Kriter ÖLÇÜMDEN gelir ("çözücü götürebildi mi?"), tip listesinden değil.
// SABİTLEYİCİ KAPISI olmadan bu mekanizma YIKICIDIR — bkz. aşağıdaki üç test.

// ASIL İSTEK: çokgeni KENARINDAN tutup taşımak (daireden taşıma zaten çalışıyordu).
static void test_polygon_can_be_dragged_by_its_edge() {
    printf("test_polygon_can_be_dragged_by_its_edge\n");
    ShapeBox box;
    box.create_polygon(0, 0, 50, 6, 2.0f, 1, 1, 1);
    auto e = polyEdges(box);
    Ring* c = polyCircle(box);
    const float sx = (e[0]->x1 + e[0]->x2) * 0.5f, sy = (e[0]->y1 + e[0]->y2) * 0.5f;

    const int N = 20;
    for (int i = 0; i < N; i++) {
        e[0]->updateFromGrip(BODY_LINE, e[0]->x1 + (100.0f - sx) / N,
                                        e[0]->y1 + (60.0f - sy) / N, 0, 0);
        box.enforceConstraints(e[0], BODY_LINE);
    }
    const float fx = (e[0]->x1 + e[0]->x2) * 0.5f, fy = (e[0]->y1 + e[0]->y2) * 0.5f;
    check(std::hypot(fx - 100.0, fy - 60.0) < 1.0,
          "Kenar ortası parmağın bıraktığı yere ULAŞMALI (eskiden 62.28 birim geride kalıyordu)");
    double mn, mx; edgeSpread(e, mn, mx);
    check(mx - mn < 0.5, "Kenardan taşırken kenarlar eşit kalmalı");
    check(approx(mn, 50.0, 1.0), "Kenardan taşımak kenarları küçültmemeli");
    double cx, cy; polyCentroid(e, cx, cy);
    check(std::hypot(cx - c->getCenterX(), cy - c->getCenterY()) < 1.0,
          "Çevrel daire de birlikte gelmeli");
}

// ═══════════════════════════════════════════════════════════════════════════
// ELİPSİN KISITLAMALARI GÖRÜNMEZDİ (2026-09-01, YENİ ÇİZİM TURUNDA BULUNDU)
//
// Kullanıcı *"yeni bir çizim deneyip hataları arayalım"* dedi; sırada denenmemiş
// primitiflerden ELİPS vardı. Bulgu: elips ÇÖZÜCÜDE üç kısıtlamayı kabul ediyor ve
// gerçekten uyguluyor — GC_DISTANCE_* / GC_FIXED_POINT / GC_SYMMETRIC, hepsi MERKEZ
// grip'i üzerinden (ötekiler elipsi baştan reddediyor: Yatay/Paralel/Teğet/Eş Merkezli/
// Eş Yarıçap/Yarıçap/Uzunluk/Nokta-Şekil-Üzerinde) — AMA çizim/hit-test katmanı elipsi
// tanımıyordu:
//   constraintDimensionSegment → false  ⇒ ölçü çizgisi ve etiketi HİÇ ÇİZİLMİYOR
//   constraintIconAnchor       → false  ⇒ HİÇ DOKUNULAMIYOR (taşı/düzenle/sil yok)
// Yani elipsin merkezine ölçü verilince elips doğru yere gidiyor ama sahnede GÖRÜNMEZ
// ve bir daha ele geçirilemeyen bir kısıtlama kalıyordu.
//
// Kök neden TEK bir fonksiyondu: `gripWorldXY` Line/Arc/Ring/Point biliyordu, Ellipse
// bilmiyordu. Üstelik AYNI if-zinciri `constraintDimensionSegment` içinde DÖRT KEZ
// kopyalanmıştı; düzeltmeyle hepsi `gripWorldXY`ye indirgendi (yeni bir tip artık TEK
// yerde eklenecek).

static void test_ellipse_center_distance_dimension_is_drawable_and_hittable() {
    printf("test_ellipse_center_distance_dimension_is_drawable_and_hittable\n");
    ShapeBox box;
    auto* e = box.create_ellipse(80, 30, 40, 20, 2.0f, 64, 1, 1, 1);
    check(e != nullptr, "Elips oluşmalı");
    if (!e) return;
    check(box.addDistance(e, CENTER_POINT_ELLIPSE, nullptr, NONE, GC_DISTANCE_H, 50.0f, CMC_AXIS_Y),
          "Elipsin merkezine Y eksenine yatay mesafe verilebilmeli");
    box.consumeConstraintWarning();
    check(approx(e->cx, 50.0, 0.05), "Çözücü ölçüyü UYGULAMALI (merkez 80 → 50)");

    const auto& gc = box.geometricConstraints[0];
    float x1, y1, x2, y2;
    check(ConstraintHitTester::constraintDimensionSegment(gc, 1.0f, x1, y1, x2, y2),
          "Ölçü çizgisi ÇİZİLEBİLMELİ (düzeltme öncesi false dönüyordu)");
    float ax, ay;
    check(ConstraintHitTester::constraintIconAnchor(gc, 0, 1.0f, ax, ay),
          "Ölçü HİT-TEST edilebilmeli (düzeltme öncesi false dönüyordu)");
    float ex1, ey1, ex2, ey2;
    check(ConstraintHitTester::constraintDistanceEndpoints(gc, ex1, ey1, ex2, ey2),
          "Yardımcı çizgi uçları çözülebilmeli");
    check(approx(ex1, e->cx, 0.01) && approx(ey1, e->cy, 0.01),
          "Ölçülen nokta elipsin MERKEZİ olmalı");
    check(approx(ex2, 0.0, 0.01) && approx(ey2, e->cy, 0.01),
          "İkinci taraf Y ekseni üzerindeki izdüşüm olmalı");

    // Ölçü sürüklemede de tutmalı (çözücü tarafı zaten çalışıyordu, regresyona karşı).
    DeviceDrag d = deviceDragBegin(box, e, CENTER_POINT_ELLIPSE, e->cx, e->cy);
    for (int k = 1; k <= 20; k++) deviceDragFrame(d, e->cx - 6.0f, e->cy + 2.0f);
    check(approx(e->cx, 50.0, 0.2), "Ölçü sürükleme boyunca korunmalı");
}

// Sabit Nokta ve Simetri de elipsin MERKEZİNİ kabul ediyor — ikisinin de ikonu
// çizilebilmeli, yoksa yine hayalet kısıtlama olurlar.
static void test_ellipse_fixed_point_and_symmetry_icons_are_anchorable() {
    printf("test_ellipse_fixed_point_and_symmetry_icons_are_anchorable\n");
    ShapeBox box;
    auto* e = box.create_ellipse(20, 10, 30, 15, 2.0f, 64, 1, 1, 1);
    auto* r = box.create_ring(-20, 10, 12, 2.0f, 64, 1, 1, 1);
    if (!e || !r) return;

    check(box.addFixedPoint(e, CENTER_POINT_ELLIPSE, 5.0f, 5.0f), "Elips merkezi çivilenebilmeli");
    box.consumeConstraintWarning();
    check(approx(e->cx, 5.0, 0.05) && approx(e->cy, 5.0, 0.05), "Çivi UYGULANMALI");
    float ax, ay;
    check(ConstraintHitTester::constraintIconAnchor(box.geometricConstraints[0], 0, 1.0f, ax, ay),
          "Sabit Nokta ikonu çizilebilmeli");
    check(approx(ax, e->cx, 0.01) && approx(ay, e->cy, 0.01), "İkon elipsin merkezinde olmalı");

    check(box.addSymmetric(e, CENTER_POINT_ELLIPSE, r, CENTER_POINT_RING, nullptr, CMC_AXIS_Y),
          "Elips merkezi ile daire merkezi simetrik yapılabilmeli");
    box.consumeConstraintWarning();
    const auto& sym = box.geometricConstraints[1];
    float sx, sy;
    check(ConstraintHitTester::constraintIconAnchor(sym, 0, 1.0f, sx, sy),
          "Simetrinin BİRİNCİ ikonu (elips tarafı) çizilebilmeli");
    check(approx(sx, e->cx, 0.01) && approx(sy, e->cy, 0.01), "İkon elipsin merkezinde");
    check(ConstraintHitTester::constraintIconAnchor(sym, 1, 1.0f, sx, sy),
          "Simetrinin İKİNCİ ikonu (daire tarafı) çizilebilmeli");
}

// Elipsin kabul ETMEDİĞİ kısıtlamalar sessizce eklenmemeli — sınır kayda geçiyor.
// (Kabul edilseler çözücüde residual'ları OLMAZDI: GC_EQUAL_RADIUS/GC_CONCENTRIC
// `channelCountFor == 3` istiyor, elips 4 kanallı → satır hiç üretilmez, yani
// kısıtlama listede görünür ama HİÇBİR ŞEY yapmazdı.)
static void test_ellipse_rejects_constraints_it_cannot_satisfy() {
    printf("test_ellipse_rejects_constraints_it_cannot_satisfy\n");
    ShapeBox box;
    auto* e = box.create_ellipse(0, 0, 40, 20, 2.0f, 64, 1, 1, 1);
    auto* l = box.create_line(100, 0, 200, 0, 2.0f, 1, 1, 1);
    auto* r = box.create_ring(300, 0, 30, 2.0f, 64, 1, 1, 1);
    if (!e || !l || !r) return;
    check(!box.addHorizontal(e),                 "Elipse Yatay verilememeli");        box.consumeConstraintWarning();
    check(!box.addParallel(e, l),                "Elipse Paralel verilememeli");      box.consumeConstraintWarning();
    check(!box.addTangent(e, l),                 "Elipse Teğet verilememeli");        box.consumeConstraintWarning();
    check(!box.addConcentric(e, r),              "Elipse Eş Merkezli verilememeli");  box.consumeConstraintWarning();
    check(!box.addEqualRadius(e, r),             "Elipse Eş Yarıçap verilememeli");   box.consumeConstraintWarning();
    check(!box.addRadius(e, 10.0f),              "Elipse Yarıçap verilememeli");      box.consumeConstraintWarning();
    check(!box.addLength(e, 10.0f),              "Elipse Uzunluk verilememeli");      box.consumeConstraintWarning();
    check(!box.addPointOnShape(l, START_POINT, e), "Elips ÜZERİNE nokta bağlanamamalı"); box.consumeConstraintWarning();
    check(box.geometricConstraints.empty(), "Reddedilenlerin HİÇBİRİ eklenmemeli");
}

// Elipsin yarı eksenleri ölçülebilir (14. teknik resim, elipsli kapak plakası).
static void test_ellipse_axis_dimensions() {
    printf("test_ellipse_axis_dimensions\n");
    ShapeBox box;
    auto* e = box.create_ellipse(29.5f, 14.6f, 29.7f, 14.8f, 2.0f, 64, 1, 1, 1);
    if (!e) return;
    check(!box.addEllipseAxis(e, RX_POINT, 0.0f), "Sıfır yarı eksen reddedilmeli");
    check(!box.addEllipseAxis(e, START_POINT, 10.0f), "Yalnız RX/RY kabul edilmeli");
    check(box.addEllipseAxis(e, RX_POINT, 20.0f), "Rx verilebilmeli");
    check(std::fabs(e->rx - 20.0f) < 1e-5f, "rx tam 20");
    check(std::fabs(e->ry - 14.8f) < 1e-4f, "Rx ölçüsü ry'ye dokunmamalı");
    check(box.addEllipseAxis(e, RY_POINT, 10.0f), "Ry verilebilmeli");
    check(std::fabs(e->ry - 10.0f) < 1e-5f, "ry tam 10");
    check(std::fabs(e->rx - 20.0f) < 1e-5f, "Ry ölçüsü rx'i bozmamalı");
    check(box.geometricConstraints.size() == 2, "İki ayrı ölçü");
    check(e->rxPoint->hitTest(e->cx + 20.0f, e->cy, 0.01f).bShape != nullptr, "Rx tutamacı yeni yerinde");
    check(box.isEllipseAxisLocked(e, RX_POINT) && box.isEllipseAxisLocked(e, RY_POINT), "İki eksen kilitli");
    check(!e->isFullyConstrained, "Merkez serbestken tam kısıtlı değil");

    check(box.addDistance(e, CENTER_POINT_ELLIPSE, nullptr, NONE, GC_DISTANCE_H, 30.0f, CMC_AXIS_Y), "Merkez x");
    check(box.addDistance(e, CENTER_POINT_ELLIPSE, nullptr, NONE, GC_DISTANCE_V, 15.0f, CMC_AXIS_X), "Merkez y");
    box.consumeConstraintWarning();
    check(e->isFullyConstrained, "Merkez + iki eksen = tam kısıtlı");
    check(std::fabs(e->rx - 20.0f) < 1e-5f && std::fabs(e->ry - 10.0f) < 1e-5f, "Merkez ölçüleri eksenleri bozmamalı");

    // Düzenleme ölçüyü çoğaltmaz, öteki eksene dokunmaz.
    check(box.addEllipseAxis(e, RX_POINT, 25.0f), "Rx düzenlenebilmeli");
    check(box.geometricConstraints.size() == 4, "Düzenleme ölçüyü çoğaltmamalı");
    check(std::fabs(e->rx - 25.0f) < 1e-5f && std::fabs(e->ry - 10.0f) < 1e-5f, "Düzenleme yalnız rx");

    // Ölçü çizgisi merkezden eksen ucuna; öteki yarıya taşınabilir.
    GeometricConstraint* rxDim = nullptr, *ryDim = nullptr;
    for (auto& gc : box.geometricConstraints) {
        if (gc.type == GC_RADIUS && gc.gripA == RX_POINT) rxDim = &gc;
        if (gc.type == GC_RADIUS && gc.gripA == RY_POINT) ryDim = &gc;
    }
    check(rxDim && ryDim, "İki ölçü de bulunmalı");
    if (rxDim && ryDim) {
        float x1, y1, x2, y2;
        check(ConstraintHitTester::constraintDimensionSegment(*rxDim, 1.0f, x1, y1, x2, y2), "Rx çizilebilir");
        check(std::fabs(x2 - 55.0f) < 1e-4f && std::fabs(y2 - 15.0f) < 1e-4f, "Rx çizgisi +x ucunda");
        check(ConstraintHitTester::constraintDimensionSegment(*ryDim, 1.0f, x1, y1, x2, y2), "Ry çizilebilir");
        check(std::fabs(x2 - 30.0f) < 1e-4f && std::fabs(y2 - 25.0f) < 1e-4f, "Ry çizgisi +y ucunda");
        rxDim->labelOffset = 3.14159f; rxDim->labelOffsetCustom = true;
        check(ConstraintHitTester::constraintDimensionSegment(*rxDim, 1.0f, x1, y1, x2, y2), "Taşınmış Rx çizilebilir");
        check(std::fabs(x2 - 5.0f) < 1e-3f, "Etiket taşınınca çizgi -x yarısında");
    }

    auto lines = clSplitLines(box.constraintListText());
    bool sawRx = false, sawRy = false;
    for (const auto& l : lines) { sawRx |= clContains(l, "Yarı Eksen Rx"); sawRy |= clContains(l, "Yarı Eksen Ry"); }
    check(sawRx && sawRy, "Panelde Rx/Ry ayrı adlarla görünmeli");

    // Kaydet / yükle: hangi eksen olduğu kaybolmamalı.
    const std::string saved = box.save();
    ShapeBox loaded;
    check(loaded.load(saved), "Yüklenmeli");
    Ellipse* e2 = nullptr;
    for (auto* s : loaded.shapes) if (auto* c = dynamic_cast<Ellipse*>(s)) e2 = c;
    check(e2 != nullptr, "Elips yüklendi");
    if (e2) {
        check(loaded.isEllipseAxisLocked(e2, RX_POINT) && loaded.isEllipseAxisLocked(e2, RY_POINT), "Eksenler yüklemede korunmalı");
        loaded.recalculateAll();
        check(std::fabs(e2->rx - 25.0f) < 1e-5f && std::fabs(e2->ry - 10.0f) < 1e-5f, "Yüklenen değerler tam");
        check(e2->isFullyConstrained, "Yüklenen elips tam kısıtlı");
    }

    // Ölçekleme iki ekseni de ×k yapar (yerinde profil ölçekleme).
    check(box.scaleProfileInPlace(e, 0.0f, 0.0f, 2.0f), "Yerinde ölçekleme");
    check(std::fabs(e->rx - 50.0f) < 1e-4f && std::fabs(e->ry - 20.0f) < 1e-4f, "Eksenler ×2");
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_RADIUS) check(std::fabs(gc.value - (gc.gripA == RX_POINT ? 50.0f : 20.0f)) < 1e-4f, "Ölçü değerleri ×2");
    box.consumeConstraintWarning();
}

// Elips kısıtlamaları Kısıtlama Listesi panelinde okunur biçimde görünmeli — bu,
// hayalet kısıtlamaya karşı ikinci savunma hattı (ikon çizilemese bile panelden
// bulunup silinebilir).
static void test_ellipse_constraints_appear_in_the_list_panel() {
    printf("test_ellipse_constraints_appear_in_the_list_panel\n");
    ShapeBox box;
    auto* e = box.create_ellipse(80, 30, 40, 20, 2.0f, 64, 1, 1, 1);
    if (!e) return;
    box.addDistance(e, CENTER_POINT_ELLIPSE, nullptr, NONE, GC_DISTANCE_V, 25.0f, CMC_AXIS_X);
    box.consumeConstraintWarning();
    auto lines = clSplitLines(box.constraintListText());
    check(lines.size() == 1, "Tek satır");
    if (lines.empty()) return;
    check(clContains(lines[0], "Dikey Mesafe"), "Tip adı görünmeli");
    check(clContains(lines[0], "Elips 1"), "Şekil adı görünmeli");
    check(clContains(lines[0], "merkez"), "Elipsin MERKEZ grip'i adlandırılmalı");
    check(clContains(lines[0], "X ekseni"), "Referans eksen görünmeli");
    // Panelden silinebilmeli.
    check(box.removeConstraintFromList('G', 0), "Panelden silinebilmeli");
    box.consumeConstraintWarning();
    check(box.geometricConstraints.empty(), "Silinmeli");
}

// Eğriler yakınlaştırınca çokgen görünmesin (2026-12-19): parça sayısı ekrandaki büyüklüğe göre, kirişin eğriden sapması
// <= 0,25 piksel. Dosyaya yazılan `segments` ve şeklin geometrisi değişmez.
static void test_curve_segments_follow_zoom() {
    printf("test_curve_segments_follow_zoom\n");
    float& ppu = BasicShape::pixelsPerUnit();
    const float ppu0 = ppu;
    auto sagPx = [&](double r, double sweep, int n) { return r * ppu * (1.0 - std::cos(std::fabs(sweep) / n / 2.0)); };
    ShapeBox box;
    Ring* ring = box.create_ring(10, 20, 50, 2.0f, 64, 1, 1, 1);
    Ellipse* el = box.create_ellipse(0, 0, 80, 5, 2.0f, 64, 1, 1, 1);
    box.reloadGPU();
    Basic_Arc arc(0, 0, 50, 0, 0, 50, 2.0f, 1, 1, 1);
    arc.setupGPU();
    const std::string before = box.save();
    for (float zoom : {0.01f, 1.0f, 10.0f, 50.0f}) {
        ppu = 5.4f * zoom;
        ring->draw(0); el->draw(0); arc.draw(0);
        const std::string z = "zoom " + std::to_string(zoom);
        check(sagPx(50, 2 * M_PI, ring->body->getGpuSegments()) <= 0.2501, z + ": daire sapması <= 0,25 piksel");
        check(sagPx(80, 2 * M_PI, el->body->getGpuSegments()) <= 0.2501, z + ": elips sapması <= 0,25 piksel");
        check(sagPx(50, arc.getSweepAngle(), arc.getGpuSegments()) <= 0.2501, z + ": yay sapması <= 0,25 piksel");
    }
    const int big = ring->body->getGpuSegments();
    ppu = 5.4f; ring->draw(0);
    check(big > 64 && ring->body->getGpuSegments() < big, "uzaklaştırınca parça sayısı geri iner");
    // Yay: sürüklemede updateGeometry ile verilen geometri, yakınlaştırmadaki yeniden kurulumda bozulmaz.
    arc.updateGeometry(5, 6, 30, 1.0, 2.0);
    ppu = 5.4f * 50; arc.draw(0);
    check(arc.getRadius() == 30 && arc.getStartAngle() == 1.0 && arc.getSweepAngle() == 2.0, "yay geometrisi korunur");
    ppu = 1e30f; ring->draw(0);
    check(ring->body->getGpuSegments() <= 2 * BasicShape::kMaxCurveSegments, "parça sayısı sınırlı");
    check(box.save() == before && ring->segments == 64, "dosya içeriği değişmez");
    ppu = ppu0;
}

void register_draw_primitives() {
    RUN(test_rect_edge_body_drag_resizes_both_ways);
    RUN(test_curve_segments_follow_zoom);
    RUN(test_polygon_triangle_edge_body_drag_smooth);
    RUN(test_rect_creates_constrained_rectangle);
    RUN(test_rect_corner_drag_preserves_rectangle);
    RUN(test_polygon_creates_closed_constrained_loop);
    RUN(test_polygon_rejects_too_few_sides);
    RUN(test_polygon_rejects_tiny_radius);
    RUN(test_polygon_vertex_drag_preserves_closed_loop);
    RUN(test_polygon_is_constrained_regular_on_creation);
    RUN(test_polygon_follows_its_circle_when_dragged);
    RUN(test_polygon_stays_regular_when_vertex_dragged);
    RUN(test_polygon_length_on_one_edge_propagates_to_all);
    RUN(test_polygon_scales_with_circle_radius);
    RUN(test_polygon_can_be_dragged_by_its_edge);
    RUN(test_ellipse_creates_correct_geometry);
    RUN(test_ellipse_center_drag_translates_whole_shape);
    RUN(test_ellipse_body_drag_translates_like_center);
    RUN(test_ellipse_rx_ry_grips_independent);
    RUN(test_ellipse_center_follows_coincident_line_endpoint);
    RUN(test_ellipse_rx_point_coincident_rejected_cleanly);
    RUN(test_ellipse_construction_toggle_and_save_load_roundtrip);
    RUN(test_select_in_box_selects_only_shapes_inside);
    RUN(test_select_in_box_replaces_previous_selection);
    RUN(test_select_in_box_marks_grip_points_too);
    RUN(test_translate_selected_by_moves_only_selected_shapes);
    RUN(test_ellipse_center_distance_dimension_is_drawable_and_hittable);
    RUN(test_ellipse_fixed_point_and_symmetry_icons_are_anchorable);
    RUN(test_ellipse_rejects_constraints_it_cannot_satisfy);
    RUN(test_ellipse_constraints_appear_in_the_list_panel);
    RUN(test_ellipse_axis_dimensions);
}
