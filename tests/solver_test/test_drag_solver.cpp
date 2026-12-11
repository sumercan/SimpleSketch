// test_drag_solver.cpp — konu dosyası (tools/split_tests.py ile main.cpp'den çıkarıldı, 2026-11-19; testler AYNEN).
// Yeni test: işlevi buraya ekle + register_drag_solver() içine RUN(test_adi); yaz.
#include "test_common.h"


// ── Büyük, birbirine bağlı sahne: TÜM kısıtlama tiplerini (eskiler + yeni üçü) BİR
// ARADA kullanıyor — kullanıcının asıl endişesine ("çok sayıda kısıtlamayı birbiriyle
// ilişkili kullanınca sorun çıkar mı") doğrudan yanıt. test_kitchen_sink_everything_
// together'ın (2026-08-25) YENİ üç tiple genişletilmiş hâli — o testin YERİNE değil,
// ONA EK.
static void test_kitchen_sink_with_new_constraint_types() {
    printf("test_kitchen_sink_with_new_constraint_types\n");
    ShapeBox box;

    // L köşesi: H+V+ortak köşe+orijine pinli.
    auto* h = box.create_line(0, 0, 60, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, 0, 0, 60, 2.0f, 1, 1, 1);
    box.linkCoincident(h, START_POINT, v, START_POINT);
    check(box.addHorizontal(h), "Yatay kısıtı");
    check(box.addVertical(v), "Dikey kısıtı");
    box.addCoincidentToAxis(CMC_ORIGIN, h, START_POINT);

    // İki daire: eş yarıçap + eş merkezli (yani tam klon), h'ye teğet.
    auto* c1 = box.create_ring(30, -40, 15, 2.0f, 32, 1, 1, 1);
    auto* c2 = box.create_ring(30, -80, 25, 2.0f, 32, 1, 1, 1);
    check(box.addEqualRadius(c1, c2), "Eş yarıçap kısıtı");
    check(box.addConcentric(c1, c2), "Eş merkezli kısıtı");
    check(box.addTangent(h, c1), "Teğet kısıtı (c1)");

    // Sabit noktalı bağımsız bir nokta, v'nin üzerinde YAŞAYAN ayrı bir nokta değil —
    // v'den bağımsız, kendi başına sabit.
    auto* fixedPt = box.create_point(-40, 20, 1, 1, 1, 3.0f);
    check(box.addFixedPoint(fixedPt, BODY_POINT, -40.0f, 20.0f), "Sabit nokta kısıtı");

    // Paralel bir üçüncü çizgi + eş uzunluk.
    auto* h2 = box.create_line(0, 90, 60, 90, 2.0f, 1, 1, 1);
    check(box.addParallel(h, h2), "Paralel kısıtı");
    check(box.addLength(h, 60.0f), "Uzunluk kısıtı");
    check(box.addEqualLength(h, h2), "Eş uzunluk kısıtı");

    box.pushState();
    int base = (int)box.shapes.size();

    // ── Düzenleme araçlarını üstüne uygula ──
    check(box.arrayAt(fixedPt, 20.0f, 0.0f, 2), "Sabit nokta dizilenebilmeli");
    check(box.rotateAt(c1, 30, -60, 20.0f), "Klon daireler döndürülebilmeli");
    check(box.mirrorAt(h2, nullptr, CMC_AXIS_X), "h2 aynalanabilmeli");

    // ── Sahne hâlâ tutarlı mı? Orijinal kısıtlamalar hâlâ geçerli mi? ──
    check(approx(c1->x, c2->x, 0.5) && approx(c1->y, c2->y, 0.5), "c1/c2 hâlâ çakışık merkezli");
    check(approx(c1->radius, c2->radius, 0.5), "c1/c2 hâlâ eş yarıçapta");
    check(approx(fixedPt->x, -40.0f, 0.05) && approx(fixedPt->y, 20.0f, 0.05), "fixedPt hâlâ hedefte");
    check(approx(h->y1, h->y2), "h hâlâ yatay");
    check(approx(v->x1, v->x2), "v hâlâ dikey");

    // NOT: bu sahne (test_kitchen_sink_everything_together'dan FARKLI olarak) h'yi
    // Tangent+EqualRadius+Concentric zinciriyle (h-c1-c2) TEK bir büyük bağlı bileşene
    // sokuyor — gerçek uygulamada sürükleme HER dokunma-hareketi karesinde YENİDEN
    // çözülür (tek dev bir sıçrama değil, birçok küçük adım); burada da AYNI şekilde
    // birkaç kare simüle ediliyor (TEK solve çağrısı büyük/bağlı sistemlerde tam
    // yakınsamayabilir — sayısal olarak doğrulandı: 1 çağrı sonrası h ~0.7 birim sapma,
    // 6 çağrı sonrası ~0.002 birim — solver bug'ı DEĞİL, LM'nin doğal yakınsama hızı).
    h2->updateFromGrip(END_POINT, 65, 95, 0, 0);
    for (int frame = 0; frame < 6; ++frame)
        check(box.enforceConstraintsStrict(h2, END_POINT), "Sürükleme çelişki vermemeli");
    check(approx(h2->y1, h2->y2, 0.1), "h2 hâlâ yatay (h'ye paralel) kalmalı");
    check(approx(lineLen(h), lineLen(h2), 0.1), "h/h2 hâlâ eş uzunlukta");

    // ── Kaydet/yükle round-trip: TÜM kısıtlama tipleri (yeni üçü dahil) hayatta kalmalı ──
    std::string data = box.save();
    ShapeBox loaded;
    check(loaded.load(data), "Karmaşık sahne (yeni üç tip dahil) yüklenebilmeli");
    check(loaded.geometricConstraints.size() == box.geometricConstraints.size(),
          "geometricConstraints sayısı round-trip'te aynı kalmalı");
    int origNew = 0, loadedNew = 0;
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_EQUAL_RADIUS || gc.type == GC_CONCENTRIC || gc.type == GC_FIXED_POINT) origNew++;
    for (const auto& gc : loaded.geometricConstraints)
        if (gc.type == GC_EQUAL_RADIUS || gc.type == GC_CONCENTRIC || gc.type == GC_FIXED_POINT) loadedNew++;
    // 3 elle kurulan + Döndür kopyasının Eş Yarıçap'ı (2026-11-07: Döndür kopyaları bağlı).
    check(loadedNew == origNew && origNew == 4, "Yeni üç kısıtlama tipi de round-trip'te SAĞLAM çıkmalı");

    // ── Undo zinciri tam başa dönmeli ──
    int guard = 0;
    while ((int)box.shapes.size() > base && guard < 20) { box.undo(); guard++; }
    check((int)box.shapes.size() == base, "Undo zinciri TAM olarak başlangıç şekil sayısına dönmeli");
}

// Az-belirlenmiş sistem / dejenere köşe çözümü regresyonu (Tikhonov çapası).
static void test_underdetermined_does_not_degenerate() {
    printf("test_underdetermined_does_not_degenerate (Tikhonov çapası regresyonu)\n");
    ShapeBox box;
    auto* l1 = box.create_line(-300, -60, 300, -40, 2.0f, 1, 1, 1);
    auto* l2 = box.create_line(-300,  60, 300,  80, 2.0f, 1, 1, 1);
    auto* c1 = box.create_ring(-50, 0, 20, 2.0f, 32, 1, 1, 1);
    auto* c2 = box.create_ring( 50, 0, 20, 2.0f, 32, 1, 1, 1);
    box.addTangent(c1, c2);
    box.addTangent(l1, c1);
    box.addTangent(l2, c1);
    box.addTangent(l1, c2);
    box.addTangent(l2, c2);
    box.addParallel(l1, l2);
    // Her iki dairenin de MANTIKLI (orijinal ~20'ye yakın) bir yarıçapta kalması
    // beklenir — dejenere çözüm bir/iki daireyi neredeyse sıfıra küçültürdü.
    check(c1->radius > 5.0, "c1 yarıçapı makul kalmalı (dejenere köşeye kaymamalı)");
    check(c2->radius > 5.0, "c2 yarıçapı makul kalmalı (dejenere köşeye kaymamalı)");
}

// Büyük TEK bağlı bileşen performans ölçümü — kullanıcının "yüzlerce
// birbiriyle ilişkili şekil" endişesine gerçek sayılarla yanıt.
static void test_large_connected_scene_performance() {
    printf("test_large_connected_scene_performance\n");
    ShapeBox box;
    const int N = 60; // 60 daire, hepsi zincir halinde birbirine VE ortak bir çizgiye teğet
    auto* rail = box.create_line(-5000, 0, 5000, 0, 2.0f, 1, 1, 1);
    std::vector<Ring*> rings;
    for (int i = 0; i < N; ++i) {
        auto* r = box.create_ring(i * 45.0f, 30.0f, 15.0f, 2.0f, 16, 1, 1, 1);
        rings.push_back(r);
        box.addTangent(rail, r);
        if (i > 0) box.addTangent(rings[i-1], r);
    }
    check((int)box.geometricConstraints.size() == 2 * N - 1, "Tüm zincir kısıtlamaları eklendi");

    // Şimdi zincirin bir ucundaki dairenin merkezini sürükleyip TEK bir
    // enforceConstraints çağrısının (gerçek uygulamada her drag karesinde olan)
    // süresini ölç — 60 birbirine bağlı şekil gerçekçi bir "büyük sahne" testi.
    auto* dragged = rings[0];
    dragged->updateFromGrip(CENTER_POINT_RING, 10.0f, 80.0f, 0.0f, 0.0f);
    dragged->setupGPU();

    auto t0 = std::chrono::steady_clock::now();
    box.enforceConstraints(dragged, CENTER_POINT_RING);
    auto t1 = std::chrono::steady_clock::now();
    double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    printf("  60 daire + 1 ray, tek enforceConstraints() çağrısı: %.2f ms\n", ms);
    // ASan altında bütçe geniş: paralel koşuda (run_shards.sh, 8 süreç) 310–470 ms ölçüldü ve sabit
    // 500 ms sınırda kalıp arada bir düşüyordu (2026-11-15). Normal derlemede ~15 ms.
    check(ms < (kSanitizerBuild ? 2500.0 : 500.0), "Tek drag-frame çözümü 500ms altında kalmalı (60fps'te fark edilir donma olmamalı)");

    // Sonuç hâlâ geçerli olmalı: rastgele seçilmiş birkaç halka hâlâ raya teğet
    check(approx(perpDist(rings[10]->x, rings[10]->y, rail), rings[10]->radius, 1.0),
          "Zincir ortasındaki bir halka hâlâ raya teğet");
    check(approx(perpDist(rings[N-1]->x, rings[N-1]->y, rail), rings[N-1]->radius, 1.0),
          "Zincirin son halkası hâlâ raya teğet");
}

// AŞAMA B ölçümü (2026-11-16): test_large_connected_scene_performance strict OLMAYAN enforceConstraints'i ölçüyor —
// sürükleme karesinin gerçek yolu (enforceConstraintsStrict → DragSolver::solveFrame) ölçülmüyordu. Aynı sahne (60 ve 250 daire, hepsi raya ve komşusuna teğet), ORTADAKİ daire
// cihaz yoluyla 20 kare sürüklenir. Geçme şartı gevşek (kare başına ortalama < 200 ms); süreler basılır.
static void test_large_connected_scene_drag_strict_performance() {
    printf("test_large_connected_scene_drag_strict_performance\n");
    for (const int N : {60, 250}) {
        ShapeBox box;
        auto* rail = box.create_line(-20000, 0, 20000, 0, 2.0f, 1, 1, 1);
        std::vector<Ring*> rings;
        for (int i = 0; i < N; ++i) {
            auto* r = box.create_ring(i * 45.0f, 30.0f, 15.0f, 2.0f, 16, 1, 1, 1);
            rings.push_back(r);
            box.addTangent(rail, r);
            if (i > 0) box.addTangent(rings[i-1], r);
        }
        box.consumeConstraintWarning();
        Ring* dragged = rings[N / 2];
        const double x0 = dragged->getCenterX(), y0 = dragged->getCenterY();
        DeviceDrag d = deviceDragBegin(box, dragged, CENTER_POINT_RING, (float)x0, (float)y0);
        const int frames = 20;
        double sumMs = 0, maxMs = 0;
        for (int k = 1; k <= frames; ++k) {
            const auto t0 = std::chrono::steady_clock::now();
            deviceDragFrame(d, (float)(x0 + 0.3 * k), (float)(y0 + 0.4 * k));
            const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            sumMs += ms; maxMs = std::max(maxMs, ms);
        }
        double worstTan = 0;   // raya teğetlik sapması (|merkez–ray| − r)
        for (Ring* r : rings) worstTan = std::max(worstTan, std::fabs(perpDist(r->x, r->y, rail) - r->radius));
        for (int i = 1; i < N; ++i) {
            const double dc = std::hypot(rings[i]->x - rings[i-1]->x, rings[i]->y - rings[i-1]->y);
            worstTan = std::max(worstTan, std::fabs(dc - (rings[i]->radius + rings[i-1]->radius)));
        }
        printf("  iki katmanlı, %d daire, ortadaki daire %d kare: kare başına ort %.2f ms, en büyük %.2f ms, ret %d, teğetlik sapması %.1e, merkez (%.3f, %.3f)\n",
               N, frames, sumMs / frames, maxMs, d.rejected,
               worstTan, dragged->getCenterX(), dragged->getCenterY());
        check(sumMs / frames < (kSanitizerBuild ? 1500.0 : 200.0), "Sürükleme karesi (strict yol) kare başına ortalama 200 ms altında");
        check(worstTan < 1e-3, "Sürüklemeden sonra zincir hâlâ teğet");
    }
}

// Renk-tabanlı seyrek Jacobian'ın (2026-08-27) TEMEL DOĞRULUK DEĞİŞMEZİ: aynı renkteki
// hiçbir iki bilinmeyen AYNI residual satırını (rowDeps) paylaşmamalı — paylaşırsa
// eşzamanlı pertürbasyon o satırın değişimini İKİ bilinmeyene de yanlışlıkla atfeder
// (sessizce YANLIŞ bir Jacobian üretir). Bu, `buildJacobianColoring`'in kendisini
// (evalResiduals'ın GERÇEK residual formüllerinden BAĞIMSIZ olarak) doğrudan test eder.
static void checkColoringInvariant(ShapeBox& box, Shape* anchor, const std::string& label) {
    ConstraintSystem sys;
    ConstraintSolver::buildUnknownVector(&box, anchor, nullptr, false, NONE, sys);
    if (sys.x.empty()) return;
    std::vector<double> F0;
    std::vector<std::vector<Shape*>> rowDeps;
    ConstraintSolver::evalResiduals(&box, sys, sys.x, F0, &rowDeps);

    std::vector<int> colorOf;
    int numColors;
    std::vector<Shape*> shapeOfUnknown;
    ConstraintSolver::buildJacobianColoring(sys, rowDeps, colorOf, numColors, shapeOfUnknown);

    std::map<Shape*, std::vector<size_t>> unknownsOfShape;
    for (size_t j = 0; j < shapeOfUnknown.size(); ++j) unknownsOfShape[shapeOfUnknown[j]].push_back(j);

    bool violated = false;
    for (const auto& deps : rowDeps) {
        std::vector<size_t> rowUnknowns;
        for (Shape* s : deps) {
            auto it = unknownsOfShape.find(s);
            if (it != unknownsOfShape.end())
                rowUnknowns.insert(rowUnknowns.end(), it->second.begin(), it->second.end());
        }
        for (size_t i = 0; i < rowUnknowns.size() && !violated; ++i)
            for (size_t k = i + 1; k < rowUnknowns.size(); ++k)
                if (colorOf[rowUnknowns[i]] == colorOf[rowUnknowns[k]]) { violated = true; break; }
    }
    check(!violated, (label + ": aynı renkteki iki bilinmeyen ortak bir satırı paylaşmamalı").c_str());
    check(numColors >= 1 && numColors <= (int)sys.x.size(),
          (label + ": renk sayısı makul bir aralıkta olmalı (1..n)").c_str());
}

static void test_jacobian_coloring_invariant_holds_on_complex_scenes() {
    printf("test_jacobian_coloring_invariant_holds_on_complex_scenes\n");
    {
        // Teğet zinciri: ardışık dairelerin VE ortak raya teğetliğin iç içe geçtiği
        // yoğun bir çakışma grafiği.
        ShapeBox box;
        auto* rail = box.create_line(-500, 0, 500, 0, 2.0f, 1, 1, 1);
        std::vector<Ring*> rings;
        for (int i = 0; i < 12; ++i) {
            auto* r = box.create_ring(i * 45.0f, 30.0f, 15.0f, 2.0f, 16, 1, 1, 1);
            rings.push_back(r);
            box.addTangent(rail, r);
            if (i > 0) box.addTangent(rings[i-1], r);
        }
        checkColoringInvariant(box, rings[0], "teğet zinciri");
    }
    {
        // Kitchen-sink: H/V/Paralel/Teğet/eksen-pini/nokta-şekil-üzerinde bir arada —
        // GC_ANGLE'ın {gc.shape,gc.shapeB} bağımlılığı dahil karışık bir kısıtlama seti.
        ShapeBox box;
        auto* h = box.create_line(0, 0, 60, 0, 2.0f, 1, 1, 1);
        auto* v = box.create_line(0, 0, 0, 60, 2.0f, 1, 1, 1);
        box.linkCoincident(h, START_POINT, v, START_POINT);
        box.addHorizontal(h);
        box.addVertical(v);
        box.addLength(h, 60.0f);
        auto* h2 = box.create_line(0, 30, 60, 30, 2.0f, 1, 1, 1);
        box.addParallel(h, h2);
        auto* rg = box.create_ring(30, -30, 10, 2.0f, 32, 1, 1, 1);
        box.addTangent(h, rg);
        auto* pinned = box.create_point(80, 0, 1, 1, 1, 3.0f);
        box.addCoincidentToAxis(CMC_AXIS_X, pinned, BODY_POINT);
        checkColoringInvariant(box, h, "kitchen-sink");
    }
}

// KÖK SENARYO: bir çizginin ucu başka bir çizginin ucuna sıradan (pinsiz) çakışık.
// BODY_LINE (gövdeden tüm şekli öteleme) sürüklemesi artık ENGELLENMEMELİ — çözücü
// çakışık ortağı doğru şekilde peşinden sürüklemeli.
static void test_body_drag_propagates_through_plain_coincidence() {
    printf("test_body_drag_propagates_through_plain_coincidence\n");
    ShapeBox box;
    auto* la = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* lb = box.create_line(100, 0, 200, 0, 2.0f, 1, 1, 1);
    box.addCoincident(la, END_POINT, lb, START_POINT);

    la->updateFromGrip(BODY_LINE, 50, 50, 0, 0);
    box.enforceConstraints(la, BODY_LINE);

    check(approx(la->x2, lb->x1, 0.1) && approx(la->y2, lb->y1, 0.1),
          "la gövdeden sürüklenince lb.start la.end'i takip etmeli (çakışıklık korunmalı)");
    check(approx(la->x1, 50.0, 0.1) && approx(la->y1, 50.0, 0.1),
          "la'nın kendisi doğru konuma taşınmalı");
}

// Tek yönlülüğün kanıtı: tercih yalnızca KISALMAYA direnir. Meşru UZAMA (uzatılmış bir
// ucun taşınan sınırı takip etmesi) engellenmemeli ve diğer ucu peşinden SÜRÜKLEMEMELİ.
static void test_shrink_preference_does_not_block_legitimate_growth() {
    printf("test_shrink_preference_does_not_block_legitimate_growth\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    auto* boundary = box.create_line(120, -50, 120, 50, 2.0f, 1, 1, 1);
    box.extendAt(l, 50, 0);
    boundary->updateFromGrip(BODY_LINE, 200, 0, 0, 0);
    box.enforceConstraints(boundary, BODY_LINE);
    check(approx(l->x2, 200.0, 1.0), "Uzatılan uç sınırı TAKİP etmeli (uzama serbest)");
    check(approx(l->x1, 0.0, 0.5) && approx(l->y1, 0.0, 0.5),
          "Uzama, diğer ucu peşinden SÜRÜKLEMEMELİ (tercihin uç-bağımsız olmasının kanıtı)");
}

// (2) Tek LM geçişinde yakınsamayan ama MEŞRU bir istek reddedilmemeli.
static void test_feasible_constraint_not_rejected_for_slow_convergence() {
    printf("test_feasible_constraint_not_rejected_for_slow_convergence\n");
    ShapeBox box; BracketFixture f; buildBracket(box, f);
    box.addFixedPoint(f.base, START_POINT, 0.0f, 0.0f);
    auto* rib2 = box.create_line(30, 2, 4, 40, 2.0f, 1, 1, 1);
    box.addPointOnShape(rib2, START_POINT, f.base);
    box.addPointOnShape(rib2, END_POINT,   f.wall);
    box.addDistance(rib2, START_POINT, f.base, START_POINT, GC_DISTANCE_H, 40.0f);
    box.consumeConstraintWarning();

    // rib 30°'de sabit; rib2 x=40'tan çıkıyor → paralel olması için duvara y=23.1'de
    // varması gerek (duvar 90 uzunlukta, yani MÜMKÜN). İlk geçiş residual'ı 4.795.
    check(box.addParallel(f.rib, rib2),
          "MEŞRU paralellik reddedilmemeli (tek geçiş yakınsamıyor diye reddediliyordu)");
    check(!box.hasPendingConstraintWarning(), "Meşru istek uyarı üretmemeli");
    check(approx(undirectedAngle(f.rib, rib2), 0.0, 0.05), "İki kaburga GERÇEKTEN paralel olmalı");
    check(approx(rib2->y2, 23.1, 0.5), "İkinci kaburga duvara beklenen yükseklikte varmalı");

    // Paralellik simetrik: AYNI sahnede ters seçim sırası da kabul edilmeli. (Eskiden
    // burada "ters sırada GERÇEK çelişki" bekleniyordu; oysa yukarıda aynı kısıt kümesi
    // çözülüyor — reddedilen şey ilk seçilen çizginin DONDURULMASIYDI, 2026-11-03.)
    ShapeBox box2; BracketFixture g; buildBracket(box2, g);
    box2.addFixedPoint(g.base, START_POINT, 0.0f, 0.0f);
    auto* r2 = box2.create_line(30, 2, 4, 40, 2.0f, 1, 1, 1);
    box2.addPointOnShape(r2, START_POINT, g.base);
    box2.addPointOnShape(r2, END_POINT,   g.wall);
    box2.addDistance(r2, START_POINT, g.base, START_POINT, GC_DISTANCE_H, 40.0f);
    box2.consumeConstraintWarning();
    check(box2.addParallel(r2, g.rib), "Paralellik seçim sırasından bağımsız kabul edilmeli");
    check(approx(r2->y2, 23.1, 0.5), "Ters sırada da kaburga aynı yüksekliğe varmalı");
    check(approx(undirectedAngle(g.rib, g.base), 30.0, 0.05), "Ters sırada da rib 30°'de kalmalı");

    // GERÇEK çelişki hâlâ reddedilmeli (iki sırada da): x=40'tan çıkıp x=0'daki duvara
    // değen bir kaburga duvara (dikeye) paralel olamaz.
    ShapeBox box3; BracketFixture h; buildBracket(box3, h);
    box3.addFixedPoint(h.base, START_POINT, 0.0f, 0.0f);
    auto* r3 = box3.create_line(30, 2, 4, 40, 2.0f, 1, 1, 1);
    box3.addPointOnShape(r3, START_POINT, h.base);
    box3.addPointOnShape(r3, END_POINT,   h.wall);
    box3.addDistance(r3, START_POINT, h.base, START_POINT, GC_DISTANCE_H, 40.0f);
    box3.consumeConstraintWarning();
    const float r3x1 = r3->x1, r3y2 = r3->y2;
    check(!box3.addParallel(r3, h.wall),
          "Çok geçişli çözüm GERÇEK çelişkileri kabul etmeye BAŞLAMAMALI");
    check(!box3.addParallel(h.wall, r3), "Gerçek çelişki ters sırada da reddedilmeli");
    check(approx(r3->x1, r3x1, 1e-3) && approx(r3->y2, r3y2, 1e-3),
          "Reddedilen istek geometriye dokunmamalı");
}

// KULLANICI BİLDİRİMİ (2026-08-29): "çizginin diğer çizginin üzerine bağlandığı
// noktadan tutup sürüklemeye çalıştığımda yatay olmayan çizgi SONSUZA DOĞRU YATAY
// oluyor."
//
// Bu test 2026-08-28'de (6. tur) TAM TERSİNİ iddia ediyordu ("yönü serbest bir çizgide
// uzak uç yerinde kalmalı, rijit kaydırma uygulanmamalı"). O iddia bir kullanıcı
// bildirimine değil, benim varsayımıma dayanıyordu ve kullanıcı onu YANLIŞLADI:
// uzak uç çakılı kalınca çizgi onun etrafında dönüyor, bağlı uç 100 birim kaydırılınca
// açı −35.5° → −20.5°, boy 135 → 224 oluyor ve sürükledikçe yataya asimptotik
// yaklaşıyordu. Kullanıcının tuttuğu şey bir EKLEM; tek serbestliği "ray boyunca
// kaymak" ve o jestin doğal okuması KAYDIRMAKTIR.
static void test_dragging_attached_joint_slides_shape_rigidly() {
    printf("test_dragging_attached_joint_slides_shape_rigidly\n");
    ShapeBox box;
    auto* base = box.create_line(0, 0, 300, 0, 2.0f, 1, 1, 1);
    box.addHorizontal(base);
    auto* free = box.create_line(50, 0, 80, 40, 2.0f, 1, 1, 1);   // hiçbir YÖN kısıtı YOK
    box.addPointOnShape(free, START_POINT, base);
    box.consumeConstraintWarning();
    double ang0 = std::atan2(free->y2 - free->y1, free->x2 - free->x1) * 180.0 / M_PI;
    double len0 = lineLen(free);
    float startX = free->x1, farDX = free->x2 - free->x1, farDY = free->y2 - free->y1;

    DeviceDrag d = deviceDragBegin(box, free, START_POINT, free->x1, free->y1);
    for (int k = 1; k <= 14; k++)
        deviceDragFrame(d, startX + k * 5.0f, ((k % 2 == 0) ? 0.4f : -0.3f));

    check(approx(free->x1, startX + 70.0, 1.0), "Sürüklenen eklem parmağa gitmeli");
    double ang1 = std::atan2(free->y2 - free->y1, free->x2 - free->x1) * 180.0 / M_PI;
    check(approx(ang1, ang0, 0.5),
          "Çizginin AÇISI korunmalı (yataya doğru yatıyordu: −35.5° → −20.5°)");
    check(approx(lineLen(free), len0, 1.0),
          "Çizginin BOYU korunmalı (135 → 224 uzuyordu)");
    check(approx(free->x2 - free->x1, farDX, 0.5) && approx(free->y2 - free->y1, farDY, 0.5),
          "Şekil RİJİT kaymalı — uzak uç da eklemle birlikte gitmeli");
}

// Kullanıcı bildirimi (2026-08-28, üçüncü tur): "Yatay olarak kısıtladığım çizgi
// üzerine iki çizginin de BİTİŞ noktalarını 'nokta şekil üzerinde' kısıtı ile bağladım.
// Bağladığım çizgilerden birisinin bağlı noktasını hareket ettirdiğimde DİĞER çizgi de
// absürd bir şekilde hareket ediyor. GÖVDEDEN tutup hareket ettirdiğimde de aynı."
//
// KÖK NEDEN: GÖVDE sürüklemesinde şeklin TÜM kanalları parmakta donar, dolayısıyla
// PointOnShape ile bağlı uç hedef şeklin ÜZERİNDEN ÇIKAR ve birinci faz çelişir. Her
// karede ikinci faza (serbest çözüm) düşülünce hedef çizgi ve ONA bağlı ÖTEKİ şekiller
// de oynar. Ölçüldü: öteki çizgi 1.87 birim, yatay çizgi 0.33 birim kayıyordu.
// Çare, grip yolundakiyle aynı fikir — bağlı ucu hedefin üzerine izdüşür, farkı ŞEKLİN
// TAMAMINA uygula (şekil parmağı takip ederken bağlı ucu hedefin üzerinde KAYAR).
static void test_dragging_one_attached_line_does_not_move_the_other() {
    printf("test_dragging_one_attached_line_does_not_move_the_other\n");
    for (int withAngle = 0; withAngle <= 1; withAngle++) {
        for (int dragBody = 0; dragBody <= 1; dragBody++) {
            ShapeBox box;
            auto* h  = box.create_line(0, 0, 200, 3, 2.0f, 1, 1, 1);
            box.addHorizontal(h);
            // İKİSİNİN de BİTİŞ noktası yatay çizgiye bağlı (kullanıcının kurulumu)
            auto* a1 = box.create_line( 40, 60,  60, 2, 2.0f, 1, 1, 1);
            auto* a2 = box.create_line(140, 60, 160, 2, 2.0f, 1, 1, 1);
            box.addPointOnShape(a1, END_POINT, h);
            box.addPointOnShape(a2, END_POINT, h);
            if (withAngle) { box.addAngle(h, a1, CMC_GRIP, 60.0f); box.addParallel(a1, a2); }
            box.addCoincidentToAxis(CMC_ORIGIN, h, START_POINT);
            box.consumeConstraintWarning();

            float o1x = a2->x1, o1y = a2->y1, o2x = a2->x2, o2y = a2->y2;
            float hy = h->y1;
            ShapeType part = dragBody ? BODY_LINE : END_POINT;
            double gx, gy;
            if (box.getGripPosition(a1, part, gx, gy)) {
                box.dragTrackShape = a1; box.dragTrackPart = part;
                box.dragTrackX = gx; box.dragTrackY = gy; box.dragTrackValid = true;
            }
            double sx = dragBody ? a1->x1 : a1->x2, sy = dragBody ? a1->y1 : a1->y2;
            for (int k = 1; k <= 6; k++) {
                float noise = (k % 2 == 0) ? 0.5f : -0.35f;   // parmak tam üzerinde DEĞİL
                a1->updateFromGrip(part, (float)(sx + k * 5.0), (float)(sy + noise), 0, 0);
                check(box.enforceConstraintsStrict(a1, part), "Sürükleme çelişki vermemeli");
                check(!box.hasPendingConstraintWarning(), "Sürükleme sırasında uyarı çıkmamalı");
                box.consumeConstraintWarning();
            }
            double a2Moved = std::fmax(std::hypot(a2->x1 - o1x, a2->y1 - o1y),
                                       std::hypot(a2->x2 - o2x, a2->y2 - o2y));
            check(a2Moved < 0.05,
                  "SÜRÜKLENMEYEN öteki çizgi KIPIRDAMAMALI (1.87 birim kayıyordu)");
            check(approx(h->y1, hy, 0.05), "Hedef (yatay) çizgi de kıpırdamamalı");
        }
    }
}


// KULLANICI BİLDİRİMİ (2026-08-28, ÜÇ tur boyunca düzeltilemeyen): "bağladığım
// çizgilerden birisinin bağlı noktasını hareket ettirdiğimde DİĞER çizgi de absürd
// bir şekilde hareket ediyor." Önceki turlar BAĞLI ucu ve GÖVDEYİ sürükleyip
// "0.000 birim" ölçtüğü için belirti ÜRETİLEMEDİ — kullanıcı SERBEST ucu
// sürüklüyordu.
//
// KÖK NEDEN: çapa ("yerinde kal") terimi bilinmeyenin KENDİ sertliğine oranlı.
// Yatay taban yalnızca "sonsuz doğru" belirleyen kısıtlamalarla tutulduğu için
// düşey konumu neredeyse SERBEST; çapa orada sıfıra iniyor ve en-küçük-kareler
// istenen hareketi DOKUNULMAYAN şekillere yayıyordu.
// ÖLÇÜLDÜ: a1'in serbest ucu 12 karede +60 birim çekilince taban 17.4 birim
// aşağı iniyor, öteki çizgi onunla birlikte 19.1 birim kayıyordu.
// DÜZELTME: sürüklemede, parmağın altındaki şekil DIŞINDAKİ şekillerin çapası
// kIdleAnchorMultiplier ile takviye ediliyor (sürüklenen GRIP'e ÇAKIŞIK olanlar
// hariç — onlar parmağı birebir takip etmek zorunda).
//
// İKİNCİ TUR (2026-11-04): o kalibrasyon, Paralel'in a2'yi YARIYA indirdiği hatalı
// geometride (a2 ≈ 33 birim) yapılmıştı. a2 gerçek boyundayken (≈ 64) taban 12 karede
// HÂLÂ 1.9 birim iniyordu, yatayı 0.07 bozuluyordu ve uç parmaktan 0.4 geride kalıyordu.
// Üç ayrı kök neden ölçüldü (ayrıntı: CONTEXT.md "Sürüklemede boştaki tabanın sarkması"):
//  (1) a1'in "kısalmasın" ve (2) Açı'nın "boyu koru" tercihleri, parmağın bu karede
//      ZATEN gerdiği boyu savunuyor ve bunu tabana bağlı ucu (dolayısıyla tabanı)
//      aşağı iterek yapıyordu — sürüklenen grip donukken artık eklenmiyorlar;
//  (3) kayan ucun KENDİ çapası boştaki tabanın 40× çapasıyla yarışıyordu —
//      kDraggedAnchorMultiplier. Sonuç: 0.002 birim.
static void test_dragging_free_end_does_not_move_untouched_shapes() {
    printf("test_dragging_free_end_does_not_move_untouched_shapes\n");
    ShapeBox box;
    auto* h  = box.create_line(0, 0, 200, 3, 2.0f, 1, 1, 1);
    box.addHorizontal(h);
    auto* a1 = box.create_line(60, 2, 40, 60, 2.0f, 1, 1, 1);   // START bağlı, END serbest
    auto* a2 = box.create_line(160, 2, 140, 60, 2.0f, 1, 1, 1);
    box.addPointOnShape(a1, START_POINT, h);
    box.addPointOnShape(a2, START_POINT, h);
    box.addAngle(h, a1, CMC_GRIP, 60.0f);
    box.addParallel(a1, a2);
    box.consumeConstraintWarning();
    check(lineLen(a2) > 60.0, "Paralel a2'nin boyunu korumalı (sahne gerçekten gerçek boylu)");

    float hy = h->y1;
    float o1x = a2->x1, o1y = a2->y1, o2x = a2->x2, o2y = a2->y2;
    double len1 = lineLen(a1);
    float wx = a1->x2, wy = a1->y2;
    DeviceDrag d = deviceDragBegin(box, a1, END_POINT, wx, wy);
    float fx = wx, fy = wy;
    for (int k = 1; k <= 12; k++) {
        fx = wx + k * 5.0f; fy = wy + ((k % 2 == 0) ? 0.5f : -0.35f);
        deviceDragFrame(d, fx, fy);
    }

    check(d.rejected == 0, "Hiçbir kare reddedilmemeli");
    check(std::hypot(a1->x2 - fx, a1->y2 - fy) < 1e-3,
          "Sürüklenen uç parmağı BİREBİR takip etmeli (0.4 birim geride kalıyordu)");
    check(std::fabs(h->y1 - hy) < 0.01 && std::fabs(h->y2 - hy) < 0.01,
          "DOKUNULMAYAN yatay taban yerinde kalmalı (17.4 → 1.9 birim iniyordu; şimdi 0.002)");
    check(std::fabs(h->y2 - h->y1) < 1e-3, "Taban YATAY kalmalı (0.07 eğiliyordu)");
    check(std::fmax(std::hypot(a2->x1 - o1x, a2->y1 - o1y), std::hypot(a2->x2 - o2x, a2->y2 - o2y)) < 0.01,
          "DOKUNULMAYAN öteki çizgi kıpırdamamalı (19.1 → 1.96 birim kayıyordu)");
    check(approx(lineLen(a1), len1, 1.5),
          "Sürüklenen çizgi tabana bağlı ucundan KAYARAK takip etmeli, gerilerek DEĞİL (61.4 → 84.2 geriliyordu)");
}

// Takviyenin AŞIRI olmadığının kanıtı ve muafiyetin gerekçesi: sürüklenen grip'e
// ÇAKIŞIK bir şekil parmağı BİREBİR takip etmek zorundadır. Muafiyet olmadan çapa
// takviyesi kaynak noktasını açıyor ve komşu çizgiyi geriyordu (ölçüldü: çarpan 20'de
// ortak uç 0.24 birim açılıyor, komşu çizgi 72.0 → 74.4 geriliyordu).
static void test_welded_partner_still_follows_dragged_grip() {
    printf("test_welded_partner_still_follows_dragged_grip\n");
    ShapeBox box;
    auto* h  = box.create_line(50, 0, 150, 0, 2.0f, 1, 1, 1);
    auto* fl = box.create_line(150, 0, 190, 60, 2.0f, 1, 1, 1);
    box.addCoincident(h, END_POINT, fl, START_POINT);
    box.addHorizontal(h);
    box.addAngle(h, fl, CMC_GRIP, 45.0f);
    box.consumeConstraintWarning();
    double len0 = lineLen(fl);

    float wx = h->x2, wy = h->y2;
    DeviceDrag d = deviceDragBegin(box, h, END_POINT, wx, wy);
    for (int k = 1; k <= 10; k++) deviceDragFrame(d, wx + k * 15.0f, wy);

    check(approx(h->x2, wx + 150.0, 2.0), "Sürüklenen ortak uç parmağa gitmeli");
    check(std::hypot(h->x2 - fl->x1, h->y2 - fl->y1) < 0.5,
          "Kaynaklı komşu çizgi ortak uçtan KOPMAMALI (çapa takviyesi onu geride bırakmamalı)");
    check(approx(lineLen(fl), len0, 1.0),
          "Kaynaklı komşu çizgi rijit gitmeli, GERİLMEMELİ");
}

// İNVARYANT: enforceConstraintsStrict false döndüğünde ModeDispatcher restoreDrag()
// çağırır — o kare TÜM eskizde hiçbir şeyi değiştirmemiş olmalıdır. Bu, çözümden
// ÖNCE canlı geometriyi değiştiren hazırlık adımlarının (snapDraggedGripToPointOnShape:
// grip izdüşümü, rijit kaydırma, gövde izdüşümü) restoreDrag'in geri alabileceği
// sınırların DIŞINA taşmasına karşı bir bekçidir: restoreDrag YALNIZCA sürüklenen
// grip'i geri yükler, şeklin öteki ucunu değil.
static void test_rejected_drag_frame_changes_nothing() {
    printf("test_rejected_drag_frame_changes_nothing\n");
    int accepted = 0; double acceptedLen = 0, acceptedTilt = 0;
    int rejectedTotal = 0;
    double worst = 0.0;
    for (int withAngle = 0; withAngle <= 1; withAngle++)
     for (int pinOrigin = 0; pinOrigin <= 1; pinOrigin++)
      for (int withLen = 0; withLen <= 1; withLen++)
       for (int which = 0; which <= 2; which++)
        for (int dir = 0; dir <= 3; dir++) {
            ShapeBox box;
            auto* h  = box.create_line(0, 0, 200, 3, 2.0f, 1, 1, 1);
            box.addHorizontal(h);
            auto* a1 = box.create_line(60, 2, 40, 60, 2.0f, 1, 1, 1);
            auto* a2 = box.create_line(160, 2, 140, 60, 2.0f, 1, 1, 1);
            box.addPointOnShape(a1, START_POINT, h);
            box.addPointOnShape(a2, START_POINT, h);
            if (withAngle) { box.addAngle(h, a1, CMC_GRIP, 60.0f); box.addParallel(a1, a2); }
            if (withLen)   { box.addLength(a1, 60.0f); box.addLength(a2, 60.0f); }
            if (pinOrigin) box.addCoincidentToAxis(CMC_ORIGIN, h, START_POINT);
            box.consumeConstraintWarning();

            ShapeType part = (which == 0) ? START_POINT : (which == 1) ? BODY_LINE : END_POINT;
            double wx, wy;
            if (part == BODY_LINE) { wx = (a1->x1 + a1->x2) * 0.5f; wy = (a1->y1 + a1->y2) * 0.5f; }
            else box.getGripPosition(a1, part, wx, wy);
            DeviceDrag d = deviceDragBegin(box, a1, part, wx, wy);
            double dx = (dir == 0) ? 1 : (dir == 2) ? 0.7 : (dir == 3) ? -1 : 0;
            double dy = (dir == 1) ? 1 : (dir == 2) ? 0.7 : 0;
            for (int k = 1; k <= 12; k++) {
                std::vector<double> before = sketchSnapshot(box);
                bool ok = deviceDragFrame(d, (float)(wx + k * 5.0 * dx),
                                             (float)(wy + k * 5.0 * dy + ((k % 2 == 0) ? 0.5 : -0.35)));
                if (!ok) { rejectedTotal++; worst = std::fmax(worst, snapshotDiff(before, sketchSnapshot(box))); }
                if (ok) {
                    accepted++;
                    if (withLen) acceptedLen = std::fmax(acceptedLen, std::fmax(std::fabs(lineLen(a1) - 60), std::fabs(lineLen(a2) - 60)));
                    acceptedTilt = std::fmax(acceptedTilt, std::fabs(h->y2 - h->y1));
                }
            }
        }
    // SÖZLEŞME DEĞİŞTİ (2026-11-14, KULLANICI KARARI, 43. teknik resim): bu taramadaki karşılanamayan
    // kareler artık reddedilmiyor, en yakın geçerli konuma oturuyor; ölçülen şey KABUL EDİLEN karenin
    // kısıtları TAM sağlaması (eskiden kabul edilen karelerde boy 0.18, ray eğimi 0.08 açık kalıyordu).
    // Ret olursa eski invaryant aynen geçerli.
    check(accepted > 0, "Tarama kabul edilen kareler üretmeli");
    check(acceptedLen < 1e-6 && acceptedTilt < 1e-6, "KABUL EDİLEN her karede boylar ve ray yataylığı TAM olmalı");
    check(rejectedTotal == 0 || worst < 1e-3, "REDDEDİLEN bir kare eskizde HİÇBİR ŞEYİ değiştirmemeli (restoreDrag tutarlılığı)");
}

// (B)'nin AYRI kanıtı: gauge tercihi sert kısıtlanmış uçtan çıkarılınca, tercihin
// ASIL işi (hiçbir şeyin belirlemediği ucu yerinde tutmak) bozulmamalı.
static void test_gauge_preference_still_holds_unconstrained_end() {
    printf("test_gauge_preference_still_holds_unconstrained_end\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 150, 0, 2.0f, 1, 1, 1);
    box.addHorizontal(h);
    auto* a = box.create_line(60, 2, 100, 70, 2.0f, 1, 1, 1);
    box.addPointOnShape(a, START_POINT, h);
    box.consumeConstraintWarning();
    float freeX = a->x2, freeY = a->y2;
    double hLen0 = lineLen(h);

    // Yatay çizginin ucunu UZAK bir koordinata sabitle: bağlı alt-graf rijit ötelenir.
    check(box.addFixedPoint(h, START_POINT, 400.0f, 250.0f), "Uzak Sabit Nokta kabul edilmeli");
    box.consumeConstraintWarning();
    check(approx(lineLen(h), hLen0, 1.0),
          "Yatay çizgi GERİLMEMELİ (gauge tercihi hâlâ görevde)");
    check(std::hypot((a->x2 - freeX) - 400.0, (a->y2 - freeY) - 250.0) < 3.0,
          "Bağlı çizginin SERBEST ucu alt-grafla birlikte RİJİT ötelenmeli");
}

// SÖZLEŞME DEĞİŞTİ (2026-09-01, kullanıcı kararı): *"toplu taşımada da tam kısıtlı
// şekil kıpırdamasın, kısıtları çözsün."*
//
// ESKİ sözleşme `translateSelectedBy`'ı bilinçli olarak RİJİT ve ÇÖZÜCÜSÜZ bırakıyordu
// (2026-08-29); o turda düzeltilen şey bu yola KAZAYLA düşülmesiydi. Ama çözücüsüz
// öteleme, seçim SINIRINI geçen kısıtlamaları ihlal edip öyle BIRAKIYORDU ve
// `ACTION_UP` bu bozuk durumu geçmişe yazıyordu. Artık öteleme sonrası çözülüyor.
//
// KRİTİK AYRINTI — taşınan şekil DONDURULUR (`wholeShapeFixed`): komşular ONA uyar.
// Dondurmadan çözmek ölçüldü ve kötüydü: en-küçük-kareler düzeltmeyi taşınan şeklin
// kanallarına da yayıp bacağın serbest ucunu (60,100)'den (117,138)'e uçuruyor,
// bacağı 69 → 138 birime uzatıyordu.
static void test_multi_drag_translate_now_solves_constraints() {
    printf("test_multi_drag_translate_now_solves_constraints\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 200, 0, 2.0f, 1, 1, 1);
    box.addHorizontal(h);
    auto* a = box.create_line(60, 60, 100, 2, 2.0f, 1, 1, 1);
    box.addPointOnShape(a, END_POINT, h);
    box.consumeConstraintWarning();
    check(approx(a->y2, h->y1, 0.1), "Eklem başlangıçta rayın üzerinde olmalı");
    double legLen0 = lineLen(a);

    // YALNIZCA eğik çizgiyi seç ve ötele (çoklu-taşımanın yaptığı şey)
    a->body->isSelected = true;
    box.translateSelectedBy(0.0f, 40.0f);

    check(std::fabs(a->y2 - h->y1) < 0.05,
          "Kısıtlama ÇÖZÜLMELİ — eklem raydan KOPMAMALI (eski sözleşmede 40 birim kopuyordu)");
    check(approx(a->x1, 60.0, 1e-3) && approx(a->y1, 100.0, 1e-3),
          "Taşınan şeklin SERBEST ucu tam ötelendiği yerde kalmalı (yeniden biçimlenmemeli)");
    check(approx(lineLen(a), legLen0, 0.05), "Taşınan şeklin BOYU değişmemeli");
    check(approx(h->y1, 40.0, 0.05) && approx(h->y2, 40.0, 0.05),
          "RAY taşınan şekle uymalı (yukarı gelmeli) ve yatay kalmalı");
}
static void test_out_of_reach_drag_settles_without_reject() {
    printf("test_out_of_reach_drag_settles_without_reject\n");
    struct Rec { int frames = 0; double worstHard = 0, worstGrow = -1e300; };
    // Bir kare: önce / sonra grip–parmak uzaklığı (parmak: çağıranın verdiği, eksene çivili grip'te eksene izdüşmüş).
    auto frame = [](DeviceDrag& d, Shape* anchor, float fx, float fy, Rec& r) {
        double g0x = 0, g0y = 0, g1x = 0, g1y = 0;
        d.box->getGripPosition(d.s, d.part, g0x, g0y);
        deviceDragFrame(d, fx, fy);
        d.box->getGripPosition(d.s, d.part, g1x, g1y);
        const double before = std::hypot(g0x - fx, g0y - fy), after = std::hypot(g1x - fx, g1y - fy);
        r.frames++;
        r.worstHard = std::max(r.worstHard, hardResidualMax(*d.box, anchor));
        r.worstGrow = std::max(r.worstGrow, after - before);
    };
    auto report = [](const char* tag, const DeviceDrag& d, const Rec& r) {
        printf("  %s: %d kare, ret %d, uyarı %d, en kötü sert artık %.1e, grip–parmak artışı en çok %.1e\n",
               tag, r.frames, d.rejected, d.warnings, r.worstHard, r.worstGrow);
        check(d.rejected == 0 && d.warnings == 0, "Erişim dışı çekiş: hiçbir kare reddedilmez, uyarı yok");
        check(r.worstHard <= 1e-9, "Her karede sert kısıtlar tam (≤ 1e-9)");
        check(r.worstGrow <= 1e-9, "Grip parmaktan kare başındakinden daha uzağa gitmez");
    };

    {   // a) Makas (48. çizim kurulumu): kayan ayak C tam açıklığın (50) ötesine 75'e, sonra orada bekler.
        ShapeBox box;
        auto* AM = box.create_line(0.4, -0.3, 19.0, 15.5, 2.0f, 1, 1, 1);
        auto* MB = box.create_line(19.0, 15.5, 39.5, 30.8, 2.0f, 1, 1, 1);
        auto* CM = box.create_line(40.6, 0.5, 19.0, 15.5, 2.0f, 1, 1, 1);
        auto* MD = box.create_line(19.0, 15.5, 0.7, 29.4, 2.0f, 1, 1, 1);
        auto* P = box.create_line(0.7, 29.4, 61.0, 30.9, 2.0f, 1, 1, 1);
        check(box.addCoincident(AM, END_POINT, MB, START_POINT) && box.addCoincident(AM, END_POINT, CM, END_POINT) &&
              box.addCoincident(AM, END_POINT, MD, START_POINT) && box.addCoincidentToAxis(CMC_ORIGIN, AM, START_POINT) &&
              box.addCoincidentToAxis(CMC_AXIS_X, CM, START_POINT) && box.addParallel(AM, MB) && box.addParallel(CM, MD) &&
              box.addLength(AM, 25.0) && box.addEqualLength(AM, MB) && box.addEqualLength(AM, CM) && box.addEqualLength(AM, MD) &&
              box.addHorizontal(P) && box.addLength(P, 60.0) && box.addCoincident(P, START_POINT, MD, END_POINT) &&
              box.addPointOnShape(MB, END_POINT, P) && box.consumeConstraintWarning().empty(), "Makas kurulumu");
        box.pushState();
        double gx, gy; box.getGripPosition(CM, START_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, CM, START_POINT, (float)gx, (float)gy);
        Rec r;
        for (int k = 1; k <= 30; ++k) frame(d, AM, (float)(gx + (75.0 - gx) * k / 30.0), 0.0f, r);
        for (int k = 0; k < 3; ++k) frame(d, AM, 75.0f, 0.0f, r);
        printf("    ayak x = %.9f, platform y = %.3e\n", CM->x1, P->y1);
        report("makas tam açıklığın ötesine", d, r);
        check(CM->x1 <= 50.0 + 1e-9 && CM->x1 > 50.0 - 1e-6, "Ayak tam açıklığa (50) kadar gelir, geçmez");
    }
    {   // b) Kam + düz itici (47. çizim kurulumu): milin üst ucu stroğun ötesine (taban 23 → mil ucu 43; parmak 55'e).
        ShapeBox box;
        auto* E = box.create_line(0.3, -0.2, 6.5, 4.4, 2.0f, 1, 1, 1);
        auto* cam = box.create_ring(6.5, 4.4, 14.2, 2.0f, 128, 1, 1, 1);
        auto* F = box.create_line(-11.5, 19.6, 12.4, 20.3, 2.0f, 1, 1, 1);
        auto* S = box.create_line(0.4, 20.0, -0.3, 39.5, 2.0f, 1, 1, 1);
        check(box.addCoincidentToAxis(CMC_ORIGIN, E, START_POINT) && box.addLength(E, 8.0) &&
              box.addCoincident(E, END_POINT, cam, CENTER_POINT_RING) && box.addRadius(cam, 15.0) &&
              box.addHorizontal(F) && box.addLength(F, 24.0) &&
              box.addDistance(F, START_POINT, nullptr, NONE, GC_DISTANCE_H, 12.0, CMC_AXIS_Y) && box.addTangent(F, cam) &&
              box.addCoincidentToAxis(CMC_AXIS_Y, S, START_POINT) && box.addVertical(S) && box.addLength(S, 20.0) &&
              box.addPointOnShape(S, START_POINT, F) && box.consumeConstraintWarning().empty(), "Kam kurulumu");
        box.pushState();
        double gx, gy; box.getGripPosition(S, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, S, END_POINT, (float)gx, (float)gy);
        Rec r;
        for (int k = 1; k <= 20; ++k) frame(d, E, (float)(1.5 * ((k % 2) ? 1 : -1)), (float)(gy + (55.0 - gy) * k / 20.0), r);
        for (int k = 0; k < 3; ++k) frame(d, E, 0.0f, 55.0f, r);
        printf("    taban y = %.9f, mil ucu y = %.9f\n", F->y1, S->y2);
        report("kam stroğun dışına", d, r);
        check(F->y1 <= 23.0 + 1e-9 && F->y1 > 23.0 - 1e-6, "İtici üst ölü noktaya (23) kadar gelir, geçmez");
    }
    {   // c) İmkânsız yukarı çekiş (test_infeasible_drag_does_not_stretch_a_dimension kurulumu): uç yükselemez.
        ShapeBox box;
        auto* h  = box.create_line(0, 0, 200, 3, 2.0f, 1, 1, 1);
        box.addHorizontal(h);
        auto* a1 = box.create_line(60, 2, 40, 60, 2.0f, 1, 1, 1);
        auto* a2 = box.create_line(160, 2, 140, 60, 2.0f, 1, 1, 1);
        box.addPointOnShape(a1, START_POINT, h);
        box.addPointOnShape(a2, START_POINT, h);
        box.addAngle(h, a1, CMC_GRIP, 60.0f); box.addParallel(a1, a2);
        box.addLength(a1, 60.0f); box.addLength(a2, 60.0f);
        box.addCoincidentToAxis(CMC_ORIGIN, h, START_POINT);
        box.consumeConstraintWarning();
        float wx = a1->x2, wy = a1->y2;
        DeviceDrag d = deviceDragBegin(box, a1, END_POINT, wx, wy);
        Rec r;
        for (int k = 1; k <= 60; ++k) frame(d, h, wx, wy + k * 5.0f + ((k % 2 == 0) ? 0.5f : -0.35f), r);
        printf("    a1 ucu (%.6f, %.6f), boy %.12f\n", a1->x2, a1->y2, std::hypot(a1->x2 - a1->x1, a1->y2 - a1->y1));
        report("imkânsız yukarı çekiş", d, r);
    }
}

// 61. teknik resim — Roberts düz çizgi mekanizması (YAKLAŞIK düz çizgi, 2026-11-19; parametreler python taramasıyla seçildi: AB = 2, kol 0.9, biyel 0.8,
// tepe kenarları 0.9 → ×40: AB = 80, AC = BD = 36, CD = 32, CP = DP = 36). Sabit A = orijin, B = (80, 0): G taban (A → B, Yatay, boy 80, A orijinde).
// Kollar AC (A → C), BD (B → D); biyel CD; tepe P: CP = DP = 36, biyelin ALTINDA (ikizkenar üçgen). 1 serbestlik; krank AC tam dönemez:
// ulaşılabilir θ ∈ [−57°, 57°] (kol–biyel erişimi). Kuram (bağımsız): C = AC·(cosθ, sinθ) → D = ∩(C, CD ; B, BD), işaret +1 → P = biyel orta noktası
// + dik · √(CP² − (CD/2)²), işaret −1. θ ∈ [14°, 49°] için P.x 38.9 … 68.0, P.y −5.550 … −5.416 (29 birimde 0.134 sapma = %0.46).
struct Rob { Line *G, *AC, *BD, *CD, *CP, *DP; };
struct RobP { double g, ac, bd, cd, cp, dp; };
struct RobPts { double D[2], P[2]; bool ok; };
static RobPts robTheory(const RobP& p, double cx, double cy) {
    RobPts r{};
    r.ok = jansenInter(cx, cy, p.cd, p.g, 0, p.bd, 1, r.D[0], r.D[1]);
    if (!r.ok) return r;
    const double mx = 0.5 * (cx + r.D[0]), my = 0.5 * (cy + r.D[1]), dx = r.D[0] - cx, dy = r.D[1] - cy, d = std::hypot(dx, dy);
    if (p.cp != p.dp) { r.ok = false; return r; }   // ikizkenar üçgen (CP = DP)
    const double h2 = p.cp * p.cp - 0.25 * d * d;
    if (h2 < 0) { r.ok = false; return r; }
    const double h = -std::sqrt(h2);
    r.P[0] = mx - dy / d * h; r.P[1] = my + dx / d * h;
    return r;
}
static Rob buildRob(ShapeBox& box, double thDeg = 30.0) {
    const RobP p{80, 36, 36, 32, 36, 36};
    const double th = thDeg * M_PI / 180.0, Cx = p.ac * std::cos(th), Cy = p.ac * std::sin(th);
    const RobPts t = robTheory(p, Cx, Cy);
    check(t.ok, "Roberts başlangıç kuramı geçerli");
    Rob m;
    auto ln = [&](double x1, double y1, double x2, double y2) { return box.create_line(x1, y1, x2, y2, 2.0f, 1, 1, 1); };
    m.G  = ln(0, 0, p.g, 0);
    m.AC = ln(0, 0, Cx, Cy);
    m.BD = ln(p.g, 0, t.D[0], t.D[1]);
    m.CD = ln(Cx, Cy, t.D[0], t.D[1]);
    m.CP = ln(Cx, Cy, t.P[0], t.P[1]);
    m.DP = ln(t.D[0], t.D[1], t.P[0], t.P[1]);
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.G, START_POINT) && box.addHorizontal(m.G) && box.addLength(m.G, p.g), "Taban G: orijinde, yatay, boy");
    check(box.addCoincidentToAxis(CMC_ORIGIN, m.AC, START_POINT) && box.addLength(m.AC, p.ac), "Kol AC: orijinde, boy");
    check(box.addCoincident(m.BD, START_POINT, m.G, END_POINT) && box.addLength(m.BD, p.bd), "Kol BD: G ucunda, boy");
    check(box.addCoincident(m.CD, START_POINT, m.AC, END_POINT) && box.addCoincident(m.CP, START_POINT, m.AC, END_POINT) && box.addLength(m.CD, p.cd), "C eklemi + biyel boyu");
    check(box.addCoincident(m.CD, END_POINT, m.BD, END_POINT) && box.addCoincident(m.DP, START_POINT, m.BD, END_POINT), "D eklemi");
    check(box.addCoincident(m.DP, END_POINT, m.CP, END_POINT) && box.addLength(m.CP, p.cp) && box.addLength(m.DP, p.dp), "P eklemi (tepe) + boylar");
    return m;
}
static void test_roberts_approximate_straight_line_drag() {
    printf("test_roberts_approximate_straight_line_drag\n");
    const double R2D = 180.0 / M_PI;
    auto gap = [](double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); };
    auto len = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    const RobP P0{80, 36, 36, 32, 36, 36};
    auto theta = [&](const Rob& m) { return std::atan2(m.AC->y2, m.AC->x2) * R2D; };
    auto dimDev = [&](const Rob& m, const RobP& p) {
        return std::max({std::fabs(len(m.G) - p.g), std::fabs(len(m.AC) - p.ac), std::fabs(len(m.BD) - p.bd), std::fabs(len(m.CD) - p.cd), std::fabs(len(m.CP) - p.cp), std::fabs(len(m.DP) - p.dp),
                         std::hypot(m.G->x1, m.G->y1), std::fabs(m.G->y2 - m.G->y1), std::hypot(m.AC->x1, m.AC->y1), gap(m.BD->x1, m.BD->y1, m.G->x2, m.G->y2)});
    };
    auto joints = [&](const Rob& m) {
        return std::max({gap(m.CD->x1, m.CD->y1, m.AC->x2, m.AC->y2), gap(m.CP->x1, m.CP->y1, m.AC->x2, m.AC->y2), gap(m.CD->x2, m.CD->y2, m.BD->x2, m.BD->y2),
                         gap(m.DP->x1, m.DP->y1, m.BD->x2, m.BD->y2), gap(m.DP->x2, m.DP->y2, m.CP->x2, m.CP->y2)});
    };
    auto theory = [&](const Rob& m, const RobP& p) {
        const RobPts t = robTheory(p, m.AC->x2, m.AC->y2);
        if (!t.ok) return 1e9;
        return std::max({gap(m.BD->x2, m.BD->y2, t.D[0], t.D[1]), gap(m.CP->x2, m.CP->y2, t.P[0], t.P[1]), gap(m.DP->x2, m.DP->y2, t.P[0], t.P[1])});
    };
    auto branchOk = [&](const Rob& m) { const RobPts t = robTheory(P0, m.AC->x2, m.AC->y2); return t.ok && gap(m.CP->x2, m.CP->y2, t.P[0], t.P[1]) < 1e-3; };
    const bool trace = getenv("P61_TRACE") != nullptr;
    ShapeBox box; Rob m = buildRob(box);
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    box.pushState();
    if (const char* f = getenv("SS_DUMP_SCENE")) {
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    printf("  başlangıç: θ %.6f°, P (%.9f, %.9f), ölçü %.1e, eklem %.1e, kuram %.1e, dal %d\n", theta(m), m.CP->x2, m.CP->y2, dimDev(m, P0), joints(m), theory(m, P0), (int)branchOk(m));
    check(dimDev(m, P0) < 1e-9 && joints(m) < 1e-9 && theory(m, P0) < 1e-9 && branchOk(m) && std::fabs(theta(m) - 30) < 1e-6, "Başlangıç kuramla (θ 30°)");
    { bool othersGreen = false; for (size_t i = 1; i < box.shapes.size(); ++i) othersGreen = othersGreen || box.shapes[i]->isFullyConstrained;
      check(box.shapes[0]->isFullyConstrained && !othersGreen, "G tam kısıtlı (yeşil), öteki 5 çizgi değil (1 serbestlik)"); }

    // 1) Krank ucu C çevresi (yarıçap 36): 30° → 52° → −52° → 30° (5° adım; ulaşılabilir ±57°). Düz bölge θ ∈ [16°, 48°]: P.y sapması.
    {
        double gx, gy; box.getGripPosition(m.AC, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(box, m.AC, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, wJ = 0, follow = 0, yMin = 1e9, yMax = -1e9, xMin = 1e9, xMax = -1e9; int brBad = 0;
        auto leg = [&](double from, double to, double step) {
            const int n = (int)std::lround(std::fabs(to - from) / step);
            for (int k = 1; k <= n; ++k) {
                const double a = from + (to - from) * k / n;
                deviceDragFrame(d, (float)(P0.ac * std::cos(a / R2D)), (float)(P0.ac * std::sin(a / R2D)));
                wH = std::max(wH, hardResidualMax(box, m.G)); wD = std::max(wD, dimDev(m, P0)); wT = std::max(wT, theory(m, P0)); wJ = std::max(wJ, joints(m));
                if (!branchOk(m)) ++brBad;
                follow = std::max(follow, std::fabs(std::remainder(theta(m) - a, 360.0)));
                if (theta(m) >= 16 - 1e-9 && theta(m) <= 48 + 1e-9) { yMin = std::min(yMin, m.CP->y2); yMax = std::max(yMax, m.CP->y2); xMin = std::min(xMin, m.CP->x2); xMax = std::max(xMax, m.CP->x2); }
                if (trace) printf("    TRACE-C a %.1f θ %.6f P (%.6f, %.6f)\n", a, theta(m), m.CP->x2, m.CP->y2);
            }
        };
        leg(theta(m), 52, 5); leg(52, -52, 5); leg(-52, 30, 5);
        printf("  krank 30→52→−52→30: sert artık %.1e, ölçü %.1e, eklem %.1e, kuram %.1e, izleme %.2e°, θ 16…48°: P.x %.3f … %.3f, P.y %.6f … %.6f (sapma %.4f), dal dışı %d, ret %d, uyarı %d\n",
               wH, wD, wJ, wT, follow, xMin, xMax, yMin, yMax, yMax - yMin, brBad, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wJ < 1e-9 && wT < 1e-9 && brBad == 0, "Krank salınımı: kısıtlar, eklemler ve kuram tam, dal korunur");
        check(follow < 3e-3 && d.rejected == 0 && d.warnings == 0, "Krank salınımı: krank parmağı izler, ret / uyarı yok");
        check(yMax - yMin < 0.2 && xMax - xMin > 20, "θ 16…48°: P yaklaşık düz çizgide (sapma < 0.2 birim, x ≈ 22+ birim gezer)");
        box.pushState();
    }
    // 2) P'den: parmak y = −5.5 doğrusu boyunca x: başlangıç → 42 → 66 → başlangıç; mekanizma bağlı kalır, P doğrudan düz çizgide.
    {
        ShapeBox bx; Rob mm = buildRob(bx); bx.consumeConstraintWarning(); bx.pushState();
        double gx, gy; bx.getGripPosition(mm.CP, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.CP, END_POINT, (float)gx, (float)gy);
        double wH = 0, wD = 0, wT = 0, wJ = 0, yDev = 0; int brBad = 0;
        auto leg = [&](double from, double to, int n) {
            for (int k = 1; k <= n; ++k) {
                const double x = from + (to - from) * k / n;
                deviceDragFrame(d, (float)x, -5.5f);
                wH = std::max(wH, hardResidualMax(bx, mm.G)); wD = std::max(wD, dimDev(mm, P0)); wT = std::max(wT, theory(mm, P0)); wJ = std::max(wJ, joints(mm));
                if (!branchOk(mm)) ++brBad;
                yDev = std::max(yDev, std::fabs(mm.CP->y2 + 5.5));
                if (trace) printf("    TRACE-P x %.2f P (%.6f, %.6f) θ %.3f\n", x, mm.CP->x2, mm.CP->y2, theta(mm));
            }
        };
        leg(gx, 42, 10); leg(42, 66, 24); leg(66, gx, 10);
        printf("  P yatay (y = −5.5) %.1f→42→66→%.1f: sert artık %.1e, ölçü %.1e, eklem %.1e, kuram %.1e, en büyük |P.y + 5.5| %.3f, dal dışı %d, ret %d, uyarı %d\n",
               gx, gx, wH, wD, wJ, wT, yDev, brBad, d.rejected, d.warnings);
        check(wH <= 1e-9 && wD < 1e-9 && wJ < 1e-9 && wT < 1e-9 && brBad == 0, "P yatay: kısıtlar, eklemler ve kuram tam, dal korunur");
        check(d.rejected == 0 && d.warnings == 0 && yDev < 0.2, "P yatay: P düz çizgiyi izler (|P.y + 5.5| < 0.2), ret / uyarı yok");
    }
    // 3) Ölçü değişiklikleri (taze sahne): taban 80 → 84, AC 36 → 38, CD 32 → 34, BD 36 → 38; sonra AC X eksenine 30° → hepsi yeşil.
    {
        ShapeBox bx; Rob mm = buildRob(bx); bx.consumeConstraintWarning(); bx.pushState();
        auto verify = [&](const RobP& p, const char* tag) {
            const double dim = dimDev(mm, p), t = theory(mm, p), hard = hardResidualMax(bx, mm.G), jn = joints(mm);
            printf("  %s: θ %.6f°, P (%.9f, %.9f), ölçü %.1e, eklem %.1e, kuram %.1e, sert artık %.1e\n", tag, theta(mm), mm.CP->x2, mm.CP->y2, dim, jn, t, hard);
            const RobPts tb = robTheory(p, mm.AC->x2, mm.AC->y2);
            check(dim < 1e-9 && jn < 1e-9 && hard <= 1e-9 && t < 1e-7 && tb.ok && gap(mm.CP->x2, mm.CP->y2, tb.P[0], tb.P[1]) < 1e-3, tag);   // dal: kuramın P'si (güncel boyutlarla)
        };
        RobP p = P0;
        check(bx.addLength(mm.G, 84.0), "G 80 → 84");   p.g = 84.0;  verify(p, "G 84");
        check(bx.addLength(mm.AC, 38.0), "AC 36 → 38"); p.ac = 38.0; verify(p, "AC 38");
        check(bx.addLength(mm.CD, 34.0), "CD 32 → 34"); p.cd = 34.0; verify(p, "CD 34");
        check(bx.addLength(mm.BD, 38.0), "BD 36 → 38"); p.bd = 38.0; verify(p, "BD 38");
        check(bx.consumeConstraintWarning().empty(), "Ölçü değişikliklerinde uyarı yok");
        check(bx.addAngle(mm.AC, nullptr, CMC_AXIS_X, 30.0), "AC X eksenine 30°");
        verify(p, "AC 30°");
        bool green = true; for (Shape* sh : bx.shapes) green = green && sh->isFullyConstrained;
        printf("  AC 30°: hepsi yeşil %d\n", (int)green);
        check(green, "AC 30°: hepsi tam kısıtlı");
        const auto snap0 = sketchSnapshot(bx);
        double gx, gy; bx.getGripPosition(mm.CP, END_POINT, gx, gy);
        DeviceDrag d = deviceDragBegin(bx, mm.CP, END_POINT, (float)gx, (float)gy);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy + 1.0 * k));
        check(snapshotDiff(snap0, sketchSnapshot(bx)) < 1e-12 && d.warnings == 0, "Tam kısıtlı: kıpırdamaz, uyarı yok");
        ShapeBox re;
        check(re.load(bx.save()) && re.shapes.size() == bx.shapes.size(), "Kaydet / yükle");
    }
}

// Merkezden sürükleme SAF ÖTELEME olmalı: teğet zincirinde bile sürüklenen
// dairenin yarıçapı kendiliğinden değişmemeli.
static void test_center_drag_does_not_resize_dragged_circle() {
    printf("test_center_drag_does_not_resize_dragged_circle\n");
    ShapeBox box;
    auto* rail = box.create_line(-200, 0, 200, 0, 2.0f, 1, 1, 1);
    auto* ring = box.create_ring(0, 30, 30, 2.0f, 32, 1, 1, 1);
    check(box.addTangent(rail, ring), "Teğet kısıtlaması eklenmeli");
    const float r0 = ring->radius;

    ring->updateFromGrip(CENTER_POINT_RING, 60, 55, 0, 0);
    box.enforceConstraints(ring, CENTER_POINT_RING);
    check(approx(ring->radius, r0, 0.5),
          "Merkezden sürüklenen dairenin yarıçapı DEĞİŞMEMELİ (teğetliği ray karşılar)");
    check(approx(perpDist(ring->x, ring->y, rail), ring->radius, 1.0),
          "Teğetlik yine de korunmalı");
}

// "Her şey bir arada": H/V + Paralel + Teğet + Uzunluk + Yarıçap + eksen-pin +
// Nokta-Şekil-Üzerinde + Açı BİR SAHNEDE bir arada kurulup, ardından Fillet +
// Öteleme + Aynala + Dizi + Döndür + Ölçekle de aynı sahnede kullanılıyor.
// Sahne hâlâ sürüklenip çözülebilmeli, kaydedilip yüklenebilmeli, TAMAMEN
// geri alınabilmeli (undo zinciri kadar).
static void test_kitchen_sink_everything_together() {
    printf("test_kitchen_sink_everything_together\n");
    ShapeBox box;

    // 1) Bir L köşesi: H + V + ortak köşe.
    auto* h = box.create_line(0, 0, 60, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(0, 0, 0, 60, 2.0f, 1, 1, 1);
    box.linkCoincident(h, START_POINT, v, START_POINT);
    check(box.addHorizontal(h), "Yatay kısıtı");
    check(box.addVertical(v), "Dikey kısıtı");
    check(box.addLength(h, 60.0f), "Uzunluk kısıtı");

    // 2) Paralel bir üçüncü çizgi.
    auto* h2 = box.create_line(0, 30, 60, 30, 2.0f, 1, 1, 1);
    check(box.addParallel(h, h2), "Paralel kısıtı");

    // 3) Teğet bir daire.
    auto* rg = box.create_ring(30, -30, 10, 2.0f, 32, 1, 1, 1);
    check(box.addTangent(h, rg), "Teğet kısıtı");

    // 4) X eksenine pinli bir nokta.
    auto* pinned = box.create_point(80, 0, 1, 1, 1, 3.0f);
    box.addCoincidentToAxis(CMC_AXIS_X, pinned, BODY_POINT);

    // 5) Nokta-şekil-üzerinde: ayrı bir nokta v'nin üzerinde.
    auto* onLine = box.create_point(0, 30, 1, 1, 1, 3.0f);
    check(box.addPointOnShape(onLine, BODY_POINT, v), "Nokta-şekil-üzerinde kısıtı");

    box.pushState();
    int base = (int)box.shapes.size();

    // ── Şimdi Faz 1 araçlarını üstüne uygula ──
    check(box.filletAt(h, 50, 0, v, 0, 50, 8.0f), "Köşe yuvarlatılabilmeli");
    Arc* filletArc = findArc(box);
    check(filletArc != nullptr, "Yay oluşmalı");
    if (filletArc) {
        check(box.offsetAt(filletArc, filletArc->getCenterX() + filletArc->getRadius() + 5,
                           filletArc->getCenterY(), 5.0f), "Yay ötelenebilmeli");
        check(box.mirrorAt(filletArc, nullptr, CMC_AXIS_Y), "Yay aynalanabilmeli");
    }
    check(box.arrayAt(h2, 0.0f, 15.0f, 2), "h2 dizilenebilmeli");
    check(box.rotateAt(rg, 30, -30, 45.0f), "Halka döndürülebilmeli");
    check(box.scaleAt(pinned, 0, 0, 1.5f), "Pinli nokta ölçeklenebilmeli (kopya pinsiz)");

    // ── Sahne hâlâ tutarlı mı? ──
    h2->updateFromGrip(END_POINT, 65, 32, 0, 0);
    check(box.enforceConstraintsStrict(h2, END_POINT), "Paralel kısıtı hâlâ sürüklemeyle çözülebilmeli");
    check(approx(h2->y1, h2->y2, 0.5), "h2 hâlâ yatay (h'ye paralel) kalmalı");

    // ── Kaydet/yükle round-trip ──
    // Not: bu sahnede h, tam TEĞET olacak şekilde çözülmüş bir daireye (rg)
    // sahip — line-circle teğetliği matematiksel olarak SIFIR ölçülü bir durum
    // (diskriminant tam sıfır). JSON'a yazılıp ondalık metinden geri okunan
    // koordinatlarda bu son-ondalık-basamak hassasiyetini KORUYAMAYABİLİR;
    // `Geometry::intersect`'in ürettiği "iki şekil kesişiyor mu" işaretçi
    // NOKTASI (yalnızca dokunulabilir görsel işaretleyici — çözücünün
    // KULLANDIĞI bir veri DEĞİL, bkz. addIntersection/Geometry::intersect) bu
    // yüzden yükleme sonrası kaybolabilir. GC_TANGENT kısıtının KENDİSİ (asıl
    // doğruluk kriteri) index-referanslı olarak ayrı saklanıyor ve HER ZAMAN
    // sağlam kalıyor — aşağıda ayrıca doğrulanıyor. Bu yüzden şekil SAYISI
    // birebir değil, "asıl" (kesişim-işaretleyicisi OLMAYAN) şekiller + tüm
    // kısıtlamalar kontrol ediliyor.
    std::string data = box.save();
    ShapeBox loaded;
    check(loaded.load(data), "Bu kadar karışık bir sahne de yüklenebilmeli");
    check(loaded.shapes.size() >= box.shapes.size() - 1,
          "Yüklenen şekil sayısı aynı olmalı (tam teğetlik kesişim-işaretleyicisi hariç, en fazla 1 fark)");
    check(!loaded.geometricConstraints.empty(), "Kısıtlamalar yüklenmeli");
    int origTangents = 0, loadedTangents = 0;
    for (const auto& gc : box.geometricConstraints) if (gc.type == GC_TANGENT) origTangents++;
    for (const auto& gc : loaded.geometricConstraints) if (gc.type == GC_TANGENT) loadedTangents++;
    check(loadedTangents == origTangents && origTangents > 0,
          "TÜM teğetlik kısıtları (asıl doğruluk kriteri) yüklemeden SAĞLAM çıkmalı");

    // ── Undo zinciri: her Faz-1 çağrısı kendi pushState'ini yaptı, hepsi
    // geri alınabilmeli, en başa (kısıtlamalar kurulduktan hemen sonraki
    // checkpoint'e) dönülebilmeli. ──
    int guard = 0;
    while ((int)box.shapes.size() > base && guard < 20) { box.undo(); guard++; }
    check((int)box.shapes.size() == base, "Undo zinciri TAM olarak başlangıç şekil sayısına dönmeli");
}

// ── Çizgi çökmesi / ölçek bağımsızlığı ──────────────────────────────────────
// Kullanıcı bildirdi (2026-08-21): "kısıtlanmış şekle bir çizgi bağlayıp
// sürüklediğimde şekil bozuluyor". Kök neden: H/V ve Paralel residual'ları
// KOORDİNAT FARKI olarak yazılmıştı (Dikey: x1-x2), yani bir çizgiyi KISALTMAK
// açı ne kadar yanlış olursa olsun residual'ı küçültüyordu. Çözülemeyen bir
// sistemde çözücünün en ucuz kaçışı "çizgiyi sıfıra çökert" oluyordu; residual
// eşiğin altına indiği için UYARI BİLE ÇIKMIYOR, şekil sessizce yok oluyordu.
static void test_unsatisfiable_drag_does_not_collapse_line() {
    printf("test_unsatisfiable_drag_does_not_collapse_line\n");
    ShapeBox box;
    auto* bottom = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* left   = box.create_line(0, 0, 0, 80, 2.0f, 1, 1, 1);
    box.addCoincident(bottom, START_POINT, left, START_POINT);
    box.addHorizontal(bottom);
    box.addVertical(left);
    box.addLength(bottom, 100.0f);
    box.addCoincidentToAxis(CMC_ORIGIN, bottom, START_POINT);  // köşe orijine sabit

    // Sol kenara UZATILIP bağlanan bir çizgi
    auto* extra = box.create_line(-60, 40, -20, 40, 2.0f, 1, 1, 1);
    check(box.extendAt(extra, -20, 40), "Sol kenara uzatılmalı");

    const double leftLen0 = lineLen(left);
    // Dikey + orijin sabit + o noktanın sol kenarda kalması: ÇÖZÜLEMEZ bir talep
    extra->updateFromGrip(BODY_LINE, -40, 80, 0, 0);
    box.enforceConstraints(extra, BODY_LINE);

    // SÖZLEŞME DEĞİŞTİ (2026-08-22, sürüklemenin ikinci fazı): sürüklenen şekil artık
    // serbest bırakılıp en yakın GEÇERLİ konuma çekiliyor — yani bu sürükleme "çözülemez"
    // değil, sadece parmağı takip etmiyor. Uyarı beklemek yerine SONUCU doğrula: kısıtlama
    // gerçekten sağlanıyor mu, ve asıl regresyon (çöküş) geri geldi mi?
    check(box.consumeConstraintWarning().empty(),
          "İkinci faz geçerli konum bulduğunda çelişki uyarısı ÇIKMAMALI");
    check(std::fabs(extra->x2) < 1.0 || std::fabs(extra->x1) < 1.0,
          "Uzatılan uç sol kenarın (x=0) üzerinde KALMALI");
    check(lineLen(left) > leftLen0 * 0.5,
          "Sol kenar ÇÖKMEMELİ (asıl regresyon: 80 birimden ~0.1'e iniyordu)");
}

// Bariyer meşru büyük değişimleri ENGELLEMEMELİ (Eş Uzunluk bir çizgiyi
// birkaç kat kısaltabilir).
static void test_collapse_barrier_allows_legitimate_shrink() {
    printf("test_collapse_barrier_allows_legitimate_shrink\n");
    ShapeBox box;
    auto* shortL = box.create_line(0, 0, 20, 0, 2.0f, 1, 1, 1);
    auto* longL  = box.create_line(0, 50, 200, 50, 2.0f, 1, 1, 1);
    check(box.addEqualLength(shortL, longL), "Eş uzunluk uygulanabilmeli");
    check(approx(lineLen(shortL), lineLen(longL), 1.0),
          "Uzunluklar eşitlenmeli (bariyer 10x kısalmayı engellememeli)");
}

// Kısıtlaması OLMAYAN şekil hâlâ parmağı bire bir takip etmeli (birinci faz bozulmadı).
static void test_unconstrained_drag_still_follows_finger() {
    printf("test_unconstrained_drag_still_follows_finger\n");
    ShapeBox box;
    auto* p  = box.create_point(30, 40, 1, 1, 1, 5);
    auto* l  = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    box.addHorizontal(l); // sahnede kısıtlama var ama noktayla ilgisi yok
    p->updateFromGrip(BODY_POINT, 90, 15, 0, 0);
    check(box.enforceConstraintsStrict(p, BODY_POINT), "Sürükleme kabul edilmeli");
    check(approx(p->x, 90.0, 0.05) && approx(p->y, 15.0, 0.05),
          "Kısıtlamasız nokta parmağın bıraktığı yerde kalmalı");
}

// REGRESYON: artık-öteleme, bağlı ucun ray ÜZERİNDE KAYMASINI bozmamalı. Burada
// çözücü şekli zaten hedefe götürüyor, dolayısıyla artık ~0 ve mekanizma HİÇ
// devreye girmiyor — kriterin "tip listesi değil ölçüm" olmasının sebebi bu.
static void test_body_drag_of_attached_line_still_slides_on_rail() {
    printf("test_body_drag_of_attached_line_still_slides_on_rail\n");
    ShapeBox box;
    auto* rail = box.create_line(-200, 0, 300, 0, 2.0f, 1, 1, 1);
    box.addHorizontal(rail);
    auto* diag = box.create_line(40, 80, 100, 0, 2.0f, 1, 1, 1);
    box.addPointOnShape(diag, END_POINT, rail);

    for (int i = 0; i < 20; i++) {
        diag->updateFromGrip(BODY_LINE, diag->x1 + 3.0f, diag->y1, 0, 0);
        box.enforceConstraints(diag, BODY_LINE);
    }
    check(std::fabs(rail->y1) < 0.5, "RAY YERİNDE kalmalı — bağlı şekil onu sürüklememeli");
    check(std::fabs(diag->y2 - rail->y1) < 0.5, "Bağlı uç ray üzerinde kalmalı");
    check(approx(diag->x1, 100.0, 1.0), "Sürüklenen çizgi parmağı takip etmeli");
}

// Kısıtsız/serbest bağlı iki çizgide gövde sürüklemesi eskisi gibi çalışmalı.
static void test_body_drag_of_free_joined_lines_unchanged() {
    printf("test_body_drag_of_free_joined_lines_unchanged\n");
    ShapeBox box;
    auto* a = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* b = box.create_line(100, 0, 100, 80, 2.0f, 1, 1, 1);
    box.addCoincident(a, END_POINT, b, START_POINT);
    for (int i = 0; i < 20; i++) {
        a->updateFromGrip(BODY_LINE, a->x1 + 2.5f, a->y1 + 1.5f, 0, 0);
        box.enforceConstraints(a, BODY_LINE);
    }
    check(approx(a->x1, 50.0, 1.0) && approx(a->y1, 30.0, 1.0),
          "Sürüklenen çizgi hedefe gitmeli");
    check(std::hypot(a->x2 - b->x1, a->y2 - b->y1) < 0.5, "Eklem bağlı kalmalı");
}

// Kapı YALNIZCA tam kısıtlı şekilleri etkilemeli: eksik kısıtlı sahne hâlâ sürüklenebilir.
static void test_drag_guard_does_not_block_underconstrained_shapes() {
    printf("test_drag_guard_does_not_block_underconstrained_shapes\n");
    ShapeBox box;
    HexScene h = buildHexPinnedAtOrigin(box);   // yalnızca merkez çivili — dönme+yarıçap serbest
    box.pushState();
    ConstraintSolver::updateFullyConstrainedFlags(&box);
    for (Shape* sh : box.shapes) check(!sh->isFullyConstrained, "Bu sahne tam kısıtlı OLMAMALI");
    double r0 = h.circle->radius;
    DeviceDrag d = deviceDragBegin(box, h.circle, BODY_RING, h.circle->x + h.circle->radius, h.circle->y);
    for (int k = 1; k <= 20; k++) deviceDragFrame(d, h.circle->x + h.circle->radius + 2.0f, h.circle->y);
    check(d.rejected == 0, "Eksik kısıtlı sahnede kare REDDEDİLMEMELİ");
    check(h.circle->radius > r0 + 5.0, "Eksik kısıtlı çokgen hâlâ büyütülebilmeli");
}

// Süpürme SERBEST BIRAKILMASI bir GERİ DÜŞÜŞTÜR, varsayılan model değil: donuk model
// zaten çözülüyorsa yay rijit kalmalı. (Karşıt örnek olarak bkz.
// test_two_trimmed_circles_move_together — orada süpürme açılsaydı takip eden yay
// ötelenmek yerine deforme oluyordu, ÖLÇÜLDÜ.)
static void test_solvable_scene_does_not_bend_arc_sweeps() {
    printf("test_solvable_scene_does_not_bend_arc_sweeps\n");
    ShapeBox box;
    PinnedArcRig r = buildArcPinnedBetweenTwoLines(box);
    const double sweepBefore = r.arc->getSweepAngle();
    ConstraintSolver::recalculateAll(&box);
    check(box.consumeConstraintWarning().empty(), "Tutarlı sahnede uyarı çıkmamalı");
    check(std::fabs(r.arc->getSweepAngle() - sweepBefore) < 1e-3,
          "Kısıtlamalar zaten sağlanıyorsa süpürme KIPIRDAMAMALI");
}


// ─────────────────────────────────────────────────────────────────────────
// "Ekrana Sığdır" — sahne sınır kutusu (Geometry::shapesBounds)
//
// Kullanıcı isteği 2026-09-03: kayıtlı bir proje açılınca çizim ekrana sığacak
// kadar yakınlaştırılsın. Yakınlaştırma matematiği GLESRenderer::zoomToFit'te
// (GL tarafı), ama ONU BESLEYEN kutu burada — testlenebilir kısım bu.
// ─────────────────────────────────────────────────────────────────────────

static void test_scene_bounds_covers_every_shape_type() {
    printf("test_scene_bounds_covers_every_shape_type\n");
    ShapeBox box;
    box.create_line(-10, -4, 6, 3, 2.0f, 1, 1, 1);
    box.create_ring(20, 20, 5, 2.0f, 64, 1, 1, 1);
    box.create_point(-30, 12, 1, 1, 1, 5.0f);

    SceneBounds b = Geometry::shapesBounds(box.shapes);
    check(b.valid, "üç şekil varken kutu geçerli olmalı");
    check(approx(b.minX, -30.f), "minX en soldaki noktadan gelmeli");
    check(approx(b.maxX,  25.f), "maxX halkanın sağ kenarından gelmeli");
    check(approx(b.minY,  -4.f), "minY çizginin alt ucundan gelmeli");
    check(approx(b.maxY,  25.f), "maxY halkanın üst kenarından gelmeli");
}

static void test_scene_bounds_uses_the_real_arc_box_not_the_whole_circle() {
    printf("test_scene_bounds_uses_the_real_arc_box_not_the_whole_circle\n");
    // Merkez (0,0), yarıçap 10, 0°'den 90°'ye çeyrek yay: kutusu [0,10]x[0,10]
    // olmalı — TAM DAİRE kutusu ([-10,10]²) alınsaydı çizim, boşluğa dört kat
    // fazla yer ayırıp gereğinden küçük açılırdı.
    ShapeBox box;
    box.create_arc(0, 0, 10, 0, 0, 10, 2.0f, 1, 1, 1);

    SceneBounds b = Geometry::shapesBounds(box.shapes);
    check(b.valid, "yay için kutu geçerli olmalı");
    check(approx(b.minX, 0.f, 1e-3), "çeyrek yayın minX'i 0 olmalı (-10 DEĞİL)");
    check(approx(b.minY, 0.f, 1e-3), "çeyrek yayın minY'si 0 olmalı (-10 DEĞİL)");
    check(approx(b.maxX, 10.f, 1e-3), "maxX yarıçap kadar");
    check(approx(b.maxY, 10.f, 1e-3), "maxY yarıçap kadar");
}

static void test_scene_bounds_full_circle_arc_spans_all_four_quadrants() {
    printf("test_scene_bounds_full_circle_arc_spans_all_four_quadrants\n");
    ShapeBox box;
    box.create_ring(3, -2, 7, 2.0f, 64, 1, 1, 1);

    SceneBounds b = Geometry::shapesBounds(box.shapes);
    check(approx(b.minX, -4.f), "tam daire: minX = cx - r");
    check(approx(b.maxX, 10.f), "tam daire: maxX = cx + r");
    check(approx(b.minY, -9.f), "tam daire: minY = cy - r");
    check(approx(b.maxY,  5.f), "tam daire: maxY = cy + r");
}

static void test_scene_bounds_degenerate_cases() {
    printf("test_scene_bounds_degenerate_cases\n");
    // Boş çizim: kutu YOK. zoomToFit bu durumda kamerayı hiç oynatmaz.
    ShapeBox empty;
    check(!Geometry::shapesBounds(empty.shapes).valid, "boş çizimde kutu geçersiz olmalı");

    // Tek nokta: kutu geçerli ama SIFIR boyutlu. zoomToFit yalnızca ortalar,
    // yakınlaştırmaya dokunmaz (aksi halde sıfıra bölerdi).
    ShapeBox one;
    one.create_point(7, -3, 1, 1, 1, 5.0f);
    SceneBounds b = Geometry::shapesBounds(one.shapes);
    check(b.valid, "tek noktada kutu geçerli");
    check(approx(b.maxX - b.minX, 0.f) && approx(b.maxY - b.minY, 0.f),
          "tek noktanın kutusu sıfır boyutlu");
    check(approx(b.minX, 7.f) && approx(b.minY, -3.f), "kutu noktanın üstünde");
}

void register_drag_solver() {
    RUN(test_kitchen_sink_with_new_constraint_types);
    RUN(test_underdetermined_does_not_degenerate);
    RUN(test_large_connected_scene_performance);
    RUN(test_large_connected_scene_drag_strict_performance);
    RUN(test_jacobian_coloring_invariant_holds_on_complex_scenes);
    RUN(test_unconstrained_drag_still_follows_finger);
    RUN(test_body_drag_propagates_through_plain_coincidence);
    RUN(test_shrink_preference_does_not_block_legitimate_growth);
    RUN(test_feasible_constraint_not_rejected_for_slow_convergence);
    RUN(test_dragging_attached_joint_slides_shape_rigidly);
    RUN(test_dragging_one_attached_line_does_not_move_the_other);
    RUN(test_dragging_free_end_does_not_move_untouched_shapes);
    RUN(test_welded_partner_still_follows_dragged_grip);
    RUN(test_rejected_drag_frame_changes_nothing);
    RUN(test_gauge_preference_still_holds_unconstrained_end);
    RUN(test_multi_drag_translate_now_solves_constraints);
    RUN(test_out_of_reach_drag_settles_without_reject);
    RUN(test_roberts_approximate_straight_line_drag);
    RUN(test_center_drag_does_not_resize_dragged_circle);
    RUN(test_kitchen_sink_everything_together);
    RUN(test_unsatisfiable_drag_does_not_collapse_line);
    RUN(test_collapse_barrier_allows_legitimate_shrink);
    RUN(test_body_drag_of_attached_line_still_slides_on_rail);
    RUN(test_body_drag_of_free_joined_lines_unchanged);
    RUN(test_drag_guard_does_not_block_underconstrained_shapes);
    RUN(test_solvable_scene_does_not_bend_arc_sweeps);
    RUN(test_scene_bounds_covers_every_shape_type);
    RUN(test_scene_bounds_uses_the_real_arc_box_not_the_whole_circle);
    RUN(test_scene_bounds_full_circle_arc_spans_all_four_quadrants);
    RUN(test_scene_bounds_degenerate_cases);
}
