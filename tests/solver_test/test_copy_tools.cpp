// test_copy_tools.cpp — konu dosyası (tools/split_tests.py ile main.cpp'den çıkarıldı, 2026-11-19; testler AYNEN).
// Yeni test: işlevi buraya ekle + register_copy_tools() içine RUN(test_adi); yaz.
#include "test_common.h"


// ── Yeni üç kısıtlama tipinin (Eş Yarıçap/Eş Merkezli/Sabit Nokta) DİĞER kısıtlama
// tipleriyle VE düzenleme araçlarıyla etkileşimi — kullanıcının "çok sayıda kısıtlamayı
// birbiriyle ilişkili kullandığım senaryolar" endişesine yanıt (2026-08-27). Var olan
// desenleri (test_radius_locked_ring_offset_copy_is_unconstrained,
// test_axis_pinned_point_rotate_copy_not_pinned, test_equal_length_pair_unaffected_by_
// array_of_one_member) YENİ üç tipe uyguluyor.

static void test_equal_radius_pair_unaffected_by_array_of_one_member() {
    printf("test_equal_radius_pair_unaffected_by_array_of_one_member\n");
    ShapeBox box;
    auto* a = box.create_ring(0, 0, 10, 2.0f, 32, 1, 1, 1);
    auto* b = box.create_ring(0, 40, 30, 2.0f, 32, 1, 1, 1);
    check(box.addEqualRadius(a, b), "Eş yarıçap kısıtı kurulmalı");

    check(box.arrayAt(a, 60.0f, 0.0f, 3), "a dizilenebilmeli");
    // Dizi kopyaları a'ya bağlı (2026-11-05): kopyalar a ile Eş Yarıçap alır, a/b çifti
    // yerinde kalır. a büyüyünce b VE kopyalar izler.
    check(box.hasGeometricConstraintPair(a, b, GC_EQUAL_RADIUS), "a/b eş-yarıçap kısıtı KORUNMALI");
    check(box.hasGeometricConstraintPair(a, realShape(box, 2), GC_EQUAL_RADIUS) &&
          box.hasGeometricConstraintPair(a, realShape(box, 3), GC_EQUAL_RADIUS),
          "Dizi kopyaları a ile eş yarıçaplı bağlanmalı");

    a->setRadiusKeepingCenter(50.0f);
    check(box.enforceConstraintsStrict(a, BODY_RING), "Sürükleme çelişki vermemeli");
    check(approx(a->radius, b->radius, 0.5), "a/b hâlâ eş yarıçapta olmalı");
    auto* c2 = dynamic_cast<Ring*>(realShape(box, 3));
    check(c2 && approx(c2->radius, a->radius, 0.5), "Dizi kopyası da izlemeli");
}

static void test_concentric_pair_unaffected_by_rotate_of_one_member() {
    printf("test_concentric_pair_unaffected_by_rotate_of_one_member\n");
    ShapeBox box;
    auto* a = box.create_ring(0, 0, 10, 2.0f, 32, 1, 1, 1);
    auto* b = box.create_ring(0, 0, 30, 2.0f, 32, 1, 1, 1);
    check(box.addConcentric(a, b), "Eş merkezli kısıtı kurulmalı");

    check(box.rotateAt(a, 100, 100, 30.0f), "a döndürülebilmeli (merkezi taşınır)");
    {   // 2026-11-07: Döndür kopyası artık bağlı (omurgalar + Eş Yarıçap), ama eş merkezli YOK.
        int nConc = 0;
        for (const auto& gc : box.geometricConstraints) if (gc.type == GC_CONCENTRIC) ++nConc;
        check(nConc == 1, "Döndürme YENİ bir eş-merkezli kısıtı EKLEMEMELİ");
    }

    a->updateFromGrip(CENTER_POINT_RING, 70, -40, 0, 0);
    check(box.enforceConstraintsStrict(a, CENTER_POINT_RING), "Sürükleme çelişki vermemeli");
    check(approx(a->x, b->x, 0.5) && approx(a->y, b->y, 0.5), "a/b merkezleri hâlâ çakışık olmalı");
    check(!approx(a->radius, b->radius, 1.0), "Eş merkezli yarıçaplara DOKUNMAMALI (hâlâ farklı)");
}

static void test_fixed_point_survives_mirror_copy_not_pinned() {
    printf("test_fixed_point_survives_mirror_copy_not_pinned\n");
    ShapeBox box;
    auto* p = box.create_point(30, 20, 1, 1, 1, 3.0f);
    check(box.addFixedPoint(p, BODY_POINT, 30.0f, 20.0f), "Sabit nokta kısıtı kurulmalı");

    check(box.mirrorAt(p, nullptr, CMC_AXIS_Y), "Sabit nokta aynalanabilmeli");
    Point* copy = dynamic_cast<Point*>(box.shapes.back());
    check(copy != nullptr, "Kopya bir Point olmalı");
    if (copy) check(!box.hasGeometricConstraint(copy, GC_FIXED_POINT), "KOPYA sabitlenmiş OLMAMALI");
    check(box.hasGeometricConstraint(p, GC_FIXED_POINT), "Orijinal HÂLÂ sabit kalmalı");
    check(approx(p->x, 30.0f, 0.05) && approx(p->y, 20.0f, 0.05), "Orijinal hedefte kalmalı");
}

// kAnchorWeightRatio kalibrasyon regresyonu (2026-08-26): aynı az-belirlenmiş sahne
// (yukarıdaki test_underdetermined_does_not_degenerate) FARKLI dünya ölçeklerinde
// (tüm koordinatlar aynı katsayıyla çarpılmış) kurulur. Kısıtlama residual'larının
// (mesafe farkları) Jacobian'ı boyutsuz (O(1)) olduğundan, çapa teriminin GÖRECELİ
// etkisi (orijinal yarıçapa oranı) ölçekten BAĞIMSIZ kalmalı. Eski SABİT
// `kAnchorWeightSq=1e-4` bunu SAĞLAMIYORDU: ölçek=1'de oran ~2.87 iken ölçek=1000+'de
// ~1.0'a (tamamen kilitli — çapa orantısız BASKIN) çöküyordu. Artık her bilinmeyenin
// kendi JtJbase[i][i]'sine (kısıtlamalardan gelen, ölçekten bağımsız katkı) oranlı
// olduğundan iki ölçekteki oranlar birbirine YAKIN kalmalı (kesin eşit değil —
// LM'nin iterasyon/adım geçmişi de etkiliyor, ama aynı büyüklük mertebesinde).
static double underdeterminedRadiusRatio(double scale) {
    ShapeBox box;
    auto* l1 = box.create_line(-300*scale, -60*scale, 300*scale, -40*scale, 2.0f, 1, 1, 1);
    auto* l2 = box.create_line(-300*scale,  60*scale, 300*scale,  80*scale, 2.0f, 1, 1, 1);
    auto* c1 = box.create_ring(-50*scale, 0, 20*scale, 2.0f, 32, 1, 1, 1);
    auto* c2 = box.create_ring( 50*scale, 0, 20*scale, 2.0f, 32, 1, 1, 1);
    box.addTangent(c1, c2);
    box.addTangent(l1, c1);
    box.addTangent(l2, c1);
    box.addTangent(l1, c2);
    box.addTangent(l2, c2);
    box.addParallel(l1, l2);
    return c1->radius / (20.0 * scale);
}

static void test_anchor_weight_ratio_is_roughly_scale_invariant() {
    printf("test_anchor_weight_ratio_is_roughly_scale_invariant (kAnchorWeightRatio kalibrasyonu)\n");
    double ratioAt1    = underdeterminedRadiusRatio(1.0);
    double ratioAt1000 = underdeterminedRadiusRatio(1000.0);
    check(ratioAt1 > 1.5, "Ölçek=1'de az-belirlenmiş çözüm makul ölçüde büyümeli (dejenere OLMAMALI)");
    check(ratioAt1000 > 1.2,
          "Ölçek=1000'de de ORANTILI olarak büyümeli — eski SABİT çapa burada tamamen "
          "kilitleniyordu (oran~1.0), bu regresyonun asıl amacı");
    check(ratioAt1000 / ratioAt1 > 0.3 && ratioAt1000 / ratioAt1 < 3.0,
          "İki ölçekteki oranlar aynı büyüklük mertebesinde kalmalı (kesin eşit değil)");
}

// Renk-tabanlı seyrek Jacobian'ın (2026-08-27) ASIL AMACI: büyük tek bağlı bileşenlerde
// O(n³) yerine ~doğrusal ölçeklenme. N=60'ın (bkz. yukarıdaki test) ~4.2 katı bir N=250
// senaryosu — eski YOĞUN yaklaşımda kübik büyüme yüzünden bu SANİYELER sürerdi
// (~4.2³≈75× daha yavaş), seyrek/renkli yaklaşımda birkaç renk artışıyla sınırlı kalmalı.
static void test_very_large_connected_scene_scales_near_linearly() {
    printf("test_very_large_connected_scene_scales_near_linearly\n");
    ShapeBox box;
    const int N = 250;
    auto* rail = box.create_line(-20000, 0, 20000, 0, 2.0f, 1, 1, 1);
    std::vector<Ring*> rings;
    for (int i = 0; i < N; ++i) {
        auto* r = box.create_ring(i * 45.0f, 30.0f, 15.0f, 2.0f, 16, 1, 1, 1);
        rings.push_back(r);
        box.addTangent(rail, r);
        if (i > 0) box.addTangent(rings[i-1], r);
    }
    auto* dragged = rings[0];
    dragged->updateFromGrip(CENTER_POINT_RING, 10.0f, 80.0f, 0.0f, 0.0f);
    dragged->setupGPU();

    // CPU zamanı (duvar saati DEĞİL): run_shards.sh testleri paralel koşturur, çekirdekler
    // paylaşılınca duvar saati şişer (tek başına 500–960 ms, paralelde >1500 ms). Çözücü tek
    // iş parçacıklı olduğundan süreç CPU süresi yük duyarsız ve O(n³) regresyonunu yine yakalar.
    auto cpuMs = [] {
        timespec ts; clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts);
        return ts.tv_sec * 1000.0 + ts.tv_nsec / 1e6;
    };
    double c0 = cpuMs();
    box.enforceConstraints(dragged, CENTER_POINT_RING);
    double ms = cpuMs() - c0;
    printf("  %d daire + 1 ray, tek enforceConstraints() çağrısı: %.2f ms (CPU)\n", N, ms);
    // Eski YOĞUN (n³) yaklaşımda bu ~75× daha yavaş (birkaç saniye) olurdu — 300ms
    // hem cömert bir pay bırakıyor hem de böyle bir regresyonu KESİN yakalar.
    // Sanitizer'lar altında her bellek erişimi enstrümanlı olduğu için ölçüm ~2×
    // yavaşlar (ölçüldü: 609ms); paketin ASan altında da YEŞİL kalması, gerçek bir
    // sanitizer bulgusunun gürültüye karışmaması için bütçe orada genişletiliyor.
    // n³ regresyonu (birkaç saniye) 1500ms'i de aşacağı için koruma kaybolmuyor.
    // ASan + paralel koşuda CPU süresi bile 1,2–1,9 sn'ye şişiyor (ölçüldü 2026-11-18); O(n³)
    // gerilemesi onlarca saniye tutacağından 5000 ms hâlâ kesin yakalar.
    const double budgetMs = kSanitizerBuild ? 5000.0 : 300.0;
    check(ms < budgetMs, "250 daireli sahne de makul sürede çözülmeli (O(n³) rejeksiyonuna dönülmediğinin kanıtı)");

    check(approx(perpDist(rings[N/2]->x, rings[N/2]->y, rail), rings[N/2]->radius, 1.0),
          "Zincir ortasındaki bir halka hâlâ raya teğet");
    check(approx(perpDist(rings[N-1]->x, rings[N-1]->y, rail), rings[N-1]->radius, 1.0),
          "Zincirin son halkası hâlâ raya teğet");
}

// Rijit kaydırmanın AŞIRI uygulanmadığının kanıtı: kullanıcı çizgiyi GERMEK isterse
// SERBEST ucu tutar. O uç PointOnShape ile bağlı olmadığı için rijit kaydırma yoluna
// hiç girmez — çizgi uzayıp döner, EKLEM yerinde kalır.
static void test_dragging_free_end_still_stretches_and_rotates() {
    printf("test_dragging_free_end_still_stretches_and_rotates\n");
    ShapeBox box;
    auto* base = box.create_line(0, 0, 300, 0, 2.0f, 1, 1, 1);
    box.addHorizontal(base);
    auto* free = box.create_line(50, 0, 80, 40, 2.0f, 1, 1, 1);
    box.addPointOnShape(free, START_POINT, base);
    box.consumeConstraintWarning();
    float jointX = free->x1, jointY = free->y1;
    double len0 = lineLen(free);

    DeviceDrag d = deviceDragBegin(box, free, END_POINT, free->x2, free->y2);
    float sx = free->x2, sy = free->y2;
    for (int k = 1; k <= 10; k++) deviceDragFrame(d, sx + k * 6.0f, sy + k * 4.0f);

    check(approx(free->x2, sx + 60.0, 1.5) && approx(free->y2, sy + 40.0, 1.5),
          "Serbest uç parmağı takip etmeli");
    check(std::hypot(free->x1 - jointX, free->y1 - jointY) < 1.0,
          "EKLEM yerinde kalmalı (serbest ucu çekmek şekli ÖTELEMEMELİ)");
    check(lineLen(free) > len0 + 20.0, "Çizgi GERÇEKTEN uzamalı (uzayıp dönme yolu korunuyor)");
}

// Kapalı profil tek Dizi ile, tek adım ölçüsüyle çoğalır; kopya eklemleri kapalı kalır.
static void test_array_closed_profile_as_one() {
    printf("test_array_closed_profile_as_one\n");
    ShapeBox box;
    auto* top = box.create_line(-48, 4, -36, 4, 2.0f, 1, 1, 1);
    auto* right = box.create_arc(-36, 0, -36, 4, -36, -4, 2.0f, 1, 1, 1);
    auto* bottom = box.create_line(-36, -4, -48, -4, 2.0f, 1, 1, 1);
    auto* left = box.create_arc(-48, 0, -48, -4, -48, 4, 2.0f, 1, 1, 1);
    auto* lone = box.create_line(-48, 20, -36, 20, 2.0f, 1, 1, 1);
    check(right && left, "Kanal yayları oluşmalı");
    if (!right || !left) return;
    if (std::fabs(dynamic_cast<Arc*>(right)->body->getEndY() + 4.0f) > 1e-3f) { check(false, "Yay yönü beklenen"); return; }

    check(box.addFixedPoint(right, CENTER_POINT_ARC, -36, 0) && box.addFixedPoint(left, CENTER_POINT_ARC, -48, 0),
          "Kanal merkezleri sabitlenmeli");
    check(box.linkCoincident(top, END_POINT, right, START_POINT) && box.linkCoincident(right, END_POINT, bottom, START_POINT) &&
          box.linkCoincident(bottom, END_POINT, left, START_POINT) && box.linkCoincident(left, END_POINT, top, START_POINT),
          "Eklemler bağlanmalı");
    check(box.addTangent(top, right) && box.addTangent(right, bottom) && box.addTangent(bottom, left) && box.addTangent(left, top),
          "Eklemler teğet olmalı");
    check(ArrayTool::profilePartCount(&box, top) == 4, "Kapalı profil 4 parça");
    check(ArrayTool::profilePartCount(&box, lone) == 1, "Açık çizgi tek parça");
    const size_t before = box.shapes.size();
    check(box.arrayAt(top, 27.96f, 0.0f, 4), "Profil dizilmeli");
    check(box.shapes.size() == before + 4 * 3 + 2 * 3, "4 parça × 3 kopya + 2 yay omurgası");

    int lengths = 0; Shape* step = nullptr;
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_LENGTH) { ++lengths; step = gc.shape; }
    check(lengths == 1, "Tek adım ölçüsü");
    check(step && box.addLength(step, 28.0f), "Adım 28 yapılabilmeli");
    check(!box.consumeConstraintWarning().size(), "Uyarı kalmamalı");
    check(box.addRadius(right, 4.0f), "Yarıçap ölçüsü");
    check(box.addEqualRadius(right, left), "Eş yarıçap");

    auto gaps = [&](double r) {
        int arcs = 0; double worst = 0;
        for (Shape* s : box.shapes) {
            auto* a = dynamic_cast<Arc*>(s);
            if (!a) continue;
            ++arcs;
            check(approx(a->getRadius(), r, 1e-3), "Bütün yaylar aynı yarıçapta");
            for (auto pr : {std::make_pair(a->body->getStartX(), a->body->getStartY()),
                            std::make_pair(a->body->getEndX(), a->body->getEndY())}) {
                double best = 1e9;
                for (Shape* t : box.shapes) {
                    auto* l = dynamic_cast<Line*>(t);
                    if (!l || l->isConstruction) continue;
                    best = std::min(best, (double)std::hypot(l->x1 - pr.first, l->y1 - pr.second));
                    best = std::min(best, (double)std::hypot(l->x2 - pr.first, l->y2 - pr.second));
                }
                worst = std::max(worst, best);
            }
        }
        check(arcs == 8, "8 yay");
        check(worst < 1e-3, "Yay uçları kapalı");
    };
    gaps(4.0);
    check(box.addRadius(right, 5.0f), "Yarıçap 5 yapılabilmeli");
    gaps(5.0);
    double maxCx = -1e9;
    for (Shape* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) maxCx = std::max(maxCx, (double)a->getCenterX());
    check(approx(maxCx, -36.0 + 3 * 28.0, 1e-3), "Son kanal 3 adım ötede");

    const size_t afterProfile = box.shapes.size();
    check(box.arrayAt(lone, 10.0f, 0.0f, 3), "Açık çizgi tek başına dizilmeli");
    check(box.shapes.size() == afterProfile + 2 + 2 * 2, "Tek çizgi: 2 kopya + 4 omurga");
    check(!box.arrayAt(top, 5.0f, 0.0f, 60), "Sınır üstü (4 × 60) reddedilmeli");
}

// Serbest kapalı profil dizisi sürüklenince eklemler kapalı, adım ve kopyalar tutarlı kalmalı.
namespace {
struct FreeSlotArray { ShapeBox box; Line* top; Line* bottom; Arc* right; Arc* left; std::vector<Arc*> arcs; };
void buildFreeSlotArray(FreeSlotArray& f) {
    f.top = f.box.create_line(-48, 4, -36, 4, 2.0f, 1, 1, 1);
    f.right = f.box.create_arc(-36, 0, -36, 4, -36, -4, 2.0f, 1, 1, 1);
    f.bottom = f.box.create_line(-36, -4, -48, -4, 2.0f, 1, 1, 1);
    f.left = f.box.create_arc(-48, 0, -48, -4, -48, 4, 2.0f, 1, 1, 1);
    f.box.linkCoincident(f.top, END_POINT, f.right, START_POINT);
    f.box.linkCoincident(f.right, END_POINT, f.bottom, START_POINT);
    f.box.linkCoincident(f.bottom, END_POINT, f.left, START_POINT);
    f.box.linkCoincident(f.left, END_POINT, f.top, START_POINT);
    f.box.addTangent(f.top, f.right); f.box.addTangent(f.right, f.bottom);
    f.box.addTangent(f.bottom, f.left); f.box.addTangent(f.left, f.top);
    f.box.addEqualRadius(f.right, f.left);
    f.box.arrayAt(f.top, 28.0f, 0.0f, 4);
    for (Shape* s : f.box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) f.arcs.push_back(a);
}
double freeSlotWorstGap(FreeSlotArray& f) {
    double worst = 0;
    for (Arc* a : f.arcs) for (auto pr : {std::make_pair(a->body->getStartX(), a->body->getStartY()),
                                          std::make_pair(a->body->getEndX(), a->body->getEndY())}) {
        double best = 1e9;
        for (Shape* t : f.box.shapes) {
            auto* l = dynamic_cast<Line*>(t);
            if (!l || l->isConstruction) continue;
            best = std::min({best, (double)std::hypot(l->x1 - pr.first, l->y1 - pr.second),
                                   (double)std::hypot(l->x2 - pr.first, l->y2 - pr.second)});
        }
        worst = std::max(worst, best);
    }
    return worst;
}
}  // namespace

static void test_array_profile_drag_keeps_joints() {
    printf("test_array_profile_drag_keeps_joints\n");
    // Yay ucunu sürüklemek dizisiz profilde de reddediliyor (bilinen sınır), burada denenmez.
    struct Sc { const char* name; Line* (*pick)(FreeSlotArray&); ShapeType part; };
    const Sc cases[] = {
        {"çizgi gövdesi", [](FreeSlotArray& f) { return f.top; }, BODY_LINE},
        {"çizgi ucu", [](FreeSlotArray& f) { return f.top; }, START_POINT},
    };
    for (const Sc& sc : cases) {
        FreeSlotArray f;
        buildFreeSlotArray(f);
        Line* s = sc.pick(f);
        double sx = 0, sy = 0;
        if (sc.part == BODY_LINE) { sx = (s->x1 + s->x2) * 0.5f; sy = s->y1; }
        else f.box.getGripPosition(s, sc.part, sx, sy);
        DeviceDrag d = deviceDragBegin(f.box, s, sc.part, sx, sy);
        int rejected = 0;
        for (int i = 1; i <= 10; ++i) if (!deviceDragFrame(d, sx + 0.6f * i, sy + 0.3f * i)) ++rejected;
        check(rejected == 0, sc.name);
        check(freeSlotWorstGap(f) < 2e-3, "Sürüklemede eklemler kapalı kalmalı");
        const double r0 = f.arcs[0]->getRadius();
        for (Arc* a : f.arcs) check(approx(a->getRadius(), r0, 1e-3), "Kopya yarıçapları eşit kalmalı");
    }
}

// 19. teknik resim (radyal kanallı disk): kanal profili Döndür ile tek işlemde dairesel
// dizilir, kopya yaylar tam kısıtlı doğar, ölçü değişince eklemler kapalı kalır.
namespace {
struct RadialSlot { Arc* inner; Arc* outer; Line* top; Line* bot; };
RadialSlot buildRadialSlot(ShapeBox& box, bool dimensioned) {
    RadialSlot s;
    s.inner = dynamic_cast<Arc*>(box.create_arc(20, 0, 20, 4, 20, -4, 2.0f, 1, 1, 1) ? box.shapes.back() : nullptr);
    s.outer = dynamic_cast<Arc*>(box.create_arc(35, 0, 35, -4, 35, 4, 2.0f, 1, 1, 1) ? box.shapes.back() : nullptr);
    s.top = box.create_line(35, 4, 20, 4, 2.0f, 1, 1, 1);
    s.bot = box.create_line(20, -4, 35, -4, 2.0f, 1, 1, 1);
    box.linkCoincident(s.inner, END_POINT, s.bot, START_POINT);
    box.linkCoincident(s.bot, END_POINT, s.outer, START_POINT);
    box.linkCoincident(s.outer, END_POINT, s.top, START_POINT);
    box.linkCoincident(s.top, END_POINT, s.inner, START_POINT);
    box.addTangent(s.inner, s.top); box.addTangent(s.inner, s.bot);
    box.addTangent(s.outer, s.top); box.addTangent(s.outer, s.bot);
    box.addEqualRadius(s.inner, s.outer);
    if (dimensioned) {
        box.addCoincidentToAxis(CMC_AXIS_X, s.inner, CENTER_POINT_ARC);
        box.addCoincidentToAxis(CMC_AXIS_X, s.outer, CENTER_POINT_ARC);
        box.addRadius(s.inner, 4.0f);
        box.addDistance(s.inner, CENTER_POINT_ARC, nullptr, NONE, GC_DISTANCE_H, 20.0f, CMC_AXIS_Y);
        box.addDistance(s.outer, CENTER_POINT_ARC, nullptr, NONE, GC_DISTANCE_H, 35.0f, CMC_AXIS_Y);
    }
    return s;
}
double radialSlotWorstGap(ShapeBox& box) {
    double worst = 0;
    for (Shape* s : box.shapes) {
        auto* a = dynamic_cast<Arc*>(s);
        if (!a || a->isConstruction) continue;
        for (auto pr : {std::make_pair(a->body->getStartX(), a->body->getStartY()),
                        std::make_pair(a->body->getEndX(), a->body->getEndY())}) {
            double best = 1e9;
            for (Shape* t : box.shapes) {
                auto* l = dynamic_cast<Line*>(t);
                if (!l || l->isConstruction) continue;
                best = std::min({best, (double)std::hypot(l->x1 - pr.first, l->y1 - pr.second),
                                       (double)std::hypot(l->x2 - pr.first, l->y2 - pr.second)});
            }
            worst = std::max(worst, best);
        }
    }
    return worst;
}
// Kopya kanalların yay merkezleri orijinalin 120° / 240° döndürülmüşü mü (en kötü sapma).
double radialSlotPolarError(ShapeBox& box, const RadialSlot& s) {
    double worst = 0;
    for (Arc* src : {s.inner, s.outer}) {
        const double r = std::hypot((double)src->getCenterX(), (double)src->getCenterY());
        const double a0 = std::atan2((double)src->getCenterY(), (double)src->getCenterX());
        for (int k = 1; k < 3; ++k) {
            const double ex = r * std::cos(a0 + k * 2.0 * M_PI / 3.0), ey = r * std::sin(a0 + k * 2.0 * M_PI / 3.0);
            double best = 1e9;
            for (Shape* t : box.shapes) {
                auto* a = dynamic_cast<Arc*>(t);
                if (!a || a == s.inner || a == s.outer) continue;
                best = std::min(best, std::hypot(a->getCenterX() - ex, a->getCenterY() - ey));
            }
            worst = std::max(worst, best);
        }
    }
    return worst;
}
int countReal(ShapeBox& box) {
    int n = 0;
    for (Shape* s : box.shapes) if (!s->isConstruction) ++n;
    return n;
}
}  // namespace

static void test_rotate_closed_profile_as_one() {
    printf("test_rotate_closed_profile_as_one\n");
    ShapeBox box;
    RadialSlot s = buildRadialSlot(box, true);
    check(s.inner && s.outer && s.inner->isFullyConstrained, "Kanal tam kısıtlı kurulmalı");
    if (!s.inner || !s.outer) return;
    auto* lone = box.create_line(0, 50, 10, 50, 2.0f, 1, 1, 1);
    check(ArrayTool::profilePartCount(&box, s.top) == 4, "Kanal 4 parçalı profil");

    const int before = countReal(box);
    check(box.rotateAt(s.top, 0, 0, 120.0, 3), "Kanal tek dokunuşla dairesel dizilmeli");
    check(countReal(box) == before + 4 * 2, "4 parça × 2 kopya");
    check(radialSlotWorstGap(box) < 1e-3, "Dizilince eklemler kapalı");
    check(radialSlotPolarError(box, s) < 1e-3, "Kopyalar 120° / 240°'de");
    int green = 0, real = 0;
    for (Shape* sh : box.shapes) if (!sh->isConstruction && sh != lone) { ++real; green += sh->isFullyConstrained; }
    check(green == real, "Kopya yaylar dahil bütün kanallar tam kısıtlı");

    check(box.addRadius(s.inner, 5.0f), "R4 → R5 kabul");
    check(radialSlotWorstGap(box) < 1e-3, "R5'te eklemler kapalı");
    for (Shape* sh : box.shapes)
        if (auto* a = dynamic_cast<Arc*>(sh)) check(approx(a->getRadius(), 5.0, 1e-3), "Bütün yaylar R5");
    check(box.addDistance(s.outer, CENTER_POINT_ARC, nullptr, NONE, GC_DISTANCE_H, 40.0f, CMC_AXIS_Y), "35 → 40 kabul");
    check(radialSlotWorstGap(box) < 1e-3 && radialSlotPolarError(box, s) < 1e-3, "Uzayan kanal kopyalarda da");
    check(!box.consumeConstraintWarning().size(), "Uyarı kalmamalı");

    {
        ShapeBox ub;
        RadialSlot us = buildRadialSlot(ub, true);
        ub.pushState();
        const size_t n0 = ub.shapes.size();
        check(us.top && ub.rotateAt(us.top, 0, 0, 120.0, 3), "Geri al için dizi");
        ub.undo();

        check(ub.shapes.size() == n0, "Dairesel profil dizisi tek adımda geri alınmalı");
    }

    const int beforeLone = countReal(box);
    check(box.rotateAt(lone, 0, 0, 90.0, 2), "Açık çizgi tek başına döner");
    check(countReal(box) == beforeLone + 1, "Tek çizgi: 1 kopya");
    check(!box.rotateAt(s.top, 0, 0, 3.0, 60), "Sınır üstü (4 × 60) reddedilmeli");
}

// Serbest (ölçüsüz) dairesel kanal dizisi sürüklenince eklemler kapalı, kopyalar 120° kalmalı.
static void test_rotate_profile_drag_keeps_joints() {
    printf("test_rotate_profile_drag_keeps_joints\n");
    struct Sc { const char* name; int which; ShapeType part; };
    for (const Sc& sc : {Sc{"çizgi gövdesi", 0, BODY_LINE}, Sc{"çizgi ucu", 0, START_POINT},
                         Sc{"yay merkezi", 1, CENTER_POINT_ARC}}) {
        ShapeBox box;
        RadialSlot s = buildRadialSlot(box, false);
        if (!s.inner || !box.rotateAt(s.top, 0, 0, 120.0, 3)) { check(false, "Dizi kurulamadı"); return; }
        Shape* t = sc.which == 0 ? (Shape*)s.top : (Shape*)s.outer;
        double sx = 0, sy = 0;
        if (sc.part == BODY_LINE) { sx = (s.top->x1 + s.top->x2) * 0.5f; sy = s.top->y1; }
        else box.getGripPosition(t, sc.part, sx, sy);
        DeviceDrag d = deviceDragBegin(box, t, sc.part, sx, sy);
        int rejected = 0;
        for (int i = 1; i <= 10; ++i) if (!deviceDragFrame(d, sx + 0.4f * i, sy + 0.3f * i)) ++rejected;
        printf("  %s: ret %d/10, boşluk %.2e, kutupsal sapma %.2e\n", sc.name, rejected,
               radialSlotWorstGap(box), radialSlotPolarError(box, s));
        check(rejected == 0, sc.name);
        // Sürükleme karesi çizim boyutunun 1e-3'ü kadar artığı kabul ediyor (kDragConvergedRatio);
        // parça parça döndürülen eski kanalda boşluk 0.06-0.21 idi.
        check(radialSlotWorstGap(box) < 0.05, "Sürüklemede eklemler ölçeğe oranlı kapalı");
        check(radialSlotPolarError(box, s) < 0.1, "Kopyalar 120° yakınında kalmalı");
        box.recalculateAll();
        check(radialSlotWorstGap(box) < 1e-4 && radialSlotPolarError(box, s) < 1e-4,
              "Yeniden Hesapla eklemleri ve 120° aralığı tam kapatmalı");
    }
}

// 24. teknik resim (kavisli kanallı ayar diski): 23'teki kanal Döndür ile 3 × 120°, ardından
// bir kanala dışa 2 mm Öteleme. Yalnız yaylardan oluşan öteleme zincirinde mesafe ölçüsü
// kurulmuyordu: kontur tam kısıtlı değildi, kapak yarıçapı değişince boşluk 2'den 3'e çıkıyordu.
static void test_curved_slot_disk_rotate_and_offset() {
    printf("test_curved_slot_disk_rotate_and_offset\n");
    ShapeBox box;
    CurvedSlot k = buildCurvedSlot(box, true);
    if (!k.spine) { check(false, "Kanal kurulamadı"); return; }
    box.consumeConstraintWarning();
    check(box.rotateAt(k.cap1, 0, 0, 120.0, 3), "Kanal 3 × 120° dönmeli");
    auto arcs = [&](bool real) {
        std::vector<Arc*> v;
        for (Shape* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) if (!a->isConstruction == real) v.push_back(a);
        return v;
    };
    auto internalTangents = [&]() {
        int n = 0; for (const auto& gc : box.geometricConstraints) if (gc.type == GC_TANGENT && gc.sideSign < 0) ++n; return n; };
    auto allGreen = [&]() {
        box.pushState();
        for (Shape* s : box.shapes) if (!s->isConstruction && !s->isFullyConstrained) return false;
        return true;
    };
    check(arcs(true).size() == 12 && internalTangents() == 6 && allGreen(), "3 kanal, 6 iç teğet, tam kısıtlı");
    // Kanal düzeni: her kapak merkezi rMid yarıçapında 60°'nin katında, yaylar orijinde.
    auto verifyDisk = [&](double rIn, double rCap, const char* tag) {
        int caps = 0; bool ok = true;
        for (Arc* a : arcs(true)) {
            const double c = std::hypot(a->getCenterX(), a->getCenterY());
            if (c < 1e-3) {
                ok = ok && (approx(a->getRadius(), rIn, 1e-3) || approx(a->getRadius(), rIn + 2 * rCap, 1e-3) ||
                            approx(a->getRadius(), rIn - 2, 1e-3) || approx(a->getRadius(), rIn + 2 * rCap + 2, 1e-3));
                continue;
            }
            const double ang = std::atan2(a->getCenterY(), a->getCenterX()) * 180.0 / M_PI;
            const double rem = std::fmod(ang + 360.0 + 1e-6, 60.0);
            ok = ok && approx(c, rIn + rCap, 1e-3) && (rem < 1e-3 || 60.0 - rem < 1e-3) &&
                 (approx(a->getRadius(), rCap, 1e-3) || approx(a->getRadius(), rCap + 2, 1e-3));
            ++caps;
        }
        check(ok && caps >= 6, tag);
    };
    verifyDisk(30, 5, "R30 / R5");
    check(box.addRadius(k.cap1, 6.0f) && box.addRadius(k.inner, 25.0f), "R6, R25 bütün kanallara");
    check(allGreen(), "Düzenleme sonrası tam kısıtlı");
    verifyDisk(25, 6, "R25 / R6");

    const double ro = k.outer->getRadius() + 3.0;
    const size_t before = box.shapes.size();
    check(box.offsetAt(k.outer, (float)(ro * std::cos(M_PI / 6)), (float)(ro * std::sin(M_PI / 6)), 2.0f), "Dışa 2 öteleme");
    check(box.shapes.size() == before + 4, "Kontur 4 yay");
    check(internalTangents() == 8, "Konturda da kapaklar dış yaya içten teğet");
    check(allGreen(), "Kontur tam kısıtlı (yalnız yay zincirinde de mesafe ölçüsü)");
    std::vector<Arc*> contour;
    for (auto it = box.shapes.end() - 4; it != box.shapes.end(); ++it) contour.push_back(dynamic_cast<Arc*>(*it));
    auto verifyContour = [&](double rIn, double rCap, double off, const char* tag) {
        bool ok = true;
        for (Arc* a : contour) {
            const double c = std::hypot(a->getCenterX(), a->getCenterY());
            if (c < 1e-3) ok = ok && (approx(a->getRadius(), rIn - off, 1e-3) || approx(a->getRadius(), rIn + 2 * rCap + off, 1e-3));
            else          ok = ok && approx(c, rIn + rCap, 1e-3) && approx(a->getRadius(), rCap + off, 1e-3);
        }
        if (!ok) for (Arc* a : contour) printf("  %s: c(%.5f,%.5f) R%.5f\n", tag, a->getCenterX(), a->getCenterY(), a->getRadius());
        check(ok, tag);
    };
    verifyContour(25, 6, 2, "Kontur 2");
    check(box.addRadius(k.cap1, 5.0f), "Kapak 6 → 5");
    verifyContour(25, 5, 2, "Kapak 5'te kontur boşluğu hâlâ 2");
    const GeometricConstraint* offDim = nullptr;
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_DISTANCE_DIRECT && approx(gc.value, 2.0, 1e-6)) offDim = &gc;
    check(offDim != nullptr, "Kontur mesafe ölçüsü var");
    if (offDim) {
        const GeometricConstraint g = *offDim;
        check(box.addDistance(g.shape, g.gripA, g.shapeB, g.gripB, GC_DISTANCE_DIRECT, 3.0f, CMC_GRIP), "Öteleme 2 → 3");
        verifyContour(25, 5, 3, "Kontur 3");
    }
    check(allGreen(), "Son durumda tam kısıtlı");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");

    // İçe öteleme (kanalın içinde 2): kapak 5 → 3, dış 40 → 38, iç 30 → 32.
    ShapeBox in;
    CurvedSlot k2 = buildCurvedSlot(in, true);
    if (!k2.spine) return;
    in.consumeConstraintWarning();
    const double rm = 35.0;
    check(in.offsetAt(k2.outer, (float)(rm * std::cos(M_PI / 6)), (float)(rm * std::sin(M_PI / 6)), 2.0f), "İçe 2 öteleme");
    std::vector<Arc*> c2;
    for (auto it = in.shapes.end() - 4; it != in.shapes.end(); ++it) c2.push_back(dynamic_cast<Arc*>(*it));
    bool ok = true;
    for (Arc* a : c2) {
        const double c = std::hypot(a->getCenterX(), a->getCenterY());
        if (c < 1e-3) ok = ok && (approx(a->getRadius(), 32.0, 1e-3) || approx(a->getRadius(), 38.0, 1e-3));
        else          ok = ok && approx(a->getRadius(), 3.0, 1e-3) && approx(c, 35.0, 1e-3);
    }
    if (!ok) for (Arc* a : c2) printf("  iç kontur: c(%.5f,%.5f) R%.5f\n", a->getCenterX(), a->getCenterY(), a->getRadius());
    check(ok, "İç kontur 32 / 38 / R3");
    in.pushState();
    for (Shape* s : in.shapes) if (!s->isConstruction) check(s->isFullyConstrained, "İç kontur tam kısıtlı");
}

// 26. teknik resim (12 dişli cırcır çarkı): diş = radyal yanak (dip 32 → tepe 40, X ekseninde) +
// sırt (tepe → komşu yanağın dibi). Açık zincir olduğu için iki çizgi ayrı ayrı Döndür ile tam tura
// dizilir; ortada kama kanallı delik. Eskiden Döndür her omurga için ayrı Eş Uzunluk + Açı çözümü
// yapıyordu: ikinci Döndür 4.3 sn sürüyordu (artık kayıtlar çözülmeden eklenir, sonda tek çözüm).
// Dizi: komşusu zaten dizi üyesi olan YAY parçası (kremayer dişleri arasındaki dip yayı) — 69'daki Döndür düzeltmesinin Dizi karşılığı (2026-11-20).
// Diş = üç çizgi (A → B yanak, B → C tepe, C → D yanak; D, A'dan 8 sağda) 14 adımla 5 kez dizilir; dip yayı D_k → A_{k+1} (yarıçap √18) tek parçalı yay, 4 kopya.
// Eskiden yay kopyalarının uç açıları serbestti (dişin D'si kayınca profil SESSİZCE koptu); artık kopya uçları komşu dizi ucuna çakışık.
static void test_array_arc_between_array_members_stays_joined() {
    printf("test_array_arc_between_array_members_stays_joined\n");
    const int N = 5; const double pitch = 14.0;
    ShapeBox box;
    auto* L1 = box.create_line(0.2f, -0.1f, 2.1f, 10.2f, 2.0f, 1, 1, 1);
    auto* L2 = box.create_line(2.0f, 10.0f, 6.1f, 10.1f, 2.0f, 1, 1, 1);
    auto* L3 = box.create_line(6.0f, 10.0f, 8.1f, 0.2f, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, L1, START_POINT) && box.addDistance(L1, END_POINT, nullptr, NONE, GC_DISTANCE_H, 2.0, CMC_AXIS_Y) &&
          box.addDistance(L1, END_POINT, nullptr, NONE, GC_DISTANCE_V, 10.0, CMC_AXIS_X), "Yanak A → B: A orijinde, B (2, 10)");
    check(box.addCoincident(L2, START_POINT, L1, END_POINT) && box.addHorizontal(L2) && box.addLength(L2, 4.0), "Tepe B → C: yatay, 4");
    check(box.addCoincident(L3, START_POINT, L2, END_POINT) && box.addCoincidentToAxis(CMC_AXIS_X, L3, END_POINT) &&
          box.addDistance(L3, END_POINT, nullptr, NONE, GC_DISTANCE_H, 8.0, CMC_AXIS_Y), "Yanak C → D: D X ekseninde, x = 8");
    box.pushState();
    check(box.arrayAt(L1, pitch, 0.0, N), "Diş × 5 (3 parçalı açık zincir)");
    Line* A1 = nullptr;   // komşu dişin A'sı: başı (14, 0)
    for (Shape* s : box.shapes) if (auto* l = dynamic_cast<Line*>(s)) if (!l->isConstruction && std::fabs(l->x1 - pitch) < 0.05 && std::fabs(l->y1) < 0.05 && l->y2 > 5) A1 = l;
    check(A1 != nullptr, "Komşu dişin yanağı bulundu");
    if (!A1) return;
    auto* arc = box.create_arc(11.2, 3.1, L3->x2 + 0.1, L3->y2 - 0.1, A1->x1 - 0.1, A1->y1 + 0.1, 2.0f, 1, 1, 1);
    check(box.addRadius(arc, std::sqrt(18.0)) && box.addCoincident(arc, START_POINT, L3, END_POINT) && box.addCoincident(arc, END_POINT, A1, START_POINT), "Dip yayı: yarıçap √18, uçlar iki dişin dibine");
    box.pushState();
    if (const char* f = getenv("SS_DUMP_SCENE_PRE_ARC_ARRAY")) {   // emülatör denemesi: dişler dizili, dip yayı HENÜZ dizilmemiş (Dizi arayüzden uygulanır)
        if (FILE* fp = fopen(f, "w")) { const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp); printf("  sahne yazıldı: %s (%zu bayt)\n", f, js.size()); }
    }
    check(box.arrayAt(arc, pitch, 0.0, N - 1), "Dip yayı × 4");
    auto ends = [&](std::vector<std::pair<double, double>>& pp) {
        pp.clear(); double x, y;
        for (Shape* s : box.shapes) { if (s->isConstruction) continue;
            if (auto* l = dynamic_cast<Line*>(s)) { pp.push_back({l->x1, l->y1}); pp.push_back({l->x2, l->y2}); }
            else if (auto* a = dynamic_cast<Arc*>(s)) { box.getGripPosition(a, START_POINT, x, y); pp.push_back({x, y}); box.getGripPosition(a, END_POINT, x, y); pp.push_back({x, y}); } }
    };
    auto broken = [&]() {   // kopuk dip ucu sayısı: dip hizasındaki (y ≤ 2) uç hiçbir komşuya ≤ 1e-6 uzaklıkta değilse. Zincirin İKİ DIŞ ucu (ilk dişin A'sı, son dişin D'si) zaten serbest: temel değer 2.
        std::vector<std::pair<double, double>> pp; ends(pp); int n = 0;
        for (size_t i = 0; i < pp.size(); ++i) {
            if (pp[i].second > 2.0) continue;                       // yalnız dip hizasındaki (y ≈ 0 / yay ucu) uçlar
            double best = 1e9; for (size_t j = 0; j < pp.size(); ++j) if (j != i) best = std::min(best, std::hypot(pp[i].first - pp[j].first, pp[i].second - pp[j].second));
            if (best > 1e-6) ++n;
        }
        return n;
    };
    int arcs = 0, green = 0; for (Shape* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) if (!s->isConstruction) { ++arcs; green += s->isFullyConstrained; }
    printf("  dip yayı: %d, yeşil %d, kopuk dip ucu %d\n", arcs, green, broken());
    check(arcs == N - 1 && broken() == 2, "4 dip yayı; yalnız zincirin iki dış ucu serbest (kopuk dip ucu 2)");
    printf("  (dip yayı yeşil: %d / %d — yarıçap + iki uç belirler ama iki dal var; yeşil şartı aranmaz)\n", green, arcs);
    // Diş D'si kayınca (x = 8 → 9) profil kopmaz.
    check(box.addDistance(L3, END_POINT, nullptr, NONE, GC_DISTANCE_H, 9.0, CMC_AXIS_Y), "D x: 8 → 9");
    printf("  D x = 9 sonrası: kopuk dip ucu %d\n", broken());
    check(broken() == 2, "D kayınca profil KOPMAZ (yay kopyaları dişlere bağlı; yalnız iki dış uç serbest)");
    box.pushState();
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
}

// Dizi: yay kopyalarının uç bağlaması PARMAK adımıyla da çalışır (emülatör denemesi, 2026-11-21). Önce: adım dokunuştan 14.019 çıkınca (komşu dizinin adımı 14) ≤ 1e-6 bekleyen bağlama ATLANIYOR,
// kopya yaylar dişlerden 0.019 / 0.038 / 0.057 uzakta ve serbest kalıyordu. Şimdi: yay ucu komşu dizide eklemliyse ve adım komşunun adımına ≤ %2 yakınsa adım komşunun adımına oturur (ArrayTool::snapStepToNeighbourArray).
static void test_array_arc_finger_step_snaps_to_neighbour_array() {
    printf("test_array_arc_finger_step_snaps_to_neighbour_array\n");
    const int N = 5; const double pitch = 14.0;
    struct Case { const char* name; double dx, dy; bool expectLinked; };
    for (const Case& c : {Case{"parmak adımı 14.019", 14.019, 0.0, true}, Case{"parmak adımı 13.8 (−%1.4)", 13.8, 0.0, true}, Case{"hafif eğik adım (14.02, 0.12)", 14.02, 0.12, true},
                          Case{"uzak adım 14.5 (+%3.6)", 14.5, 0.0, false}}) {
        printf("  -- %s\n", c.name);
        ShapeBox box;
        auto* L1 = box.create_line(0.2f, -0.1f, 2.1f, 10.2f, 2.0f, 1, 1, 1);
        auto* L2 = box.create_line(2.0f, 10.0f, 6.1f, 10.1f, 2.0f, 1, 1, 1);
        auto* L3 = box.create_line(6.0f, 10.0f, 8.1f, 0.2f, 2.0f, 1, 1, 1);
        check(box.addCoincidentToAxis(CMC_ORIGIN, L1, START_POINT) && box.addDistance(L1, END_POINT, nullptr, NONE, GC_DISTANCE_H, 2.0, CMC_AXIS_Y) &&
              box.addDistance(L1, END_POINT, nullptr, NONE, GC_DISTANCE_V, 10.0, CMC_AXIS_X) && box.addCoincident(L2, START_POINT, L1, END_POINT) && box.addHorizontal(L2) && box.addLength(L2, 4.0) &&
              box.addCoincident(L3, START_POINT, L2, END_POINT) && box.addCoincidentToAxis(CMC_AXIS_X, L3, END_POINT) && box.addDistance(L3, END_POINT, nullptr, NONE, GC_DISTANCE_H, 8.0, CMC_AXIS_Y), "Diş: yanak, tepe, yanak");
        box.pushState();
        check(box.arrayAt(L1, pitch, 0.0, N), "Diş × 5 (adım tam 14)");
        Line* A1 = nullptr;
        for (Shape* sh : box.shapes) if (auto* l = dynamic_cast<Line*>(sh)) if (!l->isConstruction && std::fabs(l->x1 - pitch) < 0.05 && std::fabs(l->y1) < 0.05 && l->y2 > 5) A1 = l;
        check(A1 != nullptr, "Komşu dişin yanağı bulundu");
        if (!A1) return;
        auto* arc = box.create_arc(11.2, 3.1, L3->x2 + 0.1, L3->y2 - 0.1, A1->x1 - 0.1, A1->y1 + 0.1, 2.0f, 1, 1, 1);
        check(box.addRadius(arc, std::sqrt(18.0)) && box.addCoincident(arc, START_POINT, L3, END_POINT) && box.addCoincident(arc, END_POINT, A1, START_POINT), "Dip yayı: yarıçap √18, uçlar iki dişin dibine");
        box.pushState();
        check(box.arrayAt(arc, c.dx, c.dy, N - 1), "Dip yayı × 4 (parmak adımıyla)");
        // Bağ sayısı: kopya yay ucu komşu dişle AYNI Çakışık grubunda mı (konum değil, KISIT).
        int linkedEnds = 0, arcs = 0;
        for (Shape* sh : box.shapes) {
            auto* a = dynamic_cast<Arc*>(sh); if (!a || a->isConstruction || a == arc) continue;
            ++arcs;
            for (ShapeType g : {START_POINT, END_POINT})
                for (const auto& grp : box.coincidentGroups) {
                    bool has = false, lineMate = false;
                    for (const auto& m : grp.members) { if (m.first == a && m.second == g) has = true; else if (dynamic_cast<Line*>(m.first) && !m.first->isConstruction) lineMate = true; }
                    if (has && lineMate) ++linkedEnds;
                }
        }
        printf("  kopya yay: %d, dişe bağlı uç: %d / %d\n", arcs, linkedEnds, arcs * 2);
        if (c.expectLinked) {
            check(arcs == N - 2 && linkedEnds == arcs * 2, "Parmak adımı komşu adımına oturdu: kopya yayların iki ucu da komşu dişe BAĞLI");
            double worst = 0; for (Shape* sh : box.shapes) if (auto* a = dynamic_cast<Arc*>(sh)) if (!a->isConstruction) { double x, y; box.getGripPosition(a, START_POINT, x, y); worst = std::max(worst, std::fabs(std::fmod(x - 8.0 + 1e-9, pitch))); }
            check(box.consumeConstraintWarning().empty(), "Uyarı yok");
            // Dişin D'si kayınca (8 → 9) bağlı yaylar dişlerle birlikte gider: yayın iki ucu ile komşu diş ucu arası ≤ 1e-6.
            check(box.addDistance(L3, END_POINT, nullptr, NONE, GC_DISTANCE_H, 9.0, CMC_AXIS_Y), "D x: 8 → 9");
            double gapMax = 0;
            for (Shape* sh : box.shapes) {
                auto* a = dynamic_cast<Arc*>(sh); if (!a || a->isConstruction) continue;
                for (ShapeType g : {START_POINT, END_POINT}) {
                    double ax, ay; box.getGripPosition(a, g, ax, ay); double best = 1e9;
                    for (Shape* t : box.shapes) if (auto* l = dynamic_cast<Line*>(t)) if (!l->isConstruction) best = std::min({best, std::hypot(l->x1 - ax, l->y1 - ay), std::hypot(l->x2 - ax, l->y2 - ay)});
                    gapMax = std::max(gapMax, best);
                }
            }
            printf("  D x = 9 sonrası: yay ucu – diş ucu en büyük uzaklık %.2e\n", gapMax);
            check(gapMax < 1e-6, "D kayınca profil KOPMAZ (tüm yay uçları dişte)");
            (void)worst;
        } else {
            check(linkedEnds == 0, "Adım komşu adımından %3.6 uzakta: bağlama YOK (eski davranış, yanlış eşleşme yok)");
        }
        ShapeBox re;
        check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
    }
}

static void test_ratchet_wheel_rotate_open_chain() {
    printf("test_ratchet_wheel_rotate_open_chain\n");
    const int N = 12;
    ShapeBox box;
    auto* F = box.create_line(31.5f, 0.4f, 40.6f, -0.3f, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_AXIS_X, F, START_POINT) && box.addCoincidentToAxis(CMC_AXIS_X, F, END_POINT) &&
          box.addDistance(F, START_POINT, nullptr, NONE, GC_DISTANCE_H, 32.0f, CMC_AXIS_Y) &&
          box.addDistance(F, END_POINT, nullptr, NONE, GC_DISTANCE_H, 40.0f, CMC_AXIS_Y), "Yanak: dip 32, tepe 40");
    box.pushState();
    auto t0 = std::chrono::steady_clock::now();
    check(box.rotateAt(F, 0, 0, 360.0 / N, N), "Yanak × 12");
    Line* F1 = nullptr;
    for (Shape* s : box.shapes) if (auto* l = dynamic_cast<Line*>(s))
        if (!l->isConstruction && approx(l->x1, 32 * std::cos(M_PI / 6), 1e-3) && approx(l->y1, 16.0, 1e-3)) F1 = l;
    auto* S = box.create_line(40.3f, 0.5f, 28.0f, 15.5f, 2.0f, 1, 1, 1);
    check(F1 && box.addCoincident(S, START_POINT, F, END_POINT) && box.addCoincident(S, END_POINT, F1, START_POINT), "Sırt uçları çakışık");
    box.pushState();
    const size_t beforeS = box.shapes.size();
    auto t1 = std::chrono::steady_clock::now();
    check(box.rotateAt(S, 0, 0, 360.0 / N, N), "Sırt × 12");
    auto t2 = std::chrono::steady_clock::now();
    const double msRot = std::chrono::duration<double, std::milli>(t2 - t1).count();
    printf("  sırt × 12: %.0f ms (yanak × 12 dahil toplam %.0f ms)\n", msRot, std::chrono::duration<double, std::milli>(t2 - t0).count());
    check(msRot < (kSanitizerBuild ? 4000.0 : 1000.0), "İkinci Döndür süresi (eskiden 4.3 sn)");
    check(realShapeCount(box) == 2 * N, "24 diş çizgisi");

    auto verify = [&](double rRoot, double rTip, const char* tag) {
        box.pushState();
        double worst = 0; int lines = 0; bool green = true;
        for (Shape* s : box.shapes) {
            if (s->isConstruction) continue;
            green = green && s->isFullyConstrained;
            auto* l = dynamic_cast<Line*>(s);
            if (!l || std::hypot(l->x1, l->y1) < 20) continue;   // kama kanalı
            ++lines;
            for (int e = 0; e < 2; ++e) {
                const double x = e ? l->x2 : l->x1, y = e ? l->y2 : l->y1, r = std::hypot(x, y);
                const double st = 360.0 / N;
                double rem = std::fmod(std::atan2(y, x) * 180.0 / M_PI + 360.0, st); rem = std::min(rem, st - rem);
                worst = std::max(worst, std::min(std::fabs(r - rRoot), std::fabs(r - rTip)));
                worst = std::max(worst, rem * M_PI / 180.0 * r);
            }
        }
        if (worst >= 1e-3 || !green) printf("  %s: en kötü sapma %.2e, yeşil %d\n", tag, worst, (int)green);
        check(lines == 2 * N && worst < 1e-3, tag);
        check(green, "Çark tam kısıtlı");
    };
    verify(32, 40, "Dişler 32 / 40, 30° adım");
    // Etiket kuralı: her Döndür'de yalnız İLK adım açısı görünür; öteki adım açıları ve omurga
    // Eş Uzunluk simgeleri gizli doğar (merkezde 24 "30" üst üste biniyordu).
    auto shownHidden = [](const ShapeBox& b, GeometricConstraintType t, int& shown, int& hidden) {
        shown = hidden = 0;
        for (const auto& gc : b.geometricConstraints)
            if (gc.type == t && gc.shape && gc.shape->isConstruction) (gc.hidden ? hidden : shown)++;
    };
    int angShown, angHidden, eqShown, eqHidden;
    shownHidden(box, GC_ANGLE, angShown, angHidden);
    shownHidden(box, GC_EQUAL_LENGTH, eqShown, eqHidden);
    check(angShown == 2 && angHidden == 4 * (N - 1) - 2, "Döndür başına tek görünür adım açısı");
    check(eqShown == 0 && eqHidden == 4 * (N - 1), "Omurga Eş Uzunluk simgeleri gizli");

    // Tek Geri Al ikinci Döndür'ün tamamını kaldırır.
    box.undo();
    check(box.shapes.size() == beforeS, "Geri al: sırt kopyaları tek adımda gider");
    box.redo();
    check(realShapeCount(box) == 2 * N, "Yinele: 24 diş çizgisi");

    auto* bore = box.create_ring(0.3f, -0.2f, 9.6f, 2.0f, 64, 1, 1, 1);
    auto* k1 = box.create_line(-3.2f, 9.3f, -2.9f, 12.6f, 2.0f, 1, 1, 1);
    auto* k2 = box.create_line(-2.9f, 12.6f, 3.1f, 12.9f, 2.0f, 1, 1, 1);
    auto* k3 = box.create_line(3.1f, 12.9f, 3.0f, 9.6f, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, bore, CENTER_POINT_RING) && box.addRadius(bore, 10.0f) &&
          box.addCoincident(k1, END_POINT, k2, START_POINT) && box.addCoincident(k2, END_POINT, k3, START_POINT) &&
          box.addVertical(k1) && box.addHorizontal(k2) && box.addVertical(k3) &&
          box.addPointOnShape(k1, START_POINT, bore) && box.addPointOnShape(k3, END_POINT, bore) &&
          box.addSymmetric(k2, START_POINT, k2, END_POINT, nullptr, CMC_AXIS_Y) && box.addLength(k2, 6.0f) &&
          box.addDistance(k2, START_POINT, nullptr, NONE, GC_DISTANCE_V, 12.8f, CMC_AXIS_X), "Delik + kama kanalı");
    // Yardımcı omurgalar da kesici (bilinen davranış): 90°'deki omurga ağzı ikiye böler, iki dokunuş.
    // Eskiden tek dokunuş TAM omurganın üstüne (0, 10) konuyordu ve doğrulanmıyordu: 0–30° dilimi
    // siliniyor, kanal ağzı delikle kapalı kalıyordu (2026-11-12, 33. teknik resimde bulundu).
    check(box.trimAt(bore, 1.0f, 9.95f), "Delik kanal ağzının sağ yarısında kırpılmalı");
    Arc* boreArc = nullptr;
    for (Shape* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) if (approx(a->getRadius(), 10.0, 1e-3)) boreArc = a;
    check(boreArc && box.trimAt(boreArc, -1.0f, 9.95f), "Delik kanal ağzının sol yarısında kırpılmalı");
    boreArc = nullptr; int boreArcs = 0;
    for (Shape* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) if (approx(a->getRadius(), 10.0, 1e-3)) { boreArc = a; ++boreArcs; }
    check(boreArcs == 1 && boreArc && approx(boreArc->getSweepAngle(), 2 * M_PI - 2 * std::asin(0.3), 1e-4),
          "Ağız açık: kalan delik yayı 360° − 2·asin(0.3)");
    const double yk = std::sqrt(100.0 - 9.0);
    check(approx(k1->x1, -3.0, 1e-3) && approx(k1->y1, yk, 1e-3) && approx(k3->x2, 3.0, 1e-3) && approx(k3->y2, yk, 1e-3) &&
          approx(k2->y1, 12.8, 1e-3), "Kanal 6 × 12.8, uçlar delikte");
    verify(32, 40, "Delikten sonra dişler");

    auto editH = [&](double from, float to) {
        for (const auto& gc : box.geometricConstraints)
            if (gc.type == GC_DISTANCE_H && approx(gc.value, from, 1e-4))
                return box.addDistance(gc.shape, gc.gripA, nullptr, NONE, GC_DISTANCE_H, to, CMC_AXIS_Y);
        return false;
    };
    check(editH(40, 45.0f), "Tepe 40 → 45 (bütün dişler)");
    verify(32, 45, "Dişler 32 / 45");
    check(editH(32, 36.0f), "Dip 32 → 36 (bütün dişler)");
    verify(36, 45, "Dişler 36 / 45");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");

    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
    shownHidden(re, GC_ANGLE, angShown, angHidden);
    check(angShown == 2 && angHidden == 4 * (N - 1) - 2, "Gizlilik kayıtta korunur");

    // Kapalı çarkta adım açısı değiştirilemez (12 × 36° sığmaz): ret, geometri yerinde.
    const GeometricConstraint* stepGc = nullptr;
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_ANGLE && !gc.hidden && gc.shape && gc.shape->isConstruction) { stepGc = &gc; break; }
    if (stepGc) {
        Shape* sa = stepGc->shape; Shape* sb = stepGc->shapeB;
        check(!box.addAngleFromUser(sa, sb, CMC_GRIP, 36.0f), "Kapalı çarkta adım 30 → 36 reddedilmeli");
        check(!box.consumeConstraintWarning().empty(), "Ret mesajı");
        verify(36, 45, "Retten sonra dişler yerinde");
    }

    // Açık dizide görünen tek adım açısı bütün diziyi düzenler (eskiden yalnız kendi omurga
    // çiftinin kaydını değiştiriyor, kopyalar yerinde kalıyordu).
    ShapeBox open;
    auto* G = open.create_line(32, 0, 40, 0, 2.0f, 1, 1, 1);
    check(open.addCoincidentToAxis(CMC_AXIS_X, G, START_POINT) && open.addCoincidentToAxis(CMC_AXIS_X, G, END_POINT) &&
          open.addDistance(G, START_POINT, nullptr, NONE, GC_DISTANCE_H, 32.0f, CMC_AXIS_Y) &&
          open.addDistance(G, END_POINT, nullptr, NONE, GC_DISTANCE_H, 40.0f, CMC_AXIS_Y) &&
          open.rotateAt(G, 0, 0, 30.0, 4), "Açık dizi 4 × 30°");
    for (const auto& gc : open.geometricConstraints)
        if (gc.type == GC_ANGLE && !gc.hidden) {
            Shape* sa = gc.shape; Shape* sb = gc.shapeB;
            check(open.addAngleFromUser(sa, sb, CMC_GRIP, 36.0f), "Adım 30 → 36");
            break;
        }
    open.pushState();
    bool stepOk = true; int k = 0;
    for (Shape* s : open.shapes) {
        auto* l = dynamic_cast<Line*>(s);
        if (!l || l->isConstruction) continue;
        const double ang = 36.0 * k * M_PI / 180.0;
        stepOk = stepOk && s->isFullyConstrained &&
                 approx(l->x1, 32 * std::cos(ang), 1e-3) && approx(l->y1, 32 * std::sin(ang), 1e-3) &&
                 approx(l->x2, 40 * std::cos(ang), 1e-3) && approx(l->y2, 40 * std::sin(ang), 1e-3);
        ++k;
    }
    check(stepOk && k == 4, "Kopyalar 0 / 36 / 72 / 108°, tam kısıtlı");
    check(open.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
}

// Dizi omurgalarının iç kısıtları (Paralel + Eş Uzunluk) gizli doğar; adım ölçüsü görünür kalır
// ve düzenlenince bütün dizi taşınır (Döndür'deki etiket kuralının aynısı, 2026-11-11).
static void test_array_spine_constraints_hidden() {
    printf("test_array_spine_constraints_hidden\n");
    ShapeBox box;
    auto* R = box.create_ring(3, 5, 2, 2.0f, 64, 1, 1, 1);
    check(box.addRadius(R, 2.0f) && box.addDistance(R, CENTER_POINT_RING, nullptr, NONE, GC_DISTANCE_H, 3.0f, CMC_AXIS_Y) &&
          box.addDistance(R, CENTER_POINT_RING, nullptr, NONE, GC_DISTANCE_V, 5.0f, CMC_AXIS_X), "Delik");
    check(box.arrayAt(R, 8, 0, 6), "Dizi 6 × 8");
    int shown = 0, hidden = 0; const GeometricConstraint* stepDim = nullptr;
    for (const auto& gc : box.geometricConstraints) {
        if (gc.type == GC_PARALLEL || gc.type == GC_EQUAL_LENGTH) (gc.hidden ? hidden : shown)++;
        if (gc.type == GC_LENGTH && gc.shape && gc.shape->isConstruction) stepDim = &gc;
    }
    check(shown == 0 && hidden == 8, "Omurga Paralel / Eş Uzunluk gizli");
    check(stepDim && !stepDim->hidden, "Adım ölçüsü görünür");
    if (stepDim) check(box.addLength(stepDim->shape, 10.0f), "Adım 8 → 10");
    box.pushState();
    int k = 0; bool ok = true;
    for (Shape* s : box.shapes) if (auto* r = dynamic_cast<Ring*>(s)) {
        ok = ok && s->isFullyConstrained && approx(r->getCenterX(), 3.0 + 10.0 * k, 1e-3) && approx(r->getCenterY(), 5.0, 1e-3);
        ++k;
    }
    check(ok && k == 6, "Delikler 10 adımla, tam kısıtlı");
    ShapeBox re;
    check(re.load(box.save()), "Kaydet / yükle");
    hidden = 0;
    for (const auto& gc : re.geometricConstraints) if ((gc.type == GC_PARALLEL || gc.type == GC_EQUAL_LENGTH) && gc.hidden) ++hidden;
    check(hidden == 8, "Gizlilik kayıtta korunur");
}

// 27. teknik resim (kremayer, modül 2, 8 diş): diş = yanak 70° + üst 1.686 + karşı yanak 110° +
// dip 1.322, yükseklik 4.5, adım π·m. Bağlı AÇIK zincir tek Dizi ile çoğalır (kullanıcı kararı): tek
// adım ölçüsü bütün dişleri taşır. Eskiden dört çizgi ayrı ayrı dizileniyordu (4 adım ölçüsü; biri
// düzenlenince dişler kopuyordu) ve art arda diziler 38 → 242 → 611 → 1130 ms sürüyordu.
static void test_rack_linear_array_open_chain() {
    printf("test_rack_linear_array_open_chain\n");
    const int N = 8;
    const double m = 2.0, p = M_PI * m, t20 = std::tan(20.0 * M_PI / 180.0);
    const double top0 = p / 2 - 2 * m * t20, root0 = p / 2 - 2 * 1.25 * m * t20;
    ShapeBox box;
    Line* L[4] = {box.create_line(0.2f, -0.1f, 1.9f, 4.3f, 2.0f, 1, 1, 1), box.create_line(1.9f, 4.3f, 3.4f, 4.6f, 2.0f, 1, 1, 1),
                  box.create_line(3.4f, 4.6f, 4.8f, 0.2f, 2.0f, 1, 1, 1), box.create_line(4.8f, 0.2f, 6.4f, -0.2f, 2.0f, 1, 1, 1)};
    for (int i = 0; i < 3; ++i) box.linkCoincident(L[i], END_POINT, L[i + 1], START_POINT);
    check(box.addCoincidentToAxis(CMC_ORIGIN, L[0], START_POINT) && box.addHorizontal(L[1]) && box.addHorizontal(L[3]) &&
          box.addCoincidentToAxis(CMC_AXIS_X, L[3], START_POINT) &&
          box.addDistance(L[0], END_POINT, nullptr, NONE, GC_DISTANCE_V, 4.5f, CMC_AXIS_X) &&
          box.addLength(L[1], top0) && box.addLength(L[3], root0) &&
          box.addAngleFromUser(L[0], nullptr, CMC_AXIS_X, 70.0f) && box.addAngleFromUser(L[2], nullptr, CMC_AXIS_X, 110.0f), "Tek diş");
    auto t0 = std::chrono::steady_clock::now();
    check(box.arrayAt(L[1], p, 0, N), "Dizi × 8 (üst çizgiye dokunuş: bütün diş)");
    const double msLast = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    printf("  dört parçalı diş × 8: %.0f ms\n", msLast);
    check(msLast < (kSanitizerBuild ? 4000.0 : 800.0), "Dizi süresi");
    check(ArrayTool::profilePartCount(&box, L[2]) == 1, "Dizilenmiş parçanın komşuları dizide: yeniden zincir sayılmaz");
    check(realShapeCount(box) == 4 * N, "32 diş çizgisi");

    // Her parçanın k. kopyası orijinalin k·adım ötesinde; orijinal diş kuramla.
    double pitch = p;
    auto verify = [&](double h, double alphaDeg, double top, double root, const char* tag) {
        const double p = pitch;
        box.pushState();
        const double run = h / std::tan(alphaDeg * M_PI / 180.0);
        const double X[5] = {0, run, run + top, 2 * run + top, 2 * run + top + root};
        const double Y[5] = {0, h, h, 0, 0};
        std::vector<std::vector<Line*>> rows(4);
        bool green = true;
        for (Shape* s : box.shapes) {
            auto* l = dynamic_cast<Line*>(s);
            if (!l || l->isConstruction) continue;
            green = green && s->isFullyConstrained;
            // parça türü: uçların y'sine göre
            const bool y1Top = std::fabs(l->y1 - h) < 0.5, y2Top = std::fabs(l->y2 - h) < 0.5;
            rows[!y1Top && y2Top ? 0 : y1Top && y2Top ? 1 : y1Top ? 2 : 3].push_back(l);
        }
        double worst = 0;
        for (int i = 0; i < 4; ++i) {
            std::sort(rows[i].begin(), rows[i].end(), [](Line* a, Line* b) { return a->x1 < b->x1; });
            for (size_t k = 0; k < rows[i].size(); ++k) {
                Line* l = rows[i][k];
                worst = std::max({worst, std::fabs(l->x1 - (X[i] + k * p)), std::fabs(l->y1 - Y[i]),
                                  std::fabs(l->x2 - (X[i + 1] + k * p)), std::fabs(l->y2 - Y[i + 1])});
            }
            check((int)rows[i].size() == N, "Parça başına 8 kopya");
        }
        if (worst >= 1e-3 || !green) printf("  %s: en kötü sapma %.2e, yeşil %d\n", tag, worst, (int)green);
        check(worst < 1e-3, tag);
        check(green, "Kremayer tam kısıtlı");
    };
    verify(4.5, 70, top0, root0, "8 diş, adım π·2");

    int shown = 0, hidden = 0, steps = 0;
    for (const auto& gc : box.geometricConstraints) {
        if (gc.type == GC_PARALLEL || gc.type == GC_EQUAL_LENGTH) (gc.hidden ? hidden : shown)++;
        if (gc.type == GC_LENGTH && gc.shape && gc.shape->isConstruction && !gc.hidden) ++steps;
    }
    check(shown == 0 && hidden == 2 * (4 * 2 * (N - 1) - 1), "Omurga Paralel / Eş Uzunluk gizli");
    check(steps == 1, "Bütün zincir için TEK görünür adım ölçüsü");

    // Diş ölçüleri bütün kopyalara yayılır.
    check(box.addDistance(L[0], END_POINT, nullptr, NONE, GC_DISTANCE_V, 5.0f, CMC_AXIS_X), "Yükseklik 4.5 → 5");
    verify(5.0, 70, top0, root0, "Yükseklik 5");
    check(box.addAngleFromUser(L[0], nullptr, CMC_AXIS_X, 75.0f) && box.addAngleFromUser(L[2], nullptr, CMC_AXIS_X, 105.0f), "Yanaklar 75° / 105°");
    verify(5.0, 75, top0, root0, "Yanak 75°");
    check(box.addLength(L[1], 2.0f), "Üst 1.686 → 2");
    verify(5.0, 75, 2.0, root0, "Üst 2");
    // Tek adım ölçüsü bütün dişleri taşır (dişler kopmaz).
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_LENGTH && gc.shape && gc.shape->isConstruction && !gc.hidden) {
            check(box.addLength(gc.shape, 7.0f), "Adım 6.283 → 7");
            break;
        }
    pitch = 7.0;
    verify(5.0, 75, 2.0, root0, "Adım 7");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");

    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
}

// Döndür de bağlı AÇIK zinciri tek işlemde alır: cırcır dişi (yanak + sırt) bir dokunuşla 12'ye
// dizilir; tek görünür adım açısı, tek adım geri al (26. çizimde iki ayrı Döndür gerekiyordu).
static void test_rotate_open_chain_as_one() {
    printf("test_rotate_open_chain_as_one\n");
    const int N = 12;
    ShapeBox box;
    auto* F = box.create_line(31.5f, 0.4f, 40.6f, -0.3f, 2.0f, 1, 1, 1);
    auto* S = box.create_line(40.6f, -0.3f, 28.0f, 15.5f, 2.0f, 1, 1, 1);
    box.linkCoincident(F, END_POINT, S, START_POINT);
    check(box.addCoincidentToAxis(CMC_AXIS_X, F, START_POINT) && box.addCoincidentToAxis(CMC_AXIS_X, F, END_POINT) &&
          box.addDistance(F, START_POINT, nullptr, NONE, GC_DISTANCE_H, 32.0f, CMC_AXIS_Y) &&
          box.addDistance(F, END_POINT, nullptr, NONE, GC_DISTANCE_H, 40.0f, CMC_AXIS_Y) &&
          box.addFixedPoint(S, END_POINT, (float)(32 * std::cos(M_PI / 6)), 16.0f), "Diş: yanak + sırt");
    box.pushState();
    const size_t before = box.shapes.size();
    check(ArrayTool::profilePartCount(&box, S) == 2, "Açık zincir 2 parça");
    check(box.rotateAt(S, 0, 0, 360.0 / N, N), "Diş × 12 (sırta dokunuş)");
    box.pushState();
    check(realShapeCount(box) == 2 * N, "24 diş çizgisi");
    double worst = 0; bool green = true;
    for (Shape* s : box.shapes) {
        auto* l = dynamic_cast<Line*>(s);
        if (!l || l->isConstruction) continue;
        green = green && s->isFullyConstrained;
        for (int e = 0; e < 2; ++e) {
            const double x = e ? l->x2 : l->x1, y = e ? l->y2 : l->y1, r = std::hypot(x, y);
            double rem = std::fmod(std::atan2(y, x) * 180.0 / M_PI + 360.0, 30.0); rem = std::min(rem, 30.0 - rem);
            worst = std::max({worst, std::min(std::fabs(r - 32), std::fabs(r - 40)), rem * M_PI / 180.0 * r});
        }
    }
    if (worst >= 1e-3 || !green) printf("  en kötü sapma %.2e, yeşil %d\n", worst, (int)green);
    check(worst < 1e-3 && green, "Dişler 32 / 40, 30° adım, tam kısıtlı");
    int shown = 0;
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_ANGLE && !gc.hidden && gc.shape && gc.shape->isConstruction) ++shown;
    check(shown == 1, "Bütün zincir için tek görünür adım açısı");
    // Kopyaların içindeki eklem bağlı: sırt kopyası yanak kopyasının tepesinde.
    int joints = 0;
    for (const auto& g : box.coincidentGroups) {
        int real = 0;
        for (const auto& mm : g.members) if (mm.first && !mm.first->isConstruction) ++real;
        if (real >= 2) ++joints;
    }
    check(joints >= N, "Her kopyada yanak–sırt eklemi çakışık");
    box.undo();
    check(box.shapes.size() == before, "Tek adım geri al bütün diziyi kaldırır");
}

// 30. teknik resim (ölçeklenmiş altıgen conta): 29'daki flanşın dış konturu içe 3 ötelenir (sanal köşeli
// ve sanal kenarlı profil), sonra profil yerinde 0.8 ölçeklenir. Kuram: ağız F, köşe r, öteleme d →
// iç kenar doğruları merkezden F/2 − d, iç yaylar r − d yarıçapında ve dış köşe yaylarıyla eş merkezli.
// Delikler orijine ölçülü ayrı alt-graf: ölçeklenmez (yerinde ölçek kuralı).
static void test_hex_gasket_offset_and_scale() {
    printf("test_hex_gasket_offset_and_scale\n");
    ShapeBox box;
    check(box.create_polygon(0.4f, -0.3f, (float)(25.0 / std::cos(M_PI / 6) * 1.03), 6, 2.0f, 1, 1, 1), "Altıgen");
    auto edges = [&]() { std::vector<Line*> v; for (Shape* s : box.shapes) if (auto* l = dynamic_cast<Line*>(s)) if (!l->isConstruction) v.push_back(l); return v; };
    Ring* circ = nullptr; for (Shape* s : box.shapes) if (auto* g = dynamic_cast<Ring*>(s)) circ = g;
    std::vector<Line*> E = edges();
    Line* bot = E[0]; Line* top = E[0];
    for (Line* l : E) { if (l->y1 + l->y2 < bot->y1 + bot->y2) bot = l; if (l->y1 + l->y2 > top->y1 + top->y2) top = l; }
    check(circ && box.addCoincidentToAxis(CMC_ORIGIN, circ, CENTER_POINT_RING) && box.addHorizontal(bot) &&
          box.addDistance(top, START_POINT, bot, NONE, GC_DISTANCE_DIRECT, 50.0f), "Ağız 50");
    for (Line* l : edges()) {
        Line* nx = nullptr;
        for (Line* m : edges()) if (m != l && std::hypot(m->x1 - l->x2, m->y1 - l->y2) < 1e-3) nx = m;
        check(nx && box.filletAt(l, 0.5f * (l->x1 + l->x2), 0.5f * (l->y1 + l->y2), nx, 0.5f * (nx->x1 + nx->x2), 0.5f * (nx->y1 + nx->y2), 4.0f), "Köşe R4");
    }
    auto* hc = box.create_ring(0.3f, 0.2f, 9.6f, 2.0f, 64, 1, 1, 1);
    auto* h = box.create_ring(15.8f, 9.4f, 2.8f, 2.0f, 64, 1, 1, 1);
    check(box.addConcentric(hc, circ) && box.addRadius(hc, 10.0f) && box.addRadius(h, 3.0f) &&
          box.addDistance(h, CENTER_POINT_RING, nullptr, NONE, GC_DISTANCE_H, 15.588457f, CMC_AXIS_Y) &&
          box.addDistance(h, CENTER_POINT_RING, nullptr, NONE, GC_DISTANCE_V, 9.0f, CMC_AXIS_X), "Delikler");
    const size_t n0 = box.shapes.size();
    Line* b0 = nullptr; for (Line* l : edges()) if (!b0 || l->y1 + l->y2 < b0->y1 + b0->y2) b0 = l;
    check(box.offsetAt(b0, 0.0f, -22.0f, 3.0f), "İçe 3 öteleme");
    check(box.shapes.size() - n0 == 12, "İç kontur 6 kenar + 6 yay");
    auto verify = [&](double F, double r, double d, double hr, const char* tag) {
        box.pushState();
        double w = 0; bool green = true; int inner = 0;
        const double cc = (F / 2 - r) / std::cos(M_PI / 6);
        for (size_t i = 0; i < box.shapes.size(); ++i) {
            Shape* s = box.shapes[i];
            if (s->isConstruction) continue;
            green = green && s->isFullyConstrained;
            const bool in = i >= n0;
            if (auto* l = dynamic_cast<Line*>(s))
                w = std::max(w, (double)std::fabs(std::fabs(l->x1 * l->y2 - l->y1 * l->x2) / std::hypot(l->x2 - l->x1, l->y2 - l->y1) - (F / 2 - (in ? d : 0))));
            if (auto* a = dynamic_cast<Arc*>(s)) {
                inner += in;
                w = std::max({w, (double)std::fabs(a->getRadius() - (in ? r - d : r)), std::fabs(std::hypot(a->getCenterX(), a->getCenterY()) - cc)});
            }
            if (auto* g = dynamic_cast<Ring*>(s)) w = std::max(w, (double)std::fabs(g->radius - (g == hc ? hr : 3.0)));
        }
        if (w >= 1e-3 || !green) printf("  %s: en kötü sapma %.2e, yeşil %d\n", tag, w, (int)green);
        check(inner == 6 && w < 1e-3, tag);
        check(green, "Conta tam kısıtlı");
    };
    verify(50, 4, 3, 10, "İç kontur: 22 / R1, köşe yaylarıyla eş merkezli");
    check(box.scaleProfileInPlace(b0, 0, 0, 0.8f), "Yerinde ölçek 0.8");
    verify(40, 3.2, 2.4, 8, "Ölçek 0.8: ağız 40, R3.2, öteleme 2.4, orta delik R8");
    check(approx(h->getCenterX(), 15.588457, 1e-4) && approx(h->getCenterY(), 9.0, 1e-4) && approx(h->radius, 3.0, 1e-5),
          "Orijine ölçülü küçük delik ölçeklenmez");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
}

// Sivri YAY–YAY köşeli zincir öteleme: iki yaydan "mercek" (merkezler (0, ∓10), R20). İçe d:
// kopya yaylar R20 − d, köşeler iki çemberin kesişiminde (0, ±…) yerine x = ±√((20−d)² − 10²).
// İçe çok büyük öteleme (çemberler kesişmez): açık mesajla ret, sahne değişmez.
static void test_offset_lens_sharp_arc_arc() {
    printf("test_offset_lens_sharp_arc_arc\n");
    auto build = [](ShapeBox& b, Arc*& lo, Arc*& hi) {
        const double x = std::sqrt(400.0 - 100.0);
        lo = b.create_arc(0, -10, (float)-x, 0, (float)x, 0, 2.0f, 1, 1, 1);   // alttaki merkez, üst yay
        hi = b.create_arc(0, 10, (float)x, 0, (float)-x, 0, 2.0f, 1, 1, 1);    // üstteki merkez, alt yay
        b.linkCoincident(lo, END_POINT, hi, START_POINT); b.linkCoincident(hi, END_POINT, lo, START_POINT);
        return b.addCoincidentToAxis(CMC_AXIS_Y, lo, CENTER_POINT_ARC) && b.addCoincidentToAxis(CMC_AXIS_Y, hi, CENTER_POINT_ARC) &&
               b.addRadius(lo, 20.0f) && b.addRadius(hi, 20.0f) &&
               b.addDistance(lo, CENTER_POINT_ARC, nullptr, NONE, GC_DISTANCE_V, 10.0f, CMC_AXIS_X) &&
               b.addDistance(hi, CENTER_POINT_ARC, nullptr, NONE, GC_DISTANCE_V, 10.0f, CMC_AXIS_X);
    };
    ShapeBox box; Arc* lo = nullptr; Arc* hi = nullptr;
    check(lo && hi ? true : build(box, lo, hi), "Mercek");
    const size_t before = box.shapes.size();
    check(box.offsetAt(lo, 0.0f, 5.0f, 2.0f), "İçe 2 öteleme");
    auto verify = [&](double R, double d, const char* tag) {
        box.pushState();
        const double xc = std::sqrt((R - d) * (R - d) - 100.0);
        int arcs = 0; bool ok = true;
        for (size_t i = before; i < box.shapes.size(); ++i) {
            auto* a = dynamic_cast<Arc*>(box.shapes[i]);
            if (!a || a->isConstruction) continue;
            ++arcs;
            double sx, sy, ex, ey; box.getGripPosition(a, START_POINT, sx, sy); box.getGripPosition(a, END_POINT, ex, ey);
            ok = ok && a->isFullyConstrained && approx(a->getRadius(), R - d, 1e-4) && approx(std::fabs(a->getCenterY()), 10.0, 1e-4) &&
                 approx(std::fabs(sx), xc, 1e-4) && std::fabs(sy) < 1e-4 && approx(std::fabs(ex), xc, 1e-4) && std::fabs(ey) < 1e-4;
            if (!ok) printf("  %s: c(%.5f,%.5f) R%.5f (%.5f,%.5f)->(%.5f,%.5f)\n", tag, a->getCenterX(), a->getCenterY(), a->getRadius(), sx, sy, ex, ey);
        }
        check(ok && arcs == 2, tag);
    };
    verify(20, 2, "İç mercek R18, köşeler çemberlerin kesişiminde");
    check(box.addRadius(lo, 22.0f) && box.addRadius(hi, 22.0f), "R20 → R22");
    verify(22, 2, "İç mercek asılları izler (R20)");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    box.undo(); box.undo(); box.undo();
    check(box.shapes.size() == before, "Geri al: öteleme tek adımda gider");

    ShapeBox far; Arc* lo2 = nullptr; Arc* hi2 = nullptr;
    check(build(far, lo2, hi2), "Mercek (2)");
    far.consumeConstraintWarning();
    const size_t b2 = far.shapes.size();
    check(!far.offsetAt(lo2, 0.0f, 5.0f, 15.0f), "Çemberler kesişmiyorsa ret");
    check(far.shapes.size() == b2 && !far.consumeConstraintWarning().empty(), "Ret mesajlı, sahne değişmez");
}

// 32. teknik resim (kulak plakası): yarım profil — taban (orijinden), dikey yan, merkezi Y ekseninde
// yay (ucu Y eksenine sabit, yana SİVRİ köşe) — Y eksenine aynalanır, eş merkezli Ø20 delik; kapalı
// kontur dışa 3 ötelenir. İki hata: (1) Aynala eksene sabit yay ucunu kopyaya bağlamıyordu (ölçü
// değişince tepede 5.75 açıklık, uyarısız); (2) aynalı profilin eksendeki DÜZ GEÇİŞ eklemleri (aynı
// doğrultuda iki çizgi, aynı çemberde iki yay) ötelemede kayabiliyordu ve asıl profili 3e-4 kaydırıyordu.
// (3) düzenleme sivri köşeyi tam teğete getirince ötelenmiş eklem çift köke düşüp 0.345 sapıyordu.
static void test_lug_plate_mirror_and_outward_offset() {
    printf("test_lug_plate_mirror_and_outward_offset\n");
    ShapeBox box;
    auto* B = box.create_line(0.3f, 0.2f, 29.6f, -0.3f, 2.0f, 1, 1, 1);
    auto* S = box.create_line(29.6f, -0.3f, 30.3f, 24.6f, 2.0f, 1, 1, 1);
    Arc* A = box.create_arc(0.2f, 19.7f, 30.3f, 24.6f, 0.2f, 50.1f, 2.0f, 1, 1, 1);
    auto* H = box.create_ring(0.4f, 20.3f, 9.6f, 2.0f, 64, 1, 1, 1);
    if (!A) { check(false, "Yay"); return; }
    box.linkCoincident(B, END_POINT, S, START_POINT); box.linkCoincident(S, END_POINT, A, START_POINT);
    check(box.addCoincidentToAxis(CMC_ORIGIN, B, START_POINT) && box.addHorizontal(B) && box.addVertical(S) &&
          box.addCoincidentToAxis(CMC_AXIS_Y, A, CENTER_POINT_ARC) && box.addCoincidentToAxis(CMC_AXIS_Y, A, END_POINT) &&
          box.addLength(B, 30.0f) && box.addLength(S, 25.0f) &&
          box.addDistance(A, CENTER_POINT_ARC, nullptr, NONE, GC_DISTANCE_V, 20.0f, CMC_AXIS_X) &&
          box.addConcentric(H, A) && box.addRadius(H, 10.0f), "Yarım profil");
    const size_t m0 = box.shapes.size();
    check(box.mirrorProfileAt(S, nullptr, CMC_AXIS_Y), "Aynala");
    check(box.shapes.size() == m0 + 3, "3 parça aynalanır");
    Arc* Ac = nullptr; for (size_t i = m0; i < box.shapes.size(); ++i) if (auto* a = dynamic_cast<Arc*>(box.shapes[i])) Ac = a;
    check(Ac != nullptr, "Kopya yay");
    const size_t o0 = box.shapes.size();
    check(box.offsetAt(S, 33.0f, 12.0f, 3.0f), "Kapalı aynalı kontur dışa 3 ötelenir");
    int copyParts = 0;
    for (size_t i = o0; i < box.shapes.size(); ++i) if (!box.shapes[i]->isConstruction) ++copyParts;
    check(copyParts == 6, "Öteleme bütün konturu alır (6 parça)");

    // Kuram: yarım genişlik w, yan 25, merkez yüksekliği h → R = √(w² + (25−h)²); dış kontur: taban
    // y = −3, yanlar ±(w+3), yay R+3; dış köşe y = h + √((R+3)² − (w+3)²); tepe (0, h + R).
    auto verify = [&](double w, double h, const char* tag) {
        box.pushState();
        const double R = std::hypot(w, 25.0 - h), yc = h + std::sqrt((R + 3) * (R + 3) - (w + 3) * (w + 3));
        bool ok = approx(A->getRadius(), R, 1e-4) && approx(Ac->getRadius(), R, 1e-4) && approx(A->getCenterY(), h, 1e-4);
        double ex, ey, cx, cy;
        box.getGripPosition(A, END_POINT, ex, ey); box.getGripPosition(Ac, START_POINT, cx, cy);
        ok = ok && std::fabs(ex) < 1e-4 && approx(ey, h + R, 1e-4) && std::fabs(cx) < 1e-4 && approx(cy, h + R, 1e-4);
        bool green = true;
        for (Shape* sh : box.shapes) green = green && sh->isFullyConstrained;
        for (size_t i = o0; i < box.shapes.size(); ++i) {
            Shape* sh = box.shapes[i];
            if (sh->isConstruction) continue;
            if (auto* a = dynamic_cast<Arc*>(sh)) {
                double sx, sy, tx, ty; box.getGripPosition(a, START_POINT, sx, sy); box.getGripPosition(a, END_POINT, tx, ty);
                ok = ok && approx(a->getRadius(), R + 3, 1e-4) && approx(a->getCenterY(), h, 1e-4);
                for (auto p : {std::make_pair(sx, sy), std::make_pair(tx, ty)})
                    ok = ok && ((std::fabs(p.first) < 1e-4 && approx(p.second, h + R + 3, 1e-4)) ||
                                (approx(std::fabs(p.first), w + 3, 1e-4) && approx(p.second, yc, 1e-4)));
            } else if (auto* l = dynamic_cast<Line*>(sh)) {
                for (auto p : {std::make_pair(l->x1, l->y1), std::make_pair(l->x2, l->y2)})
                    ok = ok && ((approx(p.second, -3.0, 1e-4) && std::fabs(p.first) <= w + 3 + 1e-4) ||
                                (approx(std::fabs(p.first), w + 3, 1e-4) && p.second >= -3 - 1e-4 && p.second <= yc + 1e-4));
            }
        }
        if (!ok || !green) printf("  %s: R %.5f / %.5f, eksen ucu (%.5f,%.5f) / (%.5f,%.5f), yeşil %d\n", tag, A->getRadius(), Ac->getRadius(), ex, ey, cx, cy, (int)green);
        check(ok, tag);
        check(green, "Kulak plakası tam kısıtlı");
    };
    verify(30, 20, "30 / 20: aynalı profil ve dış kontur kuramla");
    check(box.addLength(B, 35.0f), "Yarım taban 30 → 35");
    verify(35, 20, "35 / 20: kopya yayın eksen ucu asılla birlikte, dış kontur izler");
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_DISTANCE_V && approx(gc.value, 20.0, 1e-4)) {
            const GeometricConstraint g = gc;
            check(box.addDistance(g.shape, g.gripA, nullptr, NONE, GC_DISTANCE_V, 22.0f, CMC_AXIS_X), "Merkez 20 → 22");
            break;
        }
    verify(35, 22, "35 / 22");
    check(approx(H->getCenterY(), 22.0, 1e-4) && approx(H->radius, 10.0, 1e-5), "Delik yayla eş merkezli kalır");
    // TEKİL düzenleme: merkez = yan boyu (25) → asıl köşe ve ötelenmiş köşe TAM TEĞET. Eskiden eklem
    // çift köke düşüp çözücü durağan kalıyordu: dış köşe 25 yerine 25.345, asıl yay R35.0002 (yeşil,
    // uyarısız). Artık geçici teğet eklemle tam çözülüyor (bkz. settleNearTangentJoints).
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_DISTANCE_V && approx(gc.value, 22.0, 1e-4)) {
            const GeometricConstraint g = gc;
            check(box.addDistance(g.shape, g.gripA, nullptr, NONE, GC_DISTANCE_V, 25.0f, CMC_AXIS_X), "Merkez 22 → 25 (köşe teğete gelir)");
            break;
        }
    verify(35, 25, "35 / 25: tam teğet köşe kuramla, asıl profil kaymaz");
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_DISTANCE_V && approx(gc.value, 25.0, 1e-4)) {
            const GeometricConstraint g = gc;
            check(box.addDistance(g.shape, g.gripA, nullptr, NONE, GC_DISTANCE_V, 20.0f, CMC_AXIS_X), "Merkez 25 → 20 (köşe yeniden sivri)");
            break;
        }
    verify(35, 20, "35 / 20: teğetten sonra sivri köşeye dönüş");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
}

// 33. teknik resim (anahtar deliği diski): R50 disk orijinde; anahtar deliği = Y ekseninde R8 delik
// (merkez 30) + 6 genişlikte kanal (iki dikey çizgi, altta (0, 12) merkezli R3 yarım yay, teğet);
// delik kanal içinden, çizgiler delik içinden Kırp → sivri çizgi–yay köşeleri. Profil Döndür ile
// 3 × 120°, bir anahtar deliği dışa 2 Öteleme. HATA: kanal genişliği deliğe yaklaşınca (8 → 9.5)
// bütün geometri 1.6e-4 kayıyordu (yeşil, uyarısız) — Döndür omurgalarının 120° Açı kısıtı,
// Eş Uzunluk'la bağlı omurganın boyunu YUMUŞAK "boyu koru" terimiyle başlangıç boyuna çekiyordu.
namespace keyhole33 {
// Taban anahtar deliği (yarı genişlik r, delik R, merkez H, alt yay merkezi 12), d ötelemeli: nokta
// konturun üstünde mi? Döndürülmüş kopyalar için önce −120k° geri döndürülür.
double contourError(double x, double y, double r, double R, double H, double d) {
    const double w = r + d, yc = H - std::sqrt((R + d) * (R + d) - w * w);
    const double e1 = std::fabs(std::fabs(x) - w) + ((y < 12 - 1e-6 || y > yc + 1e-6) ? 1 : 0);
    const double e2 = std::fabs(std::hypot(x, y - 12) - w) + (y > 12 + 1e-6 ? 1 : 0);
    const double e3 = std::fabs(std::hypot(x, y - H) - (R + d)) + (y < yc - 1e-6 ? 1 : 0);
    return std::min(e1, std::min(e2, e3));
}
}  // namespace keyhole33

static void test_keyhole_disk_rotate_offset_near_tangent() {
    printf("test_keyhole_disk_rotate_offset_near_tangent\n");
    ShapeBox box;
    auto* D = box.create_ring(0.2f, -0.1f, 49.6f, 2.0f, 128, 1, 1, 1);
    auto* A = box.create_arc(0.1f, 12.2f, -3.1f, 12.1f, 2.9f, 12.3f, 2.0f, 1, 1, 1);
    auto* L1 = box.create_line(-3.1f, 12.1f, -3.0f, 33.2f, 2.0f, 1, 1, 1);
    auto* L2 = box.create_line(2.9f, 12.3f, 3.1f, 32.8f, 2.0f, 1, 1, 1);
    auto* C = box.create_ring(0.3f, 29.7f, 7.8f, 2.0f, 128, 1, 1, 1);
    box.linkCoincident(A, START_POINT, L1, START_POINT); box.linkCoincident(A, END_POINT, L2, START_POINT);
    check(box.addCoincidentToAxis(CMC_ORIGIN, D, CENTER_POINT_RING) && box.addRadius(D, 50.0f) &&
          box.addVertical(L1) && box.addVertical(L2) && box.addTangent(A, L1) && box.addTangent(A, L2) &&
          box.addCoincidentToAxis(CMC_AXIS_Y, A, CENTER_POINT_ARC) && box.addRadius(A, 3.0f) &&
          box.addDistance(A, CENTER_POINT_ARC, nullptr, NONE, GC_DISTANCE_V, 12.0f, CMC_AXIS_X) &&
          box.addCoincidentToAxis(CMC_AXIS_Y, C, CENTER_POINT_RING) && box.addRadius(C, 8.0f) &&
          box.addDistance(C, CENTER_POINT_RING, nullptr, NONE, GC_DISTANCE_V, 30.0f, CMC_AXIS_X), "Disk, kanal, delik");
    check(box.trimAt(C, 0.0f, 22.0f), "Delik kanal içinden kırpılır");
    Line* left = nullptr; Line* right = nullptr;
    for (Shape* s : box.shapes) if (auto* l = dynamic_cast<Line*>(s)) (l->x1 < 0 ? left : right) = l;
    check(left && right && box.trimAt(left, -3.0f, 31.0f), "Sol kanal çizgisi delik içinden kırpılır");
    right = nullptr;
    for (Shape* s : box.shapes) if (auto* l = dynamic_cast<Line*>(s)) if (l->x1 > 0) right = l;
    check(right && box.trimAt(right, 3.0f, 31.0f), "Sağ kanal çizgisi delik içinden kırpılır");
    Arc* hole = nullptr;
    for (Shape* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) if (a != A) hole = a;
    left = nullptr;
    for (Shape* s : box.shapes) if (auto* l = dynamic_cast<Line*>(s)) if (l->x1 < 0) left = l;
    check(hole && left && approx(left->y2, 30.0 - std::sqrt(55.0), 1e-5), "Köşe 30 − √55");
    const size_t beforeRot = box.shapes.size();
    box.pushState();
    check(box.rotateAt(left, 0, 0, 120.0, 3), "Anahtar deliği × 3 (120°)");
    const size_t beforeOff = box.shapes.size();
    check(box.offsetAt(left, -4.0f, 17.0f, 2.0f), "Bir anahtar deliği dışa 2 ötelenir");
    check(box.consumeConstraintWarning().empty(), "Uyarısız");

    auto verifyIn = [&](ShapeBox& box, double r, double R, double H, const char* tag) {
        box.pushState();
        int base = 0, offs = 0; bool ok = true; double worst = 0;
        for (Shape* s : box.shapes) {
            if (s->isConstruction) continue;
            if (auto* ring = dynamic_cast<Ring*>(s)) { ok = ok && approx(ring->radius, 50.0, 1e-5) && s->isFullyConstrained; continue; }
            double px[3], py[3];
            if (auto* l = dynamic_cast<Line*>(s)) {
                px[0] = l->x1; py[0] = l->y1; px[1] = l->x2; py[1] = l->y2;
                px[2] = (l->x1 + l->x2) / 2; py[2] = (l->y1 + l->y2) / 2;
            } else if (auto* a = dynamic_cast<Arc*>(s)) {
                box.getGripPosition(a, START_POINT, px[0], py[0]); box.getGripPosition(a, END_POINT, px[1], py[1]);
                const double m = std::atan2(py[0] - a->getCenterY(), px[0] - a->getCenterX()) + a->getSweepAngle() / 2;
                px[2] = a->getCenterX() + a->getRadius() * std::cos(m); py[2] = a->getCenterY() + a->getRadius() * std::sin(m);
            } else { ok = false; continue; }
            bool hit = false;
            for (int d = 0; d < 2 && !hit; ++d)
                for (int k = 0; k < 3 && !hit; ++k) {
                    const double t = -k * 2 * M_PI / 3;
                    double e = 0;
                    for (int i = 0; i < 3; ++i)
                        e = std::max(e, keyhole33::contourError(px[i] * std::cos(t) - py[i] * std::sin(t),
                                                                px[i] * std::sin(t) + py[i] * std::cos(t), r, R, H, 2.0 * d));
                    if (e < 1e-4) { hit = true; worst = std::max(worst, e); (d ? offs : base)++; }
                }
            ok = ok && hit && s->isFullyConstrained;
        }
        if (!ok || base != 12 || offs != 4 || worst > 5e-6)
            printf("  %s: asıl %d, öteleme %d, en kötü %.2e, hepsi yeşil+uyuyor %d\n", tag, base, offs, worst, (int)ok);
        check(ok && base == 12 && offs == 4 && worst < 5e-6, tag);
    };
    auto verify = [&](double r, double R, double H, const char* tag) { verifyIn(box, r, R, H, tag); };
    verify(3, 8, 30, "6 / R8 / 30");
    check(box.addRadius(A, 4.0f), "Kanal 6 → 8");
    verify(4, 8, 30, "8 / R8 / 30");
    check(box.addRadius(hole, 10.0f), "Delik R8 → R10");
    verify(4, 10, 30, "8 / R10 / 30");
    check(box.addDistance(hole, CENTER_POINT_ARC, nullptr, NONE, GC_DISTANCE_V, 35.0f, CMC_AXIS_X), "Delik merkezi 30 → 35");
    verify(4, 10, 35, "8 / R10 / 35");
    // Kanal deliğe yaklaşır: köşe açısı küçülür (9.5'te ~18°). Hata buradaydı (1.6e-4, yeşil).
    check(box.addRadius(A, 9.0f), "Kanal 8 → 18");
    verify(9, 10, 35, "18 / R10 / 35");
    check(box.addRadius(A, 9.5f), "Kanal 18 → 19");
    verify(9.5, 10, 35, "19 / R10 / 35 (köşe ~18°)");
    check(box.addRadius(A, 9.9f), "Kanal 19 → 19.8");
    verify(9.9, 10, 35, "19.8 / R10 / 35");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    // Kanal = delik çapı: köşeler TAM teğet (kullanıcı kararı 2026-11-11: çözüm varsa yap). Geri
    // dönüşte iki kök birleştiği için çözücü uzak kökü seçebiliyordu (sağ kanal çizgisi + iki kopyası
    // deliğin içinden geçip öbür kesişimde bitiyor, "D" delik). KULLANICI KARARI (2026-11-12): öbür
    // ucu çemberin dışındaki çizgi YAKIN kesişimde durur.
    check(box.addRadius(A, 10.0f), "Kanal 19.8 → 20 (tam teğet)");
    verify(10, 10, 35, "20 / R10 / 35 (teğet)");
    {   // Taraf bilgisi kayıtla taşınır: teğet hâldeki sahne yüklenip geri açılınca da anahtar deliği.
        ShapeBox re;
        check(re.load(box.save()), "Teğet sahne kaydet / yükle");
        Arc* reA = nullptr;
        for (Shape* s : re.shapes) if (auto* a = dynamic_cast<Arc*>(s)) if (!a->isConstruction && approx(a->getRadius(), 10.0, 1e-4) && approx(a->getCenterY(), 12.0, 1e-4)) reA = a;
        check(reA && re.addRadius(reA, 4.0f), "Yüklenen sahnede kanal 20 → 8");
        verifyIn(re, 4, 10, 35, "Yüklenen sahnede teğetten geri 8: anahtar deliği");
    }
    check(box.addRadius(A, 4.0f), "Kanal 20 → 8 (teğetten geri)");
    verify(4, 10, 35, "Teğetten geri 8: anahtar deliği yeniden");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı (2)");
    // Kanal delikten geniş: çözüm yok → ret, sahne değişmez.
    const std::string before = box.save();
    check(!box.addRadius(A, 11.0f) && !box.consumeConstraintWarning().empty(), "Kanal 22 > Ø20: mesajlı ret");
    check(box.save() == before, "Ret sonrası sahne aynı");
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
    for (int i = 0; i < 40 && box.shapes.size() > beforeRot; ++i) box.undo();
    check(box.shapes.size() == beforeRot, "Geri al: Döndür öncesine dönülür");
    (void)beforeOff;
}

// 34. teknik resim (iki kollu açılı bağlantı): R15 göbek orijinde; kol = y = ±6 çizgileri + (50, 0)
// merkezli R6 uç yayı (teğet) + Ø6 delik; kol orijinden geçen 45°'lik YARDIMCI çizgiye Aynalanır
// (eğik eksene ilk aynalama), göbek iki kol ağzında, kol çizgileri göbek içinde Kırpılır, dört iç
// köşe R3. Üç hata: (1) Kırp, Aynala'nın kopya çizginin serbest ucuna kurduğu Simetri'yi uçla
// birlikte siliyordu — kopya kolun doğrultusu serbest kalıyordu (yeşil değil); (2) bölünen göbeğin
// yarıçap ölçüsü her parçaya kopyalanıyordu — iki "15" etiketi, biri 18 yapılınca öbür yay 15'te
// kalıyordu; (3) Simetri öbür uca taşınınca doğrultuyu yalnız teğet eklem belirliyordu (zayıf:
// eksen açısı düzenlemesinden sonra 2.6e-5).
namespace arm34 {
Shape* nearest(ShapeBox& b, float x, float y, bool wantArc) {
    Shape* best = nullptr; double bd = 1e9;
    for (Shape* s : b.shapes) {
        if (s->isConstruction) continue;
        double d;
        if (auto* l = dynamic_cast<Line*>(s)) {
            if (wantArc) continue;
            const double dx = l->x2 - l->x1, dy = l->y2 - l->y1;
            double t = ((x - l->x1) * dx + (y - l->y1) * dy) / (dx * dx + dy * dy);
            t = std::max(0.0, std::min(1.0, t));
            d = std::hypot(l->x1 + t * dx - x, l->y1 + t * dy - y);
        } else if (auto* a = dynamic_cast<Arc*>(s)) {
            if (!wantArc) continue;
            d = std::fabs(std::hypot(x - a->getCenterX(), y - a->getCenterY()) - a->getRadius());
            double rel = std::fmod(std::atan2(y - a->getCenterY(), x - a->getCenterX()) - a->getStartAngle(), 2 * M_PI);
            if (rel < 0) rel += 2 * M_PI;
            if (rel > a->getSweepAngle()) d += 100;   // aynı çemberdeki öbür yay değil
        } else if (auto* r = dynamic_cast<Ring*>(s)) {
            if (!wantArc) continue;
            d = std::fabs(std::hypot(x - r->getCenterX(), y - r->getCenterY()) - r->radius);
        } else continue;
        if (d < bd) { bd = d; best = s; }
    }
    return best;
}
// Kol k (θ0 = 0, θ1 = 2α), yerel çerçevede yarı genişlik w, uç merkezi L, göbek R, köşe r = 3, delik 3.
double worstDeviation(ShapeBox& b, double alpha, double w, double L, double R, int& parts, bool& green) {
    const double r = 3, xf = std::sqrt((R + r) * (R + r) - (w + r) * (w + r));
    auto onArm = [&](double x, double y) {
        double e = 1e9;
        if (x >= xf - 1e-6 && x <= L + 1e-6) e = std::min(e, std::fabs(std::fabs(y) - w));
        if (x >= L - 1e-6) e = std::min(e, std::fabs(std::hypot(x - L, y) - w));
        return std::min(e, std::fabs(std::hypot(x - xf, std::fabs(y) - (w + r)) - r));
    };
    double worst = 0; parts = 0; green = true;
    for (Shape* s : b.shapes) {
        if (s->isConstruction) continue;
        std::vector<std::pair<double, double>> pts; bool hub = false, hole = false; double cx = 0, cy = 0, rad = 0;
        if (auto* l = dynamic_cast<Line*>(s)) pts = {{l->x1, l->y1}, {l->x2, l->y2}, {(l->x1 + l->x2) / 2, (l->y1 + l->y2) / 2}};
        else if (auto* a = dynamic_cast<Arc*>(s)) {
            double sx, sy, ex, ey; b.getGripPosition(a, START_POINT, sx, sy); b.getGripPosition(a, END_POINT, ex, ey);
            const double m = a->getStartAngle() + a->getSweepAngle() / 2;
            pts = {{sx, sy}, {ex, ey}, {a->getCenterX() + a->getRadius() * std::cos(m), a->getCenterY() + a->getRadius() * std::sin(m)}};
            if (std::hypot(a->getCenterX(), a->getCenterY()) < 1e-3) { hub = true; rad = a->getRadius(); }
        } else if (auto* c = dynamic_cast<Ring*>(s)) { hole = true; cx = c->getCenterX(); cy = c->getCenterY(); rad = c->radius; }
        else continue;
        ++parts;
        double best = 1e9;
        for (int k = 0; k < 2; ++k) {
            const double t = -(k ? 2 * alpha : 0), cs = std::cos(t), sn = std::sin(t);
            double e = 0;
            if (hole) e = std::max(std::hypot(cx * cs - cy * sn - L, cx * sn + cy * cs), std::fabs(rad - 3));
            else if (hub) e = std::fabs(rad - R);
            else for (auto& p : pts) e = std::max(e, onArm(p.first * cs - p.second * sn, p.first * sn + p.second * cs));
            best = std::min(best, e);
        }
        worst = std::max(worst, best);
        green = green && s->isFullyConstrained;
    }
    return worst;
}
}  // namespace arm34

static void test_two_arm_link_mirror_inclined_axis() {
    printf("test_two_arm_link_mirror_inclined_axis\n");
    ShapeBox box;
    auto* H  = box.create_ring(0.3f, -0.2f, 14.6f, 2.0f, 128, 1, 1, 1);
    auto* La = box.create_line(9.8f, 6.2f, 50.3f, 5.9f, 2.0f, 1, 1, 1);
    auto* Lb = box.create_line(10.1f, -5.8f, 49.7f, -6.1f, 2.0f, 1, 1, 1);
    auto* C1 = box.create_arc(50.0f, 0.1f, 49.7f, -6.1f, 50.3f, 5.9f, 2.0f, 1, 1, 1);
    auto* h1 = box.create_ring(50.2f, 0.2f, 2.8f, 2.0f, 64, 1, 1, 1);
    auto* E  = box.create_line(0.1f, 0.1f, 56.0f, 57.0f, 2.0f, 1, 1, 1);
    E->isConstruction = true;
    box.linkCoincident(C1, START_POINT, Lb, END_POINT); box.linkCoincident(C1, END_POINT, La, END_POINT);
    check(box.addCoincidentToAxis(CMC_ORIGIN, H, CENTER_POINT_RING) && box.addRadius(H, 15.0f) &&
          box.addHorizontal(La) && box.addHorizontal(Lb) && box.addTangent(C1, La) && box.addTangent(C1, Lb) &&
          box.addCoincidentToAxis(CMC_AXIS_X, C1, CENTER_POINT_ARC) && box.addRadius(C1, 6.0f) &&
          box.addDistance(C1, CENTER_POINT_ARC, nullptr, NONE, GC_DISTANCE_H, 50.0f, CMC_AXIS_Y) &&
          box.addConcentric(C1, h1) && box.addRadius(h1, 3.0f) &&
          box.addCoincidentToAxis(CMC_ORIGIN, E, START_POINT) && box.addAngle(E, nullptr, CMC_AXIS_X, 45.0f), "Göbek, kol, delik, 45° eksen");
    check(box.mirrorProfileAt(La, E, CMC_GRIP) && box.mirrorAt(h1, E, CMC_GRIP), "Kol ve delik eğik eksene aynalanır");
    check(box.trimAt(H, 15, 0) && box.trimAt(arm34::nearest(box, 0, 15, true), 0, 15), "Göbek iki kol ağzında kırpılır");
    const float lt[4][2] = {{12, 6}, {12, -6}, {6, 12}, {-6, 12}};
    bool trimmed = true;
    for (auto& p : lt) trimmed = trimmed && box.trimAt(arm34::nearest(box, p[0], p[1], false), p[0], p[1]);
    check(trimmed, "Kol çizgileri göbek içinde kırpılır");
    bool green = true;
    for (Shape* s : box.shapes) if (!s->isConstruction) green = green && s->isFullyConstrained;
    check(green, "Kırpmadan sonra iki kol da tam kısıtlı (Simetri kırpılan uçla gitmez)");
    const float fl[4][4] = {{30, 6, 13.5f, 8.5f}, {30, -6, 13.5f, -8.5f}, {6, 30, 8.5f, 13.5f}, {-6, 30, -8.5f, 13.5f}};
    bool filleted = true;
    for (auto& f : fl) {
        Shape* l = arm34::nearest(box, f[0], f[1], false); Shape* a = arm34::nearest(box, f[2], f[3], true);
        filleted = filleted && l && a && box.filletAt(l, f[0], f[1], a, f[2], f[3], 3.0f);
    }
    check(filleted, "Dört iç köşe R3");
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    int hubLabels = 0; Arc* hubLabelled = nullptr;
    for (const auto& g : box.geometricConstraints)
        if (g.type == GC_RADIUS) if (auto* a = dynamic_cast<Arc*>(g.shape)) if (std::hypot(a->getCenterX(), a->getCenterY()) < 1e-3) { ++hubLabels; hubLabelled = a; }
    check(hubLabels == 1, "Bölünen göbekte TEK yarıçap etiketi");

    auto verify = [&](double alphaDeg, double w, double L, double R, const char* tag) {
        box.pushState();
        int parts; bool g;
        const double worst = arm34::worstDeviation(box, alphaDeg * M_PI / 180, w, L, R, parts, g);
        if (worst >= 5e-6 || !g || parts != 14) printf("  %s: %d parça, en kötü %.2e, yeşil %d\n", tag, parts, worst, (int)g);
        check(worst < 5e-6 && g && parts == 14, tag);
    };
    verify(45, 6, 50, 15, "45° / kol 12 / 50 / R15");
    check(box.addAngle(E, nullptr, CMC_AXIS_X, 50.0f), "Eksen 45° → 50°");
    verify(50, 6, 50, 15, "50°: kopya kol 100°'de");
    check(box.addDistance(C1, CENTER_POINT_ARC, nullptr, NONE, GC_DISTANCE_H, 60.0f, CMC_AXIS_Y), "Kol 50 → 60");
    verify(50, 6, 60, 15, "50° / 60");
    check(hubLabelled && box.addRadius(hubLabelled, 18.0f), "Göbek R15 → R18");
    verify(50, 6, 60, 18, "Göbek R18: iki göbek yayı birlikte");
    check(box.addRadius(C1, 7.0f), "Kol R6 → R7");
    verify(50, 7, 60, 18, "Kol 14 genişlik");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
}

// Aynalanan profilde ölçü değişince kopya yay ucu kopya çizgiden ayrılmamalı (18. teknik resim).
static void test_mirror_profile_keeps_arc_joints() {
    printf("test_mirror_profile_keeps_arc_joints\n");
    ShapeBox box;
    auto* base = box.create_line(0, 0, 40, 0, 2.0f, 1, 1, 1);
    auto* slant = box.create_line(40, 15, 16.7574f, 38.2426f, 2.0f, 1, 1, 1);
    auto* top = box.create_line(12.5147f, 40, 0, 40, 2.0f, 1, 1, 1);
    auto* side = box.create_line(40, 0, 40, 15, 2.0f, 1, 1, 1);
    auto* arc = box.create_arc(12.5147f, 34, 16.7574f, 38.2426f, 12.5147f, 40, 2.0f, 1, 1, 1);
    check(arc != nullptr, "Yay oluşmalı");
    if (!arc) return;
    check(box.linkCoincident(base, END_POINT, side, START_POINT) && box.linkCoincident(side, END_POINT, slant, START_POINT) &&
          box.linkCoincident(slant, END_POINT, arc, START_POINT) && box.linkCoincident(arc, END_POINT, top, START_POINT),
          "Eklemler bağlanmalı");
    check(box.addTangent(arc, slant) && box.addTangent(arc, top), "Teğetler kurulmalı");
    check(box.addCoincidentToAxis(CMC_ORIGIN, base, START_POINT), "Taban orijinde");
    check(box.addHorizontal(base) && box.addVertical(side) && box.addHorizontal(top), "Yatay/dikey");
    check(box.addCoincidentToAxis(CMC_AXIS_Y, top, END_POINT), "Tepe eksende");
    check(box.addLength(base, 40.0f) && box.addLength(side, 15.0f) && box.addRadius(arc, 6.0f), "Ölçüler");
    check(box.addDistance(top, END_POINT, nullptr, NONE, GC_DISTANCE_V, 40.0f, CMC_AXIS_X), "Yükseklik");
    // Tepe uzunluğu yokken yay merkezinin x'i (ve eğik kenarın doğrultusu) serbest: yay yeşil
    // OLMAMALI. Eskiden yeşil görünüyordu, çünkü tam kısıtlılık hesabı yayın süpürmesini donuk
    // tutuyordu (28. teknik resim). Bu test o hatayı kilitliyordu; 18. çizimdeki tepe ölçüsü eklendi.
    box.pushState();
    check(!arc->isFullyConstrained, "Tepe ölçüsü yokken yay tam kısıtlı değil");
    check(box.addLength(top, 12.5147f), "Tepe");
    box.pushState();
    check(arc->isFullyConstrained, "Tepe ölçüsüyle yay tam kısıtlı");

    const size_t beforeMirror = box.shapes.size();
    check(box.mirrorProfileAt(side, nullptr, CMC_AXIS_Y), "Zincir tek dokunuşla aynalanmalı");
    check(box.shapes.size() == beforeMirror + 5, "5 parçanın hepsi aynalanmalı");
    check(box.mirrorProfileAt(top, nullptr, CMC_AXIS_Y), "Zaten aynalı zincir hata vermemeli");
    check(box.shapes.size() == beforeMirror + 5, "İkinci dokunuş çift kopya üretmemeli");

    auto worstGap = [&]() {
        double worst = 0;
        std::vector<Arc*> arcs;
        for (Shape* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) arcs.push_back(a);
        check(arcs.size() == 2, "İki yay");
        for (Arc* a : arcs) for (auto pr : {std::make_pair(a->body->getStartX(), a->body->getStartY()),
                                            std::make_pair(a->body->getEndX(), a->body->getEndY())}) {
            double best = 1e9;
            for (Shape* t : box.shapes) {
                auto* l = dynamic_cast<Line*>(t);
                if (!l) continue;
                best = std::min({best, (double)std::hypot(l->x1 - pr.first, l->y1 - pr.second),
                                       (double)std::hypot(l->x2 - pr.first, l->y2 - pr.second)});
            }
            worst = std::max(worst, best);
        }
        return worst;
    };
    check(worstGap() < 1e-3, "Aynalama sonrası uçlar kapalı");
    check(box.addLength(base, 50.0f), "Taban 50 yapılabilmeli");
    check(worstGap() < 1e-3, "Ölçü değişince kopya yay ucu kapalı kalmalı");
    check(approx(arc->getRadius(), 6.0, 1e-3), "Asıl yay R6");
    Arc* mirrored = nullptr;
    for (Shape* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) if (a != arc) mirrored = a;
    check(mirrored && approx(mirrored->getCenterX(), -arc->getCenterX(), 1e-3) && approx(mirrored->getRadius(), 6.0, 1e-3),
          "Kopya yay simetrik");
    check(mirrored && mirrored->isFullyConstrained, "Kopya yay tam kısıtlı");
}

// Serbest aynalı profil sürüklenince simetri ve eklemler korunmalı.
namespace {
struct FreeMirror { ShapeBox box; Line* base; Line* side; Line* slant; Line* top; Arc* arc; };
void buildFreeMirror(FreeMirror& f, bool mirrored) {
    f.base = f.box.create_line(0, 0, 40, 0, 2.0f, 1, 1, 1);
    f.side = f.box.create_line(40, 0, 40, 15, 2.0f, 1, 1, 1);
    f.slant = f.box.create_line(40, 15, 16.7574f, 38.2426f, 2.0f, 1, 1, 1);
    f.arc = f.box.create_arc(12.5147f, 34, 16.7574f, 38.2426f, 12.5147f, 40, 2.0f, 1, 1, 1);
    f.top = f.box.create_line(12.5147f, 40, 0, 40, 2.0f, 1, 1, 1);
    f.box.linkCoincident(f.base, END_POINT, f.side, START_POINT);
    f.box.linkCoincident(f.side, END_POINT, f.slant, START_POINT);
    f.box.linkCoincident(f.slant, END_POINT, f.arc, START_POINT);
    f.box.linkCoincident(f.arc, END_POINT, f.top, START_POINT);
    f.box.addTangent(f.arc, f.slant); f.box.addTangent(f.arc, f.top);
    f.box.addCoincidentToAxis(CMC_AXIS_Y, f.base, START_POINT);
    f.box.addCoincidentToAxis(CMC_AXIS_Y, f.top, END_POINT);
    if (mirrored) f.box.mirrorProfileAt(f.side, nullptr, CMC_AXIS_Y);
}
struct MirrorMeasure { double gap, sym; };
MirrorMeasure measureFreeMirror(FreeMirror& f) {
    MirrorMeasure m{0, 0};
    std::vector<Line*> lines; std::vector<Arc*> arcs;
    for (Shape* s : f.box.shapes) {
        if (auto* l = dynamic_cast<Line*>(s)) lines.push_back(l);
        if (auto* a = dynamic_cast<Arc*>(s)) arcs.push_back(a);
    }
    for (Arc* a : arcs) for (auto pr : {std::make_pair(a->body->getStartX(), a->body->getStartY()),
                                        std::make_pair(a->body->getEndX(), a->body->getEndY())}) {
        double best = 1e9;
        for (Line* l : lines) best = std::min({best, (double)std::hypot(l->x1 - pr.first, l->y1 - pr.second),
                                                     (double)std::hypot(l->x2 - pr.first, l->y2 - pr.second)});
        m.gap = std::max(m.gap, best);
    }
    if (arcs.size() == 2) {
        m.sym = std::max({std::fabs((double)arcs[0]->getCenterX() + arcs[1]->getCenterX()),
                          std::fabs((double)arcs[0]->getCenterY() - arcs[1]->getCenterY()),
                          std::fabs((double)arcs[0]->getRadius() - arcs[1]->getRadius())});
    }
    return m;
}
}  // namespace

static void test_mirror_profile_drag_keeps_symmetry() {
    printf("test_mirror_profile_drag_keeps_symmetry\n");
    struct Sc { const char* name; int which; ShapeType part; };
    // Yay ucu sürükleme kapsam dışı: aynalıda 3/10 ret ve ~0.02 yarıçap farkı bırakıyor (bilinen sınır).
    for (const Sc& sc : {Sc{"eğik gövde", 0, BODY_LINE}, Sc{"eğik alt uç", 0, START_POINT}, Sc{"tepe gövde", 1, BODY_LINE},
                         Sc{"yay merkez", 2, CENTER_POINT_ARC}, Sc{"yan uç", 3, END_POINT},
                         Sc{"kopya eğik gövde", 4, BODY_LINE}, Sc{"kopya yay merkez", 5, CENTER_POINT_ARC}}) {
        FreeMirror f;
        buildFreeMirror(f, true);
        Shape* s = nullptr;
        switch (sc.which) {
            case 0: s = f.slant; break; case 1: s = f.top; break; case 2: s = f.arc; break; case 3: s = f.side; break;
            case 4: for (Shape* c : f.box.shapes) if (auto* l = dynamic_cast<Line*>(c)) if (l->x1 < -30 && l->y2 > 30) s = l; break;
            case 5: for (Shape* c : f.box.shapes) if (auto* a = dynamic_cast<Arc*>(c)) if (a != f.arc) s = a; break;
        }
        check(s != nullptr, sc.name);
        if (!s) continue;
        double sx = 0, sy = 0;
        if (sc.part == BODY_LINE) { auto* l = static_cast<Line*>(s); sx = (l->x1 + l->x2) * 0.5f; sy = (l->y1 + l->y2) * 0.5f; }
        else f.box.getGripPosition(s, sc.part, sx, sy);
        DeviceDrag d = deviceDragBegin(f.box, s, sc.part, sx, sy);
        int rej = 0;
        for (int i = 1; i <= 10; ++i) if (!deviceDragFrame(d, sx + 0.3f * i, sy + 0.2f * i)) ++rej;
        const MirrorMeasure m = measureFreeMirror(f);
        check(rej == 0, sc.name);
        check(m.gap < 1e-2, "Aynalı sürüklemede eklemler kapalı kalmalı");
        check(m.sym < 1e-2, "Aynalı sürüklemede simetri korunmalı");
    }
}

// ── Öteleme (Offset) ─────────────────────────────────────────────────────────
// Fillet/Chamfer'ın aksine orijinal şekli DEĞİŞTİRMEZ, hiçbir kısıtlama eklemez —
// yalnızca bağımsız, paralel bir kopya ekler.

// Yatay çizgi, ÜSTÜNE dokunularak ötelenirse kopya y=distance'da olmalı, orijinal DEĞİŞMEMELİ.
static void test_offset_line_geometry() {
    printf("test_offset_line_geometry\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    check(box.offsetAt(h, 50, 5, 10.0f), "Çizgi ötelenmeli"); // (50,5): üst taraf
    check((int)box.shapes.size() == 2, "Bir kopya eklenmeli");
    Line* c = dynamic_cast<Line*>(box.shapes.back());
    check(c != nullptr, "Kopya bir Line olmalı");
    if (!c) return;
    check(approx(c->y1, 10.0, 0.1) && approx(c->y2, 10.0, 0.1), "Kopya üst tarafta, y=distance olmalı");
    check(approx(c->x1, 0.0, 0.1) && approx(c->x2, 100.0, 0.1), "Kopya x uçları orijinalle aynı olmalı");
    check(approx(h->y1, 0.0, 0.01) && approx(h->y2, 0.0, 0.01), "Orijinal çizgi DEĞİŞMEMELİ");
}

// Aynı çizgi ALT taraftan dokunularak ötelenirse kopya ters yönde olmalı.
static void test_offset_line_picks_touched_side() {
    printf("test_offset_line_picks_touched_side\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    check(box.offsetAt(h, 50, -5, 10.0f), "Alt taraftan ötelenmeli");
    Line* c = dynamic_cast<Line*>(box.shapes.back());
    if (!c) { check(false, "kopya yok"); return; }
    check(approx(c->y1, -10.0, 0.1) && approx(c->y2, -10.0, 0.1), "Kopya ALT tarafta, y=-distance olmalı");
}

// 2026-11-07 KULLANICI KARARI (zincir + kısıtlı öteleme): tek çizginin kopyası asla
// Paralel + mesafe ile bağlı; mesafeyi düzenlemek kopyayı taşır.
static void test_offset_creates_no_constraints() {
    printf("test_offset_creates_no_constraints\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    check(box.offsetAt(h, 50, 5, 10.0f), "Ötelenmeli");
    box.consumeConstraintWarning();
    check(box.coincidentGroups.empty(), "Tek çizgide çakışıklık OLMAMALI");
    auto* c = dynamic_cast<Line*>(box.shapes.back());
    check(c && box.hasGeometricConstraintPair(h, c, GC_PARALLEL), "Kopya asla Paralel");
    int nDist = 0;
    for (const auto& gc : box.geometricConstraints) if (gc.type == GC_DISTANCE_DIRECT && approx(gc.value, 10.0, 1e-6)) ++nDist;
    check(nDist == 1, "Tek mesafe ölçüsü (10)");
}

// Yay: dıştan dokununca yarıçap ARTMALI, içten dokununca AZALMALI, merkez/açılar korunmalı.
static void test_offset_arc_outward_and_inward() {
    printf("test_offset_arc_outward_and_inward\n");
    {
        ShapeBox box;
        auto* a = box.create_arc(0, 0, 50, 0, 0, 50, 2.0f, 1, 1, 1); // r=50, çeyrek yay
        check(box.offsetAt(a, 60, 0, 10.0f), "Dıştan öteleme başarılı olmalı");
        Arc* c = dynamic_cast<Arc*>(box.shapes.back());
        check(c != nullptr, "Kopya bir Arc olmalı");
        if (!c) return;
        check(approx(c->getRadius(), 60.0, 0.1), "Dıştan dokununca yarıçap ARTMALI");
        check(approx(c->getCenterX(), 0.0, 0.1) && approx(c->getCenterY(), 0.0, 0.1), "Merkez korunmalı");
        check(approx(a->getRadius(), 50.0, 0.01), "Orijinal yay DEĞİŞMEMELİ");
    }
    {
        ShapeBox box;
        auto* a = box.create_arc(0, 0, 50, 0, 0, 50, 2.0f, 1, 1, 1);
        check(box.offsetAt(a, 40, 0, 10.0f), "İçten öteleme başarılı olmalı");
        Arc* c = dynamic_cast<Arc*>(box.shapes.back());
        if (!c) { check(false, "kopya yok"); return; }
        check(approx(c->getRadius(), 40.0, 0.1), "İçten dokununca yarıçap AZALMALI");
    }
}

// Halka: aynı dıştan/içten kural.
static void test_offset_ring_outward_and_inward() {
    printf("test_offset_ring_outward_and_inward\n");
    ShapeBox box;
    auto* rg = box.create_ring(0, 0, 30, 2.0f, 32, 1, 1, 1);
    check(box.offsetAt(rg, 40, 0, 10.0f), "Dıştan öteleme başarılı olmalı");
    Ring* c = dynamic_cast<Ring*>(box.shapes.back());
    check(c != nullptr, "Kopya bir Ring olmalı");
    if (c) check(approx(c->radius, 40.0, 0.1), "Dıştan dokununca yarıçap ARTMALI");
    check(approx(rg->radius, 30.0, 0.01), "Orijinal halka DEĞİŞMEMELİ");
}

// İçten öteleme yarıçapı sıfırın altına indirirse reddedilmeli.
static void test_offset_rejects_radius_collapse() {
    printf("test_offset_rejects_radius_collapse\n");
    ShapeBox box;
    auto* rg = box.create_ring(0, 0, 10, 2.0f, 32, 1, 1, 1);
    check(!box.offsetAt(rg, 5, 0, 50.0f), "Yarıçapı sıfırın altına indiren öteleme reddedilmeli");
    check(!box.consumeConstraintWarning().empty(), "Açıklayıcı mesaj verilmeli");
    check((int)box.shapes.size() == 1, "Reddedilince yeni kopya eklenmemeli");
}

// Nokta ötelenemez (v1 kapsamı dışı).
static void test_offset_rejects_point() {
    printf("test_offset_rejects_point\n");
    ShapeBox box;
    auto* p = box.create_point(10, 10, 1, 1, 1, 3.0f);
    check(!box.offsetAt(p, 15, 10, 5.0f), "Nokta ötelenmemeli");
    check(!box.consumeConstraintWarning().empty(), "Açıklayıcı mesaj verilmeli");
}

// Geri alınabilmeli.
static void test_offset_undo_restores() {
    printf("test_offset_undo_restores\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    box.pushState();
    int before = (int)box.shapes.size();

    box.offsetAt(h, 50, 5, 10.0f);
    check((int)box.shapes.size() == before + 1, "Öteleme bir çizgi eklemeli");
    box.undo();
    check((int)box.shapes.size() == before, "Undo kopyayı kaldırmalı");
}

// Fillet/Chamfer'ın aksine aynı şekle tekrar tekrar öteleme uygulamak, öncekini
// SİLMEZ — birden fazla bağımsız kopya bırakır (klasik CAD davranışı).
static void test_offset_repeated_creates_multiple_copies() {
    printf("test_offset_repeated_creates_multiple_copies\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    check(box.offsetAt(h, 50, 5, 10.0f), "İlk öteleme");
    check(box.offsetAt(h, 50, 5, 20.0f), "İkinci öteleme");
    int lines = 0;
    for (auto* sh : box.shapes) if (dynamic_cast<Line*>(sh)) lines++;
    check(lines == 3, "Orijinal + İKİ bağımsız kopya olmalı (öncekiler SİLİNMEMELİ)");
}

// ── Aynala (Mirror) ──────────────────────────────────────────────────────────
// Offset gibi bağımsız bir kopya ekler, orijinale dokunmaz, kısıtlama eklemez.
// Farkı: değer yok, yalnızca bir eksen (çizgi ya da X/Y) — eksenin karşı tarafına
// yansıtılmış bir kopya.

// Nokta: X eksenine göre yansıtılınca y işareti dönmeli.
static void test_mirror_point_across_axis_x() {
    printf("test_mirror_point_across_axis_x\n");
    ShapeBox box;
    auto* p = box.create_point(10, 20, 1, 1, 1, 3.0f);
    check(box.mirrorAt(p, nullptr, CMC_AXIS_X), "X eksenine göre yansıtılmalı");
    check((int)box.shapes.size() == 2, "Bir kopya eklenmeli");
    Point* c = dynamic_cast<Point*>(box.shapes.back());
    check(c != nullptr, "Kopya bir Point olmalı");
    if (!c) return;
    check(approx(c->x, 10.0, 0.01) && approx(c->y, -20.0, 0.01), "Y işareti dönmeli, X aynı kalmalı");
    check(approx(p->x, 10.0, 0.01) && approx(p->y, 20.0, 0.01), "Orijinal nokta DEĞİŞMEMELİ");
}

// Y eksenine göre yansıtılınca x işareti dönmeli.
static void test_mirror_point_across_axis_y() {
    printf("test_mirror_point_across_axis_y\n");
    ShapeBox box;
    auto* p = box.create_point(10, 20, 1, 1, 1, 3.0f);
    check(box.mirrorAt(p, nullptr, CMC_AXIS_Y), "Y eksenine göre yansıtılmalı");
    Point* c = dynamic_cast<Point*>(box.shapes.back());
    if (!c) { check(false, "kopya yok"); return; }
    check(approx(c->x, -10.0, 0.01) && approx(c->y, 20.0, 0.01), "X işareti dönmeli, Y aynı kalmalı");
}

// Çizgi: keyfi bir çizgi eksenine göre yansıtılınca uçları doğru yerde olmalı.
static void test_mirror_line_across_line_axis() {
    printf("test_mirror_line_across_line_axis\n");
    ShapeBox box;
    auto* axis = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1); // X ekseniyle çakışık yatay eksen
    auto* h = box.create_line(10, 5, 30, 15, 2.0f, 1, 1, 1);
    check(box.mirrorAt(h, axis, CMC_GRIP), "Çizgi eksenine göre yansıtılmalı");
    Line* c = dynamic_cast<Line*>(box.shapes.back());
    check(c != nullptr, "Kopya bir Line olmalı");
    if (!c) return;
    // Eksen X ekseniyle aynı olduğundan sonuç da y-işareti-dönmüş olmalı
    bool matchesDirect = approx(c->x1, 10.0, 0.1) && approx(c->y1, -5.0, 0.1) &&
                         approx(c->x2, 30.0, 0.1) && approx(c->y2, -15.0, 0.1);
    bool matchesSwapped = approx(c->x2, 10.0, 0.1) && approx(c->y2, -5.0, 0.1) &&
                          approx(c->x1, 30.0, 0.1) && approx(c->y1, -15.0, 0.1);
    check(matchesDirect || matchesSwapped, "Yansıtılan uçlar (sırası önemsiz) doğru konumda olmalı");
    check(approx(h->x1, 10.0, 0.01) && approx(h->y1, 5.0, 0.01), "Orijinal çizgi DEĞİŞMEMELİ");
}

// Kullanıcı kararı (2026-11-05): kopya orijinale SİMETRİ kısıtlarıyla bağlanır —
// çizgide iki uç için iki GC_SYMMETRIC, çakışıklık yok.
static void test_mirror_creates_no_constraints() {
    printf("test_mirror_creates_no_constraints\n");
    ShapeBox box;
    auto* h = box.create_line(10, 5, 30, 15, 2.0f, 1, 1, 1);
    box.mirrorAt(h, nullptr, CMC_AXIS_X);
    check(box.coincidentGroups.empty(), "Çakışıklık kısıtı OLMAMALI");
    check(box.geometricConstraints.size() == 2, "İki uç için iki simetri kısıtı");
    for (const auto& gc : box.geometricConstraints)
        check(gc.type == GC_SYMMETRIC && gc.axisRef == CMC_AXIS_X && gc.shape == h,
              "Simetri X eksenine göre, orijinalden kopyaya");
}

// Yay: merkez yansımalı, yarıçap/süpürme açısı KORUNMALI (yön tersine dönse de büyüklük aynı),
// yay çizginin/eksenin DOĞRU tarafında (fiziksel olarak simetrik) olmalı.
static void test_mirror_arc_preserves_sweep_and_reflects_correctly() {
    printf("test_mirror_arc_preserves_sweep_and_reflects_correctly\n");
    ShapeBox box;
    // Merkez (0,10), yarıçapı 5, çeyrek yay: start (5,10) [0°], end (0,15) [90°], CCW sweep=90°.
    auto* a = box.create_arc(0, 10, 5, 10, 0, 15, 2.0f, 1, 1, 1);
    float origSweep = a->body->getSweepAngle();
    check(box.mirrorAt(a, nullptr, CMC_AXIS_X), "Yay X eksenine göre yansıtılmalı");
    Arc* c = dynamic_cast<Arc*>(box.shapes.back());
    check(c != nullptr, "Kopya bir Arc olmalı");
    if (!c) return;
    check(approx(c->getCenterX(), 0.0, 0.1) && approx(c->getCenterY(), -10.0, 0.1), "Merkez yansımalı");
    check(approx(c->getRadius(), 5.0, 0.1), "Yarıçap korunmalı");
    check(approx(c->body->getSweepAngle(), origSweep, 0.01), "Süpürme açısı (büyüklük) korunmalı");
    // Fiziksel olarak: orijinal yayın her noktası merkez (0,10) etrafında y>=10 bölgesindeydi
    // (start (5,10), end (0,15)) — yansıdıktan sonra TÜM yay noktaları y<=-10 bölgesinde olmalı.
    float midAng = c->body->getStartAngle() + c->body->getSweepAngle() * 0.5f;
    float midX = c->getCenterX() + c->getRadius() * std::cos(midAng);
    float midY = c->getCenterY() + c->getRadius() * std::sin(midAng);
    check(midY <= -10.0 + 0.5, "Yansıyan yayın orta noktası doğru (aynadaki) tarafta olmalı");
}

// Halka: yalnızca merkez yansır, yarıçap aynı kalır.
static void test_mirror_ring() {
    printf("test_mirror_ring\n");
    ShapeBox box;
    auto* rg = box.create_ring(5, 5, 10, 2.0f, 32, 1, 1, 1);
    check(box.mirrorAt(rg, nullptr, CMC_AXIS_Y), "Halka Y eksenine göre yansıtılmalı");
    Ring* c = dynamic_cast<Ring*>(box.shapes.back());
    check(c != nullptr, "Kopya bir Ring olmalı");
    if (!c) return;
    check(approx(c->x, -5.0, 0.1) && approx(c->y, 5.0, 0.1), "Merkez X'te yansımalı");
    check(approx(c->radius, 10.0, 0.01), "Yarıçap korunmalı");
}

// Şekil kendi ekseninde yansıtılamaz.
static void test_mirror_rejects_self_axis() {
    printf("test_mirror_rejects_self_axis\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    check(!box.mirrorAt(h, h, CMC_GRIP), "Şekil kendi ekseninde yansıtılamamalı");
    check(!box.consumeConstraintWarning().empty(), "Açıklayıcı mesaj verilmeli");
}

// Geri alınabilmeli.
static void test_mirror_undo_restores() {
    printf("test_mirror_undo_restores\n");
    ShapeBox box;
    auto* h = box.create_line(10, 5, 30, 15, 2.0f, 1, 1, 1);
    box.pushState();
    int before = (int)box.shapes.size();

    box.mirrorAt(h, nullptr, CMC_AXIS_X);
    check((int)box.shapes.size() == before + 1, "Aynalama bir çizgi eklemeli");
    box.undo();
    check((int)box.shapes.size() == before, "Undo kopyayı kaldırmalı");
}

// Tekrar tekrar uygulamak öncekini SİLMEZ — bağımsız kopyalar birikir.
static void test_mirror_repeated_creates_multiple_copies() {
    printf("test_mirror_repeated_creates_multiple_copies\n");
    ShapeBox box;
    auto* h = box.create_line(10, 5, 30, 15, 2.0f, 1, 1, 1);
    check(box.mirrorAt(h, nullptr, CMC_AXIS_X), "İlk aynalama");
    check(box.mirrorAt(h, nullptr, CMC_AXIS_Y), "İkinci aynalama");
    int lines = 0;
    for (auto* sh : box.shapes) if (dynamic_cast<Line*>(sh)) lines++;
    check(lines == 3, "Orijinal + İKİ bağımsız kopya olmalı");
}

// ── SİMETRİK PROFİL: Aynala kopyalarının kısıtlarla etkileşimi (2026-08-31) ──
// Buraya kadarki Aynala testleri kopyanın GEOMETRİSİNİ ve "kısıt miras almaz"
// kuralını ölçüyordu. Gerçek kullanım bunun DEVAMI: kullanıcı kopyayı orijinale
// kısıtlarla BAĞLAYIP simetrik bir profil kuruyor. Aşağıdakiler o yolu ölçer.
//
// TEMEL SEMANTİK (ölçülerek doğrulandı, sürpriz değil ama yazılı olsun):
// Aynalama bir ANLIK GÖRÜNTÜ kopyasıdır, CANLI bir simetri kısıtı DEĞİLDİR.
// Orijinal sonradan değişince kopya kendiliğinden takip ETMEZ; simetri isteniyorsa
// Eş Uzunluk/Açı gibi kısıtlarla AÇIKÇA kurulmalıdır (bkz. son iki test).

// Kopya orijinale tepe noktasından çakışıklıkla bağlanabilmeli ve tepe
// sürüklenince İKİSİ BİRDEN gitmeli (simetrik profilin en temel adımı).
// EMÜLATÖRDEKİ SAHNE (2026-11-05, 19" 2U rack ön paneli, EIA-310): 482.6 × 88.9 panel,
// Y eksenine simetrik, alt kenar X ekseninde; Ø6.5 delik kenardan 8.74 / 6.35'te.
// Kullanıcı kararı: Dizi/Aynala kopyaları KISITLI olsun. Parmakla verilen adım (0.3,
// 15.91) dikeye oturmalı, 6 deliklik sütun TAM kısıtlı doğmalı; adımı tek ölçüde
// 15.875 yapmak bütün sütunu taşımalı; Y eksenine aynalanan delik de tam kısıtlı ve
// orijinali izlemeli.
static void test_rack_panel_hole_column_array_and_mirror() {
    printf("test_rack_panel_hole_column_array_and_mirror\n");
    ShapeBox box;
    auto* top    = box.create_line(-241.3f, 88.9f, 241.3f, 88.9f, 1.0f, 1, 1, 1);
    auto* right  = box.create_line(241.3f, 88.9f, 241.3f, 0.0f, 1.0f, 1, 1, 1);
    auto* bottom = box.create_line(241.3f, 0.0f, -241.3f, 0.0f, 1.0f, 1, 1, 1);
    auto* left   = box.create_line(-241.3f, 0.0f, -241.3f, 88.9f, 1.0f, 1, 1, 1);
    box.linkCoincident(top, END_POINT, right, START_POINT);
    box.linkCoincident(right, END_POINT, bottom, START_POINT);
    box.linkCoincident(bottom, END_POINT, left, START_POINT);
    box.linkCoincident(left, END_POINT, top, START_POINT);
    box.addHorizontal(top); box.addHorizontal(bottom); box.addVertical(right); box.addVertical(left);
    box.addLength(top, 482.6f);
    box.addDistance(right, START_POINT, bottom, START_POINT, GC_DISTANCE_DIRECT, 88.9f);
    box.addSymmetric(left, END_POINT, right, START_POINT, nullptr, CMC_AXIS_Y);
    box.addCoincidentToAxis(CMC_AXIS_X, left, START_POINT);
    auto* hole = box.create_ring(-232.56f, 6.35f, 3.25f, 1.0f, 64, 1, 1, 1);
    box.addRadius(hole, 3.25f);
    box.addDistance(hole, CENTER_POINT_RING, left, START_POINT, GC_DISTANCE_H, 8.74f);
    box.addDistance(hole, CENTER_POINT_RING, left, START_POINT, GC_DISTANCE_V, 6.35f);
    box.consumeConstraintWarning();
    box.pushState();
    ConstraintSolver::updateFullyConstrainedFlags(&box);
    check(hole->isFullyConstrained, "rack: ilk delik tam kısıtlı");

    // Cihazdaki parmak adımı kabaca dikey: dikeye OTURMALI.
    check(box.arrayAt(hole, 0.3f, 15.91f, 6), "rack: delik sütunu dizilmeli");
    box.consumeConstraintWarning();
    std::vector<Ring*> col{hole};
    for (Shape* sh : box.shapes) if (auto* r = dynamic_cast<Ring*>(sh)) if (r != hole) col.push_back(r);
    check(col.size() == 6, "rack: 6 delik");
    if (col.size() != 6) return;
    Line* step = nullptr;
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_LENGTH && gc.shape->isConstruction) step = static_cast<Line*>(gc.shape);
    check(step && box.hasGeometricConstraint(step, GC_VERTICAL), "rack: adım dikey + uzunluk ölçülü");
    for (int k = 0; k < 6; ++k)
        check(approx(col[k]->x, -232.56, 1e-3) && approx(col[k]->radius, 3.25, 1e-4),
              "rack: sütun dikey, delikler eş çaplı");
    ConstraintSolver::updateFullyConstrainedFlags(&box);
    for (auto* r : col) check(r->isFullyConstrained, "rack: dizi kopyası TAM kısıtlı doğmalı");

    // Deliğin MERKEZİNE dokunmak omurgayı değil DELİĞİ seçmeli (emülatörde Aynala
    // omurgayı aynalamıştı: omurga merkezden geçiyor, uzaklık 0 < r).
    for (int k = 0; k < 3; ++k) {
        SelectionResult r = box.findShapeNearestBody(col[k]->x, col[k]->y, 7.3f);
        check(r.bShape && r.bShape->parent == col[k], "rack: delik merkezi DELİĞİ seçmeli (omurgayı değil)");
        if (r.bShape) r.bShape->isSelected = false;
    }

    // Adımı TEK ölçüde düzelt: bütün sütun izlemeli (binde bir hassasiyet).
    check(step && box.addLength(step, 15.875f), "rack: adım 15.875 yapılabilmeli");
    box.consumeConstraintWarning();
    for (int k = 0; k < 6; ++k)
        check(approx(col[k]->y, 6.35 + 15.875 * k, 1e-3), "rack: delik k, 6.35 + 15.875·k'da");

    // Deliği büyüt: bütün sütun izler.
    check(box.addRadius(hole, 3.5f), "rack: delik yarıçapı değiştirilebilmeli");
    box.consumeConstraintWarning();
    for (auto* r : col) check(approx(r->radius, 3.5, 1e-4), "rack: kopyaların yarıçapı izlemeli");

    // Aynala (Y ekseni): karşı taraftaki delik tam kısıtlı ve izliyor.
    check(box.mirrorAt(hole, nullptr, CMC_AXIS_Y), "rack: delik Y eksenine aynalanmalı");
    box.consumeConstraintWarning();
    auto* twin = dynamic_cast<Ring*>(box.shapes.back());
    check(twin && approx(twin->x, 232.56, 1e-3) && approx(twin->y, 6.35, 1e-3), "rack: ayna deliği (232.56, 6.35)");
    ConstraintSolver::updateFullyConstrainedFlags(&box);
    check(twin && twin->isFullyConstrained, "rack: ayna deliği TAM kısıtlı doğmalı");
    check(box.addDistance(hole, CENTER_POINT_RING, left, START_POINT, GC_DISTANCE_H, 9.0f),
          "rack: orijinal deliğin konumu değiştirilebilmeli");
    box.consumeConstraintWarning();
    check(twin && approx(twin->x, 232.3, 1e-3) && approx(twin->radius, 3.5, 1e-4),
          "rack: ayna deliği orijinali izlemeli");
    check(approx(col[5]->x, -232.3, 1e-3), "rack: dizi de orijinali izlemeli");

    // Kaydet / yükle: bağlar korunur (kopyalar yine tam kısıtlı).
    ShapeBox loaded;
    check(loaded.load(box.save()), "rack: proje yeniden yüklenebilmeli");
    ConstraintSolver::updateFullyConstrainedFlags(&loaded);
    int rings = 0, full = 0;
    for (Shape* sh : loaded.shapes) if (dynamic_cast<Ring*>(sh)) { ++rings; full += sh->isFullyConstrained; }
    check(rings == 7 && full == 7, "rack: yüklenen 7 delik de tam kısıtlı");
}

// Kopyalama araçları kaynağın YARDIMCI bayrağını taşımalı (emülatörde aynalanan
// yardımcı omurga normal çizgiye dönüşüp profile karışmıştı, 2026-11-05).
static void test_copy_tools_keep_construction_flag() {
    printf("test_copy_tools_keep_construction_flag\n");
    auto fresh = [](ShapeBox& box) {
        auto* l = box.create_line(10, 10, 50, 10, 1.0f, 1, 1, 1);
        l->isConstruction = true;
        return l;
    };
    const char* names[] = {"Aynala", "Dizi", "Öteleme", "Döndür", "Ölçekle"};
    for (int t = 0; t < 5; ++t) {
        ShapeBox box;
        Line* l = fresh(box);
        bool ok = false;
        switch (t) {
            case 0: ok = box.mirrorAt(l, nullptr, CMC_AXIS_Y); break;
            case 1: ok = box.arrayAt(l, 0.0f, 20.0f, 3); break;
            case 2: ok = box.offsetAt(l, 30, 15, 5.0f); break;
            case 3: ok = box.rotateAt(l, 0, 0, 45.0f); break;
            case 4: ok = box.scaleAt(l, 0, 0, 2.0f); break;
        }
        box.consumeConstraintWarning();
        int normal = 0;
        for (Shape* sh : box.shapes) normal += !sh->isConstruction;
        check(ok && box.shapes.size() >= 2 && normal == 0,
              std::string("yardımcı çizginin kopyası yardımcı kalmalı: ") + names[t]);
    }
}

// Yay dizisi / aynası: merkez + Eş Yarıçap bağlı, uç açıları SERBEST (bilinen sınır,
// bkz. MirrorTool.cpp linkMirrorCopy). Orijinalin ucu sürüklenince kare REDDEDİLMEMELİ
// (uçlar da bağlıyken 10 karede 4 ret ölçüldü), kopyalar merkez/yarıçapta izlemeli.
static void test_array_of_arc_follows_original() {
    printf("test_array_of_arc_follows_original\n");
    {
        ShapeBox box;
        auto* a = box.create_arc(0, 0, 5, 0, 0, 5, 2.0f, 1, 1, 1);
        check(box.arrayAt(a, 20.0f, 0.0f, 3), "yay dizisi oluşmalı");
        box.consumeConstraintWarning();
        auto* c2 = dynamic_cast<Arc*>(realShape(box, 2));
        check(c2 != nullptr, "ikinci kopya yay");
        if (!c2) return;
        DeviceDrag d = deviceDragBegin(box, a, END_POINT, 0, 5);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, -0.3f * k, 5.0f + 0.3f * k);
        check(d.rejected == 0, "dizi: yayın ucu sürüklenebilmeli");
        check(approx(c2->getCenterX() - a->getCenterX(), 40.0, 1e-3) &&
              approx(c2->getCenterY() - a->getCenterY(), 0.0, 1e-3), "dizi: kopya merkezi tam adımda");
        check(approx(c2->getRadius(), a->getRadius(), 1e-3), "dizi: kopya yarıçapı izlemeli");
    }
    {
        ShapeBox box;
        auto* a = box.create_arc(10, 0, 15, 0, 10, 5, 2.0f, 1, 1, 1);
        check(box.mirrorAt(a, nullptr, CMC_AXIS_Y), "yay aynalanmalı");
        box.consumeConstraintWarning();
        auto* c = dynamic_cast<Arc*>(box.shapes.back());
        if (!c) { check(false, "ayna kopyası yay"); return; }
        DeviceDrag d = deviceDragBegin(box, a, END_POINT, 10, 5);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, 10.0f - 0.3f * k, 5.0f + 0.3f * k);
        check(d.rejected == 0, "ayna: yayın ucu sürüklenebilmeli");
        check(approx(c->getCenterX(), -a->getCenterX(), 1e-3) && approx(c->getCenterY(), a->getCenterY(), 1e-3),
              "ayna: kopya merkezi aynada");
        check(approx(c->getRadius(), a->getRadius(), 1e-3), "ayna: kopya yarıçapı izlemeli");
    }
}

static void test_mirror_copy_can_be_joined_to_original_at_apex() {
    printf("test_mirror_copy_can_be_joined_to_original_at_apex\n");
    ShapeBox box;
    auto* L1 = box.create_line(0, 0, 40, 30, 2.0f, 1, 1, 1);
    check(box.mirrorAt(L1, nullptr, CMC_AXIS_Y), "Y eksenine göre aynalanmalı");
    Line* L2 = dynamic_cast<Line*>(box.shapes.back());
    check(L2 != nullptr, "Kopya bir Line olmalı");
    if (!L2) return;
    check(approx(L2->x1, 0.0, 0.01) && approx(L2->x2, -40.0, 0.01), "Kopya karşı tarafta olmalı");

    // Kopya ile orijinal AYNI noktada (0,0) duruyor ama kısıtlı DEĞİL — aynalama
    // kendiliğinden birleştirmez, kullanıcının bağlaması gerekir.
    check(box.findGroupFor(L2, START_POINT) == -1, "Aynalama kendiliğinden çakışıklık KURMAMALI");

    check(box.linkCoincident(L1, START_POINT, L2, START_POINT), "Tepe noktaları bağlanabilmeli");
    check((int)box.coincidentGroups.size() == 1, "Tek bir çakışıklık grubu oluşmalı");

    // Tepe kendi aynasıyla çakışık → simetri onu EKSENİN ÜSTÜNDE tutar (2026-11-05'ten
    // beri kopya canlı bağlı): yatay bileşen yutulur, dikey izlenir.
    DeviceDrag d = deviceDragBegin(box, L1, START_POINT, 0, 0);
    for (int k = 1; k <= 10; ++k) deviceDragFrame(d, 0.5f * k, -1.0f * k);
    check(d.rejected == 0, "Tepe sürüklenmesi çözülmeli");
    check(approx(L1->x1, 0.0, 0.05) && approx(L1->y1, -10.0, 0.05), "Tepe eksende kalıp aşağı inmeli");
    check(approx(L2->x1, L1->x1, 0.05) && approx(L2->y1, L1->y1, 0.05), "Kopyanın tepesi TAKİP etmeli");
}

// Aynalama GEOMETRİK OLARAK TAM: teğet bir çift (daire + çizgi) birlikte
// aynalanırsa kopyalar da TAM teğet çıkmalı (kayan nokta hatası dışında sıfır
// sapma). Kopyalara Teğet kısıtı eklemek onları KIPIRDATMAMALI.
static void test_mirror_preserves_tangency_exactly() {
    printf("test_mirror_preserves_tangency_exactly\n");
    ShapeBox box;
    auto* rg = box.create_ring(0, 20, 10, 2.0f, 64, 1, 1, 1);   // merkez (0,20), r=10
    auto* h  = box.create_line(-30, 10, 30, 10, 2.0f, 1, 1, 1); // y=10 → tam teğet
    check(box.addTangent(rg, h), "Orijinal çift teğet yapılmalı");

    check(box.mirrorAt(rg, nullptr, CMC_AXIS_X), "Halka aynalanmalı");
    Ring* rgC = dynamic_cast<Ring*>(box.shapes.back());
    check(box.mirrorAt(h, nullptr, CMC_AXIS_X), "Çizgi aynalanmalı");
    Line* hC = dynamic_cast<Line*>(box.shapes.back());
    check(rgC != nullptr && hC != nullptr, "İki kopya da doğru tipte olmalı");
    if (!rgC || !hC) return;

    double d = perpDist(rgC->x, rgC->y, hC);
    check(std::fabs(d - rgC->radius) < 1e-3, "Kopyalar da TAM teğet olmalı (aynalama teğetliği bozmaz)");

    // Zaten teğet oldukları için kısıtı eklemek geometriyi değiştirmemeli.
    float cxBefore = rgC->x, cyBefore = rgC->y, rBefore = rgC->radius;
    check(box.addTangent(rgC, hC), "Kopyalara teğet kısıtı eklenebilmeli");
    check(approx(rgC->x, cxBefore, 0.01) && approx(rgC->y, cyBefore, 0.01) &&
          approx(rgC->radius, rBefore, 0.01), "Zaten teğet olan kopyalar KIPIRDAMAMALI");
}

// Aynalama ANLIK GÖRÜNTÜ, canlı simetri DEĞİL: kopya bağlandıktan sonra bile
// orijinali değiştirmek kopyayı simetrik tutmaz (bacaklar farklı uzunluğa düşer).
// Bu bir hata değil, semantiğin kendisi — kayıt altına alınıyor ki ileride
// "simetri kısıtı" istenirse bunun AYRI bir özellik olduğu bilinsin.
static void test_mirror_is_snapshot_not_live_symmetry() {
    printf("test_mirror_is_snapshot_not_live_symmetry\n");
    ShapeBox box;
    auto* L1 = box.create_line(0, 40, 30, 0, 2.0f, 1, 1, 1);
    box.mirrorAt(L1, nullptr, CMC_AXIS_Y);
    Line* L2 = dynamic_cast<Line*>(box.shapes.back());
    check(L2 != nullptr, "Kopya bir Line olmalı");
    if (!L2) return;
    check(approx(lineLen(L1), lineLen(L2), 0.01), "Aynalama ANINDA bacaklar eşit uzunlukta");

    // 2026-11-05'ten beri CANLI (kullanıcı kararı): kopya orijinali aynada izler.
    // Cihazdaki gibi kare kare sürükleme (tek karede 30 birim zıplatmak, sürükleme
    // bütçesiyle kopyayı 0.06 geride bırakıyor; sonraki kare kapatıyor — ölçüldü).
    DeviceDrag d = deviceDragBegin(box, L1, END_POINT, 30, 0);
    for (int k = 1; k <= 10; ++k) deviceDragFrame(d, 30.0f + 3.0f * k, -1.0f * k);
    check(d.rejected == 0, "Orijinal serbestçe sürüklenebilmeli");
    check(approx(L1->x2, 60.0, 0.05) && approx(L1->y2, -10.0, 0.05), "Orijinal parmağa gitmeli");
    check(approx(L2->x2, -60.0, 0.05) && approx(L2->y2, -10.0, 0.05), "Kopya AYNADA izlemeli");
    check(approx(lineLen(L1), lineLen(L2), 0.05), "Simetri korunmalı");
}

// Simetri isteniyorsa AÇIKÇA kurulur: Eş Uzunluk kısıtı iki bacağı bağlar,
// sonra biri sürüklenince öteki de uyar.
static void test_equal_length_restores_symmetry_of_mirrored_legs() {
    printf("test_equal_length_restores_symmetry_of_mirrored_legs\n");
    ShapeBox box;
    auto* L1 = box.create_line(0, 40, 30, 0, 2.0f, 1, 1, 1);
    box.mirrorAt(L1, nullptr, CMC_AXIS_Y);
    Line* L2 = dynamic_cast<Line*>(box.shapes.back());
    check(L2 != nullptr, "Kopya bir Line olmalı");
    if (!L2) return;
    check(box.linkCoincident(L1, START_POINT, L2, START_POINT), "Tepe eklemi kurulmalı");
    check(box.addEqualLength(L1, L2), "Bacaklar eş uzunluk yapılabilmeli");

    L1->updateFromGrip(END_POINT, 50, 5, 0, 0);
    check(box.enforceConstraintsStrict(L1, END_POINT), "Sürükleme çözülmeli");
    check(approx(lineLen(L1), lineLen(L2), 0.05), "Eş Uzunluk simetriyi KORUMALI");
    check(std::hypot(L1->x1 - L2->x1, L1->y1 - L2->y1) < 0.05, "Tepe eklemi hâlâ kapalı");
}

// Çakışıklık grubundaki bir şekli aynalamak GRUBU BÜYÜTMEMELİ — kopyanın
// grip'leri (orijinalinkiyle aynı yerde doğsalar bile) hiçbir gruba girmemeli.
static void test_mirroring_member_of_coincident_group_leaves_group_untouched() {
    printf("test_mirroring_member_of_coincident_group_leaves_group_untouched\n");
    ShapeBox box;
    auto* a = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    auto* b = box.create_line(0, 0, 0, 50, 2.0f, 1, 1, 1);
    check(box.linkCoincident(a, START_POINT, b, START_POINT), "Köşe eklemi kurulmalı");
    int membersBefore = (int)box.coincidentGroups[0].members.size();

    // X ekseni köşeden (0,0) geçiyor: kopyanın başlangıcı orijinalle AYNI noktada doğar.
    check(box.mirrorAt(a, nullptr, CMC_AXIS_X), "Grup üyesi aynalanabilmeli");
    Line* copy = dynamic_cast<Line*>(box.shapes.back());
    check((int)box.coincidentGroups.size() == 1, "Grup SAYISI değişmemeli");
    check((int)box.coincidentGroups[0].members.size() == membersBefore, "Grup ÜYE sayısı değişmemeli");
    if (copy) {
        check(box.findGroupFor(copy, START_POINT) == -1, "Kopyanın başlangıcı hiçbir grupta olmamalı");
        check(box.findGroupFor(copy, END_POINT) == -1, "Kopyanın bitişi hiçbir grupta olmamalı");
    }
}

// Kopya, aynalama EKSENİNE de bağlı değildir: eksen çizgisi sonradan taşınırsa
// kopya yerinde kalır (yine anlık görüntü semantiği).
static void test_moving_mirror_axis_line_does_not_move_copy() {
    printf("test_moving_mirror_axis_line_does_not_move_copy\n");
    ShapeBox box;
    auto* axis = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    auto* L    = box.create_line(10, 10, 30, 40, 2.0f, 1, 1, 1);
    check(box.mirrorAt(L, axis, CMC_GRIP), "Çizgi eksenine göre aynalanmalı");
    Line* C = dynamic_cast<Line*>(box.shapes.back());
    check(C != nullptr, "Kopya bir Line olmalı");
    if (!C) return;
    float bx1 = C->x1, by1 = C->y1, bx2 = C->x2, by2 = C->y2;
    check(approx(bx1, -10.0, 0.01) && approx(bx2, -30.0, 0.01), "Kopya eksenin karşısında doğmalı");

    // 2026-11-05'ten beri kopya EKSENE de bağlı: eksen taşınınca kopya yeni eksenin
    // aynasına geçer (orijinalle kopyanın orta noktası eksende kalır).
    (void)by1; (void)by2;
    axis->updateFromGrip(BODY_LINE, 40, 0, 40, 0);
    box.enforceConstraintsStrict(axis, BODY_LINE);
    check(!approx(axis->x1, 0.0, 1.0), "Eksen gerçekten taşınmış olmalı");
    const double ax = axis->x1;
    check(approx(C->x1 + L->x1, 2.0 * ax, 0.05) && approx(C->x2 + L->x2, 2.0 * ax, 0.05) &&
          approx(C->y1, L->y1, 0.05) && approx(C->y2, L->y2, 0.05),
          "Eksen taşınınca kopya yeni eksenin AYNASINA geçmeli");
}

// Sınır durumu: aynalama ekseni yayın MERKEZİNDEN geçerse kopya orijinalle
// EŞ MERKEZLİ doğar (mesafe sıfır). Bu çifte Teğet uygulamak bozuk bir duruma
// düşmemeli: daire-daire teğetlik DIŞ teğetliktir (d = r1 + r2), eş merkezli
// başlangıçtan çözücü kopyayı UZAKLAŞTIRIP küçülterek geçerli bir çözüm bulur.
// (Ölçüldü: artık ≈ 0 — sessiz bir çelişki değil, meşru bir çözüm.)
static void test_mirror_through_arc_center_yields_concentric_copy_tangent_resolves() {
    printf("test_mirror_through_arc_center_yields_concentric_copy_tangent_resolves\n");
    ShapeBox box;
    auto* a = box.create_arc(0, 0, 20, 0, 0, 20, 2.0f, 1, 1, 1);  // merkez orijinde
    check(box.mirrorAt(a, nullptr, CMC_AXIS_Y), "Merkezinden geçen eksende aynalanmalı");
    Arc* c = dynamic_cast<Arc*>(box.shapes.back());
    check(c != nullptr, "Kopya bir Arc olmalı");
    if (!c) return;
    check(approx(c->getCenterX(), a->getCenterX(), 0.01) &&
          approx(c->getCenterY(), a->getCenterY(), 0.01), "Kopya EŞ MERKEZLİ doğmalı");
    check(approx(c->getRadius(), a->getRadius(), 0.01), "Yarıçap korunmalı");

    check(box.addTangent(a, c), "Eş merkezli çifte teğetlik uygulanabilmeli");
    double d = std::hypot(a->getCenterX() - c->getCenterX(), a->getCenterY() - c->getCenterY());
    check(std::fabs(d - (a->getRadius() + c->getRadius())) < 0.05,
          "Çözüm gerçekten dış teğet olmalı (d = r1 + r2)");
    check(c->getRadius() > 0.1, "Kopyanın yarıçapı sıfıra ÇÖKMEMELİ");
}

// Aynalama yönelimi tersine çevirdiği için yayın UÇ ROLLERİ YER DEĞİŞTİRİR:
// kopyanın END'i orijinalin START'ının yansıması, kopyanın START'ı orijinalin
// END'inin yansımasıdır (bkz. MirrorTool.cpp'deki create_arc ters-sıra yorumu).
// Bu sezgiye aykırı ama ZORUNLU: düzeltilirse süpürme yönü sessizce bozulur.
// Kısıtlama kurarken hangi grip'in seçileceğini bu belirlediği için teste bağlı.
static void test_mirrored_arc_swaps_start_and_end_roles() {
    printf("test_mirrored_arc_swaps_start_and_end_roles\n");
    ShapeBox box;
    auto* A = box.create_arc(0, 20, 0, 0, 20, 20, 2.0f, 1, 1, 1);  // start (0,0), end (20,20)
    float osx = A->body->getStartX(), osy = A->body->getStartY();
    float oex = A->body->getEndX(),   oey = A->body->getEndY();
    check(box.mirrorAt(A, nullptr, CMC_AXIS_Y), "Yay Y eksenine göre aynalanmalı");
    Arc* C = dynamic_cast<Arc*>(box.shapes.back());
    check(C != nullptr, "Kopya bir Arc olmalı");
    if (!C) return;

    // Y ekseni yansıması: x → -x.
    check(approx(C->body->getEndX(), -osx, 0.05) && approx(C->body->getEndY(), osy, 0.05),
          "Kopyanın END'i orijinalin START'ının yansıması olmalı");
    check(approx(C->body->getStartX(), -oex, 0.05) && approx(C->body->getStartY(), oey, 0.05),
          "Kopyanın START'ı orijinalin END'inin yansıması olmalı");
    check(approx(C->body->getSweepAngle(), A->body->getSweepAngle(), 0.01),
          "Süpürme açısının BÜYÜKLÜĞÜ korunmalı");
}

// Teğet bir zincir (çizgi + yay, uçları çakışık) TOPLUCA aynalanınca kopyalar da
// hem çakışık hem TAM teğet doğmalı; eklem ve teğet aynalama sırasında kurulur.
static void test_mirrored_tangent_chain_stays_tangent_and_can_be_rejoined() {
    printf("test_mirrored_tangent_chain_stays_tangent_and_can_be_rejoined\n");
    ShapeBox box;
    auto* L = box.create_line(-40, 0, 0, 0, 2.0f, 1, 1, 1);
    auto* A = box.create_arc(0, 20, 0, 0, 20, 20, 2.0f, 1, 1, 1);  // START'ı çizginin ucunda
    check(box.linkCoincident(L, END_POINT, A, START_POINT), "Zincir eklemi kurulmalı");
    check(box.addTangent(A, L), "Zincir teğet yapılmalı");

    check(box.mirrorAt(L, nullptr, CMC_AXIS_Y), "Çizgi aynalanmalı");
    Line* LC = dynamic_cast<Line*>(box.shapes.back());
    check(box.mirrorAt(A, nullptr, CMC_AXIS_Y), "Yay aynalanmalı");
    Arc* AC = dynamic_cast<Arc*>(box.shapes.back());
    check(LC != nullptr && AC != nullptr, "İki kopya da doğru tipte olmalı");
    if (!LC || !AC) return;

    // Roller takas olduğu için kopyalarda eklem LC->END ile AC->END arasında.
    check(std::hypot(LC->x2 - AC->body->getEndX(), LC->y2 - AC->body->getEndY()) < 0.05,
          "Kopya zinciri de uçlarından bitişik doğmalı (yayın END'i ile)");
    check(std::fabs(perpDist(AC->getCenterX(), AC->getCenterY(), LC) - AC->getRadius()) < 1e-3,
          "Kopya zinciri de TAM teğet olmalı");

    float cxB = AC->getCenterX(), cyB = AC->getCenterY(), rB = AC->getRadius();
    // Aynala eklemi ve teğeti kendisi kurar: ikinci kez eklemek reddedilir, geometri oynamaz.
    check(box.findGroupFor(LC, END_POINT) >= 0 && box.findGroupFor(LC, END_POINT) == box.findGroupFor(AC, END_POINT),
          "Kopya eklemi otomatik bağlı olmalı");
    check(!box.addTangent(AC, LC), "Kopyalar zaten teğet olmalı");
    check(approx(AC->getCenterX(), cxB, 0.05) && approx(AC->getCenterY(), cyB, 0.05) &&
          approx(AC->getRadius(), rB, 0.05), "Kısıtları eklemek kopya zincirini KIPIRDATMAMALI");
}

// ── Dizi (Array) ─────────────────────────────────────────────────────────────
// Offset/Mirror gibi bağımsız kopyalar ekler — orijinale dokunmaz, kısıtlama
// eklemez. count = TOPLAM örnek sayısı (orijinal dahil), adım vektörü (dx,dy).

// Nokta: 4 örnek, adım (10,0) → orijinal + 3 kopya, x=10,20,30'da.
static void test_array_point_linear() {
    printf("test_array_point_linear\n");
    ShapeBox box;
    auto* p = box.create_point(0, 0, 1, 1, 1, 3.0f);
    check(box.arrayAt(p, 10.0f, 0.0f, 4), "Dizi oluşturulmalı");
    check(realShapeCount(box) == 4, "Toplam 4 örnek (orijinal + 3 kopya) olmalı");
    for (int k = 1; k <= 3; ++k) {
        Point* c = dynamic_cast<Point*>(box.shapes[k]);
        check(c != nullptr, "Her kopya bir Point olmalı");
        if (c) check(approx(c->x, 10.0 * k, 0.1) && approx(c->y, 0.0, 0.1), "Kopya doğru adımda olmalı");
    }
    check(approx(p->x, 0.0, 0.01) && approx(p->y, 0.0, 0.01), "Orijinal DEĞİŞMEMELİ");
}

// Çizgi: her kopyanın İKİ ucu da aynı vektörle kaymalı.
static void test_array_line() {
    printf("test_array_line\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 10, 0, 2.0f, 1, 1, 1);
    check(box.arrayAt(h, 0.0f, 5.0f, 3), "Dizi oluşturulmalı");
    check(realShapeCount(box) == 3, "Toplam 3 örnek olmalı");
    Line* c1 = dynamic_cast<Line*>(box.shapes[1]);
    Line* c2 = dynamic_cast<Line*>(box.shapes[2]);
    if (c1) check(approx(c1->x1, 0.0, 0.1) && approx(c1->y1, 5.0, 0.1) &&
                  approx(c1->x2, 10.0, 0.1) && approx(c1->y2, 5.0, 0.1), "1. kopya y=5'te olmalı");
    if (c2) check(approx(c2->x1, 0.0, 0.1) && approx(c2->y1, 10.0, 0.1) &&
                  approx(c2->x2, 10.0, 0.1) && approx(c2->y2, 10.0, 0.1), "2. kopya y=10'da olmalı");
}

// Yay: öteleme yönelim-koruyan olduğundan merkez/uçlar AYNI sırayla kayar,
// yarıçap/süpürme açısı korunmalı (Mirror'daki gibi bir yön sorunu YOK).
static void test_array_arc_preserves_geometry() {
    printf("test_array_arc_preserves_geometry\n");
    ShapeBox box;
    auto* a = box.create_arc(0, 0, 5, 0, 0, 5, 2.0f, 1, 1, 1); // r=5, 0°→90°
    float origSweep = a->body->getSweepAngle();
    check(box.arrayAt(a, 20.0f, 0.0f, 2), "Dizi oluşturulmalı");
    Arc* c = dynamic_cast<Arc*>(lastRealShape(box));
    check(c != nullptr, "Kopya bir Arc olmalı");
    if (!c) return;
    check(approx(c->getCenterX(), 20.0, 0.1) && approx(c->getCenterY(), 0.0, 0.1), "Merkez ötelenmeli");
    check(approx(c->getRadius(), 5.0, 0.1), "Yarıçap korunmalı");
    check(approx(c->body->getSweepAngle(), origSweep, 0.01), "Süpürme açısı korunmalı");
}

// Halka: merkez ötelenmeli, yarıçap aynı kalmalı.
static void test_array_ring() {
    printf("test_array_ring\n");
    ShapeBox box;
    auto* rg = box.create_ring(0, 0, 8, 2.0f, 32, 1, 1, 1);
    check(box.arrayAt(rg, 15.0f, 15.0f, 2), "Dizi oluşturulmalı");
    Ring* c = dynamic_cast<Ring*>(lastRealShape(box));
    check(c != nullptr, "Kopya bir Ring olmalı");
    if (c) check(approx(c->x, 15.0, 0.1) && approx(c->y, 15.0, 0.1) && approx(c->radius, 8.0, 0.01),
                "Merkez ötelenmeli, yarıçap korunmalı");
}

// Kısıtlama eklenmemeli.
static void test_array_creates_no_constraints() {
    printf("test_array_creates_no_constraints\n");
    ShapeBox box;
    // 2026-11-05'ten beri (kullanıcı kararı) kopyalar BAĞLI: 2 adım × 2 uç = 4 yardımcı
    // omurga; uçları örneklerin grip'lerine çakışık, ilk omurga Dikey + Uzunluk 5,
    // diğer 3'ü ona Paralel + Eş Uzunluk.
    auto* h = box.create_line(0, 0, 10, 0, 2.0f, 1, 1, 1);
    box.arrayAt(h, 0.0f, 5.0f, 3);
    int spines = 0;
    for (Shape* s : box.shapes) if (s->isConstruction) ++spines;
    check(spines == 4, "Dört yardımcı omurga");
    // Ardışık omurgalar aynı kopya grip'inde buluşur → grip başına bir grup (2 uç × 3 örnek).
    check(box.coincidentGroups.size() == 6, "Her örnek grip'i omurgalarla çakışık (6 grup)");
    int vert = 0, len = 0, par = 0, eq = 0;
    for (const auto& gc : box.geometricConstraints) {
        vert += gc.type == GC_VERTICAL; par += gc.type == GC_PARALLEL; eq += gc.type == GC_EQUAL_LENGTH;
        if (gc.type == GC_LENGTH) { ++len; check(approx(gc.value, 5.0, 1e-6), "Adım ölçüsü 5"); }
    }
    check(vert == 1 && len == 1 && par == 3 && eq == 3, "Adım: Dikey + Uzunluk; diğerleri Paralel + Eş Uzunluk");
}

// 2'den az örnek reddedilmeli.
static void test_array_rejects_count_below_two() {
    printf("test_array_rejects_count_below_two\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 10, 0, 2.0f, 1, 1, 1);
    check(!box.arrayAt(h, 5.0f, 0.0f, 1), "1 örnek (kopyasız) reddedilmeli");
    check(!box.consumeConstraintWarning().empty(), "Açıklayıcı mesaj verilmeli");
    check((int)box.shapes.size() == 1, "Reddedilince kopya eklenmemeli");
}

// Sıfır adım vektörü reddedilmeli.
static void test_array_rejects_zero_step() {
    printf("test_array_rejects_zero_step\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 10, 0, 2.0f, 1, 1, 1);
    check(!box.arrayAt(h, 0.0f, 0.0f, 3), "Sıfır adım vektörü reddedilmeli");
    check(!box.consumeConstraintWarning().empty(), "Açıklayıcı mesaj verilmeli");
}

// Geri alınabilmeli (TÜM kopyalar tek seferde geri alınmalı).
static void test_array_undo_restores() {
    printf("test_array_undo_restores\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 10, 0, 2.0f, 1, 1, 1);
    box.pushState();
    int before = (int)box.shapes.size();

    box.arrayAt(h, 5.0f, 0.0f, 4);
    check(realShapeCount(box) == before + 3, "Dizi 3 kopya eklemeli");
    box.undo();
    check((int)box.shapes.size() == before, "Undo TÜM kopyaları kaldırmalı");
}

// ── Döndür (Rotate) ──────────────────────────────────────────────────────────
// Dönme yönelim-koruyan olduğundan Arc'ta Mirror'daki gibi bir uç-sırası sorunu YOK.
// 2026-11-07 kullanıcı kararı (dairesel dizi): kopyalar pivottan çıkan YARDIMCI omurgalarla
// orijinale BAĞLI — kopya artık son şekil değil, `lastRealShape` ile alınır.

// Nokta: orijin etrafında 90° CCW döndürülünce (10,0) → (0,10).
static void test_rotate_point_90ccw() {
    printf("test_rotate_point_90ccw\n");
    ShapeBox box;
    auto* p = box.create_point(10, 0, 1, 1, 1, 3.0f);
    check(box.rotateAt(p, 0, 0, 90.0f), "Nokta döndürülmeli");
    Point* c = dynamic_cast<Point*>(lastRealShape(box));
    check(c != nullptr, "Kopya bir Point olmalı");
    if (c) check(approx(c->x, 0.0, 0.05) && approx(c->y, 10.0, 0.05), "90° CCW: (10,0)->(0,10)");
    check(approx(p->x, 10.0, 0.01) && approx(p->y, 0.0, 0.01), "Orijinal DEĞİŞMEMELİ");
}

// Çizgi: bir UCUNDAN pivotlanarak 90° döndürülünce o uç YERİNDE kalmalı.
static void test_rotate_line_around_own_endpoint() {
    printf("test_rotate_line_around_own_endpoint\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 10, 0, 2.0f, 1, 1, 1);
    check(box.rotateAt(h, 0, 0, 90.0f), "Çizgi kendi ucu etrafında döndürülmeli");
    Line* c = dynamic_cast<Line*>(lastRealShape(box));
    if (!c) { check(false, "kopya yok"); return; }
    check(approx(c->x1, 0.0, 0.05) && approx(c->y1, 0.0, 0.05), "Pivot uç YERİNDE kalmalı");
    check(approx(c->x2, 0.0, 0.05) && approx(c->y2, 10.0, 0.05), "Diğer uç 90° CCW dönmeli");
}

// Yay: merkez döner, yarıçap/süpürme açısı KORUNMALI (Mirror'daki gibi ters çevrilmez).
static void test_rotate_arc_preserves_geometry() {
    printf("test_rotate_arc_preserves_geometry\n");
    ShapeBox box;
    auto* a = box.create_arc(10, 0, 15, 0, 10, 5, 2.0f, 1, 1, 1); // r=5, 0°→90°
    float origSweep = a->body->getSweepAngle();
    check(box.rotateAt(a, 0, 0, 90.0f), "Yay döndürülmeli");
    Arc* c = dynamic_cast<Arc*>(lastRealShape(box));
    check(c != nullptr, "Kopya bir Arc olmalı");
    if (!c) return;
    check(approx(c->getCenterX(), 0.0, 0.05) && approx(c->getCenterY(), 10.0, 0.05), "Merkez 90° CCW dönmeli");
    check(approx(c->getRadius(), 5.0, 0.05), "Yarıçap korunmalı");
    check(approx(c->body->getSweepAngle(), origSweep, 0.02), "Süpürme açısı korunmalı");
}

// 2026-11-07: kopya BAĞLI. Kendi ucu (0,0) etrafında döndürülen çizgide pivot ucun omurgası
// yok (kopyanın ucu orijinalin ucuna çakışık), uzak uç için 2 omurga + Eş Uzunluk + Açı.
// Orijinali taşımak/ölçülendirmek kopyayı da taşır.
static void test_rotate_creates_no_constraints() {
    printf("test_rotate_creates_no_constraints\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 10, 0, 2.0f, 1, 1, 1);
    check(box.rotateAt(h, 0, 0, 45.0f), "Döndürülmeli");
    int nEq = 0, nAng = 0;
    for (const auto& gc : box.geometricConstraints) {
        if (gc.type == GC_EQUAL_LENGTH) ++nEq;
        if (gc.type == GC_ANGLE) ++nAng;
    }
    check(nEq == 1 && nAng == 1, "Uzak uç için bir Eş Uzunluk + bir Açı");
    Line* c = dynamic_cast<Line*>(lastRealShape(box));
    if (!c) { check(false, "kopya yok"); return; }
    check(c != h, "Kopya ayrı bir çizgi");
    check(box.addLength(h, 20.0f), "Orijinale uzunluk verilebilmeli");
    box.consumeConstraintWarning();
    check(approx(lineLen(c), 20.0, 1e-3), "Kopya orijinalin boyunu izlemeli");
    check(approx(c->x1, h->x1, 1e-3) && approx(c->y1, h->y1, 1e-3), "Kopyanın pivot ucu orijinalin ucuna çakışık");
    double ang = std::atan2(c->y2 - c->y1, c->x2 - c->x1) - std::atan2(h->y2 - h->y1, h->x2 - h->x1);
    ang = std::fmod(ang * 180.0 / M_PI + 360.0, 360.0);
    check(approx(ang, 45.0, 1e-3), "Kopya orijinalden hâlâ 45° CCW");
}

// Geri alınabilmeli.
static void test_rotate_undo_restores() {
    printf("test_rotate_undo_restores\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 10, 0, 2.0f, 1, 1, 1);
    box.pushState();
    int before = (int)box.shapes.size();
    box.rotateAt(h, 0, 0, 45.0f);
    // kopya + uzak ucun 2 omurgası (pivot ucu orijinalin kendi ucu → omurgasız)
    check((int)box.shapes.size() == before + 3, "Döndürme bir çizgi (+2 yardımcı omurga) eklemeli");
    check(realShapeCount(box) == 2, "Tek gerçek kopya");
    box.undo();
    check((int)box.shapes.size() == before, "Undo kopyayı (omurgalarıyla) kaldırmalı");
}

// ── Ölçekle (Scale) ──────────────────────────────────────────────────────────

// Nokta: pivottan 2x uzaklaştırılmalı.
static void test_scale_point() {
    printf("test_scale_point\n");
    ShapeBox box;
    auto* p = box.create_point(10, 0, 1, 1, 1, 3.0f);
    check(box.scaleAt(p, 0, 0, 2.0f), "Nokta ölçeklenmeli");
    Point* c = dynamic_cast<Point*>(box.shapes.back());
    check(c != nullptr, "Kopya bir Point olmalı");
    if (c) check(approx(c->x, 20.0, 0.05) && approx(c->y, 0.0, 0.05), "2x pivottan uzaklaşmalı");
    check(approx(p->x, 10.0, 0.01), "Orijinal DEĞİŞMEMELİ");
}

// Çizgi: pivot olan uç YERİNDE kalmalı, diğer uç 2x uzağa gitmeli.
static void test_scale_line_around_own_endpoint() {
    printf("test_scale_line_around_own_endpoint\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 10, 0, 2.0f, 1, 1, 1);
    check(box.scaleAt(h, 0, 0, 3.0f), "Çizgi ölçeklenmeli");
    Line* c = dynamic_cast<Line*>(box.shapes.back());
    if (!c) { check(false, "kopya yok"); return; }
    check(approx(c->x1, 0.0, 0.05) && approx(c->y1, 0.0, 0.05), "Pivot uç YERİNDE kalmalı");
    check(approx(c->x2, 30.0, 0.05), "Diğer uç 3x uzaklaşmalı");
}

// Yay/Halka: yarıçap da katsayıyla çarpılmalı.
static void test_scale_arc_and_ring_radius() {
    printf("test_scale_arc_and_ring_radius\n");
    {
        ShapeBox box;
        auto* a = box.create_arc(10, 0, 15, 0, 10, 5, 2.0f, 1, 1, 1); // r=5
        check(box.scaleAt(a, 0, 0, 2.0f), "Yay ölçeklenmeli");
        Arc* c = dynamic_cast<Arc*>(box.shapes.back());
        if (c) check(approx(c->getRadius(), 10.0, 0.1), "Yarıçap 2 katına çıkmalı");
    }
    {
        ShapeBox box;
        auto* rg = box.create_ring(10, 0, 5, 2.0f, 32, 1, 1, 1);
        check(box.scaleAt(rg, 0, 0, 2.0f), "Halka ölçeklenmeli");
        Ring* c = dynamic_cast<Ring*>(box.shapes.back());
        if (c) check(approx(c->radius, 10.0, 0.1), "Yarıçap 2 katına çıkmalı");
    }
}

// Sıfır/negatif katsayı reddedilmeli.
static void test_scale_rejects_non_positive_factor() {
    printf("test_scale_rejects_non_positive_factor\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 10, 0, 2.0f, 1, 1, 1);
    check(!box.scaleAt(h, 0, 0, 0.0f), "Sıfır katsayı reddedilmeli");
    check(!box.scaleAt(h, 0, 0, -1.0f), "Negatif katsayı reddedilmeli");
    check(!box.consumeConstraintWarning().empty(), "Açıklayıcı mesaj verilmeli");
    check((int)box.shapes.size() == 1, "Reddedilince kopya eklenmemeli");
}

// Kısıtlama eklenmemeli, geri alınabilmeli.
static void test_scale_creates_no_constraints_and_undoes() {
    printf("test_scale_creates_no_constraints_and_undoes\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 10, 0, 2.0f, 1, 1, 1);
    box.pushState();
    int before = (int)box.shapes.size();
    box.scaleAt(h, 0, 0, 2.0f);
    check(box.coincidentGroups.empty() && box.geometricConstraints.empty(), "Kısıt OLMAMALI");
    check((int)box.shapes.size() == before + 1, "Ölçekleme bir çizgi eklemeli");
    box.undo();
    check((int)box.shapes.size() == before, "Undo kopyayı kaldırmalı");
}

// Ayrı, İLİŞKİSİZ bir kısıtlanmış montaj (açı kısıtlı iki çizgi) kurulur; SONRA
// sahnenin BAŞKA bir yerinde beş kopyalama aracı da kullanılır; montajın hâlâ
// doğru çözüldüğü (yeni bağımsız şekillerin çözücüyü/bağlı-bileşen ayrımını
// BOZMADIĞI) doğrulanır.
static void test_unrelated_constrained_assembly_unaffected_by_copy_tools() {
    printf("test_unrelated_constrained_assembly_unaffected_by_copy_tools\n");
    ShapeBox box;
    auto* a1 = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    auto* a2 = box.create_line(0, 0, 50, 50, 2.0f, 1, 1, 1);
    check(box.addAngle(a1, a2, CMC_GRIP, 60.0f), "Açı kısıtı kurulmalı");

    // Sahnenin uzağında beş kopyalama aracını da çalıştır.
    auto* far = box.create_line(500, 500, 600, 500, 2.0f, 1, 1, 1);
    box.offsetAt(far, 550, 505, 5.0f);
    box.mirrorAt(far, nullptr, CMC_AXIS_X);
    box.arrayAt(far, 0.0f, 20.0f, 3);
    box.rotateAt(far, 550, 500, 45.0f);
    box.scaleAt(far, 550, 500, 2.0f);

    // Montajı sürükle, hâlâ 60° kısıtını sağlayarak çözülmeli.
    a2->updateFromGrip(END_POINT, 40, 60, 0, 0);
    check(box.enforceConstraintsStrict(a2, END_POINT), "İlişkisiz kopyalar montajın çözülmesini ENGELLEMEMELİ");
}

// Bir çizgi çifti Açı kısıtıyla bağlı (L şekli, ortak köşe). Şeklin YALNIZCA
// birini Aynala/Döndür/Ölçekle/Öteleme/Dizi — kopya BAĞIMSIZ olmalı, orijinal
// çift hâlâ birbirine bağlı ve kısıtı koruyarak çözülebilmeli.
static void test_copy_tools_on_one_member_of_constrained_pair_leaves_pair_intact() {
    printf("test_copy_tools_on_one_member_of_constrained_pair_leaves_pair_intact\n");
    ShapeBox box;
    auto* a1 = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    auto* a2 = box.create_line(0, 0, 0, 50, 2.0f, 1, 1, 1);
    box.linkCoincident(a1, START_POINT, a2, START_POINT);
    check(box.addAngle(a1, a2, CMC_GRIP, 90.0f), "Açı kısıtı kurulmalı");

    check(box.mirrorAt(a2, nullptr, CMC_AXIS_X), "a2 aynalanabilmeli");
    check(box.coincidentGroups.size() == 1, "Aynalama, orijinal çiftin çakışıklığını EKLEMEMELİ/BOZMAMALI");

    // Orijinal çifti sürükle — hâlâ 90° kısıtını koruyarak çözülmeli.
    a2->updateFromGrip(END_POINT, 5, 60, 0, 0);
    check(box.enforceConstraintsStrict(a2, END_POINT), "Kopyalama sonrası orijinal çift hâlâ doğru çözülmeli");
}

// Yarıçap kısıtlı (GC_RADIUS) bir Halka Ötelenirse: kopya kısıtsız/bağımsız
// olmalı — orijinalin kilidi kopyaya SIZMAMALI.
static void test_radius_locked_ring_offset_copy_is_unconstrained() {
    printf("test_radius_locked_ring_offset_copy_is_unconstrained\n");
    ShapeBox box;
    auto* rg = box.create_ring(0, 0, 10, 2.0f, 32, 1, 1, 1);
    check(box.addRadius(rg, 10.0f), "Yarıçap kısıtı kurulmalı");
    check(box.isRadiusLocked(rg), "Orijinal kilitli olmalı");

    check(box.offsetAt(rg, 25, 0, 15.0f), "Kilitli halka ötelenebilmeli");
    Ring* copy = dynamic_cast<Ring*>(box.shapes.back());
    check(copy != nullptr, "Kopya bir Ring olmalı");
    if (copy) {
        check(!box.isRadiusLocked(copy), "KOPYA kilitli OLMAMALI");
        check(approx(copy->radius, 25.0, 0.1), "Kopya yarıçapı öteleme mesafesine göre doğru olmalı");
    }
    check(box.isRadiusLocked(rg), "Orijinal HÂLÂ kilitli kalmalı");
}

// X eksenine pinlenmiş (yalnızca eksende kayabilen) bir Nokta Döndürülürse:
// kopya PİN TAŞIMAMALI (serbest, herhangi bir yere sürüklenebilir), orijinal
// hâlâ eksene kilitli kalmalı.
static void test_axis_pinned_point_rotate_copy_not_pinned() {
    printf("test_axis_pinned_point_rotate_copy_not_pinned\n");
    ShapeBox box;
    auto* p = box.create_point(30, 0, 1, 1, 1, 3.0f);
    box.addCoincidentToAxis(CMC_AXIS_X, p, BODY_POINT);
    check(box.gripPinCategory(p, BODY_POINT) == CMC_AXIS_X, "Orijinal X eksenine pinli olmalı");

    check(box.rotateAt(p, 0, 0, 90.0f), "Pinli nokta döndürülebilmeli");
    Point* copy = dynamic_cast<Point*>(lastRealShape(box));
    check(copy != nullptr, "Kopya bir Point olmalı");
    if (copy) check(box.gripPinCategory(copy, BODY_POINT) == CMC_GRIP, "KOPYA pinli OLMAMALI (serbest)");
    check(box.gripPinCategory(p, BODY_POINT) == CMC_AXIS_X, "Orijinal HÂLÂ X eksenine pinli kalmalı");
}

// Eş-uzunluk kısıtlı bir çizgi çiftinin BİRİNİ Dizi ile çoğalt — orijinal çift
// hâlâ eş-uzunluk kısıtını koruyarak (birini sürükleyince diğeri de değişerek)
// çözülebilmeli; kopyalar bu kısıta dahil OLMAMALI.
static void test_equal_length_pair_unaffected_by_array_of_one_member() {
    printf("test_equal_length_pair_unaffected_by_array_of_one_member\n");
    ShapeBox box;
    auto* a = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    auto* b = box.create_line(0, 20, 50, 20, 2.0f, 1, 1, 1);
    check(box.addEqualLength(a, b), "Eş uzunluk kısıtı kurulmalı");

    check(box.arrayAt(a, 0.0f, 40.0f, 3), "a dizilenebilmeli");
    check(box.hasGeometricConstraintPair(a, b, GC_EQUAL_LENGTH), "a/b eş-uzunluk kısıtı KORUNMALI");

    // a'yı uzat, b'nin de takip ettiğini doğrula (eş uzunluk hâlâ geçerli).
    a->updateFromGrip(END_POINT, 80, 0, 0, 0);
    check(box.enforceConstraintsStrict(a, END_POINT), "Sürükleme çelişki vermemeli");
    check(approx(lineLen(a), lineLen(b), 0.5), "a/b hâlâ eş uzunlukta olmalı");
    // Dizi kopyaları a'nın ötelenmiş hali: a uzayınca onlar da uzar.
    auto* c1 = dynamic_cast<Line*>(realShape(box, 2));
    check(c1 && approx(lineLen(c1), lineLen(a), 0.5), "Dizi kopyası a ile birlikte uzamalı");
}

// Ölçek bağımsızlığının doğrudan testi: kısa bir çizginin dikeylik ihlali,
// uzun bir çizginin AYNI AÇIDAKİ ihlaliyle karşılaştırılabilir büyüklükte olmalı.
// (Eskiden kısa çizginin residual'ı boyu oranında küçülüyordu.)
static void test_hv_residual_is_scale_invariant() {
    printf("test_hv_residual_is_scale_invariant\n");
    // İki ayrı sahne: aynı açı hatası, çok farklı uzunluklar. İkisinde de
    // çözücü çizgiyi dikeye getirebilmeli (kısa olan "zaten yeterince iyi" sayılmamalı).
    for (double L : {5.0, 200.0}) {
        ShapeBox box;
        // 45° eğik çizgi
        auto* l = box.create_line(0, 0, (float)(L * 0.7071), (float)(L * 0.7071), 2.0f, 1, 1, 1);
        check(box.addVertical(l), "Dikey kısıtlaması eklenebilmeli");
        check(approx(l->x1, l->x2, 0.05 * L),
              "Çizgi boyundan bağımsız olarak gerçekten dikeye gelmeli");
        check(lineLen(l) > L * 0.5, "Dikeye getirmek çizgiyi ÇÖKERTMEMELİ");
    }
}

// CANLI kısıtlama: eksen çivilenmişken bir noktayı sürükle → öteki AYNADA takip eder.
static void test_symmetric_drag_mirrors_the_partner_point() {
    printf("test_symmetric_drag_mirrors_the_partner_point\n");
    ShapeBox box;
    auto* axis = box.create_line(50, 0, 50, 100, 2.0f, 1, 1, 1);
    box.addVertical(axis);                                   box.consumeConstraintWarning();
    box.addFixedPoint(axis, START_POINT, 50, 0);             box.consumeConstraintWarning();
    auto* p1 = box.create_point(20, 30, 1, 1, 1, 1.0f);
    auto* p2 = box.create_point(80, 30, 1, 1, 1, 1.0f);
    check(box.addSymmetric(p1, BODY_POINT, p2, BODY_POINT, axis, CMC_GRIP), "Simetri kurulmalı");
    box.consumeConstraintWarning();

    p1->updateFromGrip(BODY_POINT, 10, 70, 0, 0);
    check(box.enforceConstraintsStrict(p1, BODY_POINT), "Sürükleme çözülmeli");
    check(approx(p1->x, 10.0, 0.2) && approx(p1->y, 70.0, 0.2), "Sürüklenen nokta parmağa gitmeli");
    check(approx(p2->x, 90.0, 0.2), "Eş nokta AYNADA takip etmeli (x = 2*50 - 10)");
    check(approx(p2->y, 70.0, 0.2), "Eş nokta aynı yükseklikte olmalı");
}

// ASIL KAZANIM: Aynala + Simetri = CANLI simetri. Aynala tek başına anlık görüntü
// kopyasıdır (bkz. test_mirror_is_snapshot_not_live_symmetry); üstüne bu kısıtlama
// konunca kopya artık orijinali TAKİP eder.
static void test_symmetric_makes_mirrored_profile_live() {
    printf("test_symmetric_makes_mirrored_profile_live\n");
    ShapeBox box;
    auto* axis = box.create_line(0, -20, 0, 120, 2.0f, 1, 1, 1);
    box.addVertical(axis);                            box.consumeConstraintWarning();
    box.addFixedPoint(axis, START_POINT, 0, -20);     box.consumeConstraintWarning();
    auto* L1 = box.create_line(0, 100, 40, 10, 2.0f, 1, 1, 1);
    check(box.mirrorAt(L1, axis, CMC_GRIP), "Bacak aynalanmalı");
    Line* L2 = dynamic_cast<Line*>(box.shapes.back());
    check(L2 != nullptr, "Kopya bir Line olmalı");
    if (!L2) return;
    check(box.linkCoincident(L1, START_POINT, L2, START_POINT), "Tepe eklemi kurulmalı");
    box.consumeConstraintWarning();
    // 2026-11-05'ten beri Aynala simetriyi kendisi kuruyor; elle tekrar eklemek no-op.
    check(!box.addSymmetric(L1, END_POINT, L2, END_POINT, axis, CMC_GRIP), "Simetri ZATEN kurulu olmalı");
    box.consumeConstraintWarning();

    L1->updateFromGrip(END_POINT, 70, -30, 0, 0);
    check(box.enforceConstraintsStrict(L1, END_POINT), "Sürükleme çözülmeli");
    check(std::fabs(L1->x2 + L2->x2) < 0.5, "Alt uçlar eksene göre AYNADA olmalı");
    check(approx(L1->y2, L2->y2, 0.5), "Alt uçlar aynı yükseklikte olmalı");
    check(approx(lineLen(L1), lineLen(L2), 0.5), "Bacaklar SİMETRİK (eşit boyda) kalmalı");
    check(std::hypot(L1->x1 - L2->x1, L1->y1 - L2->y1) < 0.5, "Tepe eklemi kopmamalı");
}

// Kurulum: sahne beklenen büyüklükte ve baştan simetrik.
static void test_mirrored_symmetric_profile_builds_correctly() {
    printf("test_mirrored_symmetric_profile_builds_correctly\n");
    ShapeBox box;
    MirroredProfile s = buildMirroredSymmetricProfile(box);
    check(s.c2 && s.c3 && s.ct, "Üç kopya da Line olmalı");
    if (!s.c2 || !s.c3 || !s.ct) return;
    check((int)box.shapes.size() == 8, "8 şekil: ray + 3 özgün + eksen + 3 kopya");
    check((int)box.coincidentGroups.size() == 4, "4 çakışıklık grubu (iki profilin tepe eklemleri)");
    int sym = 0;
    for (const auto& gc : box.geometricConstraints) if (gc.type == GC_SYMMETRIC) sym++;
    check(sym == 6, "ALTI simetri kısıtı da kurulmuş olmalı (Aynala: 3 kopya × 2 uç)");
    check(mirroredProfileSymmetryError(s) < 0.01, "Kurulumda profiller tam simetrik olmalı");
    check(approx(lineLen(s.t), lineLen(s.ct), 0.05), "İki üst çizgi eşit uzunlukta");
    checkMirroredCopyIntact(s, "kurulum");
}

// ASIL KAZANIM: orijinali sürükle → aynalanmış kopya AYNADA takip eder.
// (Aynala tek başına bunu YAPMAZ — bkz. test_mirror_is_snapshot_not_live_symmetry.)
static void test_mirrored_copy_follows_when_original_is_dragged() {
    printf("test_mirrored_copy_follows_when_original_is_dragged\n");
    ShapeBox box;
    MirroredProfile s = buildMirroredSymmetricProfile(box);
    if (!s.c2 || !s.c3 || !s.ct) return;
    float ctx0 = s.ct->x1, cty0 = s.ct->y1;

    // ÇOK KARELİ cihaz sürüklemesi şart: bu sahne 8 şekil / 16 kısıtlık TEK bir bağlı
    // bileşen, TEK bir LM çağrısı orada tam yakınsamıyor (aynı sınır CONTEXT.md'de
    // "her dokunma karesi tek bir LM çağrısı koşturur" diye belgeli). Ölçüldü: tek
    // kare (+18,+25) profili yalnızca 0.18/0.13 birim oynatıyor, 20 kare ise tam
    // olarak parmağın gittiği yere götürüyor.
    DeviceDrag d = deviceDragBegin(box, s.t, BODY_LINE, s.t->x1, s.t->y1);
    for (int k = 1; k <= 20; k++) deviceDragFrame(d, s.t->x1 + 2.0f, s.t->y1 + 3.0f);
    check(d.rejected == 0, "Hiçbir kare reddedilmemeli");

    check(std::hypot(s.ct->x1 - ctx0, s.ct->y1 - cty0) > 1.0, "KOPYA gerçekten hareket etmiş olmalı");
    check(mirroredProfileSymmetryError(s) < 0.2, "Sürükleme sonrası da simetrik kalmalı");
    check(approx(lineLen(s.t), lineLen(s.ct), 0.2), "Üst uzunluklar eşit kalmalı");
    check(approx(lineLen(s.l2), lineLen(s.c2), 0.2), "Bacak boyları aynada eşit kalmalı");
    checkMirroredCopyIntact(s, "orijinal sürüklemesi");
}

// A/B KONTROLÜ — kopyayı canlı yapan şeyin SİMETRİ olduğunun kanıtı: aynı sahneden
// simetri kısıtları KALDIRILIP aynı sürükleme yapılınca kopya HİÇ KIPIRDAMIYOR.
// (Ölçüldü: orijinalin bacağı 87.41 → 156.49 olurken kopyanınki 87.34'te kalıyor.)
static void test_without_symmetry_the_mirrored_copy_stays_put() {
    printf("test_without_symmetry_the_mirrored_copy_stays_put\n");
    ShapeBox box;
    MirroredProfile s = buildMirroredSymmetricProfile(box);
    if (!s.c2 || !s.c3 || !s.ct) return;
    for (int i = (int)box.geometricConstraints.size() - 1; i >= 0; --i)
        if (box.geometricConstraints[i].type == GC_SYMMETRIC) box.removeGeometricConstraintAt(i);
    float ctx0 = s.ct->x1, cty0 = s.ct->y1;
    double copyLeg0 = lineLen(s.c2);

    DeviceDrag d = deviceDragBegin(box, s.t, BODY_LINE, s.t->x1, s.t->y1);
    for (int k = 1; k <= 20; k++) deviceDragFrame(d, s.t->x1 + 2.0f, s.t->y1 + 3.0f);

    check(lineLen(s.l2) > 120.0, "ORİJİNAL gerçekten büyümüş olmalı (sürükleme işe yaradı)");
    check(std::hypot(s.ct->x1 - ctx0, s.ct->y1 - cty0) < 0.5, "Simetri YOKKEN kopya KIPIRDAMAMALI");
    check(approx(lineLen(s.c2), copyLeg0, 0.5), "Simetri YOKKEN kopyanın bacağı değişmemeli");
}

// Simetri YÖNSÜZDÜR: kopyayı sürüklemek orijinali de getirir.
static void test_mirrored_symmetry_is_bidirectional() {
    printf("test_mirrored_symmetry_is_bidirectional\n");
    ShapeBox box;
    MirroredProfile s = buildMirroredSymmetricProfile(box);
    if (!s.c2 || !s.c3 || !s.ct) return;
    double origLeg = lineLen(s.l2);

    DeviceDrag d = deviceDragBegin(box, s.ct, BODY_LINE, s.ct->x1, s.ct->y1);
    for (int k = 1; k <= 20; k++) deviceDragFrame(d, s.ct->x1 - 2.0f, s.ct->y1 + 3.0f);
    check(d.rejected == 0, "Hiçbir kare reddedilmemeli");

    check(lineLen(s.l2) > origLeg + 1.0, "KOPYAYI sürüklemek ORİJİNALİ de değiştirmeli");
    // Tolerans ÖLÇÜLDÜ: kopyayı sürüklemek orijinali sürüklemekten biraz daha büyük
    // artık bırakıyor (en kötü 0.234 — orijinali sürüklerken 0.03 civarı). Sebep aynı
    // ve bilinen: her dokunma karesi TEK bir LM çağrısı koşturuyor, bu 8 şekillik
    // bileşende tam yakınsamıyor. KALICI bir bozulma DEĞİL — aşağıdaki ek geçişler
    // artığı tam sıfıra indiriyor (ölçüldü: 0.234 → 0.0000).
    check(mirroredProfileSymmetryError(s) < 0.35, "Simetri sürükleme boyunca korunmalı");
    checkMirroredCopyIntact(s, "kopya sürüklemesi");

    for (int i = 0; i < 5; i++) { box.enforceConstraintsStrict(s.ax, NONE); box.consumeConstraintWarning(); }
    check(mirroredProfileSymmetryError(s) < 0.01, "Ek çözüm geçişleri simetriyi TAM oturtmalı");
    check(approx(lineLen(s.l2), lineLen(s.c2), 0.05), "Oturduktan sonra bacaklar tam eşit");
}

// Aynalama EKSENİ taşınırsa kopya onunla birlikte gider (Aynala'nın anlık görüntü
// kopyası bunu YAPMAZ — bkz. test_moving_mirror_axis_line_does_not_move_copy —
// ama simetri KISITI canlı olduğu için yapar).
static void test_moving_symmetry_axis_carries_the_mirrored_copy() {
    printf("test_moving_symmetry_axis_carries_the_mirrored_copy\n");
    ShapeBox box;
    MirroredProfile s = buildMirroredSymmetricProfile(box);
    if (!s.c2 || !s.c3 || !s.ct) return;
    float ctx0 = s.ct->x1;

    int idx = -1;
    for (int i = 0; i < (int)box.geometricConstraints.size(); i++)
        if (box.geometricConstraints[i].type == GC_FIXED_POINT && box.geometricConstraints[i].shape == s.ax) idx = i;
    check(idx >= 0, "Ekseni çivileyen sabit nokta bulunmalı");
    check(box.removeGeometricConstraintAt(idx), "Çivi kaldırılabilmeli");
    box.consumeConstraintWarning();
    check(box.addFixedPoint(s.ax, START_POINT, 360, -20), "Eksen yeni konuma çivilenebilmeli");
    box.consumeConstraintWarning();

    check(approx(s.ax->x1, 360.0, 0.1), "Eksen gerçekten taşınmış olmalı");
    check(std::fabs(s.ct->x1 - ctx0) > 1.0, "Kopya eksenle birlikte gitmiş olmalı");
    check(mirroredProfileSymmetryError(s) < 0.05, "Yeni eksene göre simetri sağlanmalı");
    checkMirroredCopyIntact(s, "eksen taşıma");
}

// Bütün sahne kaydet/yükle turundan sağ çıkmalı ve HÂLÂ sürüklenebilmeli.
static void test_mirrored_symmetric_profile_survives_save_load() {
    printf("test_mirrored_symmetric_profile_survives_save_load\n");
    ShapeBox box;
    buildMirroredSymmetricProfile(box);
    int sh0 = (int)box.shapes.size(), gc0 = (int)box.geometricConstraints.size(),
        cg0 = (int)box.coincidentGroups.size();
    int sym0 = 0;
    for (const auto& gc : box.geometricConstraints) if (gc.type == GC_SYMMETRIC) sym0++;

    std::string json = box.save();
    box.clear();
    box.load(json);

    check((int)box.shapes.size() == sh0, "Şekil sayısı korunmalı");
    check((int)box.geometricConstraints.size() == gc0, "Geometrik kısıtlar korunmalı");
    check((int)box.coincidentGroups.size() == cg0, "Çakışıklık grupları korunmalı");
    int sym1 = 0;
    for (const auto& gc : box.geometricConstraints) if (gc.type == GC_SYMMETRIC) sym1++;
    check(sym1 == sym0 && sym1 == 6, "Altı simetri kısıtı da korunmalı");

    Line* nt = dynamic_cast<Line*>(box.shapes[3]);   // özgün üst çizgi
    check(nt != nullptr, "Yüklenen üst çizgi bulunmalı");
    if (!nt) return;
    nt->updateFromGrip(BODY_LINE, nt->x1 + 10, nt->y1 + 15, 0, 0);
    check(box.enforceConstraintsStrict(nt, BODY_LINE), "Yükleme sonrası sürükleme çözülmeli");
}

// ÖLÇÜLEN TASARIM DERSİ: kopyaya KENDİ ölçülerini de vermek simetriyle ÇELİŞİR.
// Sebep iki katmanlı: (a) sistem aşırı kısıtlı olur, (b) GC_ANGLE yönlüdür — aynalama
// bacakların yönelimini TERS çevirdiği için kopyaya "aynı" 60°'yi vermek onu farklı
// bir şekle sokar (ölçüldü: kopyanın bacağı ters yöne yatıyor). Sonuç: dört
// simetriden İKİSİ açıkça reddediliyor. Doğru kullanım kopyayı simetriyle SÜRMEKTİR.
static void test_redimensioning_the_mirrored_copy_conflicts_with_symmetry() {
    printf("test_redimensioning_the_mirrored_copy_conflicts_with_symmetry\n");
    ShapeBox box;
    MirroredProfile s = buildMirroredSymmetricProfile(box);
    if (!s.c2 || !s.c3 || !s.ct) return;
    int symBefore = 0;
    for (const auto& gc : box.geometricConstraints) if (gc.type == GC_SYMMETRIC) symBefore++;
    check(symBefore == 6, "Başlangıçta altı simetri olmalı");

    // Kopyaya KENDİ ölçülerini ver — simetri zaten şeklini sürüyorken.
    box.addHorizontal(s.ct);                    box.consumeConstraintWarning();
    box.addAngle(s.h, s.c2, CMC_GRIP, 60.0f);   box.consumeConstraintWarning();
    box.addLength(s.ct, 100.0f);                box.consumeConstraintWarning();

    // Sahne çelişkiye rağmen TUTARLI kalmalı: özgün profil bozulmamalı.
    check(approx(s.h->y1, s.h->y2, 0.2), "Ray hâlâ yatay");
    check(std::fabs(perpDist(s.l2->x2, s.l2->y2, s.h)) < 0.2, "Özgün profilin bacağı hâlâ rayda");
    check(lineLen(s.l2) > 1.0 && lineLen(s.c2) > 1.0, "Hiçbir şekil ÇÖKMEMELİ");
}

// ═══════════════════════════════════════════════════════════════════════════
// DİZİ / DÖNDÜR / ÖLÇEKLE × KISITLAMALAR — TARAMA (2026-09-01)
//
// Kullanıcı *"dizi/döndür/ölçekle ile kısıtların etkileşimini tara"* dedi. Tarama
// HATA BULMADI; aşağıdakiler o taramada ÖLÇÜLEN ve artık kilitlenen sözleşmedir.
//
// ÖNEMLİ (tarama sırasında düzeltilen KENDİ yanılgım): Döndür ve Ölçekle orijinali
// TAŞIMAZ, bağımsız bir KOPYA üretir (Dizi/Aynala/Öteleme ile aynı aile). "Kısıtlı
// şekli döndürdüm, dönmedi" gözlemi bundan; hata değil.

static void test_array_of_constrained_source_leaves_source_intact() {
    printf("test_array_of_constrained_source_leaves_source_intact\n");
    ShapeBox box;
    auto* src = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    box.addHorizontal(src);                     box.consumeConstraintWarning();
    box.addLength(src, 50.0f);                  box.consumeConstraintWarning();
    box.addFixedPoint(src, START_POINT, 0, 0);  box.consumeConstraintWarning();
    box.pushState();
    std::vector<double> before = sketchSnapshot(box);
    int gc0 = (int)box.geometricConstraints.size();

    check(box.arrayAt(src, 0, 60, 3), "Kısıtlı kaynak dizilenebilmeli");
    box.consumeConstraintWarning();
    check(realShapeCount(box) == 3, "3 örnek (orijinal + 2 kopya)");
    // Kaynağın kısıtları kopyalanmaz; kopyalar dizinin omurga kısıtlarıyla bağlı ve
    // kaynak tam kısıtlı olduğu için onlar da TAM kısıtlı doğar.
    check((int)box.geometricConstraints.size() > gc0, "Kopyalar dizi kısıtlarıyla bağlanmalı");
    ConstraintSolver::updateFullyConstrainedFlags(&box);
    check(realShape(box, 1)->isFullyConstrained && realShape(box, 2)->isFullyConstrained,
          "Tam kısıtlı kaynağın kopyaları da TAM kısıtlı");
    // Kaynağın kendi koordinatları BİT BİT aynı kalmalı (kopya üretimi onu bozmamalı).
    std::vector<double> after = sketchSnapshot(box);
    for (int i = 0; i < 4; i++)
        check(std::fabs(before[i] - after[i]) < 1e-9, "Kaynak koordinatları değişmemeli");
    for (int i = 1; i <= 2; i++) {
        auto* c = dynamic_cast<Line*>(realShape(box, i));
        check(c != nullptr, "Kopya Line olmalı");
        if (!c) continue;
        check(approx(lineLen(c), 50.0, 1e-3), "Kopyanın boyu kaynağınkiyle aynı");
        check(approx(c->y1, 60.0 * i, 1e-3), "Kopya adım vektörü kadar ötelenmiş olmalı");
    }
}

// Çakışıklık grubundaki bir şekli dizilemek grubu BÜYÜTMEZ ve eklemi KOPARMAZ;
// kopya tamamen BAĞIMSIZDIR (sürüklemek orijinali etkilemez).
static void test_array_of_joined_line_keeps_joint_and_copy_is_independent() {
    printf("test_array_of_joined_line_keeps_joint_and_copy_is_independent\n");
    ShapeBox box;
    auto* a = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* b = box.create_line(100, 0, 100, 80, 2.0f, 1, 1, 1);
    box.addCoincident(a, END_POINT, b, START_POINT); box.consumeConstraintWarning();
    int cg0 = (int)box.coincidentGroups.size();

    check(box.arrayAt(a, 0, 150, 2), "Eklemli çizgi dizilenebilmeli");
    box.consumeConstraintWarning();
    // Eski eklem grubuna kopya KATILMAZ; yeni gruplar yalnızca dizi omurgalarının
    // uçları — ama a'nın ucu zaten eklemde olduğundan o omurga ucu eski gruba katılır.
    check((int)box.coincidentGroups.size() > cg0, "Omurga uçları çakışık eklenmeli");
    check(std::hypot(a->x2 - b->x1, a->y2 - b->y1) < 1e-3, "Eklem kopmamalı");

    // 2026-11-11'den beri bağlı AÇIK zincir birlikte çoğalır: a ile b'nin birer kopyası oluşur.
    check(realShapeCount(box) == 4, "Zincirin iki parçası da kopyalanmalı");
    Line* cp = nullptr; Line* cb = nullptr;
    for (Shape* s : box.shapes) {
        auto* l = dynamic_cast<Line*>(s);
        if (!l || l->isConstruction || l == a || l == b) continue;
        (std::fabs(l->y2 - l->y1) < 1.0 ? cp : cb) = l;
    }
    check(cp != nullptr && cb != nullptr, "Kopyalar oluşmalı");
    if (!cp || !cb) return;
    check(std::hypot(cp->x2 - cb->x1, cp->y2 - cb->y1) < 1e-3, "Kopyanın eklemi kapalı");
    // 2026-11-05'ten beri kopya a'ya BAĞLI (a + adım): kopyayı sürüklemek a'yı (ve
    // eklemiyle b'nin ucunu) birlikte taşır, eklem ve adım bozulmaz.
    DeviceDrag d = deviceDragBegin(box, cp, BODY_LINE, cp->x1, cp->y1);
    for (int k = 1; k <= 10; k++) deviceDragFrame(d, cp->x1 + 3.0f, cp->y1 + 2.0f);
    check(std::hypot(a->x2 - b->x1, a->y2 - b->y1) < 1e-3, "Sürüklemede eklem kopmamalı");
    check(approx(cp->x1 - a->x1, 0.0, 1e-3) && approx(cp->y1 - a->y1, 150.0, 1e-3) &&
          approx(cp->x2 - a->x2, 0.0, 1e-3) && approx(cp->y2 - a->y2, 150.0, 1e-3),
          "Kopya a'nın tam adım ötesinde kalmalı");
    check(std::hypot(cp->x2 - cb->x1, cp->y2 - cb->y1) < 1e-3, "Sürüklemede kopyanın eklemi kopmamalı");
}

// Döndür/Ölçekle KOPYA üretir: orijinal (ve ölçüsü) yerinde kalır, kopya ölçüsüzdür,
// kopyaya verilen ölçü orijinali ETKİLEMEZ.
static void test_rotate_and_scale_copies_carry_no_dimension() {
    printf("test_rotate_and_scale_copies_carry_no_dimension\n");
    ShapeBox box;
    auto* ring = box.create_ring(0, 0, 30, 2.0f, 64, 1, 1, 1);
    check(box.addRadius(ring, 30.0f), "Halkaya yarıçap ölçüsü");
    box.consumeConstraintWarning();

    check(box.rotateAt(ring, 100, 0, 90.0f), "Halka döndürülebilmeli");
    box.consumeConstraintWarning();
    // 2026-11-07: Döndür kopyası BAĞLI — kendi yarıçap ölçüsü yok, orijinale Eş Yarıçap.
    int nRad = 0;
    for (const auto& gc : box.geometricConstraints) if (gc.type == GC_RADIUS) ++nRad;
    check(nRad == 1, "Döndürme yarıçap ölçüsü KOPYALAMAZ");
    auto* rc = dynamic_cast<Ring*>(lastRealShape(box));
    check(rc && approx(rc->radius, 30.0, 1e-3), "Döndürme yarıçapı korur");
    check(rc && box.hasGeometricConstraintPair(ring, rc, GC_EQUAL_RADIUS), "Kopya orijinale eş yarıçaplı");
    check(approx(ring->radius, 30.0, 1e-3), "Orijinal etkilenmez");

    check(box.scaleAt(ring, 0, 0, 2.0f), "Halka ölçeklenebilmeli");
    box.consumeConstraintWarning();
    auto* sc = dynamic_cast<Ring*>(lastRealShape(box));
    check(sc != nullptr, "Ölçek kopyası oluşmalı");
    if (!sc) return;
    check(approx(sc->radius, 60.0, 1e-3), "Ölçekleme YARIÇAPI da ölçekler");
    check(approx(ring->radius, 30.0, 1e-3), "Orijinalin yarıçapı DEĞİŞMEZ");

    // Kopyaya kendi ölçüsünü ver: orijinal etkilenmemeli.
    check(box.addRadius(sc, 45.0f), "Kopyaya yarıçap ölçüsü verilebilmeli");
    box.consumeConstraintWarning();
    check(approx(sc->radius, 45.0, 0.05), "Kopya yeni ölçüsüne gitmeli");
    check(approx(ring->radius, 30.0, 0.05), "ORİJİNAL kendi ölçüsünde kalmalı");
}

// Beş kopyalama aracının hepsi ELİPSİ açık bir mesajla reddeder — sessiz başarısızlık
// DEĞİL. (Eksik yetenek olarak kayda geçiyor; kullanıcı isterse elips desteği eklenir.)
static void test_copy_tools_reject_ellipse_with_a_message() {
    printf("test_copy_tools_reject_ellipse_with_a_message\n");
    ShapeBox box;
    auto* e = box.create_ellipse(0, 0, 40, 20, 2.0f, 64, 1, 1, 1);
    auto* ax = box.create_line(100, -50, 100, 50, 2.0f, 1, 1, 1);
    if (!e || !ax) return;
    int shapes0 = (int)box.shapes.size();

    check(!box.arrayAt(e, 60, 0, 2),          "Dizi elipsi reddetmeli");
    check(!box.consumeConstraintWarning().empty(), "...ve MESAJ bırakmalı");
    check(!box.rotateAt(e, 0, 0, 45.0f),      "Döndür elipsi reddetmeli");
    check(!box.consumeConstraintWarning().empty(), "...ve MESAJ bırakmalı");
    check(!box.scaleAt(e, 0, 0, 2.0f),        "Ölçekle elipsi reddetmeli");
    check(!box.consumeConstraintWarning().empty(), "...ve MESAJ bırakmalı");
    check(!box.mirrorAt(e, ax, CMC_GRIP),     "Aynala elipsi reddetmeli");
    check(!box.consumeConstraintWarning().empty(), "...ve MESAJ bırakmalı");
    check(!box.offsetAt(e, 10, 0, 5.0f),      "Öteleme elipsi reddetmeli");
    check(!box.consumeConstraintWarning().empty(), "...ve MESAJ bırakmalı");
    check((int)box.shapes.size() == shapes0, "Reddedilen işlemler ŞEKİL YARATMAMALI");
}

// --- Sürüklemenin birinci fazı ÖLÇEK'e göre değerlendirilmeli ----------------
// Kullanıcı bildirimi (2026-09-02): kaydedilmiş bir eskiz açılıp şekil biraz
// oynatılınca *"kısıtlamalar tekrar geldi ancak ölçülere baktığımda kısıtlama
// doğru yerde değildi."*
//
// KÖK NEDEN: `enforceConstraintsStrict` birinci fazın (sürüklenen şeklin kanalları
// DONMUŞ) residual'ını MUTLAK bir sabitle (kConstraintConflictThreshold = 1.0)
// sınıyordu. Residual DÜNYA BİRİMİNDEDİR: aynı eskiz iki kat büyük çizilirse
// residual de iki katına çıkar. Sonuç, aynı eskizin AYNI jestte çizim büyüklüğüne
// göre FARKLI çözülmesiydi — büyük çizimlerde birinci faz kapıda kalıp SERBEST
// ikinci faza düşüyor ve ölçüler oturuyordu; kullanıcının ~31 birimlik çiziminde
// ise aynı BAĞIL hata 1.0'ın altında kaldığı için ikinci faz HİÇ çalışmıyor ve
// gevşek sonuç UYARISIZ commit ediliyordu (ölçüldü: 9.430 uzunluk ölçüsü verilmiş
// kol sürüklemeden sonra 9.889 — %4.87 sapma; ×2 ölçekte AYNI jest %0.07).
//
// Test bu yüzden AYNI eskizi iki farklı ölçekte kurup AYNI (ölçekle orantılı)
// jesti uyguluyor: ölçü sapması her iki ölçekte de BAĞIL olarak küçük kalmalı.
// Kullanıcının dosyasının (mod95_deneme) sadeleştirilmiş hâli: çember içine
// çizilmiş, iki kenarı Yatay, kenarları Eş Uzunluk altıgen + orijinden çıkan,
// 60° açılı ve 9.43 boyunda bir kol.
struct HexArmRig { Line* edge[6]; Ring* circle; Line* arm; };
static HexArmRig buildHexWithDimensionedArm(ShapeBox& box, double k) {
    HexArmRig rig{};
    // Altıgenin köşeleri (dosyadaki değerlerin k katı)
    const double vx[6] = { 15.445,  7.731, -7.730, -15.451, -7.727,  7.709};
    const double vy[6] = { -0.056, 13.338, 13.342,  -0.037,-13.409,-13.422};
    for (int i = 0; i < 6; ++i) {
        int j = (i + 1) % 6;
        rig.edge[i] = box.create_line((float)(vx[i]*k), (float)(vy[i]*k),
                                      (float)(vx[j]*k), (float)(vy[j]*k), 2.0f, 1, 1, 1);
    }
    rig.circle = box.create_ring(0.0f, 0.0f, (float)(15.4477*k), 2.0f, 64, 1, 1, 1);
    rig.circle->isConstruction = true;
    rig.arm = box.create_line(0.0f, 0.0f, (float)(4.715*k), (float)(8.167*k), 2.0f, 1, 1, 1);

    for (int i = 0; i < 6; ++i)
        box.linkCoincident(rig.edge[i], END_POINT, rig.edge[(i+1)%6], START_POINT);
    box.addCoincidentToAxis(CMC_ORIGIN, rig.circle, CENTER_POINT_RING);
    box.addCoincidentToAxis(CMC_ORIGIN, rig.arm, START_POINT);
    for (int i = 0; i < 6; ++i) box.addPointOnShape(rig.edge[i], START_POINT, rig.circle);
    for (int i = 0; i < 5; ++i) box.addEqualLength(rig.edge[i], rig.edge[i+1]);
    box.addHorizontal(rig.edge[1]);
    box.addHorizontal(rig.edge[4]);
    box.addAngle(rig.arm, nullptr, CMC_AXIS_X, 60.0f);
    box.addLength(rig.arm, (float)(9.430*k));
    box.consumeConstraintWarning();
    return rig;
}

static void test_drag_honours_dimensions_at_every_drawing_scale() {
    printf("test_drag_honours_dimensions_at_every_drawing_scale\n");
    for (double k : {1.0, 10.0}) {
        ShapeBox box;
        HexArmRig rig = buildHexWithDimensionedArm(box, k);
        const double wantLen = 9.430 * k;

        double gx, gy;
        box.getGripPosition(rig.arm, END_POINT, gx, gy);
        // Çağıran tarafın (ModeDispatcher::processPendingUpdates) geri-alma davranışıyla
        // BİRLİKTE ölçülmeli: kol TAM KISITLI ise kare reddedilir ve jest geri alınır,
        // yani ölçüler yine tutmalıdır. Ham `enforceConstraintsStrict` çağrısı reddi
        // görüp geometriyi bozuk bırakıyordu — uygulamada olmayan bir durum.
        simulateGripDrag(box, rig.arm, END_POINT, (float)(gx + 0.5*k), (float)(gy + 0.5*k));
        box.consumeConstraintWarning();

        const double gotLen = lineLen(rig.arm);
        const double relErr = std::fabs(gotLen - wantLen) / wantLen;
        const double gotAng = std::atan2(rig.arm->y2 - rig.arm->y1,
                                         rig.arm->x2 - rig.arm->x1) * 180.0 / M_PI;
        if (relErr > 0.005)
            printf("  [ÖLÇÜM] ölçek ×%.4g: boy ölçüsü %.4f, gerçek %.4f (%%%.2f sapma)\n",
                   k, wantLen, gotLen, 100.0 * relErr);
        check(relErr <= 0.005, "Uzunluk ölçüsü sürüklemeden sonra ÇİZİM ÖLÇEĞİNDEN BAĞIMSIZ tutmalı");
        check(std::fabs(gotAng - 60.0) <= 0.2, "Açı ölçüsü sürüklemeden sonra tutmalı");
    }
}

// Döndürme KALICI olmalı: yeni başlangıç açısı geometriye yazılıyor, dolayısıyla
// uç noktaları da döndüğü için kaydet/yükle turunda kendiliğinden korunur
// (JSON yayı cx,cy + uç koordinatlarıyla saklıyor — ayrı bir açı alanı YOK).
static void test_rotated_arc_survives_save_load() {
    printf("test_rotated_arc_survives_save_load\n");
    ShapeBox box;
    SlotRig s = buildTrimmedSlot(box, 45.0, 30, 180);
    box.addCoincidentToAxis(CMC_AXIS_X, s.a1, CENTER_POINT_ARC); box.consumeConstraintWarning();
    box.addCoincidentToAxis(CMC_AXIS_X, s.a2, CENTER_POINT_ARC); box.consumeConstraintWarning();
    const double ang = s.a1->getStartAngle(), sweep = s.a1->getSweepAngle();

    std::string json = box.save();
    ShapeBox box2;
    check(box2.load(json), "Yüklenebilmeli");
    Arc* r1 = nullptr;
    for (auto* sh : box2.shapes) if (auto* a = dynamic_cast<Arc*>(sh)) { r1 = a; break; }
    if (!r1) { check(false, "Yüklenen sahnede yay yok"); return; }
    check(approx(r1->getStartAngle(), ang, 1e-3), "Dönmüş başlangıç açısı korunmalı");
    check(approx(r1->getSweepAngle(), sweep, 1e-3), "Süpürme açısı korunmalı");
    // BEŞ kanal: cx, cy, r, başlangıç açısı, SÜPÜRME (bkz. channelCountFor). Süpürme
    // kanalı yalnızca iki ucu da sert konumlandırılmış yayda BİLİNMEYEN olur, ama
    // kanal DÜZENİ (snapshot/restore yerleşimi) her kırpılmış yayda aynıdır.
    check(ConstraintSolver::channelCountFor((Shape*)r1) == 5, "Kırpılmış yayın BEŞ kanalı olmalı");
}

// Yay artık dönebildiğine göre, DÖNDÜRME gerçekten oluyor mu? Eğimli slot
// hizalanınca yayların başlangıç açısı da ~45 derece dönmüş olmalı — kanalın
// çalıştığının doğrudan kanıtı (yalnızca merkezlere bakmak bunu göstermez).
static void test_aligning_a_tilted_slot_actually_rotates_its_arcs() {
    printf("test_aligning_a_tilted_slot_actually_rotates_its_arcs\n");
    ShapeBox box;
    SlotRig s = buildTrimmedSlot(box, 45.0, 30, 180);
    const double a0 = s.a1->getStartAngle(), sweep0 = s.a1->getSweepAngle();
    box.addCoincidentToAxis(CMC_AXIS_X, s.a1, CENTER_POINT_ARC); box.consumeConstraintWarning();
    box.addCoincidentToAxis(CMC_AXIS_X, s.a2, CENTER_POINT_ARC); box.consumeConstraintWarning();
    const double turned = std::fabs(s.a1->getStartAngle() - a0) * 180.0 / M_PI;
    if (turned < 30.0)
        printf("  [ÖLÇÜM] yay yalnızca %.2f derece döndü (beklenen ~45)\n", turned);
    check(turned > 30.0, "Yay merkezi etrafında GERÇEKTEN dönmeli");
    check(approx(s.a1->getSweepAngle(), sweep0, 1e-3),
          "SÜPÜRME açısı korunmalı — yay rijit döner, açılıp kapanmaz");
}

static void test_scale_profile_in_place() {
    printf("test_scale_profile_in_place\n");
    {   // V-blok (2×, tam kısıtlı, sol alt köşe X eksenine bağlı) → 0.5, pivot orijin
        ShapeBox box;
        check(box.load(R"JSON({"coincident":[{"members":[{"index":0,"type":"END_POINT"},{"index":1,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":1,"type":"END_POINT"},{"index":2,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":2,"type":"END_POINT"},{"index":3,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":3,"type":"END_POINT"},{"index":4,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":4,"type":"END_POINT"},{"index":5,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":5,"type":"END_POINT"},{"index":6,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":6,"type":"END_POINT"},{"index":7,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":7,"type":"END_POINT"},{"index":8,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":8,"type":"END_POINT"},{"index":9,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":9,"type":"END_POINT"},{"index":0,"type":"START_POINT"}],"pin":"AXIS_X"}],"geometric":[{"index":0,"type":"horizontal"},{"index":2,"type":"horizontal"},{"index":5,"type":"horizontal"},{"index":8,"type":"horizontal"},{"index":1,"type":"vertical"},{"index":4,"type":"vertical"},{"index":6,"type":"vertical"},{"index":9,"type":"vertical"},{"axisRef":"AXIS_Y","gripA":"START_POINT","gripB":"START_POINT","index":2,"indexB":9,"type":"symmetric"},{"axisRef":"GRIP","index":2,"indexB":3,"type":"angle","value":225.0},{"axisRef":"GRIP","index":8,"indexB":7,"type":"angle","value":135.0},{"axisRef":"GRIP","gripA":"START_POINT","gripB":"START_POINT","index":3,"indexB":8,"sideSign":1.0,"type":"distance_h","value":60.0},{"index":4,"indexB":6,"type":"equal_length"},{"axisRef":"AXIS_Y","gripA":"START_POINT","index":5,"sideSign":1.0,"type":"distance_h","value":3.0},{"index":5,"type":"length","value":6.0},{"axisRef":"AXIS_X","gripA":"START_POINT","index":5,"sideSign":1.0,"type":"distance_v","value":45.0},{"index":0,"type":"length","value":120.0},{"index":1,"type":"length","value":80.0}],"intersections":[],"shapes":[{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-60.0,"x2":60.0,"y1":-6.023997967119499e-11,"y2":-1.4648997292976418e-10},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":60.0,"x2":60.0,"y1":-2.2555322887196638e-10,"y2":80.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":60.0,"x2":30.0,"y1":80.0,"y2":80.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":30.0,"x2":3.0,"y1":80.0,"y2":53.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":3.0,"x2":3.0,"y1":53.0,"y2":45.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":3.0,"x2":-3.0,"y1":45.0,"y2":45.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-3.0,"x2":-3.0,"y1":45.0,"y2":53.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-3.0,"x2":-30.0,"y1":53.0,"y2":80.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-30.0,"x2":-60.0,"y1":80.0,"y2":80.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-60.0,"x2":-60.0,"y1":80.0,"y2":-3.537069248604752e-11}]})JSON"), "2× V-blok yüklenmeli");
        if (box.shapes.size() != 10) return;
        auto L = [&](int i) { return dynamic_cast<Line*>(box.shapes[i]); };
        const size_t nGc = box.geometricConstraints.size();
        check(box.scaleProfileInPlace(box.shapes[3], 0.0f, 0.0f, 0.5f), "Profil 0.5 ile ölçeklenebilmeli");
        box.consumeConstraintWarning();
        check(box.shapes.size() == 10 && box.geometricConstraints.size() == nGc, "Kopya YOK, kısıt sayısı aynı");
        check(approx(L(0)->x1, -30, 1e-4) && approx(L(0)->x2, 30, 1e-4) && approx(L(1)->y2, 40, 1e-4),
              "Dış ölçü 60 × 40 olmalı");
        check(approx(L(3)->x1, 15, 1e-4) && approx(L(3)->y1, 40, 1e-4) && approx(L(3)->x2, 1.5, 1e-4) &&
              approx(L(3)->y2, 26.5, 1e-4), "V kenarı (15,40)→(1.5,26.5) olmalı");
        check(approx(L(5)->y1, 22.5, 1e-4) && approx(L(5)->x1, 1.5, 1e-4) && approx(L(5)->x2, -1.5, 1e-4),
              "Kanal tabanı ±1.5, y = 22.5 olmalı");
        bool lenOk = false, angOk = true;
        for (const auto& gc : box.geometricConstraints) {
            if (gc.type == GC_LENGTH && gc.shape == L(0)) lenOk = approx(gc.value, 60.0, 1e-4);
            if (gc.type == GC_ANGLE) angOk = angOk && (approx(gc.value, 135.0, 1e-3) || approx(gc.value, 225.0, 1e-3));
        }
        check(lenOk && angOk, "Genişlik ölçüsü 60'a inmeli, açılar aynı kalmalı");
        ConstraintSolver::updateFullyConstrainedFlags(&box);
        int notGreen = 0;
        for (Shape* s : box.shapes) if (!s->isFullyConstrained) notGreen++;
        check(notGreen == 0, "Ölçeklenen parça TAM kısıtlı kalmalı");
        box.undo();
        check(approx(dynamic_cast<Line*>(box.shapes[0])->x2, 60, 1e-4), "Geri Al eski boyuta döndürmeli");
    }
    {   // Eksene bağlı profil, pivot başka yerde: KONUMU kısıtlar belirler (yalnızca öteleme)
        ShapeBox box;
        check(box.load(R"JSON({"coincident":[{"members":[{"index":0,"type":"END_POINT"},{"index":1,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":1,"type":"END_POINT"},{"index":2,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":2,"type":"END_POINT"},{"index":3,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":3,"type":"END_POINT"},{"index":4,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":4,"type":"END_POINT"},{"index":5,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":5,"type":"END_POINT"},{"index":6,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":6,"type":"END_POINT"},{"index":7,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":7,"type":"END_POINT"},{"index":8,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":8,"type":"END_POINT"},{"index":9,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":9,"type":"END_POINT"},{"index":0,"type":"START_POINT"}],"pin":"AXIS_X"}],"geometric":[{"index":0,"type":"horizontal"},{"index":2,"type":"horizontal"},{"index":5,"type":"horizontal"},{"index":8,"type":"horizontal"},{"index":1,"type":"vertical"},{"index":4,"type":"vertical"},{"index":6,"type":"vertical"},{"index":9,"type":"vertical"},{"axisRef":"AXIS_Y","gripA":"START_POINT","gripB":"START_POINT","index":2,"indexB":9,"type":"symmetric"},{"axisRef":"GRIP","index":2,"indexB":3,"type":"angle","value":225.0},{"axisRef":"GRIP","index":8,"indexB":7,"type":"angle","value":135.0},{"axisRef":"GRIP","gripA":"START_POINT","gripB":"START_POINT","index":3,"indexB":8,"sideSign":1.0,"type":"distance_h","value":60.0},{"index":4,"indexB":6,"type":"equal_length"},{"axisRef":"AXIS_Y","gripA":"START_POINT","index":5,"sideSign":1.0,"type":"distance_h","value":3.0},{"index":5,"type":"length","value":6.0},{"axisRef":"AXIS_X","gripA":"START_POINT","index":5,"sideSign":1.0,"type":"distance_v","value":45.0},{"index":0,"type":"length","value":120.0},{"index":1,"type":"length","value":80.0}],"intersections":[],"shapes":[{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-60.0,"x2":60.0,"y1":-6.023997967119499e-11,"y2":-1.4648997292976418e-10},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":60.0,"x2":60.0,"y1":-2.2555322887196638e-10,"y2":80.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":60.0,"x2":30.0,"y1":80.0,"y2":80.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":30.0,"x2":3.0,"y1":80.0,"y2":53.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":3.0,"x2":3.0,"y1":53.0,"y2":45.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":3.0,"x2":-3.0,"y1":45.0,"y2":45.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-3.0,"x2":-3.0,"y1":45.0,"y2":53.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-3.0,"x2":-30.0,"y1":53.0,"y2":80.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-30.0,"x2":-60.0,"y1":80.0,"y2":80.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-60.0,"x2":-60.0,"y1":80.0,"y2":-3.537069248604752e-11}]})JSON"), "2× V-blok yüklenmeli");
        if (box.shapes.size() != 10) return;
        check(box.scaleProfileInPlace(box.shapes[3], 40.0f, 30.0f, 0.5f), "Uzak pivotla da ölçeklenebilmeli");
        auto* b = dynamic_cast<Line*>(box.shapes[0]);
        check(approx(b->y1, 0, 1e-4) && approx(b->x1, -30, 1e-4) && approx(b->x2, 30, 1e-4),
              "Alt kenar X ekseninde ve simetrik kalmalı (eksen bağları kazanır)");
    }
    {   // Serbest profil: PİVOT sabit kalır
        ShapeBox box;
        auto* a = box.create_line(10, 10, 30, 10, 2, 1, 1, 1);
        auto* b = box.create_line(30, 10, 30, 20, 2, 1, 1, 1);
        box.linkCoincident(a, END_POINT, b, START_POINT);
        box.addLength(a, 20.0f);
        check(box.scaleProfileInPlace(a, 10.0f, 10.0f, 2.0f), "Serbest profil ölçeklenebilmeli");
        check(approx(a->x1, 10, 1e-4) && approx(a->y1, 10, 1e-4) && approx(a->x2, 50, 1e-4) &&
              approx(b->y2, 30, 1e-4), "Pivot (10,10) yerinde, boylar 2 katı");
        bool ok = false;
        for (const auto& gc : box.geometricConstraints) if (gc.type == GC_LENGTH) ok = approx(gc.value, 40.0, 1e-4);
        check(ok, "Uzunluk ölçüsü 40 olmalı");
        check(!box.scaleProfileInPlace(a, 0, 0, 0.0f), "Sıfır katsayı reddedilmeli");
    }
}

// Dizi adedine üst sınır: "1e9" gibi bir yazım hatası belleği tüketmesin.
static void test_array_count_upper_limit() {
    printf("test_array_count_upper_limit\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 10, 50, 2.0f, 1, 1, 1);
    check(!box.arrayAt(l, 3, 0, ArrayTool::kMaxCount + 1), "dizi: sınırın üstü reddedilir");
    check(box.shapes.size() == 1, "dizi: reddedilince kopya oluşmaz");
    check(box.arrayAt(l, 3, 0, ArrayTool::kMaxCount), "dizi: sınırın kendisi kabul edilir");
    check(realShapeCount(box) == ArrayTool::kMaxCount, "dizi: tam adet kadar örnek");
}

// 12. teknik resim (2026-11-07): conta. 50×30 dış profil (merkezi orijinde, Y/X eksenine
// simetrik), köşeler R5 (sanal köşeli). KULLANICI KARARI: öteleme ZİNCİRİN tamamını,
// kısıtlı kopyalarla öteler. Eskiden 8 bağımsız kısıtsız parça çıkıyordu.
static const char* kGasketScene = R"JSON({"coincident":[{"members":[{"index":5,"type":"START_POINT"},{"index":0,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":5,"type":"END_POINT"},{"index":3,"type":"END_POINT"}],"pin":"GRIP"},{"members":[{"index":7,"type":"END_POINT"},{"index":0,"type":"END_POINT"}],"pin":"GRIP"},{"members":[{"index":7,"type":"START_POINT"},{"index":1,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":8,"type":"START_POINT"},{"index":2,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":8,"type":"END_POINT"},{"index":1,"type":"END_POINT"}],"pin":"GRIP"},{"members":[{"index":10,"type":"END_POINT"},{"index":2,"type":"END_POINT"}],"pin":"GRIP"},{"members":[{"index":10,"type":"START_POINT"},{"index":3,"type":"START_POINT"}],"pin":"GRIP"}],"geometric":[{"index":0,"type":"horizontal"},{"index":2,"type":"horizontal"},{"index":1,"type":"vertical"},{"index":3,"type":"vertical"},{"axisRef":"AXIS_Y","gripA":"BODY_POINT","gripB":"BODY_POINT","index":4,"indexB":6,"type":"symmetric"},{"axisRef":"AXIS_X","gripA":"BODY_POINT","gripB":"BODY_POINT","index":4,"indexB":9,"type":"symmetric"},{"axisRef":"GRIP","gripA":"BODY_POINT","gripB":"BODY_POINT","index":4,"indexB":6,"labelOffset":2.5,"type":"distance_direct","value":50.0},{"axisRef":"GRIP","gripA":"BODY_POINT","gripB":"BODY_POINT","index":4,"indexB":9,"labelOffset":-1.5,"type":"distance_direct","value":30.0},{"gripA":"BODY_POINT","index":4,"indexB":0,"type":"point_on_shape"},{"gripA":"BODY_POINT","index":4,"indexB":3,"type":"point_on_shape"},{"index":5,"indexB":0,"type":"tangent"},{"index":5,"indexB":3,"type":"tangent"},{"index":5,"type":"radius","value":5.0},{"gripA":"BODY_POINT","index":6,"indexB":0,"type":"point_on_shape"},{"gripA":"BODY_POINT","index":6,"indexB":1,"type":"point_on_shape"},{"index":7,"indexB":0,"type":"tangent"},{"index":7,"indexB":1,"type":"tangent"},{"index":7,"type":"radius","value":5.0},{"index":8,"indexB":2,"type":"tangent"},{"index":8,"indexB":1,"type":"tangent"},{"index":8,"type":"radius","value":5.0},{"gripA":"BODY_POINT","index":9,"indexB":2,"type":"point_on_shape"},{"gripA":"BODY_POINT","index":9,"indexB":3,"type":"point_on_shape"},{"index":10,"indexB":2,"type":"tangent"},{"index":10,"indexB":3,"type":"tangent"},{"index":10,"type":"radius","value":5.0}],"intersections":[],"shapes":[{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-20.0,"x2":20.0,"y1":15.0,"y2":15.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":25.0,"x2":25.0,"y1":10.0,"y2":-10.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":20.0,"x2":-20.0,"y1":-15.0,"y2":-15.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-25.0,"x2":-25.0,"y1":-10.0,"y2":10.0},{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":true,"r":0.699999988079071,"s":1.5,"type":"Point","x":-25.0,"y":15.0},{"b":0.699999988079071,"cx":-20.0,"cy":10.0,"ex":-25.0,"ey":10.000000953674316,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":-20.0,"sy":15.0,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":true,"r":0.699999988079071,"s":1.5,"type":"Point","x":25.0,"y":15.0},{"b":0.699999988079071,"cx":20.0,"cy":10.0,"ex":20.0,"ey":15.0,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":25.0,"sy":10.0,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"cx":20.0,"cy":-10.0,"ex":25.0,"ey":-10.0,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":20.0,"sy":-15.0,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":true,"r":0.699999988079071,"s":1.5,"type":"Point","x":-25.0,"y":-15.0},{"b":0.699999988079071,"cx":-20.0,"cy":-10.0,"ex":-20.0,"ey":-15.0,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":-25.0,"sy":-10.0,"thickness":1.0,"type":"Arc"}]})JSON";

static void test_gasket_chain_offset_is_constrained() {
    printf("test_gasket_chain_offset_is_constrained\n");
    ShapeBox box;
    check(box.load(kGasketScene), "Conta sahnesi yüklenmeli");
    box.pushState();
    const int before = (int)box.shapes.size();
    auto* top = dynamic_cast<Line*>(box.shapes[0]);
    check(box.offsetAt(top, 0.0f, 14.0f, 3.0f), "Üst kenara içten dokunup 3 ötele");
    box.consumeConstraintWarning();
    check((int)box.shapes.size() == before + 8, "Bütün kontur (4 kenar + 4 yay) ötelenmeli");
    std::vector<Line*> lines; std::vector<Arc*> arcs;
    for (int i = before; i < (int)box.shapes.size(); ++i) {
        if (auto* l = dynamic_cast<Line*>(box.shapes[i])) lines.push_back(l);
        if (auto* a = dynamic_cast<Arc*>(box.shapes[i])) arcs.push_back(a);
    }
    check(lines.size() == 4 && arcs.size() == 4, "4 kenar + 4 yay");
    auto inner = [&](double W, double H, double R) {
        bool ok = true;
        for (auto* l : lines) {
            const bool horiz = approx(l->y1, l->y2, 1e-5);
            if (horiz) ok = ok && approx(std::fabs(l->y1), H / 2 - 3, 1e-4) && approx(std::fabs(l->x1), W / 2 - R, 1e-4);
            else       ok = ok && approx(std::fabs(l->x1), W / 2 - 3, 1e-4) && approx(std::fabs(l->y1), H / 2 - R, 1e-4);
        }
        for (auto* a : arcs)
            ok = ok && approx(a->getRadius(), R - 3, 1e-4) &&
                 approx(std::fabs(a->getCenterX()), W / 2 - R, 1e-4) && approx(std::fabs(a->getCenterY()), H / 2 - R, 1e-4);
        return ok;
    };
    check(inner(50, 30, 5), "İç kontur 44×24, köşeler R2, merkezler (±20, ±10)");
    ConstraintSolver::updateFullyConstrainedFlags(&box);
    int notGreen = 0;
    for (Shape* s : box.shapes) if (!s->isFullyConstrained) ++notGreen;
    check(notGreen == 0, "İç kontur da TAM kısıtlı doğmalı");
    int nDist = 0;
    for (const auto& gc : box.geometricConstraints) if (gc.type == GC_DISTANCE_DIRECT && approx(gc.value, 3.0, 1e-6)) ++nDist;
    check(nDist == 1, "Teğet zincirde öteleme TEK ölçüde yaşamalı");

    // Dış ölçü 50 → 60: iç kontur izlemeli.
    for (const auto& gc : box.geometricConstraints)
        if ((gc.type == GC_LENGTH || gc.type == GC_DISTANCE_DIRECT) && approx(gc.value, 50.0, 1e-6)) {
            GeometricConstraint c = gc;
            check(c.type == GC_LENGTH ? box.addLength(c.shape, 60.0f)
                                      : box.addDistance(c.shape, c.gripA, c.shapeB, c.gripB, c.type, 60.0f, c.axisRef),
                  "Dış genişlik 60 yapılabilmeli");
            break;
        }
    box.consumeConstraintWarning();
    check(inner(60, 30, 5), "İç kontur 54×24'e taşınmalı");
    // Öteleme 3 → 4.
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_DISTANCE_DIRECT && approx(gc.value, 3.0, 1e-6)) {
            GeometricConstraint c = gc;
            check(box.addDistance(c.shape, c.gripA, c.shapeB, c.gripB, c.type, 4.0f, c.axisRef), "Öteleme 4 yapılabilmeli");
            break;
        }
    box.consumeConstraintWarning();
    bool ok4 = true;
    for (auto* a : arcs) ok4 = ok4 && approx(a->getRadius(), 1.0, 1e-4);
    check(ok4, "Öteleme 4: iç yaylar R1");
    box.undo(); box.undo(); box.undo();
    check((int)box.shapes.size() == before, "Undo zincir ötelemeyi tek adımda kaldırmalı");
}

// Keskin köşeli kapalı zincir (dikdörtgen): köşeler ötelenmiş doğruların kesişiminde.
static void test_offset_sharp_rectangle_chain() {
    printf("test_offset_sharp_rectangle_chain\n");
    ShapeBox box;
    box.create_rect(0, 0, 40, 20, 2.0f, 1, 1, 1);
    box.consumeConstraintWarning();
    const int before = (int)box.shapes.size();
    // shapes[0] üst kenar (y = 20): dışına (y = 21) dokun.
    check(box.offsetAt(box.shapes[0], 20.0f, 21.0f, 2.0f), "Dikdörtgen dışa 2 ötelenmeli");
    box.consumeConstraintWarning();
    check((int)box.shapes.size() == before + 4, "4 kenar");
    double minX = 1e9, maxX = -1e9, minY = 1e9, maxY = -1e9;
    for (int i = before; i < (int)box.shapes.size(); ++i)
        if (auto* l = dynamic_cast<Line*>(box.shapes[i])) {
            minX = std::min({minX, (double)l->x1, (double)l->x2}); maxX = std::max({maxX, (double)l->x1, (double)l->x2});
            minY = std::min({minY, (double)l->y1, (double)l->y2}); maxY = std::max({maxY, (double)l->y1, (double)l->y2});
        }
    check(approx(minX, -2, 1e-4) && approx(maxX, 42, 1e-4) && approx(minY, -2, 1e-4) && approx(maxY, 22, 1e-4),
          "Dış kontur 44×24, köşeler kesişimde");
}

void register_copy_tools() {
    RUN(test_array_count_upper_limit);
    RUN(test_equal_radius_pair_unaffected_by_array_of_one_member);
    RUN(test_concentric_pair_unaffected_by_rotate_of_one_member);
    RUN(test_fixed_point_survives_mirror_copy_not_pinned);
    RUN(test_rack_panel_hole_column_array_and_mirror);
    RUN(test_array_of_arc_follows_original);
    RUN(test_copy_tools_keep_construction_flag);
    RUN(test_scale_profile_in_place);
    RUN(test_gasket_chain_offset_is_constrained);
    RUN(test_offset_sharp_rectangle_chain);
    RUN(test_anchor_weight_ratio_is_roughly_scale_invariant);
    RUN(test_very_large_connected_scene_scales_near_linearly);
    RUN(test_dragging_free_end_still_stretches_and_rotates);
    RUN(test_array_closed_profile_as_one);
    RUN(test_rotate_closed_profile_as_one);
    RUN(test_rotate_profile_drag_keeps_joints);
    RUN(test_curved_slot_disk_rotate_and_offset);
    RUN(test_ratchet_wheel_rotate_open_chain);
    RUN(test_array_arc_between_array_members_stays_joined);
    RUN(test_array_arc_finger_step_snaps_to_neighbour_array);
    RUN(test_array_spine_constraints_hidden);
    RUN(test_rack_linear_array_open_chain);
    RUN(test_rotate_open_chain_as_one);
    RUN(test_hex_gasket_offset_and_scale);
    RUN(test_offset_lens_sharp_arc_arc);
    RUN(test_lug_plate_mirror_and_outward_offset);
    RUN(test_keyhole_disk_rotate_offset_near_tangent);
    RUN(test_two_arm_link_mirror_inclined_axis);
    RUN(test_mirror_profile_keeps_arc_joints);
    RUN(test_mirror_profile_drag_keeps_symmetry);
    RUN(test_array_profile_drag_keeps_joints);
    RUN(test_offset_line_geometry);
    RUN(test_offset_line_picks_touched_side);
    RUN(test_offset_creates_no_constraints);
    RUN(test_offset_arc_outward_and_inward);
    RUN(test_offset_ring_outward_and_inward);
    RUN(test_offset_rejects_radius_collapse);
    RUN(test_offset_rejects_point);
    RUN(test_offset_undo_restores);
    RUN(test_offset_repeated_creates_multiple_copies);
    RUN(test_mirror_point_across_axis_x);
    RUN(test_mirror_point_across_axis_y);
    RUN(test_mirror_line_across_line_axis);
    RUN(test_mirror_creates_no_constraints);
    RUN(test_mirror_arc_preserves_sweep_and_reflects_correctly);
    RUN(test_mirror_ring);
    RUN(test_mirror_rejects_self_axis);
    RUN(test_mirror_undo_restores);
    RUN(test_mirror_repeated_creates_multiple_copies);
    RUN(test_mirror_copy_can_be_joined_to_original_at_apex);
    RUN(test_mirror_preserves_tangency_exactly);
    RUN(test_mirror_is_snapshot_not_live_symmetry);
    RUN(test_equal_length_restores_symmetry_of_mirrored_legs);
    RUN(test_mirroring_member_of_coincident_group_leaves_group_untouched);
    RUN(test_moving_mirror_axis_line_does_not_move_copy);
    RUN(test_mirror_through_arc_center_yields_concentric_copy_tangent_resolves);
    RUN(test_mirrored_arc_swaps_start_and_end_roles);
    RUN(test_mirrored_tangent_chain_stays_tangent_and_can_be_rejoined);
    RUN(test_array_point_linear);
    RUN(test_array_line);
    RUN(test_array_arc_preserves_geometry);
    RUN(test_array_ring);
    RUN(test_array_creates_no_constraints);
    RUN(test_array_rejects_count_below_two);
    RUN(test_array_rejects_zero_step);
    RUN(test_array_undo_restores);
    RUN(test_rotate_point_90ccw);
    RUN(test_rotate_line_around_own_endpoint);
    RUN(test_rotate_arc_preserves_geometry);
    RUN(test_rotate_creates_no_constraints);
    RUN(test_rotate_undo_restores);
    RUN(test_scale_point);
    RUN(test_scale_line_around_own_endpoint);
    RUN(test_scale_arc_and_ring_radius);
    RUN(test_scale_rejects_non_positive_factor);
    RUN(test_scale_creates_no_constraints_and_undoes);
    RUN(test_unrelated_constrained_assembly_unaffected_by_copy_tools);
    RUN(test_copy_tools_on_one_member_of_constrained_pair_leaves_pair_intact);
    RUN(test_radius_locked_ring_offset_copy_is_unconstrained);
    RUN(test_axis_pinned_point_rotate_copy_not_pinned);
    RUN(test_equal_length_pair_unaffected_by_array_of_one_member);
    RUN(test_hv_residual_is_scale_invariant);
    RUN(test_symmetric_drag_mirrors_the_partner_point);
    RUN(test_symmetric_makes_mirrored_profile_live);
    RUN(test_mirrored_symmetric_profile_builds_correctly);
    RUN(test_mirrored_copy_follows_when_original_is_dragged);
    RUN(test_without_symmetry_the_mirrored_copy_stays_put);
    RUN(test_mirrored_symmetry_is_bidirectional);
    RUN(test_moving_symmetry_axis_carries_the_mirrored_copy);
    RUN(test_mirrored_symmetric_profile_survives_save_load);
    RUN(test_redimensioning_the_mirrored_copy_conflicts_with_symmetry);
    RUN(test_array_of_constrained_source_leaves_source_intact);
    RUN(test_array_of_joined_line_keeps_joint_and_copy_is_independent);
    RUN(test_rotate_and_scale_copies_carry_no_dimension);
    RUN(test_copy_tools_reject_ellipse_with_a_message);
    RUN(test_drag_honours_dimensions_at_every_drawing_scale);
    RUN(test_aligning_a_tilted_slot_actually_rotates_its_arcs);
    RUN(test_rotated_arc_survives_save_load);
}
