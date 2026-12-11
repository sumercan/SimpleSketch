// test_symmetry.cpp — konu dosyası (tools/split_tests.py ile main.cpp'den çıkarıldı, 2026-11-19; testler AYNEN).
// Yeni test: işlevi buraya ekle + register_symmetry() içine RUN(test_adi); yaz.
#include "test_common.h"


// 37. teknik resim — bölüm daireli flanş (2026-11-13). Nokta bir DAİRENİN üzerinde (36'da çizgi)
// + elle kurulan canlı Simetri (eksene göre). R40 disk ve R30 yardımcı bölüm dairesi orijinde;
// H1 merkezi bölüm dairesinde, X eksenine 12; H2 = H1'in Y'ye, H3/H4 = H1/H2'nin X'e simetriği.
// Kuram: H1 = (√(R² − h²), h).
static void test_pcd_flange_point_on_circle_symmetry() {
    printf("test_pcd_flange_point_on_circle_symmetry\n");
    ShapeBox box;
    auto* disk = box.create_ring(0.6f, -0.4f, 40.5f, 2.0f, 64, 1, 1, 1);
    auto* pcd = box.create_ring(-0.3f, 0.5f, 29.2f, 2.0f, 64, 1, 1, 1);
    pcd->isConstruction = true;
    check(box.addCoincidentToAxis(CMC_ORIGIN, disk, CENTER_POINT_RING) && box.addCoincidentToAxis(CMC_ORIGIN, pcd, CENTER_POINT_RING) &&
          box.addRadius(disk, 40.0f) && box.addRadius(pcd, 30.0f), "Disk R40, bölüm dairesi R30, orijinde");
    auto* H1 = box.create_ring(26.0f, 13.5f, 4.4f, 2.0f, 64, 1, 1, 1);
    auto* H2 = box.create_ring(-25.0f, 11.0f, 3.7f, 2.0f, 64, 1, 1, 1);
    auto* H3 = box.create_ring(27.5f, -12.0f, 4.2f, 2.0f, 64, 1, 1, 1);
    auto* H4 = box.create_ring(-26.5f, -13.0f, 3.9f, 2.0f, 64, 1, 1, 1);
    check(box.addPointOnShape(H1, CENTER_POINT_RING, pcd), "H1 merkezi bölüm dairesinde");
    check(box.addRadius(H1, 4.0f) && box.addEqualLength(H1, H2) && box.addEqualLength(H1, H3) && box.addEqualLength(H1, H4) &&
          box.addDistance(H1, CENTER_POINT_RING, nullptr, NONE, GC_DISTANCE_V, 12.0f, CMC_AXIS_X), "Ø8, X eksenine 12");
    check(box.addSymmetric(H1, CENTER_POINT_RING, H2, CENTER_POINT_RING, nullptr, CMC_AXIS_Y) &&
          box.addSymmetric(H1, CENTER_POINT_RING, H3, CENTER_POINT_RING, nullptr, CMC_AXIS_X) &&
          box.addSymmetric(H2, CENTER_POINT_RING, H4, CENTER_POINT_RING, nullptr, CMC_AXIS_X), "Simetriler: Y, X, X");

    auto verify = [&](double R, double h, const char* tag) {
        box.pushState();
        const double x = std::sqrt(R * R - h * h);
        double worst = 0;
        auto pt = [&](Ring* r, double ex, double ey) { worst = std::max({worst, std::fabs(r->x - ex), std::fabs(r->y - ey), std::fabs(r->radius - 4.0)}); };
        pt(H1, x, h); pt(H2, -x, h); pt(H3, x, -h); pt(H4, -x, -h);
        worst = std::max({worst, std::fabs(disk->radius - 40.0), std::fabs(pcd->radius - R),
                          (double)std::fabs(disk->x) + std::fabs(disk->y), (double)std::fabs(pcd->x) + std::fabs(pcd->y)});
        bool green = true;
        for (Shape* s : box.shapes) green = green && s->isFullyConstrained;
        if (worst >= 1e-5 || !green) printf("  %s: en kötü %.2e, yeşil %d\n", tag, worst, (int)green);
        check(worst < 1e-5 && green, tag);
    };
    verify(30, 12, "R30, h 12");
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    check(box.addRadius(pcd, 35.0f), "Bölüm dairesi 30 → 35");
    verify(35, 12, "R35: delikler daireyi izler");
    check(box.addDistance(H1, CENTER_POINT_RING, nullptr, NONE, GC_DISTANCE_V, 20.0f, CMC_AXIS_X), "h 12 → 20");
    verify(35, 20, "h 20: dört delik simetrik kalır");
    check(box.addDistance(H1, CENTER_POINT_RING, nullptr, NONE, GC_DISTANCE_V, 34.0f, CMC_AXIS_X), "h 34 (eksene yakın, √(35²−34²) ≈ 8.3)");
    verify(35, 34, "h 34");
    box.consumeConstraintWarning();
    check(!box.addDistance(H1, CENTER_POINT_RING, nullptr, NONE, GC_DISTANCE_V, 36.0f, CMC_AXIS_X), "h 36 > R35 reddedilir");
    check(!box.consumeConstraintWarning().empty(), "Ret mesajlı");
    verify(35, 34, "Retten sonra sahne aynı");
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
}

// 38. teknik resim — çeyrek daire plaka (2026-11-13). Nokta bir YAYIN üzerinde; elle Simetri,
// ekseni EĞİK bir yardımcı çizgi (önceki elle simetriler X/Y eksenine); yardımcı yayın uçları
// eksenlere çakışık. Profil: X ekseninde kenar + orijin merkezli R yay + Y ekseninde kenar.
// H1 yardımcı yayda (r), X eksenine h; H2 = H1'in φ açılı çizgiye göre yansıması.
static void test_quarter_plate_point_on_arc_inclined_symmetry() {
    printf("test_quarter_plate_point_on_arc_inclined_symmetry\n");
    ShapeBox box;
    auto* B = box.create_line(0.4f, 0.3f, 50.6f, -0.2f, 2.0f, 1, 1, 1);
    auto* A = box.create_arc(0.2f, -0.3f, 50.6f, -0.2f, -0.4f, 49.5f, 2.0f, 1, 1, 1);
    auto* L = box.create_line(-0.4f, 49.5f, 0.4f, 0.3f, 2.0f, 1, 1, 1);
    check(A != nullptr, "Profil yayı oluşmalı");
    if (!A) return;
    box.linkCoincident(B, END_POINT, A, START_POINT); box.linkCoincident(A, END_POINT, L, START_POINT);
    box.linkCoincident(L, END_POINT, B, START_POINT);
    check(box.addCoincidentToAxis(CMC_ORIGIN, B, START_POINT) && box.addHorizontal(B) && box.addVertical(L) &&
          box.addCoincident(B, START_POINT, A, CENTER_POINT_ARC) && box.addRadius(A, 50.0f), "Profil: R50 çeyrek, köşe orijinde");
    auto* G = box.create_arc(0.3f, 0.2f, 34.0f, 1.0f, 1.2f, 35.5f, 2.0f, 1, 1, 1);   // yardımcı yay
    check(G != nullptr, "Yardımcı yay oluşmalı");
    if (!G) return;
    G->isConstruction = true;
    check(box.addCoincident(B, START_POINT, G, CENTER_POINT_ARC) && box.addRadius(G, 35.0f) &&
          box.addCoincidentToAxis(CMC_AXIS_X, G, START_POINT) && box.addCoincidentToAxis(CMC_AXIS_Y, G, END_POINT),
          "Yardımcı yay R35, uçları eksenlerde");
    auto* X = box.create_line(0.5f, 0.5f, 33.0f, 36.0f, 2.0f, 1, 1, 1);   // simetri ekseni
    X->isConstruction = true;
    check(box.addCoincident(B, START_POINT, X, START_POINT) && box.addAngle(X, nullptr, CMC_AXIS_X, 45.0f) && box.addLength(X, 50.0f),
          "Yardımcı eksen: orijinden 45°, boy 50");
    auto* H1 = box.create_ring(31.0f, 16.0f, 4.3f, 2.0f, 64, 1, 1, 1);
    auto* H2 = box.create_ring(14.0f, 30.0f, 3.6f, 2.0f, 64, 1, 1, 1);
    check(box.addPointOnShape(H1, CENTER_POINT_RING, G), "H1 merkezi yardımcı YAYIN üzerinde");
    check(box.addRadius(H1, 4.0f) && box.addEqualLength(H1, H2) &&
          box.addDistance(H1, CENTER_POINT_RING, nullptr, NONE, GC_DISTANCE_V, 15.0f, CMC_AXIS_X), "Ø8, X eksenine 15");
    check(box.addSymmetric(H1, CENTER_POINT_RING, H2, CENTER_POINT_RING, X, CMC_GRIP), "H2 = H1'in eğik çizgiye göre simetriği");

    auto verify = [&](double R, double r, double h, double phiDeg, const char* tag) {
        box.pushState();
        const double x = std::sqrt(r * r - h * h), p2 = 2 * phiDeg * M_PI / 180;
        const double x2 = x * std::cos(p2) + h * std::sin(p2), y2 = x * std::sin(p2) - h * std::cos(p2);
        double worst = 0;
        auto pt = [&](double ax, double ay, double ex, double ey) { worst = std::max({worst, std::fabs(ax - ex), std::fabs(ay - ey)}); };
        pt(B->x1, B->y1, 0, 0); pt(B->x2, B->y2, R, 0); pt(L->x1, L->y1, 0, R);
        pt(A->getCenterX(), A->getCenterY(), 0, 0); pt(G->getCenterX(), G->getCenterY(), 0, 0);
        pt(G->body->getStartX(), G->body->getStartY(), r, 0); pt(G->body->getEndX(), G->body->getEndY(), 0, r);
        pt(X->x2, X->y2, 50 * std::cos(phiDeg * M_PI / 180), 50 * std::sin(phiDeg * M_PI / 180));
        pt(H1->x, H1->y, x, h); pt(H2->x, H2->y, x2, y2);
        worst = std::max({worst, std::fabs(A->getRadius() - R), std::fabs(G->getRadius() - r),
                          std::fabs(H1->radius - 4.0), std::fabs(H2->radius - 4.0)});
        bool green = true;
        for (Shape* s : box.shapes) green = green && s->isFullyConstrained;
        if (worst >= 1e-5 || !green) printf("  %s: en kötü %.2e, yeşil %d\n", tag, worst, (int)green);
        check(worst < 1e-5 && green, tag);
    };
    verify(50, 35, 15, 45, "R50 / r35 / h15 / 45°");
    check(box.consumeConstraintWarning().empty(), "Uyarısız");
    check(box.addRadius(A, 60.0f), "Profil R50 → 60");
    verify(60, 35, 15, 45, "R60: delikler yerinde");
    check(box.addRadius(G, 40.0f), "Yardımcı yay 35 → 40");
    verify(60, 40, 15, 45, "r40");
    check(box.addDistance(H1, CENTER_POINT_RING, nullptr, NONE, GC_DISTANCE_V, 10.0f, CMC_AXIS_X), "h 15 → 10");
    verify(60, 40, 10, 45, "h10");
    check(box.addAngleFromUser(X, nullptr, CMC_AXIS_X, 50.0f), "Eksen 45° → 50°");
    verify(60, 40, 10, 50, "50°: H2 yansımayı izler");
    check(box.consumeConstraintWarning().empty(), "Uyarı kalmamalı");
    ShapeBox re;
    check(re.load(box.save()) && re.shapes.size() == box.shapes.size(), "Kaydet / yükle");
}

// Simetriyle eksene oturmuş nokta (kendi eşiyle çakışık) PointOnShape ile eksene
// bağlı nokta gibi parmağı izlemeli. Ölçüldü (2026-11-05): eskiden y=-1.10/-1.16'da
// takılıyordu, PointOnShape -10.00'a iniyordu.
static void test_point_on_axis_by_symmetry_follows_the_finger() {
    printf("test_point_on_axis_by_symmetry_follows_the_finger\n");
    for (int variant = 0; variant < 3; ++variant) {
        ShapeBox box;
        auto* L1 = box.create_line(0, 0, 40, 30, 2.0f, 1, 1, 1);
        if (variant == 0) {
            auto* ax = box.create_line(0, -50, 0, 50, 2.0f, 1, 1, 1);
            box.addVertical(ax); box.addFixedPoint(ax, START_POINT, 0, -50);
            box.addPointOnShape(L1, START_POINT, ax);
        } else if (variant == 1) {
            auto* P = box.create_point(0, 0, 1, 1, 1, 3.0f);
            box.linkCoincident(L1, START_POINT, P, BODY_POINT);
            box.addSymmetric(L1, START_POINT, P, BODY_POINT, nullptr, CMC_AXIS_Y);
        } else {
            box.mirrorAt(L1, nullptr, CMC_AXIS_Y);
            box.linkCoincident(L1, START_POINT, box.shapes.back(), START_POINT);
        }
        box.consumeConstraintWarning();
        DeviceDrag d = deviceDragBegin(box, L1, START_POINT, 0, 0);
        for (int k = 1; k <= 10; ++k) deviceDragFrame(d, 0.5f * k, -1.0f * k);
        const char* name[] = {"PointOnShape", "elle simetri", "aynala + tepe eklemi"};
        check(d.rejected == 0 && approx(L1->x1, 0.0, 1e-3) && approx(L1->y1, -10.0, 1e-3),
              std::string("eksendeki nokta parmağı izlemeli: ") + name[variant]);
    }
}

// Tam senaryo: bir bacak çiz → aynala → tepede ve tabanda birleştir → taban yatay.
// Kapalı simetrik üçgen. Tepe sürüklenince ÜÇ eklem de kopmamalı, taban yatay kalmalı.
static void test_symmetric_closed_profile_holds_all_joints() {
    printf("test_symmetric_closed_profile_holds_all_joints\n");
    ShapeBox box;
    auto* L1 = box.create_line(0, 40, 30, 0, 2.0f, 1, 1, 1);   // tepe → sağ alt
    check(box.mirrorAt(L1, nullptr, CMC_AXIS_Y), "Sol bacak aynalanmalı");
    Line* L2 = dynamic_cast<Line*>(box.shapes.back());          // tepe → sol alt
    check(L2 != nullptr, "Sol bacak bir Line olmalı");
    if (!L2) return;
    auto* B = box.create_line(-30, 0, 30, 0, 2.0f, 1, 1, 1);   // taban

    check(box.linkCoincident(L1, START_POINT, L2, START_POINT), "Tepe eklemi");
    check(box.linkCoincident(L1, END_POINT, B, END_POINT), "Sağ alt eklem");
    check(box.linkCoincident(L2, END_POINT, B, START_POINT), "Sol alt eklem");
    check(box.addHorizontal(B), "Taban yatay yapılmalı");
    check((int)box.coincidentGroups.size() == 3, "Üç ayrı eklem grubu olmalı");

    // Tepeyi simetri ekseninin DIŞINA sürükle — profil kapalı kalmalı.
    L1->updateFromGrip(START_POINT, 12, 55, 0, 0);
    check(box.enforceConstraintsStrict(L1, START_POINT), "Tepe sürüklenmesi çözülmeli");

    check(std::hypot(L1->x1 - L2->x1, L1->y1 - L2->y1) < 0.05, "Tepe eklemi kopmamalı");
    check(std::hypot(L1->x2 - B->x2, L1->y2 - B->y2) < 0.05, "Sağ alt eklem kopmamalı");
    check(std::hypot(L2->x2 - B->x1, L2->y2 - B->y1) < 0.05, "Sol alt eklem kopmamalı");
    check(approx(B->y1, B->y2, 0.05), "Taban hâlâ yatay olmalı");
}

// Aynalayarak kurulmuş simetrik profil kaydet/yükle turundan sağ çıkmalı:
// şekil/kısıt sayıları korunmalı, eklemler kapalı kalmalı ve yüklenen sahne
// HÂLÂ sürüklenebilmeli (kısıtlar yeni pointer'lara doğru bağlanmış olmalı).
static void test_symmetric_profile_survives_save_load() {
    printf("test_symmetric_profile_survives_save_load\n");
    ShapeBox box;
    auto* L1 = box.create_line(0, 40, 30, 0, 2.0f, 1, 1, 1);
    box.mirrorAt(L1, nullptr, CMC_AXIS_Y);
    Line* L2 = dynamic_cast<Line*>(box.shapes.back());
    check(L2 != nullptr, "Sol bacak bir Line olmalı");
    if (!L2) return;
    auto* B = box.create_line(-30, 0, 30, 0, 2.0f, 1, 1, 1);
    box.linkCoincident(L1, START_POINT, L2, START_POINT);
    box.linkCoincident(L1, END_POINT, B, END_POINT);
    box.linkCoincident(L2, END_POINT, B, START_POINT);
    box.addHorizontal(B);
    box.addEqualLength(L1, L2);

    int shapesBefore = (int)box.shapes.size();
    int groupsBefore = (int)box.coincidentGroups.size();
    int geoBefore    = (int)box.geometricConstraints.size();
    std::string json = box.save();
    box.clear();
    box.load(json);

    check((int)box.shapes.size() == shapesBefore, "Şekil sayısı korunmalı");
    check((int)box.coincidentGroups.size() == groupsBefore, "Çakışıklık grupları korunmalı");
    check((int)box.geometricConstraints.size() == geoBefore, "Geometrik kısıtlar korunmalı");

    // Yüklenen sahnede bacakları yeniden bul (sıra korunur: L1, L2, B).
    Line* nL1 = dynamic_cast<Line*>(box.shapes[0]);
    Line* nL2 = dynamic_cast<Line*>(box.shapes[1]);
    Line* nB  = dynamic_cast<Line*>(box.shapes[2]);
    check(nL1 && nL2 && nB, "Yüklenen üç şekil de Line olmalı");
    if (!nL1 || !nL2 || !nB) return;
    check(std::hypot(nL1->x1 - nL2->x1, nL1->y1 - nL2->y1) < 0.05, "Tepe eklemi yüklemeden sonra da kapalı");

    nL1->updateFromGrip(START_POINT, 10, 52, 0, 0);
    check(box.enforceConstraintsStrict(nL1, START_POINT), "Yükleme sonrası sürükleme çözülmeli");
    check(std::hypot(nL1->x1 - nL2->x1, nL1->y1 - nL2->y1) < 0.05, "Tepe eklemi sürüklemeden sonra da kapalı");
    check(approx(nB->y1, nB->y2, 0.05), "Taban hâlâ yatay");
    check(approx(lineLen(nL1), lineLen(nL2), 0.05), "Eş Uzunluk yükleme sonrası da geçerli");
}

// Kullanıcının ASIL kullanım durumu: bir çizginin iki ucu + Y ekseni.
// Sonuç: x'ler toplamı 0 (eksene eşit ve zıt uzaklık) ve y'ler eşit (dik).
static void test_symmetric_line_ends_about_y_axis() {
    printf("test_symmetric_line_ends_about_y_axis\n");
    ShapeBox box;
    auto* l = box.create_line(10, 20, 80, 55, 2.0f, 1, 1, 1);
    check(box.addSymmetric(l, START_POINT, l, END_POINT, nullptr, CMC_AXIS_Y),
          "Bir çizginin iki ucu Y eksenine göre simetrik yapılabilmeli");
    check(approx(l->x1 + l->x2, 0.0, 0.05), "x'ler toplamı 0 olmalı (eksene eşit/zıt uzaklık)");
    check(approx(l->y1, l->y2, 0.05), "y'ler eşit olmalı ([P1P2] Y eksenine dik)");
    check(lineLen(l) > 1.0, "Çizgi sıfıra ÇÖKMEMELİ");
}

static void test_symmetric_line_ends_about_x_axis() {
    printf("test_symmetric_line_ends_about_x_axis\n");
    ShapeBox box;
    auto* l = box.create_line(10, 20, 80, 55, 2.0f, 1, 1, 1);
    check(box.addSymmetric(l, START_POINT, l, END_POINT, nullptr, CMC_AXIS_X),
          "X eksenine göre simetrik yapılabilmeli");
    check(approx(l->y1 + l->y2, 0.0, 0.05), "y'ler toplamı 0 olmalı");
    check(approx(l->x1, l->x2, 0.05), "x'ler eşit olmalı");
    check(lineLen(l) > 1.0, "Çizgi sıfıra ÇÖKMEMELİ");
}

// İki AYRI nokta, EĞİK bir çizgi ekseni: iki denklem de sağlanmalı.
static void test_symmetric_two_points_about_slanted_line_axis() {
    printf("test_symmetric_two_points_about_slanted_line_axis\n");
    ShapeBox box;
    auto* axis = box.create_line(0, 0, 100, 100, 2.0f, 1, 1, 1);   // 45°
    auto* p1 = box.create_point(60, 10, 1, 1, 1, 1.0f);
    auto* p2 = box.create_point(20, 70, 1, 1, 1, 1.0f);
    check(box.addSymmetric(p1, BODY_POINT, p2, BODY_POINT, axis, CMC_GRIP),
          "İki nokta eğik eksene göre simetrik yapılabilmeli");

    double d1 = signedPerpDist(p1->x, p1->y, axis), d2 = signedPerpDist(p2->x, p2->y, axis);
    check(std::fabs(d1 + d2) < 0.05, "Uzaklıklar eşit ve ZIT taraflarda olmalı");
    check(std::fabs(d1) > 1.0, "Noktalar eksenin ÜZERİNE çökmemeli");
    double sx = p2->x - p1->x, sy = p2->y - p1->y;
    double ax = axis->x2 - axis->x1, ay = axis->y2 - axis->y1;
    check(std::fabs((sx*ax + sy*ay) / std::hypot(ax, ay)) < 0.05, "[P1P2] eksene DİK olmalı");
    // Eksen bir ŞEKİL olarak dondurulur: kullanıcının sezgisi "eksen yerinde kalsın".
    check(approx(axis->x1, 0.0, 0.01) && approx(axis->y2, 100.0, 0.01), "Eksen KIPIRDAMAMALI");
}

// X/Y ekseni bir ŞEKİL değildir — kıpırdayamaz, bu yüzden sonuç TAM.
static void test_symmetric_about_world_axis_is_exact_under_drag() {
    printf("test_symmetric_about_world_axis_is_exact_under_drag\n");
    ShapeBox box;
    auto* p1 = box.create_point(-30, 30, 1, 1, 1, 1.0f);
    auto* p2 = box.create_point( 30, 30, 1, 1, 1, 1.0f);
    check(box.addSymmetric(p1, BODY_POINT, p2, BODY_POINT, nullptr, CMC_AXIS_Y), "Simetri kurulmalı");
    box.consumeConstraintWarning();

    p1->updateFromGrip(BODY_POINT, -10, 70, 0, 0);
    check(box.enforceConstraintsStrict(p1, BODY_POINT), "Sürükleme çözülmeli");
    check(approx(p2->x, 10.0, 0.1) && approx(p2->y, 70.0, 0.1), "Eş nokta tam aynada olmalı");
}

// ÖLÇÜLEN SEMANTİK: eksen SERBEST bir çizgiyse kendisi de bir serbestlik
// derecesidir — çözücü simetriyi ekseni oynatarak da sağlayabilir. Bu bir hata
// DEĞİL (gerçek CAD'de de böyledir); ekseni yerinde tutmak isteyen kullanıcı
// ona Yatay/Dikey/Sabit Nokta vermelidir (bkz. bir üstteki test).
static void test_symmetric_free_axis_is_itself_a_degree_of_freedom() {
    printf("test_symmetric_free_axis_is_itself_a_degree_of_freedom\n");
    ShapeBox box;
    auto* axis = box.create_line(50, 0, 50, 100, 2.0f, 1, 1, 1);   // HİÇBİR kısıtı yok
    auto* p1 = box.create_point(20, 30, 1, 1, 1, 1.0f);
    auto* p2 = box.create_point(80, 30, 1, 1, 1, 1.0f);
    box.addSymmetric(p1, BODY_POINT, p2, BODY_POINT, axis, CMC_GRIP);
    box.consumeConstraintWarning();

    p1->updateFromGrip(BODY_POINT, 10, 70, 0, 0);
    check(box.enforceConstraintsStrict(p1, BODY_POINT), "Sürükleme çözülmeli (çelişki DEĞİL)");
    // Kısıtlamanın KENDİSİ her hâlükârda sağlanmış olmalı — hangi konfigürasyonda
    // olduğu serbest, ama simetri denklemleri tutmalı.
    double d1 = signedPerpDist(p1->x, p1->y, axis), d2 = signedPerpDist(p2->x, p2->y, axis);
    check(std::fabs(d1 + d2) < 0.1, "Simetri denklemi (1) yine de sağlanmalı");
    double sx = p2->x - p1->x, sy = p2->y - p1->y;
    double ax = axis->x2 - axis->x1, ay = axis->y2 - axis->y1;
    check(std::fabs((sx*ax + sy*ay) / std::hypot(ax, ay)) < 0.1, "Simetri denklemi (2) yine de sağlanmalı");
}

// Ekseni sürüklemek İKİ noktayı da taşımalı (eksen alt-grafın parçası).
static void test_symmetric_dragging_axis_carries_both_points() {
    printf("test_symmetric_dragging_axis_carries_both_points\n");
    ShapeBox box;
    auto* axis = box.create_line(50, 0, 50, 100, 2.0f, 1, 1, 1);
    auto* p1 = box.create_point(20, 30, 1, 1, 1, 1.0f);
    auto* p2 = box.create_point(80, 30, 1, 1, 1, 1.0f);
    box.addSymmetric(p1, BODY_POINT, p2, BODY_POINT, axis, CMC_GRIP);
    box.consumeConstraintWarning();

    axis->updateFromGrip(BODY_LINE, 90, 0, 0, 0);
    check(box.enforceConstraintsStrict(axis, BODY_LINE), "Eksen sürüklemesi çözülmeli");
    check(approx(axis->x1, 90.0, 0.2), "Eksen gerçekten taşınmış olmalı");
    check(approx((p1->x + p2->x) * 0.5, axis->x1, 0.2), "İki noktanın ORTASI eksende kalmalı");
    check(approx(p2->x - p1->x, 60.0, 0.5), "Noktaların açıklığı korunmalı (rijit takip)");
}

// Geçersiz seçimlerin hepsi AÇIKLAYICI mesajla reddedilmeli ve iz bırakmamalı.
static void test_symmetric_invalid_selections_rejected_cleanly() {
    printf("test_symmetric_invalid_selections_rejected_cleanly\n");
    {   ShapeBox box; auto* l = box.create_line(10, 20, 80, 55, 2.0f, 1, 1, 1);
        check(!box.addSymmetric(l, START_POINT, l, START_POINT, nullptr, CMC_AXIS_Y),
              "Bir nokta KENDİSİYLE simetrik yapılamamalı");
        check(!box.consumeConstraintWarning().empty(), "Açıklayıcı mesaj verilmeli");
        check(box.geometricConstraints.empty(), "İz bırakmamalı"); }
    {   ShapeBox box; auto* l = box.create_line(10, 20, 80, 55, 2.0f, 1, 1, 1);
        check(!box.addSymmetric(l, START_POINT, l, END_POINT, l, CMC_GRIP),
              "Bir çizginin uçları KENDİ ÜZERİNE simetrik yapılamamalı");
        check(!box.consumeConstraintWarning().empty(), "Açıklayıcı mesaj verilmeli");
        check(box.geometricConstraints.empty(), "İz bırakmamalı"); }
    {   ShapeBox box; auto* l = box.create_line(10, 20, 80, 55, 2.0f, 1, 1, 1);
        auto* z = box.create_line(5, 5, 5, 5, 2.0f, 1, 1, 1);
        check(!box.addSymmetric(l, START_POINT, l, END_POINT, z, CMC_GRIP),
              "SIFIR uzunluklu eksen reddedilmeli");
        check(!box.consumeConstraintWarning().empty(), "Açıklayıcı mesaj verilmeli"); }
    {   ShapeBox box; auto* l = box.create_line(10, 20, 80, 55, 2.0f, 1, 1, 1);
        check(!box.addSymmetric(l, START_POINT, l, END_POINT, nullptr, CMC_GRIP),
              "Eksen SEÇİLMEDİYSE reddedilmeli");
        check(!box.consumeConstraintWarning().empty(), "Açıklayıcı mesaj verilmeli"); }
    {   ShapeBox box; auto* l = box.create_line(10, 20, 80, 55, 2.0f, 1, 1, 1);
        auto* rg = box.create_ring(0, 0, 10, 2.0f, 32, 1, 1, 1);
        check(!box.addSymmetric(l, START_POINT, l, END_POINT, rg, CMC_GRIP),
              "Eksen olarak HALKA reddedilmeli (yalnızca çizgi/eksen)");
        check(!box.consumeConstraintWarning().empty(), "Açıklayıcı mesaj verilmeli"); }
}

// Aynı çift + aynı eksen iki kez eklenemez (yön simetriktir: A-B ile B-A aynıdır).
static void test_symmetric_duplicate_rejected_in_both_orders() {
    printf("test_symmetric_duplicate_rejected_in_both_orders\n");
    ShapeBox box;
    auto* axis = box.create_line(0, -50, 0, 50, 2.0f, 1, 1, 1);
    auto* l = box.create_line(10, 20, 80, 55, 2.0f, 1, 1, 1);
    check(box.addSymmetric(l, START_POINT, l, END_POINT, axis, CMC_GRIP), "İlk ekleme");
    box.consumeConstraintWarning();
    check(!box.addSymmetric(l, START_POINT, l, END_POINT, axis, CMC_GRIP), "AYNI ekleme reddedilmeli");
    check(!box.addSymmetric(l, END_POINT, l, START_POINT, axis, CMC_GRIP), "TERS sıralı ekleme de reddedilmeli");
    int sym = 0;
    for (const auto& gc : box.geometricConstraints) if (gc.type == GC_SYMMETRIC) sym++;
    check(sym == 1, "Tek bir simetri kısıtı kalmalı");
}

// Kaydet/yükle: hem çizgi-eksenli hem X/Y-eksenli simetri korunmalı ve yüklenen
// sahne HÂLÂ çözülebilmeli (üçüncü referans doğru pointer'a bağlanmış olmalı).
static void test_symmetric_survives_save_load() {
    printf("test_symmetric_survives_save_load\n");
    ShapeBox box;
    auto* axis = box.create_line(0, -50, 0, 50, 2.0f, 1, 1, 1);
    auto* l = box.create_line(10, 20, 80, 55, 2.0f, 1, 1, 1);
    box.addSymmetric(l, START_POINT, l, END_POINT, axis, CMC_GRIP);   box.consumeConstraintWarning();
    auto* p1 = box.create_point(-30, 80, 1, 1, 1, 1.0f);
    auto* p2 = box.create_point( 30, 80, 1, 1, 1, 1.0f);
    box.addSymmetric(p1, BODY_POINT, p2, BODY_POINT, nullptr, CMC_AXIS_Y); box.consumeConstraintWarning();

    std::string json = box.save();
    box.clear();
    box.load(json);

    int withAxisShape = 0, withWorldAxis = 0;
    for (const auto& gc : box.geometricConstraints) {
        if (gc.type != GC_SYMMETRIC) continue;
        if (gc.axisShape) withAxisShape++; else withWorldAxis++;
    }
    check(withAxisShape == 1, "Çizgi-eksenli simetri eksen ŞEKLİYLE birlikte yüklenmeli");
    check(withWorldAxis == 1, "X/Y-eksenli simetri axisRef ile yüklenmeli");

    // Yüklenen sahne hâlâ çözülebilmeli.
    Point* np1 = dynamic_cast<Point*>(box.shapes[2]);
    check(np1 != nullptr, "Yüklenen nokta bulunmalı");
    if (!np1) return;
    np1->updateFromGrip(BODY_POINT, -45, 95, 0, 0);
    check(box.enforceConstraintsStrict(np1, BODY_POINT), "Yükleme sonrası sürükleme çözülmeli");
    Point* np2 = dynamic_cast<Point*>(box.shapes[3]);
    if (np2) check(approx(np2->x, 45.0, 0.2) && approx(np2->y, 95.0, 0.2),
                   "Yüklenen simetri hâlâ CANLI olmalı");
}

// EKSEN ŞEKLİ SİLİNİRSE simetri kısıtı da gitmeli — yoksa sarkık pointer kalırdı.
// (GC_SYMMETRIC'in üçüncü referansı removeConstraintsFor'a AYRICA eklendi.)
static void test_symmetric_removed_when_axis_shape_is_deleted() {
    printf("test_symmetric_removed_when_axis_shape_is_deleted\n");
    ShapeBox box;
    auto* axis = box.create_line(0, -50, 0, 50, 2.0f, 1, 1, 1);
    auto* l = box.create_line(10, 20, 80, 55, 2.0f, 1, 1, 1);
    check(box.addSymmetric(l, START_POINT, l, END_POINT, axis, CMC_GRIP), "Simetri kurulmalı");
    box.consumeConstraintWarning();
    check((int)box.geometricConstraints.size() == 1, "Bir kısıt olmalı");

    box.removeConstraintsFor(axis);
    for (const auto& gc : box.geometricConstraints)
        check(gc.type != GC_SYMMETRIC, "Eksen silinince simetri kısıtı da SİLİNMELİ");
    check(box.geometricConstraints.empty(), "Sarkık kısıt kalmamalı");
}

// KULLANICI CİHAZDA BULDU (2026-08-31): "yayın başlangıç ve bitiş açısını seçtim,
// eksene göre bu iki noktayı simetrik yaptığımda YAY NOKTAYA DÖNÜŞTÜ."
//
// KÖK NEDEN (ölçüldü, varsayılmadı): çözücünün Arc modelinde yayın YALNIZCA 3 kanalı
// var (cx, cy, r) — başlangıç/süpürme AÇILARI kanal DEĞİL, `ConstraintSolver::readGripXY`
// onları CANLI ve SABİT okuyor. O yüzden yayın kendi iki noktası arasındaki vektör
//     P2 − P1 = r · [(cos β − cos α), (sin β − sin α)]
// biçimindedir: YÖNÜ RİJİT, yalnızca r ölçekler. Simetrinin ikinci denklemi
// [P1P2] ⟂ eksen olduğu için, kiriş zaten dik değilse tek çözüm r = 0'dır.
// ÖLÇÜM: r 30 → 0.001 (çökme tabanı); merkez+başlangıç çifti de aynı sonucu veriyor.
//
// DÜZELTME: aynı yayın İKİ NOKTASI arasında simetri REDDEDİLİYOR.
static void test_symmetric_rejects_two_grips_of_the_same_arc() {
    printf("test_symmetric_rejects_two_grips_of_the_same_arc\n");
    // Başlangıç + bitiş (kullanıcının bildirdiği tam senaryo)
    {   ShapeBox box;
        auto* a = box.create_arc(50, 50, 80, 50, 50, 80, 2.0f, 1, 1, 1);  // merkez(50,50) r=30
        float r0 = a->getRadius();
        check(!box.addSymmetric(a, START_POINT, a, END_POINT, nullptr, CMC_AXIS_Y),
              "Yayın kendi başlangıç/bitişi simetrik yapılamamalı");
        check(!box.consumeConstraintWarning().empty(), "Açıklayıcı mesaj verilmeli");
        check(box.geometricConstraints.empty(), "Reddedilen kısıt iz bırakmamalı");
        check(approx(a->getRadius(), r0, 0.01), "YAY ÇÖKMEMELİ — yarıçap korunmalı");
    }
    // Merkez + başlangıç: aynı tuzak, o da reddedilmeli
    {   ShapeBox box;
        auto* a = box.create_arc(50, 50, 80, 50, 50, 80, 2.0f, 1, 1, 1);
        float r0 = a->getRadius();
        check(!box.addSymmetric(a, CENTER_POINT_ARC, a, START_POINT, nullptr, CMC_AXIS_Y),
              "Yayın merkez/başlangıç çifti de simetrik yapılamamalı");
        check(approx(a->getRadius(), r0, 0.01), "YAY ÇÖKMEMELİ");
    }
    // Çizgi ekseniyle de aynı yasak geçerli (eksen tipinden bağımsız kural)
    {   ShapeBox box;
        auto* axis = box.create_line(0, -50, 0, 50, 2.0f, 1, 1, 1);
        auto* a = box.create_arc(50, 50, 80, 50, 50, 80, 2.0f, 1, 1, 1);
        float r0 = a->getRadius();
        check(!box.addSymmetric(a, START_POINT, a, END_POINT, axis, CMC_GRIP),
              "Çizgi ekseninde de reddedilmeli");
        check(approx(a->getRadius(), r0, 0.01), "YAY ÇÖKMEMELİ");
    }
}

// Yasak DAR olmalı: İKİ FARKLI yayın noktaları arasında simetri MEŞRUDUR ve
// çalışır (orada her yayın kendi merkezi serbest, kiriş kısıtı rijit değil).
static void test_symmetric_between_two_different_arcs_still_works() {
    printf("test_symmetric_between_two_different_arcs_still_works\n");
    ShapeBox box;
    auto* a1 = box.create_arc(-50, 50, -20, 50, -50, 80, 2.0f, 1, 1, 1);
    auto* a2 = box.create_arc( 50, 50,  80, 50,  50, 80, 2.0f, 1, 1, 1);
    check(box.addSymmetric(a1, START_POINT, a2, START_POINT, nullptr, CMC_AXIS_Y),
          "İki AYRI yayın noktaları simetrik yapılabilmeli");
    check(a1->getRadius() > 1.0 && a2->getRadius() > 1.0, "Hiçbir yay ÇÖKMEMELİ");
    check(std::fabs(a1->body->getStartX() + a2->body->getStartX()) < 0.1,
          "İki nokta Y eksenine göre aynada olmalı");
    check(approx(a1->body->getStartY(), a2->body->getStartY(), 0.1),
          "İki nokta aynı yükseklikte olmalı");
}

// Yasak yalnızca YAYA özgü: çizginin kendi iki ucu (kullanıcının ASIL kullanım
// durumu) etkilenmemeli — Line'ın 4 kanalı var, iki uç da serbest.
static void test_symmetric_same_line_ends_unaffected_by_arc_ban() {
    printf("test_symmetric_same_line_ends_unaffected_by_arc_ban\n");
    ShapeBox box;
    auto* l = box.create_line(10, 20, 80, 55, 2.0f, 1, 1, 1);
    check(box.addSymmetric(l, START_POINT, l, END_POINT, nullptr, CMC_AXIS_Y),
          "Çizginin kendi iki ucu HÂLÂ simetrik yapılabilmeli");
    check(approx(l->x1 + l->x2, 0.0, 0.05), "Simetri sağlanmalı");
    check(lineLen(l) > 1.0, "Çizgi çökmemeli");
}

// ÖLÇÜ DEĞİŞTİRME simetri üzerinden yayılıyor: orijinale verilen ölçü kopyayı da
// yeniden şekillendirir (kopyanın kendi ölçüsü YOK, onu simetri sürüyor).
static void test_dimension_change_propagates_across_symmetry() {
    printf("test_dimension_change_propagates_across_symmetry\n");
    ShapeBox box;
    MirroredProfile s = buildMirroredSymmetricProfile(box);
    if (!s.c2 || !s.c3 || !s.ct) return;

    // Üst uzunluk 100 → 160
    int idx = -1;
    for (int i = 0; i < (int)box.geometricConstraints.size(); i++)
        if (box.geometricConstraints[i].type == GC_LENGTH && box.geometricConstraints[i].shape == s.t) idx = i;
    check(idx >= 0, "Üst uzunluk ölçüsü bulunmalı");
    check(box.removeGeometricConstraintAt(idx), "Ölçü kaldırılabilmeli");
    box.consumeConstraintWarning();
    check(box.addLength(s.t, 160.0f), "Yeni üst uzunluk verilebilmeli");
    box.consumeConstraintWarning();
    check(approx(lineLen(s.t), 160.0, 0.1), "Orijinalin üstü yeni ölçüye gitmeli");
    check(approx(lineLen(s.ct), 160.0, 0.1), "KOPYANIN üstü de yeni ölçüye gitmeli");

    // Bacak uzunluğu → 130 (yüksekliği sürer)
    check(box.addLength(s.l2, 130.0f), "Bacağa uzunluk verilebilmeli");
    box.consumeConstraintWarning();
    check(approx(lineLen(s.l2), 130.0, 0.1), "Orijinalin bacağı yeni ölçüye gitmeli");
    check(approx(lineLen(s.c2), 130.0, 0.1), "KOPYANIN bacağı da yeni ölçüye gitmeli");
    check(approx(s.t->y1 - s.h->y1, s.ct->y1 - s.h->y1, 0.1), "İki profilin YÜKSEKLİĞİ eşit olmalı");
    check(mirroredProfileSymmetryError(s) < 0.05, "Ölçü değişimi sonrası da simetrik");
    checkMirroredCopyIntact(s, "ölçü değişimi");
}

void register_symmetry() {
    RUN(test_point_on_axis_by_symmetry_follows_the_finger);
    RUN(test_pcd_flange_point_on_circle_symmetry);
    RUN(test_quarter_plate_point_on_arc_inclined_symmetry);
    RUN(test_symmetric_closed_profile_holds_all_joints);
    RUN(test_symmetric_profile_survives_save_load);
    RUN(test_symmetric_line_ends_about_y_axis);
    RUN(test_symmetric_line_ends_about_x_axis);
    RUN(test_symmetric_two_points_about_slanted_line_axis);
    RUN(test_symmetric_about_world_axis_is_exact_under_drag);
    RUN(test_symmetric_free_axis_is_itself_a_degree_of_freedom);
    RUN(test_symmetric_dragging_axis_carries_both_points);
    RUN(test_symmetric_invalid_selections_rejected_cleanly);
    RUN(test_symmetric_duplicate_rejected_in_both_orders);
    RUN(test_symmetric_survives_save_load);
    RUN(test_symmetric_removed_when_axis_shape_is_deleted);
    RUN(test_symmetric_rejects_two_grips_of_the_same_arc);
    RUN(test_symmetric_between_two_different_arcs_still_works);
    RUN(test_symmetric_same_line_ends_unaffected_by_arc_ban);
    RUN(test_dimension_change_propagates_across_symmetry);
}
