// test_dimensions_angles.cpp — konu dosyası (tools/split_tests.py ile main.cpp'den çıkarıldı, 2026-11-19; testler AYNEN).
// Yeni test: işlevi buraya ekle + register_dimensions_angles() içine RUN(test_adi); yaz.
#include "test_common.h"


static void test_parallel_equal_length() {
    printf("test_parallel_equal_length\n");
    ShapeBox box;
    auto* a = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* b = box.create_line(0, 50, 30, 90, 2.0f, 1, 1, 1);
    check(box.addParallel(a, b), "addParallel başarılı dönmeli");
    double adx = a->x2-a->x1, ady = a->y2-a->y1, bdx = b->x2-b->x1, bdy = b->y2-b->y1;
    check(approx(adx*bdy - ady*bdx, 0.0, 1.0), "Parallel sonrası çapraz çarpım ~0");

    auto* c = box.create_line(0, 0, 10, 0, 2.0f, 1, 1, 1);
    auto* d = box.create_line(0, 50, 3, 4, 2.0f, 1, 1, 1); // uzunluk 5
    check(box.addEqualLength(c, d), "addEqualLength başarılı dönmeli");
    check(approx(lineLen(c), lineLen(d), 0.1), "EqualLength sonrası uzunluklar eşit");
}

static void test_equal_radius() {
    printf("test_equal_radius\n");
    ShapeBox box;
    auto* r1 = box.create_ring(-50, 0, 10, 2.0f, 32, 1, 1, 1);
    auto* r2 = box.create_ring(50, 0, 30, 2.0f, 32, 1, 1, 1);
    check(box.addEqualRadius(r1, r2), "addEqualRadius (ring,ring) başarılı dönmeli");
    check(approx(r1->radius, r2->radius, 0.1), "EqualRadius sonrası yarıçaplar eşit");

    // Arc/Ring karışık çift de kabul edilmeli (GC_TANGENT ile aynı tip kuralı)
    auto* arc = box.create_arc(200, 200, 210, 200, 200, 210, 2.0f, 1, 1, 1); // r≈10
    auto* ring = box.create_ring(200, -200, 40, 2.0f, 32, 1, 1, 1);
    check(box.addEqualRadius(arc, ring), "addEqualRadius (arc,ring) başarılı dönmeli");
    check(approx(arc->getRadius(), ring->radius, 0.1), "EqualRadius (arc,ring) sonrası yarıçaplar eşit");

    // Reddedilmesi gerekenler: aynı şekil, çizgi, ve zaten kurulu aynı çift
    check(!box.addEqualRadius(r1, r1), "Aynı şekle EqualRadius kurulamamalı");
    auto* line = box.create_line(0, 0, 10, 0, 2.0f, 1, 1, 1);
    check(!box.addEqualRadius(r1, line), "Çizgiyle EqualRadius kurulamamalı");
    check(!box.addEqualRadius(r1, r2), "Aynı çift ikinci kez kurulamamalı (zaten var)");
}

// Bir şekil (Ring) hem Eş Yarıçap hem Eş Merkezli kısıtlarıyla İKİNCİ bir Ring'e
// bağlanırsa: sonuç TAM bir "klon" olmalı (aynı merkez VE aynı yarıçap).
static void test_equal_radius_and_concentric_together_make_circles_identical() {
    printf("test_equal_radius_and_concentric_together_make_circles_identical\n");
    ShapeBox box;
    auto* a = box.create_ring(0, 0, 10, 2.0f, 32, 1, 1, 1);
    auto* b = box.create_ring(150, -60, 40, 2.0f, 32, 1, 1, 1);
    check(box.addEqualRadius(a, b), "Eş yarıçap kurulmalı");
    check(box.addConcentric(a, b), "Eş merkezli de kurulmalı");

    check(approx(a->x, b->x, 0.5) && approx(a->y, b->y, 0.5), "Merkezler çakışmalı");
    check(approx(a->radius, b->radius, 0.5), "Yarıçaplar eşit olmalı");
}

// clear()'ın geometricConstraints'i unutması hatasının regresyon testi.
// Undo sonrası enforceConstraints çağrısı sarkan pointer'a çökmemeli.
static void test_undo_does_not_crash_or_dangle() {
    printf("test_undo_does_not_crash_or_dangle (clear() bellek hatası regresyonu)\n");
    ShapeBox box;
    box.pushState(); // taban durum
    auto* l1 = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* ring = box.create_ring(50, 30, 10, 2.0f, 32, 1, 1, 1);
    box.addTangent(l1, ring);   // pushState çağırır
    box.addHorizontal(l1);      // geometricConstraints'e ikinci girdi

    box.undo(); // l1/ring'i (ve eski geometricConstraints girdilerini) yaratan state'e geri dön
    box.undo(); // taban duruma (hiç şekil yok) geri dön

    // Şimdi yeniden şekil/kısıtlama oluştur — eğer eski (silinmiş) pointer'lar
    // geometricConstraints'te sarkıp kaldıysa, buradaki enforceConstraints
    // çağrısı bir segfault'a çarpardı.
    auto* l2 = box.create_line(0, 0, 100, 20, 2.0f, 1, 1, 1);
    bool ok = box.addHorizontal(l2);
    check(ok, "Undo sonrası yeni kısıtlama eklemek çökmemeli/başarılı olmalı");
    check(approx(l2->y1, l2->y2), "Undo sonrası yeni H kısıtlaması doğru çalışmalı");
    printf("  (segfault olmadan buraya ulaşıldıysa clear() düzeltmesi geçerli)\n");
}

// ─────────────────────────────────────────────────────────────────────────
// Boyutsal Kısıtlamalar (Uzunluk / Yarıçap / Mesafe)

static void test_length_constraint() {
    printf("test_length_constraint\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 40, 0, 2.0f, 1, 1, 1);
    check(box.addLength(l, 150.0f), "addLength başarılı dönmeli");
    check(approx(lineLen(l), 150.0, 0.1), "Uzunluk hedef değere ayarlanmalı");
}

static void test_length_update_in_place() {
    printf("test_length_update_in_place (yeniden dokununca değer güncellenmeli)\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 40, 0, 2.0f, 1, 1, 1);
    box.addLength(l, 150.0f);
    check(box.addLength(l, 80.0f), "Aynı çizgiye ikinci addLength başarılı dönmeli (reddetmemeli)");
    check(approx(lineLen(l), 80.0, 0.1), "Uzunluk YENİ değere güncellenmeli");
    int count = 0;
    for (const auto& gc : box.geometricConstraints)
        if (gc.shape == l && gc.type == GC_LENGTH) count++;
    check(count == 1, "Aynı çizgi için sadece TEK bir GC_LENGTH kaydı olmalı (birikmemeli)");
}

static void test_radius_constraint() {
    printf("test_radius_constraint (Arc ve Ring)\n");
    ShapeBox box;
    auto* ring = box.create_ring(0, 0, 10, 2.0f, 32, 1, 1, 1);
    check(box.addRadius(ring, 25.0f), "Ring için addRadius başarılı dönmeli");
    check(approx(ring->radius, 25.0, 0.1), "Ring yarıçapı hedef değere ayarlanmalı");

    auto* arc = box.create_arc(0, 0, 10, 0, 0, 10, 2.0f, 1, 1, 1);
    check(box.addRadius(arc, 33.0f), "Arc için addRadius başarılı dönmeli");
    check(approx(arc->getRadius(), 33.0, 0.1), "Arc yarıçapı hedef değere ayarlanmalı");
}

static void test_distance_point_point() {
    printf("test_distance_point_point (H/V/Direct)\n");
    ShapeBox box;
    auto* p1 = box.create_point(0, 0, 1, 1, 1, 5);
    auto* p2 = box.create_point(10, 10, 1, 1, 1, 5);
    check(box.addDistance(p1, BODY_POINT, p2, BODY_POINT, GC_DISTANCE_H, 40.0f),
          "Yatay mesafe eklenmeli");
    check(approx(std::fabs(p1->x - p2->x), 40.0, 0.1), "Yatay mesafe (Δx) hedefe ayarlanmalı");

    auto* p3 = box.create_point(0, 0, 1, 1, 1, 5);
    auto* p4 = box.create_point(10, 10, 1, 1, 1, 5);
    check(box.addDistance(p3, BODY_POINT, p4, BODY_POINT, GC_DISTANCE_V, 25.0f),
          "Dikey mesafe eklenmeli");
    check(approx(std::fabs(p3->y - p4->y), 25.0, 0.1), "Dikey mesafe (Δy) hedefe ayarlanmalı");

    auto* p5 = box.create_point(0, 0, 1, 1, 1, 5);
    auto* p6 = box.create_point(10, 10, 1, 1, 1, 5);
    check(box.addDistance(p5, BODY_POINT, p6, BODY_POINT, GC_DISTANCE_DIRECT, 60.0f),
          "Düz mesafe eklenmeli");
    double dx = p5->x - p6->x, dy = p5->y - p6->y;
    check(approx(std::sqrt(dx*dx+dy*dy), 60.0, 0.1), "Düz (öklid) mesafe hedefe ayarlanmalı");
}

// shapeB==nullptr sentinel'i: orijine mesafe (H/V/Direct). addDistance/evalResiduals/
// render tarafında shapeB null olduğunda hedef (0,0) olarak ele alınmalı.
static void test_distance_to_origin() {
    printf("test_distance_to_origin (H/V/Direct)\n");
    ShapeBox box;
    auto* p1 = box.create_point(30, 40, 1, 1, 1, 5); // 3-4-5 üçgeni, düz mesafe=50
    check(box.addDistance(p1, BODY_POINT, nullptr, NONE, GC_DISTANCE_DIRECT, 100.0f),
          "Orijine düz mesafe eklenmeli");
    double dist = std::sqrt((double)p1->x * p1->x + (double)p1->y * p1->y);
    check(approx(dist, 100.0, 0.5), "Nokta orijinden 100 birim uzağa yerleşmeli");

    auto* p2 = box.create_point(30, 40, 1, 1, 1, 5);
    check(box.addDistance(p2, BODY_POINT, nullptr, NONE, GC_DISTANCE_H, 70.0f),
          "Orijine yatay mesafe eklenmeli");
    check(approx(std::fabs(p2->x), 70.0, 0.5), "Nokta orijinden yatayda 70 birim uzağa yerleşmeli");

    auto* p3 = box.create_point(30, 40, 1, 1, 1, 5);
    check(box.addDistance(p3, BODY_POINT, nullptr, NONE, GC_DISTANCE_V, 55.0f),
          "Orijine dikey mesafe eklenmeli");
    check(approx(std::fabs(p3->y), 55.0, 0.5), "Nokta orijinden dikeyde 55 birim uzağa yerleşmeli");
}

// Farklı şekil TÜRLERİ arasında grip-grip mesafe — readGripXY'nin karışık
// tiplerde (Line ucu ↔ Arc merkezi) doğru çalıştığını kanıtlar.
static void test_distance_mixed_grip_types() {
    printf("test_distance_mixed_grip_types (Line ucu <-> Arc merkezi)\n");
    ShapeBox box;
    auto* line = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* arc = box.create_arc(200, 200, 210, 200, 200, 210, 2.0f, 1, 1, 1);
    check(box.addDistance(line, END_POINT, arc, CENTER_POINT_ARC, GC_DISTANCE_DIRECT, 75.0f),
          "Line ucu <-> Arc merkezi mesafesi eklenmeli");
    double dx = line->x2 - arc->getCenterX(), dy = line->y2 - arc->getCenterY();
    check(approx(std::sqrt(dx*dx+dy*dy), 75.0, 0.2), "Karışık grip tipleri arası mesafe doğru çözülmeli");
}

static void test_distance_point_to_line_perpendicular() {
    printf("test_distance_point_to_line_perpendicular\n");
    ShapeBox box;
    auto* line = box.create_line(-200, 0, 200, 0, 2.0f, 1, 1, 1);
    auto* point = box.create_point(0, 50, 1, 1, 1, 5);
    check(box.addDistance(point, BODY_POINT, line, NONE, GC_DISTANCE_DIRECT, 30.0f),
          "Noktadan çizgiye dik mesafe eklenmeli");
    check(approx(perpDist(point->x, point->y, line), 30.0, 0.2), "Dik mesafe hedef değere ayarlanmalı");
}

// Çelişki: çizginin HER İKİ ucu da tam sabit (farklı Sabit Nokta hedeflerine
// kilitli) iken, o mesafeden FARKLI bir Uzunluk isteği reddedilmeli, geometri
// değişmeden kalmalı.
// NOT (2026-08-28): kurulum eskiden "iki ucu da ORİJİNE çakışık" idi; ama bu, çizgiyi
// sıfır boya çökertmek demek ve çözücünün çökme bariyeri (kCollapseFloorAbs = 2.0)
// bunu ZATEN imkânsız kılıyor. addCoincidentToAxis o zamanlar çözücünün dönüşünü yok
// saydığı için istek SESSİZCE kabul ediliyor, çizgi ~5 birime çöküyordu; artık doğru
// biçimde reddediliyor (bkz. test_coincident_conflict_rejected_and_rolled_back).
// Testin ASIL amacı (çelişkili Uzunluk reddi) korunacak şekilde kurulum değiştirildi.
static void test_length_conflict_rejected() {
    printf("test_length_conflict_rejected (çelişki reddi)\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    check(box.addFixedPoint(l, START_POINT,   0.0f, 0.0f), "Başlangıç ucu sabitlenmeli");
    check(box.addFixedPoint(l, END_POINT,   100.0f, 0.0f), "Bitiş ucu da sabitlenmeli");
    float beforeX1 = l->x1, beforeY1 = l->y1, beforeX2 = l->x2, beforeY2 = l->y2;
    bool ok = box.addLength(l, 500.0f);
    check(!ok, "İki ucu da tam sabitken farklı bir uzunluk isteği reddedilmeli");
    check(approx(l->x1, beforeX1) && approx(l->y1, beforeY1) &&
          approx(l->x2, beforeX2) && approx(l->y2, beforeY2),
          "Reddedilen istek geometriye DOKUNMAMALI");
}

static void test_save_load_roundtrip_dimensions() {
    printf("test_save_load_roundtrip_dimensions\n");
    ShapeBox box;
    auto* line = box.create_line(-200, 0, 200, 0, 2.0f, 1, 1, 1);
    auto* ring = box.create_ring(0, 100, 10, 2.0f, 32, 1, 1, 1);
    auto* point = box.create_point(0, 50, 1, 1, 1, 5);
    box.addLength(line, 250.0f);
    box.addRadius(ring, 15.0f);
    box.addDistance(point, BODY_POINT, line, NONE, GC_DISTANCE_DIRECT, 30.0f);

    std::string json1 = box.save();
    ShapeBox box2;
    check(box2.load(json1), "load() başarılı dönmeli");
    check(box2.geometricConstraints.size() == box.geometricConstraints.size(),
          "geometricConstraints sayısı round-trip'te korunmalı");

    bool foundLength = false, foundRadius = false, foundDistance = false;
    for (const auto& gc : box2.geometricConstraints) {
        if (gc.type == GC_LENGTH && approx(gc.value, 250.0, 0.01)) foundLength = true;
        if (gc.type == GC_RADIUS && approx(gc.value, 15.0, 0.01)) foundRadius = true;
        if (gc.type == GC_DISTANCE_DIRECT && gc.gripB == NONE && approx(gc.value, 30.0, 0.01)) foundDistance = true;
    }
    check(foundLength, "Yüklenen GC_LENGTH değeri korunmalı");
    check(foundRadius, "Yüklenen GC_RADIUS değeri korunmalı");
    check(foundDistance, "Yüklenen GC_DISTANCE_DIRECT (noktadan-çizgiye, gripB=NONE) değeri korunmalı");

    std::string json2 = box2.save();
    check(json1 == json2, "save(load(save())) == save() (tam idempotent round-trip)");
}

static void test_undo_after_dimension_add() {
    printf("test_undo_after_dimension_add\n");
    ShapeBox box;
    box.pushState();
    auto* l = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    box.addLength(l, 200.0f);
    box.pushState(); // gerçek uygulamada GLESRenderer::render() bunu addLength başarılı olunca çağırır

    box.undo(); // addLength öncesine dön
    box.undo(); // taban duruma dön

    auto* l2 = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    bool ok = box.addLength(l2, 77.0f);
    check(ok, "Undo sonrası yeni bir Uzunluk kısıtlaması eklemek çökmemeli/başarılı olmalı");
    check(approx(lineLen(l2), 77.0, 0.1), "Undo sonrası yeni Uzunluk kısıtlaması doğru çalışmalı");
}

static void test_length_constraint_survives_endpoint_drag() {
    printf("test_length_constraint_survives_endpoint_drag\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    box.addLength(l, 100.0f);
    // Ucu uzağa sürükle — diğer uç serbest olduğundan çözücü uzunluğu korumalı
    l->updateFromGrip(END_POINT, 500, 500, 0, 0);
    box.enforceConstraints(l, END_POINT);
    check(approx(lineLen(l), 100.0, 1.0),
          "Uç sürüklenince Uzunluk kısıtlaması korunmalı (diğer uç telafi eder)");
}

static void test_is_radius_locked() {
    printf("test_is_radius_locked\n");
    ShapeBox box;
    auto* ring = box.create_ring(0, 0, 10, 2.0f, 32, 1, 1, 1);
    check(!box.isRadiusLocked(ring), "GC_RADIUS eklenmeden önce kilitli olmamalı");
    box.addRadius(ring, 25.0f);
    check(box.isRadiusLocked(ring), "GC_RADIUS eklendikten sonra kilitli olmalı (GLESRenderer bununla gövde/uç sürüklemesini engeller)");
}

// KULLANICI SENARYOSU: dikey eksende çakışık iki nokta arasına 100 birimlik mesafe
// verilmiş. Birini sürükleyince diğeri (eksende kalarak) 100 birim uzakta olacak
// şekilde peşinden gelmeli — TAMAMEN KİLİTLENMEMELİ (mesafenin diğer ucu SERBEST
// bir nokta olduğundan çözücü onu telafi edebilir).
static void test_two_axis_pinned_points_maintain_distance_when_dragged() {
    printf("test_two_axis_pinned_points_maintain_distance_when_dragged\n");
    ShapeBox box;
    auto* p1 = box.create_point(0, 20, 1, 1, 1, 5);
    auto* p2 = box.create_point(0, 120, 1, 1, 1, 5);
    box.addCoincidentToAxis(CMC_AXIS_Y, p1, BODY_POINT);
    box.addCoincidentToAxis(CMC_AXIS_Y, p2, BODY_POINT);
    check(box.addDistance(p1, BODY_POINT, p2, BODY_POINT, GC_DISTANCE_DIRECT, 100.0f),
          "İki eksene-pinli nokta arasına mesafe eklenmeli");

    bool ok = simulateGripDrag(box, p1, BODY_POINT, 0.0f, 200.0f);
    check(ok, "İki eksene-pinli nokta arasında mesafe varken sürükleme REDDEDİLMEMELİ (diğer nokta serbestçe telafi eder)");
    check(approx(p1->x, 0.0, 0.05) && approx(p1->y, 200.0, 0.5), "p1 sürüklenen hedefe gitmeli");
    check(approx(p2->x, 0.0, 0.05), "p2 eksende (x=0) kalmalı");
    check(approx(std::fabs(p2->y - p1->y), 100.0, 0.5), "p1-p2 arası 100 birimlik mesafe korunmalı");
}

// KONTRAST SENARYO: eksene pinli bir noktanın mesafesi TAM SABİT bir referansa
// (orijine pinli başka bir nokta) verilmişse artık gerçekten kilitlenir — çünkü
// mesafenin diğer ucu da sabit, telafi edecek hiçbir serbest kanal kalmaz.
static void test_axis_pin_plus_distance_to_fixed_point_reverts() {
    printf("test_axis_pin_plus_distance_to_fixed_point_reverts\n");
    ShapeBox box;
    auto* p1 = box.create_point(0, 20, 1, 1, 1, 5);
    auto* originPt = box.create_point(0, 0, 1, 1, 1, 5);
    box.addCoincidentToAxis(CMC_AXIS_Y, p1, BODY_POINT);
    box.addCoincidentToAxis(CMC_ORIGIN, originPt, BODY_POINT); // gerçekten tam sabit
    check(box.addDistance(p1, BODY_POINT, originPt, BODY_POINT, GC_DISTANCE_DIRECT, 20.0f),
          "Eksene pinli noktadan tam-sabit bir noktaya mesafe eklenmeli");

    bool ok = simulateGripDrag(box, p1, BODY_POINT, 0.0f, 200.0f);
    // SÖZLEŞME (2026-09-04): nokta TAM KISITLI olduğu için sürükleme kare HİÇ ÇÖZÜLMEDEN
    // reddedilir (enforceConstraintsStrict'in ilk kapısı) ve çağıran taraf jesti geri
    // alır — sapma TAM SIFIR olur. Eskiden bu kapı burada AÇILMIYORDU çünkü
    // `isFullyConstrained` yalnızca pushState/undo/redo'da tazeleniyordu ve test
    // pushState çağırmıyordu; ölçü eklendikten sonra bayraklar artık
    // `ConstraintSolver::settleAfterDimensionChange` ile de tazeleniyor (uygulamada
    // pushState zaten hemen ardından geliyordu — yani test o zaman da GERÇEK uygulama
    // davranışını değil, bayat bayrağı ölçüyordu).
    check(!ok, "Tam kısıtlı nokta sürüklenememeli (kare reddedilir, çağıran geri alır)");
    check(approx(p1->y, 20.0, 0.5), "Nokta parmağı TAKİP ETMEMELİ, kısıtlı konumunda kalmalı");
    check(approx(p1->x, 0.0, 0.05), "Eksen pin'i korunmalı");
}

// A'dan B'ye SIGNED (yönlü, saat yönünün tersine pozitif) açı, derece cinsinden,
// [0,360) aralığında — atan2 tabanlı, evalResiduals'taki GC_ANGLE residual'ının
// referans/hedef rolüyle BİREBİR AYNI kuralı test eder (KASITLI OLARAK aynı formül
// ailesi, ama testin kendi bağımsız hesaplaması — çözücünün Jacobian'ından değil).
// 45°/90° gibi kendi-üstüne-simetrik olmayan değerlerle kullanılmalı (90°+180°=270°
// gibi "kazara doğru çıkan" durumları örtmemek için) — bkz. test_angle_line_line notu.
static double signedAngleDeg(double refX, double refY, double rotX, double rotY) {
    double cross = refX*rotY - refY*rotX;
    double dot   = refX*rotX + refY*rotY;
    double deg = std::atan2(cross, dot) * 180.0 / M_PI;
    if (deg < 0) deg += 360.0;
    return deg;
}

// NOT (2026-08-23'te GÜNCELLENDİ): eskiden bu test "45° istenince SONUÇ HER ZAMAN
// TAM 45° (yönlü) olmalı" diye doğruluyordu. Kullanıcı bunu KASITLI OLARAK
// DEĞİŞTİRDİ: artık `value` VE `360-value` (iki çizgi arasındaki açı yönsüz
// olduğundan GEOMETRİK OLARAK AYNI şey) arasından HANGİSİ daha az harekete mal
// oluyorsa o seçilip KALICI olarak saklanıyor (bkz. AngleConstraint::
// pickLeastMotionValue) — çizgilerin HANGİ SIRAYLA seçildiğine göre büyük,
// beklenmedik bir sıçrama olmasın diye (2026-08-23, ayrı bir kullanıcı bildirimi:
// bir köşeyi pahladıktan sonra açı "doğru yere verilmiyordu"). ASIL KORUNMASI
// GEREKEN garanti DEĞİŞMEDİ: çözücü HİÇBİR ZAMAN yanlış dala (hedef+180,
// buradaki örnekte 225°) yakınsamamalı — sonuç ARTIK 45 YA DA 315 olabilir
// (ikisi de "aynı açı"nın geçerli temsilleri) ama ASLA 225 (gerçek bir
// yakınsama hatasının imzası) OLAMAZ.
static void test_angle_line_line() {
    printf("test_angle_line_line\n");
    ShapeBox box;
    auto* a = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);     // yatay, 0°
    // b, hedefin (45°) YANLIŞ dalına (45+180=225°) kasıtlı olarak DAHA YAKIN başlıyor
    // (~197°) — eski (kaldırılan) tek-residual formülünün anchor-bias'la 225'e
    // yakınsayacağı, kullanıcının bildirdiği hatayı birebir üretecek bir başlangıç.
    auto* b = box.create_line(0, 0, -100, -30, 2.0f, 1, 1, 1);
    check(box.addAngle(a, b, CMC_GRIP, 45.0f), "addAngle (Line-Line) başarılı dönmeli");
    double adx = a->x2-a->x1, ady = a->y2-a->y1, bdx = b->x2-b->x1, bdy = b->y2-b->y1;
    double achieved = signedAngleDeg(adx,ady,bdx,bdy);
    check(approx(achieved, 45.0, 1.0) || approx(achieved, 315.0, 1.0),
          "Sonuç 45° YA DA 315° (least-motion eşdeğeri) olmalı — 225° (yanlış dala yakınsama) ASLA");
    double storedValue = box.geometricConstraints.back().value;
    check(approx(achieved, storedValue, 1.0),
          "Gerçekleşen açı, KALICI olarak saklanan gc.value ile TAM eşleşmeli (tutarlılık)");
}

// KULLANICI SENARYOSU (2. tur bildirimi): "Açı verdiğim an çizgilerden biri yön
// değiştiriyor. Aslında açıyı doğru gösteriyor ama gösterdiği yerde çizgi yok, çizgi
// ters yönde." Kök neden: yön (CCW/mod-360) düzeltmesi SADECE (bx2-bx1) vektörünü
// hedefe kilitliyordu — B'nin HER İKİ ucu da "serbest" sayıldığından, çözücü segmentin
// DOĞRU yöne sahip ama A ile PAYLAŞTIĞI köşeden TAMAMEN KOPMUŞ bir konumuna kayabiliyordu
// (yön matematiksel doğru, pozisyon yanlış — kullanıcının "çizgi ters yönde" algısı buydu).
// Bu test, iki çizginin GERÇEKTEN ortak bir köşeyi paylaştığı (L şekli) — kullanıcının
// "iki çizgi arasındaki açı" derken muhtemelen kastettiği — gerçekçi senaryoyu kilitliyor.
static void test_angle_preserves_shared_vertex() {
    printf("test_angle_preserves_shared_vertex (paylaşılan köşe korunmalı)\n");
    ShapeBox box;
    auto* a = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1); // A: (0,0)->(100,0)
    auto* b = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1); // B: (0,0)->(0,100), (0,0)'da ORTAK köşe
    check(box.addAngle(a, b, CMC_GRIP, 45.0f), "addAngle (Line-Line, ortak köşeli) başarılı dönmeli");
    check(approx(b->x1, 0.0, 0.05) && approx(b->y1, 0.0, 0.05),
          "B'nin A ile PAYLAŞTIĞI köşe ((0,0)) YERİNDE KALMALI — çizgi kopup uzağa kaymamalı");
    double adx = a->x2-a->x1, ady = a->y2-a->y1, bdx = b->x2-b->x1, bdy = b->y2-b->y1;
    check(approx(signedAngleDeg(adx,ady,bdx,bdy), 45.0, 1.0), "Ortak köşe korunurken açı da hâlâ 45° olmalı");
    check(approx(std::sqrt(bdx*bdx+bdy*bdy), 100.0, 1.0), "B'nin kendi uzunluğu (100) korunmalı (sadece döner)");

    // Ters depolama sırası: bu kez B'nin BİTİŞ noktası (x2,y2) A ile ortak köşeyi
    // paylaşıyor (başlangıç DEĞİL) — menteşe tespiti depolama sırasından BAĞIMSIZ olmalı.
    ShapeBox box2;
    auto* a2 = box2.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* b2 = box2.create_line(0, 100, 0, 0, 2.0f, 1, 1, 1); // b2'nin x2,y2=(0,0) ortak köşe
    check(box2.addAngle(a2, b2, CMC_GRIP, 45.0f), "addAngle (ters depolama sırası) başarılı dönmeli");
    check(approx(b2->x2, 0.0, 0.05) && approx(b2->y2, 0.0, 0.05),
          "Menteşe tespiti depolama sırasından bağımsız olmalı — b2'nin ORTAK ucu (x2,y2) yerinde kalmalı");
}

// KULLANICI SENARYOSU (2026-08-22): iki çizgi bir uçtan çakışık, birine Yatay verilmiş,
// sonra aralarına açı verilmek istenmiş — "başka kısıtlarla çelişiyor" diye reddedilmiş.
// Kök neden: addAngle her zaman İLK seçileni (a) tamamen dondurur, İKİNCİ seçileni (b)
// döndürmeye çalışırdı. Kullanıcı Yatay-kilitli çizgiyi İKİNCİ (b) seçtiğinde, formül b'yi
// döndürmeye çalışıyor ama b zaten Yatay'a kilitli — sahte bir çelişki. Doğru davranış:
// GERÇEKTEN sabit olan (Yatay/Dikey kilitli) taraf donmalı, dokunma SIRASINDAN bağımsız.
static void test_angle_with_hv_locked_line_order_independent() {
    printf("test_angle_with_hv_locked_line_order_independent (kullanıcı hatası: H kilitli çizgi 2. seçilirse reddediliyordu)\n");

    // Referans: Yatay-kilitli çizgi İLK (a) seçilirse zaten çalışıyordu.
    {
        ShapeBox box;
        auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
        auto* free_l = box.create_line(100, 0, 140, 60, 2.0f, 1, 1, 1);
        box.addCoincident(h, END_POINT, free_l, START_POINT);
        check(box.addHorizontal(h), "addHorizontal başarılı dönmeli");
        check(box.addAngle(h, free_l, CMC_GRIP, 45.0f),
              "H kilitli çizgi İLK seçilince açı başarılı olmalı (referans davranış)");
        check(approx(h->y1, h->y2, 0.05), "Yatay çizgi hâlâ yatay kalmalı");
    }

    // Bildirilen hata: Yatay-kilitli çizgi İKİNCİ (b) seçilirse ÖNCEDEN sahte çelişkiyle
    // reddediliyordu — artık başarılı olmalı ve GEOMETRİ TUTARLI (uzunluklar korunur,
    // yatay çizgi kıpırdamaz) olmalı. NOT (2026-08-23'te GÜNCELLENDİ): kullanıcı "en az
    // hareket" semantiğini seçtikten SONRA bu senaryonun da AYNI kurala tabi olması
    // gerektiği ayrıca bulundu (H/V kilidi value-flip'i ENGELLEMEMELİ — yalnızca HANGİ
    // tarafın sabit kalacağını belirler, dönüş MİKTARINI değil). Burada free_l'nin
    // BAŞLANGIÇ yönü (~56°) 45°'ye 315°'den DAHA YAKIN olduğundan artık 45 DEĞİL,
    // KALICI OLARAK 315 saklanıp free_l küçük bir dönüşle 45°'ye (h'den ~45° CCW)
    // ulaşıyor — eskiden (value her zaman aynen 45 kalırdı) free_l ~101° sıçrardı.
    {
        ShapeBox box;
        auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
        auto* free_l = box.create_line(100, 0, 140, 60, 2.0f, 1, 1, 1);
        box.addCoincident(h, END_POINT, free_l, START_POINT);
        check(box.addHorizontal(h), "addHorizontal başarılı dönmeli");
        double freeLen0 = std::sqrt(std::pow(free_l->x2-free_l->x1,2) + std::pow(free_l->y2-free_l->y1,2));
        double freeAng0 = std::atan2(free_l->y2-free_l->y1, free_l->x2-free_l->x1) * 180.0 / M_PI;

        check(box.addAngle(free_l, h, CMC_GRIP, 45.0f),
              "H kilitli çizgi SONRA (b) seçilse de açı başarılı olmalı — sahte çelişki YOK");
        check(approx(h->x1, 0.0, 0.05) && approx(h->y1, 0.0, 0.05) &&
              approx(h->x2, 100.0, 0.05) && approx(h->y2, 0.0, 0.05),
              "Gerçekten sabit olan Yatay-kilitli çizgi HİÇ KIPIRDAMAMALI");
        check(approx(free_l->x1, 100.0, 0.05) && approx(free_l->y1, 0.0, 0.05),
              "Serbest çizginin paylaşılan ucu ortak köşede kalmalı");
        double freeLen1 = std::sqrt(std::pow(free_l->x2-free_l->x1,2) + std::pow(free_l->y2-free_l->y1,2));
        check(approx(freeLen1, freeLen0, 0.5), "Serbest çizginin uzunluğu korunmalı (rijit döner, çökmemeli)");
        // h ile free_l'nin PAYLAŞTIĞI köşe h'nin x2'sinde (END) — "görünen" açıyı ölçmek
        // için h'nin KENDİ ham (x2-x1) yönü DEĞİL, köşeden UZAĞA bakan yön (x1-x2)
        // kullanılmalı (2026-08-25: GC_ANGLE'ın referans-çizgi yön düzeltmesi — bkz.
        // ConstraintResiduals.cpp'deki refPivotIsStart — bu testin ÖNCEKİ ham-yön
        // ölçümü, düzeltmeden ÖNCEKİ hatalı davranışı doğruluyordu, artık gerçek/görünen
        // açıyı ölçüyor).
        double hdx = h->x1-h->x2, hdy = h->y1-h->y2, fdx = free_l->x2-free_l->x1, fdy = free_l->y2-free_l->y1;
        double achieved = signedAngleDeg(fdx,fdy,hdx,hdy);
        check(approx(achieved, 45.0, 1.0) || approx(achieved, 315.0, 1.0),
              "Aradaki açı 45° YA DA 315° (least-motion eşdeğeri) olmalı");
        double storedValue = -1.0;
        for (const auto& gc : box.geometricConstraints) if (gc.type == GC_ANGLE) storedValue = gc.value;
        check(approx(achieved, storedValue, 1.0), "Kayıtlı değer GERÇEKLEŞEN açıyla TAM eşleşmeli");
        double freeAng1 = std::atan2(fdy, fdx) * 180.0 / M_PI;
        double swing = std::fabs(std::remainder(freeAng1 - freeAng0, 360.0));
        check(swing < 90.0, "En az hareket semantiğinde serbest çizgi BÜYÜK (>90°) bir sıçrama yapmamalı");
    }

    // İki taraf da H/V kilitliyken UYUMLU (90°) bir açı hâlâ başarılı olmalı.
    {
        ShapeBox box;
        auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
        auto* v = box.create_line(100, 0, 100, 80, 2.0f, 1, 1, 1);
        box.addCoincident(h, END_POINT, v, START_POINT);
        check(box.addHorizontal(h), "addHorizontal başarılı dönmeli");
        check(box.addVertical(v), "addVertical başarılı dönmeli");
        check(box.addAngle(h, v, CMC_GRIP, 90.0f),
              "İki taraf da kilitliyken UYUMLU açı (90°) yine de başarılı olmalı");
    }

    // İki taraf da H/V kilitliyken UYUMSUZ (45°) bir açı GERÇEKTEN reddedilmeli
    // (bu artık sahte değil, gerçek bir çelişki — ikisi de kıpırdayamaz).
    {
        ShapeBox box;
        auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
        auto* v = box.create_line(100, 0, 100, 80, 2.0f, 1, 1, 1);
        box.addCoincident(h, END_POINT, v, START_POINT);
        check(box.addHorizontal(h), "addHorizontal başarılı dönmeli");
        check(box.addVertical(v), "addVertical başarılı dönmeli");
        check(!box.addAngle(h, v, CMC_GRIP, 45.0f),
              "İki taraf da kilitliyken UYUMSUZ açı (45°) GERÇEKTEN reddedilmeli");
    }
}

// KULLANICI SENARYOSU (2026-08-22, ikinci bildirim): iki çizgi bir uçtan çakışık, birine
// Yatay + aralarına 45° açı verilmiş (yukarıdaki test), sonra kullanıcı o ÇAKIŞIK NOKTAYI
// orijine de çakıştırmak istedi — "şekil bütünlüğü bozuldu" (çizgiler birbirinden koptu,
// saçma konumlara fırladı). Kök neden: GC_ANGLE'ın "menteşe" (pivot) residual'ı pivotu
// KENDİ çözüm-öncesi konumuna (liveChannel) kilitliyordu — bu, pivotu ORİJİNE taşımak
// isteyen YENİ eksen-pini residual'ıyla DOĞRUDAN çelişiyordu (ölçülen residual normu ~116,
// eşiğin (1.0) çok üzerinde — çözücü YAKINSAMIYORDU, ama addCoincidentToAxis normu hiç
// KONTROL ETMEDEN commit ediyordu, bu yüzden bariz-bozuk geometri sessizce kalıcı oluyordu).
static void test_angle_pivot_yields_to_independent_axis_pin() {
    printf("test_angle_pivot_yields_to_independent_axis_pin (kullanıcı hatası: çakışık nokta orijine pinlenince şekil dağılıyordu)\n");
    ShapeBox box;
    auto* h = box.create_line(50, 0, 150, 0, 2.0f, 1, 1, 1);
    auto* free_l = box.create_line(150, 0, 190, 60, 2.0f, 1, 1, 1);
    box.addCoincident(h, END_POINT, free_l, START_POINT);
    check(box.addHorizontal(h), "addHorizontal başarılı dönmeli");
    check(box.addAngle(h, free_l, CMC_GRIP, 45.0f), "addAngle başarılı dönmeli");

    box.addCoincidentToAxis(CMC_ORIGIN, h, END_POINT);

    // Asıl regresyon: paylaşılan uç GERÇEKTEN orijine gitmeli VE iki çizgi HÂLÂ aynı
    // noktada buluşmalı (kopmamalı) — önceden ikisi de YANLIŞ, birbirinden FARKLI
    // konumlara savruluyordu.
    check(approx(h->x2, 0.0, 0.5) && approx(h->y2, 0.0, 0.5),
          "Paylaşılan uç gerçekten orijine gitmeli");
    check(approx(h->x2, free_l->x1, 0.5) && approx(h->y2, free_l->y1, 0.5),
          "İki çizgi HÂLÂ aynı noktada buluşmalı (kopmamalı)");
    check(approx(h->y1, h->y2, 0.5), "Yatay kısıtı hâlâ sağlanmalı");

    // Uzunluğu Uzunluk kısıtıyla kilitlenmiş bir çizgi ise (kullanıcı isterse rijit
    // davranış da elde edebilir) pivotu tam orijine oturur VE uzunluğunu da korur.
    ShapeBox box2;
    auto* h2 = box2.create_line(50, 0, 150, 0, 2.0f, 1, 1, 1);
    auto* free_l2 = box2.create_line(150, 0, 190, 60, 2.0f, 1, 1, 1);
    box2.addCoincident(h2, END_POINT, free_l2, START_POINT);
    check(box2.addHorizontal(h2), "addHorizontal başarılı dönmeli (box2)");
    check(box2.addLength(h2, 100.0f), "addLength başarılı dönmeli (box2)");
    check(box2.addAngle(h2, free_l2, CMC_GRIP, 45.0f), "addAngle başarılı dönmeli (box2)");
    box2.addCoincidentToAxis(CMC_ORIGIN, h2, END_POINT);
    check(approx(h2->x2, 0.0, 0.1) && approx(h2->y2, 0.0, 0.1), "Uzunluk kilitli çizgide pivot TAM orijine oturmalı");
    double h2len = std::sqrt(std::pow(h2->x2-h2->x1,2) + std::pow(h2->y2-h2->y1,2));
    check(approx(h2len, 100.0, 0.5), "Uzunluk kilitli çizgide uzunluk korunmalı");
}

// Aynı kök nedenin İKİNCİ tetikleyicisi: kullanıcı "taşırken sorun oluyordu, zor
// taşınıyordu" dedi. Bu, paylaşılan/çakışık ucu DOĞRUDAN sürüklemekti — o uç aynı anda
// hem çakışıklık grubunun hem GC_ANGLE'ın "menteşe"sinin bir parçası. Düzeltmeden önce:
// sürüklenen şeklin (h) ucu sabitlenirken, açının pivot-dondurma residual'ı free_l'nin
// AYNI (paylaşılan) ucunu ESKİ konumunda tutmaya çalışıyordu — coincident residual'la
// çelişip sürükleme neredeyse hiç etki ETMİYORDU (uç birkaç yüzde bindelik kayıyordu).
static void test_angle_drag_shared_joint_not_stuck() {
    printf("test_angle_drag_shared_joint_not_stuck (kullanıcı hatası: paylaşılan uç sürüklerken 'zor taşınıyordu')\n");
    ShapeBox box;
    auto* h = box.create_line(50, 0, 150, 0, 2.0f, 1, 1, 1);
    auto* free_l = box.create_line(150, 0, 190, 60, 2.0f, 1, 1, 1);
    box.addCoincident(h, END_POINT, free_l, START_POINT);
    check(box.addHorizontal(h), "addHorizontal başarılı dönmeli");
    check(box.addAngle(h, free_l, CMC_GRIP, 45.0f), "addAngle başarılı dönmeli");
    double freeLen0 = std::sqrt(std::pow(free_l->x2-free_l->x1,2) + std::pow(free_l->y2-free_l->y1,2));

    // Paylaşılan ucu (h'nin END_POINT'i) yatay doğrultuda uzağa sürükle.
    h->updateFromGrip(END_POINT, 300, 0, 0, 0);
    bool ok = box.enforceConstraintsStrict(h, END_POINT);
    check(ok, "Sürükleme kabul edilmeli (çelişki YOK)");
    check(approx(h->x2, 300.0, 2.0), "Paylaşılan uç GERÇEKTEN sürüklenen konuma gitmeli (eski konumunda 'sıkışıp kalmamalı')");
    check(approx(h->x2, free_l->x1, 0.5) && approx(h->y2, free_l->y1, 0.5),
          "İki çizgi hâlâ aynı noktada buluşmalı (kopmamalı)");
    double freeLen1 = std::sqrt(std::pow(free_l->x2-free_l->x1,2) + std::pow(free_l->y2-free_l->y1,2));
    check(approx(freeLen1, freeLen0, 1.0), "Serbest çizginin uzunluğu korunmalı");
}

// KULLANICI SENARYOSU (2026-08-25): düzgün bir altıgen çiz, ortak köşeyi paylaşan iki
// komşu kenara 120° (altıgenin GERÇEK iç açısı) açı ver — kullanıcı 120 girip 60
// oluştuğunu bildirdi. Kök neden: GC_ANGLE'ın referans (refLine) yönü, PAYLAŞILAN
// köşe refLine'ın x2'sinde (END) olduğunda düzeltilmiyordu (rotLine için YILLAR önce
// yapılan "menteşe" düzeltmesinin SİMETRİĞİ eksikti) — istenen açı yerine
// TAMAMLAYICISI (180-istenen) hedefleniyordu. İKİNCİ, daha ciddi bir bulgu: naif bir
// düzeltme (sadece refLine yönünü çevirip rotLine'ın ESKİ negation'ını olduğu gibi
// bırakmak) bazı seçim sıralarında serbest ucu tamamen anlamsız bir konuma
// (köşeden ~2× kenar uzunluğu UZAĞA) fırlatıyordu — rotLine'ın eski negation'ı,
// refLine'ın HAM (düzeltilmemiş) yönünü varsayan bir telafi hackiydi, refLine
// düzeltilince YANLIŞ hale geldi. Nihai düzeltme: rotLine'ın eski negation'ı TAMAMEN
// kaldırıldı (artık gereksiz), pivot tespiti de mesafe yerine ÖNCE topolojik
// (coincidentGroups) sinyale bakıyor.
static void test_angle_between_regular_polygon_edges_uses_interior_convention() {
    printf("test_angle_between_regular_polygon_edges_uses_interior_convention\n");

    auto interiorAngle = [](Line* a, Line* b) -> double {
        double ap[2][2] = {{a->x1,a->y1},{a->x2,a->y2}};
        double bp[2][2] = {{b->x1,b->y1},{b->x2,b->y2}};
        double sx=0,sy=0, fax=0,fay=0, fbx=0,fby=0; bool found=false;
        for (int i=0;i<2 && !found;i++) for (int j=0;j<2;j++) {
            double dx=ap[i][0]-bp[j][0], dy=ap[i][1]-bp[j][1];
            if (dx*dx+dy*dy < 1.0) {
                sx=ap[i][0]; sy=ap[i][1];
                fax=ap[1-i][0]; fay=ap[1-i][1];
                fbx=bp[1-j][0]; fby=bp[1-j][1];
                found=true; break;
            }
        }
        if (!found) return -1.0;
        double a1 = std::atan2(fay-sy,fax-sx), a2 = std::atan2(fby-sy,fbx-sx);
        double d = a2-a1;
        while (d <= -M_PI) d += 2.0*M_PI;
        while (d > M_PI) d -= 2.0*M_PI;
        return std::fabs(d) * 180.0 / M_PI;
    };

    // Her iki seçim SIRASI da (edge0,edge1) ve (edge1,edge0) aynı sonucu vermeli.
    for (int order = 0; order < 2; order++) {
        ShapeBox box;
        check(box.create_polygon(0, 0, 100.0f, 6, 2.0f, 1, 1, 1), "Altıgen oluşturulmalı");
        auto* e0 = dynamic_cast<Line*>(box.shapes[0]);
        auto* e1 = dynamic_cast<Line*>(box.shapes[1]);
        auto* e2 = dynamic_cast<Line*>(box.shapes[2]);
        Line* a = (order == 0) ? e0 : e1;
        Line* b = (order == 0) ? e1 : e0;

        // 1) Zaten var olan iç açıyı (120°) istemek NO-OP olmalı (çökme/sıçrama YOK).
        check(box.addAngle(a, b, CMC_GRIP, 120.0f), "120° açı kabul edilmeli");
        check(approx(interiorAngle(e0, e1), 120.0, 1.0),
              "İstenen 120°, GERÇEKTEN 120° iç açı üretmeli (60° değil)");
        check(approx(std::hypot(e1->x2-e1->x1, e1->y2-e1->y1), 100.0, 1.0),
              "Komşu kenarın uzunluğu korunmalı (çökme yok)");
        check(approx(e1->x2, e2->x1, 0.5) && approx(e1->y2, e2->y1, 0.5),
              "Dokunulmayan sonraki köşe (e1->e2) hâlâ kapalı/çakışık olmalı");
    }

    // SÖZLEŞME DEĞİŞTİ (2026-08-30): çokgen artık DÜZGÜN kalmaya kısıtlı (kenarlar
    // eşit + köşeler çevrel dairede — kullanıcı isteği). Düzgün bir altıgenin iç
    // açısı 120°'dir; 90° istemek bu kısıtlarla ÇELİŞİR ve reddedilmelidir.
    //
    // Bu test eskiden 90°'nin KABUL edilmesini ve döngünün yeniden şekillenmesini
    // bekliyordu — o beklenti çokgenin serbestçe deforme olabildiği eski sözleşmeye
    // aitti. Kullanıcı 2026-08-30'da açıkça bunun tersini istedi ("kenar
    // uzunluklarının eşitliği bozulmamalı"), dolayısıyla RED artık DOĞRU cevap.
    for (int order = 0; order < 2; order++) {
        ShapeBox box;
        box.create_polygon(0, 0, 100.0f, 6, 2.0f, 1, 1, 1);
        auto* e0 = dynamic_cast<Line*>(box.shapes[0]);
        auto* e1 = dynamic_cast<Line*>(box.shapes[1]);
        Line* a = (order == 0) ? e0 : e1;
        Line* b = (order == 0) ? e1 : e0;

        check(!box.addAngle(a, b, CMC_GRIP, 90.0f),
              "Düzgün çokgende 90° iç açı REDDEDİLMELİ (düzgünlük kısıtlarıyla çelişir)");
        check(approx(interiorAngle(e0, e1), 120.0, 1.0),
              "Reddedilen açı geometriyi BOZMAMALI — 120° yerinde kalmalı");
        for (int i = 0; i < 6; i++) {
            auto* la = dynamic_cast<Line*>(box.shapes[i]);
            auto* lb = dynamic_cast<Line*>(box.shapes[(i + 1) % 6]);
            check(approx(la->x2, lb->x1, 1.0) && approx(la->y2, lb->y1, 1.0),
                  "Döngünün TÜM köşeleri (kapanış dahil) hâlâ çakışık olmalı");
        }
    }
}

static void test_angle_line_axis() {
    printf("test_angle_line_axis\n");
    ShapeBox box;
    // a, hedefin (65°) YANLIŞ dalına (65+180=245°) kasıtlı olarak DAHA YAKIN başlıyor (~219°)
    auto* a = box.create_line(0, 0, -100, -80, 2.0f, 1, 1, 1);
    check(box.addAngle(a, nullptr, CMC_AXIS_X, 65.0f), "addAngle (Line-Eksen) başarılı dönmeli");
    double adx = a->x2-a->x1, ady = a->y2-a->y1;
    // EKSEN 0° referans, ÇİZGİ hedefe döner (evalResiduals'taki rol: axis=ref, line=rotates)
    check(approx(signedAngleDeg(1.0,0.0, adx,ady), 65.0, 1.0),
          "65° istenince X ekseninden çizgiye YÖNLÜ (CCW) açı TAM 65° olmalı");
}

static void test_angle_arc_self() {
    printf("test_angle_arc_self\n");
    ShapeBox box;
    auto* arc = box.create_arc(0, 0, 10, 0, 0, 10, 2.0f, 1, 1, 1); // ~90° sweep, start açısı 0°
    float startBefore = arc->body->getStartAngle();
    check(box.addAngle(arc, nullptr, CMC_GRIP, 150.0f), "addAngle (Arc self) başarılı dönmeli");
    check(approx(arc->body->getSweepAngle() * 180.0 / M_PI, 150.0, 0.5), "Arc süpürme açısı 150° olmalı");
    check(approx(arc->body->getStartAngle(), startBefore, 0.01), "Arc başlangıç açısı KORUNMALI (sadece süpürme değişir)");
}

// KULLANICI SENARYOSU: iki çizgi arasına açı verildikten sonra birinin ucundan
// sürüklemek açıyı BOZMAMALI (diğer çizgi/uç telafi eder) — GC_LENGTH'in endpoint-drag
// testiyle aynı desen.
static void test_angle_survives_endpoint_drag() {
    printf("test_angle_survives_endpoint_drag\n");
    ShapeBox box;
    auto* a = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* b = box.create_line(0, 0, 100, 100, 2.0f, 1, 1, 1); // 45°
    box.addAngle(a, b, CMC_GRIP, 45.0f);
    b->updateFromGrip(END_POINT, 300, 250, 0, 0);
    box.enforceConstraints(b, END_POINT);
    double adx = a->x2-a->x1, ady = a->y2-a->y1, bdx = b->x2-b->x1, bdy = b->y2-b->y1;
    check(approx(signedAngleDeg(adx,ady,bdx,bdy), 45.0, 2.0),
          "Uç sürüklenince Açı kısıtlaması (yönü dahil) korunmalı (diğer çizgi/uç telafi eder)");
}

static void test_is_angle_locked() {
    printf("test_is_angle_locked\n");
    ShapeBox box;
    auto* arc = box.create_arc(0, 0, 10, 0, 0, 10, 2.0f, 1, 1, 1);
    check(!box.isAngleLocked(arc), "GC_ANGLE eklenmeden önce kilitli olmamalı");
    box.addAngle(arc, nullptr, CMC_GRIP, 120.0f);
    check(box.isAngleLocked(arc), "Arc'ın kendi açısı eklendikten sonra kilitli olmalı (GLESRenderer START/END_POINT sürüklemesini engeller)");

    auto* la = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* lb = box.create_line(0, 0, 100, 100, 2.0f, 1, 1, 1);
    box.addAngle(la, lb, CMC_GRIP, 90.0f);
    check(!box.isAngleLocked(la), "Line-Line açısı isAngleLocked'ı TETİKLEMEMELİ (residual-tabanlı, sürüklemeyle korunur)");

    auto* lc = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    box.addAngle(lc, nullptr, CMC_AXIS_X, 30.0f);
    check(!box.isAngleLocked(lc), "Line-Eksen açısı da isAngleLocked'ı tetiklememeli");
}

static void test_angle_update_in_place() {
    printf("test_angle_update_in_place (yeniden dokununca değer güncellenmeli)\n");
    ShapeBox box;
    auto* a = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* b = box.create_line(0, 0, 100, 100, 2.0f, 1, 1, 1);
    box.addAngle(a, b, CMC_GRIP, 90.0f);
    box.addAngle(a, b, CMC_GRIP, 60.0f);
    int count = 0; float lastValue = 0.0f;
    for (const auto& gc : box.geometricConstraints) {
        if (gc.type == GC_ANGLE && ((gc.shape==a && gc.shapeB==b) || (gc.shape==b && gc.shapeB==a))) {
            count++; lastValue = gc.value;
        }
    }
    check(count == 1, "Aynı çift için Açı kısıtlaması tekrarlanınca YERİNE GÜNCELLENMELİ, çoğaltılmamalı");
    check(approx(lastValue, 60.0, 0.01), "Güncellenen değer son girilen (60°) olmalı");
}

// (1) Açının pivot tercihi global ötelemeyi YOK ETMEMELİ.
static void test_angle_pivot_preference_leaves_translation_free() {
    printf("test_angle_pivot_preference_leaves_translation_free\n");
    ShapeBox box; BracketFixture f; buildBracket(box, f);
    check(!box.hasPendingConstraintWarning(), "Köşebent kurulumu uyarı vermemeli");
    check(approx(undirectedAngle(f.base, f.rib), 30.0, 0.05), "Kaburga tabanla 30° yapmalı");

    ConstraintSolver::updateFullyConstrainedFlags(&box);
    bool anyFully = false;
    for (auto* s : box.shapes) if (s->isFullyConstrained) anyFully = true;
    check(!anyFully,
          "Konum HÂLÂ serbestken parça 'tam kısıtlı' GÖRÜNMEMELİ (açının pivot satırları "
          "sert olduğu için ötelemeyi yok edip sahte yeşil üretiyordu)");

    // ve meşru bir Sabit Nokta isteği KABUL edilmeli (eskiden sahte çelişkiyle reddediliyordu)
    check(box.addFixedPoint(f.base, START_POINT, 0.0f, 0.0f),
          "Köşeyi (0,0)'a sabitlemek KABUL edilmeli — sadece ötelemedir");
    check(!box.hasPendingConstraintWarning(), "Meşru Sabit Nokta uyarı üretmemeli");
    check(approx(f.base->x1, 0.0, 0.05) && approx(f.base->y1, 0.0, 0.05),
          "Köşe GERÇEKTEN (0,0)'a oturmalı");
    check(approx(undirectedAngle(f.base, f.rib), 30.0, 0.05), "Öteleme sonrası açı korunmalı");
    ConstraintSolver::updateFullyConstrainedFlags(&box);
    for (auto* s : box.shapes)
        check(s->isFullyConstrained, "Sabit Nokta eklendikten SONRA parça tam kısıtlı olmalı");
}

// (3) Reddedilen bir ölçü DÜZENLEMESİ eski ölçüyü korumalı.
static void test_rejected_dimension_edit_preserves_previous() {
    printf("test_rejected_dimension_edit_preserves_previous\n");
    auto countOf = [](ShapeBox& b, GeometricConstraintType t) {
        int n = 0; for (auto& g : b.geometricConstraints) if (g.type == t) n++; return n;
    };
    // AÇI: H ve V kilitli iki çizgi arasındaki 90°'yi 45°'ye çevirmek GERÇEK çelişki
    {
        ShapeBox box;
        auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
        auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
        box.addCoincident(h, START_POINT, v, START_POINT);
        box.addHorizontal(h); box.addVertical(v);
        check(box.addAngle(h, v, CMC_GRIP, 90.0f), "90° açı kurulabilmeli");
        int before = countOf(box, GC_ANGLE);
        check(!box.addAngle(h, v, CMC_GRIP, 45.0f), "45° isteği reddedilmeli (H+V kilitli)");
        check(countOf(box, GC_ANGLE) == before,
              "Reddedilen açı DÜZENLEMESİ mevcut açı kısıtlamasını SİLMEMELİ");
        check(approx(undirectedAngle(h, v), 90.0, 0.05), "Geometri de değişmemeli");
    }
    // UZUNLUK: iki ucu da Sabit Nokta'lı bir çizgide farklı uzunluk isteği
    {
        ShapeBox box;
        auto* l = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
        box.addFixedPoint(l, START_POINT,   0.0f, 0.0f);
        box.addFixedPoint(l, END_POINT,   100.0f, 0.0f);
        check(box.addLength(l, 100.0f), "Mevcut uzunluk ölçüsü kurulabilmeli");
        int before = countOf(box, GC_LENGTH);
        check(!box.addLength(l, 500.0f), "Çelişkili uzunluk isteği reddedilmeli");
        check(countOf(box, GC_LENGTH) == before,
              "Reddedilen uzunluk DÜZENLEMESİ mevcut ölçüyü SİLMEMELİ");
        check(approx(lineLen(l), 100.0, 0.05), "Geometri de değişmemeli");
    }
}

// (B) Açılı çizgiyi taban boyunca kaydırmak BOYUNU değiştirmemeli.
static void test_sliding_angled_line_preserves_its_length() {
    printf("test_sliding_angled_line_preserves_its_length\n");
    ShapeBox box; AngledPairFixture f; buildAngledPair(box, f, 0, 0);
    box.addCoincidentToAxis(CMC_ORIGIN, f.h, START_POINT);
    box.consumeConstraintWarning();
    double aLen = lineLen(f.a1), hLen = lineLen(f.h);

    f.a1->updateFromGrip(BODY_LINE, f.a1->x1 + 25, f.a1->y1, 0, 0);
    check(box.enforceConstraintsStrict(f.a1, BODY_LINE), "Kaydırma çelişki vermemeli");
    check(approx(lineLen(f.a1), aLen, 0.1),
          "Kaydırılan açılı çizginin BOYU değişmemeli (kullanıcı bildirimi)");
    check(approx(lineLen(f.h), hLen, 0.5), "Taban çizgisinin boyu da değişmemeli");
    double da = std::atan2(f.a1->y2 - f.a1->y1, f.a1->x2 - f.a1->x1) * 180.0 / M_PI;
    double dh = std::atan2(f.h->y2  - f.h->y1,  f.h->x2  - f.h->x1)  * 180.0 / M_PI;
    double ang = std::fmod(std::fabs(da - dh), 180.0);
    if (ang > 90.0) ang = 180.0 - ang;
    check(approx(ang, 60.0, 0.2), "Kaydırma sonrası 60° açı korunmalı");
}

// KARŞILANAMAYAN sürükleme bir ÖLÇÜYÜ sessizce germemeli. Açı 60° + Uzunluk 60 + ray
// orijine çivili: a1'in serbest ucunun yüksekliği BELİRLİ, ucu yukarı çekmek imkânsız.
// Eskiden ikinci faz MUTLAK 1.0 eşiğiyle kabul ediliyordu; her kare bir öncekinin
// sapmasının üstüne biniyor ve ölçü 60.54'e (boy tercihleri düzeltildikten sonra
// 60.999'a) kadar geriliyordu — CNC çiziminde yarım milimetrelik sessiz hata.
// Artık ikinci faz da kDragConvergedRatio ile ölçülüyor. KALAN SINIR: o oran
// açıklığa göre (1e-3 × ~200) olduğundan ilk birkaç kare yine 0.18'e kadar
// kabul ediliyor — bkz. CONTEXT.md.
static void test_infeasible_drag_does_not_stretch_a_dimension() {
    printf("test_infeasible_drag_does_not_stretch_a_dimension\n");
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
    check(approx(lineLen(a1), 60.0, 1e-3), "Başlangıçta ölçü oturmuş olmalı");

    float wx = a1->x2, wy = a1->y2;
    DeviceDrag d = deviceDragBegin(box, a1, END_POINT, wx, wy);
    double worst = 0.0;
    for (int k = 1; k <= 60; k++) {
        deviceDragFrame(d, wx, wy + k * 5.0f + ((k % 2 == 0) ? 0.5f : -0.35f));
        worst = std::fmax(worst, std::fabs(lineLen(a1) - 60.0));
    }
    // SÖZLEŞME DEĞİŞTİ (2026-11-14, KULLANICI KARARI, 43. teknik resim): karşılanamayan kare artık
    // REDDEDİLMİYOR — şekil parmağa en yakın GEÇERLİ konuma oturur (FreeCAD/SolidWorks), ölçüler her
    // karede TAM kalır (eskiden ilk kareler 0.18'e kadar gerilip sonra reddediliyordu).
    check(worst < 1e-6, "Uzunluk ölçüsü sürükleme boyunca TAM kalmalı (60.54 / 60.999'a, sonra 0.18'e kadar geriliyordu)");
    check(approx(lineLen(a2), 60.0, 1e-6), "Öteki ölçü de korunmalı");
    check(std::fabs((a1->y2 - a1->y1) - 60.0 * std::sin(60 * M_PI / 180)) < 1e-6 && std::fabs(h->y2 - h->y1) < 1e-6,
          "Uç yükselemez: açı 60° ve ray yatay kalır");
}

// (1)'in AYRI kanıtı: menteşe seçimi artık MESAFEYE bakmıyor. Eklem rayın bir ucuna çok
// yakınken bile — mesafe sezgisinin en kolay yanıldığı yer — doğru uç pivot olmalı.
static void test_angle_pivot_is_topological_not_distance_based() {
    printf("test_angle_pivot_is_topological_not_distance_based\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 300, 3, 2.0f, 1, 1, 1);
    box.addHorizontal(h);
    // Eklem rayın SOL ucuna çok yakın (x=10) ama çizginin UZAK ucu rayın SAĞ ucuna
    // daha yakın — mesafe sezgisi burada menteşeyi TERS seçerdi.
    auto* a = box.create_line(10, 2, 250, 84, 2.0f, 1, 1, 1);
    check(box.addPointOnShape(a, START_POINT, h), "Bağlanabilmeli");
    check(box.addAngle(h, a, CMC_GRIP, 60.0f), "60° verilebilmeli");
    box.consumeConstraintWarning();
    check(approx(undirectedAngle(h, a), 60.0, 0.5), "Açı GERÇEKTEN 60° olmalı");
    check(approx(a->y1, h->y1, 0.2), "Menteşe (bağlı uç) ray ÜZERİNDE kalmalı");
    check(a->y2 > h->y1 + 10.0, "Serbest uç rayın AYNI tarafında kalmalı (aynalanmamalı)");
}

// KULLANICININ SORUSU: "iki şekil arasına mesafe verdiysem ve birini sürüklersem,
// mesafeyi korumak için ikisinin birlikte gelmesi gerekir — (b) bunu bozmaz değil mi?"
// Cevap: bozmaz, çünkü komşuyu getiren ÇOKLU-TAŞIMA değil ÇÖZÜCÜdür. Bu test onu
// KALICI olarak kanıtlıyor: hiçbir şey seçili değilken (yani çoklu-taşıma DEVRE DIŞI)
// tek-şekil sürüklemesi komşuyu doğru şekilde getiriyor.
static void test_distance_constrained_neighbour_follows_single_shape_drag() {
    printf("test_distance_constrained_neighbour_follows_single_shape_drag\n");
    {   // A) İki daire merkezi arasında YATAY mesafe 120
        ShapeBox box;
        auto* a = box.create_ring(50, 40, 15, 2.0f, 64, 1, 1, 1);
        auto* b = box.create_ring(170, 40, 15, 2.0f, 64, 1, 1, 1);
        check(box.addDistance(a, CENTER_POINT_RING, b, CENTER_POINT_RING,
                              GC_DISTANCE_H, 120.0f), "Yatay mesafe verilebilmeli");
        box.consumeConstraintWarning();
        for (auto* s : box.shapes) check(!s->isSelected(), "Hiçbir şey seçili OLMAMALI (çoklu-taşıma devre dışı)");
        float bx0 = b->getCenterX(), by0 = b->getCenterY();
        float wx = a->getCenterX(), wy = a->getCenterY();

        DeviceDrag d = deviceDragBegin(box, a, CENTER_POINT_RING, wx, wy);
        for (int k = 1; k <= 20; k++) deviceDragFrame(d, wx + k * 5.0f, wy + k * 1.0f);

        check(d.rejected == 0, "Sürükleme çelişki vermemeli");
        check(approx(a->getCenterX(), wx + 100.0, 1.0), "Sürüklenen daire parmağı takip etmeli");
        check(std::hypot(b->getCenterX() - bx0, b->getCenterY() - by0) > 90.0,
              "MESAFE KISITLI komşu PEŞİNDEN gelmeli (ölçüldü: 99.99 birim)");
        check(approx(std::fabs(b->getCenterX() - a->getCenterX()), 120.0, 0.1),
              "Yatay mesafe 120 KORUNMALI");
    }
    {   // B) İki çizgi ucu arasında DOĞRUDAN mesafe 100
        ShapeBox box;
        auto* a = box.create_line(0, 0, 60, 0, 2.0f, 1, 1, 1);
        auto* b = box.create_line(160, 0, 220, 0, 2.0f, 1, 1, 1);
        check(box.addDistance(a, END_POINT, b, START_POINT, GC_DISTANCE_DIRECT, 100.0f),
              "Doğrudan mesafe verilebilmeli");
        box.consumeConstraintWarning();
        float b1x = b->x1, b1y = b->y1;
        float wx = a->x2, wy = a->y2;

        DeviceDrag d = deviceDragBegin(box, a, END_POINT, wx, wy);
        for (int k = 1; k <= 20; k++) deviceDragFrame(d, wx + k * 4.0f, wy + k * 3.0f);

        check(d.rejected == 0, "Sürükleme çelişki vermemeli");
        check(std::hypot(b->x1 - b1x, b->y1 - b1y) > 20.0,
              "Mesafe kısıtlı komşu uç PEŞİNDEN gelmeli (ölçüldü: 36.93 birim)");
        check(approx(std::hypot(b->x1 - a->x2, b->y1 - a->y2), 100.0, 0.1),
              "Doğrudan mesafe 100 KORUNMALI");
    }
}

// Tam kısıtlı şekil toplu taşımada da KIPIRDAMAMALI — kullanıcının tek-şekil
// sürüklemesi için koyduğu kuralın toplu taşımadaki karşılığı.
static void test_multi_drag_does_not_move_fully_constrained_shapes() {
    printf("test_multi_drag_does_not_move_fully_constrained_shapes\n");
    ShapeBox box;
    auto* locked = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    box.addHorizontal(locked);                       box.consumeConstraintWarning();
    box.addLength(locked, 50.0f);                    box.consumeConstraintWarning();
    box.addFixedPoint(locked, START_POINT, 0, 0);    box.consumeConstraintWarning();
    auto* free1 = box.create_line(100, 100, 160, 140, 2.0f, 1, 1, 1);
    box.pushState();
    ConstraintSolver::updateFullyConstrainedFlags(&box);
    check(locked->isFullyConstrained, "Kilitli çizgi tam kısıtlı olmalı");
    check(!free1->isFullyConstrained, "Serbest çizgi tam kısıtlı OLMAMALI");

    // İKİSİNİ birden seç ve taşı: yalnızca serbest olan gitmeli.
    ShapeRepository::selectWholeShape(locked);
    ShapeRepository::selectWholeShape(free1);
    box.translateSelectedBy(70.0f, 40.0f);

    check(approx(locked->x1, 0.0, 1e-6) && approx(locked->y1, 0.0, 1e-6) &&
          approx(locked->x2, 50.0, 1e-6) && approx(locked->y2, 0.0, 1e-6),
          "TAM KISITLI şekil HİÇ kıpırdamamalı");
    check(approx(free1->x1, 170.0, 1e-3) && approx(free1->y1, 140.0, 1e-3),
          "Serbest şekil tam delta kadar taşınmalı");
}

static void test_triangle_two_45_angles_then_origin_pin() {
    printf("test_triangle_two_45_angles_then_origin_pin (kullanıcı hatası: köşeyi orijine çakıştırınca üçgen koptu)\n");
    ShapeBox box;
    // Elle çizilmiş gibi düzensiz (kenarlar EŞİT DEĞİL — hatanın ortaya çıkması için şart)
    auto* base  = box.create_line(  0,  0, 100,   3, 2.0f, 1, 1, 1);
    auto* right = box.create_line(100,  3,  52,  46, 2.0f, 1, 1, 1);
    auto* left  = box.create_line( 52, 46,   0,   0, 2.0f, 1, 1, 1);
    box.addCoincident(base,  END_POINT, right, START_POINT);
    box.addCoincident(right, END_POINT, left,  START_POINT);
    box.addCoincident(left,  END_POINT, base,  START_POINT);
    check(box.addHorizontal(base), "Tabana Yatay verilebilmeli");
    check(box.addAngle(base, right, CMC_GRIP, 45.0f), "Taban–sağ kenar 45° verilebilmeli");
    check(box.addAngle(base, left,  CMC_GRIP, 45.0f),
          "Taban–sol kenar 45° de verilebilmeli (kenarlar eşit değilken SAHTE çelişkiyle reddediliyordu)");

    auto seglen = [](Line* l) { return std::sqrt(std::pow(l->x2-l->x1,2) + std::pow(l->y2-l->y1,2)); };
    check(approx(seglen(right), seglen(left), 1.0),
          "İki 45° taban açısı üçgeni İKİZKENAR yapmalı (uzunluklar artık donmuyor)");

    ConstraintSolver::updateFullyConstrainedFlags(&box);
    check(!base->isFullyConstrained,
          "Üçgen tam kısıtlı sayılmamalı — hiçbir ölçü verilmediği için ÖLÇEK hâlâ serbest");

    // Asıl bildirilen adım: bir köşeyi orijine çakışık yap.
    box.addCoincidentToAxis(CMC_ORIGIN, base, START_POINT);
    check(!box.hasPendingConstraintWarning(), "Orijine çakıştırma çelişki uyarısı VERMEMELİ");
    check(approx(base->x1, 0.0, 0.05) && approx(base->y1, 0.0, 0.05),
          "Seçilen köşe GERÇEKTEN orijine oturmalı");
    check(approx(base->x2, right->x1, 0.05) && approx(base->y2, right->y1, 0.05),
          "Taban–sağ kenar köşesi KOPMAMALI");
    check(approx(right->x2, left->x1, 0.05) && approx(right->y2, left->y1, 0.05),
          "Sağ–sol kenar (tepe) köşesi KOPMAMALI");
    check(approx(left->x2, base->x1, 0.05) && approx(left->y2, base->y1, 0.05),
          "Sol kenar–taban köşesi KOPMAMALI");
    check(approx(base->y1, base->y2, 0.05), "Taban hâlâ yatay olmalı");
    check(approx(seglen(right), seglen(left), 1.0), "Üçgen orijine oturduktan sonra da ikizkenar kalmalı");
}

static void test_angle_validation_rejected() {
    printf("test_angle_validation_rejected (girdi doğrulama)\n");
    ShapeBox box;
    auto* arc = box.create_arc(0, 0, 10, 0, 0, 10, 2.0f, 1, 1, 1);
    check(!box.addAngle(arc, nullptr, CMC_GRIP, 0.0f),   "Arc açısı 0° olamaz (dejenere)");
    check(!box.addAngle(arc, nullptr, CMC_GRIP, 360.0f), "Arc açısı 360° olamaz (tam daire, ayrı bir tip)");
    check(!box.addAngle(arc, nullptr, CMC_GRIP, -10.0f), "Negatif açı reddedilmeli");

    auto* la = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* lb = box.create_line(0, 0, 100, 100, 2.0f, 1, 1, 1);
    // Yönlü (CCW, mod 360) açı: [0°,360°) TAMAMI geçerli — 0° ve 180° artık dejenere
    // DEĞİL (yön belirsizliği evalResiduals'ta kaldırıldı, ikisi de benzersiz/anlamlı
    // bir sonuca karşılık geliyor). Sadece >=360° ve negatif değerler reddedilir.
    check(box.addAngle(la, lb, CMC_GRIP, 0.0f),   "İki çizgi arası açı 0° artık GEÇERLİ (aynı yönde hizalama)");
    check(box.addAngle(la, lb, CMC_GRIP, 180.0f), "İki çizgi arası açı 180° artık GEÇERLİ (tam ters yön)");
    check(!box.addAngle(la, lb, CMC_GRIP, 360.0f), "İki çizgi arası açı 360° olamaz (0° ile aynı, sınırın dışında)");
    check(!box.addAngle(la, lb, CMC_GRIP, -5.0f),  "Negatif açı reddedilmeli");
    check(!box.addAngle(la, nullptr, CMC_GRIP, 45.0f),
          "Line için axisRef==CMC_GRIP (self-case) geçersiz olmalı — Line'ın Arc gibi 'kendi açısı' yok");
    check(!box.addAngle(la, la, CMC_GRIP, 90.0f), "Bir çizginin kendisiyle açısı istenemez");
}

static void test_save_load_roundtrip_angle() {
    printf("test_save_load_roundtrip_angle\n");
    ShapeBox box;
    auto* la = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* lb = box.create_line(0, 0, 100, 100, 2.0f, 1, 1, 1);
    auto* lc = box.create_line(-50, -50, 50, -50, 2.0f, 1, 1, 1);
    auto* arc = box.create_arc(0, 100, 10, 100, 0, 110, 2.0f, 1, 1, 1);
    box.addAngle(la, lb, CMC_GRIP, 90.0f);
    box.addAngle(lc, nullptr, CMC_AXIS_Y, 20.0f);
    box.addAngle(arc, nullptr, CMC_GRIP, 130.0f);

    std::string json1 = box.save();
    ShapeBox box2;
    check(box2.load(json1), "load() başarılı dönmeli");

    bool foundLineLine = false, foundLineAxis = false, foundArcSelf = false;
    for (const auto& gc : box2.geometricConstraints) {
        if (gc.type != GC_ANGLE) continue;
        if (gc.shapeB != nullptr && approx(gc.value, 90.0, 0.01)) foundLineLine = true;
        if (gc.shapeB == nullptr && gc.axisRef == CMC_AXIS_Y && approx(gc.value, 20.0, 0.01)) foundLineAxis = true;
        if (gc.shapeB == nullptr && gc.axisRef == CMC_GRIP && approx(gc.value, 130.0, 0.01)) foundArcSelf = true;
    }
    check(foundLineLine, "Yüklenen Line-Line GC_ANGLE korunmalı");
    check(foundLineAxis, "Yüklenen Line-Eksen GC_ANGLE (axisRef dahil) korunmalı");
    check(foundArcSelf,  "Yüklenen Arc-self GC_ANGLE korunmalı");

    std::string json2 = box2.save();
    check(json1 == json2, "save(load(save())) == save() (Açı dahil tam idempotent round-trip)");
}

// Birbirini kesen (köşe oluşturmayan) çizgilerde açı küçük yandan gösterilir ve girilir.
// Gerçek köşede iç açı korunur: 116.6 derecelik köşe 63.4 diye gösterilmemeli.
static const GeometricConstraint* findAngleBetween(const ShapeBox& box, Shape* a, Shape* b) {
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_ANGLE && ((gc.shape == a && gc.shapeB == b) || (gc.shape == b && gc.shapeB == a)))
            return &gc;
    return nullptr;
}

static void test_angle_of_crossing_lines_uses_the_small_side() {
    printf("test_angle_of_crossing_lines_uses_the_small_side\n");
    const float rad = 15.0f * (float)M_PI / 180.0f;
    const float bx1 = 3.5247f, by1 = -19.687f, blen = 20.103f;
    const float bx2 = bx1 + blen * std::sin(rad), by2 = by1 + blen * std::cos(rad);
    {   // Dört ucu sabit: yalnız mevcut açı sağlanabilir.
        ShapeBox box;
        auto* a = box.create_line(8, 15, 8, 92, 2.0f, 1, 1, 1);
        auto* b = box.create_line(bx1, by1, bx2, by2, 2.0f, 1, 1, 1);
        box.addFixedPoint(a, START_POINT, 8, 15);
        box.addFixedPoint(a, END_POINT, 8, 92);
        box.addFixedPoint(b, START_POINT, bx1, by1);
        box.addFixedPoint(b, END_POINT, bx2, by2);
        check(AngleConstraint::linesFormNoCorner(a, b), "Kesişen çizgiler köşe sayılmamalı");
        check(approx(AngleConstraint::displayLineLineAngleDeg(b, a), 15.0, 1e-2), "Dialog önerisi 15 olmalı");
        check(box.addAngleFromUser(b, a, CMC_GRIP, 15.0f), "Kilitli kesişen çizgilerde 15 kabul edilmeli");
        const GeometricConstraint* gc = findAngleBetween(box, a, b);
        check(gc != nullptr && approx(ConstraintHitTester::angleDisplayValueDeg(*gc), 15.0, 1e-2),
              "Etiket 15 göstermeli");
        check(approx(b->x2, bx2, 1e-3) && approx(b->y2, by2, 1e-3), "Çizgi yerinde kalmalı");

        check(!box.addAngleFromUser(b, a, CMC_GRIP, 20.0f), "Sağlanamayan 20 reddedilmeli");
        check(box.pendingConstraintWarning.find("şu an 15") != std::string::npos &&
              box.pendingConstraintWarning.find("diğer yan 165") != std::string::npos,
              "Ret mesajı mevcut açıyı söylemeli");
        check(findAngleBetween(box, a, b) != nullptr, "Red eski ölçüyü silmemeli");
        check(approx(b->x2, bx2, 1e-3) && approx(b->y2, by2, 1e-3), "Ret sonrası geometri aynı kalmalı");
    }
    {   // Serbest çizgi: küçük değer küçük yan olarak uygulanır, çizgi az döner.
        ShapeBox box;
        auto* a = box.create_line(8, 15, 8, 92, 2.0f, 1, 1, 1);
        auto* b = box.create_line(bx1, by1, bx2, by2, 2.0f, 1, 1, 1);
        check(box.addVertical(a), "Dikey eklenmeli");
        check(box.addAngleFromUser(b, a, CMC_GRIP, 20.0f), "Serbest çizgide 20 kabul edilmeli");
        const GeometricConstraint* gc = findAngleBetween(box, a, b);
        check(gc != nullptr && approx(ConstraintHitTester::angleDisplayValueDeg(*gc), 20.0, 1e-2),
              "Etiket 20 göstermeli");
        const double dev = std::atan2(b->x2 - b->x1, b->y2 - b->y1) * 180.0 / M_PI;
        check(approx(std::fabs(dev), 20.0, 1e-2), "Çizgi dikeyden 20 derece ayrılmalı (ters dönmemeli)");
    }
    {   // Gerçek köşe: iç açı gösterilir, küçük yana katlanmaz.
        ShapeBox box;
        auto* a = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
        auto* b = box.create_line(0, 0, -20, 40, 2.0f, 1, 1, 1);
        check(!AngleConstraint::linesFormNoCorner(a, b), "Ortak uçlu çizgi köşe sayılmalı");
        check(approx(AngleConstraint::displayLineLineAngleDeg(a, b), 116.565, 1e-2), "Köşe iç açısı gösterilmeli");
        box.linkCoincident(a, START_POINT, b, START_POINT);
        box.addFixedPoint(a, START_POINT, 0, 0);
        box.addFixedPoint(a, END_POINT, 50, 0);
        box.addFixedPoint(b, END_POINT, -20, 40);
        check(!box.addAngleFromUser(a, b, CMC_GRIP, 63.435f), "Köşede bütünler açı kabul edilmemeli");
    }
    {   // Yuvarlatılmış köşe: uçlar dokunmuyor ama köşedir (teğet boyları eşit).
        ShapeBox box;
        auto* a = box.create_line(10, 0, 50, 0, 2.0f, 1, 1, 1);
        const float k = 10.0f / std::sqrt(5.0f);
        auto* b = box.create_line(-k * 1.0f, k * 2.0f, -20, 40, 2.0f, 1, 1, 1);
        check(!AngleConstraint::linesFormNoCorner(a, b), "Teğet boyları eşit köşe katlanmamalı");
        check(AngleConstraint::displayLineLineAngleDeg(a, b) > 90.0f, "Yuvarlatılmış köşede iç açı gösterilmeli");
    }
}

static const char* const kOpenEndWrenchJson = R"JSON({"coincident":[{"members":[{"index":1,"type":"CENTER_POINT_ARC"}],"pin":"ORIGIN"},{"members":[{"index":2,"type":"CENTER_POINT_ARC"}],"pin":"ORIGIN"},{"members":[{"index":5,"type":"START_POINT"},{"index":1,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":5,"type":"END_POINT"},{"index":0,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":6,"type":"END_POINT"},{"index":2,"type":"END_POINT"}],"pin":"GRIP"},{"members":[{"index":6,"type":"START_POINT"},{"index":0,"type":"END_POINT"}],"pin":"GRIP"},{"members":[{"index":7,"type":"START_POINT"},{"index":3,"type":"END_POINT"}],"pin":"GRIP"},{"members":[{"index":7,"type":"END_POINT"},{"index":4,"type":"END_POINT"}],"pin":"GRIP"},{"members":[{"index":7,"type":"CENTER_POINT_ARC"}],"pin":"AXIS_Y"},{"members":[{"index":8,"type":"START_POINT"},{"index":3,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":8,"type":"END_POINT"},{"index":1,"type":"END_POINT"}],"pin":"GRIP"},{"members":[{"index":9,"type":"END_POINT"},{"index":4,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":9,"type":"START_POINT"},{"index":2,"type":"START_POINT"}],"pin":"GRIP"}],"geometric":[{"index":1,"type":"radius","value":20.0},{"index":2,"type":"radius","value":20.0},{"axisRef":"GRIP","gripA":"CENTER_POINT_ARC","index":1,"indexB":0,"sideSign":1.0,"type":"distance_direct","value":2.0},{"axisRef":"GRIP","gripA":"CENTER_POINT_ARC","index":2,"indexB":0,"sideSign":1.0,"type":"distance_direct","value":2.0},{"index":3,"type":"vertical"},{"index":4,"type":"vertical"},{"axisRef":"GRIP","index":0,"indexB":5,"type":"angle","value":90.0},{"axisRef":"GRIP","gripA":"CENTER_POINT_ARC","index":1,"indexB":5,"sideSign":1.0,"type":"distance_direct","value":8.5},{"axisRef":"GRIP","gripA":"CENTER_POINT_ARC","index":2,"indexB":5,"sideSign":1.0,"type":"distance_direct","value":8.5},{"axisRef":"GRIP","gripA":"CENTER_POINT_ARC","index":1,"indexB":6,"sideSign":1.0,"type":"distance_direct","value":8.5},{"axisRef":"GRIP","gripA":"CENTER_POINT_ARC","index":2,"indexB":6,"sideSign":1.0,"type":"distance_direct","value":8.5},{"index":5,"indexB":6,"type":"parallel"},{"index":7,"type":"radius","value":8.0},{"index":3,"indexB":7,"type":"tangent"},{"index":4,"indexB":7,"type":"tangent"},{"index":8,"indexB":3,"type":"tangent"},{"index":8,"indexB":1,"type":"tangent"},{"index":8,"type":"radius","value":6.0},{"index":9,"indexB":4,"type":"tangent"},{"index":9,"indexB":2,"type":"tangent"},{"index":9,"type":"radius","value":6.0},{"axisRef":"GRIP","gripA":"CENTER_POINT_ARC","gripB":"CENTER_POINT_ARC","index":1,"indexB":7,"sideSign":-1.0,"type":"distance_v","value":110.0},{"axisRef":"GRIP","index":5,"indexB":3,"type":"angle","value":195.0}],"intersections":[],"shapes":[{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":8.728007316589355,"x2":-7.6927313804626465,"y1":-0.2681102454662323,"y2":4.1318135261535645},{"b":0.699999988079071,"cx":6.606617830584582e-08,"cy":-2.379976882238566e-09,"ex":10.769229888916016,"ey":16.853002548217773,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":3.5247435569763184,"sy":-19.686954498291016,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"cx":-4.3575187902433754e-08,"cy":8.370636961352318e-10,"ex":-12.895995140075684,"ey":-15.287031173706055,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":-10.769231796264648,"sy":16.85300064086914,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":7.999999523162842,"x2":8.0,"y1":21.908903121948242,"y2":110.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-7.999999523162842,"x2":-8.0,"y1":21.908903121948242,"y2":110.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":3.5247437953948975,"x2":8.728007316589355,"y1":-19.686954498291016,"y2":-0.2681102454662323},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-7.6927313804626465,"x2":-12.895995140075684,"y1":4.1318135261535645,"y2":-15.287031173706055},{"b":0.699999988079071,"cx":-2.2907133967464688e-08,"cy":110.0,"ex":-8.0,"ey":110.0,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":8.0,"sy":110.0,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"cx":14.0,"cy":21.908903121948242,"ex":10.769231796264648,"ey":16.853002548217773,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":8.0,"sy":21.908903121948242,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"cx":-14.0,"cy":21.908903121948242,"ex":-8.0,"ey":21.908903121948242,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":-10.769230842590332,"sy":16.853002548217773,"thickness":1.0,"type":"Arc"}]})JSON";

// Büyük açı değişikliği tek çözümde yakınsamasa da çözüm varsa adım adım uygulanmalı (16. teknik resim).
static void test_large_angle_edit_steps_to_solution() {
    printf("test_large_angle_edit_steps_to_solution\n");
    ShapeBox box;
    box.load(kOpenEndWrenchJson);
    const int savedBudget = DimensionalConstraints::continuationBudgetMs;
    DimensionalConstraints::continuationBudgetMs = 600000;
    auto* side = dynamic_cast<Line*>(box.shapes[5]);
    auto* base = dynamic_cast<Line*>(box.shapes[0]);
    auto* other = dynamic_cast<Line*>(box.shapes[6]);
    auto* handle = dynamic_cast<Line*>(box.shapes[3]);
    check(side && base && other && handle, "Anahtar sahnesi yüklenmeli");
    if (!side || !base || !other || !handle) return;
    Shape* a = nullptr; Shape* b = nullptr;
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_ANGLE && (gc.shape == handle || gc.shapeB == handle)) { a = gc.shape; b = gc.shapeB; }
    check(a && b, "Ağız-sap açısı bulunmalı");
    if (!a || !b) return;
    auto dist = [](Line* l) {
        double dx = l->x2 - l->x1, dy = l->y2 - l->y1;
        return std::fabs(l->x1 * dy - l->y1 * dx) / std::hypot(dx, dy);
    };
    for (float v : {30.0f, 45.0f, 60.0f, 80.0f, 15.0f}) {
        const bool ok = box.addAngleFromUser(a, b, CMC_GRIP, v);
        check(ok, "Çözümü olan açı adım adım uygulanmalı");
        box.consumeConstraintWarning();
        const GeometricConstraint* gc = findAngleBetween(box, a, b);
        check(gc && approx(ConstraintHitTester::angleDisplayValueDeg(*gc), v, 1e-2), "Etiket girilen açıyı göstermeli");
        check(approx(std::fabs(std::atan2(side->x2 - side->x1, side->y2 - side->y1)) * 180.0 / M_PI, v, 1e-2),
              "Ağız kenarı dikeyden girilen açı kadar ayrılmalı");
        check(approx(dist(side), 8.5, 1e-3) && approx(dist(other), 8.5, 1e-3) && approx(dist(base), 2.0, 1e-3),
              "Ağız ölçüleri korunmalı");
    }
    DimensionalConstraints::continuationBudgetMs = savedBudget;
}

// 49. teknik resim, emülatör (2026-11-15): Dikey + 15 ölçülü düşey "sağ çene" çeyreklerinden sürükleniyor,
// TAM ORTASINDAN sürüklenmiyordu (hiçbir şey olmuyordu). Şüphe Dikey simgesiydi; ölçüm başka çıktı: SEÇ
// modunda simgenin dokunma yolu YOK (yalnız Kısıtlama Sil modunda), ACTION_DOWN önce hitTestDimensionAt'e
// gidiyor ve "15" etiketinin metin kutusu çizgiden 8.6 px (ekran birimi / zoom) uzakta — pay 10 px. Orta
// banttaki dokunuş etiket adayı olup şekle hiç ulaşmıyordu. gripBeatsLabel yalnız grip'e bakıyordu (grip'ler
// 7.5 birim ötede); artık shapeBeatsLabel gövdeye de bakıyor.
static void test_body_beats_dimension_label_margin() {
    printf("test_body_beats_dimension_label_margin\n");
    ShapeBox ui;
    auto* jr = ui.create_line(19.75, 0.0, 19.75, -15.0, 2.0f, 1, 1, 1);
    check(ui.addVertical(jr) && ui.addLength(jr, 15.0), "Ekrandaki sahne: düşey çizgi, Dikey + 15");
    ui.consumeConstraintWarning();
    const float pxPerUnitAtZoom1 = 5.4f, screenScale = 21.3f;   // CONTEXT: zoom 1 ≈ 5.4 px/birim; ekranda 21.3
    const float zoom = screenScale / pxPerUnitAtZoom1;
    DimensionLabelLayout::layout(&ui, zoom);
    const GeometricConstraint* len = nullptr; const GeometricConstraint* vert = nullptr;
    for (const auto& gc : ui.geometricConstraints) { if (gc.type == GC_LENGTH) len = &gc; if (gc.type == GC_VERTICAL) vert = &gc; }
    DimensionLabelLayout::Box lb{};
    const bool has = len && DimensionLabelLayout::labelBox(&ui, *len, zoom, lb);
    float ix = 0, iy = 0;
    const bool hasIcon = vert && ConstraintHitTester::constraintIconAnchor(*vert, 0, zoom, ix, iy);
    check(has && hasIcon, "Etiket kutusu ve Dikey simgesi hesaplanır");
    auto labelD2 = [&](float x, float y) { const float cx = std::clamp(x, lb.minX, lb.maxX), cy = std::clamp(y, lb.minY, lb.maxY);
                                           return (cx - x) * (cx - x) + (cy - y) * (cy - y); };
    const float tolLabel = 10.0f / zoom, tolSel = 5.0f / zoom;   // hitTestDimensionAt payı, InputHandler::selectTolerance
    const float toScreen = screenScale;                           // dünya → ekran px
    printf("  zoom %.3f; etiket kutusu x [%.3f, %.3f] y [%.3f, %.3f] (ekran: çizgiden %.1f … %.1f px sağda); "
           "simge merkezi (%.3f, %.3f) = çizgiden %.1f px solda; pay %.3f (%.1f px), seçim tol %.3f (%.1f px)\n",
           zoom, lb.minX, lb.maxX, lb.minY, lb.maxY, (lb.minX - 19.75f) * toScreen, (lb.maxX - 19.75f) * toScreen,
           ix, iy, (19.75f - ix) * toScreen, tolLabel, tolLabel * toScreen, tolSel, tolSel * toScreen);
    for (float y : {-3.75f, -7.5f, -11.25f}) {
        const float d2 = labelD2(19.75f, y);
        const bool labelCand = d2 < tolLabel * tolLabel;
        const bool shapeWins = ConstraintHitTester::shapeBeatsLabel(&ui, 19.75f, y, d2, tolSel);
        const bool gripWins = ConstraintHitTester::gripBeatsLabel(&ui, 19.75f, y, d2, tolSel);
        printf("  dokunuş (19.75, %.2f): etikete %.3f (%.1f px) → etiket adayı %s; simgeye %.3f (%.1f px); "
               "gripBeatsLabel %d, shapeBeatsLabel %d → %s\n",
               y, std::sqrt(d2), std::sqrt(d2) * toScreen, labelCand ? "EVET" : "hayır",
               std::hypot(ix - 19.75f, iy - y), std::hypot(ix - 19.75f, iy - y) * toScreen, (int)gripWins, (int)shapeWins,
               (labelCand && !shapeWins) ? "ETİKET (şekil sürüklenmez)" : "şekil");
    }
    const float dMid = labelD2(19.75f, -7.5f);
    check(dMid > 0 && dMid < tolLabel * tolLabel, "a) Çizginin ortası etiketin dokunma payında (hatanın koşulu)");
    check(!ConstraintHitTester::gripBeatsLabel(&ui, 19.75f, -7.5f, dMid, tolSel), "a) Grip 7.5 birim ötede: eski kural kurtarmıyor");
    check(ConstraintHitTester::shapeBeatsLabel(&ui, 19.75f, -7.5f, dMid, tolSel), "a) Çizginin ortasına dokunuş gövdeye gider");
    const float mx = 0.5f * (lb.minX + lb.maxX), my = 0.5f * (lb.minY + lb.maxY);
    check(!ConstraintHitTester::shapeBeatsLabel(&ui, mx, my, labelD2(mx, my), tolSel), "b) Metnin üstüne dokunuş etiketin kalır");
    const float fx = lb.maxX + 4.0f / zoom;   // payın içinde, çizgiden uzak (sağ) yan
    check(labelD2(fx, my) > 0 && labelD2(fx, my) < tolLabel * tolLabel &&
          !ConstraintHitTester::shapeBeatsLabel(&ui, fx, my, labelD2(fx, my), tolSel), "c) Çizgiden uzak pay dokunuşu etiketin kalır");
    // Pay içinde, kutu ile çizgi ARASINDA ama çizgiye seçim toleransından uzak: etiket.
    const float gx = 19.75f + 6.0f / zoom;
    check(labelD2(gx, my) > 0 && labelD2(gx, my) < tolLabel * tolLabel &&
          !ConstraintHitTester::shapeBeatsLabel(&ui, gx, my, labelD2(gx, my), tolSel), "c') Aradaki, çizgiye 6 px uzak dokunuş etiketin kalır");
    // d) Etiket elle çizginin üstüne çekilmişse metnin kutusundaki dokunuş (labelD2 == 0) etiketindir.
    for (auto& gc : ui.geometricConstraints) if (gc.type == GC_LENGTH) { gc.labelOffsetCustom = true; gc.labelOffset = -ConstraintHitTester::kLabelGapPx / zoom; }   // metnin merkezi çizgide
    DimensionLabelLayout::Box lb2{};
    check(DimensionLabelLayout::labelBox(&ui, *len, zoom, lb2) && lb2.minX <= 19.75f && lb2.maxX >= 19.75f, "d) Elle çizginin üstüne çekilen etiket");
    const float my2 = 0.5f * (lb2.minY + lb2.maxY);
    check(!ConstraintHitTester::shapeBeatsLabel(&ui, 19.75f, my2, 0.0f, tolSel), "d) Kutunun içindeki dokunuş etiketin (çizginin üstünde bile)");
}

// Eş Uzunluk aracı birleşti (KULLANICI KARARI 2026-11-12, ayrı Eş Yarıçap düğmesi kaldırıldı):
// çizgi + çizgi → boylar, daire/yay + daire/yay → yarıçaplar; çizgi + daire/yay ve nokta REDDEDİLİR
// (çizgi boyu = yarıçap ilişkisi aynı gün denendi, kullanıcı kararıyla kaldırıldı).
static void test_equal_length_tool_merged_with_equal_radius() {
    printf("test_equal_length_tool_merged_with_equal_radius\n");
    {   // daire + daire → Eş Yarıçap; yay + daire de
        ShapeBox box;
        auto* c1 = box.create_ring(0, 0, 10.0f, 2.0f, 64, 1, 1, 1);
        auto* c2 = box.create_ring(40, 0, 6.0f, 2.0f, 64, 1, 1, 1);
        auto* a = box.create_arc(0, 40, 4, 40, 0, 44, 2.0f, 1, 1, 1);
        check(box.addRadius(c1, 10.0f) && box.addEqualLength(c1, c2), "İki daire Eş Uzunluk aracıyla eşitlenir");
        bool eqr = false; for (const auto& g : box.geometricConstraints) eqr = eqr || g.type == GC_EQUAL_RADIUS;
        check(eqr && approx(c2->radius, 10.0, 1e-4), "Daire–daire: Eş Yarıçap kısıtı, R 10");
        check(box.addEqualLength(a, c1) && approx(a->getRadius(), 10.0, 1e-4), "Yay + daire: R 10");
    }
    {   // çizgi + çizgi (eski davranış); çizgi + daire / yay ve nokta reddi
        ShapeBox box;
        auto* c = box.create_ring(0, 0, 10.0f, 2.0f, 64, 1, 1, 1);
        auto* a = box.create_arc(0, 40, 8, 40, 0, 48, 2.0f, 1, 1, 1);
        auto* l1 = box.create_line(20, 0, 30, 0, 2.0f, 1, 1, 1);
        auto* l2 = box.create_line(20, 10, 24, 10, 2.0f, 1, 1, 1);
        auto* p = box.create_point(40, 40, 1, 1, 1, 2.0f);
        check(box.addLength(l1, 10.0f) && box.addEqualLength(l1, l2) &&
              approx(std::hypot(l2->x2 - l2->x1, l2->y2 - l2->y1), 10.0, 1e-4), "Çizgi + çizgi: boylar eşit");
        const std::string before = box.save();
        box.consumeConstraintWarning();
        check(!box.addEqualLength(l1, c) && !box.consumeConstraintWarning().empty(), "Çizgi + daire: mesajlı ret");
        check(!box.addEqualLength(a, l2) && !box.consumeConstraintWarning().empty(), "Yay + çizgi: mesajlı ret");
        check(!box.addEqualLength(p, l1) && !box.addEqualLength(c, p), "Nokta reddedilir");
        check(box.save() == before, "Retlerden sonra sahne aynı");
    }
}

// Uzunluk kısıtlı bir çizgi kopyalanınca (Öteleme/Aynala/Dizi/Döndür/Ölçekle),
// KOPYA bu kısıtı TAŞIMAMALI — bağımsız, kısıtsız bir çizgi olmalı.
static void test_length_constraint_not_inherited_by_copies() {
    printf("test_length_constraint_not_inherited_by_copies\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    check(box.addLength(h, 100.0f), "Uzunluk kısıtı kurulmalı");
    int before = (int)box.geometricConstraints.size();

    box.offsetAt(h, 50, 5, 10.0f);
    box.mirrorAt(h, nullptr, CMC_AXIS_X);
    box.arrayAt(h, 0.0f, -20.0f, 2);
    box.rotateAt(h, 0, 0, 30.0f);
    box.scaleAt(h, 0, 0, 2.0f);

    // Aynala (2 simetri) ve Dizi (omurga Dikey + Uzunluk) 2026-11-05'ten beri kopyayı
    // BAĞLIYOR; ama hiçbiri orijinalin Uzunluk'unu kopyaya MİRAS bırakmamalı.
    int lengths = 0;
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_LENGTH && !gc.shape->isConstruction) ++lengths;
    check(lengths == 1, "Kopyalara Uzunluk kısıtı MİRAS kalmamalı (yalnızca orijinalinki)");
    (void)before;
    check(box.hasGeometricConstraint(h, GC_LENGTH), "Orijinalin Uzunluk kısıtı KORUNMALI");
}

// ── Açı kısıtlaması — sıraya bağlı sahte "büyük sıçrama" (2026-08-23, kullanıcı
// bildirdi: bir köşeyi pahladıktan sonra iki çizgi arasına açı verince "doğru
// yere verilmiyordu"). Kök neden PAH'A ÖZGÜ DEĞİLDİ — pah'sız düz bir köşede de
// AYNI şekilde tekrarlandı (bkz. debug repro'lar, kaldırıldı): hangi çizgiye
// ÖNCE dokunulduğu (a mı b mi) "referans" (0°, hiç dönmez) olacağını belirliyordu
// ve DİĞER çizgi HER ZAMAN o referansın YÖNÜNÜ +değer kadar döndürerek hedefe
// gidiyordu — matematiksel olarak "60°" tanımına uysa da, sıraya göre ya küçük
// makul bir dönüş (30°) ya da büyük beklenmedik bir sıçrama (150°) üretiyordu.
// Düzeltme: AngleConstraint::preferSwapForMinimalRotation — H/V kilidi YOKSA
// hangisi sabit kalırsa DİĞERİ daha az dönecekse o seçilir, sonuç artık SEÇİM
// SIRASINDAN BAĞIMSIZ olarak her zaman en az hareketle hedefe ulaşıyor.
static void test_angle_order_independent_minimal_rotation() {
    printf("test_angle_order_independent_minimal_rotation\n");
    auto smallestSwing = [](Line* l, double origDx, double origDy) {
        double dx = l->x2 - l->x1, dy = l->y2 - l->y1;
        double origAng = std::atan2(origDy, origDx), newAng = std::atan2(dy, dx);
        return std::fabs(std::remainder(newAng - origAng, 2.0 * M_PI)) * 180.0 / M_PI;
    };
    // Sıra 1: h önce seçildi.
    {
        ShapeBox box;
        auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
        auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
        check(box.addAngle(h, v, CMC_GRIP, 60.0f), "h,v sırasıyla açı kurulmalı");
        check(approx(h->x2 - h->x1, 100.0, 0.5) && approx(h->y2 - h->y1, 0.0, 0.5),
              "Referans olan çizgi HİÇ dönmemeli");
        double swing = smallestSwing(v, 0, 100);
        check(swing < 45.0, "Dönen çizginin sapması KÜÇÜK (en az hareket) olmalı, büyük sıçrama OLMAMALI");
    }
    // Sıra 2: v önce seçildi (TERS sıra) — AYNI küçüklükte bir dönüş üretmeli,
    // sonuç SIRAYA BAĞLI OLMAMALI (asıl regresyon buydu).
    {
        ShapeBox box;
        auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
        auto* v = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
        check(box.addAngle(v, h, CMC_GRIP, 60.0f), "v,h sırasıyla açı kurulmalı");
        double swingH = smallestSwing(h, 100, 0);
        double swingV = smallestSwing(v, 0, 100);
        // Bu sefer h döner (v referans) — ama YİNE küçük bir sapma olmalı, 150°'lik
        // sıçrama OLMAMALI (eski hatanın birebir tekrarı).
        check(swingH < 45.0 || swingV < 45.0,
              "Hangi çizgi dönerse dönsün, sapma KÜÇÜK olmalı — sıra BÜYÜK sıçrama üretmemeli");
    }
}

// ── 2026-08-22'de bildirilen "orijin+eksen kısıtlı çizgide ölçü" hataları ──────

// Bir çizginin KENDİ iki ucu arasına Yatay/Dikey/Düz mesafe verilebilmeli.
// Eskiden addDistance `a == b` ile TÜM aynı-şekil çiftlerini reddediyordu — oysa
// handleDimensionPairMode bu seçime izin veriyor, yani kullanıcı ölçüyü giriyor,
// hiçbir uyarı çıkmıyor ve hiçbir şey olmuyordu.
static void test_distance_between_own_endpoints() {
    printf("test_distance_between_own_endpoints\n");
    {
        ShapeBox box;
        auto* l = box.create_line(10, 20, 130, 60, 2.0f, 1, 1, 1);
        check(box.addDistance(l, START_POINT, l, END_POINT, GC_DISTANCE_H, 100.0f),
              "Aynı çizginin iki ucu arasına Yatay Mesafe verilebilmeli");
        check(approx(std::fabs(l->x2 - l->x1), 100.0, 0.5), "Yatay mesafe 100 olmalı");
    }
    {
        ShapeBox box;
        auto* l = box.create_line(10, 20, 130, 60, 2.0f, 1, 1, 1);
        check(box.addDistance(l, START_POINT, l, END_POINT, GC_DISTANCE_V, 70.0f),
              "Aynı çizginin iki ucu arasına Dikey Mesafe verilebilmeli");
        check(approx(std::fabs(l->y2 - l->y1), 70.0, 0.5), "Dikey mesafe 70 olmalı");
    }
    {   // Aynı ŞEKLİN aynı GRİP'i hâlâ reddedilmeli (mesafe her zaman 0)
        ShapeBox box;
        auto* l = box.create_line(10, 20, 130, 60, 2.0f, 1, 1, 1);
        check(!box.addDistance(l, START_POINT, l, START_POINT, GC_DISTANCE_H, 50.0f),
              "Noktanın kendisiyle mesafesi reddedilmeli");
        check(box.geometricConstraints.empty(), "Reddedilen kısıtlama listede kalmamalı");
    }
}

// Kullanıcının bildirdiği tam senaryo: başlangıç orijine, bitiş yatay eksene
// çakışık bir çizgiye Yatay Mesafe (sonra Uzunluk) verilebilmeli.
static void test_origin_axis_pinned_line_accepts_dimensions() {
    printf("test_origin_axis_pinned_line_accepts_dimensions\n");
    ShapeBox box;
    auto* l = box.create_line(20, 30, 140, 55, 2.0f, 1, 1, 1);
    box.addCoincidentToAxis(CMC_ORIGIN, l, START_POINT);
    box.addCoincidentToAxis(CMC_AXIS_X, l, END_POINT);
    check(box.addDistance(l, START_POINT, l, END_POINT, GC_DISTANCE_H, 100.0f),
          "Orijin+eksen kısıtlı çizgiye Yatay Mesafe verilebilmeli");
    check(approx(lineLen(l), 100.0, 0.5), "Çizgi 100 birim olmalı");
    check(approx(l->x1, 0.0, 0.5) && approx(l->y1, 0.0, 0.5), "Başlangıç orijinde kalmalı");
    check(approx(l->y2, 0.0, 0.5), "Bitiş yatay eksende kalmalı");
    // 100 birim Yatay Mesafe VARKEN 60 birim Uzunluk gerçek bir çelişkidir
    // (çizgi eksene paralel: uzunluk = yatay mesafe) — reddedilmesi DOĞRU.
    check(!box.addLength(l, 60.0f), "Yatay mesafe 100 iken Uzunluk 60 reddedilmeli");

    // Aynı kısıtlı çizgiye (mesafe ölçüsü olmadan) serbest Uzunluk verilebilmeli
    ShapeBox box2;
    auto* m = box2.create_line(20, 30, 140, 55, 2.0f, 1, 1, 1);
    box2.addCoincidentToAxis(CMC_ORIGIN, m, START_POINT);
    box2.addCoincidentToAxis(CMC_AXIS_X, m, END_POINT);
    check(box2.addLength(m, 60.0f), "Orijin+eksen kısıtlı çizgiye Uzunluk verilebilmeli");
    check(approx(lineLen(m), 60.0, 0.5), "Uzunluk 60 olmalı");
    check(box2.geometricConstraints.size() == 1,
          "Uzunluk kısıtlaması listede DURMALI (yoksa ölçü ekranda çizilmez)");
}

// Çökme bariyeri, boyu DOĞRUDAN ölçüyle belirlenen çizgileri kısıtlamamalı:
// 140 birimlik bir çizgiye 5 birim Uzunluk vermek meşru bir istektir (bariyerin
// oranı 1/20 olduğu için eskiden "çelişki" diye reddediliyordu — regresyon).
static void test_explicit_length_beats_collapse_barrier() {
    printf("test_explicit_length_beats_collapse_barrier\n");
    {
        ShapeBox box;
        auto* l = box.create_line(0, 0, 140, 0, 2.0f, 1, 1, 1);
        check(box.addLength(l, 5.0f), "140 birimlik çizgiye 5 birim Uzunluk verilebilmeli");
        check(approx(lineLen(l), 5.0, 0.2), "Uzunluk gerçekten 5 olmalı");
    }
    {   // Aynı muafiyet mesafe ölçüsü için de geçerli
        ShapeBox box;
        auto* l = box.create_line(0, 0, 140, 0, 2.0f, 1, 1, 1);
        check(box.addDistance(l, START_POINT, l, END_POINT, GC_DISTANCE_H, 4.0f),
              "140 birimlik çizgiye 4 birim Yatay Mesafe verilebilmeli");
        check(approx(std::fabs(l->x2 - l->x1), 4.0, 0.2), "Yatay mesafe 4 olmalı");
    }
    {   // Ölçüsü OLMAYAN çizgide bariyer hâlâ görevde
        ShapeBox box;
        auto* l = box.create_line(0, 0, 140, 0, 2.0f, 1, 1, 1);
        box.addCoincidentToAxis(CMC_ORIGIN, l, START_POINT);
        box.addCoincidentToAxis(CMC_AXIS_X, l, END_POINT);
        check(box.addVertical(l) == false || lineLen(l) > 7.0,
              "Ölçüsüz çizgi çözülemeyen kısıtlamada sıfıra ÇÖKMEMELİ");
    }
}

// ── Eksene mesafe ölçüsü (2026-08-22, kullanıcı isteği) ──────────────────────
// Bir noktanın X/Y eksenine olan mesafesi: eksen bir ŞEKİL değil, sonsuz bir referans
// doğrusu — shapeB nullptr kalır, hangi eksen olduğunu gc.axisRef taşır.
static void test_distance_to_axis() {
    printf("test_distance_to_axis\n");
    {   // X eksenine DİKEY mesafe: |y| = value, x'e dokunulmamalı
        ShapeBox box;
        auto* p = box.create_point(30, 40, 1, 1, 1, 5);
        check(box.addDistance(p, BODY_POINT, nullptr, NONE, GC_DISTANCE_V, 25.0f, CMC_AXIS_X),
              "X eksenine dikey mesafe eklenebilmeli");
        check(approx(std::fabs(p->y), 25.0, 0.5), "Nokta X ekseninden 25 birim uzakta olmalı");
        check(approx(p->x, 30.0, 0.5), "X koordinatı değişmemeli (eksen sonsuz doğru)");
    }
    {   // Y eksenine YATAY mesafe
        ShapeBox box;
        auto* p = box.create_point(30, 40, 1, 1, 1, 5);
        check(box.addDistance(p, BODY_POINT, nullptr, NONE, GC_DISTANCE_H, 12.0f, CMC_AXIS_Y),
              "Y eksenine yatay mesafe eklenebilmeli");
        check(approx(std::fabs(p->x), 12.0, 0.5), "Nokta Y ekseninden 12 birim uzakta olmalı");
        check(approx(p->y, 40.0, 0.5), "Y koordinatı değişmemeli");
    }
    {   // DIRECT = eksene DİK mesafe (ayrı bir yön ayrımına gerek yok)
        ShapeBox box;
        auto* p = box.create_point(30, 40, 1, 1, 1, 5);
        check(box.addDistance(p, BODY_POINT, nullptr, NONE, GC_DISTANCE_DIRECT, 8.0f, CMC_AXIS_X),
              "X eksenine düz (dik) mesafe eklenebilmeli");
        check(approx(std::fabs(p->y), 8.0, 0.5), "Dik mesafe X ekseninde |y| demektir");
    }
    {   // Çizgi ucu da ölçülebilmeli, çizginin ÖTEKİ ucu serbest kalmalı
        ShapeBox box;
        auto* l = box.create_line(0, 0, 100, 60, 2.0f, 1, 1, 1);
        check(box.addDistance(l, END_POINT, nullptr, NONE, GC_DISTANCE_V, 20.0f, CMC_AXIS_X),
              "Çizgi ucuna X eksenine mesafe verilebilmeli");
        check(approx(std::fabs(l->y2), 20.0, 0.5), "Uç X ekseninden 20 birim uzakta olmalı");
    }
}

// Tanımsız kombinasyonlar reddedilmeli: bir noktanın X eksenine YATAY mesafesi yoktur
// (nokta eksen boyunca serbestçe kayar), Y eksenine DİKEY mesafesi de öyle.
static void test_distance_to_axis_rejects_degenerate() {
    printf("test_distance_to_axis_rejects_degenerate\n");
    ShapeBox box;
    auto* p = box.create_point(30, 40, 1, 1, 1, 5);
    check(!box.addDistance(p, BODY_POINT, nullptr, NONE, GC_DISTANCE_H, 25.0f, CMC_AXIS_X),
          "X eksenine YATAY mesafe reddedilmeli");
    check(!box.consumeConstraintWarning().empty(), "Red bir uyarı mesajı bırakmalı");
    check(!box.addDistance(p, BODY_POINT, nullptr, NONE, GC_DISTANCE_V, 25.0f, CMC_AXIS_Y),
          "Y eksenine DİKEY mesafe reddedilmeli");
    check(box.geometricConstraints.empty(), "Reddedilen ölçüler listede kalmamalı");
    // Eksen referansı verilirken gerçek bir şekil ikinci taraf olamaz
    auto* q = box.create_point(10, 10, 1, 1, 1, 5);
    check(!box.addDistance(p, BODY_POINT, q, BODY_POINT, GC_DISTANCE_V, 25.0f, CMC_AXIS_X),
          "Eksen referansı + gerçek şekil birlikte reddedilmeli");
}

// Aynı nokta için aynı eksene yeni bir ölçü YERİNE GEÇMELİ, ama ORİJİNE ve ÖTEKİ eksene
// verilen ölçüler ayrı kısıtlamalardır (kimlik: şekil + grip + referans).
static void test_distance_to_axis_identity() {
    printf("test_distance_to_axis_identity\n");
    ShapeBox box;
    auto* p = box.create_point(30, 40, 1, 1, 1, 5);
    check(box.addDistance(p, BODY_POINT, nullptr, NONE, GC_DISTANCE_V, 25.0f, CMC_AXIS_X), "1. ölçü");
    check(box.addDistance(p, BODY_POINT, nullptr, NONE, GC_DISTANCE_H, 12.0f, CMC_AXIS_Y), "2. ölçü");
    check(box.geometricConstraints.size() == 2, "İki eksen ölçüsü ayrı ayrı durmalı");
    check(approx(std::fabs(p->x), 12.0, 0.5) && approx(std::fabs(p->y), 25.0, 0.5),
          "İki eksen ölçüsü birlikte noktanın koordinatını belirler");
    // Aynı eksene ikinci kez ölçü: değeri GÜNCELLE, yeni kayıt EKLEME
    check(box.addDistance(p, BODY_POINT, nullptr, NONE, GC_DISTANCE_V, 33.0f, CMC_AXIS_X), "3. ölçü (güncelleme)");
    check(box.geometricConstraints.size() == 2, "Aynı eksene ikinci ölçü YERİNE GEÇMELİ");
    check(approx(std::fabs(p->y), 33.0, 0.5), "Güncellenen değer uygulanmalı");
    // Orijine mesafe AYRI bir kısıtlamadır (yukarıdaki kutuda x ve y zaten sabitlenmiş
    // olduğu için üçüncü bir ölçü çelişirdi — ayrı kutuda, çelişmeyen değerle ölçülür)
    ShapeBox box2;
    auto* q = box2.create_point(30, 40, 1, 1, 1, 5);
    check(box2.addDistance(q, BODY_POINT, nullptr, NONE, GC_DISTANCE_V, 25.0f, CMC_AXIS_X),
          "X eksenine ölçü");
    check(box2.addDistance(q, BODY_POINT, nullptr, NONE, GC_DISTANCE_DIRECT, 40.0f, CMC_ORIGIN),
          "Orijine mesafe ayrıca eklenebilmeli");
    check(box2.geometricConstraints.size() == 2, "Orijin ölçüsü eksen ölçüsünün yerine GEÇMEMELİ");
    check(approx(std::fabs(q->y), 25.0, 0.5), "Eksen ölçüsü korunmalı");
    check(approx(std::sqrt((double)q->x*q->x + (double)q->y*q->y), 40.0, 0.5),
          "Orijine mesafe de sağlanmalı");
}

// Eksen ölçüsü kaydet/yükle sonrası korunmalı (axisRef JSON'a yazılmazsa ölçü
// sessizce "orijine mesafe"ye dönerdi — şekil yerinden oynardı).
static void test_distance_to_axis_save_load() {
    printf("test_distance_to_axis_save_load\n");
    ShapeBox box;
    auto* p = box.create_point(30, 40, 1, 1, 1, 5);
    box.addDistance(p, BODY_POINT, nullptr, NONE, GC_DISTANCE_V, 25.0f, CMC_AXIS_X);
    std::string data = box.save();

    ShapeBox box2;
    check(box2.load(data), "Yükleme başarılı olmalı");
    check(box2.geometricConstraints.size() == 1, "Ölçü yüklenmeli");
    check(box2.geometricConstraints[0].axisRef == CMC_AXIS_X, "Eksen referansı korunmalı");
    check(box2.geometricConstraints[0].shapeB == nullptr, "Eksen ölçüsünde shapeB nullptr olmalı");
}

// ── Sürüklemenin ikinci fazı (2026-08-22, kullanıcı bildirdi) ────────────────
// "Bir noktaya iki eksene de mesafe ölçüsü verdim, sonra noktayı taşıdım; nokta
// taşındı, kısıtlanması gerekiyordu." Kök neden: sürüklenen şeklin TÜM kanalları
// donuyordu, tek başına bir noktada bilinmeyen sayısı 0 oluyordu ve solveConstraints
// bunu "residual 0 = her şey yolunda" diye raporluyordu.
static void test_dimensioned_point_cannot_be_dragged_away() {
    printf("test_dimensioned_point_cannot_be_dragged_away\n");
    ShapeBox box;
    auto* p = box.create_point(30, 40, 1, 1, 1, 5);
    check(box.addDistance(p, BODY_POINT, nullptr, NONE, GC_DISTANCE_H, 30.0f, CMC_AXIS_Y), "Y eksenine ölçü");
    check(box.addDistance(p, BODY_POINT, nullptr, NONE, GC_DISTANCE_V, 40.0f, CMC_AXIS_X), "X eksenine ölçü");

    // `simulateGripDrag` çağıran tarafı (ModeDispatcher::processPendingUpdates)
    // taklit eder: kare reddedilirse jesti GERİ ALIR. Bu nokta iki ölçüyle TAM
    // KISITLI olduğu için kare zaten hiç çözülmeden reddedilir — bkz.
    // test_axis_pin_plus_distance_to_fixed_point_reverts'teki sözleşme notu.
    check(!simulateGripDrag(box, p, BODY_POINT, 90.0f, 15.0f),
          "Tam kısıtlı nokta sürüklenememeli");
    check(approx(p->x, 30.0, 0.5) && approx(p->y, 40.0, 0.5),
          "İki eksene de ölçüsü olan nokta KIPIRDAMAMALI (tam kısıtlı)");
    check(box.consumeConstraintWarning().empty(),
          "Reddedilen kare sahte bir çelişki uyarısı bırakmamalı");
}

// Kısmen kısıtlı şekil, kalan serbestlik yönünde KAYMALI (kilitlenmemeli).
static void test_partially_dimensioned_point_slides() {
    printf("test_partially_dimensioned_point_slides\n");
    {   // Sadece X eksenine mesafe: y kilitli, x parmağı takip eder
        ShapeBox box;
        auto* p = box.create_point(30, 40, 1, 1, 1, 5);
        check(box.addDistance(p, BODY_POINT, nullptr, NONE, GC_DISTANCE_V, 40.0f, CMC_AXIS_X), "X eksenine ölçü");
        p->updateFromGrip(BODY_POINT, 90, 15, 0, 0);
        check(box.enforceConstraintsStrict(p, BODY_POINT), "Sürükleme kabul edilmeli");
        check(approx(p->y, 40.0, 0.5), "Ölçülen mesafe korunmalı");
        check(p->x > 60.0, "Nokta serbest yönde (yatayda) parmağa doğru KAYMALI");
    }
    {   // Orijine düz mesafe: nokta çember üzerinde kayar
        ShapeBox box;
        auto* p = box.create_point(30, 40, 1, 1, 1, 5); // orijinden 50 birim
        check(box.addDistance(p, BODY_POINT, nullptr, NONE, GC_DISTANCE_DIRECT, 50.0f, CMC_ORIGIN),
              "Orijine mesafe");
        p->updateFromGrip(BODY_POINT, 90, 15, 0, 0);
        check(box.enforceConstraintsStrict(p, BODY_POINT), "Sürükleme kabul edilmeli");
        check(approx(std::sqrt((double)p->x*p->x + (double)p->y*p->y), 50.0, 0.5),
              "Nokta 50 birimlik çember ÜZERİNDE kalmalı");
        check(p->x > 40.0 && p->y < 30.0, "Çember üzerinde parmağa doğru kaymalı");
    }
}

// Shape::isFullyConstrained bayrağı — FreeCAD tarzı yeşil/gri renklendirme bunu okuyor.
// ConstraintSolver::updateFullyConstrainedFlags() bağlı bileşen başına Jacobian rank'ine
// bakıyor; burada rank hesabının doğru DOF sayısı verdiğini doğruluyoruz.
static void test_fully_constrained_flags() {
    printf("test_fully_constrained_flags\n");
    ShapeBox box;

    auto* free_l = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    box.pushState();
    check(!free_l->isFullyConstrained, "Kısıtlamasız çizgi tam kısıtlı olmamalı");

    auto* pt = box.create_point(30, 40, 1, 1, 1, 2.0f);
    box.addCoincidentToAxis(CMC_ORIGIN, pt, BODY_POINT); // 2 kanal, 2 denklem
    box.pushState();
    check(pt->isFullyConstrained, "Orijine pinlenmiş nokta tam kısıtlı olmalı");

    auto* l = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    box.addCoincidentToAxis(CMC_ORIGIN, l, START_POINT); // 2 denklem
    box.addHorizontal(l);                                 // +1 denklem (3/4 kanal)
    box.pushState();
    check(!l->isFullyConstrained, "Orijin+Yatay ile çizgi tam kısıtlı olmamalı (uzunluk serbest)");

    check(box.addLength(l, 100.0f), "addLength başarılı dönmeli"); // +1 denklem (4/4 kanal)
    box.pushState();
    check(l->isFullyConstrained, "Orijin+Yatay+Uzunluk ile çizgi tam kısıtlı olmalı");

    int lengthIdx = -1;
    for (size_t i = 0; i < box.geometricConstraints.size(); ++i)
        if (box.geometricConstraints[i].type == GC_LENGTH && box.geometricConstraints[i].shape == l)
            lengthIdx = (int)i;
    check(lengthIdx >= 0, "Uzunluk kısıtlaması listede bulunmalı");
    check(box.removeGeometricConstraintAt(lengthIdx), "Kısıtlama silme başarılı dönmeli");
    box.pushState();
    check(!l->isFullyConstrained, "Uzunluk kısıtlaması kaldırılınca çizgi tekrar tam kısıtlı olmamalı");

    // Ayrık bileşenler birbirini etkilememeli
    check(pt->isFullyConstrained, "Başka bir bileşendeki değişiklik pt'yi etkilememeli");
    check(!free_l->isFullyConstrained, "Başka bir bileşendeki değişiklik free_l'yi etkilememeli");
}

static void test_fully_constrained_survives_undo_redo() {
    printf("test_fully_constrained_survives_undo_redo\n");
    ShapeBox box;
    box.pushState(); // taban (boş)
    auto* l = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    box.addCoincidentToAxis(CMC_ORIGIN, l, START_POINT); // içeride pushState çağırır
    box.addHorizontal(l);
    box.addLength(l, 100.0f);
    box.pushState(); // tam kısıtlı final durum
    check(l->isFullyConstrained, "Tam kısıtlı hale gelmeli (undo öncesi)");

    box.undo(); // addHorizontal/addLength öncesine (sadece orijin pini) döner
    auto* lAfterUndo = dynamic_cast<Line*>(box.shapes.empty() ? nullptr : box.shapes[0]);
    check(lAfterUndo != nullptr, "Undo sonrası çizgi hâlâ var olmalı");
    check(lAfterUndo && !lAfterUndo->isFullyConstrained,
          "Undo sonrası (sadece orijin pini) tam kısıtlı OLMAMALI");

    box.redo(); // Yatay+Uzunluk geri gelir
    auto* lAfterRedo = dynamic_cast<Line*>(box.shapes.empty() ? nullptr : box.shapes[0]);
    check(lAfterRedo != nullptr, "Redo sonrası çizgi hâlâ var olmalı");
    check(lAfterRedo && lAfterRedo->isFullyConstrained,
          "Redo sonrası tam kısıtlı bayrağı yeniden hesaplanmalı");
}

// Bacağa Uzunluk vermek yüksekliği KİLİTLER: yükseklik = boy * sin(60°).
static void test_leg_length_dimension_drives_profile_height() {
    printf("test_leg_length_dimension_drives_profile_height\n");
    ShapeBox box;
    RailProfile p = buildRailProfile(box, true);
    check(box.addLength(p.l2, 20.0f), "Bacağa uzunluk ölçüsü verilebilmeli");
    box.consumeConstraintWarning();

    check(approx(lineLen(p.l2), 20.0, 0.1), "Bacak istenen boya inmeli");
    check(approx(p.t->y1 - p.h->y1, 20.0 * std::sin(60.0 * M_PI / 180.0), 0.1),
          "Yükseklik boy*sin(60°) olmalı");
    checkProfileIntact(box, p, 100.0, "bacak ölçüsü");
}

// GERÇEK ÇELİŞKİ: yükseklik bacak boyuyla ZATEN belirlenmişken üstüne çelişen bir
// Dikey Mesafe istenirse TEMİZ reddedilmeli — kısıt listesi büyümemeli ve geometri
// ZERRE kadar oynamamalı. (Ölçüldü: sapma tam 0.000000.)
static void test_conflicting_height_dimension_rejected_without_touching_geometry() {
    printf("test_conflicting_height_dimension_rejected_without_touching_geometry\n");
    ShapeBox box;
    RailProfile p = buildRailProfile(box, true);
    double leg = lineLen(p.l2);
    check(box.addLength(p.l2, (float)leg), "Tutarlı bacak ölçüsü kabul edilmeli");
    box.consumeConstraintWarning();

    int gcBefore = (int)box.geometricConstraints.size();
    std::vector<double> before = sketchSnapshot(box);

    check(!box.addDistance(p.t, START_POINT, p.h, START_POINT, GC_DISTANCE_V, 200.0f),
          "Çelişen yükseklik ölçüsü REDDEDİLMELİ");
    check(!box.consumeConstraintWarning().empty(), "Açıklayıcı bir mesaj verilmeli");
    check((int)box.geometricConstraints.size() == gcBefore,
          "Reddedilen kısıt listede İZ BIRAKMAMALI");
    check(snapshotDiff(before, sketchSnapshot(box)) < 1e-6,
          "Reddedilen ölçü geometriyi HİÇ oynatmamalı");
    checkProfileIntact(box, p, 100.0, "red sonrası");
}

// Ölçü DEĞİŞTİRME: yüksekliği dikey mesafeyle kilitle, sonra 120'ye çıkar —
// bacak boyu ona göre uzamalı (120/sin60°), açılar ve üst uzunluk durmalı.
static void test_height_dimension_can_be_changed_and_legs_follow() {
    printf("test_height_dimension_can_be_changed_and_legs_follow\n");
    ShapeBox box;
    RailProfile p = buildRailProfile(box, true);
    double h0 = p.t->y1 - p.h->y1;
    check(box.addDistance(p.t, START_POINT, p.h, START_POINT, GC_DISTANCE_V, (float)h0),
          "Tutarlı yükseklik ölçüsü kabul edilmeli");
    box.consumeConstraintWarning();

    int idx = -1;
    for (int i = 0; i < (int)box.geometricConstraints.size(); i++)
        if (box.geometricConstraints[i].type == GC_DISTANCE_V) idx = i;
    check(idx >= 0, "Yükseklik ölçüsü bulunmalı");
    check(box.removeGeometricConstraintAt(idx), "Ölçü kaldırılabilmeli");
    box.consumeConstraintWarning();
    check(box.addDistance(p.t, START_POINT, p.h, START_POINT, GC_DISTANCE_V, 120.0f),
          "Yeni yükseklik verilebilmeli");
    box.consumeConstraintWarning();

    check(approx(p.t->y1 - p.h->y1, 120.0, 0.15), "Yükseklik yeni ölçüye gitmeli");
    check(approx(lineLen(p.l2), 120.0 / std::sin(60.0 * M_PI / 180.0), 0.5),
          "Bacak boyu yeni yüksekliğe uymalı");
    checkProfileIntact(box, p, 100.0, "yükseklik değişimi");
}

// Üst uzunluk ölçüsünü 100 → 160 yap: profil genişler, geri kalan her şey durur.
static void test_top_length_dimension_can_be_changed() {
    printf("test_top_length_dimension_can_be_changed\n");
    ShapeBox box;
    RailProfile p = buildRailProfile(box, true);
    int idx = -1;
    for (int i = 0; i < (int)box.geometricConstraints.size(); i++)
        if (box.geometricConstraints[i].type == GC_LENGTH && box.geometricConstraints[i].shape == p.t) idx = i;
    check(idx >= 0, "Üst uzunluk ölçüsü bulunmalı");
    check(box.removeGeometricConstraintAt(idx), "Ölçü kaldırılabilmeli");
    box.consumeConstraintWarning();
    check(box.addLength(p.t, 160.0f), "Yeni üst uzunluk verilebilmeli");
    box.consumeConstraintWarning();
    checkProfileIntact(box, p, 160.0, "üst uzunluk değişimi");
}

// Erken-çıkış hatasının GENEL biçimi: büyük bağlı bir bileşende ölçü, çelişki
// eşiğinin (1.0) altına düşer düşmez DEĞİL, YAKINSAYANA kadar sürülmeli.
static void test_dimension_on_large_component_settles_below_threshold() {
    printf("test_dimension_on_large_component_settles_below_threshold\n");
    ShapeBox box;
    HexScene h = buildHexPinnedAtOrigin(box);
    box.addHorizontal(h.top);    box.consumeConstraintWarning();
    box.addHorizontal(h.bottom); box.consumeConstraintWarning();
    // Art arda üç FARKLI değer: her biri tek başına TAM oturmalı (biriken sapma YOK).
    const float targets[3] = { 26.8f, 60.0f, 12.5f };
    for (float t : targets) {
        check(box.addDistance(h.top, h.topGrip, h.bottom, h.botGrip, GC_DISTANCE_V, t, CMC_GRIP),
              "Ölçü kabul edilmeli");
        box.consumeConstraintWarning();
        check(approx(hexMeasuredV(h), t, 0.01), "Her yeni ölçü TAM oturmalı");
        check(approx(h.circle->radius, t / std::sqrt(3.0), 0.01), "Yarıçap her seferinde ölçüyle uyumlu olmalı");
    }
}

// ═══════════════════════════════════════════════════════════════════════════
// "YENİDEN HESAPLA" (2026-09-01, kullanıcı isteği)
//
// Kullanıcı: *"Menü tuşuna 'Yeniden hesapla' gibi bir buton eklesek, bu butona
// tıkladığımızda sahnedeki tüm kısıtları yeniden hesaplasa."*
//
// Gerekçesi belgeli bir sınır: her sürükleme karesi TEK bir LM çağrısı koşturur, büyük
// bağlı bileşenlerde bu tam yakınsamaz ve küçük artıklar kalır (ray profilinde rayın
// yatayIığı ≤ 0.11 sürükleniyor — bkz. checkProfileIntact'in tolerans gerekçesi).
// `recalculateAll` her bağlı bileşeni kendi doğal yakınsamasına kadar sürer.
// Kısıtlama EKLEMEZ/KALDIRMAZ ve hiçbir şeyi REDDETMEZ.

static void test_recalculate_all_clears_drag_residue() {
    printf("test_recalculate_all_clears_drag_residue\n");
    ShapeBox box;
    RailProfile p = buildRailProfile(box, /*anchorRail=*/true);
    box.pushState();

    DeviceDrag d = deviceDragBegin(box, p.t, BODY_LINE, p.t->x1, p.t->y1);
    for (int k = 1; k <= 20; k++) deviceDragFrame(d, p.t->x1 + 2.0f, p.t->y1 + 3.0f);
    double railTiltBefore = std::fabs(p.h->y2 - p.h->y1);
    double footBefore     = perpDist(p.l2->x2, p.l2->y2, p.h);
    // 2026-11-14 (43. teknik resim): sürükleme artık cilalanıyor, artık BIRAKMIYOR (eskiden ray eğimi /
    // ayak açıklığı > 1e-4 kalıyor ve bu test onu Yeniden Hesapla'nın temizlediğini ölçüyordu).
    check(railTiltBefore < 1e-6 && footBefore < 1e-6, "Sürükleme artık BIRAKMAMALI");

    box.recalculateAll();
    check(std::fabs(p.h->y2 - p.h->y1) <= railTiltBefore + 1e-9, "Ray eğimi ARTMAMALI");
    check(std::fabs(p.h->y2 - p.h->y1) < 1e-3, "Yeniden hesaplama sonrası ray TAM yatay olmalı");
    check(perpDist(p.l2->x2, p.l2->y2, p.h) < 1e-3, "Sol ayak TAM rayda olmalı");
    check(perpDist(p.l3->x2, p.l3->y2, p.h) < 1e-3, "Sağ ayak TAM rayda olmalı");
    check(approx(lineLen(p.t), 100.0, 1e-2), "Üst uzunluk ölçüsü TAM oturmalı");
    check(approx(dirAngleDeg(p.h, p.l2), 120.0, 1e-2), "Sol bacak açısı TAM oturmalı");
}

// Hiçbir şeyi BOZMAMALI: tam kısıtlı sahne bit bit aynı kalmalı.
static void test_recalculate_all_is_a_noop_on_a_settled_scene() {
    printf("test_recalculate_all_is_a_noop_on_a_settled_scene\n");
    ShapeBox box;
    HexScene h = buildUserFullyConstrainedHex(box);
    std::vector<double> before = sketchSnapshot(box);
    box.recalculateAll();
    check(snapshotDiff(before, sketchSnapshot(box)) < 1e-6,
          "Zaten oturmuş sahne yeniden hesaplamayla DEĞİŞMEMELİ");
    check(approx(hexMeasuredV(h), 26.8, 1e-2), "Ölçü korunmalı");
    // Bayrakları da tazelemeli — renk göstergesi güncel kalsın.
    int green = 0;
    for (Shape* sh : box.shapes) if (sh->isFullyConstrained) green++;
    check(green == (int)box.shapes.size(), "Tam kısıtlılık bayrakları korunmalı/tazelenmeli");
}

// Kısıtlama SAYISINI değiştirmemeli ve çelişkili bir sahnede bile ÇÖKMEMELİ /
// geometriyi geri sarmamalı (kullanıcı "elden geldiğince otursun" bekler).
static void test_recalculate_all_adds_no_constraints_and_survives_conflict() {
    printf("test_recalculate_all_adds_no_constraints_and_survives_conflict\n");
    ShapeBox box;
    auto* a = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* b = box.create_line(100, 0, 100, 80, 2.0f, 1, 1, 1);
    box.addCoincident(a, END_POINT, b, START_POINT); box.consumeConstraintWarning();
    box.addHorizontal(a); box.consumeConstraintWarning();
    box.addLength(a, 60.0f); box.consumeConstraintWarning();
    int gc0 = (int)box.geometricConstraints.size();
    int cg0 = (int)box.coincidentGroups.size();
    int sh0 = (int)box.shapes.size();

    box.recalculateAll();
    check((int)box.geometricConstraints.size() == gc0, "Kısıtlama SAYISI değişmemeli");
    check((int)box.coincidentGroups.size() == cg0, "Çakışıklık grupları değişmemeli");
    check((int)box.shapes.size() == sh0, "Şekil sayısı değişmemeli");
    check(approx(lineLen(a), 60.0, 1e-2), "Ölçü TAM oturmalı");
    check(std::hypot(a->x2 - b->x1, a->y2 - b->y1) < 1e-3, "Eklem kapalı kalmalı");
    check(box.consumeConstraintWarning().empty(), "Uyarı BIRAKMAMALI");

    // Şimdi gerçek bir çelişki kur (aynı çizgiye ikinci, çakışan uzunluk mümkün değil —
    // bunun yerine iki uca AYRI sabit noktalar): recalculateAll çökmemeli.
    box.addFixedPoint(a, START_POINT, 0.0f, 0.0f);  box.consumeConstraintWarning();
    box.addFixedPoint(a, END_POINT, 200.0f, 0.0f);  box.consumeConstraintWarning();
    box.recalculateAll();
    check(lineLen(a) > 1.0, "Çelişkide bile şekil ÇÖKMEMELİ");
    check((int)box.shapes.size() == sh0, "Çelişki şekil silmemeli");
}

// Aynı ayrımın daha küçük hali: bir uçtan çakışık iki çizgi, biri ölçülerle kilitli.
static void test_fully_constrained_flag_is_per_shape_not_per_component() {
    printf("test_fully_constrained_flag_is_per_shape_not_per_component\n");
    ShapeBox box;
    auto* locked = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    box.addHorizontal(locked);                                  box.consumeConstraintWarning();
    box.addLength(locked, 50.0f);                               box.consumeConstraintWarning();
    box.addFixedPoint(locked, START_POINT, 0.0f, 0.0f);         box.consumeConstraintWarning();
    auto* loose = box.create_line(50, 0, 90, 40, 2.0f, 1, 1, 1);
    box.addCoincident(locked, END_POINT, loose, START_POINT);   box.consumeConstraintWarning();
    box.pushState();
    ConstraintSolver::updateFullyConstrainedFlags(&box);

    check(locked->isFullyConstrained, "Ölçüleri kilitli çizgi TAM KISITLI olmalı");
    check(!loose->isFullyConstrained, "Serbest ucu olan çizgi tam kısıtlı OLMAMALI");

    // Kilitli çizgi sürüklenemez, serbest olan sürüklenebilir — aynı bileşende olsalar da.
    std::vector<double> before = sketchSnapshot(box);
    DeviceDrag d1 = deviceDragBegin(box, locked, BODY_LINE, locked->x1, locked->y1);
    for (int k = 1; k <= 15; k++) deviceDragFrame(d1, locked->x1 + 2.0f, locked->y1 + 2.0f);
    check(d1.rejected == 15, "Kilitli çizginin her karesi reddedilmeli");
    check(snapshotDiff(before, sketchSnapshot(box)) < 1e-9, "Hiçbir şey kıpırdamamalı");

    DeviceDrag d2 = deviceDragBegin(box, loose, END_POINT, loose->x2, loose->y2);
    for (int k = 1; k <= 15; k++) deviceDragFrame(d2, loose->x2 + 2.0f, loose->y2 + 1.0f);
    check(d2.rejected == 0, "Serbest çizgi sürüklenebilmeli");
    check(approx(lineLen(locked), 50.0, 1e-2), "Kilitli çizginin ölçüsü korunmalı");
    check(approx(locked->y1, locked->y2, 1e-3), "Kilitli çizgi yatay kalmalı");
}

// ═══════════════════════════════════════════════════════════════════════════
// MESAFE ÖLÇÜSÜ ARTIK TARAFI DA KORUYOR (2026-09-01, kullanıcı bildirdi)
//
// Kullanıcı: *"Orijine göre ya da eksene göre bir ölçü verdiğimde (x,y) konumu hem
// pozitif bölgede hem de negatif bölgede olabiliyor. Ölçü verdiğim ilk bölgeyi
// sürükleme ile bozabiliyorum. Çizime pozitif bölgede başladıysam ve ölçülerimi ona
// göre veriyorsam sürükleme ile bu bölgeden çıkmamam gerekir."*
//
// Kök neden: H/V residual'ları `fabs(ax-bx) - value` biçimindeydi — AYNADAKİ taraf da
// geçerli bir çözümdü. `GeometricConstraint::sideSign` ölçünün verildiği andaki işareti
// saklıyor ve residual `sideSign * diff - value` oluyor.
//
// TARAFI OLMAYAN durumlar bilinçli olarak DIŞARIDA: nokta-nokta düz mesafe ve ORİJİNE
// düz mesafe birer ÇEMBERDİR, "bölge" kavramı yoktur (aşağıda teste bağlı).
//
// TESTLER TEK BÜYÜK KARE İLE SÜRÜKLER — ÖNEMLİ. Küçük adımlarla (25 × 8 birim) belirti
// HİÇ ÇIKMIYOR: çözücü yerel bir yöntem, |x| residual'ının x=0'daki kırılmasını küçük
// adımlarla aşamıyor. Tek büyük kare (parmağın hızlı savrulması) ise karşı tarafta
// başlıyor ve oraya yakınsıyor — ölçüldü, düzeltme kapalıyken nokta +12 → -12.009,
// çizgi ucu +30 → -30.008. Ayırt edici olan tek şey budur; adım küçültülürse bu
// testler düzeltme OLMADAN da geçer ve hiçbir şey korumaz.

static void test_axis_distance_keeps_its_side_when_dragged() {
    printf("test_axis_distance_keeps_its_side_when_dragged\n");
    {   // Y eksenine YATAY mesafe, nokta POZİTİF tarafta
        ShapeBox box;
        auto* p = box.create_point(30, 40, 1, 1, 1, 5);
        check(box.addDistance(p, BODY_POINT, nullptr, NONE, GC_DISTANCE_H, 12.0f, CMC_AXIS_Y),
              "Y eksenine yatay mesafe eklenebilmeli");
        box.consumeConstraintWarning();
        check(approx(p->x, 12.0, 0.05), "Nokta POZİTİF tarafta 12'ye oturmalı");
        // Parmakla eksenin ÇOK ötesine, negatif bölgeye çekmeyi dene.
        DeviceDrag d = deviceDragBegin(box, p, BODY_POINT, p->x, p->y);
        deviceDragFrame(d, -200.0f, p->y);
        check(p->x > 0.0f, "Nokta POZİTİF bölgede kalmalı (eksenin ötesine geçmemeli)");
        check(approx(p->x, 12.0, 0.2), "Ölçü de korunmalı");
    }
    {   // Aynısı NEGATİF tarafta kurulunca orada kalmalı (işaret ezberlenmiyor, ÖLÇÜLÜYOR)
        ShapeBox box;
        auto* p = box.create_point(-30, 40, 1, 1, 1, 5);
        check(box.addDistance(p, BODY_POINT, nullptr, NONE, GC_DISTANCE_H, 12.0f, CMC_AXIS_Y),
              "Negatif tarafta da eklenebilmeli");
        box.consumeConstraintWarning();
        check(approx(p->x, -12.0, 0.05), "Nokta NEGATİF tarafta -12'ye oturmalı");
        DeviceDrag d = deviceDragBegin(box, p, BODY_POINT, p->x, p->y);
        deviceDragFrame(d, 200.0f, p->y);
        check(p->x < 0.0f, "Nokta NEGATİF bölgede kalmalı");
    }
    {   // X eksenine DİKEY mesafe
        ShapeBox box;
        auto* p = box.create_point(30, 40, 1, 1, 1, 5);
        check(box.addDistance(p, BODY_POINT, nullptr, NONE, GC_DISTANCE_V, 25.0f, CMC_AXIS_X),
              "X eksenine dikey mesafe eklenebilmeli");
        box.consumeConstraintWarning();
        check(approx(p->y, 25.0, 0.05), "Nokta üst yarıda 25'e oturmalı");
        DeviceDrag d = deviceDragBegin(box, p, BODY_POINT, p->x, p->y);
        deviceDragFrame(d, p->x, -200.0f);
        check(p->y > 0.0f, "Nokta ÜST yarıda kalmalı");
    }
    {   // EKSENE DİK (DIRECT) mesafe de tek bileşene indiği için TARAFI vardır
        ShapeBox box;
        auto* p = box.create_point(30, 40, 1, 1, 1, 5);
        check(box.addDistance(p, BODY_POINT, nullptr, NONE, GC_DISTANCE_DIRECT, 8.0f, CMC_AXIS_X),
              "X eksenine düz (dik) mesafe eklenebilmeli");
        box.consumeConstraintWarning();
        check(approx(p->y, 8.0, 0.05), "Üst yarıda 8'e oturmalı");
        DeviceDrag d = deviceDragBegin(box, p, BODY_POINT, p->x, p->y);
        deviceDragFrame(d, p->x, -200.0f);
        check(p->y > 0.0f, "ÜST yarıda kalmalı");
    }
}

// İKİ NOKTA arasındaki yatay/dikey mesafede de taraf korunur (şekil ters dönmesin).
// Kullanıcının cihazdaki sahnesi: YATAY kısıtlı bir çizginin BAŞLANGIÇ noktası ile
// Y ekseni arasına yatay mesafe; sonra çizgi GÖVDESİNDEN eksenin ötesine sürükleniyor.
static void test_line_dimensioned_to_axis_cannot_be_dragged_across() {
    printf("test_line_dimensioned_to_axis_cannot_be_dragged_across\n");
    ShapeBox box;
    auto* l = box.create_line(30, 10, 90, 10, 2.0f, 1, 1, 1);
    box.addHorizontal(l); box.consumeConstraintWarning();
    check(box.addDistance(l, START_POINT, nullptr, NONE, GC_DISTANCE_H, 30.0f, CMC_AXIS_Y),
          "Çizgi ucundan Y eksenine yatay mesafe eklenebilmeli");
    box.consumeConstraintWarning();
    check(approx(l->x1, 30.0, 0.05), "Uç POZİTİF tarafta 30'a oturmalı");
    DeviceDrag d = deviceDragBegin(box, l, BODY_LINE, l->x1, l->y1);
    deviceDragFrame(d, -200.0f, l->y1);
    check(l->x1 > 0.0f, "Çizginin ucu POZİTİF bölgede kalmalı");
    check(approx(l->x1, 30.0, 0.3), "Ölçü korunmalı");
}

static void test_point_pair_distance_keeps_its_side() {
    printf("test_point_pair_distance_keeps_its_side\n");
    ShapeBox box;
    auto* a = box.create_point(80, 10, 1, 1, 1, 5);
    auto* b = box.create_point(20, 10, 1, 1, 1, 5);
    check(box.addDistance(a, BODY_POINT, b, BODY_POINT, GC_DISTANCE_H, 60.0f, CMC_GRIP),
          "İki nokta arasına yatay mesafe eklenebilmeli");
    box.consumeConstraintWarning();
    check(a->x > b->x, "Başta a, b'nin SAĞINDA");
    DeviceDrag d = deviceDragBegin(box, a, BODY_POINT, a->x, a->y);
    deviceDragFrame(d, -200.0f, a->y);
    check(a->x > b->x, "a, b'nin SAĞINDA kalmalı (şekil ters dönmemeli)");
    // TEK büyük karede tolerans daha gevşek: her kare TEK bir LM çağrısı koşturuyor
    // (belgeli sınır) ve burada oturması için ikinci bir kare yok — ek geçişler artığı
    // kapatıyor.
    check(approx(std::fabs(a->x - b->x), 60.0, 1.0), "Ölçü yaklaşık korunmalı");
    for (int i = 0; i < 5; i++) { box.enforceConstraintsStrict(a, NONE); box.consumeConstraintWarning(); }
    check(approx(std::fabs(a->x - b->x), 60.0, 0.05), "Ek geçişler ölçüyü TAM oturtmalı");
    check(a->x > b->x, "Oturduktan sonra da a SAĞDA");
}

// Noktadan ÇİZGİYE dik mesafede de taraf korunur.
static void test_point_to_line_distance_keeps_its_side() {
    printf("test_point_to_line_distance_keeps_its_side\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    box.addHorizontal(l);                                box.consumeConstraintWarning();
    // Çizgi ÇİVİLENİR: yoksa çözücü ölçüyü çizgiyi noktayla birlikte aşağı taşıyarak da
    // sağlayabiliyor (meşru — çizginin konumu serbest) ve test bir şey ölçmemiş olurdu.
    box.addFixedPoint(l, START_POINT, 0.0f, 0.0f);       box.consumeConstraintWarning();
    auto* p = box.create_point(50, 30, 1, 1, 1, 5);
    check(box.addDistance(p, BODY_POINT, l, NONE, GC_DISTANCE_DIRECT, 20.0f, CMC_GRIP),
          "Noktadan çizgiye dik mesafe eklenebilmeli");
    box.consumeConstraintWarning();
    check(p->y > 0.0f, "Nokta çizginin ÜSTÜNDE olmalı");
    DeviceDrag d = deviceDragBegin(box, p, BODY_POINT, p->x, p->y);
    deviceDragFrame(d, p->x, -200.0f);
    check(approx(l->y1, 0.0, 0.05) && approx(l->y2, 0.0, 0.05), "Çizgi çivili kalmalı");
    check(p->y > 0.0f, "Nokta çizginin ÜSTÜNDE kalmalı (aşağı geçmemeli)");
    check(approx(perpDist(p->x, p->y, l), 20.0, 0.3), "Ölçü korunmalı");
}

// TARAFI OLMAYAN ölçüler etkilenmemeli: nokta-nokta düz mesafe ve ORİJİNE düz mesafe
// birer ÇEMBERDİR — nokta çember üzerinde serbestçe dolaşabilmeli.
static void test_radial_distances_have_no_side_and_stay_free() {
    printf("test_radial_distances_have_no_side_and_stay_free\n");
    {   // Orijine düz mesafe
        ShapeBox box;
        auto* p = box.create_point(50, 0, 1, 1, 1, 5);
        check(box.addDistance(p, BODY_POINT, nullptr, NONE, GC_DISTANCE_DIRECT, 50.0f, CMC_ORIGIN),
              "Orijine düz mesafe eklenebilmeli");
        box.consumeConstraintWarning();
        for (const auto& gc : box.geometricConstraints)
            check(gc.sideSign == 0.0f, "Orijine düz mesafede TARAF saklanmamalı");
        DeviceDrag d = deviceDragBegin(box, p, BODY_POINT, p->x, p->y);
        for (int k = 1; k <= 30; k++) deviceDragFrame(d, p->x - 6.0f, p->y + 3.0f);
        check(approx(std::hypot(p->x, p->y), 50.0, 0.3), "Yarıçap korunmalı");
        check(p->x < 40.0f, "Nokta çember boyunca serbestçe dolaşabilmeli");
    }
    {   // İki nokta arasında DÜZ mesafe
        ShapeBox box;
        auto* a = box.create_point(50, 0, 1, 1, 1, 5);
        auto* b = box.create_point(0, 0, 1, 1, 1, 5);
        check(box.addDistance(a, BODY_POINT, b, BODY_POINT, GC_DISTANCE_DIRECT, 50.0f, CMC_GRIP),
              "İki nokta arası düz mesafe eklenebilmeli");
        box.consumeConstraintWarning();
        for (const auto& gc : box.geometricConstraints)
            check(gc.sideSign == 0.0f, "Nokta-nokta düz mesafede TARAF saklanmamalı");
    }
}

// TARAF kaydet/yükle turundan sağ çıkmalı — yoksa hata yüklemeden sonra GERİ GELİRDİ.
static void test_distance_side_survives_save_load() {
    printf("test_distance_side_survives_save_load\n");
    ShapeBox box;
    auto* p = box.create_point(30, 40, 1, 1, 1, 5);
    box.addDistance(p, BODY_POINT, nullptr, NONE, GC_DISTANCE_H, 12.0f, CMC_AXIS_Y);
    box.consumeConstraintWarning();
    std::string json = box.save();
    box.clear();
    box.load(json);
    check(box.geometricConstraints.size() == 1, "Kısıtlama korunmalı");
    if (box.geometricConstraints.empty()) return;
    check(box.geometricConstraints[0].sideSign == 1.0f, "TARAF da korunmalı");
    auto* np = dynamic_cast<Point*>(box.shapes[0]);
    check(np != nullptr, "Nokta yüklenmeli");
    if (!np) return;
    DeviceDrag d = deviceDragBegin(box, np, BODY_POINT, np->x, np->y);
    deviceDragFrame(d, -200.0f, np->y);
    check(np->x > 0.0f, "Yükleme sonrası da POZİTİF bölgede kalmalı");
}

// Kullanıcı ŞEKLİ BİLEREK öteki tarafa almak isterse: ölçüyü kaldırıp yeniden verir —
// yeni ölçü O ANKİ tarafı benimser (işaret EZBERLENMİYOR, ölçülüyor).
static void test_redimensioning_adopts_the_new_side() {
    printf("test_redimensioning_adopts_the_new_side\n");
    ShapeBox box;
    auto* p = box.create_point(30, 40, 1, 1, 1, 5);
    box.addDistance(p, BODY_POINT, nullptr, NONE, GC_DISTANCE_H, 12.0f, CMC_AXIS_Y);
    box.consumeConstraintWarning();
    check(p->x > 0.0f, "Başta pozitif tarafta");
    check(box.removeGeometricConstraintAt(0), "Ölçü kaldırılabilmeli");
    box.consumeConstraintWarning();
    p->updateFromGrip(BODY_POINT, -30, 40, 0, 0);
    box.enforceConstraintsStrict(p, BODY_POINT);
    box.consumeConstraintWarning();
    check(box.addDistance(p, BODY_POINT, nullptr, NONE, GC_DISTANCE_H, 12.0f, CMC_AXIS_Y),
          "Yeni ölçü verilebilmeli");
    box.consumeConstraintWarning();
    check(approx(p->x, -12.0, 0.05), "Yeni ölçü NEGATİF tarafı benimsemeli");
    DeviceDrag d = deviceDragBegin(box, p, BODY_POINT, p->x, p->y);
    deviceDragFrame(d, 200.0f, p->y);
    check(p->x < 0.0f, "Artık NEGATİF bölgede kalmalı");
}

// 15. teknik resim (üç kollu flanş, cihazdaki sahne): çözümü olan büyük ölçü düzenlemesi tek
// çözümde yakınsamıyor ve "çelişiyor" diye reddediliyordu; adım adım gidilmeli.
static const char* const kThreeLobeFlangeJson = R"JSON({"coincident":[{"members":[{"index":0,"type":"START_POINT"},{"index":1,"type":"START_POINT"},{"index":2,"type":"START_POINT"},{"index":4,"type":"CENTER_POINT_ARC"},{"index":6,"type":"CENTER_POINT_ARC"},{"index":7,"type":"CENTER_POINT_ARC"},{"index":15,"type":"CENTER_POINT_RING"}],"pin":"ORIGIN"},{"members":[{"index":0,"type":"END_POINT"},{"index":3,"type":"CENTER_POINT_ARC"},{"index":16,"type":"CENTER_POINT_RING"}],"pin":"AXIS_Y"},{"members":[{"index":5,"type":"CENTER_POINT_ARC"},{"index":1,"type":"END_POINT"},{"index":17,"type":"CENTER_POINT_RING"}],"pin":"GRIP"},{"members":[{"index":8,"type":"CENTER_POINT_ARC"},{"index":2,"type":"END_POINT"},{"index":18,"type":"CENTER_POINT_RING"}],"pin":"GRIP"},{"members":[{"index":9,"type":"END_POINT"},{"index":7,"type":"END_POINT"}],"pin":"GRIP"},{"members":[{"index":9,"type":"START_POINT"},{"index":3,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":10,"type":"START_POINT"},{"index":4,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":10,"type":"END_POINT"},{"index":3,"type":"END_POINT"}],"pin":"GRIP"},{"members":[{"index":11,"type":"END_POINT"},{"index":4,"type":"END_POINT"}],"pin":"GRIP"},{"members":[{"index":11,"type":"START_POINT"},{"index":5,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":12,"type":"START_POINT"},{"index":6,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":12,"type":"END_POINT"},{"index":5,"type":"END_POINT"}],"pin":"GRIP"},{"members":[{"index":13,"type":"END_POINT"},{"index":6,"type":"END_POINT"}],"pin":"GRIP"},{"members":[{"index":13,"type":"START_POINT"},{"index":8,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":14,"type":"START_POINT"},{"index":7,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":14,"type":"END_POINT"},{"index":8,"type":"END_POINT"}],"pin":"GRIP"}],"geometric":[{"index":0,"indexB":1,"type":"equal_length"},{"axisRef":"GRIP","index":0,"indexB":1,"type":"angle","value":120.0},{"index":0,"indexB":2,"type":"equal_length"},{"axisRef":"GRIP","index":1,"indexB":2,"type":"angle","value":120.0},{"index":3,"type":"radius","value":12.0},{"index":4,"type":"radius","value":25.0},{"index":3,"indexB":5,"type":"equal_radius"},{"index":6,"type":"radius","value":25.0},{"index":7,"type":"radius","value":25.0},{"index":3,"indexB":8,"type":"equal_radius"},{"index":9,"indexB":7,"type":"tangent"},{"index":9,"indexB":3,"type":"tangent"},{"index":9,"type":"radius","value":10.0},{"index":10,"indexB":4,"type":"tangent"},{"index":10,"indexB":3,"type":"tangent"},{"index":10,"type":"radius","value":10.0},{"index":11,"indexB":4,"type":"tangent"},{"index":11,"indexB":5,"type":"tangent"},{"index":11,"type":"radius","value":10.0},{"index":12,"indexB":6,"type":"tangent"},{"index":12,"indexB":5,"type":"tangent"},{"index":12,"type":"radius","value":10.0},{"index":13,"indexB":6,"type":"tangent"},{"index":13,"indexB":8,"type":"tangent"},{"index":13,"type":"radius","value":10.0},{"index":14,"indexB":7,"type":"tangent"},{"index":14,"indexB":8,"type":"tangent"},{"index":14,"type":"radius","value":10.0},{"index":15,"type":"radius","value":10.0},{"index":16,"type":"radius","value":5.0},{"index":17,"type":"radius","value":5.0},{"index":18,"type":"radius","value":5.0},{"axisRef":"AXIS_X","gripA":"CENTER_POINT_ARC","index":3,"sideSign":1.0,"type":"distance_v","value":30.0}],"intersections":[],"shapes":[{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":true,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-3.2366553881502114e-08,"x2":-2.1267905492283745e-10,"y1":-3.7599548363687063e-07,"y2":30.000001907348633},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":true,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-6.506770233727366e-08,"x2":-25.980764389038086,"y1":-2.1409462647170585e-07,"y2":-15.000000953674316},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":true,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":6.73211246748906e-08,"x2":25.980764389038086,"y1":-1.3349199434742332e-07,"y2":-15.000000953674316},{"b":0.699999988079071,"cx":-9.328589983814695e-11,"cy":30.0,"ex":-11.912625312805176,"ey":28.55453872680664,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":11.912626266479492,"sy":28.554540634155273,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"cx":3.659712533021775e-08,"cy":-5.381538059623381e-08,"ex":-24.718358993530273,"ey":3.742017984390259,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":-15.599875450134277,"sy":19.535709381103516,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"cx":-25.980764389038086,"cy":-15.000000953674316,"ex":-18.77264404296875,"ey":-24.593904495239258,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":-30.685279846191406,"sy":-3.9606399536132813,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"cx":8.826362751790384e-09,"cy":-8.693200825860004e-09,"ex":9.118492126464844,"ey":-23.277738571166992,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":-9.11848258972168,"sy":-23.277742385864258,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"cx":-9.973465608936749e-09,"cy":-1.1246209297155474e-08,"ex":15.599867820739746,"ey":19.535715103149414,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":24.718358993530273,"sy":3.7420220375061035,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"cx":25.980764389038086,"cy":-15.000000953674316,"ex":30.685277938842773,"ey":-3.9606380462646484,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":18.77264976501465,"sy":-24.593910217285156,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"cx":21.839813232421875,"cy":27.350000381469727,"ex":15.59986686706543,"ey":19.53571319580078,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":11.91262435913086,"sy":28.554542541503906,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"cx":-21.839813232421875,"cy":27.350000381469727,"ex":-11.91262435913086,"ey":28.554540634155273,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":-15.599872589111328,"sy":19.535709381103516,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"cx":-34.6057014465332,"cy":5.238832950592041,"ex":-24.71835708618164,"ey":3.7420191764831543,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":-30.685279846191406,"sy":-3.960639476776123,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"cx":-12.765888214111328,"cy":-32.58883285522461,"ex":-18.77264404296875,"ey":-24.593904495239258,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":-9.118483543395996,"sy":-23.277740478515625,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"cx":12.765888214111328,"cy":-32.58883285522461,"ex":9.118490219116211,"ey":-23.27773666381836,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":18.77265167236328,"sy":-24.593910217285156,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"cx":34.6057014465332,"cy":5.238832950592041,"ex":30.685277938842773,"ey":-3.960639476776123,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":24.71835708618164,"sy":3.742021083831787,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"radius":10.0,"segments":64,"thickness":1.0,"type":"Ring","x":-4.987912749498946e-09,"y":-5.628466137608257e-09},{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"radius":5.0,"segments":64,"thickness":1.0,"type":"Ring","x":-4.243877124721074e-11,"y":30.0},{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"radius":5.0,"segments":64,"thickness":1.0,"type":"Ring","x":-25.980764389038086,"y":-15.000000953674316},{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"radius":5.0,"segments":64,"thickness":1.0,"type":"Ring","x":25.980764389038086,"y":-15.000000953674316}]})JSON";

static void checkThreeLobeGeometry(ShapeBox& box, double d, const char* tag) {
    int holes = 0, fillets = 0;
    for (auto* s : box.shapes) {
        if (auto* r = dynamic_cast<Ring*>(s)) {
            if (approx(r->radius, 5.0, 1e-3)) {
                ++holes;
                check(approx(std::hypot((double)r->x, (double)r->y), d, 1e-3), std::string(tag) + ": delik kol merkezinde");
            }
        } else if (auto* a = dynamic_cast<Arc*>(s)) {
            if (approx(a->getRadius(), 10.0, 1e-3)) {
                ++fillets;
                check(approx(std::hypot((double)a->getCenterX(), (double)a->getCenterY()), 35.0, 2e-5),
                      std::string(tag) + ": geçiş göbeğe teğet (35)");
            }
        }
    }
    check(holes == 3, std::string(tag) + ": 3 kol deliği");
    check(fillets == 6, std::string(tag) + ": 6 geçiş yayı");
}

static void test_large_dimension_edit_steps_to_solution() {
    printf("test_large_dimension_edit_steps_to_solution\n");
    ShapeBox box;
    check(box.load(kThreeLobeFlangeJson), "Flanş yüklenmeli");
    auto find = [&]() -> GeometricConstraint* {
        for (auto& gc : box.geometricConstraints) if (gc.type == GC_DISTANCE_V) return &gc;
        return nullptr;
    };
    GeometricConstraint* gc = find();
    check(gc != nullptr, "Kol mesafesi ölçüsü var");
    if (!gc) return;
    const GeometricConstraint g = *gc;
    auto edit = [&](float v) { return box.addDistance(g.shape, g.gripA, g.shapeB, g.gripB, GC_DISTANCE_V, v, g.axisRef); };

    // Süre tavanı dolunca: dürüst mesaj, sahne bit bit aynı (ASan altında süreye bağlı kalmasın diye 0 ve büyük bütçe).
    const int savedBudget = DimensionalConstraints::continuationBudgetMs;
    const size_t constraintsAtStart = box.geometricConstraints.size();
    DimensionalConstraints::continuationBudgetMs = 0;
    // 2026-11-10: tek seferlik çözüm artık donuk süpürme tutarsız kalınca serbest süpürmeyle
    // yeniden deniyor (solveAndCommitOrReject) — 30 -> 33 (hatta 30 -> 56) adımlamasız çözülüyor.
    // Süre yolu, doğrudan çözülemeyen bir istekle sınanıyor: bütçe 0'da adımlama hiç başlamaz.
    check(!edit(60.0f), "Bütçe yokken adımlama yapılmamalı");
    const std::string timeoutMsg = box.consumeConstraintWarning();
    check(timeoutMsg.find("hesaplanamadı") != std::string::npos, "Süre dolunca çelişki denmemeli");
    // Bit eşitliği aranmaz: yay uçları açıdan yeniden hesaplanınca 1 float adımı (1.9e-6) oynuyor.
    check(box.geometricConstraints.size() == constraintsAtStart, "Süre dolunca kısıtlar korunmalı");
    check(find() && approx(find()->value, 30.0, 1e-6), "Süre dolunca ölçü eski değerde");
    checkThreeLobeGeometry(box, 30.0, "süre doldu");
    DimensionalConstraints::continuationBudgetMs = 600000;

    check(edit(33.0f), "30 -> 33 çözümü var, kabul edilmeli");
    check(box.consumeConstraintWarning().empty(), "Başarılı düzenlemede uyarı kalmamalı");
    check(find() && approx(find()->value, 33.0, 1e-6), "Değer tam 33");
    checkThreeLobeGeometry(box, 33.0, "33");

    check(edit(28.0f), "33 -> 28 çözümü var, kabul edilmeli");
    box.consumeConstraintWarning();
    checkThreeLobeGeometry(box, 28.0, "28");

    // Çözümsüz: geçiş merkezinden uzaklıklar 35 + 22 = 57 < 60.
    const std::string before = box.save();
    const size_t count = box.geometricConstraints.size();
    check(!edit(60.0f), "60 geometrik olarak imkansız, reddedilmeli");
    check(!box.consumeConstraintWarning().empty(), "Red kullanıcıya bildirilmeli");
    check(box.geometricConstraints.size() == count, "Red kısıt sayısını değiştirmemeli");
    check(find() && approx(find()->value, 28.0, 1e-6), "Red ölçüyü eski değerde bırakmalı");
    checkThreeLobeGeometry(box, 28.0, "red sonrası");
    check(box.save() == before, "Red sahneyi bit bit korumalı");
    DimensionalConstraints::continuationBudgetMs = savedBudget;
}

// GERÇEK CAD AKIŞI: çoğalt, SONRA kopyaları kısıtla — ve ölçü değişimi zincir boyunca
// yayılsın.
static void test_copies_can_be_constrained_and_dimension_propagates() {
    printf("test_copies_can_be_constrained_and_dimension_propagates\n");
    ShapeBox box;
    auto* src = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    box.addHorizontal(src);                     box.consumeConstraintWarning();
    box.addLength(src, 50.0f);                  box.consumeConstraintWarning();
    box.addFixedPoint(src, START_POINT, 0, 0);  box.consumeConstraintWarning();
    box.arrayAt(src, 0, 60, 3);                 box.consumeConstraintWarning();
    auto* c1 = dynamic_cast<Line*>(box.shapes[1]);
    auto* c2 = dynamic_cast<Line*>(box.shapes[2]);
    if (!c1 || !c2) return;

    check(box.addHorizontal(c1),          "Kopyaya Yatay verilebilmeli");      box.consumeConstraintWarning();
    check(box.addEqualLength(src, c1),    "Kaynak↔kopya Eş Uzunluk");          box.consumeConstraintWarning();
    check(box.addEqualLength(c1, c2),     "Kopya↔kopya Eş Uzunluk");           box.consumeConstraintWarning();
    check(box.addDistance(src, START_POINT, c1, START_POINT, GC_DISTANCE_V, 60.0f, CMC_GRIP),
          "Kaynak ile kopya arasına dikey mesafe");                             box.consumeConstraintWarning();

    // Kaynağın ölçüsünü değiştir: Eş Uzunluk zinciriyle İKİ kopyaya da yayılmalı.
    int idx = -1;
    for (size_t i = 0; i < box.geometricConstraints.size(); i++)
        if (box.geometricConstraints[i].type == GC_LENGTH) idx = (int)i;
    check(idx >= 0 && box.removeGeometricConstraintAt(idx), "Eski uzunluk kaldırılabilmeli");
    box.consumeConstraintWarning();
    check(box.addLength(src, 80.0f), "Yeni uzunluk verilebilmeli");
    box.consumeConstraintWarning();
    check(approx(lineLen(src), 80.0, 0.05), "Kaynak yeni ölçüye gitmeli");
    check(approx(lineLen(c1), 80.0, 0.05), "1. kopya da 80 olmalı");
    check(approx(lineLen(c2), 80.0, 0.05), "2. kopya da 80 olmalı");
}

// --- Ölçü etiketi GERÇEK değeri göstermeli ----------------------------------
// Kullanıcı bildirimi (2026-09-02): *"altıgenin üst kenarından alt kenarına 26.8
// ölçüsü verdim ... 13.4 görmem gerekirken 13.39 görüyorum."*
//
// KÖK NEDEN bir ÇÖZÜCÜ hatası DEĞİLDİ: ölçünün saklanan değeri 26.78'di ve çözücü
// onu 0.0004 hatayla sağlıyordu (ölçüldü). Ama tuvaldeki etiket TEK ondalık haneyle
// çiziliyordu — 26.78 ekranda "26.8" görünüyordu. Uygulamanın diğer HER yeri (Özellikler
// paneli, Kısıtlama Listesi, değer dialogunun ön-doldurması) daha çok hane kullanıyor,
// dolayısıyla köşe koordinatı 13.39 çıkıyor ve aradaki 0.01 çözücü hatası sanılıyordu.
// Etiket artık yuvarlayıp gizlemiyor; sondaki sıfırlar atıldığı için 26.80 yine "26.8",
// 60.00 yine "60" olarak kısa kalıyor.
//
// Hane sayısı 2026-09-03'te 2'den 3'e çıktı (CNC, binde bir hassasiyet) ve TEK kaynaktan
// geliyor: `kDisplayDecimals`. Aşağıdaki durumlar bilinçli olarak SABİTİ SORMUYOR —
// sabit değişirse bu tablonun da elden geçmesi GEREKİR (örn. -0.001 artık okunması
// gereken gerçek bir ölçü, "-0" artığı değil).
static void test_dimension_label_never_hides_the_real_value() {
    printf("test_dimension_label_never_hides_the_real_value\n");
    struct Case { float value; const char* want; };
    const Case cases[] = {
        {26.78f,  "26.78"},   // ASIL HATA: eskiden "26.8" yazıyordu
        {26.8f,   "26.8"},    // sondaki sıfır atılır — etiket uzamaz
        {60.0f,   "60"},      // açı etiketi sadeleşir
        {9.43f,   "9.43"},
        {13.39f,  "13.39"},
        {0.0f,    "0"},
        {12.345f, "12.345"},  // binde bir: üçüncü hane gerçek bilgi taşır
        {-0.001f, "-0.001"},  // 2 hanede "0"a çökerdi — mm cinsinden 1 µm'lik bir yalan
        {-0.0001f,"0"},       // hane sayısının ALTINDA kalan artık: "-0" okunmaz bir etiket olurdu
        {150.0f,  "150"},
    };
    for (const auto& c : cases) {
        char buf[32];
        Text7SegmentRenderer::formatNumber(buf, sizeof(buf), c.value);
        if (std::string(buf) != c.want)
            printf("  [ÖLÇÜM] %.4f -> \"%s\" (beklenen \"%s\")\n", c.value, buf, c.want);
        check(std::string(buf) == c.want, std::string("Etiket \"") + c.want + "\" olmalı");
    }
}

// Bir grip'in bir çizginin SONSUZ doğrusuna dik uzaklığı.
static double gripOffLine(ShapeBox& box, Shape* s, ShapeType grip, Line* line) {
    double gx, gy; box.getGripPosition(s, grip, gx, gy);
    const double dx = line->x2 - line->x1, dy = line->y2 - line->y1;
    const double len = std::sqrt(dx*dx + dy*dy);
    if (len < 1e-9) return 0.0;
    return std::fabs((gx - line->x1) * (-dy/len) + (gy - line->y1) * (dx/len));
}

static void test_pinned_arc_sweep_yields_to_a_changed_dimension() {
    printf("test_pinned_arc_sweep_yields_to_a_changed_dimension\n");
    ShapeBox box;
    PinnedArcRig r = buildArcPinnedBetweenTwoLines(box);
    const double sweepBefore = r.arc->getSweepAngle();

    // ÖLÇÜYÜ DEĞİŞTİR: çizgiler eksene 10 yerine 6 birim uzakta olsun. Yayın merkezi
    // ve yarıçapı ölçüyle çivili olduğuna göre uçların yeni kesişimlere gitmesi, yani
    // SÜPÜRMENİN değişmesi tek çıkış yolu.
    check(box.addDistance(r.top, START_POINT, nullptr, NONE, GC_DISTANCE_V, 6.0f, CMC_AXIS_X),
          "Üst çizginin eksene mesafesi 6'ya çekilmeli");
    check(box.addDistance(r.bot, START_POINT, nullptr, NONE, GC_DISTANCE_V, 6.0f, CMC_AXIS_X),
          "Alt çizginin eksene mesafesi 6'ya çekilmeli");
    check(box.consumeConstraintWarning().empty(),
          "Bu istek ÇÖZÜLEBİLİR — sahte bir çelişki uyarısı çıkmamalı");

    check(std::fabs(r.arc->getSweepAngle() - sweepBefore) > 0.05,
          "Yayın süpürmesi GERÇEKTEN değişmeli (donuk kalsaydı sistem çözümsüzdü)");

    // Asıl ölçüt: HER kısıtlama aynı anda ve TAM sağlanmalı — kullanıcının binde ikilik
    // sapması tam olarak bunların birbirine "bölüştürülmesinden" doğuyordu.
    check(std::fabs(r.top->y1 - 6.0) < 1e-3 && std::fabs(r.top->y2 - 6.0) < 1e-3,
          "Üst çizgi y=6'da ve yatay olmalı");
    check(std::fabs(r.bot->y1 + 6.0) < 1e-3 && std::fabs(r.bot->y2 + 6.0) < 1e-3,
          "Alt çizgi y=-6'da ve yatay olmalı");
    check(std::fabs(r.arc->getRadius() - 12.0) < 1e-3, "Yarıçap ölçüsü TAM tutmalı");
    check(std::hypot(r.arc->getCenterX(), r.arc->getCenterY()) < 1e-3,
          "Yayın merkezi sabitlendiği yerde kalmalı");
    check(gripOffLine(box, r.arc, START_POINT, r.top) < 1e-3,
          "Yayın başlangıç ucu üst çizginin ÜZERİNDE kalmalı");
    check(gripOffLine(box, r.arc, END_POINT, r.bot) < 1e-3,
          "Yayın bitiş ucu alt çizginin ÜZERİNDE kalmalı");
}

// Yayın KENDİ açı ölçüsü (süpürme ölçüsü) artık bir DENKLEM: süpürme kanal olduğuna
// göre savunulmazsa çözücü onu sessizce kaydırabilirdi.
static void test_arc_sweep_dimension_is_defended() {
    printf("test_arc_sweep_dimension_is_defended\n");
    ShapeBox box;
    PinnedArcRig r = buildArcPinnedBetweenTwoLines(box);
    const double sweepBefore = r.arc->getSweepAngle() * 180.0 / M_PI;
    check(box.addAngle(r.arc, nullptr, CMC_GRIP, (float)sweepBefore), "Süpürme ölçüsü eklenmeli");
    box.consumeConstraintWarning();

    // Bu ölçü, uçların çizgilere bağlılığıyla ÇELİŞİR (çizgiler yer değiştirdiğinde
    // süpürme değişmek zorunda). Çözücü yine de süpürmeyi keyfî biçimde bırakmamalı:
    // ölçü savunulur, çatışma ise kullanıcıya bildirilir.
    box.addDistance(r.top, START_POINT, nullptr, NONE, GC_DISTANCE_V, 6.0f, CMC_AXIS_X);
    check(!box.consumeConstraintWarning().empty(),
          "Çözülemeyen ölçü değişimi kullanıcıya BİLDİRİLMELİ");
    check(std::fabs(r.arc->getSweepAngle() * 180.0 / M_PI - sweepBefore) < 2.0,
          "Süpürme ölçüsü savunulmalı (denklemi olmasaydı serbestçe kayardı)");
}

// ── Çelişki artık SESSİZCE kabul edilmiyor ──────────────────────────────────
// `kConstraintConflictThreshold` (MUTLAK 1.0) bir REDDETME eşiği; altında kalan her
// şeyi "tamam" saymak gerçek bir çözümsüzlüğü gizliyordu. 2026-09-04'te çözüm: ölçü
// kabul edilip geometri "en iyi hâlinde" bırakılıyor ve sapma uyarıyla bildiriliyordu.
// KULLANICI KARARI (2026-11-07, L braket — o davranış profili sessizce bozup YEŞİL
// gösteriyordu): sağlanamayan ölçü REDDEDİLİR, geometri ve eski ölçü OLDUĞU GİBİ kalır
// (bkz. ConstraintSolver::DimensionEditGuard). "Yeniden Hesapla" menü komutu eskisi gibi.
static void test_unsatisfiable_dimension_warns_without_rolling_back() {
    printf("test_unsatisfiable_dimension_warns_without_rolling_back\n");
    ShapeBox box;
    // Yatay taban + iki ucu ona çakışık, boyu ölçülü bir çizgi: tabanın iki ucu
    // arasındaki yatay mesafe 40 iken üst çizgiye 40.3 boyu vermek ÇÖZÜLEMEZ.
    auto* base = box.create_line(-20, 0, 20, 0, 2.0f, 1, 1, 1);
    auto* span = box.create_line(-20, 0, 20, 0, 2.0f, 1, 1, 1);
    box.addHorizontal(base);
    box.addDistance(base, START_POINT, base, END_POINT, GC_DISTANCE_H, 40.0f);
    box.linkCoincident(base, START_POINT, span, START_POINT);
    box.linkCoincident(base, END_POINT,   span, END_POINT);
    box.consumeConstraintWarning();

    const size_t nGc = box.geometricConstraints.size();
    // KÜÇÜK çelişki (40.3, mutlak eşiğin çok altında) — kullanıcının 26.85/26.84 durumu.
    check(!box.addLength(span, 40.3f), "Sağlanamayan ölçü REDDEDİLMELİ");
    const std::string warn = box.consumeConstraintWarning();
    check(!warn.empty(), "Çözülemeyen ölçü kullanıcıya BİLDİRİLMELİ");
    check(box.geometricConstraints.size() == nGc, "Reddedilen ölçü kısıt listesine EKLENMEMELİ");
    check(approx(lineLen(base), 40.0, 1e-5) && approx(lineLen(span), 40.0, 1e-5) &&
          approx(base->y1, 0.0, 1e-6) && approx(base->y2, 0.0, 1e-6),
          "Geometri işlem öncesindeki gibi kalmalı (hiçbir şey eğilmemeli)");
}

// KONTRAST: sağlanabilen bir ölçü değişimi SAHTE uyarı üretmemeli.
static void test_satisfiable_dimension_change_stays_silent() {
    printf("test_satisfiable_dimension_change_stays_silent\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 40, 0, 2.0f, 1, 1, 1);
    box.addHorizontal(l);
    check(box.addLength(l, 55.0f), "Boy ölçüsü kabul edilmeli");
    check(box.consumeConstraintWarning().empty(), "Sağlanabilen ölçüde uyarı OLMAMALI");
    check(approx(lineLen(l), 55.0, 1e-3), "Boy TAM oturmalı");
}

// Tam daire yayın açısı GEOMETRİK OLARAK ANLAMSIZ — dördüncü kanalı olmamalı,
// yoksa hiçbir residual ona bağlanamadığı için şekil asla "tam kısıtlı" sayılmazdı.
static void test_full_circle_arc_has_no_angle_channel() {
    printf("test_full_circle_arc_has_no_angle_channel\n");
    ShapeBox box;
    auto* full = box.create_arc(0, 0, 50, 0, 50, 0, 2.0f, 1, 1, 1);   // başlangıç == bitiş
    check(full->isWholeCircle(), "Bu yay tam daire olmalı");
    check(ConstraintSolver::channelCountFor((Shape*)full) == 3, "Tam dairede açı kanalı OLMAMALI");
    auto* part = box.create_arc(0, 0, 50, 0, 0, 50, 2.0f, 1, 1, 1);   // çeyrek yay
    check(!part->isWholeCircle(), "Bu yay tam daire OLMAMALI");
    check(ConstraintSolver::channelCountFor((Shape*)part) == 5, "Kırpılmış yayda açı kanalları OLMALI");
}


// ─────────────────────────────────────────────────────────────────────────────
// TEĞETLİK "KAÇAĞI" (2026-09-02, kullanıcı cihaz kaydı)
//
// Kullanıcının bildirimi: *"ilk ölçü verdiğim daireyi çizgi ile teğet yapmak için
// önce daireye sonra çizgiye dokundum ve daire yok oldu."* Daire SİLİNMEMİŞTİ —
// merkezi x = 1574.411'e fırlamıştı (autosave.json'dan okundu, aşağıdaki sahne o
// kaydın birebir kopyası; düzeltmeden ÖNCE bu repro da 1574.411 veriyordu).
//
// Mekanizma: merkez X eksenine pinli + yarıçap ölçülü + çizgi DONMUŞ → geriye tek
// serbest kanal (cx) kalıyor ve neredeyse yatay çizgide teğetlik residual'ı o kanala
// göre yalnızca 0.0069 eğimle değişiyor. Newton adımı 11.5 birimlik açığı kapatmak
// için 1534 birim kayıyor. Bkz. kTangentRunawaySpanFactor.
// ─────────────────────────────────────────────────────────────────────────────
static void test_tangent_does_not_fling_a_pinned_dimensioned_circle_away() {
    printf("test_tangent_does_not_fling_a_pinned_dimensioned_circle_away\n");
    ShapeBox box;
    Ring* c1 = box.create_ring(40.0f,   0.0f, 20.0f, 1.0f, 64, 0.7f, 0.7f, 0.7f);
    Ring* c2 = box.create_ring(-29.39f, 0.0f, 20.0f, 1.0f, 64, 0.7f, 0.7f, 0.7f);
    // Kullanıcının çizdiği, NEREDEYSE yatay çizgi (eğim -0.0069) — kaçağın sebebi bu.
    Line* top = box.create_line(-88.253f, 31.4805f, 171.420f, 29.6876f, 1.0f, 0.7f, 0.7f, 0.7f);
    box.create_line(-80.061f, -58.167f, 178.702f, -58.884f, 1.0f, 0.7f, 0.7f, 0.7f);

    check(box.addCoincidentToAxis(CMC_AXIS_X, c2, CENTER_POINT_RING), "2. merkez X eksenine");
    box.consumeConstraintWarning();
    check(box.addCoincidentToAxis(CMC_AXIS_X, c1, CENTER_POINT_RING), "1. merkez X eksenine");
    box.consumeConstraintWarning();
    check(box.addRadius(c1, 20.0f), "1. daireye yarıçap ölçüsü");
    box.consumeConstraintWarning();
    check(box.addEqualRadius(c1, c2), "İki daire eş yarıçap");
    box.consumeConstraintWarning();

    const float beforeX = c1->getCenterX();
    check(box.addTangent(c1, top), "Teğetlik KABUL edilmeli");
    if (std::fabs(c1->getCenterX() - beforeX) > 40.0)
        printf("  [ÖLÇÜM] merkez kayması: %.3f\n", c1->getCenterX() - beforeX);
    check(std::fabs(c1->getCenterX() - beforeX) < 40.0,
          "Daire çizimin dışına FIRLAMAMALI (hata: 40 -> 1574.411)");
    check(approx(perpDist(c1->getCenterX(), c1->getCenterY(), top), 20.0, 0.05),
          "Teğetlik GERÇEKTEN sağlanmalı");
    check(approx(c1->radius, 20.0, 0.05), "Yarıçap ölçüsü korunmalı");
    check(approx(c2->radius, 20.0, 0.05), "Eş yarıçap korunmalı");
    check(approx(c1->getCenterY(), 0.0, 0.05), "Merkez X ekseninde kalmalı");
    check(approx(c2->getCenterY(), 0.0, 0.05), "2. merkez de X ekseninde kalmalı");
}

static void test_tangent_to_a_fully_constrained_body_moves_the_line() {
    printf("test_tangent_to_a_fully_constrained_body_moves_the_line\n");
    Ring *big, *leftBig, *rightBig; Line* l;
    ShapeBox* box = buildSample3(big, leftBig, rightBig, l);

    // Sahnenin ÖN KOŞULU: gövde gerçekten tam kısıtlı olmalı, yoksa test asıl
    // hatayı değil başka bir şeyi ölçer.
    ConstraintSolver::updateFullyConstrainedFlags(box);
    check(big->isFullyConstrained && leftBig->isFullyConstrained && rightBig->isFullyConstrained,
          "ÖN KOŞUL: daireler TAM KISITLI olmalı (serbest kanal yok)");

    const float bigX = big->getCenterX(), bigY = big->getCenterY(), bigR = big->radius;
    const bool ok = box->addTangent(big, l);
    if (!ok) printf("  [ÖLÇÜM] reddedildi: '%s'\n", box->consumeConstraintWarning().c_str());
    check(ok, "Teğetlik KABUL edilmeli (hata: 'başka kısıtlamalarla çelişiyor' reddi)");
    check(box->consumeConstraintWarning().empty(), "Kabul edilen istek uyarı BIRAKMAMALI");

    // Daire kıpırdamamalı: serbest olan çizgidir, ona gelen de çizgidir.
    check(approx(big->getCenterX(), bigX, 1e-3) && approx(big->getCenterY(), bigY, 1e-3) &&
          approx(big->radius, bigR, 1e-3), "Tam kısıtlı daire YERİNDE kalmalı");
    // CNC hassasiyeti: teğetlik "yaklaşık" değil TAM oturmalı.
    check(approx(perpDist(big->getCenterX(), big->getCenterY(), l), 38.0, 1e-3),
          "Teğetlik TAM sağlanmalı (dist = r = 38)");
    delete box;
}


static void test_scene_bounds_grows_for_dragged_dimension_labels() {
    printf("test_scene_bounds_grows_for_dragged_dimension_labels\n");
    // Cihazda görülen sorun: "flanş" projesi sığdırıldıktan sonra sağdaki 60'lık
    // ölçü çizgisi ekran kenarında kesiliyordu — ölçü çizgisi şeklin sınır
    // kutusunun DIŞINDA duruyor. Kullanıcının SÜRÜKLEDİĞİ (dünya birimli) ofsetler
    // kutuya katılmalı.
    ShapeBox box;
    auto* l = box.create_line(0, 0, 40, 0, 2.0f, 1, 1, 1);
    check(box.addLength(l, 40.0f), "uzunluk kısıtlaması eklenmeli");

    SceneBounds base = Geometry::shapesBounds(box.shapes);
    check(approx(base.maxY, 0.f), "şeklin kendisi Y'de sıfır kalınlıkta");

    // Etiketi çizginin 25 birim ALTINA sürükle.
    for (auto& gc : box.geometricConstraints) {
        if (gc.type == GC_LENGTH) { gc.labelOffsetCustom = true; gc.labelOffset = -25.0f; }
    }
    SceneBounds withLabel = base;
    ConstraintHitTester::expandBoundsWithDimensions(box.geometricConstraints, withLabel);
    check(approx(withLabel.minY, -25.f), "sürüklenmiş ölçü çizgisi kutuyu aşağı büyütmeli");
    check(approx(withLabel.maxY, 0.f), "yukarı yön etkilenmemeli");

    // Ofset ÖZEL DEĞİLKEN (piksel tabanlı varsayılan) kutu büyümez.
    for (auto& gc : box.geometricConstraints) gc.labelOffsetCustom = false;
    SceneBounds noCustom = base;
    ConstraintHitTester::expandBoundsWithDimensions(box.geometricConstraints, noCustom);
    check(approx(noCustom.minY, 0.f), "varsayılan (piksel) ofset kutuyu büyütmemeli");
}

// EMÜLATÖRDE GÖRÜLDÜ (2026-11-04, DIN rayı kesiti — Markus Kuhn'un kamu malı EN 50022
// çizimi): kalınlığı abartılı çizilmiş, 12 kenarı Yatay/Dikey kapalı profil (bu sahne
// emülatörden çekildi). Sağ flanşın kalınlığına 1 verildi (P7–P6, KOMŞU kenarların
// uçları arası dikey mesafe). Flanş ucu 3.2 → 1 kısalmalı. Çökme bariyerinin MUTLAK
// tabanı (2.0 birim) buna izin vermiyordu: köşe 0.4976 açıldı, ölçü 1.4975 kaldı ve
// artık 1.0 kabul eşiğinin altında olduğu için SESSİZCE kabul edildi.
static void test_short_edge_below_two_units_can_be_dimensioned() {
    printf("test_short_edge_below_two_units_can_be_dimensioned\n");
    ShapeBox box;
    check(box.load(R"JSON({"coincident":[{"members":[{"index":0,"type":"END_POINT"},{"index":1,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":1,"type":"END_POINT"},{"index":2,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":2,"type":"END_POINT"},{"index":3,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":3,"type":"END_POINT"},{"index":4,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":4,"type":"END_POINT"},{"index":5,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":5,"type":"END_POINT"},{"index":6,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":6,"type":"END_POINT"},{"index":7,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":7,"type":"END_POINT"},{"index":8,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":8,"type":"END_POINT"},{"index":9,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":9,"type":"END_POINT"},{"index":10,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":10,"type":"END_POINT"},{"index":11,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":11,"type":"END_POINT"},{"index":0,"type":"START_POINT"}],"pin":"GRIP"}],"geometric":[{"index":0,"type":"horizontal"},{"index":2,"type":"horizontal"},{"index":4,"type":"horizontal"},{"index":6,"type":"horizontal"},{"index":8,"type":"horizontal"},{"index":10,"type":"horizontal"},{"index":1,"type":"vertical"},{"index":3,"type":"vertical"},{"index":5,"type":"vertical"},{"index":7,"type":"vertical"},{"index":9,"type":"vertical"},{"index":11,"type":"vertical"}],"intersections":[],"shapes":[{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-17.96,"x2":-12.5614,"y1":7.5642,"y2":7.5642},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-12.5614,"x2":-12.5614,"y1":7.5642,"y2":3.0429},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-12.5614,"x2":12.5142,"y1":3.0429,"y2":3.0429},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":12.5142,"x2":12.5142,"y1":3.0429,"y2":7.6318},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":12.5142,"x2":17.8145,"y1":7.6318,"y2":7.6318},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":17.8145,"x2":17.8145,"y1":7.6318,"y2":4.3739},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":17.8145,"x2":15.704,"y1":4.3739,"y2":4.3739},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":15.704,"x2":15.704,"y1":4.3739,"y2":-0.0915},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":15.704,"x2":-15.7032,"y1":-0.0915,"y2":-0.0915},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-15.7032,"x2":-15.7032,"y1":-0.0915,"y2":4.6318},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-15.7032,"x2":-17.96,"y1":4.6318,"y2":4.6318},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-17.96,"x2":-17.96,"y1":4.6318,"y2":7.5642}]})JSON"), "DIN profili yüklenmeli");
    if (box.shapes.size() != 12) return;
    auto* l5 = dynamic_cast<Line*>(box.shapes[5]);   // sağ flanş ucu (dikey, 3.2 boy)
    auto* l6 = dynamic_cast<Line*>(box.shapes[6]);
    check(box.addDistance(l6, START_POINT, l5, START_POINT, GC_DISTANCE_V, 1.0f),
          "Sağ flanş kalınlığı 1 verilebilmeli");
    box.consumeConstraintWarning();
    check(std::hypot(l5->x2 - l6->x1, l5->y2 - l6->y1) < 1e-4, "Köşe AÇILMAMALI (0.4976 açılıyordu)");
    check(approx(std::fabs(l5->y1 - l6->y1), 1.0, 1e-4), "Ölçü TAM 1 olmalı (1.4975 kalıyordu)");
    check(approx(lineLen(l5), 1.0, 1e-3), "Flanş ucu 1 birime kısalmalı");
}

// EMÜLATÖRDE GÖRÜLDÜ (2026-11-06, V-blok): üst kenar ile V kenarı arasına Açı verilirken
// dialog 45 GÖSTERDİ (ham x1→x2 doğrultuları), çözücü ise ortak köşeden çıkan ışınları
// ölçüyor (iç açı 135°). "Değişmesin" diye onaylanan 45, V kenarını 90° döndürüp V'yi ters
// çevirdi. Dialog artık çözücünün tanımını gösteriyor (currentLineLineAngleDeg).
static void test_angle_dialog_default_matches_solver() {
    printf("test_angle_dialog_default_matches_solver\n");
    ShapeBox box;
    check(box.load(R"JSON({"coincident":[{"members":[{"index":0,"type":"END_POINT"},{"index":1,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":1,"type":"END_POINT"},{"index":2,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":2,"type":"END_POINT"},{"index":3,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":3,"type":"END_POINT"},{"index":4,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":4,"type":"END_POINT"},{"index":5,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":5,"type":"END_POINT"},{"index":6,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":6,"type":"END_POINT"},{"index":7,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":7,"type":"END_POINT"},{"index":8,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":8,"type":"END_POINT"},{"index":9,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":9,"type":"END_POINT"},{"index":0,"type":"START_POINT"}],"pin":"AXIS_X"}],"geometric":[{"index":0,"type":"horizontal"},{"index":2,"type":"horizontal"},{"index":5,"type":"horizontal"},{"index":8,"type":"horizontal"},{"index":1,"type":"vertical"},{"index":4,"type":"vertical"},{"index":6,"type":"vertical"},{"index":9,"type":"vertical"},{"axisRef":"AXIS_Y","gripA":"START_POINT","gripB":"START_POINT","index":2,"indexB":9,"type":"symmetric"}],"intersections":[],"shapes":[{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-60.000003814697266,"x2":60.000003814697266,"y1":0.0,"y2":0.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":60.000003814697266,"x2":60.000003814697266,"y1":0.0,"y2":79.99999237060547},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":60.000003814697266,"x2":29.999996185302734,"y1":79.99999237060547,"y2":79.99999237060547},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":29.999996185302734,"x2":7.962965965270996,"y1":79.99999237060547,"y2":57.96295928955078},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":7.962965965270996,"x2":7.962965965270996,"y1":57.96295928955078,"y2":44.07406997680664},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":7.962965965270996,"x2":-7.962960243225098,"y1":44.07406997680664,"y2":44.07406997680664},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-7.962960243225098,"x2":-7.962960243225098,"y1":44.07406997680664,"y2":57.96295928955078},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-7.962960243225098,"x2":-30.000001907348633,"y1":57.96295928955078,"y2":79.99999237060547},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-30.000001907348633,"x2":-60.000003814697266,"y1":79.99999237060547,"y2":79.99999237060547},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-60.000003814697266,"x2":-60.000003814697266,"y1":79.99999237060547,"y2":0.0}]})JSON"), "V-blok sahnesi yüklenmeli");
    if (box.shapes.size() != 10) return;
    auto* e2 = dynamic_cast<Line*>(box.shapes[2]);
    auto* e3 = dynamic_cast<Line*>(box.shapes[3]);
    auto* e7 = dynamic_cast<Line*>(box.shapes[7]);
    const float shown = AngleConstraint::currentLineLineAngleDeg(e2, e3);
    check(approx(shown, 135.0, 1e-3), "Üst kenar–V kenarı: çözücünün ölçtüğü iç açı 135° gösterilmeli");
    check(approx(AngleConstraint::currentLineLineAngleDeg(e3, e7), 90.0, 1e-3), "İki V kenarı arası 90°");
    const float bx = e3->x2, by = e3->y2;
    check(box.addAngle(e2, e3, CMC_GRIP, shown), "Gösterilen açı uygulanabilmeli");
    check(approx(e3->x2, bx, 1e-3) && approx(e3->y2, by, 1e-3),
          "Gösterilen (mevcut) açıyı onaylamak çizgiyi OYNATMAMALI (90° dönüyordu)");
    const float cx = e7->x1, cy = e7->y1;
    check(box.addAngle(e3, e7, CMC_GRIP, AngleConstraint::currentLineLineAngleDeg(e3, e7)), "V açısı 90 verilebilmeli");
    check(approx(e7->x1, cx, 1e-3) && approx(e7->y1, cy, 1e-3), "Mevcut V açısını onaylamak da hiçbir şeyi oynatmamalı");
}

// KULLANICI İSTEĞİ (2026-11-06): ölçü etiketleri üst üste biniyordu — somunda eş merkezli
// üç dairenin yarıçap etiketleri ("7.3", "5", "4.188") aynı 45° çizgisine düşüyordu.
// DimensionLabelLayout etiketleri birlikte yerleştiriyor; elle sürüklenen etiket yerinde
// kalıyor, yer varken varsayılan konum değişmiyor, sığmayan da gizlenmiyor.
static int countLabelOverlaps(ShapeBox& box, float zoom) {
    std::vector<DimensionLabelLayout::Box> bs;
    for (const auto& gc : box.geometricConstraints) {
        DimensionLabelLayout::Box b;
        if (DimensionLabelLayout::labelBox(&box, gc, zoom, b)) bs.push_back(b);
    }
    int n = 0;
    for (size_t i = 0; i < bs.size(); ++i)
        for (size_t j = i + 1; j < bs.size(); ++j)
            if (std::min(bs[i].maxX, bs[j].maxX) > std::max(bs[i].minX, bs[j].minX) &&
                std::min(bs[i].maxY, bs[j].maxY) > std::max(bs[i].minY, bs[j].minY)) ++n;
    return n;
}

static void test_dimension_label_layout() {
    printf("test_dimension_label_layout\n");
    const float zoom = 8.0f;
    {   // Somun: eş merkezli üç daire
        ShapeBox box;
        auto* r1 = box.create_ring(0, 0, 7.3f, 2, 64, 1, 1, 1);
        auto* r2 = box.create_ring(0, 0, 4.188f, 2, 64, 1, 1, 1);
        auto* r3 = box.create_ring(0, 0, 5.0f, 2, 64, 1, 1, 1);
        box.addRadius(r1, 7.3f); box.addRadius(r2, 4.188f); box.addRadius(r3, 5.0f);
        check(countLabelOverlaps(box, zoom) > 0, "Ön koşul: varsayılan konumda yarıçap etiketleri çakışıyor");
        DimensionLabelLayout::layout(&box, zoom);
        check(countLabelOverlaps(box, zoom) == 0, "Yerleşimden sonra yarıçap etiketleri ÇAKIŞMAMALI");
        check(box.geometricConstraints[0].labelAutoSlot == 0, "İlk ölçü varsayılan konumunda kalmalı");
        // Kaydedilmez: yalnızca çalışma zamanı
        check(box.save().find("labelAuto") == std::string::npos, "Otomatik yerleşim JSON'a yazılmamalı");
    }
    {   // Tek başına bir ölçü: görünüm DEĞİŞMEZ
        ShapeBox box;
        auto* l = box.create_line(0, 0, 40, 0, 2, 1, 1, 1);
        box.addLength(l, 40.0f);
        float bx, by, ax, ay;
        ConstraintHitTester::dimensionLabelAnchor(box.geometricConstraints[0], zoom, bx, by);
        DimensionLabelLayout::layout(&box, zoom);
        ConstraintHitTester::dimensionLabelAnchor(box.geometricConstraints[0], zoom, ax, ay);
        check(box.geometricConstraints[0].labelAutoSlot == 0 && approx(ax, bx, 1e-6) && approx(ay, by, 1e-6),
              "Tek ölçünün etiketi varsayılan yerinde kalmalı");
    }
    {   // Elle sürüklenen etiket YERİNDE kalır, öteki ondan kaçar
        ShapeBox box;
        auto* r1 = box.create_ring(0, 0, 7.3f, 2, 64, 1, 1, 1);
        auto* r2 = box.create_ring(0, 0, 5.0f, 2, 64, 1, 1, 1);
        box.addRadius(r1, 7.3f); box.addRadius(r2, 5.0f);
        auto& manual = box.geometricConstraints[1];   // r2'nin yarıçapı
        manual.labelOffsetCustom = true;
        manual.labelOffset = 0.2f;                    // radyan — kullanıcının açısı
        float bx, by, ax, ay;
        ConstraintHitTester::dimensionLabelAnchor(manual, zoom, bx, by);
        DimensionLabelLayout::layout(&box, zoom);
        ConstraintHitTester::dimensionLabelAnchor(box.geometricConstraints[1], zoom, ax, ay);
        check(approx(ax, bx, 1e-6) && approx(ay, by, 1e-6), "Elle sürüklenen etiket yerinden oynamamalı");
        check(countLabelOverlaps(box, zoom) == 0, "Otomatik etiket elle konmuş etiketten kaçmalı");
    }
    {   // Çok kalabalık (çok uzaktan bakılan) sahne: her etiket yine bir yer almalı
        ShapeBox box;
        for (int i = 0; i < 12; ++i) {
            auto* r = box.create_ring(0, 0, 1.0f + 0.1f * i, 2, 64, 1, 1, 1);
            box.addRadius(r, 1.0f + 0.1f * i);
        }
        DimensionLabelLayout::layout(&box, 0.5f);
        int unplaced = 0;
        for (const auto& gc : box.geometricConstraints) if (gc.labelAutoSlot < 0) unplaced++;
        check(unplaced == 0, "Sığmasa da hiçbir etiket gizlenmemeli (en az çakışan aday)");
    }
    {   // GEOMETRİDEN KAÇINMA: varsayılan etiketin ortasından geçen çizgi
        ShapeBox box;
        auto* l = box.create_line(0, 0, 40, 0, 2, 1, 1, 1);
        box.addLength(l, 40.0f);
        const float y = (ConstraintHitTester::kLengthDimOffPx + ConstraintHitTester::kLabelGapPx) / zoom;
        auto* across = box.create_line(-5, y, 45, y, 2, 1, 1, 1);   // etiketin tam ortasından
        auto hitsLine = [&](Line* ln) {
            DimensionLabelLayout::Box b;
            DimensionLabelLayout::labelBox(&box, box.geometricConstraints[0], zoom, b);
            return b.minY <= ln->y1 && b.maxY >= ln->y1 && b.minX <= std::max(ln->x1, ln->x2) &&
                   b.maxX >= std::min(ln->x1, ln->x2);
        };
        check(hitsLine(across), "Ön koşul: varsayılan etiket çizginin üstüne düşüyor");
        DimensionLabelLayout::layout(&box, zoom);
        check(box.geometricConstraints[0].labelAutoSlot > 0, "Etiket varsayılandan kaçmalı");
        check(!hitsLine(across) && !hitsLine(l), "Etiket hiçbir çizgiye değmemeli");
    }
    {   // Öncelik: başka bir ETİKETE binmek, geometriye değmekten her zaman kötü
        ShapeBox box;
        auto* r1 = box.create_ring(0, 0, 7.3f, 2, 64, 1, 1, 1);
        auto* r2 = box.create_ring(0, 0, 4.188f, 2, 64, 1, 1, 1);
        auto* r3 = box.create_ring(0, 0, 5.0f, 2, 64, 1, 1, 1);
        box.addRadius(r1, 7.3f); box.addRadius(r2, 4.188f); box.addRadius(r3, 5.0f);
        DimensionLabelLayout::layout(&box, zoom);
        check(countLabelOverlaps(box, zoom) == 0, "Geometri kaçınması etiket-etiket çakışmasını geri getirmemeli");
    }
    {   // GÖRÜNÜR ALAN: kaçan etiket ekranın dışına itilmemeli (rack panelinde "6.35")
        ShapeBox box;
        auto* l = box.create_line(0, 0, 40, 0, 2, 1, 1, 1);
        box.addLength(l, 40.0f);
        // Varsayılan (üst taraf) BOŞ ama görünür alan çizginin hemen üstünde bitiyor:
        // görünür alan olmadan etiket orada (ekran dışında) kalırdı.
        const DimensionLabelLayout::Box view{-10.0f, -20.0f, 50.0f, 0.5f};
        DimensionLabelLayout::layout(&box, zoom);
        check(box.geometricConstraints[0].labelAutoSlot == 0, "Ön koşul: görünür alan bilinmezken varsayılanda kalır");
        DimensionLabelLayout::layout(&box, zoom, &view);
        DimensionLabelLayout::Box b;
        DimensionLabelLayout::labelBox(&box, box.geometricConstraints[0], zoom, b);
        check(b.minY >= view.minY && b.maxY <= view.maxY, "Etiket görünür alanın içinde kalmalı");
    }
}

// EMÜLATÖRDE GÖRÜLDÜ (2026-11-06, bağlantı kolu: R15/r7 göbek orijinde, R10/r4 göbek
// 60 ötede — merkezler orijine/eş merkezli, yarıçaplar ölçülü). Teğete YAKIN çizilmiş
// (açık 0.66) çizgi büyük göbeğe Teğet yapılınca istek KABUL edildi ama HİÇBİR kısıt
// sağlanmıyordu: merkez (0.06, 0.66), yarıçap 15.33, delik eş merkezli değil, çizgiye
// uzaklık 15.66. Birinci deneme çizgiyi DONDURUYOR; tam kısıtlı göbekle çözüm yok, ama
// artık mutlak reddetme eşiğinin (1.0) altında kaldığı için çizginin serbest olduğu
// ikinci deneme hiç çalışmıyordu.
static void test_tangent_near_miss_on_fully_constrained_boss() {
    printf("test_tangent_near_miss_on_fully_constrained_boss\n");
    ShapeBox box;
    check(box.load(R"JSON({"coincident":[{"members":[{"index":2,"type":"CENTER_POINT_RING"}],"pin":"ORIGIN"}],"geometric":[{"index":2,"type":"radius","value":7.0},{"index":0,"type":"radius","value":15.0},{"axisRef":"GRIP","gripA":"CENTER_POINT_RING","gripB":"CENTER_POINT_RING","index":2,"indexB":3,"sideSign":-1.0,"type":"distance_h","value":60.0},{"index":0,"indexB":2,"type":"concentric"},{"index":1,"indexB":3,"type":"concentric"},{"index":3,"type":"radius","value":10.0},{"index":1,"type":"radius","value":4.0}],"intersections":[],"shapes":[{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"radius":15.0,"segments":64,"thickness":1.0,"type":"Ring","x":0.0,"y":0.0},{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"radius":4.0,"segments":64,"thickness":1.0,"type":"Ring","x":60.0,"y":0.0},{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"radius":7.0,"segments":64,"thickness":1.0,"type":"Ring","x":0.0,"y":0.0},{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"radius":10.0,"segments":64,"thickness":1.0,"type":"Ring","x":60.0,"y":0.0}]})JSON"), "Bağlantı kolu sahnesi yüklenmeli");
    if (box.shapes.size() != 4) return;
    auto* c0 = dynamic_cast<Ring*>(box.shapes[0]);   // R15 göbek
    auto* c2 = dynamic_cast<Ring*>(box.shapes[2]);   // r7 delik
    auto* c3 = dynamic_cast<Ring*>(box.shapes[3]);   // R10 göbek
    auto* top = box.create_line(3.21429f, 16.08929f, 57.85714f, 11.02976f, 2, 1, 1, 1);
    auto* bot = box.create_line(3.21429f, -16.08929f, 57.85714f, -11.02976f, 2, 1, 1, 1);
    auto distTo = [](Line* l, double px, double py) {
        const double dx = l->x2 - l->x1, dy = l->y2 - l->y1;
        return std::fabs(dx * (l->y1 - py) - (l->x1 - px) * dy) / std::hypot(dx, dy);
    };
    auto boss1Intact = [&](const char* when) {
        check(std::fabs(c0->x) < 1e-4 && std::fabs(c0->y) < 1e-4,
              std::string("Göbek merkezi orijinde kalmalı — ") + when);
        check(approx(c0->radius, 15.0, 1e-4), std::string("Göbek yarıçapı 15 kalmalı — ") + when);
        check(std::fabs(c2->x) < 1e-4 && std::fabs(c2->y) < 1e-4,
              std::string("Delik eş merkezli kalmalı — ") + when);
    };
    check(box.addTangent(top, c0), "Üst çizgi büyük göbeğe teğet yapılabilmeli");
    boss1Intact("üst teğetten sonra");
    check(approx(distTo(top, 0, 0), 15.0, 1e-4), "Üst çizgi R15'e TEĞET olmalı (15.66 kalıyordu)");
    check(box.addTangent(top, c3), "Üst çizgi küçük göbeğe teğet yapılabilmeli");
    check(box.addTangent(bot, c0), "Alt çizgi büyük göbeğe teğet yapılabilmeli");
    check(box.addTangent(bot, c3), "Alt çizgi küçük göbeğe teğet yapılabilmeli");
    box.consumeConstraintWarning();
    boss1Intact("dört teğetten sonra");
    check(approx(distTo(top, 0, 0), 15.0, 1e-4) && approx(distTo(bot, 0, 0), 15.0, 1e-4),
          "İki çizgi de R15'e teğet olmalı");
    check(approx(distTo(top, c3->x, c3->y), 10.0, 1e-4) && approx(distTo(bot, c3->x, c3->y), 10.0, 1e-4),
          "İki çizgi de R10'a teğet olmalı");
    check(approx(c3->x - c0->x, 60.0, 1e-4) && approx(c3->radius, 10.0, 1e-4),
          "Küçük göbek 60 ötede, R10 kalmalı");

    // Uçları göbeklere bağla (cihazda sıradaki adım). İkinci hata: çizgi TAM teğet ama
    // uç çizgi boyunca 0.005–0.010 kayık kalıyordu (bkz. lineEndTangentJoints).
    check(box.addCoincidentToAxis(CMC_AXIS_X, c3, CENTER_POINT_RING), "Küçük göbek X eksenine");
    check(box.addPointOnShape(top, START_POINT, c0) && box.addPointOnShape(top, END_POINT, c3) &&
          box.addPointOnShape(bot, START_POINT, c0) && box.addPointOnShape(bot, END_POINT, c3),
          "Uçlar göbeklerin üzerine bağlanabilmeli");
    box.consumeConstraintWarning();
    const double sa = 5.0 / 60.0, ca = std::sqrt(1.0 - sa * sa);
    auto at = [](double ax, double ay, double bx, double by) { return std::hypot(ax - bx, ay - by); };
    double worst = std::max({at(top->x1, top->y1, 15 * sa,  15 * ca), at(top->x2, top->y2, 60 + 10 * sa,  10 * ca),
                             at(bot->x1, bot->y1, 15 * sa, -15 * ca), at(bot->x2, bot->y2, 60 + 10 * sa, -10 * ca)});
    printf("    en kötü uç sapması: %.6f\n", worst);
    check(worst < 1e-4, "Uçlar TAM teğet noktalarında olmalı (0.0105 sapıyordu)");
    ConstraintSolver::updateFullyConstrainedFlags(&box);
    int notGreen = 0;
    for (Shape* s : box.shapes) if (!s->isFullyConstrained) notGreen++;
    check(notGreen == 0, "Bağlantı kolu TAM kısıtlı olmalı");
}

// EMÜLATÖR TURUNDA ÖLÇÜLDÜ (2026-11-03): Yatay/Dikey/Paralel çizgiyi döndürmek yerine
// 1/cos θ kadar UZATIYORDU (Yatay: 60° → boy 2 kat, 80° → 5.8 kat; Paralel 5°'de %14,
// 80°'de reddediliyordu). Boy korunmalı, orta nokta yerinde kalmalı.
static void test_orientation_constraints_preserve_length() {
    printf("test_orientation_constraints_preserve_length\n");
    for (double deg : {5.0, 30.0, 60.0, 80.0, 120.0}) {
        const double r = deg * M_PI / 180.0, h = 50.0;
        const float x1 = (float)(10 - h * std::cos(r)), y1 = (float)(20 - h * std::sin(r));
        const float x2 = (float)(10 + h * std::cos(r)), y2 = (float)(20 + h * std::sin(r));
        {
            ShapeBox box;
            auto* l = box.create_line(x1, y1, x2, y2, 2, 1, 1, 1);
            check(box.addHorizontal(l), "Yatay kabul edilmeli");
            check(approx(lineLen(l), 100.0, 1e-2), "Yatay: boy korunmalı");
            check(approx(l->y1, 20.0, 1e-2) && approx(l->y2, 20.0, 1e-2), "Yatay: orta noktada döner");
        }
        {
            ShapeBox box;
            auto* l = box.create_line(x1, y1, x2, y2, 2, 1, 1, 1);
            check(box.addVertical(l), "Dikey kabul edilmeli");
            check(approx(lineLen(l), 100.0, 1e-2), "Dikey: boy korunmalı");
            check(approx(l->x1, 10.0, 1e-2) && approx(l->x2, 10.0, 1e-2), "Dikey: orta noktada döner");
        }
        {
            ShapeBox box;
            auto* ref = box.create_line(-50, 200, 50, 200, 2, 1, 1, 1);
            auto* l = box.create_line(x1, y1, x2, y2, 2, 1, 1, 1);
            check(box.addParallel(ref, l), "Paralel kabul edilmeli");
            check(approx(lineLen(l), 100.0, 1e-2), "Paralel: boy korunmalı");
            check(approx(l->y1, l->y2, 1e-3), "Paralel: gerçekten paralel");
            check(approx(ref->y1, 200.0, 1e-3) && approx(lineLen(ref), 100.0, 1e-3),
                  "Paralel: ilk seçilen referans yerinde kalmalı");
        }
    }
}

// 9. teknik resim (2026-11-07, eğik kanallı plaka): TAM KISITLI kanal ekseninin (orijinde
// birleşen 12 + 12, 30°) ucuna, elle konmuş serbest bir dairenin merkezi Çakışık yapılıyor.
// Önce DAİRE seçilince donuk ilk deneme çözümsüz kalıyordu ama açık küçük olduğu için mutlak
// eşiğin altında "başarılı" sayılıyordu: tam kısıtlı eksen kayıyor (orijin pini 0.015,
// boy 11.998), çakışıklık sağlanmıyor, uyarı yok. Seçim sırası sonucu değiştirmemeli.
static const char* kSlotAxisScene = R"JSON({"coincident":[{"members":[{"index":0,"type":"END_POINT"},{"index":1,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":1,"type":"END_POINT"},{"index":2,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":2,"type":"END_POINT"},{"index":3,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":3,"type":"END_POINT"},{"index":0,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":4,"type":"END_POINT"},{"index":5,"type":"START_POINT"}],"pin":"ORIGIN"}],"geometric":[{"index":0,"type":"horizontal"},{"index":2,"type":"horizontal"},{"index":1,"type":"vertical"},{"index":3,"type":"vertical"},{"axisRef":"AXIS_Y","gripA":"END_POINT","gripB":"START_POINT","index":3,"indexB":1,"type":"symmetric"},{"axisRef":"AXIS_X","gripA":"END_POINT","gripB":"START_POINT","index":3,"indexB":3,"type":"symmetric"},{"index":0,"type":"length","value":80.0},{"index":3,"type":"length","value":50.0},{"index":4,"indexB":5,"type":"parallel"},{"axisRef":"AXIS_X","index":5,"type":"angle","value":30.0},{"index":5,"type":"length","value":12.0},{"index":4,"type":"length","value":12.0}],"intersections":[],"shapes":[{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-40.0,"x2":40.0,"y1":25.0,"y2":25.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":40.0,"x2":40.0,"y1":25.0,"y2":-25.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":40.0,"x2":-40.0,"y1":-25.0,"y2":-25.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-40.0,"x2":-40.0,"y1":-25.0,"y2":25.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-10.392304420471191,"x2":3.1116328957914163e-10,"y1":-6.0,"y2":-3.120405409756666e-12},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-2.079621197470516e-10,"x2":10.392304420471191,"y1":-1.4196434826307947e-12,"y2":6.0},{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"radius":5.0546770095825195,"segments":64,"thickness":1.0,"type":"Ring","x":10.357677459716797,"y":6.049820423126221},{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"radius":5.004129409790039,"segments":64,"thickness":1.0,"type":"Ring","x":-10.41704273223877,"y":-5.980312824249268}]})JSON";

static void test_coincident_free_circle_onto_fully_constrained_end() {
    printf("test_coincident_free_circle_onto_fully_constrained_end\n");
    for (int order = 0; order < 2; ++order) {
        ShapeBox box;
        check(box.load(kSlotAxisScene), "Kanal ekseni sahnesi yüklenmeli");
        auto* l4 = dynamic_cast<Line*>(box.shapes[4]);
        auto* l5 = dynamic_cast<Line*>(box.shapes[5]);
        auto* c  = dynamic_cast<Ring*>(box.shapes[6]);
        const bool ok = order == 0 ? box.addCoincident(c, CENTER_POINT_RING, l5, END_POINT)
                                   : box.addCoincident(l5, END_POINT, c, CENTER_POINT_RING);
        box.consumeConstraintWarning();
        check(ok, "Daire merkezi kanal ucuna çakışık yapılabilmeli");
        const double ex = 12.0 * std::cos(M_PI / 6.0), ey = 6.0;
        check(approx(l5->x1, 0.0, 1e-5) && approx(l5->y1, 0.0, 1e-5), "Orijine pinli ortak nokta YERİNDE");
        check(approx(l5->x2, ex, 1e-4) && approx(l5->y2, ey, 1e-4), "Tam kısıtlı eksenin ucu YERİNDE");
        check(approx(lineLen(l4), 12.0, 1e-4) && approx(lineLen(l5), 12.0, 1e-4), "12'lik boylar korunmalı");
        check(approx(c->x, ex, 1e-4) && approx(c->y, ey, 1e-4), "Serbest daire uca gelmeli");
    }
}

// ── YAYIN KENDİ AÇISI: BAĞLI UÇ YERİNDE KALIR (KULLANICI KARARI 2026-12-07) ─────────────────
// Bir ucu bağlı, öbürü serbest yayın açısı değişince bağlı uç yerinde kalır, serbest uç oynar.
// İki uç da bağlı ya da ikisi de serbestse eski davranış (başlangıç korunur). Eski yol
// aşağıdaki legacyArcSweepEdit'te AYNEN taklit edilir: "eski davranış" testleri bit bit kıyaslar.
static void legacyArcSweepEdit(ShapeBox& box, Arc* arc, double deg) {
    box.geometricConstraints.erase(
        std::remove_if(box.geometricConstraints.begin(), box.geometricConstraints.end(),
            [arc](const GeometricConstraint& gc) {
                return gc.type == GC_ANGLE && gc.shape == arc && gc.shapeB == nullptr && gc.axisRef == CMC_GRIP;
            }),
        box.geometricConstraints.end());
    box.geometricConstraints.push_back({GC_ANGLE, arc, nullptr, NONE, NONE, deg, CMC_GRIP});
    arc->setSweepAngleKeepingStart(deg * M_PI / 180.0);
    ConstraintSolver::settleAfterDimensionChange(&box);
}

// Sahnedeki bütün şekillerin bütün koordinatları (bit bit kıyas için).
static std::vector<double> sceneCoords(ShapeBox& box) {
    std::vector<double> v;
    for (Shape* s : box.shapes) {
        if (auto* l = dynamic_cast<Line*>(s)) { v.insert(v.end(), {l->x1, l->y1, l->x2, l->y2}); }
        else if (auto* a = dynamic_cast<Arc*>(s)) {
            v.insert(v.end(), {a->getCenterX(), a->getCenterY(), a->getRadius(), a->getStartAngle(), a->getSweepAngle()});
        }
    }
    return v;
}

// Yayın grip'i, merkez + yarıçap + açıdan beklenen yerde mi?
static double arcGripOffAngle(ShapeBox& box, Arc* arc, ShapeType grip, double angRad) {
    double gx, gy; box.getGripPosition(arc, grip, gx, gy);
    return std::hypot(gx - (arc->getCenterX() + arc->getRadius() * std::cos(angRad)),
                      gy - (arc->getCenterY() + arc->getRadius() * std::sin(angRad)));
}

// Orijine çivili, yatay, boyu 20 (tam kısıtlı) çizgi: (0,0) → (20,0).
static Line* fixedBar(ShapeBox& box) {
    auto* l = box.create_line(0, 0, 20, 0, 2.0f, 1, 1, 1);
    box.addCoincidentToAxis(CMC_ORIGIN, l, START_POINT);
    box.addHorizontal(l);
    box.addLength(l, 20.0);
    return l;
}

// (i) Bitiş ucu tam kısıtlı bir çizginin ucuna Çakışık, başlangıç serbest: bitiş ve çizgi kıpırdamaz.
static void test_arc_self_angle_keeps_bound_end() {
    printf("test_arc_self_angle_keeps_bound_end\n");
    ShapeBox box;
    Line* bar = fixedBar(box);
    // Merkez (30,0), r 10: başlangıç (30,10) = 90°, bitiş (20,0) = 180°, süpürme 90°.
    Arc* arc = box.create_arc(30, 0, 30, 10, 20, 0, 2.0f, 1, 1, 1);
    box.linkCoincident(arc, END_POINT, bar, END_POINT);
    box.consumeConstraintWarning();
    check(!AngleConstraint::arcEndIsBound(&box, arc, START_POINT), "(i) başlangıç ucu serbest sayılmalı");
    check(AngleConstraint::arcEndIsBound(&box, arc, END_POINT), "(i) bitiş ucu (çizgi ucuna Çakışık) bağlı sayılmalı");
    const double barX1 = bar->x1, barY1 = bar->y1, barX2 = bar->x2, barY2 = bar->y2;
    double ex0, ey0; box.getGripPosition(arc, END_POINT, ex0, ey0);
    for (double deg : {90.0, 45.0}) {
        check(box.addAngle(arc, nullptr, CMC_GRIP, deg), "(i) yay açısı kabul edilmeli");
        check(box.consumeConstraintWarning().empty(), "(i) uyarı çıkmamalı");
        double ex, ey; box.getGripPosition(arc, END_POINT, ex, ey);
        const double endMove = std::hypot(ex - ex0, ey - ey0);
        const double barMove = std::max({std::fabs(bar->x1 - barX1), std::fabs(bar->y1 - barY1),
                                         std::fabs(bar->x2 - barX2), std::fabs(bar->y2 - barY2)});
        printf("  [ÖLÇÜM] %.0f°: bitiş kayması %.3g, çizgi kayması %.3g, süpürme %.12f°\n",
               deg, endMove, barMove, arc->getSweepAngle() * 180.0 / M_PI);
        check(endMove < 1e-9, "(i) bitiş ucu KIPIRDAMAMALI");
        check(barMove < 1e-9, "(i) çizgi KIPIRDAMAMALI");
        check(std::fabs(arc->getSweepAngle() * 180.0 / M_PI - deg) < 1e-9, "(i) süpürme yeni açıda olmalı");
        // Başlangıç ucu yeni açıda: bitiş açısı (180°) − süpürme.
        check(arcGripOffAngle(box, arc, START_POINT, M_PI - deg * M_PI / 180.0) < 1e-9,
              "(i) başlangıç ucu yeni açıda (bitiş − süpürme) olmalı");
        check(std::hypot(arc->getCenterX() - 30.0, arc->getCenterY()) < 1e-9 && std::fabs(arc->getRadius() - 10.0) < 1e-9,
              "(i) merkez ve yarıçap kıpırdamamalı");
    }
}

// (ii)–(iv) eski davranış: aynı sahne iki kopyada, biri yeni kodla, biri eski yolla — sonuç bit bit aynı.
enum class ArcEnds { StartBound, BothFree, BothBound };
static Arc* buildArcEndsScene(ShapeBox& box, ArcEnds kind) {
    if (kind == ArcEnds::BothFree)
        return box.create_arc(30, 0, 30, 10, 20, 0, 2.0f, 1, 1, 1);
    Line* bar = fixedBar(box);
    // Merkez (30,0), r 10: başlangıç (20,0) = 180°, bitiş (30,-10) = 270°.
    Arc* arc = box.create_arc(30, 0, 20, 0, 30, -10, 2.0f, 1, 1, 1);
    box.linkCoincident(arc, START_POINT, bar, END_POINT);
    if (kind == ArcEnds::BothBound) {
        // Bitiş ucu ikinci, tam kısıtlı çizginin ucunda: (30,-10) → (50,-10).
        auto* bar2 = box.create_line(30, -10, 50, -10, 2.0f, 1, 1, 1);
        box.addFixedPoint(bar2, START_POINT, 30.0, -10.0);
        box.addHorizontal(bar2);
        box.addLength(bar2, 20.0);
        box.linkCoincident(arc, END_POINT, bar2, START_POINT);
    }
    box.consumeConstraintWarning();
    return arc;
}

static void test_arc_self_angle_old_behavior_cases() {
    printf("test_arc_self_angle_old_behavior_cases\n");
    struct Case { ArcEnds kind; const char* name; bool sBound, eBound; };
    const Case cases[] = {
        {ArcEnds::StartBound, "(ii) başlangıç bağlı, bitiş serbest", true,  false},
        {ArcEnds::BothFree,   "(iii) iki uç serbest",                false, false},
        {ArcEnds::BothBound,  "(iv) iki uç bağlı",                   true,  true},
    };
    for (const Case& c : cases) {
        ShapeBox fresh, legacy;
        Arc* a = buildArcEndsScene(fresh, c.kind);
        Arc* b = buildArcEndsScene(legacy, c.kind);
        check(AngleConstraint::arcEndIsBound(&fresh, a, START_POINT) == c.sBound &&
              AngleConstraint::arcEndIsBound(&fresh, a, END_POINT) == c.eBound,
              std::string(c.name) + ": bağlı uç sınıflaması");
        double sx0, sy0; fresh.getGripPosition(a, START_POINT, sx0, sy0);
        for (double deg : {90.0, 45.0}) {
            const bool ok = fresh.addAngle(a, nullptr, CMC_GRIP, deg);
            const std::string warn = fresh.consumeConstraintWarning();
            legacyArcSweepEdit(legacy, b, deg);
            legacy.consumeConstraintWarning();
            check(ok, std::string(c.name) + ": açı kabul edilmeli");
            check(sceneCoords(fresh) == sceneCoords(legacy),
                  std::string(c.name) + ": sonuç eski yolla BİT BİT aynı olmalı");
            double sx, sy, ex, ey;
            fresh.getGripPosition(a, START_POINT, sx, sy);
            fresh.getGripPosition(a, END_POINT, ex, ey);
            printf("  [ÖLÇÜM] %s, %.0f°: süpürme %.9f°, başlangıç (%.6f, %.6f) kayma %.3g, bitiş (%.6f, %.6f), "
                   "merkez (%.6f, %.6f) r %.6f%s%s\n", c.name, deg, a->getSweepAngle() * 180.0 / M_PI,
                   sx, sy, std::hypot(sx - sx0, sy - sy0), ex, ey, a->getCenterX(), a->getCenterY(), a->getRadius(),
                   warn.empty() ? "" : ", uyarı: ", warn.c_str());
            check(std::fabs(a->getSweepAngle() * 180.0 / M_PI - deg) < 1e-6, std::string(c.name) + ": süpürme yeni açıda");
            if (c.kind != ArcEnds::BothBound)
                check(std::hypot(sx - sx0, sy - sy0) < 1e-9, std::string(c.name) + ": başlangıç ucu yerinde kalmalı");
        }
    }
}

// (v) 1 serbestlikli mekanizma: orijine çivili, boyu ölçülü, SERBEST dönen kol; yayın merkezi Sabit Nokta,
// yarıçapı serbest; yayın bitiş ucu kolun ucunda. Eskiden açı değişince bitiş ucu yeni yere ön-konumlanıyor,
// çözücü kolu döndürerek karşılıyordu. Artık kol dönmez.
static void buildCrankArc(ShapeBox& box, Line*& crank, Arc*& arc) {
    // Kol (0,0) → (20·cos60°, 20·sin60°) = (10, 17.3205); merkez (30,0) — uzaklık √(400+300) ≈ 26.458.
    const double cx = 10.0, cy = 20.0 * std::sin(M_PI / 3.0);
    crank = box.create_line(0, 0, cx, cy, 2.0f, 1, 1, 1);
    box.addCoincidentToAxis(CMC_ORIGIN, crank, START_POINT);
    box.addLength(crank, 20.0);
    const double r = std::hypot(cx - 30.0, cy);
    const double endAng = std::atan2(cy, cx - 30.0);          // ≈ 139.1°
    const double startAng = endAng - M_PI / 2.0;              // süpürme 90°
    arc = box.create_arc(30, 0, 30 + r * std::cos(startAng), r * std::sin(startAng), cx, cy, 2.0f, 1, 1, 1);
    box.addFixedPoint(arc, CENTER_POINT_ARC, 30.0, 0.0);
    box.linkCoincident(arc, END_POINT, crank, END_POINT);
    box.consumeConstraintWarning();
}

static void test_arc_self_angle_does_not_turn_a_mechanism() {
    printf("test_arc_self_angle_does_not_turn_a_mechanism\n");
    ShapeBox box, legacy;
    Line *crank, *crankL; Arc *arc, *arcL;
    buildCrankArc(box, crank, arc);
    buildCrankArc(legacy, crankL, arcL);
    check(AngleConstraint::arcEndIsBound(&box, arc, END_POINT) && !AngleConstraint::arcEndIsBound(&box, arc, START_POINT),
          "(v) bitiş bağlı, başlangıç serbest sayılmalı");
    auto crankDeg = [](Line* l) { return std::atan2(l->y2 - l->y1, l->x2 - l->x1) * 180.0 / M_PI; };
    const double a0 = crankDeg(crank);
    for (double deg : {90.0, 45.0, 120.0}) {
        check(box.addAngle(arc, nullptr, CMC_GRIP, deg), "(v) yay açısı kabul edilmeli");
        check(box.consumeConstraintWarning().empty(), "(v) uyarı çıkmamalı");
        legacyArcSweepEdit(legacy, arcL, deg);
        legacy.consumeConstraintWarning();
        printf("  [ÖLÇÜM] %.0f°: kol açısı yeni %.12f° (değişim %.3g°), eski yol %.6f°\n",
               deg, crankDeg(crank), crankDeg(crank) - a0, crankDeg(crankL));
        check(std::fabs(crankDeg(crank) - a0) < 1e-9, "(v) kol DÖNMEMELİ");
        check(std::fabs(lineLen(crank) - 20.0) < 1e-9, "(v) kol boyu korunmalı");
        check(std::fabs(arc->getSweepAngle() * 180.0 / M_PI - deg) < 1e-9, "(v) süpürme yeni açıda");
        double ex, ey; box.getGripPosition(arc, END_POINT, ex, ey);
        check(std::hypot(ex - crank->x2, ey - crank->y2) < 1e-9, "(v) bitiş ucu kolun ucunda kalmalı");
    }
    check(std::fabs(crankDeg(crankL) - a0) > 1e-3,
          "(v) KARŞILAŞTIRMA: eski yol kolu döndürüyordu (bu test o hatayı yakalıyor)");
}


void register_dimensions_angles() {
    RUN(test_orientation_constraints_preserve_length);
    RUN(test_parallel_equal_length);
    RUN(test_equal_radius);
    RUN(test_equal_radius_and_concentric_together_make_circles_identical);
    RUN(test_short_edge_below_two_units_can_be_dimensioned);
    RUN(test_tangent_near_miss_on_fully_constrained_boss);
    RUN(test_dimension_label_layout);
    RUN(test_angle_dialog_default_matches_solver);
    RUN(test_coincident_free_circle_onto_fully_constrained_end);
    RUN(test_undo_does_not_crash_or_dangle);
    RUN(test_length_constraint);
    RUN(test_length_update_in_place);
    RUN(test_radius_constraint);
    RUN(test_distance_point_point);
    RUN(test_distance_to_origin);
    RUN(test_distance_to_axis);
    RUN(test_distance_to_axis_rejects_degenerate);
    RUN(test_distance_to_axis_identity);
    RUN(test_distance_to_axis_save_load);
    RUN(test_dimensioned_point_cannot_be_dragged_away);
    RUN(test_partially_dimensioned_point_slides);
    RUN(test_fully_constrained_flags);
    RUN(test_fully_constrained_survives_undo_redo);
    RUN(test_distance_mixed_grip_types);
    RUN(test_distance_point_to_line_perpendicular);
    RUN(test_length_conflict_rejected);
    RUN(test_save_load_roundtrip_dimensions);
    RUN(test_undo_after_dimension_add);
    RUN(test_length_constraint_survives_endpoint_drag);
    RUN(test_is_radius_locked);
    RUN(test_two_axis_pinned_points_maintain_distance_when_dragged);
    RUN(test_axis_pin_plus_distance_to_fixed_point_reverts);
    RUN(test_angle_line_line);
    RUN(test_angle_preserves_shared_vertex);
    RUN(test_angle_with_hv_locked_line_order_independent);
    RUN(test_angle_pivot_yields_to_independent_axis_pin);
    RUN(test_angle_drag_shared_joint_not_stuck);
    RUN(test_angle_between_regular_polygon_edges_uses_interior_convention);
    RUN(test_angle_line_axis);
    RUN(test_angle_arc_self);
    RUN(test_angle_survives_endpoint_drag);
    RUN(test_is_angle_locked);
    RUN(test_angle_update_in_place);
    RUN(test_triangle_two_45_angles_then_origin_pin);
    RUN(test_angle_pivot_preference_leaves_translation_free);
    RUN(test_rejected_dimension_edit_preserves_previous);
    RUN(test_sliding_angled_line_preserves_its_length);
    RUN(test_infeasible_drag_does_not_stretch_a_dimension);
    RUN(test_angle_pivot_is_topological_not_distance_based);
    RUN(test_distance_constrained_neighbour_follows_single_shape_drag);
    RUN(test_multi_drag_does_not_move_fully_constrained_shapes);
    RUN(test_angle_validation_rejected);
    RUN(test_save_load_roundtrip_angle);
    RUN(test_angle_of_crossing_lines_uses_the_small_side);
    RUN(test_large_angle_edit_steps_to_solution);
    RUN(test_body_beats_dimension_label_margin);
    RUN(test_equal_length_tool_merged_with_equal_radius);
    RUN(test_length_constraint_not_inherited_by_copies);
    RUN(test_angle_order_independent_minimal_rotation);
    RUN(test_distance_between_own_endpoints);
    RUN(test_origin_axis_pinned_line_accepts_dimensions);
    RUN(test_explicit_length_beats_collapse_barrier);
    RUN(test_leg_length_dimension_drives_profile_height);
    RUN(test_conflicting_height_dimension_rejected_without_touching_geometry);
    RUN(test_height_dimension_can_be_changed_and_legs_follow);
    RUN(test_top_length_dimension_can_be_changed);
    RUN(test_dimension_on_large_component_settles_below_threshold);
    RUN(test_recalculate_all_clears_drag_residue);
    RUN(test_recalculate_all_is_a_noop_on_a_settled_scene);
    RUN(test_recalculate_all_adds_no_constraints_and_survives_conflict);
    RUN(test_fully_constrained_flag_is_per_shape_not_per_component);
    RUN(test_axis_distance_keeps_its_side_when_dragged);
    RUN(test_line_dimensioned_to_axis_cannot_be_dragged_across);
    RUN(test_point_pair_distance_keeps_its_side);
    RUN(test_point_to_line_distance_keeps_its_side);
    RUN(test_radial_distances_have_no_side_and_stay_free);
    RUN(test_distance_side_survives_save_load);
    RUN(test_redimensioning_adopts_the_new_side);
    RUN(test_copies_can_be_constrained_and_dimension_propagates);
    RUN(test_large_dimension_edit_steps_to_solution);
    RUN(test_dimension_label_never_hides_the_real_value);
    RUN(test_full_circle_arc_has_no_angle_channel);
    RUN(test_pinned_arc_sweep_yields_to_a_changed_dimension);
    RUN(test_arc_sweep_dimension_is_defended);
    RUN(test_unsatisfiable_dimension_warns_without_rolling_back);
    RUN(test_satisfiable_dimension_change_stays_silent);
    RUN(test_tangent_does_not_fling_a_pinned_dimensioned_circle_away);
    RUN(test_tangent_to_a_fully_constrained_body_moves_the_line);
    RUN(test_scene_bounds_grows_for_dragged_dimension_labels);
    RUN(test_arc_self_angle_keeps_bound_end);
    RUN(test_arc_self_angle_old_behavior_cases);
    RUN(test_arc_self_angle_does_not_turn_a_mechanism);
}
