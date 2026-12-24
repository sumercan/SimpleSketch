// test_constraints.cpp — konu dosyası (tools/split_tests.py ile main.cpp'den çıkarıldı, 2026-11-19; testler AYNEN).
// Yeni test: işlevi buraya ekle + register_constraints() içine RUN(test_adi); yaz.
#include "test_common.h"


static void test_horizontal_vertical() {
    printf("test_horizontal_vertical\n");
    ShapeBox box;
    auto* l1 = box.create_line(0, 0, 100, 37, 2.0f, 1, 1, 1);
    check(box.addHorizontal(l1), "addHorizontal başarılı dönmeli");
    check(approx(l1->y1, l1->y2), "H sonrası y1==y2");

    auto* l2 = box.create_line(0, 0, 37, 100, 2.0f, 1, 1, 1);
    check(box.addVertical(l2), "addVertical başarılı dönmeli");
    check(approx(l2->x1, l2->x2), "V sonrası x1==x2");
}

static void test_concentric() {
    printf("test_concentric\n");
    ShapeBox box;
    auto* r1 = box.create_ring(-50, 20, 10, 2.0f, 32, 1, 1, 1);
    auto* r2 = box.create_ring(60, -30, 25, 2.0f, 32, 1, 1, 1);
    float r1r0 = r1->radius, r2r0 = r2->radius;
    check(box.addConcentric(r1, r2), "addConcentric (ring,ring) başarılı dönmeli");
    check(approx(r1->x, r2->x, 0.1) && approx(r1->y, r2->y, 0.1), "Concentric sonrası merkezler eşit");
    check(approx(r1->radius, r1r0, 0.5) && approx(r2->radius, r2r0, 0.5),
          "Concentric yarıçaplara DOKUNMAMALI (farklı kalmalı)");

    // Arc/Ring karışık çift de kabul edilmeli (GC_TANGENT/GC_EQUAL_RADIUS ile aynı tip kuralı)
    auto* arc = box.create_arc(300, 300, 310, 300, 300, 310, 2.0f, 1, 1, 1); // merkez (300,300)
    auto* ring = box.create_ring(300, -300, 40, 2.0f, 32, 1, 1, 1);
    check(box.addConcentric(arc, ring), "addConcentric (arc,ring) başarılı dönmeli");
    check(approx(arc->getCenterX(), ring->x, 0.1) && approx(arc->getCenterY(), ring->y, 0.1),
          "Concentric (arc,ring) sonrası merkezler eşit");

    // Reddedilmesi gerekenler: aynı şekil, çizgi, ve zaten kurulu aynı çift
    check(!box.addConcentric(r1, r1), "Aynı şekle Concentric kurulamamalı");
    auto* line = box.create_line(0, 0, 10, 0, 2.0f, 1, 1, 1);
    check(!box.addConcentric(r1, line), "Çizgiyle Concentric kurulamamalı");
    check(!box.addConcentric(r1, r2), "Aynı çift ikinci kez kurulamamalı (zaten var)");

    // JSON round-trip
    std::string json1 = box.save();
    ShapeBox box2;
    check(box2.load(json1), "load() başarılı dönmeli (concentric)");
    check(box2.geometricConstraints.size() == box.geometricConstraints.size(),
          "geometricConstraints sayısı aynı (concentric round-trip)");
    std::string json2 = box2.save();
    check(json1 == json2, "save(load(save())) == save() (concentric round-trip idempotent)");
}

// 2026-08-27, kullanıcı bulgusu: bir noktayı Sabit Nokta yaptıktan sonra YENİ bir
// çizgi çizip o çizginin ucunu (İLK dokunuşla, yani "master") o sabit noktayla
// (İKİNCİ dokunuş, "slave") çakışık yaptığında "sabit noktanın konumu değişiyor".
// Kök neden: addCoincident tıklama SIRASINA göre ilk tıklanan tarafı wholeShapeFixed
// ANCHOR yapıyordu — sabit nokta "slave" (ikinci tıklanan) olunca kendi GC_FIXED_POINT
// residual'ı ile "master"ın (yeni çizginin ucu) konumuna eşitleyen coincident residual'ı
// ÇATIŞIYOR, least-squares bunları ORTALIYORDU. AYNI kök neden eksen/orijin pinleri
// için de geçerli (GC_FIXED_POINT'e özgü değil) — ikisi de bu testte doğrulanıyor.
static void test_coincident_preserves_existing_pin_regardless_of_tap_order() {
    printf("test_coincident_preserves_existing_pin_regardless_of_tap_order\n");

    // Sabit Nokta + yeni çizgi MASTER (ilk tıklanan) olursa da sabit nokta yerinde kalmalı.
    ShapeBox box;
    auto* pt = box.create_point(0, 0, 1, 1, 1, 3.0f);
    box.addFixedPoint(pt, BODY_POINT, 50.0f, 50.0f);
    auto* line = box.create_line(200, 200, 300, 200, 2.0f, 1, 1, 1);
    box.addCoincident(line, START_POINT, pt, BODY_POINT); // line=master, pt=slave
    check(approx(pt->x, 50.0f, 0.05) && approx(pt->y, 50.0f, 0.05),
          "FixedPoint + Coincident (yeni çizgi master): sabit nokta YERİNDE kalmalı");
    check(approx(line->x1, 50.0f, 0.05) && approx(line->y1, 50.0f, 0.05),
          "FixedPoint + Coincident (yeni çizgi master): çizgi ucu sabit noktaya gitmeli");

    // Aynı senaryo, sabit nokta İLK tıklanan (master) olursa da (kontrol — regresyon değildi
    // ama aynı davranış korunmalı).
    ShapeBox box2;
    auto* pt2 = box2.create_point(0, 0, 1, 1, 1, 3.0f);
    box2.addFixedPoint(pt2, BODY_POINT, 50.0f, 50.0f);
    auto* line2 = box2.create_line(200, 200, 300, 200, 2.0f, 1, 1, 1);
    box2.addCoincident(pt2, BODY_POINT, line2, START_POINT); // pt2=master, line2=slave
    check(approx(pt2->x, 50.0f, 0.05) && approx(pt2->y, 50.0f, 0.05),
          "FixedPoint + Coincident (sabit nokta master): sabit nokta YERİNDE kalmalı");
    check(approx(line2->x1, 50.0f, 0.05) && approx(line2->y1, 50.0f, 0.05),
          "FixedPoint + Coincident (sabit nokta master): çizgi ucu sabit noktaya gitmeli");

    // AYNI kök neden — eksen/orijin pini için de (GC_FIXED_POINT'e özgü DEĞİL).
    ShapeBox box3;
    auto* pt3 = box3.create_point(0, 0, 1, 1, 1, 3.0f);
    box3.addCoincidentToAxis(CMC_ORIGIN, pt3, BODY_POINT);
    auto* line3 = box3.create_line(200, 200, 300, 200, 2.0f, 1, 1, 1);
    box3.addCoincident(line3, START_POINT, pt3, BODY_POINT); // line3=master, pt3=slave
    check(approx(pt3->x, 0.0f, 0.05) && approx(pt3->y, 0.0f, 0.05),
          "Orijin pini + Coincident (yeni çizgi master): pinli nokta YERİNDE (orijinde) kalmalı");
    check(approx(line3->x1, 0.0f, 0.05) && approx(line3->y1, 0.0f, 0.05),
          "Orijin pini + Coincident (yeni çizgi master): çizgi ucu orijine gitmeli");
}

// İki farklı sabit nokta (FARKLI hedeflerle) Coincident ile birleştirilmeye
// çalışılırsa: matematiksel olarak İKİSİ BİRDEN sağlanamaz (nokta iki farklı yerde
// olamaz) — sessizce bir uzlaşıya (yanlış konum) DÜŞMEZ, addCoincident AÇIKÇA
// reddeder (bkz. CoincidentConstraint.cpp'deki getFixedPointTarget kontrolü). Aynı
// eksen/orijin-pin çakışması reddinin (test_conflicting_axis_pins_rejected) Sabit
// Nokta karşılığı.
static void test_two_different_fixed_points_coincident_rejected() {
    printf("test_two_different_fixed_points_coincident_rejected\n");
    ShapeBox box;
    auto* p1 = box.create_point(0, 0, 1, 1, 1, 3.0f);
    auto* p2 = box.create_point(100, 100, 1, 1, 1, 3.0f);
    check(box.addFixedPoint(p1, BODY_POINT, 10.0f, 10.0f), "p1 sabitlenmeli");
    check(box.addFixedPoint(p2, BODY_POINT, 90.0f, 90.0f), "p2 sabitlenmeli (FARKLI hedef)");

    size_t groupsBefore = box.coincidentGroups.size();
    box.addCoincident(p1, BODY_POINT, p2, BODY_POINT);
    check(box.coincidentGroups.size() == groupsBefore, "Çelişkili sabit noktalar BİRLEŞTİRİLMEMELİ");
    check(!box.consumeConstraintWarning().empty(), "Çelişki uyarısı üretilmeli");
    check(approx(p1->x, 10.0f, 0.05) && approx(p1->y, 10.0f, 0.05), "p1 KENDİ hedefinde kalmalı (reddedildi)");
    check(approx(p2->x, 90.0f, 0.05) && approx(p2->y, 90.0f, 0.05), "p2 KENDİ hedefinde kalmalı (reddedildi)");
}

// Sabit Nokta, TEĞET bir dairenin MERKEZİNDE: merkez sabitlenince yarıçap teğetliği
// sağlayacak şekilde AYARLANMALI (merkez konumu residual'ı ile yarıçap residual'ı
// FARKLI kanallar — çatışmamalı).
static void test_fixed_point_on_tangent_circle_center_still_tangent() {
    printf("test_fixed_point_on_tangent_circle_center_still_tangent\n");
    ShapeBox box;
    auto* line = box.create_line(-200, 0, 200, 0, 2.0f, 1, 1, 1); // y=0 yatay
    auto* ring = box.create_ring(0, 30, 10, 2.0f, 32, 1, 1, 1);
    check(box.addFixedPoint(ring, CENTER_POINT_RING, 50.0f, 40.0f), "Halka merkezi sabitlenmeli");
    check(box.addTangent(line, ring), "Sabit merkezli halka çizgiye teğet yapılabilmeli");

    check(approx(ring->x, 50.0f, 0.05) && approx(ring->y, 40.0f, 0.05),
          "Merkez SABİT hedefte kalmalı (Teğet ekleme merkezi kaydırmamalı)");
    check(approx(perpDist(ring->x, ring->y, line), ring->radius, 0.5),
          "Teğetlik yarıçap AYARLANARAK sağlanmalı (merkeze dokunulmadan)");
}

// Üç dairelik eş-merkezli ZİNCİR (A-B, B-C) — hepsi TEK bir noktada birleşmeli
// (transitivite: A ve C doğrudan bağlı olmasa da B üzerinden aynı yere gelmeli).
static void test_concentric_chain_of_three_circles_converges() {
    printf("test_concentric_chain_of_three_circles_converges\n");
    ShapeBox box;
    auto* a = box.create_ring(-50, -50, 5, 2.0f, 32, 1, 1, 1);
    auto* b = box.create_ring(0, 0, 15, 2.0f, 32, 1, 1, 1);
    auto* c = box.create_ring(80, 80, 25, 2.0f, 32, 1, 1, 1);
    check(box.addConcentric(a, b), "A-B eş merkezli kurulmalı");
    check(box.addConcentric(b, c), "B-C eş merkezli kurulmalı");

    check(approx(a->x, b->x, 0.5) && approx(a->y, b->y, 0.5), "A ve B merkezleri çakışmalı");
    check(approx(b->x, c->x, 0.5) && approx(b->y, c->y, 0.5), "B ve C merkezleri çakışmalı");
    check(approx(a->x, c->x, 0.5) && approx(a->y, c->y, 0.5),
          "A ve C de (doğrudan bağlı olmasalar da, B üzerinden) çakışmalı");
}

static void test_fixed_point() {
    printf("test_fixed_point\n");
    ShapeBox box;
    auto* line = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    check(box.addFixedPoint(line, START_POINT, -37.5f, 12.25f), "addFixedPoint (line start) başarılı dönmeli");
    check(approx(line->x1, -37.5f, 0.05) && approx(line->y1, 12.25f, 0.05),
          "FixedPoint sonrası start hedef koordinata gitmeli");

    auto* ring = box.create_ring(0, 0, 15, 2.0f, 32, 1, 1, 1);
    check(box.addFixedPoint(ring, CENTER_POINT_RING, 200.0f, -80.0f), "addFixedPoint (ring center) başarılı dönmeli");
    check(approx(ring->x, 200.0f, 0.05) && approx(ring->y, -80.0f, 0.05),
          "FixedPoint sonrası ring merkezi hedef koordinata gitmeli");

    auto* arc = box.create_arc(0, 0, 10, 0, 0, 10, 2.0f, 1, 1, 1);
    check(box.addFixedPoint(arc, CENTER_POINT_ARC, -5.0f, -5.0f), "addFixedPoint (arc center) başarılı dönmeli");
    check(approx(arc->getCenterX(), -5.0f, 0.05) && approx(arc->getCenterY(), -5.0f, 0.05),
          "FixedPoint sonrası arc merkezi hedef koordinata gitmeli");

    // Aynı grip'e TEKRAR uygulamak (yeni bir değerle) YERİNDE günceller, ikinci bir
    // kısıtlama EKLEMEZ — addLength/addRadius'un "erase-then-push" deseniyle aynı.
    // NOT: hedef DİĞER testlerle aynı ölçekte tutuldu (~10-100 birim) — çok büyük bir
    // sıçrama (ör. 1000 birim) kAnchorWeightRatio'nun (bkz. ConstraintSolver.h, KASITLI
    // küçük bir düzenlileştirme terimi) mutlak etkisini epsilon=0.05'in üzerine çıkarır;
    // bu solver bug'ı DEĞİL, ölçekle orantılı beklenen bir davranış.
    size_t countBefore = box.geometricConstraints.size();
    check(box.addFixedPoint(line, START_POINT, 30.0f, 45.0f), "Aynı grip'e ikinci FixedPoint başarılı dönmeli");
    check(box.geometricConstraints.size() == countBefore, "İkinci FixedPoint YENİ bir kısıtlama eklememeli (yerinde günceller)");
    check(approx(line->x1, 30.0f, 0.05) && approx(line->y1, 45.0f, 0.05),
          "İkinci FixedPoint sonrası YENİ hedefe gitmeli");

    // Reddedilmesi gereken: geçersiz grip tipi (BODY_LINE bir grip değil)
    check(!box.addFixedPoint(line, BODY_LINE, 0.0f, 0.0f), "Geçersiz grip tipiyle FixedPoint kurulamamalı");

    // JSON round-trip: negatif/ondalık değerler (dimensionValueToApply'ın aksine
    // burada pozitiflik kısıtı YOK — bu senaryo tam da onu doğruluyor)
    std::string json1 = box.save();
    ShapeBox box2;
    check(box2.load(json1), "load() başarılı dönmeli (fixed_point)");
    check(box2.geometricConstraints.size() == box.geometricConstraints.size(),
          "geometricConstraints sayısı aynı (fixed_point round-trip)");
    auto* ringB = dynamic_cast<Ring*>(box2.shapes[1]);
    check(ringB != nullptr && approx(ringB->x, 200.0f, 0.05) && approx(ringB->y, -80.0f, 0.05),
          "ring merkezi round-trip'te korunmalı (fixed_point)");
    std::string json2 = box2.save();
    check(json1 == json2, "save(load(save())) == save() (fixed_point round-trip idempotent)");
}

static void test_tangent_single_line() {
    printf("test_tangent_single_line\n");
    ShapeBox box;
    auto* line = box.create_line(-200, 0, 200, 0, 2.0f, 1, 1, 1); // yatay çizgi, y=0
    auto* ring = box.create_ring(0, 50, 10, 2.0f, 32, 1, 1, 1);   // r=10, çizgiden 50 uzakta
    check(box.addTangent(line, ring), "addTangent (line,ring) başarılı dönmeli");
    check(approx(perpDist(ring->x, ring->y, line), ring->radius, 0.1),
          "Teğet sonrası dik mesafe == yarıçap");
}

static void test_tangent_circle_circle() {
    printf("test_tangent_circle_circle\n");
    ShapeBox box;
    auto* r1 = box.create_ring(0, 0, 10, 2.0f, 32, 1, 1, 1);
    auto* r2 = box.create_ring(100, 0, 10, 2.0f, 32, 1, 1, 1);
    check(box.addTangent(r1, r2), "addTangent (ring,ring) başarılı dönmeli");
    double dx = r1->x - r2->x, dy = r1->y - r2->y;
    double dist = std::sqrt(dx*dx + dy*dy);
    check(approx(dist, r1->radius + r2->radius, 0.1), "Daire-daire teğetlik: dist == r1+r2");
}

// KÖK SENARYO: 2 çizgi + aralarında birbirine ve her iki çizgiye teğet 2 daire,
// sonra çizgileri paralel yap. Bu oturumda 3 kez art arda hataya yol açan senaryo.
static void test_two_circles_between_two_lines_then_parallel() {
    printf("test_two_circles_between_two_lines_then_parallel (kök regresyon senaryosu)\n");
    ShapeBox box;
    // İki çizgi kasıtlı olarak PARALEL DEĞİL başlıyor (asıl zorluk burada)
    auto* l1 = box.create_line(-300, -60, 300, -40, 2.0f, 1, 1, 1);
    auto* l2 = box.create_line(-300,  60, 300,  80, 2.0f, 1, 1, 1);
    auto* c1 = box.create_ring(-50, 0, 20, 2.0f, 32, 1, 1, 1);
    auto* c2 = box.create_ring( 50, 0, 20, 2.0f, 32, 1, 1, 1);

    check(box.addTangent(c1, c2), "c1-c2 teğet eklenmeli");
    check(box.addTangent(l1, c1), "l1-c1 teğet eklenmeli");
    check(box.addTangent(l2, c1), "l2-c1 teğet eklenmeli");
    check(box.addTangent(l1, c2), "l1-c2 teğet eklenmeli");
    check(box.addTangent(l2, c2), "l2-c2 teğet eklenmeli");

    // Şimdi asıl kritik adım: çizgileri paralel yap
    bool parallelOk = box.addParallel(l1, l2);
    check(parallelOk, "addParallel(l1,l2) başarılı dönmeli (çelişki bildirmemeli)");

    // TÜM teğetlik + paralellik ilişkileri hâlâ geçerli olmalı, HİÇBİR daire
    // kaybolmamalı (yarıçap 1e-3 tabanına düşmemeli — "kayboluyor" bunun belirtisiydi)
    double adx = l1->x2-l1->x1, ady = l1->y2-l1->y1, bdx = l2->x2-l2->x1, bdy = l2->y2-l2->y1;
    check(approx(adx*bdy - ady*bdx, 0.0, 2.0), "Çizgiler paralel kalmalı");
    check(c1->radius > 1.0, "c1 yarıçapı dejenere (neredeyse sıfır) OLMAMALI");
    check(c2->radius > 1.0, "c2 yarıçapı dejenere (neredeyse sıfır) OLMAMALI");
    check(approx(perpDist(c1->x, c1->y, l1), c1->radius, 0.5), "c1-l1 teğetliği korunmalı");
    check(approx(perpDist(c1->x, c1->y, l2), c1->radius, 0.5), "c1-l2 teğetliği korunmalı");
    check(approx(perpDist(c2->x, c2->y, l1), c2->radius, 0.5), "c2-l1 teğetliği korunmalı");
    check(approx(perpDist(c2->x, c2->y, l2), c2->radius, 0.5), "c2-l2 teğetliği korunmalı");
    double dx = c1->x-c2->x, dy = c1->y-c2->y;
    check(approx(std::sqrt(dx*dx+dy*dy), c1->radius+c2->radius, 0.5), "c1-c2 teğetliği korunmalı");
}

// KÖK SENARYO 2: daire iki çizgiye teğetken merkezi eksene çakıştırılıyor.
// addCoincidentToAxis eskiden enforceConstraints'i hiç çağırmıyordu.
static void test_tangent_then_coincident_to_axis() {
    printf("test_tangent_then_coincident_to_axis (asıl tetikleyici senaryo)\n");
    ShapeBox box;
    auto* l1 = box.create_line(-300, -50, 300, -30, 2.0f, 1, 1, 1);
    auto* l2 = box.create_line(-300,  50, 300,  70, 2.0f, 1, 1, 1);
    auto* ring = box.create_ring(0, 0, 15, 2.0f, 32, 1, 1, 1);

    check(box.addTangent(l1, ring), "l1-ring teğet eklenmeli");
    check(box.addTangent(l2, ring), "l2-ring teğet eklenmeli");

    box.addCoincidentToAxis(CMC_AXIS_X, ring, CENTER_POINT_RING);

    check(approx(ring->y, 0.0, 0.05), "Ring merkezi X eksenine (y=0) oturmalı");
    check(ring->radius > 1.0, "Ring yarıçapı dejenere olmamalı");
    check(approx(perpDist(ring->x, ring->y, l1), ring->radius, 0.5),
          "Eksene sabitledikten SONRA l1 teğetliği KORUNMALI (asıl bug buydu)");
    check(approx(perpDist(ring->x, ring->y, l2), ring->radius, 0.5),
          "Eksene sabitledikten SONRA l2 teğetliği KORUNMALI (asıl bug buydu)");
}

// "Elmas" bağımlılık deseni: A-B, A-C, B-D, C-D paralel; D iki yoldan da ulaşılabilir.
static void test_diamond_dependency() {
    printf("test_diamond_dependency (elmas bağımlılık regresyonu)\n");
    ShapeBox box;
    auto* A = box.create_line(0, 0, 100, 10, 2.0f, 1, 1, 1);
    auto* B = box.create_line(0, 50, 80, 50, 2.0f, 1, 1, 1);
    auto* C = box.create_line(0, 80, 60, 90, 2.0f, 1, 1, 1);
    auto* D = box.create_line(0, 120, 40, 130, 2.0f, 1, 1, 1);
    check(box.addParallel(A, B), "A-B paralel eklenmeli");
    check(box.addParallel(A, C), "A-C paralel eklenmeli");
    check(box.addParallel(B, D), "B-D paralel eklenmeli");
    check(box.addParallel(C, D), "C-D paralel eklenmeli");
    // Hepsi A'ya paralel olduğundan hepsi birbirine paralel olmalı (tutarlı, tam
    // belirlenmiş bir sistem — elmas kenarı D'yi C üzerinden de "ulaşılabilir"
    // kılıyor, eski kod bunu sessizce bozabiliyordu)
    auto cross = [](Line* p, Line* q) {
        double pdx=p->x2-p->x1, pdy=p->y2-p->y1, qdx=q->x2-q->x1, qdy=q->y2-q->y1;
        return pdx*qdy - pdy*qdx;
    };
    check(approx(cross(A, D), 0.0, 5.0), "A ve D paralel olmalı (elmas tutarlı kapanmalı)");
}

// Çelişkili eksen pinleri: iki farklı grup FARKLI eksenlere sabitliyken
// çakışık yapılmaya çalışılırsa reddedilmeli, gruplar birleşmemeli.
static void test_conflicting_axis_pins_rejected() {
    printf("test_conflicting_axis_pins_rejected (çelişki tespiti)\n");
    ShapeBox box;
    auto* l1 = box.create_line(10, 20, 90, 20, 2.0f, 1, 1, 1);
    auto* l2 = box.create_line(30, 40, 70, 90, 2.0f, 1, 1, 1);
    box.addCoincidentToAxis(CMC_AXIS_X, l1, START_POINT); // l1.start -> y=0 pinli grup
    box.addCoincidentToAxis(CMC_AXIS_Y, l2, START_POINT); // l2.start -> x=0 pinli grup
    size_t groupsBefore = box.coincidentGroups.size();
    float sx = l1->x1, sy = l1->y1;

    box.addCoincident(l1, START_POINT, l2, START_POINT); // çelişkili birleştirme denemesi

    check(box.coincidentGroups.size() == groupsBefore, "Çelişkili gruplar BİRLEŞMEMELİ");
    check(approx(l1->x1, sx) && approx(l1->y1, sy), "l1 pozisyonu değişmemeli (reddedildi)");
    check(!box.consumeConstraintWarning().empty(), "Çelişki uyarısı üretilmeli");
}

static void test_has_axis_pinned_grip() {
    printf("test_has_axis_pinned_grip\n");
    ShapeBox box;
    auto* la = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* lb = box.create_line(100, 0, 200, 0, 2.0f, 1, 1, 1);
    box.addCoincident(la, END_POINT, lb, START_POINT); // sıradan (pinsiz) çakışıklık
    check(!box.hasAxisPinnedGrip(la), "Sıradan çakışıklık hasAxisPinnedGrip'i tetiklememeli (BODY_LINE serbest kalmalı)");

    auto* lc = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    box.addCoincidentToAxis(CMC_ORIGIN, lc, START_POINT); // eksen/orijin pini
    check(box.hasAxisPinnedGrip(lc), "Eksen/orijin pini hasAxisPinnedGrip'i tetiklemeli (BODY_LINE engellenmeli)");
}

static void test_grip_pin_category() {
    printf("test_grip_pin_category\n");
    ShapeBox box;
    auto* ring = box.create_ring(0, 0, 10, 2.0f, 32, 1, 1, 1);
    check(box.gripPinCategory(ring, CENTER_POINT_RING) == CMC_GRIP, "Çakışık kısıtlama eklenmeden önce pinsiz olmalı");
    check(box.gripPinCategory(ring, BODY_RING) == CMC_GRIP, "BODY_RING hiçbir zaman çakışık grup üyesi olmaz");
    box.addCoincidentToAxis(CMC_ORIGIN, ring, CENTER_POINT_RING);
    check(box.gripPinCategory(ring, CENTER_POINT_RING) == CMC_ORIGIN,
          "Merkez orijine çakışık kısıtlandıktan sonra CMC_ORIGIN dönmeli (GLESRenderer bu grip'i tamamen kilitler)");
    check(box.gripPinCategory(ring, BODY_RING) == CMC_GRIP,
          "Merkez pinli olsa da BODY_RING (yarıçap sürüklemesi) etkilenmemeli — farklı bir grip");
}

// Eksene (orijine değil) pinli bir grip TAMAMEN kilitlenmemeli — sadece o eksen
// üzerinde kaymalı.
static void test_axis_pin_category_distinct_from_origin() {
    printf("test_axis_pin_category_distinct_from_origin\n");
    ShapeBox box;
    auto* l = box.create_line(10, 10, 90, 40, 2.0f, 1, 1, 1);
    box.addCoincidentToAxis(CMC_AXIS_Y, l, START_POINT); // dikey eksene çakışık
    check(box.gripPinCategory(l, START_POINT) == CMC_AXIS_Y,
          "Dikey eksene çakışık grip CMC_AXIS_Y dönmeli (CMC_ORIGIN DEĞİL — tam kilit yapılmamalı)");
}

// Sadece eksene pinli, başka hiçbir kısıtlaması olmayan bir grip serbestçe
// eksen boyunca kayabilmeli (dik koordinat her zaman 0'da kalır).
static void test_axis_pin_slides_freely_without_other_constraint() {
    printf("test_axis_pin_slides_freely_without_other_constraint\n");
    ShapeBox box;
    auto* l = box.create_line(10, 10, 90, 40, 2.0f, 1, 1, 1);
    box.addCoincidentToAxis(CMC_AXIS_Y, l, START_POINT);
    bool ok = simulateGripDrag(box, l, START_POINT, 17.0f, 55.0f);
    check(ok, "Sadece eksene pinli, başka kısıtlaması olmayan grip serbestçe sürüklenmeli");
    check(approx(l->x1, 0.0, 0.05), "Eksene pinli grip x=0'da kalmalı (dik koordinat projekte edilir)");
    check(approx(l->y1, 55.0, 0.5), "Eksene pinli grip eksen boyunca sürüklenen hedefe gitmeli");
}

// ASIL HATA: tam kısıtlı parçada bir delik merkezini ORİJİNE çakışık yapmak
// sağlanamaz — reddedilmeli, geometriye DOKUNULMAMALI, grup yapısı geri alınmalı.
static void test_coincident_to_axis_conflict_rejected_and_rolled_back() {
    printf("test_coincident_to_axis_conflict_rejected_and_rolled_back\n");
    ShapeBox box; FlangeFixture f; buildFlange(box, f);
    size_t groupsBefore = box.coincidentGroups.size();
    float hx = f.holes[0]->getCenterX(), hy = f.holes[0]->getCenterY();
    float bx1 = f.bottom->x1, by1 = f.bottom->y1, bx2 = f.bottom->x2, by2 = f.bottom->y2;

    check(!box.addCoincidentToAxis(CMC_ORIGIN, f.holes[0], CENTER_POINT_RING),
          "Tam kısıtlı parçada orijine çakıştırma REDDEDİLMELİ");
    check(box.hasPendingConstraintWarning(), "Reddedilen istek kullanıcıya UYARI bırakmalı");
    box.consumeConstraintWarning();
    check(approx(f.holes[0]->getCenterX(), hx) && approx(f.holes[0]->getCenterY(), hy),
          "Delik yerinden KIPIRDAMAMALI");
    check(approx(f.bottom->x1, bx1) && approx(f.bottom->y1, by1) &&
          approx(f.bottom->x2, bx2) && approx(f.bottom->y2, by2),
          "Parçanın GERİ KALANI da kaymamalı (Sabit Nokta ihlal edilmemeli)");
    check(box.coincidentGroups.size() == groupsBefore,
          "Reddedilen istek çakışıklık grubu BIRAKMAMALI (geri alma)");
    check(allFullyConstrained(box), "Reddedilen istekten sonra parça hâlâ tam kısıtlı olmalı");
}

// Aynı hata, iki grip arasındaki çakışıklık yolunda: aralarında 120 birim yatay
// mesafe ölçüsü olan iki delik merkezi çakışık YAPILAMAZ.
static void test_coincident_pair_conflict_rejected_and_rolled_back() {
    printf("test_coincident_pair_conflict_rejected_and_rolled_back\n");
    ShapeBox box; FlangeFixture f; buildFlange(box, f);
    size_t groupsBefore = box.coincidentGroups.size();
    float h0x = f.holes[0]->getCenterX(), h1x = f.holes[1]->getCenterX();

    check(!box.addCoincident(f.holes[0], CENTER_POINT_RING, f.holes[1], CENTER_POINT_RING),
          "120 birim mesafe ölçüsü olan iki merkez çakışık YAPILAMAMALI");
    check(box.hasPendingConstraintWarning(), "Reddedilen istek kullanıcıya UYARI bırakmalı");
    box.consumeConstraintWarning();
    check(approx(f.holes[0]->getCenterX(), h0x) && approx(f.holes[1]->getCenterX(), h1x),
          "Delikler yerinden kıpırdamamalı");
    check(worstCoincidentGap(box) < 0.05,
          "Eskiden çakışık İLAN EDİLEN noktalar 48 birim AYRIK kalıyordu — artık böyle bir grup olmamalı");
    check(box.coincidentGroups.size() == groupsBefore,
          "Reddedilen istek çakışıklık grubu BIRAKMAMALI (geri alma)");
}

// Reddin AŞIRI olmadığının kanıtı: aynı parçada MEŞRU bir çakışıklık hâlâ kabul edilmeli.
static void test_coincident_still_accepted_when_satisfiable() {
    printf("test_coincident_still_accepted_when_satisfiable\n");
    ShapeBox box; FlangeFixture f; buildFlange(box, f);
    size_t groupsBefore = box.coincidentGroups.size();
    // Serbest bir çizginin ucunu bir delik merkezine bağlamak sağlanabilir bir istektir.
    auto* rib = box.create_line(80, 60, 140, 60, 2.0f, 1, 1, 1);
    check(box.addCoincident(rib, START_POINT, f.holes[0], CENTER_POINT_RING),
          "Serbest bir ucu delik merkezine çakıştırmak KABUL edilmeli");
    check(!box.hasPendingConstraintWarning(), "Meşru istek uyarı ÜRETMEMELİ");
    check(box.coincidentGroups.size() == groupsBefore + 1, "Yeni çakışıklık grubu oluşmalı");
    check(approx(rib->x1, f.holes[0]->getCenterX(), 0.1) && approx(rib->y1, f.holes[0]->getCenterY(), 0.1),
          "Çizginin ucu GERÇEKTEN delik merkezine gelmeli");
    check(approx(f.holes[0]->getCenterX(), 40.0, 0.1) && approx(f.holes[0]->getCenterY(), 30.0, 0.1),
          "Kısıtlı olan taraf (delik) yerinde kalmalı — hareket eden SERBEST uç olmalı");
}

// Çizginin iki ucunu da aynı noktaya (orijine) kilitlemek, çözücünün çökme bariyeri
// (kCollapseFloorAbs = 2.0) yüzünden sağlanamaz — eskiden SESSİZCE kabul edilip çizgi
// ~5 birime çöküyordu.
static void test_coincident_both_ends_to_origin_rejected() {
    printf("test_coincident_both_ends_to_origin_rejected\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, l, START_POINT), "İlk uç orijine sabitlenebilmeli");
    check(!box.addCoincidentToAxis(CMC_ORIGIN, l, END_POINT),
          "İKİNCİ ucu da orijine sabitlemek çizgiyi çökertir — reddedilmeli");
    check(box.hasPendingConstraintWarning(), "Reddedilen istek uyarı bırakmalı");
    box.consumeConstraintWarning();
    check(approx(l->x1, 0.0) && approx(l->y1, 0.0) && approx(l->x2, 100.0) && approx(l->y2, 0.0),
          "Reddedilen istek çizgiyi çökertmemeli");
    check(box.coincidentGroups.size() == 1, "İkinci (reddedilen) pin grup yapısını bozmamalı");
}

// (1) Teğetlik TEK bir değme noktası olarak bulunmalı — çizgi çemberin kıl payı
// dışında da içinde de kalsa. Eskiden dışarıdaysa HİÇ nokta, içerideyse birbirine
// çok yakın İKİ nokta dönüyordu.
static void test_tangent_line_circle_yields_single_touch_point() {
    printf("test_tangent_line_circle_yields_single_touch_point\n");
    // r = 20, merkez (0,0). Çizgi y = 20 + delta.
    struct Case { double delta; const char* name; };
    Case cases[] = { {0.0, "tam teğet"}, {+3e-4, "kıl payı DIŞARIDA"}, {-3e-4, "kıl payı İÇERİDE"} };
    for (const auto& c : cases) {
        auto pts = Geometry::intersectLineRing(-50.0f, (float)(20.0 + c.delta),
                                                50.0f, (float)(20.0 + c.delta), 0.0f, 0.0f, 20.0f);
        check(pts.size() == 1, std::string("Teğet çizgi TEK değme noktası vermeli (") + c.name + ")");
        if (pts.size() == 1)
            check(approx(pts[0].x, 0.0, 0.05) && approx(pts[0].y, 20.0, 0.05),
                  std::string("Değme noktası dikmenin ayağında olmalı (") + c.name + ")");
    }
    // Gerçekten kesen bir çizgi HÂLÂ İKİ nokta vermeli (tolerans aşırı geniş olmamalı)
    auto crossing = Geometry::intersectLineRing(-50.0f, 10.0f, 50.0f, 10.0f, 0.0f, 0.0f, 20.0f);
    check(crossing.size() == 2, "Gerçekten kesen çizgi hâlâ İKİ nokta vermeli");
    // Gerçekten ıskalayan bir çizgi HİÇ nokta vermemeli
    auto missing = Geometry::intersectLineRing(-50.0f, 25.0f, 50.0f, 25.0f, 0.0f, 0.0f, 20.0f);
    check(missing.empty(), "Gerçekten ıskalayan çizgi HİÇ nokta vermemeli");
}

// (3) İki çemberin teğetliği de tek nokta vermeli (aynı kusur sınıfı).
static void test_tangent_circle_circle_yields_single_touch_point() {
    printf("test_tangent_circle_circle_yields_single_touch_point\n");
    // Dış teğet: merkezler 30 ayrık, r1 = 10, r2 = 20 → d = r1 + r2.
    for (double delta : {0.0, +3e-4, -3e-4}) {
        auto pts = Geometry::intersectRingRing(0.0f, 0.0f, 10.0f, (float)(30.0 + delta), 0.0f, 20.0f);
        check(pts.size() == 1, "Dış teğet iki çember TEK değme noktası vermeli");
        if (pts.size() == 1)
            check(approx(pts[0].x, 10.0, 0.05) && approx(pts[0].y, 0.0, 0.05),
                  "Dış teğet değme noktası merkezleri birleştiren doğru üzerinde olmalı");
    }
    // İç teğet: r1 = 20, r2 = 5, d = 15.
    auto inner = Geometry::intersectRingRing(0.0f, 0.0f, 20.0f, 15.0f, 0.0f, 5.0f);
    check(inner.size() == 1, "İç teğet iki çember TEK değme noktası vermeli");
    if (inner.size() == 1)
        check(approx(inner[0].x, 20.0, 0.05) && approx(inner[0].y, 0.0, 0.05),
              "İç teğet değme noktası doğru yerde olmalı");
    // Gerçekten kesişen çemberler HÂLÂ iki nokta vermeli
    auto crossing = Geometry::intersectRingRing(0.0f, 0.0f, 20.0f, 25.0f, 0.0f, 20.0f);
    check(crossing.size() == 2, "Gerçekten kesişen çemberler hâlâ İKİ nokta vermeli");
}

// Kullanıcının cihazdaki adımları (2026-08-28): iki daire iki çizginin ARASINDA,
// dört teğetlik, SONRA çizgilere PARALEL. Bildirim: "dairelerden birisinin teğet
// noktasından birisi koptu ... çizgilerden birini teğet dışındaki kısmından kırptım
// ama çizginin tamamı silindi."
//
// KÖK NEDEN: Teğet/Paralel/Yatay/Açı kısıtlamaları yalnızca SONSUZ doğruyu belirler;
// uçları doğrultu boyunca kaydırmak hiçbir sert denklemin görmediği bir SERBESTLİK
// (gauge). Çapa terimi bilinmeyenin KENDİ SERTLİĞİNE oranlı olduğu için bu yönde
// sıfıra iniyor, yani geri çağırıcı hiçbir şey kalmıyordu. Paralel eklenince ikinci
// çizgi ORTA NOKTASI SABİT kalarak 125 birimden 11.5 birime çöktü: teğetlik
// matematiksel olarak HÂLÂ sağlanıyordu (sonsuz doğruya göre ölçülür) ama görünen
// parça dairelerden uzaklaştığı için kullanıcı "koptu" olarak gördü — ve çizgi artık
// daireleri KESMEDİĞİ için Kırp kesecek sınır bulamayıp TAMAMINI sildi.
static void test_parallel_does_not_collapse_tangent_line() {
    printf("test_parallel_does_not_collapse_tangent_line (kullanıcı: teğet noktası koptu)\n");
    ShapeBox box;
    // Elle çizilmiş gibi: iki çizgi kabaca yatay ama AYNI açıda DEĞİL, daireler arada
    auto* l1 = box.create_line(-30,  22, 95,  26, 2.0f, 1, 1, 1);
    auto* l2 = box.create_line(-30, -21, 95, -25, 2.0f, 1, 1, 1);
    auto* c1 = box.create_ring(  5, 0, 20.0f, 2.0f, 64, 1, 1, 1);
    auto* c2 = box.create_ring( 65, 1, 21.0f, 2.0f, 64, 1, 1, 1);
    check(box.addTangent(l1, c1) && box.addTangent(l2, c1) &&
          box.addTangent(l1, c2) && box.addTangent(l2, c2), "Dört teğetlik de kurulabilmeli");
    double len2Before = lineLen(l2);

    check(box.addParallel(l1, l2), "Çizgiler paralel yapılabilmeli");
    check(!box.hasPendingConstraintWarning(), "Paralel çelişki uyarısı vermemeli");

    // Teğetlik MATEMATİKSEL olarak korunmalı
    for (auto* c : {c1, c2})
        for (auto* l : {l1, l2})
            check(approx(perpDist(c->getCenterX(), c->getCenterY(), l), c->radius, 0.05),
                  "Paralel sonrası teğetlik korunmalı");

    // ASIL REGRESYON: segment gereksiz yere ÇÖKMEMELİ (eskiden 125 -> 11.5 oluyordu)
    check(lineLen(l2) > len2Before * 0.75,
          "Paralel verilince teğet çizgi ÇÖKMEMELİ (eskiden ~%9'a iniyordu)");

    // ve çizgi hâlâ en az bir daireyi KESMELİ ki Kırp'ın kesecek sınırı olsun
    size_t hits = 0;
    for (auto* c : {c1, c2})
        hits += Geometry::intersect(l2->getIntersectionData(), c->getIntersectionData()).size();
    check(hits > 0, "Teğet çizginin üzerinde en az bir değme noktası KALMALI");

    // Kırp artık çizginin TAMAMINI silmemeli
    size_t before = box.shapes.size();
    box.trimAt(l1, l1->x1 + 2.0f, l1->y1 + (l1->y2 - l1->y1) * (2.0f / (l1->x2 - l1->x1)));
    check(box.shapes.size() == before,
          "Teğet dışı kısımdan kırpma çizginin TAMAMINI silmemeli (asıl bildirilen hata)");
}

// (A) Orijine çakıştırma, çizim orijinden NE KADAR uzakta olursa olsun çalışmalı ve
// geometriyi GERMEMELİ.
static void test_origin_pin_works_far_from_origin_without_stretching() {
    printf("test_origin_pin_works_far_from_origin_without_stretching\n");
    const float dists[][2] = { {0, 0}, {180, 120}, {600, 400}, {2000, 1500} };
    for (const auto& d : dists) {
        ShapeBox box; AngledPairFixture f; buildAngledPair(box, f, d[0], d[1]);
        double hLenBefore = lineLen(f.h), aLenBefore = lineLen(f.a1);
        check(box.addCoincidentToAxis(CMC_ORIGIN, f.h, START_POINT),
              "Orijine çakıştırma UZAK çizimlerde de kabul edilmeli");
        check(!box.hasPendingConstraintWarning(), "Meşru orijin pini uyarı üretmemeli");
        check(approx(f.h->x1, 0.0, 0.05) && approx(f.h->y1, 0.0, 0.05),
              "Başlangıç noktası GERÇEKTEN orijine oturmalı");
        check(approx(lineLen(f.h), hLenBefore, 0.5),
              "Yatay çizgi GERİLMEMELİ (uzakta 150 → 338 birime uzuyordu)");
        check(approx(lineLen(f.a1), aLenBefore, 0.5), "Açılı çizgi de gerilmemeli");
    }
}

// Sabit Nokta da aynı ön-ötelemeden yararlanmalı: UZAK bir hedef koordinat çalışmalı.
static void test_fixed_point_to_far_target_translates_rigidly() {
    printf("test_fixed_point_to_far_target_translates_rigidly\n");
    ShapeBox box; AngledPairFixture f; buildAngledPair(box, f, 0, 0);
    double hLen = lineLen(f.h), aLen = lineLen(f.a1);
    check(box.addFixedPoint(f.h, START_POINT, 900.0f, -650.0f),
          "UZAK bir hedefe Sabit Nokta kabul edilmeli");
    check(!box.hasPendingConstraintWarning(), "Meşru Sabit Nokta uyarı üretmemeli");
    check(approx(f.h->x1, 900.0, 0.05) && approx(f.h->y1, -650.0, 0.05),
          "Grip GERÇEKTEN hedef koordinata oturmalı");
    check(approx(lineLen(f.h), hLen, 0.5) && approx(lineLen(f.a1), aLen, 0.5),
          "Uzak hedefe taşınırken geometri GERİLMEMELİ");
}

// Kullanıcı bildirimi (2026-08-28, ikinci tur): "Nokta şekil üzerinde kısıtı ile
// oluşturulan noktadan tutup çizgi üzerinde kaydırmaya çalıştığımda o nokta şekil
// üzerinden kopuyor. o noktayı kaydırmak sorunlu hissettiriyor. kaydırma sırasında
// kısıt hatası alıyorum."
//
// İKİ kök neden (ikisi de GRIP sürüklemesine özgü — GÖVDE sürüklemesinde görünmüyor,
// ilk turda o yüzden kaçmıştı):
//  A) Parmak hiçbir zaman hedef şeklin TAM üzerinde değil; sürüklemenin birinci fazı
//     grip kanallarını DONDURDUĞU için bu sapma düzeltilemiyor ve faz HER KAREDE
//     başarısız olup ikinci faza (serbest çözüm) düşüyordu → nokta parmağın gerisinde
//     kalıyor, "kopuyor", uyarı çıkıyordu. Çare: parmağın konumunu ÖNCE hedef şeklin
//     üzerine İZDÜŞÜRMEK.
//  B) Grip kayınca şeklin öteki ucu yerinde kalıyor ve boy KISALIYOR — üstelik bu
//     kayıp çözücü daha çalışmadan oluştuğu için hiçbir residual terimi geri
//     getiremiyor (referans uzunluk da aynı anda kısalıyor: ratchet). Ölçüldü: 40
//     birim kaydırma çizgiyi 65 → 31 birime indiriyordu. Çare: yönü zaten kilitli
//     şekillerde parmağın kare-başı kaymasını öteki uca da uygulamak (rijit kaydırma).
static void test_dragging_point_on_shape_grip_slides_cleanly() {
    printf("test_dragging_point_on_shape_grip_slides_cleanly\n");
    ShapeBox box; AngledPairFixture f; buildAngledPair(box, f, 600, 396);
    box.addCoincidentToAxis(CMC_ORIGIN, f.h, START_POINT);
    box.consumeConstraintWarning();

    double lenBefore = lineLen(f.a1);
    double startX = f.a1->x1, startY = f.a1->y1;
    // Gerçek uygulamada InputHandler ACTION_DOWN'da tohumlar; testte elle.
    box.dragTrackShape = f.a1; box.dragTrackPart = START_POINT;
    box.dragTrackX = f.a1->x1; box.dragTrackY = f.a1->y1; box.dragTrackValid = true;

    auto perpTo = [](float px, float py, Line* l) {
        double dx = l->x2 - l->x1, dy = l->y2 - l->y1, L = std::hypot(dx, dy);
        return L < 1e-9 ? 0.0 : ((px - l->x1) * (-dy) + (py - l->y1) * dx) / L;
    };

    for (int k = 1; k <= 10; k++) {
        // Parmak taban boyunca gidiyor ama tam üzerinde DEĞİL (dokunma gürültüsü) —
        // hatanın ortaya çıkması için ŞART.
        float noise = (k % 2 == 0) ? 0.6f : -0.4f;
        f.a1->updateFromGrip(START_POINT, (float)(startX + k * 4.0), (float)(startY + noise), 0, 0);
        check(box.enforceConstraintsStrict(f.a1, START_POINT),
              "Kısıtlı grip'i kaydırmak ÇELİŞKİ vermemeli (kullanıcı 'kısıt hatası' alıyordu)");
        check(!box.hasPendingConstraintWarning(), "Kaydırma sırasında uyarı çıkmamalı");
        box.consumeConstraintWarning();
    }

    check(approx(f.a1->x1, startX + 40.0, 0.5),
          "Nokta parmağı TAKİP etmeli (gerisinde kalıp 'kopmamalı')");
    check(std::fabs(perpTo(f.a1->x1, f.a1->y1, f.h)) < 0.05,
          "Nokta çizginin ÜZERİNDE kalmalı");
    check(approx(lineLen(f.a1), lenBefore, 0.5),
          "Kaydırılan çizginin BOYU korunmalı (40 birim kaydırma 65 → 31 yapıyordu)");
    double da = std::atan2(f.a1->y2 - f.a1->y1, f.a1->x2 - f.a1->x1) * 180.0 / M_PI;
    double dh = std::atan2(f.h->y2  - f.h->y1,  f.h->x2  - f.h->x1)  * 180.0 / M_PI;
    double ang = std::fmod(std::fabs(da - dh), 180.0);
    if (ang > 90.0) ang = 180.0 - ang;
    check(approx(ang, 60.0, 0.2), "Kaydırma boyunca 60° açı korunmalı");
}

// KULLANICI BİLDİRİMİ (2026-08-29): "Bir çizgi çizdim ve ona yatay kısıtı verdim. Sol
// yukarıdan sağ aşağıya uzanan hafif eğimli başka bir çizgi çizdim. Bu çizginin bitiş
// noktasını yatay çizginin üzerine 'nokta şekil üzerinde' kısıtı ile bağladığım anda
// çizginin DOĞRULTUSU değişti."
//
// Bu SÜRÜKLEME değil, kısıtlama EKLEME yolu — o yüzden önceki turların sürükleme
// düzeltmeleri buna hiç dokunmuyordu.
//
// İKİ ayrı kök neden:
//  A) `addPointOnShape` çözücüye "yalnızca ŞU ucu oynat" diyemiyordu: şeklin dört
//     kanalı da serbest, en-küçük-kareler düzeltmeyi hepsine YAYIYOR. ÖLÇÜLDÜ: hiç
//     kısıtlanmamış UZAK uç 7.7 birim kayıyor, doğrultu (bir uç oynayınca KAÇINILMAZ
//     olan) 3.05° yerine 7.76° değişiyordu. Çare: grip çözümden ÖNCE hedefin üzerine
//     izdüşürülüyor (sürükleme yolundaki snapDraggedGripToPointOnShape ile aynı fikir);
//     reddedilirse izdüşüm de geri alınıyor.
//  B) `kLineGaugeSlideWeight` ("uç kendi doğrultusunda yerinde kalsın") bir TERCİH ama
//     referansı isteğin ÖNCESİNDEKİ geometri; SERT bir kısıtlamanın meşru olarak
//     çektiği ucu geri itince en-küçük-kareler çekişmeyi ÖTEKİ ucu oynatarak çözüyordu.
//     Çare: konumu zaten sert kısıtlanmış grip'lere bu tercih eklenmiyor
//     (ConstraintSystem::hardPositionedGrips).
static void test_point_on_shape_moves_only_the_attached_end() {
    printf("test_point_on_shape_moves_only_the_attached_end\n");
    // Kullanıcının çizdiği dört varyant: uç yatayın üstünde / çok yakınında / altında,
    // ve bağlanan uç START olduğunda.
    const struct { float x1, y1, x2, y2; ShapeType grip; const char* tag; } cases[] = {
        {  40, 80, 150,  10, END_POINT,   "uç yatayın 8.5 birim ÜSTÜNDE" },
        {  40, 80, 150,   3, END_POINT,   "uç yatayın 1.5 birim ÜSTÜNDE" },
        {  40, 80, 150,  -6, END_POINT,   "uç yatayın ALTINDA" },
        {  40,120, 150,  10, END_POINT,   "daha DİK çizgi" },
        {  40, 30, 150,  10, END_POINT,   "ÇOK hafif eğim" },
        { 150, 10,  40,  80, START_POINT, "BAŞLANGIÇ ucu bağlanıyor" },
    };
    for (const auto& c : cases) {
        ShapeBox box;
        auto* h = box.create_line(0, 0, 200, 3, 2.0f, 1, 1, 1);
        check(box.addHorizontal(h), "Yatay kısıtı verilebilmeli");
        box.consumeConstraintWarning();
        auto* a = box.create_line(c.x1, c.y1, c.x2, c.y2, 2.0f, 1, 1, 1);

        // Bağlanacak uç ve DOKUNULMAYAN uzak uç
        bool attachEnd = (c.grip == END_POINT);
        float farX = attachEnd ? a->x1 : a->x2, farY = attachEnd ? a->y1 : a->y2;
        float nearX = attachEnd ? a->x2 : a->x1;
        float railY = h->y1;

        check(box.addPointOnShape(a, c.grip, h), "Nokta şekil üzerinde eklenebilmeli");
        check(!box.hasPendingConstraintWarning(), "Uyarı çıkmamalı");
        box.consumeConstraintWarning();

        float nowFarX = attachEnd ? a->x1 : a->x2, nowFarY = attachEnd ? a->y1 : a->y2;
        float nowNearX = attachEnd ? a->x2 : a->x1, nowNearY = attachEnd ? a->y2 : a->y1;
        check(std::hypot(nowFarX - farX, nowFarY - farY) < 0.2,
              std::string("DOKUNULMAYAN uzak uç KIPIRDAMAMALI (") + c.tag + ") — 7.7 birime kadar kayıyordu");
        check(approx(nowNearY, railY, 0.2),
              std::string("Bağlanan uç GERÇEKTEN yatay çizginin üzerine oturmalı (") + c.tag + ")");
        check(approx(nowNearX, nearX, 0.5),
              std::string("Bağlanan uç doğrultu boyunca KAYMAMALI, hedefe DİK inmeli (") + c.tag + ")");
    }
}

// Teğete yakın çizgi–yay eklemi GERÇEKTEN çözümsüzse (çizgi çembere değmiyor) kullanıcı uyarılmalı;
// çözülebilir teğet durum (dokunuyor) uyarısız ve tam çözülmeli. Yay merkezi orijinde sabit R10;
// yatay çizgi y = 10 + gap'e sabitlenmiş, sağ ucu yayın ucuna Çakışık.
static void test_near_tangent_line_arc_joint_warns_when_unsolvable() {
    printf("test_near_tangent_line_arc_joint_warns_when_unsolvable\n");
    ShapeBox box;
    auto* l = box.create_line(-20.0f, 10.0f, -1.0f, 10.0f, 2.0f, 1, 1, 1);
    Arc* a = box.create_arc(0, 0, 10, 0, -0.5f, 9.98f, 2.0f, 1, 1, 1);
    if (!a) { check(false, "Yay"); return; }
    box.linkCoincident(l, END_POINT, a, END_POINT);
    check(box.addCoincidentToAxis(CMC_ORIGIN, a, CENTER_POINT_ARC) && box.addRadius(a, 10.0f) &&
          box.addCoincidentToAxis(CMC_AXIS_X, a, START_POINT) && box.addHorizontal(l) &&
          box.addFixedPoint(l, START_POINT, -20.0f, 10.0f), "Teğet kurulum (çözülebilir)");
    ConstraintSolver::settleAfterDimensionChange(&box);
    check(box.consumeConstraintWarning().empty(), "Teğet ve çözülebilir: uyarı yok");
    double ex, ey; box.getGripPosition(a, END_POINT, ex, ey);
    check(std::fabs(l->x2) < 1e-3 && approx(l->y2, 10.0, 1e-5) && std::fabs(ex) < 1e-3 && approx(ey, 10.0, 1e-5),
          "Eklem teğet noktasında (0, 10)");
    // Çizgiyi 0.002 yukarı sabitlemek: çember y = 10'un üstüne çıkamaz, eklem çözümsüz.
    const double y2 = l->y2;
    check(!box.addFixedPoint(l, START_POINT, -20.0f, 10.002f), "Çizgi çembere değmeyecekse istek reddedilir");
    check(!box.consumeConstraintWarning().empty(), "Kullanıcı uyarılır");
    check(approx(l->y1, 10.0, 1e-5) && approx(l->y2, y2, 1e-6) && approx(a->getRadius(), 10.0, 1e-6), "Sahne değişmez");
}

// GERÇEK ÇELİŞKİ sürüklemede HÂLÂ uyarı verir (Aşama B adım 1, 2026-11-16 — ret / uyarı kararı artık parmağın
// uzaklığına değil, KARE BAŞININ sert kısıtları sağlayıp sağlamadığına bağlı). Eşkenar üçgen (üç boy 10, serbest
// konum) önce tepesinden sürüklenir (kabul); sonra bir boy ölçüsünün değeri doğrudan 50'ye çevrilir (üçgen eşitsizliği
// 10 + 10 < 50: hiçbir konumda sağlanamaz — ekleme yolu bunu reddederdi, burada kayıt doğrudan bozuluyor). Bir sonraki
// kare: hiçbir faz geçerli nokta bulamaz, kare başı da sert kısıtları sağlamıyor → ret + "çelişiyor" uyarısı, geometri
// kare başında kalır.
static void test_drag_with_truly_conflicting_constraints_still_warns() {
    printf("test_drag_with_truly_conflicting_constraints_still_warns\n");
    ShapeBox box;
    auto* L1 = box.create_line(0, 0, 10, 0, 2.0f, 1, 1, 1);
    auto* L2 = box.create_line(10, 0, 5, 8.66, 2.0f, 1, 1, 1);
    auto* L3 = box.create_line(5, 8.66, 0, 0, 2.0f, 1, 1, 1);
    check(box.addCoincident(L1, END_POINT, L2, START_POINT) && box.addCoincident(L2, END_POINT, L3, START_POINT) &&
          box.addCoincident(L3, END_POINT, L1, START_POINT) && box.addLength(L1, 10.0) && box.addLength(L2, 10.0) &&
          box.addLength(L3, 10.0) && box.consumeConstraintWarning().empty(), "Eşkenar üçgen, uyarısız");
    double gx, gy; box.getGripPosition(L2, END_POINT, gx, gy);
    DeviceDrag d = deviceDragBegin(box, L2, END_POINT, (float)gx, (float)gy);
    for (int k = 1; k <= 3; ++k) deviceDragFrame(d, (float)(gx + 0.5 * k), (float)(gy + 0.3 * k));
    check(d.rejected == 0 && d.warnings == 0, "Geçerli sürükleme: ret yok, uyarı yok");
    bool changed = false;
    for (auto& gc : box.geometricConstraints)
        if (gc.type == GC_LENGTH && gc.shape == L3) { gc.value = 50.0; changed = true; }
    check(changed, "L3'ün boy ölçüsü 50'ye çevrildi (sağlanamaz)");
    const std::vector<double> before = sketchSnapshot(box);
    const int rej0 = d.rejected;
    deviceDragFrame(d, (float)(gx + 2.0), (float)(gy + 1.2));
    printf("  iki katmanlı: ret %d, uyarı %d, geometri farkı %.1e\n",
           d.rejected - rej0, d.warnings, snapshotDiff(before, sketchSnapshot(box)));
    check(d.rejected == rej0 + 1 && d.warnings == 1, "Gerçek çelişki: kare reddedilir ve uyarı verilir");
    check(snapshotDiff(before, sketchSnapshot(box)) == 0.0, "Reddedilen kare geometriyi değiştirmez");
}

// ÇAKIŞIK ARACI + YAY UÇLARI (2026-11-18, emülatörde bildirildi: "Snap kapalı çizilen yayın merkezi / uçları Çakışık'la
// birleşmedi"). Gerçek GLESRenderer ile: Snap KAPALI yay (merkez orijinden 0.36 birim ötede), Çakışık (mode 20) ile
// orijine, T1'e, T2'ye art arda İKİŞER dokunuş → yay merkezi orijindeki Nokta'nın grubuna (orijin pini), başlangıç T1'e,
// bitiş T2'ye bağlanır. Yay grip'leri ShapeBox::points'te (create_arc), hitTest başlangıç / bitiş / merkezi verir,
// findOverlapOther ve gripsAtSamePoint onları kapsıyor — masaüstünde HATA YENİDEN ÜRETİLEMEDİ; bu test akışı donduruyor.
static void test_coincident_tool_merges_arc_grips() {
    printf("test_coincident_tool_merges_arc_grips\n");
    const double T1x = 2.509, T1y = 54.944, T2x = -2.509, T2y = 54.944;
    for (int pinned = 0; pinned < 2; ++pinned) {
        ShapeBox box;
        Point* P = box.create_point(0, 0, 1, 1, 1, 2.0f);
        if (pinned) box.addCoincidentToAxis(CMC_ORIGIN, P, BODY_POINT);
        Line* A = box.create_line(T1x, 0, T1x, T1y, 2.0f, 1, 1, 1);
        Line* B = box.create_line(T2x, 0, T2x, T2y, 2.0f, 1, 1, 1);
        box.consumeConstraintWarning(); box.pushState();
        UiRig u(&box); u.r.setSnapEnabled(false); u.r.setMode(DRAW); u.r.setDrawShape(SHAPE_ARC); u.frame();
        u.tap(0.3, -0.2); u.frame();
        u.ev(0, T1x, T1y); u.frame(); u.ev(2, 0, 56); u.frame(); u.ev(1, T2x, T2y); u.frame();
        Arc* a = lastArcOf(box);
        check(a && box.coincidentGroups.size() == (size_t)pinned, "Snap kapalı: yay kısıtsız oluştu");
        u.r.setMode(POINT_ON_SHAPE); u.frame();
        u.tap(0, 0); u.frame(); u.tap(0, 0); u.frame();
        u.tap(T1x, T1y); u.frame(); u.tap(T1x, T1y); u.frame();
        u.tap(T2x, T2y); u.frame(); u.tap(T2x, T2y); u.frame();
        double sx = 0, sy = 0, ex = 0, ey = 0;
        if (a) { box.getGripPosition(a, START_POINT, sx, sy); box.getGripPosition(a, END_POINT, ex, ey); }
        printf("  Nokta %s: merkez (%.2e, %.2e), baş−T1 %.1e, son−T2 %.1e\n", pinned ? "çivili" : "serbest", a ? a->getCenterX() : 0, a ? a->getCenterY() : 0,
               std::hypot(sx - A->x2, sy - A->y2), std::hypot(ex - B->x2, ey - B->y2));
        for (auto& g : box.coincidentGroups) { printf("   grup pin=%d:", (int)g.pin);
            for (auto& m : g.members) { printf(" %s/%d", arcProbeName(m.first, P, A, B, a), (int)m.second); }
            printf("\n"); }
        const int gc = a ? box.findGroupFor(a, CENTER_POINT_ARC) : -1;
        check(a && gc >= 0 && gc == box.findGroupFor(P, BODY_POINT) && (pinned ? box.gripPinCategory(a, CENTER_POINT_ARC) == CMC_ORIGIN : true),
              pinned ? "Orijine iki dokunuş: yay merkezi orijine çivili Nokta'nın grubuna girer" : "Orijine iki dokunuş: yay merkezi Nokta ile birleşir");
        check(a && box.findGroupFor(a, START_POINT) >= 0 && box.findGroupFor(a, START_POINT) == box.findGroupFor(A, END_POINT), "T1'e iki dokunuş: yay başı ↔ A ucu");
        check(a && box.findGroupFor(a, END_POINT) >= 0 && box.findGroupFor(a, END_POINT) == box.findGroupFor(B, END_POINT), "T2'ye iki dokunuş: yay sonu ↔ B ucu");
        check(a && std::hypot(sx - A->x2, sy - A->y2) < 1e-9 && std::hypot(ex - B->x2, ey - B->y2) < 1e-9 &&
              std::hypot(a->getCenterX() - P->x, a->getCenterY() - P->y) < 1e-9 && box.consumeConstraintWarning().empty(),
              "Geometri birleşti (1e-9), uyarı yok");
    }
}

// ORİJİNE ÇİVİLİ ŞEKİLLERİN GÖVDEDEN SÜRÜKLENMESİ (2026-11-16, 50. teknik resmin C düzeltmesinden sonra ek denetim).
// isBodyDragBlockedByPin artık hep false: eskiden engellenen bütün orijine çivili gövde sürüklemeleri çözücüye gidiyor.
// Line'da updateFromGrip(BODY_LINE) kaynaklı BİRİKEREK kayma bulunmuştu (rotateOriginPinnedBodyDrag); öteki şekil
// türlerinde de olabilir — CNC için tehlikeli (şekil sessizce kayar). Uygulamadaki gövde parçaları (ModeDispatcher,
// InputHandler): BODY_LINE (öteler), BODY_ARC (merkezi öteler), BODY_ELLIPSE (merkezi öteler), BODY_RING (yalnız
// yarıçap); dikdörtgen / çokgen ayrı tür değil, kısıtlı çizgiler (ShapeRepository::create_rect / create_polygon).
// Her sahne: gövdeden 10 kare yana ve 10 kare geri (üç tur); ayrı sahnede aynısı çapraz. appFrame ModeDispatcher'ın
// BÜTÜN ön engellerini (pin, yarıçap / eksen / açı kilidi + "tam kısıtlı değilse bildirim") ve ofsetlerini taklit eder.
static void test_origin_pinned_shapes_body_drag_no_creep() {
    printf("test_origin_pinned_shapes_body_drag_no_creep\n");
    struct Drag { ShapeBox* box; Shape* s; ShapeType part; double offX = 0, offY = 0; int rejected = 0, blocked = 0, toasts = 0; };
    auto begin = [](ShapeBox& box, Shape* s, ShapeType part, double wx, double wy) {
        Drag d{&box, s, part};
        box.dragTrackValid = false; box.bodyDragPrevValid = false; box.beginBodyDragGrab(s, part, wx, wy);
        double gx, gy;
        if (box.getGripPosition(s, part, gx, gy)) { box.dragTrackShape = s; box.dragTrackPart = part; box.dragTrackX = gx; box.dragTrackY = gy; box.dragTrackValid = true; }
        if (part == BODY_LINE)        { auto* l = static_cast<Line*>(s); d.offX = l->x1 - wx; d.offY = l->y1 - wy; }
        else if (part == BODY_ARC)    { auto* a = static_cast<Arc*>(s); d.offX = a->getCenterX() - wx; d.offY = a->getCenterY() - wy; }
        else if (part == BODY_ELLIPSE){ auto* e = static_cast<Ellipse*>(s); d.offX = e->cx - wx; d.offY = e->cy - wy; }
        return d;
    };
    auto frame = [](Drag& d, double wx, double wy) {   // ModeDispatcher::processPendingUpdates'in bir karesi
        ShapeBox& box = *d.box; Shape* s = d.s; const ShapeType part = d.part;
        const bool radiusReshape = (part == BODY_RING || part == START_POINT || part == END_POINT);
        const bool blocked = box.isBodyDragBlockedByPin(s, part) || (radiusReshape && box.isRadiusLocked(s)) ||
                             ((part == RX_POINT || part == RY_POINT) && box.isEllipseAxisLocked(s, part)) ||
                             ((part == START_POINT || part == END_POINT) && box.isAngleLocked(s));
        if (blocked) { d.blocked++; if (!s->isFullyConstrained) d.toasts++; return; }
        double ux = 0, uy = 0, ur = 0; bool uv = true;
        if (part == BODY_LINE) { auto* l = static_cast<Line*>(s); ux = l->x1; uy = l->y1; }
        else if (part == BODY_ARC) { auto* a = static_cast<Arc*>(s); ux = a->getCenterX(); uy = a->getCenterY(); }
        else if (part == BODY_RING) { ur = static_cast<Ring*>(s)->radius; }
        else if (part == BODY_ELLIPSE) { auto* e = static_cast<Ellipse*>(s); ux = e->cx; uy = e->cy; }
        else uv = box.getGripPosition(s, part, ux, uy);
        const CoincidentMasterCategory pinCat = box.gripPinCategory(s, part);
        s->updateFromGrip(part, wx, wy, d.offX, d.offY);
        if (pinCat == CMC_AXIS_X || pinCat == CMC_AXIS_Y) {
            double gx, gy; box.getGripPosition(s, part, gx, gy);
            if (pinCat == CMC_AXIS_X) gy = 0; else gx = 0;
            s->updateFromGrip(part, gx, gy, 0, 0);
        } else if (pinCat == CMC_GRIP) box.projectBodyDragOntoPinnedAxis(s, part);
        if (part == BODY_LINE) { box.bodyDragFingerX = wx; box.bodyDragFingerY = wy; box.bodyDragFingerValid = true; }
        if (!box.enforceConstraintsStrict(s, part)) {
            d.rejected++;
            if (uv) { if (part == BODY_RING) static_cast<Ring*>(s)->setRadiusKeepingCenter(ur); else s->updateFromGrip(part, ux, uy, 0, 0); }
        }
        if (!box.consumeConstraintWarning().empty()) d.toasts++;
    };
    auto snap = [](ShapeBox& box) {
        std::vector<double> v;
        for (Shape* sh : box.shapes) for (int c = 0; c < ConstraintSolver::channelCountFor(sh); ++c) v.push_back(ConstraintSolver::liveChannel(sh, c));
        return v;
    };
    struct Scene {
        const char* name;
        std::function<void(ShapeBox&, Shape*&, ShapeType&, double&, double&)> build;   // sürüklenecek şekil / parça / tutma noktası
        std::function<double(ShapeBox&)> pinErr;     // orijine çivili noktanın orijinden uzaklığı
        std::function<double(ShapeBox&)> dimErr;     // ölçülü boyutların sapması (0: ölçü yok)
        std::function<double(ShapeBox&, double, double)> bodyDist;   // parmağın şeklin gövdesine uzaklığı
    };
    auto arcPt = [](Arc* a, double t) { const double ang = a->getStartAngle() + t * a->getSweepAngle();
                                        return std::make_pair(a->getCenterX() + a->getRadius() * std::cos(ang), a->getCenterY() + a->getRadius() * std::sin(ang)); };
    auto segDist = [](double px, double py, double x1, double y1, double x2, double y2) {
        const double dx = x2 - x1, dy = y2 - y1, L2 = dx * dx + dy * dy;
        double t = L2 > 0 ? ((px - x1) * dx + (py - y1) * dy) / L2 : 0; t = std::max(0.0, std::min(1.0, t));
        return std::hypot(px - x1 - t * dx, py - y1 - t * dy);
    };
    auto arcDist = [&](Arc* a, double px, double py) { double m = 1e300; for (int i = 0; i <= 400; ++i) { auto p = arcPt(a, i / 400.0); m = std::min(m, std::hypot(px - p.first, py - p.second)); } return m; };
    auto ellDist = [](Ellipse* e, double px, double py) { double m = 1e300; for (int i = 0; i < 800; ++i) { const double t = 2 * M_PI * i / 800; m = std::min(m, std::hypot(px - e->cx - e->rx * std::cos(t), py - e->cy - e->ry * std::sin(t))); } return m; };
    auto lineLenOf = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto shape = [](ShapeBox& b, int k) { return realShape(b, k); };
    std::vector<Scene> scenes;
    for (int dim = 0; dim < 2; ++dim) scenes.push_back({dim ? "daire, merkez orijinde, R20 ölçülü" : "daire, merkez orijinde, ölçüsüz",
        [dim](ShapeBox& b, Shape*& s, ShapeType& p, double& gx, double& gy) { auto* r = b.create_ring(0.3, -0.2, 20, 2.0f, 64, 1, 1, 1);
            b.addCoincidentToAxis(CMC_ORIGIN, r, CENTER_POINT_RING); if (dim) b.addRadius(r, 20); s = r; p = BODY_RING; gx = 20; gy = 0; },
        [&](ShapeBox& b) { auto* r = static_cast<Ring*>(shape(b, 0)); return std::hypot(r->x, r->y); },
        [dim, &shape](ShapeBox& b) { return dim ? std::fabs(static_cast<Ring*>(shape(b, 0))->radius - 20) : 0.0; },
        [&](ShapeBox& b, double fx, double fy) { auto* r = static_cast<Ring*>(shape(b, 0)); return std::fabs(std::hypot(fx - r->x, fy - r->y) - r->radius); }});
    for (int dim = 0; dim < 2; ++dim) scenes.push_back({dim ? "yay, merkez orijinde, R20 ölçülü" : "yay, merkez orijinde, ölçüsüz",
        [dim](ShapeBox& b, Shape*& s, ShapeType& p, double& gx, double& gy) { auto* a = b.create_arc(0.2, 0.1, 20, 0, 0, 20, 2.0f, 1, 1, 1);
            b.addCoincidentToAxis(CMC_ORIGIN, a, CENTER_POINT_ARC); if (dim) b.addRadius(a, 20); s = a; p = BODY_ARC;
            gx = 20 * std::cos(M_PI / 4); gy = 20 * std::sin(M_PI / 4); },
        [&](ShapeBox& b) { auto* a = static_cast<Arc*>(shape(b, 0)); return std::hypot(a->getCenterX(), a->getCenterY()); },
        [dim, &shape](ShapeBox& b) { return dim ? std::fabs(static_cast<Arc*>(shape(b, 0))->getRadius() - 20) : 0.0; },
        [&](ShapeBox& b, double fx, double fy) { return arcDist(static_cast<Arc*>(shape(b, 0)), fx, fy); }});
    scenes.push_back({"yay, BAŞ ucu orijinde, R20 ölçülü",
        [](ShapeBox& b, Shape*& s, ShapeType& p, double& gx, double& gy) { auto* a = b.create_arc(-20, 0.3, 0, 0, -20, 20, 2.0f, 1, 1, 1);
            b.addCoincidentToAxis(CMC_ORIGIN, a, START_POINT); b.addRadius(a, 20); s = a; p = BODY_ARC;
            gx = -20 + 20 * std::cos(M_PI / 4); gy = 20 * std::sin(M_PI / 4); },
        [&](ShapeBox& b) { auto p = arcPt(static_cast<Arc*>(shape(b, 0)), 0); return std::hypot(p.first, p.second); },
        [&](ShapeBox& b) { return std::fabs(static_cast<Arc*>(shape(b, 0))->getRadius() - 20); },
        [&](ShapeBox& b, double fx, double fy) { return arcDist(static_cast<Arc*>(shape(b, 0)), fx, fy); }});
    for (int dim = 0; dim < 2; ++dim) scenes.push_back({dim ? "elips, merkez orijinde, rx 20 / ry 10 ölçülü" : "elips, merkez orijinde, ölçüsüz",
        [dim](ShapeBox& b, Shape*& s, ShapeType& p, double& gx, double& gy) { auto* e = b.create_ellipse(0.2, -0.1, 20, 10, 2.0f, 64, 1, 1, 1);
            b.addCoincidentToAxis(CMC_ORIGIN, e, CENTER_POINT_ELLIPSE); if (dim) { b.addEllipseAxis(e, RX_POINT, 20); b.addEllipseAxis(e, RY_POINT, 10); }
            s = e; p = BODY_ELLIPSE; gx = 0; gy = 10; },
        [&](ShapeBox& b) { auto* e = static_cast<Ellipse*>(shape(b, 0)); return std::hypot(e->cx, e->cy); },
        [dim, &shape](ShapeBox& b) { auto* e = static_cast<Ellipse*>(shape(b, 0)); return dim ? std::max(std::fabs(e->rx - 20), std::fabs(e->ry - 10)) : 0.0; },
        [&](ShapeBox& b, double fx, double fy) { return ellDist(static_cast<Ellipse*>(shape(b, 0)), fx, fy); }});
    // Dikdörtgen 30 × 20, sol alt köşesi orijinde; gövdeden ALT kenar (orijine değen) ve ÜST kenar (değmeyen) — ölçüsüz ve ölçülü.
    for (int v = 0; v < 4; ++v) scenes.push_back({v == 0 ? "dikdörtgen, köşe orijinde, ölçüsüz, ALT kenar (orijine değen)" :
                                                  v == 1 ? "dikdörtgen, köşe orijinde, ölçüsüz, ÜST kenar" :
                                                  v == 2 ? "dikdörtgen, köşe orijinde, 30 × 20 ölçülü, ALT kenar" : "dikdörtgen, köşe orijinde, 30 × 20 ölçülü, ÜST kenar",
        [v](ShapeBox& b, Shape*& s, ShapeType& p, double& gx, double& gy) { b.create_rect(0.2, 20.1, 30.3, -0.2, 2.0f, 1, 1, 1);
            Line *top = static_cast<Line*>(realShape(b, 0)), *bot = static_cast<Line*>(realShape(b, 2));
            b.addCoincidentToAxis(CMC_ORIGIN, bot, END_POINT);   // alt kenar sağdan sola: END sol alt köşe
            if (v >= 2) { b.addLength(top, 30); b.addLength(static_cast<Line*>(realShape(b, 1)), 20); }
            s = (v % 2 == 0) ? bot : top; p = BODY_LINE; gx = 15; gy = (v % 2 == 0) ? 0 : 20; },
        [&](ShapeBox& b) { auto* bot = static_cast<Line*>(shape(b, 2)); return std::hypot(bot->x2, bot->y2); },
        [v, &shape, lineLenOf](ShapeBox& b) { if (v < 2) return 0.0;
            return std::max(std::fabs(lineLenOf(static_cast<Line*>(shape(b, 0))) - 30), std::fabs(lineLenOf(static_cast<Line*>(shape(b, 1))) - 20)); },
        [&, v](ShapeBox& b, double fx, double fy) { auto* l = static_cast<Line*>(shape(b, (v % 2 == 0) ? 2 : 0)); return segDist(fx, fy, l->x1, l->y1, l->x2, l->y2); }});
    scenes.push_back({"çizgi, baş orijinde, uç X ekseninde (ölçüsüz)",
        [](ShapeBox& b, Shape*& s, ShapeType& p, double& gx, double& gy) { auto* l = b.create_line(0.2, 0.1, 30, 0.3, 2.0f, 1, 1, 1);
            b.addCoincidentToAxis(CMC_ORIGIN, l, START_POINT); b.addCoincidentToAxis(CMC_AXIS_X, l, END_POINT); s = l; p = BODY_LINE; gx = 15; gy = 0; },
        [&](ShapeBox& b) { auto* l = static_cast<Line*>(shape(b, 0)); return std::max(std::hypot(l->x1, l->y1), std::fabs(l->y2)); },
        [](ShapeBox&) { return 0.0; },
        [&](ShapeBox& b, double fx, double fy) { auto* l = static_cast<Line*>(shape(b, 0)); return segDist(fx, fy, l->x1, l->y1, l->x2, l->y2); }});
    for (int dim = 0; dim < 3; ++dim) scenes.push_back({dim == 1 ? "üçgen O-A-B, O orijinde, OA 30 / OB 25 / AB 20 ölçülü" :
                                                        dim == 0 ? "üçgen O-A-B (orijinde birleşen iki çizgi + AB), ölçüsüz" :
                                                                   "üçgen O-A-B, ölçüsüz, A UCUNDAN (grip; karşılaştırma)",
        [dim](ShapeBox& b, Shape*& s, ShapeType& p, double& gx, double& gy) {
            auto* OA = b.create_line(0.2, 0.1, 30, 0.4, 2.0f, 1, 1, 1); auto* OB = b.create_line(-0.1, 0.2, 14, 20, 2.0f, 1, 1, 1);
            auto* AB = b.create_line(30, 0.4, 14, 20, 2.0f, 1, 1, 1);
            b.addCoincident(OA, START_POINT, OB, START_POINT); b.addCoincidentToAxis(CMC_ORIGIN, OA, START_POINT);
            b.addCoincident(OA, END_POINT, AB, START_POINT); b.addCoincident(OB, END_POINT, AB, END_POINT);
            if (dim == 1) { b.addLength(OA, 30); b.addLength(OB, 25); b.addLength(AB, 20); }
            s = OA; p = dim == 2 ? END_POINT : BODY_LINE;
            gx = dim == 2 ? OA->x2 : 0.5 * (OA->x1 + OA->x2); gy = dim == 2 ? OA->y2 : 0.5 * (OA->y1 + OA->y2); },
        [&](ShapeBox& b) { auto* OA = static_cast<Line*>(shape(b, 0)); auto* OB = static_cast<Line*>(shape(b, 1)); return std::max(std::hypot(OA->x1, OA->y1), std::hypot(OB->x1, OB->y1)); },
        [dim, &shape, lineLenOf](ShapeBox& b) { if (dim != 1) return 0.0;
            return std::max({std::fabs(lineLenOf(static_cast<Line*>(shape(b, 0))) - 30), std::fabs(lineLenOf(static_cast<Line*>(shape(b, 1))) - 25),
                             std::fabs(lineLenOf(static_cast<Line*>(shape(b, 2))) - 20)}); },
        [&](ShapeBox& b, double fx, double fy) { auto* l = static_cast<Line*>(shape(b, 0)); return segDist(fx, fy, l->x1, l->y1, l->x2, l->y2); }});

    for (const Scene& sc : scenes) {
        for (int dir = 0; dir < 2; ++dir) {   // 0: yana (+8, 0); 1: çapraz (+6, +6)
            ShapeBox box; Shape* s = nullptr; ShapeType part = NONE; double gx = 0, gy = 0;
            sc.build(box, s, part, gx, gy);
            box.consumeConstraintWarning(); box.pushState();
            const bool green = s->isFullyConstrained;
            const auto before = snap(box);
            const double ddx = dir ? 6.0 : 8.0, ddy = dir ? 6.0 : 0.0;
            Drag d = begin(box, s, part, gx, gy);
            double worstPin = 0, worstDim = 0, worstHard = 0;
            auto step = [&](double fx, double fy) {
                frame(d, fx, fy);
                worstPin = std::max(worstPin, sc.pinErr(box)); worstDim = std::max(worstDim, sc.dimErr(box));
                worstHard = std::max(worstHard, hardResidualMax(box, s));
            };
            for (int k = 1; k <= 10; ++k) step(gx + ddx * k / 10, gy + ddy * k / 10);
            const double near = sc.bodyDist(box, gx + ddx, gy + ddy), moved = snapshotDiff(before, snap(box));
            for (int k = 9; k >= 0; --k) step(gx + ddx * k / 10, gy + ddy * k / 10);
            const auto after1 = snap(box);
            const double back = snapshotDiff(before, after1), nearBack = sc.bodyDist(box, gx, gy);
            for (int c = 0; c < 2; ++c) {   // iki tur daha: fark BİRİKİYOR mu
                for (int k = 1; k <= 10; ++k) step(gx + ddx * k / 10, gy + ddy * k / 10);
                for (int k = 9; k >= 0; --k) step(gx + ddx * k / 10, gy + ddy * k / 10);
            }
            const double back3 = snapshotDiff(before, snap(box)), accum = snapshotDiff(after1, snap(box));
            printf("  %-58s %s: yeşil %d, orijin %.1e, ölçü %.1e, sert %.1e, parmak–gövde %.3f, hareket %.3f (parmak %.3f), geri: "
                   "başa fark 1 tur %.2e / 3 tur %.2e (artış %.1e), engel %d, ret %d, uyarı %d\n", sc.name, dir ? "çapraz" : "yana  ",
                   (int)green, worstPin, worstDim, worstHard, near, moved, std::hypot(ddx, ddy), back, back3, accum, d.blocked, d.rejected, d.toasts);
            (void)nearBack;
            const std::string tag = std::string(sc.name) + (dir ? " (çapraz)" : " (yana)");
            const std::string nm = sc.name;
            // Ölçüsüz üçgen: eskiden "kısalmasın" yumuşak tercihi (kLineShrinkKeepWeight) ileri-geri jestte B'yi cırcır
            // gibi kaydırıyordu (3 turda 19); 2026-11-17'den beri o satır sürükleme karesinde yok — artık o da denetlenir.
            // Yay (başı orijinde): ilk turda serbest dönüşte tek seferlik 3e-5 / 1.6e-3 kayma, sonra SABİT (birikmiyor).
            const bool oneTime = nm.find("BAŞ ucu") != std::string::npos;
            check(worstPin <= 1e-9 && worstDim <= 1e-9 && worstHard <= 1e-9, tag + ": orijin, ölçüler ve kısıtlar tam");
            check(d.toasts == 0 && (green || d.rejected == 0), tag + ": uyarı yok, (tam kısıtlı değilse) ret yok");
            check(moved <= 1.5 * std::hypot(ddx, ddy) + 1e-9, tag + ": şekil parmaktan fazla kaçmaz (birikerek kayma yok)");
            check(accum <= 1e-6, tag + ": ileri-geri turlarda fark birikmez");
            if (!oneTime) check(back <= 1e-6 || green, tag + ": geri çekişte başlangıca döner");
        }
    }
}

// Eksene çivili ucu olan çizginin / yayın GÖVDEDEN sürüklenmesi (2026-11-15, 49. teknik resim — emülatörde
// sol çene gövdeden sürüklenemiyordu). Eskiden ModeDispatcher, şeklin herhangi bir grip'i eksen/orijin pinli
// bir gruptaysa gövde sürüklemesini çözücüye sormadan engelliyor ve "çelişiyor" bildirimi veriyordu; test
// düzeneği bu kuralı taklit etmediğinden test geçiyordu. 2026-11-15'te yalnız ORİJİN pini engeller oldu, 2026-11-16'dan
// (50. teknik resim) beri hiçbir pin engellemez (ShapeBox::isBodyDragBlockedByPin her zaman false); tek eksene çivili
// şekil eksen boyunca rijit kayar (projectBodyDragOntoPinnedAxis), orijine çivili şekil orijin etrafında döner. appFrame: deviceDragFrame'in adımları, ama uygulamadaki gibi bildirim
// ölçülür (engelde tam kısıtlı değilse ModeDispatcher bildirim verir; ret bildirimi çözücüden gelir).
static void test_axis_pinned_line_body_drag_slides_along_axis() {
    printf("test_axis_pinned_line_body_drag_slides_along_axis\n");
    auto appFrame = [](DeviceDrag& d, float wx, float wy, int& warnings) {
        ShapeBox& box = *d.box; Shape* s = d.s; ShapeType part = d.part;
        if (box.isBodyDragBlockedByPin(s, part)) { d.blocked++; if (!s->isFullyConstrained) warnings++; return; }
        double ux = 0, uy = 0; bool uv = false;
        if (auto* l = dynamic_cast<Line*>(s)) { ux = l->x1; uy = l->y1; uv = (part == BODY_LINE); }
        else if (auto* a = dynamic_cast<Arc*>(s)) { ux = a->getCenterX(); uy = a->getCenterY(); uv = (part == BODY_ARC); }
        s->updateFromGrip(part, wx, wy, d.offX, d.offY);
        box.projectBodyDragOntoPinnedAxis(s, part);
        if (part == BODY_LINE) { box.bodyDragFingerX = wx; box.bodyDragFingerY = wy; box.bodyDragFingerValid = true; }
        if (!box.enforceConstraintsStrict(s, part)) { d.rejected++; if (uv) s->updateFromGrip(part, ux, uy, 0.0f, 0.0f); }
        if (!box.consumeConstraintWarning().empty()) warnings++;
    };
    auto lineLen = [](Line* l) { return std::hypot(l->x2 - l->x1, l->y2 - l->y1); };
    auto lineAng = [](Line* l) { return std::atan2(l->y2 - l->y1, l->x2 - l->x1); };

    // a / b) Serbest çizgi, başlangıç ucu X (a) ya da Y (b) eksenine çivili; gövdeden 10 kare (+1.2, +0.8).
    for (int ax = 0; ax < 2; ++ax) {
        const bool onX = (ax == 0);
        const char* tag = onX ? "a) X ekseni" : "b) Y ekseni";
        ShapeBox box;
        auto* l = onX ? box.create_line(10, 0, 30, 25, 2.0f, 1, 1, 1) : box.create_line(0, 10, 25, 30, 2.0f, 1, 1, 1);
        check(box.addCoincidentToAxis(onX ? CMC_AXIS_X : CMC_AXIS_Y, l, START_POINT), std::string(tag) + ": uç eksene çivili");
        box.consumeConstraintWarning();
        box.pushState();
        const double x0 = l->x1, y0 = l->y1, len0 = lineLen(l), ang0 = lineAng(l);
        const float gx = (float)((l->x1 + l->x2) / 2), gy = (float)((l->y1 + l->y2) / 2);
        DeviceDrag d = deviceDragBegin(box, l, BODY_LINE, gx, gy);
        int warnings = 0; double offAxis = 0;
        for (int k = 1; k <= 10; ++k) {
            appFrame(d, gx + 1.2f * k, gy + 0.8f * k, warnings);
            offAxis = std::max(offAxis, std::fabs(onX ? l->y1 : l->x1));
        }
        const double along = onX ? (l->x1 - x0) : (l->y1 - y0);
        printf("  %s: blocked %d, ret %d, bildirim %d, eksenden en büyük sapma %.1e, uç (%.6f, %.6f) → (%.6f, %.6f), "
               "eksen boyunca %+.9f, boy farkı %.1e, açı farkı %.1e\n",
               tag, d.blocked, d.rejected, warnings, offAxis, x0, y0, l->x1, l->y1, along,
               std::fabs(lineLen(l) - len0), std::fabs(lineAng(l) - ang0));
        check(d.blocked == 0 && d.rejected == 0, std::string(tag) + ": gövde sürüklemesi engellenmez / reddedilmez");
        check(offAxis < 1e-9, std::string(tag) + ": çivili uç her karede eksende");
        check(std::fabs(along - (onX ? 12.0 : 8.0)) < 1e-6, std::string(tag) + ": uç eksen boyunca parmağın bileşeni kadar kayar");
        check(std::fabs(lineLen(l) - len0) < 1e-6 && std::fabs(lineAng(l) - ang0) < 1e-6, std::string(tag) + ": rijit kayma (boy ve açı aynı)");
        check(warnings == 0, std::string(tag) + ": bildirim yok");
    }

    // c) Başlangıç ucu ORİJİNE çivili. 2026-11-15 … 11-16: gövdeden sürükleme ENGELLENİYORDU (blocked 10 / 10, geometri
    //    aynı; şekil tam kısıtlı değilse uygulamada sahte "çelişiyor" bildirimi). 50. teknik resimden beri (KULLANICI
    //    KARARI "dönerek izlesin") engel yok: sürükleme çözücüye gider. Üç durum:
    //    c1) serbest çizgi ve c2) boyu ölçülü (30): başı orijinde kalır, orijin etrafında döner, parmağın yönüne bakar,
    //        boy aynı (rotateOriginPinnedBodyDrag; ötelemeyle her karede uç birikerek kaçıyordu — ölçüldü: c1 uç (46, −37));
    //    c3) boy + açı ölçülü (tam kısıtlı, yeşil): kıpırdamaz, bildirim yok (enforceConstraintsStrict tam kısıtlı kapısı).
    for (int variant = 1; variant <= 3; ++variant) {
        ShapeBox box;
        auto* l = box.create_line(0, 0, 24, 18, 2.0f, 1, 1, 1);   // boy 30, açı 36.87°
        check(box.addCoincidentToAxis(CMC_ORIGIN, l, START_POINT), "c) uç orijine çivili");
        if (variant >= 2) box.addLength(l, 30.0);
        if (variant == 3) box.addAngle(l, nullptr, CMC_AXIS_X, std::atan2(18.0, 24.0) * 180.0 / M_PI);
        box.consumeConstraintWarning();
        box.pushState();
        const std::vector<double> before = sketchSnapshot(box);
        const double ang0 = lineAng(l);
        DeviceDrag d = deviceDragBegin(box, l, BODY_LINE, 12.0f, 9.0f);
        int warnings = 0; double worstOrigin = 0;
        for (int k = 1; k <= 10; ++k) {
            appFrame(d, 12.0f + 0.4f * k, 9.0f - 1.0f * k, warnings);   // aşağı-sağa: saat yönünde dönüş beklenir
            worstOrigin = std::max(worstOrigin, std::hypot(l->x1, l->y1));
        }
        const double fx = 12.0 + 4.0, fy = 9.0 - 10.0;   // son parmak (16, −1)
        const bool same = (sketchSnapshot(box) == before);
        printf("  c%d) orijin (%s): blocked %d / 10, ret %d, bildirim %d, başı orijinden en çok %.1e, açı %.4f° → %.4f°, boy %.6f, "
               "uç (%.6f, %.6f), geometri %s, yeşil %d\n", variant, variant == 1 ? "serbest" : variant == 2 ? "boy 30" : "tam kısıtlı",
               d.blocked, d.rejected, warnings, worstOrigin, ang0 * 180 / M_PI, lineAng(l) * 180 / M_PI, lineLen(l), l->x2, l->y2,
               same ? "aynı" : "değişti", (int)l->isFullyConstrained);
        check(d.blocked == 0 && warnings == 0, "c) orijine çivili çizginin gövdesi engellenmez, bildirim yok");
        check(worstOrigin < 1e-9, "c) başı her karede orijinde");
        if (variant <= 2)
            check(std::fabs(lineLen(l) - 30.0) < 1e-9 && std::fabs(lineAng(l) - std::atan2(fy, fx)) < 1e-9 && d.rejected == 0,
                  std::string(variant == 1 ? "c1) serbest" : "c2) boyu ölçülü") + " çizgi orijin etrafında döner, parmağın yönüne bakar (boy aynı), ret yok");
        if (variant == 3)
            check(same && l->isFullyConstrained, "c3) tam kısıtlı çizgi kıpırdamaz (sessiz)");
    }

    // d) Merdiven: bir uç X, öbür uç Y ekseninde, boy 25. Gövdeden (+0.8, +0.6) × 8. Kesin beklenti yalnız kısıt tamlığı.
    {
        ShapeBox box;
        auto* l = box.create_line(20, 0, 0, 15, 2.0f, 1, 1, 1);
        check(box.addCoincidentToAxis(CMC_AXIS_X, l, START_POINT) && box.addCoincidentToAxis(CMC_AXIS_Y, l, END_POINT) &&
              box.addLength(l, 25.0), "d) merdiven kuruldu");
        box.consumeConstraintWarning();
        box.pushState();
        const double sx = l->x1, ey = l->y2;
        DeviceDrag d = deviceDragBegin(box, l, BODY_LINE, 10.0f, 7.5f);
        int warnings = 0; double worst = 0;
        for (int k = 1; k <= 8; ++k) {
            appFrame(d, 10.0f + 0.8f * k, 7.5f + 0.6f * k, warnings);
            worst = std::max({worst, std::fabs(l->y1), std::fabs(l->x2), std::fabs(lineLen(l) - 25.0)});
            printf("    kare %d: alt uç (%.6f, %.1e), üst uç (%.1e, %.6f)\n", k, l->x1, l->y1, l->x2, l->y2);
        }
        printf("  d) merdiven: blocked %d, ret %d, bildirim %d, kısıt sapması %.1e, alt uç x %.6f → %.6f, üst uç y %.6f → %.6f\n",
               d.blocked, d.rejected, warnings, worst, sx, l->x1, ey, l->y2);
        check(d.blocked == 0, "d) iki eksene çivili çizginin gövdesi engellenmez");
        check(worst < 1e-6 && std::fabs(l->y1) < 1e-9 && std::fabs(l->x2) < 1e-9, "d) uçlar eksenlerde, boy 25");
    }

    // e) Yay: merkezi X eksenine çivili serbest yay, BODY_ARC (+1.0, +0.7) × 8.
    {
        ShapeBox box;
        auto* a = box.create_arc(10, 5, 20, 5, 10, 15, 2.0f, 1, 1, 1);
        check(box.addCoincidentToAxis(CMC_AXIS_X, a, CENTER_POINT_ARC), "e) yay merkezi X ekseninde");
        box.consumeConstraintWarning();
        box.pushState();
        auto angS = [&] { return std::atan2(a->body->getStartY() - a->getCenterY(), a->body->getStartX() - a->getCenterX()); };
        auto angE = [&] { return std::atan2(a->body->getEndY() - a->getCenterY(), a->body->getEndX() - a->getCenterX()); };
        const double cx0 = a->getCenterX(), cy0 = a->getCenterY(), r0 = a->getRadius(), s0 = angS(), e0 = angE();
        const float gx = (float)a->body->getStartX(), gy = (float)a->body->getStartY();
        DeviceDrag d = deviceDragBegin(box, a, BODY_ARC, gx, gy);
        int warnings = 0; double offAxis = 0;
        for (int k = 1; k <= 8; ++k) {
            appFrame(d, gx + 1.0f * k, gy + 0.7f * k, warnings);
            offAxis = std::max(offAxis, std::fabs(a->getCenterY()));
        }
        const double dr = std::fabs(a->getRadius() - r0), ds = std::fabs(angS() - s0), de = std::fabs(angE() - e0);
        printf("  e) yay: blocked %d, ret %d, bildirim %d, merkez (%.6f, %.6f) → (%.6f, %.1e), x %+.9f, "
               "eksenden en büyük sapma %.1e, yarıçap farkı %.1e, açı farkları %.1e / %.1e\n",
               d.blocked, d.rejected, warnings, cx0, cy0, a->getCenterX(), a->getCenterY(), a->getCenterX() - cx0,
               offAxis, dr, ds, de);
        check(d.blocked == 0 && d.rejected == 0 && warnings == 0, "e) yay gövdesi engellenmez / reddedilmez, bildirim yok");
        check(offAxis < 1e-9 && std::fabs(a->getCenterX() - cx0 - 8.0) < 1e-6, "e) merkez X ekseninde +8 kayar");
        check(dr < 1e-6 && ds < 1e-6 && de < 1e-6, "e) yarıçap ve açılar aynı");
    }
}

// Sabit Nokta, aynı FİZİKSEL noktadaki başka bir grup üyesinden düzenlenebilmeli (41. teknik resimde
// emülatörde bulundu): göbek merkezi + çizgi başı + yardımcı daire merkezi tek çakışıklık grubunda,
// sabitleme göbek merkezinde; arayüz üst üste duran grip'lerden çizgi başını seçince (25, 10) ikinci,
// çelişen bir sabitleme olarak ekleniyor ve "çelişiyor" diye reddediliyordu.
static void test_fixed_point_edit_from_other_group_member() {
    printf("test_fixed_point_edit_from_other_group_member\n");
    for (int which = 0; which < 2; ++which) {
        ShapeBox box;
        auto* hub = box.create_ring(19.0, 16.0, 12.0, 2.0f, 64, 1, 1, 1);
        auto* A = box.create_line(21.0, 14.0, 60.0, 40.0, 2.0f, 1, 1, 1);
        auto* C = box.create_ring(21.0, 16.0, 40.0, 2.0f, 64, 1, 1, 1);
        check(box.addFixedPoint(hub, CENTER_POINT_RING, 20.0, 15.0) && box.addRadius(hub, 12.0) &&
              box.addCoincident(hub, CENTER_POINT_RING, A, START_POINT) && box.addCoincident(hub, CENTER_POINT_RING, C, CENTER_POINT_RING),
              "Göbek merkezi sabit, çizgi başı ve daire merkezi ona çakışık");
        box.consumeConstraintWarning();
        Shape* member = which == 0 ? (Shape*)A : (Shape*)C;
        ShapeType grip = which == 0 ? START_POINT : CENTER_POINT_RING;
        check(box.addFixedPoint(member, grip, 25.0, 10.0), which == 0 ? "Çizgi başından (25, 10)" : "Daire merkezinden (25, 10)");
        check(box.consumeConstraintWarning().empty(), "Uyarısız");
        int fixedCount = 0; double fx = 0, fy = 0;
        for (const auto& g : box.geometricConstraints) if (g.type == GC_FIXED_POINT) { ++fixedCount; fx = g.value; fy = g.valueY; }
        check(fixedCount == 1 && fx == 25.0 && fy == 10.0, "Tek sabitleme kalır, değeri (25, 10)");
        check(approx(hub->x, 25.0, 1e-9) && approx(hub->y, 10.0, 1e-9) && approx(A->x1, 25.0, 1e-9) && approx(C->x, 25.0, 1e-9),
              "Grubun hepsi (25, 10)'da");
        ShapeBox re;
        check(re.load(box.save()), "Kaydet / yükle");
    }
}

// ── Kısıtlama silme ──────────────────────────────────────────────────────────
// Bir kısıtlamayı kaldırmak serbestlik derecesi EKLER: kayıt gitmeli, geometri
// olduğu yerde KALMALI (yeniden çözme yok) ve şekil artık serbestçe hareket
// edebilmeli. UI tarafı (ikona dokunma) yalnızca cihazda doğrulanabilir; burada
// silmenin ShapeBox üzerindeki etkisi test ediliyor.
static void test_remove_geometric_constraint() {
    printf("test_remove_geometric_constraint\n");
    ShapeBox box;
    auto* line = box.create_line(0, 0, 100, 5, 2.0f, 1, 1, 1);
    check(box.addHorizontal(line), "Yatay kısıtlama eklenmeli");
    check(box.geometricConstraints.size() == 1, "Kısıtlama listede olmalı");
    check(approx(line->y1, line->y2), "Çözücü çizgiyi yataya getirmiş olmalı");

    float yBefore = line->y1;
    check(box.removeGeometricConstraintAt(0), "Geçerli indeksle silme başarılı olmalı");
    check(box.geometricConstraints.empty(), "Kısıtlama kaydı kalmamalı");
    check(approx(line->y1, yBefore) && approx(line->y2, yBefore),
          "Silme GEOMETRİYİ değiştirmemeli (yalnızca kısıtı kaldırır)");

    // Artık yatay tutan bir şey yok: uç noktayı dikeyde oynatmak serbest olmalı
    line->y2 = yBefore + 40.0f;
    box.enforceConstraints(line, END_POINT);
    check(approx(line->y2, yBefore + 40.0f),
          "Kısıtlama silindikten sonra uç nokta serbestçe hareket edebilmeli");
}

// Silme SEÇİCİ olmalı: yalnızca hedeflenen indeksteki kısıtlama gitmeli,
// diğerleri (ve etkileri) aynen sürmeli.
static void test_remove_constraint_keeps_others() {
    printf("test_remove_constraint_keeps_others\n");
    ShapeBox box;
    auto* a = box.create_line(0, 0, 100, 5, 2.0f, 1, 1, 1);
    auto* b = box.create_line(0, 50, 100, 58, 2.0f, 1, 1, 1);
    check(box.addHorizontal(a), "a yatay olmalı");
    check(box.addHorizontal(b), "b yatay olmalı");
    check(box.geometricConstraints.size() == 2, "İki kısıtlama olmalı");

    check(box.removeGeometricConstraintAt(0), "İlk kısıtlama silinmeli");
    check(box.geometricConstraints.size() == 1, "Geriye tek kısıtlama kalmalı");
    check(box.hasGeometricConstraint(b, GC_HORIZONTAL),
          "Silinmeyen kısıtlama (b) yerinde durmalı");
    check(!box.hasGeometricConstraint(a, GC_HORIZONTAL),
          "Silinen kısıtlama (a) kalmamalı");

    // b hâlâ kısıtlı: ucunu oynatmak yatayı bozmamalı
    b->y2 += 30.0f;
    box.enforceConstraints(b, END_POINT);
    check(approx(b->y1, b->y2), "Kalan yatay kısıtlama hâlâ uygulanmalı");
}

// Çift-şekil kısıtlaması (Paralel) silinince İKİ şekil de serbest kalmalı.
static void test_remove_pair_constraint_frees_both() {
    printf("test_remove_pair_constraint_frees_both\n");
    ShapeBox box;
    auto* a = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* b = box.create_line(0, 50, 90, 60, 2.0f, 1, 1, 1);
    check(box.addParallel(a, b), "Paralel kısıtlama eklenmeli");
    check(box.geometricConstraints.size() == 1, "Kısıtlama listede olmalı");

    check(box.removeGeometricConstraintAt(0), "Paralel kısıtlama silinmeli");
    check(!box.hasGeometricConstraintPair(a, b, GC_PARALLEL), "Kayıt kalmamalı");

    // b'yi eğ: a artık takip etmemeli (paralellik zorlanmamalı)
    float aY2Before = a->y2;
    b->y2 = 120.0f;
    box.enforceConstraints(b, END_POINT);
    check(approx(a->y2, aY2Before), "Paralel silindikten sonra diğer çizgi etkilenmemeli");
}

// Çakışıklık grubunu silmek: iki nokta artık birlikte hareket etmemeli.
static void test_remove_coincident_group() {
    printf("test_remove_coincident_group\n");
    ShapeBox box;
    auto* p1 = box.create_point(10, 10, 1, 1, 1, 5.0f);
    auto* p2 = box.create_point(10, 10, 1, 1, 1, 5.0f);
    box.addCoincident(p1, BODY_POINT, p2, BODY_POINT);
    check(box.coincidentGroups.size() == 1, "Çakışıklık grubu oluşmalı");

    check(box.removeCoincidentGroupAt(0), "Grup silinmeli");
    check(box.coincidentGroups.empty(), "Grup kaydı kalmamalı");

    p1->x = 80.0f; p1->y = 80.0f;
    box.enforceConstraints(p1, BODY_POINT);
    check(approx(p2->x, 10.0f) && approx(p2->y, 10.0f),
          "Çakışıklık silindikten sonra ikinci nokta SÜRÜKLENMEMELİ");
}

// Eksene sabitlenmiş (pin'li) grubu silmek de pin'i kaldırmalı.
static void test_remove_axis_pinned_coincident_group() {
    printf("test_remove_axis_pinned_coincident_group\n");
    ShapeBox box;
    auto* p = box.create_point(30, 25, 1, 1, 1, 5.0f);
    box.addCoincidentToAxis(CMC_AXIS_X, p, BODY_POINT);
    box.enforceConstraints(p, BODY_POINT);
    check(approx(p->y, 0.0f), "Nokta X eksenine çekilmiş olmalı");
    check(box.gripPinCategory(p, BODY_POINT) == CMC_AXIS_X, "Grip X eksenine pinli olmalı");

    check(box.removeCoincidentGroupAt(0), "Pin'li grup silinmeli");
    check(box.gripPinCategory(p, BODY_POINT) == CMC_GRIP, "Pin kalkmalı");

    p->y = 40.0f;
    box.enforceConstraints(p, BODY_POINT);
    check(approx(p->y, 40.0f), "Pin silindikten sonra nokta eksenden ayrılabilmeli");
}

// Geçersiz indeksler sessizce yok sayılmalı (dokunma thread'i ile GL thread'i
// arasında indeks bayatlarsa çökmemeli).
static void test_remove_constraint_invalid_index() {
    printf("test_remove_constraint_invalid_index\n");
    ShapeBox box;
    auto* line = box.create_line(0, 0, 100, 5, 2.0f, 1, 1, 1);
    box.addHorizontal(line);
    check(!box.removeGeometricConstraintAt(-1), "Negatif indeks reddedilmeli");
    check(!box.removeGeometricConstraintAt(5), "Aralık dışı indeks reddedilmeli");
    check(!box.removeCoincidentGroupAt(0), "Boş listede silme reddedilmeli");
    check(box.geometricConstraints.size() == 1, "Geçersiz silme mevcut kaydı bozmamalı");
}

// Silme geri alınabilmeli (pushState GL thread'inde çağrılıyor; burada aynı sıra
// taklit ediliyor).
static void test_remove_constraint_undo_restores() {
    printf("test_remove_constraint_undo_restores\n");
    ShapeBox box;
    auto* line = box.create_line(0, 0, 100, 5, 2.0f, 1, 1, 1);
    box.addHorizontal(line);
    box.pushState();

    box.removeGeometricConstraintAt(0);
    box.pushState();
    check(box.geometricConstraints.empty(), "Silmeden sonra kısıtlama kalmamalı");

    box.undo();
    check(box.geometricConstraints.size() == 1, "Undo silinen kısıtlamayı geri getirmeli");
    check(box.geometricConstraints[0].type == GC_HORIZONTAL, "Geri gelen kısıtlama Yatay olmalı");
}

// Nokta çizgi üzerinde KALIR ama çizgi BOYUNCA serbesttir (çakışıklıktan farkı bu).
static void test_point_on_shape_slides_along_line() {
    printf("test_point_on_shape_slides_along_line\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    auto* rail = box.create_line(120, -80, 120, 80, 2.0f, 1, 1, 1);
    box.extendAt(l, 50, 0);

    // Rayı DÖNDÜR (bir ucunu kaydır): uç ray üzerinde kalmalı, ama aynı noktada değil
    rail->updateFromGrip(END_POINT, 170, 80, 0, 0);
    box.enforceConstraints(rail, END_POINT);
    check(approx(perpDist(l->x2, l->y2, rail), 0.0, 1.0),
          "Uzatılan uç ray DOĞRUSU üzerinde kalmalı");
}

// Kaydedip yüklerken yeni kısıtlama tipi korunmalı.
static void test_save_load_roundtrip_point_on_shape() {
    printf("test_save_load_roundtrip_point_on_shape\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    box.create_line(120, -50, 120, 50, 2.0f, 1, 1, 1);
    box.extendAt(l, 50, 0);
    std::string data = box.save();

    ShapeBox box2;
    check(box2.load(data), "Yükleme başarılı olmalı");
    int n = 0;
    for (const auto& gc : box2.geometricConstraints)
        if (gc.type == GC_POINT_ON_SHAPE) n++;
    check(n == 1, "point_on_shape kısıtlaması kaydedilip geri yüklenmeli");
}

// ── Nokta Şekil Üzerinde: MENÜDEN elle ekleme (çözücülü yol) ────────────────
// Kullanıcının senaryosu (2026-08-21): "bir dairenin merkezini bir çizginin
// üzerine taşımak" — mevcut araçlarla YAPILAMIYORDU.
static void test_point_on_shape_manual_circle_center_on_line() {
    printf("test_point_on_shape_manual_circle_center_on_line\n");
    ShapeBox box;
    auto* rail = box.create_line(-100, 40, 100, 40, 2.0f, 1, 1, 1);
    auto* ring = box.create_ring(0, 0, 30, 2.0f, 32, 1, 1, 1);   // merkez çizginin ALTINDA

    check(box.addPointOnShape(ring, CENTER_POINT_RING, rail), "Kısıtlama eklenebilmeli");
    check(approx(perpDist(ring->x, ring->y, rail), 0.0, 0.5),
          "Merkez çizginin ÜZERİNE gelmeli (çözücü çalışmalı)");
    check(approx(ring->radius, 30.0, 0.5), "Yarıçap değişmemeli");
    check(approx(rail->y1, 40.0, 0.5) && approx(rail->y2, 40.0, 0.5),
          "Hedef çizgi SABİT kalmalı (nokta şekle gelir, şekil noktaya değil)");
}

// Kısıtlama kurulduktan sonra da geçerli kalmalı: çizgi taşınınca merkez takip eder.
static void test_point_on_shape_manual_holds_after_drag() {
    printf("test_point_on_shape_manual_holds_after_drag\n");
    ShapeBox box;
    auto* rail = box.create_line(-100, 40, 100, 40, 2.0f, 1, 1, 1);
    auto* ring = box.create_ring(0, 0, 30, 2.0f, 32, 1, 1, 1);
    box.addPointOnShape(ring, CENTER_POINT_RING, rail);

    rail->updateFromGrip(BODY_LINE, 0, -35, 0, 0);   // rayı aşağı taşı
    box.enforceConstraints(rail, BODY_LINE);
    check(approx(perpDist(ring->x, ring->y, rail), 0.0, 1.0),
          "Ray taşınınca merkez ray ÜZERİNDE kalmalı");
}

// Nokta şekil boyunca SERBEST kalmalı (çakışıklık gibi tek noktaya kilitlenmemeli).
static void test_point_on_shape_manual_slides() {
    printf("test_point_on_shape_manual_slides\n");
    ShapeBox box;
    auto* rail = box.create_line(-100, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* ring = box.create_ring(0, 30, 20, 2.0f, 32, 1, 1, 1);
    box.addPointOnShape(ring, CENTER_POINT_RING, rail);
    check(approx(ring->y, 0.0, 0.5), "Merkez ray üzerine inmeli");

    // Merkezi ray BOYUNCA sürükle: serbestçe kaymalı
    ring->updateFromGrip(CENTER_POINT_RING, 70, 0, 0, 0);
    check(box.enforceConstraintsStrict(ring, CENTER_POINT_RING), "Ray boyunca kayma serbest olmalı");
    check(approx(ring->x, 70.0, 1.0), "Merkez ray boyunca istenen yere gidebilmeli");
    check(approx(ring->y, 0.0, 0.5), "Ama ray üzerinde kalmalı");
}

// Aynı kayıt iki kez eklenmemeli.
static void test_point_on_shape_no_duplicate() {
    printf("test_point_on_shape_no_duplicate\n");
    ShapeBox box;
    auto* rail = box.create_line(-100, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* ring = box.create_ring(0, 30, 20, 2.0f, 32, 1, 1, 1);
    check(box.addPointOnShape(ring, CENTER_POINT_RING, rail), "İlk ekleme başarılı");
    check(!box.addPointOnShape(ring, CENTER_POINT_RING, rail), "İkinci ekleme reddedilmeli");
    int n = 0;
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_POINT_ON_SHAPE) n++;
    check(n == 1, "Tek kayıt olmalı");
}

// Şeklin kendi üzerine ve Point olmayan hedeflere izin verilmemeli.
static void test_point_on_shape_rejects_invalid() {
    printf("test_point_on_shape_rejects_invalid\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* p = box.create_point(20, 20, 1, 1, 1, 5.0f);
    check(!box.addPointOnShape(l, END_POINT, l), "Şekil KENDİ üzerine kısıtlanamaz");
    check(!box.addPointOnShape(l, END_POINT, p), "Hedef bir EĞRİ olmalı, nokta olamaz");
    check(!box.addPointOnShape(l, CENTER_POINT_ARC, nullptr), "Hedefsiz eklenemez");
}

// Elle eklerken çelişki varsa kayıt GERİ ALINMALI (solveAndCommitOrReject deseni).
static void test_point_on_shape_conflict_rolls_back() {
    printf("test_point_on_shape_conflict_rolls_back\n");
    ShapeBox box;
    auto* rail = box.create_line(-100, 40, 100, 40, 2.0f, 1, 1, 1);
    auto* p = box.create_point(0, 0, 1, 1, 1, 5.0f);
    // Noktayı ORİJİNE, rayın iki ucunu da y=40'a sabitle: artık ikisi de hiçbir yere
    // gidemez. (Eskiden ray serbestti ve bu yine de "çelişki" sayılıyordu — oysa ray
    // orijine inebilir; o durum aşağıdaki testte KABUL ediliyor, 2026-11-03.)
    box.addCoincidentToAxis(CMC_ORIGIN, p, BODY_POINT);
    box.addFixedPoint(rail, START_POINT, -100, 40);
    box.addFixedPoint(rail, END_POINT, 100, 40);

    bool ok = box.addPointOnShape(p, BODY_POINT, rail);
    check(!ok, "Orijine sabit nokta y=40 çizgisine getirilemez, reddedilmeli");
    for (const auto& gc : box.geometricConstraints)
        check(gc.type != GC_POINT_ON_SHAPE, "Reddedilen kayıt listede KALMAMALI");
    check(approx(p->x, 0.0, 0.5) && approx(p->y, 0.0, 0.5), "Nokta orijinde kalmalı");
    check(approx(rail->y1, 40.0, 1e-3) && approx(rail->y2, 40.0, 1e-3), "Ray yerinde kalmalı");
}

// Fillet'ten BAĞIMSIZ, doğrudan kurulan bir Teğet kısıtlaması (çizgi-yay);
// taraflardan BİRİNİ Aynala/Döndür — orijinal çift hâlâ teğetliği koruyarak
// çözülebilmeli, kopya bağımsız kalmalı.
static void test_direct_tangent_pair_survives_copy_tool_on_one_member() {
    printf("test_direct_tangent_pair_survives_copy_tool_on_one_member\n");
    ShapeBox box;
    auto* line = box.create_line(0, -20, 100, -20, 2.0f, 1, 1, 1); // y=-20'de yatay
    auto* arc = box.create_arc(50, 0, 60, 0, 40, 0, 2.0f, 1, 1, 1); // merkez (50,0), r=10 (üstte, y=-20'ye teğet DEĞİL henüz)
    // Teğetlik: çözücü merkezi/yarıçapı HANGİSİYLE sağlarsa sağlasın (least-squares
    // en-az-hareket ilkesi hangisini seçeceğini garanti etmiyor) — asıl kontrol
    // GERÇEKTEN teğet olup olmadığı, belirli bir yarıçap DEĞERİ değil.
    check(box.addTangent(line, arc), "Çizgi-yay teğetliği kurulmalı");
    check(approx(perpDist(arc->getCenterX(), arc->getCenterY(), line), arc->getRadius(), 0.5),
          "Çözücü GERÇEKTEN teğet bir konfigürasyon bulmalı");

    check(box.mirrorAt(arc, nullptr, CMC_AXIS_X), "Teğet yay Aynalanabilmeli");
    check(box.rotateAt(line, 50, -20, 15.0f), "Teğet çizgi Döndürülebilmeli");

    // Orijinal çift hâlâ teğet olmalı (kopyalar onu bozmadı).
    check(box.hasGeometricConstraintPair(line, arc, GC_TANGENT), "Orijinal teğetlik kısıtı KORUNMALI");
    check(approx(perpDist(arc->getCenterX(), arc->getCenterY(), line), arc->getRadius(), 0.5),
          "Orijinal çift hâlâ GERÇEKTEN teğet olmalı (geometrik olarak)");
}

// KAPI TESTİ 1/3: orijine çakışık uç KOPMAMALI.
// (Kapı olmadan ölçüldü: uç (0,0)'dan (80,60)'a savruluyordu.)
static void test_body_drag_does_not_break_origin_pin() {
    printf("test_body_drag_does_not_break_origin_pin\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, l, START_POINT), "Orijine çakışıklık kurulmalı");
    for (int i = 0; i < 20; i++) {
        l->updateFromGrip(BODY_LINE, l->x1 + 4.0f, l->y1 + 3.0f, 0, 0);
        box.enforceConstraints(l, BODY_LINE);
    }
    check(std::hypot(l->x1, l->y1) < 0.5,
          "Orijine çakışık uç gövde sürüklemesinde ORİJİNDE kalmalı");
}

// KAPI TESTİ 2/3: sabit nokta KOPMAMALI. (Kapısız: (10,10) → (90,70).)
static void test_body_drag_does_not_break_fixed_point() {
    printf("test_body_drag_does_not_break_fixed_point\n");
    ShapeBox box;
    auto* l = box.create_line(10, 10, 110, 10, 2.0f, 1, 1, 1);
    check(box.addFixedPoint(l, START_POINT, 10, 10), "Sabit nokta kurulmalı");
    for (int i = 0; i < 20; i++) {
        l->updateFromGrip(BODY_LINE, l->x1 + 4.0f, l->y1 + 3.0f, 0, 0);
        box.enforceConstraints(l, BODY_LINE);
    }
    check(std::hypot(l->x1 - 10.0, l->y1 - 10.0) < 0.5,
          "Sabit noktalı uç gövde sürüklemesinde YERİNDE kalmalı");
}

// KAPI TESTİ 3/3: eksen pini KOPMAMALI. (Kapısız: y=0 → y=50.)
static void test_body_drag_does_not_break_axis_pin() {
    printf("test_body_drag_does_not_break_axis_pin\n");
    ShapeBox box;
    auto* l = box.create_line(20, 0, 120, 40, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_AXIS_X, l, START_POINT), "Eksen pini kurulmalı");
    for (int i = 0; i < 20; i++) {
        l->updateFromGrip(BODY_LINE, l->x1 + 3.0f, l->y1 + 2.5f, 0, 0);
        box.enforceConstraints(l, BODY_LINE);
    }
    check(std::fabs(l->y1) < 0.5,
          "X eksenine pinli uç gövde sürüklemesinde eksende kalmalı");
}

// Çakışıklık grubu da listeden silinebilmeli.
static void test_constraint_list_can_delete_a_coincident_group() {
    printf("test_constraint_list_can_delete_a_coincident_group\n");
    ShapeBox box;
    auto* a = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* b = box.create_line(100, 0, 100, 80, 2.0f, 1, 1, 1);
    box.addCoincident(a, END_POINT, b, START_POINT); box.consumeConstraintWarning();
    check((int)box.coincidentGroups.size() == 1, "Bir grup");
    check(box.removeConstraintFromList('C', 0), "Grup silinebilmeli");
    box.consumeConstraintWarning();
    check(box.coincidentGroups.empty(), "Grup gitmeli");
    check(clSplitLines(box.constraintListText()).empty(), "Liste boşalmalı");
}

// KAPSAM: ortak TEK çizgiye teğet daireler bu tercihten ETKİLENMEMELİ — aralarındaki
// mesafe zaten serbest olmalı (bir rayın üzerinde dizili daireler).
static void test_circles_sharing_only_one_tangent_are_not_coupled() {
    printf("test_circles_sharing_only_one_tangent_are_not_coupled\n");
    ShapeBox box;
    auto* rail = box.create_line(-500, 0, 500, 0, 2.0f, 1, 1, 1);
    box.addHorizontal(rail); box.consumeConstraintWarning();
    auto* a = box.create_ring(0, 30, 30, 2.0f, 64, 1, 1, 1);
    auto* b = box.create_ring(200, 30, 30, 2.0f, 64, 1, 1, 1);
    check(box.addTangent(rail, a) && box.addTangent(rail, b), "İkisi de RAYA teğet");
    box.consumeConstraintWarning();
    double d0 = std::hypot(b->x - a->x, b->y - a->y);

    // b'yi a'ya DOĞRU sürükle: tek ortak teğet var, direnç OLMAMALI.
    DeviceDrag d = deviceDragBegin(box, b, CENTER_POINT_RING, b->x, b->y);
    for (int k = 1; k <= 20; k++) deviceDragFrame(d, b->x - 7.0f, b->y);
    double d1 = std::hypot(b->x - a->x, b->y - a->y);
    check(d1 < d0 - 100.0, "Tek ortak teğetli daireler serbestçe YAKLAŞABİLMELİ");
    check(approx(perpDist(b->x, b->y, rail), b->radius, 0.5), "Teğetlik korunmalı");
}

// ═══════════════════════════════════════════════════════════════════════════
// ORİJİNE İKİNCİ NOKTA ÇAKIŞTIRILAMAZ (2026-09-01, kullanıcı bildirdi)
//
// Kullanıcı: *"Her iki dairenin de merkezlerini X eksenine çakışık yaptığım anda slot
// boyutu küçüldü ve ekranda sanki tek bir daire varmış gibi görünüyor."*
//
// Çember-çifti gauge'ı eklendikten SONRA bile sürdü; sebep başkaydı. ÖLÇÜLDÜ: belirti
// yalnızca iki merkez de ORİJİNE pinlenince çıkıyor (merkez arası 193 → 0.00); X
// EKSENİNE pinlemek sorunsuz (193 korunuyor). Cihazda buraya yanlışlıkla düşülüyor:
// `handleCoincidentMode` orijini EKSENDEN ÖNCE sınıyor, dolayısıyla X eksenine orijine
// yakın bir yerden dokunmak ORİJİNİ seçiyor.
//
// Orijin bir NOKTADIR: iki AYRI grip'i oraya çivilemek "bu iki nokta aynı yerde" demek
// ve çözücü bunu şekilleri ÜST ÜSTE getirerek sağlıyor. Artık AÇIK bir mesajla
// reddediliyor. EKSENLER bu kurala GİRMEZ — eksen bir DOĞRUDUR, üzerine istenildiği
// kadar nokta çivilenebilir.

// Kural AYNI BAĞLI BİLEŞEN içindir: slotun iki dairesi ortak teğetlerle bağlı olduğu
// için ikisini birden orijine çivilemek şekli YOK EDER → reddedilir.
static void test_second_origin_pin_in_same_component_is_rejected() {
    printf("test_second_origin_pin_in_same_component_is_rejected\n");
    ShapeBox box;
    const float r = 30.0f;
    auto* a = box.create_ring(0, 40, r, 2.0f, 64, 1, 1, 1);
    auto* b = box.create_ring(200, 40, r, 2.0f, 64, 1, 1, 1);
    auto* top = box.create_line(-60, 40 + r, 260, 40 + r, 2.0f, 1, 1, 1);
    auto* bot = box.create_line(-60, 40 - r, 260, 40 - r, 2.0f, 1, 1, 1);
    box.addTangent(top, a); box.addTangent(top, b);
    box.addTangent(bot, a); box.addTangent(bot, b); box.consumeConstraintWarning();

    check(box.addCoincidentToAxis(CMC_ORIGIN, a, CENTER_POINT_RING), "Birinci merkez orijine");
    box.consumeConstraintWarning();
    check(approx(a->x, 0.0, 0.05) && approx(a->y, 0.0, 0.05), "Birinci merkez orijine gitmeli");
    double d0 = std::hypot(b->x - a->x, b->y - a->y);

    bool second = box.addCoincidentToAxis(CMC_ORIGIN, b, CENTER_POINT_RING);
    std::string warn = box.consumeConstraintWarning();
    check(!second, "AYNI bileşendeki İKİNCİ nokta orijine çakışık YAPILAMAMALI");
    check(!warn.empty(), "Reddediliş MESAJ bırakmalı (sessiz başarısızlık değil)");
    check(approx(std::hypot(b->x - a->x, b->y - a->y), d0, 0.05),
          "Reddedilen istek geometriyi HİÇ değiştirmemeli (slot çökmemeli)");
    check((int)box.coincidentGroups.size() == 1, "Yeni bir grup açılmamalı");

    // AYNI grip'i yeniden orijine pinlemek sorun DEĞİL (no-op).
    check(box.addCoincidentToAxis(CMC_ORIGIN, a, CENTER_POINT_RING), "Aynı nokta yeniden pinlenebilmeli");
    box.consumeConstraintWarning();
}

// BAĞIMSIZ iki noktayı orijine pinlemek MEŞRU — deforme olacak bir şey yok.
// (test_fully_constrained_flags bunu zaten yapıyor; kural onu bozmamalı.)
static void test_independent_points_may_both_pin_to_origin() {
    printf("test_independent_points_may_both_pin_to_origin\n");
    ShapeBox box;
    auto* p = box.create_point(30, 40, 1, 1, 1, 2.0f);
    auto* l = box.create_line(50, 50, 150, 50, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_ORIGIN, p, BODY_POINT), "Bağımsız nokta orijine");
    box.consumeConstraintWarning();
    check(box.addCoincidentToAxis(CMC_ORIGIN, l, START_POINT),
          "BAĞIMSIZ ikinci nokta da orijine pinlenebilmeli");
    box.consumeConstraintWarning();
    check(approx(p->x, 0.0, 0.05) && approx(p->y, 0.0, 0.05), "Nokta orijinde");
    check(approx(l->x1, 0.0, 0.05) && approx(l->y1, 0.0, 0.05), "Çizginin ucu da orijinde");
}

// EKSENE birden çok nokta çivilemek MEŞRU — eksen bir doğrudur.
static void test_many_points_can_pin_to_the_same_axis() {
    printf("test_many_points_can_pin_to_the_same_axis\n");
    ShapeBox box;
    auto* a = box.create_ring(0, 40, 30, 2.0f, 64, 1, 1, 1);
    auto* b = box.create_ring(200, 40, 30, 2.0f, 64, 1, 1, 1);
    auto* c = box.create_ring(400, 40, 30, 2.0f, 64, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_AXIS_X, a, CENTER_POINT_RING), "1. merkez X eksenine");
    box.consumeConstraintWarning();
    check(box.addCoincidentToAxis(CMC_AXIS_X, b, CENTER_POINT_RING), "2. merkez X eksenine");
    box.consumeConstraintWarning();
    check(box.addCoincidentToAxis(CMC_AXIS_X, c, CENTER_POINT_RING), "3. merkez X eksenine");
    box.consumeConstraintWarning();
    check(approx(a->y, 0.0, 0.05) && approx(b->y, 0.0, 0.05) && approx(c->y, 0.0, 0.05),
          "Üçü de X ekseninde olmalı");
    check(approx(a->x, 0.0, 0.5) && approx(b->x, 200.0, 0.5) && approx(c->x, 400.0, 0.5),
          "X konumları KORUNMALI (eksen yalnızca y'yi kilitler)");
}

// ÇAKIŞIK olan iki uç TEK bir gruptur — o grubu orijine pinlemek meşru ve
// reddedilmemeli (kural "AYRI gruplar" içindir).
static void test_coincident_pair_can_still_pin_to_origin() {
    printf("test_coincident_pair_can_still_pin_to_origin\n");
    ShapeBox box;
    auto* l1 = box.create_line(10, 10, 100, 10, 2.0f, 1, 1, 1);
    auto* l2 = box.create_line(10, 10, 10, 100, 2.0f, 1, 1, 1);
    check(box.addCoincident(l1, START_POINT, l2, START_POINT), "İki uç çakışık");
    box.consumeConstraintWarning();
    check((int)box.coincidentGroups.size() == 1, "Tek grup");
    check(box.addCoincidentToAxis(CMC_ORIGIN, l1, START_POINT), "Grup orijine pinlenebilmeli");
    box.consumeConstraintWarning();
    check(approx(l1->x1, 0.0, 0.05) && approx(l1->y1, 0.0, 0.05), "Ortak uç orijinde");
    check(approx(l2->x1, 0.0, 0.05) && approx(l2->y1, 0.0, 0.05), "İkinci çizginin ucu da orijinde");
    // Aynı grubun ÖTEKİ üyesinden pinlemek de no-op olmalı, reddedilmemeli.
    check(box.addCoincidentToAxis(CMC_ORIGIN, l2, START_POINT), "Aynı gruptan tekrar pin: no-op");
    box.consumeConstraintWarning();
}

// ═══════════════════════════════════════════════════════════════════════════
// ÇAKIŞIKLIK, NOKTA-ŞEKİL-ÜZERİNDE'yi KAPSAR — fazlalık atılır (2026-09-01)
//
// Kullanıcının CİHAZDAN ÇEKİLEN gerçek slot projesinde ölçüldü: her köşede HEM
// çakışıklık HEM nokta-şekil-üzerinde vardı (10 kısıtlama). Sahne 14 bilinmeyene karşı
// 19 denkleme çıkıyordu. Fazlalığın kaynağı Kırp'ın iki aşaması: önce ÇİZGİLER
// kırpılırken daireler hâlâ tam daire olduğu için kesim ucu bir grip'e çakışamıyor ve
// `addPointOnShape(uç, daire)` ekleniyor; SONRA daireler kırpılıp yay olunca yayın yeni
// uçları o çizgi uçlarıyla ÇAKIŞIK yapılıyor.
static void test_coincidence_removes_redundant_point_on_shape() {
    printf("test_coincidence_removes_redundant_point_on_shape\n");
    ShapeBox box;
    auto* rail = box.create_line(0, 0, 200, 0, 2.0f, 1, 1, 1);
    auto* leg  = box.create_line(50, 60, 50, 0, 2.0f, 1, 1, 1);
    check(box.addPointOnShape(leg, END_POINT, rail), "Önce nokta-şekil-üzerinde");
    box.consumeConstraintWarning();
    check(box.hasGeometricConstraint(leg, GC_POINT_ON_SHAPE), "Kısıtlama kuruldu");

    // Şimdi AYNI ucu rayın BİR UCUYLA çakışık yap: çakışıklık zaten "ray üzerinde"yi
    // kapsar, fazlalık DÜŞMELİ.
    check(box.linkCoincident(leg, END_POINT, rail, START_POINT), "Çakışıklık kurulabilmeli");
    check(!box.hasGeometricConstraint(leg, GC_POINT_ON_SHAPE),
          "Fazlalık nokta-şekil-üzerinde DÜŞMELİ");
    check((int)box.coincidentGroups.size() == 1, "Çakışıklık grubu kurulmuş olmalı");

    // BAŞKA bir şekle olan nokta-şekil-üzerinde ETKİLENMEMELİ.
    auto* other = box.create_line(0, 100, 200, 100, 2.0f, 1, 1, 1);
    check(box.addPointOnShape(leg, START_POINT, other), "Başka şekle kısıt");
    box.consumeConstraintWarning();
    check(box.linkCoincident(leg, END_POINT, rail, END_POINT), "Başka bir çakışıklık daha");
    check(box.hasGeometricConstraint(leg, GC_POINT_ON_SHAPE),
          "İLGİSİZ nokta-şekil-üzerinde KORUNMALI");
}

// Eski projeler yüklenirken de onarılır (kullanıcının kayıtlı slotu böyleydi).
static void test_load_repairs_redundant_point_on_shape() {
    printf("test_load_repairs_redundant_point_on_shape\n");
    ShapeBox box;
    auto* rail = box.create_line(0, 0, 200, 0, 2.0f, 1, 1, 1);
    auto* leg  = box.create_line(50, 60, 50, 0, 2.0f, 1, 1, 1);
    box.addPointOnShape(leg, END_POINT, rail); box.consumeConstraintWarning();
    // Çakışıklığı DOĞRUDAN ekleyerek fazlalığı yapay olarak yarat (eski dosya kalıbı):
    CoincidentGroup g;
    g.members.push_back({leg, END_POINT});
    g.members.push_back({rail, START_POINT});
    box.coincidentGroups.push_back(g);
    check(box.hasGeometricConstraint(leg, GC_POINT_ON_SHAPE), "Fazlalık kuruldu");

    std::string json = box.save();
    box.clear();
    check(box.load(json), "Yüklenebilmeli");
    bool stillRedundant = false;
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_POINT_ON_SHAPE) stillRedundant = true;
    check(!stillRedundant, "YÜKLEME fazlalığı onarmalı");
    check((int)box.coincidentGroups.size() == 1, "Çakışıklık korunmalı");
}

// Kaçak koruması SIRADAN teğetliğe karışmamalı: hiçbir şey kısıtlamıyorsa çizgi
// referanstır, DAİRE ona gelir (birinci denemenin semantiği).
static void test_ordinary_tangent_still_moves_the_circle_not_the_line() {
    printf("test_ordinary_tangent_still_moves_the_circle_not_the_line\n");
    ShapeBox box;
    Ring* c = box.create_ring(0.0f, 0.0f, 10.0f, 1.0f, 64, 0.7f, 0.7f, 0.7f);
    Line* l = box.create_line(-50.0f, 30.0f, 50.0f, 30.0f, 1.0f, 0.7f, 0.7f, 0.7f);
    check(box.addTangent(c, l), "Sıradan teğetlik kabul edilmeli");
    check(approx(l->y1, 30.0) && approx(l->y2, 30.0) &&
          approx(l->x1, -50.0) && approx(l->x2, 50.0), "Çizgi YERİNDE kalmalı");
    // Yarıçap SERBEST olduğu için en-küçük-kareler düzeltmeyi merkez ile yarıçap
    // arasında paylaştırır (ölçülen: merkez y 0->10, yarıçap 10->20) — bu ESKİDEN
    // BERİ böyle ve kaçak koruması buna karışmaz. Test o paylaşımı DEĞİL, korumanın
    // araya girmediğini sabitler: çizgi yerinde, teğetlik sağlanmış, hiçbir şey uçmamış.
    check(approx(perpDist(c->getCenterX(), c->getCenterY(), l), c->radius, 0.05),
          "Teğetlik sağlanmalı");
    check(std::fabs(c->getCenterX()) < 5.0 && std::fabs(c->getCenterY()) < 40.0,
          "Daire çizimin içinde kalmalı");
}

// Kullanıcı telefonda (2026-12-23): Paralel iki çizgiden üsttekini ucundan birkaç tur çevirince alttaki noktaya indi (her karede
// boy × cos(dönüş)). Hız = kare başına derece; sonra ters yöne aynı tur: başlangıca dönmeli.
static void test_rotating_a_parallel_line_does_not_shrink_the_other() {
    printf("test_rotating_a_parallel_line_does_not_shrink_the_other\n");
    for (int variant = 0; variant < 4; ++variant)       // 0 iki sol uç sabit, 1 alttaki serbest, 2 köşesinde serbest çizgi, 3 Açı
        for (double step : {1.0, 10.0, 20.0}) {
            ShapeBox box;
            Line* up = box.create_line(-60, 20, 60, 20, 1, .7f, .7f, .7f);
            Line* lo = variant == 3 ? box.create_line(-60, -20, -60, -140, 1, .7f, .7f, .7f)
                                    : box.create_line(-60, -20, 60, -20, 1, .7f, .7f, .7f);
            bool ok = box.addFixedPoint(up, START_POINT, -60, 20);
            if (variant != 1) ok = box.addFixedPoint(lo, START_POINT, -60, -20) && ok;
            if (variant == 2) ok = box.addCoincident(lo, END_POINT, box.create_line(60, -20, 90, 40, 1, .7f, .7f, .7f), START_POINT) && ok;
            ok = (variant == 3 ? box.addAngle(up, lo, CMC_GRIP, 270) : box.addParallel(up, lo)) && ok;
            check(ok, "Kısıtlar kurulmalı");
            const double x1 = lo->x1, y1 = lo->y1, x2 = lo->x2, y2 = lo->y2;
            double worst = 0, hard = 0;
            DeviceDrag d = deviceDragBegin(box, up, END_POINT, 60, 20);
            const int n = (int)std::lround(3 * 360 / step);
            for (int k = 1; k <= 2 * n; ++k) {
                const double g = (k <= n ? k : 2 * n - k) * step * M_PI / 180;
                deviceDragFrame(d, (float)(-60 + 120 * std::cos(g)), (float)(20 + 120 * std::sin(g)));
                worst = std::max(worst, std::fabs(lineLen(lo) - 120)); hard = std::max(hard, hardResidualMax(box, up));
            }
            const double back = std::max(std::hypot(lo->x1 - x1, lo->y1 - y1), std::hypot(lo->x2 - x2, lo->y2 - y2));
            printf("  tür %d, %2.0f°/kare: boy sapması %.1e, geri dönüş %.1e, sert artık %.1e, ret %d\n", variant, step, worst, back, hard, d.rejected);
            // Eksene tam gelen karede tutulan uç parmağın 4e-5 gerisinde kalabiliyor (2. faz, eskiden de; birikmez): paya eklenir.
            const double lag = std::hypot(up->x2 - 60, up->y2 - 20);
            check(worst < 1e-6 && back < 1e-6 + 2 * lag && lag < 1e-4, "Üstteki çevrilince alttakinin boyu değişmez, geri çevrilince başlangıca döner");
            check(hard < 1e-9 && d.rejected == 0, "Kısıtlar her karede tam");
        }
}

// Teğet'te serbest daire en kısa yoldan (referansa dik) gider, boyu değişmez (2026-12-23). Eskiden 8° eğik çizgide 40 birimlik
// boşluk daireyi 93 birim yana kaydırıyor, yatayda da yarıçapı 20 → 40 yapıyordu.
static void test_tangent_takes_the_shortest_path() {
    printf("test_tangent_takes_the_shortest_path\n");
    double worst = 0; bool all = true;
    for (double deg : {0.0, 3.0, 8.0, 20.0, 45.0, 90.0, 120.0, 172.0})
        for (double gap : {2.0, 40.0, -8.0})
            for (int variant = 0; variant < 4; ++variant) {      // 1: ters seçim sırası, 2: ölçülü yarıçap, 3: eş merkezli daire
                ShapeBox box;
                const double c = std::cos(deg * M_PI / 180), s = std::sin(deg * M_PI / 180);
                Line* l = box.create_line(-100 * c, -100 * s, 100 * c, 100 * s, 1, .7f, .7f, .7f);
                const double x0 = -25 * c - (20 + gap) * s, y0 = -25 * s + (20 + gap) * c;
                Ring* r = box.create_ring(x0, y0, 20, 1, 64, .7f, .7f, .7f);
                Ring* in = nullptr;
                if (variant == 2) all = box.addRadius(r, 20.0) && all;
                if (variant == 3) { in = box.create_ring(x0, y0, 8, 1, 64, .7f, .7f, .7f); all = box.addConcentric(r, in) && all; }
                const double lx1 = l->x1, ly1 = l->y1, lx2 = l->x2, ly2 = l->y2;
                all = (variant == 1 ? box.addTangent(r, l) : box.addTangent(l, r)) && all;
                const double ex = x0 + gap * s, ey = y0 - gap * c;
                worst = std::max({worst, std::hypot(r->x - ex, r->y - ey), std::fabs((double)r->radius - 20),
                                  std::hypot(l->x1 - lx1, l->y1 - ly1), std::hypot(l->x2 - lx2, l->y2 - ly2)});
                if (in) worst = std::max({worst, std::hypot(in->x - ex, in->y - ey), std::fabs((double)in->radius - 8)});
            }
    for (double deg : {3.0, 8.0, 45.0, 150.0}) {                  // daire-daire: merkezler doğrusu boyunca
        ShapeBox box;
        const double c = std::cos(deg * M_PI / 180), s = std::sin(deg * M_PI / 180);
        Ring* p = box.create_ring(5, 7, 20, 1, 64, .7f, .7f, .7f);
        Ring* q = box.create_ring(5 + 55 * c, 7 + 55 * s, 15, 1, 64, .7f, .7f, .7f);
        all = box.addTangent(p, q) && all;
        worst = std::max({worst, std::hypot(q->x - (5 + 35 * c), q->y - (7 + 35 * s)), std::fabs((double)q->radius - 15),
                          std::hypot(p->x - 5, p->y - 7), std::fabs((double)p->radius - 20)});
    }
    printf("  en büyük sapma %.1e\n", worst);
    check(all, "Teğet: hepsi kabul");
    check(worst < 1e-6, "Teğet: daire en kısa yoldan gelir, boyu ve referans değişmez");
}

// İki ayrı çizgi arasına daire: ikinci teğet, birinci çizgiyi sürüklememeli.
static void test_second_tangent_does_not_drag_the_first_line() {
    printf("test_second_tangent_does_not_drag_the_first_line\n");
    ShapeBox box;
    Line* lo = box.create_line(-100, -50, 100, -50, 1, .7f, .7f, .7f);
    Line* up = box.create_line(-100, 50, 100, 50, 1, .7f, .7f, .7f);
    Ring* r = box.create_ring(0, -20, 20, 1, 64, .7f, .7f, .7f);
    check(box.addTangent(lo, r) && box.addTangent(up, r), "İki teğet de kabul");
    check(std::fabs(lo->y1 + 50) < 1e-6 && std::fabs(lo->y2 + 50) < 1e-6 && std::fabs(up->y1 - 50) < 1e-6, "Çizgiler yerinde");
    check(std::fabs((double)r->radius - 50) < 1e-6 && std::fabs(r->y) < 1e-6, "Daire araya oturur");
}


// İKİNCİ daire de AYNI çizgiye teğet yapılınca (kullanıcı bildirimi, 2026-09-02,
// kaçak düzeltmesinden sonra): daire uzağa fırlamıyor ama birincinin TAM ÜSTÜNE
// oturuyordu — ikisi de (24.034, 0), merkez arası 0.000. Cihaz kaydından okundu.
//
// Neden kaçınılmazdı: eş yarıçap + iki merkez de X ekseninde + aynı çizginin aynı
// tarafına teğet → |d(cx)| = r denkleminin her tarafta TEK kökü var, yani ÇİZGİ
// donmuşken iki daire aynı noktaya gitmek ZORUNDA. Bkz. kTangentCollapseRatio.
static void test_second_circle_tangent_to_same_line_does_not_land_on_the_first() {
    printf("test_second_circle_tangent_to_same_line_does_not_land_on_the_first\n");
    ShapeBox box;
    // Kullanıcının sahnesi (autosave.json koordinatları). c1 çizgiye ZATEN teğet.
    Ring* c0 = box.create_ring(-30.0f,   0.0f, 18.0f, 1.0f, 64, 0.7f, 0.7f, 0.7f);
    Ring* c1 = box.create_ring(24.0339f, 0.0f, 18.0f, 1.0f, 64, 0.7f, 0.7f, 0.7f);
    Line* l  = box.create_line(-102.285f, 6.6231f, 90.291f, 24.0799f, 1.0f, 0.7f, 0.7f, 0.7f);
    box.create_line(-99.355f, -32.125f, 83.848f, -42.872f, 1.0f, 0.7f, 0.7f, 0.7f);

    check(box.addCoincidentToAxis(CMC_AXIS_X, c0, CENTER_POINT_RING), "c0 merkezi X eksenine");
    box.consumeConstraintWarning();
    check(box.addCoincidentToAxis(CMC_AXIS_X, c1, CENTER_POINT_RING), "c1 merkezi X eksenine");
    box.consumeConstraintWarning();
    check(box.addRadius(c1, 18.0f), "c1'e yarıçap ölçüsü");
    box.consumeConstraintWarning();
    check(box.addEqualRadius(c1, c0), "Eş yarıçap");
    box.consumeConstraintWarning();
    check(box.addTangent(c1, l), "1. teğetlik (bu zaten çalışıyordu)");
    box.consumeConstraintWarning();

    const double dist0 = std::hypot(c1->getCenterX() - c0->getCenterX(),
                                    c1->getCenterY() - c0->getCenterY());
    check(box.addTangent(c0, l), "2. teğetlik KABUL edilmeli");
    const double dist1 = std::hypot(c1->getCenterX() - c0->getCenterX(),
                                    c1->getCenterY() - c0->getCenterY());
    if (dist1 < dist0 * 0.5)
        printf("  [ÖLÇÜM] merkez arası %.3f -> %.3f\n", dist0, dist1);
    check(dist1 > dist0 * 0.5, "Daireler ÜST ÜSTE BİNMEMELİ (hata: 54.03 -> 0.000)");
    // İkisi de gerçekten teğet olmalı — koruma teğetliği kurtarmakla kalmayıp
    // matematiği de sağlamalı.
    check(approx(perpDist(c0->getCenterX(), c0->getCenterY(), l), 18.0, 0.05),
          "c0 teğet olmalı");
    check(approx(perpDist(c1->getCenterX(), c1->getCenterY(), l), 18.0, 0.05),
          "c1 teğet olmalı");
    check(approx(c0->radius, 18.0, 0.05) && approx(c1->radius, 18.0, 0.05),
          "Yarıçap ölçüsü + eş yarıçap korunmalı");
    check(approx(c0->getCenterY(), 0.0, 0.05) && approx(c1->getCenterY(), 0.0, 0.05),
          "İki merkez de X ekseninde kalmalı");
    // Çözüm ÇİZGİYİ yataya çeviriyor — iki merkez de eksende ve eşit yarıçaplıysa
    // ayrık kalmalarının TEK yolu bu.
    check(approx(l->y1, l->y2, 0.05), "Çizgi yataya dönmeli");
}

// Aynı sahnede İKİ teğetlik: çizginin sonsuz doğru olarak 2 serbestliği var, iki
// teğetlik onu TAM belirler. Kullanıcının kurmaya çalıştığı ortak teğet budur.
// ─────────────────────────────────────────────────────────────────────────────
// TEĞET KÖŞEDE İKİ NOKTA KALIYORDU (2026-09-04, kullanıcı bildirimi:
// *"teğet noktalarında bir nokta görmeyi beklerken iki adet nokta var"*)
//
// Kullanıcının `sample_3` dosyası cihazdan çekildi: dış profilin 8 köşesinden 4'ü
// ÇAKIŞIK (tek nokta), 4'ü ise 0.18–0.26 birim ayrık duruyordu. Ayrık köşelerde
// çakışıklık YOK, yerine yalnızca GC_POINT_ON_SHAPE var — o da iki ucu AYNI yapmaz,
// her birini ayrı ayrı karşı eğrinin üzerinde tutar. "Yeniden Hesapla" da kapatamıyor.
//
// Kök neden: Kırp, kesim ucunu aynı konumdaki mevcut uca MUTLAK `kTrimJoinEps`
// (0.1 birim) içinde bakarak kaynaklıyor. Teğet bir köşede iki uç teğetlik hatasının
// KARE KÖKÜ hızıyla ayrılır (`2*sqrt(2*r*eps)`; r=20, eps=7e-4 → 0.34 birim), yani
// o eşik yetmiyor. Bkz. Geometry::tangentCornerTolerance.
// ─────────────────────────────────────────────────────────────────────────────

// Kullanıcının dosyasındaki KAYNAKSIZ köşenin birebir kurulumu: teğet bir çizgi,
// ucu yayın ÜZERİNDE (point_on_shape), ama yayın ucu 0.20 birim ötede.
static ShapeBox* buildUnweldedTangentCorner(Line*& outLine, Arc*& outArc) {
    ShapeBox* box = new ShapeBox();
    // (53.000, 18.330) noktasında r=20 / merkez (45,0) çemberine teğet olan çizgi.
    Line* l = box->create_line(15.2f, 34.82758f, 53.0f, 18.33030f, 1.0f, 0.7f, 0.7f, 0.7f);
    // Yayın ucu köşeden 0.202 birim KAYIK (çember üzerinde, 0.01 rad ötede).
    Arc* a = box->create_arc(45.0f, 0.0f, 53.0f, -18.33030f, 52.8145f, 18.4101f,
                             1.0f, 0.7f, 0.7f, 0.7f);
    box->addCoincidentToAxis(CMC_AXIS_X, a, CENTER_POINT_ARC);
    box->consumeConstraintWarning();
    box->addRadius(a, 20.0f);
    box->consumeConstraintWarning();
    box->addTangent(a, l);
    box->consumeConstraintWarning();
    box->addPointOnShape(l, END_POINT, a, /*solveNow=*/false);
    outLine = l; outArc = a;
    return box;
}

static double cornerGap(ShapeBox* box, Line* l, Arc* a) {
    double lx, ly, ax, ay;
    box->getGripPosition(l, END_POINT, lx, ly);
    box->getGripPosition(a, END_POINT, ax, ay);
    return std::hypot(lx - ax, ly - ay);
}

static void test_unwelded_tangent_corner_is_welded_into_one_point() {
    printf("test_unwelded_tangent_corner_is_welded_into_one_point\n");
    Line* l; Arc* a;
    ShapeBox* box = buildUnweldedTangentCorner(l, a);

    const double before = cornerGap(box, l, a);
    check(before > 0.15, "ÖN KOŞUL: köşe gerçekten ayrık kurulmuş olmalı");
    check(box->findGroupFor(l, END_POINT) < 0, "ÖN KOŞUL: çakışıklık YOK");

    const int welded = CoincidentConstraint::weldTangentCorners(box);
    if (welded == 0) printf("  [ÖLÇÜM] hiç kaynak yapılmadı, köşe ayrığı %.4f\n", before);
    check(welded == 1, "Teğet köşe KAYNAKLANMALI");
    const int gi = box->findGroupFor(l, END_POINT);
    check(gi >= 0 && gi == box->findGroupFor(a, END_POINT),
          "İki uç AYNI çakışıklık grubunda olmalı");

    const double residual = box->recalculateAll();
    const double after = cornerGap(box, l, a);
    if (after > 1e-3) printf("  [ÖLÇÜM] köşe ayrığı %.4f -> %.4f (artık %.2e)\n", before, after, residual);
    check(after < 1e-3, "Köşe TEK NOKTA olmalı (hata: 0.20 birim ayrık kalıyordu)");
    // Ölçüler ve teğetlik korunmalı — kaynak köşeyi kapatır, şekli bozmaz.
    check(approx(a->getRadius(), 20.0, 1e-3), "Yarıçap ölçüsü korunmalı");
    check(approx(a->getCenterY(), 0.0, 1e-3), "Yayın merkezi X ekseninde kalmalı");
    check(approx(perpDist(a->getCenterX(), a->getCenterY(), l), 20.0, 1e-3),
          "Teğetlik korunmalı");
    delete box;
}

// Onarım YÜKLEME yolunda da çalışmalı: kullanıcının kayıtlı dosyası dosyada bozuk,
// açılınca düzelmeli (JsonSerializer::load — dropRedundantPointOnShape ile aynı yer).
static void test_unwelded_tangent_corner_is_repaired_on_load() {
    printf("test_unwelded_tangent_corner_is_repaired_on_load\n");
    Line* l; Arc* a;
    ShapeBox* box = buildUnweldedTangentCorner(l, a);
    const std::string data = box->save();
    delete box;

    ShapeBox loaded;
    check(loaded.load(data), "Bozuk dosya yüklenebilmeli");
    Line* l2 = nullptr; Arc* a2 = nullptr;
    for (auto* s : loaded.shapes) {
        if (auto* ll = dynamic_cast<Line*>(s)) l2 = ll;
        if (auto* aa = dynamic_cast<Arc*>(s))  a2 = aa;
    }
    check(l2 && a2, "Çizgi ve yay yüklenmiş olmalı");
    const int gi = loaded.findGroupFor(l2, END_POINT);
    check(gi >= 0 && gi == loaded.findGroupFor(a2, END_POINT),
          "YÜKLEME köşeyi kaynaklamış olmalı");
    loaded.recalculateAll();
    check(cornerGap(&loaded, l2, a2) < 1e-3, "Açılışta köşe tek noktaya oturmalı");
}

static void test_two_tangents_pin_the_line_to_the_body() {
    printf("test_two_tangents_pin_the_line_to_the_body\n");
    Ring *big, *leftBig, *rightBig; Line* l;
    ShapeBox* box = buildSample3(big, leftBig, rightBig, l);

    check(box->addTangent(leftBig, l), "1. teğetlik (sol büyük daire) kabul edilmeli");
    box->consumeConstraintWarning();
    check(box->addTangent(rightBig, l), "2. teğetlik (sağ büyük daire) kabul edilmeli");
    box->consumeConstraintWarning();

    check(approx(perpDist(leftBig->getCenterX(), leftBig->getCenterY(), l), 20.0, 1e-3),
          "Sol daire teğet kalmalı");
    check(approx(perpDist(rightBig->getCenterX(), rightBig->getCenterY(), l), 20.0, 1e-3),
          "Sağ daire teğet olmalı");
    check(approx(leftBig->getCenterX(), -45.0, 1e-3) && approx(rightBig->getCenterX(), 45.0, 1e-3),
          "İki merkez de ölçülü yerinde kalmalı");
    // Eşit yarıçaplı, X ekseninde duran iki daireye ortak teğet: çizgi YATAY olmalı.
    check(approx(l->y1, l->y2, 1e-3), "Ortak teğet YATAY olmalı");
    check(approx(std::fabs(l->y1), 20.0, 1e-3), "Ortak teğet y = ±20'de durmalı");

    const double residual = box->recalculateAll();
    if (residual > 1e-6) printf("  [ÖLÇÜM] recalculateAll artığı: %.3e\n", residual);
    check(residual < 1e-6, "Sahne çelişkisiz oturmalı (CNC: binde bir yetmez, tam istiyoruz)");
    delete box;
}

// rootSide (çizgi–yay eklem kök hafızası) her işlemin SONUNDA kaydedilir (2026-11-27). Eskiden yalnız recalculateAll'da:
// yeni sivri eklem ilk riskli ölçü düzenlemesine kadar korumasızdı, dosya yeniden açılınca korumalıydı.
static void test_line_arc_joint_side_recorded_in_session() {
    printf("test_line_arc_joint_side_recorded_in_session\n");
    ShapeBox box;
    // R10 yay (merkez orijin) 30°…150°; dikey çizgi x = 4, alt ucu çember üzerinde (YAKIN kesişim, öbür ucu dışarıda)
    const double yj = std::sqrt(100.0 - 16.0);
    Line* l = box.create_line(4, yj, 4, 30, 2.0f, 1, 1, 1);
    box.pushState();
    // Yay (4, yj)'den 150°'ye: başlangıcı çizginin alt ucunda (sivri köşe, teğet değil)
    Arc* a2 = box.create_arc(0, 0, 4, yj, 10 * std::cos(5 * M_PI / 6), 10 * std::sin(5 * M_PI / 6), 2.0f, 1, 1, 1);
    check(box.addCoincident(l, START_POINT, a2, START_POINT), "rootSide: çizgi–yay eklemi kuruldu");
    int gi = -1;
    for (int i = 0; i < (int)box.coincidentGroups.size(); ++i)
        for (auto& m : box.coincidentGroups[i].members) if (m.first == l && m.second == START_POINT) gi = i;
    check(gi >= 0, "rootSide: eklem grubu bulundu");
    if (gi < 0) return;
    const int live = box.coincidentGroups[gi].rootSide;
    check(live == +1, "rootSide: eklem kurulur kurulmaz taraf kaydedildi (yakın = +1), yeniden hesaplama/yükleme beklenmedi (" + std::to_string(live) + ")");
    ShapeBox b2; b2.load(box.save(), true);
    int loaded = 0;
    for (auto& g : b2.coincidentGroups) if (g.rootSide) loaded = g.rootSide;
    check(loaded == live, "rootSide: oturumdaki kayıt dosyadan açılınca aynı");
}

void register_constraints() {
    RUN(test_line_arc_joint_side_recorded_in_session);
    RUN(test_horizontal_vertical);
    RUN(test_concentric);
    RUN(test_coincident_preserves_existing_pin_regardless_of_tap_order);
    RUN(test_two_different_fixed_points_coincident_rejected);
    RUN(test_fixed_point_on_tangent_circle_center_still_tangent);
    RUN(test_concentric_chain_of_three_circles_converges);
    RUN(test_fixed_point);
    RUN(test_tangent_single_line);
    RUN(test_tangent_circle_circle);
    RUN(test_two_circles_between_two_lines_then_parallel);
    RUN(test_tangent_then_coincident_to_axis);
    RUN(test_diamond_dependency);
    RUN(test_conflicting_axis_pins_rejected);
    RUN(test_has_axis_pinned_grip);
    RUN(test_grip_pin_category);
    RUN(test_axis_pin_category_distinct_from_origin);
    RUN(test_axis_pin_slides_freely_without_other_constraint);
    RUN(test_coincident_to_axis_conflict_rejected_and_rolled_back);
    RUN(test_coincident_pair_conflict_rejected_and_rolled_back);
    RUN(test_coincident_still_accepted_when_satisfiable);
    RUN(test_coincident_both_ends_to_origin_rejected);
    RUN(test_tangent_line_circle_yields_single_touch_point);
    RUN(test_tangent_circle_circle_yields_single_touch_point);
    RUN(test_parallel_does_not_collapse_tangent_line);
    RUN(test_origin_pin_works_far_from_origin_without_stretching);
    RUN(test_fixed_point_to_far_target_translates_rigidly);
    RUN(test_dragging_point_on_shape_grip_slides_cleanly);
    RUN(test_point_on_shape_moves_only_the_attached_end);
    RUN(test_near_tangent_line_arc_joint_warns_when_unsolvable);
    RUN(test_fixed_point_edit_from_other_group_member);
    RUN(test_drag_with_truly_conflicting_constraints_still_warns);
    RUN(test_coincident_tool_merges_arc_grips);
    RUN(test_axis_pinned_line_body_drag_slides_along_axis);
    RUN(test_origin_pinned_shapes_body_drag_no_creep);
    RUN(test_remove_geometric_constraint);
    RUN(test_remove_constraint_keeps_others);
    RUN(test_remove_pair_constraint_frees_both);
    RUN(test_remove_coincident_group);
    RUN(test_remove_axis_pinned_coincident_group);
    RUN(test_remove_constraint_invalid_index);
    RUN(test_remove_constraint_undo_restores);
    RUN(test_point_on_shape_slides_along_line);
    RUN(test_save_load_roundtrip_point_on_shape);
    RUN(test_point_on_shape_manual_circle_center_on_line);
    RUN(test_point_on_shape_manual_holds_after_drag);
    RUN(test_point_on_shape_manual_slides);
    RUN(test_point_on_shape_no_duplicate);
    RUN(test_point_on_shape_rejects_invalid);
    RUN(test_point_on_shape_conflict_rolls_back);
    RUN(test_direct_tangent_pair_survives_copy_tool_on_one_member);
    RUN(test_body_drag_does_not_break_origin_pin);
    RUN(test_body_drag_does_not_break_fixed_point);
    RUN(test_body_drag_does_not_break_axis_pin);
    RUN(test_constraint_list_can_delete_a_coincident_group);
    RUN(test_circles_sharing_only_one_tangent_are_not_coupled);
    RUN(test_second_origin_pin_in_same_component_is_rejected);
    RUN(test_independent_points_may_both_pin_to_origin);
    RUN(test_many_points_can_pin_to_the_same_axis);
    RUN(test_coincident_pair_can_still_pin_to_origin);
    RUN(test_coincidence_removes_redundant_point_on_shape);
    RUN(test_load_repairs_redundant_point_on_shape);
    RUN(test_ordinary_tangent_still_moves_the_circle_not_the_line);
    RUN(test_rotating_a_parallel_line_does_not_shrink_the_other);
    RUN(test_tangent_takes_the_shortest_path);
    RUN(test_second_tangent_does_not_drag_the_first_line);
    RUN(test_second_circle_tangent_to_same_line_does_not_land_on_the_first);
    RUN(test_two_tangents_pin_the_line_to_the_body);
    RUN(test_unwelded_tangent_corner_is_welded_into_one_point);
    RUN(test_unwelded_tangent_corner_is_repaired_on_load);
}
