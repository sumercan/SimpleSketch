// test_misc.cpp — konu dosyası (tools/split_tests.py ile main.cpp'den çıkarıldı, 2026-11-19; testler AYNEN).
// Yeni test: işlevi buraya ekle + register_misc() içine RUN(test_adi); yaz.
#include "test_common.h"


// Yeni kısıtlama tiplerinden herhangi biriyle kurulu bir ŞEKİL SİLİNİRSE: kısıtlama
// SESSİZCE temizlenmeli (removeConstraintsFor jenerik olduğundan özel bir dal
// gerekmez, ama BU üç tip için de doğrulanmalı — dangling pointer/çökme YOK).
static void test_deleting_shape_cleans_up_new_constraint_types() {
    printf("test_deleting_shape_cleans_up_new_constraint_types\n");
    ShapeBox box;
    auto* r1 = box.create_ring(0, 0, 10, 2.0f, 32, 1, 1, 1);
    auto* r2 = box.create_ring(50, 0, 10, 2.0f, 32, 1, 1, 1);
    auto* r3 = box.create_ring(100, 0, 20, 2.0f, 32, 1, 1, 1);
    auto* pt = box.create_point(0, 80, 1, 1, 1, 3.0f);
    check(box.addEqualRadius(r1, r2), "Eş yarıçap kurulmalı");
    check(box.addConcentric(r2, r3), "Eş merkezli kurulmalı");
    check(box.addFixedPoint(pt, BODY_POINT, 0.0f, 80.0f), "Sabit nokta kurulmalı");
    check(box.geometricConstraints.size() == 3, "Üç kısıtlama da kurulmuş olmalı");

    r2->body->isSelected = true;
    box.deleteSelected();
    check(box.geometricConstraints.size() == 1,
          "r2 silinince HEM eş-yarıçap HEM eş-merkezli kısıtları düşmeli (sabit nokta kalmalı)");
    check(box.hasGeometricConstraint(pt, GC_FIXED_POINT), "Sabit nokta kısıtı ETKİLENMEMELİ");

    pt->body->isSelected = true;
    box.deleteSelected();
    check(box.geometricConstraints.empty(), "pt silinince sabit nokta kısıtı da düşmeli");
}

// JSON kaydet/yükle turu: tüm kısıtlama tipleri bir arada, görsel sonuç aynı kalmalı.
static void test_save_load_roundtrip() {
    printf("test_save_load_roundtrip\n");
    ShapeBox box;
    auto* l1 = box.create_line(-300, -60, 300, -40, 2.0f, 1, 1, 1);
    auto* l2 = box.create_line(-300,  60, 300,  80, 2.0f, 1, 1, 1);
    auto* c1 = box.create_ring(-50, 0, 20, 2.0f, 32, 1, 1, 1);
    box.addTangent(l1, c1);
    box.addTangent(l2, c1);
    box.addParallel(l1, l2);
    box.addHorizontal(l1);
    box.addCoincidentToAxis(CMC_ORIGIN, l1, START_POINT);
    auto* c2 = box.create_ring(150, 0, 5, 2.0f, 32, 1, 1, 1);
    box.addEqualRadius(c1, c2); // GC_EQUAL_RADIUS'un da round-trip'te korunduğunu doğrular

    std::string json1 = box.save();
    float c1x = c1->x, c1y = c1->y, c1r = c1->radius;
    float c2r = c2->radius;
    float l1x1 = l1->x1, l1y1 = l1->y1, l1x2 = l1->x2, l1y2 = l1->y2;

    ShapeBox box2;
    check(box2.load(json1), "load() başarılı dönmeli");
    check(box2.shapes.size() == box.shapes.size(), "Yüklenen şekil sayısı aynı");
    check(box2.geometricConstraints.size() == box.geometricConstraints.size(), "geometricConstraints sayısı aynı");
    check(box2.coincidentGroups.size() == box.coincidentGroups.size(), "coincidentGroups sayısı aynı");

    // Yüklenen şekillerin geometrisi orijinalle eşleşmeli (indeks sırası korunur)
    auto* l1b = dynamic_cast<Line*>(box2.shapes[0]);
    auto* c1b = dynamic_cast<Ring*>(box2.shapes[2]);
    check(l1b != nullptr && c1b != nullptr, "Yüklenen tipler doğru (Line/Ring)");
    if (l1b) check(approx(l1b->x1, l1x1) && approx(l1b->y1, l1y1) &&
                   approx(l1b->x2, l1x2) && approx(l1b->y2, l1y2), "l1 geometrisi round-trip'te korunmalı");
    if (c1b) check(approx(c1b->x, c1x) && approx(c1b->y, c1y) && approx(c1b->radius, c1r),
                   "c1 geometrisi round-trip'te korunmalı");
    auto* c2b = dynamic_cast<Ring*>(box2.shapes[3]);
    check(c2b != nullptr && approx(c2b->radius, c2r), "c2 (EqualRadius) geometrisi round-trip'te korunmalı");

    std::string json2 = box2.save();
    check(json1 == json2, "save(load(save())) == save() (tam idempotent round-trip)");
}

// EMÜLATÖRDE GÖRÜLDÜ (2026-11-03): önce serbest çizgi, sonra Yatay kısıtlı çizgi seçilip
// Paralel denince "çelişiyor" reddi geliyordu; ters sırada kabul ediliyordu.
static void test_pair_constraints_independent_of_pick_order() {
    printf("test_pair_constraints_independent_of_pick_order\n");
    for (int order = 0; order < 2; ++order) {
        ShapeBox box;
        auto* h = box.create_line(-64.5f, 125.5f, 46.6f, 107.2f, 2, 1, 1, 1);
        auto* f = box.create_line(-62.96f, 42.2f, 40.7f, 5.19f, 2, 1, 1, 1);
        box.addHorizontal(h);
        const float hy = h->y1;
        bool ok = order == 0 ? box.addParallel(f, h) : box.addParallel(h, f);
        check(ok, "Paralel: serbest çizgi yatay çizgiye paralel yapılabilmeli (iki sırada da)");
        check(approx(f->y1, f->y2, 1e-3), "Paralel: serbest çizgi yataya dönmeli");
        check(approx(h->y1, hy, 1e-3) && approx(h->y2, hy, 1e-3),
              "Paralel: yatay çizgi yerinde kalmalı");
    }
    for (int order = 0; order < 2; ++order) {   // Eş uzunluk: uzunluğu ölçülü çizgi
        ShapeBox box;
        auto* m = box.create_line(0, 0, 50, 0, 2, 1, 1, 1);
        auto* f = box.create_line(0, 30, 80, 30, 2, 1, 1, 1);
        box.addLength(m, 50.0f);
        bool ok = order == 0 ? box.addEqualLength(f, m) : box.addEqualLength(m, f);
        check(ok, "Eş uzunluk: ölçülü çizgiye eşitlenebilmeli (iki sırada da)");
        check(approx(std::hypot(f->x2 - f->x1, f->y2 - f->y1), 50.0, 1e-2),
              "Eş uzunluk: serbest çizgi 50 olmalı");
    }
    for (int order = 0; order < 2; ++order) {   // Eş yarıçap: yarıçapı ölçülü daire
        ShapeBox box;
        auto* m = box.create_ring(0, 0, 20, 2, 64, 1, 1, 1);
        auto* f = box.create_ring(80, 0, 35, 2, 64, 1, 1, 1);
        box.addRadius(m, 20.0f);
        bool ok = order == 0 ? box.addEqualRadius(f, m) : box.addEqualRadius(m, f);
        check(ok, "Eş yarıçap: ölçülü daireye eşitlenebilmeli (iki sırada da)");
        check(approx(f->radius, 20.0, 1e-2), "Eş yarıçap: serbest daire 20 olmalı");
    }
}

// KULLANICI BİLDİRİMİ (2026-08-29): "Köşe noktasından sürükleyince nokta AYRI bir
// şekilde sürükleniyor ama gövdeden tutup sürükleyince sorun yok." (Kullanıcı ayrıca
// netleştirdi: parmağın altında sadece NOKTA gidiyor, iki çizgi de yerinde kalıyor.)
//
// KÖK NEDEN: eğik çizginin ucu PointOnShape ile yatay çizgiye bağlandığında o uç ile
// yatay çizgi GERÇEKTEN kesişir; `IntersectionManager::addIntersection` oraya bir Point
// ŞEKLİ yaratıyordu. Bu Point `box->shapes`in SONUNA ekleniyor ve
// `ShapeRepository::findShapeAt` listeyi TERS taradığı için çizginin END_POINT grip'ini
// GÖLGELİYORDU: kullanıcı eklemi tuttuğunu sanıyor, aslında hiçbir kısıtlaması olmayan
// serbest bir Point'i sürüklüyor — nokta tek başına gidiyor, çizgiler duruyor. Gövdede
// rakip bir nokta olmadığı için gövde sürüklemesi sorunsuzdu.
//
// Koruma ZATEN vardı ama yalnızca coincidentGroups üyelerini tanıyordu; PointOnShape
// ekleminde çakışıklık grubu YOKTUR. Artık kısıtlama tipinden BAĞIMSIZ: kesişim, kesişen
// şekillerin KENDİ grip'lerinden birinin üzerine düşüyorsa Point yaratılmıyor.
static void test_no_phantom_point_shadows_a_joint_grip() {
    printf("test_no_phantom_point_shadows_a_joint_grip\n");
    for (int withAngle = 0; withAngle <= 1; withAngle++)
     for (int attachEnd = 0; attachEnd <= 1; attachEnd++) {
        ShapeBox box;
        auto* h = box.create_line(0, 0, 300, 3, 2.0f, 1, 1, 1);
        box.addHorizontal(h);
        box.consumeConstraintWarning();
        auto* a = attachEnd ? box.create_line(102.5f, 84.0f, 150.0f, 2.0f, 2.0f, 1, 1, 1)
                            : box.create_line(150.0f, 2.0f, 102.5f, 84.0f, 2.0f, 1, 1, 1);
        ShapeType g = attachEnd ? END_POINT : START_POINT;
        check(box.addPointOnShape(a, g, h), "Bağlanabilmeli");
        if (withAngle) check(box.addAngle(h, a, CMC_GRIP, 60.0f), "60° verilebilmeli");
        box.consumeConstraintWarning();

        // Kullanıcı bu İKİ şekli Kesişim aracıyla seçmiş gibi: koruma tam olarak
        // burada sınanıyor — eklemin üzerine ayrı bir Point yaratılmamalı.
        box.addIntersection(a, h);

        int pointShapes = 0;
        for (auto* s : box.shapes) if (dynamic_cast<Point*>(s)) pointShapes++;
        check(pointShapes == 0,
              "Eklemin ÜZERİNE ayrı bir Point ŞEKLİ yaratılmamalı (grip'i gölgeliyordu)");

        // Asıl kullanıcı belirtisi: eklemi tıklayınca ÇİZGİNİN GRIP'i seçilmeli.
        double jx, jy;
        check(box.getGripPosition(a, g, jx, jy), "Eklem konumu okunabilmeli");
        SelectionResult r = box.findShapeAt(jx, jy, 8.0f);
        check(r.part == g && r.bShape && r.bShape->parent == a,
              "Eklemde ÇİZGİNİN grip'i seçilmeli, serbest bir Point DEĞİL");
     }
}

// isPointOnArc'ın doğrudan testi: yayın HER İKİ ucundan geçen bir çizgi İKİ
// kesişim de vermeli (eskiden başlangıç ucundaki bulunamıyordu).
static void test_line_through_arc_endpoints_finds_both() {
    printf("test_line_through_arc_endpoints_finds_both\n");
    // Yuvarlama hatası yöne/açıya göre bazen doğru tarafa düştüğü için TEK bir açı
    // yeterli bir koruma değil — geniş bir tarama yapılıyor.
    int missed = 0;
    for (int i = 0; i < 360; i += 7) {
      for (float sweepRad : {0.7f, 2.0f, 4.5f}) {
        ShapeBox box;
        const float cx = 0, cy = 0, r = 50;
        const float s0 = (float)i * (float)M_PI / 180.0f;
        const float s1 = s0 + sweepRad;
        auto* arc = box.create_arc(cx, cy,
                                   cx + r*std::cos(s0), cy + r*std::sin(s0),
                                   cx + r*std::cos(s1), cy + r*std::sin(s1), 2.0f, 1,1,1);
        // Yayın iki ucundan geçen, iki yana da taşan çizgi
        float ax = cx + r*std::cos(s0), ay = cy + r*std::sin(s0);
        float bx = cx + r*std::cos(s1), by = cy + r*std::sin(s1);
        float dx = bx - ax, dy = by - ay;
        auto* line = box.create_line(ax - dx*0.5f, ay - dy*0.5f, bx + dx*0.5f, by + dy*0.5f, 2.0f, 1,1,1);

        auto pts = Geometry::intersect(line->getIntersectionData(), arc->getIntersectionData());
        if (pts.size() != 2) missed++;
      }
    }
    check(missed == 0,
          "Yayın iki ucundan geçen çizgi HER açıda İKİ kesişim vermeli (start ucu da bulunmalı)");
}

// ── Açılışta bir kez Yeniden Hesapla (2026-09-03 kullanıcı isteği) ──────────
// *"daha önceden çizilmiş bir şekli açtığımda 'yeniden hesapla' başlangıçta bir kez
// çağrılsın."* Gerekçe CNC: kayıttaki geometri ile kısıtlamalar arasında birikmiş
// küçük sapmalar dosya açılır açılmaz oturmalı, kullanıcı bunu her seferinde elle
// yapmamalı. `ShapeBox::load(data, recalculate)` — varsayılan false, uygulamanın
// açılış yolu (native-lib onDrawFrame) true geçiyor.
static void test_load_can_resolve_constraints_once_on_open() {
    printf("test_load_can_resolve_constraints_once_on_open\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    box.addCoincidentToAxis(CMC_ORIGIN, l, START_POINT);
    box.addHorizontal(l);
    check(box.addLength(l, 100.0f), "addLength başarılı dönmeli");
    box.pushState();

    // Kayıttaki GEOMETRİYİ kısıtlamalardan saptır (kısıtlamalar dosyada ayrı
    // saklandığı için uzunluk ölçüsü hâlâ 100 der, gövde ise 95'tir). Böyle bir
    // dosya gerçek hayatta eski bir sürümden ya da yarım kalmış bir çözümden gelir.
    json root = json::parse(box.save());
    root["shapes"][0]["x2"] = 95.0f;
    std::string drifted = root.dump();

    ShapeBox raw;
    check(raw.load(drifted), "Ham yükleme başarılı olmalı");
    auto* rawLine = dynamic_cast<Line*>(raw.shapes[0]);
    check(rawLine && approx(rawLine->x2, 95.0, 1e-3),
          "VARSAYILAN yükleme kaydedilen HAM geometriyi korumalı "
          "(autosave.json ile yapılan hata repro'ları buna dayanıyor)");

    ShapeBox opened;
    check(opened.load(drifted, /*recalculate=*/true), "Yeniden hesaplayan yükleme başarılı olmalı");
    auto* fixedLine = dynamic_cast<Line*>(opened.shapes[0]);
    check(fixedLine != nullptr, "Çizgi yüklenmeli");
    double len = std::hypot(fixedLine->x2 - fixedLine->x1, fixedLine->y2 - fixedLine->y1);
    check(approx(len, 100.0, 1e-2),
          "Açılışta yeniden hesaplama uzunluk ölçüsünü (100) oturtmalı");
    check(fixedLine->isFullyConstrained,
          "Yeniden hesaplama sonrası tam-kısıtlılık bayrağı da güncel olmalı");

    // Taban recalc'ten SONRA yazılıyor: "Geri Al" dosyanın oturmamış haline DÖNMEMELİ.
    opened.undo();
    auto* afterUndo = dynamic_cast<Line*>(opened.shapes[0]);
    double lenAfterUndo = std::hypot(afterUndo->x2 - afterUndo->x1, afterUndo->y2 - afterUndo->y1);
    check(approx(lenAfterUndo, 100.0, 1e-2),
          "Geri Al, açılışta oturtulmuş halin gerisine gitmemeli (taban recalc sonrası)");
}
static std::vector<std::string> clFields(const std::string& line) {
    std::vector<std::string> out;
    std::string cur;
    for (char c : line) {
        if (c == '|') { out.push_back(cur); cur.clear(); }
        else cur += c;
    }
    out.push_back(cur);
    return out;
}

// Kurulum: her kısıtlama ve her çakışıklık grubu BİRER satır üretmeli, doğru
// kind/index ile; etiket tipi ve şekilleri okunur biçimde içermeli.
static void test_constraint_list_describes_every_constraint() {
    printf("test_constraint_list_describes_every_constraint\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(100, 0, 100, 80, 2.0f, 1, 1, 1);
    box.addHorizontal(h);                                box.consumeConstraintWarning();
    box.addVertical(v);                                  box.consumeConstraintWarning();
    box.addCoincident(h, END_POINT, v, START_POINT);     box.consumeConstraintWarning();
    box.addLength(h, 60.0f);                             box.consumeConstraintWarning();

    auto lines = clSplitLines(box.constraintListText());
    check(lines.size() == 4, "3 geometrik + 1 çakışıklık = 4 satır");
    if (lines.size() != 4) return;

    // İlk üç satır geometrik (vektör sırası), sonuncusu çakışıklık.
    for (int i = 0; i < 3; i++) {
        auto f = clFields(lines[i]);
        check(f.size() == 5, "Satır TAM 5 alan içermeli");
        if (f.size() != 5) return;
        check(f[0] == "G", "İlk üç satır geometrik olmalı");
        check(f[1] == std::to_string(i), "İndeks vektör sırasını izlemeli");
        check(f[4] == "0", "Başta hiçbir satır gizli olmamalı");
    }
    auto fc = clFields(lines[3]);
    check(fc.size() == 5 && fc[0] == "C" && fc[1] == "0", "Son satır çakışıklık grubu olmalı");

    check(clContains(lines[0], "Yatay") && clContains(lines[0], "Çizgi 1"),
          "Etiket tipi ve şekli içermeli");
    check(clContains(lines[1], "Dikey") && clContains(lines[1], "Çizgi 2"), "Dikey satırı");
    check(clContains(lines[2], "Uzunluk") && clContains(lines[2], "60"),
          "Ölçü satırı DEĞERİ de göstermeli");
    check(clContains(lines[3], "Çakışık") && clContains(lines[3], "bitiş") &&
          clContains(lines[3], "başlangıç"),
          "Çakışıklık satırı her iki ucu da adlandırmalı");
}

// Etiket ayırıcı karakter İÇEREMEZ — yoksa Kotlin tarafındaki ayrıştırma bozulur.
static void test_constraint_list_rows_never_break_the_format() {
    printf("test_constraint_list_rows_never_break_the_format\n");
    ShapeBox box;
    MirroredProfile s = buildMirroredSymmetricProfile(box);   // en zengin sahne: 16 kısıt
    if (!s.c2) return;
    box.addDistance(s.t, START_POINT, nullptr, NONE, GC_DISTANCE_V, 40.0f, CMC_AXIS_X);
    box.consumeConstraintWarning();
    auto lines = clSplitLines(box.constraintListText());
    check((int)lines.size() ==
          (int)box.geometricConstraints.size() + (int)box.coincidentGroups.size(),
          "Satır sayısı kısıtlama + grup sayısına eşit olmalı");
    for (const auto& line : lines) {
        auto f = clFields(line);
        check(f.size() == 5, "Her satır TAM 5 alan içermeli (etikette '|' olmamalı)");
        if (f.size() != 5) continue;
        check(f[0] == "G" || f[0] == "C", "kind yalnızca G ya da C olabilir");
        check(!f[2].empty(), "Her satırın bir ikon anahtarı olmalı");
        check(!f[3].empty(), "Her satırın bir etiketi olmalı");
        check(f[4] == "0" || f[4] == "1", "hidden yalnızca 0/1");
    }
}

// Gizleme yalnızca GÖRSEL: bayrak değişir ama geometri kısıtlı kalmaya devam eder.
static void test_hiding_a_constraint_does_not_change_geometry() {
    printf("test_hiding_a_constraint_does_not_change_geometry\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 100, 5, 2.0f, 1, 1, 1);
    box.addHorizontal(l);        box.consumeConstraintWarning();
    box.addLength(l, 60.0f);     box.consumeConstraintWarning();
    box.pushState();
    std::vector<double> before = sketchSnapshot(box);

    check(box.setConstraintHidden('G', 1, true), "Uzunluk ölçüsü gizlenebilmeli");
    check(snapshotDiff(before, sketchSnapshot(box)) < 1e-9, "Gizlemek geometriyi DEĞİŞTİRMEMELİ");
    auto lines = clSplitLines(box.constraintListText());
    check(lines.size() == 2, "İki satır");
    if (lines.size() == 2) {
        check(clFields(lines[0])[4] == "0", "Yatay hâlâ görünür");
        check(clFields(lines[1])[4] == "1", "Uzunluk artık gizli");
    }
    // ...ve kısıtlama HÂLÂ ÇALIŞIYOR: çizgi ölçüsünü korumalı.
    DeviceDrag d = deviceDragBegin(box, l, END_POINT, l->x2, l->y2);
    for (int k = 1; k <= 10; k++) deviceDragFrame(d, l->x2 + 6.0f, l->y2 + 4.0f);
    check(approx(lineLen(l), 60.0, 0.3), "GİZLİ ölçü geometriyi kısıtlamaya DEVAM etmeli");
    check(approx(l->y1, l->y2, 0.1), "Gizli olmayan Yatay da çalışmaya devam etmeli");

    check(box.setConstraintHidden('G', 1, false), "Geri gösterilebilmeli");
    check(clFields(clSplitLines(box.constraintListText())[1])[4] == "0", "Yine görünür");
    check(!box.setConstraintHidden('G', 99, true), "Sınır dışı indeks reddedilmeli");
    check(!box.setConstraintHidden('X', 0, true), "Bilinmeyen kind reddedilmeli");
}

// Silme: doğru satırı siler ve SONRAKİ İNDEKSLER KAYAR — panel listeyi yeniden
// çekmek zorunda. Bu davranış burada açıkça kayda geçiyor.
static void test_constraint_list_delete_shifts_following_indices() {
    printf("test_constraint_list_delete_shifts_following_indices\n");
    ShapeBox box;
    auto* a = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* b = box.create_line(0, 40, 100, 40, 2.0f, 1, 1, 1);
    box.addHorizontal(a);        box.consumeConstraintWarning();
    box.addHorizontal(b);        box.consumeConstraintWarning();
    box.addLength(a, 60.0f);     box.consumeConstraintWarning();
    check((int)box.geometricConstraints.size() == 3, "Üç kısıtlama");

    check(box.removeConstraintFromList('G', 0), "İlk kısıtlama silinebilmeli");
    box.consumeConstraintWarning();
    check((int)box.geometricConstraints.size() == 2, "İki kısıtlama kalmalı");
    check(!box.hasGeometricConstraint(a, GC_HORIZONTAL), "Silinen A'nın yataylığı olmalı");
    check(box.hasGeometricConstraint(b, GC_HORIZONTAL), "B'nin yataylığı DURMALI");
    // Kalan satırlar YENİ indekslerle: eski 1 → yeni 0, eski 2 → yeni 1.
    auto lines = clSplitLines(box.constraintListText());
    check(lines.size() == 2, "İki satır kalmalı");
    if (lines.size() == 2) {
        check(clFields(lines[0])[1] == "0" && clContains(lines[0], "Yatay"), "Eski 1 → yeni 0");
        check(clFields(lines[1])[1] == "1" && clContains(lines[1], "Uzunluk"), "Eski 2 → yeni 1");
    }
    check(!box.removeConstraintFromList('G', 5), "Sınır dışı silme reddedilmeli");
}

// "Tümü" anahtarı hem geometrik hem çakışıklık satırlarını kapsamalı.
static void test_constraint_list_set_all_hidden() {
    printf("test_constraint_list_set_all_hidden\n");
    ShapeBox box;
    auto* a = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* b = box.create_line(100, 0, 100, 80, 2.0f, 1, 1, 1);
    box.addHorizontal(a);                            box.consumeConstraintWarning();
    box.addCoincident(a, END_POINT, b, START_POINT); box.consumeConstraintWarning();

    box.setAllConstraintsHidden(true);
    for (const auto& line : clSplitLines(box.constraintListText()))
        check(clFields(line)[4] == "1", "Tümü gizlenmeli (çakışıklık dahil)");
    box.setAllConstraintsHidden(false);
    for (const auto& line : clSplitLines(box.constraintListText()))
        check(clFields(line)[4] == "0", "Tümü geri gösterilmeli");
}

// Gizleme tercihi kaydet/yükle turundan sağ çıkmalı — kullanıcının bilinçli seçimi.
static void test_hidden_flags_survive_save_load() {
    printf("test_hidden_flags_survive_save_load\n");
    ShapeBox box;
    auto* a = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* b = box.create_line(100, 0, 100, 80, 2.0f, 1, 1, 1);
    box.addHorizontal(a);                            box.consumeConstraintWarning();
    box.addVertical(b);                              box.consumeConstraintWarning();
    box.addCoincident(a, END_POINT, b, START_POINT); box.consumeConstraintWarning();
    check(box.setConstraintHidden('G', 0, true), "Geometrik satır gizlendi");
    check(box.setConstraintHidden('C', 0, true), "Çakışıklık satırı gizlendi");

    std::string json = box.save();
    box.clear();
    box.load(json);

    auto lines = clSplitLines(box.constraintListText());
    check(lines.size() == 3, "Üç satır korunmalı");
    if (lines.size() != 3) return;
    check(clFields(lines[0])[4] == "1", "Gizli geometrik satır GİZLİ kalmalı");
    check(clFields(lines[1])[4] == "0", "Gizlenmemiş satır görünür kalmalı");
    check(clFields(lines[2])[4] == "1", "Gizli çakışıklık grubu GİZLİ kalmalı");
}

// ÖLÇÜSÜZ ama YATAY slot: dönme GEREKMEDİĞİ için koruma ARAYA GİRMEMELİ.
// Teğet EKLEMİN birinci-mertebeden denklemi (bkz. ConstraintSystem::arcTangentJoints):
// yayın ucu, teğet olduğu çizginin TEĞET NOKTASI olmalı — uçtan merkeze giden
// yarıçap çizgiye DİK. Bu satır olmadan yay dördüncü kanalını kazandığı anda
// rank açığı doğuyor ve yuvarlatılmış köşeli parçalar "tam kısıtlı" olmaktan
// çıkıyordu (ölçüldü: flanşta 44 bilinmeyene karşı rank 41).
static double jointPerpError(ShapeBox& box, Arc* a, ShapeType grip, Line* l) {
    double px, py;
    if (!box.getGripPosition((Shape*)a, grip, px, py)) return 1e9;
    const double cx = a->getCenterX(), cy = a->getCenterY();
    const double dx = l->x2 - l->x1, dy = l->y2 - l->y1;
    const double ll = std::hypot(dx, dy);
    if (ll < 1e-9) return 1e9;
    return std::fabs((px - cx) * (dx / ll) + (py - cy) * (dy / ll));
}

static void test_arc_end_stays_on_the_tangency_point() {
    printf("test_arc_end_stays_on_the_tangency_point\n");
    ShapeBox box;
    SlotRig s = buildTrimmedSlot(box, 45.0, 30, 180);
    // Kurulumda zaten teğet noktasında olmalı.
    check(jointPerpError(box, s.a1, START_POINT, s.top) < 0.05, "Kurulumda eklem teğet olmalı");
    // Hizalama yayları DÖNDÜRÜR; eklem yine de teğet noktasında KALMALI.
    box.addCoincidentToAxis(CMC_AXIS_X, s.a1, CENTER_POINT_ARC); box.consumeConstraintWarning();
    box.addCoincidentToAxis(CMC_AXIS_X, s.a2, CENTER_POINT_ARC); box.consumeConstraintWarning();
    const double e1 = jointPerpError(box, s.a1, START_POINT, s.top);
    const double e2 = jointPerpError(box, s.a1, END_POINT,   s.bot);
    const double e3 = jointPerpError(box, s.a2, END_POINT,   s.top);
    const double e4 = jointPerpError(box, s.a2, START_POINT, s.bot);
    if (std::max({e1, e2, e3, e4}) > 0.05)
        printf("  [ÖLÇÜM] eklem dikliği: %.5f %.5f %.5f %.5f\n", e1, e2, e3, e4);
    check(std::max({e1, e2, e3, e4}) < 0.05,
          "Döndükten sonra da yayın ucu teğet noktasında kalmalı (köşede kink olmamalı)");
}

// Kural DAR olmalı: teğetlik YOKSA (çizgi çemberi kesiyorsa) nokta-şekil-üzerinde
// gerçekten "eğri üzerinde gezen bir nokta" demektir ve kaynaklanmamalıdır.
static void test_weld_does_not_fire_without_tangency() {
    printf("test_weld_does_not_fire_without_tangency\n");
    ShapeBox box;
    Line* l = box.create_line(-40.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.7f, 0.7f, 0.7f);
    Arc* a = box.create_arc(0.0f, 0.0f, 20.0f, 0.0f, -20.0f, 0.0f, 1.0f, 0.7f, 0.7f, 0.7f);
    box.addPointOnShape(l, START_POINT, a, /*solveNow=*/false);
    check(CoincidentConstraint::weldTangentCorners(&box) == 0,
          "Teğetlik yokken KAYNAK YAPILMAMALI");
    check(box.findGroupFor(l, START_POINT) < 0, "Çakışıklık grubu oluşmamalı");
}


// TEĞETLİK İKONU: değme noktası eğrilerin üzerinde değilse ÇİZİLMEZ (2026-09-02)
//
// Kullanıcı bildirimi: *"birbirine teğet yaptığım iki dairenin üzerine iki adet fillet
// yaptım. teğet noktası ekranda görünüyor. Bunu silmeli miyiz yoksa kalsın mı?"*
// Karar (kullanıcı seçti): İKON gizlensin, KISITLAMA kalsın — iki merkezi tutan şey
// odur, silinseydi bir serbestlik derecesi açılırdı.
//
// Sahne kullanıcının cihaz kaydından: r=40 iki daire, merkezleri 80 birim arayla
// (yani teğet), değme noktasının iki yanına 6 ve 8 yarıçaplı yuvarlatmalar.
static void test_tangency_icon_hidden_when_contact_point_is_off_the_curves() {
    printf("test_tangency_icon_hidden_when_contact_point_is_off_the_curves\n");
    ShapeBox box;
    Shape* c1 = box.create_ring(-40, 0, 40, 2.0f, 1, 1, 1, 1);
    Shape* c2 = box.create_ring( 40, 0, 40, 2.0f, 1, 1, 1, 1);   // değme noktası (0,0)
    check(box.addTangent(c1, c2), "İki daire teğet yapılmalı");
    box.consumeConstraintWarning();

    // İkon ÖNCE görünmeli: değme noktası her iki dairenin de üzerinde.
    auto tangentIconVisible = [&]() {
        for (const auto& gc : box.geometricConstraints) {
            if (gc.type != GC_TANGENT) continue;
            float ax, ay;
            if (ConstraintHitTester::constraintIconAnchor(gc, 0, 1.0f, ax, ay) &&
                approx(ax, 0.0, 1.0) && approx(ay, 0.0, 1.0)) return true;
        }
        return false;
    };
    check(tangentIconVisible(), "Yuvarlatmadan ÖNCE teğetlik ikonu (0,0)'da görünmeli");

    // Değme noktasının İKİ yanına da yuvarlatma yap.
    check(box.filletAt(c1, -40, 40, c2, 40, 40, 8.0f), "ÜST yuvarlatma");
    box.consumeConstraintWarning();
    Shape *a1 = nullptr, *a2 = nullptr;
    for (Shape* s : box.shapes)
        if (auto* a = dynamic_cast<Arc*>(s))
            if (approx(a->getRadius(), 40.0, 0.1)) { (a->getCenterX() < 0 ? a1 : a2) = s; }
    check(a1 && a2, "Daireler yaya dönüşmüş olmalı");
    if (!a1 || !a2) return;
    check(box.filletAt(a1, -40, -40, a2, 40, -40, 6.0f), "ALT yuvarlatma");
    box.consumeConstraintWarning();

    // Kısıtlama DURMALI ...
    check(box.hasGeometricConstraintPair(a1, a2, GC_TANGENT),
          "Teğetlik KISITLAMASI durmalı (geometriyi tutan şey o)");
    // ... ama değme noktası artık iki yayın da dışında olduğu için İKON çizilmemeli.
    check(!tangentIconVisible(),
          "Değme noktası boşlukta kaldığı için teğetlik İKONU çizilmemeli");
    // Değme noktası gerçekten iki yayın da dışında mı? (Testin boş olmadığının kanıtı.)
    check(!TrimTool::pointLiesOnShape(a1, 0.0f, 0.0f, 0.5f) &&
          !TrimTool::pointLiesOnShape(a2, 0.0f, 0.0f, 0.5f),
          "Değme noktası artık hiçbir yayın üzerinde olmamalı");
}

// Sıradan bir teğetlikte ikon GÖRÜNMEYE devam etmeli — gizleme kuralı fazla geniş olmamalı.
static void test_ordinary_tangency_icon_still_shows() {
    printf("test_ordinary_tangency_icon_still_shows\n");
    ShapeBox box;
    auto* l = box.create_line(-50, 30, 50, 30, 2.0f, 1, 1, 1);
    auto* c = box.create_ring(0, 0, 30, 2.0f, 1, 1, 1, 1);
    check(box.addTangent(c, l), "Daire-çizgi teğetliği kurulmalı");
    box.consumeConstraintWarning();
    bool visible = false;
    for (const auto& gc : box.geometricConstraints) {
        if (gc.type != GC_TANGENT) continue;
        float ax, ay;
        if (ConstraintHitTester::constraintIconAnchor(gc, 0, 1.0f, ax, ay)) visible = true;
    }
    check(visible, "Normal teğetlikte ikon GÖRÜNMELİ");
}

// ── Dışarıdan açılan proje dosyası denetimi (JsonSerializer::validate) ─────────
// Kullanıcı SAF ile HERHANGİ bir dosyayı açabilir. 2026-10-06 öncesi, el yapımı
// bir JSON (negatif indeks, eksik anahtar, kısa kesişim çifti, dev segment) native
// kodu çökertiyor/belleği bozuyordu (ASan: SEGV, heap-buffer-overflow).
// İki yön de korunmalı: kötü dosya REDDEDİLMELİ, uygulamanın KENDİ kaydettiği her
// sahne KABUL EDİLMELİ (yoksa kullanıcı kendi projesini açamaz).
static void test_validate_project_files() {
    printf("test_validate_project_files\n");
    ShapeBox box;
    auto* h  = box.create_line(0, 0, 60, 0, 2.0f, 1, 1, 1);
    auto* v  = box.create_line(0, 0, 0, 60, 2.0f, 1, 1, 1);
    auto* d  = box.create_line(10, 10, 50, 40, 2.0f, 1, 1, 1);
    auto* c  = box.create_ring(30, -40, 15, 2.0f, 64, 1, 1, 1);
    auto* c2 = box.create_ring(30, -40, 25, 2.0f, 64, 1, 1, 1);
    auto* a  = box.create_arc(100, 0, 120, 0, 100, 20, 2.0f, 1, 1, 1);
    box.create_ellipse(-50, -50, 20, 10, 2.0f, 64, 1, 1, 1);
    auto* p  = box.create_point(-40, 20, 1, 1, 1, 3.0f);
    auto* q  = box.create_point(40, 20, 1, 1, 1, 3.0f);
    box.linkCoincident(h, START_POINT, v, START_POINT);
    box.addCoincidentToAxis(CMC_ORIGIN, h, START_POINT);
    box.addHorizontal(h);
    box.addVertical(v);
    box.addLength(h, 60.0f);
    box.addRadius(c, 15.0f);
    box.addConcentric(c, c2);
    box.addAngle(d, nullptr, CMC_AXIS_X, 37.0f);
    box.addDistance(p, BODY_POINT, nullptr, NONE, GC_DISTANCE_H, 40.0f, CMC_AXIS_Y);
    box.addSymmetric(p, BODY_POINT, q, BODY_POINT, nullptr, CMC_AXIS_Y);
    box.addPointOnShape(a, START_POINT, h, true);
    box.addIntersection(d, c, true);
    box.setConstraintHidden('G', 0, true);
    std::string saved = box.save();
    check(JsonSerializer::validate(saved), "Uygulamanın kendi kaydı validate()'ten geçmeli");
    ShapeBox loaded;
    check(loaded.load(saved), "Kendi kaydı yüklenebilmeli");
    check(JsonSerializer::validate(loaded.save()), "Yükle→kaydet sonrası da geçmeli");
    check(JsonSerializer::validate("[]"), "Eski biçim (kök dizi) kabul edilmeli");
    check(JsonSerializer::validate(R"({"shapes":[]})"), "Boş proje kabul edilmeli");

    const char* P = R"({"type":"Point","x":0,"y":0,"r":1,"g":1,"b":1,"s":1})";
    auto withP = [&](const std::string& tail) {
        return std::string(R"({"shapes":[)") + P + "]" + tail + "}";
    };
    const std::string bad[] = {
        withP(R"(,"coincident":[{"members":[{"index":-100000,"type":"BODY_POINT"}]}])"),
        withP(R"(,"coincident":[{"slaveIndex":-1,"slaveType":"BODY_POINT","masterCategory":"ORIGIN"}])"),
        withP(R"(,"geometric":[{"index":-5,"type":"horizontal"}])"),
        withP(R"(,"geometric":[{"index":0,"type":"length","indexB":7}])"),
        withP(R"(,"geometric":[{"index":0,"type":"length","value":"x"}])"),
        withP(R"(,"intersections":[[0]])"),
        withP(R"(,"intersections":[[0,1]])"),
        withP(R"(,"geometric":"x")"),
        R"({"shapes":[{"type":"Point","x":0}]})",
        R"({"shapes":[{"type":"Point","x":1e300,"y":0,"r":1,"g":1,"b":1,"s":1}]})",
        // float'a sığıyor ama hesapta taşıyor → NaN geometri (2026-10-08, fuzz)
        R"({"shapes":[{"type":"Point","x":1e30,"y":0,"r":1,"g":1,"b":1,"s":1}]})",
        R"({"shapes":[{"type":"Point","x":0,"y":0,"r":1,"g":1,"b":1,"s":1,"isConstruction":3}]})",
        R"({"shapes":[{"type":"Ring","x":0,"y":0,"radius":1,"thickness":1,"segments":2000000000,"r":1,"g":1,"b":1}]})",
        R"({"shapes":[{"type":"Ring","x":0,"y":0,"radius":1,"thickness":1,"segments":-4,"r":1,"g":1,"b":1}]})",
        R"({"shapes":[42]})",
        R"({"shapes":{}})",
        "\x89PNG\r\n\x1a\n not json",
        "",
    };
    for (const auto& b : bad) {
        check(!JsonSerializer::validate(b), ("Kötü dosya reddedilmeli: " + b.substr(0, 80)).c_str());
        // Savunma derinliği: validate atlansa bile loadShapes çökmemeli (ASan bunu yakalar).
        ShapeBox scratch;
        scratch.load(b);
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// ÇÖZÜCÜ SATIR DÜZENİ x'E BAĞLI OLMAMALI (2026-10-08, fuzz + ASan ile ölçüldü)
//
// evalResiduals bazı satırları "çizgi bu x'te çöktü" diye ATLIYORDU (ll < 1e-6).
// Çözücü satır sayısını bir kez alıp Jacobian'ı J[m][n] olarak kurduğu için,
// pertürbe edilmiş bir x'te satır sayısı değişince heap-buffer-overflow oluyordu
// (ConstraintSolver.cpp, nzCols/J). Ayrıca satır düşüren bir deneme adımının normu
// sahte biçimde küçük çıkıp KABUL ediliyordu. Girdi: sıfır boylu bir çizgi + o
// çizgiye nokta-şekil-üzerinde + mesafe ölçüsü (fuzz'ın bulduğu dosya, doğrulamadan
// geçen GEÇERLİ bir proje).
// ─────────────────────────────────────────────────────────────────────────────
static void test_residual_row_layout_independent_of_geometry() {
    printf("test_residual_row_layout_independent_of_geometry\n");
    const char* data = R"({"coincident":[
        {"members":[{"index":1,"type":"CENTER_POINT_ARC"},{"index":0,"type":"START_POINT"}],"pin":"AXIS_X"},
        {"members":[{"index":1,"type":"BODY_POINT"},{"index":0,"type":"BODY_POINT"}]},
        {"members":[{"index":1,"type":"START_POINT"},{"index":0,"type":"END_POINT"},{"index":0,"type":"BODY_POINT"}]}],
      "geometric":[
        {"axisRef":"AXIS_Y","gripB":"CENTER_POINT_ELLIPSE","index":0,"type":"distance_v","value":62.566342817178594},
        {"gripA":"BODY_POINT","gripB":"START_POINT","index":1,"sideSign":1.0,"type":"length","valueY":31.42},
        {"index":1,"type":"distance_direct","value":-44.85599822051668,"valueY":-15.58},
        {"index":1,"indexAxis":1,"indexB":1,"labelOffset":59.86,"type":"point_on_shape","value":86.29}],
      "intersections":[],
      "shapes":[
        {"b":1,"g":1,"isConstruction":true,"r":1,"s":3,"type":"Point","x":1e-30,"y":-84.80153412594055},
        {"b":1,"g":1,"r":1,"thickness":2,"type":"Line","x1":57.72306077608343,"x2":57.72306077608343,
         "y1":78.68116910159839,"y2":78.68116910159839}]})";
    check(JsonSerializer::validate(data), "Fuzz dosyası doğrulamadan geçiyor (yani uygulamaya ulaşabilir)");
    ShapeBox box;
    check(box.load(data, /*recalculate=*/true), "Yükleme + Yeniden Hesapla çökmeden bitmeli");
    box.enforceConstraints(box.shapes[1], BODY_LINE);
    std::string saved = box.save();
    check(saved.find("null") == std::string::npos, "Kayıtta NaN (null) olmamalı");
    check(JsonSerializer::validate(saved), "Uygulamanın kendi kaydı yeniden açılabilmeli");
}

// ─────────────────────────────────────────────────────────────────────────────
// ÇOKLU ÇİZGİ ZİNCİRİ + GERİ AL (2026-10-07, ASan ile ölçüldü)
//
// Geri Al tüm şekilleri silip kayıttan yeniden kuruyor. PolylineDrawTool ise
// zincirin son segmentini (lastLine) hatırlıyordu; Geri Al'dan sonra çizmeye devam
// etmek SİLİNMİŞ bir Line'a linkCoincident çağırıyordu → SEGV
// (ShapeBox::linkCoincident ← PolylineDrawTool.cpp). Renderer artık sahne toptan
// değişince onSceneReplaced ile araçları bilgilendiriyor; bu test aracın kendi
// sözleşmesini sınar (renderer GL'e bağlı olduğu için bu pakette yok).
// ASan paketinde koşmak ŞART: normal derlemede sarkan işaretçi çökmeden geçebilir.
// ─────────────────────────────────────────────────────────────────────────────
static void test_polyline_chain_dropped_after_undo() {
    printf("test_polyline_chain_dropped_after_undo\n");
    ShapeBox box;
    box.pushState();
    PolylineDrawTool tool;
    SnapManager sm;
    SnapManager::SnapResult r;
    std::vector<std::pair<double,double>> grips;
    auto segment = [&](float x0, float y0, float x1, float y1) {
        tool.onTouch(0 /*DOWN*/, x0, y0, 1, 1, sm, grips, r);
        tool.onTouch(2 /*MOVE*/, x1, y1, 1, 1, sm, grips, r);
        tool.onTouch(1 /*UP*/,   x1, y1, 1, 1, sm, grips, r);
        tool.drawPreview(0, &box);   // segment GL thread'inde burada yaratılır
    };

    segment(0, 0, 50, 0);
    segment(50, 0, 50, 50);
    check(box.shapes.size() == 2, "polyline: iki segment çizildi");
    check(box.coincidentGroups.size() == 1, "polyline: segmentler uç uca bağlı");

    box.undo();                  // menü: Geri Al → şekiller yeniden kuruluyor
    tool.onSceneReplaced();      // renderer'ın JNI undo yolunda yaptığı
    check(box.shapes.size() == 1, "polyline: Geri Al ikinci segmenti kaldırdı");

    // Zincir bitti: bir sonraki sürükleme YENİ bir zincir başlatır (eskiden burası
    // silinmiş lastLine'a bağlanmaya çalışıp çöküyordu).
    segment(0, 50, 50, 50);
    check(box.shapes.size() == 2, "polyline: Geri Al sonrası çizim devam ediyor");
    check(box.coincidentGroups.empty(),
          "polyline: yeni segment silinmiş segmente bağlanmadı");
}

// KULLANICI İSTEĞİ (2026-11-06): profili BÜTÜN olarak yerinde ölçekleme. V-blok 2×
// ölçekte çizilip tam kısıtlanmıştı; ölçüleri tek tek yarıya indirmek gerekmişti.
// Pah/Yuvarlat dialogunun İLK önerisi: kısa bacağın %25'inin ALTINDAKİ 1-2-5 sayısı.
static void test_nice_round_down() {
    printf("test_nice_round_down\n");
    check(approx(niceRoundDown(3.75f), 2.0, 1e-6), "3.75 → 2 (V-blokta eskiden 3.75 öneriliyordu)");
    check(approx(niceRoundDown(9.99f), 5.0, 1e-6) && approx(niceRoundDown(10.0f), 10.0, 1e-5) &&
          approx(niceRoundDown(1.0f), 1.0, 1e-6) && approx(niceRoundDown(0.37f), 0.2, 1e-6) &&
          approx(niceRoundDown(250.0f), 200.0, 1e-3), "1-2-5 dizisi");
    check(approx(niceRoundDown(0.0f), 1.0, 1e-6) && approx(niceRoundDown(-4.0f), 1.0, 1e-6), "Geçersizde 1");
    // Gösterimde negatif sıfır yok (2026-11-07: panel "(-0.000, 0.000)" yazıyordu).
    check(!std::signbit(displayValue(-0.0)) && !std::signbit(displayValue(-0.0004)), "-0.000 düz 0 gösterilmeli");
    check(displayValue(-0.0006) < 0.0 && displayValue(12.5) == 12.5, "Sıfıra yuvarlanmayan değer korunmalı");
}

// EMÜLATÖRDE GÖRÜLDÜ (2026-11-04, DIN rayı kesiti): Dikey kısıtı için 4 birimlik flanş
// UCUNUN (kenar 11) tam üstüne dokunuldu; 2 birim ötedeki köşe grip'i tolerans içinde
// kaldığı için "grip > gövde" önceliği o köşenin ÖTEKİ çizgisini (kenar 0, yatay flanş)
// seçti ve Dikey onun Yatay'ının yerine geçip flanşı 90° çevirdi. Bütün şekle uygulanan
// kısıtlamalar artık GÖVDESİ en yakın şekli seçiyor.
static void test_whole_shape_constraint_picks_the_body_under_the_finger() {
    printf("test_whole_shape_constraint_picks_the_body_under_the_finger\n");
    ShapeBox box;
    // Emülatördeki sol flanş köşesi (dünya birimi): kenar 0 yatay, kenar 11 kısa dikey uç.
    auto* e11 = box.create_line(-70.37f, 26.11f, -70.37f, 30.185f, 2.0f, 1, 1, 1);
    auto* e0  = box.create_line(-70.37f, 30.185f, -50.37f, 30.185f, 2.0f, 1, 1, 1);
    box.linkCoincident(e11, END_POINT, e0, START_POINT);
    const float tol = 5.0f;   // ModeDispatcher: 5 / zoom, zoom = 1
    SelectionResult r = box.findShapeNearestBody(-70.37f, 28.15f, tol);   // e11'in TAM üstü
    check(r.bShape && r.bShape->parent == e11, "Kısa ucun tam üstüne dokunmak O çizgiyi seçmeli");
    r = box.findShapeNearestBody(-60.0f, 30.4f, tol);
    check(r.bShape && r.bShape->parent == e0, "Flanşın üstüne dokunmak flanşı seçmeli");
    // Köşenin kendisi (iki gövdeye de 0 uzaklık) bir tanesini seçer — çökmemeli/boş dönmemeli.
    r = box.findShapeNearestBody(-70.37f, 30.185f, tol);
    check(r.bShape && (r.bShape->parent == e0 || r.bShape->parent == e11), "Köşede bir çizgi seçilmeli");
    // SAF sorgu (2026-11-06, altıgen somun): eskiden her çağrıda seçimi TERSİNE çeviriyordu,
    // kısıtlama modlarında dokunulan şekiller turuncu kalıyordu.
    box.clearAllSelections();
    box.findShapeNearestBody(-60.0f, 30.4f, tol);
    check(!e0->isSelected(), "findShapeNearestBody seçimi değiştirmemeli");
}

// EMÜLATÖRDE GÖRÜLDÜ (2026-11-05, 19" 2U rack paneli): Ø6.5 delik panelin alt
// kenarından 6.35 yukarıda. Deliğin ortasına Dizi/Pah ile dokunmak panel KENARINI
// seçti (Dizi kenarın 6 kopyasını çıkardı): `bodyDistance` daire ve elipsi
// tanımıyordu (1e18), tolerans içindeki her çizgi kazanıyordu.
static void test_nearest_body_knows_rings_and_ellipses() {
    printf("test_nearest_body_knows_rings_and_ellipses\n");
    ShapeBox box;
    auto* bottom = box.create_line(241.3f, 0.0f, -241.3f, 0.0f, 2.0f, 1, 1, 1);
    auto* left   = box.create_line(-241.3f, 0.0f, -241.3f, 88.9f, 2.0f, 1, 1, 1);
    auto* hole   = box.create_ring(-232.56f, 6.35f, 3.25f, 2.0f, 64, 1, 1, 1);
    const float tol = 7.346f;   // cihazdaki: 5 / zoom, zoom = 0.6806
    // Cihazdaki dokunuş (logcat): merkezin 0.36 yanı — deliğin İÇİ.
    SelectionResult r = box.findShapeNearestBody(-232.738f, 6.660f, tol);
    check(r.bShape && r.bShape->parent == hole, "deliğin ortası DELİĞİ seçmeli (kenarı değil)");
    // Aynı nokta Dizi/Döndür/Teğet'in yolundan (ModeDispatcher::findNearestBodyHit
    // de bodyDistance'ı kullanıyor) — doğrudan ölçüt:
    check(ShapeRepository::bodyDistance(&box, hole, -232.738f, 6.660f) < 3.0,
          "daire gövde uzaklığı |d - r| olmalı");
    check(approx(ShapeRepository::bodyDistance(&box, hole, -232.56f + 3.25f, 6.35f), 0.0, 1e-5),
          "dairenin üstündeki noktanın uzaklığı 0");
    // Kenarın tam üstü yine kenarı seçer (daire 2.9 uzakta).
    r = box.findShapeNearestBody(-232.56f, 0.0f, tol);
    check(r.bShape && r.bShape->parent == bottom, "kenarın üstü kenarı seçmeli");
    (void)left;

    // Elips: gövdeye uzaklık, merkez/eksen uçlarında doğru ve yakın çizgiyi yenmeli.
    ShapeBox box2;
    auto* edge = box2.create_line(-50.0f, 0.0f, 50.0f, 0.0f, 2.0f, 1, 1, 1);
    auto* el   = box2.create_ellipse(0.0f, 8.0f, 6.0f, 3.0f, 2.0f, 64, 1, 1, 1);
    check(approx(ShapeRepository::bodyDistance(&box2, el, 6.0f, 8.0f), 0.0, 1e-4), "elips rx ucu 0");
    check(approx(ShapeRepository::bodyDistance(&box2, el, 0.0f, 12.0f), 1.0, 1e-4), "elips ry ucunun 1 üstü");
    check(approx(ShapeRepository::bodyDistance(&box2, el, 0.0f, 8.0f), 3.0, 1e-4), "elips merkezi: kısa yarı eksen");
    r = box2.findShapeNearestBody(0.0f, 5.5f, 7.0f);   // elipsin alt gövdesine 0.5, kenara 5.5
    check(r.bShape && r.bShape->parent == el, "elipsin gövdesi yakın kenarı yenmeli");
    (void)edge;
}

// EMÜLATÖRDE GÖRÜLDÜ (2026-11-04, DIN rayı kesiti): 12 kenarlı profil zincirin
// BAŞLADIĞI noktada bitirildi; son ucun koordinatı ilk ucunkiyle aynıydı ama çakışık
// kısıtı yoktu (11 çakışıklık). Köşe ilk ölçüde/sürüklemede açılırdı.
static void test_polyline_closing_on_its_start_welds_the_loop() {
    printf("test_polyline_closing_on_its_start_welds_the_loop\n");
    ShapeBox box;
    box.pushState();
    PolylineDrawTool tool;
    SnapManager sm;
    SnapManager::SnapResult r;
    std::vector<std::pair<double,double>> grips;
    auto segment = [&](float x0, float y0, float x1, float y1) {
        tool.onTouch(0, x0, y0, 1, 1, sm, grips, r);
        tool.onTouch(2, x1, y1, 1, 1, sm, grips, r);
        tool.onTouch(1, x1, y1, 1, 1, sm, grips, r);
        tool.drawPreview(0, &box);
    };
    segment(0, 0, 50, 0);
    segment(50, 0, 50, 40);
    segment(50, 40, 0, 0);           // snap ucu tam başlangıca oturttu
    check(box.shapes.size() == 3, "kapanış: üç segment");
    check(box.coincidentGroups.size() == 3, "kapanış: son uç ilk uca KAYNAKLANMALI (3 köşe)");
    auto* last = dynamic_cast<Line*>(box.shapes.back());
    check(last && approx(last->x2, 0.0, 1e-6) && approx(last->y2, 0.0, 1e-6),
          "kapanış: son uç tam başlangıca oturmalı");
    // Zincir bitti: bir sonraki sürükleme yeni bir zincir başlatır, eskisine bağlanmaz.
    segment(100, 100, 150, 100);
    check(box.shapes.size() == 4 && box.coincidentGroups.size() == 3,
          "kapanıştan sonra zincir bitmeli");

    // İKİ segmentlik "kapanış" yok: geri dönen ikinci segment kendi üstüne katlanır.
    ShapeBox box2; box2.pushState();
    PolylineDrawTool tool2;
    auto segment2 = [&](float x0, float y0, float x1, float y1) {
        tool2.onTouch(0, x0, y0, 1, 1, sm, grips, r);
        tool2.onTouch(2, x1, y1, 1, 1, sm, grips, r);
        tool2.onTouch(1, x1, y1, 1, 1, sm, grips, r);
        tool2.drawPreview(0, &box2);
    };
    segment2(0, 0, 50, 0);
    segment2(50, 0, 0, 0);
    check(box2.coincidentGroups.size() == 1, "iki segmentte kapanış yapılmamalı");

    // BAŞLANGICIN YAKININDAKİ kısa kenar kapanış SAYILMAMALI (DIN rayının 1 birimlik
    // flanş ucu): mesafeye dayalı ilk sürüm onu yutup profili bir kenar eksik kapatıyordu.
    ShapeBox box3; box3.pushState();
    PolylineDrawTool tool3;
    // Yakın zoom (10): 1 birimlik kenar zoom 1'de dokunma yarıçapının (4/zoom) İÇİNDE
    // kalıp "dokunma = zinciri bitir" sayılırdı — cihazda da kısa kenar yakınlaşarak çizilir.
    auto segment3 = [&](float x0, float y0, float x1, float y1) {
        tool3.onTouch(0, x0, y0, 1, 10, sm, grips, r);
        tool3.onTouch(2, x1, y1, 1, 10, sm, grips, r);
        tool3.onTouch(1, x1, y1, 1, 10, sm, grips, r);
        tool3.drawPreview(0, &box3);
    };
    segment3(0, 0, 50, 0);
    segment3(50, 0, 50, 40);
    segment3(50, 40, 0, -1.0f);      // başlangıcın 1 birim altında, kasıtlı bir köşe
    check(box3.shapes.size() == 3 && box3.coincidentGroups.size() == 2,
          "yakındaki kısa kenar kapanış sayılmamalı, zincir sürmeli");
    segment3(0, -1.0f, 0, 0);        // kapanış asıl şimdi
    check(box3.shapes.size() == 4 && box3.coincidentGroups.size() == 4,
          "dördüncü kenar zinciri başlangıca kaynaklamalı");
}

// EMÜLATÖRDE GÖRÜLDÜ (2026-11-03): zincir sürerken uzaktaki bir DOKUNUŞ zinciri
// bitirmek yerine son uçtan oraya bir segment ekliyordu — "kısa sürükleme" segment
// boyuna (chainStart'a uzaklık) göre ölçülüyordu, parmağın kımıldamasına göre değil.
static void test_polyline_tap_anywhere_finishes_chain() {
    printf("test_polyline_tap_anywhere_finishes_chain\n");
    ShapeBox box;
    box.pushState();
    PolylineDrawTool tool;
    SnapManager sm;
    SnapManager::SnapResult r;
    std::vector<std::pair<double,double>> grips;
    auto gesture = [&](float x0, float y0, float x1, float y1) {
        tool.onTouch(0 /*DOWN*/, x0, y0, 1, 1, sm, grips, r);
        if (x0 != x1 || y0 != y1) tool.onTouch(2 /*MOVE*/, x1, y1, 1, 1, sm, grips, r);
        tool.onTouch(1 /*UP*/, x1, y1, 1, 1, sm, grips, r);
        tool.drawPreview(0, &box);
    };
    gesture(0, 0, 50, 0);
    // İkinci segment: sürükleme zincirin ucundan uzakta başlıyor — yine de segment.
    gesture(200, 200, 50, 60);
    check(box.shapes.size() == 2, "polyline: uzakta başlayan sürükleme segment ekler");
    gesture(-80, 90, -80, 90);   // uzakta bir dokunuş
    check(box.shapes.size() == 2, "polyline: uzaktaki dokunuş segment EKLEMEZ");
    gesture(100, 100, 150, 100); // yeni zincir
    check(box.shapes.size() == 3, "polyline: dokunuştan sonra yeni zincir başlar");
    check(box.coincidentGroups.size() == 1, "polyline: yeni zincir eskisine bağlanmadı");
}

// 13. teknik resim (2026-11-07): üçgen takviye. 60 × 40 dik üçgen, içte zincir öteleme 8
// (keskin köşeler kesişimde, 3 mesafe), sonra iç köşeler R2, dış köşeler R3 (sanal
// köşeli). Dış kenar 60 → 70 düzenlemesi 9e-5 hata bırakıyordu: Paralel satırı
// uzunluk² ölçeğindeydi, float gürültüsü normu tabanda tutup yakınsamayı erken kesiyordu.
static const char* kGussetScene = R"JSON({"coincident":[{"members":[{"index":12,"type":"BODY_POINT"}],"pin":"ORIGIN"},{"members":[{"index":7,"type":"END_POINT"},{"index":3,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":7,"type":"START_POINT"},{"index":5,"type":"END_POINT"}],"pin":"GRIP"},{"members":[{"index":9,"type":"START_POINT"},{"index":3,"type":"END_POINT"}],"pin":"GRIP"},{"members":[{"index":9,"type":"END_POINT"},{"index":4,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":11,"type":"END_POINT"},{"index":5,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":11,"type":"START_POINT"},{"index":4,"type":"END_POINT"}],"pin":"GRIP"},{"members":[{"index":13,"type":"END_POINT"},{"index":0,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":13,"type":"START_POINT"},{"index":2,"type":"END_POINT"}],"pin":"GRIP"},{"members":[{"index":15,"type":"START_POINT"},{"index":0,"type":"END_POINT"}],"pin":"GRIP"},{"members":[{"index":15,"type":"END_POINT"},{"index":1,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":17,"type":"END_POINT"},{"index":2,"type":"START_POINT"}],"pin":"GRIP"},{"members":[{"index":17,"type":"START_POINT"},{"index":1,"type":"END_POINT"}],"pin":"GRIP"}],"geometric":[{"index":0,"type":"horizontal"},{"index":2,"type":"vertical"},{"axisRef":"GRIP","gripA":"BODY_POINT","gripB":"BODY_POINT","index":12,"indexB":14,"labelOffset":3.0,"type":"distance_direct","value":60.0},{"axisRef":"GRIP","gripA":"BODY_POINT","gripB":"BODY_POINT","index":12,"indexB":16,"labelOffset":-2.0,"type":"distance_direct","value":40.0},{"index":0,"indexB":3,"type":"parallel"},{"index":1,"indexB":4,"type":"parallel"},{"index":2,"indexB":5,"type":"parallel"},{"axisRef":"GRIP","gripA":"BODY_POINT","index":8,"indexB":1,"sideSign":1.0,"type":"distance_direct","value":8.0},{"axisRef":"GRIP","gripA":"BODY_POINT","index":10,"indexB":2,"sideSign":1.0,"type":"distance_direct","value":8.0},{"axisRef":"GRIP","gripA":"BODY_POINT","index":6,"indexB":0,"sideSign":1.0,"type":"distance_direct","value":8.0},{"gripA":"BODY_POINT","index":6,"indexB":3,"type":"point_on_shape"},{"gripA":"BODY_POINT","index":6,"indexB":5,"type":"point_on_shape"},{"index":7,"indexB":3,"type":"tangent"},{"index":7,"indexB":5,"type":"tangent"},{"index":7,"type":"radius","value":2.0},{"gripA":"BODY_POINT","index":8,"indexB":3,"type":"point_on_shape"},{"gripA":"BODY_POINT","index":8,"indexB":4,"type":"point_on_shape"},{"index":9,"indexB":3,"type":"tangent"},{"index":9,"indexB":4,"type":"tangent"},{"index":9,"type":"radius","value":2.0},{"gripA":"BODY_POINT","index":10,"indexB":5,"type":"point_on_shape"},{"gripA":"BODY_POINT","index":10,"indexB":4,"type":"point_on_shape"},{"index":11,"indexB":5,"type":"tangent"},{"index":11,"indexB":4,"type":"tangent"},{"index":11,"type":"radius","value":2.0},{"gripA":"BODY_POINT","index":12,"indexB":0,"type":"point_on_shape"},{"gripA":"BODY_POINT","index":12,"indexB":2,"type":"point_on_shape"},{"index":13,"indexB":0,"type":"tangent"},{"index":13,"indexB":2,"type":"tangent"},{"index":13,"type":"radius","value":3.0},{"gripA":"BODY_POINT","index":14,"indexB":0,"type":"point_on_shape"},{"gripA":"BODY_POINT","index":14,"indexB":1,"type":"point_on_shape"},{"index":15,"indexB":0,"type":"tangent"},{"index":15,"indexB":1,"type":"tangent"},{"index":15,"type":"radius","value":3.0},{"gripA":"BODY_POINT","index":16,"indexB":2,"type":"point_on_shape"},{"gripA":"BODY_POINT","index":16,"indexB":1,"type":"point_on_shape"},{"index":17,"indexB":2,"type":"tangent"},{"index":17,"indexB":1,"type":"tangent"},{"index":17,"type":"radius","value":3.0}],"intersections":[],"shapes":[{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":3.0,"x2":50.0916748046875,"y1":-2.9546805890845462e-08,"y2":-5.1905093556570137e-08},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":51.755775451660156,"x2":4.664100646972656,"y1":5.496150970458984,"y2":36.89059829711914},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":-4.591460012193238e-08,"x2":-2.844601709739436e-08,"y1":34.394447326660156,"y2":3.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":10.0,"x2":26.97224235534668,"y1":8.0,"y2":8.0},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":28.081642150878906,"x2":11.109400749206543,"y1":11.664100646972656,"y2":22.97892951965332},{"b":0.699999988079071,"g":0.699999988079071,"isChamferEdge":false,"isConstruction":false,"r":0.699999988079071,"thickness":1.0,"type":"Line","x1":8.0,"x2":8.0,"y1":21.314828872680664,"y2":10.0},{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":true,"r":0.699999988079071,"s":1.5,"type":"Point","x":8.0,"y":8.0},{"b":0.699999988079071,"cx":10.0,"cy":10.0,"ex":10.0,"ey":8.0,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":8.0,"sy":10.0,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":true,"r":0.699999988079071,"s":1.5,"type":"Point","x":33.57779312133789,"y":8.0},{"b":0.699999988079071,"cx":26.97224235534668,"cy":10.0,"ex":28.081642150878906,"ey":11.664100646972656,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":26.97224235534668,"sy":8.0,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":true,"r":0.699999988079071,"s":1.5,"type":"Point","x":8.0,"y":25.051862716674805},{"b":0.699999988079071,"cx":10.0,"cy":21.314828872680664,"ex":8.0,"ey":21.314828872680664,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":11.109400749206543,"sy":22.97892951965332,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":true,"r":0.699999988079071,"s":1.5,"type":"Point","x":-1.9240095738837226e-08,"y":-2.8305978005960242e-08},{"b":0.699999988079071,"cx":3.0,"cy":3.0,"ex":3.0,"ey":0.0,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":0.0,"sy":2.999999761581421,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":true,"r":0.699999988079071,"s":1.5,"type":"Point","x":60.0,"y":-7.416029745854757e-08},{"b":0.699999988079071,"cx":50.0916748046875,"cy":3.0,"ex":51.755775451660156,"ey":5.496150970458984,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":50.0916748046875,"sy":0.0,"thickness":1.0,"type":"Arc"},{"b":0.699999988079071,"g":0.699999988079071,"isConstruction":true,"r":0.699999988079071,"s":1.5,"type":"Point","x":-6.802878260714351e-08,"y":40.0},{"b":0.699999988079071,"cx":3.0,"cy":34.394447326660156,"ex":0.0,"ey":34.394447326660156,"g":0.699999988079071,"isConstruction":false,"r":0.699999988079071,"sx":4.664100646972656,"sy":36.89059829711914,"thickness":1.0,"type":"Arc"}]})JSON";

static void test_gusset_edit_converges_precisely() {
    printf("test_gusset_edit_converges_precisely\n");
    ShapeBox box;
    check(box.load(kGussetScene), "Takviye sahnesi yüklenmeli");
    GeometricConstraint c{};
    for (const auto& gc : box.geometricConstraints) if (approx(gc.value, 60.0, 1e-6)) c = gc;
    check(c.shape != nullptr, "60 ölçüsü bulunmalı");
    check(box.addDistance(c.shape, c.gripA, c.shapeB, c.gripB, c.type, 70.0f, c.axisRef), "60 → 70");
    box.consumeConstraintWarning();
    auto* bottom = dynamic_cast<Line*>(box.shapes[0]);
    check(approx(bottom->y1, 0.0, 1e-6) && approx(bottom->y2, 0.0, 1e-6), "Alt kenar TAM yatay ve eksende");
    double worst = 0.0;
    for (Shape* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) {
        const double r = a->getRadius();
        worst = std::max(worst, std::min(std::fabs(r - 2.0), std::fabs(r - 3.0)));
    }
    check(worst < 1e-5, "Yay yarıçapları 2 / 3'te kalmalı (eskiden 5.7e-5 sapıyordu)");
    ConstraintSolver::updateFullyConstrainedFlags(&box);
    int notGreen = 0;
    for (Shape* s : box.shapes) if (!s->isFullyConstrained) ++notGreen;
    check(notGreen == 0, "Düzenlemeden sonra tam kısıtlı");
}

void register_misc() {
    RUN(test_pair_constraints_independent_of_pick_order);
    RUN(test_polyline_tap_anywhere_finishes_chain);
    RUN(test_deleting_shape_cleans_up_new_constraint_types);
    RUN(test_validate_project_files);
    RUN(test_polyline_chain_dropped_after_undo);
    RUN(test_polyline_closing_on_its_start_welds_the_loop);
    RUN(test_whole_shape_constraint_picks_the_body_under_the_finger);
    RUN(test_nearest_body_knows_rings_and_ellipses);
    RUN(test_nice_round_down);
    RUN(test_gusset_edit_converges_precisely);
    RUN(test_residual_row_layout_independent_of_geometry);
    RUN(test_save_load_roundtrip);
    RUN(test_no_phantom_point_shadows_a_joint_grip);
    RUN(test_line_through_arc_endpoints_finds_both);
    RUN(test_load_can_resolve_constraints_once_on_open);
    RUN(test_constraint_list_describes_every_constraint);
    RUN(test_constraint_list_rows_never_break_the_format);
    RUN(test_hiding_a_constraint_does_not_change_geometry);
    RUN(test_constraint_list_delete_shifts_following_indices);
    RUN(test_constraint_list_set_all_hidden);
    RUN(test_hidden_flags_survive_save_load);
    RUN(test_arc_end_stays_on_the_tangency_point);
    RUN(test_weld_does_not_fire_without_tangency);
    RUN(test_tangency_icon_hidden_when_contact_point_is_off_the_curves);
    RUN(test_ordinary_tangency_icon_still_shows);
}
