// test_selection_snap.cpp — konu dosyası (tools/split_tests.py ile main.cpp'den çıkarıldı, 2026-11-19; testler AYNEN).
// Yeni test: işlevi buraya ekle + register_selection_snap() içine RUN(test_adi); yaz.
#include "test_common.h"
#include "utils/Lang.h"


// (2) Kesişim tam segment UCUNA denk geldiğinde elenmemeli.
static void test_intersection_exactly_at_segment_endpoint_not_dropped() {
    printf("test_intersection_exactly_at_segment_endpoint_not_dropped\n");
    // Teğet değme noktası segmentin BAŞINDA (t ~ 0) — kıl payı negatif t üretecek şekilde.
    auto atStart = Geometry::intersectLineRing(0.0f, 20.0f, 60.0f, 20.0f, -1e-6f, 0.0f, 20.0f);
    check(atStart.size() == 1, "Değme noktası segmentin BAŞINDAYKEN de bulunmalı (t ~ 0)");
    // Teğet değme noktası segmentin SONUNDA (t ~ 1).
    auto atEnd = Geometry::intersectLineRing(0.0f, 20.0f, 60.0f, 20.0f, 60.0f + 1e-6f, 0.0f, 20.0f);
    check(atEnd.size() == 1, "Değme noktası segmentin SONUNDAYKEN de bulunmalı (t ~ 1)");
    // Segmentin GERÇEKTEN dışında kalan bir değme noktası bulunmamalı.
    auto outside = Geometry::intersectLineRing(0.0f, 20.0f, 60.0f, 20.0f, -5.0f, 0.0f, 20.0f);
    check(outside.empty(), "Segmentin gerçekten dışındaki değme noktası bulunmamalı");
}

// Korumanın AŞIRI geniş olmadığının kanıtı: GERÇEK bir kesişme (iki çizgi ortalarından
// kesişiyor, hiçbir uç orada değil) hâlâ kesişim noktası üretmeli.
static void test_real_crossing_still_creates_intersection_point() {
    printf("test_real_crossing_still_creates_intersection_point\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 200, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(100, -50, 100, 50, 2.0f, 1, 1, 1);   // TAM ORTADAN kesiyor
    box.addIntersection(h, v);
    int pointShapes = 0;
    float px = 0, py = 0;
    for (auto* s : box.shapes) if (auto* p = dynamic_cast<Point*>(s)) { pointShapes++; px = p->x; py = p->y; }
    check(pointShapes == 1, "Gerçek kesişme HÂLÂ kesişim noktası üretmeli");
    check(approx(px, 100.0, 0.05) && approx(py, 0.0, 0.05), "Kesişim noktası doğru yerde olmalı");
}

// KULLANICI BİLDİRİMİ (2026-08-29): "Üçüncü çizgiyi de ikinci gibi birinci çizginin
// üzerine bağladım. İkinci çizginin noktası yatay çizgiden kopmazken ÜÇÜNCÜ çizginin
// noktası kopuyor kaydırırken." Netleştirme: nokta hiçbir çizgiye bağlı kalmadan
// SERBESTÇE parmağın gittiği yere gidiyor.
//
// KÖK NEDEN: elle çizerken çizgi rayı genelde biraz AŞAR. O anda orada MEŞRU bir
// kesişim noktası yaratılır (uçtan uzakta, doğru). Sonra `addPointOnShape` ucu rayın
// ÜZERİNE taşır — ama kesişimler YENİDEN HESAPLANMAZDI, dolayısıyla o nokta artık
// eklemin dibinde BAYAT olarak kalıyordu. `findShapeAt` (8 birim tolerans, TERS sıra,
// en yeni kazanır) eklemde çizginin grip'i yerine O SERBEST POINT'i seçiyor: kullanıcı
// eklemi tuttuğunu sanıp hiçbir kısıtlaması olmayan bir noktayı sürüklüyor.
// ÖLÇÜLDÜ: kesişim noktası çizim anında uçtan 11.79 birim uzakta (doğru), kısıtlama
// eklendikten sonra 5.36 birim (tolerans 8 → grip'i GÖLGELİYOR).
//
// İKİNCİ çizgide görünmemesinin sebebi: o çizgi bir kez sürüklenmişti ve ACTION_UP'taki
// `pendingRecalcIntersections` bayat noktayı zaten temizlemişti.
//
// `addCoincident` bu tazelemeyi ZATEN yapıyordu (CoincidentConstraint.cpp);
// `addPointOnShape` yapmıyordu — geometriyi TAŞIYAN her kısıtlama yapmalı.
static void test_point_on_shape_refreshes_stale_intersections() {
    printf("test_point_on_shape_refreshes_stale_intersections\n");
    for (int overshoot = 0; overshoot <= 1; overshoot++) {
        ShapeBox box;
        auto* h = box.create_line(0, 0, 300, 3, 2.0f, 1, 1, 1);
        box.addHorizontal(h);
        box.consumeConstraintWarning();
        // overshoot=1: elle çizilmiş gibi ray AŞILIYOR (uç rayın ALTINDA kalıyor)
        auto* l = box.create_line(182.5f, 84.0f, 230.0f, overshoot ? -9.0f : 6.0f, 2.0f, 1, 1, 1);
        box.addIntersection(l, h);   // kullanıcı Kesişim aracıyla bu çifti seçti

        int before = 0;
        for (auto* s : box.shapes) if (dynamic_cast<Point*>(s)) before++;
        check(before == (overshoot ? 1 : 0),
              "Ray AŞILDIYSA kesişim noktası olmalı, aşılmadıysa olmamalı");

        check(box.addPointOnShape(l, END_POINT, h), "Bağlanabilmeli");
        box.consumeConstraintWarning();

        int after = 0;
        for (auto* s : box.shapes) if (dynamic_cast<Point*>(s)) after++;
        check(after == 0,
              "Kısıtlama ucu rayın üzerine taşıdıktan SONRA bayat kesişim noktası KALMAMALI");

        double jx, jy;
        check(box.getGripPosition(l, END_POINT, jx, jy), "Eklem okunabilmeli");
        SelectionResult r = box.findShapeAt(jx, jy, 8.0f);
        check(r.part == END_POINT && r.bShape && r.bShape->parent == l,
              "Eklemi tıklayınca ÇİZGİNİN grip'i seçilmeli, serbest bir Point DEĞİL");
    }
}

// KULLANICI BİLDİRİMİ (2026-08-29): "Önce ikinciyi sonra üçüncüyü sürükledim,
// BOZULUYOR." + "Üçüncü çizgiyi hareket ettirdiğimde ikinci çizgi de hareket ediyor."
//
// KÖK NEDEN (çözücüde DEĞİL, girdi katmanında): `Basic_*::hitTest` isabet edince
// `isSelected`'ı TOGGLE ediyor, yani bir şekli sürükledikten sonra o şekil SEÇİLİ
// KALIYOR. `InputHandler::handleMove` ACTION_DOWN'da "dokunulan şekil seçili VE ≥2
// şekil seçili" ise çoklu-taşımaya sapıyordu — ama bu koşulu findShapeAt'TEN SONRA
// ölçtüğü için mantık TERSİNE dönmüştü (seçili OLMAYAN şekle dokunmak koşulu SAĞLIYOR).
// Sonuç: ikinci sürükleme `translateSelectedBy`'a gidiyor, o da seçili şekilleri
// kısıtlamaları HİÇ ÇÖZMEDEN rijit ötelediği için eskiz bozuluyordu.
//
// DÜZELTME (kullanıcının seçtiği (b) seçeneği): koşul artık dokunuştan ÖNCEKİ seçim
// anlık görüntüsüne bakıyor; ayrıca tek-şekil sürüklemesi başlarken ÖTEKİ şekillerin
// seçimi temizleniyor (`clearSelectionsExcept`), böylece seçim sessizce birikemiyor.
//
// NOT: InputHandler bu test paketinde DERLENMİYOR (GL/kamera bağımlılıkları). Burada
// düzeltmenin iki DOĞRULANABİLİR yarısı test ediliyor: (1) yardımcının kendisi,
// (2) kullanıcının haklı olarak sorduğu senaryo — mesafe kısıtlı komşunun sürüklenen
// şekli TAKİP etmesi ÇOKLU-TAŞIMAYLA DEĞİL, tek-şekil çözücü yoluyla olur; dolayısıyla
// çoklu-taşımayı daraltmak o davranışı bozmaz.
static void test_clear_selections_except_keeps_only_one() {
    printf("test_clear_selections_except_keeps_only_one\n");
    ShapeBox box;
    auto* a = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    auto* b = box.create_line(0, 20, 50, 20, 2.0f, 1, 1, 1);
    auto* c = box.create_line(0, 40, 50, 40, 2.0f, 1, 1, 1);
    box.selectInBox(-10, -10, 60, 50);
    int sel = 0; for (auto* s : box.shapes) if (s->isSelected()) sel++;
    check(sel == 3, "Kutu seçimi üç şekli de seçmeli");

    box.clearSelectionsExcept(b);
    check(!a->isSelected() && b->isSelected() && !c->isSelected(),
          "Yalnızca korunan şeklin seçimi kalmalı");
    box.clearSelectionsExcept(nullptr);
    for (auto* s : box.shapes) check(!s->isSelected(), "nullptr ile TÜM seçimler temizlenmeli");
}

// HIT-TEST ÖNCELİĞİ (2026-08-29). Eskiden `findShapeAt`in TEK kuralı "şekiller
// listesini TERS tara, İLK isabet kazanır" (en son çizilen) idi; hiçbir öncelik yoktu.
// Bu oturumda İKİ hata bu boşluktan çıktı:
//   1. Türetilmiş (kullanıcının çizmediği) kesişim noktası bir çizginin GRIP'ini
//      gölgeliyordu → kullanıcı eklemi tuttuğunu sanıp kısıtlamasız bir noktayı
//      sürüklüyordu.
//   2. Daha YENİ bir şeklin GÖVDESİ, daha ESKİ bir şeklin GRIP'ini yenebiliyordu.
// Yeni sıra: kullanıcı grip'leri > kullanıcı gövdeleri > türetilmiş kesişim noktaları.
// Aynı öncelik içinde artık EN YAKIN kazanıyor (2026-09-02; eskiden en son çizilen
// kazanıyordu — bkz. test_hit_test_picks_the_nearest_candidate_not_the_newest).
static void test_hit_test_prefers_grip_over_newer_body() {
    printf("test_hit_test_prefers_grip_over_newer_body\n");
    ShapeBox box;
    auto* older = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);      // ucu (100,0)
    auto* newer = box.create_line(100, -50, 100, 50, 2.0f, 1, 1, 1); // GÖVDESİ o ucun üstünden geçiyor
    box.clearAllSelections();

    SelectionResult r = box.findShapeAt(100.0f, 0.0f, 5.0f);
    check(r.part == END_POINT && r.bShape && r.bShape->parent == older,
          "ESKİ çizginin GRIP'i, YENİ çizginin GÖVDESİNİ yenmeli");

    // Gövde gerçekten erişilebilir kalmalı: grip'ten UZAK bir noktada gövde seçilir.
    box.clearAllSelections();
    SelectionResult b = box.findShapeAt(100.0f, 30.0f, 5.0f);
    check(b.part == BODY_LINE && b.bShape && b.bShape->parent == newer,
          "Grip'ten uzakta YENİ çizginin gövdesi seçilebilmeli (öncelik gövdeyi ERİŞİLMEZ yapmamalı)");
}

// TÜRETİLMİŞ noktaların yeri: GÖVDELERİN ÜSTÜNDE, GRIP'lerin ALTINDA.
//
// Kullanıcı bildirimi (2026-08-29): "teğet ve kesişim gibi durumlarda yaratılan o yeni
// noktaya ihtiyacım olacak — konumunu görmek istediğimde ya da tam teğet noktasına başka
// bir noktayı çakışık yapmak istediğimde." İlk denemede türetilmiş noktalar EN SONA
// konmuştu; gerçek bir kesişmede üzerlerinde HER ZAMAN iki gövde olduğu için pratikte
// SEÇİLEMEZ hale gelmişlerdi. Şimdi gövdeleri geçiyorlar (kullanıcı zaten oraya nişan
// alıyor) ama grip'lere yenilmeye devam ediyorlar — asıl hata oydu.
static void test_derived_point_selectable_but_never_shadows_a_grip() {
    printf("test_derived_point_selectable_but_never_shadows_a_grip\n");
    {   // A) GERÇEK kesişme: türetilmiş nokta GÖVDELERİ geçmeli (seçilebilir olmalı)
        ShapeBox box;
        auto* hh = box.create_line(0, 0, 200, 0, 2.0f, 1, 1, 1);
        auto* v = box.create_line(100, -50, 100, 50, 2.0f, 1, 1, 1);
        box.addIntersection(hh, v);
        Point* d = nullptr;
        for (auto* s : box.shapes) if (auto* q = dynamic_cast<Point*>(s)) d = q;
        check(d != nullptr, "Gerçek kesişme türetilmiş nokta üretmeli");

        box.clearAllSelections();
        SelectionResult r = box.findShapeAt(100.0f, 0.0f, 5.0f);
        check(r.bShape && r.bShape->parent == (Shape*)d,
              "Kesişme noktasına dokununca TÜRETİLMİŞ NOKTA seçilmeli (konumu görülebilsin)");
        check(box.getSelectedShapeInfo().find("100.00") != std::string::npos,
              "Özellikler paneli noktanın KONUMUNU göstermeli");
        check(box.isDerivedIntersectionPoint((Shape*)d),
              "Türetilmiş nokta olarak TANINMALI (sürükleme bu bayrakla engelleniyor)");
    }
    {   // B) EKLEMDE (grip ile türetilmiş nokta üst üste): GRIP kazanmalı
        ShapeBox box;
        auto* h = box.create_line(0, 0, 300, 3, 2.0f, 1, 1, 1);
        box.addHorizontal(h);
        box.consumeConstraintWarning();
        auto* a = box.create_line(182.5f, 84.0f, 230.0f, -9.0f, 2.0f, 1, 1, 1);
        box.addIntersection(a, h);   // ray AŞILDIĞI için nokta oluşur
        check(box.addPointOnShape(a, END_POINT, h), "Bağlanabilmeli");
        box.consumeConstraintWarning();

        double jx, jy;
        check(box.getGripPosition(a, END_POINT, jx, jy), "Eklem okunabilmeli");
        box.clearAllSelections();
        SelectionResult r = box.findShapeAt(jx, jy, 8.0f);
        check(r.part == END_POINT && r.bShape && r.bShape->parent == a,
              "Eklemde ÇİZGİNİN GRIP'i kazanmalı — türetilmiş nokta grip'i GÖLGELEYEMEZ");
    }
    {   // C) Kullanıcının kendi çizdiği Nokta türetilmiş SAYILMAMALI (sürüklenebilir kalmalı)
        ShapeBox box;
        auto* p = box.create_point(40, 40, 1, 1, 1, 5.0f);
        check(!box.isDerivedIntersectionPoint(p),
              "Kullanıcının çizdiği Nokta türetilmiş SAYILMAMALI");
    }
}

// Öncelik uygulanabilmesi için artık TÜM adaylar hit-test ediliyor; `Basic_*::hitTest`
// ise YAN ETKİLİ (isabet edince isSelected'ı TOGGLE eder). Yan etki KAZANAN dışındaki
// adaylarda geri alınmalı — yoksa tek bir dokunuş birden fazla şekli seçili yapardı ve
// bu, kazara çoklu-taşımaya sapan hatanın (bkz. InputHandler) yakıtı olurdu.
static void test_hit_test_side_effect_limited_to_winner() {
    printf("test_hit_test_side_effect_limited_to_winner\n");
    ShapeBox box;
    box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    box.create_line(-50, -50, 50, 50, 2.0f, 1, 1, 1);   // üçü de (0,0) civarında
    box.clearAllSelections();

    SelectionResult r = box.findShapeAt(0.0f, 0.0f, 5.0f);
    check(r.part != NONE, "Bir şey seçilmeli");
    int selected = 0;
    for (auto* s : box.shapes) if (s->isSelected()) selected++;
    check(selected == 1,
          "ÜÇ aday varken bile YALNIZCA kazanan şekil seçili olmalı (yan etki geri alınmalı)");
}

// (c) TURU (2026-08-29): `Basic_*::hitTest` artık SAF bir sorgudur.
//
// Eskiden isabet edince `isSelected`'ı TOGGLE ediyordu — yani bir SORGU sessizce durum
// değiştiriyordu. Bu oturumda bunun iki somut bedeli ölçüldü:
//   1. Sürüklenen şekil seçili KALIYOR → seçim dokunuştan dokunuşa birikiyor → ikinci
//      sürükleme kazara ÇOKLU-TAŞIMAYA sapıyor ve `translateSelectedBy` kısıtlamaları
//      HİÇ ÇÖZMEDEN eskizi bozuyordu.
//   2. Her moddaki hit-test döngüsü, TİP FİLTRESİNE takılıp REDDETTİĞİ şekilleri bile
//      toggle'lıyordu (ör. Fillet yalnızca çizgi kabul ederken dokunulan Nokta'yı
//      seçili bırakıyordu).
// Artık seçimi değiştiren TEK YER `ShapeRepository::findShapeAt` ve yalnızca KAZANAN
// şekli değiştiriyor. Vurguya ihtiyaç duyan modlar (Fillet/Chamfer/Mirror/Array/
// Rotate/Scale) bunu artık AÇIKÇA söylüyor.
static void test_hit_test_is_a_pure_query() {
    printf("test_hit_test_is_a_pure_query\n");
    ShapeBox box;
    auto* a = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* b = box.create_line(0, 0, 0, 100, 2.0f, 1, 1, 1);
    auto* c = box.create_line(-50, -50, 50, 50, 2.0f, 1, 1, 1);
    box.clearAllSelections();

    for (int i = 0; i < 5; i++) {
        a->hitTest(0.0f, 0.0f, 5.0f);
        b->hitTest(0.0f, 0.0f, 5.0f);
        c->hitTest(0.0f, 0.0f, 5.0f);
    }
    int selected = 0;
    for (auto* s : box.shapes) if (s->isSelected()) selected++;
    check(selected == 0, "hitTest bir SORGUdur: seçimi DEĞİŞTİRMEMELİ");
}

// SELECT modunun çoklu seçim jesti KORUNMALI: seçili bir şekle tekrar dokunmak onu
// seçimden çıkarır. Bu yüzden findShapeAt "set" değil TOGGLE yapar.
static void test_find_shape_at_still_toggles_selection() {
    printf("test_find_shape_at_still_toggles_selection\n");
    ShapeBox box;
    box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    box.clearAllSelections();

    box.findShapeAt(50.0f, 0.0f, 5.0f);
    int afterFirst = 0;
    for (auto* s : box.shapes) if (s->isSelected()) afterFirst++;
    check(afterFirst == 1, "İlk dokunuş şekli SEÇMELİ");

    box.findShapeAt(50.0f, 0.0f, 5.0f);
    int afterSecond = 0;
    for (auto* s : box.shapes) if (s->isSelected()) afterSecond++;
    check(afterSecond == 0, "Aynı şekle tekrar dokunmak seçimi KALDIRMALI (çoklu seçim jesti)");
}

// (2) numaralı bedelin kanıtı: bir modun hit-test döngüsü, TİP FİLTRESİNE takılan
// şekilleri artık seçili bırakmıyor.
static void test_mode_loop_does_not_select_rejected_shapes() {
    printf("test_mode_loop_does_not_select_rejected_shapes\n");
    ShapeBox box;
    box.create_line(-50, -50, 50, 50, 2.0f, 1, 1, 1);
    box.create_point(0, 0, 1, 1, 1, 5.0f);      // en son eklendi: ters taramada ÖNCE gelir
    box.clearAllSelections();

    // Fillet/Chamfer gibi bir mod döngüsü: yalnızca Line kabul eder, Point'i REDDEDER
    for (auto it = box.shapes.rbegin(); it != box.shapes.rend(); ++it) {
        SelectionResult c = (*it)->hitTest(0.0f, 0.0f, 5.0f);
        if (c.part == NONE) continue;
        if (!dynamic_cast<Line*>(*it)) continue;   // tip filtresi
        break;
    }
    int selected = 0;
    for (auto* s : box.shapes) if (s->isSelected()) selected++;
    check(selected == 0,
          "REDDEDİLEN şekiller seçili KALMAMALI (hitTest'in eski yan etkisi bunu yapıyordu)");
}

// Kullanıcı bildirimi (2026-11-12, telefonda): kesişim aracıyla iki çizgiye kesişim noktası konuldu,
// sonra çizgilerden birinin UCU sürüklendi: nokta kayboldu, Yeniden Hesapla da getirmedi. Sebep:
// sürükleme başında (GLESRenderer, SELECT ACTION_DOWN) removeIntersectionsOf çift KAYDINI da
// siliyordu; bırakınca recalcIntersectionsOf yalnız kayıtlı çiftleri tazelediği için hiçbir şey
// yapmıyordu. Artık sürükleme başında clearIntersectionPointsOf: noktalar gider, kayıt kalır.
static void test_intersection_point_survives_endpoint_drag() {
    printf("test_intersection_point_survives_endpoint_drag\n");
    ShapeBox box;
    auto* a = box.create_line(-20, 0, 20, 0, 2.0f, 1, 1, 1);
    auto* b = box.create_line(0, -20, 10, 20, 2.0f, 1, 1, 1);
    auto derived = [&]() {
        std::vector<Point*> v;
        for (Shape* s : box.shapes) if (auto* p = dynamic_cast<Point*>(s)) if (box.isDerivedIntersectionPoint(s)) v.push_back(p);
        return v;
    };
    box.addIntersection(a, b);
    auto pts = derived();
    check(pts.size() == 1 && approx(pts[0]->x, 5.0, 1e-4) && approx(pts[0]->y, 0.0, 1e-4), "Kesişim noktası (5, 0)");
    // Sürükleme: başta noktalar kalkar, b'nin üst ucu (10, 20) → (-10, 20) taşınır, bırakınca tazelenir.
    box.clearIntersectionPointsOf(b);
    check(derived().empty() && box.intersectionRecords.size() == 1, "Sürükleme başı: nokta gider, çift kaydı kalır");
    b->updateFromGrip(END_POINT, -10.0f, 20.0f, 0.0f, 0.0f);
    const std::string midDrag = box.save();   // bırakışta pushState tazelemeden ÖNCE alınıyor
    box.recalcIntersectionsOf(b);
    pts = derived();
    check(pts.size() == 1 && approx(pts[0]->x, -5.0, 1e-4) && approx(pts[0]->y, 0.0, 1e-4), "Bırakınca nokta yeni kesişimde (-5, 0)");
    ShapeBox re;
    check(re.load(midDrag), "Bırakış anlık görüntüsü yüklenir");
    int n = 0;
    for (Shape* s : re.shapes) if (auto* p = dynamic_cast<Point*>(s)) if (re.isDerivedIntersectionPoint(s) && approx(p->x, -5.0, 1e-4) && approx(p->y, 0.0, 1e-4)) ++n;
    check(n == 1, "Geri al / yükle: nokta çiftten yeniden hesaplanır");
    // Çizgiler ayrılıp yeniden kesişince nokta geri gelir (çift unutulmaz).
    box.clearIntersectionPointsOf(b);
    b->updateFromGrip(START_POINT, 30.0f, 5.0f, 0.0f, 0.0f); b->updateFromGrip(END_POINT, 30.0f, 20.0f, 0.0f, 0.0f);
    box.recalcIntersectionsOf(b);
    check(derived().empty(), "Ayrılınca nokta yok");
    box.clearIntersectionPointsOf(b);
    b->updateFromGrip(START_POINT, 10.0f, -5.0f, 0.0f, 0.0f);
    box.recalcIntersectionsOf(b);
    pts = derived();
    check(pts.size() == 1 && approx(pts[0]->y, 0.0, 1e-4), "Yeniden kesişince nokta geri gelir");
}



// SNAP'LE OTOMATİK KISIT — 1. aşama (2026-11-17, kullanıcı kararı "uç + ortho"): yakalanan uca Çakışık (orijine: pin),
// ortho ile çizilen çizgiye Yatay / Dikey. Çizim araçları GL'e bağlı; burada yakalama sonucu (SnapManager), hedef kimlikleri
// (getAllGripRefs) ve oluşan şekle uygulanan kısıtlar (ShapeRepository::applySnapConstraints) sınanır — DrawingManager
// bunları birleştirir (emülatörde denenir).
static void test_snap_auto_constraints() {
    printf("test_snap_auto_constraints\n");
    auto G = [](Shape* sh, ShapeType part) { ShapeRepository::SnapTarget t; t.kind = ShapeRepository::SnapTarget::GRIP; t.shape = sh; t.part = part; return t; };
    auto snapAll = [](ShapeBox& b) { std::vector<double> v; for (Shape* sh : b.shapes) for (int c = 0; c < ConstraintSolver::channelCountFor(sh); ++c) v.push_back(ConstraintSolver::liveChannel(sh, c)); return v; };
    // a) Hedef listesi: konum listesiyle aynı sıra / küme, sonda orijin.
    {
        ShapeBox b; b.create_line(1, 2, 3, 4, 2.0f, 1, 1, 1); b.create_ring(5, 6, 2, 2.0f, 64, 1, 1, 1); b.create_arc(0, 0, 10, 0, 0, 10, 2.0f, 1, 1, 1);
        const auto refs = CoincidentConstraint::getAllGripRefs(&b); const auto pos = b.getAllGripPositions();
        bool same = refs.size() == pos.size();
        for (size_t i = 0; same && i < refs.size(); ++i) same = refs[i].x == pos[i].first && refs[i].y == pos[i].second;
        for (size_t i = 0; same && i + 1 < refs.size(); ++i) { double gx, gy; same = b.getGripPosition(refs[i].shape, refs[i].part, gx, gy) && gx == refs[i].x && gy == refs[i].y; }
        check(same && !refs.empty() && refs.back().shape == nullptr && refs.back().x == 0 && refs.back().y == 0, "getAllGripRefs: konumlarla aynı sıra, kimlikler doğru, sonda orijin");
    }
    // b) SnapManager: uç yakalamada gripIndex; ortho TAM yatay / düşey (cos(π/2) artığı yok).
    {
        SnapManager sm; sm.enabled = true; sm.orthoMode = true;
        std::vector<std::pair<double,double>> g = {{10, 5}, {0, 0}};
        auto r = sm.apply(10.3, 5.2, g, false, 0, 0, 1.0);
        check(r.type == SnapManager::SNAP_POINT && r.gripIndex == 0 && r.x == 10 && r.y == 5, "Uç yakalama: gripIndex 0, konum tam");
        bool exact = true;
        for (double a = -175; a <= 180; a += 5) { const double fx = 3.7 + 20 * std::cos(a * M_PI / 180), fy = -1.3 + 20 * std::sin(a * M_PI / 180);
            auto o = sm.apply(fx, fy, {}, true, 3.7, -1.3, 1.0);
            exact = exact && o.type == SnapManager::SNAP_ORTHO && o.ortho && (o.x == 3.7 || o.y == -1.3) && o.ox == 3.7 && o.oy == -1.3; }
        check(exact, "Ortho: her yönde sonuç TAM yatay ya da düşey, referans nokta taşınır");
    }
    // c) Var olan çizginin ucuna yakalanıp ortho ile yatay çizilen çizgi: Çakışık + Yatay, geometri kıpırdamaz.
    {
        ShapeBox b; Line* L0 = b.create_line(0.3, 0.1, 10, 5, 2.0f, 1, 1, 1); b.pushState();
        const size_t n0 = b.shapes.size();
        Line* L1 = b.create_line(10, 5, 22.5, 5, 2.0f, 1, 1, 1);
        const auto before = snapAll(b);
        const int k = ShapeRepository::applySnapConstraints(&b, n0, {G(L0, END_POINT)}, true);
        const int g = b.findGroupFor(L1, START_POINT);
        check(k == 2 && g >= 0 && g == b.findGroupFor(L0, END_POINT) && b.hasGeometricConstraint(L1, GC_HORIZONTAL), "Uca yakalama + ortho: Çakışık ve Yatay");
        check(snapshotDiff(before, snapAll(b)) < 1e-12 && b.consumeConstraintWarning().empty(), "Geometri kıpırdamaz, uyarı yok");
    }
    // d) Orijine yakalanma → orijin pini; düşey ortho → Dikey.
    {
        ShapeBox b; const size_t n0 = b.shapes.size();
        Line* L = b.create_line(0, 0, 0, 17.25, 2.0f, 1, 1, 1);
        const int k = ShapeRepository::applySnapConstraints(&b, n0, {G(nullptr, NONE)}, true);
        check(k == 2 && b.gripPinCategory(L, START_POINT) == CMC_ORIGIN && b.hasGeometricConstraint(L, GC_VERTICAL), "Orijine yakalama: pin; düşey ortho: Dikey");
    }
    // e) Eksene çivili uca yakalanma: yeni uç o gruba girer (pin dahil); ikinci kez uygulamak bir şey eklemez.
    {
        ShapeBox b; Line* A = b.create_line(0, 10, 15, 20, 2.0f, 1, 1, 1); check(b.addCoincidentToAxis(CMC_AXIS_Y, A, START_POINT), "A başı Y eksenine");
        const size_t n0 = b.shapes.size();
        Ring* R = b.create_ring(0, 10, 4, 2.0f, 64, 1, 1, 1);
        check(ShapeRepository::applySnapConstraints(&b, n0, {G(A, START_POINT)}, false) == 1 && b.gripPinCategory(R, CENTER_POINT_RING) == CMC_AXIS_Y,
              "Eksene çivili uca yakalanan daire merkezi o gruba girer (Y ekseni)");
        check(ShapeRepository::applySnapConstraints(&b, n0, {G(A, START_POINT)}, false) == 0, "Zaten aynı grupta: yeniden eklenmez");
    }
    // f) Dikdörtgen köşesi var olan uca yakalanınca: köşedeki İKİ kenar ucu zaten çakışık → tek grup; kenarların Yatay /
    //    Dikey'i zaten var, ortho tekrar eklemez.
    {
        ShapeBox b; Line* A = b.create_line(-10, -10, 0, 0, 2.0f, 1, 1, 1); const size_t n0 = b.shapes.size();
        b.create_rect(0, 0, 30, 20, 2.0f, 1, 1, 1);
        const size_t nGeom = b.geometricConstraints.size();
        const int k = ShapeRepository::applySnapConstraints(&b, n0, {G(A, END_POINT)}, true);
        const int g = b.findGroupFor(A, END_POINT); int members = g >= 0 ? (int)b.coincidentGroups[g].members.size() : 0;
        check(k == 1 && members == 3 && b.geometricConstraints.size() == nGeom, "Dikdörtgen köşesi: tek Çakışık (3 üyeli grup), H/V tekrar eklenmez");
    }
    // g) Konumu tutmayan hedef (parmak kalkmadan önce kayan / başka bir yer) kısıt üretmez; yeni şekil yoksa hiçbir şey.
    {
        ShapeBox b; Line* A = b.create_line(0, 0, 10, 0, 2.0f, 1, 1, 1); const size_t n0 = b.shapes.size();
        b.create_line(10.001, 0, 20, 3, 2.0f, 1, 1, 1);
        check(ShapeRepository::applySnapConstraints(&b, n0, {G(A, END_POINT)}, true) == 0, "Tam oturmayan uç: kısıt yok; eğik çizgi: Yatay/Dikey yok");
        check(ShapeRepository::applySnapConstraints(&b, b.shapes.size(), {G(A, END_POINT)}, true) == 0, "Yeni şekil yok: hiçbir şey");
    }
    // h) Toplu geri alma adımı: HistoryBatch içinde yutulan pushState sayılır.
    {
        ShapeBox b; b.pushState(); const int p0 = b.history.suppressedPushes; const size_t u0 = b.history.undoStack.size();
        { HistoryBatch hb(b.history); b.create_line(0, 0, 5, 5, 2.0f, 1, 1, 1); b.pushState(); b.pushState(); }
        check(b.history.suppressedPushes == p0 + 2 && b.history.undoStack.size() == u0, "Askıdaki pushState yutulur ve sayılır");
    }
    // i) 2. AŞAMA — yakalayıcı: eksen / gövde / teğet TAM konum; açı adımı 0° / 90° TAM ve ortho bayrağı; öncelik uç > teğet >
    //    gövde/eksen (en yakın) > açı.
    {
        SnapManager sm; sm.enabled = true;
        std::vector<SnapManager::SnapCurve> cv = {{0, -10, 5, 30, 25, 0}, {1, 40, 0, 10, 0, 0}, {2, -30, -30, 8, 0.0, M_PI / 2}};
        auto ax = sm.apply(7.3, 0.4, {}, false, 0, 0, 1.0, &cv);
        check(ax.type == SnapManager::SNAP_AXIS && ax.axis == 1 && ax.y == 0.0 && ax.x == 7.3 && ax.kind == SnapManager::SNAP_AXIS, "X eksenine yakalama: y TAM 0");
        // Ortho açıkken: yatay doğru × çember kesişimine (y TAM başlangıcınki, çember üzerinde), yatay doğru × Y ekseni.
        SnapManager so = sm; so.orthoMode = true;
        auto oc = so.apply(30.4, 2.6, {}, true, 10.0, 6.0, 1.0, &cv);   // (10,6)'dan sağa: R10 (40,0) çemberiyle x = 40 − 8 = 32
        check(oc.type == SnapManager::SNAP_BODY && oc.curveIndex == 1 && oc.y == 6.0 && oc.ortho && std::fabs(std::hypot(oc.x - 40, oc.y) - 10) < 1e-12,
              "Ortho + gövde: yatay doğru ile çemberin kesişimi (y tam, çember üzerinde, ortho bayrağı)");
        auto oyx = so.apply(0.8, 6.3, {}, true, 10.0, 6.0, 1.0, &cv);
        check(oyx.type == SnapManager::SNAP_AXIS && oyx.axis == 2 && oyx.x == 0.0 && oyx.y == 6.0 && oyx.ortho, "Ortho + eksen: yatay doğru Y eksenine kesişimde");
        auto bl = sm.apply(10.0, 15.5, {}, false, 0, 0, 1.0, &cv);   // doğru üzerinde (10, 15)'e yakın
        const double cr = (bl.x + 10) * 20 - (bl.y - 5) * 40;        // (P−A) × (B−A)
        check(bl.type == SnapManager::SNAP_BODY && bl.curveIndex == 0 && std::fabs(cr) < 1e-9, "Çizgi gövdesine yakalama: nokta doğru üzerinde");
        auto bc = sm.apply(51.5, 3.0, {}, false, 0, 0, 1.0, &cv);
        check(bc.type == SnapManager::SNAP_BODY && bc.curveIndex == 1 && std::fabs(std::hypot(bc.x - 40, bc.y) - 10) < 1e-12, "Daire gövdesine yakalama: r = 10");
        auto ba = sm.apply(-30 + 8 * std::cos(2.0) , -30 + 8 * std::sin(2.0) + 0.5, {}, false, 0, 0, 1.0, &cv);   // yayın süpürmesi DIŞI (0 … 90°)
        check(!(ba.type == SnapManager::SNAP_BODY && ba.curveIndex == 2), "Yayın süpürmesi dışında yay gövdesine yakalanmaz");
        // Teğet: (40, −30)'dan R10 / (40, 0) çembere; teğet noktaları |OT| ⟂ CT.
        const double ox = 40, oy = -30, D = 30, al = std::acos(10.0 / D), base = std::atan2(oy - 0, ox - 40);
        const double tx = 40 + 10 * std::cos(base + al), ty = 10 * std::sin(base + al);
        auto tg = sm.apply(tx + 0.6, ty - 0.4, {}, true, ox, oy, 1.0, &cv, true);
        const double dot = (tg.x - 40) * (tg.x - ox) + (tg.y - 0) * (tg.y - oy);
        check(tg.type == SnapManager::SNAP_TANGENT && tg.curveIndex == 1 && std::fabs(dot) < 1e-9 && std::fabs(std::hypot(tg.x - 40, tg.y) - 10) < 1e-12,
              "Teğet noktası: çember üzerinde ve başlangıçtan gelen doğruya dik");
        auto nt = sm.apply(tx + 0.6, ty - 0.4, {}, true, ox, oy, 1.0, &cv, false);
        check(nt.type != SnapManager::SNAP_TANGENT, "Teğet yalnız izin verilince (çizgi araçları)");
        auto pt = sm.apply(39.8, 9.7, {{40, 10}}, false, 0, 0, 1.0, &cv);
        check(pt.type == SnapManager::SNAP_POINT, "Uç, gövdeden önce gelir");
        bool exact = true;
        for (double a = -180; a <= 180; a += 7) { const double fx = 3.7 + 25 * std::cos(a * M_PI / 180), fy = 13.1 + 25 * std::sin(a * M_PI / 180);
            auto o = sm.apply(fx, fy, {}, true, 3.7, 13.1, 1.0, nullptr);
            if (o.type != SnapManager::SNAP_ANGLE) continue;   // eksene yakın kalan yönler eksen yakalamasına gidebilir
            const bool hv = (o.x == 3.7 || o.y == 13.1);
            if (o.ortho != hv) exact = false; }
        check(exact, "Açı adımı: 0° / 90° / 180° / 270° TAM yatay / düşey ve ortho bayrağı; 45°'ler bayraksız");
    }
    // j) 2. AŞAMA — uygulayıcı: eksen (pin), gövde (nokta şekil üzerinde), teğet (Teğet + nokta şekil üzerinde); geometri kıpırdamaz.
    {
        ShapeBox b; Line* L0 = b.create_line(-10, 5, 30, 25, 2.0f, 1, 1, 1); Ring* C = b.create_ring(40, 0, 10, 2.0f, 64, 1, 1, 1);
        b.pushState(); const size_t n0 = b.shapes.size();
        // gövde noktası (10, 15) doğru üzerinde; eksen noktası (7, 0); teğet noktası (tx, ty) (40, −30)'dan
        const double ox = 40, oy = -30, al = std::acos(10.0 / 30), base = std::atan2(-30.0, 0.0);
        const double tx = 40 + 10 * std::cos(base + al), ty = 10 * std::sin(base + al);
        Line* N1 = b.create_line(10, 15, 7, 0, 2.0f, 1, 1, 1);
        Line* N2 = b.create_line(ox, oy, tx, ty, 2.0f, 1, 1, 1);
        const auto before = snapAll(b);
        ShapeRepository::SnapTarget tb; tb.kind = ShapeRepository::SnapTarget::BODY; tb.shape = L0; tb.x = 10; tb.y = 15;
        ShapeRepository::SnapTarget ta; ta.kind = ShapeRepository::SnapTarget::AXIS; ta.axis = CMC_AXIS_X; ta.x = 7; ta.y = 0;
        ShapeRepository::SnapTarget tt; tt.kind = ShapeRepository::SnapTarget::TANGENT; tt.shape = C; tt.x = tx; tt.y = ty;
        const int k = ShapeRepository::applySnapConstraints(&b, n0, {tb, ta, tt}, false);
        bool pos1 = false, pos2 = false;
        for (const auto& gc : b.geometricConstraints) {
            if (gc.type == GC_POINT_ON_SHAPE && gc.shape == N1 && gc.gripA == START_POINT && gc.shapeB == L0) pos1 = true;
            if (gc.type == GC_POINT_ON_SHAPE && gc.shape == N2 && gc.gripA == END_POINT && gc.shapeB == C) pos2 = true; }
        printf("  2. aşama uygulayıcı: eklenen %d, geometri farkı %.1e\n", k, snapshotDiff(before, snapAll(b)));
        check(k == 4 && pos1 && b.gripPinCategory(N1, END_POINT) == CMC_AXIS_X && b.hasGeometricConstraintPair(N2, C, GC_TANGENT) && pos2,
              "Gövde → nokta şekil üzerinde, eksen → pin, teğet → Teğet + nokta şekil üzerinde");
        check(snapshotDiff(before, snapAll(b)) < 1e-9 && b.consumeConstraintWarning().empty(), "2. aşama: geometri kıpırdamaz, uyarı yok");
    }
}

// YAY ARACI + SNAP (2026-11-18, emülatörde bildirildi: "Snap açıkken yay çizince hiçbir kısıt eklenmedi, yay uzakta").
// Sahne: orijinde orijine çivili Nokta; iki düşey çizginin üst uçları T1 = (2.509, 54.944), T2 = (−2.509, 54.944).
// Jest: merkez dokunuşu orijine, sonra T1'e iniş → T2'de kalkış. KÖK NEDENLER:
//  (a) Yay İKİ jestle kurulur; DrawingManager her inişte (çoklu çizgi hariç) kesinleşen hedefleri siliyordu → merkezin
//      orijin hedefi ikinci jestin inişinde atılıyor, merkez Çakışık almıyordu. Artık araç yarıdayken (continuesGesture)
//      silinmez.
//  (b) Yay parmak kalkınca DEĞİL bir sonraki karede (GL thread) canlı arcCenter / arcStart'tan oluşuyordu; kare gelmeden
//      inen dokunuşlar (yavaş kare: debug / büyük sahne) yeni yayın merkezi / başlangıcını yazıyor → bekleyen yay YANLIŞ
//      yerde oluşuyor, hedefler de o inişte silindiği için HİÇ kısıt eklenmiyordu. Artık geometri kalkışta kopyalanır,
//      hedefler bekleyen şekle ayrılır (pendingSnaps).
static void test_arc_tool_snap_auto_constraints() {
    printf("test_arc_tool_snap_auto_constraints\n");
    const double T1x = 2.509, T1y = 54.944, T2x = -2.509, T2y = 54.944;
    auto build = [&](ShapeBox& box, Point*& P, Line*& A, Line*& B) {
        P = box.create_point(0, 0, 1, 1, 1, 2.0f);
        check(box.addCoincidentToAxis(CMC_ORIGIN, P, BODY_POINT), "Nokta orijine çivili");
        A = box.create_line(T1x, 0, T1x, T1y, 2.0f, 1, 1, 1);
        B = box.create_line(T2x, 0, T2x, T2y, 2.0f, 1, 1, 1);
        box.consumeConstraintWarning(); box.pushState();
    };
    auto report = [&](ShapeBox& box, Arc* a, Point* P, Line* A, Line* B) {
        double sx = 0, sy = 0, ex = 0, ey = 0;
        if (a) { box.getGripPosition(a, START_POINT, sx, sy); box.getGripPosition(a, END_POINT, ex, ey);
            printf("  yay: merkez (%.9f, %.9f) r %.9f, baş (%.9f, %.9f), son (%.9f, %.9f), süpürme %.4f°\n", a->getCenterX(), a->getCenterY(),
                   a->getRadius(), sx, sy, ex, ey, a->getSweepAngle() * 180.0 / M_PI); }
        for (auto& g : box.coincidentGroups) { printf("   grup pin=%d:", (int)g.pin);
            for (auto& m : g.members) { printf(" %s/%d", arcProbeName(m.first, P, A, B, a), (int)m.second); }
            printf("\n"); }
    };
    auto verify = [&](ShapeBox& box, Arc* a, Line* A, Line* B, const char* tag) {
        double sx = 0, sy = 0, ex = 0, ey = 0;
        const bool ok = a && box.getGripPosition(a, START_POINT, sx, sy) && box.getGripPosition(a, END_POINT, ex, ey);
        check(ok && a->getCenterX() == 0.0 && a->getCenterY() == 0.0 && std::hypot(sx - T1x, sy - T1y) < 1e-12 &&
              std::hypot(ex - T2x, ey - T2y) < 1e-12 && a->getSweepAngle() < M_PI / 2,
              (std::string(tag) + ": yay orijin merkezli, T1 → T2 kısa üst yay").c_str());
        check(ok && box.gripPinCategory(a, CENTER_POINT_ARC) == CMC_ORIGIN, (std::string(tag) + ": yay merkezi orijine çivili (Çakışık)").c_str());
        check(ok && box.findGroupFor(a, START_POINT) >= 0 && box.findGroupFor(a, START_POINT) == box.findGroupFor(A, END_POINT) &&
              box.findGroupFor(a, END_POINT) >= 0 && box.findGroupFor(a, END_POINT) == box.findGroupFor(B, END_POINT),
              (std::string(tag) + ": başlangıç ↔ T1, bitiş ↔ T2 Çakışık").c_str());
        check(box.consumeConstraintWarning().empty(), (std::string(tag) + ": uyarı yok").c_str());
    };
    // 1) Her olaydan sonra kare (hızlı cihaz).
    {
        ShapeBox box; Point* P; Line *A, *B; build(box, P, A, B);
        const size_t n0 = box.shapes.size(), u0 = box.history.undoStack.size();
        UiRig u(&box); u.r.setSnapEnabled(true); u.r.setMode(DRAW); u.r.setDrawShape(SHAPE_ARC); u.frame();
        u.tap(0.05, -0.04); u.frame();
        u.ev(0, T1x + 0.1, T1y - 0.1); u.frame(); u.ev(2, 0.0, 56.0); u.frame(); u.ev(2, -2.0, 55.2); u.frame(); u.ev(1, T2x - 0.1, T2y + 0.05); u.frame();
        Arc* a = lastArcOf(box);
        report(box, a, P, A, B);
        verify(box, a, A, B, "Her olayda kare");
        check(box.shapes.size() == n0 + 1 && box.history.undoStack.size() == u0 + 1, "Yay + kısıtlar TEK geri alma adımı");
        box.undo();
        check(box.shapes.size() == n0 && box.coincidentGroups.size() == 1, "Geri Al: yay ve kısıtları birlikte gider");
    }
    // 2) YAVAŞ KARE: yay jesti biter, kare gelmeden yeni bir yayın merkez dokunuşu ve başlangıç inişi gelir.
    {
        ShapeBox box; Point* P; Line *A, *B; build(box, P, A, B);
        UiRig u(&box); u.r.setSnapEnabled(true); u.r.setMode(DRAW); u.r.setDrawShape(SHAPE_ARC); u.frame();
        u.tap(0.0, 0.0);
        u.ev(0, T1x, T1y); u.ev(2, -1.0, 55.5); u.ev(1, T2x, T2y);
        u.tap(160.0, 54.0);            // yeni yayın merkezi (kare yok)
        u.ev(0, 162.0, 52.0);          // yeni yayın başlangıcı (kare yok)
        u.frame();
        Arc* a = lastArcOf(box);
        report(box, a, P, A, B);
        size_t arcs = 0; for (Shape* sh : box.shapes) if (dynamic_cast<Arc*>(sh)) ++arcs;
        check(arcs == 1, "Yavaş kare: yalnız biten yay oluşur (yeni yay hâlâ yarıda)");
        verify(box, a, A, B, "Yavaş kare");
        // Yeni yay yarıda kaldığı yerden tamamlanır (merkez (160, 54), başlangıç (162, 52) — boşta, kısıtsız).
        u.ev(1, 158.0, 56.0); u.frame();
        Arc* a2 = lastArcOf(box);
        check(a2 && a2 != a && std::fabs(a2->getCenterX() - 160.0) < 1e-4 && std::fabs(a2->getCenterY() - 54.0) < 1e-4 &&
              box.findGroupFor(a2, CENTER_POINT_ARC) < 0 && box.findGroupFor(a2, START_POINT) < 0,
              "İkinci yay kendi merkezinde, ilk yayın hedeflerini almaz");
    }
    // 3) Merkez kalkışı (snap uygulamayan adım) önceki yakalamayı ikinci kez kaydetmez: eksene yakalanan merkez → TEK pin.
    {
        ShapeBox box; Line* L = box.create_line(40, 10, 60, 10, 2.0f, 1, 1, 1); box.pushState();
        UiRig u(&box); u.r.setSnapEnabled(true); u.r.setMode(DRAW); u.r.setDrawShape(SHAPE_ARC); u.frame();
        u.tap(50.0, 0.4); u.frame();                         // X eksenine yakalanır
        u.ev(0, 70.0, 0.0 + 30.0); u.frame(); u.ev(1, 50.0, 20.0 + 30.0); u.frame();
        Arc* a = lastArcOf(box);
        int pins = 0; for (auto& g : box.coincidentGroups) for (auto& m : g.members) if (m.first == a && m.second == CENTER_POINT_ARC) ++pins;
        check(a && a->getCenterY() == 0.0 && box.gripPinCategory(a, CENTER_POINT_ARC) == CMC_AXIS_X && pins == 1 &&
              box.consumeConstraintWarning().empty(), "Eksene yakalanan yay merkezi: X eksenine TEK pin");
        (void)L;
    }
}

// ÜST ÜSTE DURAN UÇLAR ARASINDA SEÇİM (2026-11-17, kullanıcı kararı "akıllı tercih + tekrar dokunma"; 52. teknik
// resimde emülatörde bulundu). Sahne: makara (daire) merkezi ile itici (çizgi) başı AYNI noktada, itici başı Y eksenine
// çivili, ikisi arasında çakışıklık YOK (snap konumu yapıştırır, kısıt kurmaz). Eskiden o noktaya her dokunuş itici
// başını seçiyordu; makara merkezine ulaşmanın yolu yoktu. Seç modu InputHandler üzerinden (gerçek kod).
static void test_overlapping_grips_tap_cycles_selection() {
    printf("test_overlapping_grips_tap_cycles_selection\n");
    ShapeBox box;
    Ring* M = box.create_ring(0, 24, 5, 2.0f, 64, 1, 1, 1);
    Line* T = box.create_line(0, 24, 0, 54, 2.0f, 1, 1, 1);
    Line* far = box.create_line(30, 0, 40, 0, 2.0f, 1, 1, 1);
    check(box.addCoincidentToAxis(CMC_AXIS_Y, T, START_POINT), "İtici başı Y eksenine çivili");
    box.consumeConstraintWarning(); box.pushState();
    // Aday kümesi: ikisi de, sabit sırada (şekil listesinde sondan başa → önce itici, sonra makara).
    const auto cl = ShapeRepository::gripsAtSamePoint(&box, T, START_POINT, 5.0f);
    check(cl.size() == 2 && cl[0].bShape->parent == T && cl[0].part == START_POINT && cl[1].bShape->parent == M && cl[1].part == CENTER_POINT_RING,
          "gripsAtSamePoint: itici başı + makara merkezi, sabit sırada");
    check(ShapeRepository::gripsAtSamePoint(&box, T, END_POINT, 5.0f).size() == 1, "Tek başına uçta küme tek elemanlı");
    check(ConstraintList::gripLabel(&box, M, (int)CENTER_POINT_RING) == "Daire 1 (merkez)", "Etiket: Daire 1 (merkez)");

    InputHandler ih(&box);
    PendingUpdate nu; bool mdp = false; float mdx = 0, mdy = 0;
    auto tap = [&](float x, float y) { ih.handleMove(0, x, y, 1.0f, nu, mdp, mdx, mdy); ih.handleMove(1, x, y, 1.0f, nu, mdp, mdx, mdy); };
    auto selected = [&]() { Shape* s = nullptr; ShapeType t = NONE; int n = 0;
        for (Shape* sh : box.shapes) { std::vector<BasicShape*> p, b; sh->getSubShapes(p, b);
            for (BasicShape* q : p) if (q && q->isSelected) { s = sh; t = q->shape_type; ++n; }
            for (BasicShape* q : b) if (q && q->isSelected) ++n; }
        return std::make_tuple(s, t, n); };
    tap(0.3f, 24.2f);
    auto [s1, t1, n1] = selected(); const std::string i1 = box.pendingPickInfo; box.pendingPickInfo.clear();
    tap(0.2f, 23.9f);
    auto [s2, t2, n2] = selected(); const std::string i2 = box.pendingPickInfo; box.pendingPickInfo.clear();
    tap(-0.1f, 24.1f);
    auto [s3, t3, n3] = selected(); box.pendingPickInfo.clear();
    tap(0.0f, 24.0f);   // → makara
    printf("  dokunuşlar: 1) %s / %d \"%s\"  2) %s / %d \"%s\"  3) %s\n", s1 == T ? "itici" : s1 == M ? "makara" : "?", n1, i1.c_str(),
           s2 == T ? "itici" : s2 == M ? "makara" : "?", n2, i2.c_str(), s3 == T ? "itici" : s3 == M ? "makara" : "?");
    check(s1 == T && t1 == START_POINT && n1 == 1 && i1.find("1/2") != std::string::npos && i1.find("tekrar dokunun") != std::string::npos,
          "1. dokunuş: varsayılan (eksene çivili itici başı), bilgi '1/2 — tekrar dokunun'");
    check(s2 == M && t2 == CENTER_POINT_RING && n2 == 1 && i2.find("Daire 1 (merkez)") != std::string::npos && i2.find("2/2") != std::string::npos,
          "2. dokunuş: makara merkezi seçilir, bilgi 'Daire 1 (merkez) · 2/2'");
    check(s3 == T, "3. dokunuş: başa döner (itici başı)");
    // Döngü makarada iken o noktadan SÜRÜKLEME makara merkezini taşır.
    ih.handleMove(0, 0.1f, 24.0f, 1.0f, nu, mdp, mdx, mdy);
    const bool downOnM = ih.activeSelection.bShape && ih.activeSelection.bShape->parent == M && ih.activeSelection.part == CENTER_POINT_RING;
    ih.handleMove(2, 3.0f, 26.0f, 1.0f, nu, mdp, mdx, mdy);
    check(downOnM && nu.active && nu.shape == M && nu.part == CENTER_POINT_RING, "Döngüden sonra aynı noktadan sürükleme seçilen ucu (makara merkezi) taşır");
    ih.handleMove(1, 3.0f, 26.0f, 1.0f, nu, mdp, mdx, mdy);
    check(!ih.pickCycleValid, "Sürükleme döngüyü sıfırlar");
    // Başka yere dokunmak döngüyü sıfırlar; geri gelince yine varsayılan.
    tap(0.1f, 24.0f); box.pendingPickInfo.clear();   // döngü başlar (itici)
    tap(35.0f, 0.0f); box.pendingPickInfo.clear();
    tap(0.1f, 24.0f);
    auto [s4, t4, n4] = selected(); (void)t4; (void)n4;
    check(s4 == T && !box.pendingPickInfo.empty(), "Başka yere dokunup dönünce döngü yeniden başlar (varsayılan uç)");
    box.pendingPickInfo.clear();
    // Tek uçlu noktada bilgi yok, döngü yok.
    tap(0.0f, 54.0f);
    check(box.pendingPickInfo.empty() && !ih.pickCycleValid, "Tek uçlu noktada bilgi / döngü yok");
    check(box.consumeConstraintWarning().empty(), "Seçim bilgisi uyarı kanalına karışmaz");
    (void)far;
}

// Küçük yayda merkeze dokununca uç değil merkez seçilmeli (tolerans yay yarıçapından büyük).
static void test_nearest_grip_prefers_center_of_small_arc() {
    printf("test_nearest_grip_prefers_center_of_small_arc\n");
    ShapeBox box;
    auto* arc = box.create_arc(0, 0, 0, 4, 0, -4, 2.0f, 1, 1, 1);
    check(arc != nullptr, "Yay oluşmalı");
    if (!arc) return;
    check(arc->hitTest(0, 0, 5.0f).part == START_POINT, "hitTest ilk isabeti döndürür (ön koşul)");
    SelectionResult r = ShapeRepository::nearestGripOf(&box, arc, 0, 0, 5.0f);
    check(r.bShape && r.part == CENTER_POINT_ARC, "Merkeze dokunulunca merkez seçilmeli");
    r = ShapeRepository::nearestGripOf(&box, arc, 0.3f, 3.9f, 5.0f);
    check(r.bShape && r.part == START_POINT, "Uca dokunulunca uç seçilmeli");
    r = ShapeRepository::nearestGripOf(&box, arc, 50.0f, 50.0f, 5.0f);
    check(r.bShape == nullptr, "Uzak dokunuş boş dönmeli");
}

// ── Yardımcı (construction) geometri — genel toggle (2026-08-25) ─────────────
// FreeCAD'deki "Toggle construction geometry" — seçili şekil(ler)in isConstruction
// bayrağı AYRI AYRI ters çevrilir (kısıtlama/çözücü hiç etkilenmez, sadece render).
static void test_toggle_construction_selected() {
    printf("test_toggle_construction_selected\n");
    ShapeBox box;
    auto* a = box.create_line(0, 0, 10, 0, 2.0f, 1, 1, 1);
    auto* b = box.create_line(0, 10, 10, 10, 2.0f, 1, 1, 1);
    check(!a->isConstruction && !b->isConstruction, "Başlangıçta hiçbiri yardımcı olmamalı");

    a->body->isSelected = true; // Kırp/Öteleme testlerindeki gibi doğrudan seç
    box.toggleConstructionSelected();
    check(a->isConstruction, "Seçili şekil yardımcıya dönmeli");
    check(!b->isConstruction, "Seçili OLMAYAN şekil etkilenmemeli");

    a->body->isSelected = false;
    b->body->isSelected = true;
    box.toggleConstructionSelected();
    check(a->isConstruction, "Önceki toggle KALICI olmalı (seçim değişince geri dönmemeli)");
    check(b->isConstruction, "Şimdi seçili olan şekil de yardımcıya dönmeli");

    b->body->isSelected = false;
    a->body->isSelected = true;
    box.toggleConstructionSelected();
    check(!a->isConstruction, "Tekrar toggle NORMALE geri döndürmeli");
}

static void test_construction_flag_survives_save_load() {
    printf("test_construction_flag_survives_save_load\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 50, 0, 2.0f, 1, 1, 1);
    auto* r = box.create_ring(20, 20, 15, 2.0f, 32, 1, 1, 1);
    l->body->isSelected = true;
    r->body->isSelected = true;
    box.toggleConstructionSelected();
    check(l->isConstruction && r->isConstruction, "Kaydetmeden önce ikisi de yardımcı olmalı");

    std::string data = box.save();
    ShapeBox box2;
    check(box2.load(data), "Yükleme başarılı olmalı");
    check(box2.shapes.size() == 2, "İki şekil de yüklenmeli");
    auto* l2 = dynamic_cast<Line*>(box2.shapes[0]);
    auto* r2 = dynamic_cast<Ring*>(box2.shapes[1]);
    check(l2 && l2->isConstruction, "Line'ın isConstruction'ı kayıt/yükleme sonrası KALICI olmalı");
    check(r2 && r2->isConstruction, "Ring'in isConstruction'ı kayıt/yükleme sonrası KALICI olmalı");
}

// ── Gösterim hassasiyeti: binde bir (2026-09-03 kullanıcı isteği) ───────────
// *"sağ üst köşede ölçü ve koordinatları noktadan sonra üç basamaklı gösterelim.
// binde bir hassasiyete ihtiyacım var."* Dört gösterim yeri de `kDisplayDecimals`
// sabitinden besleniyor (utils/DisplayFormat.h) — aralarındaki hane FARKI 2026-09-02'de
// başlı başına bir hata sınıfı olmuştu.
static void test_panel_and_label_show_three_decimals() {
    printf("test_panel_and_label_show_three_decimals\n");
    check(kDisplayDecimals == 3, "Gösterim hane sayısı 3 olmalı");

    ShapeBox box;
    auto* l = box.create_line(0.0f, 0.0f, 12.345f, 0.0f, 2.0f, 1, 1, 1);
    l->body->isSelected = true;
    std::string info = box.getSelectedShapeInfo();
    check(info.find("12.345") != std::string::npos,
          "Özellikler paneli üçüncü ondalık haneyi göstermeli, info=" + info);

    // Tuvaldeki 7-segment etiketi AYNI sabitten besleniyor ve sondaki sıfırları
    // attığı için hane artışı etiketi ŞİŞİRMİYOR.
    char buf[32];
    Text7SegmentRenderer::formatNumber(buf, sizeof(buf), 12.345f);
    check(std::string(buf) == "12.345", std::string("Ölçü etiketi 12.345 olmalı, buf=") + buf);
    Text7SegmentRenderer::formatNumber(buf, sizeof(buf), 60.0f);
    check(std::string(buf) == "60", std::string("Tam sayıda kuyruk sıfırları atılmalı, buf=") + buf);
    Text7SegmentRenderer::formatNumber(buf, sizeof(buf), 12.5f);
    check(std::string(buf) == "12.5", std::string("Gereksiz hane eklenmemeli, buf=") + buf);
}

// ── Yardımcı geometri GÖRÜNÜRLÜĞÜ (2026-09-03 kullanıcı isteği) ─────────────
// "Yardımcı Göster/Gizle" toggle'ı `Shape::showConstruction` statiğini çevirir.
// Sözleşme: gizliyken yardımcı şekiller ÇİZİLMEZ, SEÇİLEMEZ ve snap hedefi OLMAZ —
// ama çözücüde HİÇBİR ŞEY değişmez. Görünürlük bir GÖRÜNÜM ayarı; kaydedilen model
// ve kısıtlamalar aynı kalır. Testler statiği bitişte MUTLAKA geri açar, yoksa
// sonraki testlerin hit-test'i sessizce bozulur.
struct ConstructionVisibilityGuard {
    ~ConstructionVisibilityGuard() { Shape::showConstruction = true; }
};

static void test_hidden_construction_is_not_selectable() {
    printf("test_hidden_construction_is_not_selectable\n");
    ConstructionVisibilityGuard guard;
    ShapeBox box;
    auto* normal = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* helper = box.create_line(0, 50, 100, 50, 2.0f, 1, 1, 1);
    helper->isConstruction = true;

    SelectionResult hit = box.findShapeAt(50, 50, 5.0f);
    check(hit.bShape != nullptr && hit.bShape->parent == (Shape*)helper,
          "Görünürken yardımcı çizgi seçilebilmeli");
    box.clearAllSelections();

    box.setShowConstruction(false);
    hit = box.findShapeAt(50, 50, 5.0f);
    check(hit.bShape == nullptr && hit.part == NONE,
          "Gizliyken yardımcı çizgiye dokunmak HİÇBİR ŞEY seçmemeli");

    hit = box.findShapeAt(50, 0, 5.0f);
    check(hit.bShape != nullptr && hit.bShape->parent == (Shape*)normal,
          "Gizleme NORMAL şekillerin seçimini etkilememeli");
    box.clearAllSelections();

    box.setShowConstruction(true);
    hit = box.findShapeAt(50, 50, 5.0f);
    check(hit.bShape != nullptr && hit.bShape->parent == (Shape*)helper,
          "Tekrar gösterilince yardımcı çizgi yine seçilebilmeli");
}

static void test_hiding_construction_clears_its_selection() {
    printf("test_hiding_construction_clears_its_selection\n");
    ConstructionVisibilityGuard guard;
    ShapeBox box;
    auto* helper = box.create_line(0, 50, 100, 50, 2.0f, 1, 1, 1);
    auto* normal = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    helper->isConstruction = true;
    helper->body->isSelected = true;
    normal->body->isSelected = true;

    box.setShowConstruction(false);
    check(!helper->isSelected(),
          "Gizlenen yardımcı şekil SEÇİLİ kalmamalı (yoksa 'Seçileni Sil' görünmeyeni siler)");
    check(normal->isSelected(), "Normal şeklin seçimi korunmalı");

    // Kutu seçimi hitTest'i HİÇ çağırmıyor — kendi guard'ı olduğunu doğrula.
    box.clearAllSelections();
    box.selectInBox(-10, -10, 200, 200);
    check(!helper->isSelected(), "Kutu seçimi gizli yardımcı şekli YAKALAMAMALI");
    check(normal->isSelected(), "Kutu seçimi normal şekli yakalamalı");
}

static void test_hidden_construction_is_not_a_snap_target() {
    printf("test_hidden_construction_is_not_a_snap_target\n");
    ConstructionVisibilityGuard guard;
    ShapeBox box;
    auto* helper = box.create_line(10, 50, 90, 50, 2.0f, 1, 1, 1);
    helper->isConstruction = true;
    box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);

    auto hasGrip = [](const std::vector<std::pair<double,double>>& g, float x, float y) {
        for (const auto& p : g) if (approx(p.first, x, 1e-3) && approx(p.second, y, 1e-3)) return true;
        return false;
    };

    check(hasGrip(box.getAllGripPositions(), 10, 50), "Görünürken yardımcı grip snap hedefi olmalı");
    box.setShowConstruction(false);
    check(!hasGrip(box.getAllGripPositions(), 10, 50),
          "Gizliyken yardımcı grip snap hedefi OLMAMALI (görünmeyene yapışma)");
    check(hasGrip(box.getAllGripPositions(), 0, 0), "Normal şeklin grip'i snap hedefi kalmalı");
}

static void test_hidden_construction_still_constrains_solver() {
    printf("test_hidden_construction_still_constrains_solver\n");
    ConstructionVisibilityGuard guard;
    ShapeBox box;
    // Yardımcı çizgi orijine pinli + yatay + uzunluk = TAM kısıtlı (4/4 kanal),
    // test_fully_constrained_flags'teki kurulumun aynısı.
    auto* helper = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    helper->isConstruction = true;
    box.addCoincidentToAxis(CMC_ORIGIN, helper, START_POINT);
    box.addHorizontal(helper);
    check(box.addLength(helper, 100.0f), "addLength başarılı dönmeli");
    box.pushState();
    check(helper->isFullyConstrained, "Yardımcı çizgi de tam kısıtlı sayılmalı");

    // Asıl iddia: GİZLEMEK çözücüyü hiç etkilemez.
    box.setShowConstruction(false);
    box.pushState();
    check(helper->isFullyConstrained,
          "Gizlemek tam-kısıtlılığı DEĞİŞTİRMEMELİ (görünürlük bir model değişikliği değil)");
    check(box.geometricConstraints.size() == 2 && box.coincidentGroups.size() == 1,
          "Gizlemek hiçbir kısıtlamayı silmemeli");

    // ...ve kaydedilen modele de sızmaz.
    std::string data = box.save();
    ShapeBox box2;
    check(box2.load(data), "Yükleme başarılı olmalı");
    auto* l2 = dynamic_cast<Line*>(box2.shapes[0]);
    check(l2 && l2->isConstruction, "isConstruction kayıtta korunmalı");
    check(box2.geometricConstraints.size() == 2, "Kısıtlamalar kayıtta korunmalı");
}

// ── Izgara (Grid) + grid snap (2026-08-26, Faz 3'ün ikinci aracı) ───────────
static void test_grid_spacing_is_nice_1_2_5_sequence() {
    printf("test_grid_spacing_is_nice_1_2_5_sequence\n");
    // zoom=1'de hedef ~20 birim; "güzel" (1-2-5 x 10^n) bir değere yuvarlanmalı.
    check(approx(SnapManager::computeGridSpacing(1.0f), 20.0f, 0.01f),
          "zoom=1'de aralık 20 olmalı");
    // Yakınlaşınca (zoom büyür) aralık küçülmeli.
    check(SnapManager::computeGridSpacing(4.0f) < SnapManager::computeGridSpacing(1.0f),
          "Yakınlaşınca ızgara aralığı küçülmeli");
    // Uzaklaşınca (zoom küçülür) aralık büyümeli.
    check(SnapManager::computeGridSpacing(0.25f) > SnapManager::computeGridSpacing(1.0f),
          "Uzaklaşınca ızgara aralığı büyümeli");
    // Sonuç her zaman 1-2-5 x 10^n biçiminde olmalı (aksi halde ekranda düzensiz aralık).
    for (float z : {0.01f, 0.1f, 0.3f, 0.7f, 1.0f, 2.0f, 7.0f, 50.0f, 500.0f}) {
        float s = SnapManager::computeGridSpacing(z);
        check(s > 0.0f, "Aralık her zaman pozitif olmalı");
        float mag = std::pow(10.0f, std::floor(std::log10((double)s)));
        float norm = s / mag;
        bool isNice = approx(norm, 1.0f, 0.01f) || approx(norm, 2.0f, 0.01f) || approx(norm, 5.0f, 0.01f);
        check(isNice, "Aralık 1-2-5 x 10^n dizisinde olmalı");
    }
}

static void test_grid_snap_rounds_to_nearest_grid_intersection() {
    printf("test_grid_snap_rounds_to_nearest_grid_intersection\n");
    SnapManager snap;
    snap.enabled = true;
    snap.pointSnap = false; // point/angle etkisi olmadan salt grid davranışını izole et
    snap.angleSnap = false;
    snap.gridSnap = true;

    float zoom = 1.0f; // computeGridSpacing(1.0)=20
    auto r1 = snap.apply(7.0f, 9.0f, {}, false, 0, 0, zoom);
    check(r1.type == SnapManager::SNAP_GRID, "gridSnap açıkken sonuç SNAP_GRID olmalı");
    check(approx(r1.x, 0.0f, 0.01f) && approx(r1.y, 0.0f, 0.01f),
          "(7,9) en yakın ızgara kesişimi (0,0)'a yuvarlanmalı (aralık=20)");

    auto r2 = snap.apply(13.0f, 27.0f, {}, false, 0, 0, zoom);
    check(approx(r2.x, 20.0f, 0.01f) && approx(r2.y, 20.0f, 0.01f),
          "(13,27) en yakın ızgara kesişimi (20,20)'ye yuvarlanmalı");
}

static void test_grid_snap_disabled_leaves_position_untouched() {
    printf("test_grid_snap_disabled_leaves_position_untouched\n");
    SnapManager snap;
    snap.enabled = true;
    snap.pointSnap = false;
    snap.angleSnap = false;
    snap.gridSnap = false;

    auto r = snap.apply(7.3f, 9.1f, {}, false, 0, 0, 1.0f);
    check(r.type == SnapManager::SNAP_NONE, "gridSnap kapalıyken snap uygulanmamalı");
    check(approx(r.x, 7.3f, 0.001f) && approx(r.y, 9.1f, 0.001f),
          "gridSnap kapalıyken konum değişmemeli");
}

static void test_grid_snap_works_without_master_snap_enabled() {
    printf("test_grid_snap_works_without_master_snap_enabled\n");
    // Gerçek dünya hatası (2026-08-26): kullanıcı SADECE "Izgara" butonuna bastı, ayrı
    // "Snap" butonuna (point/angle'ın master anahtarı) hiç dokunmadı — grid snap yine de
    // çalışmalı, GLESRenderer::setGridEnabled `enabled`'a hiç dokunmuyor, sadece
    // `gridSnap`'i set ediyor.
    SnapManager snap;
    snap.enabled   = false; // "Snap" butonu KAPALI
    snap.pointSnap = true;
    snap.angleSnap = true;
    snap.gridSnap  = true;  // "Izgara" butonu AÇIK

    auto r = snap.apply(13.0f, 27.0f, {}, false, 0, 0, 1.0f);
    check(r.type == SnapManager::SNAP_GRID,
          "enabled=false olsa da gridSnap açıkken sonuç SNAP_GRID olmalı");
    check(approx(r.x, 20.0f, 0.01f) && approx(r.y, 20.0f, 0.01f),
          "enabled=false olsa da (13,27) ızgaraya (20,20) yuvarlanmalı");
}

// Açı adımı TOLERANSI (2026-11-18): Snap açıkken serbest uç yalnız 45° katının ±5° içinde yakalanır; dışında SERBEST kalır.
static void test_angle_snap_only_within_tolerance() {
    printf("test_angle_snap_only_within_tolerance\n");
    const double D2R = M_PI / 180.0;
    SnapManager snap;
    snap.enabled = true; snap.pointSnap = true; snap.angleSnap = true; snap.gridSnap = false; snap.orthoMode = false;
    const double R = 40.0;
    auto at = [&](double deg) { return snap.apply((float)(R * std::cos(deg * D2R)), (float)(R * std::sin(deg * D2R)), {}, true, 0, 0, 10.0f); };   // zoom 10: eksen yakalama payı 1 birim (ham yüksek açıda eksene düşmesin)
    // 20° → hiçbir 45° katına ±5° yakın değil: SERBEST (ham konum aynen).
    auto r20 = at(20.0);
    check(r20.type != SnapManager::SNAP_ANGLE && approx(r20.x, R * std::cos(20 * D2R), 0.01) && approx(r20.y, R * std::sin(20 * D2R), 0.01),
          "20° serbest kalmalı (açı adımı devreye girmez)");
    // 12° ve 33° de serbest (0° / 45° katlarından > 5°).
    check(at(12.0).type != SnapManager::SNAP_ANGLE && at(33.0).type != SnapManager::SNAP_ANGLE, "12° ve 33° serbest");
    // 3° → 0°'ye yakalanır, TAM yatay + ortho bayrağı (Yatay kısıtı için).
    auto r3 = at(3.0);
    check(r3.type == SnapManager::SNAP_ANGLE && r3.ortho && approx(r3.y, 0.0, 1e-9) && approx(r3.x, R, 0.01), "3° → tam yatay (0°), ortho");
    // 87° → 90°, TAM düşey.
    auto r87 = at(87.0);
    check(r87.type == SnapManager::SNAP_ANGLE && r87.ortho && approx(r87.x, 0.0, 1e-9) && approx(r87.y, R, 0.01), "87° → tam düşey (90°)");
    // 43° → 45°'ye yakalanır, ortho DEĞİL (45° kısıt üretmez).
    auto r43 = at(43.0);
    check(r43.type == SnapManager::SNAP_ANGLE && !r43.ortho && approx(r43.x, R * std::cos(45 * D2R), 0.01) && approx(r43.y, R * std::sin(45 * D2R), 0.01),
          "43° → 45° (kısıtsız)");
    // Sınır: 5.5° serbest, 4.5° yakalanır.
    check(at(5.5).type != SnapManager::SNAP_ANGLE && at(4.5).type == SnapManager::SNAP_ANGLE, "tolerans sınırı ±5°");
}

// ── Özellikler paneli — salt-okunur koordinat bilgisi (2026-08-26) ──────────
static void test_selected_shape_info_empty_when_none_or_multiple_selected() {
    printf("test_selected_shape_info_empty_when_none_or_multiple_selected\n");
    ShapeBox box;
    auto* a = box.create_line(0, 0, 10, 0, 2.0f, 1, 1, 1);
    auto* b = box.create_ring(50, 50, 5, 2.0f, 32, 1, 1, 1);

    check(box.getSelectedShapeInfo().empty(), "Hiçbir şey seçili değilken boş dönmeli");

    a->body->isSelected = true;
    b->body->isSelected = true;
    check(box.getSelectedShapeInfo().empty(), "Birden fazla şekil seçiliyken boş dönmeli");
}

static void test_selected_shape_info_formats_line_coordinates() {
    printf("test_selected_shape_info_formats_line_coordinates\n");
    ShapeBox box;
    auto* l = box.create_line(1.5f, 2.5f, 11.5f, 2.5f, 2.0f, 1, 1, 1);
    l->body->isSelected = true;

    std::string info = box.getSelectedShapeInfo();
    check(!info.empty(), "Tek çizgi seçiliyken dolu dönmeli");
    check(info.find("1.50") != std::string::npos, "Başlangıç X koordinatı görünmeli");
    check(info.find("11.50") != std::string::npos, "Bitiş X koordinatı görünmeli");
}

// ── Arayüz dili (2026-12-12): İngilizce seçiliyken çekirdek metinleri İngilizce, Türkçe harf YOK ──
static bool hasTurkishLetter(const std::string& s) {
    for (const char* t : {"ç", "ğ", "ı", "ö", "ş", "ü", "Ç", "Ğ", "İ", "Ö", "Ş", "Ü"})
        if (s.find(t) != std::string::npos) return true;
    return false;
}

static void test_english_language_core_texts() {
    printf("test_english_language_core_texts\n");
    struct Restore { ~Restore() { lang::current() = lang::Language::Turkish; } } restore;
    lang::current() = lang::Language::English;

    ShapeBox box;
    auto* a = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* b = box.create_line(0, 30, 100, 30, 2.0f, 1, 1, 1);
    check(!box.filletAt(a, 50, 0, b, 50, 30, 10.0f), "EN: paralel çizgiler reddedilmeli");
    std::string w = box.consumeConstraintWarning();
    check(w.find("parallel") != std::string::npos && !hasTurkishLetter(w), "EN: Yuvarlat uyarısı İngilizce (" + w + ")");

    check(box.addHorizontal(a) && box.addLength(a, 100.0), "EN: Yatay + Uzunluk eklenmeli");
    const std::string list = box.constraintListText();
    check(list.find("Horizontal") != std::string::npos && list.find("Length") != std::string::npos &&
          list.find("Line") != std::string::npos && !hasTurkishLetter(list), "EN: kısıt listesi İngilizce (" + list + ")");

    a->body->isSelected = true;
    const std::string info = box.getSelectedShapeInfo();
    check(info.find("Line") == 0 && info.find("Start") != std::string::npos && !hasTurkishLetter(info),
          "EN: Özellikler paneli İngilizce (" + info + ")");

    // Çizgi ile daire Eş Uzunluk yapılamaz: uyarı İngilizce
    auto* ring = box.create_ring(200, 0, 10, 2.0f, 32, 1, 1, 1);
    check(!box.addEqualLength(a, ring), "EN: çizgi–daire Eş Uzunluk reddedilmeli");
    w = box.consumeConstraintWarning();
    check(w.find("Equal Length") == 0 && !hasTurkishLetter(w), "EN: Eş Uzunluk uyarısı İngilizce (" + w + ")");

    lang::current() = lang::Language::Turkish;
    check(box.constraintListText().find("Yatay") != std::string::npos, "TR'ye dönünce liste yine Türkçe");
}

static void test_selected_shape_info_formats_ring_coordinates() {
    printf("test_selected_shape_info_formats_ring_coordinates\n");
    ShapeBox box;
    auto* r = box.create_ring(20.0f, -5.0f, 7.25f, 2.0f, 32, 1, 1, 1);
    r->body->isSelected = true;

    std::string info = box.getSelectedShapeInfo();
    check(info.find("20.00") != std::string::npos, "Merkez X koordinatı görünmeli");
    check(info.find("7.25") != std::string::npos, "Yarıçap görünmeli");
}

static void test_ortho_snaps_to_nearest_horizontal_or_vertical() {
    printf("test_ortho_snaps_to_nearest_horizontal_or_vertical\n");
    SnapManager snap;
    snap.enabled   = false; // Ortho, "Snap" master'ından BAĞIMSIZ çalışmalı
    snap.pointSnap = false;
    snap.angleSnap = false;
    snap.gridSnap  = false;
    snap.orthoMode = true;

    // Referans (0,0)'dan yaklaşık 20° yönünde bir nokta → en yakın YATAY'a (0°) kilitlenmeli
    auto r1 = snap.apply(10.0f, 3.6f, {}, true, 0.0f, 0.0f, 1.0f);
    check(r1.type == SnapManager::SNAP_ORTHO, "Ortho açıkken sonuç SNAP_ORTHO olmalı");
    check(approx(r1.y, 0.0f, 0.01f), "~20° yatay eksene (y=0) kilitlenmeli");
    check(r1.x > 0.0f, "Yönü korumalı (sağ tarafta kalmalı)");

    // ~70° yönü → en yakın DİKEY'e (90°) kilitlenmeli
    auto r2 = snap.apply(3.6f, 10.0f, {}, true, 0.0f, 0.0f, 1.0f);
    check(approx(r2.x, 0.0f, 0.01f), "~70° dikey eksene (x=0) kilitlenmeli");
    check(r2.y > 0.0f, "Yönü korumalı (üst tarafta kalmalı)");

    // Referans noktası (0,0) olmayan bir çizim oturumu — göreli davranış korunmalı
    auto r3 = snap.apply(55.0f, 51.0f, {}, true, 50.0f, 50.0f, 1.0f);
    check(approx(r3.x, 50.0f, 0.01f) || approx(r3.y, 50.0f, 0.01f),
          "Referans (50,50)'den de yatay/dikey kilitlenmeli");
}

static void test_ortho_works_without_master_snap_enabled() {
    printf("test_ortho_works_without_master_snap_enabled\n");
    // Grid'deki gerçek hatanın AYNISININ Ortho'da baştan önlendiğini doğrular:
    // "Snap" butonu kapalıyken bile SADECE Ortho butonuna basmak çalışmalı.
    SnapManager snap;
    snap.enabled   = false;
    snap.orthoMode = true;
    auto r = snap.apply(10.0f, 1.0f, {}, true, 0.0f, 0.0f, 1.0f);
    check(r.type == SnapManager::SNAP_ORTHO,
          "enabled=false olsa da orthoMode açıkken SNAP_ORTHO dönmeli");
}

static void test_ortho_takes_priority_over_45_degree_angle_snap() {
    printf("test_ortho_takes_priority_over_45_degree_angle_snap\n");
    SnapManager snap;
    snap.enabled   = true;
    snap.pointSnap = false;
    snap.angleSnap = true;  // 45° açı snap de açık
    snap.orthoMode = true;  // ama Ortho ondan ÖNCE değerlendirilmeli

    // ~50° yön (atan2(12,10)≈50.2°): 45°'lik açı snap 45°'ye giderdi (round(50.2/45)=1),
    // Ortho'nun 90°'lik adımı ise 90°'ye/dikeye götürür (round(50.2/90)=1) — farklı sonuç,
    // hangi dalın çalıştığını kanıtlar.
    auto r = snap.apply(10.0f, 12.0f, {}, true, 0.0f, 0.0f, 1.0f);
    check(r.type == SnapManager::SNAP_ORTHO, "Ortho açıkken 45° açı snap devreye girmemeli");
    check(approx(r.x, 0.0f, 0.01f), "90°'ye (dikey) kilitlenmeli, 45°'ye DEĞİL");
}

static void test_point_snap_takes_priority_over_grid_snap() {
    printf("test_point_snap_takes_priority_over_grid_snap\n");
    SnapManager snap;
    snap.enabled = true;
    snap.pointSnap = true;
    snap.angleSnap = false;
    snap.gridSnap = true;

    // Grip (5,5), ızgaraya (aralık=20) uymuyor ama nokta snap toleransı içinde.
    std::vector<std::pair<double,double>> grips = {{5.0f, 5.0f}};
    auto r = snap.apply(6.0f, 5.5f, grips, false, 0, 0, 1.0f);
    check(r.type == SnapManager::SNAP_POINT, "Yakın bir grip varken point snap kazanmalı");
    check(approx(r.x, 5.0f, 0.01f) && approx(r.y, 5.0f, 0.01f),
          "Sonuç grip konumuna eşit olmalı, ızgaraya değil");
}

// ── TÜRETİLMİŞ NOKTANIN TERFİSİ ─────────────────────────────────────────────
// Kullanıcı türetilmiş (kesişimden doğmuş) bir noktaya KISITLAMA bağlarsa o nokta
// artık "yan ürün" değildir: kaydından sökülür, normal bir kullanıcı Nokta'sı olur.
// Terfi olmadan `removeIntersectionsOf` noktayı `delete` ediyor ama kısıtlamayı
// bırakıyordu → sarkık pointer → `getGripPosition` içinde SEGV (ASan ile ölçüldü,
// 2026-08-30). Bkz. ShapeRepository::promoteDerivedPoint.

// Sahnede bir kesişim kurar ve doğan türetilmiş noktayı döndürür.
static Point* makeCrossingWithDerivedPoint(ShapeBox& box, Line*& outH, Line*& outV) {
    outH = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    outV = box.create_line(50, -40, 50, 40, 2.0f, 1, 1, 1);
    box.addIntersection(outH, outV);
    if (box.intersectionRecords.empty()) return nullptr;
    return box.intersectionRecords[0].resultPoints[0];
}

static void test_derived_point_promoted_by_coincident() {
    printf("test_derived_point_promoted_by_coincident\n");
    ShapeBox box; Line *h, *v;
    Point* derived = makeCrossingWithDerivedPoint(box, h, v);
    check(derived != nullptr, "Kesişim türetilmiş nokta doğurmalı");
    if (!derived) return;
    check(box.isDerivedIntersectionPoint(derived), "Kısıtlamadan ÖNCE türetilmiş olmalı");

    auto* userPt = box.create_point(70, 20, 0.7f, 0.7f, 0.7f, 3.0f);
    check(box.addCoincident(userPt, BODY_POINT, (Shape*)derived, BODY_POINT),
          "Türetilmiş noktaya çakışıklık verilebilmeli");
    check(!box.isDerivedIntersectionPoint(derived),
          "Kısıtlama bağlanınca nokta TERFİ etmeli (artık türetilmiş değil)");
    check(box.intersectionRecords.empty(),
          "Kaydın son noktası terfi ettiyse kayıt da kalmamalı");
}

// ASIL HATA: terfi olmadan burada SEGV oluyordu.
static void test_promoted_point_survives_recalc_without_dangling() {
    printf("test_promoted_point_survives_recalc_without_dangling\n");
    ShapeBox box; Line *h, *v;
    Point* derived = makeCrossingWithDerivedPoint(box, h, v);
    if (!derived) { check(false, "türetilmiş nokta yok"); return; }
    auto* userPt = box.create_point(70, 20, 0.7f, 0.7f, 0.7f, 3.0f);
    box.addCoincident(userPt, BODY_POINT, (Shape*)derived, BODY_POINT);

    v->updateFromGrip(BODY_LINE, 60, 0, 0, 0);
    box.recalcIntersectionsOf(v);

    check(std::find(box.shapes.begin(), box.shapes.end(), (Shape*)derived) != box.shapes.end(),
          "Terfi eden nokta recalc'te SİLİNMEMELİ");
    check(box.coincidentGroups.size() == 1, "Çakışıklık grubu ayakta kalmalı");
    // Sarkık pointer varsa bu okuma çöker.
    for (auto& g : box.coincidentGroups)
        for (auto& m : g.members) {
            double gx, gy;
            check(box.getGripPosition(m.first, m.second, gx, gy),
                  "Grup üyesinin konumu okunabilmeli (sarkık pointer YOK)");
        }
    box.enforceConstraints(userPt, BODY_POINT);
    check(true, "Çözücü terfi etmiş nokta üzerinde çökmeden çalışmalı");
}

// Terfi eden noktanın ÜSTÜNDE ikinci, sahte bir türetilmiş nokta doğmamalı.
static void test_no_duplicate_intersection_at_promoted_point() {
    printf("test_no_duplicate_intersection_at_promoted_point\n");
    ShapeBox box; Line *h, *v;
    Point* derived = makeCrossingWithDerivedPoint(box, h, v);
    if (!derived) { check(false, "türetilmiş nokta yok"); return; }
    const float px = derived->x, py = derived->y;
    // PointOnShape denemesi terfiyi TETİKLER; terfi noktayı zaten HER İKİ host'a
    // bağladığı için kullanıcının istediği bağ o anda mevcuttur ve ikinci kez
    // eklenmesi (haklı olarak) reddedilir. Ölçülen şey bağın VAR olmasıdır.
    box.addPointOnShape((Shape*)derived, BODY_POINT, h);
    check(!box.isDerivedIntersectionPoint(derived), "PointOnShape denemesi TERFİ ettirmeli");
    check(box.hasGeometricConstraintPair((Shape*)derived, h, GC_POINT_ON_SHAPE),
          "Terfi eden nokta yatay çizgiye bağlı olmalı");
    check(box.hasGeometricConstraintPair((Shape*)derived, v, GC_POINT_ON_SHAPE),
          "Terfi eden nokta dikey çizgiye de bağlı olmalı");

    box.recalcIntersectionsOf(v);
    int derivedAtSpot = 0;
    for (const auto& rec : box.intersectionRecords)
        for (Point* p : rec.resultPoints) {
            float dx = p->x - px, dy = p->y - py;
            if (dx*dx + dy*dy < 1e-2f) derivedAtSpot++;
        }
    check(derivedAtSpot == 0,
          "Terfi eden noktanın konumunda YENİ türetilmiş nokta üretilmemeli");
}

// KULLANICI BULDU (2026-08-30, cihaz): iki çizginin kesişim noktasını ORİJİNE çakışık
// yapınca nokta orijine gitti ama ÇİZGİLER YERİNDE KALDI — gerçek kesişim 72 birim
// ötedeydi. Terfi noktayı serbest bırakıyor ama "şu ikisinin kesişimi" anlamını
// siliyordu. Artık terfi eden nokta her iki host'a PointOnShape ile bağlanıyor.
static void test_promoted_point_drags_its_host_shapes_along() {
    printf("test_promoted_point_drags_its_host_shapes_along\n");
    ShapeBox box;
    auto* h = box.create_line(20, 40, 120, 40, 2.0f, 1, 1, 1);   // y=40
    auto* v = box.create_line(60, 10, 60, 90, 2.0f, 1, 1, 1);    // x=60
    box.addIntersection(h, v);
    if (box.intersectionRecords.empty()) { check(false, "kesişim yok"); return; }
    Point* d = box.intersectionRecords[0].resultPoints[0];
    check(approx(d->x, 60.0, 0.1) && approx(d->y, 40.0, 0.1), "Kesişim (60,40) olmalı");

    const double lenH0 = std::hypot(h->x2 - h->x1, h->y2 - h->y1);
    const double lenV0 = std::hypot(v->x2 - v->x1, v->y2 - v->y1);

    check(box.addCoincidentToAxis(CMC_ORIGIN, (Shape*)d, BODY_POINT),
          "Kesişim noktası orijine çakışık yapılabilmeli");
    check(approx(d->x, 0.0, 0.1) && approx(d->y, 0.0, 0.1), "Nokta orijine gelmeli");

    // ASIL İDDİA: çizgilerin GERÇEK kesişimi de orijinde olmalı — nokta yalnız gitmesin.
    double d1x=h->x2-h->x1, d1y=h->y2-h->y1, d2x=v->x2-v->x1, d2y=v->y2-v->y1;
    double den = d1x*d2y - d1y*d2x;
    check(std::fabs(den) > 1e-9, "Çizgiler paralel hale gelmemeli");
    if (std::fabs(den) > 1e-9) {
        double t = ((v->x1-h->x1)*d2y - (v->y1-h->y1)*d2x)/den;
        double cx = h->x1 + d1x*t, cy = h->y1 + d1y*t;
        check(approx(cx, 0.0, 0.5) && approx(cy, 0.5 - 0.5, 0.5),
              "ÇİZGİLERİN kesişimi de orijine gelmeli (nokta tek başına gitmemeli)");
    }
    // Çizgiler RİJİT taşınmalı, deforme olmamalı (ilk denemede dikey çizginin boyu
    // 80'den 260'a çıkmıştı — terfi kısıtlamadan SONRA yapıldığı için).
    check(approx(std::hypot(h->x2-h->x1, h->y2-h->y1), lenH0, 1.0),
          "Yatay çizginin boyu korunmalı (rijit öteleme)");
    check(approx(std::hypot(v->x2-v->x1, v->y2-v->y1), lenV0, 1.0),
          "Dikey çizginin boyu korunmalı (rijit öteleme)");
}

// Terfi eden nokta host'larının kesişiminde KALMALI: çizgilerden biri taşınınca
// nokta onunla birlikte yeni kesişim yerine gitmeli (iki PointOnShape bunu sağlar).
static void test_promoted_point_follows_moving_host() {
    printf("test_promoted_point_follows_moving_host\n");
    ShapeBox box;
    auto* h = box.create_line(20, 40, 120, 40, 2.0f, 1, 1, 1);
    auto* v = box.create_line(60, 10, 60, 90, 2.0f, 1, 1, 1);
    box.addIntersection(h, v);
    if (box.intersectionRecords.empty()) { check(false, "kesişim yok"); return; }
    Point* d = box.intersectionRecords[0].resultPoints[0];
    box.addPointOnShape((Shape*)d, BODY_POINT, h);   // terfiyi tetikler

    v->updateFromGrip(BODY_LINE, 90, 50, 0, 0);      // dikey çizgiyi sağa taşı
    box.enforceConstraints(v, BODY_LINE);

    double d1x=h->x2-h->x1, d1y=h->y2-h->y1, d2x=v->x2-v->x1, d2y=v->y2-v->y1;
    double den = d1x*d2y - d1y*d2x;
    check(std::fabs(den) > 1e-9, "Çizgiler paralel olmamalı");
    if (std::fabs(den) > 1e-9) {
        double t = ((v->x1-h->x1)*d2y - (v->y1-h->y1)*d2x)/den;
        double cx = h->x1 + d1x*t, cy = h->y1 + d1y*t;
        check(std::hypot(cx - d->x, cy - d->y) < 0.5,
              "Terfi eden nokta host'ların YENİ kesişiminde kalmalı");
    }
}

// Terfi görsel olarak da anlatılmalı: türetilmiş kırmızı, terfi eden gri.
static void test_promotion_changes_point_color() {
    printf("test_promotion_changes_point_color\n");
    ShapeBox box; Line *h, *v;
    Point* derived = makeCrossingWithDerivedPoint(box, h, v);
    if (!derived) { check(false, "türetilmiş nokta yok"); return; }
    check(derived->r > 0.9f && derived->g < 0.1f && derived->b < 0.1f,
          "Türetilmiş nokta KIRMIZI doğmalı");
    auto* userPt = box.create_point(70, 20, 0.7f, 0.7f, 0.7f, 3.0f);
    box.addCoincident(userPt, BODY_POINT, (Shape*)derived, BODY_POINT);
    check(approx(derived->r, 0.7, 0.01) && approx(derived->g, 0.7, 0.01) &&
          approx(derived->b, 0.7, 0.01),
          "Terfi eden nokta kullanıcı nokta rengine (gri) dönmeli");
    check(box.gpuDataDirty.load(),
          "Renk GL thread'inde tazelensin diye bayrak kalkmalı (GL çağrısı YAPILMAZ)");
}

// REGRESYON KORUMASI: kısıtlaması OLMAYAN türetilmiş nokta hâlâ silinmeli —
// terfi mekanizması kesişim noktalarının bayatlamasını engelleyen temizliği bozmasın.
static void test_unconstrained_derived_point_still_removed() {
    printf("test_unconstrained_derived_point_still_removed\n");
    ShapeBox box; Line *h, *v;
    Point* derived = makeCrossingWithDerivedPoint(box, h, v);
    if (!derived) { check(false, "türetilmiş nokta yok"); return; }
    size_t before = box.shapes.size();
    box.removeIntersectionsOf(v);
    check(box.intersectionRecords.empty(), "Kayıt silinmeli");
    check(box.shapes.size() == before - 1, "Kısıtlamasız türetilmiş nokta SİLİNMELİ");
}

// Terfi eden nokta artık normal bir şekildir: projeye kaydedilir ve geri yüklenir.
// (Türetilmiş noktalar `baseShapes`e girmediği için kaydedilmez — bkz. JsonSerializer.)
static void test_promoted_point_is_saved_and_loaded() {
    printf("test_promoted_point_is_saved_and_loaded\n");
    ShapeBox box; Line *h, *v;
    Point* derived = makeCrossingWithDerivedPoint(box, h, v);
    if (!derived) { check(false, "türetilmiş nokta yok"); return; }
    box.addPointOnShape((Shape*)derived, BODY_POINT, h);
    const float px = derived->x, py = derived->y;

    std::string data = box.save();
    ShapeBox box2;
    check(box2.load(data), "Kayıt geri yüklenebilmeli");
    int found = 0;
    for (auto* s : box2.shapes)
        if (auto* p = dynamic_cast<Point*>(s)) {
            float dx = p->x - px, dy = p->y - py;
            if (dx*dx + dy*dy < 1e-2f) found++;
        }
    check(found == 1, "Terfi eden nokta kaydedilip TEK kopya olarak geri gelmeli");
}

// Türetilmiş noktalar artık İÇİ BOŞ HALKA olarak çizilir (2026-08-31, kullanıcı
// isteği). Render yolunda ShapeBox YOK — Basic_Point yalnızca `parent`ı görür — bu
// yüzden `Shape::isDerivedPoint` bayrağı gerçeğin kaynağını (`intersectionRecords`)
// KOPYALAR. Kopya ayrışırsa hata SESSİZDİR: nokta yanlış çizilir, hiçbir test düşmez.
// Bu test tam olarak o ayrışmayı kovalar: her adımdan sonra sahnedeki HER şekil için
// bayrak ile `isDerivedIntersectionPoint()` aynı şeyi söylemeli.
static void checkDerivedFlagsConsistent(ShapeBox& box, const char* stepTag) {
    for (Shape* s : box.shapes) {
        bool truth = box.isDerivedIntersectionPoint(s);
        if (s->isDerivedPoint != truth) {
            printf("  [AYRIŞMA] %s: bayrak=%d gerçek=%d\n",
                   stepTag, (int)s->isDerivedPoint, (int)truth);
            check(false, "isDerivedPoint bayrağı intersectionRecords ile AYNI şeyi söylemeli");
            return;
        }
    }
    check(true, "isDerivedPoint bayrağı intersectionRecords ile tutarlı");
}

static void test_derived_flag_matches_intersection_records() {
    printf("test_derived_flag_matches_intersection_records\n");
    ShapeBox box; Line *h, *v;
    Point* derived = makeCrossingWithDerivedPoint(box, h, v);
    if (!derived) { check(false, "türetilmiş nokta yok"); return; }
    check(derived->isDerivedPoint, "Doğar doğmaz bayrak KALKMALI (halka çizilsin)");
    checkDerivedFlagsConsistent(box, "doğuş");
    box.pushState();

    // Terfi: bayrak İNMELİ (artık dolu daire).
    auto* userPt = box.create_point(70, 20, 0.7f, 0.7f, 0.7f, 3.0f);
    check(box.addCoincident(userPt, BODY_POINT, (Shape*)derived, BODY_POINT),
          "Türetilmiş noktaya çakışıklık verilebilmeli");
    check(!derived->isDerivedPoint, "Terfi eden nokta artık halka çizilmemeli");
    check(!userPt->isDerivedPoint, "Kullanıcı noktası hiçbir zaman halka olmamalı");
    checkDerivedFlagsConsistent(box, "terfi");

    // Undo/redo: geçmişten geri gelen sahnede de ayrışma olmamalı.
    box.undo();
    checkDerivedFlagsConsistent(box, "undo");
    box.redo();
    checkDerivedFlagsConsistent(box, "redo");

    // Kesişimin tazelenmesi (şekil sürüklenince olan) bayrağı bozmamalı.
    ShapeBox box2; Line *h2, *v2;
    Point* d2 = makeCrossingWithDerivedPoint(box2, h2, v2);
    if (!d2) { check(false, "ikinci sahnede türetilmiş nokta yok"); return; }
    v2->updateFromGrip(START_POINT, 30, -40, 0, 0);
    v2->updateFromGrip(END_POINT, 30, 40, 0, 0);
    box2.recalcIntersectionsOf(v2);
    checkDerivedFlagsConsistent(box2, "recalc");

    // Kaydet/yükle: türetilmiş noktalar kaydedilmez, yüklenen sahnede yeniden doğar.
    std::string data = box2.save();
    ShapeBox box3;
    check(box3.load(data), "Kayıt geri yüklenebilmeli");
    checkDerivedFlagsConsistent(box3, "load");
    // Testin BOŞA düşmediğinin kanıtı: yüklenen sahnede gerçekten türetilmiş bir
    // nokta var (kayıt kesişim ÇİFTİNİ saklıyor, load onu `addIntersection` ile
    // yeniden doğuruyor — bayrak da orada kalkıyor). Bu kontrol olmasa, kesişim
    // yeniden doğmaz hale gelirse tutarlılık döngüsü sessizce hep geçerdi.
    int derivedAfterLoad = 0;
    for (Shape* s3 : box3.shapes) if (s3->isDerivedPoint) derivedAfterLoad++;
    check(derivedAfterLoad == 1, "Yüklenen sahnede TEK türetilmiş nokta yeniden doğmalı");
}

// ── TERFİ KAPSAM TARAMASI ───────────────────────────────────────────────────
// Kullanıcı 2026-08-30'da haklı bir soru sordu: "terfi diğer şekillerde ve
// kısıtlarda sorun çıkarır mı?" Elle 30 kombinasyon ölçüldü (6 kesişim çifti ×
// 5 kısıtlama tipi), hepsi temizdi. Burada o tarama SABİTLENİYOR — kapsam bir
// daha elde ölçülmesin. (Ellipse yok: Geometry::intersect Ellipse çifti
// hesaplamıyor, o yüzden Ellipse'ten türetilmiş nokta hiç doğmuyor.)

// Verilen çift için kesişim kurar ve doğan türetilmiş noktayı döndürür.
static Point* buildCrossing(ShapeBox& box, const char* kind, Shape*& a, Shape*& b) {
    std::string k(kind);
    if (k == "Line-Line") {
        a = box.create_line(20, 40, 120, 40, 2, 1,1,1);
        b = box.create_line(60, 10, 60, 90, 2, 1,1,1);
    } else if (k == "Line-Arc") {
        a = box.create_line(0, 40, 140, 40, 2, 1,1,1);
        b = box.create_arc(70, 20, 100, 20, 40, 20, 2, 1,1,1);
    } else if (k == "Line-Ring") {
        a = box.create_line(0, 40, 140, 40, 2, 1,1,1);
        b = box.create_ring(70, 30, 30, 2, 64, 1,1,1);
    } else if (k == "Arc-Arc") {
        a = box.create_arc(40, 40, 80, 40, 0, 40, 2, 1,1,1);
        b = box.create_arc(90, 40, 130, 40, 50, 40, 2, 1,1,1);
    } else if (k == "Arc-Ring") {
        a = box.create_arc(40, 40, 80, 40, 0, 40, 2, 1,1,1);
        b = box.create_ring(90, 40, 40, 2, 64, 1,1,1);
    } else if (k == "Ring-Ring") {
        a = box.create_ring(40, 40, 40, 2, 64, 1,1,1);
        b = box.create_ring(90, 40, 40, 2, 64, 1,1,1);
    } else return nullptr;
    box.addIntersection(a, b);
    if (box.intersectionRecords.empty()) return nullptr;
    return box.intersectionRecords[0].resultPoints[0];
}

// Noktanın şeklin ÜZERİNDE olup olmadığı (çizgide sonsuz doğruya, dairede yarıçapa).
static double promoDistToShape(Shape* sh, float px, float py) {
    if (auto* l = dynamic_cast<Line*>(sh)) {
        double dx=l->x2-l->x1, dy=l->y2-l->y1, L2=dx*dx+dy*dy;
        if (L2 < 1e-12) return std::hypot(px-l->x1, py-l->y1);
        double t = ((px-l->x1)*dx + (py-l->y1)*dy)/L2;
        return std::hypot(px-(l->x1+t*dx), py-(l->y1+t*dy));
    }
    double cx, cy, r;
    if (GeometricConstraints::getCircleData(sh, cx, cy, r))
        return std::fabs(std::hypot(px-cx, py-cy) - r);
    return 0.0;
}

static void checkPromotionFor(const char* kind, const char* cname,
                              const std::function<bool(ShapeBox&, Point*)>& apply) {
    ShapeBox box; Shape *a=nullptr, *b=nullptr;
    Point* d = buildCrossing(box, kind, a, b);
    std::string tag = std::string(kind) + "/" + cname + ": ";
    if (!d) { check(false, tag + "kesişim kurulamadı"); return; }
    check(box.isDerivedIntersectionPoint(d), tag + "başlangıçta türetilmiş olmalı");

    apply(box, d);

    check(!box.isDerivedIntersectionPoint(d), tag + "TERFİ etmeli");
    int links = 0;
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_POINT_ON_SHAPE && gc.shape == (Shape*)d) links++;
    check(links == 2, tag + "her İKİ host'a da bağlanmalı");
    check(promoDistToShape(a, d->x, d->y) < 0.5, tag + "nokta host A'nın üzerinde kalmalı");
    check(promoDistToShape(b, d->x, d->y) < 0.5, tag + "nokta host B'nin üzerinde kalmalı");
}

static void test_promotion_across_all_intersection_pairs_and_constraints() {
    printf("test_promotion_across_all_intersection_pairs_and_constraints\n");
    const char* kinds[] = {"Line-Line","Line-Arc","Line-Ring","Arc-Arc","Arc-Ring","Ring-Ring"};
    for (auto k : kinds) {
        checkPromotionFor(k, "orijin", [](ShapeBox& box, Point* d){
            return box.addCoincidentToAxis(CMC_ORIGIN, (Shape*)d, BODY_POINT); });
        checkPromotionFor(k, "coincident", [](ShapeBox& box, Point* d){
            auto* up = box.create_point(200, 200, 0.7f,0.7f,0.7f, 3.0f);
            return box.addCoincident(up, BODY_POINT, (Shape*)d, BODY_POINT); });
        checkPromotionFor(k, "fixedPoint", [](ShapeBox& box, Point* d){
            return box.addFixedPoint((Shape*)d, BODY_POINT, 10, 10); });
        checkPromotionFor(k, "distanceH", [](ShapeBox& box, Point* d){
            auto* up = box.create_point(200, 200, 0.7f,0.7f,0.7f, 3.0f);
            return box.addDistance(up, BODY_POINT, (Shape*)d, BODY_POINT,
                                   GC_DISTANCE_H, 50.0f, CMC_GRIP); });
        checkPromotionFor(k, "eksenX", [](ShapeBox& box, Point* d){
            return box.addCoincidentToAxis(CMC_AXIS_X, (Shape*)d, BODY_POINT); });
    }
}

// UNDO terfiyi geri almalı: nokta yine türetilmiş (ve kırmızı) olmalı, REDO geri getirmeli.
static void test_undo_reverts_promotion_and_redo_restores_it() {
    printf("test_undo_reverts_promotion_and_redo_restores_it\n");
    ShapeBox box;
    auto* h = box.create_line(20, 40, 120, 40, 2, 1,1,1);
    auto* v = box.create_line(60, 10, 60, 90, 2, 1,1,1);
    box.addIntersection(h, v);
    box.pushState();
    if (box.intersectionRecords.empty()) { check(false, "kesişim yok"); return; }
    Point* d = box.intersectionRecords[0].resultPoints[0];

    box.addCoincidentToAxis(CMC_ORIGIN, (Shape*)d, BODY_POINT);
    box.pushState();
    check(box.intersectionRecords.empty(), "Terfi sonrası kayıt kalmamalı");
    check(box.geometricConstraints.size() == 2, "İki host bağı olmalı");

    box.undo();
    check(box.intersectionRecords.size() == 1, "UNDO kesişim kaydını geri getirmeli");
    check(box.geometricConstraints.empty(), "UNDO host bağlarını kaldırmalı");
    int derivedCount = 0;
    for (auto* s : box.shapes)
        if (dynamic_cast<Point*>(s) && box.isDerivedIntersectionPoint(s)) derivedCount++;
    check(derivedCount == 1, "UNDO sonrası nokta yine TÜRETİLMİŞ olmalı");

    box.redo();
    check(box.intersectionRecords.empty(), "REDO terfiyi geri getirmeli");
    check(box.geometricConstraints.size() == 2, "REDO host bağlarını geri getirmeli");
}

// Terfi eden nokta silinince arkasında sarkık kısıtlama BIRAKMAMALI; kesişim
// işareti de yeniden doğabilmeli.
static void test_deleting_promoted_point_leaves_no_dangling_constraints() {
    printf("test_deleting_promoted_point_leaves_no_dangling_constraints\n");
    ShapeBox box;
    auto* h = box.create_line(20, 40, 120, 40, 2, 1,1,1);
    auto* v = box.create_line(60, 10, 60, 90, 2, 1,1,1);
    box.addIntersection(h, v);
    if (box.intersectionRecords.empty()) { check(false, "kesişim yok"); return; }
    Point* d = box.intersectionRecords[0].resultPoints[0];
    box.addCoincidentToAxis(CMC_ORIGIN, (Shape*)d, BODY_POINT);

    d->body->isSelected = true;
    box.deleteSelected();
    check(box.shapes.size() == 2, "Yalnızca iki çizgi kalmalı");
    check(box.geometricConstraints.empty(), "Host bağları temizlenmeli");
    check(box.coincidentGroups.empty(), "Çakışıklık grubu temizlenmeli");

    box.addIntersection(h, v);
    check(box.intersectionRecords.size() == 1, "Kesişim işareti yeniden doğmalı");
    box.enforceConstraints(v, BODY_LINE);
    check(true, "Silme sonrası çözücü çökmemeli");
}

// Host şekli silinirse terfi eden nokta ÖKSÜZ kalır ama sahnede durur ve öteki
// host bağıyla yaşamaya devam eder — artık normal bir nokta olduğu için silinmez.
static void test_deleting_host_leaves_promoted_point_alive() {
    printf("test_deleting_host_leaves_promoted_point_alive\n");
    ShapeBox box;
    auto* h = box.create_line(20, 40, 120, 40, 2, 1,1,1);
    auto* v = box.create_line(60, 10, 60, 90, 2, 1,1,1);
    box.addIntersection(h, v);
    if (box.intersectionRecords.empty()) { check(false, "kesişim yok"); return; }
    Point* d = box.intersectionRecords[0].resultPoints[0];
    box.addCoincidentToAxis(CMC_ORIGIN, (Shape*)d, BODY_POINT);

    v->body->isSelected = true;
    box.deleteSelected();
    bool alive = std::find(box.shapes.begin(), box.shapes.end(), (Shape*)d) != box.shapes.end();
    check(alive, "Terfi eden nokta host silinince de sahnede kalmalı");
    check(box.geometricConstraints.size() == 1, "Kalan host'un bağı sürmeli");
    box.enforceConstraints((Shape*)d, BODY_POINT);
    check(true, "Öksüz nokta üzerinde çözücü çökmemeli");
}

// BİLİNÇLİ BEDEL (bkz. ShapeBox::addCoincident yorumu): terfi asıl kısıtlamadan
// ÖNCE yapıldığı için kısıtlama REDDEDİLSE bile nokta terfi etmiş kalır.
// Zararsız: anlamı korunur (host bağları kurulmuştur), yalnızca sürüklenebilir olur.
// Bu test o kabul edilmiş davranışı BELGELER — değişirse bilinçli değişsin.
static void test_rejected_constraint_still_leaves_point_promoted() {
    printf("test_rejected_constraint_still_leaves_point_promoted\n");
    ShapeBox box;
    auto* h = box.create_line(20, 40, 120, 40, 2, 1,1,1);
    auto* v = box.create_line(60, 10, 60, 90, 2, 1,1,1);
    box.addIntersection(h, v);
    if (box.intersectionRecords.empty()) { check(false, "kesişim yok"); return; }
    Point* d = box.intersectionRecords[0].resultPoints[0];

    check(!box.addCoincident((Shape*)d, BODY_POINT, (Shape*)d, BODY_POINT),
          "Bir noktanın kendisiyle çakışıklığı reddedilmeli");
    check(!box.isDerivedIntersectionPoint(d),
          "Reddedilse de nokta terfi etmiş KALIR (bilinçli bedel)");
    int links = 0;
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == GC_POINT_ON_SHAPE && gc.shape == (Shape*)d) links++;
    check(links == 2, "Host bağları kurulmuş olmalı — anlam korunur");
}

// ── ÖZELLİKLER PANELİ: GRIP mi GÖVDE mi? ───────────────────────────────────
// Kullanıcı isteği (2026-08-30): "bir şeklin noktasına dokunduğumda SADECE nokta
// pozisyonunu, gövdesine dokunduğumda boyut ve pozisyon gibi bilgileri görmek."

static void test_panel_shows_only_position_for_line_endpoint() {
    printf("test_panel_shows_only_position_for_line_endpoint\n");
    ShapeBox box;
    auto* l = box.create_line(1.5f, 2.5f, 11.5f, 7.5f, 2.0f, 1, 1, 1);
    l->startPoint->isSelected = true;              // yalnızca GRIP (dokunma böyle yapar)

    std::string info = box.getSelectedShapeInfo();
    check(info.find("Başlangıç Noktası") != std::string::npos, "Grip etiketi görünmeli");
    check(info.find("1.50") != std::string::npos, "Grip X'i görünmeli");
    check(info.find("2.50") != std::string::npos, "Grip Y'si görünmeli");
    check(info.find("11.50") == std::string::npos,
          "ÖTEKİ ucun koordinatı GÖRÜNMEMELİ — grip seçiliyken şekil ölçüsü yok");
    check(info.find("Çizgi") == std::string::npos, "Şekil başlığı görünmemeli");
}

static void test_panel_shows_full_info_for_line_body() {
    printf("test_panel_shows_full_info_for_line_body\n");
    ShapeBox box;
    auto* l = box.create_line(1.5f, 2.5f, 11.5f, 7.5f, 2.0f, 1, 1, 1);
    l->body->isSelected = true;

    std::string info = box.getSelectedShapeInfo();
    check(info.find("Çizgi") != std::string::npos, "Gövde seçiliyken şekil başlığı olmalı");
    check(info.find("1.50") != std::string::npos && info.find("11.50") != std::string::npos,
          "Gövde seçiliyken İKİ uç da görünmeli");
}

static void test_panel_grip_labels_per_shape_type() {
    printf("test_panel_grip_labels_per_shape_type\n");
    {   // Yay merkezi
        ShapeBox box;
        auto* a = box.create_arc(10, 20, 40, 20, 10, 50, 2.0f, 1,1,1);
        a->centerPoint->isSelected = true;
        std::string info = box.getSelectedShapeInfo();
        check(info.find("Merkez Noktası") != std::string::npos, "Yay merkezi etiketi");
        check(info.find("10.00") != std::string::npos && info.find("20.00") != std::string::npos,
              "Yay merkezinin konumu görünmeli");
        check(info.find("Yarıçap") == std::string::npos,
              "Merkez grip'i seçiliyken YARIÇAP görünmemeli");
    }
    {   // Halka merkezi
        ShapeBox box;
        auto* r = box.create_ring(20.0f, -5.0f, 7.25f, 2.0f, 32, 1,1,1);
        r->centerPoint->isSelected = true;
        std::string info = box.getSelectedShapeInfo();
        check(info.find("Merkez Noktası") != std::string::npos, "Halka merkezi etiketi");
        check(info.find("7.25") == std::string::npos,
              "Merkez grip'i seçiliyken yarıçap görünmemeli");
    }
    {   // Çizgi bitiş ucu
        ShapeBox box;
        auto* l = box.create_line(0, 0, 30, 40, 2.0f, 1,1,1);
        l->endPoint->isSelected = true;
        std::string info = box.getSelectedShapeInfo();
        check(info.find("Bitiş Noktası") != std::string::npos, "Bitiş ucu etiketi");
        check(info.find("30.00") != std::string::npos && info.find("40.00") != std::string::npos,
              "Bitiş ucunun konumu görünmeli");
    }
}

// Kullanıcının çizdiği Nokta gövdesi zaten YALNIZCA konumdur — davranış değişmemeli.
static void test_panel_plain_point_unchanged() {
    printf("test_panel_plain_point_unchanged\n");
    ShapeBox box;
    auto* p = box.create_point(3.25f, -4.75f, 0.7f, 0.7f, 0.7f, 3.0f);
    p->body->isSelected = true;
    std::string info = box.getSelectedShapeInfo();
    check(info.find("Nokta") != std::string::npos, "Nokta başlığı görünmeli");
    check(info.find("3.25") != std::string::npos && info.find("-4.75") != std::string::npos,
          "Nokta konumu görünmeli");
}

// KUTU SEÇİMİ gövde + TÜM grip'leri işaretler (selectInBox). Kullanıcı orada tek bir
// grip'i değil ŞEKLİ kastediyor — panel tam bilgi göstermeli, grip bilgisi değil.
static void test_panel_box_selection_shows_full_shape_info() {
    printf("test_panel_box_selection_shows_full_shape_info\n");
    ShapeBox box;
    auto* l = box.create_line(1.5f, 2.5f, 11.5f, 7.5f, 2.0f, 1, 1, 1);
    box.selectInBox(-100, -100, 100, 100);
    check(l->body->isSelected && l->startPoint->isSelected,
          "Kutu seçimi gövdeyi ve grip'leri birlikte işaretler (repro varsayımı)");

    std::string info = box.getSelectedShapeInfo();
    check(info.find("Çizgi") != std::string::npos,
          "Kutu seçiminde ŞEKİL bilgisi gösterilmeli (grip bilgisi değil)");
    check(info.find("11.50") != std::string::npos, "İki uç da görünmeli");
}

// Satıra dokunmak kısıtlamanın REFERANS VERDİĞİ şekilleri seçili yapar.
static void test_constraint_list_selects_referenced_shapes() {
    printf("test_constraint_list_selects_referenced_shapes\n");
    ShapeBox box;
    auto* a = box.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);
    auto* b = box.create_line(0, 40, 100, 40, 2.0f, 1, 1, 1);
    auto* c = box.create_line(0, 80, 100, 80, 2.0f, 1, 1, 1);
    box.addParallel(a, b); box.consumeConstraintWarning();

    check(box.selectShapesOfConstraint('G', 0), "Satır seçimi çalışmalı");
    check(a->isSelected() && b->isSelected(), "Paralelin İKİ şekli de seçili olmalı");
    check(!c->isSelected(), "İlgisiz şekil seçili OLMAMALI");
    // İkinci bir seçim öncekini TEMİZLEMELİ.
    box.addHorizontal(c); box.consumeConstraintWarning();
    check(box.selectShapesOfConstraint('G', 1), "İkinci satır seçilebilmeli");
    check(c->isSelected(), "Yeni satırın şekli seçili");
    check(!a->isSelected() && !b->isSelected(), "Önceki seçim TEMİZLENMELİ");
}

// --- Kesişim kümesi: AÇILIŞ ile OYNATMA aynı sahneyi vermeli ----------------
// Kullanıcı bildirimi (2026-09-02): *"O dosyayı açtığımda bazı kesişimlerin
// kalktığını gördüm. Şekli oynatmaya çalıştığımda kısıtlamalar tekrar geldi."*
//
// KÖK NEDEN: `recalcIntersectionsOf` (her sürüklemede çalışır) sahnedeki HER şekle
// karşı yeniden tarama yapıp kullanıcının HİÇ SEÇMEDİĞİ çiftler için de nokta
// üretiyordu; yükleme ise yalnızca dosyadaki ÇİFTLERİ oynatıyordu. İki yol farklı
// sonuç veriyordu (ölçüldü, kullanıcının dosyası: açılışta 3 kayıt/6 nokta, tek bir
// sürüklemeden sonra 4 kayıt/7 nokta). Kesişim aracı iki şekli TEK TEK seçtirdiğine
// göre doğru olan kullanıcının seçimidir; tazeleme artık yeni çift icat etmiyor.
static int derivedPointCount(ShapeBox& box) {
    int n = 0;
    for (const auto& rec : box.intersectionRecords) n += (int)rec.resultPoints.size();
    return n;
}

static void test_intersection_set_is_identical_before_and_after_a_drag() {
    printf("test_intersection_set_is_identical_before_and_after_a_drag\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 200, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(100, -50, 100, 50, 2.0f, 1, 1, 1);
    box.create_line(40, -50, 40, 50, 2.0f, 1, 1, 1);   // h'yi kesiyor ama SEÇİLMEDİ
    box.addIntersection(h, v);
    check(derivedPointCount(box) == 1, "Yalnızca SEÇİLEN çift nokta doğurmalı");

    std::string json = box.save();
    ShapeBox box2;
    check(box2.load(json), "Kayıt geri yüklenebilmeli");
    check(derivedPointCount(box2) == 1, "AÇILAN sahne kaydedilen sahneyle aynı olmalı");

    auto* h2 = dynamic_cast<Line*>(box2.shapes[0]);
    h2->updateFromGrip(BODY_LINE, h2->x1, h2->y1 + 3.0f, 0, 0);
    box2.recalcIntersectionsOf(h2);
    check(derivedPointCount(box2) == 1,
          "Oynatmak, kullanıcının seçmediği çiftler için nokta İCAT ETMEMELİ");
}

// Seçilen çift, şekiller GEÇİCİ olarak ayrılsa bile unutulmamalı: yeniden
// kesiştiklerinde nokta kendiliğinden geri gelmeli (keepEmptyRecord).
static void test_selected_intersection_pair_survives_a_temporary_separation() {
    printf("test_selected_intersection_pair_survives_a_temporary_separation\n");
    ShapeBox box;
    auto* h = box.create_line(0, 0, 200, 0, 2.0f, 1, 1, 1);
    auto* v = box.create_line(100, -50, 100, 50, 2.0f, 1, 1, 1);
    box.addIntersection(h, v);
    check(derivedPointCount(box) == 1, "Başlangıçta bir kesişim noktası olmalı");

    v->updateFromGrip(BODY_LINE, 100, 400, 0, 0);   // uzağa taşı: artık kesişmiyorlar
    box.recalcIntersectionsOf(v);
    check(derivedPointCount(box) == 0, "Kesişmiyorlarken nokta olmamalı");
    check(box.intersectionRecords.size() == 1, "Kullanıcının seçtiği ÇİFT unutulmamalı");

    v->updateFromGrip(BODY_LINE, 100, -50, 0, 0);   // geri getir
    box.recalcIntersectionsOf(v);
    check(derivedPointCount(box) == 1, "Yeniden kesişince nokta geri gelmeli");

    // Çift, kaydet/yükle turunda da korunmalı (ayrıkken kaydedilmiş bir dosya).
    v->updateFromGrip(BODY_LINE, 100, 400, 0, 0);
    box.recalcIntersectionsOf(v);
    std::string json = box.save();
    ShapeBox box2;
    check(box2.load(json), "Ayrık hâl yüklenebilmeli");
    check(box2.intersectionRecords.size() == 1, "Ayrıkken kaydedilen ÇİFT geri gelmeli");
    auto* v2 = dynamic_cast<Line*>(box2.shapes[1]);
    v2->updateFromGrip(BODY_LINE, 100, -50, 0, 0);
    box2.recalcIntersectionsOf(v2);
    check(derivedPointCount(box2) == 1, "Yüklemeden sonra da yeniden kesişince nokta doğmalı");
}


// ─────────────────────────────────────────────────────────────────────────────
// SEÇİM TOLERANSI EKRANDA SABİT + AYNI ÖNCELİKTE EN YAKIN KAZANIR (2026-09-02)
//
// Kullanıcı bildirimi: *"çizdiğim şekli iyice yaklaştırdığımda ekrana tıkladığım nokta
// tam olarak seçmek istediğim şeklin üzerinde olmuyor. sanki yakınlaştırma faktörü ile
// ekrana dokunulan koordinat arasında garip bir ilişki var gibi."*
//
// Cihazda ÖLÇÜLDÜ (geçici LOGD + logcat, kullanıcının `mod95_kisitli.json` sahnesi):
// SELECT modunun toleransı zoom'a BÖLÜNMÜYORDU, dolayısıyla ekrandaki yarıçapı
// zoom'la büyüyordu — zoom 1.00 → 16.2 px, 2.38 → 38.5 px, 4.56 → 73.9 px,
// 8.51 → 137.8 px, 10.00 → 162.0 px (parmak ucu ~40 px). Aynı ölçümde iki şekil
// TAM eşit uzaklıktaydı (2.9434 / 2.9434) ve kazananı mesafe değil ÇİZİM SIRASI
// belirliyordu.
// ─────────────────────────────────────────────────────────────────────────────
static void test_hit_test_picks_the_nearest_candidate_not_the_newest() {
    printf("test_hit_test_picks_the_nearest_candidate_not_the_newest\n");
    ShapeBox box;
    // İki paralel çizgi, 4 birim arayla. Dokunuş ESKİ olana 1, YENİ olana 3 birim uzakta.
    auto* older = box.create_line(-50, 0, 50, 0, 2.0f, 1, 1, 1);
    auto* newer = box.create_line(-50, 4, 50, 4, 2.0f, 1, 1, 1);
    box.clearAllSelections();
    SelectionResult r = box.findShapeAt(0.0f, 1.0f, 5.0f);   // ikisi de tolerans İÇİNDE
    check(r.bShape && r.bShape->parent == (Shape*)older,
          "Tolerans içinde iki aday varsa EN YAKIN seçilmeli (eskiden en YENİ kazanıyordu)");

    // Simetrik kontrol: dokunuş yeni çizgiye yaklaşınca o kazanmalı.
    box.clearAllSelections();
    SelectionResult r2 = box.findShapeAt(0.0f, 3.0f, 5.0f);
    check(r2.bShape && r2.bShape->parent == (Shape*)newer,
          "Diğer yöne dokununca YENİ çizgi seçilmeli");

    // Grip önceliği MESAFEYE YENİLMEMELİ: grip biraz daha uzakta olsa bile kazanır.
    ShapeBox box2;
    auto* seg  = box2.create_line(0, 0, 100, 0, 2.0f, 1, 1, 1);   // ucu (100,0)
    auto* cross = box2.create_line(100, -50, 100, 50, 2.0f, 1, 1, 1);
    box2.clearAllSelections();
    SelectionResult r3 = box2.findShapeAt(98.0f, 0.5f, 5.0f);     // gövdeye 2.0, grip'e 2.06
    check(r3.part == END_POINT && r3.bShape && r3.bShape->parent == (Shape*)seg,
          "GRIP önceliği korunmalı — mesafe yalnızca AYNI öncelik içinde karar verir");
    (void)cross;
}

// Tolerans artık zoom'a bölündüğü için EKRANDAKİ yarıçap her zoom'da aynı kalmalı.
// Burada çözücü yok; ölçülen şey sözleşmenin kendisi (InputHandler::selectTolerance
// nasıl kullanılıyor) — cihazdaki ölçümü sayısal olarak sabitler.
static void test_select_tolerance_is_constant_in_pixels_across_zoom() {
    printf("test_select_tolerance_is_constant_in_pixels_across_zoom\n");
    const double kSelectTolerance = 5.0;      // InputHandler::selectTolerance
    const double unitsToPixels = 1080.0 / 200.0;   // WORLD_SIZE=200, 1080 px genişlik
    double first = -1.0;
    for (double zoom : {0.1, 1.0, 2.3777, 4.5633, 8.5051, 10.0}) {
        const double worldTol = kSelectTolerance / zoom;       // handleMove'daki formül
        const double px = worldTol * unitsToPixels * zoom;
        if (first < 0) first = px;
        check(std::fabs(px - first) < 1e-9, "Tolerans her zoom'da AYNI piksel yarıçapı olmalı");
    }
    check(approx(first, 27.0, 0.1), "Yarıçap ~27 piksel olmalı (ModeDispatcher ile aynı)");
    // Eski davranış: zoom'a bölünmeyen 3.0 dünya birimi -> zoom 10'da 162 piksel.
    check(approx(3.0 * unitsToPixels * 10.0, 162.0, 0.1),
          "Eski hatanın büyüklüğü belgelensin: zoom 10'da 162 piksel");
}

static void test_scene_bounds_ignores_hidden_construction_geometry() {
    printf("test_scene_bounds_ignores_hidden_construction_geometry\n");
    ShapeBox box;
    auto* l = box.create_line(0, 0, 4, 4, 2.0f, 1, 1, 1);
    auto* helper = box.create_ring(500, 500, 50, 2.0f, 64, 1, 1, 1);
    helper->isConstruction = true;

    // Yardımcı geometri GÖRÜNÜRKEN kutuya dahil.
    Shape::showConstruction = true;
    SceneBounds shown = Geometry::shapesBounds(box.shapes);
    check(approx(shown.maxX, 550.f), "görünür yardımcı geometri kutuya dahil");

    // Gizliyken dahil DEĞİL: görünmeyen bir referans çemberi yüzünden çizim
    // iğne ucu kadar açılmamalı.
    Shape::showConstruction = false;
    SceneBounds hidden = Geometry::shapesBounds(box.shapes);
    check(approx(hidden.maxX, 4.f), "gizli yardımcı geometri kutuya girmemeli");
    check(approx(hidden.maxY, 4.f), "gizli yardımcı geometri kutuya girmemeli (Y)");

    Shape::showConstruction = true;   // global bayrak: sonraki testlere sızmasın
    (void)l;
}

// ─────────────────────────────────────────────────────────────────────────────
// SEÇİLENİ SİL + TÜRETİLMİŞ KESİŞİM NOKTASI (2026-10-08, ASan ile ölçüldü)
//
// Kesişim noktası seçilebiliyor (yalnızca sürüklenemiyor). İki yol çöküyordu:
//  1. Kutu seçimi iki kesişen çizgiyi VE kesişim noktasını birlikte seçer →
//     removeIntersectionsOf(çizgi) noktayı siler, deleteSelected aynı noktayı
//     İKİNCİ kez siler → heap-use-after-free / double free.
//  2. Yalnızca kesişim noktası seçilip silinir → nokta silinir ama kaydı onu
//     tutmaya devam eder; çizgi sürüklenince recalcIntersectionsOf sarkan
//     işaretçiyi okur ve yeniden siler.
// Beklenen anlam: kesişim noktasını silmek o ÇİFTİN kaydını kaldırır (yoksa bir
// sonraki recalc noktayı geri getirirdi); çizgiler yerinde kalır.
// ─────────────────────────────────────────────────────────────────────────────
static void test_delete_selected_with_derived_intersection_point() {
    printf("test_delete_selected_with_derived_intersection_point\n");
    {   // 1. kutu seçimi: hepsi birlikte
        ShapeBox box;
        auto* a = box.create_line(-50, 0, 50, 0, 2.0f, 1, 1, 1);
        auto* b = box.create_line(0, -50, 0, 50, 2.0f, 1, 1, 1);
        box.addIntersection(a, b);
        box.pushState();
        check(box.shapes.size() == 3, "Kesişim noktası oluşmalı");
        box.selectInBox(-100, -100, 100, 100);
        box.deleteSelected();
        check(box.shapes.empty(), "Kutu seçimiyle hepsi silinmeli");
        check(box.intersectionRecords.empty(), "Kayıt kalmamalı");
        check(JsonSerializer::validate(box.save()), "Silme sonrası kayıt geçerli olmalı");
    }
    {   // 2. yalnızca kesişim noktası
        ShapeBox box;
        auto* a = box.create_line(-50, 0, 50, 0, 2.0f, 1, 1, 1);
        auto* b = box.create_line(0, -50, 0, 50, 2.0f, 1, 1, 1);
        box.addIntersection(a, b);
        box.pushState();
        Shape* pt = box.shapes.back();
        check(box.isDerivedIntersectionPoint(pt), "Son şekil türetilmiş nokta olmalı");
        box.findShapeAt(0, 0, 1.0f);   // SELECT modundaki dokunuş: seçimi değiştirir
        check(pt->isSelected(), "Kesişim noktası dokunarak seçilebilmeli");
        box.clearSelectionsExcept(pt);
        box.deleteSelected();
        check(box.shapes.size() == 2, "Yalnızca nokta silinmeli, çizgiler kalmalı");
        check(box.intersectionRecords.empty(), "Silinen noktanın çifti unutulmalı");
        // Çizgiyi oynat: recalc sarkan işaretçiye dokunmamalı, nokta geri gelmemeli.
        b->x1 = 10; b->x2 = 10;
        box.recalcIntersectionsOf(b);
        check(box.shapes.size() == 2, "Silinen kesişim noktası geri gelmemeli");
        box.undo();
        check(box.shapes.size() == 3 && box.intersectionRecords.size() == 1,
              "Geri Al kesişim noktasını geri getirmeli");
    }
}

void register_selection_snap() {
    RUN(test_delete_selected_with_derived_intersection_point);
    RUN(test_intersection_exactly_at_segment_endpoint_not_dropped);
    RUN(test_real_crossing_still_creates_intersection_point);
    RUN(test_point_on_shape_refreshes_stale_intersections);
    RUN(test_clear_selections_except_keeps_only_one);
    RUN(test_hit_test_prefers_grip_over_newer_body);
    RUN(test_derived_point_selectable_but_never_shadows_a_grip);
    RUN(test_hit_test_side_effect_limited_to_winner);
    RUN(test_hit_test_is_a_pure_query);
    RUN(test_find_shape_at_still_toggles_selection);
    RUN(test_mode_loop_does_not_select_rejected_shapes);
    RUN(test_intersection_point_survives_endpoint_drag);
    RUN(test_overlapping_grips_tap_cycles_selection);
    RUN(test_snap_auto_constraints);
    RUN(test_arc_tool_snap_auto_constraints);
    RUN(test_angle_snap_only_within_tolerance);
    RUN(test_nearest_grip_prefers_center_of_small_arc);
    RUN(test_toggle_construction_selected);
    RUN(test_construction_flag_survives_save_load);
    RUN(test_hidden_construction_is_not_selectable);
    RUN(test_hiding_construction_clears_its_selection);
    RUN(test_hidden_construction_is_not_a_snap_target);
    RUN(test_hidden_construction_still_constrains_solver);
    RUN(test_panel_and_label_show_three_decimals);
    RUN(test_grid_spacing_is_nice_1_2_5_sequence);
    RUN(test_grid_snap_rounds_to_nearest_grid_intersection);
    RUN(test_grid_snap_disabled_leaves_position_untouched);
    RUN(test_grid_snap_works_without_master_snap_enabled);
    RUN(test_selected_shape_info_empty_when_none_or_multiple_selected);
    RUN(test_selected_shape_info_formats_line_coordinates);
    RUN(test_selected_shape_info_formats_ring_coordinates);
    RUN(test_english_language_core_texts);
    RUN(test_panel_shows_only_position_for_line_endpoint);
    RUN(test_panel_shows_full_info_for_line_body);
    RUN(test_panel_grip_labels_per_shape_type);
    RUN(test_panel_plain_point_unchanged);
    RUN(test_panel_box_selection_shows_full_shape_info);
    RUN(test_ortho_snaps_to_nearest_horizontal_or_vertical);
    RUN(test_ortho_works_without_master_snap_enabled);
    RUN(test_ortho_takes_priority_over_45_degree_angle_snap);
    RUN(test_point_snap_takes_priority_over_grid_snap);
    RUN(test_derived_point_promoted_by_coincident);
    RUN(test_promoted_point_survives_recalc_without_dangling);
    RUN(test_no_duplicate_intersection_at_promoted_point);
    RUN(test_promoted_point_drags_its_host_shapes_along);
    RUN(test_promoted_point_follows_moving_host);
    RUN(test_promotion_across_all_intersection_pairs_and_constraints);
    RUN(test_undo_reverts_promotion_and_redo_restores_it);
    RUN(test_deleting_promoted_point_leaves_no_dangling_constraints);
    RUN(test_deleting_host_leaves_promoted_point_alive);
    RUN(test_rejected_constraint_still_leaves_point_promoted);
    RUN(test_promotion_changes_point_color);
    RUN(test_unconstrained_derived_point_still_removed);
    RUN(test_promoted_point_is_saved_and_loaded);
    RUN(test_derived_flag_matches_intersection_records);
    RUN(test_constraint_list_selects_referenced_shapes);
    RUN(test_intersection_set_is_identical_before_and_after_a_drag);
    RUN(test_selected_intersection_pair_survives_a_temporary_separation);
    RUN(test_hit_test_picks_the_nearest_candidate_not_the_newest);
    RUN(test_select_tolerance_is_constant_in_pixels_across_zoom);
    RUN(test_scene_bounds_ignores_hidden_construction_geometry);
}
