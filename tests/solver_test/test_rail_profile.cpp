// test_rail_profile.cpp — konu dosyası (tools/split_tests.py ile main.cpp'den çıkarıldı, 2026-11-19; testler AYNEN).
// Yeni test: işlevi buraya ekle + register_rail_profile() içine RUN(test_adi); yaz.
#include "test_common.h"


// KULLANICI BİLDİRİMİ (2026-08-29): "O iki çizginin arasına 60 derece açı verdim ve o
// şekilde kaydırmayı denedim. Yatay çizgi üzerinde BİR YERE KADAR kayıyor ama bir yerden
// sonra KISIT HATASI veriyor. Kesişen nokta çizginin UCUNA GELMEDEN veriyor bu hatayı."
//
// KÖK NEDEN: GC_ANGLE'ın residual'ı İŞARETLİ/YÖNLÜdür — "menteşe"nin (pivot) hangi uç
// olduğuna ve referans çizginin hangi IŞINININ kullanılacağına bağlı. Bu iki seçim
// TOPOLOJİK bir sinyalle (çakışıklık grubu üyeliği) yapılıyor, o yoksa MESAFE sezgisine
// düşülüyordu. PointOnShape ekleminde çakışıklık grubu YOK — dolayısıyla mesafe sezgisi
// devreye giriyor ve o sezgi, rayın KENDİ UÇLARINA olan mesafeyi kıyaslıyor. Eklem rayın
// ORTASINI geçince sıra değişiyor, hedef yön 180° dönüyor: çizgi ya rayın öbür tarafına
// AYNALANIYOR ya da istek REDDEDİLİYOR. Kullanıcının "uca gelmeden" demesinin sebebi
// buydu — kırılma noktası rayın UCU değil, ORTASI.
// ÖLÇÜLDÜ: tek bir sürüklemede pivot bayrakları dört kombinasyonun hepsine girip
// çıkıyordu; açı 60° → 41.6°'ye bozuluyor, boy 95 → 124'e çıkıyordu.
//
// DÜZELTME İKİ PARÇA:
//  1) PointOnShape da TOPOLOJİK bir menteşe sinyali sayılıyor (pointOnShapeLinksEnd) —
//     mesafe sezgisine hiç düşülmüyor.
//  2) T-EKLEMİNDE (eklem rayın ORTASINDA, paylaşılan köşe YOK) referans ışının yönü
//     geometrik olarak belirsiz; belirsizlik MEVCUT yapılandırmaya yakın olan seçilerek
//     çözülüyor, böylece sürükleme boyunca DEĞİŞMİYOR.
static void test_angled_joint_slides_along_rail_without_flipping() {
    printf("test_angled_joint_slides_along_rail_without_flipping\n");
    // Eklemin BAŞLANGIÇ konumu (rayın solunda / ortasında / sağında) ve sürükleme yönü
    // taranıyor: hata tam olarak rayın ORTASI geçilirken tetikleniyordu.
    for (int attachEnd = 0; attachEnd <= 1; attachEnd++)
     for (int dir = -1; dir <= 1; dir += 2)
      for (float jointX : { 60.0f, 150.0f, 250.0f }) {
        ShapeBox box;
        auto* h = box.create_line(0, 0, 300, 3, 2.0f, 1, 1, 1);
        check(box.addHorizontal(h), "Yatay verilebilmeli");
        box.consumeConstraintWarning();
        // ~60°'lik, sol yukarıdan sağ aşağıya bir çizgi; eklem aşağıda, ray üzerinde.
        float farX = jointX - 47.5f, farY = 1.5f + 82.3f;
        auto* a = attachEnd ? box.create_line(farX, farY, jointX, 2.0f, 2.0f, 1, 1, 1)
                            : box.create_line(jointX, 2.0f, farX, farY, 2.0f, 1, 1, 1);
        ShapeType g = attachEnd ? END_POINT : START_POINT;
        check(box.addPointOnShape(a, g, h), "Nokta şekil üzerinde eklenebilmeli");
        check(box.addAngle(h, a, CMC_GRIP, 60.0f), "60° açı verilebilmeli");
        box.consumeConstraintWarning();

        double ang0 = undirectedAngle(h, a);
        double len0 = lineLen(a);
        float side0 = (attachEnd ? a->y1 : a->y2) - h->y1;   // uzak uç rayın hangi tarafında
        double wx, wy; box.getGripPosition(a, g, wx, wy);

        DeviceDrag d = deviceDragBegin(box, a, g, wx, wy);
        for (int k = 1; k <= 40; k++)
            deviceDragFrame(d, wx + dir * k * 4.0f, wy + ((k % 2 == 0) ? 0.4f : -0.3f));
        check(d.rejected == 0,
              "Eklemi ray boyunca kaydırmak ÇELİŞKİ vermemeli (rayın ORTASI geçilirken reddediliyordu)");
        float side1 = (attachEnd ? a->y1 : a->y2) - h->y1;
        check(side0 * side1 > 0.0f,
              "Çizgi rayın ÖBÜR tarafına AYNALANMAMALI (pivot sezgisi 180° dönüyordu)");
        check(approx(undirectedAngle(h, a), ang0, 0.5),
              "60° açı sürükleme boyunca korunmalı (60° → 41.6°'ye bozuluyordu)");
        check(approx(lineLen(a), len0, 1.5),
              "Çizginin boyu korunmalı (95 → 124'e çıkıyordu)");
        double gx, gy; box.getGripPosition(a, g, gx, gy);
        check(approx(gx, wx + dir * 160.0, 2.0), "Eklem parmağı SONUNA KADAR takip etmeli");
      }
}

// ÜÇ çizgili tam senaryo: iki eğik çizgi de yatay raya bağlı. Birini kaydırmak ÖTEKİNİ
// kıpırdatmamalı ve kaydırılan eklem raydan KOPMAMALI.
static void test_two_joints_on_one_rail_slide_independently() {
    printf("test_two_joints_on_one_rail_slide_independently\n");
    for (int a2 = 0; a2 <= 1; a2++)
     for (int dragThird = 0; dragThird <= 1; dragThird++)
      for (int dir = -1; dir <= 1; dir += 2) {
        ShapeBox box;
        auto* h = box.create_line(0, 0, 300, 3, 2.0f, 1, 1, 1);
        box.addHorizontal(h);
        box.consumeConstraintWarning();
        auto* l2 = box.create_line(102.5f, 84.0f, 150.0f, -4.0f, 2.0f, 1, 1, 1);  // ray AŞILIYOR
        box.addPointOnShape(l2, END_POINT, h);
        if (a2) box.addAngle(h, l2, CMC_GRIP, 60.0f);
        box.consumeConstraintWarning();
        auto* l3 = box.create_line(182.5f, 84.0f, 230.0f, -4.0f, 2.0f, 1, 1, 1);  // ray AŞILIYOR
        box.addPointOnShape(l3, END_POINT, h);
        box.consumeConstraintWarning();

        Line* dragged = dragThird ? l3 : l2;
        Line* other   = dragThird ? l2 : l3;
        float o1x = other->x1, o1y = other->y1, o2x = other->x2, o2y = other->y2;
        float railY = h->y1;
        double len0 = lineLen(dragged);

        double wx, wy;
        check(box.getGripPosition(dragged, END_POINT, wx, wy), "Eklem okunabilmeli");
        // Eklemi tıklayınca gerçekten ÇİZGİNİN grip'i seçilmeli (hayalet nokta yok)
        SelectionResult sel = box.findShapeAt(wx, wy, 8.0f);
        check(sel.bShape && sel.bShape->parent == dragged,
              "Eklemde çizginin kendisi seçilmeli (hayalet nokta gölgelemiyor)");

        DeviceDrag d = deviceDragBegin(box, dragged, END_POINT, wx, wy);
        for (int k = 1; k <= 20; k++)
            deviceDragFrame(d, wx + dir * k * 5.0f, wy + ((k % 2 == 0) ? 0.4f : -0.3f));

        check(d.rejected == 0, "Kaydırma çelişki vermemeli");
        double gx, gy; box.getGripPosition(dragged, END_POINT, gx, gy);
        check(approx(gy, railY, 0.2), "Sürüklenen eklem RAYDAN KOPMAMALI");
        check(approx(gx, wx + dir * 100.0, 2.0), "Eklem parmağı takip etmeli");
        check(approx(lineLen(dragged), len0, 1.5), "Sürüklenen çizginin boyu korunmalı");
        check(std::fmax(std::hypot(other->x1 - o1x, other->y1 - o1y),
                        std::hypot(other->x2 - o2x, other->y2 - o2y)) < 0.5,
              "ÖTEKİ eğik çizgi KIPIRDAMAMALI");
      }
}

// EMÜLATÖR TURUNDA ÖLÇÜLDÜ (2026-11-03): sabitlenmiş bir nokta SERBEST bir rayın üzerine
// alınamıyordu — ray donduruluyordu. Ray noktaya gelmeli, nokta yerinde kalmalı.
static void test_point_on_shape_fixed_point_free_rail_accepted() {
    printf("test_point_on_shape_fixed_point_free_rail_accepted\n");
    ShapeBox box;
    auto* rail = box.create_line(-100, 40, 100, 40, 2.0f, 1, 1, 1);
    auto* p = box.create_point(0, 0, 1, 1, 1, 5.0f);
    box.addCoincidentToAxis(CMC_ORIGIN, p, BODY_POINT);
    check(box.addPointOnShape(p, BODY_POINT, rail), "Serbest ray sabit noktaya gelebilmeli");
    check(!box.hasPendingConstraintWarning(), "Meşru istek uyarı üretmemeli");
    check(approx(p->x, 0.0, 1e-3) && approx(p->y, 0.0, 1e-3), "Nokta orijinde kalmalı");
    double cross = (rail->x2 - rail->x1) * (p->y - rail->y1) - (rail->y2 - rail->y1) * (p->x - rail->x1);
    double len = std::hypot(rail->x2 - rail->x1, rail->y2 - rail->y1);
    check(len > 1.0 && std::fabs(cross / len) < 1e-2, "Nokta GERÇEKTEN rayın üzerinde olmalı");
}

// REGRESYON KORUMASI: yeni rijit-götürme dalı, ray+bağlı-çizgi senaryosunu BOZMAMALI.
// (İlk denemede çift sayma yüzünden ray 50 birim yerine 525 birim gidiyordu.)
static void test_dragging_rail_moves_attached_line_without_runaway() {
    printf("test_dragging_rail_moves_attached_line_without_runaway\n");
    ShapeBox box;
    auto* rail = box.create_line(-100, 0, 200, 0, 2.0f, 1, 1, 1);
    box.addHorizontal(rail);
    auto* diag = box.create_line(40, 80, 100, 0, 2.0f, 1, 1, 1);
    box.addPointOnShape(diag, END_POINT, rail);
    const double len0 = std::hypot(diag->x2-diag->x1, diag->y2-diag->y1);

    const int N = 20;
    for (int i = 1; i <= N; i++) {
        rail->updateFromGrip(BODY_LINE, rail->x1, rail->y1 + 50.0f / N, 0, 0);
        box.enforceConstraints(rail, BODY_LINE);
    }
    check(approx(rail->y1, 50.0, 0.5),
          "Ray TAM 50 birim gitmeli — ne fazla ne eksik (çift sayma yok)");
    check(std::fabs(diag->y2 - rail->y1) < 0.5,
          "Bağlı uç ray üzerinde kalmalı");
    check(approx(std::hypot(diag->x2-diag->x1, diag->y2-diag->y1), len0, 3.0),
          "Bağlı çizginin boyu makul kalmalı (kopup uzamamalı)");
}

// Kurulum: dördüncü eleman profili gerçekten KAPATIYOR ve tüm ölçüler oturuyor.
static void test_rail_profile_builds_closed_and_dimensioned() {
    printf("test_rail_profile_builds_closed_and_dimensioned\n");
    ShapeBox box;
    RailProfile p = buildRailProfile(box, false);
    check((int)box.shapes.size() == 4, "Dört şekil olmalı");
    check((int)box.coincidentGroups.size() == 2, "İki tepe eklemi olmalı");
    check((int)box.geometricConstraints.size() == 7,
          "7 geometrik kısıt: 2 Horizontal + 2 PointOnShape + 2 Angle + 1 Length");
    checkProfileIntact(box, p, 100.0, "kurulum");
}

// Üst çizgiyi gövdesinden sürükle: hiçbir şey ÇİVİLİ olmadığı için tüm takım
// (ray dahil) birlikte gelir — ve bütün kısıtlar korunur.
static void test_rail_profile_rides_along_when_top_dragged() {
    printf("test_rail_profile_rides_along_when_top_dragged\n");
    ShapeBox box;
    RailProfile p = buildRailProfile(box, false);
    float railY0 = p.h->y1;

    DeviceDrag d = deviceDragBegin(box, p.t, BODY_LINE, p.t->x1, p.t->y1);
    for (int k = 1; k <= 20; k++) deviceDragFrame(d, p.t->x1 + 3.0f, p.t->y1 + 1.0f);

    check(d.rejected == 0, "Hiçbir kare reddedilmemeli");
    check(p.h->y1 > railY0 + 1.0, "Ray çivili değilken tüm takım birlikte gelmeli");
    checkProfileIntact(box, p, 100.0, "üst gövde sürüklemesi");
}

// Ray üzerindeki eklemi kaydır: profil ray boyunca kayar, açılar ve kapanma durur.
static void test_rail_profile_joint_slides_along_rail() {
    printf("test_rail_profile_joint_slides_along_rail\n");
    ShapeBox box;
    RailProfile p = buildRailProfile(box, false);
    double wx, wy;
    check(box.getGripPosition(p.l2, END_POINT, wx, wy), "Sol eklem okunabilmeli");

    DeviceDrag d = deviceDragBegin(box, p.l2, END_POINT, wx, wy);
    for (int k = 1; k <= 20; k++) deviceDragFrame(d, wx + k * 4.0f, wy + ((k % 2) ? 0.3f : -0.2f));

    check(d.rejected == 0, "Kaydırma çelişki vermemeli");
    check(p.l2->x2 > wx + 50.0, "Eklem gerçekten ray boyunca kaymış olmalı");
    checkProfileIntact(box, p, 100.0, "eklem kaydırma");
}

// Rayın KENDİSİNİ aşağı çek: üzerinde duran profil onu takip etmeli.
static void test_rail_profile_follows_when_rail_dragged() {
    printf("test_rail_profile_follows_when_rail_dragged\n");
    ShapeBox box;
    RailProfile p = buildRailProfile(box, false);
    double height0 = p.t->y1 - p.h->y1;

    DeviceDrag d = deviceDragBegin(box, p.h, BODY_LINE, p.h->x1, p.h->y1);
    for (int k = 1; k <= 15; k++) deviceDragFrame(d, p.h->x1, p.h->y1 - 2.0f);

    check(d.rejected == 0, "Ray sürüklemesi çelişki vermemeli");
    check(p.h->y1 < -5.0, "Ray gerçekten aşağı inmiş olmalı");
    // Yükseklik serbest bir DOF olduğu için sürüklemenin ilk karelerinde bir miktar
    // OTURUYOR (ölçüldü: 75.70 → 76.34, sonra sabitleniyor) — profil rayı takip
    // ediyor, yüksekliği "kilitli" değil.
    printf("  profil yüksekliği %.4f → %.4f (fark %+.4f)\n", height0, p.t->y1 - p.h->y1, p.t->y1 - p.h->y1 - height0);
    check(approx(p.t->y1 - p.h->y1, height0, 1.0), "Profil rayla birlikte inmeli");
    checkProfileIntact(box, p, 100.0, "ray sürüklemesi");
}

// Ray ÇİVİLİ olsa bile profilin YÜKSEKLİĞİ serbesttir (bacak boyu kısıtsız).
// Bu bir hata değil EKSİK ÖLÇÜdür — kayıt altına alınıyor.
static void test_anchored_rail_profile_height_is_still_a_free_dof() {
    printf("test_anchored_rail_profile_height_is_still_a_free_dof\n");
    ShapeBox box;
    RailProfile p = buildRailProfile(box, true);      // ray çivili
    float railY0 = p.h->y1;
    double height0 = p.t->y1 - p.h->y1;

    DeviceDrag d = deviceDragBegin(box, p.t, BODY_LINE, p.t->x1, p.t->y1);
    for (int k = 1; k <= 20; k++) deviceDragFrame(d, p.t->x1 + 3.0f, p.t->y1 + 4.0f);

    check(d.rejected == 0, "Hiçbir kare reddedilmemeli");
    check(approx(p.h->y1, railY0, 0.15), "Çivili ray YERİNDE kalmalı");
    check(p.t->y1 - p.h->y1 > height0 + 50.0, "Yükseklik serbest DOF: profil yükselebilmeli");
    checkProfileIntact(box, p, 100.0, "çivili rayda yükseltme");
}

// Bütün profil kaydet/yükle turundan sağ çıkmalı ve yüklenen sahne HÂLÂ
// sürüklenebilmeli (kısıtlar yeni pointer'lara doğru bağlanmış olmalı).
static void test_rail_profile_survives_save_load_and_still_drags() {
    printf("test_rail_profile_survives_save_load_and_still_drags\n");
    ShapeBox box;
    buildRailProfile(box, false);
    int sh0 = (int)box.shapes.size(), gc0 = (int)box.geometricConstraints.size(),
        cg0 = (int)box.coincidentGroups.size();

    std::string json = box.save();
    box.clear();
    box.load(json);
    check((int)box.shapes.size() == sh0, "Şekil sayısı korunmalı");
    check((int)box.geometricConstraints.size() == gc0, "Geometrik kısıtlar korunmalı");
    check((int)box.coincidentGroups.size() == cg0, "Çakışıklık grupları korunmalı");

    RailProfile n;
    n.h  = dynamic_cast<Line*>(box.shapes[0]);
    n.l2 = dynamic_cast<Line*>(box.shapes[1]);
    n.l3 = dynamic_cast<Line*>(box.shapes[2]);
    n.t  = dynamic_cast<Line*>(box.shapes[3]);
    check(n.h && n.l2 && n.l3 && n.t, "Yüklenen dört şekil de Line olmalı");
    if (!n.h || !n.l2 || !n.l3 || !n.t) return;
    checkProfileIntact(box, n, 100.0, "yükleme");

    double wx, wy;
    check(box.getGripPosition(n.l2, END_POINT, wx, wy), "Eklem okunabilmeli");
    DeviceDrag d = deviceDragBegin(box, n.l2, END_POINT, wx, wy);
    for (int k = 1; k <= 15; k++) deviceDragFrame(d, wx + k * 4.0f, wy);
    check(d.rejected == 0, "Yükleme sonrası kaydırma çelişki vermemeli");
    checkProfileIntact(box, n, 100.0, "yükleme sonrası kaydırma");
}

// BEŞİNCİ ELEMAN: profilin İÇ TEĞET DAİRESİ — iki bacağa ve raya aynı anda teğet.
// Çözücü üç teğetliği birden oturtabilmeli (ölçülen sapma < 0.01).
static void test_inscribed_circle_tangent_to_both_legs_and_rail() {
    printf("test_inscribed_circle_tangent_to_both_legs_and_rail\n");
    ShapeBox box;
    RailProfile p = buildRailProfile(box, true);
    auto* c = box.create_ring(150, 45, 25, 2.0f, 64, 1, 1, 1);

    check(box.addTangent(c, p.l2), "Sol bacağa teğet olmalı");  box.consumeConstraintWarning();
    check(box.addTangent(c, p.l3), "Sağ bacağa teğet olmalı");  box.consumeConstraintWarning();
    check(box.addTangent(c, p.h),  "Raya teğet olmalı");        box.consumeConstraintWarning();

    check(approx(perpDist(c->x, c->y, p.l2), c->radius, 0.01), "Sol bacak teğetliği tam olmalı");
    check(approx(perpDist(c->x, c->y, p.l3), c->radius, 0.01), "Sağ bacak teğetliği tam olmalı");
    check(approx(perpDist(c->x, c->y, p.h),  c->radius, 0.01), "Ray teğetliği tam olmalı");
    check(c->radius > 1.0, "Daire sıfıra çökmemeli");
    checkProfileIntact(box, p, 100.0, "iç teğet daire");
}

// İç teğet dairenin YARIÇAPINI ölçüyle sabitlemek profili SÜRÜKLER: üç teğetlik
// de korunarak profil yeni yarıçapa uyum sağlamalı.
static void test_inscribed_circle_radius_dimension_reshapes_profile() {
    printf("test_inscribed_circle_radius_dimension_reshapes_profile\n");
    ShapeBox box;
    RailProfile p = buildRailProfile(box, true);
    auto* c = box.create_ring(150, 45, 25, 2.0f, 64, 1, 1, 1);
    box.addTangent(c, p.l2); box.consumeConstraintWarning();
    box.addTangent(c, p.l3); box.consumeConstraintWarning();
    box.addTangent(c, p.h);  box.consumeConstraintWarning();
    double height0 = p.t->y1 - p.h->y1;

    check(box.addRadius(c, 40.0f), "Yarıçap ölçüsü verilebilmeli");
    box.consumeConstraintWarning();

    check(approx(c->radius, 40.0, 0.05), "Yarıçap istenen değere gitmeli");
    check(approx(perpDist(c->x, c->y, p.l2), 40.0, 0.02), "Sol bacak teğetliği KORUNMALI");
    check(approx(perpDist(c->x, c->y, p.l3), 40.0, 0.02), "Sağ bacak teğetliği KORUNMALI");
    check(approx(perpDist(c->x, c->y, p.h),  40.0, 0.02), "Ray teğetliği KORUNMALI");
    check(!approx(p.t->y1 - p.h->y1, height0, 1.0), "Profil yeni yarıçapa uyum sağlamalı (yükseklik değişmeli)");
    checkProfileIntact(box, p, 100.0, "yarıçap ölçüsü");
}

// ÖLÇÜLEN KALİTE SINIRI (2026-08-31) — sürüklemede rayın yatayIığı bir miktar
// sürüklenir AMA BİRİKMEZ. Bu test o "birikmez"i KALICI olarak koruyor.
//
// Ölçüm: her biri 20 kare olan 12 ardışık gerçekçi sürükleme (ileri/geri, yukarı/
// aşağı) sonunda eğim ±0.109 bandında kalıyor (300 birimlik ray → ≤ 0.021°);
// sürükleme sayısıyla BÜYÜMÜYOR. Sebep: her dokunma karesi tek bir LM çağrısı
// koşturuyor, büyük bağlı bileşende tam yakınsamıyor — ama bir sonraki sürükleme
// hatayı devralıp büyütmüyor, aynı bandda yeniden kuruyor.
//
// NOT: parmak kalkarken (ACTION_UP, GLES_Renderer.cpp:201) KAPANIŞ ÇÖZÜMÜ YOK —
// yalnızca kesişimler yeniden hesaplanıyor. Ölçüldü: sürükleme sonuna tek bir
// `enforceConstraintsStrict` eklenirse eğim ~25× düşüyor (0.0565 → 0.0020), bedeli
// sürüklenen şeklin 0.17 birim oturması. Şu an EKLENMEDİ (sapma zaten görünmez).
// Bu test bandı korur: bir regresyon sapmayı büyütürse burada yakalanır.
static void test_rail_horizontality_drift_stays_bounded_across_repeated_drags() {
    printf("test_rail_horizontality_drift_stays_bounded_across_repeated_drags\n");
    ShapeBox box;
    RailProfile p = buildRailProfile(box, true);          // ray çivili
    check(approx(p.h->y1, p.h->y2, 0.001), "Kurulumda ray TAM yatay olmalı");

    double worst = 0.0;
    for (int n = 1; n <= 12; n++) {
        DeviceDrag d = deviceDragBegin(box, p.t, BODY_LINE, p.t->x1, p.t->y1);
        float dx = (n % 2) ?  3.0f : -3.0f;
        float dy = (n % 3) ?  4.0f : -4.0f;
        for (int k = 1; k <= 20; k++) deviceDragFrame(d, p.t->x1 + dx, p.t->y1 + dy);
        check(d.rejected == 0, "Hiçbir sürükleme karesi reddedilmemeli");
        worst = std::fmax(worst, std::fabs(p.h->y2 - p.h->y1));
    }
    // Ölçülen en kötü değer 0.109; 0.25 bandı regresyona yer bırakmadan güvenli.
    check(worst < 0.25, "Ray eğimi sürüklemeler boyunca SINIRLI kalmalı (birikmemeli)");
    checkProfileIntact(box, p, 100.0, "12 ardışık sürükleme");

    // Sapma KALICI bir bozulma değil: fazladan çözüm çağrıları onu geri topluyor.
    for (int i = 0; i < 5; i++) { box.enforceConstraintsStrict(p.h, NONE); box.consumeConstraintWarning(); }
    check(approx(p.h->y1, p.h->y2, 0.01), "Ek çözüm geçişleri rayı yeniden yataya oturtmalı");
}

void register_rail_profile() {
    RUN(test_point_on_shape_fixed_point_free_rail_accepted);
    RUN(test_angled_joint_slides_along_rail_without_flipping);
    RUN(test_two_joints_on_one_rail_slide_independently);
    RUN(test_dragging_rail_moves_attached_line_without_runaway);
    RUN(test_rail_profile_builds_closed_and_dimensioned);
    RUN(test_rail_profile_rides_along_when_top_dragged);
    RUN(test_rail_profile_joint_slides_along_rail);
    RUN(test_rail_profile_follows_when_rail_dragged);
    RUN(test_anchored_rail_profile_height_is_still_a_free_dof);
    RUN(test_rail_profile_survives_save_load_and_still_drags);
    RUN(test_inscribed_circle_tangent_to_both_legs_and_rail);
    RUN(test_inscribed_circle_radius_dimension_reshapes_profile);
    RUN(test_rail_horizontality_drift_stays_bounded_across_repeated_drags);
}
