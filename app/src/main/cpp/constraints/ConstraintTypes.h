#ifndef SIMPLE_SKETCH_CONSTRAINTTYPES_H
#define SIMPLE_SKETCH_CONSTRAINTTYPES_H

#include <vector>
#include <utility>
#include "../../primitives/Shape.h"

struct IntersectionRecord {
    Shape* shapeA;
    Shape* shapeB;
    std::vector<class Point*> resultPoints;
};

enum CoincidentMasterCategory { CMC_GRIP, CMC_ORIGIN, CMC_AXIS_X, CMC_AXIS_Y };

// Geometrik kısıtlama tipi
enum GeometricConstraintType {
    GC_HORIZONTAL, GC_VERTICAL, GC_PARALLEL, GC_EQUAL_LENGTH, GC_TANGENT,
    GC_LENGTH, GC_RADIUS, GC_DISTANCE_H, GC_DISTANCE_V, GC_DISTANCE_DIRECT,
    GC_ANGLE,
    // Nokta şekil ÜZERİNDE: shape'in gripA'sı, shapeB (Line/Arc/Ring)
    // eğrisi üzerinde kalır.
    GC_POINT_ON_SHAPE,
    // İki daire-tipi (Arc/Ring) şeklin yarıçapını eşitler — GC_EQUAL_LENGTH'in
    // daire karşılığı.
    GC_EQUAL_RADIUS,
    // İki daire-tipi (Arc/Ring) şeklin merkezini çakıştırır (yarıçapları farklı
    // kalabilir) — Coincident'ten farkı, iki AYRI şekil kalır (grip birleştirilmez),
    // sadece merkez koordinatları eşitlenir.
    GC_CONCENTRIC,
    // Bir grip'i (uç/merkez/bağımsız nokta) sahnede sabit bir (x,y) koordinatına
    // kilitler. shapeB YOK, tek şekil + tek grip (gripA) + hedef X/Y (value/valueY).
    GC_FIXED_POINT,
    // İKİ GRİP'i bir EKSENE göre birbirinin AYNADAKİ görüntüsü yapar.
    // shape/gripA = birinci nokta, shapeB/gripB = ikinci nokta,
    // axisShape = eksen Line'ı (ya da nullptr + axisRef = CMC_AXIS_X/CMC_AXIS_Y).
    // İKİ denklem: (1) iki noktanın ORTASI eksenin ÜZERİNDE, (2) [P1P2] eksene DİK.
    // "Sadece eksene eşit uzaklık" TEK denklem olurdu ve noktaların eksen boyunca
    // bağımsızca kaymasına izin verirdi — o simetri DEĞİLDİR; bu yüzden ikisi de var.
    GC_SYMMETRIC
};

struct GeometricConstraint {
    GeometricConstraintType type;
    Shape* shape;
    Shape* shapeB = nullptr; // GC_PARALLEL / GC_EQUAL_LENGTH / GC_EQUAL_RADIUS / GC_CONCENTRIC / GC_TANGENT / GC_DISTANCE_* / GC_ANGLE için ikinci şekil
    // Sadece GC_DISTANCE_* için: shape/shapeB'nin hangi grip'i ölçülüyor.
    // GC_DISTANCE_DIRECT'te shapeB bir Line VE gripB==NONE ise "noktadan çizgiye dik mesafe" anlamına gelir.
    ShapeType gripA = NONE, gripB = NONE;
    double value = 0.0f; // GC_LENGTH / GC_RADIUS / GC_DISTANCE_* / GC_ANGLE için hedef sayısal değer (açı: DERECE)
    // shapeB==nullptr olduğunda "ikinci taraf"ın ne olduğunu söyler:
    //   GC_ANGLE:      CMC_GRIP = Arc'ın kendi açısı (start->end süpürme, residual DEĞİL),
    //                  CMC_AXIS_X / CMC_AXIS_Y = bir Line'ın o eksene göre açısı.
    //   GC_DISTANCE_*: CMC_GRIP/CMC_ORIGIN = orijine mesafe (eski davranış),
    //                  CMC_AXIS_X = X eksenine, CMC_AXIS_Y = Y eksenine mesafe. Referans nokta,
    //                  ölçülen noktanın o eksene dik İZDÜŞÜMÜ — böylece H/V/DIRECT formülleri
    //                  değişmeden çalışır (X ekseni: (ax,0), Y ekseni: (0,ay)).
    CoincidentMasterCategory axisRef = CMC_GRIP;

    // Ölçü etiketinin kullanıcı tarafından sürüklenerek özelleştirilmiş konumu.
    // false iken (varsayılan) render/hit-test sabit piksel-tabanlı konumu kullanır
    // (zoom'a göre sabit görünür). Kullanıcı etiketi sürükleyince true olur ve
    // anlamı türe göre değişir:
    //   GC_LENGTH: çizgiye göre İŞARETLİ dik mesafe (dünya birimi) — işaret üstte/altta olduğunu belirler
    //   GC_RADIUS: merkezden ölçü çizgisine giden MUTLAK açı (radyan)
    //   GC_DISTANCE_H: ölçü çizgisinin Y'si, ölçülen iki noktanın ORTALAMA Y'sine göre işaretli fark
    //   GC_DISTANCE_V: ölçü çizgisinin X'i, ortalama X'e göre işaretli fark
    //   GC_DISTANCE_DIRECT: iki ölçülen noktaya DİK işaretli ofset (GC_LENGTH ile aynı kural)
    //   (Mesafe ölçüleri 2026-09-01'e kadar SÜRÜKLENEMİYORDU — "v1 kapsam dışı" idi;
    //    kullanıcı cihazda bildirdi, ofset üç tipe de eklendi. Ölçü çizgisi noktalardan
    //    uzaklaşınca ConstraintRenderer yardımcı (extension) çizgilerini çiziyor.)
    //   GC_ANGLE:  köşeden ölçü yayına olan MESAFE (dünya birimi) — yay her zaman iki
    //              çizginin GERÇEK yönleri arasında kalır (gerçek bir CAD programındaki
    //              gibi), yalnızca ne kadar UZAKTA çizildiği değişir; çizgiler yayın
    //              yarıçapına yetişmiyorsa (örn. pah'lı bir köşede) render katmanı
    //              çizgilerin YÖNÜ boyunca aynı renk/kalınlıkta uzantı çizgisi ekler.
    bool  labelOffsetCustom = false;
    float labelOffset = 0.0f;

    // SADECE GC_FIXED_POINT için: hedef Y değeri (hedef X, mevcut `value` alanında
    // taşınır). Struct'ın EN SONUNA eklendi — mevcut pozisyonel `{tip, shape, ...}`
    // brace-init çağrılarının (ör. addLength/addDistance) kaymaması için.
    double valueY = 0.0f;

    // SADECE GC_SYMMETRIC için: yansıma EKSENİ olan Line. Eksen bir şekil değil de
    // X/Y ekseni ise nullptr kalır ve hangi eksen olduğunu `axisRef` taşır
    // (CMC_AXIS_X / CMC_AXIS_Y) — GC_DISTANCE_*'ın eksen kullanımıyla aynı desen.
    // Struct'ın SONUNA eklendi: mevcut pozisyonel brace-init çağrıları kaymasın.
    // DİKKAT: bu ÜÇÜNCÜ bir şekil referansı; `shape`/`shapeB`'yi tarayan her yer
    // (alt-graf toplama, removeConstraintsFor, JSON) bunu da görmek zorunda.
    Shape* axisShape = nullptr;

    // SADECE GC_DISTANCE_H / GC_DISTANCE_V ve noktadan-ÇİZGİYE GC_DISTANCE_DIRECT için:
    // ölçü verildiği andaki İŞARET (+1 / -1). 0 = işaret bilinmiyor (eski kayıtlar) →
    // artık eski, MUTLAK DEĞERLİ davranışa düşer.
    //
    // NEDEN (kullanıcı bildirimi, 2026-09-01): *"Orijine göre ya da eksene göre bir ölçü
    // verdiğimde (x,y) konumu hem pozitif bölgede hem de negatif bölgede olabiliyor.
    // Ölçü verdiğim ilk bölgeyi sürükleme ile bozabiliyorum. Çizime pozitif bölgede
    // başladıysam ... sürükleme ile bu bölgeden çıkmamam gerekir."* Artık `fabs(...)`
    // ile yazıldığı için AYNADAKİ taraf da geçerli bir çözümdü: nokta ekseni geçip
    // -50'ye düşse bile "50" ölçüsü sağlanmış sayılıyordu. İşaret saklanınca residual
    // TARAFI da belirler ve sürükleme kullanıcının ölçüyü verdiği bölgede kalır.
    //
    // Ölçü DÜZENLENİRSE (etikete çift dokunup yeni değer) işaret O ANKİ geometriden
    // yeniden okunur — yani kullanıcı şekli bilerek öteki tarafa taşıdıysa yeni ölçü
    // orayı benimser.
    //
    // NOKTA-NOKTA GC_DISTANCE_DIRECT'te KULLANILMAZ: Öklid mesafesinin "tarafı" yoktur.
    double sideSign = 0.0f;

    // Kısıtlama Listesi panelinden TEK TEK gizlenebilirlik (kullanıcı isteği,
    // 2026-09-01: *"verdiğim her ölçüyü ayrı ayrı gizleyebilmek için FreeCAD'teki gibi
    // ... bir panel olsa ve o panelde ilgili kısıt/ölçü için tik atıp göster/gizle
    // yapabilsek"*). Panel başlığındaki "Tümü" düğmesi bu bayrağı her satır için
    // topluca kurar; bayrağın kendisi tek bir kısıtlamaya aittir.
    //
    // ÇÖZÜCÜYÜ ETKİLEMEZ — yalnızca GÖRSEL. Gizli bir kısıtlama geometriyi aynen
    // kısıtlamaya devam eder; sadece çizilmez. (Kısıtı gerçekten kaldırmak için silmek
    // gerekir, panelde ayrı bir çöp kutusu var.)
    //
    // DİKKAT: gizli bir ÖLÇÜ hit-test'ten de DÜŞMELİ — görünmeyen bir etiketin
    // sürüklenebilir/düzenlenebilir kalması hayalet dokunma hedefi olurdu
    // (bkz. GLESRenderer::hitTestDimensionAt ve handleDeleteConstraintMode).
    bool hidden = false;
    bool pinned = false;   // oto gizlemede yeşilken de görünsün (bkz. ConstraintVisibility.h)
    bool bulkHidden = false;   // `hidden` "Hepsini gizle"den geldi, kullanıcı bunu tek tek gizlemedi

    // OTOMATİK ETİKET YERLEŞİMİ (2026-11-06, kullanıcı isteği: "ölçü etiketleri üst üste
    // biniyor, özellikle çizim alanı küçükse"). `labelOffsetCustom == false` olan bir
    // ölçünün etiketi için DimensionLabelLayout'un her karede seçtiği aday:
    //   labelAutoSlot   — seçilen adayın sırası (-1: henüz yerleşmedi → varsayılan konum).
    //                     Sıra saklanır, ofset değil: adaylar zoom'a göre ölçeklenir.
    //   labelAutoOffset — o adayın `labelOffset` ile AYNI anlamdaki değeri (bu karedeki
    //                     zoom için hesaplanmış). Çizim ve dokunma bunu okur.
    // YALNIZCA ÇALIŞMA ZAMANI: kaydedilmez, çözücüyü etkilemez.
    int   labelAutoSlot = -1;
    float labelAutoOffset = 0.0f;

    // Simgesi AYNI yere düşen kısıtlar yan yana dizilir (2026-12-19, kullanıcı: 1↔2 eş yarıçapı gizlenince ekranda bir şey
    // değişmiyordu, altından 1↔3 ve 2↔4'ün aynı simgesi çıkıyordu). Taraf başına sıra; DimensionLabelLayout::layout yazar,
    // ConstraintHitTester::constraintIconAnchor okur. Kaydedilmez. GİZLİ kısıt da sırasını korur: öbürleri kaymaz.
    int iconSlot[2] = {0, 0};

    // SADECE GC_ANGLE (çizgi-çizgi, çizgi-eksen): kullanıcının gördüğü açı HANGİ yan? (2026-12-20; FreeCAD'in ölçülen uçları
    // kısıtta saklamasının karşılığı.) Eskiden yan her karede geometriden tahmin ediliyordu; uçları tam birleşmeyen iki
    // çizgide 175 yazınca 5, sonra 85 yazınca 95 görünüyordu. Kural: KULLANICI NE YAZDIYSA O GÖRÜNÜR.
    // Gösterilen yay = işaretli bir süpürme: shape'in ışınından (eksende artı uçtan) başlar, `yön × yazılan sayı` kadar döner.
    // -1 = bilinmiyor (eski kayıt / araçların eklediği açı → geometriden tahmin); yoksa bit 0: ölçü karşı ışından (eksenin eksi
    // ucundan) başlar, bit 1: saat yönünde ölçülür. Görünen sayı = yön × (value − 180·bit0), 0…360. Yön saklandığı için
    // 170 → 180 → 185 aynı yönde dönmeye devam eder, yay taraf değiştirmez. Yalnız GÖSTERİM: çözücü bakmaz.
    int angleView = -1;

    // Çizgi-çizgi ve çizgi-eksen GC_ANGLE (eksende yalnız bit 0): açı çizgilerin HANGİ UÇLARINDAN ölçülüyor (FreeCAD'in FirstPos/SecondPos'u). bit 0 = shape'in,
    // bit 1 = shapeB'nin menteşe ucu END_POINT; -1 = bilinmiyor (eski kayıt) → çözüm anındaki en yakın uç. Yalnız BİRLEŞİK
    // OLMAYAN çizgilerde kullanılır (çakışıklık / Nokta Şekil Üzerinde bağı önce gelir). Eskiden en yakın uç her çözümde yeniden
    // seçiliyordu: dokunmayan iki çizgide 40 → 50 yazınca seçim çözüm sırasında değişip çizgiyi 120'den 573 birime uzatıyordu.
    int angleEnds = -1;
};

// Çakışık kısıtlama grubu: yönsüz, simetrik. Tüm üyeler aynı konumu paylaşır.
// pin != CMC_GRIP ise grup konumu her zaman o eksene/orijine sabitlenir.
struct CoincidentGroup {
    CoincidentMasterCategory pin = CMC_GRIP;
    std::vector<std::pair<Shape*, ShapeType>> members;
    // Kısıtlama Listesi panelinden tek tek gizlenebilirlik — GeometricConstraint::hidden
    // ile AYNI anlam: yalnızca kırmızı kare ÇİZİLMEZ, çakışıklık geometriyi kısıtlamaya
    // devam eder.
    bool hidden = false;
    bool pinned = false;   // oto gizlemede yeşilken de görünsün (bkz. ConstraintVisibility.h)
    bool bulkHidden = false;   // `hidden` "Hepsini gizle"den geldi, kullanıcı bunu tek tek gizlemedi
    // Sivri çizgi–yay eklemi (tek çizgi ucu + tek yay ucu, teğet kısıtı yok) için: çizginin taşıyıcısı
    // çemberi iki noktada keser; eklem en son açıkça teğet DEĞİLKEN çizginin öbür ucuna YAKIN (+1) mı
    // UZAK (−1) mı kesişimdeydi. 0 = bilinmiyor / eklem değil. Teğetten geçen bir düzenlemeden sonra
    // eklem bu tarafa döndürülür (KULLANICI KARARI 2026-11-12, 33. teknik resim; bkz.
    // ConstraintSolver.cpp settleLineArcJointSides).
    int rootSide = 0;
};

#endif // SIMPLE_SKETCH_CONSTRAINTTYPES_H
