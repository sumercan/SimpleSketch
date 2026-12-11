#ifndef SIMPLE_SKETCH_DIMENSIONLABELLAYOUT_H
#define SIMPLE_SKETCH_DIMENSIONLABELLAYOUT_H

#include "../ShapeBox.h"

// Ölçü etiketlerinin OTOMATİK yerleşimi (2026-11-06, kullanıcı isteği: "ölçü etiketleri
// üst üste binebiliyor; özellikle çizim alanı küçükse").
//
// SORUN: her etiketin konumu tek başına hesaplanıyordu (yarıçap hep 45°, uzunluk hep
// çizginin sabit piksel üstü, mesafe hep iki noktanın ortası) ve yazı EKRANDA sabit
// boyda. Eş merkezli dairelerin yarıçapları aynı çizgiye, küçük ya da uzaktan bakılan
// çizimde komşu ölçüler birbirinin üstüne düşüyordu.
//
// ÇÖZÜM: her karede, bütün etiketler BİRLİKTE yerleşir.
//   1. Kullanıcının sürüklediği etiketler (labelOffsetCustom) YERİNDE kalır — sabit engel.
//   2. Ötekiler kısıtlama sırasıyla, türüne özgü aday konumları (yarıçapta başka açılar,
//      uzunlukta öbür taraf / daha uzak, mesafede ölçü çizgisini dışarı kaydırma, açıda
//      daha büyük yay) sırayla dener ve hiçbir yerleşmiş etiketle çakışmayan İLK adayı
//      alır. Varsayılan konum HER ZAMAN ilk adaydır: yer varsa görünüm değişmez.
//      "Boş": başka bir etikete, görünen GEOMETRİYE (çizgi/daire/yay/elips/nokta) ve
//      kısıt SİMGELERİNE değmiyor (geometri kaçınması aynı gün, kullanıcı isteği).
//   3. Hiçbir aday boş değilse (kullanıcı kararı) EN AZ çakışan aday seçilir — etiket
//      asla gizlenmez. Etiket-etiket çakışması geometri temasından HER ZAMAN pahalıdır.
// Sonuç `GeometricConstraint::labelAutoSlot/labelAutoOffset`'e yazılır (kaydedilmez);
// çizim ve dokunma ConstraintHitTester::effectiveLabelOffset ile onu okur.
//
// Çakışma EKRAN biriminde ölçülür (yazı boyu kChar*Px / zoom), yani zoom değişince
// yerleşim kendiliğinden yeniden kurulur. GL'siz — test paketinde koşar.
class DimensionLabelLayout {
public:
    // Bir etiketin dünya koordinatında eksene hizalı kutusu (testler ve hata ayıklama için).
    struct Box { float minX, minY, maxX, maxY; };

    // `view`: ekranda GÖRÜNEN dünya dikdörtgeni (varsa). Dışına taşan aday cezalandırılır
    // — rack panelinde "6.35" kaçarken ekranın dışına itilmişti.
    static void layout(ShapeBox* box, float zoomLevel, const Box* view = nullptr);
    static bool labelBox(ShapeBox* box, const GeometricConstraint& gc, float zoomLevel, Box& out);
};

#endif // SIMPLE_SKETCH_DIMENSIONLABELLAYOUT_H
