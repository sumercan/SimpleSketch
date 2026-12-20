#ifndef SIMPLE_SKETCH_CONSTRAINTHITTESTER_H
#define SIMPLE_SKETCH_CONSTRAINTHITTESTER_H

#include "../ShapeBox.h"
#include "../utils/Geometry.h"

class ConstraintHitTester {
public:
    static constexpr float kMinLinePx       = 12.0f;
    static constexpr float kHVIconOffPx     =  5.0f;
    static constexpr float kIconStepPx      =  7.0f;   // aynı yerdeki simgelerin aralığı (en genişi 6; bkz. iconSlot)
    static constexpr float kLengthDimOffPx  =  8.0f;
    static constexpr float kAngleWedgeRadPx = 10.0f;

    // Ölçü etiketi metni: ölçü çizgisinden bu kadar (normal yönünde) uzakta, bu boyda.
    // ConstraintRenderer (çizim), DimensionLabelLayout (yerleşim) ve dokunma AYNI
    // sabitleri ve AYNI merkez fonksiyonlarını kullanır.
    static constexpr float kLabelGapPx = 6.0f;
    static constexpr float kCharWPx    = 3.0f;
    static constexpr float kCharHPx    = 5.0f;

    // Etkin etiket ofseti (anlamı `GeometricConstraint::labelOffset` ile aynı):
    // kullanıcının sürüklediği > otomatik yerleşimin seçtiği > türün varsayılanı.
    static float effectiveLabelOffset(const GeometricConstraint& gc, float defaultValue);
    // Ölçü çizgisi (x1,y1)-(x2,y2) için değer metninin MERKEZİ.
    static void dimensionLabelCenter(float x1, float y1, float x2, float y2, float zoomLevel,
                                     float& outX, float& outY);
    // Açı yayı için değer metninin MERKEZİ.
    static void angleLabelCenter(float vx, float vy, float fromRad, float sweepRad, float wedgeR,
                                 float zoomLevel, float& outX, float& outY);
    // Ölçünün ekranda yazan metni (pah kenarında "a x φ*", açıda kısa açı, ötekilerde
    // değer). Etiketi olmayan kısıtlamada false.
    static bool dimensionLabelText(ShapeBox* box, const GeometricConstraint& gc, char* buf, unsigned bufSize);
    // Etiket metninin merkezi — tür ne olursa olsun (uzunluk/yarıçap/mesafe/açı).
    static bool dimensionLabelAnchor(const GeometricConstraint& gc, float zoomLevel, float& outX, float& outY);

    static bool constraintCircleOf(Shape* s, float& cx, float& cy, float& r);
    static bool constraintTangentPoint(Shape* a, Shape* b, float& outX, float& outY);
    static bool constraintDimensionSegment(const GeometricConstraint& gc, float zoomLevel,
                                           float& x1, float& y1, float& x2, float& y2);
    // "Ekrana Sığdır" için: KULLANICININ SÜRÜKLEDİĞİ ölçü çizgilerini de sınır
    // kutusuna kat (bkz. GLESRenderer::zoomToFit).
    //
    // Yalnızca `labelOffsetCustom` olanlar: onların ofseti DÜNYA birimindedir, yani
    // çizimle birlikte ölçeklenir ve şeklin sınırlarının epeyce dışına çıkabilir
    // (cihazda görüldü: flanşın "60" ölçüsü sığdırmadan sonra ekran kenarında
    // kesiliyordu). Ofset ÖZEL DEĞİLSE mesafe sabit bir PİKSEL değeridir
    // (kLengthDimOffPx / zoom) — zoom'a bağlı olduğu için burada hesaplanamaz; zaten
    // küçüktür ve zoomToFit'in kenar payı içinde kalır.
    static void expandBoundsWithDimensions(const std::vector<GeometricConstraint>& constraints,
                                           SceneBounds& bounds);

    static bool constraintAngleWedge(const GeometricConstraint& gc,
                                     float& outVx, float& outVy, float& outFromRad, float& outSweepRad);
    // Açı ölçü yayının köşeden uzaklığı — gc.labelOffsetCustom ise kullanıcının
    // sürükleyerek ayarladığı mesafe, değilse sabit piksel-tabanlı varsayılan.
    static float angleWedgeRadius(const GeometricConstraint& gc, float zoomLevel);
    // Kullanıcıya GÖSTERİLECEK açı değeri (derece) — gc.value'nun HAM CCW değerinden
    // (çözücünün "en az hareket" seçimi 300° gibi bir reflex değer saklayabilir) FARKLI
    // olabilir: burada her zaman iki çizgi arasındaki KISA (≤180°) açı döner (2026-08-24:
    // kullanıcı "60 yazdım ama 300 görünüyor" bildirdi — gc.value çözücü için doğruydu
    // ama ekranda kafa karıştırıyordu). Tek-şekil (Arc kendi açısı) dalında böyle bir
    // CCW belirsizliği YOK, gc.value doğrudan döner.
    // TEK KAYNAK (2026-12-20): tuval etiketi, düzenleme penceresi VE kısıt listesi bunu kullanır. Sonuç saklanan
    // değerden türetilir (float geometriden değil): pencere değiştirilmeden onaylanınca ölçü kaymaz.
    static double angleDisplayValueDeg(const GeometricConstraint& gc);
    static bool constraintIconAnchor(const GeometricConstraint& gc, int side, float zoomLevel,
                                     float& outX, float& outY);

    // Bu GC_ANGLE, bir PAHIN kendi ikinci denklemi mi? (ChamferTool bacakla pah kenarı
    // arasına ekliyor.) Böyle bir açı EKRANDA ayrı bir ölçü olarak gösterilmez ve
    // hit-test edilmez — pahın tek etiketi "a x φ°"dir ve açı zaten onun sağ yarısıdır.
    // Ayrıca çizilseydi köşede üst üste binen iki ölçü olurdu.
    // Ölçü etiketinin DOKUNMA PAYINDA (metin kutusunun dışında, labelD2 > 0) kalan bir dokunuşu
    // daha yakındaki bir GRIP alır mı? Etiket payı (10/zoom) seçim toleransının (5/zoom) iki katı:
    // etiketin hemen yanındaki grip (ör. yarıçap etiketi merkezin dibindeyken daire merkezi)
    // hiç tutulamıyordu (44. teknik resim, 2026-11-15). Metnin ÜSTÜNDEKİ dokunuş (labelD2 == 0)
    // her zaman etiketindir — etiket yine düzenlenebilir / uzağa sürüklenebilir.
    static bool gripBeatsLabel(const ShapeBox* box, float worldX, float worldY, float labelD2, float gripTol);
    // gripBeatsLabel'in GÖVDEYİ de kapsayan hali: payın içindeki dokunuşa seçim toleransı içinde
    // etiketten daha yakın bir grip YA DA görünür bir şekil gövdesi (ShapeRepository::bodyDistance)
    // varsa şekil kazanır. 49. teknik resim (2026-11-15): Dikey + 15 ölçülü düşey çizginin "15"
    // etiketinin kutusu çizgiden 8.6 px (ekran birimi / zoom, zoom'dan bağımsız) uzakta; pay 10 px
    // olduğundan çizginin ORTA bandına (±9.1 px) dokunuş etiket adayı oluyor, gövde sürüklemesi hiç
    // başlamıyordu. Metnin üstündeki dokunuş (labelD2 == 0) yine etiketindir.
    static bool shapeBeatsLabel(ShapeBox* box, float worldX, float worldY, float labelD2, float selectTol);
    static bool isChamferOwnAngle(const GeometricConstraint& gc);

    // GC_DISTANCE_* için ÖLÇÜLEN iki nokta (ölçü ÇİZGİSİNİN uçları değil — o çizgi
    // kullanıcı etiketi sürükleyince bu noktalardan UZAKLAŞIR). Yardımcı (extension)
    // çizgilerini çizmek ve sürükleme ofsetini hesaplamak için gerekir.
    // İkinci taraf yoksa orijin ya da eksene dik izdüşüm kullanılır — çözücüdeki
    // axisReference() ile AYNI kural.
    static bool constraintDistanceEndpoints(const GeometricConstraint& gc,
                                            float& ax, float& ay, float& bx, float& by);
};

#endif // SIMPLE_SKETCH_CONSTRAINTHITTESTER_H
