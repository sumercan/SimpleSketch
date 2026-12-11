#ifndef SIMPLE_SKETCH_GEOMETRY_H
#define SIMPLE_SKETCH_GEOMETRY_H

#include <vector>
#include <glm/glm.hpp>
#include "../primitives/Shape.h"

struct IntersectPoint {
    double x, y;
};

// Bir grup şeklin eksen hizalı sınır kutusu (bkz. Geometry::shapesBounds).
// `valid=false` ise kutu ANLAMSIZDIR (sığdıracak görünür şekil yok).
struct SceneBounds {
    double minX = 0., minY = 0., maxX = 0., maxY = 0.;
    bool  valid = false;
};

class Geometry {
public:
    // Teğetlik toleransı — dünya biriminde, yarıçapla ÖLÇEKLENİR. Bir GC_TANGENT
    // çözücü tarafından TAM değil, yakınsama hatası kadar sağlanır; kesişim matematiği
    // bu payı görmezse "teğet" bir çizgiyi ya hiç kesmiyor ya da iki ayrı kökle kesiyor
    // sayar. Ayrıntılı gerekçe Geometry.cpp'de.
    static double tangencyTolerance(double radius);

    // TEĞET bir köşede İKİ ucun birbirinden ne kadar ayrılabileceğinin ÜST SINIRI.
    //
    // Teğetlik `eps` kadar bozuksa (dik mesafe ile yarıçap arasındaki fark), doğru
    // çemberi artık TEK noktada değil, birbirinden `2*sqrt(2*r*eps)` uzaklıktaki İKİ
    // noktada keser — yani teğetliğe yakın bir sahnede kesim uçları KARE KÖK hızıyla
    // ayrılır. Ölçülen örnek (2026-09-04, kullanıcının `sample_3` dosyası): r=20,
    // eps=7e-4 → ayrım 0.34 birim; gerçekte ölçülen 0.18–0.26.
    //
    // Bu yüzden teğet köşelerde "aynı yer" ölçütü MUTLAK bir eps olamaz: bu fonksiyon
    // `tangencyTolerance`'ın izin verdiği en kötü bozulmanın ürettiği ayrımı döner.
    static double tangentCornerTolerance(double radius);

    // İki çizginin (Line-Line) kesişimini hesaplar
    static std::vector<IntersectPoint> intersectLineLine(
        double x1, double y1, double x2, double y2,
        double x3, double y3, double x4, double y4
    );

    // Bir çizgi ile bir yayın (Line-Arc) kesişimini hesaplar
    static std::vector<IntersectPoint> intersectLineArc(
        double x1, double y1, double x2, double y2,
        double cx, double cy, double radius, double startAngle, double sweepAngle
    );

    // İki yayın (Arc-Arc) kesişimini hesaplar
    static std::vector<IntersectPoint> intersectArcArc(
        double cx1, double cy1, double r1, double sa1, double sw1,
        double cx2, double cy2, double r2, double sa2, double sw2
    );

    // Çizgi - Halka kesişimi
    static std::vector<IntersectPoint> intersectLineRing(
        double x1, double y1, double x2, double y2,
        double cx, double cy, double radius
    );

    // Halka - Halka kesişimi
    static std::vector<IntersectPoint> intersectRingRing(
        double cx1, double cy1, double r1,
        double cx2, double cy2, double r2
    );

    // Yay - Halka kesişimi
    static std::vector<IntersectPoint> intersectArcRing(
        double cx1, double cy1, double r1, double sa1, double sw1,
        double cx2, double cy2, double r2
    );

    // Görünür şekillerin tamamını çevreleyen en küçük eksen hizalı kutu.
    //
    // "Ekrana sığdır" için var (bkz. GLESRenderer::zoomToFit). Şekil tiplerine
    // `getIntersectionData()` üzerinden ulaşır — kesişim yolunun kullandığı aynı
    // tip-güvenli dispatch; Shape hiyerarşisine yeni bir sanal metot eklemeye gerek
    // kalmıyor. GİZLİ yardımcı geometri (bkz. Shape::isVisible) HESABA KATILMAZ:
    // görünmeyen bir referans çemberi yüzünden çizim küçük açılmamalı.
    //
    // Yaylarda TAM daire kutusu değil, GERÇEK yay kutusu hesaplanır (uçlar + süpürme
    // aralığına düşen 0/90/180/270° yönleri) — küçük bir yay, çizimi gereksiz yere
    // küçültmesin diye.
    static SceneBounds shapesBounds(const std::vector<Shape*>& shapes);

    // Tip-güvenli genel dispatch: dynamic_cast olmadan tür bazlı yönlendirme
    static std::vector<IntersectPoint> intersect(
        const IntersectionData& a, const IntersectionData& b
    );
};

#endif //SIMPLE_SKETCH_GEOMETRY_H
