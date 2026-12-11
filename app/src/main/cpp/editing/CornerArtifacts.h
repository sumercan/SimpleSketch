#ifndef SIMPLE_SKETCH_CORNERARTIFACTS_H
#define SIMPLE_SKETCH_CORNERARTIFACTS_H

#include "../primitives/Shape.h"
#include <vector>

class ShapeBox;
class Arc;
class Line;
class Point;

// Fillet ve Chamfer aynı köşeye TEKRAR uygulanabiliyor (eskisini yeni değerle
// değiştirir) — ama kullanıcı bir köşeyi önce yuvarlatıp SONRA pahlamaya (ya da
// tersi) karar verebilir. Her iki araç da yalnızca KENDİ tipini arıyorsa, karşı
// tipin bıraktığı eski parça (yay/çizgi) köşe taşınınca çakışıklığı kopar ve
// sahnede YETİM kalır — bu yüzden ikisi de HER İKİ tipi de arar.
class CornerArtifacts {
public:
    // la/lb'ye HER İKİ ucundan da teğet olan bir Arc var mı (eski Fillet).
    static Arc* findFilletArc(ShapeBox* box, Shape* la, Shape* lb);
    // la/lb'nin uçlarını birbirine bağlayan, isChamferEdge bayraklı bir Line var mı (eski Chamfer).
    static Line* findChamferLine(ShapeBox* box, Shape* la, Shape* lb);

    // Tek bir çizgiye bakarak: bu çizgiye teğet olan TÜM Fillet yayları / bu
    // çizgiye çakışık olan TÜM Chamfer çizgileri (bir çizginin İKİ ucu da ayrı
    // ayrı köşelerde pahlı/yuvarlatılmış olabilir — bu yüzden vector). Kademeli
    // silme için: bir çizgi silinince onun köşe-artifact'leri de silinsin diye.
    static std::vector<Arc*> findFilletArcsForLine(ShapeBox* box, Shape* line);
    static std::vector<Line*> findChamferLinesForLine(ShapeBox* box, Shape* line);
    // Bu çizgiye bağlı SANAL KÖŞE noktaları (bkz. preserveVirtualCorner): çizgi silinince
    // köşe de yok olur, onun noktası ve ona taşınmış ölçüler de birlikte gitmeli.
    static std::vector<Point*> findVirtualCornersForLine(ShapeBox* box, Shape* line);

    // Bir pah KENARININ "a x φ°" gösterimini çözer (kullanıcı isteği, 2026-09-01:
    // *"kenar uzunlukları a olan bir dik üçgende hipotenüs bizim pahımızdır ...
    // ben 5'lik bir pah istediğimde 5x45°'yi kastediyorum"*).
    //   outA   : köşeden bacak boyunca KESME mesafesi — kullanıcının GİRDİĞİ sayı
    //   outPhi : pah kenarının bacakla yaptığı açı, DERECE (90°'lik köşede 45°)
    // Sahnede saklanan kısıtlama pah KENARININ boyudur (GC_LENGTH); ikisi arasındaki
    // bağıntı  kenar = 2 * a * cos(φ)  ve  φ = 90° - θ/2  (θ = iki bacak arası açı).
    // 90° köşede: φ=45°, kenar = a*√2 (kullanıcının dik üçgen/hipotenüs tarifi).
    // φ, KENARIN START ucundaki bacaktan ölçülür — simetrik pahta iki bacak aynı
    // açıyı verir (araç her zaman simetrik pah üretir).
    // `shape` bir pah kenarı değilse ya da bacağı bulunamıyorsa false döner.
    static bool chamferDisplay(ShapeBox* box, Shape* shape, double& outA, double& outPhiDeg);

    // SANAL KÖŞE (kullanıcı seçti, 2026-11-04 — FreeCAD/SolidWorks'ün "sanal sivri köşe"si).
    // Yuvarlat/Pah iki çizginin köşe uçlarını taşımadan ÖNCE çağrılır. Eski köşeye
    // (vx, vy) bir YARDIMCI nokta koyar, onu iki çizginin SONSUZ doğrusu üzerinde tutar
    // (PointOnShape ×2) ve köşe uçlarına bağlı olan her şeyi ONA taşır:
    //   - çakışıklık grubu üyeliği (komşu köşeler, eksen/orijin pini),
    //   - konum ölçüleri (yatay/dikey/doğrudan mesafe, Sabit Nokta, Nokta-Şekil-Üzerinde,
    //     Simetri),
    //   - çizginin UZUNLUK ölçüsü → "sanal köşe ile çizginin uzak ucu" arası doğrudan
    //     mesafe (teknik resimdeki 100, yuvarlatmadan sonra da sivri köşeden ölçülür).
    // Neden: bunlar eskiden `releaseConstraintsForEndpointMove` tarafından SESSİZCE
    // siliniyordu; tam kısıtlı bir plaka yuvarlatılınca üç ölçü kayboluyor ve plaka
    // eksik kısıtlı kalıyordu. Aynı köşede zaten bir sanal köşe varsa (yeniden
    // yuvarlatma/pah) o kullanılır, ikincisi açılmaz. Döndürülen nokta bilgi amaçlıdır.
    // la / lb: çizgi ya da (açık) yay. Yay köşesinde nokta yayın ÇEMBERİ üzerinde tutulur
    // (28. teknik resim: çizgi–yay köşesi yuvarlatılınca alt kenarın X ekseni bağı kayboluyordu).
    static Point* preserveVirtualCorner(ShapeBox* box, Shape* la, ShapeType gripA,
                                        Shape* lb, ShapeType gripB, double vx, double vy);

    // DEĞMEYEN KÖŞEDE BAĞLI UÇ (kullanıcı kararı 2026-12-02, metamorfik tohum 185): Yuvarlat/Pah taşınacak ucu
    // (gripA / gripB) sanal köşede (vx, vy) DEĞİLSE — çizgiler o uçta birbirine değmiyor, araç boşluğu köprülüyor — ve o
    // uç BAŞKA bir şekle çakışıksa (bu köşenin eski yay/pah parçası ile la/lb hariç) true. Ucu teğet noktasına taşımak
    // komşuyu da sürüklerdi (ölçüldü: dikdörtgen 50–65 birim bozuluyor, çözücü yöne göre kabul ya da ret). Çağıran
    // reddeder; sahneye DOKUNMAZ, eski parçalar silinmeden önce çağrılmalı. Değen köşe ve serbest uçlu boşluk etkilenmez.
    // Tolerans preserveVirtualCorner'ınkiyle aynı (boylara oranlı).
    static bool gapCornerMovesWeldedEnd(ShapeBox* box, Shape* la, ShapeType gripA,
                                        Shape* lb, ShapeType gripB, double vx, double vy);
};

#endif // SIMPLE_SKETCH_CORNERARTIFACTS_H
