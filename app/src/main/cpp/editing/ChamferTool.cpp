#include "ChamferTool.h"
#include "TrimTool.h"
#include "ExtendTool.h"
#include "CornerArtifacts.h"
#include "../ShapeBox.h"
#include <cmath>
#include <algorithm>
#include "../utils/Lang.h"

// Fillet ile aynı köşe-bulma/kırpma-uzatma iskeleti (bkz. FilletTool.cpp), tek
// fark: açıortay üzerinde bir yay yerine t1-t2 arasında DÜZ bir çizgi konur —
// "distance" doğrudan köşeden ölçülen kesme mesafesidir (yarıçap/tan(yarı açı)
// gibi bir trigonometrik dönüşüme gerek yok).
bool ChamferTool::chamferAt(ShapeBox* box, Shape* shapeA, double touchAX, double touchAY,
                            Shape* shapeB, double touchBX, double touchBY, double distance) {
    if (!box) return false;
    auto* la = dynamic_cast<Line*>(shapeA);
    auto* lb = dynamic_cast<Line*>(shapeB);
    if (!la || !lb || la == lb) {
        box->reportConstraintConflict(TR("Pah şu an yalnızca iki ÇİZGİ arasında yapılabilir.", "Chamfer currently works only between two LINES."));
        return false;
    }
    if (distance <= TrimTool::kTrimEps) return false;

    const double d1x = la->x2 - la->x1, d1y = la->y2 - la->y1;
    const double d2x = lb->x2 - lb->x1, d2y = lb->y2 - lb->y1;
    const double L1 = std::sqrt(d1x*d1x + d1y*d1y), L2 = std::sqrt(d2x*d2x + d2y*d2y);
    if (L1 < 1e-6 || L2 < 1e-6) return false;

    const double denom = d1x * d2y - d1y * d2x;
    if (std::fabs(denom) < 1e-9) {
        box->reportConstraintConflict(TR("Bu iki çizgi paralel; aralarına pah uygulanamaz.", "These two lines are parallel; a chamfer cannot be applied between them."));
        return false;
    }
    // Sonsuz doğruların kesişimi = köşe
    const double tv = ((lb->x1 - la->x1) * d2y - (lb->y1 - la->y1) * d2x) / denom;
    const double vx = la->x1 + d1x * tv, vy = la->y1 + d1y * tv;

    // Köşeden bakınca KALACAK yön
    auto keptDir = [&](double dx, double dy, double len, double tx, double ty,
                       double& ux, double& uy) -> bool {
        ux = dx / len; uy = dy / len;
        const double s = (tx - vx) * ux + (ty - vy) * uy;
        if (std::fabs(s) < 1e-6) return false;
        if (s < 0) { ux = -ux; uy = -uy; }
        return true;
    };
    double u1x, u1y, u2x, u2y;
    if (!keptDir(d1x, d1y, L1, touchAX, touchAY, u1x, u1y) ||
        !keptDir(d2x, d2y, L2, touchBX, touchBY, u2x, u2y)) {
        box->reportConstraintConflict(TR("Köşeye çok yakın dokunuldu; hangi tarafın kalacağı belirlenemedi. "
                                      "Çizgilere köşeden biraz uzaktan dokunun.", "You tapped too close to the corner; cannot tell which side to keep. Tap the lines a little away from the corner."));
        return false;
    }

    double cosT = u1x*u2x + u1y*u2y;
    cosT = std::max(-1.0, std::min(1.0, cosT));
    const double theta = std::acos(cosT);
    if (theta < 1e-3 || theta > M_PI - 1e-3) {
        box->reportConstraintConflict(TR("Çizgiler aynı doğrultuda; pah uygulanacak bir köşe yok.", "The lines are collinear; there is no corner to chamfer."));
        return false;
    }
    const double tDist = distance;

    auto maxReach = [&](Line* l, double ux, double uy) {
        const double p1 = (l->x1 - vx) * ux + (l->y1 - vy) * uy;
        const double p2 = (l->x2 - vx) * ux + (l->y2 - vy) * uy;
        return std::max(p1, p2);
    };
    if (tDist > maxReach(la, u1x, u1y) || tDist > maxReach(lb, u2x, u2y)) {
        box->reportConstraintConflict(TR("Mesafe bu köşe için çok büyük; çizgiler o kadar uzun değil.", "The distance is too large for this corner; the lines are not that long."));
        return false;
    }

    const double t1x = vx + u1x * tDist, t1y = vy + u1y * tDist;
    const double t2x = vx + u2x * tDist, t2y = vy + u2y * tDist;

    auto nearGrip = [&](Line* l, double ux, double uy) {
        const double p1 = (l->x1 - vx) * ux + (l->y1 - vy) * uy;
        const double p2 = (l->x2 - vx) * ux + (l->y2 - vy) * uy;
        return (p1 <= p2) ? START_POINT : END_POINT;
    };
    const ShapeType gripA = nearGrip(la, u1x, u1y);
    const ShapeType gripB = nearGrip(lb, u2x, u2y);
    // Değmeyen köşede başka şekle bağlı uç taşınmaz (kullanıcı kararı 2026-12-02; bkz.
    // CornerArtifacts::gapCornerMovesWeldedEnd). Sahneye dokunmadan, eski parçalar silinmeden ÖNCE.
    if (CornerArtifacts::gapCornerMovesWeldedEnd(box, la, gripA, lb, gripB, vx, vy)) {
        box->reportConstraintConflict(TR("Pah uygulanamadı: bu iki çizgi birbirine değmiyor ve taşınacak uç başka bir "
                                      "şekle bağlı; komşu şekiller de sürüklenirdi. Birbirine değen iki çizgi seçin ya "
                                      "da önce o uçtaki bağlantıyı kaldırın.", "Chamfer could not be applied: these two lines do not touch and the end to be moved is attached to another shape; neighbouring shapes would be dragged too. Select two lines that touch, or remove the connection at that end first."));
        return false;
    }

    // Bu köşe ZATEN pahlanmışsa eski pah çizgisini kaldır. Köşe ZATEN
    // yuvarlatılmışsa (kullanıcı fikrini değiştirip Chamfer'ı Fillet'e çevirdiyse)
    // eski yay da kaldırılır — yoksa la/lb'nin ucu yeni kesme noktasına taşınınca
    // yayla teğetlik/çakışıklığı kopar, yay sahnede YETİM kalırdı.
    Line* oldChamfer = CornerArtifacts::findChamferLine(box, la, lb);
    if (oldChamfer) {
        box->removeConstraintsFor(oldChamfer);
        box->removeIntersectionsOf(oldChamfer);
        box->shapes.erase(std::remove(box->shapes.begin(), box->shapes.end(), oldChamfer), box->shapes.end());
        delete oldChamfer;
        box->size--;
    }
    Arc* oldFillet = CornerArtifacts::findFilletArc(box, la, lb);
    if (oldFillet) {
        box->removeConstraintsFor(oldFillet);
        box->removeIntersectionsOf(oldFillet);
        box->shapes.erase(std::remove(box->shapes.begin(), box->shapes.end(), oldFillet), box->shapes.end());
        delete oldFillet;
        box->size--;
    }

    // Köşeye bağlı ölçü/çakışıklıkları sanal köşeye TAŞI — aşağıdaki serbest bırakma
    // artık yalnızca köşede OLMAYAN uçlara dokunur (bkz. CornerArtifacts::preserveVirtualCorner).
    CornerArtifacts::preserveVirtualCorner(box, la, gripA, lb, gripB, vx, vy);
    ExtendTool::releaseConstraintsForEndpointMove(box, la, gripA);
    ExtendTool::releaseConstraintsForEndpointMove(box, lb, gripB);
    la->updateFromGrip(gripA, t1x, t1y, 0.0, 0.0); la->setupGPU();
    lb->updateFromGrip(gripB, t2x, t2y, 0.0, 0.0); lb->setupGPU();

    Line* chamfer = box->create_line(t1x, t1y, t2x, t2y,
                                     la->thickness, la->r, la->g, la->b);
    if (!chamfer) return false;
    chamfer->isChamferEdge = true;

    box->points.clear();
    box->bodies.clear();
    for (auto* s : box->shapes) s->getSubShapes(box->points, box->bodies);

    box->linkCoincident(chamfer, START_POINT, la, gripA);
    box->linkCoincident(chamfer, END_POINT, lb, gripB);
    // Pah kenarının BOYU bir ÖLÇÜ olarak bağlanır — Fillet'in yarıçapı bağlamasıyla
    // (2026-09-01) aynı gerekçe: bağlanmazsa pah çizgisi yalnızca iki çakışıklıkla
    // tutulan SERBEST bir bağ olur. ÖLÇÜLDÜ (yamuğun iki tepe köşesi, üst çizgi 20
    // kare sürüklendi): ölçüsüz iki pah 25.98'den 74.59 ve 53.52'ye AYRIŞIYOR;
    // ölçülü ikisi de ~26'da kalıyor ve profil simetrik kalıyor.
    //
    // DİKKAT — ETİKET, KULLANICININ GİRDİĞİ SAYI DEĞİLDİR. `distance` köşeden bacak
    // boyunca ölçülen KESME mesafesidir; bağlanabilen ölçü ise pah KENARININ boyu,
    // yani 2*distance*sin(theta/2). Örnek: 120°'lik bir köşede 15 girilince kenar
    // 25.98 olur ve ölçü 25.98 gösterir. Kesme mesafesini DOĞRUDAN ifade eden bir
    // kısıtlama tipi yok (pah kurulduktan sonra köşe NOKTASI artık sahnede değil).
    //
    // İKİ denklem gerekiyor, tek değil. Pah kenarının uçları iki bacağın uçlarına
    // çakışık; bacaklar yön kısıtlı olduğu için her uç KENDİ doğrultusunda kayabilir
    // → İKİ serbestlik (d1, d2). Yalnızca uzunluk verilirse biri açık kalır ve pah
    // sürüklemede EĞİLİR. ÖLÇÜLDÜ (yamuğun iki tepe köşesi 15 ile pahlandı, üst çizgi
    // 20 kare sürüklendi): yalnız-uzunlukla pah 15×30°'den sol 13.51×15.65°'ye, sağ
    // 18.43×45.09°'ye gidiyor (kenar boyu ~26'da kalsa bile). Açı da bağlanınca
    // 15.005×29.95° ve 14.993×29.93° kalıyor.
    //
    // Bu, kullanıcının kendi tarifinin ("a x 45°", 2026-09-01) doğrudan karşılığıdır:
    // bir pah İKİ sayıyla tanımlıdır — kesme mesafesi ve açı.
    //
    // GC_ANGLE'ın değeri 180° - φ'dir: kısıtlamanın açısı çizgilerin ÇİZİLİŞ yönleri
    // arasında ölçülüyor, φ ise küçük dik üçgenin iç açısı (aynı ilişki profilin
    // kendi 60° açılarında da var — bkz. dirAngleDeg yorumu, tests/solver_test).
    //
    // ETİKET: bu açı kısıtı EKRANDA AYRI gösterilmez; pahın TEK etiketi "a x φ°"
    // biçiminde uzunluk ölçüsünün üstünde çizilir (bkz. ConstraintRenderer ve
    // CornerArtifacts::chamferDisplay). İkisi de reddedilebilir — o zaman pah yine
    // GEÇERLİ sayılır, yalnızca uyarı yutulur.
    {
        const double edgeLen = std::hypot(t2x - t1x, t2y - t1y);
        if (!box->addLength(chamfer, edgeLen)) box->pendingConstraintWarning.clear();
        double aDist = 0.0f, phiDeg = 0.0f;
        if (CornerArtifacts::chamferDisplay(box, chamfer, aDist, phiDeg)) {
            // HER İKİ bacağa da aynı açı verilir. Sebebi kullanıcı bildirimi
            // (2026-09-01, cihazda): *"kısıtlanmamış eğik çizgiler arasına pah
            // yaptığımda ... pahı ya da çizgileri taşıdığımda pah bozuluyor. Ben
            // çizgilerin sadece boyunun değişmesini, aralarındaki açının pahtan sonra
            // kısıtlı olmasını beklerdim."*
            //
            // TEK açı yalnızca pah kenarını `la`'ya çiviler; `lb` serbest kalır ve
            // KÖŞENİN AÇISI kayar. ÖLÇÜLDÜ (iki serbest eğik çizgi, uçları çakışık,
            // 10'luk pah, 20+20 kare sürükleme): bacaklar arası açı 52.94° → 24.44°
            // → 23.60°. Pahın kendi a/φ değerleri sabit kalıyor ama artık O KÖŞENİN
            // pahı değil. İKİ açıyla: 52.943° → 52.931° → 52.944°, yalnızca bacak
            // BOYLARI değişiyor (97.70→103.34, 104.02→95.83) — istenen davranış.
            //
            // DEĞER İKİSİNDE DE 180° - φ: kısıtlama açıyı "paylaşılan köşeden DIŞA"
            // bakan vektörler arasında ölçer (bkz. AngleConstraint::pivotAwayVector),
            // pah simetrik olduğu için iki bacak da aynı değeri verir. (Ham çiziliş
            // yönünü vermek YANLIŞTIR — denendi, köşeyi düzleştiriyor: bacaklar arası
            // açı 0.011°'ye iniyor.)
            //
            // İkincisi REDDEDİLEBİLİR: köşenin açısı zaten başka kısıtlamalarla
            // belirliyse (Yatay+Dikey gibi) fazlalık olur. O zaman tek açıyla devam —
            // zaten θ sabit olduğu için pah bozulmaz. (Ölçüldü: Yatay+Dikey köşede
            // ikinci açı KABUL ediliyor ve hiçbir şey bozulmuyor; red yolu yine de
            // güvenli.)
            if (!box->addAngle(la, chamfer, CMC_GRIP, 180.0f - phiDeg))
                box->pendingConstraintWarning.clear();
            if (!box->addAngle(lb, chamfer, CMC_GRIP, 180.0f - phiDeg))
                box->pendingConstraintWarning.clear();
        }
    }

    box->recalcIntersectionsOf(la);
    box->recalcIntersectionsOf(lb);
    box->pushState();
    return true;
}
