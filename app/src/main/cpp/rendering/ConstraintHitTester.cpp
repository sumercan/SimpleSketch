#include "ConstraintHitTester.h"
#include "../editing/TrimTool.h"
#include "../editing/CornerArtifacts.h"
#include "../constraints/types/AngleConstraint.h"
#include "Text7SegmentRenderer.h"
#include "../storage/ShapeRepository.h"
#include <cstdio>
#include <cmath>
#include <algorithm>

// Teğetlik ikonunun "değme noktası eğrinin üzerinde mi" toleransı. Çözücü teğetliği
// kConstraintConflictThreshold mertebesinde oturttuğu için değme noktası eğrinin tam
// üstünde DEĞİL, birkaç ondalık yanındadır; eşik bunu yutacak kadar gevşek, fillet'in
// açtığı boşluğu (yarıçap mertebesinde) yakalayacak kadar dar.
static constexpr float kTangentIconOnCurveEps = 0.5f;

// Bir grip'in DÜNYA konumu. GC_POINT_ON_SHAPE / GC_FIXED_POINT / GC_SYMMETRIC ikon
// çapaları bunu paylaşır (eskiden GC_POINT_ON_SHAPE/GC_FIXED_POINT dalında satır içiydi;
// GC_SYMMETRIC İKİ grip birden istediği için ortaklaştırıldı).
static bool gripWorldXY(Shape* shape, ShapeType grip, double& outX, double& outY) {
    if (!shape) return false;
    if (auto* l = dynamic_cast<Line*>(shape)) {
        if (grip == START_POINT) { outX = l->x1; outY = l->y1; return true; }
        if (grip == END_POINT)   { outX = l->x2; outY = l->y2; return true; }
        return false;
    }
    if (auto* a = dynamic_cast<Arc*>(shape)) {
        if (grip == CENTER_POINT_ARC) { outX = a->getCenterX(); outY = a->getCenterY(); return true; }
        if (grip == START_POINT) { outX = a->body->getStartX(); outY = a->body->getStartY(); return true; }
        if (grip == END_POINT)   { outX = a->body->getEndX();   outY = a->body->getEndY();   return true; }
        return false;
    }
    if (auto* r = dynamic_cast<Ring*>(shape)) {
        if (grip == CENTER_POINT_RING) { outX = r->x; outY = r->y; return true; }
        return false;
    }
    // ELİPS — 2026-09-01'e kadar BURADA YOKTU ve bu, kısıtlamayı GÖRÜNMEZ yapıyordu.
    // Elips çözücüde 4 kanallı (cx,cy,rx,ry) ve MERKEZİ üzerinden üç kısıtlamayı kabul
    // ediyor: GC_DISTANCE_*, GC_FIXED_POINT, GC_SYMMETRIC (ötekilerin hepsi elipsi
    // baştan reddediyor). Bunlar çözücüde ÇALIŞIYORDU — ölçüldü: elipsin merkezine
    // Y eksenine 50 yatay mesafe verilince merkez 80 → 50'ye gidiyor ve sürüklemede
    // orada kalıyor. Ama çizim/hit-test katmanı elipsi tanımadığı için ölçü ÇİZİLMİYOR
    // ve HİÇ DOKUNULAMIYORDU: etiketi taşınamaz, değeri düzenlenemez, "Kısıtlama Sil"
    // ile silinemezdi — sahnede hayalet bir kısıtlama kalıyordu.
    // rx/ry uçları (RX_POINT/RY_POINT) BİLİNÇLİ olarak yok: onlar tek eksenli reshape
    // grip'leri, kısıtlamaya katılmıyorlar (bkz. ConstraintSolver::gripChannels).
    if (auto* el = dynamic_cast<Ellipse*>(shape)) {
        if (grip == CENTER_POINT_ELLIPSE) { outX = el->cx; outY = el->cy; return true; }
        return false;
    }
    if (auto* p = dynamic_cast<Point*>(shape)) {
        if (grip == BODY_POINT) { outX = p->x; outY = p->y; return true; }
        return false;
    }
    return false;
}

// float çıkışlı genel API (constraintIconAnchor/constraintDistanceEndpoints) için köprü.
static bool gripWorldXYf(Shape* shape, ShapeType grip, float& outX, float& outY) {
    double x = 0.0, y = 0.0;
    if (!gripWorldXY(shape, grip, x, y)) return false;
    outX = static_cast<float>(x); outY = static_cast<float>(y);
    return true;
}

bool ConstraintHitTester::constraintCircleOf(Shape* s, float& cx, float& cy, float& r) {
    if (!s) return false;
    if (auto* arc = dynamic_cast<Arc*>(s))   { cx = arc->getCenterX();  cy = arc->getCenterY();  r = arc->getRadius();  return true; }
    if (auto* ring = dynamic_cast<Ring*>(s)) { cx = ring->getCenterX(); cy = ring->getCenterY(); r = ring->radius;      return true; }
    return false;
}

bool ConstraintHitTester::constraintTangentPoint(Shape* a, Shape* b, float& outX, float& outY) {
    if (!a || !b) return false;
    float acx, acy, ar, bcx, bcy, br;
    bool aIsCircle = constraintCircleOf(a, acx, acy, ar);
    bool bIsCircle = constraintCircleOf(b, bcx, bcy, br);
    if (aIsCircle && bIsCircle) {
        float dx = bcx - acx, dy = bcy - acy;
        float d = std::sqrt(dx * dx + dy * dy);
        if (d < 1e-6f) return false;
        // İç teğet (d ≈ |ra − rb|): değme noktası BÜYÜK dairenin, küçüğe bakan tarafında.
        // Kısıt sağlanmış olduğundan türü geometriden okumak yeterli (bkz. sideSign).
        if (std::fabs(d - std::fabs(ar - br)) < std::fabs(d - (ar + br))) {
            const bool aBig = ar >= br;
            const float s = aBig ? 1.0f : -1.0f;               // büyükten küçüğe yön
            const float bigX = aBig ? acx : bcx, bigY = aBig ? acy : bcy, bigR = aBig ? ar : br;
            outX = bigX + s * dx / d * bigR;
            outY = bigY + s * dy / d * bigR;
            return true;
        }
        outX = acx + dx / d * ar;
        outY = acy + dy / d * ar;
        return true;
    }
    float ccx = aIsCircle ? acx : bcx, ccy = aIsCircle ? acy : bcy;
    Line* line = dynamic_cast<Line*>(aIsCircle ? b : a);
    if ((!aIsCircle && !bIsCircle) || !line) return false;
    float lx = line->x2 - line->x1, ly = line->y2 - line->y1;
    float ll = std::sqrt(lx * lx + ly * ly);
    if (ll < 1e-6f) return false;
    float ux = lx / ll, uy = ly / ll;
    float t = (ccx - line->x1) * ux + (ccy - line->y1) * uy;
    outX = line->x1 + ux * t;
    outY = line->y1 + uy * t;
    return true;
}

void ConstraintHitTester::expandBoundsWithDimensions(
        const std::vector<GeometricConstraint>& constraints, SceneBounds& bounds) {
    if (!bounds.valid) return;
    auto grow = [&bounds](float x, float y) {
        if (x < bounds.minX) bounds.minX = x;
        if (x > bounds.maxX) bounds.maxX = x;
        if (y < bounds.minY) bounds.minY = y;
        if (y > bounds.maxY) bounds.maxY = y;
    };
    for (const GeometricConstraint& gc : constraints) {
        if (!gc.labelOffsetCustom) continue;   // piksel-tabanlı varsayılan: bkz. başlık
        float x1, y1, x2, y2;
        // zoomLevel bu dalda KULLANILMIYOR (labelOffsetCustom yolu tamamen dünya
        // uzayında); yine de bir değer geçmek gerekiyor.
        if (!constraintDimensionSegment(gc, 1.0f, x1, y1, x2, y2)) continue;
        grow(x1, y1);
        grow(x2, y2);
    }
}

bool ConstraintHitTester::constraintDimensionSegment(const GeometricConstraint& gc, float zoomLevel,
                                                     float& x1, float& y1, float& x2, float& y2) {
    if (gc.type == GC_LENGTH) {
        auto* line = dynamic_cast<Line*>(gc.shape);
        if (!line) return false;
        float ldx = line->x2 - line->x1, ldy = line->y2 - line->y1;
        float llen = std::sqrt(ldx * ldx + ldy * ldy);
        float onx = 0.f, ony = 0.f;
        if (llen > 1e-6f) { onx = -ldy / llen; ony = ldx / llen; }
        float offset = effectiveLabelOffset(gc, kLengthDimOffPx / zoomLevel);
        x1 = line->x1 + onx * offset; y1 = line->y1 + ony * offset;
        x2 = line->x2 + onx * offset; y2 = line->y2 + ony * offset;
        return true;
    }
    if (gc.type == GC_RADIUS) {
        // Elips yarı ekseni: ölçü çizgisi merkezden EKSEN ÜZERİNDE elipse gider; etiket
        // ofseti (açı) yalnızca eksenin hangi yarısında olduğunu seçer.
        if (auto* el = dynamic_cast<Ellipse*>(gc.shape)) {
            if (gc.gripA != RX_POINT && gc.gripA != RY_POINT) return false;
            const bool isRx = (gc.gripA == RX_POINT);
            const float a = effectiveLabelOffset(gc, isRx ? 0.0f : 1.5707963f);
            x1 = el->cx; y1 = el->cy;
            if (isRx) { x2 = el->cx + (std::cos(a) >= 0.0f ? el->rx : -el->rx); y2 = el->cy; }
            else      { x2 = el->cx; y2 = el->cy + (std::sin(a) >= 0.0f ? el->ry : -el->ry); }
            return true;
        }
        float cx, cy, r;
        if (!constraintCircleOf(gc.shape, cx, cy, r)) return false;
        float ang = 0.7853982f; // 45°
        if (auto* arc = dynamic_cast<Arc*>(gc.shape)) {
            ang = arc->body->getStartAngle() + arc->body->getSweepAngle() * 0.5f;
        }
        ang = effectiveLabelOffset(gc, ang);
        x1 = cx; y1 = cy;
        x2 = cx + r * std::cos(ang); y2 = cy + r * std::sin(ang);
        return true;
    }
    if (gc.type != GC_DISTANCE_H && gc.type != GC_DISTANCE_V && gc.type != GC_DISTANCE_DIRECT)
        return false;

    // TİP DAĞITIMI ARTIK TEK YERDE: `gripWorldXY`. Eskiden aşağıdaki üç dal (A tarafı,
    // H'nin B tarafı, V'nin B tarafı, DIRECT'in B tarafı) AYNI if-zincirini AYRI AYRI
    // taşıyordu ve zamanla ayrıştı: ELİPS hiçbirine eklenmemişti (bkz. gripWorldXY'deki
    // gerekçe). Kopyalar birleştirilince yeni bir tip eklemek TEK yer değiştiriyor.
    if (!gc.shape) return false;
    double ax, ay;
    if (!gripWorldXY(gc.shape, gc.gripA, ax, ay)) return false;

    // shapeB yoksa ikinci taraf orijin ya da eksene dik izdüşümdür — çözücüdeki
    // axisReference() ile AYNI kural (ConstraintResiduals.cpp); ikisi ayrışmamalı.
    float refX = 0.f, refY = 0.f;
    if (gc.shapeB == nullptr) {
        if (gc.axisRef == CMC_AXIS_X)      { refX = ax;   refY = 0.f; }
        else if (gc.axisRef == CMC_AXIS_Y) { refX = 0.f;  refY = ay;  }
    }

    if (gc.type == GC_DISTANCE_H) {
        double bx = refX, by = refY;
        if (gc.shapeB && !gripWorldXY(gc.shapeB, gc.gripB, bx, by)) return false;
        // Kullanıcı etiketi sürüklediyse ölçü çizgisi ölçülen noktalardan UZAĞA taşınır
        // (klasik teknik resim: ölçü çizgisi kenardan ayrı durur, yardımcı çizgilerle
        // bağlanır). Ofset YOKSA eski davranış birebir korunur (ortalama Y).
        float midY = (ay + by) * 0.5f + effectiveLabelOffset(gc, 0.0f);
        x1 = ax; y1 = midY; x2 = bx; y2 = midY;
        return true;
    }
    if (gc.type == GC_DISTANCE_V) {
        double bx = refX, by = refY;
        if (gc.shapeB && !gripWorldXY(gc.shapeB, gc.gripB, bx, by)) return false;
        float midX = (ax + bx) * 0.5f + effectiveLabelOffset(gc, 0.0f);
        x1 = midX; y1 = ay; x2 = midX; y2 = by;
        return true;
    }
    if (gc.shapeB != nullptr && gc.gripB == NONE) {
        auto* line = dynamic_cast<Line*>(gc.shapeB);
        if (!line) return false;
        float ldx = line->x2 - line->x1, ldy = line->y2 - line->y1;
        float ll = std::sqrt(ldx * ldx + ldy * ldy);
        if (ll < 1e-6f) return false;
        float ux = ldx / ll, uy = ldy / ll;
        float t = (ax - line->x1) * ux + (ay - line->y1) * uy;
        x1 = ax; y1 = ay;
        x2 = line->x1 + ux * t; y2 = line->y1 + uy * t;
        return true;
    }

    double bx = refX, by = refY;
    if (gc.shapeB && !gripWorldXY(gc.shapeB, gc.gripB, bx, by)) return false;
    // GC_DISTANCE_DIRECT: ölçü çizgisi iki noktanın ARASINDA; sürüklenirse ikisine de
    // DİK yönde ötelenir (GC_LENGTH ile aynı işaretli-ofset kuralı).
    float pdx = bx - ax, pdy = by - ay;
    float plen = std::sqrt(pdx * pdx + pdy * pdy);
    float poff = effectiveLabelOffset(gc, 0.0f);
    float pnx = 0.f, pny = 0.f;
    if (plen > 1e-6f) { pnx = -pdy / plen; pny = pdx / plen; }
    x1 = ax + pnx * poff; y1 = ay + pny * poff;
    x2 = bx + pnx * poff; y2 = by + pny * poff;
    return true;
}

bool ConstraintHitTester::constraintAngleWedge(const GeometricConstraint& gc,
                                               float& vx, float& vy, float& fromRad, float& sweepRad) {
    if (gc.type != GC_ANGLE) return false;

    if (gc.shapeB == nullptr && gc.axisRef == CMC_GRIP) {
        auto* arc = dynamic_cast<Arc*>(gc.shape);
        if (!arc) return false;
        vx = arc->getCenterX(); vy = arc->getCenterY();
        fromRad  = arc->body->getStartAngle();
        sweepRad = arc->body->getSweepAngle();
        return true;
    }

    auto* lineA = dynamic_cast<Line*>(gc.shape);
    if (!lineA) return false;
    float ldx = lineA->x2 - lineA->x1, ldy = lineA->y2 - lineA->y1;
    if (gc.shapeB) {
        auto* lineB = dynamic_cast<Line*>(gc.shapeB);
        if (!lineB) return false;
        float bdx = lineB->x2 - lineB->x1, bdy = lineB->y2 - lineB->y1;
        const float denom = ldx * bdy - ldy * bdx;
        const float lenA = std::hypot(ldx, ldy), lenB = std::hypot(bdx, bdy);
        if (lenA < 1e-6f || lenB < 1e-6f) return false;
        // Köşe: buluşan uçlar. Kesişim noktası 180°'de (aynı doğrultu) YOKTUR ve yakınında uçar — ölçü kayboluyordu (2026-12-20).
        float gap = 1e30f, jx = 0.0f, jy = 0.0f;
        for (int ea = 0; ea < 2; ++ea) for (int eb = 0; eb < 2; ++eb) {
            const float ax = ea ? lineA->x2 : lineA->x1, ay = ea ? lineA->y2 : lineA->y1;
            const float bx = eb ? lineB->x2 : lineB->x1, by = eb ? lineB->y2 : lineB->y1;
            const float d = std::hypot(ax - bx, ay - by);
            if (d < gap) { gap = d; jx = (ax + bx) * 0.5f; jy = (ay + by) * 0.5f; }
        }
        if (gap < 1e-3f * std::min(lenA, lenB) || std::fabs(denom) <= 1e-5f * lenA * lenB) {
            vx = jx; vy = jy;
        } else {
            const float t = ((lineB->x1 - lineA->x1) * bdy - (lineB->y1 - lineA->y1) * bdx) / denom;
            vx = lineA->x1 + ldx * t; vy = lineA->y1 + ldy * t;
        }

        // Yayın hangi yöne bakacağını çizgilerin GERÇEK (köşeye UZAK/kalan) uçlarına
        // göre belirle — x1/x2 depolama SIRASINA güvenme. 2026-08-24 teşhis logu bunu
        // kanıtladı: pah'lı bir köşede HER İKİ çizginin de köşeye yakın ucu x2'ydi, ham
        // (x2-x1) yönü köşeden UZAKLAŞMAK yerine köşeYE doğru işaret ediyordu — yay
        // gerçek çizgi gövdelerinin TAM TERSİNE, boş/kırpılmış bölgeye çiziliyordu ve
        // hiçbir sürükleme onu doğru tarafa taşıyamıyordu (yalnızca yarıçap değişiyordu).
        auto farAngleFromVertex = [&](Line* l) {
            float d1 = std::hypot(l->x1 - vx, l->y1 - vy);
            float d2 = std::hypot(l->x2 - vx, l->y2 - vy);
            float fx = (d1 >= d2) ? l->x1 : l->x2;
            float fy = (d1 >= d2) ? l->y1 : l->y2;
            return std::atan2(fy - vy, fx - vx);
        };
        fromRad = farAngleFromVertex(lineA);
        float toRad = farAngleFromVertex(lineB);
        // Genişlik de (SADECE bu iki-çizgi dalında) gc.value yerine gerçek uzak-uç
        // açılarından türetilir — gc.value, depolanan (x2-x1) yönlerine göre tanımlı
        // olduğundan, köşeye yakın uç x1 mi x2 mi olduğuna göre görünürdeki gerçek
        // açıdan (nadiren) 180° farklı olabilir; buradaki hesap HER ZAMAN gerçek
        // gövdeler arasındaki görünür açıyı verir.
        if (gc.angleView >= 0) {   // yan ve yön kısıtta saklı: tahmin yok
            sweepRad = (float)(angleDisplayValueDeg(gc) * M_PI / 180.0) * ((gc.angleView & 2) ? -1.0f : 1.0f);
            // Ters açılar eşit: bitişi B'nin gövdesine bakan ışın çifti seçilir.
            if (std::cos((double)fromRad + sweepRad - toRad) < 0.0) fromRad += (float)M_PI;
            return true;
        }
        sweepRad = (float)std::remainder((double)(toRad - fromRad), 2.0 * M_PI);
        // Köşe oluşturmayan çizgilerde geniş yan yerine küçük yan ölçülür (gösterilir).
        if (std::fabs(sweepRad) > (float)M_PI * 0.5f && AngleConstraint::linesFormNoCorner(lineA, lineB)) {
            fromRad += (float)M_PI;
            sweepRad = (float)std::remainder((double)(toRad - fromRad), 2.0 * M_PI);
        }
        return true;
    } else if (gc.axisRef == CMC_AXIS_X || gc.axisRef == CMC_AXIS_Y) {
        const bool axX = gc.axisRef == CMC_AXIS_X;
        fromRad = axX ? 0.0f : (float)M_PI * 0.5f;
        const float len = std::hypot(ldx, ldy);
        if (len < 1e-6f) return false;
        // Menteşe ucu: ölçülen ışının başladığı uç.
        const double ray = (axX ? 0.0 : M_PI * 0.5) + gc.value * M_PI / 180.0;
        const bool startHinge = ldx * std::cos(ray) + ldy * std::sin(ray) >= 0.0;
        const float hx = startHinge ? lineA->x1 : lineA->x2, hy = startHinge ? lineA->y1 : lineA->y2;
        vx = axX ? hx : 0.0f; vy = axX ? 0.0f : hy;   // eksene (neredeyse) paralel: menteşenin eksendeki izdüşümü
        const float across = axX ? ldy : ldx;
        if (std::fabs(across) > 1e-5f * len) {
            const float t = -(axX ? lineA->y1 : lineA->x1) / across;
            const float ix = lineA->x1 + ldx * t, iy = lineA->y1 + ldy * t;
            if (std::fabs(across) > 0.02f * len || std::hypot(ix - hx, iy - hy) <= len) { vx = axX ? ix : 0.0f; vy = axX ? 0.0f : iy; }
        }
    } else return false;

    // YALNIZCA Line-Eksen dalı buraya düşer (Line-Line dalı yukarıda kendi gerçek-
    // geometri hesabıyla erken return ediyor). Burada "karşı taraf" gerçek bir Line
    // değil eksenin kendisi olduğundan x1/x2 belirsizliği yok — gc.value doğrudan
    // güvenilir. gc.value [0°,360°) ham CCW değeri olabileceğinden (çözücünün "en az
    // hareket" seçimi 300° gibi bir reflex değer saklayabilir) yine de KISA yayı
    // göstermek için (-180°,180°] aralığına sarılır — çözücüye/gc.value'ya DOKUNULMAZ,
    // yalnızca GÖSTERİM.
    if (gc.angleView >= 0) {   // ölçünün başladığı uç ve yön kısıtta saklı
        if (gc.angleView & 1) fromRad += (float)M_PI;
        sweepRad = (float)(angleDisplayValueDeg(gc) * M_PI / 180.0) * ((gc.angleView & 2) ? -1.0f : 1.0f);
        return true;
    }
    sweepRad = (float)std::remainder(gc.value * (double)M_PI / 180.0, 2.0 * M_PI);
    return true;
}

float ConstraintHitTester::angleWedgeRadius(const GeometricConstraint& gc, float zoomLevel) {
    return effectiveLabelOffset(gc, kAngleWedgeRadPx / zoomLevel);
}

double ConstraintHitTester::angleDisplayValueDeg(const GeometricConstraint& gc) {
    if (gc.shapeB == nullptr && gc.axisRef == CMC_GRIP) return gc.value; // Arc kendi açısı: CCW belirsizliği yok
    if (gc.angleView >= 0) {
        double v = gc.value - ((gc.angleView & 1) ? 180.0 : 0.0);
        if (gc.angleView & 2) v = -v;
        v = std::fmod(v, 360.0);
        if (v < 0.0) v += 360.0;
        return v > 360.0 - 1e-9 ? 0.0 : v;
    }
    const double shortSide = std::fabs(std::remainder(gc.value, 360.0));
    float vx, vy, fromRad, sweepRad;
    if (!gc.shapeB || !constraintAngleWedge(gc, vx, vy, fromRad, sweepRad)) return shortSide;
    // Çizgi-çizgi: çizilen yay hangi yandaysa (açı ya da bütünleri) onun SAKLANAN değerden türetilmiş tam karşılığı.
    const double drawn = std::fabs((double)sweepRad) * 180.0 / M_PI;
    constexpr double kMatchDeg = 0.05;
    if (std::fabs(drawn - shortSide) <= kMatchDeg) return shortSide;
    if (std::fabs(drawn - (180.0 - shortSide)) <= kMatchDeg) return 180.0 - shortSide;
    return drawn;   // kısıt henüz sağlanmıyor (çözüm ortası): görünen açı
}

bool ConstraintHitTester::constraintIconAnchor(const GeometricConstraint& gc, int side, float zoomLevel,
                                               float& outX, float& outY) {
    switch (gc.type) {
        case GC_HORIZONTAL:
        case GC_VERTICAL: {
            if (side != 0) return false;
            auto* line = dynamic_cast<Line*>(gc.shape);
            if (!line) return false;
            float lx = line->x2 - line->x1, ly = line->y2 - line->y1;
            if (std::sqrt(lx * lx + ly * ly) < kMinLinePx / zoomLevel) return false;
            float midX = (line->x1 + line->x2) * 0.5f;
            float midY = (line->y1 + line->y2) * 0.5f;
            float off  = kHVIconOffPx / zoomLevel;
            if (gc.type == GC_HORIZONTAL) { outX = midX;       outY = midY + off; }
            else                          { outX = midX - off; outY = midY;       }
            return true;
        }
        case GC_PARALLEL:
        case GC_EQUAL_LENGTH: {
            if (side != 0 && side != 1) return false;
            auto* line = dynamic_cast<Line*>(side == 0 ? gc.shape : gc.shapeB);
            if (!line) return false;
            float lx = line->x2 - line->x1, ly = line->y2 - line->y1;
            if (std::sqrt(lx * lx + ly * ly) < kMinLinePx / zoomLevel) return false;
            // Çizgi boyunca, ortadan iki yana: 0, +1, -1, +2, -2…
            const int   n = gc.iconSlot[side];
            const float k = (n % 2 ? 1.0f : -1.0f) * (float)((n + 1) / 2) * kIconStepPx / (zoomLevel * std::sqrt(lx * lx + ly * ly));
            outX = (line->x1 + line->x2) * 0.5f + lx * k;
            outY = (line->y1 + line->y2) * 0.5f + ly * k;
            return true;
        }
        case GC_TANGENT: {
            if (side != 0) return false;
            if (!constraintTangentPoint(gc.shape, gc.shapeB, outX, outY)) return false;
            // İKİ eğrinin de ÜZERİNDE olmayan bir değme noktasına ikon ÇİZİLMEZ.
            //
            // Kullanıcı bildirimi (2026-09-02): birbirine teğet iki dairenin değme
            // noktasının iki yanına da yuvarlatma yapılınca, değme noktası artık
            // yayların arasındaki BOŞLUKTA kalıyor ama camgöbeği "×" orada duruyordu —
            // hiçbir eğrinin geçmediği bir yeri işaretleyen bir işaret.
            //
            // Kural fillet'e ÖZGÜ DEĞİL: teğet bir daireyi değme noktasından uzakta
            // kırpınca da aynı durum oluşur. KISITLAMA DURUR (iki merkezi tutan şey
            // odur; silinseydi bir serbestlik derecesi açılırdı) — yalnızca canvas
            // işareti gizlenir. Kısıtlama, Kısıtlamalar panelinde görünür ve
            // silinebilir kalır.
            //
            // Aynı fonksiyon hem ÇİZİMİ hem HİT-TEST'i beslediği için (bkz. çağıranlar)
            // görünmeyen bir ikon yanlışlıkla seçilemez de.
            const float eps = kTangentIconOnCurveEps;
            return TrimTool::pointLiesOnShape(gc.shape,  outX, outY, eps) &&
                   TrimTool::pointLiesOnShape(gc.shapeB, outX, outY, eps);
        }
        case GC_EQUAL_RADIUS: {
            if (side != 0 && side != 1) return false;
            float cx, cy, r;
            if (!constraintCircleOf(side == 0 ? gc.shape : gc.shapeB, cx, cy, r)) return false;
            float ang = 0.7853982f; // 45°, GC_RADIUS ölçü ikonuyla aynı varsayılan açı
            // Yay 45°'den geçmiyorsa simge boşlukta kalıyordu (metamorfik tohum 214, 2026-12-24): yayın ortasına konur.
            if (auto* arc = dynamic_cast<Arc*>(side == 0 ? gc.shape : gc.shapeB)) {
                const auto d = arc->getIntersectionData().arc;
                double off = std::fmod((double)ang - d.startAngle, 2.0 * M_PI);
                if (off < 0) off += 2.0 * M_PI;
                if (off > d.sweepAngle) ang = (float)(d.startAngle + 0.5 * d.sweepAngle);
            }
            outX = cx + r * std::cos(ang) + gc.iconSlot[side] * kIconStepPx / zoomLevel;   // dışa doğru yan yana
            outY = cy + r * std::sin(ang);
            return true;
        }
        case GC_CONCENTRIC: {
            if (side != 0 && side != 1) return false;
            float cx, cy, r;
            if (!constraintCircleOf(side == 0 ? gc.shape : gc.shapeB, cx, cy, r)) return false;
            outX = cx + gc.iconSlot[side] * kIconStepPx / zoomLevel; outY = cy; // ilk simge merkezin KENDİSİ — çözüldükten sonra iki taraf çakışır
            return true;
        }
        // GC_FIXED_POINT: konum çözümü GC_POINT_ON_SHAPE ile BİREBİR AYNI (gc.shape'in
        // gc.gripA'sının GÜNCEL konumu) — ikonu her zaman şeklin ŞU ANKİ grip konumunda
        // gösterir (hedef X/Y'de DEĞİL; çözücü zaten ikisini eşitlemiş olmalı).
        case GC_POINT_ON_SHAPE:
        case GC_FIXED_POINT: {
            if (side != 0) return false;
            return gripWorldXYf(gc.shape, gc.gripA, outX, outY);
        }
        // Simetri: ikon İKİ noktanın da üzerinde (side 0 = birinci, side 1 = ikinci).
        // Eş Uzunluk/Eş Yarıçap'taki "her iki tarafa da çiz" deseniyle aynı.
        case GC_SYMMETRIC: {
            if (side == 0) return gripWorldXYf(gc.shape,  gc.gripA, outX, outY);
            if (side == 1) return gripWorldXYf(gc.shapeB, gc.gripB, outX, outY);
            return false;
        }
        case GC_LENGTH:
        case GC_RADIUS:
        case GC_DISTANCE_H:
        case GC_DISTANCE_V:
        case GC_DISTANCE_DIRECT: {
            if (side != 0) return false;
            float x1, y1, x2, y2;
            if (!constraintDimensionSegment(gc, zoomLevel, x1, y1, x2, y2)) return false;
            outX = (x1 + x2) * 0.5f; outY = (y1 + y2) * 0.5f;
            return true;
        }
        case GC_ANGLE: {
            if (side != 0) return false;
            float vx, vy, fromRad, sweepRad;
            if (!constraintAngleWedge(gc, vx, vy, fromRad, sweepRad)) return false;
            float midAng = fromRad + sweepRad * 0.5f;
            float wedgeR = angleWedgeRadius(gc, zoomLevel);
            outX = vx + std::cos(midAng) * wedgeR;
            outY = vy + std::sin(midAng) * wedgeR;
            return true;
        }
    }
    return false;
}

bool ConstraintHitTester::constraintDistanceEndpoints(const GeometricConstraint& gc,
                                                      float& ax, float& ay, float& bx, float& by) {
    if (gc.type != GC_DISTANCE_H && gc.type != GC_DISTANCE_V && gc.type != GC_DISTANCE_DIRECT)
        return false;
    if (!gripWorldXYf(gc.shape, gc.gripA, ax, ay)) return false;

    if (gc.shapeB == nullptr) {
        if (gc.axisRef == CMC_AXIS_X)      { bx = ax;  by = 0.f; }
        else if (gc.axisRef == CMC_AXIS_Y) { bx = 0.f; by = ay;  }
        else                               { bx = 0.f; by = 0.f; }   // orijine mesafe
        return true;
    }
    // Noktadan ÇİZGİYE dik mesafe: ikinci nokta, noktanın çizgi üzerindeki AYAĞI.
    if (gc.gripB == NONE) {
        auto* line = dynamic_cast<Line*>(gc.shapeB);
        if (!line) return false;
        float ldx = line->x2 - line->x1, ldy = line->y2 - line->y1;
        float ll = std::sqrt(ldx * ldx + ldy * ldy);
        if (ll < 1e-6f) return false;
        float ux = ldx / ll, uy = ldy / ll;
        float t = (ax - line->x1) * ux + (ay - line->y1) * uy;
        bx = line->x1 + ux * t; by = line->y1 + uy * t;
        return true;
    }
    return gripWorldXYf(gc.shapeB, gc.gripB, bx, by);
}

bool ConstraintHitTester::isChamferOwnAngle(const GeometricConstraint& gc) {
    if (gc.type != GC_ANGLE) return false;
    auto* a = dynamic_cast<Line*>(gc.shape);
    auto* b = dynamic_cast<Line*>(gc.shapeB);
    return (a && a->isChamferEdge) || (b && b->isChamferEdge);
}

float ConstraintHitTester::effectiveLabelOffset(const GeometricConstraint& gc, float defaultValue) {
    if (gc.labelOffsetCustom) return gc.labelOffset;
    if (gc.labelAutoSlot >= 0) return gc.labelAutoOffset;
    return defaultValue;
}

void ConstraintHitTester::dimensionLabelCenter(float x1, float y1, float x2, float y2, float zoomLevel,
                                               float& outX, float& outY) {
    float dx = x2 - x1, dy = y2 - y1;
    float len = std::sqrt(dx * dx + dy * dy);
    float nx = 0.f, ny = 0.f;
    if (len > 1e-6f) { nx = -dy / len; ny = dx / len; }
    const float off = kLabelGapPx / zoomLevel;
    outX = (x1 + x2) * 0.5f + nx * off;
    outY = (y1 + y2) * 0.5f + ny * off;
}

void ConstraintHitTester::angleLabelCenter(float vx, float vy, float fromRad, float sweepRad, float wedgeR,
                                           float zoomLevel, float& outX, float& outY) {
    const float midAng = fromRad + sweepRad * 0.5f;
    const float labelR = wedgeR + kLabelGapPx / zoomLevel;
    outX = vx + std::cos(midAng) * labelR;
    outY = vy + std::sin(midAng) * labelR;
}

bool ConstraintHitTester::dimensionLabelText(ShapeBox* box, const GeometricConstraint& gc,
                                             char* buf, unsigned bufSize) {
    switch (gc.type) {
        case GC_LENGTH: {
            double aDist = 0.0f, phiDeg = 0.0f;
            if (box && CornerArtifacts::chamferDisplay(box, gc.shape, aDist, phiDeg)) {
                // Değerler öteki etiketlerle AYNI biçimde (kDisplayDecimals, sondaki sıfırlar
                // atılır). Eskiden "%.1f": 1.25'lik pah "1.3x45°" görünüyordu, 2 ise "2.0x45°"
                // (2026-11-07, L braket — CNC hassasiyeti, bkz. DisplayFormat.h).
                char a[24], p[24];
                Text7SegmentRenderer::formatNumber(a, sizeof a, aDist);
                Text7SegmentRenderer::formatNumber(p, sizeof p, phiDeg);
                snprintf(buf, bufSize, "%sx%s*", a, p);
                return true;
            }
            Text7SegmentRenderer::formatNumber(buf, bufSize, gc.value);
            return true;
        }
        case GC_RADIUS:
        case GC_DISTANCE_H:
        case GC_DISTANCE_V:
        case GC_DISTANCE_DIRECT:
            Text7SegmentRenderer::formatNumber(buf, bufSize, gc.value);
            return true;
        case GC_ANGLE:
            if (isChamferOwnAngle(gc)) return false;   // pahın etiketi "a x φ" — çizilmiyor
            Text7SegmentRenderer::formatNumber(buf, bufSize, angleDisplayValueDeg(gc));
            return true;
        default:
            return false;
    }
}

bool ConstraintHitTester::dimensionLabelAnchor(const GeometricConstraint& gc, float zoomLevel,
                                               float& outX, float& outY) {
    if (gc.type == GC_ANGLE) {
        float vx, vy, fromRad, sweepRad;
        if (!constraintAngleWedge(gc, vx, vy, fromRad, sweepRad)) return false;
        angleLabelCenter(vx, vy, fromRad, sweepRad, angleWedgeRadius(gc, zoomLevel), zoomLevel, outX, outY);
        return true;
    }
    float x1, y1, x2, y2;
    if (!constraintDimensionSegment(gc, zoomLevel, x1, y1, x2, y2)) return false;
    dimensionLabelCenter(x1, y1, x2, y2, zoomLevel, outX, outY);
    return true;
}

bool ConstraintHitTester::gripBeatsLabel(const ShapeBox* box, float worldX, float worldY, float labelD2, float gripTol) {
    if (!box || labelD2 <= 0.0f) return false;
    const double limit = std::min((double)labelD2, (double)gripTol * gripTol);
    for (const auto& g : box->getAllGripPositions()) {
        const double dx = g.first - worldX, dy = g.second - worldY;
        if (dx * dx + dy * dy < limit) return true;
    }
    return false;
}

bool ConstraintHitTester::shapeBeatsLabel(ShapeBox* box, float worldX, float worldY, float labelD2, float selectTol) {
    if (gripBeatsLabel(box, worldX, worldY, labelD2, selectTol)) return true;
    if (!box || labelD2 <= 0.0f) return false;
    const double limit = std::min((double)labelD2, (double)selectTol * selectTol);
    for (Shape* s : box->shapes) {
        if (!s || !s->isVisible()) continue;   // gizli yardımcı geometri seçilemez (bkz. Line::hitTest)
        const double d = ShapeRepository::bodyDistance(box, s, worldX, worldY);
        if (d * d < limit) return true;
    }
    return false;
}
