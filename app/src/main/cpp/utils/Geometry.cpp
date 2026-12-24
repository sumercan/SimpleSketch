#include "Geometry.h"
#include <cmath>
#include <algorithm>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// Açı normalize eden yardımcı fonksiyon (0-360)
static double wrap360(double a) {
    double res = fmod(a, 360.0);
    if (res < 0) res += 360.0;
    return res;
}

// Teğetlik toleransı — dünya birimlerinde, yarıçapla ÖLÇEKLENİR.
//
// NEDEN GEREKLİ: bir GC_TANGENT kısıtlaması çözücü tarafından TAM değil, yakınsama
// hatası kadar (tipik olarak ~1e-4 … ~1e-2 birim) sağlanır. Yani "teğet" bir çizgi
// gerçekte çemberin kıl payı DIŞINDA ya da İÇİNDE kalır. Kesişim matematiği bunu ham
// haliyle değerlendirince iki YANLIŞ sonuçtan biri çıkar:
//   - kıl payı dışarıda → det < 0 → HİÇ kesişim yok. Kırp kesecek sınır bulamayıp
//     şeklin TAMAMINI siler (2026-08-28, slot senaryosu: teğet iki daire + iki çizgi;
//     daireyi kırpmak daireyi yok ediyordu, çizgiyi kırpmak yanlış yerden kesiyordu).
//   - kıl payı içeride → birbirine çok yakın İKİ kök → Kırp sıfıra yakın uzunlukta
//     dejenere bir parça üretir.
// Doğru cevap her iki durumda da AYNI: TEK bir değme noktası (dikmenin ayağı).
//
// Koddaki eski koruma (`std::abs(det) < 1e-6`) ölçeklenmemişti: det, A·r² mertebesinde
// büyüdüğü için tipik bir sahnede (A~8000, r~20) bu eşik ~1e-12 birimlik bir sapmaya
// karşılık geliyordu, yani pratikte HİÇ tetiklenmiyordu.
double Geometry::tangencyTolerance(double radius) {
    return std::max(1e-3, std::abs(radius) * 5e-4);
}

// Bkz. Geometry.h — teğet köşede iki ucun ayrılabileceği en büyük mesafe.
double Geometry::tangentCornerTolerance(double radius) {
    const double r = std::abs(radius);
    return 2.0 * std::sqrt(2.0 * r * tangencyTolerance(r));
}

// Segment parametresi (t) segmentin İÇİNDE mi? Uçlarda DÜNYA ölçeğinde küçük bir pay
// bırakılır ve sonuç [0,1]'e kırpılır.
//
// NEDEN: kesişim noktası tam bir uç noktaya denk geldiğinde (teğet slotta çizgiyi
// kırptıktan sonra oluşan tipik durum) t, double yuvarlamasıyla 0'ın ya da 1'in kıl payı
// DIŞINA düşer. Ham `t >= 0 && t <= 1` kontrolü bunu eleyince şeklin bir kesme sınırı
// EKSİLİR ve Kırp, bölünecek sınır bulamayıp şeklin TAMAMINI siler. Ölçülen gerçek
// örnek (2026-08-28, slot senaryosu): simetrik iki daireden solda t = -1.6e-8 (yani
// segmentin ~1 MİKRON dışında) çıkıp daire yok oluyor, sağda t = 0.99999994 çıkıp
// doğru çalışıyordu — davranış tamamen yuvarlama şansına bağlıydı.
static bool clampTOnSegment(double t, double segLen, double& outT) {
    const double kEndpointSlackWorld = 1e-3; // dünya birimi — görsel olarak sıfır
    double eps = (segLen > 1e-6) ? (kEndpointSlackWorld / segLen) : 0.0;
    if (t < -eps || t > 1.0 + eps) return false;
    outT = std::min(1.0, std::max(0.0, t));
    return true;
}

// Çizgi ile çemberin TEĞET olup olmadığına bakar; teğetse tek değme noktasının
// doğru üzerindeki parametresini (t) verir. Sonsuz doğruya göre çalışır — segment
// sınırı (0..1) ve yay açı aralığı kontrolü ÇAĞIRANA aittir.
static bool lineCircleTangentT(double x1, double y1, double x2, double y2,
                               double cx, double cy, double radius, double& outT) {
    double dx = x2 - x1, dy = y2 - y1;
    double len2 = dx * dx + dy * dy;
    if (len2 < 1e-12) return false;
    double len = std::sqrt(len2);
    double dperp = std::abs(dx * (y1 - cy) - dy * (x1 - cx)) / len;
    if (std::abs(dperp - std::abs(radius)) > Geometry::tangencyTolerance(radius)) return false;
    // Dikmenin ayağı: merkezin doğru üzerindeki izdüşümü
    outT = -(dx * (x1 - cx) + dy * (y1 - cy)) / len2;
    return true;
}

// İki çemberin (dış ya da iç) TEĞET olup olmadığına bakar; teğetse tek değme
// noktasını verir. Gerekçe lineCircleTangentT ile aynı: çözücü teğetliği tam değil,
// yakınsama hatası kadar sağlar; ham karşılaştırma (`d > r1 + r2` / `d < |r1-r2|`)
// böyle bir çifti "hiç kesişmiyor" sayıp Kırp'ın şekli tümden silmesine yol açar.
static bool circleCircleTangentPoint(double cx1, double cy1, double r1,
                                     double cx2, double cy2, double r2,
                                     double& outX, double& outY) {
    double dx = cx2 - cx1, dy = cy2 - cy1;
    double d = std::sqrt(dx * dx + dy * dy);
    if (d < 1e-6) return false;
    double tol = std::max(Geometry::tangencyTolerance(r1), Geometry::tangencyTolerance(r2));
    double ux = dx / d, uy = dy / d;
    if (std::abs(d - (r1 + r2)) <= tol) {          // dış teğet
        outX = cx1 + ux * r1; outY = cy1 + uy * r1;
        return true;
    }
    if (std::abs(d - std::abs(r1 - r2)) <= tol) {  // iç teğet
        double sign = (r1 > r2) ? 1.0 : -1.0;
        outX = cx1 + ux * r1 * sign; outY = cy1 + uy * r1 * sign;
        return true;
    }
    return false;
}

// Bir noktanın yayın sınırları içinde olup olmadığını kontrol eder
static bool isPointOnArc(double px, double py, double cx, double cy, double radius, double startAngleRad, double sweepAngleRad) {
    double dx = px - cx;
    double dy = py - cy;
    double dist = std::sqrt(dx * dx + dy * dy);

    // 1. Mesafe kontrolü (Radius toleransı)
    if (std::abs(dist - radius) > 0.05) return false;

    // 2. Açı kontrolü
    // Yayın BAŞLANGICINDAN itibaren, süpürme yönünde ölçülen fark. Tolerans her İKİ
    // uçta da simetrik olmalı:
    //   Bitiş ucu  → `<= |sweep| + tol` zaten kapsıyordu.
    //   Başlangıç ucu → HATALIYDI. Nokta tam başlangıç açısındayken double yuvarlaması
    //   farkı bir kıl payı NEGATİF yapabiliyor; wrap360 bunu 0 yerine ~360'a taşıyıp
    //   noktayı yayın DIŞINDA sayıyordu. Sonuç: bir yayın ucundan geçen çizginin O
    //   uçtaki kesişimi bulunamıyor, diğeri bulunuyordu — kırpma "kesici sınır yok"
    //   sanıp şeklin TAMAMINI siliyordu (2026-08-21'de kullanıcının bildirdiği hata).
    //   Negatif süpürmede durum daha da kötüydü: başlangıçtaki nokta tam olarak 360
    //   farkla ölçülüp yuvarlama olmadan bile reddediliyordu.
    const double tolDeg = 0.1;
    double startDeg  = startAngleRad * 180.0 / M_PI;
    double sweepDeg  = sweepAngleRad * 180.0 / M_PI;
    double targetDeg = std::atan2(dy, dx) * 180.0 / M_PI;

    // Süpürme yönünde başlangıçtan uzaklık, [0,360)
    double rel = (sweepDeg >= 0) ? wrap360(targetDeg - startDeg)
                                : wrap360(startDeg - targetDeg);
    // 360'a çok yakınsa nokta başlangıcın bir kıl payı GERİSİNDE: sarmayı geri al ki
    // küçük negatif bir değer olsun ve tolerans içinde kalsın.
    if (rel > 360.0 - tolDeg) rel -= 360.0;

    return rel <= std::abs(sweepDeg) + tolDeg;
}

std::vector<IntersectPoint> Geometry::intersectLineLine(
    double x1, double y1, double x2, double y2,
    double x3, double y3, double x4, double y4
) {
    std::vector<IntersectPoint> result;

    double den = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4);
    if (std::abs(den) < 1e-6) return result; // Paralel doğrular

    double t = ((x1 - x3) * (y3 - y4) - (y1 - y3) * (x3 - x4)) / den;
    double u = -((x1 - x2) * (y1 - y3) - (y1 - y2) * (x1 - x3)) / den;

    // Uçlarda pay: bir çizginin ucu ötekinin ÜSTÜNDEYSE (Çakışık) çözücü yuvarlaması kadar berisinde kalabilir. Ham 0..1
    // kontrolü o değmeyi kaçırınca Kırp bir SONRAKİ kesişime kadar siliyordu (2026-12-23, kullanıcı telefonda buldu).
    double ct, cu;
    if (clampTOnSegment(t, std::hypot(x2 - x1, y2 - y1), ct) && clampTOnSegment(u, std::hypot(x4 - x3, y4 - y3), cu)) {
        double ix = x1 + ct * (x2 - x1);
        double iy = y1 + ct * (y2 - y1);
        result.push_back({ix, iy});
    }

    return result;
}

std::vector<IntersectPoint> Geometry::intersectLineArc(
    double x1, double y1, double x2, double y2,
    double cx, double cy, double radius, double startAngle, double sweepAngle
) {
    std::vector<IntersectPoint> result;

    // Doğrunun denklemi: P = P1 + t(P2 - P1)
    double dx = x2 - x1;
    double dy = y2 - y1;

    // Çember denklemi: (x-cx)^2 + (y-cy)^2 = r^2
    double A = dx * dx + dy * dy;
    double B = 2 * (dx * (x1 - cx) + dy * (y1 - cy));
    double C = (x1 - cx) * (x1 - cx) + (y1 - cy) * (y1 - cy) - radius * radius;

    // TEĞET (ya da teğete çok yakın) durum: tek değme noktası — bkz. tangencyTolerance.
    double tt;
    if (lineCircleTangentT(x1, y1, x2, y2, cx, cy, radius, tt)) {
        double ct;
        if (clampTOnSegment(tt, std::sqrt(A), ct)) {
            double px = x1 + ct * dx, py = y1 + ct * dy;
            if (isPointOnArc(px, py, cx, cy, radius, startAngle, sweepAngle))
                result.push_back({px, py});
        }
        return result;
    }

    double det = B * B - 4 * A * C;
    if (det < 0) return result; // Kesişim yok

    double t1 = (-B + std::sqrt(det)) / (2 * A);
    double t2 = (-B - std::sqrt(det)) / (2 * A);

    double ts[] = {t1, t2};
    for (int i = 0; i < 2; i++) {
        double t;
        if (clampTOnSegment(ts[i], std::sqrt(A), t)) {
            double px = x1 + t * dx;
            double py = y1 + t * dy;

            if (isPointOnArc(px, py, cx, cy, radius, startAngle, sweepAngle)) {
                result.push_back({px, py});
            }
        }
    }

    return result;
}

std::vector<IntersectPoint> Geometry::intersectArcArc(
    double cx1, double cy1, double r1, double sa1, double sw1,
    double cx2, double cy2, double r2, double sa2, double sw2
) {
    std::vector<IntersectPoint> result;

    double dx = cx2 - cx1;
    double dy = cy2 - cy1;
    double d = std::sqrt(dx * dx + dy * dy);

    // TEĞET (ya da teğete çok yakın) durum: tek değme noktası.
    double tx, ty;
    if (circleCircleTangentPoint(cx1, cy1, r1, cx2, cy2, r2, tx, ty)) {
        if (isPointOnArc(tx, ty, cx1, cy1, r1, sa1, sw1) &&
            isPointOnArc(tx, ty, cx2, cy2, r2, sa2, sw2))
            result.push_back({tx, ty});
        return result;
    }

    if (d > r1 + r2 || d < std::abs(r1 - r2) || d < 1e-6) return result;

    double a = (r1 * r1 - r2 * r2 + d * d) / (2 * d);
    double h = std::sqrt(std::max(0.0, r1 * r1 - a * a));
    double x2_temp = cx1 + a * dx / d;
    double y2_temp = cy1 + a * dy / d;

    double rx = -dy * (h / d);
    double ry = dx * (h / d);

    double i1x = x2_temp + rx;
    double i1y = y2_temp + ry;
    double i2x = x2_temp - rx;
    double i2y = y2_temp - ry;

    double ptsX[] = {i1x, i2x};
    double ptsY[] = {i1y, i2y};

    for (int i = 0; i < 2; i++) {
        if (isPointOnArc(ptsX[i], ptsY[i], cx1, cy1, r1, sa1, sw1) &&
            isPointOnArc(ptsX[i], ptsY[i], cx2, cy2, r2, sa2, sw2)) {
            result.push_back({ptsX[i], ptsY[i]});
        }
        if (h < 1e-6) break;
    }

    return result;
}

std::vector<IntersectPoint> Geometry::intersectLineRing(
    double x1, double y1, double x2, double y2,
    double cx, double cy, double radius
) {
    std::vector<IntersectPoint> result;
    double dx = x2 - x1;
    double dy = y2 - y1;
    double A = dx * dx + dy * dy;
    double B = 2 * (dx * (x1 - cx) + dy * (y1 - cy));
    double C = (x1 - cx) * (x1 - cx) + (y1 - cy) * (y1 - cy) - radius * radius;

    // TEĞET (ya da teğete çok yakın) durum: tek değme noktası — bkz. tangencyTolerance.
    double tt;
    if (lineCircleTangentT(x1, y1, x2, y2, cx, cy, radius, tt)) {
        double ct;
        if (clampTOnSegment(tt, std::sqrt(A), ct))
            result.push_back({x1 + ct * dx, y1 + ct * dy});
        return result;
    }

    double det = B * B - 4 * A * C;
    if (det < 0) return result;

    double t1 = (-B + std::sqrt(det)) / (2 * A);
    double t2 = (-B - std::sqrt(det)) / (2 * A);

    double ts[] = {t1, t2};
    for (int i = 0; i < 2; i++) {
        double t;
        if (clampTOnSegment(ts[i], std::sqrt(A), t)) {
            result.push_back({x1 + t * dx, y1 + t * dy});
        }
    }
    return result;
}

std::vector<IntersectPoint> Geometry::intersectRingRing(
    double cx1, double cy1, double r1,
    double cx2, double cy2, double r2
) {
    std::vector<IntersectPoint> result;
    double dx = cx2 - cx1;
    double dy = cy2 - cy1;
    double d = std::sqrt(dx * dx + dy * dy);

    // TEĞET (ya da teğete çok yakın) durum: tek değme noktası.
    double tx, ty;
    if (circleCircleTangentPoint(cx1, cy1, r1, cx2, cy2, r2, tx, ty)) {
        result.push_back({tx, ty});
        return result;
    }

    if (d > r1 + r2 || d < std::abs(r1 - r2) || d < 1e-6) return result;

    double a = (r1 * r1 - r2 * r2 + d * d) / (2 * d);
    double h = std::sqrt(std::max(0.0, r1 * r1 - a * a));
    double x2_temp = cx1 + a * dx / d;
    double y2_temp = cy1 + a * dy / d;

    double rx = -dy * (h / d);
    double ry = dx * (h / d);

    result.push_back({x2_temp + rx, y2_temp + ry});
    if (h > 1e-6) {
        result.push_back({x2_temp - rx, y2_temp - ry});
    }
    return result;
}

std::vector<IntersectPoint> Geometry::intersectArcRing(
    double cx1, double cy1, double r1, double sa1, double sw1,
    double cx2, double cy2, double r2
) {
    std::vector<IntersectPoint> result;
    std::vector<IntersectPoint> fullIntersects = intersectRingRing(cx1, cy1, r1, cx2, cy2, r2);
    for (const auto& p : fullIntersects) {
        if (isPointOnArc(p.x, p.y, cx1, cy1, r1, sa1, sw1)) {
            result.push_back(p);
        }
    }
    return result;
}

std::vector<IntersectPoint> Geometry::intersect(
    const IntersectionData& a, const IntersectionData& b
) {
    // LINE - LINE
    if (a.category == CAT_LINE && b.category == CAT_LINE)
        return intersectLineLine(a.line.x1, a.line.y1, a.line.x2, a.line.y2,
                                 b.line.x1, b.line.y1, b.line.x2, b.line.y2);

    // LINE - ARC
    if (a.category == CAT_LINE && b.category == CAT_ARC)
        return intersectLineArc(a.line.x1, a.line.y1, a.line.x2, a.line.y2,
                                b.arc.cx, b.arc.cy, b.arc.radius, b.arc.startAngle, b.arc.sweepAngle);
    if (a.category == CAT_ARC && b.category == CAT_LINE)
        return intersectLineArc(b.line.x1, b.line.y1, b.line.x2, b.line.y2,
                                a.arc.cx, a.arc.cy, a.arc.radius, a.arc.startAngle, a.arc.sweepAngle);

    // ARC - ARC
    if (a.category == CAT_ARC && b.category == CAT_ARC)
        return intersectArcArc(a.arc.cx, a.arc.cy, a.arc.radius, a.arc.startAngle, a.arc.sweepAngle,
                               b.arc.cx, b.arc.cy, b.arc.radius, b.arc.startAngle, b.arc.sweepAngle);

    // LINE - RING
    if (a.category == CAT_LINE && b.category == CAT_RING)
        return intersectLineRing(a.line.x1, a.line.y1, a.line.x2, a.line.y2,
                                 b.ring.cx, b.ring.cy, b.ring.radius);
    if (a.category == CAT_RING && b.category == CAT_LINE)
        return intersectLineRing(b.line.x1, b.line.y1, b.line.x2, b.line.y2,
                                 a.ring.cx, a.ring.cy, a.ring.radius);

    // ARC - RING
    if (a.category == CAT_ARC && b.category == CAT_RING)
        return intersectArcRing(a.arc.cx, a.arc.cy, a.arc.radius, a.arc.startAngle, a.arc.sweepAngle,
                                b.ring.cx, b.ring.cy, b.ring.radius);
    if (a.category == CAT_RING && b.category == CAT_ARC)
        return intersectArcRing(b.arc.cx, b.arc.cy, b.arc.radius, b.arc.startAngle, b.arc.sweepAngle,
                                a.ring.cx, a.ring.cy, a.ring.radius);

    // RING - RING
    if (a.category == CAT_RING && b.category == CAT_RING)
        return intersectRingRing(a.ring.cx, a.ring.cy, a.ring.radius,
                                 b.ring.cx, b.ring.cy, b.ring.radius);

    return {};
}

// ─────────────────────────────────────────────────────────────────────────────
// Sahne sınır kutusu — "Ekrana Sığdır" için (bkz. Geometry::shapesBounds yorumu)
// ─────────────────────────────────────────────────────────────────────────────

namespace {

void expand(SceneBounds& b, double x, double y) {
    if (!b.valid) {
        b.minX = b.maxX = x;
        b.minY = b.maxY = y;
        b.valid = true;
        return;
    }
    if (x < b.minX) b.minX = x;
    if (x > b.maxX) b.maxX = x;
    if (y < b.minY) b.minY = y;
    if (y > b.maxY) b.maxY = y;
}

// Yayın sınır kutusu: iki uç NOKTA her zaman dahil; 0/90/180/270° yönleri ise
// yalnızca süpürme aralığına düşüyorlarsa. (Tam daire kutusu kullanılsaydı çeyrek
// bir yay, çemberinin tamamı kadar yer kaplıyormuş gibi sayılırdı.)
void expandArc(SceneBounds& b, double cx, double cy, double radius,
               double startAngle, double sweepAngle) {
    expand(b, cx + radius * std::cos(startAngle), cy + radius * std::sin(startAngle));
    double endAngle = startAngle + sweepAngle;
    expand(b, cx + radius * std::cos(endAngle), cy + radius * std::sin(endAngle));

    double sweepDeg = sweepAngle * 180.0 / M_PI;
    double startDeg = startAngle * 180.0 / M_PI;
    for (int k = 0; k < 4; ++k) {
        double targetDeg = 90.0 * k;
        // isPointOnArc ile AYNI ölçüm: süpürme yönünde başlangıçtan uzaklık.
        double rel = (sweepDeg >= 0) ? wrap360(targetDeg - startDeg)
                                    : wrap360(startDeg - targetDeg);
        if (rel <= std::abs(sweepDeg)) {
            double a = targetDeg * M_PI / 180.0;
            expand(b, cx + radius * std::cos(a), cy + radius * std::sin(a));
        }
    }
}

} // namespace

SceneBounds Geometry::shapesBounds(const std::vector<Shape*>& shapes) {
    SceneBounds b;
    for (Shape* s : shapes) {
        if (!s || !s->isVisible()) continue;
        IntersectionData d = s->getIntersectionData();
        switch (d.category) {
            case CAT_POINT:
                expand(b, d.point.x, d.point.y);
                break;
            case CAT_LINE:
                expand(b, d.line.x1, d.line.y1);
                expand(b, d.line.x2, d.line.y2);
                break;
            case CAT_ARC:
                expandArc(b, d.arc.cx, d.arc.cy, d.arc.radius,
                          d.arc.startAngle, d.arc.sweepAngle);
                break;
            case CAT_RING:
                expand(b, d.ring.cx - d.ring.radius, d.ring.cy - d.ring.radius);
                expand(b, d.ring.cx + d.ring.radius, d.ring.cy + d.ring.radius);
                break;
            case CAT_ELLIPSE:
                expand(b, d.ellipse.cx - d.ellipse.rx, d.ellipse.cy - d.ellipse.ry);
                expand(b, d.ellipse.cx + d.ellipse.rx, d.ellipse.cy + d.ellipse.ry);
                break;
        }
    }
    return b;
}
