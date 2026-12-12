#include "ExtendTool.h"
#include "TrimTool.h"
#include "../ShapeBox.h"
#include "../utils/Geometry.h"
#include "../constraints/solver/ConstraintSolver.h"
#include <cmath>
#include <algorithm>
#include "../utils/Lang.h"

double ExtendTool::sceneReach(const std::vector<Shape*>& shapes) {
    double minX = 0, minY = 0, maxX = 0, maxY = 0;
    bool any = false;
    auto acc = [&](double x, double y) {
        if (!any) { minX = maxX = x; minY = maxY = y; any = true; return; }
        minX = std::min(minX, x); maxX = std::max(maxX, x);
        minY = std::min(minY, y); maxY = std::max(maxY, y);
    };
    for (Shape* s : shapes) {
        if (auto* l = dynamic_cast<Line*>(s)) { acc(l->x1, l->y1); acc(l->x2, l->y2); }
        else if (auto* a = dynamic_cast<Arc*>(s)) {
            double r = a->getRadius();
            acc(a->getCenterX() - r, a->getCenterY() - r);
            acc(a->getCenterX() + r, a->getCenterY() + r);
        } else if (auto* g = dynamic_cast<Ring*>(s)) {
            acc(g->x - g->radius, g->y - g->radius);
            acc(g->x + g->radius, g->y + g->radius);
        } else if (auto* p = dynamic_cast<Point*>(s)) { acc(p->x, p->y); }
    }
    if (!any) return 0.0;
    double dx = maxX - minX, dy = maxY - minY;
    return std::sqrt(dx * dx + dy * dy) + 1.0;
}

void ExtendTool::releaseConstraintsForEndpointMove(ShapeBox* box, Shape* target, ShapeType movedGrip) {
    if (!box || !target) return;
    // 0. KÖŞE ORTAKLARI (2026-11-29, metamorfik tohum 34): taşınan uç bir köşede başka uçlarla çakışıksa köşe noktası onlarda
    // YAŞAMAYA DEVAM EDER. Ucun konum kısıtları (Mesafe / Sabit Nokta / Nokta Şekil Üzerinde / Simetri) aşağıda silinmek
    // yerine bir ortağa devredilir — Kırp ve Sil'deki kuralın aynısı. Eskiden silinirdi: köşeye konmuş Yatay Mesafe, ölçü
    // köşedeki hangi kenarın ucuna bağlıysa Yuvarlat o kenarı kısaltınca sessizce kayboluyordu (aynalı çizimde öbür kenara
    // bağlı olduğu için kalıyordu). Ortak yoksa (uç tek başına) eski kural: silinir.
    std::pair<Shape*, ShapeType> heir{nullptr, NONE};
    if (const int gi = box->findGroupFor(target, movedGrip); gi >= 0)
        for (const auto& m : box->coincidentGroups[gi].members)
            if (m.first != target) { heir = m; break; }
    if (heir.first) {
        for (auto& gc : box->geometricConstraints) {
            const bool posType = gc.type == GC_DISTANCE_H || gc.type == GC_DISTANCE_V || gc.type == GC_DISTANCE_DIRECT ||
                                 gc.type == GC_FIXED_POINT || gc.type == GC_POINT_ON_SHAPE || gc.type == GC_SYMMETRIC;
            if (!posType) continue;
            GeometricConstraint g = gc;
            bool moved = false;
            if (g.shape == target && g.gripA == movedGrip) { g.shape = heir.first; g.gripA = heir.second; moved = true; }
            if (g.type != GC_POINT_ON_SHAPE && g.shapeB == target && g.gripB == movedGrip) {
                g.shapeB = heir.first; g.gripB = heir.second; moved = true;
            }
            if (!moved) continue;
            if (g.shapeB && g.shape == g.shapeB && g.gripA == g.gripB) continue;   // kendine ölçü olurdu: eski kural (silinir)
            if (g.type == GC_POINT_ON_SHAPE && g.shape == g.shapeB) continue;     // ortak, üzerinde durduğu şeklin kendisi
            gc = g;
        }
    }
    // 1. Uzatılan ucun çakışıklığı
    for (auto& g : box->coincidentGroups) {
        g.members.erase(
            std::remove_if(g.members.begin(), g.members.end(),
                [&](const std::pair<Shape*, ShapeType>& m) {
                    return m.first == target && m.second == movedGrip;
                }),
            g.members.end());
    }
    box->coincidentGroups.erase(
        std::remove_if(box->coincidentGroups.begin(), box->coincidentGroups.end(),
            [](const CoincidentGroup& g) {
                return g.members.empty() || (g.members.size() == 1 && g.pin == CMC_GRIP);
            }),
        box->coincidentGroups.end());

    // 1.5 ÖTELEME MESAFESİ ÖBÜR UCA AKTARILIR (2026-11-27, metamorfik test). Öteleme, kopyanın BAŞLANGIÇ ucundan asıl
    // çizgiye nokta–doğru mesafesi koyar; kopya asıla Paralel olduğundan aynı mesafe öbür uçtan da geçerlidir. Taşınan uç
    // başlangıçsa mesafe bırakılıyor, bitişse kalıyordu: "başlangıç" çizim yönüne bağlı (ölçüldü: dikdörtgen + Öteleme +
    // Uzat — aynalı sahnede öteleme mesafesi kalıyor, asılda düşüyordu). Kural: mesafe yalnız PARALEL kısıtlı bir çizgiye
    // nokta–doğru ise öbür uca taşınır; değilse (anlamı o NOKTA) aşağıda bırakılır.
    if (auto* tl = dynamic_cast<Line*>(target)) {
        const ShapeType other = movedGrip == START_POINT ? END_POINT : movedGrip == END_POINT ? START_POINT : NONE;
        auto parallelTo = [&](Shape* o) {
            for (const auto& g : box->geometricConstraints)
                if (g.type == GC_PARALLEL && ((g.shape == tl && g.shapeB == o) || (g.shape == o && g.shapeB == tl))) return true;
            return false;
        };
        if (other != NONE) {
            for (auto& gc : box->geometricConstraints) {
                if (gc.type != GC_DISTANCE_DIRECT) continue;
                if (gc.shape == tl && gc.gripA == movedGrip && dynamic_cast<Line*>(gc.shapeB) && (gc.gripB == NONE || gc.gripB == BODY_LINE) && parallelTo(gc.shapeB))
                    gc.gripA = other;
                else if (gc.shapeB == tl && gc.gripB == movedGrip && dynamic_cast<Line*>(gc.shape) && (gc.gripA == NONE || gc.gripA == BODY_LINE) && parallelTo(gc.shape))
                    gc.gripB = other;
            }
        }
    }

    // 2. Uzatmanın geçersiz kıldığı boyutsal kısıtlamalar
    box->geometricConstraints.erase(
        std::remove_if(box->geometricConstraints.begin(), box->geometricConstraints.end(),
            [&](const GeometricConstraint& gc) {
                if (gc.type == GC_LENGTH && gc.shape == target) return true;
                // Eşit Uzunluk da çizginin BOYUNU bağlar (Uzunluk ile aynı sınıf). Bırakılmayınca Uzat sonrası artık 25 kalıyordu,
                // uyarısız: Döndür'ün yardımcı kolu (kollar birbirine Eşit Uzunluk) daireye uzatıldı (2026-11-26, rastgele
                // senaryo tohum 4; docs/history/h6 G). Yön değişmez → Açı / Paralel / Dik geçerli kalır.
                if (gc.type == GC_EQUAL_LENGTH && (gc.shape == target || gc.shapeB == target)) return true;
                if (gc.type == GC_ANGLE && gc.shape == target &&
                    gc.shapeB == nullptr && gc.axisRef == CMC_GRIP) return true;
                if (gc.type == GC_DISTANCE_H || gc.type == GC_DISTANCE_V ||
                    gc.type == GC_DISTANCE_DIRECT) {
                    if (gc.shape  == target && gc.gripA == movedGrip) return true;
                    if (gc.shapeB == target && gc.gripB == movedGrip) return true;
                }
                // TAŞINAN UCUN KENDİSİNE bağlı konum kısıtları. Bunlar "bu nokta
                // ŞURADA durur" der; araç ucu başka bir yere taşıdığı an hükümsüz
                // kalırlar. Bırakılmazlarsa sahne SESSİZCE çelişkili olur:
                // enforceConstraintsStrict artık HİÇ true dönmez ve bir sonraki
                // sürüklemede çözücü sahneyi eski konuma çekerken yuvarlatma yayı
                // r≈0'a ÇÖKER (ölçüldü: r 10.000 → 0.001, ray x1 73.7 → 0.2).
                // Yukarıdaki GC_LENGTH ile tam olarak aynı sınıf.
                if (gc.type == GC_POINT_ON_SHAPE && gc.shape == target && gc.gripA == movedGrip) return true;
                if (gc.type == GC_FIXED_POINT    && gc.shape == target && gc.gripA == movedGrip) return true;
                // Simetri de taşınan ucun KONUMUNU sabitler (eş noktası aynadaki yerdedir). Bu liste Simetri'den önce
                // yazılmıştı; bırakılmayınca Uzat sonrası artık 78 kalıyordu, uyarısız (2026-11-25, rastgele senaryo
                // üreteci; docs/history/h6).
                if (gc.type == GC_SYMMETRIC &&
                    ((gc.shape == target && gc.gripA == movedGrip) || (gc.shapeB == target && gc.gripB == movedGrip))) return true;
                return false;
            }),
        box->geometricConstraints.end());
}

// ── Uzat ucunun double hassasiyetle yeniden hesaplanması ───────────────────────
// Hedef eğri (sonsuz doğru ya da çember) ile sınırın (doğru / çember; yay için kendi
// çemberi) kesişimlerinden YAKLAŞIK uca en yakını alınır. Yaklaşık ucun çok uzağındaysa
// (beklenmeyen geometri) ya da sınır elipsse eski değer korunur.
namespace {
constexpr double kRefineMaxShift = 1e-2;

bool boundaryAsLine(const IntersectionData& b, double& qx, double& qy, double& vx, double& vy) {
    if (b.category != CAT_LINE) return false;
    qx = b.line.x1; qy = b.line.y1; vx = b.line.x2 - b.line.x1; vy = b.line.y2 - b.line.y1;
    return std::hypot(vx, vy) > 1e-12;
}
bool boundaryAsCircle(const IntersectionData& b, double& cx, double& cy, double& r) {
    if (b.category == CAT_RING) { cx = b.ring.cx; cy = b.ring.cy; r = b.ring.radius; return true; }
    if (b.category == CAT_ARC)  { cx = b.arc.cx;  cy = b.arc.cy;  r = b.arc.radius;  return true; }
    return false;
}
// Doğru (A + t·u, u birim) ile çember kesişimlerinden (x, y)'ye en yakını.
bool lineCircleNearest(double ax, double ay, double ux, double uy, double cx, double cy, double r,
                       double& x, double& y) {
    const double fx = ax - cx, fy = ay - cy;
    const double b = fx * ux + fy * uy, c = fx * fx + fy * fy - r * r;
    double disc = b * b - c;
    if (disc < 0) { if (disc < -1e-6 * r * r) return false; disc = 0; }
    const double sq = std::sqrt(disc);
    double bx = 0, by = 0, bestD = -1;
    for (double t : {-b - sq, -b + sq}) {
        const double px = ax + t * ux, py = ay + t * uy, d = std::hypot(px - x, py - y);
        if (bestD < 0 || d < bestD) { bestD = d; bx = px; by = py; }
    }
    x = bx; y = by;
    return true;
}
void acceptIfClose(double rx, double ry, double& nx, double& ny) {
    if (std::hypot(rx - nx, ry - ny) <= kRefineMaxShift) { nx = rx; ny = ry; }
}
}  // namespace

static void refineExtendPointOnLine(double x1, double y1, double lx, double ly, const IntersectionData& b, double& nx, double& ny) {
    const double len = std::hypot(lx, ly);
    if (len < 1e-12) return;
    const double ux = lx / len, uy = ly / len;
    double qx, qy, vx, vy, cx, cy, r;
    if (boundaryAsLine(b, qx, qy, vx, vy)) {
        const double den = ux * vy - uy * vx;
        if (std::fabs(den) < 1e-12 * std::hypot(vx, vy)) return;
        const double t = ((qx - x1) * vy - (qy - y1) * vx) / den;
        acceptIfClose(x1 + t * ux, y1 + t * uy, nx, ny);
    } else if (boundaryAsCircle(b, cx, cy, r)) {
        double x = nx, y = ny;
        if (lineCircleNearest(x1, y1, ux, uy, cx, cy, r, x, y)) acceptIfClose(x, y, nx, ny);
    }
}

static void refineExtendPointOnCircle(double acx, double acy, double arad, const IntersectionData& b, double& nx, double& ny) {
    double qx, qy, vx, vy, cx, cy, r;
    if (boundaryAsLine(b, qx, qy, vx, vy)) {
        const double len = std::hypot(vx, vy);
        double x = nx, y = ny;
        if (lineCircleNearest(qx, qy, vx / len, vy / len, acx, acy, arad, x, y)) acceptIfClose(x, y, nx, ny);
    } else if (boundaryAsCircle(b, cx, cy, r)) {
        const double dx = cx - acx, dy = cy - acy, d = std::hypot(dx, dy);
        if (d < 1e-12) return;
        const double a = (arad * arad - r * r + d * d) / (2 * d);
        double h2 = arad * arad - a * a;
        if (h2 < 0) { if (h2 < -1e-6 * arad * arad) return; h2 = 0; }
        const double h = std::sqrt(h2), mx = acx + a * dx / d, my = acy + a * dy / d;
        const double p1x = mx - h * dy / d, p1y = my + h * dx / d, p2x = mx + h * dy / d, p2y = my - h * dx / d;
        const bool first = std::hypot(p1x - nx, p1y - ny) <= std::hypot(p2x - nx, p2y - ny);
        acceptIfClose(first ? p1x : p2x, first ? p1y : p2y, nx, ny);
    }
}

bool ExtendTool::extendAt(ShapeBox* box, Shape* target, double worldX, double worldY) {
    if (!box || !target) return false;
    auto* line = dynamic_cast<Line*>(target);
    auto* arc  = dynamic_cast<Arc*>(target);
    if (!line && !arc) return false;
    if (arc && arc->body->is_fullCircle()) return false;

    // 1. Dokunuşa EN YAKIN uç uzatılacak olandır
    double sx, sy, ex, ey;
    if (!box->getGripPosition(target, START_POINT, sx, sy)) return false;
    if (!box->getGripPosition(target, END_POINT,   ex, ey)) return false;
    double dS = (worldX-sx)*(worldX-sx) + (worldY-sy)*(worldY-sy);
    double dE = (worldX-ex)*(worldX-ex) + (worldY-ey)*(worldY-ey);
    const bool extendStart = (dS <= dE);
    const ShapeType movedGrip = extendStart ? START_POINT : END_POINT;

    // 2. Şeklin UZANTISINI temsil eden geçici IntersectionData
    IntersectionData ext{};
    double lx = 0, ly = 0, llen = 0;              // Line: yön
    double acx = 0, acy = 0, arad = 0, astart = 0, asweep = 0; // Arc
    if (line) {
        lx = line->x2 - line->x1; ly = line->y2 - line->y1;
        llen = std::sqrt(lx * lx + ly * ly);
        if (llen < TrimTool::kTrimEps) return false;
        double reach = sceneReach(box->shapes);
        if (reach <= 0.0) return false;
        double ux = lx / llen, uy = ly / llen;
        ext.category = CAT_LINE;
        ext.line = { line->x1 - ux * reach, line->y1 - uy * reach,
                     line->x2 + ux * reach, line->y2 + uy * reach };
    } else {
        acx = arc->getCenterX(); acy = arc->getCenterY(); arad = arc->getRadius();
        astart = arc->body->getStartAngle(); asweep = arc->body->getSweepAngle();
        if (arad < TrimTool::kTrimEps) return false;
        ext.category = CAT_RING;
        ext.ring = { acx, acy, arad };
    }

    // 3. Sınır adaylarını parametre eksenine izdüşür ve EN YAKINI seç
    bool found = false;
    double best = 0.0;
    Shape* boundary = nullptr;
    IntersectionData boundaryData{};
    for (Shape* other : box->shapes) {
        if (other == target) continue;
        IntersectionData db = other->getIntersectionData();
        if (db.category == CAT_POINT) continue;
        for (const auto& p : Geometry::intersect(ext, db)) {
            if (line) {
                double t = ((p.x - line->x1) * lx + (p.y - line->y1) * ly) / (llen * llen);
                if (extendStart) {
                    if (t >= -TrimTool::kTrimEps) continue;
                    if (!found || t > best) { best = t; found = true; boundary = other; boundaryData = db; }
                } else {
                    if (t <= 1.0 + TrimTool::kTrimEps) continue;
                    if (!found || t < best) { best = t; found = true; boundary = other; boundaryData = db; }
                }
            } else {
                double rel = TrimTool::trimWrap2Pi(std::atan2(p.y - acy, p.x - acx) - astart);
                if (rel <= asweep + TrimTool::kTrimEps || rel >= TrimTool::kTrimTwoPi - TrimTool::kTrimEps) continue;
                if (extendStart) { if (!found || rel > best) { best = rel; found = true; boundary = other; boundaryData = db; } }
                else             { if (!found || rel < best) { best = rel; found = true; boundary = other; boundaryData = db; } }
            }
        }
    }
    if (!found) {
        box->reportConstraintConflict(TR("Uzatılacak bir sınır bulunamadı: bu yönde kesişen bir şekil yok.", "No boundary to extend to: no shape intersects in this direction."));
        return false;
    }

    // 4. Yeni uç konumu
    double nx, ny;
    if (line) { nx = line->x1 + lx * best; ny = line->y1 + ly * best; }
    else      { nx = acx + arad * std::cos(astart + best);
                ny = acy + arad * std::sin(astart + best); }
    // Kesişim, sahne boyu (reach) kadar uzatılmış bir çizgi üzerinde FLOAT ile bulunuyor;
    // uzak uçlardaki yuvarlama yeni uca birkaç double adımı kadar sızıyordu (39. teknik
    // resim: 80 genişlikteki kenara uzatılan uç 79.9999847'de, 1.5e-5 içeride kaldı).
    // Aynı kesişim, bulunan sınırın kendi geometrisiyle DOUBLE olarak yeniden hesaplanır.
    if (line) refineExtendPointOnLine(line->x1, line->y1, lx, ly, boundaryData, nx, ny);
    else      refineExtendPointOnCircle(acx, acy, arad, boundaryData, nx, ny);

    // İşlem öncesi tutarlılık (aşağıdaki kapı için): önceden tutarsız alt-graf (eski dosya) kapıdan muaftır.
    const bool preOk = ConstraintSolver::isSubgraphConsistent(box, target) &&
                       ConstraintSolver::isSubgraphConsistent(box, boundary);
    // Uzatılan ucun ESKİ çakışık ortakları: aşağıda bırakılıyorlar, uç onlardan uzaklaşıyor — yeniden ortak sayılmazlar.
    std::vector<std::pair<Shape*, ShapeType>> formerPartners;
    if (const int gi = box->findGroupFor(target, movedGrip); gi >= 0)
        for (const auto& m : box->coincidentGroups[gi].members)
            if (!(m.first == target && m.second == movedGrip)) formerPartners.push_back(m);

    // 5. Kısıtlamaları serbest bırak, sonra ucu yerinde taşı
    releaseConstraintsForEndpointMove(box, target, movedGrip);
    target->updateFromGrip(movedGrip, nx, ny, 0.0, 0.0);

    // 6. Yeni uç başka bir şeklin UCUNA denk geldiyse çakışık yap. Yalnız EN YAKIN tek noktaya (bkz. collectJoinCluster) ve
    // uç o noktanın TAM konumuna oturtulur: kesişim sınırın ucundan kTrimJoinEps içinde ama tam üstünde olmayabilir.
    std::vector<std::pair<Shape*, ShapeType>> partners;
    double px = nx, py = ny;
    TrimTool::collectJoinCluster(box, target, nx, ny, TrimTool::kTrimJoinEps, formerPartners, partners, px, py);
    if (!partners.empty() && (px != nx || py != ny)) target->updateFromGrip(movedGrip, px, py, 0.0, 0.0);
    target->setupGPU();
    for (const auto& pr : partners) box->linkCoincident(target, movedGrip, pr.first, pr.second);
    if (partners.empty() && boundary)
        box->addPointOnShape(target, movedGrip, boundary, /*solveNow=*/false);

    // 7. TUTARLILIK KAPISI (2026-11-29, fuzz tohum 5): Uzat çözmeden bağlar; ortağa oturtma ya da bağlanan noktanın kendi
    // kısıtları sahneyi tutarsız bırakabilir (artık 0.07, uyarısız). O zaman alt-graf çözülür; çözülemezse REDDEDİLİR —
    // sahneyi işlem öncesine ShapeBox::extendAt geri yükler (Yuvarlat/Pah kapısıyla aynı yol).
    if (preOk && !ConstraintSolver::isSubgraphConsistent(box, target) &&
        !ConstraintSolver::solveConsistentOrReject(box, target, nullptr, false, NONE,
            TR("Uzatma uygulanamadı: yeni uç çevredeki kısıtlamalarla sağlanamıyor.", "Extend could not be applied: the new end cannot satisfy the surrounding constraints.")))
        return false;

    box->recalcIntersectionsOf(target);
    box->pushState();
    return true;
}
