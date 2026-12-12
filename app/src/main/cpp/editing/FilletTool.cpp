#include "FilletTool.h"
#include "TrimTool.h"
#include "ExtendTool.h"
#include "CornerArtifacts.h"
#include "../ShapeBox.h"
#include "../utils/Geometry.h"
#include "../constraints/types/GeometricConstraints.h"
#include <cmath>
#include <algorithm>
#include <utility>
#include <vector>
#include "../utils/Lang.h"

// ─────────────────────────────────────────────────────────────────────────────
// DAİRE/YAY İÇEREN YUVARLATMA (2026-09-02, kullanıcı isteği)
//
// *"eğik bir yüzey ile başka bir eğik yüzey arasına ya da eğik bir yüzey ile bir
// çizgi arasına fillet yapmamız gereken durumlar olabilir ... iki daire arasında ve
// daire çizgi arasında fillet yapmamız mümkün müdür?"*
//
// ÇİZGİ-ÇİZGİ yolu DEĞİŞMEDEN duruyor (yukarısı): açıortay hesabı o durumda hem daha
// doğrudan hem de "hangi köşe" sorusunu kesin yanıtlıyor, üstelik on kadar testi var.
// Aşağıdaki genel yol yalnızca EN AZ BİR daire/yay varken çalışır.
//
// YÖNTEM — "merkez yer eğrisi" (offset locus):
//   Yarıçapı r olan yuvarlatma yayının MERKEZİ, her iki şekle de r uzaklıktadır.
//   Bir ÇİZGİYE r uzaklıktaki noktalar: iki paralel doğru (±normal).
//   Bir ÇEMBERE r uzaklıktaki noktalar: iki eşmerkezli çember (R+r ve |R−r|).
// Fillet merkezi bu iki yer eğrisinin KESİŞİMİDİR — en fazla 2×2×2 = 8 aday.
// Doğru adayı kullanıcının İKİ DOKUNUŞU seçer: teğet noktaları dokunulan yerlere
// en yakın olan aday kazanır (çizgi-çizgi yolundaki "dokunulan taraf kalır"
// kuralının genel hali).
// ─────────────────────────────────────────────────────────────────────────────
namespace {

constexpr double kFilletEps = 1e-6;

struct FilletTarget {
    Shape* shape  = nullptr;
    Line*  line   = nullptr;
    Arc*   arc    = nullptr;
    Ring*  ring   = nullptr;
    bool   circle = false;   // Arc ya da Ring (yani "çemberimsi")
    bool   cyclic = false;   // KAPALI: Ring ya da tam-daire Arc (kırpılacak ucu yok)
    double cx = 0, cy = 0, R = 0;          // circle ise
    double px = 0, py = 0, dx = 0, dy = 0; // line ise: bir nokta + BİRİM yön
    double tx = 0, ty = 0;                 // kullanıcının dokunduğu nokta
};

bool describe(Shape* s, double touchX, double touchY, FilletTarget& out) {
    out.shape = s;
    out.tx = touchX; out.ty = touchY;
    if (auto* l = dynamic_cast<Line*>(s)) {
        const double vx = l->x2 - l->x1, vy = l->y2 - l->y1;
        const double len = std::sqrt(vx * vx + vy * vy);
        if (len < kFilletEps) return false;
        out.line = l;
        out.px = l->x1; out.py = l->y1;
        out.dx = vx / len; out.dy = vy / len;
        return true;
    }
    double ccx, ccy, rr;
    if (!GeometricConstraints::getCircleData(s, ccx, ccy, rr)) return false;
    if (rr < kFilletEps) return false;
    out.circle = true;
    out.cx = ccx; out.cy = ccy; out.R = rr;
    out.arc  = dynamic_cast<Arc*>(s);
    out.ring = dynamic_cast<Ring*>(s);
    out.cyclic = (out.ring != nullptr) || (out.arc && out.arc->body->is_fullCircle());
    return true;
}

// Şeklin TAŞIYICI eğrisi (sonsuz doğru / tam çember) üzerinde (px,py)'ye en yakın nokta.
void closestOnCarrier(const FilletTarget& f, double px, double py, double& ox, double& oy) {
    if (f.circle) {
        double vx = px - f.cx, vy = py - f.cy;
        double len = std::sqrt(vx * vx + vy * vy);
        if (len < kFilletEps) { vx = 1.0; vy = 0.0; len = 1.0; }
        ox = f.cx + f.R * vx / len;
        oy = f.cy + f.R * vy / len;
    } else {
        const double t = (px - f.px) * f.dx + (py - f.py) * f.dy;
        ox = f.px + f.dx * t;
        oy = f.py + f.dy * t;
    }
}

struct Locus {           // fillet MERKEZİNİN üzerinde bulunabileceği eğri
    bool   isLine;
    double ax, ay, ux, uy;   // doğru: nokta + birim yön
    double cx, cy, r;        // çember
};

void generateLoci(const FilletTarget& f, double r, std::vector<Locus>& out) {
    if (f.circle) {
        out.push_back({false, 0, 0, 0, 0, f.cx, f.cy, f.R + r});
        const double inner = std::fabs(f.R - r);
        if (inner > kFilletEps) out.push_back({false, 0, 0, 0, 0, f.cx, f.cy, inner});
    } else {
        const double nx = -f.dy, ny = f.dx;
        out.push_back({true, f.px + nx * r, f.py + ny * r, f.dx, f.dy, 0, 0, 0});
        out.push_back({true, f.px - nx * r, f.py - ny * r, f.dx, f.dy, 0, 0, 0});
    }
}

void intersectLoci(const Locus& a, const Locus& b, std::vector<std::pair<double,double>>& out) {
    if (a.isLine && b.isLine) {
        const double den = a.ux * b.uy - a.uy * b.ux;
        if (std::fabs(den) < 1e-12) return;                 // paralel
        const double t = ((b.ax - a.ax) * b.uy - (b.ay - a.ay) * b.ux) / den;
        out.push_back({a.ax + a.ux * t, a.ay + a.uy * t});
        return;
    }
    if (a.isLine != b.isLine) {                              // doğru × çember
        const Locus& L = a.isLine ? a : b;
        const Locus& C = a.isLine ? b : a;
        const double fx = L.ax - C.cx, fy = L.ay - C.cy;
        const double bq = 2.0 * (fx * L.ux + fy * L.uy);     // |u| = 1 → a katsayısı 1
        const double cq = fx * fx + fy * fy - C.r * C.r;
        const double disc = bq * bq - 4.0 * cq;
        if (disc < 0.0) return;
        const double sq = std::sqrt(disc);
        for (double t : { (-bq - sq) * 0.5, (-bq + sq) * 0.5 })
            out.push_back({L.ax + L.ux * t, L.ay + L.uy * t});
        return;
    }
    // çember × çember
    const double dx = b.cx - a.cx, dy = b.cy - a.cy;
    const double d  = std::sqrt(dx * dx + dy * dy);
    if (d < kFilletEps) return;                              // eşmerkezli
    if (d > a.r + b.r + kFilletEps || d < std::fabs(a.r - b.r) - kFilletEps) return;
    const double t = (a.r * a.r - b.r * b.r + d * d) / (2.0 * d);
    const double h2 = a.r * a.r - t * t;
    const double h = h2 > 0.0 ? std::sqrt(h2) : 0.0;
    const double mx = a.cx + dx * t / d, my = a.cy + dy * t / d;
    out.push_back({mx + h * (-dy) / d, my + h * dx / d});
    if (h > kFilletEps) out.push_back({mx - h * (-dy) / d, my - h * dx / d});
}

double wrap2Pi(double a) { return TrimTool::trimWrap2Pi(a); }

// Teğet noktası, KALACAK parçanın üzerinde mi ve parça boş kalmıyor mu?
bool keptSideIsUsable(const FilletTarget& f, double tX, double tY) {
    if (!f.circle) {
        double ux = f.tx - tX, uy = f.ty - tY;
        const double len = std::sqrt(ux * ux + uy * uy);
        if (len < kFilletEps) return false;                  // dokunuş teğet noktasının üstünde
        ux /= len; uy /= len;
        const double s1 = (f.line->x1 - tX) * ux + (f.line->y1 - tY) * uy;
        const double s2 = (f.line->x2 - tX) * ux + (f.line->y2 - tY) * uy;
        return std::max(s1, s2) > kFilletEps;                // kalan tarafta çizgi VAR
    }
    if (f.cyclic) return true;                               // kapalı eğride her yön kullanılabilir
    // Açık yay: teğet noktası yayın AÇISAL aralığında olmalı (uzatma YOK).
    const double start = f.arc->getStartAngle(), sweep = f.arc->getSweepAngle();
    const double pT = wrap2Pi(std::atan2(tY - f.cy, tX - f.cx) - start);
    return pT > kFilletEps && pT < sweep - kFilletEps;
}

} // namespace

namespace {

// KAPALI bir eğriyi (Ring ya da tam-daire Arc) açık bir Arc'a dönüştürür.
//
// Kullanıcı 2026-09-02'de bu davranışı SEÇTİ ("daire yaya dönüşsün, FreeCAD gibi").
// Kırpma TrimTool'daki genel makineye BENZER ama çok daha basit: merkez ve yarıçap
// DEĞİŞMEDİĞİ için dairenin ÜZERİNDEKİ HİÇBİR kısıtlama geçersizleşmez — Ring'in tek
// grip'i zaten merkezidir. Dolayısıyla taşıma = işaretçiyi yenilemek + grip tipini
// CENTER_POINT_RING → CENTER_POINT_ARC çevirmek. (TrimTool'un "hangi parça neyi
// korur" ayrımına burada İHTİYAÇ YOK; orası bir eğriyi İKİYE bölüyor.)
Arc* cyclicToArc(ShapeBox* box, Shape* old, double sx, double sy, double ex, double ey) {
    double ocx, ocy, orad;
    if (!GeometricConstraints::getCircleData(old, ocx, ocy, orad)) return nullptr;
    float othick = 1.0f, orr = 1.0f, ogg = 1.0f, obb = 1.0f;
    if (auto* rg = dynamic_cast<Ring*>(old)) {
        othick = rg->thickness; orr = rg->r; ogg = rg->g; obb = rg->b;
    } else if (auto* ac = dynamic_cast<Arc*>(old)) {
        othick = ac->getThickness(); orr = ac->getR(); ogg = ac->getG(); obb = ac->getB();
    }
    Arc* fresh = box->create_arc(ocx, ocy, sx, sy, ex, ey,
                                 othick, orr, ogg, obb);
    if (!fresh) return nullptr;

    auto remap = [&](ShapeType t) {
        return (t == CENTER_POINT_RING) ? CENTER_POINT_ARC : t;
    };
    for (auto& gc : box->geometricConstraints) {
        if (gc.shape == old)     { gc.shape = fresh;     gc.gripA = remap(gc.gripA); }
        if (gc.shapeB == old)    { gc.shapeB = fresh;    gc.gripB = remap(gc.gripB); }
        if (gc.axisShape == old)  gc.axisShape = fresh;
    }
    for (auto& g : box->coincidentGroups)
        for (auto& m : g.members)
            if (m.first == old) { m.first = fresh; m.second = remap(m.second); }

    box->removeIntersectionsOf(old);
    box->shapes.erase(std::remove(box->shapes.begin(), box->shapes.end(), old), box->shapes.end());
    delete old;
    box->size--;
    box->points.clear();
    box->bodies.clear();
    for (auto* s : box->shapes) s->getSubShapes(box->points, box->bodies);
    return fresh;
}

// Şekli teğet noktasına kadar kırpar (gerekirse uzatır) ve yuvarlatma yayının o uçta
// hangi kısıtlamayla bağlanacağını söyler:
//   outGrip != NONE  → şeklin bir UCU teğet noktasına geldi, ÇAKIŞIKLIK kurulacak
//   outGrip == NONE  → şekil kırpılmadı (köşesiz kapalı eğri), NOKTA-ŞEKİL-ÜZERİNDE
// `outShape` kırpma sırasında şekil DEĞİŞTİYSE (Ring → Arc) yeni işaretçiyi verir.
// `partnerData`: partner'ın DEĞİŞTİRİLMEDEN ÖNCEKİ geometrisi. İki tam daire birbirine
// yuvarlatılırken birincisini kırpmak ikincisinin köşe aramasını bozardı; bu yüzden iki
// geometri de en başta yakalanıp buraya taşınıyor.
// Açık şeklin (çizgi / açık yay) teğet noktasına kırpılırken KALMAYAN ucu (trimToTangentPoint ile
// aynı kural). Kapalı eğride NONE.
ShapeType removedGripFor(const FilletTarget& f, double tX, double tY) {
    if (!f.circle) {
        double ux = f.tx - tX, uy = f.ty - tY;
        const double len = std::sqrt(ux * ux + uy * uy);
        if (len < kFilletEps) return NONE;
        ux /= len; uy /= len;
        const double s1 = (f.line->x1 - tX) * ux + (f.line->y1 - tY) * uy;
        const double s2 = (f.line->x2 - tX) * ux + (f.line->y2 - tY) * uy;
        return (s1 <= s2) ? START_POINT : END_POINT;
    }
    if (f.cyclic || !f.arc) return NONE;
    const double start = f.arc->getStartAngle();
    const double pT = wrap2Pi(std::atan2(tY - f.cy, tX - f.cx) - start);
    const double pTouch = wrap2Pi(std::atan2(f.ty - f.cy, f.tx - f.cx) - start);
    return (pTouch > pT) ? START_POINT : END_POINT;
}

bool trimToTangentPoint(ShapeBox* box, const FilletTarget& f, const IntersectionData& partnerData,
                        double tX, double tY, Shape*& outShape, ShapeType& outGrip) {
    outShape = f.shape;
    outGrip  = NONE;

    if (!f.circle) {                                  // ── ÇİZGİ
        double ux = f.tx - tX, uy = f.ty - tY;
        const double len = std::sqrt(ux * ux + uy * uy);
        if (len < kFilletEps) return false;
        ux /= len; uy /= len;
        const double s1 = (f.line->x1 - tX) * ux + (f.line->y1 - tY) * uy;
        const double s2 = (f.line->x2 - tX) * ux + (f.line->y2 - tY) * uy;
        outGrip = (s1 <= s2) ? START_POINT : END_POINT;      // KALMAYAN uç
        ExtendTool::releaseConstraintsForEndpointMove(box, f.line, outGrip);
        f.line->updateFromGrip(outGrip, tX, tY, 0.0, 0.0);
        f.line->setupGPU();
        return true;
    }

    const double aT     = std::atan2(tY - f.cy, tX - f.cx);
    const double aTouch = std::atan2(f.ty - f.cy, f.tx - f.cx);

    if (!f.cyclic) {                                  // ── AÇIK YAY
        const double start = f.arc->getStartAngle();
        const double pT = wrap2Pi(aT - start), pTouch = wrap2Pi(aTouch - start);
        outGrip = (pTouch > pT) ? START_POINT : END_POINT;   // KALMAYAN uç
        ExtendTool::releaseConstraintsForEndpointMove(box, f.arc, outGrip);
        f.arc->updateFromGrip(outGrip, tX, tY, 0.0, 0.0);
        f.arc->setupGPU();
        return true;
    }

    // ── KAPALI EĞRİ (tam daire): kırpmak için bir KÖŞE gerekir.
    // Köşe = partner ile kesişim. Teğet noktasından dokunuş yönüne gidildiğinde
    // dokunuştan SONRA gelen İLK kesişim, kalan yayın öteki ucudur.
    const bool ccw = wrap2Pi(aTouch - aT) < M_PI;     // T'den dokunuşa giden yön
    double bestParam = 0.0; bool found = false;
    for (const auto& p : Geometry::intersect(f.shape->getIntersectionData(), partnerData)) {
        const double ap = std::atan2(p.y - f.cy, p.x - f.cx);
        const double par = ccw ? wrap2Pi(ap - aT) : wrap2Pi(aT - ap);
        const double parTouch = ccw ? wrap2Pi(aTouch - aT) : wrap2Pi(aT - aTouch);
        if (par <= parTouch + 1e-4) continue;         // dokunuştan ÖNCE: kalan parçada değil
        if (!found || par < bestParam) { bestParam = par; found = true; }
    }
    if (!found) return true;   // köşe yok: daire BÜTÜN kalır, yay ona PointOnShape ile bağlanır

    const double aV = ccw ? (aT + bestParam) : (aT - bestParam);
    const double vX = f.cx + f.R * std::cos(aV), vY = f.cy + f.R * std::sin(aV);
    // create_arc her zaman CCW üretir: kalan parça T'den dokunuşa doğru gidiyorsa
    // başlangıç T, değilse başlangıç V'dir.
    Arc* fresh = ccw ? cyclicToArc(box, f.shape, tX, tY, vX, vY)
                     : cyclicToArc(box, f.shape, vX, vY, tX, tY);
    if (!fresh) return false;
    outShape = fresh;
    outGrip  = ccw ? START_POINT : END_POINT;         // teğet noktasındaki uç
    return true;
}

} // namespace

namespace {

bool filletGeneric(ShapeBox* box, const FilletTarget& A, const FilletTarget& B, double radius) {
    // ── 1. Aday merkezler: iki "merkez yer eğrisi"nin kesişimleri
    std::vector<Locus> lociA, lociB;
    generateLoci(A, radius, lociA);
    generateLoci(B, radius, lociB);

    struct Cand { double cx, cy, t1x, t1y, t2x, t2y, score; };
    std::vector<Cand> cands;
    for (const auto& p : lociA) {
        for (const auto& q : lociB) {
            std::vector<std::pair<double,double>> pts;
            intersectLoci(p, q, pts);
            for (const auto& c : pts) {
                Cand k{};
                k.cx = c.first; k.cy = c.second;
                closestOnCarrier(A, k.cx, k.cy, k.t1x, k.t1y);
                closestOnCarrier(B, k.cx, k.cy, k.t2x, k.t2y);
                // Yer eğrisi kurgusu gereği zaten r uzaklıkta olmalı — sayısal doğrulama.
                if (std::fabs(std::hypot(k.cx - k.t1x, k.cy - k.t1y) - radius) > 1e-3) continue;
                if (std::fabs(std::hypot(k.cx - k.t2x, k.cy - k.t2y) - radius) > 1e-3) continue;
                // İki teğet noktası çakışırsa yay dejenere olur (sıfır süpürme).
                if (std::hypot(k.t1x - k.t2x, k.t1y - k.t2y) < 1e-3) continue;
                if (!keptSideIsUsable(A, k.t1x, k.t1y)) continue;
                if (!keptSideIsUsable(B, k.t2x, k.t2y)) continue;
                k.score = (k.t1x - A.tx) * (k.t1x - A.tx) + (k.t1y - A.ty) * (k.t1y - A.ty)
                        + (k.t2x - B.tx) * (k.t2x - B.tx) + (k.t2y - B.ty) * (k.t2y - B.ty);
                cands.push_back(k);
            }
        }
    }
    if (cands.empty()) {
        box->reportConstraintConflict(
                TR("Bu yarıçapla iki şekle de teğet bir yay sığmıyor. Daha küçük bir yarıçap deneyin "
                "ya da şekillere köşeye yakın taraflarından dokunun.", "An arc tangent to both shapes does not fit with this radius. Try a smaller radius, or tap the shapes on the sides near the corner."));
        return false;
    }
    const Cand& best = *std::min_element(cands.begin(), cands.end(),
            [](const Cand& x, const Cand& y) { return x.score < y.score; });

    // ── 2. Bu KÖŞE zaten yuvarlatılmış/pahlanmışsa eskisini kaldır.
    //
    // DİKKAT — "aynı çifte ait" YETMEZ, "aynı KÖŞEDE" olmalı. `findFilletArc` yalnızca
    // "her ikisine de teğet bir yay" arar; iki ÇİZGİ bir kez kesiştiği için bu, çizgi-
    // çizgi yolunda köşeyi tek başına belirler. Ama iki daire/yay (ve bir çizgi ile bir
    // daire) İKİ noktada kesişebilir. Kullanıcı bunu bildirdi (2026-09-02): *"birbiri ile
    // kesişen iki dairenin kesiştiği iki noktaya da fillet yaptığımda sadece birisini
    // görebiliyorum"* — ikinci işlem birincisini SİLİYORDU (host'ta birebir üretildi:
    // ilk yay (30, 49.64), ikinciden sonra sahnede yalnızca (30, −49.64) kalıyordu).
    //
    // ÖLÇÜT: eski yay yenisiyle ÖRTÜŞECEK kadar yakınsa aynı köşededir
    // (merkezler arası ≤ yarıçapların toplamı). İki AYRI köşedeki yuvarlatmalar bundan
    // uzaktır — olmasalardı zaten fiziksel olarak iç içe geçerlerdi.
    auto atSameCorner = [&](double ox, double oy, double orad) {
        return std::hypot(ox - best.cx, oy - best.cy) <= orad + radius;
    };
    Arc*  staleArc  = CornerArtifacts::findFilletArc(box, A.shape, B.shape);
    Line* staleLine = CornerArtifacts::findChamferLine(box, A.shape, B.shape);
    if (staleArc && !atSameCorner(staleArc->getCenterX(), staleArc->getCenterY(),
                                  staleArc->getRadius())) staleArc = nullptr;
    if (staleLine && !atSameCorner(0.5 * (staleLine->x1 + staleLine->x2),
                                   0.5 * (staleLine->y1 + staleLine->y2),
                                   0.5 * std::hypot(staleLine->x2 - staleLine->x1,
                                                    staleLine->y2 - staleLine->y1)))
        staleLine = nullptr;
    for (Shape* stale : { (Shape*)staleArc, (Shape*)staleLine }) {
        if (!stale) continue;
        box->removeConstraintsFor(stale);
        box->removeIntersectionsOf(stale);
        box->shapes.erase(std::remove(box->shapes.begin(), box->shapes.end(), stale),
                          box->shapes.end());
        delete stale;
        box->size--;
    }

    // ── 3. Kırpma. İki geometri de MUTASYONDAN ÖNCE yakalanıyor (bkz. partnerData).
    // Köşede birleşen iki ucun kısıtları (eksen bağı, konum ölçüleri, komşu çakışıklıklar) sanal
    // köşeye taşınır — çizgi–çizgi yolundaki gibi. 28. teknik resim: sektörün alt kenarı X eksenine
    // köşe ucundan bağlıydı; iç yayla köşesi yuvarlatılınca bağ sessizce siliniyor, kenar eksenden
    // kalkabiliyordu (parçalar yeşil değildi, sonraki düzenlemede alt kenar y = 3.8).
    {
        const ShapeType rA = removedGripFor(A, best.t1x, best.t1y), rB = removedGripFor(B, best.t2x, best.t2y);
        double ax, ay, bx, by;
        if (rA != NONE && rB != NONE && box->getGripPosition(A.shape, rA, ax, ay) && box->getGripPosition(B.shape, rB, bx, by)) {
            auto sizeOf = [](const FilletTarget& f) { return f.circle ? 2.0 * f.R : std::hypot(f.line->x2 - f.line->x1, f.line->y2 - f.line->y1); };
            if (std::hypot(ax - bx, ay - by) <= 1e-4 * (sizeOf(A) + sizeOf(B)))
                CornerArtifacts::preserveVirtualCorner(box, A.shape, rA, B.shape, rB, ax, ay);
        }
    }

    const IntersectionData dataA = A.shape->getIntersectionData();
    const IntersectionData dataB = B.shape->getIntersectionData();
    Shape* shapeA = nullptr; ShapeType gripA = NONE;
    Shape* shapeB = nullptr; ShapeType gripB = NONE;
    if (!trimToTangentPoint(box, A, dataB, best.t1x, best.t1y, shapeA, gripA) ||
        !trimToTangentPoint(box, B, dataA, best.t2x, best.t2y, shapeB, gripB)) {
        box->reportConstraintConflict(TR("Yuvarlatma uygulanamadı: şekiller teğet noktasına kadar "
                                      "kırpılamıyor.", "Fillet could not be applied: the shapes cannot be trimmed to the tangent points."));
        return false;
    }

    // ── 4. Yay + kısıtlamalar (çizgi-çizgi yoluyla BİREBİR aynı sözleşme)
    const double a1 = std::atan2(best.t1y - best.cy, best.t1x - best.cx);
    const double a2 = std::atan2(best.t2y - best.cy, best.t2x - best.cx);
    const bool startIsT1 = (wrap2Pi(a2 - a1) <= M_PI);
    float thick = 1.0f, cr = 1.0f, cg = 1.0f, cb = 1.0f;
    if (auto* lref = dynamic_cast<Line*>(shapeA)) { thick = lref->thickness; cr = lref->r; cg = lref->g; cb = lref->b; }
    else if (auto* aref = dynamic_cast<Arc*>(shapeA)) { thick = aref->getThickness(); cr = aref->getR(); cg = aref->getG(); cb = aref->getB(); }
    else if (auto* rref = dynamic_cast<Ring*>(shapeA)) { thick = rref->thickness; cr = rref->r; cg = rref->g; cb = rref->b; }

    Arc* arc = startIsT1
        ? box->create_arc(best.cx, best.cy, best.t1x, best.t1y,
                          best.t2x, best.t2y, thick, cr, cg, cb)
        : box->create_arc(best.cx, best.cy, best.t2x, best.t2y,
                          best.t1x, best.t1y, thick, cr, cg, cb);
    if (!arc) return false;

    box->points.clear();
    box->bodies.clear();
    for (auto* s : box->shapes) s->getSubShapes(box->points, box->bodies);

    const ShapeType endForA = startIsT1 ? START_POINT : END_POINT;
    const ShapeType endForB = startIsT1 ? END_POINT   : START_POINT;
    // Kırpılabilen şekilde UÇ ÇAKIŞIKLIĞI; kırpılamayan (köşesiz tam daire) şekilde
    // yayın ucu eğrinin ÜZERİNDE durur — anlamı budur, çakışacak bir uç yoktur.
    if (gripA != NONE) box->linkCoincident(arc, endForA, shapeA, gripA);
    else               box->addPointOnShape(arc, endForA, shapeA, /*solveNow=*/false);
    if (gripB != NONE) box->linkCoincident(arc, endForB, shapeB, gripB);
    else               box->addPointOnShape(arc, endForB, shapeB, /*solveNow=*/false);

    box->addTangent(arc, shapeA, /*solveNow=*/false);
    box->addTangent(arc, shapeB, /*solveNow=*/false);
    // Yarıçap bir ÖLÇÜDÜR — bkz. çizgi-çizgi yolundaki uzun gerekçe.
    if (!box->addRadius(arc, radius)) box->pendingConstraintWarning.clear();

    box->recalcIntersectionsOf(shapeA);
    box->recalcIntersectionsOf(shapeB);
    box->pushState();
    return true;
}

} // namespace

bool FilletTool::filletAt(ShapeBox* box, Shape* shapeA, double touchAX, double touchAY,
                          Shape* shapeB, double touchBX, double touchBY, double radius) {
    if (!box || !shapeA || !shapeB || shapeA == shapeB) return false;
    if (radius <= TrimTool::kTrimEps) return false;
    auto* la = dynamic_cast<Line*>(shapeA);
    auto* lb = dynamic_cast<Line*>(shapeB);
    if (!la || !lb) {
        // EN AZ BİR daire/yay var → genel yol. Çizgi-çizgi aşağıda, DEĞİŞMEDEN kalıyor.
        FilletTarget ta, tb;
        if (!describe(shapeA, touchAX, touchAY, ta) || !describe(shapeB, touchBX, touchBY, tb)) {
            box->reportConstraintConflict(TR("Yuvarlatma yalnızca çizgi, yay ve daireler arasında "
                                          "yapılabilir.", "Fillet works only between lines, arcs and circles."));
            return false;
        }
        return filletGeneric(box, ta, tb, radius);
    }

    const double d1x = la->x2 - la->x1, d1y = la->y2 - la->y1;
    const double d2x = lb->x2 - lb->x1, d2y = lb->y2 - lb->y1;
    const double L1 = std::sqrt(d1x*d1x + d1y*d1y), L2 = std::sqrt(d2x*d2x + d2y*d2y);
    if (L1 < 1e-6 || L2 < 1e-6) return false;

    const double denom = d1x * d2y - d1y * d2x;
    if (std::fabs(denom) < 1e-9) {
        box->reportConstraintConflict(TR("Bu iki çizgi paralel; aralarına yuvarlatma yayı sığmaz.", "These two lines are parallel; a fillet arc does not fit between them."));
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
        box->reportConstraintConflict(TR("Çizgiler aynı doğrultuda; yuvarlatılacak bir köşe yok.", "The lines are collinear; there is no corner to fillet."));
        return false;
    }
    const double half = theta * 0.5;
    const double tDist = radius / std::tan(half);
    const double dCent = radius / std::sin(half);

    auto maxReach = [&](Line* l, double ux, double uy) {
        const double p1 = (l->x1 - vx) * ux + (l->y1 - vy) * uy;
        const double p2 = (l->x2 - vx) * ux + (l->y2 - vy) * uy;
        return std::max(p1, p2);
    };
    if (tDist > maxReach(la, u1x, u1y) || tDist > maxReach(lb, u2x, u2y)) {
        box->reportConstraintConflict(TR("Yarıçap bu köşe için çok büyük; çizgiler o kadar uzun değil.", "The radius is too large for this corner; the lines are not that long."));
        return false;
    }

    // Açıortay üzerindeki merkez ve teğet noktaları
    double bx = u1x + u2x, by = u1y + u2y;
    const double bl = std::sqrt(bx*bx + by*by);
    if (bl < 1e-9) return false;
    bx /= bl; by /= bl;
    const double cx = vx + bx * dCent, cy = vy + by * dCent;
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
        box->reportConstraintConflict(TR("Yuvarlatma uygulanamadı: bu iki çizgi birbirine değmiyor ve taşınacak uç başka bir "
                                      "şekle bağlı; komşu şekiller de sürüklenirdi. Birbirine değen iki çizgi seçin ya "
                                      "da önce o uçtaki bağlantıyı kaldırın.", "Fillet could not be applied: these two lines do not touch and the end to be moved is attached to another shape; neighbouring shapes would be dragged too. Select two lines that touch, or remove the connection at that end first."));
        return false;
    }

    // Bu köşe ZATEN yuvarlatılmışsa eski yayı kaldır. Köşe ZATEN pahlanmışsa
    // (kullanıcı fikrini değiştirip Fillet yerine Chamfer'ı geri Fillet'e çevirdiyse)
    // eski pah çizgisi de kaldırılır — yoksa la/lb'nin ucu yeni teğet noktasına
    // taşınınca pah çizgisiyle çakışıklığı kopar, pah çizgisi sahnede YETİM kalırdı.
    Arc* oldFillet = CornerArtifacts::findFilletArc(box, la, lb);
    if (oldFillet) {
        box->removeConstraintsFor(oldFillet);
        box->removeIntersectionsOf(oldFillet);
        box->shapes.erase(std::remove(box->shapes.begin(), box->shapes.end(), oldFillet), box->shapes.end());
        delete oldFillet;
        box->size--;
    }
    Line* oldChamfer = CornerArtifacts::findChamferLine(box, la, lb);
    if (oldChamfer) {
        box->removeConstraintsFor(oldChamfer);
        box->removeIntersectionsOf(oldChamfer);
        box->shapes.erase(std::remove(box->shapes.begin(), box->shapes.end(), oldChamfer), box->shapes.end());
        delete oldChamfer;
        box->size--;
    }

    const double a1 = std::atan2(t1y - cy, t1x - cx);
    const double a2 = std::atan2(t2y - cy, t2x - cx);
    const bool startIsT1 = (TrimTool::trimWrap2Pi((a2 - a1)) <= M_PI);

    // Köşeye bağlı ölçü/çakışıklıkları sanal köşeye TAŞI — aşağıdaki serbest bırakma
    // artık yalnızca köşede OLMAYAN uçlara dokunur (bkz. CornerArtifacts::preserveVirtualCorner).
    CornerArtifacts::preserveVirtualCorner(box, la, gripA, lb, gripB, vx, vy);
    ExtendTool::releaseConstraintsForEndpointMove(box, la, gripA);
    ExtendTool::releaseConstraintsForEndpointMove(box, lb, gripB);
    la->updateFromGrip(gripA, t1x, t1y, 0.0, 0.0); la->setupGPU();
    lb->updateFromGrip(gripB, t2x, t2y, 0.0, 0.0); lb->setupGPU();

    Arc* arc = startIsT1
        ? box->create_arc(cx, cy, t1x, t1y, t2x, t2y,
                          la->thickness, la->r, la->g, la->b)
        : box->create_arc(cx, cy, t2x, t2y, t1x, t1y,
                          la->thickness, la->r, la->g, la->b);
    if (!arc) return false;

    box->points.clear();
    box->bodies.clear();
    for (auto* s : box->shapes) s->getSubShapes(box->points, box->bodies);

    box->linkCoincident(arc, startIsT1 ? START_POINT : END_POINT, la, gripA);
    box->linkCoincident(arc, startIsT1 ? END_POINT : START_POINT, lb, gripB);
    box->addTangent(arc, la, /*solveNow=*/false);
    box->addTangent(arc, lb, /*solveNow=*/false);
    // Kullanıcının dialoga girdiği yarıçap bir ÖLÇÜDÜR — yaya BAĞLANIR (gerçek CAD
    // davranışı). Bağlanmazsa yay yarıçapı SERBEST bir DOF olarak kalır: iki teğetlik
    // yalnızca yayın SONSUZ doğrulara değdiğini söyler, ne kadar büyük olduğunu değil.
    // ÖLÇÜLDÜ (2026-09-01, yamuğun iki tepe köşesi 15 yarıçapla yuvarlatılıp üst çizgi
    // 20 kare sürüklendi): ölçü YOKKEN yaylar 15 → 68.97 ve 15 → 33.50 oluyor, profil
    // çarpılıyor; ölçü VARKEN ikisi de tam 15.000 kalıyor. Bu, çizgilerdeki gauge
    // serbestliğinin (bkz. kLineShrinkKeepWeight) yay karşılığıdır.
    // Ölçü reddedilirse (köşe zaten aşırı kısıtlıysa) yuvarlatma yine de GEÇERLİDİR —
    // yalnızca uyarıyı yutuyoruz, yoksa başarılı işlem başarısız gibi görünürdü.
    if (!box->addRadius(arc, radius)) box->pendingConstraintWarning.clear();

    box->recalcIntersectionsOf(la);
    box->recalcIntersectionsOf(lb);
    box->pushState();
    return true;
}
