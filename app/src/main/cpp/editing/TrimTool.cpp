#include "TrimTool.h"
#include "../ShapeBox.h"
#include "../utils/Geometry.h"
#include "../constraints/types/CoincidentConstraint.h"
#include "../constraints/solver/ConstraintSolver.h"
#include <cmath>
#include <algorithm>
#include "../utils/Lang.h"

double TrimTool::trimWrap2Pi(double a) {
    a = std::fmod(a, kTrimTwoPi);
    if (a < 0.0) a += kTrimTwoPi;
    return a;
}

bool TrimTool::trimParamOf(Shape* s, bool cyclic, double px, double py, double& out) {
    if (auto* line = dynamic_cast<Line*>(s)) {
        double dx = line->x2 - line->x1, dy = line->y2 - line->y1;
        double len2 = dx * dx + dy * dy;
        if (len2 < 1e-9) return false;
        out = ((px - line->x1) * dx + (py - line->y1) * dy) / len2;
        return true;
    }
    if (auto* arc = dynamic_cast<Arc*>(s)) {
        double ang = std::atan2(py - arc->getCenterY(), px - arc->getCenterX());
        out = cyclic ? trimWrap2Pi(ang) : trimWrap2Pi(ang - arc->body->getStartAngle());
        return true;
    }
    if (auto* ring = dynamic_cast<Ring*>(s)) {
        out = trimWrap2Pi(std::atan2(py - ring->y, px - ring->x));
        return true;
    }
    return false;
}

void TrimTool::collectEndpointGripsAt(const std::vector<Shape*>& shapes, Shape* exclude,
                                     double x, double y, double tol,
                                     std::vector<std::pair<Shape*, ShapeType>>& out) {
    const double tolSq = tol * tol;
    auto isNear = [&](double gx, double gy) {
        double dx = gx - x, dy = gy - y;
        return dx * dx + dy * dy <= tolSq;
    };
    for (Shape* s : shapes) {
        if (s == exclude) continue;
        if (auto* l = dynamic_cast<Line*>(s)) {
            if (isNear(l->x1, l->y1)) out.push_back({s, START_POINT});
            if (isNear(l->x2, l->y2)) out.push_back({s, END_POINT});
        } else if (auto* a = dynamic_cast<Arc*>(s)) {
            if (a->body->is_fullCircle()) continue; // tam dairenin ucu yok
            if (isNear(a->body->getStartX(), a->body->getStartY())) out.push_back({s, START_POINT});
            if (isNear(a->body->getEndX(),   a->body->getEndY()))   out.push_back({s, END_POINT});
        }
    }
}

void TrimTool::collectJoinCluster(ShapeBox* box, Shape* exclude, double x, double y, double tol,
                                  const std::vector<std::pair<Shape*, ShapeType>>& skip,
                                  std::vector<std::pair<Shape*, ShapeType>>& out, double& outX, double& outY) {
    out.clear();
    std::vector<std::pair<Shape*, ShapeType>> cand;
    collectEndpointGripsAt(box->shapes, exclude, x, y, tol, cand);
    struct C { std::pair<Shape*, ShapeType> g; double px, py, d; };
    std::vector<C> cs;
    for (const auto& c : cand) {
        if (std::find(skip.begin(), skip.end(), c) != skip.end()) continue;
        double px, py;
        if (!box->getGripPosition(c.first, c.second, px, py)) continue;
        cs.push_back({c, px, py, std::hypot(px - x, py - y)});
    }
    if (cs.empty()) return;
    const C* best = &cs[0];
    for (const C& c : cs) if (c.d < best->d) best = &c;
    outX = best->px; outY = best->py;
    for (const C& c : cs)
        if (std::hypot(c.px - best->px, c.py - best->py) <= kJoinClusterEps) out.push_back(c.g);
}

// Bir nokta bu şeklin ÜZERİNDE mi (segment/yay SINIRLARI dahil)? Kırpma sonrası
// GC_POINT_ON_SHAPE'i hangi parçaya taşıyacağımızı seçmek için: nokta artık hangi
// parçanın üzerinde kalıyorsa kısıtlama ona ait olmalı; ötekine taşımak kısıtlamayı
// sessizce yanlış yere bağlardı.
bool TrimTool::pointLiesOnShape(Shape* s, double px, double py, double eps) {
    if (auto* l = dynamic_cast<Line*>(s)) {
        double dx = l->x2 - l->x1, dy = l->y2 - l->y1;
        double ll = std::sqrt(dx * dx + dy * dy);
        if (ll < 1e-6) return false;
        double t = ((px - l->x1) * dx + (py - l->y1) * dy) / (ll * ll);
        if (t < -eps / ll || t > 1.0 + eps / ll) return false;
        double qx = l->x1 + dx * t, qy = l->y1 + dy * t;
        return std::hypot(px - qx, py - qy) <= eps;
    }
    if (auto* a = dynamic_cast<Arc*>(s)) {
        double cx = a->getCenterX(), cy = a->getCenterY(), r = a->getRadius();
        if (std::fabs(std::hypot(px - cx, py - cy) - r) > eps) return false;
        if (a->body->is_fullCircle()) return true;
        double ang = std::atan2(py - cy, px - cx);
        double rel = TrimTool::trimWrap2Pi(ang - a->body->getStartAngle());
        // Pay İKİ uçta da (2026-11-29, metamorfik tohum 21): eskiden yalnız bitiş tarafında vardı — başlangıcın yuvarlamayla
        // hemen gerisindeki nokta (rel ≈ 2π − ε) "yayın dışında" sayılıyordu. Yuvarlat'ın teğet noktası yayın BAŞLANGICINA
        // düşünce Teğet ikonu gizleniyor ve dokunulamıyordu, bitişine düşünce görünüyordu (yay hangi yönde çizildiyse).
        return rel <= a->body->getSweepAngle() + eps || rel >= TrimTool::kTrimTwoPi - eps;
    }
    if (auto* rg = dynamic_cast<Ring*>(s))
        return std::fabs(std::hypot(px - rg->x, py - rg->y) - rg->radius) <= eps;
    return false;
}

// (qx,qy) ile (rx,ry), gc'nin Simetri ekseninde birbirinin ayna görüntüsü mü? (artık fonksiyonundaki tanım)
static bool mirroredAbout(const GeometricConstraint& gc, double qx, double qy, double rx, double ry) {
    double p0x = 0, p0y = 0, dx = 1, dy = 0;
    if (auto* axis = dynamic_cast<Line*>(gc.axisShape)) {
        p0x = axis->x1; p0y = axis->y1; dx = axis->x2 - axis->x1; dy = axis->y2 - axis->y1;
        const double len = std::sqrt(dx * dx + dy * dy);
        if (len < 1e-9) return false;
        dx /= len; dy /= len;
    } else if (gc.axisRef == CMC_AXIS_Y) { dx = 0; dy = 1; }
    else if (gc.axisRef != CMC_AXIS_X) return false;
    const double nx = -dy, ny = dx;
    const double mx = 0.5 * (qx + rx), my = 0.5 * (qy + ry);
    const double tol = 1e-4 * std::max(1.0, std::hypot(rx - qx, ry - qy));
    return std::fabs((mx - p0x) * nx + (my - p0y) * ny) <= tol      // orta nokta eksende
        && std::fabs((rx - qx) * dx + (ry - qy) * dy) <= tol;       // bağlantı eksene dik
}

// gc'nin kopyası olarak (a, ga) ↔ (b, gb) Simetrisi ekler (aynısı yoksa).
static void addSymmetryLike(ShapeBox* box, const GeometricConstraint& gc, Shape* a, ShapeType ga, Shape* b, ShapeType gb) {
    for (const auto& e : box->geometricConstraints)
        if (e.type == GC_SYMMETRIC && e.axisShape == gc.axisShape && e.axisRef == gc.axisRef &&
            ((e.shape == a && e.gripA == ga && e.shapeB == b && e.gripB == gb) ||
             (e.shape == b && e.gripA == gb && e.shapeB == a && e.gripB == ga))) return;
    GeometricConstraint g = gc;
    g.shape = a; g.gripA = ga; g.shapeB = b; g.gripB = gb;
    box->geometricConstraints.push_back(g);
}

// Kırpılan çizginin (eski uçları (ox1,oy1)-(ox2,oy2)) bir ucundaki Simetri'yi, iki çizginin ÖBÜR
// uçlarına taşır — yalnız o uçlar şu anda gerçekten ayna görüntüsüyse (bkz. çağıran yorum).
static void transferSymmetryToOppositeEnds(ShapeBox* box, const GeometricConstraint& gc, Shape* target,
                                           double ox1, double oy1, double ox2, double oy2,
                                           const std::vector<Shape*>& newPieces) {
    const bool tgtIsA = (gc.shape == target);
    const ShapeType tgtGrip = tgtIsA ? gc.gripA : gc.gripB;
    Shape* partner = tgtIsA ? gc.shapeB : gc.shape;
    const ShapeType partnerGrip = tgtIsA ? gc.gripB : gc.gripA;
    auto* pl = dynamic_cast<Line*>(partner);
    if (!pl || partner == target) return;
    if ((tgtGrip != START_POINT && tgtGrip != END_POINT) || (partnerGrip != START_POINT && partnerGrip != END_POINT)) return;
    // Kırpılan çizginin öbür ucu hangi parçanın hangi ucunda kaldı?
    const double qx = tgtGrip == START_POINT ? ox2 : ox1, qy = tgtGrip == START_POINT ? oy2 : oy1;
    Shape* piece = nullptr; ShapeType pieceGrip = NONE;
    for (Shape* p : newPieces)
        for (ShapeType gt : { START_POINT, END_POINT }) {
            double px, py;
            if (!box->getGripPosition(p, gt, px, py)) continue;
            if ((px - qx) * (px - qx) + (py - qy) * (py - qy) <= TrimTool::kTrimJoinEps * TrimTool::kTrimJoinEps) { piece = p; pieceGrip = gt; }
        }
    if (!piece) return;
    const ShapeType partnerOpp = partnerGrip == START_POINT ? END_POINT : START_POINT;
    const double rx = partnerOpp == START_POINT ? pl->x1 : pl->x2, ry = partnerOpp == START_POINT ? pl->y1 : pl->y2;
    if (!mirroredAbout(gc, qx, qy, rx, ry)) return;
    if (tgtIsA) addSymmetryLike(box, gc, piece, pieceGrip, partner, partnerOpp);
    else        addSymmetryLike(box, gc, partner, partnerOpp, piece, pieceGrip);
}

// Yeni KESİM ucu, Simetri ile eşleşmiş ortak çizginin bir ucunun ayna görüntüsüyse oraya da Simetri
// kurulur. Öbür uca taşınan Simetri (yukarıda) doğrultuyu yalnız teğet eklemle belirliyordu — zayıf
// (σ² 1e-3, eksen açısı düzenlemesinden sonra 2.6e-5 sapma); ikinci çizgi de kırpılınca kesim uçları
// genelde yine aynadır (kesici eksende ortalı) ve uzun kaldıraç geri gelir (2026-11-12, 34. çizim).
static void addCutEndSymmetry(ShapeBox* box, Shape* piece, ShapeType grip) {
    double cx, cy;
    if (!box->getGripPosition(piece, grip, cx, cy)) return;
    const std::vector<GeometricConstraint> snapshot = box->geometricConstraints;
    for (const auto& gc : snapshot) {
        if (gc.type != GC_SYMMETRIC || gc.shape == gc.shapeB) continue;
        Shape* partner = gc.shape == piece ? gc.shapeB : (gc.shapeB == piece ? gc.shape : nullptr);
        auto* pl = dynamic_cast<Line*>(partner);
        if (!pl) continue;
        for (ShapeType pg : { START_POINT, END_POINT }) {
            const double rx = pg == START_POINT ? pl->x1 : pl->x2, ry = pg == START_POINT ? pl->y1 : pl->y2;
            if (!mirroredAbout(gc, cx, cy, rx, ry)) continue;
            if (gc.shape == piece) addSymmetryLike(box, gc, piece, grip, partner, pg);
            else                   addSymmetryLike(box, gc, partner, pg, piece, grip);
            return;
        }
    }
}

namespace {
// Dokunulan yerde hangi aralık gider, hangileri kalır? Sahneyi değiştirmez: kırpma da, nişan alırken yanan parça da bunu
// kullanır (TrimTool::goneSpan). Parametre: çizgide 0..1, yayda başından açı, dairede açı.
struct CutPlan {
    struct KeepSeg { double from, to; bool fromIsCut, toIsCut; };
    bool cyclic = false;
    double maxParam = 0.0;
    std::vector<std::pair<double, Shape*>> cutList;
    std::vector<KeepSeg> keep;
    double goneFrom = 0.0, goneTo = 0.0;
    bool compute(ShapeBox* box, Shape* target, double worldX, double worldY);
};

bool CutPlan::compute(ShapeBox* box, Shape* target, double worldX, double worldY) {
    auto* line = dynamic_cast<Line*>(target);
    auto* arc  = dynamic_cast<Arc*>(target);
    auto* ring = dynamic_cast<Ring*>(target);
    if (!line && !arc && !ring) return false; // Point kırpılamaz

    cyclic = (ring != nullptr) || (arc && arc->body->is_fullCircle());
    maxParam = line ? 1.0 : (cyclic ? TrimTool::kTrimTwoPi : arc->body->getSweepAngle());
    if (maxParam <= TrimTool::kTrimEps) return false;

    // 1. Kesim parametrelerini topla (hedefin TÜM diğer şekillerle kesişimleri)
    IntersectionData da = target->getIntersectionData();
    for (auto* other : box->shapes) {
        if (other == target) continue;
        IntersectionData db = other->getIntersectionData();
        if (db.category == CAT_POINT) continue; // nokta bir şekli kesmez
        for (const auto& p : Geometry::intersect(da, db)) {
            double t;
            if (!TrimTool::trimParamOf(target, cyclic, p.x, p.y, t)) continue;
            // Uçtaki temas bölmez (zaten orada şekil bitiyor)
            if (!cyclic && (t <= TrimTool::kTrimEps || t >= maxParam - TrimTool::kTrimEps)) continue;
            cutList.push_back({t, other});
        }
    }
    std::sort(cutList.begin(), cutList.end(),
              [](const std::pair<double,Shape*>& a, const std::pair<double,Shape*>& b) {
                  return a.first < b.first;
              });
    cutList.erase(std::unique(cutList.begin(), cutList.end(),
                      [](const std::pair<double,Shape*>& a, const std::pair<double,Shape*>& b) {
                          return std::fabs(a.first - b.first) < TrimTool::kTrimEps;
                      }),
                  cutList.end());
    // Döngüsel şekilde 0 ve 2π AYNI noktadır: orada kesen iki şekil double gürültüsüyle biri
    // 1e-9'a, öteki 2π'ye düşebiliyor ve birleşmiyordu. Sıfır boylu "son aralık" doğuyor, dokunuş
    // ona düşünce dairenin tamamı siliniyordu (2026-11-12, 33. teknik resim — cırcır çarkının
    // omurgaları 0°'de üst üste).
    if (cyclic && cutList.size() >= 2 && cutList.back().first - cutList.front().first > TrimTool::kTrimTwoPi - TrimTool::kTrimEps)
        cutList.pop_back();
    std::vector<double> cuts;
    cuts.reserve(cutList.size());
    for (const auto& c : cutList) cuts.push_back(c.first);
    double tp;
    if (!TrimTool::trimParamOf(target, cyclic, worldX, worldY, tp)) return false;

    // 2. Dokunuşun düştüğü aralığı bul → KALACAK aralıkları belirle
    goneTo = maxParam;
    if (cuts.empty() || (cyclic && cuts.size() < 2)) {
        // Kırpacak sınır yok: şeklin tamamı gider
    } else if (cyclic) {
        // Aralık (cuts[k], cuts[k+1]] — açık şekildeki kuralla aynı (kesimin TAM üstündeki dokunuş
        // o kesimde BİTEN aralığı alır). Eskiden iki uç da açıktı: kesim üstündeki dokunuş hiçbir
        // aralığa girmiyor, son (sarılan) aralık siliniyordu — dokunuştan uzak bir dilim
        // (26. çizimin kama kanalı testi: 90°'deki omurgaya dokunuş 0–30° dilimini siliyordu).
        size_t i = cuts.size() - 1;
        for (size_t k = 0; k + 1 < cuts.size(); ++k) {
            if (tp > cuts[k] && tp <= cuts[k + 1]) { i = k; break; }
        }
        double from  = cuts[(i + 1) % cuts.size()];
        double sweep = TrimTool::trimWrap2Pi(cuts[i] - from);
        if (sweep > TrimTool::kTrimEps) {
            keep.push_back({from, from + sweep, true, true});
            goneFrom = cuts[i]; goneTo = cuts[i] + TrimTool::kTrimTwoPi - sweep;
        }
    } else {
        double lo = 0.0, hi = maxParam;
        bool hasLo = false, hasHi = false;
        for (double c : cuts) {
            if (c < tp)       { lo = c; hasLo = true; }
            else if (!hasHi)  { hi = c; hasHi = true; }
        }
        goneFrom = lo; goneTo = hi;
        if (hasLo) keep.push_back({0.0, lo, false, true});
        if (hasHi) keep.push_back({hi, maxParam, true, false});
    }
    return true;
}

} // namespace

bool TrimTool::goneSpan(ShapeBox* box, Shape* target, double worldX, double worldY, double& from, double& to) {
    CutPlan plan;
    if (!box || !target || !plan.compute(box, target, worldX, worldY)) return false;
    from = plan.goneFrom; to = plan.goneTo;
    return true;
}

bool TrimTool::trimAt(ShapeBox* box, Shape* target, double worldX, double worldY) {
    if (!box || !target) return false;
    auto* line = dynamic_cast<Line*>(target);
    auto* arc  = dynamic_cast<Arc*>(target);
    auto* ring = dynamic_cast<Ring*>(target);
    if (!line && !arc && !ring) return false; // Point kırpılamaz
    CutPlan plan;
    if (!plan.compute(box, target, worldX, worldY)) return false;
    const bool cyclic = plan.cyclic;
    const auto& keep = plan.keep;
    // İşlem öncesi tutarlılık (sondaki kapı için): önceden tutarsız alt-graf (eski dosya) kapıdan muaftır.
    bool preOk = ConstraintSolver::isSubgraphConsistent(box, target);
    // Döngüsel şekilde (daire / tam yay) kalan parçanın bitiş parametresi `from + sweep`
    // 2π'yi AŞABİLİR, kesim listesi ise [0, 2π) aralığında: karşılaştırma dairesel
    // olmalı. Eskiden eşleşme bulunamıyor ve kırpılan dairenin BİTİŞ ucu kesen şekle
    // bağlanmadan serbest kalıyordu (2026-11-06, kama kanallı mil: 105.5° + 329° = 434.5°
    // ↔ kesim 74.5°).
    auto shapeAtCut = [&](double t) -> Shape* {
        for (const auto& c : plan.cutList) {
            double d = std::fabs(c.first - t);
            if (cyclic) d = std::fabs(trimWrap2Pi(c.first - t + 0.5 * kTrimTwoPi) - 0.5 * kTrimTwoPi);
            if (d < kTrimEps) return c.second;
        }
        return nullptr;
    };

    // 3. Orijinal geometri + görsel özellikleri yakala
    double ox1 = 0, oy1 = 0, ox2 = 0, oy2 = 0;            // Line
    double ocx = 0, ocy = 0, orad = 0, ostart = 0;        // Arc / Ring
    double othick, orr, ogg, obb;
    if (line) {
        ox1 = line->x1; oy1 = line->y1; ox2 = line->x2; oy2 = line->y2;
        othick = line->thickness; orr = line->r; ogg = line->g; obb = line->b;
    } else if (arc) {
        ocx = arc->getCenterX(); ocy = arc->getCenterY(); orad = arc->getRadius();
        ostart = cyclic ? 0.0 : arc->body->getStartAngle();
        othick = arc->getThickness(); orr = arc->getR(); ogg = arc->getG(); obb = arc->getB();
    } else {
        ocx = ring->x; ocy = ring->y; orad = ring->radius; ostart = 0.0;
        othick = ring->thickness; orr = ring->r; ogg = ring->g; obb = ring->b;
    }
    auto paramToXY = [&](double t, double& x, double& y) {
        if (line) { x = ox1 + (ox2 - ox1) * t; y = oy1 + (oy2 - oy1) * t; }
        else      { double a = ostart + t; x = ocx + orad * std::cos(a); y = ocy + orad * std::sin(a); }
    };

    // 3.5 Hedefin MEVCUT çakışıklıklarını not et
    struct SavedLink {
        double x, y;
        std::vector<std::pair<Shape*, ShapeType>> partners;
        CoincidentMasterCategory pin;
    };
    std::vector<SavedLink> saved;
    for (ShapeType gt : { START_POINT, END_POINT, CENTER_POINT_ARC, CENTER_POINT_RING }) {
        double gx, gy;
        if (!box->getGripPosition(target, gt, gx, gy)) continue;
        int gi = box->findGroupFor(target, gt);
        if (gi < 0) continue;
        SavedLink sl;
        sl.x = gx; sl.y = gy; sl.pin = box->coincidentGroups[gi].pin;
        for (const auto& m : box->coincidentGroups[gi].members)
            if (m.first != target) sl.partners.push_back(m);
        saved.push_back(sl);
    }

    // 3.6 Hedefin GEOMETRİK kısıtlamalarını not et (çakışıklıklar için 3.5'te yapılanın
    //     karşılığı). Kullanıcı bildirimi (2026-09-01, slot senaryosu): *"iki daire ve
    //     iki çizgi çizdim, hepsini teğet yaptım, çizgilerin taşan kısımlarını
    //     kırptım — DİĞER daireye olan teğet kopmuştu."*
    //
    //     Sebep: `removeConstraintsFor` hedefin TÜM kısıtlamalarını siliyordu, oysa
    //     kırpma bir çizgiyi yalnızca KISALTIR — SONSUZ DOĞRUSU değişmez (yay/daire
    //     kırpıldığında da merkez ve yarıçap değişmez). Dolayısıyla yalnızca DOĞRULTUYA
    //     (ya da çembere) bağlı kısıtlamalar geçerli KALIR ve taşınmalıdır.
    //
    //     Sınıflandırma:
    //       DOĞRULTU/ÇEMBER  → her parçaya taşınır (parçalar aynı doğru/çember üzerinde)
    //       BOYUT (uzunluk)  → asla taşınmaz (parça kısaldı)
    //       GRİP'e bağlı     → yalnızca o grip'in KONUMU bir parçada korunuyorsa
    struct SavedGC { GeometricConstraint gc; bool gripBound; double gx, gy; bool onCurve; double cx, cy; };
    std::vector<SavedGC> savedGCs;
    for (const auto& gc : box->geometricConstraints) {
        const bool refsA = (gc.shape == target);
        const bool refsB = (gc.shapeB == target);
        const bool refsAxis = (gc.axisShape == target);
        if (!refsA && !refsB && !refsAxis) continue;
        // Boyut kısıtlamaları kırpmadan sağ ÇIKAMAZ (parçanın boyu artık başka).
        if (gc.type == GC_LENGTH || gc.type == GC_EQUAL_LENGTH) continue;

        SavedGC sv{gc, false, 0, 0, false, 0, 0};
        // Hedefin KENDİ grip'ine bağlı tipler: o grip'in dünya konumu korunmalı.
        const bool gripType = (gc.type == GC_POINT_ON_SHAPE || gc.type == GC_FIXED_POINT ||
                               gc.type == GC_DISTANCE_H || gc.type == GC_DISTANCE_V ||
                               gc.type == GC_DISTANCE_DIRECT || gc.type == GC_SYMMETRIC);
        if (gripType && refsA) {
            if (!box->getGripPosition(target, gc.gripA, sv.gx, sv.gy)) continue;
            sv.gripBound = true;
        } else if (gripType && refsB && gc.gripB != NONE) {
            if (!box->getGripPosition(target, gc.gripB, sv.gx, sv.gy)) continue;
            sv.gripBound = true;
        } else if (gc.type == GC_POINT_ON_SHAPE && refsB) {
            // Hedef, bir noktanın ÜZERİNDE durduğu EĞRİ. Nokta hangi parçanın üzerinde
            // kalıyorsa kısıtlama ona taşınır.
            if (!box->getGripPosition(gc.shape, gc.gripA, sv.cx, sv.cy)) continue;
            sv.onCurve = true;
        }
        savedGCs.push_back(sv);
    }

    // 4. Hedefi kaldır
    box->removeConstraintsFor(target);
    box->removeIntersectionsOf(target);
    box->shapes.erase(std::remove(box->shapes.begin(), box->shapes.end(), target), box->shapes.end());
    delete target;
    box->size--;

    // 5. Kalan parçaları yeni şekil olarak oluştur
    struct NewEnd { Shape* piece; ShapeType grip; double cutParam; };
    std::vector<NewEnd> newEnds;
    std::vector<Shape*> newPieces;
    for (const auto& seg : keep) {
        double ax, ay, bx, by;
        paramToXY(seg.from, ax, ay);
        paramToXY(seg.to, bx, by);
        Shape* piece = nullptr;
        if (line) {
            double dx = bx - ax, dy = by - ay;
            if (dx * dx + dy * dy < 1.0) continue;
            piece = box->create_line(ax, ay, bx, by, othick, orr, ogg, obb);
        } else {
            if (seg.to - seg.from < kTrimEps) continue;
            piece = box->create_arc(ocx, ocy, ax, ay, bx, by, othick, orr, ogg, obb);
        }
        if (!piece) continue;
        newPieces.push_back(piece);
        if (seg.fromIsCut) newEnds.push_back({piece, START_POINT, seg.from});
        if (seg.toIsCut)   newEnds.push_back({piece, END_POINT,   seg.to});
    }

    // 6. Render listelerini yeniden kur
    box->points.clear();
    box->bodies.clear();
    for (auto* s : box->shapes) s->getSubShapes(box->points, box->bodies);

    // 7. Yeni KESİM uçlarını AYNI KONUMDAKİ mevcut uçlara çakışık yap
    for (const auto& e : newEnds) {
        double gx, gy;
        if (!box->getGripPosition(e.piece, e.grip, gx, gy)) continue;
        // Yalnız EN YAKIN tek noktaya (bkz. collectJoinCluster) ve kesim ucu o noktanın TAM konumuna oturtulur: kesim, kesenin
        // ucundan kTrimJoinEps içinde ama tam üstünde olmayabilir (fuzz tohum 31: 0.0525 uzaktaki uca bağlanıp çözülmüyordu, artık 0.052 kalıyordu).
        std::vector<std::pair<Shape*, ShapeType>> partners;
        double px = gx, py = gy;
        collectJoinCluster(box, e.piece, gx, gy, kTrimJoinEps, {}, partners, px, py);
        if (!partners.empty()) {
            preOk = preOk && ConstraintSolver::isSubgraphConsistent(box, partners.front().first);
            if (px != gx || py != gy) e.piece->updateFromGrip(e.grip, px, py, 0.0, 0.0);
        }
        for (const auto& pr : partners) box->linkCoincident(e.piece, e.grip, pr.first, pr.second);
        if (partners.empty()) {
            Shape* cutter = shapeAtCut(e.cutParam);
            if (cutter) box->addPointOnShape(e.piece, e.grip, cutter, /*solveNow=*/false);
        }
    }

    // 7b. Kırpmanın DOKUNMADIĞI uçlardaki (ve merkezdeki) eski çakışıklıkları geri kur
    for (Shape* piece : newPieces) {
        for (ShapeType gt : { START_POINT, END_POINT, CENTER_POINT_ARC }) {
            double gx, gy;
            if (!box->getGripPosition(piece, gt, gx, gy)) continue;
            for (const auto& sl : saved) {
                double dx = sl.x - gx, dy = sl.y - gy;
                if (dx * dx + dy * dy > kTrimJoinEps * kTrimJoinEps) continue;
                for (const auto& pr : sl.partners)
                    box->linkCoincident(piece, gt, pr.first, pr.second);
                if (sl.pin != CMC_GRIP) {
                    int gi = box->findGroupFor(piece, gt);
                    if (gi < 0) {
                        CoincidentGroup g;
                        g.members.push_back({piece, gt});
                        box->coincidentGroups.push_back(g);
                        gi = (int)box->coincidentGroups.size() - 1;
                    }
                    box->coincidentGroups[gi].pin = sl.pin;
                }
            }
        }
    }

    // 7c. Geçerli kalan GEOMETRİK kısıtlamaları parçalara taşı (3.6'da not edildi).
    //     DOĞRUDAN push_back edilir, add*() üzerinden DEĞİL: parçalar zaten eski
    //     geometrinin üzerinde olduğu için kısıtlamalar SAĞLANMIŞ durumda; add*()
    //     gereksiz bir çözüm koşturur ve sahneyi oynatabilirdi.
    for (const auto& sv : savedGCs) {
        // Bölünen dairede MERKEZ her parçada aynı noktadadır. Merkeze bağlı kısıt tek
        // parçada kalır, öteki parçaların merkezi ona Çakışık bağlanır; kopyalansaydı
        // aynı merkezler arasında iki ölçü olur ve ölçü değiştirilemezdi.
        Shape* centerOwner = nullptr;
        Shape* radiusOwner = nullptr;
        bool anyPlaced = false;
        for (Shape* piece : newPieces) {
            GeometricConstraint g = sv.gc;
            if (sv.gripBound) {
                // Grip'e bağlı: aynı KONUMDA bir grip'i olan parçaya taşı.
                bool placed = false;
                bool linkedToOwner = false;
                for (ShapeType gt : { START_POINT, END_POINT, CENTER_POINT_ARC, CENTER_POINT_RING }) {
                    double px, py;
                    if (!box->getGripPosition(piece, gt, px, py)) continue;
                    double dx = px - sv.gx, dy = py - sv.gy;
                    if (dx * dx + dy * dy > kTrimJoinEps * kTrimJoinEps) continue;
                    if (gt == CENTER_POINT_ARC && centerOwner) {
                        box->linkCoincident(piece, gt, centerOwner, CENTER_POINT_ARC);
                        linkedToOwner = true;
                        break;
                    }
                    if (gt == CENTER_POINT_ARC) centerOwner = piece;
                    if (g.shape == target)  { g.shape = piece;  g.gripA = gt; }
                    else                    { g.shapeB = piece; g.gripB = gt; }
                    placed = true;
                    break;
                }
                if (linkedToOwner) continue;
                if (!placed) continue;   // o uç kırpılıp gitti: kısıtlama düşer (Simetri: aşağıda)
                anyPlaced = true;
            } else if (sv.onCurve) {
                // Nokta hâlâ BU parçanın üzerinde mi? (Segment dışına düşen parçaya
                // taşımak, kısıtlamayı sessizce yanlış yere bağlardı.)
                if (!pointLiesOnShape(piece, sv.cx, sv.cy, kTrimJoinEps)) continue;
                g.shapeB = piece;
            } else if (g.type == GC_RADIUS && g.shape == target) {
                // Yarıçap ÖLÇÜSÜ de merkez gibi tek parçada kalır; öteki parçalar ona Eş Yarıçap ile
                // bağlanır. Eskiden her parçaya kopyalanıyordu: iki kez kırpılan göbekte iki "15"
                // etiketi oluyor, biri 18 yapılınca öbür yay 15'te kalıyordu (2026-11-12, 34. çizim).
                if (radiusOwner && radiusOwner != piece) {
                    bool have = false;
                    for (const auto& e : box->geometricConstraints)
                        if (e.type == GC_EQUAL_RADIUS && ((e.shape == radiusOwner && e.shapeB == piece) || (e.shape == piece && e.shapeB == radiusOwner))) have = true;
                    if (!have) {
                        GeometricConstraint eq{};
                        eq.type = GC_EQUAL_RADIUS; eq.shape = radiusOwner; eq.shapeB = piece;
                        box->geometricConstraints.push_back(eq);
                    }
                    continue;
                }
                radiusOwner = piece;
                if (g.shape == target) g.shape = piece;
                if (g.shapeB == target) g.shapeB = piece;
            } else {
                // Doğrultu/çember kısıtlaması: her parçaya taşınır.
                if (g.shape == target)     g.shape = piece;
                if (g.shapeB == target)    g.shapeB = piece;
                if (g.axisShape == target) g.axisShape = piece;
            }
            // Aynı Simetri karşı-uç devriyle (aşağıda, başka bir kayıtlı kısıttan) ÖNCE eklenmiş olabilir: kayıt sırası
            // kenar sırasına bağlı (metamorfik tohum 37, 2026-11-29: Aynala kopyası kırpılınca A'da aynı Simetri iki kez,
            // aynada bir kez). addSymmetryLike'ın kopya denetimi burada da uygulanır.
            if (g.type == GC_SYMMETRIC) { addSymmetryLike(box, g, g.shape, g.gripA, g.shapeB, g.gripB); continue; }
            box->geometricConstraints.push_back(g);
        }
        // ► SİMETRİ, KIRPILAN UÇLA GİTMESİN (2026-11-12, 34. teknik resim). Aynala, kopya çizginin
        // SERBEST ucunu asıl çizginin ucuna Simetri ile bağlar (öbür uç zaten bir eklemde). Kırp o ucu
        // kesince Simetri düşüyor, kopyanın DOĞRULTUSU serbest kalıyordu: eğik eksene aynalanmış kol,
        // uç yayının etrafında dönebiliyordu (yeşil değil, nedeni görünmüyor). İki çizginin ÖBÜR uçları
        // şu anda aynı eksene göre birbirinin ayna görüntüsüyse Simetri o uçlara taşınır; değilse
        // (simetrisi bozulmuş bir kırpma) eski davranış: düşer.
        // ► UCA BAĞLI KISIT, UÇ BİR ÇAKIŞIK ORTAKTA YAŞIYORSA ORTAĞA TAŞINIR (2026-11-27, metamorfik test). Kısıt köşenin
        // HANGİ çizgisinin ucuna bağlıysa (parmağın yakaladığı uç = çizim sırası) o çizgi kırpılınca düşüyordu; köşe noktası
        // öbür çizgide yaşadığı hâlde. Ölçüldü: dikdörtgen köşesine Mesafe, sağ kenar Kırp → aynalı sahnede ölçü kalıyor,
        // asıl sahnede düşüyordu. Kural: o konumda saklanan çakışık ortaklardan ilki kısıtı devralır. Simetri HARİÇ: onun
        // kendi kuralı var (aşağıda, karşı uçlara; 34. teknik resim) — taşınınca fazlalık sistem 5e-6 platosu verdi (ölçüldü,
        // test_fuzz_found_horizontal_far_chain_rejected).
        bool rehomed = false;
        if (sv.gripBound && !anyPlaced && sv.gc.type != GC_SYMMETRIC) {
            for (const auto& sl : saved) {
                const double dx = sl.x - sv.gx, dy = sl.y - sv.gy;
                if (dx * dx + dy * dy > kTrimJoinEps * kTrimJoinEps) continue;
                for (const auto& m : sl.partners) {
                    if (std::find(box->shapes.begin(), box->shapes.end(), m.first) == box->shapes.end()) continue;
                    GeometricConstraint g = sv.gc;
                    if (g.shape == target) { g.shape = m.first; g.gripA = m.second; }
                    else                   { g.shapeB = m.first; g.gripB = m.second; }
                    if (g.shapeB && g.shape == g.shapeB && g.gripA == g.gripB) continue;   // kendine ölçü olurdu
                    box->geometricConstraints.push_back(g);
                    rehomed = true;
                    break;
                }
                if (rehomed) break;
            }
        }
        if (line && sv.gripBound && !anyPlaced && !rehomed && sv.gc.type == GC_SYMMETRIC)
            transferSymmetryToOppositeEnds(box, sv.gc, target, ox1, oy1, ox2, oy2, newPieces);
    }
    if (line) for (const auto& e : newEnds) addCutEndSymmetry(box, e.piece, e.grip);

    // ► TEĞET KÖŞELERİ KAYNAKLA (2026-09-04).
    // 7. adımdaki konum araması MUTLAK `kTrimJoinEps` kullanıyor; teğet bir köşede iki uç
    // teğetlik hatasının KARE KÖKÜ hızıyla ayrıldığı için o eşik yetmeyebiliyor ve köşe
    // `GC_POINT_ON_SHAPE` ile bırakılıyordu — ekranda iki ayrı nokta. Burada teğetlik
    // bilgisi kullanılarak kapatılıyor (bkz. CoincidentConstraint::weldTangentCorners).
    CoincidentConstraint::weldTangentCorners(box);

    // TUTARLILIK KAPISI (2026-11-29, fuzz tohum 31): Kırp çözmeden bağlar; ortağa oturtma ya da bağlanan noktanın kısıtları
    // sahneyi tutarsız bırakabilir. O zaman parçanın alt-grafı çözülür; çözülemezse REDDEDİLİR — sahneyi işlem öncesine
    // ShapeBox::trimAt geri yükler (Uzat / Yuvarlat / Pah kapılarıyla aynı yol).
    if (preOk) {
        for (Shape* piece : newPieces) {
            if (std::find(box->shapes.begin(), box->shapes.end(), piece) == box->shapes.end()) continue;
            if (ConstraintSolver::isSubgraphConsistent(box, piece)) continue;
            if (!ConstraintSolver::solveConsistentOrReject(box, piece, nullptr, false, NONE,
                    TR("Kırpma uygulanamadı: kesim ucu çevredeki kısıtlamalarla sağlanamıyor.", "Trim could not be applied: the cut end cannot satisfy the surrounding constraints.")))
                return false;
        }
    }

    box->pushState();
    return true;
}
