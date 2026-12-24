#include "../constraints/ConstraintVisibility.h"
#include "DimensionLabelLayout.h"
#include "ConstraintHitTester.h"
#include "Text7SegmentRenderer.h"
#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <vector>

namespace {

constexpr float kPi = 3.14159265f;
// Kutunun metnin etrafındaki payı (ekran birimi) — bitişik iki etiket de "çakışık" sayılsın.
constexpr float kPadPx = 1.5f;

bool isLabeled(const GeometricConstraint& gc) {
    switch (gc.type) {
        case GC_LENGTH: case GC_RADIUS: case GC_ANGLE:
        case GC_DISTANCE_H: case GC_DISTANCE_V: case GC_DISTANCE_DIRECT:
            break;
        default:
            return false;
    }
    if (constraint_view::isHidden(gc)) return false;   // Kısıtlama Listesi'nden gizlenmiş: çizilmiyor
    // Gizli (yardımcı) geometriye ait ölçü de çizilmiyor — bkz. ConstraintRenderer.
    if ((gc.shape && !gc.shape->isVisible()) || (gc.shapeB && !gc.shapeB->isVisible())) return false;
    return true;
}

// Türün aday ofsetleri (anlamı GeometricConstraint::labelOffset ile aynı). İLK aday
// her zaman eskiden kullanılan varsayılandır.
std::vector<float> candidatesFor(const GeometricConstraint& gc, float zoomLevel) {
    std::vector<float> c;
    const float px = 1.0f / zoomLevel;
    switch (gc.type) {
        case GC_RADIUS: {
            if (dynamic_cast<Ellipse*>(gc.shape)) {
                // Yarı eksenin iki yarısı: ilk aday varsayılan (+x / +y) taraf.
                const float a0 = (gc.gripA == RX_POINT) ? 0.0f : 0.5f * kPi;
                c.push_back(a0);
                c.push_back(a0 + kPi);
            } else if (auto* arc = dynamic_cast<Arc*>(gc.shape)) {
                // Yay: ölçü çizgisi yayın VAR OLAN kısmına gitmeli — süpürmenin içinde kal.
                const float a0 = arc->body->getStartAngle(), sw = arc->body->getSweepAngle();
                for (float f : {0.5f, 0.25f, 0.75f, 0.125f, 0.875f, 0.375f, 0.625f})
                    c.push_back(a0 + sw * f);
            } else {
                const float a0 = 0.25f * kPi;   // 45° — eski varsayılan
                for (int k = 0; k < 4; ++k) c.push_back(a0 + k * 0.5f * kPi);              // 45,135,225,315
                for (int k = 0; k < 4; ++k) c.push_back(a0 + 0.25f * kPi + k * 0.5f * kPi); // 90,180,270,0
                for (int k = 0; k < 8; ++k) c.push_back(a0 + 0.125f * kPi + k * 0.25f * kPi);
            }
            break;
        }
        case GC_LENGTH: {
            // Metin ölçü çizgisinin +normal tarafında (kLabelGapPx). Öbür tarafa geçen
            // adayda metin şekil ile ölçü çizgisi arasına düşmesin diye ofset bir metin
            // payı daha büyük tutulur.
            const float d0 = ConstraintHitTester::kLengthDimOffPx * px;
            const float back = d0 + 2.0f * ConstraintHitTester::kLabelGapPx * px;
            for (int k = 0; k < 5; ++k) {
                const float step = k * 2.0f * ConstraintHitTester::kCharHPx * px;
                c.push_back(d0 + step);
                c.push_back(-(back + step));
            }
            break;
        }
        case GC_DISTANCE_H:
        case GC_DISTANCE_V:
        case GC_DISTANCE_DIRECT: {
            // Ölçü çizgisini ölçülen noktalardan kademeli olarak uzaklaştır (teknik resimde
            // iç içe ölçü çizgileri gibi); yardımcı çizgiler ConstraintRenderer'da çiziliyor.
            const float s = 2.0f * ConstraintHitTester::kCharHPx * px;
            c.push_back(0.0f);
            for (int k = 1; k <= 5; ++k) { c.push_back(k * s); c.push_back(-k * s); }
            break;
        }
        case GC_ANGLE: {
            const float r0 = ConstraintHitTester::kAngleWedgeRadPx * px;
            for (float f : {1.0f, 1.6f, 2.2f, 2.8f, 3.4f, 4.0f}) c.push_back(r0 * f);
            break;
        }
        default:
            break;
    }
    return c;
}

float overlapArea(const DimensionLabelLayout::Box& a, const DimensionLabelLayout::Box& b) {
    const float w = std::min(a.maxX, b.maxX) - std::max(a.minX, b.minX);
    const float h = std::min(a.maxY, b.maxY) - std::max(a.minY, b.minY);
    return (w > 0.0f && h > 0.0f) ? w * h : 0.0f;
}

using Box = DimensionLabelLayout::Box;

bool pointInBox(const Box& b, float x, float y) {
    return x >= b.minX && x <= b.maxX && y >= b.minY && y <= b.maxY;
}

// Liang–Barsky: doğru parçası kutuya değiyor mu?
bool segmentHitsBox(const Box& b, float x1, float y1, float x2, float y2) {
    float t0 = 0.0f, t1 = 1.0f;
    const float dx = x2 - x1, dy = y2 - y1;
    const float p[4] = {-dx, dx, -dy, dy};
    const float q[4] = {x1 - b.minX, b.maxX - x1, y1 - b.minY, b.maxY - y1};
    for (int i = 0; i < 4; ++i) {
        if (std::fabs(p[i]) < 1e-12f) { if (q[i] < 0.0f) return false; continue; }
        const float t = q[i] / p[i];
        if (p[i] < 0.0f) { if (t > t1) return false; if (t > t0) t0 = t; }
        else             { if (t < t0) return false; if (t < t1) t1 = t; }
    }
    return true;
}

// Çember ÇİZGİSİ (dolu disk değil) kutuya değiyor mu: kutunun merkeze en yakın noktası
// çemberin içinde, en uzak köşesi dışında olmalı.
bool circleHitsBox(const Box& b, float cx, float cy, float r) {
    const float nx = std::clamp(cx, b.minX, b.maxX), ny = std::clamp(cy, b.minY, b.maxY);
    const float dMin = std::hypot(nx - cx, ny - cy);
    const float fx = std::max(std::fabs(b.minX - cx), std::fabs(b.maxX - cx));
    const float fy = std::max(std::fabs(b.minY - cy), std::fabs(b.maxY - cy));
    return dMin <= r && std::hypot(fx, fy) >= r;
}

// Eğriyi kısa parçalara bölüp tek tek dener (yay, elips). Parça boyu kutunun yarı
// yüksekliğini geçmesin diye adım sayısı boya göre.
template <typename F>
bool sampledCurveHitsBox(const Box& b, float approxLen, F pointAt) {
    const float h = 0.5f * (b.maxY - b.minY);
    const int n = std::clamp((int)std::ceil(approxLen / std::max(h, 1e-6f)), 8, 512);
    float px, py;
    pointAt(0.0f, px, py);
    for (int i = 1; i <= n; ++i) {
        float x, y;
        pointAt(float(i) / n, x, y);
        if (segmentHitsBox(b, px, py, x, y)) return true;
        px = x; py = y;
    }
    return false;
}

struct GeoObstacle {
    IntersectionData d;
    Box bounds;   // kaba eleme
};

bool geometryHitsBox(const GeoObstacle& g, const Box& b) {
    if (g.bounds.maxX < b.minX || g.bounds.minX > b.maxX ||
        g.bounds.maxY < b.minY || g.bounds.minY > b.maxY) return false;
    const IntersectionData& d = g.d;
    switch (d.category) {
        case CAT_LINE:
            return segmentHitsBox(b, d.line.x1, d.line.y1, d.line.x2, d.line.y2);
        case CAT_RING:
            return circleHitsBox(b, d.ring.cx, d.ring.cy, d.ring.radius);
        case CAT_ARC: {
            if (!circleHitsBox(b, d.arc.cx, d.arc.cy, d.arc.radius)) return false;
            const float a0 = d.arc.startAngle, sw = d.arc.sweepAngle, r = d.arc.radius;
            return sampledCurveHitsBox(b, std::fabs(sw) * r, [&](float t, float& x, float& y) {
                x = d.arc.cx + r * std::cos(a0 + sw * t);
                y = d.arc.cy + r * std::sin(a0 + sw * t);
            });
        }
        case CAT_ELLIPSE: {
            const float len = 2.0f * kPi * std::max(d.ellipse.rx, d.ellipse.ry);
            return sampledCurveHitsBox(b, len, [&](float t, float& x, float& y) {
                x = d.ellipse.cx + d.ellipse.rx * std::cos(2.0f * kPi * t);
                y = d.ellipse.cy + d.ellipse.ry * std::sin(2.0f * kPi * t);
            });
        }
        case CAT_POINT:
            return pointInBox(b, d.point.x, d.point.y);
    }
    return false;
}

Box boundsOf(const IntersectionData& d) {
    // IntersectionData artık double; Box (çizim/yerleşim) float — burada daraltma bilinçli.
    auto mk = [](double x0, double y0, double x1, double y1) {
        return Box{static_cast<float>(x0), static_cast<float>(y0),
                   static_cast<float>(x1), static_cast<float>(y1)};
    };
    switch (d.category) {
        case CAT_LINE:
            return mk(std::min(d.line.x1, d.line.x2), std::min(d.line.y1, d.line.y2),
                      std::max(d.line.x1, d.line.x2), std::max(d.line.y1, d.line.y2));
        case CAT_RING:
            return mk(d.ring.cx - d.ring.radius, d.ring.cy - d.ring.radius,
                      d.ring.cx + d.ring.radius, d.ring.cy + d.ring.radius);
        case CAT_ARC:
            return mk(d.arc.cx - d.arc.radius, d.arc.cy - d.arc.radius,
                      d.arc.cx + d.arc.radius, d.arc.cy + d.arc.radius);
        case CAT_ELLIPSE:
            return mk(d.ellipse.cx - d.ellipse.rx, d.ellipse.cy - d.ellipse.ry,
                      d.ellipse.cx + d.ellipse.rx, d.ellipse.cy + d.ellipse.ry);
        case CAT_POINT:
            return mk(d.point.x, d.point.y, d.point.x, d.point.y);
    }
    return {0, 0, 0, 0};
}

// Puan: etiket-etiket çakışması (ekran px² cinsinden alan) geometri/simge temasından
// HER ZAMAN pahalı — önce hiçbir şeye değmeyen, yoksa en azından başka bir etiketin
// üstüne binmeyen aday seçilir.
constexpr float kLabelOverlapWeight = 1000.0f;
// Ekran dışına taşmak: okunmayan etiket, çizgiye değen etiketten HER ZAMAN kötü — ağırlık
// pratikte olası geometri temaslarının toplamından büyük (5 iken rack panelinde "44.45"
// panelin içindeki kalabalıktan kaçıp sol kenarda kesiliyordu); yine de bir etiketin
// üstüne binmekten (≥1000) iyi.
constexpr float kOffscreenWeight = 100.0f;

}  // namespace

bool DimensionLabelLayout::labelBox(ShapeBox* box, const GeometricConstraint& gc, float zoomLevel, Box& out) {
    char text[48];
    if (!ConstraintHitTester::dimensionLabelText(box, gc, text, sizeof text)) return false;
    float cx, cy;
    if (!ConstraintHitTester::dimensionLabelAnchor(gc, zoomLevel, cx, cy)) return false;
    const float px = 1.0f / zoomLevel;
    const float hw = 0.5f * Text7SegmentRenderer::textWidth(text, ConstraintHitTester::kCharWPx * px) + kPadPx * px;
    const float hh = 0.5f * ConstraintHitTester::kCharHPx * px + kPadPx * px;
    out = {cx - hw, cy - hh, cx + hw, cy + hh};
    return true;
}

// Aynı yere düşen simgelerin sırası (bkz. GeometricConstraint::iconSlot): çizgide Paralel + Eş Uzunluk (orta nokta),
// daire / yayda Eş Yarıçap (45°), Eş Merkezli'de ortak merkez (iki taraf aynı noktada → aynı sıra).
static void assignIconSlots(std::vector<GeometricConstraint>& gcs) {
    std::unordered_map<Shape*, int> onLine, onCircle;
    struct Center { float x, y, tol; int count; };
    std::vector<Center> centers;
    for (auto& gc : gcs) {
        gc.iconSlot[0] = gc.iconSlot[1] = 0;
        if (gc.type == GC_PARALLEL || gc.type == GC_EQUAL_LENGTH) {
            gc.iconSlot[0] = onLine[gc.shape]++;
            gc.iconSlot[1] = onLine[gc.shapeB]++;
        } else if (gc.type == GC_EQUAL_RADIUS) {
            gc.iconSlot[0] = onCircle[gc.shape]++;
            gc.iconSlot[1] = onCircle[gc.shapeB]++;
        } else if (gc.type == GC_CONCENTRIC) {
            float x, y, r;
            if (!ConstraintHitTester::constraintCircleOf(gc.shape, x, y, r)) continue;
            auto it = std::find_if(centers.begin(), centers.end(), [&](const Center& c) {
                return std::hypot(c.x - x, c.y - y) <= std::max(c.tol, 1e-3f * r); });
            if (it == centers.end()) it = centers.insert(centers.end(), Center{x, y, 1e-3f * r, 0});
            gc.iconSlot[0] = gc.iconSlot[1] = it->count++;
        }
    }
}

void DimensionLabelLayout::layout(ShapeBox* box, float zoomLevel, const Box* view) {
    if (!box || zoomLevel <= 0.0f) return;
    auto& gcs = box->geometricConstraints;
    assignIconSlots(gcs);
    std::vector<Box> placed;
    placed.reserve(gcs.size());
    const float px = 1.0f / zoomLevel;

    // Engeller: görünen geometri ve (ölçü olmayan) kısıt simgeleri. Etiket bunların
    // üstüne düşmekten kaçınır (2026-11-06: rack panelinde "3.25" delik sütununun üstündeydi).
    std::vector<GeoObstacle> geo;
    geo.reserve(box->shapes.size());
    for (Shape* sh : box->shapes) {
        if (!sh || !sh->isVisible()) continue;
        IntersectionData d = sh->getIntersectionData();
        geo.push_back({d, boundsOf(d)});
    }
    std::vector<Box> icons;
    const float iconHalf = 4.0f * px;
    for (const auto& gc : gcs) {
        if (constraint_view::isHidden(gc) || isLabeled(gc)) continue;
        if ((gc.shape && !gc.shape->isVisible()) || (gc.shapeB && !gc.shapeB->isVisible())) continue;
        for (int side = 0; side < 2; ++side) {
            float ix, iy;
            if (ConstraintHitTester::constraintIconAnchor(gc, side, zoomLevel, ix, iy))
                icons.push_back({ix - iconHalf, iy - iconHalf, ix + iconHalf, iy + iconHalf});
        }
    }
    auto score = [&](const Box& b) {
        float labels = 0.0f;
        for (const Box& p : placed) labels += overlapArea(b, p);
        float s = kLabelOverlapWeight * labels / (px * px);
        for (const GeoObstacle& g : geo) if (geometryHitsBox(g, b)) s += 1.0f;
        for (const Box& ic : icons) if (overlapArea(b, ic) > 0.0f) s += 1.0f;
        if (view && (b.minX < view->minX || b.maxX > view->maxX ||
                     b.minY < view->minY || b.maxY > view->maxY)) s += kOffscreenWeight;
        return s;
    };

    // 1. Kullanıcının yerleştirdiği etiketler sabit engel.
    for (auto& gc : gcs) {
        gc.labelAutoSlot = -1;
        if (!gc.labelOffsetCustom || !isLabeled(gc)) continue;
        Box b;
        if (labelBox(box, gc, zoomLevel, b)) placed.push_back(b);
    }

    // 2. Otomatik etiketler, kısıtlama sırasıyla (deterministik).
    for (auto& gc : gcs) {
        if (gc.labelOffsetCustom || !isLabeled(gc)) continue;
        const std::vector<float> cands = candidatesFor(gc, zoomLevel);
        int bestSlot = -1;
        float bestScore = 0.0f;
        Box bestBox{};
        for (int k = 0; k < (int)cands.size(); ++k) {
            gc.labelAutoSlot = k;
            gc.labelAutoOffset = cands[k];
            Box b;
            if (!labelBox(box, gc, zoomLevel, b)) continue;
            const float sc = score(b);
            if (bestSlot < 0 || sc < bestScore) { bestSlot = k; bestScore = sc; bestBox = b; }
            if (sc <= 0.0f) break;   // ilk BOŞ aday — sıra öncelik sırasıdır
        }
        if (bestSlot < 0) { gc.labelAutoSlot = -1; continue; }   // etiket hesaplanamadı
        gc.labelAutoSlot = bestSlot;
        gc.labelAutoOffset = cands[bestSlot];
        placed.push_back(bestBox);
    }
}
