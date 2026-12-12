// dxf_roundtrip.h — DXF DIŞA AKTARMANIN UÇTAN UCA DOĞRULAMASI (2026-12-10).
//
// Soru: kullanıcının koyduğu her kısıt (Uzunluk, Yarıçap, Mesafe, Açı, Çakışık, Teğet, Yatay/Dikey, Paralel, Eş Uzunluk,
// Simetri, Nokta Şekil Üzerinde, Sabit Nokta…) DXF'ten GERİ OKUNAN geometride de sağlanıyor mu?
//
// Yöntem (dxfRoundTripCheck):
//   1. DxfExporter::toDxf → ENTITIES ayrıştırılır.
//   2. Sahnenin KOPYASI (save → load, kayıt dışı alanlar özgün sahneden bit bit eşitlenir) kurulur; özgün sahneye dokunulmaz.
//   3. Dışa aktarılan her şekil (exporter'ın atlama kuralı aynen: isConstruction ve kesişimden türetilen noktalar yok) SIRAYLA
//      bir DXF varlığıyla eşlenir; tür uyuşmazlığı / sayı farkı HATA. Kopyadaki geometri DXF değerleriyle değiştirilir:
//      çizgi uçları; yay merkez/yarıçap + DERECE açılardan başlangıç/süpürme (CW saklanmış yayda uçlar yer değiştirir);
//      daire merkez/yarıçap; nokta. Elips: model parametreleri korunur, yalnız çokluçizgi sınır kontrolü
//      (köşelerin elipse uzaklığı ve kiriş hatası ≤ kEllipseChordTol). Yardımcı şekiller modeldeki gibi kalır.
//   4. Her kısıt GEOMETRİK anlamıyla, birimi belli olarak ölçülür (çözücüden bağımsız yazıldı, formüller
//      ConstraintResiduals.cpp'deki sert satırlarla aynı): mesafe birimli olanlar mm; açılar (Paralel, Açı) radyan VE
//      "uç kayması" mm (açı × ilgili çizgi boyu / yay yarıçapı). Çakışık grupların her biri için üye grip'leri arası en büyük
//      açıklık (mm) ayrıca — CAM kontur zincirlemesi buna bakar. Ek çapraz kontrol: çözücünün kendi evalResiduals sert
//      satırlarının en büyüğü (karışık birim; çoğu mm, yayın kendi açısı radyan).
//   5. Aynı ölçümler DXF'siz MODEL geometrisinde de yapılır: fark DXF'ten mi çözücüden mi anlaşılır.
// Kabul (dxfRoundTripAssert): eşleme tam; DXF artığı ≤ model artığı + 1e-9 mm VE mutlak ≤ 1e-6 mm (kullanıcı ölçütü 1e-3;
// 1e-6 güvenlik payı). Açı: uç kayması karşılığı aynı mm eşikleriyle. Çakışık açıklığı aynı eşiklerle.
//
// Açı (çizgi–çizgi / çizgi–eksen) ölçüsü YÖN-BAĞIMSIZ: iki doğru arasındaki açının ±değer (mod 180°) olmasına bakılır.
// Çözücünün menteşe/yön kuralını yinelemez; DXF çizgileri bit bit aynı olduğundan bu farkı etkilemez (yazılım dışı not).
#pragma once
#include "test_common.h"
#include "DxfExporter.h"
#include "primitives/Ellipse.h"
#include <sstream>
#include <set>

struct DxfEnt { std::string type; std::vector<std::pair<int, std::string>> g; };
static double gval(const DxfEnt& e, int code, int nth = 0) {
    for (auto& p : e.g) if (p.first == code && nth-- == 0) return strtod(p.second.c_str(), nullptr);
    return NAN;
}
static std::vector<DxfEnt> parseEntities(const std::string& text, bool* structureOk) {
    std::istringstream in(text);
    std::vector<std::pair<int, std::string>> pairs;
    std::string c, v;
    while (std::getline(in, c) && std::getline(in, v)) pairs.push_back({atoi(c.c_str()), v});
    *structureOk = pairs.size() > 4 && pairs.back() == std::make_pair(0, std::string("EOF"));
    std::vector<DxfEnt> out;
    bool inEnt = false;
    for (size_t i = 0; i < pairs.size(); ++i) {
        if (pairs[i].first == 2 && pairs[i].second == "ENTITIES") { inEnt = true; continue; }
        if (!inEnt) continue;
        if (pairs[i].first == 0) {
            if (pairs[i].second == "ENDSEC") break;
            out.push_back({pairs[i].second, {}});
        } else if (!out.empty()) out.back().g.push_back(pairs[i]);
    }
    return out;
}

// Ölçüm sonucu (tek geometri: model ya da DXF).
struct DxfConstraintMeasure {
    double lenMax = 0;  std::string lenWhat;   // mesafe birimli kısıtlar, mm
    double angMax = 0;  std::string angWhat;   // açı kısıtları, radyan
    double angMm = 0;                          // açı × kol boyu, mm (uç kayması)
    double gapMax = 0;  std::string gapWhat;   // çakışık grup açıklığı, mm
    double solverMax = 0;                      // evalResiduals sert satırları (karışık birim)
    int measured = 0, skipped = 0;
};

struct DxfRoundTrip {
    bool structureOk = false, mappingOk = false, copyOk = false;
    std::string why;                           // eşleme / kopya hatası açıklaması
    int exported = 0, entities = 0, ellipses = 0;
    DxfConstraintMeasure model, dxf;
    double copyDiff = 0;                       // kopyanın (DXF'siz) ölçümü özgünden ne kadar farklı (kopya sağlamlık kontrolü)
    double geomDev = 0;                        // DXF geometrisinin model geometrisinden en büyük sapması (grip / yarıçap), mm
    double ellipseVertexMax = 0, ellipseChordMax = 0;
    bool ok(double tolAbs = 1e-6, double tolRel = 1e-9) const {
        return structureOk && mappingOk && copyOk &&
               dxf.lenMax <= model.lenMax + tolRel && dxf.lenMax <= tolAbs &&
               dxf.angMm <= model.angMm + tolRel && dxf.angMm <= tolAbs &&
               dxf.gapMax <= model.gapMax + tolRel && dxf.gapMax <= tolAbs &&
               ellipseVertexMax <= DxfExporter::kEllipseChordTol && ellipseChordMax <= DxfExporter::kEllipseChordTol;
    }
};

namespace dxfrt {
inline bool circleData(Shape* s, double& cx, double& cy, double& r) { return GeometricConstraints::getCircleData(s, cx, cy, r); }
inline bool grip(ShapeBox& b, Shape* s, ShapeType t, double& x, double& y) { return b.getGripPosition(s, t, x, y); }
inline std::string gcName(GeometricConstraintType t) {
    switch (t) {
        case GC_HORIZONTAL: return "Yatay"; case GC_VERTICAL: return "Dikey"; case GC_PARALLEL: return "Paralel";
        case GC_EQUAL_LENGTH: return "Eş Uzunluk"; case GC_TANGENT: return "Teğet"; case GC_LENGTH: return "Uzunluk";
        case GC_RADIUS: return "Yarıçap"; case GC_DISTANCE_H: return "Yatay mesafe"; case GC_DISTANCE_V: return "Dikey mesafe";
        case GC_DISTANCE_DIRECT: return "Mesafe"; case GC_ANGLE: return "Açı"; case GC_POINT_ON_SHAPE: return "Nokta Şekil Üzerinde";
        case GC_EQUAL_RADIUS: return "Eş Yarıçap"; case GC_CONCENTRIC: return "Eş Merkezli"; case GC_FIXED_POINT: return "Sabit Nokta";
        case GC_SYMMETRIC: return "Simetri";
    }
    return "?";
}
// Noktanın SONSUZ doğruya işaretli dik uzaklığı (ConstraintResiduals ile aynı yön kuralı); çökmüş çizgide noktaya uzaklık.
inline double signedPerp(double px, double py, const Line* l) {
    const double dx = l->x2 - l->x1, dy = l->y2 - l->y1, ll = std::hypot(dx, dy);
    return ll < 1e-6 ? std::hypot(px - l->x1, py - l->y1) : (px - l->x1) * (-(dy / ll)) + (py - l->y1) * (dx / ll);
}
// İki doğrultu arasındaki açının ±v (mod π) olmaktan sapması, radyan.
inline double angleDev(double rx, double ry, double ux, double uy, double vRad) {
    const double d = std::atan2(uy, ux) - std::atan2(ry, rx);
    return std::min(std::fabs(std::remainder(d - vRad, M_PI)), std::fabs(std::remainder(d + vRad, M_PI)));
}

// Çözücünün sert satırları (bağlı bileşen başına bir sistem; özgün hardResidualMax ile aynı kurulum).
inline double solverHardMax(ShapeBox& box) {
    std::set<Shape*> covered;
    double w = 0;
    for (Shape* s : box.shapes) {
        if (covered.count(s) || ConstraintSolver::channelCountFor(s) == 0) continue;
        ConstraintSystem sys;
        ConstraintSolver::buildUnknownVector(&box, s, nullptr, false, NONE, sys);
        for (Shape* t : sys.subgraphShapes) covered.insert(t);
        covered.insert(s);
        std::vector<double> F; std::vector<std::vector<Shape*>> deps; std::vector<char> soft;
        ConstraintSolver::evalResiduals(&box, sys, sys.x, F, &deps, &soft);
        for (size_t i = 0; i < F.size(); ++i) if (i >= soft.size() || !soft[i]) w = std::max(w, std::fabs(F[i]));
    }
    return w;
}

inline DxfConstraintMeasure measure(ShapeBox& box) {
    DxfConstraintMeasure m;
    auto len = [&](double v, const std::string& what) { v = std::fabs(v); ++m.measured; if (v > m.lenMax || !std::isfinite(v)) { m.lenMax = std::isfinite(v) ? v : 1e300; m.lenWhat = what; } };
    auto ang = [&](double rad, double lever, const std::string& what) {
        rad = std::fabs(rad); ++m.measured;
        if (!std::isfinite(rad)) rad = 1e300;
        if (rad > m.angMax) { m.angMax = rad; m.angWhat = what; }
        m.angMm = std::max(m.angMm, rad * std::max(lever, 1.0));
    };
    for (size_t gi = 0; gi < box.coincidentGroups.size(); ++gi) {
        const auto& g = box.coincidentGroups[gi];
        std::vector<std::pair<double, double>> ps;
        for (auto& mb : g.members) { double x, y; if (grip(box, mb.first, mb.second, x, y)) ps.push_back({x, y}); }
        double spread = 0;
        for (size_t i = 0; i < ps.size(); ++i) for (size_t j = i + 1; j < ps.size(); ++j)
            spread = std::max(spread, std::hypot(ps[i].first - ps[j].first, ps[i].second - ps[j].second));
        if (spread > m.gapMax) { m.gapMax = spread; m.gapWhat = "çakışık grup " + std::to_string(gi) + " (" + std::to_string(ps.size()) + " üye)"; }
        len(spread, "Çakışık grup " + std::to_string(gi));
        for (auto& p : ps) {
            if (g.pin == CMC_ORIGIN) len(std::hypot(p.first, p.second), "Çakışık→orijin grup " + std::to_string(gi));
            if (g.pin == CMC_AXIS_X) len(p.second, "Çakışık→X ekseni grup " + std::to_string(gi));
            if (g.pin == CMC_AXIS_Y) len(p.first, "Çakışık→Y ekseni grup " + std::to_string(gi));
        }
    }
    for (size_t gi = 0; gi < box.geometricConstraints.size(); ++gi) {
        const auto& gc = box.geometricConstraints[gi];
        const std::string what = gcName(gc.type) + " #" + std::to_string(gi);
        auto* A = dynamic_cast<Line*>(gc.shape);
        auto* B = dynamic_cast<Line*>(gc.shapeB);
        double acx, acy, ar, bcx, bcy, br;
        const bool aC = gc.shape && circleData(gc.shape, acx, acy, ar);
        const bool bC = gc.shapeB && circleData(gc.shapeB, bcx, bcy, br);
        switch (gc.type) {
            case GC_HORIZONTAL: if (A) len(A->y1 - A->y2, what); else ++m.skipped; break;
            case GC_VERTICAL:   if (A) len(A->x1 - A->x2, what); else ++m.skipped; break;
            case GC_PARALLEL:
                if (A && B) {
                    const double ax = A->x2 - A->x1, ay = A->y2 - A->y1, bx = B->x2 - B->x1, by = B->y2 - B->y1;
                    ang(std::atan2(std::fabs(ax * by - ay * bx), std::fabs(ax * bx + ay * by)),
                        std::max(std::hypot(ax, ay), std::hypot(bx, by)), what);
                } else ++m.skipped;
                break;
            case GC_EQUAL_LENGTH:
                if (A && B) len(std::hypot(A->x2 - A->x1, A->y2 - A->y1) - std::hypot(B->x2 - B->x1, B->y2 - B->y1), what); else ++m.skipped;
                break;
            case GC_EQUAL_RADIUS: if (aC && bC) len(ar - br, what); else ++m.skipped; break;
            case GC_CONCENTRIC:   if (aC && bC) len(std::hypot(acx - bcx, acy - bcy), what); else ++m.skipped; break;
            case GC_TANGENT:
                if (aC && bC) len(std::hypot(acx - bcx, acy - bcy) - (gc.sideSign < 0 ? std::fabs(ar - br) : ar + br), what);
                else if (aC && B) len(std::fabs(signedPerp(acx, acy, B)) - ar, what);
                else if (bC && A) len(std::fabs(signedPerp(bcx, bcy, A)) - br, what);
                else ++m.skipped;
                break;
            case GC_LENGTH: if (A) len(std::hypot(A->x2 - A->x1, A->y2 - A->y1) - gc.value, what); else ++m.skipped; break;
            case GC_RADIUS:
                if (auto* e = dynamic_cast<Ellipse*>(gc.shape)) {
                    if (gc.gripA == RX_POINT) len(e->rx - gc.value, what);
                    else if (gc.gripA == RY_POINT) len(e->ry - gc.value, what);
                    else ++m.skipped;
                } else if (aC) len(ar - gc.value, what); else ++m.skipped;
                break;
            case GC_FIXED_POINT: {
                double x, y;
                if (grip(box, gc.shape, gc.gripA, x, y)) len(std::hypot(x - gc.value, y - gc.valueY), what); else ++m.skipped;
                break;
            }
            case GC_SYMMETRIC: {
                double p1x, p1y, p2x, p2y, p0x = 0, p0y = 0, dx, dy;
                if (!gc.shapeB || !grip(box, gc.shape, gc.gripA, p1x, p1y) || !grip(box, gc.shapeB, gc.gripB, p2x, p2y)) { ++m.skipped; break; }
                if (auto* ax = dynamic_cast<Line*>(gc.axisShape)) {
                    p0x = ax->x1; p0y = ax->y1; dx = ax->x2 - ax->x1; dy = ax->y2 - ax->y1;
                    const double l = std::hypot(dx, dy);
                    if (l < 1e-9) { ++m.skipped; break; }
                    dx /= l; dy /= l;
                } else if (gc.axisRef == CMC_AXIS_Y) { dx = 0; dy = 1; }
                else if (gc.axisRef == CMC_AXIS_X) { dx = 1; dy = 0; }
                else { ++m.skipped; break; }
                const double nx = -dy, ny = dx;
                len(0.5 * (((p1x - p0x) * nx + (p1y - p0y) * ny) + ((p2x - p0x) * nx + (p2y - p0y) * ny)), what + " (orta nokta eksende)");
                len((p2x - p1x) * dx + (p2y - p1y) * dy, what + " (eksene dik)");
                break;
            }
            case GC_DISTANCE_H: case GC_DISTANCE_V: {
                double ax, ay, bx, by;
                if (!grip(box, gc.shape, gc.gripA, ax, ay)) { ++m.skipped; break; }
                if (gc.shapeB) { if (!grip(box, gc.shapeB, gc.gripB, bx, by)) { ++m.skipped; break; } }
                else if (gc.axisRef == CMC_AXIS_X) { bx = ax; by = 0; }
                else if (gc.axisRef == CMC_AXIS_Y) { bx = 0; by = ay; }
                else { bx = 0; by = 0; }
                const double diff = gc.type == GC_DISTANCE_H ? ax - bx : ay - by;
                len(gc.sideSign != 0 ? gc.sideSign * diff - gc.value : std::fabs(diff) - gc.value, what);
                break;
            }
            case GC_DISTANCE_DIRECT: {
                double ax, ay, bx, by;
                if (!grip(box, gc.shape, gc.gripA, ax, ay)) { ++m.skipped; break; }
                if (B && gc.gripB == NONE) {
                    const double d = signedPerp(ax, ay, B);
                    len(gc.sideSign != 0 ? gc.sideSign * d - gc.value : std::fabs(d) - gc.value, what + " (noktadan doğruya)");
                    break;
                }
                if (gc.shapeB) { if (!grip(box, gc.shapeB, gc.gripB, bx, by)) { ++m.skipped; break; } }
                else if (gc.axisRef == CMC_AXIS_X) { bx = ax; by = 0; }
                else if (gc.axisRef == CMC_AXIS_Y) { bx = 0; by = ay; }
                else { bx = 0; by = 0; }
                if (gc.sideSign != 0 && !gc.shapeB && (gc.axisRef == CMC_AXIS_X || gc.axisRef == CMC_AXIS_Y))
                    len(gc.sideSign * (gc.axisRef == CMC_AXIS_X ? ay - by : ax - bx) - gc.value, what);
                else len(std::hypot(ax - bx, ay - by) - gc.value, what);
                break;
            }
            case GC_POINT_ON_SHAPE: {
                double px, py;
                if (!gc.shapeB || !grip(box, gc.shape, gc.gripA, px, py)) { ++m.skipped; break; }
                if (bC) len(std::hypot(px - bcx, py - bcy) - br, what + " (çember)");
                else if (B) len(signedPerp(px, py, B), what + " (sonsuz doğru)");
                else ++m.skipped;
                break;
            }
            case GC_ANGLE: {
                const double v = gc.value * M_PI / 180.0;
                if (!gc.shapeB && gc.axisRef == CMC_GRIP) {
                    if (auto* a = dynamic_cast<Arc*>(gc.shape)) ang(a->getSweepAngle() - v, a->getRadius(), what + " (yayın kendi açısı)");
                    else ++m.skipped;
                    break;
                }
                if (!A) { ++m.skipped; break; }
                const double ux = A->x2 - A->x1, uy = A->y2 - A->y1;
                if (B) {
                    const double wx = B->x2 - B->x1, wy = B->y2 - B->y1;
                    ang(angleDev(ux, uy, wx, wy, v), std::max(std::hypot(ux, uy), std::hypot(wx, wy)), what + " (çizgi–çizgi)");
                } else if (gc.axisRef == CMC_AXIS_X) ang(angleDev(1, 0, ux, uy, v), std::hypot(ux, uy), what + " (X eksenine)");
                else if (gc.axisRef == CMC_AXIS_Y) ang(angleDev(0, 1, ux, uy, v), std::hypot(ux, uy), what + " (Y eksenine)");
                else ++m.skipped;
                break;
            }
        }
    }
    m.solverMax = solverHardMax(box);
    return m;
}

// Kopyadaki şekli özgündekiyle bit bit eşitle (kayıt dosyası yayı uçlardan yeniden kurar: yarıçap/açı ulp kayabilir).
inline void syncShape(Shape* src, Shape* dst) {
    if (auto* l = dynamic_cast<Line*>(src)) {
        auto* d = static_cast<Line*>(dst);
        d->updateGrip(START_POINT, l->x1, l->y1); d->updateGrip(END_POINT, l->x2, l->y2);
    } else if (auto* a = dynamic_cast<Arc*>(src)) {
        auto* d = static_cast<Arc*>(dst);
        d->updateFromGrip(CENTER_POINT_ARC, a->getCenterX(), a->getCenterY(), 0, 0);
        d->setRadiusKeepingAngles(a->getRadius());
        d->setStartAngleKeepingSweep(a->getStartAngle());
        d->setSweepAngleKeepingStart(a->getSweepAngle());
    } else if (auto* r = dynamic_cast<Ring*>(src)) {
        auto* d = static_cast<Ring*>(dst);
        d->updateFromGrip(CENTER_POINT_RING, r->x, r->y, 0, 0); d->setRadiusKeepingCenter(r->radius);
    } else if (auto* p = dynamic_cast<Point*>(src)) {
        static_cast<Point*>(dst)->updateFromGrip(BODY_POINT, p->x, p->y, 0, 0);
    } else if (auto* e = dynamic_cast<Ellipse*>(src)) {
        auto* d = static_cast<Ellipse*>(dst);
        d->cx = e->cx; d->cy = e->cy; d->rx = e->rx; d->ry = e->ry;
    }
}
inline bool sameKind(Shape* a, Shape* b) {
    return (dynamic_cast<Line*>(a) != nullptr) == (dynamic_cast<Line*>(b) != nullptr) &&
           (dynamic_cast<Arc*>(a) != nullptr) == (dynamic_cast<Arc*>(b) != nullptr) &&
           (dynamic_cast<Ring*>(a) != nullptr) == (dynamic_cast<Ring*>(b) != nullptr) &&
           (dynamic_cast<Point*>(a) != nullptr) == (dynamic_cast<Point*>(b) != nullptr) &&
           (dynamic_cast<Ellipse*>(a) != nullptr) == (dynamic_cast<Ellipse*>(b) != nullptr);
}
// Grip'lerin ve yarıçapın iki şekil arasındaki en büyük farkı.
inline double shapeDev(ShapeBox& ba, Shape* a, ShapeBox& bb, Shape* b) {
    double w = 0;
    for (ShapeType t : {START_POINT, END_POINT, CENTER_POINT_ARC, CENTER_POINT_RING, BODY_POINT}) {
        double x1, y1, x2, y2;
        if (grip(ba, a, t, x1, y1) && grip(bb, b, t, x2, y2)) w = std::max(w, std::hypot(x1 - x2, y1 - y2));
    }
    double c1, d1, r1, c2, d2, r2;
    if (circleData(a, c1, d1, r1) && circleData(b, c2, d2, r2)) w = std::max(w, std::fabs(r1 - r2));
    return w;
}
}  // namespace dxfrt

// Sahneyi DEĞİŞTİRMEZ (yalnız kopyada çalışır).
static DxfRoundTrip dxfRoundTripCheck(ShapeBox& box) {
    using namespace dxfrt;
    DxfRoundTrip R;
    const std::string dxfText = DxfExporter::toDxf(&box);
    std::vector<DxfEnt> ents = parseEntities(dxfText, &R.structureOk);
    R.model = measure(box);

    ShapeBox cp;
    R.copyOk = cp.load(box.save(), false) && cp.shapes.size() == box.shapes.size() &&
               cp.geometricConstraints.size() == box.geometricConstraints.size() &&
               cp.coincidentGroups.size() == box.coincidentGroups.size();
    if (!R.copyOk) { R.why = "kopya kurulamadı (şekil/kısıt sayısı farklı)"; return R; }
    for (size_t i = 0; i < box.shapes.size(); ++i) {
        if (!sameKind(box.shapes[i], cp.shapes[i])) { R.copyOk = false; R.why = "kopyada şekil türü farklı #" + std::to_string(i); return R; }
        syncShape(box.shapes[i], cp.shapes[i]);
    }
    {   // kopya sağlamlığı: DXF'siz kopyanın ölçümü özgünle aynı olmalı
        const DxfConstraintMeasure c = measure(cp);
        R.copyDiff = std::max({std::fabs(c.lenMax - R.model.lenMax), std::fabs(c.angMm - R.model.angMm),
                               std::fabs(c.gapMax - R.model.gapMax), std::fabs(c.solverMax - R.model.solverMax)});
        if (R.copyDiff > 1e-12) { R.copyOk = false; R.why = "kopyanın ölçümü özgünden farklı: " + std::to_string(R.copyDiff); }
    }

    std::set<const Shape*> derived;   // exporter'ın kuralı: kesişimden türetilen noktalar yazılmaz
    for (const auto& rec : box.intersectionRecords) for (const Point* p : rec.resultPoints) derived.insert(p);
    R.entities = (int)ents.size();
    size_t k = 0;
    R.mappingOk = R.structureOk;
    auto fail = [&](const std::string& w) { if (R.mappingOk) R.why = w; R.mappingOk = false; };
    for (size_t i = 0; i < box.shapes.size() && R.mappingOk; ++i) {
        Shape* s = box.shapes[i];
        if (!s || s->isConstruction) continue;
        if (dynamic_cast<Point*>(s) && derived.count(s)) continue;
        if (!dynamic_cast<Line*>(s) && !dynamic_cast<Arc*>(s) && !dynamic_cast<Ring*>(s) && !dynamic_cast<Ellipse*>(s) && !dynamic_cast<Point*>(s)) continue;
        ++R.exported;
        if (k >= ents.size()) { fail("DXF'te varlık eksik (şekil #" + std::to_string(i) + ")"); break; }
        const DxfEnt& e = ents[k++];
        Shape* d = cp.shapes[i];
        const std::string tag = " (şekil #" + std::to_string(i) + ", varlık " + e.type + ")";
        if (auto* l = dynamic_cast<Line*>(s)) {
            if (e.type != "LINE") { fail("tür uyuşmazlığı: çizgi beklendi" + tag); break; }
            auto* dl = static_cast<Line*>(d);
            dl->updateGrip(START_POINT, gval(e, 10), gval(e, 20));
            dl->updateGrip(END_POINT, gval(e, 11), gval(e, 21));
            (void)l;
        } else if (auto* a = dynamic_cast<Arc*>(s)) {
            const IntersectionData id = a->getIntersectionData();
            const bool full = std::fabs(id.arc.sweepAngle) >= 2 * M_PI - 1e-12;   // exporter'ın kuralı
            auto* da = static_cast<Arc*>(d);
            if (full) {
                if (e.type != "CIRCLE") { fail("tür uyuşmazlığı: tam yay → CIRCLE beklendi" + tag); break; }
                da->updateFromGrip(CENTER_POINT_ARC, gval(e, 10), gval(e, 20), 0, 0);
                da->setRadiusKeepingAngles(gval(e, 40));
            } else {
                if (e.type != "ARC") { fail("tür uyuşmazlığı: yay beklendi" + tag); break; }
                const double a0 = gval(e, 50), a1 = gval(e, 51);
                double swDeg = a1 - a0; if (swDeg < 0) swDeg += 360.0;
                double sa, sw;
                if (id.arc.sweepAngle >= 0) { sa = a0 * M_PI / 180.0; sw = swDeg * M_PI / 180.0; }
                else                        { sa = a1 * M_PI / 180.0; sw = -swDeg * M_PI / 180.0; }   // CW saklanmış: uçlar yer değiştirir
                da->updateFromGrip(CENTER_POINT_ARC, gval(e, 10), gval(e, 20), 0, 0);
                da->setRadiusKeepingAngles(gval(e, 40));
                da->setStartAngleKeepingSweep(sa);
                da->setSweepAngleKeepingStart(sw);
            }
        } else if (dynamic_cast<Ring*>(s)) {
            if (e.type != "CIRCLE") { fail("tür uyuşmazlığı: daire beklendi" + tag); break; }
            auto* dr = static_cast<Ring*>(d);
            dr->updateFromGrip(CENTER_POINT_RING, gval(e, 10), gval(e, 20), 0, 0);
            dr->setRadiusKeepingCenter(gval(e, 40));
        } else if (auto* el = dynamic_cast<Ellipse*>(s)) {
            if (e.type != "POLYLINE") { fail("tür uyuşmazlığı: elips → POLYLINE beklendi" + tag); break; }
            ++R.ellipses;
            std::vector<std::pair<double, double>> v;
            while (k < ents.size() && ents[k].type == "VERTEX") { v.push_back({gval(ents[k], 10), gval(ents[k], 20)}); ++k; }
            if (k >= ents.size() || ents[k].type != "SEQEND" || v.size() < 3) { fail("elips çokluçizgisi bozuk" + tag); break; }
            ++k;
            for (size_t q = 0; q < v.size(); ++q) {   // köşenin elipse uzaklığı ≈ |F| / |∇F|
                const double x = v[q].first - el->cx, y = v[q].second - el->cy;
                const double F = x * x / (el->rx * el->rx) + y * y / (el->ry * el->ry) - 1.0;
                const double gx = 2 * x / (el->rx * el->rx), gy = 2 * y / (el->ry * el->ry);
                R.ellipseVertexMax = std::max(R.ellipseVertexMax, std::fabs(F) / std::max(std::hypot(gx, gy), 1e-300));
                const auto p = v[q], n = v[(q + 1) % v.size()];   // kirişin elipsten en büyük uzaklığı (parametre ortaları)
                const double tp = std::atan2((p.second - el->cy) / el->ry, (p.first - el->cx) / el->rx);
                double tq = std::atan2((n.second - el->cy) / el->ry, (n.first - el->cx) / el->rx);
                if (tq < tp) tq += 2 * M_PI;
                for (int j = 1; j < 8; ++j) {
                    const double t = tp + (tq - tp) * j / 8, f = (double)j / 8;
                    R.ellipseChordMax = std::max(R.ellipseChordMax,
                        std::hypot(el->cx + el->rx * std::cos(t) - (p.first + (n.first - p.first) * f),
                                   el->cy + el->ry * std::sin(t) - (p.second + (n.second - p.second) * f)));
                }
            }
        } else if (dynamic_cast<Point*>(s)) {
            if (e.type != "POINT") { fail("tür uyuşmazlığı: nokta beklendi" + tag); break; }
            static_cast<Point*>(d)->updateFromGrip(BODY_POINT, gval(e, 10), gval(e, 20), 0, 0);
        }
        R.geomDev = std::max(R.geomDev, shapeDev(box, s, cp, d));
    }
    if (R.mappingOk && k != ents.size()) fail("DXF'te fazladan varlık: " + std::to_string(ents.size() - k));
    if (!R.mappingOk) return R;
    R.dxf = measure(cp);
    return R;
}

// Sonucu tek satır basar ([DXF] — rapor tablosu bu satırlardan çıkar) ve check() satırları üretir.
static DxfRoundTrip dxfRoundTripAssert(ShapeBox& box, const std::string& tag, double tolAbs = 1e-6) {
    // SS_DUMP_SCENES_DIR=<dizin>: her çizimin sahnesini <dizin>/<etiket>.json olarak yazar (emülatöre yükleyip
    // ekran görüntüsü almak için; README görselleri 2026-12-12). Etiketteki boşluk/özel karakter → '_'.
    if (const char* dir = getenv("SS_DUMP_SCENES_DIR")) {
        std::string name;
        for (unsigned char c : tag) name += (std::isalnum(c) || c == '-' || c == '_') ? (char)c : '_';
        if (FILE* fp = fopen((std::string(dir) + "/" + name + ".json").c_str(), "w")) {
            const std::string js = box.save(); fwrite(js.data(), 1, js.size(), fp); fclose(fp);
        }
    }
    DxfRoundTrip R = dxfRoundTripCheck(box);
    printf("  [DXF] %s: %d şekil → %d varlık, %d kısıt ölçümü (atlanan %d) | uzunluk DXF %.2e / model %.2e mm | "
           "açı DXF %.2e / model %.2e rad (uç %.2e / %.2e mm) | çakışık açıklık DXF %.2e / model %.2e mm | "
           "çözücü satırı DXF %.2e / model %.2e | geometri sapması %.2e mm%s\n",
           tag.c_str(), R.exported, R.entities, R.dxf.measured, R.dxf.skipped, R.dxf.lenMax, R.model.lenMax,
           R.dxf.angMax, R.model.angMax, R.dxf.angMm, R.model.angMm, R.dxf.gapMax, R.model.gapMax,
           R.dxf.solverMax, R.model.solverMax, R.geomDev, R.why.empty() ? "" : (" | " + R.why).c_str());
    if (R.ellipses) printf("  [DXF] %s: %d elips, köşe uzaklığı %.2e, kiriş hatası %.2e mm\n", tag.c_str(), R.ellipses, R.ellipseVertexMax, R.ellipseChordMax);
    if (R.dxf.lenMax > R.model.lenMax + 1e-12) printf("  [DXF] %s: en kötü uzunluk artığı (DXF): %s\n", tag.c_str(), R.dxf.lenWhat.c_str());
    check(R.structureOk && R.copyOk && R.mappingOk, "DXF " + tag + ": yapı, kopya ve şekil↔varlık eşlemesi tam" + (R.why.empty() ? "" : " — " + R.why));
    if (!(R.structureOk && R.copyOk && R.mappingOk)) return R;
    char b[256];
    snprintf(b, sizeof b, ": mesafe birimli kısıtlar DXF'te %.2e ≤ model %.2e + 1e-9 ve ≤ %.0e mm (%s)", R.dxf.lenMax, R.model.lenMax, tolAbs, R.dxf.lenWhat.c_str());
    check(R.dxf.lenMax <= R.model.lenMax + 1e-9 && R.dxf.lenMax <= tolAbs, "DXF " + tag + b);
    snprintf(b, sizeof b, ": açı kısıtları DXF'te uç kayması %.2e ≤ model %.2e + 1e-9 ve ≤ %.0e mm (%s)", R.dxf.angMm, R.model.angMm, tolAbs, R.dxf.angWhat.c_str());
    check(R.dxf.angMm <= R.model.angMm + 1e-9 && R.dxf.angMm <= tolAbs, "DXF " + tag + b);
    snprintf(b, sizeof b, ": çakışık grup açıklığı DXF'te %.2e ≤ model %.2e + 1e-9 ve ≤ %.0e mm", R.dxf.gapMax, R.model.gapMax, tolAbs);
    check(R.dxf.gapMax <= R.model.gapMax + 1e-9 && R.dxf.gapMax <= tolAbs, "DXF " + tag + b);
    if (R.ellipses)
        check(R.ellipseVertexMax <= DxfExporter::kEllipseChordTol && R.ellipseChordMax <= DxfExporter::kEllipseChordTol,
              "DXF " + tag + ": elips çokluçizgisi köşe ve kiriş hatası ≤ kEllipseChordTol");
    return R;
}
