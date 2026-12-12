#include "ScaleTool.h"
#include "../ShapeBox.h"
#include "../constraints/solver/ConstraintSolver.h"
#include <set>
#include <cmath>
#include <algorithm>
#include "../utils/Lang.h"

// Offset/Mirror/Array/Rotate gibi bağımsız bir kopya oluşturur, orijinale
// dokunmaz, kısıtlama eklemez. Üniform ölçek (factor>0) de yönelim-koruyan bir
// dönüşüm — Mirror'daki gibi bir ters çevirme sorunu YOK.
bool ScaleTool::scaleAt(ShapeBox* box, Shape* target, double pivotX, double pivotY, double factor) {
    if (!box || !target) return false;
    if (factor <= 1e-6) {
        box->reportConstraintConflict(TR("Ölçek katsayısı sıfır ya da negatif olamaz.", "The scale factor cannot be zero or negative."));
        return false;
    }

    auto scale = [&](double qx, double qy, double& outX, double& outY) {
        outX = (pivotX + (qx - pivotX) * factor);
        outY = (pivotY + (qy - pivotY) * factor);
    };

    if (auto* p = dynamic_cast<Point*>(target)) {
        double nx, ny;
        scale(p->x, p->y, nx, ny);
        if (!box->create_point(nx, ny, p->r, p->g, p->b, p->size)) return false;
    } else if (auto* line = dynamic_cast<Line*>(target)) {
        double nx1, ny1, nx2, ny2;
        scale(line->x1, line->y1, nx1, ny1);
        scale(line->x2, line->y2, nx2, ny2);
        if (!box->create_line(nx1, ny1, nx2, ny2, line->thickness, line->r, line->g, line->b)) return false;
    } else if (auto* arc = dynamic_cast<Arc*>(target)) {
        double ncx, ncy, nsx, nsy, nex, ney;
        scale(arc->getCenterX(), arc->getCenterY(), ncx, ncy);
        scale(arc->body->getStartX(), arc->body->getStartY(), nsx, nsy);
        scale(arc->body->getEndX(), arc->body->getEndY(), nex, ney);
        if (!box->create_arc(ncx, ncy, nsx, nsy, nex, ney,
                             arc->getThickness(), arc->getR(), arc->getG(), arc->getB())) return false;
    } else if (auto* ring = dynamic_cast<Ring*>(target)) {
        double ncx, ncy;
        scale(ring->x, ring->y, ncx, ncy);
        if (!box->create_ring(ncx, ncy, ring->radius * factor, ring->thickness, ring->segments,
                              ring->r, ring->g, ring->b)) return false;
    } else {
        box->reportConstraintConflict(TR("Ölçekleme yalnızca nokta, çizgi, yay ve halka için yapılabilir.", "Scale works only on points, lines, arcs and circles."));
        return false;
    }

    // Kopya, kaynağın YARDIMCI (construction) bayrağını taşır (2026-11-05, emülatörde
    // görüldü: aynalanan yardımcı omurga NORMAL çizgiye dönüşüp profile karışıyordu).
    box->shapes.back()->isConstruction = target->isConstruction;
    box->points.clear();
    box->bodies.clear();
    for (auto* s : box->shapes) s->getSubShapes(box->points, box->bodies);
    box->pushState();
    return true;
}

bool ScaleTool::scaleProfileInPlace(ShapeBox* box, Shape* target, double pivotX, double pivotY, double factor) {
    if (!box || !target) return false;
    if (!(factor > 1e-6) || !std::isfinite(factor)) {
        box->reportConstraintConflict(TR("Ölçek katsayısı sıfır ya da negatif olamaz.", "The scale factor cannot be zero or negative."));
        return false;
    }

    // 1. Profil: hedefin kısıtlarla bağlı olduğu bütün şekiller.
    std::vector<Shape*> sub;
    ConstraintSolver::collectSubgraph(box, target, sub);
    if (std::find(sub.begin(), sub.end(), target) == sub.end()) sub.push_back(target);
    std::set<Shape*> inSub(sub.begin(), sub.end());
    const std::vector<double> before = ConstraintSolver::snapshotSubgraph(sub);
    const std::vector<GeometricConstraint> savedConstraints = box->geometricConstraints;

    // 2. Geometri: pivot etrafında. Kanal düzeni snapshotSubgraph ile AYNI
    //    (Line x1,y1,x2,y2 · Arc cx,cy,r[,başlangıç,süpürme] · Ring cx,cy,r · Point x,y ·
    //    Ellipse cx,cy,rx,ry); konum kanalları pivot etrafında, boy kanalları ×factor,
    //    açılar olduğu gibi.
    //    (cx, cy) etrafında ölçekleme: konum → c + (p − c)·factor.
    auto scaledAbout = [&](double cx, double cy) {
        std::vector<double> after = before;
        size_t k = 0;
        for (Shape* s : sub) {
            const int n = ConstraintSolver::channelCountFor(s);
            auto pos = [&](size_t i) {
                after[i]     = cx + (before[i]     - cx) * factor;
                after[i + 1] = cy + (before[i + 1] - cy) * factor;
            };
            if (dynamic_cast<Line*>(s))             { pos(k); pos(k + 2); }
            else if (dynamic_cast<Point*>(s))       { pos(k); }
            else if (dynamic_cast<Ellipse*>(s))     { pos(k); after[k + 2] *= factor; after[k + 3] *= factor; }
            else if (n >= 3)                        { pos(k); after[k + 2] *= factor; }   // Arc / Ring
            k += (size_t)n;
        }
        return after;
    };

    // 3. Ölçü değerleri. Pivot etrafında ölçekleme = orijin etrafında ölçekleme + öteleme.
    //    Orijin etrafında ölçeklemede iki nokta arası, eksene ve orijine olan bütün
    //    mesafeler (işaretleri dahil) TAM `factor` katına çıkar; eksene bağlı noktalar
    //    eksende kalır. Değerler bu yüzden ×factor; kalan tek fark ötelemedir ve eksene/
    //    orijine bağlı profilde onu aşağıdaki çözüm kapatır.
    for (auto& gc : box->geometricConstraints) {
        if (!gc.shape || !inSub.count(gc.shape)) continue;
        if (gc.shapeB && !inSub.count(gc.shapeB)) continue;
        switch (gc.type) {
            case GC_LENGTH: case GC_RADIUS:
            case GC_DISTANCE_H: case GC_DISTANCE_V: case GC_DISTANCE_DIRECT:
                gc.value *= factor;
                break;
            case GC_FIXED_POINT:
                gc.value *= factor;
                gc.valueY *= factor;
                break;
            default:
                break;
        }
        // Kullanıcının sürüklediği etiket ofseti dünya birimindeyse o da ölçeklenir
        // (yarıçapta ofset bir AÇIDIR — dokunulmaz).
        if (gc.labelOffsetCustom && gc.type != GC_RADIUS) gc.labelOffset *= factor;
    }

    // 4. Öteleme. Orijin etrafında ölçeklenmiş profil (yukarıdaki değerlerle) bütün kısıtları TAM sağlar;
    //    pivot etrafındaki = o + öteleme pivot·(1 − factor). Eksen/orijin bağları ötelemeyi eksen eksen yasaklar,
    //    alt-grafın iç kısıtları ötelemeden etkilenmez → aday ötelemeler pivot·(1−f)'nin bileşenleri: (x,y), (x,0),
    //    (0,y), (0,0); tutarlı olan İLKİ alınır (pivot kısıtların izin verdiği ölçüde yerinde kalır). Eskiden
    //    yalnız ilki kurulup çözücüye bırakılıyordu: Y eksenine pinli köşede çözücü ötelemek yerine profili GERİ
    //    GERİYORDU (dikdörtgen x'te hiç ölçeklenmiyordu) ve serbest y'de yola bağlı ~6e-4 kayma bırakıyordu —
    //    aynalı sahne farklı sonuç veriyordu (metamorfik tohum 66, 2026-12-02). Hiçbiri tutarlı değilse eski yol.
    {
        const double cand[4][2] = {{pivotX, pivotY}, {pivotX, 0.0}, {0.0, pivotY}, {0.0, 0.0}};
        bool placed = false;
        for (const auto& c : cand) {
            ConstraintSolver::restoreSubgraph(sub, scaledAbout(c[0], c[1]));
            if (ConstraintSolver::isSubgraphConsistent(box, target)) { placed = true; break; }
        }
        if (!placed) ConstraintSolver::restoreSubgraph(sub, scaledAbout(pivotX, pivotY));
    }

    // 5. Çöz (tutarlı adayda yalnız cila; değilse eski yol).
    if (!ConstraintSolver::solveAndCommitOrReject(box, target, nullptr, false, NONE,
            TR("Profil bu pivotla ölçeklenemiyor; kısıtlamalarla çelişiyor.", "The profile cannot be scaled about this pivot; it conflicts with constraints."))) {
        box->geometricConstraints = savedConstraints;
        ConstraintSolver::restoreSubgraph(sub, before);
        return false;
    }
    ConstraintSolver::updateFullyConstrainedFlags(box);
    box->points.clear();
    box->bodies.clear();
    for (auto* s : box->shapes) s->getSubShapes(box->points, box->bodies);
    box->pushState();
    return true;
}
