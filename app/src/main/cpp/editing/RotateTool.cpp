#include "RotateTool.h"
#include "MirrorTool.h"
#include "ArrayTool.h"
#include "../constraints/types/AngleConstraint.h"
#include "../constraints/solver/ConstraintSolver.h"
#include <algorithm>
#include "../ShapeBox.h"
#include <cmath>
#include <string>
#include <vector>
#include "../utils/Lang.h"

// Döndürülen grip'ler: her biri için pivottan bir "yarıçap omurgası" kurulur (bkz.
// linkPolar). Halka/yayın yarıçapı grip değil, ayrıca Eş Yarıçap alır. Yayda uçlar
// bağlanmaz — Dizi/Aynala'daki BİLİNEN SINIR (sürüklemede donuk süpürme, bkz.
// MirrorTool.cpp linkMirrorCopy).
static std::vector<ShapeType> polarGrips(Shape* s) {
    if (dynamic_cast<Point*>(s)) return {BODY_POINT};
    if (dynamic_cast<Line*>(s))  return {START_POINT, END_POINT};
    if (dynamic_cast<Arc*>(s))   return {CENTER_POINT_ARC};
    if (dynamic_cast<Ring*>(s))  return {CENTER_POINT_RING};
    return {};
}

// Pivotun sahnedeki karşılığı: dokunulan bir grip, orijin ya da (ikisi de yoksa) pivotta
// açılan YARDIMCI bir nokta. Omurgaların başlangıçları buna çakışık bağlanır, böylece
// pivotu taşıyan şey (ör. eş merkezli flanşın merkezi) bütün diziyi taşır.
struct PivotAnchor {
    Shape* shape = nullptr;          // nullptr → orijin
    ShapeType grip = NONE;
};

// Orijin pivotunda ilk bağlanan grip orijine Çakışık yapılır (bir çözüm); sonrakiler aynı gruba
// çözmeden eklenir (kopyalar zaten tam yerinde — bkz. rotateAt sonundaki tek çözüm).
static bool linkToPivot(ShapeBox* box, Shape* s, ShapeType g, PivotAnchor& pv) {
    if (pv.shape) return box->linkCoincident(s, g, pv.shape, pv.grip);
    if (!box->addCoincidentToAxis(CMC_ORIGIN, s, g)) return false;
    pv.shape = s; pv.grip = g;
    return true;
}

// Dairesel dizinin örneklerini CANLI bağlar. Kullanıcı kararı (2026-11-07, 8. teknik
// resim — 6 delikli flanş): *"Dairesel dizi"* — Döndür kopyası bağımsızdı, 6 deliği tam
// kısıtlamak delik başına ~7 elle işlem istiyordu. Dizi/Aynala'daki kararla tutarlı.
//
// Yeni tip kısıt eklemeden, mevcut kısıtlarla: her grip için örnek k'nın grip'ine
// pivottan bir YARDIMCI omurga s_k (başı pivota, ucu grip'e çakışık). k ≥ 1 için
// Eş Uzunluk(s_0, s_k) + Açı(s_{k-1}, s_k) = adım. Açı kısıtı YÖNLÜ (s_k = s_{k-1}'in
// +adım kadar döndürülmüşü) — kopyalar katlanamaz. Halka/yayda + Eş Yarıçap.
// Orijinal tam kısıtlıysa kopyalar da tam kısıtlı doğar; PCD'yi, deliğin yarıçapını ya da
// pivotu düzenlemek bütün diziyi taşır.
//
// BİLİNEN SINIR: adım her omurga çiftinde AYRI bir açı ölçüsü — adımı değiştirmek için
// diziyi yeniden kurmak gerekir (Dizi'deki Paralel + Eş Uzunluk karşılığı "eş açı"
// kısıtı yok).
//
// Pivotta duran grip'in (ör. kendi ucu etrafında döndürülen çizgi) omurgası olmaz,
// kopyadaki karşılığı pivota çakışık bağlanır.
static bool linkPolar(ShapeBox* box, const std::vector<Shape*>& inst, const std::vector<ShapeType>& grips,
                      PivotAnchor& pv, bool& stepLabelShown, double pivotX, double pivotY, double stepDeg, double eps,
                      std::vector<Shape*>& spines) {
    double stepNorm = std::fmod(stepDeg, 360.0);   // Açı kısıtı [0°, 360°) bekliyor
    if (stepNorm < 0) stepNorm += 360.0;
    for (ShapeType g : grips) {
        double gx, gy;
        if (!box->getGripPosition(inst[0], g, gx, gy)) return false;
        if (std::hypot(gx - pivotX, gy - pivotY) <= eps) {
            for (size_t k = 1; k < inst.size(); ++k)
                if (!linkToPivot(box, inst[k], g, pv)) return false;
            continue;
        }
        Line* prev = nullptr;
        Line* first = nullptr;
        for (size_t k = 0; k < inst.size(); ++k) {
            double bx, by;
            if (!box->getGripPosition(inst[k], g, bx, by)) return false;
            Line* sp = box->create_line(pivotX, pivotY, bx, by, 1.0, 0.7, 0.7, 0.7);
            if (!sp) return false;
            sp->isConstruction = true;
            spines.push_back(sp);
            if (!linkToPivot(box, sp, START_POINT, pv) ||
                !box->linkCoincident(sp, END_POINT, inst[k], g)) return false;
            if (!first) {
                first = sp;
            } else {
                // Görünen tek şey dizinin İLK adım açısı. Öteki adım açıları ve omurga Eş Uzunluk
                // simgeleri gizli doğar (Kısıtlama Listesi'nden açılabilir): 12 dişli çarkta
                // merkezde 24 "30" etiketi üst üste biniyordu (26. teknik resim, kullanıcı kararı).
                if (!box->addEqualLength(first, sp, false)) return false;
                box->geometricConstraints.back().hidden = true;
                if (!AngleConstraint::addLineLineAngleDeferred(box, prev, sp, stepNorm)) return false;
                if (stepLabelShown) box->geometricConstraints.back().hidden = true;
                stepLabelShown = true;
            }
            prev = sp;
        }
    }
    for (size_t k = 1; k < inst.size(); ++k)
        if (dynamic_cast<Ring*>(inst[0]) || dynamic_cast<Arc*>(inst[0]))
            box->geometricConstraints.push_back({GC_EQUAL_RADIUS, inst[0], inst[k]});   // çözüm rotateAt sonunda
    return true;
}

// Dönme yönelim-KORUYAN bir dönüşüm (Dizi'deki öteleme gibi) — Mirror'daki CCW/CW ters
// çevirme sorunu YOK, yay uçları AYNI sırada döndürülebilir.
//
// target kapalı bir profilin parçasıysa (bkz. ArrayTool::closedProfile) BÜTÜN profil döner
// (kullanıcı isteği 2026-11-10, 19. teknik resim — radyal kanallı disk: kanal 4 parça, her
// biri ayrı döndürülünce 4 işlem ve kopya yaylar eksik kısıtlı kalıyordu). Dizi'deki kurallar:
// kopya içi eklemler Çakışık (+ orijinalde varsa Teğet) — yay uçları ancak böyle kapanır;
// yaya teğet bağlanan çizgi ucuna omurga konmaz (aynı ucu iki kez belirler, sürüklemede ret).
static Shape* rotatedCopy(ShapeBox* box, Shape* target, double pivotX, double pivotY, double rad) {
    const double c = std::cos(rad), s = std::sin(rad);
    auto rotate = [&](double qx, double qy, double& outX, double& outY) {
        double dx = qx - pivotX, dy = qy - pivotY;
        outX = (pivotX + dx * c - dy * s);
        outY = (pivotY + dx * s + dy * c);
    };
    Shape* made = nullptr;
    if (auto* p = dynamic_cast<Point*>(target)) {
        double nx, ny;
        rotate(p->x, p->y, nx, ny);
        made = box->create_point(nx, ny, p->r, p->g, p->b, p->size);
    } else if (auto* line = dynamic_cast<Line*>(target)) {
        double nx1, ny1, nx2, ny2;
        rotate(line->x1, line->y1, nx1, ny1);
        rotate(line->x2, line->y2, nx2, ny2);
        made = box->create_line(nx1, ny1, nx2, ny2, line->thickness, line->r, line->g, line->b);
    } else if (auto* arc = dynamic_cast<Arc*>(target)) {
        double ncx, ncy, nsx, nsy, nex, ney;
        rotate(arc->getCenterX(), arc->getCenterY(), ncx, ncy);
        rotate(arc->body->getStartX(), arc->body->getStartY(), nsx, nsy);
        rotate(arc->body->getEndX(), arc->body->getEndY(), nex, ney);
        made = box->create_arc(ncx, ncy, nsx, nsy, nex, ney,
                               arc->getThickness(), arc->getR(), arc->getG(), arc->getB());
    } else if (auto* ring = dynamic_cast<Ring*>(target)) {
        double ncx, ncy;
        rotate(ring->x, ring->y, ncx, ncy);
        made = box->create_ring(ncx, ncy, ring->radius, ring->thickness, ring->segments,
                                ring->r, ring->g, ring->b);
    }
    // Kopya, kaynağın YARDIMCI bayrağını taşır (2026-11-05: aynalanan yardımcı omurga
    // NORMAL çizgiye dönüşüp profile karışıyordu).
    if (made) made->isConstruction = target->isConstruction;
    return made;
}

bool RotateTool::rotateAt(ShapeBox* box, Shape* target, double pivotX, double pivotY,
                          double stepDeg, int count) {
    if (!box || !target) return false;
    if (polarGrips(target).empty()) {
        box->reportConstraintConflict(TR("Döndürme yalnızca nokta, çizgi, yay ve halka için yapılabilir.", "Rotate works only on points, lines, arcs and circles."));
        return false;
    }
    if (count < 2) {
        box->reportConstraintConflict(TR("Döndür en az 2 örnek içermeli (orijinal + en az 1 kopya).", "Rotate must contain at least 2 instances (original + at least 1 copy)."));
        return false;
    }
    std::vector<ArrayTool::ProfilePart> parts;
    bool closed = false;
    ArrayTool::profileParts(box, target, parts, closed);
    if ((size_t)count * parts.size() > (size_t)kMaxCount) {
        box->reportConstraintConflict(lang::isEnglish()
            ? "Rotate can produce at most " + std::to_string(kMaxCount) + " shapes."
            : "Döndür en fazla " + std::to_string(kMaxCount) + " şekil üretebilir.");
        return false;
    }
    if (!std::isfinite(stepDeg)) return false;
    // Halka (ya da nokta) KENDİ merkezi etrafında döndürülürse kopya orijinalin tam üstüne düşer —
    // görünmeyen, yararsız bir şekil. Pivot için şeklin kendi grip'i 2026-11-25'ten beri seçilebildiği
    // için bu duruma arayüzden ulaşılabiliyor (önceden dokunuş iptal ediyordu).
    {
        bool allInvariant = !parts.empty();
        for (const auto& p : parts) {
            if (auto* rg = dynamic_cast<Ring*>(p.shape))
                allInvariant = allInvariant && std::hypot(rg->x - pivotX, rg->y - pivotY) < 1e-9;
            else if (auto* pt = dynamic_cast<Point*>(p.shape))
                allInvariant = allInvariant && std::hypot(pt->x - pivotX, pt->y - pivotY) < 1e-9;
            else allInvariant = false;
        }
        if (allInvariant) {
            box->reportConstraintConflict(TR("Daire kendi merkezi etrafında döndürülürse kopyalar üst üste biner — başka bir pivot seçin.", "Rotating a circle about its own centre puts the copies on top of each other — choose another pivot."));
            return false;
        }
    }
    // Hiçbir kopya orijinalin (ya da bir başkasının) üstüne düşmemeli: k·adım ≢ 0 (mod 360).
    for (int k = 1; k < count; ++k) {
        double m = std::fmod(stepDeg * k, 360.0);
        if (m < 0) m += 360.0;
        if (m < 1e-6 || 360.0 - m < 1e-6) {
            box->reportConstraintConflict(
                TR("Bu açı ve adetle kopyalar üst üste biniyor (adım × adet 360°'yi aşıyor).", "With this angle and count the copies overlap (step × count exceeds 360°)."));
            return false;
        }
    }

    // Uzunluk ölçeği: pivot ve parçaların grip'leri arasındaki en büyük mesafe.
    double scale = 1.0;
    for (const auto& part : parts) {
        for (ShapeType g : polarGrips(part.shape)) {
            double gx, gy;
            if (box->getGripPosition(part.shape, g, gx, gy))
                scale = std::max(scale, std::hypot(gx - pivotX, gy - pivotY));
        }
    }
    scale = std::max(scale, std::hypot(pivotX, pivotY));
    const double eps = 1e-5 * scale;

    // Pivotun karşılığı — kopyalar oluşturulmadan ÖNCE aranır (kopyaların grip'leri aday
    // olmasın). En yakın grip; yoksa orijin; yoksa yeni yardımcı nokta.
    PivotAnchor pv;
    bool anchored = false;
    {
        double best = eps;
        for (auto* bs : box->points) {
            if (!bs || !bs->parent) continue;
            double gx, gy;
            if (!box->getGripPosition(bs->parent, bs->shape_type, gx, gy)) continue;
            double d = std::hypot(gx - pivotX, gy - pivotY);
            if (d <= best) { best = d; pv.shape = bs->parent; pv.grip = bs->shape_type; anchored = true; }
        }
    }
    if (anchored) {
        // Grip'in GERÇEK konumu (dokunuş ModeDispatcher'da zaten oraya oturtuluyor).
        double pgx = pivotX, pgy = pivotY;
        box->getGripPosition(pv.shape, pv.grip, pgx, pgy);
        pivotX = pgx; pivotY = pgy;
    } else if (std::hypot(pivotX, pivotY) <= eps) {
        pivotX = pivotY = 0.0;
        anchored = true;   // pv.shape == nullptr → orijin
    }

    // Ara kısıt eklemeleri (ör. orijine Çakışık) geçmişe yazmasın: Geri Al tek adım.
    bool linked = true;
    bool stepLabelShown = false;   // bu Döndür işleminin tek görünür adım açısı kuruldu mu
    std::vector<Shape*> spines;
    Point* pivotPoint = nullptr;
    // Her parça için [orijinal, kopya 1, ...]
    std::vector<std::vector<Shape*>> inst;
    const auto discardCopies = [&]() {
        for (auto& r : inst) for (size_t i = 1; i < r.size(); ++i) MirrorTool::discardShape(box, r[i]);
    };
    {
    HistoryBatch batch(box->history);
    const double rad0 = stepDeg * M_PI / 180.0;
    for (const auto& part : parts) {
        inst.push_back({part.shape});
        for (int k = 1; k < count; ++k) {
            Shape* made = rotatedCopy(box, part.shape, pivotX, pivotY, rad0 * k);
            if (!made) { discardCopies(); return false; }
            inst.back().push_back(made);
        }
    }

    if (!anchored) {
        pivotPoint = box->create_point(pivotX, pivotY, 0.7, 0.7, 0.7, 5.0);
        if (!pivotPoint) { discardCopies(); return false; }
        pivotPoint->isConstruction = true;
        pv.shape = pivotPoint;
        pv.grip = BODY_POINT;
    }

    box->points.clear();
    box->bodies.clear();
    for (auto* s : box->shapes) s->getSubShapes(box->points, box->bodies);

    // Yaya teğet bağlanan çizgi ucunun yerini kopyada yay merkezi + teğet belirler
    // (bkz. ArrayTool::arrayAt — omurga eklemek aynı ucu iki kez bağlıyordu).
    const auto tangentArcJoint = [&](size_t i, size_t j) {
        const bool lineArc = (dynamic_cast<Line*>(parts[i].shape) && dynamic_cast<Arc*>(parts[j].shape)) ||
                             (dynamic_cast<Arc*>(parts[i].shape) && dynamic_cast<Line*>(parts[j].shape));
        return parts.size() >= 2 && lineArc && ArrayTool::hasTangentBetween(box, parts[i].shape, parts[j].shape);
    };
    for (size_t i = 0; linked && i < inst.size(); ++i) {
        std::vector<ShapeType> grips = polarGrips(parts[i].shape);
        if (parts.size() >= 2 && dynamic_cast<Line*>(parts[i].shape)) {
            const size_t next = (i + 1) % parts.size(), prev = (i + parts.size() - 1) % parts.size();
            const bool hasNext = closed || i + 1 < parts.size(), hasPrev = closed || i > 0;   // açık zincirin uçları
            if (hasNext && tangentArcJoint(i, next)) grips.erase(std::remove(grips.begin(), grips.end(), parts[i].exit), grips.end());
            if (hasPrev && tangentArcJoint(prev, i)) grips.erase(std::remove(grips.begin(), grips.end(), parts[i].entry), grips.end());
        }
        linked = linkPolar(box, inst[i], grips, pv, stepLabelShown, pivotX, pivotY, stepDeg, eps, spines);
    }
    // Omurga kısıtları çözülmeden eklendi: şimdi TEK çözüm, sonucun kısıtları gerçekten sağladığı
    // da sorulur (eskiden her Eş Uzunluk / Açı kendi çözümünü ve denetimini yapıyordu).
    if (linked) {
        bool consistent = false;
        box->pendingConstraintWarning.clear();
        linked = ConstraintSolver::solveAndCommitOrReject(box, inst[0][0], nullptr, false, NONE, "", nullptr, &consistent) &&
                 consistent;
        box->pendingConstraintWarning.clear();
    }
    // Kopyanın içindeki eklemler: yay uçları ancak böyle kapanır (omurga yalnız merkezde).
    for (size_t i = 0; linked && parts.size() >= 2 && i < parts.size(); ++i) {
        if (!closed && i + 1 == parts.size()) break;   // açık zincir: sondan başa eklem yok
        const size_t j = (i + 1) % parts.size();
        for (int k = 1; linked && k < count; ++k) {
            linked = box->linkCoincident(inst[i][k], parts[i].exit, inst[j][k], parts[j].entry);
            if (linked && ArrayTool::hasTangentBetween(box, parts[i].shape, parts[j].shape))
                linked = box->addTangent(inst[i][k], inst[j][k]);
        }
    }
    if (linked) ArrayTool::linkArcEndsToNeighbourArrays(box, parts, closed, inst, count, scale);
    if (!linked) {
        // Yarı bağlı dizi bırakılmaz: kopyalar + omurgalar + pivot noktası kısıtlarıyla gider.
        for (auto* sp : spines) MirrorTool::discardShape(box, sp);
        discardCopies();
        if (pivotPoint) MirrorTool::discardShape(box, pivotPoint);
        box->reportConstraintConflict(
            TR("Döndürülen kopyalar orijinale bağlanamadı (kısıtlamalarla çelişiyor); kopya oluşturulmadı.", "The rotated copies could not be attached to the original (conflicts with constraints); no copy was created."));
        return false;
    }
    }   // HistoryBatch
    box->pushState();
    return true;
}
