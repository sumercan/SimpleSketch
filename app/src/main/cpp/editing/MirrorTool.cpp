#include "MirrorTool.h"
#include "ArrayTool.h"
#include "../ShapeBox.h"
#include <algorithm>
#include <cmath>
#include <vector>
#include "../utils/Lang.h"

// Kopyayı orijinale CANLI bağlar: her grip çifti eksene göre GC_SYMMETRIC.
// Kullanıcı kararı (2026-11-05, 19" rack paneli turu): *"Dizi/Aynala kopyalarının
// kısıtlı olmasını istiyorum"*. Eskiden kopya bağımsız bir anlık görüntüydü; panelin
// bir yanındaki 6 deliği aynalamak öbür yanda 18 ölçü daha istiyordu (CNC'de her
// deliğin konumu tanımlı olmalı). Artık orijinal tam kısıtlıysa kopya da öyle doğar
// ve orijinal (ya da eksen çizgisi) değişince kopya izler.
//
// YAY ve HALKA: merkez simetrik + GC_EQUAL_RADIUS. (Uçlar sonradan bağlanıyor: kopyalar arası eklemler
// closeMirrorJoints, eksendeki uç closeAxisJoints.) Eski not — yayın UÇLARI bağlanmazdı, BİLİNEN
// SINIR (ölçüldü 2026-11-05): çözücü sürüklemede yay süpürmesini (kanal 4) dondurur;
// uçlar da bağlanınca orijinal yayın ucu sürüklendiğinde kopya süpürmesini
// değiştiremiyor, kare reddediliyordu (10 karede 4 ret, kopyanın merkezi 0.5 kaydı).
// Süpürmeyi sürüklemede açmak denendi: aynalanan yay izledi ama "kırpılmış iki daire
// birlikte hareket" testleri bozuldu — geri alındı. Kopyanın açıları serbest kalır.
static bool linkMirrorCopy(ShapeBox* box, Shape* orig, Shape* copy,
                           Shape* axisLine, CoincidentMasterCategory axisRef) {
    auto sym = [&](ShapeType a, ShapeType b) {
        return box->addSymmetric(orig, a, copy, b, axisLine, axisRef);
    };
    if (dynamic_cast<Point*>(orig)) return sym(BODY_POINT, BODY_POINT);
    if (dynamic_cast<Line*>(orig))  return sym(START_POINT, START_POINT) && sym(END_POINT, END_POINT);
    if (dynamic_cast<Arc*>(orig))
        return sym(CENTER_POINT_ARC, CENTER_POINT_ARC) && box->addEqualRadius(orig, copy);
    if (dynamic_cast<Ring*>(orig))
        return sym(CENTER_POINT_RING, CENTER_POINT_RING) && box->addEqualRadius(orig, copy);
    return false;
}

// Orijinaldeki eklemleri kopyalar arasında da kurar. Yay uçları omurgasız olduğundan, bu
// olmadan ölçü değişince aynadaki yay ucu çizgiden ayrılıyordu (2026-11-09, aynalı braket:
// 40 → 50'de 0.99 açıklık, uyarısız). Teğet eklemde kopya çizginin ucunu yay + teğet
// belirlediği için o uçtaki simetri kaldırılır; yoksa uç iki kez bağlanır ve sürükleme
// reddedilir (Dizi'de ölçüldü). Ayna yönelimi çevirdiğinden yayda uçlar yer değiştirir.
namespace {

bool isJoinable(Shape* s) {
    if (dynamic_cast<Line*>(s)) return true;
    auto* a = dynamic_cast<Arc*>(s);
    return a && !a->body->is_fullCircle();
}

ShapeType mirroredEnd(Shape* s, ShapeType g) {
    if (!dynamic_cast<Arc*>(s)) return g;
    return g == START_POINT ? END_POINT : START_POINT;
}

double partSpan(ShapeBox* box, Shape* s) {
    double ax, ay, bx, by;
    if (!box->getGripPosition(s, START_POINT, ax, ay) || !box->getGripPosition(s, END_POINT, bx, by)) return 0.0;
    double d = std::hypot(bx - ax, by - ay);
    if (auto* a = dynamic_cast<Arc*>(s)) d += a->getRadius();
    return d;
}

Shape* mirrorPartnerOf(ShapeBox* box, Shape* orig, Shape* axisLine, CoincidentMasterCategory axisRef) {
    for (const auto& gc : box->geometricConstraints) {
        if (gc.type == GC_SYMMETRIC && gc.shape == orig && gc.shapeB && gc.axisShape == axisLine && gc.axisRef == axisRef)
            return gc.shapeB;
    }
    return nullptr;
}

bool tangentBetween(ShapeBox* box, Shape* a, Shape* b) {
    for (const auto& gc : box->geometricConstraints) {
        if (gc.type == GC_TANGENT && ((gc.shape == a && gc.shapeB == b) || (gc.shape == b && gc.shapeB == a))) return true;
    }
    return false;
}

void dropLineEndSymmetry(ShapeBox* box, Shape* line, ShapeType grip) {
    auto& v = box->geometricConstraints;
    v.erase(std::remove_if(v.begin(), v.end(), [&](const GeometricConstraint& gc) {
        return gc.type == GC_SYMMETRIC && gc.shape == line && gc.gripA == grip;
    }), v.end());
}

bool closeMirrorJoints(ShapeBox* box, Shape* target, Shape* copy, Shape* axisLine, CoincidentMasterCategory axisRef) {
    if (!isJoinable(target)) return true;
    for (ShapeType g : {START_POINT, END_POINT}) {
        double px, py;
        if (!box->getGripPosition(target, g, px, py)) continue;
        for (Shape* other : box->shapes) {
            if (other == target || other == copy || !isJoinable(other) || other->isConstruction != target->isConstruction) continue;
            Shape* otherCopy = mirrorPartnerOf(box, other, axisLine, axisRef);
            if (!otherCopy) continue;
            const double tol = 1e-4 * (partSpan(box, target) + partSpan(box, other));
            for (ShapeType h : {START_POINT, END_POINT}) {
                double qx, qy;
                if (!box->getGripPosition(other, h, qx, qy)) continue;
                if (std::hypot(qx - px, qy - py) > tol) continue;
                if (!box->linkCoincident(copy, mirroredEnd(target, g), otherCopy, mirroredEnd(other, h))) return false;
                if (tangentBetween(box, target, other)) {
                    if (!box->addTangent(copy, otherCopy)) return false;
                    if (dynamic_cast<Line*>(target) && dynamic_cast<Arc*>(other)) dropLineEndSymmetry(box, target, g);
                    if (dynamic_cast<Line*>(other) && dynamic_cast<Arc*>(target)) dropLineEndSymmetry(box, other, h);
                }
            }
        }
    }
    return true;
}

// EKSEN ÜZERİNDEKİ uç: kopyanın aynı ucu orijinalinkiyle aynı noktadır (32. teknik resim — kulak
// plakası: yarım profilin yayı Y ekseninde bitiyordu; kopya yayın o ucu bağlı olmadığı için ölçü
// değişince tepede 5.75'lik açıklık oluşuyordu, uyarısız ve yeşil). Ayrıca Öteleme zinciri eklemleri
// çakışıklık gruplarıyla yürüdüğü için aynalı profil ancak böyle kapalı sayılır.
// - Yay: simetri kısıtı yok, uçlar doğrudan Çakışık yapılır.
// - Çizgi: uç ZATEN eksene / orijine sabitse simetri, eşdeğer bir Çakışık ile değiştirilir; değilse
//   dokunulmaz (simetri, ucun eksende kalmasını da sağlıyor — Çakışık bunu sağlamazdı).
bool closeAxisJoints(ShapeBox* box, Shape* target, Shape* copy, CoincidentMasterCategory axisRef,
                     const std::function<bool(double, double)>& onAxis) {
    if (!isJoinable(target)) return true;
    const bool isArc = dynamic_cast<Arc*>(target) != nullptr;
    for (ShapeType g : {START_POINT, END_POINT}) {
        double px, py;
        if (!box->getGripPosition(target, g, px, py) || !onAxis(px, py)) continue;
        // Yalnız uç ZATEN eksene / orijine sabitse (çizgi ve yay için aynı korumacı kural): o zaman
        // Çakışık kesin eşdeğerdir. Sabit olmayan uç eski davranışta kalır.
        const int gi = box->findGroupFor(target, g);
        const CoincidentMasterCategory pin = gi >= 0 ? box->coincidentGroups[gi].pin : CMC_GRIP;
        if (!(pin == CMC_ORIGIN || (pin == axisRef && (axisRef == CMC_AXIS_X || axisRef == CMC_AXIS_Y)))) continue;
        if (!isArc) {
            // Çizginin SON simetri kısıtı kaldırılmaz: Aynala bir şeklin zaten aynalı olduğunu onunla
            // tanıyor (mirrorPartnerOf). Öbür ucu teğet eklemde simetrisini kaybetmiş çizgide (aynalı
            // braketin tepe çizgisi) eski davranış sürer.
            int syms = 0;
            for (const auto& gc : box->geometricConstraints)
                if (gc.type == GC_SYMMETRIC && gc.shape == target) ++syms;
            if (syms < 2) continue;
            dropLineEndSymmetry(box, target, g);
        }
        if (!box->linkCoincident(copy, mirroredEnd(target, g), target, g)) return false;
    }
    return true;
}

}  // namespace

// Kısıt kurulamadıysa kopya geri alınır: yarı bağlı bir kopya, kullanıcının "aynada
// takip eder" beklentisini sessizce bozardı. Kopyaya bağlı her kısıt da gider.
void MirrorTool::discardShape(ShapeBox* box, Shape* s) {
    box->removeConstraintsFor(s);
    box->removeIntersectionsOf(s);
    box->shapes.erase(std::remove(box->shapes.begin(), box->shapes.end(), s), box->shapes.end());
    s->clearGPU();   // VAO / VBO'lar silinmeden şekil siliniyordu
    delete s;
    box->size--;
    box->points.clear();
    box->bodies.clear();
    for (auto* sh : box->shapes) sh->getSubShapes(box->points, box->bodies);
}

// Aynı şekle tekrar tekrar uygulamak sorun yaratmaz — her çağrı yeni bir kopya
// bırakır (Offset'teki "eskisini bul/değiştir" YOK burada da).
// Eksen doğrulanır ve yansıtma işlevi kurulur; geçersizse uyarı bırakılıp false döner.
static bool buildReflect(ShapeBox* box, Shape* axisLine, CoincidentMasterCategory axisRef,
                         std::function<void(double, double, double&, double&)>& reflect) {
    // Eksen: ya bir Line (p0 + t*d), ya da X/Y ekseni (orijinden geçen sabit yön).
    double p0x = 0.0, p0y = 0.0, dx = 1.0, dy = 0.0;
    if (auto* al = dynamic_cast<Line*>(axisLine)) {
        p0x = al->x1; p0y = al->y1;
        dx = al->x2 - al->x1; dy = al->y2 - al->y1;
        double len = std::sqrt(dx * dx + dy * dy);
        if (len < 1e-6) {
            box->reportConstraintConflict(TR("Yansıtma ekseni geçerli değil (sıfır uzunluklu çizgi).", "The mirror axis is not valid (zero-length line)."));
            return false;
        }
        dx /= len; dy /= len;
    } else if (axisRef == CMC_AXIS_X) {
        dx = 1.0; dy = 0.0;
    } else if (axisRef == CMC_AXIS_Y) {
        dx = 0.0; dy = 1.0;
    } else {
        box->reportConstraintConflict(TR("Yansıtma ekseni seçilmedi.", "No mirror axis selected."));
        return false;
    }

    // Q'yu eksene göre yansıt: foot = p0 + ((Q-p0)·d)*d, Q' = 2*foot - Q.
    reflect = [=](double qx, double qy, double& outX, double& outY) {
        double t = (qx - p0x) * dx + (qy - p0y) * dy;
        double fx = p0x + t * dx, fy = p0y + t * dy;
        outX = (2.0 * fx - qx);
        outY = (2.0 * fy - qy);
    };
    return true;
}

bool MirrorTool::mirrorAt(ShapeBox* box, Shape* target, Shape* axisLine, CoincidentMasterCategory axisRef) {
    if (!box || !target) return false;
    if (target == axisLine) {
        box->reportConstraintConflict(TR("Bir şekil kendi ekseninde yansıtılamaz.", "A shape cannot be mirrored about itself."));
        return false;
    }
    std::function<void(double, double, double&, double&)> reflect;
    if (!buildReflect(box, axisLine, axisRef, reflect)) return false;
    if (!mirrorOne(box, target, axisLine, axisRef, reflect)) return false;
    box->pushState();
    return true;
}

// Bağlı zincir birlikte aynalanır (arayüz yolu). Eksene değen eklemden geçilmez, eksen
// üzerinde duran çizgi aynalanmaz; zaten aynalı parça atlanır, tekrar dokunmak çift
// kopya üretmez. Yarım profil tek işlemde tamamlanır.
bool MirrorTool::mirrorProfileAt(ShapeBox* box, Shape* target, Shape* axisLine, CoincidentMasterCategory axisRef) {
    if (!box || !target) return false;
    if (target == axisLine) {
        box->reportConstraintConflict(TR("Bir şekil kendi ekseninde yansıtılamaz.", "A shape cannot be mirrored about itself."));
        return false;
    }
    std::function<void(double, double, double&, double&)> reflect;
    if (!buildReflect(box, axisLine, axisRef, reflect)) return false;
    const auto onAxis = [&](double x, double y) {
        double rx, ry;
        reflect(x, y, rx, ry);
        return std::hypot(rx - x, ry - y) <= 2e-3;
    };
    std::vector<Shape*> chain;
    ArrayTool::connectedChain(box, target, onAxis, chain);
    if (chain.size() < 2) return mirrorAt(box, target, axisLine, axisRef);
    std::vector<Shape*> created;
    for (Shape* part : chain) {
        if (part == axisLine || mirrorPartnerOf(box, part, axisLine, axisRef)) continue;
        double ax, ay, bx, by;
        if (dynamic_cast<Line*>(part) && box->getGripPosition(part, START_POINT, ax, ay) &&
            box->getGripPosition(part, END_POINT, bx, by) && onAxis(ax, ay) && onAxis(bx, by)) continue;
        if (!mirrorOne(box, part, axisLine, axisRef, reflect)) {
            for (auto it = created.rbegin(); it != created.rend(); ++it) discardShape(box, *it);
            return false;
        }
        created.push_back(box->shapes.back());
    }
    if (!created.empty()) box->pushState();
    return true;
}

bool MirrorTool::mirrorOne(ShapeBox* box, Shape* target, Shape* axisLine, CoincidentMasterCategory axisRef,
                           const std::function<void(double, double, double&, double&)>& reflect) {

    if (auto* p = dynamic_cast<Point*>(target)) {
        double nx, ny;
        reflect(p->x, p->y, nx, ny);
        if (!box->create_point(nx, ny, p->r, p->g, p->b, p->size)) return false;
    } else if (auto* line = dynamic_cast<Line*>(target)) {
        double nx1, ny1, nx2, ny2;
        reflect(line->x1, line->y1, nx1, ny1);
        reflect(line->x2, line->y2, nx2, ny2);
        if (!box->create_line(nx1, ny1, nx2, ny2, line->thickness, line->r, line->g, line->b)) return false;
    } else if (auto* arc = dynamic_cast<Arc*>(target)) {
        // Yansıtma yönelimi TERSİNE çevirir (CCW <-> CW): create_arc HER ZAMAN
        // start->end arasını CCW/pozitif süpürme olarak yorumladığından, doğru
        // (aynadaki) yayı elde etmek için yansıtılmış uçlar TERS sırayla verilir
        // (yeni start = eski end'in yansıması, yeni end = eski start'ın yansıması).
        double ncx, ncy, nsx, nsy, nex, ney;
        reflect(arc->getCenterX(), arc->getCenterY(), ncx, ncy);
        reflect(arc->body->getEndX(), arc->body->getEndY(), nsx, nsy);
        reflect(arc->body->getStartX(), arc->body->getStartY(), nex, ney);
        if (!box->create_arc(ncx, ncy, nsx, nsy, nex, ney,
                             arc->getThickness(), arc->getR(), arc->getG(), arc->getB())) return false;
    } else if (auto* ring = dynamic_cast<Ring*>(target)) {
        // Halkanın yönelimi yok (her zaman aynı sabit çizim kuralıyla başlıyor) —
        // yalnızca merkez yansır, yarıçap/segment/renk aynı kalır.
        double ncx, ncy;
        reflect(ring->x, ring->y, ncx, ncy);
        if (!box->create_ring(ncx, ncy, ring->radius, ring->thickness, ring->segments,
                              ring->r, ring->g, ring->b)) return false;
    } else {
        box->reportConstraintConflict(TR("Yansıtma yalnızca nokta, çizgi, yay ve halka için yapılabilir.", "Mirror works only on points, lines, arcs and circles."));
        return false;
    }

    box->points.clear();
    box->bodies.clear();
    for (auto* s : box->shapes) s->getSubShapes(box->points, box->bodies);

    Shape* copy = box->shapes.back();
    // Kopya kaynağın YARDIMCI bayrağını taşır (bkz. OffsetTool — aynı kural).
    copy->isConstruction = target->isConstruction;
    const std::vector<GeometricConstraint> beforeLink = box->geometricConstraints;
    const auto onAxis = [&](double x, double y) {
        double rx, ry;
        reflect(x, y, rx, ry);
        return std::hypot(rx - x, ry - y) <= 1e-4 * std::max(1.0, partSpan(box, target));
    };
    if (!linkMirrorCopy(box, target, copy, axisLine, axisRef) ||
        !closeMirrorJoints(box, target, copy, axisLine, axisRef) ||
        !closeAxisJoints(box, target, copy, axisRef, onAxis)) {
        box->geometricConstraints = beforeLink;
        discardShape(box, copy);
        box->reportConstraintConflict(
            TR("Ayna kopyası orijinale bağlanamadı (kısıtlamalarla çelişiyor); kopya oluşturulmadı.", "The mirror copy could not be attached to the original (conflicts with constraints); no copy was created."));
        return false;
    }
    return true;
}
