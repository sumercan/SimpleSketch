#include "ConstraintSolver.h"
#include "DragSolver.h"
#include <set>
#include <functional>
#include <map>
#include "../types/CoincidentConstraint.h"
#include "../types/GeometricConstraints.h"
#include "../../ShapeBox.h"
#include "../../storage/ShapeRepository.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include <cfloat>
#include <unordered_map>
#ifdef SS_DRAGSTATS
#include <chrono>
#endif
#include "../../utils/Lang.h"

bool ConstraintSolver::isCircleLike(Shape* s) {
    double cx, cy, r;
    return GeometricConstraints::getCircleData(s, cx, cy, r);
}

int ConstraintSolver::channelCountFor(Shape* s) {
    if (dynamic_cast<Line*>(s)) return 4;
    if (dynamic_cast<Ellipse*>(s)) return 4; // 0=cx,1=cy,2=rx,3=ry
    // YAY: 0=cx, 1=cy, 2=r, 3=BAŞLANGIÇ AÇISI (radyan).
    //
    // Dördüncü kanal olmadan yay merkezi etrafında DÖNEMİYORDU. Kullanıcı bunu
    // kırpılmış slotta iki kez bildirdi (2026-09-01): slotun eğimi 21° ve üzerinde
    // ikinci merkezi X eksenine çakışık yapmak REDDEDİLİYOR, 45°'de ise erişilebilen
    // tek çözüm olarak slot 180 → 1.74 birime ÇÖKÜYORDU. Sebep, uçları çizgilere
    // çakışık bir yayı yatay konuma getirmenin uçların merkez etrafında dönmesini
    // gerektirmesi — üç kanalla (cx, cy, r) bu imkânsızdı.
    //
    // 4=SÜPÜRME AÇISI (radyan) — KOŞULLU kanal: `buildUnknownVector` onu yalnızca
    // yayın İKİ UCU DA sert konumlandırılmışsa (çakışıklık / NoktaŞekilÜzerinde /
    // SabitNokta / mesafe ölçüsü) bilinmeyen yapar. Burada her zaman SAYILIR çünkü bu
    // fonksiyon aynı zamanda snapshotSubgraph/restoreSubgraph'ın YERLEŞİM DÜZENİdir:
    // düzen kısıtlama listesine göre değişseydi, kısıtlama eklerken alınan bir anlık
    // görüntü, kısıtlama eklendikten sonra yapılan geri yüklemeyle KAYARDI.
    //
    // NEDEN GEREKLİ (ölçüldü 2026-09-04, kullanıcının `mod95_2685_943` dosyası):
    // süpürme donduğunda, iki ucu da çizgilere bağlı bir yayda geriye TEK serbestlik
    // (başlangıç açısı) kalır ama İKİ denklem vardır (her uç kendi çizgisinde) — yay
    // başına BİR FAZLA denklem. Altı yuvarlatılmış köşeli altıgende bu 4 fazlalık
    // yapıyordu ve sistemin ÇÖZÜMÜ YOKTU: yaylar 26.84'lük bir altıgende oluşturulmuş,
    // sonra 26.85 dikey ölçüsü verilmişti. Çözücü artığı 3.78e-03'te platoya oturtup
    // farkı tüm kısıtlamalara serpiştiriyordu (gerçek yükseklik 26.848571). Süpürme
    // serbest bırakılınca aynı dosyada artık 1.7e-07'ye iniyor ve yükseklik TAM
    // 26.850000 oluyor. Sayı da tutuyor: 4 yay × 1 kanal = 4 fazla denklem.
    //
    // ÇÖKME: süpürme→0 riski `kMinArcSweep` ile LM adımında kapatılır; ayrıca kanal
    // yalnızca uçları sert konumlanmış yayda açıldığı için o denklemler süpürmeyi
    // zaten belirler.
    //
    // TAM DAİREDE açı kanalları YOK: başlangıç açısı geometrik olarak anlamsızdır,
    // hiçbir residual ona bağlanamaz — kanal verilse Jacobian sütunu sıfır kalır ve
    // şekil hiçbir zaman "tam kısıtlı" sayılamazdı.
    if (auto* arc = dynamic_cast<Arc*>(s)) return arc->isWholeCircle() ? 3 : 5;
    if (isCircleLike(s)) return 3;
    if (dynamic_cast<Point*>(s)) return 2;
    return 0;
}

double ConstraintSolver::liveChannel(Shape* s, int ch) {
    if (auto* line = dynamic_cast<Line*>(s)) {
        switch (ch) { case 0: return line->x1; case 1: return line->y1;
                       case 2: return line->x2; case 3: return line->y2; }
        return 0.0;
    }
    if (auto* ellipse = dynamic_cast<Ellipse*>(s)) {
        switch (ch) { case 0: return ellipse->cx; case 1: return ellipse->cy;
                       case 2: return ellipse->rx; case 3: return ellipse->ry; }
        return 0.0;
    }
    if (auto* arc = dynamic_cast<Arc*>(s)) {
        switch (ch) { case 0: return arc->getCenterX(); case 1: return arc->getCenterY();
                       case 2: return arc->getRadius();  case 3: return arc->getStartAngle();
                       case 4: return arc->getSweepAngle(); }
        return 0.0;
    }
    double cx, cy, r;
    if (GeometricConstraints::getCircleData(s, cx, cy, r)) {
        switch (ch) { case 0: return cx; case 1: return cy; case 2: return r; }
        return 0.0;
    }
    if (auto* point = dynamic_cast<Point*>(s)) {
        switch (ch) { case 0: return point->x; case 1: return point->y; }
    }
    return 0.0;
}

double ConstraintSolver::frozenLineLen(Shape* s) {
    double x1 = liveChannel(s,0), y1 = liveChannel(s,1);
    double x2 = liveChannel(s,2), y2 = liveChannel(s,3);
    return std::sqrt((x2-x1)*(x2-x1) + (y2-y1)*(y2-y1));
}

bool ConstraintSolver::gripChannels(Shape* s, ShapeType type, int& chX, int& chY) {
    if (dynamic_cast<Line*>(s)) {
        if (type == START_POINT) { chX = 0; chY = 1; return true; }
        if (type == END_POINT)   { chX = 2; chY = 3; return true; }
    } else if (dynamic_cast<Arc*>(s)) {
        if (type == CENTER_POINT_ARC) { chX = 0; chY = 1; return true; }
    } else if (dynamic_cast<Ring*>(s)) {
        if (type == CENTER_POINT_RING) { chX = 0; chY = 1; return true; }
    } else if (dynamic_cast<Ellipse*>(s)) {
        // rx/ry (RX_POINT/RY_POINT) kasıtlı olarak burada YOK — tek eksenli reshape
        // grip'leri (BODY_RING'in yarıçap davranışıyla aynı ruhta), coincidence/
        // snap'e KATILMAZ, sadece isDragChannelFixed ile yerel olarak ele alınır.
        if (type == CENTER_POINT_ELLIPSE) { chX = 0; chY = 1; return true; }
    } else if (dynamic_cast<Point*>(s)) {
        if (type == BODY_POINT) { chX = 0; chY = 1; return true; }
    }
    return false;
}

double ConstraintSolver::readChannel(Shape* s, int ch, const ConstraintSystem& sys, const std::vector<double>& x) {
    if (ch >= 0 && ch < ConstraintSystem::kMaxChannels) {
        auto it = sys.slotOf.find(s);
        if (it != sys.slotOf.end() && it->second[ch] >= 0) return x[it->second[ch]];
        return liveChannel(s, ch);
    }
    auto it = sys.indexOf.find({s, ch});
    if (it != sys.indexOf.end()) return x[it->second];
    return liveChannel(s, ch);
}

void ConstraintSolver::readGripXY(ShapeBox* box, Shape* s, ShapeType type, const ConstraintSystem& sys,
                                  const std::vector<double>& x, double& outX, double& outY) {
    int chX, chY;
    if (gripChannels(s, type, chX, chY)) {
        outX = readChannel(s, chX, sys, x);
        outY = readChannel(s, chY, sys, x);
        return;
    }
    if (auto* arc = dynamic_cast<Arc*>(s)) {
        if (type == START_POINT || type == END_POINT) {
            double cx = readChannel(s, 0, sys, x);
            double cy = readChannel(s, 1, sys, x);
            double r  = readChannel(s, 2, sys, x);
            // Başlangıç açısı artık bir ÇÖZÜCÜ KANALI (bkz. channelCountFor) —
            // canlı geometriden değil, çözüm vektöründen okunmalı. Bu satır
            // `arc->body->getStartAngle()` iken yayın uçları çözücü için SABİTTİ
            // ve yay hiç dönemiyordu.
            double ang = readChannel(s, 3, sys, x);
            // Süpürme de bir kanal olabilir (bkz. channelCountFor) — canlı geometriden
            // okunursa yayın BİTİŞ ucu çözücü için sabit kalır ve kanal hiçbir işe
            // yaramaz. readChannel, kanal açık değilse zaten canlı değere düşer.
            if (type == END_POINT) ang += readChannel(s, 4, sys, x);
            outX = cx + r * std::cos(ang);
            outY = cy + r * std::sin(ang);
            return;
        }
    }

    double lx = 0, ly = 0;
    box->getGripPosition(s, type, lx, ly);
    outX = lx; outY = ly;
}

void ConstraintSolver::collectSubgraph(ShapeBox* box, Shape* anchor, std::vector<Shape*>& outShapes) {
    if (!anchor) return;
    std::vector<Shape*> queue = {anchor};
    outShapes.push_back(anchor);
    size_t head = 0;
    while (head < queue.size()) {
        Shape* cur = queue[head++];
        for (auto& g : box->coincidentGroups) {
            bool inGroup = false;
            for (auto& m : g.members) if (m.first == cur) { inGroup = true; break; }
            if (!inGroup) continue;
            for (auto& m : g.members) {
                if (std::find(outShapes.begin(), outShapes.end(), m.first) == outShapes.end()) {
                    outShapes.push_back(m.first);
                    queue.push_back(m.first);
                }
            }
        }
        for (auto& gc : box->geometricConstraints) {
            // GC_SYMMETRIC ÜÇ şekle dokunur (iki nokta + eksen çizgisi). Kısıtlama
            // bunlardan HERHANGİ birine değiyorsa ÖTEKİ İKİSİ de aynı alt-grafa
            // girmeli — yoksa eksen çizgisi sürüklenirken simetri çözülmez.
            Shape* others[2] = { nullptr, nullptr };
            if (gc.shape == cur)        { others[0] = gc.shapeB;   others[1] = gc.axisShape; }
            else if (gc.shapeB == cur)  { others[0] = gc.shape;    others[1] = gc.axisShape; }
            else if (gc.axisShape == cur) { others[0] = gc.shape;  others[1] = gc.shapeB; }
            for (Shape* other : others) {
                if (other && std::find(outShapes.begin(), outShapes.end(), other) == outShapes.end()) {
                    outShapes.push_back(other);
                    queue.push_back(other);
                }
            }
        }
    }
}

bool ConstraintSolver::isDragChannelFixed(Shape* s, int ch, ShapeType draggedPart) {
    if (dynamic_cast<Line*>(s)) {
        if (draggedPart == BODY_LINE) return true;
        if (draggedPart == START_POINT) return ch == 0 || ch == 1;
        if (draggedPart == END_POINT)   return ch == 2 || ch == 3;
        return false;
    }
    if (dynamic_cast<Arc*>(s)) {
        if (draggedPart == BODY_ARC || draggedPart == CENTER_POINT_ARC) return true;
        if (draggedPart == START_POINT || draggedPart == END_POINT) return true;
        return false;
    }
    if (dynamic_cast<Ring*>(s)) {
        if (draggedPart == CENTER_POINT_RING) return true;
        if (draggedPart == BODY_RING) return ch == 2;
        return false;
    }
    if (dynamic_cast<Point*>(s)) return draggedPart == BODY_POINT;
    if (dynamic_cast<Ellipse*>(s)) {
        if (draggedPart == BODY_ELLIPSE || draggedPart == CENTER_POINT_ELLIPSE) return true;
        if (draggedPart == RX_POINT) return ch == 2;
        if (draggedPart == RY_POINT) return ch == 3;
        return false;
    }
    return false;
}

void ConstraintSolver::buildUnknownVector(ShapeBox* box, Shape* anchor, Shape* fixedShape, bool wholeShapeFixed,
                                          ShapeType fixedPart, ConstraintSystem& sys,
                                          bool freeArcSweeps) {
    std::vector<Shape*> subgraph;
    // Konumu SERT bir kısıtlamayla belirlenen grip'ler — gauge tercihinden muaf.
    // (bkz. ConstraintSystem::hardPositionedGrips)
    for (const auto& g : box->coincidentGroups)
        for (const auto& m : g.members) sys.hardPositionedGrips.insert({m.first, m.second});
    for (const auto& gc : box->geometricConstraints) {
        switch (gc.type) {
            case GC_POINT_ON_SHAPE: case GC_FIXED_POINT:
            case GC_DISTANCE_H: case GC_DISTANCE_V: case GC_DISTANCE_DIRECT:
            // Simetri de iki grip'in KONUMUNU sert belirler. Listede yokken çizgi ucunun "doğrultu boyunca
            // kayma" tercihi simetrinin çektiği uca ekleniyor, en-küçük-kareler çekişmeyi ÖTEKİ (kısıtsız)
            // ucu oynatarak çözüyordu: ölçüldü 11.24 birim (2026-11-25, sanal parmak testi; docs/history/h6).
            case GC_SYMMETRIC:
                if (gc.shape)  sys.hardPositionedGrips.insert({gc.shape,  gc.gripA});
                if (gc.shapeB) sys.hardPositionedGrips.insert({gc.shapeB, gc.gripB});
                break;
            default: break;
        }
    }

    collectSubgraph(box, anchor, subgraph);
    for (Shape* s : subgraph) {
        int nch = channelCountFor(s);
        if (nch == 0) continue;
        sys.subgraphShapes.push_back(s);
        sys.subgraphSet.insert(s);
        // Yayın SÜPÜRME kanalı (4) KOŞULLUDUR — bkz. solveConstraints'in freeArcSweeps
        // parametresi. İki uç da SERT konumlandırılmış olmalı: serbest uçlu bir yayın
        // süpürmesini oynatmak gerçek bir serbestlik ekler ve en-küçük-kareler onu
        // keyfî biçimde büzebilir.
        const bool arcSweepFree =
            freeArcSweeps && nch >= 5 &&
            sys.hardPositionedGrips.count({s, START_POINT}) &&
            sys.hardPositionedGrips.count({s, END_POINT});
        for (int ch = 0; ch < nch; ++ch) {
            if (ch == 4 && !arcSweepFree) continue;
            bool fixed = (s == fixedShape) && (wholeShapeFixed || isDragChannelFixed(s, ch, fixedPart));
            if (fixed) continue;
            sys.indexOf[{s, ch}] = sys.x.size();
            if (ch < ConstraintSystem::kMaxChannels) {
                auto ins = sys.slotOf.try_emplace(s);
                if (ins.second) ins.first->second.fill(-1);
                ins.first->second[ch] = (int)sys.x.size();
            }
            sys.x.push_back(liveChannel(s, ch));
        }
    }

    // Boyu doğrudan ölçüyle belirlenmiş çizgileri işaretle: Uzunluk, ya da çizginin
    // KENDİ iki ucu arasındaki Yatay/Dikey/Düz mesafe. Üçü de uzunluğa alttan sınır
    // koyar (H/V mesafe d ise uzunluk >= d), yani böyle bir çizgi çökerek çözülemeyen
    // sistemden KAÇAMAZ — bariyere ihtiyaç yok, üstelik bariyer burada meşru bir
    // isteği (uzun bir çizgiye çok kısa bir ölçü vermek) engeller.
    for (const auto& gc : box->geometricConstraints) {
        if (!dynamic_cast<Line*>(gc.shape)) continue;
        bool pinsSize = (gc.type == GC_LENGTH) ||
            ((gc.type == GC_DISTANCE_H || gc.type == GC_DISTANCE_V || gc.type == GC_DISTANCE_DIRECT) &&
             gc.shapeB == gc.shape &&
             ((gc.gripA == START_POINT && gc.gripB == END_POINT) ||
              (gc.gripA == END_POINT && gc.gripB == START_POINT)));
        if (pinsSize) sys.sizePinnedLines.insert(gc.shape);
    }
    // TEĞET EKLEMLER (bkz. ConstraintSystem::arcTangentJoints).
    for (const auto& gc : box->geometricConstraints) {
        if (gc.type != GC_TANGENT || !gc.shape || !gc.shapeB) continue;
        Arc*  arc  = dynamic_cast<Arc*>(gc.shape);
        Line* line = dynamic_cast<Line*>(gc.shapeB);
        if (!arc) { arc = dynamic_cast<Arc*>(gc.shapeB); line = dynamic_cast<Line*>(gc.shape); }
        if (!arc || !line) continue;
        if (arc->isWholeCircle()) continue;             // açı kanalı yok
        if (!sys.subgraphSet.count((Shape*)arc)) continue;
        for (ShapeType grip : {START_POINT, END_POINT}) {
            const int gi = box->findGroupFor((Shape*)arc, grip);
            if (gi < 0) continue;
            bool sharesWithLine = false;
            for (const auto& m : box->coincidentGroups[gi].members)
                if (m.first == (Shape*)line) { sharesWithLine = true; break; }
            if (sharesWithLine) sys.arcTangentJoints.push_back({(Shape*)arc, grip, (Shape*)line});
        }
    }

    // TEĞET EKLEMİN yay-yay biçimi (bkz. ConstraintSystem::arcArcTangentJoints).
    for (const auto& gc : box->geometricConstraints) {
        if (gc.type != GC_TANGENT || !gc.shape || !gc.shapeB) continue;
        Arc* arc   = dynamic_cast<Arc*>(gc.shape);
        Arc* other = dynamic_cast<Arc*>(gc.shapeB);
        if (!arc || !other || arc->isWholeCircle()) continue;
        if (!sys.subgraphSet.count((Shape*)arc)) continue;
        for (ShapeType grip : {START_POINT, END_POINT}) {
            const int gi = box->findGroupFor((Shape*)arc, grip);
            if (gi < 0) continue;
            for (const auto& m : box->coincidentGroups[gi].members) {
                if (m.first == (Shape*)other) {
                    sys.arcArcTangentJoints.push_back({(Shape*)arc, grip, (Shape*)other});
                    break;
                }
            }
        }
    }

    // TEĞET EKLEMİN PointOnShape BİÇİMİ (bkz. ConstraintSystem::lineEndTangentJoints).
    for (const auto& gc : box->geometricConstraints) {
        if (gc.type != GC_TANGENT || !gc.shape || !gc.shapeB) continue;
        Line* line = dynamic_cast<Line*>(gc.shape);
        Shape* circle = gc.shapeB;
        if (!line) { line = dynamic_cast<Line*>(gc.shapeB); circle = gc.shape; }
        if (!line || !(dynamic_cast<Ring*>(circle) || dynamic_cast<Arc*>(circle))) continue;
        if (!sys.subgraphSet.count((Shape*)line)) continue;
        for (const auto& pos : box->geometricConstraints) {
            if (pos.type != GC_POINT_ON_SHAPE || pos.shape != (Shape*)line || pos.shapeB != circle) continue;
            if (pos.gripA != START_POINT && pos.gripA != END_POINT) continue;
            sys.lineEndTangentJoints.push_back({(Shape*)line, pos.gripA, circle});
        }
    }

    // Yay-yay eklemin PointOnShape biçimi (25. teknik resim, salıncak kolu): yay bir daireye/
    // yaya TEĞET ve yayın bir UCU PointOnShape ile o dairenin üzerinde. Satır yay-yay eklemle
    // aynı (uç, merkezler doğrusunda), o yüzden aynı listeye eklenir.
    for (const auto& gc : box->geometricConstraints) {
        if (gc.type != GC_TANGENT || !gc.shape || !gc.shapeB) continue;
        for (int side = 0; side < 2; ++side) {
            Shape* owner  = side == 0 ? gc.shape : gc.shapeB;
            Shape* circle = side == 0 ? gc.shapeB : gc.shape;
            Arc* arc = dynamic_cast<Arc*>(owner);
            if (!arc || arc->isWholeCircle()) continue;
            if (!(dynamic_cast<Ring*>(circle) || dynamic_cast<Arc*>(circle))) continue;
            if (!sys.subgraphSet.count(owner)) continue;
            for (const auto& pos : box->geometricConstraints) {
                if (pos.type != GC_POINT_ON_SHAPE || pos.shape != owner || pos.shapeB != circle) continue;
                if (pos.gripA != START_POINT && pos.gripA != END_POINT) continue;
                sys.arcArcTangentJoints.push_back({owner, pos.gripA, circle});
            }
        }
    }

    // ORTAK çizgiye teğet daire çiftleri — çember gauge'ı için (bkz. tangentCirclePairs).
    collectSlotPairs(box, sys.subgraphSet, sys.tangentCirclePairs);

    // Eş Uzunluk: boy değişimi kullanıcının AÇIK isteği — gauge tercihi eklenmemeli.
    for (const auto& gc : box->geometricConstraints) {
        if (gc.type != GC_EQUAL_LENGTH) continue;
        if (dynamic_cast<Line*>(gc.shape))  sys.lengthCoupledLines.insert(gc.shape);
        if (dynamic_cast<Line*>(gc.shapeB)) sys.lengthCoupledLines.insert(gc.shapeB);
    }
    return;
}

std::vector<double> ConstraintSolver::snapshotSubgraph(const std::vector<Shape*>& subgraph) {
    std::vector<double> snap;
    for (Shape* s : subgraph) {
        const int n = channelCountFor(s);
        for (int c = 0; c < n; ++c) snap.push_back(liveChannel(s, c));
    }
    return snap;
}

void ConstraintSolver::restoreSubgraph(const std::vector<Shape*>& subgraph,
                                       const std::vector<double>& snap) {
    size_t k = 0;
    for (Shape* s : subgraph) {
        const int n = channelCountFor(s);
        if (k + (size_t)n > snap.size()) return;      // uyumsuz anlık görüntü: dokunma
        if (auto* line = dynamic_cast<Line*>(s)) {
            line->updateFromGrip(START_POINT, snap[k+0], snap[k+1], 0.0f, 0.0f);
            line->updateFromGrip(END_POINT,   snap[k+2], snap[k+3], 0.0f, 0.0f);
            line->setupGPU();
        } else if (auto* arc = dynamic_cast<Arc*>(s)) {
            GeometricConstraints::setCircleCenter(s, snap[k+0], snap[k+1]);
            GeometricConstraints::setCircleRadius(s, snap[k+2]);
            // n == 3 yalnızca TAM DAİRE yayda olur; orada açı kanalları yoktur.
            if (n >= 4) arc->setStartAngleKeepingSweep(snap[k+3]);
            if (n >= 5) arc->setSweepAngleKeepingStart(snap[k+4]);
            s->setupGPU();
        } else if (n == 3) {
            GeometricConstraints::setCircleCenter(s, snap[k+0], snap[k+1]);
            GeometricConstraints::setCircleRadius(s, snap[k+2]);
            s->setupGPU();
        } else if (auto* point = dynamic_cast<Point*>(s)) {
            point->updateFromGrip(BODY_POINT, snap[k+0], snap[k+1], 0.0f, 0.0f);
            point->setupGPU();
        } else if (auto* el = dynamic_cast<Ellipse*>(s)) {
            el->updateFromGrip(CENTER_POINT_ELLIPSE, snap[k+0], snap[k+1], 0.0f, 0.0f);
            el->rx = snap[k+2];
            el->ry = snap[k+3];
            // Tutamaçlar ve gövde de geri dönmeli; yalnızca alanları yazmak onları eski yerinde bırakır.
            el->body->updateGeometry(el->cx, el->cy, el->rx, el->ry);
            el->rxPoint->updatePosition(el->cx + el->rx, el->cy);
            el->ryPoint->updatePosition(el->cx, el->cy + el->ry);
            el->setupGPU();
        }
        k += (size_t)n;
    }
}

void ConstraintSolver::collectSlotPairs(ShapeBox* box, const std::set<Shape*>& subgraphSet,
                                        std::vector<std::pair<Shape*, Shape*>>& out,
                                        int minSharedTangents, Shape* onlyWith) {
    {
        std::map<Shape*, std::vector<Shape*>> circlesOfLine;
        for (const auto& gc : box->geometricConstraints) {
            if (gc.type != GC_TANGENT || !gc.shape || !gc.shapeB) continue;
            const bool aCircle = isCircleLike(gc.shape);
            const bool bCircle = isCircleLike(gc.shapeB);
            if (aCircle == bCircle) continue;                 // daire-daire teğetliği DEĞİL
            Shape* circle = aCircle ? gc.shape : gc.shapeB;
            Shape* line   = aCircle ? gc.shapeB : gc.shape;
            if (!subgraphSet.count(circle)) continue;
            circlesOfLine[line].push_back(circle);
        }
        // ► EN AZ İKİ ORTAK TEĞET şartı. Bu, kuralı "slot"a daraltan ayrımdır:
        //   - Bir SLOT'ta iki daire HEM üst HEM alt çizgiye teğettir → kapalı bir şekil,
        //     merkez mesafesi gerçek bir gauge serbestliği.
        //   - Ortak TEK çizgiye teğet daireler (ör. bir rayın üzerinde dizili daireler)
        //     böyle bir çift DEĞİLDİR; onların mesafesi zaten serbest olmalı.
        // Bu şart olmadan kural PATLIYOR: perf testinde 60 daire aynı raya teğet ve
        // C(60,2) = 1770 çift üretiliyordu — 1770 ek yumuşak satır Jacobian'ın seyrekliğini
        // yok ediyor, test paketi 10 dakikada bitmiyordu (ÖLÇÜLDÜ).
        std::map<std::pair<Shape*, Shape*>, int> sharedTangents;
        for (const auto& kv : circlesOfLine)
            for (size_t i = 0; i < kv.second.size(); ++i)
                for (size_t j = i + 1; j < kv.second.size(); ++j) {
                    Shape* A = kv.second[i]; Shape* B = kv.second[j];
                    if (A == B) continue;
                    if (onlyWith && A != onlyWith && B != onlyWith) continue;
                    if (A > B) std::swap(A, B);
                    sharedTangents[{A, B}]++;
                }
        for (const auto& kv : sharedTangents) {
            if (kv.second < minSharedTangents) continue;
            Shape* A = kv.first.first; Shape* B = kv.first.second;
            // Eş Merkezli çift ZATEN üst üste olmak zorunda — direnmek yanlış.
            if (box->hasGeometricConstraintPair(A, B, GC_CONCENTRIC)) continue;
            out.push_back({A, B});
        }
    }
}

// Cholesky (L·Lᵀ) çözücü — YALNIZCA simetrik pozitif-tanımlı (SPD) sistemler için
// geçerli. solveConstraints'teki TEK çağıran JtJ+lambda·I+anchor·I veriyor:
// JᵀJ her zaman pozitif-yarı-tanımlı, +lambda·I (lambda hiçbir zaman sıfıra inmiyor,
// tabanı 1e-9) bunu her zaman KESİN SPD yapıyor. Genel pivotlu Gauss elemeye göre
// (aşağıdaki solveLinearSystemN) aynı O(n³) asimptotik karmaşıklıkta ama ~2-3× daha
// küçük sabit çarpan (pivot arama/takas yok, üst üçgen yarısı hesaplanmıyor) —
// büyük bağlı bileşenlerde (bkz. CONTEXT.md "Çözücü performansı") bu, sürükleme
// karesi başına ölçülen sürenin ASIL kaynağı olan O(n³) doğrusal çözümü hızlandırır.
// SPD olmayan bir matris verilirse (kök altına negatif/sıfır bir sayı denk gelirse)
// sessizce false döner; çağıran genel Gauss elemeye düşer — davranış hiçbir zaman
// değişmez, sadece SPD durumda daha hızlıdır.
static bool choleskySolve(const std::vector<std::vector<double>>& A, const std::vector<double>& b,
                          std::vector<double>& outX) {
    size_t n = b.size();
    std::vector<std::vector<double>> L(n, std::vector<double>(n, 0.0));
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = 0; j <= i; ++j) {
            double sum = A[i][j];
            for (size_t k = 0; k < j; ++k) sum -= L[i][k] * L[j][k];
            if (i == j) {
                if (sum <= 0.0) return false; // SPD değil (ya da sayısal olarak çok yakın)
                L[i][j] = std::sqrt(sum);
            } else {
                L[i][j] = sum / L[j][j];
            }
        }
    }
    // L·y = b (ileri yerine koyma)
    std::vector<double> y(n);
    for (size_t i = 0; i < n; ++i) {
        double sum = b[i];
        for (size_t k = 0; k < i; ++k) sum -= L[i][k] * y[k];
        y[i] = sum / L[i][i];
    }
    // Lᵀ·x = y (geri yerine koyma)
    outX.assign(n, 0.0);
    for (size_t ri = n; ri-- > 0; ) {
        double sum = y[ri];
        for (size_t c = ri + 1; c < n; ++c) sum -= L[c][ri] * outX[c];
        outX[ri] = sum / L[ri][ri];
    }
    return true;
}

bool ConstraintSolver::solveLinearSystemN(std::vector<std::vector<double>> A, std::vector<double> b,
                                          std::vector<double>& outX) {
    if (choleskySolve(A, b, outX)) return true;

    size_t n = b.size();
    outX.assign(n, 0.0);
    for (size_t col = 0; col < n; ++col) {
        size_t piv = col;
        for (size_t r = col + 1; r < n; ++r)
            if (std::fabs(A[r][col]) > std::fabs(A[piv][col])) piv = r;
        if (std::fabs(A[piv][col]) < 1e-12) return false;
        if (piv != col) { std::swap(A[piv], A[col]); std::swap(b[piv], b[col]); }
        for (size_t r = col + 1; r < n; ++r) {
            double f = A[r][col] / A[col][col];
            for (size_t c = col; c < n; ++c) A[r][c] -= f * A[col][c];
            b[r] -= f * b[col];
        }
    }
    for (size_t ri = n; ri-- > 0; ) {
        double s = b[ri];
        for (size_t c = ri + 1; c < n; ++c) s -= A[ri][c] * outX[c];
        outX[ri] = s / A[ri][ri];
    }
    return true;
}

// Eşlenik Gradyan (Conjugate Gradient) — A = JtJbase(seyrek) + lambda·I sistemini
// (KESİN SPD, choleskySolve'daki AYNI gerekçeyle) matrisi HİÇ n×n YOĞUN
// MATERYALİZE ETMEDEN çözer — matVec, JtJbase'in seyrek (nzCols-tabanlı, satır
// başına ~sabit-küçük komşu) satırlarını doğrudan kullanır, O(nnz) (n² veya n³
// DEĞİL). Büyük/uzun bağlı bileşenlerde (bkz. CONTEXT.md "Sparse Jacobian" —
// N=250 daire zincirinde, Jacobian seyrekleştirildikten SONRA bile YOĞUN JtJ
// kopyalama+çözümü ~2.4 saniyeye mal oluyordu) ASIL kalan darboğaz buydu.
// Yakınsamazsa (nadir — anchor+lambda düzenlileştirmesi SPD sistemi iyi koşullu
// tutuyor) false döner; çağıran YOĞUN solveLinearSystemN'e GÜVENLE düşer (davranış
// hiçbir zaman bozulmaz, sadece seyrek durumda çok daha hızlıdır).
static bool conjugateGradientSolve(const std::vector<std::unordered_map<size_t,double>>& JtJbase,
                                   double lambda, const std::vector<double>& rhs,
                                   std::vector<double>& outX) {
    size_t n = rhs.size();
    auto matVec = [&](const std::vector<double>& v, std::vector<double>& out) {
        out.assign(n, 0.0);
        for (size_t a = 0; a < n; ++a) {
            double s = lambda * v[a];
            for (const auto& kv : JtJbase[a]) s += kv.second * v[kv.first];
            out[a] = s;
        }
    };
    // KÖŞEGEN (Jacobi) ÖN KOŞULLANDIRMA (2026-11-26, E yavaşlık). Ön koşulsuz CG kötü ölçekli sistemde (0.005 boylu
    // çizgi + 1e-6'lık çapa ağırlıkları aynı bileşende) 500 yinelemede yakınsamıyor, her LM adımı yoğun
    // solveLinearSystemN'e düşüyordu — ölçüldü (rastgele senaryo tohum 31 adım 26, n = 516): tek Açı işleminde 518 yoğun
    // çözüm × ~21 ms. Yakınsama ölçütü AYNI (gerçek artık r, mutlak |r|² < 1e-20); yalnız arama yönü z = D⁻¹r'den.
    std::vector<double> invD(n, 1.0);
    for (size_t a = 0; a < n; ++a) {
        auto it = JtJbase[a].find(a);
        const double d = lambda + (it != JtJbase[a].end() ? it->second : 0.0);
        if (d > 0.0 && std::isfinite(d)) invD[a] = 1.0 / d;
    }
    outX.assign(n, 0.0);
    std::vector<double> r = rhs;
    double rr = 0.0; for (double ri : r) rr += ri * ri;
    if (rr < 1e-24) return true; // rhs ~ 0, çözüm zaten x=0
    std::vector<double> z(n), p(n);
    for (size_t i = 0; i < n; ++i) z[i] = invD[i] * r[i];
    p = z;
    double rzold = 0.0; for (size_t i = 0; i < n; ++i) rzold += r[i] * z[i];

    std::vector<double> Ap(n);
    int maxIters = (int)std::min<size_t>(500, n * 2 + 20);
    for (int iter = 0; iter < maxIters; ++iter) {
        matVec(p, Ap);
        double pAp = 0.0; for (size_t i = 0; i < n; ++i) pAp += p[i] * Ap[i];
        if (!(std::fabs(pAp) > 1e-300)) return false; // sayısal olarak bozuk — dense'e düş
        double alpha = rzold / pAp;
        for (size_t i = 0; i < n; ++i) outX[i] += alpha * p[i];
        for (size_t i = 0; i < n; ++i) r[i] -= alpha * Ap[i];
        double rsnew = 0.0; for (double ri : r) rsnew += ri * ri;
        if (rsnew < 1e-20) return true;
        for (size_t i = 0; i < n; ++i) z[i] = invD[i] * r[i];
        double rznew = 0.0; for (size_t i = 0; i < n; ++i) rznew += r[i] * z[i];
        if (!(std::fabs(rzold) > 1e-300)) return false;
        double beta = rznew / rzold;
        for (size_t i = 0; i < n; ++i) p[i] = z[i] + beta * p[i];
        rzold = rznew;
    }
    return false; // maxIters'a ulaşıldı, tam yakınsamadı — dense'e güvenle düş
}

// evalResiduals() bu dosyada DEĞİL — kısıtlama denklemleri
// constraints/solver/ConstraintResiduals.cpp içinde.

// Renk-tabanlı (graph-coloring) seyrek Jacobian inşası için: her bilinmeyenin hangi
// "renk"te olduğunu (aynı anda GÜVENLE pertürbe edilebilecek bilinmeyenler AYNI
// renkte) ve hangi ŞEKLE ait olduğunu hesaplar. Standart, kanıtlanmış bir sayısal
// teknik (Curtis-Powell-Reid tarzı seyrek Jacobian tahmini) — evalResiduals'ın
// GERÇEK residual formüllerine hiç dokunmuyor, bkz. CONTEXT.md "Sparse Jacobian".
//
// "Çakışma" (farklı renk ZORUNLULUĞU) iki durumda oluşur:
//   (a) İki bilinmeyen AYNI şekle aitse (örn. bir Ring'in cx/cy/r'si) — ikisini
//       birden pertürbe edip TEK bir farkla ayrı ayrı türev çıkaramayız.
//   (b) İki bilinmeyen (rowDeps'e göre) AYNI residual satırında BİRLİKTE geçen
//       FARKLI şekillere aitse (örn. iki komşu teğet dairenin merkezleri).
// rowDeps satır-düzeyinde ŞEKİL bazında tutulduğundan (kanal bazında değil, bilinçli
// bir üst-yaklaşıklama — bkz. ConstraintResiduals.cpp'deki pushRow yorumu) bu kontrol
// GÜVENLİDİR: eksik bir kenar YANLIŞ (renklendirmede çakışma → yanlış Jacobian)
// sonuç verirken, fazladan bir kenar sadece renk sayısını hafifçe artırır.
void ConstraintSolver::buildJacobianColoring(const ConstraintSystem& sys,
                                             const std::vector<std::vector<Shape*>>& rowDeps,
                                             std::vector<int>& colorOf, int& numColors,
                                             std::vector<Shape*>& shapeOfUnknown) {
    size_t n = sys.x.size();
    shapeOfUnknown.assign(n, nullptr);
    for (const auto& kv : sys.indexOf) shapeOfUnknown[kv.second] = kv.first.first;

    std::map<Shape*, std::vector<size_t>> unknownsOfShape;
    for (size_t j = 0; j < n; ++j) unknownsOfShape[shapeOfUnknown[j]].push_back(j);

    std::vector<std::vector<size_t>> adj(n);
    auto addEdge = [&](size_t a, size_t b) {
        if (a == b) return;
        adj[a].push_back(b);
        adj[b].push_back(a);
    };
    for (const auto& kv : unknownsOfShape) {
        const auto& idxs = kv.second;
        for (size_t i = 0; i < idxs.size(); ++i)
            for (size_t k = i + 1; k < idxs.size(); ++k)
                addEdge(idxs[i], idxs[k]);
    }
    for (const auto& deps : rowDeps) {
        std::vector<size_t> rowUnknowns;
        for (Shape* s : deps) {
            auto it = unknownsOfShape.find(s);
            if (it != unknownsOfShape.end())
                rowUnknowns.insert(rowUnknowns.end(), it->second.begin(), it->second.end());
        }
        for (size_t i = 0; i < rowUnknowns.size(); ++i)
            for (size_t k = i + 1; k < rowUnknowns.size(); ++k)
                addEdge(rowUnknowns[i], rowUnknowns[k]);
    }

    // Açgözlü (greedy) renklendirme: her düğüme, komşularının kullanmadığı en küçük rengi ata.
    colorOf.assign(n, -1);
    std::vector<bool> usedColor;
    for (size_t v = 0; v < n; ++v) {
        usedColor.assign(usedColor.size(), false);
        for (size_t nb : adj[v]) {
            int c = colorOf[nb];
            if (c < 0) continue;
            if ((size_t)c >= usedColor.size()) usedColor.resize(c + 1, false);
            usedColor[c] = true;
        }
        int c = 0;
        while (c < (int)usedColor.size() && usedColor[c]) c++;
        colorOf[v] = c;
    }
    numColors = 0;
    for (int c : colorOf) numColors = std::max(numColors, c + 1);
}


// MERKEZİ FARK JACOBIAN'I (2026-12-04, metamorfik tohum 100; kullanıcı kararı "reddi yeniden dene"). LM Jacobian'ı İLERİ
// fark (kJacobianEps 1e-3): aynada ileri adım öbür tarafın GERİ adımına denk düşer, O(ε) yanlılık serbest çözümü ~1e-3 kaydırır
// ve kimi zaman çözülebilir bir isteği bir tarafta "çelişiyor" diye reddettirir (ölçüldü: Nokta Şekil Üzerinde A'da RET, aynada
// 1.4e-12 ile KABUL; merkezi farkla ikisi de kabul). Merkezi fark varsayılan YAPILMADI: tekil konumlarda (eşmerkezli teğet
// d = 0, 180° açı, Kol 30°…) F(x+ε) ile F(x−ε) birbirini götürüp türev 0 çıkıyor, ileri farkın tek yönlü bakışı o kilidi
// kendiliğinden kırıyordu (ölçüldü: 8 test kırıldı). Bu yüzden yalnız bir İŞLEMİN SON ret kararından sonra, işlemin bütün deneme
// dizisi bir kez daha bu kapsamda koşturulur (ör. PointOnShapeConstraint::addPointOnShape). Çekirdek solveAndCommitOrReject'e
// konmadı: araçların ARA denemeleri (önce hedef donuk, olmazsa serbest) de ondan geçiyor; ara reti kurtarmak aracın yolunu
// değiştirdi (ölçüldü: metamorfik tohum 170 yeni ayrışma) ve her işlemde onlarca ek çözüm koşturdu.
int ConstraintSolver::sCentralJacobianDepth = 0;

// Yarıçap sıfıra, süpürme 0'a (yay yok olur) ya da 2π'ye (tam daireye kapanır) varmasın — bkz. kMinArcSweep. Tam daireye dönen
// yayın kanal sayısı 5'ten 3'e iner; ret yolundaki restoreSubgraph anlık görüntüyü yanlış şekillere dağıtıyordu (2026-12-21).
static void clampCircleChannels(const ConstraintSystem& sys, std::vector<double>& x) {
    for (const auto& kv : sys.indexOf) {
        double& v = x[kv.second];
        if (kv.first.second == 2 && ConstraintSolver::isCircleLike(kv.first.first) && v < 1e-3) v = 1e-3;
        if (kv.first.second == 4)
            v = std::min(std::max(v, ConstraintSolver::kMinArcSweep + 0.0), 2.0 * M_PI - ConstraintSolver::kMinArcSweep);
    }
}

double ConstraintSolver::solveConstraints(ShapeBox* box, Shape* anchor,
                                          Shape* fixedShape, bool wholeShapeFixed, ShapeType fixedPart,
                                          ConstraintSystem& sys, bool dragging,
                                          const std::vector<std::pair<Shape*, Shape*>>* extraCirclePairGauge,
                                          bool freeArcSweeps) {
    buildUnknownVector(box, anchor, fixedShape, wholeShapeFixed, fixedPart, sys, freeArcSweeps);
    sys.dragging = dragging;
    // Bu çözüme ÖZGÜ gauge çiftleri (bkz. bildirimdeki yorum) — kalıcı listenin ÜSTÜNE,
    // yalnızca ikisi de alt-graftaysa ve zaten yoksa eklenir.
    if (extraCirclePairGauge) {
        for (auto pr : *extraCirclePairGauge) {
            if (!sys.subgraphSet.count(pr.first) || !sys.subgraphSet.count(pr.second)) continue;
            if (pr.first > pr.second) std::swap(pr.first, pr.second);
            if (std::find(sys.tangentCirclePairs.begin(), sys.tangentCirclePairs.end(), pr) ==
                sys.tangentCirclePairs.end())
                sys.tangentCirclePairs.push_back(pr);
        }
    }
    // Sürüklenen GRIP'e ÇAKIŞIK (kaynaklı) şekiller: bunlar parmağı BİREBİR takip
    // etmek ZORUNDA, dolayısıyla "dokunulmayan şekli yerinde tut" çapa takviyesinden
    // MUAF tutulurlar (aksi halde kaynak noktası açılır ve komşu çizgi gerilir).
    // GÖVDE sürüklemesinde (ya da fixedPart yokken) şeklin TÜM grip'leri parmakla
    // birlikte rijit gider; o yüzden HERHANGİ bir grip'ine çakışık olan şekiller muaftır.
    std::set<Shape*> weldedToDraggedGrip;
    if (dragging && anchor) {
        bool wholeShape = (fixedPart == NONE || fixedPart == BODY_LINE || fixedPart == BODY_ARC ||
                           fixedPart == BODY_RING || fixedPart == BODY_ELLIPSE || fixedPart == BODY_POINT);
        for (const auto& g : box->coincidentGroups) {
            bool hasDragged = false;
            for (const auto& m : g.members)
                if (m.first == anchor && (wholeShape || m.second == fixedPart)) { hasDragged = true; break; }
            if (!hasDragged) continue;
            for (const auto& m : g.members) weldedToDraggedGrip.insert(m.first);
        }
    }
    size_t n = sys.x.size();
    if (n == 0) {
        // Serbest bilinmeyen yok (örn. TEK bir noktayı sürüklerken: iki kanalı da donmuş,
        // alt-grafta başka şekil yok). Bu "kısıtlamalar sağlanıyor" DEMEK DEĞİLDİR —
        // eskiden 0.0 dönülüyordu ve eksene/orijine mesafe ölçüsü verilmiş bir noktayı
        // sürüklemek sessizce kabul ediliyordu (2026-08-22'de bildirildi). Denklem
        // çözülemese de CANLI geometride residual ÖLÇÜLEBİLİR; çağıran (sürüklemede
        // enforceConstraints*) buna bakıp ikinci faza geçer.
        std::vector<double> F;
        std::vector<char> softRows;
        evalResiduals(box, sys, sys.x, F, nullptr, &softRows);
        double s = 0.0;
        for (size_t i = 0; i < F.size(); ++i) if (!softRows[i]) s += F[i] * F[i];
        return std::sqrt(s);
    }
    sys.x0 = sys.x;

    // İKİNCİ FAZ PARMAK ÇEKİŞİ (2026-11-14, 43. teknik resim — dört çubuk). Hiçbir kanal donmadan
    // (fixedShape yok) sürüklenen grip'in kanalları parmağa GÜÇLÜ çapalanır. Eskiden ikinci fazda
    // sürüklenen şeklin bütün kanalları ×1e-3 (zayıf), boştakiler ×40 idi: parmak erişilebilir
    // kümenin DIŞINDAYKEN (krank ucu 20'lik çemberde, parmak 22'de — gerçek parmak hep böyle)
    // uzlaşma "hiçbir şeyi oynatma" oluyor, krank parmak 60° ilerlerken yerinde kalıyor, sonra
    // 100° sıçrıyordu. Artık sonuç parmağın erişilebilir kümeye izdüşümü (SolidWorks/FreeCAD).
    std::vector<char> fingerPull(sys.x.size(), 0);
    // GÖVDE sürüklemesinde de uygulanır (2026-11-15, 46. teknik resim — krank-biyel): parmak yalnız
    // X boyunca kayabilen pistonu kenarından tutup çekerken ±2 birim Y sapınca (gerçek parmak hep
    // sapar) birinci faz çelişiyor, ikinci fazda sürüklenen şeklin çapası ×1e-3 / boştakiler ×40
    // olduğundan "hiçbir şeyi oynatma" kazanıyor, piston yerinden kıpırdamıyordu (parmak tam yatay
    // giderse 15 birim ilerliyordu). Çekişle sonuç parmağın erişilebilir kümeye izdüşümü; bütün
    // paket aynen geçiyor. (2026-11-14'te ölçülüp elenen şey ×1e4 çekişle birlikte denenmiş hâliydi.)
    if (dragging && anchor && !fixedShape && fixedPart != NONE)
        for (const auto& kv : sys.indexOf)
            if (kv.first.first == anchor && isDragChannelFixed(anchor, kv.first.second, fixedPart))
                fingerPull[kv.second] = 1;

    // Satır düzeni (dolayısıyla hangi satırın YUMUŞAK olduğu) kısıtlama listesine
    // bağlıdır, x'e DEĞİL — bu yüzden maske bir kez alınıp iterasyon boyunca kullanılır.
    std::vector<char> softRows;
    auto residualNormOf = [&softRows](const std::vector<double>& F) {
        double s = 0.0;
        for (size_t i = 0; i < F.size(); ++i) if (i >= softRows.size() || !softRows[i]) s += F[i] * F[i];
        return std::sqrt(s);
    };

    std::vector<double> F0;
    evalResiduals(box, sys, sys.x, F0, nullptr, &softRows);
    if (F0.empty()) return 0.0;
    size_t m = F0.size();
    double normCur = residualNormOf(F0);
    double lambda = kLambdaInit;

    // SÜRÜKLEMEDE CİLALAMA (2026-11-14, 43. teknik resim — dört çubuk mekanizması). Çapa terimi
    // bir sönüm DEĞİL, kalıcı bir yanlılıktır (JtF += w·(x − x0)): yakınsanan nokta "kısıtları
    // sağla" ile "kare başındaki konumda kal" arasında bir UZLAŞMADIR ve sert kısıtlar tam
    // sağlanmaz. Parmak kalkınca da bir son çözüm yok (InputHandler ACTION_UP yalnız pushState).
    // Ölçüldü: krank ucu tam tur sürüklenince boylar 9.9e-3, eklemler 2.3e-2 açık kalıyordu
    // (0.001 mm ölçütünün 10–20 katı). Ana döngü bitince, kabul edilebilir bir sonuçtan
    // başlayarak çapası ve yumuşak satırları her adımda 100'de birine inen birkaç LM adımı daha
    // atılır: kare başındaki konuma (x0) çapa metriğinde en yakın TAM çözüme iner (aşağıda).
    bool polishing = false;
    double polishScale = 1.0;
    auto startPolish = [&]() {
        if (!dragging || polishing || normCur < 1e-9) return false;
        polishing = true;
        lambda = kLambdaInit;
        return true;
    };
    for (int iter = 0; ; ++iter) {
        if (iter >= (polishing ? kDragPolishIterations : kMaxIterations) || normCur < 1e-9) {
            if (!startPolish()) break;
            iter = 0;
        }
        if (polishing) polishScale *= 1e-2;

        // Renk-tabanlı (graph-coloring) SEYREK Jacobian — bkz. yukarıdaki
        // buildJacobianColoring yorumu ve CONTEXT.md "Sparse Jacobian". Önceki turda
        // (ileri-fark) n=181 evalResiduals çağrısına ~%84 zaman harcanıyordu; kısıtlama
        // grafiği yerel/seyrek olduğundan (her residual sadece 1-2 komşu şekle bağlı)
        // HİÇBİR residual'ı PAYLAŞMAYAN bilinmeyenler AYNI ANDA pertürbe edilip TEK bir
        // evalResiduals çağrısıyla ölçülebiliyor — evalResiduals'ın KENDİSİ hiç
        // değişmedi, sadece kaç kez ve hangi pertürbasyon deseniyle çağrıldığı değişti.
        // rowDeps (F0'la BİRLİKTE, sys.x DEĞİŞMEDEN yeniden hesaplanıyor — ucuz, TEK
        // çağrı, n'e göre DEĞİL) her dış iterasyonda tazelenir çünkü F0 bir önceki
        // iterasyonda değişmiş olabilir.
        std::vector<std::vector<Shape*>> rowDeps;
        evalResiduals(box, sys, sys.x, F0, &rowDeps);
        if (rowDeps.size() != m) break;   // savunma: bkz. evalResiduals SATIR DÜZENİ

        std::vector<int> colorOf;
        int numColors;
        std::vector<Shape*> shapeOfUnknown;
        buildJacobianColoring(sys, rowDeps, colorOf, numColors, shapeOfUnknown);

        // Şekil -> o şekle ait bilinmeyen indeksleri VE o şekli deps'inde barındıran
        // satırlar — hem Jacobian dağıtımı (aşağıda) hem JtJ kurulumu (daha aşağıda,
        // nzCols) için TEK kaynak.
        std::map<Shape*, std::vector<size_t>> unknownsOfShape;
        for (size_t j = 0; j < n; ++j) unknownsOfShape[shapeOfUnknown[j]].push_back(j);
        std::map<Shape*, std::vector<size_t>> rowsOfShape;
        for (size_t i = 0; i < rowDeps.size(); ++i)
            for (Shape* s : rowDeps[i]) rowsOfShape[s].push_back(i);
        // Satır -> o satırın GERÇEKTEN etkilediği (sıfır olmayan) bilinmeyen indeksleri.
        // JtJ kurulumunun n'e göre DEĞİL, satır başına ~sabit sayıda komşuya göre
        // ölçeklenmesi için — bkz. aşağıdaki yorum (2026-08-27, N=250'de bulunan darboğaz).
        std::vector<std::vector<size_t>> nzCols(m);
        for (size_t i = 0; i < rowDeps.size(); ++i)
            for (Shape* s : rowDeps[i]) {
                auto it = unknownsOfShape.find(s);
                if (it != unknownsOfShape.end())
                    nzCols[i].insert(nzCols[i].end(), it->second.begin(), it->second.end());
            }

        std::vector<std::vector<double>> J(m, std::vector<double>(n, 0.0));
        std::vector<double> xBase = sys.x;
        const bool central = sCentralJacobianDepth > 0;   // bkz. CentralJacobianScope
        for (int c = 0; c < numColors; ++c) {
            for (size_t j = 0; j < n; ++j) if (colorOf[j] == c) sys.x[j] = xBase[j] + kJacobianEps;
            std::vector<double> Fp, Fm;
            evalResiduals(box, sys, sys.x, Fp);
            if (central && Fp.size() == m) {
                for (size_t j = 0; j < n; ++j) if (colorOf[j] == c) sys.x[j] = xBase[j] - kJacobianEps;
                evalResiduals(box, sys, sys.x, Fm);
            }
            // Savunma: satır düzeni değiştiyse (bkz. evalResiduals) Jacobian kurulamaz.
            if (Fp.size() != m || (central && Fm.size() != m)) {
                for (size_t j = 0; j < n; ++j) sys.x[j] = xBase[j];
                return normCur;
            }
            for (size_t j = 0; j < n; ++j) if (colorOf[j] == c) sys.x[j] = xBase[j];

            for (size_t j = 0; j < n; ++j) {
                if (colorOf[j] != c) continue;
                auto it = rowsOfShape.find(shapeOfUnknown[j]);
                if (it == rowsOfShape.end()) continue;
                for (size_t i : it->second)
                    J[i][j] = central ? (Fp[i] - Fm[i]) / (2.0 * kJacobianEps) : (Fp[i] - F0[i]) / kJacobianEps;
            }
        }

        // JtJ = JᵀJ kurulumu — SEYREK temsil (satır başına ~sabit-küçük: 1-2 komşu
        // şeklin kanalları), n×n YOĞUN matris HİÇ MATERYALİZE EDİLMİYOR. sadece satır
        // i'nin GERÇEKTEN etkilediği sütunlar (nzCols[i]) üzerinde çalışıyor — n'e
        // göre DEĞİL. (Önceki hâli, Jacobian seyrekleştirildikten SONRA bile dense n×n
        // kopyalama+çözüm yüzünden 250 daireli sahnede ~2.4 saniyeye mal oluyordu —
        // bkz. CONTEXT.md "Sparse Jacobian", aşağıdaki CG çözücüsü asıl kalan
        // darboğazı hedefliyor.)
        std::vector<std::unordered_map<size_t,double>> JtJbase(n);
        std::vector<double> JtF(n, 0.0);
        for (size_t i = 0; i < m; ++i) {
            // Yumuşak satırlar (tercihler: boyu koru, rijit git …) cilalamada çapayla AYNI oranda
            // zayıflar — onlar da "nereye inileceğini" seçer; atlanınca serbest çizgiler gerildi.
            const double rw = (polishing && i < softRows.size() && softRows[i]) ? polishScale : 1.0;
            for (size_t a : nzCols[i]) {
                JtF[a] += rw * J[i][a] * F0[i];
                for (size_t b : nzCols[i]) JtJbase[a][b] += rw * J[i][a] * J[i][b];
            }
        }
        // Çapa terimini SABİT bir büyüklük yerine HER bilinmeyenin KENDİ doğal
        // "sertliğine" (JtJbase[i][i], o an kısıtlamalardan gelen katkı) ORANTILI
        // uyguluyoruz (bkz. CONTEXT.md "kAnchorWeightSq kalibrasyonu" — dünya ölçeği
        // kalibrasyonu deneyi). Kısıtlama residual'larının (mesafe/açı farkları)
        // Jacobian'ı zaten boyutsuz (O(1), dünya ölçeğinden bağımsız) olduğundan
        // JtJbase[i][i] de ölçekten bağımsız kalıyor — çapayı ONA oranlamak
        // (SABİT bir ORAN, `kAnchorWeightRatio`) her dünya ölçeğinde AYNI orantılı
        // davranışı veriyor. Deneysel doğrulama: az-belirlenmiş regresyon senaryosu
        // (test_underdetermined_does_not_degenerate) eskiden ölçek=1'de %187 büyürken
        // ölçek=1000+'de HİÇ hareket etmiyordu (çapa orantısız BASKIN oluyordu); bu
        // değişiklikten sonra TÜM ölçeklerde aynı orana yakınsıyor.
        for (size_t i = 0; i < n; ++i) {
            double diagScale = JtJbase[i][i] > 0.0 ? JtJbase[i][i] : 1.0;
            double anchorW = kAnchorWeightRatio * diagScale;
            if (dragging && anchor && i < shapeOfUnknown.size() && shapeOfUnknown[i] != anchor &&
                !weldedToDraggedGrip.count(shapeOfUnknown[i]))
                anchorW *= kIdleAnchorMultiplier;
            else if (dragging && anchor && i < shapeOfUnknown.size() && shapeOfUnknown[i] == anchor)
                anchorW *= (fingerPull[i] ? kDragFingerPullMultiplier   // ikinci faz: grip parmağa
                                          : kDraggedAnchorMultiplier);  // parmağın altındaki şekil serbestçe uysun
            // Cilalamada çapa SÜREKLİLİKLE zayıflar (ceza devamı): limit, x0'a çapa metriğinde EN
            // YAKIN tam çözümdür. Çapa hiç kaldırılmasaydı (ya da yalnız adım metriği olsaydı)
            // uzlaşmanın KENDİSİNE en yakın çözüme inilirdi: ilk adımın yan etkileri (ör. eğilen
            // rayla kayan, kısıtsız aynalı kopya) geri alınmaz, kare kare birikirdi (ölçüldü:
            // kopya 20 karede 1.2 kaydı).
            // Sönüm (JtJ) tarafı 1e-6'nın altına inmez: hiçbir kısıtın tutmadığı yönlerde (ör. rayın
            // boyu serbest ucu) 1e-30'a inen çapa düzenlemeyi kaldırıyor, ucu kare başına 12 birim
            // kaydırıyordu. Yanlılık (JtF) sıfıra iner — sabit nokta yine TAM çözümdür.
            JtJbase[i][i] += anchorW * std::max(polishScale, 1e-6);
            JtF[i] += anchorW * polishScale * (sys.x[i] - sys.x0[i]);
        }

        bool improved = false;
        for (int retry = 0; retry < kMaxLambdaRetries; ++retry) {
            std::vector<double> rhs(n);
            for (size_t i = 0; i < n; ++i) rhs[i] = -JtF[i];
            std::vector<double> delta;
            // Önce SEYREK çözücü (CG) denenir — matrisi hiç n×n yoğun materyalize
            // etmeden, O(nnz) maliyetle. Yakınsamazsa (nadir) dense'e GÜVENLE düşülür
            // (davranış hiçbir zaman bozulmaz, sadece seyrek durumda çok daha hızlı).
            if (!conjugateGradientSolve(JtJbase, lambda, rhs, delta)) {
                std::vector<std::vector<double>> JtJ(n, std::vector<double>(n, 0.0));
                for (size_t a = 0; a < n; ++a) {
                    JtJ[a][a] = lambda;
                    for (const auto& kv : JtJbase[a]) JtJ[a][kv.first] += kv.second;
                }
                if (!solveLinearSystemN(JtJ, rhs, delta)) { lambda *= 10.0; continue; }
            }

            std::vector<double> xTry = sys.x;
            for (size_t i = 0; i < n; ++i) xTry[i] += delta[i];
            clampCircleChannels(sys, xTry);

            std::vector<double> Ftry;
            evalResiduals(box, sys, xTry, Ftry);
            // Farklı düzendeki bir artığın normu karşılaştırılamaz → adımı reddet.
            if (Ftry.size() != m) { lambda *= 5.0; continue; }
            double normTry = residualNormOf(Ftry);

            if (normTry <= normCur) {
                double moveSq = 0.0;
                for (size_t i = 0; i < n; ++i) { double d = xTry[i] - sys.x[i]; moveSq += d * d; }
                sys.x = xTry;
                F0 = Ftry;
                normCur = normTry;
                lambda = std::max(lambda / 3.0, 1e-9);
                improved = (moveSq > 1e-12);
                break;
            }
            lambda *= 5.0;
        }
        if (!improved) {
            if (!startPolish()) break;
            iter = -1;
        }
    }

    return normCur;
}

void ConstraintSolver::commitConstraintSystem(const ConstraintSystem& sys) {
    for (Shape* s : sys.subgraphShapes) {
        if (auto* line = dynamic_cast<Line*>(s)) {
            auto it0 = sys.indexOf.find({s, 0}), it1 = sys.indexOf.find({s, 1});
            auto it2 = sys.indexOf.find({s, 2}), it3 = sys.indexOf.find({s, 3});
            if (it0 == sys.indexOf.end() && it1 == sys.indexOf.end() &&
                it2 == sys.indexOf.end() && it3 == sys.indexOf.end()) continue;
            double x1 = it0 != sys.indexOf.end() ? sys.x[it0->second] : (double)line->x1;
            double y1 = it1 != sys.indexOf.end() ? sys.x[it1->second] : (double)line->y1;
            double x2 = it2 != sys.indexOf.end() ? sys.x[it2->second] : (double)line->x2;
            double y2 = it3 != sys.indexOf.end() ? sys.x[it3->second] : (double)line->y2;
            line->updateFromGrip(START_POINT, x1, y1, 0.0f, 0.0f);
            line->updateFromGrip(END_POINT,   x2, y2, 0.0f, 0.0f);
            line->setupGPU();
        } else if (auto* arc = dynamic_cast<Arc*>(s)) {
            auto it0 = sys.indexOf.find({s, 0}), it1 = sys.indexOf.find({s, 1});
            auto it2 = sys.indexOf.find({s, 2}), it3 = sys.indexOf.find({s, 3});
            auto it4 = sys.indexOf.find({s, 4});
            if (it0 == sys.indexOf.end() && it1 == sys.indexOf.end() &&
                it2 == sys.indexOf.end() && it3 == sys.indexOf.end() &&
                it4 == sys.indexOf.end()) continue;
            double cx, cy, r; GeometricConstraints::getCircleData(s, cx, cy, r);
            double ang = arc->getStartAngle();
            if (it0 != sys.indexOf.end()) cx  = sys.x[it0->second];
            if (it1 != sys.indexOf.end()) cy  = sys.x[it1->second];
            if (it2 != sys.indexOf.end()) r   = sys.x[it2->second];
            if (it3 != sys.indexOf.end()) ang = sys.x[it3->second];
            GeometricConstraints::setCircleCenter(s, cx, cy);
            GeometricConstraints::setCircleRadius(s, r);
            arc->setStartAngleKeepingSweep(ang);
            // SÜPÜRME kanalı açık DEĞİLSE korunur (yay rijit döner); açıksa çözümden
            // yazılır — bkz. channelCountFor / buildUnknownVector.
            if (it4 != sys.indexOf.end()) arc->setSweepAngleKeepingStart(sys.x[it4->second]);
            s->setupGPU();
        } else if (isCircleLike(s)) {
            auto it0 = sys.indexOf.find({s, 0}), it1 = sys.indexOf.find({s, 1}), it2 = sys.indexOf.find({s, 2});
            if (it0 == sys.indexOf.end() && it1 == sys.indexOf.end() && it2 == sys.indexOf.end()) continue;
            double cx, cy, r; GeometricConstraints::getCircleData(s, cx, cy, r);
            if (it0 != sys.indexOf.end()) cx = sys.x[it0->second];
            if (it1 != sys.indexOf.end()) cy = sys.x[it1->second];
            if (it2 != sys.indexOf.end()) r  = sys.x[it2->second];
            GeometricConstraints::setCircleCenter(s, cx, cy);
            GeometricConstraints::setCircleRadius(s, r);
            s->setupGPU();
        } else if (auto* point = dynamic_cast<Point*>(s)) {
            auto it0 = sys.indexOf.find({s, 0}), it1 = sys.indexOf.find({s, 1});
            if (it0 == sys.indexOf.end() && it1 == sys.indexOf.end()) continue;
            double px = it0 != sys.indexOf.end() ? sys.x[it0->second] : (double)point->x;
            double py = it1 != sys.indexOf.end() ? sys.x[it1->second] : (double)point->y;
            point->updateFromGrip(BODY_POINT, px, py, 0.0f, 0.0f);
            point->setupGPU();
        } else if (auto* ellipse = dynamic_cast<Ellipse*>(s)) {
            auto it0 = sys.indexOf.find({s, 0}), it1 = sys.indexOf.find({s, 1});
            auto it2 = sys.indexOf.find({s, 2}), it3 = sys.indexOf.find({s, 3});
            if (it0 == sys.indexOf.end() && it1 == sys.indexOf.end() &&
                it2 == sys.indexOf.end() && it3 == sys.indexOf.end()) continue;
            double cx = it0 != sys.indexOf.end() ? sys.x[it0->second] : (double)ellipse->cx;
            double cy = it1 != sys.indexOf.end() ? sys.x[it1->second] : (double)ellipse->cy;
            double rx = it2 != sys.indexOf.end() ? sys.x[it2->second] : (double)ellipse->rx;
            double ry = it3 != sys.indexOf.end() ? sys.x[it3->second] : (double)ellipse->ry;
            ellipse->cx = cx; ellipse->cy = cy;
            ellipse->rx = rx; ellipse->ry = ry;
            ellipse->body->updateGeometry(ellipse->cx, ellipse->cy, ellipse->rx, ellipse->ry);
            ellipse->centerPoint->updatePosition(ellipse->cx, ellipse->cy);
            ellipse->rxPoint->updatePosition(ellipse->cx + ellipse->rx, ellipse->cy);
            ellipse->ryPoint->updatePosition(ellipse->cx, ellipse->cy + ellipse->ry);
            ellipse->setupGPU();
        }
    }
}

static double subgraphSpan(const ConstraintSystem& sys);   // aşağıda

// ── TEĞETE YAKIN ÇİZGİ–YAY EKLEMİ CİLASI (2026-11-11, 32. teknik resim) ─────────────────────
// Çizgi ucu ile yay ucu Çakışık (teğet KISITI yok) ve çizgi yayın çemberine neredeyse teğet:
// eklem, iki eğrinin çift köklü kesişimi. Artık sapmanın KARESİYLE değişir (δ²/2r); LM çok yavaş
// yakınsar ve eşiğin altında kalan yanlış sonucu kabul eder. Ölçüldü: aynalı kulak plakasının dışa
// ötelenmiş konturunda düzenleme köşeyi tam teğete getirince eklem 0.345 sapıyor, asıl profil 2e-4
// kayıyordu (yeşil, uyarısız). Çizgi ve çember kendi kısıtlarıyla birinci mertebeden belirli;
// belirsiz olan yalnız eklem. Eklem, çözülmüş çizgi ile çemberin ANALİTİK kesişimine (teğette teğet
// noktasına) taşınır; ardından çağıran yeniden çözer ve sonucu yalnız artık azaldıysa tutar.
// İyi koşullu kesişime (d/r ≤ 0.999) dokunulmaz. Çizgi çemberi gerçekten ıskalıyorsa
// (d > r + tolerans) geometri değişmez, `unsolvable` bildirilir.
static bool polishNearTangentLineArcJoints(ShapeBox* box, const std::vector<Shape*>& comp, double span,
                                           double& worstGap, std::vector<std::pair<Shape*, Shape*>>* pairsOut = nullptr,
                                           bool moveJoints = true, bool exactOnly = false) {
    worstGap = 0.0;
    if (pairsOut) pairsOut->clear();
    const std::set<Shape*> inComp(comp.begin(), comp.end());
    const double tolGap = 1e-6 * std::max(1.0, span);
    bool changed = false;
    for (const auto& g : box->coincidentGroups) {
        Line* l = nullptr; ShapeType gl = NONE;
        Arc* a = nullptr;  ShapeType ga = NONE;
        int lines = 0, arcs = 0;
        for (const auto& m : g.members) {
            if (!m.first || m.first->isConstruction || !inComp.count(m.first)) continue;
            if (m.second != START_POINT && m.second != END_POINT) continue;
            if (auto* ll = dynamic_cast<Line*>(m.first)) { l = ll; gl = m.second; ++lines; }
            else if (auto* aa = dynamic_cast<Arc*>(m.first)) { if (!aa->isWholeCircle()) { a = aa; ga = m.second; ++arcs; } }
        }
        if (lines != 1 || arcs != 1) continue;
        bool tangent = false;
        for (const auto& gc : box->geometricConstraints)
            if (gc.type == GC_TANGENT && ((gc.shape == l && gc.shapeB == a) || (gc.shape == a && gc.shapeB == l))) tangent = true;
        if (tangent) continue;   // teğet eklem satırları zaten birinci mertebeden
        const double px = gl == START_POINT ? l->x1 : l->x2, py = gl == START_POINT ? l->y1 : l->y2;
        const double qx = gl == START_POINT ? l->x2 : l->x1, qy = gl == START_POINT ? l->y2 : l->y1;
        double ux = px - qx, uy = py - qy;
        const double len = std::hypot(ux, uy);
        if (len < 1e-12) continue;
        ux /= len; uy /= len;
        const double cx = a->getCenterX(), cy = a->getCenterY(), r = a->getRadius();
        if (r < 1e-12) continue;
        const double tproj = (cx - qx) * ux + (cy - qy) * uy;
        const double fx = qx + tproj * ux, fy = qy + tproj * uy;
        const double d = std::hypot(cx - fx, cy - fy);
        if (d / r < 0.999) continue;                        // iyi koşullu kesişim
        if (exactOnly && std::fabs(d - r) > 1e-6 * std::max(1.0, r)) continue;
        if (pairsOut) pairsOut->push_back({l, a});
        if (!moveJoints) continue;
        if (d > r + tolGap) { worstGap = std::max(worstGap, d - r); continue; }
        const double t = std::sqrt(std::max(0.0, r * r - d * d));
        double tx = fx + t * ux, ty = fy + t * uy;
        if (std::hypot(fx - t * ux - px, fy - t * uy - py) < std::hypot(tx - px, ty - py)) { tx = fx - t * ux; ty = fy - t * uy; }
        double ax, ay;
        box->getGripPosition(a, ga, ax, ay);
        if (std::hypot(tx - px, ty - py) < 1e-9 && std::hypot(tx - ax, ty - ay) < 1e-9) continue;
        l->updateFromGrip(gl, tx, ty, 0.0f, 0.0f);
        l->setupGPU();
        const double th = std::atan2(ty - cy, tx - cx);
        const double start = a->getStartAngle(), sweep = a->getSweepAngle();
        ConstraintSystem w;
        w.subgraphShapes.push_back(a);
        w.subgraphSet.insert(a);
        if (ga == START_POINT) {
            double sw = std::fmod(start + sweep - th, 2 * M_PI); if (sw <= 0) sw += 2 * M_PI;
            w.indexOf[{a, 3}] = 0; w.indexOf[{a, 4}] = 1; w.x = {th, sw};
        } else {
            double sw = std::fmod(th - start, 2 * M_PI); if (sw <= 0) sw += 2 * M_PI;
            w.indexOf[{a, 4}] = 0; w.x = {sw};
        }
        ConstraintSolver::commitConstraintSystem(w);
        changed = true;
    }
    return changed;
}

// ── SİVRİ ÇİZGİ–YAY EKLEMİNİN KESİŞİM TARAFI (2026-11-12, 33. teknik resim) ────────────────────
// Sivri çizgi–yay ekleminde (teğet kısıtı yok) çizginin taşıyıcısı çemberi İKİ noktada keser; eklem
// hangisinde durursa dursun kısıtlar sağlanır. Bir düzenleme köşeyi TAM teğetten geçirince (anahtar
// deliğinde kanal = delik çapı, sonra geri) iki kök orada birleştiği için çözücü öbür kökü seçebiliyordu:
// kanal çizgisi deliğin içinden geçip uzak kesişimde bitiyor, anahtar deliği "D" deliğe dönüyordu —
// yeşil, uyarısız. Yerel geometriye bakan bir kural yetmiyor: 32. çizimin kulak plakasında yan kenar
// BİLEREK uzak kesişimde biter ("hep yakın kök" denendi, onu bozdu). KULLANICI KARARI (2026-11-12):
// geçmişe dayalı — eklem en son açıkça teğet DEĞİLKEN hangi taraftaysa (CoincidentGroup::rootSide)
// teğetten çıkınca oraya döner.
namespace {
struct LineArcJointSide {
    Line* l = nullptr; ShapeType gl = NONE;
    double px = 0, py = 0, qx = 0, qy = 0, ux = 0, uy = 0, cx = 0, cy = 0, r = 0;
    double s0 = 0, h = 0, len = 0;
    int side = 0;   // +1: eklem öbür uca YAKIN kökte, −1: UZAK kökte, 0: belirsiz (tek kök / öbür uç içeride)
};
}  // namespace

// Bileşenin sivri çizgi–yay eklemi olabilecek grupları (YAPISAL süzgeç: tam bir çizgi + bir yay ucu,
// aralarında teğet yok). Topoloji recalculateAll boyunca değişmediği için bileşen başına BİR KEZ
// çıkarılır; eskiden her ölçümde sahnedeki bütün gruplar + bütün kısıtlamalar taranıyordu (33. sahne
// profili: 16M measureLineArcJointSide çağrısı, %1.2).
namespace {
struct LineArcJointCandidate { CoincidentGroup* g; Line* l; ShapeType gl; Arc* a; };
}  // namespace

static std::vector<LineArcJointCandidate> lineArcJointCandidates(ShapeBox* box, const std::vector<Shape*>& comp,
                                                                 const std::vector<int>& compGroups) {
    const std::set<Shape*> inComp(comp.begin(), comp.end());
    std::vector<LineArcJointCandidate> out;
    for (int gi : compGroups) {
        CoincidentGroup& g = box->coincidentGroups[gi];
        Line* l = nullptr; ShapeType gl = NONE;
        Arc* a = nullptr;
        int lines = 0, arcs = 0;
        for (const auto& m : g.members) {
            if (!m.first || m.first->isConstruction || !inComp.count(m.first)) continue;
            if (m.second != START_POINT && m.second != END_POINT) continue;
            if (auto* ll = dynamic_cast<Line*>(m.first)) { l = ll; gl = m.second; ++lines; }
            else if (auto* aa = dynamic_cast<Arc*>(m.first)) { if (!aa->isWholeCircle()) { a = aa; ++arcs; } }
        }
        if (lines != 1 || arcs != 1) continue;
        bool tangent = false;
        for (const auto& gc : box->geometricConstraints)
            if (gc.type == GC_TANGENT && ((gc.shape == l && gc.shapeB == a) || (gc.shape == a && gc.shapeB == l))) {
                tangent = true; break;
            }
        if (!tangent) out.push_back({&g, l, gl, a});
    }
    return out;
}

// Aday eklemin tarafını ölçer. Öbür uç çemberin içindeyse ya da kökler birleşmişse (teğet) side = 0.
static bool measureLineArcJointSide(const LineArcJointCandidate& c, double tol, LineArcJointSide& out) {
    Line* l = c.l; const ShapeType gl = c.gl; Arc* a = c.a;
    LineArcJointSide j;
    j.l = l; j.gl = gl;
    j.px = gl == START_POINT ? l->x1 : l->x2; j.py = gl == START_POINT ? l->y1 : l->y2;
    j.qx = gl == START_POINT ? l->x2 : l->x1; j.qy = gl == START_POINT ? l->y2 : l->y1;
    j.ux = j.px - j.qx; j.uy = j.py - j.qy;
    j.len = std::hypot(j.ux, j.uy);
    j.cx = a->getCenterX(); j.cy = a->getCenterY(); j.r = a->getRadius();
    if (j.len < 1e-9 || j.r < 1e-9) return false;
    j.ux /= j.len; j.uy /= j.len;
    if (std::hypot(j.qx - j.cx, j.qy - j.cy) > j.r + tol) {
        // Taşıyıcı üzerinde kesişimler Q + s·u, s = s0 ± h (Q dışarıda: ikisi de aynı yönde).
        j.s0 = (j.cx - j.qx) * j.ux + (j.cy - j.qy) * j.uy;
        const double d = std::hypot(j.cx - (j.qx + j.s0 * j.ux), j.cy - (j.qy + j.s0 * j.uy));
        if (d < j.r) {
            j.h = std::sqrt(j.r * j.r - d * d);
            if (2 * j.h > tol && j.s0 - j.h > tol)
                j.side = std::fabs(j.s0 - j.h - j.len) <= std::fabs(j.s0 + j.h - j.len) ? +1 : -1;
        }
    }
    out = j;
    return true;
}

// Eklemi (grubun bütün üyeleriyle) taşıyıcının `side` kökündeki noktaya taşır.
static void moveLineArcJointToSide(ShapeBox* box, const CoincidentGroup& g, const LineArcJointSide& j, int side) {
    const double s = side > 0 ? j.s0 - j.h : j.s0 + j.h;
    const double ox = j.qx + s * j.ux, oy = j.qy + s * j.uy;
    // Grubun BÜTÜN üyeleri birlikte taşınır: Döndür/Dizi omurgasının ucu da bu gruptadır, geride
    // kalırsa çakışıklık artığı (ölçüldü: 2.7) taşımayı boşa çıkarıyordu. Eklem çember üzerinde P'den
    // O'ya döner; gruptaki YARDIMCI çizginin öbür ucu hiçbir gruba bağlı değilse o da yay merkezi
    // etrafında aynı açıyla döner — Öteleme'nin radyal çizgisi (boyu = öteleme) aksi halde çözümde İÇE
    // dönüyor, kopya yay R + d yerine R − d oluyordu (ölçüldü: R8 / R12).
    const double dth = std::atan2(oy - j.cy, ox - j.cx) - std::atan2(j.py - j.cy, j.px - j.cx);
    const double cs = std::cos(dth), sn = std::sin(dth);
    for (const auto& m : g.members) {
        if (!m.first || (m.second != START_POINT && m.second != END_POINT)) continue;
        if (auto* ml = dynamic_cast<Line*>(m.first)) {
            const ShapeType other = m.second == START_POINT ? END_POINT : START_POINT;
            if (ml->isConstruction && box->findGroupFor(ml, other) < 0) {
                const double ex = other == START_POINT ? ml->x1 : ml->x2, ey = other == START_POINT ? ml->y1 : ml->y2;
                const double rx = j.cx + cs * (ex - j.cx) - sn * (ey - j.cy), ry = j.cy + sn * (ex - j.cx) + cs * (ey - j.cy);
                ml->updateFromGrip(other, rx, ry, 0.0f, 0.0f);
            }
            ml->updateFromGrip(m.second, ox, oy, 0.0f, 0.0f);
            ml->setupGPU();
        } else if (auto* ma = dynamic_cast<Arc*>(m.first)) {
            if (ma->isWholeCircle()) continue;
            const double th = std::atan2(oy - ma->getCenterY(), ox - ma->getCenterX());
            const double start = ma->getStartAngle(), sweep = ma->getSweepAngle();
            ConstraintSystem w;
            w.subgraphShapes.push_back(ma);
            w.subgraphSet.insert(ma);
            if (m.second == START_POINT) {
                double sw = std::fmod(start + sweep - th, 2 * M_PI); if (sw <= 0) sw += 2 * M_PI;
                w.indexOf[{ma, 3}] = 0; w.indexOf[{ma, 4}] = 1; w.x = {th, sw};
            } else {
                double sw = std::fmod(th - start, 2 * M_PI); if (sw <= 0) sw += 2 * M_PI;
                w.indexOf[{ma, 4}] = 0; w.x = {sw};
            }
            ConstraintSolver::commitConstraintSystem(w);
        }
    }
}

// Kaydedilen taraftan farklı tarafta duran eklemleri sayar (moveJoints: kaydedilen köke taşır).
static int lineArcJointsOffSide(ShapeBox* box, const std::vector<LineArcJointCandidate>& cands, double span,
                                bool moveJoints) {
    const double tol = 1e-6 * std::max(1.0, span);
    int count = 0;
    for (const auto& c : cands) {
        const CoincidentGroup& g = *c.g;
        if (g.rootSide == 0) continue;
        LineArcJointSide j;
        if (!measureLineArcJointSide(c, tol, j) || j.side == 0 || j.side == g.rootSide) continue;
        ++count;
        if (moveJoints) moveLineArcJointToSide(box, g, j, g.rootSide);
    }
    return count;
}

// Kökler açıkça ayrıysa (teğete yakın değil) eklemin tarafı kaydedilir. Kaydedilenin TERSİNDE kalan
// eklemin kaydına dokunulmaz (geri döndürülemediyse hafıza korunur).
static constexpr double kJointSideRecordRatio = 1e-3;   // h / r
static void recordLineArcJointSides(const std::vector<LineArcJointCandidate>& cands, double span, bool overwrite = false) {
    const double tol = 1e-6 * std::max(1.0, span);
    for (const auto& c : cands) {
        CoincidentGroup& g = *c.g;
        LineArcJointSide j;
        if (!measureLineArcJointSide(c, tol, j) || j.side == 0) continue;
        if (overwrite) {   // teğete çok yakınsa taraf belirsiz: eski kayıt da geçersiz
            if (j.side != g.rootSide) g.rootSide = j.h < kJointSideRecordRatio * j.r ? 0 : j.side;
            continue;
        }
        if (j.h < kJointSideRecordRatio * j.r) continue;
        if (g.rootSide == 0 || g.rootSide == j.side) g.rootSide = j.side;
    }
}

// Her kullanıcı işleminin sonunda (ShapeBox::pushState) çizgi–yay eklemlerinin tarafını kaydeder (2026-11-27). Eskiden
// yalnız recalculateAll sonunda kaydediliyordu: YENİ bir eklem ilk riskli ölçü düzenlemesine kadar korumasızdı, dosya
// yeniden açılınca korumalıydı (oturum ↔ dosya farkı; testler rootSide'ı karşılaştırma dışı tutuyordu). Kural recalculateAll
// ile aynı (recordLineArcJointSides): yalnız kökler açıkça ayrıysa, var olan kayıt ters yöne çevrilmez.
void ConstraintSolver::recordJointSides(ShapeBox* box) {
    if (!box || box->coincidentGroups.empty()) return;
    std::vector<int> groups(box->coincidentGroups.size());
    for (size_t i = 0; i < groups.size(); ++i) groups[i] = (int)i;
    double minX = 1e300, minY = 1e300, maxX = -1e300, maxY = -1e300;
    for (Shape* s : box->shapes) {
        if (!s) continue;
        const IntersectionData d = s->getIntersectionData();
        auto acc = [&](double x, double y) { minX = std::min(minX, x); maxX = std::max(maxX, x); minY = std::min(minY, y); maxY = std::max(maxY, y); };
        if (d.category == CAT_LINE) { acc(d.line.x1, d.line.y1); acc(d.line.x2, d.line.y2); }
        else if (d.category == CAT_ARC) { acc(d.arc.cx - d.arc.radius, d.arc.cy - d.arc.radius); acc(d.arc.cx + d.arc.radius, d.arc.cy + d.arc.radius); }
    }
    const double span = maxX >= minX ? std::hypot(maxX - minX, maxY - minY) : 1.0;
    recordLineArcJointSides(lineArcJointCandidates(box, box->shapes, groups), span);
}

static double shapesSpan(const std::vector<Shape*>& shapes);
void ConstraintSolver::recordJointSidesAfterDrag(ShapeBox* box, Shape* dragged) {
    if (!box || !dragged || box->coincidentGroups.empty()) return;
    std::vector<Shape*> comp;
    collectSubgraph(box, dragged, comp);
    if (std::none_of(comp.begin(), comp.end(), [](Shape* s) { return dynamic_cast<Arc*>(s) != nullptr; })) return;
    std::vector<int> groups(box->coincidentGroups.size());
    for (size_t i = 0; i < groups.size(); ++i) groups[i] = (int)i;
    recordLineArcJointSides(lineArcJointCandidates(box, comp, groups), shapesSpan(comp), /*overwrite=*/true);
}

static void settleLineArcJointSides(ShapeBox* box, const std::vector<Shape*>& comp,
                                    const std::vector<int>& compGroups, double span, double& best,
                                    const std::function<double(bool)>& resolve) {
    const std::vector<LineArcJointCandidate> cands = lineArcJointCandidates(box, comp, compGroups);
    if (cands.empty()) return;
    const int before = lineArcJointsOffSide(box, cands, span, /*moveJoints=*/false);
    if (before > 0) {
        const std::vector<double> pre = ConstraintSolver::snapshotSubgraph(comp);
        lineArcJointsOffSide(box, cands, span, /*moveJoints=*/true);
        const double n = resolve(true);
        const int after = lineArcJointsOffSide(box, cands, span, /*moveJoints=*/false);
        const double accept = std::max(best, ConstraintSolver::kConstraintPrecisionRatio * std::max(1.0, span));
        if (after < before && n <= accept) best = n;
        else ConstraintSolver::restoreSubgraph(comp, pre);
    }
    recordLineArcJointSides(cands, span);
}

static const char* nearTangentGapMsg() {
    return TR("Bir çizgi ile yay köşede birleşemiyor: çizgi yayın çemberine değmiyor. Ölçülerden birini değiştirin.",
              "A line and an arc cannot meet at the corner: the line does not touch the arc's circle. Change one of the dimensions.");
}

// Teğete yakın eklemleri GEÇİCİ olarak teğet eklem gibi çöz (kullanıcı kararı 2026-11-11: "köşeyi teğet
// eklem gibi ele alıp çöz; gerçekten çözümsüzse uyar"). Ölçüldü: yalnız eklemi analitik kesişime taşımak
// yetmiyor — teğet yönünde artığın eğimi ~0 olduğundan yumuşak "yerinde kal" satırları sistemi sıfır
// olmayan bir artıkta (6.9e-4) DURAĞAN tutuyor, 40 yeniden hesap da kıpırdatmıyor.
// 1) Her teğete yakın (çizgi, yay) çiftine geçici GC_TANGENT → birinci mertebeden teğet eklem satırları.
// 2) Çöz, geçici kısıtları kaldır, GERÇEK kısıtlarla yeniden çöz. Sonuç yalnız artık gerçekten düştüyse
//    (≤ kNearTangentAcceptRatio × açıklık ve öncekinden küçük) tutulur: köşe gerçekten teğettir.
// 3) Değilse (köşe aslında hafifçe kesişen sivri köşe) geri alınır; analitik eklem cilası denenir.
// Kalıcı kısıt eklenmez: köşeye sonra sivri bir değer verilirse eski yol çalışır.
static constexpr double kNearTangentAcceptRatio = 1e-9;
static std::vector<double> snapshotSubgraphPublic(const std::vector<Shape*>& c) { return ConstraintSolver::snapshotSubgraph(c); }
static void restoreSubgraphPublic(const std::vector<Shape*>& c, const std::vector<double>& v) { ConstraintSolver::restoreSubgraph(c, v); }
static void settleNearTangentJoints(ShapeBox* box, const std::vector<Shape*>& comp, double span, double& best,
                                    const std::function<double(bool)>& resolve, double& gap) {
    gap = 0.0;
    std::vector<std::pair<Shape*, Shape*>> pairs;
    double g0 = 0.0;
    polishNearTangentLineArcJoints(box, comp, span, g0, &pairs, /*moveJoints=*/false);
    if (pairs.empty()) return;
    const double accept = kNearTangentAcceptRatio * std::max(1.0, span);
    if (best <= accept) return;   // zaten tam
    const std::vector<double> pre = snapshotSubgraphPublic(comp);
    const double before = best;
    const size_t base = box->geometricConstraints.size();
    for (const auto& pr : pairs) {
        GeometricConstraint t{};
        t.type = GC_TANGENT; t.shape = pr.first; t.shapeB = pr.second;
        box->geometricConstraints.push_back(t);
    }
    // Serbest süpürmeyle: teğetlik yayın başlangıç açısını değiştirir; donuk süpürmede öbür uç
    // (ör. eksene bağlı) sürüklenip sahte çelişki çıkıyordu (ölçüldü: 0.19).
    const double nT = resolve(true);
    box->geometricConstraints.resize(base);
    const double n = resolve(true);
    (void)nT;
    if (n <= accept && n < before) { best = n; return; }
    restoreSubgraphPublic(comp, pre);
    // Teğet değil: eklemi analitik kesişime taşı, yeniden çöz; yalnız iyileşirse tut.
    for (int round = 0; round < 3; ++round) {
        const std::vector<double> prePolish = snapshotSubgraphPublic(comp);
        if (!polishNearTangentLineArcJoints(box, comp, span, gap)) break;
        const double m = resolve(false);
        if (m >= best) { restoreSubgraphPublic(comp, prePolish); break; }
        best = m;
    }
}

// Tek adımda kurulan bir kısıt (Yatay/Dikey, Simetri, Çakışık, Nokta Şekil Üzerinde) için: kabul = SAĞLANDI.
// solveAndCommitOrReject eşiğin (MUTLAK 1.0) altındaki tutarsız sonucu da commit eder; ölçü/açı yolları bunu bilerek
// kullanır (kademeli yaklaşma + yeniden hesaplama sonradan tamamlar). Tek adımlı kısıtta ise tamamlayan olmadığından
// tutarsız sonuç ekranda KALIYORDU: dikdörtgenin yatay kenarına Dikey denince köşeler kopuyor, kenarlar çarpılıyordu
// (artık 0.6, uyarı YOK). Kullanıcı kararı (2026-11-25): reddet + geri al (rastgele senaryo üreteci; docs/history/h6).
bool ConstraintSolver::solveConsistentOrReject(ShapeBox* box, Shape* anchor, Shape* fixedShape, bool wholeShapeFixed,
                                               ShapeType fixedPart, const std::string& conflictMsg) {
    std::vector<Shape*> sub;
    collectSubgraph(box, anchor, sub);
    const std::vector<double> before = snapshotSubgraph(sub);
    bool consistent = false;
    if (!solveAndCommitOrReject(box, anchor, fixedShape, wholeShapeFixed, fixedPart, conflictMsg, nullptr, &consistent))
        return false;
    if (consistent) return true;
    restoreSubgraph(sub, before);
    box->reportConstraintConflict(conflictMsg);
    return false;
}

// GAUSS–NEWTON CİLALAMA (2026-11-27, iş 4 — fuzz tohum 4 adım 35 "yarıçap platosu"). LM sönüm tabanı (JtJ köşegenine
// eklenen çapa ≥ 1e-6 × kAnchorWeightRatio) kötü koşullu yönlerdeki adımı σ²/(σ²+sönüm) oranında eziyor: artığı gidermek
// için gereken hareket tam o yönlerde olunca LM tutarlılık sınırının ALTINDA bir platoda duruyordu. Ölçüldü: 626 sert satır,
// 421 bilinmeyen, rank 402; artık 4.2e-5, doğrusal mertebede giderilemeyen pay 5.6e-10 (fazlalık satırlar çelişmiyor),
// sönümsüz iki Gauss–Newton adımı 4.2e-5 → 1.4e-8 → 6.1e-13. Eskiden "küçük gerçek çelişki" sanılıp kabul edilmişti.
// Burada: seyrek sonlu fark J, sönümü ~0 normal denklem (CG; olmazsa küçük sistemde yoğun), yalnız artığı en az yarıya
// indiren ve KÜÇÜK (≤ 1e-3 × açıklık) adımlar kabul — dal değiştirmez. Dönen: son artık (sert satırların L2 normu).
static double hardResidualL2(ShapeBox* box, const ConstraintSystem& sys, const std::vector<double>& x) {
    std::vector<double> F; std::vector<char> soft;
    ConstraintSolver::evalResiduals(box, sys, x, F, nullptr, &soft);
    double s2 = 0.0;
    for (size_t i = 0; i < F.size(); ++i) if (i >= soft.size() || !soft[i]) s2 += F[i] * F[i];
    return std::sqrt(s2);
}
static double gaussNewtonPolish(ShapeBox* box, Shape* anchor, bool freeSweeps, double span, int maxIters = 4,
                                 double maxStepRatio = 1e-3) {
    static const bool off = getenv("SS_NOGNPOLISH") != nullptr;   // ölçüm anahtarı (SS_NOCONTGUARD gibi)
    if (off) return -1.0;
    double cur = -1.0;
    // BEKLETİLEN ADIM (2026-12-24, fuzz tohum 63 adım 37, Sabit Nokta): tam adım artığı önce BÜYÜTÜP (2.3e-4 → 1.4e-3, dönmenin
    // ikinci mertebesi) sonrakinde 4e-6'ya indiriyordu; "ilk adımda yarıya inmeli" kuralı onu eliyor, sahne 2.3e-4'te kalıyordu.
    // Doğrusal hesap artığın giderilebildiğini söylüyorsa adım geçici uygulanır; kWatch adımda baştakinin yarısının altına
    // inmezse ya da toplam kayma sınırı aşarsa baştaki geometri aynen geri gelir.
    // KALDIRAÇ: aynı sahnede 0.06'lık üçgen 178'lik çizginin açısını veriyor; 2.3e-4 artık uzak uçta 0.64 birim yanlış demekti,
    // düzeltme de açıklığın 1e-3'ünü aşıyordu. Yalnız çizgi/noktadan oluşan parçada (yay kökü, teğet tarafı yok) bekletilen
    // adım 1e-2'ye kadar gidebilir; hiçbir çizgi ters dönmemeli.
    constexpr int kWatch = 3;
    constexpr double kLeverStepRatio = 1e-2;
    const double unit = span > 0.0 ? span : 1.0;
    std::vector<Shape*> watchShapes;
    std::vector<double> watchGeom;
    double watchFrom = -1.0, watchMoved = 0.0;
    int watchLeft = 0;
    auto directions = [](const std::vector<Shape*>& shapes) {
        std::vector<std::pair<double, double>> v;
        for (Shape* sh : shapes) {
            const IntersectionData q = sh->getIntersectionData();
            if (q.category == CAT_LINE) v.push_back({q.line.x2 - q.line.x1, q.line.y2 - q.line.y1});
        }
        return v;
    };
    std::vector<std::pair<double, double>> watchDirs;
    auto turnedOver = [&]() {
        const auto now = directions(watchShapes);
        for (size_t i = 0; i < now.size() && i < watchDirs.size(); ++i)
            if (now[i].first * watchDirs[i].first + now[i].second * watchDirs[i].second < 0.0) return true;
        return false;
    };
    auto giveUp = [&]() {
        if (watchFrom < 0.0) return;
        restoreSubgraphPublic(watchShapes, watchGeom);
        cur = watchFrom; watchFrom = -1.0;
    };
    for (int it = 0; it < maxIters; ++it) {
        ConstraintSystem sys;
        ConstraintSolver::buildUnknownVector(box, anchor, nullptr, false, NONE, sys, freeSweeps);
        const size_t n = sys.x.size();
        if (n == 0 || n > 20000) break;
        std::vector<double> F0; std::vector<char> soft;
        ConstraintSolver::evalResiduals(box, sys, sys.x, F0, nullptr, &soft);
        const size_t m = F0.size();
        double s2 = 0.0;
        for (size_t i = 0; i < m; ++i) if (i >= soft.size() || !soft[i]) s2 += F0[i] * F0[i];
        cur = std::sqrt(s2);
        if (cur <= ConstraintSolver::kPolishRatio * (span > 0.0 ? span : 1.0)) break;
        // Seyrek sonlu fark Jacobian (merkezî), RENKLENDİRİLMİŞ: aynı renkteki bilinmeyenler ortak satır paylaşmaz →
        // 2 × renk sayısı değerlendirme (solveConstraints ile aynı yol). Satır başına sıfır olmayanlar.
        std::vector<std::vector<Shape*>> rowDeps;
        { std::vector<double> Ftmp; ConstraintSolver::evalResiduals(box, sys, sys.x, Ftmp, &rowDeps); }
        if (rowDeps.size() != m) break;
        std::vector<int> colorOf; int numColors = 0; std::vector<Shape*> shapeOfUnknown;
        ConstraintSolver::buildJacobianColoring(sys, rowDeps, colorOf, numColors, shapeOfUnknown);
        std::unordered_map<Shape*, std::vector<size_t>> rowsOfShape;
        for (size_t i = 0; i < m; ++i) for (Shape* sh : rowDeps[i]) rowsOfShape[sh].push_back(i);
        std::vector<std::vector<std::pair<size_t, double>>> rowNZ(m);
        std::vector<double> xp = sys.x, Fp, Fm, hOf(n);
        for (size_t j = 0; j < n; ++j) hOf[j] = 1e-7 * std::max(1.0, std::fabs(sys.x[j]));
        bool bad = false;
        for (int c = 0; c < numColors && !bad; ++c) {
            for (size_t j = 0; j < n; ++j) if (colorOf[j] == c) xp[j] = sys.x[j] + hOf[j];
            ConstraintSolver::evalResiduals(box, sys, xp, Fp);
            for (size_t j = 0; j < n; ++j) if (colorOf[j] == c) xp[j] = sys.x[j] - hOf[j];
            ConstraintSolver::evalResiduals(box, sys, xp, Fm);
            for (size_t j = 0; j < n; ++j) if (colorOf[j] == c) xp[j] = sys.x[j];
            if (Fp.size() != m || Fm.size() != m) { bad = true; break; }
            for (size_t j = 0; j < n; ++j) {
                if (colorOf[j] != c) continue;
                auto it = rowsOfShape.find(shapeOfUnknown[j]);
                if (it == rowsOfShape.end()) continue;
                for (size_t i : it->second) {
                    if (i < soft.size() && soft[i]) continue;
                    const double v = (Fp[i] - Fm[i]) / (2.0 * hOf[j]);
                    if (v != 0.0) rowNZ[i].push_back({j, v});
                }
            }
        }
        if (bad) break;
        std::vector<std::unordered_map<size_t, double>> JtJ(n);
        std::vector<double> rhs(n, 0.0);
        double maxDiag = 0.0;
        for (size_t i = 0; i < m; ++i) {
            for (const auto& a : rowNZ[i]) {
                rhs[a.first] -= a.second * F0[i];
                for (const auto& b : rowNZ[i]) JtJ[a.first][b.first] += a.second * b.second;
            }
        }
        for (size_t a = 0; a < n; ++a) { auto f = JtJ[a].find(a); if (f != JtJ[a].end()) maxDiag = std::max(maxDiag, f->second); }
        std::vector<double> d;
        const double lambda = 1e-12 * std::max(maxDiag, 1e-300);
        if (!conjugateGradientSolve(JtJ, lambda, rhs, d)) {
            if (n > 600) break;
            std::vector<std::vector<double>> A(n, std::vector<double>(n, 0.0));
            for (size_t a = 0; a < n; ++a) { for (const auto& kv : JtJ[a]) A[a][kv.first] = kv.second; A[a][a] += lambda; }
            if (!ConstraintSolver::solveLinearSystemN(A, rhs, d)) break;
        }
        double dmax = 0.0; for (double v : d) dmax = std::max(dmax, std::fabs(v));
        bool lever = false;
        if (watchFrom >= 0.0) {
            if (!((watchMoved += dmax) <= kLeverStepRatio * unit)) break;
        } else if (!(dmax <= maxStepRatio * unit)) {                      // küçük düzeltme değil
            if (maxStepRatio > 1e-3 || !(dmax <= 0.5 * kLeverStepRatio * unit)) break;
            for (Shape* sh : sys.subgraphShapes) {
                const int c = sh->getIntersectionData().category;
                if (c == CAT_ARC || c == CAT_RING || c == CAT_ELLIPSE) return cur;
            }
            lever = true;
        }
        // Geniş payda (çift köke yakın köşe) tam adım hedefi aşabilir: adım yarılanır, yeterli azalma ararken (Armijo).
        const bool wide = maxStepRatio > 1e-3;
        std::vector<double> x1;
        double next = 0.0, alpha = 1.0;
        bool accepted = false;
        for (int half = 0; half < (wide ? 6 : 1) && !accepted; ++half, alpha *= 0.5) {
            x1 = sys.x; for (size_t j = 0; j < n; ++j) x1[j] += alpha * d[j];
            clampCircleChannels(sys, x1);
            next = hardResidualL2(box, sys, x1);
            accepted = next < (wide ? 1.0 - 0.25 * alpha : 0.5) * cur;
        }
        if (watchFrom >= 0.0) {                          // bekletilen adım sürüyor: ölçüt BAŞTAKİ artık
            const bool won = next < 0.5 * watchFrom;
            if (!won && --watchLeft <= 0) break;
            sys.x = x1;
            ConstraintSolver::commitConstraintSystem(sys);
            cur = next;
            if (won) { if (turnedOver()) break; watchFrom = -1.0; }
            continue;
        }
        if (!accepted || lever) {
            // Azalıyor ama yarıya inmiyorsa (çift kök: her adım ~yarı) eskisi gibi dur; çağıran öteki yolu denesin (tohum 27).
            if (wide || !std::isfinite(next) || (!lever && next < cur)) break;
            double lin2 = 0.0;                           // |J d + F|: doğrusal mertebede giderilemeyen pay
            for (size_t i = 0; i < m; ++i) {
                if (i < soft.size() && soft[i]) continue;
                double v = F0[i];
                for (const auto& a : rowNZ[i]) v += a.second * d[a.first];
                lin2 += v * v;
            }
            if (std::sqrt(lin2) > 0.3 * cur) break;      // gerçek çelişki ya da kötü adım: dokunma
            watchShapes = sys.subgraphShapes;
            watchGeom = snapshotSubgraphPublic(watchShapes);
            watchDirs = directions(watchShapes);
            watchFrom = cur; watchMoved = dmax; watchLeft = kWatch;
            maxIters = std::max(maxIters, it + 1 + kWatch + 2);
        }
        sys.x = x1;
        ConstraintSolver::commitConstraintSystem(sys);
        cur = next;
    }
    giveUp();
    return cur;
}

bool ConstraintSolver::solveAndCommitOrReject(ShapeBox* box, Shape* anchor,
                                              Shape* fixedShape, bool wholeShapeFixed, ShapeType fixedPart,
                                              const std::string& conflictMsg,
                                              const std::vector<std::pair<Shape*, Shape*>>* extraCirclePairGauge,
                                              bool* outConsistent) {
    if (outConsistent) *outConsistent = false;
    CollapseRefScope collapseRef(box);   // ek geçişler aynı bariyer referansını görsün
    ConstraintSystem sys;
    double residualNorm = solveConstraints(box, anchor, fixedShape, wholeShapeFixed, fixedPart, sys,
                                           false, extraCirclePairGauge);
    // İşlem ÖNCESİ açıklık (henüz commit yok, şekiller özgün geometride). Tutarlılık sınırı açıklığa oranlı; yalnız
    // SONRAKİ açıklık kullanılınca şekli fırlatan bir çözüm kendi sınırını gevşetiyordu: ölçüldü (2026-11-25, rastgele
    // senaryo üreteci; docs/history/h6) çizgi y = −64 933'e kaçtı, açıklık 278 → 6.5e4, sınır 2.8e-3 → 0.65 ve artık
    // 0.215 "tutarlı" sayılıp uyarısız kabul edildi.
    const double spanBefore = subgraphSpan(sys);

    // NOT: eşiğin ALTINA inmek burada ERKEN ÇIKIŞ SEBEBİ DEĞİLDİR. Eskiden öyleydi ve
    // ölçü, eşik kadar (1 birime varan) GEVŞEK oturuyordu — kullanıcı bunu cihazda
    // bildirdi (2026-09-01, altıgen senaryosu): merkezi orijine çakışık düzgün
    // altıgenin üst/alt kenarlarına Yatay verilip aralarına 26.8 dikey mesafe ölçüsü
    // konunca şekil TAM KISITLI (yeşil) işaretleniyor ama gerçek mesafe 27.10 kalıyordu
    // (%1.1 sapma). Kısıt tutarlıydı — sonraki herhangi bir sürükleme onu 26.800'e
    // indiriyordu, yani sorun ÇELİŞKİ değil YAKINSAMAMAYDI. Çokgen gibi büyük bağlı
    // bileşenlerde tek LM çağrısı yetmiyor.
    //
    // Artık ilk çağrı da öteki geçişler gibi ele alınıyor: commit edilir ve ilerleme
    // sürdüğü sürece yakınsama KENDİ doğal sonuna kadar sürdürülür (aşağıdaki döngü
    // zaten "ilerleme durdu" anında kesiliyor, yani iyi yakınsamış bir ilk çözümde
    // yalnızca BİR ek çağrı maliyeti var — kısıtlama ekleme kare-başına değil,
    // kullanıcı eylemi başına çalışır).
    //
    // Eşiğin üstünde kalmak da "çelişki" DEMEK DEĞİL: büyük bir geometrik değişim
    // gerektiren MEŞRU bir istek tek LM çağrısında yakınsamayabilir (bkz.
    // kMaxExtraSolvePasses). Ara sonuçlar commit EDİLİR ki bir sonraki geçiş iyileşmiş
    // durumdan başlasın; sonunda yine de başarısız olunursa geometri BAŞLANGIÇ
    // durumuna geri alınır.
    const std::vector<double> restoreX = sys.x0;
    std::vector<Shape*> subShapes;
    collectSubgraph(box, anchor, subShapes);
    const std::vector<double> geomBefore = snapshotSubgraph(subShapes);

    // YARIÇAP ÇÖKÜŞÜ (2026-11-10, 23. teknik resim — kavisli kanal): yay süpürmesi DONUK
    // (bkz. channelCountFor); iki ucu da teğet eklemle merkezler doğrusuna bağlanan bir
    // kapakta (süpürme 180° değilse) donuk modelin tek "çözümü" R → 0 idi. Çöküş artıkları
    // sıfırladığı için TUTARLI sayılıyor, serbest süpürme yedeği hiç denenmiyor, kanal
    // sessizce iç ve dış yayı birleştiriyordu. Ölçüsüz bir daire/yayın yarıçapı işlem
    // başındakinin kCollapseFloorRatio'sunun altına inmişse sonuç kabul edilmez: yedek
    // denenir, o da çökerse istek reddedilir. Çözücüye bariyer SATIRI eklemek denendi ve
    // elendi: satır sıfırken bile LM yolunu değiştiriyor, aynalanmış eş merkezli kopyaya
    // teğet gibi çözülebilir bir isteği reddettiriyordu.
    std::vector<std::pair<Shape*, double>> radiiBefore;
    for (Shape* s : subShapes) {
        if (!isCircleLike(s) || dynamic_cast<Ellipse*>(s)) continue;
        bool pinned = false;
        for (const auto& gc : box->geometricConstraints)
            if (gc.type == GC_RADIUS && gc.shape == s) { pinned = true; break; }
        double cx, cy, r;
        if (!pinned && GeometricConstraints::getCircleData(s, cx, cy, r)) radiiBefore.push_back({s, (double)r});
    }
    auto radiusCollapsed = [&]() {
        for (const auto& pr : radiiBefore) {
            double cx, cy, r;
            if (GeometricConstraints::getCircleData(pr.first, cx, cy, r) && pr.second > 1e-9 &&
                r < kCollapseFloorRatio * pr.second) return true;
        }
        return false;
    };
    commitConstraintSystem(sys);
    double best = residualNorm;
    bool usedFreeSweeps = false;
    auto passes = [&](bool freeArcSweeps) {
        for (int pass = 0; pass < kMaxExtraSolvePasses; ++pass) {
            ConstraintSystem next;
            double n = solveConstraints(box, anchor, fixedShape, wholeShapeFixed, fixedPart, next,
                                        false, extraCirclePairGauge, freeArcSweeps);
            // Gerçek bir çelişkide residual PLATOYA oturur — orada ısrar etmenin anlamı yok.
            // İlerleme sürdüğü sürece eşiğin ALTINA inince de DURULMAZ: erken durmak
            // geometriyi eşik kadar (1 birime varan) gevşek bırakır; asıl istenen
            // yakınsamanın kendi doğal sonuna gelmesidir.
            if (n >= best * kMinSolveProgressRatio) break;
            commitConstraintSystem(next);
            best = n;
        }
    };
    passes(false);
    const double spanAfter = subgraphSpan(sys);
    const double span = spanBefore > 0.0 ? std::min(spanBefore, spanAfter > 0.0 ? spanAfter : spanBefore) : spanAfter;
    const double inconsistentLimit = kConstraintInconsistentRatio * (span > 0.0 ? span : 1.0);
    // Teğete yakın eklem adımı (settleNearTangentJoints) BURADA çalışmaz: bu geçit her kısıt eklemenin
    // ortak yolu ve araçların ara adımlarında (ör. Yuvarlat: önce Çakışık, sonra Teğet) teğet ama henüz
    // kısıtsız eklemler olur — ölçüldü: teğet contanın ötelemesi 0.004 bozuluyordu. Tekil durum ölçü
    // düzenlemesiyle doğar; ardından her zaman settleAfterDimensionChange → recalculateAll çalışır.
    bool collapsed = radiusCollapsed();

    // DONUK SÜPÜRME MODELİ TUTARSIZ KALDIYSA yay süpürmelerini serbest bırakıp BAŞTAN
    // dene — recalculateAll'daki geri düşüşün aynısı (gerekçe orada). 2026-11-10, 23.
    // teknik resim (kavisli kanal): kapağın iki ucu da teğet eklemle merkezler doğrusuna
    // bağlanınca donuk süpürmeyle çözüm yok; bu yol yokken teğet 1.0 eşiğinin altındaki
    // TUTARSIZ sonuçla (R5 yerine 4.99) kabul ediliyordu. İyisi tutulur.
    if (best > inconsistentLimit || collapsed) {
        const std::vector<double> frozenGeom = snapshotSubgraph(subShapes);
        const double frozenBest = best;
        const bool frozenCollapsed = collapsed;
        restoreSubgraph(subShapes, geomBefore);
        ConstraintSystem freeSys;
        best = solveConstraints(box, anchor, fixedShape, wholeShapeFixed, fixedPart, freeSys,
                                false, extraCirclePairGauge, /*freeArcSweeps=*/true);
        if (!freeSys.indexOf.empty()) commitConstraintSystem(freeSys);
        passes(true);
        collapsed = radiusCollapsed();
        // Çökmemiş sonuç çökmüşe her zaman yeğlenir; ikisi de aynı durumdaysa artığı küçük olan.
        const bool takeFree = frozenCollapsed ? (!collapsed || best < frozenBest)
                                              : (!collapsed && best < frozenBest);
        if (!takeFree) {
            restoreSubgraph(subShapes, frozenGeom);
            best = frozenBest;
            collapsed = frozenCollapsed;
        } else {
            usedFreeSweeps = true;
        }
    }
    if (collapsed) {
        restoreSubgraph(subShapes, geomBefore);
        box->reportConstraintConflict(TR(
            "Bu kısıtlama bir daireyi/yayı yok ederdi (yarıçap sıfıra iner) ve uygulanmadı. "
            "Kısıtlamalardan birini kaldırın ya da yarıçapa ölçü verin.",
            "This constraint would collapse a circle/arc (radius would go to zero) and was not applied. "
            "Remove one of the constraints or give the radius a dimension."));
        return false;
    }
    // DONMASIZ CİLALAMA (2026-11-26, rastgele senaryo [SINIR] kaydet/yükle; docs/history/h6). Donuk deneme (ilk seçilen
    // şekil yerinde) tam çözüme ulaşamayıp tutarlılık sınırının ALTINDA bir platoda kalabiliyor; dosya açılırken
    // recalculateAll (donmasız) kalanı temizliyor ve serbest yönlerdeki uçlar KAYIYORDU. Ölçüldü (tohum 31 adım 19, Eşit
    // Uzunluk): oturum artığı 7.3e-7, yeniden çözüm 3.6e-10; #71 üzerinde serbest kayan uç 1.5e-4 kaydı. Oturmuş sahneden
    // yeniden çözüm 0 kaydırıyor → kök oturumun eksik yakınsaması. Kabul edilen donuk sonuçtan donmasız geçiş, yalnız
    // iyileştirdiği sürece (çözüme yakın başladığı için şekiller artık mertebesinde kıpırdar).
    if (fixedShape && best <= inconsistentLimit && best > kPolishRatio * (span > 0.0 ? span : 1.0) && !collapsed) {
        for (int pass = 0; pass < kMaxExtraSolvePasses; ++pass) {
            ConstraintSystem polish;
            const double n = solveConstraints(box, anchor, nullptr, false, NONE, polish,
                                              false, extraCirclePairGauge, usedFreeSweeps);
            if (polish.indexOf.empty() || !(n < best * kMinSolveProgressRatio)) break;
            commitConstraintSystem(polish);
            best = n;
        }
        if (radiusCollapsed()) {   // savunma: cilalama asla çöküş üretmemeli
            restoreSubgraph(subShapes, geomBefore);
            box->reportConstraintConflict(conflictMsg);
            return false;
        }
    }
    // Kabul edilecek sonuç platodaysa (cilalama eşiğinin üstü, tutarlılık sınırının altı): Gauss–Newton cilalama.
    if (best <= inconsistentLimit && best > kPolishRatio * (span > 0.0 ? span : 1.0)) {
        const std::vector<double> preGN = snapshotSubgraph(subShapes);
        // Yalnız GEOMETRİYİ iyileştirir; kabul kararı (best) çözücünün KENDİ ölçüsüyle kalır — cilalamanın ölçüsü (süpürme
        // modeli, donuk şekil) farklı tanımlı; best'i ona göre düşürmek tutarsız sonucu kabul ettirdi (fuzz tohum 11, Teğet
        // artığı 0.095; 2026-11-27).
        gaussNewtonPolish(box, anchor, usedFreeSweeps, span);
        if (radiusCollapsed()) restoreSubgraph(subShapes, preGN);   // savunma
    }
    if (best <= kConstraintConflictThreshold) {
        if (outConsistent) *outConsistent = best <= inconsistentLimit;
        return true;
    }
    restoreSubgraph(subShapes, geomBefore);

    (void)restoreX;
    box->reportConstraintConflict(conflictMsg);
    return false;
}

// Sürüklemenin İKİNCİ FAZI. Birinci faz sürüklenen şeklin kanallarını DONDURUR (parmak
// nereye giderse şekil oraya gider, ÖTEKİ şekiller uyum sağlar) — istenen davranış budur,
// ama şeklin KENDİSİNE ait konum kısıtlamaları (eksene/orijine mesafe, eksen pin'i) böyle
// sağlanamaz: düzeltilecek serbest kanal kalmaz. Eskiden bu durumda ya sessizce kabul
// ediliyordu (tek şekil: bilinmeyen sayısı 0) ya da sürükleme tümden reddediliyordu.
// İkinci fazda HİÇBİR ŞEY donmaz; çapa terimi tüm bilinmeyenleri parmağın bıraktığı
// konuma çektiği için çözücü "parmağa EN YAKIN GEÇERLİ konumu" bulur:
//   - Kısmen kısıtlı şekil kalan serbestlik yönünde KAYAR (y=40 ölçülü nokta yatayda gezer).
//   - Tam kısıtlı şekil yerine GERİ DÖNER (hiç kıpırdamamış görünür).
// Dönüş: ikinci faz da çözemediyse false (gerçek çelişki).
// Çözülen alt-grafın AÇIKLIĞI: içindeki şekilleri saran kutunun köşegeni.
// `kDragConvergedRatio` bunu ölçek birimi olarak kullanıyor — residual dünya
// biriminde olduğu için "ne kadar gevşek?" sorusu ancak bir uzunluğa oranlanarak
// çizim büyüklüğünden BAĞIMSIZ sorulabilir (bkz. kDragConvergedRatio).
// Alt-graf boşsa ya da tek bir noktaya çöküyorsa 0 döner; çağıran bu durumda
// oranı sormaz (eski MUTLAK davranışta kalır).
static double shapesSpan(const std::vector<Shape*>& shapes);
static double subgraphSpan(const ConstraintSystem& sys) { return shapesSpan(sys.subgraphShapes); }
static double shapesSpan(const std::vector<Shape*>& shapes) {
    double minX = 0, minY = 0, maxX = 0, maxY = 0;
    bool any = false;
    auto acc = [&](double x, double y) {
        if (!any) { minX = maxX = x; minY = maxY = y; any = true; return; }
        minX = std::min(minX, x); maxX = std::max(maxX, x);
        minY = std::min(minY, y); maxY = std::max(maxY, y);
    };
    for (Shape* s : shapes) {
        if (!s) continue;
        IntersectionData d = s->getIntersectionData();
        switch (d.category) {
            case CAT_LINE:
                acc(d.line.x1, d.line.y1); acc(d.line.x2, d.line.y2); break;
            case CAT_ARC:
                acc(d.arc.cx - d.arc.radius, d.arc.cy - d.arc.radius);
                acc(d.arc.cx + d.arc.radius, d.arc.cy + d.arc.radius); break;
            case CAT_RING:
                acc(d.ring.cx - d.ring.radius, d.ring.cy - d.ring.radius);
                acc(d.ring.cx + d.ring.radius, d.ring.cy + d.ring.radius); break;
            case CAT_ELLIPSE:
                acc(d.ellipse.cx - d.ellipse.rx, d.ellipse.cy - d.ellipse.ry);
                acc(d.ellipse.cx + d.ellipse.rx, d.ellipse.cy + d.ellipse.ry); break;
            default:
                acc(d.point.x, d.point.y); break;
        }
    }
    if (!any) return 0.0;
    return std::hypot(maxX - minX, maxY - minY);
}

// Birinci faz GERÇEKTEN oturdu mu? Öyleyse serbest ikinci fazı çalıştırmaya gerek
// yoktur. Ölçüt çizim ölçeğine göredir — gerekçe: kDragConvergedRatio.
// Çözüm REDDEDİLMEDİ ama kısıtlamalar TAM sağlanamadıysa kullanıcıya bildir.
//
// `kConstraintConflictThreshold` (MUTLAK 1.0) bir REDDETME eşiğidir ve öyle kalmalı;
// altında kalan her şeyi sessizce "tamam" saymak, GERÇEK bir çelişkiyi gizlemek
// demekti (bkz. kConstraintInconsistentRatio — kullanıcının `mod95_2685_943`
// dosyasında ölçülen 3.78e-03'lük çözümsüzlük hiçbir uyarı üretmiyordu).
// GEOMETRİ GERİ SARILMAZ: ulaşılan en iyi hâl commit edilmiş durumdadır ve
// "elden geldiğince oturmuş + uyarı", "hiç değişmemiş + uyarı"dan daha kullanışlıdır.
static void warnIfInconsistent(ShapeBox* box, double residualNorm, double span) {
    if (!box) return;
    const double limit = ConstraintSolver::kConstraintInconsistentRatio * (span > 0.0 ? span : 1.0);
    if (residualNorm <= limit) return;
    char buf[256];
    snprintf(buf, sizeof buf,
             TR("Kısıtlamalar tam olarak sağlanamıyor: en iyi çözümde %.4f birimlik toplam "
                "sapma kalıyor. Eskiz aşırı kısıtlı olabilir — çelişen ölçü ya da "
                "kısıtlamalardan birini kaldırın.",
                "The constraints cannot be fully satisfied: the best solution leaves a total "
                "deviation of %.4f units. The sketch may be over-constrained — remove the conflicting "
                "dimension or one of the constraints."),
             residualNorm);
    box->reportConstraintConflict(buf);
}

// dragFirstPassConverged / dragSecondPass: strict OLMAYAN enforceConstraints'in (programatik çözüm — ör. daire /
// nokta oluşturma, ShapeRepository) iki fazı. Kullanıcı sürüklemesi (enforceConstraintsStrict) bunları kullanmaz:
// orada DragSolver::solveFrame çalışır.
static bool dragFirstPassConverged(double residualNorm, const ConstraintSystem& sys) {
    const double span = subgraphSpan(sys);
    if (span <= 0.0) return true;                      // ölçeklenecek bir şey yok
    return residualNorm <= ConstraintSolver::kDragConvergedRatio * span;
}

static bool dragSecondPass(ShapeBox* box, Shape* movedShape, ShapeType draggedPart) {
    ConstraintSystem freeSys;
    // fixedShape YOK (hiçbir kanal donmaz); draggedPart yalnız "parmak çekişi" için iletilir
    // (bkz. solveConstraints, kDragFingerPullMultiplier).
    double n2 = ConstraintSolver::solveConstraints(box, movedShape, nullptr, false, draggedPart, freeSys, true);
    if (freeSys.indexOf.empty() || n2 > ConstraintSolver::kConstraintConflictThreshold) return false;
    // İkinci faz da birinci fazla AYNI ölçeğe-oranlı ölçütle "oturdu" sayılmalı
    // (bkz. kDragConvergedRatio). Yalnızca MUTLAK eşik (1.0) yetmiyordu: karşılanamayan
    // bir sürüklemede (Açı + Uzunluk 60 ile ucu yukarı çekmek) her kare bir öncekinin
    // sapmasının üstüne kabul ediliyor, 60 birimlik ölçü 60.54'e — boy tercihleri
    // düzeltildikten sonra 60.999'a — kadar SESSİZCE geriliyordu (ölçüldü 2026-11-04).
    // Artık 60.18'de duruyor ve sonraki kareler reddediliyor.
    if (!dragFirstPassConverged(n2, freeSys)) return false;
    ConstraintSolver::commitConstraintSystem(freeSys);
    return true;
}

// Sürüklenen grip KENDİ simetri eşiyle çakışıksa (aynalanan profilin tepe noktası:
// L1.START ↔ L2.START hem simetrik hem çakışık) o nokta ancak EKSENİN ÜZERİNDE
// olabilir — parmağı ÖNCE eksene izdüşür. PointOnShape'teki aynı ders (aşağıda):
// birinci faz sürüklenen grip'i dondurur, eksen dışındaki parmak simetriyle çelişir,
// ikinci faz (serbest çözüm) grip'i ÖNCEKİ konumuna yakın tutar.
//
// EMÜLATÖR TURUNDA BULUNDU (2026-11-05): Aynala artık simetri kurduğu için tepe
// eklemi her aynalı profilde oluşuyor. Ölçüldü: tepe 10 karede (5,-10)'a çekilince
// x=0'da kalıyor ama y yalnızca -1.10'a iniyordu (PointOnShape ile eksene bağlı aynı
// nokta -10.00'a iniyor). Elle kurulan simetride de aynıydı (-1.16) — yeni değil, ama
// artık her aynalamada karşılaşılıyor.
static void snapDraggedGripToSelfSymmetricAxis(ShapeBox* box, Shape* movedShape, ShapeType draggedPart) {
    if (!box || !movedShape || draggedPart == NONE) return;
    const int myGroup = box->findGroupFor(movedShape, draggedPart);
    for (const auto& gc : box->geometricConstraints) {
        if (gc.type != GC_SYMMETRIC) continue;
        Shape* other = nullptr; ShapeType otherGrip = NONE;
        if (gc.shape == movedShape && gc.gripA == draggedPart)      { other = gc.shapeB; otherGrip = gc.gripB; }
        else if (gc.shapeB == movedShape && gc.gripB == draggedPart) { other = gc.shape;  otherGrip = gc.gripA; }
        if (!other) continue;
        if (myGroup < 0 || box->findGroupFor(other, otherGrip) != myGroup) continue;
        // Eksen: p0 + t·d
        double p0x = 0.0, p0y = 0.0, dx, dy;
        if (auto* al = dynamic_cast<Line*>(gc.axisShape)) {
            p0x = al->x1; p0y = al->y1; dx = al->x2 - al->x1; dy = al->y2 - al->y1;
        } else if (gc.axisRef == CMC_AXIS_X) { dx = 1.0; dy = 0.0; }
        else if (gc.axisRef == CMC_AXIS_Y)   { dx = 0.0; dy = 1.0; }
        else continue;
        const double len2 = dx * dx + dy * dy;
        if (len2 < 1e-12) continue;
        double px, py;
        if (!box->getGripPosition(movedShape, draggedPart, px, py)) return;
        const double t = ((px - p0x) * dx + (py - p0y) * dy) / len2;
        const double qx = (p0x + t * dx), qy = (p0y + t * dy);
        if (std::fabs(qx - px) > 1e-9f || std::fabs(qy - py) > 1e-9f)
            movedShape->updateFromGrip(draggedPart, qx, qy, 0.0f, 0.0f);
        return;
    }
}

// Sürüklenen grip PointOnShape ile bir şekle bağlıysa, parmağın konumunu ÖNCE o şeklin
// ÜZERİNE izdüşür.
//
// NEDEN: sürüklemenin birinci fazı sürüklenen grip'in kanallarını DONDURUR (parmak
// nereye giderse orası). Ama parmak hiçbir zaman hedef şeklin TAM üzerinde değildir —
// bir kaç ondalık birim sapar. O sapma PointOnShape residual'ıyla ÇELİŞİR ve donmuş
// kanallar düzeltilemediği için birinci faz HER KAREDE başarısız olur; her karede
// ikinci faza (hiçbir şeyin donmadığı serbest çözüm) düşülür. Sonucu kullanıcı
// bildirdi (2026-08-28): "nokta şekil üzerinden KOPUYOR ... kaydırmak sorunlu
// hissettiriyor ... kaydırma sırasında kısıt hatası alıyorum" — ölçüldü: noktayı
// çizgi boyunca 40 birim kaydırmak çizgiyi 65 birimden 31 birime KISALTIYOR ve nokta
// parmağın gerisinde kalıyordu.
//
// İzdüşüm, isteği kısıtlamanın manifoldu ÜZERİNDE ifade eder: nokta zaten YALNIZCA o
// şeklin üzerinde olabilir, dolayısıyla parmağın oraya izdüşümü kullanıcının GERÇEK
// niyetidir. Böylece birinci faz tutarlı bir durumla başlar ve çözülür.
// "Nokta şekil üzerinde" kısıtı `skip` YOKSAYILDIĞINDA hedef şekil (skip->shapeB) sürüklenen şekle başka kısıtlar üzerinden
// hâlâ bağlı mı? Bağlıysa hedef sürüklenen GÖVDENİN PARÇASIDIR (ör. çokgenin çevrel dairesi: öteki kenarlar üzerinden kenara
// bağlı) ve gövdeyle birlikte taşınır — ona izdüşürmek "ray" saymak olur. collectSubgraph'ın kenar kümesiyle aynı BFS.
static bool targetConnectedWithout(ShapeBox* box, Shape* moved, const GeometricConstraint* skip) {
    std::vector<Shape*> seen = {moved}, queue = {moved};
    auto add = [&](Shape* o) {
        if (o && std::find(seen.begin(), seen.end(), o) == seen.end()) { seen.push_back(o); queue.push_back(o); }
    };
    for (size_t head = 0; head < queue.size(); ++head) {
        Shape* cur = queue[head];
        for (const auto& g : box->coincidentGroups) {
            bool in = false;
            for (const auto& m : g.members) if (m.first == cur) { in = true; break; }
            if (in) for (const auto& m : g.members) add(m.first);
        }
        for (const auto& gc : box->geometricConstraints) {
            if (&gc == skip) continue;
            if (gc.shape == cur)          { add(gc.shapeB); add(gc.axisShape); }
            else if (gc.shapeB == cur)    { add(gc.shape);  add(gc.axisShape); }
            else if (gc.axisShape == cur) { add(gc.shape);  add(gc.shapeB); }
        }
        if (std::find(seen.begin(), seen.end(), skip->shapeB) != seen.end()) return true;
    }
    return false;
}

static void snapDraggedGripToPointOnShape(ShapeBox* box, Shape* movedShape, ShapeType draggedPart) {
    if (!box || !movedShape || draggedPart == NONE) return;
    // Tutulan grip BİRDEN ÇOK "Nokta Şekil Üzerinde"ye bağlıysa (iki şeklin KESİŞİMİ: Oldham kaplininde yüzen diskin merkezi iki
    // yuvanın kesişiminde, 65. teknik resim) izdüşüm YOK: aşağıdaki döngü yalnız İLK kısıtı bulup parmağı yalnız o sonsuz
    // doğruya/çembere izdüşürüyordu — oysa nokta ikisinin de üzerinde olmalı; tek şekle izdüşüm kesişimden uzak (erişilemez)
    // bir hedef üretiyor, 1. faz HER KAREDE "karşılanamaz" çıkıyor, 2. faz parmağı gecikmeli izliyordu (ölçüldü: parmaktan
    // 1–20 birim geride, dönüşte yolu kaybediyor). Çözücü kesişimi kendisi bulur (parmağa en yakın geçerli konum).
    {
        int onShapes = 0;
        for (const auto& gc : box->geometricConstraints)
            if (gc.type == GC_POINT_ON_SHAPE && gc.shapeB && gc.shape == movedShape && gc.gripA == draggedPart) ++onShapes;
        if (onShapes >= 2) { box->dragTrackValid = false; return; }
    }
    for (const auto& gc : box->geometricConstraints) {
        if (gc.type != GC_POINT_ON_SHAPE || !gc.shapeB) continue;
        if (gc.shape != movedShape || gc.gripA != draggedPart) continue;
        // Grip ayrıca bir EKSENE çiviliyse hedefe izdüşürülmez: eksen ile hedef şeklin kesişimi tek
        // noktadır, izdüşüm parmağın eksen boyunca hareketini her karede SİLER ve grip yerinden
        // kıpırdayamaz. Grip'in tek serbestliği eksen boyunca kaymaktır; hedef şekil (serbestse) onu
        // izler, değilse kare çözücüde elenir. (2026-11-15, 46. teknik resim — krank-biyel: biyelin
        // X eksenindeki sürgü ucu pistonun kenarına "nokta şekil üzerinde" ile bağlı; uç sürüklenince
        // mekanizma hiç oynamıyordu.)
        const CoincidentMasterCategory pin = box->gripPinCategory(movedShape, draggedPart);
        if (pin == CMC_AXIS_X || pin == CMC_AXIS_Y) return;
        double px, py;
        if (!box->getGripPosition(movedShape, draggedPart, px, py)) return;
        double qx = px, qy = py;
        if (auto* lb = dynamic_cast<Line*>(gc.shapeB)) {
            double dx = lb->x2 - lb->x1, dy = lb->y2 - lb->y1;
            double len2 = dx * dx + dy * dy;
            if (len2 < 1e-12) return;
            // SONSUZ doğruya izdüşüm — PointOnShape residual'ı da sonsuz doğruyu
            // kullanıyor (segment sınırı yok), ikisi TUTARLI olmalı.
            double t = ((px - lb->x1) * dx + (py - lb->y1) * dy) / len2;
            qx = (lb->x1 + t * dx);
            qy = (lb->y1 + t * dy);
        } else {
            double cx, cy, r;
            if (!GeometricConstraints::getCircleData(gc.shapeB, cx, cy, r)) return;
            double vx = px - cx, vy = py - cy;
            double d = std::sqrt(vx * vx + vy * vy);
            if (d < 1e-9) return;
            qx = (cx + vx / d * r);
            qy = (cy + vy / d * r);
        }
        if (std::fabs(qx - px) > 1e-9f || std::fabs(qy - py) > 1e-9f)
            movedShape->updateFromGrip(draggedPart, qx, qy, 0.0f, 0.0f);

        // RİJİT KAYDIRMA. Sürüklenen grip'i parmak kaydırdığında, şeklin ÖTEKİ ucu
        // yerinde kalırsa boy KISALIR — üstelik bu kayıp çözücü daha ÇALIŞMADAN,
        // sırf canlı geometri güncellendiği için oluşur, dolayısıyla hiçbir residual
        // terimi (yumuşak "boyu koru" dahil) onu geri getiremez: referans uzunluk da
        // aynı anda kısalmış olur (ratchet). Ölçüldü (2026-08-28, kullanıcı bildirimi
        // "kaydırmak sorunlu hissettiriyor"): noktayı 40 birim kaydırmak çizgiyi
        // 65 → 31 birime indiriyordu, kare başına ~3.5 birim.
        //
        // Çare: parmağın bu KAREDEKİ kaymasını şeklin öteki ucuna da uygula, yani
        // şekli rijit kaydır. YALNIZCA yönü zaten kilitliyken yapılır: yön serbestse
        // (ör. ucu bir çemberin üzerinde gezen serbest bir çizgi) kullanıcı ucu
        // çekerken çizginin uzayıp dönmesini bekler, tümden kaymasını DEĞİL.
        // RİJİT KAYDIRMA HER ZAMAN uygulanır — şeklin yönü başka bir kısıtlamayla
        // kilitli OLMASA bile.
        //
        // 2026-08-28'de (6. tur) burada bir `orientationIsLocked` kapısı vardı: yönü
        // serbest bir çizgide kullanıcının "ucu çekince çizginin uzayıp dönmesini"
        // beklediği VARSAYILMIŞTI. Bu benim varsayımımdı, bir kullanıcı bildirimi
        // değil — ve 2026-08-29'da kullanıcı tam tersini bildirdi: "bağlandığı
        // noktadan tutup sürüklediğimde yatay olmayan çizgi SONSUZA DOĞRU YATAY
        // OLUYOR." ÖLÇÜLDÜ: uzak uç çakılı kaldığı için çizgi onun etrafında dönüyor,
        // bağlı uç 100 birim kaydırılınca açı −35.5° → −20.5°, boy 135 → 224 oluyor
        // ve sürükledikçe yataya asimptotik yaklaşıyordu.
        //
        // GEREKÇE: kullanıcının tuttuğu şey bir EKLEM — tek serbestliği "ray boyunca
        // kaymak". O jestin doğal okuması eklemi KAYDIRMAKTIR, çizgiyi germek değil.
        // Çizgiyi gerip döndürmek isteyen kullanıcı zaten SERBEST ucu tutar; o yol
        // (grip PointOnShape ile bağlı olmadığı için) bu koddan hiç geçmiyor.
        if (box->dragTrackValid &&
            box->dragTrackShape == movedShape && box->dragTrackPart == draggedPart) {
            float ddx = qx - box->dragTrackX, ddy = qy - box->dragTrackY;
            if ((std::fabs(ddx) > 1e-9f || std::fabs(ddy) > 1e-9f) && dynamic_cast<Line*>(movedShape)) {
                auto* ml = static_cast<Line*>(movedShape);
                if (draggedPart == START_POINT)
                    ml->updateFromGrip(END_POINT,   ml->x2 + ddx, ml->y2 + ddy, 0.0f, 0.0f);
                else if (draggedPart == END_POINT)
                    ml->updateFromGrip(START_POINT, ml->x1 + ddx, ml->y1 + ddy, 0.0f, 0.0f);
            }
        }
        box->dragTrackShape = movedShape;
        box->dragTrackPart  = draggedPart;
        box->dragTrackX     = qx;
        box->dragTrackY     = qy;
        box->dragTrackValid = true;
        return;
    }
    // Sürüklenen PARÇA bir grip değil (GÖVDE sürüklemesi) olabilir: bu durumda şeklin
    // TÜM kanalları parmakta donar, dolayısıyla PointOnShape ile bağlı ucu hedef
    // şeklin ÜZERİNDEN ÇIKAR ve birinci faz çelişir. Her karede ikinci faza düşülünce
    // hedef çizgi ve ONA bağlı ÖTEKİ şekiller de oynar — kullanıcı bildirimi
    // (2026-08-28): "birisinin bağlı noktasını hareket ettirdiğimde diğer çizgi de
    // absürd bir şekilde hareket ediyor. Gövdeden tutup hareket ettirdiğimde de aynı."
    // (ölçüldü: gövde sürüklemesinde öteki çizgi 1.87 birim kayıyordu).
    //
    // Çare grip'tekiyle AYNI fikir: bağlı ucu hedefin üzerine izdüşür, aradaki farkı
    // ŞEKLİN TAMAMINA uygula — yani şekil parmağı takip ederken bağlı ucu hedef şeklin
    // üzerinde KAYAR. Yalnızca şeklin TEK bir PointOnShape kısıtı varken yapılır:
    // iki bağlı uç varsa öteleme ikisini birden sağlayamaz, orada çözücüye bırakılır.
    if (draggedPart == BODY_LINE || draggedPart == BODY_ARC || draggedPart == BODY_POINT ||
        draggedPart == CENTER_POINT_RING || draggedPart == CENTER_POINT_ARC) {
        const GeometricConstraint* only = nullptr;
        int count = 0;
        for (const auto& gc : box->geometricConstraints) {
            if (gc.type != GC_POINT_ON_SHAPE || !gc.shapeB || gc.shape != movedShape) continue;
            only = &gc; count++;
        }
        // Hedef gövdenin parçasıysa (bkz. targetConnectedWithout) izdüşüm YOK (2026-11-17, kullanıcı telefonda: Çokgen
        // aracıyla çizilen üçgen kenarından sürüklenirken takılıyor ve sıçrıyordu). Ölçüldü: kenarın ucu KARE BAŞINDAKİ
        // çevrel daireye izdüşürülüyor, üçgen ancak dairenin içinde dönebiliyordu — kenar parmağın yarı hızında (60 karede
        // 6.66 geride), dairesel jestte izdüşüm dairenin öbür yanına geçince tek karede 7.99 sıçrama. İki katmanlı
        // çözücüden ÖNCE de aynıydı (eb11b8e ölçüldü); çözücü kenara hiç dokunmuyordu (1. faz donuk pozda oturuyordu).
        // Bağlı uç ayrıca bir EKSENE çiviliyse de izdüşüm YOK (grip dalındaki kuralın gövde karşılığı; 51. teknik resim,
        // 2026-11-17): eksen ile hedefin kesişimi tek nokta, izdüşüm şeklin tek hareketini siliyordu — ölçüldü: İskoç
        // boyunduruğunda biyel kolu (başı X ekseninde ve kulisin üzerinde) gövdeden ±30 çekilince kulis hiç oynamıyordu.
        const CoincidentMasterCategory onlyPin = (count == 1 && only) ? box->gripPinCategory(movedShape, only->gripA) : CMC_GRIP;
        if (count == 1 && only && onlyPin != CMC_AXIS_X && onlyPin != CMC_AXIS_Y && !targetConnectedWithout(box, movedShape, only)) {
            double px, py;
            if (box->getGripPosition(movedShape, only->gripA, px, py)) {
                double qx = px, qy = py;
                bool ok = false;
                if (auto* lb = dynamic_cast<Line*>(only->shapeB)) {
                    double dx = lb->x2 - lb->x1, dy = lb->y2 - lb->y1;
                    double len2 = dx * dx + dy * dy;
                    if (len2 >= 1e-12) {
                        double t = ((px - lb->x1) * dx + (py - lb->y1) * dy) / len2;
                        qx = (lb->x1 + t * dx); qy = (lb->y1 + t * dy); ok = true;
                    }
                } else {
                    double cx, cy, r;
                    if (GeometricConstraints::getCircleData(only->shapeB, cx, cy, r)) {
                        double vx = px - cx, vy = py - cy, d = std::sqrt(vx * vx + vy * vy);
                        if (d >= 1e-9) { qx = (cx + vx / d * r); qy = (cy + vy / d * r); ok = true; }
                    }
                }
                if (ok && (std::fabs(qx - px) > 1e-9f || std::fabs(qy - py) > 1e-9f)) {
                    if (auto* ml = dynamic_cast<Line*>(movedShape))
                        ml->updateFromGrip(BODY_LINE, ml->x1 + (qx - px), ml->y1 + (qy - py), 0.0f, 0.0f);
                }
            }
        }
    }
    // Bu grip PointOnShape ile bağlı değil — izleme durumunu geçersiz kıl.
    box->dragTrackValid = false;
}

// Sürüklenen şekil bir PointOnShape'in HEDEFİ ise (ona "üzerindeyim" diyen başka
// şekiller varsa), o şekilleri aynı deltayla RİJİT götürür.
//
// NEDEN (2026-08-30, çokgen turu): `snapDraggedGripToPointOnShape` yalnızca SAHİP
// tarafını ele alıyordu — sürüklenen grip'in kendisi bağlıysa. Simetrik durum
// (hedef taşınıyor) boştaydı ve çözücü tek başına RİJİT ÖTELEMEYİ BULAMIYOR: en
// küçük kareler, çapa terimiyle uzlaşıp hedefi YARI YOLDA bırakıyor ve serbest
// kalan boyut kanallarını kısıyor. ÖLÇÜLDÜ (6-gen, çevrel daire (0,0)→(100,60)):
// daire (81.38, 43.30)'da kalıyor, çokgen 1.5 birim oynuyor, kenarlar 50 → 35.7
// KÜÇÜLÜYORDU. Alt-graf önce rijit ötelendiğinde: daire tam (100,60), çokgen tam
// (100,60), kenarlar 50.00 (ölçüldü).
//
// `translateSubgraphBy` ile AYNI fikir — o da çözücüye iyi bir başlangıç tahmini
// vermek için kısıtlama grafındaki her şeyi rijit öteliyor (bkz.
// addCoincidentToAxis / addFixedPoint). Buradaki fark yalnızca tetikleyici:
// kısıtlama EKLEME değil, SÜRÜKLEME.
//
// Yalnızca GÖVDE/MERKEZ sürüklemesinde çalışır: bir grip sürükleniyorsa kullanıcı
// şekli taşımıyor, YENİDEN BİÇİMLENDİRİYOR demektir; orada takipçileri rijit
// götürmek yanlış olur (çözücü boyut/dönme kanallarını kullanmalı).
static void rigidShiftPointOnShapeFollowers(ShapeBox* box, Shape* movedShape, ShapeType draggedPart) {
    if (!box || !movedShape) return;
    if (draggedPart != BODY_LINE && draggedPart != BODY_ARC && draggedPart != BODY_POINT &&
        draggedPart != CENTER_POINT_RING && draggedPart != CENTER_POINT_ARC &&
        draggedPart != CENTER_POINT_ELLIPSE) {
        box->hostTrackValid = false;
        return;
    }
    bool isHost = false;
    for (const auto& gc : box->geometricConstraints)
        if (gc.type == GC_POINT_ON_SHAPE && gc.shapeB == movedShape) { isHost = true; break; }
    if (!isHost) { box->hostTrackValid = false; return; }

    // Hedefin "konumu": daire/yay merkezi, çizgi için ilk uç — yalnızca kare-kare
    // FARK için kullanılıyor, mutlak değeri önemsiz.
    double hx, hy;
    double cx, cy, r;
    if (GeometricConstraints::getCircleData(movedShape, cx, cy, r)) { hx = cx; hy = cy; }
    else if (auto* ml = dynamic_cast<Line*>(movedShape)) { hx = ml->x1; hy = ml->y1; }
    else if (!box->getGripPosition(movedShape, draggedPart, hx, hy)) { box->hostTrackValid = false; return; }

    if (box->hostTrackValid && box->hostTrackShape == movedShape &&
        box->hostTrackPart == draggedPart) {
        float ddx = hx - box->hostTrackX, ddy = hy - box->hostTrackY;
        if (std::fabs(ddx) > 1e-9f || std::fabs(ddy) > 1e-9f) {
            // Ötelenecek küme = HEDEFİN kısıtlama alt-grafı EKSİ hedefin kendisi.
            //
            // Takipçileri tek tek gezip her biri için alt-graf ötelemek ÇİFT SAYAR:
            // çokgende altı kenarın hepsi aynı daireye bağlı ve hepsi AYNI alt-grafta,
            // dolayısıyla her şekil altı kez ötelenirdi. Hedefin kendisi de dışlanmalı —
            // onun konumunu parmak zaten belirledi. İkisi birlikte ölçüldü (2026-08-30,
            // kare kare sürükleme): hedef (100,60) iken daire (163,161)'e fırlıyor,
            // çokgen (469,286)'ya savruluyor, kenarlar 50 → 2.32'ye çöküyordu.
            ShapeRepository::translateSubgraphBy(box, movedShape, ddx, ddy, movedShape);
        }
    }
    box->hostTrackShape = movedShape;
    box->hostTrackPart  = draggedPart;
    box->hostTrackX     = hx;
    box->hostTrackY     = hy;
    box->hostTrackValid = true;
}

// Gövde sürüklemesinde şeklin KONUMUNU temsil eden nokta. Yalnızca kare-kare FARK
// için kullanılır, mutlak değeri önemsiz — çizgide ilk uç, daire/yayda merkez.
static bool bodyDragReference(ShapeBox* box, Shape* s, ShapeType part, double& x, double& y) {
    if (part != BODY_LINE && part != BODY_ARC && part != BODY_POINT &&
        part != CENTER_POINT_RING && part != CENTER_POINT_ARC &&
        part != CENTER_POINT_ELLIPSE && part != BODY_RING && part != BODY_ELLIPSE)
        return false;
    if (auto* l = dynamic_cast<Line*>(s)) { x = l->x1; y = l->y1; return true; }
    double cx, cy, r;
    if (GeometricConstraints::getCircleData(s, cx, cy, r)) { x = cx; y = cy; return true; }
    return box->getGripPosition(s, part, x, y);
}

// GÖVDE sürüklemesinde çözücü şekli parmağın bıraktığı yere GÖTÜREMEDİYSE, kalan
// farkı şeklin kısıtlama alt-grafına RİJİT uygular — şekil ve ona bağlı her şey
// birlikte gider.
//
// NEDEN (2026-08-30, çokgen ikinci turu): kullanıcı çokgeni KENARINDAN tutup
// taşıyamıyordu. Kenar, PointOnShape'in SAHİP tarafında; `rigidShiftPointOnShapeFollowers`
// yalnızca HEDEF tarafını ele alıyor, `snapDraggedGripToPointOnShape` ise bağlı ucu
// hedef üzerinde KAYDIRIYOR — ama çokgende kenar kayamaz (öteki kenarlar kilitli),
// dolayısıyla çözücü her şeyi geri çekiyordu. ÖLÇÜLDÜ: kenar ortası hedeften 62.28
// birim geride kalıyor, çokgen 20 karede yalnızca 35.6 birim gidiyordu.
//
// KRİTER ÖLÇÜMDEN GELİR, tip listesinden değil: "çözücü hedefe götürebildi mi?"
// Götürebiliyorsa artık ≈ 0 olur ve bu fonksiyon HİÇBİR ŞEY yapmaz. Ray senaryosunda
// (bağlı uç ray üzerinde serbestçe kayabilir) çözücü zaten götürüyor — ölçüldü,
// artık-öteleme açıkken de kapalıyken de sonuç AYNI, ray yerinde kalıyor.
//
// ── SABİTLEYİCİ KAPISI (bu olmadan mekanizma YIKICI) ─────────────────────────
// Naif hali ölçüldüğünde konumu BİLEREK tutan kısıtlamaları EZİYORDU: orijine
// çakışık uç (0,0)'dan (80,60)'a, sabit nokta (10,10)'dan (90,70)'e, X eksenine
// pinli uç y=0'dan y=50'ye KOPUYORDU — çünkü orada artık büyük olmasının sebebi
// "çözücü beceremedi" değil, "kısıtlama izin vermiyor"du. İkisi ayırt edilmeli:
// alt-grafta konumu sabitleyen bir kısıtlama varsa artık MEŞRUDUR, dokunulmaz.
bool ConstraintSolver::subgraphHasPositionAnchor(ShapeBox* box, const std::vector<Shape*>& subgraph) {
    for (const auto& gc : box->geometricConstraints)
        if (gc.type == GC_FIXED_POINT &&
            std::find(subgraph.begin(), subgraph.end(), gc.shape) != subgraph.end())
            return true;
    for (const auto& g : box->coincidentGroups) {
        if (g.pin == CMC_GRIP) continue;          // serbest grup — sabitleyici değil
        for (const auto& m : g.members)
            if (std::find(subgraph.begin(), subgraph.end(), m.first) != subgraph.end())
                return true;
    }
    return false;
}

static void rigidShiftUnreachedBodyDrag(ShapeBox* box, Shape* movedShape, ShapeType draggedPart,
                                        float wantX, float wantY, bool wantValid) {
    if (!box || !movedShape || !wantValid) return;
    double gotX, gotY;
    if (!bodyDragReference(box, movedShape, draggedPart, gotX, gotY)) return;
    const float rx = wantX - gotX, ry = wantY - gotY;
    if (std::fabs(rx) < 1e-4f && std::fabs(ry) < 1e-4f) return;   // çözücü götürdü

    std::vector<Shape*> subgraph;
    ConstraintSolver::collectSubgraph(box, movedShape, subgraph);
    if (ConstraintSolver::subgraphHasPositionAnchor(box, subgraph)) return;   // artık MEŞRU
    for (Shape* s : subgraph) ShapeRepository::translateOneShapeBy(s, rx, ry);
}

void ConstraintSolver::enforceConstraints(ShapeBox* box, Shape* movedShape, ShapeType draggedPart) {
    if (!box) return;
    box->pendingConstraintWarning.clear();
    if (box->coincidentGroups.empty() && box->geometricConstraints.empty()) return;
    // Parmağın bıraktığı yer — çözücü ÇALIŞMADAN ÖNCE okunmalı.
    double wantX = 0, wantY = 0;
    const bool wantValid = bodyDragReference(box, movedShape, draggedPart, wantX, wantY);
    snapDraggedGripToPointOnShape(box, movedShape, draggedPart);
    snapDraggedGripToSelfSymmetricAxis(box, movedShape, draggedPart);
    rigidShiftPointOnShapeFollowers(box, movedShape, draggedPart);
    ConstraintSystem sys;
    double residualNorm = solveConstraints(box, movedShape, movedShape, false, draggedPart, sys, true);
    // Eşiğin ALTINDA kalmak "oturdu" DEMEK DEĞİLDİR — bkz. kDragConvergedRatio.
    const bool firstPassUsable = (residualNorm <= kConstraintConflictThreshold);
    if (firstPassUsable) {
        if (!sys.indexOf.empty()) commitConstraintSystem(sys);
        if (dragFirstPassConverged(residualNorm, sys)) {
            rigidShiftUnreachedBodyDrag(box, movedShape, draggedPart, wantX, wantY, wantValid);
            return;
        }
    }
    if (dragSecondPass(box, movedShape, draggedPart)) {
        rigidShiftUnreachedBodyDrag(box, movedShape, draggedPart, wantX, wantY, wantValid);
        return;
    }
    if (firstPassUsable) {   // ikinci faz iyileştiremedi: birinci fazın sonucu geçerli
        rigidShiftUnreachedBodyDrag(box, movedShape, draggedPart, wantX, wantY, wantValid);
        return;
    }
    box->reportConstraintConflict(TR("Kısıtlamalar birbiriyle çelişiyor. Kısıtlamalardan birini kaldırın.",
                                       "The constraints conflict with each other. Remove one of the constraints."));
}

void ConstraintSolver::settleAfterDimensionChange(ShapeBox* box) {
    if (!box) return;
    // yakınsama + tutarsızlık uyarısı + tam-kısıtlı bayrakları
    double prev = recalculateAll(box);
    // TEK bir recalculateAll artık kısıtlı (fazladan ama tutarlı kısıtlar) sahnelerde
    // erken plato yapabiliyor; yeniden çağırmak ise ilerletiyor. Ölçüldü (2026-11-07,
    // dizi kopyalarına elle Yatay/Eş Uzunluk/mesafe eklenmiş sahne, boy 50 → 80): ilk
    // çağrı 79.9756'da kalıyor (0.109 sapma uyarısıyla), sonraki her çağrı artığı ~8 kat
    // düşürüyor, 5 çağrıda 80.000000. Gerçek bir çelişkide ilk tekrarda plato → döngü
    // biter. Ölçü değişimi TEK bir kullanıcı eylemi olduğundan maliyet kabul edilebilir.
    for (int round = 0; round < 8 && prev > 0.0; ++round) {
        const double w = recalculateAll(box);
        if (w >= prev * kMinSolveProgressRatio) break;
        prev = w;
    }
}

// Saf artık değerlendirmesi (çözücü YİNELENMEZ, yumuşak satırlar hariç — residualNorm ile
// AYNI ölçüt). İlk sürüm solveConstraints'in döndürdüğü artığı kullanıyordu; o "BURADAN
// çözülebilir mi"yi ölçer, "şu anki geometri kısıtları sağlıyor mu"yu değil (yayı çizgiden
// 1.8 uzakta kalmış bir sahne "tutarlı" sayılmıştı — test_arc_sweep_dimension_is_defended).
static double subgraphResidualNow(ShapeBox* box, Shape* anchor, bool freeSweeps,
                                  double& outSpan, double& outMaxAbs) {
    ConstraintSystem sys;
    ConstraintSolver::buildUnknownVector(box, anchor, nullptr, false, NONE, sys, freeSweeps);
    std::vector<double> F;
    std::vector<char> softRows;
    ConstraintSolver::evalResiduals(box, sys, sys.x, F, nullptr, &softRows);
    double s2 = 0.0;
    for (size_t i = 0; i < F.size(); ++i) if (i >= softRows.size() || !softRows[i]) s2 += F[i] * F[i];
    outSpan = subgraphSpan(sys);
    outMaxAbs = 1.0;
    for (double v : sys.x) outMaxAbs = std::max(outMaxAbs, std::fabs(v));
    return std::sqrt(s2);
}

// Tutarlılık sınırı: kConstraintInconsistentRatio × açıklık. Eskiden float saklama için 2 × FLT_EPSILON × |koordinat| ×
// açıklık tabanı da vardı (ölçüm: (900, -650)'ye Sabit Nokta verilen sahnede 3.9e-3); geometri double olunca taban kaçağın
// şişirdiği koordinatla büyüyüp bozuk sonuçları "tutarlı" saydırıyordu (tohum 11: 755'e fırlayan çizgi → sınır 4.3e-2).
// Kaldırıldı (2026-11-26, kullanıcı kararı; bkz. ConstraintSolver.h kConstraintInconsistentRatio).
static double consistencyLimit(double span) {
    return ConstraintSolver::kConstraintInconsistentRatio * (span > 0.0 ? span : 1.0);
}

bool ConstraintSolver::isSubgraphConsistent(ShapeBox* box, Shape* anchor) {
    if (!box || !anchor) return true;
    for (bool freeSweeps : {false, true}) {
        double span, maxAbs;
        const double r = subgraphResidualNow(box, anchor, freeSweeps, span, maxAbs);
        (void)maxAbs;
        if (r <= consistencyLimit(span)) return true;
    }
    return false;
}

ConstraintSolver::ConsistencyScale ConstraintSolver::subgraphScale(ShapeBox* box, Shape* anchor) {
    ConsistencyScale s;
    if (box && anchor) subgraphResidualNow(box, anchor, false, s.span, s.maxAbs);   // yalnızca ölçek
    return s;
}

double ConstraintSolver::subgraphResidualRatio(ShapeBox* box, Shape* anchor) {
    if (!box || !anchor) return 0.0;
    double best = std::numeric_limits<double>::infinity();
    for (bool freeSweeps : {false, true}) {
        double span, maxAbs;
        const double r = subgraphResidualNow(box, anchor, freeSweeps, span, maxAbs);
        best = std::min(best, r / std::max(span, 1e-12));
    }
    return best;
}

bool ConstraintSolver::isSubgraphConsistentAtScale(ShapeBox* box, Shape* anchor, const ConsistencyScale& pre) {
    if (!box || !anchor) return true;
    // Ölçek İŞLEM ÖNCESİNDEN: çözücü çözümsüz bir istekte uçları on binlere FIRLATABİLİYOR
    // (ölçüldü: yatay çizgi uçları -27 628 / -63 964) — sonraki açıklıkla sınır da şişer
    // ve kaçağın kendisi "tutarlı" kararı verdirirdi.
    for (bool freeSweeps : {false, true}) {
        double span, maxAbs;
        const double r = subgraphResidualNow(box, anchor, freeSweeps, span, maxAbs);
        if (r <= consistencyLimit(pre.span)) return true;
    }
    return false;
}

ConstraintSolver::DimensionEditGuard::DimensionEditGuard(ShapeBox* box, Shape* a, Shape* b)
    : box_(box), preConsistent_(true) {
    if (!box_ || !a) return;
    collectSubgraph(box_, a, sub_);
    if (b && std::find(sub_.begin(), sub_.end(), b) == sub_.end()) {
        std::vector<Shape*> other;
        collectSubgraph(box_, b, other);
        sub_.insert(sub_.end(), other.begin(), other.end());
    }
    before_ = snapshotSubgraph(sub_);
    for (const CoincidentGroup& g : box_->coincidentGroups) rootSides_.push_back(g.rootSide);
    preConsistent_ = isSubgraphConsistent(box_, a) && (!b || isSubgraphConsistent(box_, b));
    subgraphResidualNow(box_, a, false, preSpan_, preMaxAbs_);   // yalnızca ölçek
}

bool ConstraintSolver::DimensionEditGuard::settleOrRestore(
        Shape* anchor, std::vector<GeometricConstraint>& savedConstraints, const std::string& msg) {
    settleAfterDimensionChange(box_);
    if (!preConsistent_) return true;
    if (isSubgraphConsistentAtScale(box_, anchor, ConsistencyScale{preSpan_, preMaxAbs_})) return true;
    restoreSubgraph(sub_, before_);
    restoreRootSides();
    box_->geometricConstraints = std::move(savedConstraints);
    updateFullyConstrainedFlags(box_);
    box_->gpuDataDirty = true;
    box_->pendingConstraintWarning.clear();
    box_->reportConstraintConflict(msg);
    return false;
}

// Fuzz tohum 11 (2026-11-29): reddedilen Mesafe Y, settleAfterDimensionChange'in recalculateAll'u sırasında bir çizgi–yay
// eklemine rootSide yazıyordu; geometri geri döndü ama kayıt kaldı → geri al → yinele farkı. Ölçü yolu grupları
// eklemez/silmez; sayı değiştiyse (savunma) dokunulmaz.
void ConstraintSolver::DimensionEditGuard::restoreRootSides() {
    if (!box_ || rootSides_.size() != box_->coincidentGroups.size()) return;
    for (size_t i = 0; i < rootSides_.size(); ++i) box_->coincidentGroups[i].rootSide = rootSides_[i];
}

void ConstraintSolver::DimensionEditGuard::restoreAndReport(
        std::vector<GeometricConstraint>& savedConstraints, const std::string& msg) {
    restoreSubgraph(sub_, before_);
    restoreRootSides();
    box_->geometricConstraints = std::move(savedConstraints);
    updateFullyConstrainedFlags(box_);
    box_->gpuDataDirty = true;
    box_->pendingConstraintWarning.clear();
    box_->reportConstraintConflict(msg);
}

ConstraintSolver::CollapseRefScope::CollapseRefScope(ShapeBox* b) : box(b), owner(false) {
    if (box && !box->collapseRefLen) { box->collapseRefLen = &map; owner = true; }
}
ConstraintSolver::CollapseRefScope::~CollapseRefScope() {
    if (owner && box) box->collapseRefLen = nullptr;
}

double ConstraintSolver::recalculateAll(ShapeBox* box) {
    if (!box) return 0.0;
    CollapseRefScope collapseRef(box);   // ek geçişler aynı bariyer referansını görsün
    box->pendingConstraintWarning.clear();
    std::set<Shape*> done;
    double worst = 0.0;
    // Grupları şekle göre BİR KEZ indeksle: bileşenin grupları her bileşende bütün listeyi taramadan
    // çıkarılır (settleLineArcJointSides). Grup listesi bu fonksiyon boyunca büyüyüp küçülmüyor.
    std::unordered_map<Shape*, std::vector<int>> groupsOf;
    for (int gi = 0; gi < (int)box->coincidentGroups.size(); ++gi)
        for (const auto& m : box->coincidentGroups[gi].members)
            if (m.first) groupsOf[m.first].push_back(gi);
    for (Shape* seed : box->shapes) {
        if (!seed || done.count(seed)) continue;
        std::vector<Shape*> comp;
        collectSubgraph(box, seed, comp);
        for (Shape* m : comp) done.insert(m);
        if (comp.size() <= 1 && box->geometricConstraints.empty()) continue;

        // solveAndCommitOrReject ile AYNI yakınsama döngüsü — ama REDDETME YOK.
        // Gerçek bir çelişki varsa artık PLATOYA oturur, döngü kesilir ve geometri
        // ulaşılan EN İYİ halinde bırakılır (geri alınmaz): kullanıcı "yeniden
        // hesapla" derken sahnesinin geri sarılmasını değil, elden geldiğince
        // oturtulmasını bekler.
        double span = 0.0;
        auto converge = [&](bool freeArcSweeps) {
            ConstraintSystem sys;
            double best = solveConstraints(box, seed, nullptr, false, NONE, sys, false, nullptr, freeArcSweeps);
            span = subgraphSpan(sys);
            if (!sys.indexOf.empty()) commitConstraintSystem(sys);
            for (int pass = 0; pass < kMaxExtraSolvePasses; ++pass) {
                ConstraintSystem next;
                double n = solveConstraints(box, seed, nullptr, false, NONE, next, false, nullptr, freeArcSweeps);
                if (n >= best * kMinSolveProgressRatio) break;
                commitConstraintSystem(next);
                best = n;
                span = subgraphSpan(next);
            }
            return best;
        };

        const std::vector<double> geomBefore = snapshotSubgraph(comp);
        double best = converge(/*freeArcSweeps=*/false);
        double nearTangentGap = 0.0;
        bool usedFreeSweeps = false;
        settleNearTangentJoints(box, comp, span, best, [&](bool freeSweeps) { return converge(freeSweeps); },
                                nearTangentGap);   // bkz. settleNearTangentJoints

        // DONUK SÜPÜRME MODELİ ÇÖZÜMSÜZ KALDIYSA yayların süpürmesini serbest bırakıp
        // TEKRAR dene (bkz. solveConstraints'in freeArcSweeps parametresi). Bu sıralama
        // bilinçli: donuk model varsayılandır (rijit yay ötelemesi onu gerektirir),
        // serbest süpürme yalnızca ÖLÇÜLMÜŞ bir çözümsüzlüğün GERİ DÜŞÜŞÜDÜR.
        //
        // İKİNCİ DENEME BAŞTAN BAŞLAR (geomBefore'a dönülerek), donuk geçişin bıraktığı
        // yerden DEĞİL. Gerekçe ölçüldü: çözümsüz donuk geçiş geometriyi belirgin
        // biçimde DEFORME ediyor (yay merkezi kayıyor, "yatay" çizgiler eğiliyor) ve
        // serbest geçiş o bozuk başlangıçtan doğru havzayı bulamıyordu — yay uçlarının
        // hangi kesişime oturacağı süreklilikle seçildiği için başlangıç durumu ÖNEMLİ.
        //
        // KÖTÜLEŞTİRMEZ: iki sonuçtan hangisi daha iyiyse o TUTULUR, öteki geri alınır.
        //
        // Eşik HASSASİYET eşiğidir (kConstraintPrecisionRatio), tutarsızlık eşiği değil: donuk
        // model tutarlı görünen ama CNC için gevşek bir uzlaşmada da takılabiliyor (33. teknik resim).
        if (best > kConstraintPrecisionRatio * (span > 0.0 ? span : 1.0)) {
            const std::vector<double> frozenGeom = snapshotSubgraph(comp);
            const double frozenBest = best, frozenSpan = span;
            restoreSubgraph(comp, geomBefore);
            const double freed = converge(/*freeArcSweeps=*/true);
            if (freed < frozenBest) {
                best = freed;
                usedFreeSweeps = true;
            } else {
                restoreSubgraph(comp, frozenGeom);
                best = frozenBest;
                span = frozenSpan;
            }
        }
        std::vector<int> compGroups;
        for (Shape* m : comp) {
            auto it = groupsOf.find(m);
            if (it != groupsOf.end()) compGroups.insert(compGroups.end(), it->second.begin(), it->second.end());
        }
        std::sort(compGroups.begin(), compGroups.end());
        compGroups.erase(std::unique(compGroups.begin(), compGroups.end()), compGroups.end());
        settleLineArcJointSides(box, comp, compGroups, span, best,
                                [&](bool freeSweeps) { return converge(freeSweeps); });

        // Yakınsama KENDİ doğal sonuna geldi. Hâlâ artık kalıyorsa bu bir yakınsama
        // sorunu DEĞİL, çözümü olmayan (aşırı kısıtlı ya da çelişkili) bir sistemdir —
        // sessizce geçilmemeli. Uyarı bilinçli olarak döngünün SONUNDA verilir ki
        // ara geçişlerin yüksek artıkları sahte uyarı üretmesin.
        // Plato: LM sönüm tabanının ezdiği kötü koşullu yönler (bkz. gaussNewtonPolish). Yalnız küçük, iyileştiren adımlar.
        // Yalnız donuk süpürme modeli (dosyaya yazılan model; serbest süpürmeyle cilalama oturum ↔ yeniden yükleme kayması
        // verdi: tohum 11 adım 26, 3.3e-4). best (uyarı kararı) değişmez — bkz. solveAndCommitOrReject'teki not.
        // İstisna (2026-12-21): sonucu ZATEN serbest süpürme verdiyse donuk cilalama hiçbir şeyi iyileştiremez (yarıçap ölçülü,
        // merkezi sabit, iki ucu çizgide yay: R değişince süpürme değişmek zorunda). R14.7 yerine 14.700052 kalıyor, R14.5
        // (en küçük mümkün 14.459) tutarlılık sınırını aşıp yanlış reddediliyordu.
        // Orada adım payı da 10 kat geniş: köşe çift köke yaklaşınca LM yerinde sayıyor, kalan düzeltme (0.2) 1e-3 × açıklığı
        // (0.15) aşıp geçerli hedefler reddediliyor, adımlı yaklaşma 48 denemeye çıkıyordu (şimdi ~22).
        // Geniş adım köşeyi teğetin öbür yanına (kaydedilen rootSide'ın tersine) geçirdiyse geri alınır, dar payla cilalanır.
        if (best > kPolishRatio * (span > 0.0 ? span : 1.0)) {
            if (!usedFreeSweeps) gaussNewtonPolish(box, seed, false, span);
            else {
                const std::vector<double> prePolish = snapshotSubgraph(comp);
                const std::vector<LineArcJointCandidate> joints = lineArcJointCandidates(box, comp, compGroups);
                const int offBefore = lineArcJointsOffSide(box, joints, span, /*moveJoints=*/false);
                gaussNewtonPolish(box, seed, true, span, 12, 1e-2);
                if (lineArcJointsOffSide(box, joints, span, /*moveJoints=*/false) > offBefore) {
                    restoreSubgraph(comp, prePolish);
                    gaussNewtonPolish(box, seed, true, span);
                }
            }
        }
        warnIfInconsistent(box, best, span);
        if (nearTangentGap > 0.0) box->reportConstraintConflict(nearTangentGapMsg());
        worst = std::max(worst, best);
    }
    updateFullyConstrainedFlags(box);
    box->gpuDataDirty = true;
    return worst;
}

#ifdef SS_DRAGSTATS
// Aşama B ölçümü (yalnız test ikilisi; Makefile tanımlar): kapıdan geçen her strict çağrının süresi ve sonucu.
namespace {
struct StrictRec {
    std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    bool armed = false;
    ~StrictRec() {
        if (!armed) return;
        DragSolver::Stats& st = DragSolver::stats();
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        st.strictCalls++; st.strictMsSum += ms; st.strictMsMax = std::max(st.strictMsMax, ms);
    }
};
}
#define SS_STRICT(stmt) do { stmt; } while (0)
#else
#define SS_STRICT(stmt) do { } while (0)
#endif

// ÇİZGİ GÖVDE SÜRÜKLEMESİNDE BİRİKEREK KAYMA (2026-11-16/17, 50. teknik resmin ek denetimi). updateFromGrip(BODY_LINE)
// x1'i parmak + SÜRÜKLEME BAŞINDAKİ ofsete MUTLAK koyar, x2'yi ŞİMDİKİ pozdan aynı farkla taşır. Çözücü önceki karede
// çizgiyi ötelemeden farklı bir poza oturttuysa (bir ucu kısıtlı: uzadı / döndü) x2 her kare yeniden taşınır ve öteki uç
// BİRİKEREK kaçar. Ölçüldü (10 kare yana +8 ve geri, test_origin_pinned_shapes_body_drag_no_creep): dikdörtgenin üst
// kenarı (sol ucu, orijine çivili köşeden çıkan düşey kenara bağlı) 44 birim kaydı, geri gelince 80 fark; başı orijinde /
// ucu X ekseninde çizgi aynı (44 / 80). Yay / elipste yok (çapa = merkez, öteki kanallar merkeze göre).
// Düzeltme — HEDEF POZ MUTLAK: ilk karede (çağıranın ötelemesi tutulan noktayı tam parmağa koyar) çizginin boyu L₀ ve
// tutulan nokta (s, h) ölçülür; sonraki karelerde hedef, tutulan noktası PARMAKTA, boyu L₀, doğrultusu SON KABUL EDİLEN
// pozunki (ShapeBox::dragLastAccepted) olan çizgidir. Doğrultusu değişmeyen çizgide bu "başlangıç pozu + parmağın toplam
// yolu"dur: önceki karenin sonucuna bağlı değil, birikmez, geri gelince başlangıca döner.
// Denenip BIRAKILANLAR (ölçüldü): (1) son kabul edilen pozu parmağın o kareden beri yolu kadar ötelemek — yapısal
// birikme gidiyor ama 2. fazın "yerinde kal" ağırlıklarından gelen küçük yanlılık (yolun ~1e-6'sı × şekil) kare kare
// toplanıyor: geri dönüşte 8e-5 … 1.6e-4; (2) tutulan noktayı parmağa getirip ŞİMDİKİ boyu kullanmak — bir ucu kısıtlı
// çizgi uzadıkça tutulan nokta kayıyor, geride kalıyor (geri dönüşte 1.6 fark).
static void retranslateBodyDrag(ShapeBox* box, Shape* moved, ShapeType part, double fx, double fy) {
    auto* l = dynamic_cast<Line*>(moved);
    if (!l || part != BODY_LINE) return;
    if (!box->bodyDragPrevValid || box->bodyDragPrevShape != moved || box->bodyDragPrevPart != (int)part) {
        // İlk kare. Tutulan nokta dokunuş anında ölçüldüyse (ShapeBox::beginBodyDragGrab) o; değilse burada (parmak =
        // tutulan nokta; çağıran eksene izdüşürdüyse parmak çizginin yanında kalır — bkz. beginBodyDragGrab).
        if (!(box->bodyDragGrabPreset && box->bodyDragGrabPresetShape == moved)) {
            const double dx = l->x2 - l->x1, dy = l->y2 - l->y1, L2 = dx * dx + dy * dy;
            if (L2 < 1e-18) return;
            const double L = std::sqrt(L2);
            box->bodyDragLen0 = L;
            box->bodyDragGrabS = ((fx - l->x1) * dx + (fy - l->y1) * dy) / L2;
            box->bodyDragGrabH = ((fx - l->x1) * (-dy) + (fy - l->y1) * dx) / L;
        }
        box->bodyDragGrabPreset = false;
        box->bodyDragPrevValid = true; box->bodyDragPrevShape = moved; box->bodyDragPrevPart = (int)part;
        return;
    }
    const auto& rec = box->dragLastAccepted;
    if (rec.shape != moved || rec.part != (int)part || rec.channels.size() != 4) return;   // henüz kabul edilen kare yok
    const double dx = rec.channels[2] - rec.channels[0], dy = rec.channels[3] - rec.channels[1], L = std::hypot(dx, dy);
    if (L < 1e-9) return;
    const double ux = dx / L, uy = dy / L, nx = -uy, ny = ux, L0 = box->bodyDragLen0;
    const double sx = fx - box->bodyDragGrabS * L0 * ux - box->bodyDragGrabH * nx;
    const double sy = fy - box->bodyDragGrabS * L0 * uy - box->bodyDragGrabH * ny;
    l->updateFromGrip(START_POINT, sx, sy, 0.0, 0.0);
    l->updateFromGrip(END_POINT,   sx + L0 * ux, sy + L0 * uy, 0.0, 0.0);
}

// ORİJİNE ÇİVİLİ ÇİZGİNİN GÖVDEDEN SÜRÜKLENMESİ (50. teknik resim, 2026-11-16, KULLANICI KARARI "dönerek izlesin").
// Ötelemeyle (retranslateBodyDrag dahil) çivili uç her karede orijine geri çekilir; doğrultu ancak çözücünün uzlaşmasıyla
// değişir, tutulan nokta parmağın gerisinde kalır. Bunun yerine çizgi, çivili ucu orijinde,
// öteki ucu PARMAĞIN YÖNÜNE bakacak şekilde, SÜRÜKLEME BAŞINDAKİ boyla döndürülür; 1. faz bu pozda donuk çözülür (serbest
// / boyu ölçülü çizgide tam izler), oturmazsa 2. faz buna en yakın geçerli konuma (kulis: ±30° sınırı). Boy sürükleme
// başından alınır (şimdiki boy alınsaydı, sınırda kısalan serbest boy kare kare birikirdi). Yalnız TEK ucu orijine
// çivili, öteki ucu pinsiz ve DOĞRULTUSU kısıtsız (Yatay / Düşey / Paralel / Açı / Teğet yok) çizgide: doğrultusu
// kısıtlı çizgi dönemez — döndürülmüş hedef ona en yakın konumda KISALTIYORDU (ölçüldü: köşesi orijinde dikdörtgenin alt
// kenarı çapraz çekişte 4.85 daraldı, geri gelince 8.07 fark kaldı); ona retranslateBodyDrag'ın ötelemesi kalır.
static void rotateOriginPinnedBodyDrag(ShapeBox* box, Shape* moved, ShapeType part, double fx, double fy) {
    auto* l = dynamic_cast<Line*>(moved);
    if (!l || part != BODY_LINE) return;
    int originGrips = 0, otherPinned = 0; ShapeType pinned = NONE;
    for (const auto& g : box->coincidentGroups) {
        if (g.pin == CMC_GRIP) continue;
        for (const auto& m : g.members) {
            if (m.first != moved) continue;
            if (g.pin == CMC_ORIGIN) { ++originGrips; pinned = m.second; } else ++otherPinned;
        }
    }
    if (originGrips != 1 || otherPinned != 0 || (pinned != START_POINT && pinned != END_POINT)) return;
    for (const auto& gc : box->geometricConstraints) {
        if (gc.shape != moved && gc.shapeB != moved) continue;
        if (gc.type == GC_HORIZONTAL || gc.type == GC_VERTICAL || gc.type == GC_PARALLEL || gc.type == GC_ANGLE || gc.type == GC_TANGENT)
            return;
    }
    const double len = box->bodyDragLen0, fr = std::hypot(fx, fy);
    if (len < 1e-9 || fr < 1e-6) return;
    const double ex = len * fx / fr, ey = len * fy / fr;
    const ShapeType free = (pinned == START_POINT) ? END_POINT : START_POINT;
    l->updateFromGrip(pinned, 0.0, 0.0, 0.0, 0.0);
    l->updateFromGrip(free, ex, ey, 0.0, 0.0);
}

bool ConstraintSolver::enforceConstraintsStrict(ShapeBox* box, Shape* movedShape, ShapeType draggedPart) {
    if (!box) return true;
#ifdef SS_DRAGSTATS
    StrictRec strictRec;
#endif
    box->pendingConstraintWarning.clear();
    if (box->coincidentGroups.empty() && box->geometricConstraints.empty()) return true;
    // TAM KISITLI şekil SÜRÜKLENEMEZ — sıfır serbestlik demek, hiç kıpırdamaması gerekir.
    // Eskiden çözücü onu "geri getiriyordu" ama TAM getiremiyordu: kullanıcı cihazda
    // ölçtü (2026-09-01) — merkezi orijine çakışık, üst/alt kenarları Yatay, üst kenarın
    // uçları Y eksenine göre simetrik ve aralarında 26.8 dikey ölçüsü olan (yani tam
    // kısıtlı) bir altıgeni sürüklemeye çalışınca *"hafif bir kıpırtı"* oluyor ve köşe
    // koordinatı **0.02 birim** kayıyordu. Sebep: her kare önce geometriyi bozup sonra
    // en-küçük-kareler ile geri çekiyordu; dönüş TAM değil, eşik kadar yaklaşıktı ve
    // kare kare BİRİKİYORDU.
    //
    // Artık kare HİÇ ÇÖZÜLMEDEN reddediliyor. Çağıran taraf
    // (`ModeDispatcher::processPendingUpdates` → `restoreDrag()`) sürüklenen şeklin
    // KENDİ değişimini zaten geri alıyor ve başka hiçbir şeye dokunulmadığı için sapma
    // TAM SIFIR olur. `snapDraggedGripToPointOnShape` / `rigidShiftPointOnShapeFollowers`
    // geometriyi MUTASYONA uğrattığı için kapı onlardan da ÖNCE olmak zorunda.
    //
    // UYARI BIRAKILMAZ: bu bir çelişki değil, "yapacak bir şey yok" durumudur — mesaj
    // bırakılsaydı tam kısıtlı bir şekle her dokunuşta sahte bir hata bildirimi çıkardı.
    //
    // `isFullyConstrained` yalnızca kısıtlama/şekil kümesi değişince (pushState/undo/redo)
    // güncelleniyor; sürükleme boyunca o küme değişmediği için bayrak GÜNCELDİR.
    const bool bodyFinger = box->bodyDragFingerValid;
    const double bodyFx = box->bodyDragFingerX, bodyFy = box->bodyDragFingerY;
    box->bodyDragFingerValid = false;
    if (movedShape && movedShape->isFullyConstrained) { SS_STRICT(DragSolver::stats().strictGate++); return false; }
    SS_STRICT(strictRec.armed = true);
    // Kare başı anlık görüntüsü (parmak ve ön-çözüm yamalarından ÖNCE): DragSolver'ın 2. fazına geçerli başlangıç
    // noktası olarak verilir; ret yolunda alt-graf buna geri yüklenir — yamalar geometriyi değiştirmiş olabilir ve
    // çağıran (restoreDrag) yalnız sürüklenen şekli geri alır.
    std::vector<Shape*> frameSub;
    collectSubgraph(box, movedShape, frameSub);
    const std::vector<double> frameSnap = snapshotSubgraph(frameSub);
    // Parmağın HAM konumu (izdüşümden önce): izdüşüm grip'i taşıdıysa 2. faz bunu hedefler (bkz. DragSolver.h, rawFinger;
    // 50. teknik resim, KULLANICI KARARI 2026-11-16 "önce rayda, olmazsa parmak").
    if (bodyFinger) {
        retranslateBodyDrag(box, movedShape, draggedPart, bodyFx, bodyFy);
        CoincidentConstraint::projectBodyDragOntoPinnedAxis(box, movedShape, draggedPart);   // çağırandaki gibi (eksene çivili: rijit)
        rotateOriginPinnedBodyDrag(box, movedShape, draggedPart, bodyFx, bodyFy);
    }
    double rawFinger[2] = {0.0, 0.0};
    const bool rawOk = dynamic_cast<Line*>(movedShape) && (draggedPart == START_POINT || draggedPart == END_POINT) &&
                       box->getGripPosition(movedShape, draggedPart, rawFinger[0], rawFinger[1]);
    snapDraggedGripToPointOnShape(box, movedShape, draggedPart);
    bool rawUsed = false;
    if (rawOk) {
        double sx, sy;
        if (box->getGripPosition(movedShape, draggedPart, sx, sy) && (sx != rawFinger[0] || sy != rawFinger[1])) rawUsed = true;
    }
    snapDraggedGripToSelfSymmetricAxis(box, movedShape, draggedPart);
    rigidShiftPointOnShapeFollowers(box, movedShape, draggedPart);
    // İki katmanlı sürükleme karesi (bkz. DragSolver.h). Accepted: sistem commit edildi. Rejected: alt-graf kare
    // başına geri yüklenir, SESSİZ ret (çağıran sürüklenen şekli geri alır). Conflict: aynı geri yükleme + uyarı
    // (kare başı bile sert kısıtları sağlamıyor — gerçek çelişki).
    const double bodyF[2] = {bodyFx, bodyFy};
    const bool bodyGrab = bodyFinger && draggedPart == BODY_LINE && box->bodyDragPrevValid && box->bodyDragPrevShape == movedShape;
    const DragSolver::Result r = DragSolver::solveFrame(box, movedShape, draggedPart, &frameSub, &frameSnap,
                                                               rawUsed ? rawFinger : nullptr, bodyGrab ? bodyF : nullptr);
    if (r == DragSolver::Result::Accepted) return true;
    restoreSubgraph(frameSub, frameSnap);
    SS_STRICT(DragSolver::stats().strictRestored++; if (r == DragSolver::Result::Conflict) DragSolver::stats().strictConflictWarn++);
    if (r == DragSolver::Result::Conflict)
        box->reportConstraintConflict(TR("Kısıtlamalar birbiriyle çelişiyor. Kısıtlamalardan birini kaldırın.",
                                       "The constraints conflict with each other. Remove one of the constraints."));
    return false;
}

// K1 — UZAK HEDEFE BAĞLAMA, ADIMLI YAKLAŞMA (2026-11-28, kullanıcı kararı). Eksik kısıtlı bir şeklin ucunu uzak bir
// hedefe (Çakışık / Nokta Şekil Üzerinde) bağlamak LM'i bozuk bir başlangıçtan başlatıyordu: yuvarlama düzeyindeki sıra
// farkı 10–150 birimlik farklı sonuca büyüyor, sonuç en az hareketten çok uzak (metamorfik tohum 5: serbest 47×42
// dikdörtgenin köşesi 81 birim öteki çizgiye → A'da 93×40, aynada hedef çizgi dönüp dikdörtgene gidiyor; tohum 26: A kabul,
// ayna ret). Kısıt EKLENMEDEN ÖNCE uç, parmağın yapacağı gibi küçük sürükleme kareleriyle hedefe götürülür: sonuç,
// kullanıcının ucu elle oraya sürüklemesiyle aynıdır ve yöne/sıraya bağlı değildir. Yalnız BAŞLANGIÇ TAHMİNİDİR — neyin mümkün olduğunu
// değiştirmez; çağıran ret yolunda alt-grafı geri yükler ve yaklaşmalı denemeler düşerse eski yolu da dener. Kısa sıçramaya
// (≤ kApproachStepRatio × açıklık) dokunmaz.
// SERBEST alt-graf (konum sabitleyicisi yok, donuk tarafı içermiyor) sürüklenmez, RİJİT ötelenir: köşeyi sürüklemek
// dikdörtgeni boylar (ölçüldü, tohum 5: yükseklik 42.4 → −38.8, ters döndü). addCoincidentToAxis'in rijit ön ötelemesiyle
// AYNI kural (kullanıcı bildirimi 2026-08-28: eksene bağlanan çizgi 150'den 338'e uzuyordu).
void ConstraintSolver::approachByDrag(ShapeBox* box, Shape* s, ShapeType part, Shape* frozen,
                                      const std::function<bool(double&, double&)>& goal) {
    if (!box || !s || s->isFullyConstrained) return;
    double gx, gy, qx, qy;
    if (!box->getGripPosition(s, part, gx, gy) || !goal(qx, qy)) return;
    std::vector<Shape*> sub;
    collectSubgraph(box, s, sub);
    const double span = std::max(shapesSpan(sub), 1e-9);
    const double step = kApproachStepRatio * span;
    if (std::hypot(qx - gx, qy - gy) <= step) return;
    if (std::find(sub.begin(), sub.end(), frozen) == sub.end() && !subgraphHasPositionAnchor(box, sub)) {
        ShapeRepository::translateSubgraphBy(box, s, qx - gx, qy - gy);
        return;
    }
    const std::vector<double> snap = snapshotSubgraph(sub);
    // InputHandler ACTION_DOWN ile aynı tohumlama (rijit kaydırma hazırlığı kareler arası farkı bilmeli).
    box->dragTrackValid = false;
    box->bodyDragPrevValid = false;
    box->bodyDragGrabPreset = false;
    box->bodyDragFingerValid = false;
    box->dragTrackShape = s; box->dragTrackPart = part;
    box->dragTrackX = gx;    box->dragTrackY = gy;    box->dragTrackValid = true;
    const CoincidentMasterCategory pinCat = CoincidentConstraint::gripPinCategory(box, s, part);
    double remaining = std::hypot(qx - gx, qy - gy);
    // Hedefin ÜSTÜNE değil yarım adım yakınına sürüklenir; son kapanışı çözücü yapar. Ucu donuk tarafın ucunun tam üstüne
    // sürüklemek tekil olabilir (arada sıfır boya çöken eleman): metamorfik tohum 22'de son karede donuk uç eksen boyunca
    // aynada 35 birim, asılda 0.017 kaçtı (sürükleme çözücüsü yöne bağlı dal seçiyor). Ölçüm (64 tohum × 40 adım, ayrık =
    // bir yön kabul / öbürü ret ya da farklı grup sayısı): eski 1 ayrık, tam yaklaşma 5, "yarım adım + kaçışta geri al" 5,
    // yarım adım 2 (ikisi de K1 dışı: üst üste uçlarda seçim, girdi nicemlemesi). Bedeli: LM'in kapattığı yarım adım serbest
    // geometride aynaya karşı ~1e-2 fark bırakabiliyor (tohum 26: 1.6e-2).
    const double stopAt = 0.5 * step;
    for (int frame = 0; frame < kApproachMaxFrames && remaining > stopAt; ++frame) {
        const double f = std::min(step, remaining - stopAt) / remaining;
        double px = gx + f * (qx - gx), py = gy + f * (qy - gy);
        if (pinCat == CMC_AXIS_X) py = 0.0; else if (pinCat == CMC_AXIS_Y) px = 0.0;
        else if (pinCat == CMC_ORIGIN) break;
        s->updateFromGrip(part, px, py, 0.0, 0.0);
        if (!enforceConstraintsStrict(box, s, part)) {   // ModeDispatcher::restoreDrag gibi: kare geri alınır, yaklaşma biter
            s->updateFromGrip(part, gx, gy, 0.0, 0.0);
            break;
        }
        if (!box->getGripPosition(s, part, gx, gy) || !goal(qx, qy)) break;
        const double d = std::hypot(qx - gx, qy - gy);
        const bool progressed = d < 0.9 * remaining;   // hedef de kayabilir (donuk taraf aynı alt-grafta): yaklaşmıyorsa dur
        remaining = d;
        if (!progressed) break;
    }
    box->dragTrackValid = false;
    box->bodyDragPrevValid = false;
    box->pendingConstraintWarning.clear();
    // Uç hedefin bir adım yakınına ULAŞAMADIYSA (parmağa en yakın geçerli konumda kaldı, kare reddedildi ya da ilerlemedi)
    // bu dalın ulaşılabilir sınırındayız; oradan başlayan çözüm kaotik. Yaklaşma geri alınır: çağıran eski (sıçramalı)
    // yoldan çözer. (Durma ölçütü "kare kalan uzaklığı %10 küçültmedi"; eskiden "kare 1e-3 × adımdan az ilerledi" idi ve
    // hedefe yaklaşırken döngüyü erken kesiyordu — tohum 51: uç 1e-3'te kaldı, bir yönde ret, aynada kabul.)
    const bool reached = remaining <= step;
    if (!reached) restoreSubgraph(sub, snap);
}

// Satır azaltmalı Gauss eleme ile rank: J YIKILIR (kopya çağıran tarafta alınmalı).
// Tolerans matristeki en büyük mutlak değere göre GÖRECELİ — residual denklemleri
// (Parallel/H/V gibi) normalize edilse de dünya ölçeğine göre değişebiliyor, sabit
// mutlak eşik büyük/küçük sahnelerde yanlış rank verir.
static int matrixRank(std::vector<std::vector<double>> J) {   // KOPYA alır (yıkıyor)
    size_t m = J.size();
    if (m == 0) return 0;
    size_t n = J[0].size();
    double maxAbs = 0.0;
    for (auto& row : J) for (double v : row) maxAbs = std::max(maxAbs, std::fabs(v));
    double tol = std::max(1e-9, maxAbs * 1e-7);

    size_t rank = 0;
    for (size_t col = 0; col < n && rank < m; ++col) {
        size_t piv = rank;
        double best = std::fabs(J[rank][col]);
        for (size_t r = rank + 1; r < m; ++r) {
            double v = std::fabs(J[r][col]);
            if (v > best) { best = v; piv = r; }
        }
        if (best < tol) continue;
        if (piv != rank) std::swap(J[rank], J[piv]);
        for (size_t r = rank + 1; r < m; ++r) {
            double f = J[r][col] / J[rank][col];
            if (f == 0.0) continue;
            for (size_t c = col; c < n; ++c) J[r][c] -= f * J[rank][c];
        }
        rank++;
    }
    return (int)rank;
}

// Tek taraflı Jacobi SVD (Hestenes): A'nın (m×n) sütunları birbirine dik olana dek döndürülür; sonuçta
// A·V = U·Σ, sigma[k] = k. sütunun normu, V (n×n, satır j = değişken j) birim dik. Yalnız dik döndürme
// kullanır: küçük tekil değerler ve yönler pivot seçimine bağlı sıçramadan bulunur. Maliyet süpürme başına
// O(n²m) — burada yalnız İNCE matrise (n = sıfır uzayı boyutu, birkaç sütun) uygulanıyor.
struct SvdResult { std::vector<double> sigma; std::vector<std::vector<double>> V; };
static SvdResult jacobiSvd(std::vector<std::vector<double>> A /* sütun başına: A[c] = c. sütun */) {
    const size_t n = A.size();
    const size_t m = n ? A[0].size() : 0;
    std::vector<std::vector<double>> Vt(n, std::vector<double>(n, 0.0));   // Vt[c] = V'nin c. sütunu
    for (size_t c = 0; c < n; ++c) Vt[c][c] = 1.0;
    std::vector<double> nrm(n);
    for (size_t c = 0; c < n; ++c) { double s = 0; for (double v : A[c]) s += v * v; nrm[c] = s; }
    double nmax = 0; for (double v : nrm) nmax = std::max(nmax, v);
    const double negligible = 1e-36 * nmax;   // σ ≤ 1e-18·σmax: sıfır sütun, döndürmeye katılmaz (yoksa yakınsama çok yavaşlıyor)
    for (int sweep = 0; sweep < 60; ++sweep) {
        bool rotated = false;
        for (size_t p = 0; p + 1 < n; ++p) {
            for (size_t q = p + 1; q < n; ++q) {
                const double a = nrm[p], b = nrm[q];
                if (a <= negligible || b <= negligible) continue;
                double g = 0; const double* Ap = A[p].data(); const double* Aq = A[q].data();
                for (size_t r = 0; r < m; ++r) g += Ap[r] * Aq[r];
                if (std::fabs(g) <= 1e-15 * std::sqrt(a * b)) continue;
                rotated = true;
                const double zeta = (b - a) / (2.0 * g);
                const double t = (zeta >= 0 ? 1.0 : -1.0) / (std::fabs(zeta) + std::sqrt(1.0 + zeta * zeta));
                const double cs = 1.0 / std::sqrt(1.0 + t * t), sn = cs * t;
                double* xp = A[p].data(); double* xq = A[q].data();
                for (size_t r = 0; r < m; ++r) { const double u = xp[r], v = xq[r]; xp[r] = cs * u - sn * v; xq[r] = sn * u + cs * v; }
                double* vp = Vt[p].data(); double* vq = Vt[q].data();
                for (size_t r = 0; r < n; ++r) { const double u = vp[r], v = vq[r]; vp[r] = cs * u - sn * v; vq[r] = sn * u + cs * v; }
                double sa = 0, sb = 0; for (size_t r = 0; r < m; ++r) { sa += xp[r] * xp[r]; sb += xq[r] * xq[r]; }
                nrm[p] = sa; nrm[q] = sb;
            }
        }
        if (!rotated) break;
    }
    SvdResult res;
    res.sigma.resize(n);
    for (size_t c = 0; c < n; ++c) res.sigma[c] = std::sqrt(nrm[c]);
    res.V.assign(n, std::vector<double>(n));
    for (size_t c = 0; c < n; ++c) for (size_t r = 0; r < n; ++r) res.V[r][c] = Vt[c][r];
    return res;
}

// Hangi BİLİNMEYENLER hâlâ OYNAYABİLİYOR? (matrixRank'in şekil-başına karşılığı — o yalnızca "kaç serbestlik
// kaldı" der, hangi ŞEKLE ait olduğunu söylemez.)
//
// NEDEN GEREKLİ (kullanıcı bildirimi, 2026-09-01): tam kısıtlı bir altıgenin merkezi
// orijine çakışıkken, İÇİNE çizilen SERBEST bir çizginin bir ucu da orijine çakışık
// yapılınca altıgenin YEŞİLİ kayboluyordu. Sebep, bayrağın BİLEŞEN başına
// hesaplanmasıydı: orijin pini ikisini AYNI bağlı bileşene sokuyor, bileşende serbestlik
// (çizginin öteki ucu) olduğu için altıgen de "eksik kısıtlı" işaretleniyordu. Üstelik
// bu, sürüklemedeki "tam kısıtlı şekil kıpırdamasın" kapısını da devre dışı bırakıyor,
// yani kullanıcı kıpırtıyı da geri kazanıyordu.
//
// Bir bilinmeyen OYNAYABİLİR ⇔ J'nin sıfır uzayında o bileşeni sıfırdan farklı olan bir vektör vardır, yani
// sıfır uzayına dik izdüşüm P için p_j = ‖P e_j‖² > 0. Hesap iki aşamalı:
//   1. RREF (seyrek J'de ucuz, rank kararı matrixRank ile aynı göreli tolerans): sıfır uzayının ham tabanı B (n×d),
//      serbest f için x_f = 1, pivot c için x_c = −R[pr(c)][f].
//   2. B'nin SVD'si (ince matris, d sütun): B = U Σ Wᵀ → U sıfır uzayının dik birim tabanı, p_j = Σ_k U[j][k]².
// ESKİ KARAR (2026-12-05'e dek) RREF katsayısının MUTLAK eşiği idi (|R[pr][f]| > 1e-7·max|J|) — iki yönde de yanıldı:
// (a) metamorfik tohum 142 adım 20: Ring 6'nın yarıçapı yay ucu + sabit köşeyle BELİRLİ, ama Jacobian'ın merkezi
// fark gürültüsü (bileşen ~1.6e-7, p ≈ 2.5e-14) eşiği aşıp halkayı aynalı oturumda "oynar" gösterdi (yeşil kayboldu);
// (b) tohum 142'nin başka adımlarında gerçekten oynayan kanal (p ≈ 1e-3) "oynamaz" sayıldı (YANLIŞ YEŞİL adayı).
// Tam yoğun SVD de denendi: kararı doğru ama 2392 bilinmeyenli sahnede ~5 dk sürdü (paralel yük altında).
// Ölçüm (paket 8057 kontrol + tohum 142): gürültü p ≤ 1.5e-11 (çoğu ≤ 1e-14), temiz sahnelerde gerçek hareket p ≥ 5.9e-8
// (açı/koordinat ölçek farkı yüzünden küçük olabiliyor). Kötü koşullu fuzz sahnelerinde 1e-10…1e-8 arası gri bölge var
// (σ_min⁺ çok küçük, gürültü büyüyor): eşik bilerek ALTTA — kuşkuda "oynar" (yeşil değil); CNC için yanlış yeşil daha kötü.
static constexpr double kMovableProj = 1e-10;
static std::vector<char> movableUnknowns(std::vector<std::vector<double>> J, size_t n) {
    std::vector<char> movable(n, 0);
    if (n == 0) return movable;
    const size_t m = J.size();
    if (m == 0) { std::fill(movable.begin(), movable.end(), 1); return movable; }

    // Tolerans matristeki en büyük mutlak değere GÖRECELİ — matrixRank ile aynı gerekçe.
    double maxAbs = 0.0;
    for (auto& row : J) for (double v : row) maxAbs = std::max(maxAbs, std::fabs(v));
    const double tol = std::max(1e-9, maxAbs * 1e-7);

    std::vector<int> pivotRowOfCol(n, -1);
    size_t row = 0;
    for (size_t col = 0; col < n && row < m; ++col) {
        size_t best = row;
        double bestAbs = std::fabs(J[row][col]);
        for (size_t r = row + 1; r < m; ++r) { const double a = std::fabs(J[r][col]); if (a > bestAbs) { bestAbs = a; best = r; } }
        if (bestAbs <= tol) continue;          // bu sütun pivot olamaz → SERBEST
        std::swap(J[row], J[best]);
        const double pv = J[row][col];
        for (size_t c = 0; c < n; ++c) J[row][c] /= pv;
        for (size_t r = 0; r < m; ++r) {
            if (r == row) continue;
            const double f = J[r][col];
            if (f == 0.0) continue;            // tolerans altı bağlantı da elenir (eskiden atlanıyordu)
            for (size_t c = 0; c < n; ++c) J[r][c] -= f * J[row][c];
        }
        pivotRowOfCol[col] = (int)row;
        ++row;
    }

    std::vector<size_t> freeCols;
    for (size_t c = 0; c < n; ++c) if (pivotRowOfCol[c] < 0) freeCols.push_back(c);
    const size_t d = freeCols.size();
    if (d == 0) return movable;                // rank tam: hiçbir şey oynayamaz
    std::vector<std::vector<double>> B(d, std::vector<double>(n, 0.0));   // B[k] = k. taban vektörü
    for (size_t k = 0; k < d; ++k) {
        const size_t f = freeCols[k];
        B[k][f] = 1.0;
        for (size_t c = 0; c < n; ++c) if (pivotRowOfCol[c] >= 0) B[k][c] = -J[(size_t)pivotRowOfCol[c]][f];
    }
    // B·W = U·Σ (jacobiSvd B'nin sütunlarını yerinde dikleştirir; birim blok sayesinde B tam sütun ranklı, σ > 0).
    std::vector<std::vector<double>> US = B;
    const SvdResult sv = jacobiSvd(B);
    std::vector<double> p(n, 0.0);
    for (size_t k = 0; k < d; ++k) {
        if (!(sv.sigma[k] > 0.0)) continue;
        for (size_t j = 0; j < n; ++j) {
            double u = 0; for (size_t i = 0; i < d; ++i) u += US[i][j] * sv.V[i][k];
            u /= sv.sigma[k];
            p[j] += u * u;
        }
    }
    for (size_t j = 0; j < n; ++j) movable[j] = p[j] > kMovableProj;
    return movable;
}

ConstraintSolver::FullyConstrainedFlagsDefer::~FullyConstrainedFlagsDefer() {
    if (--depth() > 0 || !dirty()) return;
    dirty() = false;
    updateFullyConstrainedFlags(box_);
}

void ConstraintSolver::updateFullyConstrainedFlags(ShapeBox* box) {
    if (!box) return;
    if (FullyConstrainedFlagsDefer::depth() > 0) { FullyConstrainedFlagsDefer::dirty() = true; return; }
    std::set<Shape*> visited;
    for (Shape* anchor : box->shapes) {
        if (visited.count(anchor)) continue;

        std::vector<Shape*> subgraph;
        collectSubgraph(box, anchor, subgraph);
        for (Shape* s : subgraph) visited.insert(s);

        // TAM teğet çizgi–yay eklemi (teğet kısıtı yok, ör. ötelenmiş sivri köşe bir düzenlemeyle teğete
        // geldi): eklem tek ama doğrusal sayım onu birinci mertebeden belirsiz görür. Sayım süresince
        // geçici GC_TANGENT → teğet eklem satırları (bkz. settleNearTangentJoints). Yalnız |d − r| ≈ 0.
        const size_t flagBase = box->geometricConstraints.size();
        {
            std::vector<std::pair<Shape*, Shape*>> exact;
            double g = 0.0;
            polishNearTangentLineArcJoints(box, subgraph, 0.0, g, &exact, /*moveJoints=*/false, /*exactOnly=*/true);
            for (const auto& pr : exact) {
                GeometricConstraint t{};
                t.type = GC_TANGENT; t.shape = pr.first; t.shapeB = pr.second;
                box->geometricConstraints.push_back(t);
            }
        }
        struct FlagRestore { ShapeBox* b; size_t n; ~FlagRestore() { b->geometricConstraints.resize(n); } } flagRestore{box, flagBase};
        ConstraintSystem sys;
        // Süpürme kanalı AÇIK sayılır (iki ucu da sert konumlanmış yaylarda): donuk süpürme
        // yazılmamış bir kısıttır ve eksik kısıtlı profili yeşil gösteriyordu. 28. teknik resim:
        // sektörde eğik kenar orijinden geçmesi istenmeden 0.09–0.19 kayık duruyor, dört parça
        // yeşildi (kenar iki çember arasında sabit doğrultuda kayabilir; bu kayma iki yayın
        // süpürmesini değiştirir).
        buildUnknownVector(box, anchor, nullptr, false, NONE, sys, /*freeArcSweeps=*/true);
        size_t n = sys.x.size();
        bool fully;
        if (n == 0) {
            fully = true; // serbest kanal yok (kanal sayısı 0 olan bilinmeyen bir şekil türü)
        } else {
            std::vector<double> F0;
            std::vector<char> softRows;
            evalResiduals(box, sys, sys.x, F0, nullptr, &softRows);
            size_t m = F0.size();
            // DOF sayımı yalnızca GERÇEK kısıtlamalara bakar: yumuşak satırlar (bir
            // tercih, bir denklem değil) J'ye alınırsa rank şişer ve henüz serbestliği
            // olan bir çizim yanlışlıkla "tam kısıtlı" (yeşil) görünür.
            std::vector<size_t> hardRows;
            for (size_t i = 0; i < m; ++i) if (!softRows[i]) hardRows.push_back(i);
            // Sert satırların Jacobian'ı sys.x noktasında (merkezi fark).
            auto jacobianAt = [&]() {
                std::vector<std::vector<double>> Jx(hardRows.size(), std::vector<double>(n, 0.0));
                for (size_t j = 0; j < n; ++j) {
                    double orig = sys.x[j];
                    sys.x[j] = orig + kJacobianEps;
                    std::vector<double> Fp; evalResiduals(box, sys, sys.x, Fp);
                    sys.x[j] = orig - kJacobianEps;
                    std::vector<double> Fm; evalResiduals(box, sys, sys.x, Fm);
                    sys.x[j] = orig;
                    for (size_t r = 0; r < hardRows.size(); ++r) {
                        size_t i = hardRows[r];
                        Jx[r][j] = (Fp[i] - Fm[i]) / (2.0 * kJacobianEps);
                    }
                }
                return Jx;
            };
            std::vector<std::vector<double>> J = jacobianAt();
            fully = matrixRank(J) >= (int)n;   // J kopyalanır, aşağıda tekrar kullanılıyor
            if (!fully) {
                // Bileşende serbestlik VAR — ama hepsi aynı şekle ait olabilir.
                // Şekil başına ayır: bir şekil, KENDİ kanallarının hiçbiri
                // oynayamıyorsa tam kısıtlıdır (bkz. movableUnknowns).
                std::vector<Shape*> ownerOf(n, nullptr);
                for (const auto& kv : sys.indexOf)
                    if (kv.second < n) ownerOf[kv.second] = kv.first.first;
                auto perShapeOf = [&](const std::vector<char>& movable) {
                    std::map<Shape*, bool> perShape;
                    for (Shape* s : subgraph) perShape[s] = true;   // kanalı olmayan şekil: tam kısıtlı
                    for (size_t j = 0; j < n; ++j)
                        if (movable[j] && ownerOf[j]) perShape[ownerOf[j]] = false;
                    return perShape;
                };
                std::vector<char> movable = movableUnknowns(std::move(J), n);
                std::map<Shape*, bool> perShape = perShapeOf(movable);
                bool anyGreen = false;
                for (const auto& kv : perShape) anyGreen = anyGreen || kv.second;
                // GENEL KONUM YOKLAMASI (50. teknik resim, 2026-11-16, KULLANICI KARARI "yeşil hesabı ölü noktada
                // yanılmasın"). Doğrusal sayım ölü noktada (kulis φ tam 30°: ∂g/∂θ = 0) sıfır uzayın YÖNÜNÜ yanlış görür:
                // tek boş yön krankın dönmesi, kulisin kanalları "oynayamaz" → kulis yeşil, sürükleme kapısı onu kilitliyordu.
                // Rank aynı kalır (7 / 8), yani "en büyük rank" ölçütü yetmez. Bileşende serbestlik var ve bir şekil
                // yeşil çıktıysa: bilinmeyenler kanal başına deterministik kaydırılır (DragSolver::kRankProbeRatio,
                // ε·sin(1.7j + 0.6)), kısıt YÜZEYİNE geri izdüşürülür (en küçük normlu Gauss-Newton) ve orada da
                // sayılır; bir kanal iki noktadan birinde oynayabiliyorsa oynayabilir (BİRLEŞİM — yoklama yeşili
                // yalnız KALDIRABİLİR). Yüzeyde ölçüldüğü için Aşama B adım 3'teki tuzak (yüzey dışında fazlalıkların
                // bağımsızlaşması) yok; gerçekten tam kısıtlı (yalıtık) çözümde izdüşüm aynı noktaya döner, sonuç aynı.
                // İzdüşüm oturmazsa yoklama yok sayılır (eski davranış).
                if (anyGreen) {
                    const std::vector<double> xc = sys.x;
                    double xm = 1.0; for (double v : xc) xm = std::max(xm, std::fabs(v));
                    const double eps = DragSolver::kRankProbeRatio * xm;
                    for (size_t j = 0; j < n; ++j) sys.x[j] = xc[j] + eps * std::sin(1.7 * (double)j + 0.6);
                    const double tolF = 1e-12 * xm;
                    bool onSurface = false;
                    double fPrev = HUGE_VAL;
                    for (int it = 0; it < 20; ++it) {
                        std::vector<double> F; evalResiduals(box, sys, sys.x, F);
                        const size_t mh = hardRows.size();
                        std::vector<double> Fh(mh);
                        double fmax = 0;
                        for (size_t r = 0; r < mh; ++r) { Fh[r] = F[hardRows[r]]; fmax = std::max(fmax, std::fabs(Fh[r])); }
                        if (!std::isfinite(fmax)) break;
                        if (fmax <= tolF) { onSurface = true; break; }
                        // DURAKSAMA → bırak (2026-11-26, E yavaşlık; rastgele senaryo tohum 31). Tutarlı sistemde Gauss-Newton
                        // izdüşümü her yinelemede artığı en az yarılar; yarılamıyorsa bu noktadan yüzeye inilemiyor (sahne henüz
                        // çözülmemiş: ölçü yaklaşmasının / recalculateAll'un ARA hâli). Ölçüldü: 516 bilinmeyen / 794 satırda
                        // fmax 1.7e-2 / 4.3e-3 20 yineleme boyunca sabit, yineleme ~0.25 sn → çağrı başına ~5 sn boşa, sonuç
                        // ("oturmadı") zaten yok sayılıyordu. Sonuç aynı: onSurface = false.
                        if (fmax > 0.5 * fPrev) break;
                        fPrev = fmax;
                        // (J Jᵀ + λI) y = F, Δx = −Jᵀ y (en küçük normlu adım; fazlalık satırlar λ ile)
                        const auto Jx = jacobianAt();
                        std::vector<std::vector<double>> A(mh, std::vector<double>(mh + 1, 0.0));
                        double dmax = 0;
                        for (size_t a = 0; a < mh; ++a)
                            for (size_t b = a; b < mh; ++b) {
                                double v = 0; for (size_t j = 0; j < n; ++j) v += Jx[a][j] * Jx[b][j];
                                A[a][b] = A[b][a] = v;
                                if (a == b) dmax = std::max(dmax, v);
                            }
                        const double lam = 1e-12 * std::max(1.0, dmax);
                        for (size_t a = 0; a < mh; ++a) { A[a][a] += lam; A[a][mh] = Fh[a]; }
                        bool okSolve = true;
                        for (size_t c = 0; c < mh && okSolve; ++c) {
                            size_t piv = c;
                            for (size_t r = c + 1; r < mh; ++r) if (std::fabs(A[r][c]) > std::fabs(A[piv][c])) piv = r;
                            if (std::fabs(A[piv][c]) < 1e-300) { okSolve = false; break; }
                            std::swap(A[c], A[piv]);
                            for (size_t r = c + 1; r < mh; ++r) {
                                const double f = A[r][c] / A[c][c];
                                if (f != 0.0) for (size_t k = c; k <= mh; ++k) A[r][k] -= f * A[c][k];
                            }
                        }
                        if (!okSolve) break;
                        std::vector<double> y(mh, 0.0);
                        for (size_t c = mh; c-- > 0;) {
                            double v = A[c][mh];
                            for (size_t k = c + 1; k < mh; ++k) v -= A[c][k] * y[k];
                            y[c] = v / A[c][c];
                        }
                        for (size_t j = 0; j < n; ++j) {
                            double dx = 0; for (size_t r = 0; r < mh; ++r) dx += Jx[r][j] * y[r];
                            sys.x[j] -= dx;
                        }
                    }
                    double moved = 0; for (size_t j = 0; j < n; ++j) moved = std::max(moved, std::fabs(sys.x[j] - xc[j]));
                    if (onSurface && moved <= 100.0 * eps) {
                        const std::vector<char> movable2 = movableUnknowns(jacobianAt(), n);
                        for (size_t j = 0; j < n; ++j) movable[j] = movable[j] || movable2[j];
                        perShape = perShapeOf(movable);
                    }
                    sys.x = xc;
                }
                for (Shape* s : subgraph) { s->isFullyConstrained = perShape[s]; s->dragFreesArcSweeps = false; }
                // Süpürmeler donukken de oynayabiliyor mu? (bkz. Shape::dragFreesArcSweeps)
                bool hasSweep = false;
                for (const auto& kv : sys.indexOf) hasSweep = hasSweep || (kv.first.second == 4 && dynamic_cast<Arc*>(kv.first.first));
                if (hasSweep) {
                    std::vector<size_t> keep;
                    for (size_t j = 0; j < n; ++j) keep.push_back(j);
                    for (const auto& kv : sys.indexOf)
                        if (kv.first.second == 4 && dynamic_cast<Arc*>(kv.first.first)) keep[kv.second] = n;
                    keep.erase(std::remove(keep.begin(), keep.end(), n), keep.end());
                    const auto Jf = jacobianAt();
                    std::vector<std::vector<double>> Jk(Jf.size(), std::vector<double>(keep.size()));
                    for (size_t r = 0; r < Jf.size(); ++r) for (size_t k = 0; k < keep.size(); ++k) Jk[r][k] = Jf[r][keep[k]];
                    const std::vector<char> frozen = movableUnknowns(std::move(Jk), keep.size());
                    std::set<Shape*> movesFrozen;
                    for (size_t k = 0; k < keep.size(); ++k) if (frozen[k] && ownerOf[keep[k]]) movesFrozen.insert(ownerOf[keep[k]]);
                    for (Shape* s : subgraph) s->dragFreesArcSweeps = !s->isFullyConstrained && !movesFrozen.count(s);
                }
                continue;
            }
        }
        for (Shape* s : subgraph) { s->isFullyConstrained = fully; s->dragFreesArcSweeps = false; }
    }
}
