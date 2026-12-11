#include "CornerArtifacts.h"
#include "../ShapeBox.h"
#include "../primitives/Point.h"
#include "../primitives/Line.h"
#include "../primitives/Arc.h"
#include <cmath>
#include <algorithm>

Arc* CornerArtifacts::findFilletArc(ShapeBox* box, Shape* la, Shape* lb) {
    for (Shape* sh : box->shapes) {
        auto* arc = dynamic_cast<Arc*>(sh);
        if (!arc) continue;
        if (box->hasGeometricConstraintPair(arc, la, GC_TANGENT) &&
            box->hasGeometricConstraintPair(arc, lb, GC_TANGENT)) return arc;
    }
    return nullptr;
}

std::vector<Arc*> CornerArtifacts::findFilletArcsForLine(ShapeBox* box, Shape* line) {
    std::vector<Arc*> found;
    for (Shape* sh : box->shapes) {
        auto* arc = dynamic_cast<Arc*>(sh);
        if (!arc) continue;
        if (box->hasGeometricConstraintPair(arc, line, GC_TANGENT)) found.push_back(arc);
    }
    return found;
}

std::vector<Line*> CornerArtifacts::findChamferLinesForLine(ShapeBox* box, Shape* line) {
    std::vector<Line*> found;
    for (Shape* sh : box->shapes) {
        auto* cand = dynamic_cast<Line*>(sh);
        if (!cand || !cand->isChamferEdge || cand == line) continue;
        int gS = box->findGroupFor(cand, START_POINT);
        int gE = box->findGroupFor(cand, END_POINT);
        auto groupContains = [&](int idx) {
            if (idx < 0) return false;
            for (auto& m : box->coincidentGroups[idx].members) if (m.first == line) return true;
            return false;
        };
        if (groupContains(gS) || groupContains(gE)) found.push_back(cand);
    }
    return found;
}

Line* CornerArtifacts::findChamferLine(ShapeBox* box, Shape* la, Shape* lb) {
    auto groupContains = [&](int idx, Shape* s) {
        if (idx < 0) return false;
        for (auto& m : box->coincidentGroups[idx].members) if (m.first == s) return true;
        return false;
    };
    for (Shape* sh : box->shapes) {
        auto* cand = dynamic_cast<Line*>(sh);
        if (!cand || !cand->isChamferEdge || cand == la || cand == lb) continue;
        int gS = box->findGroupFor(cand, START_POINT);
        int gE = box->findGroupFor(cand, END_POINT);
        bool aAtS = groupContains(gS, la), bAtE = groupContains(gE, lb);
        bool aAtE = groupContains(gE, la), bAtS = groupContains(gS, lb);
        if ((aAtS && bAtE) || (aAtE && bAtS)) return cand;
    }
    return nullptr;
}

bool CornerArtifacts::chamferDisplay(ShapeBox* box, Shape* shape, double& outA, double& outPhiDeg) {
    auto* ch = dynamic_cast<Line*>(shape);
    if (!box || !ch || !ch->isChamferEdge) return false;

    // Kenarın START ucuna çakışık olan BACAĞI ve o bacağın ÖTEKİ ucunu bul.
    int g = box->findGroupFor(ch, START_POINT);
    if (g < 0) return false;
    Line* leg = nullptr;
    ShapeType legGrip = NONE;
    for (const auto& m : box->coincidentGroups[g].members) {
        if (m.first == ch) continue;
        if (auto* l = dynamic_cast<Line*>(m.first)) { leg = l; legGrip = m.second; break; }
    }
    if (!leg || (legGrip != START_POINT && legGrip != END_POINT)) return false;

    // T1 = paylaşılan köşe noktası, legOther = bacağın uzaktaki ucu.
    const double t1x = ch->x1, t1y = ch->y1;
    const double ox = (legGrip == START_POINT) ? leg->x2 : leg->x1;
    const double oy = (legGrip == START_POINT) ? leg->y2 : leg->y1;

    // φ, küçük dik üçgenin T1 köşesindeki açısı: [T1→T2] ile [T1→köşe] arasında.
    // [T1→köşe] yönü, bacağın uzak ucundan T1'e BAKAN yöndür (yani -u1).
    double ex = ch->x2 - t1x, ey = ch->y2 - t1y;
    double lx = t1x - ox,     ly = t1y - oy;
    double el = std::sqrt(ex*ex + ey*ey), ll = std::sqrt(lx*lx + ly*ly);
    if (el < 1e-6 || ll < 1e-6) return false;
    double c = (ex*lx + ey*ly) / (el * ll);
    if (c > 1.0) c = 1.0; if (c < -1.0) c = -1.0;
    const double phi = std::acos(c);
    // cos(φ) ≈ 0 ⇒ kenar bacağa dik, kesme mesafesi tanımsıza gider: gösterme.
    if (std::cos(phi) < 1e-3) return false;

    outPhiDeg = phi * 180.0 / M_PI;
    outA      = el / (2.0 * std::cos(phi));
    return true;
}

std::vector<Point*> CornerArtifacts::findVirtualCornersForLine(ShapeBox* box, Shape* line) {
    std::vector<Point*> found;
    for (Shape* sh : box->shapes) {
        auto* pt = dynamic_cast<Point*>(sh);
        if (!pt || !pt->isConstruction) continue;
        bool onLine = false; int onOtherLines = 0;
        for (const auto& gc : box->geometricConstraints) {
            if (gc.type != GC_POINT_ON_SHAPE || gc.shape != pt) continue;
            if (!dynamic_cast<Line*>(gc.shapeB) && !dynamic_cast<Arc*>(gc.shapeB)) continue;   // yay köşesi de
            if (gc.shapeB == line) onLine = true; else onOtherLines++;
        }
        if (onLine && onOtherLines > 0) found.push_back(pt);
    }
    return found;
}

// Bkz. başlıktaki açıklama (SANAL KÖŞE).
bool CornerArtifacts::gapCornerMovesWeldedEnd(ShapeBox* box, Shape* la, ShapeType gripA,
                                              Shape* lb, ShapeType gripB, double vx, double vy) {
    if (!box || !la || !lb) return false;
    auto sizeOf = [](Shape* sh) {
        if (auto* l = dynamic_cast<Line*>(sh)) return std::hypot(l->x2 - l->x1, l->y2 - l->y1);
        if (auto* c = dynamic_cast<Arc*>(sh)) return 2.0 * c->getRadius();
        return 0.0;
    };
    const double tol = 1e-4 * (sizeOf(la) + sizeOf(lb));
    Shape* oldFillet = findFilletArc(box, la, lb);
    Shape* oldChamfer = findChamferLine(box, la, lb);
    auto weldedAway = [&](Shape* l, ShapeType t) {
        double gx, gy;
        if (!box->getGripPosition(l, t, gx, gy)) return false;
        if (std::hypot(gx - vx, gy - vy) <= tol) return false;           // uç köşede: değen köşe
        for (const auto& g : box->coincidentGroups) {
            bool mine = false;
            for (const auto& m : g.members) if (m.first == l && m.second == t) { mine = true; break; }
            if (!mine) continue;
            for (const auto& m : g.members) {
                Shape* o = m.first;
                if (o == la || o == lb || o == oldFillet || o == oldChamfer) continue;
                return true;
            }
        }
        return false;
    };
    return weldedAway(la, gripA) || weldedAway(lb, gripB);
}

Point* CornerArtifacts::preserveVirtualCorner(ShapeBox* box, Shape* la, ShapeType gripA,
                                              Shape* lb, ShapeType gripB, double vx, double vy) {
    if (!box || !la || !lb) return nullptr;
    if (!(dynamic_cast<Line*>(la) || dynamic_cast<Arc*>(la)) || !(dynamic_cast<Line*>(lb) || dynamic_cast<Arc*>(lb)))
        return nullptr;
    // Köşe ucu GERÇEKTEN köşede mi? Çizgiler birbirine değmiyorsa (yuvarlatma bir
    // boşluğu köprülüyorsa) o uca bağlı şeyleri sanal köşeye taşımak anlamlarını
    // değiştirirdi — öyle bir uç eski davranışla serbest bırakılır. Tolerans çizgi
    // boylarına ORANLI (mutlak eşik bu projede tekrarlayan hata sınıfı, bkz. DERS 17).
    auto sizeOf = [](Shape* sh) {
        if (auto* l = dynamic_cast<Line*>(sh)) return std::hypot(l->x2 - l->x1, l->y2 - l->y1);
        if (auto* c = dynamic_cast<Arc*>(sh)) return 2.0 * c->getRadius();
        return 0.0;
    };
    const double tol = 1e-4 * (sizeOf(la) + sizeOf(lb));
    auto gripAtCorner = [&](Shape* l, ShapeType t) {
        double gx, gy;
        if (!box->getGripPosition(l, t, gx, gy)) return false;
        return std::hypot(gx - vx, gy - vy) <= tol;
    };
    const bool aAtCorner = gripAtCorner(la, gripA), bAtCorner = gripAtCorner(lb, gripB);
    if (!aAtCorner && !bAtCorner) return nullptr;
    auto isCorner = [&](Shape* s, ShapeType t) {
        return (aAtCorner && s == la && t == gripA) || (bAtCorner && s == lb && t == gripB);
    };

    // ── 1. Bu köşede zaten bir sanal köşe var mı? (iki çizginin İKİSİNE de PointOnShape
    //       ile bağlı bir yardımcı nokta — yeniden yuvarlatma/pah ikincisini açmasın.)
    Point* P = nullptr;
    for (Shape* sh : box->shapes) {
        auto* pt = dynamic_cast<Point*>(sh);
        if (!pt || !pt->isConstruction) continue;
        if (std::hypot(pt->x - vx, pt->y - vy) > tol) continue;
        bool onA = false, onB = false;
        for (const auto& gc : box->geometricConstraints) {
            if (gc.type != GC_POINT_ON_SHAPE || gc.shape != pt) continue;
            if (gc.shapeB == la) onA = true;
            if (gc.shapeB == lb) onB = true;
        }
        if (onA && onB) { P = pt; break; }
    }
    // Korunacak bir şey YOKSA (köşe yalnızca iki çizginin birbirine çakışıklığıysa, ölçü
    // de konum kısıtı da yoksa) nokta açılmaz — ölçüsüz bir köşeyi yuvarlatmak eskisi
    // gibi sahneye fazladan şekil eklemez.
    if (!P) {
        bool needed = false;
        for (const auto& g : box->coincidentGroups) {
            bool has = false; int others = 0;
            for (const auto& m : g.members) {
                if (isCorner(m.first, m.second)) has = true; else others++;
            }
            if (has && (others > 0 || g.pin != CMC_GRIP)) needed = true;
        }
        for (const auto& gc : box->geometricConstraints) {
            if (gc.type == GC_LENGTH && ((gc.shape == la && aAtCorner) || (gc.shape == lb && bAtCorner)))
                needed = true;
            if (gc.type == GC_EQUAL_LENGTH &&
                (((gc.shape == la || gc.shapeB == la) && aAtCorner && dynamic_cast<Line*>(la)) ||
                 ((gc.shape == lb || gc.shapeB == lb) && bAtCorner && dynamic_cast<Line*>(lb))))
                needed = true;
            switch (gc.type) {
                case GC_DISTANCE_H: case GC_DISTANCE_V: case GC_DISTANCE_DIRECT:
                case GC_FIXED_POINT: case GC_POINT_ON_SHAPE: case GC_SYMMETRIC:
                    if ((gc.shape && isCorner(gc.shape, gc.gripA)) ||
                        (gc.shapeB && gc.gripB != NONE && isCorner(gc.shapeB, gc.gripB)))
                        needed = true;
                    break;
                default: break;
            }
        }
        if (!needed) return nullptr;
    }
    const bool fresh = (P == nullptr);
    if (fresh) {
        auto* lc = dynamic_cast<Line*>(la);
        P = lc ? box->create_point(vx, vy, lc->r, lc->g, lc->b, 1.5)
               : box->create_point(vx, vy, 0.7, 0.7, 0.7, 1.5);
        if (!P) return nullptr;
        P->isConstruction = true;
    }

    // ── 2. Çakışıklık grupları: köşe ucu → P. Grup başka üye taşımıyorsa (yalnızca
    //       iki köşe ucunun birbirine çakışıklığı) P'nin orada olması zaten
    //       PointOnShape ×2'den gelir; tek üyeli serbest grup bırakılmaz.
    int pGroup = box->findGroupFor(P, BODY_POINT);
    for (size_t gi = 0; gi < box->coincidentGroups.size(); ++gi) {
        auto& g = box->coincidentGroups[gi];
        bool hadCorner = false;
        g.members.erase(std::remove_if(g.members.begin(), g.members.end(),
                            [&](const std::pair<Shape*, ShapeType>& m) {
                                if (!isCorner(m.first, m.second)) return false;
                                hadCorner = true;
                                return true;
                            }),
                        g.members.end());
        if (!hadCorner) continue;
        const bool keepsMeaning = !g.members.empty() || g.pin != CMC_GRIP;
        if (!keepsMeaning) continue;
        if (pGroup < 0) {
            g.members.push_back({P, BODY_POINT});
            pGroup = (int)gi;
        } else if (pGroup != (int)gi) {
            // P zaten başka bir grupta: iki grubu birleştir.
            auto& pg = box->coincidentGroups[pGroup];
            for (const auto& m : g.members) pg.members.push_back(m);
            if (pg.pin == CMC_GRIP) pg.pin = g.pin;
            g.members.clear();
            g.pin = CMC_GRIP;
        }
    }
    box->coincidentGroups.erase(
        std::remove_if(box->coincidentGroups.begin(), box->coincidentGroups.end(),
            [](const CoincidentGroup& g) {
                return g.members.empty() || (g.members.size() == 1 && g.pin == CMC_GRIP);
            }),
        box->coincidentGroups.end());

    // ── 3. Konum ölçüleri köşe ucuna bağlıysa → P'ye; uzunluk ölçüsü → doğrudan mesafe.
    for (auto& gc : box->geometricConstraints) {
        switch (gc.type) {
            case GC_DISTANCE_H: case GC_DISTANCE_V: case GC_DISTANCE_DIRECT:
            case GC_FIXED_POINT: case GC_POINT_ON_SHAPE: case GC_SYMMETRIC:
                if (gc.shape && isCorner(gc.shape, gc.gripA)) { gc.shape = P; gc.gripA = BODY_POINT; }
                if (gc.shapeB && gc.gripB != NONE && isCorner(gc.shapeB, gc.gripB)) {
                    gc.shapeB = P; gc.gripB = BODY_POINT;
                }
                break;
            case GC_LENGTH: {
                Line* l = (gc.shape == la && aAtCorner) ? dynamic_cast<Line*>(la)
                        : (gc.shape == lb && bAtCorner) ? dynamic_cast<Line*>(lb) : nullptr;
                if (!l) break;
                const ShapeType cornerGrip = (l == la) ? gripA : gripB;
                // Etiket eski yerinde kalsın: GC_LENGTH çizginin x1→x2 normaline, nokta-nokta
                // GC_DISTANCE_DIRECT ise A→B normaline göre ötelenir (aynı işaretli kural).
                // Köşe START ucundaysa A→B = x1→x2 (işaret aynı), END ucundaysa tersi.
                // Nokta-nokta mesafenin VARSAYILAN ofseti 0'dır (etiket kenarın ÜSTÜNE,
                // yatay/dikey ikonunun üzerine biner) — bu yüzden ofset her zaman özel
                // yazılır; eski ölçü varsayılan konumdaysa boyun %5'i kadar dışarıda.
                const double sgn = (cornerGrip == START_POINT) ? 1.0 : -1.0;
                const double len = std::hypot(l->x2 - l->x1, l->y2 - l->y1);
                const double off = gc.labelOffsetCustom ? gc.labelOffset : 0.05 * len;
                gc.type  = GC_DISTANCE_DIRECT;
                gc.shape = P;               gc.gripA = BODY_POINT;
                gc.shapeB = l;              gc.gripB = (cornerGrip == START_POINT) ? END_POINT : START_POINT;
                gc.sideSign = 0.0;         // nokta-nokta: Öklid mesafesinin tarafı yok
                gc.labelOffsetCustom = true;
                gc.labelOffset = sgn * off;
                break;
            }
            default: break;
        }
    }

    // ── 3b. EŞ UZUNLUK, kırpılan parçaya değil köşeden köşeye TAM kenara ait (29. teknik resim:
    // düzgün altıgenin köşelerinden biri farklı yarıçapla yuvarlatılınca Eş Uzunluk kırpılmış
    // parçaları eşitliyor, altıgen uyarısız çarpılıyordu). Kenar için yardımcı bir SANAL KENAR
    // açılır: P ile kenarın öteki ucu arasında, iki ucu da çakışık. P kenarın doğrusunda olduğu
    // için sanal kenar onunla aynı doğrultuda kalır. Eş Uzunluk sanal kenara taşınır; kenarın
    // öteki köşesi sonradan kesilirse sanal kenarın o ucu grup taşımasıyla oradaki sanal köşeye geçer.
    for (int side = 0; side < 2; ++side) {
        Line* l = dynamic_cast<Line*>(side == 0 ? la : lb);
        const bool atCorner = side == 0 ? aAtCorner : bAtCorner;
        const ShapeType cornerGrip = side == 0 ? gripA : gripB;
        if (!l || !atCorner) continue;
        bool hasEqual = false;
        for (const auto& gc : box->geometricConstraints)
            if (gc.type == GC_EQUAL_LENGTH && (gc.shape == l || gc.shapeB == l)) hasEqual = true;
        if (!hasEqual) continue;
        const ShapeType farGrip = (cornerGrip == START_POINT) ? END_POINT : START_POINT;
        const double fx = farGrip == START_POINT ? l->x1 : l->x2, fy = farGrip == START_POINT ? l->y1 : l->y2;
        Line* lv = box->create_line(P->x, P->y, fx, fy, 1.0, 0.7, 0.7, 0.7);
        if (!lv) continue;
        lv->isConstruction = true;
        box->linkCoincident(lv, START_POINT, P, BODY_POINT);
        box->linkCoincident(lv, END_POINT, l, farGrip);
        for (auto& gc : box->geometricConstraints)
            if (gc.type == GC_EQUAL_LENGTH) {
                if (gc.shape == l)  gc.shape = lv;
                if (gc.shapeB == l) gc.shapeB = lv;
            }
    }

    // ── 4. P iki çizginin sonsuz doğrusunda kalsın (yeni açıldıysa).
    if (fresh) {
        box->addPointOnShape(P, BODY_POINT, la, /*solveNow=*/false);
        box->addPointOnShape(P, BODY_POINT, lb, /*solveNow=*/false);
    }
    return P;
}
