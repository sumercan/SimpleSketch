#include "OffsetTool.h"
#include "TrimTool.h"
#include "MirrorTool.h"
#include "../ShapeBox.h"
#include <cmath>
#include <cstdint>
#include <vector>
#include "../utils/Lang.h"

// ── ZİNCİR ÖTELEME (2026-11-07, 12. teknik resim — conta) ───────────────────────────
// KULLANICI KARARI: *"Zincir + kısıtlı"*. Eskiden öteleme dokunulan TEK şeklin bağımsız,
// kısıtsız kopyasını üretiyordu (2026-08-23): 4 kenar + 4 köşe yaylı bir conta için 8
// dokunuş, ardından ~20 elle kısıt (8 çakışıklık, 4 paralel + mesafe, 4 eş merkezli);
// dış ölçü değişince iç kontur yerinde kalıyordu. Dizi/Aynala/Döndür kararlarıyla tutarlı.
//
// - Dokunulan şeklin uçlarından ÇAKIŞIKLIK gruplarıyla yürünerek bağlı zincir toplanır
//   (bir uçta birden fazla aday = dal → o uçta durulur). Kapalı / açık ayırt edilir.
// - Taraf: dokunulan şekilde YÜRÜYÜŞ yönünün solu mu sağı mı. Çizgi o tarafa kayar; yay
//   yürüyüş yönüyle (CCW ileri / CW geri) sol taraf merkeze ya da dışarıya düşer.
// - Köşeler: teğet birleşimlerde öteleme uçları ZATEN üst üste gelir. Keskin çizgi–çizgi
//   köşede iki ötelenmiş doğrunun KESİŞİMİNE taşınır. Keskin ve yay içeren köşe (2026-11-11,
//   31. teknik resim — kemerli kapak, kullanıcı isteği): iki ötelenmiş TAŞIYICININ (sonsuz doğru /
//   tam çember) kesişimi, asıl köşeye en yakın olanı; kesişim yoksa açık mesajla ret.
// - Kısıtlar: uçlar çakışık; çizgiler asıllarına Paralel; yaylar Eş Merkezli; asılda
//   teğet olan birleşim kopyada da Teğet. Mesafe, keskin köşelerle ayrılan her bölümün
//   İLK çizgisinde tek bir ölçü (teğet zincirde — conta — tüm kontur için TEK ölçü).
// - Tek bir Halka: eski davranış (bağımsız eş merkezli kopya) + Eş Merkezli. Halkada
//   ötelemeyi taşıyacak bir kısıt tipi yok, yarıçap serbest kalır.
//
// BİLİNEN SINIRLAR: açık zincirin UÇLARINDAKİ kopya uçları serbest (asıl ucun dik
// izdüşümüne bağlanmaz); keskin köşede her bölümün kendi mesafe ölçüsü vardır.

namespace {

struct Node {
    Shape* s;
    bool fwd;   // yürüyüş START → END mi
};

ShapeType tailGrip(const Node& n) { return n.fwd ? END_POINT : START_POINT; }
ShapeType headGrip(const Node& n) { return n.fwd ? START_POINT : END_POINT; }

bool isChainShape(Shape* s) { return dynamic_cast<Line*>(s) || dynamic_cast<Arc*>(s); }

// (s, g) ile aynı çakışıklık grubundaki TEK zincir komşusu. Yoksa ya da dal varsa false.
bool neighborAt(ShapeBox* box, Shape* s, ShapeType g, bool construction, Node& out) {
    const int gi = box->findGroupFor(s, g);
    if (gi < 0) return false;
    int found = 0;
    for (const auto& m : box->coincidentGroups[gi].members) {
        if (m.first == s) continue;
        if (!isChainShape(m.first) || m.first->isConstruction != construction) continue;
        if (m.second != START_POINT && m.second != END_POINT) continue;
        ++found;
        out.s = m.first;
        out.fwd = (m.second == START_POINT);   // ona START'ından giriliyorsa ileri
    }
    return found == 1;
}

bool gripPos(ShapeBox* box, Shape* s, ShapeType g, double& x, double& y) {
    double fx, fy;
    if (!box->getGripPosition(s, g, fx, fy)) return false;
    x = fx; y = fy;
    return true;
}

// Yürüyüş yönünde, şeklin `atTail` ucundaki birim teğet.
void travelTangent(const Node& n, bool atTail, double& tx, double& ty) {
    if (auto* l = dynamic_cast<Line*>(n.s)) {
        tx = l->x2 - l->x1; ty = l->y2 - l->y1;
        if (!n.fwd) { tx = -tx; ty = -ty; }
    } else {
        auto* a = dynamic_cast<Arc*>(n.s);
        // CCW yayda P noktasındaki teğet (-(Py-cy), Px-cx).
        const bool endPt = (atTail == n.fwd);
        const double px = endPt ? a->body->getEndX() : a->body->getStartX();
        const double py = endPt ? a->body->getEndY() : a->body->getStartY();
        tx = -(py - a->getCenterY()); ty = px - a->getCenterX();
        if (!n.fwd) { tx = -tx; ty = -ty; }
    }
    const double len = std::hypot(tx, ty);
    if (len > 0) { tx /= len; ty /= len; }
}

struct OffsetGeom {
    // Çizgi: ötelenmiş uçlar (asıl START/END sırasıyla). Yay: yeni yarıçap.
    double x1 = 0, y1 = 0, x2 = 0, y2 = 0, r = 0;
    // Yay: keskin köşede kesişime taşınan uç (asıl START / END sırasıyla). Yoksa uç, asıl ucun
    // merkezden ölçeklenmişi (teğet köşede doğru konum).
    bool hasS = false, hasE = false;
    double sx = 0, sy = 0, ex = 0, ey = 0;
};

// Ötelenmiş şeklin yürüyüş başı/sonu konumu.
void offsetEnd(const Node& n, const OffsetGeom& g, bool atTail, double& x, double& y) {
    const bool endPt = (atTail == n.fwd);
    if (dynamic_cast<Line*>(n.s)) {
        x = endPt ? g.x2 : g.x1; y = endPt ? g.y2 : g.y1;
    } else {
        if (endPt && g.hasE) { x = g.ex; y = g.ey; return; }
        if (!endPt && g.hasS) { x = g.sx; y = g.sy; return; }
        auto* a = dynamic_cast<Arc*>(n.s);
        const double cx = a->getCenterX(), cy = a->getCenterY();
        const double px = endPt ? a->body->getEndX() : a->body->getStartX();
        const double py = endPt ? a->body->getEndY() : a->body->getStartY();
        const double rr = std::hypot(px - cx, py - cy);
        x = cx + (px - cx) * g.r / rr; y = cy + (py - cy) * g.r / rr;
    }
}

void setLineEnd(const Node& n, OffsetGeom& g, bool atTail, double x, double y) {
    const bool endPt = (atTail == n.fwd);
    if (endPt) { g.x2 = x; g.y2 = y; } else { g.x1 = x; g.y1 = y; }
}

void setArcEnd(const Node& n, OffsetGeom& g, bool atTail, double x, double y) {
    const bool endPt = (atTail == n.fwd);
    if (endPt) { g.hasE = true; g.ex = x; g.ey = y; } else { g.hasS = true; g.sx = x; g.sy = y; }
}

// Ötelenmiş şeklin TAŞIYICISI: çizgi → (px,py)'den geçen, (dx,dy) doğrultulu sonsuz doğru;
// yay → (cx,cy) merkezli, r yarıçaplı tam çember.
struct Carrier { bool circle; double px, py, dx, dy, cx, cy, r; };

Carrier carrierOf(const Node& n, const OffsetGeom& g) {
    Carrier c{};
    if (dynamic_cast<Line*>(n.s)) {
        c.circle = false; c.px = g.x1; c.py = g.y1; c.dx = g.x2 - g.x1; c.dy = g.y2 - g.y1;
    } else {
        auto* a = dynamic_cast<Arc*>(n.s);
        c.circle = true; c.cx = a->getCenterX(); c.cy = a->getCenterY(); c.r = g.r;
    }
    return c;
}

// İki taşıyıcının kesişimleri (doğru–çember / çember–doğru / çember–çember).
void intersectCarriers(const Carrier& A, const Carrier& B, std::vector<std::pair<double, double>>& out) {
    out.clear();
    if (A.circle && B.circle) {
        const double dx = B.cx - A.cx, dy = B.cy - A.cy, d = std::hypot(dx, dy);
        if (d < 1e-12 || d > A.r + B.r || d < std::fabs(A.r - B.r)) return;
        const double a = (A.r * A.r - B.r * B.r + d * d) / (2 * d);
        const double h = std::sqrt(std::max(0.0, A.r * A.r - a * a));
        const double mx = A.cx + a * dx / d, my = A.cy + a * dy / d;
        out.push_back({mx - h * dy / d, my + h * dx / d});
        out.push_back({mx + h * dy / d, my - h * dx / d});
        return;
    }
    const Carrier& L = A.circle ? B : A;
    const Carrier& C = A.circle ? A : B;
    const double len = std::hypot(L.dx, L.dy);
    if (len < 1e-12) return;
    const double ux = L.dx / len, uy = L.dy / len;
    const double fx = L.px - C.cx, fy = L.py - C.cy;
    const double b = fx * ux + fy * uy, c = fx * fx + fy * fy - C.r * C.r;
    const double disc = b * b - c;
    if (disc < 0) return;
    const double s = std::sqrt(disc);
    out.push_back({L.px + (-b - s) * ux, L.py + (-b - s) * uy});
    out.push_back({L.px + (-b + s) * ux, L.py + (-b + s) * uy});
}

double wrapTwoPi(double a) {
    a = std::fmod(a, 2 * M_PI);
    return a < 0 ? a + 2 * M_PI : a;
}

}  // namespace

// Tek bir halkanın ötelenmesi (zincire girmez).
static bool offsetRing(ShapeBox* box, Ring* ring, double touchX, double touchY, double distance) {
    const double touchDist = std::hypot(touchX - ring->x, touchY - ring->y);
    const double newR = (touchDist > ring->radius) ? ring->radius + distance : ring->radius - distance;
    if (newR <= TrimTool::kTrimEps) {
        box->reportConstraintConflict(TR("Öteleme yarıçapı sıfırın altına indiremez; mesafeyi küçültün ya da dışa doğru ötelemeyi deneyin.", "Offset cannot take the radius below zero; reduce the distance or try offsetting outward."));
        return false;
    }
    Ring* c = box->create_ring(ring->x, ring->y, newR, ring->thickness, ring->segments,
                               ring->r, ring->g, ring->b);
    if (!c) return false;
    c->isConstruction = ring->isConstruction;
    box->points.clear();
    box->bodies.clear();
    for (auto* s : box->shapes) s->getSubShapes(box->points, box->bodies);
    if (!box->addConcentric(ring, c)) {
        MirrorTool::discardShape(box, c);
        return false;
    }
    box->pushState();
    return true;
}

bool OffsetTool::offsetAt(ShapeBox* box, Shape* target, double touchX, double touchY, double distance) {
    if (!box || !target) return false;
    if (distance <= TrimTool::kTrimEps) return false;
    if (auto* ring = dynamic_cast<Ring*>(target)) return offsetRing(box, ring, touchX, touchY, distance);
    if (!isChainShape(target)) {
        box->reportConstraintConflict(TR("Öteleme yalnızca çizgi, yay ve halka için yapılabilir.", "Offset works only on lines, arcs and circles."));
        return false;
    }
    const bool cons = target->isConstruction;

    // ── Zinciri topla: önce ileri (END tarafı), sonra geri (START tarafı) ──
    std::vector<Node> chain{{target, true}};
    bool closed = false;
    for (int guard = 0; guard < 10000; ++guard) {
        Node nb{};
        if (!neighborAt(box, chain.back().s, tailGrip(chain.back()), cons, nb)) break;
        if (nb.s == chain.front().s) { closed = (headGrip(chain.front()) == (nb.fwd ? START_POINT : END_POINT)); break; }
        bool seen = false;
        for (const auto& n : chain) if (n.s == nb.s) seen = true;
        if (seen) break;
        chain.push_back(nb);
    }
    if (!closed) {
        for (int guard = 0; guard < 10000; ++guard) {
            Node nb{};
            if (!neighborAt(box, chain.front().s, headGrip(chain.front()), cons, nb)) break;
            nb.fwd = !nb.fwd;   // geriye yürüyoruz: komşuya ucundan girildi
            bool seen = false;
            for (const auto& n : chain) if (n.s == nb.s) seen = true;
            if (seen) break;
            chain.insert(chain.begin(), nb);
        }
    }
    const size_t n = chain.size();
    size_t ti = 0;
    for (size_t i = 0; i < n; ++i) if (chain[i].s == target) ti = i;

    // ── Taraf: dokunulan şekilde yürüyüş yönünün solu (+1) mu sağı (-1) mı ──
    double side = 1.0;
    {
        const Node& t = chain[ti];
        double tx, ty, px, py;
        if (auto* l = dynamic_cast<Line*>(t.s)) {
            tx = l->x2 - l->x1; ty = l->y2 - l->y1;
            if (!t.fwd) { tx = -tx; ty = -ty; }
            px = l->x1; py = l->y1;
            if ((touchX - px) * (-ty) + (touchY - py) * tx < 0) side = -1.0;
        } else {
            auto* a = dynamic_cast<Arc*>(t.s);
            const bool inside = std::hypot(touchX - a->getCenterX(), touchY - a->getCenterY()) < a->getRadius();
            // İleri (CCW) yürüyüşte sol = merkez tarafı.
            side = (inside == t.fwd) ? 1.0 : -1.0;
        }
    }

    // ── Ötelenmiş geometri ──
    std::vector<OffsetGeom> geo(n);
    double scale = distance;
    for (size_t i = 0; i < n; ++i) {
        const Node& nd = chain[i];
        if (auto* l = dynamic_cast<Line*>(nd.s)) {
            double tx = l->x2 - l->x1, ty = l->y2 - l->y1;
            const double len = std::hypot(tx, ty);
            if (len < 1e-9) return false;
            scale = std::max(scale, len);
            if (!nd.fwd) { tx = -tx; ty = -ty; }
            const double nx = -ty / len * side, ny = tx / len * side;   // yürüyüşün solu × taraf
            geo[i] = {l->x1 + nx * distance, l->y1 + ny * distance, l->x2 + nx * distance, l->y2 + ny * distance, 0};
        } else {
            auto* a = dynamic_cast<Arc*>(nd.s);
            const double r = a->getRadius();
            scale = std::max(scale, r);
            const double newR = r - (nd.fwd ? 1.0 : -1.0) * side * distance;
            if (newR <= TrimTool::kTrimEps) {
                box->reportConstraintConflict(TR("Öteleme bir yayın yarıçapını sıfırın altına indiriyor; mesafeyi küçültün ya da öbür tarafa öteleyin.", "The offset takes an arc's radius below zero; reduce the distance or offset to the other side."));
                return false;
            }
            geo[i].r = newR;
        }
    }

    // ── Birleşimler: teğet → zaten üst üste; keskin çizgi–çizgi → kesişim ──
    const double eps = 1e-5 * std::max(1.0, scale);
    const size_t joints = closed ? n : n - 1;
    std::vector<bool> tangentJoint(joints, false);
    std::vector<bool> smoothJoint(joints, false);   // teğet kısıtsız ama düz geçen eklem (bkz. aşağıda)
    for (size_t j = 0; j < joints; ++j) {
        const Node& A = chain[j];
        const Node& B = chain[(j + 1) % n];
        tangentJoint[j] = box->hasGeometricConstraintPair(A.s, B.s, GC_TANGENT);
        double ax, ay, bx, by;
        offsetEnd(A, geo[j], true, ax, ay);
        offsetEnd(B, geo[(j + 1) % n], false, bx, by);
        if (std::hypot(ax - bx, ay - by) <= eps) {
            if (!tangentJoint[j]) smoothJoint[j] = true;
            continue;
        }
        auto* la = dynamic_cast<Line*>(A.s);
        auto* lb = dynamic_cast<Line*>(B.s);
        if (!la || !lb) {
            // Keskin, yay içeren köşe: ötelenmiş taşıyıcıların kesişimi. Birden çok kesişim varsa
            // asıl köşeye en yakını (ötelenmiş uçların ortası da köşenin hemen yanında).
            std::vector<std::pair<double, double>> pts;
            intersectCarriers(carrierOf(A, geo[j]), carrierOf(B, geo[(j + 1) % n]), pts);
            double ox, oy;
            if (!gripPos(box, A.s, tailGrip(A), ox, oy)) return false;
            const double rx = 0.5 * (ax + bx), ry = 0.5 * (ay + by);
            int best = -1; double bd = 0;
            for (size_t q = 0; q < pts.size(); ++q) {
                const double dd = std::hypot(pts[q].first - rx, pts[q].second - ry);
                if (best < 0 || dd < bd) { best = (int)q; bd = dd; }
            }
            // Kesişim yoksa ya da bulunan, köşeden öteleme ölçeğinin çok ötesindeyse (taşıyıcılar
            // asıl köşenin yakınında kesişmiyor) reddet.
            if (best < 0 || std::hypot(pts[best].first - ox, pts[best].second - oy) > 50.0 * distance + eps) {
                box->reportConstraintConflict(TR("Bu köşede ötelenmiş kenarlar kesişmiyor; mesafeyi küçültün.", "The offset edges do not intersect at this corner; reduce the distance."));
                return false;
            }
            const double ix = pts[best].first, iy = pts[best].second;
            if (la) setLineEnd(A, geo[j], true, ix, iy); else setArcEnd(A, geo[j], true, ix, iy);
            if (lb) setLineEnd(B, geo[(j + 1) % n], false, ix, iy); else setArcEnd(B, geo[(j + 1) % n], false, ix, iy);
            continue;
        }
        double t1x, t1y, t2x, t2y;
        travelTangent(A, true, t1x, t1y);
        travelTangent(B, false, t2x, t2y);
        const double den = t1x * t2y - t1y * t2x;
        if (std::fabs(den) < 1e-9) {
            box->reportConstraintConflict(TR("Zincirde birbirini sürdüren paralel çizgiler var; öteleme köşesi tanımsız.", "The chain contains collinear consecutive lines; the offset corner is undefined."));
            return false;
        }
        const double u = ((bx - ax) * t2y - (by - ay) * t2x) / den;
        const double ix = ax + t1x * u, iy = ay + t1y * u;
        setLineEnd(A, geo[j], true, ix, iy);
        setLineEnd(B, geo[(j + 1) % n], false, ix, iy);
    }

    // ── Kopyaları oluştur ──
    std::vector<Shape*> copies;
    std::vector<Shape*> helpers;   // yardımcı radyal ölçü çizgileri (keskin köşeli yay bölümü)
    auto discardAll = [&]() {
        for (auto* c : helpers) MirrorTool::discardShape(box, c);
        for (auto* c : copies) MirrorTool::discardShape(box, c);
    };
    for (size_t i = 0; i < n; ++i) {
        Shape* made = nullptr;
        if (auto* l = dynamic_cast<Line*>(chain[i].s)) {
            if (std::hypot(geo[i].x2 - geo[i].x1, geo[i].y2 - geo[i].y1) <= eps) {
                discardAll();
                box->reportConstraintConflict(TR("Öteleme bir kenarı sıfır uzunluğa indiriyor; mesafeyi küçültün.", "The offset reduces an edge to zero length; reduce the distance."));
                return false;
            }
            made = box->create_line(geo[i].x1, geo[i].y1, geo[i].x2, geo[i].y2,
                                    l->thickness, l->r, l->g, l->b);
        } else {
            auto* a = dynamic_cast<Arc*>(chain[i].s);
            const double cx = a->getCenterX(), cy = a->getCenterY(), r = a->getRadius(), k = geo[i].r / r;
            const double sx = geo[i].hasS ? geo[i].sx : cx + (a->body->getStartX() - cx) * k;
            const double sy = geo[i].hasS ? geo[i].sy : cy + (a->body->getStartY() - cy) * k;
            const double ex = geo[i].hasE ? geo[i].ex : cx + (a->body->getEndX() - cx) * k;
            const double ey = geo[i].hasE ? geo[i].ey : cy + (a->body->getEndY() - cy) * k;
            if (geo[i].hasS || geo[i].hasE) {
                // Keskin köşeye taşınan uçlar yayı tüketmemeli / ters çevirmemeli.
                const double sw0 = wrapTwoPi(std::atan2(a->body->getEndY() - cy, a->body->getEndX() - cx) -
                                             std::atan2(a->body->getStartY() - cy, a->body->getStartX() - cx));
                const double sw = wrapTwoPi(std::atan2(ey - cy, ex - cx) - std::atan2(sy - cy, sx - cx));
                if (sw < 1e-6 || sw > sw0 + M_PI / 2) {
                    discardAll();
                    box->reportConstraintConflict(TR("Öteleme bir yayı tüketiyor; mesafeyi küçültün.", "The offset consumes an arc; reduce the distance."));
                    return false;
                }
            }
            made = box->create_arc(cx, cy, sx, sy, ex, ey,
                                   a->getThickness(), a->getR(), a->getG(), a->getB());
        }
        if (!made) { discardAll(); return false; }
        made->isConstruction = cons;   // bkz. 2026-11-05: kopya yardımcı bayrağını taşır
        copies.push_back(made);
    }
    box->points.clear();
    box->bodies.clear();
    for (auto* s : box->shapes) s->getSubShapes(box->points, box->bodies);

    // ── Kısıtlar ──
    bool ok = true;
    for (size_t j = 0; ok && j < joints; ++j) {
        const size_t k = (j + 1) % n;
        ok = box->linkCoincident(copies[j], tailGrip(chain[j]), copies[k], headGrip(chain[k]));
    }
    for (size_t i = 0; ok && i < n; ++i) {
        if (dynamic_cast<Arc*>(chain[i].s)) ok = box->addConcentric(chain[i].s, copies[i]);
        else                                ok = box->addParallel(chain[i].s, copies[i]);
    }
    for (size_t j = 0; ok && j < joints; ++j)
        if (tangentJoint[j]) ok = box->addTangent(copies[j], copies[(j + 1) % n], false);
    // DÜZ GEÇİŞ eklemi (teğet kısıtı yok ama ötelenmiş uçlar zaten üst üste: aynı doğrultudaki iki
    // çizgi ya da aynı çemberdeki iki yay — 32. teknik resim: Y eksenine aynalanmış kulak plakasında
    // orijin ve tepe eklemleri). Kopyada eklem noktası doğru / çember boyunca KAYABİLİYORDU: kopyalar
    // tam kısıtlı değildi ve serbest kanal, aynı çözüm grubundaki ASIL profili 3e-4 kaydırıyordu.
    // Kopya eklem, asıl eklemden geçen normal üzerine bağlanır: yay–yayda merkezden geçen yardımcı
    // radyal çizgi, çizgi–çizgide asıl çizgiye 90° yardımcı çizgi (iki ucu da eklemlere Çakışık).
    for (size_t j = 0; ok && j < joints; ++j) {
        if (!smoothJoint[j]) continue;
        const size_t k = (j + 1) % n;
        auto* aa = dynamic_cast<Arc*>(chain[j].s); auto* ab = dynamic_cast<Arc*>(chain[k].s);
        auto* lA = dynamic_cast<Line*>(chain[j].s); auto* lB = dynamic_cast<Line*>(chain[k].s);
        const bool arcs = aa && ab && std::hypot(aa->getCenterX() - ab->getCenterX(), aa->getCenterY() - ab->getCenterY()) <= eps;
        if (!arcs && !(lA && lB)) continue;   // çizgi–yay düz geçişi: eski davranış
        double px, py, qx, qy;
        if (!gripPos(box, chain[j].s, tailGrip(chain[j]), px, py) || !gripPos(box, copies[j], tailGrip(chain[j]), qx, qy)) continue;
        Line* hl = box->create_line(px, py, qx, qy, 1.0, 0.7, 0.7, 0.7);
        if (!hl) { ok = false; break; }
        hl->isConstruction = true;
        helpers.push_back(hl);
        box->points.clear();
        box->bodies.clear();
        for (auto* sh : box->shapes) sh->getSubShapes(box->points, box->bodies);
        ok = box->linkCoincident(hl, START_POINT, chain[j].s, tailGrip(chain[j])) &&
             box->linkCoincident(hl, END_POINT, copies[j], tailGrip(chain[j]));
        if (ok) ok = arcs ? box->addPointOnShape(aa, CENTER_POINT_ARC, hl, false)
                          : box->addAngle(hl, chain[j].s, CMC_GRIP, 90.0);
    }
    // Mesafe: keskin köşelerle ayrılan her bölümün ilk çizgisi. Kapalı ve hiç keskin köşesi
    // olmayan zincirde tek bölüm.
    if (ok) {
        std::vector<size_t> starts;
        if (closed) {
            for (size_t j = 0; j < joints; ++j) if (!tangentJoint[j]) starts.push_back((j + 1) % n);
            if (starts.empty()) starts.push_back(0);
        } else {
            starts.push_back(0);
            for (size_t j = 0; j < joints; ++j) if (!tangentJoint[j]) starts.push_back(j + 1);
        }
        for (size_t s0 : starts) {
            // Bölüm s0'dan bir sonraki keskin köşeye kadar; ilk çizgisine mesafe.
            bool placed = false;
            size_t arcJoint = SIZE_MAX;   // bölümün ilk TEĞET yay eklemi (çizgisiz bölüm için)
            for (size_t step = 0; ok && step < n; ++step) {
                const size_t i = (s0 + step) % n;
                if (!closed && i < s0) break;
                if (dynamic_cast<Line*>(chain[i].s)) {
                    ok = box->addDistance(copies[i], START_POINT, chain[i].s, NONE, GC_DISTANCE_DIRECT,
                                          distance, CMC_GRIP);
                    placed = true;
                    break;
                }
                const size_t jEnd = i;   // i → i+1 birleşimi
                if (jEnd >= joints || !tangentJoint[jEnd]) break;
                if (arcJoint == SIZE_MAX) arcJoint = i;
            }
            // YALNIZ YAYLARDAN oluşan bölüm (2026-11-10, 24. teknik resim — kavisli kanalın
            // konturu): çizgi olmadığı için mesafe hiç kurulmuyordu; kontur tam kısıtlı
            // olmuyor, kanalın kapak yarıçapı değişince boşluk 2'den 3'e çıkıyordu. Teğet
            // eklemde asıl ve kopya eklem noktaları iki merkezin doğrusu üzerinde (merkezler
            // eş merkezlilikle ortak), aralarındaki uzaklık TAM öteleme miktarıdır.
            if (ok && !placed && arcJoint != SIZE_MAX) {
                ok = box->addDistance(copies[arcJoint], tailGrip(chain[arcJoint]),
                                      chain[arcJoint].s, tailGrip(chain[arcJoint]),
                                      GC_DISTANCE_DIRECT, distance, CMC_GRIP);
            } else if (ok && !placed && dynamic_cast<Arc*>(chain[s0].s) &&
                       (closed || (s0 > 0 && s0 < joints)) &&
                       !tangentJoint[closed ? (s0 + n - 1) % n : s0 - 1] && !tangentJoint[s0]) {
                // İKİ UCU DA KESKİN, çizgisiz ve teğet eklemsiz yay bölümü (31. teknik resim: kemer).
                // Kopya yay eş merkezli, uçları komşu kopyalara çakışık — yarıçapı serbest kalırdı.
                // Mutlak yarıçap ölçüsü yerine GÖRELİ bağ: asıl yayın START ucundan merkezden geçen
                // yardımcı radyal çizgi, ucu kopya yayda, boyu öteleme mesafesi. Asıl yay değişince
                // kopya onu izler.
                auto* oa = dynamic_cast<Arc*>(chain[s0].s);
                auto* ca = dynamic_cast<Arc*>(copies[s0]);
                double so_x, so_y;
                ok = ca && gripPos(box, oa, START_POINT, so_x, so_y);
                if (ok) {
                    const double cx = oa->getCenterX(), cy = oa->getCenterY(), k = ca->getRadius() / oa->getRadius();
                    Line* rl = box->create_line(so_x, so_y, (cx + (so_x - cx) * k), (cy + (so_y - cy) * k),
                                                1.0, 0.7, 0.7, 0.7);
                    ok = rl != nullptr;
                    if (ok) {
                        rl->isConstruction = true;
                        helpers.push_back(rl);
                        box->points.clear();
                        box->bodies.clear();
                        for (auto* sh : box->shapes) sh->getSubShapes(box->points, box->bodies);
                        ok = box->linkCoincident(rl, START_POINT, oa, START_POINT) &&
                             box->addPointOnShape(oa, CENTER_POINT_ARC, rl, false) &&
                             box->addPointOnShape(rl, END_POINT, ca, false) &&
                             box->addLength(rl, distance);
                    }
                }
            }
        }
    }
    if (!ok) {
        discardAll();
        box->reportConstraintConflict(TR("Öteleme kopyaları asıllarına bağlanamadı (kısıtlamalarla çelişiyor); öteleme yapılmadı.", "The offset copies could not be attached to their originals (conflicts with constraints); no offset was made."));
        return false;
    }
    box->pushState();
    return true;
}
