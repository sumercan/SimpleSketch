#include "ArrayTool.h"
#include "MirrorTool.h"
#include "../ShapeBox.h"
#include "../constraints/solver/ConstraintSolver.h"
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>
#include "../utils/Lang.h"

// Şeklin dizide taşınan grip'leri. Her biri için örnekten örneğe bir OMURGA çizgisi
// kurulur (bkz. linkArray). Halkanın yarıçapı grip değil, ayrıca Eş Yarıçap alır.
static std::vector<ShapeType> arrayGrips(Shape* s) {
    if (dynamic_cast<Point*>(s)) return {BODY_POINT};
    if (dynamic_cast<Line*>(s))  return {START_POINT, END_POINT};
    // Yay: yalnızca merkez (+ Eş Yarıçap). Uçlar bağlanmaz — bkz. MirrorTool.cpp
    // linkMirrorCopy'deki BİLİNEN SINIR (sürüklemede donuk süpürme).
    if (dynamic_cast<Arc*>(s))   return {CENTER_POINT_ARC};
    if (dynamic_cast<Ring*>(s))  return {CENTER_POINT_RING};
    return {};
}

namespace {

bool isProfileShape(Shape* s) {
    if (dynamic_cast<Line*>(s)) return true;
    auto* a = dynamic_cast<Arc*>(s);
    return a && !a->body->is_fullCircle();
}

bool endPosition(ShapeBox* box, Shape* s, ShapeType g, double& x, double& y) {
    return box->getGripPosition(s, g, x, y);
}

// Parçanın kabaca boyu; uç çakışma toleransı dünya birimine değil parçaya oranlı olsun.
double partSize(ShapeBox* box, Shape* s) {
    double ax, ay, bx, by;
    if (!endPosition(box, s, START_POINT, ax, ay) || !endPosition(box, s, END_POINT, bx, by)) return 0.0;
    double d = std::hypot(bx - ax, by - ay);
    if (auto* a = dynamic_cast<Arc*>(s)) d += a->getRadius();
    return d;
}

Shape* createCopy(ShapeBox* box, Shape* target, double ox, double oy) {
    if (auto* p = dynamic_cast<Point*>(target)) {
        return box->create_point(p->x + ox, p->y + oy, p->r, p->g, p->b, p->size) ? box->shapes.back() : nullptr;
    }
    if (auto* line = dynamic_cast<Line*>(target)) {
        return box->create_line(line->x1 + ox, line->y1 + oy, line->x2 + ox, line->y2 + oy,
                                line->thickness, line->r, line->g, line->b) ? box->shapes.back() : nullptr;
    }
    if (auto* arc = dynamic_cast<Arc*>(target)) {
        return box->create_arc(arc->getCenterX() + ox, arc->getCenterY() + oy,
                               arc->body->getStartX() + ox, arc->body->getStartY() + oy,
                               arc->body->getEndX() + ox, arc->body->getEndY() + oy,
                               arc->getThickness(), arc->getR(), arc->getG(), arc->getB()) ? box->shapes.back() : nullptr;
    }
    if (auto* ring = dynamic_cast<Ring*>(target)) {
        return box->create_ring(ring->x + ox, ring->y + oy, ring->radius, ring->thickness,
                                ring->segments, ring->r, ring->g, ring->b) ? box->shapes.back() : nullptr;
    }
    return nullptr;
}

}  // namespace

// target'tan uç uca yürüyerek kapalı döngüyü toplar. Kırp sonrası eklemler Çakışık yerine
// teğet + nokta-şekil üzerinde olabildiği için konuma bakılır. Dal varsa profil sayılmaz.
bool ArrayTool::closedProfile(ShapeBox* box, Shape* target, std::vector<ProfilePart>& out) {
    out.clear();
    if (!target || !isProfileShape(target)) return false;
    const constexpr double kJoinRatio = 1e-4;
    ProfilePart cur{target, START_POINT, END_POINT};
    while (true) {
        out.push_back(cur);
        double px, py;
        if (!endPosition(box, cur.shape, cur.exit, px, py)) return false;
        Shape* next = nullptr;
        ShapeType nextEntry = NONE;
        int found = 0;
        for (Shape* s : box->shapes) {
            if (s == cur.shape || !isProfileShape(s) || s->isConstruction != target->isConstruction) continue;
            const double tol = kJoinRatio * (partSize(box, cur.shape) + partSize(box, s));
            for (ShapeType g : {START_POINT, END_POINT}) {
                double qx, qy;
                if (!endPosition(box, s, g, qx, qy)) continue;
                if (std::hypot(qx - px, qy - py) <= tol) { next = s; nextEntry = g; ++found; }
            }
        }
        if (found != 1) return false;
        if (next == target) return nextEntry == START_POINT && out.size() >= 2;
        for (const auto& p : out) if (p.shape == next) return false;
        cur = {next, nextEntry, nextEntry == START_POINT ? END_POINT : START_POINT};
    }
}

bool ArrayTool::hasTangentBetween(ShapeBox* box, Shape* a, Shape* b) {
    for (const auto& gc : box->geometricConstraints) {
        if (gc.type == GC_TANGENT && ((gc.shape == a && gc.shapeB == b) || (gc.shape == b && gc.shapeB == a))) return true;
    }
    return false;
}


void ArrayTool::connectedChain(ShapeBox* box, Shape* target, const std::function<bool(double, double)>& stopAt,
                               std::vector<Shape*>& out) {
    out.clear();
    if (!box || !target) return;
    out.push_back(target);
    if (!isProfileShape(target)) return;
    const auto contains = [&](Shape* s) { return std::find(out.begin(), out.end(), s) != out.end(); };
    for (ShapeType startExit : {END_POINT, START_POINT}) {
        Shape* cur = target;
        ShapeType exit = startExit;
        while (true) {
            double px, py;
            if (!endPosition(box, cur, exit, px, py) || (stopAt && stopAt(px, py))) break;
            Shape* next = nullptr;
            ShapeType entry = NONE;
            int found = 0;
            for (Shape* s : box->shapes) {
                if (s == cur || !isProfileShape(s) || s->isConstruction != target->isConstruction) continue;
                const double tol = 1e-4 * (partSize(box, cur) + partSize(box, s));
                for (ShapeType g : {START_POINT, END_POINT}) {
                    double qx, qy;
                    if (endPosition(box, s, g, qx, qy) && std::hypot(qx - px, qy - py) <= tol) {
                        next = s; entry = g; ++found;
                    }
                }
            }
            if (found != 1 || contains(next)) break;
            out.push_back(next);
            cur = next;
            exit = (entry == START_POINT) ? END_POINT : START_POINT;
        }
    }
}

void ArrayTool::profileParts(ShapeBox* box, Shape* target, std::vector<ProfilePart>& out, bool& closed) {
    closed = closedProfile(box, target, out);
    if (closed) return;
    out.clear();
    if (!box || !target) return;
    if (!isProfileShape(target)) { out.push_back({target, NONE, NONE}); return; }
    // cur'un `exit` ucunda TEK komşu varsa onu ve giriş ucunu verir.
    const auto neighbour = [&](Shape* cur, ShapeType exit, Shape*& next, ShapeType& entry) {
        double px, py;
        if (!endPosition(box, cur, exit, px, py)) return false;
        int found = 0;
        for (Shape* s : box->shapes) {
            if (s == cur || !isProfileShape(s) || s->isConstruction != target->isConstruction) continue;
            const double tol = 1e-4 * (partSize(box, cur) + partSize(box, s));
            for (ShapeType g : {START_POINT, END_POINT}) {
                double qx, qy;
                if (endPosition(box, s, g, qx, qy) && std::hypot(qx - px, qy - py) <= tol) {
                    next = s; entry = g; ++found;
                }
            }
        }
        return found == 1;
    };
    const auto inExistingArray = [&](Shape* sh) {
        for (const auto& g : box->coincidentGroups) {
            bool has = false, spine = false;
            for (const auto& m : g.members) {
                if (m.first == sh) has = true;
                else if (m.first && m.first->isConstruction && dynamic_cast<Line*>(m.first)) spine = true;
            }
            if (has && spine) return true;
        }
        return false;
    };
    const auto walk = [&](ShapeType firstExit, std::vector<ProfilePart>& side, const std::vector<ProfilePart>& other) {
        Shape* cur = target;
        ShapeType exit = firstExit;
        while (true) {
            Shape* next = nullptr;
            ShapeType entry = NONE;
            if (!neighbour(cur, exit, next, entry) || next == target) break;
            // Zaten bir dizinin üyesi olan parçaya (omurga bağlı) yürünmez: yoksa yeni çizilen
            // parça çoğaltılırken komşu dizinin kopyaları ikinci kez üretilirdi.
            if (inExistingArray(next)) break;
            bool seen = false;
            for (const auto& q : side)  if (q.shape == next) seen = true;
            for (const auto& q : other) if (q.shape == next) seen = true;
            if (seen) break;
            exit = (entry == START_POINT) ? END_POINT : START_POINT;
            side.push_back({next, entry, exit});
            cur = next;
        }
    };
    std::vector<ProfilePart> fwd, back;
    walk(END_POINT, fwd, back);
    walk(START_POINT, back, fwd);
    // Geriye yürünen parçalar ters sırada ve giriş/çıkışı çevrilerek: zincir tek yönde akar.
    for (auto it = back.rbegin(); it != back.rend(); ++it) out.push_back({it->shape, it->exit, it->entry});
    out.push_back({target, START_POINT, END_POINT});
    out.insert(out.end(), fwd.begin(), fwd.end());
    if (out.size() == 1) out[0] = {target, NONE, NONE};
}

// Zaten bir dizinin (omurgalı Döndür / Dizi) üyesi mi: bir Çakışık grubunda hem şeklin kendisi hem YARDIMCI bir
// omurga çizgisi var (bkz. ArrayTool::profileParts içindeki aynı ölçüt).
bool ArrayTool::isArrayMember(ShapeBox* box, Shape* sh) {
    for (const auto& g : box->coincidentGroups) {
        bool has = false, spine = false;
        for (const auto& m : g.members) {
            if (m.first == sh) has = true;
            else if (m.first && m.first->isConstruction && dynamic_cast<Line*>(m.first)) spine = true;
        }
        if (has && spine) return true;
    }
    return false;
}

// YAY parçalarının KOMŞU DİZİYE açılan uçları (ör. dişli: dip yayı, uçları iki dişin dibinde). Yayda uçlar omurgayla
// belirlenmez (yalnız merkez), zincir içi eklemler de tek parçalı zincirde yok → kopyalarda uç açıları SERBEST kalıyor,
// komşu dişlerin dibi değişince çizim SESSİZCE kopuyordu (ölçüldü: dip −0.5 → 160 uçtan 76'sı koptu, uyarı yok).
// Orijinalin ucu zaten dizi üyesi bir komşuyla eklemliyse, her kopyanın ucu kopyada TAM çakışık duran (≤ 1e-6 × ölçek)
// TEK komşu dizi ucuna Çakışık bağlanır. Kopyalar tam yerinde olduğundan çözüm gerekmez; belirsiz / bulunamayan uç
// olduğu gibi bırakılır (eski davranış).
void ArrayTool::linkArcEndsToNeighbourArrays(ShapeBox* box, const std::vector<ProfilePart>& parts, bool closed,
                                             const std::vector<std::vector<Shape*>>& inst, int count, double scale) {
    const double tol = 1e-6 * std::max(1.0, scale);
    const auto inChain = [&](Shape* sh) {
        for (const auto& r : inst) for (Shape* c : r) if (c == sh) return true;
        return false;
    };
    for (size_t i = 0; i < parts.size(); ++i) {
        auto* arc = dynamic_cast<Arc*>(parts[i].shape);
        if (!arc) continue;
        for (ShapeType g : {START_POINT, END_POINT}) {
            // zincir içi eklem mi (bu uç zaten komşu parçanın kopyasına bağlanıyor)?
            if (parts.size() >= 2) {
                const bool isExit = (parts[i].exit == g), isEntry = (parts[i].entry == g);
                if (isExit && (closed || i + 1 < parts.size())) continue;
                if (isEntry && (closed || i > 0)) continue;
            }
            // orijinalde bu uç dizi üyesi bir komşuyla eklemli mi?
            bool joinedToArray = false;
            for (const auto& grp : box->coincidentGroups) {
                bool has = false;
                for (const auto& m : grp.members) if (m.first == arc && m.second == g) has = true;
                if (!has) continue;
                for (const auto& m : grp.members) {
                    if (!m.first || m.first == arc || m.first->isConstruction || inChain(m.first)) continue;
                    if ((m.second == START_POINT || m.second == END_POINT) && isArrayMember(box, m.first)) joinedToArray = true;
                }
            }
            if (!joinedToArray) continue;
            for (int k = 1; k < count; ++k) {
                Shape* cp = inst[i][k];
                double cx, cy;
                if (!box->getGripPosition(cp, g, cx, cy)) continue;
                Shape* found = nullptr; ShapeType foundGrip = NONE; int hits = 0;
                for (Shape* cand : box->shapes) {
                    if (!cand || cand->isConstruction || inChain(cand)) continue;
                    if (!dynamic_cast<Line*>(cand) && !dynamic_cast<Arc*>(cand)) continue;
                    for (ShapeType cg : {START_POINT, END_POINT}) {
                        double qx, qy;
                        if (box->getGripPosition(cand, cg, qx, qy) && std::hypot(qx - cx, qy - cy) <= tol && isArrayMember(box, cand)) {
                            found = cand; foundGrip = cg; ++hits;
                        }
                    }
                }
                if (hits == 1) box->linkCoincident(cp, g, found, foundGrip);
            }
        }
    }
}

// Parmakla verilen adım (≈ 0.07 birim/piksel) komşu dizinin adımından birkaç yüzde sapabilir; o zaman yay kopyalarının uçları
// komşu dişlerden binde birler uzakta kalır ve linkArcEndsToNeighbourArrays (tol 1e-6) bağlamayı ATLARDI (emülatör denemesi,
// 2026-11-21: 14 yerine 14.019 → kopya yayları serbest). Hedef profilin YAY parçalarından birinin ucu zaten dizi üyesi bir komşuya
// eklemliyse ve verilen adım o komşu dizinin adımına (omurga vektörü, ± yön) kStepSnapFraction'dan yakınsa adım komşunun adımına
// TAM oturtulur (1e-9'a yuvarlanır). Birden çok komşu ve vektörleri çelişiyorsa / hiç komşu yoksa dokunulmaz (eski davranış).
void ArrayTool::snapStepToNeighbourArray(ShapeBox* box, const std::vector<ProfilePart>& parts, double& dx, double& dy) {
    std::vector<std::pair<double, double>> cand;   // komşu dizilerin ileri adım vektörleri (omurga başı → sonu)
    for (const auto& part : parts) {
        auto* arc = dynamic_cast<Arc*>(part.shape);
        if (!arc) continue;
        for (ShapeType g : {START_POINT, END_POINT}) {
            for (const auto& grp : box->coincidentGroups) {
                bool has = false;
                for (const auto& m : grp.members) if (m.first == arc && m.second == g) has = true;
                if (!has) continue;
                for (const auto& m : grp.members) {
                    if (!m.first || m.first == arc || m.first->isConstruction) continue;
                    if (m.second != START_POINT && m.second != END_POINT) continue;
                    bool inProfile = false;
                    for (const auto& q : parts) if (q.shape == m.first) inProfile = true;
                    if (inProfile || !isArrayMember(box, m.first)) continue;
                    for (const auto& g2 : box->coincidentGroups) {      // komşunun bu ucuna bağlı omurga
                        bool at = false;
                        for (const auto& m2 : g2.members) if (m2.first == m.first && m2.second == m.second) at = true;
                        if (!at) continue;
                        for (const auto& m2 : g2.members) {
                            auto* sp = dynamic_cast<Line*>(m2.first);
                            if (sp && sp->isConstruction) cand.push_back({sp->x2 - sp->x1, sp->y2 - sp->y1});
                        }
                    }
                }
            }
        }
    }
    if (cand.empty()) return;
    const double vx = cand[0].first, vy = cand[0].second, vl = std::hypot(vx, vy);
    if (vl < 1e-6) return;
    for (const auto& c : cand) if (std::hypot(c.first - vx, c.second - vy) > 1e-6 * std::max(1.0, vl)) return;   // çelişkili komşular
    const double dPlus = std::hypot(dx - vx, dy - vy), dMinus = std::hypot(dx + vx, dy + vy);
    const double best = std::min(dPlus, dMinus);
    if (best > kStepSnapFraction * vl) return;
    const double sgn = dPlus <= dMinus ? 1.0 : -1.0;
    const auto clean = [](double v) { const double r = std::round(v * 1e9) / 1e9; return std::fabs(r) < 1e-9 ? 0.0 : r; };
    dx = clean(sgn * vx); dy = clean(sgn * vy);
}

int ArrayTool::profilePartCount(ShapeBox* box, Shape* target) {
    std::vector<ProfilePart> parts;
    bool closed = false;
    profileParts(box, target, parts, closed);
    return (int)parts.size();
}

// Dizinin örneklerini CANLI bağlar. Kullanıcı kararı (2026-11-05, 19" rack paneli):
// *"Dizi/Aynala kopyalarının kısıtlı olmasını istiyorum"* — eskiden kopyalar bağımsızdı,
// adımı parmak belirliyordu ve 6 deliklik bir sütun 15 ölçü daha istiyordu.
//
// Yeni tip kısıt eklemeden, mevcut kısıtlarla: her grip için örnek (k-1) → örnek k
// arasına YARDIMCI (isConstruction) bir omurga çizgisi, uçları iki grip'e çakışık.
// İlk omurga (birinci grip'in 0→1 adımı) ADIMIN KENDİSİDİR ve ölçü taşır; diğer HER
// omurga ona Paralel + Eş Uzunluk. Böylece adım ölçüsünü BİR KEZ düzenlemek bütün diziyi
// taşır, orijinal tam kısıtlıysa kopyalar da tam kısıtlı doğar.
//
// Parmakla verilen adım yatay/dikeye kAxisSnapDeg'den yakınsa TAM eksene oturtulur ve
// omurga Yatay/Dikey + Uzunluk alır (delik sütunu gibi); değilse Yatay + Dikey Mesafe.
// Değer parmağın ölçtüğü uzunluktur — kullanıcı ölçüyü düzenleyerek kesinleştirir.
//
// Yay: merkez omurgası + Eş Yarıçap; uç açıları serbest (bkz. arrayGrips).
//
// Profilde `step` bütün parçalar arasında paylaşılır: tek adım ölçüsü bütün diziyi taşır.
static bool linkArray(ShapeBox* box, const std::vector<Shape*>& inst, double dx, double dy,
                      std::vector<Shape*>& spines, Line*& step, const std::vector<ShapeType>& grips) {
    for (size_t k = 1; k < inst.size(); ++k) {
        for (ShapeType g : grips) {
            double ax, ay, bx, by;
            if (!box->getGripPosition(inst[k - 1], g, ax, ay) ||
                !box->getGripPosition(inst[k], g, bx, by)) return false;
            Line* sp = box->create_line(ax, ay, bx, by, 1.0, 0.7, 0.7, 0.7);
            if (!sp) return false;
            sp->isConstruction = true;
            spines.push_back(sp);
            if (!box->linkCoincident(sp, START_POINT, inst[k - 1], g) ||
                !box->linkCoincident(sp, END_POINT, inst[k], g)) return false;
            if (!step) {
                step = sp;
                bool ok;
                if (dx == 0.0)      ok = box->addVertical(sp)   && box->addLength(sp, std::fabs(dy));
                else if (dy == 0.0) ok = box->addHorizontal(sp) && box->addLength(sp, std::fabs(dx));
                else ok = box->addDistance(sp, START_POINT, sp, END_POINT, GC_DISTANCE_H, std::fabs(dx)) &&
                          box->addDistance(sp, START_POINT, sp, END_POINT, GC_DISTANCE_V, std::fabs(dy));
                if (!ok) return false;
            } else {
                // Kayıtlar ÇÖZMEDEN eklenir (kopyalar tam yerinde; arrayAt sonunda tek çözüm): her
                // omurgada ayrı Paralel + Eş Uzunluk çözümü, büyüyen sahnede art arda dizilerde
                // 38 → 1130 ms'ye çıkıyordu (27. teknik resim, kremayer).
                // Omurgaların iç kısıtları gizli doğar (Kısıtlama Listesi'nden açılabilir); görünen
                // tek şey adım ölçüsü. Döndür'deki kuralın aynısı (26. teknik resim, kullanıcı kararı).
                box->geometricConstraints.push_back({GC_PARALLEL, step, sp});
                box->geometricConstraints.back().hidden = true;
                box->geometricConstraints.push_back({GC_EQUAL_LENGTH, step, sp});
                box->geometricConstraints.back().hidden = true;
            }
        }
        if (dynamic_cast<Ring*>(inst[0]) || dynamic_cast<Arc*>(inst[0]))
            box->geometricConstraints.push_back({GC_EQUAL_RADIUS, inst[0], inst[k]});
    }
    return true;
}

// Öteleme (translation) yönelim-KORUYAN bir dönüşüm olduğundan Mirror'daki gibi bir
// CCW/CW ters çevirme sorunu YOK — Arc uçları aynı sırada taşınabilir.
bool ArrayTool::arrayAt(ShapeBox* box, Shape* target, double dx, double dy, int count) {
    if (!box || !target) return false;
    if (count < 2) {
        box->reportConstraintConflict(TR("Dizi en az 2 örnek içermeli (orijinal + en az 1 kopya).", "An array must contain at least 2 instances (original + at least 1 copy)."));
        return false;
    }
    std::vector<ProfilePart> parts;
    bool closed = false;
    profileParts(box, target, parts, closed);
    if ((size_t)count * parts.size() > (size_t)kMaxCount) {
        box->reportConstraintConflict(lang::isEnglish()
            ? "An array can produce at most " + std::to_string(kMaxCount) + " shapes."
            : "Dizi en fazla " + std::to_string(kMaxCount) + " şekil üretebilir.");
        return false;
    }
    if (std::hypot(dx, dy) < 1e-6) {
        box->reportConstraintConflict(TR("Adım vektörü sıfır olamaz; ikinci dokunuşu ilk seçimden uzağa yapın.", "The step vector cannot be zero; make the second tap farther from the first selection."));
        return false;
    }

    // Neredeyse eksen doğrultusundaki adım TAM eksene oturtulur (bkz. linkArray).
    {
        const double ang = std::atan2(std::fabs(dy), std::fabs(dx)) * 180.0 / M_PI;
        if (ang < kAxisSnapDeg)             { dx = (dx < 0 ? -1.0 : 1.0) * std::hypot(dx, dy); dy = 0.0; }
        else if (ang > 90.0 - kAxisSnapDeg) { dy = (dy < 0 ? -1.0 : 1.0) * std::hypot(dx, dy); dx = 0.0; }
    }

    snapStepToNeighbourArray(box, parts, dx, dy);   // yay ucu komşu dizide eklemliyse adım komşunun adımına oturur

    // Her parça için [orijinal, kopya 1, ...]
    std::vector<std::vector<Shape*>> inst;
    for (const auto& part : parts) {
        std::vector<Shape*> row{part.shape};
        for (int k = 1; k < count; ++k) {
            Shape* copy = createCopy(box, part.shape, dx * k, dy * k);
            if (!copy) {
                for (auto& r : inst) for (size_t i = 1; i < r.size(); ++i) MirrorTool::discardShape(box, r[i]);
                for (size_t i = 1; i < row.size(); ++i) MirrorTool::discardShape(box, row[i]);
                box->reportConstraintConflict(TR("Dizi yalnızca nokta, çizgi, yay ve halka için yapılabilir.", "Array works only on points, lines, arcs and circles."));
                return false;
            }
            copy->isConstruction = part.shape->isConstruction;   // bkz. OffsetTool
            row.push_back(copy);
        }
        inst.push_back(row);
    }

    box->points.clear();
    box->bodies.clear();
    for (auto* s : box->shapes) s->getSubShapes(box->points, box->bodies);

    // Yaya teğet bağlanan çizgi ucunun yerini kopyada yay merkezi + teğet belirler; omurga
    // eklemek aynı ucu iki kez bağlar ve sürüklemede kareler reddedilir (ölçüldü: 7/10 ret).
    const auto tangentArcJoint = [&](size_t i, size_t j) {
        const bool lineArc = (dynamic_cast<Line*>(parts[i].shape) && dynamic_cast<Arc*>(parts[j].shape)) ||
                             (dynamic_cast<Arc*>(parts[i].shape) && dynamic_cast<Line*>(parts[j].shape));
        return parts.size() >= 2 && lineArc && hasTangentBetween(box, parts[i].shape, parts[j].shape);
    };
    std::vector<Shape*> spines;
    Line* step = nullptr;
    bool linked = true;
    for (size_t i = 0; linked && i < inst.size(); ++i) {
        std::vector<ShapeType> grips = arrayGrips(inst[i][0]);
        if (dynamic_cast<Line*>(parts[i].shape)) {
            const size_t next = (i + 1) % parts.size(), prev = (i + parts.size() - 1) % parts.size();
            const bool hasNext = closed || i + 1 < parts.size(), hasPrev = closed || i > 0;   // açık zincirin uçları
            if (hasNext && tangentArcJoint(i, next)) grips.erase(std::remove(grips.begin(), grips.end(), parts[i].exit), grips.end());
            if (hasPrev && tangentArcJoint(prev, i)) grips.erase(std::remove(grips.begin(), grips.end(), parts[i].entry), grips.end());
        }
        linked = linkArray(box, inst[i], dx, dy, spines, step, grips);
    }
    // Omurga kısıtları çözülmeden eklendi: TEK çözüm + sonucun kısıtları gerçekten sağladığı.
    if (linked) {
        bool consistent = false;
        box->pendingConstraintWarning.clear();
        linked = ConstraintSolver::solveAndCommitOrReject(box, inst[0][0], nullptr, false, NONE, "", nullptr, &consistent) &&
                 consistent;
        box->pendingConstraintWarning.clear();
    }
    // Kopyanın içindeki eklemler: yay uçları ancak böyle kapanır (omurga yalnız merkezde).
    for (size_t i = 0; linked && i < parts.size() && parts.size() >= 2; ++i) {
        if (!closed && i + 1 == parts.size()) break;   // açık zincir: sondan başa eklem yok
        const size_t j = (i + 1) % parts.size();
        for (int k = 1; linked && k < count; ++k) {
            linked = box->linkCoincident(inst[i][k], parts[i].exit, inst[j][k], parts[j].entry);
            if (linked && hasTangentBetween(box, parts[i].shape, parts[j].shape)) {
                linked = box->addTangent(inst[i][k], inst[j][k]);
            }
        }
    }
    if (linked) {
        double scale = std::max(1.0, std::hypot(dx, dy) * count);
        for (const auto& part : parts) scale = std::max(scale, partSize(box, part.shape));
        linkArcEndsToNeighbourArrays(box, parts, closed, inst, count, scale);
    }
    if (!linked) {
        // Yarı bağlı dizi bırakılmaz: kopyalar + omurgalar kısıtlarıyla birlikte gider.
        for (auto* sp : spines) MirrorTool::discardShape(box, sp);
        for (auto& r : inst) for (size_t i = 1; i < r.size(); ++i) MirrorTool::discardShape(box, r[i]);
        box->reportConstraintConflict(
            TR("Dizi kopyaları orijinale bağlanamadı (kısıtlamalarla çelişiyor); dizi oluşturulmadı.", "The array copies could not be attached to the original (conflicts with constraints); no array was created."));
        return false;
    }
    box->pushState();
    return true;
}
