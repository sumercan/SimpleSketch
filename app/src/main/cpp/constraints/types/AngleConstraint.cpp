#include "AngleConstraint.h"
#include "../../editing/CornerArtifacts.h"
#include <vector>
#include "../solver/ConstraintSolver.h"
#include "DimensionalConstraints.h"
#include "../../ShapeBox.h"
#include "../../utils/DisplayFormat.h"
#include <cmath>
#include <cstdio>
#include <string>
#include <algorithm>
#include <set>
#include "../../utils/Lang.h"
#include "../../rendering/ConstraintHitTester.h"

bool AngleConstraint::isAngleLocked(const ShapeBox* box, Shape* shape) {
    if (!box || !shape) return false;
    for (const auto& gc : box->geometricConstraints) {
        if (gc.type == GC_ANGLE && gc.shape == shape && gc.shapeB == nullptr && gc.axisRef == CMC_GRIP)
            return true;
    }
    return false;
}

// a sabit kalıp b'nin rotate(a,+val) hedefine dönmesi gereken açı büyüklüğü. NOT:
// bu değer, HANGİ çizginin (a mı b mi) sabit tutulacağından tamamen BAĞIMSIZDIR —
// |wrap((aAng+val)-bAng)| ile |wrap((bAng-val)-aAng)| cebirsel olarak HER ZAMAN
// eşittir (ikincisi = -(birincisi)'nin wrap'i, mutlak değerde aynı). Yani "hangisi
// sabit kalsın" seçimi dönüş MİKTARINI hiç etkilemez — asıl sıraya-duyarlı olan
// şey `value`'nun KENDİSİDİR (bkz. pickLeastMotionValue).
static double rotationNeededForValue(double aDx, double aDy, double bDx, double bDy, double valueDeg) {
    const double aAng = std::atan2(aDy, aDx), bAng = std::atan2(bDy, bDx);
    const double rad = valueDeg * M_PI / 180.0;
    return std::fabs(std::remainder((aAng + rad) - bAng, 2.0 * M_PI));
}

// Kullanıcının girdiği açı DEĞERİNİN kendisi sıraya duyarlıdır: "b=rotate(a,+value)"
// ile "a=rotate(b,+value)" (a/b'nin hangi çizgi olarak seçildiği) GENELDE farklı
// hedeflerdir — value SABİT tutulursa biri küçük bir dönüşle ulaşılabilirken diğeri
// büyük, beklenmedik bir sıçrama gerektirebilir (kullanıcı 2026-08-23'te bildirdi:
// bir köşeyi pahladıktan sonra iki çizgi arasına açı verince "doğru yere
// verilmiyordu" — kök neden: hangi çizgiye önce dokunulduğu). Value VE (360-value)
// GEOMETRİK OLARAK AYNI açıyı (iki çizgi arasındaki açı çizgiler yönsüz olduğundan
// simetriktir) temsil eder — bu ikisinden HANGİSİ daha az harekete mal oluyorsa o
// KALICI olarak seçilip saklanır (render/edit-dialog hep gc.value'ya güvenir).
double AngleConstraint::pickLeastMotionValue(double aDx, double aDy, double bDx, double bDy, double requestedValueDeg) {
    double lenA = std::sqrt(aDx * aDx + aDy * aDy), lenB = std::sqrt(bDx * bDx + bDy * bDy);
    if (lenA < 1e-9 || lenB < 1e-9) return requestedValueDeg;
    double altValueDeg = std::fmod(360.0 - requestedValueDeg, 360.0);
    double mRequested = rotationNeededForValue(aDx, aDy, bDx, bDy, requestedValueDeg);
    double mAlt       = rotationNeededForValue(aDx, aDy, bDx, bDy, altValueDeg);
    return (mAlt < mRequested) ? altValueDeg : requestedValueDeg;
}

// `line`'ın paylaşılan (`other` ile ortak) ucundan UZAĞA bakan yön vektörünü döner —
// yani "kullanıcının gördüğü, paylaşılan köşeden çizginin diğer ucuna giden ışın"
// (ConstraintResiduals.cpp'deki GC_ANGLE residual'ının refLine/rotLine için kullandığı
// AYNI "menteşeden uzağa" kuralı — orada `ldx,ldy` negation'ı ve `dirX,dirY` negation'ı
// olarak görülür). `line->x1->x2` HAM yönü, paylaşılan uç `line`'ın x2'sindeyse (yani
// `line` köşeye VARIYORSA) köşenin İÇİNE bakar — bu durumda negatiflenir. Bu düzeltme
// olmadan `pickLeastMotionValue`'nun ölçtüğü "az hareket" residual'ın GERÇEKTE
// hedeflediği açıyla TUTARSIZ oluyordu (2026-08-25, düzgün çokgen kenarları arasına
// açı verme hatasının kök nedeni — residual tarafında da AYNI düzeltme var).
static bool nearEndIsEnd(const Line* line, const Line* other) {
    auto dist2 = [](double px, double py, double qx, double qy) {
        double dx = px - qx, dy = py - qy; return dx * dx + dy * dy;
    };
    double d1 = std::min(dist2(line->x1, line->y1, other->x1, other->y1),
                         dist2(line->x1, line->y1, other->x2, other->y2));
    double d2 = std::min(dist2(line->x2, line->y2, other->x1, other->y1),
                         dist2(line->x2, line->y2, other->x2, other->y2));
    return d2 < d1;
}

static void awayVector(const Line* line, bool pivotIsEnd, double& outDx, double& outDy) {
    if (pivotIsEnd) { outDx = line->x1 - line->x2; outDy = line->y1 - line->y2; }
    else            { outDx = line->x2 - line->x1; outDy = line->y2 - line->y1; }
}

static void pivotAwayVector(const Line* line, const Line* other, double& outDx, double& outDy) {
    awayVector(line, nearEndIsEnd(line, other), outDx, outDy);
}

// Açının ölçüldüğü uçlar, şu anki geometriden (bkz. GeometricConstraint::angleEnds).
static int nearEnds(const Line* a, const Line* b) {
    return (nearEndIsEnd(a, b) ? 1 : 0) | (nearEndIsEnd(b, a) ? 2 : 0);
}

// b'nin a'ya göre yönlü açısı (saat yönünün tersi, 0…360), verilen uçlardan.
static double signedAngleFromEndsDeg(const Line* a, const Line* b, int ends) {
    double aDx, aDy, bDx, bDy;
    awayVector(a, ends & 1, aDx, aDy);
    awayVector(b, ends & 2, bDx, bDy);
    if (std::hypot(aDx, aDy) < 1e-9 || std::hypot(bDx, bDy) < 1e-9) return 0.0;
    const double d = std::atan2(aDx * bDy - aDy * bDx, aDx * bDx + aDy * bDy) * 180.0 / M_PI;
    return d < 0.0 ? d + 360.0 : d;
}

static double lineLineAngleFromEndsDeg(const Line* a, const Line* b, int ends) {
    double aDx, aDy, bDx, bDy;
    awayVector(a, ends & 1, aDx, aDy);
    awayVector(b, ends & 2, bDx, bDy);
    const double la = std::sqrt(aDx * aDx + aDy * aDy), lb = std::sqrt(bDx * bDx + bDy * bDy);
    if (la < 1e-9 || lb < 1e-9) return 0.0;
    double c = (aDx * bDx + aDy * bDy) / (la * lb);
    c = std::max(-1.0, std::min(1.0, c));
    return (std::acos(c) * 180.0 / M_PI);
}

int AngleConstraint::axisHingeByPin(const ShapeBox* box, Shape* line) {
    if (!box || !line) return 0;
    auto pinned = [&](ShapeType end) {
        const CoincidentMasterCategory c = box->gripPinCategory(line, end);
        return c == CMC_AXIS_X || c == CMC_AXIS_Y || c == CMC_ORIGIN;
    };
    const bool s = pinned(START_POINT), e = pinned(END_POINT);
    if (s == e) return 0;
    return s ? 1 : -1;
}

double AngleConstraint::currentLineAxisAngleDeg(const ShapeBox* box, Line* line, CoincidentMasterCategory axisRef) {
    if (!line || (axisRef != CMC_AXIS_X && axisRef != CMC_AXIS_Y)) return 0.0;
    int hinge = axisHingeByPin(box, line);
    if (hinge == 0) {
        const double dS = axisRef == CMC_AXIS_X ? std::fabs(line->y1) : std::fabs(line->x1);
        const double dE = axisRef == CMC_AXIS_X ? std::fabs(line->y2) : std::fabs(line->x2);
        hinge = dS <= dE ? 1 : -1;
    }
    const double dx = hinge > 0 ? line->x2 - line->x1 : line->x1 - line->x2;
    const double dy = hinge > 0 ? line->y2 - line->y1 : line->y1 - line->y2;
    if (std::hypot(dx, dy) < 1e-9) return 0.0;
    const double refX = axisRef == CMC_AXIS_X ? 1.0 : 0.0, refY = axisRef == CMC_AXIS_X ? 0.0 : 1.0;
    double deg = std::atan2(refX * dy - refY * dx, refX * dx + refY * dy) * 180.0 / M_PI;
    if (deg < 0.0) deg += 360.0;
    return deg;
}

static GeometricConstraint* findLineAngle(ShapeBox* box, const Shape* a, const Shape* b, CoincidentMasterCategory axisRef) {
    for (auto& gc : box->geometricConstraints) {
        if (gc.type != GC_ANGLE) continue;
        if (b ? ((gc.shape == a && gc.shapeB == b) || (gc.shape == b && gc.shapeB == a))
              : (gc.shape == a && !gc.shapeB && gc.axisRef == axisRef)) return &gc;
    }
    return nullptr;
}

static double wrap360(double d) {
    d = std::fmod(d, 360.0);
    if (d < 0.0) d += 360.0;
    return d >= 360.0 ? 0.0 : d;
}

// Yazılan sayının geometriye çevrilmesi — çizgi-çizgi ve çizgi-eksen için TEK kural (bkz. GeometricConstraint::angleView).
struct AngleTarget { double value; int view; };

// `current` = ölçülen ışınlar arası yönlü açı (0…360, saat yönünün tersi). `old` varsa yan ve yön ondan; yoksa `free` (eksen ya
// da köşe yapmayan çizgiler) ise az döndüren aday, köşede ışınlar arası (iç) açı.
static AngleTarget angleTarget(double typed, double current, const GeometricConstraint* old, bool oldReversed, bool free) {
    const auto target = [&](bool opposite, bool clockwise) {
        return wrap360((clockwise ? -typed : typed) + (opposite ? 180.0 : 0.0));
    };
    const auto turn = [&](bool opposite, bool clockwise) { return std::fabs(std::remainder(target(opposite, clockwise) - current, 360.0)); };
    const double curSigned = std::remainder(current, 360.0);
    // Aynı doğrultuda yön belirsiz; yuvarlama gürültüsü seçmesin → saat yönünün tersi.
    constexpr double kSideTolDeg = 1e-3;
    bool clockwise = curSigned < -kSideTolDeg && curSigned > -180.0 + kSideTolDeg, opposite = false;
    if (old) {
        double sweep = 0.0;
        float vx, vy, from, sw;
        if (old->angleView >= 0) sweep = ConstraintHitTester::angleDisplayValueDeg(*old) * ((old->angleView & 2) ? -1.0 : 1.0);
        else if (ConstraintHitTester::constraintAngleWedge(*old, vx, vy, from, sw)) sweep = sw * 180.0 / M_PI;
        else sweep = curSigned;
        clockwise = old->angleView >= 0 ? (old->angleView & 2) != 0 : sweep < 0.0;
        if (oldReversed) { sweep = -sweep; clockwise = !clockwise; }
        opposite = std::fabs(std::remainder(sweep - current, 360.0)) > 90.0;
    } else if (free && typed <= 180.0) {
        double best = turn(false, clockwise);
        const bool cw0 = clockwise;
        for (int k = 1; k < 4; ++k) {
            const bool o = (k & 1) != 0, c = (k & 2) ? !cw0 : cw0;
            if (turn(o, c) < best - 1e-6) { best = turn(o, c); opposite = o; clockwise = c; }
        }
    } else if (free) clockwise = false;
    return {target(opposite, clockwise), (opposite ? 1 : 0) | (clockwise ? 2 : 0)};
}

bool AngleConstraint::addAxisAngleFromUser(ShapeBox* box, Line* line, CoincidentMasterCategory axisRef, double typedDeg) {
    if (!box || !line) return false;
    if (typedDeg < 0.0 || typedDeg >= 360.0) return addAngleFromUser(box, line, nullptr, axisRef, typedDeg);   // reddeder
    const GeometricConstraint* old = findLineAngle(box, line, nullptr, axisRef);
    const AngleTarget t = angleTarget(typedDeg, old ? old->value : currentLineAxisAngleDeg(box, line, axisRef), old, false, true);
    if (!addAngleFromUser(box, line, nullptr, axisRef, t.value)) return false;
    if (auto* gc = findLineAngle(box, line, nullptr, axisRef)) gc->angleView = t.view;
    return true;
}

double AngleConstraint::proposedAngleDeg(ShapeBox* box, Line* a, Line* b, CoincidentMasterCategory axisRef) {
    if (!box || !a) return 0.0;
    if (const auto* old = findLineAngle(box, a, b, axisRef)) return ConstraintHitTester::angleDisplayValueDeg(*old);
    if (b) return displayLineLineAngleDeg(a, b);
    const double deg = std::fabs(std::remainder(currentLineAxisAngleDeg(box, a, axisRef), 360.0));
    return std::min(deg, 180.0 - deg);
}

double AngleConstraint::currentLineLineAngleDeg(const Line* a, const Line* b) {
    return (a && b) ? lineLineAngleFromEndsDeg(a, b, nearEnds(a, b)) : 0.0;
}

bool AngleConstraint::linesFormNoCorner(const Line* a, const Line* b) {
    if (!a || !b) return false;
    const double adx = a->x2 - a->x1, ady = a->y2 - a->y1;
    const double bdx = b->x2 - b->x1, bdy = b->y2 - b->y1;
    const double la = std::hypot(adx, ady), lb = std::hypot(bdx, bdy);
    const double denom = adx * bdy - ady * bdx;
    if (la * lb < 1e-12 || std::fabs(denom) <= 1e-9 * la * lb) return false;  // paralel
    const double ox = b->x1 - a->x1, oy = b->y1 - a->y1;
    const double t = (ox * bdy - oy * bdx) / denom;
    const double u = (ox * ady - oy * adx) / denom;
    // Kesişim bir çizginin içindeyse köşe yoktur (uçtaki birleşme sayılmaz).
    constexpr double kEndMargin = 1e-3;
    const auto inside = [](double p) { return p > kEndMargin && p < 1.0 - kEndMargin; };
    if (inside(t) || inside(u)) return true;
    // Dokunan köşede iki uzaklık da sıfır; Yuvarlat/Pah köşesinde teğet boyları eşit.
    const double da = std::min(std::fabs(t), std::fabs(t - 1.0)) * la;
    const double db = std::min(std::fabs(u), std::fabs(u - 1.0)) * lb;
    return std::fabs(da - db) > 1e-3 * (la + lb);
}

double AngleConstraint::displayLineLineAngleDeg(const Line* a, const Line* b) {
    const double current = currentLineLineAngleDeg(a, b);
    return (current > 90.0 && linesFormNoCorner(a, b)) ? 180.0 - current : current;
}

static std::string angleText(double deg) {
    char buf[32];
    snprintf(buf, sizeof buf, "%.*f", kDisplayDecimals, displayValue(deg));
    std::string s(buf);
    s.erase(s.find_last_not_of('0') + 1);
    if (!s.empty() && s.back() == '.') s.pop_back();
    return s;
}

// DÖNDÜR DİZİSİNİN ADIM AÇISI (26. teknik resim). Döndür her omurga çifti için ayrı bir açı kaydı
// kurar ve yalnız ilkini gösterir; o etiketi düzenlemek bütün dizinin adımını değiştirmeli. Aynı
// dizinin kayıtları: iki YARDIMCI çizgi arasında, aynı değerde, ve ya ortak bir omurgayı ya da
// omurga ucunun bağlandığı ortak bir gerçek şekli paylaşan açı kayıtları (geçişli).
// Dönüş: 0 = bu bir dizi adımı değil (olağan yol), 1 = uygulandı, -1 = reddedildi (her şey eski hâlinde).
static int editPolarStepAngle(ShapeBox* box, Shape* a, Shape* b, double valueDeg) {
    if (!a->isConstruction || !b->isConstruction) return 0;
    auto& gcs = box->geometricConstraints;
    int seed = -1;
    for (size_t i = 0; i < gcs.size(); ++i)
        if (gcs[i].type == GC_ANGLE && ((gcs[i].shape == a && gcs[i].shapeB == b) || (gcs[i].shape == b && gcs[i].shapeB == a))) seed = (int)i;
    if (seed < 0) return 0;
    const double oldValue = gcs[seed].value;
    auto attached = [&](Shape* line, std::set<Shape*>& out) {
        const int gi = box->findGroupFor(line, END_POINT);
        if (gi < 0) return;
        for (const auto& m : box->coincidentGroups[gi].members)
            if (m.first && !m.first->isConstruction) out.insert(m.first);
    };
    std::set<int> members{seed};
    std::set<Shape*> spines{a, b}, copies;
    attached(a, copies); attached(b, copies);
    for (bool grew = true; grew;) {
        grew = false;
        for (size_t i = 0; i < gcs.size(); ++i) {
            const auto& gc = gcs[i];
            if (members.count((int)i) || gc.type != GC_ANGLE || !gc.shape || !gc.shapeB) continue;
            if (!gc.shape->isConstruction || !gc.shapeB->isConstruction) continue;
            if (std::fabs(gc.value - oldValue) > 1e-4f) continue;
            std::set<Shape*> mine;
            attached(gc.shape, mine); attached(gc.shapeB, mine);
            bool linked = spines.count(gc.shape) || spines.count(gc.shapeB);
            for (Shape* s : mine) if (copies.count(s)) { linked = true; break; }
            if (!linked) continue;
            members.insert((int)i);
            spines.insert(gc.shape); spines.insert(gc.shapeB);
            copies.insert(mine.begin(), mine.end());
            grew = true;
        }
    }
    if (members.size() < 2) return 0;
    if (valueDeg <= 0.0 || valueDeg >= 360.0) return 0;

    // Kopyalar bir turu aşmamalı: adet = düzenlenen kaydın kendi omurga zincirindeki omurga sayısı.
    // (Kısıtlar bunu yakalamaz: 12 × 36° tutarlıdır ama dişler üst üste biner.)
    {
        std::set<Shape*> chain{a, b};
        for (bool grew = true; grew;) {
            grew = false;
            for (int i : members) {
                const auto& gc = gcs[i];
                if (chain.count(gc.shape) == chain.count(gc.shapeB)) continue;
                chain.insert(gc.shape); chain.insert(gc.shapeB);
                grew = true;
            }
        }
        if ((double)valueDeg * (double)chain.size() > 360.0 + 1e-3) {
            box->reportConstraintConflict(lang::isEnglish()
                ? "The array step angle cannot be " + angleText(valueDeg) + "°: " +
                  std::to_string(chain.size()) + " copies exceed one full turn."
                : "Dizinin adım açısı " + angleText(valueDeg) + "° yapılamıyor: " +
                  std::to_string(chain.size()) + " kopya bir turu aşıyor.");
            return -1;
        }
    }

    std::vector<Shape*> sub;
    ConstraintSolver::collectSubgraph(box, a, sub);
    const std::vector<double> before = ConstraintSolver::snapshotSubgraph(sub);
    const std::vector<GeometricConstraint> saved = gcs;
    // Kayıtlı değer 360 − açı biçiminde seçilmiş olabilir (pickLeastMotionValue): yön korunur.
    const double stored = oldValue > 180.0 ? 360.0 - valueDeg : valueDeg;
    for (int i : members) gcs[i].value = stored;
    bool consistent = false;
    box->pendingConstraintWarning.clear();
    const bool ok = ConstraintSolver::solveAndCommitOrReject(box, a, nullptr, false, NONE, "", nullptr, &consistent) && consistent;
    box->pendingConstraintWarning.clear();
    if (!ok) {
        gcs = saved;
        ConstraintSolver::restoreSubgraph(sub, before);
        box->reportConstraintConflict(lang::isEnglish()
                ? "The array step angle cannot be " + angleText(valueDeg) + "°; the copies conflict with other constraints."
                : "Dizinin adım açısı " + angleText(valueDeg) + "° yapılamıyor; kopyalar başka kısıtlamalarla çelişiyor.");
        return -1;
    }
    ConstraintSolver::settleAfterDimensionChange(box);
    return 1;
}

// Açı (çizgi–eksen ve çizgi–çizgi) büyük değişikliğinde adım büyüklüğü sınırı (derece): ≈ bir çeyrek turdan çok küçük, mekanizmada serbest uç bir adımda menteşeden
// 90°'den fazla dönmesin (dal atlaması). Değişiklik bu değerden küçükse tek seferlik çözüm yeterlidir.
static const double kAngleStepDeg = 15.0;

bool AngleConstraint::addAngleFromUser(ShapeBox* box, Shape* a, Shape* b, CoincidentMasterCategory axisRef, double valueDeg) {
    ConstraintSolver::FullyConstrainedFlagsDefer deferFlags(box);   // ara adımlarda gösterge yok, sonda bir kez
    if (box && a && b && a != b) {
        const int step = editPolarStepAngle(box, a, b, valueDeg);
        if (step != 0) return step > 0;
    }
    auto* la = dynamic_cast<Line*>(a);
    auto* lb = dynamic_cast<Line*>(b);
    // Çizgi–EKSEN açısında büyük değişiklik SÜREKLİ yoldan (küçük adımlarla) yapılır: tek seferlik çözüm, serbest uç
    // menteşeden bir çeyrek turdan fazla dönmesi gerektiğinde Newton'u başka bir DALA atlatabiliyordu (Whitworth: pim kulisin
    // ARKA yarısına oturuyor, 24 hedefin 8'i; 2026-11-20 — "çözücü büyük açı atlamalarında gerçek çözümü atlayabiliyordu").
    // Adımlı yaklaşma sürüklemeyi taklit eder: her adım sürekli dalı izler. Olmazsa (hedefe varılamıyor) sahne aynen geri
    // gelir ve eski TEK SEFERLİK deneme yapılır (davranış kaybı yok).
    if (box && la && !b && (axisRef == CMC_AXIS_X || axisRef == CMC_AXIS_Y) && valueDeg >= 0.0 && valueDeg < 360.0) {
        const double cur = currentLineAxisAngleDeg(box, la, axisRef);
        const double delta = std::remainder(valueDeg - cur, 360.0);   // en KISA dönüş
        if (std::fabs(delta) > kAngleStepDeg) {
            const double goal = cur + delta;
            auto stepAdd = [&](double v) {
                double w = std::fmod(v, 360.0); if (w < 0.0) w += 360.0;
                if (std::fabs(v - goal) < 1e-12) w = valueDeg;   // son adım: tam istenen değer
                return addAngle(box, a, nullptr, axisRef, w);
            };
            bool timedOut = false;
            if (DimensionalConstraints::stepToValue(box, a, nullptr, cur, goal, box->pendingConstraintWarning, stepAdd, &timedOut, kAngleStepDeg)) return true;
            box->pendingConstraintWarning.clear();
        }
    }
    if (!box || !la || !lb || a == b) {
        if (addAngle(box, a, b, axisRef, valueDeg)) return true;
        // Pahlı köşenin açısını dolaylı değiştiren düzenleme: pahlar gevşetilip yeniden denenir.
        const std::string failure = box ? box->pendingConstraintWarning : std::string();
        if (box && !failure.empty() && DimensionalConstraints::retryWithChamfersRelaxed(box, a, b,
                [&]() { return addAngle(box, a, b, axisRef, valueDeg); }))
            return true;
        if (box) {
            // Çizgi–EKSEN açısı çözücüye varıp reddedildiyse "çelişiyor" yanıltıcıdır: açının ölçüldüğü MENTEŞE ucu yalnız
            // eksene uzaklıkla seçilir (ConstraintResiduals.cpp), hedef büyük bir atlama ya da çizgi eksene paralelken
            // (iki uç eşit uzaklıkta) menteşe değişir ve aynı sayı 180° başka bir geometri demek olur. 2026-11-20 incelemesi
            // (docs/drawings d3 sonu): Whitworth krank açısı 180° → 181° bile reddediliyordu. Davranış DEĞİŞMEDİ, yalnız metin.
            const bool lineAxis = la && !b && (axisRef == CMC_AXIS_X || axisRef == CMC_AXIS_Y);
            box->pendingConstraintWarning = (lineAxis && !failure.empty())
                ? TR("Bu açıya tek adımda gidilemiyor: şekil hedeften çok uzak ya da açının ölçüldüğü uç (çizginin eksene yakın ucu) "
                  "değişiyor. Önce şekli hedefe yakın sürükleyip yeniden deneyin; olmazsa başka kısıtlamalarla çelişiyor olabilir, birini kaldırın.", "This angle cannot be reached in one step: the shape is too far from the target, or the end the angle is measured from (the line end nearest the axis) changes. Drag the shape closer to the target first and try again; otherwise it may conflict with other constraints — remove one.")
                : failure;
        }
        return false;
    }

    const GeometricConstraint* old = findLineAngle(box, a, b, axisRef);
    const bool noCorner = linesFormNoCorner(la, lb);
    // Ölçülen uçlar bütün düzenleme boyunca SABİT (adımlı yaklaşmada çizgi dönerken "yakın uç" değişir, anlam 180° kayardı).
    int ends = nearEnds(la, lb);
    if (old && old->angleEnds >= 0 && noCorner)
        ends = old->shape == a ? old->angleEnds : ((old->angleEnds & 1) << 1) | ((old->angleEnds & 2) >> 1);
    const double shown = proposedAngleDeg(box, la, lb, axisRef);
    if (valueDeg < 0.0 || valueDeg >= 360.0) return false;
    const double raw = signedAngleFromEndsDeg(la, lb, ends);
    const AngleTarget goal = angleTarget(valueDeg, raw, old, old && old->shape != a, noCorner);
    old = nullptr;   // aşağıdaki denemeler kısıt listesini yeniden kurar
    const double first = goal.value;
    const auto applied = [&](int view) {
        if (auto* gc = findLineAngle(box, a, b, axisRef)) gc->angleView = view;
        return true;
    };
    const double unwrapped = raw + std::remainder(first - raw, 360.0);   // en KISA dönüş
    const auto stepAdd = [&](double v) {
        // son adım: tam istenen değer
        return addAngle(box, a, b, axisRef, std::fabs(v - unwrapped) < 1e-12 ? first : wrap360(v), ends);
    };
    bool timedOut = false;
    // Büyük değişiklik (> kAngleStepDeg) önce SÜREKLİ yoldan: ince uyarlamalı yaklaşma. 2026-11-20 ölçümü (dört çubuk): iki ucu da
    // hareketli açıda (krank–biyel iletim açısı) tek seferlik çözüm 35 ulaşılabilir hedefin 24'ünü REDDEDİYOR (% 69) ve 2'sinde TERS
    // dala oturuyor; adımlı yaklaşma 35 / 35, 0 ters dal. Zemine bağlı açılarda sonuç aynı (zaten sürekli dal). Yaklaşma olmazsa
    // sahne aynen geri gelir ve eski yol (tek seferlik → pah gevşetme → eski adımlı) çalışır.
    if (std::fabs(unwrapped - raw) > kAngleStepDeg) {
        if (DimensionalConstraints::stepToValue(box, a, b, raw, unwrapped, box->pendingConstraintWarning, stepAdd, &timedOut, kAngleStepDeg)) return applied(goal.view);
        box->pendingConstraintWarning.clear();
        timedOut = false;
    }
    const auto addOnce = [&]() { return addAngle(box, a, b, axisRef, first, ends); };
    if (addOnce()) return applied(goal.view);
    const std::string failure = box->pendingConstraintWarning;
    // Köşe yapmayan çizgiler: öbür (bütünler) yan da yazılan sayıyı sağlar.
    if (noCorner && addAngle(box, a, b, axisRef, wrap360(first + 180.0), ends)) return applied(goal.view ^ 1);
    // Pahlı bir köşenin açısını DOLAYLI değiştiren düzenleme: önce UCUZ tek deneme, pahlar gevşetilmiş
    // (adımlı yaklaşmadan önce — bkz. DimensionalConstraints addWithContinuation).
    if (!failure.empty() && DimensionalConstraints::retryWithChamfersRelaxed(box, a, b, addOnce)) return applied(goal.view);
    box->pendingConstraintWarning = failure;

    // Tek çözümde yakınsamayan büyük değişiklik: adım adım.
    if (!failure.empty() && unwrapped != raw &&
        DimensionalConstraints::stepToValue(box, a, b, raw, unwrapped, failure, stepAdd, &timedOut)) return applied(goal.view);
    if (timedOut) return false;   // süre mesajı bildirildi

    // Pahlı bir köşenin açısını DOLAYLI değiştiren düzenleme (35. teknik resim: tabana göre bacak
    // açısı, üst köşede pah): pahlar kesme mesafesini koruyarak gevşetilip yeniden denenir
    // (kullanıcı kararı 2026-11-12). Pahın KENDİ köşesine açı verme yukarıdaki addAngle'da ayrı ele alınır.
    if (!failure.empty() && DimensionalConstraints::retryWithChamfersRelaxed(box, a, b, [&]() {
            if (addOnce()) return true;
            return !box->pendingConstraintWarning.empty() && unwrapped != raw &&
                   DimensionalConstraints::stepToValue(box, a, b, raw, unwrapped, box->pendingConstraintWarning, stepAdd);
        }))
        return applied(goal.view);

    const double otherSide = std::fabs(180.0 - shown);
    box->reportConstraintConflict(lang::isEnglish()
            ? angleText(valueDeg) + "° cannot be applied; currently " + angleText(shown) +
              "° (other side " + angleText(otherSide) + "°). Remove a constraint."
            : angleText(valueDeg) + "° verilemiyor; şu an " + angleText(shown) +
              "° (diğer yan " + angleText(otherSide) + "°). Bir kısıtı kaldırın.");
    return false;
}

bool AngleConstraint::addLineLineAngleDeferred(ShapeBox* box, Shape* a, Shape* b, double valueDeg) {
    auto* la = dynamic_cast<Line*>(a);
    auto* lb = dynamic_cast<Line*>(b);
    if (!box || !la || !lb || a == b) return false;
    if (valueDeg < 0.0 || valueDeg >= 360.0) return false;
    box->geometricConstraints.erase(
        std::remove_if(box->geometricConstraints.begin(), box->geometricConstraints.end(),
            [a, b](const GeometricConstraint& gc) {
                return gc.type == GC_ANGLE && ((gc.shape == a && gc.shapeB == b) || (gc.shape == b && gc.shapeB == a));
            }),
        box->geometricConstraints.end());
    double aDx, aDy, bDx, bDy;
    pivotAwayVector(la, lb, aDx, aDy);
    pivotAwayVector(lb, la, bDx, bDy);
    valueDeg = pickLeastMotionValue(aDx, aDy, bDx, bDy, valueDeg);
    box->geometricConstraints.push_back({GC_ANGLE, a, b, NONE, NONE, valueDeg, CMC_GRIP});
    box->geometricConstraints.back().angleEnds = nearEnds(la, lb);
    return true;
}

bool AngleConstraint::arcEndIsBound(const ShapeBox* box, const Shape* arc, ShapeType end) {
    if (!box || !arc) return false;
    for (const auto& g : box->coincidentGroups) {
        bool member = false;
        for (const auto& m : g.members) if (m.first == arc && m.second == end) { member = true; break; }
        if (member && (g.members.size() > 1 || g.pin != CMC_GRIP)) return true;
    }
    for (const auto& gc : box->geometricConstraints) {
        switch (gc.type) {
            case GC_POINT_ON_SHAPE:   // yalnız yayın UCU bir şeyin üzerindeyse; hedefi bu yay olan gövde bağı sayılmaz
            case GC_FIXED_POINT:
                if (gc.shape == arc && gc.gripA == end) return true;
                break;
            case GC_DISTANCE_H: case GC_DISTANCE_V: case GC_DISTANCE_DIRECT:
                if ((gc.shape == arc && gc.gripA == end) || (gc.shapeB == arc && gc.gripB == end)) return true;
                break;
            default: break;
        }
    }
    return false;
}

static constexpr double kArcSweepStepDeg = 10.0;
bool AngleConstraint::addAngle(ShapeBox* box, Shape* a, Shape* b, CoincidentMasterCategory axisRef, double valueDeg, int ends) {
    if (!box || a == nullptr) return false;
    box->pendingConstraintWarning.clear();

    if (b == nullptr && axisRef == CMC_GRIP) {
        Arc* arc = dynamic_cast<Arc*>(a);
        if (!arc || arc->body->is_fullCircle()) return false;
        if (valueDeg <= 0.0 || valueDeg >= 360.0) return false;
        // TUTARLILIK KAPISI (2026-12-21, kullanıcı telefonda buldu): bu yol sonucu koşulsuz kabul ediyordu. Merkezi orijinde, iki
        // ucu çizgilere bağlı yaya 20° verilince (R 20 → 83 gerekir) çözücü takılıyor, çizim 1.17 sapmayla bozuk ama YEŞİL kalıyordu.
        // Artık öbür ölçüler gibi: doğrudan deneme, olmazsa adımlı yaklaşma, o da olmazsa hiçbir şey değişmez.
        const std::string failure = TR("Bu açı ayarlanamıyor; başka kısıtlamalarla çelişiyor. Kısıtlamalardan birini kaldırın.", "This angle cannot be set; it conflicts with other constraints. Remove one of the constraints.");
        const auto once = [&](double deg) {
            ConstraintSolver::DimensionEditGuard guard(box, a);
            std::vector<GeometricConstraint> saved = box->geometricConstraints;
            box->geometricConstraints.erase(
                std::remove_if(box->geometricConstraints.begin(), box->geometricConstraints.end(),
                    [a](const GeometricConstraint& gc) {
                        return gc.type == GC_ANGLE && gc.shape == a && gc.shapeB == nullptr && gc.axisRef == CMC_GRIP;
                    }),
                box->geometricConstraints.end()
            );
            box->geometricConstraints.push_back({GC_ANGLE, a, nullptr, NONE, NONE, deg, CMC_GRIP});
            // Ön konumlama: bitiş ucu bağlı, başlangıç serbestse BİTİŞ yerinde kalır, başlangıç
            // yeni açıya gider (kullanıcı kararı 2026-12-07: eskiden hep başlangıç korunuyordu,
            // bitişe bağlı mekanizma ölçüyü karşılamak için dönüyordu — petrol pompasında krank
            // 58.2° → 69.5°). Diğer üç durumda (ikisi bağlı / ikisi serbest / yalnız başlangıç
            // bağlı) eski davranış: başlangıç korunur.
            if (!arcEndIsBound(box, arc, START_POINT) && arcEndIsBound(box, arc, END_POINT))
                arc->setSweepAngleKeepingEnd(deg * M_PI / 180.0);
            else
                arc->setSweepAngleKeepingStart(deg * M_PI / 180.0);
            arc->setupGPU();
            return guard.settleOrRestore(a, saved, failure);
        };
        ConstraintSolver::FullyConstrainedFlagsDefer deferFlags(box);
        const double from = arc->getSweepAngle() * 180.0 / M_PI;
        return once(valueDeg) || DimensionalConstraints::stepToValue(box, a, nullptr, from, valueDeg, failure, once, nullptr, kArcSweepStepDeg);
    }

    if (!dynamic_cast<Line*>(a)) return false;
    if (b != nullptr) {
        if (a == b || !dynamic_cast<Line*>(b)) return false;
    } else if (axisRef != CMC_AXIS_X && axisRef != CMC_AXIS_Y) {
        return false;
    }

    if (valueDeg < 0.0 || valueDeg >= 360.0) return false;
    ConstraintSolver::DimensionEditGuard guard(box, a, b);

    // Reddedilen bir DÜZENLEME eski ölçüyü YOK ETMEMELİ: aşağıdaki erase, aynı
    // hedefe ait mevcut kısıtlamayı (kullanıcı ölçüye çift dokunup yeni bir değer
    // girdiğinde) siler. Eskiden başarısızlıkta yalnızca YENİ eklenen pop_back
    // ediliyordu, silinen ESKİSİ geri gelmiyordu — yani geçersiz bir değer girmek
    // ölçüyü sessizce kaldırıyor, parça tam kısıtlılığını kaybediyordu
    // (2026-08-28, kaburgalı köşebent senaryosunda ölçüldü).
    std::vector<GeometricConstraint> savedConstraints = box->geometricConstraints;

    // ── PAHLI KÖŞEYE AÇI VERME (2026-09-01) ─────────────────────────────────
    // Pah, köşenin açısını (θ) KİLİTLER: bacaklarla pah kenarı arasına İKİ açı
    // kısıtı koyar (bkz. ChamferTool). Kullanıcı bundan sonra o köşeye kendi
    // açısını vermek isterse (uygulamanın eski, kullanıcı bildirimiyle gelen
    // akışı — bkz. test_angle_order_independent_after_chamfer) bu iki kısıt
    // ÇELİŞİR ve istek reddedilirdi. Çözüm: pahın KENDİ açılarını önce BIRAK,
    // kullanıcının açısını uygula, sonra pahın açısını YENİ θ'ya göre yeniden
    // türet (aşağıda). Kesme mesafesi `a` KORUNUR — kenarın boyu değişir, çünkü
    // "köşeden a kadar kes" tanımı θ'dan bağımsızdır.
    //
    // Yalnızca kullanıcı açıları için: `a`/`b`'den biri pah KENARIYSA bu zaten
    // pahın kendi çağrısıdır, dokunma (sonsuz döngü olurdu).
    Line* chamferOfCorner = nullptr;
    {
        auto* la1 = dynamic_cast<Line*>(a);
        auto* lb1 = dynamic_cast<Line*>(b);
        if (la1 && lb1 && !la1->isChamferEdge && !lb1->isChamferEdge) {
            chamferOfCorner = CornerArtifacts::findChamferLine(box, la1, lb1);
            if (chamferOfCorner) {
                box->geometricConstraints.erase(
                    std::remove_if(box->geometricConstraints.begin(), box->geometricConstraints.end(),
                        [chamferOfCorner](const GeometricConstraint& gc) {
                            return gc.type == GC_ANGLE &&
                                   (gc.shape == chamferOfCorner || gc.shapeB == chamferOfCorner);
                        }),
                    box->geometricConstraints.end());
            }
        }
    }

    if (!b) {
        // Eksende menteşe ucu: düzenlemede ESKİ ölçüyü sağlayan uç, yeni ölçüde eksene yakın (ya da çivili) uç.
        auto* la0 = static_cast<Line*>(a);
        const double dx = la0->x2 - la0->x1, dy = la0->y2 - la0->y1, base = axisRef == CMC_AXIS_X ? 0.0 : 90.0;
        const GeometricConstraint* old = findLineAngle(box, a, nullptr, axisRef);
        // Eksene paralel yeni çizgide iki uç eşit uzaklıkta: istenen yönle uyuşan uç (çözücünün eşitlik kuralı).
        const double off = axisRef == CMC_AXIS_X ? std::fabs(la0->y1) - std::fabs(la0->y2) : std::fabs(la0->x1) - std::fabs(la0->x2);
        const bool tie = axisHingeByPin(box, la0) == 0 && std::fabs(off) <= ConstraintSolver::kAxisHingeTieRatio * std::hypot(dx, dy);
        const double ray = (base + (old ? old->value : tie ? valueDeg : currentLineAxisAngleDeg(box, la0, axisRef))) * M_PI / 180.0;
        ends = dx * std::cos(ray) + dy * std::sin(ray) >= 0.0 ? 0 : 1;
    }
    box->geometricConstraints.erase(
        std::remove_if(box->geometricConstraints.begin(), box->geometricConstraints.end(),
            [a, b](const GeometricConstraint& gc) {
                if (gc.type != GC_ANGLE) return false;
                if (b != nullptr) return (gc.shape == a && gc.shapeB == b) || (gc.shape == b && gc.shapeB == a);
                return gc.shape == a && gc.shapeB == nullptr && gc.axisRef != CMC_GRIP;
            }),
        box->geometricConstraints.end()
    );
    // "b = rotate(a,+value)" ile "a = rotate(b,+value)" (yani hangi çizginin a/b
    // olarak seçildiği) GENELDE farklı hedeflerdir — value'nun kendisi sıraya
    // duyarlıdır. value ile (360-value) iki çizgi arasındaki açı YÖNSÜZ olduğundan
    // GEOMETRİK OLARAK AYNI şeyi temsil eder — hangisi az harekete mal oluyorsa o
    // seçilir. Bu, HANGİ ÇİZGİNİN H/V kilitli olduğundan BAĞIMSIZ uygulanır: "kim
    // sabit kalsın" seçimi (aşağıdaki H/V önceliği) dönüş MİKTARINI etkilemiyor
    // (rotationNeededForValue'nun kanıtladığı cebirsel özdeşlik) — yalnızca H/V
    // önceliğinin HANGİ tarafı sabit tuttuğunu belirliyor, value-flip bundan
    // TAMAMEN bağımsız, güvenle her zaman denenebilir. Yalnızca İKİSİ DE H/V
    // kilitliyse (açı zaten tamamen sabit, ±90/270 dışında hiçbir value zaten
    // kabul edilmez) flip bir şey DEĞİŞTİRMEZ ama ZARAR da VERMEZ — o yüzden ayrı
    // bir istisna bile gerekmiyor.
    if (b) {
        auto* la0 = dynamic_cast<Line*>(a);
        auto* lb0 = dynamic_cast<Line*>(b);
        if (la0 && lb0) {
            double aDx, aDy, bDx, bDy;
            if (ends < 0) {
                ends = nearEnds(la0, lb0);
                awayVector(la0, ends & 1, aDx, aDy);
                awayVector(lb0, ends & 2, bDx, bDy);
                valueDeg = pickLeastMotionValue(aDx, aDy, bDx, bDy, valueDeg);
            }
        }
    }
    box->geometricConstraints.push_back({GC_ANGLE, a, b, NONE, NONE, valueDeg, axisRef});
    box->geometricConstraints.back().angleEnds = ends;
    // b zaten kendi H/V kilidine sahipken a değilse GERÇEKTEN sabit olan b'yi dondur —
    // aksi halde formül a'yı (gerçekte serbest olan) sabit sanıp b'yi (gerçekte sabit
    // olan, H/V'ye aykırı bir yöne) döndürmeye çalışır, her zaman sahte bir çelişkiyle
    // reddedilir (kullanıcı hangi çizgiye önce dokunduğuna göre rastgele başarısız olurdu).
    // evalResiduals'taki (ConstraintResiduals.cpp) eşleşen mantıkla TUTARLI olmalı.
    // (Hangisinin sabit kalacağı seçimi dönüş MİKTARINI etkilemez — bkz.
    // rotationNeededForValue'nun yorumu — bu yüzden H/V dışında bir tercih YOK.)
    Shape* fixedShape = a;
    if (b) {
        bool aHV = box->hasGeometricConstraint(a, GC_HORIZONTAL) || box->hasGeometricConstraint(a, GC_VERTICAL);
        bool bHV = box->hasGeometricConstraint(b, GC_HORIZONTAL) || box->hasGeometricConstraint(b, GC_VERTICAL);
        if (bHV && !aHV) fixedShape = b;
    }
    if (!ConstraintSolver::solveAndCommitOrReject(box, a, b ? fixedShape : nullptr, b != nullptr, NONE,
            TR("Bu açı ayarlanamıyor; başka kısıtlamalarla çelişiyor. Kısıtlamalardan birini kaldırın.", "This angle cannot be set; it conflicts with other constraints. Remove one of the constraints."))) {
        box->geometricConstraints = std::move(savedConstraints);
        return false;
    }
    // Pahın açısını YENİ köşe açısına göre yeniden kur. θ artık kullanıcının
    // kısıtıyla sabit olduğu için TEK açı yeter: o, pah kenarını bacağa çivileyerek
    // pahı simetrik tutar.
    //
    // KENARIN BOYU DEĞİŞTİRİLMEZ — bilinçli. Kesme mesafesi `a`'yı korumak
    // (kenar = 2*a*cos φ ile kenarı yeniden ölçeklemek) DENENDİ: yeni bir çözüm
    // geçişi gerektiriyor ve o geçiş, konumu serbest olan H/V kilitli çizgiyi
    // gözle görülür biçimde ötelediği için uygulamanın eski, kullanıcı bildirimiyle
    // gelen "H kilitli çizgi HİÇ KIPIRDAMAMALI" invaryantını kırıyor
    // (test_angle_order_independent_after_chamfer_with_hv_lock). Bu yüzden kenarın
    // BOYU korunur; etiketteki `a` ve φ canlı geometriden yeniden okunur. Yani
    // köşenin açısını değiştirmek pahın kesme mesafesini de değiştirir
    // (ör. 90°→60° köşede 10x45° → 14.1x60°) — pahı yeniden vermek onu düzeltir.
    if (chamferOfCorner) {
        // φ, KORUNAN geometriden okunmaz — HESAPLANIR. Pahın açı kısıtları
        // kaldırılmış olarak θ değiştirildiğinde pah kenarı yalnızca uzunluk +
        // iki çakışıklıkla tutuluyor, yani çözücü onu çarpık (hatta ters yatmış)
        // bir konumda bırakabiliyor — ÖLÇÜLDÜ: 52.9°→75° değişiminde φ 134.7°
        // çıkıyor, yani kenar köşenin öteki tarafına düşüyor. Simetrik pahın
        // TANIMI φ = 90° - θ/2'dir; hedef budur ve `addAngle` kenarı oraya
        // DÖNDÜRÜR (bu ek çözüm geçişi yalnızca pah kenarını oynatır, ölçülen
        // etkisi H/V kilitli çizgilerin invaryantını kırmıyor).
        auto* la2 = dynamic_cast<Line*>(a);
        auto* lb2 = dynamic_cast<Line*>(b);
        if (la2 && lb2) {
            double tAx, tAy, tBx, tBy;
            pivotAwayVector(la2, lb2, tAx, tAy);
            pivotAwayVector(lb2, la2, tBx, tBy);
            double lenA2 = std::sqrt(tAx*tAx + tAy*tAy), lenB2 = std::sqrt(tBx*tBx + tBy*tBy);
            if (lenA2 > 1e-9 && lenB2 > 1e-9) {
                double cosT = (tAx*tBx + tAy*tBy) / (lenA2 * lenB2);
                if (cosT > 1.0) cosT = 1.0; if (cosT < -1.0) cosT = -1.0;
                double thetaDeg = std::acos(cosT) * 180.0 / M_PI;
                double phiTarget = (90.0 - thetaDeg * 0.5);
                if (phiTarget > 0.5 && phiTarget < 89.5) {
                    // Pahın açısı HANGİ bacağa bağlanacak? H/V kilitli olan varsa O —
                    // `addAngle` içindeki fixedShape kuralı gerçekten sabit olan tarafı
                    // dondurabilsin diye. Kullanıcının SEÇİM SIRASINA göre `a`'yı
                    // kullanmak sonucu sıraya BAĞIMLI yapıyordu (ölçüldü: v önce
                    // seçilince yatay çizgi 4.55 birim ötelenip
                    // test_angle_order_independent_after_chamfer_with_hv_lock'u kırıyordu).
                    Shape* legForAngle = a;
                    bool aHV2 = box->hasGeometricConstraint(a, GC_HORIZONTAL) ||
                                box->hasGeometricConstraint(a, GC_VERTICAL);
                    bool bHV2 = box->hasGeometricConstraint(b, GC_HORIZONTAL) ||
                                box->hasGeometricConstraint(b, GC_VERTICAL);
                    if (bHV2 && !aHV2) legForAngle = b;
                    if (!addAngle(box, legForAngle, chamferOfCorner, CMC_GRIP, 180.0 - phiTarget))
                        box->pendingConstraintWarning.clear();
                }
            }
        }
    }
    return guard.settleOrRestore(a, savedConstraints,
        TR("Bu açı ayarlanamıyor; başka kısıtlamalarla çelişiyor. Kısıtlamalardan birini kaldırın.", "This angle cannot be set; it conflicts with other constraints. Remove one of the constraints."));
}

