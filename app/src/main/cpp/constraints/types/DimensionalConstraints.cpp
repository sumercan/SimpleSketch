#include "DimensionalConstraints.h"
#include "../../storage/ShapeRepository.h"
#include <vector>
#include "GeometricConstraints.h"
#include "AngleConstraint.h"
#include "CoincidentConstraint.h"
#include "../solver/ConstraintSolver.h"
#include "../../ShapeBox.h"
#include "../../editing/CornerArtifacts.h"
#include "../../primitives/Arc.h"
#include "../../primitives/Line.h"
#include <unordered_map>
#include <algorithm>
#include <array>
#include <map>
#include <chrono>
#include <cmath>
#include <string>
#include "../../utils/DisplayFormat.h"
#include "../../utils/Lang.h"

namespace {

// VAR OLAN bir ölçünün değeri değiştirilirken büyük bir adım tek çözümde yakınsamayabilir ve
// çözümü olan istek "çelişiyor" diye reddedilirdi (2026-11-08, üç kollu flanş: kol mesafesi
// 30 → 33 reddediliyor, 0.5'lik adımlarla 36'ya gidiliyordu). Doğrudan deneme tutmazsa eski
// değerden yeniye uyarlamalı adımlarla gidilir; hedefe varılamazsa HİÇBİR şey değişmez.
const int kMaxContinuationAttempts = 40;
const double kMinContinuationStepRatio = 1.0 / 64.0;
const double kEditCollapseRatio = 1e-3;   // adımlı yarıçap düzenlemesinde başka bir daire başlangıcının bu oranının altına inemez
const double kLimitStep = 1e-4;   // sınır ararken en küçük adım (mm). 5e-4 yetmiyordu: 14.4605'te durup 14.46 yerine 14.47 öneriyordu
const double kLimitProbe = 5e-4;  // "ters yönde oynuyor mu" yoklamasının en küçük adımı
static const char* radiusConflictMsg() { return
    TR("Bu şeklin yarıçapı ayarlanamıyor; başka kısıtlamalarla çelişiyor. Kısıtlamalardan birini kaldırın.", "The radius of this shape cannot be set; it conflicts with other constraints. Remove one of the constraints."); }
static const char* continuationTimeoutMsg() { return
    TR("Bu değişiklik tek seferde hesaplanamadı. Değeri daha küçük adımlarla değiştirin.", "This change could not be computed in one step. Change the value in smaller steps."); }

template <class Pred, class Add>
bool addWithContinuationOnce(ShapeBox* box, Shape* a, Shape* b, double value, Pred isSameDimension, Add add,
                             const double* measured, double* outLimit) {
    // measured: ölçü henüz yoksa adımlı yaklaşmanın başlayacağı şu anki değer (verilmezse yeni ölçü adımlanmaz).
    bool hadOld = measured != nullptr;
    double oldValue = measured ? *measured : 0.0;
    for (const auto& gc : box->geometricConstraints) {
        if (isSameDimension(gc)) { hadOld = true; oldValue = gc.value; break; }
    }
    if (add(value)) return true;
    const std::string failure = box->pendingConstraintWarning;
    // Boş uyarı: giriş daha çözücüye varmadan reddedildi (geçersiz değer, uygunsuz şekil).
    if (!hadOld || failure.empty() || oldValue == value) return false;

    // Pahlı köşenin açısını dolaylı değiştiren düzenleme (35. teknik resim): önce UCUZ tek deneme,
    // pahlar gevşetilmiş. Adımlı yaklaşmadan ÖNCE — pah kilitliyken o yol zaten başaramıyor ve süre
    // tavanını tüketiyordu (-O2'de 0.8 sn, ASan'da tavan aşılıp gevşetme hiç denenmiyordu).
    if (DimensionalConstraints::retryWithChamfersRelaxed(box, a, b, [&]() { return add(value); })) return true;
    box->pendingConstraintWarning = failure;

    bool timedOut = false;
    if (DimensionalConstraints::stepToValue(box, a, b, oldValue, value, failure, add, &timedOut, 0.0, outLimit)) return true;
    if (timedOut) return false;
    // Pahlı köşenin açısını dolaylı değiştiren düzenleme (ör. tabana göre bacak açısı): pahlar
    // gevşetilip yeniden denenir (35. teknik resim).
    const std::string firstFailure = box->pendingConstraintWarning;
    if (DimensionalConstraints::retryWithChamfersRelaxed(box, a, b, [&]() {
            if (add(value)) return true;
            return !box->pendingConstraintWarning.empty() &&
                   DimensionalConstraints::stepToValue(box, a, b, oldValue, value, box->pendingConstraintWarning, add);
        }))
        return true;
    box->pendingConstraintWarning = firstFailure;
    return false;
}

// Ölçünün SON ret kararı (2026-12-04, metamorfik tohum 102; kullanıcı kararı "reddi merkezi Jacobian'la yeniden dene"):
// çözücü reddettiyse DOĞRUDAN deneme bir kez MERKEZİ Jacobian'la tekrarlanır. Ölçüldü: Dizi kopyalı pahlı profilde bir uca X
// eksenine Mesafe A'da "çelişiyor", aynada kabul; merkezi farkla ikisi de kabul. Bütün dizi (pah gevşetme, adımlı yaklaşma)
// TEKRARLANMAZ: adımlı yaklaşmanın 2 sn bütçesi gerçek çelişkide arayüzü iki katı bekletirdi. Gerekçe ve neden yalnız son
// kararda: ConstraintSolver::CentralJacobianScope. Süre aşımı ve giriş reddi (boş uyarı) yeniden denenmez. Ret olan her yol
// geometriyi kendisi geri yüklüyor; ikinci deneme de olmazsa ilk ret mesajı kalır.
template <class Pred, class Add>
bool addWithContinuation(ShapeBox* box, Shape* a, Shape* b, double value, Pred isSameDimension, Add add,
                         const double* measured = nullptr, double* outLimit = nullptr) {
    ConstraintSolver::FullyConstrainedFlagsDefer deferFlags(box);   // ara adımlarda gösterge yok, sonda bir kez
    if (addWithContinuationOnce(box, a, b, value, isSameDimension, add, measured, outLimit)) return true;
    const std::string failure = box->pendingConstraintWarning;
    if (failure.empty() || failure == continuationTimeoutMsg() || ConstraintSolver::sCentralJacobianDepth > 0) return false;
    box->pendingConstraintWarning.clear();
    bool ok;
    { ConstraintSolver::CentralJacobianScope central; ok = add(value); }
    if (!ok) box->pendingConstraintWarning = failure;
    return ok;
}

}  // namespace

bool DimensionalConstraints::retryWithChamfersRelaxed(ShapeBox* box, Shape* a, Shape* b,
                                                      const std::function<bool()>& attempt) {
    static thread_local bool busy = false;   // yeniden kurulum çağrıları buraya geri dönmesin
    if (!box || !a || busy || box->chamferCutRelax) return false;
    std::vector<Shape*> sub;
    ConstraintSolver::collectSubgraph(box, a, sub);
    if (b && std::find(sub.begin(), sub.end(), b) == sub.end()) {
        std::vector<Shape*> other;
        ConstraintSolver::collectSubgraph(box, b, other);
        sub.insert(sub.end(), other.begin(), other.end());
    }
    // Alt-graftaki pahlar ve kesme mesafeleri (işlem ÖNCESİ geometriden).
    std::unordered_map<const Shape*, double> cut;
    for (Shape* s : sub) {
        auto* l = dynamic_cast<Line*>(s);
        if (!l || !l->isChamferEdge) continue;
        double dist = 0.0f, phi = 0.0;
        if (CornerArtifacts::chamferDisplay(box, l, dist, phi) && dist > 0.0) cut[l] = dist;
    }
    if (cut.empty()) return false;
    busy = true;
    const std::vector<double> before = ConstraintSolver::snapshotSubgraph(sub);
    const std::vector<GeometricConstraint> saved = box->geometricConstraints;
    std::vector<int> rootSides;   // eklem tarafı hafızası da geri yüklenir (bkz. DimensionEditGuard::restoreRootSides)
    for (const CoincidentGroup& g : box->coincidentGroups) rootSides.push_back(g.rootSide);
    // Son kapı için işlem ÖNCESİ tutarlılık ve ölçek (DimensionEditGuard ile aynı ölçüt; önceden tutarsız alt-graf muaf).
    const bool preConsistent = ConstraintSolver::isSubgraphConsistent(box, a) && (!b || ConstraintSolver::isSubgraphConsistent(box, b));
    const ConstraintSolver::ConsistencyScale preA = ConstraintSolver::subgraphScale(box, a);
    const ConstraintSolver::ConsistencyScale preB = b ? ConstraintSolver::subgraphScale(box, b) : preA;
    box->pendingConstraintWarning.clear();
    box->chamferCutRelax = &cut;
    const bool ok = attempt();
    box->chamferCutRelax = nullptr;
    bool rebuilt = ok;
    if (ok) {
        // Pahın boy + açı DEĞERLERİ yeni köşeden yazılır — ÇÖZÜM ÇALIŞTIRMADAN: geometri zaten
        // doğru (kesme mesafesi korundu). İlk sürüm açıları silip addLength/addAngle ile yeniden
        // ÇÖZÜYORDU; aradaki çözümde pah kenarı serbest kalıp kayıyor, açılar kaymış geometriden
        // hesaplanıyordu (ölçüldü: kesme 3 / 3 yerine 1.0 / 4.8). Açı değerinin yön kuralını
        // addLineLineAngleDeferred seçer (ChamferTool'un addAngle(bacak, pah, 180 − φ) çağrısıyla aynı).
        for (const auto& kv : cut) {
            auto* ch = dynamic_cast<Line*>(const_cast<Shape*>(kv.first));
            double dist = 0.0f, phi = 0.0;
            if (!CornerArtifacts::chamferDisplay(box, ch, dist, phi)) { rebuilt = false; break; }
            const double len = (double)std::hypot(ch->x2 - ch->x1, ch->y2 - ch->y1);
            std::vector<Shape*> legs;
            for (auto& gc : box->geometricConstraints) {
                if (gc.type == GC_LENGTH && gc.shape == ch) gc.value = len;
                if (gc.type == GC_ANGLE && (gc.shape == ch || gc.shapeB == ch)) legs.push_back(gc.shape == ch ? gc.shapeB : gc.shape);
            }
            for (Shape* leg : legs) rebuilt = rebuilt && AngleConstraint::addLineLineAngleDeferred(box, leg, ch, 180.0 - phi);
        }
    }
    // SON KAPI (2026-12-02, metamorfik tohum 66): deneme gevşetilmiş modelde (pah = kesme mesafesi) tutarlı çıktı diye
    // kabul ediliyordu; pah değerleri yeniden yazıldıktan sonra GERÇEK kısıtlarla tutarlılık hiç sınanmıyordu. Döndürülmüş
    // bağlı kopyalı tam kısıtlı profilde Yarıçap düzenlemesi artık oranı 1.6e-2 (sınır 1e-6) ile KABUL ediliyordu: sabit nokta
    // kaymış, yarıçap hedefte değil, aynalı sahne 5–9 birim farklı. Kısıt yollarının ilkesi: tutarsızsa commit etme.
    if (rebuilt) {
        ConstraintSolver::settleAfterDimensionChange(box);
        if (preConsistent && !(ConstraintSolver::isSubgraphConsistentAtScale(box, a, preA) &&
                               (!b || ConstraintSolver::isSubgraphConsistentAtScale(box, b, preB))))
            rebuilt = false;
    }
    if (!rebuilt) {
        ConstraintSolver::restoreSubgraph(sub, before);
        box->geometricConstraints = saved;
        if (rootSides.size() == box->coincidentGroups.size())
            for (size_t i = 0; i < rootSides.size(); ++i) box->coincidentGroups[i].rootSide = rootSides[i];
        ConstraintSolver::updateFullyConstrainedFlags(box);
        box->gpuDataDirty = true;
        busy = false;
        return false;
    }
    box->pendingConstraintWarning.clear();
    busy = false;
    return true;
}

int DimensionalConstraints::continuationBudgetMs = 2000;

bool DimensionalConstraints::stepToValue(ShapeBox* box, Shape* a, Shape* b, double from, double to,
                                         const std::string& failure, const std::function<bool(double)>& add,
                                         bool* outTimedOut, double maxStep, double* outLimit) {
    std::vector<GeometricConstraint> saved = box->geometricConstraints;
    ConstraintSolver::DimensionEditGuard guard(box, a, b);
    const double target = to, total = std::fabs(target - from);
    double current = from, step = (target - from) / 4.0;
    const auto clampStep = [&](double st) { return (maxStep > 0.0 && std::fabs(st) > maxStep) ? std::copysign(maxStep, st) : st; };
    step = clampStep(step);
    // Çözüm sahne kilidi altında çalışır ve arayüzü bekletir: çözümsüz bir istekte denemeler
    // süre sınırıyla kesilmezse uygulama "yanıt vermiyor" durumuna düşer (emülatörde ölçüldü).
    const auto start = std::chrono::steady_clock::now();
    bool timedOut = false, limitExists = false;
    // Çizimin tutarlılık payının (1e-6 × açıklık) belirgin üstünde kalmalı: yoksa kilitli bir yarıçap "oynuyor" görünür.
    const double probeStep = outLimit ? std::max(kLimitProbe, 3e-6 * ConstraintSolver::subgraphScale(box, a).span) : 0.0;
    // maxStep verilmişse (mekanizma açısı, 2026-11-20 ölçümü: dört çubuk iletim açısı): ince adımlar GEREKİR — 40 deneme ve
    // "toplamın 1/64'ü" alt sınırı 35 ulaşılabilir hedefin 24'ünü reddettiriyordu; deneme sayısını süre bütçesi (2 sn) sınırlar,
    // alt sınır maxStep / 64.
    const int maxAttempts = maxStep > 0.0 ? 4000 : outLimit ? 2 * kMaxContinuationAttempts : kMaxContinuationAttempts;
    double minStep = maxStep > 0.0 ? maxStep / 64.0 : total * kMinContinuationStepRatio;
    for (int attempt = 0; ; ++attempt) {
        if (attempt >= maxAttempts) { timedOut = outLimit != nullptr; break; }   // sınır aranırken yarıda kaldı: kesin değil
        const auto elapsed = std::chrono::steady_clock::now() - start;
        if (std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count() >=
            DimensionalConstraints::continuationBudgetMs) {
            timedOut = true;
            break;
        }
        const bool last = std::fabs(target - current) <= std::fabs(step);
        const double next = last ? target : current + step;
        if (add(next)) {
            if (last) { box->pendingConstraintWarning.clear(); return true; }
            current = next;
            step = clampStep(step * 1.5);
        } else {
            step *= 0.5;
            if (std::fabs(step) >= minStep) continue;
            if (!outLimit || limitExists) break;
            // Sınır aranıyor. Hiç ilerlenemediyse önce ters yön denenir: orada da oynamıyorsa değer kilitlidir, sınır yoktur.
            // Sınırın dibinde (çift kök) yalnız çok küçük adım tutar, bu yüzden yoklama küçülerek yinelenir.
            bool moves = current != from;
            if (!moves) {
                std::vector<GeometricConstraint> atStart = box->geometricConstraints;
                ConstraintSolver::DimensionEditGuard probe(box, a, b);
                for (double back = std::max(std::fabs(step), 16.0 * probeStep); !moves && back >= probeStep; back *= 0.5)
                    moves = add(from - std::copysign(back, step));
                if (moves) probe.restoreAndReport(atStart, failure);
            }
            if (!moves) break;
            limitExists = true;
            minStep = kLimitStep;
        }
    }
    guard.restoreAndReport(saved, timedOut ? continuationTimeoutMsg() : failure);
    if (outTimedOut) *outTimedOut = timedOut;
    if (outLimit && (timedOut ? current != from : limitExists)) *outLimit = current;
    return false;
}

bool DimensionalConstraints::addLength(ShapeBox* box, Shape* line, double value) {
    if (!box || !line) return false;
    return addWithContinuation(box, line, nullptr, value,
        [line](const GeometricConstraint& gc) { return gc.type == GC_LENGTH && gc.shape == line; },
        [&](double v) { return addLengthOnce(box, line, v); });
}

bool DimensionalConstraints::addRadius(ShapeBox* box, Shape* circleShape, double value) {
    if (!box || !circleShape) return false;
    double cx, cy, now = 0.0, limit = 0.0;
    const bool known = GeometricConstraints::getCircleData(circleShape, cx, cy, now);
    // YOK OLAN DAİRE: çözücünün çöküş kapısı (kCollapseFloorRatio) her adımı KENDİ başlangıcıyla kıyaslar; sınırı arayan ince
    // adımlar onu azar azar aşıp planeti sıfıra indiriyordu (güneş R20 → 40, çember R40). Burada ölçüt düzenlemenin başıdır.
    std::vector<std::pair<Shape*, double>> others;
    std::vector<Shape*> sub;
    ConstraintSolver::collectSubgraph(box, circleShape, sub);
    for (Shape* s : sub) {
        double r;
        if (s != circleShape && !isRadiusLocked(box, s) && GeometricConstraints::getCircleData(s, cx, cy, r)) others.push_back({s, r});
    }
    // TERS DÖNEN YAY (2026-12-21): çok büyük yarıçapta (R20 → 2515) açıklık alt sınıra (kMinArcSweep) dayanınca çözücü yayın
    // tümleyenine (1° → 357°) atlıyor, çizgiler merkezin öbür yanına geçiyordu. Tek adımda yarım turdan çok değişen açıklık
    // başka bir daldır: adım reddedilir, adımlı yaklaşma sürekli yoldan gider ya da sınırı söyler.
    std::vector<Arc*> arcs;
    for (Shape* s : sub) if (auto* arc = dynamic_cast<Arc*>(s)) if (!arc->isWholeCircle()) arcs.push_back(arc);
    const auto addStep = [&](double v) {
        if (others.empty() && arcs.empty()) return addRadiusOnce(box, circleShape, v);
        ConstraintSolver::DimensionEditGuard guard(box, circleShape);
        std::vector<GeometricConstraint> saved = box->geometricConstraints;
        std::vector<double> sweeps;
        for (Arc* arc : arcs) sweeps.push_back(arc->getSweepAngle());
        if (!addRadiusOnce(box, circleShape, v)) return false;
        for (size_t i = 0; i < arcs.size(); ++i)
            if (std::fabs(arcs[i]->getSweepAngle() - sweeps[i]) > M_PI) {
                guard.restoreAndReport(saved, radiusConflictMsg());
                return false;
            }
        for (const auto& o : others) {
            double r;
            if (GeometricConstraints::getCircleData(o.first, cx, cy, r) && r < kEditCollapseRatio * o.second) {
                guard.restoreAndReport(saved, radiusConflictMsg());
                return false;
            }
        }
        return true;
    };
    if (addWithContinuation(box, circleShape, nullptr, value,
            [circleShape](const GeometricConstraint& gc) { return gc.type == GC_RADIUS && gc.shape == circleShape; },
            addStep, known ? &now : nullptr, &limit)) return true;
    // Ret, ama yarıçap bir yere kadar değişebiliyor: "çelişiyor" yerine girilebilecek sınır söylenir (kullanıcı 2026-12-20:
    // "başkaları ölçüyü silip yeniden vermeyi bilmeyebilir"). Ulaşılan yana yuvarlanır ki yazılan değer kabul edilsin.
    if (limit > 0.0 && !box->pendingConstraintWarning.empty()) {
        const bool lower = value < limit;
        const double unit = limit < 1.0 ? 1000.0 : 100.0;
        const double shown = (lower ? std::ceil(limit * unit - 1e-6) : std::floor(limit * unit + 1e-6)) / unit;
        char num[64];
        std::snprintf(num, sizeof num, "%.*f", limit < 1.0 ? kDisplayDecimals : 2, shown);
        const std::string n = num;
        // Süre sınır kesinleşmeden dolduysa "en az / en çok" denemez; yalnız varılan değer söylenir.
        // KISA tut: Android bildirimi (toast) iki satırda kesiyor, uzun metinde sayının arkası görünmüyordu (emülatör, 2026-12-21).
        if (box->pendingConstraintWarning == continuationTimeoutMsg())
            box->pendingConstraintWarning = TR("Tek seferde hesaplanamadı. Önce ", "Too far for one step. Enter ") + n + TR(" girin, sonra devam edin.", " first, then continue.");
        else if (lower)
            box->pendingConstraintWarning = TR("Bu çizimde yarıçap en az ", "The smallest radius possible in this drawing is ") + n + TR(" olabilir.", ".");
        else
            box->pendingConstraintWarning = TR("Bu çizimde yarıçap en çok ", "The largest radius possible in this drawing is ") + n + TR(" olabilir.", ".");
    }
    return false;
}

bool DimensionalConstraints::addEllipseAxis(ShapeBox* box, Shape* ellipse, ShapeType axis, double value) {
    if (!box || !ellipse) return false;
    return addWithContinuation(box, ellipse, nullptr, value,
        [ellipse, axis](const GeometricConstraint& gc) {
            return gc.type == GC_RADIUS && gc.shape == ellipse && gc.gripA == axis;
        },
        [&](double v) { return addEllipseAxisOnce(box, ellipse, axis, v); });
}

bool DimensionalConstraints::addDistance(ShapeBox* box, Shape* a, ShapeType gripA, Shape* b, ShapeType gripB,
                                         GeometricConstraintType distType, double value,
                                         CoincidentMasterCategory axisRef) {
    if (!box || !a) return false;
    return addWithContinuation(box, a, b, value,
        [=](const GeometricConstraint& gc) {
            if (gc.type != distType) return false;
            const bool direct = gc.shape == a && gc.gripA == gripA && gc.shapeB == b && gc.gripB == gripB;
            const bool swapped = gc.shape == b && gc.gripA == gripB && gc.shapeB == a && gc.gripB == gripA;
            return (direct || swapped) && gc.axisRef == axisRef;
        },
        [&](double v) { return addDistanceOnce(box, a, gripA, b, gripB, distType, v, axisRef); });
}

bool DimensionalConstraints::isRadiusLocked(const ShapeBox* box, Shape* shape) {
    if (!box || !shape) return false;
    for (const auto& gc : box->geometricConstraints) {
        if (gc.type == GC_RADIUS && gc.shape == shape) return true;
    }
    return false;
}

// UZUNLUK DÜZENLEMESİNDE BAŞLANGIÇ TAHMİNİ (2026-11-17, 52. teknik resim): çizginin TEK ucu hiçbir kısıta (çakışıklık
// grubu, uca bağlı ölçü / simetri / sabit nokta / nokta-şekil-üzerinde) değmiyorsa, çözmeden önce o uç doğrultu boyunca
// yeni boya taşınır. Ölçüldü: makaralı kam iticisi (alt ucu makara merkezinde, üst ucu boşta) 30 → 40'ta uzamanın 1.3'ü
// alt uca gidiyor, bütün mekanizma 7.4° dönüyordu. Yalnız başlangıç tahmini — neyin mümkün olduğunu değiştirmez.
static bool lineEndIsFree(const ShapeBox* box, const Shape* line, ShapeType end) {
    for (const auto& g : box->coincidentGroups)
        for (const auto& m : g.members) if (m.first == line && m.second == end) return false;
    for (const auto& gc : box->geometricConstraints) {
        if (gc.shape == line && gc.gripA == end) return false;
        if (gc.shapeB == line && gc.gripB == end) return false;
    }
    return true;
}
static void preStretchFreeEnd(ShapeBox* box, Line* l, double value) {
    const bool sFree = lineEndIsFree(box, l, START_POINT), eFree = lineEndIsFree(box, l, END_POINT);
    if (sFree == eFree) return;   // ikisi de boşta (serbest çizgi) ya da ikisi de bağlı: çözücüye bırak
    const double dx = l->x2 - l->x1, dy = l->y2 - l->y1, L = std::hypot(dx, dy);
    if (L < 1e-9) return;
    const double ux = dx / L, uy = dy / L;
    if (eFree) l->updateFromGrip(END_POINT, l->x1 + value * ux, l->y1 + value * uy, 0.0, 0.0);
    else       l->updateFromGrip(START_POINT, l->x2 - value * ux, l->y2 - value * uy, 0.0, 0.0);
}

// K2 — ÖLÇÜDE ORTADAN SİMETRİK (kullanıcı kararı 2026-11-29). Eksik kısıtlı bir çizgiye Uzunluk verince hangi ucun oynayacağı
// LM çapa ağırlığının (kAnchorWeightRatio × JᵀJ köşegeni) köşe topolojisine göre dağılımına bağlıydı: serbest dikdörtgenin üst
// kenarı 40 → 28.8 olunca sağ kenar 10.83, sol 0.37 kayıyordu (metamorfik test: aynada tersi). Artık ilk deneme iki grip'in ORTA
// NOKTASI yerinde (ShapeBox::dimensionMidpointPin, iki sert satır) çözülür; tutarlı çözüm varsa o alınır. Yoksa (ör. bir uç
// sabit, ya da tam kısıtlı) alt-graf geri yüklenir ve çağıran eski yolu AYNEN koşturur. Tek ucu boşta çizgi bu yola girmez:
// orada bağlı uç yerinde kalır (preStretchFreeEnd). Tam kısıtlı şekilde deneme yapılmaz (sonuç zaten tek, ek maliyet olmasın).
static bool solveWithMidpointPinned(ShapeBox* box, Shape* anchor, Shape* a, ShapeType ga, Shape* b, ShapeType gb,
                                    const std::function<void(double mx, double my)>& preMove) {
    if (!box || !anchor || anchor->isFullyConstrained || box->chamferCutRelax) return false;
    double ax, ay, bx, by;
    if (!box->getGripPosition(a, ga, ax, ay) || !box->getGripPosition(b, gb, bx, by)) return false;
    std::vector<Shape*> sub;
    ConstraintSolver::collectSubgraph(box, a, sub);
    if (b != a && std::find(sub.begin(), sub.end(), b) == sub.end()) {
        std::vector<Shape*> other;
        ConstraintSolver::collectSubgraph(box, b, other);
        sub.insert(sub.end(), other.begin(), other.end());
    }
    const std::vector<double> before = ConstraintSolver::snapshotSubgraph(sub);
    const double mx = 0.5 * (ax + bx), my = 0.5 * (ay + by);
    if (preMove) preMove(mx, my);
    const ShapeBox::DimensionMidpointPin pin{a, ga, b, gb, mx, my};
    box->dimensionMidpointPin = &pin;
    const bool ok = ConstraintSolver::solveConsistentOrReject(box, anchor, nullptr, false, NONE, "");
    box->dimensionMidpointPin = nullptr;
    if (ok) { box->pendingConstraintWarning.clear(); return true; }
    ConstraintSolver::restoreSubgraph(sub, before);
    box->pendingConstraintWarning.clear();
    return false;
}

// ÖLÇÜSÜZ KOMŞU BOYUN KAYMASI (2026-12-26): başlangıç tahmini yalnız ölçülen çizgiyi oynatınca dikdörtgenin yan kenarları EĞİK
// başlıyor, çözücü onları doğrulturken ölçüsüz Boy'u uzatıyordu (101.852 → 50: +0.0064; 50 ↔ 100 arası 200 değişiklikte +0.74).
// Uçların kayması eklemlerden ve Yatay / Dikey çizgilerden komşulara taşınır: dik parça eğilmeden, çözüme oturmuş başlar.
// Yalnız başlangıç tahminidir. Çizgi olmayan üyeye, Sabit Nokta'ya ya da çelişen kaymaya rastlarsa ya da taşınacak
// Yatay / Dikey komşu yoksa hiçbir komşu oynatılmaz (eğik mekanizmalarda tahmin eskisi gibi kalır).
static void carryAxisNeighbours(ShapeBox* box, Line* line, const double (&move)[2][2]) {
    using Key = std::pair<Line*, int>;                        // çizgi + kanal (0 x1, 1 y1, 2 x2, 3 y2)
    std::map<Key, double> shift;
    std::vector<Key> queue;
    bool clean = true, carried = false;
    const auto put = [&](Line* l, int channel, double d) {
        const auto [it, fresh] = shift.insert({{l, channel}, d});
        if (fresh) queue.push_back({l, channel});
        else if (std::fabs(it->second - d) > 1e-9) clean = false;
    };
    for (int e = 0; e < 2; ++e) for (int axis = 0; axis < 2; ++axis) put(line, 2 * e + axis, move[e][axis]);
    for (size_t i = 0; i < queue.size() && clean; ++i) {
        Line* l = queue[i].first;
        const int channel = queue[i].second, axis = channel % 2;
        const ShapeType grip = channel < 2 ? START_POINT : END_POINT;
        const double d = shift[queue[i]];
        if (d == 0.0) continue;
        for (const auto& gc : box->geometricConstraints)
            if (gc.type == GC_FIXED_POINT && gc.shape == l) clean = false;
        if (l != line && box->hasGeometricConstraint(l, axis == 0 ? GC_VERTICAL : GC_HORIZONTAL)) {
            put(l, (channel + 2) % 4, d);
            carried = true;
        }
        for (const auto& g : box->coincidentGroups) {
            if (std::find(g.members.begin(), g.members.end(), std::pair<Shape*, ShapeType>(l, grip)) == g.members.end()) continue;
            for (const auto& m : g.members) {
                auto* other = dynamic_cast<Line*>(m.first);
                if (!other || (m.second != START_POINT && m.second != END_POINT)) { clean = false; break; }
                put(other, (m.second == START_POINT ? 0 : 2) + axis, d);
            }
        }
    }
    if (!clean || !carried) return;
    std::map<Line*, std::array<double, 4>> to;
    for (const auto& kv : shift) {
        Line* l = kv.first.first;
        if (l == line) continue;
        to.insert({l, {l->x1, l->y1, l->x2, l->y2}}).first->second[kv.first.second] += kv.second;
    }
    for (const auto& kv : to) {
        kv.first->updateFromGrip(START_POINT, kv.second[0], kv.second[1], 0.0, 0.0);
        kv.first->updateFromGrip(END_POINT,   kv.second[2], kv.second[3], 0.0, 0.0);
    }
}

bool DimensionalConstraints::addLengthOnce(ShapeBox* box, Shape* line, double value) {
    if (!box || !dynamic_cast<Line*>(line) || value <= 0.0f) return false;
    ConstraintSolver::DimensionEditGuard guard(box, line);
    // Reddedilen bir DÜZENLEME eski ölçüyü YOK ETMEMELİ: aşağıdaki erase, aynı
    // hedefe ait mevcut kısıtlamayı (kullanıcı ölçüye çift dokunup yeni bir değer
    // girdiğinde) siler. Eskiden başarısızlıkta yalnızca YENİ eklenen pop_back
    // ediliyordu, silinen ESKİSİ geri gelmiyordu — yani geçersiz bir değer girmek
    // ölçüyü sessizce kaldırıyor, parça tam kısıtlılığını kaybediyordu
    // (2026-08-28, kaburgalı köşebent senaryosunda ölçüldü).
    std::vector<GeometricConstraint> savedConstraints = box->geometricConstraints;
    box->geometricConstraints.erase(
        std::remove_if(box->geometricConstraints.begin(), box->geometricConstraints.end(),
            [line](const GeometricConstraint& gc) { return gc.shape == line && gc.type == GC_LENGTH; }),
        box->geometricConstraints.end()
    );
    box->geometricConstraints.push_back({GC_LENGTH, line, nullptr, NONE, NONE, value});
    box->pendingConstraintWarning.clear();
    Line* l = static_cast<Line*>(line);
    const bool sFree = lineEndIsFree(box, l, START_POINT), eFree = lineEndIsFree(box, l, END_POINT);
    // Boy zaten istenen değerdeyse oynayacak taraf sorusu yok: eski yol (ölçüldü: sahne kurulurken var olan boyu ölçüye çevirmek
    // simetrik yoldan 1e-15 farklı iniyor, deltoid katlanma testinin yolunu değiştiriyordu).
    const double curLen = std::hypot(l->x2 - l->x1, l->y2 - l->y1);
    const bool changes = std::fabs(curLen - value) > 1e-9 * std::max(1.0, value);
    const bool symmetric = changes && sFree == eFree && solveWithMidpointPinned(box, line, line, START_POINT, line, END_POINT,
        [&](double mx, double my) {   // başlangıç tahmini: iki uç ortadan eşit
            const double dx = l->x2 - l->x1, dy = l->y2 - l->y1, L = std::hypot(dx, dy);
            if (L < 1e-9) return;
            const double hx = 0.5 * value * dx / L, hy = 0.5 * value * dy / L;
            const double move[2][2] = {{mx - hx - l->x1, my - hy - l->y1}, {mx + hx - l->x2, my + hy - l->y2}};
            carryAxisNeighbours(box, l, move);
            l->updateFromGrip(START_POINT, mx - hx, my - hy, 0.0, 0.0);
            l->updateFromGrip(END_POINT,   mx + hx, my + hy, 0.0, 0.0);
        });
    if (!symmetric) {
        preStretchFreeEnd(box, l, value);
        if (!ConstraintSolver::solveAndCommitOrReject(box, line, nullptr, false, NONE,
                TR("Bu çizginin uzunluğu ayarlanamıyor; başka kısıtlamalarla çelişiyor. Kısıtlamalardan birini kaldırın.", "The length of this line cannot be set; it conflicts with other constraints. Remove one of the constraints."))) {
            box->geometricConstraints = std::move(savedConstraints);
            return false;
        }
    }
    return guard.settleOrRestore(line, savedConstraints,
        TR("Bu çizginin uzunluğu ayarlanamıyor; başka kısıtlamalarla çelişiyor. Kısıtlamalardan birini kaldırın.", "The length of this line cannot be set; it conflicts with other constraints. Remove one of the constraints."));
}

bool DimensionalConstraints::addRadiusOnce(ShapeBox* box, Shape* circleShape, double value) {
    if (!box || value <= 0.0f) return false;
    double cx, cy, r;
    if (!GeometricConstraints::getCircleData(circleShape, cx, cy, r)) return false;
    ConstraintSolver::DimensionEditGuard guard(box, circleShape);
    // Reddedilen bir DÜZENLEME eski ölçüyü YOK ETMEMELİ: aşağıdaki erase, aynı
    // hedefe ait mevcut kısıtlamayı (kullanıcı ölçüye çift dokunup yeni bir değer
    // girdiğinde) siler. Eskiden başarısızlıkta yalnızca YENİ eklenen pop_back
    // ediliyordu, silinen ESKİSİ geri gelmiyordu — yani geçersiz bir değer girmek
    // ölçüyü sessizce kaldırıyor, parça tam kısıtlılığını kaybediyordu
    // (2026-08-28, kaburgalı köşebent senaryosunda ölçüldü).
    std::vector<GeometricConstraint> savedConstraints = box->geometricConstraints;
    box->geometricConstraints.erase(
        std::remove_if(box->geometricConstraints.begin(), box->geometricConstraints.end(),
            [circleShape](const GeometricConstraint& gc) { return gc.shape == circleShape && gc.type == GC_RADIUS; }),
        box->geometricConstraints.end()
    );
    box->geometricConstraints.push_back({GC_RADIUS, circleShape, nullptr, NONE, NONE, value});
    box->pendingConstraintWarning.clear();
    if (!ConstraintSolver::solveAndCommitOrReject(box, circleShape, nullptr, false, NONE,
            radiusConflictMsg())) {
        box->geometricConstraints = std::move(savedConstraints);
        return false;
    }
    return guard.settleOrRestore(circleShape, savedConstraints,
        radiusConflictMsg());
}

bool DimensionalConstraints::isEllipseAxisLocked(const ShapeBox* box, Shape* ellipse, ShapeType axis) {
    if (!box || !ellipse) return false;
    for (const auto& gc : box->geometricConstraints) {
        if (gc.type == GC_RADIUS && gc.shape == ellipse && gc.gripA == axis) return true;
    }
    return false;
}

bool DimensionalConstraints::addEllipseAxisOnce(ShapeBox* box, Shape* ellipse, ShapeType axis, double value) {
    if (!box || !dynamic_cast<Ellipse*>(ellipse) || value <= 0.0f) return false;
    if (axis != RX_POINT && axis != RY_POINT) return false;
    ConstraintSolver::DimensionEditGuard guard(box, ellipse);
    std::vector<GeometricConstraint> savedConstraints = box->geometricConstraints;
    box->geometricConstraints.erase(
        std::remove_if(box->geometricConstraints.begin(), box->geometricConstraints.end(),
            [ellipse, axis](const GeometricConstraint& gc) {
                return gc.shape == ellipse && gc.type == GC_RADIUS && gc.gripA == axis;
            }),
        box->geometricConstraints.end()
    );
    GeometricConstraint gc;
    gc.type  = GC_RADIUS;
    gc.shape = ellipse;
    gc.gripA = axis;
    gc.value = value;
    box->geometricConstraints.push_back(gc);
    box->pendingConstraintWarning.clear();
    const char* msg = TR("Elipsin yarı ekseni ayarlanamıyor; başka kısıtlamalarla çelişiyor. Kısıtlamalardan birini kaldırın.", "The ellipse's semi-axis cannot be set; it conflicts with other constraints. Remove one of the constraints.");
    if (!ConstraintSolver::solveAndCommitOrReject(box, ellipse, nullptr, false, NONE, msg)) {
        box->geometricConstraints = std::move(savedConstraints);
        return false;
    }
    return guard.settleOrRestore(ellipse, savedConstraints, msg);
}

bool DimensionalConstraints::addFixedPoint(ShapeBox* box, Shape* shape, ShapeType grip, double x, double y) {
    if (!box || !shape) return false;
    double gx, gy;
    if (!CoincidentConstraint::getGripPosition(box, shape, grip, gx, gy)) return false;
    ConstraintSolver::DimensionEditGuard guard(box, shape);
    // Reddedilen bir DÜZENLEME eski ölçüyü YOK ETMEMELİ: aşağıdaki erase, aynı
    // hedefe ait mevcut kısıtlamayı (kullanıcı ölçüye çift dokunup yeni bir değer
    // girdiğinde) siler. Eskiden başarısızlıkta yalnızca YENİ eklenen pop_back
    // ediliyordu, silinen ESKİSİ geri gelmiyordu — yani geçersiz bir değer girmek
    // ölçüyü sessizce kaldırıyor, parça tam kısıtlılığını kaybediyordu
    // (2026-08-28, kaburgalı köşebent senaryosunda ölçüldü).
    std::vector<GeometricConstraint> savedConstraints = box->geometricConstraints;
    // Aynı FİZİKSEL noktadaki eski sabitleme de gider (2026-11-13, 41. teknik resim): göbek
    // merkezi, eksen çizgisinin başı ve yardımcı dairenin merkezi tek çakışıklık grubundaydı;
    // sabitleme göbek merkezindeydi, arayüz üst üste duran grip'lerden ÇİZGİ BAŞINI seçti ve
    // (25, 10) ikinci, ÇELİŞEN bir sabitleme olarak eklenip "çelişiyor" diye reddedildi —
    // kullanıcının hangi üyeye dokunduğunu bilmesinin yolu yok. Gruptaki herhangi bir üyenin
    // sabitlemesi bu noktanın sabitlemesidir; yenisi onu GÜNCELLER.
    const int group = box->findGroupFor(shape, grip);
    box->geometricConstraints.erase(
        std::remove_if(box->geometricConstraints.begin(), box->geometricConstraints.end(),
            [box, shape, grip, group](const GeometricConstraint& gc) {
                if (gc.type != GC_FIXED_POINT) return false;
                if (gc.shape == shape && gc.gripA == grip) return true;
                return group >= 0 && box->findGroupFor(gc.shape, gc.gripA) == group;
            }),
        box->geometricConstraints.end()
    );
    GeometricConstraint gc;
    gc.type   = GC_FIXED_POINT;
    gc.shape  = shape;
    gc.gripA  = grip;
    gc.value  = x;
    gc.valueY = y;
    box->geometricConstraints.push_back(gc);
    box->pendingConstraintWarning.clear();

    // RİJİT ÖN-ÖTELEME — gerekçesi CoincidentConstraint::addCoincidentToAxis ile AYNI:
    // "şu grip şu koordinata gitsin" isteği aslında bir ötelemedir; ön-öteleme olmadan
    // çözücü yalnızca o ucu çekip geometriyi geriyor, uzak hedeflerde ise sahte
    // çelişkiyle reddediyor.
    double tdx = x - gx, tdy = y - gy;
    if (std::fabs(tdx) > 1e-6f || std::fabs(tdy) > 1e-6f)
        ShapeRepository::translateSubgraphBy(box, shape, tdx, tdy);

    if (!ConstraintSolver::solveAndCommitOrReject(box, shape, nullptr, false, NONE,
            TR("Bu nokta sabitlenemiyor; başka kısıtlamalarla çelişiyor. Kısıtlamalardan birini kaldırın.", "This point cannot be fixed; it conflicts with other constraints. Remove one of the constraints."))) {
        if (std::fabs(tdx) > 1e-6f || std::fabs(tdy) > 1e-6f)
            ShapeRepository::translateSubgraphBy(box, shape, -tdx, -tdy);
        box->geometricConstraints = std::move(savedConstraints);
        return false;
    }
    return guard.settleOrRestore(shape, savedConstraints,
        TR("Bu nokta sabitlenemiyor; başka kısıtlamalarla çelişiyor. Kısıtlamalardan birini kaldırın.", "This point cannot be fixed; it conflicts with other constraints. Remove one of the constraints."));
}

bool DimensionalConstraints::addDistanceOnce(ShapeBox* box, Shape* a, ShapeType gripA, Shape* b, ShapeType gripB,
                                         GeometricConstraintType distType, double value,
                                         CoincidentMasterCategory axisRef) {
    if (!box || a == nullptr || value <= 0.0f) return false;
    // Aynı ŞEKLİN iki FARKLI grip'i geçerli bir çifttir (bir çizginin kendi iki ucu
    // arasındaki yatay/dikey mesafe — CAD'de en sık kurulan ölçülerden biri, ve
    // ModeDispatcher'ın mesafe akışı zaten bu seçime izin veriyor). Yasak olan
    // yalnızca noktanın KENDİSİYLE mesafesi (mesafe her zaman 0, çözülemez).
    if (a == b && gripA == gripB) return false;
    if (distType != GC_DISTANCE_H && distType != GC_DISTANCE_V && distType != GC_DISTANCE_DIRECT) return false;
    double ax, ay;
    if (!CoincidentConstraint::getGripPosition(box, a, gripA, ax, ay)) return false;

    // ── Eksene mesafe ───────────────────────────────────────────────────────────
    // Eksen bir ŞEKİL değil, sonsuz bir referans doğrusu: b == nullptr kalır, hangi
    // eksen olduğunu axisRef taşır. Ölçünün YÖNÜ ile eksen uyumlu olmalı — bir noktanın
    // X eksenine YATAY mesafesi tanımsızdır (nokta eksen boyunca kayabilir, mesafe hep 0).
    if (axisRef == CMC_AXIS_X || axisRef == CMC_AXIS_Y) {
        if (b != nullptr) return false;
        bool degenerate = (distType == GC_DISTANCE_H && axisRef == CMC_AXIS_X) ||
                          (distType == GC_DISTANCE_V && axisRef == CMC_AXIS_Y);
        if (degenerate) {
            box->reportConstraintConflict(
                distType == GC_DISTANCE_H
                    ? TR("Yatay mesafe X eksenine göre tanımsız — Y eksenini seçin.", "Horizontal distance is undefined relative to the X axis — select the Y axis.")
                    : TR("Dikey mesafe Y eksenine göre tanımsız — X eksenini seçin.", "Vertical distance is undefined relative to the Y axis — select the X axis."));
            return false;
        }
    }

    if (b != nullptr) {
        bool bIsLineDistance = (gripB == NONE) && dynamic_cast<Line*>(b) != nullptr;
        if (bIsLineDistance) {
            if (distType != GC_DISTANCE_DIRECT) return false;
        } else {
            double bx, by;
            if (!CoincidentConstraint::getGripPosition(box, b, gripB, bx, by)) return false;
        }
    }

    ConstraintSolver::DimensionEditGuard guard(box, a, b);
    // Reddedilen bir DÜZENLEME eski ölçüyü YOK ETMEMELİ: aşağıdaki erase, aynı
    // hedefe ait mevcut kısıtlamayı (kullanıcı ölçüye çift dokunup yeni bir değer
    // girdiğinde) siler. Eskiden başarısızlıkta yalnızca YENİ eklenen pop_back
    // ediliyordu, silinen ESKİSİ geri gelmiyordu — yani geçersiz bir değer girmek
    // ölçüyü sessizce kaldırıyor, parça tam kısıtlılığını kaybediyordu
    // (2026-08-28, kaburgalı köşebent senaryosunda ölçüldü).
    std::vector<GeometricConstraint> savedConstraints = box->geometricConstraints;
    box->geometricConstraints.erase(
        std::remove_if(box->geometricConstraints.begin(), box->geometricConstraints.end(),
            [&](const GeometricConstraint& gc) {
                if (gc.type != distType) return false;
                // Eksene/orijine mesafede kimlik: (şekil, grip, hangi referans)
                if (b == nullptr || gc.shapeB == nullptr)
                    return gc.shape == a && gc.gripA == gripA && gc.shapeB == nullptr &&
                           b == nullptr && gc.axisRef == axisRef;
                return (gc.shape == a && gc.gripA == gripA && gc.shapeB == b && gc.gripB == gripB) ||
                       (gc.shape == b && gc.gripA == gripB && gc.shapeB == a && gc.gripB == gripA);
            }),
        box->geometricConstraints.end()
    );
    // ÖLÇÜNÜN VERİLDİĞİ ANDAKİ TARAF saklanır (bkz. GeometricConstraint::sideSign).
    // Artık `fabs(...)` ile yazılsaydı aynadaki taraf da geçerli bir çözüm olurdu ve
    // sürükleme noktayı ekseni geçirip -50'ye düşürebilirdi (kullanıcı 2026-09-01'de
    // cihazda bildirdi). Nokta-nokta GC_DISTANCE_DIRECT'te taraf kavramı YOK (Öklid
    // mesafesi) — orada 0 bırakılır ve eski davranış aynen sürer.
    GeometricConstraint gcNew{distType, a, b, gripA, gripB, value, axisRef};
    {
        double bx = 0.0f, by = 0.0;
        bool haveB = true;
        bool pointToLine = (b != nullptr && gripB == NONE && dynamic_cast<Line*>(b) != nullptr);
        if (pointToLine) {
            auto* lb = dynamic_cast<Line*>(b);
            double ldx = lb->x2 - lb->x1, ldy = lb->y2 - lb->y1;
            double ll = std::sqrt(ldx * ldx + ldy * ldy);
            if (ll > 1e-6f) {
                double nx = -ldy / ll, ny = ldx / ll;
                double d = (ax - lb->x1) * nx + (ay - lb->y1) * ny;
                gcNew.sideSign = (d >= 0.0f) ? 1.0f : -1.0f;
            }
            haveB = false;   // aşağıdaki H/V dalı bu tip için geçerli değil
        } else if (b != nullptr) {
            haveB = CoincidentConstraint::getGripPosition(box, b, gripB, bx, by);
        } else {
            // Eksene/orijine mesafe: referans nokta axisReference() ile AYNI kural.
            if (axisRef == CMC_AXIS_X)      { bx = ax;   by = 0.0; }
            else if (axisRef == CMC_AXIS_Y) { bx = 0.0; by = ay;   }
            else                            { bx = 0.0; by = 0.0f; }
        }
        if (haveB) {
            if (distType == GC_DISTANCE_H)      gcNew.sideSign = ((ax - bx) >= 0.0f) ? 1.0f : -1.0f;
            else if (distType == GC_DISTANCE_V) gcNew.sideSign = ((ay - by) >= 0.0f) ? 1.0f : -1.0f;
            else if (b == nullptr && (axisRef == CMC_AXIS_X || axisRef == CMC_AXIS_Y)) {
                // EKSENE dik mesafe tek bileşene iner, yani TARAFI vardır.
                // ORİJİNE mesafe bir ÇEMBERDİR — taraf kavramı yok, 0 bırakılır.
                double d = (axisRef == CMC_AXIS_X) ? (ay - by) : (ax - bx);
                gcNew.sideSign = (d >= 0.0f) ? 1.0f : -1.0f;
            }
            // GC_DISTANCE_DIRECT (nokta-nokta ve orijine): sideSign 0 kalır.
        }
    }
    box->geometricConstraints.push_back(gcNew);
    box->pendingConstraintWarning.clear();
    const char* msg = distType == GC_DISTANCE_H ? TR("Yatay mesafe ayarlanamıyor; başka kısıtlamalarla çelişiyor. Kısıtlamalardan birini kaldırın.", "The horizontal distance cannot be set; it conflicts with other constraints. Remove one of the constraints.")
                     : distType == GC_DISTANCE_V ? TR("Dikey mesafe ayarlanamıyor; başka kısıtlamalarla çelişiyor. Kısıtlamalardan birini kaldırın.", "The vertical distance cannot be set; it conflicts with other constraints. Remove one of the constraints.")
                                                  : TR("Mesafe ayarlanamıyor; başka kısıtlamalarla çelişiyor. Kısıtlamalardan birini kaldırın.", "The distance cannot be set; it conflicts with other constraints. Remove one of the constraints.");
    // K2: iki NOKTA arası ölçüde (eksene / çizgiye değil) önce orta nokta yerinde denenir (bkz. solveWithMidpointPinned).
    // Ölçülen mesafe zaten istenen değerdeyse soru yok, eski yol.
    bool symmetric = false;
    if (b && gripB != NONE && !(a == b && gripA == gripB)) {
        double bx2, by2;
        if (CoincidentConstraint::getGripPosition(box, b, gripB, bx2, by2)) {
            const double cur = distType == GC_DISTANCE_H ? std::fabs(ax - bx2)
                             : distType == GC_DISTANCE_V ? std::fabs(ay - by2) : std::hypot(ax - bx2, ay - by2);
            if (std::fabs(cur - value) > 1e-9 * std::max(1.0, value))
                symmetric = solveWithMidpointPinned(box, a, a, gripA, b, gripB, nullptr);
        }
    }
    if (!symmetric && !ConstraintSolver::solveAndCommitOrReject(box, a, nullptr, false, NONE, msg)) {
        box->geometricConstraints = std::move(savedConstraints);
        return false;
    }
    return guard.settleOrRestore(a, savedConstraints, msg);
}
