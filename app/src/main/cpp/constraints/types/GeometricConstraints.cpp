#include "GeometricConstraints.h"
#include "CoincidentConstraint.h"
#include "../solver/ConstraintSolver.h"
#include "../../ShapeBox.h"
#include "../../storage/ShapeRepository.h"
#include <algorithm>
#include <cmath>
#include <set>
#include <string>
#include <vector>
#include "../../utils/Lang.h"

bool GeometricConstraints::getCircleData(Shape* shape, double& cx, double& cy, double& radius) {
    if (!shape) return false;
    if (auto* arc = dynamic_cast<Arc*>(shape)) {
        cx = arc->getCenterX(); cy = arc->getCenterY(); radius = arc->getRadius();
        return true;
    }
    if (auto* ring = dynamic_cast<Ring*>(shape)) {
        cx = ring->getCenterX(); cy = ring->getCenterY(); radius = ring->radius;
        return true;
    }
    return false;
}

void GeometricConstraints::setCircleRadius(Shape* shape, double newRadius) {
    if (!shape) return;
    if (auto* arc = dynamic_cast<Arc*>(shape))   { arc->setRadiusKeepingAngles(newRadius);   return; }
    if (auto* ring = dynamic_cast<Ring*>(shape)) { ring->setRadiusKeepingCenter(newRadius);  return; }
}

void GeometricConstraints::setCircleCenter(Shape* shape, double x, double y) {
    if (!shape) return;
    if (auto* arc = dynamic_cast<Arc*>(shape))   { arc->updateFromGrip(CENTER_POINT_ARC, x, y, 0.0f, 0.0f);  return; }
    if (auto* ring = dynamic_cast<Ring*>(shape)) { ring->updateFromGrip(CENTER_POINT_RING, x, y, 0.0f, 0.0f); return; }
}

bool GeometricConstraints::hasGeometricConstraint(const ShapeBox* box, Shape* shape, GeometricConstraintType type) {
    if (!box) return false;
    for (const auto& gc : box->geometricConstraints)
        if (gc.shape == shape && gc.type == type) return true;
    return false;
}

bool GeometricConstraints::hasGeometricConstraintPair(const ShapeBox* box, Shape* a, Shape* b, GeometricConstraintType type) {
    if (!box) return false;
    for (const auto& gc : box->geometricConstraints)
        if (gc.type == type && ((gc.shape == a && gc.shapeB == b) || (gc.shape == b && gc.shapeB == a)))
            return true;
    return false;
}

bool GeometricConstraints::removeGeometricConstraintAt(ShapeBox* box, int index) {
    if (!box || index < 0 || index >= (int)box->geometricConstraints.size()) return false;
    box->geometricConstraints.erase(box->geometricConstraints.begin() + index);
    return true;
}

// Çizgiyi ORTA NOKTASI etrafında (u_x,u_y) doğrultusuna döndürür, BOYU KORUNUR; iki
// yönden (±u) mevcut doğrultuya yakın olanı seçilir (uçlar yer değiştirmesin).
//
// NEDEN (2026-11-03, emülatör turunda ölçüldü): Yatay/Dikey/Paralel'de çözücü dönmeyi
// doğrusal (teğet) adımlarla yapıyor — uçları çizgiye DİK itiyor — ve sonuç dönme değil
// 1/cos θ'lık bir UZAMA oluyordu: Yatay 60° eğik çizgiyi 100 → 200, 80° eğik olanı
// 100 → 576 birim yapıyor; Paralel 5°'lik düzeltmede bile %14 uzatıyordu. Kullanıcının
// niyeti dönmedir. PointOnShape'teki "çözümden ÖNCE niyete izdüşür" ile aynı fikir:
// çözücü sağlanmış bir durumla başlar, yalnızca bağlantıları (çakışık uçlar vb.) düzeltir.
// `t`: dönmenin sabit noktası (0 = başlangıç, 0.5 = orta, 1 = bitiş).
static void rotateLineAbout(Line* l, double ux, double uy, double t) {
    const double n = std::hypot(ux, uy);
    if (!l || n < 1e-12) return;
    ux /= n; uy /= n;
    const double dx = (double)l->x2 - l->x1, dy = (double)l->y2 - l->y1;
    const double len = std::hypot(dx, dy);
    if (len < 2e-9) return;
    if (dx * ux + dy * uy < 0.0) { ux = -ux; uy = -uy; }
    const double px = l->x1 + t * dx, py = l->y1 + t * dy;
    l->updateFromGrip(START_POINT, px - t * len * ux, py - t * len * uy, 0.0f, 0.0f);
    l->updateFromGrip(END_POINT,   px + (1.0 - t) * len * ux, py + (1.0 - t) * len * uy, 0.0f, 0.0f);
    l->setupGPU();
}
static void rotateLineAboutMid(Line* l, double ux, double uy) { rotateLineAbout(l, ux, uy, 0.5); }

// Tek çizgilik (Yatay/Dikey) kısıtı önce döndürüp sonra çözer; reddedilirse dönmeyi de
// geri alır (solveAndCommitOrReject yalnızca KENDİ başlangıcına, yani döndürülmüş
// duruma geri döner).
static bool rotateThenSolveOrReject(ShapeBox* box, Line* l, double ux, double uy,
                                    const std::string& msg) {
    const std::vector<Shape*> self{l};
    const std::vector<double> before = ConstraintSolver::snapshotSubgraph(self);
    rotateLineAboutMid(l, ux, uy);
    if (ConstraintSolver::solveConsistentOrReject(box, l, nullptr, false, NONE, msg)) return true;   // kabul = sağlandı (2026-11-25)
    ConstraintSolver::restoreSubgraph(self, before);
    return false;
}

// BÜYÜK DÖNÜŞ — ADIMLI YAKLAŞMA (2026-11-29, metamorfik tohum 12; K1 / Açı'daki 15° adımlı yaklaşmanın Yatay/Dikey eşi).
// Dikeye yakın (−98.5°) bir Döndür kopyasına Yatay: 180°'ye 81.5° ya da 0°'ye 98.5° dönüş; tek seferlik çözüm bağlı yelpaze
// yapısını 100+ birim savuruyor ve A en yakın dalı, aynası uzak dalı seçiyordu. Hedef yöne (en yakın 0/180 ya da 90/270) dönüş
// kAxisApproachDeg'den büyükse çizgi önce küçük adımlarla oraya
// götürülür: geçici bir DOĞRULTU satırı (ShapeBox::lineDirectionPin; Açı kısıtı eksene yakın uca bağlı menteşe kullanır — dönerken
// menteşe değişip yaklaşma aynada düşüyordu) ≤ kAxisApproachDeg adımlarla hedefe taşınır; Yatay/Dikey sonra eski yoldan eklenir. Olmazsa alt-graf ve kısıtlar geri yüklenir,
// eski tek seferlik yol aynen çalışır (davranış kaybı yok).
static constexpr double kAxisApproachDeg = 15.0;
static constexpr double kAxisTieDeg = 89.0;   // bunun üstü eşitlik sayılır (iki yön ±1° içinde eşit uzak)
static void approachAxisDirection(ShapeBox* box, Line* l, bool horizontal) {
    for (const auto& gc : box->geometricConstraints)
        if (gc.type == GC_ANGLE && (gc.shape == l || gc.shapeB == l)) return;   // açısı zaten ölçülü: yaklaşma çelişir
    const double dx0 = l->x2 - l->x1, dy0 = l->y2 - l->y1;
    if (std::hypot(dx0, dy0) < 1e-9) return;
    const double cur = std::atan2(dy0, dx0) * 180.0 / M_PI;   // başlangıçtan bitişe yön (uca bağlı menteşe yok)
    const double base = horizontal ? 0.0 : 90.0;
    const double goal = base + 180.0 * std::round((cur - base) / 180.0);
    // Yalnız GERÇEKTEN daha yakın bir yön varken: tam 90°'de (yatay kenara Dikey) iki yön eşittir — yuvarlama bir yöne bağlar,
    // aynada öbürüne (ölçüldü: metamorfik tohum 28, 2 eylem, biri kabul biri ret). Orada eski yol (kendi yönüne göre) kalır.
    if (std::fabs(goal - cur) <= kAxisApproachDeg || std::fabs(goal - cur) >= kAxisTieDeg) return;
    std::vector<Shape*> sub;
    ConstraintSolver::collectSubgraph(box, l, sub);
    // Tek başına çizgi: eski yol (orta noktası etrafında döndür + çöz) tam ve aynaya göre değişmez.
    if (sub.size() <= 1) return;
    const std::vector<double> before = ConstraintSolver::snapshotSubgraph(sub);
    const std::string savedWarning = box->pendingConstraintWarning;
    const int n = (int)std::ceil(std::fabs(goal - cur) / kAxisApproachDeg);
    bool ok = true;
    for (int k = 1; k <= n && ok; ++k) {
        const double a = (cur + (goal - cur) * k / n) * M_PI / 180.0;
        const ShapeBox::LineDirectionPin pin{l, std::cos(a), std::sin(a)};
        box->lineDirectionPin = &pin;
        ok = ConstraintSolver::solveConsistentOrReject(box, l, nullptr, false, NONE, "");
        box->lineDirectionPin = nullptr;
    }
    if (!ok) ConstraintSolver::restoreSubgraph(sub, before);
    box->pendingConstraintWarning = savedWarning;
}

bool GeometricConstraints::addHorizontal(ShapeBox* box, Shape* shape) {
    if (!box || !dynamic_cast<Line*>(shape)) return false;
    if (hasGeometricConstraint(box, shape, GC_HORIZONTAL)) return false;
    // Karşıt yön kısıtı (varsa) yer değiştirir — ama istek REDDEDİLİRSE geri gelmeli: eskiden silinip öyle
    // kalıyordu (2026-11-25, docs/history/h6). Tüm liste saklanır: sıra da (kaydetme düzeni) korunsun.
    const std::vector<GeometricConstraint> savedGcs = box->geometricConstraints;
    box->geometricConstraints.erase(
        std::remove_if(box->geometricConstraints.begin(), box->geometricConstraints.end(),
            [shape](const GeometricConstraint& gc) {
                return gc.shape == shape && gc.type == GC_VERTICAL;
            }),
        box->geometricConstraints.end()
    );
    std::vector<Shape*> sub;
    ConstraintSolver::collectSubgraph(box, shape, sub);
    const std::vector<double> geomBefore = ConstraintSolver::snapshotSubgraph(sub);
    approachAxisDirection(box, static_cast<Line*>(shape), /*horizontal=*/true);
    box->geometricConstraints.push_back({GC_HORIZONTAL, shape});
    box->pendingConstraintWarning.clear();
    if (!rotateThenSolveOrReject(box, static_cast<Line*>(shape), 1.0, 0.0,
            TR("Bu çizgi yatay yapılamıyor; başka kısıtlamalarla çelişiyor. Kısıtlamalardan birini kaldırın.", "This line cannot be made horizontal; it conflicts with other constraints. Remove one of the constraints."))) {
        ConstraintSolver::restoreSubgraph(sub, geomBefore);   // yaklaşmanın döndürdüğü yapı da geri gelsin
        box->geometricConstraints = savedGcs;
        return false;
    }
    return true;
}

bool GeometricConstraints::addVertical(ShapeBox* box, Shape* shape) {
    if (!box || !dynamic_cast<Line*>(shape)) return false;
    if (hasGeometricConstraint(box, shape, GC_VERTICAL)) return false;
    // Karşıt yön kısıtı (varsa) yer değiştirir — ama istek REDDEDİLİRSE geri gelmeli: eskiden silinip öyle
    // kalıyordu (2026-11-25, docs/history/h6). Tüm liste saklanır: sıra da (kaydetme düzeni) korunsun.
    const std::vector<GeometricConstraint> savedGcs = box->geometricConstraints;
    box->geometricConstraints.erase(
        std::remove_if(box->geometricConstraints.begin(), box->geometricConstraints.end(),
            [shape](const GeometricConstraint& gc) {
                return gc.shape == shape && gc.type == GC_HORIZONTAL;
            }),
        box->geometricConstraints.end()
    );
    std::vector<Shape*> sub;
    ConstraintSolver::collectSubgraph(box, shape, sub);
    const std::vector<double> geomBefore = ConstraintSolver::snapshotSubgraph(sub);
    approachAxisDirection(box, static_cast<Line*>(shape), /*horizontal=*/false);
    box->geometricConstraints.push_back({GC_VERTICAL, shape});
    box->pendingConstraintWarning.clear();
    if (!rotateThenSolveOrReject(box, static_cast<Line*>(shape), 0.0, 1.0,
            TR("Bu çizgi dikey yapılamıyor; başka kısıtlamalarla çelişiyor. Kısıtlamalardan birini kaldırın.", "This line cannot be made vertical; it conflicts with other constraints. Remove one of the constraints."))) {
        ConstraintSolver::restoreSubgraph(sub, geomBefore);   // yaklaşmanın döndürdüğü yapı da geri gelsin
        box->geometricConstraints = savedGcs;
        return false;
    }
    return true;
}

// İki şekilli bir kısıtlamayı çözer: önce İLK seçilen şekil donuk (o referans, ikincisi
// ona uyar — kullanıcının sezgisi), olmazsa İKİNCİSİ donuk, o da olmazsa hiçbiri donuk
// değil. Yalnızca üçü de başarısızsa gerçek çelişkidir.
//
// NEDEN (emülatörde görüldü, 2026-11-03): önce serbest bir çizgi, sonra YATAY kısıtlı
// bir çizgi seçilip Paralel denince istek "çelişiyor" diye reddediliyordu; ters sırada
// seçince kabul ediliyordu. Birinci şekil donunca ikincisi dönmek zorunda kalıyor, yatay
// kısıtı buna izin vermiyordu — reddedilen şey çelişki değil DONDURMANIN kendisiydi.
// Teğet'te aynı ders 2026-09-04'te alınmıştı (bkz. addTangent), öteki çift kısıtlamalara
// taşınmamıştı. Başarısız her deneme geometriyi zaten geri alıyor (solveAndCommitOrReject).
static double subgraphSpanOf(const std::vector<Shape*>& sub);
static double maxChannelShift(const std::vector<Shape*>& sub, const std::vector<double>& before);

// KAÇAK koruması (addTangent'takiyle aynı ölçüt): donmuş şekil azalınca çözücü gerçek bir
// çelişkiyi şekli sonsuza fırlatarak "çözebiliyor" — ölçüldü: x=40'tan çıkıp x=0'daki
// duvara değen kaburga duvara paralel istenince ucu y=240 785'e kaçıp neredeyse-dikey
// oluyor ve istek KABUL ediliyordu. Meşru bir ayar alt-grafın açıklığının içinde kalır.
bool GeometricConstraints::solveGuardedOrReject(ShapeBox* box, Shape* anchor, Shape* fixed,
                                                const std::string& msg, bool* outConsistent) {
    std::vector<Shape*> sub;
    ConstraintSolver::collectSubgraph(box, anchor, sub);
    const std::vector<double> before = ConstraintSolver::snapshotSubgraph(sub);
    const double budget = subgraphSpanOf(sub) * 2.0;
    box->pendingConstraintWarning.clear();
    if (!ConstraintSolver::solveAndCommitOrReject(box, anchor, fixed, fixed != nullptr, NONE, msg,
                                                  nullptr, outConsistent))
        return false;
    if (budget <= 0.0 || maxChannelShift(sub, before) <= budget) return true;
    ConstraintSolver::restoreSubgraph(sub, before);
    box->reportConstraintConflict(msg);
    return false;
}

// `prepare(moving, reference)`: o denemede OYNAYACAK şekli niyete yaklaştırır (Paralel'de
// referansın doğrultusuna döndürür). Her deneme ÖZGÜN geometriden başlar.
static bool solvePairOrReject(ShapeBox* box, Shape* a, Shape* b, const std::string& msg,
                              void (*prepare)(Shape* moving, Shape* reference) = nullptr) {
    std::vector<Shape*> sub;
    ConstraintSolver::collectSubgraph(box, a, sub);
    const std::vector<double> original = ConstraintSolver::snapshotSubgraph(sub);
    // DONUK denemeler yalnızca kısıtlamaları GERÇEKTEN sağlarsa başarılıdır: çözümsüz
    // ama mutlak reddetme eşiğinin (1.0) altında kalan bir sonuç, donmasız denemeye hiç
    // sıra gelmeden gevşek geometriyi commit ediyordu (bkz. addTangent, 2026-11-06).
    // Son (donmasız) deneme eski ölçütte kalır: orada kalan artık gerçek bir aşırı
    // kısıtlılıktır ve onun ayrı uyarısı var.
    auto attempt = [&](Shape* fixed, Shape* moving, Shape* reference) {
        ConstraintSolver::restoreSubgraph(sub, original);
        if (prepare) prepare(moving, reference);
        bool consistent = false;
        // Donmasız SON deneme de SAĞLAMALI (2026-11-25, rastgele senaryo üreteci: Döndür kopyaları + Paralel
        // artık 0.24 ile uyarısız kabul ediliyordu; docs/history/h6).
        const bool ok = GeometricConstraints::solveGuardedOrReject(box, fixed ? fixed : a, fixed, msg, &consistent);
        return ok && consistent;
    };
    if (attempt(a, b, a) || attempt(b, a, b) || attempt(nullptr, b, a)) return true;
    ConstraintSolver::restoreSubgraph(sub, original);
    if (box->pendingConstraintWarning.empty()) box->reportConstraintConflict(msg);
    return false;
}

static void rotateToParallelAbout(Shape* moving, Shape* reference, double t) {
    auto* m = dynamic_cast<Line*>(moving);
    auto* r = dynamic_cast<Line*>(reference);
    if (m && r) rotateLineAbout(m, (double)r->x2 - r->x1, (double)r->y2 - r->y1, t);
}
static void rotateToParallel(Shape* m, Shape* r)        { rotateToParallelAbout(m, r, 0.5); }
static void rotateToParallelAtStart(Shape* m, Shape* r) { rotateToParallelAbout(m, r, 0.0); }
static void rotateToParallelAtEnd(Shape* m, Shape* r)   { rotateToParallelAbout(m, r, 1.0); }

bool GeometricConstraints::addParallel(ShapeBox* box, Shape* a, Shape* b) {
    if (!box || !dynamic_cast<Line*>(a) || !dynamic_cast<Line*>(b)) return false;
    if (a == b) return false;
    if (hasGeometricConstraintPair(box, a, b, GC_PARALLEL)) return false;
    box->geometricConstraints.push_back({GC_PARALLEL, a, b});
    box->pendingConstraintWarning.clear();
    if (!solvePairOrReject(box, a, b,
            TR("Bu çizgiler paralel yapılamıyor; başka kısıtlamalarla çelişiyor. Kısıtlamalardan birini kaldırın.", "These lines cannot be made parallel; it conflicts with other constraints. Remove one of the constraints."),
            rotateToParallel)) {
        // Ortadan döndürmek, eksene ya da başka şekle bağlı ucu yerinden kaldırır; çözücü onu geri getirirken serbest ucu
        // yüzlerce birim fırlatıp kayma sınırına takılabiliyordu → mümkün paralel reddediliyordu (metamorfik tohum 236,
        // 2026-12-24). Ret öncesi bir de BAĞLI uçlar sabit tutularak denenir; eskiden kabul edilen hiçbir sonuç değişmez.
        const std::string warning = box->pendingConstraintWarning;
        auto endBound = [&](ShapeType grip) { return box->findGroupFor(a, grip) >= 0 || box->findGroupFor(b, grip) >= 0; };
        const bool ok = (endBound(START_POINT) && solvePairOrReject(box, a, b, warning, rotateToParallelAtStart)) ||
                        (endBound(END_POINT) && solvePairOrReject(box, a, b, warning, rotateToParallelAtEnd));
        box->pendingConstraintWarning = ok ? std::string() : warning;
        if (ok) return true;
        box->geometricConstraints.pop_back();
        return false;
    }
    return true;
}

// `solveNow=false`: çağıran birden çok kısıtlamayı ARDIŞIK kuruyor ve hepsi
// yerleşmeden çözmek yarım bir sistemi çözerdi (bkz. create_polygon; addTangent'ta
// aynı parametre aynı sebeple var). Çağıran en sonda bir kez çözer.
// Eş Uzunluk aracı (KULLANICI KARARI 2026-11-12: ayrı Eş Yarıçap düğmesi kaldırıldı):
//   çizgi + çizgi         → boylar eşit (GC_EQUAL_LENGTH)
//   daire/yay + daire/yay → yarıçaplar eşit (GC_EQUAL_RADIUS; addEqualRadius)
//   çizgi + daire/yay     → RET (aynı gün denenip kullanıcı kararıyla kaldırıldı: "saçma oldu")
//   nokta / elips         → ret
static bool isRadiusShape(Shape* s) {
    double cx, cy, r;
    return s && GeometricConstraints::getCircleData(s, cx, cy, r);
}

bool GeometricConstraints::addEqualLength(ShapeBox* box, Shape* a, Shape* b, bool solveNow) {
    if (!box || !a || !b || a == b) return false;
    if (isRadiusShape(a) && isRadiusShape(b)) return addEqualRadius(box, a, b);
    if ((dynamic_cast<Line*>(a) && isRadiusShape(b)) || (dynamic_cast<Line*>(b) && isRadiusShape(a))) {
        box->reportConstraintConflict(TR("Eş Uzunluk: iki çizgi ya da iki daire/yay seçin.", "Equal Length: select two lines or two circles/arcs."));
        return false;
    }
    if (!dynamic_cast<Line*>(a) || !dynamic_cast<Line*>(b)) return false;
    if (hasGeometricConstraintPair(box, a, b, GC_EQUAL_LENGTH)) return false;
    box->geometricConstraints.push_back({GC_EQUAL_LENGTH, a, b});
    box->pendingConstraintWarning.clear();
    if (!solveNow) return true;
    if (!solvePairOrReject(box, a, b,
            TR("Bu çizgiler eş uzunluk yapılamıyor; başka kısıtlamalarla çelişiyor. Kısıtlamalardan birini kaldırın.", "These lines cannot be made equal length; it conflicts with other constraints. Remove one of the constraints."))) {
        box->geometricConstraints.pop_back();
        return false;
    }
    return true;
}

bool GeometricConstraints::addEqualRadius(ShapeBox* box, Shape* a, Shape* b) {
    if (!box) return false;
    double cx, cy, r;
    if (!getCircleData(a, cx, cy, r) || !getCircleData(b, cx, cy, r)) return false;
    if (a == b) return false;
    if (hasGeometricConstraintPair(box, a, b, GC_EQUAL_RADIUS)) return false;
    box->geometricConstraints.push_back({GC_EQUAL_RADIUS, a, b});
    box->pendingConstraintWarning.clear();
    if (!solvePairOrReject(box, a, b,
            TR("Bu şekiller eş yarıçap yapılamıyor; başka kısıtlamalarla çelişiyor. Kısıtlamalardan birini kaldırın.", "These shapes cannot be given equal radii; it conflicts with other constraints. Remove one of the constraints."))) {
        box->geometricConstraints.pop_back();
        return false;
    }
    return true;
}

bool GeometricConstraints::addConcentric(ShapeBox* box, Shape* a, Shape* b) {
    if (!box) return false;
    double cx, cy, r;
    if (!getCircleData(a, cx, cy, r) || !getCircleData(b, cx, cy, r)) return false;
    if (a == b) return false;
    if (hasGeometricConstraintPair(box, a, b, GC_CONCENTRIC)) return false;
    box->geometricConstraints.push_back({GC_CONCENTRIC, a, b});
    box->pendingConstraintWarning.clear();
    if (!solvePairOrReject(box, a, b,
            TR("Bu şekiller eş merkezli yapılamıyor; başka kısıtlamalarla çelişiyor. Kısıtlamalardan birini kaldırın.", "These shapes cannot be made concentric; it conflicts with other constraints. Remove one of the constraints."))) {
        box->geometricConstraints.pop_back();
        return false;
    }
    return true;
}

// İki grip'i bir eksene göre AYNADAKİ görüntü yapar (bkz. GC_SYMMETRIC'in
// ConstraintTypes.h'deki tanımı ve ConstraintResiduals'taki iki denklemi).
//
// Eksen olarak KENDİ noktalarını taşıyan çizgi seçilemez: bir çizginin iki ucunu
// kendi üzerine simetrik yapmak, ikinci denklem ([P1P2] ⟂ eksen) yüzünden çizgiyi
// kendine dik olmaya zorlar — çözümü yalnızca sıfır uzunluktur.
bool GeometricConstraints::addSymmetric(ShapeBox* box, Shape* a, ShapeType gripA,
                                        Shape* b, ShapeType gripB,
                                        Shape* axisLine, CoincidentMasterCategory axisRef) {
    if (!box || !a || !b) return false;
    if (a == b && gripA == gripB) {
        box->reportConstraintConflict(TR("Bir nokta kendisiyle simetrik yapılamaz.", "A point cannot be made symmetric with itself."));
        return false;
    }
    // AYNI YAYIN İKİ NOKTASI YASAK (kullanıcı cihazda buldu, 2026-08-31: "yayın
    // başlangıç ve bitiş açısını seçtim, simetrik yaptığımda yay noktaya dönüştü").
    //
    // KÖK NEDEN — çözücünün Arc modeli: yayın YALNIZCA 3 kanalı var (cx, cy, r);
    // başlangıç/süpürme AÇILARI kanal DEĞİL, `readGripXY` onları CANLI ve SABİT
    // okuyor. Dolayısıyla yayın iki noktası arasındaki vektör
    //     P2 − P1 = r · [(cos β − cos α), (sin β − sin α)]
    // biçiminde, yani YÖNÜ RİJİT — yalnızca r onu ölçekliyor. Simetrinin ikinci
    // denklemi [P1P2] ⟂ eksen olduğundan, kiriş zaten dik değilse denklemin TEK
    // çözümü r = 0'dır: yay noktaya çöker. (Ölçüldü: r 30 → 0.001, çökme tabanı.)
    // Merkez+başlangıç çifti de aynı tuzağa düşüyor, o yüzden yasak yayın TÜM
    // kendi çiftlerini kapsıyor.
    //
    // İKİ FARKLI yayın noktaları MEŞRU (ölçüldü, çalışıyor): orada her yayın kendi
    // merkezi serbestçe oynayabildiği için kiriş kısıtı rijit değil.
    // Çizginin kendi iki ucu da MEŞRU: Line'ın 4 kanalı var, iki uç da serbest.
    if (a == b && dynamic_cast<Arc*>(a)) {
        box->reportConstraintConflict(
            TR("Bir yayın kendi noktaları birbirine göre simetrik yapılamaz "
            "(yay noktaya çökerdi). İki AYRI şeklin noktalarını seçin.", "An arc's own points cannot be made symmetric to each other (the arc would collapse to a point). Select points of two SEPARATE shapes."));
        return false;
    }
    double px, py;
    if (!CoincidentConstraint::getGripPosition(box, a, gripA, px, py) ||
        !CoincidentConstraint::getGripPosition(box, b, gripB, px, py)) return false;

    if (axisLine) {
        auto* axis = dynamic_cast<Line*>(axisLine);
        if (!axis) {
            box->reportConstraintConflict(TR("Simetri ekseni bir çizgi ya da X/Y ekseni olmalı.", "The symmetry axis must be a line or the X/Y axis."));
            return false;
        }
        double dx = axis->x2 - axis->x1, dy = axis->y2 - axis->y1;
        if (std::sqrt(dx*dx + dy*dy) < 1e-6) {
            box->reportConstraintConflict(TR("Simetri ekseni geçerli değil (sıfır uzunluklu çizgi).", "The symmetry axis is not valid (zero-length line)."));
            return false;
        }
        // KÖŞE NOKTASI (2026-12-04, metamorfik tohum 112): seçilen nokta eksen çizgisinin KENDİ ucu ama başka şekillerle
        // çakışıksa (dikdörtgen köşesi) aynı noktayı o şekillerden biri temsil eder — geometrik olarak aynı kısıt. Parmağın
        // köşede hangi kenarın ucunu yakaladığı çizim sırasına bağlı: ölçüldü, A'da eksenin kendi ucu → RET, aynada komşu
        // kenarın ucu → KABUL. Eksen olmayan üye varsa o kullanılır (öbür noktanın şekli olmayanı yeğlenir).
        auto offAxis = [&](Shape*& s, ShapeType& g, Shape* other) {
            if (s != axisLine) return;
            const int gi = CoincidentConstraint::findGroupFor(box, s, g);
            if (gi < 0) return;
            const auto& mem = box->coincidentGroups[gi].members;
            const std::pair<Shape*, ShapeType>* pick = nullptr;
            for (const auto& m : mem) {
                if (m.first == axisLine) continue;
                if (!pick || (pick->first == other && m.first != other)) pick = &m;
            }
            if (pick) { s = pick->first; g = pick->second; }
        };
        offAxis(a, gripA, b);
        offAxis(b, gripB, a);
        if (axisLine == a || axisLine == b) {
            box->reportConstraintConflict(TR("Bir çizginin noktaları kendi üzerine simetrik yapılamaz.", "A line's points cannot be made symmetric about the line itself."));
            return false;
        }
    } else if (axisRef != CMC_AXIS_X && axisRef != CMC_AXIS_Y) {
        box->reportConstraintConflict(TR("Simetri ekseni seçilmedi.", "No symmetry axis selected."));
        return false;
    }

    // Aynı çift + aynı eksen zaten varsa tekrar eklenmez (yön simetriktir).
    for (const auto& gc : box->geometricConstraints) {
        if (gc.type != GC_SYMMETRIC) continue;
        if (gc.axisShape != axisLine || (!axisLine && gc.axisRef != axisRef)) continue;
        bool same = (gc.shape == a && gc.gripA == gripA && gc.shapeB == b && gc.gripB == gripB) ||
                    (gc.shape == b && gc.gripA == gripB && gc.shapeB == a && gc.gripB == gripA);
        if (same) return false;
    }

    GeometricConstraint gc{};
    gc.type = GC_SYMMETRIC;
    gc.shape = a;      gc.gripA = gripA;
    gc.shapeB = b;     gc.gripB = gripB;
    gc.axisRef = axisLine ? CMC_GRIP : axisRef;
    gc.axisShape = axisLine;
    box->geometricConstraints.push_back(gc);

    box->pendingConstraintWarning.clear();
    // Çözerken eksen bir ŞEKİLSE tümüyle DONDURULUR: kullanıcının sezgisi "eksen
    // yerinde kalsın, noktalar ona göre hizalansın".
    //
    // Eksen X/Y ekseni ise dondurulacak şekil YOKTUR — burada `a`'yı dondurmak
    // ÖLÇÜLEN BİR HATAYDI: kullanıcının asıl kullanım durumunda (BİR ÇİZGİNİN
    // İKİ UCU, X/Y eksenine göre) iki nokta da AYNI şekle ait olduğu için o şekli
    // dondurmak serbest kanal BIRAKMIYOR ve kısıtlama hep "çelişki" diye
    // reddediliyordu. addHorizontal/addVertical ile aynı kalıp doğrusu:
    // çapa var, donmuş şekil yok.
    //
    // UZAK AYNA NOKTASI (2026-11-29, metamorfik tohum 16). Bir şeklin noktasını uzaktaki bir noktanın aynasına bağlamak büyük
    // sıçrama ister (ölçüldü: serbest dikdörtgenin köşesi bir daire merkezinin aynasına, 72 birim). LM bozuk başlangıçtan
    // A'da çözüyor, aynada "çelişiyor" diyordu — oysa çözüm vardı. Eski deneme REDDEDERSE ikinci bir başlangıç tahmini
    // denenir: noktanın ÇAKIŞIKLIKLA bağlı kümesi (dikdörtgenin dört kenarı) hedefe — öbür noktanın eksene göre aynasına —
    // RİJİT ötelenir, sonra çözülür (önce b, sonra a). Ölçüldü: tohum 16'da iki yönde de çözüyor (dikdörtgen kümesi bir
    // Mesafe ile eksen çizgisine bağlı olduğundan approachByDrag'ın rijit dalına girmiyor, sürükleme hedefe 13 kala takılıyordu).
    // Sıra BİLEREK eski deneme önce: kabul ettiği her sonuç aynen kalır ("kısıta katılmayan uç yerinde kalır" kuralı,
    // test_ui_mirror_and_symmetric — öteleme önce olsaydı serbest çizgi bütünüyle kayardı).
    const std::string msg = TR("Bu simetri başka kısıtlamalarla çelişiyor. Kısıtlamalardan birini kaldırın.", "This symmetry conflicts with other constraints. Remove one of the constraints.");
    std::vector<Shape*> sub;
    ConstraintSolver::collectSubgraph(box, a, sub);
    const std::vector<double> original = ConstraintSolver::snapshotSubgraph(sub);
    if (ConstraintSolver::solveConsistentOrReject(box, a, axisLine, axisLine != nullptr, NONE, msg)) return true;
    auto mirrorOf = [&](Shape* s, ShapeType g, double& x, double& y) {
        double px2, py2;
        if (!CoincidentConstraint::getGripPosition(box, s, g, px2, py2)) return false;
        if (auto* axis = dynamic_cast<Line*>(axisLine)) {
            const double ax = axis->x1, ay = axis->y1, dx = axis->x2 - ax, dy = axis->y2 - ay, L2 = dx * dx + dy * dy;
            if (L2 < 1e-18) return false;
            const double t = ((px2 - ax) * dx + (py2 - ay) * dy) / L2;
            x = 2 * (ax + t * dx) - px2; y = 2 * (ay + t * dy) - py2;
        } else if (axisRef == CMC_AXIS_X) { x = px2; y = -py2; }
        else { x = -px2; y = py2; }
        return true;
    };
    auto shiftAttempt = [&](Shape* mover, ShapeType mg, Shape* fixed, ShapeType fg) {
        ConstraintSolver::restoreSubgraph(sub, original);
        const std::vector<Shape*> cluster = CoincidentConstraint::coincidentCluster(box->coincidentGroups, mover);
        if (std::find(cluster.begin(), cluster.end(), fixed) != cluster.end()) return false;
        if (axisLine && std::find(cluster.begin(), cluster.end(), axisLine) != cluster.end()) return false;
        double gx, gy, tx, ty;
        if (!CoincidentConstraint::getGripPosition(box, mover, mg, gx, gy) || !mirrorOf(fixed, fg, tx, ty)) return false;
        if (std::hypot(tx - gx, ty - gy) < 1e-9) return false;   // eski denemeyle aynı başlangıç
        for (Shape* s : cluster) ShapeRepository::translateOneShapeBy(s, tx - gx, ty - gy);
        box->pendingConstraintWarning.clear();
        return ConstraintSolver::solveConsistentOrReject(box, a, axisLine, axisLine != nullptr, NONE, msg);
    };
    if (a != b && (shiftAttempt(b, gripB, a, gripA) || shiftAttempt(a, gripA, b, gripB))) return true;
    ConstraintSolver::restoreSubgraph(sub, original);
    box->geometricConstraints.pop_back();
    box->pendingConstraintWarning.clear();
    box->reportConstraintConflict(msg);
    return false;
}

// Bir alt-grafın AÇIKLIĞI: içindeki şekilleri saran kutunun köşegeni. Ölçek birimi
// olarak kullanılır — "ne kadar uzağa gitti?" sorusu ancak çizimin kendi büyüklüğüne
// oranlanarak çizim ölçeğinden BAĞIMSIZ sorulabilir (aynı gerekçe: kDragConvergedRatio).
static double subgraphSpanOf(const std::vector<Shape*>& sub) {
    double minX = 0, minY = 0, maxX = 0, maxY = 0;
    bool any = false;
    auto acc = [&](double x, double y) {
        if (!any) { minX = maxX = x; minY = maxY = y; any = true; return; }
        minX = std::min(minX, x); maxX = std::max(maxX, x);
        minY = std::min(minY, y); maxY = std::max(maxY, y);
    };
    for (Shape* s : sub) {
        if (!s) continue;
        IntersectionData d = s->getIntersectionData();
        switch (d.category) {
            case CAT_LINE:
                acc(d.line.x1, d.line.y1); acc(d.line.x2, d.line.y2); break;
            case CAT_ARC:
                acc(d.arc.cx - d.arc.radius, d.arc.cy - d.arc.radius);
                acc(d.arc.cx + d.arc.radius, d.arc.cy + d.arc.radius); break;
            // Halka/elips eskiden atlanıyordu: halka+yay sahnesinde açıklık yalnızca yayınki
            // çıkıyor, meşru bir Eş Merkezli ayarı "kaçak" sanılıyordu (2026-11-03).
            case CAT_RING:
                acc(d.ring.cx - d.ring.radius, d.ring.cy - d.ring.radius);
                acc(d.ring.cx + d.ring.radius, d.ring.cy + d.ring.radius); break;
            case CAT_ELLIPSE:
                acc(d.ellipse.cx - d.ellipse.rx, d.ellipse.cy - d.ellipse.ry);
                acc(d.ellipse.cx + d.ellipse.rx, d.ellipse.cy + d.ellipse.ry); break;
            case CAT_POINT:
                acc(d.point.x, d.point.y); break;
            default: break;
        }
    }
    if (!any) return 0.0;
    return std::hypot(maxX - minX, maxY - minY);
}

// `snapshotSubgraph` düzenindeki iki anlık görüntü arasındaki EN BÜYÜK kanal kayması.
// Yayın 4. ve 5. kanalları (başlangıç AÇISI ve SÜPÜRME) uzunluk DEĞİLDİR, ölçüye katılmaz.
static double maxChannelShift(const std::vector<Shape*>& sub, const std::vector<double>& before) {
    std::vector<double> now = ConstraintSolver::snapshotSubgraph(sub);
    if (now.size() != before.size()) return 0.0;
    size_t k = 0;
    double worst = 0.0;
    for (Shape* s : sub) {
        const int n = ConstraintSolver::channelCountFor(s);
        const bool isArc = (dynamic_cast<Arc*>(s) != nullptr);
        for (int i = 0; i < n && k + (size_t)i < now.size(); ++i) {
            if (isArc && (i == 3 || i == 4)) continue;     // açı kanalları: uzunluk değil
            worst = std::max(worst, std::fabs(now[k + (size_t)i] - before[k + (size_t)i]));
        }
        k += (size_t)n;
    }
    return worst;
}

// TEĞETLİK "KAÇAK" EŞİĞİ — çözümün alt-graf açıklığına oranı.
//
// NEDEN VAR (ölçülen kullanıcı senaryosu, 2026-09-02): X eksenine çakışık merkezli,
// yarıçapı 20 ÖLÇÜYLE sabitlenmiş bir daire, y≈30'da duran NEREDEYSE YATAY bir çizgiye
// (eğim 0.0069) teğet yapılmak istendi. Çizgi DONDURULDUĞU ve dairenin merkezi eksene
// pinli + yarıçapı ölçülü olduğu için geriye TEK serbest kanal kalıyor: cx. Ama teğetlik
// residual'ı cx'e göre yalnızca 0.0069 eğimle değişiyor — yani 11.5 birimlik açığı
// kapatmak için merkezi 1534 birim KAYDIRMAK gerekiyor. Çözücü bunu "başarı" sayıp
// commit etti; kullanıcı daireyi ekranda göremediği için *"daire yok oldu"* diye
// bildirdi (cihaz kaydında merkez x = 1574.411, host repro'su birebir aynı sayıyı verdi).
//
// Çözüm YANLIŞ DEĞİL, YAKIN DEĞİL: teğetlik matematiksel olarak sağlanıyor ama
// kullanıcının istediği yerde değil. Ölçüt bu yüzden "çelişki" değil UZAKLIK: şekil
// çizimin kendi açıklığının kaç katı kadar yer değiştirdi?
//
// DEĞERİN SEÇİMİ: hatalı senaryoda oran 1534/275 = 5.6. Meşru bir teğetlik ayarı
// (daireyi çizgiye değdirmek) alt-grafın açıklığının İÇİNDE kalır — açıklık zaten
// hem daireyi hem çizgiyi kapsıyor, dolayısıyla aradaki boşluğu da içeriyor. 2.0
// rahat bir güvenlik payı bırakıyor; test paketindeki hiçbir meşru teğetlik bu
// eşiğe yaklaşmıyor.
static constexpr double kTangentRunawaySpanFactor = 2.0;

// TEĞETLİK ÇÖKMESİ eşiği — iki dairenin merkez mesafesinin ORTALAMA YARIÇAPA oranı.
//
// NEDEN AYRI BİR ÖLÇÜT (ölçülen kullanıcı senaryosu, 2026-09-02, kaçak düzeltmesinden
// SONRA gelen ikinci bildirim): aynı slot kurulumunda İKİNCİ daire de aynı çizgiye teğet
// yapılınca daire uzağa FIRLAMADI — birincinin TAM ÜSTÜNE oturdu (ikisi de (24.034, 0),
// yarıçap 18, merkez arası 0.000; cihaz kaydından okundu, host'ta birebir üretildi).
// Kullanıcı yine "daire yok oldu" diye gördü. Kayma küçük olduğu için kaçak eşiği
// (yukarısı) bunu GÖREMEZ; ölçüt bu yüzden "ne kadar uzağa gitti" değil, "üst üste mi
// bindiler".
//
// NEDEN KAÇINILMAZDI: iki daire eş yarıçaplı, iki merkez de X ekseninde, ikisi de AYNI
// çizgiye ve çizginin AYNI TARAFINA teğet. Merkez-doğru mesafesi cx'in DOĞRUSAL bir
// fonksiyonu olduğundan `|d(cx)| = r` denkleminin her tarafta TEK kökü var — çizgi
// donmuşken iki daire aynı noktaya gitmek ZORUNDA. Çözüm ancak ÇİZGİ oynayabilirse
// (yataya dönerse) ayrık kalır.
//
// DEĞERİN SEÇİMİ: 0.05 "gözle ayırt edilemeyecek kadar üst üste" demek (r=18 için 0.9
// birim). Meşru bir teğetlik ayarı iki daireyi bu kadar üst üste bindirmez; gerçekten
// üst üste olmaları istenen tek durum Eş Merkezli'dir ve o çift zaten dışlanıyor
// (bkz. collectSlotPairs).
static constexpr double kTangentCollapseRatio = 0.05;

// Alt-graftaki, ORTAK EN AZ BİR çizgiye teğet daire çiftleri.
// (Kalıcı gauge kuralı "en az İKİ ortak teğet" ister — o şart çözücünün SICAK yolunda
// perf için var; burada tek atımlık bir kullanıcı eylemi ölçülüyor.)
static std::vector<std::pair<Shape*, Shape*>> tangentPeerPairs(ShapeBox* box,
                                                               const std::vector<Shape*>& sub,
                                                               Shape* circle) {
    std::set<Shape*> subSet(sub.begin(), sub.end());
    std::vector<std::pair<Shape*, Shape*>> peers;
    ConstraintSolver::collectSlotPairs(box, subSet, peers, /*minSharedTangents=*/1, circle);
    return peers;
}

static std::vector<double> peerDistances(const std::vector<std::pair<Shape*, Shape*>>& peers) {
    std::vector<double> d;
    d.reserve(peers.size());
    for (const auto& pr : peers) {
        double ax, ay, ar, bx, by, br;
        GeometricConstraints::getCircleData(pr.first,  ax, ay, ar);
        GeometricConstraints::getCircleData(pr.second, bx, by, br);
        d.push_back(std::hypot(bx - ax, by - ay));
    }
    return d;
}

// ÖNCEDEN ayrık olup ŞİMDİ üst üste binmiş çiftler.
static std::vector<std::pair<Shape*, Shape*>> collapsedPeerPairs(
        const std::vector<std::pair<Shape*, Shape*>>& peers, const std::vector<double>& before) {
    std::vector<std::pair<Shape*, Shape*>> out;
    const std::vector<double> now = peerDistances(peers);
    for (size_t i = 0; i < peers.size() && i < before.size() && i < now.size(); ++i) {
        double ax, ay, ar, bx, by, br;
        GeometricConstraints::getCircleData(peers[i].first,  ax, ay, ar);
        GeometricConstraints::getCircleData(peers[i].second, bx, by, br);
        const double overlapEps = kTangentCollapseRatio * 0.5 * ((double)ar + (double)br);
        if (before[i] > overlapEps && now[i] < overlapEps) out.push_back(peers[i]);
    }
    return out;
}

// Teğete EN KISA YOL: oynayacak daire (eş merkezlileri ve noktalarıyla, boyu değişmeden) referansa dik ötelenir; çözücü sağlanmış
// durumla başlar (Yatay/Dikey/Paralel'deki "önce niyete götür" ile aynı fikir).
//
// NEDEN (2026-12-23, ölçüldü): çözücünün adımı x, y ve yarıçap kanallarına boşluktan EŞİT pay verir (Marquardt ölçeği); az eğik
// çizgide x'in etkisi küçük olduğundan payını tutturmak için daireyi yana fırlatıyordu: 40 birim boşluk, 8° eğimde 93, 3°'de
// 254 birim yana; yatayda da yarıçap 20 → 40, eş merkezli bir daire bağlıyken 20 → 50.
//
// false (sahneye dokunulmamış): daire eksene, sabit noktaya, çizgiye ya da başka bir teğete bağlı — eski yol çalışır.
// Son öğe yeni teğet kısıtı olmalı.
static bool translateToTangent(ShapeBox* box, Shape* moving, Shape* fixed, const std::string& msg) {
    double cx, cy, r, nx, ny, shift;
    if (!GeometricConstraints::getCircleData(moving, cx, cy, r)) return false;
    double fx, fy, fr;
    if (auto* l = dynamic_cast<Line*>(fixed)) {
        const double dx = l->x2 - l->x1, dy = l->y2 - l->y1, len = std::hypot(dx, dy);
        if (len < 1e-6) return false;
        nx = -dy / len; ny = dx / len;
        const double d = (cx - l->x1) * nx + (cy - l->y1) * ny;
        shift = (d >= 0.0 ? r : -r) - d;
    } else if (GeometricConstraints::getCircleData(fixed, fx, fy, fr)) {
        const double d = std::hypot(cx - fx, cy - fy);
        if (d < 1e-6) return false;     // eş merkezli: yön yok
        nx = (cx - fx) / d; ny = (cy - fy) / d;
        shift = (box->geometricConstraints.back().sideSign < 0.0f ? std::fabs(fr - r) : fr + r) - d;
    } else return false;
    if (std::fabs(shift) < 1e-9) return false;

    const GeometricConstraint tangent = box->geometricConstraints.back();
    box->geometricConstraints.pop_back();
    std::vector<Shape*> comp;
    ConstraintSolver::collectSubgraph(box, moving, comp);
    box->geometricConstraints.push_back(tangent);
    if (std::find(comp.begin(), comp.end(), fixed) != comp.end()) return false;
    // Yalnız daire ve onunla gelen eş merkezli daireler / noktalar. Çizgiye ya da başka bir teğete bağlıysa eski yol: ölçüldü,
    // iki çizgi arasına daire oturtulurken İLK çizgi, köşesine daire bağlı dikdörtgen de topluca 50–60 birim sürükleniyordu.
    double mx, my, mr;
    for (Shape* s : comp)
        if (!dynamic_cast<Point*>(s) && !GeometricConstraints::getCircleData(s, mx, my, mr)) return false;
    for (size_t i = 0; i + 1 < box->geometricConstraints.size(); ++i) {
        const auto& gc = box->geometricConstraints[i];
        if (gc.type == GC_TANGENT && std::find(comp.begin(), comp.end(), gc.shape) != comp.end()) return false;
    }

    const std::vector<double> before = ConstraintSolver::snapshotSubgraph(comp);
    std::vector<double> target = before;
    size_t k = 0;
    for (Shape* s : comp) {
        const size_t n = ConstraintSolver::snapshotSubgraph({s}).size();
        target[k] += shift * nx; target[k + 1] += shift * ny;   // öbür kanallar yarıçap / açı
        k += n;
    }
    ConstraintSolver::restoreSubgraph(comp, target);
    bool consistent = false;
    const bool ok = ConstraintSolver::solveAndCommitOrReject(box, fixed, fixed, true, NONE, msg, nullptr, &consistent);
    // Zemine bağlı bir şey varsa çözücü onu geri çeker: öteleme tutmamış demektir.
    const double tol = 1e-6 * std::max(1.0, subgraphSpanOf(comp));
    if (ok && consistent && maxChannelShift(comp, target) <= tol) return true;
    ConstraintSolver::restoreSubgraph(comp, before);
    box->pendingConstraintWarning.clear();
    return false;
}

bool GeometricConstraints::addTangent(ShapeBox* box, Shape* a, Shape* b, bool solveNow) {
    if (!box || a == b) return false;
    double cx, cy, r;
    bool aIsCircle = getCircleData(a, cx, cy, r), bIsCircle = getCircleData(b, cx, cy, r);
    bool aIsLine = dynamic_cast<Line*>(a) != nullptr, bIsLine = dynamic_cast<Line*>(b) != nullptr;
    if (!aIsCircle && !bIsCircle) return false;
    if (!(aIsCircle || aIsLine) || !(bIsCircle || bIsLine)) return false;
    if (hasGeometricConstraintPair(box, a, b, GC_TANGENT)) return false;

    box->geometricConstraints.push_back({GC_TANGENT, a, b});
    // Daire-daire: İÇ mi DIŞ mı teğet, o anki geometriye hangisi daha yakınsa (bkz.
    // GeometricConstraint::sideSign, ConstraintResiduals GC_TANGENT). Kullanıcı şekli
    // yaklaşık çiziyor; iç teğet çizilen kapak dış yayın içinde durur.
    if (aIsCircle && bIsCircle) {
        double ax, ay, ar, bx, by, br;
        getCircleData(a, ax, ay, ar);
        getCircleData(b, bx, by, br);
        const double d = std::hypot((double)ax - bx, (double)ay - by);
        const double ext = std::fabs(d - ((double)ar + br));
        const double in  = std::fabs(d - std::fabs((double)ar - br));
        // Eşit yarıçapta iç teğet = iki dairenin ÜST ÜSTE binmesi (anlamsız): dış teğet.
        // (Merkezinden geçen eksende aynalanan yay eş merkezli ve eş yarıçaplı doğar —
        // test_mirror_through_arc_center_yields_concentric_copy_tangent_resolves.)
        const bool equalR = std::fabs((double)ar - br) <= 1e-3 * std::max((double)ar, (double)br);
        if (in < ext && !equalR) box->geometricConstraints.back().sideSign = -1.0f;
    }
    if (!solveNow) return true;
    box->pendingConstraintWarning.clear();
    const std::string conflictMsg =
            TR("Bu teğetlik başka kısıtlamalarla çelişiyor. Kısıtlamalardan birini kaldırın.", "This tangency conflicts with other constraints. Remove one of the constraints.");

    // ► "Önce" durumu — İKİ ayrı bozulma ölçütü için (bkz. kTangentRunawaySpanFactor ve
    //   kTangentCollapseRatio). İkisi de aynı kök nedenin iki yüzü: donmuş çizgi,
    //   dairenin geriye kalan serbestliğini teğetlik yüzeyine neredeyse TEĞET bırakıyor.
    std::vector<Shape*> sub;
    ConstraintSolver::collectSubgraph(box, a, sub);
    const std::vector<double> beforeGeom = ConstraintSolver::snapshotSubgraph(sub);
    const double span = subgraphSpanOf(sub);
    const double budget = span * kTangentRunawaySpanFactor;
    // YALNIZCA yeni kısıtlanan daireyi içeren çiftler izleniyor: çöken şekil odur.
    const std::vector<std::pair<Shape*, Shape*>> peers =
            tangentPeerPairs(box, sub, aIsCircle ? a : b);
    const std::vector<double> peerBefore = peerDistances(peers);
    auto ranAway = [&]() { return span > 1e-6 && maxChannelShift(sub, beforeGeom) > budget; };

    // BİRİNCİ DENEME — çizgi (varsa) tümüyle DONDURULUR: kullanıcının sezgisi
    // "çizgi referans, daire ona gelsin". Normal durumda istenen davranış budur.
    Shape* fixed = aIsLine ? a : (bIsLine ? b : a);
    if (translateToTangent(box, fixed == a ? b : a, fixed, conflictMsg)) {
        if (!ranAway() && collapsedPeerPairs(peers, peerBefore).empty()) return true;
        ConstraintSolver::restoreSubgraph(sub, beforeGeom);
        box->pendingConstraintWarning.clear();
    }
    // "Kabul edildi" yetmez, kısıtlamalar SAĞLANMIŞ olmalı (2026-11-06, bağlantı kolu):
    // tam kısıtlı göbeğe teğete YAKIN çizilmiş çizgide donuk denemenin çözümü yok ama
    // artık (0.66 açık) mutlak 1.0 eşiğinin altında kalıyordu — istek kabul ediliyor,
    // göbek orijinden kayıyor, yarıçap 15.33 oluyor ve çizgi serbest bırakılmıyordu.
    bool firstConsistent = false;
    const bool firstOk =
            ConstraintSolver::solveAndCommitOrReject(box, fixed, fixed, true, NONE, conflictMsg,
                                                     nullptr, &firstConsistent) && firstConsistent;
    std::vector<std::pair<Shape*, Shape*>> collapsed;
    if (firstOk) {
        collapsed = collapsedPeerPairs(peers, peerBefore);
        if (!ranAway() && collapsed.empty()) return true;
    }
    // ► BİRİNCİ DENEMENİN REDDİ ARTIK SON SÖZ DEĞİL (2026-09-04, kullanıcı bildirimi:
    //   "sample_3 projesindeki çizgiyi dairelere teğet yapamıyorum").
    //   Eskiden birinci deneme ÇELİŞKİ ile dönerse hemen vazgeçiliyordu; o karar
    //   "reddetme semantiğini değiştirmeyelim" gerekçesiyle bilinçli alınmıştı ve
    //   YANLIŞ ÇIKTI: reddedilen şey çelişki değil, DONDURMANIN kendisiydi.
    //   Ölçülen sahne (cihazdan çekilen sample_3.json): 7 daire — merkezleri
    //   orijine/X eksenine pinli, yarıçapları ölçülü, aralarında mesafe ve eş yarıçap
    //   var; yani her dairenin serbest kanal sayısı SIFIR. Çizgi de donunca sistemde
    //   HİÇ bilinmeyen kalmıyor, 17.96 birimlik teğetlik açığı kapanamıyor ve istek
    //   "başka kısıtlamalarla çelişiyor" diye reddediliyordu — oysa çelişki yok:
    //   çizgi serbest bırakılınca çözüm TAM oturuyor (dist = r = 38.000000, daireler
    //   kılını kıpırdatmıyor). Tam kısıtlı bir gövdeye çizgi teğet etmek bu çizimin
    //   ASIL kullanım biçimi olduğu için birinci denemenin reddi artık yalnızca
    //   "çizgiyi dondurma tercihi tutmadı" demek: ikinci deneme koşuyor.
    //   Reddetme semantiği KORUNUYOR — gerçek çelişkide ikinci deneme de başarısız
    //   olur ve istek aynı mesajla, geometriye dokunmadan reddedilir.

    // İKİNCİ DENEME — hiçbir şey donmuyor. Çizgi de oynayabildiği için:
    //   - KAÇAKTA en yakın çözüm yeniden yakına düşüyor (daire 40 -> 42.554),
    //   - ÇÖKMEDE çizgi YATAYA dönerek iki daireyi ayrı tutuyor (ölçülen: c0 -30 ->
    //     -41.897, c1 24.034 -> 12.181, çizgi y = 18.00; merkez arası 54.03 -> 54.08
    //     KORUNUYOR — kullanıcının kurmaya çalıştığı slot).
    // Çökmüş çift, o çözüme ÖZGÜ bir gauge satırı olarak veriliyor: onsuz çizginin
    // dönmesi en-küçük-kareler için "pahalı" kalıyor ve daireler yine üst üste biniyor
    // (ölçüldü: merkez arası 0.000).
    //
    // Bu, sistemin kendi mimari kararıyla da tutarlı: "Line asla taşınmaz" sabit kuralı
    // zaten global çözücüye geçilirken KALDIRILMIŞTI (bkz. CONTEXT.md, master/slave
    // tarihçesi) — buradaki donma o kuralın son kalıntısı.
    ConstraintSolver::restoreSubgraph(sub, beforeGeom);
    box->pendingConstraintWarning.clear();
    const bool ok = ConstraintSolver::solveAndCommitOrReject(
            box, a, nullptr, false, NONE, conflictMsg, collapsed.empty() ? nullptr : &collapsed);
    if (!ok || ranAway() || !collapsedPeerPairs(peers, peerBefore).empty()) {
        ConstraintSolver::restoreSubgraph(sub, beforeGeom);
        box->geometricConstraints.pop_back();
        // İki AYRI başarısızlık, iki AYRI mesaj: çözücü hiç çözemediyse bu gerçekten
        // bir çelişkidir (solveAndCommitOrReject zaten conflictMsg'i yazdı); çözdü ama
        // şekli uçurduysa/üst üste bindirdiyse kullanıcıya YAPILACAK ŞEYİ söylüyoruz.
        if (ok) {
            box->reportConstraintConflict(
                    TR("Bu teğetlik şekli yok ederdi (daire çizimin dışına taşar ya da başka bir "
                    "dairenin üstüne biner) ve uygulanmadı. Çizgiyi yatay/paralel yapın ya da "
                    "kısıtlamalardan birini kaldırıp yeniden deneyin.", "This tangency would destroy the shape (the circle would leave the drawing or land on top of another circle) and was not applied. Make the line horizontal/parallel, or remove one of the constraints and try again."));
        }
        return false;
    }
    return true;
}
