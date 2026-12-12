#include "CoincidentConstraint.h"
#include "GeometricConstraints.h"
#include "../../storage/ShapeRepository.h"
#include "../solver/ConstraintSolver.h"
#include "../../ShapeBox.h"
#include "../../utils/Geometry.h"
#include <algorithm>
#include <cmath>
#include <set>
#include "../../utils/Lang.h"

// (shape,type) grip'i ZATEN sabit bir konuma bağlı mı — ya doğrudan GC_FIXED_POINT
// ile, ya da eksen/orijin pinli bir CoincidentGroup'un üyesi olarak. addCoincident
// bunu MERGE'DEN ÖNCE (linkCoincident'ten önce) sormalı — merge'den SONRA iki taraf
// da AYNI gruba düşüp "hangisi zaten pinliydi" ayrımı kaybolur.
static bool hasHardPositionPin(const ShapeBox* box, Shape* s, ShapeType type) {
    for (const auto& gc : box->geometricConstraints)
        if (gc.type == GC_FIXED_POINT && gc.shape == s && gc.gripA == type) return true;
    int idx = box->findGroupFor(s, type);
    return idx != -1 && box->coincidentGroups[idx].pin != CMC_GRIP;
}

// (shape,type) grip'inin GC_FIXED_POINT hedefi VARSA true döner. Yalnızca iki YENİ
// GC_FIXED_POINT hedefinin FARKLI olup olmadığını karşılaştırmak için (bkz.
// addCoincident) — eksen/orijin pinleriyle karşılaştırma YAPMAZ (o zaten
// linkCoincident'in kendi pin-uyumsuzluğu kontrolünde ele alınıyor).
static bool getFixedPointTarget(const ShapeBox* box, Shape* s, ShapeType type, double& outX, double& outY) {
    for (const auto& gc : box->geometricConstraints)
        if (gc.type == GC_FIXED_POINT && gc.shape == s && gc.gripA == type) {
            outX = gc.value; outY = gc.valueY;
            return true;
        }
    return false;
}

bool CoincidentConstraint::getGripPosition(const ShapeBox* box, Shape* shape, ShapeType type, double& outX, double& outY) {
    if (!shape) return false;
    if (auto* line = dynamic_cast<Line*>(shape)) {
        if (type == START_POINT) { outX = line->x1; outY = line->y1; return true; }
        if (type == END_POINT)   { outX = line->x2; outY = line->y2; return true; }
    } else if (auto* arc = dynamic_cast<Arc*>(shape)) {
        if (type == CENTER_POINT_ARC) { outX = arc->getCenterX(); outY = arc->getCenterY(); return true; }
        if (type == START_POINT)      { outX = arc->body->getStartX(); outY = arc->body->getStartY(); return true; }
        if (type == END_POINT)        { outX = arc->body->getEndX();   outY = arc->body->getEndY();   return true; }
    } else if (auto* ring = dynamic_cast<Ring*>(shape)) {
        if (type == CENTER_POINT_RING) { outX = ring->x; outY = ring->y; return true; }
    } else if (auto* point = dynamic_cast<Point*>(shape)) {
        if (type == BODY_POINT) { outX = point->x; outY = point->y; return true; }
    } else if (auto* ellipse = dynamic_cast<Ellipse*>(shape)) {
        if (type == CENTER_POINT_ELLIPSE) { outX = ellipse->cx; outY = ellipse->cy; return true; }
    }
    return false;
}

std::vector<CoincidentConstraint::GripRef> CoincidentConstraint::getAllGripRefs(const ShapeBox* box, Shape* exclude) {
    std::vector<GripRef> grips;
    if (!box) return grips;
    for (Shape* s : box->shapes) {
        if (s == exclude) continue;
        // Gizli yardımcı geometri snap hedefi olmaz: parmak görünmeyen bir grip'e
        // yapışırsa kullanıcı çizginin neden oraya kaydığını göremez.
        if (!s->isVisible()) continue;
        if (s->getIntersectionData().category == CAT_POINT) continue;
        if (auto* line = dynamic_cast<Line*>(s)) {
            grips.push_back({line->x1, line->y1, s, START_POINT});
            grips.push_back({line->x2, line->y2, s, END_POINT});
        } else if (auto* arc = dynamic_cast<Arc*>(s)) {
            grips.push_back({arc->getCenterX(), arc->getCenterY(), s, CENTER_POINT_ARC});
            if (!arc->body->is_fullCircle()) {
                grips.push_back({arc->body->getStartX(), arc->body->getStartY(), s, START_POINT});
                grips.push_back({arc->body->getEndX(),   arc->body->getEndY(),   s, END_POINT});
            }
        } else if (auto* ring = dynamic_cast<Ring*>(s)) {
            grips.push_back({ring->x, ring->y, s, CENTER_POINT_RING});
        } else if (auto* point = dynamic_cast<Point*>(s)) {
            grips.push_back({point->x, point->y, s, BODY_POINT});
        } else if (auto* ellipse = dynamic_cast<Ellipse*>(s)) {
            grips.push_back({ellipse->cx, ellipse->cy, s, CENTER_POINT_ELLIPSE});
        }
    }
    grips.push_back({0.0, 0.0, nullptr, NONE}); // Orijin
    return grips;
}

std::vector<std::pair<double,double>> CoincidentConstraint::getAllGripPositions(const ShapeBox* box, Shape* exclude) {
    std::vector<std::pair<double,double>> grips;
    for (const auto& g : getAllGripRefs(box, exclude)) grips.push_back({g.x, g.y});
    return grips;
}

bool CoincidentConstraint::hasAxisPinnedGrip(const ShapeBox* box, Shape* shape) {
    if (!box || !shape) return false;
    for (const auto& g : box->coincidentGroups) {
        if (g.pin == CMC_GRIP) continue;
        for (const auto& m : g.members) {
            if (m.first == shape) return true;
        }
    }
    return false;
}

bool CoincidentConstraint::isBodyDragBlockedByPin(const ShapeBox* box, Shape* shape, ShapeType part) {
    // 2026-11-16 (50. teknik resim, KULLANICI KARARI): hiçbir pin gövde sürüklemesini engellemez (bkz. başlık).
    (void)box; (void)shape; (void)part;
    return false;
}

void CoincidentConstraint::projectBodyDragOntoPinnedAxis(const ShapeBox* box, Shape* shape, ShapeType part) {
    if (!box || !shape) return;
    if (part != BODY_LINE && part != BODY_ARC && part != BODY_ELLIPSE) return;
    CoincidentMasterCategory axis = CMC_GRIP;
    ShapeType firstGrip = NONE;
    for (const auto& g : box->coincidentGroups) {
        if (g.pin == CMC_GRIP) continue;
        for (const auto& m : g.members) {
            if (m.first != shape) continue;
            if (g.pin == CMC_ORIGIN) return;              // orijin: gövde zaten engelli; çözücüye kalır
            if (axis == CMC_GRIP) { axis = g.pin; firstGrip = m.second; }
            else if (axis != g.pin) return;                // biri X, biri Y: rijit izdüşüm yok
        }
    }
    if (axis == CMC_GRIP) return;
    double gx, gy;
    if (!getGripPosition(box, shape, firstGrip, gx, gy)) return;
    const double dx = (axis == CMC_AXIS_Y) ? -gx : 0.0;
    const double dy = (axis == CMC_AXIS_X) ? -gy : 0.0;
    if (dx == 0.0 && dy == 0.0) return;
    if (part == BODY_LINE) {
        if (auto* l = dynamic_cast<Line*>(shape)) l->updateFromGrip(BODY_LINE, l->x1 + dx, l->y1 + dy, 0.0, 0.0);
    } else if (part == BODY_ARC) {
        if (auto* a = dynamic_cast<Arc*>(shape)) a->updateFromGrip(BODY_ARC, a->getCenterX() + dx, a->getCenterY() + dy, 0.0, 0.0);
    } else {
        if (auto* e = dynamic_cast<Ellipse*>(shape)) e->updateFromGrip(BODY_ELLIPSE, e->cx + dx, e->cy + dy, 0.0, 0.0);
    }
}

CoincidentMasterCategory CoincidentConstraint::gripPinCategory(const ShapeBox* box, Shape* shape, ShapeType type) {
    if (!box || !shape) return CMC_GRIP;
    int idx = findGroupFor(box, shape, type);
    if (idx < 0) return CMC_GRIP;
    return box->coincidentGroups[idx].pin;
}

int CoincidentConstraint::findGroupFor(const ShapeBox* box, Shape* shape, ShapeType type) {
    if (!box) return -1;
    for (int i = 0; i < (int)box->coincidentGroups.size(); i++) {
        for (const auto& m : box->coincidentGroups[i].members) {
            if (m.first == shape && m.second == type) return i;
        }
    }
    return -1;
}

std::vector<Shape*> CoincidentConstraint::coincidentCluster(const std::vector<CoincidentGroup>& groups, Shape* s) {
    std::vector<Shape*> out{s};
    for (size_t k = 0; k < out.size(); ++k)
        for (const auto& g : groups) {
            bool has = false;
            for (const auto& m : g.members) if (m.first == out[k]) { has = true; break; }
            if (!has) continue;
            for (const auto& m : g.members)
                if (std::find(out.begin(), out.end(), m.first) == out.end()) out.push_back(m.first);
        }
    return out;
}

bool CoincidentConstraint::addCoincident(ShapeBox* box, Shape* a, ShapeType aType, Shape* b, ShapeType bType) {
    if (!box || !a || !b) return false;
    double ax, ay, bx, by;
    // Her iki ucun da GERÇEKTEN bir 2D nokta konumu ifade ettiği doğrulanmalı — eskiden
    // sadece `a` kontrol ediliyordu. Aksi halde (örn. Ellipse'in RX_POINT/RY_POINT'i gibi
    // hiçbir konum eşlemesi olmayan tek-eksenli reshape grip'leri) linkCoincident SESSİZCE
    // "başarılı" bir grup oluşturuyordu, ama residual değerlendirmesi (readGripXY) o üye
    // için sessizce (0,0)'a düşüyordu — bu da grubun DİĞER (geçerli) üyesini SONRAKİ
    // herhangi bir sürüklemede orijine doğru çekmeye başlıyordu (2026-08-25, kullanıcı
    // bildirdi: "rx/ry noktasını bir çizgiyle çakışık yaptım, sonra çizgiyi sürükleyince
    // ucu orijine gitti" — sayısal repro ile doğrulandı).
    if (!getGripPosition(box, a, aType, ax, ay) || !getGripPosition(box, b, bType, bx, by)) {
        box->reportConstraintConflict(TR("Bu nokta çakışık kısıtlamasına katılamıyor.", "This point cannot take part in a coincident constraint."));
        return false;
    }

    // Taraflardan biri ZATEN sabit bir konuma bağlıysa (GC_FIXED_POINT ya da eksen/
    // orijin pini) — linkCoincident'in MERGE'İNDEN ÖNCE tespit edilmeli (merge'den
    // sonra ikisi de AYNI gruba düşüp hangisinin ÖNCEDEN pinli olduğu ayrımı kaybolur).
    // O taraf wholeShapeFixed ANCHOR olmalı, tıklama SIRASI (a/master, b/slave) DEĞİL —
    // aksi halde zaten-pinli nokta, YENİ eklenen (pinsiz) tarafın konumuyla
    // least-squares ORTALAMASINA çekiliyordu (2026-08-27, kullanıcı bulgusu: "sabit
    // noktanın konumu değişiyor" — sayısal repro ile doğrulandı, hem GC_FIXED_POINT
    // hem eksen/orijin pini için AYNI kök neden).
    bool aPinned = hasHardPositionPin(box, a, aType);
    bool bPinned = hasHardPositionPin(box, b, bType);

    // İki taraf da GC_FIXED_POINT taşıyıp hedefleri FARKLIYSA: matematiksel olarak
    // ikisi BİRDEN sağlanamaz (bir nokta iki farklı yerde olamaz) — linkCoincident'in
    // eksen/orijin-pin uyuşmazlığı reddiyle AYNI ruhta, sessizce bir uzlaşıya
    // (yanlış konum) düşmek yerine açıkça reddet.
    double afx, afy, bfx, bfy;
    if (getFixedPointTarget(box, a, aType, afx, afy) && getFixedPointTarget(box, b, bType, bfx, bfy) &&
        (std::fabs(afx - bfx) > 1e-4f || std::fabs(afy - bfy) > 1e-4f)) {
        box->reportConstraintConflict(
            TR("Bu iki nokta farklı sabit konumlara kısıtlanmış; aynı anda çakışık olamazlar. "
            "Kısıtlamalardan birini kaldırın.", "These two points are constrained to different fixed positions; they cannot be coincident at the same time. Remove one of the constraints."));
        return false;
    }

    box->pendingConstraintWarning.clear();
    // Çözücü ÇELİŞKİ bulursa grup yapısı ESKİ HALİNE dönmeli — linkCoincident üye
    // ekleyebilir, yeni grup açabilir ya da İKİ grubu birleştirip birini silebilir;
    // tek tek geri almak yerine grupların tamamının kopyası alınır (2026-08-28).
    std::vector<CoincidentGroup> savedGroups = box->coincidentGroups;
    // Kısıt listesi de saklanır: linkCoincident çakışıklığın KAPSADIĞI "Nokta Şekil Üzerinde"yi siler (fazlalık);
    // istek reddedilince o da geri gelmeli. Eskiden yalnız gruplar geri yükleniyordu → reddedilen işlem sahnede
    // geçmişe yazılmamış bir değişiklik bırakıyordu, geri al → yinele 12 ≠ 13 kısıt (2026-11-26, rastgele senaryo
    // tohum 19; docs/history/h6 H).
    std::vector<GeometricConstraint> savedGcs = box->geometricConstraints;
    if (!linkCoincident(box, a, aType, b, bType)) return false;

    // Diğer TÜM kısıtlama tipleriyle (addParallel, addTangent, addLength, ...) AYNI
    // desen: çözüm çelişkiliyse geometriyi HİÇ commit etme, kısıtlamayı geri al ve
    // kullanıcıyı uyar. Eskiden burada solveConstraints'in dönüşü YOK SAYILIP koşulsuz
    // commit ediliyordu; tam kısıtlı bir parçada çakışıklık istenince (2026-08-28
    // flanş senaryosu) çözücü sessizce bir "uzlaşı"ya düşüyordu: nokta hedefe hiç
    // ulaşmıyor, parçanın GERİ KALANI kayıyor (sabit nokta bile ihlal ediliyor),
    // hiçbir uyarı çıkmıyor ve şekil hâlâ "tam kısıtlı" (yeşil) görünüyordu.
    // Anchor (donan taraf) seçimi KADEMELİ denenir. Tek bir denemeyle yetinmek
    // MEŞRU istekleri de reddederdi: "a'yı dondur, b'yi taşı" ancak b HAREKET
    // EDEBİLİYORSA çözülür — b zaten tam kısıtlıysa (ör. ölçülerle konumlanmış bir
    // delik) çözüm yoktur, oysa AYNI istek ters anchor'la ("b'yi dondur, a'yı taşı")
    // pekâlâ sağlanabilir. Kullanıcının niyeti tıklama sırasından bağımsız olarak
    // "bu iki nokta çakışsın"dır; sıra yalnızca hangi tarafın yerinde kalmasının
    // TERCİH edildiğini söyler. Sıra: tercih edilen taraf → diğer taraf → hiçbiri
    // (en az hareket). Hiçbiri çözemiyorsa istek GERÇEKTEN çelişkilidir.
    Shape* preferred = (bPinned && !aPinned) ? b : a;
    Shape* other     = (preferred == a) ? b : a;
    // DONUK denemeler yalnızca kısıtlamaları GERÇEKTEN sağlarsa başarılıdır (Teğet/Paralel
    // ile aynı ders — bkz. GeometricConstraints.cpp solvePairOrReject). 2026-11-07, eğik
    // kanallı plaka: önce serbest daire merkezine, sonra TAM KISITLI kanal ekseninin ucuna
    // dokunulunca daire dondu; tam kısıtlı çizgi uca ulaşamadı ama açık küçük (0.06)
    // olduğu için artık MUTLAK eşiğin (1.0) altında kaldı ve "başarılı" sayıldı: orijine
    // pinli ortak nokta 0.015 kaydı, 12'lik boy 11.998 oldu, çakışıklık bile sağlanmadı,
    // uyarı yok. Donmasız son deneme eski ölçütte kalır.
    std::vector<Shape*> sub;
    ConstraintSolver::collectSubgraph(box, preferred, sub);
    const std::vector<double> original = ConstraintSolver::snapshotSubgraph(sub);
    const std::string msg =
        TR("Bu noktalar çakışık yapılamıyor; başka kısıtlamalarla çelişiyor. "
        "Kısıtlamalardan birini kaldırın.", "These points cannot be made coincident; it conflicts with other constraints. Remove one of the constraints.");
    // K1 (2026-11-28): donuk tarafın ucu uzaktaysa öbür uç önce sürükleme kareleriyle ona götürülür — çakışıklık
    // henüz yokmuş gibi (grup/kısıt listesi bağlanmamış hâline alınır), sonra bağlı hâle dönülür. Bkz. approachByDrag.
    const std::vector<CoincidentGroup> linkedGroups = box->coincidentGroups;
    const std::vector<GeometricConstraint> linkedGcs = box->geometricConstraints;
    auto approach = [&](Shape* fixed) {
        if (!fixed) return;
        const bool aFrozen = fixed == a;
        Shape* mover = aFrozen ? b : a;
        const ShapeType moverType = aFrozen ? bType : aType, fixedType = aFrozen ? aType : bType;
        box->coincidentGroups = savedGroups;
        box->geometricConstraints = savedGcs;
        ConstraintSolver::approachByDrag(box, mover, moverType, fixed, [&](double& x, double& y) {
            return getGripPosition(box, fixed, fixedType, x, y);
        });
        box->coincidentGroups = linkedGroups;
        box->geometricConstraints = linkedGcs;
    };
    auto attempt = [&](Shape* fixed, bool approachFirst) {
        ConstraintSolver::restoreSubgraph(sub, original);
        if (approachFirst) approach(fixed);
        box->pendingConstraintWarning.clear();
        bool consistent = false;
        // Donmasız SON deneme de sağlamalı: eskiden onun tutarsız sonucu kabul ediliyordu (2026-11-25, docs/history/h6).
        const bool ok = ConstraintSolver::solveAndCommitOrReject(
            box, preferred, fixed, fixed != nullptr, NONE, msg, nullptr, &consistent);
        return ok && consistent;
    };
    // Yaklaşma yalnız başlangıç tahmini: sürükleme dalın ulaşılabilir sınırında takılabilir (metamorfik tohum 51: Döndür
    // kopyalarının köşeleri, uç hedefe 1e-3'te durdu; bir yönde tutarsız → ret, aynada kabul). Yaklaşmalı denemelerin hepsi
    // düşerse eski (yaklaşmasız) denemeler sırayla yapılır — yaklaşma eskiden kabul edilen bir isteği reddettiremez.
    // UZAK HEDEF — RİJİT KÜME ÖTELEMESİ (2026-11-29, metamorfik tohum 4; Simetri'deki tohum 16 düzeltmesinin eşi). Aynala
    // kopyası dikdörtgenin köşesini 130 birim öteki yay merkezine bağlamak: A'da kabul, aynada bütün denemeler "çelişiyor"
    // — çözüm vardı. Hepsi düşerse noktanın ÇAKIŞIKLIK kümesi (bağlanmamış gruplara göre) öbür noktaya rijit ötelenip donmasız
    // çözülür (önce b, sonra a). Eski denemeler önce: kabul ettikleri her sonuç aynen kalır; bu yalnız haksız reddi kurtarır.
    auto shiftAttempt = [&](Shape* mover, ShapeType mt, Shape* target, ShapeType tt) {
        ConstraintSolver::restoreSubgraph(sub, original);
        const std::vector<Shape*> cluster = coincidentCluster(savedGroups, mover);
        if (std::find(cluster.begin(), cluster.end(), target) != cluster.end()) return false;
        double gx, gy, tx, ty;
        if (!getGripPosition(box, mover, mt, gx, gy) || !getGripPosition(box, target, tt, tx, ty)) return false;
        if (std::hypot(tx - gx, ty - gy) < 1e-9) return false;   // eski denemelerle aynı başlangıç
        for (Shape* s : cluster) ShapeRepository::translateOneShapeBy(s, tx - gx, ty - gy);
        box->pendingConstraintWarning.clear();
        bool consistent = false;
        const bool ok = ConstraintSolver::solveAndCommitOrReject(box, preferred, nullptr, false, NONE, msg, nullptr, &consistent);
        return ok && consistent;
    };
    // NOKTANIN ÖBÜR TEMSİLCİLERİ (2026-12-04, metamorfik tohum 142). Dokunulan nokta bir köşeyse (çakışık grup) donuk
    // denemenin yaklaştırıp SÜRÜKLEDİĞİ temsilci parmağın hangi üyeyi yakaladığına bağlı: ölçüldü, aynı iki grubu birleştirmek
    // grubun Ring merkezi sürüklenince hep KABUL, aynı noktadaki yay ucu sürüklenince hep RET (yay süpürmesi donuk, iki ucu
    // başka daireye bağlı — sürüklemeyle hedefe gelemiyor; serbest denemeler ikisinde de düşüyor). Aynada parmak öbür üyeyi
    // yakalıyordu. Zincir düşerse iki noktanın (bağlanmadan önceki) gruplarındaki ÖBÜR şekiller sürüklenen ve donuk taraf
    // olarak denenir — zincirin sonunda: kabul edilen hiçbir sonuç değişmez, yalnız üye seçimine bağlı ret kurtarılır.
    auto memberAttempt = [&](Shape* fixed, ShapeType fixedType, Shape* mover, ShapeType moverType) {
        ConstraintSolver::restoreSubgraph(sub, original);
        box->coincidentGroups = savedGroups;
        box->geometricConstraints = savedGcs;
        ConstraintSolver::approachByDrag(box, mover, moverType, fixed, [&](double& x, double& y) {
            return getGripPosition(box, fixed, fixedType, x, y);
        });
        box->coincidentGroups = linkedGroups;
        box->geometricConstraints = linkedGcs;
        box->pendingConstraintWarning.clear();
        bool consistent = false;
        const bool ok = ConstraintSolver::solveAndCommitOrReject(box, preferred, fixed, true, NONE, msg, nullptr, &consistent);
        return ok && consistent;
    };
    auto otherMembers = [&](Shape* s, ShapeType t, Shape* mover, ShapeType moverType) {
        const CoincidentGroup* grp = nullptr;
        for (const auto& g : savedGroups)
            for (const auto& m : g.members) if (m.first == s && m.second == t) grp = &g;
        if (!grp) return false;
        std::vector<Shape*> tried = {a, b};
        for (const auto& m : grp->members) {
            if (std::find(tried.begin(), tried.end(), m.first) != tried.end()) continue;
            tried.push_back(m.first);
            // Üye ya SÜRÜKLENEN taraf (öbür nokta donuk) ya da DONDURULAN taraf olur: ölçüldü (tohum 142), yay ucu yerine
            // aynı noktadaki Ring merkezini sürüklemek kabul ettiriyor.
            if (memberAttempt(mover, moverType, m.first, m.second)) return true;
            if (memberAttempt(m.first, m.second, mover, moverType)) return true;
        }
        return false;
    };
    const bool solved = attempt(preferred, true) || attempt(other, true) || attempt(nullptr, false) ||
                        attempt(preferred, false) || attempt(other, false) ||
                        shiftAttempt(b, bType, a, aType) || shiftAttempt(a, aType, b, bType) ||
                        otherMembers(b, bType, a, aType) || otherMembers(a, aType, b, bType);
    if (!solved) {
        ConstraintSolver::restoreSubgraph(sub, original);
        box->coincidentGroups = std::move(savedGroups);
        box->geometricConstraints = std::move(savedGcs);
        box->reportConstraintConflict(
            TR("Bu noktalar çakışık yapılamıyor; başka kısıtlamalarla çelişiyor. "
            "Kısıtlamalardan birini kaldırın.", "These points cannot be made coincident; it conflicts with other constraints. Remove one of the constraints."));
        return false;
    }

    box->recalcIntersectionsOf(b);
    box->pushState();
    return true;
}

bool CoincidentConstraint::linkCoincident(ShapeBox* box, Shape* a, ShapeType aType, Shape* b, ShapeType bType) {
    if (!box || !a || !b || a == b) return false;
    int idxA = findGroupFor(box, a, aType);
    int idxB = findGroupFor(box, b, bType);

    if (idxA != -1 && idxB != -1 && idxA != idxB) {
        bool aHasPin = box->coincidentGroups[idxA].pin != CMC_GRIP;
        bool bHasPin = box->coincidentGroups[idxB].pin != CMC_GRIP;
        if (aHasPin && bHasPin && box->coincidentGroups[idxA].pin != box->coincidentGroups[idxB].pin) {
            box->reportConstraintConflict(
                TR("Bu iki nokta farklı sabit konumlara (eksen/orijin) kısıtlanmış; aynı anda "
                "çakışık olamazlar. Kısıtlamalardan birini kaldırın.", "These two points are constrained to different fixed positions (axis/origin); they cannot be coincident at the same time. Remove one of the constraints."));
            return false;
        }
    }

    if (idxA == -1 && idxB == -1) {
        CoincidentGroup g;
        g.members.push_back({a, aType});
        g.members.push_back({b, bType});
        box->coincidentGroups.push_back(g);
    } else if (idxA == -1) {
        box->coincidentGroups[idxB].members.push_back({a, aType});
    } else if (idxB == -1) {
        box->coincidentGroups[idxA].members.push_back({b, bType});
    } else if (idxA != idxB) {
        if (box->coincidentGroups[idxB].pin != CMC_GRIP && box->coincidentGroups[idxA].pin == CMC_GRIP)
            box->coincidentGroups[idxA].pin = box->coincidentGroups[idxB].pin;
        for (const auto& m : box->coincidentGroups[idxB].members)
            box->coincidentGroups[idxA].members.push_back(m);
        box->coincidentGroups.erase(box->coincidentGroups.begin() + idxB);
    }

    // ► ÇAKIŞIKLIK, NOKTA-ŞEKİL-ÜZERİNDE'yi KAPSAR — fazlalık olan atılır.
    // "a'nın şu ucu = b'nin şu ucu" demek, "a'nın şu ucu b'nin ÜZERİNDE" demeyi zaten
    // içerir; ikisi birden durursa sistem GEREKSİZ YERE AŞIRI KISITLI olur ve sonradan
    // verilen MEŞRU kısıtlamalar reddedilmeye başlar.
    //
    // KULLANICI SENARYOSU (2026-09-01, cihazdan çekilen gerçek proje ile ÖLÇÜLDÜ):
    // slotta önce ÇİZGİLER kırpılıyor — o an daireler hâlâ tam daire olduğu için kesim
    // uçlarının çakışacağı bir grip YOK ve Kırp `addPointOnShape(uç, daire)` ekliyor.
    // SONRA daireler kırpılıp YAY oluyor ve yayın yeni uçları aynı konumdaki çizgi
    // uçlarıyla ÇAKIŞIK yapılıyor. Sonuç: her köşede hem çakışıklık hem
    // nokta-şekil-üzerinde. Sahne 14 bilinmeyene karşı 19 denkleme çıkıyor ve ikinci
    // daire merkezini X eksenine çakışık yapmak "başka kısıtlamalarla çelişiyor" diye
    // REDDEDİLİYORDU.
    //
    // (Fazlalığın KALICI hale gelmesi 2026-09-01'deki Kırp kısıtlama-taşıma
    // düzeltmesiyle başladı: eskiden daire silinince nokta-şekil-üzerinde de düşüyordu.
    // Taşıma DOĞRU, eksik olan bu temizlikti.)
    auto dropRedundant = [&](Shape* owner, ShapeType grip, Shape* target) {
        box->geometricConstraints.erase(
            std::remove_if(box->geometricConstraints.begin(), box->geometricConstraints.end(),
                [&](const GeometricConstraint& gc) {
                    return gc.type == GC_POINT_ON_SHAPE &&
                           gc.shape == owner && gc.gripA == grip && gc.shapeB == target;
                }),
            box->geometricConstraints.end());
    };
    dropRedundant(a, aType, b);
    dropRedundant(b, bType, a);
    return true;
}

int CoincidentConstraint::dropRedundantPointOnShape(ShapeBox* box) {
    if (!box) return 0;
    int removed = 0;
    for (int i = (int)box->geometricConstraints.size() - 1; i >= 0; --i) {
        const auto& gc = box->geometricConstraints[i];
        if (gc.type != GC_POINT_ON_SHAPE || !gc.shape || !gc.shapeB) continue;
        const int gi = findGroupFor(box, gc.shape, gc.gripA);
        if (gi < 0) continue;
        bool covered = false;
        for (const auto& m : box->coincidentGroups[gi].members)
            if (m.first == gc.shapeB) { covered = true; break; }
        if (!covered) continue;
        box->geometricConstraints.erase(box->geometricConstraints.begin() + i);
        removed++;
    }
    return removed;
}

int CoincidentConstraint::weldTangentCorners(ShapeBox* box) {
    if (!box) return 0;
    // ADAYLAR ÖNCE toplanır, SONRA uygulanır: linkCoincident hem grupları hem
    // geometricConstraints'i değiştiriyor, listenin üstünde gezerken bağlamak
    // referansları geçersizleştirirdi. Adaylar (şekil, grip) çifti olarak tutuluyor —
    // İNDEKS değil — çünkü fazlalık temizliği indeksleri kaydırır.
    struct Candidate { Shape* a; ShapeType ga; Shape* b; ShapeType gb; };
    std::vector<Candidate> candidates;
    for (const auto& gc : box->geometricConstraints) {
        if (gc.type != GC_POINT_ON_SHAPE || !gc.shape || !gc.shapeB) continue;
        if (gc.gripA != START_POINT && gc.gripA != END_POINT) continue;
        if (!GeometricConstraints::hasGeometricConstraintPair(box, gc.shape, gc.shapeB, GC_TANGENT))
            continue;
        double px, py;
        if (!getGripPosition(box, gc.shape, gc.gripA, px, py)) continue;
        double cx, cy, radius;
        if (!GeometricConstraints::getCircleData(gc.shapeB, cx, cy, radius)) continue;

        // Karşı şeklin bu köşeye EN YAKIN ucu — teğet köşede ayrılabilecekleri
        // en büyük mesafeden (bkz. Geometry::tangentCornerTolerance) yakınsa aynı köşedir.
        ShapeType bestGrip = NONE;
        float bestD = Geometry::tangentCornerTolerance(radius);
        for (ShapeType gt : { START_POINT, END_POINT }) {
            double qx, qy;
            if (!getGripPosition(box, gc.shapeB, gt, qx, qy)) continue;
            const float d = std::hypot(qx - px, qy - py);
            if (d < bestD) { bestD = d; bestGrip = gt; }
        }
        if (bestGrip == NONE) continue;
        candidates.push_back({gc.shape, gc.gripA, gc.shapeB, bestGrip});
    }

    int welded = 0;
    for (const auto& c : candidates) {
        // Bağlamadan HEMEN ÖNCE bakılıyor: önceki bir kaynak bu ikisini zaten aynı
        // gruba almış olabilir (aynı köşeye iki yönden aday çıkabiliyor).
        const int gA = findGroupFor(box, c.a, c.ga);
        if (gA >= 0 && gA == findGroupFor(box, c.b, c.gb)) continue;
        if (linkCoincident(box, c.a, c.ga, c.b, c.gb)) welded++;
    }
    if (welded > 0) dropRedundantPointOnShape(box);
    return welded;
}

bool CoincidentConstraint::addCoincidentToAxis(ShapeBox* box, CoincidentMasterCategory category, Shape* slave, ShapeType slaveType) {
    if (!box || !slave) return false;
    // Çelişkide geri dönülecek durum (yeni grup açılmış ya da mevcut grubun pin'i
    // değişmiş olabilir) — bkz. addCoincident'teki aynı gerekçe (2026-08-28).
    // ► ORİJİNE İKİNCİ BİR NOKTA ÇAKIŞTIRILAMAZ (2026-09-01, kullanıcı bildirdi).
    // Orijin bir NOKTADIR: iki AYRI grip'i oraya çivilemek "bu iki nokta aynı yerde"
    // demektir ve çözücü bunu şekilleri ÜST ÜSTE getirerek sağlar. Kullanıcı bunu
    // slotta gördü: *"her iki dairenin de merkezlerini X eksenine çakışık yaptığım anda
    // slot küçüldü ve ekranda sanki tek bir daire varmış gibi görünüyor."* ÖLÇÜLDÜ:
    // iki merkez de orijine pinlenince merkez arası 193 → 0.
    //
    // Cihazda buraya YANLIŞLIKLA düşülüyor: `handleCoincidentMode` orijini EKSENDEN ÖNCE
    // sınıyor, dolayısıyla X eksenine orijine yakın bir yerden dokunmak orijini seçiyor.
    // Artık sessizce geometriyi yok etmek yerine AÇIK bir mesajla reddediliyor —
    // kullanıcı ne olduğunu görüp eksene daha uzaktan dokunabilir.
    //
    // EKSENLER (CMC_AXIS_X/Y) BU KURALA GİRMEZ: eksen bir DOĞRUDUR, üzerine istenildiği
    // kadar nokta çivilenebilir. Kural yalnızca ORİJİN içindir.
    std::vector<Shape*> slaveSubgraph;
    ConstraintSolver::collectSubgraph(box, slave, slaveSubgraph);

    if (category == CMC_ORIGIN) {
        const int myGroup = findGroupFor(box, slave, slaveType);
        for (int gi = 0; gi < (int)box->coincidentGroups.size(); ++gi) {
            if (gi == myGroup) continue;                       // kendi grubu: yeniden pin, sorun yok
            if (box->coincidentGroups[gi].pin != CMC_ORIGIN) continue;
            if (box->coincidentGroups[gi].members.empty()) continue;
            // ► YALNIZCA AYNI BAĞLI BİLEŞENDEYSE reddedilir. İki BAĞIMSIZ noktayı
            // orijine pinlemek zararsızdır (ikisi de oraya gider, deforme olacak bir
            // şey yoktur) ve uygulamada meşru bir kullanım —
            // test_fully_constrained_flags bunu zaten yapıyor. YIKICI olan, ARALARINDA
            // kısıtlama zinciri OLAN iki noktayı üst üste getirmek: slotta iki dairenin
            // merkezi ortak teğetlerle bağlı olduğu için şekil yok oluyordu.
            bool sameComponent = false;
            for (const auto& m : box->coincidentGroups[gi].members)
                if (std::find(slaveSubgraph.begin(), slaveSubgraph.end(), m.first) != slaveSubgraph.end())
                    sameComponent = true;
            if (!sameComponent) continue;
            box->reportConstraintConflict(
                TR("Orijine zaten başka bir nokta çakışık. İki AYRI noktayı orijine "
                "çivilemek onları üst üste getirir. Bu noktayı X ya da Y EKSENİNE "
                "çakışık yapın (eksen bir doğrudur), ya da iki noktayı önce birbirine "
                "çakışık yapın.", "Another point is already coincident with the origin. Pinning two SEPARATE points to the origin would put them on top of each other. Make this point coincident with the X or Y AXIS (an axis is a line), or make the two points coincident with each other first."));
            return false;
        }
    }

    std::vector<CoincidentGroup> savedGroups = box->coincidentGroups;

    // Alt-grafta ZATEN bir konum sabitleyicisi var mı? (Aşağıdaki rijit ön-ötelemenin
    // yapılıp yapılmayacağını belirler — SORU, kendi grubumuz eklenmeden ÖNCE
    // sorulmalı, yoksa her zaman "evet" çıkar.)
    const bool alreadyAnchored =
        ConstraintSolver::subgraphHasPositionAnchor(box, slaveSubgraph);

    int idx = findGroupFor(box, slave, slaveType);
    if (idx == -1) {
        CoincidentGroup g;
        g.pin = category;
        g.members.push_back({slave, slaveType});
        box->coincidentGroups.push_back(g);
    } else {
        box->coincidentGroups[idx].pin = category;
    }

    box->pendingConstraintWarning.clear();

    // RİJİT ÖN-ÖTELEME (çözücüye iyi bir başlangıç tahmini). Bir noktayı orijine/eksene
    // çakıştırmak ASLINDA bir ötelemedir, ama çözücü yalnızca sabitlenen ucu hedefe
    // çeker: bağlı şeklin öteki uçları geride kalıp geometriyi GERER. Ölçülen kullanıcı
    // senaryosu (2026-08-28): yatay bir çizgi + PointOnShape ile bağlı iki açılı çizgi,
    // çizim orijinden ~216 birim uzakta → yatay çizgi 150'den 338 birime uzuyordu;
    // ~721 birim ve ötesinde ise istek TÜMDEN reddediliyordu ("kısıt hatası"). Bağlı
    // alt-grafı önce rijit öteleyince istek HER uzaklıkta, geometri HİÇ bozulmadan
    // çözülüyor. Bu yalnızca BAŞLANGIÇ TAHMİNİDİR — neyin mümkün olduğunu değiştirmez.
    //
    // ► SABİTLEYİCİ KAPISI (2026-09-01, kullanıcı bildirdi). Ön-öteleme yalnızca alt-graf
    // SERBEST iken doğrudur. Alt-grafta ZATEN bir sabitleyici varsa (başka bir eksen/
    // orijin pini ya da Sabit Nokta) hepsini topluca kaydırmak o sabitleyiciyi
    // ekseninden SÖKER ve çözücü, geri toparlarken kısıtlanmamış bir serbestliği
    // (burada: iki daire merkezi arasındaki mesafe) çökertir.
    //
    // ÖLÇÜLEN KULLANICI SENARYOSU (eğik slot: iki daire + iki teğet çizgi, eş yarıçap,
    // birinci merkez X eksenine çakışık): ikinci merkez de X eksenine çakışık yapılınca
    // ön-öteleme tüm slotu aşağı indiriyor, birinci merkez eksenden kopuyor ve çözüm
    // İKİ DAİREYİ AYNI NOKTAYA getiriyordu — c1=(116.36,0), c2=(116.36,0). Kullanıcı
    // bunu "slot koptu, ortada iki içi boş kırmızı daire kaldı" ve ardından sürüklemede
    // "Kısıtlamalar birbiriyle çelişiyor" olarak gördü (sahne artık tekil).
    //
    // Aynı kapı `rigidShiftUnreachedBodyDrag`'de de var ve orada da bu olmadan mekanizma
    // YIKICIYDI — bkz. subgraphHasPositionAnchor'ın yorumu.
    double px, py, tdx = 0.0f, tdy = 0.0f;
    if (!alreadyAnchored && getGripPosition(box, slave, slaveType, px, py)) {
        if (category == CMC_ORIGIN || category == CMC_AXIS_Y) tdx = -px;
        if (category == CMC_ORIGIN || category == CMC_AXIS_X) tdy = -py;
        if (std::fabs(tdx) > 1e-6f || std::fabs(tdy) > 1e-6f)
            ShapeRepository::translateSubgraphBy(box, slave, tdx, tdy);
    }

    // ► ÇÖKME KORUMASI için "önce" durumu (bkz. aşağıdaki kontrol).
    std::set<Shape*> subSet(slaveSubgraph.begin(), slaveSubgraph.end());
    std::vector<std::pair<Shape*, Shape*>> slotPairs;
    ConstraintSolver::collectSlotPairs(box, subSet, slotPairs);
    std::vector<double> beforeGeom = ConstraintSolver::snapshotSubgraph(slaveSubgraph);
    std::vector<double> beforeDist;
    std::vector<std::pair<Shape*, double>> beforeRadius;   // slot çiftlerinin ÜYELERİ
    std::set<Shape*> seenMember;
    for (const auto& pr : slotPairs) {
        double ax, ay, ar, bx, by, br;
        GeometricConstraints::getCircleData(pr.first,  ax, ay, ar);
        GeometricConstraints::getCircleData(pr.second, bx, by, br);
        beforeDist.push_back(std::hypot(bx - ax, by - ay));
        if (seenMember.insert(pr.first).second)  beforeRadius.push_back({pr.first,  ar});
        if (seenMember.insert(pr.second).second) beforeRadius.push_back({pr.second, br});
    }

    if (!ConstraintSolver::solveConsistentOrReject(box, slave, nullptr, false, NONE,
            TR("Bu nokta oraya sabitlenemiyor; başka kısıtlamalarla çelişiyor. "
            "Kısıtlamalardan birini kaldırın.", "This point cannot be fixed there; it conflicts with other constraints. Remove one of the constraints."))) {
        // solveAndCommitOrReject geometriyi ÖN-ÖTELENMİŞ duruma geri aldı; ötelemeyi de geri al.
        if (std::fabs(tdx) > 1e-6f || std::fabs(tdy) > 1e-6f)
            ShapeRepository::translateSubgraphBy(box, slave, -tdx, -tdy);
        box->coincidentGroups = std::move(savedGroups);
        return false;
    }

    // ► ÇÖKME KORUMASI — GENEL bir güvenlik ağı.
    // Çözücü "başarılı" dönse bile şekli YOK ETMİŞ olabilir; öyleyse geometri geri
    // alınır ve istek açık bir mesajla reddedilir.
    //
    // TARİHÇE: bu koruma 2026-09-01'de, kırpılmış slotun döndürülememesi yüzünden
    // eklenmişti (ölçülen: 45° eğik slotta ikinci merkez X eksenine çakışık yapılınca
    // merkez arası 180 → 1.74). O KÖK NEDEN 2026-09-02'de GİDERİLDİ — yayın başlangıç
    // açısı artık dördüncü bir çözücü kanalı (bkz. ConstraintSolver::channelCountFor)
    // ve slot 0°–60° arası her eğimde sorunsuz hizalanıyor. Koruma yine de DURUYOR:
    // "çözücü başarı dedi ama şekli yok etti" durumu yaya özgü değildir, ve bir
    // güvenlik ağının bedeli yoktur.
    //
    // Ölçüt: şekil İKİ AYRI YÖNDE çökebiliyor, ikisine de bakılıyor —
    //   (a) merkez arası mesafe yarıdan aza iner (yarıçap KISITLIYSA),
    //   (b) YARIÇAPLAR yarıdan aza iner          (yarıçap SERBESTSE).
    // Eşik YARI: meşru bir hizalama şekli ikiye bölmez.
    //
    bool collapsed = false;
    for (size_t i = 0; i < slotPairs.size() && !collapsed; ++i) {
        double ax, ay, ar, bx, by, br;
        GeometricConstraints::getCircleData(slotPairs[i].first,  ax, ay, ar);
        GeometricConstraints::getCircleData(slotPairs[i].second, bx, by, br);
        const double now = std::hypot(bx - ax, by - ay);
        if (beforeDist[i] > 1e-3 && now < beforeDist[i] * 0.5) collapsed = true;
    }
    for (size_t i = 0; i < beforeRadius.size() && !collapsed; ++i) {
        double cx, cy, r;
        GeometricConstraints::getCircleData(beforeRadius[i].first, cx, cy, r);
        if (beforeRadius[i].second > 1e-3 && r < beforeRadius[i].second * 0.5) collapsed = true;
    }
    if (collapsed) {
        ConstraintSolver::restoreSubgraph(slaveSubgraph, beforeGeom);
        box->coincidentGroups = std::move(savedGroups);
        box->reportConstraintConflict(
            TR("Bu kısıtlama şekli yok ederdi (yaylar çökerdi) ve uygulanmadı. "
            "Kısıtlamalardan birini kaldırıp yeniden deneyin.", "This constraint would destroy the shape (arcs would collapse) and was not applied. Remove one of the constraints and try again."));
        return false;
    }

    box->recalcIntersectionsOf(slave);
    box->pushState();
    return true;
}

void CoincidentConstraint::removeConstraintsFor(ShapeBox* box, Shape* shape) {
    if (!box || !shape) return;
    for (auto& g : box->coincidentGroups) {
        g.members.erase(
            std::remove_if(g.members.begin(), g.members.end(),
                [shape](const std::pair<Shape*, ShapeType>& m) { return m.first == shape; }),
            g.members.end()
        );
    }
    box->coincidentGroups.erase(
        std::remove_if(box->coincidentGroups.begin(), box->coincidentGroups.end(),
            [](const CoincidentGroup& g) {
                return g.members.empty() || (g.members.size() == 1 && g.pin == CMC_GRIP);
            }),
        box->coincidentGroups.end()
    );
    box->geometricConstraints.erase(
        std::remove_if(box->geometricConstraints.begin(), box->geometricConstraints.end(),
            [shape](const GeometricConstraint& gc) {
                // GC_SYMMETRIC'in ÜÇÜNCÜ referansı (eksen çizgisi) de sayılır:
                // eksen silinince simetri kısıtı sarkık pointer'la kalırdı.
                return gc.shape == shape || gc.shapeB == shape || gc.axisShape == shape;
            }),
        box->geometricConstraints.end()
    );
}

bool CoincidentConstraint::removeCoincidentGroupAt(ShapeBox* box, int index) {
    if (!box || index < 0 || index >= (int)box->coincidentGroups.size()) return false;
    box->coincidentGroups.erase(box->coincidentGroups.begin() + index);
    return true;
}
