#include "PointOnShapeConstraint.h"
#include "CoincidentConstraint.h"
#include "GeometricConstraints.h"
#include "../solver/ConstraintSolver.h"
#include "../../ShapeBox.h"
#include "../../primitives/Line.h"
#include <cmath>
#include <vector>
#include "../../utils/Lang.h"

bool PointOnShapeConstraint::addPointOnShape(ShapeBox* box, Shape* owner, ShapeType grip, Shape* target, bool solveNow) {
    if (!box || !owner || !target || owner == target) return false;
    if (!dynamic_cast<Line*>(target) && !dynamic_cast<Arc*>(target) &&
        !dynamic_cast<Ring*>(target)) return false;
    double gx, gy;
    if (!CoincidentConstraint::getGripPosition(box, owner, grip, gx, gy)) return false;

    for (const auto& gc : box->geometricConstraints)
        if (gc.type == GC_POINT_ON_SHAPE && gc.shape == owner &&
            gc.gripA == grip && gc.shapeB == target) return false;

    GeometricConstraint gc;
    gc.type = GC_POINT_ON_SHAPE;
    gc.shape = owner;
    gc.gripA = grip;
    gc.shapeB = target;
    box->geometricConstraints.push_back(gc);

    if (!solveNow) return true;

    // Çözümden ÖNCE grip'i hedefin ÜZERİNE izdüşür.
    //
    // NEDEN: çözücüye "yalnızca ŞU ucu oynat" diyemiyoruz — şeklin dört kanalı da
    // serbest ve en-küçük-kareler istenen düzeltmeyi hepsine YAYIYOR. Kullanıcı
    // bildirimi (2026-08-29): "çizginin bitiş noktasını yatay çizginin üzerine
    // 'nokta şekil üzerinde' kısıtı ile bağladığım anda çizginin DOĞRULTUSU değişti."
    // ÖLÇÜLDÜ: hiç kısıtlanmamış UZAK uç 7.7 birime kadar kayıyor, doğrultu
    // (bir uç oynayınca KAÇINILMAZ olan) 3.05° yerine 7.76° değişiyordu.
    //
    // İzdüşüm isteği kısıtlamanın MANİFOLDU üzerinde ifade eder: nokta zaten yalnızca
    // o şeklin üzerinde olabilir, dolayısıyla EN YAKIN nokta kullanıcının niyetidir.
    // Böylece çözücü sağlanmış bir durumla başlar ve dağıtacak bir artık kalmaz.
    // (Sürükleme yolundaki snapDraggedGripToPointOnShape ile AYNI fikir.)
    std::vector<double> before;
    for (int ch = 0; ch < ConstraintSolver::channelCountFor(owner); ++ch)
        before.push_back(ConstraintSolver::liveChannel(owner, ch));

    std::vector<Shape*> subBefore;
    ConstraintSolver::collectSubgraph(box, owner, subBefore);
    const std::vector<double> snapBefore = ConstraintSolver::snapshotSubgraph(subBefore);

    // Uç (gx, gy) → hedef üzerindeki en yakın nokta (qx, qy).
    auto project = [target](double gx, double gy, double& qx, double& qy) {
        qx = gx; qy = gy;
        if (auto* tl = dynamic_cast<Line*>(target)) {
            double dx = tl->x2 - tl->x1, dy = tl->y2 - tl->y1;
            double len2 = dx * dx + dy * dy;
            if (len2 > 1e-12) {
                // SONSUZ doğruya izdüşüm — PointOnShape residual'ı da sonsuz doğruyu
                // kullanıyor (segment sınırı yok), ikisi TUTARLI olmalı.
                double t = ((gx - tl->x1) * dx + (gy - tl->y1) * dy) / len2;
                qx = tl->x1 + t * dx;
                qy = tl->y1 + t * dy;
            }
        } else {
            double cx, cy, r;
            if (GeometricConstraints::getCircleData(target, cx, cy, r)) {
                double vx = gx - cx, vy = gy - cy, d = std::sqrt(vx * vx + vy * vy);
                if (d > 1e-9) { qx = cx + vx / d * r; qy = cy + vy / d * r; }
            }
        }
    };
    double qx, qy;
    project(gx, gy, qx, qy);
    // ÖN TAŞIMA İKİ BİÇİMDE (2026-11-27, metamorfik test):
    //  (1) uç'un BÜTÜN çakışık grubu izdüşüme taşınır — yalnız sahip taşınınca köşedeki öteki uçlar geride kalıyor, çözücü
    //      SAHİBE göre değişen bozuk bir başlangıçtan başlıyordu; parmağın köşede hangi çizginin ucunu yakaladığı çizim
    //      sırasına bağlı (ölçüldü: dikdörtgen köşesi bir çizgiye bağlanınca aynalı sahne ~11 birim farklı dikdörtgen).
    //  (2) yalnız sahip (eski davranış) — (1) reddedilir ya da PLATODA kalırsa (artık > kPolishRatio ×
    //      açıklık) bir kez denenir, iyisi tutulur. Ölçüldü (fuzz tohum 27): 42 üyeli pivot grubu (Döndür kopyaları) 60
    //      birim birlikte taşınınca 2.4e-5'lik platoya oturuyor, yalnız sahip taşınınca 1.8e-9.
    const int gi = CoincidentConstraint::findGroupFor(box, owner, grip);
    const bool needMove = std::fabs(qx - gx) > 1e-9 || std::fabs(qy - gy) > 1e-9;
    bool approachFirst = true;
    const double gx0 = gx, gy0 = gy;
    auto preMove = [&](bool wholeGroup) {
        if (!needMove) return;
        gx = gx0; gy = gy0;
        if (approachFirst) {
            // K1 (2026-11-28): uzak hedefe önce sürükleme kareleriyle yaklaş (kısıt henüz yokmuş gibi), sonra izdüşür.
            box->geometricConstraints.pop_back();
            ConstraintSolver::approachByDrag(box, owner, grip, target, [&](double& x, double& y) {
                double px, py;
                if (!CoincidentConstraint::getGripPosition(box, owner, grip, px, py)) return false;
                project(px, py, x, y);
                return true;
            });
            box->geometricConstraints.push_back(gc);
            CoincidentConstraint::getGripPosition(box, owner, grip, gx, gy);
        }
        project(gx, gy, qx, qy);
        std::vector<std::pair<Shape*, ShapeType>> movers;
        if (wholeGroup && gi >= 0) movers = box->coincidentGroups[gi].members;
        else movers.push_back({owner, grip});
        for (const auto& m : movers) {
            if (m.first == target) continue;   // hedef donuk; ucu zaten kendi üzerinde
            m.first->updateFromGrip(m.second, qx, qy, 0.0f, 0.0f);
            m.first->setupGPU();
        }
    };

    const std::string msg = TR("Bu nokta o şeklin üzerine getirilemiyor; başka kısıtlamalarla "
                            "çelişiyor. Kısıtlamalardan birini kaldırın.", "This point cannot be placed on that shape; it conflicts with other constraints. Remove one of the constraints.");
    auto restoreOwner = [&]() {
        ConstraintSystem restore;
        restore.subgraphShapes.push_back(owner);   // commitConstraintSystem BUNUN üzerinden yürür
        restore.subgraphSet.insert(owner);
        for (int ch = 0; ch < (int)before.size(); ++ch) restore.indexOf[{owner, ch}] = ch;
        restore.x = before;
        ConstraintSolver::commitConstraintSystem(restore);
    };
    auto restoreAll = [&]() { ConstraintSolver::restoreSubgraph(subBefore, snapBefore); restoreOwner(); };
    // Bir deneme: ön taşıma → hedef DONUK → olmazsa izdüşümsüz SERBEST. Dönen: kabul (kısıtlar sağlandı).
    auto attempt = [&](bool wholeGroup) {
        preMove(wholeGroup);
        box->pendingConstraintWarning.clear();
        // Donuk deneme yalnız kısıtları GERÇEKTEN sağlarsa başarılıdır (Teğet / Çakışık ile aynı ders).
        // 28. teknik resim: sektörde yay merkezini (orijine sabit) eğik kenarın doğrusuna koymak, kenar
        // donukken çözümsüz; mutlak eşiğin altındaki uzlaşma kabul ediliyordu: sabit merkez 0.046
        // kaydı, kenar radyal olmadı (uyarısız, hepsi yeşil). Uzlaşma alt-grafın başka şekillerini de
        // oynatmış olabilir: geri dönüş bütün alt-graf.
        bool consistent = false;
        if (ConstraintSolver::solveAndCommitOrReject(box, owner, target, /*wholeShapeFixed=*/true, NONE, msg,
                                                     nullptr, &consistent) && consistent) return true;
        box->pendingConstraintWarning.clear();
        // Hedef donukken olmadı — bu henüz çelişki değil: nokta Sabit Nokta ile kilitliyse
        // izdüşüm onu yerinden etmişti ve donuk hedef ona gelemiyordu (2026-11-03,
        // ölçüldü: (50,40)'a sabitlenmiş nokta serbest y=0 çizgisine bağlanamıyordu).
        // İzdüşümü geri al, hiçbir şeyi dondurmadan bir kez daha dene (Paralel/Teğet'teki
        // yedek denemeyle aynı ders). Gerçek çelişkide bu da başarısız olur.
        restoreAll();
        bool freeConsistent = false;   // serbest deneme de SAĞLAMALI (2026-11-25, docs/history/h6)
        return GeometricConstraints::solveGuardedOrReject(box, owner, nullptr, msg, &freeConsistent) && freeConsistent;
    };

    // Bütün deneme dizisi (grup / yalnız sahip / yaklaşmasız). Sonunda RET çıkarsa dizi bir kez MERKEZİ Jacobian'la
    // baştan koşturulur (2026-12-04, metamorfik tohum 100, kullanıcı kararı): ileri fark yanlılığı çözülebilir isteği bir
    // tarafta reddettiriyordu (gerekçe: ConstraintSolver::CentralJacobianScope). Bugün kabul edilen hiçbir sonuç değişmez.
    auto runAll = [&]() {
    approachFirst = true;
    bool ok = attempt(true);
    const bool grouped = needMove && gi >= 0 && box->coincidentGroups[gi].members.size() > 1;
    if (grouped) {
        const double r1 = ok ? ConstraintSolver::subgraphResidualRatio(box, owner) : 0.0;
        if (!ok || r1 > ConstraintSolver::kPolishRatio) {   // cilalama eşiği: GN cilalaması platoyu yarıya indirip 1e-7'nin altına sokabiliyor
            const std::vector<double> snap1 = ok ? ConstraintSolver::snapshotSubgraph(subBefore) : std::vector<double>{};
            const std::string warn1 = box->pendingConstraintWarning;
            restoreAll();
            const bool ok2 = attempt(false);
            const double r2 = ok2 ? ConstraintSolver::subgraphResidualRatio(box, owner) : 0.0;
            if (ok && !(ok2 && r2 < r1)) {        // ilk deneme daha iyi: ona dön
                ConstraintSolver::restoreSubgraph(subBefore, snap1);
                box->pendingConstraintWarning = warn1;
            }
            ok = ok || ok2;
        }
    }
    // Yaklaşma yalnız başlangıç tahmini (bkz. CoincidentConstraint::addCoincident, tohum 51): yaklaşmalı denemeler düştüyse
    // eski (yaklaşmasız) yol bir kez denenir — yaklaşma eskiden kabul edilen bir isteği reddettiremez.
    if (!ok && needMove) {
        restoreAll();
        approachFirst = false;
        box->pendingConstraintWarning.clear();
        ok = attempt(true);
    }
    return ok;
    };
    bool ok = runAll();
    if (!ok) {
        const std::string warnForward = box->pendingConstraintWarning;
        restoreAll();
        box->pendingConstraintWarning.clear();
        { ConstraintSolver::CentralJacobianScope central; ok = runAll(); }
        if (!ok) box->pendingConstraintWarning = warnForward;
    }
    if (!ok) {
        if (!box->pendingConstraintWarning.size()) box->reportConstraintConflict(msg);
        // İstek reddedildi: izdüşüm de dahil HER ŞEY geri alınmalı (serbest deneme bütün alt-grafı oynatmış olabilir).
        restoreAll();
        box->geometricConstraints.pop_back();
        return false;
    }

    // Kısıtlama GEOMETRİYİ TAŞIDI — kesişim noktaları artık BAYAT. `addCoincident`
    // bunu zaten yapıyordu (bkz. CoincidentConstraint), `addPointOnShape` yapmıyordu.
    //
    // Kullanıcı bildirimi (2026-08-29): "üçüncü çizginin noktası yatay çizginin
    // üzerinden kopuyor kaydırırken" + "serbestçe havada kalıyor". ÖLÇÜLDÜ: çizgi
    // elle çizilirken rayı AŞIYORSA orada MEŞRU bir kesişim noktası yaratılıyor
    // (uçtan 11.79 birim uzakta, o an doğru); sonra bu kısıtlama ucu rayın üzerine
    // taşıyınca o nokta ekleme 5.36 birim kalıyor ve `findShapeAt` (8 birim tolerans,
    // TERS sıra) eklemde çizginin grip'i yerine O SERBEST POINT'İ seçiyordu — kullanıcı
    // eklemi tuttuğunu sanıp hiçbir kısıtlaması olmayan bir noktayı sürüklüyordu.
    // İkinci çizgide görünmemesinin sebebi: o çizgi bir kez sürüklendiği için
    // ACTION_UP'taki recalc bayat noktayı zaten temizlemişti.
    box->recalcIntersectionsOf(owner);
    return true;
}
