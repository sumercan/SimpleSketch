#include "../constraints/ConstraintVisibility.h"
#include "ModeDispatcher.h"
#include "../constraints/solver/ConstraintSolver.h"
#include "../constraints/ConstraintList.h"
#include "GLES_Renderer.h"
#include "../rendering/ConstraintHitTester.h"
#include "../rendering/DimensionLabelLayout.h"
#include "../utils/Utils.h"
#include <android/log.h>
#include <algorithm>
#include <cmath>
#include <functional>
#include "../storage/ShapeRepository.h"
#include "../utils/Lang.h"

// ─────────────────────────────────────────────────────────────────────────────
// GRİP-ÖNCELİKLİ MODLARIN ORTAK SEÇİM DÖNGÜSÜ (2026-09-01)
//
// Çakışıklık, Sabit Nokta, Simetri ve Nokta-Şekil-Üzerinde modları "önce bir NOKTA
// seç" ile başlar. Dördü de aynı döngüyü AYRI AYRI taşıyordu ("handleCoincidentMode
// ile AYNI desen" yorumlarıyla) ve zamanla ayrıştılar. Kullanıcı bildirimi
// (2026-09-01, cihazda): *"nokta şekil üzerindeyi seçtikten sonra çizginin ucundaki
// noktayı seçemiyorum. birkaç kez tıklamada ancak seçiliyor nokta, o sırada
// kısıttan da çıkılmış oluyor."* İki ayrı kusur ölçüldü:
//
//   1) TOLERANS 3.0/zoom idi — uygulamadaki DİĞER TÜM modlar 5.0 kullanıyor.
//      WORLD_SIZE=200 ekranın kısa kenarına sığdığı için 1080px'lik bir telefonda
//      3.0 birim ≈ 16 piksel yarıçap; bir parmak ucu ~40px. Nokta ıskalanıyordu.
//   2) Grip'ler MESAFEYE göre değil, Z-SIRASINA göre seçiliyordu: tolerans içinde
//      birden fazla nokta varsa en ÜSTTEKİ kazanıyordu, en YAKIN olan değil.
//      Toleransı büyütmenin tek başına riskli olmasının sebebi buydu — mesafeye
//      göre seçim bunu güvenli hale getiriyor.
//
// `bodyOnlyHit`: tolerans içinde grip YOK ama bir GÖVDE var. Bu "ıskaladım" DEĞİL,
// "yakınım ama tam isabet etmedim" demektir; çağıranlar bunu miss saymayarak modda
// kalır (Çakışıklık ve Sabit Nokta bu kuralı zaten uyguluyordu, ötekiler UYGULAMIYORDU).
SelectionResult ModeDispatcher::findNearestGripSkippingBodies(GLESRenderer* r, float worldX, float worldY,
                                                              float tolerance, bool& bodyOnlyHit) {
    SelectionResult best;
    double bestDist = 0.0;
    // AYNI NOKTADAKİ, FARKLI GRUPLARDAKİ adaylar (aralarında ≤ gripsAtSamePoint eşiği) arasında MESAFE DEĞİL üstteki (en son
    // çizilen) şekil kazanır: döngü üstten aşağı, eşitlikte ilk bulunan kalır. Eskiden float mesafe + kesin "<": aynı konumdaki iki AYRI
    // nokta (ör. öteleme kopyası dairenin merkezi ile asıl daire grubu) 1e-7 yuvarlama farkıyla seçiliyor, aynalı çizimde
    // öbürü seçiliyordu (metamorfik tohum 5 / 45, 2026-11-29). Çizim sırası aynada da aynıdır.
    const double sameTol = 0.02 * tolerance;
    bodyOnlyHit = false;
    for (auto it = r->box->shapes.rbegin(); it != r->box->shapes.rend(); ++it) {
        SelectionResult candidate = (*it)->hitTest(worldX, worldY, tolerance);
        if (candidate.part == NONE || candidate.bShape == nullptr) continue;
        ShapeType t = candidate.bShape->shape_type;
        if (t == BODY_LINE || t == BODY_ARC || t == BODY_RING) {
            bodyOnlyHit = true;   // gövde bulundu ama grip aramaya DEVAM et
            continue;
        }
        if (candidate.bShape->parent == nullptr) continue;
        // hitTest ilk isabeti verir; aynı şeklin daha yakın grip'i öne geçmeli.
        const SelectionResult nearest = ShapeRepository::nearestGripOf(r->box, *it, worldX, worldY, tolerance);
        if (nearest.bShape != nullptr) { candidate = nearest; t = candidate.bShape->shape_type; }
        double gx, gy;
        if (!r->box->getGripPosition(candidate.bShape->parent, t, gx, gy)) continue;
        const double d = std::hypot(gx - (double)worldX, gy - (double)worldY);
        bool take = best.bShape == nullptr || d < bestDist - sameTol;
        if (!take && d < bestDist) {
            // Aynı noktada ama AYNI çakışık grupta: kısıt açısından eşdeğer — eski "en yakın" kuralı (K1 yaklaşma
            // sürüklemesi seçilen ucu tutar; kural değişince test_meta_found_far_coincident_anchored_steps 0.016 → 0.11).
            const int gb = r->box->findGroupFor(best.bShape->parent, best.bShape->shape_type);
            take = gb >= 0 && gb == r->box->findGroupFor(candidate.bShape->parent, t);
        }
        if (take) { best = candidate; bestDist = d; }
    }
    if (best.bShape != nullptr) bodyOnlyHit = false;
    return best;
}

// ── ÜST ÜSTE DURAN UÇLAR (2026-11-17, kullanıcı kararı "akıllı tercih + tekrar dokunma") ─────────────────────
// Dokunulan uçla (tapped) aynı noktada birden çok uç varsa ve bu araçta az önce seçilen uç (cur) onlardan biriyse,
// tekrar dokunuş YENİ bir seçim adımı sayılmaz: cur kümedeki sıradaki uçla değişir (vurgu + "Daire 2 (merkez) · 2/2").
// Çakışık / Nokta Şekil Üzerinde aracında KULLANILMAZ — orada tekrar dokunuşun kendi anlamı var (eksene bağla / üst
// üste uçları birleştir; kullanıcı kararı: o anlam kalsın, akıllılaşsın).
static std::string overlapInfo(ShapeBox* box, const std::vector<SelectionResult>& cl, size_t k, bool hint) {
    std::string s = ConstraintList::gripLabel(box, cl[k].bShape->parent, (int)cl[k].part) + " · " +
                    std::to_string(k + 1) + "/" + std::to_string(cl.size());
    if (hint) s += TR(" — sıradaki için aynı noktaya tekrar dokunun", " — tap the same point again for the next one");
    return s;
}
static bool cycleOverlappingPick(ShapeBox* box, const SelectionResult& tapped, float tol, Shape*& curS, ShapeType& curT) {
    if (!curS || !tapped.bShape || !tapped.bShape->parent) return false;
    const auto cl = ShapeRepository::gripsAtSamePoint(box, tapped.bShape->parent, tapped.bShape->shape_type, tol);
    if (cl.size() < 2) return false;
    size_t cur = cl.size();
    for (size_t i = 0; i < cl.size(); ++i) if (cl[i].bShape->parent == curS && cl[i].part == curT) { cur = i; break; }
    if (cur == cl.size()) return false;
    const size_t nx = (cur + 1) % cl.size();
    box->clearAllSelections();
    cl[nx].bShape->isSelected = true;
    curS = cl[nx].bShape->parent; curT = cl[nx].part;
    box->pendingPickInfo = overlapInfo(box, cl, nx, false);
    return true;
}
// İlk seçimde aynı noktada başka uç da varsa kullanıcıya söyle (keşfedilebilirlik).
static void announceOverlap(ShapeBox* box, Shape* s, ShapeType t, float tol) {
    const auto cl = ShapeRepository::gripsAtSamePoint(box, s, t, tol);
    if (cl.size() < 2) return;
    for (size_t i = 0; i < cl.size(); ++i)
        if (cl[i].bShape->parent == s && cl[i].part == t) { box->pendingPickInfo = overlapInfo(box, cl, i, true); return; }
}
// Akıllı tercih: dokunulan uçla aynı noktadaki uçlardan `avoid`e takılmayan İLKİ (hepsi takılıyorsa dokunulan).
template <class F>
static SelectionResult preferOverlapping(ShapeBox* box, const SelectionResult& tapped, float tol, F avoid) {
    if (!tapped.bShape || !tapped.bShape->parent || !avoid(tapped.bShape->parent, tapped.bShape->shape_type)) return tapped;
    for (const auto& c : ShapeRepository::gripsAtSamePoint(box, tapped.bShape->parent, tapped.bShape->shape_type, tol))
        if (!avoid(c.bShape->parent, c.part)) return c;
    return tapped;
}

// GÖVDE seçen modlar için: tolerans içinde isabet eden ve `accept`'ten geçen şekiller
// arasından GÖVDESİ dokunuşa EN YAKIN olan. findNearestGripSkippingBodies'in gövde
// karşılığı — aynı "z-sırası değil MESAFE" kuralı (2026-11-04: Açı ve Aynala modları
// hâlâ en ÜSTTEKİ isabeti alıyordu; DIN rayı gibi kısa kenarlı profilde dokunulan
// kenarın komşusu seçilebiliyordu).
SelectionResult ModeDispatcher::findNearestBodyHit(GLESRenderer* r, float worldX, float worldY, float tolerance,
                                                   const std::function<bool(const SelectionResult&)>& accept) {
    // YARDIMCI geometri yalnızca başka aday yoksa seçilir — bkz.
    // ShapeRepository::constructionLosesTo (aynı kural, tek yerde anlatıldı).
    SelectionResult best;
    double bestDist = 1e18;
    bool bestIsConstruction = true;
    for (auto it = r->box->shapes.rbegin(); it != r->box->shapes.rend(); ++it) {
        SelectionResult c = (*it)->hitTest(worldX, worldY, tolerance);
        if (c.part == NONE || c.bShape == nullptr || c.bShape->parent == nullptr) continue;
        if (!accept(c)) continue;
        const double d = ShapeRepository::bodyDistance(r->box, c.bShape->parent, worldX, worldY);
        const bool cons = c.bShape->parent->isConstruction;
        if (!best.bShape || ShapeRepository::nearerBody(cons, d, bestIsConstruction, bestDist)) {
            bestDist = d; best = c; bestIsConstruction = cons;
        }
    }
    return best;
}

// findNearestBodyHit için kabul ölçütü: ebeveyni çizgi/yay/daire olan ve GÖVDESİ parmağa
// tolerans içinde olan aday — hitTest'in grip mi gövde mi döndürdüğüne BAKMAZ. Grip
// önceliği kısa bir parçanın gövdesini tümüyle gizleyebiliyor (bkz. handleTrimMode).
std::function<bool(const SelectionResult&)> ModeDispatcher::curveBodyUnderFinger(GLESRenderer* r, float worldX,
                                                                                 float worldY, float tolerance) {
    return [r, worldX, worldY, tolerance](const SelectionResult& c) {
        Shape* s = c.bShape->parent;
        if (!dynamic_cast<Line*>(s) && !dynamic_cast<Arc*>(s) && !dynamic_cast<Ring*>(s)) return false;
        return ShapeRepository::bodyDistance(r->box, s, worldX, worldY) <= tolerance;
    };
}

// Kutu Seçimi — boş alanda sürükle, bırakışta kutunun içine düşen TÜM şekiller seçilir
// (mevcut seçim DEĞİŞİR, biriktirilmez — bu app'te modifier tuş yok). GL thread'i
// SADECE canlı önizleme dikdörtgenini çizer (render()), asıl seçim burada, dokunma
// thread'inde, senkron uygulanır (sahne kilidi zaten box->shapes'i koruyor).
bool ModeDispatcher::handleBoxSelectMode(GLESRenderer* r, int action, float worldX, float worldY) {
    if (action == ACTION_DOWN) {
        r->boxSelectStartX = worldX; r->boxSelectStartY = worldY;
        r->boxSelectCurX = worldX; r->boxSelectCurY = worldY;
        r->boxSelectActive = true;
        return true;
    }
    if (action == ACTION_MOVE && r->boxSelectActive) {
        r->boxSelectCurX = worldX; r->boxSelectCurY = worldY;
        return true;
    }
    if (action == ACTION_UP && r->boxSelectActive) {
        r->boxSelectActive = false;
        float dx = worldX - r->boxSelectStartX, dy = worldY - r->boxSelectStartY;
        // Gerçek bir sürükleme değil, salt bir dokunuştu (kutu neredeyse sıfır boyutlu):
        // hiçbir şeye dokunma — Line/Ring/Rect vb. diğer araçlardaki "çok kısa sürükleme
        // = iptal" eşiğiyle aynı ilke, kazara bir dokunuşla MEVCUT seçim TEMİZLENMESİN.
        if (dx * dx + dy * dy >= 1.0f) {
            float minX = std::min(r->boxSelectStartX, worldX), maxX = std::max(r->boxSelectStartX, worldX);
            float minY = std::min(r->boxSelectStartY, worldY), maxY = std::max(r->boxSelectStartY, worldY);
            r->box->clearAllSelections();
            r->box->selectInBox(minX, minY, maxX, maxY);
        }
        return true;
    }
    return false;
}

bool ModeDispatcher::handleIntersectionMode(GLESRenderer* r, int action, float worldX, float worldY) {
    if (action != ACTION_DOWN) return false;

    float tolerance = 5.0f * r->pickScale / r->zoomLevel;
    // EN YAKIN gövde (z-sırasıyla ilk değil) — bkz. findNearestBodyHit. findShapeAt
    // grip önceliğiyle seçiyordu: eş merkezli dairelerde ortak merkez grip'i, parmak
    // öteki dairenin TAM üstündeyken listede önce gelen daireyi seçtiriyordu.
    SelectionResult res = findNearestBodyHit(r, worldX, worldY, tolerance, [](const SelectionResult& c) {
        return c.bShape->parent->getIntersectionData().category != CAT_POINT;
    });

    if (res.bShape == nullptr || res.bShape->parent == nullptr) {
        // Boşa dokunuldu: ilk seçimi iptal et (çift kısıt moduyla aynı).
        if (r->intersectionShape1) r->box->clearAllSelections();
        r->intersectionShape1 = nullptr;
        return false;
    }

    Shape* selected = res.bShape->parent;

    // Seçimler VURGULANIR (çift kısıt moduyla aynı desen). Eskiden bu mod hiç vurgulamıyordu:
    // kullanıcı iki çizgiye dokundu, ikisi de seçim rengini almadı (2026-11-12, telefonda bildirildi).
    if (r->intersectionShape1 == nullptr) {
        r->box->clearAllSelections();
        ShapeRepository::selectWholeShape(selected);
        r->intersectionShape1 = selected;
        LOGD("Intersection: Birinci sekil secildi.");
    } else if (r->intersectionShape1 == selected) {
        r->box->clearAllSelections();          // aynı şekle tekrar dokunuş → iptal
        r->intersectionShape1 = nullptr;
    } else {
        LOGD("Intersection: Ikinci sekil secildi. GL thread'ine erteleniyor...");
        r->box->clearAllSelections();
        r->pendingIntersectionA = r->intersectionShape1;
        r->pendingIntersectionB = selected;
        r->intersectionShape1 = nullptr;
        r->intersectionShape2 = nullptr;
    }
    return true;
}

// Çokgen'in yardımcı çevrel dairesi köşelere KISITLANMADI (bilinçli — bkz.
// ShapeRepository::create_polygon) — bu yüzden "dairenin merkezini taşıyınca çokgen de
// taşınsın" isteği (2026-08-25, kullanıcı geri bildirimi) bir ÇÖZÜCÜ kısıtlaması değil,
// SAF bir sürükleme-katmanı davranışı: hangi Line'ların "bu çokgene ait" sayılacağı
// SAKLANMIYOR (undo/redo/kayıt-yükleme sırasında Shape* işaretçileri geçersiz kalırdı —
// CornerArtifacts'teki AYNI ders), her sürüklemede GEOMETRİK imzayla (iki ucu da eski
// merkezden eski yarıçap kadar uzakta mı) yeniden bulunuyor. Kullanıcı "sadece taşıma
// birlikte" seçeneğini seçti — yarıçap değişimi (BODY_RING sürüklemesi) çokgeni ETKİLEMEZ.
static void translateConstructionPolygonWith(ShapeBox* box, Ring* ring, double oldCx, double oldCy) {
    double newCx, newCy;
    if (!box->getGripPosition(ring, CENTER_POINT_RING, newCx, newCy)) return;
    double dx = newCx - oldCx, dy = newCy - oldCy;
    if (dx * dx + dy * dy < 1e-9f) return;

    const double eps = std::max(1.0, ring->radius * 0.02);
    for (Shape* other : box->shapes) {
        auto* line = dynamic_cast<Line*>(other);
        if (!line) continue;
        float d1 = std::hypot((double)(line->x1 - oldCx), (double)(line->y1 - oldCy));
        float d2 = std::hypot((double)(line->x2 - oldCx), (double)(line->y2 - oldCy));
        if (std::fabs(d1 - ring->radius) < eps && std::fabs(d2 - ring->radius) < eps) {
            line->updateFromGrip(BODY_LINE, line->x1 + dx, line->y1 + dy, 0.0f, 0.0f);
        }
    }
}

void ModeDispatcher::processPendingUpdates(GLESRenderer* r) {
    // Kutu Seçimi'nin toplu taşıması — GERÇEK öteleme (GL çağrıları içerir) SADECE
    // burada, GL thread'inde yapılır (dokunma thread'i sadece deltayı biriktirdi,
    // bkz. InputHandler::handleMove). nextUpdate'ten TAMAMEN bağımsız bir bekleyen
    // işlem — aynı karede ikisi de aktif OLAMAZ (tek-şekil sürüklemesi multiDragActive
    // iken hiç başlamıyor, InputHandler'daki erken dönüş sayesinde).
    if (r->multiDragPending) {
        r->box->translateSelectedBy(r->multiDragDX, r->multiDragDY);
        r->multiDragPending = false;
    }
    if (r->nextUpdate.active) {
        Shape* s = r->nextUpdate.shape;
        ShapeType part = r->nextUpdate.part;
        if (s && s->dragFreesArcSweeps && dynamic_cast<Arc*>(s) && (part == START_POINT || part == END_POINT)) {
            // Yay ucundan çekmek öbür ucun açısını donuk tutar; bu yayda iki uç birlikte oynamak zorunda. Aynı köşedeki çizgi ucu
            // sürüklenir (aynı nokta; hangisinin seçildiği dokunuşa bağlıydı: sağ köşe oynuyor, sol köşe oynamıyordu).
            const int gi = r->box->findGroupFor(s, part);
            if (gi >= 0)
                for (const auto& m : r->box->coincidentGroups[gi].members)
                    if (dynamic_cast<Line*>(m.first) && (m.second == START_POINT || m.second == END_POINT)) { s = m.first; part = m.second; break; }
        }

        // BODY_LINE/BODY_ARC/BODY_ELLIPSE şeklin TÜMÜNÜ öteler (tüm grip'lerini birlikte
        // taşır). Karar ShapeBox::isBodyDragBlockedByPin'de (CoincidentConstraint) — test düzeneği
        // (deviceDragFrame) AYNI kodu çağırsın diye. 2026-11-16 (50. teknik resim, KULLANICI KARARI
        // "dönerek izlesin"): ORİJİNE çivili grip de artık engellemez (fonksiyon her zaman false):
        // kulis (başı orijinde) gövdeden çekilince orijin etrafında döner; tam kısıtlı şekil
        // enforceConstraintsStrict'in kapısında SESSİZCE reddedilir. Önceden orijin pini engelliyor,
        // şekil tam kısıtlı değilse aşağıdaki blok her karede sahte "çelişiyor" bildirimi veriyordu;
        // blok artık yalnız yarıçap / açı kilidinde çalışır.
        // 2026-11-15 (49. teknik resim): eskiden X/Y EKSENİNE çivili grip de engelliyordu
        // ("pin keyfi bir yere taşınır, düzeltecek serbest kanal kalmaz" — çözücünün eski
        // hâli). Sol çene (üst ucu X eksenindeki eklemle çakışık) gövdeden sürüklenemiyor ve
        // sahte "çelişiyor" bildirimi çıkıyordu. Artık eksen pini engellemez: gövde parmağa
        // taşındıktan sonra projectBodyDragOntoPinnedAxis şekli eksene geri izdüşürür (tek
        // eksen) ya da çözücüye bırakır (iki eksen); enforceConstraintsStrict 1. faz oturmazsa
        // 2. fazda (parmak çekişi) şekli parmağa en yakın geçerli konuma oturtur.
        // Sıradan (pinsiz) bir çakışıklık ENGELLEMEZ — çözücü zaten çakışık ortağı peşinden
        // doğru şekilde sürüklüyor. BODY_RING bu gruba hiç GİRMEZ: Ring'de gövdeden tutmak
        // SADECE yarıçapı değiştirir, merkezi ETKİLEMEZ (bkz. Ring::updateFromGrip) —
        // merkezin pinli olması gövdeden yarıçap değiştirmeyi engellememeli. BODY_POINT de
        // bu gruba GİRMEZ: Point şeklinin TEK grip'i zaten BODY_POINT'in kendisi (Line/Arc'ın
        // aksine "birlikte taşınan başka bir grip" yok) — bu yüzden aşağıdaki tek-grip
        // (pinCat) yoluna düşmeli, eksene pinliyken eksen boyunca kayabilmeli.
        // BODY_ELLIPSE de bu gruba GİRER (Line/Arc gibi tüm şekli öteler) — Ring'in
        // aksine Ellipse'in rx/ry için AYRI grip'leri (RX_POINT/RY_POINT) olduğundan
        // "gövde=yarıçap" istisnasına gerek yok, tutarlı "gövde=taşıma" izlenebiliyor.
        bool blockedByCoincidence = r->box->isBodyDragBlockedByPin(s, part);

        // Yarıçapı sabitlenmiş (GC_RADIUS) bir Arc/Ring, yarıçapı DOĞRUDAN ezen jestle
        // (Ring gövdesi sürükleme / Arc uç noktası sürükleme) artık değiştirilemez —
        // bu jestler updateFromGrip içinde radius'u anında hesaplayıp yazıyor;
        // enforceConstraints'in bunu geri düzeltecek serbest bir kanalı kalmıyor,
        // yani yanlış yarıçap sessizce kalıcı oluyordu. Merkezi taşımak (CENTER_POINT_*)
        // yarıçapa dokunmadığı için etkilenmez.
        bool isRadiusReshapeDrag = (part == BODY_RING || part == START_POINT || part == END_POINT);
        bool blockedByRadiusLock = (isRadiusReshapeDrag && r->box->isRadiusLocked(s)) ||
            ((part == RX_POINT || part == RY_POINT) && r->box->isEllipseAxisLocked(s, part));

        // Kendi açısı (GC_ANGLE, self) sabitlenmiş bir Arc'ın START/END_POINT'i de AYNI
        // sebeple (açı bir çözücü kanalı değil, updateFromGrip'te anında hesaplanıp
        // yazılıyor) doğrudan sürüklenerek bozulamaz — isRadiusLocked guard'ıyla birebir
        // aynı desen. BODY_ARC (tüm-şekli-öteleme) etkilenmez, süpürmeyi değiştirmez.
        bool blockedByAngleLock = (part == START_POINT || part == END_POINT) && r->box->isAngleLocked(s);

        if (blockedByCoincidence || blockedByRadiusLock || blockedByAngleLock) {
            // TAM KISITLI şekilde bildirim YOK (kullanıcı kararı 2026-11-14): çelişki değil, oynayacak
            // bir şey yok — enforceConstraintsStrict'teki sessiz ret ile aynı kural. (43. teknik resim:
            // orijine çivili sabit uzuv gövdeden sürüklenince sahte "çelişiyor" bildirimi çıkıyordu.)
            if (!s->isFullyConstrained)
                r->box->reportConstraintConflict(TR("Kısıtlamalar birbiriyle çelişiyor. Kısıtlamalardan birini kaldırın.", "The constraints conflict with each other. Remove one of the constraints."));
            r->nextUpdate.active = false;
            return;
        }

        // Doğrudan tek bir grip'i sürüklüyorsak (START/END_POINT, CENTER_POINT_ARC/RING,
        // BODY_POINT — yukarıdaki iki blokta ele alınan BODY_LINE/ARC/RING DIŞINDAKİ
        // her şey) ve bu grip bir eksene/orijine çakışıksa: GERÇEKTEN çözülüp
        // çözülemediğine (residual eşiği) bakarız, sabit bir kural listesiyle
        // ("mesafe verilmişse kilitli" gibi) DEĞİL. Bu, örn. aynı eksene çakışık iki
        // nokta arasına mesafe verilmiş olsa bile birini sürükleyince diğerinin
        // (eksende kalarak) peşinden gelmesini doğru şekilde ÇÖZER — ama orijine (ya
        // da başka tam-sabit bir noktaya) mesafe verilmişse gerçekten kilitli kalır.
        // ── Sürükleme öncesi anlık görüntü ──────────────────────────────────
        // Çözülemeyen bir sürükleme GERİ ALINIR. Eskiden yalnızca eksene/orijine
        // pinli grip'lerde böyleydi; diğer tüm sürüklemeler enforceConstraints'in
        // "her zaman commit et" yolundan geçiyordu — yani çözücü çelişkiyi bildirse
        // BİLE en-küçük-kareler uzlaşması şekillere yazılıyor ve kullanıcının kısıtlı
        // çizimi görünürde BOZULUYORDU (2026-08-21'de bildirildi). Artık her sürükleme
        // strict: çözülemezse hiçbir şey değişmez, yalnızca uyarı çıkar.
        // Çözücünün sonucu strict yolda zaten commit edilmediği için geri alınacak
        // tek şey, aşağıda BİZİM uyguladığımız updateFromGrip.
        // getGripPosition gövde sürüklemelerini (BODY_*) bilmez; onlar ayrı yakalanır.
        double undoX = 0.0, undoY = 0.0, undoRadius = 0.0;
        bool  undoValid = false;
        if (part == BODY_LINE) {
            if (auto* l = dynamic_cast<Line*>(s)) {   // BODY_LINE x1'i parmağa taşır
                undoX = l->x1; undoY = l->y1; undoValid = true;
            }
        } else if (part == BODY_ARC) {
            if (auto* a = dynamic_cast<Arc*>(s)) {    // BODY_ARC merkezi taşır
                undoX = a->getCenterX(); undoY = a->getCenterY(); undoValid = true;
            }
        } else if (part == BODY_RING) {
            if (auto* ring = dynamic_cast<Ring*>(s)) {   // BODY_RING yalnızca yarıçapı değiştirir
                undoRadius = ring->radius; undoValid = true;
            }
        } else if (part == BODY_ELLIPSE) {
            if (auto* ellipse = dynamic_cast<Ellipse*>(s)) {   // BODY_ELLIPSE merkezi taşır
                undoX = ellipse->cx; undoY = ellipse->cy; undoValid = true;
            }
        } else {
            undoValid = r->box->getGripPosition(s, part, undoX, undoY);
        }
        auto restoreDrag = [&]() {
            if (!undoValid) return;
            if (part == BODY_RING) {
                if (auto* ring = dynamic_cast<Ring*>(s)) ring->setRadiusKeepingCenter(undoRadius);
            } else {
                s->updateFromGrip(part, undoX, undoY, 0.0f, 0.0f);
            }
            s->setupGPU();
        };

        CoincidentMasterCategory pinCat = r->box->gripPinCategory(s, part);
        auto* sweepArc = (part == BODY_ARC && s->dragFreesArcSweeps && !r->box->isRadiusLocked(s)) ? dynamic_cast<Arc*>(s) : nullptr;
        if (sweepArc) {
            // Öteleyemeyen yay (bkz. Shape::dragFreesArcSweeps): gövdeden çekmek Daire'deki gibi yarıçapı değiştirir.
            const double nr = std::hypot(r->nextUpdate.x - sweepArc->getCenterX(), r->nextUpdate.y - sweepArc->getCenterY());
            if (nr > 1e-6) sweepArc->setRadiusKeepingAngles(nr);
        } else if (pinCat != CMC_GRIP) {
            s->updateFromGrip(part, r->nextUpdate.x, r->nextUpdate.y,
                              r->inputHandler->dragOffsetX, r->inputHandler->dragOffsetY);
            if (pinCat == CMC_AXIS_X || pinCat == CMC_AXIS_Y) {
                // Eksene pinli: dik yöndeki koordinatı 0'a kilitleyip düzelt — grip'in
                // KENDİ pin residual'ı böylece sürükleme sırasında hep sağlanmış olur,
                // sadece eksen boyunca kayar. Bu düzeltme olmadan her sürükleme (eksen
                // üzerinde bile olsa) pin'i ihlal edilmiş sayılıp geri alınırdı.
                double gx, gy;
                r->box->getGripPosition(s, part, gx, gy);
                if (pinCat == CMC_AXIS_X) gy = 0.0f; else gx = 0.0f;
                s->updateFromGrip(part, gx, gy, 0.0f, 0.0f);
            }
        } else {
            s->updateFromGrip(part, r->nextUpdate.x, r->nextUpdate.y,
                              r->inputHandler->dragOffsetX, r->inputHandler->dragOffsetY);
            // Gövde sürüklemesinde (BODY_LINE/ARC/ELLIPSE) eksene çivili grip'ler parmakla
            // birlikte eksenden çıkar: hepsi aynı eksendeyse şekli o eksene dik yönde rijit
            // öteleyip geri getir (yukarıdaki grip kuralının gövdedeki karşılığı). Diğer
            // parçalarda ve pinsiz şekillerde hiçbir şey yapmaz. (2026-11-15, 49. teknik resim)
            r->box->projectBodyDragOntoPinnedAxis(s, part);
        }
        // Gerçekten çözülemediyse (örn. orijin pini, tüketilmiş serbestlik derecesi,
        // ya da kullanıcının kısıtlı şeklini bozacak bir talep) sürükleme öncesine
        // dön. Uyarı enforceConstraintsStrict içinde zaten raporlandı.
        // Çizgi gövde sürüklemesinde parmağın ham konumu: çizgi son kabul edilen pozundan, tutulan nokta parmağa
        // gelecek kadar ötelenir (birikerek kayma olmasın), orijine çivili çizgi orijin etrafında döner — bkz.
        // ConstraintSolver.cpp, retranslateBodyDrag / rotateOriginPinnedBodyDrag; test düzeneği deviceDragFrame aynısını yapar.
        if (part == BODY_LINE) {
            r->box->bodyDragFingerX = r->nextUpdate.x; r->box->bodyDragFingerY = r->nextUpdate.y;
            r->box->bodyDragFingerValid = true;
        }
        if (!r->box->enforceConstraintsStrict(s, part)) {
            restoreDrag();
        } else {
            ConstraintSolver::recordJointSidesAfterDrag(r->box, s);
            auto* ring = (part == CENTER_POINT_RING && undoValid) ? dynamic_cast<Ring*>(s) : nullptr;
            if (ring && ring->isConstruction) translateConstructionPolygonWith(r->box, ring, undoX, undoY);
        }
        r->nextUpdate.active = false;
    }
}


bool ModeDispatcher::handleCoincidentMode(GLESRenderer* r, int action, float worldX, float worldY) {
    if (action != ACTION_DOWN) return false;

    float tolerance = 5.0f * r->pickScale / r->zoomLevel;

    // ── Grip noktası hit testi ÖNCE (body hit'leri atla) ─────────────────────
    // findShapeAt yerine tüm şekilleri tara: body hit'ler body'yi gizleyebilir (örn. arc2.body
    // arc1.endPoint'in üstüne düşebilir). Body'yi atla, grip noktasını önceliklendir.
    // ÖNEMLİ: eksen/orijin testinden ÖNCE çalışır — bir grip zaten bir eksene çakışık
    // kılınmışsa (tam o eksenin üzerinde oturuyorsa) yine de GRİP olarak seçilebilsin
    // diye (aksi halde eksene çakışık bir nokta bir daha asla grip olarak seçilemezdi).
    bool bodyOnlyHit = false;
    SelectionResult res = findNearestGripSkippingBodies(r, worldX, worldY, tolerance, bodyOnlyHit);
    bool haveGrip = (res.bShape != nullptr && res.bShape->parent != nullptr);

    if (!haveGrip) {
        // ── Axis / Origin hit testi (sadece grip bulunamadıysa) ─────────────────
        float distOrigin = sqrtf(worldX * worldX + worldY * worldY);
        bool hitOrigin = distOrigin <= tolerance;
        bool hitAxisX  = !hitOrigin && fabsf(worldY) <= tolerance;
        bool hitAxisY  = !hitOrigin && !hitAxisX && fabsf(worldX) <= tolerance;

        if (hitOrigin || hitAxisX || hitAxisY) {
            CoincidentMasterCategory cat = hitOrigin ? CMC_ORIGIN : (hitAxisX ? CMC_AXIS_X : CMC_AXIS_Y);

            if (r->coincidentFirstShape != nullptr) {
                // Birinci seçim bir grip noktasıysa: o nokta → eksen/orijin
                r->box->clearAllSelections();
                r->pendingCoincidentCategory   = cat;
                r->pendingCoincidentMaster     = nullptr;
                r->pendingCoincidentSlave      = r->coincidentFirstShape;
                r->pendingCoincidentSlaveType  = r->coincidentFirstType;
                r->coincidentFirstShape = nullptr;
                r->coincidentFirstType  = NONE;
                r->coincidentFirstIsAxis = false;
                LOGD("Coincident: Grip → Eksen/Orijin. GL thread'ine erteleniyor...");
            } else if (!r->coincidentFirstIsAxis) {
                // Hiçbir şey seçilmediyse: eksen/orijin birinci seçim
                r->coincidentFirstIsAxis  = true;
                r->coincidentFirstAxisCat = cat;
                LOGD("Coincident: Eksen/Orijin birinci secim olarak isaretlendi.");
            } else if (r->coincidentFirstAxisCat == cat) {
                // Aynı eksen/orijine tekrar tıklandı: iptal
                r->coincidentFirstIsAxis = false;
                LOGD("Coincident: Eksen/Orijin secimi iptal edildi.");
            } else {
                // Farklı eksen/orijin seçildi: yeni birinci seçim
                r->coincidentFirstAxisCat = cat;
            }
            return true;
        }
        // Hiç grip yok; body varsa miss sayma (kullanıcı yakın ama tam isabet yok)
        return !bodyOnlyHit ? false : true;
    }

    // Akıllı tercih (2026-11-17): eksen/orijin önce seçildiyse, ona ZATEN bağlı uç yerine aynı noktadaki öbür uç.
    if (r->coincidentFirstIsAxis) {
        const CoincidentMasterCategory cat = r->coincidentFirstAxisCat;
        res = preferOverlapping(r->box, res, tolerance, [&](Shape* s, ShapeType t) {
            const CoincidentMasterCategory k = r->box->gripPinCategory(s, t);
            return k == cat || k == CMC_ORIGIN;
        });
    }
    ShapeType hitType = res.bShape->shape_type;
    Shape* hitShape = res.bShape->parent;

    // Aynı noktada (tolerans içinde) duran, ilk uçla HENÜZ aynı grupta olmayan BAŞKA şeklin ucu (yoksa other == nullptr).
    // Hem "üst üste duran uçları birleştir" dalı hem de aşağıdaki eksene-bağlama dalının ön koşulu için tek yerde.
    auto findOverlapOther = [&](Shape*& other, ShapeType& otherType) {
        other = nullptr; otherType = NONE;
        const int myGroup = r->box->findGroupFor(hitShape, hitType);
        float best = tolerance;
        for (BasicShape* bs : r->box->points) {
            if (!bs || !bs->parent || bs->parent == hitShape) continue;
            double gx, gy;
            if (!r->box->getGripPosition(bs->parent, bs->shape_type, gx, gy)) continue;
            const float d = std::hypot(gx - worldX, gy - worldY);
            if (d > best) continue;
            if (myGroup >= 0 && r->box->findGroupFor(bs->parent, bs->shape_type) == myGroup) continue;
            best = d; other = bs->parent; otherType = bs->shape_type;
        }
    };

    if (r->coincidentFirstIsAxis) {
        // Eksen/orijin birinci seçimdi, grip ikinci seçim: grip → eksen/orijin
        r->coincidentFirstIsAxis = false;
        r->box->clearAllSelections();
        r->pendingCoincidentCategory   = r->coincidentFirstAxisCat;
        r->pendingCoincidentMaster     = nullptr;
        r->pendingCoincidentSlave      = hitShape;
        r->pendingCoincidentSlaveType  = hitType;
        LOGD("Coincident: Eksen/Orijin → Grip. GL thread'ine erteleniyor...");
    } else if (r->coincidentFirstShape == nullptr) {
        // İlk seçim: highlight
        res.bShape->isSelected = true;
        r->coincidentFirstShape = hitShape;
        r->coincidentFirstType  = hitType;
        LOGD("Coincident: Birinci grip nokta secildi (type=%d).", (int)hitType);
    } else if (r->coincidentFirstShape == hitShape && r->coincidentFirstType == hitType &&
               (std::sqrt(worldX * worldX + worldY * worldY) <= tolerance ||
                std::fabs(worldY) <= tolerance || std::fabs(worldX) <= tolerance) &&
               // Akıllı tercih (2026-11-17, 52. teknik resim): uç o eksene / orijine ZATEN bağlıysa eksene bağlamanın
               // anlamı yok — aşağıdaki "üst üste duran uçları birleştir" dalına düşer (makara merkezi, Y eksenine
               // çivili itici başıyla birleşir ve böylece eksene de bağlanır). Eskiden hiçbir şey olmuyordu.
               [&] {
                   const float dO = std::sqrt(worldX * worldX + worldY * worldY);
                   const CoincidentMasterCategory want = dO <= tolerance ? CMC_ORIGIN
                                                       : (std::fabs(worldY) <= tolerance ? CMC_AXIS_X : CMC_AXIS_Y);
                   const CoincidentMasterCategory k = r->box->gripPinCategory(hitShape, hitType);
                   if (k == want || k == CMC_ORIGIN) return false;
                   // Aynı noktada ilk uçla birleşmemiş başka bir uç varsa (53. teknik resim, emülatör: tabanın ucu C
                   // X ekseni üzerinde — krankın başı eksene bağlandı, tabanın ucuna DEĞİL) önce onu birleştir; eksene
                   // bağlama yalnız yanında başka uç yokken (tek başına orijine / eksene konan uç) yapılır.
                   Shape* o; ShapeType ot; findOverlapOther(o, ot);
                   return o == nullptr;
               }()) {
        // Aynı nokta ORİJİNİN/EKSENİN ÜSTÜNDE ve ona tekrar dokunuldu: hedef orijin/eksen.
        // (2026-11-06, kama kanallı mil: snap'le orijine konan daire merkezi orijine HİÇBİR
        // sırayla bağlanamıyordu — grip her zaman orijinden önce seçiliyor, aynı grip'e
        // ikinci dokunuş da iptal ediyordu.)
        const float distOrigin = std::sqrt(worldX * worldX + worldY * worldY);
        const CoincidentMasterCategory cat = distOrigin <= tolerance ? CMC_ORIGIN
                                           : (std::fabs(worldY) <= tolerance ? CMC_AXIS_X : CMC_AXIS_Y);
        r->box->clearAllSelections();
        r->pendingCoincidentCategory   = cat;
        r->pendingCoincidentMaster     = nullptr;
        r->pendingCoincidentSlave      = hitShape;
        r->pendingCoincidentSlaveType  = hitType;
        r->coincidentFirstShape = nullptr;
        r->coincidentFirstType  = NONE;
    } else if (r->coincidentFirstShape == hitShape && r->coincidentFirstType == hitType) {
        // Aynı noktaya tekrar tıklandı. Parmağın altında BAŞKA bir şeklin henüz bağlı
        // olmayan grip'i varsa hedef odur (2026-11-07, eğik kanallı plaka: snap'le kanal
        // ucuna konan daire merkezi 0.6 px ötede duruyordu; iki dokunuş da en yakın aynı
        // grip'i seçtiği için üst üste duran iki nokta HİÇBİR sırayla birleştirilemiyordu).
        // Yoksa iptal.
        Shape* other = nullptr;
        ShapeType otherType = NONE;
        findOverlapOther(other, otherType);
        r->box->clearAllSelections();
        if (other) {
            r->pendingCoincidentCategory   = CMC_GRIP;
            r->pendingCoincidentMaster     = hitShape;
            r->pendingCoincidentMasterType = hitType;
            r->pendingCoincidentSlave      = other;
            r->pendingCoincidentSlaveType  = otherType;
            LOGD("Coincident: ust uste duran grip'ler birlestiriliyor.");
        } else {
            LOGD("Coincident: Secim iptal edildi.");
        }
        r->coincidentFirstShape = nullptr;
        r->coincidentFirstType  = NONE;
    } else if (r->coincidentFirstShape == hitShape) {
        // Aynı şeklin iki noktası: çakışık yapılamaz, seçimi iptal et
        r->box->clearAllSelections();
        r->coincidentFirstShape = nullptr;
        r->coincidentFirstType  = NONE;
        LOGD("Coincident: Aynı şeklin iki noktası çakışık yapılamaz.");
    } else {
        // İkinci grip: kısıtlama oluştur
        r->box->clearAllSelections();
        r->pendingCoincidentCategory   = CMC_GRIP;
        r->pendingCoincidentMaster     = r->coincidentFirstShape;
        r->pendingCoincidentMasterType = r->coincidentFirstType;
        r->pendingCoincidentSlave      = hitShape;
        r->pendingCoincidentSlaveType  = hitType;
        r->coincidentFirstShape = nullptr;
        r->coincidentFirstType  = NONE;
        LOGD("Coincident: Grip → Grip. GL thread'ine erteleniyor...");
    }
    return true;
}

bool ModeDispatcher::handleGeometricConstraintMode(GLESRenderer* r, float worldX, float worldY,
                                                  GeometricConstraintType gcType) {
    float tolerance = 5.0f * r->pickScale / r->zoomLevel;
    // Gövdesi en yakın şekil — bkz. ShapeRepository::findShapeNearestBody.
    SelectionResult res = r->box->findShapeNearestBody(worldX, worldY, tolerance);
    if (res.bShape == nullptr || res.bShape->parent == nullptr) return false;
    Shape* shape = res.bShape->parent;
    if (shape->getIntersectionData().category == CAT_POINT) return false;
    if (!dynamic_cast<Line*>(shape)) return true; // çizgi değil ama bir şeye dokunuldu → miss değil

    r->pendingGeometricShape = shape;
    r->pendingGeometricType  = gcType;
    return true;
}

bool ModeDispatcher::handlePairConstraintMode(GLESRenderer* r, float worldX, float worldY,
                                             GeometricConstraintType gcType) {
    float tolerance = 5.0f * r->pickScale / r->zoomLevel;
    // Gövdesi en yakın şekil — bkz. ShapeRepository::findShapeNearestBody.
    SelectionResult res = r->box->findShapeNearestBody(worldX, worldY, tolerance);
    if (res.bShape == nullptr || res.bShape->parent == nullptr) {
        // Boşa tıklandı: ilk seçimi iptal et
        if (r->pairFirstShape) r->box->clearAllSelections();
        r->pairFirstShape = nullptr;
        return false;
    }
    Shape* shape = res.bShape->parent;
    // Paralel/Eş Uzunluk sadece çizgi kabul eder; Teğet çizgi, yay veya halka (daire)
    // kabul eder; Eş Yarıçap/Eş Merkezli sadece yay/halka (daire) kabul eder.
    bool isCircle = dynamic_cast<Arc*>(shape) || dynamic_cast<Ring*>(shape);
    bool validType = (gcType == GC_EQUAL_RADIUS || gcType == GC_CONCENTRIC) ? isCircle
                    : dynamic_cast<Line*>(shape) || ((gcType == GC_TANGENT || gcType == GC_EQUAL_LENGTH) && isCircle);
    if (!validType) return true; // uygun tip değil → miss değil

    if (r->pairFirstShape == nullptr) {
        // İlk seçim — VURGULANIR ki kullanıcı ikinci seçimin beklendiğini görsün
        // (Çakışıklık/Simetri ile aynı); uygulanınca ya da iptalde kalkar.
        r->box->clearAllSelections();
        ShapeRepository::selectWholeShape(shape);
        r->pairFirstShape = shape;
        return true;
    }
    if (r->pairFirstShape == shape) {
        // Aynı çizgiye tekrar tıklandı → iptal
        r->box->clearAllSelections();
        r->pairFirstShape = nullptr;
        return true;
    }
    // İkinci seçim: kısıtlamayı GL thread'ine aktar
    r->box->clearAllSelections();
    r->pendingPairA    = r->pairFirstShape;
    r->pendingPairB    = shape;
    r->pendingPairType = gcType;
    r->pairFirstShape  = nullptr;
    return true;
}

// Sabit Nokta: tek dokunuşlu grip seçimi — handleCoincidentMode'un grip-bulma
// döngüsüyle AYNI desen (body hit'leri atla, gerçek bir grip bul) ama TEK adımlı:
// seçilen grip GL thread'ine (pendingFixedPointShape/Grip) ertelenir, orada MEVCUT
// konumu varsayılan değer olarak X/Y dialoguna taşınır (kullanıcı düzenleyip onaylar
// — bkz. GLES_Renderer.h'deki fixedPointAwaitingValue açıklaması).
bool ModeDispatcher::handleFixedPointMode(GLESRenderer* r, float worldX, float worldY) {
    float tolerance = 5.0f * r->pickScale / r->zoomLevel;
    bool bodyOnlyHit = false;
    SelectionResult res = findNearestGripSkippingBodies(r, worldX, worldY, tolerance, bodyOnlyHit);
    // Hiç grip yok; gövde varsa miss sayma (kullanıcı yakın ama tam isabet yok) —
    // handleCoincidentMode'daki AYNI kural.
    if (res.bShape == nullptr || res.bShape->parent == nullptr) return bodyOnlyHit;
    // Akıllı tercih (2026-11-17): aynı noktada zaten sabit (Sabit Nokta ya da eksen/orijin pini) olmayan bir uç varsa o.
    res = preferOverlapping(r->box, res, tolerance, [&](Shape* s, ShapeType t) {
        for (const auto& gc : r->box->geometricConstraints)
            if (gc.type == GC_FIXED_POINT && gc.shape == s && gc.gripA == t) return true;
        return r->box->gripPinCategory(s, t) == CMC_ORIGIN;
    });

    r->pendingFixedPointShape = res.bShape->parent;
    r->pendingFixedPointGrip  = res.bShape->shape_type;
    return true;
}

// Tek-şekil boyutsal kısıtlama seçimi (Yarıçap: Arc/Ring). r->handleGeometricConstraintMode
// ile aynı desen — tek dokunuşta anında seçilir, ama SONUCU render()'da doğrudan
// uygulamak yerine dialog bekleyen bir state'e yazılır (bkz. GLES_Renderer.h'deki
// r->dimensionAwaitingValue açıklaması). Uzunluk artık ayrı değil — r->handleLengthMode
// (Mesafe ile birleşti) kullanıyor.
bool ModeDispatcher::handleDimensionShapeMode(GLESRenderer* r, float worldX, float worldY, GeometricConstraintType gcType) {
    float tolerance = 5.0f * r->pickScale / r->zoomLevel;
    // Yalnızca daire/yay adayları arasında EN YAKIN gövde (2026-11-06, bağlantı kolu
    // çiziminde bulundu): findShapeAt grip önceliğiyle seçiyordu — eş merkezli göbek +
    // delikte deliğin TAM üstüne dokunmak, 21 px ötedeki ORTAK merkez grip'i yüzünden
    // göbeği seçti (yarıçap ölçüsü yanlış daireye gidecekti). Filtre ayrıca yakındaki
    // bir çizginin daireyi "gölgelemesini" de önler.
    auto isCircle = [](const SelectionResult& c) {
        Shape* s = c.bShape->parent;
        return dynamic_cast<Arc*>(s) != nullptr || dynamic_cast<Ring*>(s) != nullptr ||
               dynamic_cast<Ellipse*>(s) != nullptr;
    };
    SelectionResult res = findNearestBodyHit(r, worldX, worldY, tolerance, isCircle);
    if (res.bShape == nullptr || res.bShape->parent == nullptr) {
        // Daire yok: başka bir şekle dokunulduysa "uygun tip değil → miss değil".
        SelectionResult any = findNearestBodyHit(r, worldX, worldY, tolerance, [](const SelectionResult& c) {
            return c.bShape->parent->getIntersectionData().category != CAT_POINT;
        });
        return any.bShape != nullptr && any.bShape->parent != nullptr;
    }
    Shape* shape = res.bShape->parent;

    // Elips: dokunulan yer hangi eksene daha yakınsa o yarı eksen ölçülür (yan = Rx, üst/alt = Ry).
    r->pendingDimensionGrip = NONE;
    if (auto* el = dynamic_cast<Ellipse*>(shape)) {
        const double nx = std::fabs(worldX - el->cx) / std::max(el->rx, 1e-6);
        const double ny = std::fabs(worldY - el->cy) / std::max(el->ry, 1e-6);
        r->pendingDimensionGrip = (nx >= ny) ? RX_POINT : RY_POINT;
    }
    r->pendingDimensionShape = shape;
    r->pendingDimensionType  = gcType;
    return true;
}

// Grip-çifti boyutsal kısıtlama seçimi (Yatay/Dikey Mesafe). r->handleCoincidentMode'un
// grip-hit döngüsünü (body hit'leri atlayıp grip arayan kısmı) taklit eder — ikisi de
// gerçek bir grip OLABİLİR ya da (sadece ikinci dokunuşta) orijin olabilir (nokta-çizgi
// dik mesafe fallback'i yok; o artık r->handleLengthMode'da).
bool ModeDispatcher::handleDimensionPairMode(GLESRenderer* r, float worldX, float worldY, GeometricConstraintType gcType) {
    float tolerance = 5.0f * r->pickScale / r->zoomLevel;

    // EN YAKIN grip (z-sırasıyla İLK değil). 2026-11-04, DIN rayı kesitinde ölçüldü:
    // köşeye TAM dokunulduğu halde 1 birim (23 px) ötedeki, listede sonra gelen grip
    // seçiliyor ve derinlik ölçüsü yanlış köşeye bağlanıyordu.
    bool bodyOnlyHit = false;
    SelectionResult res = findNearestGripSkippingBodies(r, worldX, worldY, tolerance, bodyOnlyHit);

    bool haveGrip = (res.bShape != nullptr && res.bShape->parent != nullptr);
    // Orijin ve eksenler ölçünün ikinci tarafı olabilir (bir noktanın koordinatını
    // ölçmenin CAD'deki yolu). Sıra handleCoincidentMode ile aynı: önce grip, sonra
    // orijin, sonra eksenler — eksene çakışık bir grip yine de grip olarak seçilebilsin.
    bool hitOrigin = !haveGrip && (std::sqrt(worldX * worldX + worldY * worldY) <= tolerance);
    bool hitAxisX  = !haveGrip && !hitOrigin && std::fabs(worldY) <= tolerance;
    bool hitAxisY  = !haveGrip && !hitOrigin && !hitAxisX && std::fabs(worldX) <= tolerance;

    if (r->dimFirstShape == nullptr) {
        // İlk seçim HER ZAMAN gerçek bir grip olmalı (orijin/eksen sadece ikinci seçim olabilir)
        if (!haveGrip) return false;
        res.bShape->isSelected = true;
        r->dimFirstShape = res.bShape->parent;
        r->dimFirstType  = res.bShape->shape_type;
        announceOverlap(r->box, r->dimFirstShape, r->dimFirstType, tolerance);
        return true;
    }
    if (haveGrip && cycleOverlappingPick(r->box, res, tolerance, r->dimFirstShape, r->dimFirstType)) return true;

    if (hitOrigin || hitAxisX || hitAxisY) {
        // Tanımsız kombinasyonu değer diyaloğuna GİRMEDEN reddet: bir noktanın X eksenine
        // yatay (ya da Y eksenine dikey) mesafesi yoktur — nokta eksen boyunca serbestçe
        // kayar. Çekirdekte de aynı kontrol var (DimensionalConstraints::addDistance),
        // burada olması kullanıcıya boş yere sayı sordurmamak için.
        if ((gcType == GC_DISTANCE_H && hitAxisX) || (gcType == GC_DISTANCE_V && hitAxisY)) {
            r->box->reportConstraintConflict(
                gcType == GC_DISTANCE_H ? TR("Yatay mesafe X eksenine göre tanımsız — Y eksenini seçin.", "Horizontal distance is undefined relative to the X axis — select the Y axis.")
                                        : TR("Dikey mesafe Y eksenine göre tanımsız — X eksenini seçin.", "Vertical distance is undefined relative to the Y axis — select the X axis."));
            r->box->clearAllSelections();
            r->dimFirstShape = nullptr;
            r->dimFirstType  = NONE;
            return true;
        }
        r->box->clearAllSelections();
        r->pendingDimPairA     = r->dimFirstShape;
        r->pendingDimPairAGrip = r->dimFirstType;
        r->pendingDimPairB     = nullptr;
        r->pendingDimPairBGrip = NONE;
        r->pendingDimPairBRef  = hitOrigin ? CMC_ORIGIN : (hitAxisX ? CMC_AXIS_X : CMC_AXIS_Y);
        r->pendingDimPairType  = gcType;
        r->dimFirstShape = nullptr;
        r->dimFirstType  = NONE;
        return true;
    }

    if (!haveGrip) return false;

    if (r->dimFirstShape == res.bShape->parent && r->dimFirstType == res.bShape->shape_type) {
        // Aynı noktaya tekrar tıklandı: iptal
        r->box->clearAllSelections();
        r->dimFirstShape = nullptr;
        r->dimFirstType  = NONE;
        return true;
    }
    r->box->clearAllSelections();
    r->pendingDimPairA     = r->dimFirstShape;
    r->pendingDimPairAGrip = r->dimFirstType;
    r->pendingDimPairB     = res.bShape->parent;
    r->pendingDimPairBGrip = res.bShape->shape_type;
    r->pendingDimPairType  = gcType;
    r->dimFirstShape = nullptr;
    r->dimFirstType  = NONE;
    return true;
}

// "Uzunluk/Mesafe" modu — eskiden ayrı iki buton olan Uzunluk (GC_LENGTH) ve
// Mesafe (GC_DISTANCE_DIRECT) burada TEK butonda birleşiyor. Ayrım dokunulan
// yere göre yapılıyor: bir çizginin GÖVDESİNE (uçları değil, ortası) dokunulursa
// eski Uzunluk davranışı — tek dokunuşla o çizginin kendi uzunluğu sabitlenir.
// Bir GRİP'e (nokta, çizgi ucu, arc/ring merkezi) dokunulursa r->handleDimensionPairMode
// ile aynı iki-dokunuşlu Mesafe akışı başlar (ikinci dokunuşta grip yerine bir
// Line gövdesine dokunulursa noktadan-çizgiye dik mesafe olarak kabul edilir).
bool ModeDispatcher::handleLengthMode(GLESRenderer* r, float worldX, float worldY) {
    float tolerance = 5.0f * r->pickScale / r->zoomLevel;

    // Grip de gövde de EN YAKIN olan (z-sırasıyla ilk değil) — bkz. handleDimensionPairMode.
    bool bodyOnlyHit = false;
    SelectionResult res = findNearestGripSkippingBodies(r, worldX, worldY, tolerance, bodyOnlyHit);
    Shape* bodyLineHit = nullptr;
    {
        SelectionResult b = findNearestBodyHit(r, worldX, worldY, tolerance, [](const SelectionResult& c) {
            return c.bShape->shape_type == BODY_LINE;
        });
        if (b.bShape) bodyLineHit = b.bShape->parent;
    }
    bool haveGrip = (res.bShape != nullptr && res.bShape->parent != nullptr);

    if (r->dimFirstShape == nullptr) {
        if (haveGrip) {
            // Mesafe akışını başlat (Uzunluk = Mesafe'nin özel bir hali sayılır)
            res.bShape->isSelected = true;
            r->dimFirstShape = res.bShape->parent;
            r->dimFirstType  = res.bShape->shape_type;
            announceOverlap(r->box, r->dimFirstShape, r->dimFirstType, tolerance);
            return true;
        }
        if (bodyLineHit != nullptr) {
            // Çizginin gövdesi: eski Uzunluk davranışı, anında
            r->pendingDimensionShape = bodyLineHit;
            r->pendingDimensionType  = GC_LENGTH;
            return true;
        }
        return false; // miss
    }

    // Mesafe akışı sürüyor — ikinci dokunuş
    if (haveGrip) {
        if (cycleOverlappingPick(r->box, res, tolerance, r->dimFirstShape, r->dimFirstType)) return true;
        if (r->dimFirstShape == res.bShape->parent && r->dimFirstType == res.bShape->shape_type) {
            // Aynı noktaya tekrar tıklandı: iptal
            r->box->clearAllSelections();
            r->dimFirstShape = nullptr;
            r->dimFirstType  = NONE;
            return true;
        }
        r->box->clearAllSelections();
        r->pendingDimPairA     = r->dimFirstShape;
        r->pendingDimPairAGrip = r->dimFirstType;
        r->pendingDimPairB     = res.bShape->parent;
        r->pendingDimPairBGrip = res.bShape->shape_type;
        r->pendingDimPairType  = GC_DISTANCE_DIRECT;
        r->dimFirstShape = nullptr;
        r->dimFirstType  = NONE;
        return true;
    }

    // Grip yok — bir Line gövdesine "noktadan çizgiye dik mesafe" olarak izin ver
    if (bodyLineHit != nullptr && bodyLineHit != r->dimFirstShape) {
        r->box->clearAllSelections();
        r->pendingDimPairA     = r->dimFirstShape;
        r->pendingDimPairAGrip = r->dimFirstType;
        r->pendingDimPairB     = bodyLineHit;
        r->pendingDimPairBGrip = NONE;
        r->pendingDimPairType  = GC_DISTANCE_DIRECT;
        r->dimFirstShape = nullptr;
        r->dimFirstType  = NONE;
        return true;
    }
    // Grip de Line gövdesi de yok — orijine ya da bir EKSENE dokunulduysa ona olan
    // (dik) mesafe olarak kabul et. Eksen sonsuz bir doğru; DIRECT'te dik mesafe
    // demek olduğundan Yatay/Dikey ayrımı gerekmez.
    {
        bool hitOrigin = std::sqrt(worldX * worldX + worldY * worldY) <= tolerance;
        bool hitAxisX  = !hitOrigin && std::fabs(worldY) <= tolerance;
        bool hitAxisY  = !hitOrigin && !hitAxisX && std::fabs(worldX) <= tolerance;
        if (hitOrigin || hitAxisX || hitAxisY) {
            r->box->clearAllSelections();
            r->pendingDimPairA     = r->dimFirstShape;
            r->pendingDimPairAGrip = r->dimFirstType;
            r->pendingDimPairB     = nullptr;
            r->pendingDimPairBGrip = NONE;
            r->pendingDimPairBRef  = hitOrigin ? CMC_ORIGIN : (hitAxisX ? CMC_AXIS_X : CMC_AXIS_Y);
            r->pendingDimPairType  = GC_DISTANCE_DIRECT;
            r->dimFirstShape = nullptr;
            r->dimFirstType  = NONE;
            return true;
        }
    }
    return bodyLineHit ? true : false; // yakın ama tam isabet yok → miss sayma
}

// Açı modu — diğer boyutsal-kısıtlama handler'larından farklı olarak GRİP değil
// GÖVDE (BODY_LINE/BODY_ARC) bazlı seçim kullanır (bir açı iki çizginin YÖNÜYLE
// ilgilidir, uçlarıyla değil). Üç durumu ayırt eder:
//  - Tek dokunuşta bir Arc'ın GÖVDESİ: anında, tek-şekil (yayın kendi start->end açısı)
//  - Bir Line'ın GÖVDESİ, sonra ikinci bir Line'ın GÖVDESİ: iki çizgi arası açı
//  - Bir Line'ın GÖVDESİ, sonra X/Y ekseni (pozisyonel hit-test, grip yok): eksene göre açı
bool ModeDispatcher::handleAngleMode(GLESRenderer* r, float worldX, float worldY) {
    float tolerance = 5.0f * r->pickScale / r->zoomLevel;

    SelectionResult res;
    res = findNearestBodyHit(r, worldX, worldY, tolerance, [](const SelectionResult& candidate) {
        ShapeType t = candidate.bShape->shape_type;
        if (t != BODY_LINE && t != BODY_ARC) return false; // sadece gövde hit'leri (grip'leri atla)
        // Pah (Chamfer) çizgileri KISA ve tam köşede duruyor — ters iterasyonda
        // (en son eklenen ÖNCE) h/v'den ÖNCE bulunup köşeye yakın bir dokunuşu
        // YUTUYORDU: kullanıcı "iki orijinal çizgi" seçtiğini sanırken aslında
        // "bir çizgi + pah kenarı" seçiyordu (2026-08-23 bildirildi — sonuç,
        // KISA pah kenarının büyük oranda dönüp ona çakışık olan uzun çizgiyi
        // peşinden büyük bir sıçramayla sürüklemesiydi, "çizgi ters yöne dönüyor"
        // izlenimi buydu). Açı modunda pah kenarları hedef OLAMAZ — dokunuş
        // ALTINDAKİ gerçek çizgiye (h/v) düşsün diye atlanır.
        auto* candLine = dynamic_cast<Line*>(candidate.bShape->parent);
        return !(candLine && candLine->isChamferEdge);
    });
    bool haveBody = (res.bShape != nullptr && res.bShape->parent != nullptr);

    if (r->angleFirstShape == nullptr) {
        if (!haveBody) return false; // miss — Açı her zaman bir gövdeyle başlamalı
        ShapeType t = res.bShape->shape_type;
        Shape* hitShape = res.bShape->parent;
        if (t == BODY_ARC) {
            // Tek-şekil: yayın kendi açısı, anında (diğer tek-şekil boyutsal
            // kısıtlamalarla — Yarıçap — aynı desen).
            r->pendingDimensionShape = hitShape;
            r->pendingDimensionType  = GC_ANGLE;
            return true;
        }
        // BODY_LINE: iki-adımlı seçimi başlat
        res.bShape->isSelected = true;
        r->angleFirstShape = hitShape;
        return true;
    }

    // İkinci seçim bekleniyor (ilk taraf her zaman bir Line)
    if (haveBody) {
        ShapeType t = res.bShape->shape_type;
        Shape* hitShape = res.bShape->parent;
        if (t == BODY_ARC) return true; // Line-Arc açısı desteklenmiyor → yakın ama uygun değil, miss sayma
        if (hitShape == r->angleFirstShape) {
            // Aynı çizgiye tekrar tıklandı: iptal
            r->box->clearAllSelections();
            r->angleFirstShape = nullptr;
            return true;
        }
        r->box->clearAllSelections();
        r->pendingAngleA       = r->angleFirstShape;
        r->pendingAngleB       = hitShape;
        r->pendingAngleAxisRef = CMC_GRIP;
        r->angleFirstShape = nullptr;
        return true;
    }

    // Gövde yok — X/Y eksenine dokunulduysa "eksene göre açı" olarak kabul et
    // (aynı önceliklendirme: X ekseni Y'den önce test edilir, mevcut eksen/orijin
    // testleriyle aynı sıra — bkz. handleTouch SELECT case).
    bool hitAxisX = fabsf(worldY) <= tolerance;
    bool hitAxisY = !hitAxisX && fabsf(worldX) <= tolerance;
    if (hitAxisX || hitAxisY) {
        r->box->clearAllSelections();
        r->pendingAngleA       = r->angleFirstShape;
        r->pendingAngleB       = nullptr;
        r->pendingAngleAxisRef = hitAxisX ? CMC_AXIS_X : CMC_AXIS_Y;
        r->angleFirstShape = nullptr;
        return true;
    }
    return false; // miss
}

// Trim (kırpma) modu — dokunulan şeklin, DOKUNULAN PARÇASINI siler. Grip'ler değil
// sadece GÖVDE hit'leri aranır (kırpma bir gövde parçasıyla ilgilidir, uçla değil).
// Asıl iş GL thread'ine ertelenir: ShapeBox::trimAt şekil silip yaratıyor.
Shape* ModeDispatcher::resolveTrimTarget(GLESRenderer* r, float worldX, float worldY) {
    const float tolerance = 5.0f * r->pickScale / r->zoomLevel;
    SelectionResult c = findNearestBodyHit(r, worldX, worldY, tolerance, curveBodyUnderFinger(r, worldX, worldY, tolerance));
    return (c.bShape && c.bShape->parent) ? c.bShape->parent : nullptr;
}

bool ModeDispatcher::handleTrimMode(GLESRenderer* r, float worldX, float worldY) {
    float tolerance = 5.0f * r->pickScale / r->zoomLevel;
    // EN YAKIN gövde (z-sırasıyla ilk değil) — bkz. findNearestBodyHit. 1 mm aralıklı
    // sac duvarlarında (DIN rayı) ilk isabet komşu duvar olabiliyordu.
    // Yalnızca BODY_* isabeti kabul etmek KISA parçaları kırpılamaz yapıyordu (2026-11-06,
    // kama kanallı mil: daire dışına taşan 1.54 birimlik kenar ucu): hitTest yakında bir
    // grip varsa önce onu döndürüyor, parçanın iki ucu da grip olunca üzerine nereden
    // dokunulsa aday eleniyordu. Uzat bu dersi zaten almıştı. Ölçüt artık GÖVDENİN
    // parmağa uzaklığı — daire merkezi gibi gövde dışı grip'ler yine elenir.
    SelectionResult candidate = findNearestBodyHit(r, worldX, worldY, tolerance, curveBodyUnderFinger(r, worldX, worldY, tolerance));
    if (candidate.bShape) {
        // Kırpma sırasında hiçbir şey seçili görünmesin (kullanıcının daha önce
        // SELECT modunda bıraktığı vurgu dahil). NOT: bu satır eskiden `hitTest`in
        // `isSelected` TOGGLE yan etkisini geri almak için vardı; o yan etki
        // 2026-08-29'da kaldırıldı (hitTest artık saf bir sorgu), satır ise ESKİ
        // vurguyu temizlemek için duruyor.
        r->box->clearAllSelections();
        {
            std::lock_guard<std::mutex> lk(r->pendingTrimMutex);
            r->pendingTrimQueue.emplace_back(worldX, worldY);   // şekli GL thread'i işlem anında yeniden çözer
        }
        return true;
    }
    return false; // gövdeye isabet yok
}

// Uzat modu — Trim ile aynı hit-test kuralı (yalnızca GÖVDE hit'leri; dokunuşun
// hangi UCA yakın olduğu ShapeBox::extendAt içinde belirlenir). Asıl iş GL
// thread'ine ertelenir: extendAt geometri + GPU verisi güncelliyor.
Shape* ModeDispatcher::resolveExtendTarget(GLESRenderer* r, float worldX, float worldY) {
    const float tolerance = 5.0f * r->pickScale / r->zoomLevel;
    SelectionResult c = findNearestBodyHit(r, worldX, worldY, tolerance, [](const SelectionResult& cc) {
        return dynamic_cast<Line*>(cc.bShape->parent) || dynamic_cast<Arc*>(cc.bShape->parent);
    });
    return (c.bShape && c.bShape->parent) ? c.bShape->parent : nullptr;
}

bool ModeDispatcher::handleExtendMode(GLESRenderer* r, float worldX, float worldY) {
    float tolerance = 5.0f * r->pickScale / r->zoomLevel;
    // EN YAKIN gövde (z-sırasıyla ilk değil) — bkz. findNearestBodyHit. 1 mm aralıklı
    // sac duvarlarında (DIN rayı) ilk isabet komşu duvar olabiliyordu.
    SelectionResult candidate = findNearestBodyHit(r, worldX, worldY, tolerance, [](const SelectionResult& c) {
        return dynamic_cast<Line*>(c.bShape->parent) || dynamic_cast<Arc*>(c.bShape->parent);
    });
    if (candidate.bShape) {
        Shape* parent = candidate.bShape->parent;
        // Fillet ile aynı gerekçe: Line/Arc::hitTest uç noktalara ÖNCELİK veriyor,
        // sadece gövde hit'i kabul etmek uca yakın dokunuşları yutuyordu. Uzatmada
        // kullanıcı zaten uzatmak istediği UCA dokunuyor — en kötü yer burasıydı.
        // (Kapalı eğri uzatılamaz; Ring/Point'i extendAt zaten reddediyor.)
        // Kırp'takiyle aynı gerekçe: uzatma sırasında eski vurgu görünmesin.
        // (Eskiden `hitTest`in toggle yan etkisini geri alıyordu; o yan etki artık YOK.)
        r->box->clearAllSelections();
        (void)parent;
        {
            std::lock_guard<std::mutex> lk(r->pendingExtendMutex);
            r->pendingExtendQueue.emplace_back(worldX, worldY);   // hedefi GL thread'i işlem anında yeniden çözer
        }
        return true;
    }
    return false;
}

// Yuvarlat modu — iki adımlı: sırayla İKİ ÇİZGİNİN gövdesine dokunulur. Dokunuş
// konumları saklanır çünkü dört köşeden HANGİSİNİN yuvarlatılacağını onlar belirler
// (dokunulan taraflar kalır). İkinci seçimden sonra yarıçap dialogu açılır; asıl
// işlem değer geldiğinde GL thread'inde yapılır.
bool ModeDispatcher::handleFilletMode(GLESRenderer* r, float worldX, float worldY) {
    float tolerance = 5.0f * r->pickScale / r->zoomLevel;
    // EN YAKIN gövde (z-sırasıyla ilk değil) — bkz. findNearestBodyHit. 1 mm aralıklı
    // sac duvarlarında (DIN rayı) ilk isabet komşu duvar olabiliyordu.
    SelectionResult c = findNearestBodyHit(r, worldX, worldY, tolerance, [](const SelectionResult& k) {
        return k.bShape->parent->getIntersectionData().category != CAT_POINT;
    });
    if (c.bShape) {
        Shape* hit = c.bShape->parent;
        // Hangi PARÇAYA isabet ettiği önemsiz, ŞEKLİN çizgi olması yeterli.
        // Line::hitTest uç noktalara gövdeden ÖNCE bakıyor; sadece BODY_LINE kabul
        // etmek, uca yakın dokunuşları sessizce yutuyordu — birbirine ULAŞMAYAN iki
        // çizgide kullanıcı doğal olarak boşluğa bakan uçlara dokunduğu için
        // yuvarlatma hiç çalışmıyordu. Taraf zaten dokunuş KONUMUNDAN belirleniyor,
        // uca yakın dokunmak da doğru tarafı veriyor.
        // Çizgi, Yay ve Daire yuvarlatılabilir; Nokta olamaz (2026-09-02'ye kadar
        // yalnızca çizgiler kabul ediliyordu — bkz. FilletTool'daki genel yol).

        if (r->filletFirstShape == nullptr) {
            // Vurgu ARTIK AÇIKÇA veriliyor. Eskiden bunu `Basic_*::hitTest`in
            // `isSelected` toggle YAN ETKİSİ sağlıyordu; hitTest saflaştırıldı
            // (2026-08-29), o yüzden vurguya ihtiyaç duyan her yer kendisi söylemeli.
            c.bShape->isSelected = true;
            r->filletFirstShape = hit;
            r->filletFirstX = worldX; r->filletFirstY = worldY;
            LOGD("Fillet: birinci cizgi secildi.");
            return true;
        }
        if (hit == r->filletFirstShape) {           // aynı çizgiye tekrar: seçimi tazele
            r->filletFirstX = worldX; r->filletFirstY = worldY;
            return true;
        }
        r->box->clearAllSelections();
        r->pendingFilletA  = r->filletFirstShape;
        r->pendingFilletAX = r->filletFirstX; r->pendingFilletAY = r->filletFirstY;
        r->pendingFilletB  = hit;
        r->pendingFilletBX = worldX;       r->pendingFilletBY = worldY;
        r->filletFirstShape = nullptr;
        LOGD("Fillet: ikinci cizgi secildi, yaricap isteniyor.");
        return true;
    }
    return false;
}

// Pah (Chamfer) modu — Yuvarlat ile birebir aynı iki adımlı akış (sırayla iki
// çizginin gövdesine dokun, dokunulan taraflar kalır), sadece sonuçta bir yay
// değil düz bir kesme çizgisi konuyor. Değer dialogu (mesafe) ikinci seçimden
// sonra açılır.
bool ModeDispatcher::handleChamferMode(GLESRenderer* r, float worldX, float worldY) {
    float tolerance = 5.0f * r->pickScale / r->zoomLevel;
    // EN YAKIN gövde (z-sırasıyla ilk değil) — bkz. findNearestBodyHit. 1 mm aralıklı
    // sac duvarlarında (DIN rayı) ilk isabet komşu duvar olabiliyordu.
    // Fillet ile aynı gerekçe: hangi PARÇAYA isabet ettiği önemsiz. v1: yalnızca çizgiler.
    SelectionResult c = findNearestBodyHit(r, worldX, worldY, tolerance, [](const SelectionResult& k) {
        return dynamic_cast<Line*>(k.bShape->parent) != nullptr;
    });
    if (c.bShape) {
        Shape* hit = c.bShape->parent;

        if (r->chamferFirstShape == nullptr) {
            // Vurgu ARTIK AÇIKÇA veriliyor. Eskiden bunu `Basic_*::hitTest`in
            // `isSelected` toggle YAN ETKİSİ sağlıyordu; hitTest saflaştırıldı
            // (2026-08-29), o yüzden vurguya ihtiyaç duyan her yer kendisi söylemeli.
            c.bShape->isSelected = true;
            r->chamferFirstShape = hit;
            r->chamferFirstX = worldX; r->chamferFirstY = worldY;
            LOGD("Chamfer: birinci cizgi secildi.");
            return true;
        }
        if (hit == r->chamferFirstShape) {           // aynı çizgiye tekrar: seçimi tazele
            r->chamferFirstX = worldX; r->chamferFirstY = worldY;
            return true;
        }
        r->box->clearAllSelections();
        r->pendingChamferA  = r->chamferFirstShape;
        r->pendingChamferAX = r->chamferFirstX; r->pendingChamferAY = r->chamferFirstY;
        r->pendingChamferB  = hit;
        r->pendingChamferBX = worldX;          r->pendingChamferBY = worldY;
        r->chamferFirstShape = nullptr;
        LOGD("Chamfer: ikinci cizgi secildi, mesafe isteniyor.");
        return true;
    }
    return false;
}

// Öteleme (Offset) modu — TEK adımlı: bir çizgi/yay/halka gövdesine dokun.
// Fillet/Chamfer'ın aksine bir "köşe" aranmıyor; dokunuş konumu sadece HANGİ
// TARAFA (Line'da dik yön, Arc/Ring'de içeri/dışarı) ötelenileceğini belirler,
// bu yüzden seçim tamamlanır tamamlanmaz doğrudan mesafe dialogu için hazırlanır.
bool ModeDispatcher::handleOffsetMode(GLESRenderer* r, float worldX, float worldY) {
    float tolerance = 5.0f * r->pickScale / r->zoomLevel;
    // EN YAKIN gövde (z-sırasıyla ilk değil) — bkz. findNearestBodyHit. 1 mm aralıklı
    // sac duvarlarında (DIN rayı) ilk isabet komşu duvar olabiliyordu.
    SelectionResult c = findNearestBodyHit(r, worldX, worldY, tolerance, [](const SelectionResult& k) {
        Shape* h = k.bShape->parent;   // v1: Nokta ötelenemez
        return dynamic_cast<Line*>(h) || dynamic_cast<Arc*>(h) || dynamic_cast<Ring*>(h);
    });
    if (c.bShape) {
        Shape* hit = c.bShape->parent;

        r->box->clearAllSelections();
        r->pendingOffsetShape = hit;
        r->pendingOffsetX = worldX; r->pendingOffsetY = worldY;
        LOGD("Offset: sekil secildi, mesafe isteniyor.");
        return true;
    }
    return false;
}

// Aynala (Mirror) modu — iki adımlı: ÖNCE yansıtılacak şekil (Nokta/Çizgi/Yay/
// Halka), SONRA eksen — ya mevcut bir ÇİZGİ, ya da X/Y ekseni (Açı modundaki
// eksen-tespit deseniyle aynı: worldX/Y sıfıra yakınsa o eksen). Değer dialogu
// YOK (Öteleme'nin aksine) — ikinci seçim tamamlanır tamamlanmaz uygulanır.
// Simetri: ÜÇ adım — grip → grip → eksen (bir Line ya da X/Y ekseni).
// Grip bulma döngüsü handleCoincidentMode ile AYNI (body hit'leri atla, gerçek bir
// grip bul); eksen adımı ise handleMirrorMode ile AYNI (önce Line, o yoksa X/Y).
//
// Aynala'dan farkı: burada KOPYA üretilmez, CANLI bir kısıtlama kurulur.
bool ModeDispatcher::handleSymmetricMode(GLESRenderer* r, float worldX, float worldY) {
    float tolerance = 5.0f * r->pickScale / r->zoomLevel;

    // ── Grip arama (body hit'leri atlayarak) ────────────────────────────────
    bool bodyOnlyHit = false;
    SelectionResult res = findNearestGripSkippingBodies(r, worldX, worldY, tolerance, bodyOnlyHit);
    bool haveGrip = (res.bShape != nullptr && res.bShape->parent != nullptr);

    // ── 1. ve 2. adım: iki grip ─────────────────────────────────────────────
    if (haveGrip && r->symSecondShape == nullptr) {
        Shape* owner = res.bShape->parent;
        ShapeType grip = res.bShape->shape_type;
        if (r->symFirstShape == nullptr) {
            res.bShape->isSelected = true;      // vurgu: hangi nokta seçildi
            r->symFirstShape = owner;
            r->symFirstGrip  = grip;
            announceOverlap(r->box, owner, grip, tolerance);
            LOGD("Simetri: birinci nokta secildi.");
            return true;
        }
        if (cycleOverlappingPick(r->box, res, tolerance, r->symFirstShape, r->symFirstGrip)) return true;
        if (r->symFirstShape == owner && r->symFirstGrip == grip) {
            // Aynı noktaya tekrar dokunuldu → iptal (Aynala'daki kuralla tutarlı)
            r->box->clearAllSelections();
            r->symFirstShape = nullptr; r->symFirstGrip = NONE;
            LOGD("Simetri: birinci secim iptal edildi.");
            return true;
        }
        res.bShape->isSelected = true;
        r->symSecondShape = owner;
        r->symSecondGrip  = grip;
        announceOverlap(r->box, owner, grip, tolerance);
        LOGD("Simetri: ikinci nokta secildi, simdi eksen.");
        return true;
    }
    // İkinci noktaya tekrar dokunuş (eksen adımından önce): aynı noktada başka uç varsa ikinci seçim değişir.
    if (haveGrip && r->symSecondShape != nullptr) {
        Shape* s2 = r->symSecondShape; ShapeType t2 = r->symSecondGrip;
        if (cycleOverlappingPick(r->box, res, tolerance, s2, t2)) {
            // vurgu: iki seçim de görünsün (cycleOverlappingPick yalnız yeni ikinciyi vurguladı)
            for (const auto& c : ShapeRepository::gripsAtSamePoint(r->box, r->symFirstShape, r->symFirstGrip, tolerance))
                if (c.bShape->parent == r->symFirstShape && c.part == r->symFirstGrip) c.bShape->isSelected = true;
            r->symSecondShape = s2; r->symSecondGrip = t2;
            return true;
        }
    }

    // İki nokta seçilmeden eksen adımına geçilmez.
    if (r->symFirstShape == nullptr || r->symSecondShape == nullptr) return haveGrip;

    // ── 3. adım: eksen ──────────────────────────────────────────────────────
    // Gövde dahil her şeye bakılır (eksen bir çizginin GÖVDESİDİR).
    // EN YAKIN gövde (z-sırasıyla ilk değil) — bkz. findNearestBodyHit.
    SelectionResult axisRes = findNearestBodyHit(r, worldX, worldY, 5.0f * r->pickScale / r->zoomLevel,
                                                 [](const SelectionResult&) { return true; });
    if (axisRes.bShape && axisRes.bShape->parent && dynamic_cast<Line*>(axisRes.bShape->parent)) {
        r->box->clearAllSelections();
        r->pendingSymA     = r->symFirstShape;  r->pendingSymGripA = r->symFirstGrip;
        r->pendingSymB     = r->symSecondShape; r->pendingSymGripB = r->symSecondGrip;
        r->pendingSymAxisLine = axisRes.bShape->parent;
        r->pendingSymAxisRef  = CMC_GRIP;
        r->symFirstShape = nullptr;  r->symFirstGrip = NONE;
        r->symSecondShape = nullptr; r->symSecondGrip = NONE;
        LOGD("Simetri: cizgi eksenine gore uygulaniyor.");
        return true;
    }

    // Şekil yok — X/Y eksenine dokunulduysa (Aynala'daki aynı öncelik: X önce).
    float axisTol = 5.0f * r->pickScale / r->zoomLevel;
    bool hitAxisX = fabsf(worldY) <= axisTol;
    bool hitAxisY = !hitAxisX && fabsf(worldX) <= axisTol;
    if (hitAxisX || hitAxisY) {
        r->box->clearAllSelections();
        r->pendingSymA     = r->symFirstShape;  r->pendingSymGripA = r->symFirstGrip;
        r->pendingSymB     = r->symSecondShape; r->pendingSymGripB = r->symSecondGrip;
        r->pendingSymAxisLine = nullptr;
        r->pendingSymAxisRef  = hitAxisX ? CMC_AXIS_X : CMC_AXIS_Y;
        r->symFirstShape = nullptr;  r->symFirstGrip = NONE;
        r->symSecondShape = nullptr; r->symSecondGrip = NONE;
        LOGD("Simetri: X/Y eksenine gore uygulaniyor.");
        return true;
    }
    return false;
}

bool ModeDispatcher::handleMirrorMode(GLESRenderer* r, float worldX, float worldY) {
    float tolerance = 5.0f * r->pickScale / r->zoomLevel;

    // Şekli GÖVDESİ en yakın olan (z-sırasıyla ilk değil) — bkz. findNearestBodyHit.
    SelectionResult res = findNearestBodyHit(r, worldX, worldY, tolerance,
                                             [](const SelectionResult&) { return true; });
    bool haveHit = (res.bShape != nullptr && res.bShape->parent != nullptr);

    if (r->mirrorFirstShape == nullptr) {
        if (!haveHit) return false;
        Shape* hit = res.bShape->parent;
        if (!dynamic_cast<Point*>(hit) && !dynamic_cast<Line*>(hit) &&
            !dynamic_cast<Arc*>(hit) && !dynamic_cast<Ring*>(hit)) return true; // uygun tip değil, miss değil
        // BURADA clearAllSelections() ÇAĞRILMAZ: seçim rengi kullanıcı ikinci
        // seçimi (eksen) yaparken hangi şeklin seçili olduğunu GÖSTERMELİ.
        // Fillet/Chamfer'daki ilk-seçim adımıyla aynı desen: temizlik yalnızca
        // son/iptal adımında. Vurgu ARTIK AÇIKÇA veriliyor — eskiden bunu
        // `Basic_*::hitTest`in isSelected toggle YAN ETKİSİ sağlıyordu (2026-08-29'da
        // hitTest saflaştırıldı).
        res.bShape->isSelected = true;
        r->mirrorFirstShape = hit;
        LOGD("Mirror: sekil secildi, simdi eksen.");
        return true;
    }

    // İkinci seçim: bir ÇİZGİ (eksen olarak).
    if (haveHit) {
        Shape* hit = res.bShape->parent;
        if (!dynamic_cast<Line*>(hit)) return true; // eksen adayı değil, miss sayma
        if (hit == r->mirrorFirstShape) {
            r->box->clearAllSelections();
            r->mirrorFirstShape = nullptr;
            return true;
        }
        r->box->clearAllSelections();
        r->pendingMirrorShape    = r->mirrorFirstShape;
        r->pendingMirrorAxisLine = hit;
        r->pendingMirrorAxisRef  = CMC_GRIP;
        r->mirrorFirstShape = nullptr;
        LOGD("Mirror: cizgi eksenine gore uygulaniyor.");
        return true;
    }

    // Gövde yok — X/Y eksenine dokunulduysa (Açı modundaki aynı öncelik: X önce).
    bool hitAxisX = fabsf(worldY) <= tolerance;
    bool hitAxisY = !hitAxisX && fabsf(worldX) <= tolerance;
    if (hitAxisX || hitAxisY) {
        r->box->clearAllSelections();
        r->pendingMirrorShape    = r->mirrorFirstShape;
        r->pendingMirrorAxisLine = nullptr;
        r->pendingMirrorAxisRef  = hitAxisX ? CMC_AXIS_X : CMC_AXIS_Y;
        r->mirrorFirstShape = nullptr;
        LOGD("Mirror: eksene gore uygulaniyor.");
        return true;
    }
    return false;
}

// Dizi (Array) modu — iki adımlı: ÖNCE yansıtılacak şekille AYNI 4 tip (Nokta/
// Çizgi/Yay/Halka), SONRA HERHANGİ bir ikinci dokunuş — o dokunuşun ilk dokunuşa
// göre vektörü, art arda kopyalar arasındaki ADIM'ı belirler (yön + mesafe tek
// seferde, Mirror'ın "eksen" seçimine benzer ama burada ikinci dokunuş bir şekle
// isabet etmek ZORUNDA değil, boş alana da dokunulabilir). Ardından TEK bir
// dialog: adet (toplam örnek sayısı).
bool ModeDispatcher::handleArrayMode(GLESRenderer* r, float worldX, float worldY) {
    float tolerance = 5.0f * r->pickScale / r->zoomLevel;

    if (r->arrayFirstShape == nullptr) {
        // EN YAKIN gövde (z-sırasıyla ilk değil) — bkz. findNearestBodyHit.
        SelectionResult c = findNearestBodyHit(r, worldX, worldY, tolerance, [](const SelectionResult& k) {
        Shape* h = k.bShape->parent;
        return dynamic_cast<Point*>(h) || dynamic_cast<Line*>(h) || dynamic_cast<Arc*>(h) || dynamic_cast<Ring*>(h);
        });
        if (c.bShape) {
            Shape* hit = c.bShape->parent;
            // clearAllSelections() BURADA çağrılmaz — Mirror'daki aynı gerekçe:
            // seçim rengi, kullanıcı ikinci dokunuşu yaparken hangi şeklin seçili
            // olduğunu göstermeli. Vurgu ARTIK AÇIKÇA veriliyor (hitTest saflaştırıldı).
            c.bShape->isSelected = true;
            r->arrayFirstShape = hit;
            r->arrayFirstX = worldX; r->arrayFirstY = worldY;
            LOGD("Array: sekil secildi, simdi adim vektoru icin ikinci dokunus.");
            return true;
        }
        return false;
    }

    // İkinci dokunuş: aynı şeklin gövdesine tekrar dokunulduysa iptal (Fillet/
    // Mirror'daki "aynı şeye tekrar dokun = iptal" kuralıyla tutarlı).
    SelectionResult self = r->arrayFirstShape->hitTest(worldX, worldY, tolerance);
    if (self.part != NONE) {
        r->box->clearAllSelections();
        r->arrayFirstShape = nullptr;
        return true;
    }
    r->box->clearAllSelections();
    r->pendingArrayShape = r->arrayFirstShape;
    r->pendingArrayDX = worldX - r->arrayFirstX;
    r->pendingArrayDY = worldY - r->arrayFirstY;
    r->arrayFirstShape = nullptr;
    LOGD("Array: adim vektoru belirlendi, adet isteniyor.");
    return true;
}

// Şeklin gövde parçası mı (grip değil)? Döndür/Ölçekle'nin "aynı şekle tekrar dokunuş = iptal" kuralı için.
static bool isBodyPart(ShapeType t) {
    return t == BODY_POINT || t == BODY_LINE || t == BODY_ARC || t == BODY_RING || t == BODY_ELLIPSE;
}

// Döndür modu — iki adımlı: ÖNCE şekil (Nokta/Çizgi/Yay/Halka), SONRA pivot
// noktası (ikinci dokunuş bir grip'e denk gelirse TAM o konum, yoksa serbest
// nokta). Ardından TEK dialog: açı (derece, CCW — mevcut Açı kısıtlamasıyla
// AYNI yön kuralı). Dizi ile aynı iskelet, farkı ikinci dokunuşun anlamı.
bool ModeDispatcher::handleRotateMode(GLESRenderer* r, float worldX, float worldY) {
    float tolerance = 5.0f * r->pickScale / r->zoomLevel;

    if (r->rotateFirstShape == nullptr) {
        // EN YAKIN gövde (z-sırasıyla ilk değil) — bkz. findNearestBodyHit.
        SelectionResult c = findNearestBodyHit(r, worldX, worldY, tolerance, [](const SelectionResult& k) {
        Shape* h = k.bShape->parent;
        return dynamic_cast<Point*>(h) || dynamic_cast<Line*>(h) || dynamic_cast<Arc*>(h) || dynamic_cast<Ring*>(h);
        });
        if (c.bShape) {
            Shape* hit = c.bShape->parent;
            // Vurgu ARTIK AÇIKÇA veriliyor. Eskiden bunu `Basic_*::hitTest`in
            // `isSelected` toggle YAN ETKİSİ sağlıyordu; hitTest saflaştırıldı
            // (2026-08-29), o yüzden vurguya ihtiyaç duyan her yer kendisi söylemeli.
            c.bShape->isSelected = true;
            r->rotateFirstShape = hit;
            LOGD("Rotate: sekil secildi, simdi pivot noktasi.");
            return true;
        }
        return false;
    }

    // İkinci dokunuş: aynı şeklin gövdesine tekrar dokunulduysa iptal.
    // YALNIZ GÖVDE iptal eder; şeklin KENDİ grip'i (daire merkezi, çizgi ucu) pivot olur — eskiden
    // her isabet iptal ediyordu, daireyi kendi merkezi etrafında döndürmek imkânsızdı (2026-11-25,
    // sanal parmak testi bulgusu; docs/history/h6).
    SelectionResult self = r->rotateFirstShape->hitTest(worldX, worldY, tolerance);
    if (isBodyPart(self.part)) {
        r->box->clearAllSelections();
        r->rotateFirstShape = nullptr;
        return true;
    }
    // Pivot: bir grip'e denk geliyorsa TAM konumu al (başka bir şeklin grip'i de olabilir).
    double pivotX = worldX, pivotY = worldY;
    {   // EN YAKIN grip (z-sırasıyla ilk isabet değil — o, bir gövde olup pivotu
        // dokunulan yerde bırakabiliyor ya da komşu bir grip'i seçebiliyordu).
        bool bodyOnly = false;
        SelectionResult g = findNearestGripSkippingBodies(r, worldX, worldY, tolerance, bodyOnly);
        if (g.bShape && g.bShape->parent)
            { double pgx = pivotX, pgy = pivotY;
              r->box->getGripPosition(g.bShape->parent, g.bShape->shape_type, pgx, pgy);
              pivotX = pgx; pivotY = pgy; }
        // Grip yoksa orijine yakın dokunuş orijine oturur: RotateTool tam (0,0) pivotu
        // orijine bağlar (dairesel dizi orijin etrafında kalır, 2026-11-07).
        else if (std::hypot(worldX, worldY) <= tolerance)
            pivotX = pivotY = 0.0f;
    }
    r->box->clearAllSelections();
    r->pendingRotateShape = r->rotateFirstShape;
    r->pendingRotatePivotX = pivotX; r->pendingRotatePivotY = pivotY;
    r->rotateFirstShape = nullptr;
    LOGD("Rotate: pivot belirlendi, aci isteniyor.");
    return true;
}

// Ölçekle modu — Döndür ile birebir aynı iskelet, farkı dialogun anlamı (açı
// yerine katsayı).
bool ModeDispatcher::handleScaleMode(GLESRenderer* r, float worldX, float worldY) {
    float tolerance = 5.0f * r->pickScale / r->zoomLevel;

    if (r->scaleFirstShape == nullptr) {
        // EN YAKIN gövde (z-sırasıyla ilk değil) — bkz. findNearestBodyHit.
        SelectionResult c = findNearestBodyHit(r, worldX, worldY, tolerance, [](const SelectionResult& k) {
        Shape* h = k.bShape->parent;
        return dynamic_cast<Point*>(h) || dynamic_cast<Line*>(h) || dynamic_cast<Arc*>(h) || dynamic_cast<Ring*>(h);
        });
        if (c.bShape) {
            Shape* hit = c.bShape->parent;
            // Vurgu ARTIK AÇIKÇA veriliyor. Eskiden bunu `Basic_*::hitTest`in
            // `isSelected` toggle YAN ETKİSİ sağlıyordu; hitTest saflaştırıldı
            // (2026-08-29), o yüzden vurguya ihtiyaç duyan her yer kendisi söylemeli.
            c.bShape->isSelected = true;
            r->scaleFirstShape = hit;
            LOGD("Scale: sekil secildi, simdi pivot noktasi.");
            return true;
        }
        return false;
    }

    // YALNIZ GÖVDE iptal eder; şeklin KENDİ grip'i (daire merkezi, çizgi ucu) pivot olur — eskiden
    // her isabet iptal ediyordu, daireyi kendi merkezi etrafında ölçeklemek imkânsızdı (2026-11-25,
    // sanal parmak testi bulgusu; docs/history/h6).
    SelectionResult self = r->scaleFirstShape->hitTest(worldX, worldY, tolerance);
    if (isBodyPart(self.part)) {
        r->box->clearAllSelections();
        r->scaleFirstShape = nullptr;
        return true;
    }
    double pivotX = worldX, pivotY = worldY;
    {   // EN YAKIN grip (z-sırasıyla ilk isabet değil — o, bir gövde olup pivotu
        // dokunulan yerde bırakabiliyor ya da komşu bir grip'i seçebiliyordu).
        bool bodyOnly = false;
        SelectionResult g = findNearestGripSkippingBodies(r, worldX, worldY, tolerance, bodyOnly);
        if (g.bShape && g.bShape->parent)
            { double pgx = pivotX, pgy = pivotY;
              r->box->getGripPosition(g.bShape->parent, g.bShape->shape_type, pgx, pgy);
              pivotX = pgx; pivotY = pgy; }
    }
    r->box->clearAllSelections();
    r->pendingScaleShape = r->scaleFirstShape;
    r->pendingScalePivotX = pivotX; r->pendingScalePivotY = pivotY;
    r->scaleFirstShape = nullptr;
    LOGD("Scale: pivot belirlendi, katsayi isteniyor.");
    return true;
}

// Nokta Şekil Üzerinde modu = BİRLEŞİK ÇAKIŞIKLIK aracı (2026-11-13, kullanıcı kararı:
// *"Çakışık ile Nokta şekil üzerinde aynı işi yapıyor ... sadece Nokta şekil üzerinde
// ikonu kalsın, işlevi çakışıklık olsun"*). Menüdeki ayrı Çakışık düğmesi kaldırıldı;
// bu mod ikisini de yapar. Önce bir NOKTA (ya da eksen/orijin) seçilir, ikinci
// dokunuşun NEYE değdiği kısıtın türünü belirler:
//   • başka bir NOKTA (uç/merkez/bağımsız nokta) → nokta-nokta çakışıklık (CoincidentGroup)
//   • eksen / orijin                               → o eksene/orijine çakışık (pin)
//   • bir şeklin GÖVDESİ                           → GC_POINT_ON_SHAPE (gövde boyunca serbest)
// Nokta/eksen/orijin yolları handleCoincidentMode'a AYNEN devredilir — onun birikmiş
// özel durumları (orijin üstündeki grip'e ikinci dokunuş, üst üste duran grip'ler,
// eksen-önce seçim) korunur. Burada eklenen tek dal gövde hedefidir. Öncelik: grip >
// gövde (bir çizginin UCUNA dokunmak her zaman onun gövdesine de değer; uçta niyet
// neredeyse her zaman uca çakıştırmaktır).
bool ModeDispatcher::handlePointOnShapeMode(GLESRenderer* r, float worldX, float worldY) {
    float tolerance = 5.0f * r->pickScale / r->zoomLevel;

    if (r->coincidentFirstShape != nullptr) {
        bool bodyOnlyHit = false;
        SelectionResult gripHit = findNearestGripSkippingBodies(r, worldX, worldY, tolerance, bodyOnlyHit);
        const bool haveGrip = (gripHit.bShape && gripHit.bShape->parent);
        if (!haveGrip) {
            // EN YAKIN gövde (z-sırasıyla ilk değil) — bkz. findNearestBodyHit.
            // Seçili noktanın KENDİ gövdesi hedef olamaz (o dokunuş aşağıda
            // handleCoincidentMode'a düşer: ıska sayılmaz, seçim korunur).
            Shape* first = r->coincidentFirstShape;
            SelectionResult bodyHit = findNearestBodyHit(r, worldX, worldY, tolerance, [first](const SelectionResult& c) {
                ShapeType t = c.bShape->shape_type;
                return (t == BODY_LINE || t == BODY_ARC || t == BODY_RING) && c.bShape->parent != first;
            });
            if (bodyHit.bShape && bodyHit.bShape->parent) {
                r->box->clearAllSelections();
                r->pendingPointOnOwner  = r->coincidentFirstShape;
                r->pendingPointOnGrip   = r->coincidentFirstType;
                r->pendingPointOnTarget = bodyHit.bShape->parent;
                r->coincidentFirstShape = nullptr;
                r->coincidentFirstType  = NONE;
                LOGD("PointOnShape: hedef govde secildi. GL thread'ine erteleniyor...");
                return true;
            }
        }
    }
    return handleCoincidentMode(r, ACTION_DOWN, worldX, worldY);
}

// Kısıtlama Silme modu — ekrandaki bir kısıtlama İKONUNA dokunmak o kısıtlamayı
// kaldırır. İkon konumları r->constraintIconAnchor() ile hesaplanır; çizim de AYNI
// fonksiyonu kullandığı için görünen ikon ile dokunulabilir alan asla ayrışmaz.
// Şekillere değil ikonlara bakılır: bir şeklin ÜSTÜNDEKİ ikona dokunmak şekli
// değil kısıtlamayı hedefler.
bool ModeDispatcher::findConstraintAt(GLESRenderer* r, float worldX, float worldY, AimTarget& out) {
    // Trim/seçim toleransından (5 px) daha cömert: ikonlar küçük ve parmak kalın.
    float tol = 8.0f * r->pickScale / r->zoomLevel;
    float bestD2 = tol * tol;
    int bestGeom = -1, bestCoin = -1;
    // ÜST ÜSTE İKONLAR (2026-11-29, metamorfik tohum 21): Yuvarlat'ın teğet noktasında Teğet ikonu ile Çakışık karesi AYNI
    // yerde; float "<" seçimi yuvarlamaya bırakıyordu (aynalı çizimde öbürü silindi). Aday ancak en iyiden sameTol'dan fazla
    // yakınsa yer değiştirir → eşitlikte tarama sırasının ilki kalır (en son eklenen geometrik kısıt, sonra grup).
    const float sameTol = 0.02f * tol;
    // Simge ile sayı (2026-12-23, yine tohum 21): sayının bütün kutusu hedef ve içinde uzaklık 0; üstüne bindiği simgenin tam
    // ortasına dokununca bile sayı seçiliyordu (küçük yuvarlatmada Teğet yerine yarıçap silinirdi). ÇİZİLMİŞ simgenin içine
    // dokunulduysa simge kazanır; sayının geri kalanı yine sayıyı seçer.
    enum Kind { NOTHING, SYMBOL, NUMBER, DIM_LINE };
    Kind bestKind = NOTHING;
    bool bestInside = false;
    auto better = [&](float d2, Kind kind, float half = 0.f) {
        if (d2 >= tol * tol) return false;
        const bool inside = kind == SYMBOL && d2 <= half * half;
        bool win;
        if (bestKind == NOTHING) win = true;
        else if (kind == NUMBER && bestInside) win = false;
        else if (inside && bestKind == NUMBER) win = true;
        else win = std::sqrt(d2) < std::sqrt(bestD2) - sameTol;
        if (win) { bestKind = kind; bestInside = inside; }
        return win;
    };

    // Geometrik + boyutsal kısıtlamalar. Sondan başa: üst üste binen ikonlarda
    // EN SON eklenen kazanır (kullanıcının en taze işi en erişilebilir olsun).
    for (int i = (int)r->box->geometricConstraints.size() - 1; i >= 0; --i) {
        const auto& gc = r->box->geometricConstraints[i];
        // Kısıtlama Listesi'nden GİZLENMİŞ kısıtlama hedeflenemez: ekranda ikonu yok,
        // ona dokunmak "görünmeyen bir şeyi sildim" sürprizi olurdu. Gizli bir
        // kısıtlamayı silmek için panelin kendi çöp kutusu var.
        if (constraint_view::isHidden(gc)) continue;
        for (int side = 0; side < 2; ++side) {
            float ax, ay;
            if (!r->constraintIconAnchor(gc, side, ax, ay)) continue;
            float dx = ax - worldX, dy = ay - worldY;
            float d2 = dx * dx + dy * dy;
            const float h = 4.0f / r->zoomLevel;
            if (better(d2, gc.type >= GC_LENGTH && gc.type <= GC_ANGLE ? DIM_LINE : SYMBOL, h)) {
                bestD2 = d2; bestGeom = i; bestCoin = -1;
                out.minX = ax - h; out.maxX = ax + h; out.minY = ay - h; out.maxY = ay + h;
            }
        }
        // Ölçünün SAYISI da hedef (2026-12-22): çapa ölçü çizgisinin ortası; sayı ondan paydan (8 px) uzağa yazılınca
        // sayıya tam dokunmak ıskalıyordu. Düzenleme ve sürükleme de bu kutuya bakar (hitTestDimensionAt).
        DimensionLabelLayout::Box lb;
        if (!ConstraintHitTester::isChamferOwnAngle(gc) && DimensionLabelLayout::labelBox(r->box, gc, r->zoomLevel, lb)) {
            const float dx = std::clamp(worldX, lb.minX, lb.maxX) - worldX, dy = std::clamp(worldY, lb.minY, lb.maxY) - worldY;
            const float d2 = dx * dx + dy * dy;
            if (better(d2, NUMBER)) {
                bestD2 = d2; bestGeom = i; bestCoin = -1;
                out.minX = lb.minX; out.maxX = lb.maxX; out.minY = lb.minY; out.maxY = lb.maxY;
            }
        }
    }
    // Çakışıklık grupları (kırmızı kare). Grup konumu = ilk üyenin grip'i;
    // tüm üyeler zaten AYNI konumda olduğu için hangisi olduğu fark etmez.
    for (int i = (int)r->box->coincidentGroups.size() - 1; i >= 0; --i) {
        const auto& g = r->box->coincidentGroups[i];
        if (constraint_view::isHidden(g) || g.members.empty()) continue;   // gizli grup hedeflenemez
        double mxd, myd;
        if (!r->box->getGripPosition(g.members[0].first, g.members[0].second, mxd, myd)) continue;
        const float mx = static_cast<float>(mxd), my = static_cast<float>(myd);
        float dx = mx - worldX, dy = my - worldY;
        float d2 = dx * dx + dy * dy;
        const float h = 2.6f / r->zoomLevel;
        if (better(d2, SYMBOL, h)) {
            bestD2 = d2; bestCoin = i; bestGeom = -1;
            out.minX = mx - h; out.maxX = mx + h; out.minY = my - h; out.maxY = my + h;
        }
    }

    if (bestGeom < 0 && bestCoin < 0) return false; // hiçbir ikona isabet yok

    // Asıl silme GL thread'ine ertelenir (reloadGPU + pushState orada güvenli)
    out.kind = AimTarget::CONSTRAINT;
    out.geom = bestGeom; out.coincident = bestCoin;
    return true;
}

bool ModeDispatcher::handleDeleteConstraintMode(GLESRenderer* r, float worldX, float worldY) {
    AimTarget hit;
    if (!findConstraintAt(r, worldX, worldY, hit)) return false;
    r->pendingDeleteGeomIndex = hit.geom;
    r->pendingDeleteCoincidentIndex = hit.coincident;
    return true;
}

