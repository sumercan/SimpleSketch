// Kısıtlama denklemleri (residual'lar). ConstraintSolver sınıfının bir parçası —
// bildirimi ConstraintSolver.h'de. Yeni bir kısıtlama tipi eklerken düzenlenecek
// dosya burasıdır; DOF/kanal düzeni ConstraintSystem tarafında (ConstraintSolver.cpp),
// LM iterasyonu ise solveConstraints() içinde kalır.
#include "DragSolver.h"
#include "ConstraintSolver.h"
#include "../types/CoincidentConstraint.h"
#include "../types/AngleConstraint.h"
#include "../types/GeometricConstraints.h"
#include "../../ShapeBox.h"
#include <cmath>
#include <algorithm>
#include <map>
#include <set>
#include <functional>

// shapeB'si olmayan bir mesafe ölçüsünün "ikinci tarafı": orijin (0,0) ya da eksene
// dik İZDÜŞÜM. İzdüşüm sayesinde H/V/DIRECT formülleri değişmeden çalışır — X ekseni
// için (ax,0), Y ekseni için (0,ay). Aynı kural çizimde de geçerli
// (ConstraintHitTester::constraintDimensionSegment) — ikisi ayrışmasın.
static void axisReference(const GeometricConstraint& gc, double ax, double ay,
                          double& outX, double& outY) {
    if (gc.axisRef == CMC_AXIS_X)      { outX = ax;  outY = 0.0; }
    else if (gc.axisRef == CMC_AXIS_Y) { outX = 0.0; outY = ay;  }
    else                               { outX = 0.0; outY = 0.0; } // orijin
}

// GC_ANGLE'ın "menteşe" (pivot) tespiti önce TOPOLOJİK (coincidentGroups — hiçbir live
// konuma bakmaz, dolayısıyla bir uç ne kadar UZAĞA sürüklenirse sürüklensin YANLIŞ
// YÖNE FLIP OLAMAZ) sinyale bakar; yalnızca `line`/`other` arasında FORMEL bir
// Coincident kısıtlaması YOKSA (GC_ANGLE bunu ZORUNLU KILMAZ — iki çizgi sadece
// KOORDİNAT olarak aynı noktada buluşsa bile geçerlidir, bkz. test_angle_line_line)
// eski mesafe-tabanlı sezgiye (liveChannel) düşer. Salt mesafeye güvenmek, paylaşılan
// ucu (formel çakışıklığı OLAN bir çift için) BÜYÜK bir sıçramayla sürüklerken (örn.
// tek bir dokunuşta 150 birim öteye taşımak) `line`'ın KENDİ İKİ UCU ARASINDA "hangisi
// rotLine'a daha yakın" sırasını YANLIŞLIKLA değiştirebiliyordu — 2026-08-25'te
// düzgün-çokgen açı düzeltmesi sırasında bulundu (bkz. test_angle_drag_shared_joint_
// not_stuck: sürüklenen uç eski konumuna 'geri düşüyordu').
static bool groupLinksEnd(ShapeBox* box, Shape* line, ShapeType end, Shape* other) {
    int g = box->findGroupFor(line, end);
    if (g < 0) return false;
    for (const auto& m : box->coincidentGroups[g].members)
        if (m.first == other && (m.second == START_POINT || m.second == END_POINT)) return true;
    return false;
}

// `line`'ın `end` ucu `other`'a PointOnShape ile mi bağlı? Bu da TOPOLOJİK bir sinyal
// (hiçbir live konuma bakmaz) ve çakışıklıkla AYNI role sahip: menteşe orasıdır.
//
// 2026-08-29'da eklendi. Eksikliği kullanıcının bildirdiği hatanın kök nedeniydi:
// "60° açı verdim, eklemi kaydırdım; bir yere kadar gidiyor ama sonra KISIT HATASI —
// üstelik kesişme noktası çizginin ucuna GELMEDEN." PointOnShape ekleminde çakışıklık
// grubu YOK, bu yüzden pivot seçimi mesafe sezgisine düşüyordu; o sezgi ise rayın KENDİ
// UÇLARINA olan mesafeyi kıyasladığı için eklem rayın ORTASINI geçince sırayı
// değiştiriyor, hedef yön 180° dönüyor ve çizgi ya aynalanıyor ya da istek
// reddediliyordu. ÖLÇÜLDÜ: tek bir sürüklemede pivot bayrakları dört kombinasyonun
// hepsine girip çıkıyordu.
static bool pointOnShapeLinksEnd(ShapeBox* box, Shape* line, ShapeType end, Shape* other) {
    for (const auto& gc : box->geometricConstraints)
        if (gc.type == GC_POINT_ON_SHAPE && gc.shape == line && gc.gripA == end && gc.shapeB == other)
            return true;
    return false;
}

// `line`'ın PİVOTU (rotLine/refLine karşılığı olan `other` ile paylaştığı uç) x1'de mi?
// Önce topolojik sinyal, o yoksa/belirsizse `distanceFallback()` (mesafe sezgisi).
static bool linePivotIsStart(ShapeBox* box, Shape* line, Shape* other,
                             const std::function<bool()>& distanceFallback) {
    bool startLinked = groupLinksEnd(box, line, START_POINT, other) ||
                       pointOnShapeLinksEnd(box, line, START_POINT, other);
    bool endLinked   = groupLinksEnd(box, line, END_POINT, other) ||
                       pointOnShapeLinksEnd(box, line, END_POINT, other);
    if (startLinked != endLinked) return startLinked;
    return distanceFallback();
}

// İki çizgi bir T-EKLEMİ ile mi buluşuyor (biri ötekinin GÖVDESİ üzerinde, PointOnShape)?
// Böyle bir eklemde REFERANS çizginin iki ışını da (eklemden sağa ve sola) eşit derecede
// geçerlidir — "iç açı" konvansiyonunun dayandığı paylaşılan KÖŞE yoktur. Bu yüzden
// aşağıda yön seçimi mesafeye DEĞİL, mevcut geometriye yakınlığa göre yapılır.
static bool isTJoint(ShapeBox* box, Shape* rotLine, Shape* refLine) {
    return pointOnShapeLinksEnd(box, rotLine, START_POINT, refLine) ||
           pointOnShapeLinksEnd(box, rotLine, END_POINT,   refLine);
}

void ConstraintSolver::evalResiduals(ShapeBox* box, const ConstraintSystem& sys,
                                     const std::vector<double>& x, std::vector<double>& F,
                                     std::vector<std::vector<Shape*>>* outRowDeps,
                                     std::vector<char>* outSoftRows) {
    // SATIR DÜZENİ x'E BAĞLI OLMAMALI (2026-10-08, ASan ile ölçüldü): çözücü satır
    // sayısını (m) bir kez alır; Jacobian ve deneme adımları AYNI düzeni varsayar.
    // Bir satırı yalnızca bu x'te "çizgi çöktü" diye atlamak düzeni kaydırıyordu →
    // J[m][n] dışına yazma, ayrıca bir satırı düşüren adım normu sahte biçimde
    // küçültüp KABUL ediliyordu. Geometriye bağlı durumlarda satır atlanmaz; sıfır ya
    // da sürekli bir yedek değer yazılır. Atlama yalnızca KISITLAMANIN KENDİSİNE
    // (tip/şekil türü) bağlı olabilir.
    F.clear();
    if (outRowDeps) outRowDeps->clear();
    if (outSoftRows) outSoftRows->clear();
    // Her satırı F'e ekleyip (varsa) AYNI ANDA hangi şekil(ler)e bağlı olduğunu kaydeden
    // yardımcı — GERÇEK residual formüllerine (aşağıdaki kod) hiç dokunmuyor, sadece
    // push_back'in yerini alıyor. Renk-tabanlı seyrek Jacobian inşası (solveConstraints)
    // için (bkz. ConstraintSolver.h'deki outRowDeps yorumu).
    auto pushRowEx = [&](double value, std::initializer_list<Shape*> deps, bool soft) {
        F.push_back(value);
        if (outRowDeps) {
            std::vector<Shape*> d; // nullptr'lar (örn. shapeB olmayan mesafe ölçüleri) elenir
            for (Shape* s : deps) if (s) d.push_back(s);
            outRowDeps->push_back(std::move(d));
        }
        if (outSoftRows) outSoftRows->push_back(soft ? 1 : 0);
    };
    auto pushRow = [&](double value, std::initializer_list<Shape*> deps) {
        pushRowEx(value, deps, /*soft=*/false);
    };

    // ÇİZGİ GÖVDE SÜRÜKLEMESİ, 2. FAZ: tutulan nokta parmağa (bkz. ConstraintSystem::bodyGrabLine). Satır sayısı yalnız
    // sisteme bağlı (SATIR DÜZENİ): bayrak doluysa her değerlendirmede iki satır.
    if (sys.bodyGrabLine) {
        Shape* gl = sys.bodyGrabLine;
        const double x1 = readChannel(gl, 0, sys, x), y1 = readChannel(gl, 1, sys, x);
        const double x2 = readChannel(gl, 2, sys, x), y2 = readChannel(gl, 3, sys, x);
        const double dx = x2 - x1, dy = y2 - y1, L = std::sqrt(dx * dx + dy * dy);
        const double ux = L > 1e-12 ? dx / L : 0.0, uy = L > 1e-12 ? dy / L : 0.0;
        const double gx = x1 + sys.bodyGrabAlong * ux - sys.bodyGrabH * uy, gy = y1 + sys.bodyGrabAlong * uy + sys.bodyGrabH * ux;
        const double w = std::sqrt(DragSolver::kWFinger);
        pushRowEx(w * (gx - sys.bodyGrabFx), {gl}, /*soft=*/true);
        pushRowEx(w * (gy - sys.bodyGrabFy), {gl}, /*soft=*/true);
    }

    for (const auto& g : box->coincidentGroups) {
        if (g.members.empty()) continue;
        if (!sys.subgraphSet.count(g.members[0].first)) continue;
        if (g.pin != CMC_GRIP) {
            for (const auto& m : g.members) {
                double gx, gy;
                readGripXY(box, m.first, m.second, sys, x, gx, gy);
                if (g.pin == CMC_ORIGIN || g.pin == CMC_AXIS_Y) pushRow(gx, {m.first});
                if (g.pin == CMC_ORIGIN || g.pin == CMC_AXIS_X) pushRow(gy, {m.first});
            }
        }
        for (size_t i = 0; i + 1 < g.members.size(); ++i) {
            double ax, ay, bx, by;
            readGripXY(box, g.members[i].first, g.members[i].second, sys, x, ax, ay);
            readGripXY(box, g.members[i + 1].first, g.members[i + 1].second, sys, x, bx, by);
            pushRow(ax - bx, {g.members[i].first, g.members[i + 1].first});
            pushRow(ay - by, {g.members[i].first, g.members[i + 1].first});
        }
    }

    // TEĞET EKLEM: yayın ucu, teğet olduğu çizginin TEĞET NOKTASI olmalı — yani
    // uçtan merkeze giden yarıçap çizgiye DİK. Gerekçe ve ölçüm:
    // ConstraintSystem::arcTangentJoints.
    for (const auto& j : sys.arcTangentJoints) {
        double cx = readChannel(j.arc, 0, sys, x), cy = readChannel(j.arc, 1, sys, x);
        double px, py;
        readGripXY(box, j.arc, j.arcGrip, sys, x, px, py);
        double lx1 = readChannel(j.line,0,sys,x), ly1 = readChannel(j.line,1,sys,x);
        double lx2 = readChannel(j.line,2,sys,x), ly2 = readChannel(j.line,3,sys,x);
        double ldx = lx2-lx1, ldy = ly2-ly1, ll = std::sqrt(ldx*ldx+ldy*ldy);
        // Çökmüş çizgide doğrultu yok: satır ATLANMAZ, sıfır yazılır (bkz. evalResiduals
        // başındaki SATIR DÜZENİ notu).
        if (ll < 1e-6) { pushRow(0.0, {j.arc, j.line}); continue; }
        // Dünya biriminde: yarıçap vektörünün çizgi DOĞRULTUSUNDAKİ bileşeni.
        pushRow(((px-cx)*(ldx/ll) + (py-cy)*(ldy/ll)), {j.arc, j.line});
    }

    // Yay-yay eklemi: ortak ucun merkezler doğrusuna dik uzaklığı (dünya biriminde).
    for (const auto& j : sys.arcArcTangentJoints) {
        double ax = readChannel(j.arc, 0, sys, x), ay = readChannel(j.arc, 1, sys, x);
        double bx = readChannel(j.other, 0, sys, x), by = readChannel(j.other, 1, sys, x);
        double px, py;
        readGripXY(box, j.arc, j.grip, sys, x, px, py);
        double ux = bx - ax, uy = by - ay, ul = std::sqrt(ux * ux + uy * uy);
        if (ul < 1e-6) { pushRow(0.0, {j.arc, j.other}); continue; }   // SATIR DÜZENİ notu
        pushRow((px - ax) * (-uy / ul) + (py - ay) * (ux / ul), {j.arc, j.other});
    }

    // Aynı eklemin PointOnShape biçimi — bkz. ConstraintSystem::lineEndTangentJoints.
    for (const auto& j : sys.lineEndTangentJoints) {
        double cx = readChannel(j.circle, 0, sys, x), cy = readChannel(j.circle, 1, sys, x);
        double px, py;
        readGripXY(box, j.line, j.lineEnd, sys, x, px, py);
        double lx1 = readChannel(j.line,0,sys,x), ly1 = readChannel(j.line,1,sys,x);
        double lx2 = readChannel(j.line,2,sys,x), ly2 = readChannel(j.line,3,sys,x);
        double ldx = lx2-lx1, ldy = ly2-ly1, ll = std::sqrt(ldx*ldx+ldy*ldy);
        if (ll < 1e-6) { pushRow(0.0, {j.circle, j.line}); continue; }   // SATIR DÜZENİ notu
        pushRow(((px-cx)*(ldx/ll) + (py-cy)*(ldy/ll)), {j.circle, j.line});
    }

    for (Shape* sh : sys.subgraphShapes) {
        if (!dynamic_cast<Line*>(sh)) continue;
        if (sys.sizePinnedLines.count(sh)) { pushRow(0.0, {sh}); continue; } // boyu ölçüyle belirli
        double lx1 = readChannel(sh,0,sys,x), ly1 = readChannel(sh,1,sys,x);
        double lx2 = readChannel(sh,2,sys,x), ly2 = readChannel(sh,3,sys,x);
        double len = std::sqrt((lx2-lx1)*(lx2-lx1) + (ly2-ly1)*(ly2-ly1));
        double o1x = liveChannel(sh,0), o1y = liveChannel(sh,1);
        double o2x = liveChannel(sh,2), o2y = liveChannel(sh,3);
        double len0 = std::sqrt((o2x-o1x)*(o2x-o1x) + (o2y-o1y)*(o2y-o1y));
        // ÇÖKME BARİYERİ: çizgi, İŞLEMİN başındaki boyunun kCollapseFloorRatio'sundan
        // kısa olamaz (çözülemeyen bir isteği "sıfıra çökerek" sağlamasın).
        //
        // MUTLAK TABAN KALDIRILDI (2026-11-04, DIN rayı kesiti emülatörde çizilirken):
        // eskiden max(2.0, %5·len0) idi. 2.0 DÜNYA BİRİMİ (mm) olduğu için 2 mm'den kısa
        // HER kenar yasaktı: 1 mm'lik flanş ucunun boyunu dolaylı belirleyen ölçü
        // (komşu kenarın ucundan) bariyerle yarışıyor, köşe 0.4976 açılıp artık 1.0
        // kabul eşiğinin altında kaldığı için SESSİZCE kabul ediliyordu. DERS 17'nin
        // (mutlak eşik) beşinci örneği.
        // Referans İŞLEM başındaki boy, GEÇİŞ başındaki değil: ölçü ekleme 12'ye kadar ek
        // geçiş yapıyor ve her geçişte canlı boydan hesaplanan %5 taban, çözülemeyen bir
        // istekte çizgiyi geçiş başına %95 kısaltıp sıfıra götürüyordu (mutlak taban
        // bunu 2.0'da durduruyordu — test_explicit_length_beats_collapse_barrier).
        double refLen = len0;
        if (box->collapseRefLen) {
            auto it = box->collapseRefLen->find(sh);
            if (it == box->collapseRefLen->end()) box->collapseRefLen->emplace(sh, len0);
            else refLen = it->second;
        }
        double floorLen = kCollapseFloorRatio * refLen;
        pushRow(len >= floorLen
                    ? 0.0
                    : kCollapseWeight * (floorLen / std::max(len, 1e-6) - 1.0),
                {sh});
        // YUMUŞAK tercih: segment gereksiz yere KISALMASIN (uzaması serbest).
        // Teğet/Paralel/Yatay/Açı gibi kısıtlamalar yalnızca SONSUZ doğruyu belirler,
        // yani uçları doğrultu boyunca kaydırmak serbest bir gauge'dır ve çapa terimi
        // (sertliğe oranlı olduğu için) orada sıfıra iner — geri çağırıcı hiçbir şey
        // kalmaz. len0 CANLI geometriden okunur, yani bir sürüklemede kullanıcının
        // ZATEN uyguladığı boy değişikliği referans alınır; tercih onunla çatışmaz.
        // Bkz. kLineShrinkKeepWeight.
        //
        // UÇLARDAN BİRİ DONUKSA (sürüklenen grip — parmağın altında) EKLENMEZ: o çizginin
        // boyunu o an doğrudan KULLANICI belirliyor ve len0 da parmağın bu karede
        // ZATEN gerdiği boydur. Tercih o gerilmiş boyu savunur ve bunu ancak öteki
        // (serbest) ucu doğrultu boyunca İTEREK yapabilir; o uç bir şekle bağlıysa
        // (PointOnShape) o şekli de peşinden götürür. Ölçüldü (2026-11-04, yatay taban +
        // tabana bağlı iki çizgi, 60° Açı + Paralel, a1'in serbest ucu 12 karede +60):
        // DOKUNULMAYAN taban 1.9 birim iniyordu. Satırın kendisi DÜZEN bozmamak için
        // (bkz. evalResiduals SATIR DÜZENİ) sıfır değerle yine yazılır.
        //
        // İKİ KATMANLI SÜRÜKLEME KARESİNDE (sys.idleAnchored) HİÇ EKLENMEZ (2026-11-17, kullanıcı telefonda: ölçüsüz
        // dikdörtgenin sağ kenarı gövdeden sağa çekilince uzuyor, SOLA çekilince kısalmıyor, bütün gövde kayıyordu).
        // DragSolver her kanala açık "yerinde kal" çapası (kWIdle = 1e-3) koyuyor, gauge boşluğu yok; bu satırın
        // ağırlığı (0.1² = 1e-2) ondan büyük olduğundan kısalma yerine bütün zincir öteleniyordu (ölçüldü: parmak
        // −8 → genişlik yalnız 0.73 azaldı, sol kenar 7.27 kaydı). Aynı tek yönlülük ölçüsüz zincirde ileri-geri
        // jestte CIRCIR kaymasıydı (üçgen: 3 turda 19 birim) — o da gidiyor (geri dönüş farkı 1e-11).
        const bool oneEndFrozen =
            (sys.indexOf.count({sh, 0}) + sys.indexOf.count({sh, 1}) == 0) !=
            (sys.indexOf.count({sh, 2}) + sys.indexOf.count({sh, 3}) == 0);
        // Aynı tuzağın KISIT karşılığı (2026-11-25, sanal parmak testi; docs/history/h6): bir ucun KONUMUNU sert bir
        // kısıt (Simetri, Çakışık, Sabit Nokta…) belirliyor, öteki uç hiçbir şeye bağlı değilse, kısalma tercihi boyu
        // ancak serbest ucu oynatarak savunabilir — ve doğrultuya DİK hareketin hiçbir maliyeti olmadığından ucu YANA
        // savurur. Ölçüldü: Simetri q.son'u 5 birim çekince 42.43 → 41.88 boyu korumak için q.baş 12 birim dik kayıyordu.
        const bool oneEndHardPositioned =
            sys.hardPositionedGrips.count({sh, START_POINT}) != sys.hardPositionedGrips.count({sh, END_POINT});
        if (!sys.lengthCoupledLines.count(sh)) {
            pushRowEx(len < len0 && !oneEndFrozen && !oneEndHardPositioned && !sys.idleAnchored ? kLineShrinkKeepWeight * (len - len0) : 0.0,
                      {sh}, /*soft=*/true);
            // Serbestliğin ikinci yüzü: uçların doğrultu boyunca KAYMASI/UZAMASI.
            // Uç başına ve DECOUPLED — sert bir kısıtlama bir ucu çektiğinde ötekini
            // sürüklemez. Bkz. kLineGaugeSlideWeight.
            //
            // KONUMU SERT KISITLANMIŞ UCA EKLENMEZ (sys.hardPositionedGrips): bu bir
            // TERCİHTİR ve referansı (o1/o2 ve doğrultu u) isteğin ÖNCESİNDEKİ geometri.
            // Sert bir kısıtlamanın MEŞRU olarak çektiği bir ucu geri iterse,
            // en-küçük-kareler bu çekişmeyi ÖTEKİ (hiç kısıtlanmamış) ucu oynatarak
            // çözer. Kullanıcı bildirimi (2026-08-29): "çizginin bitiş noktasını yatay
            // çizginin üzerine 'nokta şekil üzerinde' ile bağladığım anda çizginin
            // DOĞRULTUSU değişti." ÖLÇÜLDÜ: hiç kısıtlanmamış UZAK uç 7.7 birim
            // kayıyor, doğrultu (kaçınılmaz olan) 3.05° yerine 7.76° değişiyordu.
            if (len0 > 1e-6) {
                double ux = (o2x - o1x) / len0, uy = (o2y - o1y) / len0;
                if (!sys.hardPositionedGrips.count({sh, START_POINT}))
                    pushRowEx(kLineGaugeSlideWeight * ((lx1 - o1x) * ux + (ly1 - o1y) * uy), {sh}, /*soft=*/true);
                if (!sys.hardPositionedGrips.count({sh, END_POINT}))
                    pushRowEx(kLineGaugeSlideWeight * ((lx2 - o2x) * ux + (ly2 - o2y) * uy), {sh}, /*soft=*/true);
            }
        }
    }

    // ── ÇEMBER ÇİFTİ gauge'ı (bkz. kCirclePairShrinkKeepWeight) ────────────────
    // Çiftler KURULUMDA bir kez hesaplandı (sys.tangentCirclePairs) — burada yeniden
    // hesaplamak Jacobian'ın her sütununda tekrarlanır ve test paketini 10 dakikanın
    // ötesine taşıyordu (ölçüldü).
    for (const auto& pr : sys.tangentCirclePairs) {
        Shape* A = pr.first; Shape* B = pr.second;
        double ax = readChannel(A,0,sys,x), ay = readChannel(A,1,sys,x);
        double bx = readChannel(B,0,sys,x), by = readChannel(B,1,sys,x);
        double d  = std::sqrt((ax-bx)*(ax-bx) + (ay-by)*(ay-by));
        double a0x = liveChannel(A,0), a0y = liveChannel(A,1);
        double b0x = liveChannel(B,0), b0y = liveChannel(B,1);
        double d0 = std::sqrt((a0x-b0x)*(a0x-b0x) + (a0y-b0y)*(a0y-b0y));
        if (d0 < 1e-6) continue;
        pushRowEx(d < d0 ? kCirclePairShrinkKeepWeight * (d - d0) : 0.0, {A, B}, /*soft=*/true);
    }

    // ── ÖLÇÜDE ORTA NOKTA (bkz. ShapeBox::dimensionMidpointPin) ──────────────
    // Satır sayısı yalnız işaretçiye ve alt-grafa bağlı (SATIR DÜZENİ x'e bağlı değil).
    if (const auto* pin = box->dimensionMidpointPin;
        pin && (sys.subgraphSet.count(pin->a) || sys.subgraphSet.count(pin->b))) {
        double ax, ay, bx, by;
        readGripXY(box, pin->a, pin->ga, sys, x, ax, ay);
        readGripXY(box, pin->b, pin->gb, sys, x, bx, by);
        pushRow(0.5 * (ax + bx) - pin->x, {pin->a, pin->b});
        pushRow(0.5 * (ay + by) - pin->y, {pin->a, pin->b});
    }

    // ── ÇİZGİ DOĞRULTUSU (bkz. ShapeBox::lineDirectionPin) ───────────────────
    if (const auto* dp = box->lineDirectionPin; dp && sys.subgraphSet.count(dp->line)) {
        const double x1 = readChannel(dp->line, 0, sys, x), y1 = readChannel(dp->line, 1, sys, x);
        const double x2 = readChannel(dp->line, 2, sys, x), y2 = readChannel(dp->line, 3, sys, x);
        pushRow((x2 - x1) * dp->s - (y2 - y1) * dp->c, {dp->line});
    }

    // ── PAH GEVŞETMESİ (bkz. ShapeBox::chamferCutRelax) ──────────────────────
    // Pah kenarı C, bacak A ve B'nin uçlarına Çakışık. Köşe K = A ve B doğrularının kesişimi;
    // |K − C.başı| = |K − C.sonu| = d. Pahın boy ve açı satırları aşağıdaki döngüde atlanır:
    // köşe açısı serbest kalır, kesme mesafesi korunur (kullanıcı kararı 2026-11-12).
    if (box->chamferCutRelax) {
        for (const auto& kv : *box->chamferCutRelax) {
            auto* ch = dynamic_cast<Line*>(const_cast<Shape*>(kv.first));
            if (!ch || !sys.subgraphSet.count(ch)) continue;
            Line* legs[2] = {nullptr, nullptr};
            for (int e = 0; e < 2; ++e) {
                const ShapeType cg = e ? END_POINT : START_POINT;
                for (const auto& g : box->coincidentGroups) {
                    bool has = false;
                    for (const auto& m : g.members) if (m.first == ch && m.second == cg) has = true;
                    if (!has) continue;
                    for (const auto& m : g.members) {
                        auto* l = dynamic_cast<Line*>(m.first);
                        if (l && l != ch && !l->isConstruction) legs[e] = l;
                    }
                }
            }
            double kx = 0, ky = 0; bool okK = legs[0] && legs[1];
            if (okK) {
                const double p1x = readChannel(legs[0],0,sys,x), p1y = readChannel(legs[0],1,sys,x);
                const double d1x = readChannel(legs[0],2,sys,x) - p1x, d1y = readChannel(legs[0],3,sys,x) - p1y;
                const double p2x = readChannel(legs[1],0,sys,x), p2y = readChannel(legs[1],1,sys,x);
                const double d2x = readChannel(legs[1],2,sys,x) - p2x, d2y = readChannel(legs[1],3,sys,x) - p2y;
                const double det = d1x * d2y - d1y * d2x;
                const double n1 = std::hypot(d1x, d1y), n2 = std::hypot(d2x, d2y);
                okK = n1 > 1e-9 && n2 > 1e-9 && std::fabs(det) > 1e-9 * n1 * n2;
                if (okK) {
                    const double t = ((p2x - p1x) * d2y - (p2y - p1y) * d2x) / det;
                    kx = p1x + t * d1x; ky = p1y + t * d1y;
                }
            }
            for (int e = 0; e < 2; ++e) {
                double r = 0.0;
                if (okK) {
                    const double cx = readChannel(ch, e ? 2 : 0, sys, x), cy = readChannel(ch, e ? 3 : 1, sys, x);
                    r = std::hypot(cx - kx, cy - ky) - kv.second;
                }
                pushRow(r, {ch, legs[0] ? (Shape*)legs[0] : (Shape*)ch, legs[1] ? (Shape*)legs[1] : (Shape*)ch});
            }
        }
    }

    for (size_t gi = 0; gi < box->geometricConstraints.size(); ++gi) {
        const auto& gc = box->geometricConstraints[gi];
        if (!sys.subgraphSet.count(gc.shape)) continue;
        if (box->chamferCutRelax &&
            ((gc.type == GC_LENGTH && box->chamferCutRelax->count(gc.shape)) ||
             (gc.type == GC_ANGLE && (box->chamferCutRelax->count(gc.shape) ||
                                      (gc.shapeB && box->chamferCutRelax->count(gc.shapeB))))))
            continue;
        auto* lineA = dynamic_cast<Line*>(gc.shape);
        auto* lineB = dynamic_cast<Line*>(gc.shapeB);

        if (gc.type == GC_HORIZONTAL || gc.type == GC_VERTICAL) {
            if (!lineA) continue;
            double hx1 = readChannel(lineA,0,sys,x), hy1 = readChannel(lineA,1,sys,x);
            double hx2 = readChannel(lineA,2,sys,x), hy2 = readChannel(lineA,3,sys,x);
            double raw = (gc.type == GC_HORIZONTAL) ? (hy1 - hy2) : (hx1 - hx2);
            double len = std::sqrt((hx2-hx1)*(hx2-hx1) + (hy2-hy1)*(hy2-hy1));
            double len0 = frozenLineLen(lineA);
            pushRow(len > 1e-6 ? raw * (len0 / len) : raw, {gc.shape});
            continue;
        }
        if (gc.type == GC_PARALLEL || gc.type == GC_EQUAL_LENGTH) {
            if (!lineA || !lineB) continue;
            double ax1 = readChannel(lineA,0,sys,x), ay1 = readChannel(lineA,1,sys,x);
            double ax2 = readChannel(lineA,2,sys,x), ay2 = readChannel(lineA,3,sys,x);
            double bx1 = readChannel(lineB,0,sys,x), by1 = readChannel(lineB,1,sys,x);
            double bx2 = readChannel(lineB,2,sys,x), by2 = readChannel(lineB,3,sys,x);
            double adx = ax2-ax1, ady = ay2-ay1, bdx = bx2-bx1, bdy = by2-by1;
            if (gc.type == GC_PARALLEL) {
                double la_ = std::sqrt(adx*adx+ady*ady), lb_ = std::sqrt(bdx*bdx+bdy*bdy);
                // ÖLÇEK: statik çözümde sinθ × √(La·Lb) (UZUNLUK birimi), sürüklemede eskisi gibi
                // sinθ × La × Lb (uzunluk²). 2026-11-07, üçgen takviye: uzunluk² ölçeği uzun
                // çizgilerde Paralel satırını öteki (uzunluk birimli) satırlardan yüzlerce kat
                // ağır yapıyordu; float gürültüsü (72 ve 32'lik çizgide 4.5e-8 rad → 1e-4) normu
                // tabanda tutup "ilerleme durdu" ölçütünü bozuyor, 60 → 70 düzenlemesi 9e-5
                // hata bırakıyordu (şimdi 4e-9). Sürüklemede ise kare başına TEK çözüm o
                // sertliğe dayanıyor: uzunluk biriminde dizi kopyası sürüklenirken eklem 7e-3,
                // adım 0.086 açılıyordu (test_array_of_joined_line_keeps_joint...).
                const double la0 = frozenLineLen(lineA), lb0 = frozenLineLen(lineB);
                double s0 = sys.dragging ? la0 * lb0 : std::sqrt(la0 * lb0);
                double sv = la_ * lb_;
                pushRow(sv > 1e-9 ? (adx * bdy - ady * bdx) * (s0 / sv)
                                  : (adx * bdy - ady * bdx),
                        {gc.shape, gc.shapeB});
            } else {
                pushRow(std::sqrt(adx*adx+ady*ady) - std::sqrt(bdx*bdx+bdy*bdy), {gc.shape, gc.shapeB});
            }
            continue;
        }
        if (gc.type == GC_EQUAL_RADIUS) {
            if (!isCircleLike(gc.shape) || !isCircleLike(gc.shapeB)) continue;
            pushRow(readChannel(gc.shape, 2, sys, x) - readChannel(gc.shapeB, 2, sys, x),
                    {gc.shape, gc.shapeB});
            continue;
        }
        if (gc.type == GC_CONCENTRIC) {
            if (!isCircleLike(gc.shape) || !isCircleLike(gc.shapeB)) continue;
            double acx = readChannel(gc.shape, 0, sys, x), acy = readChannel(gc.shape, 1, sys, x);
            double bcx = readChannel(gc.shapeB, 0, sys, x), bcy = readChannel(gc.shapeB, 1, sys, x);
            pushRow(acx - bcx, {gc.shape, gc.shapeB});
            pushRow(acy - bcy, {gc.shape, gc.shapeB});
            continue;
        }
        if (gc.type == GC_TANGENT) {
            bool aCircle = isCircleLike(gc.shape);
            bool bCircle = isCircleLike(gc.shapeB);
            if (aCircle && bCircle) {
                double ax = readChannel(gc.shape,0,sys,x), ay = readChannel(gc.shape,1,sys,x), ar = readChannel(gc.shape,2,sys,x);
                double bx = readChannel(gc.shapeB,0,sys,x), by = readChannel(gc.shapeB,1,sys,x), br = readChannel(gc.shapeB,2,sys,x);
                double dx = ax-bx, dy = ay-by;
                // İÇ teğet (sideSign < 0): küçük daire büyüğün İÇİNDEN dokunur, d = |ra − rb|
                // (2026-11-10, 23. teknik resim — kavisli kanal: kapak dış yaya içten teğet).
                // Eskiden yalnız dış teğet vardı; d = ra + rb'yi sağlamak için çözücü kapakları
                // sıfıra büzüp iç ve dış yayı birleştiriyor, kanal SESSİZCE çöküyordu.
                const double target = gc.sideSign < 0.0f ? std::fabs(ar - br) : (ar + br);
                pushRow(std::sqrt(dx*dx+dy*dy) - target, {gc.shape, gc.shapeB});
            } else {
                Shape* circleSide = aCircle ? gc.shape : gc.shapeB;
                Line* line = aCircle ? lineB : lineA;
                if (!line) continue;
                double cx = readChannel(circleSide,0,sys,x), cy = readChannel(circleSide,1,sys,x), r = readChannel(circleSide,2,sys,x);
                double lx1 = readChannel(line,0,sys,x), ly1 = readChannel(line,1,sys,x);
                double lx2 = readChannel(line,2,sys,x), ly2 = readChannel(line,3,sys,x);
                double ldx = lx2-lx1, ldy = ly2-ly1, ll = std::sqrt(ldx*ldx+ldy*ldy);
                // Çökmüş çizgi bir NOKTADIR: mesafe o noktaya ölçülür (satır atlanmaz).
                double d = ll < 1e-6 ? std::hypot(cx-lx1, cy-ly1)
                                     : (cx-lx1)*(-(ldy/ll)) + (cy-ly1)*(ldx/ll);
                pushRow(std::fabs(d) - r, {gc.shape, gc.shapeB});
            }
            continue;
        }
        if (gc.type == GC_LENGTH) {
            if (!lineA) continue;
            double x1 = readChannel(lineA,0,sys,x), y1 = readChannel(lineA,1,sys,x);
            double x2 = readChannel(lineA,2,sys,x), y2 = readChannel(lineA,3,sys,x);
            double dx = x2-x1, dy = y2-y1;
            pushRow(std::sqrt(dx*dx+dy*dy) - gc.value, {gc.shape});
            continue;
        }
        if (gc.type == GC_RADIUS) {
            // Elips: gripA hangi yarı eksenin ölçüldüğünü söyler (kanal 2 = rx, 3 = ry).
            if (dynamic_cast<Ellipse*>(gc.shape)) {
                if (gc.gripA != RX_POINT && gc.gripA != RY_POINT) continue;
                pushRow(readChannel(gc.shape, gc.gripA == RX_POINT ? 2 : 3, sys, x) - gc.value, {gc.shape});
                continue;
            }
            if (!isCircleLike(gc.shape)) continue;
            pushRow(readChannel(gc.shape, 2, sys, x) - gc.value, {gc.shape});
            continue;
        }
        if (gc.type == GC_FIXED_POINT) {
            double gx, gy;
            readGripXY(box, gc.shape, gc.gripA, sys, x, gx, gy);
            pushRow(gx - gc.value, {gc.shape});
            pushRow(gy - gc.valueY, {gc.shape});
            continue;
        }
        if (gc.type == GC_SYMMETRIC) {
            // İki grip bir eksene göre AYNADAKİ görüntü. Eksen: P0 + t*d (birim d),
            // normal n = (-dy, dx).
            //   (1) ORTA NOKTA EKSENDE:  (P1-P0)·n + (P2-P0)·n = 0
            //   (2) [P1P2] EKSENE DİK:   (P2-P1)·d = 0
            // İkisi birlikte tam yansımayı verir. Sadece (1) "eksene eşit uzaklık"
            // olurdu ama noktalar eksen BOYUNCA bağımsız kayabilirdi — simetri değil.
            // d birim olduğu için iki artık da dünya birimindedir (ölçekten bağımsız).
            if (!gc.shapeB) continue;
            double p1x, p1y, p2x, p2y;
            readGripXY(box, gc.shape,  gc.gripA, sys, x, p1x, p1y);
            readGripXY(box, gc.shapeB, gc.gripB, sys, x, p2x, p2y);

            double p0x = 0.0, p0y = 0.0, dx = 1.0, dy = 0.0;
            if (auto* axis = dynamic_cast<Line*>(gc.axisShape)) {
                p0x = readChannel(axis, 0, sys, x); p0y = readChannel(axis, 1, sys, x);
                double ax2 = readChannel(axis, 2, sys, x), ay2 = readChannel(axis, 3, sys, x);
                dx = ax2 - p0x; dy = ay2 - p0y;
                double len = std::sqrt(dx*dx + dy*dy);
                if (len < 1e-9) {                      // çökmüş eksen: anlam yok ama satırlar
                    pushRow(0.0, {gc.shape, gc.shapeB, gc.axisShape});   // yine yazılır
                    pushRow(0.0, {gc.shape, gc.shapeB, gc.axisShape});
                    continue;
                }
                dx /= len; dy /= len;
            } else if (gc.axisRef == CMC_AXIS_Y) {
                dx = 0.0; dy = 1.0;                    // Y ekseni: orijinden geçen dikey
            } else if (gc.axisRef == CMC_AXIS_X) {
                dx = 1.0; dy = 0.0;                    // X ekseni: orijinden geçen yatay
            } else {
                continue;                              // eksen yok: kısıtlama anlamsız
            }
            double nx = -dy, ny = dx;
            pushRow((p1x - p0x) * nx + (p1y - p0y) * ny
                  + (p2x - p0x) * nx + (p2y - p0y) * ny, {gc.shape, gc.shapeB, gc.axisShape});
            pushRow((p2x - p1x) * dx + (p2y - p1y) * dy,
                    {gc.shape, gc.shapeB, gc.axisShape});
            continue;
        }
        if (gc.type == GC_DISTANCE_H || gc.type == GC_DISTANCE_V) {
            double ax, ay, bx, by;
            readGripXY(box, gc.shape, gc.gripA, sys, x, ax, ay);
            if (gc.shapeB) readGripXY(box, gc.shapeB, gc.gripB, sys, x, bx, by);
            else axisReference(gc, ax, ay, bx, by);
            // İşaret BİLİNİYORSA residual TARAFI da belirler: ölçü verildiği andaki
            // bölgeden sürüklemeyle çıkılamaz (bkz. GeometricConstraint::sideSign).
            // Bilinmiyorsa (0 — eski kayıtlar) eski MUTLAK DEĞERLİ davranış sürer.
            double diff = (gc.type == GC_DISTANCE_H) ? (ax - bx) : (ay - by);
            pushRow(gc.sideSign != 0.0f ? gc.sideSign * diff - gc.value
                                        : std::fabs(diff) - gc.value,
                    {gc.shape, gc.shapeB});
            continue;
        }
        if (gc.type == GC_DISTANCE_DIRECT) {
            if (lineB && gc.gripB == NONE) {
                double px, py;
                readGripXY(box, gc.shape, gc.gripA, sys, x, px, py);
                double lx1 = readChannel(lineB,0,sys,x), ly1 = readChannel(lineB,1,sys,x);
                double lx2 = readChannel(lineB,2,sys,x), ly2 = readChannel(lineB,3,sys,x);
                double ldx = lx2-lx1, ldy = ly2-ly1, ll = std::sqrt(ldx*ldx+ldy*ldy);
                // Çökmüş çizgi bir NOKTADIR: mesafe o noktaya ölçülür (satır atlanmaz).
                double d = ll < 1e-6 ? std::hypot(px-lx1, py-ly1)
                                     : (px-lx1)*(-(ldy/ll)) + (py-ly1)*(ldx/ll);
                // Noktadan çizgiye mesafede de TARAF korunur (aynı gerekçe).
                pushRow(gc.sideSign != 0.0f ? gc.sideSign * d - gc.value
                                            : std::fabs(d) - gc.value,
                        {gc.shape, gc.shapeB});
            } else {
                double ax, ay, bx, by;
                readGripXY(box, gc.shape, gc.gripA, sys, x, ax, ay);
                if (gc.shapeB) readGripXY(box, gc.shapeB, gc.gripB, sys, x, bx, by);
                else axisReference(gc, ax, ay, bx, by);
                double dx = ax-bx, dy = ay-by;
                // EKSENE dik mesafe tek bileşene iner (X ekseni → |dy|, Y ekseni → |dx|),
                // yani bir TARAFI vardır ve korunur. ORİJİNE mesafe ise bir ÇEMBERDİR —
                // "taraf" kavramı yok, orada sideSign hiç kurulmaz.
                if (gc.sideSign != 0.0f && !gc.shapeB &&
                    (gc.axisRef == CMC_AXIS_X || gc.axisRef == CMC_AXIS_Y)) {
                    double d = (gc.axisRef == CMC_AXIS_X) ? dy : dx;
                    pushRow(gc.sideSign * d - gc.value, {gc.shape, gc.shapeB});
                } else {
                    pushRow(std::sqrt(dx*dx+dy*dy) - gc.value, {gc.shape, gc.shapeB});
                }
            }
            continue;
        }
        if (gc.type == GC_POINT_ON_SHAPE) {
            if (!gc.shapeB) continue;
            double px, py;
            readGripXY(box, gc.shape, gc.gripA, sys, x, px, py);
            if (isCircleLike(gc.shapeB)) {
                double cx = readChannel(gc.shapeB,0,sys,x);
                double cy = readChannel(gc.shapeB,1,sys,x);
                double r  = readChannel(gc.shapeB,2,sys,x);
                double dx = px-cx, dy = py-cy;
                pushRow(std::sqrt(dx*dx+dy*dy) - r, {gc.shape, gc.shapeB});
            } else if (lineB) {
                double lx1 = readChannel(lineB,0,sys,x), ly1 = readChannel(lineB,1,sys,x);
                double lx2 = readChannel(lineB,2,sys,x), ly2 = readChannel(lineB,3,sys,x);
                double ldx = lx2-lx1, ldy = ly2-ly1, ll = std::sqrt(ldx*ldx+ldy*ldy);
                // Çökmüş çizgi bir NOKTADIR: mesafe o noktaya ölçülür (satır atlanmaz).
                pushRow(ll < 1e-6 ? std::hypot(px-lx1, py-ly1)
                                  : (px-lx1)*(-(ldy/ll)) + (py-ly1)*(ldx/ll),
                        {gc.shape, gc.shapeB});
            }
            continue;
        }
        if (gc.type == GC_ANGLE) {
            // YAYIN KENDİ AÇISI (süpürme ölçüsü): shapeB yok, axisRef == CMC_GRIP.
            // Bu ölçü eskiden `AngleConstraint::addAngle` içinde DOĞRUDAN uygulanıp
            // bırakılıyordu ve denklemi yoktu — süpürme çözücü için DONUK olduğu
            // sürece bu güvenliydi. Süpürme artık koşullu bir KANAL (bkz.
            // ConstraintSolver::channelCountFor), yani savunulmazsa çözücü onu
            // sessizce kaydırabilir. Kanal açık değilse readChannel canlı değere
            // düşer ve satır sabit 0 olur (Jacobian sütunu boş, rank'a etkisi yok).
            if (!gc.shapeB && gc.axisRef == CMC_GRIP) {
                if (!dynamic_cast<Arc*>(gc.shape)) continue;
                pushRow(readChannel(gc.shape, 4, sys, x) - gc.value * M_PI / 180.0, {gc.shape});
                continue;
            }
            if (!lineA) continue;

            // Referans (0°) normalde gc.shape'tir, dönen (rijit uzunluk korumalı) taraf
            // gc.shapeB. AMA gc.shapeB zaten kendi H/V kilidine sahipken gc.shape değilse
            // (kullanıcının hangi çizgiye önce/sonra dokunduğuna bağlı, keyfi bir durum)
            // roller SADECE bu hesap için değiştirilir — gc.shape/shapeB/value DEĞİŞMEZ
            // (render de doğrudan onları okur, farkı görmez), gerçekten sabit olan
            // referans, gerçekten serbest olan (uzunluğu korunarak) döner. targetDeg
            // negatiflenir: "dir(shapeB)=rotate(dir(shape),+value)" ile
            // "dir(shape)=rotate(dir(shapeB),-value)" matematiksel olarak denktir.
            // AngleConstraint::addAngle'daki fixedShape seçimiyle TUTARLI olmalı.
            // (H/V kilidi yokken hangisinin sabit kalacağı dönüş MİKTARINI etkilemez —
            // bkz. AngleConstraint.cpp'deki rotationNeededForValue yorumu — asıl sıraya
            // duyarlı olan `value`'nun kendisidir, bu da addAngle'da KALICI olarak
            // çözülüp gc.value'ya yazılır; burada tekrar çözülecek bir şey yok.)
            Line* refLine = lineA;
            Line* rotLine = lineB;
            double targetDeg = gc.value;
            if (lineB) {
                bool aHV = box->hasGeometricConstraint(gc.shape,  GC_HORIZONTAL) ||
                           box->hasGeometricConstraint(gc.shape,  GC_VERTICAL);
                bool bHV = box->hasGeometricConstraint(gc.shapeB, GC_HORIZONTAL) ||
                           box->hasGeometricConstraint(gc.shapeB, GC_VERTICAL);
                if (bHV && !aHV) { refLine = lineB; rotLine = lineA; targetDeg = -gc.value; }
            }

            double ax1 = readChannel(refLine,0,sys,x), ay1 = readChannel(refLine,1,sys,x);
            double ax2 = readChannel(refLine,2,sys,x), ay2 = readChannel(refLine,3,sys,x);
            double ldx = ax2-ax1, ldy = ay2-ay1;

            bool pivotIsStart;
            if (lineB) {
                double bx1_0 = liveChannel(rotLine,0), by1_0 = liveChannel(rotLine,1);
                double bx2_0 = liveChannel(rotLine,2), by2_0 = liveChannel(rotLine,3);
                double a1x = liveChannel(refLine,0), a1y = liveChannel(refLine,1);
                double a2x = liveChannel(refLine,2), a2y = liveChannel(refLine,3);
                auto dist2 = [](double px,double py,double qx,double qy){ double dx=px-qx,dy=py-qy; return dx*dx+dy*dy; };

                const int rotBit = rotLine == lineB ? 2 : 1, refBit = rotLine == lineB ? 1 : 2;   // bkz. GeometricConstraint::angleEnds
                pivotIsStart = linePivotIsStart(box, rotLine, refLine, [&]() {
                    if (gc.angleEnds >= 0) return (gc.angleEnds & rotBit) == 0;
                    double dStart = std::min(dist2(bx1_0,by1_0,a1x,a1y), dist2(bx1_0,by1_0,a2x,a2y));
                    double dEnd   = std::min(dist2(bx2_0,by2_0,a1x,a1y), dist2(bx2_0,by2_0,a2x,a2y));
                    return dStart <= dEnd;
                });

                // refLine'ın KENDİ ucu (a1 mi a2 mi) paylaşılan köşeye daha yakın —
                // rotLine'daki AYNI "menteşe" mantığı (bkz. dirX/dirY negation yorumu
                // aşağıda), ama refLine tarafı için. refLine'ın x1->x2 HAM yönü paylaşılan
                // köşe a2'deyse (yani refLine köşeye VARIYORSA, x1->x2 köşenin İÇİNE
                // bakıyorsa) köşeden UZAĞA (kullanıcının gördüğü ışın yönü) çevirmek için
                // negatiflenmeli — yoksa iki çizgi arasındaki GÖRÜNEN (iç) açı yerine
                // TAMAMLAYICISI (180-iç açı) hedeflenir (2026-08-25: kullanıcı, düzgün bir
                // çokgenin komşu iki kenarına 120° açı verince 60° oluştuğunu bildirdi —
                // sayısal repro ile doğrulandı, bkz. tests/solver_test
                // test_angle_between_regular_polygon_edges_uses_interior_convention).
                bool refPivotIsStart = linePivotIsStart(box, refLine, rotLine, [&]() {
                    if (gc.angleEnds >= 0) return (gc.angleEnds & refBit) == 0;
                    double dA1 = std::min(dist2(a1x,a1y,bx1_0,by1_0), dist2(a1x,a1y,bx2_0,by2_0));
                    double dA2 = std::min(dist2(a2x,a2y,bx1_0,by1_0), dist2(a2x,a2y,bx2_0,by2_0));
                    return dA1 <= dA2;
                });
                if (!refPivotIsStart) { ldx = -ldx; ldy = -ldy; }
            } else {
                double a1x = liveChannel(lineA,0), a1y = liveChannel(lineA,1);
                double a2x = liveChannel(lineA,2), a2y = liveChannel(lineA,3);
                double dStart = (gc.axisRef == CMC_AXIS_X) ? std::fabs(a1y) : std::fabs(a1x);
                double dEnd   = (gc.axisRef == CMC_AXIS_X) ? std::fabs(a2y) : std::fabs(a2x);
                pivotIsStart = dStart <= dEnd;
                // EŞİTLİKTE YÖN UYUMU (2026-12-02, metamorfik tohum 120). Eksene PARALEL (0°/180°) ya da paralele yakın
                // çizgide iki uç eksene eşit uzaklıkta: "yakın uç" kararı yuvarlama gürültüsüyle geçişten geçişe dönüyor,
                // menteşe değişince hedef yön tersine dönüp satır 2·boy sıçrıyordu (ölçüldü: 8.4e-3 platosundan 70.8 /
                // 110.3'e). Çözücü platoda kalıp ÇÖZÜMÜ OLAN Eş Uzunluk'u reddediyor, aynası (uçlar ters sırada)
                // kabul ediyordu. Eşitlik bölgesinde menteşe, çizginin ŞU ANKİ yönünün hedef yönle uyuştuğu uç olur:
                // sağlanmış bir açıda bu her zaman o açıyı sağlayan uçtur (kararı değiştirmez), yalnız gürültüyü
                // eler ve uçların sırasından (çizim yönünden) bağımsızdır.
                const double axLen = std::hypot(a2x - a1x, a2y - a1y);
                if (axLen > 1e-9 && std::fabs(dStart - dEnd) <= kAxisHingeTieRatio * axLen) {
                    const double t = gc.value * M_PI / 180.0;
                    const double rX = (gc.axisRef == CMC_AXIS_X) ? 1.0 : 0.0, rY = (gc.axisRef == CMC_AXIS_X) ? 0.0 : 1.0;
                    const double tdx = rX * std::cos(t) - rY * std::sin(t), tdy = rX * std::sin(t) + rY * std::cos(t);
                    pivotIsStart = (a2x - a1x) * tdx + (a2y - a1y) * tdy >= 0.0;
                }
                // Menteşe TOPOLOJİK: tam bir ucu eksene / orijine çivili ise o uç (mesafe sezgisi yalnız yedek) — bkz.
                // AngleConstraint::axisHingeByPin (2026-11-20).
                // Kısıtta saklı uç tahminden önce gelir: 180'den (eksene paralel) 30'a inerken tahmin öbür ucu seçip çizgiyi ters çeviriyordu.
                if (gc.angleEnds >= 0) pivotIsStart = (gc.angleEnds & 1) == 0;
                const int pinHinge = AngleConstraint::axisHingeByPin(box, lineA);
                if (pinHinge != 0) pivotIsStart = pinHinge > 0;
            }

            double refX, refY;
            Shape* rotShape;
            if (lineB) {
                refX = ldx; refY = ldy;
                rotShape = rotLine;
            } else if (gc.axisRef == CMC_AXIS_X) {
                refX = 1.0; refY = 0.0;
                rotShape = lineA;
            } else if (gc.axisRef == CMC_AXIS_Y) {
                refX = 0.0; refY = 1.0;
                rotShape = lineA;
            } else {
                continue;
            }

            int pivotCh0 = pivotIsStart ? 0 : 2, pivotCh1 = pivotIsStart ? 1 : 3;
            int freeCh0  = pivotIsStart ? 2 : 0, freeCh1  = pivotIsStart ? 3 : 1;

            double lrot0 = std::sqrt(
                std::pow(liveChannel(rotShape,2) - liveChannel(rotShape,0), 2.0) +
                std::pow(liveChannel(rotShape,3) - liveChannel(rotShape,1), 2.0));
            double lref = std::max(std::sqrt(refX*refX + refY*refY), 1e-9);
            double uRefX = refX / lref, uRefY = refY / lref;
            double targetRad = targetDeg * M_PI / 180.0;
            double c = std::cos(targetRad), s = std::sin(targetRad);
            double dirX = uRefX * c - uRefY * s;
            double dirY = uRefX * s + uRefY * c;
            // T-EKLEMİ: referans çizginin hangi ışınının kullanılacağı geometrik olarak
            // BELİRSİZ (paylaşılan köşe yok, eklem rayın ORTASINDA). İki seçenek dir ve
            // −dir, yani serbest ucun eklemden AYNALANMIŞ hâli. Belirsizliği MEVCUT
            // yapılandırmaya yakın olanı seçerek çözüyoruz: kullanıcının GÖRDÜĞÜ şekil
            // korunur ve seçim sürükleme boyunca DEĞİŞMEZ (çizgi kaydıkça yönü sabit).
            // Mesafe sezgisi burada yanlış araçtı: rayın uçlarına bakıyordu, dolayısıyla
            // eklem ortayı geçince kararı 180° çeviriyordu.
            if (lineB && isTJoint(box, rotShape, refLine)) {
                double pvx = liveChannel(rotShape, pivotCh0), pvy = liveChannel(rotShape, pivotCh1);
                double frx = liveChannel(rotShape, freeCh0),  fry = liveChannel(rotShape, freeCh1);
                if ((frx - pvx) * dirX + (fry - pvy) * dirY < 0.0) { dirX = -dirX; dirY = -dirY; }
            }
            // dirX/dirY = refX/refY'nin (yukarıda ZATEN "paylaşılan köşeden UZAĞA" bakacak
            // şekilde düzeltildi — refLine'ın pivotu hangi ucundaysa ona göre) targetDeg
            // kadar döndürülmüş hali — yani doğrudan rotLine'ın OLMASI gereken pivot→free
            // yönü. Aşağıdaki denklem dir'i tam olarak bu anlamda kullanıyor (free = pivot
            // + lrot0*dir), o yüzden BURADA EK bir negation GEREKMİYOR — pivotCh0/1 ve
            // freeCh0/1 (aşağıda) rotLine'ın hangi ucunun "pivot" hangi ucunun "free"
            // olduğunu ZATEN doğru kanallara yönlendiriyor, dir'in kendisi bu seçimden
            // bağımsız, sadece "pivot'tan free'ye giden vektör budur" diyor.
            // (2026-08-25: eskiden burada pivotIsStart=false iken dir AYRICA
            // negatifleniyordu — bu, refX/refY'nin O SIRADA hâlâ HAM/düzeltilmemiş
            // olduğu bir dönemden kalma telafi hackiydi; refX/refY artık kendi başına
            // doğru olduğundan bu ek negation ARTIK YANLIŞ sonuç veriyordu — düzgün bir
            // çokgenin komşu iki kenarına açı verilince serbest ucun tamamen anlamsız bir
            // konuma [örn. köşeden ~2× kenar uzunluğu kadar UZAĞA] sıçradığı, sayısal
            // olarak doğrulanan bir hataydı; bkz. tests/solver_test
            // test_angle_between_regular_polygon_edges_uses_interior_convention.)

            // Pivot ucu BAŞKA bir residual'la ZATEN belirleniyor mu — ya doğrudan bir
            // eksen/orijin pini ile, ya da çakışık olduğu BAŞKA bir grip bu çözümde SABİT
            // (sürüklenen/donmuş, sys.indexOf DIŞINDA) olduğu için coincident-grup residual'ı
            // zaten onu oraya çekiyor (örn. paylaşılan uç, sürüklenmekte olan BAŞKA bir
            // şeklin ucu). İkisinden biri doğruysa "pivot çözümün BAŞINDAKİ (liveChannel)
            // konumundan kıpırdamasın" residual'ı GEREKSİZ VE ÇELİŞKİLİ olur — pivot oraya
            // gitmek isterken bu residual onu eski konumunda tutmaya çalışır. Kullanıcı
            // raporları: (1) çakışık noktayı orijine de çakıştırınca "şekil bütünlüğü
            // bozuldu" (residual normu ~116, hiç yakınsamıyordu), (2) paylaşılan noktayı
            // sürüklemek "zor" hissettiriyordu (aslında neredeyse hiç kıpırdamıyordu).
            // Anchor bulunursa hedefi CANLI (readChannel) pivot konumuna göre hesapla —
            // pivot nereye yerleşirse serbest uç onu (uzunluğu koruyarak) TAKİP eder.
            ShapeType pivotType = pivotIsStart ? START_POINT : END_POINT;
            bool pivotAnchoredElsewhere = box->gripPinCategory(rotShape, pivotType) != CMC_GRIP;
            // Pivot'un konumunu belirleyen BAŞKA bir kısıtlama var mı? Çakışıklık grubu
            // (aşağıda) tek yol değil: PointOnShape pivot'u bir şeklin üzerinde tutar,
            // Sabit Nokta doğrudan bir koordinata kilitler, mesafe ölçüleri de o grip'i
            // konumlandırır. Bunlardan biri varsa "pivot yerinde kalsın" satırı fazladan
            // ve çelişkilidir (2026-08-28, kaburgalı köşebent: PointOnShape'li pivot
            // global ötelemeyi yok edip hem sahte "tam kısıtlı" hem de Sabit Nokta'da
            // sahte çelişki üretiyordu).
            if (!pivotAnchoredElsewhere) {
                for (const auto& other : box->geometricConstraints) {
                    if (other.shape != rotShape || other.gripA != pivotType) continue;
                    if (other.type == GC_POINT_ON_SHAPE || other.type == GC_FIXED_POINT ||
                        other.type == GC_DISTANCE_H || other.type == GC_DISTANCE_V ||
                        other.type == GC_DISTANCE_DIRECT) {
                        pivotAnchoredElsewhere = true;
                        break;
                    }
                }
            }
            if (!pivotAnchoredElsewhere) {
                for (const auto& other : box->geometricConstraints) {
                    if (other.shapeB != rotShape || other.gripB != pivotType) continue;
                    if (other.type == GC_DISTANCE_H || other.type == GC_DISTANCE_V ||
                        other.type == GC_DISTANCE_DIRECT) {
                        pivotAnchoredElsewhere = true;
                        break;
                    }
                }
            }
            if (!pivotAnchoredElsewhere) {
                for (const auto& g : box->coincidentGroups) {
                    bool inGroup = false;
                    for (const auto& m : g.members)
                        if (m.first == rotShape && m.second == pivotType) { inGroup = true; break; }
                    if (!inGroup) continue;
                    for (const auto& m : g.members) {
                        if (m.first == rotShape && m.second == pivotType) continue;
                        int mchX, mchY;
                        if (!gripChannels(m.first, m.second, mchX, mchY)) continue;
                        // Pivot GERÇEK bir çakışıklık grubunun üyesi: konumu ZATEN o grubun
                        // kendi residual'larıyla (ve grubun öteki üyelerine uygulanan
                        // kısıtlamalarla) belirleniyor — "pivot çözümün başındaki yerinde
                        // kalsın" satırı bunun ÜSTÜNE fazladan, çelişkili bir konum kısıtı
                        // olur. Eskiden burada ayrıca ötekinin DONMUŞ (sys.indexOf dışında)
                        // olması aranıyordu; grubun öteki üyesi de serbest ama BAŞKA bir
                        // kısıtlamayla (kullanıcının senaryosunda: köşenin ORİJİNE pinlenmesi)
                        // hareket etmek zorunda olduğunda pivot satırları ötelemeye direniyor
                        // ve en-küçük-kareler yarı yolda uzlaşıp çakışık köşeleri
                        // BİRBİRİNDEN KOPARIYORDU (2026-08-27, kullanıcı bildirdi; sayısal
                        // repro ile doğrulandı). Grup üyeliği tek başına yeterli koşuldur.
                        pivotAnchoredElsewhere = true;
                        break;
                    }
                    break;
                }
            }
            double pivotX0, pivotY0;
            if (pivotAnchoredElsewhere) {
                pivotX0 = readChannel(rotShape, pivotCh0, sys, x);
                pivotY0 = readChannel(rotShape, pivotCh1, sys, x);
            } else {
                pivotX0 = liveChannel(rotShape, pivotCh0);
                pivotY0 = liveChannel(rotShape, pivotCh1);
            }
            double pivotXNow = readChannel(rotShape, pivotCh0, sys, x), pivotYNow = readChannel(rotShape, pivotCh1, sys, x);
            double freeXNow  = readChannel(rotShape, freeCh0,  sys, x), freeYNow  = readChannel(rotShape, freeCh1,  sys, x);

            // NOT: rowDeps burada bilinçli olarak {gc.shape, gc.shapeB}'ye AŞIRI-yaklaşık
            // tutuluyor (pivot satırları teknik olarak sadece rotShape'e bağlı) — eksik
            // bir bağımlılık YANLIŞ (renklendirmede çakışma) sonuç verirken, fazladan bir
            // bağımlılık sadece o satır için gereksiz yere sıfır bir Jacobian girdisi
            // hesaplatır (güvenli, sadece hafif verimsiz).
            if (!pivotAnchoredElsewhere) {
                // YUMUŞAK: "menteşeden dön, ötelenme" bir tercihtir — pivot'un konumu
                // başka kısıtlamalarca belirlenmişse (çakışıklık grubu, PointOnShape,
                // ölçü, Sabit Nokta...) sert bir satır sahte çelişki ve sahte "tam
                // kısıtlı" üretir. Bkz. kAnglePivotKeepWeight.
                pushRowEx(kAnglePivotKeepWeight * (pivotXNow - pivotX0), {gc.shape, gc.shapeB}, /*soft=*/true);
                pushRowEx(kAnglePivotKeepWeight * (pivotYNow - pivotY0), {gc.shape, gc.shapeB}, /*soft=*/true);
            }
            // Serbest uç, pivot'tan `dir` YÖNÜNDE olmalı — UZUNLUĞU açı kısıtının
            // belirlediği bir şey DEĞİL. Eskiden burada `pivotX0 + lrot0 * dirX`
            // yazıyordu: `lrot0` (çözümün başındaki uzunluk) sabit olduğundan bu, açıyla
            // BİRLİKTE rotLine'ın uzunluğunu da donduruyordu — yani tek bir açı kısıtı
            // 1 DOF yerine 2 DOF harcıyordu. Sonuç, kullanıcının 2026-08-27'de bildirdiği
            // hata: üçgenin tabanına Yatay + iki tabana-komşu kenara 45°'şer açı verilince
            // (matematiksel çözüm VARDIR: ikizkenar dik üçgen, iki kenar da taban/√2)
            // her kenarın uzunluğu KENDİ açısı eklendiği ANDAKİ değerinde donuyor; bu iki
            // uzunluk birbirine uymadığı için sistem çözülemez hale geliyordu — ya açı
            // sahte bir "çelişki" ile reddediliyor, ya da (eşiğin altında kalan küçük
            // uyuşmazlıklarda) sessizce kabul edilip sonraki HERHANGİ bir kısıtlama
            // (kullanıcının senaryosunda köşenin orijine çakışıklığı) en-küçük-kareler
            // uzlaşısını görünür hale getirip çakışık köşeleri BİRBİRİNDEN KOPARIYORDU.
            // Ayrıca fazladan donan bu DOF, `updateFullyConstrainedFlags`'in rank
            // hesabını da şişirip üçgeni (ölçeği hâlâ serbestken) "tam kısıtlı/yeşil"
            // gösteriyordu. Doğru denklem: v = free - pivot vektörü, ANLIK uzunluğuyla
            // ölçeklenmiş `dir`'e eşit olsun — iki satır yazılır ama rank'i 1'dir
            // (v'nin dir boyunca uzayıp kısalması serbest kalır), 180° belirsizliği de
            // yoktur (ters yön |v|·dir'e eşit olmadığından büyük kalıntı verir).
            double vxNow = freeXNow - pivotXNow, vyNow = freeYNow - pivotYNow;
            double vlenNow = std::max(std::sqrt(vxNow * vxNow + vyNow * vyNow), 1e-9);
            double uxNow = vxNow / vlenNow, uyNow = vyNow / vlenNow;
            double angScale = std::max(lrot0, 1.0); // yalnızca BİRİM'lendirme (residual dünya ölçeğinde kalsın)
            pushRow(angScale * (uxNow - dirX), {gc.shape, gc.shapeB});
            pushRow(angScale * (uyNow - dirY), {gc.shape, gc.shapeB});
            // Yön iki satırla verildi ama BİRİM vektörler karşılaştırıldığı için rank'i
            // 1'dir — uzunluk (v'nin dir boyunca uzayıp kısalması) SERBEST kalır, ki açı
            // kısıtının 1 DOF harcaması gerekir. Kullanıcı açısından ise "açı verince
            // çizgi rijit dönsün, boyu değişmesin" beklenir; bunu SERT bir denklemle
            // dayatmak (eski `free = pivot0 + lrot0*dir` formülü) çelişki üretiyordu,
            // o yüzden burada YUMUŞAK bir tercih olarak ifade ediliyor: karşılanabiliyorsa
            // boy korunur, gerçek kısıtlamalar aksini gerektiriyorsa geri çekilir.
            //
            // SERBEST UÇ DONUKSA (parmağın altındaki grip) tercih SIFIRLANIR: lrot0 canlı
            // geometriden, yani parmağın bu karede ZATEN çektiği uçla ölçülür. Uç ve yön
            // sabitken "o boyda kal" demek pivot'u doğrultu boyunca itmek demektir;
            // pivot bir şekle bağlıysa o şekil de peşinden gider (ölçüldü 2026-11-04:
            // dokunulmayan yatay taban, kLineShrinkKeepWeight'in aynı kusuruyla birlikte,
            // kare başına ~1.4 birim iniyordu). Satır düzen için sıfır değerle yazılır.
            const bool freeEndFrozen =
                sys.indexOf.find({rotShape, freeCh0}) == sys.indexOf.end() &&
                sys.indexOf.find({rotShape, freeCh1}) == sys.indexOf.end();
            // BOYU EŞ UZUNLUKLA BAĞLI çizgide de SIFIR (öteki yumuşak boy tercihleriyle aynı kural,
            // bkz. lengthCoupledLines): Döndür/Dizi omurgaları böyledir; boyları eklem kaydıkça
            // değişmek ZORUNDA, tercih her çözümde onları başlangıç boyuna çekiyordu. 33. teknik
            // resim (2026-11-12): döndürülmüş anahtar deliklerinde kanal 16 → 19 olunca bütün
            // geometri 1.6e-4 kayık durdu (yeşil, uyarısız).
            pushRowEx(freeEndFrozen || sys.lengthCoupledLines.count(rotShape) ? 0.0 : kAngleLengthKeepWeight * (vlenNow - lrot0),
                      {gc.shape, gc.shapeB}, /*soft=*/true);
            continue;
        }
    }
}
