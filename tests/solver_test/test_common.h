// test_common.h — tüm konu dosyalarının paylaştığı başlık (tools/split_tests.py ile main.cpp'den çıkarıldı, 2026-11-19).
// Ortak yardımcılar `static` (her çeviri biriminde kopya); global sayaçlar extern ve main.cpp'de TANIMLI.
#pragma once
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wunused-variable"

// ShapeBox kısıtlama çözücüsü için Android/GL'den bağımsız regresyon test
// harness'i. Gerçek cihazda manuel test edilmiş senaryoları (ve bu oturumda
// bulunan tüm hataları) otomatik, tekrarlanabilir assertion'lara çevirir.
#include "ShapeBox.h"
#include "JsonSerializer.h"
#include "primitives/Line.h"
#include "primitives/Ring.h"
#include "primitives/Arc.h"
#include "primitives/Point.h"
#include "utils/Geometry.h"
#include "SnapManager.h"
#include "ConstraintSolver.h"
#include "DragSolver.h"
#include "DimensionalConstraints.h"
#include "ConstraintList.h"
#include "ConstraintHitTester.h"
#include "TrimTool.h"
#include "Text7SegmentRenderer.h"
#include "DimensionLabelLayout.h"
#include "ShapeRepository.h"
#include "InputHandler.h"
#include "IntersectionManager.h"
#include "GeometricConstraints.h"
#include "AngleConstraint.h"
#include "CoincidentConstraint.h"
#include "CornerArtifacts.h"
#include "drawing/tools/PolylineDrawTool.h"
#include "drawing/DrawingManager.h"
#include "core/GLES_Renderer.h"
#include "editing/ArrayTool.h"
#include <cstdio>
#include <fcntl.h>
#include <unistd.h>
#include <sys/file.h>
#include <chrono>
#include <cmath>
#include <string>
#include <vector>
#include <array>
#include <algorithm>
#include <functional>

// Sanitizer altında mıyız? (ASan/UBSan enstrümantasyonu süre ölçümlerini ~2×
// yavaşlatır; sadece SÜRE bütçeleri için kullanılır, davranış değiştirmez.)
#if defined(__SANITIZE_ADDRESS__)
static constexpr bool kSanitizerBuild = true;
#elif defined(__has_feature)
#  if __has_feature(address_sanitizer)
static constexpr bool kSanitizerBuild = true;
#  else
static constexpr bool kSanitizerBuild = false;
#  endif
#else
static constexpr bool kSanitizerBuild = false;
#endif

extern int g_pass, g_fail;   // tanım: main.cpp
extern std::vector<std::string> g_failures;   // tanım: main.cpp

static void check(bool cond, const std::string& name) {
    if (cond) { g_pass++; }
    else { g_fail++; g_failures.push_back(name); printf("  [FAIL] %s\n", name.c_str()); }
}

static bool approx(double a, double b, double eps = 0.05) { return std::fabs(a - b) < eps; }

// Dizi/Aynala kopyaları kısıtlarla bağlı (2026-11-05): Dizi her adım için YARDIMCI
// omurga çizgileri ekliyor. Kullanıcının çizdiği şekiller = yardımcı OLMAYANLAR.
static int realShapeCount(const ShapeBox& box) {
    int n = 0;
    for (Shape* s : box.shapes) if (!s->isConstruction) ++n;
    return n;
}
static Shape* realShape(const ShapeBox& box, int k) {
    for (Shape* s : box.shapes) if (!s->isConstruction && k-- == 0) return s;
    return nullptr;
}
static Shape* lastRealShape(const ShapeBox& box) {
    for (auto it = box.shapes.rbegin(); it != box.shapes.rend(); ++it)
        if (!(*it)->isConstruction) return *it;
    return nullptr;
}

static double lineLen(Line* l) {
    double dx = l->x2 - l->x1, dy = l->y2 - l->y1;
    return std::sqrt(dx*dx + dy*dy);
}

static double perpDist(float cx, float cy, Line* l) {
    double lx = l->x2 - l->x1, ly = l->y2 - l->y1;
    double ll = std::sqrt(lx*lx + ly*ly);
    double nx = -ly/ll, ny = lx/ll;
    return std::fabs((cx - l->x1) * nx + (cy - l->y1) * ny);
}

// ─────────────────────────────────────────────────────────────────────────────
// CİHAZ SÜRÜKLEME YOLUNUN BİREBİR TAKLİDİ (2026-08-29)
//
// NEDEN GEREKLİ: bundan önceki ÜÇ sürükleme turu belirtiyi host'ta HİÇ üretemedi
// (hep "0.000 birim hareket" ölçtüm) ve düzeltmeler cihazda işe yaramadı. Sebep,
// repro'ların `updateFromGrip(part, x, y, 0, 0)` çağırıp orada durmasıydı; cihaz
// (`ModeDispatcher::processPendingUpdates` + `InputHandler::handleMove`) ise
// (a) parmak ofsetini geçiriyor, (b) sürükleme öncesi undoX/undoY anlık görüntüsü
// alıyor, (c) `enforceConstraintsStrict` false dönerse `restoreDrag()` ile geri
// alıyor, (d) dragTrack'i ACTION_DOWN'da tohumluyor. Bu yardımcılar o dört adımı
// AYNEN yapar — yeni bir sürükleme şikâyeti geldiğinde repro BUNUNLA yazılmalı.
// ─────────────────────────────────────────────────────────────────────────────
struct DeviceDrag {
    ShapeBox* box = nullptr;
    Shape*    s   = nullptr;
    ShapeType part = NONE;
    double offX = 0, offY = 0;
    int   rejected = 0;
    int   blocked  = 0;   // ShapeBox::isBodyDragBlockedByPin (uygulamadaki ön engel) — geometriye dokunulmadı
    int   warnings = 0;   // kare sonunda bekleyen kısıt uyarısı (ör. "Kısıtlamalar birbiriyle çelişiyor") — uygulamada bildirim
};

// InputHandler::handleMove(ACTION_DOWN)
static DeviceDrag deviceDragBegin(ShapeBox& box, Shape* s, ShapeType part, float wx, float wy) {
    DeviceDrag d; d.box = &box; d.s = s; d.part = part;
    box.dragTrackValid = false;
    box.bodyDragPrevValid = false;
    box.beginBodyDragGrab(s, part, wx, wy);   // InputHandler ACTION_DOWN gibi: tutulan nokta başlangıç pozundan
    double gx, gy;
    if (box.getGripPosition(s, part, gx, gy)) {
        box.dragTrackShape = s; box.dragTrackPart = part;
        box.dragTrackX = gx;    box.dragTrackY = gy;    box.dragTrackValid = true;
    }
    if (part == BODY_LINE) { auto* l = static_cast<Line*>(s); d.offX = l->x1 - wx; d.offY = l->y1 - wy; }
    else if (part == BODY_ARC) { auto* a = static_cast<Arc*>(s); d.offX = a->getCenterX() - wx; d.offY = a->getCenterY() - wy; }
    else if (part == CENTER_POINT_RING) { auto* r = static_cast<Ring*>(s); d.offX = r->getCenterX() - wx; d.offY = r->getCenterY() - wy; }
    return d;
}

// ModeDispatcher::processPendingUpdates'in TEK karesi.
static bool deviceDragFrame(DeviceDrag& d, float wx, float wy) {
    ShapeBox& box = *d.box; Shape* s = d.s; ShapeType part = d.part;
    // Uygulamadaki ön engel (orijine çivili şeklin gövdesi): çözücüye sorulmadan, geometriye dokunmadan.
    if (box.isBodyDragBlockedByPin(s, part)) { d.blocked++; return false; }
    double undoX = 0, undoY = 0, undoRadius = 0; bool undoValid = false;
    if (part == BODY_LINE)      { if (auto* l = dynamic_cast<Line*>(s)) { undoX = l->x1; undoY = l->y1; undoValid = true; } }
    else if (part == BODY_ARC)  { if (auto* a = dynamic_cast<Arc*>(s)) { undoX = a->getCenterX(); undoY = a->getCenterY(); undoValid = true; } }
    else if (part == BODY_RING) { if (auto* r = dynamic_cast<Ring*>(s)) { undoRadius = r->radius; undoValid = true; } }
    else                        { undoValid = box.getGripPosition(s, part, undoX, undoY); }

    CoincidentMasterCategory pinCat = box.gripPinCategory(s, part);
    s->updateFromGrip(part, wx, wy, d.offX, d.offY);
    box.projectBodyDragOntoPinnedAxis(s, part);   // gövde sürüklemesi: eksene çivili grip'leri eksene geri (yalnız BODY_*)
    if (pinCat == CMC_AXIS_X || pinCat == CMC_AXIS_Y) {
        double gx, gy; box.getGripPosition(s, part, gx, gy);
        if (pinCat == CMC_AXIS_X) gy = 0.0f; else gx = 0.0f;
        s->updateFromGrip(part, gx, gy, 0.0f, 0.0f);
    }
    if (part == BODY_LINE) { box.bodyDragFingerX = wx; box.bodyDragFingerY = wy; box.bodyDragFingerValid = true; }   // ModeDispatcher'daki gibi
    bool ok = box.enforceConstraintsStrict(s, part);
    if (!ok) {
        d.rejected++;
        if (undoValid) {
            if (part == BODY_RING) { if (auto* r = dynamic_cast<Ring*>(s)) r->setRadiusKeepingCenter(undoRadius); }
            else s->updateFromGrip(part, undoX, undoY, 0.0f, 0.0f);
        }
    }
    if (!box.consumeConstraintWarning().empty()) d.warnings++;
    return ok;
}

// Tüm eskizin anlık görüntüsü — "reddedilen kare hiçbir şeyi değiştirmemeli"
// invaryantını ölçmek için.
static std::vector<double> sketchSnapshot(ShapeBox& box) {
    std::vector<double> v;
    for (Shape* sh : box.shapes) {
        if (auto* l = dynamic_cast<Line*>(sh)) { v.push_back(l->x1); v.push_back(l->y1); v.push_back(l->x2); v.push_back(l->y2); }
        else if (auto* r = dynamic_cast<Ring*>(sh)) { v.push_back(r->x); v.push_back(r->y); v.push_back(r->radius); }
    }
    return v;
}
static double snapshotDiff(const std::vector<double>& a, const std::vector<double>& b) {
    if (a.size() != b.size()) return 1e9;
    double m = 0;
    for (size_t i = 0; i < a.size(); i++) m = std::fmax(m, std::fabs(a[i] - b[i]));
    return m;
}

// ─────────────────────────────────────────────────────────────────────────

// ═══════════════════════════════════════════════════════════════════════════
// SANAL KÖŞE (2026-11-04, teknik resim denemesi — Autodesk'in "kare flanş plakası"
// eğitimi uygulamada çizilirken bulundu). 100×100 kare, orijinde r25 daire, karenin
// sol üst köşesi orijine yatay/dikey 50 ölçüyle bağlı → her şey tam kısıtlı (yeşil).
// O köşe r6.25 yuvarlatılınca ÜÇ ölçü SESSİZCE siliniyordu (üst kenarın 100'ü ve
// köşenin 50/50'si), plaka eksik kısıtlı kalıyordu. Kullanıcı "sanal köşe noktası"
// yaklaşımını seçti: eski köşeye iki kenarın doğrultusunda kalan bir yardımcı nokta
// konur, ölçüler ona taşınır.
struct FlangeScene { Line *top, *right, *bottom, *left; Ring* bore; };

static FlangeScene buildDimensionedFlange(ShapeBox& box) {
    FlangeScene f;
    f.top    = box.create_line(-50,  50,  50,  50, 2.0f, 1, 1, 1);
    f.right  = box.create_line( 50,  50,  50, -50, 2.0f, 1, 1, 1);
    f.bottom = box.create_line( 50, -50, -50, -50, 2.0f, 1, 1, 1);
    f.left   = box.create_line(-50, -50, -50,  50, 2.0f, 1, 1, 1);
    box.linkCoincident(f.top, END_POINT, f.right, START_POINT);
    box.linkCoincident(f.right, END_POINT, f.bottom, START_POINT);
    box.linkCoincident(f.bottom, END_POINT, f.left, START_POINT);
    box.linkCoincident(f.left, END_POINT, f.top, START_POINT);
    box.addHorizontal(f.top); box.addHorizontal(f.bottom);
    box.addVertical(f.right); box.addVertical(f.left);
    box.addLength(f.top, 100.0f); box.addLength(f.right, 100.0f);
    f.bore = box.create_ring(0, 0, 25, 2.0f, 64, 1, 1, 1);
    box.addCoincidentToAxis(CMC_ORIGIN, f.bore, CENTER_POINT_RING);
    box.addRadius(f.bore, 25.0f);
    box.addDistance(f.left, END_POINT, f.bore, CENTER_POINT_RING, GC_DISTANCE_H, 50.0f, CMC_GRIP);
    box.addDistance(f.left, END_POINT, f.bore, CENTER_POINT_RING, GC_DISTANCE_V, 50.0f, CMC_GRIP);
    box.consumeConstraintWarning();
    box.pushState();
    return f;
}

static int countDims(ShapeBox& box, GeometricConstraintType t, float value) {
    int n = 0;
    for (const auto& gc : box.geometricConstraints)
        if (gc.type == t && std::fabs(gc.value - value) < 1e-4) n++;
    return n;
}

static Point* virtualCornerOf(ShapeBox& box) {
    for (Shape* s : box.shapes)
        if (auto* p = dynamic_cast<Point*>(s)) if (p->isConstruction) return p;
    return nullptr;
}

// KONTROL DENEYLERİ İÇİN: sanal köşeleri (ve onlara taşınmış ölçüleri) kaldırır —
// "yuvarlatma/pah köşe ölçülerini SİLİYORDU" eski durumunu yeniden kurar. Bazı testler
// "şu ölçü yokken sürükleme profili bozar" diye bir ölçünün GEREKLİLİĞİNİ kanıtlıyor;
// sanal köşe profili daha rijit yaptığı için o kanıt eski koşulda yapılmalı.
static void dropVirtualCorners(ShapeBox& box) {
    for (int i = (int)box.shapes.size() - 1; i >= 0; --i) {
        auto* p = dynamic_cast<Point*>(box.shapes[i]);
        if (!p || !p->isConstruction) continue;
        box.removeConstraintsFor(p);
        box.shapes.erase(box.shapes.begin() + i);
        delete p;
        box.size--;
    }
    box.pushState();
}

// GLESRenderer::processPendingUpdates'teki (pinCat != CMC_GRIP) dalının aynısını
// simüle eder: eksene pinliyse dik koordinatı 0'a projekte eder, strict enforce
// dener, başarısızsa sürükleme öncesi konuma geri alır. Native harness GLES_Renderer.cpp'yi
// derlemediğinden testlerin gerçek input-katmanı davranışını yakından taklit etmesi içindir.
static bool simulateGripDrag(ShapeBox& box, Shape* s, ShapeType part, float targetX, float targetY) {
    CoincidentMasterCategory pinCat = box.gripPinCategory(s, part);
    double origX = 0, origY = 0;
    box.getGripPosition(s, part, origX, origY);
    s->updateFromGrip(part, targetX, targetY, 0, 0);
    if (pinCat == CMC_AXIS_X || pinCat == CMC_AXIS_Y) {
        double gx, gy;
        box.getGripPosition(s, part, gx, gy);
        if (pinCat == CMC_AXIS_X) gy = 0.0f; else gx = 0.0f;
        s->updateFromGrip(part, gx, gy, 0, 0);
    }
    bool ok = box.enforceConstraintsStrict(s, part);
    if (!ok) s->updateFromGrip(part, origX, origY, 0, 0);
    return ok;
}

// KULLANICI SENARYOSU (2026-08-27, cihazda gerçek bir çizim denerken bulundu): üç çizgiyle
// bir üçgen (köşeler Çakışık), tabana Yatay, tabanla İKİ komşu kenar arasına 45°'şer açı.
// Kullanıcı: "üçgen rengi yeşil oldu (full constraint). üçgenin bir köşesindeki noktayı
// orijin ile çakışık yapmak istediğimde çakışık noktalar birbirlerinden koptu ve kısıt
// uyarısı verdi."
//
// İKİ ayrı kök neden vardı, ikisi de GC_ANGLE residual'ında:
//  (1) `free = pivot0 + lrot0 * dir` — `lrot0` (çözümün başındaki uzunluk) SABİT olduğu
//      için açı kısıtı, açıyla BİRLİKTE döndürülen çizginin UZUNLUĞUNU da donduruyordu:
//      1 DOF yerine 2 DOF harcıyordu. Bu üçgende matematiksel çözüm VARDIR (ikizkenar dik
//      üçgen: iki kenar da taban/√2) ama her kenarın boyu KENDİ açısı eklendiği ANDAKİ
//      değerinde donduğundan sistem çelişkili hale geliyordu. Uzunluk artık YUMUŞAK bir
//      tercih (kAngleLengthKeepWeight): karşılanabiliyorsa boy korunur, gerçek kısıtlamalar
//      aksini gerektiriyorsa geri çekilir — ve çelişki ölçümüne/DOF sayımına girmez.
//  (2) "pivot çözümün başındaki yerinde kalsın" satırı, pivot bir çakışıklık grubunun
//      üyesiyken de ekleniyordu (eskiden yalnızca grubun ÖTEKİ üyesi DONMUŞSA atlanıyordu).
//      Köşe orijine pinlenince tüm üçgenin ötelenmesi gerekiyor; bu satır ötelemeye direnip
//      en-küçük-kareler yarı yolda uzlaşıyor ve çakışık köşeler BİRBİRİNDEN KOPUYORDU.
//
// Ayrıca: (1) düzeltilmeden önce üçgen YANLIŞLIKLA "tam kısıtlı" (yeşil) görünüyordu —
// donan uzunluklar rank'i şişiriyordu. Doğrusu: taban uzunluğu verilmediği için ÖLÇEK hâlâ
// serbesttir, yani üçgen tam kısıtlı DEĞİLDİR.
// ─────────────────────────────────────────────────────────────────────────────
// Delikli flanş plaka senaryosu (2026-08-28) — GERÇEK bir parça çizilirken bulunan
// hata: `addCoincident`/`addCoincidentToAxis` çözücünün dönüşünü YOK SAYIP koşulsuz
// commit ediyordu. Tam kısıtlı bir parçada çakışıklık istenince çözücü sessizce bir
// "uzlaşı"ya düşüyordu: nokta hedefe hiç varmıyor, parçanın GERİ KALANI kayıyor
// (Sabit Nokta bile ihlal ediliyor), hiçbir uyarı çıkmıyor, şekil hâlâ yeşil kalıyordu.
// Artık ikisi de diğer TÜM kısıtlama tipleriyle aynı `solveAndCommitOrReject` desenini
// kullanıyor ve reddedilirse grup yapısı geri alınıyor.
// ─────────────────────────────────────────────────────────────────────────────

// Yuvarlatılmış köşeli, dört delikli, TAM kısıtlı bir plaka kurar.
struct FlangeFixture {
    Line *top = nullptr, *right = nullptr, *bottom = nullptr, *left = nullptr;
    std::vector<Arc*> arcs;
    Ring* holes[4] = {nullptr, nullptr, nullptr, nullptr};
};

static void buildFlange(ShapeBox& box, FlangeFixture& f) {
    box.create_rect(0, 0, 200, 120, 2.0f, 1, 1, 1);
    std::vector<Line*> e;
    for (auto* s : box.shapes) if (auto* l = dynamic_cast<Line*>(s)) e.push_back(l);
    f.top = e[0]; f.right = e[1]; f.bottom = e[2]; f.left = e[3];
    box.filletAt(f.top,    100, 120, f.right,  200,  60, 15.0f);
    box.filletAt(f.right,  200,  60, f.bottom, 100,   0, 15.0f);
    box.filletAt(f.bottom, 100,   0, f.left,     0,  60, 15.0f);
    box.filletAt(f.left,     0,  60, f.top,    100, 120, 15.0f);
    for (auto* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) f.arcs.push_back(a);

    f.holes[0] = box.create_ring( 40, 30, 10.0f, 2.0f, 64, 1, 1, 1);
    f.holes[1] = box.create_ring(160, 30, 12.0f, 2.0f, 64, 1, 1, 1);
    f.holes[2] = box.create_ring(160, 90,  9.0f, 2.0f, 64, 1, 1, 1);
    f.holes[3] = box.create_ring( 40, 90, 11.0f, 2.0f, 64, 1, 1, 1);
    for (int i = 0; i < 3; i++) box.addEqualRadius(f.holes[i], f.holes[i + 1]);
    box.addRadius(f.holes[0], 8.0f);
    float dH[4] = {25, 145, 145, 25}, dV[4] = {30, 30, 90, 90};
    for (int i = 0; i < 4; i++) {
        box.addDistance(f.holes[i], CENTER_POINT_RING, f.bottom, END_POINT, GC_DISTANCE_H, dH[i]);
        box.addDistance(f.holes[i], CENTER_POINT_RING, f.bottom, END_POINT, GC_DISTANCE_V, dV[i]);
    }
    for (size_t i = 0; i + 1 < f.arcs.size(); i++) box.addEqualRadius(f.arcs[i], f.arcs[i + 1]);
    box.addRadius(f.arcs[0], 15.0f);
    box.addLength(f.bottom, 170.0f);
    box.addLength(f.left, 90.0f);
    box.addFixedPoint(f.bottom, END_POINT, 15.0f, 0.0f);
    box.consumeConstraintWarning();
}

static bool allFullyConstrained(ShapeBox& box) {
    ConstraintSolver::updateFullyConstrainedFlags(&box);
    // Hangi şeklin serbest kaldığını da yazar: "tam kısıtlı olmalı" düşünce
    // hangi şekli kovalayacağını bilmek zaman kazandırıyor (2026-09-02).
    bool ok = true;
    int i = 0;
    for (auto* s : box.shapes) {
        if (!s->isFullyConstrained) {
            printf("  [ÖLÇÜM] serbest şekil #%d tip=%s\n", i,
                   dynamic_cast<Line*>(s) ? "Line" : dynamic_cast<Arc*>(s) ? "Arc" :
                   dynamic_cast<Ring*>(s) ? "Ring" : dynamic_cast<Point*>(s) ? "Point" : "?");
            ok = false;
        }
        i++;
    }
    return ok;
}

// Çakışık grupların ÜYELERİ gerçekten aynı yerde mi? (sessiz kopmanın ölçüsü)
static double worstCoincidentGap(ShapeBox& box) {
    double worst = 0.0;
    for (auto& g : box.coincidentGroups) {
        double x0 = 0, y0 = 0; bool first = true;   // double: float 60 birimde ~2e-6 yapay boşluk üretiyordu (2026-11-25)
        for (auto& m : g.members) {
            double gx, gy;
            if (!box.getGripPosition(m.first, m.second, gx, gy)) continue;
            if (first) { x0 = gx; y0 = gy; first = false; }
            else worst = std::fmax(worst, std::hypot(gx - x0, gy - y0));
        }
    }
    return worst;
}

// ─────────────────────────────────────────────────────────────────────────────
// Kayış/slot deliği senaryosu (2026-08-28) — iki daire + iki teğet çizgi, sonra Kırp.
// İKİ AYRI hata bulundu, ikisi de `Geometry.cpp`'deki kesişim matematiğinde:
//   1) Bir GC_TANGENT kısıtı çözücü tarafından TAM değil (~1e-4 birim hata) sağlanır;
//      çizgi çemberin kıl payı DIŞINDA kalınca det < 0 olup HİÇ kesişim bulunmuyordu.
//      Kırp kesecek sınır bulamayınca şeklin TAMAMINI siliyordu.
//   2) Kesişim tam bir segment UCUNA denk geldiğinde (çizgiler kırpıldıktan sonraki
//      tipik durum) t, 0'ın ya da 1'in kıl payı dışına düşüp eleniyordu. Ölçülen
//      gerçek örnek: simetrik iki daireden solda t = -1.6e-8 (segmentin ~1 MİKRON
//      dışında) → daire yok oluyor; sağda t = 0.99999994 → doğru çalışıyor. Davranış
//      tamamen yuvarlama şansına bağlıydı.
// ─────────────────────────────────────────────────────────────────────────────

struct SlotFixture { Ring *c1 = nullptr, *c2 = nullptr; Line *lt = nullptr, *lb = nullptr; };

static void buildSlot(ShapeBox& box, SlotFixture& s) {
    // Elle çizilmiş gibi düzensiz başlangıç; teğet çizgiler her iki değme noktasını da AŞIYOR.
    s.c1 = box.create_ring(  0,  0, 18.0f, 2.0f, 64, 1, 1, 1);
    s.c2 = box.create_ring( 62,  4, 22.0f, 2.0f, 64, 1, 1, 1);
    s.lt = box.create_line(-25, 19,  88, 23, 2.0f, 1, 1, 1);
    s.lb = box.create_line(-25,-19,  88,-19, 2.0f, 1, 1, 1);
    box.addTangent(s.lt, s.c1); box.addTangent(s.lt, s.c2);
    box.addTangent(s.lb, s.c1); box.addTangent(s.lb, s.c2);
    box.addEqualRadius(s.c1, s.c2);
    box.addHorizontal(s.lt); box.addHorizontal(s.lb);
    box.addRadius(s.c1, 20.0f);
    box.addDistance(s.c1, CENTER_POINT_RING, s.c2, CENTER_POINT_RING, GC_DISTANCE_H, 60.0f);
    box.addFixedPoint(s.c1, CENTER_POINT_RING, 0.0f, 0.0f);
    box.consumeConstraintWarning();
}

// ─────────────────────────────────────────────────────────────────────────────
// Kaburgalı köşebent senaryosu (2026-08-28) — AÇI kısıtlaması ağırlıklı tur.
// ÜÇ ayrı hata bulundu:
//  1) GC_ANGLE'ın "pivot yerinde kalsın" satırları SERT eklendiği için, pivot
//     PointOnShape ile bağlıyken global ÖTELEMEYİ yok ediyordu → parça konumu hâlâ
//     serbestken "tam kısıtlı" (yeşil) görünüyor VE meşru bir Sabit Nokta isteği
//     sahte çelişkiyle reddediliyordu (residual 5.073 = tam olarak istenen öteleme).
//  2) solveAndCommitOrReject TEK bir LM çağrısıyla yetiniyordu: büyük geometrik
//     değişim isteyen MEŞRU kısıtlamalar (ölçüldü: iki kaburgayı paralel yapmak,
//     8 geçişte tam çözülüyor) ilk geçiş residual'ı 4.795'te kaldığı için
//     reddediliyordu.
//  3) Reddedilen bir ölçü DÜZENLEMESİ eski ölçüyü YOK EDİYORDU: addLength/addRadius/
//     addDistance/addFixedPoint/addAngle önce mevcut kısıtlamayı siliyor, başarısızlıkta
//     yalnızca YENİ eklediğini geri alıyordu.
// ─────────────────────────────────────────────────────────────────────────────

struct BracketFixture { Line *base = nullptr, *wall = nullptr, *rib = nullptr; };

// Sabit Nokta HARİÇ kurar — konumu bilerek serbest bırakır.
static void buildBracket(ShapeBox& box, BracketFixture& f) {
    f.base = box.create_line(0, 0, 122,  4, 2.0f, 1, 1, 1);   // elle çizilmiş gibi düzensiz
    f.wall = box.create_line(0, 0,  -3, 88, 2.0f, 1, 1, 1);
    f.rib  = box.create_line(78, 2,   4, 57, 2.0f, 1, 1, 1);
    box.addCoincident(f.base, START_POINT, f.wall, START_POINT);
    box.addHorizontal(f.base);
    box.addVertical(f.wall);
    box.addPointOnShape(f.rib, START_POINT, f.base);
    box.addPointOnShape(f.rib, END_POINT,   f.wall);
    box.addAngle(f.base, f.rib, CMC_GRIP, 30.0f);
    box.addDistance(f.rib, START_POINT, f.base, START_POINT, GC_DISTANCE_H, 90.0f);
    box.addLength(f.base, 120.0f);
    box.addLength(f.wall, 90.0f);
    box.consumeConstraintWarning();
}

// İki çizgi arasındaki YÖNSÜZ açı (0..90) — testlerin okunabilirliği için.
static double undirectedAngle(Line* a, Line* b) {
    double da = std::atan2(a->y2 - a->y1, a->x2 - a->x1) * 180.0 / M_PI;
    double db = std::atan2(b->y2 - b->y1, b->x2 - b->x1) * 180.0 / M_PI;
    double d = std::fmod(std::fabs(da - db), 180.0);
    return d > 90.0 ? 180.0 - d : d;
}

// ─────────────────────────────────────────────────────────────────────────────
// Kullanıcının cihazdaki senaryosu (2026-08-28): yatay bir çizgi, ona PointOnShape
// ile bağlı İKİ açılı çizgi, biriyle 60° açı, ikisi birbirine Paralel. Bildirilen
// iki belirti: (1) yatay çizginin başlangıcını orijine çakıştırınca "kısıt hatası",
// (2) açılı çizgiyi kaydırınca çizginin BOYU değişiyor.
//
// İKİ ayrı kök neden:
//  A) Bir grip'i orijine/eksene/koordinata sabitlemek ASLINDA bir ÖTELEMEDİR, ama
//     çözücü yalnızca o ucu hedefe çeker; bağlı şeklin öteki uçları geride kalıp
//     geometriyi GERER. Ölçüldü: çizim orijinden ~216 birim uzaktayken yatay çizgi
//     150 → 338 birime uzuyor; ~721 birim ve ötesinde istek TÜMDEN reddediliyor.
//     Düzeltme: bağlı alt-graf önce RİJİT ötelenir (yalnızca başlangıç tahmini).
//  B) Çizgi uçlarının kendi doğrultusunda kayması serbest bir gauge'dır ve
//     kLineShrinkKeepWeight bilinçli olarak TEK YÖNLÜDÜR (yalnızca kısalmaya direnir),
//     yani UZAMA tarafı düzenlenmemişti. Düzeltme: uç başına, DECOUPLED, iki yönlü
//     kLineGaugeSlideWeight.
// ─────────────────────────────────────────────────────────────────────────────

struct AngledPairFixture { Line *h = nullptr, *a1 = nullptr, *a2 = nullptr; };

static void buildAngledPair(ShapeBox& box, AngledPairFixture& f, float ox, float oy) {
    f.h  = box.create_line(ox, oy, ox + 150, oy + 3, 2.0f, 1, 1, 1);
    box.addHorizontal(f.h);
    f.a1 = box.create_line(ox +  40, oy, ox +  75, oy + 55, 2.0f, 1, 1, 1);
    f.a2 = box.create_line(ox + 100, oy, ox + 130, oy + 48, 2.0f, 1, 1, 1);
    box.addPointOnShape(f.a1, START_POINT, f.h);
    box.addPointOnShape(f.a2, START_POINT, f.h);
    box.addAngle(f.h, f.a1, CMC_GRIP, 60.0f);
    box.addParallel(f.a1, f.a2);
    box.consumeConstraintWarning();
}

// 23. teknik resim (kavisli ayar kanalı): iç yay R30 + dış yay (eş merkezli), uçlarda R5 kapaklar.
// Kapak iç yaya DIŞTAN, dış yaya İÇTEN teğet. Eskiden yalnız dış teğet vardı: çözücü kapakları
// sıfıra büzüp iki yayı birleştiriyordu (sessizce kabul). Dış yarıçap ölçülmez, teğetlerden çıkar.
namespace {
struct CurvedSlot { Arc* outer; Arc* inner; Arc* cap1; Arc* cap2; Line* spine; };
CurvedSlot buildCurvedSlot(ShapeBox& box, bool dimsFirst) {
    auto mk = [&](float cx, float cy, float sx, float sy, float ex, float ey) {
        return box.create_arc(cx, cy, sx, sy, ex, ey, 2.0f, 1, 1, 1) ? (Arc*)box.shapes.back() : nullptr; };
    CurvedSlot k{};
    k.outer = mk(0.2f, -0.1f, 40.5f, 0.3f, 20.0f, 35.2f);
    k.inner = mk(0.2f, -0.1f, 29.8f, 0.2f, 14.6f, 25.7f);
    k.cap1  = mk(35.3f, 0.1f, 29.8f, 0.2f, 40.5f, 0.3f);
    k.cap2  = mk(17.3f, 30.6f, 20.0f, 35.2f, 14.6f, 25.7f);
    if (!k.outer || !k.inner || !k.cap1 || !k.cap2) return k;
    box.linkCoincident(k.cap1, END_POINT, k.outer, START_POINT); box.linkCoincident(k.outer, END_POINT, k.cap2, START_POINT);
    box.linkCoincident(k.cap2, END_POINT, k.inner, END_POINT);   box.linkCoincident(k.inner, START_POINT, k.cap1, START_POINT);
    check(box.addCoincidentToAxis(CMC_ORIGIN, k.inner, CENTER_POINT_ARC) &&
          box.addCoincident(k.outer, CENTER_POINT_ARC, k.inner, CENTER_POINT_ARC), "Eş merkez");
    auto dims = [&] {
        check(box.addRadius(k.cap1, 5.0f) && box.addRadius(k.inner, 30.0f) && box.addEqualRadius(k.cap1, k.cap2), "Ölçüler");
    };
    if (dimsFirst) dims();
    check(box.addTangent(k.cap1, k.outer) && box.addTangent(k.cap1, k.inner) &&
          box.addTangent(k.cap2, k.outer) && box.addTangent(k.cap2, k.inner), "Dört teğet");
    for (Arc* c : {k.cap1, k.cap2}) check(c->getRadius() > 3.0f, "Kapak çökmemeli");
    check(k.outer->getRadius() - k.inner->getRadius() > 6.0f, "İç ve dış yay birleşmemeli");
    if (!dimsFirst) dims();
    check(box.addCoincidentToAxis(CMC_AXIS_X, k.cap1, CENTER_POINT_ARC), "1. kapak X ekseninde");
    k.spine = box.create_line(0, 0, k.cap2->getCenterX(), k.cap2->getCenterY(), 1.0f, 0.7f, 0.7f, 0.7f);
    k.spine->isConstruction = true;
    check(box.addCoincident(k.spine, START_POINT, k.inner, CENTER_POINT_ARC) &&
          box.addCoincident(k.spine, END_POINT, k.cap2, CENTER_POINT_ARC), "Omurga");
    check(box.addAngleFromUser(k.spine, nullptr, CMC_AXIS_X, 60.0f), "60°");
    box.pushState();
    return k;
}
}  // namespace

// AŞAMA B adım 1 (2026-11-16) — ERİŞİM DIŞINA çekilen sürükleme RET / UYARI vermeden en yakın geçerli konuma oturur.
// KULLANICI SÖZLEŞMESİ (2026-11-14): karşılanamayan kare şekli parmağa EN YAKIN GEÇERLİ konuma oturtur; "Kısıtlamalar
// birbiriyle çelişiyor" yalnız sert kısıtlar gerçekten birlikte sağlanamıyorsa. Ölçüldü: iki katmanlı çözücüde 2. faz
// parmaktaki (geçersiz) noktadan başlıyor, erişim dışında ölü noktanın ötesindeki geçersiz bir durağan noktada kalıyor
// ya da tavana kadar salınıyordu — paket boyunca 16 kare ret, 13'ünde uyarı. Artık 2. faz oturmazsa
// aynı amaç KARE BAŞINDAN (geçerli nokta) "geçerli yol" kipinde çözülür; o da oturmazsa görülen en iyi geçerli
// iterasyon (en kötü ihtimalle kare başı) kabul edilir (DragSolver::solveFrame, 2. faz).
// Üç sahne (mevcut mekanizma testlerinin kurulumu): makas ayağı tam açıklığın (50) ötesine 75'e; kam itici mili
// stroğun (taban 23) ötesine; imkânsız yukarı çekiş (açı 60° + boy 60). HER KAREDE: ret yok, uyarı yok, sert kısıt
// artığı ≤ 1e-9, grip'in parmağa uzaklığı kare başındakinden büyük değil.
static double hardResidualMax(ShapeBox& box, Shape* anchor) {
    ConstraintSystem sys;
    ConstraintSolver::buildUnknownVector(&box, anchor, nullptr, false, NONE, sys);
    std::vector<double> F; std::vector<std::vector<Shape*>> deps; std::vector<char> soft;
    ConstraintSolver::evalResiduals(&box, sys, sys.x, F, &deps, &soft);
    double w = 0;
    for (size_t i = 0; i < F.size(); ++i) if (i >= soft.size() || !soft[i]) w = std::max(w, std::fabs(F[i]));
    return w;
}

// ARAYÜZ DÜZENEĞİ (2026-11-18): gerçek GLESRenderer (GL stub'lı) — dokunuş EKRAN pikseliyle handleTouch'a, işlem kare
// render()'ıyla (GL thread'inin işi: bekleyen şekil oluşturma, bekleyen kısıtlar). resetView: kamera (0,0), zoom 1;
// 1080 × 2000 dikey ekranda görünür genişlik 200 birim (5.4 px / birim; Çakışık toleransı 5 birim ≈ 27 px).
struct UiRig {
    GLESRenderer r;
    static constexpr int W = 1080, H = 2000;
    explicit UiRig(ShapeBox* b) : r(nullptr, b) { r.onSurfaceCreated(); r.onSurfaceChanged(W, H); r.resetView(); r.setReady(true); }
    static float sx(double wx) { return (float)((wx / 100.0 + 1.0) * 0.5 * W); }
    static float sy(double wy) { const double vh = 200.0 * H / W; return (float)((1.0 - wy / (vh / 2.0)) * 0.5 * H); }
    // ── Simetrik girdi (metamorfik test, 2026-11-27) ──
    // Dokunma float piksel → float dünya (GLESRenderer::screenToWorld) yolundan geçer; float ızgarası ekran merkezine
    // göre simetrik olmadığından w ile −w ~1e-5 farklı dünya değerine düşer. symInput açıkken her koordinat için
    // dünya karşılığı TAM negatifiyle eşlenebilen bir piksel çifti seçilir (|w|'den belirlenimci): ayna oturumları
    // bire bir aynalı girdi alır. Kamera resetView durumunda varsayılır (fuzz her eylemde resetView çağırır).
    bool symInput = false;
    static float s2wX(float p) { const float vw = 200.0f; return ((p / (float)W) * 2.0f - 1.0f) * (vw / 2.0f) / 1.0f + 0.0f; }
    static float s2wY(float p) { const float vh = 200.0f / ((float)W / (float)H); return (1.0f - (p / (float)H) * 2.0f) * (vh / 2.0f) / 1.0f + 0.0f; }
    // a = |w|; dönen: (+a için piksel, −a için piksel), dünya değerleri tam ters işaretli.
    static std::pair<float, float> symPair(double a, float (*fwd)(double), float (*inv)(float)) {
        const float p0 = fwd(a);
        for (int k = 0; k < 400; ++k) {
            const int step = (k + 1) / 2 * (k % 2 ? 1 : -1);
            float p = p0;
            for (int i = 0; i < std::abs(step); ++i) p = std::nextafter(p, step > 0 ? 1e9f : -1e9f);
            const float w = inv(p);
            float q = fwd(-(double)w);
            for (int j = 0; j < 8; ++j) q = std::nextafter(q, -1e9f);
            for (int j = 0; j < 17; ++j, q = std::nextafter(q, 1e9f)) if (inv(q) == -w) return {p, q};
        }
        return {p0, fwd(-a)};
    }
    static float symPx(double w, float (*fwd)(double), float (*inv)(float)) {
        auto pr = symPair(std::fabs(w), fwd, inv);
        return w >= 0 ? pr.first : pr.second;
    }
    void ev(int a, double wx, double wy) {
        if (symInput) { r.handleTouch(a, symPx(wx, sx, s2wX), symPx(wy, sy, s2wY)); return; }
        r.handleTouch(a, sx(wx), sy(wy));
    }
    void tap(double wx, double wy) { ev(0, wx, wy); ev(1, wx, wy); }
    void frame() { r.render(); }
};
static const char* arcProbeName(Shape* s, Shape* P, Shape* A, Shape* B, Shape* arc) {
    return s == P ? "P" : s == A ? "A" : s == B ? "B" : s == arc ? "YAY" : "?";
}
static Arc* lastArcOf(ShapeBox& box) { Arc* a = nullptr; for (Shape* sh : box.shapes) if (auto* x = dynamic_cast<Arc*>(sh)) a = x; return a; }
static Ring* lastRingOf(ShapeBox& box) { Ring* a = nullptr; for (Shape* sh : box.shapes) if (auto* x = dynamic_cast<Ring*>(sh)) a = x; return a; }
static bool jansenInter(double px, double py, double r1, double qx, double qy, double r2, int s, double& ox, double& oy) {
    const double dx = qx - px, dy = qy - py, dd = std::hypot(dx, dy), x = (dd * dd + r1 * r1 - r2 * r2) / (2 * dd), h2 = r1 * r1 - x * x;
    if (h2 < 0) return false;
    const double hh = std::sqrt(h2) * s;
    ox = px + (x * dx - hh * dy) / dd; oy = py + (x * dy + hh * dx) / dd; return true;
}

// ── Yuvarlat (Fillet) ───────────────────────────────────────────────────────
// İki çizgi arasındaki köşeye ikisine de teğet bir yay koyar, çizgileri teğet
// noktalarına kadar kırpar/uzatır. Dokunulan taraflar KALIR.
static Arc* findArc(ShapeBox& box) {
    for (auto* s : box.shapes) if (auto* a = dynamic_cast<Arc*>(s)) return a;
    return nullptr;
}

// ═══════════════════════════════════════════════════════════════════════════
// BÜYÜTÜLMÜŞ SENARYO: RAY ÜZERİNDE DURAN KAPALI PROFİL (2026-08-31)
//
// Gündemin "senaryoyu büyütmek" maddesi. Önceki senaryo burada bitiyordu:
// yatay ray → PointOnShape ile bağlı eğik çizgi → eklem kaydırma → 60° açı →
// üçüncü çizgi. Buradan devam: DÖRDÜNCÜ ELEMAN (üst çizgi) profili KAPATIYOR,
// üstüne ÖLÇÜLER biniyor, en sonda BEŞİNCİ ELEMAN (üç kenara teğet iç daire).
//
// Kurulan sahne — bir rayın üzerinde duran ikizkenar YAMUK:
//   h  : yatay ray (Horizontal)
//   l2 : sol bacak, alt ucu PointOnShape ile ray ÜZERİNDE, ray'la 60° açı
//   l3 : sağ bacak, aynısı
//   t  : üst çizgi (Horizontal), iki bacağın tepesine Coincident, uzunluk 100
// Toplam 4 şekil / 7 geometrik kısıt / 2 çakışıklık grubu.
//
// NEDEN DEĞERLİ: bu sahne tek bir bağlı bileşende PointOnShape + Coincident +
// Horizontal + Angle + Length'i BİR ARADA çalıştırıyor — proje boyunca bulunan
// hataların çoğu (60° menteşe dönmesi, çoklu-taşımaya sapma, artık-öteleme)
// tam olarak bu tür karışık bileşenlerde çıktı.
//
// ÖLÇÜLEN SERBESTLİK DERECESİ (sürpriz değil ama yazılı olsun): bacak BOYU
// kısıtsızdır, dolayısıyla profilin YÜKSEKLİĞİ serbest bir DOF'tur. Ray
// sabitlenmiş olsa bile üst çizgi yukarı çekilebilir — bu bir hata değil,
// eksik ölçüdür. Yüksekliği kilitlemek için bacağa Uzunluk ya da üst çizgiyle
// ray arasına Dikey Mesafe vermek gerekir (ikisi AYNI DOF'u tüketir; ikisini
// birden vermek gerçek bir çelişkidir — test_..._conflicting_height_... ).

struct RailProfile { Line *h, *l2, *l3, *t; };

// Sahneyi kurar. anchorRail=true ise ray Sabit Nokta ile yerine çivilenir.
static RailProfile buildRailProfile(ShapeBox& box, bool anchorRail) {
    RailProfile p;
    p.h  = box.create_line(0, 0, 300, 3, 2.0f, 1, 1, 1);
    box.addHorizontal(p.h);                                   box.consumeConstraintWarning();
    p.l2 = box.create_line(100, 80, 60, 2, 2.0f, 1, 1, 1);
    box.addPointOnShape(p.l2, END_POINT, p.h);                box.consumeConstraintWarning();
    p.l3 = box.create_line(200, 80, 240, 2, 2.0f, 1, 1, 1);
    box.addPointOnShape(p.l3, END_POINT, p.h);                box.consumeConstraintWarning();
    p.t  = box.create_line(100, 80, 200, 80, 2.0f, 1, 1, 1);
    box.linkCoincident(p.l2, START_POINT, p.t, START_POINT);  box.consumeConstraintWarning();
    box.linkCoincident(p.l3, START_POINT, p.t, END_POINT);    box.consumeConstraintWarning();
    box.addHorizontal(p.t);                                   box.consumeConstraintWarning();
    box.addAngle(p.h, p.l2, CMC_GRIP, 60.0f);                 box.consumeConstraintWarning();
    box.addAngle(p.h, p.l3, CMC_GRIP, 60.0f);                 box.consumeConstraintWarning();
    box.addLength(p.t, 100.0f);                               box.consumeConstraintWarning();
    if (anchorRail) { box.addFixedPoint(p.h, START_POINT, 0.0f, 1.5f); box.consumeConstraintWarning(); }
    return p;
}

// İki çizginin yön vektörleri arasındaki açı (derece). NOT: addAngle(h,l2,60)
// verildiğinde bu ölçüm 120° okur — çizgilerin ÇİZİLİŞ yönleri zıt olduğu için.
// İç açı 60°'dir; kısıtlamanın residual'ı yönlü/işaretli olduğundan bu beklenen
// karşılıktır (bkz. AngleConstraint).
static double dirAngleDeg(Line* a, Line* b) {
    double ax = a->x2 - a->x1, ay = a->y2 - a->y1;
    double bx = b->x2 - b->x1, by = b->y2 - b->y1;
    double c = (ax*bx + ay*by) / (std::hypot(ax, ay) * std::hypot(bx, by));
    if (c > 1) c = 1; if (c < -1) c = -1;
    return std::acos(c) * 180.0 / M_PI;
}

// Profilin BÜTÜN invaryantları tek yerde — her sürükleme/ölçü adımından sonra
// aynı kontrol koşulsun diye.
// ÖLÇÜLEN SAPMA — toleransların GEREKÇESİ: sürükleme sırasında rayın yatayIığı
// bir miktar SÜRÜKLENİR (300 birimlik ray üzerinde eğim ≤ 0.11, yani ≤ 0.02°).
// Sebebi bilinen ve belgelenmiş: her dokunma karesi TEK bir LM çağrısı koşturur,
// büyük/bağlı bileşende bu tam yakınsamayabilir; sonraki kare zaten hafif sapmış
// durumdan başlar. ÖNEMLİ: sapma BİRİKMİYOR — bkz.
// test_rail_horizontality_drift_stays_bounded_across_repeated_drags.
static void checkProfileIntact(ShapeBox& box, RailProfile& p, double topLen, const char* tag) {
    std::string s(tag);
    check(approx(p.h->y1, p.h->y2, 0.15), s + ": ray yatay kalmalı");
    check(approx(p.t->y1, p.t->y2, 0.15), s + ": üst çizgi yatay kalmalı");
    check(approx(dirAngleDeg(p.h, p.l2), 120.0, 0.15), s + ": sol bacak açısı korunmalı");
    check(approx(dirAngleDeg(p.h, p.l3),  60.0, 0.15), s + ": sağ bacak açısı korunmalı");
    check(approx(lineLen(p.t), topLen, 0.15), s + ": üst uzunluk ölçüsü korunmalı");
    check(std::hypot(p.l2->x1 - p.t->x1, p.l2->y1 - p.t->y1) < 0.15, s + ": sol tepe eklemi kopmamalı");
    check(std::hypot(p.l3->x1 - p.t->x2, p.l3->y1 - p.t->y2) < 0.15, s + ": sağ tepe eklemi kopmamalı");
    check(perpDist(p.l2->x2, p.l2->y2, p.h) < 0.15, s + ": sol eklem RAYDAN kopmamalı");
    check(perpDist(p.l3->x2, p.l3->y2, p.h) < 0.15, s + ": sağ eklem RAYDAN kopmamalı");
}

// ═══════════════════════════════════════════════════════════════════════════
// SİMETRİ KISITLAMASI (GC_SYMMETRIC, 2026-08-31)
//
// Kullanıcı isteği: "bir çizginin iki noktasını, daha sonra da bir çizgi ya da
// eksen seçtiğimde bu iki nokta o çizgiye eşit uzaklıkta yapılandırılmalı."
//
// UYGULANAN ANLAM — TAM AYNA SİMETRİSİ, İKİ DENKLEM:
//   (1) iki noktanın ORTASI eksenin ÜZERİNDE   → eksene eşit ve ZIT uzaklık
//   (2) [P1P2] eksene DİK
// Yalnızca (1) ("eksene eşit uzaklık") tek denklem olurdu ve noktaların eksen
// BOYUNCA bağımsızca kaymasına izin verirdi — o simetri değildir. Her CAD
// programındaki "Symmetric" kısıtı da bu iki denklemdir.
//
// AYNALA'DAN FARKI: Aynala bir ANLIK GÖRÜNTÜ kopyası üretir; bu ise CANLI bir
// kısıtlamadır — biri sürüklenince öteki aynada takip eder (bkz. son test).

// Bir noktanın çizgiye İŞARETLİ dik uzaklığı (işaret = hangi tarafta).
static double signedPerpDist(double px, double py, Line* l) {
    double dx = l->x2 - l->x1, dy = l->y2 - l->y1, ll = std::hypot(dx, dy);
    return (px - l->x1) * (-dy / ll) + (py - l->y1) * (dx / ll);
}

// ═══════════════════════════════════════════════════════════════════════════
// SENARYO, SON HALKA: AYNALANMIŞ PROFİL + SİMETRİ KISITI (2026-08-31)
//
// Kullanıcı isteği: "senaryoyu büyütelim, profili aynala ve simetri kısıtıyla
// birleştir." Bu, Aynala ile yeni Simetri kısıtını İLK KEZ aynı sahnede buluşturuyor
// ve projenin iki ayrı bulgusunu kapatıyor:
//   - Aynala tek başına ANLIK GÖRÜNTÜ kopyasıdır (test_mirror_is_snapshot_not_live_symmetry)
//   - Simetri kısıtı CANLIdır — üstüne konunca kopya orijinali TAKİP ETMEYE başlar
//
// Sahne (8 şekil / 16 geometrik kısıt / 4 çakışıklık grubu, TEK bağlı bileşen):
//   ray + özgün yamuk (l2/l3/t) + çivili dikey aynalama ekseni (ax)
//   + aynalanmış kopya (c2/c3/ct), kopyanın TOPOLOJİSİ elle kuruluyor
//     (köşeler çakışık, bacaklar rayda) ve şekli 4 SİMETRİ kısıtı SÜRÜYOR.
//
// TASARIM KARARI (ölçülerek seçildi): kopyaya KENDİ ölçüleri (açı/uzunluk)
// VERİLMEZ — onları simetri sürer. Kopyaya kendi ölçüleri de verilirse sistem
// aşırı kısıtlı olur ve simetrilerin bir kısmı reddedilir; bkz.
// test_redimensioning_the_mirrored_copy_conflicts_with_symmetry.

struct MirroredProfile { Line *h, *l2, *l3, *t, *ax, *c2, *c3, *ct; };

static MirroredProfile buildMirroredSymmetricProfile(ShapeBox& box) {
    MirroredProfile s;
    // ── Özgün profil (ray 400 birim: aynalanmış kopyaya da yer var) ──────────
    s.h  = box.create_line(0, 0, 400, 3, 2.0f, 1, 1, 1);
    box.addHorizontal(s.h);                                    box.consumeConstraintWarning();
    s.l2 = box.create_line(100, 80, 60, 2, 2.0f, 1, 1, 1);
    box.addPointOnShape(s.l2, END_POINT, s.h);                 box.consumeConstraintWarning();
    s.l3 = box.create_line(200, 80, 240, 2, 2.0f, 1, 1, 1);
    box.addPointOnShape(s.l3, END_POINT, s.h);                 box.consumeConstraintWarning();
    s.t  = box.create_line(100, 80, 200, 80, 2.0f, 1, 1, 1);
    box.linkCoincident(s.l2, START_POINT, s.t, START_POINT);   box.consumeConstraintWarning();
    box.linkCoincident(s.l3, START_POINT, s.t, END_POINT);     box.consumeConstraintWarning();
    box.addHorizontal(s.t);                                    box.consumeConstraintWarning();
    box.addAngle(s.h, s.l2, CMC_GRIP, 60.0f);                  box.consumeConstraintWarning();
    box.addAngle(s.h, s.l3, CMC_GRIP, 60.0f);                  box.consumeConstraintWarning();
    box.addLength(s.t, 100.0f);                                box.consumeConstraintWarning();
    box.addFixedPoint(s.h, START_POINT, 0.0f, 1.5f);           box.consumeConstraintWarning();

    // ── Aynalama ekseni: dikey ve ÇİVİLİ (serbest bırakılırsa kendisi de bir
    //    DOF olurdu — bkz. test_symmetric_free_axis_is_itself_a_degree_of_freedom)
    s.ax = box.create_line(300, -20, 300, 140, 2.0f, 1, 1, 1);
    box.addVertical(s.ax);                                     box.consumeConstraintWarning();
    box.addFixedPoint(s.ax, START_POINT, 300, -20);            box.consumeConstraintWarning();

    // ── Profili aynala (RAY ortak kalır, yalnızca üç şekil kopyalanır) ───────
    box.mirrorAt(s.l2, s.ax, CMC_GRIP); s.c2 = dynamic_cast<Line*>(box.shapes.back());
    box.mirrorAt(s.l3, s.ax, CMC_GRIP); s.c3 = dynamic_cast<Line*>(box.shapes.back());
    box.mirrorAt(s.t,  s.ax, CMC_GRIP); s.ct = dynamic_cast<Line*>(box.shapes.back());

    // ── Kopyanın TOPOLOJİSİ (şekli değil): köşeler kapalı, bacaklar rayda ────
    box.linkCoincident(s.c2, START_POINT, s.ct, START_POINT);  box.consumeConstraintWarning();
    box.linkCoincident(s.c3, START_POINT, s.ct, END_POINT);    box.consumeConstraintWarning();
    box.addPointOnShape(s.c2, END_POINT, s.h);                 box.consumeConstraintWarning();
    box.addPointOnShape(s.c3, END_POINT, s.h);                 box.consumeConstraintWarning();

    // ── Kopyanın ŞEKLİNİ süren simetri kısıtları ────────────────────────────
    // 2026-11-05'ten beri (kullanıcı kararı) Aynala bunları KENDİSİ kuruyor: üç
    // kopyanın her iki ucu → ALTI simetri. Eskiden burada elle dört tane kuruluyordu
    // (t/ct çifti köşeler üzerinden dolaylı izliyordu); tekrar eklemek artık no-op.
    return s;
}

// Dört karşılık gelen nokta çiftinin eksene göre aynada olup olmadığını ölçer:
// işaretli uzaklıkların TOPLAMI 0 (eşit ve zıt) ve y'ler eşit olmalı.
static double mirroredProfileSymmetryError(MirroredProfile& s) {
    double worst = 0.0;
    auto pairErr = [&](float x1, float y1, float x2, float y2) {
        worst = std::fmax(worst, std::fabs(signedPerpDist(x1, y1, s.ax) + signedPerpDist(x2, y2, s.ax)));
        worst = std::fmax(worst, std::fabs(y1 - y2));
    };
    pairErr(s.l2->x1, s.l2->y1, s.c2->x1, s.c2->y1);
    pairErr(s.l2->x2, s.l2->y2, s.c2->x2, s.c2->y2);
    pairErr(s.l3->x1, s.l3->y1, s.c3->x1, s.c3->y1);
    pairErr(s.l3->x2, s.l3->y2, s.c3->x2, s.c3->y2);
    return worst;
}

// Kopyanın kendi bütünlüğü: köşeleri kapalı mı, bacakları rayda mı?
static void checkMirroredCopyIntact(MirroredProfile& s, const char* tag) {
    std::string n(tag);
    check(std::hypot(s.c2->x1 - s.ct->x1, s.c2->y1 - s.ct->y1) < 0.1, n + ": kopyanın sol tepe eklemi kapalı");
    check(std::hypot(s.c3->x1 - s.ct->x2, s.c3->y1 - s.ct->y2) < 0.1, n + ": kopyanın sağ tepe eklemi kapalı");
    check(std::fabs(perpDist(s.c2->x2, s.c2->y2, s.h)) < 0.1, n + ": kopyanın sol bacağı rayda");
    check(std::fabs(perpDist(s.c3->x2, s.c3->y2, s.h)) < 0.1, n + ": kopyanın sağ bacağı rayda");
}

// ═══════════════════════════════════════════════════════════════════════════
// ALTIGEN + ÖLÇÜ (2026-09-01, kullanıcı cihazda bildirdi)
//
// Kullanıcı iki senaryo denedi:
//   (1) Altıgenin merkezini orijine çakışık yaptı, üst kenarın sağındaki noktadan
//       alt kenarın sağındakine 26.8 DİKEY MESAFE verdi. *"Altıgenin dairesinden
//       tutup sürüklediğimde altıgen büyüdü, verdiğim ölçü anlamsız bir hale geldi."*
//   (2) Aynı sahnede ÖNCE üst/alt kenarlara Yatay kısıtı, SONRA aynı 26.8 ölçüsü.
//       *"Şekil tamamen yeşil oldu ve taşımaya çalıştığımda artık taşınmadı."*
//
// (1) HATA DEĞİL — EKSİK KISITLI ESKİZ. Çokgenin serbestliği (bkz. "ÇOKGEN artık
// KISITLI BİR BÜTÜN") cx, cy, yarıçap ve DÖNME'dir. Merkez orijine çakışınca cx/cy
// gider, geriye yarıçap + DÖNME kalır. İki köşe arasındaki DİKEY mesafe dönmeye
// bağlıdır: Δy = 2·r·|sin(60°+θ)|. Yani θ serbestken 26.8'i sağlayan SONSUZ ÇOK
// (r, θ) çifti vardır ve çözücü sürüklemede bunlardan birine gider. ÖLÇÜLDÜ:
// daire sürüklenince r 15.6 → 63.5 (4×) çıkıyor AMA ölçü 26.816'da duruyor —
// yani ölçü İHLAL EDİLMİYOR, sadece "altıgenin yüksekliği" anlamını yitiriyor.
// Uygulama bunu ZATEN bildiriyor: sahne tam kısıtlı işaretlenmiyor (yeşil DEĞİL).
// Kullanıcının (2)'de yaptığı ekleme (Yatay ile dönmeyi kilitlemek) DOĞRU çözümdür.
//
// (2)'de ise GERÇEK BİR HATA vardı: sahne tam kısıtlı (yeşil) işaretleniyordu ama
// ölçü OTURMUYORDU — istenen 26.8'e karşılık gerçek mesafe 27.10 (%1.1 sapma).
// Kök neden `solveAndCommitOrReject`'teki ERKEN ÇIKIŞ: ilk LM çağrısı çelişki
// eşiğinin (1.0) altına inince yakınsama TAMAMLANMADAN kabul ediliyordu. Çokgen
// gibi büyük bağlı bileşenlerde tek çağrı yetmiyor. Erken çıkış kaldırıldı.

// Kullanıcının sahnesi: düzgün altıgen + merkezi orijine çakışık.
// Üst ve alt YATAY kenarların indekslerini de döndürür.
struct HexScene { Ring* circle; Line* top; Line* bottom; ShapeType topGrip, botGrip; };

static HexScene buildHexPinnedAtOrigin(ShapeBox& box) {
    HexScene h{};
    box.create_polygon(0, 0, 100, 6, 2.0f, 1, 1, 1);
    box.consumeConstraintWarning();
    h.circle = dynamic_cast<Ring*>(box.shapes[6]);
    box.addCoincidentToAxis(CMC_ORIGIN, h.circle, CENTER_POINT_RING);
    box.consumeConstraintWarning();
    // create_polygon köşeleri 0°'den başlatıyor → 1. kenar üstte, 4. kenar altta yatay.
    h.top    = dynamic_cast<Line*>(box.shapes[1]);
    h.bottom = dynamic_cast<Line*>(box.shapes[4]);
    h.topGrip = (h.top->x1    > h.top->x2)    ? START_POINT : END_POINT;   // SAĞDAKİ uç
    h.botGrip = (h.bottom->x1 > h.bottom->x2) ? START_POINT : END_POINT;
    return h;
}

static double hexMeasuredV(HexScene& h) {
    double ty = (h.topGrip == START_POINT) ? h.top->y1    : h.top->y2;
    double by = (h.botGrip == START_POINT) ? h.bottom->y1 : h.bottom->y2;
    return std::fabs(ty - by);
}

// ═══════════════════════════════════════════════════════════════════════════
// TAM KISITLI ŞEKİL SÜRÜKLEMEDE KIPIRDAMAMALI (2026-09-01, kullanıcı cihazda ölçtü)
//
// Kullanıcı: *"Kısıtlı şekli sürüklemeye çalıştığımda hafif bir kıpırdama oluyor, bu da
// konumları bir miktar saptırıyor. ... Seç modunda köşedeki bir noktanın koordinatına
// baktım, sonra şekli sürüklemeye çalıştım, hafif bir kıpırtı oldu. Aynı noktanın
// koordinatına tekrar baktım, koordinat 0.02 birim değişmişti."*
//
// Sebep: her sürükleme karesi ÖNCE geometriyi bozup SONRA en-küçük-kareler ile geri
// çekiyordu. Dönüş TAM değil, çelişki eşiği kadar yaklaşıktı ve kare kare BİRİKİYORDU.
// Düzeltme `enforceConstraintsStrict` başında: tam kısıtlı şeklin karesi HİÇ
// ÇÖZÜLMEDEN reddediliyor, çağıran taraf sürüklenen şeklin kendi değişimini geri alıyor.

// Kullanıcının cihazda kurduğu sahnenin BİREBİR aynısı.
static HexScene buildUserFullyConstrainedHex(ShapeBox& box) {
    HexScene h = buildHexPinnedAtOrigin(box);
    check(box.addHorizontal(h.top),    "Üst kenara Yatay");    box.consumeConstraintWarning();
    check(box.addHorizontal(h.bottom), "Alt kenara Yatay");    box.consumeConstraintWarning();
    // Üst kenarın İKİ UCU Y eksenine göre simetrik
    check(box.addSymmetric(h.top, START_POINT, h.top, END_POINT, nullptr, CMC_AXIS_Y),
          "Üst kenarın uçları Y eksenine göre simetrik yapılabilmeli");
    box.consumeConstraintWarning();
    // İki yatay kenarın BİTİŞ noktaları arasına 26.8 dikey mesafe
    check(box.addDistance(h.top, END_POINT, h.bottom, END_POINT, GC_DISTANCE_V, 26.8f, CMC_GRIP),
          "Dikey mesafe ölçüsü verilebilmeli");
    box.consumeConstraintWarning();
    box.pushState();
    return h;
}

// ═══════════════════════════════════════════════════════════════════════════
// KISITLAMA LİSTESİ PANELİ — model katmanı (2026-09-01, kullanıcı isteği)
//
// Kullanıcı: *"Verdiğim her ölçüyü ayrı ayrı gizleyebilmek için FreeCAD'teki gibi
// kısıtlamaların liste halinde ayrıca gösterildiği bir panel olsa ve o panelde ilgili
// kısıt/ölçü için tik atıp göster/gizle yapabilsek."*
//
// UI Android tarafında (test paketi orayı kapsamıyor) ama MODEL katmanı — satır
// metinleri, gizleme, silme, seçme — saf ShapeBox işi ve BURADA test ediliyor.
// Satır biçimi: kind|index|iconKey|label|hidden   (bkz. ConstraintList.h)

static std::vector<std::string> clSplitLines(const std::string& raw) {
    std::vector<std::string> out;
    std::string cur;
    for (char c : raw) {
        if (c == '\n') { if (!cur.empty()) out.push_back(cur); cur.clear(); }
        else cur += c;
    }
    if (!cur.empty()) out.push_back(cur);
    return out;
}
static bool clContains(const std::string& hay, const std::string& needle) {
    return hay.find(needle) != std::string::npos;
}

// --- Kırpılmış slotun eksene çakışıklığı: ÇÖKME KORUMASI --------------------
// Yayın çözücüde AÇI kanalı yok (yalnız cx,cy,r). Uçları çizgilere çakışık olan
// kırpılmış bir slot DÖNDÜRÜLEMİYOR; çözücü ulaşabildiği tek çözüm olarak slotu
// ÇÖKERTİYORDU (ölçülen: merkez arası 180 → 1.74, ekranda tek çizgi görünüyordu).
// Koruma: böyle bir sonuç REDDEDİLİR ve geometri geri yüklenir.
struct SlotRig { Arc* a1; Arc* a2; Line* top; Line* bot; };
static SlotRig buildTrimmedSlot(ShapeBox& box, double tiltDeg, double r, double L,
                                bool dimensioned = true) {
    const double th = tiltDeg * M_PI / 180.0;
    const double ux = std::cos(th), uy = std::sin(th), nx = -uy, ny = ux;
    const double c1x = 0, c1y = 40, c2x = c1x + L * ux, c2y = c1y + L * uy;
    auto* a1 = box.create_arc((float)c1x, (float)c1y,
        (float)(c1x + nx * r), (float)(c1y + ny * r),
        (float)(c1x - nx * r), (float)(c1y - ny * r), 2.0f, 1, 1, 1);
    auto* a2 = box.create_arc((float)c2x, (float)c2y,
        (float)(c2x - nx * r), (float)(c2y - ny * r),
        (float)(c2x + nx * r), (float)(c2y + ny * r), 2.0f, 1, 1, 1);
    auto* top = box.create_line((float)(c1x + nx * r), (float)(c1y + ny * r),
                                (float)(c2x + nx * r), (float)(c2y + ny * r), 2.0f, 1, 1, 1);
    auto* bot = box.create_line((float)(c1x - nx * r), (float)(c1y - ny * r),
                                (float)(c2x - nx * r), (float)(c2y - ny * r), 2.0f, 1, 1, 1);
    box.linkCoincident(a1, START_POINT, top, START_POINT);
    box.linkCoincident(a2, END_POINT,   top, END_POINT);
    box.linkCoincident(a1, END_POINT,   bot, START_POINT);
    box.linkCoincident(a2, START_POINT, bot, END_POINT);
    box.addTangent(a1, top); box.addTangent(a1, bot);
    box.addTangent(a2, top); box.addTangent(a2, bot);
    if (dimensioned) {                 // ÖLÇÜSÜZ hâl AYRI bir çökme yolu üretiyor
        box.addRadius(a1, (float)r);
        box.addEqualRadius(a1, a2);
    }
    box.consumeConstraintWarning();
    return {a1, a2, top, bot};
}
static double slotSpan(const SlotRig& s) {
    return std::hypot(s.a2->getCenterX() - s.a1->getCenterX(),
                      s.a2->getCenterY() - s.a1->getCenterY());
}

// ── İKİ UCU DA BAĞLI YAY: donmuş SÜPÜRME yazılmamış bir kısıtlamadır ────────
//
// Kullanıcı bildirimi (2026-09-04, `mod95_2685_943` dosyası): *"altıgenin üst ve alt
// yatay kenarları ile kesişen dairelerin kesişim noktalarını kontrol ettiğimde
// Y:13.423 ve Y:-13.423 olduğunu gördüm. Oysa ki dikey yüksekliği 26.85 yapmıştım...
// Bu binde ikilik sapma neden oluyor?"*
//
// KÖK NEDEN: yayın süpürme açısı çözücü için DONUKTU. Merkezi çakışıklıkla, yarıçapı
// ölçüyle belirlenmiş bir yayda geriye TEK serbestlik (başlangıç açısı) kalır; ama
// iki ucu da birer çizgiye bağlıysa İKİ denklem vardır. Yay başına BİR FAZLA denklem
// → sistemin ÇÖZÜMÜ YOKTUR. Çözücü artığı platoya oturtup farkı TÜM kısıtlamalara
// serpiştiriyordu (ölçüldü: yükseklik 26.848571, "yatay" kenarın eğimi 4.5e-04,
// yarıçap 5.675821) ve hiçbir uyarı çıkmıyordu.
//
// Aşağıdaki düzenek aynı fazlalığı EN KÜÇÜK hâliyle kurar: merkezi sabitlenmiş,
// yarıçapı ölçülü, iki ucu iki ayrı yatay çizgiye bağlı TEK bir yay. Ölçü
// değiştirildiğinde yayın süpürmesi DEĞİŞMEK ZORUNDADIR.
struct PinnedArcRig { Line* top; Line* bot; Arc* arc; };

static PinnedArcRig buildArcPinnedBetweenTwoLines(ShapeBox& box) {
    PinnedArcRig r{};
    r.top = box.create_line(-30, 10, 30, 10, 2.0f, 1, 1, 1);
    r.bot = box.create_line(-30, -10, 30, -10, 2.0f, 1, 1, 1);
    box.addHorizontal(r.top);
    box.addHorizontal(r.bot);
    box.addDistance(r.top, START_POINT, nullptr, NONE, GC_DISTANCE_V, 10.0f, CMC_AXIS_X);
    box.addDistance(r.bot, START_POINT, nullptr, NONE, GC_DISTANCE_V, 10.0f, CMC_AXIS_X);

    // r = 12 > 10 olduğu için yay iki çizgiyi de gerçekten KESER.
    const double dx = std::sqrt(12.0*12.0 - 10.0*10.0);
    r.arc = box.create_arc(0, 0, (float)dx, 10.0f, (float)dx, -10.0f, 2.0f, 1, 1, 1);
    box.addFixedPoint(r.arc, CENTER_POINT_ARC, 0.0f, 0.0f);
    box.addRadius(r.arc, 12.0f);
    box.addPointOnShape(r.arc, START_POINT, r.top);
    box.addPointOnShape(r.arc, END_POINT,   r.bot);
    box.consumeConstraintWarning();
    return r;
}


// ─────────────────────────────────────────────────────────────────────────────
// TAM KISITLI BİR GÖVDEYE ÇİZGİ TEĞET EDİLEMİYORDU (2026-09-04, kullanıcı bildirimi:
// *"sample_3 isimli projedeki çizgiyi dairelere teğet yapamıyorum"*)
//
// Sahne cihazdan çekildi (/sdcard/sample_3.json): eş merkezli üç daire orijine pinli,
// iki yanda ikişer daire X eksenine pinli, hepsinin yarıçapı ÖLÇÜLÜ, aralarında yatay
// mesafe + eş yarıçap var — yani HER DAİRENİN serbest kanal sayısı SIFIR. Serbest olan
// tek şey kullanıcının çizdiği çizgi.
//
// addTangent'in BİRİNCİ denemesi çizgiyi tümüyle donduruyor; bu sahnede o donma
// sistemde HİÇ bilinmeyen bırakmıyor, 17.96 birimlik teğetlik açığı kapanamıyor ve
// istek "başka kısıtlamalarla çelişiyor" diye reddediliyordu. Oysa çelişki YOK: çizgi
// serbest bırakıldığında (İKİNCİ deneme) çözüm tam oturuyor ve daireler kılını
// kıpırdatmıyor. Eskiden ikinci deneme yalnızca "çözüldü ama şekil uçtu/bindi"
// durumunda koşuyordu; artık birinci denemenin REDDİ de onu tetikliyor.
// ─────────────────────────────────────────────────────────────────────────────
static ShapeBox* buildSample3(Ring*& big, Ring*& leftBig, Ring*& rightBig, Line*& diag) {
    ShapeBox* box = new ShapeBox();
    Ring* c0 = box->create_ring(0.0f,   0.0f, 15.0f,  1.0f, 64, 0.7f, 0.7f, 0.7f);
    Ring* c1 = box->create_ring(0.0f,   0.0f, 22.5f,  1.0f, 64, 0.7f, 0.7f, 0.7f);
    Ring* c2 = box->create_ring(45.0f,  0.0f, 7.5f,   1.0f, 64, 0.7f, 0.7f, 0.7f);
    Ring* c3 = box->create_ring(45.0f,  0.0f, 20.0f,  1.0f, 64, 0.7f, 0.7f, 0.7f);
    Ring* c4 = box->create_ring(-45.0f, 0.0f, 7.5f,   1.0f, 64, 0.7f, 0.7f, 0.7f);
    Ring* c5 = box->create_ring(-45.0f, 0.0f, 20.0f,  1.0f, 64, 0.7f, 0.7f, 0.7f);
    Ring* c6 = box->create_ring(0.0f,   0.0f, 38.0f,  1.0f, 64, 0.7f, 0.7f, 0.7f);
    // Kullanıcının çizdiği, gövdenin DIŞINDA duran eğik çizgi (autosave koordinatları).
    Line* l  = box->create_line(-85.3007f, 6.5011f, 35.1755f, -114.8734f, 1.0f, 0.7f, 0.7f, 0.7f);

    box->addCoincident(c0, CENTER_POINT_RING, c1, CENTER_POINT_RING);
    box->addCoincident(c0, CENTER_POINT_RING, c6, CENTER_POINT_RING);
    box->addCoincidentToAxis(CMC_ORIGIN, c0, CENTER_POINT_RING);
    box->addCoincident(c2, CENTER_POINT_RING, c3, CENTER_POINT_RING);
    box->addCoincidentToAxis(CMC_AXIS_X, c2, CENTER_POINT_RING);
    box->addCoincident(c5, CENTER_POINT_RING, c4, CENTER_POINT_RING);
    box->addCoincidentToAxis(CMC_AXIS_X, c5, CENTER_POINT_RING);
    box->addRadius(c0, 15.0f);
    box->addRadius(c1, 22.5f);
    box->addRadius(c2, 7.5f);
    box->addRadius(c3, 20.0f);
    box->addRadius(c6, 38.0f);
    box->addDistance(c1, CENTER_POINT_RING, c2, CENTER_POINT_RING, GC_DISTANCE_H, 45.0f);
    box->addDistance(c1, CENTER_POINT_RING, c5, CENTER_POINT_RING, GC_DISTANCE_H, 45.0f);
    box->addEqualRadius(c2, c4);
    box->addEqualRadius(c3, c5);
    box->consumeConstraintWarning();

    big = c6; leftBig = c5; rightBig = c3; diag = l;
    return box;
}

// ---- test kaydı (runner main.cpp'de) ----
struct RegisteredTest { void (*fn)(); const char* name; };
extern std::vector<RegisteredTest> g_tests;   // tanım: main.cpp
#define RUN(t) g_tests.push_back({t, #t})

void register_mechanisms();
void register_draw_primitives();
void register_trim_extend();
void register_fillet_chamfer();
void register_copy_tools();
void register_symmetry();
void register_rail_profile();
void register_part_drawings();
void register_selection_snap();
void register_dimensions_angles();
void register_constraints();
void register_drag_solver();
void register_misc();
void register_ui_modes();
void register_fuzz_ui();
void register_replay();
void register_plateau();
void register_dxf();
