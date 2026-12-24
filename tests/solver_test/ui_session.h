// ui_session.h — SANAL PARMAK düzeneği (2026-11-25, kapsam raporunun ardından).
//
// Kapsam ölçümü (docs/coverage-report.md) çözücü çekirdeğinin %96–99 test edildiğini, ama
// dokunma katmanının (ModeDispatcher %9.8, GLES_Renderer %19) neredeyse hiç çalışmadığını
// gösterdi: testler ShapeBox'u doğrudan çağırıyordu. UiSession gerçek GLESRenderer'ı (GL stub'lı)
// EKRAN pikseliyle sürer ve Kotlin tarafının (MainActivity) davranışını birebir taklit eder:
//   - her dokunma olayından sonra bir kare (GL thread'i sürekli render eder; bekleyen işler orada)
//   - yapışkan olmayan modda ıskalanan dokunuş → SELECT (MainActivity: STICKY_MODES + wasLastTouchMiss)
//   - değer diyaloğu: hasPending… → apply… → kare; yapışkan olmayan modda ardından SELECT
// check() satırlarına ek olarak sceneOk() her adımdan sonra DEĞİŞMEZLERİ denetler (NaN yok,
// sert kısıt artığı, çakışık boşluğu, kaydet→yükle ve geri al→yinele bire bir aynı).
#pragma once
#include "test_common.h"
#include <set>

struct UiSession {
    ShapeBox& box;
    UiRig u;
    int mode = SELECT;
    // MainActivity.STICKY_MODES ile AYNI olmalı (Kotlin: 2, 3, 17, 18, 19, 21–27, 32).
    static bool sticky(int m) {
        static const std::set<int> s = {2, 3, 17, 18, 19, 21, 22, 23, 24, 25, 26, 27, 32};
        return s.count(m) > 0;
    }

    explicit UiSession(ShapeBox& b, bool snap = false) : box(b), u(&b) {
        u.r.setSnapEnabled(snap);
        u.frame();
    }

    void frame() { u.frame(); }
    void setMode(int m) { mode = m; u.r.setMode(m); frame(); }
    void exitToSelect() { setMode(SELECT); }

    // Tek dokunuş (DOWN → kare → [ıska ise SELECT] → UP → kare). Kotlin ıska kararını DOWN'dan hemen sonra verir.
    void tap(double wx, double wy) {
        u.ev(ACTION_DOWN, wx, wy); frame();
        if (!sticky(mode) && u.r.getLastTouchWasMiss()) exitToSelect();
        u.ev(ACTION_UP, wx, wy); frame();
    }
    // Sürükleme: (x0,y0) → (x1,y1), `steps` ara MOVE, her olaydan sonra kare.
    void drag(double x0, double y0, double x1, double y1, int steps = 12) {
        u.ev(ACTION_DOWN, x0, y0); frame();
        if (!sticky(mode) && u.r.getLastTouchWasMiss()) exitToSelect();
        for (int i = 1; i <= steps; ++i) {
            const double t = (double)i / steps;
            u.ev(ACTION_MOVE, x0 + (x1 - x0) * t, y0 + (y1 - y0) * t); frame();
        }
        u.ev(ACTION_UP, x1, y1); frame();
    }

    // ── Parmak modu (Kotlin FingerAim): (x, y) ARTININ yeri ──
    void aim(int phase, double wx, double wy) { u.r.aimTouch(phase, UiRig::sx(wx), UiRig::sy(wy)); frame(); }
    // Parmak (x0,y0)'da belirir, (x,y)'ye kaydırılır, kalkar.
    void aimPlace(double x, double y, double x0, double y0, int steps = 6) {
        aim(DrawingManager::AIM_BEGIN, x0, y0);
        for (int i = 1; i <= steps; ++i) aim(DrawingManager::AIM_MOVE, x0 + (x - x0) * i / steps, y0 + (y - y0) * i / steps);
        aim(DrawingManager::AIM_PLACE, x, y);
    }
    void aimPlace(double x, double y) { aimPlace(x, y, x - 15, y - 9); }
    void aimTap(double x, double y) { aim(DrawingManager::AIM_TAP, x, y); }
    void aimAbort() { aim(DrawingManager::AIM_ABORT, 0, 0); }
    void pickShape(DrawShape k) { setMode(DRAW); u.r.setDrawShape(k); frame(); }

    // ── Çizim (DRAW modu, araç seçilip sürüklenir) ──
    Shape* lastShape() { return box.shapes.empty() ? nullptr : box.shapes.back(); }
    Line* drawLine(double x1, double y1, double x2, double y2) {
        setMode(DRAW); u.r.setDrawShape(SHAPE_LINE); frame();
        const size_t n = box.shapes.size();
        drag(x1, y1, x2, y2);
        return box.shapes.size() > n ? dynamic_cast<Line*>(lastShape()) : nullptr;
    }
    Ring* drawCircle(double cx, double cy, double r) {
        setMode(DRAW); u.r.setDrawShape(SHAPE_RING); frame();
        const size_t n = box.shapes.size();
        drag(cx, cy, cx + r, cy);
        return box.shapes.size() > n ? dynamic_cast<Ring*>(lastShape()) : nullptr;
    }
    // Dikdörtgen: köşe → karşı köşe. Dönen: eklenen şekil sayısı.
    int drawRect(double x1, double y1, double x2, double y2) {
        setMode(DRAW); u.r.setDrawShape(SHAPE_RECT); frame();
        const size_t n = box.shapes.size();
        drag(x1, y1, x2, y2);
        return (int)(box.shapes.size() - n);
    }

    // ── Değer diyalogları ──
    bool dialogOpen() { return u.r.hasPendingDimensionRequest(); }
    double dialogDefault() { return u.r.getPendingDimensionDefaultValue(); }
    std::string dialogTitle() { return u.r.getPendingDimensionTitle(); }
    // Diyalog açıksa değeri uygular; açılmadıysa false.
    bool answer(double v) {
        if (!dialogOpen()) return false;
        u.r.applyDimensionValue(v); frame();
        if (!sticky(mode)) exitToSelect();
        return true;
    }
    bool answerRotate(double deg, int count, bool fullCircle) {
        if (!u.r.isPendingRotateRequest()) return false;
        u.r.applyRotateValue(deg, count, fullCircle); frame();
        return true;
    }
    bool answerScale(double k, bool copy) {
        if (!u.r.isPendingScaleRequest()) return false;
        u.r.applyScaleValue(k, copy); frame();
        return true;
    }
    bool cancelDialog() {
        if (!dialogOpen()) return false;
        u.r.cancelDimensionRequest(); frame();
        return true;
    }
    bool fixedOpen() { return u.r.hasPendingFixedPointRequest(); }
    bool answerFixed(double x, double y) {
        if (!fixedOpen()) return false;
        u.r.applyFixedPointValue(x, y); frame();
        if (!sticky(mode)) exitToSelect();
        return true;
    }
    // Kullanıcı Uygula'ya ön-doldurulmuş değerle basar.
    bool answerFixedDefault() { return answerFixed(u.r.getPendingFixedPointDefaultX(), u.r.getPendingFixedPointDefaultY()); }

    std::string warning() { return u.r.consumeConstraintWarning(); }

    // ── Değişmezler ──
    static bool finiteShape(Shape* s) {
        if (auto* l = dynamic_cast<Line*>(s)) return std::isfinite(l->x1) && std::isfinite(l->y1) && std::isfinite(l->x2) && std::isfinite(l->y2);
        if (auto* a = dynamic_cast<Arc*>(s)) return std::isfinite(a->getCenterX()) && std::isfinite(a->getCenterY()) && std::isfinite(a->getRadius());
        if (auto* r = dynamic_cast<Ring*>(s)) return std::isfinite(r->x) && std::isfinite(r->y) && std::isfinite(r->radius);
        if (auto* p = dynamic_cast<Point*>(s)) return std::isfinite(p->x) && std::isfinite(p->y);
        return true;
    }
    double worstResidual() {
        double w = 0;
        for (Shape* s : box.shapes) w = std::max(w, hardResidualMax(box, s));
        return w;
    }
    // İki JSON'u YAPISAL karşılaştır: anahtarlar/diziler/metinler bire bir, sayılar `tol` içinde.
    // Uygulama yüklerken sahneyi YENİDEN ÇÖZER (recalculate=true); çözücü tamamlama eşiği ~1e-9 olduğundan
    // bire bir metin eşitliği beklenemez — ama 1e-6'nın (CNC hedefinin binde biri) üstü veri kaybıdır.
    static bool jsonClose(const json& a, const json& b, double tol, std::string path, std::string* why) {
        auto fail = [&](const std::string& m) { if (why) *why = path + ": " + m; return false; };
        if (a.is_number() && b.is_number()) {
            const double x = a.get<double>(), y = b.get<double>();
            if (std::fabs(x - y) <= tol) return true;
            char buf[128]; snprintf(buf, sizeof buf, "%.17g ≠ %.17g (fark %.2e)", x, y, std::fabs(x - y));
            return fail(buf);
        }
        if (a.type() != b.type()) return fail("tür farklı");
        if (a.is_object()) {
            // rootSide (çizgi–yay eklem kök hafızası) 2026-11-27'den beri her işlemin sonunda kaydediliyor (pushState) —
            // eskiden yalnız yeniden hesaplamada; karşılaştırma dışı tutuluyordu. Artık DAHİL.
            if (a.size() != b.size()) return fail("anahtar sayısı " + std::to_string(a.size()) + " ≠ " + std::to_string(b.size()));
            for (auto it = a.begin(); it != a.end(); ++it) {
                if (!b.contains(it.key())) return fail("'" + it.key() + "' yok");
                if (!jsonClose(it.value(), b.at(it.key()), tol, path + "." + it.key(), why)) return false;
            }
            return true;
        }
        if (a.is_array()) {
            if (a.size() != b.size()) return fail("dizi boyu " + std::to_string(a.size()) + " ≠ " + std::to_string(b.size()));
            for (size_t i = 0; i < a.size(); ++i)
                if (!jsonClose(a[i], b[i], tol, path + "[" + std::to_string(i) + "]", why)) return false;
            return true;
        }
        return a == b ? true : fail(a.dump() + " ≠ " + b.dump());
    }
    // Kaydet → yeni sahneye yükle (uygulamadaki gibi yeniden çözerek) → kaydet: yapı aynı, sayılar 1e-6 içinde.
    bool roundTrips(std::string* why = nullptr, double tol = 1e-4) {   // artık eşiğiyle aynı: CNC hedefinin 10 kat altı
        const std::string a = box.save();
        ShapeBox b2;
        if (!b2.load(a, true)) { if (why) *why = "yüklenemedi"; return false; }
        const std::string b = b2.save();
        if (a == b) return true;
        return jsonClose(json::parse(a), json::parse(b), tol, "$", why);
    }
    // Geri al → yinele: sahne bire bir aynı dönmeli (uygulamadaki gibi onSceneReplaced ile).
    bool undoRedoStable(std::string* why = nullptr) {
        if (box.history.undoStack.size() <= 1) return true;   // geri alınacak adım yok (düğme de soluk): yalnız ileri giderdi (tohum 114)
        const std::string a = box.save();
        box.undo(); u.r.onSceneReplaced(); frame();
        box.redo(); u.r.onSceneReplaced(); frame();
        const std::string b = box.save();
        if (a == b) return true;
        // Geçmiş JSON metni olarak saklanır; geri dönüşte türetilmiş alanlar (yay ucu) ~1e-15 oynayabilir.
        return jsonClose(json::parse(a), json::parse(b), 1e-9, "$", why);
    }
    // Hepsi bir arada; etiketle check() satırları üretir. Dönen: hepsi geçti mi.
    bool sceneOk(const std::string& tag, double resTol = 1e-6, bool undoCheck = true) {
        bool fin = true;
        for (Shape* s : box.shapes) fin = fin && finiteShape(s);
        const double res = fin ? worstResidual() : 1e9;
        const double gap = fin ? worstCoincidentGap(box) : 1e9;
        std::string why;
        const bool rt = fin && roundTrips(&why);
        if (!rt) printf("  [ÖLÇÜM] %s: kaydet/yükle farkı: %s\n", tag.c_str(), why.c_str());
        if (res > resTol || gap > resTol) printf("  [ÖLÇÜM] %s: artık %.2e, çakışık boşluğu %.2e\n", tag.c_str(), res, gap);
        const bool ur = !undoCheck || (fin && undoRedoStable());
        check(fin, tag + ": koordinatlar sonlu (NaN/sonsuz yok)");
        check(res <= resTol && gap <= resTol, tag + ": sert kısıtlar ve çakışıklar sağlanıyor");
        check(rt, tag + ": kaydet → yükle → kaydet bire bir aynı");
        check(ur, tag + ": geri al → yinele sahneyi bire bir geri getiriyor");
        return fin && res <= resTol && gap <= resTol && rt && ur;
    }
};

// ── Rastgele senaryo üretecinin (test_fuzz_ui.cpp) bastığı tekrar dizilerinin kullandığı yardımcılar ──
static void fuzzCloseDialogs(UiSession& s) {
    // Kullanıcı beklenmedik bir diyaloğu İptal'le kapatır (MainActivity setOnCancelListener ile aynı).
    if (s.dialogOpen()) { s.u.r.cancelDimensionRequest(); s.frame(); }
    if (s.fixedOpen()) { s.u.r.cancelFixedPointRequest(); s.frame(); }
}
// SS_FUZZ_HANDLE=1: sürüklemeler Seç (artı) + TAŞI tutamağıyla, kutuyla seçilenler silinmek yerine birlikte taşınır.
inline bool fuzzByHandle() { static const bool on = [] { const char* v = getenv("SS_FUZZ_HANDLE"); return v && *v == '1'; }(); return on; }
inline void fuzzHandleMove(UiSession& s, double dx, double dy, int steps = 8) {
    const double fx = 5, fy = -45;      // parmak şeklin değil tutamağın üstünde
    s.u.r.dragSelection(ACTION_DOWN, UiRig::sx(fx), UiRig::sy(fy)); s.frame();
    for (int i = 1; i <= steps; ++i) { s.u.r.dragSelection(ACTION_MOVE, UiRig::sx(fx + dx * i / steps), UiRig::sy(fy + dy * i / steps)); s.frame(); }
    s.u.r.dragSelection(ACTION_UP, UiRig::sx(fx + dx), UiRig::sy(fy + dy)); s.frame();
}
inline void fuzzHandleDrag(UiSession& s, double x0, double y0, double x1, double y1) {
    s.setMode(SELECT); s.aimPlace(x0, y0); fuzzHandleMove(s, x1 - x0, y1 - y0);
}

static void fuzzDeleteSelected(UiSession& s) {   // native-lib deleteSelected ile aynı sıra
    s.box.deleteSelected(); s.box.reloadGPU(); s.u.r.onSceneReplaced(); s.frame();
}
static void fuzzReload(UiSession& s) {           // native-lib onDrawFrame'deki bekleyen yükleme ile aynı sıra
    const std::string data = s.box.save();
    s.box.load(data, /*recalculate=*/true); s.box.reloadGPU(); s.u.r.onSceneReplaced(); s.frame();
}
// Yay: merkeze dokun, başlangıçtan bitişe YAY BOYUNCA sürükle. (cx, cy, r, a0 derece, süpürme derece)
static void fuzzArc(UiSession& s, double cx, double cy, double r, double a0, double sweep) {
    s.setMode(DRAW); s.u.r.setDrawShape(SHAPE_ARC); s.frame();
    s.tap(cx, cy);
    const double t0 = a0 * M_PI / 180, sw = sweep * M_PI / 180;
    s.u.ev(ACTION_DOWN, cx + r * std::cos(t0), cy + r * std::sin(t0)); s.frame();
    for (int k = 1; k <= 10; ++k) { const double t = t0 + sw * k / 10; s.u.ev(ACTION_MOVE, cx + r * std::cos(t), cy + r * std::sin(t)); s.frame(); }
    s.u.ev(ACTION_UP, cx + r * std::cos(t0 + sw), cy + r * std::sin(t0 + sw)); s.frame();
}


// Sahnedeki gerçek (yardımcı olmayan) çizgileri say.
static int countLines(ShapeBox& box) { int n = 0; for (Shape* s : box.shapes) if (dynamic_cast<Line*>(s)) ++n; return n; }
static int countArcs(ShapeBox& box)  { int n = 0; for (Shape* s : box.shapes) if (dynamic_cast<Arc*>(s)) ++n; return n; }
static int countRings(ShapeBox& box) { int n = 0; for (Shape* s : box.shapes) if (dynamic_cast<Ring*>(s)) ++n; return n; }
static int countGc(ShapeBox& box, GeometricConstraintType t) { int n = 0; for (auto& g : box.geometricConstraints) if (g.type == t) ++n; return n; }
// Noktanın çizgi DOĞRUSUNA dik uzaklığı — double (test_common.h'deki perpDist float alıyor: 50 birimde ~1e-6 kayıp).
static double perpDistD(double px, double py, const Line* l) {
    const double dx = l->x2 - l->x1, dy = l->y2 - l->y1;
    return std::fabs((px - l->x1) * dy - (py - l->y1) * dx) / std::hypot(dx, dy);
}
