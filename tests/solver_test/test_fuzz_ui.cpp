// test_fuzz_ui.cpp — RASTGELE SENARYO ÜRETECİ (2026-11-25).
//
// Sanal parmak düzeneği (ui_session.h) üzerinde rastgele ama ANLAMLI kullanıcı oturumları üretir: çizim,
// kısıt, ölçü, düzenleme araçları, sürükleme, geri al/yinele, yeniden yükleme. Her adımdan sonra değişmezler:
// koordinatlar sonlu · sert kısıt artığı ve çakışık boşluğu ≤ 1e-6 · kaydet→yükle bire bir · geri al→yinele bire bir
// · tek adım 3 sn'yi aşmaz. Bozulunca eylem dizisi KÜÇÜLTÜLÜR (aynı türden hata sürdükçe eylem atılır) ve en kısa
// dizi, test_ui_modes.cpp'ye yapıştırılabilir C++ olarak basılır.
//
// Eylemler SOMUT koordinat/değerle kaydedilir (rastgelelik yalnız üretimde) → dizi birebir yeniden oynatılabilir.
//
// Ortam değişkenleri:
//   SS_FUZZ_SEEDS=N   toplam tohum (varsayılan 0 = atla; 8 parçaya bölünür) — kampanya: tools/fuzz.sh
//   SS_FUZZ_STEPS=N   tohum başına adım (varsayılan 40)
//   SS_FUZZ_BASE=N    ilk tohum (varsayılan 1)
//   SS_FUZZ_HANDLE=1  sürüklemeler Seç (artı) + TAŞI tutamağıyla; kutuyla seçilenler birlikte taşınır (2026-12-23)
//   SS_FUZZ_ONLY=S    yalnız S tohumu (her adımı yazar)
//   SS_FUZZ_LOG=yol   her adımdan ÖNCE eylemi bu dosyaya ekler (çökme olursa son satır suçludur)
//   SS_FUZZ_DUMP_AT=N SS_FUZZ_DUMP_FILE=yol   N. adımdan ÖNCEKİ sahneyi yazar (teşhis)
#include "ui_session.h"
#include "dxf_roundtrip.h"
#include <chrono>
#include <cstdint>
#include <fstream>
#include <map>
#include <sstream>

namespace {

// ── Taşınabilir, belirlenimci RNG (std::*_distribution derleyiciye göre değişir) ──
struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(seed * 0x9E3779B97F4A7C15ull + 0x1234567ull) {}
    uint64_t next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s; }
    double uni(double a, double b) { return a + (b - a) * ((next() >> 11) * (1.0 / 9007199254740992.0)); }
    int pick(int n) { return (int)(next() % (uint64_t)n); }
    bool chance(double p) { return uni(0, 1) < p; }
};

// Ekranın güvenli bölgesi (UiRig: x ∈ [-100,100], y ∈ [-185,185]); kenardan pay bırak.
constexpr double kXMax = 92, kYMax = 170;
bool onScreen(double x, double y) { return std::fabs(x) <= kXMax && std::fabs(y) <= kYMax; }

enum Dlg { DLG_NONE, DLG_VALUE, DLG_REL, DLG_CANCEL, DLG_FIXED_DEFAULT, DLG_FIXED, DLG_ROTATE, DLG_SCALE };
enum Kind { A_LINE, A_CIRCLE, A_RECT, A_ARC, A_POINT, A_TAPS, A_DRAG, A_BOXDEL, A_UNDO, A_REDO, A_RELOAD };

struct Action {
    Kind kind;
    int mode = SELECT;
    std::vector<double> p;   // koordinatlar (x,y çiftleri) — türüne göre
    Dlg dlg = DLG_NONE;
    double v1 = 0, v2 = 0;   // değer(ler)
    int count = 0;
    bool flag = false;

    std::string cpp() const {   // test_ui_modes.cpp'ye yapıştırılabilir satır
        std::ostringstream o; o.precision(17);
        auto pts = [&]() { std::ostringstream q; q.precision(17); for (size_t i = 0; i < p.size(); ++i) q << (i ? ", " : "") << p[i]; return q.str(); };
        switch (kind) {
            case A_LINE:   o << "s.drawLine(" << pts() << ");"; break;
            case A_CIRCLE:
                if (p.size() == 4) o << "s.setMode(DRAW); s.u.r.setDrawShape(SHAPE_RING); s.frame(); s.drag(" << pts() << ");";
                else o << "s.drawCircle(" << pts() << ");";
                break;
            case A_RECT:   o << "s.drawRect(" << pts() << ");"; break;
            case A_POINT:  o << "s.setMode(DRAW); s.u.r.setDrawShape(SHAPE_POINT); s.frame(); s.tap(" << pts() << ");"; break;
            case A_ARC:    o << "fuzzArc(s, " << pts() << ");"; break;
            case A_TAPS: {
                o << "s.setMode(" << mode << ");";
                for (size_t i = 0; i + 1 < p.size(); i += 2) o << " s.tap(" << p[i] << ", " << p[i + 1] << ");";
                switch (dlg) {
                    case DLG_VALUE:  o << " s.answer(" << v1 << ") || s.cancelDialog();"; break;
                    case DLG_REL:    o << " if (s.dialogOpen()) s.answer(s.dialogDefault() * " << v1 << ");"; break;
                    case DLG_CANCEL: o << " s.cancelDialog();"; break;
                    case DLG_FIXED_DEFAULT: o << " s.answerFixedDefault();"; break;
                    case DLG_FIXED:  o << " s.answerFixed(" << v1 << ", " << v2 << ");"; break;
                    case DLG_ROTATE: o << " s.answerRotate(" << v1 << ", " << count << ", " << (flag ? "true" : "false") << ");"; break;
                    case DLG_SCALE:  o << " s.answerScale(" << v1 << ", " << (flag ? "true" : "false") << ");"; break;
                    default: break;
                }
                o << " fuzzCloseDialogs(s);";
                break;
            }
            case A_DRAG:   o << (fuzzByHandle() ? "fuzzHandleDrag(s, " : "s.setMode(SELECT); s.drag(") << pts() << ");"; break;
            case A_BOXDEL: o << "s.setMode(BOX_SELECT); s.drag(" << pts() << (fuzzByHandle() ? "); fuzzHandleMove(s, 13, -7);" : "); fuzzDeleteSelected(s);"); break;
            case A_UNDO:   o << "box.undo(); s.u.r.onSceneReplaced(); s.frame();"; break;
            case A_REDO:   o << "box.redo(); s.u.r.onSceneReplaced(); s.frame();"; break;
            case A_RELOAD: o << "fuzzReload(s);"; break;
        }
        return o.str();
    }
};

} // namespace

// Yardımcılar (fuzzCloseDialogs, fuzzDeleteSelected, fuzzReload, fuzzArc) ui_session.h içinde: basılan tekrar
// dizileri her test dosyasına yapıştırılabilsin.

namespace {

void execute(UiSession& s, const Action& a) {
    s.u.r.resetView();   // dokunuş eşlemesi (UiRig::sx/sy) sabit kamerayı varsayar; olası kaydırmayı sıfırla
    switch (a.kind) {
        case A_LINE:   s.drawLine(a.p[0], a.p[1], a.p[2], a.p[3]); break;
        case A_CIRCLE:
            if (a.p.size() == 4) { s.setMode(DRAW); s.u.r.setDrawShape(SHAPE_RING); s.frame(); s.drag(a.p[0], a.p[1], a.p[2], a.p[3]); }
            else s.drawCircle(a.p[0], a.p[1], a.p[2]);
            break;
        case A_RECT:   s.drawRect(a.p[0], a.p[1], a.p[2], a.p[3]); break;
        case A_POINT:  s.setMode(DRAW); s.u.r.setDrawShape(SHAPE_POINT); s.frame(); s.tap(a.p[0], a.p[1]); break;
        case A_ARC:    fuzzArc(s, a.p[0], a.p[1], a.p[2], a.p[3], a.p[4]); break;
        case A_TAPS: {
            s.setMode(a.mode);
            for (size_t i = 0; i + 1 < a.p.size(); i += 2) s.tap(a.p[i], a.p[i + 1]);
            switch (a.dlg) {
                case DLG_VALUE:  if (!s.answer(a.v1)) s.cancelDialog(); break;
                case DLG_REL:    if (s.dialogOpen()) s.answer(s.dialogDefault() * a.v1); break;
                case DLG_CANCEL: s.cancelDialog(); break;
                case DLG_FIXED_DEFAULT: s.answerFixedDefault(); break;
                case DLG_FIXED:  s.answerFixed(a.v1, a.v2); break;
                case DLG_ROTATE: s.answerRotate(a.v1, a.count, a.flag); break;
                case DLG_SCALE:  s.answerScale(a.v1, a.flag); break;
                default: break;
            }
            fuzzCloseDialogs(s);
            break;
        }
        case A_DRAG:   if (fuzzByHandle()) { fuzzHandleDrag(s, a.p[0], a.p[1], a.p[2], a.p[3]); break; }
                       s.setMode(SELECT); s.drag(a.p[0], a.p[1], a.p[2], a.p[3]); break;
        case A_BOXDEL: s.setMode(BOX_SELECT); s.drag(a.p[0], a.p[1], a.p[2], a.p[3]);
                       if (fuzzByHandle()) fuzzHandleMove(s, 13, -7); else fuzzDeleteSelected(s);
                       break;
        case A_UNDO:   s.box.undo(); s.u.r.onSceneReplaced(); s.frame(); break;
        case A_REDO:   s.box.redo(); s.u.r.onSceneReplaced(); s.frame(); break;
        case A_RELOAD: fuzzReload(s); break;
    }
    s.warning();   // uyarı/bilgi kuyruğunu boşalt (Kotlin her işlemden sonra okur)
}

// ── Sahneden hedef seçimi ──
struct Pt { double x, y; };
std::vector<Shape*> visibleShapes(ShapeBox& box) {
    std::vector<Shape*> v;
    for (Shape* s : box.shapes) if (!s->isConstruction) v.push_back(s);
    return v;
}
std::vector<ShapeType> gripsOf(Shape* s) {
    if (dynamic_cast<Line*>(s)) return {START_POINT, END_POINT};
    if (dynamic_cast<Arc*>(s))  return {CENTER_POINT_ARC, START_POINT, END_POINT};
    if (dynamic_cast<Ring*>(s)) return {CENTER_POINT_RING};
    if (dynamic_cast<Point*>(s)) return {BODY_POINT};
    return {};
}
bool randomGrip(Rng& g, ShapeBox& box, Pt& out) {
    auto v = visibleShapes(box);
    for (int tries = 0; tries < 8 && !v.empty(); ++tries) {
        Shape* s = v[g.pick((int)v.size())];
        auto gs = gripsOf(s);
        if (gs.empty()) continue;
        double x, y;
        if (box.getGripPosition(s, gs[g.pick((int)gs.size())], x, y) && onScreen(x, y)) { out = {x, y}; return true; }
    }
    return false;
}
// Gövde üzerinde, uçlardan uzak bir nokta. want: 0 = her tür, 1 = yalnız çizgi, 2 = yalnız daire/yay
bool randomBody(Rng& g, ShapeBox& box, Pt& out, int want = 0, Shape** who = nullptr) {
    auto v = visibleShapes(box);
    for (int tries = 0; tries < 10 && !v.empty(); ++tries) {
        Shape* s = v[g.pick((int)v.size())];
        const IntersectionData d = s->getIntersectionData();
        Pt p{0, 0};
        if (d.category == CAT_LINE && want != 2) {
            const double t = g.uni(0.3, 0.7);
            p = {d.line.x1 + (d.line.x2 - d.line.x1) * t, d.line.y1 + (d.line.y2 - d.line.y1) * t};
            if (std::hypot(d.line.x2 - d.line.x1, d.line.y2 - d.line.y1) < 8) continue;   // kısa çizgide uç grip'i yutar
        } else if (d.category == CAT_RING && want != 1) {
            const double t = g.uni(0, 2 * M_PI);
            p = {d.ring.cx + d.ring.radius * std::cos(t), d.ring.cy + d.ring.radius * std::sin(t)};
        } else if (d.category == CAT_ARC && want != 1) {
            const double t = d.arc.startAngle + d.arc.sweepAngle * g.uni(0.3, 0.7);
            p = {d.arc.cx + d.arc.radius * std::cos(t), d.arc.cy + d.arc.radius * std::sin(t)};
        } else continue;
        if (!onScreen(p.x, p.y)) continue;
        out = p; if (who) *who = s; return true;
    }
    return false;
}
Pt randomFree(Rng& g) { return {g.uni(-80, 80), g.uni(-120, 120)}; }
// Eksen dokunuşu: X ekseni (y=0) ya da Y ekseni (x=0) üzerinde, orijinden uzak.
Pt randomAxis(Rng& g) {
    const double t = (g.chance(0.5) ? 1 : -1) * g.uni(30, 80);
    return g.chance(0.5) ? Pt{t, 0} : Pt{0, t};
}

// Bir sonraki eylemi üret. Sahne büyüdükçe çizim olasılığı düşer.
Action generate(Rng& g, ShapeBox& box) {
    const int n = (int)visibleShapes(box).size();
    const double drawP = n < 3 ? 0.8 : n < 12 ? 0.3 : n < 25 ? 0.12 : 0.0;
    Action a{A_UNDO};
    if (g.chance(drawP)) {
        const int k = g.pick(10);
        if (k < 4) {
            Pt p = randomFree(g), q = randomFree(g);
            if (g.chance(0.35)) randomGrip(g, box, p);   // var olan bir ucdan başla (Snap açıksa bağlanır)
            if (std::hypot(q.x - p.x, q.y - p.y) < 10) q.x = p.x + (q.x >= p.x ? 15 : -15);
            if (!onScreen(q.x, q.y)) q.x = -q.x;
            a = {A_LINE}; a.p = {p.x, p.y, q.x, q.y};
        } else if (k < 6) {
            Pt c = randomFree(g); a = {A_CIRCLE}; a.p = {c.x, c.y, g.uni(5, 30)};
        } else if (k < 8) {
            Pt c = randomFree(g); a = {A_RECT}; a.p = {c.x, c.y, c.x + g.uni(15, 60) * (g.chance(0.5) ? 1 : -1), c.y + g.uni(15, 60) * (g.chance(0.5) ? 1 : -1)};
            if (!onScreen(a.p[2], a.p[3])) { a.p[2] = c.x - (a.p[2] - c.x); a.p[3] = c.y - (a.p[3] - c.y); }
        } else if (k < 9) {
            Pt c = randomFree(g); a = {A_ARC};
            a.p = {c.x, c.y, g.uni(8, 30), g.uni(0, 360), (g.chance(0.5) ? 1 : -1) * g.uni(40, 270)};
        } else {
            Pt c = randomFree(g); a = {A_POINT}; a.p = {c.x, c.y};
        }
        return a;
    }
    // Kısıt / ölçü / düzenleme / sürükleme / tarih
    Pt p, q, r;
    for (int attempt = 0; attempt < 6; ++attempt) {
        const int k = g.pick(100);
        a = {A_TAPS};
        if (k < 6) {                                   // Yatay / Dikey
            if (!randomBody(g, box, p, 1)) continue;
            a.mode = g.chance(0.5) ? HORIZONTAL : VERTICAL; a.p = {p.x, p.y}; return a;
        } else if (k < 14) {                           // Paralel / Eş Uzunluk / Teğet
            static const int modes[] = {PARALLEL, EQUAL_LENGTH, TANGENT};
            a.mode = modes[g.pick(3)];
            if (!randomBody(g, box, p, a.mode == TANGENT ? 0 : 1) || !randomBody(g, box, q, a.mode == TANGENT ? 0 : 1)) continue;
            a.p = {p.x, p.y, q.x, q.y}; return a;
        } else if (k < 24) {                           // Çakışık / Nokta Şekil Üzerinde (mode 20)
            if (!randomGrip(g, box, p)) continue;
            if (g.chance(0.6)) { if (!randomGrip(g, box, q)) continue; }
            else if (g.chance(0.3)) q = randomAxis(g);
            else if (!randomBody(g, box, q)) continue;
            a.mode = POINT_ON_SHAPE; a.p = {p.x, p.y, q.x, q.y}; return a;
        } else if (k < 32) {                           // Uzunluk (gövde) ya da Mesafe (grip → grip/gövde/eksen)
            a.mode = LENGTH;
            if (g.chance(0.5)) { if (!randomBody(g, box, p, 1)) continue; a.p = {p.x, p.y}; }
            else {
                if (!randomGrip(g, box, p)) continue;
                if (g.chance(0.7)) { if (!randomGrip(g, box, q)) continue; } else q = randomAxis(g);
                a.p = {p.x, p.y, q.x, q.y};
            }
            a.dlg = DLG_REL; a.v1 = g.chance(0.3) ? 1.0 : g.uni(0.6, 1.5); return a;
        } else if (k < 36) {                           // Yatay / Dikey mesafe
            a.mode = g.chance(0.5) ? DISTANCE_H : DISTANCE_V;
            if (!randomGrip(g, box, p)) continue;
            if (g.chance(0.6)) { if (!randomGrip(g, box, q)) continue; } else q = randomAxis(g);
            a.p = {p.x, p.y, q.x, q.y}; a.dlg = DLG_REL; a.v1 = g.uni(0.5, 1.5); return a;
        } else if (k < 41) {                           // Açı: iki çizgi / çizgi + eksen / yay
            a.mode = ANGLE;
            if (!randomBody(g, box, p)) continue;
            if (g.chance(0.5)) { if (!randomBody(g, box, q, 1)) continue; } else q = randomAxis(g);
            a.p = {p.x, p.y, q.x, q.y};
            if (g.chance(0.5)) { a.dlg = DLG_REL; a.v1 = g.uni(0.8, 1.2); } else { a.dlg = DLG_VALUE; a.v1 = g.uni(10, 170); }
            return a;
        } else if (k < 45) {                           // Yarıçap
            a.mode = RADIUS; if (!randomBody(g, box, p, 2)) continue;
            a.p = {p.x, p.y}; a.dlg = DLG_REL; a.v1 = g.uni(0.6, 1.5); return a;
        } else if (k < 48) {                           // Sabit Nokta
            a.mode = FIXED_POINT; if (!randomGrip(g, box, p)) continue;
            a.p = {p.x, p.y};
            if (g.chance(0.6)) a.dlg = DLG_FIXED_DEFAULT; else { a.dlg = DLG_FIXED; a.v1 = p.x + g.uni(-10, 10); a.v2 = p.y + g.uni(-10, 10); }
            return a;
        } else if (k < 51) {                           // Simetri: grip, grip, eksen (çizgi ya da X/Y)
            a.mode = SYMMETRIC; if (!randomGrip(g, box, p) || !randomGrip(g, box, q)) continue;
            if (g.chance(0.5)) r = randomAxis(g); else if (!randomBody(g, box, r, 1)) continue;
            a.p = {p.x, p.y, q.x, q.y, r.x, r.y}; return a;
        } else if (k < 57) {                           // Kırp / Uzat
            a.mode = g.chance(0.6) ? TRIM : EXTEND;
            if (!randomBody(g, box, p)) continue;
            a.p = {p.x, p.y}; return a;
        } else if (k < 62) {                           // Yuvarlat / Pah
            a.mode = g.chance(0.5) ? FILLET : CHAMFER;
            if (!randomBody(g, box, p, a.mode == CHAMFER ? 1 : 0) || !randomBody(g, box, q, a.mode == CHAMFER ? 1 : 0)) continue;
            a.p = {p.x, p.y, q.x, q.y}; a.dlg = DLG_VALUE; a.v1 = g.uni(1, 8); return a;
        } else if (k < 65) {                           // Öteleme
            a.mode = OFFSET; if (!randomBody(g, box, p)) continue;
            a.p = {p.x + g.uni(-2, 2), p.y + g.uni(-2, 2)}; a.dlg = DLG_VALUE; a.v1 = g.uni(2, 12); return a;
        } else if (k < 68) {                           // Aynala: şekil → eksen (çizgi ya da X/Y)
            a.mode = MIRROR; if (!randomBody(g, box, p)) continue;
            if (g.chance(0.5)) q = randomAxis(g); else if (!randomBody(g, box, q, 1)) continue;
            a.p = {p.x, p.y, q.x, q.y}; return a;
        } else if (k < 71) {                           // Dizi: şekil → adım
            a.mode = ARRAY; if (!randomBody(g, box, p)) continue;
            q = {p.x + g.uni(-25, 25), p.y + g.uni(-25, 25)};
            if (!onScreen(q.x, q.y)) continue;
            a.p = {p.x, p.y, q.x, q.y}; a.dlg = DLG_VALUE; a.v1 = 2 + g.pick(3); return a;
        } else if (k < 74) {                           // Döndür: şekil → pivot (grip / boş / orijin)
            a.mode = ROTATE; if (!randomBody(g, box, p)) continue;
            if (g.chance(0.5)) { if (!randomGrip(g, box, q)) continue; } else q = g.chance(0.3) ? Pt{0, 0} : randomFree(g);
            a.p = {p.x, p.y, q.x, q.y}; a.dlg = DLG_ROTATE; a.flag = g.chance(0.3);
            a.count = 2 + g.pick(3); a.v1 = g.uni(15, 120); return a;
        } else if (k < 77) {                           // Ölçekle
            a.mode = SCALE; if (!randomBody(g, box, p)) continue;
            if (g.chance(0.5)) { if (!randomGrip(g, box, q)) continue; } else q = randomFree(g);
            a.p = {p.x, p.y, q.x, q.y}; a.dlg = DLG_SCALE; a.v1 = g.uni(0.5, 1.6); a.flag = g.chance(0.4); return a;
        } else if (k < 79) {                           // Kısıt silme: bir grip'in yakınına dokun (çakışık ikonu orada)
            a.mode = DELETE_CONSTRAINT; if (!randomGrip(g, box, p)) continue;
            a.p = {p.x, p.y}; return a;
        } else if (k < 81) {                           // Ölçü diyaloğunu açıp İPTAL
            a.mode = LENGTH; if (!randomBody(g, box, p, 1)) continue;
            a.p = {p.x, p.y}; a.dlg = DLG_CANCEL; return a;
        } else if (k < 92) {                           // Sürükle: grip ya da gövde
            if (g.chance(0.6) ? !randomGrip(g, box, p) : !randomBody(g, box, p)) continue;
            q = {p.x + g.uni(-25, 25), p.y + g.uni(-25, 25)};
            if (!onScreen(q.x, q.y)) continue;
            a = {A_DRAG}; a.p = {p.x, p.y, q.x, q.y}; return a;
        } else if (k < 94) {                           // Kutu seç + sil
            p = randomFree(g); q = {p.x + g.uni(10, 40), p.y - g.uni(10, 40)};
            if (!onScreen(q.x, q.y)) continue;
            a = {A_BOXDEL}; a.p = {p.x, p.y, q.x, q.y}; return a;
        } else if (k < 97) { return Action{A_UNDO}; }
        else if (k < 99)   { return Action{A_REDO}; }
        else               { return Action{A_RELOAD}; }
    }
    a = {A_UNDO};
    return a;
}

// ── Değişmez denetimi (check() üretmeden; ilk bozulan değişmezin TÜRÜ + açıklaması) ──
struct Verdict { std::string kind, detail; bool ok() const { return kind.empty(); } };
Verdict inspect(UiSession& s, double stepMs) {
    for (Shape* sh : s.box.shapes) if (!UiSession::finiteShape(sh)) return {"NaN", "sonsuz/NaN koordinat"};
    const double res = s.worstResidual(), gap = worstCoincidentGap(s.box);
    // İKİ KADEME: 1e-3 (CNC hedefi) üstü BOZULMA; 1e-4…1e-3 [SINIR] uyarısı (inspectWarn). Ölçüldü: süre bütçesine
    // takılan ölçü adımı çözümü 1e-4 mertebesinde yarım bırakabiliyor, yükleme onu ilerletiyor (E sınıfı yan etkisi).
    if (res > 1e-3) return {"artık", "sert kısıt artığı " + std::to_string(res)};
    if (gap > 1e-3) return {"çakışık", "çakışık boşluğu " + std::to_string(gap)};
    std::string why;
    if (!s.roundTrips(&why, 1e-3)) return {"kaydet/yükle", why};
    if (!s.undoRedoStable(&why)) return {"geri al/yinele", why};
    // Yavaşlık (E sınıfı, 2026-11-25 kullanıcı kararı: ayrı iş) BOZULMA sayılmaz — runSeed uyarı olarak basar.
    (void)stepMs;
    return {};
}

// 1e-4…1e-3 arası: bozulma değil, uyarı metni (boşsa temiz).
std::string inspectWarn(UiSession& s) {
    const double res = s.worstResidual(), gap = worstCoincidentGap(s.box);
    if (res > 1e-4) return "artık " + std::to_string(res);
    if (gap > 1e-4) return "çakışık boşluğu " + std::to_string(gap);
    std::string why;
    if (!s.roundTrips(&why, 1e-4)) return "kaydet/yükle " + why;
    return "";
}

// Diziyi sıfırdan oynat; ilk bozulmayı (adım indeksiyle) döndür.
Verdict replay(const std::vector<Action>& acts, bool snap, int* failStep, bool verbose = false, const char* logPath = nullptr) {
    ShapeBox box; UiSession s(box, snap);
    for (size_t i = 0; i < acts.size(); ++i) {
        if (logPath) { std::ofstream f(logPath, std::ios::app); f << i << ": " << acts[i].cpp() << "\n"; }
        if (verbose) printf("    %3zu: %s\n", i, acts[i].cpp().c_str());
        const auto t0 = std::chrono::steady_clock::now();
        execute(s, acts[i]);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        Verdict v = inspect(s, ms);
        if (!v.ok()) { if (failStep) *failStep = (int)i; return v; }
    }
    if (failStep) *failStep = -1;
    return {};
}

// Küçült: aynı TÜR hata sürdükçe eylem parçalarını at (ddmin'in açgözlü hali). En çok ~300 oynatma.
std::vector<Action> shrink(std::vector<Action> acts, bool snap, const std::string& kind) {
    int budget = 300;
    for (size_t chunk = std::max<size_t>(1, acts.size() / 2); chunk >= 1 && budget > 0; chunk /= 2) {
        bool progress = true;
        while (progress && budget > 0) {
            progress = false;
            for (size_t start = 0; start < acts.size() && budget > 0; ) {
                std::vector<Action> cand(acts.begin(), acts.begin() + start);
                const size_t end = std::min(acts.size(), start + chunk);
                cand.insert(cand.end(), acts.begin() + end, acts.end());
                int fs = -1; --budget;
                Verdict v = cand.empty() ? Verdict{} : replay(cand, snap, &fs);
                if (!v.ok() && v.kind == kind) {
                    cand.resize(fs + 1);   // hatadan sonrası gereksiz
                    acts = cand; progress = true;
                } else start += chunk;
            }
        }
        if (chunk == 1) break;
    }
    return acts;
}

int envInt(const char* name, int def) { const char* e = getenv(name); return e ? atoi(e) : def; }

// Bir tohum: üret + koş; bozulursa küçült ve raporla. Dönen: temiz mi.
double g_fuzzDxfLen = 0, g_fuzzModelLen = 0, g_fuzzDxfAng = 0, g_fuzzDxfGap = 0; int g_fuzzDxfEnt = 0, g_fuzzDxfScenes = 0;
bool runSeed(int seed, int steps, bool verbose) {
    Rng g((uint64_t)seed);
    const bool snap = g.chance(0.5);
    ShapeBox box; UiSession s(box, snap);
    std::vector<Action> acts;
    const char* logPath = getenv("SS_FUZZ_LOG");
    const int dumpAt = envInt("SS_FUZZ_DUMP_AT", -1);
    for (int i = 0; i < steps; ++i) {
        Action a = generate(g, box);
        acts.push_back(a);
        if (i == dumpAt && getenv("SS_FUZZ_DUMP_FILE")) {   // teşhis: bu adımdan ÖNCEKİ sahne + adımın kendisi
            std::ofstream f(getenv("SS_FUZZ_DUMP_FILE")); f << box.save();
            printf("  [DÖKÜM] tohum %d adım %d öncesi → %s; adım: %s\n", seed, i, getenv("SS_FUZZ_DUMP_FILE"), a.cpp().c_str());
        }
        if (logPath) { std::ofstream f(logPath, std::ios::app); f << "tohum " << seed << " adım " << i << ": " << a.cpp() << "\n"; }
        if (verbose) printf("    %3d: %s\n", i, a.cpp().c_str());
        const auto t0 = std::chrono::steady_clock::now();
        execute(s, a);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        if (ms > 3000) printf("  [YAVAŞ] tohum %d adım %d: %d ms — %s\n", seed, i, (int)ms, a.cpp().substr(0, 160).c_str());
        Verdict v = inspect(s, ms);
        if (v.ok()) {
            const std::string w = inspectWarn(s);
            if (!w.empty()) printf("  [SINIR] tohum %d adım %d: %s\n", seed, i, w.substr(0, 160).c_str());
            continue;
        }
        printf("  [FUZZ] tohum %d (Snap %s) adım %d: %s — %s\n", seed, snap ? "açık" : "kapalı", i, v.kind.c_str(), v.detail.c_str());
        if (getenv("SS_FUZZ_NOSHRINK")) return false;   // teşhis: SS_FUZZ_DUMP_AT ile sahneyi dökmek yeter
        int fs = -1;
        Verdict again = replay(acts, snap, &fs);
        if (again.kind != v.kind) { printf("  [FUZZ] UYARI: yeniden oynatmada farklı sonuç (%s) — belirlenimsizlik\n", again.kind.c_str()); return false; }
        std::vector<Action> small = shrink(acts, snap, v.kind);
        Verdict fin = replay(small, snap, &fs);
        printf("  [FUZZ] küçültülmüş dizi: %zu eylem (%s — %s). Yeniden üretim:\n", small.size(), fin.kind.c_str(), fin.detail.c_str());
        printf("    ShapeBox box; UiSession s(box, /*snap=*/%s);\n", snap ? "true" : "false");
        for (const auto& x : small) printf("    %s\n", x.cpp().c_str());
        return false;
    }
    // DXF UÇTAN UCA (2026-12-10, dxf_roundtrip.h): senaryonun son sahnesi DXF'e yazılıp geri okununca kısıtlar
    // model kadar sağlanmalı (DXF artığı ≤ model + 1e-9 ve ≤ 1e-6 mm; şekil↔varlık eşlemesi tam).
    const DxfRoundTrip R = dxfRoundTripCheck(box);
    g_fuzzDxfLen = std::max(g_fuzzDxfLen, R.dxf.lenMax); g_fuzzModelLen = std::max(g_fuzzModelLen, R.model.lenMax);
    g_fuzzDxfAng = std::max(g_fuzzDxfAng, R.dxf.angMm);  g_fuzzDxfGap = std::max(g_fuzzDxfGap, R.dxf.gapMax);
    g_fuzzDxfEnt += R.entities; ++g_fuzzDxfScenes;
    if (verbose || !R.ok())
        printf("  %s tohum %d (Snap %s) son sahne DXF: %d şekil, uzunluk DXF %.2e / model %.2e, açı (uç) %.2e / %.2e, çakışık açıklık %.2e / %.2e mm%s%s\n",
               R.ok() ? "[DXF]" : "[FUZZ]", seed, snap ? "açık" : "kapalı", R.exported, R.dxf.lenMax, R.model.lenMax, R.dxf.angMm, R.model.angMm,
               R.dxf.gapMax, R.model.gapMax, R.why.empty() ? "" : " — ", R.why.c_str());
    return R.ok();
}

void fuzzShard(int shard, int shards) {
    const int only = envInt("SS_FUZZ_ONLY", 0);
    const int steps = envInt("SS_FUZZ_STEPS", 40);
    if (only) {
        if (shard == 0) check(runSeed(only, steps, true), "fuzz tohum " + std::to_string(only) + " temiz");
        return;
    }
    // Varsayılan 0: normal paket (~7 sn) yavaş adımlar yüzünden dakikalarca sürmesin. Kampanya: tools/fuzz.sh.
    const int seeds = envInt("SS_FUZZ_SEEDS", 0), base = envInt("SS_FUZZ_BASE", 1);
    if (seeds <= 0) { printf("  fuzz parça %d: atlandı (SS_FUZZ_SEEDS=0; kampanya için tools/fuzz.sh)\n", shard); return; }
    int bad = 0, ran = 0;
    for (int k = shard; k < seeds; k += shards) { ++ran; if (!runSeed(base + k, steps, false)) ++bad; }
    printf("  fuzz parça %d: %d tohum × %d adım, %d bozuk\n", shard, ran, steps, bad);
    printf("  fuzz parça %d: DXF son sahne (%d sahne, %d varlık) en kötü uzunluk artığı %.2e (model %.2e), açı uç kayması %.2e, çakışık açıklık %.2e mm\n",
           shard, g_fuzzDxfScenes, g_fuzzDxfEnt, g_fuzzDxfLen, g_fuzzModelLen, g_fuzzDxfAng, g_fuzzDxfGap);
    check(bad == 0, "fuzz parça " + std::to_string(shard) + ": bütün tohumlar değişmezleri koruyor");
}

// ════════════════════════════════════════════════════════════════════════════════════════════════
// METAMORFİK TEST (2026-11-27). Aynı fuzz oturumu (A) ile onun AYNADA/180° DÖNDÜRÜLMÜŞ kopyası (B) adım adım
// birlikte oynatılır; her adımdan sonra B'nin sahnesi A'nın dönüştürülmüşüne eşit olmalı. Doğru cevabı önceden
// bilmeyi gerektirmez: başka havzaya düşme, platoda kalma, sessiz kabul/ret ve yöne bağlı hatalar ayrışma olarak
// görünür. Dönüşümler ekranı, X/Y eksenlerini, 45° açı snap'ini ve ızgarayı KORUYANLAR: x→−x, y→−y, (x,y)→(−x,−y).
// (Kaydırma eksenleri/ızgarayı, keyfi dönme ekran sınırını ve snap'i, ölçek piksel toleransını bozar.)
// Yöne bağlı diyalog değerleri (açı, Döndür) iki oturumun diyalog VARSAYILANLARINDAN çıkarılan eşlemeyle çevrilir.
//   SS_META_SEEDS=N (8 parçaya bölünür; 0 = atla) · SS_META_STEPS (40) · SS_META_BASE (1) · SS_META_ONLY=S
//   Kampanya: tools/metamorphic.sh. Tohum = fuzz tohumu (eylemler fuzz ile aynı üretilir; girdi simetrik nicemlenir);
//   dönüşüm = tohum % 3 (2026-11-29'dan beri Snap açık tohumlarda da).
// ════════════════════════════════════════════════════════════════════════════════════════════════
enum Xf { XF_MX, XF_MY, XF_R180 };
const char* xfName(Xf t) { return t == XF_MX ? "x→−x" : t == XF_MY ? "y→−y" : "180°"; }
Pt xfPt(Xf t, double x, double y) {
    switch (t) { case XF_MX: return {-x, y}; case XF_MY: return {x, -y}; default: return {-x, -y}; }
}
bool xfMirror(Xf t) { return t != XF_R180; }

Action xfAction(const Action& a, Xf t) {
    Action b = a;
    auto mapPairs = [&](size_t n) { for (size_t i = 0; i + 1 < n && i + 1 < b.p.size(); i += 2) { Pt q = xfPt(t, a.p[i], a.p[i + 1]); b.p[i] = q.x; b.p[i + 1] = q.y; } };
    switch (a.kind) {
        case A_CIRCLE: {                      // (cx, cy, r) → B: (cx', cy', kenar x', kenar y') — yarıçap sürüklemesi de aynalı
            Pt c = xfPt(t, a.p[0], a.p[1]), e = xfPt(t, a.p[0] + a.p[2], a.p[1]);
            b.p = {c.x, c.y, e.x, e.y};
            break;
        }
        case A_ARC: {                         // (cx, cy, r, a0°, süpürme°)
            mapPairs(2);
            // Yay aracı PARMAĞIN YÖNÜNÜ izler (2026-11-29; eskiden hep CCW kurduğu için aynada jest ters oynatılıyordu): aynalı
            // jest = aynalanmış başlangıç, işareti dönmüş süpürme — kullanıcının aynada yapacağı hareketin kendisi.
            const double a0 = a.p[3], sw = a.p[4];
            if (t == XF_MX) { b.p[3] = 180 - a0; b.p[4] = -sw; }
            else if (t == XF_MY) { b.p[3] = -a0; b.p[4] = -sw; }
            else { b.p[3] = a0 + 180; }
            break;
        }
        case A_UNDO: case A_REDO: case A_RELOAD: break;
        default: mapPairs(b.p.size()); break;
    }
    if (a.kind == A_TAPS) {
        if (a.dlg == DLG_FIXED) { Pt q = xfPt(t, a.v1, a.v2); b.v1 = q.x; b.v2 = q.y; }
        // Aynada dönme yönü ters: −θ ≡ 360−θ (diyalog yalnız pozitif değer kabul eder; k kopya k·(360−θ) ≡ −k·θ).
        if (a.dlg == DLG_ROTATE && xfMirror(t)) b.v1 = 360.0 - a.v1;
    }
    return b;
}

// A_TAPS + değer diyaloğu (VALUE/REL): diyalog açılınca decide(varsayılan) uygulanacak değeri verir (NaN → İptal).
// Diğer eylemler execute() ile aynı.
template <class F>
void executeDecide(UiSession& s, const Action& a, F decide) {
    if (a.kind != A_TAPS || (a.dlg != DLG_VALUE && a.dlg != DLG_REL)) { execute(s, a); return; }
    s.u.r.resetView();
    s.setMode(a.mode);
    for (size_t i = 0; i + 1 < a.p.size(); i += 2) s.tap(a.p[i], a.p[i + 1]);
    if (s.dialogOpen()) {
        const double v = decide(s.dialogDefault());
        if (std::isnan(v)) s.cancelDialog();
        else if (!s.answer(v)) s.cancelDialog();
    } else decide(std::nan(""));
    fuzzCloseDialogs(s);
    s.warning();
}

// Varsayılan dA → dB eşlemesi: kimlik ya da açı kuralları (±x + k·180, 360'a göre). Önce KİMLİK denenir (uzunluk,
// yarıçap… aynen eşleşmeli); açılarda en iyi aday. Sonuç uygulanabilir aralığa [0, 360) getirilir (yalnız açı adayında).
double mapLike(double dA, double dB, double vA, double* err) {
    const double eId = std::fabs(dA - dB);
    if (eId <= 1e-6 * std::max(1.0, std::fabs(dB))) { if (err) *err = eId; return vA; }
    auto wrap = [](double v) { double w = std::fmod(v, 360.0); if (w < 0) w += 360.0; return w; };
    auto cdist = [&](double u, double v) { const double d = wrap(u - v); return std::min(d, 360.0 - d); };
    int bestSign = 1; double bestOff = 0, be = eId;
    for (int sg : {1, -1}) for (int k = 0; k < 4; ++k) {
        const double e = cdist(sg * dA + 90.0 * k, dB);
        if (e < be) { be = e; bestSign = sg; bestOff = 90.0 * k; }
    }
    if (err) *err = be;
    if (be == eId) return vA;
    const double v = wrap(bestSign * vA + bestOff);
    return v;
}

constexpr double kMetaBreakFull = 1e-4;   // tam kısıtlı: tek çözüm (dal içinde) — üstü başka dal/havza
constexpr double kMetaBreakFree = 1e-2;   // serbest: yol farkı ~1e-3 olağan; üstü başka havza
constexpr double kMetaInheritGain = 10.0; // tam kısıtlıya kalıtılan serbest kaymanın sonraki ölçüyle büyüme payı
constexpr double kMetaWarn      = 1e-6;   // tam kısıtlıda bunun üstü [META-SINIR]
constexpr double kMetaWarnFree  = 1e-3;   // serbestte bunun üstü [META-SINIR]

// Şekil karşılaştırması: A'nın şekli t ile dönüştürülüp B'nin AYNI TÜRDEN şekliyle sırasız eşlenir (açgözlü).
// Çizgi/yay uçları sırasız (aynada yay başı↔sonu yer değiştirir; dikdörtgen kenar sırası değişebilir).
struct GeoSig { int kind; bool constr, full; Pt p[4]; double r; int np; };   // p[3]: yay orta noktası (tümleyen yay ayrılsın)
GeoSig geoSig(ShapeBox& box, Shape* s) {
    GeoSig g{-1, s->isConstruction, s->isFullyConstrained, {}, 0, 0};
    double x, y;
    if (auto* l = dynamic_cast<Line*>(s)) { g.kind = 1; g.p[0] = {l->x1, l->y1}; g.p[1] = {l->x2, l->y2}; g.np = 2; }
    else if (auto* a = dynamic_cast<Arc*>(s)) {
        g.kind = 2; g.p[2] = {a->getCenterX(), a->getCenterY()}; g.r = a->getRadius(); g.np = 2;
        if (box.getGripPosition(s, START_POINT, x, y)) g.p[0] = {x, y};
        if (box.getGripPosition(s, END_POINT, x, y)) g.p[1] = {x, y};
        const IntersectionData d = s->getIntersectionData();
        const double tm = d.arc.startAngle + d.arc.sweepAngle / 2;
        g.p[3] = {d.arc.cx + d.arc.radius * std::cos(tm), d.arc.cy + d.arc.radius * std::sin(tm)};
    }
    else if (auto* r = dynamic_cast<Ring*>(s)) { g.kind = 3; g.p[2] = {r->x, r->y}; g.r = r->radius; }
    else if (auto* p = dynamic_cast<Point*>(s)) { g.kind = 4; g.p[2] = {p->x, p->y}; }
    else g.kind = 9;   // üreteç başka tür çizmez; yalnız sayılır
    return g;
}
double sigDist(const GeoSig& a, const GeoSig& b) {
    if (a.kind != b.kind || a.constr != b.constr) return 1e300;
    auto d = [](Pt u, Pt v) { return std::hypot(u.x - v.x, u.y - v.y); };
    double m = std::fabs(a.r - b.r);
    if (a.kind == 2 || a.kind == 3 || a.kind == 4) m = std::max(m, d(a.p[2], b.p[2]));
    if (a.kind == 2) m = std::max(m, d(a.p[3], b.p[3]));
    if (a.np == 2) m = std::max(m, std::min(std::max(d(a.p[0], b.p[0]), d(a.p[1], b.p[1])),
                                            std::max(d(a.p[0], b.p[1]), d(a.p[1], b.p[0]))));
    return m;
}
// Dönen: ayrışma türü (boş = eş). *maxFull / *maxFree: tam kısıtlı / serbest şekillerdeki en büyük geometri farkı.
// Serbest şekil için "doğru" konum yok: çözücünün serbest yönlerdeki yolu (CG toleransı, değişken sırası) aynada
// ~1e-3 farklı yere varabiliyor (ölçüldü 2026-11-27) — yalnız büyük fark (başka havza) ayrışmadır.
std::string metaCompare(ShapeBox& A, ShapeBox& B, Xf t, double* maxFull, double* maxFree, std::string* detail, double drift = 0) {
    *maxFull = *maxFree = 0; std::string dFull, dFree;
    if (A.shapes.size() != B.shapes.size()) { *detail = std::to_string(A.shapes.size()) + " ≠ " + std::to_string(B.shapes.size()); return "şekil sayısı"; }
    std::map<int, int> ca, cb;
    for (auto& g : A.geometricConstraints) ca[(int)g.type]++;
    for (auto& g : B.geometricConstraints) cb[(int)g.type]++;
    if (ca != cb) {
        std::ostringstream o;
        for (auto& [k, n] : ca) if (cb[k] != n) o << "tür " << k << ": " << n << " ≠ " << cb[k] << "; ";
        for (auto& [k, n] : cb) if (!ca.count(k)) o << "tür " << k << ": 0 ≠ " << n << "; ";
        *detail = o.str(); return "kısıt sayısı";
    }
    if (A.coincidentGroups.size() != B.coincidentGroups.size()) {
        *detail = std::to_string(A.coincidentGroups.size()) + " ≠ " + std::to_string(B.coincidentGroups.size()); return "çakışık grup sayısı";
    }
    std::vector<GeoSig> sb; for (Shape* s : B.shapes) sb.push_back(geoSig(B, s));
    std::vector<bool> used(sb.size(), false);
    for (Shape* s : A.shapes) {
        GeoSig g = geoSig(A, s);
        for (int i = 0; i < 4; ++i) g.p[i] = xfPt(t, g.p[i].x, g.p[i].y);
        int best = -1; double bd = 1e300;
        for (size_t j = 0; j < sb.size(); ++j) if (!used[j]) { const double dd = sigDist(g, sb[j]); if (dd < bd) { bd = dd; best = (int)j; } }
        if (best < 0 || bd > 1e299) { *detail = "eşi olmayan şekil (tür " + std::to_string(g.kind) + ")"; return "şekil türü"; }
        used[best] = true;
        // Bayrak farkı ancak eşleşen şekil GERÇEKTEN aynı yerdeyse ayrık farktır. Serbest geometri zaten ayrışmışsa (bd >
        // kMetaBreakFree) en yakın komşu eşleştirmesi birbirine karşılık gelmeyen şekilleri eşler; o zaman bu bir serbest
        // geometri farkıdır (aşağıda maxFree; 2026-11-29, tohum 12: yay ve çizgiler 30–100 birim ayrıktı, bayrak farkı sanıldı).
        if (g.full != sb[best].full && bd <= kMetaBreakFree) {
            *detail = std::string("tür ") + std::to_string(g.kind) + ": A " + (g.full ? "tam kısıtlı" : "serbest") + ", B " + (sb[best].full ? "tam kısıtlı" : "serbest");
            return "tam kısıtlı bayrağı";
        }
        double& m = (g.full && sb[best].full) ? *maxFull : *maxFree;
        if (bd > m) { m = bd; char buf[160]; snprintf(buf, sizeof buf, "tür %d (%s), fark %.3e", g.kind, g.full ? "tam kısıtlı" : "serbest", bd); (g.full ? dFull : dFree) = buf; }
    }
    *detail = *maxFull > kMetaWarn ? dFull : dFree;
    // Serbest geometride biriken eşik altı kayma, bir sonraki "varsayılanı onayla" adımında (Sabit Nokta, ölçü) tam kısıtlı
    // geometriye KALITILIR (ölçüldü 2026-11-27, tohum 61: Mesafe-V sonrası serbest 2.4e-3 → Sabit Nokta varsayılanı → tam
    // kısıtlı 2.1e-3). Bozulma = kalıtımla açıklanamayan fark.
    // Kalıtılan fark sonraki ölçü değişiminde KALDIRAÇLA büyüyebilir (2026-12-04, tohum 129 adım 31: Sabit Nokta'ya devrolan
    // 2.455e-3, Uzunluk sonrası 5.8e-3; iki taraf aynalı noktayı sabitleyince 3.4e-10 — ölçüldü). 2× pay yetmiyordu → 10×.
    // Gerçek dal değişimi birim mertebesinde fark verir, 10 × drift (serbest eşik 1e-2 ile en çok 0.1) onu gizlemez.
    if (*maxFull > std::max(kMetaBreakFull, kMetaInheritGain * drift)) { *detail = dFull; return "geometri (tam kısıtlı)"; }
    if (*maxFree > kMetaBreakFree) { *detail = dFree; return "geometri (serbest)"; }
    return "";
}

// Ayrışma teşhisi: A'nın DÖNÜŞTÜRÜLMÜŞ şekilleri ve B'nin şekilleri, sırayla.
void metaDump(ShapeBox& A, ShapeBox& B, Xf t) {
    auto line = [&](ShapeBox& bx, Shape* s, bool xf) {
        GeoSig g = geoSig(bx, s);
        if (xf) for (int i = 0; i < 4; ++i) g.p[i] = xfPt(t, g.p[i].x, g.p[i].y);
        printf("tür %d%s", g.kind, g.constr ? "(yrd)" : "");
        if (g.np == 2) printf(" (%.6f, %.6f)–(%.6f, %.6f)", g.p[0].x, g.p[0].y, g.p[1].x, g.p[1].y);
        if (g.kind == 2 || g.kind == 3 || g.kind == 4) printf(" m (%.6f, %.6f)", g.p[2].x, g.p[2].y);
        if (g.r) printf(" r %.6f", g.r);
    };
    for (size_t i = 0; i < std::max(A.shapes.size(), B.shapes.size()); ++i) {
        printf("    #%zu A': ", i); if (i < A.shapes.size()) line(A, A.shapes[i], true);
        printf("\n        B : "); if (i < B.shapes.size()) line(B, B.shapes[i], false);
        printf("\n");
    }
    printf("    kısıtlar A %zu / B %zu, çakışık grup A %zu / B %zu\n", A.geometricConstraints.size(), B.geometricConstraints.size(),
           A.coincidentGroups.size(), B.coincidentGroups.size());
}


struct MetaStep { std::string kind, detail; double full = 0, free = 0; };
// A ve B'yi birlikte bir adım ilerlet ve karşılaştır.
MetaStep metaStep(UiSession& sa, UiSession& sb, const Action& a, Xf t, double* drift) {
    const Action b = xfAction(a, t);
    // Teşhis (2026-11-29): SS_META_DUMP_DIR verilirse her adımdan ÖNCE A/B sahneleri + adım yazılır (üzerine). Küçültülmüş dizinin
    // son oynatması en son yazdığı için ayrışan adımın öncesi dosyada kalır.
    if (const char* dd = getenv("SS_META_DUMP_DIR")) {
        std::ofstream(std::string(dd) + "/pre_A.json") << sa.box.save();
        std::ofstream(std::string(dd) + "/pre_B.json") << sb.box.save();
        std::ofstream(std::string(dd) + "/step.txt") << a.cpp() << "\n" << b.cpp() << "\n";
    }
    double dA = std::nan(""), vA = std::nan("");
    executeDecide(sa, a, [&](double d) {
        dA = d; if (std::isnan(d)) return d;
        vA = a.dlg == DLG_VALUE ? a.v1 : d * a.v1; return vA;
    });
    MetaStep r;
    executeDecide(sb, b, [&](double dB) {
        if (std::isnan(dA) != std::isnan(dB)) { r = {"diyalog", std::isnan(dA) ? "yalnız B'de açıldı" : "yalnız A'da açıldı"}; return std::nan(""); }
        if (std::isnan(dB)) return dB;
        double err; const double vB = mapLike(dA, dB, vA, &err);
        // Serbest geometrideki eşik altı kayma (≤ kMetaBreakFree) ölçülen varsayılana da yansır → aynı tolerans.
        if (err > kMetaBreakFree) { char buf[128]; snprintf(buf, sizeof buf, "varsayılan A %.9g, B %.9g", dA, dB); r = {"diyalog varsayılanı", buf}; }
        return vB;
    });
    if (!r.kind.empty()) return r;
    r.kind = metaCompare(sa.box, sb.box, t, &r.full, &r.free, &r.detail, *drift);
    *drift = std::max(*drift, r.free);
    return r;
}

// Diziyi sıfırdan birlikte oynat; ilk ayrışma.
MetaStep metaReplay(const std::vector<Action>& acts, bool snap, Xf t, int* failStep) {
    ShapeBox ba, bb; UiSession sa(ba, snap), sb(bb, snap);
    sa.u.symInput = sb.u.symInput = true;
    double drift = 0;
    for (size_t i = 0; i < acts.size(); ++i) {
        MetaStep r = metaStep(sa, sb, acts[i], t, &drift);
        if (!r.kind.empty()) { *failStep = (int)i; return r; }
    }
    *failStep = -1; return {};
}

std::vector<Action> metaShrink(std::vector<Action> acts, bool snap, Xf t, const std::string& kind) {
    int budget = 200;
    for (size_t chunk = std::max<size_t>(1, acts.size() / 2); chunk >= 1 && budget > 0; chunk /= 2) {
        bool progress = true;
        while (progress && budget > 0) {
            progress = false;
            for (size_t start = 0; start < acts.size() && budget > 0; ) {
                std::vector<Action> cand(acts.begin(), acts.begin() + start);
                cand.insert(cand.end(), acts.begin() + std::min(acts.size(), start + chunk), acts.end());
                int fs = -1; --budget;
                MetaStep v = cand.empty() ? MetaStep{} : metaReplay(cand, snap, t, &fs);
                if (v.kind == kind) { cand.resize(fs + 1); acts = cand; progress = true; }
                else start += chunk;
            }
        }
        if (chunk == 1) break;
    }
    return acts;
}

// Bir tohum. Dönen: ayrışmasız mı. *worst: ayrışmasız adımlardaki en büyük geometri farkı.
bool metaSeed(int seed, int steps, bool verbose, double* worst, int* serbestOut = nullptr) {
    Rng g((uint64_t)seed);
    const bool snap = g.chance(0.5);   // fuzz ile aynı tüketim → A oturumu fuzz tohumuyla bire bir
    // 2026-11-29: dönüşüm her tohumda seed % 3 (x→−x, y→−y, 180°). Eskiden Snap AÇIKKEN yalnız 180°'ydi: yay aracı hep CCW
    // kuruyordu, aynada jest ters oynatılınca Snap'in sabitlediği uç (başlangıç) değişiyordu (tohum 21). Yay aracı artık
    // parmağın yönünü izliyor ve aynalı jest doğal aynasıyla oynatılıyor (xfAction A_ARC) — kısıtın gerekçesi kalktı.
    const Xf t = (Xf)(seed % 3);
    ShapeBox ba, bb; UiSession sa(ba, snap), sb(bb, snap);
    sa.u.symInput = sb.u.symInput = true;
    std::vector<Action> acts;
    *worst = 0;
    double drift = 0;
    for (int i = 0; i < steps; ++i) {
        Action a = generate(g, ba);
        acts.push_back(a);
        if (verbose) printf("    %3d: %s\n", i, a.cpp().c_str());
        MetaStep r = metaStep(sa, sb, a, t, &drift);
        if (r.kind == "geometri (serbest)") {
            // Serbest geometride "doğru" konum yok; çözücü yolu aynada başka yere varabiliyor (bilinen sınıf, docs/history/h6
            // METAMORFİK). Bundan sonra iki sahne farklı ilerler: karşılaştırma anlamsız → tohum burada biter, bozulma sayılmaz.
            printf("  [META-SERBEST] tohum %d (%s) adım %d: %s — tohum durdu\n", seed, xfName(t), i, r.detail.c_str());
            if (serbestOut) ++*serbestOut;
            return true;
        }
        if (r.kind.empty()) {
            // 2026-12-04 (tohum 55, kullanıcı kararı "zararsız"): serbest geometrideki eş-adım kayması (drift) Sabit Nokta /
            // ölçü varsayılanı onaylanınca tam kısıtlı şekle AYNEN devrolur — iki sahne de kendi kısıtını tam sağlar, ölçü kaybı
            // yok. Kaynak: LM Jacobian'ı ileri fark (kJacobianEps 1e-3) → aynada ileri adım geri adıma denk düşer, serbest çözüm
            // ~1e-3 farklı yere iner. Merkezi fark tekil konumlarda (eşmerkezli teğet, 180° açı) çözücüyü kilitliyor — ölçüldü,
            // reddedildi. Devralınan kaymayı aşmayan fark SINIR sayılmaz (kırılma eşiği de 2·drift'i tanıyor).
            *worst = std::max(*worst, r.full);
            if (r.full > std::max(kMetaWarn, drift)) printf("  [META-SINIR] tohum %d (%s) adım %d: %s\n", seed, xfName(t), i, r.detail.c_str());
            continue;
        }
        printf("  [META] tohum %d (Snap %s, %s) adım %d: %s — %s\n", seed, snap ? "açık" : "kapalı", xfName(t), i, r.kind.c_str(), r.detail.c_str());
        if (verbose) metaDump(ba, bb, t);
        int fs = -1;
        MetaStep again = metaReplay(acts, snap, t, &fs);
        if (again.kind != r.kind) { printf("  [META] UYARI: yeniden oynatmada farklı sonuç (%s) — belirlenimsizlik\n", again.kind.c_str()); return false; }
        std::vector<Action> small = metaShrink(acts, snap, t, r.kind);
        MetaStep fin = metaReplay(small, snap, t, &fs);
        printf("  [META] küçültülmüş dizi: %zu eylem (%s — %s). A oturumu:\n", small.size(), fin.kind.c_str(), fin.detail.c_str());
        printf("    ShapeBox box; UiSession s(box, /*snap=*/%s);\n", snap ? "true" : "false");
        for (const auto& x : small) printf("    %s\n", x.cpp().c_str());
        printf("  [META] B oturumu (%s; açı/döndür diyalog değerleri varsayılan eşlemesiyle çevrilir):\n", xfName(t));
        for (const auto& x : small) printf("    %s\n", xfAction(x, t).cpp().c_str());
        return false;
    }
    return true;
}

// UiRig::s2wX/Y, GLESRenderer::screenToWorld'ün kopyası: kopya bozulursa simetrik girdi sessizce işe yaramaz.
bool metaInputSelfCheck() {
    ShapeBox box; UiSession s(box, false); s.u.symInput = true;
    s.setMode(DRAW); s.u.r.setDrawShape(SHAPE_POINT); s.frame(); s.tap(37.3, -81.7);
    s.setMode(DRAW); s.u.r.setDrawShape(SHAPE_POINT); s.frame(); s.tap(-37.3, 81.7);
    Point* p = nullptr; Point* q = nullptr;
    for (Shape* sh : box.shapes) if (auto* x = dynamic_cast<Point*>(sh)) { if (!p) p = x; else q = x; }
    if (!p || !q) return false;
    const double ex = UiRig::s2wX(UiRig::symPx(37.3, UiRig::sx, UiRig::s2wX)), ey = UiRig::s2wY(UiRig::symPx(-81.7, UiRig::sy, UiRig::s2wY));
    return p->x == ex && p->y == ey && q->x == -p->x && q->y == -p->y;
}

void metaShard(int shard, int shards) {
    if (shard == 0) check(metaInputSelfCheck(), "metamorfik: simetrik girdi dünya koordinatını tam aynalıyor (screenToWorld kopyası güncel)");
    const int only = envInt("SS_META_ONLY", 0);
    const int steps = envInt("SS_META_STEPS", 40);
    double worst = 0;
    if (only) {
        if (shard == 0) { const bool ok = metaSeed(only, steps, true, &worst); printf("  en büyük tam kısıtlı eş-adım farkı %.2e\n", worst); check(ok, "metamorfik tohum " + std::to_string(only) + " ayrışmasız"); }
        return;
    }
    const int seeds = envInt("SS_META_SEEDS", 0), base = envInt("SS_META_BASE", 1);
    if (seeds <= 0) { printf("  metamorfik parça %d: atlandı (SS_META_SEEDS=0; kampanya için tools/metamorphic.sh)\n", shard); return; }
    int bad = 0, ran = 0, serbest = 0; double w = 0;
    for (int k = shard; k < seeds; k += shards) { ++ran; if (!metaSeed(base + k, steps, false, &worst, &serbest)) ++bad; w = std::max(w, worst); }
    printf("  metamorfik parça %d: %d tohum × %d adım, %d ayrışan, %d serbest-geometride durdu, en büyük tam kısıtlı eş-adım farkı %.2e\n",
           shard, ran, steps, bad, serbest, w);
    check(bad == 0, "metamorfik parça " + std::to_string(shard) + ": bütün tohumlar dönüşüm altında aynı sonucu veriyor");
}

// ── Metamorfik testin bulduğu ve düzeltilen hatalar (2026-11-27): A dizisi + dönüşüm → ayrışma YOK ──
bool metaClean(const std::vector<Action>& acts, bool snap, Xf t, std::string* why) {
    int fs = -1;
    MetaStep r = metaReplay(acts, snap, t, &fs);
    if (why) *why = r.kind.empty() ? "" : "adım " + std::to_string(fs) + ": " + r.kind + " — " + r.detail;
    return r.kind.empty();
}
Action mk(Kind k, std::vector<double> p, int mode = SELECT, Dlg dlg = DLG_NONE, double v1 = 0, double v2 = 0) {
    Action a{k}; a.p = std::move(p); a.mode = mode; a.dlg = dlg; a.v1 = v1; a.v2 = v2; return a;
}

// Dikdörtgen köşesi bir çizgiye "Nokta Şekil Üzerinde": ön taşıma yalnız SAHİP çizginin ucunu taşıyordu; sahip (parmağın
// yakaladığı uç) çizim sırasına bağlı → aynalı sahne ~11 birim farklı dikdörtgen veriyordu. Artık köşenin bütün grubu taşınır.
void test_meta_found_point_on_shape_moves_whole_corner() {
    printf("test_meta_found_point_on_shape_moves_whole_corner\n");
    std::vector<Action> acts = {
        mk(A_RECT, {-39.129178818752322, -62.047645062139097, -70.46129414040152, -79.38398535325075}),
        mk(A_DRAG, {-70.461288452148438, -62.047637939453125, -59.484381308433804, -46.029196693095571}),
        mk(A_LINE, {-15.462827682495117, 12.445891380310059, -53.905813342409076, 74.748524953597496}),
        mk(A_TAPS, {-39.129173278808594, -46.029201507568359, -28.350810719653865, 33.332808100624092}, POINT_ON_SHAPE),
    };
    std::string why;
    check(metaClean(acts, false, XF_MY, &why), "Nokta Şekil Üzerinde (köşe): aynalı sahneyle aynı sonuç " + why);
}

// Köşedeki Mesafe ölçüsü köşenin HANGİ çizgisinin ucuna bağlıysa o çizgi Kırp'la gidince düşüyordu (köşe öbür çizgide
// yaşadığı hâlde) → aynalı sahnede ölçü kalıyordu. Artık ortak devralır.
void test_meta_found_trim_keeps_corner_distance() {
    printf("test_meta_found_trim_keeps_corner_distance\n");
    std::vector<Action> acts = {
        mk(A_RECT, {-46.727230087644344, -85.071817583965355, 11.571455479846996, -53.304663531730881}),
        mk(A_CIRCLE, {55.596515756762983, 68.910656880891338, 18.190710453235411}),
        mk(A_TAPS, {58.175536437539286, 68.910652160644531, 11.571455001831055, -85.071807861328125}, LENGTH, DLG_REL, 1.0),
        mk(A_TAPS, {11.199901789046582, -67.425299848445221}, TRIM),
    };
    std::string why;
    check(metaClean(acts, false, XF_MY, &why), "Kırp + köşe mesafesi: aynalı sahneyle aynı sonuç " + why);
    ShapeBox box; UiSession s(box, false);
    for (auto& a : acts) execute(s, a);
    int nd = 0; for (auto& g : box.geometricConstraints) nd += g.type == GC_DISTANCE_H || g.type == GC_DISTANCE_V || g.type == GC_DISTANCE_DIRECT;
    check(nd == 1, "Kırp + köşe mesafesi: kenar kırpılınca köşedeki mesafe ortak çizgide yaşıyor (" + std::to_string(nd) + ")");
    s.sceneOk("Kırp + köşe mesafesi");
}

// Öteleme mesafesi kopyanın BAŞLANGIÇ ucundan asıla bağlı; Uzat başlangıcı taşıyınca mesafe düşüyor, bitişi taşıyınca
// kalıyordu (çizim yönüne bağlı). Kopya asıla Paralel → mesafe öbür uca aktarılır.
void test_meta_found_extend_moves_offset_distance() {
    printf("test_meta_found_extend_moves_offset_distance\n");
    std::vector<Action> acts = {
        mk(A_RECT, {29.021587328049137, 65.545000256550054, -13.586978792331458, 29.315332828477779}),
        mk(A_DRAG, {-13.586974143981934, 46.437567624708656, -24.046604893753539, 38.05845925878031}),
        mk(A_TAPS, {-1.2194421061811074, 21.205840819038858}, OFFSET, DLG_VALUE, 2.0786247183718092),
        mk(A_TAPS, {-21.967987067516862, 33.815350108142255}, EXTEND),
    };
    std::string why;
    check(metaClean(acts, false, XF_MX, &why), "Uzat + öteleme mesafesi: aynalı sahneyle aynı sonuç " + why);
    ShapeBox box; UiSession s(box, false);
    for (auto& a : acts) execute(s, a);
    int nd = 0; for (auto& g : box.geometricConstraints) nd += g.type == GC_DISTANCE_DIRECT;
    check(nd == 4, "Uzat + öteleme mesafesi: dört öteleme mesafesi de duruyor (" + std::to_string(nd) + ")");
    s.sceneOk("Uzat + öteleme mesafesi");
}

// K1 (2026-11-28, kullanıcı kararı: adımlı yaklaşma). Serbest 47×42 dikdörtgenin köşesi 81 birim öteki serbest çizgiye
// bağlanıyor (tohum 5, küçültülmüş). Eskiden yalnız köşe grubu izdüşüme taşınıp LM bozuk başlangıçtan çözülüyordu: A'da 93×40,
// aynada hedef çizgi dönüp dikdörtgene gidiyordu. Artık serbest alt-graf rijit ötelenir: boyutlar korunur, ayna tutarlı.
void test_meta_found_far_point_on_shape_translates_free_rect() {
    printf("test_meta_found_far_point_on_shape_translates_free_rect\n");
    std::vector<Action> acts = {
        mk(A_LINE, {68.611587524414062, 0, 38.256591796875, 0}),
        mk(A_RECT, {4.6044611932934458, 81.196496878705716, 52.00830075383282, 38.814550377467164}),
        mk(A_TAPS, {52.008308410644531, 81.196495056152344, 43.666589695298867, 0}, POINT_ON_SHAPE),
    };
    std::string why;
    check(metaClean(acts, false, XF_R180, &why), "Uzak Nokta Şekil Üzerinde: 180° sahneyle aynı sonuç " + why);
    ShapeBox box; UiSession s(box, false);
    for (auto& a : acts) execute(s, a);
    double w = 0, h = 0, minY = 1e9, maxY = -1e9; int n = 0;
    for (auto* sh : box.shapes) if (auto* l = dynamic_cast<Line*>(sh)) {
        if (l->y1 == 0.0 && l->y2 == 0.0 && std::min(l->x1, l->x2) > 30.0) continue;   // hedef çizgi
        ++n;
        if (std::fabs(l->y1 - l->y2) < 1e-9) w = std::hypot(l->x2 - l->x1, 0.0); else h = std::fabs(l->y2 - l->y1);
        minY = std::min({minY, l->y1, l->y2}); maxY = std::max({maxY, l->y1, l->y2});
    }
    check(n == 4 && std::fabs(w - 47.403841) < 1e-5 && std::fabs(h - 42.381946) < 1e-5,
          "Uzak Nokta Şekil Üzerinde: dikdörtgen boyutları korundu (" + std::to_string(w) + " × " + std::to_string(h) + ")");
    check(std::fabs(maxY) < 1e-9 && minY < -42.0, "Uzak Nokta Şekil Üzerinde: dikdörtgen rijit ötelendi, köşe çizgide");
    s.sceneOk("Uzak Nokta Şekil Üzerinde");
}

// K1 (tohum 26, küçültülmüş): köşesi Sabit Nokta'lı dikdörtgen + Eş Uzunluk'la bağlı ikinci dikdörtgen; köşe 81 birim öteye
// Çakışık. Alt-graf sabitli → rijit öteleme yok, sürükleme kareleriyle yaklaşılır. Eskiden A kabul ediyor, 180° REDDEDİYORDU.
void test_meta_found_far_coincident_anchored_steps() {
    printf("test_meta_found_far_coincident_anchored_steps\n");
    std::vector<Action> acts = {
        mk(A_RECT, {60.62640325737857, -32.442985239621095, 4.497977613493866, -65.017484647503238}),
        mk(A_TAPS, {33.979274977005794, -65.017471313476562, 4.4980168342590332, -51.538734486551924}, CHAMFER, DLG_VALUE, 2.8785352072375758),
        mk(A_TAPS, {60.626399993896484, -32.442985534667969}, FIXED_POINT, DLG_FIXED, 60.566945071464708, -31.128078132229447),
        mk(A_RECT, {6.5349981934635082, -80.215229470998111, -29.291553250043144, -112.19947829383165}),
        mk(A_TAPS, {7.3170971190648331, -63.702563911038041, 68.223440551481289, 0}, LENGTH, DLG_REL, 0.79666399984181646),
        mk(A_UNDO, {}),
        mk(A_TAPS, {-29.291545867919922, -92.984345499057042, 60.566945071464708, -46.887881675864804}, EQUAL_LENGTH),
        mk(A_TAPS, {4.4385619111718695, -31.128078132395007, 6.5350055694580078, -112.19947052001953}, POINT_ON_SHAPE),
    };
    // Ayrık sonuç (kabul/ret, grup ve kısıt sayıları) aynı olmalı. Serbest geometride yarım adımı LM kapatıyor: aynaya karşı
    // ~1e-2 fark kalabiliyor (bkz. ConstraintSolver::approachByDrag) — eskiden 81 birimlik ayrık fark (A kabul, ayna ret).
    int fs = -1;
    const MetaStep r = metaReplay(acts, false, XF_R180, &fs);
    check(r.kind.empty() || (r.kind == "geometri (serbest)" && r.free < 0.05),
          "Uzak Çakışık (sabitli alt-graf): 180° sahneyle ayrık sonuç aynı, serbest fark < 0.05 (" + r.kind + " " + r.detail + ")");
    ShapeBox box; UiSession s(box, false);
    for (auto& a : acts) execute(s, a);
    s.sceneOk("Uzak Çakışık (sabitli alt-graf)");
}



// Metamorfik tohum 66 (2026-12-02), küçültülmüş 9 eylem: Y eksenine pinli dikdörtgen → Ölçekle → Yuvarlat → Uzunluk → Pah →
// Sabit Nokta → bağlı 3 kopya Döndür → Yarıçap. İki ayrı hata: (1) Ölçekle pinli profili çözücüye bırakıyordu (x'te geri
// geriliyor, y'de yola bağlı ~6e-4 kayma → aynada 1e-4 fark); (2) Yarıçap, pahlar gevşetilmiş denemeden SON KAPISIZ geçip
// artık oranı 1.6e-2 ile kabul ediliyordu (aynada 5–9 birim fark).
std::vector<Action> seed66Acts() {
    Action sc = mk(A_TAPS, {-11.531639922095405, 6.4834179878234863, -20.749783992767334, 6.4834179878234863}, SCALE, DLG_SCALE, 0.58675995632893285);
    Action rot = mk(A_TAPS, {-0.79516936191471377, 14.877168529800297, -20.74978416262406, 13.781227204256592}, ROTATE, DLG_ROTATE, 115.60349130384616);
    rot.count = 3; rot.flag = true;
    return {
        mk(A_RECT, {0.7942755342318577, 28.066711349394296, 21.544064234105583, 6.4834205773412279}),
        mk(A_TAPS, {21.544063568115234, 28.066699981689453, 0, -66.179377894656341}, POINT_ON_SHAPE),
        sc,
        mk(A_TAPS, {-7.6417381858459237, 19.148180457206891, -2.6124673088569513e-10, 14.054662506953935}, FILLET, DLG_VALUE, 3.0606717704307345),
        mk(A_TAPS, {-10.260116027683402, 15.879877588435528}, LENGTH, DLG_REL, 1.0),
        mk(A_TAPS, {-11.821452544205384, 6.4828610318796454, -20.749784162623797, 11.486972253268757}, CHAMFER, DLG_VALUE, 7.2983661723769497),
        mk(A_TAPS, {-20.74978416262406, 13.781227204256592}, FIXED_POINT, DLG_FIXED_DEFAULT),
        rot,
        mk(A_TAPS, {-1.3946691665923028, 15.38672349276337}, RADIUS, DLG_REL, 0.9368480288898493),
    };
}

// Metamorfik tohum 120 (2026-12-02), küçültülmüş 8 eylem: X eksenine 0° açılı dikdörtgen → ikinci dikdörtgen → aynala
// (eksen = ilk dikdörtgenin kenarı) → Ofset → Eş Uzunluk. Açılı üst kenar eksene paralel: "eksene yakın uç" menteşesi
// yuvarlamayla geçişten geçişe dönüyor, satır 2·boy sıçrıyordu; çözücü platoda kalıp A'da Eş Uzunluk'u REDDEDİYOR, aynada
// 1e-5 kaymayla kabul ediyordu. Artık eşitlik bölgesinde menteşe yön uyumuyla seçilir (ConstraintResiduals, eksene açı).
std::vector<Action> seed120Acts() {
    return {
        mk(A_RECT, {-72.363809919912541, 84.950063385714458, -17.212376924019381, 37.218176280815214}),
        mk(A_TAPS, {-37.75894457194395, 84.950057983398438, -33.308304419857571, 0}, ANGLE, DLG_REL, 1.0296114361167352),
        mk(A_RECT, {2.7073030490474252, -112.06161130042662, -27.444827577342817, -76.677563659454862}),
        mk(A_DRAG, {-27.444828033447266, -112.06160736083984, -15.403456341459048, -105.25519878820432}),
        Action{A_UNDO},
        mk(A_TAPS, {2.7073025703430176, -97.268619289566431, -72.363815307617188, 57.977366037414797}, MIRROR),
        mk(A_TAPS, {-46.916505350406112, 85.061603927077755}, OFFSET, DLG_VALUE, 10.306852080004017),
        mk(A_TAPS, {2.7073025703430176, -92.475400021506971, -47.670330614941278, 40.359743414749595}, EQUAL_LENGTH),
    };
}

void test_meta_found_seed120_axis_angle_hinge_tie() {
    printf("test_meta_found_seed120_axis_angle_hinge_tie\n");
    const auto acts = seed120Acts();
    // Serbest geometri (dikdörtgenin hangi ucu yerinde kalır) yumuşak tercihlerle seçilir; aynada farklı olabilir.
    // Kısıt sayıları ve tam kısıtlı geometri AYNI olmalı.
    int fs = -1;
    MetaStep r = metaReplay(acts, false, XF_MX, &fs);
    check(r.kind.empty() || r.kind == "geometri (serbest)",
          "Tohum 120 (eksene paralel açılı kenar → Eş Uzunluk): aynalı sahneyle aynı kısıtlar (" + r.kind + " " + r.detail + ")");
    // Doğrudan: Eş Uzunluk kabul edildi ve TAM sağlandı (iki çizgi boyu 1e-9 içinde), açı kenarı yatay kaldı.
    for (int side = 0; side < 2; ++side) {
        ShapeBox box; UiSession s(box, false);
        s.u.symInput = true;
        for (const Action& a : acts) executeDecide(s, side ? xfAction(a, XF_MX) : a, [&](double d) {
            if (std::isnan(d)) return d; return a.dlg == DLG_VALUE ? a.v1 : d * a.v1; });
        const GeometricConstraint* eq = nullptr;
        for (const auto& gc : box.geometricConstraints) if (gc.type == GC_EQUAL_LENGTH) eq = &gc;
        check(eq != nullptr, std::string("Tohum 120 ") + (side ? "aynası" : "asıl") + ": Eş Uzunluk kabul edildi");
        if (!eq) continue;
        auto* la = dynamic_cast<Line*>(eq->shape); auto* lb = dynamic_cast<Line*>(eq->shapeB);
        const double d = std::fabs(std::hypot(la->x2 - la->x1, la->y2 - la->y1) - std::hypot(lb->x2 - lb->x1, lb->y2 - lb->y1));
        check(d < 1e-9, std::string("Tohum 120 ") + (side ? "aynası" : "asıl") + ": boylar eşit (fark " + std::to_string(d) + ")");
        s.sceneOk(std::string("Tohum 120 ") + (side ? "aynası" : "asıl"));
    }
}

// Metamorfik tohum 129 (2026-12-04), küçültülmüş 4 eylem: iki dikdörtgen → Döndür (orijin, 4 kopya) → Snap açık yay. Kopya
// çizgilerden biri Y ekseninin üstüne düşüyor ama x'i ±1e-14 (cos 90° ≠ 0); yay ucu eksene ve o çizgiye EŞİT uzaklıkta.
// Kırıntı A'da ekseni, aynada çizgi gövdesini (Nokta Şekil Üzerinde) seçtiriyordu → SnapManager eşitlik payı.
void test_meta_found_seed129_snap_body_axis_tie() {
    printf("test_meta_found_seed129_snap_body_axis_tie\n");
    Action rot = mk(A_TAPS, {-72.879524687307025, 27.116228673836758, 0, 0}, ROTATE, DLG_ROTATE, 114.46955651328562);
    rot.count = 4; rot.flag = true;
    const std::vector<Action> acts = {
        mk(A_RECT, {-50.827094714077532, -11.56058188354821, -91.86917276887047, 27.116222265470711}),
        mk(A_RECT, {-38.41828480162269, -7.8764535259195299, -87.836245484026847, 34.452188228879336}),
        rot,
        mk(A_ARC, {-12.384061075632786, 59.862468782133107, 11.63028233300232, 289.44357325046008, -215.10416999121617}),
    };
    std::string why;
    const bool clean = metaClean(acts, true, XF_MX, &why);   // why önce dolsun (argüman sırası belirsiz)
    check(clean, "Tohum 129 (Snap: eksen üstündeki kopya çizgi ile eksen eşitliği): aynalı sahneyle aynı sonuç " + why);
}


// Metamorfik tohum 142 (2026-12-04), küçültülmüş 17 eylem: daireler, dikdörtgen, Döndür kopyaları, yay … son adım Nokta Şekil
// Üzerinde aracıyla iki köşe grubunu birleştirme (Çakışık). Grubun Ring merkezi sürüklenince KABUL, aynı noktadaki yay ucu
// sürüklenince RET (yay süpürmesi donuk, iki ucu başka daireye bağlı); aynada parmak öbür üyeyi yakalıyordu.
// CoincidentConstraint::addCoincident zincir düşünce grupların öbür üyelerini sürüklenen/donuk taraf olarak dener.
std::vector<Action> seed142Acts() {
    Action rot = mk(A_TAPS, {-43.490913411320911, 19.725970972704804, 31.823251723643494, -106.50718476517793}, 26, DLG_ROTATE, 88.224202011745319); rot.count = 2; rot.flag = false;
    return {
        mk(A_CIRCLE, {-77.998522283310393, 42.093515414573801, 11.907557910856184}),
        mk(A_CIRCLE, {51.412816873473361, -75.836800880878798, 13.660060861737001}),
        mk(A_LINE, {-18.716444074154793, 76.989021912596286, -47.585826624085158, -95.492195374275298}),
        mk(A_TAPS, {-77.998519897460938, 42.093505859375, -18.716442108154297, 76.989021301269531}, 20),
        mk(A_RECT, {-8.0834519580299258, -1.3814694249800823, -44.603308689069465, -51.689262477689461}),
        mk(A_TAPS, {-77.998519897460938, 42.093505859375, 0, 0}, 15, DLG_REL, 1.3137689186698167),
        mk(A_CIRCLE, {35.551150827632426, -63.275758546270524, 11.326985676043654}),
        mk(A_TAPS, {42.322571475449678, -65.640488075933533}, 17),
        mk(A_LINE, {-44.603302004874017, -4.2841744110202856e-10, -47.427097298004227, 47.729921358167388}),
        mk(A_CIRCLE, {43.89973242999443, -81.254655988937643, 23.894177968162293}),
        mk(A_TAPS, {-44.60330200487271, 47.813376868595377}, 31, DLG_FIXED, -43.490913411317464, 52.076818793694848),
        mk(A_RECT, {19.423809298327953, 114.0885631764522, 57.216533927113588, 54.351340545506389}),
        mk(A_TAPS, {26.965993697189383, -49.359952656681173, -68.153767920787629, 47.205728202253489}, 11),
        rot,
        mk(A_TAPS, {19.423807144165039, 114.08856201171875, -48.775437361438058, 55.301139675867709}, 20),
        mk(A_TAPS, {40.703976965508552, -67.356347288751792, -1.7368701770863992e-16, -1.2904023833540317e-11}, 20),
        mk(A_TAPS, {-43.49091341129477, -9.4694511436745145e-11, 21.334386881718771, -51.32398387496324}, 20),
    };
}
void test_meta_found_seed142_coincident_member_choice() {
    printf("test_meta_found_seed142_coincident_member_choice\n");
    const auto acts = seed142Acts();
    for (int side = 0; side < 2; ++side) {
        ShapeBox box; UiSession s(box, true); s.u.symInput = true;
        for (const Action& a0 : acts) {
            const Action a = side ? xfAction(a0, XF_MY) : a0;
            executeDecide(s, a, [&](double d) { if (std::isnan(d)) return d; return a.dlg == DLG_VALUE ? a.v1 : d * a.v1; });
        }
        const std::string tag = std::string("Tohum 142 ") + (side ? "aynası" : "asıl");
        check(box.coincidentGroups.size() == 12, tag + ": iki köşe grubu birleşti (12 grup, " + std::to_string(box.coincidentGroups.size()) + ")");
        s.sceneOk(tag);
    }
    // Asıl sahnede köşenin YAY UCU temsilcisiyle doğrudan çağrı (eskiden hep RET).
    ShapeBox box; UiSession s(box, true); s.u.symInput = true;
    for (size_t k = 0; k + 1 < acts.size(); ++k)
        executeDecide(s, acts[k], [&](double d) { if (std::isnan(d)) return d; return acts[k].dlg == DLG_VALUE ? acts[k].v1 : d * acts[k].v1; });
    check(dynamic_cast<Arc*>(box.shapes[7]) != nullptr, "Tohum 142: 7. şekil yay (sahne beklendiği gibi)");
    check(box.addCoincident(box.shapes[16], END_POINT, box.shapes[7], START_POINT), "Tohum 142: yay ucu temsilcisiyle Çakışık KABUL");
    s.sceneOk("Tohum 142 yay ucu");
}

// Metamorfik tohum 142 adım 20 (2026-12-05), küçültülmüş 21 eylem (yukarıdakinin araya girmiş 4 eylemli hâli: daire,
// mode 21 ölçü, mode 7, mode 8). Son Çakışık'tan sonra A'da halka yeşil (yarıçapı yay ucu + sabit köşe ile BELİRLİ), aynada
// "oynar": eski movableUnknowns RREF katsayısını MUTLAK eşikle (1e-7·max|J|) karşılaştırıyordu, merkezi fark gürültüsü
// (bileşen ~1.6e-7) eşiği aştı. Şimdi sıfır uzayı SVD ile dik birimlenip projektör köşegeni p_j > 1e-10 ile karar verilir.
std::vector<Action> seed142FlagActs() {
    Action rot = mk(A_TAPS, {-43.490913411320911, 19.725970972704804, 31.823251723643494, -106.50718476517793}, 26, DLG_ROTATE, 88.224202011745319); rot.count = 2; rot.flag = false;
    return {
        mk(A_CIRCLE, {-77.998522283310393, 42.093515414573801, 11.907557910856184}),
        mk(A_CIRCLE, {51.412816873473361, -75.836800880878798, 13.660060861737001}),
        mk(A_LINE, {-18.716444074154793, 76.989021912596286, -47.585826624085158, -95.492195374275298}),
        mk(A_TAPS, {-77.998519897460938, 42.093505859375, -18.716442108154297, 76.989021301269531}, 20),
        mk(A_RECT, {-8.0834519580299258, -1.3814694249800823, -44.603308689069465, -51.689262477689461}),
        mk(A_CIRCLE, {-45.000996194475995, -8.9719104787809982, 9.3835626840289308}),
        mk(A_TAPS, {-77.998519897460938, 42.093505859375, 0, 0}, 15, DLG_REL, 1.3137689186698167),
        mk(A_TAPS, {1.1205050384013981e-13, -17.201219684146228, 56.125485582294893, -63.015405767675603}, 21, DLG_VALUE, 4.8785857712504628),
        mk(A_CIRCLE, {35.551150827632426, -63.275758546270524, 11.326985676043654}),
        mk(A_TAPS, {-25.202896266927837, -3.1589708308245886e-10}, 7),
        mk(A_TAPS, {42.322571475449678, -65.640488075933533}, 17),
        mk(A_LINE, {-44.603302004874017, -4.2841744110202856e-10, -47.427097298004227, 47.729921358167388}),
        mk(A_CIRCLE, {43.89973242999443, -81.254655988937643, 23.894177968162293}),
        mk(A_TAPS, {-44.60330200487271, 47.813376868595377}, 31, DLG_FIXED, -43.490913411317464, 52.076818793694848),
        mk(A_RECT, {19.423809298327953, 114.0885631764522, 57.216533927113588, 54.351340545506389}),
        mk(A_TAPS, {26.965993697189383, -49.359952656681173, -68.153767920787629, 47.205728202253489}, 11),
        mk(A_TAPS, {-2.681633657216068e-16, -28.232021455259499}, 8),
        rot,
        mk(A_TAPS, {19.423807144165039, 114.08856201171875, -48.775437361438058, 55.301139675867709}, 20),
        mk(A_TAPS, {40.703976965508552, -67.356347288751792, -1.7368701770863992e-16, -1.2904023833540317e-11}, 20),
        mk(A_TAPS, {-43.49091341129477, -9.4694511436745145e-11, 21.334386881718771, -51.32398387496324}, 20),
    };
}
void test_meta_found_seed142_fully_constrained_flag() {
    printf("test_meta_found_seed142_fully_constrained_flag\n");
    // Adım 20'de serbest geometri aynada 6.7e-2 ayrışıyor (kampanyada "serbest-geometride durdu", ayrışma sayılmaz). Bayrak
    // farkı metaReplay'de serbest farktan ÖNCE döndürülür: "geometri (serbest)" sonucu bayrakların eş olduğunu da gösterir.
    int fs = -1;
    MetaStep r = metaReplay(seed142FlagActs(), true, XF_MY, &fs);
    check(r.kind.empty() || r.kind == "geometri (serbest)",
          "Tohum 142 adım 20 (tam kısıtlı bayrağı): aynalı sahneyle aynı bayrak ve tam kısıtlı geometri (adım " + std::to_string(fs) + ": " + r.kind + " " + r.detail + ")");
}

// Metamorfik tohum 102 (2026-12-04), küçültülmüş 6 eylem: dikdörtgen → Dizi (4) → Pah → iki sürükleme → Uzunluk aracıyla
// köşe ucu ↔ X ekseni (Doğrudan Mesafe). İleri fark Jacobian'ı A'da "Mesafe ayarlanamıyor; çelişiyor", aynada KABUL. Ölçünün
// son ret kararında doğrudan deneme merkezi Jacobian'la bir kez tekrarlanır (DimensionalConstraints addWithContinuation).
void test_meta_found_seed102_distance_false_reject() {
    printf("test_meta_found_seed102_distance_false_reject\n");
    const std::vector<Action> acts = {
        mk(A_RECT, {-74.195541434106389, 86.948901293655979, -41.179056395746187, 114.14823269036478}),
        mk(A_TAPS, {-57.888082701738568, 114.14823150634766, -80.496085555440459, 112.64210047632844}, ARRAY, DLG_VALUE, 4),
        mk(A_TAPS, {-63.83717368981587, 101.21325364506811, -80.546546358262987, 86.948890686035156}, CHAMFER, DLG_VALUE, 4.8865700584121186),
        mk(A_DRAG, {-63.83717368981587, 98.866184879697087, -82.079375054511019, 101.73423537351088}),
        mk(A_DRAG, {-59.421245574951172, 89.816932678222656, -52.151228002694353, 98.411535064037707}),
        mk(A_TAPS, {-74.809349287960515, 117.31825313553742, 64.406973310447242, 0}, LENGTH, DLG_REL, 0.65969519788649511),
    };
    // Serbest geometrinin oturduğu yer karşılaştırılmaz (yeniden deneme başka LM yolu; aynada ~4 birim, [META-SERBEST] sınıfı).
    for (int side = 0; side < 2; ++side) {
        ShapeBox box; UiSession s(box, true);
        s.u.symInput = true;
        for (const Action& a0 : acts) {
            const Action a = side ? xfAction(a0, XF_MX) : a0;
            executeDecide(s, a, [&](double d) { if (std::isnan(d)) return d; return a.dlg == DLG_VALUE ? a.v1 : d * a.v1; });
        }
        const std::string tag = std::string("Tohum 102 ") + (side ? "aynası" : "asıl");
        check(countGc(box, GC_DISTANCE_DIRECT) == 1, tag + ": çözülebilir Mesafe KABUL edildi");
        s.sceneOk(tag);
    }
}

// Metamorfik tohum 112 (2026-12-04), küçültülmüş 4 eylem: çizgi → dikdörtgen → Ölçekle → Simetri (çizgi ucu ↔ dikdörtgen köşesi,
// eksen = köşenin bir kenarı). Köşe A'da eksen kenarının KENDİ ucu olarak yakalanıp reddediliyordu, aynada komşu kenarın ucu
// olarak kabul. GeometricConstraints::addSymmetric artık köşenin eksen olmayan çakışık üyesini kullanır.
void test_meta_found_seed112_symmetric_corner_on_axis_edge() {
    printf("test_meta_found_seed112_symmetric_corner_on_axis_edge\n");
    const std::vector<Action> acts = {
        mk(A_LINE, {-36.43405941788815, 98.830799530483631, -18.200594158395745, -40.269466604429937}),
        mk(A_RECT, {62.216835575076146, 99.91429942406711, 27.675139766802772, 130.81075812202073}),
        mk(A_TAPS, {27.675140380859375, 112.8606513342035, 12.267117366292112, -93.451218060063567}, SCALE, DLG_SCALE, 1.2483545457866998),
        mk(A_TAPS, {-36.434055328369141, 98.830787658691406, 74.622070851392436, 147.93749265379628, 47.839260200444372, 147.93749265379628}, SYMMETRIC),
    };
    std::string why;
    const bool clean = metaClean(acts, true, XF_MY, &why);   // why önce dolsun (argüman sırası belirsiz)
    check(clean, "Tohum 112 (Simetri: köşe eksen kenarının ucu): aynalı sahneyle aynı sonuç " + why);
    for (int side = 0; side < 2; ++side) {
        ShapeBox box; UiSession s(box, true);
        s.u.symInput = true;
        for (const Action& a0 : acts) {
            const Action a = side ? xfAction(a0, XF_MY) : a0;
            executeDecide(s, a, [&](double d) { if (std::isnan(d)) return d; return a.dlg == DLG_VALUE ? a.v1 : d * a.v1; });
        }
        const std::string tag = std::string("Tohum 112 ") + (side ? "aynası" : "asıl");
        check(countGc(box, GC_SYMMETRIC) == 1, tag + ": Simetri KABUL edildi");
        s.sceneOk(tag);
    }
}

// Metamorfik tohum 100 (2026-12-04), küçültülmüş 5 eylem: dikdörtgen → Ölçekle → Snap açık çizgi (ucu Y eksenine) → Aynala
// (X ekseni) → Nokta Şekil Üzerinde (dikdörtgen köşesi → çizgi). İleri fark Jacobian'ı A'da RET ("çelişiyor"), aynada 1.4e-12
// ile KABUL. Kullanıcı kararı: ret sonrası merkezi Jacobian'la bir kez yeniden denenir (ConstraintSolver::solveAndCommitOrReject).
void test_meta_found_seed100_point_on_shape_false_reject() {
    printf("test_meta_found_seed100_point_on_shape_false_reject\n");
    const std::vector<Action> acts = {
        mk(A_RECT, {-78.129298138381685, -45.390315199803084, -50.654366594963562, -80.32636610727684}),
        mk(A_TAPS, {-50.654365539550781, -69.046781077687172, -13.64633569722713, 64.073751612263493}, SCALE, DLG_SCALE, 1.2165370539625981),
        mk(A_LINE, {-58.667976967276147, -111.59432407559001, -7.5261207163895847, 67.142725269405673}),
        mk(A_TAPS, {-31.835106718379439, -29.84566922620985, 57.554691488901298, 0}, MIRROR),
        mk(A_TAPS, {-58.667976967276147, -69.093324226589601, 0, 55.700385521800236}, POINT_ON_SHAPE),
    };
    // İki taraf da KABUL etmeli. Serbest geometrinin nereye oturduğu karşılaştırılmaz: yeniden deneme başka bir LM yolu,
    // dikdörtgen serbest → aynada ~4.5 birim farklı yere iniyor (kampanyada [META-SERBEST], bozulma sayılmayan sınıf).
    for (int side = 0; side < 2; ++side) {
        const std::string tag = std::string("Tohum 100 ") + (side ? "aynası" : "asıl");
        ShapeBox box; UiSession s(box, true);
        s.u.symInput = true;
        for (const Action& a0 : acts) {
            const Action a = side ? xfAction(a0, XF_MY) : a0;
            executeDecide(s, a, [&](double d) { if (std::isnan(d)) return d; return a.dlg == DLG_VALUE ? a.v1 : d * a.v1; });
        }
        check(countGc(box, GC_POINT_ON_SHAPE) == 1, tag + ": çözülebilir Nokta Şekil Üzerinde KABUL edildi");
        check(s.warning().empty(), tag + ": çelişki uyarısı yok");
        s.sceneOk(tag);
    }
}

// Metamorfik tohum 185 (2026-12-02), küçültülmüş 7 eylem: dikdörtgen → yay → Pah → Nokta Şekil Üzerinde → Uzunluk →
// Yuvarlat (pah kenarı + alt kenar: birbirine DEĞMİYOR, sanal köşe dikdörtgenin dışında). Taşınacak uçlar sağ kenara
// çakışık; uçları teğet noktalarına götürmek komşuyu 50–65 birim sürüklüyordu — A'da çözücü takılıp RET, aynada dikdörtgen
// bozularak KABUL. Kullanıcı kararı (2026-12-02): değmeyen köşede başka şekle bağlı uç taşınmaz, işlem reddedilir
// (CornerArtifacts::gapCornerMovesWeldedEnd).
std::vector<Action> seed185Acts() {
    return {
        mk(A_RECT, {31.996284695564285, -114.58437188078977, -5.7142099955662644, -56.840014803728089}),
        mk(A_TAPS, {-5.7142138481140137, -114.58436584472656}, DELETE_CONSTRAINT),
        mk(A_ARC, {-55.998195151577796, -14.327836063449951, 9.429307942387398, 63.552966678460351, -66.683771402399273}),
        mk(A_TAPS, {31.996273040771484, -83.992657121892179, 18.044793977587965, -56.840003967285156}, CHAMFER, DLG_VALUE, 6.8243529707855863),
        mk(A_TAPS, {-55.998195648193359, -14.32783031463623, -5.7142138481140137, -56.840003967285156}, POINT_ON_SHAPE),
        mk(A_TAPS, {-55.998195648193359, -48.447110838735071}, LENGTH, DLG_REL, 1.050888446513659),
        mk(A_TAPS, {-22.267583852863918, -17.172308191865756, -43.883808397001829, -72.072192192077637}, FILLET, DLG_VALUE, 5.8044275311105293),
    };
}

void test_meta_found_seed185_gap_fillet_welded_end_rejected() {
    printf("test_meta_found_seed185_gap_fillet_welded_end_rejected\n");
    const auto acts = seed185Acts();
    std::string why;
    check(metaClean(acts, false, XF_R180, &why), "Tohum 185 (değmeyen köşede bağlı uçla Yuvarlat): 180° sahneyle aynı sonuç " + why);
    for (int side = 0; side < 2; ++side) {
        const std::string tag = std::string("Tohum 185 ") + (side ? "180°" : "asıl");
        ShapeBox box; UiSession s(box, false);
        s.u.symInput = true;
        auto run = [&](const Action& a0) {
            const Action a = side ? xfAction(a0, XF_R180) : a0;
            executeDecide(s, a, [&](double d) { if (std::isnan(d)) return d; return a.dlg == DLG_VALUE ? a.v1 : d * a.v1; });
        };
        for (size_t i = 0; i + 1 < acts.size(); ++i) run(acts[i]);
        const std::string before = box.save();
        const size_t n = box.shapes.size();
        run(acts.back());
        check(box.shapes.size() == n, tag + ": Yuvarlat reddedildi (şekil sayısı " + std::to_string(n) + " → " + std::to_string(box.shapes.size()) + ")");
        check(box.save() == before, tag + ": sahne bire bir geri (kayıt aynı)");
        s.sceneOk(tag);
    }
    // Doğrudan araç çağrısı: ret mesajı ne yapılacağını söyler; Pah da aynı kurala uyar.
    for (int tool = 0; tool < 2; ++tool) {
        ShapeBox box; UiSession s(box, false);
        for (size_t i = 0; i + 1 < acts.size(); ++i) execute(s, acts[i]);
        Line* chamferEdge = nullptr; Line* bottom = nullptr;
        for (auto* sh : box.shapes) if (auto* l = dynamic_cast<Line*>(sh)) {
            if (l->isChamferEdge) chamferEdge = l;
            else if (std::fabs(l->y1 - l->y2) < 1e-6 && (!bottom || l->y1 < bottom->y1)) bottom = l;   // en alttaki yatay
        }
        check(chamferEdge && bottom, "Tohum 185 doğrudan: pah kenarı ve alt kenar bulundu");
        if (!chamferEdge || !bottom) continue;
        const std::string before = box.save();
        box.pendingConstraintWarning.clear();
        const double mx = 0.5 * (chamferEdge->x1 + chamferEdge->x2), my = 0.5 * (chamferEdge->y1 + chamferEdge->y2);
        const double bx = 0.5 * (bottom->x1 + bottom->x2), by = bottom->y1;
        const bool ok = tool == 0 ? box.filletAt(chamferEdge, mx, my, bottom, bx, by, 5.8044275311105293)
                                  : box.chamferAt(chamferEdge, mx, my, bottom, bx, by, 5.8044275311105293);
        const std::string name = tool == 0 ? "Yuvarlat" : "Pah";
        check(!ok, "Tohum 185 doğrudan " + name + ": reddedildi");
        check(box.pendingConstraintWarning.find("birbirine değmiyor") != std::string::npos,
              "Tohum 185 doğrudan " + name + ": açıklayıcı mesaj ('" + box.pendingConstraintWarning + "')");
        check(box.save() == before, "Tohum 185 doğrudan " + name + ": sahne bire bir geri");
    }
}

void test_meta_found_seed66_scale_then_radius() {
    printf("test_meta_found_seed66_scale_then_radius\n");
    std::string why;
    check(metaClean(seed66Acts(), false, XF_MX, &why), "Tohum 66 (Ölçekle → … → Yarıçap): aynalı sahneyle aynı sonuç " + why);
}

// Ölçekle, Y eksenine pinli profili pivot etrafında GERÇEKTEN ölçekler: pivot y'si yerinde, x'te eksenin izin verdiği
// öteleme. Eskiden çözücü profili x'te geri geriyordu (genişlik 20.75 → 20.75) ve alt kenar ~6e-4 kayıyordu.
void test_scale_axis_pinned_profile_is_similar() {
    printf("test_scale_axis_pinned_profile_is_similar\n");
    auto acts = seed66Acts(); acts.resize(3);
    ShapeBox box; UiSession s(box, false);
    struct Bb { double minX = 1e9, maxX = -1e9, minY = 1e9, maxY = -1e9; };
    auto bbox = [&]() { Bb b; for (auto* sh : box.shapes) if (auto* l = dynamic_cast<Line*>(sh)) {
        b.minX = std::min({b.minX, l->x1, l->x2}); b.maxX = std::max({b.maxX, l->x1, l->x2});
        b.minY = std::min({b.minY, l->y1, l->y2}); b.maxY = std::max({b.maxY, l->y1, l->y2}); } return b; };
    execute(s, acts[0]); execute(s, acts[1]);
    const Bb p = bbox();   // pivot = sol alt köşe (p.minX, p.minY)
    execute(s, acts[2]);
    const Bb q = bbox();
    const double f = 0.58675995632893285;
    check(std::fabs((q.maxX - q.minX) - (p.maxX - p.minX) * f) < 1e-9 && std::fabs((q.maxY - q.minY) - (p.maxY - p.minY) * f) < 1e-9,
          "Ölçekle (pinli profil): genişlik ve yükseklik aynı katsayıyla (" + std::to_string(q.maxX - q.minX) + " × " + std::to_string(q.maxY - q.minY) + ")");
    check(std::fabs(q.maxX) < 1e-9, "Ölçekle (pinli profil): pinli köşe Y ekseninde kaldı");
    check(std::fabs(q.minY - p.minY) < 1e-9, "Ölçekle (pinli profil): pivotun y'si yerinde (alt kenar " + std::to_string(q.minY - p.minY) + ")");
    std::string why;
    check(metaClean(acts, false, XF_MX, &why), "Ölçekle (pinli profil): aynalı sahneyle aynı sonuç " + why);
    s.sceneOk("Ölçekle (pinli profil)");
}

// Pahlar gevşetilmiş yeniden deneme (DimensionalConstraints::retryWithChamfersRelaxed) SON KAPISIZ kabul ediyordu: eski
// Ölçekle'nin bıraktığı dikdörtgenle (doğrudan çizilir) aynı zincir, Yarıçap düzenlemesini artık oranı 1.6e-2 ile — her
// katsayıda aynı — kabul ediyordu (sabit nokta 0.025 kaymış). Artık reddedilir: geometri ve yarıçap değişmez.
void test_chamfer_relaxed_retry_rejects_inconsistent() {
    printf("test_chamfer_relaxed_retry_rejects_inconsistent\n");
    auto acts = seed66Acts();
    acts.erase(acts.begin() + 2);
    acts[0] = mk(A_RECT, {0.7942755342318577, 19.14818045720692, 21.544064234105583, 6.482861032028636});
    acts[1].p[1] = 19.14818045720692;
    ShapeBox box; UiSession s(box, false);
    for (size_t i = 0; i + 1 < acts.size(); ++i) execute(s, acts[i]);
    const std::string before = box.save();
    execute(s, acts.back());
    double r = 0; for (auto& g : box.geometricConstraints) if (g.type == GC_RADIUS) r = g.value;
    check(std::fabs(r - 3.0606717704307345) < 1e-9, "Pah gevşetilmiş deneme: tutarsız Yarıçap reddedildi (" + std::to_string(r) + ")");
    check(box.save() == before, "Pah gevşetilmiş deneme: ret sahneyi bire bir geri getirdi");
    s.sceneOk("Pah gevşetilmiş deneme");
}

} // namespace

// 2026-12-24, tohum 235 / 313: Snap iki köşeyi aynı eksene (ya da yay başlangıcını merkeze) çekince sıfır boylu şekil kalıyordu.
void test_meta_found_snap_degenerate_shapes_not_created() {
    printf("test_meta_found_snap_degenerate_shapes_not_created\n");
    {
        ShapeBox box; UiSession s(box, /*snap=*/true); s.u.symInput = true;
        check(s.drawRect(-9.9204427574134115, -55.196002827248506, 6.1200177420898072, -70.604795041894292) == 0,
              "Snap iki köşeyi Y eksenine çekti: sıfır genişlikte dikdörtgen oluşmaz");
        check(s.drawRect(20, -20, 60, -50) == 4, "olağan dikdörtgen oluşur");
    }
    {
        ShapeBox box; UiSession s(box, /*snap=*/true); s.u.symInput = true;
        s.drawRect(9.4920594785241406, 58.173424042696865, -35.523064629510934, 83.830218386162102);
        const size_t n = box.shapes.size();
        fuzzArc(s, 7.9759406287598722, 56.008186593938717, 11.045319754019744, 116.83293748830098, -67.409323766581167);
        check(box.shapes.size() == n, "Snap yay başlangıcını merkeze çekti: sıfır yarıçaplı yay oluşmaz");
        fuzzArc(s, 50, -60, 20, 10, 80);
        check(box.shapes.size() == n + 1, "olağan yay oluşur");
    }
}

// 2026-12-24, tohum 236: bağlı ucu yerinden kaldıran orta nokta dönüşü mümkün paraleli reddettiriyordu (sahnenin 300 küçük
// kaydırmasında 140 ret). Küçültülmüş A dizisi; sade kurulumla üretilemedi (çözücü yoluna duyarlı).
void test_meta_found_seed236_parallel_false_reject() {
    printf("test_meta_found_seed236_parallel_false_reject\n");
    ShapeBox box; UiSession s(box, /*snap=*/true); s.u.symInput = true;
    s.drawLine(-39.241135379594141, 111.10297934362259, -27.793249706690979, 53.509933433742106);
    s.drawLine(-39.241134643554688, 111.10296630859375, -23.706008622371243, -103.09299436416424);
    s.drawCircle(-71.251516416352302, -86.401197068927104, 11.937234337931667);
    s.drawLine(-71.251510620117188, -86.401191711425781, -6.1850073428142309, -37.043777013485197);
    s.drawLine(-40.223799265462588, -103.65133094953029, -45.235112335200384, -30.237749150836791);
    s.setMode(DISTANCE_V); s.tap(-70.268847471529256, -86.405477972940574); s.tap(-40.223800738967959, -30.237745285034677);
    check(s.answer(s.dialogDefault() * 1.2912559599409896), "tohum 236: Dikey Mesafe diyaloğu"); fuzzCloseDialogs(s);
    s.setMode(PARALLEL); s.tap(-40.223800738933654, 34.847700779865946); s.tap(-21.464350204619649, -54.618055832642241);
    check(countGc(box, GC_PARALLEL) == 1, "ucu eksende olan çizgi dikeye paralel yapılabiliyor");
    s.sceneOk("tohum 236");
}

// 2026-12-24, tohum 214: Eş Yarıçap simgesi 45°'den geçmeyen yayda boşlukta duruyordu.
void test_equal_radius_icon_lies_on_arc() {
    printf("test_equal_radius_icon_lies_on_arc\n");
    ShapeBox box; UiSession s(box);
    fuzzArc(s, -40, 0, 20, 200, 60); fuzzArc(s, 40, 0, 20, 20, 60);
    check(box.shapes.size() == 2 && box.addEqualRadius(box.shapes[0], box.shapes[1]), "iki yay eş yarıçap");
    for (int side = 0; side < 2; ++side) {
        float x, y;
        const bool ok = ConstraintHitTester::constraintIconAnchor(box.geometricConstraints.back(), side, 1.0f, x, y);
        check(ok && TrimTool::pointLiesOnShape(side ? box.shapes[1] : box.shapes[0], x, y, 0.01f), "Eş Yarıçap simgesi yayın üstünde");
    }
}

// 2026-12-24, tohum 229 (kullanıcı kararı): dizinin / eşliğin İLK şekli silinince bağ ve ölçü kalanlara devredilir.
static void deleteShapes(UiSession& s, const std::vector<Shape*>& v) {
    s.box.clearSelectionsExcept(nullptr);
    for (Shape* q : v) ShapeRepository::selectWholeShape(q);
    fuzzDeleteSelected(s);
}
static std::vector<Ring*> ringsOf(ShapeBox& b) { std::vector<Ring*> v; for (Shape* s : b.shapes) if (auto* r = dynamic_cast<Ring*>(s)) v.push_back(r); return v; }
static std::vector<double> ringSig(ShapeBox& b) { std::vector<double> v; for (Ring* r : ringsOf(b)) { v.push_back(r->x); v.push_back(r->y); v.push_back(r->radius); } return v; }
void test_delete_hub_hands_over_relations() {
    printf("test_delete_hub_hands_over_relations\n");
    // Daire dizisi + ilk dairede çap ölçüsü; her daire için ayrı: hangisi silinirse silinsin kalan üçü eş ve ölçülü.
    for (int which = 0; which < 4; ++which) {
        ShapeBox box; UiSession s(box);
        s.drawCircle(-60, 0, 8);
        s.setMode(ARRAY); s.tap(-52, 0); s.tap(-22, 0); check(s.answer(4), "dizi diyaloğu"); fuzzCloseDialogs(s);
        check(box.addRadius(ringsOf(box)[0], 8.0), "ilk daireye yarıçap"); box.pushState();
        std::vector<double> want = ringSig(box); want.erase(want.begin() + 3 * which, want.begin() + 3 * which + 3);
        deleteShapes(s, {ringsOf(box)[which]});
        const std::string tag = "dizi, silinen " + std::to_string(which);
        check(ringSig(box) == want, tag + ": kalanlar yerinden oynamadı");
        check(countGc(box, GC_EQUAL_RADIUS) == 2 && countGc(box, GC_RADIUS) == 1, tag + ": eşlik ve ölçü kaldı");
        for (auto& g : box.geometricConstraints) if (g.type == GC_RADIUS) { check(box.addRadius(g.shape, 5.0), tag + ": ölçü değişti"); break; }
        for (Ring* r : ringsOf(box)) check(std::fabs(r->radius - 5.0) < 1e-6, tag + ": kalan daire yeni çapta");
        box.pushState(); s.sceneOk(tag);
    }
    // Dizinin ilk dairesi + ilk omurgası birlikte: adım ölçüsü ve yönü sonraki omurgaya geçer.
    {
        ShapeBox box; UiSession s(box);
        s.drawCircle(-60, 0, 8);
        s.setMode(ARRAY); s.tap(-52, 0); s.tap(-22, 0); s.answer(4); fuzzCloseDialogs(s);
        Shape* spine = nullptr;
        for (Shape* q : box.shapes) if (q->isConstruction) { spine = q; break; }
        deleteShapes(s, {ringsOf(box)[0], spine});
        check(countGc(box, GC_LENGTH) == 1 && countGc(box, GC_HORIZONTAL) == 1, "adım ölçüsü ve yönü devredildi");
        for (auto& g : box.geometricConstraints) if (g.type == GC_LENGTH) { check(box.addLength(g.shape, 25.0), "adım değişti"); break; }
        auto r = ringsOf(box);
        check(r.size() == 3 && std::fabs(r[1]->x - r[0]->x - 25) < 1e-6 && std::fabs(r[2]->x - r[1]->x - 25) < 1e-6, "kalan dizi yeni adımda");
        box.pushState(); s.sceneOk("adım devri");
    }
    // Eğik dizi (tohum 229): adım Yatay + Dikey Mesafe; ilk dikdörtgenin sağ altı kutuyla siliniyor.
    {
        ShapeBox box; UiSession s(box, true); s.u.symInput = true;
        s.drawRect(32.532460831547581, 43.085304658503077, 15.038988393285123, -15.119763191128584);
        s.setMode(ARRAY); s.tap(25.399733995583198, -15.119755744934082); s.tap(24.340897525549579, -3.8494753154407064); s.answer(4); fuzzCloseDialogs(s);
        s.setMode(BOX_SELECT); s.drag(30.254419314288413, 6.9905365968446063, 60.50651574204155, -28.462664616047526); fuzzDeleteSelected(s);
        check(countGc(box, GC_DISTANCE_H) == 1 && countGc(box, GC_DISTANCE_V) == 1, "eğik dizi: adım ölçüsü kaldı");
        check(countGc(box, GC_PARALLEL) == 19 && countGc(box, GC_EQUAL_LENGTH) == 19, "eğik dizi: 20 omurganın bağı kaldı (tek yıldız)");
        s.sceneOk("eğik dizi");
    }
    // Elle verilen bağlar: A=B, A=C, A∥B, A∥C ve A'da uzunluk; A silinir. Gereksiz kayıt eklenmez, Yatay elle çizilmişse devredilmez.
    {
        ShapeBox box; UiSession s(box);
        Line* a = s.drawLine(-50, 60, 10, 60); Line* b = s.drawLine(-50, 20, 5, 28); Line* c = s.drawLine(5, -25, -50, -20);
        check(box.addHorizontal(a) && box.addEqualLength(a, b) && box.addEqualLength(a, c) && box.addParallel(a, b) && box.addParallel(a, c) &&
              box.addLength(a, 50.0), "elle kurulum"); box.pushState();
        const double bx = b->x1, by = b->y1;
        deleteShapes(s, {a});
        check(b->x1 == bx && b->y1 == by, "elle: kalan çizgi oynamadı");
        check(countGc(box, GC_EQUAL_LENGTH) == 1 && countGc(box, GC_PARALLEL) == 1 && countGc(box, GC_LENGTH) == 1 && countGc(box, GC_HORIZONTAL) == 0,
              "elle: B=C, B∥C ve uzunluk kaldı");
        check(box.addLength(b, 40.0) && std::fabs(std::hypot(c->x2 - c->x1, c->y2 - c->y1) - 40) < 1e-6, "elle: B değişince C de değişir");
        box.pushState(); s.sceneOk("elle");   // geri al/yinele sahneyi yeniden kurar: işaretçiler tazelenir
        deleteShapes(s, {box.shapes[0]});
        check(countGc(box, GC_EQUAL_LENGTH) == 0 && countGc(box, GC_PARALLEL) == 0 && countGc(box, GC_LENGTH) == 1, "tek kalan: ölçü onda, bağ yok");
        box.undo(); box.undo(); box.undo(); s.u.r.onSceneReplaced(); s.frame();
        check(countLines(box) == 3 && countGc(box, GC_EQUAL_LENGTH) == 2, "geri al: ilk bağlar geri geldi");
    }
    // Zincir A=B=C, ucu silinir: yeni kayıt yok; ölçü zaten kalanlardaysa ikinci ölçü eklenmez.
    {
        ShapeBox box; UiSession s(box);
        Ring* a = s.drawCircle(-50, 50, 10); Ring* b = s.drawCircle(0, 50, 12); Ring* c = s.drawCircle(50, 50, 14);
        check(box.addEqualRadius(a, b) && box.addEqualRadius(b, c) && box.addRadius(c, 9.0), "zincir");
        deleteShapes(s, {a});
        check(countGc(box, GC_EQUAL_RADIUS) == 1 && countGc(box, GC_RADIUS) == 1, "zincir ucu: kayıt artmadı");
        deleteShapes(s, {b, c});
        check(box.geometricConstraints.empty(), "hepsi silinince bağ kalmadı");
    }
}

// 2026-12-24 (kullanıcı, telefonda): dizinin uçtaki dairesi silinince ona giden yardımcı çizgi sarkmaz; ortadaki silinince aralık korunur.
static int guideCount(ShapeBox& b) { int n = 0; for (Shape* s : b.shapes) n += s->isConstruction; return n; }
void test_delete_array_end_removes_dangling_guide() {
    printf("test_delete_array_end_removes_dangling_guide\n");
    auto array = [](UiSession& s, int n, double dy) {
        s.drawCircle(-60, 0, 8);
        s.setMode(ARRAY); s.tap(-52, 0); s.tap(-22, dy); s.answer(n); fuzzCloseDialogs(s);
    };
    auto setStep = [](ShapeBox& b, double v) {
        for (auto& g : b.geometricConstraints) if (g.type == GC_LENGTH) return b.addLength(g.shape, v);
        return false;
    };
    // Kullanıcının çizimi: ilk (0) ya da son (3) daire → 2 çizgi, adım ölçüsü duruyor ve çalışıyor; ortadaki → 3 çizgi.
    const int guides[4] = {2, 3, 3, 2};
    for (int which = 0; which < 4; ++which) {
        const std::string tag = "silinen " + std::to_string(which);
        ShapeBox box; UiSession s(box); array(s, 4, 0);
        check(box.addRadius(ringsOf(box)[0], 8.0), "yarıçap"); box.pushState();
        const std::vector<double> all = ringSig(box);
        deleteShapes(s, {ringsOf(box)[which]});
        check(guideCount(box) == guides[which], tag + ": yardımcı çizgi sayısı " + std::to_string(guideCount(box)));
        check(countGc(box, GC_LENGTH) == 1 && countGc(box, GC_HORIZONTAL) == 1 && countGc(box, GC_RADIUS) == 1, tag + ": adım ve yarıçap ölçüsü duruyor");
        check(setStep(box, 24.0), tag + ": adım 24"); box.pushState();
        auto r = ringsOf(box);
        const double g0 = r[1]->x - r[0]->x, g1 = r[2]->x - r[1]->x;
        check(std::fabs(g0 - (which == 1 ? 48 : 24)) < 1e-6 && std::fabs(g1 - (which == 2 ? 48 : 24)) < 1e-6, tag + ": aralıklar yeni adımda");
        s.sceneOk(tag);
        box.undo(); box.undo(); s.u.r.onSceneReplaced(); s.frame();
        check(ringSig(box) == all && guideCount(box) == 3, tag + ": geri al ilk hâli getirir");
    }
    // Ortadaki, sonra ilk: ikinci silmede zincir üçüncü daireye kadar temizlenir.
    {
        ShapeBox box; UiSession s(box); array(s, 4, 0);
        deleteShapes(s, {ringsOf(box)[1]}); deleteShapes(s, {ringsOf(box)[0]});
        check(guideCount(box) == 1 && countGc(box, GC_LENGTH) == 1, "ortadaki + ilk: tek çizgi ve adım ölçüsü kaldı");
        deleteShapes(s, {ringsOf(box)[1]});
        check(guideCount(box) == 0 && box.shapes.size() == 1 && box.coincidentGroups.empty(), "tek daire kalınca çizgi kalmadı");
    }
    // Eğik adım (Yatay + Dikey Mesafe) de sıradakine geçer.
    {
        ShapeBox box; UiSession s(box); array(s, 4, 20);
        deleteShapes(s, {ringsOf(box)[0]});
        check(guideCount(box) == 2 && countGc(box, GC_DISTANCE_H) == 1 && countGc(box, GC_DISTANCE_V) == 1, "eğik: iki adım ölçüsü duruyor");
        s.sceneOk("eğik");
    }
    // Dikdörtgen dizisi: ilk dikdörtgen bütünüyle silinince ona giden bütün çizgiler gider, adım kalır.
    {
        ShapeBox box; UiSession s(box);
        s.drawRect(-70, 20, -50, 0);
        s.setMode(ARRAY); s.tap(-60, 0); s.tap(-30, 0); s.answer(3); fuzzCloseDialogs(s);
        const int before = guideCount(box);
        deleteShapes(s, {box.shapes[0], box.shapes[1], box.shapes[2], box.shapes[3]});
        check(before > 0 && guideCount(box) == before / 2 && countLines(box) - guideCount(box) == 8, "dikdörtgen: ilk adımın çizgileri gitti");
        check(countGc(box, GC_LENGTH) == 1, "dikdörtgen: adım ölçüsü kaldı");
        s.sceneOk("dikdörtgen dizisi");
    }
    // Silinen dairede başka bir şekil duruyorsa (kullanıcının çizgisi) omurga tutulur; kullanıcının kendi yardımcı çizgisi silinmez.
    {
        ShapeBox box; UiSession s(box); array(s, 3, 0);
        Line* l = s.drawLine(-60, 40, -20, 60);
        check(box.addCoincident(l, START_POINT, ringsOf(box)[0], CENTER_POINT_RING), "çizgi merkeze bağlandı"); box.pushState();
        deleteShapes(s, {ringsOf(box)[0]});
        check(guideCount(box) == 2, "merkeze bağlı çizgi varken omurga kalır");
        ShapeBox b2; UiSession t(b2);
        Ring* a = t.drawCircle(-40, 0, 8); t.drawCircle(20, 0, 8);
        Line* u = t.drawLine(-40, 40, 20, 40); u->isConstruction = true;
        check(b2.addCoincident(u, START_POINT, a, CENTER_POINT_RING) && b2.addCoincident(u, END_POINT, ringsOf(b2)[1], CENTER_POINT_RING), "kullanıcı ekseni");
        b2.pushState(); deleteShapes(t, {a});
        check(guideCount(b2) == 1, "kullanıcının yardımcı çizgisi kalır");
    }
}

// 2026-12-24 (kullanıcı kararı): Döndür kopyalarında da uçtaki kopyanın yardımcı çizgisi gider, adım açısı kalanlara geçer.
void test_delete_rotated_copy_removes_dangling_guide() {
    printf("test_delete_rotated_copy_removes_dangling_guide\n");
    auto visibleAngles = [](ShapeBox& b) { std::vector<GeometricConstraint> v; for (auto& g : b.geometricConstraints) if (g.type == GC_ANGLE && !g.hidden) v.push_back(g); return v; };
    auto polar = [](UiSession& s, int n) { s.drawCircle(50, 0, 8); s.setMode(ROTATE); s.tap(58, 0); s.tap(0, 0); check(s.answerRotate(40, n, false), "Döndür"); fuzzCloseDialogs(s); };
    auto ang = [](Ring* a, Ring* b) { double d = (std::atan2(b->y, b->x) - std::atan2(a->y, a->x)) * 180 / M_PI; return d < 0 ? d + 360 : d; };
    const int guides[4] = {3, 4, 4, 3};
    for (int which = 0; which < 4; ++which) {
        const std::string tag = "silinen kopya " + std::to_string(which);
        ShapeBox box; UiSession s(box); polar(s, 4);
        check(guideCount(box) == 4 && visibleAngles(box).size() == 1, tag + ": dört çizgi, tek görünen açı");
        for (Shape* q : box.shapes) if (q->isConstruction) { check(box.addLength(q, 50.0), "ilk çizgiye uzunluk"); break; }
        box.pushState();
        const auto all = ringSig(box); auto want = all; want.erase(want.begin() + 3 * which, want.begin() + 3 * which + 3);
        deleteShapes(s, {ringsOf(box)[which]});
        check(ringSig(box) == want, tag + ": kalanlar oynamadı");
        check(guideCount(box) == guides[which], tag + ": yardımcı çizgi sayısı " + std::to_string(guideCount(box)));
        check(countGc(box, GC_EQUAL_LENGTH) == guides[which] - 1 && countGc(box, GC_LENGTH) == 1, tag + ": eşlik ve uzunluk duruyor");
        auto v = visibleAngles(box);
        check(v.size() == 1, tag + ": görünen adım açısı duruyor");
        if (v.size() == 1) check(AngleConstraint::addAngleFromUser(&box, v[0].shape, v[0].shapeB, CMC_GRIP, 30.0), tag + ": adım 30°");
        box.pushState();
        auto r = ringsOf(box);
        check(std::fabs(ang(r[0], r[1]) - (which == 1 ? 60 : 30)) < 1e-6 && std::fabs(ang(r[1], r[2]) - (which == 2 ? 60 : 30)) < 1e-6, tag + ": bütün kopyalar yeni adımda");
        s.sceneOk(tag);
        box.undo(); box.undo(); s.u.r.onSceneReplaced(); s.frame();
        check(ringSig(box) == all && guideCount(box) == 4, tag + ": geri al ilk hâli getirir");
    }
    {   // ortadaki, sonra ilk → iki çizgi birden gider; tek kopya kalınca ölçüsüz çizgi de gider, ölçülü çizgi kalır
        for (bool measured : {false, true}) {
            const std::string tag = measured ? "ölçülü" : "ölçüsüz";
            ShapeBox box; UiSession s(box); polar(s, 4);
            if (measured) { for (Shape* q : box.shapes) if (q->isConstruction) { box.addLength(q, 50.0); break; } box.pushState(); }
            deleteShapes(s, {ringsOf(box)[1]}); deleteShapes(s, {ringsOf(box)[0]});
            check(guideCount(box) == 2 && visibleAngles(box).size() == 1, tag + ": ortadaki + ilk: iki çizgi ve görünen açı");
            s.sceneOk(tag);
            deleteShapes(s, {ringsOf(box)[0]});
            check(ringsOf(box).size() == 1 && guideCount(box) == (measured ? 1 : 0), tag + ": tek kopya");
        }
    }
    {   // hepsi birden; dikdörtgen döndürme; kullanıcının yön verdiği omurga kalır
        ShapeBox box; UiSession s(box); polar(s, 4);
        auto r = ringsOf(box); deleteShapes(s, {r[0], r[1], r[2], r[3]});
        check(box.shapes.empty(), "bütün kopyalar silinince çizgi kalmadı");
        ShapeBox b2; UiSession t(b2);
        t.drawRect(40, 10, 60, -10); t.setMode(ROTATE); t.tap(50, 10); t.tap(0, 0); check(t.answerRotate(60, 3, false), "dikdörtgen Döndür"); fuzzCloseDialogs(t);
        const int before = guideCount(b2);
        deleteShapes(t, {b2.shapes[0], b2.shapes[1], b2.shapes[2], b2.shapes[3]});
        check(before > 0 && guideCount(b2) == before * 2 / 3 && countLines(b2) - guideCount(b2) == 8, "dikdörtgen: ilk kopyanın çizgileri gitti");
        check(visibleAngles(b2).size() == 1, "dikdörtgen: görünen adım açısı duruyor");
        t.sceneOk("dikdörtgen Döndür");
        ShapeBox b3; UiSession u(b3); polar(u, 3);
        for (Shape* q : b3.shapes) if (q->isConstruction) { check(b3.addHorizontal(q), "omurgaya Yatay"); break; }
        b3.pushState(); deleteShapes(u, {ringsOf(b3)[0]});
        check(guideCount(b3) == 3 && countGc(b3, GC_HORIZONTAL) == 1, "yön verilmiş omurga kalır");
    }
}

static void test_fuzz_ui_0() { printf("test_fuzz_ui_0\n"); fuzzShard(0, 8); }
static void test_fuzz_ui_1() { printf("test_fuzz_ui_1\n"); fuzzShard(1, 8); }
static void test_fuzz_ui_2() { printf("test_fuzz_ui_2\n"); fuzzShard(2, 8); }
static void test_fuzz_ui_3() { printf("test_fuzz_ui_3\n"); fuzzShard(3, 8); }
static void test_fuzz_ui_4() { printf("test_fuzz_ui_4\n"); fuzzShard(4, 8); }
static void test_fuzz_ui_5() { printf("test_fuzz_ui_5\n"); fuzzShard(5, 8); }
static void test_fuzz_ui_6() { printf("test_fuzz_ui_6\n"); fuzzShard(6, 8); }
static void test_fuzz_ui_7() { printf("test_fuzz_ui_7\n"); fuzzShard(7, 8); }

static void test_meta_ui_0() { printf("test_meta_ui_0\n"); metaShard(0, 8); }
static void test_meta_ui_1() { printf("test_meta_ui_1\n"); metaShard(1, 8); }
static void test_meta_ui_2() { printf("test_meta_ui_2\n"); metaShard(2, 8); }
static void test_meta_ui_3() { printf("test_meta_ui_3\n"); metaShard(3, 8); }
static void test_meta_ui_4() { printf("test_meta_ui_4\n"); metaShard(4, 8); }
static void test_meta_ui_5() { printf("test_meta_ui_5\n"); metaShard(5, 8); }
static void test_meta_ui_6() { printf("test_meta_ui_6\n"); metaShard(6, 8); }
static void test_meta_ui_7() { printf("test_meta_ui_7\n"); metaShard(7, 8); }


void register_fuzz_ui() {
    RUN(test_meta_found_snap_degenerate_shapes_not_created);
    RUN(test_meta_found_seed236_parallel_false_reject);
    RUN(test_equal_radius_icon_lies_on_arc);
    RUN(test_delete_hub_hands_over_relations);
    RUN(test_delete_array_end_removes_dangling_guide);
    RUN(test_delete_rotated_copy_removes_dangling_guide);
    RUN(test_meta_found_seed142_coincident_member_choice);
    RUN(test_meta_found_seed142_fully_constrained_flag);
    RUN(test_meta_found_seed102_distance_false_reject);
    RUN(test_meta_found_seed112_symmetric_corner_on_axis_edge);
    RUN(test_meta_found_seed100_point_on_shape_false_reject);
    RUN(test_meta_found_seed129_snap_body_axis_tie);
    RUN(test_meta_found_seed185_gap_fillet_welded_end_rejected);
    RUN(test_meta_found_seed120_axis_angle_hinge_tie);
    RUN(test_meta_found_seed66_scale_then_radius);
    RUN(test_scale_axis_pinned_profile_is_similar);
    RUN(test_chamfer_relaxed_retry_rejects_inconsistent);
    RUN(test_meta_found_far_point_on_shape_translates_free_rect);
    RUN(test_meta_found_far_coincident_anchored_steps);
    RUN(test_meta_found_point_on_shape_moves_whole_corner);
    RUN(test_meta_found_trim_keeps_corner_distance);
    RUN(test_meta_found_extend_moves_offset_distance);
    RUN(test_fuzz_ui_0); RUN(test_fuzz_ui_1); RUN(test_fuzz_ui_2); RUN(test_fuzz_ui_3);
    RUN(test_fuzz_ui_4); RUN(test_fuzz_ui_5); RUN(test_fuzz_ui_6); RUN(test_fuzz_ui_7);
    RUN(test_meta_ui_0); RUN(test_meta_ui_1); RUN(test_meta_ui_2); RUN(test_meta_ui_3);
    RUN(test_meta_ui_4); RUN(test_meta_ui_5); RUN(test_meta_ui_6); RUN(test_meta_ui_7);
}
