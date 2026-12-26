// test_replay.cpp — OTURUM KAYDI OYNATICI (2026-11-27, kayıt / yeniden oynatma).
//
// Telefondaki uygulama sahneyi değiştiren her JNI çağrısını bir dosyaya yazar (app/src/main/cpp/storage/SessionRecorder.h,
// native-lib.cpp REC satırları). Bu dosya o kaydı masaüstünde AYNI renderer çağrılarıyla oynatır:
//   SS_REPLAY=<dosya> ./test_solver --only test_replay_file
//     · her "F" (kare) satırında render + kaydın denetim noktası (CHK: şekil / kısıt sayısı, koordinat toplamı) kendi sahnemizle
//       karşılaştırılır — cihaz ile masaüstü ilk nerede ayrışıyor (ARM/x86 libm son bit farkı kaotik bir adımda büyüyebilir)
//     · değişmezler (sert kısıt artığı, çakışık boşluğu) her karede; sonda kaydet→yükle ve geri al→yinele
//     · SS_REPLAY_OUT=<dosya>: son sahne JSON olarak yazılır (emülatöre/telefona geri yüklenebilir)
//     · SS_REPLAY_VERBOSE=1: her olay satırı basılır
//     · MARK satırı (uygulamada ≡ → Hata Bildir, 2026-12-01): her zaman raporlanır (satır, kaçıncı olay/kare, açıklama);
//       SS_REPLAY_STOP_AT_MARK=N: N'inci MARK'ta (1 = ilk) oynatma DURUR — SS_REPLAY_OUT o anki sahneyi yazar
//     · bilinmeyen satır (daha yeni sürümün kaydı) oynatmayı bozmaz: atlanır, sayılır, ilk birkaçı basılır
// Kayıt telefondan:  adb pull /sdcard/Android/data/com.ms.simplesketch/files/session.ssrec
//   (döndürülmüşse önceki parça session.part1.ssrec; her parça TEK BAŞINA oynatılır — başlığı o anki durumu taşır)
//
// test_replay_roundtrip: masaüstünde sanal parmakla oturum oynatıp AYNI olayları kaydeder (native-lib ile aynı biçim),
// sonra dosyayı oynatır ve iki sahnenin bire bir aynı olduğunu denetler — biçim ve oynatıcı birlikte sınanır.
#include "constraints/ConstraintVisibility.h"
#include "ui_session.h"
#include "../../app/src/main/cpp/storage/SessionRecorder.h"
#include <fstream>
#include <sstream>
#include <sys/stat.h>
#include <unistd.h>

namespace {

struct ReplayMark { int line = 0, event = 0, frame = 0; std::string note; };

struct ReplayResult {
    int events = 0, frames = 0, chkMismatch = 0, firstMismatchLine = -1, unknown = 0;
    int part = 1, stateLines = 0;      // döndürülmüş parça: PART n, başlıktaki durum satırı sayısı (HIST/HU/SEL/DBM…)
    std::string firstEvent;            // gövdenin ilk olay satırı (yarım jest denetimi)
    std::vector<ReplayMark> marks;
    bool stoppedAtMark = false;
    double worstChk = 0, worstRes = 0, worstGap = 0;
    std::string firstMismatch, error;
    bool roundTrip = true, undoRedo = true;
};

// Kayıt dosyasını oynat. box: oynatılan sahne (çağıran sonra inceleyebilir).
// stopAtMark > 0: o sıradaki MARK satırında dur (sonraki olaylar oynatılmaz).
ReplayResult replayFile(const std::string& path, ShapeBox& box, bool verbose, int stopAtMark = 0) {
    ReplayResult R;
    std::ifstream in(path);
    if (!in) { R.error = "dosya açılamadı: " + path; return R; }
    int W = 1080, H = 2000;
    float vx = 0, vy = 0, vz = 1;
    int snap = 0, ps = 1, as = 1, grid = 0, ortho = 0, cons = 1, consMode = 0, mode = SELECT, shape = SHAPE_LINE, sides = 6;
    std::unique_ptr<GLESRenderer> r;
    auto makeRenderer = [&]() {
        if (r) r->setReady(false);
        r.reset(new GLESRenderer(nullptr, &box));
        r->setReady(false);
        r->onSurfaceCreated();
    };
    auto surface = [&](int w, int h) {
        if (!r) makeRenderer();
        r->setReady(false); r->onSurfaceChanged(w, h); box.reloadGPU(); r->setReady(true);
    };
    constraint_view::mode = constraint_view::CUSTOM;     // kayıtta CVIEW yoksa eski davranış
    std::string line;
    int ln = 0;
    bool inBody = false;
    auto unknownLine = [&](const std::string& op) {
        if (R.unknown++ < 5) printf("    uyarı: bilinmeyen satır %d atlandı: %s\n", ln, op.substr(0, 40).c_str());
    };
    while (std::getline(in, line)) {
        ++ln;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        std::istringstream ss(line);
        std::string op; ss >> op;
        if (op.empty()) continue;
        if (op == "MARK") {   // başlıkta da olabilir (kayıt başlar başlamaz bildirilmiş)
            ReplayMark m; m.line = ln; m.event = R.events; m.frame = R.frames;
            m.note = SessionRecorder::decodeNote(line.size() > 5 ? line.substr(5) : std::string());
            R.marks.push_back(m);
            if (verbose) printf("    %4d: MARK #%zu (%d. olaydan sonra)\n", ln, R.marks.size(), m.event);
            if (stopAtMark > 0 && (int)R.marks.size() == stopAtMark) {
                if (!inBody) { R.error = "MARK sahneden (SCENE) önce: durulacak sahne yok"; return R; }
                R.stoppedAtMark = true; break;
            }
            continue;
        }
        if (!inBody) {   // başlık
            if (op == "SSREC") continue;
            if (op == "PART") { ss >> R.part; continue; }
            if (op == "SURFACE") { ss >> W >> H; continue; }
            if (op == "VIEW") { ss >> vx >> vy >> vz; continue; }
            if (op == "SET") { ss >> snap >> ps >> as >> grid >> ortho >> cons; continue; }
            if (op == "CONSMODE") { ss >> consMode; continue; }
            if (op == "CVIEW") { int m; ss >> m; constraint_view::mode = (constraint_view::Mode)m; continue; }
            if (op == "MODE") { ss >> mode; continue; }
            if (op == "SHAPE") { ss >> shape; continue; }
            if (op == "SIDES") { ss >> sides; continue; }
            if (op == "SCENE") {
                const std::string json = line.substr(6);
                if (!box.load(json, /*recalculate=*/false)) { R.error = "SCENE yüklenemedi"; return R; }
                makeRenderer(); surface(W, H);
                r->setView(vx, vy, vz);
                r->setSnapEnabled(snap); r->setSnapTypes(ps, as); r->setGridEnabled(grid); r->setOrthoEnabled(ortho);
                box.setShowConstruction(cons); r->setConstructionMode(consMode != 0);
                r->setDrawShape((DrawShape)shape); r->setPolygonSides(sides); r->setMode(mode);
                r->onSceneReplaced();
                inBody = true;
                continue;
            }
            unknownLine(op); continue;
        }
        if (SessionRecorder::restoreStateLine(&box, r.get(), line)) { ++R.stateLines; continue; }   // döndürülmüş parçanın durumu
        if (verbose && op != "CHK") printf("    %4d: %s\n", ln, line.substr(0, 120).c_str());
        if (R.firstEvent.empty() && op != "CHK") R.firstEvent = line.substr(0, 60);
        ++R.events;
        if (op == "F") { r->render(); ++R.frames; continue; }
        if (op == "CHK") {
            --R.events;
            int n, g; double sum; ss >> n >> g >> sum;
            int n2, g2; double sum2; SessionRecorder::summary(&box, n2, g2, sum2);
            const double d = std::fabs(sum - sum2);
            const bool bad = n != n2 || g != g2 || d > 1e-6 * std::max(1.0, std::fabs(sum));
            R.worstChk = std::max(R.worstChk, (n != n2 || g != g2) ? 1e300 : d);
            if (bad) {
                if (R.chkMismatch++ == 0) {
                    char buf[200]; snprintf(buf, sizeof buf, "satır %d: kayıt %d şekil / %d kısıt / toplam %.12g, oynatma %d / %d / %.12g",
                                            ln, n, g, sum, n2, g2, sum2);
                    R.firstMismatch = buf; R.firstMismatchLine = ln;
                }
            }
            for (Shape* s : box.shapes) R.worstRes = std::max(R.worstRes, hardResidualMax(box, s));
            R.worstGap = std::max(R.worstGap, worstCoincidentGap(box));
            continue;
        }
        if (op == "CREATED") { makeRenderer(); continue; }
        if (op == "SURFACE") { int w, h; ss >> w >> h; surface(w, h); continue; }
        if (op == "T") { int a; float x, y; ss >> a >> x >> y; r->handleTouch(a, x, y); continue; }
        if (op == "AIM") { int a; float x, y; ss >> a >> x >> y; r->aimTouch(a, x, y); continue; }
        if (op == "HANDLE") { int a; float x, y; ss >> a >> x >> y; r->dragSelection(a, x, y); continue; }
        if (op == "CANCEL") { r->cancelActiveGesture(); continue; }
        if (op == "DESELECT") { r->deselectAll(); continue; }
        if (op == "SCALE") { double v; int c; ss >> v >> c; r->applyScaleValue(v, c != 0); continue; }
        if (op == "ROTATE") { double a; int n, f; ss >> a >> n >> f; r->applyRotateValue(a, n, f != 0); continue; }
        if (op == "DIM") { double v; ss >> v; r->applyDimensionValue(v); continue; }
        if (op == "DIMCANCEL") { r->cancelDimensionRequest(); continue; }
        if (op == "FIXED") { double x, y; ss >> x >> y; r->applyFixedPointValue(x, y); continue; }
        if (op == "FIXEDCANCEL") { r->cancelFixedPointRequest(); continue; }
        if (op == "DDBEGIN") { int i; ss >> i; r->beginDimensionDrag(i); continue; }
        if (op == "DDMOVE") { float x, y; ss >> x >> y; r->updateDimensionDrag(x, y); continue; }
        if (op == "DDEND") { r->endDimensionDrag(); continue; }
        if (op == "DEDIT") { int i; ss >> i; r->beginDimensionEdit(i); continue; }
        if (op == "DSIZE") { int i; ss >> i; r->beginSizeOf(i); continue; }
        if (op == "DPOINT") { r->beginFirstPoint(); continue; }
        if (op == "ZOOM") { float x, y, k; ss >> x >> y >> k; r->handleZoom(x, y, k); continue; }
        if (op == "MODE") { int m; ss >> m; r->setMode(m); continue; }
        if (op == "MODEKEEP") { int m; ss >> m; r->setMode(m, false); continue; }
        if (op == "SHAPE") { int d; ss >> d; r->setDrawShape((DrawShape)d); continue; }
        if (op == "SIDES") { int n; ss >> n; r->setPolygonSides(n); continue; }
        if (op == "HIDE") { int k, i, h; ss >> k >> i >> h; box.setConstraintHidden((char)k, i, h != 0); continue; }
        if (op == "CVIEW") { int m; ss >> m; constraint_view::mode = (constraint_view::Mode)m; continue; }
        if (op == "HIDEALL") { int h; ss >> h; box.setAllConstraintsHidden(h != 0); continue; }
        if (op == "RMCON") { int k, i; ss >> k >> i; if (box.removeConstraintFromList((char)k, i)) { box.reloadGPU(); box.pushState(); } continue; }
        if (op == "SELCON") { int k, i; ss >> k >> i; box.selectShapesOfConstraint((char)k, i); continue; }
        if (op == "RECALC") { box.recalculateAll(); box.reloadGPU(); box.pushState(); continue; }
        if (op == "INSET") { float a, b; ss >> a >> b; r->assumeBottomInset(a); r->setBottomInset(b); continue; }
        if (op == "FIT") { r->zoomToFit(); continue; }
        if (op == "DELETE") { box.deleteSelected(); box.reloadGPU(); r->onSceneReplaced(); continue; }
        if (op == "CONSTR") { box.toggleConstructionSelected(); continue; }
        if (op == "UNDO") { box.undo(); r->onSceneReplaced(); continue; }
        if (op == "REDO") { box.redo(); r->onSceneReplaced(); continue; }
        if (op == "SHOWCONS") { int b; ss >> b; box.setShowConstruction(b != 0); continue; }
        if (op == "CONSMODE") { int b; ss >> b; r->setConstructionMode(b != 0); continue; }
        if (op == "SNAP") { int b; ss >> b; r->setSnapEnabled(b != 0); continue; }
        if (op == "SNAPTYPES") { int a, b; ss >> a >> b; r->setSnapTypes(a != 0, b != 0); continue; }
        if (op == "GRID") { int b; ss >> b; r->setGridEnabled(b != 0); continue; }
        if (op == "ORTHO") { int b; ss >> b; r->setOrthoEnabled(b != 0); continue; }
        --R.events; unknownLine(op);
    }
    if (!inBody) { R.error = "SCENE satırı yok"; return R; }
    // Son: kaydet → yükle ve geri al → yinele (sanal parmak değişmezleriyle aynı ölçüt)
    {
        const std::string a = box.save();
        ShapeBox b2;
        if (!b2.load(a, true)) R.roundTrip = false;
        else if (a != b2.save()) R.roundTrip = UiSession::jsonClose(json::parse(a), json::parse(b2.save()), 1e-4, "$", nullptr);
        // Yalnız geri alınacak adım varken (geçmişin başında Geri Al bir şey yapmaz, Yinele ise ileri yığını uygular).
        if (box.history.undoStack.size() > 1) {
            box.undo(); r->onSceneReplaced(); r->render();
            box.redo(); r->onSceneReplaced(); r->render();
            const std::string b = box.save();
            R.undoRedo = a == b || UiSession::jsonClose(json::parse(a), json::parse(b), 1e-9, "$", nullptr);
        }
    }
    return R;
}

// ── Masaüstü KAYDEDİCİ: sanal parmak + native-lib ile aynı olay biçimi (REC satırları) ──
struct RecSession {
    ShapeBox& box;
    UiSession s;
    explicit RecSession(ShapeBox& b, const std::string& path) : box(b), s(b, false) {
        SessionRecorder::setPath(path);
        SessionRecorder::settings() = SessionRecorder::Settings{};
        SessionRecorder::settings().w = UiRig::W; SessionRecorder::settings().h = UiRig::H;
        SessionRecorder::settings().mode = SELECT;
        SessionRecorder::begin(&box, &s.u.r);
    }
    ~RecSession() { SessionRecorder::setPath(""); }
    // Döndürme izleme (test_replay_rotation): her döndürmede biten parçanın içeriği saklanır, dizindeki kayıt dosyası
    // sayısının en büyüğü tutulur.
    std::vector<std::string> finishedParts;
    int lastPart = 1, maxFiles = 0;
    std::string watchDir;
    static std::string slurp(const std::string& p) { std::ifstream f(p, std::ios::binary); std::stringstream b; b << f.rdbuf(); return b.str(); }
    void frame() {
        s.frame(); SessionRecorder::frame(&box, &s.u.r);
        if (SessionRecorder::partIndex() != lastPart) { lastPart = SessionRecorder::partIndex(); finishedParts.push_back(slurp(SessionRecorder::partPath())); }
        if (!watchDir.empty()) {
            int n = 0;
            if (FILE* f = fopen(SessionRecorder::path().c_str(), "r")) { ++n; fclose(f); }
            if (FILE* f = fopen(SessionRecorder::partPath().c_str(), "r")) { ++n; fclose(f); }
            maxFiles = std::max(maxFiles, n);
        }
    }
    // Kotlin gibi: iniş native çağrısından ÖNCE parmak sayısını, kalkış SONRA bildirir (kare ondan sonra çizilir).
    void ev(int a, double wx, double wy) {
        const float x = UiRig::sx(wx), y = UiRig::sy(wy);
        if (a == ACTION_DOWN) SessionRecorder::setFingers(1);
        SessionRecorder::event("T %d %.9g %.9g", a, x, y);
        s.u.r.handleTouch(a, x, y);
        if (a == ACTION_UP) SessionRecorder::setFingers(0);
        frame();
    }
    // İki parmak: (x0,y0)'da iner, ikinci parmak iner (Kotlin: CANCEL), `zooms` kez ZOOM, ikinci parmak kalkar (Kotlin:
    // POINTER_UP → T 1), kalan parmak `moves` kez kayar (T 2), son parmak kalkar. Döndürme ARADA olmamalı.
    void pinch(double x0, double y0, float k, int zooms, int moves) {
        const float x = UiRig::sx(x0), y = UiRig::sy(y0);
        SessionRecorder::setFingers(1);
        SessionRecorder::event("T 0 %.9g %.9g", x, y); s.u.r.handleTouch(ACTION_DOWN, x, y); frame();
        SessionRecorder::setFingers(2);
        SessionRecorder::event("CANCEL"); s.u.r.cancelActiveGesture(); frame();
        for (int i = 0; i < zooms; ++i) { SessionRecorder::event("ZOOM %.9g %.9g %.9g", 540.f, 1000.f, k); s.u.r.handleZoom(540.f, 1000.f, k); frame(); }
        SessionRecorder::event("T 1 %.9g %.9g", x, y); s.u.r.handleTouch(ACTION_UP, x, y); SessionRecorder::setFingers(1); frame();
        for (int i = 1; i <= moves; ++i) {
            SessionRecorder::event("T 2 %.9g %.9g", x + i, y); s.u.r.handleTouch(ACTION_MOVE, x + i, y); frame();
        }
        SessionRecorder::event("T 1 %.9g %.9g", x + moves, y); s.u.r.handleTouch(ACTION_UP, x + moves, y); SessionRecorder::setFingers(0); frame();
    }
    void setMode(int m) { SessionRecorder::event("MODE %d", m); s.u.r.setMode(m); s.mode = m; frame(); }
    void setShape(int d) { SessionRecorder::event("SHAPE %d", d); s.u.r.setDrawShape((DrawShape)d); frame(); }
    void drag(double x0, double y0, double x1, double y1, int steps = 8) {
        ev(ACTION_DOWN, x0, y0);
        for (int i = 1; i <= steps; ++i) { const double t = (double)i / steps; ev(ACTION_MOVE, x0 + (x1 - x0) * t, y0 + (y1 - y0) * t); }
        ev(ACTION_UP, x1, y1);
    }
    void tap(double x, double y) { ev(ACTION_DOWN, x, y); ev(ACTION_UP, x, y); }
    void dim(double v) { SessionRecorder::event("DIM %.17g", v); s.u.r.applyDimensionValue(v); frame(); }
    void undo() { SessionRecorder::event("UNDO"); box.undo(); s.u.r.onSceneReplaced(); frame(); }
    void redo() { SessionRecorder::event("REDO"); box.redo(); s.u.r.onSceneReplaced(); frame(); }
    void constr() { SessionRecorder::event("CONSTR"); box.toggleConstructionSelected(); frame(); }
    void del() { SessionRecorder::event("DELETE"); box.deleteSelected(); box.reloadGPU(); s.u.r.onSceneReplaced(); frame(); }
    void mark(const std::string& note) { SessionRecorder::mark(note); frame(); }
};

} // namespace

static void test_replay_roundtrip() {
    printf("test_replay_roundtrip\n");
    const std::string path = std::string(getenv("TMPDIR") ? getenv("TMPDIR") : "/tmp") + "/ss_replay_roundtrip.ssrec";
    std::string recorded;
    {
        ShapeBox box;
        RecSession R(box, path);
        R.setMode(DRAW); R.setShape(SHAPE_RECT); R.drag(-30, -20, 25, 30);
        R.setMode(DRAW); R.setShape(SHAPE_LINE); R.drag(-60, 50, 40, 80);
        R.setMode(LENGTH); R.tap(-2.5, 30); if (R.s.dialogOpen()) R.dim(R.s.dialogDefault() * 1.25);
        R.setMode(POINT_ON_SHAPE); R.tap(25, 30); R.tap(-10, 58);
        R.setMode(SELECT); R.drag(-30, -20, -40, -35);
        R.undo();
        SessionRecorder::event("CONSMODE %d", 1); R.s.u.r.setConstructionMode(true);
        R.setMode(DRAW); R.setShape(SHAPE_RING); R.drag(50, -60, 62, -60);
        recorded = box.save();
    }
    ShapeBox box;
    ReplayResult res = replayFile(path, box, false);
    check(!box.shapes.empty() && box.shapes.back()->isConstruction, "Oynatma: yardımcı modda çizilen daire yardımcı");
    check(res.error.empty(), "Oynatma: dosya hatasız okundu " + res.error);
    check(res.frames > 20 && res.events > 40, "Oynatma: olaylar ve kareler okundu (" + std::to_string(res.events) + " olay, " +
          std::to_string(res.frames) + " kare)");
    check(res.chkMismatch == 0, "Oynatma: her denetim noktası kayıtla aynı " + res.firstMismatch);
    check(box.save() == recorded, "Oynatma: son sahne kaydedilen oturumla BİRE BİR aynı");
    check(res.worstRes < 1e-6 && res.worstGap < 1e-6 && res.roundTrip && res.undoRedo, "Oynatma: değişmezler sağlanıyor");
    check(res.unknown == 0 && res.marks.empty(), "Oynatma: bilinmeyen satır / MARK yok");
    std::remove(path.c_str());
}

// Hata Bildir işareti (MARK, 2026-12-01): açıklama tek satıra kodlanıp geri çözülür; oynatıcı MARK'ı olay sırasıyla raporlar,
// N'inci MARK'ta durabilir (sahne o anki hal), bilinmeyen satırı atlayıp sonuna kadar BİRE BİR oynar.
static void test_replay_mark() {
    printf("test_replay_mark\n");
    // Kodlama: satır sonu / ters bölü / sekme / denetim baytı / Türkçe / 4 baytlık UTF-8 (emoji)
    const std::string note1 = "Çizgi kayboldu\nikinci satır \\ yol\\n değil\tsekme \x01 son\r\nğüşıöç \xF0\x9F\x98\x80";
    const std::string enc = SessionRecorder::encodeNote(note1);
    check(enc.find('\n') == std::string::npos && enc.find('\r') == std::string::npos && enc.find('\x01') == std::string::npos,
          "MARK: kodlanmış açıklama tek satır, denetim baytı yok");
    check(SessionRecorder::decodeNote(enc) == note1, "MARK: kodla → çöz aynı metni verir");
    check(SessionRecorder::decodeNote("sonda tek \\") == "sonda tek \\", "MARK: sondaki yarım kaçış metni bozmaz");

    const std::string path = std::string(getenv("TMPDIR") ? getenv("TMPDIR") : "/tmp") + "/ss_replay_mark.ssrec";
    std::string atMark, recorded;
    int eventsBeforeMark = 0;
    std::string longNote(3999, 'a'); longNote += "şşşş";   // 4000. bayt "ş"nin ilk baytı: kesilince yarım UTF-8 kalmamalı
    {
        ShapeBox box;
        RecSession R(box, path);
        R.setMode(DRAW); R.setShape(SHAPE_RECT); R.drag(-30, -20, 25, 30);
        R.setMode(SELECT); R.drag(-30, -20, -40, -35);
        atMark = box.save();
        R.mark(note1);
        SessionRecorder::event("ZZFUTURE 1 2 3");   // ileride eklenecek bir olay: bu oynatıcı tanımaz
        R.frame();
        R.setMode(DRAW); R.setShape(SHAPE_LINE); R.drag(-60, 50, 40, 80);
        R.mark(longNote);
        R.mark("");
        recorded = box.save();
    }
    {   // kayıtta MARK öncesi olay sayısı (MARK, CHK ve başlık sayılmaz)
        std::ifstream in(path); std::string line; bool body = false;
        while (std::getline(in, line)) {
            if (line.rfind("SCENE ", 0) == 0) { body = true; continue; }
            if (!body || line.rfind("CHK", 0) == 0) continue;
            if (line.rfind("MARK", 0) == 0) break;
            ++eventsBeforeMark;
        }
    }
    ShapeBox box;
    ReplayResult res = replayFile(path, box, false);
    check(res.error.empty(), "MARK: kayıt hatasız oynatıldı " + res.error);
    check(res.marks.size() == 3, "MARK: üç işaret raporlandı (" + std::to_string(res.marks.size()) + ")");
    if (res.marks.size() == 3) {
        check(res.marks[0].note == note1, "MARK: açıklama kayıttan aynen geri okundu");
        check(res.marks[0].event == eventsBeforeMark && res.marks[0].event > 10,
              "MARK: kaçıncı olayda olduğu doğru (" + std::to_string(res.marks[0].event) + " / " + std::to_string(eventsBeforeMark) + ")");
        check(res.marks[1].note == std::string(3999, 'a'),
              "MARK: uzun açıklama 4000 baytta, UTF-8 ortadan kesilmeden kısaltıldı");
        check(res.marks[2].note.empty() && res.marks[1].event == res.marks[2].event, "MARK: boş açıklama da işaret olarak yazılır");
    }
    check(res.unknown == 1, "MARK: bilinmeyen satır atlandı ve sayıldı (" + std::to_string(res.unknown) + ")");
    check(res.chkMismatch == 0, "MARK: her denetim noktası kayıtla aynı " + res.firstMismatch);
    check(box.save() == recorded, "MARK: bilinmeyen satıra rağmen son sahne kayıtla BİRE BİR aynı");

    ShapeBox box2;
    ReplayResult res2 = replayFile(path, box2, false, 1);
    check(res2.error.empty() && res2.stoppedAtMark, "MARK: ilk işarette durdu " + res2.error);
    check(box2.save() == atMark, "MARK: durulan sahne, kayıtta işaret anındaki sahneyle BİRE BİR aynı");
    check(res2.chkMismatch == 0 && res2.unknown == 0, "MARK: durana kadar denetim noktaları aynı, bilinmeyen satır görülmedi");
    ShapeBox box3;
    ReplayResult res3 = replayFile(path, box3, false, 2);
    check(res3.stoppedAtMark && box3.save() == recorded, "MARK: ikinci işarette durunca sahne son hal (arada olay yok)");
    std::remove(path.c_str());
}

// OTURUM KAYDI DÖNDÜRME (2026-12-01): eşik küçültülüp sanal parmakla uzun bir oturum kaydedilir. Denetlenen:
// (a) döndürme yalnız parmak kalkıkken ve renderer boştayken — her parçanın ilk olayı yarım jest değil (iki parmak / pinch
//     dahil: POINTER_UP'tan sonra tek parmakla süren T 2 dizisi yeni parçaya düşmemeli);
// (b) her parça TEK BAŞINA oynatılınca CHK uyuşmazlığı 0 ve parçanın son sahnesi bir sonrakinin başlangıç sahnesiyle aynı;
// (c) son parçanın oynatılmış son sahnesi canlı sahneyle BİT BİT aynı; (d) dizinde hiçbir anda 2'den çok kayıt dosyası yok;
// (e) her parça eşik + başlık payı içinde (toplam ≤ 2 parça). Ayrıca yeni oturum (begin) eski parçayı siler.
static void test_replay_rotation() {
    printf("test_replay_rotation\n");
    const std::string dir = std::string(getenv("TMPDIR") ? getenv("TMPDIR") : "/tmp") + "/ss_rotation_" + std::to_string(getpid());
    mkdir(dir.c_str(), 0700);
    const std::string path = dir + "/session.ssrec", part = dir + "/session.part1.ssrec";
    { std::ofstream f(part); f << "SSREC 1\nESKI OTURUM\n"; }   // önceki oturumdan kalmış parça: begin silmeli
    const long T = 8000;   // küçük: başlık (geçmiş) büyüdükçe her ~eşik/4 olayda bir döndürülür — çok sayıda sınır denenir
    std::vector<std::string> parts;
    std::string live, lastFile;
    int maxFiles = 0, partsAtSnap = 0;
    bool staleGone = false;
    {
        ShapeBox box;
        RecSession R(box, path);
        staleGone = !std::ifstream(part).good();
        R.watchDir = dir;
        SessionRecorder::setRotateBytes(T);
        for (int k = 0; k < 6; ++k) {
            const double ox = -75 + 28 * k, oy = -120 + 45 * k;
            if (k == 3) {   // ikinci yarı Snap açık: çoklu çizginin köşe yakalamaları jestler arası taşınır
                SessionRecorder::settings().snap = 1; SessionRecorder::event("SNAP 1"); R.s.u.r.setSnapEnabled(true); R.frame();
                partsAtSnap = SessionRecorder::partIndex();
            }
            R.setMode(DRAW); R.setShape(SHAPE_RECT); R.drag(ox, oy, ox + 18, oy + 12);
            // Çoklu çizgi: iki segment + bitiren dokunuş (zincir jestler arası durum taşır: arada döndürülmemeli)
            R.setShape(SHAPE_POLYLINE); R.drag(ox, oy + 20, ox + 10, oy + 26); R.drag(ox + 10, oy + 26, ox + 20, oy + 22);
            R.tap(ox + 20, oy + 22);
            // Uzunluk ölçüsü (diyalog bekleyen akış)
            R.setMode(LENGTH); R.tap(ox + 9, oy); if (R.s.dialogOpen()) R.dim(R.s.dialogDefault() * 1.1);
            R.setMode(SELECT);
            // Çakışık: iki adımlı seçim (ilk dokunuştan sonra döndürülmemeli)
            R.setMode(COINCIDENT); R.tap(ox, oy + 20); R.tap(ox, oy + 12 * 1.0);
            R.setMode(SELECT);
            for (int d = 0; d < 6; ++d) {   // köşe ve gövde sürüklemeleri (dal hafızası)
                const double cx = ox + 18 * 1.1, cy = oy + 12;
                R.drag(cx, cy, cx + 2 + d, cy + 1 + d % 3, 10);
            }
            R.pinch(ox - 15, oy - 15, 1.03f, 4, 5);
            R.pinch(ox - 15, oy - 15, 1.0f / 1.03f, 4, 0);
            // Seçim parçalar arasında taşınmalı: seç → (yardımcı yap/kaldır ×4, döndürme arada olabilir) → sil
            R.tap(ox + 10, oy + 26 - 3);
            for (int c = 0; c < 4; ++c) R.constr();
            if (k % 2 == 0) R.del();
            R.undo(); R.redo(); R.undo();
            // İleri al yığını dolu iken (Geri Al'dan sonra) araç değiştirmek döndürmeye fırsat verir; sonra Yinele
            for (int m = 0; m < 24; ++m) R.setMode(m % 2 ? LENGTH : SELECT);
            R.redo();
        }
        live = box.save();
        parts = R.finishedParts;
        maxFiles = R.maxFiles;
        lastFile = RecSession::slurp(path);
        SessionRecorder::setRotateBytes(0);
    }
    parts.push_back(lastFile);
    printf("  %zu parça (eşik %ld bayt)\n", parts.size(), T);
    check(staleGone, "Döndürme: yeni oturum önceki oturumun parçasını sildi");
    check(parts.size() >= 4, "Döndürme: uzun oturum birçok kez döndürüldü (" + std::to_string(parts.size()) + " parça)");
    check((int)parts.size() >= partsAtSnap + 3, "Döndürme: Snap açıkken (çoklu çizgi köşe yakalamaları) döndürme sürüyor (" +
          std::to_string(partsAtSnap) + " → " + std::to_string(parts.size()) + ")");
    check(maxFiles <= 2, "Döndürme: dizinde hiçbir anda 2'den çok kayıt dosyası yok (" + std::to_string(maxFiles) + ")");
    int halfGesture = 0, badPart = 0, chainBreak = 0, sizeBad = 0, numbered = 0;
    std::string why;
    std::vector<size_t> allowed;
    auto headerBytes = [](const std::string& f) {   // ilk olay satırına kadar (SCENE + HIST/HU/HR/SEL/D* durum satırları)
        size_t pos = f.find("\nSCENE ");
        if (pos == std::string::npos) return (size_t)0;
        pos = f.find('\n', pos + 1) + 1;
        static const char* st[] = {"HIST ", "HU ", "HR ", "SEL ", "DBM ", "DRB ", "DLA ", "DPF ", "DCS ", "DCO ", "DPC "};
        for (;;) {
            bool isState = false;
            for (const char* p : st) if (f.compare(pos, strlen(p), p) == 0) isState = true;
            if (!isState) return pos;
            const size_t e = f.find('\n', pos);
            if (e == std::string::npos) return f.size();
            pos = e + 1;
        }
    };
    for (size_t i = 0; i < parts.size(); ++i) {
        const std::string tmp = dir + "/part_" + std::to_string(i) + ".ssrec";
        { std::ofstream f(tmp, std::ios::binary); f << parts[i]; }
        ShapeBox b;
        ReplayResult res = replayFile(tmp, b, false);
        if (res.part == (int)i + 1) ++numbered;
        const std::string& fe = res.firstEvent;
        if (i > 0 && (fe.rfind("T 1", 0) == 0 || fe.rfind("T 2", 0) == 0 || fe.rfind("DDMOVE", 0) == 0 || fe.rfind("DDEND", 0) == 0 ||
                      fe.rfind("ZOOM", 0) == 0 || fe.rfind("CANCEL", 0) == 0 || fe.rfind("DIM", 0) == 0 || fe.rfind("FIXED", 0) == 0)) {
            if (halfGesture++ == 0) why += " parça " + std::to_string(i + 1) + " '" + fe + "' ile başlıyor;";
        }
        if (!res.error.empty() || res.chkMismatch != 0 || res.unknown != 0) {
            if (badPart++ == 0) why += " parça " + std::to_string(i + 1) + ": " + res.error + res.firstMismatch + " bilinmeyen " + std::to_string(res.unknown) + ";";
        }
        if (i + 1 < parts.size()) {   // bu parçanın son sahnesi = sonrakinin SCENE'i
            const size_t a = parts[i + 1].find("\nSCENE ");
            const size_t e = a == std::string::npos ? a : parts[i + 1].find('\n', a + 1);
            if (a == std::string::npos || parts[i + 1].substr(a + 7, e - a - 7) != b.save()) {
                if (chainBreak++ == 0) why += " parça " + std::to_string(i + 1) + " sonu ≠ sonrakinin başı;";
            }
        } else {
            check(b.save() == live, "Döndürme: son parçanın oynatılmış son sahnesi canlı sahneyle BİT BİT aynı");
        }
        // Parça boyu: eşik (başlık — sahne + geçmiş + durum — büyükse başlık + eşik/4) + son karenin birkaç satırı
        const size_t hdr = headerBytes(parts[i]);
        allowed.push_back((size_t)std::max<long>(T, (long)hdr + T / 4) + 4096);
        if (getenv("SS_ROT_VERBOSE")) printf("  parça %zu: %zu bayt, başlık %zu, durum satırı %d, %d olay\n", i + 1, parts[i].size(), hdr, res.stateLines, res.events);
        if (i + 1 < parts.size() && parts[i].size() > allowed.back()) {
            if (sizeBad++ == 0) why += " parça " + std::to_string(i + 1) + " boyu " + std::to_string(parts[i].size()) + ";";
        }
        std::remove(tmp.c_str());
    }
    printf("  %s\n", why.empty() ? "sorun yok" : why.c_str());
    // Durum satırlarının her türü en az bir parça başlığında sınandı mı (sınanmayan tür testi boşa düşürür)
    for (const char* tag : {"\nHR ", "\nSEL ", "\nDBM ", "\nDRB ", "\nDLA ", "\nDCS ", "\nDPC "}) {
        int c = 0; for (const auto& p : parts) if (p.find(tag) != std::string::npos) ++c;
        printf("  %s: %d parçada\n", tag + 1, c);
        check(c > 0, std::string("Döndürme: başlık durum satırı '") + (tag + 1) + "' en az bir parçada sınandı");
    }
    check(halfGesture == 0, "Döndürme (a): hiçbir parça yarım jestle / diyalog cevabıyla başlamıyor");
    check(badPart == 0, "Döndürme (b): her parça tek başına oynatıldı, CHK uyuşmazlığı 0, bilinmeyen satır yok");
    check(chainBreak == 0, "Döndürme (b): her parçanın oynatılmış son sahnesi sonraki parçanın başlangıç sahnesiyle BİT BİT aynı");
    check(numbered == (int)parts.size(), "Döndürme: parçalar PART satırıyla sırayla numaralı");
    check(sizeBad == 0, "Döndürme (e): her parça eşik + başlık payı içinde");
    const size_t n = parts.size();
    const size_t total = lastFile.size() + (n > 1 ? parts[n - 2].size() : 0);
    const size_t bound = allowed[n - 1] + (n > 1 ? allowed[n - 2] : 0);
    check(total <= bound, "Döndürme (e): diskteki toplam (iki dosya) sınır içinde (" + std::to_string(total) + " ≤ " +
          std::to_string(bound) + " bayt)");
    std::remove(path.c_str()); std::remove(part.c_str()); rmdir(dir.c_str());
}

static void test_replay_file() {
    printf("test_replay_file\n");
    const char* path = getenv("SS_REPLAY");
    if (!path || !*path) { printf("  atlandı (SS_REPLAY=<kayıt dosyası> ile çalışır)\n"); return; }
    const char* v = getenv("SS_REPLAY_VERBOSE");
    const char* stop = getenv("SS_REPLAY_STOP_AT_MARK");
    ShapeBox box;
    ReplayResult res = replayFile(path, box, v && *v == '1', stop ? atoi(stop) : 0);
    printf("  %d olay, %d kare; CHK uyuşmazlığı %d (en büyük toplam farkı %.3g); artık %.3g, çakışık boşluğu %.3g; kaydet/yükle %s, geri al/yinele %s\n",
           res.events, res.frames, res.chkMismatch, res.worstChk, res.worstRes, res.worstGap,
           res.roundTrip ? "tamam" : "FARKLI", res.undoRedo ? "tamam" : "FARKLI");
    if (!res.firstMismatch.empty()) printf("  ilk ayrışma: %s\n", res.firstMismatch.c_str());
    printf("  MARK: %zu%s; bilinmeyen satır: %d\n", res.marks.size(),
           res.stoppedAtMark ? (" — " + std::string(stop) + ". MARK'ta DURDU").c_str() : "", res.unknown);
    for (size_t i = 0; i < res.marks.size(); ++i)   // açıklama tek satır (kodlanmış biçim) basılır
        printf("  MARK #%zu: satır %d, %d. olaydan sonra (%d kare): \"%s\"\n", i + 1, res.marks[i].line, res.marks[i].event,
               res.marks[i].frame, SessionRecorder::encodeNote(res.marks[i].note).substr(0, 300).c_str());
    if (const char* out = getenv("SS_REPLAY_OUT")) { std::ofstream f(out); f << box.save(); printf("  son sahne → %s\n", out); }
    check(res.error.empty(), "Kayıt oynatıldı " + res.error);
    check(res.chkMismatch == 0, "Kayıt: cihaz ile masaüstü her karede aynı " + res.firstMismatch);
    check(res.worstRes <= 1e-6 && res.worstGap <= 1e-6, "Kayıt: sert kısıtlar ve çakışıklar sağlanıyor");
    check(res.roundTrip, "Kayıt: kaydet → yükle aynı");
    check(res.undoRedo, "Kayıt: geri al → yinele aynı");
}

void register_replay() {
    RUN(test_replay_roundtrip);
    RUN(test_replay_mark);
    RUN(test_replay_rotation);
    RUN(test_replay_file);
}
