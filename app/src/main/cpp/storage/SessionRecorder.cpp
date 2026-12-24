#include "../constraints/ConstraintVisibility.h"
#include "SessionRecorder.h"
#include "../ShapeBox.h"
#include "../core/GLES_Renderer.h"
#include <atomic>
#include <cstdarg>
#include <cctype>
#include <cstdio>
#include <sstream>
#include <unordered_map>

namespace {
std::string g_path;
FILE* g_file = nullptr;
bool g_pendingFrame = false;
SessionRecorder::Settings g_settings;
long g_rotateBytes = SessionRecorder::kDefaultRotateBytes;
long g_bytes = 0;         // bu parçaya yazılan bayt
long g_headerBytes = 0;   // bu parçanın başlığı (döndürme en az eşik/4 OLAY yazıldıktan sonra: başlık büyükse peş peşe dönmesin)
int g_part = 1;
std::atomic<int> g_fingers{0};
// Döndürülen parçanın başlığındaki geri al yığını en çok bu kadar (en yeniden geriye). 50 adımlık büyük sahne geçmişi
// başlığı eşik boyuna şişirmesin; daha eskiye Geri Al oynatmada yeniden üretilmez (ölçü: tipik sahne 5–50 KB).
constexpr size_t kHistoryBudget = 2u * 1024 * 1024;

void writeLine(const std::string& s) {
    if (!g_file) return;
    fputs(s.c_str(), g_file);
    fputc('\n', g_file);
    fflush(g_file);   // çökmede de son olay dosyada olsun
    g_bytes += (long)s.size() + 1;
}

// Sahne JSON'unda OLMAYAN ama sonraki olayların sonucunu belirleyen durum (yalnız döndürülen parçada; bkz. .h).
void writeState(ShapeBox* box, GLESRenderer* r) {
    char buf[160];
    const std::string scene = box->save();
    // Geri al yığını: en yeniden geriye bütçe kadar (en üstteki = şu anki sahne, hep yazılır).
    const auto& U = box->history.undoStack;
    const auto& R = box->history.redoStack;
    size_t from = U.size(), used = 0;
    while (from > 0 && (from == U.size() || used + U[from - 1].size() <= kHistoryBudget)) { --from; used += U[from].size(); }
    size_t rFrom = R.size();   // ileri al: en yakın (back) adımlardan geriye, kalan bütçeyle
    while (rFrom > 0 && used + R[rFrom - 1].size() <= kHistoryBudget) { --rFrom; used += R[rFrom].size(); }
    snprintf(buf, sizeof buf, "HIST %zu %zu", U.size() - from, R.size() - rFrom); writeLine(buf);
    for (size_t i = from; i < U.size(); ++i) writeLine(U[i] == scene ? std::string("HU =") : "HU " + U[i]);
    for (size_t i = rFrom; i < R.size(); ++i) writeLine("HR " + R[i]);
    std::unordered_map<const Shape*, int> idx;
    for (size_t i = 0; i < box->shapes.size(); ++i) idx[box->shapes[i]] = (int)i;
    for (size_t i = 0; i < box->shapes.size(); ++i) {
        std::vector<BasicShape*> pts, bodies;
        box->shapes[i]->getSubShapes(pts, bodies);
        pts.insert(pts.end(), bodies.begin(), bodies.end());
        for (size_t k = 0; k < pts.size(); ++k)
            if (pts[k] && pts[k]->isSelected) { snprintf(buf, sizeof buf, "SEL %zu %zu", i, k); writeLine(buf); }
    }
    // Sürükleme dal hafızası (silinmiş şekle ait kayıtlar yazılmaz: oynatıcıda karşılığı yok).
    for (const auto& kv : box->dragBranchMemory) {
        auto it = idx.find(kv.first.first);
        if (it == idx.end()) continue;
        snprintf(buf, sizeof buf, "DBM %d %d %.17g %.17g", it->second, kv.first.second, kv.second.first, kv.second.second);
        writeLine(buf);
    }
    for (const auto& kv : box->dragRankBaseline) {
        auto it = idx.find(std::get<0>(kv.first));
        if (it == idx.end()) continue;
        snprintf(buf, sizeof buf, "DRB %d %d %zu %zu %d %d", it->second, std::get<1>(kv.first), std::get<2>(kv.first),
                 std::get<3>(kv.first), kv.second.first, kv.second.second ? 1 : 0);
        writeLine(buf);
    }
    {
        auto it = idx.find(box->dragLastAccepted.shape);
        if (it != idx.end()) {
            std::string l = "DLA " + std::to_string(it->second) + " " + std::to_string(box->dragLastAccepted.part) + " " +
                            std::to_string(box->dragLastAccepted.channels.size());
            for (double v : box->dragLastAccepted.channels) { snprintf(buf, sizeof buf, " %.17g", v); l += buf; }
            writeLine(l);
        }
    }
    if (!box->dragPrevFinger.empty()) {
        std::string l = "DPF " + std::to_string(box->dragPrevFinger.size());
        for (double v : box->dragPrevFinger) { snprintf(buf, sizeof buf, " %.17g", v); l += buf; }
        writeLine(l);
    }
    if (DrawingManager* dm = r ? r->drawing() : nullptr) {
        for (const auto& t : dm->carriedSnaps()) {
            int i = -1;
            if (t.shape) { auto it = idx.find(t.shape); if (it == idx.end()) continue; i = it->second; }
            snprintf(buf, sizeof buf, "DCS %d %d %d %d %.17g %.17g", (int)t.kind, i, (int)t.part, (int)t.axis, t.x, t.y);
            writeLine(buf);
        }
        if (dm->carriedOrtho()) writeLine("DCO 1");
    }
    if (InputHandler* ih = r ? r->input() : nullptr) {
        if (ih->pickCycleValid) {
            auto it = idx.find(ih->pickCycleShape);
            snprintf(buf, sizeof buf, "DPC %.9g %.9g %d %d", ih->pickCycleX, ih->pickCycleY,
                     it == idx.end() ? -1 : it->second, (int)ih->pickCyclePart);
            writeLine(buf);
        }
    }
}

void writeHeader(ShapeBox* box, GLESRenderer* r, bool withState) {
    g_bytes = 0;
    char buf[256];
    writeLine("SSREC 1");
    if (g_part > 1) { snprintf(buf, sizeof buf, "PART %d", g_part); writeLine(buf); }
    snprintf(buf, sizeof buf, "SURFACE %d %d", g_settings.w, g_settings.h); writeLine(buf);
    if (r) {
        float cx, cy, z; r->getView(cx, cy, z); snprintf(buf, sizeof buf, "VIEW %.9g %.9g %.9g", cx, cy, z); writeLine(buf);
        g_settings.mode = r->getMode();   // başlık renderer'ın GERÇEK moduyla tutarlı
    }
    snprintf(buf, sizeof buf, "SET %d %d %d %d %d %d", g_settings.snap, g_settings.pointSnap, g_settings.angleSnap,
             g_settings.grid, g_settings.ortho, g_settings.showCons); writeLine(buf);
    if (g_settings.consMode) writeLine("CONSMODE 1");   // yalnız açıkken: eski oynatıcılar başlığı tanısın
    g_settings.consView = constraint_view::mode;        // tek göz düğmesi native'de değiştirmiş olabilir
    if (g_settings.consView != constraint_view::CUSTOM) { snprintf(buf, sizeof buf, "CVIEW %d", g_settings.consView); writeLine(buf); }
    snprintf(buf, sizeof buf, "MODE %d", g_settings.mode); writeLine(buf);
    snprintf(buf, sizeof buf, "SHAPE %d", g_settings.drawShape); writeLine(buf);
    snprintf(buf, sizeof buf, "SIDES %d", g_settings.sides); writeLine(buf);
    std::string scene = box->save();
    for (char& c : scene) if (c == '\n' || c == '\r') c = ' ';
    writeLine("SCENE " + scene);
    if (withState) writeState(box, r);
    g_headerBytes = g_bytes;
    g_pendingFrame = false;
}

void rotate(ShapeBox* box, GLESRenderer* r) {
    fclose(g_file); g_file = nullptr;
    const std::string part = SessionRecorder::partPath();
    if (std::rename(g_path.c_str(), part.c_str()) != 0) std::remove(g_path.c_str());   // taşınamadıysa sınır yine korunur
    g_file = fopen(g_path.c_str(), "w");
    if (!g_file) return;
    ++g_part;
    writeHeader(box, r, /*withState=*/true);
}
}

namespace SessionRecorder {

void setPath(const std::string& path) {
    if (g_file) { fclose(g_file); g_file = nullptr; }
    g_path = path;
    g_part = 1; g_bytes = g_headerBytes = 0;
}
void setRotateBytes(long n) { g_rotateBytes = n > 0 ? n : kDefaultRotateBytes; }
long rotateBytes() { return g_rotateBytes; }
int partIndex() { return g_part; }
void setFingers(int n) { g_fingers.store(n < 0 ? 0 : n); }
std::string partPath() {
    if (g_path.empty()) return std::string();
    static const std::string ext = ".ssrec";
    if (g_path.size() > ext.size() && g_path.compare(g_path.size() - ext.size(), ext.size(), ext) == 0)
        return g_path.substr(0, g_path.size() - ext.size()) + ".part1" + ext;
    return g_path + ".part1";
}
bool enabled() { return !g_path.empty(); }
const std::string& path() { return g_path; }
Settings& settings() { return g_settings; }

void summary(ShapeBox* box, int& nShape, int& nGc, double& sum) {
    nShape = (int)box->shapes.size(); nGc = (int)box->geometricConstraints.size(); sum = 0;
    for (Shape* s : box->shapes) {
        if (auto* l = dynamic_cast<Line*>(s)) sum += l->x1 + 2 * l->y1 + 3 * l->x2 + 5 * l->y2;
        else if (auto* a = dynamic_cast<Arc*>(s)) sum += a->getCenterX() + 2 * a->getCenterY() + 7 * a->getRadius();
        else if (auto* r = dynamic_cast<Ring*>(s)) sum += r->x + 2 * r->y + 7 * r->radius;
        else if (auto* p = dynamic_cast<Point*>(s)) sum += p->x + 2 * p->y;
    }
}

void begin(ShapeBox* box, GLESRenderer* r) {
    if (g_path.empty() || !box) return;
    if (g_file) fclose(g_file);
    std::remove(partPath().c_str());   // yeni oturum: önceki parça başka oturumundu
    g_part = 1;
    g_file = fopen(g_path.c_str(), "w");
    if (!g_file) return;
    writeHeader(box, r, /*withState=*/false);   // sahne yeni açıldı / temizlendi: geçmiş tek adım, seçim ve dal hafızası boş
}

bool restoreStateLine(ShapeBox* box, GLESRenderer* r, const std::string& line) {
    std::istringstream ss(line);
    std::string op; ss >> op;
    if (op == "HIST") { box->history.undoStack.clear(); box->history.redoStack.clear(); return true; }
    if (op == "HU") {
        const std::string j = line.size() > 3 ? line.substr(3) : std::string();
        box->history.undoStack.push_back(j == "=" ? box->save() : j);
        return true;
    }
    if (op == "HR") { box->history.redoStack.push_back(line.size() > 3 ? line.substr(3) : std::string()); return true; }
    auto shapeAt = [&](int i) -> Shape* { return i >= 0 && i < (int)box->shapes.size() ? box->shapes[(size_t)i] : nullptr; };
    if (op == "SEL") {
        int i = -1, k = -1; ss >> i >> k;
        if (Shape* s = shapeAt(i)) {
            std::vector<BasicShape*> pts, bodies;
            s->getSubShapes(pts, bodies);
            pts.insert(pts.end(), bodies.begin(), bodies.end());
            if (k >= 0 && k < (int)pts.size() && pts[(size_t)k]) pts[(size_t)k]->isSelected = true;
        }
        return true;
    }
    if (op == "DBM") {
        int i = -1, c = 0; double a = 0, b = 0; ss >> i >> c >> a >> b;
        if (Shape* s = shapeAt(i)) box->dragBranchMemory[{s, c}] = {a, b};
        return true;
    }
    if (op == "DRB") {
        int i = -1, p = 0, base = 0, sticky = 0; size_t n1 = 0, n2 = 0; ss >> i >> p >> n1 >> n2 >> base >> sticky;
        if (Shape* s = shapeAt(i)) box->dragRankBaseline[std::make_tuple(s, p, n1, n2)] = {base, sticky != 0};
        return true;
    }
    if (op == "DLA") {
        int i = -1, p = -1; size_t n = 0; ss >> i >> p >> n;
        auto& rec = box->dragLastAccepted;
        rec = ShapeBox::DragLastAccepted();
        if (Shape* s = shapeAt(i)) {
            rec.shape = s; rec.part = p;
            for (size_t q = 0; q < n; ++q) { double v = 0; ss >> v; rec.channels.push_back(v); }
        }
        return true;
    }
    if (op == "DCS" || op == "DCO") {
        DrawingManager* dm = r ? r->drawing() : nullptr;
        if (!dm) return true;
        auto v = dm->carriedSnaps();
        bool o = dm->carriedOrtho();
        if (op == "DCO") o = true;
        else {
            int kind = 0, i = -1, part = 0, axis = 0; ShapeRepository::SnapTarget t;
            ss >> kind >> i >> part >> axis >> t.x >> t.y;
            t.kind = (ShapeRepository::SnapTarget::Kind)kind; t.part = (ShapeType)part; t.axis = (CoincidentMasterCategory)axis;
            t.shape = shapeAt(i);
            if (i >= 0 && !t.shape) return true;
            v.push_back(t);
        }
        dm->restoreCarriedSnaps(std::move(v), o);
        return true;
    }
    if (op == "DPC") {
        InputHandler* ih = r ? r->input() : nullptr;
        if (!ih) return true;
        float x = 0, y = 0; int i = -1, part = 0; ss >> x >> y >> i >> part;
        ih->pickCycleValid = true; ih->pickCycleX = x; ih->pickCycleY = y;
        ih->pickCycleShape = shapeAt(i); ih->pickCyclePart = (ShapeType)part;
        return true;
    }
    if (op == "DPF") {
        size_t n = 0; ss >> n;
        box->dragPrevFinger.clear();
        for (size_t q = 0; q < n; ++q) { double v = 0; ss >> v; box->dragPrevFinger.push_back(v); }
        return true;
    }
    return false;
}

void event(const char* fmt, ...) {
    if (!g_file) return;
    char buf[512];
    va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
    writeLine(buf);
    g_pendingFrame = true;
}

std::string encodeNote(const std::string& note) {
    std::string out;
    out.reserve(note.size());
    for (unsigned char c : note) {
        if (c == '\\') out += "\\\\";
        else if (c == '\n') out += "\\n";
        else if (c == '\r') out += "\\r";
        else if (c == '\t') out += "\\t";
        else if (c < 0x20 || c == 0x7f) { char b[8]; snprintf(b, sizeof b, "\\x%02x", c); out += b; }
        else out += (char)c;
    }
    return out;
}

std::string decodeNote(const std::string& s) {
    std::string out;
    for (size_t i = 0; i < s.size(); ++i) {
        if (s[i] != '\\' || i + 1 >= s.size()) { out += s[i]; continue; }
        const char n = s[++i];
        if (n == 'n') out += '\n';
        else if (n == 'r') out += '\r';
        else if (n == 't') out += '\t';
        else if (n == 'x' && i + 2 < s.size() && isxdigit((unsigned char)s[i + 1]) && isxdigit((unsigned char)s[i + 2])) {
            out += (char)std::stoi(s.substr(i + 1, 2), nullptr, 16); i += 2;
        } else out += n;   // "\\" ve bilinmeyen kaçış: karakterin kendisi
    }
    return out;
}

void mark(const std::string& note) {
    if (!g_file) return;
    std::string n = note.size() > 4000 ? note.substr(0, 4000) : note;
    // UTF-8 dizisini ortadan kesme: devam baytlarını (10xxxxxx) ve yarım kalan baş baytı at.
    if (n.size() < note.size()) {
        while (!n.empty() && ((unsigned char)n.back() & 0xC0) == 0x80) n.pop_back();
        if (!n.empty() && ((unsigned char)n.back() & 0x80)) n.pop_back();
    }
    writeLine("MARK " + encodeNote(n));
}

void frame(ShapeBox* box, GLESRenderer* r) {
    if (!g_file) return;
    if (g_pendingFrame) {
        g_pendingFrame = false;
        writeLine("F");
        int n, g; double sum; summary(box, n, g, sum);
        char buf[128]; snprintf(buf, sizeof buf, "CHK %d %d %.17g", n, g, sum); writeLine(buf);
    }
    // DÖNDÜRME: eşik aşıldı + başlıktan sonra yeterince olay + GÜVENLİ kare (parmak yok, renderer boşta; bkz. .h).
    if (r && g_bytes >= g_rotateBytes && g_bytes - g_headerBytes >= g_rotateBytes / 4 && g_fingers.load() == 0 &&
        r->isIdleForRecording())
        rotate(box, r);
}

}
