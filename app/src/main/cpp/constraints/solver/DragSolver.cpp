#include "DragSolver.h"
#include "../../ShapeBox.h"
#include <vector>
#include <cmath>
#include <algorithm>
#include <cstdio>
#include <tuple>
#include <iterator>
#include <map>
#include <set>
#include <cstdlib>
#include <string>
#include <functional>
#ifdef SS_DRAGSTATS
#include <chrono>
#endif

bool DragSolver::trace = false;
bool DragSolver::continuityGuard = (getenv("SS_NOCONTGUARD") == nullptr);   // ortam yalnız ölçüm: SS_NOCONTGUARD=1 kapatır
DragSolver::Stats& DragSolver::stats() { static Stats s; return s; }
void DragSolver::resetStats() { stats() = Stats(); }

namespace {

// Yarıçap tabanı ve yay süpürme sınırı — solveConstraints'in deneme adımındakiyle aynı kenetleme.
void clampChannels(const ConstraintSystem& sys, std::vector<double>& x) {
    for (const auto& kv : sys.indexOf) {
        if (kv.first.second == 2 && ConstraintSolver::isCircleLike(kv.first.first) && x[kv.second] < 1e-3) x[kv.second] = 1e-3;
        if (kv.first.second == 4) {
            double& sw = x[kv.second];
            sw = std::min(std::max(sw, ConstraintSolver::kMinArcSweep), 2.0 * M_PI - ConstraintSolver::kMinArcSweep);
        }
    }
}

// startDeficiency: kare başında BAĞIMLI sert satır sayısı (bkz. DragSolver::kDependentRowRatio); -1: ölçülmedi.
// failReason: oturmadıysa neden — 1 değerlendirme/Jacobian, 2 karşılanamaz (normal adım doğrusal sert artığı indiremiyor;
// bilinmeyen yoksa da 2), 3 ilerleme yok (sönüm > 1e12), 4 iterasyon tavanı. 2 davranışı etkiler (bkz. solveFrame, 1. faz
// ERİŞİM DIŞI kısayolu, Aşama B adım 2); ötekiler yalnız ölçüm (SS_DRAGSTATS). NaN ayrıca sayılır.
struct PhaseOut { bool converged = false; double hardL2 = 0.0; double hardMax = 0.0; int iters = 0; int startDeficiency = -1; int failReason = 0; };

// EN İYİ GEÇERLİ İTERASYON (Aşama B, 2026-11-16): solvePhase'in gördüğü, sert artığı KABUL toleransı içinde
// (ölçekli ≤ kFeasAcceptRatio × ölçek — oturmuş sayılan karelerle aynı ölçüt, gevşetme yok) iterasyonlardan amacı
// en küçük olanı. Aynı (t, w) ile yapılan birden çok çözüm aynı kaydı paylaşır. Faz oturmasa bile bu nokta
// geçerli bir kare sonucudur (bkz. solveFrame, 2. faz).
struct PhaseBest {
    bool have = false;
    double obj = 0.0, hardMax = 0.0;
    std::vector<double> x;
};

// Seyrek Jacobian satırı: (sütun, değer).
using SparseRow = std::vector<std::pair<size_t, double>>;

// ── SEYREK YARI-TANIMLI (quasi-definite) LDLᵀ ─────────────────────────────────────────────
// KKT matrisi K = [D  Ĵᵀ; Ĵ  −E] (D > 0 köşegen: bilinmeyen ağırlıkları; E > 0 köşegen: yumuşak satır
// 1, sert satır ν). Böyle bir matrisin LDLᵀ'si HER simetrik sıralamada vardır (Vanderbei 1995) —
// pivot aramadan, seyrek. Kararlılık için tek kural: bir SERT satır düğümü, ν (çok küçük) pivotla
// elenmesin diye, ancak kendisine sayısal olarak bağlı bir bilinmeyen elendikten SONRA seçilebilir
// (köşegeni o zaman −J²/D düzeyine iner). Sıralama: bu kuralla en küçük derece (minimum degree),
// faz başına BİR kez (sembolik); her iterasyon yalnız sayısal ayrıştırma. Fazlalık (bağımlı) sert
// satırlar Schur tümleyeninde ≈ −ν'ye iner: ν > 0 olduğu için tekillik yok, en küçük normlu adım.
class QuasiDefLDL {
public:
    // N düğüm; adj: simetrik komşuluk (kendisi hariç); isVar; armedAtStart: baştan seçilebilir satır;
    // armers[r]: r'yi "silahlandıran" (sayısal olarak anlamlı) bilinmeyen komşular.
    void analyze(int N, std::vector<std::vector<int>> adj, const std::vector<char>& isVar,
                 const std::vector<char>& armedAtStart, const std::vector<std::vector<int>>& armers) {
        N_ = N;
        order_.clear(); order_.reserve(N); pos_.assign(N, -1);
        std::vector<char> eligible(N, 0), done(N, 0);
        for (int i = 0; i < N; ++i) eligible[i] = isVar[i] || armedAtStart[i];
        std::vector<std::vector<int>> armedBy(N);   // bilinmeyen → onun elenmesiyle silahlanan satırlar
        for (int r = 0; r < N; ++r) for (int v : armers[r]) armedBy[v].push_back(r);
        std::vector<std::vector<int>> pat(N);
        for (int step = 0; step < N; ++step) {
            int best = -1; size_t bestDeg = 0;
            for (int i = 0; i < N; ++i) {
                if (done[i] || !eligible[i]) continue;
                if (best < 0 || adj[i].size() < bestDeg) { best = i; bestDeg = adj[i].size(); }
            }
            if (best < 0) {   // seçilebilir düğüm kalmadı (yalnız silahlanmamış sert satırlar): en küçük dereceli
                for (int i = 0; i < N; ++i) if (!done[i] && (best < 0 || adj[i].size() < bestDeg)) { best = i; bestDeg = adj[i].size(); }
            }
            const int p = best;
            done[p] = 1; pos_[p] = step; order_.push_back(p);
            pat[p] = adj[p];
            if (isVar[p]) for (int r : armedBy[p]) eligible[r] = 1;
            // Eleme grafı: p'nin komşuları kliğe dönüşür, p çıkar.
            const std::vector<int>& np = adj[p];
            for (int a : np) {
                std::vector<int> merged; merged.reserve(adj[a].size() + np.size());
                std::set_union(adj[a].begin(), adj[a].end(), np.begin(), np.end(), std::back_inserter(merged));
                merged.erase(std::remove_if(merged.begin(), merged.end(), [&](int q) { return q == a || q == p; }), merged.end());
                adj[a].swap(merged);
            }
            adj[p].clear();
        }
        // Sütun desenleri: konum cinsinden, sıralı.
        cols_.assign(N, {});
        for (int k = 0; k < N; ++k) {
            const int p = order_[k];
            for (int q : pat[p]) cols_[k].push_back(pos_[q]);
            std::sort(cols_[k].begin(), cols_[k].end());
        }
        nnzL_ = 0; for (auto& c : cols_) nnzL_ += c.size();
    }
    // diag: düğüm köşegenleri; entries: (satır düğümü, bilinmeyen düğümü, değer) — her çift bir kez.
    // pivotFloor: düğüm başına |pivot| alt sınırı (statik pivot; işaret korunur). Kaç pivotun
    // düzeltildiğini döner.
    // diag: düğüm köşegenleri; entries: (satır düğümü, bilinmeyen düğümü, değer) — her çift bir kez.
    // pivotFloor: düğüm başına |pivot| alt sınırı (statik pivot; beklenen işaret korunur). Kaç pivotun
    // düzeltildiğini döner (ölçümde hep 0 — ν düzenlemesi tekilliği önlüyor; güvenlik ağı).
    int factor(const std::vector<double>& diag, const std::vector<std::tuple<int, int, double>>& entries,
               const std::vector<char>& isVar, const std::vector<double>& pivotFloor) {
        d_.assign(N_, 0.0);
        vals_.assign(N_, {});
        for (int k = 0; k < N_; ++k) vals_[k].assign(cols_[k].size(), 0.0);
        for (int i = 0; i < N_; ++i) d_[pos_[i]] = diag[i];
        for (const auto& e : entries) {
            int a = pos_[std::get<0>(e)], b = pos_[std::get<1>(e)];
            if (a > b) std::swap(a, b);
            auto& c = cols_[a];
            const size_t idx = std::lower_bound(c.begin(), c.end(), b) - c.begin();
            vals_[a][idx] += std::get<2>(e);
        }
        int perturbed = 0;
        raw_.assign(N_, 0.0);
        for (int k = 0; k < N_; ++k) {
            const int node = order_[k];
            auto& ck = cols_[k]; auto& vk = vals_[k];
            const size_t nk = ck.size();
            double dk = d_[k];
            raw_[k] = dk;
            const double fl = pivotFloor[node];
            if (isVar[node]) { if (!(dk >= fl)) { dk = fl; ++perturbed; } }
            else             { if (!(dk <= -fl)) { dk = -fl; ++perturbed; } }
            d_[k] = dk;
            for (size_t a = 0; a < nk; ++a) {
                const double va = vk[a];
                if (va == 0.0) continue;
                const int i = ck[a];
                const double f = va / dk;
                d_[i] -= f * va;
                auto& ci = cols_[i]; auto& vi = vals_[i];
                size_t pos = 0;
                for (size_t b = a + 1; b < nk; ++b) {
                    const double vb = vk[b];
                    if (vb == 0.0) continue;
                    const int j = ck[b];
                    while (ci[pos] < j) ++pos;   // j ∈ desen(i) — eleme grafının garantisi; ck sıralı
                    vi[pos] -= f * vb;
                }
            }
            for (size_t a = 0; a < nk; ++a) vk[a] /= dk;
        }
        return perturbed;
    }
    void solve(std::vector<double>& b) const {   // b: düğüm sırasında; yerinde çözer
        std::vector<double> y(N_);
        for (int k = 0; k < N_; ++k) y[k] = b[order_[k]];
        for (int k = 0; k < N_; ++k) {
            const double yk = y[k];
            if (yk == 0.0) continue;
            const auto& ck = cols_[k]; const auto& vk = vals_[k];
            for (size_t a = 0; a < ck.size(); ++a) y[ck[a]] -= vk[a] * yk;
        }
        for (int k = 0; k < N_; ++k) y[k] /= d_[k];
        for (int k = N_ - 1; k >= 0; --k) {
            const auto& ck = cols_[k]; const auto& vk = vals_[k];
            double s = y[k];
            for (size_t a = 0; a < ck.size(); ++a) s -= vk[a] * y[ck[a]];
            y[k] = s;
        }
        for (int k = 0; k < N_; ++k) b[order_[k]] = y[k];
    }
    // Düğümün statik pivot düzeltmesinden ÖNCEKİ pivotu (son factor çağrısı).
    double rawPivotOfNode(int node) const { return raw_[pos_[node]]; }
    size_t nnzL() const { return nnzL_; }
    bool analyzed() const { return N_ > 0; }
    int size() const { return N_; }
private:
    int N_ = 0;
    std::vector<int> order_, pos_;
    std::vector<std::vector<int>> cols_;
    std::vector<std::vector<double>> vals_;
    std::vector<double> d_, raw_;
    size_t nnzL_ = 0;
};

// Merkezî farkla seyrek Jacobian (renk başına 2 değerlendirme). nzCols: satırın yapısal sütunları.
bool sparseJacobian(ShapeBox* box, ConstraintSystem& sys, const std::vector<std::vector<Shape*>>& rowDeps, size_t m,
                    std::vector<SparseRow>& J, std::vector<std::vector<size_t>>& nzCols) {
    const size_t n = sys.x.size();
    std::vector<int> colorOf; int numColors = 0; std::vector<Shape*> shapeOfUnknown;
    ConstraintSolver::buildJacobianColoring(sys, rowDeps, colorOf, numColors, shapeOfUnknown);
    nzCols.assign(m, {});
    {
        std::map<Shape*, std::vector<size_t>> unknownsOfShape;
        for (size_t j = 0; j < n; ++j) unknownsOfShape[shapeOfUnknown[j]].push_back(j);
        for (size_t i = 0; i < m; ++i)
            for (Shape* s : rowDeps[i]) {
                auto itS = unknownsOfShape.find(s);
                if (itS != unknownsOfShape.end()) nzCols[i].insert(nzCols[i].end(), itS->second.begin(), itS->second.end());
            }
        for (auto& c : nzCols) { std::sort(c.begin(), c.end()); c.erase(std::unique(c.begin(), c.end()), c.end()); }
    }
    J.assign(m, {});
    std::vector<std::vector<size_t>> colsOfColor(numColors);
    for (size_t j = 0; j < n; ++j) colsOfColor[colorOf[j]].push_back(j);
    std::vector<std::vector<size_t>> rowsOfCol(n);
    for (size_t i = 0; i < m; ++i) for (size_t j : nzCols[i]) rowsOfCol[j].push_back(i);
    std::vector<double> xp = sys.x, xm = sys.x, Fp, Fm;
    for (int c = 0; c < numColors; ++c) {
        for (size_t j : colsOfColor[c]) { const double e = 1e-6 * (1.0 + std::fabs(sys.x[j])); xp[j] = sys.x[j] + e; xm[j] = sys.x[j] - e; }
        ConstraintSolver::evalResiduals(box, sys, xp, Fp);
        ConstraintSolver::evalResiduals(box, sys, xm, Fm);
        if (Fp.size() != m || Fm.size() != m) return false;
        for (size_t j : colsOfColor[c]) {
            const double e = 1e-6 * (1.0 + std::fabs(sys.x[j]));
            for (size_t i : rowsOfCol[j]) J[i].push_back({j, (Fp[i] - Fm[i]) / (2 * e)});
            xp[j] = sys.x[j]; xm[j] = sys.x[j];
        }
    }
    for (auto& r : J) std::sort(r.begin(), r.end());
    return true;
}

// feasPath (yalnız 2. fazın KARE BAŞINDAN çözümü — geçerli başlangıç): GEÇERLİ YOL kipi. Ölçüldü (2026-11-16,
// makas tam açıklığın ötesi): geçerli başlangıçta Δ₀ = kTrInitMin × ölçek (0.06) parmağa olan mesafenin (0.75) çok
// altında; adımı sığdırmak için μ ve η 1e4'e çıkıyor, η normal (düzeltme) adımını öldürüyor, sert artık her
// iterasyonda doğrusal büyüyor (3e-7 → 1.2e-5, 40 iterasyon) ve |d| < Δ/2 olduğu için Δ hiç büyümüyor — faz
// oturmuyor, geçerli iterasyon da yok. Bu kipte: (1) Δ₀ hedefe olan mesafeyi de kapsar; (2) geçerli olmayan
// iterasyondan önce SÖNÜMSÜZ normal adımla (amaçsız Gauss-Newton) sert kısıtlara geri dönülür — her SQP adımı
// geçerli bir noktadan atılır ve en iyi geçerli iterasyon kaydı dolar; (3) sönümle Δ'ya sığdırılmış tam adım
// tuttuysa Δ büyür; (4) geçerli noktada (kabul toleransı içinde) "karşılanamaz" testi uygulanmaz (yuvarlama).
// Öteki çözümler bu kipe girmez (davranışları değişmez).
// patient (yalnız TEKİL karenin — dal kararı — çözümleri): "karşılanamaz" erken çıkışı ART ARDA İKİ iterasyonda
// görülmeden verilmez. Ölçüldü (2026-11-16, makas tam açıklıktan geri toplamanın ilk karesi): tam kıvrımda başlangıç
// doğrusallaştırması dejenere (normal adım ‖F̂‖ 8.838e-1'i hiç indiremiyor, oran tam 1.000), ama doğrusal olmayan çözüm
// var — çapadan başlatılan çözüm tek atışlık testle it1'de bırakılıyor, dal kararını 2. faz veriyor ve platform ters
// dala (−30) geçiyordu; sabırla çapadan çözüm oturuyor (+30). Yalnız tekil karelerde: genelde açmak paket süresini
// %24 artırıyordu (kayış/planet testlerinde gerçekten karşılanamayan 1. faz çözümleri 40 iterasyon dönüyor).
// onDeficiency (Aşama B adım 3): kare başı bağımlı satır sayısı ölçülür ölçülmez (ilk ayrıştırma) çağrılır; dönüşü
// bu çözümün patient bayrağıdır — tekillik kararı ilk çözümün İÇİNDE, ek ayrıştırma olmadan verilir.
// deficiencyOnly: yalnız bağımlı satır sayısı (startDeficiency) ölçülür, çözülmez (taban yoklaması, bkz. solveFrame).
PhaseOut solvePhase(ShapeBox* box, ConstraintSystem& sys, const std::vector<double>& t, const std::vector<double>& w,
                    PhaseBest* best = nullptr, bool feasPath = false, bool patient = false,
                    const std::function<bool(int)>* onDeficiency = nullptr, bool deficiencyOnly = false) {
    PhaseOut out;
    const size_t n = sys.x.size();
    std::vector<double> F; std::vector<char> soft; std::vector<std::vector<Shape*>> rowDeps;
    ConstraintSolver::evalResiduals(box, sys, sys.x, F, &rowDeps, &soft);
    const size_t m = F.size();
    std::vector<size_t> hard, sft;
    for (size_t i = 0; i < m; ++i) (soft[i] ? sft : hard).push_back(i);
    auto hardMax = [&](const std::vector<double>& R) { double s = 0; for (size_t i : hard) s = std::max(s, std::fabs(R[i])); return s; };
    auto hardL2  = [&](const std::vector<double>& R) { double s = 0; for (size_t i : hard) s += R[i] * R[i]; return std::sqrt(s); };
    auto finish = [&](bool ok) { out.converged = ok; out.hardMax = hardMax(F); out.hardL2 = hardL2(F); return out; };
    double xmax = 1.0; for (double v : sys.x) xmax = std::max(xmax, std::fabs(v));
    const double tolF = DragSolver::kFeasTolRatio * xmax;     // sert artık hedefi (dünya biriminde, koordinat ölçeğine göre)
    if (n == 0) { out.failReason = 2; return finish(hardMax(F) <= tolF); }

    auto objective = [&](const std::vector<double>& x, const std::vector<double>& R) {
        double o = 0;
        for (size_t j = 0; j < n; ++j) o += 0.5 * w[j] * (x[j] - t[j]) * (x[j] - t[j]);
        for (size_t i : sft) o += 0.5 * R[i] * R[i];
        return o;
    };
    auto infn = [](const std::vector<double>& a) { double s = 0; for (double q : a) s = std::max(s, std::fabs(q)); return s; };
    // Düğüm düzeni: [0, n) bilinmeyenler, [n, n+m) satırlar (yumuşak ve sert, evalResiduals sırasıyla).
    const int N = (int)(n + m);
    std::vector<char> isVar(N, 0); for (size_t j = 0; j < n; ++j) isVar[j] = 1;
    QuasiDefLDL ldl;
    std::vector<double> rowScale(m, 1.0), nu(m, 1.0), rowSd(m, 0.0);
    // rho: liyakat cezası; Delta: adım güven bölgesi (∞-norm); mu: bilinmeyen sönümü (teğet adımı sınırlar);
    // eta: sert satır sönümü (normal adımı sınırlar, Schur köşegenine oranlı).
    double rho = 1.0, Delta = 0.0, mu = 0.0, eta = 0.0;
    const double muMin = DragSolver::kMuMin;
    std::vector<SparseRow> J; std::vector<std::vector<size_t>> nzCols;
    // Geçerli yol kipi (feasPath): son geçerli iterasyon ve art arda geri dönüş adımı sayısı.
    std::vector<double> lastFeasX, lastFeasF; bool haveLastFeas = false; int restoreSteps = 0; bool infeasLast = false;
    constexpr int kMaxRestoreSteps = 4;
    for (int it = 0; it < DragSolver::kMaxIter; ++it) {
        out.iters++;
        ConstraintSolver::evalResiduals(box, sys, sys.x, F, &rowDeps);
        if (F.size() != m) { out.failReason = 1; return finish(false); }
        if (!sparseJacobian(box, sys, rowDeps, m, J, nzCols)) { out.failReason = 1; return finish(false); }
        // Sert satır ölçeği: en büyük |∂F/∂x| = 1 (Paralel'in uzunluk² ölçeği gibi farklar dengelensin).
        for (size_t i : hard) {
            double mx = 0; for (const auto& e : J[i]) mx = std::max(mx, std::fabs(e.second));
            rowScale[i] = mx > 1e-12 ? 1.0 / mx : 1.0;
        }
        std::vector<double> Fs(m, 0.0); for (size_t i : hard) Fs[i] = rowScale[i] * F[i];
        const double hF = hardMax(F);
        // Fizibilite ölçütü ÖLÇEKLİ artıkla (satır / ‖∇satır‖∞ — mesafe birimi): Paralel'in uzunluk² satırı
        // double yuvarlamasında 2e-11'de kalıyor, ölçeksiz eşik (1e-13 × 200) onu "oturmadı" sayıp 2. faza
        // düşürüyordu (ölçüldü, d2 2. kare).
        double hFs = 0; for (size_t i : hard) hFs = std::max(hFs, std::fabs(Fs[i]));
        if (best && hFs <= DragSolver::kFeasAcceptRatio * xmax) {   // geçerli iterasyon: en iyisini kaydet
            const double o = objective(sys.x, F);
            if (!best->have || o < best->obj) { best->have = true; best->obj = o; best->hardMax = hardMax(F); best->x = sys.x; }
        }
        if (Delta <= 0.0) {
            Delta = std::max(DragSolver::kTrInitMin * xmax, DragSolver::kTrInitFactor * infn(Fs));
            if (feasPath) for (size_t j = 0; j < n; ++j) Delta = std::max(Delta, std::fabs(sys.x[j] - t[j]));
            Delta = std::min(Delta, DragSolver::kTrMaxRatio * xmax);
        }
        if (!ldl.analyzed()) {
            std::vector<std::vector<int>> adj(N);
            std::vector<char> armedAtStart(N, 0);
            std::vector<std::vector<int>> armers(N);
            for (size_t i = 0; i < m; ++i) {
                const int r = (int)(n + i);
                double mx = 0; for (const auto& e : J[i]) mx = std::max(mx, std::fabs(e.second));
                for (size_t j : nzCols[i]) { adj[r].push_back((int)j); adj[j].push_back(r); }
                for (const auto& e : J[i]) if (mx > 0 && std::fabs(e.second) >= 1e-6 * mx) armers[r].push_back((int)e.first);
                armedAtStart[r] = soft[i] || nzCols[i].empty();
            }
            for (auto& a : adj) { std::sort(a.begin(), a.end()); a.erase(std::unique(a.begin(), a.end()), a.end()); }
            ldl.analyze(N, adj, isVar, armedAtStart, armers);
        }
        std::vector<std::tuple<int, int, double>> entries;
        for (size_t i = 0; i < m; ++i) {
            const double sc = soft[i] ? 1.0 : rowScale[i];
            for (const auto& e : J[i]) entries.emplace_back((int)(n + i), (int)e.first, sc * e.second);
        }
        std::vector<double> diag(N), floorv(N), diag0(N);
        auto Kmul = [&](const std::vector<double>& z, std::vector<double>& o) {   // K·z (iteratif iyileştirme)
            o.assign(N, 0.0);
            for (int i = 0; i < N; ++i) o[i] = diag0[i] * z[i];   // ν'SİZ köşegen: iyileştirme düzenlenmemiş KKT'ye yakınsar
            for (const auto& e : entries) { const int r = std::get<0>(e), c = std::get<1>(e); const double v = std::get<2>(e);
                o[r] += v * z[c]; o[c] += v * z[r]; }
        };
        // ν yanlılığı: düzenlenmiş KKT'nin çözümü sabit noktada F = ν·λ* bırakır (λ* ≠ 0: kısıt amaçla dengede;
        // ölçüldü, ν oranı 1e-8 → 2.2e-5). İyileştirme kalıntısı ν'SİZ matrisle (diag0) hesaplanır: ayrıştırma
        // ön koşullayıcı, çözüm düzenlenmemiş KKT'ninki. (Çarpan kaydırması da denendi: fazlalık satırlarda λ'nın
        // sıfır uzayı bileşeni kare kare birikip adımı bozuyordu.)
        auto kktSolve = [&](std::vector<double>& b) {
            const std::vector<double> b0 = b;
            ldl.solve(b);
            for (int ref = 0; ref < 3; ++ref) {
                std::vector<double> Kz; Kmul(b, Kz);
                std::vector<double> r(N); for (int i = 0; i < N; ++i) r[i] = b0[i] - Kz[i];
                ldl.solve(r);
                for (int i = 0; i < N; ++i) b[i] += r[i];
            }
        };
        auto linHardL2 = [&](const std::vector<double>& step) {   // ‖F̂ + Ĵ·step‖₂
            double s = 0;
            for (size_t i : hard) { double r = Fs[i]; for (const auto& e : J[i]) r += rowScale[i] * e.second * step[e.first]; s += r * r; }
            return std::sqrt(s);
        };
        auto modelChange = [&](const std::vector<double>& st) {   // q(s) − q(0)
            double q = 0;
            for (size_t j = 0; j < n; ++j) q += w[j] * ((sys.x[j] - t[j]) * st[j] + 0.5 * st[j] * st[j]);
            for (size_t i : sft) { double r = F[i]; for (const auto& e : J[i]) r += e.second * st[e.first]; q += 0.5 * (r * r - F[i] * F[i]); }
            return q;
        };
        // BİLEŞİK ADIM d = v + t.
        //   v (normal): sert satırları düzelten, D-metriğinde en küçük, η ile Levenberg sönümlü adım —
        //     [D+μ Jᵀ; J −(ν+η·s)]·[v; ·] = [0; −F̂]. η > 0 iken v kısıtları KISMEN düzeltir (dejenere /
        //     ikinci mertebeden kısıtlarda en küçük normlu Newton adımı çok büyük: ölçüldü, dizi kanalında
        //     parmak 0.67 iken 11.3).
        //   t (teğet): η'SIZ KKT ile, J·t = 0 içinde, v'den sonra modeli küçülten adım. η amaçla YARIŞMAZ —
        //     ilk sürümde tek KKT'de η sert satırları cezaya çeviriyor, kayma (fillet) 1.72 artıkta
        //     amaçla dengede takılıyordu.
        // μ (bilinmeyen sönümü) t'yi, η v'yi sınırlar; ikisi de adım Δ'ya sığana dek büyür.
        auto buildDiag = [&](double etaNow) {
            for (size_t j = 0; j < n; ++j) { diag[j] = diag0[j] = w[j] + mu; floorv[j] = 1e-12 * w[j]; }
            for (size_t i : sft) { diag[n + i] = diag0[n + i] = -1.0; floorv[n + i] = 1e-12; }
            for (size_t i : hard) {   // ν: satırın kendi Schur köşegeni tahmininin kNuRatio katı
                double sd = 0; for (const auto& e : J[i]) sd += e.second * e.second * rowScale[i] * rowScale[i] / (w[e.first] + mu);
                rowSd[i] = sd;
                nu[i] = std::max((DragSolver::kNuRatio + etaNow) * sd, 1e-300);
                diag[n + i] = -nu[i]; floorv[n + i] = nu[i];
                diag0[n + i] = -etaNow * sd;   // iyileştirmenin hedefi: ν'siz, yalnız bilinçli sönüm (η) içeren KKT
            }
            DragSolver::stats().staticPivots += ldl.factor(diag, entries, isVar, floorv);
        };
        std::vector<double> bd, bv, d, v;
        if (feasPath && hFs <= DragSolver::kFeasAcceptRatio * xmax) { lastFeasX = sys.x; lastFeasF = F; haveLastFeas = true; restoreSteps = 0; }
        if (feasPath && hFs > DragSolver::kFeasAcceptRatio * xmax) {   // GEÇERLİ YOL: önce sert kısıtlara geri dön
            // Geri dönüş birkaç Newton adımında oturmuyor ya da artığı büyütüyorsa (adım kıvrımın ötesine taşıdı —
            // ölçüldü, makas tam açıklığın ötesinde |d| 4.8: 0.118 → 0.146) son GEÇERLİ noktaya dönülür ve Δ küçülür.
            auto rollback = [&]() {
                if (!haveLastFeas) return false;
                sys.x = lastFeasX; F = lastFeasF; restoreSteps = 0;
                Delta *= 0.25;
                if (DragSolver::trace) fprintf(stderr, "    it%d geri dönüş tutmadı: son geçerli noktaya, Δ → %.2e\n", it, Delta);
                return Delta > DragSolver::kStepTolRatio * xmax;
            };
            if (++restoreSteps > kMaxRestoreSteps) {
                if (rollback()) continue;
                out.failReason = 2; return finish(false);
            }
            const double muSave = mu; mu = 0.0;
            buildDiag(0.0);
            mu = muSave;
            bv.assign(N, 0.0);
            for (size_t i : hard) bv[n + i] = -Fs[i];
            kktSolve(bv);
            std::vector<double> xr = sys.x, Fr;
            for (size_t j = 0; j < n; ++j) xr[j] += bv[j];
            clampChannels(sys, xr);
            ConstraintSolver::evalResiduals(box, sys, xr, Fr);
            double hr = 0; if (Fr.size() == m) for (size_t i : hard) hr = std::max(hr, std::fabs(rowScale[i] * Fr[i]));
            if (DragSolver::trace) fprintf(stderr, "    it%d geri dönüş: sert (ölçekli) %.3e -> %.3e\n", it, hFs, hr);
            if (Fr.size() == m && hr < hFs) { sys.x.swap(xr); F.swap(Fr); continue; }
            if (rollback()) continue;
            out.failReason = 2;   // geri dönülemiyor: en iyi geçerli iterasyon kayıtta
            return finish(false);
        }
        for (int tryMu = 0; ; ++tryMu) {
            buildDiag(eta);
            if (out.startDeficiency < 0 && mu == 0.0 && eta == 0.0) {
                // Sert satırın Schur pivotu S = −(ham pivot + ν); S / (kendi Ĵ·D⁻¹·Ĵᵀ köşegeni) ∈ [0, 1] satırın,
                // kendinden önce elenenlerin açtığı uzaya DİK kalan payıdır (D-metriğinde). ~0: bağımlı satır —
                // fazlalık kısıt (kalıcı) ya da kıvrım / ölü nokta (geçici). Sayı elenme sırasından bağımsız (rank).
                int dep = 0;
                for (size_t i : hard) {
                    if (rowSd[i] <= 0.0) continue;
                    const double S = -(ldl.rawPivotOfNode((int)(n + i)) + nu[i]);
                    if (S <= DragSolver::kDependentRowRatio * rowSd[i]) ++dep;
                }
                out.startDeficiency = dep;
                // Tekillik kararı (Aşama B adım 3): ağır çözümlerden ÖNCE, bu çözümün kendi sabırlılığı dahil.
                if (onDeficiency) patient = (*onDeficiency)(dep);
                if (deficiencyOnly) { out.failReason = 1; return finish(false); }
            }
            bv.assign(N, 0.0);
            for (size_t i : hard) bv[n + i] = -Fs[i];
            kktSolve(bv);
            v.assign(bv.begin(), bv.begin() + n);
            if (eta > 0.0) buildDiag(0.0);
            bd.assign(N, 0.0);
            for (size_t j = 0; j < n; ++j) bd[j] = -w[j] * (sys.x[j] - t[j]) - (w[j] + mu) * v[j];
            for (size_t i : sft) { double r = F[i]; for (const auto& e : J[i]) r += e.second * v[e.first]; bd[n + i] = -r; }
            kktSolve(bd);
            d.resize(n);
            for (size_t j = 0; j < n; ++j) d[j] = v[j] + bd[j];
            if (infn(d) <= Delta || tryMu >= DragSolver::kMuTries) break;
            mu = std::max(mu * 10.0, muMin); eta = std::max(eta * 10.0, DragSolver::kEtaMin);
        }
        const double FsL2 = linHardL2(std::vector<double>(n, 0.0));
        const double f0 = objective(sys.x, F);
        const double qFull = modelChange(d);
        if (hFs <= tolF && mu == 0.0 && eta == 0.0 && (infn(d) <= DragSolver::kStepTolRatio * xmax || -qFull <= DragSolver::kObjTolRatio * f0 + 1e-300))
            return finish(true);
        // Yuvarlama tabanı: önerilen adım ihmal edilebilir ve sert artık kabul eşiğinin altında (ölçüldü: kam
        // strok dışı karesinde 1.3e-11'de |d| = 3e-15 ile 40 iterasyon dönülüp kare reddediliyordu).
        if (eta == 0.0 && infn(d) <= DragSolver::kStepTolRatio * xmax && hFs <= DragSolver::kFeasAcceptRatio * xmax)
            return finish(true);
        const bool infeasNow = eta == 0.0 && hFs > tolF && FsL2 > 0 && linHardL2(v) >= DragSolver::kInfeasibleRatio * FsL2 &&
            !(feasPath && hFs <= DragSolver::kFeasAcceptRatio * xmax);
        const bool infeasPrev = infeasLast; infeasLast = infeasNow;
        if (infeasNow && (infeasPrev || !patient)) {
            if (DragSolver::trace) fprintf(stderr, "    it%d karşılanamaz: ‖F̂‖ %.3e, normal adımla %.3e\n", it, FsL2, linHardL2(v));
            out.failReason = 2;
            return finish(false);
        }
        // Çizgi araması (prototipteki gibi), önüne ikinci mertebe düzeltme (SOC); liyakat aşağıda.
        const double dn = infn(d);
        if (dn > Delta) {   // μ denemeleri bitti ama adım hâlâ büyük: sönümü artırıp sonraki iterasyona
            mu = std::max(mu * 100.0, muMin); eta = std::max(eta * 100.0, DragSolver::kEtaMin);
            if (DragSolver::trace) fprintf(stderr, "    it%d adım %.2e > Δ %.2e, μ → %.1e\n", it, dn, Delta, mu);
            continue;
        }
        // Liyakat φ = f + ρ‖F̂‖₂, ρ öngörülen azalmadan (Nocedal–Wright 18.36): ρ ≥ q(d) / ((1−σ)·Δ‖F̂‖_doğrusal).
        // λ'dan türetilen ρ (prototipteki 2|λ|∞ + 1) KULLANILMAZ: fazlalık satır çiftinde λ'nın sıfır uzayı
        // bileşeni keyfî büyüyor (ölçüldü: |λ| 1.5e5, gerçek kuvvet ~1e-3) ve ρ amacı tamamen bastırıyordu.
        const double linRed = FsL2 - linHardL2(d);
        if (linRed > 0) rho = std::max(rho, qFull / ((1.0 - 0.1) * linRed) + 1e-12);
        {   // ρ ≥ 2‖∇f‖₂ — kesin ceza için ρ > ‖λ*‖ gerekir; satırlar ‖∇‖∞ = 1'e ölçekli olduğundan ‖λ*‖ ≈ ‖∇f‖
            // (dejenere olmayan J'de). Yalnız öngörü kuralı yetmiyor: 2. fazda parmak çekişi (∇f ~ 1e4) ρ = 5.9e3
            // ile sert artığı 0.8 → 4.5'e büyütmeye razı oluyordu (ölçüldü, kam strok dışı).
            std::vector<double> g(n);
            for (size_t j = 0; j < n; ++j) g[j] = w[j] * (sys.x[j] - t[j]);
            for (size_t i : sft) for (const auto& e : J[i]) g[e.first] += e.second * F[i];
            double gn = 0; for (double q : g) gn += q * q;
            rho = std::max(rho, 2.0 * std::sqrt(gn));
        }
        const double rhoTry = rho;
        const double pred = -qFull + rhoTry * std::max(linRed, 0.0);
        auto merit = [&](const std::vector<double>& x, const std::vector<double>& R) {
            double s = 0; for (size_t i : hard) { const double q = rowScale[i] * R[i]; s += q * q; }
            return objective(x, R) + rhoTry * std::sqrt(s);
        };
        const double phi0 = merit(sys.x, F);
        if (pred <= 0) {   // inişe yön yok: oturduysa yakınsadı, değilse sönümü artır
            if (hFs <= DragSolver::kFeasAcceptRatio * xmax) return finish(true);
            mu = std::max(mu * 10.0, muMin); eta = std::max(eta * 10.0, DragSolver::kEtaMin);
            continue;
        }
        std::vector<double> xTry, Ftry;
        bool took = false, soc = false; double alpha = 1.0;
        for (int bt = 0; bt < 8 && !took; ++bt, alpha *= 0.5) {
            xTry = sys.x;
            for (size_t j = 0; j < n; ++j) xTry[j] += alpha * d[j];
            clampChannels(sys, xTry);
            ConstraintSolver::evalResiduals(box, sys, xTry, Ftry);
            if (Ftry.size() != m) continue;
            if (merit(xTry, Ftry) <= phi0 - 1e-4 * alpha * pred) { took = true; break; }
            if (bt == 0) {   // tam adım tutmadı: ikinci mertebe düzeltme (Maratos etkisi / kenetlenen kanallar)
                std::vector<double> bc(N, 0.0);
                for (size_t i : hard) bc[n + i] = -rowScale[i] * Ftry[i];
                kktSolve(bc);
                std::vector<double> x2 = xTry, F2;
                for (size_t j = 0; j < n; ++j) x2[j] += bc[j];
                clampChannels(sys, x2);
                ConstraintSolver::evalResiduals(box, sys, x2, F2);
                if (F2.size() == m && merit(x2, F2) <= phi0 - 1e-4 * pred) {
                    xTry.swap(x2); Ftry.swap(F2); took = true; soc = true; DragSolver::stats().socAccepted++; break;
                }
            }
        }
        if (DragSolver::trace)
            fprintf(stderr, "    it%d hard %.3e -> %.3e |v| %.2e |d| %.2e Δ %.2e μ %.1e η %.1e α %.4f%s ρ %.2e obj %.6e q %.2e\n",
                    it, hF, took ? hardMax(Ftry) : 0.0, infn(v), dn, Delta, mu, eta, took ? alpha : 0.0, soc ? " SOC" : "", rhoTry, f0, qFull);
        if (took) {
            sys.x.swap(xTry); F.swap(Ftry);
            if (alpha == 1.0 && (dn >= 0.5 * Delta || (feasPath && mu > 0.0))) Delta = std::min(2.0 * Delta, DragSolver::kTrMaxRatio * xmax);
            // Tam adım tuttuysa sönüm azalır; çizgi araması adımı ≤ 1/4'e kestiyse model (kısıt eğriliğini
            // görmeyen Gauss-Newton) teğet yönde güvenilmez: μ büyür (ölçüldü: dizi kanalında μ = 0 iken
            // 30 iterasyon boyunca α = 1/32, teğet adım 0.3, sert artık 1e-3 → 3e-5).
            if (alpha == 1.0) { mu *= 0.1; if (mu < muMin) mu = 0.0; eta *= 0.1; if (eta < DragSolver::kEtaMin) eta = 0.0; }
            else if (alpha <= 0.25) mu = std::max(mu * 10.0, muMin);
            double hs = 0; for (size_t i : hard) hs = std::max(hs, std::fabs(rowScale[i] * F[i]));
            if (hs <= tolF && alpha * dn <= DragSolver::kStepTolRatio * xmax) return finish(true);
        } else {
            mu = std::max(mu * 100.0, muMin); eta = std::max(eta * 100.0, DragSolver::kEtaMin);
            // İlerleme yok: yuvarlama tabanında takıldıysa (ölçekli artık ≤ kabul eşiği) oturmuş say.
            double hs = 0; for (size_t i : hard) hs = std::max(hs, std::fabs(rowScale[i] * F[i]));
            if (hs <= DragSolver::kFeasAcceptRatio * xmax) return finish(true);
            if (mu > 1e12) { out.failReason = 3; return finish(false); }
        }
    }
    DragSolver::stats().maxIterHits++;
    out.failReason = 4;
    if (best && !F.empty()) {   // son iterasyon döngü başında denetlenmedi (ölçek: son Jacobian'ın satır ölçeği)
        double hs = 0; for (size_t i : hard) hs = std::max(hs, std::fabs(rowScale[i] * F[i]));
        const double o = objective(sys.x, F);
        if (hs <= DragSolver::kFeasAcceptRatio * xmax && (!best->have || o < best->obj)) {
            best->have = true; best->obj = o; best->hardMax = hardMax(F); best->x = sys.x;
        }
    }
    return finish(hardMax(F) <= DragSolver::kFeasAcceptRatio * xmax);
}

// Ölçüm sarmalayıcısı (Aşama B): SS_DRAGSTATS yoksa doğrudan solvePhase.
PhaseOut runPhase(ShapeBox* box, ConstraintSystem& sys, const std::vector<double>& t, const std::vector<double>& w,
                  PhaseBest* best = nullptr, bool feasPath = false, bool patient = false,
                  const std::function<bool(int)>* onDeficiency = nullptr) {
#ifdef SS_DRAGSTATS
    PhaseOut po = solvePhase(box, sys, t, w, best, feasPath, patient, onDeficiency);
    DragSolver::Stats& st = DragSolver::stats();
    st.phaseSolves++; st.phaseItersSum += po.iters; st.phaseItersMax = std::max<long>(st.phaseItersMax, po.iters);
    if (!po.converged) {
        if (!(po.hardMax == po.hardMax)) st.failNaN++;
        else if (po.failReason == 1) st.failEval++;
        else if (po.failReason == 2) st.failInfeasible++;
        else if (po.failReason == 3) st.failNoProgress++;
        else st.failIterCap++;
    }
    return po;
#else
    return solvePhase(box, sys, t, w, best, feasPath, patient, onDeficiency);
#endif
}

// solvePhase'in amacı (½Σw(x−t)² + ½‖S‖²) verilen noktada — yalnız karşılaştırma için.
double objectiveAt(ShapeBox* box, const ConstraintSystem& sys, const std::vector<double>& x,
                   const std::vector<double>& t, const std::vector<double>& w) {
    std::vector<double> F; std::vector<char> soft; std::vector<std::vector<Shape*>> deps;
    ConstraintSolver::evalResiduals(box, sys, x, F, &deps, &soft);
    double o = 0;
    for (size_t j = 0; j < x.size(); ++j) o += 0.5 * w[j] * (x[j] - t[j]) * (x[j] - t[j]);
    for (size_t i = 0; i < F.size() && i < soft.size(); ++i) if (soft[i]) o += 0.5 * F[i] * F[i];
    return o;
}

#ifdef SS_DRAGSTATS
// KARE GÜNLÜĞÜ (Aşama B adım 2): SS_DRAGFRAMELOG=1 iken her kare için stdout'a tek satır "[FRAME] ms=… <adımlar>":
// P1/P1S/P2/P2S:r<neden>/<iter>/d<bağımlı satır> (kare başından çözüm; S tekil tekrar), a: çapadan, k: kıvrımdan
// kurtarma, f: 2. faz kare başından (* seçildi), [dep base st] tekillik, SKIP / NOMEM erişim dışı kısayolu,
// gf: 2. faz sonucunda grip–parmak uzaklığı, =OK1/OK2/STARTOK/BEST/FAIL sonuç. Testin [DRAGSTATS] satırından önce basılır.
std::string& flog() { static std::string s; return s; }
bool flogOn() { static int on = -1; if (on < 0) { const char* e = getenv("SS_DRAGFRAMELOG"); on = (e && *e == '1') ? 1 : 0; } return on == 1; }
// Kare başına ölçüm kaydı: her dönüş yolunda yıkıcı süre ve kare bayraklarını toplar.
struct FrameRec {
    std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    bool anchorSingular = false, anchorUnconverged = false, kick = false, kickOk = false;
    ~FrameRec() {
        DragSolver::Stats& st = DragSolver::stats();
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        st.frameMsSum += ms; st.frameMsMax = std::max(st.frameMsMax, ms);
        if (anchorSingular) st.anchorFramesSingular++;
        if (anchorUnconverged) st.anchorFramesUnconverged++;
        if (kick) st.kickFrames++;
        if (kickOk) st.kickRescueFrames++;
        if (flogOn()) { printf("[FRAME] ms=%.4f %s\n", ms, flog().c_str()); }
        flog().clear();
    }
};
#define FL(...) do { if (flogOn()) { char b_[256]; snprintf(b_, sizeof b_, __VA_ARGS__); flog() += b_; } } while (0)
#define SS_DS(stmt) do { stmt; } while (0)
#else
#define SS_DS(stmt) do { } while (0)
#define FL(...) do { } while (0)
#endif

// DÖNMENİN KISALTMASI GERİ VERİLİR (2026-12-23, kullanıcı telefonda: Paralel iki çizgiden üsttekini ucundan birkaç tur çevirince
// alttaki noktaya indi). Paralel / Açı yalnız DOĞRULTUYU belirler; "yerinde kal" amacının en yakın çözümü serbest ucu yeni
// doğrultuya İZDÜŞÜRÜR: boy her karede cos(dönüş) ile çarpılır ve birikir (10°'lik karelerle tur başına ×0.59, hıza bağlı).
// Ucun doğrultu boyunca yeri hiçbir kısıta girmiyorsa boy = kare başı boy + öbür ucun doğrultu boyunca hareketi yapılır
// (yön olarak iki doğrultunun ortası: kare geri oynatılınca tam geri döner). Dönmeyen çizgiye dokunulmaz; sert satırlar değişmez.
//
// Uç serbest: ona bağlı kısıt yok ve çakıştığı şekiller yalnız kısıtsız çizgi / noktalar (köşe birlikte kayar).
void restoreRotationLoss(ShapeBox* box, ConstraintSystem& sys, Shape* moved) {
    std::set<Shape*> constrained;
    std::set<std::pair<Shape*, ShapeType>> heldGrips;
    std::set<Shape*> sized;
    std::map<Shape*, Line*> parallelTo;
    std::set<Shape*> directed;
    for (const auto& gc : box->geometricConstraints) {
        for (Shape* q : {gc.shape, gc.shapeB, gc.axisShape}) if (q) constrained.insert(q);
        switch (gc.type) {
            case GC_PARALLEL:
                parallelTo[gc.shape] = dynamic_cast<Line*>(gc.shapeB); parallelTo[gc.shapeB] = dynamic_cast<Line*>(gc.shape);
                directed.insert(gc.shape); directed.insert(gc.shapeB); break;
            case GC_ANGLE:
                directed.insert(gc.shape); if (gc.shapeB) directed.insert(gc.shapeB); break;
            case GC_HORIZONTAL: case GC_VERTICAL: case GC_TANGENT: break;       // sonsuz doğru
            case GC_LENGTH: case GC_EQUAL_LENGTH:
                sized.insert(gc.shape); if (gc.shapeB) sized.insert(gc.shapeB); break;
            default:                                                            // uca bağlı türler; grip'siz taraf = sonsuz doğru
                heldGrips.insert({gc.shape, gc.gripA}); if (gc.shapeB) heldGrips.insert({gc.shapeB, gc.gripB});
        }
    }
    if (directed.empty()) return;
    auto channel = [&](Shape* s, int c) { auto it = sys.indexOf.find({s, c}); return it == sys.indexOf.end() ? -1 : (int)it->second; };
    // Uçla birlikte kayacak x kanalları (y = +1); boş: uç serbest değil.
    auto freeEnd = [&](Line* l, ShapeType end) {
        std::vector<std::pair<Shape*, int>> out;
        if (heldGrips.count({l, end})) return out;
        const int g = box->findGroupFor(l, end);
        if (g < 0) { out.push_back({l, end == START_POINT ? 0 : 2}); }
        else {
            const auto& grp = box->coincidentGroups[g];
            if (grp.pin != CMC_GRIP) return out;
            for (const auto& m : grp.members) {
                const bool line = dynamic_cast<Line*>(m.first), point = dynamic_cast<Point*>(m.first);
                if (m.first != l && (m.first == moved || constrained.count(m.first) || !(line || point))) return std::vector<std::pair<Shape*, int>>();
                out.push_back({m.first, line && m.second == END_POINT ? 2 : 0});
            }
        }
        for (const auto& m : out)
            if (channel(m.first, m.second) < 0 || channel(m.first, m.second + 1) < 0) return std::vector<std::pair<Shape*, int>>();
        return out;
    };
    for (Shape* s : directed) {
        auto* l = dynamic_cast<Line*>(s);
        if (!l || s == moved || sized.count(s)) continue;
        int j[4]; bool all = true;
        for (int c = 0; c < 4; ++c) all = (j[c] = channel(s, c)) >= 0 && all;
        if (!all) continue;
        double p[4], q[4];
        for (int c = 0; c < 4; ++c) { p[c] = sys.x0[j[c]]; q[c] = sys.x[j[c]]; }
        const double L0 = std::hypot(p[2] - p[0], p[3] - p[1]), L1 = std::hypot(q[2] - q[0], q[3] - q[1]);
        if (L0 < 1e-9 || L1 < 1e-9) continue;
        const double ux = (p[2] - p[0]) / L0, uy = (p[3] - p[1]) / L0;
        double vx = (q[2] - q[0]) / L1, vy = (q[3] - q[1]) / L1;
        auto par = parallelTo.find(s);      // boy çok kısaldıysa kendi doğrultusu gürültülü: eşininki tam
        if (par != parallelTo.end() && par->second) {
            double r[4]; for (int c = 0; c < 4; ++c) r[c] = ConstraintSolver::readChannel(par->second, c, sys, sys.x);
            const double Lp = std::hypot(r[2] - r[0], r[3] - r[1]);
            if (Lp > 1e-9) {
                const double sg = (r[2] - r[0]) * vx + (r[3] - r[1]) * vy < 0.0 ? -1.0 : 1.0;
                vx = sg * (r[2] - r[0]) / Lp; vy = sg * (r[3] - r[1]) / Lp;
            }
        }
        const double cosT = ux * vx + uy * vy;
        if (std::fabs(ux * vy - uy * vx) < 1e-12 || cosT < 0.0) continue;
        const auto fs = freeEnd(l, START_POINT), fe = freeEnd(l, END_POINT);
        double px, py, a, b;                // yeni uçlar: (px, py) + a·v ve + b·v
        if (!fs.empty() && !fe.empty()) { px = 0.5 * (q[0] + q[2]); py = 0.5 * (q[1] + q[3]); a = -0.5 * L0; b = 0.5 * L0; }
        else if (!fs.empty() || !fe.empty()) {
            const int o = fe.empty() ? 2 : 0;       // yeri belirli uç
            const double m = std::hypot(ux + vx, uy + vy), mx = (ux + vx) / m, my = (uy + vy) / m;
            const double shift = (q[o] - p[o]) * mx + (q[o + 1] - p[o + 1]) * my;
            const double L = fe.empty() ? L0 + shift : L0 - shift;
            if (L <= 0.0) continue;
            px = q[o]; py = q[o + 1]; a = fe.empty() ? -L : 0.0; b = fe.empty() ? 0.0 : L;
        } else continue;
        for (const auto& m : fs) { sys.x[channel(m.first, m.second)] = px + a * vx; sys.x[channel(m.first, m.second + 1)] = py + a * vy; }
        for (const auto& m : fe) { sys.x[channel(m.first, m.second)] = px + b * vx; sys.x[channel(m.first, m.second + 1)] = py + b * vy; }
    }
}

}  // namespace

DragSolver::Result DragSolver::solveFrame(ShapeBox* box, Shape* moved, ShapeType part,
                                          const std::vector<Shape*>* frameSub, const std::vector<double>* frameSnap,
                                          const double* rawFinger, const double* bodyFinger) {
    Stats& st = stats();
    st.frames++;
    long framesIters = 0;
#ifdef SS_DRAGSTATS
    FrameRec rec;
#endif

    // Sürüklenen grip'e (gövde sürüklemesinde herhangi bir grip'ine) ÇAKIŞIK şekiller parmağı birebir
    // izlemek ZORUNDA: "yerinde kal" ağırlığı onlara uygulanmaz, sürüklenen şeklinkiyle aynıdır
    // (LM çözücüsündeki (solveConstraints) weldedToDraggedGrip muafiyetinin karşılığı).
    std::set<Shape*> welded;
    if (moved) {
        const bool wholeShape = (part == NONE || part == BODY_LINE || part == BODY_ARC || part == BODY_RING ||
                                 part == BODY_ELLIPSE || part == BODY_POINT);
        for (const auto& g : box->coincidentGroups) {
            bool has = false;
            for (const auto& mb : g.members) if (mb.first == moved && (wholeShape || mb.second == part)) { has = true; break; }
            if (has) for (const auto& mb : g.members) welded.insert(mb.first);
        }
    }
    std::set<Shape*> own = welded;   // dal hafızasının DIŞINDA kalanlar: sürüklenen + çakışıkları
    if (moved) own.insert(moved);
    auto weights = [&](const ConstraintSystem& sys, std::vector<double>& w, bool fingerSoft) {
        const double ownW = fingerSoft ? kWDraggedOwnPhase2 : kWDraggedOwn;
        w.assign(sys.x.size(), kWIdle);
        for (const auto& kv : sys.indexOf) {
            if (kv.first.first != moved) { if (welded.count(kv.first.first)) w[kv.second] = ownW; continue; }
            bool grip = ConstraintSolver::isDragChannelFixed(moved, kv.first.second, part);
            // Gövdeden yarıçapı çekilen yay: yalnız yarıçap parmağı izler, açıları kısıtlar belirler (bkz. Shape::dragFreesArcSweeps).
            if (part == BODY_ARC && moved->dragFreesArcSweeps && kv.first.second >= 3) grip = false;
            w[kv.second] = (grip && fingerSoft && !sys.bodyGrabLine) ? kWFinger : ownW;   // gövde: tutulan nokta satırı
        }
    };
    // Dal hafızası: sürüklenen / çakışık olmayan, kaydı GEÇERLİ (canlı değer = kayıtlı son değer) kanalların
    // {bilinmeyen sırası, çapa} listesi.
    auto anchorsOf = [&](const ConstraintSystem& sys) {
        std::vector<std::pair<size_t, double>> a;
        double xmax = 1.0; for (double v : sys.x0) xmax = std::max(xmax, std::fabs(v));
        const double tol = kBranchMatchRatio * xmax;
        for (const auto& kv : sys.indexOf) {
            if (own.count(kv.first.first)) continue;
            auto it = box->dragBranchMemory.find(kv.first);
            if (it == box->dragBranchMemory.end()) continue;
            if (std::fabs(sys.x0[kv.second] - it->second.second) > tol) continue;   // başka bir işlem değiştirmiş
            a.push_back({kv.second, it->second.first});
        }
        return a;
    };
    auto anchorDist = [](const ConstraintSystem& sys, const std::vector<std::pair<size_t, double>>& a) {
        double d = 0; for (const auto& e : a) d += (sys.x[e.first] - e.second) * (sys.x[e.first] - e.second); return d;
    };
    // ── KAZARA BİRLEŞME BEKÇİSİ (bkz. DragSolver.h, kCoalesceRatio) ──
    // Alt-grafın noktaları (gripChannels'ın verdiği iki kanallı grip'ler), box->shapes sırasıyla (deterministik).
    struct GPt { Shape* s; int part; int cx, cy; };
    auto pointsOf = [&](const ConstraintSystem& sys) {
        static const ShapeType kParts[] = {START_POINT, END_POINT, CENTER_POINT_ARC, CENTER_POINT_RING, CENTER_POINT_ELLIPSE, BODY_POINT};
        std::vector<GPt> pts;
        for (Shape* s : box->shapes) {
            if (!sys.subgraphSet.count(s) && s != moved) continue;
            for (ShapeType p : kParts) { int cx, cy; if (ConstraintSolver::gripChannels(s, p, cx, cy)) pts.push_back({s, (int)p, cx, cy}); }
        }
        return pts;
    };
    // Bağlı (bekçi dışı): aynı şekil, aynı çakışıklık grubu ya da ikisi de ORİJİNE çivili gruplarda (kayıtta her orijin
    // üyesi ayrı grup olabiliyor — ölçüldü, Peaucellier'de G / OA / OB başları: her karede 3 "birleşik" çift).
    auto bound = [&](const GPt& a, const GPt& b) {
        if (a.s == b.s) return true;
        const int ga = box->findGroupFor(a.s, (ShapeType)a.part);
        if (ga < 0) return false;
        const int gb = box->findGroupFor(b.s, (ShapeType)b.part);
        if (ga == gb) return true;
        return gb >= 0 && box->coincidentGroups[ga].pin == CMC_ORIGIN && box->coincidentGroups[gb].pin == CMC_ORIGIN;
    };
    auto readMap = [](const ShapeBox::DragChannelMap& m, Shape* s, int ch, double& v) {
        auto it = m.find({s, ch}); if (it == m.end()) return false; v = it->second; return true;
    };
    auto distSys = [&](const ConstraintSystem& sys, const GPt& a, const GPt& b) {
        return std::hypot(ConstraintSolver::readChannel(a.s, a.cx, sys, sys.x) - ConstraintSolver::readChannel(b.s, b.cx, sys, sys.x),
                          ConstraintSolver::readChannel(a.s, a.cy, sys, sys.x) - ConstraintSolver::readChannel(b.s, b.cy, sys, sys.x));
    };
    auto scaleOf = [](const std::vector<double>& x) { double m = 1.0; for (double v : x) m = std::max(m, std::fabs(v)); return m; };
    // Birbirine ≤ tol yakın BAĞSIZ nokta çiftleri (i < j), x'e göre sıralayıp süpürerek — O(n log n). Düz O(n²) tarama
    // (her çiftte bound → findGroupFor) 250 daireli sahnede tek enforceConstraints'i ölçülür biçimde yavaşlatıyordu.
    auto nearPairs = [&](const std::vector<GPt>& pts, const std::vector<double>& px, const std::vector<double>& py, double tol) {
        std::vector<size_t> ord(pts.size());
        for (size_t i = 0; i < ord.size(); ++i) ord[i] = i;
        std::sort(ord.begin(), ord.end(), [&](size_t a, size_t b) { return px[a] < px[b] || (px[a] == px[b] && a < b); });
        std::vector<std::pair<int, int>> out;
        for (size_t u = 0; u < ord.size(); ++u)
            for (size_t v = u + 1; v < ord.size() && px[ord[v]] - px[ord[u]] <= tol; ++v) {
                const size_t i = std::min(ord[u], ord[v]), j = std::max(ord[u], ord[v]);
                if (std::hypot(px[i] - px[j], py[i] - py[j]) > tol || bound(pts[i], pts[j])) continue;
                out.push_back({(int)i, (int)j});
            }
        std::sort(out.begin(), out.end());   // deterministik sıra (box->shapes sırası)
        return out;
    };
    {   // Süreklilik: kare başı (sürüklenen + çakışıkları dışı) son kabul edilen kayıtla eşleşmiyorsa araya başka işlem girmiş.
        auto& hist = box->dragAcceptedHistory;
        if (!hist.empty()) {
            bool same = true;
            for (Shape* s : box->shapes) {
                if (s == moved || welded.count(s)) continue;
                const int nc = ConstraintSolver::channelCountFor(s);
                bool any = false; for (int c = 0; c < nc; ++c) if (hist.back().count({s, c})) { any = true; break; }
                if (!any) continue;
                for (int c = 0; c < nc && same; ++c) {
                    double v; const double live = ConstraintSolver::liveChannel(s, c);
                    if (!readMap(hist.back(), s, c, v) || std::fabs(v - live) > kBranchMatchRatio * std::max(1.0, std::fabs(live))) same = false;
                }
                if (!same) break;
            }
            if (!same) { hist.clear(); box->dragOpenSnapshot = ShapeBox::DragOpenSnapshot(); }
        }
    }
    auto accept = [&](ConstraintSystem& sys, const PhaseOut& po) {
        restoreRotationLoss(box, sys, moved);
        st.worstHardResidual = std::max(st.worstHardResidual, po.hardMax);
        if (po.hardMax > 1e-7) st.framesAbove1e7++;
        {   // dal hafızası: kanal başına {çapa r, son değer c}. Çapa, değerin en çok 2D gerisinde İZLER (D gerisine
            // taşınır) — ölü noktaya yaklaşırken kare kare küçülen adımlar onu sürüklemez, geldiği taraf kalır.
            double xmax = 1.0; for (double v : sys.x) xmax = std::max(xmax, std::fabs(v));
            const double D = kBranchTrailRatio * xmax, tol = kBranchMatchRatio * xmax;
            for (const auto& kv : sys.indexOf) {
                const size_t j = kv.second;
                const double v = sys.x[j], v0 = sys.x0[j];
                auto it = box->dragBranchMemory.find(kv.first);
                double r = v0;
                if (it != box->dragBranchMemory.end() && std::fabs(v0 - it->second.second) <= tol) r = it->second.first;
                if (std::fabs(v - r) > 2.0 * D) r = v - (v > r ? D : -D);
                box->dragBranchMemory[kv.first] = {r, v};
            }
        }
        if (!sys.indexOf.empty()) ConstraintSolver::commitConstraintSystem(sys);
        {   // birleşme bekçisi: kabul edilen kareyi geçmişe yaz; birleşik bağsız çift kalmadıysa açık görüntü düşer
            ShapeBox::DragChannelMap m;
            for (Shape* s : box->shapes) {
                if (!sys.subgraphSet.count(s) && s != moved) continue;
                const int nc = ConstraintSolver::channelCountFor(s);
                for (int c = 0; c < nc; ++c) m[{s, c}] = ConstraintSolver::liveChannel(s, c);
            }
            auto& hist = box->dragAcceptedHistory;
            hist.push_back(std::move(m));
            while ((int)hist.size() > kCoalesceHistory) hist.pop_front();
            if (box->dragOpenSnapshot.valid) {   // görüntünün ÇİFTİ artık birleşik değilse (ya da alt-grafta yoksa) görüntü düşer
                const auto& sn = box->dragOpenSnapshot;
                const GPt* pa = nullptr; const GPt* pb = nullptr;
                const auto pts = pointsOf(sys);
                for (const auto& g : pts) {
                    if (g.s == sn.sa && g.part == sn.pa) pa = &g;
                    if (g.s == sn.sb && g.part == sn.pb) pb = &g;
                }
                const double tolC = kCoalesceRatio * scaleOf(sys.x);
                if (!pa || !pb || std::hypot(ConstraintSolver::liveChannel(pa->s, pa->cx) - ConstraintSolver::liveChannel(pb->s, pb->cx),
                                             ConstraintSolver::liveChannel(pa->s, pa->cy) - ConstraintSolver::liveChannel(pb->s, pb->cy)) > tolC)
                    box->dragOpenSnapshot = ShapeBox::DragOpenSnapshot();
            }
        }
        if (moved) {   // sonraki karenin kare başı (bkz. ShapeBox::dragLastAccepted)
            auto& rec = box->dragLastAccepted;
            rec.shape = moved; rec.part = (int)part; rec.channels.clear();
            const int nc = ConstraintSolver::channelCountFor(moved);
            for (int c = 0; c < nc; ++c) rec.channels.push_back(ConstraintSolver::liveChannel(moved, c));
        }
        st.iters += framesIters; st.maxItersFrame = std::max(st.maxItersFrame, framesIters);
        return Result::Accepted;
    };
    // 2. fazın hedefi: canlı geometri (kare başı + parmak + ön-çözüm), ama izdüşülmüş çizgi ucunun kanalları HAM parmakta
    // (bkz. DragSolver.h, rawFinger). Yalnız Line START/END: kanal 0/2 = x, 1/3 = y.
    auto phase2Target = [&](const ConstraintSystem& sys) {
        std::vector<double> t = sys.x;
        if (rawFinger && moved && dynamic_cast<Line*>(moved) && (part == START_POINT || part == END_POINT))
            for (const auto& kv : sys.indexOf)
                if (kv.first.first == moved && ConstraintSolver::isDragChannelFixed(moved, kv.first.second, part))
                    t[kv.second] = rawFinger[kv.first.second % 2];
        return t;
    };
    auto buildSys = [&](bool phase2, ConstraintSystem& sys) {
        const bool freeSweeps = moved && moved->dragFreesArcSweeps;
        if (phase2) ConstraintSolver::buildUnknownVector(box, moved, nullptr, false, NONE, sys, freeSweeps);
        else        ConstraintSolver::buildUnknownVector(box, moved, moved, false, part, sys, freeSweeps);
        sys.dragging = true; sys.idleAnchored = true; sys.x0 = sys.x;
        if (phase2 && bodyFinger && part == BODY_LINE && dynamic_cast<Line*>(moved) && sys.subgraphSet.count(moved)) {
            sys.bodyGrabLine = moved; sys.bodyGrabAlong = box->bodyDragGrabS * box->bodyDragLen0; sys.bodyGrabH = box->bodyDragGrabH;
            sys.bodyGrabFx = bodyFinger[0]; sys.bodyGrabFy = bodyFinger[1];
        }
    };
    // Bir fazı TEK GEÇİŞTE çözer (Aşama B adım 3, 2026-11-16): (1) kare başından; (2) dokunulmayan kanallar ÇAPADAN
    // (amaç hep aynı: hedef kare başı); (3) hiçbiri oturmadıysa KIVRIMDAN KURTARMA. Döner: oturdu mu; out'a seçilen sistem.
    //   decide (yalnız 1. faz): TEKİLLİK kararı ilk çözümün ilk ayrıştırmasında verilir (onDeficiency) ve `singular`a
    //   yazılır; tekil karede bütün çözümler sabırlıdır (patient). 2. faz 1. fazın kararını kullanır.
    //   Çapadan çözüm (a) TEKİL karede ve (b) kare başından OTURMAYAN karede denenir; adaylar farklı daldaysa çapaya yakın
    //   olan seçilir (DAL HAFIZASI, bkz. DragSolver.h). (b) ölçüldü (2026-11-16, cihazdan çekilen kayıt, parmak önce
    //   50.02'de): tam kıvrımdan geri çekişte kare başından çözüm oturmuyor, çapadan oturuyor.
    // Adım 3'ten ÖNCE 1. faz iki geçişti: önce sabırsız "kare başı → çapa → kurtarma", kare tekil çıkarsa sonuç ATILIP
    // sabırlı "kare başı → çapa" (kurtarmasız) yeniden çözülüyordu. Ölçüldü: başarılı kurtarma sonucu atılıyor (yeniden
    // yüklenen makasta bir kare fazladan takılma) ve iterasyon tavanına çarpan 386 çözümün 297'si bu çift işti.
    // best: (2. faz) bütün çözümlerin gördüğü en iyi GEÇERLİ iterasyon — aynı (t, w).
    auto solveSeq = [&](bool phase2, bool& singular, bool decide, ConstraintSystem& out, PhaseOut& outPo, PhaseBest* best) {
        buildSys(phase2, out);
        std::vector<double> w; weights(out, w, phase2);
        const std::vector<double> t = phase2 ? phase2Target(out) : out.x;
        // TEKİLLİK: kare başındaki bağımlı sert satır sayısı bu sürükleme yapısının TABANINDAN (fazlalık kısıtların
        // kalıcı payı; ShapeBox::dragRankBaseline) büyükse mekanizma bir kıvrımda / ölü noktada. Bir kare YAPIŞKAN:
        // ölü noktadan AYRILAN karede parmak grip'i önceden taşıdığı için kare başı kıvrımda olmayabilir (ölçüldü:
        // makas geri toplamanın ilk karesi, bağımlı satır = taban) — oysa dal kararı tam o karede veriliyor.
        // Taban yapı ilk kez görüldüğünde kare başından öğrenilir; kare başı kıvrımdaysa aşağıdaki TABAN YOKLAMASI.
        const auto key = std::make_tuple(moved, (int)part, out.x.size(), out.indexOf.size());
        int probeDep = -1, logBase = -1, logSticky = 0, dep0 = -1;
        bool created = false;
        std::function<bool(int)> decideFn = [&](int dep) {
            dep0 = dep;
            auto b = box->dragRankBaseline.find(key);
            logBase = b == box->dragRankBaseline.end() ? -1 : b->second.first;
            logSticky = b == box->dragRankBaseline.end() ? 0 : (int)b->second.second;
            if (b == box->dragRankBaseline.end()) { b = box->dragRankBaseline.emplace(key, std::make_pair(dep, false)).first; created = true; }
            const bool atFold = dep > b->second.first;
            singular = atFold || b->second.second;
            if (dep < b->second.first) b->second.first = dep;
            b->second.second = atFold;
            SS_DS(st.depMax = std::max(st.depMax, dep); st.baselineMax = std::max(st.baselineMax, b->second.first));
            if (trace) fprintf(stderr, "  == kare %ld: bağımlı sert satır %d, taban %d, tekil %d\n", st.frames, dep, b->second.first, (int)singular);
            return singular;
        };
        outPo = runPhase(box, out, t, w, best, false, singular, decide ? &decideFn : nullptr);
        framesIters += outPo.iters;
        // TABAN YOKLAMASI (Aşama B adım 3): yapı İLK KEZ görüldü ve kare başından 1. faz OTURMADI — kare başı kıvrımda
        // olabilir. Bilinmeyenler kanal başına farklı deterministik kaydırmayla (kRankProbeRatio × ölçek) bozulup bağımlı
        // satırlar orada da sayılır (tek ayrıştırma, çözüm yok); daha azsa taban o olur ve bu kare tekil sayılır (kalan
        // çözümleri sabırlı). Ölçüldü: yeniden yüklenen tam açık makasta kare başı 5, yoklama 4 (gerçek taban) — önceden
        // taban 5 öğreniliyor, ayrılış karesinde (kare başı yine kıvrımda, 5 = 5) tekillik kaçıyordu. Neden KAPILI ve
        // denenip bırakılanlar: DragSolver.h (kRankProbeRatio).
        if (decide && created && !outPo.converged && dep0 >= 0) {
            ConstraintSystem pr; buildSys(phase2, pr);
            double xm = 1.0; for (double v : pr.x0) xm = std::max(xm, std::fabs(v));
            const double eps = kRankProbeRatio * xm;
            for (size_t j = 0; j < pr.x.size(); ++j) pr.x[j] += eps * std::sin(1.7 * (double)j + 0.6);
            probeDep = solvePhase(box, pr, t, w, nullptr, false, false, nullptr, true).startDeficiency;
            SS_DS(st.rankProbes++);
            auto b = box->dragRankBaseline.find(key);
            if (probeDep >= 0 && probeDep < b->second.first) {
                b->second.first = probeDep; b->second.second = true; singular = true;
                SS_DS(st.rankProbeLowered++);
                if (trace) fprintf(stderr, "  == kare %ld: taban yoklaması %d → tekil\n", st.frames, probeDep);
            }
        }
        FL("%s%s:r%d/%d/d%d ", phase2 ? "P2" : "P1", singular ? "S" : "", outPo.converged ? 0 : outPo.failReason, outPo.iters, outPo.startDeficiency);
        if (decide && dep0 >= 0) FL("[dep%d base%d st%d pr%d] ", dep0, logBase, logSticky, probeDep);
        (void)logBase; (void)logSticky;
        if (!singular && outPo.converged) return true;
        // ERİŞİM DIŞI KISAYOLU (Aşama B adım 2, 2026-11-16; yalnız 1. faz). Kare başından 1. faz "karşılanamaz"
        // (failReason 2) ile çıktıysa ve kare TEKİL DEĞİLSE parmak erişim dışındadır: çapadan çözüm ve kıvrımdan kurtarma
        // denenmez, doğrudan 2. faza geçilir. Ölçüldü (paket, 4122 kare): bu durumdaki 611 karede çapadan çözüm 488 / 488
        // karşılanamaz, kurtarma 543 denemenin 1'inde oturdu; 2. fazın sonucu 610 karenin hepsinde grip'i parmaktan
        // ≥ 0.02 uzakta bıraktı (gerçekten erişim dışı). Oturan TEK kare: yeniden yüklenen tam açık makasta ölü noktadan
        // AYRILIŞ karesi — "karşılanamaz" orada yanlış (kıvrımda doğrusallaştırma dejenere). Adım 2'de bu yüzden "dal
        // hafızası bilgisizse kurtarmayı koru" istisnası vardı; adım 3'te taban yoklaması o kareyi tekil saydığı için
        // KALDIRILDI (ölçüldü: kurtarma denemesi 432 → 165, başarı 7 → 7, basılı değerler aynı, takılı kare 0).
        if (!phase2 && !singular && !outPo.converged && outPo.failReason == 2) { SS_DS(st.p1OutOfReachSkips++); FL("SKIP "); return false; }
        ConstraintSystem alt; buildSys(phase2, alt);
        const auto anchors = anchorsOf(alt);
        // Çapalar kare başıyla BİREBİR aynıysa çapadan çözüm kare başından çözümün tıpkısıdır (deterministik): atlanır.
        bool anchorMoves = false;
        for (const auto& e : anchors) if (alt.x[e.first] != e.second) { anchorMoves = true; break; }
        if (anchorMoves) {
            for (const auto& e : anchors) alt.x[e.first] = e.second;
            const PhaseOut altPo = runPhase(box, alt, t, w, best, false, singular);
            framesIters += altPo.iters;
            SS_DS(if (singular) rec.anchorSingular = true; else rec.anchorUnconverged = true);
            if (singular) st.singularFrames++;
            // İkisi de oturduysa ancak FARKLI DALDAYSALAR (fark > kBranchDistinctRatio × ölçek) çapaya yakın olan
            // seçilir; aynı çözümün tolerans içindeki iki noktasıysa kare başından çözülen kalır (ölçüldü: ret
            // testinde 8.9e-4 farkla çapaya yakın — yani GECİKEN — nokta seçiliyordu).
            bool distinct = !outPo.converged;
            if (!distinct) {
                double xmax = 1.0, dm = 0; for (double v : alt.x0) xmax = std::max(xmax, std::fabs(v));
                for (size_t q = 0; q < alt.x.size(); ++q) dm = std::max(dm, std::fabs(alt.x[q] - out.x[q]));
                distinct = dm > kBranchDistinctRatio * xmax;
            }
            const bool pick = altPo.converged && distinct && (!outPo.converged || anchorDist(alt, anchors) < anchorDist(out, anchors));
            if (trace) fprintf(stderr, "  == faz %d: kare başından %s, çapadan %s → %s\n", phase2 ? 2 : 1,
                               outPo.converged ? "oturdu" : "oturmadı", altPo.converged ? "oturdu" : "oturmadı", pick ? "çapadan" : "kare başından");
            FL("a:r%d/%d%s ", altPo.converged ? 0 : altPo.failReason, altPo.iters, pick ? "*" : "");
            if (pick) { out = std::move(alt); outPo = altPo; }
        }
        if (outPo.converged) return true;
        {   // KIVRIMDAN KURTARMA: dokunulmayan kanallar kanal başına FARKLI (deterministik) küçük kaydırmayla.
            // Hafıza boşken (yeni yüklenen çizim) ve çapa da kıvrımdayken tek çıkış. Ölçüldü (2026-11-16, makas tam
            // açık kaydedilip yeniden yüklendi, platform y 9.4e-9): kare başından ve çapadan çözüm 50 kare oturmadı,
            // ayak 3.3 birim geride takılı kaldı. Hepsine AYNI +ε mekanizmayı yalnız rijit öteliyor, kıvrımı
            // kırmıyordu. Dal bu kaydırmanın yönüne bağlıdır (hafıza yokken başka bilgi yok). Adım 3'ten beri TEKİL
            // karede de denenir (önceden tekil karede atlanıyordu; ilk geçişte oturmuş kurtarma sonucu atılıyordu).
            ConstraintSystem kick; buildSys(phase2, kick);
            double xmax = 1.0; for (double v : kick.x0) xmax = std::max(xmax, std::fabs(v));
            const double eps = kBranchTrailRatio * xmax;
            int n = 0;
            for (const auto& kv : kick.indexOf) if (!own.count(kv.first.first)) {
                kick.x[kv.second] += eps * std::sin(1.7 * (double)kv.second + 0.6); ++n;
            }
            if (n == 0) return false;
            const PhaseOut kickPo = runPhase(box, kick, t, w, best, false, singular);
            SS_DS(rec.kick = true; if (kickPo.converged) rec.kickOk = true);
            framesIters += kickPo.iters;
            st.foldKicks++;
            if (trace) fprintf(stderr, "  == faz %d: kıvrımdan kurtarma %s\n", phase2 ? 2 : 1, kickPo.converged ? "oturdu" : "oturmadı");
            FL("k:r%d/%d ", kickPo.converged ? 0 : kickPo.failReason, kickPo.iters);
            if (kickPo.converged) { out = std::move(kick); outPo = kickPo; st.foldKickRescues++; }
        }
        return outPo.converged;
    };

    // Bekçinin kendisi: kabul edilecek `cand` (aynı fazın düzeninde) birleşik bağsız çift içeriyorsa ve o çiftin bu
    // sürüklemede ayrık olduğu bir kabul edilmiş kare biliniyorsa (açık görüntü — birleşme anında geçmişten dondurulur),
    // aynı faz dokunulmayan kanallar açık görüntüden başlatılarak bir kez daha çözülür (grip / sürüklenen şekil bugünkü
    // kuralla: 1. fazda parmakta donuk, 2. fazda parmak hedefi). Alınırsa cand / candPo değişir, true döner.
    auto coalesceGuard = [&](bool phase2, ConstraintSystem& cand, PhaseOut& candPo) -> bool {
        const auto pts = pointsOf(cand);
        const double sc = scaleOf(cand.x), tolC = kCoalesceRatio * sc, tolO = kCoalesceOpenRatio * sc;
        auto& snap = box->dragOpenSnapshot;
        int pi = -1, pj = -1;
        std::vector<double> px(pts.size()), py(pts.size());
        for (size_t i = 0; i < pts.size(); ++i) {
            px[i] = ConstraintSolver::readChannel(pts[i].s, pts[i].cx, cand, cand.x); py[i] = ConstraintSolver::readChannel(pts[i].s, pts[i].cy, cand, cand.x);
        }
        const std::vector<std::pair<int, int>> coal = nearPairs(pts, px, py, tolC);
        for (const auto& pr : coal) {
            const GPt& a = pts[pr.first]; const GPt& b = pts[pr.second];
            if (snap.valid && a.s == snap.sa && a.part == snap.pa && b.s == snap.sb && b.part == snap.pb) { pi = pr.first; pj = pr.second; }
        }
        if (coal.empty()) return false;
        if (pi < 0) {   // birleşme anı: çiftin en son ayrık olduğu kabul edilmiş kareyi geçmişten dondur
            const auto& hist = box->dragAcceptedHistory;
            for (const auto& pr : coal) {
                const GPt& a = pts[pr.first]; const GPt& b = pts[pr.second];
                for (auto h = hist.rbegin(); h != hist.rend(); ++h) {
                    double ax, ay, bx, by;
                    if (!readMap(*h, a.s, a.cx, ax) || !readMap(*h, a.s, a.cy, ay) || !readMap(*h, b.s, b.cx, bx) || !readMap(*h, b.s, b.cy, by)) break;
                    if (std::hypot(ax - bx, ay - by) > tolO) {
                        snap.valid = true; snap.sa = a.s; snap.pa = a.part; snap.sb = b.s; snap.pb = b.part; snap.ch = *h;
                        pi = pr.first; pj = pr.second; break;
                    }
                }
                if (pi >= 0) break;
            }
            if (pi < 0) return false;
        }
        SS_DS(st.coalesceTries++);
        ConstraintSystem base; buildSys(phase2, base);
        std::vector<double> w; weights(base, w, phase2);
        const std::vector<double> t0 = phase2 ? phase2Target(base) : base.x;
        if (base.x.size() != cand.x.size()) return false;
        // Sürüklenen şeklin dışındaki kanallar hem BAŞLANGIÇ hem "yerinde kal" HEDEFİ olarak açık görüntüden: hedef katlı
        // kare başında kalırsa kWIdle terimi A ile B'yi aynı noktaya çeker ve açık başlangıçtan da katlı çözüme dönülür
        // (ölçüldü: dönüşün her karesinde açık görüntüden çözüm oturdu ama |AB| ~1e-14). Sürüklenen grip'e ÇAKIŞIK şekiller
        // de dahil (öbür uçları katlı noktada kalırsa — Peaucellier'de BQ / QA'nın B / A uçları — çakışıklık satırları
        // çözümü yine katlıya çeker; ölçüldü); yalnız sürüklenen şeklin kendisi bugünkü kuralla (grip parmakta / hedefte).
        // SINIR (ölçüldü): kıvrımın ÇOK yakınında (Δα ~ 7e-4°, açık çözüm |AB| = 0.33) açık görüntüden çözüm yine katlıya
        // düşüyor. Denenip bırakılanlar: başlangıcı katlı adaydan görüntüye doğru λ = 0.1 / 0.01 itmek (katlıya düştü);
        // birleşen çiftin kanallarına görüntüdeki yerlerine güçlü çekiş (ağırlık 1e-1 … 1e3; 40 iterasyonda oturmadı).
        // Böyle bir karede sonuç değişmez; parmak sonraki karede kıvrımdan uzaklaşırsa bekçi yeniden dener.
        {
            ConstraintSystem cz = base;
            std::vector<double> t = t0;
            for (const auto& kv : cz.indexOf) {
                if (kv.first.first == moved) continue;
                double v; if (!readMap(snap.ch, kv.first.first, kv.first.second, v)) continue;
                cz.x[kv.second] = v; t[kv.second] = v;
            }
            PhaseOut zp = runPhase(box, cz, t, w, nullptr, false, /*patient=*/true);
            framesIters += zp.iters;
            double dz = distSys(cz, pts[pi], pts[pj]);
            int itPolish = -1;
            if (phase2 && zp.converged && dz > tolO) {
                // CİLA (2. faz): yukarıdaki çözümde "yerinde kal" hedefi açık görüntü — görüntü birkaç kare eskiyse kWIdle
                // terimi mekanizmayı oraya geri çekip grip'i parmağın ~kWIdle/kWFinger × uzaklık gerisinde bırakıyor
                // (ölçüldü, emülatör: parmak terimi katlıda 8.5e-10, açıkta 6.4e-6 → bekçi reddetti). Açık çözümden, hedef =
                // kendisi, bir kez daha çözülür — normal karenin kuralı; açık dalda kalır, parmağı katlı aday kadar izler.
                for (const auto& kv : cz.indexOf) if (kv.first.first != moved) t[kv.second] = cz.x[kv.second];
                const PhaseOut zp2 = runPhase(box, cz, t, w, nullptr, false, /*patient=*/true);
                framesIters += zp2.iters; itPolish = zp2.iters;
                zp = zp2; dz = distSys(cz, pts[pi], pts[pj]);
            }
            bool good = zp.converged && dz > tolO;
            double fo0 = 0, fo1 = 0;
            if (good && phase2) {   // yalnız parmak terimi (kWFinger kanalları + yumuşak satırlar), bkz. kCoalesceFingerTolRatio
                auto fingerObj = [&](const ConstraintSystem& sy) {
                    std::vector<double> F; std::vector<char> soft; std::vector<std::vector<Shape*>> deps;
                    ConstraintSolver::evalResiduals(box, sy, sy.x, F, &deps, &soft);
                    double o = 0;
                    for (size_t j = 0; j < sy.x.size() && j < w.size(); ++j) if (w[j] == kWFinger) o += 0.5 * w[j] * (sy.x[j] - t0[j]) * (sy.x[j] - t0[j]);
                    for (size_t i = 0; i < F.size() && i < soft.size(); ++i) if (soft[i]) o += 0.5 * F[i] * F[i];
                    return o;
                };
                fo0 = fingerObj(cand); fo1 = fingerObj(cz);
                const double slack = kCoalesceFingerTolRatio * sc;
                good = fo1 <= fo0 * (1.0 + kObjNoWorseRatio) + 0.5 * kWFinger * slack * slack;
            }
            FL("cz:r%d/%d+%d%s(d%.1e f%.1e>%.1e) ", zp.converged ? 0 : zp.failReason, zp.iters, itPolish, good ? "*" : "", dz, fo0, fo1);
            if (trace) fprintf(stderr, "  == birleşme bekçisi (faz %d): %s, |çift| %.3e, parmak terimi %.3e → %.3e\n", phase2 ? 2 : 1,
                               good ? "açık çözüm alındı" : "alınmadı", dz, fo0, fo1);
            if (!good) return false;
            SS_DS(st.coalesceRescues++);
            cand = std::move(cz); candPo = zp;
            return true;
        }
    };

    bool singular = false;
    if (trace) fprintf(stderr, "  == kare %ld faz 1\n", st.frames);
    {   // 1. faz: grip parmakta donuk; tekillik kararı burada (solveSeq, decide)
        ConstraintSystem sys; PhaseOut po;
        const bool ok = solveSeq(false, singular, true, sys, po, nullptr);
        SS_DS(if (singular) st.singularFramesAll++);
        FL("sing%d ", (int)singular);
        if (ok) { SS_DS(st.phase1Ok++); coalesceGuard(false, sys, po); FL("=OK1"); return accept(sys, po); }
    }
    {   // 2. faz: grip serbest, parmak yumuşak hedef (canlı geometri hâlâ kare başı + parmak)
        st.phase2++;
        if (trace) fprintf(stderr, "  == faz 2\n");
        ConstraintSystem sys; PhaseOut po; PhaseBest best;
        const bool ok = solveSeq(true, singular, false, sys, po, &best);
        // KARE BAŞI — GEÇERLİ BAŞLANGIÇ (Aşama B, 2026-11-16). 2. fazda grip serbest, parmak yalnız yumuşak hedef;
        // dolayısıyla kare başı durumu (önceki kabul edilmiş kare) sert kısıtları sağlıyorsa HER ZAMAN geçerli bir
        // sonuçtur ("yerinde kal"). Yukarıdaki çözümler parmaktaki (geçersiz) noktadan başlıyor: parmak erişim
        // dışındayken (makas tam açıklığın ötesi, kam stroğun dışı, imkânsız yukarı çekiş) ölü noktanın ötesindeki
        // geçersiz bir durağan noktada (sert artık 0.03–3.6, ilerleme yok) ya da kabul/ret salınımıyla iterasyon
        // tavanında kalıyor, kare REDDEDİLİP "çelişiyor" uyarısı veriliyordu (ölçüldü: paket 16 ret, 13 uyarı; eski
        // yol 0 / 0). Sözleşme (KULLANICI, 2026-11-14): karşılanamayan kare şekli parmağa EN YAKIN GEÇERLİ konuma
        // oturtur; uyarı yalnız sert kısıtlar gerçekten sağlanamıyorsa.
        // Sıra: (1) yukarıdaki çözüm oturduysa ve amacı kare başınınkinden kötü değilse kabul (önceki davranış);
        // (2) değilse aynı amaçla KARE BAŞINDAN çözülür; oturursa kabul; (3) oturmazsa bütün çözümlerin gördüğü en
        // iyi GEÇERLİ iterasyon (kare başı geçerliyse en kötü ihtimalle kendisi) kabul; (4) hiçbiri yoksa —
        // kare başı bile sert kısıtları sağlamıyor — gerçek çelişki.
        std::vector<double> t, w, xs;
        ConstraintSystem fs; buildSys(true, fs);
        weights(fs, w, true);
        t = phase2Target(fs);
        // Kare başı vektörü: sürüklenen şekil son kabul edilen kareden (ShapeBox::dragLastAccepted), geri kalanı
        // anlık görüntüden (collectSubgraph sırası, liveChannel kanalları; parmak / ön-çözüm yamalarından önce).
        // Kayıt ancak araya başka işlem girmemişse geçerli: sürüklenen şeklin grip DIŞI kanalları kayıtla, öteki
        // şekillerin kanalları dal hafızasının son değeriyle eşleşmeli. Değilse kare başı bilinmiyor sayılır.
        bool haveStart = (frameSub && frameSnap && moved && box->dragLastAccepted.shape == moved &&
                          box->dragLastAccepted.part == (int)part &&
                          (int)box->dragLastAccepted.channels.size() == ConstraintSolver::channelCountFor(moved));
        if (haveStart) {
            std::map<Shape*, size_t> off; size_t k = 0;
            for (Shape* s : *frameSub) { off[s] = k; k += (size_t)ConstraintSolver::channelCountFor(s); }
            if (k != frameSnap->size()) haveStart = false;
            double xm = 1.0; for (double v : *frameSnap) xm = std::max(xm, std::fabs(v));
            const double tol = kBranchMatchRatio * xm;
            const auto& recCh = box->dragLastAccepted.channels;
            xs = fs.x;
            for (const auto& kv : fs.indexOf) {
                if (!haveStart) break;
                Shape* s = kv.first.first; const int c = kv.first.second;
                if (s == moved) {
                    const double live = ConstraintSolver::liveChannel(moved, c);
                    if (!ConstraintSolver::isDragChannelFixed(moved, c, part) && std::fabs(live - recCh[c]) > tol) { haveStart = false; break; }
                    xs[kv.second] = recCh[c];
                    continue;
                }
                auto it = off.find(s);
                if (it == off.end() || c >= ConstraintSolver::channelCountFor(s)) { haveStart = false; break; }
                const double v = (*frameSnap)[it->second + (size_t)c];
                auto m = box->dragBranchMemory.find(kv.first);
                if (m == box->dragBranchMemory.end() || std::fabs(v - m->second.second) > tol) { haveStart = false; break; }
                xs[kv.second] = v;
            }
            if (trace && !haveStart) fprintf(stderr, "  == faz 2: kare başı kaydı geçersiz\n");
        }
        const double objStart = haveStart ? objectiveAt(box, fs, xs, t, w) : 0.0;
        // DURAĞAN TEPEDEN KURTARMA (2026-11-17, 52. teknik resim): 2. faz kare başında HİÇ KIPIRDAMADAN oturduysa kare başı
        // amacın durağan noktası olabilir — tam ölü noktada (makaralı kamın üst noktası, θ = 90°) itici y'sinin kola göre
        // türevi 0, Gauss-Newton aşağı inen yönü görmüyor; parmak strok içinde olduğu halde itici 28'de takılı kalıyordu
        // (ölçüldü: 60 kare, her biri 1. fazda "erişim dışı" kısayolu, 2. faz kare başında OK2). 1. fazın kıvrımdan
        // kurtarması yalnız OTURMAYAN çözümde çalışıyor. Burada dokunulmayan kanallar aynı deterministik kaydırmayla
        // (kBranchTrailRatio) bir kez daha çözülür; amaç belirgin azalırsa (kObjTolRatio) o sonuç alınır. Erişim
        // dışındaki gerçek durakta (parmak strokun ötesinde) kaydırılmış çözüm aynı noktaya döner, sonuç değişmez.
        if (ok && haveStart) {
            double xm = 1.0, dm = 0; for (double v : xs) xm = std::max(xm, std::fabs(v));
            for (size_t q = 0; q < xs.size() && q < sys.x.size(); ++q) dm = std::max(dm, std::fabs(sys.x[q] - xs[q]));
            if (dm <= kBranchDistinctRatio * xm) {
                ConstraintSystem kick; buildSys(true, kick); kick.x = xs;
                const double eps = kBranchTrailRatio * xm; int n = 0;
                for (const auto& kv : kick.indexOf) if (!own.count(kv.first.first)) { kick.x[kv.second] += eps * std::sin(1.7 * (double)kv.second + 0.6); ++n; }
                if (n > 0) {
                    const PhaseOut kp = runPhase(box, kick, t, w, &best, /*feasPath=*/false, /*patient=*/true);
                    framesIters += kp.iters;
                    const double objOk0 = objectiveAt(box, sys, sys.x, t, w);
                    const bool better = kp.converged && objectiveAt(box, kick, kick.x, t, w) < objOk0 * (1.0 - kObjTolRatio);
                    FL("tk:r%d/%d%s ", kp.converged ? 0 : kp.failReason, kp.iters, better ? "*" : "");
                    if (trace) fprintf(stderr, "  == faz 2: durağan kare başından kurtarma %s\n", better ? "alındı" : "alınmadı");
                    if (better) { sys = std::move(kick); po = kp; }
                }
            }
        }
        // SÜREKLİLİK BEKÇİSİ (2026-11-23, bkz. DragSolver.h continuityGuard). Kare başından çok uzak (parmağın bu karedeki adımının
        // kJumpRatio katından fazla) ama amacı kötüleşmeyen aday ÖBÜR DALA atlamadır (78: makara bir karede 24 birim). Aday yerine kare
        // başından çözülen (süreklilikle erişilen) çözüm denenir; oturur ve amacı kare başından kötü değilse o alınır. Aday kabul
        // yollarının İKİSİNDE de (oturan çözüm ve "en iyi geçerli iterasyon") çağrılır: ilki oturmayınca ikincisine düşülür ve
        // orada da atlama olur (cihazda ölçüldü: aynı jestin 4 koşusunun 3'ü).
        auto continuityHold = [&](const ConstraintSystem& cand, Result& res) -> bool {
            if (!continuityGuard || !haveStart) return false;
            double xm = 1.0, dm = 0, step = 1e300; for (double v : xs) xm = std::max(xm, std::fabs(v));
            for (size_t q = 0; q < xs.size() && q < cand.x.size(); ++q) dm = std::max(dm, std::fabs(cand.x[q] - xs[q]));
            {   // parmağın BU karedeki hareketi: önceki karenin hedefine göre (hedef - kare başı farkı biriken gecikmeyi de içerir)
                std::vector<std::pair<int, double>> cur;
                for (const auto& kv : fs.indexOf) if (kv.first.first == moved && kv.second < (int)w.size() && w[kv.second] == kWFinger) cur.emplace_back(kv.first.second, t[kv.second]);
                std::sort(cur.begin(), cur.end());
                std::vector<double> now; for (const auto& c : cur) now.push_back(c.second);
                if (!now.empty() && now.size() == box->dragPrevFinger.size()) { step = 0; for (size_t q = 0; q < now.size(); ++q) step = std::max(step, std::fabs(now[q] - box->dragPrevFinger[q])); }
                box->dragPrevFinger = now;
            }
            if (!(dm > kJumpMinRatio * xm && dm > kJumpRatio * std::max(step, 1e-6 * xm))) return false;
            ConstraintSystem hold; buildSys(true, hold); hold.x = xs;
            const PhaseOut hp = runPhase(box, hold, t, w, &best, true);
            framesIters += hp.iters;
            bool okHold = hp.converged && objectiveAt(box, hold, hold.x, t, w) <= objStart * (1.0 + kObjNoWorseRatio) + 1e-300;
            // Kare başı çözümü yerel minimum mu? Dokunulmayan kanallar küçük deterministik kaydırmayla bir kez daha çözülür; amaç belirgin
            // azalırsa kare başı bir DURAĞAN NOKTA (ölü noktadan çıkış: semer) — sıçrama meşrudur, bekçi karışmaz. Aynı noktaya dönerse
            // (uç noktada kalma) sıçrama yalnız dal değiştirmektir.
            bool escapes = false;
            // Kare başından çözümün kendisi ilerliyorsa (amaç belirgin düşüyor) süreklilikle iyileşme zaten var: kaçış sorusu anlamsız, hold alınır.
            const bool holdProgressed = okHold && objectiveAt(box, hold, hold.x, t, w) < objStart * (1.0 - kObjTolRatio);
            if (okHold && !holdProgressed) {
                ConstraintSystem kick; buildSys(true, kick); kick.x = hold.x;
                const double eps = kBranchTrailRatio * xm; int nk = 0;
                for (const auto& kv : kick.indexOf) if (!own.count(kv.first.first)) { kick.x[kv.second] += eps * std::sin(1.7 * (double)kv.second + 0.6); ++nk; }
                if (nk > 0) {
                    const PhaseOut kp = runPhase(box, kick, t, w, nullptr, /*feasPath=*/false, /*patient=*/true);
                    framesIters += kp.iters;
                    escapes = kp.converged && objectiveAt(box, kick, kick.x, t, w) < objectiveAt(box, hold, hold.x, t, w) * (1.0 - kObjTolRatio);
                }
            }
            // Aday parmağa ULAŞIYORSA (49: ölü noktadan geri dönüş) sıçrama yine meşrudur; ulaşamıyorsa (78: iki dalda da erişim dışı) yalnız dal değiştirir.
            double farGap = 0; for (size_t q = 0; q < cand.x.size() && q < w.size() && q < t.size(); ++q) if (w[q] == kWFinger) farGap = std::max(farGap, std::fabs(cand.x[q] - t[q]));
            const bool reaches = farGap <= kReachRatio * xm;
            if (trace) fprintf(stderr, "  == faz 2: süreklilik bekçisi: sıçrama %.3e, parmak adımı %.3e, ulaşıyor %d, kaçış %d → %s\n", dm, step, (int)reaches, (int)escapes, (okHold && !escapes && !reaches) ? "kare başından çözüm alındı" : "alınmadı");
            FL("cg:%d ", (okHold && !escapes && !reaches) ? 1 : 0);
            if (!okHold || escapes || reaches) return false;
            PhaseOut spo = hp; coalesceGuard(true, hold, spo); FL("=HOLD");
            res = accept(hold, spo);
            return true;
        };
        if (ok) {
            { Result hr; if (continuityHold(sys, hr)) return hr; }
            const double objOk = objectiveAt(box, sys, sys.x, t, w);
            // Tolerans kObjNoWorseRatio (1e-9, bkz. DragSolver.h). Ölçüldü: erişim sınırında oturmuş mekanizmada parmaktan
            // çözülen sonuç çoğunlukla kare başıyla aynı noktada (amaç 7 haneye kadar eşit) — 1e-12 o kareleri gereksiz
            // yere kare başından yeniden çözdürüyordu (imkânsız çekişte 60 karenin 49'u); 1e-6 ise kamda itici tabanını
            // 1.5e-6 geri çeken sonucu kabul ediyordu.
            if (!haveStart || objOk <= objStart * (1.0 + kObjNoWorseRatio) + 1e-300) { SS_DS(st.phase2Ok++);
#ifdef SS_DRAGSTATS
                double gf = 0; for (size_t j = 0; j < w.size(); ++j) if (w[j] == kWFinger) gf = std::max(gf, std::fabs(sys.x[j] - t[j]));
                FL("gf%.3e ", gf);
#endif
                coalesceGuard(true, sys, po); FL("=OK2"); return accept(sys, po); }
            SS_DS(st.phase2WorseThanStart++); FL("worse ");
            if (trace) fprintf(stderr, "  == faz 2: oturdu ama amaç %.12e > kare başı %.12e\n", objOk, objStart);
        }
        if (haveStart) {
            fs.x = xs;
            const PhaseOut sp = runPhase(box, fs, t, w, &best, true);
            framesIters += sp.iters;
            FL("f:r%d/%d ", sp.converged ? 0 : sp.failReason, sp.iters);
            if (trace) fprintf(stderr, "  == faz 2: kare başından %s (sert %.3e)\n", sp.converged ? "oturdu" : "oturmadı", sp.hardMax);
            if (sp.converged && objectiveAt(box, fs, fs.x, t, w) <= objStart * (1.0 + kObjNoWorseRatio) + 1e-300) {
                SS_DS(st.phase2StartOk++); PhaseOut spo = sp; coalesceGuard(true, fs, spo); FL("=STARTOK"); return accept(fs, spo);
            }
        }
        if (best.have) {   // oturmayan çözümlerin en iyi geçerli iterasyonu (kare başı da aday)
            ConstraintSystem bs; buildSys(true, bs);
            bs.x = best.x;
            PhaseOut bp; bp.converged = true; bp.hardMax = best.hardMax;
            if (trace) fprintf(stderr, "  == faz 2: en iyi geçerli iterasyon (amaç %.6e, kare başı %.6e, sert %.3e)\n",
                               best.obj, objStart, best.hardMax);
            SS_DS(st.phase2BestFeasible++; if (haveStart && best.x == xs) st.phase2StayAtStart++);
            { Result hr; if (continuityHold(bs, hr)) return hr; }
            coalesceGuard(true, bs, bp); FL("=BEST");
            return accept(bs, bp);
        }
        SS_DS(st.phase2Fail++); FL("=FAIL");
        st.iters += framesIters; st.maxItersFrame = std::max(st.maxItersFrame, framesIters);
        if (trace) fprintf(stderr, "  == SONUÇ: %s\n", haveStart ? "çelişki (kare başı bile geçersiz)" : "ret (kare başı bilinmiyor)");
        if (haveStart) { st.conflicts++; return Result::Conflict; }
        st.rejected++;
        return Result::Rejected;
    }
}
