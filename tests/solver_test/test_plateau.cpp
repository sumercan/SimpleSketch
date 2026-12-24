// test_plateau.cpp — PLATO AYRIŞTIRMASI (2026-11-27, iş 4: fuzz tohum 4 adım 35, Yarıçap 5.25 → 6.99, artık ~4e-5).
//
// Soru: kısıt ekleme / ölçü değişikliği sonrası tutarlılık sınırının ALTINDA kalan bir artık (plato) GERÇEK bir çelişki mi
// (fazlalık kısıtlar birbirine küçük bir farkla uymuyor) yoksa çözücü TAKILMASI mı (yerel minimum / yakınsama)?
// Üç bağımsız ölçüm:
//   (1) DOĞRUSAL CEBİR: platoda J (sonlu fark, yalnız sert satırlar), rank, |r|, |Jᵀr| ve r'nin J'nin değer uzayına
//       izdüşümü. Jᵀr ≈ 0 ve r ≠ 0 → durağan nokta; r'nin değer uzayı DIŞINDAKİ payı (sol sıfır uzayı) fazlalık satırların
//       değerleri arasındaki ÇELİŞKİDİR (doğrusal mertebede hiçbir hareket gideremez).
//   (2) YOL: aynı değişiklik 200 küçük adımla (sürekli dal) yapılınca artık nereye iner.
//   (3) YENİDEN BAŞLATMA: plato çözümü rastgele sarsılıp (1e-3 … 1) yeniden çözülür; aynı topolojide 0'a inen var mı.
// Kullanım: SS_PLATEAU_SCENE=<adım öncesi sahne JSON> SS_PLATEAU_TAP="x y" SS_PLATEAU_FACTOR=k ./test_solver --only test_plateau_analysis
// Sahne: SS_FUZZ_ONLY=4 SS_FUZZ_DUMP_AT=35 SS_FUZZ_DUMP_FILE=<yol> ./test_solver --only test_fuzz_ui_0
#include "ui_session.h"
#include <fstream>
#include <sstream>
#include <random>

namespace {

double hardNorm(const std::vector<double>& F, const std::vector<char>& soft, int* worstRow = nullptr) {
    double w = 0; int wr = -1;
    for (size_t i = 0; i < F.size(); ++i) if (!soft[i] && std::fabs(F[i]) > w) { w = std::fabs(F[i]); wr = (int)i; }
    if (worstRow) *worstRow = wr;
    return w;
}

// Yoğun Gauss eliminasyonu (kısmi pivotlu) ile rank — satır sayısı ~100, yeterli.
int rankOf(std::vector<std::vector<double>> A, double tol) {
    const size_t m = A.size(), n = m ? A[0].size() : 0;
    int rank = 0;
    std::vector<bool> used(m, false);
    for (size_t c = 0; c < n; ++c) {
        int piv = -1; double best = tol;
        for (size_t r = 0; r < m; ++r) if (!used[r] && std::fabs(A[r][c]) > best) { best = std::fabs(A[r][c]); piv = (int)r; }
        if (piv < 0) continue;
        used[piv] = true; ++rank;
        for (size_t r = 0; r < m; ++r) if (r != (size_t)piv) {
            const double f = A[r][c] / A[piv][c];
            if (f != 0) for (size_t k = c; k < n; ++k) A[r][k] -= f * A[piv][k];
        }
    }
    return rank;
}

struct Linear { int m = 0, n = 0, rank = 0; double r = 0, jtr = 0, outOfRange = 0, afterStep = -1, afterTwo = -1; int worstRow = -1; };

// Platodaki doğrusal analiz: alt-graf (anchor'dan) bilinmeyenleri, sert satırlar, sonlu fark J.
Linear analyse(ShapeBox& box, Shape* anchor) {
    Linear L;
    ConstraintSystem sys;
    ConstraintSolver::buildUnknownVector(&box, anchor, nullptr, false, NONE, sys);
    std::vector<double> F0; std::vector<char> soft;
    ConstraintSolver::evalResiduals(&box, sys, sys.x, F0, nullptr, &soft);
    std::vector<int> rows;
    for (size_t i = 0; i < F0.size(); ++i) if (!soft[i]) rows.push_back((int)i);
    L.m = (int)rows.size(); L.n = (int)sys.x.size();
    L.r = hardNorm(F0, soft, &L.worstRow);
    std::vector<std::vector<double>> J(L.m, std::vector<double>(L.n, 0.0));
    for (int j = 0; j < L.n; ++j) {
        const double h = 1e-7 * std::max(1.0, std::fabs(sys.x[j]));
        std::vector<double> xp = sys.x, xm = sys.x; xp[j] += h; xm[j] -= h;
        std::vector<double> Fp, Fm;
        ConstraintSolver::evalResiduals(&box, sys, xp, Fp);
        ConstraintSolver::evalResiduals(&box, sys, xm, Fm);
        for (int i = 0; i < L.m; ++i) J[i][j] = (Fp[rows[i]] - Fm[rows[i]]) / (2 * h);
    }
    L.rank = rankOf(J, 1e-7);
    // Jᵀr ve r'nin değer uzayına izdüşümü: en küçük kareler δ = argmin |J δ + r| (normal denklem + küçük Tikhonov)
    std::vector<double> r(L.m); for (int i = 0; i < L.m; ++i) r[i] = F0[rows[i]];
    std::vector<double> g(L.n, 0.0);
    for (int j = 0; j < L.n; ++j) for (int i = 0; i < L.m; ++i) g[j] += J[i][j] * r[i];
    double gmax = 0; for (double v : g) gmax = std::max(gmax, std::fabs(v));
    L.jtr = gmax;
    std::vector<std::vector<double>> A(L.n, std::vector<double>(L.n, 0.0));
    for (int a = 0; a < L.n; ++a) for (int b = 0; b < L.n; ++b) { double s = 0; for (int i = 0; i < L.m; ++i) s += J[i][a] * J[i][b]; A[a][b] = s; }
    for (int a = 0; a < L.n; ++a) A[a][a] += 1e-12 * std::max(1.0, A[a][a]);
    std::vector<double> rhs(L.n); for (int a = 0; a < L.n; ++a) rhs[a] = -g[a];
    std::vector<double> d;
    if (ConstraintSolver::solveLinearSystemN(A, rhs, d)) {
        double w = 0;
        for (int i = 0; i < L.m; ++i) { double s = r[i]; for (int j = 0; j < L.n; ++j) s += J[i][j] * d[j]; w = std::max(w, std::fabs(s)); }
        L.outOfRange = w;   // doğrusal mertebede GİDERİLEMEYEN artık
        // Bu Gauss–Newton adımını GERÇEKTEN uygula: doğrusal olmayan artık nereye iner? (+ ikinci adım)
        std::vector<double> x1 = sys.x; for (int j = 0; j < L.n; ++j) x1[j] += d[j];
        std::vector<double> F1; ConstraintSolver::evalResiduals(&box, sys, x1, F1);
        L.afterStep = hardNorm(F1, soft);
        // ikinci adım (aynı J ile — basitleştirilmiş Newton)
        std::vector<double> r1(L.m); for (int i = 0; i < L.m; ++i) r1[i] = F1[rows[i]];
        std::vector<double> g1(L.n, 0.0), rhs1(L.n), d1;
        for (int j = 0; j < L.n; ++j) for (int i = 0; i < L.m; ++i) g1[j] += J[i][j] * r1[i];
        for (int a = 0; a < L.n; ++a) rhs1[a] = -g1[a];
        if (ConstraintSolver::solveLinearSystemN(A, rhs1, d1)) {
            std::vector<double> x2 = x1; for (int j = 0; j < L.n; ++j) x2[j] += d1[j];
            std::vector<double> F2; ConstraintSolver::evalResiduals(&box, sys, x2, F2);
            L.afterTwo = hardNorm(F2, soft);
        }
    } else L.outOfRange = -1;
    return L;
}

} // namespace

static void test_plateau_analysis() {
    printf("test_plateau_analysis\n");
    const char* scene = getenv("SS_PLATEAU_SCENE");
    const char* tap = getenv("SS_PLATEAU_TAP");
    const char* fac = getenv("SS_PLATEAU_FACTOR");
    if (!scene || !tap || !fac) { printf("  atlandı (SS_PLATEAU_SCENE / SS_PLATEAU_TAP / SS_PLATEAU_FACTOR)\n"); return; }
    std::ifstream in(scene); std::stringstream buf; buf << in.rdbuf();
    const std::string json = buf.str();
    double tx, ty; { std::istringstream t(tap); t >> tx >> ty; }
    const double k = atof(fac);

    // ── Adımı arayüzle uygula (fuzz ile aynı: mode 13 dokun, varsayılan × k) ──
    ShapeBox box; box.load(json, false);
    UiSession s(box, false);
    s.u.r.onSceneReplaced();
    const double res0 = s.worstResidual();
    s.setMode(RADIUS); s.tap(tx, ty);
    if (!s.dialogOpen()) { check(false, "Plato: yarıçap diyaloğu açılmadı"); return; }
    const double r0 = s.dialogDefault(), target = r0 * k;
    s.answer(target); fuzzCloseDialogs(s);
    Shape* circ = nullptr;
    for (auto& g : box.geometricConstraints) if (g.type == GC_RADIUS && std::fabs(g.value - target) < 1e-9) circ = g.shape;
    if (!circ) { check(false, "Plato: ölçü uygulanmadı (uyarı: " + s.warning() + ")"); return; }
    const double res1 = s.worstResidual();
    printf("  adım öncesi artık %.3e; yarıçap %.6f → %.6f; adım sonrası artık %.3e\n", res0, r0, target, res1);
    fflush(stdout);
    Linear L = analyse(box, circ);
    printf("  (1) doğrusal: %d sert satır, %d bilinmeyen, rank %d (fazlalık %d satır); |r|∞ %.3e, |Jᵀr|∞ %.3e, giderilemeyen %.3e\n",
           L.m, L.n, L.rank, L.m - L.rank, L.r, L.jtr, L.outOfRange);
    printf("      Gauss–Newton adımı uygulanınca artık %.3e, ikinci adımla %.3e\n", L.afterStep, L.afterTwo);
    fflush(stdout);
    if (getenv("SS_PLATEAU_LINEAR_ONLY")) { check(true, "Plato analizi (yalnız doğrusal) koştu"); return; }

    // ── (2) Yol: 200 adımla ──
    double resPath = -1;
    {
        ShapeBox b2; b2.load(json, false);
        Shape* c2 = nullptr;
        for (size_t i = 0; i < box.shapes.size() && i < b2.shapes.size(); ++i) if (box.shapes[i] == circ) c2 = b2.shapes[i];
        if (c2) {
            bool ok = true;
            const int N = getenv("SS_PLATEAU_STEPS") ? atoi(getenv("SS_PLATEAU_STEPS")) : 40;
            for (int i = 1; i <= N && ok; ++i) ok = b2.addRadius(c2, r0 + (target - r0) * i / N);
            resPath = 0; for (Shape* q : b2.shapes) resPath = std::max(resPath, hardResidualMax(b2, q));
            printf("  (2) yol (%d adım): %s, artık %.3e\n", N, ok ? "kabul" : "RED", resPath); fflush(stdout);
        }
    }
    // ── (3) Yeniden başlatma: plato çözümünü sars, yeniden çöz ──
    double bestRestart = 1e300;
    {
        std::mt19937_64 rng(12345);
        const std::string plateau = box.save();
        for (double amp : {1e-3, 1e-2, 1e-1, 1.0}) for (int trial = 0; trial < 2; ++trial) {
            ShapeBox b3; b3.load(plateau, false);
            std::normal_distribution<double> N(0.0, amp);
            for (Shape* q : b3.shapes) {
                if (auto* l = dynamic_cast<Line*>(q)) { l->x1 += N(rng); l->y1 += N(rng); l->x2 += N(rng); l->y2 += N(rng); }
                else if (auto* r = dynamic_cast<Ring*>(q)) { r->x += N(rng); r->y += N(rng); }
            }
            b3.recalculateAll();
            double rr = 0; for (Shape* q : b3.shapes) rr = std::max(rr, hardResidualMax(b3, q));
            bestRestart = std::min(bestRestart, rr);
            printf("    sarsıntı %.0e: artık %.3e\n", amp, rr); fflush(stdout);
        }
        printf("  (3) yeniden başlatma (8 deneme, sarsıntı 1e-3…1): en iyi artık %.3e\n", bestRestart);
    }
    const bool stationary = L.jtr < 1e-3 * std::max(L.r, 1e-300) * std::sqrt((double)L.m);
    const bool realConflict = L.outOfRange > 0.5 * L.r && resPath > 1e-6 && bestRestart > 1e-6;
    printf("  KARAR: %s\n", realConflict ? "GERÇEK ÇELİŞKİ (fazlalık satırların değerleri uyuşmuyor; hiçbir yol/başlangıç gideremiyor)"
                                       : (resPath < 1e-9 || bestRestart < 1e-9) ? "ÇÖZÜCÜ TAKILMASI (çözüm var; yol ya da başlangıç bulunuyor)"
                                                                               : "BELİRSİZ");
    (void)stationary;
    check(true, "Plato analizi koştu");
}

// Fuzz tohum 4 adım 35 (2026-11-27): Yarıçap 5.246 → 6.994. Eskiden 4.2e-5 artıklı platoda kalıyor, "küçük gerçek çelişki"
// sanılıp kabul ediliyordu (kaydet/yükle 1.4e-4 kayıyordu). Ölçüm: çelişki YOK (doğrusal mertebede giderilemeyen pay 5.6e-10),
// LM sönüm tabanı takılıyordu; Gauss–Newton cilalama (recalculateAll + solveAndCommitOrReject) 3.7e-11'e indiriyor.
static void test_radius_plateau_seed4_is_polished() {
    printf("test_radius_plateau_seed4_is_polished\n");
    std::ifstream in("data/fuzz_seed4_step35.json");
    if (!in) { check(false, "Tohum 4 platosu: data/fuzz_seed4_step35.json okunamadı (test dizininden koşun)"); return; }
    std::stringstream buf; buf << in.rdbuf();
    ShapeBox box; box.load(buf.str(), false);
    UiSession s(box, /*snap=*/true);
    s.u.r.onSceneReplaced();
    s.setMode(RADIUS); s.tap(-34.790276263791625, 94.517381588827405);
    const bool asked = s.dialogOpen();
    const double target = s.dialogDefault() * 1.3330731386611925;
    s.answer(target); fuzzCloseDialogs(s);
    bool applied = false;
    for (auto& g : box.geometricConstraints) applied = applied || (g.type == GC_RADIUS && std::fabs(g.value - target) < 1e-9);
    check(asked && applied, "Tohum 4 platosu: Yarıçap ölçüsü uygulandı");
    check(s.worstResidual() < 1e-9, "Tohum 4 platosu: artık platoda kalmadı (" + std::to_string(s.worstResidual()) + ")");
    std::string why;
    check(s.roundTrips(&why, 1e-6), "Tohum 4 platosu: kaydet → yükle 1e-6 içinde aynı " + why);
}

// Fuzz tohum 63 adım 37 (2026-12-24, tutamakla): 0.06'lık üçgen 178'lik çizginin açısını veriyor. Sabit Nokta sonrası 2.3e-4 artıklı
// plato kabul ediliyordu; çelişki yoktu (giderilemeyen pay 6e-8), uzak uç doğru yerinden 0.64 birim uzaktaydı.
static void test_fixed_point_lever_seed63_is_polished() {
    printf("test_fixed_point_lever_seed63_is_polished\n");
    std::ifstream in("data/fuzz_seed63_fixed_point_lever.json");
    if (!in) { check(false, "Tohum 63: data/fuzz_seed63_fixed_point_lever.json okunamadı (test dizininden koşun)"); return; }
    std::stringstream buf; buf << in.rdbuf();
    ShapeBox box; box.load(buf.str(), false);
    UiSession s(box, /*snap=*/false);
    s.u.r.onSceneReplaced();
    s.setMode(FIXED_POINT); s.tap(-81.466549634366132, -118.46764010999499);
    check(s.answerFixed(-81.932732343319657, -125.1127612715234), "Tohum 63: Sabit Nokta uygulandı"); fuzzCloseDialogs(s);
    check(s.worstResidual() < 1e-6, "Tohum 63: artık platoda kalmadı (" + std::to_string(1e6 * s.worstResidual()) + "e-6)");
    auto* l = dynamic_cast<Line*>(box.shapes[4]);
    const double x = l->x2, y = l->y2;
    box.recalculateAll();
    check(std::hypot(l->x2 - x, l->y2 - y) < 1e-3, "Tohum 63: kaldıraçlı uzak uç yeniden hesapta yerinde kalıyor");
    std::string why;
    check(s.roundTrips(&why, 1e-3), "Tohum 63: kaydet → yükle uzak ucu oynatmıyor " + why);
}

void register_plateau() { RUN(test_radius_plateau_seed4_is_polished); RUN(test_fixed_point_lever_seed63_is_polished); RUN(test_plateau_analysis); }
