// İKİ KATMANLI SÜRÜKLEME ÇÖZÜCÜSÜ — PROTOTİP (2026-11-14). UYGULAMAYA BAĞLI DEĞİL.
//
// Amaç: bugünkü çözücü (ConstraintSolver::solveConstraints) sert kısıtları, "yerinde kal"
// çapalarını ve tercihleri TEK bir en küçük kareler toplamında yarıştırıyor; ağırlıklar
// deneyle ayarlı ve 43. teknik resimdeki iki sürükleme hatası bu yarıştan çıktı. Burada
// FreeCAD planegcs'teki ayrım deneniyor:
//     SERT katman   : kısıt denklemleri F(x) = 0 — her karede TAM sağlanır
//     YUMUŞAK katman: ½·Σ wᵢ(xᵢ − tᵢ)² + ½·‖S(x)‖²  — yalnız kalan serbestlik içinde küçültülür
//                     (t: "yerinde kal" / parmak hedefi, S: evalResiduals'ın yumuşak satırları)
// Her adım eşitlik kısıtlı Gauss-Newton (SQP):  [H Jᵀ; J 0]·[δ; λ] = [−g; −F].
//
// İki faz (bugünkü tasarımın karşılığı, ama her faz düzgün bir kısıtlı en küçükleme):
//   1) sürüklenen grip PARMAKTA DONUK (bilinmeyen değil). Yakınsarsa parmak TAM izlenir.
//   2) yakınsamazsa (parmak erişilemez yerde) grip serbest, parmak yumuşak hedef (ağır):
//      sonuç parmağın erişilebilir kümeye izdüşümü.
// Artık/Jacobian için uygulamanın KENDİ evalResiduals / buildUnknownVector kodu kullanılır.
//
// Kullanım: gen_proto_main.sh main.cpp'deki bütün enforceConstraints(Strict) çağrılarını
// protoEnforce'a çeviren bir kopya üretir; aynı testler prototiple koşar.
#pragma once
#include "ShapeBox.h"
#include "ConstraintSolver.h"
#include <vector>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <algorithm>

namespace proto {

struct Stats { long frames = 0, phase2 = 0, rejected = 0, iters = 0; double worstResidual = 0; };
inline Stats& stats() { static Stats s; return s; }

// Ağırlıklar (mutlak değerleri değil ORANLARI önemli — sert kısıtlarla yarışmıyorlar).
constexpr double kWIdle       = 1e-3;   // dokunulmayan şeklin kanalı: yerinde kal
constexpr double kWDraggedOwn = 1e-6;   // sürüklenen şeklin ÖTEKİ kanalları: en kolay uyan
constexpr double kWFinger     = 1e3;    // 2. faz: grip parmağa
constexpr int    kMaxIter     = 40;
constexpr double kTol         = 1e-10;

// Yoğun, kısmi pivotlu Gauss eleme. Tekil ise false.
inline bool solveDense(std::vector<std::vector<double>>& A, std::vector<double>& b) {
    const size_t n = b.size();
    for (size_t c = 0; c < n; ++c) {
        size_t piv = c; double best = std::fabs(A[c][c]);
        for (size_t r = c + 1; r < n; ++r) if (std::fabs(A[r][c]) > best) { best = std::fabs(A[r][c]); piv = r; }
        if (best < 1e-300) return false;
        if (piv != c) { std::swap(A[piv], A[c]); std::swap(b[piv], b[c]); }
        for (size_t r = c + 1; r < n; ++r) {
            const double f = A[r][c] / A[c][c];
            if (f == 0.0) continue;
            for (size_t k = c; k < n; ++k) A[r][k] -= f * A[c][k];
            b[r] -= f * b[c];
        }
    }
    for (size_t i = n; i-- > 0;) {
        double s = b[i];
        for (size_t k = i + 1; k < n; ++k) s -= A[i][k] * b[k];
        b[i] = s / A[i][i];
    }
    return true;
}

inline void clampChannels(const ConstraintSystem& sys, std::vector<double>& x) {
    for (const auto& kv : sys.indexOf) {
        if (kv.first.second == 2 && ConstraintSolver::isCircleLike(kv.first.first) && x[kv.second] < 1e-3) x[kv.second] = 1e-3;
        if (kv.first.second == 4) {
            double& sw = x[kv.second];
            sw = std::min(std::max(sw, ConstraintSolver::kMinArcSweep), 2.0 * M_PI - ConstraintSolver::kMinArcSweep);
        }
    }
}

// Tek faz: sys kurulmuş (sys.x = başlangıç), t/w = hedef ve ağırlık. Yakınsarsa true, sys.x = çözüm.
inline bool solvePhase(ShapeBox* box, ConstraintSystem& sys, const std::vector<double>& t, const std::vector<double>& w) {
    const size_t n = sys.x.size();
    std::vector<double> F; std::vector<char> soft; std::vector<std::vector<Shape*>> rowDeps;
    ConstraintSolver::evalResiduals(box, sys, sys.x, F, &rowDeps, &soft);
    const size_t m = F.size();
    if (n == 0) { double s = 0; for (size_t i = 0; i < m; ++i) if (!soft[i]) s = std::max(s, std::fabs(F[i])); return s < 1e-7; }
    std::vector<size_t> hard, sft;
    for (size_t i = 0; i < m; ++i) (soft[i] ? sft : hard).push_back(i);
    const size_t mh = hard.size();

    auto hardNorm = [&](const std::vector<double>& R) { double s = 0; for (size_t i : hard) s = std::max(s, std::fabs(R[i])); return s; };
    auto hardL1   = [&](const std::vector<double>& R) { double s = 0; for (size_t i : hard) s += std::fabs(R[i]); return s; };
    auto objective = [&](const std::vector<double>& x, const std::vector<double>& R) {
        double o = 0;
        for (size_t j = 0; j < n; ++j) o += 0.5 * w[j] * (x[j] - t[j]) * (x[j] - t[j]);
        for (size_t i : sft) o += 0.5 * R[i] * R[i];
        return o;
    };

    std::vector<int> colorOf; int numColors = 0; std::vector<Shape*> shapeOfUnknown;
    double rho = 10.0, mu = 0.0;
    for (int it = 0; it < kMaxIter; ++it) {
        stats().iters++;
        ConstraintSolver::evalResiduals(box, sys, sys.x, F, &rowDeps);
        if (F.size() != m) return false;
        ConstraintSolver::buildJacobianColoring(sys, rowDeps, colorOf, numColors, shapeOfUnknown);
        // Merkezî farkla Jacobian (renk başına 2 değerlendirme).
        std::vector<std::vector<double>> J(m, std::vector<double>(n, 0.0));
        {
            std::vector<double> xp = sys.x, xm = sys.x, Fp, Fm;
            for (int c = 0; c < numColors; ++c) {
                for (size_t j = 0; j < n; ++j) if (colorOf[j] == c) { const double e = 1e-6 * (1.0 + std::fabs(sys.x[j])); xp[j] = sys.x[j] + e; xm[j] = sys.x[j] - e; }
                ConstraintSolver::evalResiduals(box, sys, xp, Fp);
                ConstraintSolver::evalResiduals(box, sys, xm, Fm);
                if (Fp.size() != m || Fm.size() != m) return false;
                for (size_t j = 0; j < n; ++j) {
                    if (colorOf[j] != c) continue;
                    const double e = 1e-6 * (1.0 + std::fabs(sys.x[j]));
                    for (size_t i = 0; i < m; ++i) {
                        bool dep = false;
                        for (Shape* s : rowDeps[i]) if (s == shapeOfUnknown[j]) { dep = true; break; }
                        if (dep) J[i][j] = (Fp[i] - Fm[i]) / (2 * e);
                    }
                    xp[j] = sys.x[j]; xm[j] = sys.x[j];
                }
            }
        }
        // KKT: [H+μI Jhᵀ; Jh −εI]. μ uyarlamalı sönüm (Levenberg): çizgi araması tutmazsa ya da adım
        // sahne ölçeğini aşarsa büyütülür — neredeyse serbest yönlerde / kötü koşullu kısıtlarda adımın
        // 1e4–1e7'ye fırlamasını önler. Sabit noktayı değiştirmez (δ = 0 koşulları aynı).
        const size_t N = n + mh;
        double scale = 1.0; for (size_t j = 0; j < n; ++j) scale = std::max(scale, std::fabs(sys.x[j]));
        std::vector<std::vector<double>> K0(N, std::vector<double>(N, 0.0));
        std::vector<double> rhs0(N, 0.0);
        for (size_t j = 0; j < n; ++j) { K0[j][j] = w[j]; rhs0[j] = -w[j] * (sys.x[j] - t[j]); }
        for (size_t i : sft)
            for (size_t a = 0; a < n; ++a) {
                if (J[i][a] == 0.0) continue;
                rhs0[a] -= J[i][a] * F[i];
                for (size_t b = 0; b < n; ++b) if (J[i][b] != 0.0) K0[a][b] += J[i][a] * J[i][b];
            }
        for (size_t r = 0; r < mh; ++r) {
            for (size_t j = 0; j < n; ++j) { K0[n + r][j] = J[hard[r]][j]; K0[j][n + r] = J[hard[r]][j]; }
            K0[n + r][n + r] = -1e-13;       // fazlalık (bağımlı) kısıt satırlarında tekilliği önler
            rhs0[n + r] = -F[hard[r]];
        }
        bool took = false; double alpha = 1.0, stepMax = 0; std::vector<double> xTry, Ftry, rhs;
        for (int tryMu = 0; tryMu < 10 && !took; ++tryMu) {
            std::vector<std::vector<double>> K = K0; rhs = rhs0;
            for (size_t j = 0; j < n; ++j) K[j][j] += mu + 1e-12;
            if (!solveDense(K, rhs)) { mu = std::max(mu * 100.0, 1e-8); continue; }
            stepMax = 0; for (size_t j = 0; j < n; ++j) stepMax = std::max(stepMax, std::fabs(rhs[j]));
            if (!(stepMax < 10.0 * scale)) { mu = std::max(mu * 100.0, 1e-8); continue; }
            double lamMax = 0; for (size_t r = 0; r < mh; ++r) lamMax = std::max(lamMax, std::fabs(rhs[n + r]));
            const double rhoTry = std::max(rho, 2.0 * lamMax + 1.0);
            const double merit0 = objective(sys.x, F) + rhoTry * hardL1(F);
            alpha = 1.0;
            for (int bt = 0; bt < 6; ++bt, alpha *= 0.5) {
                xTry = sys.x;
                for (size_t j = 0; j < n; ++j) xTry[j] += alpha * rhs[j];
                clampChannels(sys, xTry);
                ConstraintSolver::evalResiduals(box, sys, xTry, Ftry);
                if (Ftry.size() != m) continue;
                if (objective(xTry, Ftry) + rhoTry * hardL1(Ftry) <= merit0 + 1e-14) { took = true; break; }
            }
            if (took) { rho = rhoTry; mu *= 0.1; if (mu < 1e-12) mu = 0.0; }
            else mu = std::max(mu * 100.0, 1e-8);
        }
        if (!took && getenv("PROTO_DBG")) fprintf(stderr, "    it%d NO STEP hard %.3e step %.3e rho %.2e mu %.1e\n", it, hardNorm(F), stepMax, rho, mu);
        if (!took) {   // ilerleme yok: zaten oturduysa kabul
            return hardNorm(F) < 1e-8;
        }
        if (getenv("PROTO_DBG")) fprintf(stderr, "    it%d hard %.3e -> %.3e alpha %.4f step %.3e rho %.2e obj %.4e\n", it, hardNorm(F), hardNorm(Ftry), alpha, stepMax, rho, objective(xTry, Ftry));
        sys.x = xTry; F = Ftry;
        if (hardNorm(F) < kTol && alpha * stepMax < 1e-9) return true;
    }
    return hardNorm(F) < 1e-8;
}

// enforceConstraints(Strict) yerine: çağıran, sürüklenen grip'i parmağa ZATEN taşımıştır.
inline bool protoEnforce(ShapeBox& boxRef, Shape* moved, ShapeType part, bool /*strict*/) {
    ShapeBox* box = &boxRef;
    box->pendingConstraintWarning.clear();
    if (box->coincidentGroups.empty() && box->geometricConstraints.empty()) return true;
    if (moved && moved->isFullyConstrained) return false;
    stats().frames++;
    std::vector<Shape*> sub;
    ConstraintSolver::collectSubgraph(box, moved, sub);
    const std::vector<double> snap = ConstraintSolver::snapshotSubgraph(sub);

    auto weights = [&](const ConstraintSystem& sys, std::vector<double>& w, bool fingerSoft) {
        w.assign(sys.x.size(), kWIdle);
        for (const auto& kv : sys.indexOf) {
            if (kv.first.first != moved) continue;
            const bool grip = ConstraintSolver::isDragChannelFixed(moved, kv.first.second, part);
            w[kv.second] = (grip && fingerSoft) ? kWFinger : kWDraggedOwn;
        }
    };
    auto residualOf = [&](ConstraintSystem& sys) {
        std::vector<double> F; std::vector<char> soft;
        ConstraintSolver::evalResiduals(box, sys, sys.x, F, nullptr, &soft);
        double s = 0; for (size_t i = 0; i < F.size(); ++i) if (!soft[i]) s = std::max(s, std::fabs(F[i]));
        return s;
    };

    {   // 1. faz: grip parmakta donuk
        ConstraintSystem sys;
        ConstraintSolver::buildUnknownVector(box, moved, moved, false, part, sys);
        sys.dragging = true; sys.x0 = sys.x;
        std::vector<double> w; weights(sys, w, false);
        const std::vector<double> t = sys.x;
        if (solvePhase(box, sys, t, w)) {
            stats().worstResidual = std::max(stats().worstResidual, residualOf(sys));
            if (!sys.indexOf.empty()) ConstraintSolver::commitConstraintSystem(sys);
            return true;
        }
    }
    ConstraintSolver::restoreSubgraph(sub, snap);
    if (getenv("PROTO_DBG")) fprintf(stderr, "  == faz 2\n");
    {   // 2. faz: grip serbest, parmak yumuşak hedef
        stats().phase2++;
        ConstraintSystem sys;
        ConstraintSolver::buildUnknownVector(box, moved, nullptr, false, NONE, sys);
        sys.dragging = true; sys.x0 = sys.x;
        std::vector<double> w; weights(sys, w, true);
        const std::vector<double> t = sys.x;
        if (solvePhase(box, sys, t, w)) {
            stats().worstResidual = std::max(stats().worstResidual, residualOf(sys));
            if (!sys.indexOf.empty()) ConstraintSolver::commitConstraintSystem(sys);
            return true;
        }
    }
    ConstraintSolver::restoreSubgraph(sub, snap);
    stats().rejected++;
    return false;
}

inline bool protoStrict(ShapeBox& b, Shape* s, ShapeType p = NONE) { return protoEnforce(b, s, p, true); }
inline void protoLoose(ShapeBox& b, Shape* s, ShapeType p = NONE) { protoEnforce(b, s, p, false); }
inline void printStats() {
    const Stats& s = stats();
    printf("PROTO: kare %ld, 2. faz %ld, ret %ld, ortalama iterasyon %.2f, en kötü sert artık %.2e\n",
           s.frames, s.phase2, s.rejected, s.frames ? (double)s.iters / s.frames : 0.0, s.worstResidual);
}

}  // namespace proto
