// main.cpp — çözücü test RUNNER'ı (testler konu dosyalarında: test_*.cpp; ortak yardımcılar: test_common.h).
// 2026-11-19: 23 bin satırlık tek dosya konu dosyalarına bölündü (tools/split_tests.py). Dosya haritası: ../../CODEMAP.md.
#include "test_common.h"

int g_pass = 0, g_fail = 0;
std::vector<std::string> g_failures;
std::vector<RegisteredTest> g_tests;

// PARALEL KOŞU (2026-11-14). RUN(test) testi yalnız KAYDEDER; main sonunda koşturulur.
//   (argümansız)      hepsi, kaynak sırasıyla, tek süreç
//   --queue DOSYA     birkaç süreç aynı DOSYA'yı sayaç olarak paylaşır (flock): her süreç sıradaki
//                     testi alır — run_shards.sh bunu çekirdek sayısı kadar süreçle kullanır.
//                     Ağır testler (kHeavyTests) ÖNCE dağıtılır; yoksa tek dev test sonda kalıp
//                     toplam süreyi uzatır (ASan: tek süreç ~4 dk, modulo parçalama 2,5 dk).
//   --times           her testin süresini yazar (kHeavyTests listesini tazelemek için)
// Testler birbirinden bağımsız olmalı (her biri kendi ShapeBox'ını kurar). Yeni test eklerken
// `RUN(test_adi);` yaz — düz `test_adi();` her süreçte koşar ve sayımı çoğaltır.
// ASan altında > 5 sn süren testler (2026-11-14 ölçümü, --times).
static const char* const kHeavyTests[] = {
    "test_very_large_connected_scene_scales_near_linearly", "test_array_count_upper_limit",
    "test_rack_linear_array_open_chain", "test_keyhole_disk_rotate_offset_near_tangent",
    "test_ratchet_wheel_rotate_open_chain", "test_trapezoid_slots_chamfer_follows_corner_angle",
    "test_large_dimension_edit_steps_to_solution", "test_rejected_drag_frame_changes_nothing",
    "test_dovetail_acute_corner_angle", "test_rotate_profile_drag_keeps_joints",
    "test_curved_slot_disk_rotate_and_offset", "test_large_connected_scene_performance",
    "test_lug_plate_mirror_and_outward_offset", "test_large_connected_scene_drag_strict_performance", "test_array_profile_drag_keeps_joints",
    "test_sector_plate_line_arc_fillets", "test_infeasible_drag_does_not_stretch_a_dimension",
};
// Paylaşılan sayaçtan sıradaki test sırasını al (süreçler arası, flock ile).
// AŞAMA B ÖLÇÜMÜ (2026-11-16): SS_DRAGSTATS=1 iken her testin sonunda sürükleme sayaçları (DragSolver::Stats,
// yalnız Makefile'ın -DSS_DRAGSTATS'ı ile dolar) tek satır, en sonda süreç toplamı. Davranışı etkilemez.
static void dragStatsAdd(DragSolver::Stats& a, const DragSolver::Stats& b) {
    a.frames += b.frames; a.phase2 += b.phase2; a.rejected += b.rejected; a.conflicts += b.conflicts;
    a.iters += b.iters; a.maxItersFrame = std::max(a.maxItersFrame, b.maxItersFrame);
    a.maxIterHits += b.maxIterHits; a.singularFrames += b.singularFrames; a.foldKicks += b.foldKicks; a.foldKickRescues += b.foldKickRescues;
    a.strictCalls += b.strictCalls; a.strictGate += b.strictGate; a.strictRestored += b.strictRestored;
    a.strictConflictWarn += b.strictConflictWarn;
    a.strictMsSum += b.strictMsSum; a.strictMsMax = std::max(a.strictMsMax, b.strictMsMax);
    a.phase1Ok += b.phase1Ok; a.phase2Ok += b.phase2Ok; a.phase2Fail += b.phase2Fail;
    a.phase2WorseThanStart += b.phase2WorseThanStart; a.phase2StartOk += b.phase2StartOk;
    a.phase2BestFeasible += b.phase2BestFeasible; a.phase2StayAtStart += b.phase2StayAtStart;
    a.anchorFramesSingular += b.anchorFramesSingular; a.anchorFramesUnconverged += b.anchorFramesUnconverged;
    a.kickFrames += b.kickFrames; a.kickRescueFrames += b.kickRescueFrames; a.singularFramesAll += b.singularFramesAll;
    a.depMax = std::max(a.depMax, b.depMax); a.baselineMax = std::max(a.baselineMax, b.baselineMax);
    a.frameMsSum += b.frameMsSum; a.frameMsMax = std::max(a.frameMsMax, b.frameMsMax);
    a.phaseSolves += b.phaseSolves; a.phaseItersSum += b.phaseItersSum; a.phaseItersMax = std::max(a.phaseItersMax, b.phaseItersMax);
    a.failEval += b.failEval; a.failInfeasible += b.failInfeasible; a.failNoProgress += b.failNoProgress;
    a.failIterCap += b.failIterCap; a.failNaN += b.failNaN;
    a.p1OutOfReachSkips += b.p1OutOfReachSkips; a.rankProbes += b.rankProbes; a.rankProbeLowered += b.rankProbeLowered;
    a.coalesceTries += b.coalesceTries; a.coalesceRescues += b.coalesceRescues;
}
static void dragStatsPrint(const char* name, const DragSolver::Stats& s) {
    printf("[DRAGSTATS] %s strict=%ld gate=%ld restored=%ld warn=%ld strictMsAvg=%.4f strictMsMax=%.4f"
           " frames=%ld p1ok=%ld p2=%ld p2ok=%ld p2fail=%ld rej=%ld conf=%ld"
           " anchSing=%ld anchUnconv=%ld kick=%ld kickOk=%ld singular=%ld depMax=%d baseMax=%d"
           " frameMsAvg=%.4f frameMsMax=%.4f solves=%ld itAvg=%.3f itMax=%ld capHits=%ld"
           " fEval=%ld fInfeas=%ld fNoProg=%ld fCap=%ld fNaN=%ld p2worse=%ld p2startOk=%ld p2best=%ld p2stay=%ld p1oorSkip=%ld probe=%ld probeLow=%ld czTry=%ld czOk=%ld\n",
           name, s.strictCalls, s.strictGate, s.strictRestored, s.strictConflictWarn,
           s.strictCalls ? s.strictMsSum / s.strictCalls : 0.0, s.strictMsMax,
           s.frames, s.phase1Ok, s.phase2, s.phase2Ok, s.phase2Fail, s.rejected, s.conflicts,
           s.anchorFramesSingular, s.anchorFramesUnconverged, s.kickFrames, s.kickRescueFrames, s.singularFramesAll,
           s.depMax, s.baselineMax, s.frames ? s.frameMsSum / s.frames : 0.0, s.frameMsMax,
           s.phaseSolves, s.phaseSolves ? (double)s.phaseItersSum / s.phaseSolves : 0.0, s.phaseItersMax, s.maxIterHits,
           s.failEval, s.failInfeasible, s.failNoProgress, s.failIterCap, s.failNaN,
           s.phase2WorseThanStart, s.phase2StartOk, s.phase2BestFeasible, s.phase2StayAtStart,
           s.p1OutOfReachSkips, s.rankProbes, s.rankProbeLowered, s.coalesceTries, s.coalesceRescues);
}

static int claimNextTest(const char* path) {
    int fd = open(path, O_RDWR | O_CREAT, 0600);
    if (fd < 0) return -1;
    flock(fd, LOCK_EX);
    char buf[32] = {0};
    int idx = 0;
    if (pread(fd, buf, sizeof(buf) - 1, 0) > 0) idx = atoi(buf);
    int len = snprintf(buf, sizeof(buf), "%d\n", idx + 1);
    if (pwrite(fd, buf, len, 0) != len) idx = -1;
    flock(fd, LOCK_UN);
    close(fd);
    return idx;
}

int main(int argc, char** argv) {
    const bool dragStats = getenv("SS_DRAGSTATS") && *getenv("SS_DRAGSTATS") == '1';
    if (const char* e = getenv("SS_DRAGTRACE")) DragSolver::trace = (*e == '1');   // iterasyon izi stderr'e (ölçüm)
    DragSolver::Stats dragTotal;
    bool times = false; const char* queue = nullptr; std::string only;
    for (int a = 1; a < argc; ++a) {
        if (std::string(argv[a]) == "--times") times = true;
        else if (std::string(argv[a]) == "--queue" && a + 1 < argc) queue = argv[++a];
        else if (std::string(argv[a]) == "--only" && a + 1 < argc) only = argv[++a];   // tek test (adıyla)
        else { fprintf(stderr, "Bilinmeyen argüman: %s\n", argv[a]); return 2; }
    }
    register_mechanisms();
    register_draw_primitives();
    register_trim_extend();
    register_fillet_chamfer();
    register_copy_tools();
    register_symmetry();
    register_rail_profile();
    register_part_drawings();
    register_selection_snap();
    register_dimensions_angles();
    register_constraints();
    register_drag_solver();
    register_misc();
    register_ui_modes();
    register_fuzz_ui();
    register_replay();
    register_plateau();
    register_dxf();

    if (!only.empty()) {
        std::vector<RegisteredTest> keep;
        for (const auto& t : g_tests) if (only == t.name) keep.push_back(t);
        if (keep.empty()) { fprintf(stderr, "Test bulunamadı: %s\n", only.c_str()); return 2; }
        g_tests.swap(keep);
    }
    // SS_TEST_SHARD=k/n (0 ≤ k < n): yalnız k. dilimi koştur (CI'da ASan dört paralel işe bölünür, 2026-12-12).
    // Ağır testler önde olacak sırayla dizilip dilimlere SIRAYLA dağıtılır: ağırlar tek dilimde toplanmasın.
    if (const char* sh = getenv("SS_TEST_SHARD"); sh && *sh) {   // boş = ayarlı değil (CI matrisinde normal iş)
        int k = -1, n = 0;
        if (sscanf(sh, "%d/%d", &k, &n) != 2 || n < 1 || k < 0 || k >= n) {
            fprintf(stderr, "SS_TEST_SHARD geçersiz: '%s' (beklenen k/n, 0 <= k < n)\n", sh); return 2;
        }
        std::vector<RegisteredTest> sorted, rest, keep;
        for (const auto& t : g_tests) {
            bool heavy = false;
            for (const char* h : kHeavyTests) heavy = heavy || std::string(h) == t.name;
            (heavy ? sorted : rest).push_back(t);
        }
        sorted.insert(sorted.end(), rest.begin(), rest.end());
        for (size_t i = 0; i < sorted.size(); ++i) if ((int)(i % n) == k) keep.push_back(sorted[i]);
        printf("Dilim %d/%d: %zu / %zu test\n", k, n, keep.size(), sorted.size());
        g_tests.swap(keep);
    }
    auto runOne = [&](const RegisteredTest& t) {
        const auto t0 = std::chrono::steady_clock::now();
        if (dragStats) DragSolver::resetStats();
        t.fn();
        if (times) printf("  [süre] %8.1f ms  %s\n",
                          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count(), t.name);
        if (dragStats) { dragStatsPrint(t.name, DragSolver::stats()); dragStatsAdd(dragTotal, DragSolver::stats()); }
    };
    if (!queue) {
        for (const auto& t : g_tests) runOne(t);
    } else {
        std::vector<RegisteredTest> order, rest;
        for (const auto& t : g_tests) {
            bool heavy = false;
            for (const char* h : kHeavyTests) heavy = heavy || std::string(h) == t.name;
            (heavy ? order : rest).push_back(t);
        }
        order.insert(order.end(), rest.begin(), rest.end());
        for (;;) {
            const int idx = claimNextTest(queue);
            if (idx < 0 || idx >= (int)order.size()) break;
            runOne(order[idx]);
            fflush(stdout);
        }
    }

    if (dragStats) dragStatsPrint("__TOPLAM_SUREC__", dragTotal);
    printf("\n==================== SONUÇ ====================\n");
    printf("PASS: %d  FAIL: %d\n", g_pass, g_fail);
    if (!g_failures.empty()) {
        printf("Başarısız testler:\n");
        for (auto& f : g_failures) printf("  - %s\n", f.c_str());
    }
    return g_fail == 0 ? 0 : 1;
}
