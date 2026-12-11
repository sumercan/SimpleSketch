#!/usr/bin/env bash
# Rastgele senaryo kampanyası (tests/solver_test/test_fuzz_ui.cpp). Kullanıcı isteği: tüm çekirdekleri kullanma →
# varsayılan 4 süreç, nice 19. Kullanım: tools/fuzz.sh [tohum=32] [adım=40] [ilk tohum=1]   (JOBS=… iş sayısı)
# Teşhis: SS_FUZZ_ONLY=S SS_FUZZ_NOSHRINK=1 SS_FUZZ_DUMP_AT=N SS_FUZZ_DUMP_FILE=f → küçültmeden N. adımdan önceki sahneyi döker
# (basılan küçültülmüş dizi testte tek başına oynatılınca hatayı vermeyebiliyor — tohum 31, 2026-11-29, nedeni bulunmadı).
# Çıktı: bozulmalar ([FUZZ] + küçültülmüş C++ tekrar dizisi), [SINIR] (1e-4…1e-3) ve [YAVAŞ] (> 3 sn) satırları.
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
JOBS="${JOBS:-4}"
export SS_FUZZ_SEEDS="${1:-32}" SS_FUZZ_STEPS="${2:-40}" SS_FUZZ_BASE="${3:-1}"
cd "$ROOT/tests/solver_test"
nice -n 19 make -s -j"$JOBS" BUILD=normal || exit 1
OUT="$(mktemp -d)"
for k in 0 1 2 3 4 5 6 7; do echo "test_fuzz_ui_$k"; done |
    xargs -P "$JOBS" -I{} sh -c 'nice -n 19 ./test_solver --only {} > "$0/{}.log" 2>&1' "$OUT"
cat "$OUT"/test_fuzz_ui_*.log | grep -E "\[(FUZZ|SINIR|YAVAŞ)\]|fuzz parça|^    "
bad=$(cat "$OUT"/test_fuzz_ui_*.log | grep -c "^\s*\[FUZZ\] tohum")
echo "Günlükler: $OUT — bozuk tohum: $bad"
[[ $bad -eq 0 ]]
