#!/usr/bin/env bash
# Metamorfik kampanya (tests/solver_test/test_fuzz_ui.cpp, "METAMORFİK TEST"). Aynı fuzz oturumu ile aynalı/180°
# döndürülmüş kopyası adım adım karşılaştırılır. Kullanıcı isteği: tüm çekirdekleri kullanma → varsayılan 4 süreç, nice 19.
# Kullanım: tools/metamorphic.sh [tohum=32] [adım=40] [ilk tohum=1]   (JOBS=… iş sayısı)
# Çıktı: [META] ayrışmaları (+ küçültülmüş A ve B dizileri) ve [META-SINIR] satırları.
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
JOBS="${JOBS:-4}"
export SS_META_SEEDS="${1:-32}" SS_META_STEPS="${2:-40}" SS_META_BASE="${3:-1}"
cd "$ROOT/tests/solver_test"
nice -n 19 make -s -j"$JOBS" BUILD=normal || exit 1
OUT="$(mktemp -d)"
for k in 0 1 2 3 4 5 6 7; do echo "test_meta_ui_$k"; done |
    xargs -P "$JOBS" -I{} sh -c 'nice -n 19 ./test_solver --only {} > "$0/{}.log" 2>&1' "$OUT"
cat "$OUT"/test_meta_ui_*.log | grep -E "\[META|metamorfik parça|^    "
bad=$(cat "$OUT"/test_meta_ui_*.log | grep -c "^\s*\[META\] tohum")
echo "Günlükler: $OUT — ayrışan tohum: $bad"
[[ $bad -eq 0 ]]
