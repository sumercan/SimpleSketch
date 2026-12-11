#!/usr/bin/env bash
# Kapsam ölçümü: testleri --coverage ile derler, koşturur, rapor üretir.
# Kullanıcı isteği: tüm çekirdekleri kullanma (tarayıcı/video donmasın) → varsayılan 4 iş, nice 19.
# Kullanım: tools/coverage.sh [rapor.md]   (JOBS=… ile iş sayısı değişir)
# Not: -O0 derleme yavaş olduğundan zaman eşikli performans testi burada FAIL verebilir (beklenen).
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
JOBS="${JOBS:-4}"
OUT="${1:-$ROOT/docs/coverage-report.md}"
cd "$ROOT/tests/solver_test"
nice -n 19 make -s -j"$JOBS" BUILD=cov || exit 1
find .obj/cov -name '*.gcda' -delete
SHARDS="$JOBS" nice -n 19 ./run_shards.sh ./test_solver_cov | tail -8
nice -n 19 python3 "$ROOT/tools/coverage_report.py" > "$OUT"
echo "Rapor: $OUT"
