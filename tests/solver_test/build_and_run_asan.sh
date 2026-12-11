#!/usr/bin/env bash
# build_and_run.sh ile AYNI paketi, AddressSanitizer + UndefinedBehaviorSanitizer
# altında derler ve çalıştırır. Sarkan pointer / bellek hatalarını yakalamak için.
#
# NEDEN AYRI SCRIPT: normal paket bellek hatalarını GÖREMEZ (2026-08-31'de
# `test_trim_works_on_offset_copy`'deki heap-use-after-free tam da bu yüzden
# aylarca görünmedi). Şekil SİLEN kod yollarına (trim/fillet/chamfer/silme/undo)
# dokunduysan bunu da koştur.
#
# DİKKAT: ASan bir hatada ABORT eder — o testten SONRAKİLER hiç çalışmaz. Yani
# "PASS: N FAIL: 0" görmüyorsan kapsam eksiktir, önce ilk hatayı düzelt.
# Koşu normalden ~8× yavaş (süre testlerinin bütçesi test_common.h'deki kSanitizerBuild ile
# genişletiliyor); derleme paralel + artımlı (Makefile), koşu parçalara bölünüp paralel
# (run_shards.sh) — 2026-11-14'ten önce tek çekirdekte ~7 dakikaydı.
# ABORT eden parça run_shards.sh tarafından adıyla bildirilir; öteki parçalar yine koşar.
set -euo pipefail
cd "$(dirname "$0")"
make -s -j"$(nproc)" BUILD=asan
UBSAN_OPTIONS=print_stacktrace=1 ./run_shards.sh ./test_solver_asan
