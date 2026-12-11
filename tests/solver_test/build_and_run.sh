#!/usr/bin/env bash
# Kısıtlama çözücüsünün (ShapeBox.cpp) Android/GL'den bağımsız regresyon
# testlerini derler ve çalıştırır. Cihaz/emulator gerekmez. Bkz. README.md.
# Derleme paralel + artımlı (Makefile), koşu parçalara bölünüp paralel (run_shards.sh).
set -euo pipefail
cd "$(dirname "$0")"
make -s -j"$(nproc)" BUILD=normal
./run_shards.sh ./test_solver
