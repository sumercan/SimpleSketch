#!/usr/bin/env bash
# ESKİ / ARTIK ÇALIŞMAZ (2026-11-19): test dosyası konu dosyalarına bölündü, main.cpp yalnız runner; bu betik main.cpp'deki çağrıları yamıyordu. İki katmanlı çözücü prototipi uygulamaya taşındı (Aşama A–E), betik tarihî kayıt olarak duruyor.
# İki katmanlı sürükleme PROTOTİPİYLE (proto_two_layer.h) aynı test paketini koşturur.
# main.cpp'nin bir kopyasında bütün `X.enforceConstraints(Strict)(…)` çağrıları prototipe
# çevrilir (.obj/proto/main_proto.cpp — commit edilmez); uygulama kodu DEĞİŞMEZ.
# Çıktı: normal paketle aynı biçim + süreç başına "PROTO:" istatistik satırı.
set -euo pipefail
cd "$(dirname "$0")"
make -s -j"$(nproc)" BUILD=normal
mkdir -p .obj/proto
python3 - <<'PY'
import re
s = open('main.cpp').read()
s, a = re.subn(r'(\w+)\.enforceConstraintsStrict\(', r'proto::protoStrict(\1, ', s)
s, b = re.subn(r'(\w+)\.enforceConstraints\(', r'proto::protoLoose(\1, ', s)
s = s.replace('#include "ShapeBox.h"\n', '#include "ShapeBox.h"\n#include "../../proto_two_layer.h"\n', 1)
s = s.replace('    printf("\\n==================== SONUÇ ====================\\n");', '    proto::printStats();\n    printf("\\n==================== SONUÇ ====================\\n");', 1)
open('.obj/proto/main_proto.cpp', 'w').write(s)
print(f"proto: {a} Strict + {b} serbest çağrı çevrildi")
PY
CPP=../../app/src/main/cpp
g++ -std=c++17 -O2 -w -I. -I"$CPP" -I"$CPP/primitives" -I"$CPP/utils" -I"$CPP/external" -I"$CPP/editing" -I"$CPP/storage" \
    -I"$CPP/constraints" -I"$CPP/constraints/types" -I"$CPP/constraints/solver" -I"$CPP/snap" -I"$CPP/rendering" \
    -c .obj/proto/main_proto.cpp -o .obj/proto/main_proto.o
g++ -O2 .obj/proto/main_proto.o $(find .obj/normal -name '*.o' ! -name 'main.o') -o test_solver_proto
./run_shards.sh ./test_solver_proto
