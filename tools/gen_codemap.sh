#!/usr/bin/env bash
# CODEMAP.md üretir (deterministik; tarih yok): modül → satır sayısı → görev → üst düzey tanımlar (ad:satır).
# Kullanım (repo kökünden): bash tools/gen_codemap.sh > CODEMAP.md      (dosya ekleyince/taşıyınca yeniden üret)
set -euo pipefail
export LC_ALL=C   # ÖNEMLİ: tr_TR yerel ayarında [a-z] aralığı 'i'yi atlar (adlar kesilir)
cd "$(dirname "$0")/.."
MAIN=app/src/main
ROLES=tools/codemap_roles.txt
role() { grep -m1 "^$1 |" "$ROLES" | sed 's/^[^|]*| *//' || true; }
defs_cpp() {   # sütun-0 üst düzey tanım başlıkları: "tip ad(" ya da "tip Sınıf::ad(" (en az iki sözcük), ';' ile bitmeyen; Sınıf:: öneki atılır
  awk '
    /^[A-Za-z_]/ && /\(/ && !/;[ \t]*$/ && !/^(return|if|for|while|switch|else|static_assert|using|typedef|extern|template|struct|class|enum|namespace|case|RUN|check)[ (]/ {
      pre=$0; sub(/\(.*/,"",pre); n=split(pre, p, /[ *&]+/);
      if (n>=2) { nm=p[n]; sub(/^.*::/,"",nm); if (nm ~ /^[~A-Za-z_][A-Za-z0-9_]*$/ && nm!="") print nm ":" NR }
    }' "$1" 2>/dev/null || true
}
defs_h() { grep -nE '^(class|struct|enum( class)?) [A-Za-z_][A-Za-z0-9_]*[^;]*(\{|$)' "$1" 2>/dev/null | sed -E 's/^([0-9]+):(class|struct|enum( class)?) ([A-Za-z_][A-Za-z0-9_]*).*/\4:\1/' || true; }
defs_kt() { grep -nE '^\s*(private |override |internal |public )*fun [A-Za-z_]+' "$1" 2>/dev/null | sed -E 's/^([0-9]+):.*fun (EditText\.|AlertDialog\.Builder\.)?([A-Za-z_]+).*/\3:\1/' || true; }
lim() { awk -v n="$1" '{a[NR]=$0} END{for(i=1;i<=NR&&i<=n;i++) printf "%s%s",a[i],(i<NR&&i<n?" ":""); if(NR>n) printf " …(+%d)",NR-n; print ""}'; }

echo "# CODEMAP — dosya haritası (OTOMATİK ÜRETİLİR: \`bash tools/gen_codemap.sh > CODEMAP.md\`)"
echo
echo "Her satır: \`modül (satır sayısı)\` — görev; sonra \`ad:satır\` biçiminde üst düzey tanımlar (.cpp/.kt'den fonksiyonlar, .h'den sınıflar). Satır numarası için \`grep -n\` ile doğrula. Görevler \`tools/codemap_roles.txt\`'te."
echo
prevdir=""
while IFS= read -r base; do
  dir=$(dirname "$base")
  if [ "$dir" != "$prevdir" ]; then echo; echo "## ${dir#cpp/}"; [ "${dir#java/}" != "$dir" ] && echo "(Kotlin)"; prevdir="$dir"; fi
  files=(); for ext in cpp h kt; do [ -f "$MAIN/$base.$ext" ] && files+=("$MAIN/$base.$ext"); done
  total=0; for f in "${files[@]}"; do total=$((total + $(wc -l < "$f"))); done
  name=$(basename "$base"); r=$(role "$base"); [ -z "$r" ] && r="(görev tanımsız — tools/codemap_roles.txt'e ekle)"
  d=""
  if [ -f "$MAIN/$base.cpp" ]; then
    cnt=$(defs_cpp "$MAIN/$base.cpp" | wc -l); L=12; [ "$total" -gt 700 ] && L=40; [ "$total" -lt 160 ] && L=8
    d=$(defs_cpp "$MAIN/$base.cpp" | lim "$L")
  elif [ -f "$MAIN/$base.kt" ]; then
    L=14; [ "$total" -gt 700 ] && L=70; d=$(defs_kt "$MAIN/$base.kt" | lim "$L")
  fi
  if [ -f "$MAIN/$base.h" ]; then h=$(defs_h "$MAIN/$base.h" | lim 5); [ -n "$h" ] && d="[$h] $d"; fi
  printf -- '- **%s** (%d) — %s%s\n' "$name" "$total" "$r" "${d:+ · $d}"
done < <(find $MAIN/cpp $MAIN/java -type f \( -name '*.cpp' -o -name '*.h' -o -name '*.kt' \) -not -path '*/external/*' | sed "s#^$MAIN/##; s#\.[a-z]*\$##" | sort -u | awk '{k=$0; n=split(k,a,"/"); d=k; sub("/[^/]*$","",d); print d"\t"k}' | sort -t$'\t' -k1,1 -k2,2 | cut -f2)

echo
echo "## Testler (tests/solver_test/)"
echo "Çalıştırma: \`cd tests/solver_test && ./build_and_run.sh\` · ASan \`./build_and_run_asan.sh\` · tek test \`./test_solver --only test_adi\`. Test eklemek: ilgili konu dosyasında işlevi yaz + \`RUN(test_adi);\` kaydı."
for f in tests/solver_test/*.cpp tests/solver_test/*.h; do
  [ -f "$f" ] || continue
  n=$(grep -cE '^static void test_' "$f" || true); l=$(wc -l < "$f")
  if [ "$n" -gt 0 ]; then
    ex=$(grep -oE '^static void test_[a-z0-9_]+' "$f" | sed 's/static void //' | awk -v st="$(( n>5 ? n/5 : 1 ))" '(NR-1)%st==0' | head -5 | tr '\n' ' ')
    printf -- '- **%s** (%d satır, %d test) — örnek: %s\n' "$(basename "$f")" "$l" "$n" "$ex"
  else
    printf -- '- **%s** (%d satır)\n' "$(basename "$f")" "$l"
  fi
done
echo
echo "## Diğer"
echo "- \`CONTEXT.md\` (kısa çekirdek) · \`docs/\` (arşiv: history, drawings, emulator-recipe) · \`tools/\` (gen_codemap.sh, split_context.py) · \`app/src/main/assets/shaders/\` (GLSL)"
