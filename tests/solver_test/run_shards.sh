#!/usr/bin/env bash
# Derlenmiş test ikilisini N süreçle PARALEL koşturur (ortak iş kuyruğu: --queue), sonuçları toplar.
# Kullanım: run_shards.sh <ikili> — süreç sayısı SHARDS ortam değişkeni (varsayılan: çekirdek sayısı).
# Çıktı süreç sırasıyla basılır; sonda tek "PASS: N  FAIL: M" satırı. Bir parça çökerse
# (ASan abort, segfault) çıkış kodu sıfırdan farklıdır ve hangi parça olduğu yazılır.
# Kaynak sırasıyla tek süreçte koşu (hata ayıklama): ikiliyi doğrudan çalıştır (./test_solver).
set -uo pipefail
BIN="$1"
N="${SHARDS:-$(nproc)}"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
pids=()
for ((i = 0; i < N; i++)); do
    "$BIN" --queue "$TMP/queue" > "$TMP/$i.log" 2>&1 &
    pids+=($!)
done
rc=0; pass=0; fail=0
for ((i = 0; i < N; i++)); do
    wait "${pids[$i]}"; code=$?
    grep -a -v -E '^(PASS: |=+ SONUÇ =+$|Başarısız testler:$|  - )' "$TMP/$i.log" | sed '/^$/d'
    line="$(grep -E '^PASS: [0-9]+  FAIL: [0-9]+' "$TMP/$i.log" | tail -1)"
    if [[ -z "$line" ]]; then
        echo "!!! Süreç $i/$N SONUÇ SATIRINA ULAŞMADAN bitti (çıkış kodu $code) — çökme / sanitizer hatası; yukarıdaki çıktıya bak."
        rc=1
    else
        pass=$((pass + $(sed -E 's/^PASS: ([0-9]+).*/\1/' <<<"$line")))
        fail=$((fail + $(sed -E 's/.*FAIL: ([0-9]+).*/\1/' <<<"$line")))
        [[ $code -ne 0 ]] && rc=1
    fi
done
echo
echo "==================== SONUÇ ===================="
echo "PASS: $pass  FAIL: $fail"
if [[ $fail -gt 0 ]]; then
    echo "Başarısız testler:"
    cat "$TMP"/*.log | grep -E '^  - ' | sort -u
fi
exit $rc
