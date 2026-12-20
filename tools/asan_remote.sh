#!/usr/bin/env bash
# Testleri AYNI ağdaki ikinci bilgisayarda (Windows + WSL2) koşturur; kaynak SSH ile kopyalanır (commit gerekmez).
# Kullanım: tools/asan_remote.sh [asan|normal]
#   SS_REMOTE  : ~/.ssh/config'deki ad (varsayılan simplesketch-asan)   SS_DISTRO : WSL dağıtımı (varsayılan Ubuntu)
#   SHARDS     : uzaktaki süreç sayısı (varsayılan 4; i7-6700HQ'da 8 süreç süre sınırlı iki testi yük yüzünden düşürdü)
# Çıkış kodu testlerinki: 0 = derlendi, hepsi geçti, sanitizer hatası yok. Bağlantı / kopya hatası da sıfırdan farklıdır.
set -euo pipefail
cd "$(dirname "$0")/.."
BUILD="${1:-asan}"
[[ "$BUILD" == asan || "$BUILD" == normal ]] || { echo "Kullanım: $0 [asan|normal]" >&2; exit 2; }
HOST="${SS_REMOTE:-simplesketch-asan}"; DISTRO="${SS_DISTRO:-Ubuntu}"; JOBS="${SHARDS:-4}"
[[ "$JOBS" =~ ^[1-9][0-9]*$ ]] || { echo "SHARDS sayı olmalı" >&2; exit 2; }
PKG="$(mktemp)"; trap 'rm -f "$PKG"' EXIT
tar czf "$PKG" --exclude='.obj' --exclude='test_solver' --exclude='test_solver_*' app/src/main/cpp tests/solver_test
SUM="$(sha256sum < "$PKG" | cut -d' ' -f1)"
echo "Kopyalanıyor: $(du -h "$PKG" | cut -f1) → $HOST"
ssh "$HOST" "wsl -d $DISTRO --cd ~ -- dd of=.simplesketch_src.tgz bs=64k status=none" < "$PKG"
{ printf 'BUILD=%s SUM=%s JOBS=%s\n' "$BUILD" "$SUM" "$JOBS"; cat <<'REMOTE'
main() {
set -euo pipefail
cd ~
[[ "$(sha256sum < .simplesketch_src.tgz | cut -d' ' -f1)" == "$SUM" ]] || { echo "HATA: kopya bozuk" >&2; exit 3; }
R=~/simplesketch_remote; mkdir -p "$R/src"; rm -rf "$R/new"; mkdir "$R/new"
tar xzf .simplesketch_src.tgz -C "$R/new"
# Yalnız İÇERİĞİ değişen dosya yenilenir, saati uzaktaki saat olur: iki makinenin saat farkı make'i yanıltıp eski nesne
# dosyasını (= sahte temiz sonuç) bırakamaz. Kaynakta artık olmayan dosyalar silinir (.obj kalır → artımlı derleme).
(cd "$R/new"; find . -type f -print0) | while IFS= read -r -d '' f; do
    cmp -s "$R/new/$f" "$R/src/$f" || { mkdir -p "$R/src/$(dirname "$f")"; cat "$R/new/$f" > "$R/src/$f"; }
done
(cd "$R/src"; find . -path '*/.obj' -prune -o -type f ! -name 'test_solver' ! -name 'test_solver_asan' -print0) |
    while IFS= read -r -d '' f; do [[ -e "$R/new/$f" ]] || rm -f "$R/src/$f"; done
rm -rf "$R/new"
N="$JOBS"
cd "$R/src/tests/solver_test"
command -v g++ >/dev/null && command -v make >/dev/null || { echo "HATA: uzakta g++ / make yok (sudo apt install g++ make)" >&2; exit 4; }
BIN=./test_solver; [[ "$BUILD" == asan ]] && BIN=./test_solver_asan
t0=$SECONDS; make -s -j"$N" BUILD="$BUILD" > ~/simplesketch_remote/build.log 2>&1 || { tail -40 ~/simplesketch_remote/build.log; echo "DERLEME HATASI"; exit 5; }
t1=$SECONDS; rc=0; SHARDS="$N" bash ./run_shards.sh "$BIN" > ~/simplesketch_remote/run.log 2>&1 || rc=$?
cat ~/simplesketch_remote/run.log
if grep -aqE 'AddressSanitizer|LeakSanitizer|runtime error' ~/simplesketch_remote/run.log; then echo "SANITIZER HATASI"; [[ $rc -ne 0 ]] || rc=6; fi
echo "Uzak koşu ($BUILD, $N süreç): derleme $((t1 - t0)) sn, test $((SECONDS - t1)) sn, çıkış $rc"
exit $rc
}
main </dev/null
REMOTE
} | ssh "$HOST" "wsl -d $DISTRO --cd ~ -- bash -s"
