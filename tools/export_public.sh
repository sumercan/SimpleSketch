#!/usr/bin/env bash
# Açık kaynak (GitHub) sürümünü üretir: HEAD'deki izli dosyalardan, yalnız
# yerel geliştirme notları çıkarılarak TEK commit'lik yeni bir repo kurar.
# Yerel repo ve geçmişi HİÇ değişmez.
#
#   tools/export_public.sh <hedef_dizin> "<Ad Soyad>" <e-posta>
#
# E-posta olarak GitHub'ın noreply adresi önerilir
# (ID+kullanici@users.noreply.github.com). Hedef dizin boş ya da yok olmalı.
set -euo pipefail

if [ $# -ne 3 ]; then
    echo "kullanım: $0 <hedef_dizin> \"<Ad Soyad>\" <e-posta>" >&2
    exit 2
fi
dest=$1 name=$2 email=$3
root=$(git -C "$(dirname "$0")" rev-parse --show-toplevel)

if [ -n "$(git -C "$root" status --porcelain)" ]; then
    echo "HATA: çalışma ağacı temiz değil; önce commit et (dışa aktarım HEAD'den yapılır)." >&2
    exit 1
fi
if [ -e "$dest" ] && [ -n "$(ls -A "$dest")" ]; then
    echo "HATA: $dest boş değil." >&2
    exit 1
fi

# Açık repoya GİRMEYENLER (kullanıcı kararı 2026-12-11): oturum günlükleri ve
# yapay zekâ çalışma notları.
exclude=(
    'CONTEXT.md'
    'docs/history/'
    'tools/split_context.py'
)

mkdir -p "$dest"
git -C "$root" archive --format=tar HEAD | tar -x -C "$dest"
for e in "${exclude[@]}"; do rm -rf "${dest:?}/$e"; done

# Kişisel veri bekçisi: geliştiricinin ev dizini ya da git e-postası kaldıysa DUR.
# (Kalıplar çalışma anında üretilir; bu betikte kişisel değer yazılı değildir.)
patterns=(-e "$HOME")
own_email=$(git -C "$root" config user.email || true)
[ -n "$own_email" ] && patterns+=(-e "$own_email")
if grep -rIlF "${patterns[@]}" "$dest" --exclude-dir=external; then
    echo "HATA: yukarıdaki dosyalarda kişisel yol/e-posta var; dışa aktarım iptal." >&2
    rm -rf "${dest:?}"
    exit 1
fi

git -C "$dest" init -q -b main
git -C "$dest" add -A
git -C "$dest" -c user.name="$name" -c user.email="$email" \
    commit -q -m "Simple Sketch: ilk açık kaynak sürüm (GPL-3.0)"
echo "Hazır: $dest ($(git -C "$dest" ls-files | wc -l) dosya, $(du -sh "$dest/.git" | cut -f1) .git)"
