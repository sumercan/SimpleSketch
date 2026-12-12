#!/usr/bin/env bash
# Açık kaynak (GitHub) sürümünü üretir ya da günceller. Kaynak HER ZAMAN bu
# (özel) repodaki HEAD'dir; yerel geliştirme notları çıkarılır. Özel repo ve
# geçmişi HİÇ değişmez. GitHub'a itmez: itmeyi kullanıcı kendisi yapar.
#
# İlk kurulum (hedef yok ya da boş) — tek commit'lik yeni repo:
#   tools/export_public.sh <hedef_dizin> "<Ad Soyad>" <e-posta>
#   (e-posta olarak GitHub noreply adresi: ID+kullanici@users.noreply.github.com)
#
# Güncelleme (hedef zaten açık repo) — mevcut geçmişe YENİ commit ekler:
#   tools/export_public.sh <hedef_dizin> -m "<commit mesajı>"
#   Yazar adı/e-postası açık reponun son commit'inden alınır. Değişiklik
#   yoksa commit atılmaz. Silinen/taşınan dosyalar açık repoda da silinir.
set -euo pipefail

usage() {
    echo "kullanım: $0 <hedef_dizin> \"<Ad Soyad>\" <e-posta>     # ilk kurulum" >&2
    echo "          $0 <hedef_dizin> -m \"<commit mesajı>\"        # güncelleme" >&2
    exit 2
}
[ $# -eq 3 ] || usage
dest=$1
root=$(git -C "$(dirname "$0")" rev-parse --show-toplevel)

if [ "$2" = "-m" ]; then
    mode=update msg=$3
    [ -n "$msg" ] || usage
    if [ ! -d "$dest/.git" ]; then
        echo "HATA: $dest bir git reposu değil; ilk kurulum için ad ve e-posta ver." >&2
        exit 1
    fi
    name=$(git -C "$dest" log -1 --format=%an)
    email=$(git -C "$dest" log -1 --format=%ae)
    if [ -n "$(git -C "$dest" status --porcelain)" ]; then
        echo "HATA: açık repoda ($dest) commit edilmemiş değişiklik var." >&2
        exit 1
    fi
else
    mode=init name=$2 email=$3 msg="Simple Sketch: ilk açık kaynak sürüm (GPL-3.0)"
    if [ -e "$dest" ] && [ -n "$(ls -A "$dest")" ]; then
        echo "HATA: $dest boş değil (güncelleme için: $0 $dest -m \"mesaj\")." >&2
        exit 1
    fi
fi

if [ -n "$(git -C "$root" status --porcelain)" ]; then
    echo "HATA: özel repoda çalışma ağacı temiz değil; önce commit et (dışa aktarım HEAD'den yapılır)." >&2
    exit 1
fi

# Açık repoya GİRMEYENLER (kullanıcı kararı 2026-12-11): oturum günlükleri ve
# yapay zekâ çalışma notları.
exclude=(
    'CONTEXT.md'
    'docs/history/'
    'tools/split_context.py'
)

# Hata olursa hedefi eski hâline döndür (ilk kurulumda tamamen sil).
rollback() {
    if [ "$mode" = init ]; then
        rm -rf "${dest:?}"
    else
        git -C "$dest" reset -q --hard HEAD
        git -C "$dest" clean -q -fd   # -x YOK: yerel derleme çıktılarına dokunma
    fi
}

mkdir -p "$dest"
if [ "$mode" = init ]; then
    git -C "$dest" init -q -b main
else
    # İzli dosyaların hepsini kaldır; HEAD'den yeniden yazılınca silinenler
    # silinmiş olarak kalır. Yok sayılan dosyalar (derleme çıktısı) durur.
    git -C "$dest" ls-files -z | (cd "$dest" && xargs -0 -r rm -f)
fi
git -C "$root" archive --format=tar HEAD | tar -x -C "$dest"
for e in "${exclude[@]}"; do rm -rf "${dest:?}/$e"; done
git -C "$dest" add -A

# Kişisel veri bekçisi: commit'e girecek dosyalarda geliştiricinin ev dizini
# ya da git e-postası varsa DUR. (Kalıplar çalışma anında üretilir; bu betikte
# kişisel değer yazılı değildir.)
patterns=(-e "$HOME")
own_email=$(git -C "$root" config user.email || true)
[ -n "$own_email" ] && patterns+=(-e "$own_email")
if git -C "$dest" grep --cached -lIF "${patterns[@]}" -- . ':!app/src/main/cpp/external'; then
    echo "HATA: yukarıdaki dosyalarda kişisel yol/e-posta var; dışa aktarım iptal." >&2
    rollback
    exit 1
fi

if [ "$mode" = update ] && git -C "$dest" diff --cached --quiet; then
    echo "Değişiklik yok: açık repo özel HEAD ile zaten aynı, commit atılmadı."
    exit 0
fi

if [ "$mode" = update ]; then
    echo "Açık repoya girecek değişiklikler:"
    git -C "$dest" diff --cached --stat | tail -15
fi
git -C "$dest" -c user.name="$name" -c user.email="$email" commit -q -m "$msg"
echo "Hazır: $dest — $(git -C "$dest" log -1 --format='%h %s')"
if [ "$mode" = init ]; then
    echo "Sonra: GitHub'da BOŞ depo aç (SHA-1, README/lisans ekleme), kendi terminalinde:"
    echo "  git -C $dest remote add origin https://github.com/<kullanici>/<depo>.git"
    echo "  git -C $dest push -u origin main"
else
    echo "GitHub'a göndermek için (kendi terminalinde): git -C $dest push"
fi
