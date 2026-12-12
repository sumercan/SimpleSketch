#!/usr/bin/env python3
"""Google Play mağaza görsellerini üretir (2026-12-12).

  python3 tools/play_graphics.py

Çıktı (fastlane düzeni; Play Console'a elle yüklenir, F-Droid de aynı yerden okur):
  fastlane/metadata/android/<dil>/images/icon.png            512×512, uygulama simgesi
  fastlane/metadata/android/<dil>/images/featureGraphic.png  1024×500, tanıtım görseli

Simge, res/drawable/ic_launcher_{background,foreground}.xml vektörlerinin aynısıdır (108 birimlik
tuvalin ortadaki 72 birimi = uyarlanabilir simgenin görünen alanı; köşe maskesini Play uygular).
Her şey 4 kat büyük çizilip küçültülür (kenar yumuşatma).
"""
import math
import os
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "fastlane", "metadata", "android")
SS = 4  # süper örnekleme

BG0, BG1 = (0x0C, 0x16, 0x1E), (0x16, 0x32, 0x3F)
GRID = (0x1F, 0x4A, 0x5C)
ACCENT = (0x4D, 0xD0, 0xE1)
GRIP = (0xFF, 0xC4, 0x6B)
TEXT = (0xE6, 0xF1, 0xF5)
MUTED = (0x8F, 0xB3, 0xC0)
GREEN = (0x66, 0xD9, 0x8C)

FONT_BOLD = "/usr/share/fonts/truetype/noto/NotoSans-Bold.ttf"
FONT_REG = "/usr/share/fonts/truetype/noto/NotoSans-Regular.ttf"


def gradient(w, h):
    """Sol üstten sağ alta doğrusal geçiş (ic_launcher_background ile aynı yön)."""
    im = Image.new("RGB", (w, h))
    px = im.load()
    d = w + h
    for y in range(h):
        for x in range(w):
            t = (x + y) / d
            px[x, y] = tuple(round(a + (b - a) * t) for a, b in zip(BG0, BG1))
    return im


def polyline(dr, pts, color, width):
    """Yuvarlak uçlu ve birleşimli kalın çizgi: yol boyunca sık aralıkla daire basılır
    (PIL'in joint="curve" çizgisi sık noktalı yayda kenarı tırtıklı bırakıyordu)."""
    r = width / 2
    step = max(1.0, r / 6)
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        n = max(1, int(math.hypot(x1 - x0, y1 - y0) / step))
        for i in range(n + 1):
            x, y = x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n
            dr.ellipse((x - r, y - r, x + r, y + r), fill=color)


def arc_pts(cx, cy, r, a0, a1, n=48):
    return [(cx + r * math.cos(math.radians(a0 + (a1 - a0) * i / n)),
             cy + r * math.sin(math.radians(a0 + (a1 - a0) * i / n))) for i in range(n + 1)]


def dot(dr, x, y, r, color):
    dr.ellipse((x - r, y - r, x + r, y + r), fill=color)


def draw_logo(dr, ox, oy, s):
    """Simge ön yüzü: 108 birimlik tuvalde (ox, oy) köşesine s ölçeğiyle."""
    P = lambda x, y: (ox + x * s, oy + y * s)
    pts = [P(34, 76), P(34, 52)] + [P(x, y) for x, y in arc_pts(52, 52, 18, 180, 270)] + [P(76, 34)]
    polyline(dr, pts, ACCENT, 8.5 * s)
    for x, y in ((34, 76), (76, 34)):
        dot(dr, *P(x, y), 5.5 * s, GRIP)


def icon():
    N = 512 * SS
    s = N / 72.0              # 72 birimlik görünen alan → N piksel
    ox = oy = -18 * s         # 108'lik tuvalin (18,18) köşesi görüntünün (0,0)'ına
    im = gradient(N, N)
    dr = ImageDraw.Draw(im)
    for k in range(0, 109, 18):
        dr.line([(ox + k * s, 0), (ox + k * s, N)], fill=GRID, width=round(0.9 * s))
        dr.line([(0, oy + k * s), (N, oy + k * s)], fill=GRID, width=round(0.9 * s))
    draw_logo(dr, ox, oy, s)
    return im.resize((512, 512), Image.LANCZOS)


def feature(lang):
    W, H = 1024 * SS, 500 * SS
    im = gradient(W, H)
    dr = ImageDraw.Draw(im)
    g = 32 * SS                                    # ızgara adımı
    for x in range(0, W + 1, g):
        dr.line([(x, 0), (x, H)], fill=GRID, width=SS)
    for y in range(0, H + 1, g):
        dr.line([(0, y), (W, y)], fill=GRID, width=SS)

    # Sol: simge karosu + ad + alt başlık
    tile = 132 * SS
    tx, ty = 64 * SS, 120 * SS
    dr.rounded_rectangle((tx, ty, tx + tile, ty + tile), radius=30 * SS, fill=BG0, outline=GRID, width=2 * SS)
    s = tile / 72.0
    draw_logo(dr, tx - 18 * s, ty - 18 * s, s)
    f_title = ImageFont.truetype(FONT_BOLD, 64 * SS)
    f_sub = ImageFont.truetype(FONT_REG, 27 * SS)
    f_dim = ImageFont.truetype(FONT_REG, 19 * SS)
    dr.text((64 * SS, 290 * SS), "Simple Sketch", font=f_title, fill=TEXT)
    sub = {"en-US": ("Parametric 2D CAD", "Constraints · DXF · 0.001 mm"),
           "tr-TR": ("Parametrik 2D CAD", "Kısıtlar · DXF · 0,001 mm")}[lang]
    dr.text((66 * SS, 378 * SS), sub[0], font=f_sub, fill=ACCENT)
    dr.text((66 * SS, 416 * SS), sub[1], font=f_sub, fill=MUTED)

    # Sağ: tamamen kısıtlı (yeşil) bir bağlantı plakası, iki delik, ölçüler. Ölçek 4 px/mm (×SS) ve etiketler
    # geometriyle TUTARLI: merkezler arası 240 px = 60 mm, delik r 32 px = R8, dış yay 80 px = R20.
    lw = 4.5 * SS
    cx1, cx2, cy, R = 640 * SS, 880 * SS, 250 * SS, 80 * SS
    top = arc_pts(cx2, cy, R, -90, 90) + arc_pts(cx1, cy, R, 90, 270)
    polyline(dr, top + [top[0]], GREEN, lw)
    for cx in (cx1, cx2):
        r = 32 * SS
        dr.ellipse((cx - r, cy - r, cx + r, cy + r), outline=GREEN, width=round(lw))
        dot(dr, cx, cy, 6 * SS, GRIP)
    # Mesafe ölçüsü (merkezler arası), plakanın altında
    yd = cy + R + 50 * SS
    dim = ACCENT
    for cx in (cx1, cx2):
        dr.line([(cx, cy + 40 * SS), (cx, yd + 12 * SS)], fill=dim, width=2 * SS)
    dr.line([(cx1, yd), (cx2, yd)], fill=dim, width=2 * SS)
    a = 14 * SS
    dr.polygon([(cx1, yd), (cx1 + a, yd - a / 2.6), (cx1 + a, yd + a / 2.6)], fill=dim)
    dr.polygon([(cx2, yd), (cx2 - a, yd - a / 2.6), (cx2 - a, yd + a / 2.6)], fill=dim)
    label = "60.000" if lang == "en-US" else "60,000"
    tw = dr.textlength(label, font=f_dim)
    dr.rectangle(((cx1 + cx2) / 2 - tw / 2 - 8 * SS, yd - 14 * SS, (cx1 + cx2) / 2 + tw / 2 + 8 * SS, yd + 14 * SS),
                 fill=BG1)
    dr.text(((cx1 + cx2) / 2 - tw / 2, yd - 13 * SS), label, font=f_dim, fill=TEXT)
    # Yarıçap ölçüsü (sağ delik)
    ang = math.radians(-40)
    r = 32 * SS
    p0 = (cx2 + r * math.cos(ang), cy + r * math.sin(ang))
    p1 = (cx2 + (R + 46 * SS) * math.cos(ang), cy + (R + 46 * SS) * math.sin(ang))
    dr.line([p0, p1], fill=dim, width=2 * SS)
    ux, uy = math.cos(ang), math.sin(ang)
    vx, vy = -uy, ux
    dr.polygon([p0, (p0[0] + a * ux + a / 2.6 * vx, p0[1] + a * uy + a / 2.6 * vy),
                (p0[0] + a * ux - a / 2.6 * vx, p0[1] + a * uy - a / 2.6 * vy)], fill=dim)
    dr.text((p1[0] + 6 * SS, p1[1] - 26 * SS), "R8", font=f_dim, fill=TEXT)
    return im.resize((1024, 500), Image.LANCZOS)


def main():
    ic = icon()
    for lang in ("en-US", "tr-TR"):
        d = os.path.join(OUT, lang, "images")
        os.makedirs(d, exist_ok=True)
        ic.save(os.path.join(d, "icon.png"), optimize=True)
        feature(lang).save(os.path.join(d, "featureGraphic.png"), optimize=True)
        print("yazıldı:", d)


if __name__ == "__main__":
    main()
