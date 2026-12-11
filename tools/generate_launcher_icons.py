from PIL import Image, ImageDraw
import math, os

RES = "app/src/main/res"
SS = 1024  # supersample canvas

ACCENT = (77, 208, 225, 255)
GRIP   = (255, 196, 107, 255)
GRID   = (31, 74, 92, 255)
C0 = (12, 22, 30)
C1 = (22, 50, 63)

def u(v):  # 108-unit -> supersampled px
    return v * SS / 108.0

def gradient_bg():
    img = Image.new("RGB", (SS, SS))
    px = img.load()
    for y in range(SS):
        for x in range(SS):
            t = (x + y) / (2.0 * (SS - 1))
            px[x, y] = (int(C0[0] + (C1[0]-C0[0])*t),
                        int(C0[1] + (C1[1]-C0[1])*t),
                        int(C0[2] + (C1[2]-C0[2])*t))
    return img.convert("RGBA")

def draw_grid(d):
    w = max(1, int(u(0.9)))
    for i in range(1, 6):
        p = u(i * 18)
        d.line([(p, 0), (p, SS)], fill=GRID, width=w)
        d.line([(0, p), (SS, p)], fill=GRID, width=w)

def glyph_points(scale=1.0):
    """M34,76 L34,52  arc(c=52,52 r=18, 180deg->270deg)  L76,34"""
    pts = [(34, 76), (34, 52)]
    for k in range(0, 46):
        a = math.radians(180 + k * 2)
        pts.append((52 + 18*math.cos(a), 52 + 18*math.sin(a)))
    pts.append((76, 34))
    cx = cy = 54.0
    return [(cx + (x-cx)*scale, cy + (y-cy)*scale) for x, y in pts]

def stroke_path(d, pts_px, width, color):
    """PIL'in joint='curve' cikisi yay uzerinde tirtikli; bunun yerine yol boyunca
    daire damgalayarak (firca) puruzsuz yuvarlak uc/birlesim elde ediyoruz."""
    r = width / 2.0
    dense = []
    for i in range(len(pts_px) - 1):
        x0, y0 = pts_px[i]; x1, y1 = pts_px[i+1]
        seg = math.hypot(x1-x0, y1-y0)
        n = max(1, int(seg / 1.5))
        for k in range(n):
            t = k / n
            dense.append((x0 + (x1-x0)*t, y0 + (y1-y0)*t))
    dense.append(pts_px[-1])
    for x, y in dense:
        d.ellipse([x-r, y-r, x+r, y+r], fill=color)

def draw_glyph(d, scale=1.0):
    pts = [(u(x), u(y)) for x, y in glyph_points(scale)]
    stroke_path(d, pts, u(8.5 * scale), ACCENT)
    gr = u(5.5 * scale)
    for cx, cy in (pts[0], pts[-1]):
        d.ellipse([cx-gr, cy-gr, cx+gr, cy+gr], fill=GRIP)

def make(round_icon: bool, scale=1.12):
    base = gradient_bg()
    d = ImageDraw.Draw(base)
    draw_grid(d)
    draw_glyph(d, scale)

    mask = Image.new("L", (SS, SS), 0)
    md = ImageDraw.Draw(mask)
    if round_icon:
        md.ellipse([0, 0, SS-1, SS-1], fill=255)
    else:
        md.rounded_rectangle([0, 0, SS-1, SS-1], radius=int(u(22)), fill=255)
    base.putalpha(mask)
    return base

DENSITIES = {"mdpi": 48, "hdpi": 72, "xhdpi": 96, "xxhdpi": 144, "xxxhdpi": 192}

for round_icon, name in ((False, "ic_launcher"), (True, "ic_launcher_round")):
    master = make(round_icon)
    for dens, px in DENSITIES.items():
        out = f"{RES}/mipmap-{dens}/{name}.webp"
        master.resize((px, px), Image.LANCZOS).save(out, "WEBP", lossless=True, quality=100)
        print("yazildi:", out)

# Play Store / tanitim icin 512px PNG
make(False).resize((512, 512), Image.LANCZOS).save("app/ic_launcher-playstore.png")
print("yazildi: app/ic_launcher-playstore.png")

# Acilis ekrani basligi icin blueprint izgara desegi (xxhdpi, 32dp adim)
TILE = 96
tile = Image.new("RGBA", (TILE, TILE), (0, 0, 0, 0))
td = ImageDraw.Draw(tile)
td.line([(0, 0), (TILE, 0)], fill=(120, 180, 200, 26), width=2)
td.line([(0, 0), (0, TILE)], fill=(120, 180, 200, 26), width=2)
os.makedirs(f"{RES}/drawable-xxhdpi", exist_ok=True)
tile.save(f"{RES}/drawable-xxhdpi/grid_tile.png")
print("yazildi: grid_tile.png")
