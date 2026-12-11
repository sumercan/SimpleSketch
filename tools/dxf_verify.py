#!/usr/bin/env python3
"""DXF dışa aktarmasını BAĞIMSIZ bir okuyucuyla (ezdxf) doğrular (2026-11-29).

Kullanım:
  1) Örnekleri üret:  cd tests/solver_test && SS_DXF_DUMP_DIR=<dizin> ./test_solver --only test_dxf_dump_for_external_reader
     (<ad>.dxf = uygulamanın dışa aktardığı, <ad>.json = uygulamanın bildiği gerçek geometri)
  2) Doğrula:        PYTHONPATH=<ezdxf kurulu dizin> python3 tools/dxf_verify.py <dizin>

Denetlenen: ezdxf onarım modunda okuma + audit (hata / onarım listesi), DXF sürümü (AC1009 = R12), varlık sayıları,
çizgi / daire / nokta koordinatları BİT BİT (%.17g gidiş-dönüş), yay orta noktası ve süpürmesi (CW çizilen yay tümleyenine
dönmemeli), elips çokluçizgisi: kapalı, köşeler elips üstünde, kiriş hatası ≤ chordTol; ezdxf'in kapsayan kutusu.
Çıkış kodu: 0 hepsi geçti, 1 en az bir hata.
"""
import json
import math
import sys
from pathlib import Path

import ezdxf
from ezdxf import recover, bbox

fails = 0


def check(ok, msg):
    global fails
    print(("  [OK]   " if ok else "  [HATA] ") + msg)
    if not ok:
        fails += 1


def take(pool, pred):
    """pool'dan pred'i sağlayan ilk öğeyi çıkarır (eşleştirme sırası önemsiz)."""
    for i, e in enumerate(pool):
        if pred(e):
            return pool.pop(i)
    return None


def arc_mid_and_sweep(start_deg, end_deg):
    sweep = math.radians((end_deg - start_deg) % 360.0)
    mid = math.radians(start_deg) + sweep / 2
    return mid, sweep


def verify(dxf_path: Path, json_path: Path):
    print(f"== {dxf_path.name}")
    exp = json.loads(json_path.read_text())
    doc, auditor = recover.readfile(str(dxf_path))
    errs = [str(e.message) for e in auditor.errors]
    fixes = [str(f.message) for f in auditor.fixes]
    print(f"  ezdxf {ezdxf.__version__}: sürüm {doc.dxfversion}, audit hata {len(errs)}, onarım {len(fixes)}")
    for m in errs[:10]:
        print("    audit hata:", m)
    for m in fixes[:10]:
        print("    audit onarım:", m)
    check(doc.dxfversion == "AC1009", f"DXF sürümü R12 (AC1009): {doc.dxfversion}")
    check(not errs, "audit: düzeltilemeyen hata yok")

    msp = doc.modelspace()
    got = {"LINE": [], "ARC": [], "CIRCLE": [], "POINT": [], "POLYLINE": []}
    other = []
    for e in msp:
        (got[e.dxftype()] if e.dxftype() in got else other).append(e)
    check(not other, f"beklenmeyen varlık yok ({[e.dxftype() for e in other][:5]})")
    want = {}
    for s in exp["shapes"]:
        want.setdefault(s["t"], []).append(s)
    for t, dxf_t in (("LINE", "LINE"), ("ARC", "ARC"), ("CIRCLE", "CIRCLE"), ("POINT", "POINT"), ("ELLIPSE", "POLYLINE")):
        check(len(want.get(t, [])) == len(got[dxf_t]), f"{t}: beklenen {len(want.get(t, []))}, okunan {len(got[dxf_t])} {dxf_t}")

    # Çizgi / daire / nokta: bit bit (yazılan %.17g, okunan double → aynı sayı)
    pool = list(got["LINE"])
    for s in want.get("LINE", []):
        e = take(pool, lambda e: (e.dxf.start.x, e.dxf.start.y, e.dxf.end.x, e.dxf.end.y) == (s["x1"], s["y1"], s["x2"], s["y2"]))
        check(e is not None, f"LINE ({s['x1']:.6g},{s['y1']:.6g})-({s['x2']:.6g},{s['y2']:.6g}) bit bit")
    pool = list(got["CIRCLE"])
    for s in want.get("CIRCLE", []):
        e = take(pool, lambda e: (e.dxf.center.x, e.dxf.center.y, e.dxf.radius) == (s["cx"], s["cy"], s["r"]))
        check(e is not None, f"CIRCLE ({s['cx']:.6g},{s['cy']:.6g}) r {s['r']:.6g} bit bit")
    pool = list(got["POINT"])
    for s in want.get("POINT", []):
        e = take(pool, lambda e: (e.dxf.location.x, e.dxf.location.y) == (s["x"], s["y"]))
        check(e is not None, f"POINT ({s['x']:.6g},{s['y']:.6g}) bit bit")

    # Yay: merkez/yarıçap bit bit; orta nokta ve süpürme (CCW, derece) gerçek yayla aynı
    pool = list(got["ARC"])
    for s in want.get("ARC", []):
        sw = abs(s["sweep"])
        mid_true = s["start"] + s["sweep"] / 2
        def match(e):
            if (e.dxf.center.x, e.dxf.center.y, e.dxf.radius) != (s["cx"], s["cy"], s["r"]):
                return False
            mid, sweep = arc_mid_and_sweep(e.dxf.start_angle, e.dxf.end_angle)
            dm = math.hypot(math.cos(mid) - math.cos(mid_true), math.sin(mid) - math.sin(mid_true))
            return dm < 1e-12 and abs(sweep - sw) < 1e-12
        e = take(pool, match)
        check(e is not None, f"ARC ({s['cx']:.6g},{s['cy']:.6g}) r {s['r']:.6g} süpürme {math.degrees(sw):.4f}° (orta nokta + süpürme)")
        if e is not None:   # uç noktaları ezdxf'in kendi hesabıyla
            a0 = s["start"] if s["sweep"] >= 0 else s["start"] + s["sweep"]
            ends = [(s["cx"] + s["r"] * math.cos(a), s["cy"] + s["r"] * math.sin(a)) for a in (a0, a0 + sw)]
            sp, ep = e.start_point, e.end_point
            d = max(math.hypot(sp.x - ends[0][0], sp.y - ends[0][1]), math.hypot(ep.x - ends[1][0], ep.y - ends[1][1]))
            check(d < 1e-9 * max(1.0, s["r"], abs(s["cx"]), abs(s["cy"])), f"  ARC uçları ezdxf hesabıyla örtüşüyor (fark {d:.2e})")

    # Elips → kapalı POLYLINE
    pool = list(got["POLYLINE"])
    tol = exp["chordTol"]
    for s in want.get("ELLIPSE", []):
        cx, cy, rx, ry = s["cx"], s["cy"], s["rx"], s["ry"]
        e = take(pool, lambda e: True)
        if e is None:
            check(False, "ELLIPSE: çokluçizgi yok")
            continue
        pts = [(v.dxf.location.x, v.dxf.location.y) for v in e.vertices]
        check(e.is_closed, f"ELLIPSE ({cx:.6g},{cy:.6g}) {rx:.6g}×{ry:.6g}: kapalı çokluçizgi, {len(pts)} köşe")
        on = max(abs(math.hypot((x - cx) / rx, (y - cy) / ry) - 1.0) * min(rx, ry) for x, y in pts)
        check(on < 1e-9, f"  köşeler elips üstünde (en büyük sapma ≈ {on:.2e})")
        worst = 0.0
        for i in range(len(pts)):
            (px, py), (qx, qy) = pts[i], pts[(i + 1) % len(pts)]
            tp = math.atan2((py - cy) / ry, (px - cx) / rx)
            tq = math.atan2((qy - cy) / ry, (qx - cx) / rx)
            if tq < tp:
                tq += 2 * math.pi
            for k in range(1, 16):
                f = k / 16
                t = tp + (tq - tp) * f
                ex, ey = cx + rx * math.cos(t), cy + ry * math.sin(t)
                worst = max(worst, math.hypot(ex - (px + (qx - px) * f), ey - (py + (qy - py) * f)))
        check(worst <= tol, f"  kiriş hatası {worst:.3e} ≤ {tol:g}")

    # ezdxf'in kendi kapsayan kutusu, beklenen geometriden hesaplananla
    box = bbox.extents(msp)
    xs, ys = [], []
    for s in exp["shapes"]:
        t = s["t"]
        if t == "LINE":
            xs += [s["x1"], s["x2"]]; ys += [s["y1"], s["y2"]]
        elif t == "POINT":
            xs.append(s["x"]); ys.append(s["y"])
        elif t == "CIRCLE":
            xs += [s["cx"] - s["r"], s["cx"] + s["r"]]; ys += [s["cy"] - s["r"], s["cy"] + s["r"]]
        elif t == "ELLIPSE":
            xs += [s["cx"] - s["rx"], s["cx"] + s["rx"]]; ys += [s["cy"] - s["ry"], s["cy"] + s["ry"]]
        elif t == "ARC":
            a0 = s["start"] if s["sweep"] >= 0 else s["start"] + s["sweep"]
            n = 2000
            for k in range(n + 1):
                a = a0 + abs(s["sweep"]) * k / n
                xs.append(s["cx"] + s["r"] * math.cos(a)); ys.append(s["cy"] + s["r"] * math.sin(a))
    if xs:
        d = max(abs(box.extmin.x - min(xs)), abs(box.extmin.y - min(ys)), abs(box.extmax.x - max(xs)), abs(box.extmax.y - max(ys)))
        span = max(max(xs) - min(xs), max(ys) - min(ys), 1.0)
        check(d < 1e-3 * span, f"kapsayan kutu ezdxf ile örtüşüyor (fark {d:.2e}; yay örneklemesi payı)")


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    d = Path(sys.argv[1])
    files = sorted(d.glob("*.dxf"))
    if not files:
        print("DXF yok:", d)
        return 2
    for f in files:
        verify(f, f.with_suffix(".json"))
    print(f"\nSONUÇ: {'HEPSİ GEÇTİ' if fails == 0 else str(fails) + ' HATA'} ({len(files)} dosya)")
    return 0 if fails == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
