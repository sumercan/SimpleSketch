#!/usr/bin/env python3
"""Kapsam raporu: tests/solver_test/.obj/cov altındaki .gcda dosyalarından uygulama
kaynaklarının (app/src/main/cpp) satır / dal / fonksiyon kapsamını çıkarır.
Kullanım: tools/coverage.sh (derler, koşturur, bunu çağırır).
Başlıklar birden çok çeviri biriminde görünür; satır sayıları toplanır, fonksiyonlar adla birleştirilir."""
import json, os, subprocess, sys
from collections import defaultdict

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TEST = os.path.join(ROOT, "tests/solver_test")
OBJ = os.path.join(TEST, ".obj/cov/app")
CPP = "app/src/main/cpp/"

lines = defaultdict(lambda: defaultdict(int))          # file -> line -> count
branches = defaultdict(lambda: defaultdict(lambda: [0, 0]))  # file -> line -> [taken, total]
funcs = defaultdict(dict)                              # file -> name -> (start, end, count)

gcdas = [os.path.join(d, f) for d, _, fs in os.walk(OBJ) for f in fs if f.endswith(".gcda")]
for g in gcdas:
    out = subprocess.run(["gcov", "--json-format", "--stdout", "-b", g], cwd=TEST,
                         capture_output=True, text=True).stdout
    for chunk in out.splitlines():
        if not chunk.strip():
            continue
        d = json.loads(chunk)
        for f in d["files"]:
            path = os.path.normpath(os.path.join(TEST, f["file"]))
            rel = os.path.relpath(path, ROOT)
            if not rel.startswith(CPP) or "/external/" in rel:
                continue
            rel = rel[len(CPP):]
            for ln in f["lines"]:
                n = ln["line_number"]
                lines[rel][n] += ln["count"]
                br = [x for x in ln.get("branches", []) if not x.get("throw")]  # istisna dalları sayılmaz
                if br:
                    b = branches[rel][n]
                    b[1] = max(b[1], len(br))
                    b[0] = max(b[0], sum(1 for x in br if x["count"] > 0))
            for fn in f["functions"]:
                name = fn["demangled_name"]
                prev = funcs[rel].get(name)
                cnt = fn["execution_count"] + (prev[2] if prev else 0)
                funcs[rel][name] = (fn["start_line"], fn["end_line"], cnt)

def ranges(nums):
    out, s, p = [], None, None
    for n in sorted(nums):
        if s is None:
            s = p = n
        elif n == p + 1:
            p = n
        else:
            out.append((s, p)); s = p = n
    if s is not None:
        out.append((s, p))
    return out

rows = []
for f in sorted(lines):
    L = lines[f]
    lt, lc = len(L), sum(1 for c in L.values() if c > 0)
    bt = sum(b[1] for b in branches[f].values())
    bc = sum(b[0] for b in branches[f].values())
    F = funcs[f]
    ft, fc = len(F), sum(1 for v in F.values() if v[2] > 0)
    rows.append((f, lt, lc, bt, bc, ft, fc))

pct = lambda a, b: (100.0 * a / b) if b else 100.0
T = [sum(r[i] for r in rows) for i in range(1, 7)]
print("# Kapsam raporu (solver_test paketi)\n")
print(f"Toplam: satır %{pct(T[1], T[0]):.1f} ({T[1]}/{T[0]}) · dal %{pct(T[3], T[2]):.1f} ({T[3]}/{T[2]}) · "
      f"fonksiyon %{pct(T[5], T[4]):.1f} ({T[5]}/{T[4]})\n")
print("## Dosya bazında (satır kapsamına göre artan)\n")
print("| Dosya | Satır % | Kapsanmayan satır | Dal % | Fonk. % | Hiç çağrılmayan fonk. |")
print("|---|---:|---:|---:|---:|---:|")
for f, lt, lc, bt, bc, ft, fc in sorted(rows, key=lambda r: pct(r[2], r[1])):
    print(f"| {f} | {pct(lc, lt):.1f} | {lt - lc} | {pct(bc, bt):.1f} | {pct(fc, ft):.1f} | {ft - fc} |")

print("\n## Hiç çağrılmayan fonksiyonlar\n")
for f in sorted(funcs):
    dead = sorted((v[0], v[1], n) for n, v in funcs[f].items() if v[2] == 0)
    if dead:
        print(f"### {f}")
        for s, e, n in dead:
            print(f"- `{n}` ({f}:{s}, {e - s + 1} satır)")
        print()

print("## Kapsanmayan satır blokları (≥ 4 satır, kod dosyaları)\n")
for f in sorted(lines):
    unc = [n for n, c in lines[f].items() if c == 0]
    big = [(s, e) for s, e in ranges(unc) if e - s + 1 >= 4]
    if big:
        print(f"- **{f}**: " + ", ".join(f"{s}-{e}" for s, e in big))
