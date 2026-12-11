#!/usr/bin/env python3
"""tests/solver_test/main.cpp (tek dev dosya) -> test_common.h + test_<konu>.cpp + ince main.cpp (runner). Tek seferlik, deterministik.
Kullanım:  python3 tools/split_tests.py <kaynak main.cpp> <çıktı dizini> [--dry]
- Üst düzey BLOKLAR (yorum+tanım) brace-derinliğiyle ayrıştırılır (dize / yorum / ham dize farkında).
- Test blokları adlarına göre konuya atanır; yardımcı blok (struct / static işlev / sabit) kullanıcılarına göre konuya ya da test_common.h'ye gider.
- Davranış değişmez: aynı test işlevleri, RUN kayıtları konu dosyalarındaki register_<konu>() içinde.
"""
import re, sys, os, collections

SRC, OUT = sys.argv[1], sys.argv[2]
DRY = '--dry' in sys.argv
text = open(SRC, encoding='utf-8').read()
lines = text.split('\n')

# ---------------------------------------------------------------- tarayıcı: yorum / dize / ham dize -> boşluk
def scrub(t):
    out = []; i = 0; n = len(t)
    while i < n:
        c = t[i]
        if t.startswith('//', i):
            j = t.find('\n', i); j = n if j < 0 else j; out.append(' ' * (j - i)); i = j; continue
        if t.startswith('/*', i):
            j = t.find('*/', i + 2); j = n if j < 0 else j + 2
            out.append(re.sub(r'[^\n]', ' ', t[i:j])); i = j; continue
        m = re.match(r'(?:u8|u|U|L)?R"([^()\\\s]{0,16})\(', t[i:i + 40])
        if m and (i == 0 or not (t[i - 1].isalnum() or t[i - 1] == '_')):
            end = ')' + m.group(1) + '"'
            j = t.find(end, i + m.end()); j = n if j < 0 else j + len(end)
            out.append(re.sub(r'[^\n]', ' ', t[i:j])); i = j; continue
        if c == '"':
            j = i + 1
            while j < n and t[j] != '"':
                j += 2 if t[j] == '\\' else 1
            j = min(j + 1, n); out.append(re.sub(r'[^\n]', ' ', t[i:j])); i = j; continue
        if c == "'":
            j = i + 1
            while j < n and t[j] != "'" and t[j] != '\n':
                j += 2 if t[j] == '\\' else 1
            j = min(j + 1, n); out.append(re.sub(r'[^\n]', ' ', t[i:j])); i = j; continue
        out.append(c); i += 1
    return ''.join(out)

cl = scrub(text).split('\n')
assert len(cl) == len(lines)
N = len(lines)

# ---------------------------------------------------------------- bloklara ayır
def split_range(lo, hi):
    out = []; prev_end = lo - 1; i = lo
    while i < hi:
        s_ = cl[i].strip()
        if s_ == '':
            i += 1; continue
        start = prev_end + 1
        if s_.startswith('#'):
            d0 = re.match(r'#\s*(if|ifdef|ifndef)\b', s_)
            if d0:
                depth = 1; j = i + 1
                while j < hi and depth:
                    t2 = cl[j].strip()
                    if re.match(r'#\s*(if|ifdef|ifndef)\b', t2): depth += 1
                    elif re.match(r'#\s*endif\b', t2): depth -= 1
                    j += 1
                end = j - 1
            else:
                j = i
                while cl[j].rstrip().endswith('\\'): j += 1
                end = j
        else:
            depth = 0; j = i
            while True:
                depth += cl[j].count('{') - cl[j].count('}')
                e = cl[j].rstrip()
                if depth == 0 and (e.endswith(';') or e.endswith('}')):
                    break
                j += 1
                assert j < hi, f"blok kapanmadı: satır {i + 1}"
            end = j
        out.append(dict(start=start, end=end, first=i, text='\n'.join(lines[start:end + 1]), clean='\n'.join(cl[start:end + 1])))
        prev_end = end; i = end + 1
    return out, prev_end

blocks, prev_end = split_range(0, N)
trailing = lines[prev_end + 1:]
assert all(l.strip() == '' for l in trailing), trailing[:3]

# ---------------------------------------------------------------- tür / ad çıkar
def classify_block(b):
    c = b['clean'].strip('\n')
    code = '\n'.join(l for l in c.split('\n') if l.strip())
    b['names'] = set(); b['kind'] = 'other'
    first = next(l for l in c.split('\n') if l.strip())
    if first.lstrip().startswith('#'):
        b['kind'] = 'pp'; return
    mns = re.match(r'\s*namespace\s*(\w*)\s*\{\s*$', first)
    if mns:
        b['kind'] = 'ns'
        if mns.group(1): b['names'] = {mns.group(1)}
        else:   # isimsiz: iç tanımların adları
            fl = b['first']; inner, _ = split_range(fl + 1, b['end'])   # son '}' satırı hariç
            for ib in inner:
                classify_block(ib); b['names'] |= ib['names']
        return
    m = re.search(r'^\s*(?:static\s+)?void\s+(test_\w+)\s*\(', c, re.M)
    if m and re.match(r'^\s*static\s+void\s+test_', first):
        b['kind'] = 'test'; b['name'] = m.group(1); b['names'].add(m.group(1)); return
    m = re.match(r'\s*(?:struct|class|union|enum(?:\s+class)?)\s+(\w+)', first)
    if m and '(' not in first.split('{')[0]:
        b['kind'] = 'type'; b['names'].add(m.group(1)); return
    head = re.split(r'[{;]', c, maxsplit=1)[0]
    # değişken: '(' yok ya da '=' ( ... )'den önce
    eq = head.find('='); par = head.find('(')
    if par < 0 or (0 <= eq < par):
        b['kind'] = 'var'
        for mm in re.finditer(r'([A-Za-z_]\w*)\s*(?:\[[^\]]*\])?\s*(?:=|,|;|\{)', head + ';'):
            b['names'].add(mm.group(1))
        # tür sözcüklerini ele (static const char* const kX = ...): son kimlik '=' öncesi
        mm = re.search(r'([A-Za-z_]\w*)\s*(?:\[[^\]]*\])?\s*=', head)
        if mm: b['names'] = {mm.group(1)}
        mm2 = re.match(r'\s*using\s+(\w+)\s*=', head)
        if mm2: b['names'] = {mm2.group(1)}
        return
    mm = re.search(r'([A-Za-z_~]\w*)\s*\(', head)
    if mm:
        b['kind'] = 'func'; b['names'].add(mm.group(1))

for b in blocks: classify_block(b)

# ---------------------------------------------------------------- runner başlangıcı (struct RegisteredTest bloğu)
ridx = next(k for k, b in enumerate(blocks) if re.match(r'\s*struct RegisteredTest', b['clean'].strip('\n').split('\n')[-1] if False else next(l for l in b['clean'].split('\n') if l.strip())))
runner = blocks[ridx:]
mat = blocks[:ridx]
first_test = next(k for k, b in enumerate(mat) if b['kind'] == 'test')

# ---------------------------------------------------------------- test -> konu
TOPICS = [
    ('mechanisms',        r'four_bar|belt_pulley|planetary|slider_crank|eccentric_cam|scissor|symmetric_gripper|slotted_link|scotch_yoke|roller_follower|_linkage|theo_jansen|inversor|pantograph|trammel|rrr_|circular_guide|coalesce_guard'),
    ('draw_primitives',   r'^(rect_|polygon|ellipse|select_in_box|translate_selected)'),
    ('trim_extend',       r'trim|extend'),
    ('fillet_chamfer',    r'fillet|chamfer'),
    ('copy_tools',        r'offset|array|rotate|scale|copy_tools|mirror'),
    ('symmetry',          r'symmetr'),
    ('rail_profile',      r'rail_|inscribed'),
    ('part_drawings',     r'plate|flange|slot|disk|ratchet|rack_|cam_profile|dovetail|rocker|gasket|hex_cover|lens|tension_arm|arched|keyhole|lug_|wrench|bracket|two_arm|quarter|pcd|hexagon|v_block'),
    ('selection_snap',    r'hit_test|select|snap|grid|ortho|panel|construction|derived|promot|intersection|overlapping|nearest_grip|mode_loop|clear_'),
    ('dimensions_angles', r'angle|length|radius|distance|dimension|height|fully_constrained|recalculate|display'),
    ('constraints',       r'coincident|tangent|point_on_shape|fixed_point|equal_|concentric|parallel|horizontal|pin|remove_|conflict|axis_|dependency|diamond'),
    ('drag_solver',       r'drag|performance|jacobian|anchor|underdetermined|collapse|gauge|kitchen|unsatisf|scale_invariant|settle|scene|large_|rejected|feasible|infeasible|preference'),
]
def topic_of(name):
    n = name[len('test_'):]
    for t, rx in TOPICS:
        if re.search(rx, n): return t
    return 'misc'

# ---------------------------------------------------------------- konu ataması + yardımcı bağımlılık çözümü
for k, b in enumerate(mat):
    b['topic'] = 'common' if k < first_test else None
    if b['kind'] == 'test': b['topic'] = topic_of(b['name'])
# yardımcıların evi: sonraki testin konusu
nxt = None
for k in range(len(mat) - 1, -1, -1):
    b = mat[k]
    if b['kind'] == 'test': nxt = b['topic']
    elif b['topic'] is None: b['home'] = nxt or 'misc'
for b in mat:
    if b['topic'] is None: b['topic'] = b['home']
helpers = [b for b in mat if b['kind'] != 'test' and b['kind'] != 'pp' and mat.index(b) >= first_test]
pp_late = [b for b in mat if b['kind'] == 'pp' and mat.index(b) >= first_test]
assert not pp_late, "test bölgesinde ön-işlemci bloğu var: " + str([p['text'][:40] for p in pp_late])

def refs(user, h):
    return any(re.search(r'(?<![A-Za-z0-9_])' + re.escape(nm) + r'(?![A-Za-z0-9_])', user['clean']) for nm in h['names'])

for _ in range(100):
    changed = False
    for h in helpers:
        users = {u['topic'] for u in mat if u is not h and refs(u, h) and u['topic']}
        if 'common' in users or len(users) > 1: new = 'common'
        elif len(users) == 1: new = next(iter(users))
        else: new = h['topic']
        # tüm kullanıcılar tek konuda ama h kendisi ortak istenmişse (başka ortak blok kullanıyor) ortakta kalsın
        if new != h['topic']:
            h['topic'] = new; changed = True
    if not changed: break
else:
    sys.exit("bağımlılık çözümü yakınsamadı")

# ortak blok ortak olmayan bir yardımcıya dayanıyorsa o da ortak olmalı (üstteki döngü kapsar: kullanıcı 'common' sayılır)

stats = collections.OrderedDict()
for b in mat:
    t = b['topic']; s = stats.setdefault(t, [0, 0, 0])
    s[0] += b['end'] - b['start'] + 1
    if b['kind'] == 'test': s[1] += 1
    elif t != 'common': s[2] += 1
print("konu | satır | test | yardımcı blok")
for t, (l, tn, hn) in sorted(stats.items(), key=lambda x: -x[1][0]): print(f"{t:18s} {l:6d} {tn:5d} {hn:5d}")
cvars = [b for b in mat if b['topic'] == 'common' and b['kind'] == 'var' and mat.index(b) >= first_test and 'const' not in b['clean'].split('=')[0]]
print("ORTAK (test bölgesinden) statik DEĞİŞKENLER (paylaşım riski):", [sorted(b['names']) for b in cvars])
moved = [b for b in helpers if b['topic'] == 'common']
print("test bölgesinden test_common.h'ye taşınan yardımcı blok:", len(moved), [sorted(b['names'])[:2] for b in moved][:12])
if DRY: sys.exit(0)

# ---------------------------------------------------------------- çıktı
os.makedirs(OUT, exist_ok=True)
# RUN sırası: runner içinde
run_order = re.findall(r'^\s*RUN\((test_\w+)\);', '\n'.join(b['text'] for b in runner), re.M)
tests_by_name = {b['name']: b for b in mat if b['kind'] == 'test'}
assert sorted(run_order) == sorted(tests_by_name), (set(run_order) ^ set(tests_by_name))
topics = [t for t, _ in TOPICS] + ['misc']
topics = [t for t in topics if t in {b['topic'] for b in tests_by_name.values()}]
common_blocks = [b for b in mat if b['topic'] == 'common']
hdr = ['// test_common.h — tüm konu dosyalarının paylaştığı başlık (tools/split_tests.py ile main.cpp\'den çıkarıldı, 2026-11-19).',
       '// Ortak yardımcılar `static` (her çeviri biriminde kopya); global sayaçlar extern ve main.cpp\'de TANIMLI.',
       '#pragma once', '#pragma GCC diagnostic ignored "-Wunused-function"', '#pragma GCC diagnostic ignored "-Wunused-variable"', '']
for b in common_blocks:
    t = b['text']
    t = t.replace('static int g_pass = 0, g_fail = 0;', 'extern int g_pass, g_fail;   // tanım: main.cpp')
    t = t.replace('static std::vector<std::string> g_failures;', 'extern std::vector<std::string> g_failures;   // tanım: main.cpp')
    hdr.append(t)
hdr += ['',
        '// ---- test kaydı (runner main.cpp\'de) ----',
        'struct RegisteredTest { void (*fn)(); const char* name; };',
        'extern std::vector<RegisteredTest> g_tests;   // tanım: main.cpp',
        '#define RUN(t) g_tests.push_back({t, #t})',
        ''] + [f'void register_{t}();' for t in topics] + ['']
open(os.path.join(OUT, 'test_common.h'), 'w', encoding='utf-8').write('\n'.join(hdr))
total = 0
for t in topics:
    bl = [b for b in mat if b['topic'] == t]
    body = ['// test_%s.cpp — konu dosyası (tools/split_tests.py ile main.cpp\'den çıkarıldı, 2026-11-19; testler AYNEN).' % t,
            '// Yeni test: işlevi buraya ekle + register_%s() içine RUN(test_adi); yaz.' % t,
            '#include "test_common.h"', '']
    body += [b['text'] for b in bl]
    reg = [f'    RUN({n});' for n in run_order if tests_by_name[n]['topic'] == t]
    body += ['', f'void register_{t}() {{'] + reg + ['}', '']
    open(os.path.join(OUT, f'test_{t}.cpp'), 'w', encoding='utf-8').write('\n'.join(body))
    total += len(reg)
assert total == len(run_order)
# main.cpp: runner (RegisteredTest/g_tests/RUN tanımları çıkar; RUN listesi -> register çağrıları)
rtext = '\n'.join(b['text'] for b in runner) + '\n'
rtext = re.sub(r'^struct RegisteredTest \{[^\n]*\};\n', '', rtext, flags=re.M)
rtext = re.sub(r'^static std::vector<RegisteredTest> g_tests;\n', '', rtext, flags=re.M)
rtext = re.sub(r'^#define RUN\(t\)[^\n]*\n', '', rtext, flags=re.M)
calls = '\n'.join(f'    register_{t}();' for t in topics)
rtext, n = re.subn(r'(?:^[ \t]*RUN\(test_\w+\);\n)+', calls + '\n', rtext, flags=re.M)
assert n == 1, n
main_head = ['// main.cpp — çözücü test RUNNER\'ı (testler konu dosyalarında: test_*.cpp; ortak yardımcılar: test_common.h).',
             '// 2026-11-19: 23 bin satırlık tek dosya konu dosyalarına bölündü (tools/split_tests.py). Dosya haritası: ../../CODEMAP.md.',
             '#include "test_common.h"', '',
             'int g_pass = 0, g_fail = 0;', 'std::vector<std::string> g_failures;', 'std::vector<RegisteredTest> g_tests;', '']
open(os.path.join(OUT, 'main.cpp'), 'w', encoding='utf-8').write('\n'.join(main_head) + rtext)
print("yazıldı:", OUT, topics)
