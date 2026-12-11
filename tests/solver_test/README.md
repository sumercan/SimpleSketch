# solver_test — Kısıtlama Çözücüsü Regresyon Testleri

`ShapeBox.cpp`'deki global kısıtlama çözücüsünü (Coincident, eksen/orijin pin,
Yatay, Dikey, Paralel, Eş Uzunluk, Teğet) Android/GL context'i olmadan,
doğrudan bu makinede (Linux/g++) derleyip test eder. Cihaz veya emulator
gerekmez, saniyeler içinde çalışır.

## Nasıl çalışır

`ShapeBox.cpp` ve `primitives/*.cpp` gerçek Android/OpenGL ES koduna bağımlı
(`<GLES3/gl3.h>`, `<android/log.h>` vb.), ama bu bağımlılıklar sadece GPU
buffer yönetimi için — kısıtlama matematiği tamamen bağımsız. Bu dizindeki
`GLES3/gl3.h` ve `android/*.h`, gerçek başlıkların yerine geçen **no-op
stub'lardır** (derleyiciye `-I.` ile önce bu dizin gösterilir): GL
fonksiyonları hiçbir şey yapmaz, sadece sembollerin linklenmesini sağlar.
`gl_stub.cpp` bu fonksiyonların boş gövdelerini tanımlar.

Gerçek `ShapeBox.cpp`/`primitives/*.cpp` dosyaları HİÇ değiştirilmeden,
doğrudan `../../app/src/main/cpp/`'den derlenir — yani test edilen kod,
uygulamaya derlenen kodla birebir aynıdır.

## Çalıştırma

```bash
./build_and_run.sh
```

Çıktıda `PASS`/`FAIL` sayısı ve varsa başarısız test isimleri görünür.
Sıfırdan farklı exit code = en az bir test başarısız.

### Paralel derleme ve koşu (2026-11-14)

- **Derleme** `Makefile` ile paralel ve artımlı (`make -j`, nesneler `.obj/normal` ve
  `.obj/asan` altında): yalnız değişen kaynak yeniden derlenir. Yeni bir uygulama
  kaynağı eklenince `Makefile`'daki `SRCS` listesine ekle.
- **Koşu** `run_shards.sh` ile çekirdek sayısı kadar süreçte: süreçler ortak bir iş
  kuyruğundan (`--queue`) sıradaki testi alır, ağır testler (`main.cpp` →
  `kHeavyTests`) önce dağıtılır (adlar konu dosyalarındaki test adlarıdır). Sonuçlar tek `PASS: N  FAIL: M` satırında toplanır;
  bir süreç çökerse (segfault, sanitizer abort) adıyla bildirilir, ötekiler yine koşar.
- Ölçülen süreler (8 çekirdek): normal paket 28 sn → **7 sn**, ASan koşusu 3 dk 50 sn →
  **1 dk 26 sn** (alt sınırı tek başına ~75 sn süren en ağır test belirliyor); ASan
  derlemesi tek kaynak değişince ~17 sn. **Test dosyası 2026-11-19'da konu dosyalarına bölündü:** tek `test_*.cpp` değişince normal derleme ≈ 2–6 sn (eskiden tek 1.5 MB `main.cpp` her değişiklikte ≈ 37 sn), `test_common.h` değişince tümü ≈ 13 sn.
- Yeni test eklerken ilgili konu dosyasındaki `register_<konu>()` içine `RUN(test_adi);` yaz (konu dosyaları aşağıda).
- Kaynak sırasıyla, tek süreçte koşu (hata ayıklama, `sed -n '/test_x/,/^test_/p'`):
  ikiliyi doğrudan çalıştır (`./test_solver`). Test başına süre: `./test_solver --times`.

### Bellek hataları için: `./build_and_run_asan.sh`

Aynı paketi AddressSanitizer + UndefinedBehaviorSanitizer altında derler ve
koşar. **Normal paket bellek hatalarını GÖREMEZ** — `test_trim_works_on_offset_copy`
içindeki heap-use-after-free tam da bu yüzden uzun süre görünmedi (2026-08-31'de
düzeltildi). Şekil SİLEN yollara (trim / fillet / chamfer / silme / undo)
dokunduysan bunu da koştur.

İki uyarı:
- ASan ilk hatada **abort eder**, o testten sonrakiler hiç çalışmaz. `PASS: N
  FAIL: 0` görmüyorsan kapsam eksiktir; önce ilk hatayı düzelt.
- Derleme ~2-3 dakika, koşu normalden ~2× yavaş. Süre testlerinin bütçesi
  `test_common.h`'deki `kSanitizerBuild` sabitiyle buna göre genişletiliyor.

## Ne test ediyor

Her `test_*` fonksiyonu (`test_*.cpp`) bu oturumda (2026-08-18) bulunan
gerçek hataların regresyon testidir:

- `test_two_circles_between_two_lines_then_parallel` — 2 çizgi arasında
  birbirine ve her iki çizgiye teğet 2 daire, sonra çizgileri paralel yapma
  (bu oturumda 3 kez art arda hataya yol açan kök senaryo)
- `test_tangent_then_coincident_to_axis` — teğet bir dairenin merkezini
  eksene çakıştırma (asıl tetikleyici hata: `addCoincidentToAxis` eskiden
  `enforceConstraints`'i hiç çağırmıyordu)
- `test_undo_does_not_crash_or_dangle` — Undo sonrası `ShapeBox::clear()`'ın
  `geometricConstraints`'i unutup sarkan pointer bırakması (segfault) hatası
- `test_underdetermined_does_not_degenerate` — az-belirlenmiş sistemlerde
  çözücünün dejenere köşe çözümüne (yarıçap→0) kayması
- `test_diamond_dependency` — elmas bağımlılık deseninde kısıtlamanın
  üzerine yazılması
- `test_conflicting_axis_pins_rejected` — çelişkili kısıtlamaların doğru
  reddedilip geometriye dokunmadığı
- `test_save_load_roundtrip` — JSON kaydet/yükle sonrası geometri ve
  kısıtlama sayılarının korunması
- `test_large_connected_scene_performance` — büyük tek bağlı bileşende
  (60 karşılıklı teğet daire) tek bir `enforceConstraints()` çağrısının
  süresi (bkz. CONTEXT.md "Doğrulanmadı/gelecek iş" notu — büyük ölçekte
  performans hâlâ araştırma konusu)

## Yeni bir kısıtlama/hata testi eklemek

İlgili konu dosyasına (`test_*.cpp`) `static void test_yeni_senaryo()` gibi bir fonksiyon ekleyip `check(...)`
ile assertion'lar yazın, o dosyanın sonundaki `register_<konu>()` listesine `RUN(test_yeni_senaryo);` ekleyin. `ShapeBox`'ın
public API'si (`create_line`/`create_ring`/`addTangent`/`enforceConstraints`
vb.) uygulamanın kendisinin kullandığı ile birebir aynı.

## Dosya düzeni (2026-11-19 bölünmesi; `tools/split_tests.py` ile, testler AYNEN)

- `main.cpp` — yalnız RUNNER (kayıt vektörü, `--only/--queue/--times`, `kHeavyTests`, `main()`); global sayaçlar (`g_pass`, `g_fail`, `g_failures`, `g_tests`) burada TANIMLI.
- `test_common.h` — tüm konu dosyalarının paylaştığı include'lar, `check`/`approx`, `DeviceDrag`/`deviceDragBegin|Frame`, `hardResidualMax`, `sketchSnapshot` ve birden çok konuda kullanılan fikstür/yardımcılar (`static`, her çeviri biriminde kopya).
- Konu dosyaları: `test_constraints.cpp` (çakışık/teğet/Nokta-Şekil-Üzerinde/sabit nokta/pin), `test_dimensions_angles.cpp` (ölçüler, açılar, tam kısıtlılık), `test_copy_tools.cpp` (Öteleme/Aynala/Dizi/Döndür/Ölçekle), `test_fillet_chamfer.cpp`, `test_trim_extend.cpp`, `test_symmetry.cpp`, `test_rail_profile.cpp`, `test_selection_snap.cpp` (hit-test, seçim, snap/ızgara/ortho, türetilmiş nokta, panel), `test_drag_solver.cpp` (sürükleme/çözücü/performans), `test_draw_primitives.cpp` (dikdörtgen/çokgen/elips), `test_part_drawings.cpp` (parça teknik resimleri), `test_mechanisms.cpp` (mekanizmalar 40–64: dört çubuk, Jansen, Hart, pantograf, Roberts, 3-RRR, trammel…), `test_misc.cpp`.
- Dosya listesi + her dosyadaki test sayısı/örnek adlar: `../../CODEMAP.md` ("Testler" bölümü, `bash tools/gen_codemap.sh > CODEMAP.md` ile yenilenir). Bir testi bulmak: `grep -n "static void test_<ad>" test_*.cpp`.
