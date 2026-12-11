# Teknik resimler 1–20 (+ ölçü etiketi yerleşimi) — kullanıcı isteği: internetten teknik resim bul, uygulamada çiz

> Not: bu dosya CONTEXT.md'nin 2026-11-19 bölünmesiyle oluştu (içerik AYNEN taşındı). Güncel çekirdek: `CONTEXT.md`, dosya haritası: `CODEMAP.md`.

## Teknik resim denemeleri (2026-11-04, kullanıcı isteği: "internetten teknik resim bul, uygulamada çiz, sorun çıkarsa çöz")

Yöntem: emülatörde (Pixel 8a) adb `input tap/swipe/text` ile GERÇEK arayüzden çizim; her adımda
`screencap`, sayısal doğrulama için uygulama arka plana alınıp `files/autosave.json` okunuyor.
Bir sahneyi tekrar denemek için: `am force-stop` → `cat x.json | adb shell "run-as com.ms.simplesketch
sh -c 'cat > files/autosave.json'"` → açılış ekranındaki "Kaydedilmemiş çizim" kartı.

### 1. Kare flanş plakası (Autodesk AutoCAD eğitimi "Mechanical Design: Square Flange Plate", ×25)
100×100 kare, köşelerde r6.25 delikler (merkezler ±34.375), orijinde r25 + öteleme ile r21.875,
68.75'lik iç kare, dış köşelerde r6.25 yuvarlatma. Dikdörtgen + ölçüler + delikler + orijine
çakışıklık ile her şey TAM kısıtlı (yeşil) ve saklanan değerler tam (100, 34.375, 6.25, 25).

**HATA (düzeltildi) — Yuvarlat/Pah köşe ölçülerini SESSİZCE siliyordu.** Tam kısıtlı karenin sol
üst köşesi yuvarlatılınca üst kenarın 100'ü ve köşenin orijine yatay/dikey 50'si kayboluyor, kare
eksik kısıtlı kalıyordu (uyarı yok). Sebep: köşe uçları taşınmadan önce
`ExtendTool::releaseConstraintsForEndpointMove` o uçlara bağlı her şeyi siliyordu (Trim'in
"parça kısaldı, boyu artık geçersiz" kuralı). Kullanıcı SEÇTİ: **sanal köşe noktası**
(FreeCAD/SolidWorks'teki "virtual sharp").
- `CornerArtifacts::preserveVirtualCorner` (Yuvarlat ve Pah'ın çizgi-çizgi yolu, serbest
  bırakmadan ÖNCE): eski köşeye YARDIMCI (`isConstruction`) bir Point, iki çizginin SONSUZ
  doğrusunda PointOnShape ×2. Köşe uçlarının çakışıklık grubu üyelikleri (komşu köşe hariç),
  konum ölçüleri (H/V/doğrudan mesafe, Sabit Nokta, Nokta-Şekil-Üzerinde, Simetri) ona taşınır;
  çizginin GC_LENGTH'i → `GC_DISTANCE_DIRECT(sanal köşe, çizginin uzak ucu)`. İkinci köşe de
  yuvarlatılınca uzak uç da kendi sanal köşesine taşınır: 100 iki sivri köşe arasında yaşar.
- Nokta YALNIZCA korunacak bir şey varsa açılır (ölçüsüz köşe eskisi gibi; şekil sayısı artmaz).
  Uç köşede değilse (boşluklu çizgiler) taşınmaz — tolerans boylara oranlı (1e-4 × ΣL).
- Aynı köşede sanal köşe varsa (yeniden yuvarlatma, yuvarlat → pah) yeniden kullanılır.
- Bir bacak silinince o köşenin sanal noktası da kademeli silinir
  (`findVirtualCornersForLine`, `ShapeRepository` silme kademesi).
- Etiket: nokta-nokta mesafenin varsayılan ofseti 0 (kenarın ÜSTÜNE, H/V ikonuyla üst üste);
  dönüştürülen ölçüye eski tarafında, boyun %5'i (ya da eski özel ofseti) kadar dışarıda özel
  ofset yazılır.

**Bilinçli DAVRANIŞ DEĞİŞİKLİKLERİ (testleri güncellendi):**
- Yuvarlatılmış ray profilinde kısalmış düz parçaya AYRICA uzunluk vermek artık REDDEDİLİYOR
  (aşırı kısıtlı — 100 sanal köşeler arasında duruyor); yeniden boyutlandırma o 100'ü düzenleyerek.
- Simetrik aynalı profilde köşe yuvarlatılınca kopyanın sivri köşesi artık SANAL köşeye aynalanır
  ve YERİNDE kalır (eskiden yuvarlatmanın teğet noktasına aynalanıp 2.9 birim kayıyordu).
- "Şu ölçü yokken profil bozulur" kontrol deneyleri (`..._arcs_balloon`, `..._free_without_its_
  dimension`, `..._without_its_angle_tilts`) sanal köşesi kaldırılmış ESKİ koşulda koşuyor
  (`dropVirtualCorners` test yardımcısı).
Yeni testler: `test_fillet_keeps_corner_dimensions_on_virtual_corner` (cihazdaki sahnenin aynısı;
tam kısıtlılık, 100 → 120 düzenleme, kaydet/yükle), `test_refillet_and_chamfer_reuse_virtual_corner`.
Eski uygulama koduyla 11 kontrol düşüyor (sağlama). **3446 → 3479, normal + ASan yeşil.**
Emülatörde 4 köşe yuvarlatıldı: kontur yeşil kaldı, kenarlar ±43.75, sanal köşeler tam köşelerde.

**Gözlemler (hata DEĞİL, kullanıcıya soruldu/bildirildi):**
- Snap konumu YAPIŞTIRIR ama çakışıklık kısıtı KURMAZ: iç kare köşeleri delik merkezlerine tam
  oturdu (±34.375) ama kare beyaz (serbest) kaldı; delik taşınırsa izlemez.
- Öteleme yönü dokunuşun kenarın içinde mi dışında mı kaldığına göre seçiliyor; kenarın TAM
  üstüne dokunmak belirsiz (ilk denemede yanlış tarafa çıkacaktı). Diyalog eksi işaretini kabul
  etmiyor, yani yönü değerle seçmenin yolu yok.
- Uzaktan bakınca 8 konum ölçüsünün etiketleri plakanın ortasında üst üste biniyor (sabit piksel
  ofsetleri); yakınlaştırınca ayrışıyor.

### 2. DIN rayı kesiti (EN 50022/60715 TS35×7.5 — Markus Kuhn'un kamu malı SVG'si, Wikimedia)
35 genişlik, 25 iç kanal, 1 sac, 7.5 derinlik; büküm ekseni r1.3 → iç r0.8 / dış r1.8. 12 kenarlı
kapalı şapka profili: çoklu çizgi → 12× Yatay/Dikey → 9 mesafe + Y eksenine Simetri + alt kenar X
eksenine çakışık → TAM kısıtlı; 8 büküm yuvarlatması → iç/dış yaylar EŞ MERKEZLİ ((∓14.3,5.7),
(∓11.7,1.8)), tüm artıklar 0.00000, profil yeşil. Bu turda BEŞ hata bulundu/düzeltildi:

1. **ACTION_CANCEL şekil yaratıyordu** (`MainActivity.kt`): sistem dokunuşu çaldığında (kenardan geri
   hareketi, bildirim perdesi, gelen arama) iptal "parmak kalktı" sayılıp Çizim modunda yarım şekil
   OLUŞTURULUYORDU (emülatörde tuvalde rastgele uçlu bir çizgi kaldı). Çizim modunda artık
   `cancelActiveGesture()`; öteki modlarda eski davranış (sürükleme bulunduğu yerde bırakılır).
2. **Çoklu çizgi başladığı yerde bitince kaynaklanmıyordu** (`PolylineDrawTool`): son uç ilk uçla
   aynı koordinattaydı ama çakışık YOKTU (12 kenar, 11 çakışıklık). Artık son uç zincir başlangıcıyla
   TAM çakışıyorsa (snap oturttuysa, ≥2 segmentten sonra) `linkCoincident` + zincir biter. Mesafe
   eşiğiyle kapatma DENENDİ ve ELENDİ: dokunma yarıçapı (~22 px) 1 birimlik flanş ucunu (o zoomda
   18 px) yutuyordu. NOT: snap'in nokta yarıçapı sabit ~54 px (`10/zoom`) — tam genişlik görünürken
   35'lik profilin 1'lik ucu 24 px; kısa kenarı snap AÇIKKEN çizmek yakınlaştırma ister.
3. **Bütün şekle uygulanan kısıtlamalar grip önceliğiyle seçiyordu** (Yatay/Dikey/Paralel/Eş
   Uzunluk/Teğet/Eş Yarıçap/Eş Merkezli): 4 birimlik flanş ucunun TAM üstüne Dikey dokunuşu, 2 birim
   ötedeki köşe grip'i yüzünden komşu yatay flanşı seçti; Dikey onun Yatay'ının yerine geçip flanşı
   90° çevirdi. Yeni `ShapeRepository::findShapeNearestBody` (gövdeye uzaklık, grip önceliği yok).
4. **Z-SIRASI hit-test'i (eski hata sınıfı) 13 modda daha kalmıştı**: Yatay/Dikey Mesafe ve
   Uzunluk/Mesafe ilk bulduğu grip'i alıyordu → 7.5 derinlik ölçüsü köşe yerine 1 birim ötedeki
   grip'e bağlandı. `findNearestGripSkippingBodies` (2026-09-01) bu modlara hiç taşınmamıştı. Artık
   grip seçen modlar onu, gövde seçenler yeni `ModeDispatcher::findNearestBodyHit`'i kullanıyor:
   Açı, Aynala, Kırp, Uzat, Yuvarlat, Pah, Öteleme, Dizi/Döndür/Ölçekle (şekil + pivot), Simetri
   ekseni, Nokta-Şekil-Üzerinde gövdesi. ModeDispatcher'da artık z-sırası döngüsü yok (kalan iki
   döngü zaten mesafeli yardımcıların içi).
5. **Çökme bariyerinin MUTLAK tabanı 2 mm'den kısa kenarı yasaklıyordu** (`kCollapseFloorAbs =
   2.0`, KALDIRILDI): sağ flanş kalınlığı (komşu kenar uçları arası dikey 1) flanş ucunu 3.2 → 1
   kısaltmalıydı; bariyer (SERT satır) yarıştı, köşe 0.4976 açıldı, ölçü 1.4975 kaldı ve artık 1.0
   kabul eşiğinin altında olduğu için SESSİZCE kabul edildi. DERS 17'nin beşinci örneği. Göreli taban
   (%5) kalıyor ama referansı artık İŞLEMİN başındaki boy (`ConstraintSolver::CollapseRefScope`,
   `ShapeBox::collapseRefLen`; `solveAndCommitOrReject` ve `recalculateAll` kurar): ölçü ekleme 12'ye
   kadar ek geçiş yapıyor, geçiş başına %5 taban çözülemeyen istekte çizgiyi sıfıra götürürdü
   (`test_explicit_length_beats_collapse_barrier` bunu yakaladı — mutlak taban bu yüzden "işe
   yarıyordu").

Yeni testler: `test_polyline_closing_on_its_start_welds_the_loop`,
`test_whole_shape_constraint_picks_the_body_under_the_finger`,
`test_short_edge_below_two_units_can_be_dimensioned` (emülatörden çekilen sahneyle; eski tabanla 3
kontrol düşüyor). **3479 → 3494, normal + ASan yeşil.** ModeDispatcher (hata 3/4) ve MainActivity
(hata 1) test paketinde yok — emülatörde doğrulandı.

**Ölçüm yöntemi notları (emülatör otomasyonu, uygulama hatası DEĞİL):** `adb shell` standart girdiyi
yutar — `while read` döngüsünde `< /dev/null` şart; ekranın sol kenarından (x<~100) başlayan
sürükleme sistem geri hareketini tetikler; taslak açılınca görünüm ekrana SIĞDIRILIR (eşleme
eksenlerden + bilinen bir uçtan yeniden ölçülmeli); panel düğmeleri aç/kapa çalışır.

### 3. 19" 2U rack ön paneli (EIA-310 — Wikimedia "19 inch vs 10 inch correct rack dimensions", CC BY-SA 4.0)
482.6 × 88.9 panel, Y eksenine simetrik, alt kenar X ekseninde; delikler x = ±232.56 (kenardan 8.74),
y = 6.35 / 22.225 / 38.1 / 50.8 / 66.675 / 82.55 (aralık DÜZGÜN DEĞİL: 15.875, 15.875, 12.7 …).
Delik çapı çizimde yok → Ø6.5 kabul edildi. Kurulum (cihazda): dikdörtgen + 2 ölçü + Simetri + köşe
X eksenine Çakışık → yeşil; ilk delik r3.25 + H 8.74 / V 6.35; **Dizi** ×3 (adım ölçüsü 15.875'e
düzenlendi) → orta çizgi (yardımcı, y = 44.45) etrafında **Aynala** ×3 → Y eksenine **Aynala** ×6.
12 delik de tam kısıtlı, değerler tam (float32 depolama, binde bir hassasiyetin altında).

**HATA 1 (düzeltildi) — en yakın gövde seçimi daireyi/elipsi tanımıyordu.** `ShapeRepository::
bodyDistance`'ta `CAT_RING`/`CAT_ELLIPSE` yoktu (1e18) → tolerans içindeki HER çizgi kazanıyordu:
panel kenarından 6 birim yukarıdaki deliğin ortasına Dizi verilince kenarın 6 kopyası çıktı (Pah'ta
da). 2026-11-04'ün `findNearestBodyHit`/`findShapeNearestBody` düzeltmesiyle gelmişti; o yolu
kullanan bütün araçları etkiliyordu. Elips: örnekleme + üçlü arama.

**KULLANICI KARARI — Dizi/Aynala kopyaları KISITLI** (*"Dizi/Aynala kopyalarının kısıtlı olmasını
istiyorum"*). Eskiden bağımsız anlık görüntüydüler (testler bunu açıkça kilitliyordu — bilinçli
davranış değişikliği, ~25 kontrol güncellendi):
- **Aynala** (`MirrorTool::linkMirrorCopy`): grip çiftleri eksene (çizgi ya da X/Y) göre GC_SYMMETRIC;
  halka ve yayda merkez + GC_EQUAL_RADIUS. Bağlanamazsa kopya geri alınır (`discardShape`).
  Eksen çizgisi taşınınca kopya yeni aynaya geçer; tepe eklemli profilde tepe eksende kalır.
- **Dizi** (`ArrayTool` `linkArray`): yeni kısıt tipi YOK — her grip için örnekten örneğe YARDIMCI
  "omurga" çizgisi (uçları grip'lere çakışık). İlk omurga ADIMIN KENDİSİ: parmak adımı yatay/dikeye
  5°'den yakınsa (`kAxisSnapDeg`) TAM eksene oturur ve Yatay/Dikey + Uzunluk alır, değilse H + V
  mesafe. Diğer her omurga ona Paralel + Eş Uzunluk → adım ölçüsünü BİR KEZ düzenlemek bütün diziyi
  taşır. Halka/yayda + Eş Yarıçap. `kMaxCount` 1000 → 200 (her ekleme alt-grafı çözüyor).
- **BİLİNEN SINIR — yaylarda uçlar bağlanmıyor** (yalnızca merkez + yarıçap): çözücü sürüklemede yay
  süpürmesini (kanal 4) donduruyor; uçlar da bağlıyken orijinal yayın ucu sürüklenince 10 karede 4
  ret, kopya merkezi 0.5 kaydı. Sürüklemede süpürmeyi açmak DENENDİ: aynalı yay izledi ama
  `test_two_trimmed_circles_move_together*` bozuldu → geri alındı.

**HATA 2 (düzeltildi) — simetriyle eksene oturmuş nokta parmağı izlemiyordu.** Aynalı profilin tepe
eklemi (L1.START ↔ L2.START hem simetrik hem çakışık) 10 karede (5,-10)'a çekilince y = -1.10'da
kalıyordu (PointOnShape'le eksene bağlı aynı nokta -10.00). Elle kurulan simetride de vardı (-1.16)
ama artık her aynalamada oluşuyor. `snapDraggedGripToSelfSymmetricAxis`: parmak önce eksene
izdüşürülür (PointOnShape'teki DERS'in aynısı).

**HATA 3 (düzeltildi) — delik merkezine dokunmak dizi omurgasını seçiyordu.** Omurga merkezden geçer
(uzaklık 0 < r); Aynala deliği değil omurgayı aynaladı. `ShapeRepository::nearerBody`: tolerans
içinde NORMAL bir aday varsa YARDIMCI geometri her zaman kaybeder (iki seçim fonksiyonu da).

**HATA 4 (düzeltildi) — kopyalama araçları yardımcı bayrağını taşımıyordu** (Aynala/Dizi/Öteleme/
Döndür/Ölçekle): aynalanan yardımcı omurga NORMAL çizgiye dönüşüp profile karışıyordu.

**KULLANICI İSTEĞİ — "Nokta Şekil Üzerinde" X/Y eksenini hedef kabul ediyor**: eskiden eksene dokunuş
sessizce ıskalayıp moddan atıyordu (eksen yine de sarı yanıyordu). Çakışık'ın "nokta → eksen" yolunu
kullanır (aynı kısıt). Orijin hedef değil (nokta, eğri değil). ModeDispatcher test paketinde yok —
emülatörde doğrulandı.

Yeni testler: `test_nearest_body_knows_rings_and_ellipses`, `test_rack_panel_hole_column_array_and_
mirror` (cihazdaki sahne: tam kısıtlılık, adım 15.875 düzenlemesi, yarıçap/konum izleme, kaydet/
yükle, merkez dokunuşu), `test_array_of_arc_follows_original`, `test_point_on_axis_by_symmetry_
follows_the_finger`, `test_copy_tools_keep_construction_flag`. Her biri eski kodla düşüyor (sağlama
yapıldı). **3494 → 3572, normal + ASan yeşil.**

**Ölçüm yöntemi (bu turda eklendi):** iki parmak (yakınlaştırma) `adb root` + `sendevent
/dev/input/event2` (MT protokol B, 0..32767) — `input` tek parmaklı; sendevent ~25 ms/olay, iki
parmak DOKUNUŞU (300 ms) bu hızda gönderilemiyor → yapışkan moddan çıkmak için yapışkan OLMAYAN bir
araç (Mesafe) seçip boşa dokunmak. Ölçü düzenleme yalnızca Seç modunda (etikete çift dokunuş).
Kullanıcının telefonu kablosuz adb ile bağlanabiliyor → komutlar `ANDROID_SERIAL=emulator-5554`
ile sabitlenmeli. Derleme: `JAVA_HOME=/opt/android-studio/jbr` (2026-11-06'dan beri; snap kaldırıldı — yoksa gradle sessizce
başarısız olur; `| tail` çıkış kodunu yutar).

### 4. Bağlantı kolu (iki göbekli klasik teknik resim alıştırması, 2026-11-06)
R15 göbek + r7 delik orijinde, R10 göbek + r4 delik (60, 0)'da, iki dış teğet çizgi, göbeklerin iç
yayları kırpılmış. Kurulum (cihazda): 4 daire → yarıçap ölçüleri → merkezler arası yatay 60 →
Eş Merkezli ×2 → sol merkez orijine, sağ merkez X eksenine Çakışık → iki kaba çizgi → Teğet ×4 →
uçlar Nokta Şekil Üzerinde ×4 → Kırp ×2. Sonuç TAM kısıtlı, teğet noktaları kuramsal değerlerle
(x = 15·5/60 = 1.25 …) ≤1e-6 aynı, 60 → 70 düzenlemesi her şeyi doğru taşıyor. Bu turda DÖRT hata:

**HATA 1 (düzeltildi) — Teğet ÇÖZÜMSÜZ bir sonucu sessizce kabul ediyordu.** Teğete YAKIN çizilmiş
çizgi (açık 0.66) tam kısıtlı göbeğe Teğet yapılınca istek kabul edildi ama HİÇBİR kısıt sağlanmıyordu:
göbek merkezi (0.06, 0.66) (orijine çakışık!), yarıçap 15.33 (ölçü 15), delik eş merkezli değil,
çizgiye uzaklık 15.66. Kök neden: `addTangent`'ın birinci denemesi çizgiyi DONDURUYOR; tam kısıtlı
göbekle çözüm yok, ama artık (açık küçük olduğu için) MUTLAK reddetme eşiğinin (1.0) altında
kalınca "başarılı" sayılıyor ve çizginin serbest olduğu ikinci deneme hiç çalışmıyordu (sample_3
dersinin küçük-açık hâli; orada açık 17.96'ydı, eşiği aşıyordu). Düzeltme: `solveAndCommitOrReject`
isteğe bağlı `outConsistent` döndürüyor (artık ≤ `kConstraintInconsistentRatio` × alt-graf açıklığı).
DONUK denemeler — Teğet'in birincisi ve `solvePairOrReject`'in a/b donuk denemeleri (Paralel, Eş
Uzunluk, Eş Yarıçap, Eş Merkezli) — yalnızca tutarlıysa başarı; donmasız son deneme eski ölçütte.

**HATA 2 (düzeltildi) — teğet uçları teğet noktasında DEĞİLDİ (0.010 sapma, yeşil görünüyordu).**
Çizgi teğet + ucu PointOnShape ile aynı daire üzerinde: uç çizgi boyunca s kayınca |P−C|−r yalnızca
s²/(2r) değişiyor (s = 0.01 → 3e-6, float32 tabanında). Yay-ucu çakışık eklemdeki `arcTangentJoints`
dersinin (2026-09-02) PointOnShape biçimi. Yeni `ConstraintSystem::lineEndTangentJoints` aynı birinci
mertebe satırı ekliyor: (P − C)·d̂ = 0. Sapma 0.0105 → 0.000001 (test paketinde ve cihazda).

**HATA 3 (düzeltildi) — Yarıçap ölçüsü ve Kesişim modu z-sırası/grip öncelikli seçiyordu**
(`findShapeAt`, 2026-11-04'te 13 moddan temizlenen sınıfın kalanı). Eş merkezli göbek + delikte
deliğin TAM üstüne dokunmak, 21 px ötedeki ORTAK merkez grip'i yüzünden göbeği seçti — yarıçap
ölçüsü yanlış daireye gitti. Artık `findNearestBodyHit` (yarıçapta yalnız daire/yay adayları).
Kalan tek `findShapeAt` çağrısı Seç modunda (sürükleme için grip önceliği İSTENİYOR).

**HATA 4 (düzeltildi) — Geri tuşu açık panel/çekmeceyi kapatmıyordu** (`MainActivity.kt`): kısıt
listesi çekmecesi ya da araç şeridi açıkken geri tuşu doğrudan çizimden çıkıp açılış ekranına
atıyordu. `OnBackPressedCallback`: önce çekmece, sonra araç şeridi, ikisi de kapalıysa çıkış.

**Gözlemler (hata DEĞİL):** Eş Merkezli de ilk dokunulanı sabit tutuyor; tam kısıtsız eskizde ikinci
çiftte sağ göbek yerine sol grup (3 şekil) 35 birim kaydı — belgelenmiş "kim sabit" kuralı.
`am start -n .../.MainActivity` editörü boş açıyor (taslağı EZMİYOR, doğru) — otomasyonda geri dönüş
başlatıcı (`monkey -c LAUNCHER`) ile yapılmalı.

Yeni test: `test_tangent_near_miss_on_fully_constrained_boss` (cihazdaki sahne: 4 teğet, eksene
çakışıklık, 4 PointOnShape, uç sapması < 1e-4, tam kısıtlılık). Eski kodla 10 + 1 kontrol düşüyor
(sağlama yapıldı). **3572 → 3591, normal + ASan yeşil.** ModeDispatcher/MainActivity değişiklikleri emülatörde doğrulandı.

### 5. Kama kanallı mil kesiti (DIN 6885: Ø30, kanal 8 genişlik × mil üstünden 4 derinlik, 2026-11-06)
Daire (R15, merkez orijine çakışık) + 3 kenarlı çoklu çizgi (kanal) → Yatay/Dikey → taban köşeleri
Y eksenine Simetri → taban uzunluğu 8 → taban köşesinin X eksenine dikey mesafesi 11 → Kırp ×3
(dairenin kanal içindeki yayı, kenarların daire dışına taşan uçları). Sonuç TAM kısıtlı, kenar üst uçları
y = √(15² − 4²) = 14.456832 (sapma ≤ 6e-6); genişlik 8 → 10 düzenlemesi uçları √200'e taşıyor. ÜÇ hata:

**HATA 1 (düzeltildi) — orijinde duran merkez orijine Çakışık yapılamıyordu** (`ModeDispatcher::
handleCoincidentMode`): grip HER ZAMAN orijinden önce seçiliyor, aynı grip'e ikinci dokunuş da seçimi
iptal ediyordu → snap'le orijine konmuş daire merkezini orijine bağlamanın HİÇBİR yolu yoktu. Artık aynı
grip'e ikinci dokunuş orijinde/eksen üzerindeyse "grip → orijin/eksen" kurulur (eksen dışında iptal aynen).
Bilinen ödünleşim: eksen üzerinde duran bir noktanın seçimini ikinci dokunuşla İPTAL etmek artık onu
eksene bağlar (Geri Al ile döner).

**HATA 2 (düzeltildi) — kırpılan dairenin BİTİŞ ucu kesen şekle bağlanmıyordu** (`TrimTool`): döngüsel
şekilde kalan yayın bitiş parametresi `from + sweep` 2π'yi aşıyor (105.5° + 329° = 434.5°), kesim
listesi [0, 2π) → `shapeAtCut` eşleşme bulamıyor, o uca PointOnShape eklenmiyordu (yay ucu sağ kenardan
kopabilirdi). Karşılaştırma artık dairesel.

**HATA 3 (düzeltildi) — kısa parçalar Kırp ile kırpılamıyordu** (`handleTrimMode`): yalnızca `BODY_*`
isabeti kabul ediliyordu; `hitTest` yakında grip varsa önce onu döndürdüğü için iki ucu da grip olan
1.54 birimlik taşan uç (43 px) üzerine nereden dokunulsa eleniyordu. Uzat bu dersi zaten almıştı. Yeni
`ModeDispatcher::curveBodyUnderFinger`: ebeveyni çizgi/yay/daire ve GÖVDESİ tolerans içinde olan aday
(daire merkezi gibi gövde dışı grip'ler yine elenir). Nokta Şekil Üzerinde'nin hedef seçimine
UYGULANMADI: orada başka bir grip'e dokunmak bilerek "birinci seçimi değiştir" demek.

Yeni test: `test_keyway_shaft_trim` (cihazdaki sahne: iki yay ucunun bağlılığı, kenar kırpma, tam
kısıtlılık; eski kodla yay bitiş ucu kontrolü düşüyor). Hata 1 ve 3 ModeDispatcher'da — emülatörde
doğrulandı. **3591 → 3600, normal + ASan yeşil.**

### 6. M10 altıgen somun üstten görünüş (ISO 4032: anahtar ağzı 16, 2026-11-06)
Çokgen (6 kenar) → çevrel daire merkezi orijine Çakışık (orijindeki grip'e çift dokunuş — 5. çizimin
düzeltmesi) → üst kenar Yatay → üst köşeden alt kenara dik mesafe 70.565 → 16 (4.4 kat küçültme tek
seferde, sorunsuz) → üç daire (r7.3 basma yüzeyi, r4.188 diş dibi Ø8.376, r5 diş üstü) yarıçap +
çevrel daireye Eş Merkezli → r5 "Yardımcı Yap". Sonuç TAM kısıtlı; kenarlar 9.237604 = 16/√3,
köşeler y = ±8 (tam). Bu turda BİR hata:

**HATA (düzeltildi) — kısıtlama modlarında dokunulan şekiller turuncu (seçili) kalıyordu.**
`ShapeRepository::findShapeNearestBody` (2026-11-04'te eklendi) `findShapeAt`'ın seçim TOGGLE'ını
taşıyordu: Eş Merkezli/Paralel/Teğet/Eş Uzunluk/Eş Yarıçap/Yatay/Dikey'de her dokunuş seçimi tersine
çeviriyor, kısıtlama uygulandıktan sonra da temizlenmiyordu (somunda dört daire birden turuncu;
bağlantı kolunda ve kama kanalında da görülmüştü). Artık SAF sorgu; çift kısıtlama modu ilk seçimi
açıkça vurguluyor (`selectWholeShape`) ve ikinci seçimde/iptalde temizliyor (Çakışık deseni).

**Gözlemler (hata DEĞİL, kozmetik):** aynı merkezli dairelerin yarıçap etiketleri aynı 45° çizgisi
üzerinde üst üste biniyor ("7.3", "5", "4.188" okunmuyor); 1. çizimdeki sabit piksel ofseti gözlemiyle
aynı sınıf. CONTEXT'teki Çokgen notu eskimişti (yukarıda düzeltildi).

Test: `test_whole_shape_constraint_picks_the_body_under_the_finger`'a saflık kontrolü (eski kodla
düşer). **3600 → 3601, normal + ASan yeşil.**

## Ölçü etiketlerinin otomatik yerleşimi (2026-11-06, kullanıcı isteği)
*"Ölçülendirme yaptığımızda yarıçap etiketleri değil diğer ölçü etiketleri de üst üste binebiliyor.
Özellikle çizim alanı küçükse bu etkiyi daha belirgin gözlemliyoruz."* Kök neden: her etiket TEK
BAŞINA konumlanıyordu (yarıçap hep 45°, uzunluk hep sabit piksel üstte, mesafe hep noktaların ortası)
ve yazı ekranda sabit boyda — çizim küçüldükçe/uzaklaşınca çakışma artıyor.

**KULLANICI KARARLARI:** sığmayan etiket EN AZ çakışan yere konur (gizlenmez/soluklaşmaz); elle
sürüklenen etiket (`labelOffsetCustom`) YERİNDE kalır, otomatikler ondan kaçar.

**Tasarım** (`rendering/DimensionLabelLayout.cpp`, GL'siz, test paketinde):
- Her karede `ConstraintRenderer::drawConstraints` başında `DimensionLabelLayout::layout(box, zoom)`.
  Elle konmuş etiketler sabit engel; ötekiler kısıtlama sırasıyla türe özgü adayları dener, hiçbir
  yerleşmiş kutuyla çakışmayan İLKİNİ alır (yoksa en az çakışanı). Adaylar: yarıçap — 45/135/225/315°,
  sonra ara açılar (yayda süpürmenin İÇİNDE kesirler); uzunluk — aynı taraf daha uzak / öbür taraf
  (metin şekil ile ölçü çizgisi arasına düşmesin diye öbür tarafta bir metin payı fazla); mesafe
  (H/V/doğrudan) — ölçü çizgisini ±k adım dışarı kaydırma (yardımcı çizgiler zaten çiziliyor); açı —
  yay yarıçapı ×1…×4. **İLK aday her zaman eski varsayılan:** yer varken görünüm DEĞİŞMEZ.
- Sonuç `GeometricConstraint::labelAutoSlot/labelAutoOffset` (YALNIZCA çalışma zamanı, JSON'a
  yazılmaz; sıra saklanır çünkü adaylar zoom'la ölçeklenir).
- TEK KAYNAK: `ConstraintHitTester::effectiveLabelOffset` (elle > otomatik > varsayılan) ölçü
  çizgisinin bütün varsayılan noktalarına bağlandı; etiket merkezi `dimensionLabelCenter`/
  `angleLabelCenter`, metni `dimensionLabelText`, genişliği `Text7SegmentRenderer::textWidth`.
  Renderer, dokunma (çapa = ölçü çizgisinin ortası) ve yerleşim aynı fonksiyonları kullanıyor.
- Çakışma, eksene hizalı metin kutularıyla (ekran biriminde pay `kPadPx`) ölçülüyor; O(n²)/kare —
  pratik ölçü sayılarında ihmal edilebilir.

**Cihazda:** somunda "5" 135°'ye geçti (7.3 / 4.188 / 5 ayrık); 19" rack panelinin yoğun sol alt
köşesinde etiketler artık birbirine binmiyor.
**GEOMETRİDEN VE EKRAN DIŞINDAN KAÇINMA (aynı gün, kullanıcı isteği):** ilk sürüm yalnızca
etiket–etiket çakışmasına bakıyordu; rack panelinde "3.25" delik sütununun üstündeydi. Artık bir aday
"boş" sayılmak için görünen GEOMETRİYE (çizgi: Liang–Barsky; daire: kutuya en yakın/en uzak mesafe;
yay/elips: kaba eleme + örnekleme; nokta) ve kısıt SİMGELERİNE (`constraintIconAnchor`, 4 px kutu) de
değmemeli. Puan: etiket çakışması (px² alan × 1000) ≫ ekran dışı (100) > geometri/simge teması (1'er) — ekran dışı ilk 5 idi, "44.45" kalabalıktan kaçıp ekran kenarında kesildi.
Görünür alan `GLESRenderer::drawConstraints` → `ConstraintRenderer::drawConstraints(..., view)` ile
geliyor — ilk geometri sürümünde "6.35" kaçarken ekranın DIŞINA itilmişti. Rack panelinde "3.25"
panelin altına, "15.875" panelin içindeki boşluğa geçti.
**BİLİNEN SINIR:** hysteresis yok — çakışma eşiğinde zoom'la etiket aday değiştirebilir (pinch ile
henüz denenmedi); başka ölçülerin MAVİ ölçü/yardımcı çizgileri engel sayılmıyor.
**Ortam notu:** adb bu turda emülatörü bir süre göremedi; ikinci başlatma denemesi "multiple emulators
with the same AVD" ile durdu çünkü emülatör (14:47'de açılan) ZATEN çalışıyordu — kilit dosyaları
(`~/.android/avd/Pixel_8a.avd/*.lock`, AVD adı Pixel_8a_2 ama klasör Pixel_8a.avd) geçerliydi,
silinmedi. Açılış günlüğündeki "Your GPU cannot be used for hardware rendering" YANILTICI: aynı
günlükte NVIDIA bulunuyor ve SurfaceFlinger "OpenGL ES Translator (NVIDIA GeForce RTX 3050)" diyor —
donanım hızlandırması çalışıyor.

Test: `test_dimension_label_layout` (somunun üç dairesi: varsayılanda çakışıyor → yerleşimden sonra
çakışmıyor; tek ölçü yerinde; elle konmuş etiket yerinde ve öteki ondan kaçıyor; aşırı kalabalıkta
hiçbir etiket gizlenmiyor; JSON'a yazılmıyor; geometriden kaçıyor; etiket çakışması geometriden pahalı; görünür alanda kalıyor). **3601 → 3615, normal + ASan yeşil.**

### 7. V-blok kesiti (60 × 40, 90° V ağzı 30, V dibinde 3 × 4 boşaltma kanalı, üst köşeler 2×45° pah, 2026-11-06)
10 kenarlı kapalı çoklu çizgi → Yatay ×4 + Dikey ×4 → sol alt köşe X eksenine (eksendeki grip'e çift
dokunuş) → üst dış köşeler Y eksenine Simetri → üst kenar–V kenarı **Açı ×2 (135°)** → V ağzı (yatay
mesafe) → kanal duvarlarına Eş Uzunluk → kanal köşesinin Y eksenine / X eksenine mesafesi → kanal
genişliği → genişlik → yükseklik: 18 kısıt + çakışıklıklar = 20 serbestlik, TAM kısıtlı, değerler tam.
Snap yarıçapı (~54 px) 3 birimlik kanalı yutacağından profil 2× ölçekte çizildi, ölçüler 2× verildi,
sonra TAM kısıtlı parçada düzenlemeyle yarıya indirildi (kanal yüksekliği → kanal genişliği → kanal
konumu → V ağzı → genişlik → yükseklik). Pah ×2 (2 mm): sanal köşeler (±30, 40), hepsi yeşil.

**HATA (düzeltildi) — Açı dialogu çözücüden FARKLI açıyı gösteriyordu; onaylamak çizgiyi 90° çeviriyordu.**
Varsayılan değer (`GLESRenderer`, `pendingAngleA/B`) ham x1→x2 doğrultularından hesaplanıyordu (45°);
çözücü ise ortak köşeden DIŞARI bakan ışınları ölçüyor (`pivotAwayVector`, iç açı 135°). Kullanıcı
"değişmesin" diye 45'i onaylayınca `pickLeastMotionValue` 45/315 arasından 315'i seçti ve V kenarını
90° döndürüp kanalı profil dışına fırlattı (sessizce, uyarısız). Yeni `AngleConstraint::
currentLineLineAngleDeg` (çözücünün ışın tanımı, [0°,180°]) dialogun varsayılanını veriyor: V-blokta
135, iki V kenarı arasında 90. Çizgi-EKSEN açısı eski yolda (orada ortak köşe yok).

**Gözlemler (hata DEĞİL):**
- Eksik kısıtlı profilde genişlik/yükseklik büyük ölçüde değişince iç noktalar yerinde kalıp profil
  KATLANDI (V ters döndü) — "en az hareket", FreeCAD'de de benzeri. Önce iç ölçüler ya da Geri Al.
- **Özellik eksiği:** bir profili BÜTÜN olarak yerinde ölçeklemek yok — Ölçekle tek şeklin KOPYASINI
  üretiyor (2026-08-23 kararı). Yanlış ölçekte çizilmiş bir eskizi küçültmenin tek yolu ölçüleri tek tek
  düzenlemek.
- Pah dialogunun varsayılanı (3.75) köşeyle ilgisiz görünüyor.
- Aynı değerli iki ölçü ("3" ve "3") etikete bakarak ayırt edilemiyor; yanlışını düzenleyip Geri Al ile
  döndüm.

Test: `test_angle_dialog_default_matches_solver` (cihazdaki sahne; mevcut açıyı onaylamak hiçbir şeyi
oynatmamalı). **3615 → 3622, normal + ASan yeşil.** GLESRenderer değişikliği emülatörde doğrulandı
(dialog 135 gösterdi, onaylayınca geometri yerinde).

### 8. Yuvarlak flanş (Ø120, Ø50 orta delik, PCD Ø90 üzerinde 6×Ø10 delik, 2026-11-07)
4 daire (dış/orta delik/PCD/ilk delik) → 4 yarıçap → PCD merkezi orijine Çakışık (orijine çift
dokunuş) → PCD ile dış ve orta delik Eş Merkezli → ilk delik merkezi Nokta Şekil Üzerinde ×2 (PCD,
Y ekseni) → PCD "Yardımcı Yap" → TAM kısıtlı. Sonra Döndür (dairesel dizi, 6 adet, tam tur).

**EKSİK ÖZELLİK (kullanıcı kararıyla eklendi) — DAİRESEL DİZİ.** Döndür, kısıtsız tek kopya
üretiyordu (2026-08-23 kararı); 6 deliği tam kısıtlamak delik başına ~7 elle işlem (Eş Yarıçap,
PCD üzerinde, yardımcı yarıçap çizgisi + 2 çakışık + eksene açı) istiyordu. Kullanıcıya soruldu
(2026-08-23 notu "dairesel dizi mi, sayısal giriş mi — SORULMALI" diyordu): **"Dairesel dizi"**.
- `RotateTool::rotateAt(box, target, pivotX, pivotY, stepDeg, count = 2)`: count = TOPLAM örnek
  (orijinal dahil), k. kopya k·adım CCW. Döndür'ün tek kopyası da artık BAĞLI (Dizi/Aynala kararıyla
  tutarlı; bilinçli davranış değişikliği — 7 test kontrolü güncellendi, kopya artık `shapes.back()`
  değil, `lastRealShape`).
- Bağlama (`linkPolar`, yeni kısıt tipi YOK): her grip için pivottan örnek k'ya YARDIMCI omurga
  s_k (başı pivota, ucu grip'e çakışık); k ≥ 1: Eş Uzunluk(s_0, s_k) + Açı(s_{k-1}, s_k) = adım
  (Açı kısıtı YÖNLÜ → kopyalar katlanmaz). Halka/yay + Eş Yarıçap; yayda uçlar bağlanmaz (Dizi'deki
  BİLİNEN SINIR). Pivottaki grip'in (kendi ucu etrafında döndürülen çizgi) omurgası yok, kopyadaki
  karşılığı pivota çakışık.
- Pivotun karşılığı (kopyalardan ÖNCE aranır): pivottaki bir grip → ona çakışık; yoksa tam (0,0) →
  orijine; yoksa pivotta YARDIMCI bir Point açılır (serbest — kullanıcı ölçülendirebilir).
  `handleRotateMode`: grip yoksa orijine tolerans içindeki dokunuş (0,0)'a oturur.
- Ret: k·adım ≡ 0 (mod 360) olan bir k varsa (kopyalar üst üste) — sahne değişmez. Bağlanamazsa
  kopyalar/omurgalar/pivot noktası geri alınır (Dizi deseni). `kMaxCount` 200.
- UI (`MainActivity.showRotateDialog`): başlık "Döndür"; açı, "Toplam adet (orijinal dahil)"
  (varsayılan 2) ve **"Tam tur: eşit aralık (360° / adet)"** (açı alanını kapatır). Tam turda adım
  native tarafta **double'da 360/adet** (`GLESRenderer::applyRotateValue` → `rotateApplyFullCircle`)
  — 7 delik için elle yazılan 51.429 her kopyada birikerek kayardı (CNC hassasiyeti).
- **BİLİNEN SINIR:** adım her omurga çiftinde AYRI bir açı ölçüsü (6'lı dizide merkezde beş "60")
  — adımı değiştirmek diziyi yeniden kurmayı gerektirir ("eş açı" kısıtı yok). PCD'yi, delik çapını,
  pivotu düzenlemek bütün diziyi taşıyor.

**Cihazda:** 6 delik tek işlemde, hepsi yeşil; merkezler (±38.971142, ±22.5), (0, ±45) — sapma
≤1e-6. PCD 45 → 50 düzenlemesi: (±43.301270, ±25), (0, ±50), hepsi yeşil kaldı.
**Gözlemler (hata DEĞİL):** merkezdeki mor "60" açı etiketleri dış dairenin mavi "60" yarıçap
etiketiyle aynı sayı (renk farklı); dialog açıkken sayısal klavye dialogu yukarı kaydırıyor
(otomasyonda eski koordinata dokunmak dialogu kapattı — kullanıcı için sorun değil).

Test: `test_flange_polar_hole_pattern` (cihazdaki sahne: 6'lı tam tur — konumlar, tam kısıtlılık,
PCD 45→50 ve delik r5→r6 izleme, kaydet/yükle, undo; 7'li tam tur 360/7 tam; 60°×7 reddi;
grip'siz pivotta yardımcı nokta + pivot sabitlenince kopyalar eşit uzaklıkta). **3641 → 3681,
normal + ASan yeşil.** Dialog/ModeDispatcher emülatörde doğrulandı.

### 9. Eğik kanallı bağlantı plakası (80 × 50, köşeler R6, merkezde 30° eğik kanal: merkezler arası 24, genişlik 10, 2026-11-07)
Dikdörtgen → üst köşeler Y eksenine, sol köşeler X eksenine Simetri → 80 / 50. Kanal ekseni: 2 parçalı
çoklu çizgi, ortak nokta orijine Çakışık (çift dokunuş), parçalar Paralel, sağ parça X eksenine Açı 30,
uzunluklar 12 + 12 → yardımcı. Uçlara iki daire → Çakışık ×2 → R5 + Eş Yarıçap → iki kaba kenar çizgisi →
Teğet ×4 → uçlar Nokta Şekil Üzerinde ×4 → Kırp (iç yaylar) → 4 köşe Yuvarlat R6. Sonuç TAM kısıtlı;
teğet uçları (−12.892305, −1.669873) kuramsal değerle ≤2e-6 aynı. Açı 30 → 45 düzenlemesi bütün kanalı
taşıyor (merkezler ±8.485281 = 12·cos45°, uçlar ≤2e-6). Bu turda İKİ hata + bir kozmetik:

**HATA 1 (düzeltildi) — üst üste duran iki nokta Çakışık yapılamıyordu** (`ModeDispatcher::
handleCoincidentMode`). Elle uca konan daire merkezi kanal ucundan 0.6 px ötedeydi; iki dokunuş da EN
YAKIN aynı grip'i seçiyor, aynı grip'e ikinci dokunuş seçimi İPTAL ediyordu → hiçbir sırayla
birleştirilemiyordu (snap açıkken grip'ler TAM üst üste olacağından durum daha da kötü). Artık aynı
grip'e ikinci dokunuşta: orijin/eksen yolu (5. çizim) önce; değilse parmağın altında BAŞKA bir şeklin,
henüz aynı grupta olmayan grip'i varsa onunla birleştirilir; yoksa eski iptal.

**HATA 2 (düzeltildi) — Çakışık, çözümsüz sonucu sessizce kabul ediyordu; TAM KISITLI geometri
kayıyordu** (`CoincidentConstraint::addCoincident`). Önce serbest daire merkezi, sonra tam kısıtlı
kanal ekseninin ucu seçilince donuk ilk deneme daireyi donduruyordu; eksen uca ulaşamıyordu ama açık
küçük (0.06) olduğu için artık MUTLAK eşiğin (1.0) altında kalıp "başarılı" sayılıyordu: orijine pinli
ortak nokta 0.015 kaydı, 12'lik boy 11.998 oldu, çakışıklık bile sağlanmadı, uyarı yok (cihazda ve
sayısal repro'da ölçüldü; ters sırada doğruydu). Teğet (4. çizim) ve Paralel/Eş Uzunluk'taki dersin
Çakışık'a taşınmamış hâli. Artık `solvePairOrReject` deseni: alt-graf anlık görüntüsü, her deneme özgün
geometriden, DONUK denemeler yalnızca `outConsistent` ise başarılı; donmasız son deneme eski ölçütte.

**KOZMETİK (düzeltildi) — panelde "-0.000".** Orijindeki uç float'ta -0.0 kalınca Özellikler paneli
"(-0.000, 0.000)" yazıyordu. `displayValue` (utils/DisplayFormat.h): sıfıra yuvarlanan değer düz 0.

**Gözlemler (hata DEĞİL):**
- Kırp yardımcı çizgileri de KESME SINIRI sayıyor: dairenin içindeki yay iki dokunuşla kırpıldı (önce
  eksen–üst kenar arası, sonra eksen–alt kenar arası). SolidWorks/FreeCAD da böyle.
- Snap VARSAYILAN KAPALI (`snapEnabled = false`) — elle uca konan merkez 0.035 ötede kaldı; Çakışık şart.
- Y ekseni tasarım gereği YEŞİL (köşe rengi 0,1,0); uzak görünümde ince ve soluk göründüğü için
  yakınlaştırınca "renk değişti" sanılabiliyor.
- Yuvarlatmadan sonra "50" etiketi sol kenarın ÜSTÜNE oturuyor (sanal köşeler arası mesafe, ofset 0 —
  1. çizimde belgelenmiş tasarım).
- **Otomasyon notu:** iki parmak (sendevent) bu emülatörde ABS_MT_PRESSURE (0x3a) > 0 olmadan uygulamaya
  ulaşmıyor; `pinch.sh` artık basınç + touch-major gönderiyor.

Testler: `test_coincident_free_circle_onto_fully_constrained_end` (cihazdaki sahne, iki seçim sırası; eski
kodla 4 kontrol düşüyor — sağlama yapıldı), `test_nice_round_down`'a `displayValue`. **3681 → 3695,
normal + ASan yeşil.** ModeDispatcher (hata 1) ve panel emülatörde doğrulandı.

### 10. L bağlantı braketi (yandan görünüş: kollar 60 / 40, et 8, iç köşe R4, dış köşe R12, uçta 2×45° pah, 2026-11-07)
Snap açık, 6 kenarlı kapalı çoklu çizgi (başladığı yerde kaynaklandı) → Yatay ×3 + Dikey ×3 → dış köşe
orijine (çift dokunuş) → 60 / 40 / 8 / 8 → iç köşe Yuvarlat R4 (içbükey köşe sorunsuz, merkez (12, 12)) →
dış köşe R12 (merkez yine (12, 12): yaylar ölçülerin SONUCU olarak eş merkezli; 60/40 orijindeki sanal
köşeye taşındı) → uç Pah 2 → (58, 8)–(60, 6). TAM kısıtlı, değerler kesin. Bu turda İKİ hata + bir kusur:

**HATA 1 (düzeltildi, KULLANICI KARARI) — sağlanamayan ölçü KABUL ediliyor, tam kısıtlı profil bozuluyordu.**
İki yaya ek (ARTIK) Eş Merkezli verilip et kalınlığı 8 → 10 yapılınca (R4/R12 + eş merkezlilik onu 8'e
kilitler) istek kabul edildi: alt "Yatay" kenar 0.29 eğildi, yaylar eş merkezliliği kaybetti, ölçüler
tutmadı, 11/11 şekil YEŞİL kaldı; yalnızca "0.68 birimlik sapma" uyarısı (o da GÖRÜNMEDİ — hata 2).
Başka bir sahnede (yay süpürmesi sabit, uçları iki çizgiye bağlı) çözücü çizgi uçlarını -27 628 /
-63 964'e FIRLATTI. Kök neden: ölçü yolları `solveAndCommitOrReject` (MUTLAK 1.0) + `settleAfterDimension
Change` → `recalculateAll` ile bitiyordu ve onun "geri sarılmaz, uyarır" kuralı (2026-09-04) ölçülere de
uygulanıyordu — o kural "Yeniden Hesapla" MENÜ KOMUTU için konmuştu. Kullanıcıya soruldu: **"Reddet,
geri al"** (kısıt ekleme ilkesiyle aynı; Yeniden Hesapla eskisi gibi).
- `ConstraintSolver::DimensionEditGuard` (uzunluk / yarıçap / sabit nokta / mesafe / açı yolları): işlem
  ÖNCESİ alt-graf anlık görüntüsü + tutarlılık; sonunda `settleOrRestore` — alt-graf artık tutarsızsa
  geometri ve kısıtlar geri, `reportConstraintConflict`. Önceden de tutarsız alt-graf muaf (eski dosyalar).
- Tutarlılık `isSubgraphConsistent`: SAF değerlendirme (buildUnknownVector + evalResiduals, yumuşak satırlar
  hariç; donuk ve serbest süpürme modeli). İLK sürüm solveConstraints'in artığını kullanıyordu — "BURADAN
  çözülebilir mi"yi ölçtü, 1.8 açık kalmış yayı "tutarlı" saydı.
- Sınır: max(1e-5 × açıklık, 2 × FLT_EPSILON × |koordinat| × açıklık) — float tabanı (900'lük koordinatta
  meşru Sabit Nokta 3.9e-3 artık bırakıyor). Ölçek İŞLEM ÖNCESİNDEN (açıklık; koordinat en fazla
  4 × (önceki koordinat + açıklık)) — kaçağın kendisi sınırı şişirmesin.
- `settleAfterDimensionChange` artık ilerleme sürdükçe `recalculateAll`'u yineliyor (≤ 8 tur): artık
  kısıtlı (fazladan ama tutarlı) sahnelerde tek tur erken plato yapıyordu — dizi kopyalarına elle
  Yatay/Eş Uzunluk eklenmiş sahnede boy 50 → 80, 79.9756'da kalıp "aşırı kısıtlı" uyarısı veriyordu;
  şimdi 80.000000.

**HATA 2 (düzeltildi) — değer dialogundan sonra uyarı GÖSTERİLMİYORDU** (`MainActivity`). Uyarı yalnızca
parmak kalkınca soruluyordu; "Uygula" bir dokunuş değil. Ret/sapma mesajı ancak SONRAKİ dokunuşta, bağlamından
kopuk çıkıyordu. `afterValueDialogApplied` (ölçü / Döndür / Sabit Nokta dialogları): 60 ve 400 ms'de sorar.

**KUSUR (düzeltildi) — pah etiketi "%.1f".** 1.25'lik pah "1.3×45°", 2'lik "2.0×45°" görünüyordu; çizim ve
yerleşim AYRI metin üretiyordu. Artık `ConstraintHitTester::dimensionLabelText` (tek kaynak, kDisplayDecimals).

**Gözlemler (hata DEĞİL):** ARTIK bir kısıt (eş merkezli yaylara Eş Merkezli) sessizce kabul ediliyor —
FreeCAD "redundant" der; zararı ancak çelişkili bir düzenlemede çıkıyordu, o artık reddediliyor. Ekrana
sığdırınca 60 / 40 ölçü çizgileri profilin İÇİNE düştü (uzak görünümde dışarıdaydılar) — etiket yerleşimi.
Kontrol dışı bir kaydırma: araç şeridi KAPALIYKEN şerit hizasında yapılan sürükleme tuvali kaydırır (otomasyon).

Testler: `test_bracket_thickness_edit_conflicting_with_concentric_is_rejected` (cihazdaki sahne; eş merkezli
→ ret + geometri aynen; eş merkezsiz → iç yay (12, 14)), `test_chamfer_label_uses_display_decimals`;
`test_unsatisfiable_dimension_warns_without_rolling_back` kullanıcı kararına göre güncellendi (ret, geometri
aynen). Eski kodla 7 + 2 kontrol düşüyor (sağlama yapıldı). **3695 → 3712, normal + ASan yeşil.** Uyarı
gösterimi ve pah etiketi emülatörde doğrulandı.

### 11. U çentikli tutucu plaka (60 × 40, üstte 20 genişlik × 15 derinlik çentik, taban R10; sağ yarı çizilip aynalandı, 2026-11-07)
Sağ yarı: 4 kenarlı çoklu çizgi (orijinden) + Yay (merkez → başlangıçtan bitişe sürükleme; bitiş snap ile çizgi
ucuna) → ilk uç orijine (çift dokunuş) → Yatay ×2 + Dikey ×2 → yay ucu–çizgi ucu Çakışık (üst üste duran
grip'ler, 9. çizimin düzeltmesiyle tek hamlede) → yay merkezi ve başlangıcı Y eksenine (Nokta Şekil Üzerinde) →
Teğet (yay–iç kenar) → 30 / 40 / 20 / R10 / 15 → TAM kısıtlı. Beş şekil tek tek Y eksenine Aynala.
**Yeni hata YOK.** Derinlik 15 → 18: iki yay da (0, 22)'ye, uçlar bağlı, hepsi yeşil.

**Gözlemler:**
- Aynalanan YAY beyaz kaldı: Aynala yayda yalnızca merkez (simetri) + Eş Yarıçap bağlıyor, UÇLAR serbest
  (Dizi/Aynala'daki BİLİNEN SINIR — sürüklemede donuk süpürme). Sol yayın başlangıcını sol iç kenarın ucuna TEK
  Çakışık (çift dokunuş) bağlayınca bütün parça yeşil oldu ve düzenlemeler doğru. İyileştirme fikri (kullanıcıya
  sorulmadı): Aynala, kaynağın grip'i ZATEN aynalanmış bir şeklin grip'ine çakışıksa kopyalar arasında da
  çakışıklık kurabilir (çizgilerde simetri bunu zaten sağlıyor, yayda sağlamıyor).
- Yay aracı jesti: merkeze DOKUN, sonra başlangıçtan bitişe SÜRÜKLE. Başlangıca ayrı dokunmak sıfır boyutlu
  yay olarak sessizce eleniyor (araç bir sonraki dokunuşu yeni yayın merkezi sayıyor).
- İki parmakla yakınlaştırmanın ilk parmağı bir eksene denk gelirse eksen SEÇİLİYOR (Seç modunda "eksene
  dokun = seç"); bir dokunuşla kalkıyor.

### 12. Conta (50 × 30 dış profil, köşeler R5, içte 3 mm öteleme, 2026-11-07)
Dikdörtgen → Y/X eksenine Simetri → 50 / 30 → 4 köşe Yuvarlat R5 (sanal köşeli) → TAM kısıtlı. Sonra Öteleme 3.

**EKSİK ÖZELLİK (kullanıcı kararıyla eklendi) — ZİNCİR + KISITLI ÖTELEME.** Öteleme dokunulan TEK şeklin
bağımsız, kısıtsız kopyasını üretiyordu: conta için 8 dokunuş, 8 kopuk parça, ~20 elle kısıt; dış ölçü
değişince iç kontur yerinde kalıyordu. Aynala/Dizi/Döndür kopyaları kısıtlıydı, Öteleme değildi. Kullanıcıya
soruldu: **"Zincir + kısıtlı"** (2026-08-23'teki "bağımsız kopya" kararının yerine).
- `OffsetTool::offsetAt` (çizgi/yay): dokunulan şeklin uçlarından ÇAKIŞIKLIK gruplarıyla yürünüp bağlı
  zincir toplanır (dal → o uçta dur; yardımcı geometri ayrı zincir); kapalı/açık ayırt edilir.
- Taraf: dokunulan şekilde yürüyüş yönünün solu/sağı. Çizgi o tarafa; yay ileri (CCW) yürüyüşte sol =
  merkez tarafı.
- Köşeler: teğet birleşimde öteleme uçları zaten üst üste; keskin çizgi–çizgi köşede ötelenmiş doğruların
  KESİŞİMİ; yay içeren keskin köşe v1'de reddedilir (mesajla).
- Kısıtlar: uçlar çakışık; çizgi asıla Paralel; yay Eş Merkezli; asılda teğet olan birleşim kopyada da Teğet;
  mesafe (nokta–çizgi) keskin köşelerle ayrılan her bölümün İLK çizgisinde — teğet zincirde TEK ölçü.
  Tutturulamazsa kopyalar geri alınır. Tek Geri Al adımı.
- Halka: eski davranış + Eş Merkezli (yarıçap serbest — ötelemeyi taşıyacak kısıt tipi yok).
- **BİLİNEN SINIRLAR:** açık zincirin uç kopya uçları serbest; keskin köşeli zincirde her bölümün kendi
  mesafe ölçüsü var (dikdörtgende 4).
- **Yay yarıçapı sıfıra inince (KULLANICI KARARI 2026-11-07: "mevcut haliyle kalsın"):** yay HİÇBİR aşamada
  kaldırılmaz. İlk ötelemede yeni yarıçap ≤ `kTrimEps` (1e-3) ise işlem tümüyle reddedilir (conta R5: 4.99 →
  R0.01 kabul, 4.999 ve üstü ret). Sonradan mesafe ölçüsü düzenlenirken çözücü R0.001'e kadar kabul eder,
  5 ve üstü DimensionEditGuard ile reddedilir (geometri yerinde). CAD'deki davranış (yay kaybolur, köşe
  keskinleşir — kullanıcı "daha tutarlı" dedi) bilinçli olarak YAPILMADI: zor kısmı, mesafe sonradan
  değişince yayın kaybolup yeniden oluşması (profilin yeniden kurulması gerekir). Küçük tutarsızlık
  (tam 0.001 ilk ötelemede ret, düzenlemede kabul) da olduğu gibi bırakıldı.
- Bilinçli davranış değişikliği: `test_offset_creates_no_constraints` (artık Paralel + mesafe) ve
  `test_chained_fillet_offset_mirror` (yay ötelemesi zinciri öteler: +3 şekil) güncellendi.

**Cihazda:** üst kenara içten TEK dokunuş → 8 parça, iç kontur 44 × 24 / R2, hepsi yeşil, tek "3" ölçüsü.
Dış genişlik 50 → 60: iç kenarlar ±27, iç yay merkezleri ±25 (tam).

Testler: `test_gasket_chain_offset_is_constrained` (cihazdaki sahne: geometri, tam kısıtlılık, tek mesafe,
50 → 60 ve öteleme 3 → 4 izleme, tek Geri Al), `test_offset_sharp_rectangle_chain` (keskin köşeler kesişimde).
Eski kodla 11 kontrol düşüyor. **3712 → 3729, normal + ASan yeşil.**

### 13. Üçgen takviye (60 × 40 dik üçgen, içte 8 mm zincir öteleme, iç köşeler R2, dış köşeler R3, 2026-11-07)
Snap açık, 3 kenarlı kapalı çoklu çizgi (ikinci tepe 45° açı snap'ine yapıştı, Dikey düzeltti) → dik köşe
orijine → Yatay + Dikey → 60 / 40 → alt kenara içten tek dokunuşla Öteleme 8: dar (33.7°) köşeler dahil üç
keskin köşe kesişimde, (33.577793, 8) — kuramsal 33.577795; 3 mesafe ölçüsü (keskin zincir) → 3 iç R2 +
3 dış R3 Yuvarlat (öteleme mesafeleri kırpılan uçlardan sanal köşelere taşındı), hepsi yeşil.

**HATA (düzeltildi) — büyük bir eskizde ölçü düzenlemesi 1e-4 hata bırakıyordu.** Dış kenar 60 → 70: alt kenar
y = 0.0001, öteleme 8.000092, yay R2.000057 (binde birin altında ama önceki çizimlerin 1e-6'sından 100 kat
kötü). "Yeniden Hesapla" her turda yalnızca ~%20 iyileştiriyordu. Kök neden: Paralel artığı sinθ × La × Lb
(UZUNLUK²), öteki bütün satırlar uzunluk biriminde. Düzenleme öncesinde bile dış/iç hipotenüs Paralel satırında
1e-4 float gürültüsü vardı (72 ve 32'lik çizgide 4.5e-8 rad); norm 2.8e-4 tabanında kaldı, "ilerleme %5'ten
az" ölçütü geometri hâlâ düzelirken çözümü kesiyordu ve satır ağırlıkları kötü koşullanmıştı.
- Statik çözümde Paralel artığı artık sinθ × √(La·Lb) (UZUNLUK birimi): aynı düzenleme 4e-9.
- SÜRÜKLEMEDE eski ölçek KALDI (`ConstraintSystem::dragging`, solveConstraints doldurur): uzunluk biriminde
  dizi kopyası sürüklenirken eklem 7e-3, adım 0.086 açılıyordu (kare başına tek çözüm o sertliğe dayanıyor;
  `test_array_of_joined_line_keeps_joint_and_copy_is_independent`).

**Gözlem:** Ekrana sığdırınca 60 / 40 ölçü çizgileri yine profilin İÇİNE düşüyor (10. çizimdeki gibi).

Test: `test_gusset_edit_converges_precisely` (cihazdaki sahne; eski ölçekle 2 kontrol düşüyor).
**3729 → 3735, normal + ASan yeşil.** Cihazda 60 → 70: mesafeler 8.000000–8.000001, yaylar 2.000000 / 3.000000.

### 14. Elipsli kapak plakası (80 × 50, köşeler R5, ortada 40 × 20 elips, 4×Ø6 delik ±32 / ±17, 2026-11-08)
**EKSİK ÖZELLİK (kullanıcı kararıyla eklendi) — ELİPS YARI EKSEN ÖLÇÜSÜ.** Elipsin boyutu yalnız parmakla veriliyordu
(rx 29.722, ry 14.815); binde bir hassasiyet imkânsızdı. Kullanıcı seçti: **yalnız Rx/Ry ölçüsü**, kopyalama araçları elips
desteği kapsam dışı (hâlâ mesajla reddediyorlar).
- Yeni kısıt tipi YOK: `GC_RADIUS` + `gripA = RX_POINT / RY_POINT` (çözücü kanalı 2 / 3). `addRadius(elips)` hâlâ reddedilir,
  giriş `addEllipseAxis`.
- Yarıçap aracı: elipste dokunulan yer hangi eksene (normalize) yakınsa o yarı eksen — yan = Rx, üst/alt = Ry.
- Değer YARI eksendir (40 genişlik için Rx 20). Dialog başlığı "Elips yatay/dikey yarı ekseni (Rx/Ry)"; panelde "Yarı Eksen Rx/Ry".
- Ölçü çizgisi merkezden eksen ucuna; etiket sürüklenince eksenin öteki yarısına geçer (aday: iki yarı).
- JSON gripA'ya RX_POINT/RY_POINT eklendi. Ölçülü eksenin tutamacını sürükleme `isEllipseAxisLocked` ile engelleniyor.
- Çözücü geri yükleme yolu elipste gövde + rx/ry tutamaçlarını güncellemiyordu, düzeltildi.

Test: `test_ellipse_axis_dimensions`. **3735 → 3771, normal + ASan yeşil.**

**Cihazda (emülatör):** elips merkezi orijine + Rx 20 / Ry 10; dikdörtgen köşeleri eksenlere 40 / 25; 4 köşe Yuvarlat R5; 4 delik R3 + 32 / 17.
15 şeklin tamamı yeşil, değerler tam (delikler ±32.0, ±17.0; yay merkezleri ±35, ±20). Ölçülü Rx tutamacı sürüklenince "Kısıtlamalar birbiriyle
çelişiyor" ile 20'de kaldı, ölçüsüz Ry sürüklendi (kontrol: 11.11 → 16.44). Bitmiş plakada Rx 20 → 25: yalnız rx değişti; 25 → 20: bit bit aynı. Yeni hata yok.

**Otomasyon notları:** ölçü dialogundan sonra uygulama SELECT'e döner (her ölçü için araç yeniden seçilmeli). Tutamaç sürüklemeden önce boşa dokunup
seçimi temizle; önceki seçim dururken sürükleme tutamacı yakalamıyor (uygulama davranışı mı betik mi araştırılmadı).

### 15. Üç kollu flanş (Ø50 göbek, 3 × R12 kol, kol merkezleri orijine 30, R10 geçişler, Ø20 + 3×Ø10 delik, 2026-11-08)
Göbek + üst kol (Y eksenine Çakışık, 30) → Döndür tam tur 3 adet → Kırp (her kolda omurganın iki yanı ayrı: yardımcı omurga da kesici) →
6 × Yuvarlat R10 → 4 delik (merkezler Çakışık). 19 şekil yeşil; yarıçaplar 1e-6, uç eklemler ≤ 3e-6, R10 merkezleri kuramla aynı.

**HATA (düzeltildi) — çözümü olan büyük ölçü düzenlemesi "çelişiyor" diye reddediliyordu.** Kol mesafesi 30 → 33 ret; ±1'e kadar geçiyordu,
0.5'lik adımlarla 36 ve 24'e gidiliyordu. Çelişki değil yakınsama. `addLength/addRadius/addEllipseAxis/addDistance` artık VAR OLAN ölçüde doğrudan
deneme tutmazsa eski değerden yeniye uyarlamalı adımlarla gidiyor (`addWithContinuation`); varılamazsa geometri ve kısıtlar geri. Masaüstünde sınır
matematikle örtüşüyor: 56 kabul / 58 ret (üst sınır 57), 14 kabul / 12 ret (alt sınır 13). Açı ölçüsüne ve YENİ eklenen ölçüye uygulanmadı.

**Süre tavanı (`continuationBudgetMs` = 2000):** ilk sürümde imkânsız 60 emülatörde ANR yaptı (çözüm sahne kilidi altında). Süre dolunca "tek seferde
hesaplanamadı, küçük adımlarla" mesajı. **Telefonda (SM-S938B) ölçüldü:** optimizasyonsuz debug APK'da 30 → 33 tavana takıldı (yerel kod -O0); yerel kodu
-O2 derlenmiş debug imzalı APK'da 33, 30, 45 uyarısız uygulandı, 60 reddedildi (ölçü yerinde, ANR yok). Release imzası tanımlı değil, gerçek release APK ölçülmedi.
**BİLİNEN SINIR:** Android Studio'nun normal debug derlemesinde ve yavaş emülatörde büyük düzenlemeler tavana takılabilir (1'erlik adımlar geçiyor).
Adımlı sonuçta eklemler 9e-5'e kadar açılabiliyor (33'te ölçüldü; binde birin altında, 1e-6 düzeyinden kötü).

Test: `test_large_dimension_edit_steps_to_solution` (cihazdaki sahne). **3771 → 3830, normal + ASan yeşil.**
Otomasyon: `while read` içinde adb stdin yutar, `for` kullan. Çakışık/Kırp/Yuvarlat sonrası panel açık, mod yapışkan.

**HASSASİYET (düzeltildi, 2026-11-08) — yay-yay teğet ekleminde birinci mertebe satırı yoktu.** Flanşta her ölçü düzenlemesi 2.7e-4 artıkta kalıyordu (eklem
boşluğu 9e-5, geçiş merkezi 35'ten 9e-5 sapma); adımlamadan bağımsız (tek adımlık 30 → 31'de de aynı), Yeniden Hesapla düzeltmiyordu. Tür tür çıkarma: yalnız Teğet
(12 adet) çıkınca artık düştü. Neden: `arcTangentJoints` yalnız yay-ÇİZGİ eklemi içindi; yay-yay eklemde uç kayması ikinci mertebedeydi. Yeni
`ConstraintSystem::arcArcTangentJoints`: ortak ucun merkezler doğrusuna dik uzaklığı. Sonuç: artık 5e-7, eklem 3e-6 (float gürültüsü), geçiş merkezi 1e-6; masaüstünde
33'e düzenleme 345 → 130 ms, 56: 2507 → 1019 ms, çözümsüz 60: 3210 → 123 ms. Regresyon testinin toleransı 2e-3 → 2e-5. 3830 test, normal + ASan yeşil.
Telefonda (SM-S938B, normal -O0 debug APK): 33, 30, 36 uyarısız, sapma 1.4e-6, eklem 3-5e-6, ANR yok. Bu derlemede 45 ve imkânsız 60 2 sn tavana takılıyor (mesaj "tek seferde hesaplanamadı"; sahne bozulmuyor).

### 16. Açık ağızlı anahtar (baş R20, sap 16 genişlik, uç R8 merkezi orijine 100, ağız 17 genişlik / 15° eğik, R6 geçişler, 2026-11-09)
Ölçüler bizim belirlediğimiz deneme parçası (gerçek bir resimden değil). Baş merkezi orijine Çakışık, uç merkez Y ekseninde + dikey 100; sap çizgileri Dikey + uç daireye Teğet,
üst uçları Nokta Şekil Üzerinde; ağız polyline + Paralel + taban 90° + sap çizgisiyle açı + orijinden nokta-çizgi mesafeleri 8.5 / 8.5 / 2; Kırp; 2 × Yuvarlat R6.
10 şekil yeşil. Sap x = ±8.0, açılar 15.0 / -75.0, R6 merkezi (±14, 21.9089; kuram √480, sapma 1e-6), eklemler ≤ 1e-6.

**HATA (düzeltildi) — ikiye bölünen dairenin merkez ölçüsü iki parçaya kopyalanıyordu.** Baş dairesi iki kez kırpılıp iki yaya bölününce dikey 100 ölçüsü iki yayda birden kaldı (ekranda iki "100").
Parça merkezleri orijinde sabit, ölçülerden biri 110 yapılınca öteki 100'de kaldığı için "Dikey mesafe ayarlanamıyor; başka kısıtlamalarla çelişiyor" reddi geliyordu.
Sebep: `TrimTool` 7c, grip'e bağlı kısıtı "aynı konumda grip'i olan HER parçaya" taşıyor; merkez her parçada aynı noktada. Düzeltme: merkeze bağlı kısıt ilk parçada kalır, öteki parçaların merkezi ona Çakışık bağlanır.
Test: `test_trim_split_circle_keeps_single_center_dimension` (düzeltmeden önce 4 kontrol düştü). **3830 → 3842, normal + ASan yeşil.**
Emülatörde: kopyası JSON'dan elle çıkarılmış bitmiş sahnede 100 → 110 kabul, uç merkez ve sap uçları 110.000000, baş ve R6 yerinde. Kırp yolu cihazda yeniden çizilerek sınanmadı (yalnız testte).
**BİLİNEN SINIR:** düzeltmeden önce kırpılmış, kayıtlı dosyalardaki kopya ölçüler yüklemede onarılmıyor; bir kopyanın silinmesi gerekir.

**Köşe oluşturmayan çizgilerde açı küçük yandan + adımlı açı düzenlemesi (kullanıcı isteği, 2026-11-09).** Ağız kenarı ile sap çizgisi arasında dialog 165 öneriyor, 15 reddediliyordu; kullanıcı: "insan küçük olan açıyı vermek ister". Negatif giriş bilinçli olarak AÇILMADI.
- `AngleConstraint::linesFormNoCorner`: kesişim bir çizginin İÇİNDEYSE ya da iki çizginin kesişime uzaklıkları eşit DEĞİLSE köşe yoktur (eşitlik toleransı boylara oranlı). Dokunan, Yuvarlat'lı, Pah'lı köşeler (teğet boyları eşit) köşedir; iç açıları katlanmaz (V-blok 135 / 45 farklı açılardır, `180 − değer` denenmez).
- İlk ölçüt "kesişim segmentin içinde" yetmedi: ağız ~30°'yi geçince kenar sap çizgisini kesmiyor, etiket 135'e sıçrıyor, sonraki girişler ağzı ayna konumuna götürüyordu (test yakaladı).
- Gösterim: `constraintAngleWedge` geniş yanı küçük yana çevirir (etiket, yay, düzenleme dialogu); yeni ölçü önerisi `displayLineLineAngleDeg`.
- Giriş: `addAngleFromUser` (dialog yolu; `addAngle` değişmedi). Gösterilen yan katlıysa 90'dan küçük değer küçük yana ait; tutmazsa öteki yan, o da tutmazsa adım adım. `gc.value` ham kalır (195).
- Adımlama: `DimensionalConstraints::stepToValue` (ölçülerle ortak döngü). Başlangıç HAM `gc.value` değil şu anki iç açı; yeni eklenen açıya da uygulanır, 2 sn tavan ortak.
- Ret mesajı: "80° verilemiyor; şu an 15° (diğer yan 165°). Bir kısıtı kaldırın."; süre dolunca "tek seferde hesaplanamadı".

Testler: `test_angle_of_crossing_lines_uses_the_small_side`, `test_large_angle_edit_steps_to_solution` (cihazdaki anahtar: 30, 45, 60, 80, 15; açı, etiket ve 8.5/8.5/2 ölçüleri tam). **3842 → 3882, normal + ASan yeşil** (ASan'da 250 daireli süre testi bir ara yük altında bir kez düştü, tek başına geçti).
Emülatörde (-O0 debug): 15 etiket, 15→20 ve 15→30 uygulandı (kenar 30.0000), 15/165 gidiş-dönüş sapması 3.8e-6. 15→80 **2 sn tavanına takıldı** (dürüst süre mesajı, çizim yerinde, ANR yok); masaüstü testte 80 çözülüyor. Gerçek çözümsüzlükte ret mesajı testte doğrulandı. Telefonda -O2/release ölçülmedi.

**Release imzası (2026-11-09):** `app/build.gradle.kts` imzayı git dışındaki `local.properties`'ten okur (`RELEASE_STORE_FILE/STORE_PASSWORD/KEY_ALIAS/KEY_PASSWORD`; yoksa imzasız). Release'te `run-as` yok: sahne `/sdcard/Documents`'a konup "Dosyadan Aç" ile açılır, sonuç aynı dosyadan okunur. Debug ile imza farklı, geçiş kaldırma gerektirir (uygulama verisi silinir).
**Süre ölçümü, emülatör release (x86_64):** Uygula → ekran değişimi. Anahtar açı 15→80 kabul (~1.8 sn, tam 80.0000), 80→15 kabul (~2.1 sn). Flanş kol mesafesi 30→33 ve 33→30 kabul (~1.1 sn); 30→45 ve imkânsız 30→60 2 sn tavanına takıldı ("tek seferde hesaplanamadı", değer 30'da, ANR yok). 
**Süre ölçümü, telefon release (SM-S938B, 2026-11-09):** anahtar açı 15→80 ve 80→15 kabul (≤0.62 sn, tam açı). Flanş kol mesafesi 30→33, 33→30 kabul (≤0.8 sn), 30→45 kabul (~1.7 sn), imkânsız 45→60 "çelişiyor" reddi (~1.4 sn, değer 45'te). ANR yok. 2 sn tavanına takılan olmadı; tavan telefonda release için yeterli.

**Otomasyon notları:** Yapışkan moddan (Yuvarlat vb.) boş alana dokunmak çıkarmıyor; panel açıkken geri tuşu yerine yeniden açılış SELECT'te başlatıyor (panel kapalıyken geri tuşu açılış ekranına çıkar). Ölçü etiketi çift dokunuşla açılır, iki `input tap` tek `adb shell` içinde verilmeli. Şerit kaydırmadan önce şeridin açık olduğu doğrulanmalı (yoksa tuvale çizer). Toast'ı yakalamak için ekranı hemen al.

### 17. Kanallı montaj rayı (120 × 30, köşeler C3, 4 × 8 genişlik / 20 boy kanal, adım 28, 2026-11-09)
Ölçüler bizim belirlediğimiz deneme parçası. Dikdörtgen + 120/30 + köşe eksenlere 60/15; 4 × Pah 3 (dış ölçüler sanal köşelere taşındı). Kanal: iki halka + iki çizgi, merkezler X ekseninde, Eş Yarıçap, 4 Teğet, uçlar halkada, iç yarılar Kırp, sonra x −48 / R4 / 12. Dizi her parça için ayrı (4 kez, adet 4, adım 27.963 → 28).
Sonuç: 8 yay merkezi ve 8 çizgi 28 adımla tam, yay-çizgi uç boşluğu 5e-7. Asıl kanalda R4 → R5: bütün kopyalar 5, çizgiler y = ±5, uç boşluğu 3 hanede 0.000. Yeni hata yok.

**Dizi: kapalı profil tek işlemde (kullanıcı isteği, 2026-11-09).** Dokunulan şekil kapalı bir profilin parçasıysa bütün profil çoğalır, tek adım ölçüsü olur; açık çizgi, nokta, halka eskisi gibi. Arayüz değişmedi, dialog başlığı "Dizi: toplam adet (4 parçalı profil)".
- `ArrayTool.cpp closedProfile`: Çakışık grubuna değil KONUMA bakar (Kırp sonrası eklemler teğet + nokta-şekil üzerinde olabiliyor); tolerans parça boyuna oranlı; dal varsa profil sayılmaz.
- `linkArray`: omurgalar tek `step` paylaşır. Kopya içi eklemler Çakışık: yay uçları böylece kapanır, kopya yaylar tam kısıtlı (yeşil) olur (tek yay dizisinde eski sınır duruyor).
- `kMaxCount` artık üretilen toplam şekil (parça × adet).
- Serbest profilde sürükleme ilk sürümde 7/10 kare reddediyor, uçlar 0.2 açılıyordu: kopyada çizgi uçları hem omurgayla hem eklemle bağlıydı (fazla belirleme). Yaya teğet bağlanan çizgi ucunda omurga YOK, kopya içi teğetler de kuruluyor. Sonuç (simülasyon, 10 kare): çizgi gövdesi ve ucu 0 ret, boşluk 5e-4; yay merkezi 2-3 ret (emülatörde parmakla geçti, uç boşluğu ≤ 0.001, bütün kanallar izledi). Yay ucu sürükleme dizisiz profilde de 8/10 ret: bu dizi kaynaklı değil, eski sınır.

**HATA (düzeltildi) — küçük yayda merkez yerine uç seçiliyordu.** `Arc::hitTest` ilk isabeti döndürüyor, en yakın karşılaştırması yalnız şekiller arasındaydı; R4 yayda uç (4 birim) 5 birimlik toleransa girip merkezi gölgeliyordu. `ShapeRepository::nearestGripOf` şeklin tüm grip'lerine bakıyor; `findNearestGripSkippingBodies` (8 çağrı yeri) bunu kullanıyor.

Testler: `test_array_closed_profile_as_one`, `test_nearest_grip_prefers_center_of_small_arc`. **3882 → 3945, normal + ASan yeşil.**
Emülatörde: tek dokunuş → 4 kanal, tek ölçü, kopya yaylar yeşil; adım 28.061 → 28 merkezler −48…48 tam; R5 → R4 tüm kanallar, uç boşluğu 3 hanede 0; merkeze dokunuşta Dikey Mesafe 0.000. Takılma yok; dizi süresi ölçülemedi.
**Gözlem:** ~800 ms basılı sürükleme yay merkezi üzerinde uzaktaki bir pah etiketini (3×45°) kaydırdı; 250 ms'lik sürükleme merkezi tuttu. Uzun basmada etiket isabet alanı araştırılmadı.

**Kalan gözlem:** kopya yaylar tek yay dizisinde hâlâ yeşil değil (bilinen sınır).

**Otomasyon:** yapışkan moddan çıkış: panel kapatılıp geri tuşu açılış ekranına çıkana kadar basılır, kart yeniden açılır (SELECT + ekrana sığdırılmış görünüm).

### 18. Aynalı braket (yarım profil: taban 40, yan 15, tepe 15 / yükseklik 40, R6 geçiş; Y eksenine aynalı, Ø16 delik, 2026-11-09)
Ölçüler bizim belirlediğimiz deneme parçası. Polyline + Yatay/Dikey + ölçüler + Yuvarlat R6 → 5 parça ayrı ayrı Aynala (Y ekseni).

**HATA (düzeltildi) — ölçü değişince aynadaki yayın ucu kopya çizgiden ayrılıyordu.** Taban 40 → 50: kopya yay ucu (−17.32, 38.24) yerinde, kopya çizgi ucu (−16.56, 38.88): 0.99 açıklık, uyarısız, üstelik aynalama anında her şey doğru görünüyor. Eski "yay uçları bağlanmıyor" sınırının gerçek sonucu. `MirrorTool closeMirrorJoints`: orijinalde konum olarak birleşen parçaların kopyaları arasına Çakışık, orijinalde teğetse Teğet; teğet eklemde çizgi ucunun simetrisi kaldırılır (Dizi'deki fazla belirleme dersi). Kopya yay tam kısıtlı (yeşil) oluyor.
Test: `test_mirror_profile_keeps_arc_joints`; `test_mirrored_tangent_chain_stays_tangent_and_can_be_rejoined` yeni davranışa uyarlandı (kopyalar artık kendiliğinden bağlı). **3945 → 3993, normal + ASan yeşil.**
Emülatörde (arayüzden aynalama): 50 → 40 ve R6 → R9: kopya yay simetrik, uç boşluğu 2e-6, yeşil.
**BİLİNEN SINIRLAR:** düzeltmeden önce aynalanmış kayıtlı dosyalar onarılmıyor (yeniden aynalanmalı). Serbest aynalı profilde sürükleme (10 kare simülasyon, test_mirror_profile_drag_keeps_symmetry): gövde, uç, yay merkezi, kopya taraf 0 ret, boşluk ve simetri < 1e-2. **Yay ucu** bilinen sınır: 3/10 ret; emülatörde parmakla reddetmedi ama kopyada R 5.694 / 5.715, merkez y 34.019, uç boşluğu 0.01 kaldı (yalnız ölçüsüz yay ucu sürüklenince).

**Aynala: bağlı zincir tek dokunuşla (kullanıcı isteği, 2026-11-09).** `MirrorTool::mirrorProfileAt` (arayüz yolu; `mirrorAt` tek parça kaldı). `ArrayTool::connectedChain` konumla iki yöne yürür: dallanmada kesilir, eksene değen uçtan geçilmez; eksen üzerindeki çizgi aynalanmaz, zaten aynalı parça atlanır (tekrar dokunmak çift kopya üretmez). Geri al tek adım. Dizi'den farkı: kapalı değil açık zincir (yarım profil uçları eksende).
Emülatörde: yarım profilde tek dokunuş 5 parça, ikinci dokunuş değişiklik yok. Telefona (SM-S938B) güncel release kuruldu.

### 19. Radyal kanallı disk (Ø100, Ø20 delik, 3 × kanal R4 / yay merkezleri 20 ve 35, 120° dairesel dizi, 2026-11-10)
Ölçüler bizim belirlediğimiz deneme parçası. İki halka orijinde (R50/R10); kanal 2 yay + 2 çizgi, merkezler X ekseninde, Eş Yarıçap, 4 Teğet, R4, merkezler Y eksenine 20 / 35 → tam kısıtlı. Sahne çözücüyle üretilip autosave'e yüklendi, Döndür arayüzden yapıldı.

**Döndür: kapalı profil tek işlemde (Dizi/Aynala ile tutarlı).** Önce sayısal repro: parça parça 4 Döndür → eklemler kapalı ama 12 parçadan 8'i yeşil (4 kopya yay eksik kısıtlı), 4 ayrı işlem. Artık dokunulan şekil kapalı profilin parçasıysa bütün profil döner.
- `ArrayTool::closedProfile` / `hasTangentBetween` / `ProfilePart` artık public (Dizi ve Döndür ortak).
- `RotateTool::rotateAt`: parça × adet kopya (`rotatedCopy`), her parçaya `linkPolar` (grip listesi parametre); yaya teğet bağlanan çizgi ucuna omurga YOK; kopya içi eklemler Çakışık + Teğet. `kMaxCount` = üretilen toplam şekil.
- Dialog başlığı "Döndür (4 parçalı profil)"; Dizi/Döndür dialogunda vurgu bütün profil.

**HATA (düzeltildi) — Döndür Geri Al geçmişine ara durumlar yazıyordu.** Orijin pivotunda her omurga başı `addCoincidentToAxis` ile bağlanıyor, o da `pushState` çağırıyor: 3'lü kanal dizisi 7 ara durum yazıyordu, Geri Al yarı bağlı kopyalara dönüyordu (8. çizimdeki flanşta da vardı). `HistoryBatch` (HistoryManager.h, `HistoryState::suspendDepth`): kapsam boyunca pushState yazmaz; Döndür sonunda tek pushState. Kullanıcı yolundaki `addCoincident`/`addCoincidentToAxis`'i çağıran başka düzenleme aracı yok.

Testler: `test_rotate_closed_profile_as_one` (tek işlem, 12 parça yeşil, 120°/240°, R4→R5, 35→40, tek adım geri al, açık çizgi tek, sınır), `test_rotate_profile_drag_keeps_joints`. **3993 → 4028, normal + ASan yeşil.**
Emülatörde (debug): başlık doğru, tek işlemde 3 kanal hepsi yeşil; merkezler (−10, ±17.320509), (−17.5, ±30.310888), boşluk 3e-6. Etiketten R4 → R5: bütün yaylar 5.000000, boşluk 2e-6. Tek Geri Al bütün diziyi kaldırdı.
**BİLİNEN SINIRLAR / GÖZLEMLER:**
- Serbest (ölçüsüz) dairesel profil sürüklemesinde kare kalıntısı: boşluk 0.026, kutupsal sapma 0.08 (çizim boyunun 1e-3'ü, `kDragConvergedRatio` içinde; ret yok). "Yeniden Hesapla" 1e-6'ya kapatıyor. Eski parça parça dizide boşluk 0.06-0.21 idi.
- Adım her omurga çiftinde ayrı açı ölçüsü: kanal dizisinde ekranda 4 tane "120" (2 yay merkezi × 2 adım), kalabalık görünüyor.
- Uygulama yeniden açılınca (autosave yüklemesi) geri al geçmişi sıfırlanıyor (tasarım).
- Otomasyon: sayısal klavye açılınca dialog yukarı kayar (adet alanı y≈963, Tam tur ≈1063, Uygula ≈(878,1180)).

### 20. Kam (armut) profili (taban R25 orijinde, burun R10 Y ekseninde 45 yukarıda, iki dış teğet, iç yaylar kırpılmış, 2026-11-10)
Ölçüler bizim belirlediğimiz deneme parçası. Yeni olan: FARKLI yarıçaplı iki daireye ortak dış teğet (önceki çizimlerde teğetler eşit yaylara ya da dikey çizgilere kuruluydu).
Sahne (ölçülü iki halka + elle yaklaşık iki çizgi) çözücüyle üretilip yüklendi; 4 Teğet, 4 Nokta-Şekil-Üzerinde, 2 Kırp, 45 → 50 arayüzden.
Sonuç: 4 parça yeşil; 50'de teğet noktaları (±23.84848, 7.5) / (±9.53939, 53.0), kuramla (s = (R1−R2)/d) 5 hanede aynı. Çözücüde yeni hata yok.
Test: `test_cam_profile_unequal_tangents` (45 → 50, R10 → R12, R25 → R30 her adımda kuramla; teğet sırası çizgi/halka ve halka/çizgi). **4028 → 4055, normal + ASan yeşil.**

**HATA (düzeltildi, arayüz) — moddan çıkınca şeritteki araç düğmesi mor kalıyordu.** Teğet modunda ıskalanan dokunuş (yapışkan olmayan mod → SELECT, tasarım gereği) paneli kapatıyor ama `clearActiveButton()` yalnız alt çubuk düğmelerini temizliyordu. Panel yeniden açılınca Teğet mor (etkin) görünüyor, oysa mod SELECT: dokunuşlar şekil seçiyor, teğet kurulmuyor, hiçbir uyarı yok. Cihazda yaşandı (dördüncü teğet "uygulanmadı" sanıldı).
İkinci sorun aynı yerde: `setActiveConstraintButton` şeridin BÜTÜN düğmelerini beyaza boyuyordu, yani bir kısıt aracı seçilince açık olan Snap/Izgara/Ortho/Yardımcı Göster "kapalı" görünüyordu.
Düzeltme (`MainActivity.kt`): `activeToolButton` + `activeToolMode`; `setActiveToolButton` yalnız önceki araç düğmesini beyaza çevirir (toggle'lara dokunmaz); `setMode` (ve Kutu Seç'in doğrudan SELECT geçişi) `syncToolHighlight()` çağırır: mod değiştiyse vurgu kalkar. Kısıtlama, Ölçü ve Düzenleme şeritleri ortak.
Emülatörde: Yardımcı Göster açıkken Çakışık seçildi → ikisi de mor; boş alana dokunuldu → panel yeniden açılınca Çakışık beyaz, Yardımcı Göster mor.
**Otomasyon:** Çakışık modunda "boş" dokunuş eksenin üstüne denk gelirse ıskalama sayılmaz (eksen kabul edilir). Kısıtlama şeridinde Teğet 7. sırada (Snap'ten sonra), Nokta-Şekil-Üzerinde 11.
