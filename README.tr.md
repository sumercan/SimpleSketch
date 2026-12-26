# Simple Sketch

[![CI](https://github.com/sumercan/SimpleSketch/actions/workflows/ci.yml/badge.svg)](https://github.com/sumercan/SimpleSketch/actions/workflows/ci.yml)

*[English](README.md)*

Simple Sketch, Android için parametrik bir 2B CAD / teknik çizim uygulamasıdır.
Parmakla çizersiniz, ardından geometriyi kısıtlarla belirlersiniz: çakışık
noktalar, uzunluklar, açılar, teğetlik, simetri ve daha fazlası. Siz sürüklerken
bir kısıt çözücü çizimi tutarlı tutar. Sonuç, CNC işi için DXF olarak dışa
aktarılabilir.

Amaç **CNC düzeyinde hassasiyettir**: tüm geometri `double` olarak saklanır ve
çözülür, girilen ölçüler yazıldığı gibi korunur, hedef doğruluk 0,001 mm'dir.
DXF dosyasına giden yolda hiçbir değer yuvarlanmaz.

> **Diller:** Türkçe ve İngilizce. Uygulama sistem dilini izler (Türkçe
> cihazda Türkçe, öbürlerinde İngilizce); açılış ekranındaki küre düğmesiyle
> elle de seçilebilir.

## Ekran görüntüleri

▶ **[1 dakikalık tanıtım videosunu izleyin](https://youtu.be/jKGINe9nI1U)**: çizim, kısıtlama, mekanizma sürükleme, DXF dışa aktarma.

<p>
  <img src="docs/screenshots/tr/part-rocker-arm.png" width="160" alt="Kulis kolu: teğet yaylar ve ölçülerle tam kısıtlı parça (yeşil)">
  <img src="docs/screenshots/tr/constraint-list.png" width="160" alt="Kısıt listesi paneli">
  <img src="docs/screenshots/tr/view-card.png" width="160" alt="Görünüm kartı: cetvel, ızgara, snap, ortho ve yardımcı çizgi anahtarları">
  <img src="docs/screenshots/tr/polar-array-flange.png" width="160" alt="7 delikli dairesel dizili flanş">
  <img src="docs/screenshots/tr/spur-gear.png" width="160" alt="Düz dişli profili">
  <img src="docs/screenshots/tr/hold-menu.png" width="160" alt="Basılı tutma menüsü: geri al, ileri al ve seç">
  <img src="docs/screenshots/tr/grid-move-delete.png" width="160" alt="Izgara açık; seçili dairenin yanında taşıma okları ve çöp kutusu">
  <img src="docs/screenshots/tr/settings-backgrounds.png" width="160" alt="Ayarlar: on iki çizim zemini rengi">
</p>

Soldan sağa: tam kısıtlı bir parça (yeşil = tam kısıtlı), kısıt listesi, Görünüm kartı,
7 delikli dairesel dizili bir flanş ve düz dişli profili (yardımcı çizgiler
gizli).

## Özellikler

- **Çizim araçları:** çizgi, çoklu çizgi, dikdörtgen, çokgen, yay, daire, elips, nokta.
- **Çizerken ölçü verme:** çizgi, daire ya da dikdörtgen çizin, altta görünen
  sayıya dokunup tam ölçüsünü yazın. Noktanın ya da şeklin ilk noktasının X / Y
  konumunu da yazabilirsiniz. İstemezseniz sayılara dokunmadan çizmeye devam
  edin ya da özelliği Ayarlar'dan kapatın.
- **Düzenleme:** kırp, uzat, yuvarlat, pah, öteleme, aynala, dizi, döndür, ölçekle, kutu seçimi.
- **Geometrik kısıtlar:** çakışık, nokta şekil üzerinde, yatay, düşey, paralel,
  teğet, eş uzunluk, eş yarıçap, eş merkezli, simetrik, sabit nokta.
- **Ölçü kısıtları:** uzunluk, yarıçap, yatay / düşey / doğrudan mesafe, açı.
- **Canlı çözüm:** seyrek Jacobian'lı, global bir Levenberg–Marquardt çözücüsü.
  Kısıtlı bir çizimi sürüklemek onu gerçek bir mekanizma gibi hareket ettirir
  (dört çubuk, krank, sürgü). Çizim tam kısıtlı olduğunda bunu gösterir.
- **Snap, ortho ve ızgara**, geri al / ileri al, otomatik kayıtlı birden çok proje.
- **DXF dışa aktarma** (R12). Bağımsız bir okuyucuyla ([ezdxf](https://ezdxf.mozman.net/))
  doğrulandı: koordinatlar bit bit aynı geri okunur, dışa aktarma hiçbir kısıtı bozmaz.
- **Gizliliğe saygılı hata raporu:** sunucu, internet izni ya da analiz SDK'sı yok.
  Rapor, Android paylaşım menüsüne verilen bir zip dosyasıdır; gönderip
  göndermeyeceğinize ve nereye göndereceğinize siz karar verirsiniz.

## Mimari

| Katman | Teknoloji | Konum |
|---|---|---|
| Arayüz | Kotlin, Material bileşenleri | `app/src/main/java/` |
| Köprü | JNI | `native-lib.cpp`, `NativeLib.kt` |
| Çizim motoru ve çözücü | C++17 | `app/src/main/cpp/` |
| Görüntüleme | OpenGL ES 3.0 | `app/src/main/cpp/rendering/`, `core/` |

[`CODEMAP.md`](CODEMAP.md), her kaynak dosyayı göreviyle ve ana
fonksiyonlarıyla eşler. `app/src/main/cpp/` içinde:

- `constraints/`: kısıt türleri ve çözücü (denklemler `solver/ConstraintResiduals.cpp` içinde).
- `drawing/`: çizim araçları.
- `editing/`: düzenleme araçları.
- `storage/`: JSON kaydet/yükle, geri alma geçmişi ve DXF dışa aktarıcı.

## Derleme

Gerekenler:

- Güncel bir Android Studio, Android SDK (compileSdk 36) ve NDK ile.
- CMake 3.22.1, SDK Manager'dan kurulur.
- Android 7.0 (API 24) ya da daha yeni bir cihaz veya emülatör.

```bash
./gradlew :app:assembleDebug
```

`JAVA_HOME` tanımlı değilse Android Studio ile gelen JDK'yı gösterin
(`<android-studio>/jbr`).

**Release imzası (isteğe bağlı).** Release derlemesi yalnızca sürüm
denetimine girmeyen `local.properties` dosyasında şu anahtarlar varsa imzalanır.
Yoksa release derlemesi imzasız çıkar.

```properties
RELEASE_STORE_FILE=/yol/keystore.jks
RELEASE_STORE_PASSWORD=...
RELEASE_KEY_ALIAS=...
RELEASE_KEY_PASSWORD=...
```

## Testler

GitHub Actions (`.github/workflows/ci.yml`), `main`'e her gönderimde ve her
çekme isteğinde çözücü testlerini (normal ve AddressSanitizer derlemeleri) ve
Android debug derlemesini koşturur.

Çözücü ve düzenleme araçları masaüstünde test edilir; cihaz ya da GPU gerekmez.
Gerçek C++ kaynakları, hiçbir şey yapmayan GL/Android taklitleriyle derlenir.

```bash
cd tests/solver_test
./build_and_run.sh          # ~750 test, ~9.600 kontrol
./build_and_run_asan.sh     # aynı paket, AddressSanitizer altında
./test_solver --only <test_adi>
```

Testler Linux ve C++17 destekli `g++` ister. Paket, birim testlerin yanında
çizilip tüm hareket aralığında sürüklenen yaklaşık yüz klasik mekanizma içerir:
Watt, Chebyshev, Peaucellier, Hart ve Kempe mekanizmaları, Walschaerts supap
mekanizması ve ötekiler. Her biri bağımsız bir analitik çözümle karşılaştırılır.

`tools/` altında başka araçlar da var:

- `tools/fuzz.sh`: rastgele arayüz oturumu üreteci.
- `tools/metamorphic.sh`: her oturumu aynalanmış ve döndürülmüş kopyalarıyla karşılaştırır.
- `tools/coverage.sh`: kapsam raporu.
- `tools/dxf_verify.py`: harici okuyucuyla DXF denetimi.
- `tools/strings_table.py`: arayüz metinlerinin tek kaynağı (İngilizce + Türkçe);
  `res/values/strings.xml` ve `res/values-tr/strings.xml` dosyalarını üretir.
  C++ çekirdeğinden gelen iletiler yerinde `TR("Türkçe", "English")` olarak
  yazılır (`app/src/main/cpp/utils/Lang.h`).

## Lisans

Simple Sketch özgür yazılımdır ve
[GNU Genel Kamu Lisansı v3.0](LICENSE) ile yayımlanır.

Paket içinde [GLM](https://github.com/g-truc/glm) ve
[nlohmann/json](https://github.com/nlohmann/json) bulunur; ikisi de MIT
lisanslıdır. Bkz. [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
