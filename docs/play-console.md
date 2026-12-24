# Play Console kontrol listesi (2026-12-12)

Hesap doğrulanınca Play Console'da sırayla doldurulacaklar ve hazır yanıtlar. Kaynaklar depoda:

| Ne | Nerede |
|---|---|
| Yükleme paketi | `./gradlew :app:bundleRelease` → `app/build/outputs/bundle/release/app-release.aab` |
| Mağaza metinleri (EN, TR) | `fastlane/metadata/android/{en-US,tr-TR}/` (`title`, `short_description`, `full_description`, `changelogs/<versionCode>.txt`) |
| Simge 512×512, tanıtım görseli 1024×500 | `fastlane/metadata/android/<dil>/images/` — yeniden üret: `python3 tools/play_graphics.py` |
| Telefon ekran görüntüleri (1080×2160) | `fastlane/metadata/android/<dil>/images/phoneScreenshots/` (en-US ve tr-TR, 8'er görüntü; Play sınırı 8) |
| Tanıtım videosu (YouTube, liste dışı) | EN `https://youtu.be/2Z0NQeincsI` · TR `https://youtu.be/jKGINe9nI1U` |
| Gizlilik politikası | `PRIVACY.md` → `https://github.com/sumercan/SimpleSketch/blob/main/PRIVACY.md` (açık repoya aktarılıp itilmiş olmalı) |
| Herkese açık iletişim e-postası | developer.sumercan@gmail.com |

## Uygulama oluşturma

- Uygulama adı: **Simple Sketch** · Varsayılan dil: **English (United States) – en-US** · Uygulama · **Ücretsiz** (ücretsiz uygulama sonradan ücretliye çevrilemez).
- Paket adı ilk yüklemede `com.ms.simplesketch` olarak kalıcılaşır.
- **Play App Signing:** Google'ın oluşturduğu uygulama imzalama anahtarı (önerilen). `local.properties`'teki release anahtarı **yükleme anahtarı** olur — kaybedilirse Play Console'dan sıfırlanabilir, yine de yedekle.

## Uygulama içeriği (App content) — hazır yanıtlar

- **Gizlilik politikası:** yukarıdaki GitHub adresi.
- **Reklamlar:** Hayır, reklam içermiyor.
- **Uygulama erişimi:** Tüm işlevler kısıtlama olmadan kullanılabilir (giriş yok).
- **İçerik derecelendirmesi (IARC anketi):** Kategori "Araç / Verimlilik (Utility, Productivity…)"; şiddet, cinsellik, kumar, kullanıcılar arası iletişim, konum paylaşımı, dijital satın alma: hepsi **Hayır** → beklenen derece: Herkes / 3+.
- **Hedef kitle:** 13 yaş ve üstü (önerilen: 18+ seçmek de olur). Çocuklara yönelik DEĞİL — "13 altı" seçilirse Aileler politikası ve ek denetim gelir.
- **Veri güvenliği (Data safety):**
  - Uygulama gerekli kullanıcı veri türlerinden herhangi birini topluyor ya da paylaşıyor mu? → **Hayır.**
    Gerekçe (Google tanımı): veri cihazdan çıkmıyor; hata raporu yalnız kullanıcı Android paylaşım menüsünden kendisi gönderirse çıkar — kullanıcının başlattığı, her seferinde açıkça gösterilen paylaşım "toplama" sayılmaz. Uygulamanın internet izni yok.
  - Bu yanıtla "şifreleme" ve "silme isteği" soruları sorulmaz.
- **Haber uygulaması / COVID / devlet uygulaması / finans özellikleri:** Hayır.
- **Sağlık:** Hayır.

## Mağaza ayarları

- Kategori: **Productivity** (alternatif: Tools). Etiketler: CAD, çizim, mühendislik.
- İletişim e-postası: yukarıdaki adres. Web sitesi: `https://github.com/sumercan/SimpleSketch`.

## Test ve yayın

- Yeni KİŞİSEL hesapta üretime çıkmadan önce kapalı test şartı olabilir (bilinen: ≥12 test kullanıcısı, 14 gün kesintisiz katılım) — güncel şartı Play Console "Kontrol paneli" gösterir.
- Önce **İç test (Internal testing)**: AAB'yi yükle, kendi hesabınla kur, sorun yoksa kapalı teste geç.
- Her yeni yüklemede `app/build.gradle.kts` → `versionCode` +1 ve `fastlane/.../changelogs/<versionCode>.txt` (EN, TR).
- Kullanıcının göreceği bir yenilik varsa `WelcomeActivity` → `NEWS`, `NEWS_VERSION_NAME`, `NEWS_VERSION` (güncelleyenlere bir kez gösterilir).
- Ön yayın raporu (Pre-launch report) otomatik koşar: çökme/erişilebilirlik uyarılarını oku.
