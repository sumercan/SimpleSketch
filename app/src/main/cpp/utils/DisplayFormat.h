#ifndef SIMPLE_SKETCH_DISPLAYFORMAT_H
#define SIMPLE_SKETCH_DISPLAYFORMAT_H

#include <cmath>

// Kullanıcıya GÖSTERİLEN her uzunluk/koordinat/ölçü değerinin ondalık hane sayısı.
//
// NEDEN TEK BİR SABİT: 2026-09-02'de tam olarak bu değerlerin YERDEN YERE farklı
// yuvarlanması bir hata sınıfı olarak yaşandı — tuvaldeki ölçü etiketi 1 hane,
// Özellikler paneli 2 hane kullanıyordu; kullanıcı 26.78'i "26.8" sanıp aradaki
// farkı ÇÖZÜCÜ HATASI zannetti. Bu yüzden dört gösterim yeri (Özellikler paneli,
// Kısıtlama Listesi, tuvaldeki 7-segment ölçü etiketi, ölçü/koordinat giriş
// dialoglarının ön-doldurması) aynı sabitten beslenir.
//
// NEDEN 3 (2026-09-03, kullanıcı isteği): *"cnc tezgahı için hassas milimetrik
// çizimler yapmam gerekiyor ... binde bir hassasiyete ihtiyacım var."* 2 hane
// yalnızca gösterimi değil GİRİŞİ de bozuyordu: ölçü dialogu mevcut değeri
// `%.2f` ile ön-dolduruyor, kullanıcı "Uygula"ya bastığında 12.345 sessizce
// 12.35 oluyordu.
//
// Kotlin tarafı bu başlığı göremiyor; MainActivity'deki `%.3f` biçimleri buraya
// yorumla bağlı (showDimensionValueDialog / showFixedPointDialog).
//
// float hassasiyeti sınır DEĞİL: ~7 anlamlı hane, yani 1000 birimlik bir
// koordinatta bile mutlak hata ~1e-4 — üçüncü ondalık hane gerçek bilgi taşır.
constexpr int kDisplayDecimals = 3;

// Gösterimde sıfıra yuvarlanan değer DÜZ sıfır olsun: orijine çakışık bir uç float'ta
// -0.0 (ya da -0.0004) kalabiliyor ve panel "(-0.000, 0.000)" yazıyordu (2026-11-07,
// eğik kanallı plaka) — kullanıcıya küçük bir sapma varmış gibi görünüyor.
inline double displayValue(double v) {
    const double halfUlp = 0.5 * std::pow(10.0, -kDisplayDecimals);
    return std::fabs(v) < halfUlp ? 0.0 : v;
}


// Bir değerin ALTINDAKİ en büyük "yuvarlak" sayı (1-2-5 dizisi: ..., 0.5, 1, 2, 5, 10, 20, ...).
// Pah/Yuvarlat dialogunun İLK kullanımdaki önerisi (2026-11-06, kullanıcı: "3.75 anlamsız").
// v <= 0 ya da sonlu değilse 1 döner.
inline double niceRoundDown(double v) {
    if (!(v > 0.0) || !std::isfinite(v)) return 1.0;
    const double e = std::floor(std::log10(v));
    const double base = std::pow(10.0, e);
    const double m = v / base;                       // [1, 10)
    const double step = (m >= 5.0) ? 5.0 : (m >= 2.0) ? 2.0 : 1.0;
    return (double)(step * base);
}

#endif // SIMPLE_SKETCH_DISPLAYFORMAT_H
