#pragma once
#include <algorithm>
#include <cmath>

// Tuval zemini (Ayarlar → Çizim zemini). Yalnız GÖRÜNÜM: sahneye, dosyaya, DXF'e yazılmaz.
//
// Koyu zeminde renkler olduğu gibi çizilir. Açık zeminde aynı renkler okunmaz (sarı/beyaz kaybolur); vertex.glsl
// uMaxLuminance'tan parlak rengi TONUNU koruyarak koyulaştırır, grileri ters çevirir. Böylece çizim kodundaki
// renkler tek takım kalır: yeni bir simge eklerken açık zemin için ayrıca renk düşünmek gerekmez.
namespace canvas_theme {

struct Rgb { float r, g, b; };

inline Rgb& background() {
    static Rgb c{0.1f, 0.2f, 0.3f};
    return c;
}

inline float luminance(const Rgb& c) {   // WCAG bağıl parlaklık
    auto lin = [](float v) { return v <= 0.04045f ? v / 12.92f : std::pow((v + 0.055f) / 1.055f, 2.4f); };
    return 0.2126f * lin(c.r) + 0.7152f * lin(c.g) + 0.0722f * lin(c.b);
}

inline bool isLight() { return luminance(background()) > 0.4f; }

// Zeminle en az `contrast` karşıtlık veren en büyük parlaklık; koyu zeminde 1 = renge dokunma.
inline float maxLuminance(float contrast) {
    if (!isLight()) return 1.0f;
    return std::max(0.0f, (luminance(background()) + 0.05f) / contrast - 0.05f);
}

constexpr float kInkContrast  = 4.5f;   // çizgi, nokta, ölçü, kısıt simgesi
constexpr float kAxisContrast = 2.2f;   // eksenler daha soluk: Y ekseni tam kısıtlı yeşille karışmasın

// Izgara zeminden hafifçe ayrışır (lacivertte eski sabit renk: 0.35, 0.40, 0.50).
inline Rgb grid() {
    const Rgb& b = background();
    if (isLight()) return {b.r - 0.20f, b.g - 0.17f, b.b - 0.14f};
    return {b.r + 0.25f, b.g + 0.20f, b.b + 0.20f};
}

} // namespace canvas_theme
