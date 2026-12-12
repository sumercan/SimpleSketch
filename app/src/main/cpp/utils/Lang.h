#pragma once

// Arayüz dili (çekirdekten Kotlin'e giden metinler: kısıt uyarıları, Özellikler
// paneli, kısıt listesi, ölçü diyaloğu başlıkları). Kotlin açılışta ve dil
// değişince NativeLib.setLanguage ile bildirir. Varsayılan Türkçe: masaüstü
// testleri Türkçe metinleri arar.
//
// Kullanım: TR("Türkçe metin", "English text") — iki dil de AYNI yerde durur,
// biri değişince öbürü gözden kaçmasın. Dönüş const char*; std::string ile
// birleştirmek için std::string(TR(...)) ya da os << TR(...).
namespace lang {

enum class Language { Turkish, English };

inline Language& current() {
    static Language lang = Language::Turkish;
    return lang;
}

inline bool isEnglish() { return current() == Language::English; }

inline const char* pick(const char* tr, const char* en) { return isEnglish() ? en : tr; }

} // namespace lang

#define TR(tr, en) (::lang::pick(tr, en))
