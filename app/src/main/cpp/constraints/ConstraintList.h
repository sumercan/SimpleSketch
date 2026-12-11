#ifndef SIMPLE_SKETCH_CONSTRAINTLIST_H
#define SIMPLE_SKETCH_CONSTRAINTLIST_H

#include <string>

class ShapeBox;
class Shape;

// "Kısıtlama Listesi" panelinin model katmanı (kullanıcı isteği, 2026-09-01:
// FreeCAD'teki gibi kısıtların liste halinde gösterildiği, her satırda tek tek
// göster/gizle yapılabilen bir panel).
//
// UI KATMANI YOK: burası yalnızca ShapeBox'ı okuyup satır metinleri üretir ve
// satır indeksleriyle işlem yapar. Böylece Android/GL'den bağımsız kalıyor ve
// `tests/solver_test` paketiyle test edilebiliyor (renderer/ModeDispatcher'ın
// aksine — bkz. CONTEXT.md "Build / Ortam").
//
// SATIR BİÇİMİ (Kotlin tarafı bunu ayrıştırır, alanlar '|' ile, satırlar '\n' ile):
//     kind|index|iconKey|label|hidden
//   kind    : 'G' = geometrik/boyutsal kısıtlama, 'C' = çakışıklık grubu
//   index   : ilgili vektördeki (geometricConstraints / coincidentGroups) indeks
//   iconKey : Kotlin'in R.drawable.ic_<key> ile eşleyeceği sabit anahtar
//   label   : kullanıcıya gösterilecek Türkçe metin
//   hidden  : "1" gizli, "0" görünür
//
// İNDEKS KIRILGANLIĞI: indeksler çağrı ANINDAKİ vektör sırasına aittir. Panel bir
// silme/gizleme işleminden SONRA listeyi HER ZAMAN yeniden çekmeli (Kotlin tarafı
// böyle yapıyor); aksi halde silinen bir satırdan sonraki indeksler kayar.
class ConstraintList {
public:
    static std::string describe(const ShapeBox* box);
    // kind: 'G' | 'C'. Sınır dışı indeks -> false (hiçbir şey değişmez).
    static bool setHidden(ShapeBox* box, char kind, int index, bool hidden);
    static bool removeAt(ShapeBox* box, char kind, int index);
    // Satıra dokunulunca: kısıtlamanın REFERANS VERDİĞİ şekilleri seçili yapar
    // (önce mevcut seçim temizlenir) — kullanıcı hangi kısıtlamaya baktığını çizimde
    // görsün diye. Kısıtlamanın kendisi için ayrı bir "seçili" kavramı YOK.
    static bool selectShapesOf(ShapeBox* box, char kind, int index);
    // Panel başlığındaki "Tümü" anahtarı: her satırın kendi bayrağını topluca kurar.
    static void setAllHidden(ShapeBox* box, bool hidden);
    // "Daire 2 (merkez)" — listedeki adlandırmanın aynısı (üst üste uç seçimindeki bilgi mesajı için).
    static std::string gripLabel(const ShapeBox* box, Shape* s, int grip);
};

#endif // SIMPLE_SKETCH_CONSTRAINTLIST_H
