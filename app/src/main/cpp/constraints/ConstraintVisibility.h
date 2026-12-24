#pragma once
#include "ConstraintTypes.h"
#include "../primitives/Shape.h"

// Kısıt / ölçü simgeleri ekranda mı (2026-12-23, kullanıcı: kısıt ve ölçü eklendikçe çizim alanı karmaşıklaşıyor).
// Yalnız GÖRÜNÜM: çözücü bakmaz. Çizim, dokunma ve etiket yerleşimi AYNI yerden sorar (görünmeyen şeye dokunulamaz).
//
//   AUTO      bağlı olduğu şekillerin HEPSİ tam kısıtlı (yeşil) olan kısıt gizlenir; o şekillerden biri seçilince görünür
//   HIDE_ALL  hepsi gizli          SHOW_ALL  hepsi görünür (tek tek gizlenenler dahil)
//   CUSTOM    yalnız tek tek gizlenenler gizli. Göz düğmesine HIDE_ALL / SHOW_ALL'dayken basınca buna geçilir
//             (ConstraintList::setHidden). Native varsayılan budur; Kotlin açılışta ayardakini gönderir.
//
// Tek tek seçim kısıtta saklanır: `hidden` (gizle) ve `pinned` (yeşilken de göster). Hepsi gizliyken tek göz açılınca
// ötekiler `hidden` + `bulkHidden` olur: CUSTOM'da gizlidir, AUTO'ya dönünce sayılmaz (yoksa bitmemiş şeklin
// kısıtları kalıcı gizli kalırdı).
namespace constraint_view {

enum Mode { AUTO = 0, HIDE_ALL = 1, SHOW_ALL = 2, CUSTOM = 3 };
inline Mode mode = CUSTOM;
inline bool deleting = false;     // Kısıtlama Sil: silinecek şey görünmeli; yalnız tek tek gizlenenler gizli kalır

// Şekil gerekmeden (gizli mi, gözle sabitlenmiş mi) + şekillerinin durumu → gizli mi. `selected` listede sayılmaz.
inline bool decide(bool hidden, bool bulk, bool pinned, bool allGreen, bool anySelected) {
    if (deleting) return hidden && !bulk;
    switch (mode) {
        case HIDE_ALL: return true;
        case SHOW_ALL: return false;
        case CUSTOM:   return hidden;
        default:       return (hidden && !bulk) || (allGreen && !pinned && !anySelected);
    }
}

inline bool isHidden(const GeometricConstraint& gc, bool countSelection = true) {
    bool green = true, sel = false, any = false;
    for (const Shape* s : {gc.shape, gc.shapeB, gc.axisShape}) {
        if (!s) continue;
        any = true; green = green && s->isFullyConstrained; sel = sel || s->isSelected();
    }
    return decide(gc.hidden, gc.bulkHidden, gc.pinned, any && green, countSelection && sel);
}

inline bool isHidden(const CoincidentGroup& g, bool countSelection = true) {
    bool green = true, sel = false, any = false;
    for (const auto& m : g.members) {
        if (!m.first) continue;
        any = true; green = green && m.first->isFullyConstrained; sel = sel || m.first->isSelected();
    }
    return decide(g.hidden, g.bulkHidden, g.pinned, any && green, countSelection && sel);
}

} // namespace constraint_view
