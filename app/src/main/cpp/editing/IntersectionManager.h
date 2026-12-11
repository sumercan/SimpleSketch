#ifndef SIMPLE_SKETCH_INTERSECTIONMANAGER_H
#define SIMPLE_SKETCH_INTERSECTIONMANAGER_H

#include "../primitives/Shape.h"
#include <vector>

class ShapeBox;

class IntersectionManager {
public:
    // `keepEmptyRecord`: iki şekil ŞU AN kesişmiyorsa bile ÇİFTİ hatırla (noktasız
    // bir kayıt bırak). Kullanıcının Kesişim aracıyla seçtiği çift, şekiller geçici
    // olarak ayrılınca UNUTULMAMALI — yeniden kesiştiklerinde nokta geri gelsin
    // (bkz. recalcIntersectionsOf). Kullanıcının ilk seçiminde ise false: hiç
    // kesişmeyen iki şekil için boş bir kayıt açmanın anlamı yok.
    static void addIntersection(ShapeBox* box, Shape* shapeA, Shape* shapeB,
                                bool keepEmptyRecord = false);
    static void removeIntersectionsOf(ShapeBox* box, Shape* shape);
    // Verilen türetilmiş noktalardan herhangi birini içeren kayıtları (ÇİFTİ) ve
    // o kayıtların tüm noktalarını siler. Kullanıcı bir kesişim noktasını silince
    // çift de unutulmalı — yoksa bir sonraki recalc noktayı geri getirirdi.
    static void removeRecordsContaining(ShapeBox* box, const std::vector<Shape*>& points);
    static void recalcIntersectionsOf(ShapeBox* box, Shape* shape);
    // Şeklin kesişim NOKTALARINI kaldırır, çift KAYITLARINI tutar (sürükleme başı; bkz. .cpp).
    static void clearIntersectionPointsOf(ShapeBox* box, Shape* shape);
};

#endif // SIMPLE_SKETCH_INTERSECTIONMANAGER_H
