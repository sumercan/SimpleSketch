#ifndef SIMPLE_SKETCH_SCALETOOL_H
#define SIMPLE_SKETCH_SCALETOOL_H

#include "../primitives/Shape.h"

class ShapeBox;

class ScaleTool {
public:
    // target: Nokta/Çizgi/Yay/Halka (v1 kapsamı). (pivotX,pivotY) SABİT kalır,
    // her nokta pivottan uzaklığı `factor` kadar çarpılarak taşınır (üniform
    // ölçek, factor > 0). Offset/Mirror/Array gibi bağımsız bir kopya oluşturur.
    static bool scaleAt(ShapeBox* box, Shape* target, double pivotX, double pivotY, double factor);

    // YERİNDE profil ölçekleme (2026-11-06, kullanıcı isteği — SolidWorks "Scale Entities",
    // kopyasız): `target`ın kısıtlarla bağlı olduğu BÜTÜN alt-graf (profil) pivot etrafında
    // ölçeklenir; uzunluk/yarıçap/mesafe ölçülerinin ve Sabit Nokta koordinatlarının
    // DEĞERLERİ de `factor` ile çarpılır, açılar aynı kalır — tam kısıtlı parça tam kısıtlı
    // kalır. Eksene/orijine bağlı bir profilde konumu kısıtlar belirler (çözücü yalnızca
    // öteler). Çözülemezse her şey geri alınır ve false döner.
    static bool scaleProfileInPlace(ShapeBox* box, Shape* target, double pivotX, double pivotY, double factor);
};

#endif // SIMPLE_SKETCH_SCALETOOL_H
