#ifndef SIMPLE_SKETCH_ROTATETOOL_H
#define SIMPLE_SKETCH_ROTATETOOL_H

#include "../primitives/Shape.h"

class ShapeBox;

class RotateTool {
public:
    // Her kopya pivottan çıkan omurgalarla bağlanıyor ve her kısıt eklemesi alt-grafı
    // çözüyor (Dizi ile aynı gerekçe, bkz. ArrayTool::kMaxCount).
    static constexpr int kMaxCount = 200;   // üretilen toplam şekil (profilde parça × adet)

    // target: Nokta/Çizgi/Yay/Halka. (pivotX,pivotY) etrafında, art arda iki örnek
    // arasında stepDeg kadar SAAT YÖNÜNÜN TERSİNE (CCW) — Açı kısıtlamasıyla AYNI yön
    // kuralı. count: TOPLAM örnek sayısı (orijinal dahil); count-1 kopya, k. kopya
    // k·stepDeg'de. Kopyalar orijinale KISITLARLA bağlanır (bkz. RotateTool.cpp
    // linkPolar) — 2026-11-07 kullanıcı kararı, Dizi/Aynala ile tutarlı.
    // target kapalı bir profilin parçasıysa bütün profil döner (Dizi ile aynı kural).
    static bool rotateAt(ShapeBox* box, Shape* target, double pivotX, double pivotY,
                         double stepDeg, int count = 2);
};

#endif // SIMPLE_SKETCH_ROTATETOOL_H
