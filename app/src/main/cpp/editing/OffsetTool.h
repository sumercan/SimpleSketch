#ifndef SIMPLE_SKETCH_OFFSETTOOL_H
#define SIMPLE_SKETCH_OFFSETTOOL_H

#include "../primitives/Shape.h"

class ShapeBox;

class OffsetTool {
public:
    // target: Line/Arc/Ring. Çizgi/yay ise target'ın çakışıklıklarla bağlı olduğu ZİNCİRİN
    // tamamı ötelenir; kopyalar uçtan uca çakışık ve asıllarına kısıtlı (2026-11-07 kullanıcı
    // kararı — bkz. OffsetTool.cpp). touchX/Y: hangi TARAFA ötelendiği (dokunulan şekilde
    // yürüyüş yönünün solu/sağı; halkada içeri/dışarı). Asıl şekillere dokunulmaz.
    static bool offsetAt(ShapeBox* box, Shape* target, double touchX, double touchY, double distance);
};

#endif // SIMPLE_SKETCH_OFFSETTOOL_H
