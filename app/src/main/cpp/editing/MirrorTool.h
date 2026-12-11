#ifndef SIMPLE_SKETCH_MIRRORTOOL_H
#define SIMPLE_SKETCH_MIRRORTOOL_H

#include "../primitives/Shape.h"
#include <functional>
#include "../constraints/ConstraintTypes.h"

class ShapeBox;

class MirrorTool {
public:
    // target: Point/Line/Arc/Ring (v1 kapsamı). axisLine != nullptr ise o çizgiye göre,
    // değilse axisRef (CMC_AXIS_X/CMC_AXIS_Y) ile eksene göre yansıtılır. Offset gibi
    // orijinal şekle DOKUNULMAZ. Kopya, grip çiftleri eksene göre SİMETRİ kısıtlarıyla
    // (halkada + Eş Yarıçap) orijinale bağlanır — bkz. MirrorTool.cpp linkMirrorCopy.
    static bool mirrorAt(ShapeBox* box, Shape* target, Shape* axisLine, CoincidentMasterCategory axisRef);
    // Dokunulan parçanın bağlı zincirini (eksene değen uçlara kadar) birlikte aynalar.
    static bool mirrorProfileAt(ShapeBox* box, Shape* target, Shape* axisLine, CoincidentMasterCategory axisRef);
private:
    static bool mirrorOne(ShapeBox* box, Shape* target, Shape* axisLine, CoincidentMasterCategory axisRef,
                          const std::function<void(double, double, double&, double&)>& reflect);
public:
    // Yeni oluşturulmuş bir kopyayı kısıtlarıyla birlikte sahneden kaldırır (Dizi de kullanır).
    static void discardShape(ShapeBox* box, Shape* s);
};

#endif // SIMPLE_SKETCH_MIRRORTOOL_H
