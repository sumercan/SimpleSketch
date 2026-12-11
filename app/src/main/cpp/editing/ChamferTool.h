#ifndef SIMPLE_SKETCH_CHAMFERTOOL_H
#define SIMPLE_SKETCH_CHAMFERTOOL_H

#include "../primitives/Shape.h"

class ShapeBox;

class ChamferTool {
public:
    static bool chamferAt(ShapeBox* box, Shape* shapeA, double touchAX, double touchAY,
                          Shape* shapeB, double touchBX, double touchBY, double distance);
};

#endif // SIMPLE_SKETCH_CHAMFERTOOL_H
