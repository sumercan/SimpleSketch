#ifndef SIMPLE_SKETCH_FILLETTOOL_H
#define SIMPLE_SKETCH_FILLETTOOL_H

#include "../primitives/Shape.h"

class ShapeBox;

class FilletTool {
public:
    static bool filletAt(ShapeBox* box, Shape* shapeA, double touchAX, double touchAY,
                         Shape* shapeB, double touchBX, double touchBY, double radius);
};

#endif // SIMPLE_SKETCH_FILLETTOOL_H
