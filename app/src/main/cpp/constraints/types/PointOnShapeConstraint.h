#ifndef SIMPLE_SKETCH_POINTONSHAPECONSTRAINT_H
#define SIMPLE_SKETCH_POINTONSHAPECONSTRAINT_H

#include "../ConstraintTypes.h"

class ShapeBox;

class PointOnShapeConstraint {
public:
    static bool addPointOnShape(ShapeBox* box, Shape* owner, ShapeType grip, Shape* target, bool solveNow = true);
};

#endif // SIMPLE_SKETCH_POINTONSHAPECONSTRAINT_H
