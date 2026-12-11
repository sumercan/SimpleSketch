#ifndef SIMPLE_SKETCH_EXTENDTOOL_H
#define SIMPLE_SKETCH_EXTENDTOOL_H

#include "../primitives/Shape.h"
#include <vector>

class ShapeBox;

class ExtendTool {
public:
    static bool extendAt(ShapeBox* box, Shape* target, double worldX, double worldY);
    static void releaseConstraintsForEndpointMove(ShapeBox* box, Shape* target, ShapeType movedGrip);
    static double sceneReach(const std::vector<Shape*>& shapes);
};

#endif // SIMPLE_SKETCH_EXTENDTOOL_H
