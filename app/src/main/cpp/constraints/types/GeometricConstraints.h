#ifndef SIMPLE_SKETCH_GEOMETRICCONSTRAINTS_H
#define SIMPLE_SKETCH_GEOMETRICCONSTRAINTS_H

#include "../ConstraintTypes.h"

class ShapeBox;

class GeometricConstraints {
public:
    static bool addHorizontal(ShapeBox* box, Shape* shape);
    static bool addVertical(ShapeBox* box, Shape* shape);
    static bool addParallel(ShapeBox* box, Shape* a, Shape* b);
    static bool addEqualLength(ShapeBox* box, Shape* a, Shape* b, bool solveNow = true);
    static bool addEqualRadius(ShapeBox* box, Shape* a, Shape* b);
    static bool addConcentric(ShapeBox* box, Shape* a, Shape* b);
    static bool addTangent(ShapeBox* box, Shape* a, Shape* b, bool solveNow = true);
    // İki grip'i bir eksene göre simetrik yapar. axisLine bir Line ise eksen odur;
    // nullptr ise axisRef (CMC_AXIS_X / CMC_AXIS_Y) hangi eksen olduğunu söyler.
    static bool addSymmetric(ShapeBox* box, Shape* a, ShapeType gripA, Shape* b, ShapeType gripB,
                             Shape* axisLine, CoincidentMasterCategory axisRef);

    static bool hasGeometricConstraint(const ShapeBox* box, Shape* shape, GeometricConstraintType type);
    static bool hasGeometricConstraintPair(const ShapeBox* box, Shape* a, Shape* b, GeometricConstraintType type);
    static bool removeGeometricConstraintAt(ShapeBox* box, int index);

    // `fixed` donuk (nullptr: hiçbir şey) çözer; sonuç şekli alt-grafın açıklığının iki
    // katından fazla oynattıysa (sonsuza kaçış) geri alıp reddeder.
    // `outConsistent`: bkz. ConstraintSolver::solveAndCommitOrReject.
    static bool solveGuardedOrReject(ShapeBox* box, Shape* anchor, Shape* fixed,
                                     const std::string& msg, bool* outConsistent = nullptr);
    static bool getCircleData(Shape* shape, double& cx, double& cy, double& radius);
    static void setCircleRadius(Shape* shape, double newRadius);
    static void setCircleCenter(Shape* shape, double x, double y);
};

#endif // SIMPLE_SKETCH_GEOMETRICCONSTRAINTS_H
