#ifndef SIMPLE_SKETCH_TRIMTOOL_H
#define SIMPLE_SKETCH_TRIMTOOL_H

#include "../primitives/Shape.h"
#include <vector>
#include <utility>

class ShapeBox;

class TrimTool {
public:
    static constexpr double kTrimEps = 1e-3;
    static constexpr double kTrimJoinEps = 0.1;
    static constexpr double kTrimTwoPi = 6.283185307179586;

    static double trimWrap2Pi(double a);
    static bool trimParamOf(Shape* s, bool cyclic, double px, double py, double& out);
    static void collectEndpointGripsAt(const std::vector<Shape*>& shapes, Shape* exclude,
                                       double x, double y, double tol,
                                       std::vector<std::pair<Shape*, ShapeType>>& out);

    // Birleştirme ortakları: `tol` içindeki uçlardan YALNIZ EN YAKIN fiziksel noktadakiler (aralarında ≤ kJoinClusterEps).
    // collectEndpointGripsAt tol içindeki BÜTÜN uçları verir; birbirinden ayrık iki noktaya (ör. 0.04 ve 0.07 uzaktaki iki
    // köşe) birden çakışık bağlamak iki grubu çözümsüz birleştirir — sahne sessizce tutarsız kalıyordu (fuzz tohum 5, Uzat).
    // `skip`teki uçlar aday değildir. Bulunursa (outX, outY) en yakın ucun konumu.
    static constexpr double kJoinClusterEps = 1e-6;
    static void collectJoinCluster(ShapeBox* box, Shape* exclude, double x, double y, double tol,
                                   const std::vector<std::pair<Shape*, ShapeType>>& skip,
                                   std::vector<std::pair<Shape*, ShapeType>>& out, double& outX, double& outY);

    static bool trimAt(ShapeBox* box, Shape* target, double worldX, double worldY);
    // Kırpılırsa gidecek aralık (çizgide 0..1, yayda başından açı, dairede açı). Sahneyi değiştirmez.
    static bool goneSpan(ShapeBox* box, Shape* target, double worldX, double worldY, double& from, double& to);

    // Bir nokta bu şeklin ÜZERİNDE mi (segment/yay SINIRLARI dahil)? Kırpma bunu
    // GC_POINT_ON_SHAPE'i hangi parçaya taşıyacağını seçmek için kullanıyor; teğetlik
    // ikonunun ÇİZİLİP çizilmeyeceği de aynı soruyu soruyor (bkz. ConstraintHitTester).
    static bool pointLiesOnShape(Shape* s, double px, double py, double eps);
};

#endif // SIMPLE_SKETCH_TRIMTOOL_H
