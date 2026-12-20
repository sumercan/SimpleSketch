#ifndef SIMPLE_SKETCH_ELLIPSE_H
#define SIMPLE_SKETCH_ELLIPSE_H

#include <vector>
#include "Shape.h"
#include "Point.h"

// Eksen-hizalı elips (v1 kapsamı — döndürme YOK). Ring'in "merkez + tek yarıçap"
// desenini "merkez + iki bağımsız yarı-eksen (rx,ry)" olarak genelliyor. Kesişim
// (Intersection) aracına KATILMIYOR (bilinçli v1 sınırı — Geometry::intersect()'e
// hiçbir CAT_ELLIPSE dalı eklenmedi, getIntersectionData() yine de dolduruyor,
// gelecekte eklenebilsin diye). Teğet/Paralel/Eş-uzunluk/Açı gibi "daire" varsayan
// kısıtlamalara da KATILMIYOR (GeometricConstraints::getCircleData bilerek
// Ellipse'i TANIMIYOR — elips daire değil, o formüller yanlış sonuç verirdi).
class Basic_Ellipse : public BasicShape {
private:
    double cx, cy, rx, ry; float thickness;
    int segments;
    float r, g, b;
    int gpuSegments = 1;   // ekrandaki parça sayısı (dosyaya yazılmaz; bkz. BasicShape::curveSegments)
    std::vector<float> buildVertices() const;
    void initGPU();
public:
    Basic_Ellipse(double cx, double cy, double rx, double ry, float thickness, int segments,
                  float r, float g, float b);
    void setupGPU() override;
    void clearGPU() override;
    void draw(GLuint shaderID) override;
    SelectionResult hitTest(float worldX, float worldY, float tolerance) override;
    [[nodiscard]] int getGpuSegments() const { return gpuSegments; }
    void updateGeometry(double newCx, double newCy, double newRx, double newRy);
};

class Ellipse : public Shape {
public:
    double cx, cy, rx, ry; float thickness;
    int segments;
    float r, g, b;

    Ellipse(double cx, double cy, double rx, double ry, float thickness, int segments,
           float r, float g, float b);
    ~Ellipse() override;

    Basic_Ellipse* body;
    Basic_Point* centerPoint;
    Basic_Point* rxPoint; // (cx+rx, cy) — sürüklenince SADECE rx değişir
    Basic_Point* ryPoint; // (cx, cy+ry) — sürüklenince SADECE ry değişir

    void setupGPU() override;
    void clearGPU() override;
    void draw(GLuint shaderID) override;
    SelectionResult hitTest(float worldX, float worldY, float tolerance) override;
    void updateFromGrip(ShapeType part, double newX, double newY,
                        double offX, double offY) override;

    bool isSelected() const override {
        return body->isSelected || centerPoint->isSelected ||
               rxPoint->isSelected || ryPoint->isSelected;
    }
    ShapeType selectedPart() const override {
        if (body->isSelected)        return BODY_ELLIPSE;   // gövde varsa TÜM şekil
        if (centerPoint->isSelected) return CENTER_POINT_ELLIPSE;
        if (rxPoint->isSelected)     return RX_POINT;
        if (ryPoint->isSelected)     return RY_POINT;
        return NONE;
    }
    void clearSelection() override {
        body->isSelected = false;
        centerPoint->isSelected = false;
        rxPoint->isSelected = false;
        ryPoint->isSelected = false;
    }

    json toJson() const override;
    static Ellipse* fromJson(const json& j);

    IntersectionData getIntersectionData() const override;
    void getSubShapes(std::vector<BasicShape*>& outPoints, std::vector<BasicShape*>& outBodies) const override;
};

#endif // SIMPLE_SKETCH_ELLIPSE_H
