//
// Created by sumercan on 25.01.2026.
//

#ifndef SIMPLE_SKETCH_RING_H
#define SIMPLE_SKETCH_RING_H

#include <vector>
#include "Shape.h"
#include "Point.h"

class Basic_Ring : public BasicShape {
private:
    double x,y,radius; float thickness;
    int segments;
    float r,g,b;
    int gpuSegments = 1;   // ekrandaki parça sayısı (dosyaya yazılmaz; bkz. BasicShape::curveSegments)
    std::vector<float> buildVertices() const;
    void initGPU();
public:
    Basic_Ring(double x, double y, double radius, float thickness, int segments, float r, float g, float b);
    void setupGPU() override;
    void clearGPU() override;
    void draw(GLuint shaderID) override;
    SelectionResult hitTest(float worldX, float worldY, float tolerance) override;
    [[nodiscard]] int getGpuSegments() const { return gpuSegments; }
    void updateGeometry(double cx, double cy, double newRadius);
};

class Ring : public Shape {
private:

public:
    double x,y,radius; float thickness;
    int segments;
    float r,g,b;
    Ring(double x, double y, double radius, float thickness, int segments, float r, float g, float b);
    ~Ring() override;
    [[nodiscard]] double getCenterX() const {return x;};
    [[nodiscard]] double getCenterY() const {return y;};
    Basic_Ring* body;
    Basic_Point* centerPoint;
    void setupGPU() override;
    void clearGPU() override;
    void draw(GLuint shaderID) override;
    SelectionResult hitTest(float worldX, float worldY, float tolerance) override;
    void updateFromGrip(ShapeType part, double newX, double newY,
                        double offX, double offY) override;
    // Merkezi koruyarak sadece yarıçapı değiştirir (teğet kısıtlaması için)
    void setRadiusKeepingCenter(double newRadius);

    bool isSelected() const override {
        return body->isSelected || centerPoint->isSelected;
    }
    ShapeType selectedPart() const override {
        if (body->isSelected)        return BODY_RING;   // gövde varsa TÜM şekil
        if (centerPoint->isSelected) return CENTER_POINT_RING;
        return NONE;
    }
    void clearSelection() override {
        body->isSelected = false;
        centerPoint->isSelected = false;
    }

    json toJson() const override;
    static Ring* fromJson(const json& j);

    IntersectionData getIntersectionData() const override;
    void getSubShapes(std::vector<BasicShape*>& outPoints, std::vector<BasicShape*>& outBodies) const override;
    };


#endif //SIMPLE_SKETCH_RING_H
